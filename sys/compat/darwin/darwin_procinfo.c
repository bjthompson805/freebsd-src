/*
 * proc_info (xnu syscall 336) beyond the caller's own path and regions
 * (those stay in darwin_proc.c), as xnu-7195's bsd/kern/proc_info.c:
 *
 *   LISTPIDS     all, by process group, tty, uid, ruid or parent; zombies too
 *   PIDINFO      PROC_PIDTBSDINFO, PROC_PIDPATHINFO, PROC_PIDT_SHORTBSDINFO,
 *                PROC_PIDUNIQIDENTIFIERINFO, PROC_PIDT_BSDINFOWITHUNIQID, for
 *                any process (xnu's same-user rule; root sees all)
 *   SETCONTROL   the caller's process control value and thread name
 *   TERMINATE    SIGTERM, as xnu without memorystatus
 *   DIRTYCONTROL memorystatus dirty tracking: the state is kept and reported
 *                (there is no jetsam or idle exit acting on it)
 *
 * launchd needs these to know a process it did not start (its "anonymous
 * jobs") and to list, track and stop its jobs.
 *
 * My choices where FreeBSD has no counterpart: p_stat is SIDL, SZOMB, SSTOP
 * or else SRUN (what xnu's p_stat holds for a live process); the unique id
 * is the start time in microseconds since boot times 100000 plus the pid
 * (stable for a process, different for a reused pid), p_idversion its low
 * 32 bits; p_uuid (the executable's LC_UUID) is zero; e_tdev is FreeBSD's
 * tty dev_t, NODEV without a tty; pbi_name is p_comm; pbi_pjobc is 0.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/filedesc.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/mutex.h>
#include <sys/priv.h>
#include <sys/proc.h>
#include <sys/resourcevar.h>
#include <sys/signalvar.h>
#include <sys/sx.h>
#include <sys/syscallsubr.h>
#include <sys/sysent.h>
#include <sys/time.h>
#include <sys/tty.h>
#include <sys/ucred.h>
#include <sys/vnode.h>
#include <sys/wait.h>

#include <compat/darwin/darwin.h>

/* bsd/sys/proc_info.h */
#define	D_CALL_LISTPIDS		1
#define	D_CALL_PIDINFO		2
#define	D_CALL_SETCONTROL	5
#define	D_CALL_TERMINATE	7
#define	D_CALL_DIRTYCONTROL	8

#define	D_PROC_ALL_PIDS		1
#define	D_PROC_PGRP_ONLY	2
#define	D_PROC_TTY_ONLY		3
#define	D_PROC_UID_ONLY		4
#define	D_PROC_RUID_ONLY	5
#define	D_PROC_PPID_ONLY	6
#define	D_PROC_KDBG_ONLY	7

#define	D_PROC_PIDTBSDINFO		3
#define	D_PROC_PIDPATHINFO		11
#define	D_PROC_PIDT_SHORTBSDINFO	13
#define	D_PROC_PIDUNIQIDENTIFIERINFO	17
#define	D_PROC_PIDT_BSDINFOWITHUNIQID	18
#define	D_PROC_PIDPATHINFO_MAXSIZE	(4 * 1024)
#define	D_MAXPATHLEN			1024

#define	D_PROC_FLAG_SYSTEM	0x1
#define	D_PROC_FLAG_TRACED	0x2
#define	D_PROC_FLAG_INEXIT	0x4
#define	D_PROC_FLAG_PPWAIT	0x8
#define	D_PROC_FLAG_LP64	0x10
#define	D_PROC_FLAG_SLEADER	0x20
#define	D_PROC_FLAG_CTTY	0x40
#define	D_PROC_FLAG_CONTROLT	0x80
#define	D_PROC_FLAG_PC_SHIFT	9	/* PROC_FLAG_PC_THROTTLE 0x200 .. */
#define	D_PROC_FLAG_PSUGID	0x2000
#define	D_PROC_FLAG_EXEC	0x4000

/* bsd/sys/proc_internal.h p_stat */
#define	D_SIDL		1
#define	D_SRUN		2
#define	D_SSTOP		4
#define	D_SZOMB		5

/* SETCONTROL flavors and the pcontrol range (P_PCMAX) */
#define	D_PROC_SELFSET_PCONTROL		1
#define	D_PROC_SELFSET_THREADNAME	2
#define	D_PROC_SELFSET_VMRSRCOWNER	3
#define	D_PROC_SELFSET_DELAYIDLESLEEP	4
#define	D_P_PCMAX			3
#define	D_MAXTHREADNAMESIZE		64

/* DIRTYCONTROL: flavors, PROC_DIRTY_* in and out, xnu's P_DIRTY_* state */
#define	D_PROC_DIRTYCONTROL_TRACK	1
#define	D_PROC_DIRTYCONTROL_SET		2
#define	D_PROC_DIRTYCONTROL_GET		3
#define	D_PROC_DIRTYCONTROL_CLEAR	4
#define	D_PROC_DIRTY_TRACK		0x1
#define	D_PROC_DIRTY_ALLOW_IDLE_EXIT	0x2
#define	D_PROC_DIRTY_DEFER		0x4
#define	D_PROC_DIRTY_LAUNCH_IN_PROGRESS	0x8
#define	D_PROC_DIRTY_DEFER_ALWAYS	0x10
#define	D_PROC_DIRTY_TRACKED		0x1
#define	D_PROC_DIRTY_ALLOWS_IDLE_EXIT	0x2
#define	D_PROC_DIRTY_IS_DIRTY		0x4
#define	D_PROC_DIRTY_LAUNCH_IS_IN_PROGRESS 0x8
#define	D_P_DIRTY_TRACK			0x1
#define	D_P_DIRTY_ALLOW_IDLE_EXIT	0x2
#define	D_P_DIRTY_DEFER			0x4
#define	D_P_DIRTY			0x8
#define	D_P_DIRTY_SHUTDOWN		0x10
#define	D_P_DIRTY_LAUNCH_IN_PROGRESS	0x200
#define	D_P_DIRTY_DEFER_ALWAYS		0x400
#define	D_P_DIRTY_IS_DIRTY		(D_P_DIRTY | D_P_DIRTY_SHUTDOWN)

struct darwin_proc_bsdinfo {
	uint32_t	pbi_flags;
	uint32_t	pbi_status;
	uint32_t	pbi_xstatus;
	uint32_t	pbi_pid;
	uint32_t	pbi_ppid;
	uint32_t	pbi_uid;
	uint32_t	pbi_gid;
	uint32_t	pbi_ruid;
	uint32_t	pbi_rgid;
	uint32_t	pbi_svuid;
	uint32_t	pbi_svgid;
	uint32_t	rfu_1;
	char		pbi_comm[16];
	char		pbi_name[32];
	uint32_t	pbi_nfiles;
	uint32_t	pbi_pgid;
	uint32_t	pbi_pjobc;
	uint32_t	e_tdev;
	uint32_t	e_tpgid;
	int32_t		pbi_nice;
	uint64_t	pbi_start_tvsec;
	uint64_t	pbi_start_tvusec;
};
CTASSERT(sizeof(struct darwin_proc_bsdinfo) == 136);

struct darwin_proc_bsdshortinfo {
	uint32_t	pbsi_pid;
	uint32_t	pbsi_ppid;
	uint32_t	pbsi_pgid;
	uint32_t	pbsi_status;
	char		pbsi_comm[16];
	uint32_t	pbsi_flags;
	uint32_t	pbsi_uid;
	uint32_t	pbsi_gid;
	uint32_t	pbsi_ruid;
	uint32_t	pbsi_rgid;
	uint32_t	pbsi_svuid;
	uint32_t	pbsi_svgid;
	uint32_t	pbsi_rfu;
};
CTASSERT(sizeof(struct darwin_proc_bsdshortinfo) == 64);

struct darwin_proc_uniqidentifierinfo {
	uint8_t		p_uuid[16];
	uint64_t	p_uniqueid;
	uint64_t	p_puniqueid;
	int32_t		p_idversion;
	uint32_t	p_reserve2;
	uint64_t	p_reserve3;
	uint64_t	p_reserve4;
};
CTASSERT(sizeof(struct darwin_proc_uniqidentifierinfo) == 56);

struct darwin_proc_bsdinfowithuniqid {
	struct darwin_proc_bsdinfo		pbsd;
	struct darwin_proc_uniqidentifierinfo	p_uniqidentifier;
};

/* Everything PIDINFO reports, gathered under the locks. */
struct darwin_pinfo {
	struct darwin_proc_bsdinfo		bsd;
	struct darwin_proc_uniqidentifierinfo	uniq;
};

static uint64_t
darwin_uniqueid(struct proc *p)
{
	struct timeval tv;

	if (p == NULL)
		return (0);
	tv = p->p_stats->p_start;
	return (((uint64_t)tv.tv_sec * 1000000 + tv.tv_usec) * 100000 +
	    (uint64_t)p->p_pid);
}

/* proctree_lock held shared, p locked */
static void
darwin_pinfo_fill(struct proc *p, struct darwin_pinfo *pi)
{
	struct darwin_proc_bsdinfo *b = &pi->bsd;
	struct ucred *cr = p->p_ucred;
	struct session *s;
	struct timeval bt, start;
	struct tty *tp;
	uint32_t flags = 0;

	memset(pi, 0, sizeof(*pi));
	b->pbi_pid = p->p_pid;
	b->pbi_ppid = p->p_pptr != NULL ? p->p_pptr->p_pid : 0;
	if (p->p_state == PRS_NEW)
		b->pbi_status = D_SIDL;
	else if (p->p_state == PRS_ZOMBIE)
		b->pbi_status = D_SZOMB;
	else if (P_SHOULDSTOP(p))
		b->pbi_status = D_SSTOP;
	else
		b->pbi_status = D_SRUN;
	if (p->p_state == PRS_ZOMBIE)
		b->pbi_xstatus = KW_EXITCODE(p->p_xexit, p->p_xsig);
	strlcpy(b->pbi_comm, p->p_comm, sizeof(b->pbi_comm));
	strlcpy(b->pbi_name, p->p_comm, sizeof(b->pbi_name));

	if (p->p_flag & P_SYSTEM)
		flags |= D_PROC_FLAG_SYSTEM;
	if (p->p_flag & P_TRACED)
		flags |= D_PROC_FLAG_TRACED;
	if (p->p_flag & P_WEXIT)
		flags |= D_PROC_FLAG_INEXIT;
	if (p->p_flag & P_PPWAIT)
		flags |= D_PROC_FLAG_PPWAIT;
	if (SV_PROC_FLAG(p, SV_LP64))
		flags |= D_PROC_FLAG_LP64;
	if (p->p_flag & P_CONTROLT)
		flags |= D_PROC_FLAG_CONTROLT;
	if (p->p_flag & P_SUGID)
		flags |= D_PROC_FLAG_PSUGID;
	if (p->p_flag & P_EXEC)
		flags |= D_PROC_FLAG_EXEC;

	b->e_tdev = (uint32_t)-1;	/* xnu's NODEV */
	if (p->p_pgrp != NULL) {
		b->pbi_pgid = p->p_pgrp->pg_id;
		s = p->p_pgrp->pg_session;
		if (s != NULL) {
			if (s->s_leader == p)
				flags |= D_PROC_FLAG_SLEADER;
			tp = s->s_ttyp;
			if (tp != NULL) {
				flags |= D_PROC_FLAG_CTTY;
				b->e_tdev = (uint32_t)tty_udev(tp);
				if (tp->t_pgrp != NULL)
					b->e_tpgid = tp->t_pgrp->pg_id;
			}
		}
	}
	b->pbi_flags = flags;

	if (cr != NULL) {
		b->pbi_uid = cr->cr_uid;
		b->pbi_gid = cr->cr_gid;
		b->pbi_ruid = cr->cr_ruid;
		b->pbi_rgid = cr->cr_rgid;
		b->pbi_svuid = cr->cr_svuid;
		b->pbi_svgid = cr->cr_svgid;
	}
	if (p->p_fd != NULL)
		b->pbi_nfiles = p->p_fd->fd_nfiles;
	b->pbi_nice = p->p_nice;
	getboottime(&bt);
	start = p->p_stats->p_start;
	timevaladd(&start, &bt);
	b->pbi_start_tvsec = start.tv_sec;
	b->pbi_start_tvusec = start.tv_usec;

	pi->uniq.p_uniqueid = darwin_uniqueid(p);
	pi->uniq.p_puniqueid = darwin_uniqueid(p->p_pptr);
	pi->uniq.p_idversion = (int32_t)pi->uniq.p_uniqueid;
}

/* xnu: another user's process only for root (PRIV_GLOBAL_PROC_INFO) */
static int
darwin_same_user(struct thread *td, struct proc *p)
{

	if (td->td_ucred->cr_uid == 0)
		return (0);
	return (td->td_ucred->cr_uid == p->p_ucred->cr_uid ? 0 : EPERM);
}

static int
darwin_pidinfo(struct thread *td, int pid, int flavor, uint64_t arg,
    void *ubuf, uint32_t bufsize)
{
	struct darwin_pinfo pi;
	struct darwin_proc_bsdshortinfo sh;
	struct proc *p;
	struct vnode *vp = NULL;
	char *path, *freepath, *buf;
	uint32_t size, pcf = 0;
	int error, findzomb = 0, check_same = 1;

	switch (flavor) {
	case D_PROC_PIDTBSDINFO:
		size = sizeof(struct darwin_proc_bsdinfo);
		break;
	case D_PROC_PIDPATHINFO:
		size = D_MAXPATHLEN;
		check_same = 0;
		break;
	case D_PROC_PIDT_SHORTBSDINFO:
		size = sizeof(struct darwin_proc_bsdshortinfo);
		check_same = 0;
		break;
	case D_PROC_PIDUNIQIDENTIFIERINFO:
		size = sizeof(struct darwin_proc_uniqidentifierinfo);
		check_same = 0;
		break;
	case D_PROC_PIDT_BSDINFOWITHUNIQID:
		size = sizeof(struct darwin_proc_bsdinfowithuniqid);
		break;
	default:
		DARWIN_DPRINTF("pid %d: proc_info pid %d flavor %d not "
		    "supported\n", td->td_proc->p_pid, pid, flavor);
		return (ENOTSUP);
	}
	if (bufsize < size)
		return (ENOMEM);
	if (flavor == D_PROC_PIDPATHINFO && bufsize > D_PROC_PIDPATHINFO_MAXSIZE)
		return (EOVERFLOW);
	if (flavor != D_PROC_PIDPATHINFO && arg != 0)
		findzomb = 1;

	sx_slock(&proctree_lock);
	p = findzomb ? pfind_any(pid) : pfind(pid);
	if (p == NULL) {
		sx_sunlock(&proctree_lock);
		return (ESRCH);
	}
	if (check_same && (error = darwin_same_user(td, p)) != 0) {
		PROC_UNLOCK(p);
		sx_sunlock(&proctree_lock);
		return (error);
	}
	if (flavor == D_PROC_PIDPATHINFO) {
		if ((vp = p->p_textvp) != NULL)
			vref(vp);
	} else
		darwin_pinfo_fill(p, &pi);
	_PHOLD(p);
	PROC_UNLOCK(p);
	sx_sunlock(&proctree_lock);
	/* the process control bits (PROC_FLAG_PC_*), kept by darwin.ko */
	pcf = (uint32_t)darwin_pdata_pcontrol(p, 0, 0) << D_PROC_FLAG_PC_SHIFT;
	PRELE(p);

	switch (flavor) {
	case D_PROC_PIDPATHINFO:
		if (vp == NULL)
			return (ESRCH);
		error = vn_fullpath(vp, &path, &freepath);
		vrele(vp);
		if (error != 0)
			return (error);
		buf = malloc(D_MAXPATHLEN, M_TEMP, M_WAITOK | M_ZERO);
		if (strlcpy(buf, darwin_path_view(path), D_MAXPATHLEN) >=
		    D_MAXPATHLEN)
			error = ENAMETOOLONG;
		free(freepath, M_TEMP);
		if (error == 0)
			error = copyout(buf, ubuf, strlen(buf) + 1);
		free(buf, M_TEMP);
		/* xnu returns 0 here (libproc's proc_pidpath() measures it) */
		return (error);
	case D_PROC_PIDT_SHORTBSDINFO:
		memset(&sh, 0, sizeof(sh));
		sh.pbsi_pid = pi.bsd.pbi_pid;
		sh.pbsi_ppid = pi.bsd.pbi_ppid;
		sh.pbsi_pgid = pi.bsd.pbi_pgid;
		sh.pbsi_status = pi.bsd.pbi_status;
		strlcpy(sh.pbsi_comm, pi.bsd.pbi_comm, sizeof(sh.pbsi_comm));
		/* no session-leader or tty bits in the short form */
		sh.pbsi_flags = (pi.bsd.pbi_flags & ~(D_PROC_FLAG_SLEADER |
		    D_PROC_FLAG_CTTY)) | pcf;
		sh.pbsi_uid = pi.bsd.pbi_uid;
		sh.pbsi_gid = pi.bsd.pbi_gid;
		sh.pbsi_ruid = pi.bsd.pbi_ruid;
		sh.pbsi_rgid = pi.bsd.pbi_rgid;
		sh.pbsi_svuid = pi.bsd.pbi_svuid;
		sh.pbsi_svgid = pi.bsd.pbi_svgid;
		error = copyout(&sh, ubuf, sizeof(sh));
		break;
	case D_PROC_PIDTBSDINFO:
		pi.bsd.pbi_flags |= pcf;
		error = copyout(&pi.bsd, ubuf, sizeof(pi.bsd));
		break;
	case D_PROC_PIDUNIQIDENTIFIERINFO:
		error = copyout(&pi.uniq, ubuf, sizeof(pi.uniq));
		break;
	case D_PROC_PIDT_BSDINFOWITHUNIQID:
		pi.bsd.pbi_flags |= pcf;
		error = copyout(&pi, ubuf, sizeof(pi));
		break;
	}
	if (error == 0)
		td->td_retval[0] = size;
	return (error);
}

static int
darwin_listpids(struct thread *td, uint32_t type, uint32_t typeinfo,
    void *ubuf, uint32_t bufsize)
{
	struct proc *p;
	struct session *s;
	struct tty *tp;
	uint32_t n = 0, want;
	int *kbuf, error, skip;

	if (ubuf == NULL) {
		td->td_retval[0] = (nprocs + 20) * sizeof(int);
		return (0);
	}
	if (bufsize < sizeof(int))
		return (ENOMEM);
	want = MIN(bufsize / sizeof(int), (uint32_t)nprocs + 20);
	kbuf = malloc(want * sizeof(int), M_TEMP, M_WAITOK | M_ZERO);

	sx_slock(&proctree_lock);
	sx_slock(&allproc_lock);
	FOREACH_PROC_IN_SYSTEM(p) {
		if (n >= want)
			break;
		PROC_LOCK(p);
		if (p->p_state == PRS_NEW) {
			PROC_UNLOCK(p);
			continue;
		}
		skip = 0;
		switch (type) {
		case D_PROC_ALL_PIDS:
			break;
		case D_PROC_PGRP_ONLY:
			skip = p->p_pgrp == NULL ||
			    p->p_pgrp->pg_id != (pid_t)typeinfo;
			break;
		case D_PROC_PPID_ONLY:
			skip = (p->p_pptr == NULL ||
			    p->p_pptr->p_pid != (pid_t)typeinfo) &&
			    ((p->p_flag & P_TRACED) == 0 ||
			    p->p_oppid != (pid_t)typeinfo);
			break;
		case D_PROC_TTY_ONLY:
			skip = 1;
			if ((p->p_flag & P_CONTROLT) != 0 && p->p_pgrp != NULL &&
			    (s = p->p_pgrp->pg_session) != NULL &&
			    (tp = s->s_ttyp) != NULL &&
			    (uint32_t)tty_udev(tp) == typeinfo)
				skip = 0;
			break;
		case D_PROC_UID_ONLY:
			skip = p->p_ucred == NULL ||
			    p->p_ucred->cr_uid != (uid_t)typeinfo;
			break;
		case D_PROC_RUID_ONLY:
			skip = p->p_ucred == NULL ||
			    p->p_ucred->cr_ruid != (uid_t)typeinfo;
			break;
		default:		/* KDBG_ONLY: no kdebug marks here */
			skip = 1;
			break;
		}
		if (!skip)
			kbuf[n++] = p->p_pid;
		PROC_UNLOCK(p);
	}
	sx_sunlock(&allproc_lock);
	sx_sunlock(&proctree_lock);

	error = copyout(kbuf, ubuf, n * sizeof(int));
	if (error == 0)
		td->td_retval[0] = n * sizeof(int);
	free(kbuf, M_TEMP);
	return (error);
}

static int
darwin_terminate(struct thread *td, int pid)
{
	struct proc *p;
	int error;

	if (pid <= 0)
		return (EINVAL);
	if ((p = pfind(pid)) == NULL)
		return (ESRCH);
	if ((error = p_cansignal(td, p, SIGKILL)) != 0 || p == td->td_proc) {
		PROC_UNLOCK(p);
		return (error != 0 ? error : EPERM);
	}
	kern_psignal(p, SIGTERM);
	PROC_UNLOCK(p);
	td->td_retval[0] = SIGTERM;
	return (0);
}

static int
darwin_dirtycontrol(struct thread *td, int pid, int flavor, uint32_t pcontrol)
{
	struct proc *p;
	uint32_t d, set;
	int self, child, error = 0;

	p = flavor == D_PROC_DIRTYCONTROL_GET ? pfind_any(pid) : pfind(pid);
	if (p == NULL)
		return (ESRCH);
	self = p == td->td_proc;
	child = p->p_pptr == td->td_proc;
	switch (flavor) {
	case D_PROC_DIRTYCONTROL_TRACK:
		if (!self && !child && td->td_ucred->cr_uid != 0)
			error = EPERM;
		break;
	case D_PROC_DIRTYCONTROL_SET:
	case D_PROC_DIRTYCONTROL_CLEAR:
		error = p_cansignal(td, p, SIGKILL);
		break;
	case D_PROC_DIRTYCONTROL_GET:
		break;
	default:
		error = EINVAL;
		break;
	}
	_PHOLD(p);
	PROC_UNLOCK(p);
	if (error != 0)
		goto out;

	switch (flavor) {
	case D_PROC_DIRTYCONTROL_TRACK:
		/* memorystatus_dirty_track */
		if (pcontrol & ~(D_PROC_DIRTY_TRACK | D_PROC_DIRTY_ALLOW_IDLE_EXIT |
		    D_PROC_DIRTY_DEFER | D_PROC_DIRTY_LAUNCH_IN_PROGRESS |
		    D_PROC_DIRTY_DEFER_ALWAYS)) {
			error = EINVAL;
			break;
		}
		set = 0;
		if (pcontrol & D_PROC_DIRTY_TRACK)
			set |= D_P_DIRTY_TRACK;
		if (pcontrol & D_PROC_DIRTY_ALLOW_IDLE_EXIT)
			set |= D_P_DIRTY_ALLOW_IDLE_EXIT;
		if (pcontrol & D_PROC_DIRTY_DEFER)
			set |= D_P_DIRTY_DEFER;
		if (pcontrol & D_PROC_DIRTY_DEFER_ALWAYS)
			set |= D_P_DIRTY_DEFER_ALWAYS;
		if (pcontrol & D_PROC_DIRTY_LAUNCH_IN_PROGRESS)
			set |= D_P_DIRTY_LAUNCH_IN_PROGRESS;
		(void)darwin_pdata_dirty(p, set, D_P_DIRTY_TRACK |
		    D_P_DIRTY_ALLOW_IDLE_EXIT | D_P_DIRTY_DEFER |
		    D_P_DIRTY_DEFER_ALWAYS | D_P_DIRTY_LAUNCH_IN_PROGRESS);
		break;
	case D_PROC_DIRTYCONTROL_SET:
		/* memorystatus_dirty_set: only a tracked process */
		d = darwin_pdata_dirty(p, 0, 0);
		if ((d & D_P_DIRTY_TRACK) == 0) {
			error = EINVAL;
			break;
		}
		set = self ? D_P_DIRTY : D_P_DIRTY_SHUTDOWN;
		(void)darwin_pdata_dirty(p, pcontrol ? set : 0,
		    pcontrol ? 0 : set);
		break;
	case D_PROC_DIRTYCONTROL_GET:
		d = darwin_pdata_dirty(p, 0, 0);
		set = 0;
		if (d & D_P_DIRTY_TRACK)
			set |= D_PROC_DIRTY_TRACKED;
		if (d & D_P_DIRTY_ALLOW_IDLE_EXIT)
			set |= D_PROC_DIRTY_ALLOWS_IDLE_EXIT;
		if (d & D_P_DIRTY_IS_DIRTY)
			set |= D_PROC_DIRTY_IS_DIRTY;
		if (d & D_P_DIRTY_LAUNCH_IN_PROGRESS)
			set |= D_PROC_DIRTY_LAUNCH_IS_IN_PROGRESS;
		td->td_retval[0] = set;
		break;
	case D_PROC_DIRTYCONTROL_CLEAR:
		/* memorystatus_dirty_clear: launch-in-progress only */
		if (pcontrol & ~D_PROC_DIRTY_LAUNCH_IN_PROGRESS) {
			error = EINVAL;
			break;
		}
		if (pcontrol)
			(void)darwin_pdata_dirty(p, 0,
			    D_P_DIRTY_LAUNCH_IN_PROGRESS);
		break;
	}
out:
	PRELE(p);
	return (error);
}

static int
darwin_setcontrol(struct thread *td, int pid, int flavor, uint64_t arg,
    void *ubuf, uint32_t bufsize)
{
	char name[D_MAXTHREADNAMESIZE];
	int error;

	if (pid != td->td_proc->p_pid)
		return (EINVAL);
	switch (flavor) {
	case D_PROC_SELFSET_PCONTROL:
		if (arg > D_P_PCMAX)
			return (EINVAL);
		(void)darwin_pdata_pcontrol(td->td_proc, 1, (int)arg);
		return (0);
	case D_PROC_SELFSET_THREADNAME:
		if (bufsize > D_MAXTHREADNAMESIZE - 1)
			return (ENAMETOOLONG);
		memset(name, 0, sizeof(name));
		if ((error = copyin(ubuf, name, bufsize)) != 0)
			return (error);
		thread_lock(td);
		strlcpy(td->td_name, name, sizeof(td->td_name));
		thread_unlock(td);
		return (0);
	case D_PROC_SELFSET_VMRSRCOWNER:
	case D_PROC_SELFSET_DELAYIDLESLEEP:
		return (0);	/* nothing here acts on them */
	default:
		return (ENOTSUP);
	}
}

int
darwin_procinfo(struct thread *td, void *argp)
{
	register_t *a = argp;
	int callnum = (int)a[0], pid = (int)a[1], flavor = (int)a[2];
	uint64_t arg = (uint64_t)a[3];
	void *ubuf = (void *)a[4];
	uint32_t bufsize = (uint32_t)a[5];

	switch (callnum) {
	case D_CALL_LISTPIDS:
		return (darwin_listpids(td, (uint32_t)pid, (uint32_t)flavor,
		    ubuf, bufsize));
	case D_CALL_PIDINFO:
		return (darwin_pidinfo(td, pid, flavor, arg, ubuf, bufsize));
	case D_CALL_SETCONTROL:
		return (darwin_setcontrol(td, pid, flavor, arg, ubuf, bufsize));
	case D_CALL_TERMINATE:
		return (darwin_terminate(td, pid));
	case D_CALL_DIRTYCONTROL:
		return (darwin_dirtycontrol(td, pid, flavor, (uint32_t)arg));
	default:
		DARWIN_DPRINTF("pid %d: proc_info call %d pid %d flavor %d not "
		    "supported\n", td->td_proc->p_pid, callnum, pid, flavor);
		return (ENOTSUP);
	}
}
