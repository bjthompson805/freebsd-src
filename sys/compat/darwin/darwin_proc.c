/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Darwin process and signal calls: sigprocmask with Darwin's 32-bit sigset_t,
 * abort/terminate_with_payload, proc_info (the flavors in use), and paths as a
 * Darwin process sees them (inside the Darwin root). Behavior follows xnu's
 * bsd/kern/{kern_sig,kern_exit,proc_info}.c.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/mutex.h>
#include <sys/proc.h>
#include <sys/resource.h>
#include <sys/rwlock.h>
#include <sys/sched.h>
#include <sys/signalvar.h>
#include <sys/syscallsubr.h>
#include <sys/time.h>
#include <sys/unistd.h>
#include <sys/wait.h>
#include <sys/vnode.h>

#include <vm/vm.h>
#include <vm/vm_param.h>
#include <vm/pmap.h>
#include <vm/vm_map.h>
#include <vm/vm_object.h>

#include <compat/darwin/darwin.h>

/*
 * A path as a Darwin process sees it: files inside the Darwin root lose the
 * root's prefix (/compat/darwin/usr/lib/dyld -> /usr/lib/dyld).
 */
const char *
darwin_path_view(const char *path)
{
	size_t n = strlen(darwin_emul_path);

	if (n > 1 && strncmp(path, darwin_emul_path, n) == 0 && path[n] == '/')
		return (path + n);
	return (path);
}

/* sigprocmask(how, mask, omask): signals 1-32 are numbered as FreeBSD's. */
int
darwin_sigprocmask(struct thread *td, void *argp)
{
	register_t *a = argp;
	sigset_t set, oset;
	uint32_t dset;
	int error;

	if (a[1] != 0) {
		if ((error = copyin((void *)a[1], &dset, sizeof(dset))) != 0)
			return (error);
		SIGEMPTYSET(set);
		set.__bits[0] = dset;
	}
	error = kern_sigprocmask(td, (int)a[0], a[1] != 0 ? &set : NULL,
	    &oset, 0);
	if (error == 0 && a[2] != 0) {
		dset = oset.__bits[0];
		error = copyout(&dset, (void *)a[2], sizeof(dset));
	}
	return (error);
}

static void
darwin_log_reason(struct thread *td, const char *what, uint32_t ns,
    uint64_t code, void *ustr)
{
	char *msg = malloc(1024, M_TEMP, M_WAITOK | M_ZERO);

	if (ustr == NULL || copyinstr(ustr, msg, 1024, NULL) != 0)
		strlcpy(msg, "", 1024);
	printf("darwin: pid %d (%s): %s, namespace %u code %#jx: %s\n",
	    td->td_proc->p_pid, td->td_proc->p_comm, what, ns,
	    (uintmax_t)code, msg);
	free(msg, M_TEMP);
}

/* abort_with_payload(ns, code, payload, size, string, flags): SIGABRT to self. */
int
darwin_abort_with_payload(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct proc *p = td->td_proc;

	darwin_log_reason(td, "abort_with_payload", (uint32_t)a[0],
	    (uint64_t)a[1], (void *)a[4]);
	PROC_LOCK(p);
	tdsignal(td, SIGABRT);
	PROC_UNLOCK(p);
	return (0);
}

/* terminate_with_payload(pid, ns, code, payload, size, string, flags): SIGKILL. */
int
darwin_terminate_with_payload(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct proc *p;
	int error;

	darwin_log_reason(td, "terminate_with_payload", (uint32_t)a[1],
	    (uint64_t)a[2], (void *)a[5]);
	if ((p = pfind((pid_t)a[0])) == NULL)
		return (ESRCH);
	error = p_cansignal(td, p, SIGKILL);
	if (error == 0)
		kern_psignal(p, SIGKILL);
	PROC_UNLOCK(p);
	return (error);
}

/* ---- proc_info(callnum, pid, flavor, arg, buffer, buffersize) ---- */

#define	D_PROC_INFO_CALL_PIDINFO	2
#define	D_PROC_PIDPATHINFO		11
#define	D_PROC_PIDREGIONPATH		31
#define	D_MAXPATHLEN			1024

struct darwin_proc_regionpath {
	uint64_t	prpo_addr;
	uint64_t	prpo_regionlength;
	char		prpo_path[D_MAXPATHLEN];
};

/* The vnode behind the mapping at addr, if any (referenced), and its range. */
static struct vnode *
darwin_region_vnode(struct proc *p, vm_offset_t addr, vm_offset_t *startp,
    vm_offset_t *endp)
{
	vm_map_t map = &p->p_vmspace->vm_map;
	vm_map_entry_t entry;
	vm_object_t obj, lobj, tobj;
	struct vnode *vp = NULL;

	vm_map_lock_read(map);
	if (!vm_map_lookup_entry(map, addr, &entry) ||
	    (entry->eflags & MAP_ENTRY_IS_SUB_MAP) != 0) {
		vm_map_unlock_read(map);
		return (NULL);
	}
	*startp = entry->start;
	*endp = entry->end;
	obj = entry->object.vm_object;
	if (obj != NULL) {
		VM_OBJECT_RLOCK(obj);
		for (lobj = obj; (tobj = lobj->backing_object) != NULL;
		    lobj = tobj) {
			VM_OBJECT_RLOCK(tobj);
			if (lobj != obj)
				VM_OBJECT_RUNLOCK(lobj);
		}
		vp = vm_object_vnode(lobj);
		if (vp != NULL)
			vref(vp);
		if (lobj != obj)
			VM_OBJECT_RUNLOCK(lobj);
		VM_OBJECT_RUNLOCK(obj);
	}
	vm_map_unlock_read(map);
	return (vp);
}

static int
darwin_vnode_path(struct vnode *vp, char *buf, size_t len)
{
	char *path, *freepath;
	int error;

	error = vn_fullpath(vp, &path, &freepath);
	if (error != 0)
		return (error);
	if (strlcpy(buf, darwin_path_view(path), len) >= len)
		error = ENAMETOOLONG;
	free(freepath, M_TEMP);
	return (error);
}

int
darwin_proc_info(struct thread *td, void *argp)
{
	register_t *a = argp;
	int callnum = (int)a[0], pid = (int)a[1], flavor = (int)a[2];
	uint64_t arg = (uint64_t)a[3];
	void *ubuf = (void *)a[4];
	int ubufsize = (int)a[5];
	struct proc *p = td->td_proc;
	struct darwin_proc_regionpath *rp;
	struct vnode *vp;
	vm_offset_t start, end;
	int error;

	/* the caller's own path and regions here, the rest in darwin_procinfo.c */
	if (callnum != D_PROC_INFO_CALL_PIDINFO || pid != p->p_pid ||
	    (flavor != D_PROC_PIDREGIONPATH && flavor != D_PROC_PIDPATHINFO))
		return (darwin_procinfo(td, argp));
	switch (flavor) {
	case D_PROC_PIDREGIONPATH:
		if (ubufsize < (int)sizeof(*rp))
			return (ENOMEM);
		vp = darwin_region_vnode(p, (vm_offset_t)arg, &start, &end);
		if (vp == NULL)
			return (EINVAL);
		rp = malloc(sizeof(*rp), M_TEMP, M_WAITOK | M_ZERO);
		rp->prpo_addr = start;
		rp->prpo_regionlength = end - start;
		error = darwin_vnode_path(vp, rp->prpo_path,
		    sizeof(rp->prpo_path));
		vrele(vp);
		if (error == 0)
			error = copyout(rp, ubuf, sizeof(*rp));
		free(rp, M_TEMP);
		if (error == 0)
			td->td_retval[0] = sizeof(*rp);
		return (error);
	case D_PROC_PIDPATHINFO: {
		char *buf;

		if (p->p_textvp == NULL)
			return (ESRCH);
		buf = malloc(D_MAXPATHLEN, M_TEMP, M_WAITOK | M_ZERO);
		error = darwin_vnode_path(p->p_textvp, buf, D_MAXPATHLEN);
		if (error == 0)
			error = copyout(buf, ubuf, MIN((size_t)ubufsize,
			    strlen(buf) + 1));
		free(buf, M_TEMP);
		return (error);
	}
	default:
		DARWIN_DPRINTF("pid %d: proc_info flavor %d not supported\n",
		    p->p_pid, flavor);
		return (ENOTSUP);
	}
}

/* ---- fork, vfork ---- */

/*
 * libsystem_kernel's __fork and vfork (disassembled from the installed
 * dylib) tell parent from child by x1: 0 in the parent, nonzero in the
 * child, which then returns 0 itself. FreeBSD's cpu_fork gives the child
 * x0 = x1 = 0, so the child is made stopped, gets x1 = 1, and is started
 * here (as linux_fork does). vfork shares the address space until exec or
 * exit, as xnu's and FreeBSD's do.
 */
static int
darwin_fork_common(struct thread *td, int flags)
{
	struct fork_req fr;
	struct proc *p2;
	struct thread *td2;
	int error;

	bzero(&fr, sizeof(fr));
	fr.fr_flags = flags | RFSTOPPED;
	fr.fr_procp = &p2;
	if ((error = fork1(td, &fr)) != 0)
		return (error);
	td2 = FIRST_THREAD_IN_PROC(p2);
	td2->td_frame->tf_x[0] = 0;
	td2->td_frame->tf_x[1] = 1;
	td->td_retval[0] = p2->p_pid;
	td->td_retval[1] = 0;
	thread_lock(td2);
	TD_SET_CAN_RUN(td2);
	sched_add(td2, SRQ_BORING);
	return (0);
}

int
darwin_fork(struct thread *td, void *args __unused)
{

	return (darwin_fork_common(td, RFFDG | RFPROC));
}

int
darwin_vfork(struct thread *td, void *args __unused)
{

	return (darwin_fork_common(td, RFFDG | RFPROC | RFMEM | RFPPWAIT));
}

/*
 * reboot(howto, msg): refused for everyone, root included (my choice). A
 * Darwin program has no business rebooting the FreeBSD host, and launchd
 * acting as the system launchd (not process 1) ends its shutdown with it.
 * xnu answers EPERM to a non-root caller.
 */
int
darwin_reboot(struct thread *td, void *argp)
{
	register_t *a = argp;

	DARWIN_DPRINTF("pid %d (%s): reboot(%#lx) refused\n",
	    td->td_proc->p_pid, td->td_proc->p_comm, (u_long)a[0]);
	return (EPERM);
}

/* SDK sys/ptrace.h */
#define	D_PT_DENY_ATTACH	31

/*
 * ptrace(req, pid, addr, data). Only PT_DENY_ATTACH, as xnu mach_process.c:
 * a traced caller exits with W_EXITCODE(ENOTSUP, 0); otherwise the process
 * can no longer be attached (xnu P_LNOATTACH, here FreeBSD's P2_NOTRACE,
 * what procctl PROC_TRACE_CTL_DISABLE sets; like P_LNOATTACH it outlives
 * exec). The other requests (debuggers' part) are refused with ENOTSUP
 * and logged, my choice: no Darwin debugger runs here.
 */
int
darwin_ptrace(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct proc *p = td->td_proc;

	if ((int)a[0] != D_PT_DENY_ATTACH) {
		DARWIN_DPRINTF("pid %d (%s): ptrace(%d) not translated\n",
		    p->p_pid, p->p_comm, (int)a[0]);
		return (ENOTSUP);
	}
	PROC_LOCK(p);
	if ((p->p_flag & P_TRACED) != 0) {
		PROC_UNLOCK(p);
		exit1(td, ENOTSUP, 0);
		/* NOTREACHED */
	}
	p->p_flag2 |= P2_NOTRACE;
	PROC_UNLOCK(p);
	return (0);
}

/* ---- wait4, getrusage ---- */

/* SDK sys/wait.h */
#define	D_WNOHANG	0x01
#define	D_WUNTRACED	0x02
#define	D_WCONTINUED	0x10

/* SDK sys/resource.h: FreeBSD's field order, with Darwin's timeval */
struct darwin_rusage {
	struct darwin_timeval ru_utime;
	struct darwin_timeval ru_stime;
	int64_t		ru_long[14];	/* ru_maxrss .. ru_nivcsw */
};
CTASSERT(sizeof(struct darwin_rusage) == 144);

static int
darwin_rusage_out(const struct rusage *ru, void *uaddr)
{
	struct darwin_rusage dru;

	memset(&dru, 0, sizeof(dru));
	darwin_timeval_out(&ru->ru_utime, &dru.ru_utime);
	darwin_timeval_out(&ru->ru_stime, &dru.ru_stime);
	memcpy(dru.ru_long, &ru->ru_maxrss, sizeof(dru.ru_long));
	/* xnu's ru_maxrss is bytes (resident_size_max), FreeBSD's KiB. */
	dru.ru_long[0] = ru->ru_maxrss * 1024;
	return (copyout(&dru, uaddr, sizeof(dru)));
}

/*
 * wait4(pid, status, options, rusage), wait4_nocancel. xnu's wait4 acts on
 * WNOHANG, WUNTRACED and WCONTINUED and ignores other bits (kern_exit.c);
 * FreeBSD's would refuse them. A continued child is W_STOPCODE(SIGCONT)
 * (0x137f) on Darwin, 0x13 on FreeBSD; the other encodings are the same.
 */
int
darwin_wait4(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct rusage ru;
	int error, opts, status;

	opts = ((int)a[2] & D_WNOHANG ? WNOHANG : 0) |
	    ((int)a[2] & D_WUNTRACED ? WUNTRACED : 0) |
	    ((int)a[2] & D_WCONTINUED ? WCONTINUED : 0);
	status = 0;
	error = kern_wait(td, (pid_t)a[0], &status, opts,
	    a[3] != 0 ? &ru : NULL);
	if (error != 0 || td->td_retval[0] == 0)
		return (error);
	if (status == 0x13)
		status = 0x13 << 8 | 0177;
	if (a[1] != 0)
		error = copyout(&status, (void *)a[1], sizeof(status));
	if (error == 0 && a[3] != 0)
		error = darwin_rusage_out(&ru, (void *)a[3]);
	return (error);
}

/*
 * waitid(idtype, id, infop, options), waitid_nocancel, as xnu-7195's
 * waitid_nocancel: Darwin's option bits (WNOHANG 1, WEXITED 4, WSTOPPED 8,
 * WCONTINUED 0x10, WNOWAIT 0x20; none, or any other, is EINVAL), idtypes
 * P_ALL 0, P_PID 1, P_PGID 2, a return of 0 (not the pid), and infop left
 * alone when WNOHANG finds nothing. Darwin's siginfo_t matches FreeBSD's
 * up to si_value; si_band and the padding are 0 for a child's state.
 */
struct darwin_siginfo {			/* FreeBSD's si_band is a macro */
	int32_t		dsi_signo;
	int32_t		dsi_errno;
	int32_t		dsi_code;
	int32_t		dsi_pid;
	uint32_t	dsi_uid;
	int32_t		dsi_status;
	uint64_t	dsi_addr;
	uint64_t	dsi_value;
	int64_t		dsi_band;
	uint64_t	dsi_pad[7];
};
CTASSERT(sizeof(struct darwin_siginfo) == 104);

int
darwin_waitid(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct darwin_siginfo ds;
	siginfo_t si;
	idtype_t idtype;
	int dopts = (int)a[3], opts, status, error;

	if (dopts == 0 || (dopts & ~(0x01 | 0x04 | 0x08 | 0x10 | 0x20)) != 0)
		return (EINVAL);
	switch ((int)a[0]) {
	case 0:
		idtype = P_ALL;
		break;
	case 1:
		idtype = P_PID;
		break;
	case 2:
		idtype = P_PGID;
		break;
	default:
		return (EINVAL);
	}
	if (idtype != P_ALL && (int)a[1] < 0)
		return (EINVAL);
	opts = (dopts & 0x01 ? WNOHANG : 0) | (dopts & 0x04 ? WEXITED : 0) |
	    (dopts & 0x08 ? WSTOPPED : 0) | (dopts & 0x10 ? WCONTINUED : 0) |
	    (dopts & 0x20 ? WNOWAIT : 0);
	memset(&si, 0, sizeof(si));
	error = kern_wait6(td, idtype, (id_t)(int)a[1], &status, opts, NULL,
	    &si);
	if (error != 0)
		return (error);
	if (td->td_retval[0] != 0 && a[2] != 0) {
		memset(&ds, 0, sizeof(ds));
		ds.dsi_signo = si.si_signo;
		ds.dsi_errno = si.si_errno;
		ds.dsi_code = si.si_code;
		ds.dsi_pid = si.si_pid;
		ds.dsi_uid = si.si_uid;
		ds.dsi_status = si.si_status;
		ds.dsi_addr = (uintptr_t)si.si_addr;
		ds.dsi_value = (uintptr_t)si.si_value.sival_ptr;
		error = copyout(&ds, (void *)a[2], sizeof(ds));
	}
	td->td_retval[0] = 0;
	return (error);
}

/* getrusage(who, rusage) */
int
darwin_getrusage(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct rusage ru;
	int error;

	error = kern_getrusage(td, (int)a[0], &ru);
	if (error != 0)
		return (error);
	/*
	 * xnu keeps the exact peak; FreeBSD samples it at statclock ticks, so
	 * a short-lived process can read 0. Raise RUSAGE_SELF's to at least
	 * the resident size now, computed as statclock does (KiB).
	 */
	if ((int)a[0] == RUSAGE_SELF) {
		long rss;

		rss = vmspace_resident_count(td->td_proc->p_vmspace) *
		    (PAGE_SIZE / 1024);
		if (ru.ru_maxrss < rss)
			ru.ru_maxrss = rss;
	}
	error = darwin_rusage_out(&ru, (void *)a[1]);
	return (error);
}

/* ---- signals with Darwin's 32-bit sigset_t ---- */

/* sigpending(set) */
int
darwin_sigpending(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct proc *p = td->td_proc;
	sigset_t pending;
	uint32_t dset;

	PROC_LOCK(p);
	pending = p->p_sigqueue.sq_signals;
	SIGSETOR(pending, td->td_sigqueue.sq_signals);
	PROC_UNLOCK(p);
	dset = pending.__bits[0];
	return (copyout(&dset, (void *)a[0], sizeof(dset)));
}

/* sigsuspend(mask), sigsuspend_nocancel: the mask is passed by value. */
int
darwin_sigsuspend(struct thread *td, void *argp)
{
	register_t *a = argp;
	sigset_t set;

	SIGEMPTYSET(set);
	set.__bits[0] = (uint32_t)a[0];
	return (kern_sigsuspend(td, set));
}

/* ---- interval timers (ITIMER_REAL/VIRTUAL/PROF are 0, 1, 2 on both) ---- */

static int
darwin_itimerval_out(const struct itimerval *itv, void *uaddr)
{
	struct darwin_timeval dtv[2];

	darwin_timeval_out(&itv->it_interval, &dtv[0]);
	darwin_timeval_out(&itv->it_value, &dtv[1]);
	return (copyout(dtv, uaddr, sizeof(dtv)));
}

/* setitimer(which, itv, oitv) */
int
darwin_setitimer(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct itimerval itv, oitv;
	int error;

	if (a[1] == 0) {
		/* xnu (kern_time.c): a NULL new value only reads the old one */
		error = kern_getitimer(td, (u_int)a[0], &oitv);
	} else {
		error = darwin_timeval_in((void *)a[1], &itv.it_interval);
		if (error == 0)
			error = darwin_timeval_in(
			    (const struct darwin_timeval *)a[1] + 1,
			    &itv.it_value);
		if (error == 0)
			error = kern_setitimer(td, (u_int)a[0], &itv, &oitv);
	}
	if (error == 0 && a[2] != 0)
		error = darwin_itimerval_out(&oitv, (void *)a[2]);
	return (error);
}

/* getitimer(which, itv) */
int
darwin_getitimer(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct itimerval itv;
	int error;

	error = kern_getitimer(td, (u_int)a[0], &itv);
	if (error == 0)
		error = darwin_itimerval_out(&itv, (void *)a[1]);
	return (error);
}
