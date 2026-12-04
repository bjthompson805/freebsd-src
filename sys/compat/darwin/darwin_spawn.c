/*
 * posix_spawn (xnu syscall 244), as xnu-7195's bsd/kern/kern_exec.c
 * posix_spawn, exec_handle_file_actions and exec_handle_port_actions, for
 * the argument block libsystem_kernel's posix_spawn() builds
 * (libsyscall/wrappers/spawn/posix_spawn.c, struct _posix_spawn_args_desc
 * in bsd/sys/spawn_internal.h).
 *
 * POSIX_SPAWN_SETEXEC acts on the caller and execs it. Otherwise a child is
 * forked sharing the caller's address space until its exec (RFMEM, as
 * vfork), and started in darwin_spawn_child(), which applies the file
 * actions and attributes as the child and execs; the caller sleeps until
 * the child reports the exec's result, then returns it, as xnu does. If
 * it failed the child is handed to its reaper and exits, so the caller
 * never sees it: xnu's "internal reap" (P_LIST_DEADPARENT). Port actions
 * are resolved in the caller's space and applied to the child's task
 * before it runs (mach.ko, mach_spawn_port_actions()).
 *
 * Where this differs from xnu (my choices):
 * - SETPGROUP, SETSID, SETSIGMASK and SETSIGDEF are applied before the
 *   exec, not after it; the process that results is the same.
 * - RESETIDS is setgid(rgid) then setuid(ruid).
 * - POSIX_SPAWN_START_SUSPENDED is ENOTSUP: mach.ko has no task_suspend.
 * - Persona and posix_cred info: EPERM unless root (as xnu), ENOTSUP for
 *   root (not implemented).
 * - Ignored: coalitions, MAC policy extensions, the subsystem root path
 *   (xnu also ignores it without an entitlement), binary preferences (the
 *   arm64 slice is always taken), ASLR, jetsam, CPU monitor, QoS clamp,
 *   role, thread limit, max address, SMT and TECS.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/fcntl.h>
#include <sys/file.h>
#include <sys/filedesc.h>
#include <sys/imgact.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/mutex.h>
#include <sys/proc.h>
#include <sys/resourcevar.h>
#include <sys/sched.h>
#include <sys/signalvar.h>
#include <sys/sx.h>
#include <sys/syscallsubr.h>
#include <sys/sysproto.h>
#include <sys/ucred.h>
#include <sys/unistd.h>

#include <compat/darwin/darwin.h>

static MALLOC_DEFINE(M_DARWIN_SPAWN, "darwin_spawn", "Darwin posix_spawn");

/* bsd/sys/spawn.h */
#define	D_POSIX_SPAWN_RESETIDS		0x0001
#define	D_POSIX_SPAWN_SETPGROUP		0x0002
#define	D_POSIX_SPAWN_SETSIGDEF		0x0004
#define	D_POSIX_SPAWN_SETSIGMASK	0x0008
#define	D_POSIX_SPAWN_SETEXEC		0x0040
#define	D_POSIX_SPAWN_START_SUSPENDED	0x0080
#define	D_POSIX_SPAWN_SETSID		0x0400
#define	D_POSIX_SPAWN_CLOEXEC_DEFAULT	0x4000

/* bsd/sys/spawn_internal.h: struct _posix_spawn_args_desc, LP64 */
struct darwin_spawn_desc {
	uint64_t	attr_size;
	uint64_t	attrp;
	uint64_t	file_actions_size;
	uint64_t	file_actions;
	uint64_t	port_actions_size;
	uint64_t	port_actions;
	uint64_t	mac_extensions_size;
	uint64_t	mac_extensions;
	uint64_t	coal_info_size;
	uint64_t	coal_info;
	uint64_t	persona_info_size;
	uint64_t	persona_info;
	uint64_t	posix_cred_info_size;
	uint64_t	posix_cred_info;
	uint64_t	subsystem_root_path_size;
	uint64_t	subsystem_root_path;
};
CTASSERT(sizeof(struct darwin_spawn_desc) == 128);

/*
 * struct _posix_spawnattr up to psa_ports: xnu copies in only that much
 * (px_sa_offset); the pointers after it come in through the descriptor.
 */
struct darwin_spawnattr {
	int16_t		psa_flags;
	int16_t		flags_padding;
	uint32_t	psa_sigdefault;		/* Darwin sigset_t */
	uint32_t	psa_sigmask;
	int32_t		psa_pgroup;
	int32_t		psa_binprefs[4];	/* NBINPREFS */
	int32_t		psa_pcontrol;
	int32_t		psa_apptype;
	uint64_t	psa_cpumonitor_percent;
	uint64_t	psa_cpumonitor_interval;
	uint64_t	psa_reserved;
	int16_t		psa_jetsam_flags;
	int16_t		short_padding;
	int32_t		psa_priority;
	int32_t		psa_memlimit_active;
	int32_t		psa_memlimit_inactive;
	uint64_t	psa_qos_clamp;
	int32_t		psa_darwin_role;
	int32_t		psa_thread_limit;
	uint64_t	psa_max_addr;
	uint8_t		psa_no_smt;
	uint8_t		psa_tecs;
	int32_t		psa_platform;
	int32_t		psa_subcpuprefs[4];
	uint32_t	psa_options;
	uint32_t	pad;			/* to psa_ports */
};
CTASSERT(offsetof(struct darwin_spawnattr, psa_apptype) == 36);
CTASSERT(offsetof(struct darwin_spawnattr, psa_options) == 128);
CTASSERT(sizeof(struct darwin_spawnattr) == 136);

/* psfa_t */
#define	D_PSFA_OPEN		0
#define	D_PSFA_CLOSE		1
#define	D_PSFA_DUP2		2
#define	D_PSFA_INHERIT		3
#define	D_PSFA_FILEPORT_DUP2	4
#define	D_PSFA_CHDIR		5
#define	D_PSFA_FCHDIR		6

#define	D_PATH_MAX		1024

/* _psfa_action_t: Darwin's mode_t is 16 bits */
struct darwin_psfa_action {
	int		type;
	int		filedes;		/* or psfaa_fileport */
	union {
		struct {
			int		oflag;
			uint16_t	mode;
			char		path[D_PATH_MAX];
		} open;
		struct {
			int		newfiledes;
		} dup2;
		struct {
			char		path[D_PATH_MAX];
		} chdir;
	};
};
CTASSERT(sizeof(struct darwin_psfa_action) == 1040);

struct darwin_psfa {			/* struct _posix_spawn_file_actions */
	int		alloc;
	int		count;
	struct darwin_psfa_action acts[];
};

/* PSF_ACTIONS_SIZE and PS_PORT_ACTIONS_SIZE: 0 on overflow */
static size_t
darwin_ps_size(uint64_t count, size_t each)
{

	if (count > (SIZE_MAX - 8) / each)
		return (0);
	return (8 + count * each);
}
#define	D_PORT_ACTION_SIZE	24	/* _ps_port_action_t */

/* What the spawning thread hands the child. */
struct darwin_spawn {
	struct darwin_spawnattr	sa;
	bool			have_sa;
	struct darwin_psfa	*fa;		/* NULL: none */
	void			*pa;		/* port actions, mach.ko's */
	int			npa;
	const char		*path;		/* the caller's addresses */
	char			**argv;
	char			**envp;
	int			error;		/* the child's result */
	bool			done;
};

static struct mtx darwin_spawn_mtx;
MTX_SYSINIT(darwin_spawn, &darwin_spawn_mtx, "darwin spawn", MTX_DEF);

static int
darwin_spawn_file_actions(struct thread *td, struct darwin_psfa *fa,
    int psa_flags)
{
	struct darwin_psfa_action *act;
	struct filedesc *fdp;
	struct fchdir_args fca;
	int error = 0, fd, i, j, nfd, origfd, keep;

	for (i = 0; i < fa->count && error == 0; i++) {
		act = &fa->acts[i];
		switch (act->type) {
		case D_PSFA_OPEN:
			act->open.path[D_PATH_MAX - 1] = '\0';
			error = kern_openat(td, AT_FDCWD, act->open.path,
			    UIO_SYSSPACE, darwin_spawn_oflags(act->open.oflag),
			    act->open.mode);
			if (error != 0)
				break;
			origfd = td->td_retval[0];
			if (origfd == act->filedes)
				break;
			error = kern_dup(td, FDDUP_FIXED, 0, origfd,
			    act->filedes);
			if (error == 0)
				error = kern_close(td, origfd);
			break;
		case D_PSFA_DUP2:
			error = kern_dup(td, FDDUP_FIXED, 0, act->filedes,
			    act->dup2.newfiledes);
			break;
		case D_PSFA_CLOSE:
			error = kern_close(td, act->filedes);
			break;
		case D_PSFA_INHERIT:
			/* the fd must exist; it loses close-on-exec */
			error = kern_fcntl(td, act->filedes, F_GETFD, 0);
			if (error == 0)
				error = kern_fcntl(td, act->filedes, F_SETFD,
				    td->td_retval[0] & ~FD_CLOEXEC);
			break;
		case D_PSFA_CHDIR:
			act->chdir.path[D_PATH_MAX - 1] = '\0';
			error = kern_chdir(td, act->chdir.path, UIO_SYSSPACE);
			break;
		case D_PSFA_FCHDIR:
			fca.fd = act->filedes;
			error = sys_fchdir(td, &fca);
			break;
		case D_PSFA_FILEPORT_DUP2:
			/* fileports are not implemented (fileport_makeport) */
			DARWIN_DPRINTF("pid %d: posix_spawn fileport action "
			    "not supported\n", td->td_proc->p_pid);
			error = ENOTSUP;
			break;
		default:
			error = EINVAL;
			break;
		}
	}
	if (error != 0 || (psa_flags & D_POSIX_SPAWN_CLOEXEC_DEFAULT) == 0)
		return (error);

	/*
	 * POSIX_SPAWN_CLOEXEC_DEFAULT: every descriptor the actions do not
	 * name is closed on exec; a named one keeps its own flag (xnu's
	 * fdexec closes UF_INHERIT ones only if they are UF_EXCLOSE too).
	 */
	fdp = td->td_proc->p_fd;
	FILEDESC_XLOCK(fdp);
	nfd = fdp->fd_nfiles;
	for (fd = 0; fd < nfd; fd++) {
		if (fdp->fd_ofiles[fd].fde_file == NULL)
			continue;
		keep = 0;
		for (j = 0; j < fa->count && !keep; j++) {
			act = &fa->acts[j];
			switch (act->type) {
			case D_PSFA_DUP2:
			case D_PSFA_FILEPORT_DUP2:
				keep = act->dup2.newfiledes == fd;
				break;
			case D_PSFA_OPEN:
			case D_PSFA_INHERIT:
				keep = act->filedes == fd;
				break;
			}
		}
		if (!keep)
			fdp->fd_ofiles[fd].fde_flags |= UF_EXCLOSE;
	}
	FILEDESC_XUNLOCK(fdp);
	return (0);
}

/* Everything before the exec: file actions, then the attributes. */
static int
darwin_spawn_prepare(struct thread *td, struct darwin_spawn *sp)
{
	struct darwin_spawnattr *sa = &sp->sa;
	struct setpgid_args spa;
	struct setsid_args ssa;
	struct setuid_args sua;
	struct setgid_args sga;
	struct sigaction dfl;
	sigset_t set;
	int error, flags, sig;

	flags = sp->have_sa ? sa->psa_flags : 0;
	if (sp->fa != NULL &&
	    (error = darwin_spawn_file_actions(td, sp->fa, flags)) != 0)
		return (error);
	if (!sp->have_sa)
		return (0);

	if (flags & D_POSIX_SPAWN_RESETIDS) {
		sga.gid = td->td_ucred->cr_rgid;
		if ((error = sys_setgid(td, &sga)) != 0)
			return (error);
		sua.uid = td->td_ucred->cr_ruid;
		if ((error = sys_setuid(td, &sua)) != 0)
			return (error);
	}
	if (flags & D_POSIX_SPAWN_SETPGROUP) {
		spa.pid = 0;
		spa.pgid = sa->psa_pgroup;
		if ((error = sys_setpgid(td, &spa)) != 0)
			return (error);
	}
	if (flags & D_POSIX_SPAWN_SETSID) {
		if ((error = sys_setsid(td, &ssa)) != 0)
			return (error);
	}
	if (flags & D_POSIX_SPAWN_SETSIGMASK) {
		SIGEMPTYSET(set);
		set.__bits[0] = sa->psa_sigmask;
		kern_sigprocmask(td, SIG_SETMASK, &set, NULL, 0);
	}
	if (flags & D_POSIX_SPAWN_SETSIGDEF) {
		memset(&dfl, 0, sizeof(dfl));
		dfl.sa_handler = SIG_DFL;
		for (sig = 1; sig < 32; sig++)
			if (sa->psa_sigdefault & (1u << (sig - 1)))
				(void)kern_sigaction(td, sig, &dfl, NULL, 0);
	}
	return (0);
}

static int
darwin_spawn_exec(struct thread *td, struct darwin_spawn *sp)
{
	struct execve_args ea;
	int error;

	ea.fname = sp->path;
	ea.argv = sp->argv;
	ea.envv = sp->envp;
	error = sys_execve(td, &ea);
	return (error == EJUSTRETURN ? 0 : error);
}

/*
 * The child's first code, in its own context (cpu_fork_kthread_handler):
 * fork_exit() returns it to the new image through userret() afterwards.
 */
static void
darwin_spawn_child(void *arg)
{
	struct darwin_spawn *sp = arg;
	struct thread *td = curthread;
	struct proc *p = td->td_proc;
	int error;

	error = sp->error;		/* the parent's port actions */
	if (error == 0)
		error = darwin_spawn_prepare(td, sp);
	if (error == 0)
		error = darwin_spawn_exec(td, sp);

	mtx_lock(&darwin_spawn_mtx);
	sp->error = error;
	sp->done = true;
	wakeup(sp);
	mtx_unlock(&darwin_spawn_mtx);
	/* sp is the parent's and may be gone now */

	if (error == 0)
		return;
	/* xnu's internal reap: the caller never sees this child */
	sx_xlock(&proctree_lock);
	PROC_LOCK(p);
	proc_reparent(p, p->p_reaper, true);
	PROC_UNLOCK(p);
	sx_xunlock(&proctree_lock);
	exit1(td, 1, 0);
}

/* posix_spawn(pid, path, adesc, argv, envp) */
int
darwin_posix_spawn(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct darwin_spawn_desc ad;
	struct darwin_spawn *sp;
	struct fork_req fr;
	struct proc *p = td->td_proc, *p2;
	struct thread *td2;
	size_t maxsize;
	rlim_t maxfa;
	int error, pid;

	/* xnu: not from a vfork child */
	if (p->p_flag & P_PPWAIT)
		return (EINVAL);

	sp = malloc(sizeof(*sp), M_DARWIN_SPAWN, M_WAITOK | M_ZERO);
	sp->path = (const char *)a[1];
	sp->argv = (char **)a[3];
	sp->envp = (char **)a[4];
	memset(&ad, 0, sizeof(ad));
	if (a[2] != 0 &&
	    (error = copyin((void *)a[2], &ad, sizeof(ad))) != 0)
		goto out;

	if (ad.attr_size != 0) {
		if ((error = copyin((void *)ad.attrp, &sp->sa,
		    sizeof(sp->sa))) != 0)
			goto out;
		sp->have_sa = true;
	}
	if (ad.file_actions_size != 0) {
		maxfa = MIN(lim_cur(td, RLIMIT_NOFILE), maxfilesperproc);
		maxsize = darwin_ps_size(maxfa,
		    sizeof(struct darwin_psfa_action));
		if (ad.file_actions_size <
		    darwin_ps_size(1, sizeof(struct darwin_psfa_action)) ||
		    maxsize == 0 || ad.file_actions_size > maxsize) {
			error = EINVAL;
			goto out;
		}
		sp->fa = malloc(ad.file_actions_size, M_DARWIN_SPAWN,
		    M_WAITOK);
		if ((error = copyin((void *)ad.file_actions, sp->fa,
		    ad.file_actions_size)) != 0)
			goto out;
		if (sp->fa->count < 0 || darwin_ps_size(sp->fa->count,
		    sizeof(struct darwin_psfa_action)) !=
		    ad.file_actions_size) {
			error = EINVAL;
			goto out;
		}
	}
	if (ad.port_actions_size != 0) {
		int hdr[2];

		if (ad.port_actions_size <
		    darwin_ps_size(1, D_PORT_ACTION_SIZE) ||
		    ad.port_actions_size > PAGE_SIZE) {
			error = EINVAL;
			goto out;
		}
		sp->pa = malloc(ad.port_actions_size, M_DARWIN_SPAWN,
		    M_WAITOK);
		if ((error = copyin((void *)ad.port_actions, sp->pa,
		    ad.port_actions_size)) != 0)
			goto out;
		memcpy(hdr, sp->pa, sizeof(hdr));
		if (hdr[1] < 0 || darwin_ps_size(hdr[1], D_PORT_ACTION_SIZE) !=
		    ad.port_actions_size) {
			error = EINVAL;
			goto out;
		}
		sp->npa = hdr[1];
	}
	if (ad.persona_info_size != 0 || ad.posix_cred_info_size != 0) {
		error = td->td_ucred->cr_uid == 0 ? ENOTSUP : EPERM;
		DARWIN_DPRINTF("pid %d: posix_spawn persona/cred info: %d\n",
		    p->p_pid, error);
		goto out;
	}
	if (sp->have_sa &&
	    (sp->sa.psa_flags & D_POSIX_SPAWN_START_SUSPENDED)) {
		DARWIN_DPRINTF("pid %d: posix_spawn START_SUSPENDED not "
		    "supported\n", p->p_pid);
		error = ENOTSUP;
		goto out;
	}

	if (sp->have_sa && (sp->sa.psa_flags & D_POSIX_SPAWN_SETEXEC)) {
		if (sp->npa > 0 || sp->sa.psa_apptype != 0) {
			error = mach_spawn_port_actions(p, sp->pa == NULL ?
			    NULL : (char *)sp->pa + 8, sp->npa,
			    sp->sa.psa_apptype);
			if (error != 0)
				goto out;
		}
		error = darwin_spawn_prepare(td, sp);
		if (error == 0) {
			error = darwin_spawn_exec(td, sp);
			if (error == 0)
				error = EJUSTRETURN;
		}
		goto out;
	}

	bzero(&fr, sizeof(fr));
	fr.fr_flags = RFFDG | RFPROC | RFMEM | RFSTOPPED;
	fr.fr_procp = &p2;
	if ((error = fork1(td, &fr)) != 0)
		goto out;
	pid = p2->p_pid;
	td2 = FIRST_THREAD_IN_PROC(p2);
	if (sp->npa > 0 || (sp->have_sa && sp->sa.psa_apptype != 0))
		sp->error = mach_spawn_port_actions(p2, sp->pa == NULL ? NULL :
		    (char *)sp->pa + 8, sp->npa,
		    sp->have_sa ? sp->sa.psa_apptype : 0);
	cpu_fork_kthread_handler(td2, darwin_spawn_child, sp);
	thread_lock(td2);
	TD_SET_CAN_RUN(td2);
	sched_add(td2, SRQ_BORING);

	mtx_lock(&darwin_spawn_mtx);
	while (!sp->done)
		msleep(sp, &darwin_spawn_mtx, 0, "dspawn", 0);
	mtx_unlock(&darwin_spawn_mtx);
	error = sp->error;
	/* xnu copies the pid out even when the spawn failed */
	if (a[0] != 0)
		(void)copyout(&pid, (void *)a[0], sizeof(pid));
	if (error == 0)
		td->td_retval[0] = 0;

out:
	free(sp->fa, M_DARWIN_SPAWN);
	free(sp->pa, M_DARWIN_SPAWN);
	free(sp, M_DARWIN_SPAWN);
	return (error);
}
