/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Darwin (macOS) arm64 ABI: the sysentvec Mach-O processes run under.
 *
 * Darwin enters the kernel with `svc #0x80` and the call number in x16:
 * x16 >= 0 is a BSD syscall, x16 < 0 is Mach trap -x16, x16 == 0 is the
 * indirect syscall(2) with the number in x0. BSD errors come back as they do
 * on FreeBSD (carry set, errno in x0), with Darwin's errno numbers.
 *
 * Mach traps reuse the handlers of options COMPAT_MACH (NextBSD), found
 * through the FreeBSD syscall slots it registered (sysctl mach.syscall.*).
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/exec.h>
#include <sys/fcntl.h>
#include <sys/filedesc.h>
#include <sys/imgact.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/mutex.h>
#include <sys/namei.h>
#include <sys/proc.h>
#include <sys/vnode.h>
#include <sys/signalvar.h>
#include <sys/syscall.h>
#include <sys/sysctl.h>
#include <sys/sysent.h>

#include <vm/vm.h>
#include <vm/vm_param.h>
#include <vm/pmap.h>
#include <vm/vm_map.h>

#include <machine/armreg.h>
#include <machine/frame.h>
#include <machine/pcb.h>

#include <sys/mach/mk_timer.h>

#include <compat/darwin/darwin.h>

int darwin_debug = 0;
int darwin_nodyld = 0;

static SYSCTL_NODE(_compat, OID_AUTO, darwin, CTLFLAG_RW | CTLFLAG_MPSAFE, 0,
    "Darwin (macOS) binary compatibility");
SYSCTL_INT(_compat_darwin, OID_AUTO, debug, CTLFLAG_RWTUN, &darwin_debug, 0,
    "Log Mach-O execs and unimplemented Darwin calls");
SYSCTL_INT(_compat_darwin, OID_AUTO, nodyld, CTLFLAG_RWTUN, &darwin_nodyld, 0,
    "Testing: ignore LC_LOAD_DYLINKER and enter LC_MAIN directly");

/*
 * The Darwin root: absolute paths of Darwin processes are looked up here
 * first and then in /, as /compat/linux is for Linux ones (pwd_altroot).
 */
char darwin_emul_path[MAXPATHLEN] = "/compat/darwin";
SYSCTL_STRING(_compat_darwin, OID_AUTO, emul_path, CTLFLAG_RWTUN,
    darwin_emul_path, MAXPATHLEN, "Darwin root (dyld, /usr/lib, /System)");

static struct sysent darwin_sysent[DARWIN_SYS_SIZE];
static const char *darwin_syscallnames[DARWIN_SYS_SIZE];

/*
 * FreeBSD errno -> Darwin errno, where they differ (from both errno.h files).
 * DARWIN_ERRNO(e) carries a Darwin errno FreeBSD has no counterpart for
 * (EBADEXEC) through unchanged.
 */
int
darwin_errno(int error)
{
	if (error >= DARWIN_ERRNO(0))
		return (error - DARWIN_ERRNO(0));
	switch (error) {
	case EIDRM:		return (90);
	case ENOMSG:		return (91);
	case ECANCELED:		return (89);
	case EILSEQ:		return (92);
	case ENOATTR:		return (93);
	case EDOOFUS:		return (EINVAL);
	case EBADMSG:		return (94);
	case EMULTIHOP:		return (95);
	case ENOLINK:		return (97);
	case EPROTO:		return (100);
	case ENOTCAPABLE:	return (107);
	case ECAPMODE:		return (EPERM);
	case ENOTRECOVERABLE:	return (104);
	case EOWNERDEAD:	return (105);
	case EINTEGRITY:	return (EIO);
	/*
	 * FreeBSD's EOPNOTSUPP is 45, Darwin's ENOTSUP; Darwin's EOPNOTSUPP
	 * is 102. 45 is kept until a caller shows which one it expects.
	 */
	default:		return (error);
	}
}

static int
darwin_nosys(struct thread *td, void *args __unused)
{
	static struct timeval last;
	static int count;
	u_int code = td->td_sa.code;

	/* With compat.darwin.debug every call is logged, else 20 a second. */
	if (darwin_debug || ppsratecheck(&last, &count, 20)) {
		if (code >= DARWIN_MACH_BASE && code < DARWIN_SYS_SIZE)
			printf("darwin: pid %d (%s): unimplemented Mach trap "
			    "-%u\n", td->td_proc->p_pid, td->td_proc->p_comm,
			    code - DARWIN_MACH_BASE);
		else
			printf("darwin: pid %d (%s): unimplemented syscall "
			    "%d\n", td->td_proc->p_pid, td->td_proc->p_comm,
			    (int)td->td_sa.original_code);
	}
	/*
	 * A Mach trap returns a kern_return_t. libsyscall falls back from a
	 * _kernelrpc_* trap to its MIG routine (served by mach.ko) when the
	 * trap answers MACH_SEND_INVALID_DEST, as for a kernel without that
	 * trap; so that is the answer here (my choice: xnu's kern_invalid
	 * gives KERN_INVALID_ARGUMENT, but macOS has every trap).
	 */
	if (code >= DARWIN_MACH_BASE && code < DARWIN_SYS_SIZE) {
		td->td_retval[0] = 0x10000003;	/* MACH_SEND_INVALID_DEST */
		return (0);
	}
	return (ENOSYS);
}

static struct sysent darwin_nosys_sysent = {
	.sy_narg = 0,
	.sy_call = darwin_nosys,
	.sy_thrcnt = SY_THR_STATIC,
};

/* A cancellation point reached with a cancel pending (darwin_pthread.c). */
static int
darwin_canceled(struct thread *td __unused, void *args __unused)
{

	return (EINTR);
}

static struct sysent darwin_canceled_sysent = {
	.sy_narg = 0,
	.sy_call = darwin_canceled,
	.sy_thrcnt = SY_THR_STATIC,
};

static int
darwin_fetch_syscall_args(struct thread *td)
{
	struct syscall_args *sa = &td->td_sa;
	register_t *ap = td->td_frame->tf_x;
	int64_t num = (int64_t)ap[16];
	int first = 0;

	if (num == 0) {			/* syscall(number, ...) */
		num = (int64_t)ap[0];
		first = 1;
	}
	sa->original_code = (u_int)num;
	if ((uint64_t)ap[16] == DARWIN_PLATFORM_TRAP_NO) {
		sa->code = DARWIN_SYS_PLATFORM;
		sa->callp = &darwin_sysent[DARWIN_SYS_PLATFORM];
	} else if (num > 0 && num < DARWIN_SYS_MAXSYSCALL) {
		sa->code = num;
		sa->callp = &darwin_sysent[num];
		if (__predict_false(darwin_syscall_canceled(td, sa->code)))
			sa->callp = &darwin_canceled_sysent;
	} else if (num < 0 && -num < DARWIN_MACH_MAXTRAP && first == 0) {
		sa->code = DARWIN_MACH_BASE - num;
		sa->callp = &darwin_sysent[sa->code];
	} else {
		sa->code = (u_int)num;
		sa->callp = &darwin_nosys_sysent;
	}
	memcpy(sa->args, &ap[first], nitems(sa->args) * sizeof(register_t));
	td->td_retval[0] = 0;
	td->td_retval[1] = 0;
	return (0);
}

/* arm64 svc_handler(): Darwin's system calls are `svc #0x80`. */
static int
darwin_trap(struct thread *td)
{

	return ((td->td_frame->tf_esr & ESR_ELx_ISS_MASK) == 0x80 ? 0 : 1);
}

static void
darwin_set_syscall_retval(struct thread *td, int error)
{

	cpu_set_syscall_retval(td, error);
	/* Mach traps return kern_return_t values; leave those alone. */
	if (__predict_false(error > 0) && td->td_sa.code < DARWIN_MACH_BASE)
		td->td_frame->tf_x[0] = darwin_errno(error);
}

/*
 * The initial stack, as xnu builds it (top down): the argument, environment
 * and "apple" strings, then 16-byte aligned at sp:
 *
 *	[mach_header *]	only when dyld is entered (imgp->reloc_base != 0)
 *	argc
 *	argv[0..argc-1], NULL
 *	envp[0..envc-1], NULL
 *	apple[0..], NULL	"executable_path=...", "stack_guard=...", ...
 */
#define	DARWIN_NAPPLE	4
/* "executable_path=" and a whole path (xnu passes it up to MAXPATHLEN) */
#define	DARWIN_EXECPATH_SIZE	(sizeof("executable_path=") + MAXPATHLEN)

static int
darwin_copyout_strings(struct image_params *imgp, uintptr_t *stack_base)
{
	char small[DARWIN_NAPPLE - 1][96], *apple[DARWIN_NAPPLE];
	uintptr_t applep[DARWIN_NAPPLE];
	uint64_t rnd[4];
	uintptr_t destp, ustringp, *vectp;
	char *stringp;
	size_t len;
	int argc, envc, i, nvec, error = 0;

	destp = PROC_PS_STRINGS(imgp->proc);
	imgp->ps_strings = (void *)destp;

	arc4rand(rnd, sizeof(rnd), 0);
	apple[0] = malloc(DARWIN_EXECPATH_SIZE, M_TEMP, M_WAITOK);
	for (i = 1; i < DARWIN_NAPPLE; i++)
		apple[i] = small[i - 1];
	snprintf(apple[0], DARWIN_EXECPATH_SIZE, "executable_path=%s",
	    imgp->execpath != NULL ? imgp->execpath : imgp->args->fname);
	snprintf(apple[1], sizeof(small[0]), "stack_guard=0x%jx",
	    (uintmax_t)(rnd[0] & ~0xffUL));
	snprintf(apple[2], sizeof(small[0]), "malloc_entropy=0x%jx,0x%jx",
	    (uintmax_t)rnd[1], (uintmax_t)rnd[2]);
	snprintf(apple[3], sizeof(small[0]), "ptr_munge=0x%jx",
	    (uintmax_t)rnd[3]);
	for (i = 0; i < DARWIN_NAPPLE; i++) {
		len = strlen(apple[i]) + 1;
		destp -= len;
		if (copyout(apple[i], (void *)destp, len) != 0) {
			error = EFAULT;
			break;
		}
		applep[i] = destp;
	}
	free(apple[0], M_TEMP);
	if (error != 0)
		return (error);

	/* Argument and environment strings, as one block. */
	destp -= ARG_MAX - imgp->args->stringspace;
	destp = rounddown2(destp, sizeof(void *));
	ustringp = destp;
	if (copyout(imgp->args->begin_argv, (void *)ustringp,
	    ARG_MAX - imgp->args->stringspace) != 0)
		return (EFAULT);
	/* for sysctl KERN_PROCARGS/KERN_PROCARGS2 (darwin_sysctl.c) */
	darwin_pdata_set_strings(imgp->proc, ustringp,
	    ARG_MAX - imgp->args->stringspace, imgp->args->argc);

	argc = imgp->args->argc;
	envc = imgp->args->envc;
	nvec = (imgp->reloc_base != 0) + 1 + argc + 1 + envc + 1 +
	    DARWIN_NAPPLE + 1;
	vectp = (uintptr_t *)rounddown2(destp - nvec * sizeof(uintptr_t), 16);
	*stack_base = (uintptr_t)vectp;

	if (imgp->reloc_base != 0 && suword(vectp++, imgp->reloc_base) != 0)
		return (EFAULT);
	if (suword(vectp++, argc) != 0)
		return (EFAULT);

	stringp = imgp->args->begin_argv;
	imgp->argv = vectp;
	for (i = 0; i < argc; i++) {
		if (suword(vectp++, ustringp) != 0)
			return (EFAULT);
		len = strlen(stringp) + 1;
		stringp += len;
		ustringp += len;
	}
	if (suword(vectp++, 0) != 0)
		return (EFAULT);

	imgp->envv = vectp;
	for (i = 0; i < envc; i++) {
		if (suword(vectp++, ustringp) != 0)
			return (EFAULT);
		len = strlen(stringp) + 1;
		stringp += len;
		ustringp += len;
	}
	if (suword(vectp++, 0) != 0)
		return (EFAULT);

	for (i = 0; i < DARWIN_NAPPLE; i++)
		if (suword(vectp++, applep[i]) != 0)
			return (EFAULT);
	if (suword(vectp, 0) != 0)
		return (EFAULT);
	return (0);
}

/* Everything is laid out by darwin_copyout_strings(). */
static int
darwin_fixup(uintptr_t *stack_base __unused, struct image_params *imgp __unused)
{

	return (0);
}

static void
darwin_exec_setregs(struct thread *td, struct image_params *imgp,
    uintptr_t stack)
{
	struct trapframe *tf = td->td_frame;

	exec_setregs(td, imgp, stack);
	tf->tf_x[0] = 0;
	tf->tf_lr = 0;
	if (imgp->reloc_base == 0) {
		/* Entering the program itself: main(argc, argv, envp, apple). */
		tf->tf_x[0] = imgp->args->argc;
		tf->tf_x[1] = (uintptr_t)imgp->argv;
		tf->tf_x[2] = (uintptr_t)imgp->envv;
		tf->tf_x[3] = (uintptr_t)((uintptr_t *)imgp->envv +
		    imgp->args->envc + 1);
	}
	/*
	 * Still in the default audit session (started from FreeBSD): join
	 * the uid's login session (mach_audit.c). Here, not in sv_onexec,
	 * because exec is done with the old credential by now.
	 */
	(void)mach_audit_session_join_login(td->td_proc);
}

/* Entering a Darwin image: absolute paths look in the Darwin root first. */
static int
darwin_onexec(struct proc *p __unused, struct image_params *imgp __unused)
{
	struct nameidata nd;
	struct thread *td = curthread;

	NDINIT(&nd, LOOKUP, FOLLOW, UIO_SYSSPACE, darwin_emul_path);
	if (namei(&nd) != 0) {
		/* No Darwin root: everything resolves in / */
		pwd_altroot(td, NULL);
		return (0);
	}
	NDFREE_PNBUF(&nd);
	pwd_altroot(td, nd.ni_vp);
	vrele(nd.ni_vp);
	return (0);
}

/* Leaving a Darwin image (for any image, Darwin's included, which sets it again). */
static void
darwin_onexec_old(struct thread *td)
{

	pwd_altroot(td, NULL);
	darwin_pdata_exec(td->td_proc);
}

/*
 * Platform calls: svc #0x80 with x16 = 0x80000000 and the operation in x3
 * (xnu's platform_syscall). x0 and x1 are left as they were unless the
 * operation returns something.
 */
static int
darwin_platform_syscall(struct thread *td, void *argp)
{
	register_t *args = argp;

	td->td_retval[0] = args[0];
	td->td_retval[1] = args[1];
	switch (args[3]) {
	case 0:		/* sys_icache_invalidate(addr, len) */
		/* No range operation needed: CTR_EL0.IDC=1; DIC=0 needs this. */
		__asm __volatile("dsb ish; ic ialluis; dsb ish; isb" ::: "memory");
		return (0);
	case 1:		/* sys_dcache_flush(addr, len) */
		__asm __volatile("dsb ish" ::: "memory");
		return (0);
	case 2:		/* thread_set_tsd_base / set cthread self */
		td->td_pcb->pcb_tpidrro_el0 = args[0];
		WRITE_SPECIALREG(tpidrro_el0, args[0]);
		return (0);
	case 3:		/* get cthread self */
		td->td_retval[0] = td->td_pcb->pcb_tpidrro_el0;
		return (0);
	default:
		return (darwin_nosys(td, argp));
	}
}

/* thread_selfid(): a system-wide unique thread ID. */
static int
darwin_thread_selfid(struct thread *td, void *args __unused)
{

	td->td_retval[0] = td->td_tid;
	return (0);
}

/* Mach fast traps -3 and -4: the timebase is CNTVCT_EL0 with offset 0 (see the commpage). */
static int
darwin_mach_absolute_time(struct thread *td, void *args __unused)
{
	uint64_t t;

	__asm __volatile("isb; mrs %0, cntvct_el0" : "=r" (t));
	td->td_retval[0] = t;
	return (0);
}

/* mach_timebase_info_trap(info): nanoseconds per tick as numer/denom. */
static int
darwin_mach_timebase_info(struct thread *td, void *argp)
{
	register_t *args = argp;
	uint64_t freq, a, b, r;
	uint32_t tb[2];

	freq = READ_SPECIALREG(cntfrq_el0);
	if (freq == 0)
		freq = 1000000000;
	for (a = 1000000000, b = freq; b != 0; r = a % b, a = b, b = r)
		;
	tb[0] = 1000000000 / a;		/* numer */
	tb[1] = freq / a;		/* denom */
	/* KERN_SUCCESS, or KERN_INVALID_ADDRESS (1) */
	td->td_retval[0] = copyout(tb, (void *)args[0], sizeof(tb)) == 0 ? 0 : 1;
	return (0);
}

struct sysentvec darwin_sysvec = {
	.sv_size	= DARWIN_SYS_SIZE,
	.sv_table	= darwin_sysent,
	.sv_fixup	= darwin_fixup,
	.sv_sendsig	= darwin_sendsig,
	.sv_name	= "Darwin Mach-O64",
	.sv_minsigstksz	= MINSIGSTKSZ,
	.sv_minuser	= DARWIN_MINUSER,
	.sv_maxuser	= VM_MAXUSER_ADDRESS,
	.sv_usrstack	= USRSTACK,
	.sv_psstrings	= PS_STRINGS,
	.sv_psstringssz	= sizeof(struct ps_strings),
	.sv_stackprot	= VM_PROT_READ | VM_PROT_WRITE,
	.sv_copyout_strings = darwin_copyout_strings,
	.sv_setregs	= darwin_exec_setregs,
	.sv_trapsignal	= darwin_trapsignal,	/* faults as Mach exceptions */
	.sv_flags	= SV_ABI_DARWIN | SV_LP64,
	.sv_set_syscall_retval = darwin_set_syscall_retval,
	.sv_fetch_syscall_args = darwin_fetch_syscall_args,
	.sv_syscallnames = darwin_syscallnames,
	.sv_trap	= darwin_trap,
	.sv_onexec	= darwin_onexec,
	.sv_onexec_old	= darwin_onexec_old,
};

/* BSD calls whose FreeBSD implementation already has Darwin's ABI. */
static const struct {
	int		darwin;
	int		freebsd;
	const char	*name;
} darwin_same_abi[] = {
	{ 1,	SYS_exit,	"exit" },
	{ 3,	SYS_read,	"read" },
	{ 4,	SYS_write,	"write" },
	{ 6,	SYS_close,	"close" },
	{ 9,	SYS_link,	"link" },
	{ 10,	SYS_unlink,	"unlink" },
	{ 12,	SYS_chdir,	"chdir" },
	{ 13,	SYS_fchdir,	"fchdir" },
	{ 15,	SYS_chmod,	"chmod" },
	{ 16,	SYS_chown,	"chown" },
	{ 23,	SYS_setuid,	"setuid" },
	{ 36,	SYS_sync,	"sync" },
	{ 49,	SYS_getlogin,	"getlogin" },
	{ 50,	SYS_setlogin,	"setlogin" },
	{ 57,	SYS_symlink,	"symlink" },
	{ 59,	SYS_execve,	"execve" },
	{ 60,	SYS_umask,	"umask" },
	{ 61,	SYS_chroot,	"chroot" },
	{ 79,	SYS_getgroups,	"getgroups" },
	{ 80,	SYS_setgroups,	"setgroups" },
	{ 81,	SYS_getpgrp,	"getpgrp" },
	{ 82,	SYS_setpgid,	"setpgid" },
	{ 89,	SYS_getdtablesize, "getdtablesize" },
	{ 95,	SYS_fsync,	"fsync" },
	{ 96,	SYS_setpriority, "setpriority" },
	{ 100,	SYS_getpriority, "getpriority" },
	{ 120,	SYS_readv,	"readv" },
	{ 121,	SYS_writev,	"writev" },
	{ 123,	SYS_fchown,	"fchown" },
	{ 124,	SYS_fchmod,	"fchmod" },
	{ 128,	SYS_rename,	"rename" },
	{ 131,	SYS_flock,	"flock" },
	{ 132,	SYS_mkfifo,	"mkfifo" },
	{ 136,	SYS_mkdir,	"mkdir" },
	{ 137,	SYS_rmdir,	"rmdir" },
	{ 147,	SYS_setsid,	"setsid" },
	{ 151,	SYS_getpgid,	"getpgid" },
	{ 154,	SYS_pwrite,	"pwrite" },
	{ 181,	SYS_setgid,	"setgid" },
	{ 182,	SYS_setegid,	"setegid" },
	{ 183,	SYS_seteuid,	"seteuid" },
	{ 200,	SYS_truncate,	"truncate" },
	{ 201,	SYS_ftruncate,	"ftruncate" },
	/* struct pollfd and the POLL* bits Darwin shares are FreeBSD's */
	{ 230,	SYS_poll,	"poll" },
	/*
	 * initgroups(gidsetsize, gidset, gmuid) is xnu's setgroups with the
	 * uid for memberd's dynamic groups; there is no memberd, so gmuid is
	 * dropped (my choice) and the list is set as setgroups (80) sets it.
	 */
	{ 243,	SYS_setgroups,	"initgroups" },
	{ 310,	SYS_getsid,	"getsid" },
	{ 106,	SYS_listen,	"listen" },
	{ 134,	SYS_shutdown,	"shutdown" },	/* SHUT_* are the same */
	{ 408,	SYS_fsync,	"fsync_nocancel" },
	{ 411,	SYS_readv,	"readv_nocancel" },
	{ 412,	SYS_writev,	"writev_nocancel" },
	{ 415,	SYS_pwrite,	"pwrite_nocancel" },
	{ 417,	SYS_poll,	"poll_nocancel" },
	{ 20,	SYS_getpid,	"getpid" },
	{ 24,	SYS_getuid,	"getuid" },
	{ 25,	SYS_geteuid,	"geteuid" },
	{ 39,	SYS_getppid,	"getppid" },
	{ 43,	SYS_getegid,	"getegid" },
	{ 47,	SYS_getgid,	"getgid" },
	{ 33,	SYS_access,	"access" },
	{ 37,	SYS_kill,	"kill" },
	{ 41,	SYS_dup,	"dup" },
	{ 53,	SYS_sigaltstack, "sigaltstack" },
	{ 58,	SYS_readlink,	"readlink" },
	{ 73,	SYS_munmap,	"munmap" },
	{ 74,	SYS_mprotect,	"mprotect" },
	{ 90,	SYS_dup2,	"dup2" },
	{ 153,	SYS_pread,	"pread" },
	{ 199,	SYS_lseek,	"lseek" },
	{ 327,	SYS_issetugid,	"issetugid" },
	{ 396,	SYS_read,	"read_nocancel" },
	{ 397,	SYS_write,	"write_nocancel" },
	{ 399,	SYS_close,	"close_nocancel" },
	{ 414,	SYS_pread,	"pread_nocancel" },
};

/* Mach traps: xnu's number, and the name COMPAT_MACH registers it under. */
static const struct {
	int		trap;
	const char	*mach;		/* mach.syscall.<mach> */
	const char	*name;		/* xnu's name */
} darwin_mach_traps[] = {
	{ 16,	"mach_port_allocate",	"_kernelrpc_mach_port_allocate_trap" },
	{ 18,	"mach_port_deallocate",	"_kernelrpc_mach_port_deallocate_trap" },
	{ 19,	"mach_port_mod_refs",	"_kernelrpc_mach_port_mod_refs_trap" },
	{ 20,	"mach_port_move_member", "_kernelrpc_mach_port_move_member_trap" },
	{ 21,	"mach_port_insert_right", "_kernelrpc_mach_port_insert_right_trap" },
	{ 22,	"mach_port_insert_member",
	    "_kernelrpc_mach_port_insert_member_trap" },
	{ 23,	"mach_port_extract_member",
	    "_kernelrpc_mach_port_extract_member_trap" },
	{ 24,	"mach_port_construct",	"_kernelrpc_mach_port_construct_trap" },
	{ 25,	"mach_port_destruct",	"_kernelrpc_mach_port_destruct_trap" },
	{ 26,	"mach_reply_port",	"mach_reply_port" },
	{ 27,	"thread_self_trap",	"thread_self_trap" },
	{ 28,	"task_self_trap",	"task_self_trap" },
	{ 29,	"host_self_trap",	"host_self_trap" },
	{ 31,	"mach_msg_trap",	"mach_msg_trap" },
	{ 40,	"mach_port_get_attributes",
	    "_kernelrpc_mach_port_get_attributes_trap" },
	{ 44,	"task_name_for_pid",	"task_name_for_pid" },
	{ 45,	"task_for_pid",		"task_for_pid" },
	{ 51,	"macx_triggers",	"macx_triggers" },
	{ 76,	"mach_port_type",	"_kernelrpc_mach_port_type_trap" },
	{ 77,	"mach_port_request_notification",
	    "_kernelrpc_mach_port_request_notification_trap" },
};

static void
darwin_sysent_set(int idx, sy_call_t *fn, int narg, const char *name)
{

	darwin_sysent[idx].sy_call = fn;
	darwin_sysent[idx].sy_narg = narg;
	darwin_sysent[idx].sy_thrcnt = SY_THR_STATIC;
	darwin_syscallnames[idx] = name;
}

/*
 * _kernelrpc_mach_port_request_notification_trap (-77): xnu's takes
 * (target, name, msgid, sync, notify, notifyPoly, previous); mach.ko's is
 * NextBSD's, without target, acting on the caller's own space. Passed
 * straight through, every argument was one off and the call failed
 * (KERN_INVALID_VALUE, which libsyscall does not retry over MIG). So check
 * target as xnu does, the caller's own task or MACH_SEND_INVALID_DEST, and
 * hand mach.ko the rest.
 */
static sy_call_t *darwin_mach_request_notification;

static int
darwin_request_notification_trap(struct thread *td, void *argp)
{
	register_t *a = argp;

	if (!mach_darwin_task_is_self((mach_port_name_t)a[0])) {
		td->td_retval[0] = 0x10000003;	/* MACH_SEND_INVALID_DEST */
		return (0);
	}
	return (darwin_mach_request_notification(td, &a[1]));
}

/* thread_get_special_reply_port (-50): a port name, or MACH_PORT_NULL. */
static int
darwin_special_reply_port_trap(struct thread *td, void *argp __unused)
{

	td->td_retval[0] = mach_darwin_special_reply_port();
	return (0);
}

static int
darwin_mach_slot(const char *mach)
{
	char oid[64];
	size_t len = sizeof(int);
	int slot, error;

	snprintf(oid, sizeof(oid), "mach.syscall.%s", mach);
	error = kernel_sysctlbyname(curthread, oid, &slot, &len, NULL, 0,
	    NULL, 0);
	return (error == 0 ? slot : -1);
}

int
darwin_sysvec_init(void)
{
	int i, slot, nmach;

	for (i = 0; i < DARWIN_SYS_SIZE; i++) {
		darwin_sysent[i] = darwin_nosys_sysent;
		darwin_syscallnames[i] = "#unimplemented";
	}
	darwin_syscallnames[0] = "syscall";

	/* Implemented here: platform calls, the fast time traps, the timebase. */
	darwin_sysent_set(DARWIN_SYS_PLATFORM, darwin_platform_syscall, 4,
	    "platform_syscall");
	darwin_sysent_set(DARWIN_MACH_BASE + 3, darwin_mach_absolute_time, 0,
	    "mach_absolute_time");
	darwin_sysent_set(DARWIN_MACH_BASE + 4, darwin_mach_absolute_time, 0,
	    "mach_continuous_time");
	darwin_sysent_set(DARWIN_MACH_BASE + 89, darwin_mach_timebase_info, 1,
	    "mach_timebase_info_trap");
	darwin_sysent_set(DARWIN_MACH_BASE + 50, darwin_special_reply_port_trap,
	    0, "thread_get_special_reply_port");
	darwin_sysent_set(DARWIN_MACH_BASE + 32, mach_darwin_msg_overwrite, 8,
	    "mach_msg_overwrite_trap");
	darwin_sysent_set(DARWIN_MACH_BASE + 46, mach_darwin_pid_for_task, 2,
	    "pid_for_task");
	darwin_sysent_set(372, darwin_thread_selfid, 0, "thread_selfid");

	/* darwin_file.c: different flags, structures or semantics */
	darwin_sysent_set(5, darwin_open, 3, "open");
	darwin_sysent_set(398, darwin_open, 3, "open_nocancel");
	darwin_sysent_set(463, darwin_openat, 4, "openat");
	darwin_sysent_set(464, darwin_openat, 4, "openat_nocancel");
	darwin_sysent_set(338, darwin_stat64, 2, "stat64");
	darwin_sysent_set(339, darwin_fstat64, 2, "fstat64");
	darwin_sysent_set(340, darwin_lstat64, 2, "lstat64");
	darwin_sysent_set(470, darwin_fstatat64, 4, "fstatat64");
	darwin_sysent_set(197, darwin_mmap, 6, "mmap");
	darwin_sysent_set(75, darwin_madvise, 3, "madvise");
	darwin_sysent_set(92, darwin_fcntl, 3, "fcntl");
	darwin_sysent_set(406, darwin_fcntl, 3, "fcntl_nocancel");
	darwin_sysent_set(116, darwin_gettimeofday, 3, "gettimeofday");
	darwin_sysent_set(194, darwin_getrlimit, 2, "getrlimit");
	darwin_sysent_set(195, darwin_setrlimit, 2, "setrlimit");
	darwin_sysent_set(500, darwin_getentropy, 2, "getentropy");
	darwin_sysent_set(42, darwin_pipe, 0, "pipe");
	darwin_sysent_set(169, darwin_csops, 4, "csops");
	darwin_sysent_set(170, darwin_csops_audittoken, 5, "csops_audittoken");
	darwin_sysent_set(282, darwin_chmod_extended, 5, "chmod_extended");
	darwin_sysent_set(283, darwin_fchmod_extended, 5, "fchmod_extended");

	/* mach_audit.c (mach.ko): audit sessions */
	darwin_sysent_set(351, mach_darwin_auditon, 3, "auditon");
	darwin_sysent_set(353, mach_darwin_getauid, 1, "getauid");
	darwin_sysent_set(354, mach_darwin_setauid, 1, "setauid");
	darwin_sysent_set(357, mach_darwin_getaudit_addr, 2, "getaudit_addr");
	darwin_sysent_set(358, mach_darwin_setaudit_addr, 2, "setaudit_addr");
	darwin_sysent_set(428, mach_darwin_audit_session_self, 0,
	    "audit_session_self");
	darwin_sysent_set(429, mach_darwin_audit_session_join, 1,
	    "audit_session_join");
	darwin_sysent_set(432, mach_darwin_audit_session_port, 2,
	    "audit_session_port");
	darwin_sysent_set(483, darwin_csrctl, 3, "csrctl");
	darwin_sysent_set(142, darwin_gethostuuid, 2, "gethostuuid");
	darwin_sysent_set(266, darwin_shm_open, 3, "shm_open");
	darwin_sysent_set(267, darwin_shm_unlink, 1, "shm_unlink");
	darwin_sysent_set(268, darwin_sem_open, 4, "sem_open");
	darwin_sysent_set(269, darwin_sem_close, 1, "sem_close");
	darwin_sysent_set(270, darwin_sem_unlink, 1, "sem_unlink");
	darwin_sysent_set(271, darwin_sem_wait, 1, "sem_wait");
	darwin_sysent_set(272, darwin_sem_trywait, 1, "sem_trywait");
	darwin_sysent_set(273, darwin_sem_post, 1, "sem_post");
	darwin_sysent_set(420, darwin_sem_wait, 1, "sem_wait_nocancel");
	darwin_sysent_set(427, darwin_fsgetpath, 4, "fsgetpath");
	darwin_sysent_set(220, darwin_getattrlist, 5, "getattrlist");
	darwin_sysent_set(228, darwin_getattrlist, 5, "fgetattrlist");
	darwin_sysent_set(476, darwin_getattrlist, 6, "getattrlistat");
	darwin_sysent_set(461, darwin_getattrlist, 5, "getattrlistbulk");
	darwin_sysent_set(34, darwin_chflags, 2, "chflags");
	darwin_sysent_set(35, darwin_fchflags, 2, "fchflags");
	darwin_sysent_set(221, darwin_setattrlist, 5, "setattrlist");
	darwin_sysent_set(229, darwin_fsetattrlist, 5, "fsetattrlist");
	darwin_sysent_set(524, darwin_setattrlistat, 6, "setattrlistat");
	darwin_sysent_set(489, darwin_mremap_encrypted, 5, "mremap_encrypted");
	darwin_sysent_set(344, darwin_getdirentries64, 4, "getdirentries64");
	darwin_sysent_set(345, darwin_statfs64, 2, "statfs64");
	darwin_sysent_set(346, darwin_fstatfs64, 2, "fstatfs64");
	darwin_sysent_set(347, darwin_getfsstat64, 3, "getfsstat64");
	darwin_sysent_set(465, darwin_renameat, 4, "renameat");
	darwin_sysent_set(466, darwin_faccessat, 4, "faccessat");
	darwin_sysent_set(467, darwin_fchmodat, 4, "fchmodat");
	darwin_sysent_set(468, darwin_fchownat, 5, "fchownat");
	darwin_sysent_set(471, darwin_linkat, 5, "linkat");
	darwin_sysent_set(472, darwin_unlinkat, 3, "unlinkat");
	darwin_sysent_set(473, darwin_readlinkat, 4, "readlinkat");
	darwin_sysent_set(474, darwin_symlinkat, 3, "symlinkat");
	darwin_sysent_set(475, darwin_mkdirat, 3, "mkdirat");
	darwin_sysent_set(138, darwin_utimes, 2, "utimes");
	darwin_sysent_set(139, darwin_futimes, 2, "futimes");
	darwin_sysent_set(341, darwin_stat64_extended, 4, "stat64_extended");
	darwin_sysent_set(342, darwin_lstat64_extended, 4, "lstat64_extended");
	darwin_sysent_set(343, darwin_fstat64_extended, 4, "fstat64_extended");
	darwin_sysent_set(286, darwin_gettid, 2, "gettid");
	darwin_sysent_set(394, darwin_pselect, 6, "pselect");
	darwin_sysent_set(395, darwin_pselect, 6, "pselect_nocancel");
	/* darwin_xattr.c */
	darwin_sysent_set(234, darwin_getxattr, 6, "getxattr");
	darwin_sysent_set(235, darwin_fgetxattr, 6, "fgetxattr");
	darwin_sysent_set(236, darwin_setxattr, 6, "setxattr");
	darwin_sysent_set(237, darwin_fsetxattr, 6, "fsetxattr");
	darwin_sysent_set(238, darwin_removexattr, 3, "removexattr");
	darwin_sysent_set(239, darwin_fremovexattr, 3, "fremovexattr");
	darwin_sysent_set(240, darwin_listxattr, 4, "listxattr");
	darwin_sysent_set(241, darwin_flistxattr, 4, "flistxattr");
	darwin_sysent_set(191, darwin_pathconf, 2, "pathconf");
	darwin_sysent_set(192, darwin_fpathconf, 2, "fpathconf");
	darwin_sysent_set(93, darwin_select, 5, "select");
	darwin_sysent_set(407, darwin_select, 5, "select_nocancel");
	/* darwin_ioctl.c */
	darwin_sysent_set(54, darwin_ioctl, 3, "ioctl");
	/* darwin_socket.c */
	darwin_sysent_set(97, darwin_socket, 3, "socket");
	darwin_sysent_set(135, darwin_socketpair, 4, "socketpair");
	darwin_sysent_set(104, darwin_bind, 3, "bind");
	darwin_sysent_set(98, darwin_connect, 3, "connect");
	darwin_sysent_set(409, darwin_connect, 3, "connect_nocancel");
	darwin_sysent_set(30, darwin_accept, 3, "accept");
	darwin_sysent_set(404, darwin_accept, 3, "accept_nocancel");
	darwin_sysent_set(32, darwin_getsockname, 3, "getsockname");
	darwin_sysent_set(31, darwin_getpeername, 3, "getpeername");
	darwin_sysent_set(133, darwin_sendto, 6, "sendto");
	darwin_sysent_set(413, darwin_sendto, 6, "sendto_nocancel");
	darwin_sysent_set(29, darwin_recvfrom, 6, "recvfrom");
	darwin_sysent_set(403, darwin_recvfrom, 6, "recvfrom_nocancel");
	darwin_sysent_set(28, darwin_sendmsg, 3, "sendmsg");
	darwin_sysent_set(402, darwin_sendmsg, 3, "sendmsg_nocancel");
	darwin_sysent_set(27, darwin_recvmsg, 3, "recvmsg");
	darwin_sysent_set(401, darwin_recvmsg, 3, "recvmsg_nocancel");
	darwin_sysent_set(105, darwin_setsockopt, 5, "setsockopt");
	darwin_sysent_set(118, darwin_getsockopt, 5, "getsockopt");
	/* darwin_proc.c */
	darwin_sysent_set(48, darwin_sigprocmask, 3, "sigprocmask");
	darwin_sysent_set(520, darwin_terminate_with_payload, 7,
	    "terminate_with_payload");
	darwin_sysent_set(521, darwin_abort_with_payload, 6,
	    "abort_with_payload");
	darwin_sysent_set(336, darwin_proc_info, 6, "proc_info");
	darwin_sysent_set(2, darwin_fork, 0, "fork");
	darwin_sysent_set(66, darwin_vfork, 0, "vfork");
	darwin_sysent_set(7, darwin_wait4, 4, "wait4");
	darwin_sysent_set(400, darwin_wait4, 4, "wait4_nocancel");
	darwin_sysent_set(117, darwin_getrusage, 2, "getrusage");
	darwin_sysent_set(52, darwin_sigpending, 1, "sigpending");
	darwin_sysent_set(111, darwin_sigsuspend, 1, "sigsuspend");
	darwin_sysent_set(410, darwin_sigsuspend, 1, "sigsuspend_nocancel");
	darwin_sysent_set(83, darwin_setitimer, 3, "setitimer");
	darwin_sysent_set(86, darwin_getitimer, 2, "getitimer");
	darwin_sysent_set(55, darwin_reboot, 2, "reboot");
	darwin_sysent_set(26, darwin_ptrace, 4, "ptrace");
	darwin_sysent_set(173, darwin_waitid, 4, "waitid");
	darwin_sysent_set(416, darwin_waitid, 4, "waitid_nocancel");
	/* darwin_spawn.c */
	darwin_sysent_set(244, darwin_posix_spawn, 5, "posix_spawn");
	/* darwin_sysctl.c */
	darwin_sysent_set(202, darwin_sysctl, 6, "sysctl");
	darwin_sysent_set(274, darwin_sysctlbyname, 6, "sysctlbyname");
	/* darwin_pthread.c */
	darwin_sysent_set(366, darwin_bsdthread_register, 6,
	    "bsdthread_register");
	darwin_sysent_set(478, darwin_bsdthread_ctl, 4, "bsdthread_ctl");
	darwin_sysent_set(46, darwin_sigaction, 3, "sigaction");
	darwin_sysent_set(184, darwin_sigreturn, 3, "sigreturn");
	/* darwin_psynch_glue.c */
	darwin_sysent_set(297, darwin_psynch_rw_longrdlock, 5,
	    "psynch_rw_longrdlock");
	darwin_sysent_set(298, darwin_psynch_rw_yieldwrlock, 5,
	    "psynch_rw_yieldwrlock");
	darwin_sysent_set(299, darwin_psynch_rw_nothing, 5,
	    "psynch_rw_downgrade");
	darwin_sysent_set(300, darwin_psynch_rw_nothing, 5,
	    "psynch_rw_upgrade");
	darwin_sysent_set(301, darwin_psynch_mutexwait, 5, "psynch_mutexwait");
	darwin_sysent_set(302, darwin_psynch_mutexdrop, 5, "psynch_mutexdrop");
	darwin_sysent_set(303, darwin_psynch_cvbroad, 7, "psynch_cvbroad");
	darwin_sysent_set(304, darwin_psynch_cvsignal, 8, "psynch_cvsignal");
	darwin_sysent_set(305, darwin_psynch_cvwait, 8, "psynch_cvwait");
	darwin_sysent_set(306, darwin_psynch_rw_rdlock, 5, "psynch_rw_rdlock");
	darwin_sysent_set(307, darwin_psynch_rw_wrlock, 5, "psynch_rw_wrlock");
	darwin_sysent_set(308, darwin_psynch_rw_unlock, 5, "psynch_rw_unlock");
	darwin_sysent_set(309, darwin_psynch_rw_unlock2, 5,
	    "psynch_rw_unlock2");
	darwin_sysent_set(312, darwin_psynch_cvclrprepost, 7,
	    "psynch_cvclrprepost");
	/* darwin_kevent.c */
	darwin_sysent_set(362, darwin_kqueue, 0, "kqueue");
	darwin_sysent_set(443, darwin_kqueue, 2, "guarded_kqueue_np");
	darwin_sysent_set(363, darwin_kevent, 6, "kevent");
	darwin_sysent_set(369, darwin_kevent64, 7, "kevent64");
	darwin_sysent_set(374, darwin_kevent_qos, 8, "kevent_qos");
	darwin_sysent_set(DARWIN_MACH_BASE + 61, darwin_thread_switch, 3,
	    "thread_switch");
	/* swtch_pri(pri) and swtch(): the same, swtch without the priority */
	darwin_sysent_set(DARWIN_MACH_BASE + 59, darwin_swtch_pri, 1, "swtch_pri");
	darwin_sysent_set(DARWIN_MACH_BASE + 60, darwin_swtch_pri, 0, "swtch");
	darwin_sysent_set(367, darwin_workq_open, 0, "workq_open");
	darwin_sysent_set(368, darwin_workq_kernreturn, 4, "workq_kernreturn");
	darwin_sysent_set(360, darwin_bsdthread_create, 5, "bsdthread_create");
	darwin_sysent_set(361, darwin_bsdthread_terminate, 4,
	    "bsdthread_terminate");
	darwin_sysent_set(328, darwin_pthread_kill, 2, "__pthread_kill");
	darwin_sysent_set(331, darwin_disable_threadsignal, 1,
	    "__disable_threadsignal");
	darwin_sysent_set(332, darwin_pthread_markcancel, 1,
	    "__pthread_markcancel");
	darwin_sysent_set(333, darwin_pthread_canceled, 1, "__pthread_canceled");
	darwin_cancel_init();
	/* darwin_ulock.c */
	darwin_sysent_set(515, darwin_ulock_wait, 4, "ulock_wait");
	darwin_sysent_set(516, darwin_ulock_wake, 3, "ulock_wake");
	darwin_sysent_set(544, darwin_ulock_wait2, 5, "ulock_wait2");
	/* per-thread mask: FreeBSD's sigprocmask is per thread already */
	darwin_sysent_set(329, darwin_sigprocmask, 3, "__pthread_sigmask");
	darwin_sysent_set(DARWIN_MACH_BASE + 10, darwin_mach_vm_allocate, 4,
	    "_kernelrpc_mach_vm_allocate_trap");
	darwin_sysent_set(DARWIN_MACH_BASE + 12, darwin_mach_vm_deallocate, 3,
	    "_kernelrpc_mach_vm_deallocate_trap");
	darwin_sysent_set(DARWIN_MACH_BASE + 14, darwin_mach_vm_protect, 5,
	    "_kernelrpc_mach_vm_protect_trap");
	darwin_sysent_set(DARWIN_MACH_BASE + 15, darwin_mach_vm_map, 6,
	    "_kernelrpc_mach_vm_map_trap");
	/* Mach semaphores, from mach.ko (mach_semaphore.c) */
	darwin_sysent_set(DARWIN_MACH_BASE + 33, sys_semaphore_signal_trap, 1,
	    "semaphore_signal_trap");
	darwin_sysent_set(DARWIN_MACH_BASE + 34, sys_semaphore_signal_all_trap,
	    1, "semaphore_signal_all_trap");
	darwin_sysent_set(DARWIN_MACH_BASE + 35,
	    sys_semaphore_signal_thread_trap, 2, "semaphore_signal_thread_trap");
	darwin_sysent_set(DARWIN_MACH_BASE + 36, sys_semaphore_wait_trap, 1,
	    "semaphore_wait_trap");
	darwin_sysent_set(DARWIN_MACH_BASE + 37, sys_semaphore_wait_signal_trap,
	    2, "semaphore_wait_signal_trap");
	darwin_sysent_set(DARWIN_MACH_BASE + 38, sys_semaphore_timedwait_trap,
	    3, "semaphore_timedwait_trap");
	darwin_sysent_set(DARWIN_MACH_BASE + 39,
	    sys_semaphore_timedwait_signal_trap, 4,
	    "semaphore_timedwait_signal_trap");
	/* Mach timer ports, from mach.ko (mach_mk_timer.c) */
	darwin_sysent_set(DARWIN_MACH_BASE + 91, mach_mk_timer_create, 0,
	    "mk_timer_create_trap");
	darwin_sysent_set(DARWIN_MACH_BASE + 92, mach_mk_timer_destroy, 1,
	    "mk_timer_destroy_trap");
	darwin_sysent_set(DARWIN_MACH_BASE + 93, mach_mk_timer_arm, 2,
	    "mk_timer_arm_trap");
	darwin_sysent_set(DARWIN_MACH_BASE + 94, mach_mk_timer_cancel, 2,
	    "mk_timer_cancel_trap");
	darwin_sysent_set(DARWIN_MACH_BASE + 95, mach_mk_timer_arm_leeway, 4,
	    "mk_timer_arm_leeway_trap");
	darwin_sysent_set(334, darwin_semwait_signal, 6, "__semwait_signal");
	darwin_sysent_set(423, darwin_semwait_signal, 6,
	    "__semwait_signal_nocancel");
	for (i = 0; i < nitems(darwin_same_abi); i++) {
		darwin_sysent[darwin_same_abi[i].darwin] =
		    sysent[darwin_same_abi[i].freebsd];
		darwin_sysent[darwin_same_abi[i].darwin].sy_thrcnt =
		    SY_THR_STATIC;
		darwin_syscallnames[darwin_same_abi[i].darwin] =
		    darwin_same_abi[i].name;
	}
	nmach = 0;
	for (i = 0; i < nitems(darwin_mach_traps); i++) {
		slot = darwin_mach_slot(darwin_mach_traps[i].mach);
		if (slot <= 0 || slot >= SYS_MAXSYSCALL)
			continue;
		darwin_sysent[DARWIN_MACH_BASE + darwin_mach_traps[i].trap] =
		    sysent[slot];
		/* mach.ko can't unload before darwin.ko (MODULE_DEPEND). */
		darwin_sysent[DARWIN_MACH_BASE + darwin_mach_traps[i].trap].
		    sy_thrcnt = SY_THR_STATIC;
		darwin_syscallnames[DARWIN_MACH_BASE +
		    darwin_mach_traps[i].trap] = darwin_mach_traps[i].name;
		nmach++;
	}
	/* xnu's request_notification has a target first: wrap mach.ko's */
	if (darwin_sysent[DARWIN_MACH_BASE + 77].sy_call !=
	    darwin_nosys_sysent.sy_call) {
		darwin_mach_request_notification =
		    darwin_sysent[DARWIN_MACH_BASE + 77].sy_call;
		darwin_sysent_set(DARWIN_MACH_BASE + 77,
		    darwin_request_notification_trap, 7,
		    "_kernelrpc_mach_port_request_notification_trap");
	}
	if (nmach == 0)
		printf("darwin: no Mach traps (kernel without options "
		    "COMPAT_MACH?)\n");
	else if (bootverbose || darwin_debug)
		printf("darwin: %d BSD syscalls, %d Mach traps\n",
		    (int)nitems(darwin_same_abi), nmach);
	return (0);
}

void
darwin_sysvec_fini(void)
{
}
