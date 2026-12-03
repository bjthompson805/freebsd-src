/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Darwin signal delivery and sigreturn on arm64, as xnu's
 * bsd/dev/arm/unix_signal.c (sendsig, sigreturn).
 *
 * The frame on the user stack (struct user_sigframe64): siginfo, ucontext,
 * mcontext (exception, thread and NEON state), placed below the stack
 * pointer (or at the top of the alternate stack) less a 128-byte red zone,
 * 16-byte aligned.  The thread enters the trampoline libSystem gave
 * sigaction (sa_tramp, libplatform's _sigtramp) with x0 = handler,
 * x1 = UC_FLAVOR or UC_TRAD, x2 = signal, x3 = siginfo, x4 = ucontext,
 * x5 = token; _sigtramp calls the handler and then sigreturn(ucontext,
 * UC_FLAVOR, token), which restores the context if the token is the
 * ucontext address xor the process's random sigreturn token.
 * Layouts were checked against the SDK headers (tools/wow/darwin/test/
 * sigprobe.c): siginfo_t 104, ucontext_t 56, mcontext64 816 bytes.
 *
 * Differences that are this port's: FreeBSD's per-thread alternate stack
 * state is kept by FreeBSD (it knows from sp whether the thread is on it),
 * so sigreturn's UC_SET/RESET_ALT_STACK only succeed; the exception state
 * carries FAR and ESR from the trap frame and exception 0; a FreeBSD
 * si_code Darwin lacks (SI_LWP from thr_kill/pthread_kill, SI_KERNEL...)
 * becomes SI_USER or 0.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/lock.h>
#include <sys/mutex.h>
#include <sys/proc.h>
#include <sys/resourcevar.h>
#include <sys/signalvar.h>
#include <sys/syscallsubr.h>
#include <sys/ucontext.h>

#include <vm/vm.h>
#include <vm/vm_param.h>
#include <vm/pmap.h>
#include <vm/vm_map.h>

#include <machine/armreg.h>
#include <machine/frame.h>
#include <machine/pcb.h>

#include <compat/darwin/darwin.h>

/* bsd/dev/arm/unix_signal.c */
#define	UC_TRAD			1
#define	UC_FLAVOR		30
#define	UC_SET_ALT_STACK	0x40000000
#define	UC_RESET_ALT_STACK	0x80000000
#define	C_64_REDZONE_LEN	128

/* bsd/sys/signal.h */
#define	D_SI_USER		0x10001
#define	D_ILL_ILLTRP		2
#define	D_BUS_ADRALN		1
#define	D_SEGV_ACCERR		2
#define	D_SS_ONSTACK		1

/* Darwin's siginfo_t (FreeBSD has si_* macros, hence the names). */
struct darwin_siginfo64 {
	int32_t		d_signo;
	int32_t		d_errno;
	int32_t		d_code;
	int32_t		d_pid;
	uint32_t	d_uid;
	int32_t		d_status;
	uint64_t	d_addr;
	uint64_t	d_value;
	uint64_t	d_band;
	uint64_t	pad[7];
};

struct darwin_stack64 {
	uint64_t	ss_sp;
	uint64_t	ss_size;
	int32_t		ss_flags;
	int32_t		pad;
};

struct darwin_ucontext64 {
	int32_t		uc_onstack;
	uint32_t	uc_sigmask;
	struct darwin_stack64 uc_stack;
	uint64_t	uc_link;
	uint64_t	uc_mcsize;
	uint64_t	uc_mcontext64;
};

struct darwin_mcontext64 {
	struct {
		uint64_t	far;
		uint32_t	esr;
		uint32_t	exception;
	} es;
	struct {
		uint64_t	x[29];
		uint64_t	fp, lr, sp, pc;
		uint32_t	cpsr;
		uint32_t	pad;
	} ss;
	struct {
		__uint128_t	v[32];
		uint32_t	fpsr;
		uint32_t	fpcr;
	} ns;
};

struct darwin_sigframe64 {
	struct darwin_siginfo64	sinfo;
	struct darwin_ucontext64 uctx;
	struct darwin_mcontext64 mctx;
};

CTASSERT(sizeof(struct darwin_siginfo64) == 104);
CTASSERT(sizeof(struct darwin_ucontext64) == 56);
CTASSERT(sizeof(struct darwin_mcontext64) == 816);
CTASSERT(offsetof(struct darwin_mcontext64, ss) == 16);
CTASSERT(offsetof(struct darwin_mcontext64, ns) == 288);
CTASSERT(offsetof(struct darwin_sigframe64, mctx) == 160);

#define	D_UC_FLAVOR_SIZE64	sizeof(struct darwin_mcontext64)

static int
darwin_si_code(int code)
{

	if (code >= SI_USER && code <= SI_MESGQ)	/* same numbers */
		return (code);
	if (code == SI_LWP)
		return (D_SI_USER);
	if (code > 0 && code < 0x10000)			/* CLD_*, POLL_* ... */
		return (code);
	return (0);
}

void
darwin_sendsig(sig_t catcher, ksiginfo_t *ksi, sigset_t *mask)
{
	struct thread *td = curthread;
	struct proc *p = td->td_proc;
	struct sigacts *psp = p->p_sigacts;
	struct trapframe *tf = td->td_frame;
	struct darwin_sigframe64 frame;
	struct darwin_sigframe64 *fp;
	mcontext_t mc;
	uint64_t tramp, token;
	uintptr_t sp;
	size_t stack_size = 0;
	int sig = ksi->ksi_signo, infostyle, oonstack, i;

	PROC_LOCK_ASSERT(p, MA_OWNED);
	mtx_assert(&psp->ps_mtx, MA_OWNED);

	if (!darwin_sig_tramp(p, &tramp, &token)) {
		printf("darwin: pid %d (%s): signal %d has a handler but no "
		    "trampoline\n", p->p_pid, p->p_comm, sig);
		mtx_unlock(&psp->ps_mtx);
		sigexit(td, sig);
	}
	infostyle = SIGISMEMBER(psp->ps_siginfo, sig) ? UC_FLAVOR : UC_TRAD;
	oonstack = sigonstack(tf->tf_sp);
	if ((td->td_pflags & TDP_ALTSTACK) != 0 && !oonstack &&
	    SIGISMEMBER(psp->ps_sigonstack, sig)) {
		stack_size = td->td_sigstk.ss_size;
		sp = (uintptr_t)td->td_sigstk.ss_sp + stack_size;
	} else
		sp = tf->tf_sp;
	sp = (sp - sizeof(frame) - C_64_REDZONE_LEN) & ~(uintptr_t)15;
	fp = (struct darwin_sigframe64 *)sp;

	memset(&frame, 0, sizeof(frame));
	get_mcontext(td, &mc, 0);
	for (i = 0; i < 29; i++)
		frame.mctx.ss.x[i] = mc.mc_gpregs.gp_x[i];
	frame.mctx.ss.fp = mc.mc_gpregs.gp_x[29];
	frame.mctx.ss.lr = mc.mc_gpregs.gp_lr;
	frame.mctx.ss.sp = mc.mc_gpregs.gp_sp;
	frame.mctx.ss.pc = mc.mc_gpregs.gp_elr;
	frame.mctx.ss.cpsr = (uint32_t)mc.mc_gpregs.gp_spsr;
	if (mc.mc_flags & _MC_FP_VALID) {
		memcpy(frame.mctx.ns.v, mc.mc_fpregs.fp_q,
		    sizeof(frame.mctx.ns.v));
		frame.mctx.ns.fpsr = mc.mc_fpregs.fp_sr;
		frame.mctx.ns.fpcr = mc.mc_fpregs.fp_cr;
	}
	frame.mctx.es.far = tf->tf_far;
	frame.mctx.es.esr = (uint32_t)tf->tf_esr;

	frame.uctx.uc_onstack = oonstack;
	frame.uctx.uc_sigmask = mask->__bits[0];
	frame.uctx.uc_stack.ss_sp = sp;
	frame.uctx.uc_stack.ss_size = stack_size;
	frame.uctx.uc_stack.ss_flags = oonstack ? D_SS_ONSTACK : 0;
	frame.uctx.uc_mcsize = D_UC_FLAVOR_SIZE64;
	frame.uctx.uc_mcontext64 = (uint64_t)(uintptr_t)&fp->mctx;

	frame.sinfo.d_signo = sig;
	frame.sinfo.d_addr = tf->tf_elr;
	frame.sinfo.pad[0] = tf->tf_sp;
	switch (sig) {
	case SIGILL:
		frame.sinfo.d_code = D_ILL_ILLTRP;
		break;
	case SIGFPE:
		frame.sinfo.d_code = 0;			/* FPE_NOOP */
		break;
	case SIGBUS:
		frame.sinfo.d_addr = (uint64_t)(uintptr_t)ksi->ksi_addr;
		frame.sinfo.d_code = D_BUS_ADRALN;
		break;
	case SIGSEGV:
		frame.sinfo.d_addr = (uint64_t)(uintptr_t)ksi->ksi_addr;
		frame.sinfo.d_code = D_SEGV_ACCERR;
		break;
	default:
		frame.sinfo.d_pid = ksi->ksi_pid;
		frame.sinfo.d_uid = ksi->ksi_uid;
		frame.sinfo.d_code = darwin_si_code(ksi->ksi_code);
		frame.sinfo.d_status = ksi->ksi_status;
		break;
	}

	mtx_unlock(&psp->ps_mtx);
	PROC_UNLOCK(p);

	if (copyout(&frame, fp, sizeof(frame)) != 0) {
		/* The process has trashed its stack: kill it, as FreeBSD. */
		PROC_LOCK(p);
		sigexit(td, SIGILL);
	}

	tf->tf_x[0] = (register_t)catcher;
	tf->tf_x[1] = infostyle;
	tf->tf_x[2] = sig;
	tf->tf_x[3] = (register_t)&fp->sinfo;
	tf->tf_x[4] = (register_t)&fp->uctx;
	tf->tf_x[5] = (register_t)(((uint64_t)(uintptr_t)&fp->uctx) ^ token);
	tf->tf_elr = (register_t)tramp;
	tf->tf_sp = (register_t)sp;
	/* xnu: cpsr = PSR64_USER64_DEFAULT (EL0, flags clear) */
	tf->tf_spsr &= PSR_DAIF;
	if ((td->td_pcb->pcb_flags & PCB_SINGLE_STEP) != 0) {
		td->td_pcb->pcb_flags &= ~PCB_SINGLE_STEP;
		WRITE_SPECIALREG(mdscr_el1,
		    READ_SPECIALREG(mdscr_el1) & ~MDSCR_SS);
		isb();
	}

	PROC_LOCK(p);
	mtx_lock(&psp->ps_mtx);
}

/* sigreturn(uctx, infostyle, token) (184) */
int
darwin_sigreturn(struct thread *td, void *argp)
{
	register_t *a = argp;
	uintptr_t uaddr = (uintptr_t)a[0];
	uint32_t infostyle = (uint32_t)a[1];
	struct darwin_ucontext64 uc;
	struct darwin_mcontext64 dmc;
	struct trapframe *tf = td->td_frame;
	mcontext_t mc;
	sigset_t set;
	uint64_t tramp, token;
	int error, i;

	if (infostyle == UC_SET_ALT_STACK || infostyle == UC_RESET_ALT_STACK)
		return (0);
	if ((error = copyin((void *)uaddr, &uc, sizeof(uc))) != 0)
		return (error);
	if (uc.uc_mcsize != D_UC_FLAVOR_SIZE64)
		return (EINVAL);
	if ((error = copyin((void *)(uintptr_t)uc.uc_mcontext64, &dmc,
	    sizeof(dmc))) != 0)
		return (error);
	if (!darwin_sig_tramp(td->td_proc, &tramp, &token) ||
	    (uint64_t)a[2] != ((uint64_t)uaddr ^ token))
		return (EINVAL);

	memset(&mc, 0, sizeof(mc));
	for (i = 0; i < 29; i++)
		mc.mc_gpregs.gp_x[i] = dmc.ss.x[i];
	mc.mc_gpregs.gp_x[29] = dmc.ss.fp;
	mc.mc_gpregs.gp_lr = dmc.ss.lr;
	mc.mc_gpregs.gp_sp = dmc.ss.sp;
	mc.mc_gpregs.gp_elr = dmc.ss.pc;
	/* xnu: user mode forced; the flags are the caller's */
	mc.mc_gpregs.gp_spsr = (dmc.ss.cpsr & ~(uint64_t)(PSR_M_MASK |
	    PSR_AARCH32 | PSR_DAIF | PSR_SS)) | (tf->tf_spsr & PSR_DAIF);
	memcpy(mc.mc_fpregs.fp_q, dmc.ns.v, sizeof(mc.mc_fpregs.fp_q));
	mc.mc_fpregs.fp_sr = dmc.ns.fpsr;
	mc.mc_fpregs.fp_cr = dmc.ns.fpcr;
	mc.mc_flags = _MC_FP_VALID;
	if ((error = set_mcontext(td, &mc)) != 0)
		return (error);

	SIGEMPTYSET(set);
	set.__bits[0] = uc.uc_sigmask;
	(void)kern_sigprocmask(td, SIG_SETMASK, &set, NULL, 0);
	return (EJUSTRETURN);
}

/* ---- faults as Mach exceptions ---- */

/* SDK mach/exception_types.h, mach/arm/exception.h, mach/kern_return.h */
#define	D_EXC_BAD_ACCESS		1
#define	D_EXC_BAD_INSTRUCTION		2
#define	D_EXC_ARITHMETIC		3
#define	D_EXC_BREAKPOINT		6
#define	D_KERN_INVALID_ADDRESS		1
#define	D_KERN_PROTECTION_FAILURE	2
#define	D_KERN_MEMORY_ERROR		10
#define	D_EXC_ARM_UNDEFINED		1
#define	D_EXC_ARM_BREAKPOINT		1
#define	D_EXC_ARM_DA_ALIGN		0x101
#define	D_EXC_ARM_FP_UNDEFINED		0
#define	D_EXC_ARM_FP_IO			1
#define	D_EXC_ARM_FP_DZ			2
#define	D_EXC_ARM_FP_OF			3
#define	D_EXC_ARM_FP_UF			4
#define	D_EXC_ARM_FP_IX			5
/* SDK sys/signal.h: Darwin si_code values (ILL_ and FPE_ differ) */
#define	D_ILL_ILLTRP			2
#define	D_BUS_ADRALN			1
#define	D_SEGV_ACCERR			2
#define	D_FPE_NOOP			0
#define	D_FPE_FLTDIV			1
#define	D_FPE_FLTOVF			2
#define	D_FPE_FLTUND			3
#define	D_FPE_FLTRES			4
#define	D_FPE_FLTINV			5

/*
 * sv_trapsignal: a fault becomes the Mach exception xnu's arm64 sleh.c
 * raises for it, offered to the thread's, task's and host's handlers
 * (mach_exception_triage, mach.ko). If one takes it, no signal: the thread
 * goes on with whatever state the handler left. If none does, the signal
 * is xnu's: ux_exception() picks it (EXC_BAD_ACCESS: SIGSEGV only for
 * KERN_INVALID_ADDRESS, else SIGBUS, except a protection fault in the
 * stack's range, a stack overflow, which is SIGSEGV), and arm sendsig()'s
 * si_code (SIGSEGV SEGV_ACCERR, SIGBUS BUS_ADRALN, SIGILL ILL_ILLTRP,
 * SIGFPE from the FP code). A traced process keeps FreeBSD's handling, for
 * FreeBSD's debuggers (my choice). xnu's forced SIG_DFL delivery of a
 * stack overflow SIGSEGV without an alternate stack is not done.
 */
int
darwin_trapsignal(struct thread *td, ksiginfo_t *ksi)
{
	struct proc *p = td->td_proc;
	struct vmspace *vm = p->p_vmspace;
	int64_t code, subcode;
	uint64_t addr = (uintptr_t)ksi->ksi_addr;
	uint32_t insn;
	int exc, sig, sicode;

	if ((p->p_flag & P_TRACED) != 0)
		return (0);
	insn = 0;
	switch (ksi->ksi_signo) {
	case SIGSEGV:
		exc = D_EXC_BAD_ACCESS;
		code = ksi->ksi_code == SEGV_ACCERR ?
		    D_KERN_PROTECTION_FAILURE : D_KERN_INVALID_ADDRESS;
		subcode = addr;
		break;
	case SIGBUS:
		/*
		 * vm_fault_trap() reports KERN_PROTECTION_FAILURE for a
		 * non-FreeBSD ABI as SIGBUS with UCODE_PAGEFLT (12, defined
		 * in vm_fault.c only); OBJERR/OOMERR are its other SIGBUSes.
		 */
		exc = D_EXC_BAD_ACCESS;
		if (ksi->ksi_code == BUS_ADRALN)
			code = D_EXC_ARM_DA_ALIGN;
		else if (ksi->ksi_code == 12)		/* UCODE_PAGEFLT */
			code = D_KERN_PROTECTION_FAILURE;
		else
			code = D_KERN_MEMORY_ERROR;
		subcode = addr;
		break;
	case SIGILL:
		exc = D_EXC_BAD_INSTRUCTION;
		code = D_EXC_ARM_UNDEFINED;
		(void)fueword32((void *)td->td_frame->tf_elr, &insn);
		subcode = insn;
		break;
	case SIGTRAP:
		exc = D_EXC_BREAKPOINT;
		if (ksi->ksi_code == TRAP_TRACE) {	/* sleh.c single step */
			code = 1;
			subcode = 0;
		} else {
			code = D_EXC_ARM_BREAKPOINT;
			subcode = td->td_frame->tf_elr;
		}
		break;
	case SIGFPE:
		exc = D_EXC_ARITHMETIC;
		switch (ksi->ksi_code) {
		case FPE_FLTINV:	code = D_EXC_ARM_FP_IO; break;
		case FPE_FLTDIV:	code = D_EXC_ARM_FP_DZ; break;
		case FPE_FLTOVF:	code = D_EXC_ARM_FP_OF; break;
		case FPE_FLTUND:	code = D_EXC_ARM_FP_UF; break;
		case FPE_FLTRES:	code = D_EXC_ARM_FP_IX; break;
		default:		code = D_EXC_ARM_FP_UNDEFINED; break;
		}
		(void)fueword32((void *)td->td_frame->tf_elr, &insn);
		subcode = insn;
		break;
	default:
		return (0);
	}

	if (mach_exception_triage(exc, code, subcode) == 0)	/* KERN_SUCCESS */
		return (1);

	switch (exc) {
	case D_EXC_BAD_ACCESS:
		if (code == D_KERN_INVALID_ADDRESS)
			sig = SIGSEGV;
		else if (code == D_KERN_PROTECTION_FAILURE &&
		    addr < vm->vm_stacktop &&
		    addr >= vm->vm_stacktop - lim_max(td, RLIMIT_STACK))
			sig = SIGSEGV;		/* stack overflow */
		else
			sig = SIGBUS;
		sicode = sig == SIGSEGV ? D_SEGV_ACCERR : D_BUS_ADRALN;
		break;
	case D_EXC_BAD_INSTRUCTION:
		sig = SIGILL;
		sicode = D_ILL_ILLTRP;
		break;
	case D_EXC_ARITHMETIC:
		sig = SIGFPE;
		switch (code) {
		case D_EXC_ARM_FP_UF:	sicode = D_FPE_FLTUND; break;
		case D_EXC_ARM_FP_OF:	sicode = D_FPE_FLTOVF; break;
		case D_EXC_ARM_FP_IO:	sicode = D_FPE_FLTINV; break;
		case D_EXC_ARM_FP_DZ:	sicode = D_FPE_FLTDIV; break;
		case D_EXC_ARM_FP_IX:	sicode = D_FPE_FLTRES; break;
		default:		sicode = D_FPE_NOOP; break;
		}
		break;
	default:			/* EXC_BREAKPOINT */
		sig = SIGTRAP;
		sicode = ksi->ksi_code;		/* TRAP_* are the same */
		break;
	}
	ksi->ksi_signo = sig;
	ksi->ksi_code = sicode;		/* darwin_si_code() passes these on */
	return (0);
}
