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
#include <sys/signalvar.h>
#include <sys/syscallsubr.h>
#include <sys/ucontext.h>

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
