/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * libpthread's kernel interface (what xnu's pthread kext does in
 * libpthread/kern/kern_support.c) and Darwin's sigaction, plus the per-process
 * state they keep. FreeBSD has no per-process OSD and Mach already uses
 * p_emuldata, so darwin.ko keeps its own table, cleared on exec and exit and
 * copied on fork (xnu keeps the pthread registration across fork).
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/eventhandler.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/mutex.h>
#include <sys/proc.h>
#include <sys/queue.h>
#include <sys/mman.h>
#include <sys/sched.h>
#include <sys/signalvar.h>
#include <sys/sleepqueue.h>
#include <sys/smp.h>
#include <sys/syscallsubr.h>
#include <sys/umtxvar.h>

#include <machine/frame.h>
#include <machine/pcb.h>

#include <vm/vm.h>
#include <vm/vm_param.h>
#include <vm/pmap.h>
#include <vm/vm_map.h>

#include <compat/darwin/darwin.h>

static MALLOC_DEFINE(M_DARWIN_PROC, "darwin_proc", "Darwin per-process state");

struct darwin_pdata {
	LIST_ENTRY(darwin_pdata) link;
	struct proc	*p;
	bool		registered;
	uint64_t	threadstart;
	uint64_t	wqthread;
	int		pthsize;
	uint32_t	tsd_offset;
	uint64_t	dispatch_queue_offset;
	uint32_t	return_to_kernel_offset;
	uint32_t	mach_thread_self_offset;
	uint64_t	sigtramp;	/* sa_tramp of the last sigaction */
	uint64_t	sigreturn_token; /* xnu's ps_sigreturn_token */
	lwpid_t		main_tid;	/* the thread that registered */
	void		*pthhash;	/* psynch wait queues (darwin_psynch.c) */
	void		*wq;		/* workqueue (darwin_workq.c) */
	/* the argv+env strings exec put on the stack (KERN_PROCARGS) */
	uint64_t	strings;
	size_t		stringlen;
	int		argc;
	/* proc_info: memorystatus dirty bits (xnu's P_DIRTY_*), pcontrol */
	uint32_t	dirty;
	int		pcontrol;
	/* code signing (darwin_cs.c): xnu's p_csflags, signature, p_textoff */
	uint32_t	csflags;
	struct darwin_csblob *cs;
	uint64_t	textoff;
	/* threads with any of xnu's uthread flags below set */
	LIST_HEAD(, darwin_tdata) tdata;
};

/* Per-thread state xnu keeps in uu_flag (bsd/sys/user.h). */
struct darwin_tdata {
	LIST_ENTRY(darwin_tdata) link;
	lwpid_t		tid;
	int		flags;
#define	D_UT_CANCEL		0x01	/* cancel requested (markcancel) */
#define	D_UT_CANCELED		0x02	/* cancel acted on */
#define	D_UT_CANCELDISABLE	0x04
#define	D_UT_NO_SIGMASK		0x08	/* no signals (exiting thread) */
};

/* Threads with a cancel pending, system wide: 0 keeps syscalls fast. */
static u_int darwin_cancel_pending;

#define	DARWIN_PHASH	64
static LIST_HEAD(, darwin_pdata) darwin_phash[DARWIN_PHASH];
static struct mtx darwin_pmtx;
MTX_SYSINIT(darwin_pmtx, &darwin_pmtx, "darwin proc table", MTX_DEF);

#define	PHASH(p)	(&darwin_phash[((uintptr_t)(p) >> 9) % DARWIN_PHASH])

static struct darwin_pdata *
darwin_pdata_find(struct proc *p)
{
	struct darwin_pdata *pd;

	mtx_assert(&darwin_pmtx, MA_OWNED);
	LIST_FOREACH(pd, PHASH(p), link)
		if (pd->p == p)
			return (pd);
	return (NULL);
}

/* The process's entry, created if needed; returned with darwin_pmtx held. */
static struct darwin_pdata *
darwin_pdata_get(struct proc *p)
{
	struct darwin_pdata *pd, *npd;

	npd = malloc(sizeof(*npd), M_DARWIN_PROC, M_WAITOK | M_ZERO);
	/* xnu: a random token per image (execsigs()), kept across fork */
	arc4random_buf(&npd->sigreturn_token, sizeof(npd->sigreturn_token));
	mtx_lock(&darwin_pmtx);
	if ((pd = darwin_pdata_find(p)) == NULL) {
		pd = npd;
		npd = NULL;
		pd->p = p;
		LIST_INSERT_HEAD(PHASH(p), pd, link);
	}
	if (npd != NULL)
		free(npd, M_DARWIN_PROC);
	return (pd);
}

static void
darwin_pdata_free(struct darwin_pdata *pd)
{
	struct darwin_tdata *tdd;

	if (pd == NULL)
		return;
	darwin_cs_rele(pd->cs);
	darwin_workq_free(pd->wq);
	while ((tdd = LIST_FIRST(&pd->tdata)) != NULL) {
		LIST_REMOVE(tdd, link);
		if (tdd->flags & D_UT_CANCEL)
			atomic_subtract_int(&darwin_cancel_pending, 1);
		free(tdd, M_DARWIN_PROC);
	}
	free(pd, M_DARWIN_PROC);
}

static void
darwin_pdata_drop(struct proc *p)
{
	struct darwin_pdata *pd;

	/* psynch state first: it reads the hash pointer from pd */
	_pth_proc_hashdelete(p);
	darwin_psynch_proc_exit(p);
	mtx_lock(&darwin_pmtx);
	if ((pd = darwin_pdata_find(p)) != NULL)
		LIST_REMOVE(pd, link);
	mtx_unlock(&darwin_pmtx);
	darwin_pdata_free(pd);
}

/*
 * Where darwin_copyout_strings put the argument and environment strings of
 * the new image (after sv_onexec_old dropped the old entry); kept across
 * fork with the rest, as the child has the same stack.
 */
void
darwin_pdata_set_strings(struct proc *p, uint64_t addr, size_t len, int argc)
{
	struct darwin_pdata *pd;

	pd = darwin_pdata_get(p);
	pd->strings = addr;
	pd->stringlen = len;
	pd->argc = argc;
	mtx_unlock(&darwin_pmtx);
}

/* Those strings: 0, or ENOENT for a process without them. */
int
darwin_pdata_strings(struct proc *p, uint64_t *addr, size_t *len, int *argc)
{
	struct darwin_pdata *pd;
	int error = ENOENT;

	mtx_lock(&darwin_pmtx);
	if ((pd = darwin_pdata_find(p)) != NULL && pd->stringlen != 0) {
		*addr = pd->strings;
		*len = pd->stringlen;
		*argc = pd->argc;
		error = 0;
	}
	mtx_unlock(&darwin_pmtx);
	return (error);
}

/*
 * proc_info's per-process state (darwin_procinfo.c): the dirty bits and the
 * process control value. A process with no entry has neither (0).
 */
uint32_t
darwin_pdata_dirty(struct proc *p, uint32_t set, uint32_t clear)
{
	struct darwin_pdata *pd;
	uint32_t v = 0;

	if (set == 0 && clear == 0) {
		mtx_lock(&darwin_pmtx);
		if ((pd = darwin_pdata_find(p)) != NULL)
			v = pd->dirty;
		mtx_unlock(&darwin_pmtx);
		return (v);
	}
	pd = darwin_pdata_get(p);
	pd->dirty = (pd->dirty & ~clear) | set;
	v = pd->dirty;
	mtx_unlock(&darwin_pmtx);
	return (v);
}

int
darwin_pdata_pcontrol(struct proc *p, int set, int value)
{
	struct darwin_pdata *pd;
	int v = 0;

	if (!set) {
		mtx_lock(&darwin_pmtx);
		if ((pd = darwin_pdata_find(p)) != NULL)
			v = pd->pcontrol;
		mtx_unlock(&darwin_pmtx);
		return (v);
	}
	pd = darwin_pdata_get(p);
	pd->pcontrol = value;
	mtx_unlock(&darwin_pmtx);
	return (value);
}

/*
 * Code signing state (darwin_cs.c), set by the image activator after
 * sv_onexec_old dropped the old entry; takes the reference on cs. A
 * process with no entry (not a Darwin one) has csflags 0 and no signature.
 */
void
darwin_pdata_set_cs(struct proc *p, uint32_t flags, struct darwin_csblob *cs,
    uint64_t textoff)
{
	struct darwin_pdata *pd;
	struct darwin_csblob *old;

	pd = darwin_pdata_get(p);
	old = pd->cs;
	pd->csflags = flags;
	pd->cs = cs;
	pd->textoff = textoff;
	mtx_unlock(&darwin_pmtx);
	darwin_cs_rele(old);
}

/* The csflags; *csp a held reference to the signature, or NULL. */
uint32_t
darwin_pdata_cs(struct proc *p, struct darwin_csblob **csp, uint64_t *textoff)
{
	struct darwin_pdata *pd;
	uint32_t flags = 0;

	*csp = NULL;
	*textoff = 0;
	mtx_lock(&darwin_pmtx);
	if ((pd = darwin_pdata_find(p)) != NULL) {
		flags = pd->csflags;
		*csp = pd->cs;
		*textoff = pd->textoff;
		darwin_cs_hold(pd->cs);
	}
	mtx_unlock(&darwin_pmtx);
	return (flags);
}

/* Clears, then sets, csflags; *oldp the flags before. */
void
darwin_pdata_csflags(struct proc *p, uint32_t clear, uint32_t set,
    uint32_t *oldp)
{
	struct darwin_pdata *pd;

	*oldp = 0;
	mtx_lock(&darwin_pmtx);
	if ((pd = darwin_pdata_find(p)) != NULL) {
		*oldp = pd->csflags;
		pd->csflags = (pd->csflags & ~clear) | set;
	}
	mtx_unlock(&darwin_pmtx);
}

/* Sets csflags if the process is CS_VALID (0x1), else EINVAL. */
int
darwin_pdata_csflags_valid(struct proc *p, uint32_t set)
{
	struct darwin_pdata *pd;
	int error = EINVAL;

	mtx_lock(&darwin_pmtx);
	if ((pd = darwin_pdata_find(p)) != NULL && (pd->csflags & 0x1) != 0) {
		pd->csflags |= set;
		error = 0;
	}
	mtx_unlock(&darwin_pmtx);
	return (error);
}

/* exec: a new image registers again (sv_onexec_old calls this). */
void
darwin_pdata_exec(struct proc *p)
{

	darwin_pdata_drop(p);
}

static void
darwin_pdata_exit(void *arg __unused, struct proc *p)
{

	if (p->p_sysent == &darwin_sysvec)
		darwin_pdata_drop(p);
}

/* fork: the child keeps the registration (and the trampoline), as in xnu. */
static void
darwin_pdata_fork(void *arg __unused, struct proc *p1, struct proc *p2,
    int flags __unused)
{
	struct darwin_pdata *pd, *npd;

	if (p1->p_sysent != &darwin_sysvec)
		return;
	npd = malloc(sizeof(*npd), M_DARWIN_PROC, M_WAITOK | M_ZERO);
	mtx_lock(&darwin_pmtx);
	if ((pd = darwin_pdata_find(p1)) != NULL) {
		*npd = *pd;
		npd->p = p2;
		/* the forking thread is the child's only, main thread */
		LIST_INIT(&npd->tdata);
		npd->pthhash = NULL;	/* a fresh psynch hash, as xnu */
		npd->wq = NULL;		/* and no workqueue until workq_open */
		npd->main_tid = FIRST_THREAD_IN_PROC(p2) != NULL ?
		    FIRST_THREAD_IN_PROC(p2)->td_tid : 0;
		darwin_cs_hold(npd->cs);	/* same image, same csflags */
		LIST_INSERT_HEAD(PHASH(p2), npd, link);
		npd = NULL;
	}
	mtx_unlock(&darwin_pmtx);
	free(npd, M_DARWIN_PROC);
}

static eventhandler_tag darwin_exit_tag, darwin_fork_tag;

/*
 * mach.ko's thread_info(THREAD_IDENTIFIER_INFO): xnu thread_dispatchqaddr()
 * is the thread's TSD base plus the dispatchqueue_offset the process gave
 * bsdthread_register (0 if it gave none).
 */
static uint64_t
darwin_dispatch_qaddr(struct proc *p, uint64_t thread_handle)
{
	struct darwin_pdata *pd;
	uint64_t off = 0;

	mtx_lock(&darwin_pmtx);
	if ((pd = darwin_pdata_find(p)) != NULL)
		off = pd->dispatch_queue_offset;
	mtx_unlock(&darwin_pmtx);
	return (thread_handle + off);
}

void
darwin_pthread_init(void)
{
	int i;

	for (i = 0; i < DARWIN_PHASH; i++)
		LIST_INIT(&darwin_phash[i]);
	darwin_exit_tag = EVENTHANDLER_REGISTER(process_exit,
	    darwin_pdata_exit, NULL, EVENTHANDLER_PRI_ANY);
	darwin_fork_tag = EVENTHANDLER_REGISTER(process_fork,
	    darwin_pdata_fork, NULL, EVENTHANDLER_PRI_ANY);
	mach_thread_dispatch_qaddr_hook = darwin_dispatch_qaddr;
}

void
darwin_pthread_fini(void)
{
	struct darwin_pdata *pd;
	int i;

	mach_thread_dispatch_qaddr_hook = NULL;
	EVENTHANDLER_DEREGISTER(process_exit, darwin_exit_tag);
	EVENTHANDLER_DEREGISTER(process_fork, darwin_fork_tag);
	for (i = 0; i < DARWIN_PHASH; i++)
		while ((pd = LIST_FIRST(&darwin_phash[i])) != NULL) {
			LIST_REMOVE(pd, link);
			darwin_pdata_free(pd);
		}
}

/* ---- bsdthread_register ---- */

/* libpthread/kern/kern_internal.h */
struct darwin_pthread_registration_data {
	uint64_t	version;
	uint64_t	dispatch_queue_offset;
	uint64_t	main_qos;
	uint32_t	tsd_offset;
	uint32_t	return_to_kernel_offset;
	uint32_t	mach_thread_self_offset;
	uint64_t	stack_addr_hint;
	uint32_t	mutex_default_policy;
	uint32_t	joinable_offset_bits;
} __packed;

#define	MAX_PTHREAD_SIZE		(64 * 1024)
#define	PTHREAD_FEATURE_DISPATCHFUNC	0x01
#define	PTHREAD_FEATURE_FINEPRIO	0x02
#define	PTHREAD_FEATURE_BSDTHREADCTL	0x04
#define	PTHREAD_FEATURE_SETSELF		0x08
#define	PTHREAD_FEATURE_QOS_MAINTENANCE	0x10
#define	PTHREAD_FEATURE_QOS_DEFAULT	0x40000000
/*
 * xnu reports PTHREAD_FEATURE_SUPPORTED, which also has KEVENT and
 * WORKLOOP: kevent and workloop workqueue threads aren't given out here
 * (darwin_workq.c).
 */
#define	DARWIN_PTHREAD_FEATURES	(PTHREAD_FEATURE_DISPATCHFUNC |		\
	PTHREAD_FEATURE_FINEPRIO |					\
	PTHREAD_FEATURE_BSDTHREADCTL | PTHREAD_FEATURE_SETSELF |	\
	PTHREAD_FEATURE_QOS_MAINTENANCE | PTHREAD_FEATURE_QOS_DEFAULT)

/*
 * bsdthread_register(threadstart, wqthread, pthsize, data, datasize,
 * dispatchqueue_offset): as _bsdthread_register in kern_support.c.
 */
int
darwin_bsdthread_register(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct proc *p = td->td_proc;
	struct darwin_pthread_registration_data data;
	struct darwin_pdata *pd;
	size_t sz = 0;
	uint32_t max_tsd_offset;
	int pthsize = (int)a[2];
	int error;

	if (pthsize < 0 || pthsize > MAX_PTHREAD_SIZE)
		return (EINVAL);
	memset(&data, 0, sizeof(data));
	if (a[3] != 0) {
		if ((size_t)a[4] < sizeof(data.version))
			return (EINVAL);
		sz = MIN(sizeof(data), (size_t)a[4]);
		if ((error = copyin((void *)a[3], &data, sz)) != 0)
			return (error);
		if (data.version != (uint64_t)a[4])
			return (EINVAL);
	} else
		data.dispatch_queue_offset = (uint64_t)a[5];

	pd = darwin_pdata_get(p);
	if (pd->registered) {
		mtx_unlock(&darwin_pmtx);
		return (EINVAL);
	}
	pd->threadstart = (uint64_t)a[0];
	pd->wqthread = (uint64_t)a[1];
	pd->pthsize = pthsize;
	pd->registered = true;
	pd->main_tid = td->td_tid;	/* xnu: THREAD_TAG_MAINTHREAD */
	if ((uint32_t)pthsize >= sizeof(uint64_t) &&
	    data.tsd_offset <= (uint32_t)pthsize - sizeof(uint64_t)) {
		max_tsd_offset = (uint32_t)pthsize - data.tsd_offset -
		    sizeof(uint64_t);
	} else {
		data.tsd_offset = 0;
		max_tsd_offset = 0;
	}
	pd->tsd_offset = data.tsd_offset;
	if (data.dispatch_queue_offset > max_tsd_offset)
		data.dispatch_queue_offset = 0;
	pd->dispatch_queue_offset = data.dispatch_queue_offset;
	if (data.return_to_kernel_offset > max_tsd_offset)
		data.return_to_kernel_offset = 0;
	pd->return_to_kernel_offset = data.return_to_kernel_offset;
	if (data.mach_thread_self_offset > max_tsd_offset)
		data.mach_thread_self_offset = 0;
	pd->mach_thread_self_offset = data.mach_thread_self_offset;
	mtx_unlock(&darwin_pmtx);

	if (a[3] != 0) {
		data.version = sizeof(data);
		/* No QoS policy on the main thread: unspecified (0). */
		data.main_qos = 0;
		/* arm64: thread stacks go below the main thread's stack. */
		data.stack_addr_hint = trunc_page(p->p_vmspace->vm_stacktop);
		/* the kext's default (no pthread_mutex_default_policy boot-arg) */
		data.mutex_default_policy = 0;
		if (copyout(&data, (void *)a[3], sz) != 0)
			return (EINVAL);
	}
	td->td_retval[0] = DARWIN_PTHREAD_FEATURES;
	return (0);
}

/* ---- bsdthread_ctl ---- */

#define	BSDTHREAD_CTL_SET_QOS			0x10
#define	BSDTHREAD_CTL_GET_QOS			0x20
#define	BSDTHREAD_CTL_QOS_OVERRIDE_START	0x40
#define	BSDTHREAD_CTL_QOS_OVERRIDE_END		0x80
#define	BSDTHREAD_CTL_SET_SELF			0x100
#define	BSDTHREAD_CTL_QOS_OVERRIDE_RESET	0x200
#define	BSDTHREAD_CTL_QOS_OVERRIDE_DISPATCH	0x400
#define	BSDTHREAD_CTL_QOS_DISPATCH_ASYNCHRONOUS_OVERRIDE_ADD	0x401
#define	BSDTHREAD_CTL_QOS_DISPATCH_ASYNCHRONOUS_OVERRIDE_RESET	0x402
#define	BSDTHREAD_CTL_QOS_MAX_PARALLELISM	0x800
#define	BSDTHREAD_CTL_WORKQ_ALLOW_KILL		0x1000

/*
 * bsdthread_ctl(cmd, arg1, arg2, arg3). There is no QoS scheduling here:
 * QoS and override requests are accepted and have no effect.
 */
int
darwin_bsdthread_ctl(struct thread *td, void *argp)
{
	register_t *a = argp;

	td->td_retval[0] = 0;
	switch ((int)a[0]) {
	case BSDTHREAD_CTL_SET_QOS:
	case BSDTHREAD_CTL_QOS_OVERRIDE_START:
	case BSDTHREAD_CTL_QOS_OVERRIDE_END:
	case BSDTHREAD_CTL_SET_SELF:
	case BSDTHREAD_CTL_QOS_OVERRIDE_RESET:
	case BSDTHREAD_CTL_QOS_OVERRIDE_DISPATCH:
	case BSDTHREAD_CTL_QOS_DISPATCH_ASYNCHRONOUS_OVERRIDE_ADD:
	case BSDTHREAD_CTL_QOS_DISPATCH_ASYNCHRONOUS_OVERRIDE_RESET:
		return (0);
	case BSDTHREAD_CTL_WORKQ_ALLOW_KILL:
		/* xnu: EINVAL unless a workqueue thread */
		return (darwin_workq_allow_kill(td, (int)a[1]));
	case BSDTHREAD_CTL_GET_QOS:
		return (0);		/* unspecified */
	case BSDTHREAD_CTL_QOS_MAX_PARALLELISM:
		td->td_retval[0] = mp_ncpus;
		return (0);
	default:
		DARWIN_DPRINTF("pid %d: bsdthread_ctl %#x not supported\n",
		    td->td_proc->p_pid, (int)a[0]);
		return (EINVAL);
	}
}

/* ---- sigaction ---- */

/* xnu bsd/sys/signal.h: struct __sigaction (in) and struct sigaction (out) */
struct darwin___sigaction {
	uint64_t	handler;
	uint64_t	sa_tramp;
	uint32_t	sa_mask;
	int32_t		sa_flags;
};

struct darwin_sigaction {
	uint64_t	handler;
	uint32_t	sa_mask;
	int32_t		sa_flags;
};

/* SA_* values below 0x100 are FreeBSD's too; SA_USERTRAMP is Darwin's. */
#define	D_SA_FLAGS_MASK	0x7f

/* sigaction(sig, struct __sigaction *nsa, struct sigaction *osa) */
int
darwin_sigaction(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct darwin___sigaction dnsa;
	struct darwin_sigaction dosa;
	struct sigaction nsa, osa;
	struct darwin_pdata *pd;
	int sig = (int)a[0], error;

	if (a[1] != 0) {
		if ((error = copyin((void *)a[1], &dnsa, sizeof(dnsa))) != 0)
			return (error);
		memset(&nsa, 0, sizeof(nsa));
		nsa.sa_handler = (void (*)(int))(uintptr_t)dnsa.handler;
		SIGEMPTYSET(nsa.sa_mask);
		nsa.sa_mask.__bits[0] = dnsa.sa_mask;
		nsa.sa_flags = dnsa.sa_flags & D_SA_FLAGS_MASK;
	}
	error = kern_sigaction(td, sig, a[1] != 0 ? &nsa : NULL,
	    a[2] != 0 ? &osa : NULL, 0);
	if (error != 0)
		return (error);
	if (a[1] != 0 && dnsa.sa_tramp != 0) {
		pd = darwin_pdata_get(td->td_proc);
		pd->sigtramp = dnsa.sa_tramp;
		mtx_unlock(&darwin_pmtx);
	}
	if (a[2] != 0) {
		memset(&dosa, 0, sizeof(dosa));
		dosa.handler = (uint64_t)(uintptr_t)osa.sa_handler;
		dosa.sa_mask = osa.sa_mask.__bits[0];
		dosa.sa_flags = osa.sa_flags & D_SA_FLAGS_MASK;
		error = copyout(&dosa, (void *)a[2], sizeof(dosa));
	}
	return (error);
}

/*
 * __semwait_signal(cond_sem, mutex_sem, timeout, relative, tv_sec, tv_nsec)
 * and __semwait_signal_nocancel (334, 423), as xnu's bsd/kern/kern_sig.c:
 * wait on the Mach semaphore cond_sem, first signalling mutex_sem if it is
 * not 0, for at most the (relative or absolute) time given.  Seconds that
 * don't fit in 32 bits are cut to 0xFFFFFFFF, and a wait that then succeeds
 * reports EINTR.  Pthread cancellation isn't implemented yet, so 334 is
 * the same as 423.
 */
#define	D_KERN_SUCCESS			0
#define	D_KERN_ABORTED			14
#define	D_KERN_OPERATION_TIMED_OUT	49

int
darwin_semwait_signal(struct thread *td, void *argp)
{
	register_t *a = argp;
	uint32_t cond_sem = (uint32_t)a[0], mutex_sem = (uint32_t)a[1];
	int64_t sec = (int64_t)a[4];
	int32_t nsec = (int32_t)a[5];
	struct timespec now;
	uint32_t then_sec = 0;
	int32_t then_nsec = 0;
	int flags = 0, truncated = 0, kr;

	if ((int)a[2] != 0) {
		if ((sec & 0xFFFFFFFF00000000LL) != 0) {
			sec = 0xFFFFFFFF;
			nsec = 0;
			truncated = 1;
		}
		if ((int)a[3] != 0) {
			then_sec = (uint32_t)sec;
			then_nsec = nsec;
		} else {
			nanotime(&now);
			if (now.tv_sec == sec ? now.tv_nsec > nsec :
			    now.tv_sec > sec) {
				then_sec = 0;
				then_nsec = 0;
			} else {
				then_sec = (uint32_t)(sec - now.tv_sec);
				then_nsec = (int32_t)(nsec - now.tv_nsec);
				if (then_nsec < 0) {
					then_nsec += 1000000000;
					then_sec--;
				}
			}
		}
		flags |= DARWIN_SEMA_WAIT_TIMED;
	}
	if (mutex_sem != 0)
		flags |= DARWIN_SEMA_WAIT_SIGNAL;
	kr = semaphore_wait_names(cond_sem, mutex_sem, flags, then_sec,
	    then_nsec);
	switch (kr) {
	case D_KERN_SUCCESS:
		return (truncated ? EINTR : 0);
	case D_KERN_ABORTED:
		return (EINTR);
	case D_KERN_OPERATION_TIMED_OUT:
		return (ETIMEDOUT);
	default:
		return (EINVAL);
	}
}

/*
 * What the workqueue needs from bsdthread_register: false if the process
 * didn't register (xnu: P_LREGISTER).  Any out pointer may be NULL.
 */
bool
darwin_wq_params(struct proc *p, uint64_t *wqthreadp, int *pthsizep,
    uint32_t *tsd_offsetp)
{
	struct darwin_pdata *pd;
	bool r = false;

	mtx_lock(&darwin_pmtx);
	if ((pd = darwin_pdata_find(p)) != NULL && pd->registered) {
		if (wqthreadp != NULL)
			*wqthreadp = pd->wqthread;
		if (pthsizep != NULL)
			*pthsizep = pd->pthsize;
		if (tsd_offsetp != NULL)
			*tsd_offsetp = pd->tsd_offset;
		r = true;
	}
	mtx_unlock(&darwin_pmtx);
	return (r);
}

void *
darwin_proc_get_wq(struct proc *p)
{
	struct darwin_pdata *pd;
	void *wq = NULL;

	mtx_lock(&darwin_pmtx);
	if ((pd = darwin_pdata_find(p)) != NULL)
		wq = pd->wq;
	mtx_unlock(&darwin_pmtx);
	return (wq);
}

/* Install it if there is none yet (false: the caller's wasn't taken). */
bool
darwin_proc_set_wq(struct proc *p, void *wq)
{
	struct darwin_pdata *pd;
	bool set = false;

	pd = darwin_pdata_get(p);
	if (pd->wq == NULL) {
		pd->wq = wq;
		set = true;
	}
	mtx_unlock(&darwin_pmtx);
	return (set);
}

/* The process's psynch hash (xnu: proc_get/set_pthhash). */
void *
darwin_proc_get_pthhash(struct proc *p)
{
	struct darwin_pdata *pd;
	void *h = NULL;

	mtx_lock(&darwin_pmtx);
	if ((pd = darwin_pdata_find(p)) != NULL)
		h = pd->pthhash;
	mtx_unlock(&darwin_pmtx);
	return (h);
}

/*
 * Set it, or clear it (h NULL).  A hash is only installed if there is none
 * yet (two threads' first psynch calls may race): false means the caller's
 * h wasn't taken.
 */
bool
darwin_proc_set_pthhash(struct proc *p, void *h)
{
	struct darwin_pdata *pd;
	bool set = true;

	if (h == NULL) {
		mtx_lock(&darwin_pmtx);
		if ((pd = darwin_pdata_find(p)) != NULL)
			pd->pthhash = NULL;
		mtx_unlock(&darwin_pmtx);
		return (true);
	}
	pd = darwin_pdata_get(p);
	if (pd->pthhash == NULL)
		pd->pthhash = h;
	else
		set = false;
	mtx_unlock(&darwin_pmtx);
	return (set);
}

/*
 * The signal trampoline libSystem registered with sigaction (sa_tramp) and
 * the process's sigreturn token, for darwin_signal.c.  false if the process
 * never registered a trampoline.
 */
bool
darwin_sig_tramp(struct proc *p, uint64_t *trampp, uint64_t *tokenp)
{
	struct darwin_pdata *pd;
	bool r = false;

	mtx_lock(&darwin_pmtx);
	if ((pd = darwin_pdata_find(p)) != NULL && pd->sigtramp != 0) {
		*trampp = pd->sigtramp;
		*tokenp = pd->sigreturn_token;
		r = true;
	}
	mtx_unlock(&darwin_pmtx);
	return (r);
}

/* ---- threads: libpthread/kern/kern_support.c, bsd/kern/kern_sig.c ---- */

/* libpthread/kern/kern_support.c */
#define	PTHREAD_START_CUSTOM		0x01000000
#define	PTHREAD_START_SETSCHED		0x02000000
#define	PTHREAD_START_QOSCLASS		0x08000000
#define	PTHREAD_START_TSD_BASE_SET	0x10000000
#define	PTHREAD_START_SUSPENDED		0x20000000

#define	DARWIN_NSIG			32	/* bsd/sys/signal.h */

struct darwin_thread_start {
	uint64_t	threadstart;
	uint64_t	func, funcarg, stack, pthread;
	uint32_t	flags;
	uint32_t	tsd_offset;
	uint32_t	mach_thread_self_offset;
	mach_port_name_t port;		/* out */
};

/*
 * thread_create() callback, in the creator's context before the new thread
 * runs: its thread port in the task's space, then the registers xnu's
 * _bsdthread_create gives it (arm64: pc = the registered thread_start,
 * x0 = pthread, x1 = thread port, x2 = function, x3 = argument,
 * x4 = stack, x5 = flags, sp = stack) and its TSD base in TPIDRRO_EL0.
 */
static int
darwin_thread_init(struct thread *newtd, void *thunk)
{
	struct darwin_thread_start *ts = thunk;
	struct trapframe *tf = newtd->td_frame;
	uint64_t port64;
	int error;

	if ((error = mach_darwin_thread_port(newtd, &ts->port)) != 0)
		return (error);
	if (ts->tsd_offset != 0) {
		newtd->td_pcb->pcb_tpidrro_el0 = ts->pthread + ts->tsd_offset;
		ts->flags |= PTHREAD_START_TSD_BASE_SET;
	}
	/* "so that libpthread can observe the kernel supports this flag" */
	ts->flags &= ~PTHREAD_START_SUSPENDED;

	memset(tf->tf_x, 0, sizeof(tf->tf_x));
	tf->tf_elr = ts->threadstart;
	tf->tf_sp = ts->stack;
	tf->tf_lr = 0;
	tf->tf_x[0] = ts->pthread;
	tf->tf_x[1] = ts->port;
	tf->tf_x[2] = ts->func;
	tf->tf_x[3] = ts->funcarg;
	tf->tf_x[4] = ts->stack;
	tf->tf_x[5] = ts->flags;

	if (ts->mach_thread_self_offset != 0 && ts->tsd_offset != 0) {
		port64 = ts->port;
		error = copyout(&port64, (void *)(uintptr_t)(ts->pthread +
		    ts->tsd_offset + ts->mach_thread_self_offset),
		    sizeof(port64));
	}
	if (error != 0) {
		(void)mach_darwin_port_deallocate(ts->port);
		ts->port = MACH_PORT_NAME_NULL;
	}
	return (error);
}

/*
 * bsdthread_create(func, func_arg, stack, pthread, flags) (360): as
 * _bsdthread_create.  Only PTHREAD_START_CUSTOM (the caller's own stack)
 * exists in current libpthread, and only it is accepted, as in xnu.
 * Scheduling and QoS flags are accepted and have no effect here, and
 * PTHREAD_START_SUSPENDED isn't supported (ENOTSUP).
 */
int
darwin_bsdthread_create(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct darwin_thread_start ts;
	struct darwin_pdata *pd;
	int error;

	memset(&ts, 0, sizeof(ts));
	mtx_lock(&darwin_pmtx);
	pd = darwin_pdata_find(td->td_proc);
	if (pd == NULL || !pd->registered) {
		mtx_unlock(&darwin_pmtx);
		return (EINVAL);
	}
	ts.threadstart = pd->threadstart;
	ts.tsd_offset = pd->tsd_offset;
	ts.mach_thread_self_offset = pd->mach_thread_self_offset;
	mtx_unlock(&darwin_pmtx);

	ts.func = (uint64_t)a[0];
	ts.funcarg = (uint64_t)a[1];
	ts.stack = (uint64_t)a[2];
	ts.pthread = (uint64_t)a[3];
	ts.flags = (uint32_t)a[4];
	if ((ts.flags & PTHREAD_START_CUSTOM) == 0)
		return (EINVAL);
	if (ts.flags & PTHREAD_START_SUSPENDED) {
		DARWIN_DPRINTF("pid %d: bsdthread_create: suspended start "
		    "not supported\n", td->td_proc->p_pid);
		return (ENOTSUP);
	}
	error = thread_create(td, NULL, darwin_thread_init, &ts);
	if (error != 0)
		return (error);
	td->td_retval[0] = ts.pthread;
	return (0);
}

static struct darwin_tdata *
darwin_tdata_find(struct darwin_pdata *pd, lwpid_t tid)
{
	struct darwin_tdata *tdd;

	mtx_assert(&darwin_pmtx, MA_OWNED);
	LIST_FOREACH(tdd, &pd->tdata, link)
		if (tdd->tid == tid)
			return (tdd);
	return (NULL);
}

/*
 * The thread's flags record, made if needed; returned with darwin_pmtx
 * held, and pd set to its process's entry.
 */
static struct darwin_tdata *
darwin_tdata_get(struct proc *p, lwpid_t tid, struct darwin_pdata **pdp)
{
	struct darwin_tdata *tdd, *ntdd;
	struct darwin_pdata *pd;

	ntdd = malloc(sizeof(*ntdd), M_DARWIN_PROC, M_WAITOK | M_ZERO);
	ntdd->tid = tid;
	pd = darwin_pdata_get(p);
	if ((tdd = darwin_tdata_find(pd, tid)) == NULL) {
		tdd = ntdd;
		ntdd = NULL;
		LIST_INSERT_HEAD(&pd->tdata, tdd, link);
	}
	free(ntdd, M_DARWIN_PROC);		/* doesn't sleep */
	*pdp = pd;
	return (tdd);
}

static void
darwin_tdata_drop(struct darwin_pdata *pd, lwpid_t tid)
{
	struct darwin_tdata *tdd;

	mtx_assert(&darwin_pmtx, MA_OWNED);
	if ((tdd = darwin_tdata_find(pd, tid)) == NULL)
		return;
	LIST_REMOVE(tdd, link);
	if (tdd->flags & D_UT_CANCEL)
		atomic_subtract_int(&darwin_cancel_pending, 1);
	free(tdd, M_DARWIN_PROC);
}

static int
darwin_tdata_flags(struct proc *p, lwpid_t tid)
{
	struct darwin_pdata *pd;
	struct darwin_tdata *tdd;
	int flags = 0;

	mtx_lock(&darwin_pmtx);
	if ((pd = darwin_pdata_find(p)) != NULL &&
	    (tdd = darwin_tdata_find(pd, tid)) != NULL)
		flags = tdd->flags;
	mtx_unlock(&darwin_pmtx);
	return (flags);
}

/*
 * bsdthread_terminate(stackaddr, freesize, port, sem) (361): as
 * _bsdthread_terminate.  The stack goes (the main thread's is made
 * reusable and inaccessible instead), sem is signalled, port released,
 * and the thread ends.  If it is the last one the process exits (0).
 */
int
darwin_bsdthread_terminate(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct proc *p = td->td_proc;
	struct darwin_pdata *pd;
	uintptr_t addr = (uintptr_t)a[0];
	size_t size = (size_t)a[1];
	mach_port_name_t port = (mach_port_name_t)a[2];
	mach_port_name_t sem = (mach_port_name_t)a[3];
	bool main_thread = false;

	mtx_lock(&darwin_pmtx);
	if ((pd = darwin_pdata_find(p)) != NULL) {
		main_thread = (pd->main_tid == td->td_tid);
		darwin_tdata_drop(pd, td->td_tid);
	}
	mtx_unlock(&darwin_pmtx);

	if (size != 0 && addr != 0) {
		if (main_thread) {
			/* xnu: VM_BEHAVIOR_REUSABLE, then VM_PROT_NONE */
			size = trunc_page(size - 1);
			if (kern_madvise(td, addr, size, MADV_FREE) == 0)
				(void)kern_mprotect(td, addr, size,
				    VM_PROT_NONE, 0);
		} else
			(void)kern_munmap(td, addr, size);
	}
	if (sem != MACH_PORT_NAME_NULL)
		(void)semaphore_signal_internal_trap(sem);
	if (port != MACH_PORT_NAME_NULL)
		(void)mach_darwin_port_deallocate(port);

	darwin_psynch_thread_exit(td);
	darwin_workq_thread_exit(td);
	umtx_thread_exit(td);
	if (kern_thr_exit(td) == 0)
		exit1(td, 0, 0);	/* the last thread */
	/* NOTREACHED */
	return (0);
}

/*
 * __pthread_kill(thread_port, sig) (328), as xnu's: ESRCH if the port
 * isn't a thread's, or the thread disabled its signals; EINVAL for a
 * signal >= NSIG; sig 0 only checks.  The signal goes to that thread.
 */
int
darwin_pthread_kill(struct thread *td, void *argp)
{
	register_t *a = argp;
	int sig = (int)a[1], error;
	struct thread *ttd;
	ksiginfo_t ksi;
	lwpid_t tid;
	pid_t pid;

	if (mach_darwin_port_to_thread((mach_port_name_t)a[0], &pid,
	    &tid) != 0)
		return (ESRCH);
	if ((u_int)sig >= DARWIN_NSIG)
		return (EINVAL);
	if ((ttd = tdfind(tid, pid)) == NULL)
		return (ESRCH);
	/* proc locked */
	if (darwin_tdata_flags(ttd->td_proc, tid) & D_UT_NO_SIGMASK) {
		PROC_UNLOCK(ttd->td_proc);
		return (ESRCH);
	}
	/* xnu: a workqueue thread only if it allowed it */
	if (darwin_workq_kill_denied(ttd->td_proc, tid)) {
		PROC_UNLOCK(ttd->td_proc);
		return (ENOTSUP);
	}
	error = p_cansignal(td, ttd->td_proc, sig);
	if (error == 0 && sig != 0) {
		ksiginfo_init(&ksi);
		ksi.ksi_signo = sig;
		ksi.ksi_code = SI_LWP;
		ksi.ksi_pid = td->td_proc->p_pid;
		ksi.ksi_uid = td->td_ucred->cr_ruid;
		tdksignal(ttd, sig, &ksi);
	}
	PROC_UNLOCK(ttd->td_proc);
	return (error);
}

/*
 * __disable_threadsignal(value) (331): xnu marks the thread UT_NO_SIGMASK
 * and UT_CANCELDISABLE (pthread_kill gets ESRCH, signals for the process
 * go to other threads, no more cancellation).  Here the flags, and every
 * signal blocked, which hands the process's signals to other threads.
 */
int
darwin_disable_threadsignal(struct thread *td, void *argp __unused)
{
	struct darwin_pdata *pd;
	struct darwin_tdata *tdd;
	sigset_t all;

	tdd = darwin_tdata_get(td->td_proc, td->td_tid, &pd);
	tdd->flags |= D_UT_NO_SIGMASK | D_UT_CANCELDISABLE;
	mtx_unlock(&darwin_pmtx);
	SIGFILLSET(all);
	(void)kern_sigprocmask(td, SIG_SETMASK, &all, NULL, 0);
	return (0);
}

/*
 * Pthread cancellation, as xnu's bsd/kern/kern_sig.c.  Every syscall with
 * a _nocancel twin is a cancellation point: with a cancel pending (and not
 * disabled) it fails with EINTR before doing anything, and libSystem's
 * cerror() then sees the thread is canceled (__pthread_canceled(0)) and
 * exits it.  __pthread_markcancel also interrupts the target if it is
 * asleep in a cancellation point (xnu's thread_abort_safely()).
 * xnu's UT_NOTCANCELPT is not kept: whether the target is at a
 * cancellation point is read from the syscall it is in.
 */
static uint8_t darwin_cancel_map[DARWIN_SYS_MAXSYSCALL / 8 + 1];

/* bsd/kern/syscalls.master: the calls that have a _nocancel variant */
static const uint16_t darwin_cancel_list[] = {
	3, 4, 5, 6, 7, 27, 28, 29, 30, 65, 92, 93, 95, 98, 111, 120, 121,
	133, 153, 154, 173, 230, 260, 261, 271, 315, 330, 334, 370, 394,
	463, 540, 541,
};

void
darwin_cancel_init(void)
{
	u_int i;

	for (i = 0; i < nitems(darwin_cancel_list); i++)
		darwin_cancel_map[darwin_cancel_list[i] / 8] |=
		    1 << (darwin_cancel_list[i] % 8);
}

static bool
darwin_is_cancel_point(u_int code)
{

	return (code < DARWIN_SYS_MAXSYSCALL &&
	    (darwin_cancel_map[code / 8] & (1 << (code % 8))) != 0);
}

/* xnu's uthread_is_cancelled(): a cancel pending and acted on? */
bool
darwin_thread_canceled(struct thread *td)
{
	int flags;

	if (atomic_load_int(&darwin_cancel_pending) == 0)
		return (false);
	flags = darwin_tdata_flags(td->td_proc, td->td_tid);
	return ((flags & (D_UT_CANCELDISABLE | D_UT_CANCEL |
	    D_UT_CANCELED)) == D_UT_CANCEL);
}

/* At syscall entry: whether this call must fail with EINTR (canceled). */
bool
darwin_syscall_canceled(struct thread *td, u_int code)
{
	int flags;

	if (__predict_true(atomic_load_int(&darwin_cancel_pending) == 0) ||
	    !darwin_is_cancel_point(code))
		return (false);
	flags = darwin_tdata_flags(td->td_proc, td->td_tid);
	return ((flags & (D_UT_CANCELDISABLE | D_UT_CANCEL |
	    D_UT_CANCELED)) == D_UT_CANCEL);
}

/* __pthread_markcancel(thread_port) (332) */
int
darwin_pthread_markcancel(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct darwin_pdata *pd;
	struct darwin_tdata *tdd;
	struct thread *ttd;
	bool interrupt = false;
	lwpid_t tid;
	pid_t pid;

	if (mach_darwin_port_to_thread((mach_port_name_t)a[0], &pid,
	    &tid) != 0 || pid != td->td_proc->p_pid)
		return (ESRCH);
	tdd = darwin_tdata_get(td->td_proc, tid, &pd);
	if ((tdd->flags & (D_UT_CANCEL | D_UT_CANCELED)) == 0) {
		tdd->flags |= D_UT_CANCEL | D_UT_NO_SIGMASK;
		atomic_add_int(&darwin_cancel_pending, 1);
		interrupt = (tdd->flags & D_UT_CANCELDISABLE) == 0;
	}
	mtx_unlock(&darwin_pmtx);
	if (!interrupt || (ttd = tdfind(tid, pid)) == NULL)
		return (0);
	/* proc locked */
	thread_lock(ttd);
	/*
	 * Asleep interruptibly in the syscall td_sa names: a cancellation
	 * point, or psynch_cvwait (305), which xnu's thread_abort_safely()
	 * reaches too (pthread_cond_wait is one).
	 */
	if (TD_ON_SLEEPQ(ttd) && (ttd->td_flags & TDF_SINTR) != 0 &&
	    (darwin_is_cancel_point(ttd->td_sa.code) ||
	    ttd->td_sa.code == 305))
		sleepq_abort(ttd, EINTR);	/* unlocks the thread */
	else
		thread_unlock(ttd);
	PROC_UNLOCK(ttd->td_proc);
	return (0);
}

/*
 * __pthread_canceled(action) (333): 1 enables cancellation, 2 disables it,
 * 0 acts on a pending cancel (0) or says there is none (EINVAL).
 */
int
darwin_pthread_canceled(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct darwin_pdata *pd;
	struct darwin_tdata *tdd;
	int error = 0;

	tdd = darwin_tdata_get(td->td_proc, td->td_tid, &pd);
	switch ((int)a[0]) {
	case 1:
		tdd->flags &= ~D_UT_CANCELDISABLE;
		break;
	case 2:
		tdd->flags |= D_UT_CANCELDISABLE;
		break;
	default:
		if ((tdd->flags & (D_UT_CANCELDISABLE | D_UT_CANCEL |
		    D_UT_CANCELED)) == D_UT_CANCEL) {
			tdd->flags &= ~D_UT_CANCEL;
			tdd->flags |= D_UT_CANCELED | D_UT_NO_SIGMASK;
			atomic_subtract_int(&darwin_cancel_pending, 1);
		} else
			error = EINVAL;
		break;
	}
	mtx_unlock(&darwin_pmtx);
	return (error);
}

/* osfmk/mach/thread_switch.h */
#define	SWITCH_OPTION_NONE			0
#define	SWITCH_OPTION_DEPRESS			1
#define	SWITCH_OPTION_WAIT			2
#define	SWITCH_OPTION_DISPATCH_CONTENTION	3
#define	SWITCH_OPTION_OSLOCK_DEPRESS		4
#define	SWITCH_OPTION_OSLOCK_WAIT		5

/*
 * swtch_pri(pri) and swtch(), Mach traps -59 and -60, as xnu's
 * osfmk/kern/syscall_subr.c: when no other thread should run here, return
 * FALSE at once; else yield (swtch_pri depresses its priority for the yield
 * first) and return whether a yield is still due. sched_runnable() is
 * FreeBSD's "another thread is runnable on this CPU"; the yield is
 * sched_relinquish() without the depression, as thread_switch's DEPRESS
 * options below (this port's choice).
 */
int
darwin_swtch_pri(struct thread *td, void *argp __unused)
{

	if (!sched_runnable()) {
		td->td_retval[0] = 0;		/* FALSE */
		return (0);
	}
	sched_relinquish(td);
	td->td_retval[0] = sched_runnable() != 0;
	return (0);
}

/*
 * thread_switch(thread_name, option, option_time), Mach trap -61, as
 * xnu's osfmk/kern/syscall_subr.c: the WAIT options block for option_time
 * (ms; us for DISPATCH_CONTENTION), interruptibly; the others yield.
 * FreeBSD can't hand the CPU to the named thread, and the DEPRESS options
 * yield instead of lowering the priority for option_time (this port's
 * choice; mach.ko's thread_switch lowers it for good).
 */
int
darwin_thread_switch(struct thread *td, void *argp)
{
	register_t *a = argp;
	int option = (int)a[1];
	uint32_t t = (uint32_t)a[2];
	sbintime_t sbt;

	switch (option) {
	case SWITCH_OPTION_NONE:
	case SWITCH_OPTION_DEPRESS:
	case SWITCH_OPTION_OSLOCK_DEPRESS:
		sched_relinquish(td);
		break;
	case SWITCH_OPTION_WAIT:
	case SWITCH_OPTION_OSLOCK_WAIT:
	case SWITCH_OPTION_DISPATCH_CONTENTION:
		sbt = option == SWITCH_OPTION_DISPATCH_CONTENTION ?
		    ustosbt(t) : mstosbt(t);
		if (sbt == 0)
			sched_relinquish(td);
		else
			(void)tsleep_sbt(&sbt, PCATCH, "thrswt", sbt, 0, 0);
		break;
	default:
		td->td_retval[0] = 4;		/* KERN_INVALID_ARGUMENT */
		return (0);
	}
	td->td_retval[0] = 0;			/* KERN_SUCCESS */
	return (0);
}
