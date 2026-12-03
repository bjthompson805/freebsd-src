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
#include <sys/signalvar.h>
#include <sys/smp.h>
#include <sys/syscallsubr.h>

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
};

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
darwin_pdata_drop(struct proc *p)
{
	struct darwin_pdata *pd;

	mtx_lock(&darwin_pmtx);
	if ((pd = darwin_pdata_find(p)) != NULL)
		LIST_REMOVE(pd, link);
	mtx_unlock(&darwin_pmtx);
	free(pd, M_DARWIN_PROC);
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
		LIST_INSERT_HEAD(PHASH(p2), npd, link);
		npd = NULL;
	}
	mtx_unlock(&darwin_pmtx);
	free(npd, M_DARWIN_PROC);
}

static eventhandler_tag darwin_exit_tag, darwin_fork_tag;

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
}

void
darwin_pthread_fini(void)
{
	struct darwin_pdata *pd;
	int i;

	EVENTHANDLER_DEREGISTER(process_exit, darwin_exit_tag);
	EVENTHANDLER_DEREGISTER(process_fork, darwin_fork_tag);
	for (i = 0; i < DARWIN_PHASH; i++)
		while ((pd = LIST_FIRST(&darwin_phash[i])) != NULL) {
			LIST_REMOVE(pd, link);
			free(pd, M_DARWIN_PROC);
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
#define	PTHREAD_FEATURE_FINEPRIO	0x02
#define	PTHREAD_FEATURE_BSDTHREADCTL	0x04
#define	PTHREAD_FEATURE_SETSELF		0x08
#define	PTHREAD_FEATURE_QOS_MAINTENANCE	0x10
#define	PTHREAD_FEATURE_QOS_DEFAULT	0x40000000
/*
 * xnu reports PTHREAD_FEATURE_SUPPORTED, which also has DISPATCHFUNC,
 * KEVENT and WORKLOOP: those promise workqueue support, added with it.
 */
#define	DARWIN_PTHREAD_FEATURES	(PTHREAD_FEATURE_FINEPRIO |		\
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
	/* no workqueue threads yet, so nothing blocks their signals */
	case BSDTHREAD_CTL_WORKQ_ALLOW_KILL:
		return (0);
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
