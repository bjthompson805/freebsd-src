/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Darwin's pthread workqueue: the kernel's pool of worker threads behind
 * libdispatch's global queues (workq_open 367, workq_kernreturn 368), as
 * xnu's bsd/pthread/pthread_workqueue.c and libpthread's
 * kern/kern_support.c present it to user space:
 *
 *  - WQOPS_QUEUE_REQTHREADS asks for n threads at a QoS, overcommit (always
 *    granted, up to WORKQUEUE_MAXTHREADS) or constrained (granted while
 *    fewer than one running thread per CPU and fewer than
 *    max(WORKQUEUE_MAXTHREADS / 8, ncpus * WORKQUEUE_CONSTRAINED_FACTOR)
 *    constrained threads are out);
 *  - a worker enters user space at the wqthread function given to
 *    bsdthread_register: x0 its pthread_t, x1 its thread port, x2 its stack
 *    bottom, x3 the kevent list (none here), x4 the upcall flags (QoS,
 *    overcommit, NEWSPI, REUSE or TSD_BASE_SET), x5 the event count, sp the
 *    stack top; its stack is the kernel's: guard page, 512 KiB stack, then
 *    the pthread_t PTHREAD_T_OFFSET in;
 *  - WQOPS_THREAD_RETURN hands the next request straight to the returning
 *    thread, or parks it; an idle thread is reused, or after the pool
 *    window (5 s) is sent back with nkevents WORKQ_EXIT_THREAD_NKEVENT to
 *    exit; workers run with all signals blocked but the synchronous ones
 *    (xnu's workq_threadmask).
 *
 * Like xnu, workers are made by a thread of the process and start parked
 * in the kernel (the fork callout); a constrained request held back while
 * all CPUs' worth of workers run is looked at again by a timer (200 us,
 * backing off to 50 ms), which wakes an idle worker, and one idle worker
 * is kept while requests wait so that there is always one to wake.
 *
 * Differences that are this port's: no QoS buckets (running workers of
 * any QoS count against every request; requests are served by QoS, then
 * overcommit first), no kevent or workloop threads (PTHREAD_FEATURE_KEVENT
 * and _WORKLOOP are not reported; Darling builds libdispatch without them),
 * no scheduler callbacks (a worker counts as running unless it is asleep
 * when admission is decided), idle threads past one all retire after the
 * window rather than on xnu's decaying schedule, and an idle thread's
 * stack isn't marked reusable.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/callout.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/mutex.h>
#include <sys/proc.h>
#include <sys/queue.h>
#include <sys/sched.h>
#include <sys/signalvar.h>
#include <sys/smp.h>
#include <sys/syscallsubr.h>

#include <vm/vm.h>
#include <vm/vm_param.h>
#include <vm/pmap.h>
#include <vm/vm_map.h>

#include <machine/frame.h>
#include <machine/pcb.h>

#include <compat/darwin/darwin.h>

static MALLOC_DEFINE(M_DARWIN_WQ, "darwin_workq", "Darwin workqueues");

/* bsd/pthread/workqueue_syscalls.h */
#define	WQOPS_THREAD_RETURN		0x004
#define	WQOPS_QUEUE_NEWSPISUPP		0x010
#define	WQOPS_QUEUE_REQTHREADS		0x020
#define	WQOPS_QUEUE_REQTHREADS2		0x030
#define	WQOPS_THREAD_KEVENT_RETURN	0x040
#define	WQOPS_SET_EVENT_MANAGER_PRIORITY 0x080
#define	WQOPS_THREAD_WORKLOOP_RETURN	0x100
#define	WQOPS_SHOULD_NARROW		0x200
#define	WQOPS_SETUP_DISPATCH		0x400
#define	WQ_FLAG_THREAD_PRIO_QOS		0x00004000
#define	WQ_FLAG_THREAD_OVERCOMMIT	0x00010000
#define	WQ_FLAG_THREAD_EVENT_MANAGER	0x00100000
#define	WQ_FLAG_THREAD_REUSE		0x00020000
#define	WQ_FLAG_THREAD_NEWSPI		0x00040000
#define	WQ_FLAG_THREAD_TSD_BASE_SET	0x00200000
#define	WORKQ_DISPATCH_MIN_SUPPORTED_VERSION 1
#define	WORKQ_DISPATCH_SUPPORTED_FLAGS	0
struct workq_dispatch_config {
	uint32_t wdc_version;
	uint32_t wdc_flags;
	uint64_t wdc_queue_serialno_offs;
	uint64_t wdc_queue_label_offs;
} __packed __aligned(4);

/* bsd/pthread/workqueue_internal.h, libpthread kern_internal.h, ... */
#define	WORKQUEUE_MAXTHREADS		512
#define	WORKQUEUE_CONSTRAINED_FACTOR	5
#define	WQ_STALLED_WINDOW_USECS		200
#define	WQ_REDUCE_POOL_WINDOW_USECS	5000000
#define	WQ_MAX_TIMER_INTERVAL_USECS	50000
#define	WORKQ_EXIT_THREAD_NKEVENT	(-1)
#define	PTH_DEFAULT_STACKSIZE		(512 * 1024)
#define	PTHREAD_T_OFFSET		(12 * 1024)	/* arm64 */
#define	C_WORKQ_STK_ALIGN		16

/* bsd/pthread/priority_private.h, osfmk/mach/thread_policy.h */
#define	_PTHREAD_PRIORITY_FLAGS_MASK		0xff000000u
#define	_PTHREAD_PRIORITY_OVERCOMMIT_FLAG	0x80000000u
#define	_PTHREAD_PRIORITY_SCHED_PRI_FLAG	0x20000000u
#define	_PTHREAD_PRIORITY_SCHED_PRI_MASK	0x0000ffffu
#define	_PTHREAD_PRIORITY_EVENT_MANAGER_FLAG	0x02000000u
#define	_PTHREAD_PRIORITY_QOS_CLASS_MASK	0x003fff00u
#define	_PTHREAD_PRIORITY_VALID_QOS_CLASS_MASK	0x00003f00u
#define	_PTHREAD_PRIORITY_QOS_CLASS_SHIFT	8
#define	_PTHREAD_PRIORITY_PRIORITY_MASK		0x000000ffu
#define	THREAD_QOS_UNSPECIFIED			0
#define	THREAD_QOS_MIN_TIER_IMPORTANCE		(-15)

/* bsd/sys/signal.h: workq_threadmask, the signals a worker takes */
#define	WQ_THREAD_SIGNALS	{ SIGILL, SIGTRAP, SIGEMT, SIGFPE, SIGBUS, \
	SIGSEGV, SIGSYS, SIGPIPE, SIGKILL, SIGSTOP, SIGPROF }

static int
pp_thread_qos(uint32_t pp)
{

	if ((pp & (_PTHREAD_PRIORITY_SCHED_PRI_FLAG |
	    _PTHREAD_PRIORITY_EVENT_MANAGER_FLAG)) != 0 ||
	    (pp & (_PTHREAD_PRIORITY_QOS_CLASS_MASK &
	    ~_PTHREAD_PRIORITY_VALID_QOS_CLASS_MASK)) != 0 ||
	    (pp & _PTHREAD_PRIORITY_VALID_QOS_CLASS_MASK) == 0)
		return (THREAD_QOS_UNSPECIFIED);
	return (ffs((pp & _PTHREAD_PRIORITY_QOS_CLASS_MASK) >>
	    _PTHREAD_PRIORITY_QOS_CLASS_SHIFT));
}

static int
pp_relpri(uint32_t pp)
{

	/* stored as relpri - 1 in a byte; 0 means 0 */
	return ((int)(int8_t)(pp & _PTHREAD_PRIORITY_PRIORITY_MASK) + 1);
}

enum wqt_state { WQT_IDLE, WQT_RUN, WQT_DIE };

struct darwin_wq;

struct darwin_wqthread {
	LIST_ENTRY(darwin_wqthread) all;
	TAILQ_ENTRY(darwin_wqthread) idle;
	struct darwin_wq *wq;
	struct thread	*td;
	lwpid_t		tid;
	uint64_t	stackaddr;	/* base of guard + stack + pthread_t */
	mach_port_name_t kport;
	enum wqt_state	state;
	bool		first_use;
	bool		constrained;	/* runs a constrained request */
	bool		manager;	/* runs the event manager request */
	bool		allow_kill;	/* BSDTHREAD_CTL_WORKQ_ALLOW_KILL */
	bool		restarting;	/* THREAD_RETURN left with ERESTART */
	int		qos;
	uint32_t	upcall_flags;	/* of the request it runs */
};

struct darwin_wqreq {
	TAILQ_ENTRY(darwin_wqreq) link;
	int		qos;
	bool		overcommit;
	bool		manager;	/* the event manager (first, alone) */
	uint32_t	count;
};

struct darwin_wq {
	struct mtx	mtx;
	struct proc	*p;
	LIST_HEAD(, darwin_wqthread) threads;
	TAILQ_HEAD(, darwin_wqthread) idlelist;
	TAILQ_HEAD(, darwin_wqreq) reqs;	/* QoS high first */
	int		nthreads;
	int		nidle;
	int		nconstrained;		/* running constrained requests */
	int		nmanager;		/* running the event manager */
	int		ncreating;
	uint64_t	serialno_offs;
	uint64_t	label_offs;
	uint32_t	mgr_priority;
	struct callout	timer;
	int		timer_usecs;
	bool		exiting;
};

static u_int wq_max_threads;
static u_int wq_max_constrained;

/* kern/kern_thr.c (kern.threads.max_threads_per_proc) */
extern int max_threads_per_proc;

void
darwin_workq_init(void)
{

	wq_max_threads = MIN(WORKQUEUE_MAXTHREADS, max_threads_per_proc - 20);
	wq_max_constrained = MAX(WORKQUEUE_MAXTHREADS / 8,
	    mp_ncpus * WORKQUEUE_CONSTRAINED_FACTOR);
}

static struct darwin_wqthread *
wq_find_thread(struct darwin_wq *wq, struct thread *td)
{
	struct darwin_wqthread *wt;

	mtx_assert(&wq->mtx, MA_OWNED);
	LIST_FOREACH(wt, &wq->threads, all)
		if (wt->td == td && wt->tid == td->td_tid)
			return (wt);
	return (NULL);
}

/*
 * xnu's workq_constrained_allowance(): how many more constrained requests
 * may run now.  self, if a constrained worker asking for itself, doesn't
 * count.
 */
static u_int
wq_constrained_allowance(struct darwin_wq *wq, struct darwin_wqthread *self)
{
	struct darwin_wqthread *wt;
	u_int scheduled = wq->nconstrained, active = 0;

	mtx_assert(&wq->mtx, MA_OWNED);
	if (self != NULL && self->constrained)
		scheduled--;
	if (scheduled >= wq_max_constrained)
		return (0);
	LIST_FOREACH(wt, &wq->threads, all)
		if (wt != self && wt->state == WQT_RUN && wt->td != NULL &&
		    !TD_ON_SLEEPQ(wt->td))
			active++;
	if ((u_int)mp_ncpus <= active)
		return (0);
	return (MIN((u_int)mp_ncpus - active, wq_max_constrained - scheduled));
}

/* The highest request that may run now (one of its count), or NULL. */
static struct darwin_wqreq *
wq_select_request(struct darwin_wq *wq, struct darwin_wqthread *self)
{
	struct darwin_wqreq *req;
	int allowance = -1;

	TAILQ_FOREACH(req, &wq->reqs, link) {
		if (req->manager) {
			/* one event manager at a time, as xnu's bucket */
			if (wq->nmanager == 0)
				return (req);
			continue;
		}
		if (req->overcommit)
			return (req);
		if (allowance < 0)
			allowance = wq_constrained_allowance(wq, self);
		if (allowance > 0)
			return (req);
	}
	return (NULL);
}

/* Take one of req's count for wt, which is about to run it. */
static void
wq_bind(struct darwin_wq *wq, struct darwin_wqthread *wt,
    struct darwin_wqreq *req)
{

	if (wt->constrained)
		wq->nconstrained--;
	if (wt->manager)
		wq->nmanager--;
	wt->manager = req->manager;
	wt->constrained = !req->overcommit && !req->manager;
	if (wt->constrained)
		wq->nconstrained++;
	if (wt->manager)
		wq->nmanager++;
	wt->qos = req->qos;
	wt->upcall_flags = WQ_FLAG_THREAD_NEWSPI |
	    (req->overcommit ? WQ_FLAG_THREAD_OVERCOMMIT : 0) |
	    (req->manager ? WQ_FLAG_THREAD_EVENT_MANAGER : 0);
	wt->state = WQT_RUN;
	if (--req->count == 0) {
		TAILQ_REMOVE(&wq->reqs, req, link);
		free(req, M_DARWIN_WQ);
	}
}

static void wq_timer_arm(struct darwin_wq *wq);

/*
 * Give requests to idle workers while they may run.  Whether a worker
 * should be made (no idle one, something waits) is returned.
 */
static bool
wq_dispatch(struct darwin_wq *wq)
{
	struct darwin_wqthread *wt;
	struct darwin_wqreq *req;

	mtx_assert(&wq->mtx, MA_OWNED);
	while ((wt = TAILQ_FIRST(&wq->idlelist)) != NULL &&
	    (req = wq_select_request(wq, NULL)) != NULL) {
		TAILQ_REMOVE(&wq->idlelist, wt, idle);
		wq->nidle--;
		wq_bind(wq, wt, req);
		wakeup(wt);
	}
	if (TAILQ_EMPTY(&wq->reqs))
		return (false);
	/* something waits: keep one idle worker, and look again soon */
	if (wq_select_request(wq, NULL) == NULL)
		wq_timer_arm(wq);
	return (wq->nidle == 0 && wq->nthreads + wq->ncreating <
	    (int)wq_max_threads && !wq->exiting);
}

static void
wq_timer(void *arg)
{
	struct darwin_wq *wq = arg;

	mtx_assert(&wq->mtx, MA_OWNED);
	(void)wq_dispatch(wq);
	if (TAILQ_EMPTY(&wq->reqs))
		wq->timer_usecs = 0;
}

static void
wq_timer_arm(struct darwin_wq *wq)
{

	if (callout_pending(&wq->timer) || wq->exiting)
		return;
	wq->timer_usecs = wq->timer_usecs == 0 ? WQ_STALLED_WINDOW_USECS :
	    MIN(wq->timer_usecs * 2, WQ_MAX_TIMER_INTERVAL_USECS);
	callout_reset_sbt(&wq->timer, ustosbt(wq->timer_usecs), 0, wq_timer,
	    wq, 0);
}

/* ---- the worker's user-space entry ---- */

static void
wq_set_frame(struct darwin_wqthread *wt, struct trapframe *tf, bool die)
{
	uint64_t wqthread, self, top;
	uint32_t flags;
	int pthsize;

	darwin_wq_params(wt->wq->p, &wqthread, &pthsize, NULL);
	self = wt->stackaddr + PAGE_SIZE + PTH_DEFAULT_STACKSIZE +
	    PTHREAD_T_OFFSET;
	top = self & ~(uint64_t)(C_WORKQ_STK_ALIGN - 1);
	/*
	 * xnu workq_setup_and_run: qos | PRIO_QOS always (no worker here is
	 * outside QoS), even for QOS_UNSPECIFIED, as for a new worker that dies
	 * idle before any request: _pthread_wqthread decodes the priority kind
	 * before it looks for the exit marker and traps if there is none.
	 */
	flags = wt->upcall_flags | WQ_FLAG_THREAD_NEWSPI | wt->qos |
	    WQ_FLAG_THREAD_PRIO_QOS;
	if (wt->first_use) {
		if (wt->td->td_pcb->pcb_tpidrro_el0 != 0)
			flags |= WQ_FLAG_THREAD_TSD_BASE_SET;
		wt->first_use = false;
	} else
		flags |= WQ_FLAG_THREAD_REUSE;

	memset(tf->tf_x, 0, sizeof(tf->tf_x));
	tf->tf_elr = wqthread;
	tf->tf_sp = top;
	tf->tf_lr = 0;
	tf->tf_x[0] = self;
	tf->tf_x[1] = wt->kport;
	tf->tf_x[2] = wt->stackaddr + PAGE_SIZE;	/* stack bottom */
	tf->tf_x[3] = 0;				/* no kevent list */
	tf->tf_x[4] = flags;
	tf->tf_x[5] = (uint64_t)(int64_t)(die ? WORKQ_EXIT_THREAD_NKEVENT : 0);
	tf->tf_spsr &= PSR_DAIF;
}

static void
wq_sigmask_user(sigset_t *set)
{
	static const int sigs[] = WQ_THREAD_SIGNALS;
	u_int i;

	SIGFILLSET(*set);
	for (i = 0; i < nitems(sigs); i++)
		SIGDELSET(*set, sigs[i]);
}

/* curthread's mask: xnu's ~workq_threadmask (user), or all (parked). */
static void
wq_thread_sigmask(bool parked)
{
	sigset_t set;

	if (parked)
		SIGFILLSET(set);
	else
		wq_sigmask_user(&set);
	(void)kern_sigprocmask(curthread, SIG_SETMASK, &set, NULL, 0);
}

/*
 * Park wt (locked) until it has a request, or dies of idleness.  All
 * signals are blocked meanwhile, so that none picks an idle worker; only
 * a stop (ptrace, SIGSTOP, procstat) or exit ends the sleep early.  Then,
 * in a syscall (WQOPS_THREAD_RETURN), ERESTART: the stop is taken on the
 * way out and the call comes back here, wt still idle; a new worker, not
 * yet in user space (in_syscall false), suspends or exits in place.
 * Returns 0 with wt RUN or DIE, or ERESTART.
 */
static int
wq_park(struct darwin_wq *wq, struct darwin_wqthread *wt, bool in_syscall)
{
	struct proc *p = wq->p;
	int error;

	mtx_assert(&wq->mtx, MA_OWNED);
	if (wt->state == WQT_IDLE) {
		mtx_unlock(&wq->mtx);
		wq_thread_sigmask(true);
		mtx_lock(&wq->mtx);
	}
	while (wt->state == WQT_IDLE) {
		error = msleep_sbt(wt, &wq->mtx, PCATCH, "wqidle",
		    ustosbt(WQ_REDUCE_POOL_WINDOW_USECS), 0, 0);
		if (wt->state != WQT_IDLE)
			break;
		if (error == EWOULDBLOCK) {
			/* idle for the window: go, but keep one */
			if (wq->nidle > 1 || TAILQ_EMPTY(&wq->reqs)) {
				TAILQ_REMOVE(&wq->idlelist, wt, idle);
				wq->nidle--;
				wt->state = WQT_DIE;
			}
			continue;
		}
		if (error != 0) {
			if (in_syscall)
				return (ERESTART);
			mtx_unlock(&wq->mtx);
			PROC_LOCK(p);
			(void)thread_suspend_check(0);	/* may not return */
			PROC_UNLOCK(p);
			mtx_lock(&wq->mtx);
		}
	}
	return (0);
}

static void
wq_park_idle(struct darwin_wq *wq, struct darwin_wqthread *wt)
{

	if (wt->constrained) {
		wq->nconstrained--;
		wt->constrained = false;
	}
	if (wt->manager) {
		wq->nmanager--;
		wt->manager = false;
	}
	wt->state = WQT_IDLE;
	TAILQ_INSERT_HEAD(&wq->idlelist, wt, idle);	/* LIFO, as xnu */
	wq->nidle++;
}

static int wq_create_thread(struct darwin_wq *wq);

/*
 * The new worker's first code (fork callout, instead of fork_return):
 * park, then enter user space with its request, as xnu's
 * workq_unpark_continue.
 */
static void
wq_thread_start(void *arg, struct trapframe *frame)
{
	struct darwin_wqthread *wt = arg;
	struct darwin_wq *wq = wt->wq;
	bool create;

	mtx_lock(&wq->mtx);
	(void)wq_park(wq, wt, false);
	create = wt->state == WQT_RUN && wq_dispatch(wq);
	wq_set_frame(wt, frame, wt->state == WQT_DIE);
	mtx_unlock(&wq->mtx);
	wq_thread_sigmask(false);
	if (create)
		(void)wq_create_thread(wq);
	fork_return(curthread, frame);
}

/* ---- making workers ---- */

struct wq_thread_init_args {
	struct darwin_wqthread *wt;
	uint32_t	tsd_offset;
};

/* thread_create() callback, before the worker runs. */
static int
wq_thread_init(struct thread *newtd, void *arg)
{
	struct wq_thread_init_args *ia = arg;
	struct darwin_wqthread *wt = ia->wt;
	struct darwin_wq *wq = wt->wq;
	int error;

	if ((error = mach_darwin_thread_port(newtd, &wt->kport)) != 0)
		return (error);
	wq_sigmask_user(&newtd->td_sigmask);	/* before it runs */
	wt->td = newtd;
	wt->tid = newtd->td_tid;
	if (ia->tsd_offset != 0)
		newtd->td_pcb->pcb_tpidrro_el0 = wt->stackaddr + PAGE_SIZE +
		    PTH_DEFAULT_STACKSIZE + PTHREAD_T_OFFSET + ia->tsd_offset;
	newtd->td_pcb->pcb_x[PCB_X19] = (uintptr_t)wq_thread_start;
	newtd->td_pcb->pcb_x[PCB_X20] = (uintptr_t)wt;

	mtx_lock(&wq->mtx);
	LIST_INSERT_HEAD(&wq->threads, wt, all);
	wq->nthreads++;
	wq_park_idle(wq, wt);
	(void)wq_dispatch(wq);
	mtx_unlock(&wq->mtx);
	return (0);
}

/*
 * Make an idle worker, from a thread of wq's process (curthread), with no
 * locks held.  Its stack, as xnu's workq_create_threadstack: guard page,
 * stack, pthread_t, below the process's thread stack hint.
 */
static int
wq_create_thread(struct darwin_wq *wq)
{
	struct proc *p = wq->p;
	struct thread *td = curthread;
	struct wq_thread_init_args ia;
	struct darwin_wqthread *wt;
	vm_map_t map = &p->p_vmspace->vm_map;
	vm_offset_t addr;
	vm_size_t size;
	uint64_t wqthread;
	int pthsize, error;

	KASSERT(td->td_proc == p, ("wq_create_thread: not the process"));
	mtx_lock(&wq->mtx);
	if (wq->exiting || wq->nthreads + wq->ncreating >= (int)wq_max_threads) {
		mtx_unlock(&wq->mtx);
		return (EAGAIN);
	}
	wq->ncreating++;
	mtx_unlock(&wq->mtx);

	darwin_wq_params(p, &wqthread, &pthsize, &ia.tsd_offset);
	size = PAGE_SIZE + PTH_DEFAULT_STACKSIZE +
	    round_page(pthsize + PTHREAD_T_OFFSET);
	addr = 0;
	error = vm_map_find(map, NULL, 0, &addr, size, 0, VMFS_ANY_SPACE,
	    VM_PROT_RW, VM_PROT_ALL, 0) == KERN_SUCCESS ? 0 : ENOMEM;
	if (error == 0 && vm_map_protect(map, addr, addr + PAGE_SIZE,
	    VM_PROT_NONE, 0, VM_MAP_PROTECT_SET_PROT) != KERN_SUCCESS)
		error = ENOMEM;
	if (error == 0) {
		wt = malloc(sizeof(*wt), M_DARWIN_WQ, M_WAITOK | M_ZERO);
		wt->wq = wq;
		wt->stackaddr = addr;
		wt->first_use = true;
		ia.wt = wt;
		error = thread_create(td, NULL, wq_thread_init, &ia);
		if (error != 0) {
			if (wt->kport != 0)
				(void)mach_darwin_port_deallocate(wt->kport);
			free(wt, M_DARWIN_WQ);
		}
	}
	if (error != 0 && addr != 0)
		(void)vm_map_remove(map, addr, addr + size);
	mtx_lock(&wq->mtx);
	wq->ncreating--;
	mtx_unlock(&wq->mtx);
	return (error);
}

/* ---- syscalls ---- */

static struct darwin_wq *
wq_get(struct proc *p)
{

	return (darwin_proc_get_wq(p));
}

/* workq_open() (367) */
int
darwin_workq_open(struct thread *td, void *argp __unused)
{
	struct proc *p = td->td_proc;
	struct darwin_wq *wq;

	if (!darwin_wq_params(p, NULL, NULL, NULL))
		return (EINVAL);		/* not registered */
	if (wq_get(p) != NULL)
		return (0);
	wq = malloc(sizeof(*wq), M_DARWIN_WQ, M_WAITOK | M_ZERO);
	mtx_init(&wq->mtx, "darwin workq", NULL, MTX_DEF);
	wq->p = p;
	LIST_INIT(&wq->threads);
	TAILQ_INIT(&wq->idlelist);
	TAILQ_INIT(&wq->reqs);
	callout_init_mtx(&wq->timer, &wq->mtx, 0);
	if (!darwin_proc_set_wq(p, wq)) {
		callout_drain(&wq->timer);
		mtx_destroy(&wq->mtx);
		free(wq, M_DARWIN_WQ);	/* another thread's came first */
	}
	td->td_retval[0] = 0;
	return (0);
}

static int
wq_reqthreads(struct thread *td, struct darwin_wq *wq, int reqcount,
    uint32_t pp)
{
	struct darwin_wqreq *req, *nreq, *r;
	int qos = pp_thread_qos(pp);
	bool overcommit = (pp & _PTHREAD_PRIORITY_OVERCOMMIT_FLAG) != 0;
	/*
	 * The event manager, as libpthread's kernel side served it before
	 * kevent workqueues (its own bucket, one thread at a time, ahead of
	 * the rest; the thread gets WQ_FLAG_THREAD_EVENT_MANAGER).  Today's
	 * xnu refuses a priority without a QoS here, but libdispatch built as
	 * Darling builds it (DISPATCH_USE_MGR_THREAD, no kevent workqueue)
	 * asks for its manager thread this way.
	 */
	bool manager = (pp & _PTHREAD_PRIORITY_EVENT_MANAGER_FLAG) != 0;
	bool create;

	if (manager) {
		qos = THREAD_QOS_UNSPECIFIED;
		overcommit = false;
	}
	if (wq == NULL || reqcount <= 0 || reqcount > UINT16_MAX ||
	    (qos == THREAD_QOS_UNSPECIFIED && !manager))
		return (EINVAL);
	nreq = malloc(sizeof(*nreq), M_DARWIN_WQ, M_WAITOK | M_ZERO);
	mtx_lock(&wq->mtx);
	TAILQ_FOREACH(req, &wq->reqs, link)
		if (req->qos == qos && req->overcommit == overcommit &&
		    req->manager == manager)
			break;
	if (req != NULL)
		req->count += reqcount;
	else {
		req = nreq;
		nreq = NULL;
		req->qos = qos;
		req->overcommit = overcommit;
		req->manager = manager;
		req->count = reqcount;
		/* manager first, then by QoS; overcommit first at equal QoS */
		TAILQ_FOREACH(r, &wq->reqs, link)
			if (manager || (!r->manager && (r->qos < qos ||
			    (r->qos == qos && overcommit))))
				break;
		if (r != NULL)
			TAILQ_INSERT_BEFORE(r, req, link);
		else
			TAILQ_INSERT_TAIL(&wq->reqs, req, link);
	}
	create = wq_dispatch(wq);
	mtx_unlock(&wq->mtx);
	free(nreq, M_DARWIN_WQ);
	/*
	 * Make workers while requests wait and none is idle: each new one
	 * takes a request that may run (wq_thread_init), and the last one
	 * made stays idle for the timer to wake.
	 */
	while (create && wq_create_thread(wq) == 0) {
		mtx_lock(&wq->mtx);
		create = !TAILQ_EMPTY(&wq->reqs) && wq->nidle == 0 &&
		    wq->nthreads + wq->ncreating < (int)wq_max_threads;
		mtx_unlock(&wq->mtx);
	}
	return (0);
}

/*
 * WQOPS_THREAD_RETURN: the next request now, or park; either way back to
 * user space at wqthread (EJUSTRETURN: the frame is set).
 */
static int
wq_thread_return(struct thread *td, struct darwin_wq *wq)
{
	struct darwin_wqthread *wt;
	struct darwin_wqreq *req;
	bool create = false;
	int error;

	if (wq == NULL)
		return (EINVAL);
	mtx_lock(&wq->mtx);
	if ((wt = wq_find_thread(wq, td)) == NULL ||
	    (wt->state != WQT_RUN && !wt->restarting)) {
		mtx_unlock(&wq->mtx);
		return (EINVAL);
	}
	if (wt->restarting) {
		/* back after a stop (ERESTART): still parked, or given work */
		wt->restarting = false;
		error = wt->state == WQT_IDLE ? wq_park(wq, wt, true) : 0;
	} else if ((req = wq_select_request(wq, wt)) != NULL) {
		wq_bind(wq, wt, req);
		error = 0;
	} else {
		wq_park_idle(wq, wt);
		error = wq_park(wq, wt, true);
	}
	if (error != 0) {
		wt->restarting = true;
		mtx_unlock(&wq->mtx);
		return (error);			/* ERESTART */
	}
	if (wt->state == WQT_RUN)
		create = wq_dispatch(wq);
	wq_set_frame(wt, td->td_frame, wt->state == WQT_DIE);
	mtx_unlock(&wq->mtx);
	wq_thread_sigmask(false);		/* as xnu: reset it */
	if (create)
		(void)wq_create_thread(wq);
	return (EJUSTRETURN);
}

/* workq_kernreturn(options, item, affinity, prio) (368) */
int
darwin_workq_kernreturn(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct proc *p = td->td_proc;
	struct darwin_wq *wq = wq_get(p);
	struct darwin_wqthread *wt;
	struct workq_dispatch_config cfg;
	int options = (int)a[0], arg2 = (int)a[2], arg3 = (int)a[3];
	uint32_t pri;
	int error = 0, qos, relpri;

	if (!darwin_wq_params(p, NULL, NULL, NULL))
		return (EINVAL);
	td->td_retval[0] = 0;
	switch (options) {
	case WQOPS_QUEUE_NEWSPISUPP:
		if (wq != NULL) {
			mtx_lock(&wq->mtx);
			wq->serialno_offs = (uint64_t)arg2;
			mtx_unlock(&wq->mtx);
		}
		break;
	case WQOPS_QUEUE_REQTHREADS:
		error = wq_reqthreads(td, wq, arg2, (uint32_t)arg3);
		break;
	case WQOPS_SET_EVENT_MANAGER_PRIORITY:
		pri = (uint32_t)arg2;
		if (wq == NULL)
			return (EINVAL);
		if (pri & _PTHREAD_PRIORITY_SCHED_PRI_FLAG)
			pri &= _PTHREAD_PRIORITY_SCHED_PRI_MASK |
			    _PTHREAD_PRIORITY_SCHED_PRI_FLAG;
		else {
			qos = pp_thread_qos(pri);
			relpri = pp_relpri(pri);
			if (relpri > 0 || relpri < THREAD_QOS_MIN_TIER_IMPORTANCE ||
			    qos == THREAD_QOS_UNSPECIFIED)
				return (EINVAL);
			pri &= ~_PTHREAD_PRIORITY_FLAGS_MASK;
		}
		mtx_lock(&wq->mtx);
		if (wq->mgr_priority < pri)
			wq->mgr_priority = pri;
		mtx_unlock(&wq->mtx);
		break;
	case WQOPS_THREAD_RETURN:
		error = wq_thread_return(td, wq);
		break;
	case WQOPS_THREAD_KEVENT_RETURN:
	case WQOPS_THREAD_WORKLOOP_RETURN:
		/* no kevent or workloop threads are given out */
		error = EINVAL;
		break;
	case WQOPS_SHOULD_NARROW:
		if (wq == NULL)
			return (EINVAL);
		mtx_lock(&wq->mtx);
		wt = wq_find_thread(wq, td);
		if (wt == NULL || wt->state != WQT_RUN || !wt->constrained ||
		    pp_thread_qos((uint32_t)arg2) == THREAD_QOS_UNSPECIFIED)
			error = EINVAL;
		else
			td->td_retval[0] =
			    wq_constrained_allowance(wq, wt) == 0;
		mtx_unlock(&wq->mtx);
		break;
	case WQOPS_SETUP_DISPATCH:
		memset(&cfg, 0, sizeof(cfg));
		error = copyin((void *)a[1], &cfg, MIN(sizeof(cfg),
		    (u_long)(u_int)arg2));
		if (error != 0)
			break;
		if ((cfg.wdc_flags & ~WORKQ_DISPATCH_SUPPORTED_FLAGS) != 0 ||
		    cfg.wdc_version < WORKQ_DISPATCH_MIN_SUPPORTED_VERSION) {
			error = ENOTSUP;
			break;
		}
		/* kept as xnu keeps them (for proc_info); nothing reads them */
		if (wq != NULL) {
			mtx_lock(&wq->mtx);
			wq->serialno_offs = cfg.wdc_queue_serialno_offs;
			if (cfg.wdc_version >= 2)
				wq->label_offs = cfg.wdc_queue_label_offs;
			mtx_unlock(&wq->mtx);
		}
		break;
	default:
		error = EINVAL;
		break;
	}
	return (error);
}

/* ---- the rest of darwin.ko ---- */

/* bsdthread_terminate: a worker leaves the pool. */
void
darwin_workq_thread_exit(struct thread *td)
{
	struct darwin_wq *wq = wq_get(td->td_proc);
	struct darwin_wqthread *wt;
	bool create = false;

	if (wq == NULL)
		return;
	mtx_lock(&wq->mtx);
	if ((wt = wq_find_thread(wq, td)) != NULL) {
		LIST_REMOVE(wt, all);
		if (wt->state == WQT_IDLE) {
			TAILQ_REMOVE(&wq->idlelist, wt, idle);
			wq->nidle--;
		}
		if (wt->constrained)
			wq->nconstrained--;
		if (wt->manager)
			wq->nmanager--;
		wq->nthreads--;
		free(wt, M_DARWIN_WQ);
		create = wq_dispatch(wq);
	}
	mtx_unlock(&wq->mtx);
	if (create)
		(void)wq_create_thread(wq);
}

/* Whether td is a worker; with allowkill, BSDTHREAD_CTL_WORKQ_ALLOW_KILL. */
int
darwin_workq_allow_kill(struct thread *td, int enable)
{
	struct darwin_wq *wq = wq_get(td->td_proc);
	struct darwin_wqthread *wt;
	int error = EINVAL;

	if (wq == NULL)
		return (EINVAL);
	mtx_lock(&wq->mtx);
	if ((wt = wq_find_thread(wq, td)) != NULL) {
		wt->allow_kill = enable != 0;
		error = 0;
	}
	mtx_unlock(&wq->mtx);
	return (error);
}

/* pthread_kill: a worker takes signals only if it allowed it (xnu). */
bool
darwin_workq_kill_denied(struct proc *p, lwpid_t tid)
{
	struct darwin_wq *wq = wq_get(p);
	struct darwin_wqthread *wt;
	bool denied = false;

	if (wq == NULL)
		return (false);
	mtx_lock(&wq->mtx);
	LIST_FOREACH(wt, &wq->threads, all)
		if (wt->tid == tid) {
			denied = !wt->allow_kill;
			break;
		}
	mtx_unlock(&wq->mtx);
	return (denied);
}

/* Process exit or exec: its threads are gone. */
void
darwin_workq_free(void *arg)
{
	struct darwin_wq *wq = arg;
	struct darwin_wqthread *wt;
	struct darwin_wqreq *req;

	if (wq == NULL)
		return;
	mtx_lock(&wq->mtx);
	wq->exiting = true;
	mtx_unlock(&wq->mtx);
	callout_drain(&wq->timer);
	while ((wt = LIST_FIRST(&wq->threads)) != NULL) {
		LIST_REMOVE(wt, all);
		free(wt, M_DARWIN_WQ);
	}
	while ((req = TAILQ_FIRST(&wq->reqs)) != NULL) {
		TAILQ_REMOVE(&wq->reqs, req, link);
		free(req, M_DARWIN_WQ);
	}
	mtx_destroy(&wq->mtx);
	free(wq, M_DARWIN_WQ);
}
