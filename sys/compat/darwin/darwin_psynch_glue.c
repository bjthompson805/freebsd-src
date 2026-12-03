/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Glue between libpthread's kern_synch.c (darwin_psynch.c) and FreeBSD:
 * the pthread_kern callbacks (xnu's bsd/pthread/pthread_shims.c), the
 * per-thread wait element, blocking, and the psynch syscalls (xnu's
 * bsd/kern/syscalls.master 297-309, 312).  See darwin_psynch_shim.h.
 *
 * Each thread's wait element (xnu: uthread->uu_save.uus_kwe) lives in a
 * record found by struct thread; records are reused, never freed while
 * the module is loaded, so __psynch_cvsignal reading another thread's
 * element never touches freed memory.  A record is dropped (put on the
 * free list) when its thread ends (bsdthread_terminate) or its process
 * exits.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/mutex.h>
#include <sys/proc.h>
#include <sys/queue.h>
#include <sys/taskqueue.h>
#include <sys/time.h>

#include <machine/armreg.h>
#include <machine/setjmp.h>

#include <vm/vm.h>
#include <vm/vm_param.h>
#include <vm/pmap.h>
#include <vm/vm_map.h>

#include <compat/darwin/darwin_psynch_shim.h>
#include <compat/darwin/darwin.h>

MALLOC_DEFINE(M_DARWIN_PSYNCH, "darwin_psynch", "Darwin psynch");

/* darwin_psynch.c (the _psynch_* calls: darwin_psynch_shim.h) */
void darwin_psynch_free_lists(void);
extern lck_mtx_t *pthread_list_mlock;
extern thread_call_t psynch_thcall;

/* kern/kern_thr.c (kern.threads.max_threads_per_proc) */
extern int max_threads_per_proc;

/* ---- per-thread records ---- */

struct darwin_psynch_td {
	LIST_ENTRY(darwin_psynch_td) link;
	struct thread	*td;
	lwpid_t		tid;
	pid_t		pid;
	struct ksyn_waitq_element kwe;
	struct _jmp_buf	*jb;		/* the running syscall's return point */
	int		error;		/* from unix_syscall_return */
	bool		abort_wait;	/* __pthread_testcancel(0) on a cancel */
};

#define	PSYNCH_TD_NHASH	64
static LIST_HEAD(, darwin_psynch_td) psynch_td_hash[PSYNCH_TD_NHASH];
static LIST_HEAD(, darwin_psynch_td) psynch_td_free =
    LIST_HEAD_INITIALIZER(psynch_td_free);
static struct mtx psynch_td_mtx;
MTX_SYSINIT(darwin_psynch_td, &psynch_td_mtx, "darwin psynch threads",
    MTX_DEF);

#define	PSYNCH_TD_HASH(td) \
	(&psynch_td_hash[((uintptr_t)(td) >> 10) % PSYNCH_TD_NHASH])

/* An element that waits on nothing, for threads without a record. */
static struct ksyn_waitq_element psynch_idle_kwe;

static struct darwin_psynch_td *
psynch_td_find(struct thread *td)
{
	struct darwin_psynch_td *pt;

	mtx_assert(&psynch_td_mtx, MA_OWNED);
	LIST_FOREACH(pt, PSYNCH_TD_HASH(td), link)
		if (pt->td == td && pt->tid == td->td_tid &&
		    pt->pid == td->td_proc->p_pid)
			return (pt);
	return (NULL);
}

/* curthread's record, made if needed.  No locks held. */
static struct darwin_psynch_td *
psynch_td_get(struct thread *td)
{
	struct darwin_psynch_td *pt, *npt = NULL;

	for (;;) {
		mtx_lock(&psynch_td_mtx);
		if ((pt = psynch_td_find(td)) != NULL)
			break;
		if ((pt = npt) == NULL && (pt = LIST_FIRST(&psynch_td_free)) !=
		    NULL)
			LIST_REMOVE(pt, link);
		if (pt != NULL) {
			npt = NULL;
			memset(pt, 0, sizeof(*pt));
			pt->td = td;
			pt->tid = td->td_tid;
			pt->pid = td->td_proc->p_pid;
			LIST_INSERT_HEAD(PSYNCH_TD_HASH(td), pt, link);
			break;
		}
		mtx_unlock(&psynch_td_mtx);
		npt = malloc(sizeof(*npt), M_DARWIN_PSYNCH, M_WAITOK | M_ZERO);
	}
	mtx_unlock(&psynch_td_mtx);
	if (npt != NULL) {
		mtx_lock(&psynch_td_mtx);
		LIST_INSERT_HEAD(&psynch_td_free, npt, link);
		mtx_unlock(&psynch_td_mtx);
	}
	return (pt);
}

static struct darwin_psynch_td *
psynch_td_cur(void)
{
	struct darwin_psynch_td *pt;

	mtx_lock(&psynch_td_mtx);
	pt = psynch_td_find(curthread);
	mtx_unlock(&psynch_td_mtx);
	KASSERT(pt != NULL, ("psynch: no record for the current thread"));
	return (pt);
}

/* td is ending (bsdthread_terminate): its record goes back. */
void
darwin_psynch_thread_exit(struct thread *td)
{
	struct darwin_psynch_td *pt;

	mtx_lock(&psynch_td_mtx);
	if ((pt = psynch_td_find(td)) != NULL) {
		LIST_REMOVE(pt, link);
		pt->td = NULL;
		pt->kwe.kwe_kwqqueue = NULL;
		LIST_INSERT_HEAD(&psynch_td_free, pt, link);
	}
	mtx_unlock(&psynch_td_mtx);
}

/* p is exiting or execing: its threads' records and its psynch hash go. */
void
darwin_psynch_proc_exit(struct proc *p)
{
	struct darwin_psynch_td *pt, *tmp;
	int i;

	mtx_lock(&psynch_td_mtx);
	for (i = 0; i < PSYNCH_TD_NHASH; i++)
		LIST_FOREACH_SAFE(pt, &psynch_td_hash[i], link, tmp)
			if (pt->pid == p->p_pid) {
				LIST_REMOVE(pt, link);
				pt->td = NULL;
				pt->kwe.kwe_kwqqueue = NULL;
				LIST_INSERT_HEAD(&psynch_td_free, pt, link);
			}
	mtx_unlock(&psynch_td_mtx);
}

/* ---- pthread_kern callbacks ---- */

static void
glue_testcancel(int presyscall)
{

	if (!darwin_thread_canceled(curthread))
		return;
	if (presyscall != 0)
		pthread_kern->unix_syscall_return(EINTR);
	psynch_td_cur()->abort_wait = true;	/* the coming wait fails */
}

static void *
glue_current_map(void)
{

	return (&curproc->p_vmspace->vm_map);
}

static uthread_t
glue_get_bsdthread_info(thread_t th)
{

	return (th);
}

static int
glue_get_task_threadmax(void)
{

	return (max_threads_per_proc);
}

static void
glue_proc_set_pthhash(proc_t p, void *h)
{

	if (!darwin_proc_set_pthhash(p, h))
		free(h, M_DARWIN_PSYNCH);	/* another thread's came first */
}

static void
glue_wait_nothing(void)
{
}

static void
glue_wait_complete(void *kwq __unused, struct turnstile **tstore __unused)
{
}

static void
glue_wait_prepare(uintptr_t kwq __unused, struct turnstile **tstore __unused,
    thread_t owner __unused, block_hint_t hint __unused,
    uint64_t deadline __unused)
{
}

static void
glue_wait_update_complete(struct turnstile *ts __unused)
{
}

static void
glue_wait_update_owner(void *kwq __unused, thread_t owner __unused,
    struct turnstile **tstore __unused)
{
}

/* With the kwq locked: the waiter sees kwe_woken when it runs. */
static kern_return_t
glue_wait_wakeup(void *kwq __unused, ksyn_waitq_element_t kwe,
    struct turnstile **tstore __unused)
{

	kwe->kwe_woken = 1;
	wakeup(kwe);
	return (KERN_SUCCESS);
}

static thread_t
glue_task_findtid(task_t task, uint64_t tid)
{
	struct thread *td;

	if (tid > INT_MAX || (td = tdfind((lwpid_t)tid, task->p_pid)) == NULL)
		return (THREAD_NULL);
	PROC_UNLOCK(task);
	return (td);
}

static void
glue_thread_deallocate_safe(thread_t th __unused)
{
}

static void __dead2
glue_unix_syscall_return(int error)
{
	struct darwin_psynch_td *pt = psynch_td_cur();

	pt->error = error;
	longjmp(pt->jb, 1);
}

static ksyn_waitq_element_t
glue_uthread_get_uukwe(uthread_t uth)
{
	struct darwin_psynch_td *pt;
	ksyn_waitq_element_t kwe = &psynch_idle_kwe;

	mtx_lock(&psynch_td_mtx);
	if ((pt = psynch_td_find(uth)) != NULL)
		kwe = &pt->kwe;
	mtx_unlock(&psynch_td_mtx);
	return (kwe);
}

static int
glue_uthread_is_cancelled(uthread_t uth)
{

	return (darwin_thread_canceled(uth));
}

static void
glue_uthread_set_returnval(uthread_t uth, int retval)
{

	uth->td_retval[0] = (uint32_t)retval;
}

static const struct darwin_pthread_callbacks darwin_pthread_callbacks = {
	.__pthread_testcancel = glue_testcancel,
	.current_map = glue_current_map,
	.get_bsdthread_info = glue_get_bsdthread_info,
	.get_task_threadmax = glue_get_task_threadmax,
	.proc_get_pthhash = darwin_proc_get_pthhash,
	.proc_set_pthhash = glue_proc_set_pthhash,
	.psynch_wait_cleanup = glue_wait_nothing,
	.psynch_wait_complete = glue_wait_complete,
	.psynch_wait_prepare = glue_wait_prepare,
	.psynch_wait_update_complete = glue_wait_update_complete,
	.psynch_wait_update_owner = glue_wait_update_owner,
	.psynch_wait_wakeup = glue_wait_wakeup,
	.task_findtid = glue_task_findtid,
	.thread_deallocate_safe = glue_thread_deallocate_safe,
	.unix_syscall_return = glue_unix_syscall_return,
	.uthread_get_uukwe = glue_uthread_get_uukwe,
	.uthread_is_cancelled = glue_uthread_is_cancelled,
	.uthread_set_returnval = glue_uthread_set_returnval,
};
const struct darwin_pthread_callbacks *const pthread_kern =
    &darwin_pthread_callbacks;

thread_t
darwin_psynch_port_to_thread(mach_port_name_t name)
{
	lwpid_t tid;
	pid_t pid;

	if (mach_darwin_port_to_thread(name, &pid, &tid) != 0 ||
	    pid != curproc->p_pid)
		return (THREAD_NULL);
	return (glue_task_findtid(curproc, tid));
}

/* ---- allocation, time, thread calls ---- */

struct darwin_zone {
	size_t		size;
	const char	*name;
};

zone_t
darwin_psynch_zinit(size_t size, const char *name)
{
	struct darwin_zone *z;

	z = malloc(sizeof(*z), M_DARWIN_PSYNCH, M_WAITOK);
	z->size = size;
	z->name = name;
	return (z);
}

void *
darwin_psynch_zalloc(zone_t zone)
{

	return (malloc(((struct darwin_zone *)zone)->size, M_DARWIN_PSYNCH,
	    M_WAITOK));
}

void
darwin_psynch_zfree(zone_t zone __unused, void *p)
{

	free(p, M_DARWIN_PSYNCH);
}

static uint64_t
darwin_cntfrq(void)
{
	uint64_t freq = READ_SPECIALREG(cntfrq_el0);

	return (freq != 0 ? freq : 1000000000);
}

uint64_t
darwin_mach_absolute_time(void)
{
	uint64_t t;

	__asm __volatile("isb; mrs %0, cntvct_el0" : "=r" (t));
	return (t);
}

static uint64_t
ns_to_abs(uint64_t ns)
{
	uint64_t freq = darwin_cntfrq();

	return ((ns / 1000000000) * freq + (ns % 1000000000) * freq /
	    1000000000);
}

static uint64_t
abs_to_ns(uint64_t abs)
{
	uint64_t freq = darwin_cntfrq();

	return ((abs / freq) * 1000000000 + (abs % freq) * 1000000000 / freq);
}

void
nanoseconds_to_absolutetime(uint64_t ns, uint64_t *abs)
{

	*abs = ns_to_abs(ns);
}

void
clock_absolutetime_interval_to_deadline(uint64_t abs, uint64_t *deadline)
{

	*deadline = darwin_mach_absolute_time() + abs;
}

uint64_t
tvtoabstime(struct timeval *tv)
{

	return (ns_to_abs((uint64_t)tv->tv_sec * 1000000000 +
	    (uint64_t)tv->tv_usec * 1000));
}

struct darwin_thread_call {
	struct timeout_task	task;
	void			(*fn)(void *, void *);
};

static void
darwin_thread_call_run(void *arg, int pending __unused)
{
	struct darwin_thread_call *call = arg;

	call->fn(NULL, NULL);
}

thread_call_t
darwin_thread_call_allocate(void (*fn)(void *, void *))
{
	struct darwin_thread_call *call;

	call = malloc(sizeof(*call), M_DARWIN_PSYNCH, M_WAITOK | M_ZERO);
	call->fn = fn;
	TIMEOUT_TASK_INIT(taskqueue_thread, &call->task, 0,
	    darwin_thread_call_run, call);
	return (call);
}

/* deadline: tvtoabstime() of an uptime (ksyn_wqrelease, psynch_wq_cleanup) */
void
thread_call_enter_delayed(thread_call_t call, uint64_t deadline)
{
	struct timeval now;
	uint64_t nowabs, ns;
	int ticks;

	microuptime(&now);
	nowabs = tvtoabstime(&now);
	ns = deadline > nowabs ? abs_to_ns(deadline - nowabs) : 0;
	ticks = (int)MIN(ns / (1000000000 / hz) + 1, INT_MAX);
	taskqueue_enqueue_timeout(taskqueue_thread, &call->task, ticks);
}

int
darwin_psynch_findobj(user_addr_t uaddr, uint64_t *objectp,
    uint64_t *offsetp)
{
	vm_map_t map = &curproc->p_vmspace->vm_map;
	vm_map_entry_t entry;
	vm_object_t object;
	vm_pindex_t pindex;
	vm_prot_t prot;
	boolean_t wired;

	if (vm_map_lookup(&map, (vm_offset_t)uaddr, VM_PROT_WRITE, &entry,
	    &object, &pindex, &prot, &wired) != KERN_SUCCESS)
		return (EINVAL);
	if (objectp != NULL)
		*objectp = (uint64_t)(uintptr_t)object;
	if (offsetp != NULL)
		*offsetp = uaddr - entry->start + entry->offset;
	vm_map_lookup_done(map, entry);
	return (0);
}

/* ---- blocking ---- */

/*
 * ksyn_wait's block: kwq locked, kwe queued.  Sleep until psynch_wait_wakeup
 * (or the deadline, in Mach absolute time, or a signal), unlock, and run
 * the continuation, which ends the syscall through unix_syscall_return.
 */
void
darwin_psynch_block(struct ksyn_wait_queue *kwq, lck_spin_t *lock,
    ksyn_waitq_element_t kwe, uint64_t abstime, thread_continue_t continuation)
{
	struct darwin_psynch_td *pt = psynch_td_cur();
	wait_result_t wr = THREAD_AWAKENED;
	sbintime_t sbt = 0;
	uint64_t now;
	int error;

	if (abstime != 0) {
		now = darwin_mach_absolute_time();
		sbt = sbinuptime() + (abstime > now ?
		    nstosbt(MIN(abs_to_ns(abstime - now),
		    (uint64_t)INT32_MAX * 1000000000)) : 0);
	}
	if (pt->abort_wait) {
		pt->abort_wait = false;
		wr = THREAD_INTERRUPTED;
	}
	while (wr == THREAD_AWAKENED && !kwe->kwe_woken) {
		error = msleep_sbt(kwe, lock, PCATCH, "psynch", sbt, 0,
		    sbt != 0 ? C_ABSOLUTE : 0);
		if (kwe->kwe_woken)
			break;
		if (error == EWOULDBLOCK)
			wr = THREAD_TIMED_OUT;
		else if (error != 0)
			wr = THREAD_INTERRUPTED;
	}
	if (kwe->kwe_woken)
		wr = THREAD_AWAKENED;	/* a wakeup that raced a timeout wins */
	mtx_unlock(lock);
	continuation(kwq, wr);
	panic("psynch: continuation returned");
}

/* ---- syscalls ---- */

/*
 * Run a psynch call with a return point for unix_syscall_return.  The
 * result is the call's 32-bit value (x0) or an errno.
 */
#define	PSYNCH_CALL(td, call) do {					\
	struct darwin_psynch_td *pt;					\
	struct _jmp_buf jb;						\
	uint32_t rv = 0;						\
	int error;							\
									\
	if (darwin_proc_get_pthhash((td)->td_proc) == NULL)		\
		_pth_proc_hashinit((td)->td_proc);			\
	pt = psynch_td_get(td);						\
	pt->jb = &jb;							\
	pt->abort_wait = false;						\
	(td)->td_retval[0] = 0;						\
	if (setjmp(&jb) == 0) {						\
		error = (call);						\
		if (error == 0)						\
			(td)->td_retval[0] = rv;			\
	} else								\
		error = psynch_td_cur()->error;				\
	return (error);							\
} while (0)

#define	A(i)	((uint64_t)a[i])
#define	U32(i)	((uint32_t)a[i])

int
darwin_psynch_mutexwait(struct thread *td, void *argp)
{
	register_t *a = argp;

	PSYNCH_CALL(td, _psynch_mutexwait(td->td_proc, A(0), U32(1), U32(2),
	    A(3), U32(4), &rv));
}

int
darwin_psynch_mutexdrop(struct thread *td, void *argp)
{
	register_t *a = argp;

	PSYNCH_CALL(td, _psynch_mutexdrop(td->td_proc, A(0), U32(1), U32(2),
	    A(3), U32(4), &rv));
}

int
darwin_psynch_cvbroad(struct thread *td, void *argp)
{
	register_t *a = argp;

	PSYNCH_CALL(td, _psynch_cvbroad(td->td_proc, A(0), A(1), A(2), U32(3),
	    A(4), A(5), A(6), &rv));
}

int
darwin_psynch_cvsignal(struct thread *td, void *argp)
{
	register_t *a = argp;

	PSYNCH_CALL(td, _psynch_cvsignal(td->td_proc, A(0), A(1), U32(2),
	    (int)a[3], A(4), A(5), A(6), U32(7), &rv));
}

int
darwin_psynch_cvwait(struct thread *td, void *argp)
{
	register_t *a = argp;

	PSYNCH_CALL(td, _psynch_cvwait(td->td_proc, A(0), A(1), U32(2), A(3),
	    A(4), U32(5), (int64_t)a[6], U32(7), &rv));
}

int
darwin_psynch_cvclrprepost(struct thread *td, void *argp)
{
	register_t *a = argp;

	PSYNCH_CALL(td, _psynch_cvclrprepost(td->td_proc, A(0), U32(1),
	    U32(2), U32(3), U32(4), U32(5), U32(6), (int *)&rv));
}

int
darwin_psynch_rw_rdlock(struct thread *td, void *argp)
{
	register_t *a = argp;

	PSYNCH_CALL(td, _psynch_rw_rdlock(td->td_proc, A(0), U32(1), U32(2),
	    U32(3), (int)a[4], &rv));
}

int
darwin_psynch_rw_longrdlock(struct thread *td, void *argp)
{
	register_t *a = argp;

	PSYNCH_CALL(td, _psynch_rw_longrdlock(td->td_proc, A(0), U32(1),
	    U32(2), U32(3), (int)a[4], &rv));
}

int
darwin_psynch_rw_wrlock(struct thread *td, void *argp)
{
	register_t *a = argp;

	PSYNCH_CALL(td, _psynch_rw_wrlock(td->td_proc, A(0), U32(1), U32(2),
	    U32(3), (int)a[4], &rv));
}

int
darwin_psynch_rw_yieldwrlock(struct thread *td, void *argp)
{
	register_t *a = argp;

	PSYNCH_CALL(td, _psynch_rw_yieldwrlock(td->td_proc, A(0), U32(1),
	    U32(2), U32(3), (int)a[4], &rv));
}

int
darwin_psynch_rw_unlock(struct thread *td, void *argp)
{
	register_t *a = argp;

	PSYNCH_CALL(td, _psynch_rw_unlock(td->td_proc, A(0), U32(1), U32(2),
	    U32(3), (int)a[4], &rv));
}

/* xnu's psynch_rw_unlock2 is ENOTSUP, upgrade/downgrade do nothing. */
int
darwin_psynch_rw_unlock2(struct thread *td __unused, void *argp __unused)
{

	return (ENOTSUP);
}

int
darwin_psynch_rw_nothing(struct thread *td, void *argp __unused)
{

	td->td_retval[0] = 0;
	return (0);
}

/* ---- module ---- */

void
darwin_psynch_init(void)
{
	static struct mtx list_mtx;
	int i;

	for (i = 0; i < PSYNCH_TD_NHASH; i++)
		LIST_INIT(&psynch_td_hash[i]);
	mtx_init(&list_mtx, "psynch list", NULL, MTX_DEF);
	pthread_list_mlock = &list_mtx;
	pth_global_hashinit();
	psynch_zoneinit();
	psynch_thcall = darwin_thread_call_allocate(psynch_wq_cleanup);
}

/* Unload: no Darwin process is left. */
void
darwin_psynch_fini(void)
{
	struct darwin_thread_call *call = psynch_thcall;
	struct darwin_psynch_td *pt;
	int i;

	while (taskqueue_cancel_timeout(taskqueue_thread, &call->task, NULL))
		taskqueue_drain_timeout(taskqueue_thread, &call->task);
	darwin_psynch_free_lists();
	free(call, M_DARWIN_PSYNCH);
	mtx_lock(&psynch_td_mtx);
	for (i = 0; i < PSYNCH_TD_NHASH; i++)
		while ((pt = LIST_FIRST(&psynch_td_hash[i])) != NULL) {
			LIST_REMOVE(pt, link);
			free(pt, M_DARWIN_PSYNCH);
		}
	while ((pt = LIST_FIRST(&psynch_td_free)) != NULL) {
		LIST_REMOVE(pt, link);
		free(pt, M_DARWIN_PSYNCH);
	}
	mtx_unlock(&psynch_td_mtx);
	mtx_destroy(pthread_list_mlock);
}
