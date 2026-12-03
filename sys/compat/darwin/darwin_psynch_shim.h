/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * The xnu kernel interfaces libpthread's kern_synch.c (darwin_psynch.c)
 * uses, on FreeBSD: types, locks, allocation, time, and the pthread_kern
 * callbacks (xnu's bsd/pthread/pthread_shims.c), implemented in
 * darwin_psynch_glue.c.
 *
 * What differs from xnu (this port's choices):
 *  - no turnstiles: a mutex's waiters don't push their priority onto its
 *    owner, so psynch_wait_prepare/update_owner/complete/cleanup do nothing;
 *  - xnu blocks with a continuation and the continuation ends the syscall
 *    (unix_syscall_return).  Here the thread sleeps (ksyn_wait ->
 *    darwin_psynch_block) and then runs the same continuation, whose
 *    unix_syscall_return longjmp()s back to the syscall entry, so the
 *    imported code keeps xnu's control flow;
 *  - threads have no references (thread_reference/deallocate do nothing);
 *    a thread_t is a struct thread, and its wait element (xnu's uu_kwe)
 *    is kept by the glue per thread.
 */

#ifndef _COMPAT_DARWIN_PSYNCH_SHIM_H_
#define	_COMPAT_DARWIN_PSYNCH_SHIM_H_

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/limits.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/mutex.h>
#include <sys/proc.h>
#include <sys/queue.h>
#include <sys/time.h>

typedef uint64_t		user_addr_t;
typedef struct thread		*thread_t;
typedef struct thread		*uthread_t;
typedef struct proc		*proc_t;
typedef struct proc		*task_t;
typedef int			kern_return_t;
typedef int			wait_result_t;
typedef int			block_hint_t;
typedef uint32_t		mach_port_name_t;
typedef void			(*thread_continue_t)(void *, wait_result_t);
typedef struct mtx		lck_spin_t;
typedef struct mtx		lck_mtx_t;
typedef void			*zone_t;
typedef struct darwin_thread_call *thread_call_t;
typedef long			__darwin_time_t;

#define	THREAD_NULL		((thread_t)NULL)
#define	THREAD_CONTINUE_NULL	((thread_continue_t)NULL)

/* osfmk/kern/kern_types.h, mach/kern_return.h */
#define	THREAD_AWAKENED		0
#define	THREAD_TIMED_OUT	1
#define	THREAD_INTERRUPTED	2
#define	THREAD_RESTART		3
#define	KERN_SUCCESS		0
#define	KERN_NOT_WAITING	48

/* osfmk/kern/block_hint.h: only passed through */
#define	kThreadWaitNone			0x00
#define	kThreadWaitPThreadMutex		0x0b
#define	kThreadWaitPThreadRWLockRead	0x0c
#define	kThreadWaitPThreadRWLockWrite	0x0d
#define	kThreadWaitPThreadCondVar	0x0e

/* mach/thread_policy.h */
#define	THREAD_QOS_UNSPECIFIED	0

#define	PTHREAD_TRACE(...)	do { } while (0)

/* libpthread/kern/kern_internal.h */
struct ksyn_waitq_element {
	TAILQ_ENTRY(ksyn_waitq_element) kwe_list;	/* link to other list members */
	void *          kwe_kwqqueue;            	/* queue blocked on */
	thread_t        kwe_thread;
	uint16_t        kwe_state;			/* state */
	uint16_t        kwe_flags;
	uint32_t        kwe_lockseq;			/* the sequence of the entry */
	uint32_t	kwe_count;			/* upper bound on number of matches still pending */
	uint32_t 	kwe_psynchretval;		/* thread retval */
	void		*kwe_uth;			/* uthread */
	int		kwe_woken;	/* FreeBSD: psynch_wait_wakeup came */
};
typedef struct ksyn_waitq_element * ksyn_waitq_element_t;

struct turnstile;
struct ksyn_wait_queue;

/* The pthread_kern callbacks kern_synch.c uses (darwin_psynch_glue.c). */
struct darwin_pthread_callbacks {
	void	(*__pthread_testcancel)(int presyscall);
	void	*(*current_map)(void);
	uthread_t (*get_bsdthread_info)(thread_t th);
	int	(*get_task_threadmax)(void);
	void	*(*proc_get_pthhash)(proc_t p);
	void	(*proc_set_pthhash)(proc_t p, void *ptr);
	/* xnu declares kwq uintptr_t, and kern_synch.c passes a pointer */
	void	(*psynch_wait_cleanup)(void);
	void	(*psynch_wait_complete)(void *kwq,
		    struct turnstile **tstore);
	void	(*psynch_wait_prepare)(uintptr_t kwq,
		    struct turnstile **tstore, thread_t owner,
		    block_hint_t block_hint, uint64_t deadline);
	void	(*psynch_wait_update_complete)(struct turnstile *ts);
	void	(*psynch_wait_update_owner)(void *kwq, thread_t owner,
		    struct turnstile **tstore);
	kern_return_t (*psynch_wait_wakeup)(void *kwq,
		    ksyn_waitq_element_t kwe, struct turnstile **tstore);
	thread_t (*task_findtid)(task_t task, uint64_t tid);
	void	(*thread_deallocate_safe)(thread_t th);
	void	(*unix_syscall_return)(int error) __dead2;
	ksyn_waitq_element_t (*uthread_get_uukwe)(uthread_t uth);
	int	(*uthread_is_cancelled)(uthread_t uth);
	void	(*uthread_set_returnval)(uthread_t uth, int retval);
};
extern const struct darwin_pthread_callbacks *const pthread_kern;

#define	current_thread()	curthread
#define	current_uthread()	curthread
#define	current_proc()		curproc
#define	current_task()		curproc
#define	proc_pid(p)		((p)->p_pid)
#define	thread_tid(th)		((th) != NULL ? (uint64_t)(th)->td_tid : 0)
#define	thread_reference(th)	do { } while (0)
#define	thread_deallocate(th)	do { } while (0)
#define	assert(e)		KASSERT((e), ("psynch: %s", #e))
#define	__TESTPANICS__		0

/* osfmk/mach/clock_types.h */
#define	NSEC_PER_SEC		1000000000ull

/* libpthread/kern/kern_internal.h */
#define	ECVCLEARED	0x100
#define	ECVPREPOST	0x200
void psynch_zoneinit(void);
void _pth_proc_hashinit(proc_t p);
void _pth_proc_hashdelete(proc_t p);
void pth_global_hashinit(void);
void psynch_wq_cleanup(void*, void*);
int _psynch_mutexwait(proc_t p, user_addr_t mutex,  uint32_t mgen, uint32_t  ugen, uint64_t tid, uint32_t flags, uint32_t * retval);
int _psynch_mutexdrop(proc_t p, user_addr_t mutex,  uint32_t mgen, uint32_t  ugen, uint64_t tid, uint32_t flags, uint32_t * retval);
int _psynch_cvbroad(proc_t p, user_addr_t cv, uint64_t cvlsgen, uint64_t cvudgen, uint32_t flags, user_addr_t mutex,  uint64_t mugen, uint64_t tid, uint32_t *retval);
int _psynch_cvsignal(proc_t p, user_addr_t cv, uint64_t cvlsgen, uint32_t cvugen, int thread_port, user_addr_t mutex,  uint64_t mugen, uint64_t tid, uint32_t flags, uint32_t * retval);
int _psynch_cvwait(proc_t p, user_addr_t cv, uint64_t cvlsgen, uint32_t cvugen, user_addr_t mutex,  uint64_t mugen, uint32_t flags, int64_t sec, uint32_t nsec, uint32_t * retval);
int _psynch_cvclrprepost(proc_t p, user_addr_t cv, uint32_t cvgen, uint32_t cvugen, uint32_t cvsgen, uint32_t prepocnt, uint32_t preposeq, uint32_t flags, int *retval);
int _psynch_rw_longrdlock(proc_t p, user_addr_t rwlock, uint32_t lgenval, uint32_t ugenval, uint32_t rw_wc, int flags, uint32_t * retval);
int _psynch_rw_rdlock(proc_t p, user_addr_t rwlock, uint32_t lgenval, uint32_t ugenval, uint32_t rw_wc, int flags, uint32_t *retval);
int _psynch_rw_unlock(proc_t p, user_addr_t rwlock, uint32_t lgenval, uint32_t ugenval, uint32_t rw_wc, int flags, uint32_t *retval);
int _psynch_rw_wrlock(proc_t p, user_addr_t rwlock, uint32_t lgenval, uint32_t ugenval, uint32_t rw_wc, int flags, uint32_t *retval);
int _psynch_rw_yieldwrlock(proc_t p, user_addr_t rwlock, uint32_t lgenval, uint32_t ugenval, uint32_t rw_wc, int flags, uint32_t *retval);

thread_t	darwin_psynch_port_to_thread(mach_port_name_t name);
#define	port_name_to_thread(name)	darwin_psynch_port_to_thread(name)

/* Locks */
#define	lck_spin_init(l, g, a)	mtx_init((l), "psynch kwq", NULL, MTX_DEF)
#define	lck_spin_destroy(l, g)	mtx_destroy(l)
#define	lck_spin_lock(l)	mtx_lock(l)
#define	lck_spin_unlock(l)	mtx_unlock(l)
#define	lck_mtx_lock_spin(l)	mtx_lock(l)
#define	lck_mtx_lock(l)		mtx_lock(l)
#define	lck_mtx_unlock(l)	mtx_unlock(l)
#define	pthread_lck_grp		NULL
#define	pthread_lck_attr	NULL

/* Allocation */
MALLOC_DECLARE(M_DARWIN_PSYNCH);
void	*darwin_psynch_zalloc(zone_t zone);
void	darwin_psynch_zfree(zone_t zone, void *p);
zone_t	darwin_psynch_zinit(size_t size, const char *name);
#define	zalloc(z)		darwin_psynch_zalloc(z)
#define	zfree(z, p)		darwin_psynch_zfree((z), (p))
#define	zinit(size, max, alloc, name)	darwin_psynch_zinit((size), (name))
#define	FREE(p, type)		free((p), (type))
/* xnu allocates per-process hashes as M_PCB and frees them as M_PROC */
#define	M_PROC			M_DARWIN_PSYNCH
#define	M_PCB			M_DARWIN_PSYNCH

/* Time: Mach absolute time is the arm64 virtual counter. */
uint64_t darwin_mach_absolute_time(void);
void	nanoseconds_to_absolutetime(uint64_t ns, uint64_t *abs);
void	clock_absolutetime_interval_to_deadline(uint64_t abs,
	    uint64_t *deadline);
uint64_t tvtoabstime(struct timeval *tv);

/* thread_call: the delayed kwq cleanup */
thread_call_t darwin_thread_call_allocate(void (*fn)(void *, void *));
void	thread_call_enter_delayed(thread_call_t call, uint64_t deadline);

/* Blocking (ksyn_wait): sleep with kwq locked, then the continuation. */
void	darwin_psynch_block(struct ksyn_wait_queue *kwq, lck_spin_t *lock,
	    ksyn_waitq_element_t kwe, uint64_t abstime,
	    thread_continue_t continuation) __dead2;

int	darwin_psynch_findobj(user_addr_t uaddr, uint64_t *objectp,
	    uint64_t *offsetp);

#endif /* !_COMPAT_DARWIN_PSYNCH_SHIM_H_ */
