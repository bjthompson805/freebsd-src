/*-
 * Copyright (c) 2014-2015, Matthew Macy <mmacy@nextbsd.org>
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *  1. Redistributions of source code must retain the above copyright notice,
 *     this list of conditions and the following disclaimer.
 *
 *  2. Neither the name of Matthew Macy nor the names of its
 *     contributors may be used to endorse or promote products derived from
 *     this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

/*
 * Mach semaphores: semaphore_create/destroy (task MIG routines), the
 * semaphore traps (xnu's 33-39) and the wait used by Darwin's
 * __semwait_signal.
 *
 * Semantics follow xnu's osfmk/kern/sync_sema.c and ipc_sync.c:
 *  - a semaphore is owned by the task that created it (task->semaphore_list)
 *    and is deactivated by semaphore_destroy() or when that task ends;
 *    waiters on a deactivated semaphore get KERN_TERMINATED;
 *  - the send rights to its port collectively hold one reference, given up
 *    by a no-senders notification; the memory goes with the last reference;
 *  - signal wakes one waiter (FIFO, or LIFO for SYNC_POLICY_REVERSED) or,
 *    with nobody waiting, increments the count; signal_all wakes everyone
 *    without incrementing; signal_thread wakes one given thread or returns
 *    KERN_NOT_WAITING;
 *  - wait_signal queues the waiter before signalling, so the pair is atomic;
 *  - a {0, 0} timeout does not block; interrupted waits are KERN_ABORTED.
 *
 * Differences that are this port's choices, not xnu's:
 *  - semaphore_destroy() does not consume the caller's reference: the MIG
 *    server here (task_server.c) drops it with semaphore_dereference();
 *  - the port is made when the semaphore is (xnu makes it lazily);
 *  - waiters sleep on per-thread records with msleep_sbt(), not a waitq,
 *    and there is no scheduler hand-off from signaller to waiter;
 *  - timeouts beyond 2^30 seconds are treated as no timeout (sbintime_t).
 */

#include <sys/cdefs.h>
__FBSDID("$FreeBSD$");

#include <sys/types.h>
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/mutex.h>
#include <sys/proc.h>
#include <sys/queue.h>
#include <sys/refcount.h>
#include <sys/rwlock.h>
#include <sys/signal.h>
#include <sys/time.h>

#include <vm/uma.h>

#include <sys/mach/mach_types.h>
#include <sys/mach/kern_return.h>
#include <sys/mach/clock_types.h>
#include <sys/mach/notify.h>
#include <sys/mach/ipc/ipc_port.h>
#include <sys/mach/ipc/ipc_space.h>
#include <sys/mach/ipc/ipc_object.h>
#include <sys/mach/ipc_kobject.h>
#include <sys/mach/ipc_sync.h>
#include <sys/mach/task.h>
#include <sys/mach/thread.h>
#include <sys/mach/task_server.h>

#include <sys/sysproto.h>
#include <sys/mach/_mach_sysproto.h>

#define	SEMAPHORE_NULL		((semaphore_t)0)

/* osfmk/mach/sync_policy.h */
#define	SYNC_POLICY_REVERSED	0x2
#define	SYNC_POLICY_MAX		0x7

/* semaphore_signal_internal() options, osfmk/kern/sync_sema.c */
#define	SEMAPHORE_OPTION_NONE	0x0
#define	SEMAPHORE_SIGNAL_PREPOST 0x1
#define	SEMAPHORE_SIGNAL_ALL	0x4

/* semaphore_wait_names() flags (also used by darwin.ko) */
#define	SEMA_WAIT_SIGNAL	0x1	/* signal signal_name after queueing */
#define	SEMA_WAIT_TIMED		0x2	/* sec/nsec is a relative timeout */

enum sema_wstate { SW_WAITING, SW_AWAKENED, SW_RESTART };

struct sema_waiter {
	TAILQ_ENTRY(sema_waiter) sw_link;
	struct thread		*sw_td;
	enum sema_wstate	sw_state;
};

struct semaphore {
	queue_chain_t		task_link;	/* first: task.c casts queue_first() */
	struct mtx		lock;
	TAILQ_HEAD(, sema_waiter) waiters;
	ipc_port_t		port;
	task_t			owner;		/* TASK_NULL once inactive */
	u_int			ref_count;
	int			count;		/* >= 0: posts not yet taken */
	int			policy;
	boolean_t		active;
};

static MALLOC_DEFINE(M_MACH_SEMA, "mach semaphore", "Mach semaphores");

int mach_task_init_lazy(struct proc *p);
kern_return_t semaphore_wait_names(mach_port_name_t wait_name,
    mach_port_name_t signal_name, int flags, unsigned int sec,
    clock_res_t nsec);

static u_int mach_semaphores;
SYSCTL_DECL(_mach);
SYSCTL_UINT(_mach, OID_AUTO, semaphores, CTLFLAG_RD, &mach_semaphores, 0,
    "Mach semaphores allocated");

/* Wake one waiter, which is unlinked; the semaphore is locked. */
static void
sema_wake(semaphore_t s, struct sema_waiter *w, enum sema_wstate state)
{

	mtx_assert(&s->lock, MA_OWNED);
	TAILQ_REMOVE(&s->waiters, w, sw_link);
	w->sw_state = state;
	wakeup(w);
}

kern_return_t
semaphore_create(
	task_t task,
	semaphore_t *new_semaphore,
	int policy,
	int value
)
{
	semaphore_t s;
	ipc_port_t port;

	*new_semaphore = SEMAPHORE_NULL;
	if (task == TASK_NULL || value < 0 || policy > SYNC_POLICY_MAX ||
	    policy < 0)
		return (KERN_INVALID_ARGUMENT);

	port = ipc_port_alloc_kernel();
	if (port == IP_NULL)
		return (KERN_RESOURCE_SHORTAGE);
	s = malloc(sizeof(*s), M_MACH_SEMA, M_WAITOK | M_ZERO);
	mtx_init(&s->lock, "mach semaphore", NULL, MTX_DEF);
	TAILQ_INIT(&s->waiters);
	refcount_init(&s->ref_count, 1);	/* the caller's */
	s->count = value;
	s->policy = policy;
	s->active = TRUE;
	s->owner = task;
	s->port = port;
	ipc_kobject_set(port, (ipc_kobject_t)s, IKOT_SEMAPHORE);

	task_lock(task);
	if (!task->active) {
		task_unlock(task);
		ipc_port_dealloc_kernel(port);
		mtx_destroy(&s->lock);
		free(s, M_MACH_SEMA);
		return (KERN_INVALID_TASK);
	}
	enqueue_head(&task->semaphore_list, (queue_entry_t)s);
	task->semaphores_owned++;
	task_unlock(task);
	atomic_add_int(&mach_semaphores, 1);

	*new_semaphore = s;
	return (KERN_SUCCESS);
}

/*
 * Unlink from the owner and deactivate; waiters get KERN_TERMINATED.
 * Task and semaphore locked; the semaphore is unlocked on return.
 */
static void
semaphore_destroy_internal(task_t task, semaphore_t s)
{
	struct sema_waiter *w;

	remqueue(&task->semaphore_list, (queue_entry_t)s);
	s->owner = TASK_NULL;
	task->semaphores_owned--;
	s->active = FALSE;
	s->count = 0;
	while ((w = TAILQ_FIRST(&s->waiters)) != NULL)
		sema_wake(s, w, SW_RESTART);
	mtx_unlock(&s->lock);
}

kern_return_t
semaphore_destroy(
	task_t task,
	semaphore_t semaphore
	)
{

	if (semaphore == SEMAPHORE_NULL || task == TASK_NULL)
		return (KERN_INVALID_ARGUMENT);
	task_lock(task);
	mtx_lock(&semaphore->lock);
	if (semaphore->owner != task) {
		mtx_unlock(&semaphore->lock);
		task_unlock(task);
		return (KERN_INVALID_ARGUMENT);
	}
	semaphore_destroy_internal(task, semaphore);
	task_unlock(task);
	return (KERN_SUCCESS);
}

void
semaphore_reference(semaphore_t semaphore)
{

	refcount_acquire(&semaphore->ref_count);
}

void
semaphore_dereference(semaphore_t semaphore)
{
	task_t task;

	if (semaphore == SEMAPHORE_NULL ||
	    !refcount_release(&semaphore->ref_count))
		return;

	if (IP_VALID(semaphore->port))
		ipc_port_dealloc_kernel(semaphore->port);

	/* Still owned: destroy it (task lock first, so try and back off). */
	mtx_lock(&semaphore->lock);
	while (semaphore->active) {
		task = semaphore->owner;
		if (task_lock_try(task)) {
			semaphore_destroy_internal(task, semaphore);
			task_unlock(task);
			goto out;
		}
		mtx_unlock(&semaphore->lock);
		pause("msemfr", 1);
		mtx_lock(&semaphore->lock);
	}
	mtx_unlock(&semaphore->lock);
out:
	KASSERT(TAILQ_EMPTY(&semaphore->waiters), ("semaphore freed with waiters"));
	mtx_destroy(&semaphore->lock);
	free(semaphore, M_MACH_SEMA);
	atomic_subtract_int(&mach_semaphores, 1);
}

/*
 * Ports.  convert_port_to_semaphore() takes a reference; the port must be
 * held by a send right (as for any kobject conversion).
 */
static semaphore_t
convert_port_to_semaphore_locked(ipc_port_t port)
{
	semaphore_t s = SEMAPHORE_NULL;

	if (ip_active(port) && ip_kotype(port) == IKOT_SEMAPHORE) {
		s = (semaphore_t)port->ip_kobject;
		semaphore_reference(s);
	}
	return (s);
}

semaphore_t
convert_port_to_semaphore(ipc_port_t port)
{
	semaphore_t s;

	if (!IP_VALID(port))
		return (SEMAPHORE_NULL);
	ip_lock(port);
	s = convert_port_to_semaphore_locked(port);
	ip_unlock(port);
	return (s);
}

/*
 * Consumes a semaphore reference, gives a naked send right.  With the first
 * send right the reference is kept for all of them, and a no-senders
 * notification to the port itself (semaphore_notify) releases it.
 */
ipc_port_t
convert_semaphore_to_port(semaphore_t semaphore)
{
	ipc_port_t port, notify, previous;

	if (semaphore == SEMAPHORE_NULL)
		return (IP_NULL);
	port = semaphore->port;
	if (!IP_VALID(port)) {
		semaphore_dereference(semaphore);
		return (IP_NULL);
	}
	notify = ipc_port_make_sonce(port);
	ip_lock(port);
	if (!ip_active(port)) {
		ip_unlock(port);
		ipc_port_release_sonce(notify);
		semaphore_dereference(semaphore);
		return (IP_NULL);
	}
	port->ip_mscount++;
	port->ip_srights++;
	ip_reference(port);
	if (port->ip_srights == 1 && port->ip_nsrequest == IP_NULL) {
		ipc_port_nsrequest(port, port->ip_mscount, notify, &previous);
		/* port unlocked; the reference now belongs to the send rights */
		KASSERT(previous == IP_NULL, ("semaphore port nsrequest"));
	} else {
		ip_unlock(port);
		ipc_port_release_sonce(notify);
		semaphore_dereference(semaphore);
	}
	return (port);
}

/* No-senders on a semaphore port: the send rights' reference goes. */
boolean_t
semaphore_notify(mach_msg_header_t *msg)
{
	ipc_port_t port = (ipc_port_t)msg->msgh_remote_port;
	semaphore_t s;

	if (msg->msgh_id != MACH_NOTIFY_NO_SENDERS)
		return (FALSE);
	ip_lock(port);
	if (!ip_active(port) || ip_kotype(port) != IKOT_SEMAPHORE) {
		ip_unlock(port);
		return (TRUE);
	}
	s = (semaphore_t)port->ip_kobject;
	ip_unlock(port);
	semaphore_dereference(s);
	return (TRUE);
}

/* xnu's port_name_to_semaphore(): a reference, or why there is none. */
kern_return_t
port_name_to_semaphore(mach_port_name_t name, semaphore_t *semaphorep)
{
	ipc_port_t port = IP_NULL;
	kern_return_t kr;

	*semaphorep = SEMAPHORE_NULL;
	if (!MACH_PORT_NAME_VALID(name))
		return (KERN_INVALID_NAME);
	if (curproc->p_machdata == NULL)
		mach_task_init_lazy(curproc);
	if (current_task() == TASK_NULL)
		return (KERN_INVALID_TASK);
	kr = ipc_port_translate_send(current_space(), name, &port);
	if (kr != KERN_SUCCESS)
		return (kr);
	/* port locked */
	*semaphorep = convert_port_to_semaphore_locked(port);
	ip_unlock(port);
	return (*semaphorep == SEMAPHORE_NULL ? KERN_INVALID_CAPABILITY :
	    KERN_SUCCESS);
}

/*
 * The FreeBSD thread named by a thread port, for comparison only (it is
 * not dereferenced, and no reference is kept).
 */
static kern_return_t
port_name_to_td(mach_port_name_t name, struct thread **tdp)
{
	ipc_port_t port = IP_NULL;
	kern_return_t kr;

	*tdp = NULL;
	if (current_task() == TASK_NULL)
		return (KERN_INVALID_TASK);
	kr = ipc_port_translate_send(current_space(), name, &port);
	if (kr != KERN_SUCCESS)
		return (KERN_INVALID_ARGUMENT);
	if (ip_active(port) && ip_kotype(port) == IKOT_ACT &&
	    port->ip_kobject != IKO_NULL)
		*tdp = ((thread_act_t)port->ip_kobject)->ith_td;
	ip_unlock(port);
	return (*tdp == NULL ? KERN_INVALID_ARGUMENT : KERN_SUCCESS);
}

/* xnu's semaphore_signal_internal(); td is NULL for any waiter. */
static kern_return_t
semaphore_signal_internal(semaphore_t s, struct thread *td, int options)
{
	struct sema_waiter *w;

	mtx_lock(&s->lock);
	if (!s->active) {
		mtx_unlock(&s->lock);
		return (KERN_TERMINATED);
	}
	if (td != NULL) {
		TAILQ_FOREACH(w, &s->waiters, sw_link)
			if (w->sw_td == td)
				break;
		if (w == NULL) {
			mtx_unlock(&s->lock);
			return (KERN_NOT_WAITING);
		}
		sema_wake(s, w, SW_AWAKENED);
		mtx_unlock(&s->lock);
		return (KERN_SUCCESS);
	}
	if (options & SEMAPHORE_SIGNAL_ALL) {
		if (TAILQ_EMPTY(&s->waiters)) {
			if (options & SEMAPHORE_SIGNAL_PREPOST)
				s->count++;
			mtx_unlock(&s->lock);
			return (KERN_SUCCESS);
		}
		while ((w = TAILQ_FIRST(&s->waiters)) != NULL)
			sema_wake(s, w, SW_AWAKENED);
		s->count = 0;
		mtx_unlock(&s->lock);
		return (KERN_NOT_WAITING);
	}
	if ((w = TAILQ_FIRST(&s->waiters)) != NULL) {
		sema_wake(s, w, SW_AWAKENED);
		mtx_unlock(&s->lock);
		return (KERN_SUCCESS);
	}
	if (options & SEMAPHORE_SIGNAL_PREPOST)
		s->count++;
	mtx_unlock(&s->lock);
	return (KERN_NOT_WAITING);
}

static kern_return_t
sema_wait_result(enum sema_wstate state)
{

	return (state == SW_AWAKENED ? KERN_SUCCESS : KERN_TERMINATED);
}

/*
 * xnu's semaphore_wait_internal().  sbt is a relative timeout, 0 for none;
 * noblock gives up at once when the count is 0.
 */
static kern_return_t
semaphore_wait_internal(semaphore_t ws, semaphore_t ss, sbintime_t sbt,
    boolean_t noblock)
{
	struct sema_waiter w;
	kern_return_t kr, skr;
	int error;

	w.sw_td = curthread;
	w.sw_state = SW_WAITING;
	mtx_lock(&ws->lock);
	if (!ws->active)
		kr = KERN_TERMINATED;
	else if (ws->count > 0) {
		ws->count--;
		kr = KERN_SUCCESS;
	} else if (noblock)
		kr = KERN_OPERATION_TIMED_OUT;
	else {
		if (ws->policy & SYNC_POLICY_REVERSED)
			TAILQ_INSERT_HEAD(&ws->waiters, &w, sw_link);
		else
			TAILQ_INSERT_TAIL(&ws->waiters, &w, sw_link);
		kr = KERN_ALREADY_WAITING;
	}
	mtx_unlock(&ws->lock);

	if (ss != SEMAPHORE_NULL) {
		skr = semaphore_signal_internal(ss, NULL,
		    SEMAPHORE_SIGNAL_PREPOST);
		if (skr == KERN_TERMINATED && kr == KERN_ALREADY_WAITING) {
			/* The semaphore to post died: leave the wait. */
			mtx_lock(&ws->lock);
			if (w.sw_state == SW_WAITING) {
				TAILQ_REMOVE(&ws->waiters, &w, sw_link);
				kr = KERN_TERMINATED;
			} else
				kr = sema_wait_result(w.sw_state);
			mtx_unlock(&ws->lock);
		}
	}
	if (kr != KERN_ALREADY_WAITING)
		return (kr);

	if (sbt != 0)
		sbt += sbinuptime();
	mtx_lock(&ws->lock);
	while (w.sw_state == SW_WAITING) {
		error = msleep_sbt(&w, &ws->lock, PWAIT | PCATCH, "msemwt",
		    sbt, 0, sbt != 0 ? C_ABSOLUTE : 0);
		if (w.sw_state != SW_WAITING)
			break;
		if (error == EWOULDBLOCK) {
			TAILQ_REMOVE(&ws->waiters, &w, sw_link);
			kr = KERN_OPERATION_TIMED_OUT;
			break;
		}
		if (error != 0) {
			TAILQ_REMOVE(&ws->waiters, &w, sw_link);
			kr = KERN_ABORTED;
			break;
		}
	}
	if (kr == KERN_ALREADY_WAITING)
		kr = sema_wait_result(w.sw_state);
	mtx_unlock(&ws->lock);
	return (kr);
}

/* A relative Mach timeout as sbintime_t; 0 means none. */
static sbintime_t
sema_timeout(unsigned int sec, clock_res_t nsec)
{

	if (sec >= (1U << 30))
		return (0);
	return ((sbintime_t)sec * SBT_1S + nstosbt(nsec));
}

/*
 * The trap-level wait: wait on wait_name, optionally signalling
 * signal_name, optionally with a relative timeout.  Used by the traps and
 * by Darwin's __semwait_signal (darwin.ko).
 */
kern_return_t
semaphore_wait_names(mach_port_name_t wait_name, mach_port_name_t signal_name,
    int flags, unsigned int sec, clock_res_t nsec)
{
	semaphore_t ws, ss = SEMAPHORE_NULL;
	mach_timespec_t wait_time;
	sbintime_t sbt = 0;
	boolean_t noblock = FALSE;
	kern_return_t kr;

	if (flags & SEMA_WAIT_TIMED) {
		wait_time.tv_sec = sec;
		wait_time.tv_nsec = nsec;
		if (BAD_TVALSPEC(&wait_time))	/* xnu's BAD_MACH_TIMESPEC */
			return (KERN_INVALID_VALUE);
		if (sec == 0 && nsec == 0)
			noblock = TRUE;
		else
			sbt = sema_timeout(sec, nsec);
	}
	if (flags & SEMA_WAIT_SIGNAL) {
		kr = port_name_to_semaphore(signal_name, &ss);
		if (kr != KERN_SUCCESS)
			return (kr);
	}
	kr = port_name_to_semaphore(wait_name, &ws);
	if (kr == KERN_SUCCESS) {
		kr = semaphore_wait_internal(ws, ss, sbt, noblock);
		semaphore_dereference(ws);
	}
	semaphore_dereference(ss);
	return (kr);
}

/*
 * Traps.  As NextBSD's other traps, the kern_return_t goes in td_retval[0]
 * (darwin.ko and the FreeBSD ABI both return it in x0).
 */
static int
sema_signal_trap(struct thread *td, mach_port_name_t name, int options)
{
	semaphore_t s;
	kern_return_t kr;

	kr = port_name_to_semaphore(name, &s);
	if (kr == KERN_SUCCESS) {
		kr = semaphore_signal_internal(s, NULL, options);
		semaphore_dereference(s);
		if (kr == KERN_NOT_WAITING)
			kr = KERN_SUCCESS;
	}
	td->td_retval[0] = kr;
	return (0);
}

/*
 * xnu's semaphore_signal_internal_trap(): signal by name, as
 * _bsdthread_terminate does for a joiner's semaphore (darwin.ko).
 */
kern_return_t semaphore_signal_internal_trap(mach_port_name_t name);

kern_return_t
semaphore_signal_internal_trap(mach_port_name_t name)
{
	semaphore_t s;
	kern_return_t kr;

	kr = port_name_to_semaphore(name, &s);
	if (kr == KERN_SUCCESS) {
		kr = semaphore_signal_internal(s, NULL,
		    SEMAPHORE_SIGNAL_PREPOST);
		semaphore_dereference(s);
		if (kr == KERN_NOT_WAITING)
			kr = KERN_SUCCESS;
	}
	return (kr);
}

int
sys_semaphore_signal_trap(struct thread *td,
    struct semaphore_signal_trap_args *uap)
{

	return (sema_signal_trap(td, uap->signal_name,
	    SEMAPHORE_SIGNAL_PREPOST));
}

int
sys_semaphore_signal_all_trap(struct thread *td,
    struct semaphore_signal_all_trap_args *uap)
{

	return (sema_signal_trap(td, uap->signal_name, SEMAPHORE_SIGNAL_ALL));
}

/*
 * MACH_PORT_NULL for the thread means any one waiter, without a post;
 * KERN_NOT_WAITING is returned as is (xnu).
 */
int
sys_semaphore_signal_thread_trap(struct thread *td,
    struct semaphore_signal_thread_trap_args *uap)
{
	struct thread *target = NULL;
	semaphore_t s;
	kern_return_t kr;

	if (uap->thread != MACH_PORT_NAME_NULL) {
		kr = port_name_to_td(uap->thread, &target);
		if (kr != KERN_SUCCESS)
			goto out;
	}
	kr = port_name_to_semaphore(uap->signal_name, &s);
	if (kr == KERN_SUCCESS) {
		kr = semaphore_signal_internal(s, target, SEMAPHORE_OPTION_NONE);
		semaphore_dereference(s);
	}
out:
	td->td_retval[0] = kr;
	return (0);
}

int
sys_semaphore_wait_trap(struct thread *td, struct semaphore_wait_trap_args *uap)
{

	td->td_retval[0] = semaphore_wait_names(uap->wait_name,
	    MACH_PORT_NAME_NULL, 0, 0, 0);
	return (0);
}

int
sys_semaphore_wait_signal_trap(struct thread *td,
    struct semaphore_wait_signal_trap_args *uap)
{

	td->td_retval[0] = semaphore_wait_names(uap->wait_name,
	    uap->signal_name, SEMA_WAIT_SIGNAL, 0, 0);
	return (0);
}

int
sys_semaphore_timedwait_trap(struct thread *td,
    struct semaphore_timedwait_trap_args *uap)
{

	td->td_retval[0] = semaphore_wait_names(uap->wait_name,
	    MACH_PORT_NAME_NULL, SEMA_WAIT_TIMED, uap->sec, uap->nsec);
	return (0);
}

int
sys_semaphore_timedwait_signal_trap(struct thread *td,
    struct semaphore_timedwait_signal_trap_args *uap)
{

	td->td_retval[0] = semaphore_wait_names(uap->wait_name,
	    uap->signal_name, SEMA_WAIT_SIGNAL | SEMA_WAIT_TIMED, uap->sec,
	    uap->nsec);
	return (0);
}
