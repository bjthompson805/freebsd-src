/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Mach timer ports (mk_timer), as xnu-7195 osfmk/kern/mk_timer.c, for the
 * Darwin traps -91..-95 (darwin.ko registers these functions directly).
 *
 * mk_timer_create gives the caller a receive right whose port is an
 * IKOT_TIMER kobject; the timer keeps a send right of its own. Arming it
 * sets a deadline in mach_absolute_time units (CNTVCT_EL0, what darwin.ko's
 * commpage gives userland); at the deadline the timer sends an
 * mk_timer_expire_msg_t (msgh_id 0) to its port. CFRunLoop waits for its
 * timers this way, on the port set of each mode.
 *
 * Differences from xnu, my choices:
 *  - Expiries run on a taskqueue thread of their own (timeout_task) where
 *    xnu uses a thread call; leeway and MK_TIMER_CRITICAL are accepted
 *    and not used.
 *  - That taskqueue has one thread, and the timer is freed by a task on it
 *    after the port dies: an expiry can't be running then, so cancelling
 *    the pending one is enough, and the port-destroy path never sleeps.
 *    xnu counts active thread calls instead.
 *  - The expire message is sent without blocking (MACH_SEND_TIMEOUT 0): a
 *    port at its queue limit drops it. xnu sends through a preallocated
 *    kmsg, which has the same effect when the previous expiry is still
 *    queued.
 */

#include <sys/cdefs.h>
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/mutex.h>
#include <sys/proc.h>
#include <sys/taskqueue.h>

#include <machine/armreg.h>

#include <sys/mach/mach_types.h>
#include <sys/mach/kern_return.h>
#include <sys/mach/message.h>
#include <sys/mach/ipc/ipc_kmsg.h>
#include <sys/mach/ipc/ipc_mqueue.h>
#include <sys/mach/ipc/ipc_port.h>
#include <sys/mach/ipc/ipc_space.h>
#include <sys/mach/ipc_kobject.h>
#include <sys/mach/mach_port_server.h>
#include <sys/mach/mk_timer.h>
#include <sys/mach/task.h>
#include <sys/mach/thread.h>

static MALLOC_DEFINE(M_MACH_MK_TIMER, "mach mk_timer", "Mach timer ports");

struct mk_timer {
	struct mtx		lock;
	struct timeout_task	expire;		/* at the deadline */
	struct task		release;	/* after the port died */
	ipc_port_t		port;		/* the timer's send right */
	uint64_t		deadline;	/* mach_absolute_time units */
	bool			is_armed;
	bool			is_dead;
};

/* xnu <mach/mk_timer.h>, #pragma pack(4) */
struct mk_timer_expire_msg {
	mach_msg_header_t	header;
	uint64_t		unused[3];
} __packed __aligned(4);

static struct taskqueue *mk_timer_tq;

static uint64_t
mk_timer_now(void)
{

	return (READ_SPECIALREG(cntvct_el0));
}

/* From now to the deadline, as an sbintime_t (0 when it has passed). */
static sbintime_t
mk_timer_delay(uint64_t deadline)
{
	uint64_t now, d, freq;

	now = mk_timer_now();
	if (deadline <= now)
		return (0);
	d = deadline - now;
	freq = READ_SPECIALREG(cntfrq_el0);
	if (d / freq >= INT32_MAX)
		return (SBT_MAX);
	return ((sbintime_t)(d / freq) * SBT_1S +
	    (sbintime_t)((d % freq) * SBT_1S / freq));
}

/* Sends the expire message to port, as xnu's mk_timer_expire. */
static void
mk_timer_send(ipc_port_t port)
{
	struct mk_timer_expire_msg msg;
	ipc_kmsg_t kmsg;
	mach_msg_return_t mr;

	memset(&msg, 0, sizeof(msg));
	msg.header.msgh_bits = MACH_MSGH_BITS(MACH_MSG_TYPE_COPY_SEND, 0);
	msg.header.msgh_size = sizeof(msg);
	msg.header.msgh_remote_port = (mach_port_t)port;
	msg.header.msgh_local_port = MACH_PORT_NULL;
	msg.header.msgh_id = 0;
	if (ipc_kmsg_get_from_kernel(&msg.header, sizeof(msg), &kmsg) !=
	    MACH_MSG_SUCCESS)
		return;
	ipc_kmsg_copyin_from_kernel(kmsg);
	/* no Mach thread here: never block, no importance */
	mr = ipc_mqueue_send(kmsg, MACH_SEND_TIMEOUT | MACH_SEND_NOIMPORTANCE,
	    0);
	if (mr != MACH_MSG_SUCCESS) {
		/*
		 * Dropped (queue full). Not ipc_kmsg_destroy(): its delayed
		 * queue would give this taskqueue thread a Mach shuttle, and
		 * mach.ko then refuses to unload. Freed directly, which is
		 * safe: the message carries only the remote send right, and
		 * the timer still holds one, so releasing it sends no
		 * notification and destroys no further messages.
		 */
		ipc_kmsg_clean(kmsg);
		ipc_kmsg_free(kmsg);
	}
}

static void
mk_timer_expire(void *arg, int pending __unused)
{
	struct mk_timer *timer = arg;

	mtx_lock(&timer->lock);
	while (timer->is_armed && !timer->is_dead) {
		if (mk_timer_now() < timer->deadline) {
			/* armed again, for later, after this run was queued */
			taskqueue_enqueue_timeout_sbt(mk_timer_tq,
			    &timer->expire, mk_timer_delay(timer->deadline),
			    0, 0);
			break;
		}
		timer->is_armed = false;
		mtx_unlock(&timer->lock);
		mk_timer_send(timer->port);
		mtx_lock(&timer->lock);
	}
	mtx_unlock(&timer->lock);
}

/* After the port died: no expiry can run now (one thread), so free. */
static void
mk_timer_release(void *arg, int pending __unused)
{
	struct mk_timer *timer = arg;

	taskqueue_cancel_timeout(mk_timer_tq, &timer->expire, NULL);
	ipc_port_release_send(timer->port);
	mtx_destroy(&timer->lock);
	free(timer, M_MACH_MK_TIMER);
}

/*
 * The timer port's receive right is gone (ipc_kobject_destroy, port
 * unlocked), as xnu's mk_timer_port_destroy.
 */
void
mk_timer_port_destroy(ipc_port_t port)
{
	struct mk_timer *timer = NULL;

	ip_lock(port);
	if (ip_kotype(port) == IKOT_TIMER) {
		timer = (struct mk_timer *)port->ip_kobject;
		port->ip_bits = (port->ip_bits & ~IO_BITS_KOTYPE) | IKOT_NONE;
		port->ip_kobject = 0;
	}
	ip_unlock(port);
	if (timer == NULL)
		return;
	mtx_lock(&timer->lock);
	timer->is_armed = false;
	timer->is_dead = true;
	mtx_unlock(&timer->lock);
	taskqueue_enqueue(mk_timer_tq, &timer->release);
}

/* The timer behind a receive right name, locked; else a kern_return_t. */
static kern_return_t
mk_timer_lookup(mach_port_name_t name, struct mk_timer **timerp)
{
	ipc_space_t space = current_task()->itk_space;
	/* NULL: ipc_object_translate locks only an object not passed in */
	ipc_port_t port = IP_NULL;
	kern_return_t kr;

	kr = ipc_port_translate_receive(space, name, &port);
	if (kr != KERN_SUCCESS)
		return (kr);
	if (ip_kotype(port) != IKOT_TIMER) {
		ip_unlock(port);
		return (KERN_INVALID_ARGUMENT);
	}
	*timerp = (struct mk_timer *)port->ip_kobject;
	mtx_lock(&(*timerp)->lock);
	ip_unlock(port);
	return (KERN_SUCCESS);
}

/* mk_timer_create_trap(): the receive right's name, MACH_PORT_NULL on failure */
int
mach_mk_timer_create(struct thread *td, void *argp __unused)
{
	ipc_space_t space = current_task()->itk_space;
	struct mk_timer *timer;
	mach_port_name_t name;
	ipc_port_t port;

	td->td_retval[0] = 0;		/* MACH_PORT_NULL */
	timer = malloc(sizeof(*timer), M_MACH_MK_TIMER, M_WAITOK | M_ZERO);
	mtx_init(&timer->lock, "mk_timer", NULL, MTX_DEF);
	TIMEOUT_TASK_INIT(mk_timer_tq, &timer->expire, 0, mk_timer_expire,
	    timer);
	TASK_INIT(&timer->release, 0, mk_timer_release, timer);

	if (ipc_port_alloc(space, &name, &port) != KERN_SUCCESS) {
		mtx_destroy(&timer->lock);
		free(timer, M_MACH_MK_TIMER);
		return (0);
	}
	/* port locked, receive right in the caller's space */
	port->ip_bits = (port->ip_bits & ~IO_BITS_KOTYPE) | IKOT_TIMER;
	port->ip_kobject = (ipc_kobject_t)(uintptr_t)timer;
	/* a (naked) send right for the timer to keep */
	port->ip_mscount++;
	port->ip_srights++;
	ip_reference(port);
	timer->port = port;
	ip_unlock(port);

	td->td_retval[0] = name;
	return (0);
}

/* mk_timer_destroy_trap(name): the receive right goes, as xnu */
int
mach_mk_timer_destroy(struct thread *td, void *argp)
{
	register_t *a = argp;
	mach_port_name_t name = (mach_port_name_t)a[0];
	struct mk_timer *timer;
	kern_return_t kr;

	kr = mk_timer_lookup(name, &timer);
	if (kr == KERN_SUCCESS) {
		mtx_unlock(&timer->lock);
		kr = mach_port_destroy(current_task()->itk_space, name);
	}
	td->td_retval[0] = kr;
	return (0);
}

static kern_return_t
mk_timer_arm(mach_port_name_t name, uint64_t expire_time)
{
	struct mk_timer *timer;
	kern_return_t kr;

	kr = mk_timer_lookup(name, &timer);
	if (kr != KERN_SUCCESS)
		return (kr);
	if (!timer->is_dead) {
		timer->is_armed = true;
		timer->deadline = expire_time;
		taskqueue_enqueue_timeout_sbt(mk_timer_tq, &timer->expire,
		    mk_timer_delay(expire_time), 0, 0);
	}
	mtx_unlock(&timer->lock);
	return (KERN_SUCCESS);
}

/* mk_timer_arm_trap(name, expire_time) */
int
mach_mk_timer_arm(struct thread *td, void *argp)
{
	register_t *a = argp;

	td->td_retval[0] = mk_timer_arm((mach_port_name_t)a[0],
	    (uint64_t)a[1]);
	return (0);
}

/* mk_timer_arm_leeway_trap(name, flags, expire_time, leeway) */
int
mach_mk_timer_arm_leeway(struct thread *td, void *argp)
{
	register_t *a = argp;

	td->td_retval[0] = mk_timer_arm((mach_port_name_t)a[0],
	    (uint64_t)a[2]);
	return (0);
}

/*
 * mk_timer_cancel_trap(name, result_time): disarms it; the deadline it had
 * (0 if it wasn't armed) goes to result_time when that isn't 0, and a failed
 * copyout is KERN_FAILURE, as xnu.
 */
int
mach_mk_timer_cancel(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct mk_timer *timer;
	uint64_t armed_time = 0;
	kern_return_t kr;

	kr = mk_timer_lookup((mach_port_name_t)a[0], &timer);
	if (kr == KERN_SUCCESS) {
		if (timer->is_armed) {
			armed_time = timer->deadline;
			timer->is_armed = false;
			taskqueue_cancel_timeout(mk_timer_tq, &timer->expire,
			    NULL);
		}
		mtx_unlock(&timer->lock);
		if (a[1] != 0 && copyout(&armed_time, (void *)a[1],
		    sizeof(armed_time)) != 0)
			kr = KERN_FAILURE;
	}
	td->td_retval[0] = kr;
	return (0);
}

void
mach_mk_timer_init(void)
{

	mk_timer_tq = taskqueue_create("mk_timer", M_WAITOK,
	    taskqueue_thread_enqueue, &mk_timer_tq);
	taskqueue_start_threads(&mk_timer_tq, 1, PWAIT, "mk_timer");
}

void
mach_mk_timer_fini(void)
{

	/*
	 * Every timer port died with its process: run their releases (which
	 * cancel any armed expiry; taskqueue_free wants none) first.
	 */
	taskqueue_drain_all(mk_timer_tq);
	taskqueue_free(mk_timer_tq);
	mk_timer_tq = NULL;
}
