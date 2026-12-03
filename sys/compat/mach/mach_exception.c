/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Mach exception delivery for darwin.ko's processes, and the kernel-client
 * RPC it rests on (both were declared in NextBSD's headers and never
 * written):
 *
 * - mach_msg_rpc_from_kernel: xnu osfmk/kern/ipc_mig.c kernel_mach_msg_rpc
 *   on this tree's primitives. The reply comes back on the thread's
 *   ith_rpc_reply port (in ipc_space_reply), received the way
 *   mach_msg_receive does after ipc_mqueue_copyin, without a name.
 * - mach_exception_triage: xnu osfmk/kern/exception.c exception_triage +
 *   exception_deliver. The thread's, then the task's, then the host's
 *   handler; KERN_SUCCESS, or the reply port dying (MACH_RCV_PORT_DIED),
 *   ends it. The messages are the KernelUser stubs generated from exc.defs
 *   and mach_exc.defs (exc_user.c, mach_exc_user.c).
 *
 * While it waits for a handler the thread blocks every signal it can (my
 * choice): mach.ko's waits are PCATCH, and a pending signal would end each
 * one at once. Exit, single threading and SIGKILL still end the wait, as
 * xnu's thread abort does; the exception then counts as not handled.
 */

#include <sys/cdefs.h>
#include <sys/types.h>
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/mutex.h>
#include <sys/proc.h>
#include <sys/rwlock.h>
#include <sys/signalvar.h>
#include <sys/syscallsubr.h>

#include <sys/mach/mach_types.h>
#include <sys/mach/kern_return.h>
#include <sys/mach/message.h>
#include <sys/mach/mig_errors.h>
#include <sys/mach/ipc_mig.h>
#include <sys/mach/ipc/ipc_kmsg.h>
#include <sys/mach/ipc/ipc_mqueue.h>
#include <sys/mach/ipc/ipc_object.h>
#include <sys/mach/ipc/ipc_port.h>
#include <sys/mach/ipc/ipc_space.h>
#include <sys/mach/ipc_kobject.h>
#include <sys/mach/ipc_tt.h>
#include <sys/mach/host.h>
#include <sys/mach/task.h>
#include <sys/mach/thread.h>
#include <sys/mach/exc_gen.h>
#include <sys/mach/mach_exc_gen.h>

int mach_task_init_lazy(struct proc *p);
int mach_thread_init_lazy(struct thread *td);

/* ---- kernel-client MIG support (xnu osfmk/kern/ipc_mig.c) ---- */

/* The kernel has no per-thread MIG reply port; the RPC supplies one. */
mach_port_t
mig_get_reply_port(void)
{

	return (MACH_PORT_NULL);
}

void
mig_dealloc_reply_port(mach_port_t reply_port __unused)
{
}

void
mig_put_reply_port(mach_port_t reply_port __unused)
{
}

/* A reply the stub rejected: release the rights in its header. */
void
mach_msg_destroy_from_kernel(mach_msg_header_t *msg)
{
	mach_msg_bits_t mbits = msg->msgh_bits;
	ipc_object_t object;

	object = (ipc_object_t)msg->msgh_remote_port;
	if (IO_VALID(object))
		ipc_object_destroy(object, MACH_MSGH_BITS_REMOTE(mbits));
	/* the local port (our reply port) was consumed by copyout_dest */
	if (mbits & MACH_MSGH_BITS_COMPLEX)
		printf("mach: complex reply to a kernel RPC (id %d) dropped\n",
		    msg->msgh_id);
}

static bool
mach_rpc_must_abort(struct thread *td)
{
	struct proc *p = td->td_proc;

	return ((p->p_flag & (P_WEXIT | P_SINGLE_EXIT)) != 0 ||
	    SIGISMEMBER(td->td_sigqueue.sq_signals, SIGKILL) ||
	    SIGISMEMBER(p->p_sigqueue.sq_signals, SIGKILL));
}

mach_msg_return_t
mach_msg_rpc_from_kernel_proper(mach_msg_header_t *msg,
    mach_msg_size_t send_size, mach_msg_size_t rcv_size)
{
	thread_t self = current_thread();
	struct thread *td = curthread;
	mach_port_seqno_t seqno;
	mach_msg_return_t mr;
	ipc_kmsg_t kmsg;
	ipc_port_t reply;

	if (self == THREAD_NULL)
		return (MACH_SEND_INVALID_DEST);
	mr = ipc_kmsg_get_from_kernel(msg, send_size, &kmsg);
	if (mr != MACH_MSG_SUCCESS)
		return (mr);
	reply = self->ith_rpc_reply;
	if (reply == IP_NULL) {
		reply = ipc_port_alloc_reply();
		if (reply == IP_NULL) {
			ipc_kmsg_free(kmsg);
			return (MACH_SEND_NO_BUFFER);
		}
		self->ith_rpc_reply = reply;
	}
	/* a send-once right for the reply */
	kmsg->ikm_header->msgh_local_port = (mach_port_t)reply;
	kmsg->ikm_header->msgh_bits |=
	    MACH_MSGH_BITS(0, MACH_MSG_TYPE_MAKE_SEND_ONCE);
	ipc_kmsg_copyin_from_kernel(kmsg);
	mr = ipc_mqueue_send(kmsg, MACH_MSG_OPTION_NONE, MACH_MSG_TIMEOUT_NONE);
	if (mr != MACH_MSG_SUCCESS) {
		ipc_kmsg_destroy(kmsg);
		return (mr);
	}

	for (;;) {
		/* as mach_msg_receive() after ipc_mqueue_copyin() */
		ipc_object_reference((ipc_object_t)reply);
		self->ith_option = MACH_MSG_OPTION_NONE;
		self->ith_scatter_list = MACH_MSG_BODY_NULL;
		self->ith_scatter_list_size = 0;
		self->ith_object = (ipc_object_t)reply;
		self->ith_kmsg = IKM_NULL;
		kmsg = IKM_NULL;
		mr = ipc_mqueue_receive(MACH_PORT_TYPE_RECEIVE,
		    MACH_MSG_OPTION_NONE, rcv_size + MAX_TRAILER_SIZE, 0,
		    &kmsg, &seqno, self);
		ipc_object_release((ipc_object_t)reply);
		if (mr == MACH_MSG_SUCCESS)
			break;
		if (mr != MACH_RCV_INTERRUPTED || mach_rpc_must_abort(td)) {
			/* xnu: a fresh reply port next time */
			ipc_port_dealloc_reply(reply);
			self->ith_rpc_reply = IP_NULL;
			return (mr);
		}
	}
	if (rcv_size < kmsg->ikm_header->msgh_size) {
		ipc_kmsg_destroy(kmsg);
		return (MACH_RCV_TOO_LARGE);
	}
	/* keep the reply's rights and memory: the stub takes them */
	ipc_kmsg_copyout_to_kernel(kmsg, ipc_space_reply);
	ipc_kmsg_put_to_kernel(msg, kmsg, kmsg->ikm_header->msgh_size);
	return (MACH_MSG_SUCCESS);
}

/* ---- exception delivery (xnu osfmk/kern/exception.c) ---- */

/* the largest state flavor this kernel sends (exc.defs' bound) */
#define	MACH_EXC_STATE_MAX	144

/*
 * One handler: the action for exception in excp[] (read under mtx).
 * xnu exception_deliver().
 */
static kern_return_t
mach_exception_deliver(struct thread *td, thread_t act, task_t task,
    int exception, int64_t codes[2], struct exception_action *excp,
    struct mtx *mtx)
{
	ipc_port_t exc_port, thread_port, task_port;
	exception_data_type_t small[2];
	mach_msg_type_number_t cnt, ocnt;
	natural_t *state;
	kern_return_t kr;
	int behavior, flavor, code64;

	mtx_lock(mtx);
	exc_port = excp[exception].port;
	if (!IP_VALID(exc_port) || !ip_active(exc_port)) {
		mtx_unlock(mtx);
		return (KERN_FAILURE);
	}
	exc_port = ipc_port_copy_send(exc_port);
	behavior = excp[exception].behavior;
	flavor = excp[exception].flavor;
	mtx_unlock(mtx);
	if (!IP_VALID(exc_port))
		return (KERN_FAILURE);

	code64 = behavior & MACH_EXCEPTION_CODES;
	behavior &= ~MACH_EXCEPTION_MASK;
	small[0] = (exception_data_type_t)codes[0];
	small[1] = (exception_data_type_t)codes[1];
	thread_port = task_port = IP_NULL;
	if (behavior != EXCEPTION_STATE) {
		task_reference(task);
		task_port = convert_task_to_port(task);
		thread_port = convert_thread_to_port(act);
	}
	state = NULL;
	if (behavior == EXCEPTION_STATE ||
	    behavior == EXCEPTION_STATE_IDENTITY) {
		state = malloc(MACH_EXC_STATE_MAX * sizeof(natural_t),
		    M_MACH_TMP, M_WAITOK | M_ZERO);
		cnt = MACH_EXC_STATE_MAX;
		kr = mach_state_io(td, flavor, state, &cnt, false);
		if (kr != KERN_SUCCESS)
			goto out;
	}

	switch (behavior) {
	case EXCEPTION_STATE:
		ocnt = MACH_EXC_STATE_MAX;
		if (code64)
			kr = mach_exception_raise_state((mach_port_t)exc_port,
			    exception, codes, 2, &flavor, state, cnt, state,
			    &ocnt);
		else
			kr = exception_raise_state((mach_port_t)exc_port,
			    exception, small, 2, &flavor, state, cnt, state,
			    &ocnt);
		if (kr == KERN_SUCCESS)
			kr = mach_state_io(td, flavor, state, &ocnt, true);
		break;
	case EXCEPTION_DEFAULT:
		if (code64)
			kr = mach_exception_raise((mach_port_t)exc_port,
			    (mach_port_t)thread_port, (mach_port_t)task_port,
			    exception, codes, 2);
		else
			kr = exception_raise((mach_port_t)exc_port,
			    (mach_port_t)thread_port, (mach_port_t)task_port,
			    exception, small, 2);
		break;
	case EXCEPTION_STATE_IDENTITY:
		ocnt = MACH_EXC_STATE_MAX;
		if (code64)
			kr = mach_exception_raise_state_identity(
			    (mach_port_t)exc_port, (mach_port_t)thread_port,
			    (mach_port_t)task_port, exception, codes, 2,
			    &flavor, state, cnt, state, &ocnt);
		else
			kr = exception_raise_state_identity(
			    (mach_port_t)exc_port, (mach_port_t)thread_port,
			    (mach_port_t)task_port, exception, small, 2,
			    &flavor, state, cnt, state, &ocnt);
		if (kr == KERN_SUCCESS)
			kr = mach_state_io(td, flavor, state, &ocnt, true);
		break;
	default:
		kr = KERN_FAILURE;
		break;
	}
out:
	free(state, M_MACH_TMP);
	/* the stubs copied these (COPY_SEND); ours go, as xnu's */
	if (IP_VALID(task_port))
		ipc_port_release_send(task_port);
	if (IP_VALID(thread_port))
		ipc_port_release_send(thread_port);
	ipc_port_release_send(exc_port);
	return (kr);
}

kern_return_t
mach_exception_triage(int exception, int64_t code, int64_t subcode)
{
	struct thread *td = curthread;
	sigset_t all, omask;
	int64_t codes[2];
	thread_t act;
	task_t task;
	kern_return_t kr;
	int i;

	if (exception <= 0 || exception >= EXC_TYPES_COUNT)
		return (KERN_FAILURE);
	if (mach_task_init_lazy(td->td_proc) != 0 ||
	    mach_thread_init_lazy(td) != 0)
		return (KERN_FAILURE);
	act = current_thread();
	task = current_task();
	if (act == THREAD_NULL || task == TASK_NULL)
		return (KERN_FAILURE);
	codes[0] = code;
	codes[1] = subcode;

	SIGFILLSET(all);
	kern_sigprocmask(td, SIG_SETMASK, &all, &omask, 0);
	kr = KERN_FAILURE;
	for (i = 0; i < 3; i++) {
		switch (i) {
		case 0:
			kr = mach_exception_deliver(td, act, task, exception,
			    codes, act->exc_actions, &act->ith_lock_data);
			break;
		case 1:
			kr = mach_exception_deliver(td, act, task, exception,
			    codes, task->exc_actions, &task->itk_lock_data);
			break;
		case 2:
			kr = mach_exception_deliver(td, act, task, exception,
			    codes, realhost.exc_actions, &realhost.lock);
			break;
		}
		if (kr == KERN_SUCCESS || kr == MACH_RCV_PORT_DIED)
			break;
		if (mach_rpc_must_abort(td))
			break;
	}
	kern_sigprocmask(td, SIG_SETMASK, &omask, NULL, 0);
	return (kr == MACH_RCV_PORT_DIED ? KERN_SUCCESS : kr);
}
