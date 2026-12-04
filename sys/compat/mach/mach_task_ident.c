/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Task identity tokens, as xnu-7195 osfmk/kern/task_ident.c: a send right
 * (an IKOT_TASK_ID_TOKEN kobject) that names a task by its process without
 * being one of its ports. task_create_identity_token (task MIG 3457) makes
 * one for a task; task_identity_token_get_task_port (3458) gives back a
 * port of the task it names, if that process still exists. securityd's
 * clients hand it one in their setup message, and securityd gets their
 * task port from it.
 *
 * The identity is the pid and the Mach task's unique ID (xnu's proc_ident:
 * pid, p_uniqueid, p_idversion). As xnu, the token holds a reference given
 * to its port's no-senders notification; the port is made with the first
 * send right.
 *
 * My choice: mach.ko has the task control and name ports only, not xnu's
 * read and inspect ports, so TASK_FLAVOR_READ and TASK_FLAVOR_INSPECT give
 * the control port (more than they ask for); TASK_FLAVOR_NAME gives the
 * name port. No MAC check (xnu's mac_task_check_task_id_token_get_task).
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/mutex.h>
#include <sys/proc.h>
#include <sys/sx.h>

#include <sys/mach/mach_types.h>
#include <sys/mach/kern_return.h>
#include <sys/mach/notify.h>
#include <sys/mach/ipc/ipc_port.h>
#include <sys/mach/ipc/ipc_object.h>
#include <sys/mach/ipc_kobject.h>
#include <sys/mach/ipc_tt.h>
#include <sys/mach/task.h>
#include <sys/mach/task_special_ports.h>
#include <sys/mach/thread.h>		/* current_task() */

static MALLOC_DEFINE(M_MACH_TIDT, "mach_task_id_token",
    "task identity tokens");

struct task_id_token {
	pid_t		pid;
	uint64_t	uniqueid;
	ipc_port_t	port;
	u_int		refs;
};

static struct sx tidt_port_lock;	/* making a token's port */

static void
tidt_reference(task_id_token_t token)
{

	if (token != TASK_ID_TOKEN_NULL)
		atomic_add_int(&token->refs, 1);
}

static void
tidt_release(task_id_token_t token)
{
	ipc_port_t port;

	if (token == TASK_ID_TOKEN_NULL)
		return;
	if (atomic_fetchadd_int(&token->refs, -1) != 1)
		return;
	port = token->port;
	if (IP_VALID(port)) {
		ipc_kobject_set(port, IKO_NULL, IKOT_NONE);
		ipc_port_dealloc_kernel(port);
	}
	free(token, M_MACH_TIDT);
}

/* MIG destructor */
void
task_id_token_release(task_id_token_t token)
{

	tidt_release(token);
}

/* No-senders on a token's port: the reference given to it goes. */
boolean_t	task_id_token_notify(mach_msg_header_t *msg);

boolean_t
task_id_token_notify(mach_msg_header_t *msg)
{
	ipc_port_t port = (ipc_port_t)msg->msgh_remote_port;
	task_id_token_t token;

	if (msg->msgh_id != MACH_NOTIFY_NO_SENDERS)
		return (FALSE);
	ip_lock(port);
	if (!ip_active(port) || ip_kotype(port) != IKOT_TASK_ID_TOKEN) {
		ip_unlock(port);
		return (TRUE);
	}
	token = (task_id_token_t)port->ip_kobject;
	ip_unlock(port);
	tidt_release(token);
	return (TRUE);
}

kern_return_t
task_create_identity_token(task_t task, task_id_token_t *tokenp)
{
	task_id_token_t token;
	struct proc *p;

	if (task == TASK_NULL || task == kernel_task)
		return (KERN_INVALID_ARGUMENT);
	token = malloc(sizeof(*token), M_MACH_TIDT, M_WAITOK | M_ZERO);
	task_lock(task);
	p = task->itk_p;
	if (p == NULL) {
		task_unlock(task);
		free(token, M_MACH_TIDT);
		return (KERN_INVALID_ARGUMENT);
	}
	token->pid = p->p_pid;
	token->uniqueid = task->itk_uniqueid;
	token->port = IP_NULL;
	token->refs = 1;	/* given to the no-senders notification */
	task_unlock(task);
	*tokenp = token;
	return (KERN_SUCCESS);
}

kern_return_t
task_identity_token_get_task_port(task_id_token_t token, task_flavor_t flavor,
    ipc_port_t *portp)
{
	struct proc *p;
	task_t task;
	kern_return_t kr;
	int which;

	if (token == TASK_ID_TOKEN_NULL)
		return (KERN_INVALID_ARGUMENT);
	switch (flavor) {
	case TASK_FLAVOR_NAME:
		which = TASK_NAME_PORT;
		break;
	case TASK_FLAVOR_INSPECT:
	case TASK_FLAVOR_READ:
	case TASK_FLAVOR_CONTROL:
		which = TASK_KERNEL_PORT;
		break;
	default:
		return (KERN_INVALID_ARGUMENT);
	}
	/* proc_find_ident: the same process, not a later one with its pid */
	if ((p = pfind(token->pid)) == NULL)
		return (KERN_INVALID_ARGUMENT);
	task = p->p_machdata != NULL ? mach_proc_task(p) : TASK_NULL;
	if (task == TASK_NULL || task->itk_uniqueid != token->uniqueid) {
		PROC_UNLOCK(p);
		return (KERN_INVALID_ARGUMENT);
	}
	task_reference(task);
	PROC_UNLOCK(p);
	kr = task_get_special_port(task, which, portp);
	task_deallocate(task);
	return (kr);
}

/* MIG intran: a reference, or TASK_ID_TOKEN_NULL */
task_id_token_t
convert_port_to_task_id_token(ipc_port_t port)
{
	task_id_token_t token = TASK_ID_TOKEN_NULL;

	if (IP_VALID(port)) {
		ip_lock(port);
		if (ip_active(port) && ip_kotype(port) == IKOT_TASK_ID_TOKEN) {
			token = (task_id_token_t)port->ip_kobject;
			tidt_reference(token);
		}
		ip_unlock(port);
	}
	return (token);
}

/*
 * MIG outtran: consumes the token reference, gives a naked send right. With
 * the port's first send right the reference goes to the no-senders
 * notification, as xnu's ipc_kobject_make_send_lazy_alloc_port.
 */
ipc_port_t
convert_task_id_token_to_port(task_id_token_t token)
{
	ipc_port_t port, notify, previous;

	if (token == TASK_ID_TOKEN_NULL)
		return (IP_NULL);
	sx_xlock(&tidt_port_lock);
	if (token->port == IP_NULL) {
		port = ipc_port_alloc_kernel();
		if (port == IP_NULL) {
			sx_xunlock(&tidt_port_lock);
			tidt_release(token);
			return (IP_NULL);
		}
		ipc_kobject_set(port, (ipc_kobject_t)token, IKOT_TASK_ID_TOKEN);
		token->port = port;
	}
	port = token->port;
	sx_xunlock(&tidt_port_lock);

	notify = ipc_port_make_sonce(port);
	ip_lock(port);
	port->ip_mscount++;
	port->ip_srights++;
	ip_reference(port);
	if (port->ip_srights == 1 && port->ip_nsrequest == IP_NULL) {
		ipc_port_nsrequest(port, port->ip_mscount, notify, &previous);
		/* port unlocked; the reference now belongs to the send rights */
	} else {
		ip_unlock(port);
		ipc_port_release_sonce(notify);
		tidt_release(token);
	}
	return (port);
}

/*
 * pid_for_task(t, pid), as xnu-7195 bsd/vm/vm_unix.c: the pid of the
 * process whose task t names (a task control or name port, xnu's
 * port_name_to_task_name), or -1 with KERN_FAILURE. The pid is copied out
 * either way; the kern_return_t is the trap's return value.
 */
int	mach_pid_for_task(struct thread *td, mach_port_name_t t, int *pidp);

int
mach_pid_for_task(struct thread *td, mach_port_name_t t, int *pidp)
{
	ipc_port_t port = IP_NULL;
	kern_return_t kr = KERN_FAILURE;
	task_t task;
	int pid = -1;

	if (td->td_proc->p_machdata != NULL && current_task() != TASK_NULL &&
	    MACH_PORT_NAME_VALID(t) &&
	    ipc_port_translate_send(current_task()->itk_space, t, &port) ==
	    KERN_SUCCESS) {
		/* port locked */
		if (ip_active(port) && (ip_kotype(port) == IKOT_TASK ||
		    ip_kotype(port) == IKOT_TASK_NAME)) {
			task = (task_t)port->ip_kobject;
			if (task != TASK_NULL && task->itk_p != NULL) {
				pid = task->itk_p->p_pid;
				kr = KERN_SUCCESS;
			}
		}
		ip_unlock(port);
	}
	(void)copyout(&pid, pidp, sizeof(pid));
	td->td_retval[0] = kr;
	return (0);
}

/* darwin.ko's trap -46: (t, pid) */
int	mach_darwin_pid_for_task(struct thread *td, void *argp);

int
mach_darwin_pid_for_task(struct thread *td, void *argp)
{
	register_t *a = argp;

	return (mach_pid_for_task(td, (mach_port_name_t)a[0], (int *)a[1]));
}

static void
tidt_sysinit(void *arg __unused)
{

	sx_init(&tidt_port_lock, "mach task id token port");
}

static void
tidt_sysuninit(void *arg __unused)
{

	sx_destroy(&tidt_port_lock);
}
SYSINIT(mach_task_ident, SI_SUB_KLD, SI_ORDER_FIRST, tidt_sysinit, NULL);
SYSUNINIT(mach_task_ident, SI_SUB_KLD, SI_ORDER_FIRST, tidt_sysuninit, NULL);
