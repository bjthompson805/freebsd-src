/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * What darwin.ko (compat/darwin) asks of Mach: thread ports for the
 * threads it creates, the thread a port names, and the port and semaphore
 * operations libpthread's kernel calls make on a thread's behalf (xnu's
 * pthread_kern callbacks, libpthread/kern/kern_support.c).  Exported by
 * sys/modules/mach/Makefile; declared in compat/darwin/darwin.h.
 */

#include <sys/cdefs.h>
#include <sys/types.h>
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/mutex.h>
#include <sys/proc.h>
#include <sys/rwlock.h>

#include <sys/mach/mach_types.h>
#include <sys/mach/kern_return.h>
#include <sys/mach/ipc/ipc_port.h>
#include <sys/mach/ipc/ipc_space.h>
#include <sys/mach/ipc/ipc_object.h>
#include <sys/mach/ipc_kobject.h>
#include <sys/mach/task.h>
#include <sys/mach/thread.h>

int mach_task_init_lazy(struct proc *p);
int mach_thread_init_lazy(struct thread *td);
kern_return_t mach_port_deallocate(ipc_space_t space, mach_port_name_t name);

int mach_darwin_thread_port(struct thread *td, mach_port_name_t *namep);
int mach_darwin_port_to_thread(mach_port_name_t name, pid_t *pidp,
    lwpid_t *tidp);
kern_return_t mach_darwin_port_deallocate(mach_port_name_t name);

/* The current task, made if the process has none yet. */
static task_t
mach_darwin_task(void)
{

	mach_task_init_lazy(curproc);
	return (current_task());
}

/*
 * A send right to td's thread port, copied out into the current task's
 * space: xnu's convert_thread_to_port() + ipc_port_copyout_send(), as
 * _bsdthread_create does.  td is a thread of the current process, maybe
 * not yet running (it gets its Mach thread here).  0, ENOMEM, or EMFILE
 * when no name could be made (libpthread turns that into a crash report).
 */
int
mach_darwin_thread_port(struct thread *td, mach_port_name_t *namep)
{
	thread_t thread;
	ipc_port_t sright = IP_NULL;
	task_t task;

	*namep = MACH_PORT_NAME_NULL;
	if ((task = mach_darwin_task()) == TASK_NULL ||
	    task->itk_space == IS_NULL)
		return (ENOMEM);
	if (mach_thread_init_lazy(td) != 0 ||
	    (thread = mach_td_thread(td)) == THREAD_NULL)
		return (ENOMEM);
	act_lock(thread);
	if (thread->ith_self != IP_NULL)
		sright = ipc_port_make_send(thread->ith_self);
	act_unlock(thread);
	if (sright == IP_NULL)
		return (ENOMEM);
	*namep = ipc_port_copyout_send(sright, task->itk_space);
	return (MACH_PORT_NAME_VALID(*namep) ? 0 : EMFILE);
}

/*
 * The thread a send right in the current space names, as a process and
 * thread id (the struct thread is only safe to use through tdfind()).
 * ESRCH if the name isn't a live thread port.
 */
int
mach_darwin_port_to_thread(mach_port_name_t name, pid_t *pidp, lwpid_t *tidp)
{
	ipc_port_t port = IP_NULL;
	thread_t thread;
	task_t task;
	int error = ESRCH;

	if (!MACH_PORT_NAME_VALID(name) || (task = mach_darwin_task()) ==
	    TASK_NULL || task->itk_space == IS_NULL)
		return (ESRCH);
	if (ipc_port_translate_send(task->itk_space, name, &port) !=
	    KERN_SUCCESS)
		return (ESRCH);
	/* port locked */
	if (ip_active(port) && ip_kotype(port) == IKOT_ACT &&
	    port->ip_kobject != IKO_NULL) {
		thread = (thread_t)port->ip_kobject;
		if (thread->ith_td != NULL) {
			*tidp = thread->ith_td->td_tid;
			*pidp = thread->ith_td->td_proc->p_pid;
			error = 0;
		}
	}
	ip_unlock(port);
	return (error);
}

/* mach_port_deallocate() in the current space. */
kern_return_t
mach_darwin_port_deallocate(mach_port_name_t name)
{
	task_t task;

	if ((task = mach_darwin_task()) == TASK_NULL ||
	    task->itk_space == IS_NULL)
		return (KERN_INVALID_TASK);
	return (mach_port_deallocate(task->itk_space, name));
}
