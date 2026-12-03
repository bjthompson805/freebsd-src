/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Mach timer ports (compat/mach/mach_mk_timer.c), as xnu-7195
 * osfmk/kern/mk_timer.c. The trap functions take the Darwin trap's
 * registers (darwin.ko registers them for traps -91..-95).
 */
#ifndef _SYS_MACH_MK_TIMER_H_
#define _SYS_MACH_MK_TIMER_H_

#ifdef _KERNEL
struct ipc_port;
struct thread;

void	mk_timer_port_destroy(struct ipc_port *port);
int	mach_mk_timer_create(struct thread *td, void *argp);
int	mach_mk_timer_destroy(struct thread *td, void *argp);
int	mach_mk_timer_arm(struct thread *td, void *argp);
int	mach_mk_timer_cancel(struct thread *td, void *argp);
int	mach_mk_timer_arm_leeway(struct thread *td, void *argp);
void	mach_mk_timer_init(void);
void	mach_mk_timer_fini(void);
#endif

#endif /* !_SYS_MACH_MK_TIMER_H_ */
