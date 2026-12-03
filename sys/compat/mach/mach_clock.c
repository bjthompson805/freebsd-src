/*-
 * Copyright (c) 2014 Matthew Macy <mmacy@netxbsd.org>
 * Copyright (c) 2002-2003 The NetBSD Foundation, Inc.
 * All rights reserved.
 *
 * This code is derived from software contributed to The NetBSD Foundation
 * by Emmanuel Dreyfus
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE NETBSD FOUNDATION, INC. AND CONTRIBUTORS
 * ``AS IS'' AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
 * TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL THE FOUNDATION OR CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include <sys/cdefs.h>
__FBSDID("$FreeBSD$");

#include <sys/types.h>
#include <sys/param.h>
#include <sys/kernel.h>
#include <sys/systm.h>
#include <sys/signal.h>
#include <sys/proc.h>
#include <sys/time.h>

#include <sys/mach/mach_types.h>
#include <sys/mach/message.h>
#include <sys/mach/mach.h>
#include <sys/mach/ipc/ipc_mqueue.h>
#include <sys/mach/thread.h>

#include <sys/mach/clock_types.h>
#include <sys/mach/clock_server.h>
#include <sys/mach/host.h>
#include <sys/mach/ipc_kobject.h>
#include <sys/mach/ipc/ipc_port.h>

#if defined(__aarch64__)
#include <machine/armreg.h>
#endif

#define	CLOCK_NULL	((mach_clock_t)0)

#define timespecsub_netbsd(tsp, usp, vsp)                               \
        do {                                                            \
                (vsp)->tv_sec = (tsp)->tv_sec - (usp)->tv_sec;          \
                (vsp)->tv_nsec = (tsp)->tv_nsec - (usp)->tv_nsec;       \
                if ((vsp)->tv_nsec < 0) {                               \
                        (vsp)->tv_sec--;                                \
                        (vsp)->tv_nsec += 1000000000L;                  \
                }                                                       \
        } while (/* CONSTCOND */ 0)



kern_return_t
clock_sleep(mach_port_name_t clock_name, mach_sleep_type_t type, int sleep_sec, int sleep_nsec, mach_timespec_t *wakeup_time)
{
	struct timespec mts, cts, tts;
	mach_timespec_t mcts;
	int error;
	int ticks;
	thread_t thread;

	mts.tv_sec = sleep_sec;
	mts.tv_nsec = sleep_nsec;

	if (type == TIME_ABSOLUTE) {
		nanotime(&cts);
		timespecsub_netbsd(&mts, &cts, &tts);
	} else {
		tts.tv_sec = mts.tv_sec;
		tts.tv_nsec = mts.tv_nsec;
	}

	ticks = tts.tv_sec * hz;
	ticks += (tts.tv_nsec * hz) / 100000000L;

	if (ticks <= 0)
		return (EINVAL);

	thread = current_thread();
	thread->ith_block_lock_data = &curproc->p_mtx;
	thread->timeout = ticks;
	PROC_LOCK(curproc);
	thread_block();
	PROC_UNLOCK(curproc);

	if (wakeup_time != NULL) {
		nanotime(&cts);
		mcts.tv_sec = cts.tv_sec;
		mcts.tv_nsec = cts.tv_nsec;
		error = copyout(&mcts, wakeup_time, sizeof(mcts));
		if (error != 0)
			return (error);
	}

	return (0);
}

int
mach_timebase_info(mach_timebase_info_t infop)
{
	/* {
		syscallarg(mach_timebase_info_t) info;
	} */
	int error;
	struct mach_timebase_info info;

	/* XXX This is probably bus speed, fill it accurately */
	info.numer = 4000000000UL;
	info.denom = 75189611UL;

	if ((error = copyout(&info, (void *)infop,
	    sizeof(info))) != 0)
		return (error);

	return (0);
}

/*
 * Clock services, as xnu's osfmk/kern/clock_oldops.c and ipc_clock.c: two
 * clocks, SYSTEM_CLOCK (uptime in the units of mach_absolute_time) and
 * CALENDAR_CLOCK (time of day), each with a kernel service port.
 * Resolutions are xnu's (NSEC_PER_SEC / 100; no alarms on the calendar).
 * The control ports (host_get_clock_control) are not provided.
 */
struct clock {
	clock_id_t	cl_id;
	ipc_port_t	cl_service;
};

static struct clock mach_clocks[] = {
	[SYSTEM_CLOCK] =	{ .cl_id = SYSTEM_CLOCK },
	[CALENDAR_CLOCK] =	{ .cl_id = CALENDAR_CLOCK },
};
#define	MACH_NCLOCKS	nitems(mach_clocks)

static void
mach_clock_sysinit(void *arg __unused)
{
	u_int i;

	for (i = 0; i < MACH_NCLOCKS; i++) {
		mach_clocks[i].cl_service = ipc_port_alloc_kernel();
		if (mach_clocks[i].cl_service == IP_NULL)
			panic("mach_clock_sysinit: no port");
		ipc_kobject_set(mach_clocks[i].cl_service,
		    (ipc_kobject_t)&mach_clocks[i], IKOT_CLOCK);
	}
}
/* After the IPC zones (SI_SUB_KLD) and the host ports. */
SYSINIT(mach_clock, SI_SUB_INTRINSIC, SI_ORDER_ANY, mach_clock_sysinit, NULL);

static void
mach_clock_sysuninit(void *arg __unused)
{
	u_int i;

	for (i = 0; i < MACH_NCLOCKS; i++) {
		if (mach_clocks[i].cl_service == IP_NULL)
			continue;
		ipc_kobject_set(mach_clocks[i].cl_service, IKO_NULL, IKOT_NONE);
		ipc_port_dealloc_kernel(mach_clocks[i].cl_service);
		mach_clocks[i].cl_service = IP_NULL;
	}
}
SYSUNINIT(mach_clock, SI_SUB_INTRINSIC, SI_ORDER_ANY, mach_clock_sysuninit,
    NULL);

kern_return_t
host_get_clock_service(
	host_t host,
	clock_id_t clock_id,
	clock_serv_t *clock_serv
)
{

	if (host == HOST_NULL || clock_id < 0 || clock_id >= MACH_NCLOCKS) {
		*clock_serv = CLOCK_NULL;
		return (KERN_INVALID_ARGUMENT);
	}
	*clock_serv = &mach_clocks[clock_id];
	return (KERN_SUCCESS);
}

/* Clocks are static: no references.  A naked send right, or IP_NULL. */
ipc_port_t
convert_clock_to_port(mach_clock_t clock)
{

	if (clock == CLOCK_NULL || clock->cl_service == IP_NULL)
		return (IP_NULL);
	return (ipc_port_make_send(clock->cl_service));
}

ipc_port_t
convert_clock_ctrl_to_port(mach_clock_t clock)
{

	return (IP_NULL);
}

mach_clock_t
convert_port_to_clock(ipc_port_t port)
{
	mach_clock_t clock = CLOCK_NULL;

	if (IP_VALID(port)) {
		ip_lock(port);
		if (ip_active(port) && (ip_kotype(port) == IKOT_CLOCK ||
		    ip_kotype(port) == IKOT_CLOCK_CTRL))
			clock = (mach_clock_t)port->ip_kobject;
		ip_unlock(port);
	}
	return (clock);
}

/* Uptime on the mach_absolute_time() counter, in nanoseconds. */
static void
mach_clock_system_nanotime(mach_timespec_t *ts)
{
#if defined(__aarch64__)
	uint64_t cnt, freq;

	__asm __volatile("isb; mrs %0, cntvct_el0" : "=r" (cnt));
	freq = READ_SPECIALREG(cntfrq_el0);
	if (freq == 0)
		freq = 1000000000;
	ts->tv_sec = (unsigned int)(cnt / freq);
	ts->tv_nsec = (clock_res_t)((cnt % freq) * 1000000000 / freq);
#else
	struct timespec uts;

	nanouptime(&uts);
	ts->tv_sec = (unsigned int)uts.tv_sec;
	ts->tv_nsec = (clock_res_t)uts.tv_nsec;
#endif
}

/* cur_time is in the reply message (kernel memory). */
kern_return_t
clock_get_time(clock_serv_t clock_serv, mach_timespec_t *cur_time)
{
	struct timespec ts;

	if (clock_serv == CLOCK_NULL)
		return (KERN_INVALID_ARGUMENT);
	if (clock_serv->cl_id == SYSTEM_CLOCK) {
		mach_clock_system_nanotime(cur_time);
		return (KERN_SUCCESS);
	}
	nanotime(&ts);
	cur_time->tv_sec = (unsigned int)ts.tv_sec;
	cur_time->tv_nsec = (clock_res_t)ts.tv_nsec;
	return (KERN_SUCCESS);
}

kern_return_t
clock_get_attributes(
	clock_serv_t clock_serv,
	clock_flavor_t flavor,
	clock_attr_t clock_attr,
	mach_msg_type_number_t *clock_attrCnt
)
{

	if (clock_serv == CLOCK_NULL)
		return (KERN_INVALID_ARGUMENT);
	if (*clock_attrCnt != 1)
		return (KERN_FAILURE);
	switch (flavor) {
	case CLOCK_GET_TIME_RES:
		*(clock_res_t *)clock_attr = NSEC_PER_SEC / 100;
		break;
	case CLOCK_ALARM_CURRES:
	case CLOCK_ALARM_MINRES:
	case CLOCK_ALARM_MAXRES:
		*(clock_res_t *)clock_attr =
		    clock_serv->cl_id == SYSTEM_CLOCK ? NSEC_PER_SEC / 100 : 0;
		break;
	default:
		return (KERN_INVALID_VALUE);
	}
	return (KERN_SUCCESS);
}

int
clock_alarm(
	clock_serv_t clock_serv,
	alarm_type_t alarm_type,
	mach_timespec_t alarm_time,
	clock_reply_t alarm_port,
	mach_msg_type_name_t alarm_portPoly
)
UNSUPPORTED;	
