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
 * Copyright 1991-1998 by Open Software Foundation, Inc. 
 *              All Rights Reserved 
 *  
 * Permission to use, copy, modify, and distribute this software and 
 * its documentation for any purpose and without fee is hereby granted, 
 * provided that the above copyright notice appears in all copies and 
 * that both the copyright notice and this permission notice appear in 
 * supporting documentation. 
 *  
 * OSF DISCLAIMS ALL WARRANTIES WITH REGARD TO THIS SOFTWARE 
 * INCLUDING ALL IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS 
 * FOR A PARTICULAR PURPOSE. 
 *  
 * IN NO EVENT SHALL OSF BE LIABLE FOR ANY SPECIAL, INDIRECT, OR 
 * CONSEQUENTIAL DAMAGES OR ANY DAMAGES WHATSOEVER RESULTING FROM 
 * LOSS OF USE, DATA OR PROFITS, WHETHER IN ACTION OF CONTRACT, 
 * NEGLIGENCE, OR OTHER TORTIOUS ACTION, ARISING OUT OF OR IN CONNECTION 
 * WITH THE USE OR PERFORMANCE OF THIS SOFTWARE. 
 */
/*
 * MkLinux
 */
/* CMU_HIST */
/*
 * Revision 2.5  91/05/14  16:35:47  mrt
 * 	Correcting copyright
 * 
 * Revision 2.4  91/02/05  17:23:15  mrt
 * 	Changed to new Mach copyright
 * 	[91/02/01  15:50:24  mrt]
 * 
 * Revision 2.3  90/11/05  14:29:47  rpd
 * 	Use new ips_reference and ips_release.
 * 	[90/10/29            rpd]
 * 
 * Revision 2.2  90/06/02  14:51:19  rpd
 * 	Created for new IPC.
 * 	[90/03/26  21:01:53  rpd]
 * 
 */
/* CMU_ENDHIST */
/* 
 * Mach Operating System
 * Copyright (c) 1991,1990,1989 Carnegie Mellon University
 * All Rights Reserved.
 * 
 * Permission to use, copy, modify and distribute this software and its
 * documentation is hereby granted, provided that both the copyright
 * notice and this permission notice appear in all copies of the
 * software, derivative works or modified versions, and any portions
 * thereof, and that both notices appear in supporting documentation.
 * 
 * CARNEGIE MELLON ALLOWS FREE USE OF THIS SOFTWARE IN ITS "AS IS"
 * CONDITION.  CARNEGIE MELLON DISCLAIMS ANY LIABILITY OF ANY KIND FOR
 * ANY DAMAGES WHATSOEVER RESULTING FROM THE USE OF THIS SOFTWARE.
 * 
 * Carnegie Mellon requests users of this software to return to
 * 
 *  Software Distribution Coordinator  or  Software.Distribution@CS.CMU.EDU
 *  School of Computer Science
 *  Carnegie Mellon University
 *  Pittsburgh PA 15213-3890
 * 
 * any improvements or extensions that they make and grant Carnegie Mellon
 * the rights to redistribute these changes.
 */
/*
 */
/*
 *	File:	ipc/ipc_pset.c
 *	Author:	Rich Draves
 *	Date:	1989
 *
 *	Functions to manipulate IPC port sets.
 */

#include <sys/cdefs.h>
#include <sys/types.h>
#include <sys/event.h>
#include <sys/kernel.h>
#include <sys/malloc.h>



#define MACH_INTERNAL
#include <sys/mach/port.h>
#include <sys/mach/kern_return.h>
#include <sys/mach/message.h>
#include <sys/mach/ipc/ipc_kmsg.h>
#include <sys/mach/ipc/ipc_mqueue.h>
#include <sys/mach/ipc/ipc_object.h>
#include <sys/mach/ipc/ipc_port.h>
#include <sys/mach/ipc/ipc_pset.h>
#include <sys/mach/ipc/ipc_right.h>
#include <sys/mach/ipc/ipc_space.h>
#include <sys/mach/ipc/ipc_print.h>

#include <sys/mach/thread.h>

static void
kn_sx_lock(void *arg)
{
	struct sx *lock = arg;

	_sx_xlock(lock, 0, __FILE__, __LINE__);
}

static void
kn_sx_unlock(void *arg)
{
	struct sx *lock = arg;

	sx_xunlock(lock);
}

static void
kn_sx_assert_lock(void *arg, int what)
{
	if (what == LA_LOCKED)
			sx_assert((struct sx *)arg, SX_LOCKED);
	else
			sx_assert((struct sx *)arg, SX_UNLOCKED);
}

void
io_validate(ipc_object_t io)
{
#if MACH_ASSERT
	ipc_port_t port;
	ipc_pset_t pset;

	if (io_otype(io) == IOT_PORT) {
		port = (ipc_port_t)io;
		MPASS(TAILQ_EMPTY(&port->ip_psets));
		assert(!ip_active(port));
	} else {
		pset = (ipc_pset_t)io;
		MPASS(TAILQ_EMPTY(&pset->ips_ports));
	}
#endif
}

static MALLOC_DEFINE(M_MACH_PSET_MEMBER, "mach pset member",
    "Mach port set memberships");

/*
 *	Routine:	ipc_pset_member_alloc / ipc_pset_member_free
 *	Purpose:
 *		A membership record (struct ipc_pset_member, ipc_pset.h).
 *	Conditions:
 *		Alloc: nothing locked (it may sleep), so callers make one
 *		before taking the space lock. Free: anything may be locked.
 */
struct ipc_pset_member *
ipc_pset_member_alloc(void)
{

	return (malloc(sizeof(struct ipc_pset_member), M_MACH_PSET_MEMBER,
	    M_WAITOK | M_ZERO));
}

void
ipc_pset_member_free(struct ipc_pset_member *member)
{

	free(member, M_MACH_PSET_MEMBER);
}

/* The port's membership record for pset, or NULL. The port is locked. */
static struct ipc_pset_member *
ipc_pset_find_member(ipc_pset_t pset, ipc_port_t port)
{
	struct ipc_pset_member *m;

	TAILQ_FOREACH(m, &port->ip_psets, ipm_port_link) {
		if (m->ipm_pset == pset)
			return (m);
	}
	return (NULL);
}

boolean_t
ipc_pset_member_of(ipc_pset_t pset, ipc_port_t port)
{

	return (ipc_pset_find_member(pset, port) != NULL);
}

/*
 *	Routine:	ipc_pset_alloc
 *	Purpose:
 *		Allocate a port set.
 *	Conditions:
 *		Nothing locked.  If successful, the port set is returned
 *		locked.  (The caller doesn't have a reference.)
 *	Returns:
 *		KERN_SUCCESS		The port set is allocated.
 *		KERN_INVALID_TASK	The space is dead.
 *		KERN_NO_SPACE		No room for an entry in the space.
 *		KERN_RESOURCE_SHORTAGE	Couldn't allocate memory.
 */

kern_return_t
ipc_pset_alloc(
	ipc_space_t	space,
	mach_port_name_t	*namep,
	ipc_pset_t	*psetp)
{
	ipc_pset_t pset;
	mach_port_name_t name;
	kern_return_t kr;

	kr = ipc_object_alloc(space, IOT_PORT_SET,
			      MACH_PORT_TYPE_PORT_SET,
			      &name, (ipc_object_t *) &pset);
	if (kr != KERN_SUCCESS)
		return kr;
	/* pset is locked */

	pset->ips_local_name = name;
	TAILQ_INIT(&pset->ips_ports);
	sx_init(&pset->ips_note_lock, "pset knote lock");
	knlist_init(&pset->ips_note, &pset->ips_note_lock,
				kn_sx_lock, kn_sx_unlock, kn_sx_assert_lock);
	thread_pool_init(&pset->ips_thread_pool);
	*namep = name;
	*psetp = pset;
	return KERN_SUCCESS;
}

/*
 *	Routine:	ipc_pset_alloc_name
 *	Purpose:
 *		Allocate a port set, with a specific name.
 *	Conditions:
 *		Nothing locked.  If successful, the port set is returned
 *		locked.  (The caller doesn't have a reference.)
 *	Returns:
 *		KERN_SUCCESS		The port set is allocated.
 *		KERN_INVALID_TASK	The space is dead.
 *		KERN_NAME_EXISTS	The name already denotes a right.
 *		KERN_RESOURCE_SHORTAGE	Couldn't allocate memory.
 */

kern_return_t
ipc_pset_alloc_name(
	ipc_space_t	space,
	mach_port_name_t	name,
	ipc_pset_t	*psetp)
{
	ipc_pset_t pset;
	kern_return_t kr;


	kr = ipc_object_alloc_name(space, IOT_PORT_SET,
				   MACH_PORT_TYPE_PORT_SET,
				   name, (ipc_object_t *) &pset);
	if (kr != KERN_SUCCESS)
		return kr;
	/* pset is locked */

	pset->ips_local_name = name;
	/*
	 * Same initialisation as ipc_pset_alloc(). This path used to set only
	 * ips_local_name and the thread pool, leaving ips_ports, ips_note and
	 * ips_note_lock as whatever the zone handed back.
	 *
	 * That is latent only for as long as nothing reaches a named port set
	 * through the knote path: filt_machportattach() calls knlist_add() on
	 * &pset->ips_note, and ipc_pset_signal() takes sx_slock() on
	 * &pset->ips_note_lock. Both would operate on uninitialised memory.
	 * ipc_pset_add() would likewise TAILQ_INSERT_TAIL onto a list head
	 * whose tqh_last is NULL.
	 *
	 * Reachable via mach_port_allocate_full() with a caller-supplied name.
	 */
	TAILQ_INIT(&pset->ips_ports);
	sx_init(&pset->ips_note_lock, "pset knote lock");
	knlist_init(&pset->ips_note, &pset->ips_note_lock,
				kn_sx_lock, kn_sx_unlock, kn_sx_assert_lock);
	thread_pool_init(&pset->ips_thread_pool);
	*psetp = pset;
	return KERN_SUCCESS;
}

/*
 *	Routine:	ipc_pset_add
 *	Purpose:
 *		Puts a port into a port set, with the membership record
 *		member. The port set gains a reference.
 *	Conditions:
 *		Both port and port set are locked and active.
 *		The port isn't in this set yet (it may be in others).
 *		The owner of the port set is also receiver for the port.
 */

static void
ipc_pset_add(
	ipc_pset_t	pset,
	ipc_port_t	port,
	struct ipc_pset_member *member)
{
	assert(ips_active(pset));
	assert(ip_active(port));
	MPASS(ipc_pset_find_member(pset, port) == NULL);

	member->ipm_port = port;
	member->ipm_pset = pset;
	TAILQ_INSERT_TAIL(&port->ip_psets, member, ipm_port_link);
	TAILQ_INSERT_TAIL(&pset->ips_ports, member, ipm_pset_link);
	ips_reference(pset);

	LAUNCHD_TRACE("ipc_pset_add port=%p -> pset=%p", port, pset);
}

/*
 *	Routine:	ipc_pset_remove
 *	Purpose:
 *		Removes a port from one port set it is in.
 *		The caller releases the set's reference afterwards
 *		(ips_release once the set is unlocked).
 *	Conditions:
 *		Both port and port set are locked.
 *	Returns:
 *		FALSE if the port wasn't in the set.
 */

boolean_t
ipc_pset_remove(
	ipc_pset_t	pset,
	ipc_port_t	port)
{
	struct ipc_pset_member *m;

	m = ipc_pset_find_member(pset, port);
	if (m == NULL)
		return (FALSE);
	TAILQ_REMOVE(&port->ip_psets, m, ipm_port_link);
	TAILQ_REMOVE(&pset->ips_ports, m, ipm_pset_link);
	ipc_pset_member_free(m);
	return (TRUE);
}

/*
 *	Routine:	ipc_pset_remove_all
 *	Purpose:
 *		Removes a port from every port set it is in except keep
 *		(xnu waitq_unlink_all_locked), releasing their references.
 *	Conditions:
 *		The port is locked; no set is.
 *	Returns:
 *		How many sets the port was removed from.
 */

int
ipc_pset_remove_all(
	ipc_port_t	port,
	ipc_pset_t	keep)
{
	struct ipc_pset_member *m, *next;
	ipc_pset_t pset;
	int removed = 0;

	/* only the port's lock holder changes ip_psets */
	TAILQ_FOREACH_SAFE(m, &port->ip_psets, ipm_port_link, next) {
		pset = m->ipm_pset;
		if (pset == keep)
			continue;
		ips_lock(pset);
		TAILQ_REMOVE(&port->ip_psets, m, ipm_port_link);
		TAILQ_REMOVE(&pset->ips_ports, m, ipm_pset_link);
		ips_unlock(pset);
		ipc_pset_member_free(m);
		ips_release(pset);
		removed++;
	}
	return (removed);
}

/*
 *	Routine:	ipc_pset_move
 *	Purpose:
 *		mach_port_move_member, as xnu: if nset is IPS_NULL,
 *		removes port from every port set it is in. Otherwise,
 *		adds port to nset (if it isn't there already) and removes
 *		it from every other set.
 *	Conditions:
 *		The space is read-locked; it is unlocked on return.
 *		member (a fresh record) is used or freed.
 *	Returns:
 *		KERN_SUCCESS		Moved the port.
 *		KERN_NOT_IN_SET		nset is null and port isn't in a set.
 */

kern_return_t
ipc_pset_move(
	ipc_space_t	space,
	ipc_port_t	port,
	ipc_pset_t	nset,
	struct ipc_pset_member *member)
{
	boolean_t knotify = FALSE;
	int removed;

	/*
	 * While we've got the space locked, it holds refs for the port
	 * and nset (because of the entries), and they are alive.
	 */
	ip_lock(port);
	assert(ip_active(port));

	if (nset != IPS_NULL) {
		ips_lock(nset);
		assert(ips_active(nset));
		is_read_unlock(space);
		if (!ipc_pset_member_of(nset, port)) {
			ipc_pset_add(nset, port, member);
			member = NULL;
			if (port->ip_msgcount != 0) {
				/* held across the signal, after the unlock */
				ips_reference(nset);
				knotify = TRUE;
			}
		}
		ips_unlock(nset);
	} else
		is_read_unlock(space);

	removed = ipc_pset_remove_all(port, nset);
	ip_unlock(port);

	if (member != NULL)
		ipc_pset_member_free(member);
	if (knotify) {
		ipc_pset_signal(nset);
		ips_release(nset);
	}
	return ((nset == IPS_NULL && removed == 0) ?
	    KERN_NOT_IN_SET : KERN_SUCCESS);
}

/*
 *	Routine:	ipc_pset_insert
 *	Purpose:
 *		mach_port_insert_member, as xnu: adds port to pset,
 *		leaving it in any other set it is in.
 *	Conditions:
 *		The space is read-locked; it is unlocked on return.
 *		member (a fresh record) is used or freed.
 *	Returns:
 *		KERN_SUCCESS		Added the port.
 *		KERN_ALREADY_IN_SET	The port was in pset already.
 */

kern_return_t
ipc_pset_insert(
	ipc_space_t	space,
	ipc_port_t	port,
	ipc_pset_t	pset,
	struct ipc_pset_member *member)
{
	kern_return_t kr = KERN_SUCCESS;
	boolean_t knotify = FALSE;

	ip_lock(port);
	assert(ip_active(port));
	ips_lock(pset);
	assert(ips_active(pset));
	is_read_unlock(space);

	if (ipc_pset_member_of(pset, port))
		kr = KERN_ALREADY_IN_SET;
	else {
		ipc_pset_add(pset, port, member);
		member = NULL;
		if (port->ip_msgcount != 0) {
			ips_reference(pset);
			knotify = TRUE;
		}
	}
	ips_unlock(pset);
	ip_unlock(port);

	if (member != NULL)
		ipc_pset_member_free(member);
	if (knotify) {
		ipc_pset_signal(pset);
		ips_release(pset);
	}
	return (kr);
}

/*
 *	Routine:	ipc_pset_extract
 *	Purpose:
 *		mach_port_extract_member, as xnu: removes port from
 *		pset only.
 *	Conditions:
 *		The space is read-locked; it is unlocked on return.
 *	Returns:
 *		KERN_SUCCESS		Removed the port.
 *		KERN_NOT_IN_SET		The port wasn't in pset.
 */

kern_return_t
ipc_pset_extract(
	ipc_space_t	space,
	ipc_port_t	port,
	ipc_pset_t	pset)
{
	boolean_t removed;

	ip_lock(port);
	ips_lock(pset);
	is_read_unlock(space);

	removed = ipc_pset_remove(pset, port);
	ips_unlock(pset);
	if (removed)
		ips_release(pset);
	ip_unlock(port);

	return (removed ? KERN_SUCCESS : KERN_NOT_IN_SET);
}



/*
 *	Routine:	ipc_pset_changed
 *	Purpose:
 *		Wake up receivers waiting on pset.
 *	Conditions:
 *		The pset is locked.
 */

static void
ipc_pset_changed(
	ipc_pset_t		pset,
	mach_msg_return_t	mr)
{
	ipc_thread_t th;

	while ((th = thread_pool_get_act((ipc_object_t)pset, 0)) != ITH_NULL) {
		th->ith_state = mr;
		thread_go(th);
	}
}

/*
 *	Routine:	ipc_pset_destroy
 *	Purpose:
 *		Destroys a port_set.
 *
 *		Doesn't remove members from the port set;
 *		that happens lazily.  As members are removed,
 *		their messages are removed from the queue.
 *	Conditions:
 *		The port_set is locked and alive.
 *		The caller has a reference, which is consumed.
 *		Afterwards, the port_set is unlocked and dead.
 */

void
ipc_pset_destroy(
	ipc_pset_t	pset)
{
	struct ipc_pset_member *m;
	ipc_port_t port;

	pset->ips_object.io_bits &= ~IO_BITS_ACTIVE;
	while ((m = TAILQ_FIRST(&pset->ips_ports)) != NULL) {
		port = m->ipm_port;
		if (ip_lock_try(port) == 0) {
			/*
			 * The order is port, then set: drop the set's lock
			 * to wait for the port's. Meanwhile the port can
			 * leave the set (its record freed) and could be
			 * freed itself, so hold a reference and look the
			 * membership up again.
			 */
			ip_reference(port);
			ips_unlock(pset);
			ip_lock(port);
			ips_lock(pset);
			m = ipc_pset_find_member(pset, port);
			if (m == NULL) {
				ip_unlock(port);
				ip_release(port);
				continue;
			}
			/* still a member, so still a receive right in a
			 * space: not the last reference */
			ip_release(port);
		}
		TAILQ_REMOVE(&port->ip_psets, m, ipm_port_link);
		TAILQ_REMOVE(&pset->ips_ports, m, ipm_pset_link);
		ipc_pset_member_free(m);
		ip_unlock(port);
		ips_release(pset);
	}
	ipc_pset_changed(pset, MACH_RCV_PORT_DIED);
	ips_unlock(pset);

	/*
	 * Tear down any kqueue knotes (native EVFILT_MACHPORT / filt_machport)
	 * watching this set BEFORE it is freed. ipc_pset_changed() above only
	 * wakes blocked receiver threads — it does not touch the knlist. Fire
	 * EV_EOF so watchers learn the set died, then clear + destroy the
	 * knlist so a later kqueue teardown (filt_machportdetach) never
	 * dereferences this freed pset. ips_note_lock is an sx (sleepable), so
	 * this runs only after the pset lock is dropped; we still hold a
	 * reference (released just below), so the pset is alive here. A no-op
	 * for the common empty-knlist case (pre-native, all-pipe-bridge usage).
	 */
	sx_xlock(&pset->ips_note_lock);
	KNOTE_LOCKED(&pset->ips_note, EV_EOF);
	knlist_clear(&pset->ips_note, 1 /* islocked */);
	sx_xunlock(&pset->ips_note_lock);
	knlist_destroy(&pset->ips_note);
	/*
	 * Matching half of the sx_init() in ipc_pset_alloc() /
	 * ipc_pset_alloc_name(). knlist_destroy() tears down the knote list
	 * but not the lock backing it; without this the sx is leaked on every
	 * port-set teardown (and, under WITNESS, its lock object stays
	 * registered).
	 *
	 * Safe only because ipc_pset_alloc_name() now initialises the lock
	 * too -- before that fix, named port sets reached here with an
	 * uninitialised sx.
	 */
	sx_destroy(&pset->ips_note_lock);

	ips_release(pset);	/* consume the ref our caller gave us */
}

/**
 *
 * KQ handling
 */
  
#include <sys/file.h>
#include <sys/selinfo.h>
#include <sys/eventvar.h>
#include <sys/lock.h>
#include <sys/mutex.h>
#include <sys/sx.h>
#include <sys/taskqueue.h>

void 	mach_knote_enqueue(struct knote *kn);

#define KQ_LOCK(kq) do {						\
	mtx_lock(&(kq)->kq_lock);					\
} while (0)
#define KQ_UNLOCK(kq) do {						\
	mtx_unlock(&(kq)->kq_lock);					\
} while (0)

/*
 * Activate the EVFILT_MACHPORT knotes on list, whose sx the caller holds,
 * shared -- or exclusive when recursed: the caller is then a kqueue scan
 * of this very list (kn_sx_lock()), and a message sent from inside its
 * receive (a notification generated by the copyout) came back here. The
 * one knote in KN_SCAN is then the one that scan is processing, and it is
 * left to the scan, which re-queues it itself or not.
 */
static void
mach_knlist_activate(struct knlist *list, int recursed)
{
	struct kqueue *kq, *kq_prev;
	struct knote *kn;

	kq = kq_prev = NULL;
	/*
	 * Activation is open-coded rather than done through knote(): knote()
	 * calls f_event, and filt_machport() performs the receive into
	 * current_thread()'s ith_* state -- here that is the SENDER's thread,
	 * so the message would be delivered into the wrong thread.
	 *
	 * What it must keep from knote() is the in-flux rule (kern_event.c:
	 * 2588): skip a knote that is in flux unless the flux is kqueue_scan()'s
	 * own (KN_SCAN). The non-KN_SCAN cases are the drop paths -- the
	 * kqueue_scan() EV_DROP/EV_ONESHOT arms, kqueue_register() EV_DELETE,
	 * kqueue_drain() -- which clear KN_QUEUED, unlock the kq and free the
	 * knote; enqueueing one there puts a soon-to-be-freed knote on kq_head
	 * (#166), and filt_machport() sets EV_ONESHOT itself. The only other
	 * one is the attach window, which re-runs f_event before leaving flux,
	 * so skipping loses no activation. The KN_SCAN exception is safe for
	 * the reason knote() gives: kqueue_scan() holds the knlist lock --
	 * ips_note_lock, exclusive via kn_sx_lock() -- across f_event, and we
	 * hold it shared, so the two cannot interleave.
	 *
	 * kn_in_flux() is static to kern_event.c; kn_influx is read directly,
	 * under the kq lock as event.h requires. kq_prev is updated when the
	 * lock is taken so a skipped knote still hands its kq lock on.
	 */
	SLIST_FOREACH(kn, &list->kl_list, kn_selnext) {
		kq = kn->kn_kq;
		if (kq != kq_prev) {
			if (kq_prev != NULL)
				KQ_UNLOCK(kq_prev);
			KQ_LOCK(kq);
			kq_prev = kq;
		}
		if (kn->kn_influx > 0 &&
		    ((kn->kn_status & KN_SCAN) == 0 || recursed))
			continue;
		kn->kn_status |= KN_ACTIVE;
		if ((kn->kn_status & (KN_QUEUED | KN_DISABLED)) == 0)
			mach_knote_enqueue(kn);
	}
	if (kq_prev != NULL)
		KQ_UNLOCK(kq_prev);
}

/* Activate list's knotes; lock is its sx. */
static void
mach_knlist_signal(struct knlist *list, struct sx *lock)
{

	if (sx_xlocked(lock)) {
		if (!KNLIST_EMPTY(list))
			mach_knlist_activate(list, 1);
		return;
	}
	sx_slock(lock);
	if (!KNLIST_EMPTY(list))
		mach_knlist_activate(list, 0);
	sx_sunlock(lock);
}

void
ipc_pset_signal(ipc_pset_t pset)
{

	/* Wake EVFILT_MACHPORT knotes registered on this pset. The module-era
	 * task#39 pipe-bridge wakeup that used to fire here was retired in
	 * #168 Stage 5 (#256) — delivery is the native filt_machport now. */
	mach_knlist_signal(&pset->ips_note, &pset->ips_note_lock);
}

/*
 * EVFILT_MACHPORT on a receive right, as xnu-7195 ipc_pset.c does it for a
 * port (filt_machportattach/-event/-touch/-process on the port's
 * imq_klist):
 *
 *  - a knote is on the port's ip_note list from attach to detach, holding
 *    a port reference, and remembers the space it was attached in;
 *  - a queued message activates the port's knotes (ipc_mqueue_deliver ->
 *    ipc_port_note_signal), as xnu's KNOTE on imq_klist;
 *  - f_event only looks: active while a message is queued, and EV_EOF
 *    once the receive right is no longer in that space (moved or
 *    destroyed; xnu's knote_vanish). It never receives, because FreeBSD
 *    calls f_event at registration too, where xnu calls f_touch;
 *  - the receive is done in f_touch(EVENT_PROCESS), which only
 *    kqueue_scan() calls, as xnu's f_process: with MACH_RCV_MSG into the
 *    buffer in the knote's ext[0]/ext[1], or, when ext[1] is 0, into the
 *    kevent_qos call's data_out buffer (with MACH_RCV_LARGE and
 *    MACH_RCV_LARGE_IDENTITY added); without MACH_RCV_MSG only the
 *    port's name and the first message's size are reported. The ext
 *    values the knote was registered with stay in the knote; the ones
 *    reported (buffer used, size) go to the returned event only.
 *
 * Differences from xnu (my choices): no turnstiles or message QoS, so the
 * event's ext[2] is 0; special reply ports can't be told apart here, so
 * they are not refused (xnu: ENOTSUP); if another receiver takes the
 * message between f_event's look and the receive, the event carries
 * MACH_RCV_TIMED_OUT (xnu would not deliver it); and a receive right that
 * leaves its space is reported a moment later, from a taskqueue, because
 * the knote lists' sx locks can't be taken where the right is cleared
 * (port and space locks held).
 *
 * A port's ip_note lock is one of a pool, chosen by its address: the zone
 * gives ports back without a destructor, so a lock per port could never
 * be destroyed.
 */
#define	IPC_PORT_NOTE_LOCKS	64
static struct sx ipc_port_note_locks[IPC_PORT_NOTE_LOCKS];

static struct sx *
ipc_port_note_lock(ipc_port_t port)
{

	return (&ipc_port_note_locks[((uintptr_t)port >> 8) %
	    IPC_PORT_NOTE_LOCKS]);
}

void
ipc_port_note_init(ipc_port_t port)
{

	knlist_init(&port->ip_note, ipc_port_note_lock(port), kn_sx_lock,
	    kn_sx_unlock, kn_sx_assert_lock);
	port->ip_nknotes = 0;
	port->ip_note_queued = 0;
}

void
ipc_port_note_signal(ipc_port_t port)
{

	mach_knlist_signal(&port->ip_note, ipc_port_note_lock(port));
}

static STAILQ_HEAD(, ipc_port) ipc_port_note_vanished =
    STAILQ_HEAD_INITIALIZER(ipc_port_note_vanished);
static struct mtx ipc_port_note_vanished_mtx;
static struct task ipc_port_note_vanish_task;

/* The port is locked; the activation happens from the taskqueue. */
void
ipc_port_note_vanish(ipc_port_t port)
{

	if (port->ip_nknotes == 0 || port->ip_note_queued)
		return;
	ip_reference(port);
	port->ip_note_queued = 1;
	mtx_lock(&ipc_port_note_vanished_mtx);
	STAILQ_INSERT_TAIL(&ipc_port_note_vanished, port, ip_note_link);
	mtx_unlock(&ipc_port_note_vanished_mtx);
	taskqueue_enqueue(taskqueue_thread, &ipc_port_note_vanish_task);
}

static void
ipc_port_note_vanish_run(void *arg __unused, int pending __unused)
{
	ipc_port_t port;

	for (;;) {
		mtx_lock(&ipc_port_note_vanished_mtx);
		port = STAILQ_FIRST(&ipc_port_note_vanished);
		if (port != NULL)
			STAILQ_REMOVE_HEAD(&ipc_port_note_vanished,
			    ip_note_link);
		mtx_unlock(&ipc_port_note_vanished_mtx);
		if (port == NULL)
			break;
		ip_lock(port);
		port->ip_note_queued = 0;
		ip_unlock(port);
		/* f_event finds the right gone and reports EV_EOF */
		ipc_port_note_signal(port);
		ip_release(port);
	}
}

static void
ipc_port_note_sysinit(void *arg __unused)
{
	int i;

	for (i = 0; i < IPC_PORT_NOTE_LOCKS; i++)
		sx_init(&ipc_port_note_locks[i], "port knote lock");
	mtx_init(&ipc_port_note_vanished_mtx, "port knote vanish", NULL,
	    MTX_DEF);
	TASK_INIT(&ipc_port_note_vanish_task, 0, ipc_port_note_vanish_run,
	    NULL);
}

static void
ipc_port_note_sysuninit(void *arg __unused)
{
	int i;

	taskqueue_drain(taskqueue_thread, &ipc_port_note_vanish_task);
	mtx_destroy(&ipc_port_note_vanished_mtx);
	for (i = 0; i < IPC_PORT_NOTE_LOCKS; i++)
		sx_destroy(&ipc_port_note_locks[i]);
}
SYSINIT(ipc_port_note, SI_SUB_KLD, SI_ORDER_FIRST, ipc_port_note_sysinit,
    NULL);
SYSUNINIT(ipc_port_note, SI_SUB_KLD, SI_ORDER_FIRST,
    ipc_port_note_sysuninit, NULL);


static int      filt_machportattach(struct knote *kn);
static void     filt_machportdetach(struct knote *kn);
static int      filt_machport(struct knote *kn, long hint);
static void     filt_machporttouch(struct knote *kn, struct kevent *kev,
		    u_long type);
struct filterops machport_filtops = {
	/*
	 * NOT an fd filter. The kevent ident is a Mach port-set NAME, resolved
	 * through the calling task's ipc_space (see filt_machportattach). With
	 * f_isfd = 1 the kqueue core called fget(kev.ident) before attach and
	 * held an fp reference for the knote's whole life -- which worked only
	 * because port names used to be file descriptors in this port. XNU
	 * resolves EVFILT_MACHPORT idents through ipc_space and its names are
	 * never fds; this is that shape, and since #152 names are not fds here
	 * either.
	 *
	 * Consequences of the flip, all handled below: the knote is stored in
	 * kq_knhash rather than kq_knlist[fd], knote_fdclose() no longer reaps
	 * it, and nothing else holds the port set alive -- so the knote takes
	 * its own reference in attach and drops it in detach.
	 *
	 * A knote whose set was destroyed lingers in kq_knhash until the next
	 * scan or kq close (stock knlist_clear() semantics). If the name is
	 * recycled for a new set and re-registered first, kqueue_register()
	 * finds that knote and takes the modify path, never calling f_attach;
	 * filt_machporttouch() re-homes it onto the new set (#169).
	 */
	.f_isfd = 0,
	.f_attach = filt_machportattach,
	.f_detach = filt_machportdetach,
	.f_event = filt_machport,
	.f_touch = filt_machporttouch,
};

/*
 * Lazy Mach-state init for the kqueue EVFILT_MACHPORT path (#252/#148, the
 * #250 panic fix). DispatchWorker (pthread-workqueue) threads can reach the
 * filt_machport* ops without ever issuing a guarded Mach trap, so
 * curproc->p_machdata (per-process task) may be NULL and/or the thread may
 * have no shuttle (mach_td_thread() == THREAD_NULL) — the per-thread Mach
 * eventhandlers are compiled out (mach_thread.c #if 0). current_space() and
 * current_thread() then NULL-deref: filt_machport's
 * "self->ith_msg_addr = kn->kn_ext[0]" with self == NULL writes to offset 0x70 of struct thread_shuttle — the observed
 * "page fault, write 0x70". Promote the caller to full Mach state using the
 * same battle-tested lazy helpers the syscall wrappers use
 * (mach_syscall_wire.c). Idempotent (no-op once state exists) and race-safe
 * (atomic_cmpset inside the helpers). Runs with NO IPC lock held, so it
 * cannot invert ips_lock/io_lock ordering. Returns 0 on success, ENOMEM if
 * state could not be allocated, or if curthread is in a Linux-ABI process,
 * which mach_thread_init_lazy() refuses (#269).
 */
extern int mach_task_init_lazy(struct proc *p);
extern int mach_thread_init_lazy(struct thread *td);

static int
filt_mach_state_init(void)
{
	struct proc   *p  = curproc;
	struct thread *td = curthread;

	if (p->p_machdata == NULL) {
		(void)mach_task_init_lazy(p);
		if (p->p_machdata == NULL)
			return (ENOMEM);
	}
	if (mach_td_thread(td) == THREAD_NULL) {
		(void)mach_thread_init_lazy(td);
		if (mach_td_thread(td) == THREAD_NULL)
			return (ENOMEM);
	}
	return (0);
}

/*
 * Resolve the knote's ident to a port set in current_space() and return it
 * referenced in *psetp. Shared by attach and by the re-home in
 * filt_machporttouch(). The caller owns the reference on success.
 */
static int
filt_machport_bind(struct knote *kn, ipc_pset_t *psetp)
{
	mach_port_name_t	name = (mach_port_name_t)kn->kn_kevent.ident;
	ipc_space_t			space = current_space();
	ipc_pset_t			pset = IPS_NULL;
	ipc_entry_t			entry;
	kern_return_t		kr;

	/* Seed IPS_NULL so translate takes (and we drop) io_lock. */
	kr = ipc_object_translate(space, name, MACH_PORT_RIGHT_PORT_SET,
							  (ipc_object_t *)&pset);

	if (kr != KERN_SUCCESS)
		return (kr == KERN_INVALID_NAME ? ENOENT : ENOTSUP);
	/*
	 * Hold a reference across knlist_add (#168 Stage 1b, the #250 UAF fix).
	 * ips_unlock drops the pset lock, but with no reference a concurrent
	 * mach_port_move_member / ipc_pset_signal can free + reallocate this
	 * pset; knlist_add would then write into freed memory via &pset->ips_note
	 * (observed as "page fault write 0x70" under launchd's concurrent
	 * DispatchWorker load). Take the ref under the lock, then revalidate that
	 * the name still maps to THIS pset after re-looking-up the entry — the
	 * entry could also have been reused. The former KASSERT(ie_object==pset)
	 * is now a real runtime check (it can legitimately race).
	 */
	ips_reference(pset);
	ips_unlock(pset);

	/*
	 * need the actual entry for knote. The second lookup holds the space
	 * lock like every other (#149); the pset lock is already dropped, so
	 * this is not a space-after-io inversion.
	 */
	is_read_lock(space);
	if (!space->is_active ||
	    (entry = ipc_entry_lookup(space, name)) == NULL ||
	    entry->ie_object != (ipc_object_t)pset) {
		is_read_unlock(space);
		ips_release(pset);
		return (ENOENT);
	}
	is_read_unlock(space);

	*psetp = pset;
	return (0);
}

/*
 * EVFILT_MACHPORT on a receive right: see the comment above
 * ipc_port_note_lock(). The knote's kn_hook is the port (a reference),
 * kn_ptr.p_v the space it was attached in (compared, never followed).
 */
static int
filt_machport_port_attach(struct knote *kn)
{
	mach_port_name_t name = (mach_port_name_t)kn->kn_kevent.ident;
	ipc_space_t space = current_space();
	ipc_port_t port = IP_NULL;
	kern_return_t kr;

	/* Seed IP_NULL so translate takes the port lock. */
	kr = ipc_object_translate(space, name, MACH_PORT_RIGHT_RECEIVE,
	    (ipc_object_t *)&port);
	if (kr != KERN_SUCCESS)
		return (kr == KERN_INVALID_NAME ? ENOENT : ENOTSUP);
	if (!ip_active(port)) {
		ip_unlock(port);
		return (ENOENT);
	}
	ip_reference(port);
	port->ip_nknotes++;
	ip_unlock(port);

	kn->kn_hook = port;
	kn->kn_ptr.p_v = space;
	knlist_add(&port->ip_note, kn, 0);
	return (0);
}

static void
filt_machport_port_detach(struct knote *kn)
{
	ipc_port_t port = (ipc_port_t)kn->kn_hook;

	if (kn->kn_knlist != NULL)
		knlist_remove(&port->ip_note, kn, 0);
	ip_lock(port);
	port->ip_nknotes--;
	ip_unlock(port);
	kn->kn_hook = NULL;
	ip_release(port);
}

static int
filt_machport_port_event(struct knote *kn, long hint)
{
	ipc_port_t port = (ipc_port_t)kn->kn_hook;
	int active;

	if (hint == EV_EOF || (kn->kn_flags & EV_EOF) != 0)
		goto eof;
	ip_lock(port);
	if (!ip_active(port) ||
	    port->ip_receiver_name == MACH_PORT_NAME_NULL ||
	    port->ip_receiver != (ipc_space_t)kn->kn_ptr.p_v) {
		ip_unlock(port);
		goto eof;
	}
	active = port->ip_msgcount > 0;
	ip_unlock(port);
	return (active);
eof:
	kn->kn_data = 0;
	kn->kn_flags |= (EV_EOF | EV_ONESHOT);
	return (1);
}

/* kqueue_scan(): the event to return, receiving as xnu's f_process. */
static void
filt_machport_port_process(struct knote *kn, struct kevent *kev)
{
	ipc_port_t port = (ipc_port_t)kn->kn_hook;
	thread_t self;
	mach_msg_option_t option;
	mach_vm_address_t addr;
	mach_msg_size_t size, rcv_size = 0;
	mach_msg_return_t mr;
	mach_vm_size_t used;
	boolean_t carved = FALSE;

	*kev = kn->kn_kevent;
	kev->ext[2] = 0;	/* no message QoS */
	kev->ext[3] = 0;
	if (kev->flags & EV_EOF)
		return;
	if (filt_mach_state_init() != 0) {
		kev->fflags = MACH_RCV_TIMED_OUT;
		return;
	}
	self = current_thread();

	option = kn->kn_sfflags & (MACH_RCV_MSG | MACH_RCV_LARGE |
	    MACH_RCV_LARGE_IDENTITY | MACH_RCV_TRAILER_MASK | MACH_RCV_VOUCHER);
	if (option & MACH_RCV_MSG) {
		addr = (mach_vm_address_t)kn->kn_ext[0];
		size = (mach_msg_size_t)kn->kn_ext[1];
		if (size == 0) {
			/* the kevent_qos call's data_out buffer */
			addr = self->ith_kev_data_out;
			size = (mach_msg_size_t)MIN(self->ith_kev_data_resid,
			    UINT32_MAX);
			option |= MACH_RCV_LARGE | MACH_RCV_LARGE_IDENTITY;
			carved = TRUE;
		}
	} else {
		/* only the port's name and the first message's size */
		option = MACH_RCV_LARGE;
		addr = 0;
		size = 0;
	}

	self->ith_msg_addr = addr;
	self->ith_msize = size;
	self->ith_option = option;
	self->ith_scatter_list_size = 0;
	self->ith_receiver_name = MACH_PORT_NAME_NULL;
	self->ith_kmsg = IKM_NULL;
	self->ith_object = (ipc_object_t)port;
	self->ith_state = MACH_RCV_IN_PROGRESS;

	ip_lock(port);
	if (!ip_active(port) ||
	    !ipc_mqueue_port_receive_now(port, option, size, self)) {
		ip_unlock(port);
		/* taken by another receiver since f_event looked */
		kev->fflags = MACH_RCV_TIMED_OUT;
		kev->data = 0;
		self->ith_object = NULL;
		return;
	}
	ip_unlock(port);

	if (self->ith_state == MACH_RCV_TOO_LARGE &&
	    self->ith_kmsg == IKM_NULL) {
		/* MACH_RCV_LARGE: the message stays queued */
		mr = MACH_RCV_TOO_LARGE;
	} else {
		if (self->ith_state == MACH_MSG_SUCCESS)
			rcv_size = ipc_kmsg_copyout_size(self->ith_kmsg,
			    current_map()) + REQUESTED_TRAILER_SIZE(option);
		mr = mach_msg_receive_results(self);
	}
	self->ith_object = NULL;

	if ((option & MACH_RCV_MSG) == 0) {
		kev->data = self->ith_receiver_name;
		return;
	}
	kev->fflags = mr;
	if (mr == MACH_RCV_TOO_LARGE) {
		kev->ext[1] = self->ith_msize;
		kev->data = (option & MACH_RCV_LARGE_IDENTITY) ?
		    self->ith_receiver_name : MACH_PORT_NAME_NULL;
	} else {
		kev->ext[1] = mr == MACH_MSG_SUCCESS ? rcv_size : 0;
		kev->data = MACH_PORT_NAME_NULL;
	}
	if (carved) {
		kev->ext[0] = addr;
		if (mr == MACH_MSG_SUCCESS) {
			/* the next message goes after this one, aligned */
			used = MIN(roundup2(rcv_size, 8),
			    self->ith_kev_data_resid);
			self->ith_kev_data_out += used;
			self->ith_kev_data_resid -= used;
		}
	}
}

static void
filt_machport_port_touch(struct knote *kn, struct kevent *kev, u_long type)
{

	switch (type) {
	case EVENT_REGISTER:
		/* as xnu's filt_machporttouch: new options and buffer */
		kn->kn_sfflags = kev->fflags;
		kn->kn_sdata = kev->data;
		kn->kn_ext[0] = kev->ext[0];
		kn->kn_ext[1] = kev->ext[1];
		break;
	case EVENT_PROCESS:
		filt_machport_port_process(kn, kev);
		break;
	default:
		panic("filt_machport_port_touch: invalid type (%lu)", type);
	}
}

/*
 * darwin.ko's kevent_qos: the call's data_out buffer, for the scan's
 * direct receives (xnu's kevent_ctx_s). 0 if it was set.
 */
int
mach_kevent_data_begin(mach_vm_address_t out, mach_vm_size_t size)
{
	thread_t self;

	if (size != 0 && filt_mach_state_init() != 0)
		return (ENOMEM);
	self = current_thread();
	if (self == THREAD_NULL)
		return (ENOMEM);
	self->ith_kev_data_out = out;
	self->ith_kev_data_resid = size;
	return (0);
}

/* After the call: what is left of the buffer. */
mach_vm_size_t
mach_kevent_data_end(void)
{
	thread_t self = current_thread();
	mach_vm_size_t resid;

	if (self == THREAD_NULL)
		return (0);
	resid = self->ith_kev_data_resid;
	self->ith_kev_data_out = 0;
	self->ith_kev_data_resid = 0;
	return (resid);
}

static inline int
filt_machport_is_port(struct knote *kn)
{

	return (kn->kn_hook != NULL &&
	    io_otype((ipc_object_t)kn->kn_hook) == IOT_PORT);
}

static int
filt_machportattach(struct knote *kn)
{
	ipc_pset_t			pset;
	int			err;

	err = filt_mach_state_init();
	if (err != 0)
		return (ENOTSUP);

	err = filt_machport_bind(kn, &pset);
	/* not a port set: a receive right, or nothing we know */
	if (err == ENOTSUP)
		return (filt_machport_port_attach(kn));
	if (err != 0)
		return (err);

	/*
	 * Hand the reference taken in filt_machport_bind() to the knote rather
	 * than dropping it.
	 *
	 * Before f_isfd = 0 this reference only had to cover knlist_add(): the
	 * fp reference kqueue held on our behalf kept the port set alive
	 * afterwards. Nothing holds it now, so releasing here would leave the
	 * knote pointing at a set that any concurrent teardown may free --
	 * reintroducing the #250 use-after-free, but across the knote's entire
	 * lifetime rather than one narrow window, and presenting as the same
	 * "page fault write 0x70".
	 *
	 * filt_machportdetach() drops it, on every path.
	 */
	kn->kn_hook = pset;
	knlist_add(&pset->ips_note, kn, 0);
	return (0);
}

extern void kdb_backtrace(void);

static void
filt_machportdetach(struct knote *kn)
{
	ipc_pset_t	pset;

	/*
	 * A native EVFILT_MACHPORT knote can outlive the port set it was
	 * registered on: ipc_pset_destroy() clears the knlist and stamps
	 * EV_EOF, but the knote itself is not reaped until the kq is scanned
	 * or closed. That is the normal teardown order, not an error. (If the
	 * name is re-registered first, filt_machporttouch() moves the knote
	 * and its reference to the new set, so kn_hook is always current.)
	 *
	 * Our reference (taken in attach) is what keeps the set's memory alive
	 * for exactly that window, so nothing here can touch freed memory --
	 * and it is why the release below must happen on every path.
	 */
	pset = (ipc_pset_t)kn->kn_hook;
	if (pset == NULL)
		return;
	if (filt_machport_is_port(kn)) {
		filt_machport_port_detach(kn);
		return;
	}

	/*
	 * Use the cached pointer, never a fresh lookup by name.
	 *
	 * f_detach can run on a thread whose current_space() is NOT the
	 * registering task's: kqueue_drain() runs in whichever process performs
	 * the last fdrop of the kq fd, which for a kq passed over SCM_RIGHTS is
	 * a different process entirely. Re-resolving the ident there would
	 * remove the knote from the wrong task's port set.
	 *
	 * If ipc_pset_destroy() already cleared us from the knlist
	 * (kn_knlist == NULL) the set is torn down but not freed -- our
	 * reference is what is still holding the memory -- so skip the remove
	 * and go straight to the release.
	 */
	if (kn->kn_knlist != NULL)
		knlist_remove(&pset->ips_note, kn, 0);

	kn->kn_hook = NULL;
	ips_release(pset);
}


/*
 * f_touch: needed only for EVENT_REGISTER on a knote whose port set is gone.
 *
 * A name can be reused, so after ipc_pset_destroy() the same (ident,
 * EVFILT_MACHPORT) can be EV_ADDed for a NEW set while the old knote still
 * sits in kq_knhash. Lowest-free fd recycling made that routine; since
 * #151/#152 a reused slot carries a new generation, so it takes an exact
 * name reuse: mach_port_allocate_name(), mach_port_rename(), or a
 * generation wrap.
 * kqueue_register() then takes the modify path (kern_event.c:1870-1905):
 * no f_attach, the knote stays bound to the dead set, the new set's
 * ips_note stays empty and its delivery is lost silently -- and the stale
 * EV_EOF|EV_ONESHOT is then reported for the ident just added (#169).
 *
 * kn_knlist == NULL is the "set destroyed" signal: knlist_clear() in
 * ipc_pset_destroy() is the only thing that detaches a live knote. In that
 * case re-resolve the name and, if it is a different active set, move the
 * knote and its reference there. Everything knlist_add() requires holds:
 * kqueue_register() has the knote in flux with KN_SCAN, the kq unlocked,
 * and kn_list_lock() locked nothing because kn_knlist was NULL. A
 * concurrent ipc_pset_signal() on the new set sees KN_SCAN and activates
 * the knote, as knote() would (#166). On any failure the knote is left as
 * it was, i.e. it fails closed exactly as before.
 *
 * With kn_knlist != NULL (libdispatch's EV_ADD/EV_ENABLE re-arm on a live
 * set) only the default runs; the knlist lock is held there.
 */
static void
filt_machporttouch(struct knote *kn, struct kevent *kev, u_long type)
{
	ipc_pset_t	old, pset;

	if (filt_machport_is_port(kn)) {
		filt_machport_port_touch(kn, kev, type);
		return;
	}

	switch (type) {
	case EVENT_REGISTER:
		/* kqueue_register()'s default, kern_event.c:1901-1902. */
		kn->kn_sfflags = kev->fflags;
		kn->kn_sdata = kev->data;

		old = (ipc_pset_t)kn->kn_hook;
		if (kn->kn_knlist != NULL || old == NULL)
			break;
		if (filt_mach_state_init() != 0)
			break;
		if (filt_machport_bind(kn, &pset) != 0)
			break;
		if (pset == old || !ips_active(pset)) {
			ips_release(pset);
			break;
		}
		/* Drop the dead set's EOF unless this kevent asked for one-shot. */
		kn->kn_flags &= ~EV_EOF;
		if ((kev->flags & (EV_ONESHOT | EV_FORCEONESHOT)) == 0)
			kn->kn_flags &= ~EV_ONESHOT;
		kn->kn_hook = pset;
		knlist_add(&pset->ips_note, kn, 0);
		ips_release(old);	/* attach's reference, now replaced */
		break;

	case EVENT_PROCESS:
		/* Exactly kqueue_scan()'s no-touch path, kern_event.c:2251-2266. */
		*kev = kn->kn_kevent;
		if (kn->kn_flags & EV_CLEAR) {
			kn->kn_data = 0;
			kn->kn_fflags = 0;
		}
		break;

	default:
		panic("filt_machporttouch: invalid type (%lu)", type);
	}
}


static int
filt_machport(struct knote *kn, long hint)
{

	mach_port_name_t        name = (mach_port_name_t)kn->kn_kevent.ident;
	/*
	 * cached is the port set this knote was attached to, and the value
	 * ipc_object_translate() is seeded with below. That seeding is
	 * load-bearing, not cosmetic: translate only takes io_lock when the
	 * caller did NOT pre-seed *objectp ("caller already holds locked
	 * reference"). io_lock is a non-recursive MTX_DEF, so seeding NULL here
	 * would take the lock in translate, skip the conditional unlock below,
	 * and then recurse on it further down -- "panic: recursed on
	 * non-recursive mutex".
	 */
	ipc_pset_t              cached = (ipc_pset_t)kn->kn_hook;
	ipc_pset_t              pset = cached;
	thread_t				self = current_thread();
	kern_return_t           kr;
	mach_msg_option_t	option;
	mach_msg_size_t		size;
	int			err;

	if (filt_machport_is_port(kn))
		return (filt_machport_port_event(kn, hint));

	if (hint == EV_EOF) {
		kn->kn_data = 0;
		kn->kn_flags |= (EV_EOF | EV_ONESHOT);
		return (1);
	} else if (hint == 0) {

		/*
		 * Lazily promote a worker thread with no Mach state (#252/#148):
		 * `self` was read above as current_thread() and is NULL for a
		 * DispatchWorker that never issued a guarded Mach trap; the
		 * self->ith_* writes below would then fault at 0x70. Init both task
		 * and thread state, then re-read self. On allocation failure degrade
		 * to a clean knote teardown (mirrors the translate-failure path).
		 */
		err = filt_mach_state_init();
		if (err != 0) {
			kn->kn_data = 0;
			kn->kn_flags |= (EV_EOF | EV_ONESHOT);
			return (1);
		}
		self = current_thread();	/* re-read: was NULL before lazy init */

		kr = ipc_object_translate(current_space(), name, MACH_PORT_RIGHT_PORT_SET,
								  (ipc_object_t *)&pset);
		if (kr != KERN_SUCCESS || !ips_active(pset)) {
			if (mach_debug_enable) {
				kdb_backtrace();
				printf("%s: filt_machport kr=%d ips_active=%d name=%d\n", curproc->p_comm, kr, !!ips_active(pset), name);
			}
			/*
			 * ipc_object_translate() takes io_lock ONLY when
			 * *objectp != object on entry, and it does not check
			 * io_active -- it returns KERN_SUCCESS for an inactive
			 * object. So when translate resolves a pset different
			 * from the cached one AND that pset is inactive, this
			 * arm is reached holding ips_lock, and returning here
			 * carried a non-recursive MTX_DEF mutex all the way back
			 * to userland.
			 *
			 * The path was effectively dead before #147: the seed
			 * used to be entry->ie_object, the same value translate
			 * was about to read, so *objectp != object was never
			 * true. #147 changed the seed to kn->kn_hook, a snapshot
			 * taken at attach time, which genuinely diverges -- a kq
			 * scanned in a different process than the registering
			 * task, or a reused port-set name.
			 */
			if (pset != cached)
				ips_unlock(pset);
			kn->kn_data = 0;
			kn->kn_flags |= (EV_EOF | EV_ONESHOT);
			return (1);
		}

		ips_reference(pset);

		if (pset != cached)
			ips_unlock(pset);

	} else
		panic("invalid hint %ld\n", hint);


	option = kn->kn_sfflags & (MACH_RCV_MSG|MACH_RCV_LARGE|MACH_RCV_LARGE_IDENTITY|
				   MACH_RCV_TRAILER_MASK|MACH_RCV_VOUCHER);

	if (option & MACH_RCV_MSG) {
		self->ith_msg_addr = (mach_vm_address_t) kn->kn_ext[0];
		size = (mach_msg_size_t)kn->kn_ext[1];
#ifdef DEBUG_KEVENT
		printf("%s:%d: filt_machport option: %d \n", curproc->p_comm, curproc->p_pid, option);
#endif
	} else {
		option = MACH_RCV_LARGE;
		self->ith_msg_addr = 0;
		size = 0;
	}

	self->ith_object = (ipc_object_t)pset;
	self->ith_msize = size;
	self->ith_option = option;
	self->ith_scatter_list_size = 0;
	self->ith_receiver_name = MACH_PORT_NAME_NULL;
	option |= MACH_RCV_TIMEOUT;
	self->ith_state = MACH_RCV_IN_PROGRESS;


	ips_lock(pset);
	kr = ipc_mqueue_pset_receive(MACH_PORT_TYPE_PORT_SET, option, size,
							0/* immediate timeout */, self);

	ips_unlock(pset);
	assert(kr == THREAD_NOT_WAITING);
	assert(self->ith_state != MACH_RCV_IN_PROGRESS);
	ips_release(pset);

	if (self->ith_state == MACH_RCV_TIMED_OUT) {
		return (0);
	}
	if ((option & MACH_RCV_MSG) != MACH_RCV_MSG) {
		assert(self->ith_state == MACH_RCV_TOO_LARGE);
		assert(self->ith_kmsg == IKM_NULL);
		kn->kn_data = self->ith_receiver_name;
#if defined(__LP64__) && defined(DEBUG_KEVENT)
		printf("%s:%d, receiver_name %ld\n", curproc->p_comm, curproc->p_pid, kn->kn_data);
#endif
		return (1);
	}

	assert(option & MACH_RCV_MSG);
	kn->kn_ext[1] = self->ith_msize;
	kn->kn_data = MACH_PORT_NAME_NULL;
#if defined(__LP64__) && defined(DEBUG_KEVENT)
	printf("%s:%d receive result size: %d to: %lx \n", curproc->p_comm, curproc->p_pid, self->ith_msize, self->ith_msg_addr);
#endif
	kn->kn_fflags = mach_msg_receive_results(self);

    if ((kn->kn_fflags == MACH_RCV_TOO_LARGE) &&
	    (option & MACH_RCV_LARGE_IDENTITY))
	    kn->kn_data = self->ith_receiver_name;

	return (1);
}

#if	MACH_KDB
#include <mach_kdb.h>

#include <ddb/db_output.h>

#define	printf	kdbprintf

int
ipc_list_count(
	struct ipc_kmsg *base)
{
	register int count = 0;

	if (base) {
		struct ipc_kmsg *kmsg = base;

		++count;
		while (kmsg && kmsg->ikm_next != base
			    && kmsg->ikm_next != IKM_BOGUS){
			kmsg = kmsg->ikm_next;
			++count;
		}
	}
	return(count);
}

/*
 *	Routine:	ipc_pset_print
 *	Purpose:
 *		Pretty-print a port set for kdb.
 */

void
ipc_pset_print(
	ipc_pset_t	pset)
{
	extern int indent;

	printf("pset 0x%x\n", pset);

	indent += 2;

	ipc_object_print(&pset->ips_object);
	iprintf("local_name = 0x%x\n", pset->ips_local_name);
	iprintf("%d kmsgs => 0x%x",
		ipc_list_count(pset->ips_messages.imq_messages.ikmq_base),
		pset->ips_messages.imq_messages.ikmq_base);
	printf(",rcvrs = 0x%x\n", pset->ips_messages.imq_threads.ithq_base);

	indent -=2;
}

#endif	/* MACH_KDB */
