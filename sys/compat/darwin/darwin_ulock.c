/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Darwin's ulock_wait/ulock_wait2/ulock_wake (515, 544, 516), the waits
 * under os_unfair_lock, pthread_join and libdispatch, as xnu's
 * bsd/kern/sys_ulock.c:
 *  - a wait queue per lock address (per process), or per memory object
 *    and offset for the _SHARED operations;
 *  - wait blocks only while the word at addr still holds value (read with
 *    the queue locked, so a wake can't be lost); it returns the number of
 *    waiters left, ETIMEDOUT, EINTR, EFAULT, EDOM (another operation is
 *    queued on the address), or for UL_UNFAIR_LOCK EOWNERDEAD (value names
 *    no other thread of this task); ULF_NO_ERRNO returns -errno instead;
 *  - for UL_UNFAIR_LOCK the queue remembers the owner (the thread whose
 *    port name is in the lock word), only the owner's wake counts unless
 *    ULF_WAKE_ALLOW_NON_OWNER, and the thread woken becomes the owner;
 *  - wake wakes one waiter (the highest priority), all (ULF_WAKE_ALL) or
 *    a given thread (ULF_WAKE_THREAD, EALREADY if it isn't waiting);
 *    ENOENT if nobody waits.
 * Not here: priority inheritance (xnu's turnstile pushes the waiters'
 * priority onto the owner), the adaptive spin (an optimisation), and the
 * pthread cancellation point (ULF_WAIT_CANCEL_POINT; no cancellation yet).
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/proc.h>
#include <sys/queue.h>
#include <sys/sx.h>
#include <sys/time.h>

#include <vm/vm.h>
#include <vm/vm_param.h>
#include <vm/pmap.h>
#include <vm/vm_map.h>
#include <vm/vm_object.h>

#include <compat/darwin/darwin.h>

/* bsd/sys/ulock.h */
#define	UL_COMPARE_AND_WAIT		1
#define	UL_UNFAIR_LOCK			2
#define	UL_COMPARE_AND_WAIT_SHARED	3
#define	UL_UNFAIR_LOCK64_SHARED		4
#define	UL_COMPARE_AND_WAIT64		5
#define	UL_COMPARE_AND_WAIT64_SHARED	6
#define	ULF_WAKE_ALL			0x00000100
#define	ULF_WAKE_THREAD			0x00000200
#define	ULF_WAKE_ALLOW_NON_OWNER	0x00000400
#define	ULF_WAIT_WORKQ_DATA_CONTENTION	0x00010000
#define	ULF_WAIT_CANCEL_POINT		0x00020000
#define	ULF_WAIT_ADAPTIVE_SPIN		0x00040000
#define	ULF_NO_ERRNO			0x01000000
#define	UL_OPCODE_MASK			0x000000FF
#define	UL_FLAGS_MASK			0xFFFFFF00
#define	ULF_WAIT_MASK	(ULF_NO_ERRNO | ULF_WAIT_WORKQ_DATA_CONTENTION | \
	ULF_WAIT_CANCEL_POINT | ULF_WAIT_ADAPTIVE_SPIN)
#define	ULF_WAKE_MASK	(ULF_NO_ERRNO | ULF_WAKE_ALL | ULF_WAKE_THREAD | \
	ULF_WAKE_ALLOW_NON_OWNER)

#define	D_MACH_PORT_DEAD		0xffffffffU

static MALLOC_DEFINE(M_DARWIN_ULOCK, "darwin_ulock", "Darwin ulock queues");

struct ulk {
	vm_object_t	obj;		/* shared: the object, else NULL */
	pid_t		pid;		/* private: the process */
	uint64_t	addr;		/* private: address; shared: offset */
};

struct ull_waiter {
	TAILQ_ENTRY(ull_waiter) link;
	struct thread	*td;
	bool		woken;
};

struct ull {
	LIST_ENTRY(ull)	link;
	struct ulk	key;
	int		nwaiters;	/* in ulock_wait, queued or not */
	uint8_t		opcode;
	lwpid_t		owner;		/* UL_UNFAIR_LOCK: known owner, or 0 */
	TAILQ_HEAD(, ull_waiter) waiters;
};

#define	ULL_NBUCKETS	128
static struct ull_bucket {
	struct sx	lock;
	LIST_HEAD(, ull) list;
} ull_hash[ULL_NBUCKETS];

void
darwin_ulock_init(void)
{
	int i;

	for (i = 0; i < ULL_NBUCKETS; i++) {
		sx_init(&ull_hash[i].lock, "darwin ulock");
		LIST_INIT(&ull_hash[i].list);
	}
}

void
darwin_ulock_fini(void)
{
	int i;

	for (i = 0; i < ULL_NBUCKETS; i++)
		sx_destroy(&ull_hash[i].lock);
}

static int
ulk_get(struct thread *td, uint64_t addr, bool shared, struct ulk *k)
{
	vm_map_t map;
	vm_map_entry_t entry;
	vm_pindex_t pindex;
	vm_prot_t prot;
	boolean_t wired;

	memset(k, 0, sizeof(*k));
	if (!shared) {
		k->pid = td->td_proc->p_pid;
		k->addr = addr;
		return (0);
	}
	map = &td->td_proc->p_vmspace->vm_map;
	if (vm_map_lookup(&map, (vm_offset_t)addr, VM_PROT_WRITE, &entry,
	    &k->obj, &pindex, &prot, &wired) != KERN_SUCCESS)
		return (EINVAL);
	k->addr = addr - entry->start + entry->offset;
	vm_object_reference(k->obj);
	vm_map_lookup_done(map, entry);
	return (0);
}

static void
ulk_release(struct ulk *k)
{

	if (k->obj != NULL)
		vm_object_deallocate(k->obj);
}

static struct ull_bucket *
ull_bucket(const struct ulk *k)
{
	uintptr_t h;

	h = (uintptr_t)k->obj ^ (uintptr_t)k->pid ^ (uintptr_t)(k->addr >> 2);
	h ^= h >> 7;
	return (&ull_hash[h % ULL_NBUCKETS]);
}

static struct ull *
ull_find(struct ull_bucket *b, const struct ulk *k)
{
	struct ull *ull;

	sx_assert(&b->lock, SA_XLOCKED);
	LIST_FOREACH(ull, &b->list, link)
		if (ull->key.obj == k->obj && ull->key.pid == k->pid &&
		    ull->key.addr == k->addr)
			return (ull);
	return (NULL);
}

static void
ull_wake(struct ull_waiter *w, struct ull *ull)
{

	TAILQ_REMOVE(&ull->waiters, w, link);
	w->woken = true;
	wakeup(w);
}

/* The highest priority waiter, first come first among equals. */
static struct ull_waiter *
ull_best(struct ull *ull)
{
	struct ull_waiter *w, *best = NULL;

	TAILQ_FOREACH(w, &ull->waiters, link)
		if (best == NULL || w->td->td_priority < best->td->td_priority)
			best = w;
	return (best);
}

/*
 * The thread a lock word names (xnu's ulock_resolve_owner): its port name,
 * with the two flag bits userland keeps there set back (as
 * ipc_entry_name_mask), must be another thread of this task.
 */
static int
ulock_resolve_owner(struct thread *td, uint32_t value, lwpid_t *ownerp)
{
	mach_port_name_t name = value | 0x3;
	lwpid_t tid;
	pid_t pid;

	*ownerp = 0;
	if (mach_darwin_port_to_thread(name, &pid, &tid) != 0 ||
	    pid != td->td_proc->p_pid || tid == td->td_tid)
		return (name == D_MACH_PORT_DEAD ? ESRCH : EOWNERDEAD);
	*ownerp = tid;
	return (0);
}

static int
ulock_wait_common(struct thread *td, uint32_t operation, uint64_t addr,
    uint64_t value, uint64_t timeout_ns)
{
	uint8_t opcode = operation & UL_OPCODE_MASK;
	uint32_t flags = operation & UL_FLAGS_MASK;
	bool set_owner = false, xproc = false;
	size_t lock_size = sizeof(uint32_t);
	struct ull_bucket *b;
	struct ull_waiter w;
	struct ull *ull;
	struct ulk key;
	sbintime_t deadline = 0;
	uint64_t cur = 0;
	uint32_t u32;
	lwpid_t owner;
	int ret = 0, retval = 0, error;

	if ((flags & ULF_WAIT_MASK) != flags) {
		ret = EINVAL;
		goto munge;
	}
	switch (opcode) {
	case UL_UNFAIR_LOCK:
		set_owner = true;
		break;
	case UL_COMPARE_AND_WAIT:
		break;
	case UL_COMPARE_AND_WAIT64:
		lock_size = sizeof(uint64_t);
		break;
	case UL_COMPARE_AND_WAIT_SHARED:
		xproc = true;
		break;
	case UL_COMPARE_AND_WAIT64_SHARED:
		xproc = true;
		lock_size = sizeof(uint64_t);
		break;
	default:
		ret = EINVAL;
		goto munge;
	}
	if (addr == 0 || (addr & (lock_size - 1)) != 0) {
		ret = EINVAL;
		goto munge;
	}
	if ((ret = ulk_get(td, addr, xproc, &key)) != 0)
		goto munge;

	b = ull_bucket(&key);
	sx_xlock(&b->lock);
	if ((ull = ull_find(b, &key)) == NULL) {
		ull = malloc(sizeof(*ull), M_DARWIN_ULOCK, M_WAITOK | M_ZERO);
		ull->key = key;
		TAILQ_INIT(&ull->waiters);
		LIST_INSERT_HEAD(&b->list, ull, link);
	}
	ull->nwaiters++;
	if (ull->opcode == 0)
		ull->opcode = opcode;
	else if (ull->opcode != opcode) {
		ret = EDOM;
		goto out_locked;
	}

	/* Read under the queue lock, so that no wake can come in between. */
	if (lock_size == sizeof(uint32_t)) {
		error = fueword32((void *)(uintptr_t)addr, &u32);
		cur = u32;
	} else
		error = fueword64((void *)(uintptr_t)addr, &cur);
	if (error != 0) {
		ret = EFAULT;
		goto out_locked;
	}
	if (cur != value)
		goto out_locked;		/* changed: no wait */

	if (set_owner) {
		error = ulock_resolve_owner(td, (uint32_t)value, &owner);
		if (error == EOWNERDEAD) {
			ret = EOWNERDEAD;
			goto out_locked;
		}
		/* xnu: a dead owner name doesn't fail the wait */
		ull->owner = owner;
	}

	if (timeout_ns != 0 && timeout_ns < (1ULL << 30) * 1000000000ULL)
		deadline = sbinuptime() + nstosbt(timeout_ns);
	w.td = td;
	w.woken = false;
	TAILQ_INSERT_TAIL(&ull->waiters, &w, link);
	while (!w.woken) {
		error = _sleep(&w, &b->lock.lock_object, PCATCH, "ulock",
		    deadline, 0, deadline != 0 ? C_ABSOLUTE : 0);
		if (w.woken)
			break;
		if (error == EWOULDBLOCK) {
			TAILQ_REMOVE(&ull->waiters, &w, link);
			ret = ETIMEDOUT;
			break;
		}
		if (error != 0) {
			TAILQ_REMOVE(&ull->waiters, &w, link);
			ret = EINTR;
			break;
		}
	}

out_locked:
	retval = --ull->nwaiters;
	if (ull->nwaiters == 0) {
		KASSERT(TAILQ_EMPTY(&ull->waiters), ("ulock: lost waiter"));
		LIST_REMOVE(ull, link);
		free(ull, M_DARWIN_ULOCK);
	}
	sx_xunlock(&b->lock);
	ulk_release(&key);
munge:
	if ((flags & ULF_NO_ERRNO) && ret != 0) {
		retval = -ret;
		ret = 0;
	}
	td->td_retval[0] = retval;
	return (ret);
}

/* ulock_wait(operation, addr, value, timeout_us) (515) */
int
darwin_ulock_wait(struct thread *td, void *argp)
{
	register_t *a = argp;

	return (ulock_wait_common(td, (uint32_t)a[0], (uint64_t)a[1],
	    (uint64_t)a[2], (uint64_t)(uint32_t)a[3] * 1000));
}

/* ulock_wait2(operation, addr, value, timeout_ns, value2) (544) */
int
darwin_ulock_wait2(struct thread *td, void *argp)
{
	register_t *a = argp;

	return (ulock_wait_common(td, (uint32_t)a[0], (uint64_t)a[1],
	    (uint64_t)a[2], (uint64_t)a[3]));
}

/* ulock_wake(operation, addr, wake_value) (516) */
int
darwin_ulock_wake(struct thread *td, void *argp)
{
	register_t *a = argp;
	uint32_t operation = (uint32_t)a[0];
	uint64_t addr = (uint64_t)a[1];
	uint8_t opcode = operation & UL_OPCODE_MASK;
	uint32_t flags = operation & UL_FLAGS_MASK;
	bool set_owner = false, allow_non_owner = false, xproc = false;
	struct ull_waiter *w;
	struct ull_bucket *b;
	struct ull *ull;
	struct ulk key;
	lwpid_t wake_tid = 0, new_owner = 0;
	pid_t pid;
	int ret = 0;

	switch (opcode) {
	case UL_UNFAIR_LOCK:
		set_owner = true;
		break;
	case UL_COMPARE_AND_WAIT:
	case UL_COMPARE_AND_WAIT64:
		break;
	case UL_COMPARE_AND_WAIT_SHARED:
	case UL_COMPARE_AND_WAIT64_SHARED:
		xproc = true;
		break;
	default:
		ret = EINVAL;
		goto munge;
	}
	if ((flags & ULF_WAKE_MASK) != flags ||
	    ((flags & ULF_WAKE_THREAD) &&
	    ((flags & ULF_WAKE_ALL) || set_owner))) {
		ret = EINVAL;
		goto munge;
	}
	if (flags & ULF_WAKE_ALLOW_NON_OWNER) {
		if (!set_owner) {
			ret = EINVAL;
			goto munge;
		}
		allow_non_owner = true;
	}
	if (addr == 0) {
		ret = EINVAL;
		goto munge;
	}
	if (flags & ULF_WAKE_THREAD) {
		/* a thread of this task, not the caller */
		if (mach_darwin_port_to_thread((mach_port_name_t)a[2], &pid,
		    &wake_tid) != 0 || pid != td->td_proc->p_pid ||
		    wake_tid == td->td_tid) {
			ret = ESRCH;
			goto munge;
		}
	}
	if ((ret = ulk_get(td, addr, xproc, &key)) != 0)
		goto munge;

	b = ull_bucket(&key);
	sx_xlock(&b->lock);
	if ((ull = ull_find(b, &key)) == NULL) {
		ret = ENOENT;
		goto out_locked;
	}
	if (ull->opcode != opcode) {
		ret = EDOM;
		goto out_locked;
	}
	/* Late to the party: the kernel already knows who owns it. */
	if (set_owner && ull->owner != td->td_tid && !allow_non_owner)
		goto out_locked;

	if (flags & ULF_WAKE_THREAD) {
		TAILQ_FOREACH(w, &ull->waiters, link)
			if (w->td->td_tid == wake_tid)
				break;
		if (w != NULL)
			ull_wake(w, ull);
		else
			ret = EALREADY;
	} else if (flags & ULF_WAKE_ALL) {
		while ((w = TAILQ_FIRST(&ull->waiters)) != NULL)
			ull_wake(w, ull);
	} else if ((w = ull_best(ull)) != NULL) {
		new_owner = w->td->td_tid;
		ull_wake(w, ull);
	}
	if (set_owner)
		ull->owner = new_owner;

out_locked:
	sx_xunlock(&b->lock);
	ulk_release(&key);
munge:
	td->td_retval[0] = 0;
	if ((flags & ULF_NO_ERRNO) && ret != 0) {
		td->td_retval[0] = -ret;
		ret = 0;
	}
	return (ret);
}
