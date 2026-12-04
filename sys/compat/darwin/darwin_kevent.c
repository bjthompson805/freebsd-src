/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Darwin's kqueue calls on FreeBSD's kqueue: kqueue (362),
 * guarded_kqueue_np (443), kevent (363), kevent64 (369), kevent_qos (374).
 * Darwin's three event layouts (struct kevent, kevent64_s, kevent_qos_s,
 * xnu bsd/sys/event.h) are translated by kern_kevent()'s copy operations:
 *
 *  - filters: Darwin's EVFILT_USER (-10) is FreeBSD's -11, EVFILT_MACHPORT
 *    (-8) mach.ko's -16; the others Darwin has and FreeBSD lacks (VM,
 *    SOCK, MEMORYSTATUS, EXCEPT, WORKLOOP) are refused with EINVAL;
 *  - flags: EV_UDATA_SPECIFIC (0x100) is FreeBSD's 0x400 (kern_event.c
 *    keys such knotes by udata too, as xnu); EV_VANISHED and EV_FLAG0
 *    aren't passed (FreeBSD's EV_KEEPUDATA and EV_DROP are those bits);
 *  - timers, as xnu's filt_timervalidate: units seconds, micro-, nano-
 *    seconds, Mach absolute time or (default) milliseconds; NOTE_ABSOLUTE
 *    deadlines (calendar time, or Mach time with NOTE_MACHTIME) become
 *    the time left, one-shot as xnu forces them; leeway and coalescing
 *    hints are dropped;
 *  - KEVENT_FLAG_IMMEDIATE is a zero timeout; KEVENT_FLAG_ERROR_EVENTS
 *    (only change errors come back, nothing is dequeued) is done with
 *    EV_RECEIPT on every change and only as many output slots, then the
 *    successful receipts are dropped.
 *
 * kevent_qos's data buffer takes EVFILT_MACHPORT's direct receives
 * (darwin_kevent_qos()). Not here: kevent_id and workloops, workqueue
 * kevent flags (no kevent workqueue threads are given out), qos and
 * xflags, guarded descriptors' guards (guarded_kqueue_np makes a plain
 * kqueue), and EV_VANISHED's report when a source goes away.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/event.h>
#include <sys/lock.h>
#include <sys/mutex.h>
#include <sys/selinfo.h>
#include <sys/eventvar.h>
#include <sys/proc.h>
#include <sys/stdint.h>
#include <sys/syscallsubr.h>
#include <sys/time.h>

#include <machine/armreg.h>

#include <compat/darwin/darwin.h>

/* bsd/sys/event.h */
#define	D_EVFILT_MACHPORT	(-8)
#define	D_EVFILT_USER		(-10)
#define	D_EV_UDATA_SPECIFIC	0x0100
#define	D_EV_PASSED		(0x00ff | EV_FLAG1 | EV_ERROR | EV_EOF)
#define	D_NOTE_SECONDS		0x00000001
#define	D_NOTE_USECONDS		0x00000002
#define	D_NOTE_NSECONDS		0x00000004
#define	D_NOTE_ABSOLUTE		0x00000008
#define	D_NOTE_MACHTIME		0x00000100
#define	D_NOTE_UNITS		(D_NOTE_SECONDS | D_NOTE_USECONDS | \
	D_NOTE_NSECONDS | D_NOTE_MACHTIME)
#define	KEVENT_FLAG_IMMEDIATE	0x000001
#define	KEVENT_FLAG_ERROR_EVENTS 0x000002
#define	KEVENT_FLAG_STACK_DATA	0x000008
#define	KEVENT_FLAG_USER_OK	(KEVENT_FLAG_IMMEDIATE | \
	KEVENT_FLAG_ERROR_EVENTS)

#define	D_EVFILT_BAD		(-100)	/* refused by kqueue_register */

struct darwin_kevent {			/* LP64 struct kevent */
	uint64_t	ident;
	int16_t		filter;
	uint16_t	flags;
	uint32_t	fflags;
	int64_t		data;
	uint64_t	udata;
};

struct darwin_kevent64 {
	uint64_t	ident;
	int16_t		filter;
	uint16_t	flags;
	uint32_t	fflags;
	int64_t		data;
	uint64_t	udata;
	uint64_t	ext[2];
};

struct darwin_kevent_qos {
	uint64_t	ident;
	int16_t		filter;
	uint16_t	flags;
	int32_t		qos;
	uint64_t	udata;
	uint32_t	fflags;
	uint32_t	xflags;
	int64_t		data;
	uint64_t	ext[4];
};

CTASSERT(sizeof(struct darwin_kevent) == 32);
CTASSERT(sizeof(struct darwin_kevent64) == 48);
CTASSERT(sizeof(struct darwin_kevent_qos) == 72);

enum dk_kind { DK_KEVENT, DK_KEVENT64, DK_KEVENT_QOS };

struct dk_args {
	enum dk_kind	kind;
	char		*changes;	/* user */
	char		*events;	/* user */
	bool		receipts;	/* ERROR_EVENTS: drop good receipts */
	int		limit;		/* the caller's nevents */
	int		copied;		/* events handed out */
};

static size_t
dk_size(enum dk_kind kind)
{

	switch (kind) {
	case DK_KEVENT:
		return (sizeof(struct darwin_kevent));
	case DK_KEVENT64:
		return (sizeof(struct darwin_kevent64));
	default:
		return (sizeof(struct darwin_kevent_qos));
	}
}

/* Mach absolute time (the counter, darwin_psynch_glue.c) in ns. */
static uint64_t
dk_mach_to_ns(uint64_t abs)
{
	uint64_t freq = READ_SPECIALREG(cntfrq_el0);

	if (freq == 0)
		freq = 1000000000;
	return ((abs / freq) * 1000000000 + (abs % freq) * 1000000000 / freq);
}

static int64_t
dk_sat_mul(int64_t v, int64_t m)
{

	if (v > 0 && v > INT64_MAX / m)
		return (INT64_MAX);
	return (v * m);
}

/* xnu's filt_timervalidate, as a FreeBSD nanosecond timer. */
static int
dk_timer_in(struct kevent *kev, uint32_t fflags, int64_t data)
{
	struct timespec now;
	int64_t ns, deadline;

	switch (fflags & D_NOTE_UNITS) {
	case D_NOTE_SECONDS:
		ns = dk_sat_mul(data, 1000000000);
		break;
	case D_NOTE_USECONDS:
		ns = dk_sat_mul(data, 1000);
		break;
	case D_NOTE_NSECONDS:
		ns = data;
		break;
	case D_NOTE_MACHTIME:
		ns = data < 0 ? data : (int64_t)dk_mach_to_ns((uint64_t)data);
		break;
	case 0:
		ns = dk_sat_mul(data, 1000000);
		break;
	default:
		return (EINVAL);
	}
	if (fflags & D_NOTE_ABSOLUTE) {
		if (fflags & D_NOTE_MACHTIME)
			deadline = ns - (int64_t)dk_mach_to_ns(
			    darwin_mach_time_now());
		else {
			nanotime(&now);
			deadline = ns - ((int64_t)now.tv_sec * 1000000000 +
			    now.tv_nsec);
		}
		ns = MAX(deadline, 0);
		kev->flags |= EV_ONESHOT;	/* xnu: absolute is one-shot */
	} else if (ns < 0)
		return (EINVAL);
	kev->fflags = NOTE_NSECONDS;
	kev->data = ns;
	return (0);
}

static void
dk_in(struct kevent *kev, uint64_t ident, int16_t filter, uint16_t flags,
    uint32_t fflags, int64_t data, uint64_t udata, const uint64_t *ext,
    int next)
{
	int i;

	memset(kev, 0, sizeof(*kev));
	kev->ident = ident;
	kev->flags = flags & D_EV_PASSED;
	if (flags & D_EV_UDATA_SPECIFIC)
		kev->flags |= EV_UDATA_SPECIFIC;
	kev->fflags = fflags;
	kev->data = data;
	kev->udata = (void *)(uintptr_t)udata;
	for (i = 0; i < next; i++)
		kev->ext[i] = ext[i];
	switch (filter) {
	case EVFILT_READ:
	case EVFILT_WRITE:
	case EVFILT_AIO:
	case EVFILT_VNODE:
	case EVFILT_PROC:
	case EVFILT_SIGNAL:
	case EVFILT_FS:
		kev->filter = filter;
		break;
	case EVFILT_TIMER:
		kev->filter = EVFILT_TIMER;
		if (dk_timer_in(kev, fflags, data) != 0)
			kev->filter = D_EVFILT_BAD;
		break;
	case D_EVFILT_USER:
		kev->filter = EVFILT_USER;
		break;
	case D_EVFILT_MACHPORT:
		kev->filter = EVFILT_MACHPORT;
		break;
	default:
		kev->filter = D_EVFILT_BAD;
		break;
	}
}

static int
dk_copyin(void *arg, struct kevent *kevp, int count)
{
	struct dk_args *da = arg;
	struct darwin_kevent dk[KQ_NEVENTS];
	struct darwin_kevent64 dk64[KQ_NEVENTS];
	struct darwin_kevent_qos dkq[KQ_NEVENTS];
	size_t sz = dk_size(da->kind);
	int error, i;

	KASSERT(count <= KQ_NEVENTS, ("dk_copyin: count %d", count));
	switch (da->kind) {
	case DK_KEVENT:
		error = copyin(da->changes, dk, count * sz);
		break;
	case DK_KEVENT64:
		error = copyin(da->changes, dk64, count * sz);
		break;
	default:
		error = copyin(da->changes, dkq, count * sz);
		break;
	}
	if (error != 0)
		return (error);
	da->changes += count * sz;
	for (i = 0; i < count; i++) {
		switch (da->kind) {
		case DK_KEVENT:
			dk_in(&kevp[i], dk[i].ident, dk[i].filter, dk[i].flags,
			    dk[i].fflags, dk[i].data, dk[i].udata, NULL, 0);
			break;
		case DK_KEVENT64:
			dk_in(&kevp[i], dk64[i].ident, dk64[i].filter,
			    dk64[i].flags, dk64[i].fflags, dk64[i].data,
			    dk64[i].udata, dk64[i].ext, 2);
			break;
		default:
			dk_in(&kevp[i], dkq[i].ident, dkq[i].filter,
			    dkq[i].flags, dkq[i].fflags, dkq[i].data,
			    dkq[i].udata, dkq[i].ext, 4);
			break;
		}
		if (da->receipts)
			kevp[i].flags |= EV_RECEIPT;
		DARWIN_DPRINTF("kevent in: ident %#jx filter %d flags %#x "
		    "fflags %#x data %jd udata %p\n", (uintmax_t)kevp[i].ident,
		    kevp[i].filter, kevp[i].flags, kevp[i].fflags,
		    (intmax_t)kevp[i].data, kevp[i].udata);
	}
	return (0);
}

static int16_t
dk_filter_out(int16_t filter)
{

	if (filter == EVFILT_USER)
		return (D_EVFILT_USER);
	if (filter == EVFILT_MACHPORT)
		return (D_EVFILT_MACHPORT);
	return (filter);
}

static int
dk_copyout(void *arg, struct kevent *kevp, int count)
{
	struct dk_args *da = arg;
	struct darwin_kevent dk[KQ_NEVENTS];
	struct darwin_kevent64 dk64[KQ_NEVENTS];
	struct darwin_kevent_qos dkq[KQ_NEVENTS];
	size_t sz = dk_size(da->kind);
	uint16_t flags;
	uint32_t fflags;
	int i, n = 0, error;

	KASSERT(count <= KQ_NEVENTS, ("dk_copyout: count %d", count));
	memset(dk, 0, sizeof(dk));
	memset(dk64, 0, sizeof(dk64));
	memset(dkq, 0, sizeof(dkq));
	for (i = 0; i < count; i++) {
		struct kevent *k = &kevp[i];

		DARWIN_DPRINTF("kevent out: ident %#jx filter %d flags %#x "
		    "fflags %#x data %jd udata %p ext %#jx %#jx\n",
		    (uintmax_t)k->ident, k->filter, k->flags, k->fflags,
		    (intmax_t)k->data, k->udata, (uintmax_t)k->ext[0],
		    (uintmax_t)k->ext[1]);
		/* ERROR_EVENTS: a successful change's receipt isn't output */
		if (da->receipts && (k->flags & EV_ERROR) && k->data == 0)
			continue;
		if (da->copied + n >= da->limit)
			break;			/* the caller's buffer is full */
		flags = k->flags & D_EV_PASSED;
		if (k->flags & EV_UDATA_SPECIFIC)
			flags |= D_EV_UDATA_SPECIFIC;
		if (da->receipts)
			flags &= ~EV_RECEIPT;
		fflags = k->filter == EVFILT_TIMER ? 0 : k->fflags;
		switch (da->kind) {
		case DK_KEVENT:
			dk[n].ident = k->ident;
			dk[n].filter = dk_filter_out(k->filter);
			dk[n].flags = flags;
			dk[n].fflags = fflags;
			dk[n].data = k->data;
			dk[n].udata = (uintptr_t)k->udata;
			break;
		case DK_KEVENT64:
			dk64[n].ident = k->ident;
			dk64[n].filter = dk_filter_out(k->filter);
			dk64[n].flags = flags;
			dk64[n].fflags = fflags;
			dk64[n].data = k->data;
			dk64[n].udata = (uintptr_t)k->udata;
			dk64[n].ext[0] = k->ext[0];
			dk64[n].ext[1] = k->ext[1];
			break;
		default:
			dkq[n].ident = k->ident;
			dkq[n].filter = dk_filter_out(k->filter);
			dkq[n].flags = flags;
			dkq[n].fflags = fflags;
			dkq[n].data = k->data;
			dkq[n].udata = (uintptr_t)k->udata;
			memcpy(dkq[n].ext, k->ext, sizeof(dkq[n].ext));
			break;
		}
		n++;
	}
	if (n == 0)
		return (0);
	switch (da->kind) {
	case DK_KEVENT:
		error = copyout(dk, da->events, n * sz);
		break;
	case DK_KEVENT64:
		error = copyout(dk64, da->events, n * sz);
		break;
	default:
		error = copyout(dkq, da->events, n * sz);
		break;
	}
	if (error == 0) {
		da->events += n * sz;
		da->copied += n;
	}
	return (error);
}

static int
dk_kevent(struct thread *td, int fd, enum dk_kind kind, void *changes,
    int nchanges, void *events, int nevents, unsigned int flags,
    struct timespec *ts)
{
	struct dk_args da = {
		.kind = kind,
		.changes = changes,
		.events = events,
	};
	struct kevent_copyops ops = {
		.arg = &da,
		.k_copyout = dk_copyout,
		.k_copyin = dk_copyin,
		.kevent_size = sizeof(struct kevent),
	};
	struct timespec zero = { 0, 0 };
	int error;

	if ((flags & ~KEVENT_FLAG_USER_OK) != 0)
		return (EINVAL);	/* workq, workloop, stack data... */
	if (nchanges < 0 || nevents < 0)
		return (EINVAL);
	da.limit = nevents;
	if (flags & KEVENT_FLAG_IMMEDIATE)
		ts = &zero;
	if (flags & KEVENT_FLAG_ERROR_EVENTS) {
		/* only errors out, nothing dequeued */
		da.receipts = true;
		if (nchanges == 0) {
			td->td_retval[0] = 0;
			return (0);
		}
		nevents = nchanges;
		ts = &zero;
	}
	DARWIN_DPRINTF("tid %d kevent%s fd %d changes %d events %d flags %#x "
	    "timeout %s\n", td->td_tid, kind == DK_KEVENT_QOS ? "_qos" :
	    kind == DK_KEVENT64 ? "64" : "", fd, nchanges, nevents, flags,
	    ts == NULL ? "none" : (ts->tv_sec == 0 && ts->tv_nsec == 0) ?
	    "0" : "set");
	error = kern_kevent(td, fd, nchanges, nevents, &ops, ts);
	if (error == 0)
		td->td_retval[0] = da.copied;
	DARWIN_DPRINTF("tid %d kevent -> %d, %d events\n", td->td_tid, error,
	    da.copied);
	return (error);
}

static int
dk_timeout(void *uts, struct timespec *ts, struct timespec **tsp)
{
	int error;

	*tsp = NULL;
	if (uts == NULL)
		return (0);
	if ((error = copyin(uts, ts, sizeof(*ts))) != 0)
		return (error);
	*tsp = ts;
	return (0);
}

/* kqueue() (362), guarded_kqueue_np(guard, guardflags) (443) */
int
darwin_kqueue(struct thread *td, void *argp __unused)
{

	return (kern_kqueue(td, 0, false, NULL));
}

/* kevent(fd, changes, nchanges, events, nevents, timeout) (363) */
int
darwin_kevent(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct timespec ts, *tsp;
	int error;

	if ((error = dk_timeout((void *)a[5], &ts, &tsp)) != 0)
		return (error);
	return (dk_kevent(td, (int)a[0], DK_KEVENT, (void *)a[1], (int)a[2],
	    (void *)a[3], (int)a[4], 0, tsp));
}

/* kevent64(fd, changes, nchanges, events, nevents, flags, timeout) (369) */
int
darwin_kevent64(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct timespec ts, *tsp;
	int error;

	if ((error = dk_timeout((void *)a[6], &ts, &tsp)) != 0)
		return (error);
	return (dk_kevent(td, (int)a[0], DK_KEVENT64, (void *)a[1],
	    (int)a[2], (void *)a[3], (int)a[4], (u_int)a[5], tsp));
}

/*
 * kevent_qos(fd, changes, nchanges, events, nevents, data_out,
 * data_available, flags) (374): no timeout (waits unless IMMEDIATE).
 * data_out, of *data_available bytes, is where EVFILT_MACHPORT knotes that
 * receive directly but name no buffer of their own put their messages,
 * one after the other (mach.ko); what is left goes back in
 * *data_available if any was used, as xnu's kevent_put_data_size. With
 * KEVENT_FLAG_STACK_DATA (xnu fills it from the end; workqueue threads,
 * which aren't given out) no buffer is offered (my choice): those knotes
 * then report MACH_RCV_TOO_LARGE with the port's name, and the caller
 * receives the message itself.
 */
int
darwin_kevent_qos(struct thread *td, void *argp)
{
	register_t *a = argp;
	void *data_out = (void *)a[5];
	uint64_t *data_avail = (void *)a[6];
	u_int flags = (u_int)a[7];
	uint64_t size = 0, resid;
	int error, buf;

	if (data_out != NULL && data_avail != NULL &&
	    (flags & KEVENT_FLAG_STACK_DATA) == 0) {
		if ((error = copyin(data_avail, &size, sizeof(size))) != 0)
			return (error);
	}
	buf = mach_kevent_data_begin((uint64_t)(uintptr_t)data_out, size) == 0;
	error = dk_kevent(td, (int)a[0], DK_KEVENT_QOS, (void *)a[1],
	    (int)a[2], (void *)a[3], (int)a[4], flags, NULL);
	if (buf) {
		resid = mach_kevent_data_end();
		if (size != 0 && resid != size)
			(void)copyout(&resid, data_avail, sizeof(resid));
	}
	return (error);
}
