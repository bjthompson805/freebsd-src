/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Linux's kmsg_dump on FreeBSD: drivers register a struct kmsg_dumper
 * (drm_panic registers one per plane that can draw a panic screen), and
 * on a panic every dumper is called with KMSG_DUMP_PANIC and the panic
 * message. The "kernel log" a dumper reads back is FreeBSD's msgbuf.
 *
 * The panic call comes from shutdown_pre_sync, which kern_reboot() runs
 * after vpanic() has printed "panic: ..." and, with KDB_TRACE, the
 * backtrace. At that point the other CPUs are stopped and may hold any
 * lock, so the panic path takes none: the dumper list is walked and the
 * msgbuf read without their locks (they only change outside a panic).
 *
 * compat.linuxkpi.kmsg_dump_test=1 calls the dumpers as a panic would,
 * without panicking, so a panic screen can be checked.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/eventhandler.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/msgbuf.h>
#include <sys/mutex.h>
#include <sys/reboot.h>
#include <sys/sysctl.h>

#include <linux/kmsg_dump.h>
#include <linux/list.h>

static LIST_HEAD(lkpi_kmsg_dumpers);
static struct mtx lkpi_kmsg_mtx;
MTX_SYSINIT(lkpi_kmsg_mtx, &lkpi_kmsg_mtx, "lkpi kmsg_dump", MTX_DEF);

int
linux_kmsg_dump_register(struct kmsg_dumper *dumper)
{
	int error;

	if (dumper->dump == NULL)
		return (-EINVAL);
	error = 0;
	mtx_lock(&lkpi_kmsg_mtx);
	if (dumper->registered)
		error = -EBUSY;
	else {
		dumper->registered = true;
		list_add_tail(&dumper->list, &lkpi_kmsg_dumpers);
	}
	mtx_unlock(&lkpi_kmsg_mtx);
	return (error);
}

int
linux_kmsg_dump_unregister(struct kmsg_dumper *dumper)
{
	int error;

	error = 0;
	mtx_lock(&lkpi_kmsg_mtx);
	if (!dumper->registered)
		error = -EINVAL;
	else {
		dumper->registered = false;
		list_del(&dumper->list);
	}
	mtx_unlock(&lkpi_kmsg_mtx);
	return (error);
}

/* As Linux's kmsg_dump_desc(): max_reason UNDEF means up to OOPS. */
void
linux_kmsg_dump_desc(enum kmsg_dump_reason reason, const char *desc)
{
	struct kmsg_dump_detail detail = {
		.reason = reason,
		.description = desc,
	};
	struct kmsg_dumper *dumper;
	enum kmsg_dump_reason max;

	list_for_each_entry(dumper, &lkpi_kmsg_dumpers, list) {
		max = dumper->max_reason;
		if (max == KMSG_DUMP_UNDEF)
			max = KMSG_DUMP_OOPS;
		if (reason > max)
			continue;
#if defined(LINUXKPI_VERSION) && LINUXKPI_VERSION < 61200
		dumper->dump(dumper, reason);
#else
		dumper->dump(dumper, &detail);
#endif
	}
}

const char *
linux_kmsg_dump_reason_str(enum kmsg_dump_reason reason)
{
	switch (reason) {
	case KMSG_DUMP_PANIC:
		return ("Panic");
	case KMSG_DUMP_OOPS:
		return ("Oops");
	case KMSG_DUMP_EMERG:
		return ("Emergency");
	case KMSG_DUMP_SHUTDOWN:
		return ("Shutdown");
	default:
		return ("Unknown");
	}
}

/*
 * The iterator over the msgbuf: cur_seq holds the write sequence number
 * at rewind (low 32 bits) and how many bytes were valid then (high 32);
 * next_seq counts the bytes already handed out, from the newest end.
 */
void
linux_kmsg_dump_rewind(struct kmsg_dump_iter *iter)
{
	struct msgbuf *mbp = msgbufp;
	u_int total;

	if (mbp == NULL || mbp->msg_size == 0) {
		iter->cur_seq = iter->next_seq = 0;
		return;
	}
	total = (mbp->msg_flags & MSGBUF_WRAP) ? mbp->msg_size :
	    MIN(mbp->msg_wseq, mbp->msg_size);
	iter->cur_seq = (uint64_t)total << 32 | mbp->msg_wseq;
	iter->next_seq = 0;
}

/*
 * As Linux's kmsg_dump_get_buffer(): the newest whole lines that fit in
 * buf that were not handed out yet; repeated calls go back in time. *len
 * is the byte count (no NUL).
 */
bool
linux_kmsg_dump_get_buffer(struct kmsg_dump_iter *iter, bool syslog __unused,
    char *buf, size_t size, size_t *len)
{
	struct msgbuf *mbp = msgbufp;
	u_int wseq, total, done, n, i, seq;

	*len = 0;
	total = iter->cur_seq >> 32;
	wseq = (u_int)iter->cur_seq;
	done = (u_int)iter->next_seq;
	if (mbp == NULL || done >= total || size < 2)
		return (false);
	n = MIN((u_int)size - 1, total - done);
	seq = MSGBUF_SEQSUB(mbp, wseq, done + n);
	for (i = 0; i < n; i++)
		buf[i] = mbp->msg_ptr[MSGBUF_SEQ_TO_POS(mbp,
		    MSGBUF_SEQADD(mbp, seq, i))];
	/* Not back at the oldest byte: start after a line break. */
	if (done + n < total) {
		for (i = 0; i < n && buf[i] != '\n'; i++)
			;
		if (i + 1 < n) {
			memmove(buf, buf + i + 1, n - i - 1);
			n -= i + 1;
		}
	}
	buf[n] = '\0';
	iter->next_seq = done + n;
	*len = n;
	return (true);
}

static void
lkpi_kmsg_dump_panic(void *arg __unused, int howto __unused)
{

	if (KERNEL_PANICKED())
		linux_kmsg_dump_desc(KMSG_DUMP_PANIC, panicstr);
}

static void
lkpi_kmsg_dump_init(void *arg __unused)
{

	EVENTHANDLER_REGISTER(shutdown_pre_sync, lkpi_kmsg_dump_panic, NULL,
	    SHUTDOWN_PRI_FIRST);
}
SYSINIT(lkpi_kmsg_dump, SI_SUB_DRIVERS, SI_ORDER_ANY, lkpi_kmsg_dump_init,
    NULL);

SYSCTL_DECL(_compat_linuxkpi);

static int
lkpi_kmsg_dump_test(SYSCTL_HANDLER_ARGS)
{
	int error, val;

	val = 0;
	error = sysctl_handle_int(oidp, &val, 0, req);
	if (error != 0 || req->newptr == NULL || val == 0)
		return (error);
	mtx_lock(&lkpi_kmsg_mtx);
	linux_kmsg_dump_desc(KMSG_DUMP_PANIC,
	    "test, not a panic (compat.linuxkpi.kmsg_dump_test)");
	mtx_unlock(&lkpi_kmsg_mtx);
	return (0);
}
SYSCTL_PROC(_compat_linuxkpi, OID_AUTO, kmsg_dump_test,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, NULL, 0, lkpi_kmsg_dump_test,
    "I", "Call the kmsg dumpers as a panic would (draws DRM panic screens)");
