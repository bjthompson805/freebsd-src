/*
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2025-2026 The FreeBSD Foundation
 * Copyright (c) 2025-2026 Jean-Sébastien Pédron <dumbbell@FreeBSD.org>
 *
 * This software was developed by Jean-Sébastien Pédron under sponsorship
 * from the FreeBSD Foundation.
 */

#ifndef _LINUXKPI_LINUX_KMSG_DUMP_H_
#define	_LINUXKPI_LINUX_KMSG_DUMP_H_

#include <linux/errno.h>
#include <linux/list.h>

#include <linux/kernel.h> /* For pr_debug() */

enum kmsg_dump_reason {
	KMSG_DUMP_UNDEF,
	KMSG_DUMP_PANIC,
	KMSG_DUMP_OOPS,
	KMSG_DUMP_EMERG,
	KMSG_DUMP_SHUTDOWN,
	KMSG_DUMP_MAX
};

struct kmsg_dump_iter {
	uint64_t	cur_seq;
	uint64_t	next_seq;
};

struct kmsg_dump_detail {
	enum kmsg_dump_reason reason;
	const char *description;
};

struct kmsg_dumper {
	struct list_head list;
#if defined(LINUXKPI_VERSION) && LINUXKPI_VERSION < 61200
	void (*dump)(struct kmsg_dumper *dumper, enum kmsg_dump_reason reason);
#else
	void (*dump)(struct kmsg_dumper *dumper, struct kmsg_dump_detail *detail);
#endif
	enum kmsg_dump_reason max_reason;
	bool registered;
};

/*
 * linux_kmsg_dump.c: dumpers are called on a FreeBSD panic (from
 * shutdown_pre_sync, after vpanic has printed the message and backtrace)
 * with KMSG_DUMP_PANIC and panicstr; the kernel message buffer is
 * FreeBSD's msgbuf.
 */
void	linux_kmsg_dump_desc(enum kmsg_dump_reason, const char *);
bool	linux_kmsg_dump_get_buffer(struct kmsg_dump_iter *, bool, char *,
	    size_t, size_t *);
void	linux_kmsg_dump_rewind(struct kmsg_dump_iter *);
int	linux_kmsg_dump_register(struct kmsg_dumper *);
int	linux_kmsg_dump_unregister(struct kmsg_dumper *);
const char *linux_kmsg_dump_reason_str(enum kmsg_dump_reason);

static inline void
kmsg_dump(enum kmsg_dump_reason reason)
{
	linux_kmsg_dump_desc(reason, NULL);
}

static inline bool
kmsg_dump_get_line(struct kmsg_dump_iter *iter, bool syslog,
    const char *line, size_t size, size_t *len)
{
	pr_debug("TODO");

	return (false);
}

static inline bool
kmsg_dump_get_buffer(struct kmsg_dump_iter *iter, bool syslog,
    char *buf, size_t size, size_t *len)
{
	return (linux_kmsg_dump_get_buffer(iter, syslog, buf, size, len));
}

static inline void
kmsg_dump_rewind(struct kmsg_dump_iter *iter)
{
	linux_kmsg_dump_rewind(iter);
}

static inline int
kmsg_dump_register(struct kmsg_dumper *dumper)
{
	return (linux_kmsg_dump_register(dumper));
}

static inline int
kmsg_dump_unregister(struct kmsg_dumper *dumper)
{
	return (linux_kmsg_dump_unregister(dumper));
}

static inline const char *
kmsg_dump_reason_str(enum kmsg_dump_reason reason)
{
	return (linux_kmsg_dump_reason_str(reason));
}
#endif
