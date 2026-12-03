/*
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2025-2026 The FreeBSD Foundation
 * Copyright (c) 2025-2026 Jean-Sébastien Pédron <dumbbell@FreeBSD.org>
 *
 * This software was developed by Jean-Sébastien Pédron under sponsorship
 * from the FreeBSD Foundation.
 */

#ifndef _LINUXKPI_LINUX_FONT_H_
#define	_LINUXKPI_LINUX_FONT_H_

#include <linux/types.h>

struct font_desc {
	const char *name;
	const void *data;
	int idx;
	unsigned int width;
	unsigned int height;
	unsigned int charcount;
	int pref;
};

/* linux_font.c: vt's default font as a 256-glyph Linux font, or NULL. */
const struct font_desc *linux_get_default_font(int, int, unsigned long *,
    unsigned long *);

static inline const struct font_desc *
get_default_font(int xres, int yres, unsigned long *font_w,
    unsigned long *font_h)
{
	return (linux_get_default_font(xres, yres, font_w, font_h));
}

#endif
