/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Linux's get_default_font() on FreeBSD: vt(4)'s built-in font
 * (vt_font_default) as a Linux font_desc. Linux indexes glyphs by byte
 * (data + c * height * pitch, pitch = howmany(width, 8)); vt maps Unicode
 * code points to glyphs in the same row layout. The 256 glyphs for bytes
 * 0-255 (taken as code points, Latin-1) are copied out once at boot, so a
 * user at panic time (drm_panic) allocates nothing.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/font.h>
#include <sys/kernel.h>
#include <sys/malloc.h>
#include <sys/terminal.h>

#include <linux/font.h>

extern struct vt_font vt_font_default;
const uint8_t *vtfont_lookup(const struct vt_font *, term_char_t);

static struct font_desc lkpi_font;

const struct font_desc *
linux_get_default_font(int xres __unused, int yres __unused,
    unsigned long *font_w __unused, unsigned long *font_h __unused)
{

	return (lkpi_font.data != NULL ? &lkpi_font : NULL);
}

static void
lkpi_font_init(void *arg __unused)
{
	const struct vt_font *vf = &vt_font_default;
	size_t glyph;
	uint8_t *data;
	int c;

	if (vf->vf_bytes == NULL || vf->vf_width == 0 || vf->vf_height == 0)
		return;
	glyph = howmany(vf->vf_width, 8) * vf->vf_height;
	data = malloc(256 * glyph, M_DEVBUF, M_WAITOK);
	for (c = 0; c < 256; c++)
		memcpy(data + c * glyph, vtfont_lookup(vf, c), glyph);
	lkpi_font.name = "vt_font_default";
	lkpi_font.width = vf->vf_width;
	lkpi_font.height = vf->vf_height;
	lkpi_font.charcount = 256;
	lkpi_font.data = data;
}
SYSINIT(lkpi_font, SI_SUB_DRIVERS, SI_ORDER_ANY, lkpi_font_init, NULL);
