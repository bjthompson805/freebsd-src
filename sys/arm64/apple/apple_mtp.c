/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Apple MTP: the coprocessor behind the internal keyboard and trackpad of
 * M2+ laptops. iBoot loads its RTKit firmware into SRAM and leaves the CPU
 * stopped; we start it (apple_rtkit, polled) and then talk HID to it over a
 * DockChannel FIFO pair ("apple,dockchannel-hid" node, which names this
 * node in "apple,helper-cpu").
 *
 * Prerequisites set up elsewhere: the DART's DAPF allow-list (m1n1, from the
 * ADT) - without it the firmware hangs before HELLO. Its log buffers must
 * sit at IOVAs inside the DART's "apple,dma-range" window (it crashes on a
 * buffer at IOVA == PA), so they are mapped there with apple_dart_map().
 *
 * DockChannel packets: an 8-byte header (hdr_len 8, type 0x11 to the IOP /
 * 0x12 from it, payload length, sequence, interface), the payload padded to
 * 4 bytes, and a 32-bit checksum that makes the sum of all words ~0.
 * Payloads start with a message header (flags, length, retcode): flags 0
 * is a report/notification, 0x80 a device-control command or its ack.
 *
 * Interface 0 ("comm") announces each device with init messages carrying
 * its name and HID report descriptor; once the last one arrives we enable
 * the device (command 0xb4) and it starts sending input reports. Each HID
 * device we support gets a hidbus child: the keyboard as is, and the
 * trackpad ("multi-touch", once its firmware is loaded) as a touchpad: its
 * 0x75 multitouch frames become reports for a Precision Touchpad descriptor
 * of our own (mtp_tp_rdesc), so hmt(4) drives it and libinput handles
 * pointer motion, taps, clicks, scrolling and gestures.
 *
 * Input is interrupt driven: the DockChannel block (the FIFO's parent node,
 * an interrupt controller of its own on one AIC line) raises our "rx" line
 * once the FIFO holds a packet header, and mtp_intr reads and delivers
 * every packet then, so each report reaches hidbus as it arrives. A 100 ms
 * callout services RTKit and catches anything missed; without the line it
 * polls every 10 ms instead, as it used to (frames then arrive in bunches,
 * which libinput reads as touch jumps). RTKit itself stays polled.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/callout.h>
#include <sys/endian.h>
#include <sys/eventhandler.h>
#include <sys/firmware.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/rman.h>
#include <sys/sysctl.h>
#include <sys/taskqueue.h>

#include <vm/vm.h>
#include <vm/pmap.h>

#include <machine/bus.h>
#include <machine/cpufunc.h>

#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/ofw/ofw_subr.h>

#include <dev/evdev/input.h>
#include <dev/hid/hid.h>
#include <dev/hid/hidquirk.h>

#include <arm64/apple/apple_dart.h>
#include <arm64/apple/apple_rtkit.h>
#include <arm64/apple/apple_smc.h>

#include "hid_if.h"

/* DockChannel FIFO data registers */
#define	DC_TX_8			0x04
#define	DC_TX_FREE		0x14
#define	DC_RX_8			0x1c
#define	DC_RX_COUNT		0x2c

/* The FIFO's "config" registers: raise rx once RX_COUNT >= RX_THRESH */
#define	DCC_RX_THRESH		0x04

/* The DockChannel block's "irq" registers, one bit per line (hwirq) */
#define	DCI_MASK		0x00	/* 1 = enabled */
#define	DCI_FLAG		0x04	/* pending, write 1 to clear */

#define	MTP_POLL_IRQ		(hz / 10)	/* fallback with the IRQ */
#define	MTP_POLL		(hz / 100)	/* without it */

#define	PKT_HDR_LEN		8
#define	PKT_TYPE_TX		0x11
#define	PKT_TYPE_RX		0x12
#define	PKT_MAX			0x800

#define	MSG_FLAGS_REPORT	0x00
#define	MSG_FLAGS_CONTROL	0x80	/* feature report: set */
#define	MSG_FLAGS_GET_FEATURE	0x81	/* feature report: get */
#define	MSG_FLAGS_GROUP		0xffc0	/* report type, and the unk byte */

#define	CMD_ENABLE		0xb4
#define	CMD_SEND_FIRMWARE	0x95
#define	CMD_RESET_IFACE		0x40	/* power method, iface, state[, changed] */
#define	CMD_ACK_GPIO		0xa1
#define	POWER_METHOD_2		2
#define	POWER_OFF		0
#define	POWER_ON		2

/* comm (interface 0) notifications */
#define	NOTIFY_INIT		0xf0
#define	NOTIFY_READY		0xf1
#define	NOTIFY_GPIO		0xa0

/* Trackpad firmware file ("HIDF" header, then the blob the MTP takes). */
struct mtp_fw_header {
	uint32_t	magic;
	uint32_t	version;
	uint32_t	hdr_length;
	uint32_t	data_length;
	uint32_t	iface_offset;	/* byte to patch with the iface number */
	uint32_t	pad[3];
};
#define	MTP_FW_MAGIC		0x46444948	/* "HIDF" */
#define	INIT_BLK_DESCRIPTOR	0
#define	INIT_BLK_GPIO		1	/* u16 unk, u16 id, char name[32] */
#define	INIT_BLK_END		2

/*
 * The trackpad AFE reset: SMC GPIO 28, key gP1c, driven with pKW4 payloads
 * (0x10000 | asserted), as aurora's dchid_reset_interface. Active low.
 */
#define	SMC_KEY_GP1C		0x67503163
#define	AFE_RESET_PAYLOAD(on)	(0x10000u | ((on) ? 1 : 0))

/* GPIO command from the MTP: a0 <iface> <gpio> <unk> <cmd> */
#define	GPIO_CMD_PULSE		3
#define	GPIO_RET_ERROR		0xe000f00d	/* as aurora's dchid */

#define	MTP_MAX_IFACES		8

struct mtp_iface {
	struct apple_mtp_softc	*sc;
	uint8_t			id;
	char			name[17];
	uint8_t			*rdesc;
	size_t			rdesc_len;
	bool			want_enable;
	bool			ready;
	uint8_t			tx_seq;
	/* the GPIO the interface announced, if any */
	bool			gpio_announced;
	uint16_t		gpio_id;
	char			gpio_name[33];

	device_t		hidbus;
	struct hid_device_info	hw;
	hid_intr_t		*intr;
	void			*intr_ctx;
	bool			open;

	/* multi-touch: the contacts the last report had on the pad */
	uint8_t			tp_ids[5];	/* MT_TP_CONTACTS */
	int			tp_ndown;
};

struct mtp_report {
	struct mtp_iface	*ifc;
	size_t			len;
	uint8_t			data[PKT_MAX];
};

struct apple_mtp_softc {
	device_t		dev;
	vm_offset_t		asc;
	vm_offset_t		mbox;
	vm_offset_t		dc;		/* DockChannel "data" FIFO */
	vm_offset_t		dc_cfg;		/* its "config" */
	vm_offset_t		dc_irq;		/* the block's "irq", if used */
	uint32_t		rx_bit;		/* our rx line in it */
	struct resource		*irq_res;
	void			*irq_tag;
	bool			irq_live;	/* mtp_intr delivers input */
	bool			delivering;	/* a mtp_deliver is running */
	u_int			irq_empty;	/* interrupts in a row, no packet */
	u_long			packets;	/* packets read */
	bus_addr_t		sram_pa;	/* the IOP's own SRAM */
	bus_size_t		sram_size;
	bool			live;		/* adopted from U-Boot, running */
	phandle_t		hid_node;
	struct apple_rtkit	*rtk;
	uint64_t		iova_next, iova_end;	/* dma-range window */

	struct mtx		mtx;		/* rtkit, FIFO, iface state */
	struct callout		poll;
	bool			ctl_pending;	/* device control awaiting ack */
	uint8_t			ctl_iface;	/* where it was sent */
	uint32_t		ctl_retcode;
	uint8_t			*ctl_resp;	/* get-report reply, if any */
	size_t			ctl_resp_len;	/* its size, then length */
	uint8_t			gpio_ack[16];	/* GPIO request to ack, if len */
	size_t			gpio_ack_len;
	uint8_t			gpio_req[11];	/* GPIO request to carry out */
	size_t			gpio_req_len;
	struct task		gpio_task;	/* carries out gpio_req */
	struct task		tp_task;	/* trackpad bring-up */
	eventhandler_tag	mountroot_tag;
	u_long			reports;	/* input reports delivered */
	struct mtp_iface	ifaces[MTP_MAX_IFACES];
	uint8_t			pkt[PKT_HDR_LEN + PKT_MAX + 4];
	struct mtp_report	rep;		/* handed to hidbus unlocked */
};

#define	DC_RD4(sc, o)		(*(volatile uint32_t *)((sc)->dc + (o)))
#define	DC_WR4(sc, o, v)	(*(volatile uint32_t *)((sc)->dc + (o)) = (v))

static int
mtp_buf_map(void *arg, vm_paddr_t pa, size_t size, uint64_t *iova)
{
	struct apple_mtp_softc *sc = arg;
	int error;

	/* An adopted session keeps U-Boot's DART bypass: IOVA == PA. */
	if (sc->live) {
		*iova = pa;
		return (0);
	}
	size = roundup2(size, 16384);
	if (sc->iova_next + size > sc->iova_end)
		return (ENOSPC);
	error = apple_dart_map(sc->dev, sc->iova_next, pa, size);
	if (error != 0)
		return (error);
	*iova = sc->iova_next;
	sc->iova_next += size;
	return (0);
}

/*
 * A buffer the firmware placed itself: in its own SRAM (where a previous
 * stage's session, e.g. U-Boot's keyboard driver, left it; SRAM is addressed
 * by its physical address), or else find it in the DART table.
 */
static int
mtp_buf_lookup(void *arg, uint64_t iova, size_t size, vm_paddr_t *pa)
{
	struct apple_mtp_softc *sc = arg;

	if (sc->sram_size != 0 && iova >= sc->sram_pa &&
	    iova + size <= sc->sram_pa + sc->sram_size) {
		*pa = iova;
		return (0);
	}
	return (apple_dart_lookup(iova, size, pa));
}

static const struct apple_rtkit_ops mtp_rtkit_ops = {
	.buf_map = mtp_buf_map,
	.buf_lookup = mtp_buf_lookup,
};

/* Drive the trackpad AFE reset (sleepable: an SMC key write). */
static int
mtp_afe_reset(struct apple_mtp_softc *sc, bool assert)
{
	int error;

	error = apple_smc_write_u32(SMC_KEY_GP1C, AFE_RESET_PAYLOAD(assert));
	if (error != 0)
		device_printf(sc->dev, "AFE reset %s failed: %d\n",
		    assert ? "assert" : "release", error);
	return (error);
}

/*
 * Carry out a GPIO command from the MTP and queue its ack: a pulse on the
 * GPIO the interface announced, as aurora's dchid_handle_gpio. Only the
 * AFE reset is wired up; anything else is acked as failed.
 */
static void
mtp_gpio_task(void *arg, int pending)
{
	struct apple_mtp_softc *sc = arg;
	struct mtp_iface *ifc;
	uint8_t req[sizeof(sc->gpio_req)];
	size_t len;
	uint32_t ret;

	mtx_lock(&sc->mtx);
	len = sc->gpio_req_len;
	memcpy(req, sc->gpio_req, len);
	sc->gpio_req_len = 0;
	mtx_unlock(&sc->mtx);
	if (len < 5)
		return;

	ret = GPIO_RET_ERROR;
	ifc = req[1] < MTP_MAX_IFACES ? &sc->ifaces[req[1]] : NULL;
	if (ifc == NULL || !ifc->gpio_announced || req[2] != ifc->gpio_id)
		device_printf(sc->dev, "GPIO command for unannounced GPIO "
		    "%u on interface %u\n", req[2], req[1]);
	else if (strcmp(ifc->gpio_name, "afe-reset") != 0)
		device_printf(sc->dev, "%s: GPIO %s not wired up\n",
		    ifc->name, ifc->gpio_name);
	else if (req[4] != GPIO_CMD_PULSE)
		device_printf(sc->dev, "%s: unknown GPIO command %u\n",
		    ifc->name, req[4]);
	else if (mtp_afe_reset(sc, true) == 0) {
		pause("mtpgpio", MAX(1, hz / 100));
		if (mtp_afe_reset(sc, false) == 0)
			ret = 0;
	}

	mtx_lock(&sc->mtx);
	sc->gpio_ack[0] = CMD_ACK_GPIO;
	le32enc(sc->gpio_ack + 1, ret);
	memcpy(sc->gpio_ack + 5, req, len);
	sc->gpio_ack_len = 5 + len;
	mtx_unlock(&sc->mtx);
}

/* The IOVA window the firmware accepts: <&dart>'s "apple,dma-range". */
static int
mtp_dma_window(struct apple_mtp_softc *sc, phandle_t node)
{
	pcell_t iommu[2], range[4];

	if (OF_getencprop(node, "iommus", iommu, sizeof(iommu)) !=
	    sizeof(iommu) ||
	    OF_getencprop(OF_node_from_xref(iommu[0]), "apple,dma-range",
	    range, sizeof(range)) != sizeof(range)) {
		device_printf(sc->dev, "no DART apple,dma-range\n");
		return (ENXIO);
	}
	sc->iova_next = (uint64_t)range[0] << 32 | range[1];
	sc->iova_end = sc->iova_next + ((uint64_t)range[2] << 32 | range[3]);
	return (0);
}

/* Interfaces we wait for at attach (ready), and the ones given to hidbus. */
static const char *mtp_wait_ifaces[] = { "keyboard" };
static const char *mtp_hid_ifaces[] = { "keyboard", "multi-touch" };

/* 0x75 multitouch frame: header, then 30-byte contact records. */
#define	MT_REPORT_ID		0x75
#define	MT_HDR_LEN		38
#define	MT_HDR_COUNT		22
#define	MT_HDR_BUTTONS		23
#define	MT_REC_LEN		30
#define	MT_REC_ID		0	/* low byte: contact id */
#define	MT_REC_STATE		1	/* high byte: contact state */
/*
 * Records stay in the frame after their finger lifts, in state 7 and then
 * 0, and the firmware never sends an empty frame; a contact is on the pad
 * in states 3 (new) to 5 (lifting), as in aurora's hid-magicmouse.
 */
#define	MT_STATE_TOUCHING(s)	((s) >= 3 && (s) <= 5)
#define	MT_REC_X		4	/* signed 16-bit, ~0.01 mm */
#define	MT_REC_Y		6	/* signed 16-bit, up is positive */
#define	MT_REC_PRESSURE		26	/* 16-bit, ~40 resting, ~300 clicked */

/*
 * Touch area in record units (0.01 mm): what the J815's firmware reports
 * in feature report MT_DIM_REPORT_ID. The trackpad task logs that report
 * to check against these, because hmt(4) reads the descriptor when hidbus
 * attaches, before the firmware is loaded.
 */
#define	MT_TP_MIN_X		(-6789)
#define	MT_TP_MAX_X		7298
#define	MT_TP_MIN_Y		(-180)
#define	MT_TP_MAX_Y		8145
#define	MT_TP_WIDTH		14267
#define	MT_TP_HEIGHT		8509
#define	MT_DIM_REPORT_ID	0xd9

/*
 * Report 3, a Windows Precision Touchpad that hmt(4) drives (libinput
 * then does pointer, taps, clicks, scrolling and gestures): MT_TP_CONTACTS
 * fingers of tip switch, contact id, X and Y; the contact count; the
 * button. X runs from 0 at the left, Y from 0 at the top (hmt reads
 * fields unsigned). The contact count maximum is a feature hmt can't
 * read (get_report fails) and so takes from its logical maximum.
 */
#define	MT_TP_REPORT_ID		3
#define	MT_TP_CONTACTS		5
#define	MT_TP_CONTACT_LEN	6
#define	MT_TP_REPORT_LEN	(1 + MT_TP_CONTACTS * MT_TP_CONTACT_LEN + 2)
#define	MT_LE16(v)		((v) & 0xff), (((v) >> 8) & 0xff)
#define	MT_TP_FINGER							\
	0x05, 0x0d, 0x09, 0x22, 0xa1, 0x02,		/* finger */	\
	0x09, 0x42, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x01,	\
	0x81, 0x02,					/* tip switch */ \
	0x95, 0x07, 0x81, 0x03,				/* padding */	\
	0x09, 0x51, 0x26, MT_LE16(255), 0x75, 0x08, 0x95, 0x01,		\
	0x81, 0x02,					/* contact id */ \
	0x05, 0x01, 0x55, 0x0d, 0x65, 0x11,	/* 10^-3 cm (0.01 mm) */ \
	0x09, 0x30, 0x26, MT_LE16(MT_TP_MAX_X - MT_TP_MIN_X),		\
	0x46, MT_LE16(MT_TP_WIDTH), 0x75, 0x10, 0x81, 0x02, /* X */	\
	0x09, 0x31, 0x26, MT_LE16(MT_TP_MAX_Y - MT_TP_MIN_Y),		\
	0x46, MT_LE16(MT_TP_HEIGHT), 0x81, 0x02,	/* Y */		\
	0x55, 0x00, 0x65, 0x00, 0x45, 0x00,				\
	0xc0
static const uint8_t mtp_tp_rdesc[] = {
	0x05, 0x0d, 0x09, 0x05, 0xa1, 0x01, 0x85, MT_TP_REPORT_ID,
	MT_TP_FINGER, MT_TP_FINGER, MT_TP_FINGER, MT_TP_FINGER, MT_TP_FINGER,
	0x05, 0x0d, 0x09, 0x54, 0x25, MT_TP_CONTACTS, 0x75, 0x08, 0x95, 0x01,
	0x81, 0x02,					/* contact count */
	0x05, 0x09, 0x09, 0x01, 0x25, 0x01, 0x75, 0x01, 0x81, 0x02,
	0x95, 0x07, 0x81, 0x03,				/* button, padding */
	0x05, 0x0d, 0x09, 0x55, 0x25, MT_TP_CONTACTS, 0x75, 0x08, 0x95, 0x01,
	0xb1, 0x02,					/* contact count max */
	0xc0,
};

static uint32_t
mtp_checksum(const uint8_t *p, size_t len)
{
	uint32_t sum = 0;
	size_t i;

	for (i = 0; i + 4 <= len; i += 4)
		sum += le32dec(p + i);
	return (~sum);
}

/* Read len bytes, waiting up to ~10 ms for each to arrive. */
static int
mtp_dc_read(struct apple_mtp_softc *sc, uint8_t *buf, size_t len)
{
	size_t i;
	int w;

	for (i = 0; i < len; i++) {
		for (w = 0; DC_RD4(sc, DC_RX_COUNT) == 0; w++) {
			if (w == 10000)
				return (ETIMEDOUT);
			DELAY(1);
		}
		buf[i] = DC_RD4(sc, DC_RX_8) >> 8;
	}
	return (0);
}

static int
mtp_dc_write(struct apple_mtp_softc *sc, const uint8_t *buf, size_t len)
{
	size_t i;
	int w;

	for (i = 0; i < len; i++) {
		for (w = 0; DC_RD4(sc, DC_TX_FREE) == 0; w++) {
			if (w == 10000)
				return (ETIMEDOUT);
			DELAY(1);
		}
		DC_WR4(sc, DC_TX_8, buf[i]);
	}
	return (0);
}

static int
mtp_send(struct apple_mtp_softc *sc, struct mtp_iface *ifc, uint16_t flags,
    const void *body, size_t len)
{
	uint8_t pkt[PKT_HDR_LEN + 8 + 64 + 4];
	size_t plen = roundup2(8 + len, 4);

	if (8 + len > 64 + 8)
		return (EINVAL);
	memset(pkt, 0, sizeof(pkt));
	pkt[0] = PKT_HDR_LEN;
	pkt[1] = PKT_TYPE_TX;
	le16enc(pkt + 2, plen);
	pkt[4] = ifc->tx_seq++;
	pkt[5] = ifc->id;
	le16enc(pkt + 8, flags);		/* message header */
	le16enc(pkt + 10, len);
	memcpy(pkt + 16, body, len);
	le32enc(pkt + PKT_HDR_LEN + plen,
	    mtp_checksum(pkt, PKT_HDR_LEN + plen));
	return (mtp_dc_write(sc, pkt, PKT_HDR_LEN + plen + 4));
}

static void
mtp_comm_init_msg(struct apple_mtp_softc *sc, const uint8_t *m, size_t len)
{
	struct mtp_iface *ifc;
	size_t off;
	uint16_t type, blen;

	/* f0 01 00 <id> <name[16]> <more u16> then {type, len, payload}... */
	if (len < 22 || m[3] >= MTP_MAX_IFACES)
		return;
	ifc = &sc->ifaces[m[3]];
	ifc->id = m[3];
	memcpy(ifc->name, m + 4, 16);
	ifc->name[16] = '\0';
	for (off = 22; off + 4 <= len; off += 4 + blen) {
		type = le16dec(m + off);
		blen = le16dec(m + off + 2);
		if (off + 4 + blen > len)
			break;
		if (type == INIT_BLK_DESCRIPTOR && ifc->rdesc == NULL) {
			ifc->rdesc = malloc(blen, M_DEVBUF, M_NOWAIT);
			if (ifc->rdesc != NULL) {
				memcpy(ifc->rdesc, m + off + 4, blen);
				ifc->rdesc_len = blen;
			}
		}
		if (type == INIT_BLK_GPIO && blen >= 4 && !ifc->gpio_announced) {
			ifc->gpio_id = le16dec(m + off + 4 + 2);
			memcpy(ifc->gpio_name, m + off + 8,
			    MIN(blen - 4, sizeof(ifc->gpio_name) - 1));
			ifc->gpio_announced = true;
			if (bootverbose)
				device_printf(sc->dev, "%s: GPIO %u \"%s\"\n",
				    ifc->name, ifc->gpio_id, ifc->gpio_name);
		}
		if (type == INIT_BLK_END)
			break;
	}
	if (m[20] == 0)				/* no more init packets */
		ifc->want_enable = true;
}

/*
 * Turn a multitouch frame into a touchpad report (mtp_tp_rdesc): the
 * first MT_TP_CONTACTS contacts on the pad, then those of the last report
 * that have lifted, with the tip switch off (hmt releases a contact only
 * that way), and the button.
 */
static void
mtp_mt_frame(struct apple_mtp_softc *sc, struct mtp_iface *ifc,
    const uint8_t *p, size_t len)
{
	const uint8_t *rec;
	uint8_t *r, *f;
	int nrec, n, ndown, x, y;
	bool down;

	if (len < MT_HDR_LEN || p[0] != MT_REPORT_ID)
		return;
	nrec = p[MT_HDR_COUNT];
	if (MT_HDR_LEN + (size_t)nrec * MT_REC_LEN > len)
		return;
	if (!ifc->open || ifc->intr == NULL || sc->rep.ifc != NULL)
		return;

	r = sc->rep.data;
	memset(r, 0, MT_TP_REPORT_LEN);
	r[0] = MT_TP_REPORT_ID;
	n = 0;
	for (int i = 0; i < nrec && n < MT_TP_CONTACTS; i++) {
		rec = p + MT_HDR_LEN + i * MT_REC_LEN;
		if (!MT_STATE_TOUCHING(rec[MT_REC_STATE]))
			continue;
		x = (int16_t)le16dec(rec + MT_REC_X) - MT_TP_MIN_X;
		y = MT_TP_MAX_Y - (int16_t)le16dec(rec + MT_REC_Y);
		f = r + 1 + n * MT_TP_CONTACT_LEN;
		f[0] = 1;				/* tip switch */
		f[1] = rec[MT_REC_ID];
		le16enc(f + 2, MAX(0, MIN(MT_TP_MAX_X - MT_TP_MIN_X, x)));
		le16enc(f + 4, MAX(0, MIN(MT_TP_MAX_Y - MT_TP_MIN_Y, y)));
		n++;
	}
	ndown = n;
	for (int j = 0; j < ifc->tp_ndown && n < MT_TP_CONTACTS; j++) {
		down = false;
		for (int i = 0; i < ndown; i++)
			down |= r[2 + i * MT_TP_CONTACT_LEN] == ifc->tp_ids[j];
		if (!down)
			r[2 + n++ * MT_TP_CONTACT_LEN] = ifc->tp_ids[j];
	}
	for (int i = 0; i < ndown; i++)
		ifc->tp_ids[i] = r[2 + i * MT_TP_CONTACT_LEN];
	ifc->tp_ndown = ndown;
	r[1 + MT_TP_CONTACTS * MT_TP_CONTACT_LEN] = n;
	r[2 + MT_TP_CONTACTS * MT_TP_CONTACT_LEN] = p[MT_HDR_BUTTONS] & 1;
	sc->rep.ifc = ifc;
	sc->rep.len = MT_TP_REPORT_LEN;
}

/* Handle one packet; an input report is copied to sc->rep. */
static void
mtp_packet(struct apple_mtp_softc *sc, uint8_t iface, uint8_t *p, size_t len)
{
	struct mtp_iface *ifc;
	uint16_t flags, mlen;

	if (len < 8 || iface >= MTP_MAX_IFACES)
		return;
	flags = le16dec(p);
	mlen = le16dec(p + 2);
	if (8 + (size_t)mlen > len)
		return;
	p += 8;
	ifc = &sc->ifaces[iface];

	if ((flags & MSG_FLAGS_GROUP) == MSG_FLAGS_CONTROL) {
		/* The ack of our command; a get-report reply follows its id. */
		if (!sc->ctl_pending || iface != sc->ctl_iface)
			return;
		sc->ctl_retcode = le32dec(p - 4);
		if (sc->ctl_resp != NULL) {
			sc->ctl_resp_len = MIN(sc->ctl_resp_len,
			    mlen > 0 ? mlen - 1u : 0);
			memcpy(sc->ctl_resp, p + 1, sc->ctl_resp_len);
		}
		sc->ctl_pending = false;
		wakeup(&sc->ctl_pending);	/* mtp_cmd */
		return;
	}
	if (flags != MSG_FLAGS_REPORT || mlen == 0)
		return;
	if (iface == 0) {
		if (p[0] == NOTIFY_INIT && mlen >= 2 && p[1] == 0x01)
			mtp_comm_init_msg(sc, p, mlen);
		else if (p[0] == NOTIFY_READY && mlen >= 2 &&
		    p[1] < MTP_MAX_IFACES) {
			sc->ifaces[p[1]].ready = true;
			if (bootverbose)
				device_printf(sc->dev, "%s ready\n",
				    sc->ifaces[p[1]].name);
		} else if (p[0] == NOTIFY_GPIO && mlen >= 5 &&
		    mlen <= sizeof(sc->gpio_req) && sc->gpio_req_len == 0) {
			/* SMC writes sleep: carry it out in a task. */
			if (bootverbose)
				device_printf(sc->dev, "GPIO request %*D\n",
				    (int)mlen, p, " ");
			memcpy(sc->gpio_req, p, mlen);
			sc->gpio_req_len = mlen;
			taskqueue_enqueue(taskqueue_thread, &sc->gpio_task);
		}
		return;
	}
	if (strcmp(ifc->name, "multi-touch") == 0) {
		mtp_mt_frame(sc, ifc, p, mlen);
		return;
	}
	if (ifc->open && ifc->intr != NULL && sc->rep.ifc == NULL) {
		sc->rep.ifc = ifc;
		sc->rep.len = mlen;
		memcpy(sc->rep.data, p, mlen);
	}
}

/* Read and handle at most one packet. Returns true if one was read. */
static bool
mtp_receive(struct apple_mtp_softc *sc)
{
	uint8_t *pkt = sc->pkt;
	uint16_t plen;

	mtx_assert(&sc->mtx, MA_OWNED);
	if (DC_RD4(sc, DC_RX_COUNT) < PKT_HDR_LEN)
		return (false);
	if (mtp_dc_read(sc, pkt, PKT_HDR_LEN) != 0)
		return (false);
	sc->packets++;
	plen = le16dec(pkt + 2);
	if (pkt[0] != PKT_HDR_LEN || plen > PKT_MAX) {
		device_printf(sc->dev, "bad packet header %8D\n", pkt, " ");
		while (DC_RD4(sc, DC_RX_COUNT) != 0)	/* resync */
			(void)DC_RD4(sc, DC_RX_8);
		return (false);
	}
	if (mtp_dc_read(sc, pkt + PKT_HDR_LEN, plen + 4) != 0) {
		device_printf(sc->dev, "short packet\n");
		return (false);
	}
	if (mtp_checksum(pkt, PKT_HDR_LEN + plen) !=
	    le32dec(pkt + PKT_HDR_LEN + plen)) {
		device_printf(sc->dev, "packet checksum mismatch, dropped\n");
		return (true);
	}
	mtp_packet(sc, pkt[5], pkt + PKT_HDR_LEN, plen);
	return (true);
}

/* Service RTKit, enable announced devices, read packets until a report. */
static void
mtp_work(struct apple_mtp_softc *sc)
{
	struct mtp_iface *ifc;
	uint8_t cmd[2];
	int i;

	mtx_assert(&sc->mtx, MA_OWNED);
	apple_rtkit_poll(sc->rtk);
	if (!sc->ctl_pending && sc->gpio_ack_len != 0) {
		if (mtp_send(sc, &sc->ifaces[0], MSG_FLAGS_CONTROL,
		    sc->gpio_ack, sc->gpio_ack_len) == 0)
			sc->ctl_pending = true;
		sc->gpio_ack_len = 0;
	}
	if (!sc->ctl_pending) {
		for (i = 1; i < MTP_MAX_IFACES; i++) {
			ifc = &sc->ifaces[i];
			if (!ifc->want_enable)
				continue;
			ifc->want_enable = false;
			cmd[0] = CMD_ENABLE;
			cmd[1] = ifc->id;
			if (mtp_send(sc, &sc->ifaces[0], MSG_FLAGS_CONTROL,
			    cmd, sizeof(cmd)) == 0)
				sc->ctl_pending = true;
			break;
		}
	}
	while (sc->rep.ifc == NULL && mtp_receive(sc))
		;
}

/* Deliver a report collected under the lock, with the lock dropped. */
static void
mtp_deliver(struct apple_mtp_softc *sc)
{
	struct mtp_iface *ifc;

	mtx_assert(&sc->mtx, MA_OWNED);
	/*
	 * One deliverer at a time (interrupt, callout, mtp_cmd): another
	 * would hand sc->rep to hidbus a second time while the lock is
	 * dropped. The running one keeps reading until the FIFO is empty.
	 */
	if (sc->delivering)
		return;
	sc->delivering = true;
	while ((ifc = sc->rep.ifc) != NULL) {
		mtx_unlock(&sc->mtx);
		ifc->intr(ifc->intr_ctx, sc->rep.data, sc->rep.len);
		mtx_lock(&sc->mtx);
		sc->reports++;
		sc->rep.ifc = NULL;
		mtp_work(sc);
	}
	sc->delivering = false;
}

/*
 * The FIFO holds a packet header. Clear the flag before reading, so a
 * packet that lands after the FIFO is drained raises the line again.
 */
static void
mtp_intr(void *arg)
{
	struct apple_mtp_softc *sc = arg;

	u_long seen;

	mtx_lock(&sc->mtx);
	*(volatile uint32_t *)(sc->dc_irq + DCI_FLAG) = sc->rx_bit;
	seen = sc->packets;
	mtp_work(sc);
	mtp_deliver(sc);
	/* A line that stays up with nothing to read: back to polling. */
	if (sc->packets != seen)
		sc->irq_empty = 0;
	else if (++sc->irq_empty == 1000) {
		*(volatile uint32_t *)(sc->dc_irq + DCI_MASK) &= ~sc->rx_bit;
		sc->irq_live = false;
		device_printf(sc->dev, "DockChannel IRQ stuck, polling input\n");
	}
	mtx_unlock(&sc->mtx);
}

static void
mtp_poll(void *arg)
{
	struct apple_mtp_softc *sc = arg;

	mtx_lock(&sc->mtx);
	mtp_work(sc);
	mtp_deliver(sc);
	if (!apple_rtkit_crashed(sc->rtk))
		callout_schedule(&sc->poll,
		    sc->irq_live ? MTP_POLL_IRQ : MTP_POLL);
	mtx_unlock(&sc->mtx);
}

static int
mtp_map_reg(device_t dev, phandle_t node, const char *name, vm_offset_t *va)
{
	bus_addr_t pa;
	bus_size_t size;
	int idx;

	if (ofw_bus_find_string_index(node, "reg-names", name, &idx) != 0 ||
	    ofw_reg_to_paddr(node, idx, &pa, &size, NULL) != 0) {
		device_printf(dev, "no \"%s\" registers\n", name);
		return (ENXIO);
	}
	*va = (vm_offset_t)pmap_mapdev_attr(pa, size, VM_MEMATTR_DEVICE_NP);
	return (0);
}

/* Cell 0 of entry "name" of a node's interrupts (interrupt-names). */
static int
mtp_intr_cells(phandle_t node, const char *name, phandle_t *iparent,
    pcell_t *out, int *ncellsp)
{
	pcell_t *cells;
	int idx, n, ncells;

	idx = 0;
	if (name != NULL && ofw_bus_find_string_index(node, "interrupt-names",
	    name, &idx) != 0)
		return (ENXIO);
	*iparent = ofw_bus_find_iparent(node);		/* an xref */
	if (OF_searchencprop(OF_node_from_xref(*iparent), "#interrupt-cells",
	    &ncells, sizeof(ncells)) == -1 || ncells < 1 || ncells > 4)
		return (ENXIO);
	n = OF_getencprop_alloc_multi(node, "interrupts", sizeof(*cells),
	    (void **)&cells);
	if (n < (idx + 1) * ncells) {
		if (n > 0)
			OF_prop_free(cells);
		return (ENXIO);
	}
	memcpy(out, &cells[idx * ncells], ncells * sizeof(*cells));
	*ncellsp = ncells;
	OF_prop_free(cells);
	return (0);
}

/*
 * Take the FIFO's "rx" line: a line of the DockChannel block (the FIFO's
 * parent), which has no driver of its own; its AIC line becomes our IRQ.
 * Called with input already flowing; on failure we keep polling.
 */
static int
mtp_irq_setup(struct apple_mtp_softc *sc)
{
	phandle_t block, iparent;
	pcell_t cells[4];
	uint32_t mask;
	u_int vec;
	int error, ncells, rid;

	block = OF_parent(sc->hid_node);
	if (!ofw_bus_node_is_compatible(block, "apple,dockchannel"))
		return (ENXIO);
	error = mtp_intr_cells(sc->hid_node, "rx", &iparent, cells, &ncells);
	if (error != 0 || OF_node_from_xref(iparent) != block || cells[0] > 31)
		return (ENXIO);
	sc->rx_bit = 1u << cells[0];
	if (mtp_map_reg(sc->dev, sc->hid_node, "config", &sc->dc_cfg) != 0 ||
	    mtp_map_reg(sc->dev, block, "irq", &sc->dc_irq) != 0)
		return (ENXIO);
	error = mtp_intr_cells(block, NULL, &iparent, cells, &ncells);
	if (error != 0)
		return (error);
	vec = ofw_bus_map_intr(sc->dev, iparent, ncells, cells);

	/* Masked until the handler is in place; raise it for a header. */
	mtx_lock(&sc->mtx);
	mask = *(volatile uint32_t *)(sc->dc_irq + DCI_MASK);
	*(volatile uint32_t *)(sc->dc_irq + DCI_MASK) = mask & ~sc->rx_bit;
	*(volatile uint32_t *)(sc->dc_cfg + DCC_RX_THRESH) = PKT_HDR_LEN;
	*(volatile uint32_t *)(sc->dc_irq + DCI_FLAG) = sc->rx_bit;
	mtx_unlock(&sc->mtx);

	for (rid = 0; bus_get_resource(sc->dev, SYS_RES_IRQ, rid, NULL,
	    NULL) == 0; rid++)
		;
	error = bus_set_resource(sc->dev, SYS_RES_IRQ, rid, vec, 1);
	if (error != 0)
		return (error);
	sc->irq_res = bus_alloc_resource_any(sc->dev, SYS_RES_IRQ, &rid,
	    RF_ACTIVE);
	if (sc->irq_res == NULL)
		return (ENXIO);
	error = bus_setup_intr(sc->dev, sc->irq_res, INTR_TYPE_MISC |
	    INTR_MPSAFE, NULL, mtp_intr, sc, &sc->irq_tag);
	if (error != 0) {
		bus_release_resource(sc->dev, SYS_RES_IRQ, rid, sc->irq_res);
		sc->irq_res = NULL;
		return (error);
	}

	mtx_lock(&sc->mtx);
	sc->irq_live = true;
	mask = *(volatile uint32_t *)(sc->dc_irq + DCI_MASK);
	*(volatile uint32_t *)(sc->dc_irq + DCI_MASK) = mask | sc->rx_bit;
	mtx_unlock(&sc->mtx);
	device_printf(sc->dev, "input on DockChannel IRQ (line %u, irq %u)\n",
	    ffs(sc->rx_bit) - 1, vec);
	return (0);
}

/*
 * Send a device-control command to an interface and wait for its ack
 * (sleepable). A get-report reply goes to resp, its length to *resp_len.
 */
static int
mtp_cmd(struct apple_mtp_softc *sc, uint8_t iface, uint16_t flags,
    const void *cmd, size_t len, void *resp, size_t *resp_len)
{
	int i, error;

	mtx_lock(&sc->mtx);
	for (i = 0; sc->ctl_pending; i++) {
		if (i == 100) {
			mtx_unlock(&sc->mtx);
			return (EBUSY);
		}
		mtx_sleep(&sc->ctl_pending, &sc->mtx, 0, "mtpcmd", hz / 100);
	}
	error = mtp_send(sc, &sc->ifaces[iface], flags, cmd, len);
	if (error == 0) {
		sc->ctl_pending = true;
		sc->ctl_iface = iface;
		sc->ctl_resp = resp;
		sc->ctl_resp_len = resp != NULL ? *resp_len : 0;
	}
	for (i = 0; error == 0 && sc->ctl_pending; i++) {
		if (i == 200) {
			error = ETIMEDOUT;
			break;
		}
		mtp_work(sc);
		mtp_deliver(sc);
		if (sc->ctl_pending)
			mtx_sleep(&sc->ctl_pending, &sc->mtx, 0, "mtpack",
			    hz / 100);
	}
	if (error == 0 && sc->ctl_retcode != 0) {
		device_printf(sc->dev, "command %#x failed: %#x\n",
		    *(const uint8_t *)cmd, sc->ctl_retcode);
		error = EIO;
	}
	if (error == 0 && resp != NULL)
		*resp_len = sc->ctl_resp_len;
	/* A late ack must not write to resp; one off comm never clears. */
	sc->ctl_resp = NULL;
	if (iface != 0)
		sc->ctl_pending = false;
	sc->ctl_iface = 0;
	mtx_unlock(&sc->mtx);
	return (error);
}

static int
mtp_comm_cmd(struct apple_mtp_softc *sc, const void *cmd, size_t len)
{
	return (mtp_cmd(sc, 0, MSG_FLAGS_CONTROL, cmd, len, NULL, NULL));
}

/*
 * Power method 2 transition: announce it (WillChange), drive the AFE reset
 * to the new state, give it 50 ms, confirm it (HasChanged). The reset is
 * asserted for a power-off and released for a power-on, as aurora's
 * dchid_pm2_set_power.
 */
static int
mtp_pm2_set_power(struct apple_mtp_softc *sc, uint8_t iface, uint8_t state)
{
	uint8_t cmd[9] = { CMD_RESET_IFACE, POWER_METHOD_2, iface, state };
	int error;

	error = mtp_comm_cmd(sc, cmd, sizeof(cmd));
	if (error != 0)
		return (error);
	error = mtp_afe_reset(sc, state == POWER_OFF);
	if (error != 0)
		return (error);
	pause("mtpafe", hz / 20);
	cmd[4] = 1;				/* has changed */
	return (mtp_comm_cmd(sc, cmd, sizeof(cmd)));
}

static struct mtp_iface *
mtp_iface_by_name(struct apple_mtp_softc *sc, const char *name)
{
	int i;

	for (i = 1; i < MTP_MAX_IFACES; i++)
		if (strcmp(sc->ifaces[i].name, name) == 0)
			return (&sc->ifaces[i]);
	return (NULL);
}

/*
 * Log the touch area the firmware reports (width and height in 0.01 mm,
 * then the X and Y ranges), to check against mtp_tp_rdesc's.
 */
static void
mtp_trackpad_dims(struct apple_mtp_softc *sc, struct mtp_iface *ifc)
{
	uint8_t id = MT_DIM_REPORT_ID, d[16];
	size_t len = sizeof(d);
	int error, i;

	/* The firmware takes a moment to come up after the power cycle. */
	for (i = 0; i < 5; i++) {
		pause("mtpdim", hz / 5);
		len = sizeof(d);
		error = mtp_cmd(sc, ifc->id, MSG_FLAGS_GET_FEATURE, &id, 1, d,
		    &len);
		if (error == 0)
			break;
	}
	if (error != 0 || len < sizeof(d)) {
		device_printf(sc->dev, "trackpad dimensions: error %d, %zu "
		    "bytes\n", error, len);
		return;
	}
	device_printf(sc->dev, "trackpad dimensions %ux%u, X %d..%d, "
	    "Y %d..%d (descriptor: %ux%u, X %d..%d, Y %d..%d)\n",
	    le32dec(d), le32dec(d + 4), (int16_t)le16dec(d + 8),
	    (int16_t)le16dec(d + 12), (int16_t)le16dec(d + 10),
	    (int16_t)le16dec(d + 14), MT_TP_WIDTH, MT_TP_HEIGHT,
	    MT_TP_MIN_X, MT_TP_MAX_X, MT_TP_MIN_Y, MT_TP_MAX_Y);
}

/*
 * The trackpad (multi-touch) needs firmware from the filesystem: upload it,
 * then power-cycle the interface. Runs once root is mounted.
 */
static void
mtp_trackpad_task(void *arg, int pending)
{
	struct apple_mtp_softc *sc = arg;
	const struct firmware *fw;
	const struct mtp_fw_header *hdr;
	struct mtp_iface *ifc;
	phandle_t mt;
	char name[64];
	uint8_t *buf;
	uint64_t iova;
	size_t size;
	uint8_t cmd[16];
	int error;

	ifc = mtp_iface_by_name(sc, "multi-touch");
	mt = ofw_bus_find_child(sc->hid_node, "multi-touch");
	if (ifc == NULL || mt <= 0 ||
	    OF_getprop(mt, "firmware-name", name, sizeof(name)) <= 0)
		return;
	fw = firmware_get_flags(name, FIRMWARE_GET_NOWARN);
	if (fw == NULL) {
		device_printf(sc->dev, "no trackpad firmware /boot/firmware/%s\n",
		    name);
		return;
	}
	hdr = fw->data;
	if (fw->datasize < sizeof(*hdr) || hdr->magic != MTP_FW_MAGIC ||
	    hdr->version != 1 || hdr->hdr_length < sizeof(*hdr) ||
	    (size_t)hdr->hdr_length + hdr->data_length > fw->datasize ||
	    hdr->iface_offset >= hdr->data_length) {
		device_printf(sc->dev, "%s: bad firmware header\n", name);
		firmware_put(fw, FIRMWARE_UNLOAD);
		return;
	}
	size = roundup2(hdr->data_length, 16384);
	buf = contigmalloc(size, M_DEVBUF, M_WAITOK | M_ZERO, 0,
	    ~(vm_paddr_t)0, 16384, 0);
	memcpy(buf, (const uint8_t *)fw->data + hdr->hdr_length,
	    hdr->data_length);
	buf[hdr->iface_offset] = ifc->id;
	cpu_dcache_wb_range(buf, size);
	error = mtp_buf_map(sc, pmap_kextract((vm_offset_t)buf), size, &iova);
	if (error != 0)
		goto out;

	memset(cmd, 0, sizeof(cmd));
	cmd[0] = CMD_SEND_FIRMWARE;
	cmd[1] = 2;
	cmd[3] = ifc->id;
	le64enc(cmd + 4, iova);
	le32enc(cmd + 12, hdr->data_length);
	error = mtp_comm_cmd(sc, cmd, sizeof(cmd));
	device_printf(sc->dev, "trackpad firmware %s (%u bytes) sent: %d\n",
	    name, hdr->data_length, error);
	if (error == 0)
		error = mtp_pm2_set_power(sc, ifc->id, POWER_OFF);
	if (error == 0)
		error = mtp_pm2_set_power(sc, ifc->id, POWER_ON);
	device_printf(sc->dev, "trackpad power cycle: %d\n", error);
	if (error == 0)
		mtp_trackpad_dims(sc, ifc);
out:
	/* The MTP may keep using the buffer: never freed. */
	firmware_put(fw, FIRMWARE_UNLOAD);
}

static void
mtp_mountroot(void *arg)
{
	struct apple_mtp_softc *sc = arg;

	taskqueue_enqueue(taskqueue_thread, &sc->tp_task);
}

static int
apple_mtp_probe(device_t dev)
{
	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "apple,mtp"))
		return (ENXIO);
	device_set_desc(dev, "Apple MTP keyboard/trackpad controller");
	return (BUS_PROBE_DEFAULT);
}

static int
apple_mtp_add_hid(struct apple_mtp_softc *sc, struct mtp_iface *ifc)
{
	phandle_t kbd;
	pcell_t country;

	ifc->sc = sc;
	if (strcmp(ifc->name, "multi-touch") == 0) {
		/* Our own touchpad descriptor replaces the firmware's stub. */
		free(ifc->rdesc, M_DEVBUF);
		ifc->rdesc = __DECONST(uint8_t *, mtp_tp_rdesc);
		ifc->rdesc_len = sizeof(mtp_tp_rdesc);
	}
	snprintf(ifc->hw.name, sizeof(ifc->hw.name), "Apple MTP %s",
	    ifc->name);
	ifc->hw.idBus = BUS_SPI;
	ifc->hw.idVendor = 0x05ac;
	ifc->hw.idProduct = ifc->id;
	ifc->hw.rdescsize = ifc->rdesc_len;
	/* Writes (keyboard LEDs) become set_report, which we ignore. */
	hid_add_dynamic_quirk(&ifc->hw, HQ_NOWRITE);
	/*
	 * m1n1 sets hid-country-code from the ADT keyboard layout. Only an
	 * ISO keyboard (13) needs hkbd's `/< swap, as Linux's hid-apple.
	 */
	if (strcmp(ifc->name, "keyboard") == 0 && (kbd = ofw_bus_find_child(
	    sc->hid_node, "keyboard")) > 0 && OF_getencprop(kbd,
	    "hid-country-code", &country, sizeof(country)) == sizeof(country) &&
	    country != 13)
		hid_add_dynamic_quirk(&ifc->hw, HQ_APPLE_ANSI);

	ifc->hidbus = device_add_child(sc->dev, "hidbus", DEVICE_UNIT_ANY);
	if (ifc->hidbus == NULL)
		return (ENOMEM);
	device_set_ivars(ifc->hidbus, &ifc->hw);
	return (0);
}

/*
 * U-Boot's keyboard driver hands the MTP over running (aurora's
 * "mtp-live-v1": its firmware can't be restarted once quiesced) and lists
 * the system-endpoint buffers it gave the firmware, 5 cells each
 * <endpoint, iova hi, iova lo, size, mapped>. Returns the buffer count, 0
 * if there is no live session to adopt.
 */
#define	MTP_LIVE_MAX_BUFS	4
static int
mtp_live_handoff(struct apple_mtp_softc *sc, phandle_t node,
    struct apple_rtkit_inherited *bufs)
{
	pcell_t cells[MTP_LIVE_MAX_BUFS * 5];
	char handoff[16];
	ssize_t len;
	int i, n;

	if (OF_getprop(node, "apple,rtkit-handoff", handoff,
	    sizeof(handoff)) <= 0 ||
	    strncmp(handoff, "mtp-live-v1", sizeof(handoff)) != 0)
		return (0);
	if ((*(volatile uint32_t *)(sc->asc + 0x44) & (1 << 4)) == 0) {
		device_printf(sc->dev, "live handoff without a running IOP\n");
		return (0);
	}
	len = OF_getencprop(node, "apple,rtkit-buffers", cells, sizeof(cells));
	if (len <= 0 || len % (5 * sizeof(pcell_t)) != 0) {
		device_printf(sc->dev, "live handoff without a buffer list\n");
		return (0);
	}
	n = len / (5 * sizeof(pcell_t));
	for (i = 0; i < n; i++) {
		bufs[i].ep = cells[i * 5];
		bufs[i].iova = (uint64_t)cells[i * 5 + 1] << 32 | cells[i * 5 + 2];
		bufs[i].size = cells[i * 5 + 3];
	}
	return (n);
}

static int
apple_mtp_attach(device_t dev)
{
	struct apple_mtp_softc *sc = device_get_softc(dev);
	struct apple_rtkit_inherited live_bufs[MTP_LIVE_MAX_BUFS];
	phandle_t node, hid;
	pcell_t xref, helper;
	bus_addr_t pa;
	bus_size_t size;
	struct mtp_iface *ifc;
	int error, i, j, n;

	sc->dev = dev;
	node = ofw_bus_get_node(dev);
	mtx_init(&sc->mtx, "apple_mtp", NULL, MTX_DEF);
	callout_init(&sc->poll, 1);
	TASK_INIT(&sc->gpio_task, 0, mtp_gpio_task, sc);

	/* The HID FIFO pair is in the DockChannel node naming us as helper. */
	xref = OF_xref_from_node(node);
	hid = ofw_bus_find_compatible(OF_finddevice("/"),
	    "apple,dockchannel-hid");
	if (hid > 0 && (OF_getencprop(hid, "apple,helper-cpu", &helper,
	    sizeof(helper)) <= 0 || helper != xref))
		hid = 0;
	if (hid <= 0) {
		device_printf(dev, "no DockChannel HID node\n");
		return (ENXIO);
	}

	if (ofw_reg_to_paddr(node, 0, &pa, &size, NULL) != 0)
		return (ENXIO);
	sc->asc = (vm_offset_t)pmap_mapdev(pa, size);
	if (ofw_reg_to_paddr(node, 1, &sc->sram_pa, &sc->sram_size, NULL) != 0)
		sc->sram_size = 0;
	if (OF_getencprop(node, "mboxes", &xref, sizeof(xref)) <= 0 ||
	    ofw_reg_to_paddr(OF_node_from_xref(xref), 0, &pa, &size,
	    NULL) != 0) {
		device_printf(dev, "no mailbox\n");
		return (ENXIO);
	}
	sc->mbox = (vm_offset_t)pmap_mapdev(pa, size);
	sc->hid_node = hid;
	if (mtp_map_reg(dev, hid, "data", &sc->dc) != 0)
		return (ENXIO);

	n = mtp_live_handoff(sc, node, live_bufs);
	sc->live = n > 0;
	if (sc->live) {
		/* Its DART stays in U-Boot's bypass; its FIFO holds the
		 * interfaces' init messages, replayed for us. */
		device_printf(dev, "adopting the running MTP session\n");
	} else {
		if (mtp_dma_window(sc, node) != 0)
			return (ENXIO);
		error = apple_dart_identity(dev);
		if (error != 0) {
			device_printf(dev, "DART setup failed: %d\n", error);
			return (error);
		}

		/* Drop anything a previous stage left in the FIFO. */
		while (DC_RD4(sc, DC_RX_COUNT) != 0)
			(void)DC_RD4(sc, DC_RX_8);
	}

	sc->rtk = apple_rtkit_create(dev, sc->asc, sc->mbox, &mtp_rtkit_ops,
	    sc, APPLE_RTKIT_EARLY_AP);
	mtx_lock(&sc->mtx);
	error = sc->live ? apple_rtkit_adopt(sc->rtk, live_bufs, n) :
	    apple_rtkit_boot(sc->rtk);
	if (error != 0) {
		mtx_unlock(&sc->mtx);
		device_printf(dev, "RTKit boot failed: %d\n", error);
		return (error);
	}

	/* Let the devices announce themselves (~100 ms on J815). */
	for (i = 0; i < 2000; i++) {
		mtp_work(sc);
		sc->rep.ifc = NULL;		/* nobody is listening yet */
		n = 0;
		for (j = 0; j < nitems(mtp_wait_ifaces); j++)
			for (ifc = &sc->ifaces[1];
			    ifc < &sc->ifaces[MTP_MAX_IFACES]; ifc++)
				if (ifc->ready && ifc->rdesc != NULL &&
				    strcmp(ifc->name, mtp_wait_ifaces[j]) == 0)
					n++;
		if (n == nitems(mtp_wait_ifaces))
			break;
		DELAY(1000);
	}
	mtx_unlock(&sc->mtx);

	for (ifc = &sc->ifaces[1]; ifc < &sc->ifaces[MTP_MAX_IFACES]; ifc++) {
		if (ifc->name[0] == '\0')
			continue;
		if (bootverbose)
			device_printf(dev, "interface %u \"%s\": %s, %zu-byte "
			    "report descriptor\n", ifc->id, ifc->name,
			    ifc->ready ? "ready" : "not ready", ifc->rdesc_len);
		/* The trackpad becomes ready later, after its firmware. */
		for (j = 0; j < nitems(mtp_hid_ifaces); j++)
			if (ifc->rdesc != NULL &&
			    strcmp(ifc->name, mtp_hid_ifaces[j]) == 0)
				apple_mtp_add_hid(sc, ifc);
	}

	SYSCTL_ADD_ULONG(device_get_sysctl_ctx(dev),
	    SYSCTL_CHILDREN(device_get_sysctl_tree(dev)), OID_AUTO, "reports",
	    CTLFLAG_RD, &sc->reports, "Input reports delivered");
	callout_reset(&sc->poll, MTP_POLL, mtp_poll, sc);
	error = mtp_irq_setup(sc);
	if (error != 0)
		device_printf(dev, "no DockChannel IRQ (%d), polling input\n",
		    error);
	TASK_INIT(&sc->tp_task, 0, mtp_trackpad_task, sc);
	sc->mountroot_tag = EVENTHANDLER_REGISTER(mountroot, mtp_mountroot, sc,
	    EVENTHANDLER_PRI_ANY);
	bus_attach_children(dev);
	return (0);
}

static int
apple_mtp_detach(device_t dev)
{
	return (EBUSY);
}

static struct mtp_iface *
mtp_iface_by_hidbus(device_t dev, device_t child)
{
	struct apple_mtp_softc *sc = device_get_softc(dev);
	int i;

	for (i = 0; i < MTP_MAX_IFACES; i++)
		if (sc->ifaces[i].hidbus == child)
			return (&sc->ifaces[i]);
	panic("apple_mtp: unknown child");
}

static void
apple_mtp_intr_setup(device_t dev, device_t child, hid_intr_t intr,
    void *context, struct hid_rdesc_info *rdesc)
{
	struct apple_mtp_softc *sc = device_get_softc(dev);
	struct mtp_iface *ifc = mtp_iface_by_hidbus(dev, child);

	if (intr == NULL)
		return;
	rdesc->rdsize = PKT_MAX - 8;
	rdesc->grsize = 0;
	rdesc->srsize = 0;
	rdesc->wrsize = 0;
	mtx_lock(&sc->mtx);
	ifc->intr = intr;
	ifc->intr_ctx = context;
	mtx_unlock(&sc->mtx);
}

static void
apple_mtp_intr_unsetup(device_t dev, device_t child)
{
	struct apple_mtp_softc *sc = device_get_softc(dev);
	struct mtp_iface *ifc = mtp_iface_by_hidbus(dev, child);

	mtx_lock(&sc->mtx);
	ifc->intr = NULL;
	mtx_unlock(&sc->mtx);
}

static int
apple_mtp_intr_start(device_t dev, device_t child)
{
	struct apple_mtp_softc *sc = device_get_softc(dev);
	struct mtp_iface *ifc = mtp_iface_by_hidbus(dev, child);

	mtx_lock(&sc->mtx);
	ifc->open = true;
	mtx_unlock(&sc->mtx);
	return (0);
}

static int
apple_mtp_intr_stop(device_t dev, device_t child)
{
	struct apple_mtp_softc *sc = device_get_softc(dev);
	struct mtp_iface *ifc = mtp_iface_by_hidbus(dev, child);

	mtx_lock(&sc->mtx);
	ifc->open = false;
	mtx_unlock(&sc->mtx);
	return (0);
}

/* Keyboard polling (kdb, early console): no locks may be taken. */
static void
apple_mtp_intr_poll(device_t dev, device_t child)
{
	struct apple_mtp_softc *sc = device_get_softc(dev);
	struct mtp_iface *ifc;

	while (sc->rep.ifc == NULL && mtp_receive(sc))
		;
	if ((ifc = sc->rep.ifc) != NULL) {
		ifc->intr(ifc->intr_ctx, sc->rep.data, sc->rep.len);
		sc->rep.ifc = NULL;
	}
}

static int
apple_mtp_get_rdesc(device_t dev, device_t child, void *buf, hid_size_t len)
{
	struct mtp_iface *ifc = mtp_iface_by_hidbus(dev, child);

	if (ifc->rdesc_len != len)
		return (ENXIO);
	memcpy(buf, ifc->rdesc, len);
	return (0);
}

static int
apple_mtp_set_report(device_t dev, device_t child, const void *buf,
    hid_size_t len, uint8_t type, uint8_t id)
{
	return (0);	/* XXX keyboard LEDs/backlight: not wired up yet */
}

static int
apple_mtp_get_report(device_t dev, device_t child, void *buf,
    hid_size_t maxlen, hid_size_t *actlen, uint8_t type, uint8_t id)
{
	return (ENOTSUP);
}

static int
apple_mtp_set_idle(device_t dev, device_t child, uint16_t duration,
    uint8_t id)
{
	return (0);
}

static int
apple_mtp_set_protocol(device_t dev, device_t child, uint16_t protocol)
{
	return (0);
}

static device_method_t apple_mtp_methods[] = {
	DEVMETHOD(device_probe,		apple_mtp_probe),
	DEVMETHOD(device_attach,	apple_mtp_attach),
	DEVMETHOD(device_detach,	apple_mtp_detach),

	DEVMETHOD(hid_intr_setup,	apple_mtp_intr_setup),
	DEVMETHOD(hid_intr_unsetup,	apple_mtp_intr_unsetup),
	DEVMETHOD(hid_intr_start,	apple_mtp_intr_start),
	DEVMETHOD(hid_intr_stop,	apple_mtp_intr_stop),
	DEVMETHOD(hid_intr_poll,	apple_mtp_intr_poll),
	DEVMETHOD(hid_get_rdesc,	apple_mtp_get_rdesc),
	DEVMETHOD(hid_set_report,	apple_mtp_set_report),
	DEVMETHOD(hid_get_report,	apple_mtp_get_report),
	DEVMETHOD(hid_set_idle,		apple_mtp_set_idle),
	DEVMETHOD(hid_set_protocol,	apple_mtp_set_protocol),

	DEVMETHOD_END
};

static driver_t apple_mtp_driver = {
	"apple_mtp",
	apple_mtp_methods,
	sizeof(struct apple_mtp_softc),
};

DRIVER_MODULE(apple_mtp, simplebus, apple_mtp_driver, NULL, NULL);
MODULE_DEPEND(apple_mtp, hid, 1, 1, 1);
MODULE_DEPEND(apple_mtp, hidbus, 1, 1, 1);
