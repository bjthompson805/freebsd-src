/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Darwin ioctl(2) (54). The command numbers come from the SDK's
 * sys/ttycom.h and sys/filio.h, compared with FreeBSD's by
 * tools/wow/darwin/test/ioctlprobe.sh (both sides compiled, no guessing):
 *
 * - 40 tty and file commands have the same number, argument and meaning on
 *   both; they go to FreeBSD's ioctl as they are.
 * - TIOCGETA/TIOCSETA/TIOCSETAW/TIOCSETAF encode the termios size: Darwin's
 *   is 72 bytes (tcflag_t and speed_t are unsigned long), FreeBSD's 44. The
 *   flag bits, c_cc indices (NCCS 20) and speed values are the same, so the
 *   structure is converted field by field.
 * - TIOCSIG is _IO on Darwin (the signal is the argument value itself, xnu
 *   sys_generic.c's IOC_VOID case), _IOWINT on FreeBSD.
 * - FIODTYPE: Darwin's D_TTY is 3, FreeBSD's 4 (sys/conf.h on each).
 * - TIOCPTYGRANT/TIOCPTYGNAME/TIOCPTYUNLK (grantpt/ptsname/unlockpt) are
 *   Darwin's own; see below.
 *
 * - DRM: a command of group 'd' on a DRM device (a file whose devfs node is
 *   under drm/, the render and card nodes) goes to FreeBSD's ioctl as it
 *   is, for our Metal driver on agxdrm (the user's choice of pass-through).
 *   The numbers encode alike on both (the SDK's and FreeBSD's sys/ioccom.h:
 *   the same direction bits, a 13-bit length, group << 8 | number), and the
 *   DRM uapi structures have fixed-size members only, laid out alike on
 *   both arm64 ABIs; the command is the Linux uapi's, which no Darwin
 *   program sends to anything else. One value differs: PRIME_HANDLE_TO_FD's
 *   DRM_CLOEXEC flag is the platform's O_CLOEXEC (see below). The dma-buf
 *   commands (group 'b') go through likewise on a dma-buf DRM exported.
 *
 * Every other command is refused with ENOTTY and logged ("not translated"),
 * never passed through: a Darwin number can mean something else here.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/capsicum.h>
#include <sys/conf.h>
#include <sys/file.h>
#include <sys/filio.h>
#include <sys/proc.h>
#include <sys/syscallsubr.h>
#include <sys/sysproto.h>
#include <sys/tty.h>
#include <sys/ttycom.h>
#include <sys/vnode.h>

#include <compat/darwin/darwin.h>

/* Darwin's numbers for the commands that differ (SDK sys/ttycom.h). */
#define	D_TIOCGETA	0x40487413	/* _IOR('t', 19, struct termios) */
#define	D_TIOCSETA	0x80487414	/* _IOW('t', 20, struct termios) */
#define	D_TIOCSETAW	0x80487415	/* _IOW('t', 21, struct termios) */
#define	D_TIOCSETAF	0x80487416	/* _IOW('t', 22, struct termios) */
#define	D_TIOCSIG	0x2000745f	/* _IO('t', 95) */
#define	D_TIOCPTYGRANT	0x20007454	/* _IO('t', 84) */
#define	D_TIOCPTYGNAME	0x40807453	/* _IOC(IOC_OUT, 't', 83, 128) */
#define	D_TIOCPTYUNLK	0x20007452	/* _IO('t', 82) */

/* FIODTYPE results (SDK sys/conf.h). */
#define	D_D_TAPE	1
#define	D_D_DISK	2
#define	D_D_TTY		3

#define	D_PTSNAME_MAX	128		/* TIOCPTYGNAME's buffer */

struct darwin_termios {
	uint64_t	c_iflag;
	uint64_t	c_oflag;
	uint64_t	c_cflag;
	uint64_t	c_lflag;
	uint8_t		c_cc[20];
	uint64_t	c_ispeed;
	uint64_t	c_ospeed;
};
CTASSERT(sizeof(struct darwin_termios) == 72);
CTASSERT(NCCS == 20);

/* Same number, argument and meaning on both (ioctlprobe.sh). */
static const u_long darwin_ioctl_same[] = {
	FIOASYNC, FIOCLEX, FIOGETOWN, FIONBIO, FIONCLEX, FIONREAD, FIOSETOWN,
	TIOCCBRK, TIOCCDTR, TIOCCONS, TIOCDRAIN, TIOCEXCL, TIOCEXT, TIOCFLUSH,
	TIOCGDRAINWAIT, TIOCGETD, TIOCGPGRP, TIOCGWINSZ, TIOCMBIC, TIOCMBIS,
	TIOCMGET, TIOCMSET, TIOCNOTTY, TIOCNXCL, TIOCOUTQ, TIOCPKT, TIOCSBRK,
	TIOCSCTTY, TIOCSDRAINWAIT, TIOCSDTR, TIOCSETD, TIOCSPGRP, TIOCSTART,
	TIOCSTAT, TIOCSTI, TIOCSTOP, TIOCSWINSZ, TIOCTIMESTAMP, TIOCUCNTL,
};

static void
darwin_termios_out(const struct termios *t, struct darwin_termios *dt)
{

	memset(dt, 0, sizeof(*dt));
	dt->c_iflag = t->c_iflag;
	dt->c_oflag = t->c_oflag;
	dt->c_cflag = t->c_cflag;
	dt->c_lflag = t->c_lflag;
	memcpy(dt->c_cc, t->c_cc, sizeof(dt->c_cc));
	dt->c_ispeed = t->c_ispeed;
	dt->c_ospeed = t->c_ospeed;
}

static int
darwin_termios_in(const struct darwin_termios *dt, struct termios *t)
{

	/*
	 * Every flag Darwin defines is below bit 32. A speed FreeBSD's
	 * 32-bit speed_t can't hold is refused (my choice: EINVAL).
	 */
	if (dt->c_ispeed > UINT32_MAX || dt->c_ospeed > UINT32_MAX)
		return (EINVAL);
	memset(t, 0, sizeof(*t));
	t->c_iflag = (tcflag_t)dt->c_iflag;
	t->c_oflag = (tcflag_t)dt->c_oflag;
	t->c_cflag = (tcflag_t)dt->c_cflag;
	t->c_lflag = (tcflag_t)dt->c_lflag;
	memcpy(t->c_cc, dt->c_cc, sizeof(t->c_cc));
	t->c_ispeed = (speed_t)dt->c_ispeed;
	t->c_ospeed = (speed_t)dt->c_ospeed;
	return (0);
}

/*
 * TIOCPTYGNAME: the slave's path. xnu answers "/dev/ttysNNN"; FreeBSD's
 * slave is /dev/pts/N, and that is what is returned, since the caller
 * (Libc ptsname_r) stat()s it and opens it (my choice: the real name, not
 * an xnu-style alias).
 */
static int
darwin_ptsname(struct thread *td, int fd, void *uaddr)
{
	char name[D_PTSNAME_MAX];
	struct file *fp;
	int error;

	error = fget(td, fd, &cap_ioctl_rights, &fp);
	if (error != 0)
		return (error);
	if (fp->f_type != DTYPE_PTS) {
		fdrop(fp, td);
		return (ENOTTY);
	}
	memset(name, 0, sizeof(name));
	snprintf(name, sizeof(name), "/dev/%s",
	    tty_devname((struct tty *)fp->f_data));
	fdrop(fp, td);
	return (copyout(name, uaddr, sizeof(name)));
}

/*
 * Whether fd is a DRM device: its devfs node is drm/N (the /dev/dri links
 * point there). LinuxKPI keeps its own file in f_data, so the device comes from
 * the vnode the open went through.
 */
static bool
darwin_is_drm_fd(struct thread *td, int fd)
{
	struct file *fp;
	struct vnode *vp;
	bool drm = false;

	if (fget(td, fd, &cap_ioctl_rights, &fp) != 0)
		return (false);
	vp = fp->f_vnode;
	if (fp->f_type == DTYPE_DEV && vp != NULL && vp->v_type == VCHR &&
	    vp->v_rdev != NULL)
		drm = strncmp(devtoname(vp->v_rdev), "drm/", 4) == 0;
	fdrop(fp, td);
	return (drm);
}

/*
 * Whether fd is a dma-buf: drm-kmod's dma-buf files have their own type
 * (drivers/dma-buf/dma-buf.c: DTYPE_DMABUF, 100, "to upstream"; FreeBSD's
 * sys/file.h has none yet).
 */
#ifndef DTYPE_DMABUF
#define	DTYPE_DMABUF	100
#endif

static bool
darwin_is_dmabuf_fd(struct thread *td, int fd)
{
	struct file *fp;
	bool dmabuf;

	if (fget(td, fd, &cap_ioctl_rights, &fp) != 0)
		return (false);
	dmabuf = fp->f_type == DTYPE_DMABUF;
	fdrop(fp, td);
	return (dmabuf);
}

/*
 * DRM_IOCTL_PRIME_HANDLE_TO_FD (_IOWR('d', 0x2d, struct drm_prime_handle)):
 * its flags are DRM_CLOEXEC and DRM_RDWR, which the uapi (drm.h) defines as
 * the platform's O_CLOEXEC and O_RDWR. O_RDWR is 2 on both; Darwin's
 * O_CLOEXEC (0x01000000, the SDK's fcntl.h) is FreeBSD's 0x00100000. The
 * one OS-dependent value in the DRM uapi structures: translated for the
 * call, and the caller's flags put back after it.
 */
#define	D_DRM_IOCTL_PRIME_HANDLE_TO_FD	0xc00c642d
#define	D_O_CLOEXEC			0x01000000

struct darwin_drm_prime_handle {
	uint32_t	handle;
	uint32_t	flags;
	int32_t		fd;
};

static int
darwin_drm_prime_handle_to_fd(struct thread *td, int fd, void *uaddr)
{
	struct darwin_drm_prime_handle args;
	struct ioctl_args ia;
	uint32_t dflags;
	int error;

	if ((error = copyin(uaddr, &args, sizeof(args))) != 0)
		return (error);
	dflags = args.flags;
	if ((dflags & ~(uint32_t)(D_O_CLOEXEC | O_ACCMODE)) != 0)
		return (EINVAL);
	args.flags = (dflags & O_ACCMODE) |
	    ((dflags & D_O_CLOEXEC) != 0 ? O_CLOEXEC : 0);
	if ((error = copyout(&args, uaddr, sizeof(args))) != 0)
		return (error);
	ia.fd = fd;
	ia.com = D_DRM_IOCTL_PRIME_HANDLE_TO_FD;
	ia.data = uaddr;
	error = sys_ioctl(td, &ia);
	if (copyin(uaddr, &args, sizeof(args)) == 0) {
		args.flags = dflags;
		(void)copyout(&args, uaddr, sizeof(args));
	}
	return (error);
}

/* ioctl(fd, request, arg) */
int
darwin_ioctl(struct thread *td, void *argp)
{
	static struct timeval last;
	static int count;
	register_t *a = argp;
	struct ioctl_args ia;
	struct darwin_termios dt;
	struct termios t;
	int fd = (int)a[0];
	uint32_t com = (uint32_t)a[1];
	void *uaddr = (void *)a[2];
	u_long cmd;
	int error, i, v;

	switch (com) {
	case D_TIOCGETA:
		error = kern_ioctl(td, fd, TIOCGETA, (caddr_t)&t);
		if (error != 0)
			return (error);
		darwin_termios_out(&t, &dt);
		return (copyout(&dt, uaddr, sizeof(dt)));
	case D_TIOCSETA:
	case D_TIOCSETAW:
	case D_TIOCSETAF:
		error = copyin(uaddr, &dt, sizeof(dt));
		if (error != 0)
			return (error);
		error = darwin_termios_in(&dt, &t);
		if (error != 0)
			return (error);
		cmd = com == D_TIOCSETA ? TIOCSETA :
		    com == D_TIOCSETAW ? TIOCSETAW : TIOCSETAF;
		return (kern_ioctl(td, fd, cmd, (caddr_t)&t));
	case D_TIOCSIG:
		v = (int)(intptr_t)uaddr;
		return (kern_ioctl(td, fd, TIOCSIG, (caddr_t)&v));
	case D_TIOCPTYGRANT:
	case D_TIOCPTYUNLK:
		/*
		 * xnu (tty_dev.c) makes the slave 0620, owned by the caller
		 * and group tty, then marks it unlocked. FreeBSD creates the
		 * slave that way already (tty_makedev) and has no lock, so
		 * what is left is xnu's ENOTTY when fd isn't a master.
		 */
		v = 0;
		return (kern_ioctl(td, fd, TIOCPTMASTER, (caddr_t)&v));
	case D_TIOCPTYGNAME:
		return (darwin_ptsname(td, fd, uaddr));
	case FIODTYPE:
		error = kern_ioctl(td, fd, FIODTYPE, (caddr_t)&v);
		if (error != 0)
			return (error);
		/* D_MEM and anything else: no Darwin type (my choice: 0). */
		v = (v & D_TYPEMASK) == D_TTY ? D_D_TTY :
		    (v & D_TYPEMASK) == D_DISK ? D_D_DISK :
		    (v & D_TYPEMASK) == D_TAPE ? D_D_TAPE : 0;
		return (copyout(&v, uaddr, sizeof(v)));
	}

	for (i = 0; i < nitems(darwin_ioctl_same); i++) {
		if (com == darwin_ioctl_same[i]) {
			ia.fd = fd;
			ia.com = com;
			ia.data = uaddr;
			return (sys_ioctl(td, &ia));
		}
	}

	if (IOCGROUP(com) == 'd' && darwin_is_drm_fd(td, fd)) {
		if (com == D_DRM_IOCTL_PRIME_HANDLE_TO_FD)
			return (darwin_drm_prime_handle_to_fd(td, fd, uaddr));
		ia.fd = fd;
		ia.com = com;
		ia.data = uaddr;
		return (sys_ioctl(td, &ia));
	}

	/*
	 * dma-buf: the uapi's commands of group 'b' (drm-uapi/dma-buf.h:
	 * SYNC 0, SET_NAME 1, EXPORT_SYNC_FILE 2, IMPORT_SYNC_FILE 3) on a
	 * dma-buf exported by DRM, as for the DRM device: the same encoding,
	 * fixed-size members.
	 */
	if (IOCGROUP(com) == 'b' && (com & 0xff) <= 3 &&
	    darwin_is_dmabuf_fd(td, fd)) {
		ia.fd = fd;
		ia.com = com;
		ia.data = uaddr;
		return (sys_ioctl(td, &ia));
	}

	if (darwin_debug || ppsratecheck(&last, &count, 20))
		printf("darwin: pid %d (%s): ioctl %#x ('%c', %u, len %u) "
		    "not translated\n", td->td_proc->p_pid,
		    td->td_proc->p_comm, com, (int)IOCGROUP(com) & 0x7f,
		    com & 0xff, IOCPARM_LEN(com));
	return (ENOTTY);
}
