/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Darwin sockets. Numbers and layouts were compared with
 * tools/wow/darwin/test/constprobe.sh (SDK and FreeBSD headers compiled,
 * tables read back), and the syscall prototypes with xnu's syscalls.master:
 *
 * - struct sockaddr, sockaddr_in, sockaddr_in6, sockaddr_un, msghdr,
 *   cmsghdr, linger, ip_mreq and ipv6_mreq have the same layout; SOCK_*,
 *   SHUT_*, SOL_SOCKET and the IPPROTO_* numbers are the same.
 * - AF_INET6 is 30 on Darwin, 28 on FreeBSD (28 is Darwin's AF_ISDN), so
 *   every address is copied through the kernel and its family translated.
 *   Only AF_UNSPEC, AF_UNIX, AF_INET and AF_INET6 are accepted (my choice:
 *   others, routing sockets and AF_SYSTEM included, are refused and logged).
 * - Control messages: Darwin aligns them to 4 bytes (__DARWIN_ALIGN32,
 *   CMSG_LEN(0) 12), FreeBSD to 8 (CMSG_LEN(0) 16), so they are repacked
 *   both ways, as freebsd32 does for 32-bit processes, and their types
 *   translated.
 * - Socket options: many share a number, several moved (SO_NOSIGPIPE,
 *   TCP_KEEPALIVE/KEEPINTVL/KEEPCNT, IP_RECVTTL/RECVTOS/DONTFRAG,
 *   IPV6_TCLASS/RECVTCLASS/RECVPKTINFO/RTHDRDSTOPTS), and some Darwin
 *   numbers are different FreeBSD options. Only options in the tables
 *   below go through; others get ENOPROTOOPT and a log line.
 * - MSG_NOSIGNAL is 0x80000 on Darwin, 0x20000 on FreeBSD.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/capsicum.h>
#include <sys/fcntl.h>
#include <sys/file.h>
#include <sys/filedesc.h>
#include <sys/malloc.h>
#include <sys/mbuf.h>
#include <sys/proc.h>
#include <sys/socket.h>
#include <sys/socketvar.h>
#include <sys/syscallsubr.h>
#include <sys/uio.h>

#include <netinet/in.h>
#include <netinet/tcp.h>

#include <compat/darwin/darwin.h>

#define	D_AF_INET6		30
#define	D_MSG_NOSIGNAL		0x80000

/* Darwin's control-message alignment: __DARWIN_ALIGN32 */
#define	D_CMSG_ALIGN(n)		(((n) + 3) & ~(size_t)3)
#define	D_CMSG_HDRLEN		D_CMSG_ALIGN(sizeof(struct cmsghdr))	/* 12 */
#define	D_CMSG_SPACE(l)		(D_CMSG_HDRLEN + D_CMSG_ALIGN(l))

/* xnu uipc_socket.c: SO_LINGER is in ticks of hz (100, kern_time.c HZ). */
#define	D_HZ			100

union darwin_sabuf {
	struct sockaddr		sa;
	char			buf[SOCK_MAXADDRLEN];
};

static void
darwin_sock_log(struct thread *td, const char *what, int a, int b)
{
	static struct timeval last;
	static int count;

	if (darwin_debug || ppsratecheck(&last, &count, 20))
		printf("darwin: pid %d (%s): %s %d/%#x not translated\n",
		    td->td_proc->p_pid, td->td_proc->p_comm, what, a, b);
}

/* ---- address families and addresses ---- */

static int
darwin_af_in(int af)
{

	switch (af) {
	case AF_UNSPEC:
	case AF_UNIX:
	case AF_INET:
		return (af);
	case D_AF_INET6:
		return (AF_INET6);
	default:
		return (-1);
	}
}

static int
darwin_af_out(int af)
{

	return (af == AF_INET6 ? D_AF_INET6 : af);
}

/* A Darwin address from user space, as FreeBSD's getsockaddr() checks it. */
static int
darwin_sockaddr_in(struct thread *td, const void *uaddr, socklen_t len,
    union darwin_sabuf *sab)
{
	int af, error;

	if (len > SOCK_MAXADDRLEN)
		return (ENAMETOOLONG);
	if (len < offsetof(struct sockaddr, sa_data))
		return (EINVAL);
	error = copyin(uaddr, sab->buf, len);
	if (error != 0)
		return (error);
	sab->sa.sa_len = len;
	if ((af = darwin_af_in(sab->sa.sa_family)) < 0) {
		darwin_sock_log(td, "address family", sab->sa.sa_family, 0);
		return (EAFNOSUPPORT);
	}
	sab->sa.sa_family = af;
	return (0);
}

/*
 * Copy an address out the way FreeBSD's accept/getsockname do: at most the
 * caller's length, which then gets the full one.
 */
static int
darwin_sockaddr_out(struct sockaddr *sa, void *uaddr, socklen_t *ulenp)
{
	socklen_t len;
	int error;

	if ((error = copyin(ulenp, &len, sizeof(len))) != 0)
		return (error);
	sa->sa_family = darwin_af_out(sa->sa_family);
	len = MIN(len, sa->sa_len);
	if ((error = copyout(sa, uaddr, len)) != 0)
		return (error);
	len = sa->sa_len;
	return (copyout(&len, ulenp, sizeof(len)));
}

/* ---- socket options ---- */

struct darwin_optmap {
	int	darwin;
	int	freebsd;
};

/* SOL_SOCKET: same number on both, except where noted */
static const struct darwin_optmap darwin_so_opts[] = {
	{ SO_DEBUG, SO_DEBUG }, { SO_ACCEPTCONN, SO_ACCEPTCONN },
	{ SO_REUSEADDR, SO_REUSEADDR }, { SO_KEEPALIVE, SO_KEEPALIVE },
	{ SO_DONTROUTE, SO_DONTROUTE }, { SO_BROADCAST, SO_BROADCAST },
	{ SO_USELOOPBACK, SO_USELOOPBACK }, { SO_LINGER, SO_LINGER },
	{ SO_OOBINLINE, SO_OOBINLINE }, { SO_REUSEPORT, SO_REUSEPORT },
	{ SO_TIMESTAMP, SO_TIMESTAMP }, { SO_SNDBUF, SO_SNDBUF },
	{ SO_RCVBUF, SO_RCVBUF }, { SO_SNDLOWAT, SO_SNDLOWAT },
	{ SO_RCVLOWAT, SO_RCVLOWAT }, { SO_SNDTIMEO, SO_SNDTIMEO },
	{ SO_RCVTIMEO, SO_RCVTIMEO }, { SO_ERROR, SO_ERROR },
	{ SO_TYPE, SO_TYPE },
	{ 0x1022, SO_NOSIGPIPE },	/* Darwin SO_NOSIGPIPE */
	{ 0x1080, SO_LINGER },		/* Darwin SO_LINGER_SEC: seconds */
	{ 0, 0 }
};

/* IPPROTO_IP */
static const struct darwin_optmap darwin_ip_opts[] = {
	{ IP_OPTIONS, IP_OPTIONS }, { IP_HDRINCL, IP_HDRINCL },
	{ IP_TOS, IP_TOS }, { IP_TTL, IP_TTL },
	{ IP_RECVOPTS, IP_RECVOPTS }, { IP_RECVRETOPTS, IP_RECVRETOPTS },
	{ IP_RECVDSTADDR, IP_RECVDSTADDR }, { IP_RETOPTS, IP_RETOPTS },
	{ IP_MULTICAST_IF, IP_MULTICAST_IF },
	{ IP_MULTICAST_TTL, IP_MULTICAST_TTL },
	{ IP_MULTICAST_LOOP, IP_MULTICAST_LOOP },
	{ IP_ADD_MEMBERSHIP, IP_ADD_MEMBERSHIP },
	{ IP_DROP_MEMBERSHIP, IP_DROP_MEMBERSHIP },
	{ IP_PORTRANGE, IP_PORTRANGE }, { IP_RECVIF, IP_RECVIF },
	{ 0x18, IP_RECVTTL },		/* Darwin IP_RECVTTL */
	{ 0x1b, IP_RECVTOS },		/* Darwin IP_RECVTOS */
	{ 0x1c, IP_DONTFRAG },		/* Darwin IP_DONTFRAG */
	{ 0, 0 }
};

/*
 * IPPROTO_IPV6. Darwin's RFC 2292 options (19-25, its default IPV6_PKTINFO
 * etc. without __APPLE_USE_RFC_3542) have FreeBSD's numbers, and both
 * kernels implement them (xnu and FreeBSD ip6_output.c).
 */
static const struct darwin_optmap darwin_ip6_opts[] = {
	{ IPV6_UNICAST_HOPS, IPV6_UNICAST_HOPS },
	{ IPV6_MULTICAST_IF, IPV6_MULTICAST_IF },
	{ IPV6_MULTICAST_HOPS, IPV6_MULTICAST_HOPS },
	{ IPV6_MULTICAST_LOOP, IPV6_MULTICAST_LOOP },
	{ IPV6_JOIN_GROUP, IPV6_JOIN_GROUP },
	{ IPV6_LEAVE_GROUP, IPV6_LEAVE_GROUP },
	{ IPV6_PORTRANGE, IPV6_PORTRANGE }, { IPV6_CHECKSUM, IPV6_CHECKSUM },
	{ IPV6_V6ONLY, IPV6_V6ONLY },
	{ IPV6_RECVHOPLIMIT, IPV6_RECVHOPLIMIT },
	{ IPV6_RECVRTHDR, IPV6_RECVRTHDR },
	{ IPV6_RECVHOPOPTS, IPV6_RECVHOPOPTS },
	{ IPV6_RECVDSTOPTS, IPV6_RECVDSTOPTS },
	{ IPV6_RECVRTHDRDSTOPTS, IPV6_RECVRTHDRDSTOPTS },
	{ IPV6_USE_MIN_MTU, IPV6_USE_MIN_MTU },
	{ IPV6_RECVPATHMTU, IPV6_RECVPATHMTU }, { IPV6_PATHMTU, IPV6_PATHMTU },
	{ IPV6_PKTINFO, IPV6_PKTINFO }, { IPV6_HOPLIMIT, IPV6_HOPLIMIT },
	{ IPV6_NEXTHOP, IPV6_NEXTHOP }, { IPV6_HOPOPTS, IPV6_HOPOPTS },
	{ IPV6_DSTOPTS, IPV6_DSTOPTS }, { IPV6_RTHDR, IPV6_RTHDR },
	{ IPV6_AUTOFLOWLABEL, IPV6_AUTOFLOWLABEL },
	{ IPV6_DONTFRAG, IPV6_DONTFRAG },
	{ 35, IPV6_RECVTCLASS },	/* Darwin IPV6_RECVTCLASS */
	{ 36, IPV6_TCLASS },		/* Darwin IPV6_TCLASS */
	{ 57, IPV6_RTHDRDSTOPTS },	/* Darwin IPV6_RTHDRDSTOPTS */
	{ 61, IPV6_RECVPKTINFO },	/* Darwin IPV6_RECVPKTINFO */
	{ IPV6_2292PKTINFO, IPV6_2292PKTINFO },
	{ IPV6_2292HOPLIMIT, IPV6_2292HOPLIMIT },
	{ IPV6_2292NEXTHOP, IPV6_2292NEXTHOP },
	{ IPV6_2292HOPOPTS, IPV6_2292HOPOPTS },
	{ IPV6_2292DSTOPTS, IPV6_2292DSTOPTS },
	{ IPV6_2292RTHDR, IPV6_2292RTHDR },
	{ IPV6_2292PKTOPTIONS, IPV6_2292PKTOPTIONS },
	{ 0, 0 }
};

/* IPPROTO_TCP (Darwin's keepalive times are seconds, as FreeBSD's) */
static const struct darwin_optmap darwin_tcp_opts[] = {
	{ TCP_NODELAY, TCP_NODELAY }, { TCP_MAXSEG, TCP_MAXSEG },
	{ TCP_NOPUSH, TCP_NOPUSH }, { TCP_NOOPT, TCP_NOOPT },
	{ 0x10, TCP_KEEPIDLE },		/* Darwin TCP_KEEPALIVE */
	{ 0x101, TCP_KEEPINTVL },	/* Darwin TCP_KEEPINTVL */
	{ 0x102, TCP_KEEPCNT },		/* Darwin TCP_KEEPCNT */
	{ 0, 0 }
};

static const struct darwin_optmap *
darwin_opt_table(int level)
{

	switch (level) {
	case SOL_SOCKET:	return (darwin_so_opts);
	case IPPROTO_IP:	return (darwin_ip_opts);
	case IPPROTO_IPV6:	return (darwin_ip6_opts);
	case IPPROTO_TCP:	return (darwin_tcp_opts);
	default:		return (NULL);
	}
}

/* Darwin option -> FreeBSD option at the same level, or -1. */
static int
darwin_opt_in(int level, int name)
{
	const struct darwin_optmap *m;

	if ((m = darwin_opt_table(level)) == NULL)
		return (-1);
	for (; m->darwin != 0; m++)
		if (m->darwin == name)
			return (m->freebsd);
	return (-1);
}

/* FreeBSD option (or control message type) -> Darwin's, or -1. */
static int
darwin_opt_out(int level, int name)
{
	const struct darwin_optmap *m;

	if ((m = darwin_opt_table(level)) == NULL)
		return (-1);
	for (; m->darwin != 0; m++)
		if (m->freebsd == name && m->darwin != 0x1080)
			return (m->darwin);
	return (-1);
}

/* setsockopt(s, level, name, val, valsize) */
int
darwin_setsockopt(struct thread *td, void *argp)
{
	register_t *a = argp;
	int s = (int)a[0], level = (int)a[1], name = (int)a[2];
	void *uval = (void *)a[3];
	socklen_t valsize = (socklen_t)a[4];
	struct timeval tv;
	struct linger l;
	int fname, error;

	if ((fname = darwin_opt_in(level, name)) < 0) {
		darwin_sock_log(td, "setsockopt", level, name);
		return (ENOPROTOOPT);
	}
	if (level == SOL_SOCKET && (name == SO_SNDTIMEO ||
	    name == SO_RCVTIMEO)) {
		/* xnu: a 64-bit process passes its 16-byte timeval */
		if (uval == NULL || valsize < sizeof(struct darwin_timeval))
			return (EINVAL);
		if ((error = darwin_timeval_in(uval, &tv)) != 0)
			return (error);
		return (kern_setsockopt(td, s, level, fname, &tv,
		    UIO_SYSSPACE, sizeof(tv)));
	}
	if (level == SOL_SOCKET && name == SO_LINGER) {
		/* Darwin's l_linger is in ticks; rounded up to seconds */
		if (uval == NULL || valsize < sizeof(l))
			return (EINVAL);
		if ((error = copyin(uval, &l, sizeof(l))) != 0)
			return (error);
		if (l.l_linger > 0)
			l.l_linger = (l.l_linger + D_HZ - 1) / D_HZ;
		return (kern_setsockopt(td, s, level, SO_LINGER, &l,
		    UIO_SYSSPACE, sizeof(l)));
	}
	return (kern_setsockopt(td, s, level, fname, uval, UIO_USERSPACE,
	    valsize));
}

/* getsockopt(s, level, name, val, avalsize) */
int
darwin_getsockopt(struct thread *td, void *argp)
{
	register_t *a = argp;
	int s = (int)a[0], level = (int)a[1], name = (int)a[2];
	void *uval = (void *)a[3];
	socklen_t *ulenp = (socklen_t *)a[4];
	socklen_t valsize, ksize;
	struct linger l;
	int fname, v, error;

	if ((fname = darwin_opt_in(level, name)) < 0) {
		darwin_sock_log(td, "getsockopt", level, name);
		return (ENOPROTOOPT);
	}
	if ((error = copyin(ulenp, &valsize, sizeof(valsize))) != 0)
		return (error);
	if (level == SOL_SOCKET && (name == SO_LINGER || name == SO_ERROR ||
	    name == 0x1022)) {
		if (name == SO_LINGER) {
			ksize = sizeof(l);
			error = kern_getsockopt(td, s, level, fname, &l,
			    UIO_SYSSPACE, &ksize);
			if (error != 0)
				return (error);
			if (l.l_linger > 0)
				l.l_linger *= D_HZ;	/* seconds -> ticks */
			ksize = MIN(valsize, sizeof(l));
			error = copyout(&l, uval, ksize);
		} else {
			ksize = sizeof(v);
			error = kern_getsockopt(td, s, level, fname, &v,
			    UIO_SYSSPACE, &ksize);
			if (error != 0)
				return (error);
			if (name == SO_ERROR)
				v = darwin_errno(v);	/* an errno */
			else	/* xnu: so_flags & SOF_NOSIGPIPE, i.e. 1 */
				v = v != 0;
			ksize = MIN(valsize, sizeof(v));
			error = copyout(&v, uval, ksize);
		}
		if (error == 0)
			error = copyout(&ksize, ulenp, sizeof(ksize));
		return (error);
	}
	error = kern_getsockopt(td, s, level, fname, uval, UIO_USERSPACE,
	    &valsize);
	if (error == 0)
		error = copyout(&valsize, ulenp, sizeof(valsize));
	return (error);
}

/* ---- message flags ---- */

#define	D_MSG_SAME	(MSG_OOB | MSG_PEEK | MSG_DONTROUTE | MSG_EOR | \
			 MSG_TRUNC | MSG_CTRUNC | MSG_WAITALL | MSG_DONTWAIT | \
			 MSG_EOF)

static int
darwin_msgflags_in(int f)
{

	/* Darwin's kernel-private MSG_HOLD/SEND/FLUSH/... are dropped. */
	return ((f & D_MSG_SAME) | (f & D_MSG_NOSIGNAL ? MSG_NOSIGNAL : 0));
}

static int
darwin_msgflags_out(int f)
{

	return (f & D_MSG_SAME);
}

/* ---- control messages ---- */

/* Control message type, Darwin -> FreeBSD; -1 if not passed. */
static int
darwin_cmsg_type_in(int level, int type)
{

	if (level == SOL_SOCKET)
		return (type == SCM_RIGHTS ? type : -1);
	return (darwin_opt_in(level, type));
}

static int
darwin_cmsg_type_out(int level, int type)
{

	if (level == SOL_SOCKET)
		return (type == SCM_RIGHTS || type == SCM_TIMESTAMP ? type :
		    -1);
	return (darwin_opt_out(level, type));
}

/*
 * Darwin control messages (4-byte aligned) from user space into an mbuf of
 * FreeBSD's (8-byte aligned) ones: freebsd32_copyin_control's two passes,
 * plus the type translation.
 */
static int
darwin_copyin_control(struct thread *td, struct mbuf **mp, void *ubuf,
    u_int buflen)
{
	struct cmsghdr *cm;
	struct mbuf *m;
	char *in, *in1, *md;
	u_int msglen, outlen, left;
	int error, type;

	if (buflen > MCLBYTES)
		return (EINVAL);
	in = malloc(buflen, M_TEMP, M_WAITOK);
	error = copyin(ubuf, in, buflen);
	if (error != 0)
		goto out;

	in1 = in;
	left = buflen;
	outlen = 0;
	while (left > 0) {
		if (left < sizeof(*cm)) {
			error = EINVAL;
			break;
		}
		cm = (struct cmsghdr *)in1;
		if (cm->cmsg_len < D_CMSG_HDRLEN || cm->cmsg_len > left) {
			error = EINVAL;
			break;
		}
		if (darwin_cmsg_type_in(cm->cmsg_level, cm->cmsg_type) < 0) {
			darwin_sock_log(td, "control message", cm->cmsg_level,
			    cm->cmsg_type);
			error = EINVAL;
			break;
		}
		msglen = D_CMSG_ALIGN(cm->cmsg_len);
		if (msglen > left)	/* the last padding may be left out */
			msglen = left;
		left -= msglen;
		in1 += msglen;
		outlen += CMSG_ALIGN(sizeof(*cm)) +
		    CMSG_ALIGN(cm->cmsg_len - D_CMSG_HDRLEN);
	}
	if (error != 0)
		goto out;

	m = m_get2(outlen, M_WAITOK, MT_CONTROL, 0);
	if (m == NULL) {
		error = EINVAL;
		goto out;
	}
	m->m_len = outlen;
	md = mtod(m, char *);
	memset(md, 0, outlen);
	in1 = in;
	while (outlen > 0) {
		cm = (struct cmsghdr *)md;
		memcpy(cm, in1, sizeof(*cm));
		type = darwin_cmsg_type_in(cm->cmsg_level, cm->cmsg_type);
		msglen = cm->cmsg_len - D_CMSG_HDRLEN;
		cm->cmsg_len = CMSG_ALIGN(sizeof(*cm)) + msglen;
		cm->cmsg_type = type;
		in1 += D_CMSG_HDRLEN;
		md += CMSG_ALIGN(sizeof(*cm));
		memcpy(md, in1, msglen);
		in1 += D_CMSG_ALIGN(msglen);
		md += CMSG_ALIGN(msglen);
		outlen -= CMSG_ALIGN(sizeof(*cm)) + CMSG_ALIGN(msglen);
	}
	*mp = m;
out:
	free(in, M_TEMP);
	return (error);
}

/*
 * FreeBSD's control messages out to the user's buffer in Darwin's layout
 * (freebsd32_copy_msg_out, plus the type translation). A message Darwin has
 * no type for is left out and logged; SCM_RIGHTS always has one, so no
 * descriptor is dropped that way. A buffer too short truncates, sets
 * MSG_CTRUNC and closes the descriptors not delivered, as FreeBSD's does.
 */
static int
darwin_copy_control_out(struct thread *td, struct msghdr *msg,
    struct mbuf *control)
{
	struct cmsghdr *cm, dcm;
	struct mbuf *m;
	char *data, *ctlbuf;
	socklen_t clen, datalen;
	int len, n, error, type;

	error = 0;
	len = msg->msg_controllen;
	msg->msg_controllen = 0;
	ctlbuf = msg->msg_control;
	for (m = control; m != NULL && len > 0; m = m->m_next) {
		cm = mtod(m, struct cmsghdr *);
		clen = m->m_len;
		while (cm != NULL) {
			if (sizeof(struct cmsghdr) > clen ||
			    cm->cmsg_len > clen) {
				error = EINVAL;
				break;
			}
			data = (char *)CMSG_DATA(cm);
			datalen = (char *)cm + cm->cmsg_len - data;
			type = darwin_cmsg_type_out(cm->cmsg_level,
			    cm->cmsg_type);
			if (type < 0) {
				darwin_sock_log(td, "received control message",
				    cm->cmsg_level, cm->cmsg_type);
			} else {
				/* header and data must fit; padding may not */
				if (len < (int)(D_CMSG_HDRLEN + datalen)) {
					msg->msg_flags |= MSG_CTRUNC;
					m_dispose_extcontrolm(m);
					goto exit;
				}
				dcm.cmsg_len = D_CMSG_HDRLEN + datalen;
				dcm.cmsg_level = cm->cmsg_level;
				dcm.cmsg_type = type;
				error = copyout(&dcm, ctlbuf, sizeof(dcm));
				if (error == 0)
					error = copyout(data, ctlbuf +
					    D_CMSG_HDRLEN, datalen);
				if (error != 0)
					goto exit;
				n = MIN((int)D_CMSG_SPACE(datalen), len);
				ctlbuf += n;
				len -= n;
				msg->msg_controllen += n;
			}
			if (CMSG_SPACE(datalen) < clen) {
				clen -= CMSG_SPACE(datalen);
				cm = (struct cmsghdr *)((char *)cm +
				    CMSG_SPACE(datalen));
			} else {
				clen = 0;
				cm = NULL;
			}
		}
	}
	if (len <= 0 && m != NULL) {
		msg->msg_flags |= MSG_CTRUNC;
		m_dispose_extcontrolm(m);
	}
exit:
	return (error);
}

/* ---- the calls ---- */

/* socket(domain, type, protocol) */
int
darwin_socket(struct thread *td, void *argp)
{
	register_t *a = argp;
	int af;

	if ((af = darwin_af_in((int)a[0])) <= 0) {
		darwin_sock_log(td, "socket domain", (int)a[0], (int)a[1]);
		return (EAFNOSUPPORT);
	}
	return (kern_socket(td, af, (int)a[1], (int)a[2]));
}

/* socketpair(domain, type, protocol, rsv) */
int
darwin_socketpair(struct thread *td, void *argp)
{
	register_t *a = argp;
	int af, error, sv[2];

	if ((af = darwin_af_in((int)a[0])) <= 0) {
		darwin_sock_log(td, "socketpair domain", (int)a[0], (int)a[1]);
		return (EAFNOSUPPORT);
	}
	error = kern_socketpair(td, af, (int)a[1], (int)a[2], sv);
	if (error != 0)
		return (error);
	error = copyout(sv, (void *)a[3], sizeof(sv));
	if (error != 0) {
		(void)kern_close(td, sv[0]);
		(void)kern_close(td, sv[1]);
	}
	return (error);
}

/* bind(s, name, namelen) */
int
darwin_bind(struct thread *td, void *argp)
{
	register_t *a = argp;
	union darwin_sabuf sab;
	int error;

	error = darwin_sockaddr_in(td, (void *)a[1], (socklen_t)a[2], &sab);
	if (error != 0)
		return (error);
	return (kern_bindat(td, AT_FDCWD, (int)a[0], &sab.sa));
}

/* connect(s, name, namelen), connect_nocancel */
int
darwin_connect(struct thread *td, void *argp)
{
	register_t *a = argp;
	union darwin_sabuf sab;
	int error;

	error = darwin_sockaddr_in(td, (void *)a[1], (socklen_t)a[2], &sab);
	if (error != 0)
		return (error);
	return (kern_connectat(td, AT_FDCWD, (int)a[0], &sab.sa));
}

/* accept(s, name, anamelen), accept_nocancel: FreeBSD's accept1() */
int
darwin_accept(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct sockaddr_storage ss = { .ss_len = sizeof(ss) };
	struct file *fp;
	int error;

	error = kern_accept4(td, (int)a[0], (struct sockaddr *)&ss,
	    ACCEPT4_INHERIT, &fp);
	if (error != 0)
		return (error);
	if (a[1] != 0)
		error = darwin_sockaddr_out((struct sockaddr *)&ss,
		    (void *)a[1], (socklen_t *)a[2]);
	if (error != 0)
		fdclose(td, fp, td->td_retval[0]);
	fdrop(fp, td);
	return (error);
}

/* getsockname(fd, asa, alen) */
int
darwin_getsockname(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct sockaddr_storage ss = { .ss_len = sizeof(ss) };
	int error;

	error = kern_getsockname(td, (int)a[0], (struct sockaddr *)&ss);
	if (error == 0)
		error = darwin_sockaddr_out((struct sockaddr *)&ss,
		    (void *)a[1], (socklen_t *)a[2]);
	return (error);
}

/* getpeername(fd, asa, alen) */
int
darwin_getpeername(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct sockaddr_storage ss = { .ss_len = sizeof(ss) };
	int error;

	error = kern_getpeername(td, (int)a[0], (struct sockaddr *)&ss);
	if (error == 0)
		error = darwin_sockaddr_out((struct sockaddr *)&ss,
		    (void *)a[1], (socklen_t *)a[2]);
	return (error);
}

/* sendto(s, buf, len, flags, to, tolen), sendto_nocancel */
int
darwin_sendto(struct thread *td, void *argp)
{
	register_t *a = argp;
	union darwin_sabuf sab;
	struct msghdr msg;
	struct iovec aiov;
	int error;

	memset(&msg, 0, sizeof(msg));
	if (a[4] != 0) {
		error = darwin_sockaddr_in(td, (void *)a[4], (socklen_t)a[5],
		    &sab);
		if (error != 0)
			return (error);
		msg.msg_name = &sab.sa;
		msg.msg_namelen = sab.sa.sa_len;
	}
	aiov.iov_base = (void *)a[1];
	aiov.iov_len = (size_t)a[2];
	msg.msg_iov = &aiov;
	msg.msg_iovlen = 1;
	return (kern_sendit(td, (int)a[0], &msg, darwin_msgflags_in((int)a[3]),
	    NULL, UIO_USERSPACE));
}

/* recvfrom(s, buf, len, flags, from, fromlenaddr), recvfrom_nocancel */
int
darwin_recvfrom(struct thread *td, void *argp)
{
	register_t *a = argp;
	union darwin_sabuf sab;
	struct msghdr msg;
	struct iovec aiov;
	socklen_t fromlen;
	int error;

	memset(&msg, 0, sizeof(msg));
	if (a[4] != 0 && a[5] != 0) {
		error = copyin((void *)a[5], &fromlen, sizeof(fromlen));
		if (error != 0)
			return (error);
		msg.msg_name = &sab;
		msg.msg_namelen = MIN(fromlen, sizeof(sab));
	}
	aiov.iov_base = (void *)a[1];
	aiov.iov_len = (size_t)a[2];
	msg.msg_iov = &aiov;
	msg.msg_iovlen = 1;
	msg.msg_flags = darwin_msgflags_in((int)a[3]);
	error = kern_recvit(td, (int)a[0], &msg, UIO_SYSSPACE, NULL);
	if (error != 0 || msg.msg_name == NULL)
		return (error);
	if (msg.msg_namelen > 0) {
		sab.sa.sa_family = darwin_af_out(sab.sa.sa_family);
		error = copyout(&sab, (void *)a[4], msg.msg_namelen);
	}
	if (error == 0)
		error = copyout(&msg.msg_namelen, (void *)a[5],
		    sizeof(msg.msg_namelen));
	return (error);
}

/* sendmsg(s, msg, flags), sendmsg_nocancel: struct msghdr is the same */
int
darwin_sendmsg(struct thread *td, void *argp)
{
	register_t *a = argp;
	union darwin_sabuf sab;
	struct mbuf *control = NULL;
	struct msghdr msg;
	struct iovec *iov;
	int error;

	if ((error = copyin((void *)a[1], &msg, sizeof(msg))) != 0)
		return (error);
	error = copyiniov(msg.msg_iov, msg.msg_iovlen, &iov, EMSGSIZE);
	if (error != 0)
		return (error);
	msg.msg_iov = iov;
	if (msg.msg_name != NULL) {
		error = darwin_sockaddr_in(td, msg.msg_name, msg.msg_namelen,
		    &sab);
		if (error != 0)
			goto out;
		msg.msg_name = &sab.sa;
		msg.msg_namelen = sab.sa.sa_len;
	}
	if (msg.msg_control != NULL && msg.msg_controllen > 0) {
		error = darwin_copyin_control(td, &control, msg.msg_control,
		    msg.msg_controllen);
		if (error != 0)
			goto out;
	}
	msg.msg_control = NULL;
	msg.msg_controllen = 0;
	msg.msg_flags = 0;
	/* kern_sendit consumes the control mbuf */
	error = kern_sendit(td, (int)a[0], &msg, darwin_msgflags_in((int)a[2]),
	    control, UIO_USERSPACE);
out:
	free(iov, M_IOV);
	return (error);
}

/* recvmsg(s, msg, flags), recvmsg_nocancel */
int
darwin_recvmsg(struct thread *td, void *argp)
{
	register_t *a = argp;
	union darwin_sabuf sab;
	struct mbuf *control = NULL;
	struct msghdr msg;
	struct iovec *uiov, *iov;
	void *uname;
	int error;

	if ((error = copyin((void *)a[1], &msg, sizeof(msg))) != 0)
		return (error);
	error = copyiniov(msg.msg_iov, msg.msg_iovlen, &iov, EMSGSIZE);
	if (error != 0)
		return (error);
	uiov = msg.msg_iov;
	msg.msg_iov = iov;
	uname = msg.msg_name;
	if (uname != NULL) {
		msg.msg_name = &sab;
		msg.msg_namelen = MIN(msg.msg_namelen, sizeof(sab));
	}
	msg.msg_flags = darwin_msgflags_in((int)a[2]);
	error = kern_recvit(td, (int)a[0], &msg, UIO_SYSSPACE,
	    msg.msg_control != NULL ? &control : NULL);
	if (error == 0) {
		if (uname != NULL && msg.msg_namelen > 0) {
			sab.sa.sa_family = darwin_af_out(sab.sa.sa_family);
			error = copyout(&sab, uname, msg.msg_namelen);
		}
		if (error == 0) {
			if (control != NULL)
				error = darwin_copy_control_out(td, &msg,
				    control);
			else
				msg.msg_controllen = 0;
		}
		if (error == 0) {
			msg.msg_iov = uiov;
			msg.msg_name = uname;
			msg.msg_flags = darwin_msgflags_out(msg.msg_flags);
			error = copyout(&msg, (void *)a[1], sizeof(msg));
		}
	}
	free(iov, M_IOV);
	if (control != NULL) {
		if (error != 0)
			m_dispose_extcontrolm(control);
		m_freem(control);
	}
	return (error);
}
