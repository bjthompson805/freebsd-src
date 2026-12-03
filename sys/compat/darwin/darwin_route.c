/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Darwin's sysctl {CTL_NET, PF_ROUTE, 0, af, NET_RT_IFLIST, ifindex}, the
 * interface list getifaddrs(), if_nameindex() and SystemConfiguration read
 * (Libinfo gen.subproj/getifaddrs.c). FreeBSD answers the same MIB with the
 * same message types (RTM_IFINFO 0xe, RTM_NEWADDR 0xc, RTM_VERSION 5), and
 * each message is rewritten for Darwin:
 *
 * - RTM_IFINFO: Darwin's if_msghdr carries a 96-byte if_data with 32-bit
 *   counters and a timeval32 (SDK net/if.h, net/if_var.h for LP64);
 *   FreeBSD's has 64-bit counters. Counters are truncated as xnu's
 *   if_data_internal_to_if_data does; ifi_hwassist (Darwin IF_HWASSIST_*,
 *   FreeBSD IFCAP bits) is 0 (my choice). ifm_flags: xnu stores
 *   (u_short)if_flags; the 16 low IFF_ bits share values except 0x20,
 *   FreeBSD's kernel-internal IFF_NEEDSEPOCH, which is dropped.
 *   xnu rounds ifi_ibytes/obytes to 1 KiB for non-platform binaries; not
 *   done here (my choice: there is no code signing to tell them apart).
 * - RTM_NEWADDR: struct ifa_msghdr has the same layout on both.
 * - Socket addresses: rounded to 4 bytes (xnu ROUNDUP32) instead of
 *   FreeBSD's 8 (SA_SIZE), AF_INET6 28 -> 30. A link-local IPv6 address
 *   comes as FreeBSD gives it, scope in sin6_scope_id; xnu leaves the
 *   kernel's embedded (KAME) form in RTAX_IFA (my choice: Darwin's users
 *   accept both).
 * Darwin's messages are never longer than FreeBSD's, so a size query
 * answers with the converted length.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/jail.h>
#include <sys/malloc.h>
#include <sys/proc.h>
#include <sys/socket.h>
#include <sys/sysctl.h>

#include <net/if.h>
#include <net/route.h>
#include <net/vnet.h>

#include <compat/darwin/darwin.h>

#define	D_CTL_NET		4
#define	D_PF_ROUTE		17
#define	D_NET_RT_IFLIST		3
#define	D_AF_INET6		30

#define	D_ROUNDUP32(a)	((a) > 0 ? (1 + (((a) - 1) | 3)) : 4)
/* FreeBSD's SA_SIZE (net/route.h), on a length */
#define	F_SA_SIZE(len)	((len) == 0 ? sizeof(long) : \
			    1 + (((len) - 1) | (sizeof(long) - 1)))

struct d_timeval32 {
	int32_t		tv_sec;
	int32_t		tv_usec;
};

/* SDK net/if_var.h struct if_data, LP64 (IF_DATA_TIMEVAL = timeval32) */
struct d_if_data {
	u_char		ifi_type;
	u_char		ifi_typelen;
	u_char		ifi_physical;
	u_char		ifi_addrlen;
	u_char		ifi_hdrlen;
	u_char		ifi_recvquota;
	u_char		ifi_xmitquota;
	u_char		ifi_unused1;
	uint32_t	ifi_mtu;
	uint32_t	ifi_metric;
	uint32_t	ifi_baudrate;
	uint32_t	ifi_ipackets;
	uint32_t	ifi_ierrors;
	uint32_t	ifi_opackets;
	uint32_t	ifi_oerrors;
	uint32_t	ifi_collisions;
	uint32_t	ifi_ibytes;
	uint32_t	ifi_obytes;
	uint32_t	ifi_imcasts;
	uint32_t	ifi_omcasts;
	uint32_t	ifi_iqdrops;
	uint32_t	ifi_noproto;
	uint32_t	ifi_recvtiming;
	uint32_t	ifi_xmittiming;
	struct d_timeval32 d_lastchange;	/* ifi_lastchange (a macro here) */
	uint32_t	ifi_unused2;
	uint32_t	ifi_hwassist;
	uint32_t	ifi_reserved1;
	uint32_t	ifi_reserved2;
};
CTASSERT(sizeof(struct d_if_data) == 96);

/* SDK net/if.h struct if_msghdr */
struct d_if_msghdr {
	u_short		ifm_msglen;
	u_char		ifm_version;
	u_char		ifm_type;
	int		ifm_addrs;
	int		ifm_flags;
	u_short		ifm_index;
	struct d_if_data ifm_data;
};
CTASSERT(sizeof(struct d_if_msghdr) == 112);
CTASSERT(offsetof(struct d_if_msghdr, ifm_data) == 16);

/* SDK struct ifa_msghdr: FreeBSD's layout (its spare is Darwin's padding) */
CTASSERT(sizeof(struct ifa_msghdr) == 20);
CTASSERT(offsetof(struct ifa_msghdr, ifam_metric) == 16);

static void
dr_if_data(const struct if_data *f, struct d_if_data *d)
{

	memset(d, 0, sizeof(*d));
	d->ifi_type = f->ifi_type;
	d->ifi_physical = f->ifi_physical;
	d->ifi_addrlen = f->ifi_addrlen;
	d->ifi_hdrlen = f->ifi_hdrlen;
	d->ifi_mtu = f->ifi_mtu;
	d->ifi_metric = f->ifi_metric;
	d->ifi_baudrate = (uint32_t)f->ifi_baudrate;
	d->ifi_ipackets = (uint32_t)f->ifi_ipackets;
	d->ifi_ierrors = (uint32_t)f->ifi_ierrors;
	d->ifi_opackets = (uint32_t)f->ifi_opackets;
	d->ifi_oerrors = (uint32_t)f->ifi_oerrors;
	d->ifi_collisions = (uint32_t)f->ifi_collisions;
	d->ifi_ibytes = (uint32_t)f->ifi_ibytes;
	d->ifi_obytes = (uint32_t)f->ifi_obytes;
	d->ifi_imcasts = (uint32_t)f->ifi_imcasts;
	d->ifi_omcasts = (uint32_t)f->ifi_omcasts;
	d->ifi_iqdrops = (uint32_t)f->ifi_iqdrops;
	d->ifi_noproto = (uint32_t)f->ifi_noproto;
	d->d_lastchange.tv_sec = (int32_t)f->ifi_lastchange.tv_sec;
	d->d_lastchange.tv_usec = (int32_t)f->ifi_lastchange.tv_usec;
}

/*
 * FreeBSD's message list (in, inlen) as Darwin's into out (NULL: only
 * measure); returns the Darwin length.
 */
static size_t
dr_convert(const char *in, size_t inlen, char *out)
{
	const char *p, *end = in + inlen, *s;
	const struct if_msghdr *ifm;
	const struct sockaddr *sa;
	struct d_if_msghdr dm;
	struct ifa_msghdr am;
	size_t o = 0, start, hdr, dlen, rlen;
	u_short msglen;
	int addrs, i;

	for (p = in; p + sizeof(struct ifa_msghdr) <= end; p += msglen) {
		ifm = (const struct if_msghdr *)p;
		msglen = ifm->ifm_msglen;
		if (msglen < sizeof(struct ifa_msghdr) || p + msglen > end)
			break;
		if (ifm->ifm_version != RTM_VERSION)
			continue;
		start = o;
		switch (ifm->ifm_type) {
		case RTM_IFINFO:
			if (msglen < sizeof(*ifm))
				continue;
			hdr = sizeof(*ifm);
			addrs = ifm->ifm_addrs;
			if (out != NULL) {
				memset(&dm, 0, sizeof(dm));
				dm.ifm_version = RTM_VERSION;
				dm.ifm_type = RTM_IFINFO;
				dm.ifm_addrs = addrs;
				dm.ifm_flags = ifm->ifm_flags & 0xffff &
				    ~IFF_NEEDSEPOCH;
				dm.ifm_index = ifm->ifm_index;
				dr_if_data(&ifm->ifm_data, &dm.ifm_data);
				memcpy(out + o, &dm, sizeof(dm));
			}
			o += sizeof(dm);
			break;
		case RTM_NEWADDR:
			hdr = sizeof(am);
			memcpy(&am, p, sizeof(am));
			addrs = am.ifam_addrs;
			if (out != NULL) {
				am._ifam_spare1 = 0;
				memcpy(out + o, &am, sizeof(am));
			}
			o += sizeof(am);
			break;
		default:
			continue;	/* NET_RT_IFLIST has only these two */
		}
		for (s = p + hdr, i = 0; i < RTAX_MAX; i++) {
			if ((addrs & (1 << i)) == 0)
				continue;
			sa = (const struct sockaddr *)s;
			if (s + 2 > p + msglen ||
			    s + F_SA_SIZE(sa->sa_len) > p + msglen)
				break;
			dlen = sa->sa_len;
			rlen = D_ROUNDUP32(dlen);
			if (out != NULL) {
				memset(out + o, 0, rlen);
				memcpy(out + o, sa, dlen);
				if (dlen >= 2 && sa->sa_family == AF_INET6)
					((struct sockaddr *)(out + o))->sa_family =
					    D_AF_INET6;
			}
			o += rlen;
			s += F_SA_SIZE(dlen);
		}
		if (out != NULL)
			((struct if_msghdr *)(out + start))->ifm_msglen =
			    (u_short)(o - start);
	}
	return (o);
}

/*
 * sysctl {CTL_NET, PF_ROUTE, ...}: NET_RT_IFLIST; returns ENOENT for what is
 * not translated (logged by the caller).
 */
int
darwin_sysctl_route(struct thread *td, const int *name, u_int n, void *oldp,
    void *oldlenp, void *newp)
{
	int mib[6];
	size_t flen, dlen, ulen;
	char *fbuf, *dbuf;
	int error, tries;

	if (n != 6 || name[0] != D_CTL_NET || name[1] != D_PF_ROUTE ||
	    name[2] != 0 || name[4] != D_NET_RT_IFLIST)
		return (ENOENT);
	if (newp != NULL)
		return (EPERM);
	memcpy(mib, name, sizeof(mib));
	mib[0] = CTL_NET;
	mib[1] = PF_ROUTE;
	mib[4] = NET_RT_IFLIST;
	if (name[3] == D_AF_INET6)
		mib[3] = AF_INET6;
	else if (name[3] == AF_INET6)
		mib[3] = -1;		/* no Darwin family 28 */

	/*
	 * The list can grow between the size query and the copy. kernel_sysctl
	 * doesn't set the vnet as userland_sysctl does, and sysctl_iflist walks
	 * V_ifnet: without CURVNET_SET a VIMAGE kernel panics there.
	 */
	CURVNET_SET(TD_TO_VNET(td));
	for (tries = 0, fbuf = NULL;; tries++) {
		error = kernel_sysctl(td, mib, 6, NULL, NULL, NULL, 0, &flen,
		    0);
		if (error != 0)
			break;
		flen += 1024;
		fbuf = malloc(flen, M_TEMP, M_WAITOK);
		error = kernel_sysctl(td, mib, 6, fbuf, &flen, NULL, 0, &flen,
		    0);
		if (error != ENOMEM || tries == 3)
			break;
		free(fbuf, M_TEMP);
		fbuf = NULL;
	}
	CURVNET_RESTORE();
	if (error != 0) {
		free(fbuf, M_TEMP);
		return (error);
	}
	dlen = dr_convert(fbuf, flen, NULL);
	error = 0;
	if (oldp != NULL) {
		if (oldlenp == NULL)
			error = EINVAL;
		else if ((error = copyin(oldlenp, &ulen, sizeof(ulen))) == 0 &&
		    ulen < dlen)
			error = ENOMEM;
		if (error == 0) {
			dbuf = malloc(dlen + 1, M_TEMP, M_WAITOK);
			dr_convert(fbuf, flen, dbuf);
			error = copyout(dbuf, oldp, dlen);
			free(dbuf, M_TEMP);
		}
	}
	free(fbuf, M_TEMP);
	if (error == 0 && oldlenp != NULL)
		error = copyout(&dlen, oldlenp, sizeof(dlen));
	return (error);
}
