/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * File flags and setattrlist, as xnu-7195 answers them (bsd/vfs/
 * vfs_syscalls.c chflags0/chflags1, vfs_attrlist.c setattrlist_internal,
 * vfs_subr.c vnode_authattr, kpi_vfs.c vnode_setattr):
 * chflags (34), fchflags (35), setattrlist (221), fsetattrlist (229),
 * setattrlistat (524).
 *
 * File flags: Darwin's and FreeBSD's share most bits at the same values
 * (D_FLAGS_SHARED). A Darwin process sees only those (stat, darwin_file.c);
 * FreeBSD's own (UF_ARCHIVE, which ZFS sets, UF_SYSTEM, UF_NOUNLINK, ...)
 * are hidden and kept as they are when a Darwin process sets flags (my
 * choice). Of Darwin's own bits: SF_SYNTHETIC is ignored (xnu); superuser
 * bits outside SF_SUPPORTED are dropped (xnu's vnode_setattr), and the
 * others (SF_RESTRICTED, SF_FIRMLINK) are EPERM, as SIP answers on macOS
 * (my choice); for a non-root caller any superuser bit is EPERM (xnu's
 * vnode_authattr); UF_DATAVAULT is EPERM (entitlement) and the user bits
 * FreeBSD has no meaning for are ENOTSUP (my choice: there is nowhere to
 * keep them). Setting the flags a file already has needs no permission
 * (xnu: no flag changes, no authorization).
 *
 * setattrlist: xnu's buffer layout and checks (bitmapcount, the settable
 * masks, ATTR_MAX_BUFFER). Set here: CRTIME (the birth time), MODTIME,
 * ACCTIME, FNDRINFO (the com.apple.FinderInfo extended attribute, as xnu
 * keeps it on file systems without Finder info; user namespace, as
 * darwin_xattr.c), OWNERID, GRPID, ACCESSMASK, FLAGS (as above). CHGTIME is
 * ignored (xnu). What FreeBSD file systems can't keep -- SCRIPT, BKUPTIME,
 * ADDEDTIME, DATA_PROTECT_FLAGS -- is accepted and dropped, as xnu's
 * vnode_setattr does for a file system without them. ACLs: removing one
 * (or none) is accepted, a real ACL and UUID/GRPUUID are ENOTSUP (xnu's
 * answer without extended security; ACLs aren't translated, as
 * chmod_extended). Volume name and volume Finder info: EINVAL (xnu, not
 * HFS / no f_vol_name support); ATTR_FILE_DEVTYPE EINVAL (xnu).
 * Order, as xnu: Finder info before the other attributes when the new mode
 * removes the owner's write permission, after them otherwise; flags last
 * (first when the file is immutable or append-only now, so clearing those
 * lets the rest through: my choice, FreeBSD sets them in separate calls).
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/capsicum.h>
#include <sys/extattr.h>
#include <sys/fcntl.h>
#include <sys/file.h>
#include <sys/malloc.h>
#include <sys/mount.h>
#include <sys/namei.h>
#include <sys/priv.h>
#include <sys/proc.h>
#include <sys/stat.h>
#include <sys/syscallsubr.h>
#include <sys/ucred.h>
#include <sys/uio.h>
#include <sys/vnode.h>

#include <security/mac/mac_framework.h>

#include <compat/darwin/darwin.h>

/* SDK sys/stat.h */
#define	D_UF_SETTABLE		0x0000ffff
#define	D_UF_DATAVAULT		0x00000080
#define	D_SF_SUPPORTED		0x009f0000
#define	D_SF_SYNTHETIC		0xc0000000
/* FreeBSD's sys/stat.h reserves these two for macOS (under #if 0) */
#define	D_UF_COMPRESSED		0x00000020
#define	D_UF_TRACKED		0x00000040
/*
 * The bits Darwin and FreeBSD give the same meaning and value; the file
 * system decides whether it keeps them (UFS and ZFS refuse the two above).
 */
#define	D_FLAGS_SHARED	(UF_NODUMP | UF_IMMUTABLE | UF_APPEND | UF_OPAQUE | \
	D_UF_COMPRESSED | D_UF_TRACKED | UF_HIDDEN | SF_ARCHIVED | \
	SF_IMMUTABLE | SF_APPEND | SF_NOUNLINK)

/* SDK sys/attr.h */
#define	D_ATTR_BIT_MAP_COUNT	5
#define	D_ATTR_MAX_BUFFER	8192
#define	D_FSOPT_NOFOLLOW	0x00000001
#define	D_ATTR_CMN_SCRIPT	0x00000100
#define	D_ATTR_CMN_CRTIME	0x00000200
#define	D_ATTR_CMN_MODTIME	0x00000400
#define	D_ATTR_CMN_CHGTIME	0x00000800
#define	D_ATTR_CMN_ACCTIME	0x00001000
#define	D_ATTR_CMN_BKUPTIME	0x00002000
#define	D_ATTR_CMN_FNDRINFO	0x00004000
#define	D_ATTR_CMN_OWNERID	0x00008000
#define	D_ATTR_CMN_GRPID	0x00010000
#define	D_ATTR_CMN_ACCESSMASK	0x00020000
#define	D_ATTR_CMN_FLAGS	0x00040000
#define	D_ATTR_CMN_EXTENDED_SECURITY 0x00400000
#define	D_ATTR_CMN_UUID		0x00800000
#define	D_ATTR_CMN_GRPUUID	0x01000000
#define	D_ATTR_CMN_ADDEDTIME	0x10000000
#define	D_ATTR_CMN_DATA_PROTECT_FLAGS 0x40000000
#define	D_ATTR_CMN_SETMASK	0x51C7FF00
#define	D_ATTR_CMN_VOLSETMASK	0x00006700
#define	D_ATTR_VOL_NAME		0x00002000
#define	D_ATTR_VOL_INFO		0x80000000
#define	D_ATTR_VOL_SETMASK	0x80002000
#define	D_ATTR_DIR_SETMASK	0x00000000
#define	D_ATTR_FILE_DEVTYPE	0x00000020
#define	D_ATTR_FILE_SETMASK	0x00000020
#define	D_ATTR_FORK_SETMASK	0x00000000

/* kauth_filesec: magic, owner and group GUIDs, then the ACL */
#define	D_KAUTH_FILESEC_MAGIC	0x012cc16d
#define	D_KAUTH_FILESEC_NOACL	0xffffffff
#define	D_FILESEC_ACL_COUNT_OFF	36	/* fsec_acl.acl_entrycount */
#define	D_FILESEC_SIZE0		44	/* KAUTH_FILESEC_SIZE(0) */

#define	D_FINDERINFO_NAME	"com.apple.FinderInfo"
#define	D_FINDERINFO_SIZE	32

struct d_attrlist {
	uint16_t	bitmapcount;
	uint16_t	reserved;
	uint32_t	commonattr;
	uint32_t	volattr;
	uint32_t	dirattr;
	uint32_t	fileattr;
	uint32_t	forkattr;
};

struct d_attrreference {
	int32_t		attr_dataoffset;
	uint32_t	attr_length;
};

struct d_timespec64 {
	int64_t		tv_sec;
	int64_t		tv_nsec;
};

/* FreeBSD's flags as a Darwin process sees them. */
uint32_t
darwin_flags_out(u_long flags)
{

	return ((uint32_t)(flags & D_FLAGS_SHARED));
}

/* Darwin's flags in FreeBSD's, keeping cur's FreeBSD-only bits. */
static int
darwin_flags_in(struct thread *td, uint32_t dflags, u_long cur, u_long *flagsp)
{
	uint32_t extra;

	dflags &= ~D_SF_SYNTHETIC;
	extra = dflags & ~D_FLAGS_SHARED;
	if ((extra & ~D_UF_SETTABLE) != 0) {
		if (priv_check_cred(td->td_ucred, PRIV_VFS_SYSFLAGS) != 0 ||
		    (extra & D_SF_SUPPORTED) != 0)
			return (EPERM);
		dflags &= ~(extra & ~D_UF_SETTABLE);	/* dropped, as xnu */
	}
	if ((extra & D_UF_SETTABLE) != 0)
		return ((extra & D_UF_DATAVAULT) != 0 ? EPERM : EOPNOTSUPP);
	*flagsp = (cur & ~(u_long)D_FLAGS_SHARED) | dflags;
	return (0);
}

/* The vnode's FreeBSD flags (vp unlocked). */
static int
dsa_getflags(struct thread *td, struct vnode *vp, u_long *flagsp)
{
	struct vattr va;
	int error;

	vn_lock(vp, LK_SHARED | LK_RETRY);
	error = VOP_GETATTR(vp, &va, td->td_ucred);
	VOP_UNLOCK(vp);
	if (error == 0)
		*flagsp = va.va_flags;
	return (error);
}

/* Sets Darwin flags on vp, as FreeBSD's setfflags (vp unlocked). */
static int
dsa_setflags(struct thread *td, struct vnode *vp, uint32_t dflags)
{
	struct mount *mp;
	struct vattr va;
	u_long cur, flags;
	int error;

	if ((error = vn_start_write(vp, &mp, V_WAIT | V_PCATCH)) != 0)
		return (error);
	vn_lock(vp, LK_EXCLUSIVE | LK_RETRY);
	error = VOP_GETATTR(vp, &va, td->td_ucred);
	if (error == 0)
		cur = va.va_flags;
	if (error == 0)
		error = darwin_flags_in(td, dflags, cur, &flags);
	if (error != 0 || flags == cur)
		goto out;		/* unchanged: nothing to authorize */
	if (VN_ISDEV(vp) &&
	    (error = priv_check(td, PRIV_VFS_CHFLAGS_DEV)) != 0)
		goto out;
	VATTR_NULL(&va);
	va.va_flags = flags;
#ifdef MAC
	error = mac_vnode_check_setflags(td->td_ucred, vp, va.va_flags);
	if (error == 0)
#endif
		error = VOP_SETATTR(vp, &va, td->td_ucred);
out:
	VOP_UNLOCK(vp);
	vn_finished_write(mp);
	return (error);
}

/*
 * Owner, group, mode and times in one VOP_SETATTR (vp unlocked); fields
 * left VNOVAL aren't changed.
 */
static int
dsa_setattr(struct thread *td, struct vnode *vp, struct vattr *va)
{
	struct mount *mp;
	int error = 0;

	if ((error = vn_start_write(vp, &mp, V_WAIT | V_PCATCH)) != 0)
		return (error);
	vn_lock(vp, LK_EXCLUSIVE | LK_RETRY);
#ifdef MAC
	if (va->va_uid != (uid_t)VNOVAL || va->va_gid != (gid_t)VNOVAL)
		error = mac_vnode_check_setowner(td->td_ucred, vp, va->va_uid,
		    va->va_gid);
	if (error == 0 && va->va_mode != (mode_t)VNOVAL)
		error = mac_vnode_check_setmode(td->td_ucred, vp, va->va_mode);
	if (error == 0 && (va->va_atime.tv_sec != VNOVAL ||
	    va->va_mtime.tv_sec != VNOVAL))
		error = mac_vnode_check_setutimes(td->td_ucred, vp,
		    va->va_atime, va->va_mtime);
#endif
	if (error == 0)
		error = VOP_SETATTR(vp, va, td->td_ucred);
	VOP_UNLOCK(vp);
	vn_finished_write(mp);
	return (error);
}

/* Finder info: the com.apple.FinderInfo attribute (vp unlocked). */
static int
dsa_setfinderinfo(struct thread *td, struct vnode *vp, const char *info)
{
	struct mount *mp;
	struct iovec iov;
	struct uio uio;
	int error = 0;

	if ((error = vn_start_write(vp, &mp, V_WAIT | V_PCATCH)) != 0)
		return (error);
	vn_lock(vp, LK_EXCLUSIVE | LK_RETRY);
	iov.iov_base = __DECONST(char *, info);
	iov.iov_len = D_FINDERINFO_SIZE;
	uio.uio_iov = &iov;
	uio.uio_iovcnt = 1;
	uio.uio_offset = 0;
	uio.uio_resid = D_FINDERINFO_SIZE;
	uio.uio_rw = UIO_WRITE;
	uio.uio_segflg = UIO_SYSSPACE;
	uio.uio_td = td;
#ifdef MAC
	error = mac_vnode_check_setextattr(td->td_ucred, vp,
	    EXTATTR_NAMESPACE_USER, D_FINDERINFO_NAME);
	if (error == 0)
#endif
		error = VOP_SETEXTATTR(vp, EXTATTR_NAMESPACE_USER,
		    D_FINDERINFO_NAME, &uio, td->td_ucred, td);
	VOP_UNLOCK(vp);
	vn_finished_write(mp);
	return (error);
}

/* xnu's attrlist_unpack_fixed: the next size bytes, no padding. */
static int
dsa_unpack(char **cursor, char *end, void *v, size_t size)
{

	if ((size_t)(end - *cursor) < size)
		return (EINVAL);
	memcpy(v, *cursor, size);
	*cursor += size;
	return (0);
}

static int
dsa_unpack_time(char **cursor, char *end, struct timespec *ts)
{
	struct d_timespec64 t;
	int error;

	if ((error = dsa_unpack(cursor, end, &t, sizeof(t))) != 0)
		return (error);
	ts->tv_sec = t.tv_sec;
	ts->tv_nsec = t.tv_nsec;
	return (0);
}

#define	UNPACK(v)	do {						\
	if ((error = dsa_unpack(&cursor, end, &(v), sizeof(v))) != 0)	\
		goto out;						\
} while (0)
#define	UNPACK_TIME(ts)	do {						\
	if ((error = dsa_unpack_time(&cursor, end, &(ts))) != 0)	\
		goto out;						\
} while (0)

/* xnu's setattrlist_internal on a referenced, unlocked vnode */
static int
dsa_setattrlist(struct thread *td, struct vnode *vp, void *ualist,
    void *ubuf, size_t size)
{
	struct d_attrlist al;
	struct d_attrreference ar;
	struct vattr va;
	struct timespec ts;
	char *buf = NULL, *cursor, *end, *fndrinfo = NULL;
	uint32_t u32, dflags = 0;
	u_long cur;
	bool setflags = false, flagsfirst, any = false;
	int error;

	if ((error = copyin(ualist, &al, sizeof(al))) != 0)
		return (error);
	if (al.bitmapcount != D_ATTR_BIT_MAP_COUNT)
		return (EINVAL);
	if (al.volattr != 0) {
		if ((al.volattr & ~D_ATTR_VOL_SETMASK) != 0 ||
		    (al.commonattr & ~D_ATTR_CMN_VOLSETMASK) != 0 ||
		    al.fileattr != 0 || al.forkattr != 0)
			return (EINVAL);
	} else if ((al.commonattr & ~D_ATTR_CMN_SETMASK) != 0 ||
	    (al.fileattr & ~D_ATTR_FILE_SETMASK) != 0 ||
	    (al.dirattr & ~D_ATTR_DIR_SETMASK) != 0 ||
	    (al.forkattr & ~D_ATTR_FORK_SETMASK) != 0)
		return (EINVAL);
	if (al.commonattr == 0 && (al.volattr & ~D_ATTR_VOL_INFO) == 0 &&
	    al.dirattr == 0 && al.fileattr == 0 && al.forkattr == 0)
		return (0);
	if (size > D_ATTR_MAX_BUFFER)
		return (ENOMEM);
	buf = malloc(size + 1, M_TEMP, M_WAITOK);
	if ((error = copyin(ubuf, buf, size)) != 0)
		goto out;
	cursor = buf;
	end = buf + size;

	VATTR_NULL(&va);
	if (al.commonattr & D_ATTR_CMN_SCRIPT)
		UNPACK(u32);			/* text encoding: dropped */
	if (al.commonattr & D_ATTR_CMN_CRTIME) {
		UNPACK_TIME(va.va_birthtime);
		any = true;
	}
	if (al.commonattr & D_ATTR_CMN_MODTIME) {
		UNPACK_TIME(va.va_mtime);
		any = true;
	}
	if (al.commonattr & D_ATTR_CMN_CHGTIME)
		UNPACK_TIME(ts);		/* advisory: ignored */
	if (al.commonattr & D_ATTR_CMN_ACCTIME) {
		UNPACK_TIME(va.va_atime);
		any = true;
	}
	if (al.commonattr & D_ATTR_CMN_BKUPTIME)
		UNPACK_TIME(ts);		/* no backup time: dropped */
	if (al.commonattr & D_ATTR_CMN_FNDRINFO) {
		if ((size_t)(end - cursor) < D_FINDERINFO_SIZE) {
			error = EINVAL;
			goto out;
		}
		fndrinfo = cursor;
		cursor += D_FINDERINFO_SIZE;
	}
	if (al.commonattr & D_ATTR_CMN_OWNERID) {
		UNPACK(u32);
		va.va_uid = u32;
		any = true;
	}
	if (al.commonattr & D_ATTR_CMN_GRPID) {
		UNPACK(u32);
		va.va_gid = u32;
		any = true;
	}
	if (al.commonattr & D_ATTR_CMN_ACCESSMASK) {
		UNPACK(u32);
		va.va_mode = u32 & ALLPERMS;
		any = true;
	}
	if (al.commonattr & D_ATTR_CMN_FLAGS) {
		UNPACK(dflags);
		setflags = true;
	}
	if (al.commonattr & D_ATTR_CMN_EXTENDED_SECURITY) {
		char *fsec = cursor;

		UNPACK(ar);
		if (ar.attr_dataoffset < 0) {
			error = EINVAL;
			goto out;
		}
		fsec += ar.attr_dataoffset;
		if (fsec < buf || end - fsec < D_FILESEC_SIZE0) {
			error = EINVAL;
			goto out;
		}
		memcpy(&u32, fsec, sizeof(u32));
		if (u32 != D_KAUTH_FILESEC_MAGIC) {
			error = EINVAL;
			goto out;
		}
		memcpy(&u32, fsec + D_FILESEC_ACL_COUNT_OFF, sizeof(u32));
		if (u32 != D_KAUTH_FILESEC_NOACL) {
			error = EOPNOTSUPP;	/* ACLs aren't translated */
			goto out;
		}
	}
	if (al.commonattr & (D_ATTR_CMN_UUID | D_ATTR_CMN_GRPUUID)) {
		error = EOPNOTSUPP;		/* no extended security */
		goto out;
	}
	if (al.commonattr & D_ATTR_CMN_ADDEDTIME)
		UNPACK_TIME(ts);		/* dropped */
	if (al.commonattr & D_ATTR_CMN_DATA_PROTECT_FLAGS)
		UNPACK(u32);			/* dropped */
	if ((al.volattr & D_ATTR_VOL_INFO) &&
	    (al.volattr & D_ATTR_VOL_NAME || fndrinfo != NULL)) {
		error = EINVAL;		/* not HFS; no volume names */
		goto out;
	}
	if (al.fileattr & D_ATTR_FILE_DEVTYPE) {
		error = EINVAL;
		goto out;
	}

	/* flags first if the file is immutable or append-only now */
	flagsfirst = false;
	if (setflags) {
		if ((error = dsa_getflags(td, vp, &cur)) != 0)
			goto out;
		flagsfirst = (cur & (IMMUTABLE | APPEND)) != 0;
	}
	if (setflags && flagsfirst &&
	    (error = dsa_setflags(td, vp, dflags)) != 0)
		goto out;
	if (fndrinfo != NULL && va.va_mode != (mode_t)VNOVAL &&
	    (va.va_mode & S_IWUSR) == 0) {
		if ((error = dsa_setfinderinfo(td, vp, fndrinfo)) != 0)
			goto out;
		fndrinfo = NULL;
	}
	if (any && (error = dsa_setattr(td, vp, &va)) != 0)
		goto out;
	if (fndrinfo != NULL &&
	    (error = dsa_setfinderinfo(td, vp, fndrinfo)) != 0)
		goto out;
	if (setflags && !flagsfirst)
		error = dsa_setflags(td, vp, dflags);
out:
	free(buf, M_TEMP);
	return (error);
}

#undef UNPACK
#undef UNPACK_TIME

/* A path's vnode, referenced (dirfd for setattrlistat). */
static int
dsa_lookup(struct thread *td, int dirfd, const char *upath, bool follow,
    struct vnode **vpp)
{
	struct nameidata nd;
	int error;

	NDINIT_AT(&nd, LOOKUP, (follow ? FOLLOW : NOFOLLOW) | AUDITVNODE1,
	    UIO_USERSPACE, upath, dirfd);
	if ((error = namei(&nd)) != 0)
		return (error);
	NDFREE_PNBUF(&nd);
	*vpp = nd.ni_vp;
	return (0);
}

/* chflags(path, flags) */
int
darwin_chflags(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct vnode *vp;
	int error;

	if ((error = dsa_lookup(td, AT_FDCWD, (const char *)a[0], true,
	    &vp)) != 0)
		return (error);
	error = dsa_setflags(td, vp, (uint32_t)a[1]);
	vrele(vp);
	return (error);
}

/* fchflags(fd, flags) */
int
darwin_fchflags(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct file *fp;
	int error;

	if ((error = getvnode(td, (int)a[0], &cap_fchflags_rights, &fp)) != 0)
		return (error);
	error = dsa_setflags(td, fp->f_vnode, (uint32_t)a[1]);
	fdrop(fp, td);
	return (error);
}

/* setattrlist(path, alist, buf, size, options) */
int
darwin_setattrlist(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct vnode *vp;
	int error;

	if ((error = dsa_lookup(td, AT_FDCWD, (const char *)a[0],
	    ((uint32_t)a[4] & D_FSOPT_NOFOLLOW) == 0, &vp)) != 0)
		return (error);
	error = dsa_setattrlist(td, vp, (void *)a[1], (void *)a[2],
	    (size_t)a[3]);
	vrele(vp);
	return (error);
}

/* fsetattrlist(fd, alist, buf, size, options) */
int
darwin_fsetattrlist(struct thread *td, void *argp)
{
	register_t *a = argp;
	cap_rights_t rights;
	struct file *fp;
	int error;

	cap_rights_init(&rights, CAP_FCHFLAGS, CAP_FCHMOD, CAP_FCHOWN,
	    CAP_FUTIMES, CAP_EXTATTR_SET);
	if ((error = getvnode(td, (int)a[0], &rights, &fp)) != 0)
		return (error);
	error = dsa_setattrlist(td, fp->f_vnode, (void *)a[1], (void *)a[2],
	    (size_t)a[3]);
	fdrop(fp, td);
	return (error);
}

/* setattrlistat(fd, path, alist, buf, size, options) */
int
darwin_setattrlistat(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct vnode *vp;
	int error;

	if ((error = dsa_lookup(td, (int)a[0], (const char *)a[1],
	    ((uint32_t)a[5] & D_FSOPT_NOFOLLOW) == 0, &vp)) != 0)
		return (error);
	error = dsa_setattrlist(td, vp, (void *)a[2], (void *)a[3],
	    (size_t)a[4]);
	vrele(vp);
	return (error);
}
