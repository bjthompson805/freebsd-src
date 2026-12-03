/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Darwin extended attributes (getxattr .. flistxattr, 234-241) on FreeBSD's
 * extattr, as xnu's bsd/vfs/vfs_syscalls.c answers them:
 *
 * - Darwin names have no namespace; here every name lives in FreeBSD's
 *   EXTATTR_NAMESPACE_USER (my choice), so a Darwin process and a FreeBSD
 *   process see the same attributes there.
 * - XATTR_NOSECURITY and XATTR_NODEFAULT are EINVAL; XATTR_NOFOLLOW acts on
 *   a link itself; XATTR_SHOWCOMPRESSION has nothing to show here.
 * - get with no buffer (or size -1, xnu's compatibility case) returns the
 *   size; a buffer too small is ERANGE (FreeBSD would truncate); set with
 *   XATTR_CREATE / XATTR_REPLACE is EEXIST / ENOATTR; a name longer than
 *   XATTR_MAXNAMELEN (127) is ENAMETOOLONG.
 * - position: only com.apple.ResourceFork has offsets in xnu; a non-zero
 *   position is EINVAL here (my choice: FreeBSD's extattr has no offset).
 * - list returns NUL-terminated names (FreeBSD's are length-prefixed), and
 *   ERANGE for a buffer too small.
 * - xnu's protected names (com.apple.system.*, entitlement-checked) are not
 *   special here (my choice: no entitlements).
 * ENOATTR goes to Darwin's number through the errno table.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/extattr.h>
#include <sys/limits.h>
#include <sys/malloc.h>
#include <sys/namei.h>
#include <sys/proc.h>
#include <sys/syscallsubr.h>
#include <sys/uio.h>

#include <compat/darwin/darwin.h>

/* SDK sys/xattr.h */
#define	D_XATTR_NOFOLLOW	0x0001
#define	D_XATTR_CREATE		0x0002
#define	D_XATTR_REPLACE		0x0004
#define	D_XATTR_NOSECURITY	0x0008
#define	D_XATTR_NODEFAULT	0x0010
#define	D_XATTR_MAXNAMELEN	127
#define	D_XATTR_MAXSIZE		INT32_MAX

#define	XNS	EXTATTR_NAMESPACE_USER

/* the file a call names: a user path (path != NULL) or a descriptor */
struct dx_target {
	const char	*path;
	int		fd;
	int		follow;
};

static void
dx_path(struct dx_target *t, register_t upath, int options)
{

	t->path = (const char *)upath;
	t->fd = -1;
	t->follow = (options & D_XATTR_NOFOLLOW) ? NOFOLLOW : FOLLOW;
}

static void
dx_fd(struct dx_target *t, register_t fd)
{

	t->path = NULL;
	t->fd = (int)fd;
	t->follow = FOLLOW;
}

static int
dx_name(register_t uname, char *name)
{
	size_t len;
	int error;

	error = copyinstr((const void *)uname, name, D_XATTR_MAXNAMELEN + 1,
	    &len);
	if (error == 0 && len <= 1)
		return (EINVAL);
	return (error);
}

static int
dx_get(struct thread *td, struct dx_target *t, const char *name, void *data,
    size_t n)
{

	if (t->path != NULL)
		return (kern_extattr_get_path(td, t->path, XNS, name, data, n,
		    t->follow, UIO_USERSPACE));
	return (kern_extattr_get_fd(td, t->fd, XNS, name, data, n));
}

/* getxattr(path, name, value, size, position, options) and fgetxattr */
static int
dx_getxattr(struct thread *td, struct dx_target *t, register_t *a)
{
	char name[D_XATTR_MAXNAMELEN + 1];
	void *value = (void *)a[2];
	size_t size = (size_t)a[3], asize;
	int error;

	if ((int)a[5] & (D_XATTR_NOSECURITY | D_XATTR_NODEFAULT))
		return (EINVAL);
	if ((uint32_t)a[4] != 0)
		return (EINVAL);
	if ((error = dx_name(a[1], name)) != 0)
		return (error);
	if ((error = dx_get(td, t, name, NULL, 0)) != 0)
		return (error);
	asize = td->td_retval[0];
	if (value == NULL || size == (size_t)-1 || size == 0xffffffff)
		return (0);		/* the size */
	if (asize > MIN(size, (size_t)D_XATTR_MAXSIZE))
		return (ERANGE);
	return (dx_get(td, t, name, value, asize));
}

/* setxattr(path, name, value, size, position, options) and fsetxattr */
static int
dx_setxattr(struct thread *td, struct dx_target *t, register_t *a)
{
	char name[D_XATTR_MAXNAMELEN + 1];
	void *value = (void *)a[2];
	size_t size = (size_t)a[3];
	int options = (int)a[5], error, exists;

	if (options & (D_XATTR_NOSECURITY | D_XATTR_NODEFAULT))
		return (EINVAL);
	if ((uint32_t)a[4] != 0)
		return (EINVAL);
	if ((options & D_XATTR_CREATE) && (options & D_XATTR_REPLACE))
		return (EINVAL);
	if ((size != 0 && value == NULL) || size > INT_MAX)
		return (EINVAL);
	if ((error = dx_name(a[1], name)) != 0)
		return (error);
	if (options & (D_XATTR_CREATE | D_XATTR_REPLACE)) {
		error = dx_get(td, t, name, NULL, 0);
		if (error != 0 && error != ENOATTR)
			return (error);
		exists = error == 0;
		if ((options & D_XATTR_CREATE) && exists)
			return (EEXIST);
		if ((options & D_XATTR_REPLACE) && !exists)
			return (ENOATTR);
	}
	if (t->path != NULL)
		error = kern_extattr_set_path(td, t->path, XNS, name, value,
		    size, t->follow, UIO_USERSPACE);
	else
		error = kern_extattr_set_fd(td, t->fd, XNS, name, value, size);
	td->td_retval[0] = 0;
	return (error);
}

/* removexattr(path, name, options) and fremovexattr */
static int
dx_removexattr(struct thread *td, struct dx_target *t, register_t *a)
{
	char name[D_XATTR_MAXNAMELEN + 1];
	int error;

	if ((int)a[2] & (D_XATTR_NOSECURITY | D_XATTR_NODEFAULT))
		return (EINVAL);
	if ((error = dx_name(a[1], name)) != 0)
		return (error);
	if (t->path != NULL)
		return (kern_extattr_delete_path(td, t->path, XNS, name,
		    t->follow, UIO_USERSPACE));
	return (kern_extattr_delete_fd(td, t->fd, XNS, name));
}

/* listxattr(path, namebuf, bufsize, options) and flistxattr */
static int
dx_listxattr(struct thread *td, struct dx_target *t, register_t *a)
{
	void *ubuf = (void *)a[1];
	size_t bufsize = (size_t)a[2];
	struct iovec iov;
	struct uio uio;
	char *k, *out;
	size_t klen, i, olen;
	int error;

	if ((int)a[3] & (D_XATTR_NOSECURITY | D_XATTR_NODEFAULT))
		return (EINVAL);
	/* FreeBSD's list: the size first, then the length-prefixed names */
	memset(&uio, 0, sizeof(uio));
	uio.uio_rw = UIO_READ;
	uio.uio_segflg = UIO_SYSSPACE;
	uio.uio_td = td;
	error = t->path != NULL ?
	    kern_extattr_list_path(td, t->path, XNS, NULL, t->follow,
	    UIO_USERSPACE) :
	    kern_extattr_list_fd(td, t->fd, XNS, NULL);
	if (error != 0)
		return (error);
	klen = td->td_retval[0];
	k = malloc(klen + 1, M_TEMP, M_WAITOK);
	iov.iov_base = k;
	iov.iov_len = klen;
	uio.uio_iov = &iov;
	uio.uio_iovcnt = 1;
	uio.uio_resid = klen;
	error = klen == 0 ? 0 : t->path != NULL ?
	    kern_extattr_list_path(td, t->path, XNS, &uio, t->follow,
	    UIO_USERSPACE) :
	    kern_extattr_list_fd(td, t->fd, XNS, &uio);
	if (error != 0) {
		free(k, M_TEMP);
		return (error);
	}
	klen -= uio.uio_resid;
	/* "\003abc\002de" -> "abc\0de\0": the same length */
	out = malloc(klen + 1, M_TEMP, M_WAITOK);
	for (i = 0, olen = 0; i < klen && i + 1 + (u_char)k[i] <= klen;
	    i += 1 + (u_char)k[i]) {
		memcpy(out + olen, k + i + 1, (u_char)k[i]);
		olen += (u_char)k[i];
		out[olen++] = '\0';
	}
	free(k, M_TEMP);
	error = 0;
	if (ubuf != NULL) {
		if (olen > bufsize)
			error = ERANGE;
		else if (olen > 0)
			error = copyout(out, ubuf, olen);
	}
	free(out, M_TEMP);
	if (error == 0)
		td->td_retval[0] = olen;
	return (error);
}

int
darwin_getxattr(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct dx_target t;

	dx_path(&t, a[0], (int)a[5]);
	return (dx_getxattr(td, &t, a));
}

int
darwin_fgetxattr(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct dx_target t;

	dx_fd(&t, a[0]);
	return (dx_getxattr(td, &t, a));
}

int
darwin_setxattr(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct dx_target t;

	dx_path(&t, a[0], (int)a[5]);
	return (dx_setxattr(td, &t, a));
}

int
darwin_fsetxattr(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct dx_target t;

	dx_fd(&t, a[0]);
	return (dx_setxattr(td, &t, a));
}

int
darwin_removexattr(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct dx_target t;

	dx_path(&t, a[0], (int)a[2]);
	return (dx_removexattr(td, &t, a));
}

int
darwin_fremovexattr(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct dx_target t;

	dx_fd(&t, a[0]);
	return (dx_removexattr(td, &t, a));
}

int
darwin_listxattr(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct dx_target t;

	dx_path(&t, a[0], (int)a[3]);
	return (dx_listxattr(td, &t, a));
}

int
darwin_flistxattr(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct dx_target t;

	dx_fd(&t, a[0]);
	return (dx_listxattr(td, &t, a));
}
