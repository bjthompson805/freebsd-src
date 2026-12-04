/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Darwin file and memory system calls whose arguments or structures differ
 * from FreeBSD's: open flags, AT_* values, struct stat64, mmap flags,
 * madvise advice, fcntl commands; plus the Mach VM traps and a few calls
 * dyld makes at startup (code signing, SIP). Constants are from xnu's
 * bsd/sys/{fcntl,mman,stat}.h, compared against FreeBSD's.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/capsicum.h>
#include <sys/dirent.h>
#include <sys/fcntl.h>
#include <sys/file.h>
#include <sys/filedesc.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/mman.h>
#include <sys/mount.h>
#include <sys/mutex.h>
#include <sys/namei.h>
#include <sys/proc.h>
#include <sys/jail.h>
#include <sys/random.h>
#include <sys/resourcevar.h>
#include <sys/stat.h>
#include <sys/syscallsubr.h>
#include <sys/sysent.h>
#include <sys/sysproto.h>
#include <sys/unistd.h>
#include <sys/uuid.h>
#include <sys/vnode.h>

#include <vm/vm.h>
#include <vm/vm_param.h>
#include <vm/pmap.h>
#include <vm/vm_extern.h>
#include <vm/vm_map.h>

#include <compat/darwin/darwin.h>

/* ---- open(2) flags and AT_* values ---- */

#define	D_O_NOCTTY		0x00020000
#define	D_O_EVTONLY		0x00008000
#define	D_O_DIRECTORY		0x00100000
#define	D_O_SYMLINK		0x00200000
#define	D_O_DSYNC		0x00400000
#define	D_O_CLOEXEC		0x01000000
#define	D_O_CLOFORK		0x08000000
#define	D_O_NOFOLLOW_ANY	0x20000000

#define	D_AT_FDCWD		(-2)
#define	D_AT_EACCESS		0x0010
#define	D_AT_SYMLINK_NOFOLLOW	0x0020
#define	D_AT_SYMLINK_FOLLOW	0x0040
#define	D_AT_REMOVEDIR		0x0080

static int
darwin_oflags(int f)
{
	/* O_ACCMODE .. O_EXCL (0x0fff) are the same on both. */
	int r = f & 0x0fff;

	if (f & D_O_NOCTTY)
		r |= O_NOCTTY;
	if (f & D_O_DIRECTORY)
		r |= O_DIRECTORY;
	if (f & D_O_SYMLINK)		/* open the link itself */
		r |= O_NOFOLLOW | O_PATH;
	if (f & D_O_DSYNC)
		r |= O_DSYNC;
	if (f & D_O_CLOEXEC)
		r |= O_CLOEXEC;
	if (f & D_O_CLOFORK)
		r |= O_CLOFORK;
	if (f & D_O_NOFOLLOW_ANY)
		r |= O_NOFOLLOW;
	/* O_EVTONLY: an open only for events, read-only here. */
	return (r);
}

/* posix_spawn's open file actions (darwin_spawn.c) */
int
darwin_spawn_oflags(int f)
{

	return (darwin_oflags(f));
}

/* Back to Darwin's flags, for F_GETFL. */
static int
darwin_oflags_out(int r)
{
	int f = r & 0x0fff;

	if (r & O_NOCTTY)
		f |= D_O_NOCTTY;
	if (r & O_DIRECTORY)
		f |= D_O_DIRECTORY;
	if (r & O_DSYNC)
		f |= D_O_DSYNC;
	return (f);
}

static int
darwin_atfd(int fd)
{

	return (fd == D_AT_FDCWD ? AT_FDCWD : fd);
}

static int
darwin_atflags(int f)
{
	int r = 0;

	if (f & D_AT_EACCESS)
		r |= AT_EACCESS;
	if (f & D_AT_SYMLINK_NOFOLLOW)
		r |= AT_SYMLINK_NOFOLLOW;
	if (f & D_AT_SYMLINK_FOLLOW)
		r |= AT_SYMLINK_FOLLOW;
	if (f & D_AT_REMOVEDIR)
		r |= AT_REMOVEDIR;
	return (r);
}

/* open(path, flags, mode), open_nocancel */
int
darwin_open(struct thread *td, void *argp)
{
	register_t *a = argp;

	return (kern_openat(td, AT_FDCWD, (const char *)a[0], UIO_USERSPACE,
	    darwin_oflags((int)a[1]), (int)a[2]));
}

/* openat(fd, path, flags, mode), openat_nocancel */
int
darwin_openat(struct thread *td, void *argp)
{
	register_t *a = argp;

	return (kern_openat(td, darwin_atfd((int)a[0]), (const char *)a[1],
	    UIO_USERSPACE, darwin_oflags((int)a[2]), (int)a[3]));
}

/* ---- struct stat64 ---- */

struct darwin_timespec {
	int64_t		tv_sec;
	int64_t		tv_nsec;
};

struct darwin_stat64 {
	int32_t		st_dev;
	uint16_t	st_mode;
	uint16_t	st_nlink;
	uint64_t	st_ino;
	uint32_t	st_uid;
	uint32_t	st_gid;
	int32_t		st_rdev;
	struct darwin_timespec st_atimespec;
	struct darwin_timespec st_mtimespec;
	struct darwin_timespec st_ctimespec;
	struct darwin_timespec st_birthtimespec;
	int64_t		st_size;
	int64_t		st_blocks;
	int32_t		st_blksize;
	uint32_t	st_flags;
	uint32_t	st_gen;
	int32_t		st_lspare;
	int64_t		st_qspare[2];
};
CTASSERT(sizeof(struct darwin_stat64) == 144);

static int
darwin_stat_out(const struct stat *sb, void *uaddr)
{
	struct darwin_stat64 ds;

	memset(&ds, 0, sizeof(ds));
	ds.st_dev = (int32_t)sb->st_dev;
	ds.st_mode = sb->st_mode;
	ds.st_nlink = MIN(sb->st_nlink, UINT16_MAX);
	ds.st_ino = sb->st_ino;
	ds.st_uid = sb->st_uid;
	ds.st_gid = sb->st_gid;
	ds.st_rdev = (int32_t)sb->st_rdev;
	ds.st_atimespec.tv_sec = sb->st_atim.tv_sec;
	ds.st_atimespec.tv_nsec = sb->st_atim.tv_nsec;
	ds.st_mtimespec.tv_sec = sb->st_mtim.tv_sec;
	ds.st_mtimespec.tv_nsec = sb->st_mtim.tv_nsec;
	ds.st_ctimespec.tv_sec = sb->st_ctim.tv_sec;
	ds.st_ctimespec.tv_nsec = sb->st_ctim.tv_nsec;
	ds.st_birthtimespec.tv_sec = sb->st_birthtim.tv_sec;
	ds.st_birthtimespec.tv_nsec = sb->st_birthtim.tv_nsec;
	ds.st_size = sb->st_size;
	ds.st_blocks = sb->st_blocks;
	ds.st_blksize = sb->st_blksize;
	ds.st_flags = sb->st_flags;
	ds.st_gen = sb->st_gen;
	return (copyout(&ds, uaddr, sizeof(ds)));
}

/* stat64(path, ub) */
int
darwin_stat64(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct stat sb;
	int error;

	error = kern_statat(td, 0, AT_FDCWD, (const char *)a[0],
	    UIO_USERSPACE, &sb);
	return (error != 0 ? error : darwin_stat_out(&sb, (void *)a[1]));
}

/* lstat64(path, ub) */
int
darwin_lstat64(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct stat sb;
	int error;

	error = kern_statat(td, AT_SYMLINK_NOFOLLOW, AT_FDCWD,
	    (const char *)a[0], UIO_USERSPACE, &sb);
	return (error != 0 ? error : darwin_stat_out(&sb, (void *)a[1]));
}

/* fstat64(fd, ub) */
int
darwin_fstat64(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct stat sb;
	int error;

	error = kern_fstat(td, (int)a[0], &sb);
	return (error != 0 ? error : darwin_stat_out(&sb, (void *)a[1]));
}

/* fstatat64(fd, path, ub, flag) */
int
darwin_fstatat64(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct stat sb;
	int error;

	error = kern_statat(td, darwin_atflags((int)a[3]),
	    darwin_atfd((int)a[0]), (const char *)a[1], UIO_USERSPACE, &sb);
	return (error != 0 ? error : darwin_stat_out(&sb, (void *)a[2]));
}

/*
 * stat64_extended(path, ub, xsecurity, xsecurity_size), lstat64_extended,
 * fstat64_extended (341-343): stat64 plus the file's ACL as a kauth filesec.
 * No ACL is reported here (my choice: FreeBSD's ACLs aren't translated), so
 * *xsecurity_size gets 0, as xnu stores for a file without one
 * (KAUTH_FILESEC_NONE).
 */
static int
darwin_stat_extended(struct thread *td, register_t *a,
    int (*statfn)(struct thread *, void *))
{
	uint64_t zero = 0;
	int error;

	if ((error = statfn(td, a)) != 0)
		return (error);
	if (a[2] != 0 && a[3] != 0)
		error = copyout(&zero, (void *)a[3], sizeof(zero));
	return (error);
}

int
darwin_stat64_extended(struct thread *td, void *argp)
{

	return (darwin_stat_extended(td, argp, darwin_stat64));
}

int
darwin_lstat64_extended(struct thread *td, void *argp)
{

	return (darwin_stat_extended(td, argp, darwin_lstat64));
}

int
darwin_fstat64_extended(struct thread *td, void *argp)
{

	return (darwin_stat_extended(td, argp, darwin_fstat64));
}

/*
 * chmod_extended(path, uid, gid, mode, xsecurity) (282) and
 * fchmod_extended(fd, uid, gid, mode, xsecurity) (283), as xnu-7195
 * vfs_syscalls.c: the owner unless KAUTH_UID_NONE, the group unless
 * KAUTH_GID_NONE, the mode (& ALLPERMS) unless -1. xsecurity is a kauth
 * filesec ACL; ACLs aren't translated here (see stat64_extended), so the
 * values that set none are accepted -- NULL, _FILESEC_REMOVE_ACL (1) and,
 * for fchmod_extended, -1 -- and a real ACL is ENOTSUP (my choice).
 */
#define	D_KAUTH_UID_NONE	(~(uid_t)0 - 100)
#define	D_KAUTH_GID_NONE	(~(gid_t)0 - 100)

static int
darwin_chmod_extended_at(struct thread *td, int fd, const char *path,
    enum uio_seg seg, int flag, register_t *a)
{
	uid_t uid = (uid_t)a[1];
	gid_t gid = (gid_t)a[2];
	int mode = (int)a[3];
	uintptr_t xsec = (uintptr_t)a[4];
	int error;

	if (xsec != 0 && xsec != 1 && xsec != (uintptr_t)-1)
		return (ENOTSUP);
	if (uid != D_KAUTH_UID_NONE || gid != D_KAUTH_GID_NONE) {
		error = kern_fchownat(td, fd, path, seg,
		    uid != D_KAUTH_UID_NONE ? uid : (uid_t)-1,
		    gid != D_KAUTH_GID_NONE ? gid : (gid_t)-1, flag);
		if (error != 0)
			return (error);
	}
	if (mode != -1)
		return (kern_fchmodat(td, fd, path, seg, mode & ALLPERMS,
		    flag));
	return (0);
}

int
darwin_chmod_extended(struct thread *td, void *argp)
{
	register_t *a = argp;

	return (darwin_chmod_extended_at(td, AT_FDCWD, (const char *)a[0],
	    UIO_USERSPACE, 0, a));
}

int
darwin_fchmod_extended(struct thread *td, void *argp)
{
	register_t *a = argp;

	return (darwin_chmod_extended_at(td, (int)a[0], "", UIO_SYSSPACE,
	    AT_EMPTY_PATH, a));
}

/* gettid(uidp, gidp): no per-thread identity here; xnu then says ESRCH. */
int
darwin_gettid(struct thread *td __unused, void *argp __unused)
{

	return (ESRCH);
}

/* ---- mmap(2), madvise(2) ---- */

#define	D_MAP_SHARED		0x0001
#define	D_MAP_PRIVATE		0x0002
#define	D_MAP_FIXED		0x0010
#define	D_MAP_HASSEMAPHORE	0x0200
#define	D_MAP_JIT		0x0800
#define	D_MAP_ANON		0x1000

/* mmap(addr, len, prot, flags, fd, pos) */
int
darwin_mmap(struct thread *td, void *argp)
{
	register_t *a = argp;
	int df = (int)a[3], flags = 0, fd = (int)a[4];

	flags = df & (D_MAP_SHARED | D_MAP_PRIVATE | D_MAP_FIXED |
	    D_MAP_HASSEMAPHORE);
	if (df & D_MAP_ANON) {
		flags |= MAP_ANON;
		/* Darwin passes a VM tag (VM_MAKE_TAG) or -1 as the fd. */
		fd = -1;
	}
	/*
	 * MAP_JIT: RWX is allowed for Darwin processes (no MAP_WXORX). The
	 * rest (NOCACHE, NORESERVE, RESILIENT_*, NOEXTEND) are hints.
	 */
	return (kern_mmap(td, &(struct mmap_req){
		.mr_hint = (vm_offset_t)a[0],
		.mr_len = (vm_size_t)a[1],
		.mr_prot = (int)a[2] & (PROT_READ | PROT_WRITE | PROT_EXEC),
		.mr_flags = flags,
		.mr_fd = fd,
		.mr_pos = (off_t)a[5],
	}));
}

#define	D_MADV_ZERO_WIRED_PAGES	6
#define	D_MADV_FREE_REUSABLE	7
#define	D_MADV_FREE_REUSE	8
#define	D_MADV_CAN_REUSE	9
#define	D_MADV_PAGEOUT		10

/* madvise(addr, len, behav) */
int
darwin_madvise(struct thread *td, void *argp)
{
	register_t *a = argp;
	int behav = (int)a[2];

	switch (behav) {
	case MADV_NORMAL:
	case MADV_RANDOM:
	case MADV_SEQUENTIAL:
	case MADV_WILLNEED:
	case MADV_DONTNEED:
	case MADV_FREE:
		break;
	case D_MADV_FREE_REUSABLE:
		behav = MADV_FREE;
		break;
	case D_MADV_ZERO_WIRED_PAGES:
	case D_MADV_FREE_REUSE:
	case D_MADV_CAN_REUSE:
	case D_MADV_PAGEOUT:
	default:
		return (0);
	}
	return (kern_madvise(td, (uintptr_t)a[0], (size_t)a[1], behav));
}

/* ---- fcntl(2) ---- */

#define	D_F_DUPFD		0
#define	D_F_GETFD		1
#define	D_F_SETFD		2
#define	D_F_GETFL		3
#define	D_F_SETFL		4
#define	D_F_GETOWN		5
#define	D_F_SETOWN		6
#define	D_F_GETLK		7
#define	D_F_SETLK		8
#define	D_F_SETLKW		9
#define	D_F_FLUSH_DATA		40
#define	D_F_PREALLOCATE		42
#define	D_F_RDADVISE		44
#define	D_F_RDAHEAD		45
#define	D_F_NOCACHE		48
#define	D_F_GETPATH		50
#define	D_F_FULLFSYNC		51
#define	D_F_ADDSIGS		59
#define	D_F_ADDFILESIGS		61
#define	D_F_DUPFD_CLOEXEC	67
#define	D_F_SETNOSIGPIPE	73
#define	D_F_GETNOSIGPIPE	74
#define	D_F_BARRIERFSYNC	85
#define	D_F_ADDFILESIGS_RETURN	97
#define	D_F_CHECK_LV		98
#define	D_F_SPECULATIVE_READ	101
#define	D_F_GETPATH_NOFIRMLINK	102

static int
darwin_getpath(struct thread *td, int fd, void *ubuf)
{
	struct file *fp;
	char *path, *freepath;
	int error;

	error = getvnode(td, fd, &cap_fcntl_rights, &fp);
	if (error != 0)
		return (error);
	error = vn_fullpath(fp->f_vnode, &path, &freepath);
	fdrop(fp, td);
	if (error != 0)
		return (error);
	/* Darwin's buffer is MAXPATHLEN (1024) bytes; paths as Darwin sees them. */
	path = __DECONST(char *, darwin_path_view(path));
	if (strlen(path) + 1 > MAXPATHLEN)
		error = ENAMETOOLONG;
	else
		error = copyout(path, ubuf, strlen(path) + 1);
	free(freepath, M_TEMP);
	return (error);
}

/* fcntl(fd, cmd, arg), fcntl_nocancel */
int
darwin_fcntl(struct thread *td, void *argp)
{
	register_t *a = argp;
	int fd = (int)a[0], cmd = (int)a[1];
	intptr_t arg = (intptr_t)a[2];
	int error;

	switch (cmd) {
	case D_F_DUPFD:
		return (kern_fcntl(td, fd, F_DUPFD, arg));
	case D_F_DUPFD_CLOEXEC:
		return (kern_fcntl(td, fd, F_DUPFD_CLOEXEC, arg));
	case D_F_GETFD:
		return (kern_fcntl(td, fd, F_GETFD, arg));
	case D_F_SETFD:
		return (kern_fcntl(td, fd, F_SETFD, arg & FD_CLOEXEC));
	case D_F_GETFL:
		error = kern_fcntl(td, fd, F_GETFL, arg);
		if (error == 0)
			td->td_retval[0] = darwin_oflags_out(td->td_retval[0]);
		return (error);
	case D_F_SETFL:
		return (kern_fcntl(td, fd, F_SETFL, darwin_oflags((int)arg)));
	case D_F_GETOWN:
		return (kern_fcntl(td, fd, F_GETOWN, arg));
	case D_F_SETOWN:
		return (kern_fcntl(td, fd, F_SETOWN, arg));
	case D_F_GETLK:
		return (kern_fcntl_freebsd(td, fd, F_GETLK, arg));
	case D_F_SETLK:
		return (kern_fcntl_freebsd(td, fd, F_SETLK, arg));
	case D_F_SETLKW:
		return (kern_fcntl_freebsd(td, fd, F_SETLKW, arg));
	case D_F_GETPATH:
	case D_F_GETPATH_NOFIRMLINK:
		return (darwin_getpath(td, fd, (void *)arg));
	case D_F_FULLFSYNC:
	case D_F_BARRIERFSYNC:
		return (kern_fsync(td, fd, true));
	/* Hints, and code signature registration: nothing to do here. */
	case D_F_FLUSH_DATA:
	case D_F_PREALLOCATE:
	case D_F_RDADVISE:
	case D_F_RDAHEAD:
	case D_F_NOCACHE:
	case D_F_SPECULATIVE_READ:
	case D_F_SETNOSIGPIPE:
	case D_F_ADDSIGS:
	case D_F_ADDFILESIGS:
	case D_F_CHECK_LV:
		td->td_retval[0] = 0;
		return (0);
	case D_F_GETNOSIGPIPE:
		td->td_retval[0] = 0;
		return (0);
	case D_F_ADDFILESIGS_RETURN:
		/*
		 * The argument is a fsignatures_t whose fs_file_start becomes
		 * the end of the signed range: say everything is covered.
		 */
		return (0);
	default:
		DARWIN_DPRINTF("pid %d: fcntl cmd %d not supported\n",
		    td->td_proc->p_pid, cmd);
		return (EINVAL);
	}
}

/* ---- time and limits ---- */

/* A Darwin timeval from user space; the padding word is ignored. */
int
darwin_timeval_in(const void *uaddr, struct timeval *tv)
{
	struct darwin_timeval dtv;
	int error;

	error = copyin(uaddr, &dtv, sizeof(dtv));
	if (error != 0)
		return (error);
	tv->tv_sec = dtv.tv_sec;
	tv->tv_usec = dtv.tv_usec;
	return (0);
}

void
darwin_timeval_out(const struct timeval *tv, struct darwin_timeval *dtv)
{

	dtv->tv_sec = tv->tv_sec;
	dtv->tv_usec = (int32_t)tv->tv_usec;
	dtv->tv_pad = 0;
}

/*
 * gettimeofday(tp, tzp, mach_absolute_time *): xnu also stores the
 * mach_absolute_time() of the same moment through the third pointer.
 */
int
darwin_gettimeofday(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct timeval tv;
	struct timezone tz = { 0, 0 };
	uint64_t abs;
	int error = 0;

	__asm __volatile("isb; mrs %0, cntvct_el0" : "=r" (abs));
	microtime(&tv);
	if (a[0] != 0)
		error = copyout(&tv, (void *)a[0], sizeof(tv));
	if (error == 0 && a[1] != 0)
		error = copyout(&tz, (void *)a[1], sizeof(tz));
	if (error == 0 && a[2] != 0)
		error = copyout(&abs, (void *)a[2], sizeof(abs));
	td->td_retval[0] = 0;
	return (error);
}

#define	D_RLIMIT_AS		5
#define	D_RLIMIT_NOFILE		8
#define	D_RLIM_NLIMITS		9
#define	D_RLIMIT_POSIX_FLAG	0x1000

/* Darwin resource numbers: 0-4 and 6-8 are FreeBSD's; 5 is RLIMIT_AS. */
static int
darwin_rlimit_which(int which, u_int *out)
{

	which &= ~D_RLIMIT_POSIX_FLAG;
	if (which < 0 || which >= D_RLIM_NLIMITS)
		return (EINVAL);
	*out = which == D_RLIMIT_AS ? RLIMIT_AS : which;
	return (0);
}

/* getrlimit(resource, rlp) */
int
darwin_getrlimit(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct rlimit rl;
	u_int which;
	int error;

	if ((error = darwin_rlimit_which((int)a[0], &which)) != 0)
		return (error);
	lim_rlimit(td, which, &rl);
	return (copyout(&rl, (void *)a[1], sizeof(rl)));
}

/* setrlimit(resource, rlp) */
int
darwin_setrlimit(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct rlimit rl;
	u_int which;
	int error;

	if ((error = darwin_rlimit_which((int)a[0], &which)) != 0)
		return (error);
	if ((error = copyin((void *)a[1], &rl, sizeof(rl))) != 0)
		return (error);
	return (kern_setrlimit(td, which, &rl));
}

/* ---- startup calls ---- */

/* pipe() (42): as xnu, the two descriptors come back in x0 and x1. */
int
darwin_pipe(struct thread *td, void *argp __unused)
{
	int fildes[2], error;

	if ((error = kern_pipe(td, fildes, 0, NULL, NULL)) != 0)
		return (error);
	td->td_retval[0] = fildes[0];
	td->td_retval[1] = fildes[1];
	return (0);
}

/* getentropy(buf, size): at most 256 bytes, all or nothing. */
int
darwin_getentropy(struct thread *td, void *argp)
{
	register_t *a = argp;
	char buf[256];
	size_t len = (size_t)a[1];

	if (len > sizeof(buf))
		return (EINVAL);
	arc4random_buf(buf, len);
	return (copyout(buf, (void *)a[0], len));
}

/*
 * csops (169) and csops_audittoken (170), as xnu-7195 kern_proc.c
 * csops_internal for a process without code signing: every process here
 * has csflags 0 (no CS_VALID; my choice, in NOTES), so the ops answer as
 * xnu's do for such a process. pid 0 is the caller; ops other than the
 * read-only ones need the caller itself or root (EPERM); a pid that
 * doesn't exist is ESRCH. csops_audittoken also checks the token against
 * the process: val[5] the pid, val[7] the pid version, which mach.ko's
 * tokens always give as 0 (FreeBSD has no p_idversion).
 *
 * CS_OPS_CDHASH is EBADEXEC, xnu's answer for a program without a code
 * directory (ubc_cs_getcdhash), which codesigning reads as "unsigned".
 *
 * My choices where xnu would act on the signature: CS_OPS_MARKKILL doesn't
 * SIGKILL (xnu kills a process that isn't CS_VALID; "unsigned" here is a
 * stand-in, not a broken signature); CS_OPS_PIDOFFSET is 0.
 */
#define	D_CS_OPS_STATUS			0
#define	D_CS_OPS_MARKINVALID		1
#define	D_CS_OPS_MARKHARD		2
#define	D_CS_OPS_MARKKILL		3
#define	D_CS_OPS_CDHASH			5
#define	D_CS_OPS_PIDOFFSET		6
#define	D_CS_OPS_ENTITLEMENTS_BLOB	7
#define	D_CS_OPS_MARKRESTRICT		8
#define	D_CS_OPS_SET_STATUS		9
#define	D_CS_OPS_BLOB			10
#define	D_CS_OPS_IDENTITY		11
#define	D_CS_OPS_CLEARINSTALLER		12
#define	D_CS_OPS_CLEARPLATFORM		13
#define	D_CS_OPS_TEAMID			14
#define	D_CS_OPS_CLEAR_LV		15

static int
darwin_csops_internal(struct thread *td, pid_t pid, int ops, void *uaddr,
    size_t usize, void *utoken)
{
	struct proc *p;
	uint32_t token[8], flags = 0;
	off_t off = 0;
	int forself, error = 0;

	if (pid == 0)
		pid = td->td_proc->p_pid;
	forself = pid == td->td_proc->p_pid;
	switch (ops) {
	case D_CS_OPS_STATUS:
	case D_CS_OPS_CDHASH:
	case D_CS_OPS_PIDOFFSET:
	case D_CS_OPS_ENTITLEMENTS_BLOB:
	case D_CS_OPS_IDENTITY:
	case D_CS_OPS_BLOB:
	case D_CS_OPS_TEAMID:
	case D_CS_OPS_CLEAR_LV:
		break;
	default:
		if (!forself && td->td_ucred->cr_uid != 0)
			return (EPERM);
	}
	if ((p = pfind(pid)) == NULL)
		return (ESRCH);
	PROC_UNLOCK(p);
	if (utoken != NULL) {
		if ((error = copyin(utoken, token, sizeof(token))) != 0)
			return (error);
		if (token[5] != (uint32_t)pid || token[7] != 0)
			return (ESRCH);
	}

	switch (ops) {
	case D_CS_OPS_STATUS:
		if (uaddr != NULL)
			error = copyout(&flags, uaddr, sizeof(flags));
		break;
	case D_CS_OPS_MARKINVALID:	/* not CS_VALID already */
	case D_CS_OPS_MARKKILL:
	case D_CS_OPS_MARKRESTRICT:
	case D_CS_OPS_CLEARINSTALLER:
		break;
	case D_CS_OPS_MARKHARD:		/* not CS_VALID */
		error = EINVAL;
		break;
	case D_CS_OPS_PIDOFFSET:
		error = copyout(&off, uaddr, sizeof(off));
		break;
	case D_CS_OPS_CDHASH:
		/* xnu: wrong size EINVAL; no code directory EBADEXEC */
		error = usize != 20 ? EINVAL : D_EBADEXEC;
		break;
	case D_CS_OPS_SET_STATUS:
		if (usize < sizeof(flags))
			error = ERANGE;
		else if ((error = copyin(uaddr, &flags, sizeof(flags))) == 0)
			error = EINVAL;	/* not CS_VALID */
		break;
	case D_CS_OPS_IDENTITY:
	case D_CS_OPS_TEAMID:
		/* the size check comes before the CS_VALID one */
		error = usize < 8 ? ERANGE : EINVAL;
		break;
	case D_CS_OPS_ENTITLEMENTS_BLOB:
	case D_CS_OPS_BLOB:		/* neither CS_VALID nor CS_DEBUGGED */
		error = EINVAL;
		break;
	case D_CS_OPS_CLEARPLATFORM:	/* a release kernel's answer */
		error = ENOTSUP;
		break;
	case D_CS_OPS_CLEAR_LV:		/* no entitlement to it */
		error = EPERM;
		break;
	default:
		error = EINVAL;
	}
	return (error);
}

int
darwin_csops(struct thread *td, void *argp)
{
	register_t *a = argp;

	return (darwin_csops_internal(td, (pid_t)a[0], (int)a[1],
	    (void *)a[2], (size_t)a[3], NULL));
}

int
darwin_csops_audittoken(struct thread *td, void *argp)
{
	register_t *a = argp;

	if ((void *)a[4] == NULL)
		return (EINVAL);
	return (darwin_csops_internal(td, (pid_t)a[0], (int)a[1],
	    (void *)a[2], (size_t)a[3], (void *)a[4]));
}

/*
 * gethostuuid(uuid_buf, timeoutp): xnu-7195 sys_generic.c copies the
 * timeout in, then gives IOKit's platform UUID (IOPlatformUUID). There is
 * no IOKit platform expert here: the UUID is FreeBSD's per-install
 * kern.hostuuid (the caller's jail's), in uuid_t's byte order, big-endian
 * as its string form (my choice). It is always available, so the timeout
 * is only checked.
 */
int
darwin_gethostuuid(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct timespec ts;
	char str[HOSTUUIDLEN];
	struct uuid uuid;
	uint8_t buf[16];
	int error;

	if ((error = copyin((void *)a[1], &ts, sizeof(ts))) != 0)
		return (error);
	getcredhostuuid(td->td_ucred, str, sizeof(str));
	if (parse_uuid(str, &uuid) != 0)
		return (EINVAL);
	be_uuid_enc(buf, &uuid);
	return (copyout(buf, (void *)a[0], sizeof(buf)));
}

/*
 * POSIX shared memory names, as xnu-7195 posix_shm.c pshm_get_name: at
 * most PSHMNAMLEN (31) characters (ENAMETOOLONG) and at least one (EINVAL).
 */
#define	D_PSHMNAMLEN	31

/*
 * FreeBSD's name for a Darwin one: FreeBSD's names must start with '/',
 * Darwin's needn't (notifyd's is "apple.shm.notification_center"), so a
 * name without one gets one (my choice: Darwin's "x" and "/x" are then the
 * same object). FreeBSD copies the name in from user space, so the new name
 * goes in a page mapped for the call; *upathp is the name to pass, and
 * *mapped that page (0 if the caller's own name is used), for
 * darwin_shm_done().
 */
static int
darwin_shm_name(struct thread *td, const char *uname, const char **upathp,
    vm_offset_t *mapped)
{
	char name[D_PSHMNAMLEN + 2];
	struct mmap_req mr;
	size_t len;
	int error;

	*upathp = uname;
	*mapped = 0;
	error = copyinstr(uname, name + 1, D_PSHMNAMLEN + 1, &len);
	if (error != 0)
		return (error);
	if (len < 2)
		return (EINVAL);
	if (name[1] == '/')
		return (0);
	name[0] = '/';
	memset(&mr, 0, sizeof(mr));
	mr.mr_len = PAGE_SIZE;
	mr.mr_prot = PROT_READ | PROT_WRITE;
	mr.mr_flags = MAP_ANON | MAP_PRIVATE;
	mr.mr_fd = -1;
	if ((error = kern_mmap(td, &mr)) != 0)
		return (error);
	*mapped = (vm_offset_t)td->td_retval[0];
	if ((error = copyout(name, (void *)*mapped, len + 1)) != 0) {
		(void)kern_munmap(td, *mapped, PAGE_SIZE);
		*mapped = 0;
		return (error);
	}
	*upathp = (const char *)*mapped;
	return (0);
}

static void
darwin_shm_done(struct thread *td, vm_offset_t mapped)
{
	register_t r;

	if (mapped == 0)
		return;
	r = td->td_retval[0];
	(void)kern_munmap(td, mapped, PAGE_SIZE);
	td->td_retval[0] = r;
}

/*
 * shm_open(name, oflag, mode): FreeBSD's POSIX shared memory objects,
 * close-on-exec as xnu's. xnu ignores open flags other than the access
 * mode, O_CREAT, O_EXCL and O_TRUNC, so the rest are dropped here (FreeBSD
 * refuses them). My choices: a name without a leading '/' gets one
 * (darwin_shm_name()); O_WRONLY opens O_RDWR, as FreeBSD has no write-only
 * object.
 */
int
darwin_shm_open(struct thread *td, void *argp)
{
	register_t *a = argp;
	const char *upath;
	vm_offset_t mapped;
	int error, flags;

	error = darwin_shm_name(td, (const char *)a[0], &upath, &mapped);
	if (error != 0)
		return (error);
	flags = darwin_oflags((int)a[1]);
	if ((flags & O_ACCMODE) == O_WRONLY)
		flags = (flags & ~O_ACCMODE) | O_RDWR;
	flags &= O_ACCMODE | O_CREAT | O_EXCL | O_TRUNC;
	error = kern_shm_open(td, upath, flags | O_CLOEXEC,
	    (mode_t)a[2] & ALLPERMS, NULL);
	darwin_shm_done(td, mapped);
	return (error);
}

/* shm_unlink(name) */
int
darwin_shm_unlink(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct shm_unlink_args ua;
	vm_offset_t mapped;
	int error;

	error = darwin_shm_name(td, (const char *)a[0], &ua.path, &mapped);
	if (error != 0)
		return (error);
	error = sys_shm_unlink(td, &ua);
	td->td_retval[0] = 0;	/* not the page's address (kern_mmap) */
	darwin_shm_done(td, mapped);
	return (error);
}

/* csrctl(op, buffer, size): no System Integrity Protection to consult. */
int
darwin_csrctl(struct thread *td __unused, void *args __unused)
{

	return (EPERM);
}

/*
 * getattrlist(path, alist, buf, size, options), and for now fgetattrlist,
 * getattrlistat and getattrlistbulk: not supported yet. ENOTSUP is what
 * Libc's callers handle: realpath() falls back to lstat(), fts (ls, rm,
 * find) to readdir() when the first getattrlistbulk fails, df only warns.
 * (xnu itself answers getattrlistbulk on every file system; implementing
 * the attribute lists is pending.)
 */
int
darwin_getattrlist(struct thread *td __unused, void *args __unused)
{

	return (ENOTSUP);
}

/*
 * mremap_encrypted(addr, len, cryptid, cputype, cpusubtype): as xnu, cryptid 0
 * is "not encrypted, just an empty load command" (ld64 adds one to arm64
 * images). FairPlay-encrypted images can't be supported.
 */
int
darwin_mremap_encrypted(struct thread *td __unused, void *argp)
{
	register_t *a = argp;

	if (((vm_offset_t)a[0] & PAGE_MASK) != 0)
		return (EINVAL);
	return ((uint32_t)a[2] == 0 ? 0 : ENOTSUP);
}

/*
 * fsgetpath(buf, bufsize, fsid, objid), xnu vfs_syscalls.c
 * fsgetpath_extended/fsgetpath_internal: the volume whose fsid.val[0]
 * matches (Darwin's st_dev, here too: stat64 gives va_fsid, which is the
 * mount's f_fsid.val[0]), the object VFS_VGET(objid); the path as the
 * caller sees it (darwin_path_view); the length returned counts the NUL;
 * bufsize at most PAGE_SIZE; an unknown volume is ENOTSUP. xnu has a
 * caller who isn't root pass an access check on the way to the object
 * (BUILDPATH_CHECKACCESS); here the path is looked up again with the
 * caller's credentials and must reach the same vnode (my equivalent).
 */
int
darwin_fsgetpath(struct thread *td, void *argp)
{
	register_t *a = argp;
	size_t bufsize = (size_t)a[1];
	uint64_t objid = (uint64_t)a[3];
	struct nameidata nd;
	struct mount *mp;
	struct vnode *vp;
	char *path, *freepath;
	const char *view;
	int32_t fsid[2];
	size_t len;
	int error;

	if (bufsize == 0 || bufsize > PAGE_SIZE)
		return (EINVAL);
	if ((error = copyin((void *)a[2], fsid, sizeof(fsid))) != 0)
		return (error);
	mtx_lock(&mountlist_mtx);
	TAILQ_FOREACH(mp, &mountlist, mnt_list)
		if ((int32_t)mp->mnt_stat.f_fsid.val[0] == fsid[0])
			break;
	if (mp == NULL) {
		mtx_unlock(&mountlist_mtx);
		return (ENOTSUP);
	}
	/* drops mountlist_mtx */
	if (vfs_busy(mp, MBF_MNTLSTLOCK) != 0)
		return (ENOTSUP);
	error = VFS_VGET(mp, (ino_t)objid, LK_SHARED, &vp);
	vfs_unbusy(mp);
	if (error != 0)
		return (error == EINVAL ? ENOENT : error);
	VOP_UNLOCK(vp);
	error = vn_fullpath(vp, &path, &freepath);
	if (error != 0) {
		vrele(vp);
		return (error);
	}
	if (td->td_ucred->cr_uid != 0) {
		NDINIT(&nd, LOOKUP, NOFOLLOW, UIO_SYSSPACE, path);
		error = namei(&nd);
		if (error == 0) {
			if (nd.ni_vp != vp)
				error = ENOENT;
			NDFREE_PNBUF(&nd);
			vrele(nd.ni_vp);
		}
	}
	vrele(vp);
	if (error == 0) {
		view = darwin_path_view(path);
		len = strlen(view) + 1;
		if (len > bufsize)
			error = ENOSPC;
		else
			error = copyout(view, (void *)a[0], len);
		if (error == 0)
			td->td_retval[0] = len;
	}
	free(freepath, M_TEMP);
	return (error);
}

/* ---- *at calls (xnu syscalls.master 465-475): AT_FDCWD and AT_* differ ---- */

/* faccessat(fd, path, amode, flag) */
int
darwin_faccessat(struct thread *td, void *argp)
{
	register_t *a = argp;

	return (kern_accessat(td, darwin_atfd((int)a[0]), (const char *)a[1],
	    UIO_USERSPACE, darwin_atflags((int)a[3]), (int)a[2]));
}

/* fchmodat(fd, path, mode, flag) */
int
darwin_fchmodat(struct thread *td, void *argp)
{
	register_t *a = argp;

	return (kern_fchmodat(td, darwin_atfd((int)a[0]), (const char *)a[1],
	    UIO_USERSPACE, (mode_t)a[2], darwin_atflags((int)a[3])));
}

/* fchownat(fd, path, uid, gid, flag) */
int
darwin_fchownat(struct thread *td, void *argp)
{
	register_t *a = argp;

	return (kern_fchownat(td, darwin_atfd((int)a[0]), (const char *)a[1],
	    UIO_USERSPACE, (int)a[2], (int)a[3], darwin_atflags((int)a[4])));
}

/* linkat(fd1, path1, fd2, path2, flag) */
int
darwin_linkat(struct thread *td, void *argp)
{
	register_t *a = argp;

	return (kern_linkat(td, darwin_atfd((int)a[0]), darwin_atfd((int)a[2]),
	    (const char *)a[1], (const char *)a[3], UIO_USERSPACE,
	    darwin_atflags((int)a[4])));
}

/*
 * unlinkat(fd, path, flag), xnu vfs_syscalls.c: AT_REMOVEDIR or
 * AT_REMOVEDIR_DATALESS (0x100, what Darwin's rm uses) makes it rmdir; any
 * other flag is EINVAL.
 */
#define	D_AT_REMOVEDIR_DATALESS	0x0100

int
darwin_unlinkat(struct thread *td, void *argp)
{
	register_t *a = argp;
	int fd = darwin_atfd((int)a[0]), flag = (int)a[2];

	if (flag & ~(D_AT_REMOVEDIR | D_AT_REMOVEDIR_DATALESS))
		return (EINVAL);
	if (flag & (D_AT_REMOVEDIR | D_AT_REMOVEDIR_DATALESS))
		return (kern_frmdirat(td, fd, (const char *)a[1], FD_NONE,
		    UIO_USERSPACE, 0));
	return (kern_funlinkat(td, fd, (const char *)a[1], FD_NONE,
	    UIO_USERSPACE, 0, 0));
}

/* readlinkat(fd, path, buf, bufsize) */
int
darwin_readlinkat(struct thread *td, void *argp)
{
	register_t *a = argp;

	return (kern_readlinkat(td, darwin_atfd((int)a[0]), (const char *)a[1],
	    UIO_USERSPACE, (char *)a[2], UIO_USERSPACE, (size_t)a[3]));
}

/* symlinkat(path1, fd, path2) */
int
darwin_symlinkat(struct thread *td, void *argp)
{
	register_t *a = argp;

	return (kern_symlinkat(td, (const char *)a[0], darwin_atfd((int)a[1]),
	    (const char *)a[2], UIO_USERSPACE));
}

/* mkdirat(fd, path, mode) */
int
darwin_mkdirat(struct thread *td, void *argp)
{
	register_t *a = argp;

	return (kern_mkdirat(td, darwin_atfd((int)a[0]), (const char *)a[1],
	    UIO_USERSPACE, (int)a[2]));
}

/* renameat(fromfd, from, tofd, to) */
int
darwin_renameat(struct thread *td, void *argp)
{
	register_t *a = argp;

	return (kern_renameat(td, darwin_atfd((int)a[0]), (const char *)a[1],
	    darwin_atfd((int)a[2]), (const char *)a[3], UIO_USERSPACE, 0));
}

/* ---- pathconf, fpathconf (191, 192) ---- */

/*
 * _PC_* names, Darwin -> FreeBSD (constprobe.sh pathconf): 1-9 are the same,
 * the POSIX names after them moved. Darwin's CASE_SENSITIVE is answered from
 * FreeBSD's _PC_CASE_INSENSITIVE (1 where that isn't supported) and
 * CASE_PRESERVING is 1 (my choice: FreeBSD's filesystems keep case). Other
 * Darwin-only names (NAME_CHARS_MAX, EXTENDED_SECURITY_NP, AUTH_OPAQUE_NP,
 * 2_SYMLINKS, XATTR_SIZE_BITS) get EINVAL and a log line.
 */
#define	D_PC_CASE_SENSITIVE	0x0b
#define	D_PC_CASE_PRESERVING	0x0c

static const struct {
	int	darwin;
	int	freebsd;
} darwin_pc_names[] = {
	{ 0x10, _PC_ALLOC_SIZE_MIN }, { 0x11, _PC_ASYNC_IO },
	{ 0x12, _PC_FILESIZEBITS }, { 0x13, _PC_PRIO_IO },
	{ 0x14, _PC_REC_INCR_XFER_SIZE }, { 0x15, _PC_REC_MAX_XFER_SIZE },
	{ 0x16, _PC_REC_MIN_XFER_SIZE }, { 0x17, _PC_REC_XFER_ALIGN },
	{ 0x18, _PC_SYMLINK_MAX }, { 0x19, _PC_SYNC_IO },
	{ 0x1b, _PC_MIN_HOLE_SIZE },
};

static int
darwin_pathconf_common(struct thread *td, const char *path, int fd, int name)
{
	long value;
	int error, fname, i;

	if (name == D_PC_CASE_PRESERVING) {
		td->td_retval[0] = 1;
		return (0);
	}
	fname = -1;
	if (name >= 1 && name <= 9)
		fname = name;
	else if (name == D_PC_CASE_SENSITIVE)
		fname = _PC_CASE_INSENSITIVE;
	for (i = 0; fname < 0 && i < nitems(darwin_pc_names); i++)
		if (darwin_pc_names[i].darwin == name)
			fname = darwin_pc_names[i].freebsd;
	if (fname < 0) {
		DARWIN_DPRINTF("pid %d: pathconf name %d not translated\n",
		    td->td_proc->p_pid, name);
		return (EINVAL);
	}
	if (path != NULL)
		error = kern_pathconf(td, path, UIO_USERSPACE, fname, FOLLOW,
		    &value);
	else
		error = kern_fpathconf(td, fd, fname, &value);
	if (name == D_PC_CASE_SENSITIVE) {
		if (error == EINVAL) {
			error = 0;
			value = 0;
		}
		value = !value;
	}
	if (error == 0)
		td->td_retval[0] = value;
	return (error);
}

/* pathconf(path, name) */
int
darwin_pathconf(struct thread *td, void *argp)
{
	register_t *a = argp;

	return (darwin_pathconf_common(td, (const char *)a[0], -1, (int)a[1]));
}

/* fpathconf(fd, name) */
int
darwin_fpathconf(struct thread *td, void *argp)
{
	register_t *a = argp;

	return (darwin_pathconf_common(td, NULL, (int)a[0], (int)a[1]));
}

/* ---- calls taking a Darwin struct timeval ---- */

static int
darwin_timeval2_in(const void *uaddr, struct timeval tv[2])
{
	int error;

	error = darwin_timeval_in(uaddr, &tv[0]);
	if (error == 0)
		error = darwin_timeval_in((const struct darwin_timeval *)uaddr +
		    1, &tv[1]);
	return (error);
}

/* utimes(path, times) */
int
darwin_utimes(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct timeval tv[2];
	int error;

	if (a[1] == 0)
		return (kern_utimesat(td, AT_FDCWD, (const char *)a[0],
		    UIO_USERSPACE, NULL, UIO_SYSSPACE));
	if ((error = darwin_timeval2_in((void *)a[1], tv)) != 0)
		return (error);
	return (kern_utimesat(td, AT_FDCWD, (const char *)a[0], UIO_USERSPACE,
	    tv, UIO_SYSSPACE));
}

/* futimes(fd, times) */
int
darwin_futimes(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct timeval tv[2];
	int error;

	if (a[1] == 0)
		return (kern_futimes(td, (int)a[0], NULL, UIO_SYSSPACE));
	if ((error = darwin_timeval2_in((void *)a[1], tv)) != 0)
		return (error);
	return (kern_futimes(td, (int)a[0], tv, UIO_SYSSPACE));
}

/*
 * select(nd, in, ou, ex, tv), select_nocancel. Darwin's fd_set words are
 * 32 bits and xnu copies howmany(nd, 32) of them; kern_select does the same
 * with abi_nfdbits 32 (as for FreeBSD's 32-bit ABI), so a short set
 * allocated for nd descriptors is never read or written past its end.
 */
int
darwin_select(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct timeval tv, *tvp;
	int error;

	tvp = NULL;
	if (a[4] != 0) {
		if ((error = darwin_timeval_in((void *)a[4], &tv)) != 0)
			return (error);
		tvp = &tv;
	}
	return (kern_select(td, (int)a[0], (fd_set *)a[1], (fd_set *)a[2],
	    (fd_set *)a[3], tvp, 32));
}

/*
 * pselect(nd, in, ou, ex, ts, mask), pselect_nocancel (394, 395). The
 * timespec has FreeBSD's arm64 layout; xnu's timespec_is_valid() bounds are
 * EINVAL (tv_sec 0..INT32_MAX, tv_nsec 0..NSEC_PER_SEC inclusive). The mask
 * is Darwin's 32-bit sigset_t (signals 1-31 share numbers); kern_pselect
 * leaves SIGKILL/SIGSTOP unmasked, as xnu's sigcantmask.
 */
int
darwin_pselect(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct timespec ts;
	struct timeval tv, *tvp;
	sigset_t set, *setp;
	uint32_t dset;
	int error;

	tvp = NULL;
	if (a[4] != 0) {
		if ((error = copyin((void *)a[4], &ts, sizeof(ts))) != 0)
			return (error);
		if (ts.tv_sec < 0 || ts.tv_sec > INT32_MAX || ts.tv_nsec < 0 ||
		    ts.tv_nsec > 1000000000)
			return (EINVAL);
		TIMESPEC_TO_TIMEVAL(&tv, &ts);
		tvp = &tv;
	}
	setp = NULL;
	if (a[5] != 0) {
		if ((error = copyin((void *)a[5], &dset, sizeof(dset))) != 0)
			return (error);
		SIGEMPTYSET(set);
		set.__bits[0] = dset;
		setp = &set;
	}
	return (kern_pselect(td, (int)a[0], (fd_set *)a[1], (fd_set *)a[2],
	    (fd_set *)a[3], tvp, setp, 32));
}

/* ---- statfs64, fstatfs64, getfsstat64 (345-347) ---- */

/* SDK sys/mount.h __DARWIN_STRUCT_STATFS64 (2168 bytes, checked by abiprobe) */
struct darwin_statfs64 {
	uint32_t	f_bsize;
	int32_t		f_iosize;
	uint64_t	f_blocks;
	uint64_t	f_bfree;
	uint64_t	f_bavail;
	uint64_t	f_files;
	uint64_t	f_ffree;
	int32_t		f_fsid[2];
	uint32_t	f_owner;
	uint32_t	f_type;
	uint32_t	f_flags;
	uint32_t	f_fssubtype;
	char		f_fstypename[16];	/* MFSTYPENAMELEN */
	char		f_mntonname[1024];	/* MAXPATHLEN */
	char		f_mntfromname[1024];
	uint32_t	f_flags_ext;
	uint32_t	f_reserved[7];
};
CTASSERT(sizeof(struct darwin_statfs64) == 2168);
CTASSERT(offsetof(struct darwin_statfs64, f_mntfromname) == 1112);

/* Darwin MNT_* bits that differ from FreeBSD's (SDK sys/mount.h) */
#define	D_MNT_AUTOMOUNTED	0x00400000
#define	D_MNT_JOURNALED		0x00800000

/*
 * Mount flags: the bits with the same name and value on both are kept;
 * AUTOMOUNTED moves; FreeBSD's journaling (SU+J, gjournal) reads as
 * Darwin's JOURNALED (my choice). Every other bit has a different meaning
 * on Darwin at the same position (MNT_NFS4ACLS is Darwin's NODEV, SUIDDIR
 * its DONTBROWSE, ...) and is dropped. FreeBSD has no MNT_NODEV, so it is
 * never set (my choice, not inferred).
 */
static uint32_t
darwin_mntflags(uint64_t f)
{
	uint32_t r;

	r = f & (MNT_RDONLY | MNT_SYNCHRONOUS | MNT_NOEXEC | MNT_NOSUID |
	    MNT_UNION | MNT_ASYNC | MNT_EXPORTED | MNT_LOCAL | MNT_QUOTA |
	    MNT_ROOTFS | MNT_MULTILABEL | MNT_NOATIME);
	if (f & MNT_AUTOMOUNTED)
		r |= D_MNT_AUTOMOUNTED;
	if (f & (MNT_SUJ | MNT_GJOURNAL))
		r |= D_MNT_JOURNALED;
	return (r);
}

static void
darwin_statfs_conv(const struct statfs *sf, struct darwin_statfs64 *ds)
{

	memset(ds, 0, sizeof(*ds));
	ds->f_bsize = MIN(sf->f_bsize, UINT32_MAX);
	ds->f_iosize = MIN(sf->f_iosize, INT32_MAX);
	ds->f_blocks = sf->f_blocks;
	ds->f_bfree = sf->f_bfree;
	/* FreeBSD's can go negative into the root reserve; Darwin's can't. */
	ds->f_bavail = sf->f_bavail < 0 ? 0 : sf->f_bavail;
	ds->f_files = sf->f_files;
	ds->f_ffree = sf->f_ffree < 0 ? 0 : sf->f_ffree;
	ds->f_fsid[0] = sf->f_fsid.val[0];
	ds->f_fsid[1] = sf->f_fsid.val[1];
	ds->f_owner = sf->f_owner;
	/* FreeBSD's type number and name (ufs, zfs, ...), not Apple's (my choice). */
	ds->f_type = sf->f_type;
	ds->f_flags = darwin_mntflags(sf->f_flags);
	strlcpy(ds->f_fstypename, sf->f_fstypename, sizeof(ds->f_fstypename));
	strlcpy(ds->f_mntonname, darwin_path_view(sf->f_mntonname),
	    sizeof(ds->f_mntonname));
	strlcpy(ds->f_mntfromname, sf->f_mntfromname,
	    sizeof(ds->f_mntfromname));
}

static int
darwin_statfs_out(const struct statfs *sf, void *uaddr)
{
	struct darwin_statfs64 *ds;
	int error;

	ds = malloc(sizeof(*ds), M_TEMP, M_WAITOK);
	darwin_statfs_conv(sf, ds);
	error = copyout(ds, uaddr, sizeof(*ds));
	free(ds, M_TEMP);
	return (error);
}

/* statfs64(path, buf) */
int
darwin_statfs64(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct statfs *sf;
	int error;

	sf = malloc(sizeof(*sf), M_STATFS, M_WAITOK);
	error = kern_statfs(td, (const char *)a[0], UIO_USERSPACE, sf);
	if (error == 0)
		error = darwin_statfs_out(sf, (void *)a[1]);
	free(sf, M_STATFS);
	return (error);
}

/* fstatfs64(fd, buf) */
int
darwin_fstatfs64(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct statfs *sf;
	int error;

	sf = malloc(sizeof(*sf), M_STATFS, M_WAITOK);
	error = kern_fstatfs(td, (int)a[0], sf);
	if (error == 0)
		error = darwin_statfs_out(sf, (void *)a[1]);
	free(sf, M_STATFS);
	return (error);
}

/*
 * getfsstat64(buf, bufsize, flags): the number of mounts with buf NULL,
 * else as many as fit, returning the count. Darwin's MNT_WAIT (1) and
 * MNT_NOWAIT (2) are FreeBSD's; MNT_DWAIT (4) is taken as MNT_WAIT (my
 * choice).
 */
int
darwin_getfsstat64(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct darwin_statfs64 *ds;
	struct statfs *buf, *sp;
	size_t count, i, max;
	int error, mode;

	mode = (int)a[2] == 4 ? MNT_WAIT : (int)a[2];
	max = a[0] == 0 ? 0 : (size_t)a[1] / sizeof(struct darwin_statfs64);
	buf = NULL;
	error = kern_getfsstat(td, &buf, max * sizeof(struct statfs), &count,
	    UIO_SYSSPACE, mode);
	if (error == 0 && buf != NULL) {
		ds = malloc(sizeof(*ds), M_TEMP, M_WAITOK);
		for (i = 0, sp = buf; i < count && error == 0; i++, sp++) {
			darwin_statfs_conv(sp, ds);
			error = copyout(ds, (struct darwin_statfs64 *)a[0] + i,
			    sizeof(*ds));
		}
		free(ds, M_TEMP);
	}
	free(buf, M_STATFS);
	if (error == 0)
		td->td_retval[0] = count;
	return (error);
}

/* ---- getdirentries64 (344) ---- */

/* xnu bsd/sys/dirent.h (PRIVATE) */
#define	D_GETDIRENTRIES64_EXTENDED_BUFSIZE	1024
#define	D_GETDIRENTRIES64_EOF			0x1
/* xnu vfs_syscalls.c: sizeof(struct direntry) is 1048, d_name at 21 */
#define	D_DIRENT64_LEN(namlen)	(((namlen) + 32) & ~7)
#define	D_DIRENT64_NAMEOFF	21
#define	D_GETDIRENTRIES_MAXBUF	(64 * 1024)	/* per call (my choice) */

/*
 * getdirentries64(fd, buf, bufsize, *position), as xnu's: *position gets
 * the directory offset before the read, and a buffer of 1024 bytes or more
 * gives up its last 4 bytes to a flags word (EOF). Records are struct
 * direntry: d_ino u64, d_seekoff u64 (0, as xnu's conversion for
 * filesystems without extended readdir), d_reclen u16, d_namlen u16,
 * d_type u8, d_name, padded to 8. That length equals FreeBSD's
 * GENERIC_DIRSIZ, so a converted record never outgrows its source. EOF is
 * reported only by a read that returns nothing (FreeBSD has no eof flag
 * here); Libc then asks once more, which is all the flag saves.
 */
int
darwin_getdirentries64(struct thread *td, void *argp)
{
	register_t *a = argp;
	char *kbuf, *obuf, *p, *o, *end;
	struct dirent *dp;
	size_t bufsize, len;
	ssize_t resid;
	off_t base;
	uint32_t flags;
	uint16_t v16;
	uint64_t v64;
	int error;

	bufsize = (size_t)a[2];
	if (bufsize >= D_GETDIRENTRIES64_EXTENDED_BUFSIZE)
		bufsize -= sizeof(flags);
	bufsize = MIN(bufsize, D_GETDIRENTRIES_MAXBUF);
	kbuf = malloc(bufsize, M_TEMP, M_WAITOK);
	obuf = malloc(bufsize, M_TEMP, M_WAITOK | M_ZERO);
	error = kern_getdirentries(td, (int)a[0], kbuf, bufsize, &base, &resid,
	    UIO_SYSSPACE);
	if (error != 0)
		goto out;
	end = kbuf + (bufsize - resid);
	for (p = kbuf, o = obuf; p < end; p += dp->d_reclen) {
		dp = (struct dirent *)p;
		len = D_DIRENT64_LEN(dp->d_namlen);
		if (p + offsetof(struct dirent, d_name) > end ||
		    dp->d_reclen == 0 || p + dp->d_reclen > end ||
		    o + len > obuf + bufsize) {
			error = EIO;		/* as xnu's "Bad dirent" */
			goto out;
		}
		v64 = dp->d_fileno;
		memcpy(o, &v64, 8);			/* d_ino */
		/* d_seekoff at 8 stays 0 */
		v16 = len;
		memcpy(o + 16, &v16, 2);		/* d_reclen */
		v16 = dp->d_namlen;
		memcpy(o + 18, &v16, 2);		/* d_namlen */
		o[20] = dp->d_type;			/* DT_* are the same */
		memcpy(o + D_DIRENT64_NAMEOFF, dp->d_name, dp->d_namlen);
		o += len;
	}
	len = o - obuf;
	error = copyout(obuf, (void *)a[1], len);
	if (error == 0)
		error = copyout(&base, (void *)a[3], sizeof(base));
	if (error == 0 && (size_t)a[2] >= D_GETDIRENTRIES64_EXTENDED_BUFSIZE) {
		flags = len == 0 ? D_GETDIRENTRIES64_EOF : 0;
		error = copyout(&flags, (char *)a[1] + (size_t)a[2] -
		    sizeof(flags), sizeof(flags));
	}
	if (error == 0)
		td->td_retval[0] = len;
out:
	free(obuf, M_TEMP);
	free(kbuf, M_TEMP);
	return (error);
}

/* ---- Mach VM traps (-10, -12, -14), on the caller's own task ---- */

#define	D_VM_FLAGS_ANYWHERE	0x0001
#define	D_VM_FLAGS_OVERWRITE	0x4000
#define	D_KERN_SUCCESS		0
#define	D_KERN_INVALID_ADDRESS	1
#define	D_KERN_NO_SPACE		3
#define	D_KERN_INVALID_ARGUMENT	4

/*
 * Anonymous memory in the caller's address space, as mach_vm_allocate and
 * mach_vm_map (without a memory object) make it: *addr is the hint or the
 * fixed address, mask the alignment - 1, flags Mach's VM_FLAGS_*.
 */
static int
darwin_vm_alloc_anon(struct thread *td, uint64_t *addr, vm_size_t size,
    uint64_t mask, int flags, vm_prot_t prot)
{
	struct vmspace *vms = td->td_proc->p_vmspace;
	vm_map_t map = &vms->vm_map;
	int findspace, rv;

	size = round_page(size);
	if (size == 0)
		return (D_KERN_SUCCESS);
	if (flags & D_VM_FLAGS_ANYWHERE) {
		findspace = VMFS_OPTIMAL_SPACE;
		if (mask > PAGE_MASK)
			findspace = VMFS_ALIGNED_SPACE(flsll(mask));
		*addr = round_page((vm_offset_t)vms->vm_daddr +
		    lim_max(td, RLIMIT_DATA));
		rv = vm_map_find(map, NULL, 0, (vm_offset_t *)addr, size, 0,
		    findspace, prot, VM_PROT_ALL, 0);
	} else {
		if ((*addr & PAGE_MASK) != 0 || (*addr & mask) != 0)
			return (D_KERN_INVALID_ARGUMENT);
		if (flags & D_VM_FLAGS_OVERWRITE)
			(void)vm_map_remove(map, *addr, *addr + size);
		rv = vm_map_fixed(map, NULL, 0, *addr, size, prot, VM_PROT_ALL,
		    MAP_CHECK_EXCL);
	}
	return (rv == KERN_SUCCESS ? D_KERN_SUCCESS : D_KERN_NO_SPACE);
}

/* _kernelrpc_mach_vm_allocate_trap(target, *addr, size, flags) */
int
darwin_mach_vm_allocate(struct thread *td, void *argp)
{
	register_t *a = argp;
	uint64_t addr;
	int kr;

	if (copyin((void *)a[1], &addr, sizeof(addr)) != 0) {
		td->td_retval[0] = D_KERN_INVALID_ADDRESS;
		return (0);
	}
	kr = darwin_vm_alloc_anon(td, &addr, (vm_size_t)a[2], 0, (int)a[3],
	    VM_PROT_READ | VM_PROT_WRITE);
	if (kr == D_KERN_SUCCESS &&
	    copyout(&addr, (void *)a[1], sizeof(addr)) != 0)
		kr = D_KERN_INVALID_ADDRESS;
	td->td_retval[0] = kr;
	return (0);
}

/* _kernelrpc_mach_vm_map_trap(target, *addr, size, mask, flags, cur_protection) */
int
darwin_mach_vm_map(struct thread *td, void *argp)
{
	register_t *a = argp;
	uint64_t addr;
	int kr;

	if (copyin((void *)a[1], &addr, sizeof(addr)) != 0) {
		td->td_retval[0] = D_KERN_INVALID_ADDRESS;
		return (0);
	}
	kr = darwin_vm_alloc_anon(td, &addr, (vm_size_t)a[2], (uint64_t)a[3],
	    (int)a[4], (vm_prot_t)a[5] & VM_PROT_ALL);
	if (kr == D_KERN_SUCCESS &&
	    copyout(&addr, (void *)a[1], sizeof(addr)) != 0)
		kr = D_KERN_INVALID_ADDRESS;
	td->td_retval[0] = kr;
	return (0);
}

/* _kernelrpc_mach_vm_deallocate_trap(target, addr, size) */
int
darwin_mach_vm_deallocate(struct thread *td, void *argp)
{
	register_t *a = argp;
	vm_offset_t start = trunc_page((vm_offset_t)a[1]);
	vm_offset_t end = round_page((vm_offset_t)a[1] + (vm_size_t)a[2]);

	if (end > start)
		(void)vm_map_remove(&td->td_proc->p_vmspace->vm_map, start,
		    end);
	td->td_retval[0] = D_KERN_SUCCESS;
	return (0);
}

/* _kernelrpc_mach_vm_protect_trap(target, addr, size, set_maximum, prot) */
int
darwin_mach_vm_protect(struct thread *td, void *argp)
{
	register_t *a = argp;
	vm_offset_t start = trunc_page((vm_offset_t)a[1]);
	vm_offset_t end = round_page((vm_offset_t)a[1] + (vm_size_t)a[2]);
	vm_prot_t prot = (vm_prot_t)a[4] & VM_PROT_ALL;

	if (end <= start) {
		td->td_retval[0] = D_KERN_SUCCESS;
		return (0);
	}
	/* FreeBSD's vm_map uses the same KERN_* values as Mach. */
	td->td_retval[0] = vm_map_protect(&td->td_proc->p_vmspace->vm_map,
	    start, end, prot, prot, a[3] ? VM_MAP_PROTECT_SET_MAXPROT :
	    VM_MAP_PROTECT_SET_PROT);
	return (0);
}
