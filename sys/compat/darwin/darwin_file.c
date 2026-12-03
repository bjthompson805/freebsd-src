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
#include <sys/fcntl.h>
#include <sys/file.h>
#include <sys/filedesc.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/mman.h>
#include <sys/mutex.h>
#include <sys/proc.h>
#include <sys/random.h>
#include <sys/resourcevar.h>
#include <sys/stat.h>
#include <sys/syscallsubr.h>
#include <sys/sysent.h>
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

/* csops(pid, ops, useraddr, usersize): report an unsigned, valid process. */
#define	D_CS_OPS_STATUS		0
int
darwin_csops(struct thread *td, void *argp)
{
	register_t *a = argp;
	uint32_t flags = 0;

	switch ((int)a[1]) {
	case D_CS_OPS_STATUS:
		if ((size_t)a[3] < sizeof(flags))
			return (ERANGE);
		return (copyout(&flags, (void *)a[2], sizeof(flags)));
	default:
		return (EINVAL);
	}
}

/* csrctl(op, buffer, size): no System Integrity Protection to consult. */
int
darwin_csrctl(struct thread *td __unused, void *args __unused)
{

	return (EPERM);
}

/*
 * getattrlist(path, alist, buf, size, options): not supported yet. ENOTSUP is
 * what Libc's realpath() expects for that, and it falls back to lstat().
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

/* fsgetpath(buf, bufsize, fsid, objid): not supported (no lookup by fsid). */
int
darwin_fsgetpath(struct thread *td __unused, void *args __unused)
{

	return (ENOTSUP);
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
