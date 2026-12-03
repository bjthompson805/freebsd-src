/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Darwin (macOS) binary compatibility: shared declarations of darwin.ko.
 */

#ifndef _COMPAT_DARWIN_DARWIN_H_
#define	_COMPAT_DARWIN_DARWIN_H_

/*
 * One syscall table. Darwin puts BSD calls at x16 >= 0 and Mach traps at
 * x16 < 0; trap -n lives at DARWIN_MACH_BASE + n. Platform calls (x16 =
 * 0x80000000, operation in x3) have the last slot.
 */
#define	DARWIN_SYS_MAXSYSCALL	560
#define	DARWIN_MACH_MAXTRAP	128
#define	DARWIN_MACH_BASE	DARWIN_SYS_MAXSYSCALL
#define	DARWIN_SYS_PLATFORM	(DARWIN_MACH_BASE + DARWIN_MACH_MAXTRAP)
#define	DARWIN_SYS_SIZE		(DARWIN_SYS_PLATFORM + 1)
#define	DARWIN_PLATFORM_TRAP_NO	0x80000000UL

/* Every 64-bit Darwin process has a 4 GiB __PAGEZERO. */
#define	DARWIN_MINUSER		0x100000000UL

/* _COMM_PAGE64_BASE_ADDRESS on arm64 */
#define	DARWIN_COMMPAGE		0x0000000FFFFFC000UL

struct image_params;
struct proc;
struct thread;
struct vm_map;

extern struct sysentvec darwin_sysvec;
extern int darwin_debug;
extern int darwin_nodyld;
extern char darwin_emul_path[];

int	darwin_sysvec_init(void);
void	darwin_sysvec_fini(void);

/* darwin_file.c */
int	darwin_open(struct thread *, void *);
int	darwin_openat(struct thread *, void *);
int	darwin_stat64(struct thread *, void *);
int	darwin_lstat64(struct thread *, void *);
int	darwin_fstat64(struct thread *, void *);
int	darwin_fstatat64(struct thread *, void *);
int	darwin_mmap(struct thread *, void *);
int	darwin_madvise(struct thread *, void *);
int	darwin_fcntl(struct thread *, void *);
int	darwin_gettimeofday(struct thread *, void *);
int	darwin_getrlimit(struct thread *, void *);
int	darwin_setrlimit(struct thread *, void *);
int	darwin_getentropy(struct thread *, void *);
int	darwin_csops(struct thread *, void *);
int	darwin_csrctl(struct thread *, void *);
int	darwin_fsgetpath(struct thread *, void *);
int	darwin_getattrlist(struct thread *, void *);
int	darwin_mremap_encrypted(struct thread *, void *);

/* darwin_pthread.c */
void	darwin_pthread_init(void);
void	darwin_pthread_fini(void);
void	darwin_pdata_exec(struct proc *p);
int	darwin_bsdthread_register(struct thread *, void *);
int	darwin_bsdthread_ctl(struct thread *, void *);
int	darwin_sigaction(struct thread *, void *);
int	darwin_semwait_signal(struct thread *, void *);

/*
 * From mach.ko (compat/mach/mach_semaphore.c), which darwin.ko depends on.
 * The flags must match its SEMA_WAIT_*.
 */
#define	DARWIN_SEMA_WAIT_SIGNAL	0x1
#define	DARWIN_SEMA_WAIT_TIMED	0x2
int	semaphore_wait_names(uint32_t wait_name, uint32_t signal_name,
	    int flags, unsigned int sec, int nsec);
int	sys_semaphore_signal_trap(struct thread *, void *);
int	sys_semaphore_signal_all_trap(struct thread *, void *);
int	sys_semaphore_signal_thread_trap(struct thread *, void *);
int	sys_semaphore_wait_trap(struct thread *, void *);
int	sys_semaphore_wait_signal_trap(struct thread *, void *);
int	sys_semaphore_timedwait_trap(struct thread *, void *);
int	sys_semaphore_timedwait_signal_trap(struct thread *, void *);

/* darwin_proc.c */
const char *darwin_path_view(const char *path);
int	darwin_sigprocmask(struct thread *, void *);
int	darwin_abort_with_payload(struct thread *, void *);
int	darwin_terminate_with_payload(struct thread *, void *);
int	darwin_proc_info(struct thread *, void *);
int	darwin_sysctl(struct thread *, void *);
int	darwin_mach_vm_allocate(struct thread *, void *);
int	darwin_mach_vm_deallocate(struct thread *, void *);
int	darwin_mach_vm_map(struct thread *, void *);
int	darwin_mach_vm_protect(struct thread *, void *);

int	darwin_commpage_init(void);
void	darwin_commpage_fini(void);
int	darwin_commpage_map(struct vm_map *map);

#define	DARWIN_DPRINTF(...) do {					\
	if (darwin_debug)						\
		printf("darwin: " __VA_ARGS__);				\
} while (0)

#endif /* !_COMPAT_DARWIN_DARWIN_H_ */
