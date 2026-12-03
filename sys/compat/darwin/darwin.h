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

int	darwin_commpage_init(void);
void	darwin_commpage_fini(void);
int	darwin_commpage_map(struct vm_map *map);

#define	DARWIN_DPRINTF(...) do {					\
	if (darwin_debug)						\
		printf("darwin: " __VA_ARGS__);				\
} while (0)

#endif /* !_COMPAT_DARWIN_DARWIN_H_ */
