/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Darwin (macOS) binary compatibility: shared declarations of darwin.ko.
 */

#ifndef _COMPAT_DARWIN_DARWIN_H_
#define	_COMPAT_DARWIN_DARWIN_H_

/*
 * One syscall table. Darwin puts BSD calls at x16 >= 0 and Mach traps at
 * x16 < 0; trap -n lives at DARWIN_MACH_BASE + n.
 */
#define	DARWIN_SYS_MAXSYSCALL	560
#define	DARWIN_MACH_MAXTRAP	128
#define	DARWIN_MACH_BASE	DARWIN_SYS_MAXSYSCALL
#define	DARWIN_SYS_SIZE		(DARWIN_MACH_BASE + DARWIN_MACH_MAXTRAP)

/* Every 64-bit Darwin process has a 4 GiB __PAGEZERO. */
#define	DARWIN_MINUSER		0x100000000UL

extern struct sysentvec darwin_sysvec;
extern int darwin_debug;
extern int darwin_nodyld;

int	darwin_sysvec_init(void);
void	darwin_sysvec_fini(void);

#define	DARWIN_DPRINTF(...) do {					\
	if (darwin_debug)						\
		printf("darwin: " __VA_ARGS__);				\
} while (0)

#endif /* !_COMPAT_DARWIN_DARWIN_H_ */
