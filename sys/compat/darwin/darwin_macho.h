/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Mach-O file format: the parts the kernel loader reads. Layouts follow the
 * published Mach-O format (as used by macOS 11+ on arm64); written here from
 * the format, not copied from Apple's headers.
 */

#ifndef _COMPAT_DARWIN_MACHO_H_
#define	_COMPAT_DARWIN_MACHO_H_

#include <sys/types.h>

/* Universal ("fat") files: big-endian header, then fat_arch[nfat_arch]. */
#define	MACHO_FAT_MAGIC		0xcafebabe
#define	MACHO_FAT_MAGIC_64	0xcafebabf

struct macho_fat_header {
	uint32_t	magic;
	uint32_t	nfat_arch;
};

struct macho_fat_arch {
	uint32_t	cputype;
	uint32_t	cpusubtype;
	uint32_t	offset;
	uint32_t	size;
	uint32_t	align;		/* log2 */
};

struct macho_fat_arch_64 {
	uint32_t	cputype;
	uint32_t	cpusubtype;
	uint64_t	offset;
	uint64_t	size;
	uint32_t	align;
	uint32_t	reserved;
};

#define	MACHO_MH_MAGIC_64	0xfeedfacf

#define	MACHO_CPU_ARCH_ABI64	0x01000000
#define	MACHO_CPU_TYPE_ARM	12
#define	MACHO_CPU_TYPE_ARM64	(MACHO_CPU_TYPE_ARM | MACHO_CPU_ARCH_ABI64)
#define	MACHO_CPU_SUBTYPE_MASK	0x00ffffff
#define	MACHO_CPU_SUBTYPE_ARM64E 2

struct macho_header_64 {
	uint32_t	magic;
	uint32_t	cputype;
	uint32_t	cpusubtype;
	uint32_t	filetype;
	uint32_t	ncmds;
	uint32_t	sizeofcmds;
	uint32_t	flags;
	uint32_t	reserved;
};

#define	MACHO_MH_EXECUTE	0x2
#define	MACHO_MH_DYLINKER	0x7

#define	MACHO_MH_PIE		0x00200000

struct macho_load_command {
	uint32_t	cmd;
	uint32_t	cmdsize;
};

#define	MACHO_LC_REQ_DYLD	0x80000000
#define	MACHO_LC_UNIXTHREAD	0x5
#define	MACHO_LC_LOAD_DYLINKER	0xe
#define	MACHO_LC_SEGMENT_64	0x19
#define	MACHO_LC_CODE_SIGNATURE	0x1d
#define	MACHO_LC_MAIN		(0x28 | MACHO_LC_REQ_DYLD)

/* LC_CODE_SIGNATURE: where in the file (slice) the signature is. */
struct macho_linkedit_data_command {
	uint32_t	cmd;
	uint32_t	cmdsize;
	uint32_t	dataoff;
	uint32_t	datasize;
};

/* vm_prot_t bits in segment commands. */
#define	MACHO_VM_PROT_READ	0x1
#define	MACHO_VM_PROT_WRITE	0x2
#define	MACHO_VM_PROT_EXECUTE	0x4

struct macho_segment_command_64 {
	uint32_t	cmd;
	uint32_t	cmdsize;
	char		segname[16];
	uint64_t	vmaddr;
	uint64_t	vmsize;
	uint64_t	fileoff;
	uint64_t	filesize;
	int32_t		maxprot;
	int32_t		initprot;
	uint32_t	nsects;
	uint32_t	flags;
};

struct macho_entry_point_command {
	uint32_t	cmd;
	uint32_t	cmdsize;
	uint64_t	entryoff;	/* file offset of main() */
	uint64_t	stacksize;
};

struct macho_dylinker_command {
	uint32_t	cmd;
	uint32_t	cmdsize;
	uint32_t	name_offset;	/* from the start of this command */
};

/* LC_UNIXTHREAD: flavor, count (in uint32s), then the state. */
#define	MACHO_ARM_THREAD_STATE64	6
#define	MACHO_ARM_THREAD_STATE64_COUNT	68

struct macho_arm_thread_state64 {
	uint64_t	x[29];
	uint64_t	fp;
	uint64_t	lr;
	uint64_t	sp;
	uint64_t	pc;
	uint32_t	cpsr;
	uint32_t	flags;
};

#endif /* !_COMPAT_DARWIN_MACHO_H_ */
