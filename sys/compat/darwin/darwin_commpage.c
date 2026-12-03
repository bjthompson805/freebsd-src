/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Darwin's arm64 commpage: one read-only page at 0xFFFFFC000 in every Darwin
 * process, which libsystem_kernel, libplatform and libpthread read for the
 * CPU count and features, page sizes and the user timebase. Field offsets as
 * in xnu's osfmk/arm/cpu_capabilities.h (commpage format version 3).
 *
 * Only static fields are filled. The time-of-day and approximate-time areas
 * stay zero, so libc takes its system-call paths for those; the user timebase
 * is on, so mach_absolute_time() reads CNTVCT_EL0 directly (offset 0).
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/rwlock.h>
#include <sys/smp.h>

#include <vm/vm.h>
#include <vm/vm_param.h>
#include <vm/pmap.h>
#include <vm/vm_extern.h>
#include <vm/vm_kern.h>
#include <vm/vm_map.h>
#include <vm/vm_object.h>
#include <vm/vm_page.h>
#include <vm/vm_pager.h>

#include <machine/armreg.h>
#include <machine/cpu.h>
#include <machine/cpufunc.h>

#include <compat/darwin/darwin.h>

#define	CP_SIGNATURE		0x000	/* "commpage 64-bit" */
#define	CP_CPU_CAPABILITIES64	0x010	/* uint64_t */
#define	CP_VERSION		0x01E	/* uint16_t */
#define	CP_CPU_CAPABILITIES	0x020	/* uint32_t */
#define	CP_NCPUS		0x022	/* uint8_t */
#define	CP_USER_PAGE_SHIFT_32	0x024	/* uint8_t */
#define	CP_USER_PAGE_SHIFT_64	0x025	/* uint8_t */
#define	CP_CACHE_LINESIZE	0x026	/* uint16_t */
#define	CP_ACTIVE_CPUS		0x034	/* uint8_t */
#define	CP_PHYSICAL_CPUS	0x035	/* uint8_t */
#define	CP_LOGICAL_CPUS		0x036	/* uint8_t */
#define	CP_KERNEL_PAGE_SHIFT	0x037	/* uint8_t */
#define	CP_MEMORY_SIZE		0x038	/* uint64_t */
#define	CP_TIMEBASE_OFFSET	0x088	/* uint64_t */
#define	CP_USER_TIMEBASE	0x090	/* uint8_t */
#define	CP_CONT_HWCLOCK		0x091	/* uint8_t */

#define	CP_VERSION_3		3
#define	USER_TIMEBASE_SPEC	1

/* xnu's cpu_capabilities.h bits */
#define	kHasNeonFP16		0x00000008
#define	kCache32		0x00000010
#define	kCache64		0x00000020
#define	kCache128		0x00000040
#define	kFastThreadLocalStorage	0x00000080
#define	kHasNeon		0x00000100
#define	kHasNeonHPFP		0x00000200
#define	kHasVfp			0x00000400
#define	kHasEvent		0x00001000
#define	kHasFMA			0x00002000
#define	kHasARMv82FHM		0x00004000
#define	kUP			0x00008000
#define	kNumCPUsShift		16
#define	kHasARMv8Crypto		0x01000000
#define	kHasARMv81Atomics	0x02000000
#define	kHasARMv8Crc32		0x04000000
#define	kHasARMv82SHA512	0x80000000
#define	kHasARMv82SHA3		0x0000000100000000ULL

static vm_object_t darwin_commpage_obj;
static char *darwin_commpage_kva;

static uint64_t
darwin_cpu_capabilities(void)
{
	uint64_t bits = 0, isar0 = 0;
	int cpus = mp_ncpus;

	switch (dcache_line_size) {
	case 128: bits |= kCache128; break;
	case 64: bits |= kCache64; break;
	case 32: bits |= kCache32; break;
	}
	if (cpus == 1)
		bits |= kUP;
	bits |= (uint64_t)MIN(cpus, 255) << kNumCPUsShift;
	bits |= kFastThreadLocalStorage | kHasVfp | kHasNeon | kHasNeonHPFP |
	    kHasNeonFP16 | kHasFMA | kHasEvent;

	get_kernel_reg(ID_AA64ISAR0_EL1, &isar0);
	if ((isar0 & ID_AA64ISAR0_AES_MASK) != 0)
		bits |= kHasARMv8Crypto;
	if ((isar0 & ID_AA64ISAR0_Atomic_MASK) >= ID_AA64ISAR0_Atomic_IMPL)
		bits |= kHasARMv81Atomics;
	if ((isar0 & ID_AA64ISAR0_CRC32_MASK) >= ID_AA64ISAR0_CRC32_BASE)
		bits |= kHasARMv8Crc32;
	if (((isar0 >> ID_AA64ISAR0_FHM_SHIFT) & 0xf) >= 1)
		bits |= kHasARMv82FHM;
	if ((isar0 & ID_AA64ISAR0_SHA2_MASK) >= ID_AA64ISAR0_SHA2_512)
		bits |= kHasARMv82SHA512;
	if (((isar0 >> ID_AA64ISAR0_SHA3_SHIFT) & 0xf) >= 1)
		bits |= kHasARMv82SHA3;
	return (bits);
}

#define	CP8(off, v)	(*(uint8_t *)(darwin_commpage_kva + (off)) = (v))
#define	CP16(off, v)	(*(uint16_t *)(darwin_commpage_kva + (off)) = (v))
#define	CP32(off, v)	(*(uint32_t *)(darwin_commpage_kva + (off)) = (v))
#define	CP64(off, v)	(*(uint64_t *)(darwin_commpage_kva + (off)) = (v))

static void
darwin_commpage_fill(void)
{
	static const char sig[] = "commpage 64-bit";
	uint64_t caps = darwin_cpu_capabilities();
	int cpus = MIN(mp_ncpus, 255);

	memcpy(darwin_commpage_kva + CP_SIGNATURE, sig, sizeof(sig));
	CP64(CP_CPU_CAPABILITIES64, caps);
	CP16(CP_VERSION, CP_VERSION_3);
	CP32(CP_CPU_CAPABILITIES, (uint32_t)caps);
	CP8(CP_NCPUS, cpus);
	/* Darwin processes here have FreeBSD's pages. */
	CP8(CP_USER_PAGE_SHIFT_32, PAGE_SHIFT);
	CP8(CP_USER_PAGE_SHIFT_64, PAGE_SHIFT);
	CP16(CP_CACHE_LINESIZE, dcache_line_size);
	CP8(CP_ACTIVE_CPUS, cpus);
	CP8(CP_PHYSICAL_CPUS, cpus);
	CP8(CP_LOGICAL_CPUS, cpus);
	CP8(CP_KERNEL_PAGE_SHIFT, PAGE_SHIFT);
	CP64(CP_MEMORY_SIZE, ptoa((uint64_t)physmem));
	/* mach_absolute_time() = CNTVCT_EL0 + 0, read in userland. */
	CP64(CP_TIMEBASE_OFFSET, 0);
	CP8(CP_USER_TIMEBASE, USER_TIMEBASE_SPEC);
	CP8(CP_CONT_HWCLOCK, 0);
}

int
darwin_commpage_init(void)
{
	vm_page_t m;
	vm_offset_t addr;

	darwin_commpage_obj = vm_pager_allocate(OBJT_PHYS, 0, PAGE_SIZE,
	    VM_PROT_DEFAULT, 0, NULL);
	VM_OBJECT_WLOCK(darwin_commpage_obj);
	m = vm_page_grab(darwin_commpage_obj, 0, VM_ALLOC_ZERO);
	VM_OBJECT_WUNLOCK(darwin_commpage_obj);
	vm_page_valid(m);
	vm_page_xunbusy(m);
	addr = kva_alloc(PAGE_SIZE);
	pmap_qenter(addr, &m, 1);
	darwin_commpage_kva = (char *)addr;
	darwin_commpage_fill();
	return (0);
}

void
darwin_commpage_fini(void)
{

	if (darwin_commpage_kva != NULL) {
		pmap_qremove((vm_offset_t)darwin_commpage_kva, 1);
		kva_free((vm_offset_t)darwin_commpage_kva, PAGE_SIZE);
		darwin_commpage_kva = NULL;
	}
	if (darwin_commpage_obj != NULL) {
		vm_object_deallocate(darwin_commpage_obj);
		darwin_commpage_obj = NULL;
	}
}

/* Maps the commpage read-only into a new Darwin address space. */
int
darwin_commpage_map(vm_map_t map)
{
	int rv;

	vm_object_reference(darwin_commpage_obj);
	rv = vm_map_fixed(map, darwin_commpage_obj, 0, DARWIN_COMMPAGE,
	    PAGE_SIZE, VM_PROT_READ, VM_PROT_READ,
	    MAP_INHERIT_SHARE | MAP_ACC_NO_CHARGE);
	if (rv != KERN_SUCCESS) {
		vm_object_deallocate(darwin_commpage_obj);
		return (vm_mmap_to_errno(rv));
	}
	return (0);
}
