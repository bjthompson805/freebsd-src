/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Mach-O image activator: runs arm64 macOS executables (thin or universal)
 * under darwin_sysvec. Modelled on imgact_aout.c / imgact_elf.c.
 *
 * Stage 2: maps the segments and enters the program. dyld is not loaded yet:
 * a binary with LC_UNIXTHREAD is entered at its pc; one with LC_MAIN only
 * when compat.darwin.nodyld=1, straight at main(argc, argv, envp, apple).
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/endian.h>
#include <sys/exec.h>
#include <sys/imgact.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/proc.h>
#include <sys/sx.h>
#include <sys/sysent.h>
#include <sys/vnode.h>

#include <vm/vm.h>
#include <vm/vm_param.h>
#include <vm/pmap.h>
#include <vm/vm_extern.h>
#include <vm/vm_map.h>
#include <vm/vm_object.h>

#include <compat/darwin/darwin.h>
#include <compat/darwin/darwin_macho.h>

static MALLOC_DEFINE(M_DARWIN, "darwin", "Darwin binary compatibility");

#define	MACHO_MAX_CMDS_SIZE	(1024 * 1024)
#define	MACHO_MAX_SEGMENTS	64

struct macho_image {
	uint64_t	slice_off;
	uint64_t	slice_size;
	struct macho_header_64 mh;
	char		*cmds;
	const struct macho_segment_command_64 *segs[MACHO_MAX_SEGMENTS];
	int		nsegs;
	uint64_t	text_vmaddr;	/* __TEXT: maps the mach_header */
	bool		has_main;
	uint64_t	main_entryoff;
	bool		has_thread;
	uint64_t	thread_pc;
	const char	*dylinker;
};

static int
macho_read(struct image_params *imgp, void *buf, size_t len, off_t off)
{
	ssize_t resid;
	int error;

	error = vn_rdwr(UIO_READ, imgp->vp, buf, len, off, UIO_SYSSPACE,
	    IO_NODELOCKED, curthread->td_ucred, NOCRED, &resid, curthread);
	if (error == 0 && resid != 0)
		error = ENOEXEC;
	return (error);
}

/*
 * A universal file: pick the plain arm64 slice. arm64e (pointer
 * authentication ABI) is not supported.
 */
static int
macho_pick_slice(struct image_params *imgp, struct macho_image *mi)
{
	const struct macho_fat_header *fh;
	uint32_t magic, n, i, cputype, sub;
	bool fat64, saw_arm64e = false;
	size_t esz;

	fh = (const struct macho_fat_header *)imgp->image_header;
	magic = be32toh(fh->magic);
	fat64 = magic == MACHO_FAT_MAGIC_64;
	n = be32toh(fh->nfat_arch);
	/* Java class files share 0xcafebabe; they have a large "nfat_arch". */
	if (n == 0 || n > 32)
		return (-1);
	esz = fat64 ? sizeof(struct macho_fat_arch_64) :
	    sizeof(struct macho_fat_arch);
	if (sizeof(*fh) + n * esz > PAGE_SIZE)
		return (ENOEXEC);
	for (i = 0; i < n; i++) {
		const char *p = imgp->image_header + sizeof(*fh) + i * esz;
		uint64_t off, size;

		if (fat64) {
			const struct macho_fat_arch_64 *fa = (const void *)p;

			cputype = be32toh(fa->cputype);
			sub = be32toh(fa->cpusubtype);
			off = be64toh(fa->offset);
			size = be64toh(fa->size);
		} else {
			const struct macho_fat_arch *fa = (const void *)p;

			cputype = be32toh(fa->cputype);
			sub = be32toh(fa->cpusubtype);
			off = be32toh(fa->offset);
			size = be32toh(fa->size);
		}
		if (cputype != MACHO_CPU_TYPE_ARM64)
			continue;
		if ((sub & MACHO_CPU_SUBTYPE_MASK) == MACHO_CPU_SUBTYPE_ARM64E) {
			saw_arm64e = true;
			continue;
		}
		if (off + size > (uint64_t)imgp->attr->va_size ||
		    (off & PAGE_MASK) != 0)
			return (ENOEXEC);
		mi->slice_off = off;
		mi->slice_size = size;
		return (0);
	}
	uprintf("Mach-O: no arm64 slice%s\n",
	    saw_arm64e ? " (only arm64e, which is not supported)" : "");
	return (ENOEXEC);
}

/* Reads and checks the load commands; records what the loader needs. */
static int
macho_parse(struct image_params *imgp, struct macho_image *mi)
{
	const struct macho_load_command *lc;
	uint32_t off, i;
	int error;

	if (mi->mh.cputype != MACHO_CPU_TYPE_ARM64 ||
	    (mi->mh.cpusubtype & MACHO_CPU_SUBTYPE_MASK) ==
	    MACHO_CPU_SUBTYPE_ARM64E) {
		uprintf("Mach-O: not an arm64 executable\n");
		return (ENOEXEC);
	}
	if (mi->mh.filetype != MACHO_MH_EXECUTE) {
		uprintf("Mach-O: file type %u is not MH_EXECUTE\n",
		    mi->mh.filetype);
		return (ENOEXEC);
	}
	if (mi->mh.sizeofcmds == 0 || mi->mh.sizeofcmds > MACHO_MAX_CMDS_SIZE ||
	    sizeof(mi->mh) + mi->mh.sizeofcmds > mi->slice_size)
		return (ENOEXEC);

	mi->cmds = malloc(mi->mh.sizeofcmds + 1, M_DARWIN, M_WAITOK);
	mi->cmds[mi->mh.sizeofcmds] = '\0';	/* terminates dylinker names */
	error = macho_read(imgp, mi->cmds, mi->mh.sizeofcmds,
	    mi->slice_off + sizeof(mi->mh));
	if (error != 0)
		return (error);

	for (i = 0, off = 0; i < mi->mh.ncmds; i++, off += lc->cmdsize) {
		if (off + sizeof(*lc) > mi->mh.sizeofcmds)
			return (ENOEXEC);
		lc = (const void *)(mi->cmds + off);
		if (lc->cmdsize < sizeof(*lc) || (lc->cmdsize & 7) != 0 ||
		    off + lc->cmdsize > mi->mh.sizeofcmds)
			return (ENOEXEC);

		switch (lc->cmd) {
		case MACHO_LC_SEGMENT_64: {
			const struct macho_segment_command_64 *sc =
			    (const void *)lc;

			if (lc->cmdsize < sizeof(*sc) ||
			    mi->nsegs == MACHO_MAX_SEGMENTS ||
			    sc->filesize > sc->vmsize ||
			    sc->fileoff + sc->filesize > mi->slice_size)
				return (ENOEXEC);
			mi->segs[mi->nsegs++] = sc;
			if (sc->fileoff == 0 && sc->filesize != 0)
				mi->text_vmaddr = sc->vmaddr;
			break;
		}
		case MACHO_LC_MAIN: {
			const struct macho_entry_point_command *ep =
			    (const void *)lc;

			if (lc->cmdsize < sizeof(*ep) || mi->has_main)
				return (ENOEXEC);
			mi->has_main = true;
			mi->main_entryoff = ep->entryoff;
			break;
		}
		case MACHO_LC_UNIXTHREAD: {
			const uint32_t *w = (const uint32_t *)(lc + 1);
			const struct macho_arm_thread_state64 *ts;

			if (lc->cmdsize < sizeof(*lc) + 8 + sizeof(*ts) ||
			    w[0] != MACHO_ARM_THREAD_STATE64 ||
			    w[1] != MACHO_ARM_THREAD_STATE64_COUNT ||
			    mi->has_thread)
				return (ENOEXEC);
			ts = (const void *)(w + 2);
			mi->has_thread = true;
			mi->thread_pc = ts->pc;
			break;
		}
		case MACHO_LC_LOAD_DYLINKER: {
			const struct macho_dylinker_command *dc =
			    (const void *)lc;

			if (lc->cmdsize < sizeof(*dc) ||
			    dc->name_offset >= lc->cmdsize)
				return (ENOEXEC);
			mi->dylinker = (const char *)lc + dc->name_offset;
			break;
		}
		default:
			/* Everything else is dyld's business. */
			break;
		}
	}
	if (mi->nsegs == 0 || (!mi->has_main && !mi->has_thread))
		return (ENOEXEC);
	return (0);
}

static vm_prot_t
macho_prot(int32_t p)
{
	vm_prot_t prot = VM_PROT_NONE;

	if (p & MACHO_VM_PROT_READ)
		prot |= VM_PROT_READ;
	if (p & MACHO_VM_PROT_WRITE)
		prot |= VM_PROT_WRITE;
	if (p & MACHO_VM_PROT_EXECUTE)
		prot |= VM_PROT_EXECUTE;
	return (prot);
}

/*
 * Maps one segment: whole file pages copy-on-write from the vnode; the
 * segment's last partial file page and its zero-fill tail as anonymous
 * memory, so bytes past filesize read as zero.
 */
static int
macho_map_segment(struct image_params *imgp, struct macho_image *mi,
    vm_map_t map, const struct macho_segment_command_64 *sc)
{
	vm_object_t object = imgp->object;
	vm_offset_t start, file_end, end;
	vm_ooffset_t offset;
	vm_prot_t prot;
	size_t part;
	char *buf;
	int rv, error;

	start = sc->vmaddr;
	end = round_page(sc->vmaddr + sc->vmsize);
	file_end = start + trunc_page(sc->filesize);
	offset = mi->slice_off + sc->fileoff;
	prot = macho_prot(sc->initprot);
	if ((start & PAGE_MASK) != 0 || (offset & PAGE_MASK) != 0 ||
	    start < DARWIN_MINUSER || end > VM_MAXUSER_ADDRESS || end < start) {
		uprintf("Mach-O: segment %.16s at %#jx can't be mapped\n",
		    sc->segname, (uintmax_t)start);
		return (ENOEXEC);
	}

	if (file_end > start) {
		vm_object_reference(object);
		rv = vm_map_fixed(map, object, offset, start, file_end - start,
		    prot, VM_PROT_ALL, MAP_COPY_ON_WRITE | MAP_PREFAULT |
		    MAP_CHECK_EXCL | MAP_VN_EXEC);
		if (rv != KERN_SUCCESS) {
			vm_object_deallocate(object);
			return (vm_mmap_to_errno(rv));
		}
		VOP_SET_TEXT_CHECKED(imgp->vp);
	}
	if (end <= file_end)
		return (0);

	rv = vm_map_fixed(map, NULL, 0, file_end, end - file_end,
	    prot | VM_PROT_WRITE, VM_PROT_ALL, MAP_CHECK_EXCL);
	if (rv != KERN_SUCCESS)
		return (vm_mmap_to_errno(rv));
	part = sc->filesize & PAGE_MASK;
	if (part != 0) {
		buf = malloc(PAGE_SIZE, M_DARWIN, M_WAITOK);
		error = macho_read(imgp, buf, part, offset + trunc_page(
		    sc->filesize));
		if (error == 0)
			error = copyout(buf, (void *)file_end, part);
		free(buf, M_DARWIN);
		if (error != 0)
			return (error);
	}
	if ((prot & VM_PROT_WRITE) == 0) {
		rv = vm_map_protect(map, file_end, end, prot, 0,
		    VM_MAP_PROTECT_SET_PROT);
		if (rv != KERN_SUCCESS)
			return (vm_mmap_to_errno(rv));
	}
	return (0);
}

static int
exec_macho_imgact(struct image_params *imgp)
{
	struct macho_image *mi;
	struct vmspace *vmspace;
	vm_map_t map;
	uint32_t magic;
	uint64_t entry, hi;
	int error, i;

	magic = *(const uint32_t *)imgp->image_header;
	if (magic != MACHO_MH_MAGIC_64 &&
	    be32toh(magic) != MACHO_FAT_MAGIC &&
	    be32toh(magic) != MACHO_FAT_MAGIC_64)
		return (-1);

	mi = malloc(sizeof(*mi), M_DARWIN, M_WAITOK | M_ZERO);
	mi->slice_size = imgp->attr->va_size;
	if (magic != MACHO_MH_MAGIC_64) {
		error = macho_pick_slice(imgp, mi);
		if (error != 0)
			goto out;
		error = macho_read(imgp, &mi->mh, sizeof(mi->mh),
		    mi->slice_off);
		if (error != 0)
			goto out;
		if (mi->mh.magic != MACHO_MH_MAGIC_64) {
			error = ENOEXEC;
			goto out;
		}
	} else
		memcpy(&mi->mh, imgp->image_header, sizeof(mi->mh));

	error = macho_parse(imgp, mi);
	if (error != 0)
		goto out;

	if (mi->has_thread) {
		entry = mi->thread_pc;
	} else if (mi->dylinker != NULL && !darwin_nodyld) {
		uprintf("Mach-O: needs %s, which darwin.ko can't load yet "
		    "(testing: sysctl compat.darwin.nodyld=1)\n", mi->dylinker);
		error = ENOEXEC;
		goto out;
	} else {
		entry = mi->text_vmaddr + mi->main_entryoff;
	}
	DARWIN_DPRINTF("exec %s: %d segments, entry %#jx, slice %#jx\n",
	    imgp->execpath != NULL ? imgp->execpath : "?", mi->nsegs,
	    (uintmax_t)entry, (uintmax_t)mi->slice_off);

	/* As in imgact_aout.c: no vnode lock across the vmspace teardown. */
	VOP_UNLOCK(imgp->vp);
	error = exec_new_vmspace(imgp, &darwin_sysvec);
	vn_lock(imgp->vp, LK_SHARED | LK_RETRY);
	if (error != 0)
		goto out;
	imgp->proc->p_sysent = &darwin_sysvec;

	vmspace = imgp->proc->p_vmspace;
	map = &vmspace->vm_map;
	hi = 0;
	for (i = 0; i < mi->nsegs; i++) {
		const struct macho_segment_command_64 *sc = mi->segs[i];

		/* __PAGEZERO: below sv_minuser, so nothing to map. */
		if (sc->vmsize == 0 || (sc->vmaddr < DARWIN_MINUSER &&
		    sc->initprot == 0 && sc->filesize == 0))
			continue;
		error = macho_map_segment(imgp, mi, map, sc);
		if (error != 0)
			goto out;
		hi = MAX(hi, round_page(sc->vmaddr + sc->vmsize));
	}

	/* Darwin has no brk(); the "data" end only feeds procstat. */
	vmspace->vm_taddr = (caddr_t)(uintptr_t)mi->text_vmaddr;
	vmspace->vm_tsize = 0;
	vmspace->vm_daddr = (caddr_t)(uintptr_t)hi;
	vmspace->vm_dsize = 0;

	error = exec_map_stack(imgp);
	if (error != 0)
		goto out;

	imgp->interpreted = 0;
	imgp->entry_addr = entry;
	imgp->reloc_base = 0;		/* dyld not entered: no mach_header push */
out:
	free(mi->cmds, M_DARWIN);
	free(mi, M_DARWIN);
	return (error);
}

static struct execsw macho_execsw = {
	.ex_imgact = exec_macho_imgact,
	.ex_name = "Mach-O"
};

static bool
darwin_procs_running(void)
{
	struct proc *p;
	bool found = false;

	sx_slock(&allproc_lock);
	FOREACH_PROC_IN_SYSTEM(p) {
		if (p->p_sysent == &darwin_sysvec) {
			found = true;
			break;
		}
	}
	sx_sunlock(&allproc_lock);
	return (found);
}

static int
darwin_modevent(module_t mod __unused, int type, void *data __unused)
{
	int error;

	switch (type) {
	case MOD_LOAD:
		error = darwin_sysvec_init();
		if (error == 0)
			error = exec_register(&macho_execsw);
		if (error == 0)
			printf("darwin: Mach-O (arm64) binaries enabled\n");
		return (error);
	case MOD_UNLOAD:
		if (darwin_procs_running())
			return (EBUSY);
		error = exec_unregister(&macho_execsw);
		if (error == 0)
			darwin_sysvec_fini();
		return (error);
	default:
		return (EOPNOTSUPP);
	}
}

static moduledata_t darwin_mod = {
	"darwin",
	darwin_modevent,
	NULL
};
DECLARE_MODULE(darwin, darwin_mod, SI_SUB_EXEC, SI_ORDER_ANY);
MODULE_VERSION(darwin, 1);
