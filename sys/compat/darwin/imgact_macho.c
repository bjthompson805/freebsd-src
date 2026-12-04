/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Mach-O image activator: runs arm64 macOS executables (thin or universal)
 * under darwin_sysvec. Modelled on imgact_aout.c / imgact_elf.c.
 *
 * The executable's segments are mapped at their addresses, then the dynamic
 * linker it names (LC_LOAD_DYLINKER, /usr/lib/dyld, found in the Darwin root)
 * is mapped after it with a slide and entered at its LC_UNIXTHREAD pc, with
 * the executable's mach_header on top of the stack, as xnu does. Every Darwin
 * process also gets the commpage.
 *
 * Testing without dyld: compat.darwin.nodyld=1 enters LC_MAIN's main() directly.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/endian.h>
#include <sys/exec.h>
#include <sys/fcntl.h>
#include <sys/imgact.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/namei.h>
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
/* Darwin's page size on arm64: images are laid out on 16 KiB boundaries. */
#define	MACHO_SEG_ALIGN		(16 * 1024)

/* One Mach-O file being loaded: the executable or the dynamic linker. */
struct macho_image {
	struct image_params *imgp;	/* vp, object, attr, first page */
	uint64_t	slice_off;
	uint64_t	slice_size;
	uint64_t	slide;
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
	/* LC_CODE_SIGNATURE (darwin_cs.c); cs_size 0: none, or malformed */
	uint32_t	cs_off;
	uint32_t	cs_size;
};

static int
macho_read(struct macho_image *mi, void *buf, size_t len, off_t off)
{
	ssize_t resid;
	int error;

	error = vn_rdwr(UIO_READ, mi->imgp->vp, buf, len, off, UIO_SYSSPACE,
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
macho_pick_slice(struct macho_image *mi)
{
	const struct macho_fat_header *fh;
	uint32_t magic, n, i, cputype, sub;
	bool fat64, saw_arm64e = false;
	size_t esz;

	fh = (const struct macho_fat_header *)mi->imgp->image_header;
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
		const char *p = mi->imgp->image_header + sizeof(*fh) + i * esz;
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
		if (off + size > (uint64_t)mi->imgp->attr->va_size ||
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

/*
 * Reads the header (picking the arm64 slice of a universal file) and the
 * load commands, and records what the loader needs. Returns -1 when the file
 * is not Mach-O at all.
 */
static int
macho_load_headers(struct macho_image *mi, uint32_t filetype)
{
	const struct macho_load_command *lc;
	uint32_t magic, off, i;
	int error;

	mi->slice_size = mi->imgp->attr->va_size;
	magic = *(const uint32_t *)mi->imgp->image_header;
	if (magic == MACHO_MH_MAGIC_64) {
		memcpy(&mi->mh, mi->imgp->image_header, sizeof(mi->mh));
	} else if (be32toh(magic) == MACHO_FAT_MAGIC ||
	    be32toh(magic) == MACHO_FAT_MAGIC_64) {
		error = macho_pick_slice(mi);
		if (error != 0)
			return (error);
		error = macho_read(mi, &mi->mh, sizeof(mi->mh), mi->slice_off);
		if (error != 0)
			return (error);
		if (mi->mh.magic != MACHO_MH_MAGIC_64)
			return (ENOEXEC);
	} else
		return (-1);

	if (mi->mh.cputype != MACHO_CPU_TYPE_ARM64 ||
	    (mi->mh.cpusubtype & MACHO_CPU_SUBTYPE_MASK) ==
	    MACHO_CPU_SUBTYPE_ARM64E) {
		uprintf("Mach-O: not an arm64 image\n");
		return (ENOEXEC);
	}
	if (mi->mh.filetype != filetype) {
		uprintf("Mach-O: file type %u, expected %u\n", mi->mh.filetype,
		    filetype);
		return (ENOEXEC);
	}
	if (mi->mh.sizeofcmds == 0 || mi->mh.sizeofcmds > MACHO_MAX_CMDS_SIZE ||
	    sizeof(mi->mh) + mi->mh.sizeofcmds > mi->slice_size)
		return (ENOEXEC);

	mi->cmds = malloc(mi->mh.sizeofcmds + 1, M_DARWIN, M_WAITOK);
	mi->cmds[mi->mh.sizeofcmds] = '\0';	/* terminates dylinker names */
	error = macho_read(mi, mi->cmds, mi->mh.sizeofcmds,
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
		case MACHO_LC_CODE_SIGNATURE: {
			const struct macho_linkedit_data_command *ld =
			    (const void *)lc;

			/*
			 * xnu's load_code_signature checks; a bad one leaves
			 * the image unsigned (macOS: no global enforcement).
			 * The first one counts (my choice).
			 */
			if (lc->cmdsize == sizeof(*ld) && mi->cs_size == 0 &&
			    (uint64_t)ld->dataoff + ld->datasize <=
			    mi->slice_size) {
				mi->cs_off = ld->dataoff;
				mi->cs_size = ld->datasize;
			}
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

static bool
macho_is_pagezero(const struct macho_segment_command_64 *sc)
{

	return (sc->vmaddr == 0 && sc->filesize == 0 && sc->initprot == 0 &&
	    sc->maxprot == 0);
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
 * Maps one segment at vmaddr + slide: whole file pages copy-on-write from the
 * vnode; the segment's last partial file page and its zero-fill tail as
 * anonymous memory, so bytes past filesize read as zero.
 */
static int
macho_map_segment(struct macho_image *mi, vm_map_t map,
    const struct macho_segment_command_64 *sc)
{
	struct image_params *imgp = mi->imgp;
	vm_object_t object = imgp->object;
	vm_offset_t start, file_end, end;
	vm_ooffset_t offset;
	vm_prot_t prot;
	size_t part;
	char *buf;
	int rv, error;

	start = sc->vmaddr + mi->slide;
	end = round_page(start + sc->vmsize);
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
		error = macho_read(mi, buf, part, offset + trunc_page(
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

/* Maps every segment but __PAGEZERO; returns the end of the highest one. */
static int
macho_map_image(struct macho_image *mi, vm_map_t map, vm_offset_t *hip)
{
	vm_offset_t hi = 0;
	int error, i;

	for (i = 0; i < mi->nsegs; i++) {
		const struct macho_segment_command_64 *sc = mi->segs[i];

		if (sc->vmsize == 0 || macho_is_pagezero(sc))
			continue;
		error = macho_map_segment(mi, map, sc);
		if (error != 0)
			return (error);
		hi = MAX(hi, round_page(sc->vmaddr + mi->slide + sc->vmsize));
	}
	*hip = hi;
	return (0);
}

/*
 * Loads the dynamic linker (an MH_DYLINKER, position independent, which
 * rebases itself) with its lowest segment at `base'. Path lookups go through
 * the Darwin root (set up by exec_new_vmspace -> darwin_onexec).
 */
static int
macho_load_dylinker(struct proc *p, const char *path, vm_map_t map,
    vm_offset_t base, uint64_t *entry)
{
	struct {
		struct nameidata nd;
		struct vattr attr;
		struct image_params image_params;
		struct macho_image mi;
	} *t;
	struct image_params *imgp;
	struct macho_image *mi;
	uint64_t lo;
	vm_offset_t hi;
	int error, i;

	t = malloc(sizeof(*t), M_DARWIN, M_WAITOK | M_ZERO);
	imgp = &t->image_params;
	mi = &t->mi;
	imgp->proc = p;
	imgp->attr = &t->attr;
	mi->imgp = imgp;

	NDINIT(&t->nd, LOOKUP, ISOPEN | FOLLOW | LOCKSHARED | LOCKLEAF,
	    UIO_SYSSPACE, path);
	if ((error = namei(&t->nd)) != 0) {
		t->nd.ni_vp = NULL;
		uprintf("Mach-O: dynamic linker %s: error %d\n", path, error);
		goto out;
	}
	NDFREE_PNBUF(&t->nd);
	imgp->vp = t->nd.ni_vp;
	error = exec_check_permissions(imgp);
	if (error != 0)
		goto out;
	error = exec_map_first_page(imgp);
	if (error != 0)
		goto out;
	imgp->object = imgp->vp->v_object;

	error = macho_load_headers(mi, MACHO_MH_DYLINKER);
	if (error == -1)
		error = ENOEXEC;
	if (error == 0 && !mi->has_thread)
		error = ENOEXEC;
	if (error != 0)
		goto out;

	lo = UINT64_MAX;
	for (i = 0; i < mi->nsegs; i++)
		if (mi->segs[i]->vmsize != 0)
			lo = MIN(lo, mi->segs[i]->vmaddr);
	if (lo == UINT64_MAX || (lo & PAGE_MASK) != 0) {
		error = ENOEXEC;
		goto out;
	}
	mi->slide = base - lo;
	error = macho_map_image(mi, map, &hi);
	if (error != 0)
		goto out;
	*entry = mi->thread_pc + mi->slide;
	DARWIN_DPRINTF("dyld %s at %#jx-%#jx, entry %#jx\n", path,
	    (uintmax_t)base, (uintmax_t)hi, (uintmax_t)*entry);
out:
	free(mi->cmds, M_DARWIN);
	if (imgp->firstpage != NULL)
		exec_unmap_first_page(imgp);
	if (t->nd.ni_vp != NULL) {
		if (imgp->opened)
			VOP_CLOSE(t->nd.ni_vp, FREAD, curthread->td_ucred,
			    curthread);
		if (imgp->textset)
			VOP_UNSET_TEXT_CHECKED(t->nd.ni_vp);
		vput(t->nd.ni_vp);
	}
	free(t, M_DARWIN);
	return (error);
}

static int
exec_macho_imgact(struct image_params *imgp)
{
	struct macho_image *mi;
	struct darwin_csblob *cs = NULL, *ocs;
	struct vmspace *vmspace;
	vm_map_t map;
	vm_offset_t hi;
	uint64_t entry, textoff;
	uint32_t csflags;
	bool use_dyld;
	int error;

	mi = malloc(sizeof(*mi), M_DARWIN, M_WAITOK | M_ZERO);
	mi->imgp = imgp;
	error = macho_load_headers(mi, MACHO_MH_EXECUTE);
	if (error != 0)
		goto out;		/* -1: not Mach-O, let others try */

	/* the signature; unsigned if it doesn't pass xnu's checks */
	if (mi->cs_size != 0 && darwin_cs_load(imgp->vp,
	    curthread->td_ucred, mi->slice_off + mi->cs_off, mi->cs_size,
	    &cs) != 0)
		DARWIN_DPRINTF("%s: bad code signature, unsigned\n",
		    imgp->execpath != NULL ? imgp->execpath : "?");
	/* the old image's flags carry CS_EXEC_SET_* over (before the drop) */
	csflags = darwin_pdata_cs(imgp->proc, &ocs, &textoff);
	darwin_cs_rele(ocs);
	csflags = darwin_cs_exec_flags(csflags, cs);

	use_dyld = !mi->has_thread && mi->dylinker != NULL && !darwin_nodyld;
	if (!mi->has_thread && !use_dyld && mi->dylinker != NULL)
		DARWIN_DPRINTF("%s: nodyld, entering main() directly\n",
		    imgp->execpath != NULL ? imgp->execpath : "?");
	if (mi->has_thread)
		entry = mi->thread_pc;
	else
		entry = mi->text_vmaddr + mi->main_entryoff;

	/* As in imgact_aout.c: no vnode lock across the vmspace teardown. */
	VOP_UNLOCK(imgp->vp);
	error = exec_new_vmspace(imgp, &darwin_sysvec);
	vn_lock(imgp->vp, LK_SHARED | LK_RETRY);
	if (error != 0)
		goto out;
	imgp->proc->p_sysent = &darwin_sysvec;
	/* p_textoff: the slice's offset in the file */
	darwin_pdata_set_cs(imgp->proc, csflags, cs, mi->slice_off);
	cs = NULL;

	vmspace = imgp->proc->p_vmspace;
	map = &vmspace->vm_map;
	error = macho_map_image(mi, map, &hi);
	if (error != 0)
		goto out;

	if (use_dyld) {
		/* After the executable, as xnu does (without the random slide). */
		VOP_UNLOCK(imgp->vp);
		error = macho_load_dylinker(imgp->proc, mi->dylinker, map,
		    roundup2(hi, MACHO_SEG_ALIGN), &entry);
		vn_lock(imgp->vp, LK_SHARED | LK_RETRY);
		if (error != 0)
			goto out;
	}

	error = darwin_commpage_map(map);
	if (error != 0)
		goto out;

	/* Darwin has no brk(); the "data" end only feeds procstat. */
	vmspace->vm_taddr = (caddr_t)(uintptr_t)mi->text_vmaddr;
	vmspace->vm_tsize = 0;
	vmspace->vm_daddr = (caddr_t)(uintptr_t)hi;
	vmspace->vm_dsize = 0;

	error = exec_map_stack(imgp);
	if (error != 0)
		goto out;

	DARWIN_DPRINTF("exec %s: %d segments, entry %#jx%s\n",
	    imgp->execpath != NULL ? imgp->execpath : "?", mi->nsegs,
	    (uintmax_t)entry, use_dyld ? " (dyld)" : "");
	imgp->interpreted = 0;
	imgp->entry_addr = entry;
	/* dyld finds the executable through the mach_header on the stack. */
	imgp->reloc_base = use_dyld ? mi->text_vmaddr : 0;
out:
	darwin_cs_rele(cs);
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
			error = darwin_commpage_init();
		if (error == 0) {
			darwin_pthread_init();
			darwin_ulock_init();
			darwin_psynch_init();
			darwin_workq_init();
		}
		if (error == 0)
			error = exec_register(&macho_execsw);
		if (error == 0)
			printf("darwin: Mach-O (arm64) binaries enabled\n");
		return (error);
	case MOD_UNLOAD:
		/* a semaphore file (inherited, or passed) needs our fileops */
		if (darwin_procs_running() || darwin_psem_busy())
			return (EBUSY);
		error = exec_unregister(&macho_execsw);
		if (error == 0) {
			darwin_psynch_fini();
			darwin_ulock_fini();
			darwin_pthread_fini();
			darwin_commpage_fini();
			darwin_sysvec_fini();
		}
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
/* Mach traps come from mach.ko's syscall slots; its state must outlive ours. */
MODULE_DEPEND(darwin, mach, 1, 1, 1);
