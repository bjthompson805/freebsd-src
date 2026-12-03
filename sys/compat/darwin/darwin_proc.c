/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Darwin process and signal calls: sigprocmask with Darwin's 32-bit sigset_t,
 * abort/terminate_with_payload, proc_info (the flavors in use), and paths as a
 * Darwin process sees them (inside the Darwin root). Behavior follows xnu's
 * bsd/kern/{kern_sig,kern_exit,proc_info}.c.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/mutex.h>
#include <sys/proc.h>
#include <sys/rwlock.h>
#include <sys/signalvar.h>
#include <sys/syscallsubr.h>
#include <sys/vnode.h>

#include <vm/vm.h>
#include <vm/vm_param.h>
#include <vm/pmap.h>
#include <vm/vm_map.h>
#include <vm/vm_object.h>

#include <compat/darwin/darwin.h>

/*
 * A path as a Darwin process sees it: files inside the Darwin root lose the
 * root's prefix (/compat/darwin/usr/lib/dyld -> /usr/lib/dyld).
 */
const char *
darwin_path_view(const char *path)
{
	size_t n = strlen(darwin_emul_path);

	if (n > 1 && strncmp(path, darwin_emul_path, n) == 0 && path[n] == '/')
		return (path + n);
	return (path);
}

/* sigprocmask(how, mask, omask): signals 1-32 are numbered as FreeBSD's. */
int
darwin_sigprocmask(struct thread *td, void *argp)
{
	register_t *a = argp;
	sigset_t set, oset;
	uint32_t dset;
	int error;

	if (a[1] != 0) {
		if ((error = copyin((void *)a[1], &dset, sizeof(dset))) != 0)
			return (error);
		SIGEMPTYSET(set);
		set.__bits[0] = dset;
	}
	error = kern_sigprocmask(td, (int)a[0], a[1] != 0 ? &set : NULL,
	    &oset, 0);
	if (error == 0 && a[2] != 0) {
		dset = oset.__bits[0];
		error = copyout(&dset, (void *)a[2], sizeof(dset));
	}
	return (error);
}

static void
darwin_log_reason(struct thread *td, const char *what, uint32_t ns,
    uint64_t code, void *ustr)
{
	char *msg = malloc(1024, M_TEMP, M_WAITOK | M_ZERO);

	if (ustr == NULL || copyinstr(ustr, msg, 1024, NULL) != 0)
		strlcpy(msg, "", 1024);
	printf("darwin: pid %d (%s): %s, namespace %u code %#jx: %s\n",
	    td->td_proc->p_pid, td->td_proc->p_comm, what, ns,
	    (uintmax_t)code, msg);
	free(msg, M_TEMP);
}

/* abort_with_payload(ns, code, payload, size, string, flags): SIGABRT to self. */
int
darwin_abort_with_payload(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct proc *p = td->td_proc;

	darwin_log_reason(td, "abort_with_payload", (uint32_t)a[0],
	    (uint64_t)a[1], (void *)a[4]);
	PROC_LOCK(p);
	tdsignal(td, SIGABRT);
	PROC_UNLOCK(p);
	return (0);
}

/* terminate_with_payload(pid, ns, code, payload, size, string, flags): SIGKILL. */
int
darwin_terminate_with_payload(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct proc *p;
	int error;

	darwin_log_reason(td, "terminate_with_payload", (uint32_t)a[1],
	    (uint64_t)a[2], (void *)a[5]);
	if ((p = pfind((pid_t)a[0])) == NULL)
		return (ESRCH);
	error = p_cansignal(td, p, SIGKILL);
	if (error == 0)
		kern_psignal(p, SIGKILL);
	PROC_UNLOCK(p);
	return (error);
}

/* ---- proc_info(callnum, pid, flavor, arg, buffer, buffersize) ---- */

#define	D_PROC_INFO_CALL_PIDINFO	2
#define	D_PROC_PIDPATHINFO		11
#define	D_PROC_PIDREGIONPATH		31
#define	D_MAXPATHLEN			1024

struct darwin_proc_regionpath {
	uint64_t	prpo_addr;
	uint64_t	prpo_regionlength;
	char		prpo_path[D_MAXPATHLEN];
};

/* The vnode behind the mapping at addr, if any (referenced), and its range. */
static struct vnode *
darwin_region_vnode(struct proc *p, vm_offset_t addr, vm_offset_t *startp,
    vm_offset_t *endp)
{
	vm_map_t map = &p->p_vmspace->vm_map;
	vm_map_entry_t entry;
	vm_object_t obj, lobj, tobj;
	struct vnode *vp = NULL;

	vm_map_lock_read(map);
	if (!vm_map_lookup_entry(map, addr, &entry) ||
	    (entry->eflags & MAP_ENTRY_IS_SUB_MAP) != 0) {
		vm_map_unlock_read(map);
		return (NULL);
	}
	*startp = entry->start;
	*endp = entry->end;
	obj = entry->object.vm_object;
	if (obj != NULL) {
		VM_OBJECT_RLOCK(obj);
		for (lobj = obj; (tobj = lobj->backing_object) != NULL;
		    lobj = tobj) {
			VM_OBJECT_RLOCK(tobj);
			if (lobj != obj)
				VM_OBJECT_RUNLOCK(lobj);
		}
		vp = vm_object_vnode(lobj);
		if (vp != NULL)
			vref(vp);
		if (lobj != obj)
			VM_OBJECT_RUNLOCK(lobj);
		VM_OBJECT_RUNLOCK(obj);
	}
	vm_map_unlock_read(map);
	return (vp);
}

static int
darwin_vnode_path(struct vnode *vp, char *buf, size_t len)
{
	char *path, *freepath;
	int error;

	error = vn_fullpath(vp, &path, &freepath);
	if (error != 0)
		return (error);
	if (strlcpy(buf, darwin_path_view(path), len) >= len)
		error = ENAMETOOLONG;
	free(freepath, M_TEMP);
	return (error);
}

int
darwin_proc_info(struct thread *td, void *argp)
{
	register_t *a = argp;
	int callnum = (int)a[0], pid = (int)a[1], flavor = (int)a[2];
	uint64_t arg = (uint64_t)a[3];
	void *ubuf = (void *)a[4];
	int ubufsize = (int)a[5];
	struct proc *p = td->td_proc;
	struct darwin_proc_regionpath *rp;
	struct vnode *vp;
	vm_offset_t start, end;
	int error;

	if (callnum != D_PROC_INFO_CALL_PIDINFO || pid != p->p_pid) {
		DARWIN_DPRINTF("pid %d: proc_info call %d pid %d flavor %d "
		    "not supported\n", p->p_pid, callnum, pid, flavor);
		return (ENOTSUP);
	}
	switch (flavor) {
	case D_PROC_PIDREGIONPATH:
		if (ubufsize < (int)sizeof(*rp))
			return (ENOMEM);
		vp = darwin_region_vnode(p, (vm_offset_t)arg, &start, &end);
		if (vp == NULL)
			return (EINVAL);
		rp = malloc(sizeof(*rp), M_TEMP, M_WAITOK | M_ZERO);
		rp->prpo_addr = start;
		rp->prpo_regionlength = end - start;
		error = darwin_vnode_path(vp, rp->prpo_path,
		    sizeof(rp->prpo_path));
		vrele(vp);
		if (error == 0)
			error = copyout(rp, ubuf, sizeof(*rp));
		free(rp, M_TEMP);
		if (error == 0)
			td->td_retval[0] = sizeof(*rp);
		return (error);
	case D_PROC_PIDPATHINFO: {
		char *buf;

		if (p->p_textvp == NULL)
			return (ESRCH);
		buf = malloc(D_MAXPATHLEN, M_TEMP, M_WAITOK | M_ZERO);
		error = darwin_vnode_path(p->p_textvp, buf, D_MAXPATHLEN);
		if (error == 0)
			error = copyout(buf, ubuf, MIN((size_t)ubufsize,
			    strlen(buf) + 1));
		free(buf, M_TEMP);
		return (error);
	}
	default:
		DARWIN_DPRINTF("pid %d: proc_info flavor %d not supported\n",
		    p->p_pid, flavor);
		return (ENOTSUP);
	}
}
