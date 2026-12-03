/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Darwin named POSIX semaphores: sem_open (268), sem_close (269),
 * sem_unlink (270), sem_wait (271), sem_trywait (272), sem_post (273) and
 * sem_wait_nocancel (420), as xnu-7195 bsd/kern/posix_sem.c.
 *
 * As in xnu, sem_open returns a file descriptor index where Libc expects a
 * sem_t *, and the other calls take it back that way; the descriptor is a
 * file of this module's own (not close-on-exec, as xnu's). A semaphore is
 * a count with sleepers on one global lock; it lives while it is linked by
 * name or open. xnu's own rules are kept: names of at most PSEMNAMLEN
 * characters counting the NUL (ENAMETOOLONG), an initial value of at most
 * SEM_VALUE_MAX (32767), EEXIST for O_CREAT|O_EXCL on an existing name,
 * ENOENT without O_CREAT for a missing one, the creator's mode checked for
 * the open's access (root passes), EINTR for an interrupted wait, EAGAIN
 * for a trywait at 0. Choices of mine: sem_unlink needs the creator's uid
 * or root (EACCES); fstat on one is EOPNOTSUPP.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/capsicum.h>
#include <sys/fcntl.h>
#include <sys/file.h>
#include <sys/filedesc.h>
#include <sys/kernel.h>
#include <sys/limits.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/mutex.h>
#include <sys/proc.h>
#include <sys/queue.h>
#include <sys/stat.h>
#include <sys/syscallsubr.h>
#include <sys/user.h>

#include <compat/darwin/darwin.h>

#define	D_PSEMNAMLEN		31	/* xnu posix_sem.c */
#define	D_SEM_VALUE_MAX		32767	/* xnu <sys/semaphore.h> */

static MALLOC_DEFINE(M_DARWIN_PSEM, "darwin_psem", "Darwin POSIX semaphores");

struct darwin_psem {
	LIST_ENTRY(darwin_psem)	link;	/* in darwin_psems while linked */
	char		name[D_PSEMNAMLEN + 1];
	u_int		refs;		/* open files, plus the name's */
	bool		linked;
	int		value;
	uid_t		uid;
	gid_t		gid;
	mode_t		mode;
};

static LIST_HEAD(, darwin_psem) darwin_psems =
    LIST_HEAD_INITIALIZER(darwin_psems);
static struct mtx darwin_psem_mtx;
MTX_SYSINIT(darwin_psem_mtx, &darwin_psem_mtx, "darwin psem", MTX_DEF);
static u_int darwin_psem_files;		/* open files (module unload) */

static fo_close_t	darwin_psem_closef;
static fo_stat_t	darwin_psem_stat;
static fo_fill_kinfo_t	darwin_psem_fill_kinfo;

static struct fileops darwin_psem_ops = {
	.fo_read = invfo_rdwr,
	.fo_write = invfo_rdwr,
	.fo_truncate = invfo_truncate,
	.fo_ioctl = invfo_ioctl,
	.fo_poll = invfo_poll,
	.fo_kqfilter = invfo_kqfilter,
	.fo_stat = darwin_psem_stat,
	.fo_close = darwin_psem_closef,
	.fo_chmod = invfo_chmod,
	.fo_chown = invfo_chown,
	.fo_sendfile = invfo_sendfile,
	.fo_fill_kinfo = darwin_psem_fill_kinfo,
	.fo_flags = DFLAG_PASSABLE,
};

/* The darwin_psem_mtx is held; frees the semaphore on its last reference. */
static void
darwin_psem_rele(struct darwin_psem *ps)
{

	mtx_assert(&darwin_psem_mtx, MA_OWNED);
	if (--ps->refs == 0)
		free(ps, M_DARWIN_PSEM);
}

static int
darwin_psem_closef(struct file *fp, struct thread *td __unused)
{
	struct darwin_psem *ps = fp->f_data;

	fp->f_ops = &badfileops;
	fp->f_data = NULL;
	mtx_lock(&darwin_psem_mtx);
	darwin_psem_rele(ps);
	darwin_psem_files--;
	mtx_unlock(&darwin_psem_mtx);
	return (0);
}

static int
darwin_psem_stat(struct file *fp __unused, struct stat *sb __unused,
    struct ucred *cred __unused)
{

	return (EOPNOTSUPP);
}

static int
darwin_psem_fill_kinfo(struct file *fp __unused, struct kinfo_file *kif,
    struct filedesc *fdp __unused)
{

	kif->kf_type = KF_TYPE_UNKNOWN;
	return (0);
}

/* Whether any semaphore file is open (darwin.ko must not unload then). */
bool
darwin_psem_busy(void)
{

	return (atomic_load_int(&darwin_psem_files) != 0);
}

/* The name, checked as xnu: copied length with its NUL at most PSEMNAMLEN. */
static int
darwin_psem_name(const char *uname, char *name)
{
	char buf[MAXPATHLEN];
	size_t len;
	int error;

	error = copyinstr(uname, buf, sizeof(buf), &len);
	if (error != 0)
		return (error);
	if (len > D_PSEMNAMLEN)
		return (ENAMETOOLONG);
	strlcpy(name, buf, D_PSEMNAMLEN + 1);
	return (0);
}

static struct darwin_psem *
darwin_psem_lookup(const char *name)
{
	struct darwin_psem *ps;

	mtx_assert(&darwin_psem_mtx, MA_OWNED);
	LIST_FOREACH(ps, &darwin_psems, link)
		if (strcmp(ps->name, name) == 0)
			return (ps);
	return (NULL);
}

/* xnu psem_access: the access bits of fmode against the creator's mode. */
static int
darwin_psem_access(struct darwin_psem *ps, int fmode, struct ucred *cred)
{
	mode_t want = 0, mask;

	if (cred->cr_uid == 0)
		return (0);
	if (fmode & FREAD)
		want |= S_IRUSR;
	if (fmode & FWRITE)
		want |= S_IWUSR;
	if (cred->cr_uid == ps->uid)
		mask = want;
	else if (groupmember(ps->gid, cred))
		mask = want >> 3;
	else
		mask = want >> 6;
	return ((ps->mode & mask) == mask ? 0 : EACCES);
}

/* The semaphore behind a descriptor, with the file referenced. */
static int
darwin_psem_get(struct thread *td, register_t sem, struct file **fpp)
{
	struct file *fp;
	int error;

	error = fget(td, (int)sem, &cap_no_rights, &fp);
	if (error != 0)
		return (EBADF);
	if (fp->f_ops != &darwin_psem_ops) {
		fdrop(fp, td);
		return (EBADF);
	}
	*fpp = fp;
	return (0);
}

/* sem_open(name, oflag, mode, value): the descriptor, cast to sem_t * */
int
darwin_sem_open(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct darwin_psem *ps, *nps;
	struct file *fp;
	char name[D_PSEMNAMLEN + 1];
	int oflag = (int)a[1], value = (int)a[3], fmode, fd, error;

	if ((error = darwin_psem_name((const char *)a[0], name)) != 0)
		return (error);
	fmode = FFLAGS(oflag);
	if ((fmode & O_CREAT) && (value < 0 || value > D_SEM_VALUE_MAX))
		return (EINVAL);
	nps = malloc(sizeof(*nps), M_DARWIN_PSEM, M_WAITOK | M_ZERO);
	if ((error = falloc_caps(td, &fp, &fd, 0, NULL)) != 0) {
		free(nps, M_DARWIN_PSEM);
		return (error);
	}

	mtx_lock(&darwin_psem_mtx);
	ps = darwin_psem_lookup(name);
	if (ps != NULL && (fmode & (O_CREAT | O_EXCL)) == (O_CREAT | O_EXCL))
		error = EEXIST;
	else if (ps == NULL && (fmode & O_CREAT) == 0)
		error = ENOENT;
	else if (ps != NULL)
		error = darwin_psem_access(ps, fmode, td->td_ucred);
	else {
		ps = nps;
		nps = NULL;
		strlcpy(ps->name, name, sizeof(ps->name));
		ps->value = value;
		ps->uid = td->td_ucred->cr_uid;
		ps->gid = td->td_ucred->cr_gid;
		ps->mode = (mode_t)a[2] & ALLPERMS;
		ps->linked = true;
		ps->refs = 1;			/* the name's */
		LIST_INSERT_HEAD(&darwin_psems, ps, link);
	}
	if (error == 0) {
		ps->refs++;			/* the file's */
		darwin_psem_files++;
	}
	mtx_unlock(&darwin_psem_mtx);
	free(nps, M_DARWIN_PSEM);

	if (error != 0) {
		fdclose(td, fp, fd);
		fdrop(fp, td);
		return (error);
	}
	finit(fp, FREAD | FWRITE, DTYPE_SEM, ps, &darwin_psem_ops);
	fdrop(fp, td);
	td->td_retval[0] = fd;
	return (0);
}

/* sem_close(sem) */
int
darwin_sem_close(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct file *fp;
	int error;

	if ((error = darwin_psem_get(td, a[0], &fp)) != 0)
		return (error);
	fdrop(fp, td);
	return (kern_close(td, (int)a[0]));
}

/* sem_unlink(name) */
int
darwin_sem_unlink(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct darwin_psem *ps;
	char name[D_PSEMNAMLEN + 1];
	int error;

	if ((error = darwin_psem_name((const char *)a[0], name)) != 0)
		return (error);
	mtx_lock(&darwin_psem_mtx);
	if ((ps = darwin_psem_lookup(name)) == NULL)
		error = ENOENT;
	else if (td->td_ucred->cr_uid != ps->uid && td->td_ucred->cr_uid != 0)
		error = EACCES;
	else {
		LIST_REMOVE(ps, link);
		ps->linked = false;
		darwin_psem_rele(ps);
	}
	mtx_unlock(&darwin_psem_mtx);
	return (error);
}

/* sem_wait(sem), sem_wait_nocancel(sem); sem_trywait(sem) when !block */
static int
darwin_psem_wait(struct thread *td, register_t sem, bool block)
{
	struct darwin_psem *ps;
	struct file *fp;
	int error;

	if ((error = darwin_psem_get(td, sem, &fp)) != 0)
		return (error);
	ps = fp->f_data;
	mtx_lock(&darwin_psem_mtx);
	while (ps->value == 0) {
		if (!block) {
			error = EAGAIN;
			break;
		}
		error = mtx_sleep(ps, &darwin_psem_mtx, PCATCH, "dpsem", 0);
		if (error != 0) {
			error = EINTR;	/* xnu: KERN_ABORTED */
			break;
		}
	}
	if (error == 0)
		ps->value--;
	mtx_unlock(&darwin_psem_mtx);
	fdrop(fp, td);
	return (error);
}

int
darwin_sem_wait(struct thread *td, void *argp)
{

	return (darwin_psem_wait(td, ((register_t *)argp)[0], true));
}

int
darwin_sem_trywait(struct thread *td, void *argp)
{

	return (darwin_psem_wait(td, ((register_t *)argp)[0], false));
}

/* sem_post(sem) */
int
darwin_sem_post(struct thread *td, void *argp)
{
	struct darwin_psem *ps;
	struct file *fp;
	int error;

	if ((error = darwin_psem_get(td, ((register_t *)argp)[0], &fp)) != 0)
		return (error);
	ps = fp->f_data;
	mtx_lock(&darwin_psem_mtx);
	if (ps->value == INT_MAX)
		error = EOVERFLOW;
	else {
		ps->value++;
		wakeup_one(ps);
	}
	mtx_unlock(&darwin_psem_mtx);
	fdrop(fp, td);
	return (error);
}
