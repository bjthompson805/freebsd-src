/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Audit sessions, for darwin.ko: xnu-7195 bsd/security/audit/
 * audit_session.c and audit_syscalls.c, and osfmk/kern/
 * audit_sessionport.c.
 *
 * A session is an auditinfo_addr (audit user, terminal, session ID, flags)
 * shared by the processes in it. xnu keeps a pointer to it in the
 * credential; here the credential's own cr_audit (FreeBSD keeps it across
 * fork and exec, and it starts as xnu's default session: auid
 * AU_DEFAUDITID, asid AU_DEFAUDITSID 0, AU_IPv4) names the session by its
 * asid and holds the process's own audit masks, and the session table
 * below holds the rest. As in xnu:
 *
 *  - the default session (asid 0) is not in the table: it can't be joined
 *    or given a port;
 *  - setaudit_addr (root) with AU_ASSIGN_ASID, or asid 0, makes a new
 *    session with the next ID from 100000 (ASSIGNED_ASID_MIN); with an
 *    existing ID it joins and updates that one, within xnu's immutability
 *    rules (audit_session_update_check);
 *  - a session lives while processes are in it or its port has senders;
 *  - audit_session_self/port give a send right to the session's port (an
 *    IKOT_AU_SESSIONPORT kobject), audit_session_join and posix_spawn's
 *    PSPA_AU_SESSION put a process in the session a port names;
 *  - auditon's session calls: A_GETSINFO_ADDR (anyone; only root sees the
 *    masks), A_GETPINFO(_ADDR), A_SETPMASK (root), A_GETSFLAGS and
 *    A_SETSFLAGS (one's own); A_GETCOND reports FreeBSD's audit trail.
 *
 * A Darwin process started from FreeBSD (in the default session) joins the
 * login session of its uid when it execs (mach_audit_session_join_login;
 * the user's choice), as loginwindow's session on macOS.
 *
 * Differences (my choices): a session's life counts processes (fork and
 * exit hooks) and port senders, not credential references, so a session
 * whose last process exits ends even if, say, an open file still holds a
 * credential naming it; the auid, terminal and flags a credential carries
 * are a copy, refreshed when the process changes or joins a session (the
 * values the calls report come from the table); auditon's other commands
 * (the global audit configuration) answer EPERM to non-root as xnu and
 * EINVAL to root; no AUE_SESSION_* events and no /dev/auditsessions yet;
 * at_port, a 32-bit dev_t in Darwin's structures, is FreeBSD's 64-bit
 * dev_t truncated.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/eventhandler.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/mutex.h>
#include <sys/proc.h>
#include <sys/queue.h>
#include <sys/rwlock.h>
#include <sys/sx.h>
#include <sys/ucred.h>

#include <bsm/audit.h>

#include <sys/mach/mach_types.h>
#include <sys/mach/kern_return.h>
#include <sys/mach/notify.h>
#include <sys/mach/ipc/ipc_port.h>
#include <sys/mach/ipc/ipc_space.h>
#include <sys/mach/ipc/ipc_object.h>
#include <sys/mach/ipc_kobject.h>
#include <sys/mach/task.h>

static MALLOC_DEFINE(M_MACH_AU_SESSION, "mach_au_session", "audit sessions");

/* bsd/security/audit/audit_private.h: xnu's PID_MAX is 99999 */
#define	ASSIGNED_ASID_MIN	(99999 + 1)
#define	ASSIGNED_ASID_MAX	(0xFFFFFFFF - 1)

/* bsd/bsm/audit.h, Darwin's layouts (dev_t is 32 bits) */
struct d_au_tid {
	int32_t		port;
	uint32_t	machine;
};
struct d_au_tid_addr {
	int32_t		at_port;
	uint32_t	at_type;
	uint32_t	at_addr[4];
};
struct d_auditinfo_addr {
	uint32_t		ai_auid;
	struct au_mask		ai_mask;
	struct d_au_tid_addr	ai_termid;
	int32_t			ai_asid;
	uint64_t		ai_flags;
};
struct d_auditpinfo {
	int32_t			ap_pid;
	uint32_t		ap_auid;
	struct au_mask		ap_mask;
	struct d_au_tid		ap_termid;
	int32_t			ap_asid;
};
struct d_auditpinfo_addr {
	int32_t			ap_pid;
	uint32_t		ap_auid;
	struct au_mask		ap_mask;
	struct d_au_tid_addr	ap_termid;
	int32_t			ap_asid;
	uint64_t		ap_flags;
};
CTASSERT(sizeof(struct d_auditinfo_addr) == 48);
CTASSERT(sizeof(struct d_auditpinfo) == 28);
CTASSERT(sizeof(struct d_auditpinfo_addr) == 56);

/* auditon commands (bsd/bsm/audit.h) */
#define	D_A_OLDGETCOND		20
#define	D_A_GETPINFO		24
#define	D_A_SETPMASK		25
#define	D_A_GETPINFO_ADDR	28
#define	D_A_GETSINFO_ADDR	32
#define	D_A_GETCOND		37
#define	D_A_GETSFLAGS		39
#define	D_A_SETSFLAGS		40

struct au_sentry {
	struct auditinfo_addr	se_auinfo;	/* se_auinfo.ai_mask: joiners' */
	u_int			se_refcnt;
	u_int			se_procnt;
	ipc_port_t		se_port;
	LIST_ENTRY(au_sentry)	se_link;
	int			se_login;	/* on au_logins */
	uid_t			se_login_uid;
	LIST_ENTRY(au_sentry)	se_login_link;
};

#define	AU_HASH_SIZE	97		/* xnu's HASH_TABLE_SIZE */
static LIST_HEAD(, au_sentry) au_buckets[AU_HASH_SIZE];

/*
 * Login sessions (mach_audit_session_join_login): one per uid, for the Darwin
 * programs started from FreeBSD, as loginwindow's session on macOS. Each is
 * on au_logins (se_login set) from its creation until it goes; no reference
 * of their own. Under au_lock; au_login_lock serializes making one.
 *
 * Flags (bsm/audit_session.h): graphic access, tty, console access and an
 * authenticated user -- a local graphical login (my choice of the set).
 * Not AU_SESSION_FLAG_IS_INITIAL: securityd takes a session with that flag
 * (its sessionIsRoot) for the system's, whose processes get the system
 * preference domain and the system keychain.
 */
#define	D_AU_SESSION_FLAG_HAS_GRAPHIC_ACCESS	0x0010
#define	D_AU_SESSION_FLAG_HAS_TTY		0x0020
#define	D_AU_SESSION_FLAG_HAS_CONSOLE_ACCESS	0x2000
#define	D_AU_SESSION_FLAG_HAS_AUTHENTICATED	0x4000
#define	D_AU_LOGIN_FLAGS	(D_AU_SESSION_FLAG_HAS_GRAPHIC_ACCESS | \
	D_AU_SESSION_FLAG_HAS_TTY | D_AU_SESSION_FLAG_HAS_CONSOLE_ACCESS | \
	D_AU_SESSION_FLAG_HAS_AUTHENTICATED)
static struct sx au_login_lock;
static LIST_HEAD(, au_sentry) au_logins = LIST_HEAD_INITIALIZER(au_logins);

struct au_sentry;
static void	au_set_cred(struct proc *p, const struct au_sentry *se,
		    const struct au_mask *mask);
static struct rwlock au_lock;		/* the table */
static struct sx au_port_lock;		/* making a session's port */
static uint32_t au_next_asid = ASSIGNED_ASID_MIN;
static eventhandler_tag au_fork_tag, au_exit_tag;

/* xnu's flag masks; all 0 by default there (sysctls) */
static uint64_t au_superuser_set_sflags_mask;
static uint64_t au_superuser_clear_sflags_mask;
static uint64_t au_member_set_sflags_mask;
static uint64_t au_member_clear_sflags_mask;

extern int audit_trail_enabled, audit_trail_suspended;	/* FreeBSD audit */
int	set_security_token(task_t task);			/* proc_info.c */
kern_return_t	mach_port_deallocate(ipc_space_t, mach_port_name_t);
int	mach_task_init_lazy(struct proc *p);			/* kern/task.c */

static uint32_t
au_hash(au_asid_t asid)
{
	uint32_t a = (uint32_t)asid;

	a = (a - (a << 6)) ^ (a >> 17);
	a = (a - (a << 9)) ^ (a << 4);
	a = (a - (a << 3)) ^ (a << 10);
	a = a ^ (a >> 15);
	return (a % AU_HASH_SIZE);
}

static void
au_ref(struct au_sentry *se)
{

	atomic_add_int(&se->se_refcnt, 1);
}

/* The table lock held; a reference, or NULL. */
static struct au_sentry *
au_find_locked(au_asid_t asid)
{
	struct au_sentry *se;

	LIST_FOREACH(se, &au_buckets[au_hash(asid)], se_link) {
		if (se->se_auinfo.ai_asid == asid) {
			au_ref(se);
			return (se);
		}
	}
	return (NULL);
}

static struct au_sentry *
au_find(au_asid_t asid)
{
	struct au_sentry *se;

	if (asid == AU_DEFAUDITSID)
		return (NULL);
	rw_rlock(&au_lock);
	se = au_find_locked(asid);
	rw_runlock(&au_lock);
	return (se);
}

static void
au_unref(struct au_sentry *se)
{
	ipc_port_t port;

	if (atomic_fetchadd_int(&se->se_refcnt, -1) != 1)
		return;
	rw_wlock(&au_lock);
	if (se->se_refcnt != 0) {	/* found again meanwhile */
		rw_wunlock(&au_lock);
		return;
	}
	LIST_REMOVE(se, se_link);
	if (se->se_login)
		LIST_REMOVE(se, se_login_link);
	port = se->se_port;
	se->se_port = IP_NULL;
	rw_wunlock(&au_lock);
	if (IP_VALID(port)) {
		ipc_kobject_set(port, IKO_NULL, IKOT_NONE);
		ipc_port_dealloc_kernel(port);
	}
	free(se, M_MACH_AU_SESSION);
}

/* The processes in a session hold one reference between them. */
static void
au_inc_procount(struct au_sentry *se)
{

	if (atomic_fetchadd_int(&se->se_procnt, 1) == 0)
		au_ref(se);
}

static void
au_dec_procount(struct au_sentry *se)
{
	u_int n;

	do {
		n = se->se_procnt;
		if (n == 0)
			return;	/* a process this didn't count */
	} while (!atomic_cmpset_int(&se->se_procnt, n, n - 1));
	if (n == 1)
		au_unref(se);
}

/* A process's session as getaudit_addr reports it. */
static void
au_cred_aia(struct ucred *cred, struct auditinfo_addr *aia)
{
	struct au_sentry *se;

	*aia = cred->cr_audit;
	if ((se = au_find(aia->ai_asid)) != NULL) {
		aia->ai_auid = se->se_auinfo.ai_auid;
		aia->ai_termid = se->se_auinfo.ai_termid;
		aia->ai_flags = se->se_auinfo.ai_flags;
		au_unref(se);
	}
}

static void
au_to_darwin(const struct auditinfo_addr *a, struct d_auditinfo_addr *d)
{

	memset(d, 0, sizeof(*d));
	d->ai_auid = a->ai_auid;
	d->ai_mask = a->ai_mask;
	d->ai_termid.at_port = (int32_t)a->ai_termid.at_port;
	d->ai_termid.at_type = a->ai_termid.at_type;
	memcpy(d->ai_termid.at_addr, a->ai_termid.at_addr,
	    sizeof(d->ai_termid.at_addr));
	d->ai_asid = a->ai_asid;
	d->ai_flags = a->ai_flags;
}

static void
au_from_darwin(const struct d_auditinfo_addr *d, struct auditinfo_addr *a)
{

	memset(a, 0, sizeof(*a));
	a->ai_auid = d->ai_auid;
	a->ai_mask = d->ai_mask;
	a->ai_termid.at_port = (dev_t)(uint32_t)d->ai_termid.at_port;
	a->ai_termid.at_type = d->ai_termid.at_type;
	memcpy(a->ai_termid.at_addr, d->ai_termid.at_addr,
	    sizeof(a->ai_termid.at_addr));
	a->ai_asid = d->ai_asid;
	a->ai_flags = d->ai_flags;
}

/* xnu's suser(): the effective uid is root. */
static int
au_suser(struct ucred *cred)
{

	return (cred->cr_uid == 0 ? 0 : EPERM);
}

/* audit_session_update_check: may cred change session old into new? */
static int
au_update_check(struct ucred *cred, const struct auditinfo_addr *old,
    const struct auditinfo_addr *new)
{
	uint64_t n;
	int root = au_suser(cred) == 0;

	if (old->ai_auid != AU_DEFAUDITID && old->ai_auid != new->ai_auid)
		return (EINVAL);
	if ((old->ai_termid.at_type != AU_IPv4 ||
	    old->ai_termid.at_port != 0 ||
	    old->ai_termid.at_addr[0] != 0) &&
	    (old->ai_termid.at_port != new->ai_termid.at_port ||
	    old->ai_termid.at_type != new->ai_termid.at_type ||
	    memcmp(old->ai_termid.at_addr, new->ai_termid.at_addr,
	    sizeof(old->ai_termid.at_addr)) != 0))
		return (EINVAL);
	n = ~old->ai_flags & new->ai_flags;
	if (n != 0 &&
	    !((n == (au_superuser_set_sflags_mask & n) && root) ||
	    (n == (au_member_set_sflags_mask & n) &&
	    old->ai_asid == new->ai_asid)))
		return (EINVAL);
	n = ~new->ai_flags & old->ai_flags;
	if (n != 0 &&
	    !((n == (au_superuser_clear_sflags_mask & n) && root) ||
	    (n == (au_member_clear_sflags_mask & n) &&
	    old->ai_asid == new->ai_asid)))
		return (EINVAL);
	return (0);
}

/*
 * audit_session_new: the session new names (a new ID for AU_ASSIGN_ASID),
 * made or updated, with a reference; counts the process in if it comes
 * from another session (old_asid).
 */
static struct au_sentry *
au_session_new(const struct auditinfo_addr *new, au_asid_t old_asid)
{
	struct au_sentry *se, *found;
	au_asid_t asid = new->ai_asid;

	se = malloc(sizeof(*se), M_MACH_AU_SESSION, M_WAITOK | M_ZERO);
	rw_wlock(&au_lock);
	if (asid == AU_ASSIGN_ASID) {
		for (;;) {
			if (au_next_asid > ASSIGNED_ASID_MAX)
				au_next_asid = ASSIGNED_ASID_MIN;
			asid = (au_asid_t)au_next_asid++;
			if ((found = au_find_locked(asid)) == NULL)
				break;
			atomic_add_int(&found->se_refcnt, -1);	/* not last */
		}
	} else if ((found = au_find_locked(asid)) != NULL) {
		/* audit_update_sentry: the masks aren't the session's */
		found->se_auinfo.ai_auid = new->ai_auid;
		found->se_auinfo.ai_termid = new->ai_termid;
		found->se_auinfo.ai_flags = new->ai_flags;
		rw_wunlock(&au_lock);
		free(se, M_MACH_AU_SESSION);
		if (asid != old_asid)
			au_inc_procount(found);
		return (found);
	}
	se->se_auinfo = *new;
	se->se_auinfo.ai_asid = asid;
	memset(&se->se_auinfo.ai_mask, 0, sizeof(se->se_auinfo.ai_mask));
	se->se_port = IP_NULL;
	se->se_refcnt = 2;	/* the caller's, the processes' */
	se->se_procnt = 1;
	LIST_INSERT_HEAD(&au_buckets[au_hash(asid)], se, se_link);
	rw_wunlock(&au_lock);
	return (se);
}

/*
 * A process entering a Darwin image while still in the default session
 * (started from FreeBSD, outside launchd) joins the login session of its
 * real uid, made on first use (darwin.ko's exec, after the credentials are
 * settled): as the session loginwindow makes on macOS, with its audit user
 * the uid. The user's choice. xnu has no such case (every macOS process
 * descends from launchd's sessions); securityd can't look up the default
 * session (A_GETSINFO_ADDR on 0 is EINVAL, as xnu), and a process in
 * launchd's initial session counts as a system one (system keychain). The
 * process keeps its own audit masks.
 */
int	mach_audit_session_join_login(struct proc *p);

int
mach_audit_session_join_login(struct proc *p)
{
	struct auditinfo_addr aia;
	struct au_sentry *se;
	struct au_mask mask;
	uid_t uid;

	PROC_LOCK(p);
	if (p->p_ucred->cr_audit.ai_asid != AU_DEFAUDITSID) {
		PROC_UNLOCK(p);
		return (0);
	}
	mask = p->p_ucred->cr_audit.ai_mask;
	uid = p->p_ucred->cr_ruid;
	PROC_UNLOCK(p);

	sx_xlock(&au_login_lock);
	rw_rlock(&au_lock);
	LIST_FOREACH(se, &au_logins, se_login_link) {
		if (se->se_login_uid == uid) {
			au_ref(se);
			break;
		}
	}
	rw_runlock(&au_lock);
	if (se != NULL) {
		sx_xunlock(&au_login_lock);
		au_set_cred(p, se, &mask);
		au_inc_procount(se);
		au_unref(se);
		return (0);
	}
	memset(&aia, 0, sizeof(aia));
	aia.ai_auid = uid;
	aia.ai_asid = AU_ASSIGN_ASID;
	aia.ai_termid.at_type = AU_IPv4;
	aia.ai_flags = D_AU_LOGIN_FLAGS;
	/* counts p in, a reference for us */
	se = au_session_new(&aia, AU_DEFAUDITSID);
	rw_wlock(&au_lock);
	se->se_login = 1;
	se->se_login_uid = uid;
	LIST_INSERT_HEAD(&au_logins, se, se_login_link);
	rw_wunlock(&au_lock);
	sx_xunlock(&au_login_lock);
	au_set_cred(p, se, &mask);
	au_unref(se);
	return (0);
}

/* p's credential now names session se, with the audit masks mask. */
static void
au_set_cred(struct proc *p, const struct au_sentry *se,
    const struct au_mask *mask)
{
	struct ucred *newcred, *oldcred;

	newcred = crget();
	PROC_LOCK(p);
	oldcred = crcopysafe(p, newcred);
	newcred->cr_audit = se->se_auinfo;
	newcred->cr_audit.ai_mask = *mask;
	proc_set_cred(p, newcred);
	PROC_UNLOCK(p);
	crfree(oldcred);
	if (p->p_machdata != NULL)
		set_security_token(mach_proc_task(p));
}

/* audit_session_setaia: p (the caller) goes to the session aia names. */
static int
au_setaia(struct thread *td, struct proc *p, struct auditinfo_addr *aia)
{
	struct au_sentry *se, *old;
	au_asid_t old_asid;
	int error;

	if (aia->ai_asid != AU_ASSIGN_ASID &&
	    (se = au_find(aia->ai_asid)) != NULL) {
		error = au_update_check(td->td_ucred, &se->se_auinfo, aia);
		au_unref(se);
		if (error != 0)
			return (error);
	}
	PROC_LOCK(p);
	old_asid = p->p_ucred->cr_audit.ai_asid;
	PROC_UNLOCK(p);
	se = au_session_new(aia, old_asid);
	if (se->se_auinfo.ai_asid != old_asid &&
	    (old = au_find(old_asid)) != NULL) {
		au_dec_procount(old);
		au_unref(old);
	}
	au_set_cred(p, se, &aia->ai_mask);
	au_unref(se);
	return (0);
}

/*
 * The session's port, with one more send right (audit_session_mksend). The
 * caller holds a reference on se; with the port's first send right the
 * senders take one of their own, which their no-senders notification
 * (audit_session_notify) gives back.
 */
static ipc_port_t
au_mksend(struct au_sentry *se)
{
	ipc_port_t port, notify, previous;

	sx_xlock(&au_port_lock);
	if (se->se_port == IP_NULL) {
		port = ipc_port_alloc_kernel();
		if (port == IP_NULL) {
			sx_xunlock(&au_port_lock);
			return (IP_NULL);
		}
		ipc_kobject_set(port, (ipc_kobject_t)se, IKOT_AU_SESSIONPORT);
		se->se_port = port;
	}
	port = se->se_port;
	sx_xunlock(&au_port_lock);

	notify = ipc_port_make_sonce(port);
	ip_lock(port);
	if (!ip_active(port)) {
		ip_unlock(port);
		ipc_port_release_sonce(notify);
		return (IP_NULL);
	}
	port->ip_mscount++;
	port->ip_srights++;
	ip_reference(port);
	if (port->ip_srights == 1 && port->ip_nsrequest == IP_NULL) {
		au_ref(se);
		ipc_port_nsrequest(port, port->ip_mscount, notify, &previous);
		/* port unlocked */
	} else {
		ip_unlock(port);
		ipc_port_release_sonce(notify);
	}
	return (port);
}

/* audit_session_nosenders: the senders' reference goes. */
boolean_t	audit_session_notify(mach_msg_header_t *msg);

boolean_t
audit_session_notify(mach_msg_header_t *msg)
{
	ipc_port_t port = (ipc_port_t)msg->msgh_remote_port;
	struct au_sentry *se;

	if (msg->msgh_id != MACH_NOTIFY_NO_SENDERS)
		return (FALSE);
	ip_lock(port);
	if (!ip_active(port) || ip_kotype(port) != IKOT_AU_SESSIONPORT) {
		ip_unlock(port);
		return (TRUE);
	}
	se = (struct au_sentry *)port->ip_kobject;
	ip_unlock(port);
	au_unref(se);
	return (TRUE);
}

/* The caller's Mach space, giving the process Mach state if it has none. */
static ipc_space_t
au_space(struct proc *p)
{

	if (p->p_machdata == NULL && mach_task_init_lazy(p) != 0)
		return (IS_NULL);
	return (mach_proc_task(p)->itk_space);
}

/* audit_session_join_internal: p goes to the session port names. */
static int
au_join_port(struct proc *p, ipc_port_t port, au_asid_t *asidp)
{
	struct au_sentry *se = NULL, *old;
	au_asid_t old_asid;

	*asidp = AU_DEFAUDITSID;
	if (IP_VALID(port)) {
		ip_lock(port);
		if (ip_active(port) && ip_kotype(port) == IKOT_AU_SESSIONPORT) {
			se = (struct au_sentry *)port->ip_kobject;
			au_ref(se);
		}
		ip_unlock(port);
	}
	if (se == NULL)
		return (EINVAL);
	PROC_LOCK(p);
	old_asid = p->p_ucred->cr_audit.ai_asid;
	PROC_UNLOCK(p);
	*asidp = se->se_auinfo.ai_asid;
	if (*asidp != old_asid) {
		au_set_cred(p, se, &se->se_auinfo.ai_mask);
		au_inc_procount(se);
		if ((old = au_find(old_asid)) != NULL) {
			au_dec_procount(old);
			au_unref(old);
		}
	}
	au_unref(se);
	return (0);
}

/* posix_spawn's PSPA_AU_SESSION (audit_session_spawnjoin); consumes port. */
int	mach_audit_session_spawnjoin(struct proc *p, ipc_port_t port);

int
mach_audit_session_spawnjoin(struct proc *p, ipc_port_t port)
{
	au_asid_t asid;
	int error;

	error = au_join_port(p, port, &asid);
	if (IP_VALID(port))
		ipc_port_release_send(port);
	return (error);
}

/*
 * The system calls, wired by darwin.ko. Each takes Darwin's register
 * arguments.
 */
static int
au_getaudit_addr_out(struct thread *td, void *uaddr, size_t len)
{
	struct d_auditinfo_addr d;
	struct auditinfo_addr aia;
	struct ucred *cred;

	cred = crhold(td->td_proc->p_ucred);
	au_cred_aia(cred, &aia);
	if (au_suser(cred) != 0) {	/* only root sees the masks */
		aia.ai_mask.am_success = ~0;
		aia.ai_mask.am_failure = ~0;
	}
	crfree(cred);
	au_to_darwin(&aia, &d);
	return (copyout(&d, uaddr, MIN(sizeof(d), len)));
}

/* getaudit_addr(auditinfo_addr, length) (357) */
int	mach_darwin_getaudit_addr(struct thread *td, void *argp);

int
mach_darwin_getaudit_addr(struct thread *td, void *argp)
{
	register_t *a = argp;

	return (au_getaudit_addr_out(td, (void *)a[0], (size_t)(int)a[1]));
}

/* setaudit_addr(auditinfo_addr, length) (358) */
int	mach_darwin_setaudit_addr(struct thread *td, void *argp);

int
mach_darwin_setaudit_addr(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct d_auditinfo_addr d;
	struct auditinfo_addr aia;
	size_t len = (size_t)(int)a[1];
	int error;

	memset(&d, 0, sizeof(d));
	if ((error = copyin((void *)a[0], &d, MIN(sizeof(d), len))) != 0)
		return (error);
	au_from_darwin(&d, &aia);
	if (aia.ai_termid.at_type != AU_IPv6 &&
	    aia.ai_termid.at_type != AU_IPv4)
		return (EINVAL);
	if (aia.ai_asid != AU_ASSIGN_ASID &&
	    (uint32_t)aia.ai_asid > ASSIGNED_ASID_MAX)
		return (EINVAL);
	if ((error = au_suser(td->td_ucred)) != 0)
		return (error);
	if (aia.ai_asid == AU_DEFAUDITSID)
		aia.ai_asid = AU_ASSIGN_ASID;
	if ((error = au_setaia(td, td->td_proc, &aia)) != 0)
		return (error);
	/* the ID it was given */
	if (aia.ai_asid == AU_ASSIGN_ASID)
		error = au_getaudit_addr_out(td, (void *)a[0], len);
	return (error);
}

/* getauid(auid) (353) */
int	mach_darwin_getauid(struct thread *td, void *argp);

int
mach_darwin_getauid(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct auditinfo_addr aia;
	struct ucred *cred;
	au_id_t id;

	cred = crhold(td->td_proc->p_ucred);
	au_cred_aia(cred, &aia);
	crfree(cred);
	id = aia.ai_auid;
	return (copyout(&id, (void *)a[0], sizeof(id)));
}

/* setauid(auid) (354) */
int	mach_darwin_setauid(struct thread *td, void *argp);

int
mach_darwin_setauid(struct thread *td, void *argp)
{
	register_t *a = argp;
	struct auditinfo_addr aia;
	struct ucred *cred;
	au_id_t id;
	int error;

	if ((error = copyin((void *)a[0], &id, sizeof(id))) != 0)
		return (error);
	if ((error = au_suser(td->td_ucred)) != 0)
		return (error);
	cred = crhold(td->td_proc->p_ucred);
	au_cred_aia(cred, &aia);
	aia.ai_mask = cred->cr_audit.ai_mask;
	crfree(cred);
	if (aia.ai_asid == AU_DEFAUDITSID)
		aia.ai_asid = AU_ASSIGN_ASID;
	aia.ai_auid = id;
	return (au_setaia(td, td->td_proc, &aia));
}

/* auditon(cmd, data, length) (351): the session commands */
int	mach_darwin_auditon(struct thread *td, void *argp);

int
mach_darwin_auditon(struct thread *td, void *argp)
{
	register_t *a = argp;
	int cmd = (int)a[0];
	void *data = (void *)a[1];
	size_t len = (size_t)(int)a[2];
	struct d_auditinfo_addr d;
	struct d_auditpinfo dp;
	struct d_auditpinfo_addr dpa;
	struct auditinfo_addr aia;
	struct au_sentry *se;
	struct ucred *cred;
	struct proc *p;
	uint64_t flags;
	int error, cond;
	int64_t cond64;

	switch (cmd) {
	case D_A_GETSINFO_ADDR:		/* no privilege */
		if (len != sizeof(d))
			return (EINVAL);
		if ((error = copyin(data, &d, sizeof(d))) != 0)
			return (error);
		if ((uint32_t)d.ai_asid > ASSIGNED_ASID_MAX ||
		    (se = au_find(d.ai_asid)) == NULL)
			return (EINVAL);
		aia = se->se_auinfo;
		au_unref(se);
		if (au_suser(td->td_ucred) != 0) {
			aia.ai_mask.am_success = ~0;
			aia.ai_mask.am_failure = ~0;
		}
		au_to_darwin(&aia, &d);
		return (copyout(&d, data, sizeof(d)));

	case D_A_GETSFLAGS:		/* one's own: no privilege */
		if (len != sizeof(flags))
			return (EINVAL);
		au_cred_aia(td->td_ucred, &aia);
		return (copyout(&aia.ai_flags, data, sizeof(flags)));

	case D_A_SETSFLAGS:		/* checked by the update rules */
		if (len != sizeof(flags))
			return (EINVAL);
		if ((error = copyin(data, &flags, sizeof(flags))) != 0)
			return (error);
		cred = crhold(td->td_proc->p_ucred);
		au_cred_aia(cred, &aia);
		crfree(cred);
		aia.ai_flags = flags;
		return (au_setaia(td, td->td_proc, &aia));
	}

	/* everything else needs root, as xnu */
	if ((error = au_suser(td->td_ucred)) != 0)
		return (error);

	switch (cmd) {
	case D_A_GETPINFO:
		if (len != sizeof(dp))
			return (EINVAL);
		if ((error = copyin(data, &dp, sizeof(dp))) != 0)
			return (error);
		if (dp.ap_pid < 1)
			return (EINVAL);
		if ((p = pfind(dp.ap_pid)) == NULL)
			return (ESRCH);
		cred = crhold(p->p_ucred);
		PROC_UNLOCK(p);
		au_cred_aia(cred, &aia);
		crfree(cred);
		if (aia.ai_termid.at_type == AU_IPv6)
			return (EINVAL);
		dp.ap_auid = aia.ai_auid;
		dp.ap_mask = aia.ai_mask;
		dp.ap_termid.machine = aia.ai_termid.at_addr[0];
		dp.ap_termid.port = (int32_t)aia.ai_termid.at_port;
		dp.ap_asid = aia.ai_asid;
		return (copyout(&dp, data, sizeof(dp)));

	case D_A_GETPINFO_ADDR:
		if (len != sizeof(dpa))
			return (EINVAL);
		if ((error = copyin(data, &dpa, sizeof(dpa))) != 0)
			return (error);
		if (dpa.ap_pid < 1)
			return (EINVAL);
		if ((p = pfind(dpa.ap_pid)) == NULL)
			return (ESRCH);
		cred = crhold(p->p_ucred);
		PROC_UNLOCK(p);
		au_cred_aia(cred, &aia);
		crfree(cred);
		au_to_darwin(&aia, &d);
		dpa.ap_auid = d.ai_auid;
		dpa.ap_mask = d.ai_mask;
		dpa.ap_termid = d.ai_termid;
		dpa.ap_asid = d.ai_asid;
		dpa.ap_flags = d.ai_flags;
		return (copyout(&dpa, data, sizeof(dpa)));

	case D_A_SETPMASK:
		if (len != sizeof(dp))
			return (EINVAL);
		if ((error = copyin(data, &dp, sizeof(dp))) != 0)
			return (error);
		if (dp.ap_pid < 1)
			return (EINVAL);
		if ((p = pfind(dp.ap_pid)) == NULL)
			return (ESRCH);
		cred = crhold(p->p_ucred);
		PROC_UNLOCK(p);
		au_cred_aia(cred, &aia);
		crfree(cred);
		aia.ai_mask = dp.ap_mask;
		if (aia.ai_asid == AU_DEFAUDITSID) {
			/* the default session isn't in the table */
			struct ucred *newcred = crget(), *oldcred;

			PROC_LOCK(p);
			oldcred = crcopysafe(p, newcred);
			newcred->cr_audit.ai_mask = dp.ap_mask;
			proc_set_cred(p, newcred);
			PROC_UNLOCK(p);
			crfree(oldcred);
			return (0);
		}
		return (au_setaia(td, p, &aia));

	case D_A_OLDGETCOND:
	case D_A_GETCOND:
		cond = audit_trail_enabled && !audit_trail_suspended ?
		    AUC_AUDITING : AUC_NOAUDIT;
		if (len == sizeof(cond64)) {
			cond64 = cond;
			return (copyout(&cond64, data, sizeof(cond64)));
		}
		if (len != sizeof(cond))
			return (EINVAL);
		return (copyout(&cond, data, sizeof(cond)));

	default:
		return (EINVAL);
	}
}

/* audit_session_self() (428): a send right for one's session */
int	mach_darwin_audit_session_self(struct thread *td, void *argp);

int
mach_darwin_audit_session_self(struct thread *td, void *argp __unused)
{
	struct au_sentry *se;
	ipc_space_t space;
	ipc_port_t port;
	struct ucred *cred;

	td->td_retval[0] = 0;		/* MACH_PORT_NULL */
	cred = crhold(td->td_proc->p_ucred);
	se = au_find(cred->cr_audit.ai_asid);
	if (se == NULL) {		/* the default session */
		crfree(cred);
		return (EINVAL);
	}
	/* joiners take this process's masks */
	if (se->se_port == IP_NULL)
		se->se_auinfo.ai_mask = cred->cr_audit.ai_mask;
	crfree(cred);
	if ((space = au_space(td->td_proc)) == IS_NULL ||
	    (port = au_mksend(se)) == IP_NULL) {
		au_unref(se);
		return (ENOMEM);
	}
	td->td_retval[0] = ipc_port_copyout_send(port, space);
	au_unref(se);
	return (0);
}

/* audit_session_port(asid, portnamep) (432) */
int	mach_darwin_audit_session_port(struct thread *td, void *argp);

int
mach_darwin_audit_session_port(struct thread *td, void *argp)
{
	register_t *a = argp;
	au_asid_t asid = (au_asid_t)a[0];
	struct au_sentry *se;
	struct ucred *cred;
	ipc_space_t space;
	ipc_port_t port;
	mach_port_name_t name;
	int error;

	if (asid != -1 && (uint32_t)asid > ASSIGNED_ASID_MAX)
		return (EINVAL);
	cred = crhold(td->td_proc->p_ucred);
	if (asid == -1 || asid == cred->cr_audit.ai_asid) {
		/* one's own: no privilege */
		se = au_find(cred->cr_audit.ai_asid);
		if (se == NULL) {
			crfree(cred);
			return (EINVAL);
		}
	} else {
		if ((error = au_suser(cred)) != 0) {
			crfree(cred);
			return (error);
		}
		if ((se = au_find(asid)) == NULL) {
			crfree(cred);
			return (EINVAL);
		}
	}
	if (se->se_port == IP_NULL)
		se->se_auinfo.ai_mask = cred->cr_audit.ai_mask;
	crfree(cred);
	if ((space = au_space(td->td_proc)) == IS_NULL ||
	    (port = au_mksend(se)) == IP_NULL) {
		au_unref(se);
		return (ENOMEM);
	}
	name = ipc_port_copyout_send(port, space);
	au_unref(se);
	if (!MACH_PORT_NAME_VALID(name))
		return (EINVAL);
	if ((error = copyout(&name, (void *)a[1], sizeof(name))) != 0)
		(void)mach_port_deallocate(space, name);
	return (error);
}

/* audit_session_join(port) (429): the session's ID */
int	mach_darwin_audit_session_join(struct thread *td, void *argp);

int
mach_darwin_audit_session_join(struct thread *td, void *argp)
{
	register_t *a = argp;
	ipc_space_t space;
	ipc_object_t obj = IO_NULL;
	au_asid_t asid;
	int error;

	td->td_retval[0] = AU_DEFAUDITSID;
	if ((space = au_space(td->td_proc)) == IS_NULL ||
	    ipc_object_copyin(space, (mach_port_name_t)a[0],
	    MACH_MSG_TYPE_COPY_SEND, &obj) != KERN_SUCCESS)
		return (EINVAL);
	error = au_join_port(td->td_proc, (ipc_port_t)obj, &asid);
	ipc_port_release_send((ipc_port_t)obj);
	if (error == 0)
		td->td_retval[0] = asid;
	return (error);
}

/* audit_session_procnew / procexit, for every process */
static void
au_fork(void *arg __unused, struct proc *p1 __unused, struct proc *p2,
    int flags __unused)
{
	struct au_sentry *se;

	if (p2->p_ucred->cr_audit.ai_asid == AU_DEFAUDITSID)
		return;
	if ((se = au_find(p2->p_ucred->cr_audit.ai_asid)) != NULL) {
		au_inc_procount(se);
		au_unref(se);
	}
}

static void
au_exit(void *arg __unused, struct proc *p)
{
	struct au_sentry *se;

	if (p->p_ucred->cr_audit.ai_asid == AU_DEFAUDITSID)
		return;
	if ((se = au_find(p->p_ucred->cr_audit.ai_asid)) != NULL) {
		au_dec_procount(se);
		au_unref(se);
	}
}

static void
au_sysinit(void *arg __unused)
{
	int i;

	for (i = 0; i < AU_HASH_SIZE; i++)
		LIST_INIT(&au_buckets[i]);
	rw_init(&au_lock, "mach audit sessions");
	sx_init(&au_port_lock, "mach audit session port");
	sx_init(&au_login_lock, "mach audit login session");
	au_fork_tag = EVENTHANDLER_REGISTER(process_fork, au_fork, NULL,
	    EVENTHANDLER_PRI_ANY);
	au_exit_tag = EVENTHANDLER_REGISTER(process_exit, au_exit, NULL,
	    EVENTHANDLER_PRI_ANY);
}

/*
 * mach.ko unloads only with no Mach state left, so no session has a port;
 * sessions FreeBSD processes are still in are forgotten (their asid then
 * names no session).
 */
static void
au_sysuninit(void *arg __unused)
{
	struct au_sentry *se;
	int i;

	EVENTHANDLER_DEREGISTER(process_fork, au_fork_tag);
	EVENTHANDLER_DEREGISTER(process_exit, au_exit_tag);
	for (i = 0; i < AU_HASH_SIZE; i++) {
		while ((se = LIST_FIRST(&au_buckets[i])) != NULL) {
			LIST_REMOVE(se, se_link);
			free(se, M_MACH_AU_SESSION);
		}
	}
	sx_destroy(&au_login_lock);
	sx_destroy(&au_port_lock);
	rw_destroy(&au_lock);
}
SYSINIT(mach_audit, SI_SUB_KLD, SI_ORDER_FIRST, au_sysinit, NULL);
SYSUNINIT(mach_audit, SI_SUB_KLD, SI_ORDER_FIRST, au_sysuninit, NULL);
