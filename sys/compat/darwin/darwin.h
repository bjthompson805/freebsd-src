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
int	darwin_errno(int error);
/* A Darwin errno with no FreeBSD counterpart, returned as is */
#define	DARWIN_ERRNO(e)		(0x10000 + (e))
#define	D_EBADEXEC		DARWIN_ERRNO(85)	/* bad executable */

/* darwin_socket.c */
int	darwin_socket(struct thread *, void *);
int	darwin_socketpair(struct thread *, void *);
int	darwin_bind(struct thread *, void *);
int	darwin_connect(struct thread *, void *);
int	darwin_accept(struct thread *, void *);
int	darwin_getsockname(struct thread *, void *);
int	darwin_getpeername(struct thread *, void *);
int	darwin_sendto(struct thread *, void *);
int	darwin_recvfrom(struct thread *, void *);
int	darwin_sendmsg(struct thread *, void *);
int	darwin_recvmsg(struct thread *, void *);
int	darwin_setsockopt(struct thread *, void *);
int	darwin_getsockopt(struct thread *, void *);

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
int	darwin_pipe(struct thread *, void *);
int	darwin_csops(struct thread *, void *);
int	darwin_chmod_extended(struct thread *, void *);
int	darwin_fchmod_extended(struct thread *, void *);
int	darwin_csops_audittoken(struct thread *, void *);
int	darwin_csrctl(struct thread *, void *);
int	darwin_gethostuuid(struct thread *, void *);
int	darwin_shm_open(struct thread *, void *);
int	darwin_shm_unlink(struct thread *, void *);
/* darwin_psem.c */
int	darwin_sem_open(struct thread *, void *);
int	darwin_sem_close(struct thread *, void *);
int	darwin_sem_unlink(struct thread *, void *);
int	darwin_sem_wait(struct thread *, void *);
int	darwin_sem_trywait(struct thread *, void *);
int	darwin_sem_post(struct thread *, void *);
bool	darwin_psem_busy(void);
int	darwin_fsgetpath(struct thread *, void *);
int	darwin_getattrlist(struct thread *, void *);
/* darwin_setattr.c: file flags and setattrlist */
uint32_t darwin_flags_out(u_long flags);
int	darwin_chflags(struct thread *, void *);
int	darwin_fchflags(struct thread *, void *);
int	darwin_setattrlist(struct thread *, void *);
int	darwin_fsetattrlist(struct thread *, void *);
int	darwin_setattrlistat(struct thread *, void *);
int	darwin_mremap_encrypted(struct thread *, void *);
int	darwin_statfs64(struct thread *, void *);
int	darwin_fstatfs64(struct thread *, void *);
int	darwin_getfsstat64(struct thread *, void *);
int	darwin_getdirentries64(struct thread *, void *);
int	darwin_faccessat(struct thread *, void *);
int	darwin_fchmodat(struct thread *, void *);
int	darwin_fchownat(struct thread *, void *);
int	darwin_linkat(struct thread *, void *);
int	darwin_unlinkat(struct thread *, void *);
int	darwin_readlinkat(struct thread *, void *);
int	darwin_symlinkat(struct thread *, void *);
int	darwin_mkdirat(struct thread *, void *);
int	darwin_renameat(struct thread *, void *);
int	darwin_utimes(struct thread *, void *);
int	darwin_futimes(struct thread *, void *);
int	darwin_select(struct thread *, void *);
int	darwin_pathconf(struct thread *, void *);
int	darwin_fpathconf(struct thread *, void *);
int	darwin_stat64_extended(struct thread *, void *);
int	darwin_lstat64_extended(struct thread *, void *);
int	darwin_fstat64_extended(struct thread *, void *);
int	darwin_gettid(struct thread *, void *);
int	darwin_pselect(struct thread *, void *);

/* darwin_route.c */
int	darwin_sysctl_route(struct thread *, const int *, u_int, void *,
	    void *, void *);

/* darwin_xattr.c */
int	darwin_getxattr(struct thread *, void *);
int	darwin_fgetxattr(struct thread *, void *);
int	darwin_setxattr(struct thread *, void *);
int	darwin_fsetxattr(struct thread *, void *);
int	darwin_removexattr(struct thread *, void *);
int	darwin_fremovexattr(struct thread *, void *);
int	darwin_listxattr(struct thread *, void *);
int	darwin_flistxattr(struct thread *, void *);

/*
 * Darwin's LP64 struct timeval: tv_sec long, tv_usec int (__darwin_suseconds_t),
 * then 4 bytes of padding, which a caller can leave uninitialized.
 */
struct darwin_timeval {
	int64_t		tv_sec;
	int32_t		tv_usec;
	int32_t		tv_pad;
};
struct timeval;
int	darwin_timeval_in(const void *uaddr, struct timeval *tv);
void	darwin_timeval_out(const struct timeval *tv, struct darwin_timeval *dtv);

/* darwin_ioctl.c */
int	darwin_ioctl(struct thread *, void *);

/* darwin_pthread.c */
void	darwin_pthread_init(void);
void	darwin_pthread_fini(void);
void	darwin_pdata_exec(struct proc *p);
void	darwin_pdata_set_strings(struct proc *p, uint64_t addr, size_t len,
	    int argc);
int	darwin_pdata_strings(struct proc *p, uint64_t *addr, size_t *len,
	    int *argc);
uint32_t darwin_pdata_dirty(struct proc *p, uint32_t set, uint32_t clear);
int	darwin_pdata_pcontrol(struct proc *p, int set, int value);
struct darwin_csblob;
void	darwin_pdata_set_cs(struct proc *p, uint32_t flags,
	    struct darwin_csblob *cs, uint64_t textoff);
uint32_t darwin_pdata_cs(struct proc *p, struct darwin_csblob **csp,
	    uint64_t *textoff);
void	darwin_pdata_csflags(struct proc *p, uint32_t clear, uint32_t set,
	    uint32_t *oldp);
int	darwin_pdata_csflags_valid(struct proc *p, uint32_t set);

/* darwin_cs.c: code signatures and csops */
struct ucred;
struct vnode;
int	darwin_cs_load(struct vnode *vp, struct ucred *cred, uint64_t off,
	    uint32_t size, struct darwin_csblob **csp);
uint32_t darwin_cs_flags(const struct darwin_csblob *cs);
uint32_t darwin_cs_exec_flags(uint32_t oldflags,
	    const struct darwin_csblob *cs);
void	darwin_cs_hold(struct darwin_csblob *cs);
void	darwin_cs_rele(struct darwin_csblob *cs);
/* darwin_procinfo.c: proc_info beyond the caller's own path and regions */
int	darwin_procinfo(struct thread *, void *);
int	darwin_bsdthread_register(struct thread *, void *);
int	darwin_bsdthread_ctl(struct thread *, void *);
int	darwin_sigaction(struct thread *, void *);
int	darwin_semwait_signal(struct thread *, void *);

bool	darwin_sig_tramp(struct proc *p, uint64_t *trampp, uint64_t *tokenp);
int	darwin_bsdthread_create(struct thread *, void *);
int	darwin_bsdthread_terminate(struct thread *, void *);
int	darwin_pthread_kill(struct thread *, void *);
int	darwin_disable_threadsignal(struct thread *, void *);
void	darwin_cancel_init(void);
bool	darwin_thread_canceled(struct thread *td);
void	*darwin_proc_get_pthhash(struct proc *p);
bool	darwin_proc_set_pthhash(struct proc *p, void *h);

bool	darwin_wq_params(struct proc *p, uint64_t *wqthreadp, int *pthsizep,
	    uint32_t *tsd_offsetp);
void	*darwin_proc_get_wq(struct proc *p);
bool	darwin_proc_set_wq(struct proc *p, void *wq);

/* darwin_kevent.c */
int	darwin_kqueue(struct thread *, void *);
int	darwin_kevent(struct thread *, void *);
int	darwin_kevent64(struct thread *, void *);
int	darwin_kevent_qos(struct thread *, void *);
uint64_t darwin_mach_time_now(void);		/* darwin_psynch_glue.c */
int	darwin_thread_switch(struct thread *, void *);	/* darwin_pthread.c */
int	darwin_swtch_pri(struct thread *, void *);	/* darwin_pthread.c */

/* darwin_workq.c */
void	darwin_workq_init(void);
void	darwin_workq_free(void *wq);
void	darwin_workq_thread_exit(struct thread *td);
int	darwin_workq_allow_kill(struct thread *td, int enable);
bool	darwin_workq_kill_denied(struct proc *p, lwpid_t tid);
int	darwin_workq_open(struct thread *, void *);
int	darwin_workq_kernreturn(struct thread *, void *);

/* darwin_psynch_glue.c, darwin_psynch.c */
void	darwin_psynch_init(void);
void	darwin_psynch_fini(void);
void	darwin_psynch_thread_exit(struct thread *td);
void	darwin_psynch_proc_exit(struct proc *p);
void	_pth_proc_hashdelete(struct proc *p);
int	darwin_psynch_mutexwait(struct thread *, void *);
int	darwin_psynch_mutexdrop(struct thread *, void *);
int	darwin_psynch_cvbroad(struct thread *, void *);
int	darwin_psynch_cvsignal(struct thread *, void *);
int	darwin_psynch_cvwait(struct thread *, void *);
int	darwin_psynch_cvclrprepost(struct thread *, void *);
int	darwin_psynch_rw_rdlock(struct thread *, void *);
int	darwin_psynch_rw_longrdlock(struct thread *, void *);
int	darwin_psynch_rw_wrlock(struct thread *, void *);
int	darwin_psynch_rw_yieldwrlock(struct thread *, void *);
int	darwin_psynch_rw_unlock(struct thread *, void *);
int	darwin_psynch_rw_unlock2(struct thread *, void *);
int	darwin_psynch_rw_nothing(struct thread *, void *);
bool	darwin_syscall_canceled(struct thread *td, u_int code);
int	darwin_pthread_markcancel(struct thread *, void *);
int	darwin_pthread_canceled(struct thread *, void *);

/* darwin_signal.c */
struct ksiginfo;
struct __sigset;
void	darwin_sendsig(void (*catcher)(int), struct ksiginfo *ksi,
	    struct __sigset *mask);
int	darwin_sigreturn(struct thread *, void *);
int	darwin_trapsignal(struct thread *td, struct ksiginfo *ksi);
/* mach_exception.c (mach.ko) */
int	mach_exception_triage(int exception, int64_t code, int64_t subcode);

/* darwin_ulock.c */
void	darwin_ulock_init(void);
void	darwin_ulock_fini(void);
int	darwin_ulock_wait(struct thread *, void *);
int	darwin_ulock_wait2(struct thread *, void *);
int	darwin_ulock_wake(struct thread *, void *);

/*
 * From mach.ko (compat/mach/mach_semaphore.c, mach_darwin.c), which
 * darwin.ko depends on; darwin.ko includes no Mach headers, so a port
 * name is spelled out here (sys/mach/port.h). The flags must match
 * mach_semaphore.c's SEMA_WAIT_*.
 */
typedef uint32_t mach_port_name_t;
#define	MACH_PORT_NAME_NULL	0
#define	DARWIN_SEMA_WAIT_SIGNAL	0x1
#define	DARWIN_SEMA_WAIT_TIMED	0x2
int	semaphore_wait_names(uint32_t wait_name, uint32_t signal_name,
	    int flags, unsigned int sec, int nsec);
int	semaphore_signal_internal_trap(mach_port_name_t name);
int	mach_darwin_thread_port(struct thread *td, mach_port_name_t *namep);
int	mach_darwin_port_to_thread(mach_port_name_t name, pid_t *pidp,
	    lwpid_t *tidp);
int	mach_darwin_port_deallocate(mach_port_name_t name);
/* mach_thread_act.c: thread_info's dispatch queue address (darwin_pthread.c) */
extern uint64_t	(*mach_thread_dispatch_qaddr_hook)(struct proc *p,
		    uint64_t thread_handle);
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
int	darwin_fork(struct thread *, void *);
int	darwin_vfork(struct thread *, void *);
int	darwin_wait4(struct thread *, void *);
int	darwin_getrusage(struct thread *, void *);
int	darwin_sigpending(struct thread *, void *);
int	darwin_sigsuspend(struct thread *, void *);
int	darwin_setitimer(struct thread *, void *);
int	darwin_getitimer(struct thread *, void *);
int	darwin_reboot(struct thread *, void *);
int	darwin_ptrace(struct thread *, void *);
int	darwin_waitid(struct thread *, void *);
/* darwin_spawn.c */
int	darwin_posix_spawn(struct thread *, void *);
/* darwin_file.c: Darwin open flags, as darwin_open translates them */
int	darwin_spawn_oflags(int);
/* mach_traps.c (mach.ko): posix_spawn port actions, applied to p's task */
int	mach_spawn_port_actions(struct proc *p, const void *acts, int count,
	    int proctype);
/* mach_traps.c (mach.ko): target names the caller's own task */
int	mach_darwin_task_is_self(mach_port_name_t target);
/* mach_task_ident.c (mach.ko): pid_for_task */
int	mach_darwin_pid_for_task(struct thread *, void *);
/* mach_syscall_wire.c (mach.ko): mach_msg_overwrite_trap */
int	mach_darwin_msg_overwrite(struct thread *, void *);
/* mach_traps.c (mach.ko): thread_get_special_reply_port */
mach_port_name_t	mach_darwin_special_reply_port(void);
/* mach_audit.c (mach.ko): audit sessions, as xnu */
int	mach_darwin_auditon(struct thread *, void *);
int	mach_darwin_getauid(struct thread *, void *);
int	mach_darwin_setauid(struct thread *, void *);
int	mach_darwin_getaudit_addr(struct thread *, void *);
int	mach_darwin_setaudit_addr(struct thread *, void *);
int	mach_darwin_audit_session_self(struct thread *, void *);
int	mach_darwin_audit_session_join(struct thread *, void *);
int	mach_darwin_audit_session_port(struct thread *, void *);
int	mach_audit_session_join_login(struct proc *);
/* ipc_pset.c (mach.ko): kevent_qos's data_out buffer for EVFILT_MACHPORT */
int	mach_kevent_data_begin(uint64_t out, uint64_t size);
uint64_t	mach_kevent_data_end(void);
/* darwin_sysctl.c */
int	darwin_sysctl(struct thread *, void *);
int	darwin_sysctlbyname(struct thread *, void *);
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
