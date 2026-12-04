.PATH: ${SRCTOP}/sys/compat/darwin

KMOD=	darwin
SRCS=	darwin_commpage.c \
	darwin_cs.c \
	darwin_file.c \
	darwin_ioctl.c \
	darwin_kevent.c \
	darwin_proc.c \
	darwin_procinfo.c \
	darwin_psem.c \
	darwin_psynch.c \
	darwin_psynch_glue.c \
	darwin_pthread.c \
	darwin_signal.c \
	darwin_route.c \
	darwin_setattr.c \
	darwin_socket.c \
	darwin_spawn.c \
	darwin_sysctl.c \
	darwin_sysvec.c \
	darwin_ulock.c \
	darwin_workq.c \
	darwin_xattr.c \
	imgact_macho.c \
	vnode_if.h

# Apple's libpthread kern_synch.c, kept close to its text: its %llx for
# uint64_t and unused counters are harmless on LP64.
CWARNFLAGS.darwin_psynch.c=	-Wno-format -Wno-unused-but-set-variable

.include <bsd.kmod.mk>
