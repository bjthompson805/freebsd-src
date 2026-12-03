.PATH: ${SRCTOP}/sys/compat/darwin

KMOD=	darwin
SRCS=	darwin_commpage.c \
	darwin_file.c \
	darwin_proc.c \
	darwin_pthread.c \
	darwin_signal.c \
	darwin_sysvec.c \
	darwin_ulock.c \
	imgact_macho.c \
	vnode_if.h

.include <bsd.kmod.mk>
