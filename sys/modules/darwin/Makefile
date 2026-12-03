.PATH: ${SRCTOP}/sys/compat/darwin

KMOD=	darwin
SRCS=	darwin_commpage.c \
	darwin_file.c \
	darwin_proc.c \
	darwin_pthread.c \
	darwin_sysvec.c \
	imgact_macho.c \
	vnode_if.h

.include <bsd.kmod.mk>
