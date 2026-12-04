/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Darwin sysctl(2) (202) and sysctlbyname (274): the kern.*, hw.* and
 * machdep.cpu.* entries Darwin programs read, answered from a table.  Names,
 * numbers and types are xnu's (bsd/kern/kern_mib.c, kern_sysctl.c,
 * bsd/dev/arm/sysctl.c; sysctl.h in the SDK), and so is the size rule: a
 * 64-bit value read into a 4-byte buffer is returned as an int.
 *
 * The values are the macOS 27 stub's (the stub FreeBSD boots from) for the
 * OS identity, this Mac's (Apple M5, Mac17,4, J815) for the hardware, and
 * FreeBSD's where the answer describes what the running kernel provides:
 * CPU and memory counts, limits, page size, timebase, hostname, boot time.
 * Features FreeBSD doesn't support for user programs read as 0 (SME, MTE,
 * arm64e).  Sources: m1n1-env tools/wow/darwin/identity/README.md.
 *
 * Names not in the table are refused with ENOENT (logged with
 * compat.darwin.debug), not passed to FreeBSD's sysctl, whose answers have
 * FreeBSD's layouts; only this port's own mach.* and compat.darwin.* names
 * (no Darwin sysctl has those), and drm-kmod's hw.dri.* for reading (the
 * native libdrm's device table), go to FreeBSD's sysctlbyname.  xnu numbers OID_AUTO entries from 100 at boot; here
 * they are {top, DARWIN_SYSCTL_AUTO + table index}, which sysctlnametomib
 * ({0,3}) returns.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/file.h>
#include <sys/jail.h>
#include <sys/malloc.h>
#include <sys/proc.h>
#include <sys/ptrace.h>
#include <sys/smp.h>
#include <sys/syslimits.h>
#include <sys/sysproto.h>
#include <sys/time.h>
#include <sys/vnode.h>

#include <vm/vm.h>
#include <vm/vm_param.h>
#include <vm/pmap.h>
#include <vm/vm_map.h>

#include <machine/armreg.h>

#include <compat/darwin/darwin.h>

/* xnu bsd/sys/sysctl.h */
#define	D_CTL_UNSPEC		0
#define	D_CTL_KERN		1
#define	D_CTL_HW		6
#define	D_CTL_MACHDEP		7
#define	D_SYSCTL_NAME2OID	3	/* {0,3}: name to MIB */
#define	D_MAXPATHLEN		1024

#define	DARWIN_SYSCTL_AUTO	0x1000

enum { DS_INT = 1, DS_QUAD, DS_STR, DS_OPAQUE };

/* Values taken from FreeBSD at the time of the call. */
enum {
	DV_CONST = 0,
	DV_NCPU,		/* mp_ncpus */
	DV_MEMSIZE,		/* real memory */
	DV_PAGESIZE,
	DV_TBFREQ,		/* CNTFRQ_EL0, the mach_absolute_time rate */
	DV_MAXPROC,
	DV_MAXFILES,
	DV_MAXFILESPERPROC,
	DV_ARGMAX,
	DV_HOSTNAME,
	DV_BOOTTIME,
	DV_USRSTACK,
	DV_CAPS,		/* hw.optional.arm.caps, from the FEAT_ flags */
};

struct darwin_sysctl_ent {
	const char	*name;
	int		top;
	int		nr;		/* 0: OID_AUTO */
	int		type;
	int		src;
	int64_t		val;
	const char	*str;
	int		cap;		/* hw.optional.arm.caps bit, or -1 */
};

#define	K(n, nr, t, src, v, s)	{ "kern." n, D_CTL_KERN, nr, t, src, v, s, -1 }
#define	H(n, nr, t, src, v, s)	{ "hw." n, D_CTL_HW, nr, t, src, v, s, -1 }
#define	M(n, t, src, v, s)	{ "machdep.cpu." n, D_CTL_MACHDEP, 0, t, src, v, s, -1 }
/* hw.optional.<n>: an int flag; FEAT_ flags also set their bit in caps. */
#define	O(n, v)			{ "hw.optional." n, D_CTL_HW, 0, DS_INT, DV_CONST, v, NULL, -1 }
#define	A(n, v, bit)		{ "hw.optional.arm." n, D_CTL_HW, 0, DS_INT, DV_CONST, v, NULL, bit }

/*
 * xnu's version string for kern.version: the stub kernelcache's
 * "@(#)VERSION:" string, without the prefix.
 */
#define	D_STUB_VERSION	"Darwin Kernel Version 27.2.0: Wed Oct 14 23:48:06 " \
	"PDT 2026; root:xnu-13432.41.4~25/RELEASE_ARM64_T8142"

static const struct darwin_sysctl_ent darwin_sysctls[] = {
	/* OS: the macOS 27 stub (kernelcache, SystemVersion.plist) */
	K("ostype",		1,  DS_STR,  DV_CONST, 0, "Darwin"),
	K("osrelease",		2,  DS_STR,  DV_CONST, 0, "27.2.0"),
	K("osrevision",		3,  DS_INT,  DV_CONST, 199506, NULL),
	K("version",		4,  DS_STR,  DV_CONST, 0, D_STUB_VERSION),
	K("osversion",		65, DS_STR,  DV_CONST, 0, "26B131"),
	K("osproductversion",	0,  DS_STR,  DV_CONST, 0, "27.2.1"),
	K("iossupportversion",	0,  DS_STR,  DV_CONST, 0, "27.2"),
	K("osreleasetype",	0,  DS_STR,  DV_CONST, 0, "User"),
	K("posix1version",	17, DS_INT,  DV_CONST, 200112, NULL),
	/* xnu kern_sysctl.c: the constant NGROUPS_MAX (16) */
	K("ngroups",		18, DS_INT,  DV_CONST, 16, NULL),
	/* Set once by launchd in xnu; 0 (unset) until then, as here. */
	K("osvariant_status",	0,  DS_QUAD, DV_CONST, 0, NULL),
	K("secure_kernel",	0,  DS_INT,  DV_CONST, 0, NULL),
	/* no boot-args to report (my choice); launchd reads it for -v, -s */
	K("bootargs",		0,  DS_STR,  DV_CONST, 0, ""),
	/* FreeBSD's limits and state */
	K("maxproc",		6,  DS_INT,  DV_MAXPROC, 0, NULL),
	K("maxfiles",		7,  DS_INT,  DV_MAXFILES, 0, NULL),
	K("argmax",		8,  DS_INT,  DV_ARGMAX, 0, NULL),
	K("hostname",		10, DS_STR,  DV_HOSTNAME, 0, NULL),
	K("boottime",		21, DS_OPAQUE, DV_BOOTTIME, 0, NULL),
	K("maxfilesperproc",	29, DS_INT,  DV_MAXFILESPERPROC, 0, NULL),
	K("usrstack64",		59, DS_QUAD, DV_USRSTACK, 0, NULL),

	/* Machine: this Mac's ADT (root model, compatible) and macOS */
	H("machine",		1,  DS_STR,  DV_CONST, 0, "arm64"),
	H("model",		2,  DS_STR,  DV_CONST, 0, "Mac17,4"),
	H("target",		26, DS_STR,  DV_CONST, 0, "J815AP"),
	H("product",		27, DS_STR,  DV_CONST, 0, "Mac17,4"),
	H("targettype",		0,  DS_STR,  DV_CONST, 0, "J815"),
	H("byteorder",		4,  DS_INT,  DV_CONST, 1234, NULL),
	H("cputype",		0,  DS_INT,  DV_CONST, 0x0100000c, NULL),
	/* CPU_SUBTYPE_ARM64_ALL: macOS says arm64e (2), not run here */
	H("cpusubtype",		0,  DS_INT,  DV_CONST, 0, NULL),
	H("cpufamily",		0,  DS_INT,  DV_CONST, 492472296, NULL),
	H("cpusubfamily",	0,  DS_INT,  DV_CONST, 2, NULL),
	H("cpu64bit_capable",	0,  DS_INT,  DV_CONST, 1, NULL),
	H("packages",		0,  DS_INT,  DV_CONST, 1, NULL),
	H("ephemeral_storage",	0,  DS_INT,  DV_CONST, 0, NULL),
	H("cachelinesize",	0,  DS_QUAD, DV_CONST, 128, NULL),
	H("cachelinesize_compat", 16, DS_INT, DV_CONST, 128, NULL),
	H("l1icachesize",	0,  DS_QUAD, DV_CONST, 131072, NULL),
	H("l1icachesize_compat", 17, DS_INT, DV_CONST, 131072, NULL),
	H("l1dcachesize",	0,  DS_QUAD, DV_CONST, 65536, NULL),
	H("l1dcachesize_compat", 18, DS_INT, DV_CONST, 65536, NULL),
	H("l2cachesize",	0,  DS_QUAD, DV_CONST, 6291456, NULL),
	H("l2cachesize_compat",	20, DS_INT,  DV_CONST, 6291456, NULL),
	H("nperflevels",	0,  DS_INT,  DV_CONST, 2, NULL),
	H("perflevel0.physicalcpu",	0, DS_INT, DV_CONST, 4, NULL),
	H("perflevel0.physicalcpu_max",	0, DS_INT, DV_CONST, 4, NULL),
	H("perflevel0.logicalcpu",	0, DS_INT, DV_CONST, 4, NULL),
	H("perflevel0.logicalcpu_max",	0, DS_INT, DV_CONST, 4, NULL),
	H("perflevel0.l1icachesize",	0, DS_INT, DV_CONST, 196608, NULL),
	H("perflevel0.l1dcachesize",	0, DS_INT, DV_CONST, 131072, NULL),
	H("perflevel0.l2cachesize",	0, DS_INT, DV_CONST, 16777216, NULL),
	H("perflevel0.cpusperl2",	0, DS_INT, DV_CONST, 4, NULL),
	H("perflevel0.name",		0, DS_STR, DV_CONST, 0, "Super"),
	H("perflevel1.physicalcpu",	0, DS_INT, DV_CONST, 6, NULL),
	H("perflevel1.physicalcpu_max",	0, DS_INT, DV_CONST, 6, NULL),
	H("perflevel1.logicalcpu",	0, DS_INT, DV_CONST, 6, NULL),
	H("perflevel1.logicalcpu_max",	0, DS_INT, DV_CONST, 6, NULL),
	H("perflevel1.l1icachesize",	0, DS_INT, DV_CONST, 131072, NULL),
	H("perflevel1.l1dcachesize",	0, DS_INT, DV_CONST, 65536, NULL),
	H("perflevel1.l2cachesize",	0, DS_INT, DV_CONST, 6291456, NULL),
	H("perflevel1.cpusperl2",	0, DS_INT, DV_CONST, 6, NULL),
	H("perflevel1.name",		0, DS_STR, DV_CONST, 0, "Efficiency"),

	/* What FreeBSD runs with */
	H("ncpu",		3,  DS_INT,  DV_NCPU, 0, NULL),
	H("activecpu",		25, DS_INT,  DV_NCPU, 0, NULL),
	H("physicalcpu",	0,  DS_INT,  DV_NCPU, 0, NULL),
	H("physicalcpu_max",	0,  DS_INT,  DV_NCPU, 0, NULL),
	H("logicalcpu",		0,  DS_INT,  DV_NCPU, 0, NULL),
	H("logicalcpu_max",	0,  DS_INT,  DV_NCPU, 0, NULL),
	H("memsize",		24, DS_QUAD, DV_MEMSIZE, 0, NULL),
	H("pagesize",		0,  DS_QUAD, DV_PAGESIZE, 0, NULL),
	H("pagesize_compat",	7,  DS_INT,  DV_PAGESIZE, 0, NULL),
	H("tbfrequency",	0,  DS_QUAD, DV_TBFREQ, 0, NULL),
	H("tbfrequency_compat",	23, DS_INT,  DV_TBFREQ, 0, NULL),
	M("core_count",		DS_INT,  DV_NCPU, 0, NULL),
	M("thread_count",	DS_INT,  DV_NCPU, 0, NULL),
	M("cores_per_package",	DS_INT,  DV_NCPU, 0, NULL),
	M("logical_per_package", DS_INT, DV_NCPU, 0, NULL),
	M("brand_string",	DS_STR,  DV_CONST, 0, "Apple M5"),

	/*
	 * CPU features: macOS's values; bits from xnu
	 * osfmk/arm/cpu_capabilities_public.h.  SME and MTE read 0: FreeBSD
	 * 15.1 keeps no SME (ZA/streaming) state and has no tagged memory.
	 */
	O("floatingpoint",	1),
	O("neon",		1),
	O("neon_hpfp",		1),
	O("neon_fp16",		1),
	O("armv8_crc32",	1),
	O("armv8_gpi",		1),
	O("armv8_1_atomics",	1),
	O("armv8_2_fhm",	1),
	O("armv8_2_sha512",	1),
	O("armv8_2_sha3",	1),
	O("armv8_3_compnum",	1),
	/* Hardware debug registers are reached through Mach debug state, not
	 * provided by darwin.ko. */
	O("watchpoint",		0),
	O("breakpoint",		0),
	O("ucnormal_mem",	1),
	O("arm64",		1),
	A("FEAT_FlagM",		1, 0),
	A("FEAT_FlagM2",	1, 1),
	A("FEAT_FHM",		1, 2),
	A("FEAT_DotProd",	1, 3),
	A("FEAT_SHA3",		1, 4),
	A("FEAT_RDM",		1, 5),
	A("FEAT_LSE",		1, 6),
	A("FEAT_SHA256",	1, 7),
	A("FEAT_SHA512",	1, 8),
	A("FEAT_SHA1",		1, 9),
	A("FEAT_AES",		1, 10),
	A("FEAT_PMULL",		1, 11),
	A("FEAT_SPECRES",	0, 12),
	A("FEAT_SB",		1, 13),
	A("FEAT_FRINTTS",	1, 14),
	A("FEAT_LRCPC",		1, 15),
	A("FEAT_LRCPC2",	1, 16),
	A("FEAT_FCMA",		1, 17),
	A("FEAT_JSCVT",		1, 18),
	A("FEAT_PAuth",		1, 19),
	A("FEAT_PAuth2",	1, 20),
	A("FEAT_FPAC",		1, 21),
	A("FEAT_DPB",		1, 22),
	A("FEAT_DPB2",		1, 23),
	A("FEAT_BF16",		1, 24),
	A("FEAT_I8MM",		1, 25),
	A("FEAT_WFxT",		1, 26),
	A("FEAT_RPRES",		1, 27),
	A("FEAT_ECV",		1, 28),
	A("FEAT_AFP",		1, 29),
	A("FEAT_LSE2",		1, 30),
	A("FEAT_CSV2",		1, 31),
	A("FEAT_CSV3",		1, 32),
	A("FEAT_DIT",		1, 33),
	A("FEAT_FP16",		1, 34),
	A("FEAT_SSBS",		0, 35),
	A("FEAT_BTI",		1, 36),
	A("FEAT_SME",		0, 40),
	A("FEAT_SME2",		0, 41),
	A("FEAT_SME_F64F64",	0, 42),
	A("FEAT_SME_I16I64",	0, 43),
	A("AdvSIMD",		1, 49),
	A("AdvSIMD_HPFPCvt",	1, 50),
	A("FEAT_CRC32",		1, 51),
	A("SME_F32F32",		0, 52),
	A("SME_BI32I32",	0, 53),
	A("SME_B16F32",		0, 54),
	A("SME_F16F32",		0, 55),
	A("SME_I8I32",		0, 56),
	A("SME_I16I32",		0, 57),
	A("FEAT_PACIMP",	1, 58),
	A("FEAT_HBC",		1, 64),
	A("FEAT_EBF16",		1, 65),
	A("FEAT_SPECRES2",	0, 66),
	A("FEAT_CSSC",		1, 67),
	A("FEAT_FPACCOMBINE",	1, 68),
	A("FP_SyncExceptions",	1, 73),
	/* Not in public xnu's caps layout: flags only. */
	A("FEAT_SME2p1",	0, -1),
	A("FEAT_SME_F16F16",	0, -1),
	A("FEAT_SME_B16B16",	0, -1),
	A("FEAT_SVE_B16B16",	0, -1),
	A("FEAT_MTE",		0, -1),
	A("FEAT_MTE2",		0, -1),
	A("FEAT_MTE3",		0, -1),
	A("FEAT_MTE4",		0, -1),
	A("FEAT_MTE_ASYNC",	0, -1),
	A("FEAT_MTE_STORE_ONLY", 0, -1),
	A("FEAT_MTE_CANONICAL_TAGS", 0, -1),
	A("FEAT_MTE_NO_ADDRESS_TAGS", 0, -1),
	A("sme_max_svl_b",	0, -1),
	{ "hw.optional.arm.caps", D_CTL_HW, 0, DS_OPAQUE, DV_CAPS, 0, NULL, -1 },
};

#define	D_CAP_BIT_NB	80	/* xnu CAP_BIT_NB */

/* A read-only value: as xnu, a NULL oldp asks for the size. */
static int
darwin_sysctl_out(void *oldp, void *oldlenp, const void *val, size_t len)
{
	size_t ulen;
	int error;

	if (oldlenp == NULL)
		return (oldp == NULL ? 0 : EINVAL);
	if (oldp != NULL) {
		if ((error = copyin(oldlenp, &ulen, sizeof(ulen))) != 0)
			return (error);
		if (ulen < len)
			return (ENOMEM);
		if ((error = copyout(val, oldp, len)) != 0)
			return (error);
	}
	return (copyout(&len, oldlenp, sizeof(len)));
}

/* xnu sysctl_io_number: a 64-bit value into a 4-byte buffer is an int. */
static int
darwin_sysctl_number(void *oldp, void *oldlenp, int64_t v, size_t size)
{
	size_t ulen;
	int32_t small;
	int error;

	if (size == sizeof(int64_t) && oldp != NULL && oldlenp != NULL) {
		if ((error = copyin(oldlenp, &ulen, sizeof(ulen))) != 0)
			return (error);
		if (ulen == sizeof(int32_t))
			size = sizeof(int32_t);
	}
	if (size == sizeof(int64_t))
		return (darwin_sysctl_out(oldp, oldlenp, &v, sizeof(v)));
	small = (int32_t)v;
	if (oldp != NULL && small != v)
		return (ERANGE);
	return (darwin_sysctl_out(oldp, oldlenp, &small, sizeof(small)));
}

static int64_t
darwin_sysctl_value(struct thread *td, const struct darwin_sysctl_ent *e)
{
	switch (e->src) {
	case DV_NCPU:
		return (mp_ncpus);
	case DV_MEMSIZE:
		return ((int64_t)realmem * PAGE_SIZE);
	case DV_PAGESIZE:
		return (PAGE_SIZE);
	case DV_TBFREQ:
		return (READ_SPECIALREG(cntfrq_el0));
	case DV_MAXPROC:
		return (maxproc);
	case DV_MAXFILES:
		return (maxfiles);
	case DV_MAXFILESPERPROC:
		return (maxfilesperproc);
	case DV_ARGMAX:
		return (ARG_MAX);
	case DV_USRSTACK:
		return (td->td_proc->p_vmspace->vm_stacktop);
	default:
		return (e->val);
	}
}

static int
darwin_sysctl_answer(struct thread *td, const struct darwin_sysctl_ent *e,
    void *oldp, void *oldlenp, void *newp)
{
	char *host;
	int error, i;

	/* Every entry is read-only (CTLFLAG_RD in xnu, or set once by launchd). */
	if (newp != NULL)
		return (EPERM);
	switch (e->type) {
	case DS_INT:
		return (darwin_sysctl_number(oldp, oldlenp,
		    darwin_sysctl_value(td, e), sizeof(int32_t)));
	case DS_QUAD:
		return (darwin_sysctl_number(oldp, oldlenp,
		    darwin_sysctl_value(td, e), sizeof(int64_t)));
	case DS_STR:
		if (e->src == DV_HOSTNAME) {
			host = malloc(MAXHOSTNAMELEN, M_TEMP, M_WAITOK);
			getcredhostname(td->td_ucred, host, MAXHOSTNAMELEN);
			error = darwin_sysctl_out(oldp, oldlenp, host,
			    strlen(host) + 1);
			free(host, M_TEMP);
			return (error);
		}
		return (darwin_sysctl_out(oldp, oldlenp, e->str,
		    strlen(e->str) + 1));
	case DS_OPAQUE:
		if (e->src == DV_BOOTTIME) {
			/* Darwin's LP64 struct timeval: long, int (padded). */
			struct {
				int64_t	tv_sec;
				int32_t	tv_usec;
				int32_t	pad;
			} dtv;
			struct timeval tv;

			getboottime(&tv);
			dtv.tv_sec = tv.tv_sec;
			dtv.tv_usec = (int32_t)tv.tv_usec;
			dtv.pad = 0;
			return (darwin_sysctl_out(oldp, oldlenp, &dtv,
			    sizeof(dtv)));
		}
		if (e->src == DV_CAPS) {
			/* xnu sysctl_hw_caps: bit n in byte n / 8, bit n % 8. */
			uint8_t caps[(D_CAP_BIT_NB + 7) / 8];

			memset(caps, 0, sizeof(caps));
			for (i = 0; i < (int)nitems(darwin_sysctls); i++) {
				const struct darwin_sysctl_ent *f =
				    &darwin_sysctls[i];

				if (f->cap >= 0 && f->val != 0)
					caps[f->cap / 8] |= 1 << (f->cap % 8);
			}
			return (darwin_sysctl_out(oldp, oldlenp, caps,
			    sizeof(caps)));
		}
		break;
	}
	return (EINVAL);
}

static const struct darwin_sysctl_ent *
darwin_sysctl_byname(const char *name, int *idx)
{
	int i;

	for (i = 0; i < (int)nitems(darwin_sysctls); i++)
		if (strcmp(darwin_sysctls[i].name, name) == 0) {
			*idx = i;
			return (&darwin_sysctls[i]);
		}
	return (NULL);
}

static const struct darwin_sysctl_ent *
darwin_sysctl_bymib(const int *mib, int n)
{
	const struct darwin_sysctl_ent *e;
	int i;

	if (n != 2)
		return (NULL);
	for (i = 0; i < (int)nitems(darwin_sysctls); i++) {
		e = &darwin_sysctls[i];
		if (e->top == mib[0] && (e->nr != 0 ? e->nr == mib[1] :
		    DARWIN_SYSCTL_AUTO + i == mib[1]))
			return (e);
	}
	return (NULL);
}

/* sysctlnametomib: {0,3} with the name as the new value. */
static int
darwin_sysctl_name2oid(struct thread *td, void *oldp, void *oldlenp,
    void *newp, size_t newlen)
{
	const struct darwin_sysctl_ent *e;
	char *name;
	int error, idx, mib[2];

	if (newp == NULL || newlen < 1)
		return (ENOENT);
	if (newlen >= D_MAXPATHLEN)
		return (ENAMETOOLONG);
	name = malloc(newlen + 1, M_TEMP, M_WAITOK);
	error = copyin(newp, name, newlen);
	name[newlen] = '\0';
	if (error == 0) {
		if ((e = darwin_sysctl_byname(name, &idx)) == NULL) {
			DARWIN_DPRINTF("pid %d: sysctlnametomib %s not "
			    "translated\n", td->td_proc->p_pid, name);
			error = ENOENT;
		} else {
			mib[0] = e->top;
			mib[1] = e->nr != 0 ? e->nr : DARWIN_SYSCTL_AUTO + idx;
			error = darwin_sysctl_out(oldp, oldlenp, mib,
			    sizeof(mib));
		}
	}
	free(name, M_TEMP);
	return (error);
}

#define	D_KERN_PROCARGS		38
#define	D_KERN_PROCARGS2	49

/*
 * kern.procargs / kern.procargs2 {CTL_KERN, 38|49, pid}, as xnu-7195
 * kern_sysctl.c sysctl_procargsx: the executable's path (NUL-padded to a
 * word) followed by the argument and environment strings, procargs2 with
 * argc in front. A short buffer gets the end of the data, as xnu's. The
 * caller must have the target's uid or be root (EINVAL otherwise), and the
 * target must be a Darwin process. My choices: the path is the executable
 * as the target sees it (darwin_path_view of its text vnode), xnu's apple
 * strings (stack guard, entropy) are not returned, and old procargs does
 * not append xnu's copy of argv[0] after the data.
 */
static int
darwin_sysctl_procargs(struct thread *td, int pid, bool argc_yes,
    void *oldp, void *oldlenp)
{
	struct proc *p;
	struct vnode *vp;
	char *path = NULL, *freepath = NULL, *buf;
	const char *view;
	uint64_t addr;
	size_t strlen_, pathlen, datalen, buflen, size, oldlen;
	int argc, error;

	if ((p = pfind(pid)) == NULL)
		return (EINVAL);
	if (p_cansee(td, p) != 0 || p->p_sysent != &darwin_sysvec ||
	    (p->p_ucred->cr_uid != td->td_ucred->cr_uid &&
	    td->td_ucred->cr_uid != 0) ||
	    darwin_pdata_strings(p, &addr, &strlen_, &argc) != 0) {
		PROC_UNLOCK(p);
		return (EINVAL);
	}
	_PHOLD(p);
	vp = p->p_textvp;
	if (vp != NULL)
		vref(vp);
	PROC_UNLOCK(p);
	if (vp != NULL) {
		vn_fullpath(vp, &path, &freepath);
		vrele(vp);
	}
	view = path != NULL ? darwin_path_view(path) : "";
	pathlen = roundup2(strlen(view) + 1, sizeof(void *));
	datalen = pathlen + strlen_;

	if (oldp == NULL) {
		/* xnu's size estimate */
		size = datalen + (argc_yes ? sizeof(int) :
		    PATH_MAX + 6 * sizeof(int));
		size = roundup2(size, sizeof(int));
		error = copyout(&size, oldlenp, sizeof(size));
		goto out;
	}
	if ((error = copyin(oldlenp, &oldlen, sizeof(oldlen))) != 0)
		goto out;
	buflen = oldlen - (argc_yes ? sizeof(int) : 0);
	if (oldlen < (argc_yes ? sizeof(int) : 1) || buflen > ARG_MAX) {
		error = EINVAL;
		goto out;
	}
	buf = malloc(datalen, M_TEMP, M_WAITOK | M_ZERO);
	strlcpy(buf, view, pathlen);
	if (proc_readmem(td, p, addr, buf + pathlen, strlen_) !=
	    (ssize_t)strlen_)
		error = EIO;
	else {
		/* a short buffer gets the end, as xnu */
		size = MIN(buflen, datalen);
		if (argc_yes) {
			error = copyout(&argc, oldp, sizeof(argc));
			if (error == 0)
				error = copyout(buf + datalen - size,
				    (char *)oldp + sizeof(int), size);
			size += sizeof(int);
		} else
			error = copyout(buf + datalen - size, oldp, size);
		if (error == 0)
			error = copyout(&size, oldlenp, sizeof(size));
	}
	free(buf, M_TEMP);
out:
	free(freepath, M_TEMP);
	PRELE(p);
	return (error);
}

/* sysctl(name, namelen, old, oldlenp, new, newlen) */
int
darwin_sysctl(struct thread *td, void *argp)
{
	const struct darwin_sysctl_ent *e;
	register_t *a = argp;
	int name[12], i, n = (int)a[1];
	char buf[96];

	if (n < 1 || n > (int)nitems(name) ||
	    copyin((void *)a[0], name, n * sizeof(int)) != 0)
		return (EINVAL);
	if (n == 2 && name[0] == D_CTL_UNSPEC && name[1] == D_SYSCTL_NAME2OID)
		return (darwin_sysctl_name2oid(td, (void *)a[2], (void *)a[3],
		    (void *)a[4], (size_t)a[5]));
	if ((e = darwin_sysctl_bymib(name, n)) != NULL)
		return (darwin_sysctl_answer(td, e, (void *)a[2],
		    (void *)a[3], (void *)a[4]));
	if (n == 3 && name[0] == D_CTL_KERN && (name[1] == D_KERN_PROCARGS ||
	    name[1] == D_KERN_PROCARGS2))
		return (darwin_sysctl_procargs(td, name[2],
		    name[1] == D_KERN_PROCARGS2, (void *)a[2], (void *)a[3]));
	/* Darwin CTL_NET (4), PF_ROUTE (17) */
	if (n == 6 && name[0] == 4 && name[1] == 17 &&
	    (i = darwin_sysctl_route(td, name, n, (void *)a[2],
	    (void *)a[3], (void *)a[4])) != ENOENT)
		return (i);
	buf[0] = '\0';
	for (i = 0; i < n; i++)
		snprintf(buf + strlen(buf), sizeof(buf) - strlen(buf), "%s%d",
		    i ? "." : "", name[i]);
	DARWIN_DPRINTF("pid %d: sysctl {%s} not translated\n",
	    td->td_proc->p_pid, buf);
	return (ENOENT);
}

/* sysctlbyname(name, namelen, old, oldlenp, new, newlen) */
int
darwin_sysctlbyname(struct thread *td, void *argp)
{
	const struct darwin_sysctl_ent *e;
	register_t *a = argp;
	size_t namelen = (size_t)a[1];
	char *name;
	int error, idx;

	if (namelen >= D_MAXPATHLEN)
		return (ENAMETOOLONG);
	name = malloc(namelen + 1, M_TEMP, M_WAITOK);
	error = copyin((void *)a[0], name, namelen);
	name[namelen] = '\0';
	if (error == 0) {
		if ((e = darwin_sysctl_byname(name, &idx)) != NULL)
			error = darwin_sysctl_answer(td, e, (void *)a[2],
			    (void *)a[3], (void *)a[4]);
		else if (strncmp(name, "mach.", 5) == 0 ||
		    strncmp(name, "compat.darwin.", 14) == 0)
			/* This port's own (mach.ko, darwin.ko); no Darwin names. */
			error = sys___sysctlbyname(td, argp);
		else if (strncmp(name, "hw.dri.", 7) == 0 && a[4] == 0)
			/*
			 * drm-kmod's device table (hw.dri.<n>.busid, strings),
			 * read by the Mach-O libdrm of the native libraries
			 * as FreeBSD's libdrm reads it; read only.  xnu has no
			 * hw.dri names.
			 */
			error = sys___sysctlbyname(td, argp);
		else {
			DARWIN_DPRINTF("pid %d: sysctlbyname %s not "
			    "translated\n", td->td_proc->p_pid, name);
			error = ENOENT;
		}
	}
	free(name, M_TEMP);
	return (error);
}
