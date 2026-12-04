/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Code signatures, as xnu-7195 reads them at exec (bsd/kern/mach_loader.c
 * load_code_signature; ubc_subr.c cs_validate_csblob and
 * cs_blob_create_validated; kern_exec.c's csflags) and answers csops about
 * them (kern_proc.c csops_internal, kern_cs.c).
 *
 * At exec the main executable's LC_CODE_SIGNATURE blob is read and checked
 * as xnu checks its structure. The best CodeDirectory (by hash type) gives
 * the cdhash, the team identifier and the flags; the slot-0 one the
 * identifier; the entitlements blob is checked against the CodeDirectory's
 * special slot when csops asks for it. The process gets xnu's csflags: the
 * CodeDirectory's flags within CS_ALLOWED_MACHO, CS_VALID, and CS_SIGNED.
 * On macOS AMFI (closed source) adds CS_SIGNED for signed code; kern_exec.c
 * keeps it from the load result and kern_cs.c reads every signature only
 * through it (my reading of the open source). A signature that fails the
 * checks leaves the process unsigned and running, as xnu does without
 * global enforcement (macOS).
 *
 * My choices:
 *  - Page hashes aren't checked (xnu checks each page as it faults in and
 *    marks the process invalid, or kills it with CS_KILL); nor is the CMS
 *    signature or a trust cache (AMFI's work): no CS_PLATFORM_BINARY, no
 *    CS_DYLD_PLATFORM.
 *  - The signature is copied per exec, not cached on the vnode; at most
 *    16 MiB.
 *  - CS_OPS_CLEAR_LV is EPERM: entitlements aren't parsed.
 *  - The pid version in audit tokens is 0 (FreeBSD has no p_idversion).
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/endian.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/mutex.h>
#include <sys/proc.h>
#include <sys/refcount.h>
#include <sys/signalvar.h>
#include <sys/ucred.h>
#include <sys/vnode.h>

#include <crypto/sha1.h>
#include <crypto/sha2/sha256.h>
#include <crypto/sha2/sha384.h>

#include <compat/darwin/darwin.h>

static MALLOC_DEFINE(M_DARWIN_CS, "darwin_cs", "Darwin code signatures");

/* xnu's errors below, as the raw Darwin errno csops returns them */
#define	EBADEXEC	D_EBADEXEC

/* osfmk/kern/cs_blobs.h */
#define	D_CS_VALID			0x00000001
#define	D_CS_ADHOC			0x00000002
#define	D_CS_GET_TASK_ALLOW		0x00000004
#define	D_CS_INSTALLER			0x00000008
#define	D_CS_FORCED_LV			0x00000010
#define	D_CS_HARD			0x00000100
#define	D_CS_KILL			0x00000200
#define	D_CS_CHECK_EXPIRATION		0x00000400
#define	D_CS_RESTRICT			0x00000800
#define	D_CS_ENFORCEMENT		0x00001000
#define	D_CS_REQUIRE_LV			0x00002000
#define	D_CS_ENTITLEMENTS_VALIDATED	0x00004000
#define	D_CS_NVRAM_UNRESTRICTED		0x00008000
#define	D_CS_RUNTIME			0x00010000
#define	D_CS_LINKER_SIGNED		0x00020000
#define	D_CS_EXEC_SET_HARD		0x00100000
#define	D_CS_EXEC_SET_KILL		0x00200000
#define	D_CS_EXEC_SET_ENFORCEMENT	0x00400000
#define	D_CS_EXEC_INHERIT_SIP		0x00800000
#define	D_CS_KILLED			0x01000000
#define	D_CS_DYLD_PLATFORM		0x02000000
#define	D_CS_DEBUGGED			0x10000000
#define	D_CS_SIGNED			0x20000000
#define	D_CS_DEV_CODE			0x40000000
#define	D_CS_DATAVAULT_CONTROLLER	0x80000000
#define	D_CS_ENTITLEMENT_FLAGS	(D_CS_GET_TASK_ALLOW | D_CS_INSTALLER | \
	D_CS_DATAVAULT_CONTROLLER | D_CS_NVRAM_UNRESTRICTED)
#define	D_CSMAGIC_CODEDIRECTORY		0xfade0c02
#define	D_CSMAGIC_EMBEDDED_SIGNATURE	0xfade0cc0
#define	D_CSMAGIC_EMBEDDED_ENTITLEMENTS	0xfade7171
#define	D_CSSLOT_CODEDIRECTORY		0
#define	D_CSSLOT_ENTITLEMENTS		5
#define	D_CSSLOT_ALTERNATE_CODEDIRECTORIES 0x1000
#define	D_CSSLOT_ALTERNATE_CODEDIRECTORY_LIMIT (0x1000 + 5)
#define	D_CS_HASHTYPE_SHA1		1
#define	D_CS_HASHTYPE_SHA256		2
#define	D_CS_HASHTYPE_SHA256_TRUNCATED	3
#define	D_CS_HASHTYPE_SHA384		4
#define	D_CS_SUPPORTSSCATTER		0x20100
#define	D_CS_SUPPORTSTEAMID		0x20200
#define	D_CS_SUPPORTSLINKAGE		0x20600
#define	D_CS_CDHASH_LEN			20
#define	D_CS_HASH_MAX_SIZE		48
#define	D_CS_ALLOWED_MACHO	(D_CS_ADHOC | D_CS_HARD | D_CS_KILL | \
	D_CS_CHECK_EXPIRATION | D_CS_RESTRICT | D_CS_ENFORCEMENT | \
	D_CS_REQUIRE_LV | D_CS_RUNTIME | D_CS_LINKER_SIGNED)
/* xnu: 4 KiB pages up to the kernel's (16 KiB on arm64) */
#define	D_CS_PAGE_SHIFT_MIN		12
#define	D_CS_PAGE_SHIFT_MAX		14
#define	D_CS_BLOB_MAX			(16 * 1024 * 1024)	/* my choice */

/* All fields big-endian. */
struct d_cs_blob {
	uint32_t	magic;
	uint32_t	length;
} __packed;

struct d_cs_superblob {
	uint32_t	magic;
	uint32_t	length;
	uint32_t	count;
	struct {
		uint32_t type;
		uint32_t offset;
	} __packed	index[];
} __packed;

struct d_cs_scatter {
	uint32_t	count;
	uint32_t	base;
	uint64_t	targetOffset;
	uint64_t	spare;
} __packed;

/* CS_CodeDirectory through version 0x20600, as xnu-7195 declares it. */
struct d_cs_cd {
	uint32_t	magic;
	uint32_t	length;
	uint32_t	version;
	uint32_t	flags;
	uint32_t	hashOffset;
	uint32_t	identOffset;
	uint32_t	nSpecialSlots;
	uint32_t	nCodeSlots;
	uint32_t	codeLimit;
	uint8_t		hashSize;
	uint8_t		hashType;
	uint8_t		platform;
	uint8_t		pageSize;
	uint32_t	spare2;
	uint32_t	scatterOffset;
	uint32_t	teamOffset;
	uint32_t	spare3;
	uint64_t	codeLimit64;
	uint64_t	execSegBase;
	uint64_t	execSegLimit;
	uint64_t	execSegFlags;
	uint32_t	runtime;
	uint32_t	preEncryptOffset;
	uint8_t		linkageHashType;
	uint8_t		linkageTruncated;
	uint16_t	spare4;
	uint32_t	linkageOffset;
	uint32_t	linkageSize;
} __packed;

struct darwin_csblob {
	u_int		refs;
	uint32_t	flags;		/* the image's csflags */
	uint8_t		cdhash[D_CS_CDHASH_LEN];
	char		*mem;		/* the whole signature (CS_OPS_BLOB) */
	size_t		memlen;
	const char	*ident;		/* NULL: none */
	const char	*team;
	const struct d_cs_blob *ents;	/* checked: ents_error 0 */
	int		ents_error;
};

/* xnu's cs_find_md: the slot size of each hash type, 0 unsupported. */
static size_t
cs_hash_size(uint8_t type)
{

	switch (type) {
	case D_CS_HASHTYPE_SHA1:
	case D_CS_HASHTYPE_SHA256_TRUNCATED:
		return (20);
	case D_CS_HASHTYPE_SHA256:
		return (32);
	case D_CS_HASHTYPE_SHA384:
		return (48);
	}
	return (0);
}

/* xnu's hash_rank: SHA-1 < SHA-256 truncated < SHA-256 < SHA-384. */
static u_int
cs_hash_rank(uint8_t type)
{

	switch (type) {
	case D_CS_HASHTYPE_SHA1:
		return (1);
	case D_CS_HASHTYPE_SHA256_TRUNCATED:
		return (2);
	case D_CS_HASHTYPE_SHA256:
		return (3);
	case D_CS_HASHTYPE_SHA384:
		return (4);
	}
	return (0);
}

/* The full digest (cs_digest_size bytes) of buf. */
static void
cs_digest(uint8_t type, const void *buf, size_t len,
    uint8_t out[D_CS_HASH_MAX_SIZE])
{
	union {
		SHA1_CTX	sha1;
		SHA256_CTX	sha256;
		SHA384_CTX	sha384;
	} c;

	switch (type) {
	case D_CS_HASHTYPE_SHA1:
		SHA1Init(&c.sha1);
		SHA1Update(&c.sha1, buf, len);
		SHA1Final(out, &c.sha1);
		break;
	case D_CS_HASHTYPE_SHA256:
	case D_CS_HASHTYPE_SHA256_TRUNCATED:
		SHA256_Init(&c.sha256);
		SHA256_Update(&c.sha256, buf, len);
		SHA256_Final(out, &c.sha256);
		break;
	case D_CS_HASHTYPE_SHA384:
		SHA384_Init(&c.sha384);
		SHA384_Update(&c.sha384, buf, len);
		SHA384_Final(out, &c.sha384);
		break;
	}
}

/* xnu's cs_validate_blob */
static int
cs_validate_blob(const struct d_cs_blob *b, size_t length)
{

	if (length < sizeof(*b) || length < be32toh(b->length))
		return (EBADEXEC);
	return (0);
}

/* xnu's cs_validate_codedirectory */
static int
cs_validate_cd(const struct d_cs_cd *cd, size_t length)
{
	const uint8_t *base = (const uint8_t *)cd;
	size_t hsize;
	uint32_t off;

	if (length < sizeof(*cd))
		return (EBADEXEC);
	if (be32toh(cd->magic) != D_CSMAGIC_CODEDIRECTORY)
		return (EBADEXEC);
	if (cd->pageSize < D_CS_PAGE_SHIFT_MIN ||
	    cd->pageSize > D_CS_PAGE_SHIFT_MAX)
		return (EBADEXEC);
	hsize = cs_hash_size(cd->hashType);
	if (hsize == 0 || cd->hashSize != hsize)
		return (EBADEXEC);
	off = be32toh(cd->hashOffset);
	if (length < off)
		return (EBADEXEC);
	if (off / hsize < be32toh(cd->nSpecialSlots))
		return (EBADEXEC);
	if ((length - off) / hsize < be32toh(cd->nCodeSlots))
		return (EBADEXEC);
	if (be32toh(cd->version) >= D_CS_SUPPORTSSCATTER &&
	    cd->scatterOffset != 0) {
		const struct d_cs_scatter *sc;
		uint32_t n, npages = 0;

		off = be32toh(cd->scatterOffset);
		if (length < off)
			return (EBADEXEC);
		for (sc = (const void *)(base + off);; sc++) {
			if ((const uint8_t *)(sc + 1) > base + length)
				return (EBADEXEC);
			if ((n = be32toh(sc->count)) == 0)
				break;
			if (npages + n < npages)
				return (EBADEXEC);
			npages += n;
		}
	}
	off = be32toh(cd->identOffset);
	if (length < off)
		return (EBADEXEC);
	if (off != 0 && memchr(base + off, 0, length - off) == NULL)
		return (EBADEXEC);
	if (be32toh(cd->version) >= D_CS_SUPPORTSTEAMID &&
	    (off = be32toh(cd->teamOffset)) != 0) {
		if (length < off)
			return (EBADEXEC);
		if (memchr(base + off, 0, length - off) == NULL)
			return (EBADEXEC);
	}
	if (be32toh(cd->version) >= D_CS_SUPPORTSLINKAGE &&
	    cd->linkageHashType != 0) {
		uint64_t s = be32toh(cd->linkageOffset);
		uint64_t e = s + be32toh(cd->linkageSize);

		if (e > length)
			return (EBADEXEC);
	}
	return (0);
}

/*
 * xnu's cs_validate_csblob: a superblob (or a bare CodeDirectory); returns
 * the best CodeDirectory and the entitlements blob, if any.
 */
static int
cs_validate_csblob(const uint8_t *addr, size_t length,
    const struct d_cs_cd **rcd, const struct d_cs_blob **rents)
{
	const struct d_cs_blob *b = (const void *)addr;
	const struct d_cs_cd *best = NULL;
	u_int rank, best_rank = 0;
	int error;

	*rcd = NULL;
	*rents = NULL;
	if ((error = cs_validate_blob(b, length)) != 0)
		return (error);
	length = be32toh(b->length);

	if (be32toh(b->magic) == D_CSMAGIC_EMBEDDED_SIGNATURE) {
		const struct d_cs_superblob *sb = (const void *)addr;
		uint32_t n, count, type, offset;
		size_t sublen;

		if (length < sizeof(*sb))
			return (EBADEXEC);
		count = be32toh(sb->count);
		if ((length - sizeof(*sb)) / sizeof(sb->index[0]) < count)
			return (EBADEXEC);
		for (n = 0; n < count; n++) {
			const struct d_cs_blob *sub;

			type = be32toh(sb->index[n].type);
			offset = be32toh(sb->index[n].offset);
			if (length < offset)
				return (EBADEXEC);
			sub = (const void *)(addr + offset);
			sublen = length - offset;
			if ((error = cs_validate_blob(sub, sublen)) != 0)
				return (error);
			sublen = be32toh(sub->length);
			if (type == D_CSSLOT_CODEDIRECTORY ||
			    (type >= D_CSSLOT_ALTERNATE_CODEDIRECTORIES &&
			    type < D_CSSLOT_ALTERNATE_CODEDIRECTORY_LIMIT)) {
				const struct d_cs_cd *cand = (const void *)sub;

				if ((error = cs_validate_cd(cand, sublen)) != 0)
					return (error);
				rank = cs_hash_rank(cand->hashType);
				if (best == NULL || rank > best_rank) {
					best = cand;
					best_rank = rank;
				} else if (rank == best_rank)
					return (EBADEXEC);  /* repeated type */
			} else if (type == D_CSSLOT_ENTITLEMENTS) {
				if (be32toh(sub->magic) !=
				    D_CSMAGIC_EMBEDDED_ENTITLEMENTS ||
				    *rents != NULL)
					return (EBADEXEC);
				*rents = sub;
			}
		}
	} else if (be32toh(b->magic) == D_CSMAGIC_CODEDIRECTORY) {
		if ((error = cs_validate_cd((const void *)addr, length)) != 0)
			return (error);
		best = (const void *)addr;
	} else
		return (EBADEXEC);
	if (best == NULL)
		return (EBADEXEC);
	*rcd = best;
	return (0);
}

/* xnu's csblob_find_blob_bytes, for an already validated signature. */
static const struct d_cs_blob *
cs_find_blob(const uint8_t *addr, size_t length, uint32_t type,
    uint32_t magic)
{
	const struct d_cs_blob *b = (const void *)addr;
	const struct d_cs_superblob *sb = (const void *)addr;
	uint32_t n, offset;

	if (be32toh(b->magic) == D_CSMAGIC_EMBEDDED_SIGNATURE) {
		for (n = 0; n < be32toh(sb->count); n++) {
			if (be32toh(sb->index[n].type) != type)
				continue;
			offset = be32toh(sb->index[n].offset);
			if (length - sizeof(*b) < offset)
				return (NULL);
			b = (const void *)(addr + offset);
			if (be32toh(b->magic) != magic)
				continue;
			return (b);
		}
	} else if (type == D_CSSLOT_CODEDIRECTORY &&
	    be32toh(b->magic) == D_CSMAGIC_CODEDIRECTORY &&
	    magic == D_CSMAGIC_CODEDIRECTORY)
		return (b);
	return (NULL);
}

/*
 * xnu's csblob_get_entitlements: the entitlements blob must match the
 * CodeDirectory's special slot (all zero, or no slot, when there is none).
 */
static int
cs_check_entitlements(const struct d_cs_cd *cd, const struct d_cs_blob *ents)
{
	static const uint8_t zero[D_CS_HASH_MAX_SIZE];
	uint8_t hash[D_CS_HASH_MAX_SIZE];
	const uint8_t *slot;
	size_t hsize = cd->hashSize;

	if (be32toh(cd->nSpecialSlots) < D_CSSLOT_ENTITLEMENTS)
		slot = NULL;
	else
		slot = (const uint8_t *)cd + be32toh(cd->hashOffset) -
		    hsize * D_CSSLOT_ENTITLEMENTS;
	if (slot == NULL)
		return (ents != NULL ? EBADEXEC : 0);
	if (ents == NULL)
		return (memcmp(slot, zero, hsize) != 0 ? EBADEXEC : 0);
	cs_digest(cd->hashType, ents, be32toh(ents->length), hash);
	return (memcmp(hash, slot, hsize) != 0 ? EBADEXEC : 0);
}

/*
 * Reads and checks the signature at off (size bytes) of the locked vnode.
 * 0 with *csp set, or an error: the image is then unsigned.
 */
int
darwin_cs_load(struct vnode *vp, struct ucred *cred, uint64_t off,
    uint32_t size, struct darwin_csblob **csp)
{
	struct darwin_csblob *cs;
	const struct d_cs_cd *cd, *cd0;
	const struct d_cs_blob *ents;
	uint8_t hash[D_CS_HASH_MAX_SIZE];
	ssize_t resid;
	uint32_t o;
	char *mem;
	int error;

	*csp = NULL;
	if (size < sizeof(struct d_cs_blob) || size > D_CS_BLOB_MAX)
		return (EBADEXEC);
	mem = malloc(size, M_DARWIN_CS, M_WAITOK);
	error = vn_rdwr(UIO_READ, vp, mem, size, off, UIO_SYSSPACE,
	    IO_NODELOCKED, cred, NOCRED, &resid, curthread);
	if (error == 0 && resid != 0)
		error = EIO;
	if (error == 0)
		error = cs_validate_csblob((const uint8_t *)mem, size, &cd,
		    &ents);
	if (error != 0) {
		free(mem, M_DARWIN_CS);
		return (error);
	}

	cs = malloc(sizeof(*cs), M_DARWIN_CS, M_WAITOK | M_ZERO);
	refcount_init(&cs->refs, 1);
	cs->mem = mem;
	cs->memlen = size;
	cs->flags = (be32toh(cd->flags) & D_CS_ALLOWED_MACHO) | D_CS_VALID |
	    D_CS_SIGNED;
	cs_digest(cd->hashType, cd, be32toh(cd->length), hash);
	memcpy(cs->cdhash, hash, D_CS_CDHASH_LEN);
	cd0 = (const void *)cs_find_blob((const uint8_t *)mem, size,
	    D_CSSLOT_CODEDIRECTORY, D_CSMAGIC_CODEDIRECTORY);
	if (cd0 != NULL && (o = be32toh(cd0->identOffset)) != 0)
		cs->ident = (const char *)cd0 + o;
	if (be32toh(cd->version) >= D_CS_SUPPORTSTEAMID &&
	    (o = be32toh(cd->teamOffset)) != 0)
		cs->team = (const char *)cd + o;
	cs->ents_error = cs_check_entitlements(cd, ents);
	if (cs->ents_error == 0)
		cs->ents = ents;
	*csp = cs;
	return (0);
}

uint32_t
darwin_cs_flags(const struct darwin_csblob *cs)
{

	return (cs->flags);
}

void
darwin_cs_hold(struct darwin_csblob *cs)
{

	if (cs != NULL)
		refcount_acquire(&cs->refs);
}

void
darwin_cs_rele(struct darwin_csblob *cs)
{

	if (cs != NULL && refcount_release(&cs->refs)) {
		free(cs->mem, M_DARWIN_CS);
		free(cs, M_DARWIN_CS);
	}
}

/*
 * The csflags of a new image (kern_exec.c exec_mach_imgact): the
 * signature's when it is valid, plus what the old image asked for every
 * exec (CS_EXEC_SET_*) and the SIP-inherited bits.
 */
uint32_t
darwin_cs_exec_flags(uint32_t oldflags, const struct darwin_csblob *cs)
{
	uint32_t f = 0;

	if (cs != NULL && (cs->flags & D_CS_VALID) != 0)
		f |= cs->flags & (D_CS_VALID | D_CS_SIGNED | D_CS_DEV_CODE |
		    D_CS_LINKER_SIGNED | D_CS_HARD | D_CS_KILL | D_CS_RESTRICT |
		    D_CS_ENFORCEMENT | D_CS_REQUIRE_LV | D_CS_FORCED_LV |
		    D_CS_ENTITLEMENTS_VALIDATED | D_CS_DYLD_PLATFORM |
		    D_CS_RUNTIME | D_CS_ENTITLEMENT_FLAGS |
		    D_CS_EXEC_SET_HARD | D_CS_EXEC_SET_KILL |
		    D_CS_EXEC_SET_ENFORCEMENT);
	if (oldflags & D_CS_EXEC_SET_HARD)
		f |= D_CS_HARD;
	if (oldflags & D_CS_EXEC_SET_KILL)
		f |= D_CS_KILL;
	if (oldflags & D_CS_EXEC_SET_ENFORCEMENT)
		f |= D_CS_ENFORCEMENT;
	if (oldflags & D_CS_EXEC_INHERIT_SIP)
		f |= oldflags & (D_CS_INSTALLER | D_CS_DATAVAULT_CONTROLLER |
		    D_CS_NVRAM_UNRESTRICTED);
	return (f);
}

/*
 * csops (169) and csops_audittoken (170), as xnu-7195 kern_proc.c
 * csops_internal. pid 0 is the caller; ops other than the read-only ones
 * need the caller itself or root (EPERM); a pid that doesn't exist is
 * ESRCH. csops_audittoken also checks the token against the process:
 * val[5] the pid, val[7] the pid version (0 here).
 */
#define	D_CS_OPS_STATUS			0
#define	D_CS_OPS_MARKINVALID		1
#define	D_CS_OPS_MARKHARD		2
#define	D_CS_OPS_MARKKILL		3
#define	D_CS_OPS_CDHASH			5
#define	D_CS_OPS_PIDOFFSET		6
#define	D_CS_OPS_ENTITLEMENTS_BLOB	7
#define	D_CS_OPS_MARKRESTRICT		8
#define	D_CS_OPS_SET_STATUS		9
#define	D_CS_OPS_BLOB			10
#define	D_CS_OPS_IDENTITY		11
#define	D_CS_OPS_CLEARINSTALLER		12
#define	D_CS_OPS_CLEARPLATFORM		13
#define	D_CS_OPS_TEAMID			14
#define	D_CS_OPS_CLEAR_LV		15

/* xnu's csops_copy_token: a blob, or its length in a header (ERANGE). */
static int
cs_copy_token(const void *start, size_t length, size_t usize, void *uaddr)
{
	uint8_t hdr[8] = { 0 };
	uint32_t l;
	int error;

	if (usize < sizeof(hdr))
		return (ERANGE);
	if (start == NULL) {
		start = hdr;
		length = sizeof(hdr);
	} else if (usize < length) {
		l = htobe32((uint32_t)length);
		memcpy(&hdr[4], &l, sizeof(l));
		error = copyout(hdr, uaddr, sizeof(hdr));
		return (error != 0 ? error : ERANGE);
	}
	return (copyout(start, uaddr, length));
}

/* SIGKILL p (CS_KILL or CS_OPS_MARKKILL on an invalid process). */
static void
cs_kill(struct proc *p)
{

	PROC_LOCK(p);
	kern_psignal(p, SIGKILL);
	PROC_UNLOCK(p);
}

static int
darwin_csops_internal(struct thread *td, pid_t pid, int ops, void *uaddr,
    size_t usize, void *utoken)
{
	struct darwin_csblob *cs = NULL;
	struct proc *p;
	uint32_t token[8], flags, old;
	uint64_t textoff;
	uint8_t hdr[8];
	const char *id;
	size_t len;
	int forself, error = 0;

	if (pid == 0)
		pid = td->td_proc->p_pid;
	forself = pid == td->td_proc->p_pid;
	switch (ops) {
	case D_CS_OPS_STATUS:
	case D_CS_OPS_CDHASH:
	case D_CS_OPS_PIDOFFSET:
	case D_CS_OPS_ENTITLEMENTS_BLOB:
	case D_CS_OPS_IDENTITY:
	case D_CS_OPS_BLOB:
	case D_CS_OPS_TEAMID:
	case D_CS_OPS_CLEAR_LV:
		break;
	default:
		if (!forself && td->td_ucred->cr_uid != 0)
			return (EPERM);
	}
	if (pget(pid, PGET_HOLD, &p) != 0)
		return (ESRCH);
	if (utoken != NULL) {
		if ((error = copyin(utoken, token, sizeof(token))) != 0)
			goto out;
		if (token[5] != (uint32_t)pid || token[7] != 0) {
			error = ESRCH;
			goto out;
		}
	}
	flags = darwin_pdata_cs(p, &cs, &textoff);

	switch (ops) {
	case D_CS_OPS_STATUS:
		/* CS_FORCED_LV hides the CS_REQUIRE_LV it turned on */
		if ((flags & D_CS_FORCED_LV) != 0)
			flags &= ~D_CS_REQUIRE_LV;
		if (uaddr != NULL)
			error = copyout(&flags, uaddr, sizeof(flags));
		break;
	case D_CS_OPS_MARKINVALID:
		(void)darwin_pdata_csflags(p, D_CS_VALID, 0, &old);
		if ((old & (D_CS_VALID | D_CS_KILL)) ==
		    (D_CS_VALID | D_CS_KILL)) {
			(void)darwin_pdata_csflags(p, 0, D_CS_KILLED, &old);
			cs_kill(p);
		}
		break;
	case D_CS_OPS_MARKHARD:
		(void)darwin_pdata_csflags(p, 0, D_CS_HARD, &old);
		if ((old & D_CS_VALID) == 0)
			error = EINVAL;
		break;
	case D_CS_OPS_MARKKILL:
		(void)darwin_pdata_csflags(p, 0, D_CS_KILL, &old);
		if ((old & D_CS_VALID) == 0)
			cs_kill(p);
		break;
	case D_CS_OPS_PIDOFFSET:
		error = copyout(&textoff, uaddr, sizeof(textoff));
		break;
	case D_CS_OPS_CDHASH:
		/* xnu: wrong size EINVAL; no code directory EBADEXEC */
		if (usize != D_CS_CDHASH_LEN)
			error = EINVAL;
		else if (cs == NULL)
			error = D_EBADEXEC;
		else
			error = copyout(cs->cdhash, uaddr, D_CS_CDHASH_LEN);
		break;
	case D_CS_OPS_ENTITLEMENTS_BLOB:
		if ((flags & (D_CS_VALID | D_CS_DEBUGGED)) == 0)
			error = EINVAL;
		else if ((flags & D_CS_SIGNED) == 0 || cs == NULL)
			error = cs_copy_token(NULL, 0, usize, uaddr);
		else if (cs->ents_error != 0)
			error = D_EBADEXEC;
		else
			error = cs_copy_token(cs->ents, cs->ents == NULL ? 0 :
			    be32toh(cs->ents->length), usize, uaddr);
		break;
	case D_CS_OPS_MARKRESTRICT:
		(void)darwin_pdata_csflags(p, 0, D_CS_RESTRICT, &old);
		break;
	case D_CS_OPS_SET_STATUS:
		if (usize < sizeof(flags)) {
			error = ERANGE;
			break;
		}
		if ((error = copyin(uaddr, &flags, sizeof(flags))) != 0)
			break;
		flags &= D_CS_HARD | D_CS_EXEC_SET_HARD | D_CS_KILL |
		    D_CS_EXEC_SET_KILL | D_CS_RESTRICT | D_CS_REQUIRE_LV |
		    D_CS_ENFORCEMENT | D_CS_EXEC_SET_ENFORCEMENT;
		error = darwin_pdata_csflags_valid(p, flags);
		break;
	case D_CS_OPS_BLOB:
		if ((flags & (D_CS_VALID | D_CS_DEBUGGED)) == 0)
			error = EINVAL;
		else if (cs == NULL)
			error = cs_copy_token(NULL, 0, usize, uaddr);
		else
			error = cs_copy_token(cs->mem, cs->memlen, usize,
			    uaddr);
		break;
	case D_CS_OPS_IDENTITY:
	case D_CS_OPS_TEAMID:
		/* a blob header first, so userland can learn the length */
		if (usize < sizeof(hdr)) {
			error = ERANGE;
			break;
		}
		if ((flags & (D_CS_VALID | D_CS_DEBUGGED)) == 0) {
			error = EINVAL;
			break;
		}
		id = NULL;
		if ((flags & D_CS_SIGNED) != 0 && cs != NULL)
			id = ops == D_CS_OPS_TEAMID ? cs->team : cs->ident;
		if (id == NULL) {
			error = ENOENT;
			break;
		}
		len = strlen(id) + 1;
		memset(hdr, 0, sizeof(hdr));
		old = htobe32((uint32_t)(len + sizeof(hdr)));
		memcpy(&hdr[4], &old, sizeof(old));
		if ((error = copyout(hdr, uaddr, sizeof(hdr))) != 0)
			break;
		if (usize < sizeof(hdr) + len)
			error = ERANGE;
		else
			error = copyout(id, (char *)uaddr + sizeof(hdr), len);
		break;
	case D_CS_OPS_CLEARINSTALLER:
		(void)darwin_pdata_csflags(p, D_CS_INSTALLER |
		    D_CS_DATAVAULT_CONTROLLER | D_CS_EXEC_INHERIT_SIP, 0, &old);
		break;
	case D_CS_OPS_CLEARPLATFORM:	/* a release kernel's answer */
		error = ENOTSUP;
		break;
	case D_CS_OPS_CLEAR_LV:		/* entitlements aren't parsed */
		error = EPERM;
		break;
	default:
		error = EINVAL;
	}
out:
	darwin_cs_rele(cs);
	PRELE(p);
	return (error);
}

int
darwin_csops(struct thread *td, void *argp)
{
	register_t *a = argp;

	return (darwin_csops_internal(td, (pid_t)a[0], (int)a[1],
	    (void *)a[2], (size_t)a[3], NULL));
}

int
darwin_csops_audittoken(struct thread *td, void *argp)
{
	register_t *a = argp;

	if ((void *)a[4] == NULL)
		return (EINVAL);
	return (darwin_csops_internal(td, (pid_t)a[0], (int)a[1],
	    (void *)a[2], (size_t)a[3], (void *)a[4]));
}
