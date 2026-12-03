# FreeBSD/arm64 running macOS (Darwin) binaries — branch `darwin`

This branch of FreeBSD 15.1 (on top of the Apple M5 port, branch `m5`) runs
arm64 macOS Mach-O programs natively: Apple's dyld and libSystem, built by
[Darling for a native Darwin kernel](https://github.com/bjthompson805/darling/tree/m5-freebsd),
talk to this kernel through Darwin's own system call ABI. No Linux layer and
no user-space server are involved.

Work in progress: a dynamically linked C program (dyld, libSystem, printf,
malloc, nanosleep) runs, with Mach IPC, semaphores and clock services.
Threads (`bsdthread_create`, thread ports, `__pthread_kill`) are next.

## Pieces

| Where | What |
|---|---|
| `sys/compat/mach`, `sys/sys/mach`, `sys/apple`, `sys/modules/mach` | Mach IPC from [NextBSD](https://github.com/nextbsd/nextbsd-kernel) (CMU/OSF Mach via NextBSD 2015 and ravynOS), as the loadable `mach.ko` (or `options COMPAT_MACH`). Changes here: unload support, and Darwin processes (`SV_ABI_DARWIN`) get Mach state like native ones. |
| `sys/compat/darwin`, `sys/modules/darwin` | `darwin.ko`: Mach-O image activator (thin and universal arm64; dyld loaded after the executable), Darwin's arm64 syscall ABI (`svc #0x80`, number in x16, BSD calls >= 0, Mach traps < 0, platform calls 0x80000000), Darwin errno, the commpage at 0xFFFFFC000, a Darwin root at `compat.darwin.emul_path` (`/compat/darwin`, via `pwd_altroot`), translations of the calls whose flags or structures differ, libpthread's kernel interface. Depends on `mach.ko`. |
| `sys/arm64/arm64/trap.c` | `svc_handler()` asks the ABI (`sv_trap`) about non-zero `svc` immediates. |
| `sys/sys/sysent.h` | `SV_ABI_DARWIN`. |
| `sys/kern/kern_event.c`, `sys/sys/event.h`, `sys/kern/syscalls.master`, `sys/vm/swap_pager.c` | NextBSD patches Mach needs: `mach_knote_enqueue()`, the `EVFILT_MACHPORT` slot, a wider dynamic syscall band, the swap low-space event. |
| `sys/arm64/conf/GENERIC-MACH` | GENERIC for this; Mach comes from `mach.ko`. |

Constants and structure layouts come from Apple's xnu, dyld, Libc and
libpthread sources (apple-oss-distributions, via Darling's copies).

## Build and use

```sh
cd sys/arm64/conf && config -s $SRC/sys -d $OBJ/GENERIC-MACH GENERIC-MACH
cd $OBJ/GENERIC-MACH && make -j10 SRCTOP=$SRC
for m in mach darwin; do
    make -C $SRC/sys/modules/$m SRCTOP=$SRC SYSDIR=$SRC/sys \
        KERNBUILDDIR=$OBJ/GENERIC-MACH MAKEOBJDIRPREFIX=$OBJ/mod
done
kldload darwin            # loads mach.ko first
```

Put Darling's staged root at `/compat/darwin`, then run any arm64 Mach-O
program. `sysctl compat.darwin.debug=1` logs every call that isn't
implemented yet.
