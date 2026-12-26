# Kernel Architecture (`xnu-12377.121.6`)

The kernel is built from Apple's open-source **`xnu-12377.121.6`** (`ac9718fb1af618d5ce8678d0dc6e8a58f252216f`, see [`kernel/UPSTREAM`](../kernel/UPSTREAM)), assembled cleanly on Linux with upstream `clang` and `ld64`.

## Directory Structure

- `kernel/patches/` — Seven topic patches against Apple's files (mapped in `kernel/patches/series`):
  1. `0001-build.patch` — Linux/clang build plumbing, `config/MASTER`, `conf/files`, static kexts, `HAKIOS_OBJECTS`.
  2. `0002-platform-arm64.patch` — Loader boot protocol, GICv3, PSCI SMP, PAC handling, cache/DMA fixes.
  3. `0003-iokit.patch` — IOKit adaptations without Apple platform drivers.
  4. `0004-mach.patch` — Scheduling, IPC policy, panic/log hooks.
  5. `0005-vm.patch` — Shared region & dyld pager for PAC-stripped caches.
  6. `0006-bsd-process.patch` — Exec/code-signing/entitlements, Darwin 27 syscalls/sysctls, opt-in compat injection (`ios-auth-compat=1`, `ios-store-compat=1`).
  7. `0007-vfs.patch` — Root-in-memory, APFS/ramfs registration, Darwin attributes.
- `kernel/overlay/` — New files added directly into the XNU tree:
  - `bsd/kern/kern_minimac.c` — Lightweight MAC/sandbox hooks.
  - `bsd/kern/sandbox_blastdoor.h` — BlastDoor sandbox compatibility.
  - `bsd/kern/memory_floor.h` — Memory floor helper.
  - `bsd/kern/FairPlayPager.c` + `FairPlayPagerCore.h` — Optional `/dev/unixnu_fp` pager (gated behind `unixnu-fp-pager=1`, default `0`).
  - `bsd/pthread/pthread_kext_static.c` — Static pthread kext.
- `kernel/lx/` — Linux/FreeBSD compatibility layer (`lx_base.c`, `lx_80211.c`, `lx_wpa.c`, `lx_bus_ath12k.c`) linked with `external/ath12k` into `ath12k.o`.
- `drivers/board/` & `drivers/iokit/` — Symlinked/assembled into the XNU tree by `kernel/assemble.sh`.
- `arch/arm64/kernel/crash_notes.h` — Live on-screen notes & panic telemetry buffer (`fb_numbers=1`).

## Editing & Exporting Kernel Changes

1. Make changes inside the assembled tree (e.g. `../xnu-12377-hakios`), **not** directly by hand-editing `.patch` files.
2. Rebuild with:
   ```sh
   source kernel/env.sh
   DARWIN_SDK="$THEOS/sdks/iPhoneOS16.5.sdk" \
   PEACH_OBJECT="$XNUDEPS/external/ath12k/out/ath12k.o" \
   BOARD=onyx \
   XNU_SRC="$PWD/../xnu-12377-hakios" \
     bash kernel/build.sh
   ```
3. Export your changes back into `kernel/patches/`, `kernel/overlay/`, and `drivers/`:
   ```sh
   bash kernel/export.sh "$PWD/../xnu-12377-hakios"
   ```
4. Verify syntax/consistency checks if touching shared code:
   ```sh
   bash kernel/syntax-check.sh
   ```

See [`kernel/README.md`](../kernel/README.md) and [`kernel/patches/README.md`](../kernel/patches/README.md) for more detail.
