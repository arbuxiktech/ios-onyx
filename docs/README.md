# Documentation Index (`ios-hyper-onyx`)

## POCO F7 (`onyx`, SM8735) Guides

- [BUILD.md](BUILD.md) — Complete Linux build pipeline from source to bootable images, including `onyx`-specific flags and pitfalls.
- [BOOTING.md](BOOTING.md) — Temporary `fastboot boot`, `ios` partition layout, boot image variants, boot-args, and returning to HyperOS.
- [DRIVERS.md](DRIVERS.md) — Complete SM8735 / POCO F7 hardware and driver map (addresses, GPIOs, SPMI PPIDs, firmware names, source files).
- [KERNEL.md](KERNEL.md) — XNU `12377.121.6` patch series, `kernel/overlay/`, `kernel/lx/` (`ath12k`), rebuild and export workflow.
- [UEFI.md](UEFI.md) — Mu-Silicium `onyxPkg`, `mu-silicium.patch`, RAM boot shim, `chainload.c`, memory map, and the 64 MiB payload limit.
- [SSH_AND_DEBUG.md](SSH_AND_DEBUG.md) — Wi-Fi Dropbear SSH, `SHARE=1` builds, on-screen diagnostics (`fb_numbers=1`), host unit tests, and troubleshooting.
- [PORTING_NOTES.md](PORTING_NOTES.md) — Summary of differences between upstream `ios-hyper` (`popsicle`, SM8850) and `onyx` (SM8735), plus known limits.

## Device Package & Upstream References

- [../arch/arm64/boot/dts/onyx/README.md](../arch/arm64/boot/dts/onyx/README.md) — `board.dts` and `soc.dtsi` overview.
- [../external/README.md](../external/README.md) — Pinned external recipes and patches (Turnip, metal2vulkan, OSMesa, ath12k, FFmpeg, Procursus, etc.).
- [../kernel/patches/README.md](../kernel/patches/README.md) — Per-patch XNU change map.
- [../Documentation/README.md](../Documentation/README.md) — Upstream HakiOS / `ios-hyper` technical documentation (`architecture.md`, `boot-args.md`, `drivers.md`, `kconfig.md`, `metal-plugin.md`, `porting.md`, `troubleshooting.md`, etc.).
