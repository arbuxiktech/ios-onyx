# UEFI & Boot Chain (`onyx`)

POCO F7 (`onyx`, SM8735) boots through a minimal RAM-resident chain wrapped in a standard Android boot v4 image:

```text
Android Bootloader (fastboot boot)
  └─ gzip(ram_boot_shim + SILICIUM_UEFI.fd + HakiOS payload) + onyx.dtb
       └─ ram_boot_shim.S       copies UEFI to 0xA7100000 & payload to 0xA8000000
            └─ SILICIUM_UEFI.fd (Mu-Silicium onyxPkg + XnuLoader hook)
                 └─ loader.efi  parses payload, initializes screen (0xFC800000) & UFS service
                      └─ XNU kernel + flashboot.apfs (md0) + root.apfs (/hakios)
```

## Memory Map & Limits

| Item | Value | Notes |
| --- | --- | --- |
| UEFI FD base | `0xA7100000` | Must match `board.dts` and `package-onyx.py` |
| UEFI FD size | `0x00300000` (3 MiB) | `uefi/build-onyx.sh` checks exact size |
| Payload base | `0xA8000000` | `PAYLOAD_BASE` in `package-onyx.py` & `chainload.c` |
| Payload max size | `67,108,864` bytes (64 MiB) | Enforced by `check_layout()` and `loader.efi` |
| Kernel + `root.apfs` limit | `0x08000000` | `RESIDENT_RD_OFFSET` from `KERNEL_VIRT_BASE` |
| Framebuffer base | `0xFC800000` | `1280×2772` `splash_region` |
| Kernel cmdline limit | `525` chars (user) | Loader prepends ~82 chars into XNU's 607-byte buffer |

## Building UEFI From Source

Pinned commits live in [`uefi/BASE-onyx.txt`](../uefi/BASE-onyx.txt) (`Mu-Silicium` `08427148f2f344615b0106922aefdfaea6f1269c` + submodules).

```sh
bash uefi/build-onyx.sh build/ios-hyper/uefi/onyx.fd
```

What `build-onyx.sh` does:
1. Clones/verifies `Project-Silicium/Mu-Silicium` and its submodules into `build/Mu-onyx` (override with `MU=DIR`).
2. Applies `uefi/patches/mu-silicium.patch` (adds `XnuLoader` hook into `BootManagerLib`).
3. Copies `uefi/onyxPkg/` into `Platforms/Xiaomi/onyxPkg`.
4. Builds `RELEASE` using `CLANGPDB` (`aarch64-linux-gnu-`) and writes the verified 3 MiB FD.

`uefi/build-onyx.sh` uses Silicium's `Binaries/onyx` directly and builds `RELEASE` (which sees UFS storage on `onyx`). `DtPlatformDxe` remains disabled because `loader.efi` receives the device tree from the payload.

## Key Files

- `uefi/BASE-onyx.txt` — Pinned Mu-Silicium & submodule SHAs.
- `uefi/build-onyx.sh` — Clean build script.
- `uefi/onyxPkg/` — Device DSC/FDF, `MemoryMapLib`, `ConfigurationMapLib`, `SilentFrameBufferSerialPortLib`.
- `uefi/patches/mu-silicium.patch` — XNU loader integration patch.
- `uefi/onyx/ram_boot_shim.S` — AArch64 boot shim prepended before `firmware.fd`.
- `tools/ios-hyper/chainload.c` + `tools/ios-hyper/patch-onyx-uefi.py` — Optional helper to replace the embedded loader inside an existing 3 MiB `firmware.v36.fd` with `chainload.efi` (LZMA1-repacked into FVMAIN).
