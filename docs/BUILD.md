# Building `ios-hyper-onyx` on Linux

This guide covers building the POCO F7 (`onyx`, SM8735) iOS 27.0 (`24A437`) port on Linux from clean source code.

> **One-command build:** `./ios-hyper-build.sh` builds exclusively for `onyx`. Once `ios-hyper.conf` is configured (step 2 below), you can run `./ios-hyper-build.sh` directly, run individual steps with `STEP=<name>` / `ONLY=<name>`, or follow the explicit manual commands below.

## 1. Prerequisites

Host tools required (run `bash scripts/check-env.sh` to verify what is already installed):

```sh
git curl python3 make clang lld ld.lld llvm-ar llvm-objcopy lld-link \
zstd xz 7z unzip cmake ninja bison flex go cargo rustup \
aarch64-linux-gnu-objcopy ipsw rsync libssl-dev
```

Additional SDK/toolchain requirements:

- **Theos + `iPhoneOS16.5.sdk`** at `$THEOS/sdks/iPhoneOS16.5.sdk` with the Linux iOS toolchain linker at `$THEOS/toolchain/linux/iphone/bin/ld`.
- **Rust** (`1.99.1` recommended by `external/README.md`) with target `aarch64-apple-ios`.
- **LLVM** (`clang`, `lld`, `ld.lld`, `llvm-ar`, `llvm-objcopy`).
- **Disk space**: plan for ~80–100 GB free for the unpacked IPSW, XNU source/objects, Mesa/Turnip/OSMesa, Rust target cache, and `system27.apfs`.
- **`img2simg`** (optional, from `android-sdk-libsparse-utils` / `android-tools`) if you want `package-onyx.py` to generate `system27.sparse.img`.

## 2. Inputs You Must Provide Locally

Nothing proprietary is checked into this repo. You need:

1. **Apple iOS 27.0 (`24A437`) IPSW for iPhone 11 (`iPhone12,1`)**:
   `iPhone12,1_27.0_24A437_Restore.ipsw`
2. **Your own POCO F7 (`onyx`) firmware, sensors, and audio calibration**, pulled either:
   - **Read-only from a rooted phone in HyperOS** (USB debugging + root granted to Shell):
     ```sh
     tools/ios-hyper/phone/pull-phone.sh ~/onyx-phone-pull
     ```
   - **Or extracted offline from a HyperOS fastboot/OTA ROM `images/` directory** (no root needed):
     ```sh
     python3 tools/ios-hyper/onyx/pull-rom.py /path/to/rom/images ~/onyx-phone-pull
     ```
     Use `--lp /path/to/unpacked_lp` if you already unpacked `vendor_a.img` and `odm_a.img`.

Create `ios-hyper.conf` (git-ignored) from the template:

```sh
cp ios-hyper.conf.example ios-hyper.conf
$EDITOR ios-hyper.conf
```

## 3. Arrange Phone Files & Stage Firmware

Arrange the pulled directory into `build/ios-hyper/phone`:

```sh
BINARIES="$PWD/build/Mu-onyx/Binaries" \
  python3 -I tools/ios-hyper/phone/arrange-phone-files.py ~/onyx-phone-pull build/ios-hyper/phone
```

Copy the generated ADSP headers and staged firmware into the local git-ignored locations:

```sh
cp build/ios-hyper/phone/audio/sm8850_adsp_*.h drivers/board/
rm -rf firmware/onyx/fw && mkdir -p firmware/onyx
cp -r build/ios-hyper/phone/fw firmware/onyx/fw
```

Also place your device FDT (`sys/firmware/fdt` from the pull) at `uefi/onyx/onyx.dtb` (git-ignored):

```sh
cp ~/onyx-phone-pull/sys/firmware/fdt uefi/onyx/onyx.dtb
```

Optional camera table helpers (only needed when regenerating headers from your own ROM):
- `tools/ios-hyper/onyx/erofs.py` — extract files from Android `vendor`/`odm` EROFS images without root.
- `tools/ios-hyper/onyx/camera-tables.py` — generate PHY / OV08F tables from `camera.ko` and sensormodule blobs.
- `tools/ios-hyper/onyx/sensormodule_v5.py` — inspect V5.2.1 sensormodule binaries as JSON.

## 4. Unpack the iOS 27.0 (`24A437`) IPSW

```sh
export IOS="$PWD/build/ios-hyper/ios27"
export OBJ="$IOS/obj"
export THEOS="${THEOS:-$HOME/theos}"
export BOARD=onyx

bash darwin/tools/unpack.sh /path/to/iPhone12,1_27.0_24A437_Restore.ipsw "$IOS"
```

## 5. Build Wi-Fi Runtime (`ath12k.o`) and Kernel

First build `ath12k.o` (Linux `ath12k` + `kernel/lx/` compat layer):

```sh
THEOS="$THEOS" bash external/ath12k/build.sh
```

Then assemble and build XNU (`xnu-12377.121.6` + `kernel/patches/` + `kernel/overlay/` + `drivers/`):

```sh
source kernel/env.sh
DARWIN_SDK="$THEOS/sdks/iPhoneOS16.5.sdk" \
PEACH_OBJECT="$XNUDEPS/external/ath12k/out/ath12k.o" \
BOARD=onyx \
XNU_SRC="$PWD/../xnu-12377-hakios" \
  bash kernel/build.sh

mkdir -p build/ios-hyper/boot
cp -L "$PWD/../xnu-12377-hakios/BUILD/obj/mach.development.bcm2837" build/ios-hyper/boot/kernel
```

> **Gotcha:** Always pass `XNU_SRC=...` as an environment variable, never as a positional argument (`kernel/build.sh` forwards positional arguments straight to `make`).

## 6. Strip `dyld_shared_cache` & Build Userland Libraries

```sh
# Ensure pacstrip is built
bash -c "source darwin/userland/env.sh > /dev/null"

rm -rf "$IOS/dyld-strip.new" && mkdir -p "$IOS/dyld-strip.new"
arch/arm64/tools/pacstrip cache "$IOS/dyld-strip.new" \
  "$IOS"/dyld/dyld_shared_cache_arm64e \
  "$IOS"/dyld/dyld_shared_cache_arm64e.[0-9]* > /dev/null

python3 -I darwin/tools/fips26.py "$IOS/dyld-strip.new" \
  95D6FCE4016D67584F802F33BDA7BA15A15FBDF92A0BAB2E94C36DF5EA664136 \
  9D12D07C22A54CA68163D38D95393F8F7F3D98A23360B5FF77433E49FF276BC2
mv "$IOS/dyld-strip.new" "$IOS/dyld-strip"

bash external/ffmpeg/build.sh
bash external/openh264/build.sh
bash darwin/userland/inj26.sh
```

## 7. Build External Graphics, Tools & Optional Auth Layers

Run in order (see `external/README.md` for pinned commits and licenses):

```sh
for r in \
  external/turnip/build.sh \
  external/metal2vulkan/build.sh \
  darwin/userland/metal27.sh \
  external/osmesa/build.sh \
  darwin/userland/opengl27.sh \
  external/procursus/build.sh \
  external/ipatool/build.sh \
  external/unfairplay/build.sh \
  external/sapd/build.sh \
  external/faceid/build.sh; do
  bash "$r"
done
```

Optional components (off by default unless their boot-args are set):

- `external/redwood/build.sh` — builds `libhakios-icloud.dylib` + `redwood_anisetted` (`apple_id=1`).
- `external/apple-auth-store/build.sh` — builds `libunixnu_apple_auth_store.dylib` + `unixnu-anisetted` (`ios-auth-compat=1 ios-store-compat=1`). Always pass `IOS="$PWD/build/ios-hyper/ios27" BOARD=onyx`.

## 8. Build `root.apfs`, `flashboot.apfs`, and `system27.apfs`

Build the small boot RAM disk (`/hakios`):

```sh
# Use SHARE=1 to omit local SSH keys and Wi-Fi credentials from the image
IOS="$PWD/build/ios-hyper/ios27" \
SENSORS_PACK="$PWD/build/ios-hyper/phone/sensors.pack" \
CAMERA_TUNE="$PWD/build/camera-tune" \
VOICE_CAL="$PWD/build/voice/voice-cal.bin" \
ROOT_SEED_IPAS="$PWD/build/ios-hyper/seed-ipas" \
BOARD=onyx \
SHARE=1 \
  bash darwin/userland/root26-darwin.sh

cp build/ios-hyper/ios27/root26-darwin.apfs build/ios-hyper/boot/root.apfs
cp build/ios-hyper/ios27/flashboot.apfs build/ios-hyper/boot/flashboot.apfs
```

> **Note:** On `onyx`, `root26-darwin.sh` defaults to `ROOT_LANG=pl` and `STORE_COUNTRY=143478-1,29` (Poland) unless overridden. Set `ROOT_LANG=none` and `STORE_COUNTRY=143441-1,29` (or your region) if you want different defaults.
>
> **Gotcha:** Always copy `build/ios-hyper/ios27/root26-darwin.apfs` to `build/ios-hyper/boot/root.apfs` before packaging — `package-onyx.py` reads from `build/ios-hyper/boot/`.

Build the Procursus/Sileo prefix and the iOS 27 system image:

```sh
bash components/tweaks/tools/mk-jb.sh

LAUNCHDAEMONS="$IOS/jobs26" \
METAL=1 \
MODEM_FW="$PWD/build/ios-hyper/phone/fw-system" \
BOARD=onyx \
FACEID_V165="$XNUDEPS/external/faceid/Vision.framework" \
SYSTEM_EXTRA="$OBJ/system-extra" \
  python3 darwin/tools/mkimage26.py --prune --metal build/ios-hyper/out/system27.apfs
```

## 9. Build UEFI & Package Boot Images

Build the 3 MB Mu-Silicium UEFI image for `onyx` (see [UEFI.md](UEFI.md)):

```sh
bash uefi/build-onyx.sh build/ios-hyper/uefi/onyx.fd
```

Package boot images (use `ONYX_ONLY=` to build just specific variants):

```sh
ONYX_ONLY=ONYX_IOS_HYPER_PLAY.img,ONYX_IOS_HYPER_DIAGNOSTIC_ALL.img \
  python3 tools/ios-hyper/package-onyx.py
```

`package-onyx.py` verifies:
- Total payload size ≤ **64 MiB** (`67,108,864` bytes).
- Kernel + `root.apfs` ends before `RESIDENT_RD_OFFSET` (`0x08000000`).
- Kernel command line ≤ **525** characters (leaving room for loader-prepended arguments inside XNU's 607-byte limit).
- Full gzip + DTB round-trip integrity.

Outputs land in `build/ios-hyper/out/`.
