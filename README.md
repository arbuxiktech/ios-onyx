<p align="center">
  <img src="Documentation/assets/banner.svg" alt="ios-hyper-onyx: iOS 27 on POCO F7 (SM8735)" width="100%">
</p>

# ios-hyper-onyx

iOS 27.0 (`24A437`, `iPhone12,1` base OS) on the **POCO F7** (*onyx*, Snapdragon 8s Gen 4 / SM8735), based on [melvincarroz/ios-hyper](https://github.com/melvincarroz/ios-hyper) and HakiOS.

Built on Apple's open-source XNU kernel (`xnu-12377.121.6`) with native Qualcomm drivers and open-source graphics/compatibility stacks: [NOTICE.md](NOTICE.md) credits them all.

**Nothing of Apple's, Xiaomi's or Qualcomm's is in this repository.** You build everything on your own computer from files you have: Apple's iOS download (IPSW) and your own phone's firmware, which a script copies off the phone (read-only) or extracts from a HyperOS ROM.

> This is an experimental, unofficial project. It needs an unlocked bootloader. Always test with temporary `fastboot boot` first — you use it at your own risk.

## Start here

**[Complete POCO F7 build guide](docs/BUILD.md)** · **[Booting & image variants](docs/BOOTING.md)** · **[Hardware & driver map](docs/DRIVERS.md)** · **[Upstream ios-hyper guide](Documentation/ios-hyper-guide.md)**

In short:

```sh
tools/ios-hyper/phone/pull-phone.sh ~/onyx-phone-pull         # your phone's files (HyperOS, read only)
# Or extract offline from a HyperOS fastboot/OTA ROM images/ folder:
# python3 tools/ios-hyper/onyx/pull-rom.py /path/to/rom/images ~/onyx-phone-pull

cp ios-hyper.conf.example ios-hyper.conf                      # set IPSW, PHONE_PULL, THEOS
./ios-hyper-build.sh                                          # fetches pinned deps and builds for BOARD=onyx
```

## What works

| Area | |
|---|---|
| Boot | RAM-resident boot chain (`ram_boot_shim.S` → Mu-Silicium `onyxPkg` UEFI → `loader.efi` → XNU) packaged as an Android v4 boot image for `fastboot boot` |
| Storage | Native SM8735 UFS driver (`0x01d84000`, `ufs_native=1 ufs_write=1`); iOS system image on `ios` partition (`root_apfs=ufs_ios`) with persistent `/private/var` (`var_flash=ufs`) |
| Display | 120 Hz AMOLED (`1280×2772`, `o10u`), `fbscale=2` default (`DIAGNOSTIC_ALL_SHARP` for native 3×), direct scanout, `island=2868` layout |
| Brightness | Real panel DCS backlight (`15`–`0x3fff`, MSB first) controlled by Control Center and Settings |
| Touchscreen | Novatek NT38771 on QUPv3 wrapper 1 SE4 — GPI DMA (`touch_spi=1`) and bit-banged GPIO SPI fallback (`touch_spi=0`) |
| Volume / Power Buttons | PMK8550 power-on (`0x013`) and PMXR2230 volume-up (`0x18d`) |
| Vibration / Haptics | Silicon Integrated SIH6887 LRA (`0x6b`, GPIO `12`/`13`, RST `38`) in `haptic.c` (`haptic=5`); `board.dts` also lists AW8697 (`0x5a`) fallback |
| Flashlight | PMXR2230 flash LED (`0x1ee`, 150 mA, `torch=3`) from Control Center or the lock screen |
| Graphics | Adreno 825 (`0x44030020`, `gen80600_gmu.bin`, bin `0xd8` 264–1025 MHz default / `0x00`/`0xf2` 264–1150 MHz) via Mesa Turnip (Vulkan), `metal2vulkan` (Metal), and OSMesa/zink (OpenGL ES) |
| Wi-Fi | WCN7750 through Linux `ath12k` (`kernel/lx/src/lx_bus_ath12k.c`), `bd_o10ugl.elf`, `regdb.bin`, 2.4/5 GHz |
| Bluetooth | WCN7750 UART (`0x00898000`, `ornbtfw10.tlv`, `ornnv10.bin`, eGPIO pins `40..43`) |
| Sound & Voice | ADSP (`sm8850_dsp.c`), speaker amps, WCD9378 dual analog microphones (`sm8735_mic.inc`), voice calibration (`voice-cal.bin`, `voice_audio=1 adsp_mic_ios=2`) |
| Cameras | CamSS 980 SM8735 backend (`camera_sm8735.inc`, `cam=5`): IMX882 rear wide (C-PHY), OV20B40 front (D-PHY), OV08F rear ultra-wide (D-PHY) |
| Sensors | ADSP SSC (`ssc=3`): accelerometer, gyroscope, magnetometer, ambient light, proximity, orientation |
| Cellular / Modem | MPSS (`mpss=1`), signal/registration (`cell=1`, confirmed on phone), SMS, IPA 5.5 (`onyx_map`, `cell_data=1` still experimental) |
| Battery / Charging | TI BQ27Z561 fuel gauge (I²C `0x55`, GPIO `36`/`37` in `vbat.c`) + ADSP PD/JEITA charging limits (`sm8735_charge.inc`, `charge=0\|1\|2`) |
| Video | H.264/HEVC software decode (FFmpeg) + OpenH264 encoder; Iris 3 (`vpu30_2v.mbn`, `0xaa00000`) probe-only (`vpu_test=1`) |
| SSH | Dropbear key-only SSH over Wi-Fi (`darwin/userland/ssh.sh`; keys live outside the repo at `../ssh/` and are omitted when `SHARE=1`) |
| Apps & Store | Decrypted IPA sideloading; optional `external/apple-auth-store` (`ios-auth-compat=1 ios-store-compat=1`) and `external/redwood` (`apple_id=1`) compat layers |

## Not yet

- Hardware video encode/decode (Iris 3 is bring-up probe only).
- USB data/networking while iOS runs (use Wi-Fi Dropbear SSH).
- Some games/apps still show Adreno 825 shader/texture glitches or resolution quirks.
- Approximate battery gauge and charging status.
- Siri / Apple Intelligence, AirDrop, CarPlay, Touch ID, Dual SIM, NFC, altimeter.
- FairPlay-encrypted App Store apps require the user's own legitimate enrollment/key (`fairplayd` does not run here; no DRM circumvention tools or keys are included).

## Layout

| Path | What |
|---|---|
| `ios-hyper-build.sh` | One-command `onyx` build orchestrator (supports `STEP=` / `ONLY=`) |
| `docs/` | POCO F7 (`onyx`) guides: [BUILD](docs/BUILD.md), [BOOTING](docs/BOOTING.md), [DRIVERS](docs/DRIVERS.md), [KERNEL](docs/KERNEL.md), [UEFI](docs/UEFI.md), [SSH & Debug](docs/SSH_AND_DEBUG.md), [Porting Notes](docs/PORTING_NOTES.md) |
| `Documentation/` | Full upstream HakiOS / `ios-hyper` technical documentation and diagrams ([index](Documentation/README.md)) |
| `arch/arm64/boot/dts/onyx/` | POCO F7 (`SM8735` / `tuna`) device package (`board.dts`, `soc.dtsi`, [README](arch/arm64/boot/dts/onyx/README.md)) |
| `drivers/board/` | Qualcomm & `onyx` hardware drivers (Adreno 825, NT38771, CamSS, ADSP, WCN7750, UFS, haptics, thermal) |
| `drivers/iokit/` | IOKit shims (`MiniIOMobileFramebuffer`, `MiniIOSurface`, `BoardGPU`, HID, network) |
| `kernel/` | XNU `12377.121.6` patch series (`patches/`), added files (`overlay/`), and `ath12k` compat layer (`lx/`) |
| `uefi/` | Mu-Silicium `onyxPkg` + `build-onyx.sh` + `BASE-onyx.txt` + `patches/mu-silicium.patch` |
| `components/` | iOS userland components (Metal plugin, OpenGL, camera, audio, cellular, sensors, tweaks, auth/store shims) |
| `darwin/` | IPSW unpack, `fips26.py`, `inj26.sh`, `metal27.sh`, `opengl27.sh`, `root26-darwin.sh`, `mkimage26.py`, `ssh.sh` |
| `external/` | Pinned external recipes + patches ([external/README.md](external/README.md)): Turnip, `metal2vulkan`, OSMesa, `ath12k`, FFmpeg, OpenH264, Procursus, `ipatool`, `unfairplay`, `sapd`, Face ID, `redwood`, `apple-auth-store` |
| `tools/ios-hyper/` | Boot image & phone scripts (`package-onyx.py`, `patch-onyx-uefi.py`, `chainload.c`, `onyx/`, `audio/`, `phone/`, `tests/`) |
| `workbench/` | Host unit tests (run without a phone via `bash workbench/run.sh`) |
| `firmware/` | Placeholder README only — proprietary firmware stays local and git-ignored |

## Documentation

| Guide | What it answers |
|---|---|
| [docs/BUILD.md](docs/BUILD.md) | Step-by-step Linux build (automated `./ios-hyper-build.sh` + manual per-step commands) |
| [docs/BOOTING.md](docs/BOOTING.md) | `fastboot boot`, `ios` partition layout, every boot image variant, boot arguments, recovery to HyperOS |
| [docs/DRIVERS.md](docs/DRIVERS.md) | Full SM8735 / POCO F7 hardware register, GPIO, PPID, firmware, and driver map |
| [docs/KERNEL.md](docs/KERNEL.md) | XNU `12377.121.6` patch series, `overlay/`, `lx/`, and editing/exporting kernel changes |
| [docs/UEFI.md](docs/UEFI.md) | Mu-Silicium `onyxPkg`, boot chain diagram, memory map, and 64 MiB payload limit |
| [docs/SSH_AND_DEBUG.md](docs/SSH_AND_DEBUG.md) | Wi-Fi Dropbear SSH, `SHARE=1` safe builds, `fb_numbers=1` overlay, host tests, troubleshooting |
| [docs/PORTING_NOTES.md](docs/PORTING_NOTES.md) | Everything changed from upstream `popsicle` (SM8850) to `onyx` (SM8735) and known limits |
| [external/README.md](external/README.md) | Every external dependency, pinned commit/hash, patch, and license |
| [kernel/patches/README.md](kernel/patches/README.md) | What each of the 7 XNU patches changes |
| [Documentation/README.md](Documentation/README.md) | Upstream HakiOS / `ios-hyper` deep technical documentation |

## Credits & License

Built on Apple's open-source XNU kernel, [melvincarroz/ios-hyper](https://github.com/melvincarroz/ios-hyper), HakiOS, Project Silicium's Mu-Silicium, Mesa (Turnip/OSMesa/zink), Linux `ath12k`, and the other open projects credited in [NOTICE.md](NOTICE.md). Licenses live in [LICENSES/](LICENSES/).
