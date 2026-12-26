# Booting & Image Variants (`onyx`)

## Safety First

- **Temporary RAM boot (`fastboot boot`)** never modifies the phone's flash partitions (rebooting returns straight to HyperOS):
  ```sh
  fastboot boot build/ios-hyper/out/ONYX_IOS_HYPER_PLAY.img
  ```
- **Never flash `boot`, `uefi`, or `vbmeta`** unless you explicitly intend to replace your Android boot chain and have full backups.
- **System image (`ios` partition)**: flashing `system27.sparse.img` overwrites whatever is currently on the `ios` partition:
  ```sh
  fastboot flash ios build/ios-hyper/out/system27.sparse.img
  ```

## Key Boot Image Variants (`tools/ios-hyper/package-onyx.py`)

`package-onyx.py` builds Android v4 boot images bundling `ram_boot_shim.S` + `firmware.fd` + payload (`loader.efi`, `kernel`, `flashboot.apfs`, `root.apfs`, cmdline). Use `ONYX_ONLY=<comma-separated names>` to package only what you need.

| Image | Purpose |
| --- | --- |
| `ONYX_IOS_HYPER_PLAY.img` | Everyday build: full driver set (GPU, Metal, touch GPI DMA, Wi-Fi, BT, camera, ADSP/speakers/mic/calls, haptics, sensors, modem/data), `fbscale=2`, `thermal=3`, `cpu_live=2`, `gpu8_stock=1 gpu8_llcc=1 gpu8_iocoherent=1`, no overlay. |
| `ONYX_IOS_HYPER_DIAGNOSTIC_ALL.img` | Same as `PLAY` plus on-screen diagnostics (`fb_numbers=1`). |
| `ONYX_IOS_HYPER_SAFE_BOOT.img` | Minimal bring-up baseline (`island=2796`, CPU-copy framebuffer `fb_direct=0`, no camera/BT/ADSP/modem/haptics). |
| `ONYX_IOS_HYPER_PLAY_APPLE.img` | `PLAY` + `apple_id=1` (`external/redwood` Apple ID/iCloud layer). |
| `ONYX_IOS_HYPER_PLAY_AUTHSTORE.img` | `PLAY` + `ios-auth-compat=1 ios-store-compat=1` (`external/apple-auth-store`). Uses kernel `onyx` defaults to fit the 525-char cmdline limit. |
| `ONYX_IOS_HYPER_DIAGNOSTIC_AUTHSTORE.img` | Same as `PLAY_AUTHSTORE` with `fb_numbers=1`. |
| `ONYX_IOS_HYPER_DIAGNOSTIC_AUTHSTORE_PAGER.img` | Same as `DIAGNOSTIC_AUTHSTORE` with `unixnu-fp-pager=1` (opt-in `/dev/unixnu_fp` pager). |
| `ONYX_IOS_HYPER_DIAGNOSTIC_ALL_SHARP.img` | `DIAGNOSTIC_ALL` at full 3× resolution (without `fbscale=2`). |
| `ONYX_IOS_HYPER_DIAGNOSTIC_TOUCH_DMA.img` | Step-by-step GPI DMA touch diagnostic (`touch_spi_show=1`). |
| `ONYX_IOS_HYPER_GAME_FAST.img` | Experimental scheduler/clock tuning (`cpu_live=3 core_tiers=1`). |
| `ONYX_IOS_HYPER_FREEZE_TEST.img` | Verbose return-to-loader hang report (`loader_return_after=180 selftest=2`). |
| `ONYX_IOS_HYPER_DIAGNOSTIC_VPU.img` | Runs the Iris 3 video coder probe (`vpu_test=1`). |
| `ONYX_IOS_HYPER_TEST_*.img` | Isolated single-subsystem test images (`BRIGHTNESS`, `HAPTIC`, `BLUETOOTH`, `CAMERA`, `SENSORS`, `SPEAKER`, `MIC`, `MODEM`, `BT_MODEM`, `MODEM_DATA`, `WIFI_GPU`, `DIRECT`, `SHARP`). |

## Important `onyx` Boot Arguments

| Flag | Meaning |
| --- | --- |
| `root_apfs=ufs_ios` | Mounts the iOS system volume from the `ios` UFS partition |
| `ufs=2 ufs_native=1 ufs_write=1` | Enables native SM8735 UFS driver with read/write support |
| `var_flash=ufs` | Persists `/private/var` on UFS flash (otherwise RAM only) |
| `fbscale=2` | Half-resolution scaling (880×1912 logical for `island=2868`); omit for native 3× |
| `island=2868` / `2796` | Display geometry / Dynamic Island layout (`iPhone19,3` style vs older `2796`) |
| `gpu8_stock=1` | HyperOS-matching GPU setup (ACD, memory vote, SMMU ACTLR, IRQ mode, fast GL readback) |
| `gpu8_llcc=1` | Enables GPU system-cache (LLCC) slices |
| `gpu8_iocoherent=1` | Enables coherent cached GPU buffers when boot coherence test passes |
| `touch_spi=1` / `0` | `1`: QUPv3 SE4 GPI DMA (fast, default in `PLAY`); `0`: bit-banged GPIO SPI fallback |
| `thermal=3` / `2` | `3`: HyperOS-style battery-temp scene limits; `2`: fixed die trip/clear (`th_trip`/`th_clear`) |
| `fb_numbers=1` | Draws live performance, GPU, touch, sensor, thermal, and debug lines on screen |
| `loader_return_after=N` | Returns to `loader.efi` after `N` seconds with the boot log |
| `selftest=1\|2\|3` | Diagnostics (`1`: data/haptic check; `2`: freeze/CPU report; `3`: same without flash writes) |
| `voice_audio=1 adsp_mic_ios=2` | Enables WCD9378 dual microphones and voice-call audio graphs |
| `cam=5` | Enables IMX882/OV20B40/OV08F SM8735 camera backend |
| `bt=2` | Enables WCN7750 UART Bluetooth |
| `mpss=1 cell=1 cell_data=1` | Modem bring-up, cellular service, and IPA data path |

See [../Documentation/boot-args.md](../Documentation/boot-args.md) for the full generated list of kernel boot arguments.

## Returning to HyperOS

Hold **Power + Volume Down** to enter fastboot (or force reboot). Because `fastboot boot` only runs from RAM, a normal reboot boots HyperOS cleanly.
