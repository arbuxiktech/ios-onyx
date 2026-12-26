# Porting Notes: `popsicle` (SM8850) → `onyx` (SM8735)

This document summarizes the key hardware and software adaptations made when porting [melvincarroz/ios-hyper](https://github.com/melvincarroz/ios-hyper) (Xiaomi 17 Pro Max, SM8850 / Adreno 840 / WCN7880) to the **POCO F7 (`onyx`, SM8735 / Adreno 825 / WCN7750)**.

## Major Hardware Changes

- **Device Package (`arch/arm64/boot/dts/onyx/`)**:
  - Replaced SM8850 addresses with verified SM8735 (`tuna`) values from HyperOS `vendor_boot` + `dtbo` (`TLMM 0x0f100000`, `SPMI 0x0c400000`, `SMMU 0x15000000`, `cmd-db 0x81c60000`, `rsc 0x17a20000`, 4 EPSS domains `2+3+2+1`, `TSENS 0x0c228000..0x0c22b000`, `UFS 0x01d84000`, `splash_region 0xFC800000`).
- **GPU — Adreno 825 (`drivers/board/adreno_gen8.c`, `external/turnip/`)**:
  - Selected `gen80600_gmu.bin` and `gen80000_{sqe,aqe,zap}` firmware when `soc == "sm8735"`.
  - Set `CHIP_ID = 0x44030020` (2 slices, 8 MB GMEM), SM8735 `hub_rcgr`/`hub_aon`/`memnoc_gfx` clock offsets, and two speed-bin OPP tables (`d8` 264–1025 MHz default because reading the fuse reset the phone; `0x00`/`0xf2` 264–1150 MHz with `gpu8_fuse=1` or `gpu8_bin=`).
  - Added `Adreno (TM) 825` (`0x44030000`, `0x44030020`, `0xffff44030000`) to Turnip with `a8xx_vpc_cache_med` and A825 LRZ/clear-size fixes.
  - Added `gpu8_stock=1`, `gpu8_llcc=1`, and `gpu8_iocoherent=1` options matching HyperOS KGSL behavior.
- **Display (`MiniIOMobileFramebuffer.cpp`, `MiniIOSurface.cpp`, `LateFrame.h`, `SurfaceMarks.h`)**:
  - `1280×2772` @ 120 Hz video-mode AMOLED (`o10u`), `island=2868` layout, `fbscale=2` default for smooth 120 Hz scaling (`DIAGNOSTIC_ALL_SHARP` removes `fbscale=2` for native 3×).
  - Direct scanout (`fb_direct=1`) and double-buffered swap queue tuning.
- **Touch (`drivers/board/novatek_onyx.inc`, `novatek_gpi.inc`)**:
  - Implemented Novatek NT38771 bring-up on QUPv3 wrapper 1 SE4 (`0xa90000`): SRAM firmware upload on boot (`novatek_nt38771_o10u_fw_tm.bin`) and both bit-banged GPIO SPI (`touch_spi=0`) and GPI DMA (`touch_spi=1`, `gpi_dma1 0xa00000` GPII 0).
  - Note: GPIO 78 is shared with the panel TE (vsync) line, so the controller is polled rather than interrupt-driven.
- **Cameras (`drivers/board/camera_sm8735.inc`, `camera_onyx_*.h`)**:
  - Added SM8735 CamSS 980 backend for IMX882 (rear wide, C-PHY), OV20B40 (front, D-PHY), and OV08F (rear ultra-wide, D-PHY).
- **Audio, Microphones & Charging (`sm8735_mic.inc`, `sm8735_charge.inc`)**:
  - WCD9378 dual analog mic routing via VA macro (`0x7630000`) and SoundWire (`CODEC_DMA-LPAIF_RXTX-TX-3`).
- **Battery Gauge & Charging (`drivers/board/vbat.c`, `sm8735_charge.inc`)**:
  - Reads the TI BQ27Z561 fuel gauge over bit-banged I²C (`0x55`, GPIO 36 SDA / 37 SCL) and passes live readings to `sm8735_charge.inc`, which sends 5 V / 9 V PD and JEITA limits over ADSP `PMIC_RTR_ADSP_APPS` (`charge=0|1|2`, default `2`).
  - ADSP firmware stays off the small RAM root image by default on `onyx` (`ADSP_IN_ROOT != 1`) to stay under the 64 MiB payload limit.
- **Haptics (`drivers/board/haptic.c`)**:
  - Added dedicated Silicon Integrated SIH6887 LRA driver (I²C `0x6b`, GPIO 12/13, reset 38, RAM waveforms up to `0x1800`).
- **Wireless (`kernel/lx/src/lx_bus_ath12k.c`, `drivers/board/bt_uart.c`)**:
  - WCN7750 `ath12k` Wi-Fi (`bd_o10ugl.elf`, `regdb.bin`, SMMU stream `0x1400`).
  - WCN7750 UART Bluetooth (`0x00898000`, `ornbtfw10.tlv`, `ornnv10.bin`, eGPIO UART pins 40..43).
- **UEFI (`uefi/build-onyx.sh`, `uefi/onyxPkg/`)**:
  - Re-pinned to Mu-Silicium `08427148f2f344615b0106922aefdfaea6f1269c` (`RELEASE` build with working UFS).
- **Modem / IPA (`drivers/board/ipa.c`, `mpss.c`, `nas.c`, `cell.c`)**:
  - Added `onyx_map` for IPA 5.5 (`ipa@3e00000 + 0x140000 = 0x03f40000`, `gsi 0x03e04000`). Cellular signal is confirmed on device; `cell_data=1` IPA data path is still noted as experimental in `package-onyx.py`.
- **Optional Auth / Store Compat (`external/redwood/`, `external/apple-auth-store/`)**:
  - Added opt-in `ios-auth-compat=1` / `ios-store-compat=1` and `apple_id=1` hooks (default `0`).
  - `external/apple-auth-store/onyx-ios-hyper.patch` adapts `MobileInstallation` for non-APFS `/private/var` (`ramfs`), skips iOS 27's hanging `PostPurchaseInstallSheetTask` sheet, and skips synchronous `fairplayd` IPC in `installd` (`validateSinfWithError:` / `fairPlaySinfInfoWithError:`).

## Known Limitations

- **Hardware video encode/decode**: Iris 3 (`video_sm8735.inc`) is probe-only; playback uses FFmpeg software decode.
- **GPU edge cases**: Some games/apps still see occasional shader/texture glitches or resolution quirks on Adreno 825.
- **Cellular data**: Signal/registration and SMS/calls are implemented, while mobile data stability varies by carrier and config.
- **Battery gauge & charging**: Voltage-based percentage and conservative ADSP charging limits are approximate.
- **USB data/networking**: No USB tether/SSH over USB while iOS runs (use Wi-Fi Dropbear SSH).
- **FairPlay**: `fairplayd` does not answer on `ios-hyper`; this repository does not include any DRM circumvention tools or keys.
