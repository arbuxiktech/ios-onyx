# POCO F7 (`onyx`)

| Field | Value |
| --- | --- |
| Device | Xiaomi POCO F7 |
| Codename | `onyx` |
| SoC | Qualcomm Snapdragon 8s Gen 4 (`SM8735` / `tuna`), `soc.dtsi` |
| GPU | Adreno 825 (`0x44030020`, `gen8.6.0`, 2 slices, 8 MB GMEM) |
| Panel | `1280×2772` @ 120 Hz AMOLED (`qcom,mdss_dsi_o10u_36_02_0b_dsc_vid`), splash `0xFC800000` |
| Touch | Novatek NT38771 on QUPv3 wrapper 1 SE4 (`0xa90000` / `gpi_dma1 0xa00000`) |
| Wireless | Qualcomm WCN7750 (`ath12k` Wi-Fi + UART Bluetooth at `0x00898000`) |
| Cameras | IMX882 wide, OV20B40 front, OV08F ultra-wide |
| Storage | UFS at `0x01d84000` |
| Target OS | iOS 27.0 (`24A437`, `iPhone12,1` base OS, `island=2868` layout) |

## Device Files

- [`soc.dtsi`](soc.dtsi) — Verified SM8735 (`tuna`) physical register map: GCC/DISPCC, TLMM (`0x0f100000`), SPMI (`0x0c400000`), SMMU (`0x15000000`), AOSS/IPCC/SMEM, TSENS, 4-domain EPSS (`2+3+2+1`), RPMh (`cmd-db 0x81c60000`, `rsc 0x17a20000`), GICv3 (`0x17100000`), and UFS (`0x01d84000`).
- [`board.dts`](board.dts) — POCO F7 hardware descriptors: DCS backlight, PMK8550/PMXR2230 buttons & torch & RTC, thermal floors, haptic GPIOs, WCN7750 Wi-Fi/BT supplies & pins & firmware names, framebuffer base (`0xFC800000`), UEFI layout (`fd-base 0xA7100000`, `fd-size 0x300000`, Android header v4), and boot defaults.

All values were verified against HyperOS `vendor_boot` + `dtbo` device trees (`onyx-merged.dts`), which are not committed to this repository.

## Feature Flags & Drivers

Key features declared in `board.dts`:

- `buttons-pmic` (`buttons=1`)
- `torch-pm8350c` (`torch=3`)
- `cpufreq-epss` (`cpufreq=1`)
- `ddr-rpmh` (`ddr=2`)
- `gpu-gen8` (`gpu=1`)
- `wifi-wcn6750` (`wifi=1`, WCN7750 via `ath12k`)
- `bluetooth-wcn-uart` (`bt=2`)
- `modem-sm8850` (`mpss=1 cell=1`)
- `camera-sm8850` (`cam=5`, SM8735 backend in `drivers/board/camera_sm8735.inc`)

Novatek NT38771 touch (`drivers/board/novatek_onyx.inc` + `novatek_gpi.inc`) is selected directly by board name `"onyx"` in `drivers/board/drivers.c`.

## External Inputs Needed to Boot

This package alone does not contain proprietary files. A bootable build also requires:

1. UEFI image built from [`uefi/build-onyx.sh`](../../../../../uefi/build-onyx.sh) (`uefi/onyx/firmware.fd`) and your device FDT (`uefi/onyx/onyx.dtb`).
2. Firmware, sensor configs, and ACDB calibration extracted from your own POCO F7 (`tools/ios-hyper/phone/pull-phone.sh` or `tools/ios-hyper/onyx/pull-rom.py`).
3. Apple's iOS 27.0 (`24A437`) `iPhone12,1` IPSW downloaded locally.

See [`docs/BUILD.md`](../../../../../docs/BUILD.md) and [`docs/DRIVERS.md`](../../../../../docs/DRIVERS.md) for full details.
