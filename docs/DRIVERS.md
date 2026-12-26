# POCO F7 (`onyx`, SM8735) Hardware & Driver Map

Every driver below uses `ios-hyper`'s native driver framework wired with verified POCO F7 (`onyx`, SM8735 / `tuna`) register addresses, GPIOs, SPMI PPIDs, and firmware names from `onyx-merged.dts` (`vendor_boot` + `dtbo`).

## Device Tree & Registration

- SoC register map: [`arch/arm64/boot/dts/onyx/soc.dtsi`](../arch/arm64/boot/dts/onyx/soc.dtsi)
- Board descriptors: [`arch/arm64/boot/dts/onyx/board.dts`](../arch/arm64/boot/dts/onyx/board.dts)
- Driver startup order: [`drivers/board/drivers.c`](../drivers/board/drivers.c) (`hakios_drivers_init()`)
- Board definitions: [`drivers/board/board.h`](../drivers/board/board.h)

## Subsystem Table

| Subsystem | Key Hardware Values | Driver Source(s) |
| --- | --- | --- |
| **Platform / SMP / GIC** | GICv3 dist `0x17100000`, redist `0x17180000` (stride `0x40000`), 8 cores (`mpidr 0x000..0x700`), PSCI `smc` | `kernel/patches/0002-platform-arm64.patch`, `drivers/iokit/GenericARMPE.cpp` |
| **TLMM / SPMI / RPMh / IPC** | TLMM `0x0f100000`, SPMI `0x0c400000` (cnfg `0x0c42d000`, obs `0x0c440000`), RPMh `cmd-db 0x81c60000` / `rsc 0x17a20000`, AOSS `0x0c300000`, IPCC `0x00406000`, SMEM `0x81d00000` | `drivers/board/tlmm.h`, `spmi.h`, `rpmh.h`, `cmd_db.h`, `ipc.h`, `smem.h`, `smp2p.h`, `scm.h` |
| **CPU Freq & DDR & Thermal** | 4 EPSS domains (`0x17d91000`, `0x17d94000`, `0x17d92000`, `0x17d93000`; `2+3+2+1`), TSENS `0x0c228000..0x0c22b000`, floors `1500/1200/1200/1200 MHz` | `drivers/board/cpufreq.c`, `cpufreq_hw.h`, `cputop.c`, `ddr.c`, `thermal.c` |
| **Storage (UFS)** | UFSHC `0x01d84000`, native RW + `ios` partition | `drivers/board/ufs.c`, `ufshc.c`, `ufshc.h`, `fs/ramfs/ramfs_flash.h` |
| **Display & Backlight** | `o10u` `1280×2772` @ 120 Hz video-mode AMOLED, splash `0xFC800000`, `dsi0 0x0ae94000`, `intf1 0x0ae36000`, DCS backlight `15`–`0x3fff` (MSB first) | `drivers/iokit/MiniIOMobileFramebuffer.cpp`, `MiniIOSurface.cpp`, `LateFrame.h`, `SurfaceMarks.h`, `drivers/board/backlight.c` |
| **GPU (Adreno 825)** | Chip ID `0x44030020` (`gen8.6.0`), `gen80600_gmu.bin`, `gen80000_{sqe,aqe,zap}`, 2 slices, 8 MB GMEM, `d8` (264–1025 MHz, default) & `0x00`/`0xf2` (264–1150 MHz) tables, `gpu8_fuse=0` default, LLCC slices | `drivers/board/adreno_gen8.c`, `adreno_gen8_regs.h`, `drivers/iokit/BoardGPU.cpp`, `external/turnip/mesa-85fda3b-popsicle.patch`, `external/metal2vulkan/`, `components/metal/` |
| **OpenGL ES** | OSMesa + zink on top of Turnip Vulkan | `external/osmesa/`, `components/opengl/`, `darwin/userland/opengl27.sh` |
| **Touchscreen** | Novatek NT38771 on QUPv3 wrapper 1 SE4 (`0xa90000`), `gpi_dma1 0xa00000` (GPII 0 static), `novatek_nt38771_o10u_fw_tm.bin` | `drivers/board/novatek_onyx.inc`, `novatek_gpi.inc`, `drivers/board/input.c`, `geni_spi.h` |
| **Buttons / Torch / RTC** | PMK8550 PON `0x013`, PMXR2230 Vol+ `0x18d`, Flash LED `0x1ee` (temp alarm `0x10a`, 150 mA, 5 mA step), RTC `0x061` | `drivers/board/buttons.c`, `torch.c`, `rtc.c` |
| **Wi-Fi (WCN7750)** | SMMU stream `0x1400`, DSP mem `0x97000000` (`0x01900000`), pins `35/80/32`, `bd_o10ugl.elf`, `regdb.bin` | `drivers/board/wifi.c`, `wlfw.c`, `qmi.c`, `nw.c`, `pk.c`, `lx.c`, `kernel/lx/src/lx_bus_ath12k.c`, `external/ath12k/` |
| **Bluetooth (WCN7750)** | UART SE `0x00898000` (wrapper `0x008c0000`), pins `40..43` (eGPIO), enable PPID `0x68b`, `sw-ctrl 80`, `ornbtfw10.tlv`, `ornnv10.bin` | `drivers/board/bt_uart.c`, `bt_host.c`, `bt_hci.h`, `bt_qca.h`, `drivers/iokit/BoardBluetooth.cpp`, `components/bluetooth/` |
| **Audio / Mic / Voice** | ADSP (`sm8850_dsp.c`), speaker amps, WCD9378 dual analog mic on VA macro (`0x7630000`, codec reset GPIO `150`), ACDB graphs generated locally | `drivers/board/sm8850_dsp.c`, `sm8735_mic.inc`, `cs35l43.c`, `speaker.c`, `audio.c`, `tools/ios-hyper/audio/` |
| **Haptics** | Silicon Integrated SIH6887 LRA driver (I²C `0x6b`, GPIO `12`/`13`, reset `38`, RAM waveforms up to `0x1800`) | `drivers/board/haptic.c`, `i2c_gpio.h`, `drivers/iokit/BoardHaptics.cpp` |
| **Cameras (CamSS 980)** | Rear wide IMX882 (4096×3072, CSIPHY3 C-PHY), front OV20B40 (2592×1458, CSIPHY4 D-PHY), rear ultra-wide OV08F (3264×2448, CSIPHY2 D-PHY) | `drivers/board/camera_sm8850.c`, `camera_sm8735.inc`, `camera_onyx_*.h`, `components/camera/` |
| **Sensors (SSC)** | ADSP Sensor Hub (`fastrpc_sm8850.h`, `ssc_sm8850.h`) | `components/sensors/` |
| **Modem / Cellular / IPA** | MPSS + QMI/NAS + IPA 5.5 (`onyx_map`, `ipa 0x03f40000`, `gsi 0x03e04000`) + SMS (`cell_data=1` experimental) | `drivers/board/mpss.c`, `nas.c`, `cell.c`, `ipa.c`, `apn.h`, `components/cellular/`, `components/calls/`, `components/sms/` |
| **Battery & Charging** | TI BQ27Z561 fuel gauge (I²C `0x55`, GPIO `36`/`37`: `mv`, `ma`, temp, `%`) + ADSP `PMIC_RTR_ADSP_APPS` charging limits (`charge=0\|1\|2`, default `2` for 5 V/9 V PD) | `drivers/board/vbat.c`, `sm8735_charge.inc`, `drivers/iokit/BoardBattery.cpp` |
| **Video Coder (Probe)** | Iris 3 (`qcom,tuna-vidc` at `0xaa00000`, `videocc 0xaaf0000`, `VPU_MEMORY 0x95f00000` 8 MB, `VPU_PAS 9`, `vpu30_2v.mbn`), probe only (`vpu_test=1`, `vpu_test_stage=N`) | `drivers/board/video_sm8735.inc` |

## Phone-Generated Headers (Excluded From Git)

These three headers are generated from your own phone's ACDB database by `tools/ios-hyper/phone/arrange-phone-files.py` and copied into `drivers/board/` only during local builds (never committed):

- `drivers/board/sm8850_adsp_graph.h`
- `drivers/board/sm8850_adsp_graph_rec.h`
- `drivers/board/sm8850_adsp_voice.h`
