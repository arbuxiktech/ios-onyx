# Thermal limiter

The phone heats up: before graphics were removed, a GPU sensor read 69.1 °C (`darwin26-boot.md`, item 14), and
`cpufreq=1` runs every core group at its top row with nothing holding it back. The kernel side is
`drivers/board/thermal.c` (the arithmetic is in
`board/thermal_core.h`). It is device-independent: the sensor and frequency controller addresses come
from the board's files.

## What it does

Once a second (`th_period_ms`), it reads every sensor of both TSENS controllers that has a reading. It never
writes to them, and it ignores implausible readings (below −40 °C or above 150 °C). Then, from the hottest reading:

| Hottest | Processors (each EPSS group's frequency row) | Panel |
| --- | --- | --- |
| ≥ `th_trip` (70.0 °C) | one row lower each second, down to the group's floor (1.0 GHz for the small cores, 1.1 GHz for the big ones) | capped, linearly down to 60 % |
| between `th_clear` and `th_trip` | stays where it is (hysteresis) | stays |
| ≤ `th_clear` (62.0 °C) | one row back each second | the cap rises with it |
| ≥ `th_critical` (95.0 °C) | the floor at once | 60 % |
| no reading at all | stays where it is: not knowing how hot it is is no reason to give rows back to a phone held back because it was hot | stays |
| a sensor that had readings silent, the others cool | nothing given back (held further if another is hot) until it answers again: the silent one may be the hot one | stays |

The limiter never raises a group above the row it found at start: without `cpufreq=1` the groups stay at their
300 MHz and it never writes. At the end of the run the rows are restored, so the loader is not left slow.

The panel's cap goes to `hakios_backlight_set_cap()` (`Documentation/backlight.md`, `hw.backlight.cap`): an AMOLED
at full white is heat as well, and an iPhone dims when hot. The GPU's speed is not changed here, because it
belongs to its GMU (`adreno_speed`). `hakios_thermal_step()` exposes how far things are held back, for when the
GPU driver wants to follow.

## Boot arguments and sysctl

| Boot argument | Default (`boot26.py`) | |
| --- | --- | --- |
| `thermal=0/1/2/3` | 0 (1) | off; read and log the hottest sensor every 10 s; hold back; (onyx) hold back, and HyperOS's own limits under it |
| `th3_gpu=`, `th3_game_pct=`, `th3_game_s=` | 2, 40, 5 | thermal=3: GPU caps in MHz (2), by places in the table as before 2026-12-22 (1), or left to the guard (0); GPU busy share and time for the game scene |
| `th3_lead=` | 8 | thermal=3: how much of (die minute-average − battery) is added to the battery's temperature, as 1/N, 5 °C at most; 0: the battery alone |
| `th_trip=`, `th_clear=`, `th_critical=` | 700, 620, 950 | tenths of a degree; must satisfy clear < trip < critical, otherwise the defaults are used (onyx with thermal=3: 800, 720) |
| `th_period_ms=` | 1000 | 100 to 10000 |

`sysctl hw.thermal`: `hottest` (tenths of a degree), `step`, `most`, and `trip`/`clear`/`critical`, which root can
change while running, for tuning without a new kernel.

## thermal=3: HyperOS's limits on onyx

Only values were taken, from the phone's own files. Xiaomi's `mi_thermald` is an Android program, and none of its code is
used here. The files are odm_a `/etc/thermal-normal.conf`, `thermal-charge.conf` and `thermal-mgame.conf`. They are
scenes 0, 27 and 19 in vendor_a `/etc/thermal-map.conf`, and they are stored AES-128-CBC encrypted (key and IV are both
`thermalopenssl.h`). Decrypted copies are in `~/.cache/onyx-vendor/thermal-src/decrypted/`, and `gen_tables.py` there
prints the C tables in `thermal.c` from them.

Skin temperature (°C) at or above trig → the most each group may run at (MHz); it is given back at or below the matching clr.

| Scene | cpu0 (group 0) | cpu2 (group 1) | cpu5 (group 2) | cpu7 (group 3) | GPU (kgsl cooling state) |
| --- | --- | --- | --- | --- | --- |
| normal | 40/45/48 → 1785/1516/1075 | 25/32/37/39/41/43 … 50 → 2707/2323/2073/1824/1516/1401 … 787 | 25 … 50 → 2707 … 480 | 25 … 48 → 2745/2284/2054/1785 … 787 | 15/40/45 → 4/5/8 |
| charge | as normal | as normal, but 1516 kept to 44 °C | as normal, but 1516 kept to 43 °C | as normal | as normal |
| game (mgame) | 43/46 → 1516/1075 | 36/42.5 … 46 → 2611/2208 … 633 | 36 … 46 → 1920/1824 … 633 | 36 … 46 → 2630/2284 … 787 | 15 → 3 |

Clear temperatures sit 1–2 °C below each trig. With the battery at 5 % or less (normal and game), groups 1/2/3 are also
capped at 1190/1190/1094 MHz, until it is back at 6 %.

What this system does differently from HyperOS:
- **Sensor.** Xiaomi's `VIRTUAL-SENSOR0` is a weighted sum of seven thermistors (battery, pa_therm0/1, quiet_therm,
  charger_therm, wifi_therm, cpu_therm). Only the battery's is read here (BQ27Z561, `vbat=1`), so it stands in for the
  sum. It lags behind the others, so `th3_lead` adds a part of what the die is above it.
- **Safety net.** The die limiter (`th_trip`/`th_clear`, TSENS) still runs underneath. Each group runs at the lower of
  its two rows, and never below its `floor-mhz` row (1500/1200/1200/1200), even where Xiaomi's last steps go lower.
- **GPU.** (2026-12-22) The states are held as the MHz they mean in the full part's table (`xm_state_mhz`). The normal scene
  leaves a cool phone uncapped; the game scene holds 937 MHz, 763 from 43 °C and 644 from 46 °C. The GPU governor's own
  lowest cap follows the warmth: 763 MHz under 37 °C, 644 from 37, 510 from 41 (load aimed at: 50, 65, 80 %). Before,
  nothing went under 763 MHz (`th3_gpu=1` counts places in the table again).
- **Game scene.** HyperOS picks the game scene from the app in front. Here it is chosen when the GPU is busy at least
  `th3_game_pct` % of the time for `th3_game_s` seconds, and left after 15 s below that.
- **Charge scene.** Used while the charger sees a supply.
- **Not ported:** CPU hotplug (`MONITOR-CCC`), LMh cluster limits, backlight, modem, Wi-Fi, NPU and charging current.

Log lines: `thermal: xm <scene>, skin N C (battery): cores at most a,b,c,d MHz, GPU state N (M MHz)` when something
changes, plus a status line every 10 looks. `sysctl hw.thermal.skin` and `hw.thermal.gpu_state` show the current values.

## Device data

The driver reads the board's row (`hakios_board()`): `thermal { }` and `cpufreq { }` of the SoC's file, and
`thermal { }` of the board's. For the SM7350 and SM7325 phones so far, whose board files are their
packages on the `devices` branch:
- TSENS `tsens_tm_physical` at 0x0c263000 and 0x0c265000;
- EPSS at 0x18591000, three groups of 0x1000;
- floors 1000/1100/1100 MHz.

`tools/boards.py new --dts` reads the first two from a device tree. A board without `thermal { }` is
told so and nothing is read. Without `cpufreq { }` in its SoC file the limiter only looks.

## Testing

`workbench/run.sh` runs:
- `thermal_test.c`: the arithmetic (sensor word, hottest reading, steps, hysteresis, rows, panel cap).
- `thermal_driver_test.c`: the driver itself, unchanged, against a model of two TSENS controllers and three EPSS
  groups. Scenarios:
  - off by default
  - looking only
  - heating then cooling, row by row, with the panel cap
  - hysteresis
  - critical, with restore at the run's end
  - never raising when `cpufreq` is off
  - silent sensors (all of them, or the hot one alone): nothing given back
  - tuning at run time
  - an unknown board
  - a contradictory policy

The tests run on the host and under qemu-aarch64.

On the phone:
1. `boot26.py` (`thermal=1`): the log gets `thermal: hottest sensor NN.N C` every ten seconds. These are the first
   numbers to compare with Android's readings for the same sensors.
2. `--boot-arg thermal=2`: under load (`cpuload=1000`), `thermal: ... held back N of M` should appear around
   70 °C, and the temperature should level off.
