/*
 * Keeping the phone from getting hot, for any device of the Qualcomm kind: one driver; what differs
 * between devices is the board's data (board/board.h: thermal { } of arch/arm64/boot/dts/NAME/board.dts, thermal { } and
 * cpufreq { } of its SoC's file), and the arithmetic is board/thermal_core.h (tested on the host:
 * workbench/thermal_test.c, and the driver itself: workbench/thermal_driver_test.c).
 *
 * Every second the SoC's temperature sensors are read (every TSENS controller, every sensor that has a
 * reading: Linux's tsens-v2.c; read only, never written), and from the hottest of them:
 *
 *   - the processors: each group's (EPSS or OSM domain's: board/cpufreq_hw.h) frequency row is held back one row a second while the
 *     hottest is at or above th_trip, given back one row a second at or below th_clear, all the way down
 *     to the group's floor at once at th_critical. Never above the row the group was at when this started
 *     (cpufreq=1 raises them first; without it nothing is ever raised here), never below its floor (the
 *     first row at the profile's floor_mhz: the interface must stay usable);
 *   - the panel's light: hakios_backlight_set_cap(), from full when nothing is held back down to 60%
 *     when everything is (an AMOLED at full white is heat as well), as an iPhone dims when hot.
 *
 * At the run's end the rows are given back, so the loader is not left slow.
 *
 * The guard (popsicle, 2026-11-25; th_guard=0: off), in every mode but thermal=0, writes no clock of the cores': a step a
 * look more from TH_GUARD_TRIP, a step less at TH_GUARD_CLEAR, all at TH_GUARD_CRITICAL.
 *   - the GPU's highest speed is that many steps lower (hakios_thermal_guard(), read by board/adreno_gen8.c);
 *   - from TH_GUARD_PARK steps the scheduler is told to leave the prime cores alone until the guard is at 0 again
 *     (sched_perfcontrol_update_recommended_cores(), as board/cpufreq.c's parking; only with park_small=0, which leaves
 *     that call to nobody else). A prime core at the 4.4 GHz and more the boot loader leaves it at costs some six times
 *     what a performance core does for the same work (dynamic-power-coefficient 0x24c against 0xee in the device tree,
 *     times voltage squared), and the firmware answers the heat by slowing every core, the interface's too.
 * Under the firmware's own limits, which stay as they are.
 *
 * And every look a line, "tl: h at US hottest TENTHS sensor N limit MHz,... asked MHz,... gpu MHz": the
 * hottest sensor; each group's frequency as the hardware allows it now (EPSS's DOMAIN_STATE, the OSM's current vote: the limit its
 * own LMh, the SoC's limits-management hardware, sets when hot -- below the row asked for when it throttles,
 * whatever this driver does) and as asked (PERF_STATE's row); and the GPU's core clock as the SoC's frequency
 * counter measures it (hakios_adreno_core_mhz(); 0 while the GPU is not up). A frame rate that drops as the
 * phone warms is then told apart from one that is slow by itself (darwin/tools/frames.py shows them per gesture).
 *
 * Boot-args:
 *   thermal=0          off: nothing read
 *   thermal=1          (the default) looking only: a "tl: h" line a look, the hottest reading logged every
 *                      ten seconds, nothing written
 *   thermal=2          held back as above
 *   thermal=3          (onyx) as 2, and under it HyperOS's own limits for each group and the GPU (xm_scenes below)
 *   th_trip=N th_clear=N th_critical=N   in tenths of a degree (default 700, 620, 950)
 *   th_period_ms=N     how often it looks (default 1000)
 *
 * sysctl hw.thermal: hottest (tenths of a degree), step and most (how far held back, of how far it can
 * be), trip, clear, critical (root may change them while it runs: tuning without a new kernel; each 0 to 125.0 C,
 * and while the three are out of order the last policy that was in order stays in force).
 *
 * A SoC without EPSS whose firmware has SCMI performance domains (SM8845: scmi_perf=2) is held back the
 * same way, a domain's levels standing for the rows, from the highest the firmware allows down to the
 * level the domain was found at.
 *
 * Adding a device: the TSENS controllers ("tsens_tm_physical") and the frequency block ("cpufreq-hw") in its
 * SoC's file, the floors in its board file. GPU frequency is not touched here: the GPU's speed belongs to
 * its GMU (bsd/dev/board/adreno.c, boot-arg adreno_speed); hakios_thermal_step() tells it how far to go.
 */
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

#include "kernel.h"
#include "board.h"
#include "cpufreq_hw.h"
#include "thermal_core.h"
#include "log.h"

extern void hakios_backlight_set_cap(uint32_t level);
extern void hakios_tl(const char *format, ...) __printflike(1, 2);
extern uint32_t hakios_adreno_core_mhz(void);
extern int hakios_scmi_perf_domain(unsigned domain, uint32_t *found, uint32_t *top);
extern int hakios_scmi_perf_set(unsigned domain, uint32_t level);
extern void sched_perfcontrol_update_recommended_cores(uint32_t recommended_cores);
extern bool hakios_cpufreq_hold(unsigned d, uint32_t row);              /* board/cpufreq.c: a group that goes by its load */
extern uint32_t hakios_cpufreq_top(unsigned d, uint32_t otherwise);

#define say hakios_say

/* ---- what differs between devices: the board's data (board/board.h) -------------------------------- */

#define TH_CONTROLLERS          HAKIOS_TSENS_MAX        /* a SoC has up to so many TSENS controllers ... */
#define TH_SENSORS              16              /* ... of up to 16 sensors each */
#define TH_DOMAINS              HAKIOS_CPU_GROUPS       /* the groups of cores, at most (the board says how many) */

#define TSENS_STATUS(sensor)    (0xa0 + 4 * (sensor))
static const struct cpufreq_hw_layout *layout = &cpufreq_hw_layouts[HAKIOS_CPUFREQ_EPSS];  /* (the board's, at the start) */

static const struct hakios_board *this_board;      /* (hakios_board(), looked up once) */
static uint32_t mode = 1;
static struct th_policy policy = { 700, 620, 950 };
/*
 * The policy the thread holds to: the last one that was in order (clear < trip < critical). root may tune the three
 * in any order -- a trip lowered before its clear is, for a moment, under it -- and meanwhile the last good one
 * stays in force rather than a muddle of both.
 */
static struct th_policy in_force = { 700, 620, 950 };
/* No threshold above this, from a boot-arg or from root: the critical step is what keeps a phone that runs away
 * from cooking itself, and a critical of 150 C would be none (silicon's junction limit is about 125 C). */
#define TH_THRESHOLD_MOST       1250
static vm_offset_t tsens[TH_CONTROLLERS], epss[TH_DOMAINS];
static uint32_t top_row[TH_DOMAINS], floor_row[TH_DOMAINS], row_now[TH_DOMAINS];
static unsigned groups;                         /* how many groups of cores the board has */
static bool scmi;                               /* the groups are SCMI performance domains (no EPSS) */
static volatile int32_t hottest = TH_NONE;
static volatile uint32_t step, most;

#define HAKIOS_MMIO_SYNC
#include "mmio.h"

/* the rows of the board's groups, as text: "8 8 8" */
static const char *
rows_text(const uint32_t *rows, char *text, size_t size)
{
	size_t at = 0;

	text[0] = 0;
	for (unsigned d = 0; d < groups && at < size; d++) {
		at += (size_t)snprintf(text + at, size - at, "%s%u", d ? " " : "", rows[d]);
	}
	return text;
}

/*
 * tenths of a degree as text, "72.0" or "-0.5": the sign said by itself, as the tenths alone would lose it between 0 and -1 C
 * (-5 tenths divided by ten is 0, and "0.5" is warm where -0.5 is a phone left out in the frost)
 */
static const char *
tenths_text(int32_t t, char *text, size_t size)
{
	snprintf(text, size, "%s%d.%d", t < 0 ? "-" : "", t / 10 < 0 ? -(t / 10) : t / 10, t % 10 < 0 ? -(t % 10) : t % 10);
	return text;
}

/*
 * The sensors that have had a reading at some look. One of them silent now (no reading in four tries) is not a sensor
 * that is not wired up: it is one whose temperature is not known this look -- and it may well be the hottest, the one
 * the phone was held back for. Its silence is no reason to give anything back (th_thread).
 */
static bool answered[TH_CONTROLLERS * TH_SENSORS];

/*
 * the hottest reading of every sensor of every controller, and which it is (controller * 16 + sensor); `*silent`: how many
 * of the sensors that answered at an earlier look have no reading now
 */
static int32_t
read_hottest(unsigned *which, unsigned *silent)
{
	int32_t readings[TH_CONTROLLERS * TH_SENSORS], hot;
	unsigned n = 0;

	*silent = 0;

	for (unsigned c = 0; c < TH_CONTROLLERS; c++) {
		for (unsigned s = 0; s < TH_SENSORS; s++) {
			int32_t t = TH_NONE;

			/* a sensor caught between two readings has none for a moment: asked again */
			for (unsigned again = 0; tsens[c] != 0 && again < 4 && t == TH_NONE; again++) {
				t = th_tsens_tenths(rd(tsens[c] + TSENS_STATUS(s)));
			}
			if (t != TH_NONE) {
				answered[n] = true;
			} else if (answered[n]) {
				(*silent)++;
			}
			readings[n++] = t;
		}
	}
	hot = th_hottest(readings, n);
	*which = 0;
	for (unsigned i = 0; i < n && hot != TH_NONE; i++) {
		if (readings[i] == hot) {
			*which = i;
			break;
		}
	}
	return hot;
}

/* a row's frequency in a group's table, in MHz */
static uint32_t
row_mhz(unsigned d, uint32_t row)
{
	return cpufreq_hw_khz(rd(epss[d] + cpufreq_hw_row(layout, row))) / 1000;
}

/* the line of this look: the hottest, each group's frequency allowed and asked, the GPU's */
static void
tell_look(int32_t t, unsigned which)
{
	char limits[48] = "", asked[48] = "";
	size_t al = 0, aa = 0;
	uint64_t now_ns;

	for (unsigned d = 0; d < groups && epss[d] != 0; d++) {
		al += (size_t)snprintf(limits + al, sizeof(limits) - al, "%s%u", d ? "," : "", CPUFREQ_HW_XO_KHZ * (rd(epss[d] + layout->limit) & layout->limit_mask) / 1000);
		aa += (size_t)snprintf(asked + aa, sizeof(asked) - aa, "%s%u", d ? "," : "", row_mhz(d, rd(epss[d] + layout->perf_state)));
	}
	absolutetime_to_nanoseconds(mach_absolute_time(), &now_ns);
	hakios_tl("tl: h at %llu hottest %d sensor %u limit %s asked %s gpu %u\n", now_ns / 1000, t, which,
	    limits[0] ? limits : "-", asked[0] ? asked : "-", hakios_adreno_core_mhz());
}

/* a group's frequency table: its top row and the first row at or above its floor */
static void
read_table(unsigned d)
{
	uint32_t top_khz = 0, last = 0;

	floor_row[d] = UINT32_MAX;
	for (uint32_t row = 0; row < CPUFREQ_HW_ROWS; row++) {
		uint32_t khz = cpufreq_hw_khz(rd(epss[d] + cpufreq_hw_row(layout, row)));

		if (row > 0 && khz <= top_khz) {
			break;                  /* the table ends by repeating its last row */
		}
		top_khz = khz;
		last = row;
		if (floor_row[d] == UINT32_MAX && khz >= this_board->thermal.floor_mhz[d] * 1000) {
			floor_row[d] = row;
		}
	}
	/*
	 * never above where the group is now: this only holds back, it does not raise -- nor past the table's last row,
	 * whatever the register reads (Linux's qcom_cpufreq_get_freq() bounds it the same way); the rows written are between
	 * the floor and this one
	 */
	top_row[d] = row_now[d] = MIN(hakios_cpufreq_top(d, rd(epss[d] + layout->perf_state)), last);
	if (floor_row[d] == UINT32_MAX || floor_row[d] > top_row[d]) {
		floor_row[d] = top_row[d];
	}
}

#define PERIOD_MS       1000
static uint32_t period_ms = PERIOD_MS;          /* boot-arg th_period_ms (100 to 10000) */

/*
 * ---- thermal=3: HyperOS's own limits on onyx (POCO F7, SM8735) --------------------------------------------------------
 *
 * VALUES ONLY, from the phone's own files: odm_a /etc/thermal-normal.conf, thermal-charge.conf and thermal-mgame.conf
 * (mi_thermald's scenes 0, 27 and 19 in vendor_a /etc/thermal-map.conf; the files are AES-128-CBC, decrypted copies and
 * the table's maker are noted in Documentation/thermal.md). Xiaomi's daemon is an Android program; nothing of it is here.
 *
 * Each scene has, for each policy of cores (cpu0 = group 0, cpu2 = 1, cpu5 = 2, cpu7 = 3: soc.dtsi's domain-cores 2 3 2 1),
 * a ladder of skin temperatures: at or above trig[i] the group may run at most mhz[i], back below it at or under clr[i]
 * (as mi_thermald's "ss"/"monitor" sections say it: trig, clr, target). The GPU's ladder gives kgsl cooling states: state N
 * is the speed N places below the table's top (devfreq's cooling: 0 is the fastest), as hakios_thermal_guard()'s steps are.
 *
 * The skin temperature: Xiaomi's VIRTUAL-SENSOR0 is a weighted sum of seven thermistors (battery, pa_therm0/1, quiet_therm,
 * charger_therm, wifi_therm, cpu_therm). Only the battery's is read on this system (the BQ27Z561 gauge, vbat.c,
 * hakios_onyx_gauge()): it stands for the sum here, and it lags the others -- the die's own TSENS limiter (th_trip/th_clear,
 * the rows a step a second as in thermal=2) stays under it as the safety net: a group runs at the lower of the two rows.
 * No reading from the gauge (vbat=0, or older than 20 s): the ladders stay where they are, as for a silent TSENS.
 *
 * Scenes: "game" (thermal-mgame) while the GPU works th3_game_pct (40) % of the time or more for th3_game_s (5) s in a row,
 * left after 15 s below; else "charge" (thermal-charge) while the charger sees a supply; else "normal". Low battery
 * (MONITOR-BCL: at 5 % or less, back at 6 %): cpu2/cpu5/cpu7 at most 1190/1190/1094 MHz, in normal and game.
 * Never below a group's floor (board.dts floor-mhz: some of Xiaomi's last steps are 480-787 MHz). Lines: "thermal: xm ...".
 * Boot-args: thermal=3; th3_gpu=0 leaves the GPU to the guard alone; th3_game_pct=N th3_game_s=N.
 *
 * (12-22, the phone still got hot in games) What is ours in it, not Xiaomi's:
 *   - th3_gpu=2 (the default): the GPU's cooling states count places in a table that goes to 1150 MHz (the full part's), and
 *     this kernel takes the 1025 MHz one when the fuse is not read: the state's speed in MHz is held, not its place
 *     (xm_state_mhz). In a game 937, at a skin of 43 / 46 C 763 / 644: Xiaomi's has no step for that. 1: places, as before.
 *   - th3_lead=N (default 8, 0: none): the battery lags the glass by minutes. The die's hottest, averaged over a minute, less
 *     the battery's, an Nth of it, 5 degrees at most, is added: it stands for the thermistors by the SoC that are not read.
 *   - hakios_thermal_warm(): the GPU's governor keeps a high least speed and a low load for the interface's sake only while
 *     the phone is cool (adreno_gen8.c). Its least of 763 MHz was also the least the guard could ever hold it to.
 */
#define XM_STEPS        13
struct xm_ladder {
	uint8_t n;
	int16_t trig[XM_STEPS], clr[XM_STEPS];  /* tenths of a degree */
	uint16_t cap[XM_STEPS];                 /* MHz (cores) or a cooling state (GPU) */
};
struct xm_scene {
	const char *name;
	struct xm_ladder cpu[4], gpu;
};
enum { XM_NORMAL, XM_CHARGE, XM_GAME, XM_SCENES };
static const struct xm_scene xm_scenes[XM_SCENES] = {
	/* thermal-normal.conf */
	{ "normal", {
		  { 3, { 400, 450, 480 }, { 380, 430, 460 }, { 1785, 1516, 1075 } },                      /* [SS-CPU0] */
		  { 13, { 250, 320, 370, 390, 410, 430, 440, 450, 460, 470, 480, 490, 500 },
		    { 230, 300, 350, 370, 390, 410, 430, 440, 450, 460, 470, 480, 490 },
		    { 2707, 2323, 2073, 1824, 1516, 1401, 1401, 1401, 1401, 1286, 940, 787, 787 } },        /* [SS-CPU2] */
		  { 13, { 250, 320, 370, 390, 410, 430, 440, 450, 460, 470, 480, 490, 500 },
		    { 230, 300, 350, 370, 390, 410, 430, 440, 450, 460, 470, 480, 490 },
		    { 2707, 2323, 2073, 1824, 1401, 1401, 1401, 1401, 1401, 1286, 940, 787, 480 } },        /* [SS-CPU5] */
		  { 11, { 250, 320, 370, 390, 410, 430, 440, 450, 460, 470, 480 },
		    { 230, 300, 350, 370, 390, 410, 430, 440, 450, 460, 470 },
		    { 2745, 2284, 2054, 1785, 1478, 1363, 1228, 1094, 1094, 960, 787 } },                   /* [SS-CPU7] */
	  }, { 3, { 150, 400, 450 }, { 130, 380, 430 }, { 4, 5, 8 } } },                                  /* [MONITOR-GPU] */
	/* thermal-charge.conf */
	{ "charge", {
		  { 3, { 400, 450, 480 }, { 380, 430, 460 }, { 1785, 1516, 1075 } },                      /* [CHARGE-SS-CPU0] */
		  { 13, { 250, 320, 370, 390, 410, 430, 440, 450, 460, 470, 480, 490, 500 },
		    { 230, 300, 350, 370, 390, 410, 430, 440, 450, 460, 470, 480, 490 },
		    { 2707, 2323, 2073, 1824, 1516, 1516, 1516, 1401, 1401, 1286, 940, 787, 787 } },        /* [CHARGE-SS-CPU2] */
		  { 13, { 250, 320, 370, 390, 410, 430, 440, 450, 460, 470, 480, 490, 500 },
		    { 230, 300, 350, 370, 390, 410, 430, 440, 450, 460, 470, 480, 490 },
		    { 2707, 2323, 2073, 1824, 1516, 1516, 1401, 1401, 1401, 1286, 940, 787, 480 } },        /* [CHARGE-SS-CPU5] */
		  { 11, { 250, 320, 370, 390, 410, 430, 440, 450, 460, 470, 480 },
		    { 230, 300, 350, 370, 390, 410, 430, 440, 450, 460, 470 },
		    { 2745, 2284, 2054, 1785, 1478, 1363, 1228, 1094, 1094, 960, 787 } },                   /* [CHARGE-SS-CPU7] */
	  }, { 3, { 150, 400, 450 }, { 130, 380, 430 }, { 4, 5, 8 } } },                                  /* [CHARGE-MONITOR-GPU] */
	/* thermal-mgame.conf */
	{ "game", {
		  { 2, { 430, 460 }, { 420, 440 }, { 1516, 1075 } },                                      /* [MGAME-SS-CPU0] */
		  { 7, { 360, 425, 432, 439, 446, 453, 460 }, { 340, 415, 425, 432, 439, 446, 453 },
		    { 2611, 2208, 2073, 1920, 1516, 1286, 633 } },                                          /* [MGAME-SS-CPU2] */
		  { 7, { 360, 425, 432, 439, 446, 453, 460 }, { 340, 415, 425, 432, 439, 446, 453 },
		    { 1920, 1824, 1824, 1728, 1516, 1286, 633 } },                                          /* [MGAME-SS-CPU5] */
		  { 7, { 360, 425, 432, 439, 446, 453, 460 }, { 340, 415, 425, 432, 439, 446, 453 },
		    { 2630, 2284, 2054, 1785, 1670, 1478, 787 } },                                          /* [MGAME-SS-CPU7] */
	  }, { 1, { 150 }, { 130 }, { 3 } } },                                                            /* [MGAME-MONITOR-GPU] */
};
static const uint16_t xm_bcl_mhz[4] = { 0, 1190, 1190, 1094 };   /* [MONITOR-BCL] cpu2+cpu5+cpu7, battery at 5 % */
#define XM_GPU_MOST     9                       /* (TH_GUARD_MOST: the GPU's governor takes no more steps than that) */

extern bool hakios_onyx_gauge(int *mv, int *ma, int *hundredths, int *percent);    /* vbat.c */
extern bool hakios_onyx_charger(int *type, int *bus_uv, int *input_ma, int *state);
extern uint64_t hakios_gen8_busy_us(void);                                          /* adreno_gen8.c */
extern uint32_t hakios_gen8_speeds(uint32_t *mhz, uint32_t max);

static TUNABLE(uint32_t, xm_gpu_on, "th3_gpu", 2);
static TUNABLE(uint32_t, xm_game_pct, "th3_game_pct", 40);
static TUNABLE(uint32_t, xm_game_s, "th3_game_s", 5);
#define XM_GAME_LEAVE_S 15

static TUNABLE(uint32_t, xm_lead, "th3_lead", 8);
#define XM_LEAD_MOST    50                      /* tenths of a degree */
/* the full part's speeds, by cooling state (vendor_boot's qcom,gpu-pwrlevels) */
static const uint16_t xm_state_mhz[] = { 1150, 1100, 1050, 937, 873, 763, 688, 644, 510 };
static int32_t xm_die = TH_NONE;                /* the die's hottest, averaged over about a minute */
static int32_t xm_battery = TH_NONE;
static volatile uint32_t xm_warm;               /* 0 cool, 1 warm, 2 hot */

static bool xm_on;                              /* thermal=3 on an onyx with its four EPSS groups */
static unsigned xm_scene = XM_NORMAL;
static uint8_t xm_level[XM_SCENES][5];          /* each ladder's place (4 groups, the GPU), kept per scene */
static bool xm_bcl;
static uint32_t xm_row[TH_DOMAINS] = { UINT32_MAX, UINT32_MAX, UINT32_MAX, UINT32_MAX };
static volatile uint32_t xm_gpu;                /* the GPU's cooling state now (0: none) */
static volatile int32_t xm_skin = TH_NONE;
static uint32_t xm_busy_looks, xm_idle_looks;
static uint64_t xm_busy_then, xm_busy_at;

/* a ladder's next place for `t`: up past every trig it has reached, down past every clr it is at or under */
static uint8_t
xm_climb(const struct xm_ladder *l, uint8_t at, int32_t t)
{
	if (at > l->n) {
		at = l->n;
	}
	while (at < l->n && t >= l->trig[at]) {
		at++;
	}
	while (at > 0 && t <= l->clr[at - 1]) {
		at--;
	}
	return at;
}

/* xm-core begin (tools/ios-hyper/tests/thermal-skin-test.c) */
/* the average moved a little nearer to `t`: about a minute's, by looks of `ms` */
static int32_t
xm_average(int32_t was, int32_t t, uint32_t ms)
{
	int32_t part = (int32_t)(60000 / (ms != 0 ? ms : 1));

	if (t == TH_NONE || was == TH_NONE) {
		return t == TH_NONE ? was : t;
	}
	part = part < 1 ? 1 : part;
	/* (a difference smaller than `part` still moves it a tenth, or it would never arrive) */
	return was + ((t - was) / part != 0 ? (t - was) / part : (t > was) - (t < was));
}

/* the skin, from the battery and the die's average */
static int32_t
xm_skin_of(int32_t battery, int32_t die, uint32_t lead)
{
	int32_t more = lead == 0 || die == TH_NONE || die <= battery ? 0 : (die - battery) / (int32_t)MIN(lead, 1000u);

	return battery + MIN(more, XM_LEAD_MOST);
}

/* warm from 37 C (cool again at 35), hot from 41 (warm again at 39) */
static uint32_t
xm_warm_of(uint32_t was, int32_t skin)
{
	if (skin >= 410 || (was == 2 && skin > 390)) {
		return 2;
	}
	return skin >= 370 || (was >= 1 && skin > 350) ? 1 : 0;
}

/* the places below the top of `mhz[0..n)` (rising) that hold the GPU to `most` MHz, its slowest at least */
static uint32_t
xm_places(const uint32_t *mhz, uint32_t n, uint32_t most)
{
	uint32_t places = 0;

	while (places + 1 < n && mhz[n - 1 - places] > most) {
		places++;
	}
	return places;
}
/* xm-core end */

/* (adreno_gen8.c's governor) how warm the phone is to the hand: 0, 1, 2; 0 but with thermal=3 */
uint32_t hakios_thermal_warm(void);
uint32_t
hakios_thermal_warm(void)
{
	return xm_on && xm_gpu_on == 2 ? xm_warm : 0;
}

/* the highest of group d's rows, between its floor and its top, at `mhz` or under (the floor if none is) */
static uint32_t
xm_row_for(unsigned d, uint32_t mhz)
{
	for (uint32_t row = top_row[d]; row > floor_row[d]; row--) {
		if (row_mhz(d, row) <= mhz) {
			return row;
		}
	}
	return floor_row[d];
}

/* the GPU: the scene's game test, from how long the 3D core worked since the last look */
static void
xm_gpu_load(void)
{
	uint64_t busy = hakios_gen8_busy_us(), now = mach_absolute_time(), ns, pct;

	if (xm_busy_at == 0) {
		xm_busy_then = busy;
		xm_busy_at = now;
		return;
	}
	absolutetime_to_nanoseconds(now - xm_busy_at, &ns);
	pct = ns >= 1000 ? (busy - xm_busy_then) * 100 / (ns / 1000) : 0;
	xm_busy_then = busy;
	xm_busy_at = now;
	if (pct >= xm_game_pct) {
		xm_busy_looks++;
		xm_idle_looks = 0;
	} else {
		xm_idle_looks++;
		xm_busy_looks = 0;
	}
}

static void
xm_look(void)
{
	int mv, ma, hundredths, percent, type, bus_uv, input_ma, state;
	unsigned scene = xm_scene;
	bool gauge = hakios_onyx_gauge(&mv, &ma, &hundredths, &percent), changed = false;
	const struct xm_scene *sc;

	xm_gpu_load();
	if (scene != XM_GAME && (uint64_t)xm_busy_looks * period_ms >= (uint64_t)xm_game_s * 1000) {
		scene = XM_GAME;
	} else if (scene == XM_GAME && (uint64_t)xm_idle_looks * period_ms >= XM_GAME_LEAVE_S * 1000ull) {
		scene = XM_NORMAL;
	}
	if (scene != XM_GAME) {
		scene = hakios_onyx_charger(&type, &bus_uv, &input_ma, &state) && bus_uv > 4000000 ? XM_CHARGE : XM_NORMAL;
	}
	if (scene != xm_scene) {
		say("thermal: xm scene %s (was %s)\n", xm_scenes[scene].name, xm_scenes[xm_scene].name);
		xm_scene = scene;
		changed = true;
	}
	sc = &xm_scenes[scene];
	if (gauge) {
		bool bcl = scene != XM_CHARGE && (xm_bcl ? percent < 6 : percent <= 5);

		xm_battery = hundredths / 10;
		xm_skin = xm_skin_of(xm_battery, xm_die, xm_lead);
		{
			uint32_t warm = xm_warm_of(xm_warm, xm_skin);

			changed |= warm != xm_warm;
			xm_warm = warm;
		}
		for (unsigned i = 0; i < 4; i++) {
			uint8_t next = xm_climb(&sc->cpu[i], xm_level[scene][i], xm_skin);

			changed |= next != xm_level[scene][i];
			xm_level[scene][i] = next;
		}
		{
			uint8_t next = xm_climb(&sc->gpu, xm_level[scene][4], xm_skin);

			changed |= next != xm_level[scene][4];
			xm_level[scene][4] = next;
		}
		if (bcl != xm_bcl) {
			say("thermal: xm battery at %d %%: %s\n", percent, bcl ? "low-battery caps" : "low-battery caps off");
			xm_bcl = bcl;
			changed = true;
		}
	}
	{
		/* (the game's own GPU steps by the skin are not a ladder of the table's: looked at each time they are crossed) */
		static uint32_t band_was;
		uint32_t band = xm_skin >= 460 ? 2 : xm_skin >= 430 ? 1 : 0;

		changed |= scene == XM_GAME && band != band_was;
		band_was = band;
	}
	if (!changed && xm_row[0] != UINT32_MAX) {
		return;
	}
	{
		char text[96], degrees[16];
		size_t at = 0;
		uint32_t gpu_mhz[16] = { 0 }, n_gpu = 0, gpu = 0;

		for (unsigned d = 0; d < 4 && d < groups; d++) {
			uint8_t l = xm_level[scene][d];
			uint32_t mhz = l == 0 ? UINT32_MAX : sc->cpu[d].cap[l - 1];

			if (xm_bcl && xm_bcl_mhz[d] != 0) {
				mhz = MIN(mhz, xm_bcl_mhz[d]);
			}
			xm_row[d] = mhz == UINT32_MAX ? top_row[d] : xm_row_for(d, mhz);
			at += (size_t)snprintf(text + at, sizeof(text) - at, "%s%u", d ? "," : "", row_mhz(d, xm_row[d]));
		}
		if (xm_gpu_on) {
			gpu = xm_level[scene][4] == 0 ? 0 : sc->gpu.cap[xm_level[scene][4] - 1];
			n_gpu = MIN(hakios_gen8_speeds(gpu_mhz, 16), 16u);
			if (xm_gpu_on == 2 && n_gpu != 0) {
				uint32_t most_mhz = xm_state_mhz[MIN(gpu, sizeof(xm_state_mhz) / sizeof(xm_state_mhz[0]) - 1)];

				if (scene == XM_NORMAL && xm_warm == 0) {
					most_mhz = UINT32_MAX;  /* (cool: a touch's short burst at the top speed, as it was) */
				}
				if (scene == XM_GAME && xm_skin >= 430) {
					most_mhz = MIN(most_mhz, xm_skin >= 460 ? 644 : 763);
				}
				gpu = xm_places(gpu_mhz, n_gpu, most_mhz);
			}
			xm_gpu = MIN(gpu, XM_GPU_MOST);
		}
		say("thermal: xm %s, skin %s C: cores at most %s MHz, GPU state %u%s%u%s\n", sc->name,
		    xm_skin == TH_NONE ? "?" : tenths_text(xm_skin, degrees, sizeof(degrees)), text, xm_gpu,
		    n_gpu > xm_gpu + 1 ? " (" : "", n_gpu > xm_gpu + 1 ? gpu_mhz[n_gpu - 1 - xm_gpu] : 0,
		    n_gpu > xm_gpu + 1 ? " MHz)" : xm_gpu_on ? "" : " (th3_gpu=0)");
	}
}

static void
apply(uint32_t s)
{
	for (unsigned d = 0; d < TH_DOMAINS; d++) {
		uint32_t row = th_row(top_row[d], floor_row[d], s);

		if (xm_on && xm_row[d] != UINT32_MAX) {
			row = MAX(MIN(row, xm_row[d]), floor_row[d]);
		}

		if (d < groups && scmi && row != row_now[d]) {
			if (hakios_scmi_perf_set(d, row) == 0) {
				row_now[d] = row;
			}
		} else if (epss[d] != 0 && row != row_now[d]) {
			if (!hakios_cpufreq_hold(d, row)) {
				wr(epss[d] + layout->perf_state, row);
			}
			row_now[d] = row;
		}
	}
	hakios_backlight_set_cap(th_backlight_cap(s, most, 600));
}

static int poke;

#define TH_GUARD_MOST           9
#define TH_GUARD_PARK           2
/*
 * trip, clear, critical: tenths of a degree. (perf 2026-12-10, owner's item 3) 85 / 77 C, were 80 / 70: in the robot benchmark
 * the hottest sensor sat at 76-80 C, so a step taken at 80 was never given back (70 never came) and the GPU ran the whole
 * time at 646-967 MHz of its 1050, the prime cores parked from step 2. Boot-args th_gtrip=N th_gclear=N (tenths; 800 700 =
 * before); critical stays 100 C, and the SoC's own limits (LMh) are under all of it.
 */
/* (2026-12-11, owner for the calls default kernel: "back to 80/70" -- 85/77 gave no gain in the bench; th_gtrip=850 th_gclear=770
 * still picks the 12-10 values) */
static struct th_policy guard_policy = { 800, 700, 1000 };
static TUNABLE(uint32_t, guard_on, "th_guard", 1);
static volatile uint32_t guard;                 /* 0 to TH_GUARD_MOST */
static bool guard_may_park, guard_parked;

/*
 * Low Power Mode (2026-12-18): iOS's own switch, told here through sysctl kern.hakios.low_power by SpringBoard
 * (components/power/sb_lowpower.c). While it is on, everything that asks the guard how far to hold back is told at
 * least low_power_steps (the processors' and the GPU's governors), and the prime cores are parked.
 * Tuned to 3 steps (was 5): keeps prime cores parked for major cooling while leaving GPU at ~726-826 MHz for smooth UI.
 */
static TUNABLE(uint32_t, low_power_steps, "low_power_steps", 3);
static volatile uint32_t low_power;
static bool low_power_was;

/* how far the guard holds back now: 0 (not at all) to 9 */
uint32_t hakios_thermal_guard(void);
uint32_t
hakios_thermal_guard(void)
{
	uint32_t steps = guard;

	/* thermal=3: also the HyperOS scene's GPU cooling state, the larger of the two */
	if (xm_on && xm_gpu > steps) {
		steps = xm_gpu;
	}
	return low_power ? MAX(steps, MIN(low_power_steps, TH_GUARD_MOST)) : steps;
}

/* the prime cores (those the loader does not call small) left out of the scheduler's recommended ones, or given back */
static void
guard_park(bool park)
{
	const ml_topology_info_t *topology = ml_get_topology_info();
	uint32_t small = 0, all = 0;

	for (unsigned i = 0; i < topology->num_cpus && i < 32; i++) {
		uint32_t bit = 1u << topology->cpus[i].cpu_id;

		all |= bit;
		small |= topology->cpus[i].l2_access_penalty != 0 ? bit : 0;
	}
	if (!guard_may_park || small == 0 || small == all || park == guard_parked) {
		return;
	}
	sched_perfcontrol_update_recommended_cores(park ? small : all);
	guard_parked = park;
	say("thermal: the guard: the prime cores (%#x) %s\n", all & ~small, park ? "parked" : "back");
}

/*
 * (2026-12-07) Parked, the prime cores stay out for TH_GUARD_PARK_S at least, however soon the guard is back at 0: their hot spot
 * cools within a second of their stopping, and given back at once they made it again as fast -- 66 -> 81 -> 101.5 C, parked,
 * back, again, through iOS's whole start-up (dd4-120). Looked at every look the guard is at 0 (guard_look_idle()).
 */
#define TH_GUARD_PARK_S         20
static uint64_t guard_parked_at;

static void
guard_unpark_when_due(void)
{
	uint64_t ns;

	if (!guard_parked || low_power) {
		return;
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - guard_parked_at, &ns);
	if (ns >= (uint64_t)TH_GUARD_PARK_S * NSEC_PER_SEC) {
		guard_park(false);
	}
}

/* the switch as it is now, taken up by the thermal thread (the one that parks) */
static void
low_power_look(void)
{
	bool on = low_power != 0;

	if (on == low_power_was) {
		return;
	}
	low_power_was = on;
	say("thermal: Low Power Mode %s: the processors and the GPU held back %u steps at least\n", on ? "on" : "off",
	    on ? MIN(low_power_steps, TH_GUARD_MOST) : 0);
	if (on) {
		guard_park(true);
	} else if (guard == 0) {
		guard_park(false);
	}
}

static void
guard_look(int32_t t, unsigned silent)
{
	uint32_t next;

	low_power_look();
	if (!guard_on) {
		return;
	}
	next = th_next_step(guard, TH_GUARD_MOST, t, &guard_policy);
	if (next == 0 && guard == 0) {
		guard_unpark_when_due();        /* (parked, the guard back at 0 earlier than TH_GUARD_PARK_S after) */
	}
	if (next == guard || (silent != 0 && next < guard)) {
		return;
	}
	guard = next;
	say("thermal: the guard: %d tenths C: step %u of %u\n", t, next, TH_GUARD_MOST);
	if (next >= TH_GUARD_PARK) {
		if (!guard_parked) {
			guard_parked_at = mach_absolute_time();
		}
		guard_park(true);
	} else if (next == 0) {
		guard_unpark_when_due();
	}
}

/* each controller's hottest, as text: "41.2 63.0 ..." (what the whole-degree hottest is of) */
static const char *
controllers_text(char *text, size_t size)
{
	size_t at = 0;

	text[0] = 0;
	for (unsigned c = 0; c < TH_CONTROLLERS && at < size; c++) {
		int32_t hot = TH_NONE;

		for (unsigned s = 0; tsens[c] != 0 && s < TH_SENSORS; s++) {
			int32_t t = th_tsens_tenths(rd(tsens[c] + TSENS_STATUS(s)));

			hot = t > hot ? t : hot;
		}
		if (tsens[c] != 0) {
			at += (size_t)snprintf(text + at, size - at, " %d", hot == TH_NONE ? -273 : hot / 10);
		}
	}
	return text;
}

static void
th_thread(__unused void *argument, __unused wait_result_t result)
{
	uint32_t looks = 0, said_step = 0;
	bool held_for_silence = false;          /* (said once each time it begins) */

	for (;;) {
		unsigned which = 0, silent = 0;
		int32_t t = read_hottest(&which, &silent);

		hottest = t;
		if (epss[0] != 0 || looks % 10 == 0) {
			tell_look(t, which);            /* (no EPSS: no frequencies in it, and the log is small) */
		}
		guard_look(t, silent);
		if (xm_on) {
			xm_die = xm_average(xm_die, t, period_ms);
			xm_look();
		}
		if (mode >= 2) {
			/*
			 * applied at every look, not only when the step changes: apply() writes only the groups that are not
			 * where the step puts them, so a level the firmware refused (an SCMI channel busy, a call that timed
			 * out) is asked for again at the next look -- a step held at the critical temperature is not lost to
			 * one failed call
			 */
			struct th_policy now = policy;
			uint32_t next;

			if (now.clear < now.trip && now.trip < now.critical) {
				in_force = now;
			}
			next = th_next_step(step, most, t, &in_force);
			/*
			 * nothing given back while a sensor that has answered before is silent: the hottest of the others may be
			 * cool, but the silent one may be the one that was hot -- the processors' own, under them -- and taking the
			 * others' word for it gave the rows back, a step a look, to a phone that was held back because that one was
			 * hot. Held more when another is hot, given back once every sensor that answers answers again.
			 */
			if (silent != 0 && next < step) {
				if (!held_for_silence) {
					say("thermal: %u sensor%s that answered before %s silent: held back %u of %u, nothing given back until "
					    "every one answers again\n", silent, silent == 1 ? "" : "s", silent == 1 ? "is" : "are", step, most);
				}
				held_for_silence = true;
				next = step;
			} else if (silent == 0) {
				held_for_silence = false;
			}
			step = next;
			apply(step);
			if (step != said_step) {
				char rows[48], degrees[16];

				say("thermal: %s C: held back %u of %u (rows %s)\n", tenths_text(t, degrees, sizeof(degrees)),
				    step, most, rows_text(row_now, rows, sizeof(rows)));
				said_step = step;
			}
		}
		if (looks % 5 == 0) {
			uint32_t mhz[16] = { 0 }, n = xm_on ? MIN(hakios_gen8_speeds(mhz, 16), 16u) : 0, held = hakios_thermal_guard();

			/* (for the overlay, 40 characters: the skin, the battery and the die in degrees, what is held to what) */
			if (xm_on) {
				say("thermal: hot: %d b%d d%d %s cpu %u/%u gpu %u s%u\n", xm_skin == TH_NONE ? -1 : xm_skin / 10,
				    xm_battery == TH_NONE ? -1 : xm_battery / 10, t == TH_NONE ? -1 : t / 10, xm_scenes[xm_scene].name,
				    row_mhz(1, row_now[1]), row_mhz(3, row_now[3]), n > held ? mhz[n - 1 - held] : 0, step);
			} else {
				say("thermal: hot: d%d %s s%u guard %u\n", t == TH_NONE ? -1 : t / 10, mode >= 2 ? "die only" : "NO LIMITS", step, held);
			}
		}
		if (looks++ % 10 == 0) {
			char degrees[16];

			char all[64];

			say("thermal: hottest sensor %s C (controller %u sensor %u; each controller's hottest:%s), guard %u%s\n",
			    tenths_text(t, degrees, sizeof(degrees)), which / TH_SENSORS, which % TH_SENSORS,
			    controllers_text(all, sizeof(all)), guard, mode >= 2 ? "" : " (thermal=1: looking only)");
			if (xm_on) {
				char skin[16];

				say("thermal: xm %s, skin %s C, GPU state %u, game test %u/%u looks busy/idle\n", xm_scenes[xm_scene].name,
				    xm_skin == TH_NONE ? "?" : tenths_text(xm_skin, skin, sizeof(skin)), xm_gpu, xm_busy_looks, xm_idle_looks);
			}
		}
		assert_wait_timeout(&poke, THREAD_UNINT, period_ms, NSEC_PER_MSEC);
		thread_block(THREAD_CONTINUE_NULL);
	}
}

/* how far the processors are held back now, 0 to `*of` (for the GPU's driver, should it want to follow) */
uint32_t
hakios_thermal_step(uint32_t *of)
{
	if (of != NULL) {
		*of = most;
	}
	return step;
}

/* ---- sysctl hw.thermal ---------------------------------------------------------------------------- */

SYSCTL_NODE(_hw, OID_AUTO, thermal, CTLFLAG_RW | CTLFLAG_LOCKED, 0, "keeping the phone from getting hot");
SYSCTL_INT(_hw_thermal, OID_AUTO, hottest, CTLFLAG_RD | CTLFLAG_LOCKED, __DEVOLATILE(int32_t *, &hottest), 0,
    "the hottest sensor, tenths of a degree");
SYSCTL_UINT(_hw_thermal, OID_AUTO, step, CTLFLAG_RD | CTLFLAG_LOCKED, __DEVOLATILE(uint32_t *, &step), 0,
    "how far held back");
SYSCTL_UINT(_hw_thermal, OID_AUTO, most, CTLFLAG_RD | CTLFLAG_LOCKED, __DEVOLATILE(uint32_t *, &most), 0,
    "how far it can be held back");
SYSCTL_INT(_hw_thermal, OID_AUTO, skin, CTLFLAG_RD | CTLFLAG_LOCKED, __DEVOLATILE(int32_t *, &xm_skin), 0,
    "thermal=3: the skin reading HyperOS's limits go by (the battery's), tenths of a degree");
SYSCTL_UINT(_hw_thermal, OID_AUTO, gpu_state, CTLFLAG_RD | CTLFLAG_LOCKED, __DEVOLATILE(uint32_t *, &xm_gpu), 0,
    "thermal=3: the GPU's cooling state (speeds below its top)");
/* a threshold root sets: 0 to TH_THRESHOLD_MOST, or refused (EINVAL) and left as it was */
static int
sysctl_threshold SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg2)
	int32_t value = *(volatile int32_t *)arg1;
	int changed = 0;
	int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);

	if (error != 0 || !changed) {
		return error;
	}
	if (value < 0 || value > TH_THRESHOLD_MOST) {
		return EINVAL;
	}
	*(volatile int32_t *)arg1 = value;
	return 0;
}

SYSCTL_PROC(_hw_thermal, OID_AUTO, trip, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, &policy.trip, 0, sysctl_threshold, "I",
    "held back from, tenths of a degree");
SYSCTL_PROC(_hw_thermal, OID_AUTO, clear, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, &policy.clear, 0, sysctl_threshold, "I",
    "given back at, tenths of a degree");
SYSCTL_PROC(_hw_thermal, OID_AUTO, critical, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, &policy.critical, 0,
    sysctl_threshold, "I", "all the way at once, tenths of a degree");

/* kern.hakios.low_power: 1 while iOS's Low Power Mode is on; SpringBoard's (not root) to say, and root's */
SYSCTL_DECL(_kern_hakios);
static int
sysctl_low_power SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	int32_t value = (int32_t)low_power;
	int changed = 0;
	int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);

	if (error != 0 || !changed) {
		return error;
	}
	if (value != 0 && value != 1) {
		return EINVAL;
	}
	low_power = (uint32_t)value;
	wakeup(&poke);
	return 0;
}

SYSCTL_PROC(_kern_hakios, OID_AUTO, low_power, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED, NULL, 0,
    sysctl_low_power, "I", "iOS's Low Power Mode");

/* ---- start and end ------------------------------------------------------------------------------- */

void
hakios_thermal_init(void)
{
	thread_t thread;
	int32_t value;

	PE_parse_boot_argn("thermal", &mode, sizeof(mode));
	if (mode == 0) {
		return;
	}
	this_board = hakios_board();
	if (this_board == NULL || this_board->thermal.tsens[0] == 0) {
		say("thermal: this board's file has no thermal { } (arch/arm64/boot/dts/NAME/board.dts): nothing read\n");
		mode = 0;
		return;
	}
	if (mode >= 2 && this_board->cpufreq.epss == 0) {
		uint32_t found, top;

		/* SCMI: the firmware's levels are the rows, its highest the top, where it was found the floor */
		for (groups = 0; groups < TH_DOMAINS && hakios_scmi_perf_domain(groups, &found, &top); groups++) {
			top_row[groups] = row_now[groups] = top;
			floor_row[groups] = found;
		}
		scmi = groups > 0;
		if (!scmi) {
			say("thermal: this board's SoC file has no cpufreq { } and SCMI gave no levels (scmi_perf=2): looking only\n");
			mode = 1;
		}
	}
	if (mode == 3 && strcmp(this_board->name, "onyx") == 0) {
		/* (the skin's ladders do the holding; the die's own limit, a net under them, not to be met by every busy second) */
		policy = (struct th_policy){ 800, 720, 950 };
	}
	if (PE_parse_boot_argn("th_trip", &value, sizeof(value))) {
		policy.trip = value;
	}
	if (PE_parse_boot_argn("th_clear", &value, sizeof(value))) {
		policy.clear = value;
	}
	if (PE_parse_boot_argn("th_critical", &value, sizeof(value))) {
		policy.critical = value;
	}
	if (PE_parse_boot_argn("th_period_ms", &value, sizeof(value)) && value >= 100 && value <= 10000) {
		period_ms = (uint32_t)value;
	}
	if (policy.clear < 0 || policy.clear >= policy.trip || policy.trip >= policy.critical || policy.critical > TH_THRESHOLD_MOST) {
		say("thermal: 0 <= th_clear < th_trip < th_critical <= %d does not hold (%d, %d, %d): the defaults\n",
		    TH_THRESHOLD_MOST, policy.clear, policy.trip, policy.critical);
		policy = (struct th_policy){ 700, 620, 950 };
	}
	in_force = policy;
	for (unsigned c = 0; c < TH_CONTROLLERS; c++) {
		tsens[c] = this_board->thermal.tsens[c] ? ml_io_map(this_board->thermal.tsens[c], 0x200) : 0;
	}
	most = 0;
	if (scmi) {
		for (unsigned d = 0; d < groups; d++) {
			most = top_row[d] - floor_row[d] > most ? top_row[d] - floor_row[d] : most;
		}
	} else {
		groups = hakios_board_cpu_groups();
	}
	/* (looking only, the groups' registers are read and never written: what the hardware allows, in tell_look) */
	layout = cpufreq_hw_layout(this_board);
	for (unsigned d = 0; d < groups && !scmi && this_board->cpufreq.epss != 0; d++) {
		epss[d] = ml_io_map(cpufreq_hw_domain(this_board, d), cpufreq_hw_map_size(this_board));
		read_table(d);
		if ((rd(epss[d] + layout->enable) & 1) == 0) {
			/* (as board/cpufreq.c leaves it, and Linux: looked at; its floor its row, so that row is never written) */
			say("thermal: group %u: the hardware is not in charge of its clock: looked at, never held back\n", d);
			floor_row[d] = top_row[d];
		}
		if (mode >= 2) {
			most = top_row[d] - floor_row[d] > most ? top_row[d] - floor_row[d] : most;
		}
	}
	if (mode == 3) {
		xm_on = !scmi && groups == 4 && epss[3] != 0 && strcmp(this_board->name, "onyx") == 0;
		say("thermal: %s\n", xm_on ? "thermal=3: HyperOS's onyx limits (normal, charge, game) under the die's own; skin = "
		    "the battery's sensor (vbat=1)" : "thermal=3 is for onyx's four EPSS groups only: as thermal=2");
	}
	{
		uint32_t park_small = 1;

		/* (with cpufreq.c's parking on, the scheduler's recommended cores are its to say) */
		(void)PE_parse_boot_argn("park_small", &park_small, sizeof(park_small));
		guard_may_park = park_small == 0;
		{
			uint32_t gtrip = (uint32_t)guard_policy.trip, gclear = (uint32_t)guard_policy.clear;

			(void)PE_parse_boot_argn("th_gtrip", &gtrip, sizeof(gtrip));
			(void)PE_parse_boot_argn("th_gclear", &gclear, sizeof(gclear));
			/* only an order that makes sense, and never past the critical step */
			if (gclear < gtrip && gtrip < (uint32_t)guard_policy.critical && gclear >= 400) {
				guard_policy.trip = (int32_t)gtrip;
				guard_policy.clear = (int32_t)gclear;
			}
		}
		say("thermal: the guard is %s: from %d C, given back at %d C, all at %d C; the GPU's ceiling%s\n",
		    guard_on ? "on" : "off (th_guard=0)", guard_policy.trip / 10, guard_policy.clear / 10, guard_policy.critical / 10,
		    guard_may_park ? " and the prime cores" : "");
	}
	{
		char tops[48], floors[48];

		say("thermal: %s: trip %d.%d C, clear %d.%d C, critical %d.%d C; the groups at rows %s, floors %s%s\n",
		    this_board->name, policy.trip / 10, policy.trip % 10, policy.clear / 10, policy.clear % 10,
		    policy.critical / 10, policy.critical % 10, rows_text(top_row, tops, sizeof(tops)),
		    rows_text(floor_row, floors, sizeof(floors)), mode >= 2 ? "" : " (thermal=1: looking only)");
	}
	if (kernel_thread_start(th_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_set_thread_name(thread, "thermal");
		thread_deallocate(thread);
	}
}

/* At the run's end: the groups back where they were found. */
void
hakios_thermal_quiesce(void)
{
	/* SCMI: nothing is asked here -- hakios_scmi_perf_quiesce(), called after this, asks each domain back to the level
	 * it was found at, held back or not */
	if (mode < 2 || (step == 0 && !xm_on) || scmi) {
		return;
	}
	for (unsigned d = 0; d < TH_DOMAINS; d++) {
		if (epss[d] != 0 && row_now[d] != top_row[d]) {
			wr(epss[d] + layout->perf_state, top_row[d]);
			row_now[d] = top_row[d];
		}
	}
	{
		char rows[48];

		say("thermal: at the run's end: the groups back at rows %s\n", rows_text(top_row, rows, sizeof(rows)));
	}
}
