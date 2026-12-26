/*
 * A vibration motor: a linear resonant actuator driven by an
 * Awinic AW86927 (chip ID 0x9270), Android's "haptic_hv" (Xiaomi's driver aw8692x, version 1.7.0).
 * Which pins the chip is on and the motor's calibration are the board's (haptic { }, board/board.h);
 * the chip's registers and Android's values for them are this driver's. On the phone it was written
 * for, from Android's own device tree, its kernel's log and the chip's registers as Android leaves
 * them (read from sysfs, read-only):
 *
 *   I2C        the serial engine 9 (qupv3_se9_i2c at 0xa84000, function qup11 on GPIO 36 data and
 *              37 clock, internal pull-ups, 400 kHz under Android), address 0x5a; done by hand here
 *              (board/i2c_gpio.h), the two pins taken for each transaction and given back as they
 *              were found
 *   reset      GPIO 35, high = running (Android: low for 5 ms, then high, at its driver's start)
 *   interrupt  GPIO 18, pulled up, low when the chip has something to say (not used: polled)
 *   the motor  f0 175.5 Hz as Android calibrated it (f0_pre 170.0 Hz, calibration data 0x0d)
 *   effects    Android's RAM waveforms, /vendor/firmware/aw8697_haptic.bin of the phone (fw-haptic/
 *              here, not in the repository; userland/build.sh puts it into /fw of the system image):
 *              eleven of them, 1..10 short (Android's effects 0..9), 11 the one looped for a
 *              vibration of some length
 *
 * Nothing here is done unless a boot-arg asks for it:
 *
 *   haptic=1   a look, reading only: the pins, and whether the chip answers (its ID and registers,
 *              against what Android leaves in them). Out of Android's bootloader the reset pin is an
 *              input with a pull-down: the chip is held in reset and does not answer.
 *   haptic=2   ... and the reset released as Android's driver releases it (low 5 ms, then high; it
 *              stays released until the run ends), and the chip's registers read as they come out
 *              of reset, against Android's. Nothing is written to the chip.
 *   haptic=3   ... and Android's configuration written (every write read back), Android's
 *              waveforms loaded into its RAM and read back; then standby. Nothing moves.
 *   haptic=4   ... and one short effect played (haptic_effect=N, default 1: Android's effect 0)
 *   haptic=5   ... configured and loaded as for 3, and instead of the effect the motor for Darwin until
 *              the run ends: what Darwin plays on its "Actuator" device (the HAL plug-in's,
 *              components/audio/audio_plugin.c: the system's feedbacks and vibrations, CoreHaptics'
 *              patterns, UIKit's feedbacks) is written to /dev/hakios-haptic as samples of one
 *              channel, and the motor plays Android's waveforms by it: each waveform of Darwin's (a
 *              stretch of samples after a pause) a short tap (waveform 1), and one that goes on for
 *              longer than a tap the waveform Android loops for vibrations (11), until it ends -- or
 *              for HAPTIC_MAX_MS at most, after which the motor rests for as long before it plays
 *              again. The gain follows how loud Darwin's waveform is: Android's own (0x80) from a third
 *              of full scale up, five eighths of it for the softest, never above it (gain_for()).
 *
 *   haptic_tap_gain=N  with 5: every tap at this one gain (1..0x80, Android's; more is taken as 0x80), whatever
 *              Darwin's loudness, and as the shortest of Android's short waveforms (1..10, by their lengths
 *              in the file), started as soon as Darwin's waveform is heard. 0, the default: taps as above.
 *              Vibrations are played as above either way. A tap chosen by the first milliseconds of
 *              Darwin's waveform comes out strong or weak by chance, a tap of 23 to 35 ms is felt as a
 *              buzz rather than a click, and so is the short one played strong: one short tick at a low
 *              fixed gain is what felt like a click. After the OnePlus Nord 2 port of iOS
 *              (frxncyyy/ios-denniz, its haptic pieces 0611 to 0618, the finding only), whose user settled
 *              on an 11.8 ms tick at gain 0x57 for an AW8697.
 *
 *   4 and 5 play Android's waveforms only once they are loaded: without the file (or with one that does
 *   not add up) nothing is played, and that is said -- not whatever the chip's RAM holds after its reset.
 *
 * Limits, whatever asks: Android's own values only (its gain 0x80, its boost and drive levels, its
 * waveforms); no effect longer than HAPTIC_MAX_MS, and the chip is told to stop and put into
 * standby when that is over whether it has stopped or not; any fault the chip reports (under-
 * voltage, over-current, over-temperature, the boost's short circuit or over-voltage), a write that
 * does not read back or a byte nobody acknowledges, and the chip is put into reset and nothing more
 * is done for the rest of the run. At the run's end (and on a panic's way out) the chip goes back
 * into reset. Nothing is written anywhere but to the chip's registers and its RAM.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <miscfs/devfs/devfs.h>
#include <sys/conf.h>
#include <sys/systm.h>
#include <sys/uio.h>
#include <sys/board/audio.h>
#include <sys/board/input.h>

#include "kernel.h"
#include "board.h"
#include "log.h"

extern void HakiosHapticsReady(void);             /* iokit/Kernel/BoardHaptics.cpp */
extern void HakiosHapticsGone(void);

static vm_offset_t tlmm;
static uint32_t level;
static bool broken, released, leaving;
static uint32_t tap_gain;                       /* haptic_tap_gain=: every tap's gain, 0 for gain_for()'s */
static unsigned tap_waveform = 1;               /* the waveform a tap plays: 1, or with tap_gain the shortest */

/* every line to the loader's log as well (and to the console when that may be written) */
HAKIOS_DEFINE_SAY(!leaving && ml_get_interrupts_enabled())

#include "mmio.h"
#include "time.h"

#define wait_ms(ms)             hakios_wait_ms((ms), leaving)   /* (spun on the way out) */

/* ---- pins ------------------------------------------------------------------------------------------ */

#define TLMM_PHYS               (hakios_board()->pins.tlmm)     /* the SoC file's pins { } */
#define HAKIOS_TLMM             tlmm
#define HAKIOS_TLMM_EGPIO
#include "tlmm.h"                    /* a pin's two registers, and the four things done with them */

/* which pins: the board's haptic { } (on the phone this was written for: 36 data, 37 clock, 35 reset, 18 interrupt) */
#define PIN_SDA                 (hakios_board()->haptic.sda)
#define PIN_SCL                 (hakios_board()->haptic.scl)
#define PIN_RESET               (hakios_board()->haptic.reset)
#define PIN_INT                 (hakios_board()->haptic.interrupt)

static void
show_pins(void)
{
	const struct {
		unsigned pin;
		const char *what;
	} pins[] = { { PIN_SDA, "I2C data" }, { PIN_SCL, "I2C clock" }, { PIN_RESET, "reset" }, { PIN_INT, "interrupt" } };

	for (unsigned i = 0; i < sizeof(pins) / sizeof(pins[0]); i++) {
		uint32_t cfg = rd(GPIO_CFG(pins[i].pin)), io = rd(GPIO_IO(pins[i].pin));

		say("haptic: gpio%u (%s): function %u, pull %u, %u mA, %s, reads %u\n", pins[i].pin, pins[i].what, (cfg >> 2) & 15,
		    cfg & 3, (((cfg >> 6) & 7) + 1) * 2, (cfg & CFG_OUTPUT) ? (io & 2 ? "drives high" : "drives low") : "input", io & 1);
	}
}

/* the reset pin as an output of the GPIO function, driving `high' (2 mA, no pull, as Android has it) */
static void
reset_pin(bool high)
{
	wr(GPIO_IO(PIN_RESET), high ? 2 : 0);
	wr(GPIO_CFG(PIN_RESET), CFG_OUTPUT);
	released = high;
}

/* ---- I2C by hand (as in board/speaker.c) ---------------------------------------------------------- */

#include "i2c_gpio.h"                /* the two lines, a bit, a byte, the bus taken and given back */

static struct i2c_gpio i2c_bus;          /* (its two pins: the board's, at the start) */

static bool
bus_take(void)
{
	if (i2c_gpio_take(&i2c_bus)) {
		return true;
	}
	say("haptic: the I2C bus is not at rest (gpio%u reads %u, gpio%u reads %u): not touched\n", PIN_SDA,
	    i2c_gpio_level(PIN_SDA), PIN_SCL, i2c_gpio_level(PIN_SCL));
	return false;
}

static void
bus_give_back(void)
{
	i2c_gpio_give_back(&i2c_bus);
}

#define AW_ADDRESS              0x5a

/* `count' 8-bit registers from `reg' on (the chip's address counts up, but for its RAM data port) */
static bool
regs_read(uint8_t reg, uint8_t *values, unsigned count)
{
	bool answered;

	if (!bus_take()) {
		return false;
	}
	i2c_gpio_start(&i2c_bus);
	answered = i2c_gpio_write(&i2c_bus, AW_ADDRESS << 1) && i2c_gpio_write(&i2c_bus, reg);
	if (answered) {
		i2c_gpio_start(&i2c_bus);
		answered = i2c_gpio_write(&i2c_bus, AW_ADDRESS << 1 | 1);
	}
	for (unsigned i = 0; answered && i < count; i++) {
		values[i] = i2c_gpio_read(&i2c_bus, i + 1 < count);
	}
	i2c_gpio_stop(&i2c_bus);
	bus_give_back();
	return answered;
}

static bool
regs_write(uint8_t reg, const uint8_t *values, unsigned count)
{
	bool answered;

	if (!bus_take()) {
		return false;
	}
	i2c_gpio_start(&i2c_bus);
	answered = i2c_gpio_write(&i2c_bus, AW_ADDRESS << 1) && i2c_gpio_write(&i2c_bus, reg);
	for (unsigned i = 0; answered && i < count; i++) {
		answered = i2c_gpio_write(&i2c_bus, values[i]);
	}
	i2c_gpio_stop(&i2c_bus);
	bus_give_back();
	return answered;
}

/* ---- the chip -------------------------------------------------------------------------------------- */

#define AW_RSTCFG               0x00            /* 0xaa: a soft reset */
#define AW_SYSST                0x01
#define AW_SYSINT               0x02            /* read: cleared */
#define AW_SYSINTM              0x03
#define AW_PLAYCFG1             0x06            /* [7] boost on, [6:0] its voltage */
#define AW_PLAYCFG2             0x07            /* the gain */
#define AW_PLAYCFG3             0x08            /* [1:0] the play mode: 0 RAM */
#define AW_PLAYCFG4             0x09            /* [1] stop, [0] go */
#define AW_WAVCFG1              0x0a            /* the first waveform to play, 1..127 (0: the end) */
#define AW_WAVCFG2              0x0b
#define AW_WAVCFG9              0x12            /* [7:4] how often the first is repeated, 15: until told to stop */
#define AW_BASEADDRH            0x2d
#define AW_BASEADDRL            0x2e
#define AW_GLBRD5               0x3f            /* [3:0] the state: 0 standby */
#define AW_RAMADDRH             0x40
#define AW_RAMADDRL             0x41
#define AW_RAMDATA              0x42
#define AW_SYSCTRL3             0x45            /* [5] standby, [2] the RAM open for loading */
#define AW_TMCFG                0x5b            /* 0x7d opens the analog registers 0x70.. for writing, 0 closes them */
#define AW_TRIM_LRA             0x79            /* the motor's f0 calibration */
#define AW_CHIPIDH              0x57
#define AW_CHIPIDL              0x58
#define AW_CHIPID               0x9270

#define SYSINT_FAULTS           0xe6            /* boost short circuit and over-voltage, under-voltage, over-current, over-temperature */
#define HAPTIC_MAX_MS           1000

static void
give_up(const char *why)
{
	broken = true;
	say("haptic: %s: THE CHIP IS PUT INTO RESET (gpio%u low) and nothing more is done\n", why, PIN_RESET);
	if (tlmm != 0) {
		reset_pin(false);
	}
}

static bool
get(uint8_t reg, uint8_t *value)
{
	if (!regs_read(reg, value, 1)) {
		say("haptic: 0x%02x NOT READ\n", reg);
		return false;
	}
	return true;
}

/* One register written and read back. */
static bool
put(uint8_t reg, uint8_t value)
{
	uint8_t after = 0;

	if (broken) {
		return false;
	}
	if (!regs_write(reg, &value, 1)) {
		say("haptic: 0x%02x <- 0x%02x NOT ACKNOWLEDGED\n", reg, value);
		give_up("a write was not acknowledged");
		return false;
	}
	if (!regs_read(reg, &after, 1)) {
		give_up("a register could not be read back");
		return false;
	}
	say("haptic: 0x%02x <- 0x%02x, reads 0x%02x%s\n", reg, value, after, after == value ? "" : ": NOT AS WRITTEN");
	if (after != value) {
		give_up("a register did not read back as written");
		return false;
	}
	return true;
}

/* The chip's interrupt flags (reading clears them): false, and the chip given up on, if one is a fault. */
static bool
healthy(const char *when)
{
	uint8_t flags = 0;

	if (!get(AW_SYSINT, &flags)) {
		give_up("the flags could not be read");
		return false;
	}
	if (flags & SYSINT_FAULTS) {
		say("haptic: %s: the chip reports 0x%02x:%s%s%s%s%s\n", when, flags, flags & 0x80 ? " BOOST SHORT CIRCUIT" : "",
		    flags & 0x40 ? " BOOST OVER-VOLTAGE" : "", flags & 0x20 ? " UNDER-VOLTAGE" : "", flags & 0x04 ? " OVER-CURRENT" : "",
		    flags & 0x02 ? " OVER-TEMPERATURE" : "");
		give_up("a fault");
		return false;
	}
	return true;
}

/* Android's registers as its driver leaves them, read from the phone's sysfs (fw-haptic/android/haptic-sysfs.txt) */
static const uint8_t android_regs[0x7d] = {
	[0x00] = 0x82, [0x01] = 0x10, [0x02] = 0x11, [0x03] = 0x59, [0x04] = 0x09, [0x05] = 0x00, [0x06] = 0x47, [0x07] = 0x80,
	[0x08] = 0x07, [0x09] = 0x00, [0x0a] = 0x0b, [0x12] = 0xf0, [0x18] = 0x1e, [0x19] = 0x8d, [0x1a] = 0x71, [0x1b] = 0x06,
	[0x1c] = 0x58, [0x1d] = 0xcf, [0x1e] = 0x28, [0x1f] = 0x04, [0x20] = 0x06, [0x21] = 0x08, [0x22] = 0x0c, [0x23] = 0x0c,
	[0x24] = 0x62, [0x25] = 0x08, [0x26] = 0xa0, [0x27] = 0x08, [0x28] = 0x8c, [0x2d] = 0x08, [0x2f] = 0x46, [0x33] = 0x01,
	[0x34] = 0x01, [0x35] = 0x01, [0x36] = 0x02, [0x37] = 0x02, [0x38] = 0x02, [0x3b] = 0x05, [0x3c] = 0x08, [0x3e] = 0x1b,
	[0x40] = 0x08, [0x41] = 0x03, [0x45] = 0x12, [0x46] = 0x09, [0x47] = 0x5a, [0x49] = 0x28, [0x4a] = 0xbf, [0x4b] = 0x32,
	[0x4d] = 0x24, [0x4e] = 0x04, [0x4f] = 0x0a, [0x51] = 0x07, [0x57] = 0x92, [0x58] = 0x70, [0x59] = 0x04, [0x5a] = 0x98,
	[0x5d] = 0xf5, [0x5e] = 0x0d, [0x5f] = 0xf5, [0x60] = 0x41, [0x61] = 0xf6, [0x62] = 0x5c, [0x63] = 0x0e, [0x64] = 0xf9,
	[0x68] = 0x05, [0x69] = 0x21, [0x6b] = 0x02, [0x6c] = 0x15, [0x6d] = 0x89, [0x6e] = 0xc2, [0x6f] = 0x48, [0x70] = 0x0f,
	[0x71] = 0x93, [0x72] = 0x69, [0x73] = 0xa4, [0x74] = 0x89, [0x75] = 0x88, [0x77] = 0x40, [0x79] = 0x0d,
};

/* What the chip holds now, against Android's (registers 0x00..0x7c; 0x32 and 0x42 are data ports, not read). */
static void
show_registers(void)
{
	unsigned differ = 0;

	for (unsigned reg = 0; reg <= 0x7c; reg++) {
		uint8_t value = 0;

		if (reg == 0x32 || reg == 0x42) {
			continue;
		}
		if (!regs_read((uint8_t)reg, &value, 1)) {
			say("haptic: 0x%02x NOT READ\n", reg);
			return;
		}
		if (value != android_regs[reg]) {
			differ++;
			say("haptic: 0x%02x = 0x%02x (Android leaves 0x%02x)\n", reg, value, android_regs[reg]);
		}
	}
	say("haptic: %u registers differ from what Android leaves in them\n", differ);
}

static bool
chip_answers(void)
{
	uint8_t id[2] = { 0, 0 };

	if (!regs_read(AW_CHIPIDH, id, 2)) {
		say("haptic: nobody answers at %#x on the bus of gpio%u/%u\n", AW_ADDRESS, PIN_SDA, PIN_SCL);
		return false;
	}
	say("haptic: the chip at %#x is 0x%04x%s\n", AW_ADDRESS, id[0] << 8 | id[1], (id[0] << 8 | id[1]) == AW_CHIPID ? ", an AW86927" :
	    ": NOT THE AW86927 EXPECTED");
	return (id[0] << 8 | id[1]) == AW_CHIPID;
}

/*
 * Android's configuration: the registers its driver sets (and the mainline Linux driver aw86927.c sets the
 * same way), with Android's values -- those that differ from the chip's own after a reset, as the phone
 * showed (haptic=2). Not written: the status and interrupt flags, the RAM's address and data ports, the
 * results of the chip's measurements (0x25..0x28: they do not take what is written, they are what its f0
 * tracking found under Android; 0x4f, 0x51, 0x59, 0x5a likewise), and what is set for each playing (0x08 the mode,
 * 0x0a/0x12 the waveform and its repeats). The values are all read from the chip as Android leaves it.
 */
static const uint8_t android_config[][2] = {
	{ 0x03, 0x59 },         /* the interrupt mask */
	{ 0x06, 0x47 },         /* PLAYCFG1: the boost in bypass, its voltage setting 0x47 (Android's vmax 7938 mV) */
	{ 0x1a, 0x71 },         /* CONTCFG3 */
	{ 0x1d, 0xcf },         /* CONTCFG6: f0 tracking on, the first drive level 0x4f */
	{ 0x1e, 0x28 },         /* CONTCFG7: the second drive level */
	{ 0x2f, 0x46 },         /* the FIFO's thresholds */
	{ 0x36, 0x02 }, { 0x37, 0x02 }, { 0x38, 0x02 },  /* the trigger pins' waveforms (the triggers stay off) */
	{ 0x39, 0x00 }, { 0x3a, 0x00 },  /* ... and off */
	{ 0x46, 0x09 },         /* SYSCTRL4: 24 kHz waveforms, the gain applied as it is */
	{ 0x47, 0x5a },
};
/*
 * ... and the analog ones, behind AW_TMCFG (the boost: skip mode, peak current 3.45 A, peak back, slew).
 * These too are Android's: what the phone's registers hold under Android (they differ from the chip's
 * own after a reset, so Android's driver set them); mainline Linux's aw86927.c sets the same values.
 */
static const uint8_t android_analog[][2] = {
	{ 0x70, 0x0f }, { 0x71, 0x93 }, { 0x72, 0x69 }, { 0x74, 0x89 }, { 0x75, 0x88 },
};
/* ... and Android's f0 calibration of the motor (its log: "f0_cali_data = 0x0D" on the first phone): the board's haptic { } */

/* The analog registers opened or closed for writing (AW_TMCFG reads back as 0 either way: what tells is that the writes stick). */
static bool
unlock(bool open)
{
	uint8_t value = open ? 0x7d : 0x00;

	if (broken || !regs_write(AW_TMCFG, &value, 1)) {
		give_up("the analog registers could not be opened");
		return false;
	}
	say("haptic: 0x%02x <- 0x%02x (the analog registers %s)\n", AW_TMCFG, value, open ? "opened" : "closed");
	return true;
}

static bool
configure(void)
{
	say("haptic: Android's configuration is written\n");
	for (unsigned i = 0; i < sizeof(android_config) / sizeof(android_config[0]); i++) {
		if (!put(android_config[i][0], android_config[i][1])) {
			return false;
		}
	}
	if (!unlock(true)) {
		return false;
	}
	for (unsigned i = 0; i < sizeof(android_analog) / sizeof(android_analog[0]); i++) {
		if (!put(android_analog[i][0], android_analog[i][1])) {
			(void)unlock(false);
			return false;
		}
	}
	if (!put(AW_TRIM_LRA, hakios_board()->haptic.f0_calibration)) {
		(void)unlock(false);
		return false;
	}
	return unlock(false) && healthy("after the configuration");
}

static uint32_t states_seen;           /* the GLBRD5 states seen by the last wait, a bit each */

/*
 * Until the chip says it is in standby (GLBRD5 state 0), at the latest until the clock says `until' (now_us()).
 * By the clock, not by the waits counted: each look is a read on the bus by hand, which takes its own time
 * (more if the chip holds the clock), and counted waits would let the limit grow by all of them.
 */
static bool
wait_standby_until(uint64_t until)
{
	states_seen = 0;
	for (;;) {
		uint8_t state = 0xff;

		if (!get(AW_GLBRD5, &state)) {
			return false;
		}
		states_seen |= 1u << (state & 0x0f);
		if ((state & 0x0f) == 0) {
			return true;
		}
		if (now_us() >= until) {
			return false;
		}
		wait_ms(2);
	}
}

/* ... at most `ms' from now (0: one look) */
static bool
wait_standby(unsigned ms)
{
	return wait_standby_until(now_us() + ms * 1000ull);
}

/*
 * With haptic_tap_gain=: the shortest of Android's short waveforms (1..10; the first of them on a tie) for every
 * tap. The RAM's contents begin with a version byte, then each waveform's start and end address, two bytes each.
 */
static void
choose_tap(const uint8_t *file, uint64_t size, uint32_t base)
{
	uint32_t first = (uint32_t)(file[5] << 8 | file[6]), shortest = 0;
	unsigned count = first > base ? (first - base - 1) / 4 : 0;

	for (unsigned w = 1; w <= 10 && w <= count && 5 + 4ull * w <= size; w++) {
		const uint8_t *entry = file + 5 + 4 * (w - 1);
		uint32_t start = (uint32_t)(entry[0] << 8 | entry[1]), end = (uint32_t)(entry[2] << 8 | entry[3]);

		if (end >= start && (shortest == 0 || end - start + 1 < shortest)) {
			shortest = end - start + 1;
			tap_waveform = w;
		}
	}
	say("haptic: taps at the fixed gain 0x%02x (haptic_tap_gain), as waveform %u, the shortest (%u samples, about %u ms "
	    "at 24 kHz)\n", tap_gain, tap_waveform, shortest, (shortest + 12) / 24);
}

/*
 * Android's waveforms into the chip's RAM: the file is a checksum (16 bits, of all that follows), the
 * address the RAM's contents begin at (0x0800), and those contents -- a version byte, the start and end
 * address of each waveform, the waveforms. Written through the data port with the address counting up,
 * then read back the same way and compared.
 */
static bool
load_waveforms(void)
{
	uint64_t size = 0;
	const uint8_t *file = hakios_wifi_file("aw8697_haptic.bin", &size);
	uint32_t sum = 0, base, length;
	uint8_t address[2], back[64];

	if (file == NULL || size < 8) {
		say("haptic: no aw8697_haptic.bin in fw/ of the small image (fw-haptic/ when it is built)\n");
		return false;
	}
	for (uint64_t i = 2; i < size; i++) {
		sum += file[i];
	}
	if ((sum & 0xffff) != (uint32_t)(file[0] << 8 | file[1])) {
		say("haptic: aw8697_haptic.bin does not add up (%#x, it says %#x): not loaded\n", sum & 0xffff, file[0] << 8 | file[1]);
		return false;
	}
	base = (uint32_t)(file[2] << 8 | file[3]);
	length = (uint32_t)size - 4;
	say("haptic: Android's waveforms: %u bytes from %#x on, %u waveforms\n", length, base, (unsigned)(((file[5] << 8 | file[6]) -
	    base - 1) / 4));
	if (!wait_standby(250) || !put(AW_SYSCTRL3, (uint8_t)(android_regs[AW_SYSCTRL3] | 0x04))) {
		give_up("the RAM could not be opened");
		return false;
	}
	address[0] = (uint8_t)(base >> 8);
	address[1] = (uint8_t)base;
	if (!put(AW_BASEADDRH, address[0]) || !put(AW_BASEADDRL, address[1]) || !regs_write(AW_RAMADDRH, address, 2)) {
		give_up("the RAM's address could not be set");
		return false;
	}
	for (uint32_t at = 0; at < length; at += 32) {
		unsigned n = length - at < 32 ? length - at : 32;

		if (!regs_write(AW_RAMDATA, file + 4 + at, n)) {
			give_up("the RAM could not be written");
			return false;
		}
	}
	if (!regs_write(AW_RAMADDRH, address, 2)) {
		give_up("the RAM's address could not be set again");
		return false;
	}
	for (uint32_t at = 0; at < length; at += sizeof(back)) {
		unsigned n = length - at < sizeof(back) ? length - at : sizeof(back);

		if (!regs_read(AW_RAMDATA, back, n) || memcmp(back, file + 4 + at, n) != 0) {
			say("haptic: the RAM reads back differently at %#x\n", base + at);
			give_up("the waveforms did not load");
			return false;
		}
	}
	if (!put(AW_SYSCTRL3, android_regs[AW_SYSCTRL3])) {
		return false;
	}
	say("haptic: Android's waveforms are in the chip's RAM and read back as written\n");
	if (tap_gain != 0) {
		choose_tap(file, size, base);
	}
	return healthy("after the waveforms");
}

/* One waveform played once (Android's effect `effect' - 1), stopped at HAPTIC_MAX_MS at the latest. */
static bool
play_effect(unsigned effect)
{
	uint64_t began = mach_absolute_time(), ended, started;
	bool done;

	say("haptic: waveform %u is played once, at Android's gain %#x\n", effect, android_regs[AW_PLAYCFG2]);
	if (!wait_standby(250) || !put(AW_PLAYCFG3, 0x04) || !put(AW_WAVCFG1, (uint8_t)effect) || !put(AW_WAVCFG2, 0x00) ||
	    !put(AW_WAVCFG9, 0x00) || !put(AW_PLAYCFG2, android_regs[AW_PLAYCFG2]) || !healthy("before playing")) {
		return false;
	}
	{
		uint8_t go = 0x01;

		if (!regs_write(AW_PLAYCFG4, &go, 1)) {
			give_up("the start was not acknowledged");
			return false;
		}
		started = now_us();
	}
	wait_ms(2);
	done = wait_standby_until(started + HAPTIC_MAX_MS * 1000ull);     /* (HAPTIC_MAX_MS from the start, by the clock) */
	absolutetime_to_nanoseconds(mach_absolute_time() - began, &ended);
	if (!done) {
		uint8_t stop = 0x02;

		say("haptic: STILL PLAYING after %u ms: stopped\n", HAPTIC_MAX_MS);
		(void)regs_write(AW_PLAYCFG4, &stop, 1);
		if (!wait_standby(50)) {
			give_up("it does not stop");
			return false;
		}
	}
	say("haptic: the waveform has played: back in standby after %llu ms (states seen meanwhile: %#x, a bit each; 0 is "
	    "standby)\n", ended / NSEC_PER_MSEC, states_seen);
	return healthy("after playing");
}

/* ---- haptic=5: the motor for Darwin ------------------------------------------------------------------- */

#define ACTIVE_US               30000           /* a write that was not silence counts for this long */
#define SILENT_BELOW            256             /* of 32768: samples no larger are silence */
#define TAP_US                  60000           /* longer than this, and it is a vibration, not a tap */
#define SETTLE_US               8000            /* how long Darwin's waveform is listened to before a tap: its loudness */
#define FOLLOW_US               20000           /* how often a vibration's strength follows Darwin's */

#define TOLD_EVENTS             24              /* the first so many taps and vibrations are each said */

static volatile uint64_t heard_us;              /* when the last write that was not silence came */
static volatile uint64_t quiet_us;              /* when the last write that was silence came */
static volatile uint64_t onset_us;              /* when Darwin's last waveform began: the first write not silence after a pause */
static volatile uint32_t heard_peak;            /* the largest sample of that waveform, or since the service last looked */
/*
 * (12-17) How sharp Darwin's waveform is: its sign changes per 1024 samples not silence. Core Haptics' "sharpness" is the
 * actuator waveform's frequency, so a keyboard's light tap, a switch's click and a long press's heavy thud differ here and
 * in their peak; tap_kind() picks Android's effect for each (haptic_kinds=0: one waveform for every tap, as before).
 */
static volatile uint32_t heard_samples, heard_crossings;
static int16_t last_sample;
static uint32_t kinds = 1;                       /* haptic_kinds= */
static uint32_t rate_avg;                        /* the running mean of the rates heard, x16 */
static unsigned kind_count[11];
static uint64_t written_frames;
static unsigned taps, loops, capped;            /* what has been played, for the run's end */

/* From the audio server's I/O thread: never waits. */
static int
haptic_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	int16_t samples[256];
	int error = 0;

	while (uio_resid(uio) >= 2) {
		user_ssize_t bytes = uio_resid(uio);
		uint32_t peak = 0;

		if (bytes > (user_ssize_t)sizeof(samples)) {
			bytes = sizeof(samples);
		}
		bytes &= ~(user_ssize_t)1;
		if ((error = uiomove((caddr_t)samples, (int)bytes, uio)) != 0) {
			break;
		}
		uint32_t crossings = 0, loud = 0;

		for (unsigned i = 0; i < bytes / 2; i++) {
			uint32_t v = samples[i] < 0 ? (uint32_t)-(int32_t)samples[i] : (uint32_t)samples[i];

			peak = v > peak ? v : peak;
			if (v > SILENT_BELOW) {
				loud++;
				if ((samples[i] < 0) != (last_sample < 0)) {
					crossings++;
				}
				last_sample = samples[i];
			}
		}
		written_frames += (uint64_t)bytes / 2;
		if (peak > SILENT_BELOW) {
			uint64_t now = now_us();

			if (heard_us == 0 || quiet_us > heard_us || now - heard_us >= ACTIVE_US) {
				onset_us = now;
				heard_peak = 0;
				heard_samples = 0;
				heard_crossings = 0;
			}
			heard_us = now;
			if (peak > heard_peak) {
				heard_peak = peak;
			}
			heard_samples += loud;
			heard_crossings += crossings;
		} else {
			quiet_us = now_us();
		}
	}
	return error;
}

/*
 * A test's stand-in for Darwin's waveform (board/mic.c, mic_tap=1: the microphone hears the motor): as if
 * a write of this loudness (of 32767) had just come, or silence for 0. The service plays it with all its
 * own limits, as it plays Darwin's.
 */
void
hakios_haptic_pretend(uint32_t peak)
{
	uint64_t now = now_us();

	if (peak <= SILENT_BELOW) {
		quiet_us = now;
		return;
	}
	if (heard_us == 0 || quiet_us > heard_us || now - heard_us >= ACTIVE_US) {
		onset_us = now;
		heard_peak = 0;
	}
	heard_us = now;
	if (peak > heard_peak) {
		heard_peak = peak;
	}
}

static int
haptic_open(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	return 0;
}

static const struct cdevsw haptic_cdevsw = {
	.d_open = haptic_open, .d_close = haptic_open, .d_read = eno_rdwrt, .d_write = haptic_write,
	.d_ioctl = eno_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_select = eno_select,
	.d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

/*
 * Which of Android's effects a tap of Darwin's plays (the RAM's waveform N is Android's effect N - 1: 1 click, 3 tick,
 * 4 thud, 5 pop, 6 heavy click): soft ones a tick (a keyboard, a picker's selection), strong and sharp ones a click,
 * strong and dull ones a heavy click (a long press), the rest by sharpness a click, a pop or a thud. Sharp and dull are
 * against the mean of the taps heard so far, so it needs no rate of Darwin's samples.
 */
static unsigned
tap_kind(uint32_t peak, uint32_t samples, uint32_t crossings)
{
	uint32_t rate = samples >= 16 ? (uint32_t)(((uint64_t)crossings << 14) / samples) : 0;  /* per 1024, x16 */
	bool sharp, dull;

	if (kinds == 0 || tap_gain != 0) {
		return tap_waveform;
	}
	if (rate != 0) {
		rate_avg = rate_avg == 0 ? rate : (rate_avg * 7 + rate) / 8;
	}
	sharp = rate != 0 && rate * 8 > rate_avg * 9;
	dull = rate != 0 && rate * 8 < rate_avg * 7;
	if (peak < 32767 / 4) {
		return 3;
	}
	if (peak >= 32767 * 2 / 3) {
		return dull ? 6 : 1;
	}
	return sharp ? 1 : dull ? 4 : 5;
}

/* Start a waveform without waiting for it: once, or (`forever') until stopped. */
static bool
start_waveform(unsigned waveform, bool forever, uint8_t gain)
{
	uint8_t go = 0x01;

	if (!put(AW_PLAYCFG3, 0x04) || !put(AW_WAVCFG1, (uint8_t)waveform) || !put(AW_WAVCFG2, 0x00) ||
	    !put(AW_WAVCFG9, forever ? 0xf0 : 0x00) || !put(AW_PLAYCFG2, gain)) {
		return false;
	}
	if (!regs_write(AW_PLAYCFG4, &go, 1)) {
		give_up("the start was not acknowledged");
		return false;
	}
	return true;
}

static bool
stop_waveform(void)
{
	uint8_t stop = 0x02;

	if (!regs_write(AW_PLAYCFG4, &stop, 1) || !wait_standby(50)) {
		give_up("it does not stop");
		return false;
	}
	return true;
}

/* the chip's state (GLBRD5: 0 standby, 7 and 11 seen while a waveform plays), 0xff if it cannot be read */
static unsigned
chip_state(void)
{
	uint8_t state = 0xff;

	return get(AW_GLBRD5, &state) ? state & 0x0f : 0xff;
}

/*
 * How strong to play what Darwin plays. Darwin drives its Taptic Engine with waveforms far under full
 * scale for most feedbacks (a tap's peak anywhere from 1000 to 33000 of 32768, a vibration's
 * about 17000), and followed in proportion (gain = Android's * peak / full scale) most of them came
 * out at a tenth of Android's gain or less: not felt at all. Android plays its own clicks and
 * vibrations at its gain, 0x80. So: Android's gain from a third of full scale up, and below that
 * down to five eighths of it for the softest -- never above Android's.
 */
static uint8_t
gain_for(uint32_t peak)
{
	uint32_t top = android_regs[AW_PLAYCFG2], low = top * 5 / 8, third = 32767 / 3;

	return (uint8_t)(peak >= third ? top : low + (top - low) * peak / third);
}

static void
serve(void)
{
	enum { IDLE, TAP, LOOP, REST } state = IDLE;
	uint64_t since = 0, rest_until = 0, last_look = 0, tap_onset = 0, followed = 0;
	uint8_t playing_gain = 0;
	unsigned follows = 0;                   /* how often the vibration playing now has changed strength */
	int major = cdevsw_add(-1, &haptic_cdevsw);

	if (major < 0 || devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "hakios-haptic") == NULL) {
		say("haptic: /dev/hakios-haptic cannot be made\n");
		return;
	}
	say("haptic: THE MOTOR PLAYS WHAT DARWIN PLAYS ON ITS ACTUATOR (/dev/hakios-haptic) from here on, until the run ends\n");
	HakiosHapticsReady();           /* the service Darwin's haptic server waits for (iokit/Kernel/BoardHaptics.cpp) */
	while (!broken) {
		uint64_t now = now_us();
		bool active = heard_us != 0 && now - heard_us < ACTIVE_US;
		uint32_t peak = heard_peak;
		uint8_t gain = gain_for(peak);
		uint8_t tap = tap_gain != 0 ? (uint8_t)tap_gain : gain ? gain : 1;
		uint64_t settle = tap_gain != 0 ? 0 : SETTLE_US;        /* (a fixed gain needs no loudness heard first) */

		switch (state) {
		case IDLE:
		case TAP:
			/*
			 * A waveform of Darwin's that has begun (after a pause: a tap of a series is a tap of its own) is
			 * a tap -- once its first milliseconds are heard: a waveform begins softly, and they say how
			 * loud it is; one that goes on without a pause, a vibration.
			 */
			if (active && onset_us != tap_onset && now - onset_us >= settle) {
				uint64_t began = onset_us;
				unsigned kind = tap_kind(peak, heard_samples, heard_crossings);

				if (state == TAP && !wait_standby(0) && !stop_waveform()) {
					break;
				}
				/* (a fault the chip latched in the last tap, after the last look below, is found here, not once the next plays) */
				if (!healthy("before a tap") || !start_waveform(kind, false, tap)) {
					break;
				}
				kind_count[kind < 11 ? kind : 0]++;
				state = TAP;
				since = now;
				tap_onset = began;
				taps++;
				if (taps + loops <= TOLD_EVENTS) {
					wait_ms(4);
					say("haptic: tap %u: Darwin's waveform peaks at %u of 32768, %u sign changes in %u samples (mean rate %u): "
					    "Android's waveform %u at gain 0x%02x; the chip's state %u\n", taps, peak, heard_crossings, heard_samples,
					    rate_avg, kind, tap, chip_state());
				}
				break;
			}
			if (state == IDLE) {
				break;
			}
			if (active && quiet_us < tap_onset && now - since > TAP_US) {
				if (stop_waveform() && healthy("before a vibration") && start_waveform(11, true, gain ? gain : 1)) {
					state = LOOP;
					since = followed = now;
					playing_gain = gain ? gain : 1;
					follows = 0;
					loops++;
					heard_peak = 0;
					if (taps + loops <= TOLD_EVENTS) {
						wait_ms(4);
						say("haptic: vibration %u: Darwin goes on playing (peak %u): Android's waveform 11 over and over at "
						    "gain 0x%02x, %u ms at most; the chip's state %u\n", loops, peak, gain ? gain : 1,
						    HAPTIC_MAX_MS, chip_state());
					}
				}
			} else if (!active && now - since > TAP_US) {
				state = wait_standby(0) || stop_waveform() ? IDLE : state;
			}
			break;
		case LOOP:
			/* as strong as Darwin's waveform is now (Android's gain at full scale, never more) */
			if (active && now - followed >= FOLLOW_US) {
				followed = now;
				heard_peak = 0;
				if (peak != 0 && (gain > playing_gain + 8 || gain + 8 < playing_gain)) {
					if (!put(AW_PLAYCFG2, gain)) {
						break;
					}
					playing_gain = gain;
					follows++;
				}
			}
			if (!active || now - since > HAPTIC_MAX_MS * 1000ull) {
				bool cut = now - since > HAPTIC_MAX_MS * 1000ull;

				if (cut) {
					capped++;
					rest_until = now + HAPTIC_MAX_MS * 1000ull;
				}
				if (stop_waveform()) {
					state = rest_until > now ? REST : IDLE;
					if (taps + loops <= TOLD_EVENTS + 1) {
						say("haptic: vibration %u: %s after %llu ms (its strength changed %u times, last to gain 0x%02x); "
						    "the chip is in standby\n", loops, cut ? "CUT at the limit" : "Darwin stopped, and so does the motor",
						    (now - since) / 1000, follows, playing_gain);
					}
				}
			}
			break;
		case REST:
			if (now >= rest_until) {
				state = IDLE;
			}
			break;
		}
		if (!broken && state != IDLE && state != REST && now - last_look > 50000) {
			last_look = now;
			if (!healthy("while playing")) {
				break;
			}
		}
		wait_ms(4);
	}
	say("haptic: the motor is given up on (%u taps and %u vibrations played, %u cut at %u ms; taps as click %u, tick %u, "
	    "thud %u, pop %u, heavy click %u)\n", taps, loops, capped, HAPTIC_MAX_MS, kind_count[1], kind_count[3], kind_count[4],
	    kind_count[5], kind_count[6]);
	/* the service taken away: audiomxd is not to go on being told that the firmware is ready (not on the way out, where
	 * the chip was put into reset by the run's end, not by a fault, and IOKit is not to be asked to do anything) */
	if (!leaving) {
		HakiosHapticsGone();
	}
}

/*
 * (12-16) The motor once by itself, with no help from iOS: two short buzzes (haptic_test=1, or selftest=1), so that a motor that is
 * felt here and not under iOS tells the two apart.
 */
static bool
test_wanted(void)
{
	uint32_t test = 0;

	return (PE_parse_boot_argn("haptic_test", &test, sizeof(test)) || PE_parse_boot_argn("selftest", &test, sizeof(test))) && test != 0;
}

static void
haptic_thread(__unused void *parameter, __unused wait_result_t result)
{
	tlmm = ml_io_map(TLMM_PHYS, TLMM_SIZE);
	say("haptic: level %u: %s\n", level, level == 1 ? "a look, reading only" : level == 2 ? "the reset released, registers read" :
	    level == 3 ? "the chip configured and its waveforms loaded, nothing played" : level == 4 ? "one effect played" :
	    "the motor for Darwin");
	show_pins();
	if (level >= 2 && !((rd(GPIO_CFG(PIN_RESET)) & CFG_OUTPUT) && (rd(GPIO_IO(PIN_RESET)) & 2))) {
		/* (Android's driver: the pin low, 5 ms, high, and the chip ready for I2C 8 ms later) */
		say("haptic: the reset is released: gpio%u low for 5 ms, then high\n", PIN_RESET);
		reset_pin(false);
		wait_ms(5);
		reset_pin(true);
		wait_ms(8);
	} else if (level >= 2) {
		/*
		 * Found released (a run before this one that did not get to put it back, a panic on the way out): this run is
		 * the chip's all the same, and the run's end holds it in reset as if this run had let it out.
		 */
		say("haptic: the reset is found released already (gpio%u drives high)\n", PIN_RESET);
		released = true;
	}
	if (!chip_answers()) {
		say("haptic: (the reset pin %s)\n", (rd(GPIO_CFG(PIN_RESET)) & CFG_OUTPUT) && (rd(GPIO_IO(PIN_RESET)) & 2) ?
		    "drives high: the chip should answer" : "does not drive high: the chip is held in reset or not powered");
		if (released) {
			give_up("the chip does not answer");
		}
	} else {
		show_registers();
		if (level >= 3 && configure()) {
			if (!load_waveforms()) {
				if (level >= 4 && !broken) {
					say("haptic: Android's waveforms are not in the chip's RAM: nothing is played (not whatever the RAM "
					    "holds after the chip's reset)\n");
				}
			} else if (level == 4) {
				uint32_t effect = 1;

				PE_parse_boot_argn("haptic_effect", &effect, sizeof(effect));
				if (effect < 1 || effect > 10) {
					effect = 1;     /* (the short ones only) */
				}
				(void)play_effect(effect);
			} else if (level == 5) {
				if (test_wanted()) {
					(void)play_effect(1);
				}
				serve();
			}
		}
	}
	say("haptic: done\n");
	thread_terminate(current_thread());
}

/* ---- POCO F7 (onyx, SM8735) Silicon Integrated SIH6887 LRA haptic driver (I2C 0x6b, GPIO 12/13, RST 38) ---- */
#define SIH_I2C_ADDR            0x6bu
#define SIH_PIN_SDA             12u
#define SIH_PIN_SCL             13u
#define SIH_PIN_RST             38u

static bool sih_mode;
static unsigned sih_unanswered;                 /* (writes and reads the chip did not acknowledge) */
static const char *onyx_chip = "not looked for yet";    /* what was found, for the run's end */

static bool
sih_read_reg(uint8_t reg, uint8_t *val)
{
	struct i2c_gpio bus = { .sda = SIH_PIN_SDA, .scl = SIH_PIN_SCL };
	unsigned clocks = 0;
	bool ok = false;

	if (!i2c_gpio_take(&bus) && !i2c_gpio_unwedge(&bus, &clocks)) {
		return false;
	}
	i2c_gpio_start(&bus);
	if (i2c_gpio_write(&bus, (uint8_t)(SIH_I2C_ADDR << 1)) && i2c_gpio_write(&bus, reg)) {
		i2c_gpio_start(&bus);
		if (i2c_gpio_write(&bus, (uint8_t)((SIH_I2C_ADDR << 1) | 1u))) {
			*val = i2c_gpio_read(&bus, false);
			ok = true;
		}
	}
	i2c_gpio_stop(&bus);
	i2c_gpio_give_back(&bus);
	sih_unanswered += !ok;
	return ok;
}

static bool
sih_write_reg(uint8_t reg, uint8_t val)
{
	struct i2c_gpio bus = { .sda = SIH_PIN_SDA, .scl = SIH_PIN_SCL };
	unsigned clocks = 0;
	bool ok;

	if (!i2c_gpio_take(&bus) && !i2c_gpio_unwedge(&bus, &clocks)) {
		return false;
	}
	i2c_gpio_start(&bus);
	ok = i2c_gpio_write(&bus, (uint8_t)(SIH_I2C_ADDR << 1)) &&
	     i2c_gpio_write(&bus, reg) &&
	     i2c_gpio_write(&bus, val);
	i2c_gpio_stop(&bus);
	i2c_gpio_give_back(&bus);
	sih_unanswered += !ok;
	return ok;
}

static bool
sih_update_reg(uint8_t reg, uint8_t mask, uint8_t val)
{
	uint8_t cur = 0;

	if (!sih_read_reg(reg, &cur)) {
		return false;
	}
	return sih_write_reg(reg, (uint8_t)((cur & ~mask) | (val & mask)));
}

static const uint8_t sih_lra_0809[][2] = {
	{0x34, 0x23}, {0x0c, 0x00}, {0x42, 0x05}, {0x68, 0x48}, {0x80, 0xe0}, {0x81, 0x01}, {0x82, 0x24}, {0x83, 0x8b},
	{0x84, 0x36}, {0x85, 0x05}, {0x86, 0x46}, {0x87, 0x19}, {0x88, 0x00}, {0x89, 0x04}, {0x8a, 0x3c}, {0x8b, 0x00},
	{0x8c, 0x11}, {0x8d, 0x04}, {0x8e, 0x00}, {0x8f, 0xb1}, {0x90, 0x0f}, {0x91, 0x00}, {0x92, 0x88}, {0x93, 0x0b},
	{0x94, 0x00}, {0x95, 0x4f}, {0x96, 0x06}, {0x97, 0x02}, {0x98, 0x00}, {0x99, 0x0c}, {0x9a, 0x00}, {0x9b, 0xcc},
	{0x9c, 0x04}, {0x9d, 0x00}, {0x9e, 0x99}, {0x9f, 0x01}, {0xa0, 0x00}, {0xa1, 0x90}, {0xa2, 0x18}, {0xa3, 0xfe},
	{0xa4, 0x41}, {0xa5, 0x8b}, {0xa6, 0x02}, {0xa7, 0x71}, {0xa8, 0x1c}, {0xa9, 0x00}, {0xaa, 0xa5}, {0xab, 0xa5},
	{0xac, 0x11}, {0xad, 0x4e}, {0xae, 0x13}, {0xaf, 0x00}, {0xb0, 0x03}, {0xb1, 0x01}, {0xb2, 0x00}, {0xb3, 0x50},
	{0xb4, 0x0b}, {0xb5, 0x00}, {0xb6, 0x7f}, {0xb7, 0x15}, {0xb8, 0x00}, {0xb9, 0x80}, {0xba, 0xcc}, {0xbb, 0x04},
	{0xbc, 0x00}, {0xbd, 0xcc}, {0xbe, 0x04}, {0xbf, 0x00}, {0xc0, 0x0b}, {0xc2, 0x84}, {0xc3, 0x28}, {0xc4, 0x00},
	{0xc5, 0x00}, {0xc8, 0x14}, {0xc9, 0x00}, {0xca, 0x00}, {0xcb, 0x24}, {0xcc, 0x1a}, {0xcd, 0x06}, {0xce, 0x1a},
	{0xcf, 0x1a}, {0xd0, 0x06}, {0xd1, 0x1a}, {0xd2, 0x1a}, {0xd3, 0x06}, {0xd4, 0x1a}, {0xd5, 0x01}, {0xd6, 0x07},
	{0xd7, 0x0c}, {0xd8, 0x01}, {0xd9, 0x0d}, {0xe0, 0x8b}, {0xe1, 0x02}, {0xe2, 0x00}, {0xe3, 0xb3}, {0xe4, 0x00},
	{0xe5, 0x10}, {0xe6, 0x00}, {0xe7, 0xd8}, {0xe8, 0xd4}, {0xe9, 0xff}, {0xea, 0xf8}, {0xeb, 0x1a}, {0xec, 0x00},
	{0xed, 0x01}, {0xee, 0x16}, {0xef, 0x00}, {0xf0, 0xe2}, {0xf1, 0x02}, {0xf2, 0x00}, {0xf3, 0x46}, {0xf4, 0x20},
	{0xf5, 0x00}, {0xf6, 0x0c}, {0xf7, 0xfe}, {0xf8, 0xff}, {0xf9, 0x00}, {0xfa, 0x08}, {0xfb, 0x00}
};

static bool
sih_start(uint8_t gain)
{
	uint8_t dummy = 0;

	if (gain > 0x80) gain = 0x80;
	if (gain < 0x18) gain = 0x18;
	(void)sih_write_reg(0x07, gain);
	(void)sih_update_reg(0x06, 0x01, 0x00);
	(void)sih_read_reg(0x02, &dummy);
	return sih_update_reg(0x0f, 0x04, 0x04);        /* CONT_GO */
}

/*
 * (12-22) The phone's own waveforms in the chip's RAM, as HyperOS plays its effects (aw8697_haptic.bin of odm: the file of
 * load_waveforms() above). Until now every tap was the continuous mode, the motor at its resonance for 9 to 32 ms, whose
 * amplitude the gain register does not change: a tick, a click and a thud felt the same. haptic_ram=0: that way again; so
 * does a file that is missing, does not add up, or does not read back out of the chip.
 */
#define SIH_RAM_MOST            0x1800u         /* the end of the chip's RAM the waveforms may fill */
#define SIH_RAM_CHUNK           32u
#define SIH_WAVES               16u
#define SIH_WAVE_LOOP           11u             /* one period of the motor's resonance, for what goes on */
static uint32_t sih_ram_on = 1;                 /* haptic_ram= */
static unsigned sih_waves;                      /* waveforms in the RAM; 0: the continuous mode */
static uint32_t sih_wave_us[SIH_WAVES + 1];     /* how long each plays (24 kHz) */

/* `n` bytes to a data port, or from it, in one transfer */
static bool
sih_port(uint8_t reg, const uint8_t *out, uint8_t *in, unsigned n)
{
	struct i2c_gpio bus = { .sda = SIH_PIN_SDA, .scl = SIH_PIN_SCL };
	unsigned clocks = 0;
	bool ok;

	if (!i2c_gpio_take(&bus) && !i2c_gpio_unwedge(&bus, &clocks)) {
		return false;
	}
	i2c_gpio_start(&bus);
	ok = i2c_gpio_write(&bus, (uint8_t)(SIH_I2C_ADDR << 1)) && i2c_gpio_write(&bus, reg);
	if (ok && in != NULL) {
		i2c_gpio_start(&bus);
		ok = i2c_gpio_write(&bus, (uint8_t)((SIH_I2C_ADDR << 1) | 1u));
	}
	for (unsigned i = 0; ok && i < n; i++) {
		if (in != NULL) {
			in[i] = i2c_gpio_read(&bus, i + 1 < n);
		} else {
			ok = i2c_gpio_write(&bus, out[i]);
		}
	}
	i2c_gpio_stop(&bus);
	i2c_gpio_give_back(&bus);
	sih_unanswered += !ok;
	return ok;
}

/* the file into the RAM and back out of it; the number of its waveforms, 0 if anything is not as it should be */
static unsigned
sih_load_waveforms(void)
{
	uint64_t size = 0;
	const uint8_t *file = hakios_wifi_file("aw8697_haptic.bin", &size), *data;
	uint32_t sum = 0, base, length, first, count, quarter;
	uint8_t back[SIH_RAM_CHUNK];
	bool ok;

	if (file == NULL || size < 9) {
		say("haptic: SIH6887: no aw8697_haptic.bin in fw/ of the small image\n");
		return 0;
	}
	for (uint64_t i = 2; i < size; i++) {
		sum += file[i];
	}
	base = (uint32_t)(file[2] << 8 | file[3]);
	first = (uint32_t)(file[5] << 8 | file[6]);
	if ((sum & 0xffff) != (uint32_t)(file[0] << 8 | file[1]) || size - 4 > SIH_RAM_MOST || base + (size - 4) > SIH_RAM_MOST + 1 ||
	    first <= base + 1 || (first - base - 1) % 4 != 0) {
		say("haptic: SIH6887: aw8697_haptic.bin does not add up: not loaded\n");
		return 0;
	}
	data = file + 4;
	length = (uint32_t)size - 4;
	count = MIN((first - base - 1) / 4, SIH_WAVES);
	if (1 + 4 * count > length) {
		return 0;
	}
	for (uint32_t w = 1; w <= count; w++) {
		const uint8_t *entry = data + 1 + 4 * (w - 1);
		uint32_t start = (uint32_t)(entry[0] << 8 | entry[1]), end = (uint32_t)(entry[2] << 8 | entry[3]);

		if (start < first || end < start || end - base >= length) {
			say("haptic: SIH6887: waveform %u lies outside the file (%#x to %#x): not loaded\n", w, start, end);
			return 0;
		}
		sih_wave_us[w] = (end - start + 1) * 125 / 3;
	}
	/* where the waveforms begin; under that, the port's own buffer, with its two marks */
	quarter = base - base / 4;
	ok = sih_update_reg(0x04, 0x80, 0x80) && sih_write_reg(0x20, (uint8_t)(base >> 8)) && sih_write_reg(0x21, (uint8_t)base) &&
	    sih_write_reg(0x22, (uint8_t)quarter) && sih_write_reg(0x23, (uint8_t)(base >> 1)) &&
	    sih_write_reg(0x24, (uint8_t)((quarter >> 8) << 4 | ((base >> 9) & 0xf))) &&
	    sih_write_reg(0x28, (uint8_t)(base >> 8)) && sih_write_reg(0x29, (uint8_t)base);
	for (uint32_t at = 0; ok && at < length; at += SIH_RAM_CHUNK) {
		ok = sih_port(0x2a, data + at, NULL, MIN(SIH_RAM_CHUNK, length - at));
		if ((at / SIH_RAM_CHUNK) % 4 == 3) {
			wait_ms(1);
		}
	}
	ok = sih_update_reg(0x04, 0x80, 0x00) && ok;
	/* (opened again, the port begins at the base once more) */
	ok = ok && sih_update_reg(0x04, 0x80, 0x80) && sih_write_reg(0x28, (uint8_t)(base >> 8)) && sih_write_reg(0x29, (uint8_t)base);
	for (uint32_t at = 0; ok && at < length; at += SIH_RAM_CHUNK) {
		unsigned n = MIN(SIH_RAM_CHUNK, length - at);

		ok = sih_port(0x2a, NULL, back, n);
		if (ok && memcmp(back, data + at, n) != 0) {
			say("haptic: SIH6887: the RAM reads back differently near %#x\n", base + at);
			ok = false;
		}
		if ((at / SIH_RAM_CHUNK) % 4 == 3) {
			wait_ms(1);
		}
	}
	ok = sih_update_reg(0x04, 0x80, 0x00) && ok;
	return ok ? count : 0;
}

/* a waveform of the RAM played once, or over and over until sih_stop() */
static bool
sih_play(unsigned wave, bool forever, uint8_t gain)
{
	uint8_t dummy = 0;

	if (wave == 0 || wave > sih_waves) {
		return false;
	}
	return sih_write_reg(0x07, MIN(MAX(gain, 0x1e), 0x80)) && sih_write_reg(0x10, (uint8_t)wave) && sih_write_reg(0x11, 0x00) &&
	    sih_update_reg(0x18, 0xf0, forever ? 0xf0 : 0x00) && sih_update_reg(0x06, 0x01, forever ? 0x01 : 0x00) &&
	    sih_read_reg(0x02, &dummy) && sih_update_reg(0x0f, 0x01, 0x01);          /* RAM_GO */
}

/*
 * How strong, for the RAM's waveforms: from 7/16 of full at a whisper to full at two thirds of Darwin's scale. (gain_for()'s
 * five eighths to full, reached at one third, leaves a soft tap and a strong one too near each other to be told apart.)
 */
static uint8_t
sih_gain_for(uint32_t peak)
{
	const uint32_t enough = 32767 * 2 / 3;

	return (uint8_t)(0x38 + (0x80 - 0x38) * MIN(peak, enough) / enough);
}

/* what goes on: the RAM's loop at this strength, or the continuous mode */
static bool
sih_start_long(uint8_t gain)
{
	return sih_waves >= SIH_WAVE_LOOP ? sih_play(SIH_WAVE_LOOP, true, gain) : sih_start(gain);
}

static void
sih_stop(void)
{
	(void)sih_write_reg(0x0f, 0x10);                /* STOP */
	for (int i = 0; i < 10; i++) {
		uint8_t st = 0;
		if (sih_read_reg(0x0e, &st) && (st & 1u)) {
			break;
		}
		wait_ms(2);
	}
	/* (12-16) and back to the idle mode, as sih688x_stop() ends (sih688x_set_play_mode(0)): the next start is from there */
	(void)sih_update_reg(0x03, 0x40, 0x00);
	(void)sih_update_reg(0x04, 0x02, 0x02);
	(void)sih_write_reg(0x0f, 0x08);
	wait_ms(2);
	(void)sih_update_reg(0x04, 0x02, 0x00);
}

static void haptic_thread(void *parameter, wait_result_t result);

/*
 * Whether a tap of length `length' (us) has played out after `played' us: its own length, unless Darwin's waveform
 * still sounds (then the tap's state follows it: on past TAP_US it is a vibration); with haptic_kinds=0, as before, when
 * Darwin's waveform has stopped.
 */
static bool
kind_ended(uint64_t length, uint64_t played, bool active)
{
	if (kinds == 0) {
		return !active && played > length;
	}
	return played > length && (!active || played > TAP_US);
}

static void
sih_haptic_thread(__unused void *parameter, __unused wait_result_t result)
{
	uint8_t id = 0, dummy = 0;
	int major;

	tlmm = ml_io_map(TLMM_PHYS, TLMM_SIZE);
	if (tlmm == 0) {
		say("haptic: SIH6887: could not map TLMM\n");
		thread_terminate(current_thread());
	}
	gpio_output(SIH_PIN_RST, false, PULL_NONE, 2);
	wait_ms(2);
	gpio_output(SIH_PIN_RST, true, PULL_NONE, 2);
	released = true;
	wait_ms(5);

	/* (asked up to eight times, 2.5 ms apart, as sih688x_probe() does) */
	for (unsigned tries = 0; tries < 8 && (!sih_read_reg(0x00, &id) || id != 0x87); tries++) {
		wait_ms(3);
	}
	if (id != 0x87) {
		/*
		 * (12-16) onyx's tree has two chips on these pins, with the one reset: the SIH6887 at 0x6b and an Awinic at 0x5a
		 * ("awinic,awinic_haptic"). Phones are built with one or the other: this one's is then the driver's above.
		 */
		say("haptic: no SIH6887 at I2C 0x6b (id=%#x): the other maker's chip is looked for at %#x\n", id, AW_ADDRESS);
		if (hakios_board()->haptic.sda == hakios_board()->haptic.scl) {
			onyx_chip = "no SIH6887, and the board file has no pins for the other one";
			thread_terminate(current_thread());
		}
		sih_mode = false;
		i2c_bus.sda = PIN_SDA;
		i2c_bus.scl = PIN_SCL;
		level = level > 5 ? 5 : level;
		onyx_chip = "no SIH6887 at 0x6b; the Awinic at 0x5a tried";
		haptic_thread(NULL, 0);
		thread_terminate(current_thread());
	}
	onyx_chip = "a SIH6887 at 0x6b";
	sih_unanswered = 0;
	(void)sih_write_reg(0x00, 0xaa);                /* soft reset */
	wait_ms(5);
	(void)sih_write_reg(0x0b, 0x00);
	(void)sih_update_reg(0xc2, 0x40, 0x00);
	for (unsigned i = 0; i < sizeof(sih_lra_0809) / sizeof(sih_lra_0809[0]); i++) {
		(void)sih_write_reg(sih_lra_0809[i][0], sih_lra_0809[i][1]);
	}
	(void)sih_write_reg(0x43, 0x5b);                /* drv_bst_vol(0x5c) */
	(void)sih_update_reg(0x45, 0xe0, 0x40);
	(void)sih_update_reg(0x45, 0x0e, 0x06);
	(void)sih_update_reg(0x46, 0x60, 0x40);
	(void)sih_update_reg(0x04, 0x40, 0x00);         /* disable LP standby */
	(void)sih_update_reg(0x06, 0x01, 0x00);
	(void)sih_read_reg(0x02, &dummy);
	(void)PE_parse_boot_argn("haptic_ram", &sih_ram_on, sizeof(sih_ram_on));
	if (sih_ram_on != 0 && kinds != 0) {
		sih_waves = sih_load_waveforms();
		if (sih_waves == 0) {
			sih_waves = sih_load_waveforms();       /* (once more: a transfer of 4 KB by hand) */
		}
	}
	say("haptic: SIH6887: %s, %u waveforms in the chip\n", sih_waves != 0 ? "HyperOS's effects" :
	    "the continuous mode for every tap", sih_waves);
	/* (for the overlay) */
	say("haptic: way: %s %u, bus errors %u\n", sih_waves != 0 ? "waves" : "BUZZ ONLY", sih_waves, sih_unanswered);

	major = cdevsw_add(-1, &haptic_cdevsw);
	if (major < 0 || devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "hakios-haptic") == NULL) {
		say("haptic: SIH6887: /dev/hakios-haptic cannot be made\n");
		thread_terminate(current_thread());
	}
	say("haptic: SM8735 SIH6887 (id=0x87, LRA 0809) ready on /dev/hakios-haptic; %u accesses not acknowledged\n", sih_unanswered);
	if (test_wanted()) {
		for (unsigned n = 0; n < 2; n++) {
			uint8_t before = 0, during = 0;

			(void)sih_read_reg(0x0e, &before);
			bool started = sih_start(0x60);
			wait_ms(60);
			(void)sih_read_reg(0x0e, &during);
			wait_ms(90);
			sih_stop();
			say("haptic: test buzz %u of 2: %s; the chip's state %#x before, %#x while it played\n", n + 1,
			    started ? "started" : "NOT STARTED", before, during);
			wait_ms(250);
		}
	}
	HakiosHapticsReady();

	enum { IDLE, TAP, LOOP, REST } state = IDLE;
	uint64_t since = 0, rest_until = 0, tap_onset = 0, followed = 0, tap_us = 25000;
	uint8_t playing_gain = 0;
	bool playing = false;

	while (!leaving) {
		uint64_t now = now_us();
		bool active = heard_us != 0 && now - heard_us < ACTIVE_US;
		uint32_t peak = heard_peak;
		uint8_t gain = sih_waves != 0 ? sih_gain_for(peak) : gain_for(peak);
		if (gain > 0x80) gain = 0x80;

		switch (state) {
		case IDLE:
		case TAP:
			if (active && onset_us != tap_onset && now - onset_us >= SETTLE_US) {
				uint64_t began = onset_us;
				/*
				 * (12-17) the chip drives the motor at its resonance as long as it is told to: what makes a tap feel like
				 * its element is how long and how hard -- a tick short and soft, a click crisp, a pop and a thud rounder,
				 * a heavy click long and full (tap_kind(): Android's effects by Darwin's peak and sharpness)
				 */
				unsigned kind = kinds != 0 ? tap_kind(peak, heard_samples, heard_crossings) : 0;
				uint8_t g = gain ? gain : 0x40;

				switch (kind) {
				case 3: tap_us = 9000; g = (uint8_t)(g * 3 / 4); break;            /* tick */
				case 1: tap_us = 14000; break;                                     /* click */
				case 5: tap_us = 18000; g = (uint8_t)(g * 7 / 8); break;           /* pop */
				case 4: tap_us = 24000; g = (uint8_t)(g * 7 / 8); break;           /* thud */
				case 6: tap_us = 32000; g = 0x80; break;                           /* heavy click */
				default: tap_us = 25000; break;                                    /* (haptic_kinds=0: as before) */
				}
				if (state == TAP && playing) {
					sih_stop();
					playing = false;
					wait_ms(4);
				}
				bool started;

				if (sih_waves >= 6 && kind != 0) {
					/* its element's own waveform, as long as it lasts and the motor's coming to rest */
					g = kind == 6 ? 0x80 : gain;
					tap_us = sih_wave_us[kind] + 4000;
					started = sih_play(kind, false, g);
				} else {
					started = sih_start(g);
				}
				if (started) {
					playing = true;
					playing_gain = g < 0x18 ? 0x18 : g;
					state = TAP;
					since = now;
					tap_onset = began;
					taps++;
					kind_count[kind < 11 ? kind : 0]++;
					if (taps <= TOLD_EVENTS) {
						say("haptic: tap %u: peak %u, %u sign changes in %u samples (mean rate %u): kind %u, %llu ms at gain "
						    "0x%02x\n", taps, peak, heard_crossings, heard_samples, rate_avg, kind,
						    (unsigned long long)(tap_us / 1000), playing_gain);
					}
				}
				break;
			}
			if (state == IDLE) {
				break;
			}
			if (active && quiet_us < tap_onset && now - since > TAP_US) {
				/* (a tap that has already played out: the vibration starts the motor again) */
				if (playing && sih_waves != 0) {
					sih_stop();     /* (the tap's waveform gives way to the one that goes round) */
					playing = false;
				}
				if (!playing && sih_start_long(gain ? gain : 0x40)) {
					playing = true;
					playing_gain = gain < 0x18 ? 0x18 : gain;
				}
				state = LOOP;
				since = followed = now;
				loops++;
				heard_peak = 0;
			} else if (playing && kind_ended(tap_us, now - since, active)) {
				sih_stop();
				playing = false;
				state = active ? TAP : IDLE;
			} else if (!playing && !active) {
				state = IDLE;
			}
			break;
		case LOOP:
			if (active && now - followed >= FOLLOW_US) {
				followed = now;
				heard_peak = 0;
				if (peak != 0 && (gain > playing_gain + 8 || gain + 8 < playing_gain)) {
					uint8_t g = gain < 0x18 ? 0x18 : gain;
					(void)sih_write_reg(0x07, g);
					playing_gain = g;
				}
			}
			if (!active || now - since > HAPTIC_MAX_MS * 1000ull) {
				if (now - since > HAPTIC_MAX_MS * 1000ull) {
					capped++;
					rest_until = now + HAPTIC_MAX_MS * 1000ull;
				}
				if (playing) {
					sih_stop();
					playing = false;
				}
				state = rest_until > now ? REST : IDLE;
			}
			break;
		case REST:
			if (now >= rest_until) {
				state = IDLE;
			}
			break;
		}
		wait_ms(4);
	}
	if (playing) {
		sih_stop();
	}
	say("haptic: SIH6887: %u taps (click %u, tick %u, thud %u, pop %u, heavy click %u, unsorted %u) and %u vibrations\n", taps,
	    kind_count[1], kind_count[3], kind_count[4], kind_count[5], kind_count[6], kind_count[0], loops);
	thread_terminate(current_thread());
}

void
hakios_haptic_init(void)
{
	thread_t thread;

	if (!PE_parse_boot_argn("haptic", &level, sizeof(level)) || level == 0) {
		return;
	}
	(void)PE_parse_boot_argn("haptic_kinds", &kinds, sizeof(kinds));
	if (hakios_board() != NULL && hakios_board()->soc != NULL &&
	    strcmp(hakios_board()->soc, "sm8735") == 0 && hakios_board()->pins.tlmm != 0) {
		sih_mode = true;
		if (kernel_thread_start(sih_haptic_thread, NULL, &thread) == KERN_SUCCESS) {
			thread_deallocate(thread);
		}
		return;
	}
	if (!hakios_board_has(HAKIOS_HAS_HAPTIC_AW86927)) {
		/* every address below is one phone's: not on a board that does not say it is wired the same */
		if (!hakios_board_has(HAKIOS_HAS_HAPTIC_CS40L26)) {     /* (that one is board/haptic_cs40l26.c's) */
			say("haptic: disabled: this board's board.dts lists no \"haptic-aw86927\"\n");
		}
		level = 0;
		return;
	}
	if (hakios_board()->pins.tlmm == 0) {
		say("haptic: disabled: the SoC file does not say where the pins are (pins { })\n");
		level = 0;
		return;
	}
	if (hakios_board()->haptic.sda == hakios_board()->haptic.scl) {
		say("haptic: disabled: the board file does not say which pins the chip is on (haptic { })\n");
		level = 0;
		return;
	}
	i2c_bus.sda = PIN_SDA;
	i2c_bus.scl = PIN_SCL;
	if (level > 5) {
		level = 5;
	}
	if (PE_parse_boot_argn("haptic_tap_gain", &tap_gain, sizeof(tap_gain)) && tap_gain > android_regs[AW_PLAYCFG2]) {
		say("haptic: haptic_tap_gain=%#x is above Android's gain: 0x%02x\n", tap_gain, android_regs[AW_PLAYCFG2]);
		tap_gain = android_regs[AW_PLAYCFG2];
	}
	if (kernel_thread_start(haptic_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}

/* At the run's end and on a panic's way out: the chip back into reset, if it was let out. */
void
hakios_haptic_quiesce(void)
{
	if (released && tlmm != 0) {
		leaving = true;
		if (sih_mode) {
			gpio_output(SIH_PIN_RST, false, PULL_NONE, 2);
		} else {
			reset_pin(false);
		}
		if (strcmp(hakios_board()->soc, "sm8735") == 0) {
			say("haptic: found: %s; %u accesses not acknowledged\n", onyx_chip, sih_unanswered);
		}
		if (level == 5) {
			say("haptic: at the run's end: %u taps and %u vibrations played (%u cut at %u ms), from %llu frames Darwin "
			    "wrote; the chip is held in reset\n", taps, loops, capped, HAPTIC_MAX_MS, written_frames);
		}
	}
}
