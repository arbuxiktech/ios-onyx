/*
 * The speakers of the Xiaomi 17 Pro Max (popsicle): their two amplifiers, Cirrus Logic CS35L43s. Every address below
 * belongs to this phone, and nothing here is touched unless hakios.adsp.c's adsp_play=2 asks for it.
 *
 * From Android's live device tree (backup/device-tree.dtb): both on the bus of i2c@1980000 (QUP SE13: GPIO 64 data,
 * 65 clock, pulled up), "B" at 0x40 (reset GPIO 10, interrupt 11) and "T" at 0x42 (reset GPIO 54, interrupt 47, and
 * GPIO 174 switching its output between the top speaker and the earpiece: low, "rcv_gpio_low", is the speaker). The
 * haptics' CS40L26 at 0x43 shares the bus and is never addressed here. The tree names no supplies: VA and VP are on.
 * They are fed by the primary TDM interface, which the audio DSP drives: four slots of 32 bits at 48 kHz, a bit clock
 * of 6.144 MHz; T takes slot 0, B slot 1 (Android's mixer paths: "ASPRX1 Slot Position").
 *
 * What is done, per amplifier, is what Xiaomi's driver does (MiCode vendor_qcom_opensource_audio-kernel, branch
 * annibale-w-oss, asoc/codecs/cs35l43: cs35l43_probe, cs35l43_set_pdata, cs35l43_pcm_startup / set_dai_fmt /
 * hw_params / component_set_sysclk / pll_config, cs35l43_main_amp_event), with one difference: Android has the
 * amplifier's own DSP run Cirrus's "Protection" firmware and the DAC fed from it ("PCM Source" DSP); here no firmware
 * is loaded, and the DAC is fed from the audio port's first channel ("PCM Source" ASPRX1). So nothing protects the
 * speakers: the level stays low (hakios_cs35l43_start's volume, below 0 dB, and the amplifier's gain).
 *
 *   prepare  the reset let go (high) after 2 ms low; the device and revision IDs read; the errata patch; the
 *            tree's boost peak current (4000 mA) and the data out's high impedance; the port: DSP_A, slots of
 *            32 bits, 24-bit words, the slot; the DAC from ASPRX1; 48 kHz; the PLL from the bit clock (6.144 MHz:
 *            0x28), the FS monitor (18, 33); the gain; the volume at its lowest
 *   start    only while the bit clock runs: the power-up patch, global enable, the port's RX1, the amplifier on;
 *            the volume to what is asked; the interrupt status read
 *   stop     the amplifier off, the power-down patch, global disable, the port off, "power-down done" waited for,
 *            and the reset held (low): as after the phone's own reset of these pins
 *
 * I2C is done by hand, as hakios.speaker.c does it for the POCO X5 Pro: a pin is pulled low or let go (and pulled
 * up), at 100 kHz at most; a register is a 32-bit address and a 32-bit value, both big endian (cs35l43-i2c.c).
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/param.h>
#include <sys/systm.h>
#include "board.h"

/* (12377, 2026-11-24: ported from 16.5's bsd/dev/hakios.cs35l43.c as it is; called by sm8850_dsp.c) */
bool hakios_cs35l43_prepare(uint32_t gain);
bool hakios_cs35l43_start(int32_t volume);
void hakios_cs35l43_report(const char *when);
void hakios_cs35l43_volume(int32_t volume);
void hakios_cs35l43_stop(void);
void hakios_cs35l43_quiesce(void);
void hakios_cs35l43_earpiece(bool earpiece);                    /* (12-09 ims11, calls) */
bool hakios_cs35l43_start_only(int32_t volume, unsigned mask);

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void loader_log_putc(char c);

#define TLMM_PHYS               0x0f100000UL
#define TLMM_SIZE               0x100000UL
#define GPIO_CFG(n)             (tlmm + 0x1000UL * (n))         /* [1:0] pull, [5:2] function, [8:6] drive, [9] output */
#define GPIO_IO(n)              (tlmm + 0x1000UL * (n) + 4)     /* bit 0 in, bit 1 out */
#define PULL_UP                 3u
#define SDA                     64
#define SCL                     65
#define SPEAKER_SWITCH          174

#define CS35L43_DEVID           0x0000
#define CS35L43_REVID           0x0004
#define CS35L43_TEST_KEY        0x0040
#define CS35L43_GLOBAL_ENABLES  0x2014
#define CS35L43_BLOCK_ENABLES   0x2018
#define CS35L43_REFCLK_INPUT    0x2C04
#define CS35L43_GLOBAL_SAMPLE_RATE 0x2C0C
#define CS35L43_FS_MON_0        0x2D10
#define CS35L43_BST_IPK_CTL     0x3808
#define CS35L43_VBST_CTL_2      0x3804
#define CS35L43_VBST_CTL_1      0x3800
#define CS35L43_BST_SFT_RAMP    0x380C
#define CS35L43_BST_COEFF       0x3810
#define CS35L43_BST_SLOPE_LBST  0x3814
#define CS35L43_BST_RSVD_1      0x3850
#define CS35L43_ASP_ENABLES1    0x4800
#define CS35L43_ASP_CONTROL2    0x4808
#define CS35L43_ASP_CONTROL3    0x480C
#define CS35L43_ASP_FRAME_CONTROL5 0x4820
#define CS35L43_ASP_DATA_CONTROL5 0x4840
#define CS35L43_DACPCM1_INPUT   0x4C00
#define CS35L43_AMP_CTRL        0x6000
#define CS35L43_AMP_GAIN        0x6C04
#define CS35L43_TST_DAC_MSM_CONFIG 0x7404
#define CS35L43_IRQ1_STATUS     0x10004
#define CS35L43_IRQ1_EINT_1     0x10010
#define CS35L43_MSM_PDN_DONE    (1u << 16)
#define CS35L43_HALO_BASE       0x2B80000       /* CS35L43_DSP1_CLOCK_FREQ: the core's registers (cs_dsp.c's HALO_*) */
#define CS35L43_INPUT_ASPRX1    0x08
#define CS35L43_VOLUME_LOWEST   0x391u          /* -111 dB: the control's minimum (0.125 dB a step, signed) */

struct amplifier {
	const char *name;
	uint8_t address;
	unsigned reset, slot, slot2;
	bool found;
};

static struct amplifier amplifiers[2] = {
	{ "T", 0x42, 54, 0, 2, false },
	{ "B", 0x40, 10, 1, 4, false },
};

static vm_offset_t tlmm;
static bool fault;                      /* a byte nobody acknowledged, or a value that did not read back */
static bool option_dump;                /* hakios_cs35l43_report() with the registers that decide the power-up (boot-arg
                                         * amp_dump=1; slow: ~30 registers by hand, which stalls the samples' loop) */

static int say(const char *format, ...) __printflike(1, 2);
extern void hakios_audio_amp_note(const char *line);    /* sm8850_dsp.c: the last of these lines, for the report at the end */

static int
say(const char *format, ...)
{
	char line[300];
	va_list list;
	int length;

	va_start(list, format);
	length = vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	for (const char *c = line; *c != 0; c++) {
		loader_log_putc(*c);
	}
	printf("%s", line);
	hakios_audio_amp_note(line);
	return length;
}

static uint32_t __attribute__((noinline))
rd(vm_offset_t address)
{
	uint32_t value;

	__asm__ volatile ("ldr %w0, [%1]" : "=r" (value) : "r" (address) : "memory");
	return value;
}

static void __attribute__((noinline))
wr(vm_offset_t address, uint32_t value)
{
	__asm__ volatile ("str %w0, [%1]" : : "r" (value), "r" (address) : "memory");
}

static void
spin_us(uint32_t us)
{
	uint64_t end, now;

	clock_interval_to_deadline(us, NSEC_PER_USEC, &end);
	do {
		now = mach_absolute_time();
	} while (now < end);
}

static void
wait_ms(uint32_t ms)
{
	delay_for_interval(ms, NSEC_PER_MSEC);
}

/* ---- I2C by hand: a pin driven low (output, 0) or let go (input, pulled up) ------------------------------ */

static void
half_bit(void)
{
	spin_us(5);
}

static void
line(unsigned pin, bool high)
{
	wr(GPIO_IO(pin), 0);
	wr(GPIO_CFG(pin), PULL_UP | 1u << 6 | (high ? 0 : 1u << 9));
}

static bool
level(unsigned pin)
{
	return rd(GPIO_IO(pin)) & 1;
}

static void
clock_high(void)
{
	line(SCL, true);
	for (int i = 0; i < 1000 && !level(SCL); i++) {
		spin_us(1);             /* (a device may hold the clock low) */
	}
	half_bit();
}

static void
start(void)
{
	line(SDA, true);
	clock_high();
	line(SDA, false);
	half_bit();
	line(SCL, false);
	half_bit();
}

static void
stop(void)
{
	line(SDA, false);
	half_bit();
	clock_high();
	line(SDA, true);
	half_bit();
}

static bool
put_byte(uint8_t byte)
{
	bool acked;

	for (int bit = 7; bit >= 0; bit--) {
		line(SDA, (byte >> bit) & 1);
		half_bit();
		clock_high();
		line(SCL, false);
	}
	line(SDA, true);
	half_bit();
	clock_high();
	acked = !level(SDA);
	line(SCL, false);
	half_bit();
	return acked;
}

static uint8_t
get_byte(bool more)
{
	uint8_t byte = 0;

	line(SDA, true);
	for (int bit = 7; bit >= 0; bit--) {
		half_bit();
		clock_high();
		byte = (uint8_t)(byte << 1 | level(SDA));
		line(SCL, false);
	}
	line(SDA, !more);
	half_bit();
	clock_high();
	line(SCL, false);
	line(SDA, true);
	half_bit();
	return byte;
}

static bool
put_word(uint32_t word)
{
	return put_byte((uint8_t)(word >> 24)) && put_byte((uint8_t)(word >> 16)) && put_byte((uint8_t)(word >> 8)) &&
	       put_byte((uint8_t)word);
}

/* one transaction at a time on the two pins: the amplifiers' and the haptics' (CS40L26, below) share them */
static LCK_GRP_DECLARE(cs_bus_group, "hakios-cs-i2c");
static LCK_MTX_DECLARE(cs_bus_lock, &cs_bus_group);

static bool
reg_read(const struct amplifier *a, uint32_t reg, uint32_t *value)
{
	bool ok;

	lck_mtx_lock(&cs_bus_lock);
	start();
	ok = put_byte((uint8_t)(a->address << 1)) && put_word(reg);
	if (ok) {
		start();
		ok = put_byte((uint8_t)(a->address << 1 | 1));
	}
	if (ok) {
		*value = (uint32_t)get_byte(true) << 24;
		*value |= (uint32_t)get_byte(true) << 16;
		*value |= (uint32_t)get_byte(true) << 8;
		*value |= get_byte(false);
	}
	stop();
	lck_mtx_unlock(&cs_bus_lock);
	if (!ok) {
		say("cs35l43: %s (%#x): register %#x NOT READ: nobody acknowledged\n", a->name, a->address, reg);
		fault = true;
	}
	return ok;
}

static bool
reg_write(const struct amplifier *a, uint32_t reg, uint32_t value)
{
	bool ok;

	lck_mtx_lock(&cs_bus_lock);
	start();
	ok = put_byte((uint8_t)(a->address << 1)) && put_word(reg) && put_word(value);
	stop();
	lck_mtx_unlock(&cs_bus_lock);
	if (!ok) {
		say("cs35l43: %s (%#x): register %#x NOT WRITTEN (%#x): nobody acknowledged\n", a->name, a->address, reg, value);
		fault = true;
	}
	return ok;
}

static bool
reg_update(const struct amplifier *a, uint32_t reg, uint32_t mask, uint32_t value)
{
	uint32_t old = 0, now = 0;

	if (!reg_read(a, reg, &old) || !reg_write(a, reg, (old & ~mask) | (value & mask))) {
		return false;
	}
	if (reg_read(a, reg, &now) && (now & mask) != (value & mask)) {
		say("cs35l43: %s: register %#x reads %#x after %#x was written into %#x: NOT TAKEN\n", a->name, reg, now,
		    value & mask, mask);
		fault = true;
		return false;
	}
	return true;
}

static void
test_key_write(const struct amplifier *a, uint32_t reg, uint32_t value)
{
	/* (cs35l43_pup_patch / pdn_patch: the test registers unlocked, the one written, locked again) */
	reg_write(a, CS35L43_TEST_KEY, 0x55);
	reg_write(a, CS35L43_TEST_KEY, 0xAA);
	reg_write(a, reg, value);
	reg_write(a, CS35L43_TEST_KEY, 0xCC);
	reg_write(a, CS35L43_TEST_KEY, 0x33);
}

static void
bus_pins(void)
{
	if (tlmm == 0) {
		tlmm = ml_io_map(TLMM_PHYS, TLMM_SIZE);
	}
	line(SDA, true);
	line(SCL, true);
}

/*
 * ---- the haptics: Cirrus Logic CS40L26A ----------------------------------------------------------------
 * The phone's vibration motor's driver (dt: cs40l26@43 on this bus, reset-gpios TLMM 9 active low, interrupt
 * TLMM 80, not used). Out of reset its DSP runs its ROM firmware, which plays its own effects when told in its
 * mailbox (Cirrus's cs40l26.h: DSP_VIRTUAL1_MBOX_1 0x13020; ROM effects 0x01800000 + n, n < 0x27; the buzz
 * generator 0x01800080 + n; stop 0x05000000; PREVENT_HIBER 0x02000003): no firmware of Android's is loaded.
 */
#define CS40L26_DEVID           0x0
#define CS40L26_REVID           0x4
#define CS40L26_DEVID_A         0x40A260
#define CS40L26_MBOX            0x13020
#define CS40L26_PREVENT_HIBER   0x02000003u

static struct amplifier haptics = { "haptics", 0x43, 9, 0, 0, false };

/* reset released, the chip asked who it is, kept awake: true when it answers as a CS40L26 */
bool hakios_cs40l26_up(void);
bool hakios_cs40l26_mbox(uint32_t command);

bool
hakios_cs40l26_up(void)
{
	uint32_t id = 0, rev = 0;

	bus_pins();
	if (!haptics.found) {
		wr(GPIO_IO(haptics.reset), 0);
		wr(GPIO_CFG(haptics.reset), 7u << 6 | 1u << 9);        /* output, 16 mA, no pull: low = reset */
		wait_ms(2);
		wr(GPIO_IO(haptics.reset), 2);                          /* released */
		wait_ms(20);                                            /* (its ROM firmware boots) */
	}
	if (!reg_read(&haptics, CS40L26_DEVID, &id) || !reg_read(&haptics, CS40L26_REVID, &rev)) {
		say("cs40l26: the haptics chip does not answer at %#x\n", haptics.address);
		return false;
	}
	/* (this phone's says 0x40A270 revision 0xB2: the CS40L27, the same family, mailbox and ROM effects) */
	say("cs40l26: the haptics chip: device %#x revision %#x%s\n", id, rev, id == CS40L26_DEVID_A || id == 0x40A270 ? "" :
	    " (NOT a CS40L26/27: left alone)");
	if (id != CS40L26_DEVID_A && id != 0x40A270) {
		return false;
	}
	haptics.found = true;
	return hakios_cs40l26_mbox(CS40L26_PREVENT_HIBER);
}

bool
hakios_cs40l26_mbox(uint32_t command)
{
	return haptics.found && reg_write(&haptics, CS40L26_MBOX, command);
}

/*
 * (board/haptic_cs40l26.c) One of the haptics chip's registers, read or written by itself: under the bus's lock as
 * the amplifiers' are, the pins taken as GPIOs the first time, and without the amplifiers' fault flag or their
 * "found" (whether the haptics answered is that driver's to judge). false: nobody acknowledged.
 */
bool hakios_cs40l26_read(uint32_t reg, uint32_t *value);
bool hakios_cs40l26_write(uint32_t reg, uint32_t value);

static bool haptics_bus_taken;

/* (under cs_bus_lock) */
static void
haptics_bus(void)
{
	if (tlmm == 0) {
		tlmm = ml_io_map(TLMM_PHYS, TLMM_SIZE);
	}
	if (!haptics_bus_taken) {
		line(SDA, true);
		line(SCL, true);
		haptics_bus_taken = true;
	}
}

bool
hakios_cs40l26_read(uint32_t reg, uint32_t *value)
{
	uint32_t got = 0;
	bool ok;

	lck_mtx_lock(&cs_bus_lock);
	haptics_bus();
	start();
	ok = put_byte((uint8_t)(haptics.address << 1)) && put_word(reg);
	if (ok) {
		start();
		ok = put_byte((uint8_t)(haptics.address << 1 | 1));
	}
	if (ok) {
		got = (uint32_t)get_byte(true) << 24;
		got |= (uint32_t)get_byte(true) << 16;
		got |= (uint32_t)get_byte(true) << 8;
		got |= get_byte(false);
	}
	stop();
	lck_mtx_unlock(&cs_bus_lock);
	if (ok) {
		*value = got;
	}
	return ok;
}

bool
hakios_cs40l26_write(uint32_t reg, uint32_t value)
{
	bool ok;

	lck_mtx_lock(&cs_bus_lock);
	haptics_bus();
	start();
	ok = put_byte((uint8_t)(haptics.address << 1)) && put_word(reg) && put_word(value);
	stop();
	lck_mtx_unlock(&cs_bus_lock);
	return ok;
}

/*
 * ---- POCO F7 (onyx, SM8735): two Awinic amplifiers, chip ID 0x2113 (Xiaomi's aw882xx driver, Linux's aw88261.c) ----
 * 0x34 the left channel's (reset TLMM 124, and TLMM 183 switching its output between the speaker, low, and the
 * earpiece), 0x35 the right one's (reset TLMM 128), on QUP SE15's pins 44 and 45. Registers are 8 bits, values 16, big
 * endian. They take their slot of the audio DSP's TDM (sm8850_dsp.c), slots of 32 bits at 96 kHz.
 *
 * The order of everything below is that of Xiaomi's aw882xx_dlkm.ko (aw882xx_device_start, _stop, aw882xx_init for this
 * chip), the registers' values are those of the phone's own aw882xx_acf.bin (O10U, profile "Music"). Two differences: the
 * amplifiers' voltage and current samples are not sent back on the bus (register 8 bit 6: nothing here reads them), so
 * that measurement's trimming (register 0x50) is left alone too. The speakers' protection is Awinic's, in the DSP: the
 * graph has its module (0x4bb3) with the phone's tuning; the level still starts low (spk_below).
 */
#define ONYX_AW_SDA             44u
#define ONYX_AW_SCL             45u
#define ONYX_AW_RST_L           124u
#define ONYX_AW_RST_R           128u
#define ONYX_AW_SPKSW           183u

static bool onyx_aw_found[2];

static inline bool
amp_is_sm8735(void)
{
	const struct hakios_board *b = hakios_board();
	return b != NULL && b->soc != NULL && strcmp(b->soc, "sm8735") == 0;
}

static inline void
onyx_aw_line(unsigned pin, bool high)
{
	uint32_t egpio = (rd(GPIO_CFG(pin)) & (1u << 11)) ? (1u << 12) : 0;
	wr(GPIO_IO(pin), 0);
	wr(GPIO_CFG(pin), PULL_UP | (high ? 0u : (1u << 9)) | egpio);
}

static inline void
onyx_aw_dly(void)
{
	uint64_t end;
	clock_interval_to_deadline(5, NSEC_PER_USEC, &end);
	while (mach_absolute_time() < end) {
		__asm__ volatile ("yield" ::: "memory");
	}
}

static inline bool
onyx_aw_bit(bool out)
{
	bool in;
	onyx_aw_line(ONYX_AW_SDA, out);
	onyx_aw_dly();
	onyx_aw_line(ONYX_AW_SCL, true);
	for (unsigned i = 0; !(rd(GPIO_IO(ONYX_AW_SCL)) & 1u) && i < 100; i++) {
		onyx_aw_dly();
	}
	onyx_aw_dly();
	in = (rd(GPIO_IO(ONYX_AW_SDA)) & 1u) != 0;
	onyx_aw_line(ONYX_AW_SCL, false);
	return in;
}

static bool
onyx_aw_wr_byte(uint8_t b)
{
	for (int i = 7; i >= 0; i--) {
		(void)onyx_aw_bit((b >> i) & 1u);
	}
	return !onyx_aw_bit(true);
}

static uint8_t
onyx_aw_rd_byte(bool ack)
{
	uint8_t v = 0;
	for (int i = 7; i >= 0; i--) {
		v = (uint8_t)((v << 1) | (onyx_aw_bit(true) ? 1u : 0u));
	}
	(void)onyx_aw_bit(!ack);
	return v;
}

static bool
onyx_aw_read16(uint8_t addr, uint8_t reg, uint16_t *out)
{
	uint32_t sc0, si0, sc1, si1;
	bool ok = false;

	if (tlmm == 0) return false;
	lck_mtx_lock(&cs_bus_lock);
	sc0 = rd(GPIO_CFG(ONYX_AW_SDA)); si0 = rd(GPIO_IO(ONYX_AW_SDA));
	sc1 = rd(GPIO_CFG(ONYX_AW_SCL)); si1 = rd(GPIO_IO(ONYX_AW_SCL));
	onyx_aw_line(ONYX_AW_SDA, true); onyx_aw_line(ONYX_AW_SCL, true); onyx_aw_dly();
	onyx_aw_line(ONYX_AW_SDA, false); onyx_aw_dly(); onyx_aw_line(ONYX_AW_SCL, false); onyx_aw_dly();
	if (onyx_aw_wr_byte((uint8_t)(addr << 1)) && onyx_aw_wr_byte(reg)) {
		onyx_aw_line(ONYX_AW_SDA, true); onyx_aw_dly(); onyx_aw_line(ONYX_AW_SCL, true); onyx_aw_dly();
		onyx_aw_line(ONYX_AW_SDA, false); onyx_aw_dly(); onyx_aw_line(ONYX_AW_SCL, false); onyx_aw_dly();
		if (onyx_aw_wr_byte((uint8_t)((addr << 1) | 1u))) {
			uint8_t hi = onyx_aw_rd_byte(true);
			uint8_t lo = onyx_aw_rd_byte(false);
			*out = (uint16_t)(((uint16_t)hi << 8) | lo);
			ok = true;
		}
	}
	onyx_aw_line(ONYX_AW_SDA, false); onyx_aw_dly(); onyx_aw_line(ONYX_AW_SCL, true); onyx_aw_dly(); onyx_aw_line(ONYX_AW_SDA, true); onyx_aw_dly();
	wr(GPIO_IO(ONYX_AW_SDA), si0 & 2u); wr(GPIO_CFG(ONYX_AW_SDA), sc0);
	wr(GPIO_IO(ONYX_AW_SCL), si1 & 2u); wr(GPIO_CFG(ONYX_AW_SCL), sc1);
	lck_mtx_unlock(&cs_bus_lock);
	return ok;
}

static bool
onyx_aw_write16(uint8_t addr, uint8_t reg, uint16_t val)
{
	uint32_t sc0, si0, sc1, si1;
	bool ok;

	if (tlmm == 0) return false;
	lck_mtx_lock(&cs_bus_lock);
	sc0 = rd(GPIO_CFG(ONYX_AW_SDA)); si0 = rd(GPIO_IO(ONYX_AW_SDA));
	sc1 = rd(GPIO_CFG(ONYX_AW_SCL)); si1 = rd(GPIO_IO(ONYX_AW_SCL));
	onyx_aw_line(ONYX_AW_SDA, true); onyx_aw_line(ONYX_AW_SCL, true); onyx_aw_dly();
	onyx_aw_line(ONYX_AW_SDA, false); onyx_aw_dly(); onyx_aw_line(ONYX_AW_SCL, false); onyx_aw_dly();
	ok = onyx_aw_wr_byte((uint8_t)(addr << 1)) && onyx_aw_wr_byte(reg) &&
	     onyx_aw_wr_byte((uint8_t)(val >> 8)) && onyx_aw_wr_byte((uint8_t)(val & 0xffu));
	onyx_aw_line(ONYX_AW_SDA, false); onyx_aw_dly(); onyx_aw_line(ONYX_AW_SCL, true); onyx_aw_dly(); onyx_aw_line(ONYX_AW_SDA, true); onyx_aw_dly();
	wr(GPIO_IO(ONYX_AW_SDA), si0 & 2u); wr(GPIO_CFG(ONYX_AW_SDA), sc0);
	wr(GPIO_IO(ONYX_AW_SCL), si1 & 2u); wr(GPIO_CFG(ONYX_AW_SCL), sc1);
	lck_mtx_unlock(&cs_bus_lock);
	return ok;
}

static bool
onyx_aw_upd16(uint8_t addr, uint8_t reg, uint16_t mask, uint16_t val)
{
	uint16_t cur = 0;
	if (!onyx_aw_read16(addr, reg, &cur)) return false;
	return onyx_aw_write16(addr, reg, (uint16_t)((cur & ~mask) | (val & mask)));
}

static void
onyx_aw_gpio_out(unsigned pin, bool high)
{
	uint32_t egpio = (rd(GPIO_CFG(pin)) & (1u << 11)) ? (1u << 12) : 0;
	wr(GPIO_IO(pin), high ? 2u : 0u);
	wr(GPIO_CFG(pin), (2u << 6) | (1u << 9) | egpio);
}

#define AW_ID                   0x00            /* 0x2113; 0x55aa written: a reset of the registers */
#define AW_SYSST                0x01            /* what the chip says of itself */
#define AW_SYSINT               0x02            /* cleared by reading it */
#define AW_SYSCTRL              0x04
#define AW_SYSCTRL_PWDN         (1u << 0)
#define AW_SYSCTRL_AMPPD        (1u << 1)
#define AW_SYSCTRL_HMUTE        (1u << 8)
#define AW_SYSCTRL_ULS_HMUTE    (1u << 14)
#define AW_VOLUME               0x05            /* [9:6] steps of 6 dB down, [5:0] eighths of a dB (under 48) */
#define AW_I2SCTRL3             0x08
#define AW_I2SCTRL3_TX          (1u << 6)
#define AW_DBGCTRL              0x14
#define AW_DBGCTRL_DITHER       (1u << 14)
#define AW_SYSST_PLL            0x0011u         /* the clock stable, the PLL locked */
#define AW_SYSST_LOOKED_AT      0x4b3bu         /* too low a voltage, the boost's overcurrent, ... */
#define AW_SYSST_RUNS           0x0311u         /* ... of which only these: the boost done, switching, the clock's two */
#define AW_SYSST_HURTS          0x000au         /* ... and these: too hot, too much current */
#define AW_MUTE                 (90u * 8)       /* eighths of a dB under full: the driver's "mute" */

static const struct { uint8_t reg; uint16_t left; } onyx_aw_music[] = {
	{ 0x03, 0xb4c4 }, { 0x04, 0x3240 }, { 0x05, 0x1011 }, { 0x06, 0x34e9 }, { 0x07, 0x3020 }, { 0x08, 0x00f6 },
	{ 0x09, 0x6672 }, { 0x0a, 0x0964 }, { 0x0b, 0x2590 }, { 0x0c, 0x1c64 }, { 0x0d, 0x005b }, { 0x0e, 0x4a9b },
	{ 0x0f, 0x5064 }, { 0x10, 0xd008 }, { 0x11, 0x1f20 }, { 0x12, 0x002b }, { 0x13, 0x2102 }, { 0x14, 0xc003 },
	{ 0x15, 0x0643 }, { 0x16, 0x000a }, { 0x30, 0x866d }, { 0x31, 0x7193 }, { 0x32, 0x4306 }, { 0x33, 0x689b },
	{ 0x34, 0x90dc }, { 0x35, 0xd508 }, { 0x36, 0xa835 }, { 0x37, 0xf184 }, { 0x38, 0x0800 }, { 0x3a, 0x8884 },
	{ 0x3b, 0x0666 }, { 0x3c, 0x8ed2 }, { 0x3d, 0x8663 }, { 0x3e, 0x01af }, { 0x3f, 0x0a06 }, { 0x40, 0xb01e },
	{ 0x51, 0x00f3 }, { 0x52, 0x3ee8 }, { 0x53, 0x8005 }, { 0x54, 0x1748 }, { 0x55, 0x0202 }, { 0x56, 0x3800 },
	{ 0x57, 0x84c9 }, { 0x58, 0x40d6 }, { 0x59, 0x0000 }, { 0x5a, 0x0000 }, { 0x5b, 0x01c0 }, { 0x5c, 0x0049 },
	{ 0x60, 0x0ac8 }, { 0x61, 0x796c }, { 0x62, 0x4a40 }, { 0x63, 0x6077 }, { 0x64, 0x0053 }, { 0x65, 0x5ca1 },
	{ 0x66, 0x40f9 }, { 0x67, 0x508e }, { 0x68, 0x0048 },
};
/* where the right one's differ: the volume's start, its slot, and what it would send back */
static const struct { uint8_t reg; uint16_t right; } onyx_aw_music_right[] = {
	{ 0x05, 0x0011 }, { 0x06, 0x38e9 }, { 0x07, 0x3111 }, { 0x08, 0x00f7 },
};

/*
 * (2026-12-23) where the profile "Receiver" of the same file differs, for the left one while it plays through the earpiece
 * (HyperOS: aw_dev_0_prof "Receiver" with the switch at 1, in mixer_paths_overlay_static.xml's path "handset").
 */
static const struct { uint8_t reg; uint16_t music, receiver; } onyx_aw_receiver[] = {
	{ 0x04, 0x3240, 0x1240 }, { 0x05, 0x1011, 0x1010 }, { 0x09, 0x6672, 0x626d }, { 0x10, 0xd008, 0xc408 },
	{ 0x11, 0x1f20, 0x47a2 }, { 0x60, 0x0ac8, 0x0fcd }, { 0x61, 0x796c, 0x7938 },
};

static const struct { uint8_t address; unsigned reset; const char *name; } onyx_aw[2] = {
	{ 0x34, ONYX_AW_RST_L, "left" }, { 0x35, ONYX_AW_RST_R, "right" },
};
static uint32_t onyx_aw_base[2];                /* the profile's own volume (eighths of a dB under full) */
static uint16_t onyx_aw_volume_high[2];         /* register 5's bits over the volume */
static uint32_t onyx_aw_at[2];                  /* where the volume is now */
static bool onyx_aw_on[2];

/* `under': eighths of a dB under the profile's level */
static bool
onyx_aw_set_volume(unsigned i, uint32_t under)
{
	uint32_t v = MIN(onyx_aw_base[i] + under, AW_MUTE);

	if (!onyx_aw_write16(onyx_aw[i].address, AW_VOLUME, (uint16_t)(onyx_aw_volume_high[i] | (v / 48) << 6 | v % 48))) {
		return false;
	}
	onyx_aw_at[i] = under;
	return true;
}

/* in steps of 6 dB, as the driver fades */
static bool
onyx_aw_fade(unsigned i, uint32_t under)
{
	while (onyx_aw_at[i] != under) {
		uint32_t at = onyx_aw_at[i], next = at > under ? (at - under > 48 ? at - 48 : under) : (under - at > 48 ? at + 48 : under);

		if (!onyx_aw_set_volume(i, next)) {
			return false;
		}
	}
	return true;
}

static void
onyx_aw_clear_interrupts(unsigned i)
{
	uint16_t unused;

	(void)onyx_aw_read16(onyx_aw[i].address, AW_SYSINT, &unused);
	(void)onyx_aw_read16(onyx_aw[i].address, AW_SYSINT, &unused);
}

/* muted, then its amplifier and all of it powered down: from any state (aw882xx_device_stop) */
static bool
onyx_aw_stop_one(unsigned i)
{
	uint8_t a = onyx_aw[i].address;
	bool ok;

	onyx_aw_clear_interrupts(i);
	ok = onyx_aw_upd16(a, AW_SYSCTRL, AW_SYSCTRL_ULS_HMUTE, AW_SYSCTRL_ULS_HMUTE);
	if (onyx_aw_on[i]) {
		ok &= onyx_aw_fade(i, AW_MUTE);
	} else {
		ok &= onyx_aw_set_volume(i, AW_MUTE);
	}
	ok &= onyx_aw_upd16(a, AW_SYSCTRL, AW_SYSCTRL_HMUTE, AW_SYSCTRL_HMUTE);
	wait_ms(5);
	ok &= onyx_aw_upd16(a, AW_SYSCTRL, AW_SYSCTRL_AMPPD, AW_SYSCTRL_AMPPD);
	ok &= onyx_aw_upd16(a, AW_SYSCTRL, AW_SYSCTRL_PWDN, AW_SYSCTRL_PWDN);
	onyx_aw_on[i] = false;
	return ok;
}

/* out of reset, who it is, the profile's registers; left muted and powered down */
static bool
onyx_aw_prepare_one(unsigned i)
{
	uint8_t a = onyx_aw[i].address;
	uint16_t id = 0, high = 0, low = 0, value;
	unsigned wrong = 0;

	onyx_aw_found[i] = onyx_aw_on[i] = false;
	onyx_aw_gpio_out(onyx_aw[i].reset, false);
	wait_ms(2);
	onyx_aw_gpio_out(onyx_aw[i].reset, true);
	wait_ms(5);
	if (!onyx_aw_read16(a, AW_ID, &id) || id != 0x2113) {
		say("aw882xx: the %s amplifier (%#x): %s %#x: left in reset\n", onyx_aw[i].name, a, id == 0 ? "no answer," :
		    "not the chip expected: ID", id);
		onyx_aw_gpio_out(onyx_aw[i].reset, false);
		return false;
	}
	if (!onyx_aw_write16(a, AW_ID, 0x55aa)) {
		goto fail;
	}
	wait_ms(3);
	if (!onyx_aw_write16(a, 0x73, 0x1d40)) {        /* (aw882xx_init for 0x2113: its fuses read, 3 ms) */
		goto fail;
	}
	wait_ms(3);
	for (unsigned n = 0; n < sizeof(onyx_aw_music) / sizeof(onyx_aw_music[0]); n++) {
		uint8_t reg = onyx_aw_music[n].reg;

		value = onyx_aw_music[n].left;
		for (unsigned m = 0; i == 1 && m < sizeof(onyx_aw_music_right) / sizeof(onyx_aw_music_right[0]); m++) {
			if (onyx_aw_music_right[m].reg == reg) {
				value = onyx_aw_music_right[m].right;
			}
		}
		if (reg == AW_SYSCTRL) {
			value |= AW_SYSCTRL_PWDN | AW_SYSCTRL_AMPPD | AW_SYSCTRL_HMUTE | AW_SYSCTRL_ULS_HMUTE;
		} else if (reg == AW_VOLUME) {
			onyx_aw_base[i] = (value >> 6 & 0xfu) * 48 + (value & 0x3fu);
			onyx_aw_volume_high[i] = value & 0xfc00;
			value = (uint16_t)(onyx_aw_volume_high[i] | (AW_MUTE / 48) << 6);
			onyx_aw_at[i] = AW_MUTE;
		} else if (reg == AW_I2SCTRL3) {
			value &= (uint16_t)~AW_I2SCTRL3_TX;
		}
		if (!onyx_aw_write16(a, reg, value)) {
			goto fail;
		}
		/* (read back the ones that decide what reaches the speaker) */
		if (reg <= AW_I2SCTRL3 || reg >= 0x60) {
			uint16_t now = 0;

			if (!onyx_aw_read16(a, reg, &now)) {
				goto fail;
			}
			if (now != value) {
				wrong++;
				say("aw882xx: the %s amplifier: register %#x reads %#x after %#x\n", onyx_aw[i].name, reg, now, value);
			}
		}
	}
	/* aw_pid_2113_frcset_check: a chip whose fuses say nothing gets its boost set like this */
	if (!onyx_aw_read16(a, 0x79, &high) || !onyx_aw_read16(a, 0x7d, &low)) {
		goto fail;
	}
	if ((high & low & 0x7c00) == 0) {
		if (!onyx_aw_upd16(a, 0x62, 0x1000, 0x1000) || !onyx_aw_upd16(a, 0x64, 0x0007, 0x0004) ||
		    !onyx_aw_upd16(a, 0x65, 0x0003, 0x0002) || !onyx_aw_upd16(a, 0x66, 0xc000, 0x8000) ||
		    !onyx_aw_upd16(a, 0x67, 0x0008, 0x0000) || !onyx_aw_upd16(a, 0x68, 0x0380, 0x0100)) {
			goto fail;
		}
	}
	if (!onyx_aw_stop_one(i)) {
		goto fail;
	}
	onyx_aw_found[i] = true;
	say("aw882xx: the %s amplifier (%#x): ID %#x, set up, muted and powered down (%u registers read back otherwise; fuses %#x %#x)\n",
	    onyx_aw[i].name, a, id, wrong, high, low);
	return true;
fail:
	say("aw882xx: the %s amplifier (%#x) STOPPED ANSWERING while it was set up: held in reset\n", onyx_aw[i].name, a);
	onyx_aw_gpio_out(onyx_aw[i].reset, false);
	return false;
}

/* until the status has all of `wanted' of `looked_at': ten looks, 2 ms apart */
static bool
onyx_aw_wait_status(unsigned i, uint16_t looked_at, uint16_t wanted, uint16_t *status)
{
	for (unsigned n = 0; n < 10; n++) {
		*status = 0;
		if (onyx_aw_read16(onyx_aw[i].address, AW_SYSST, status) && (*status & looked_at) == wanted) {
			return true;
		}
		wait_ms(2);
	}
	return false;
}

/*
 * aw882xx_device_start, while the bit clock runs. (12-16) onyx's tree has pll-check-disable on both amplifiers, and with
 * it the driver makes neither of its two checks (the PLL's lock, then the status after the power-up): it starts them
 * regardless. Here both are still looked at and said, but only no answer, heat or overcurrent stops the start.
 */
static bool
onyx_aw_start_one(unsigned i, uint32_t under)
{
	uint8_t a = onyx_aw[i].address;
	uint16_t status = 0;
	const char *what = "does not answer";

	if (onyx_aw_on[i]) {
		return onyx_aw_fade(i, under);
	}
	if (!onyx_aw_upd16(a, AW_DBGCTRL, AW_DBGCTRL_DITHER, 0) || !onyx_aw_upd16(a, AW_SYSCTRL, AW_SYSCTRL_PWDN, 0)) {
		goto fail;
	}
	wait_ms(2);
	if (!onyx_aw_wait_status(i, AW_SYSST_PLL, AW_SYSST_PLL, &status)) {
		say("aw882xx: the %s amplifier: its PLL does not say locked (status %#x): started all the same\n", onyx_aw[i].name,
		    status);
	}
	if (!onyx_aw_upd16(a, AW_SYSCTRL, AW_SYSCTRL_AMPPD, 0)) {
		goto fail;
	}
	wait_ms(1);
	if (!onyx_aw_wait_status(i, AW_SYSST_LOOKED_AT, AW_SYSST_RUNS, &status)) {
		if (status & AW_SYSST_HURTS) {
			what = "says it is too hot or draws too much";
			goto fail;
		}
		say("aw882xx: the %s amplifier: status %#x after the power-up, %#x expected: started all the same\n", onyx_aw[i].name,
		    status, AW_SYSST_RUNS);
	}
	if (!onyx_aw_upd16(a, AW_SYSCTRL, AW_SYSCTRL_ULS_HMUTE, 0) ||
	    !onyx_aw_upd16(a, AW_DBGCTRL, AW_DBGCTRL_DITHER, AW_DBGCTRL_DITHER) ||
	    !onyx_aw_upd16(a, AW_SYSCTRL, AW_SYSCTRL_HMUTE, 0)) {
		goto fail;
	}
	onyx_aw_on[i] = true;
	if (!onyx_aw_fade(i, under)) {
		goto fail;
	}
	onyx_aw_clear_interrupts(i);
	return true;
fail:
	say("aw882xx: the %s amplifier %s (status %#x): off\n", onyx_aw[i].name, what, status);
	(void)onyx_aw_stop_one(i);
	return false;
}

/*
 * The left amplifier to the earpiece with the profile "Receiver", or to the speaker with "Music": powered down while its
 * registers and the switch change, back at the level it had after. Without a chip (before the preparation) the switch alone.
 */
static void
onyx_aw_output(bool earpiece)
{
	const uint16_t off = AW_SYSCTRL_PWDN | AW_SYSCTRL_AMPPD | AW_SYSCTRL_HMUTE | AW_SYSCTRL_ULS_HMUTE;
	const bool ran = onyx_aw_found[0] && onyx_aw_on[0];
	const uint32_t under = onyx_aw_at[0];
	bool ok = true;

	if (onyx_aw_found[0]) {
		if (ran) {
			ok = onyx_aw_stop_one(0);
		}
		for (unsigned n = 0; ok && n < sizeof(onyx_aw_receiver) / sizeof(onyx_aw_receiver[0]); n++) {
			uint8_t reg = onyx_aw_receiver[n].reg;
			uint16_t value = earpiece ? onyx_aw_receiver[n].receiver : onyx_aw_receiver[n].music;

			if (reg == AW_SYSCTRL) {
				value |= off;
			} else if (reg == AW_VOLUME) {
				onyx_aw_base[0] = (value >> 6 & 0xfu) * 48 + (value & 0x3fu);
				onyx_aw_volume_high[0] = value & 0xfc00;
				ok = onyx_aw_set_volume(0, AW_MUTE);
				continue;
			}
			ok = onyx_aw_write16(onyx_aw[0].address, reg, value);
		}
	}
	onyx_aw_gpio_out(ONYX_AW_SPKSW, earpiece);
	if (ran && ok) {
		ok = onyx_aw_start_one(0, under);
	}
	say("aw882xx: the left amplifier: %s%s\n", earpiece ? "THE EARPIECE" : "the speaker",
	    !onyx_aw_found[0] ? " (the switch alone)" : ok ? "" : " (ITS PROFILE WAS NOT TAKEN)");
}

/* ---- the amplifiers ----------------------------------------------------------------------------------- */

bool
hakios_cs35l43_prepare(uint32_t gain)
{
	if (amp_is_sm8735()) {
		bool ok;

		(void)gain;             /* (the profile's) */
		if (tlmm == 0) {
			tlmm = ml_io_map(TLMM_PHYS, TLMM_SIZE);
		}
		if (tlmm == 0) {
			return false;
		}
		onyx_aw_gpio_out(ONYX_AW_SPKSW, false);         /* the speaker, not the earpiece */
		ok = onyx_aw_prepare_one(0);
		return onyx_aw_prepare_one(1) || ok;            /* (one speaker is better than none) */
	}
	unsigned found = 0;
	uint32_t boost_mv = 11000;

	{
		uint32_t dump = 0;

		option_dump = PE_parse_boot_argn("amp_dump", &dump, sizeof(dump)) && dump != 0;
	}
	PE_parse_boot_argn("spk_boost", &boost_mv, sizeof(boost_mv));
	fault = false;
	bus_pins();
	say("cs35l43: the bus's pins before: data %u clock %u (both should be high: pulled up)\n", level(SDA), level(SCL));
	/*
	 * the top amplifier's output to the SPEAKER, not the earpiece: GPIO 174 HIGH. (12-10 ims13: it was LOW here, which is
	 * the EARPIECE -- HyperOS read live: high at rest and for music, low in a call; Cirrus' "Enable RCV Pin Control"
	 * 1 = rcv_gpio_high = Xiaomi's default, 0 = rcv_gpio_low = their "handset" path. iOS's top channel had been
	 * playing through the earpiece: todo item 18, "volume too low".)
	 */
	wr(GPIO_IO(SPEAKER_SWITCH), 2);
	wr(GPIO_CFG(SPEAKER_SWITCH), PULL_UP | 0u << 6 | 1u << 9);
	for (unsigned i = 0; i < 2; i++) {
		struct amplifier *a = &amplifiers[i];

		wr(GPIO_IO(a->reset), 0);
		wr(GPIO_CFG(a->reset), 7u << 6 | 1u << 9);      /* output, 16 mA, no pull: low */
	}
	wait_ms(2);
	for (unsigned i = 0; i < 2; i++) {
		wr(GPIO_IO(amplifiers[i].reset), 2);            /* high: out of reset */
	}
	wait_ms(5);
	for (unsigned i = 0; i < 2; i++) {
		struct amplifier *a = &amplifiers[i];
		uint32_t devid = 0, revid = 0;

		fault = false;
		if (!reg_read(a, CS35L43_DEVID, &devid) || !reg_read(a, CS35L43_REVID, &revid)) {
			continue;
		}
		say("cs35l43: %s (%#x): device %#x, revision %#x\n", a->name, a->address, devid, revid);
		/*
		 * the amplifier's own core (Halo, at 0x2B80000) runs its ROM out of reset and says so in its mailbox
		 * (interrupt 1's bit 31, "virtual 2 mailbox written"); the driver acknowledges that and stops the core
		 * (cs35l43_probe, cs35l43_dsp_init -> cs_dsp_stop: the watchdog off, CORE_EN off, a soft reset of the core)
		 * before anything else. Left running, the amplifier never finished powering up (2026-10-31).
		 */
		{
			uint32_t core = 0, wdt = 0, after = 0;

			/* (written, not read back as reg_update does: the soft reset's bit clears itself) */
			reg_read(a, CS35L43_HALO_BASE + 0x41000, &core);
			reg_read(a, CS35L43_HALO_BASE + 0x47000, &wdt);
			reg_write(a, CS35L43_IRQ1_EINT_1, 1u << 31);
			reg_write(a, CS35L43_HALO_BASE + 0x47000, wdt & ~1u);
			reg_write(a, CS35L43_HALO_BASE + 0x41000, core & ~1u);
			reg_write(a, CS35L43_HALO_BASE + 0x10, 1);
			wait_ms(1);
			reg_read(a, CS35L43_HALO_BASE + 0x41000, &after);
			say("cs35l43: %s: its core stopped (control %#x -> %#x, watchdog %#x)\n", a->name, core, after, wdt);
		}
		/* the errata patch (cs35l43_errata_patch) */
		reg_write(a, CS35L43_TST_DAC_MSM_CONFIG, 0x11330000);
		reg_write(a, CS35L43_BST_RSVD_1, 0x50000802);
		/* the tree's: cirrus,bst-ipk-ma 4000 -> (4000 - 1600) / 50 + 0x10; cirrus,asp-sdout-hiz 3 */
		reg_update(a, CS35L43_BST_IPK_CTL, 0x7f, 0x40);
		/*
		 * No boost: the output stage from the battery as it is (BLOCK_ENABLES' BST_EN 1, bypass), the boost's
		 * control fixed rather than class H (VBST_CTL_2's BST_CTL_SEL 0). Android runs the boost with class H
		 * tracking, whose target the amplifier's DSP firmware works out; with no firmware the power-up never
		 * finished (VBST_CTL_2 read 1, 2026-10-31). Less loud at the most, and gentler on unprotected speakers.
		 */
		reg_update(a, CS35L43_VBST_CTL_2, 0x3, 0);
		/*
		 * (2026-12-11 vol1, owner: "too quiet on iOS") HyperOS read live (hos-speaker-1211, music/speakerphone/earpiece
		 * alike): BLOCK_ENABLES BST_EN 2 (the boost ON), VBST_CTL_1 0xaa (11 V), its loop 0x380C 3 / 0x3810 0x2424 /
		 * 0x3814 0x7500, the same gain (18 dB) and volume (0 dB) as ours. In bypass our peaks clip at the battery's
		 * ~3.8 V, about 9 dB under Android's. The 10-31 failure was class H (VBST_CTL_2 1, which needs the firmware);
		 * here the boost is FIXED (BST_CTL_SEL 0, the target from VBST_CTL_1). spk_boost=MV (2550..11000, default
		 * 11000 = HyperOS's top) or spk_boost=0: bypass, as before. The guard's limits were always reckoned from
		 * Android's (boosted) level, so they hold as they are.
		 */
		if (boost_mv != 0) {
			uint32_t code = (MIN(MAX(boost_mv, 2550u), 11000u) - 2550u) / 50u + 1u;

			reg_update(a, CS35L43_VBST_CTL_1, 0xff, code);
			reg_update(a, CS35L43_BST_SFT_RAMP, 0x3, 3);
			reg_write(a, CS35L43_BST_COEFF, 0x2424);
			reg_write(a, CS35L43_BST_SLOPE_LBST, 0x7500);
			reg_update(a, CS35L43_BLOCK_ENABLES, 0x3u << 4, 2u << 4);
		} else {
			reg_update(a, CS35L43_BLOCK_ENABLES, 0x3u << 4, 1u << 4);
		}
		reg_update(a, CS35L43_ASP_CONTROL3, 0x3, 0x3);
		/* the port: DSP_A (format 0), clocks not inverted, slots of 32 bits both ways; words of 24 bits */
		reg_update(a, CS35L43_ASP_CONTROL2, 0xFFFF0700u | 1u << 6 | 1u << 2, 32u << 24 | 32u << 16);
		reg_update(a, CS35L43_ASP_DATA_CONTROL5, 0x3f, 24);
		reg_update(a, CS35L43_ASP_FRAME_CONTROL5, 0x3f3f, a->slot | a->slot2 << 8);
		reg_update(a, CS35L43_DACPCM1_INPUT, 0x3f, CS35L43_INPUT_ASPRX1);
		reg_update(a, CS35L43_GLOBAL_SAMPLE_RATE, 0x1f, 0x03);
		/* the PLL from the bit clock (cs35l43_pll_config: open loop, frequency, reference off, source, closed, on) */
		reg_update(a, CS35L43_REFCLK_INPUT, 1u << 11, 1u << 11);
		reg_update(a, CS35L43_REFCLK_INPUT, 0x3fu << 5, 0x28u << 5);
		reg_update(a, CS35L43_REFCLK_INPUT, 1u << 4, 0);
		reg_update(a, CS35L43_REFCLK_INPUT, 0x7, 0);
		reg_update(a, CS35L43_REFCLK_INPUT, 1u << 11, 0);
		reg_update(a, CS35L43_REFCLK_INPUT, 1u << 4, 1u << 4);
		reg_write(a, CS35L43_FS_MON_0, 18 | 33u << 12);
		reg_update(a, CS35L43_AMP_GAIN, 0x1fu << 5, MIN(gain, 20u) << 5);
		/* the volume at its lowest, the soft ramp 4 ms */
		reg_update(a, CS35L43_AMP_CTRL, 0x7ffu << 3 | 7u, CS35L43_VOLUME_LOWEST << 3 | 4u);
		a->found = !fault;
		found += a->found;
		say("cs35l43: %s: %s, %s\n", a->name, a->found ? "SET UP (powered down, the DAC from slot RX1)" : "NOT SET UP",
		    boost_mv != 0 ? "boost ON (fixed)" : "boost bypassed (spk_boost=0)");
	}
	return found == 2;
}

/* volume: eighths of a dB, at most 0 (the DSP's samples as they are); only while the bit clock runs */
bool
hakios_cs35l43_start(int32_t volume)
{
	return hakios_cs35l43_start_only(volume, 3);
}

/*
 * (12-09 ims11, calls) the top amplifier's output to the earpiece (true; Android's "handset" path: "T Enable RCV Pin
 * Control" 0) or back to the top speaker (false); after hakios_cs35l43_prepare, which sets the speaker
 */
void
hakios_cs35l43_earpiece(bool earpiece)
{
	if (tlmm == 0) {
		return;
	}
	if (amp_is_sm8735()) {
		onyx_aw_output(earpiece);
		return;
	}
	wr(GPIO_IO(SPEAKER_SWITCH), earpiece ? 0 : 2);   /* (12-10 ims13: LOW = the earpiece, HIGH = the speaker; was swapped) */
	say("cs35l43: the top amplifier's output: %s\n", earpiece ? "THE EARPIECE" : "the top speaker");
}

/* (12-09 ims11) as hakios_cs35l43_start, only the amplifiers of mask (bit 0: T, the top one; bit 1: B) */
bool
hakios_cs35l43_start_only(int32_t volume, unsigned mask)
{
	if (amp_is_sm8735()) {
		uint32_t under = volume < 0 ? (uint32_t)-volume : 0;
		unsigned on = 0;

		for (unsigned i = 0; i < 2; i++) {
			if ((mask & 1u << i) && onyx_aw_found[i] && onyx_aw_start_one(i, MIN(under, AW_MUTE))) {
				on |= 1u << i;
			}
		}
		say("aw882xx: %s (asked for %u, on %u), %u.%03u dB under the profile's level\n", on == mask ? "ON" : on ? "ONE OF TWO ON" :
		    "NONE ON", mask, on, under / 8, under % 8 * 125);
		return on != 0;
	}
	uint32_t vol = (uint32_t)MIN(volume, 0) & 0x7ffu;

	for (unsigned i = 0; i < 2; i++) {
		struct amplifier *a = &amplifiers[i];
		uint32_t status = 0, eint = 0;

		if (!a->found || !(mask & 1u << i)) {
			continue;
		}
		test_key_write(a, 0x2084, 0x000F1AA0);
		reg_write(a, CS35L43_GLOBAL_ENABLES, 1);
		reg_update(a, CS35L43_ASP_ENABLES1, 1u << 16, 1u << 16);
		reg_update(a, CS35L43_BLOCK_ENABLES, 1, 1);
		reg_update(a, CS35L43_AMP_CTRL, 0x7ffu << 3, vol << 3);
		reg_read(a, CS35L43_IRQ1_STATUS, &status);
		reg_read(a, CS35L43_IRQ1_EINT_1, &eint);
		say("cs35l43: %s: ON at %d/8 dB; interrupt status %#x, latched %#x\n", a->name, (int)volume, status, eint);
	}
	wait_ms(20);
	hakios_cs35l43_report("20 ms after the start");
	return !fault;
}

/*
 * How each amplifier is: the latched interrupts (1: bit 17 power-up done, 16 power-down done, 27 amplifier error,
 * 26 temperature, 22/21/20 boost short / under-voltage / over-voltage; 2: bit 0 PLL locked, 3 PLL unlocked), the
 * live ones of 2, the power management's and the global status
 */
void
hakios_cs35l43_report(const char *when)
{
	if (amp_is_sm8735()) {
		for (unsigned i = 0; i < 2; i++) {
			uint16_t status = 0, interrupts = 0, control = 0, level_now = 0;

			if (onyx_aw_found[i] && onyx_aw_read16(onyx_aw[i].address, AW_SYSST, &status) &&
			    onyx_aw_read16(onyx_aw[i].address, AW_SYSINT, &interrupts) &&
			    onyx_aw_read16(onyx_aw[i].address, AW_SYSCTRL, &control) &&
			    onyx_aw_read16(onyx_aw[i].address, AW_VOLUME, &level_now)) {
				say("aw882xx: %s: the %s amplifier: status %#x (%s), interrupts %#x, control %#x, volume %#x\n", when,
				    onyx_aw[i].name, status, (status & AW_SYSST_LOOKED_AT) == AW_SYSST_RUNS ? "runs" : "NOT RUNNING", interrupts,
				    control, level_now);
			}
		}
		return;
	}
	for (unsigned i = 0; i < 2; i++) {
		struct amplifier *a = &amplifiers[i];
		uint32_t e1 = 0, e2 = 0, s2 = 0, pwr = 0, global = 0;

		if (!a->found) {
			continue;
		}
		reg_read(a, CS35L43_IRQ1_EINT_1, &e1);
		reg_read(a, CS35L43_IRQ1_EINT_1 + 4, &e2);
		reg_read(a, 0x10094, &s2);
		reg_read(a, 0x290C, &pwr);
		reg_read(a, 0x2028, &global);
		say("cs35l43: %s, %s: latched %#x (power-up %s%s), %#x (PLL %s%s), live %#x; power %#x, global %#x\n", a->name,
		    when, e1, e1 & (1u << 17) ? "DONE" : "not done", e1 & (0x1fu << 20 | 3u << 26) ? ", AN ERROR" : "", e2,
		    e2 & 1 ? "LOCKED" : "NOT LOCKED", e2 & 8 ? ", UNLOCKED since" : "", s2, pwr, global);
		if (option_dump) {
			static const struct { uint32_t reg; const char *name; } regs[] = {
				{ 0x2014, "GLOBAL_EN" }, { 0x2018, "BLOCK_EN" }, { 0x201C, "BLOCK_EN2" }, { 0x2034, "ERR_RLS" },
				{ 0x2C04, "REFCLK" }, { 0x2C0C, "FS" }, { 0x2D10, "FS_MON" }, { 0x3800, "VBST1" }, { 0x3804, "VBST2" },
				{ 0x4800, "ASP_EN" }, { 0x4808, "ASP_C2" }, { 0x4820, "ASP_F5" }, { 0x4840, "ASP_D5" },
				{ 0x4C00, "DACPCM1" }, { 0x6000, "AMP_CTRL" }, { 0x6C04, "AMP_GAIN" }, { 0x7400, "DAC_MSM" },
				{ 0x10010, "EINT1" }, { 0x10014, "EINT2" }, { 0x10018, "EINT3" }, { 0x1001C, "EINT4" },
				{ 0x10020, "EINT5" }, { 0x10090, "STS1" }, { 0x10094, "STS2" }, { 0x10098, "STS3" },
				{ 0x1009C, "STS4" }, { 0x100A0, "STS5" },
			};
			char line[400];
			int at = 0;

			for (unsigned r = 0; r < sizeof(regs) / sizeof(regs[0]); r++) {
				uint32_t v = 0;

				reg_read(a, regs[r].reg, &v);
				at += snprintf(line + at, sizeof(line) - (size_t)at, " %s=%x", regs[r].name, v);
				if (at > 300 || r + 1 == sizeof(regs) / sizeof(regs[0])) {
					say("cs35l43: %s:%s\n", a->name, line);
					at = 0;
				}
			}
		}
	}
}

/* while on: the volume, eighths of a dB, at most 0 (the soft ramp, 4 ms, takes it there) */
void
hakios_cs35l43_volume(int32_t volume)
{
	if (amp_is_sm8735()) {
		for (unsigned i = 0; i < 2; i++) {
			if (onyx_aw_on[i]) {
				(void)onyx_aw_fade(i, MIN(volume < 0 ? (uint32_t)-volume : 0, AW_MUTE));
			}
		}
		return;
	}
	uint32_t vol = (uint32_t)MAX(MIN(volume, 0), -(int32_t)(0x800u - CS35L43_VOLUME_LOWEST)) & 0x7ffu;

	for (unsigned i = 0; i < 2; i++) {
		if (amplifiers[i].found) {
			reg_update(&amplifiers[i], CS35L43_AMP_CTRL, 0x7ffu << 3, vol << 3);
		}
	}
}

static void
stop_one(struct amplifier *a)
{
	uint32_t eint = 0;
	bool done = false;

	reg_update(a, CS35L43_AMP_CTRL, 0x7ffu << 3, CS35L43_VOLUME_LOWEST << 3);
	wait_ms(5);
	reg_update(a, CS35L43_BLOCK_ENABLES, 1, 0);
	test_key_write(a, 0x2084, 0x000F1AA3);
	wait_ms(1);
	reg_write(a, CS35L43_GLOBAL_ENABLES, 0);
	reg_write(a, CS35L43_ASP_ENABLES1, 0);
	for (int n = 0; n < 100 && !done; n++) {
		done = reg_read(a, CS35L43_IRQ1_EINT_1, &eint) && (eint & CS35L43_MSM_PDN_DONE);
		wait_ms(1);
	}
	reg_write(a, CS35L43_IRQ1_EINT_1, CS35L43_MSM_PDN_DONE);
	say("cs35l43: %s: off (power-down %s)\n", a->name, done ? "done" : "NOT SEEN DONE");
}

void
hakios_cs35l43_stop(void)
{
	if (amp_is_sm8735()) {
		for (unsigned i = 0; i < 2; i++) {
			if (onyx_aw_found[i]) {
				(void)onyx_aw_stop_one(i);
			}
		}
		return;
	}
	for (unsigned i = 0; i < 2; i++) {
		if (amplifiers[i].found) {
			stop_one(&amplifiers[i]);
		}
	}
	hakios_cs35l43_quiesce();
}

/*
 * (2026-12-11, calls1c) the call's SPEAKERPHONE, from HyperOS read live in a voicemail call (work/ims-1205/
 * hos-speaker-1211, earpiece vs speaker): GPIO 174 HIGH (the top amplifier on the top speaker), the top amplifier's gain
 * 13 -> 18 dB, and the BOTTOM amplifier ON ("B AMP Enable Switch" On). (HyperOS also runs both amplifiers' own DSP --
 * speaker protection, "Delta Select" voice -- not loaded here, as for music.) Our voice graph's channel is the top's slot:
 * the bottom one takes the same slot while on speaker, its own (slot 1) again after. ear_gain: the earpiece's gain (dB).
 * Owner 12-11: GPIO alone = "the button works but the sound doesn't change".
 */
void hakios_cs35l43_speakerphone(bool on, int32_t volume, uint32_t ear_gain);
void
hakios_cs35l43_speakerphone(bool on, int32_t volume, uint32_t ear_gain)
{
	if (amp_is_sm8735()) {
		(void)ear_gain;
		hakios_cs35l43_earpiece(!on);
		(void)hakios_cs35l43_start_only(volume, on ? 3u : 1u);
		if (!on && onyx_aw_found[1]) {
			(void)onyx_aw_stop_one(1);      /* (12-22: it played on, beside the earpiece) */
		}
		return;
	}
	struct amplifier *t = &amplifiers[0], *b = &amplifiers[1];

	hakios_cs35l43_earpiece(!on);
	if (t->found) {
		reg_update(t, CS35L43_AMP_GAIN, 0x1fu << 5, (on ? 18u : MIN(ear_gain, 20u)) << 5);
	}
	if (!b->found) {
		say("cs35l43: speakerphone %s: no bottom amplifier\n", on ? "on" : "off");
		return;
	}
	if (on) {
		reg_update(b, CS35L43_ASP_FRAME_CONTROL5, 0x3f3f, t->slot | b->slot2 << 8);
		reg_update(b, CS35L43_AMP_GAIN, 0x1fu << 5, 18u << 5);
		(void)hakios_cs35l43_start_only(volume, 2);
	} else {
		stop_one(b);
		reg_update(b, CS35L43_ASP_FRAME_CONTROL5, 0x3f3f, b->slot | b->slot2 << 8);
		reg_update(b, CS35L43_AMP_GAIN, 0x1fu << 5, MIN(ear_gain, 20u) << 5);
	}
	say("cs35l43: speakerphone %s (top %u dB%s)\n", on ? "ON" : "off", on ? 18u : MIN(ear_gain, 20u),
	    on ? ", the bottom amplifier on the top's slot" : ", the bottom amplifier off");
}

/* at once, without I2C or sleeping (also on a panic's way out): both held in reset */
void
hakios_cs35l43_quiesce(void)
{
	if (tlmm == 0) {
		return;
	}
	if (amp_is_sm8735()) {
		onyx_aw_gpio_out(ONYX_AW_RST_L, false);
		onyx_aw_gpio_out(ONYX_AW_RST_R, false);
		onyx_aw_found[0] = onyx_aw_found[1] = onyx_aw_on[0] = onyx_aw_on[1] = false;
		return;
	}
	for (unsigned i = 0; i < 2; i++) {
		wr(GPIO_IO(amplifiers[i].reset), 0);
		amplifiers[i].found = false;
	}
}
