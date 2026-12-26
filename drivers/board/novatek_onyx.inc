/*
 * The POCO F7's (onyx, SM8735) touch screen: a Novatek NT38771 on QUPv3 wrapper 1 SE4's pins.
 *
 * SE4 is set up by the boot firmware for GPI (DMA) transfers only and its FIFO mode is closed, so
 * the four SPI lines are driven from the TLMM as GPIOs (mode 0, MSB first). GPIO78, the binding's
 * interrupt, is also the panel's TE (vsync) line: it is never touched here; the controller is polled.
 *
 * The NT38771 has no flash: from reset it waits in its boot ROM for the host to load its firmware
 * (fw/novatek_nt38771_o10u_fw_tm.bin, the vendor's image) into SRAM, as the stock nt38771_touch.ko
 * does (Boot_Update_Firmware): every section the image's header lists, with the ILM/DLM CRC banks set
 * first, then CRC check on and boot. Once running it fills a THP (touch host processing) frame at
 * 0x31500 -- an 18x39 grid of mutual-capacitance differences -- and, with the extended command
 * report_coordinate on, a Novatek point report at 0x31400. Touches come from the frames (peaks,
 * centroids, contacts kept by distance), or from the point report when frames are not valid.
 *
 * Addresses and the upload are those of the stock driver; the wire protocol is Novatek's SPI one:
 * a page select (0xff, addr >> 15, addr >> 7), then the address' low 7 bits, bit 7 set for a write;
 * a read clocks one dummy byte before the data.
 *
 * Boot-args: touchscreen=0 (off), touch_thp_thresh=N (a new finger's grid value, 130),
 * touch_poll_us=N (idle polling, 4000; twice that 3 s after the last touch), touch_bb_delay_us=N (SPI half-period padding, 0),
 * touch_dump=1 (the first contacts' raw values in the log), touch_lite=0 (every frame read whole, as before 2026-12-16).
 *
 * (2026-12-16) Every bit costs this processor some half a microsecond, a whole frame several milliseconds. So less is
 * read: see nvt_lite_frame(). The engine's FIFO times out; its GPI DMA is what the device tree gives the touch bus, and
 * touch_spi=1 tries it (novatek_gpi.inc; touch_spi_show=1: late, its steps on the screen).
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <sys/board/input.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
extern kern_return_t kernel_thread_start_priority(thread_continue_t continuation, void *parameter,
    integer_t priority, thread_t *new_thread);

extern void hakios_cnoc_raise(void);

#define NVT_TLMM_PHYS           0x0f100000UL
#define NVT_TLMM_SIZE           0x00100000UL
#define NVT_GPIO_CFG(n)         ((vm_offset_t)(n) * 0x1000u)
#define NVT_GPIO_IO(n)          ((vm_offset_t)(n) * 0x1000u + 4u)
/* TLMM config: [1:0] pull, [5:2] function, [8:6] drive, [9] output enable, [11] eGPIO present, [12] eGPIO ours */
#define NVT_CFG_PULL_UP         3u
#define NVT_CFG_DRIVE_6MA       (2u << 6)
#define NVT_CFG_OE              (1u << 9)
#define NVT_CFG_EGPIO_PRESENT   (1u << 11)
#define NVT_CFG_EGPIO_ENABLE    (1u << 12)

#define NVT_PIN_MISO            16u
#define NVT_PIN_MOSI            17u
#define NVT_PIN_CLK             18u
#define NVT_PIN_CS              19u

/* NT38771 (stock nt38771_touch.ko) */
#define NVT_EVENT_BUF           0x031400u       /* the point report */
#define NVT_HOST_CMD            0x031450u       /* EVENT_BUF | 0x50: commands to the firmware */
#define NVT_FW_CRC_STAT         0x031460u       /* 0xa0..0xaf: the firmware runs */
#define NVT_FW_INFO             0x031478u       /* EVENT_BUF | 0x78: version, ~version, ... */
#define NVT_THP_BUF             0x031500u       /* the THP frame */
#define NVT_CHIP_TRIM           0x03f004u       /* the boot ROM's chip ID */
#define NVT_SWRST_N8            0x03f0feu
#define NVT_BOOT_READY          0x03f102u
#define NVT_BLD_ILM_SADDR       0x03f7b4u
#define NVT_BLD_ILM_LEN         0x03f7b8u
#define NVT_BLD_ILM_CRC         0x03f7bcu
#define NVT_BLD_DLM_SADDR       0x03fb84u
#define NVT_BLD_DLM_LEN         0x03fb88u
#define NVT_BLD_DLM_CRC         0x03fb8cu
#define NVT_RST_BOOT            0x69u           /* to SWRST_N8: reset into the boot ROM */
#define NVT_SRAM_CHUNK          3072u
#define NVT_FW_NAME             "novatek_nt38771_o10u_fw_tm.bin"

#define NVT_THP_HDR             64u
#define NVT_THP_X               18u             /* across the screen */
#define NVT_THP_Y               39u             /* down it */
#define NVT_THP_BYTES           (NVT_THP_HDR + NVT_THP_X * NVT_THP_Y * 2u)
#define NVT_THP_SPIKE           12000           /* a grid value above this is a torn read */
#define NVT_THP_CHECK_WORDS     0x1fbu          /* a finger frame's checked length: 32-bit words from byte 20 */
#define NVT_THP_STYLUS_WORDS    0x509u          /* a stylus frame's (another layout: never used for fingers) */
#define NVT_THP_READ            (20u + 4u * NVT_THP_CHECK_WORDS)        /* 2048: all that the checksum covers */
#define NVT_THP_GRID_WORDS      ((NVT_THP_HDR + 2u * (NVT_THP_X * NVT_THP_Y + NVT_THP_X + NVT_THP_Y)) / 4u - 5u)
#define NVT_SUM_GIVE_UP         240u            /* bad checksums in a row before frames are taken unchecked, as before */
#define NVT_HW_BAD_RUN          16u             /* bad frames in a row through the engine before the GPIOs take over again */
#define NVT_TRACK_PCT           40              /* a finger already down is followed down to this share of the threshold */
#define NVT_FAINT_PCT           30              /* ...and anything left above this share keeps an unseen finger down a while */
#define NVT_LIFT_FRAMES         3u              /* frames unseen (something faint still there) before a finger is let go */
#define NVT_UNDER_FRAMES        20u             /* ...or at most so many while that faint signal is right under the finger */
#define NVT_VALLEY_PCT          40              /* two peaks without a dip below this share of the weaker are one finger */
#define NVT_REPORT_BYTES        66u             /* the command byte, then 65 of report */
#define NVT_MAX_TOUCHES         10u
#define NVT_PANEL_W             1280u           /* the point report's units */
#define NVT_PANEL_H             2772u
#define NVT_XFER_MAX            4096u

static vm_offset_t nvt_tlmm;
static uint32_t nvt_bb_delay_us;
static uint32_t nvt_dump;
static uint32_t nvt_cached_page = 0xffffffffu;
static uint8_t nvt_tx[NVT_XFER_MAX];
static uint8_t nvt_rx[NVT_XFER_MAX];

static inline uint32_t
nvt_rd(vm_offset_t offset)
{
	uint32_t v = *(volatile uint32_t *)(nvt_tlmm + offset);
	__builtin_arm_dsb(0xf);
	return v;
}

static inline void
nvt_wr(vm_offset_t offset, uint32_t v)
{
	*(volatile uint32_t *)(nvt_tlmm + offset) = v;
	__builtin_arm_dsb(0xf);
}

static inline uint32_t
nvt_le32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static inline void
nvt_sleep_us(uint32_t us)
{
	delay_for_interval(us, NSEC_PER_USEC);
}

/* ---- the SPI lines, as GPIOs ------------------------------------------------------------------- */

/* (touch_spi=1: the engine's transfers, novatek_gpi.inc) */
static bool nvt_hw;
static uint32_t nvt_hw_fails;
static bool ng_xfer(const uint8_t *tx, uint8_t *rx, uint32_t length);
static void nvt_hw_off(const char *why);

static void
nvt_pin(uint32_t pin, uint32_t pull, bool output)
{
	uint32_t cfg = (pull & 3u) | NVT_CFG_DRIVE_6MA | (output ? NVT_CFG_OE : 0u);

	/* a pad with an eGPIO is only the apps' to drive once claimed */
	if (nvt_rd(NVT_GPIO_CFG(pin)) & NVT_CFG_EGPIO_PRESENT) {
		cfg |= NVT_CFG_EGPIO_ENABLE;
	}
	nvt_wr(NVT_GPIO_CFG(pin), cfg);
}

static inline void
nvt_set(uint32_t pin, bool high)
{
	nvt_wr(NVT_GPIO_IO(pin), high ? 2u : 0u);
}

static void
nvt_spi_init(void)
{
	nvt_set(NVT_PIN_CS, true);
	nvt_pin(NVT_PIN_CS, 0, true);
	nvt_set(NVT_PIN_CLK, false);
	nvt_pin(NVT_PIN_CLK, 0, true);
	nvt_set(NVT_PIN_MOSI, false);
	nvt_pin(NVT_PIN_MOSI, 0, true);
	/* pulled up: a silent controller reads ff, not a floating 00 */
	nvt_pin(NVT_PIN_MISO, NVT_CFG_PULL_UP, false);
}

/* mode 0: MOSI set while the clock is low, MISO sampled while it is high; the MMIO round trips are the timing */
static void
nvt_xfer(const uint8_t *tx, uint8_t *rx, uint32_t length)
{
	volatile uint32_t *clk = (volatile uint32_t *)(nvt_tlmm + NVT_GPIO_IO(NVT_PIN_CLK));
	volatile uint32_t *miso = (volatile uint32_t *)(nvt_tlmm + NVT_GPIO_IO(NVT_PIN_MISO));
	volatile uint32_t *mosi = (volatile uint32_t *)(nvt_tlmm + NVT_GPIO_IO(NVT_PIN_MOSI));

	if (nvt_hw) {
		if (ng_xfer(tx, rx, length)) {
			return;
		}
		nvt_hw_fails++;
		nvt_hw_off(NULL);       /* (the pins are GPIOs again: this transfer goes the old way) */
	}
	nvt_set(NVT_PIN_CS, false);
	(void)nvt_rd(NVT_GPIO_IO(NVT_PIN_CS));
	if (nvt_bb_delay_us) {
		nvt_sleep_us(nvt_bb_delay_us);
	}
	for (uint32_t i = 0; i < length; i++) {
		uint32_t out = tx ? tx[i] : 0u, in = 0;

		for (int bit = 7; bit >= 0; bit--) {
			*mosi = (out >> bit & 1u) ? 2u : 0u;
			(void)*clk;
			if (nvt_bb_delay_us) {
				nvt_sleep_us(nvt_bb_delay_us);
			}
			*clk = 2u;
			(void)*clk;
			in = in << 1 | (*miso & 1u);
			*clk = 0u;
			if (nvt_bb_delay_us) {
				nvt_sleep_us(nvt_bb_delay_us);
			}
		}
		if (rx) {
			rx[i] = (uint8_t)in;
		}
	}
	*mosi = 0u;
	nvt_set(NVT_PIN_CS, true);
	(void)nvt_rd(NVT_GPIO_IO(NVT_PIN_CS));
	if (nvt_bb_delay_us) {
		nvt_sleep_us(2 * nvt_bb_delay_us);
	}
}

/* ---- Novatek's SPI protocol -------------------------------------------------------------------- */

static void
nvt_set_page(uint32_t address)
{
	uint32_t pkey = address >> 7;
	if (pkey == nvt_cached_page) {
		return;
	}
	uint8_t page[3] = { 0xff, (uint8_t)(address >> 15), (uint8_t)(address >> 7) };

	nvt_xfer(page, NULL, sizeof(page));
	nvt_cached_page = pkey;
}

#include "novatek_gpi.inc"

/*
 * Fast single-CS streaming THP read: asserts CS once, writes addr + skips 1 dummy byte,
 * reads the 16-byte header with 8x-unrolled register-pinned SPI, and immediately deasserts CS
 * if seq == last_seq (~40 us). On a new frame, streams the rest in the same CS transaction
 * (< 1 ms, preventing mid-frame tears across the 240 Hz scan).
 */
static bool
nvt_read_thp_fast(uint32_t address, uint8_t *out, uint32_t frame_bytes,
    bool have_seq, uint16_t last_seq, bool *same_seq_out)
{
	*same_seq_out = false;
	if (nvt_hw && nvt_read_thp_hw(address, out, frame_bytes, have_seq, last_seq, same_seq_out)) {
		return true;
	}
	if (nvt_bb_delay_us != 0 || frame_bytes < 16) {
		return false;
	}
	nvt_set_page(address);
	volatile uint32_t *clk = (volatile uint32_t *)(nvt_tlmm + NVT_GPIO_IO(NVT_PIN_CLK));
	volatile uint32_t *miso = (volatile uint32_t *)(nvt_tlmm + NVT_GPIO_IO(NVT_PIN_MISO));
	volatile uint32_t *mosi = (volatile uint32_t *)(nvt_tlmm + NVT_GPIO_IO(NVT_PIN_MOSI));
	uint8_t addr_byte = (uint8_t)(address & 0x7f);

	nvt_set(NVT_PIN_CS, false);
	(void)nvt_rd(NVT_GPIO_IO(NVT_PIN_CS));

	for (int bit = 7; bit >= 0; bit--) {
		*mosi = (addr_byte >> bit & 1u) ? 2u : 0u;
		(void)*clk;
		*clk = 2u;
		(void)*clk;
		(void)*miso;
		*clk = 0u;
	}
	*mosi = 0u;
	(void)*mosi;

	/* 1 dummy byte */
	for (int bit = 0; bit < 8; bit++) {
		*clk = 2u; (void)*miso; *clk = 0u;
	}

	out[0] = addr_byte;
	for (uint32_t i = 1; i <= 16; i++) {
		uint32_t b = 0;
		*clk = 2u; b  = (*miso & 1u) << 7; *clk = 0u;
		*clk = 2u; b |= (*miso & 1u) << 6; *clk = 0u;
		*clk = 2u; b |= (*miso & 1u) << 5; *clk = 0u;
		*clk = 2u; b |= (*miso & 1u) << 4; *clk = 0u;
		*clk = 2u; b |= (*miso & 1u) << 3; *clk = 0u;
		*clk = 2u; b |= (*miso & 1u) << 2; *clk = 0u;
		*clk = 2u; b |= (*miso & 1u) << 1; *clk = 0u;
		*clk = 2u; b |= (*miso & 1u);      *clk = 0u;
		out[i] = (uint8_t)b;
	}

	if (have_seq && out[1] == 0xa5 && out[2] == 0x5c) {
		uint16_t hdr_seq = (uint16_t)(out[3] | ((uint16_t)out[4] << 8));
		if (hdr_seq == last_seq) {
			nvt_set(NVT_PIN_CS, true);
			(void)nvt_rd(NVT_GPIO_IO(NVT_PIN_CS));
			*same_seq_out = true;
			return true;
		}
	}

	for (uint32_t i = 17; i <= frame_bytes; i++) {
		uint32_t b = 0;
		*clk = 2u; b  = (*miso & 1u) << 7; *clk = 0u;
		*clk = 2u; b |= (*miso & 1u) << 6; *clk = 0u;
		*clk = 2u; b |= (*miso & 1u) << 5; *clk = 0u;
		*clk = 2u; b |= (*miso & 1u) << 4; *clk = 0u;
		*clk = 2u; b |= (*miso & 1u) << 3; *clk = 0u;
		*clk = 2u; b |= (*miso & 1u) << 2; *clk = 0u;
		*clk = 2u; b |= (*miso & 1u) << 1; *clk = 0u;
		*clk = 2u; b |= (*miso & 1u);      *clk = 0u;
		out[i] = (uint8_t)b;
	}

	nvt_set(NVT_PIN_CS, true);
	(void)nvt_rd(NVT_GPIO_IO(NVT_PIN_CS));
	return true;
}

/* n bytes of one 128-byte page, as nvt_read_thp_fast() reads its own: the command, the dummy byte, then the data */
static void
nvt_read_page(uint32_t address, uint8_t *out, uint32_t n)
{
	volatile uint32_t *clk = (volatile uint32_t *)(nvt_tlmm + NVT_GPIO_IO(NVT_PIN_CLK));
	volatile uint32_t *miso = (volatile uint32_t *)(nvt_tlmm + NVT_GPIO_IO(NVT_PIN_MISO));
	volatile uint32_t *mosi = (volatile uint32_t *)(nvt_tlmm + NVT_GPIO_IO(NVT_PIN_MOSI));
	uint8_t addr_byte = (uint8_t)(address & 0x7f);

	nvt_set_page(address);
	if (nvt_hw && n + 2 <= NVT_XFER_MAX) {
		bzero(nvt_tx, n + 2);
		nvt_tx[0] = addr_byte;
		if (ng_xfer(nvt_tx, nvt_rx, n + 2)) {
			memcpy(out, nvt_rx + 2, n);
			return;
		}
		nvt_hw_fails++;
		nvt_hw_off(NULL);
	}
	nvt_set(NVT_PIN_CS, false);
	(void)nvt_rd(NVT_GPIO_IO(NVT_PIN_CS));
	for (int bit = 7; bit >= 0; bit--) {
		*mosi = (addr_byte >> bit & 1u) ? 2u : 0u;
		(void)*clk;
		*clk = 2u;
		(void)*clk;
		(void)*miso;
		*clk = 0u;
	}
	*mosi = 0u;
	(void)*mosi;
	for (int bit = 0; bit < 8; bit++) {
		*clk = 2u; (void)*miso; *clk = 0u;
	}
	for (uint32_t i = 0; i < n; i++) {
		uint32_t b = 0;

		for (int bit = 0; bit < 8; bit++) {
			*clk = 2u; b = b << 1 | (*miso & 1u); *clk = 0u;
		}
		out[i] = (uint8_t)b;
	}
	nvt_set(NVT_PIN_CS, true);
	(void)nvt_rd(NVT_GPIO_IO(NVT_PIN_CS));
}

/* (page by page: that a read begun inside a page goes on into the next is not known of this chip) */
static void
nvt_read_run(uint32_t address, uint8_t *out, uint32_t n)
{
	while (n > 0) {
		uint32_t here = 128u - (address & 0x7f);

		here = here < n ? here : n;
		nvt_read_page(address, out, here);
		address += here;
		out += here;
		n -= here;
	}
}

/* As the stock CTP_SPI_READ: data[0] is the command byte, data[1..length-1] what was read. */
static bool
nvt_read(uint32_t address, uint8_t *data, uint32_t length)
{
	if (length < 2 || length + 1 > NVT_XFER_MAX) {
		return false;
	}
	nvt_set_page(address);
	nvt_tx[0] = (uint8_t)(address & 0x7f);
	memset(nvt_tx + 1, 0, length);
	nvt_xfer(nvt_tx, nvt_rx, length + 1);   /* the command, the dummy byte, then the data */
	data[0] = nvt_tx[0];
	memcpy(data + 1, nvt_rx + 2, length - 1);
	return true;
}

static bool
nvt_write(uint32_t address, const uint8_t *data, uint32_t length)
{
	if (length == 0 || length + 1 > NVT_XFER_MAX) {
		return false;
	}
	nvt_set_page(address);
	nvt_tx[0] = (uint8_t)(address & 0x7f) | 0x80;
	memcpy(nvt_tx + 1, data, length);
	nvt_xfer(nvt_tx, NULL, length + 1);
	return true;
}

static bool
nvt_write_byte(uint32_t address, uint8_t value)
{
	return nvt_write(address, &value, 1);
}

/* nvt_set_extend_custom_cmd(): the firmware clears the command byte when it has taken it */
static bool
nvt_extend_cmd(uint8_t cmd, uint16_t value)
{
	uint8_t payload[5] = { 0xbf, cmd, (uint8_t)value, (uint8_t)(value >> 8), 0 };
	uint8_t status[2] = { 0 };

	nvt_write(NVT_HOST_CMD, payload, sizeof(payload));
	for (int i = 0; i < 10; i++) {
		nvt_sleep_us(10000);
		nvt_read(NVT_HOST_CMD, status, sizeof(status));
		if (status[1] == 0) {
			return true;
		}
	}
	return false;
}

/* ---- the firmware ---------------------------------------------------------------------------- */

/* Reset into the boot ROM and check it is an NT38771 ("q"/"r", 0x87, 0x03 in the trim bytes). */
static bool
nvt_boot_rom(void)
{
	static const uint8_t zeros[6] = { 0 };
	uint8_t trim[8] = { 0 };

	nvt_write_byte(NVT_SWRST_N8, NVT_RST_BOOT);
	nvt_sleep_us(10000);
	for (int attempt = 0; attempt < 5; attempt++) {
		nvt_write(NVT_CHIP_TRIM, zeros, sizeof(zeros));
		nvt_read(NVT_CHIP_TRIM, trim, 7);
		if ((trim[4] == 'r' || trim[4] == 'q') && trim[5] == 0x87 && trim[6] == 0x03) {
			hakios_say("novatek: NT38771 in its boot ROM (trim %02x %02x %02x %02x %02x %02x)\n",
			    trim[1], trim[2], trim[3], trim[4], trim[5], trim[6]);
			return true;
		}
		nvt_sleep_us(10000);
	}
	hakios_say("novatek: no NT38771 boot ROM (trim %02x %02x %02x %02x %02x %02x)\n",
	    trim[1], trim[2], trim[3], trim[4], trim[5], trim[6]);
	return false;
}

struct nvt_section {
	uint32_t bin, sram, size, crc;  /* size: bytes - 1, as the header has it */
};

static void
nvt_crc_bank(uint32_t saddr_reg, uint32_t len_reg, uint32_t crc_reg, const struct nvt_section *s)
{
	uint8_t a[3] = { (uint8_t)s->sram, (uint8_t)(s->sram >> 8), (uint8_t)(s->sram >> 16) };
	uint8_t l[3] = { (uint8_t)s->size, (uint8_t)(s->size >> 8), (uint8_t)(s->size >> 16) };
	uint8_t c[4] = { (uint8_t)s->crc, (uint8_t)(s->crc >> 8), (uint8_t)(s->crc >> 16), (uint8_t)(s->crc >> 24) };

	nvt_write(saddr_reg, a, sizeof(a));
	nvt_write(len_reg, l, sizeof(l));
	nvt_write(crc_reg, c, sizeof(c));
}

/* Boot_Update_Firmware(): the image's sections into SRAM, then boot it */
static bool
nvt_load_firmware(const uint8_t *fw, uint64_t size)
{
	struct nvt_section sec[32];
	uint64_t end = 0;
	uint32_t data_at, boundary, info, overlays, count;
	uint8_t stat[2] = { 0 };

	/* the image ends at the 4 KiB block whose last bytes are "NVT" or "MOD" */
	for (uint64_t b = size >> 12; b > 1; b--) {
		if (memcmp(fw + (b << 12) - 3, "NVT", 3) == 0 || memcmp(fw + (b << 12) - 3, "MOD", 3) == 0) {
			end = b << 12;
			break;
		}
	}
	if (end == 0 || (uint8_t)(fw[end - 0x1000] + fw[end - 0xfff]) != 0xff) {
		hakios_say("novatek: fw/%s is not an NT38771 image\n", NVT_FW_NAME);
		return false;
	}
	data_at = nvt_le32(fw);
	boundary = data_at;
	for (uint32_t off = 0x40; off < data_at && off + 4 <= size; off += 0x10) {
		if (nvt_le32(fw + off - 0xc) != 0 && nvt_le32(fw + off - 8) == 0) {
			boundary = off;
			break;
		}
	}
	info = boundary < 0x31 ? 0 : ((boundary - 0x31) >> 4) + 1;
	if (fw[0x20] >> 1 & 1) {
		info++;
	}
	overlays = (fw[0x28] & 0x10) ? (fw[0x28] & 0x0f) : 0;
	count = info + 2 + overlays;
	if (count > 32) {
		hakios_say("novatek: fw/%s lists %u sections\n", NVT_FW_NAME, count);
		return false;
	}
	for (uint32_t u = 0; u < count; u++) {
		uint32_t off;

		if (u == 0) {           /* ILM */
			sec[u] = (struct nvt_section){ nvt_le32(fw), nvt_le32(fw + 4), nvt_le32(fw + 8), nvt_le32(fw + 0x18) };
			continue;
		}
		if (u == 1) {           /* DLM */
			sec[u] = (struct nvt_section){ nvt_le32(fw + 0xc), nvt_le32(fw + 0x10), nvt_le32(fw + 0x14),
				                       nvt_le32(fw + 0x1c) };
			continue;
		}
		off = u < info + 2 ? 0x30 + (u - 2) * 0x10 : data_at + (u - 2 - info) * 0x10;
		if ((uint64_t)off + 16 > size) {
			return false;
		}
		sec[u] = (struct nvt_section){ nvt_le32(fw + off + 8), nvt_le32(fw + off), nvt_le32(fw + off + 4),
			                       nvt_le32(fw + off + 12) };
		if (sec[u].size != 0 && (uint64_t)sec[u].bin + sec[u].size + 1 > size) {
			hakios_say("novatek: fw/%s section %u is past its end\n", NVT_FW_NAME, u);
			return false;
		}
	}
	nvt_crc_bank(NVT_BLD_ILM_SADDR, NVT_BLD_ILM_LEN, NVT_BLD_ILM_CRC, &sec[0]);
	nvt_crc_bank(NVT_BLD_DLM_SADDR, NVT_BLD_DLM_LEN, NVT_BLD_DLM_CRC, &sec[1]);
	for (uint32_t u = 0; u < count; u++) {
		uint32_t total = sec[u].size + 1;

		if (sec[u].size == 0) {
			continue;
		}
		for (uint32_t off = 0; off < total; off += NVT_SRAM_CHUNK) {
			uint32_t chunk = total - off < NVT_SRAM_CHUNK ? total - off : NVT_SRAM_CHUNK;

			nvt_write(sec[u].sram + off, fw + sec[u].bin + off, chunk);
		}
	}
	/* nvt_fw_crc_enable(), nvt_boot_ready(), nvt_check_fw_reset_state(0xa0) */
	nvt_write_byte(NVT_FW_CRC_STAT, 0x00);
	nvt_write_byte(NVT_HOST_CMD, 0xae);
	nvt_write_byte(NVT_BOOT_READY, 0x01);
	for (int i = 0; i < 40; i++) {
		nvt_sleep_us(10000);
		nvt_read(NVT_FW_CRC_STAT, stat, sizeof(stat));
		if (stat[1] >= 0xa0 && stat[1] <= 0xaf) {
			hakios_say("novatek: firmware runs (%u sections, state %#x)\n", count, stat[1]);
			return true;
		}
	}
	hakios_say("novatek: firmware did not start (state %#x)\n", stat[1]);
	return false;
}

static bool
nvt_fw_alive(void)
{
	uint8_t info[8] = { 0 };

	nvt_read(NVT_FW_INFO, info, sizeof(info));
	return (uint8_t)(info[1] + info[2]) == 0xff && info[1] != 0 && info[1] != 0xff;
}

/* ---- touches ---------------------------------------------------------------------------------- */

static struct {
	bool down, seen;
	uint8_t miss;
	uint32_t x, y, fx, fy;
} nvt_contact[NVT_MAX_TOUCHES];
static uint32_t nvt_thp_ok, nvt_thp_bad, nvt_points;
static uint32_t nvt_read_us, nvt_read_max_us;   /* a whole frame's read: running mean, and the longest */

static inline int16_t
nvt_cell(const uint8_t *grid, uint32_t x, uint32_t y)
{
	uint32_t off = 2u * (x * NVT_THP_Y + y);       /* column-major: 39 values per column */

	return (int16_t)(grid[off] | grid[off + 1] << 8);
}

static void
nvt_post(uint32_t type, uint32_t id, uint32_t x, uint32_t y)
{
	if (nvt_dump && nvt_points < 24) {
		hakios_say("novatek: %s %u at %u,%u\n", type == HAKIOS_TOUCH_DOWN ? "down" :
		    type == HAKIOS_TOUCH_UP ? "up" : "move", id, x, y);
	}
	nvt_points++;
	hakios_touch_post(type, id, x, y);
}

/*
 * A finger down and not seen in this frame is let go once it has been missed `frames` frames in a row. (12-18) A held
 * finger whose signal dipped for two frames was let go and pressed again at once: iOS took that for a tap -- the
 * flicker and the stray presses while holding. Now NVT_LIFT_FRAMES while something faint is still on the glass.
 */
static void
nvt_release_missing(uint32_t frames)
{
	for (uint32_t id = 0; id < NVT_MAX_TOUCHES; id++) {
		if (!nvt_contact[id].down || nvt_contact[id].seen) {
			continue;
		}
		if (nvt_contact[id].miss < 255) {
			nvt_contact[id].miss++;
		}
		if (nvt_contact[id].miss < frames) {
			continue;
		}
		nvt_contact[id].down = false;
		nvt_contact[id].miss = 0;
		nvt_post(HAKIOS_TOUCH_UP, id, nvt_contact[id].x, nvt_contact[id].y);
	}
}

/*
 * ---- each cell its own zero and its own noise (12-18, boot-arg touch_cell, 1 by default; 0: one threshold for all, as before)
 * The user: in the top half of the screen and along its edges a tap "sometimes counts, sometimes doesn't". One threshold
 * (touch_thp_thresh, 130) was asked of every cell, whatever that cell reads with nothing on it and however much it
 * wanders; and an edge cell has half a finger at most. As the touch that worked on this phone (annibale's
 * onyx_sensor_process_multi_timed): NVT_CAL_FRAMES untouched frames give each cell its zero and its spread (highest less
 * lowest), and a new finger needs spread * 4 + 64 above that zero -- never more than the one threshold of before, and a
 * quarter less on the outermost cells. Afterwards the zero and spread follow slowly, only from whole frames that nothing
 * touches. A finger weaker than the old threshold must be there in two frames running (the second never more than 2 cells
 * from the first): more taps, no more ghosts.
 */
#define NVT_CELLS               (NVT_THP_X * NVT_THP_Y)
#define NVT_CAL_FRAMES          32u
#define NVT_ZERO_MOST           80              /* a cell's zero beyond this either way: something lies on it, not a zero */
#define NVT_SPREAD_MOST         32              /* in a new finger's threshold (as annibale's node_noise_clamped) */
#define NVT_SPREAD_KEEP         128             /* ...as kept: a held finger must stand out of a noisier cell's spread */
#define NVT_FOLLOW_PX           400             /* a finger down follows no peak farther than this from it, in a frame */
#define NVT_EDGE_PCT            75

static uint32_t nvt_percell = 1;

/*
 * Where on the screen (0..65535) a place on the grid is, and back (2026-12-22, boot-arg touch_map, 1 by default). The 18 x 39
 * cells are square on 1280 x 2772 (71.1 pixels each way), so cell c's centre is at (c + 1/2) / N. Before (0): cells 0.25 to
 * N - 1.25 were drawn out over the whole screen for swipes from the edge to begin at 0, which put a touch up to 50 pixels
 * too far out: on the keyboard W, E, O and P were 20 to 50 off sideways, and each row 25 to 45 too low, of keys about
 * 128 x 160. Only the outermost cell needs drawing out: a finger at the very edge reads as its centre.
 */
static uint32_t nvt_map = 1;

static uint32_t
nvt_pos_of(int64_t wc, int64_t w, int64_t n)    /* the place wc / w, in cells */
{
	int64_t v;

	if (nvt_map == 0) {
		v = ((4 * wc - w) * 65535) / ((4 * n - 6) * w);
	} else if (wc < w) {
		v = wc * 3 * 65535 / (2 * n * w);
	} else if (wc > (n - 2) * w) {
		v = 65535 - ((n - 1) * w - wc) * 3 * 65535 / (2 * n * w);
	} else {
		v = (2 * wc + w) * 65535 / (2 * n * w);
	}
	return v < 0 ? 0 : v > 65535 ? 65535u : (uint32_t)v;
}

static uint32_t
nvt_cell_of(uint32_t v, uint32_t n)             /* the nearest cell */
{
	uint32_t c;

	if (nvt_map == 0) {
		return (uint32_t)(((uint64_t)v * (4 * n - 6) / 65535 + 1 + 2) / 4);
	}
	if ((uint64_t)v * 4 * n < 3 * 65535ull) {
		return 0;
	}
	if ((uint64_t)(65535 - v) * 4 * n < 3 * 65535ull) {
		return n - 1;
	}
	c = (uint32_t)((uint64_t)v * n / 65535);
	return c < 1 ? 1 : c > n - 2 ? n - 2 : c;
}
static bool nvt_sum_off;                       /* (the frames' checksum, below) */
static uint32_t nvt_sum_ok, nvt_sum_bad, nvt_sum_bad_run;
static uint32_t nvt_cal;
static int32_t nvt_zero16[NVT_CELLS];           /* sixteenths */
static int32_t nvt_spread16[NVT_CELLS];
static int16_t nvt_cal_lo[NVT_CELLS], nvt_cal_hi[NVT_CELLS];
static uint8_t nvt_rel[NVT_CELLS * 2];          /* the frame less each cell's zero, laid out as the frame's grid */
static uint8_t nvt_weak_x[NVT_MAX_TOUCHES], nvt_weak_y[NVT_MAX_TOUCHES], nvt_nweak;

/* for the numbers on the screen: per zone (top, middle, bottom third; the outermost cells) */
enum { NVT_ZONE_TOP, NVT_ZONE_MID, NVT_ZONE_LOW, NVT_ZONE_EDGE, NVT_ZONES };
static uint32_t nvt_zone_downs[NVT_ZONES], nvt_zone_peak[NVT_ZONES], nvt_zone_faint[NVT_ZONES];

static inline bool
nvt_edge_cell(uint32_t x, uint32_t y)
{
	return x == 0 || y == 0 || x == NVT_THP_X - 1 || y == NVT_THP_Y - 1;
}

static inline uint32_t
nvt_zone(uint32_t x, uint32_t y)
{
	return nvt_edge_cell(x, y) ? NVT_ZONE_EDGE : y < NVT_THP_Y / 3 ? NVT_ZONE_TOP : y < 2 * NVT_THP_Y / 3 ? NVT_ZONE_MID : NVT_ZONE_LOW;
}

/* the cell's zero, to the nearest whole (0 until learnt) */
static inline int32_t
nvt_zero(uint32_t x, uint32_t y)
{
	int32_t z = nvt_zero16[x * NVT_THP_Y + y];

	return nvt_cal < NVT_CAL_FRAMES ? 0 : (z >= 0 ? z + 8 : z - 8) / 16;
}

/* what a new finger needs on this cell */
static int32_t
nvt_cell_thresh(uint32_t x, uint32_t y, int32_t thresh)
{
	int32_t t = thresh;

	if (nvt_percell && nvt_cal >= NVT_CAL_FRAMES) {
		int32_t s = nvt_spread16[x * NVT_THP_Y + y] / 16;

		t = (s > NVT_SPREAD_MOST ? NVT_SPREAD_MOST : s) * 4 + 64;
		t = t < thresh ? t : thresh;
		if (nvt_edge_cell(x, y)) {
			t = t * NVT_EDGE_PCT / 100;
		}
		/* (never within a noisy cell's own reach: see nvt_cell_hold) */
		s = s * 3 / 4 + 16;
		t = t > s + 16 ? t : s + 16;
	}
	return t;
}

/*
 * (12-18) what keeps a finger down on this cell: the tracking level, or more on a noisy cell -- there a lifted finger was
 * held by the noise's own peaks, and the next tap was taken for its move (the harness's noisy top strip).
 */
static int32_t
nvt_cell_hold(uint32_t x, uint32_t y, int32_t hold, int32_t thresh)
{
	int32_t s;

	if (!nvt_percell || nvt_cal < NVT_CAL_FRAMES) {
		return hold;
	}
	s = nvt_spread16[x * NVT_THP_Y + y] / 16 * 3 / 4 + 16;
	s = s < thresh * 3 / 4 ? s : thresh * 3 / 4;
	return s > hold ? s : hold;
}

/* the grid less each cell's zero (columns lo..hi; the others 0); a torn value stays as it was, to be passed over */
static const uint8_t *
nvt_relative(const uint8_t *raw, uint32_t lo, uint32_t hi)
{
	for (uint32_t x = 0; x < NVT_THP_X; x++) {
		for (uint32_t y = 0; y < NVT_THP_Y; y++) {
			uint32_t off = 2u * (x * NVT_THP_Y + y);
			int32_t v = nvt_cell(raw, x, y), d;

			if (x < lo || x > hi) {
				d = 0;
			} else if (v > NVT_THP_SPIKE) {
				d = v;
			} else {
				d = v - nvt_zero(x, y);
				d = d > NVT_THP_SPIKE ? NVT_THP_SPIKE : d < -32768 ? -32768 : d;
			}
			nvt_rel[off] = (uint8_t)d;
			nvt_rel[off + 1] = (uint8_t)((uint16_t)d >> 8);
		}
	}
	return nvt_rel;
}

/* a whole frame that nothing touches (raw: as read): the zeros and spreads learnt, or followed */
static void
nvt_learn(const uint8_t *raw)
{
	for (uint32_t x = 0; x < NVT_THP_X; x++) {
		for (uint32_t y = 0; y < NVT_THP_Y; y++) {
			uint32_t i = x * NVT_THP_Y + y;
			int32_t v = nvt_cell(raw, x, y);

			if (v > NVT_THP_SPIKE || v < -NVT_THP_SPIKE) {
				return;         /* (a torn frame teaches nothing) */
			}
			if (nvt_cal < NVT_CAL_FRAMES) {
				if (nvt_cal == 0 || v < nvt_cal_lo[i]) {
					nvt_cal_lo[i] = (int16_t)v;
				}
				if (nvt_cal == 0 || v > nvt_cal_hi[i]) {
					nvt_cal_hi[i] = (int16_t)v;
				}
			}
		}
	}
	for (uint32_t x = 0; x < NVT_THP_X; x++) {
		for (uint32_t y = 0; y < NVT_THP_Y; y++) {
			uint32_t i = x * NVT_THP_Y + y;
			int32_t v16 = 16 * nvt_cell(raw, x, y), e;

			if (nvt_cal < NVT_CAL_FRAMES) {
				nvt_zero16[i] += v16 / (int32_t)NVT_CAL_FRAMES;
				continue;
			}
			/* (both ways alike: a faster way down drew a noisy cell's zero below its mean -- noise taken for fingers) */
			nvt_zero16[i] += (v16 - nvt_zero16[i]) / 128;
			e = v16 - nvt_zero16[i];
			e = 2 * (e < 0 ? -e : e);
			nvt_spread16[i] += e > nvt_spread16[i] ? (e - nvt_spread16[i]) / 16 : -((nvt_spread16[i] - e) / 512);
			nvt_spread16[i] = nvt_spread16[i] > 16 * NVT_SPREAD_KEEP ? 16 * NVT_SPREAD_KEEP : nvt_spread16[i];
			nvt_zero16[i] = nvt_zero16[i] > 16 * NVT_ZERO_MOST ? 16 * NVT_ZERO_MOST :
			    nvt_zero16[i] < -16 * NVT_ZERO_MOST ? -16 * NVT_ZERO_MOST : nvt_zero16[i];
		}
	}
	if (nvt_cal < NVT_CAL_FRAMES && ++nvt_cal == NVT_CAL_FRAMES) {
		int32_t zmin = 0x7fffffff, zmax = -0x7fffffff, smax = 0, ssum = 0;

		for (uint32_t i = 0; i < NVT_CELLS; i++) {
			int32_t s = nvt_cal_hi[i] - nvt_cal_lo[i];

			nvt_zero16[i] = nvt_zero16[i] > 16 * NVT_ZERO_MOST ? 16 * NVT_ZERO_MOST :
			    nvt_zero16[i] < -16 * NVT_ZERO_MOST ? -16 * NVT_ZERO_MOST : nvt_zero16[i];
			nvt_spread16[i] = 16 * (s > NVT_SPREAD_KEEP ? NVT_SPREAD_KEEP : s < 0 ? 0 : s);
			zmin = nvt_zero16[i] < zmin ? nvt_zero16[i] : zmin;
			zmax = nvt_zero16[i] > zmax ? nvt_zero16[i] : zmax;
			smax = s > smax ? s : smax;
			ssum += s;
		}
		hakios_say("novatek: each cell's zero learnt from %u frames: zeros %d..%d, spread up to %d (mean %d)%s\n",
		    NVT_CAL_FRAMES, zmin / 16, zmax / 16, smax, ssum / (int32_t)NVT_CELLS, nvt_percell ? "" : " (not used: touch_cell=0)");
	}
}

/* (12-18) the numbers on the screen (fb_numbers=1): per zone the presses, their mean peak, and faint fingers never pressed */
static void
nvt_say_zones(void)
{
	static const char name[NVT_ZONES] = { 'T', 'M', 'B', 'E' };
	char text[80];
	int at = 0;
	int32_t s[NVT_ZONES] = { 0 };
	uint32_t n[NVT_ZONES] = { 0 };

	for (uint32_t z = 0; z < NVT_ZONES; z++) {
		at += snprintf(text + at, sizeof(text) - (size_t)at, "%s%c%u/%u/%u", z ? " " : "", name[z], nvt_zone_downs[z],
		    nvt_zone_downs[z] ? nvt_zone_peak[z] / nvt_zone_downs[z] : 0, nvt_zone_faint[z]);
	}
	if (nvt_spi_want && !nvt_hw) {
		/* (in the zones' place on the screen; nothing while the steps are being shown there) */
		if (nvt_hw_fails != 0 || ng_gave_up) {
			hakios_say("novatek: dma: off: %s\n", nvt_hw_why);
		}
	} else {
		hakios_say("novatek: zones: %s\n", text);
	}
	for (uint32_t x = 0; x < NVT_THP_X && nvt_cal >= NVT_CAL_FRAMES; x++) {
		for (uint32_t y = 0; y < NVT_THP_Y; y++) {
			s[nvt_zone(x, y)] += nvt_spread16[x * NVT_THP_Y + y] / 16;
			n[nvt_zone(x, y)]++;
		}
	}
	char bus[16];

	if (nvt_hw) {
		snprintf(bus, sizeof(bus), "hw%u ", nvt_hw_us);
	} else {
		if (nvt_spi_want) {
			snprintf(bus, sizeof(bus), "sw!s%u ", ng_stage_done);
		} else {
			bus[0] = 0;
		}
	}
	hakios_say("novatek: cells: %s%s spread T%d M%d B%d E%d sum %u/%u%s\n", bus, nvt_cal >= NVT_CAL_FRAMES ? "zeroed" : "LEARNING",
	    n[0] ? s[0] / (int32_t)n[0] : 0, n[1] ? s[1] / (int32_t)n[1] : 0, n[2] ? s[2] / (int32_t)n[2] : 0,
	    n[3] ? s[3] / (int32_t)n[3] : 0, nvt_sum_ok, nvt_sum_bad, nvt_percell ? "" : " OFF");
}

/*
 * A THP frame: 0xa5 0x5c, the sequence number, a check and its complement at 4 and 12, the checked length 0x01fb
 * (0x0509: a stylus frame, refused) and its complement at 8 and 16; then the grid at 64. A whole frame's data must
 * pass its checksum (nvt_thp_checked).
 */
static bool nvt_lite_would_see(const uint8_t *grid, uint32_t x, uint32_t y);
static uint32_t nvt_lite_blind, nvt_downs;      /* new fingers the short look would not have seen, of how many */

enum nvt_frame_result { NVT_FRAME_BAD, NVT_FRAME_DONE, NVT_FRAME_READ_ALL };

/*
 * (12-18) A whole frame is used only when its data is what the controller wrote: before, only the header's checksum was
 * compared with its complement and the data never checked, so a mis-read bit could make a finger that was not there.
 * The checks of the touch that worked on this phone (hakios-onyx V28: 9249 of 9249 frames passed; annibale's
 * onyx_sensor_packet): the additive one of the stock HAL (the 16-bit sum of the 2 * 0x1fb halfwords from byte 20, negated,
 * is the check at 4), else Novatek's CRC32 (polynomial 0xe89061db, from 0, each little-endian word most significant byte
 * first) over the same words or over the grid's, against the word at 4. Should none ever pass (another firmware),
 * NVT_SUM_GIVE_UP bad ones in a row turn the check off, said once, and frames are taken as before.
 */
static uint32_t nvt_crc_table[256];

static uint32_t
nvt_crc32_words(const uint8_t *p, uint32_t words)
{
	uint32_t crc = 0;

	if (nvt_crc_table[1] == 0) {
		for (uint32_t i = 0; i < 256; i++) {
			uint32_t c = i << 24;

			for (int b = 0; b < 8; b++) {
				c = (c & 0x80000000u) ? (c << 1) ^ 0xe89061dbu : c << 1;
			}
			nvt_crc_table[i] = c;
		}
	}
	for (uint32_t i = 0; i < words; i++) {
		const uint8_t *w = p + 4 * i;

		crc = (crc << 8) ^ nvt_crc_table[((crc >> 24) ^ w[3]) & 0xff];
		crc = (crc << 8) ^ nvt_crc_table[((crc >> 24) ^ w[2]) & 0xff];
		crc = (crc << 8) ^ nvt_crc_table[((crc >> 24) ^ w[1]) & 0xff];
		crc = (crc << 8) ^ nvt_crc_table[((crc >> 24) ^ w[0]) & 0xff];
	}
	return crc;
}

/* f: a whole finger frame of NVT_THP_READ bytes, its header already found good */
static bool
nvt_thp_checked(const uint8_t *f)
{
	uint32_t sum = 0, format;

	if (nvt_sum_off) {
		return true;
	}
	for (uint32_t i = 0; i < 2 * NVT_THP_CHECK_WORDS; i++) {
		sum += (uint32_t)f[20 + 2 * i] | (uint32_t)f[21 + 2 * i] << 8;
	}
	if ((uint16_t)(0u - sum) == (uint16_t)(f[4] | f[5] << 8)) {
		format = 1;
	} else if (nvt_crc32_words(f + 20, NVT_THP_CHECK_WORDS) == nvt_le32(f + 4)) {
		format = 2;
	} else if (nvt_crc32_words(f + 20, NVT_THP_GRID_WORDS) == nvt_le32(f + 4)) {
		format = 3;
	} else {
		nvt_sum_bad++;
		if (nvt_hw && nvt_sum_bad_run + 1 >= NVT_HW_BAD_RUN) {
			nvt_sum_bad_run = 0;
			nvt_hw_fails++;
			nvt_hw_off("bad frames");       /* (the bus is doubted before the checksum is) */
			return false;
		}
		if (++nvt_sum_bad_run >= NVT_SUM_GIVE_UP) {
			nvt_sum_off = true;
			hakios_say("novatek: %u frames in a row with a bad checksum (%u good before): frames are taken UNCHECKED from now on\n",
			    nvt_sum_bad_run, nvt_sum_ok);
			return true;
		}
		return false;
	}
	if (nvt_sum_ok++ == 0) {
		hakios_say("novatek: the frames' checksum holds (format %u): only checked frames are used\n", format);
	}
	nvt_sum_bad_run = 0;
	return true;
}

/* between two peaks of the grid, the lowest cell on the straight line (the ends excluded) */
static int32_t
nvt_valley(const uint8_t *grid, int x0, int y0, int x1, int y1)
{
	int dx = x1 - x0, dy = y1 - y0;
	int steps = (dx < 0 ? -dx : dx) > (dy < 0 ? -dy : dy) ? (dx < 0 ? -dx : dx) : (dy < 0 ? -dy : dy);
	int32_t low = 0x7fffffff;

	for (int s = 1; s < steps; s++) {
		/* (rounded to the nearest cell: + steps/2, on positive numbers) */
		int x = (x0 * steps + dx * s + steps * 64 + steps / 2) / steps - 64;
		int y = (y0 * steps + dy * s + steps * 64 + steps / 2) / steps - 64;
		int16_t v = nvt_cell(grid, (uint32_t)x, (uint32_t)y);

		low = v < low ? v : low;
	}
	return low;
}

/*
 * ---- which finger is which (2026-12-22, boot-arg touch_track, 1 by default; 0: as before) ----------------------------------
 * The user, with the DMA reads: a hold sometimes stays down after the finger is gone, and fast typing presses wrong places.
 * Both came of the rules in nvt_thp_frame, whichever way the frame is read (tools/ios-hyper/tests/novatek-track-test.c):
 * - A finger was held by anything over one low level near it, however strong it had been itself; and while it was down the
 *   cells' zeros did not follow, so what it left on the glass held it for good. Now a finger that falls under
 *   NVT_KEEP_PCT of its own late strength for NVT_GONE_FRAMES frames is gone. What is left there (a ghost) is no new finger
 *   until it grows well over what it was, and does not stop the zeros.
 * - A finger followed any peak up to 400 px away in one frame: the next key's press was taken for the last finger's move.
 *   Now NVT_STEP_PX for each of the controller's frames, from where it was or was heading (a fast finger gets as far as it
 *   has speed); farther is another finger. The nearest pairs are matched first, not the lowest numbers. Only while its own
 *   place stays strong, and no dip lies between, is a peak farther off the same finger's (a flat thumb's other end).
 * - The zeros followed at every untouched frame: some 4 a second with the short looks, 240 with whole frames by DMA. Now one
 *   in NVT_LEARN_EVERY.
 */
#define NVT_KEEP_PCT            30
#define NVT_GONE_FRAMES         4u
#define NVT_NOTHING_FRAMES      2u              /* nothing at all under it any more */
#define NVT_STEP_PX             45              /* 10800 px a second, from rest */
#define NVT_BLOB_PCT            50
#define NVT_STEP_FRAMES         3u              /* so many frames' steps at most, when some were not read */
#define NVT_LEARN_EVERY         32u
#define NVT_GHOSTS              8u

static uint32_t nvt_track = 1;
static struct {
	int32_t x, y, vx, vy;           /* where its peak was, tenths of a pixel, unsmoothed; its last step, for each frame */
	int32_t level;                  /* its late strength: up at once, down slowly */
	uint8_t low;                    /* frames in a row under NVT_KEEP_PCT of it */
} nvt_trk[NVT_MAX_TOUCHES];
static struct { uint8_t x, y; int32_t level; } nvt_ghost[NVT_GHOSTS];     /* level 0: none */
static uint32_t nvt_learn_wait;

static inline int32_t nvt_px10(uint32_t v, uint32_t size) { return (int32_t)((uint64_t)v * (size - 1) * 10 / 65535); }

static inline int64_t
nvt_dist2(int32_t dx, int32_t dy)
{
	return (int64_t)dx * dx + (int64_t)dy * dy;
}

/* the strongest cell within one of cx,cy; with peaks, none of another finger's cells */
static int32_t
nvt_under(const uint8_t *grid, int cx, int cy, const uint8_t *px, const uint8_t *py, uint32_t npeak)
{
	int32_t most = 0;

	for (int x = cx - 1; x <= cx + 1; x++) {
		for (int y = cy - 1; y <= cy + 1; y++) {
			int own = (x - cx) * (x - cx) + (y - cy) * (y - cy);
			bool other = false;
			int16_t v;

			if (x < 0 || y < 0 || x >= (int)NVT_THP_X || y >= (int)NVT_THP_Y) {
				continue;
			}
			for (uint32_t i = 0; i < npeak && !other; i++) {
				int dx = x - px[i], dy = y - py[i];

				/* (nor one right beside a peak: of A, B, A typed on two next keys, B's edge kept the first A down) */
				other = dx * dx + dy * dy < own || (dx >= -1 && dx <= 1 && dy >= -1 && dy <= 1);
			}
			v = nvt_cell(grid, (uint32_t)x, (uint32_t)y);
			if (!other && v <= NVT_THP_SPIKE && v > most) {
				most = v;
			}
		}
	}
	return most;
}

/* the frame's peaks to fingers. False (only with part): it says something new, so nothing was changed; a whole frame first */
static bool
nvt_track_frame(const uint8_t *grid, int32_t thresh, int32_t hold, bool part, uint32_t frames, uint32_t npeak,
    const uint8_t *peak_x, const uint8_t *peak_y, const int16_t *peak_v, const uint32_t *nx, const uint32_t *ny)
{
	const int32_t faint = thresh * NVT_FAINT_PCT / 100;
	int of[NVT_MAX_TOUCHES];
	int32_t own[NVT_MAX_TOUCHES] = { 0 };
	bool used[NVT_MAX_TOUCHES] = { false };
	uint8_t weak_x[NVT_MAX_TOUCHES], weak_y[NVT_MAX_TOUCHES], nweak = 0;
	int64_t reach;

	frames = frames < 1 ? 1 : frames > NVT_STEP_FRAMES ? NVT_STEP_FRAMES : frames;
	reach = (int64_t)NVT_STEP_PX * 10 * frames;
	for (uint32_t id = 0; id < NVT_MAX_TOUCHES; id++) {
		of[id] = -1;
	}
	for (;;) {
		int64_t best = reach * reach + 1;
		uint32_t best_id = 0, best_i = 0;

		for (uint32_t id = 0; id < NVT_MAX_TOUCHES; id++) {
			if (!nvt_contact[id].down || of[id] >= 0) {
				continue;
			}
			for (uint32_t i = 0; i < npeak; i++) {
				int32_t dx = nvt_px10(nx[i], NVT_PANEL_W) - nvt_trk[id].x, dy = nvt_px10(ny[i], NVT_PANEL_H) - nvt_trk[id].y;
				int64_t d = nvt_dist2(dx, dy);
				int64_t p = nvt_dist2(dx - nvt_trk[id].vx * (int32_t)frames, dy - nvt_trk[id].vy * (int32_t)frames);

				d = p < d ? p : d;
				if (!used[i] && d < best && peak_v[i] >= nvt_cell_hold(peak_x[i], peak_y[i], hold, thresh)) {
					best = d;
					best_id = id;
					best_i = i;
				}
			}
		}
		if (best > reach * reach) {
			break;
		}
		of[best_id] = (int)best_i;
		used[best_i] = true;
	}
	/* a flat thumb's strongest place went to its other end: it stays where it is, and goes there when that lasts */
	for (uint32_t id = 0; id < NVT_MAX_TOUCHES && !part; id++) {
		int cx = (int)nvt_cell_of(nvt_contact[id].x, NVT_THP_X);
		int cy = (int)nvt_cell_of(nvt_contact[id].y, NVT_THP_Y);
		int32_t v;

		if (!nvt_contact[id].down || of[id] >= 0 || cx >= (int)NVT_THP_X || cy >= (int)NVT_THP_Y) {
			continue;
		}
		v = nvt_cell(grid, (uint32_t)cx, (uint32_t)cy);         /* (the very place: another finger beside it does not reach) */
		for (uint32_t i = 0; i < npeak && v * 100 >= nvt_trk[id].level * NVT_BLOB_PCT; i++) {
			int dx = (int)peak_x[i] - cx, dy = (int)peak_y[i] - cy;

			if (used[i] || dx < -4 || dx > 4 || dy < -4 || dy > 4 ||
			    nvt_valley(grid, peak_x[i], peak_y[i], cx, cy) * 100LL < (int64_t)(v < peak_v[i] ? v : peak_v[i]) * NVT_VALLEY_PCT) {
				continue;
			}
			used[i] = true;
			own[id] = v;
			if (nvt_contact[id].miss + 1u >= NVT_UNDER_FRAMES) {
				of[id] = (int)i;
			}
			break;
		}
	}
	if (part) {
		for (uint32_t id = 0; id < NVT_MAX_TOUCHES; id++) {
			if (nvt_contact[id].down &&
			    (of[id] < 0 || peak_v[of[id]] * 100 < nvt_trk[id].level * NVT_KEEP_PCT)) {
				return false;
			}
		}
		for (uint32_t i = 0; i < npeak; i++) {
			if (!used[i]) {
				return false;
			}
		}
	}

	/* the ghosts sink with what is left of them, and end with it */
	for (uint32_t g = 0; g < NVT_GHOSTS; g++) {
		if (nvt_ghost[g].level != 0 && !part) {
			int32_t v = nvt_under(grid, nvt_ghost[g].x, nvt_ghost[g].y, NULL, NULL, 0);

			nvt_ghost[g].level = v < faint ? 0 : v < nvt_ghost[g].level ? v : nvt_ghost[g].level;
		}
	}

	for (uint32_t id = 0; id < NVT_MAX_TOUCHES; id++) {
		int32_t v;
		bool gone;
		int cx, cy;

		nvt_contact[id].seen = false;
		if (!nvt_contact[id].down) {
			continue;
		}
		/* (the cell whose centre is there: see sx/sy in nvt_thp_frame) */
		cx = (int)nvt_cell_of(nvt_contact[id].x, NVT_THP_X);
		cy = (int)nvt_cell_of(nvt_contact[id].y, NVT_THP_Y);
		v = of[id] >= 0 ? peak_v[of[id]] : own[id] != 0 ? own[id] : nvt_under(grid, cx, cy, peak_x, peak_y, npeak);
		if (v * 100 < nvt_trk[id].level * NVT_KEEP_PCT) {
			nvt_trk[id].low += nvt_trk[id].low < 255;
		} else {
			nvt_trk[id].low = 0;
			nvt_trk[id].level = v > nvt_trk[id].level ? v : nvt_trk[id].level - (nvt_trk[id].level - v) / 32;
		}
		if (of[id] >= 0) {
			nvt_contact[id].miss = 0;
		} else {
			nvt_contact[id].miss += nvt_contact[id].miss < 255;
		}
		gone = nvt_trk[id].low >= NVT_GONE_FRAMES ||
		    (of[id] < 0 && nvt_contact[id].miss >=
		    (v >= nvt_cell_hold((uint32_t)cx, (uint32_t)cy, faint, thresh) ? NVT_UNDER_FRAMES : NVT_NOTHING_FRAMES));
		if (gone) {
			nvt_contact[id].down = false;
			nvt_contact[id].miss = 0;
			nvt_post(HAKIOS_TOUCH_UP, id, nvt_contact[id].x, nvt_contact[id].y);
			if (v >= faint) {
				uint32_t at = 0;

				for (uint32_t g = 0; g < NVT_GHOSTS; g++) {
					at = nvt_ghost[g].level < nvt_ghost[at].level ? g : at;
				}
				nvt_ghost[at].x = of[id] >= 0 ? peak_x[of[id]] : (uint8_t)cx;
				nvt_ghost[at].y = of[id] >= 0 ? peak_y[of[id]] : (uint8_t)cy;
				nvt_ghost[at].level = v;
			}
			continue;
		}
		nvt_contact[id].seen = true;
		if (of[id] >= 0) {
			/* (smoothed as in nvt_thp_frame) */
			uint32_t i = (uint32_t)of[id];
			int32_t px = nvt_px10(nx[i], NVT_PANEL_W), py = nvt_px10(ny[i], NVT_PANEL_H);
			int64_t rdx = (int64_t)nx[i] - nvt_contact[id].fx, rdy = (int64_t)ny[i] - nvt_contact[id].fy;
			int64_t d2 = nvt_dist2((int32_t)(rdx * (int64_t)(NVT_PANEL_W - 1) * 10 / 65535),
			    (int32_t)(rdy * (int64_t)(NVT_PANEL_H - 1) * 10 / 65535));
			int64_t a = d2 < 15 * 15 ? 0 : d2 < 40 * 40 ? 2 : d2 < 150 * 150 ? 5 : 8, mx, my;

			/* a finger on its way up rolls: what little it moves then is not meant */
			if (peak_v[i] * 2 < nvt_trk[id].level && d2 < 200 * 200) {
				a = 0;
			}
			nvt_trk[id].vx = (px - nvt_trk[id].x) / (int32_t)frames;
			nvt_trk[id].vy = (py - nvt_trk[id].y) / (int32_t)frames;
			nvt_trk[id].x = px;
			nvt_trk[id].y = py;
			nvt_contact[id].fx = (uint32_t)((int64_t)nvt_contact[id].fx + rdx * a / 8);
			nvt_contact[id].fy = (uint32_t)((int64_t)nvt_contact[id].fy + rdy * a / 8);
			mx = (int64_t)nvt_contact[id].fx - nvt_contact[id].x;
			my = (int64_t)nvt_contact[id].fy - nvt_contact[id].y;
			if ((mx < 0 ? -mx : mx) + (my < 0 ? -my : my) >= 12) {
				nvt_contact[id].x = nvt_contact[id].fx;
				nvt_contact[id].y = nvt_contact[id].fy;
				nvt_post(HAKIOS_TOUCH_MOVE, id, nvt_contact[id].x, nvt_contact[id].y);
			}
		}
	}

	/* new fingers: as in nvt_thp_frame, but not what a lifted one left */
	for (uint32_t i = 0; i < npeak && !part; i++) {
		int32_t need = nvt_cell_thresh(peak_x[i], peak_y[i], thresh);
		bool before = false, ghost = false;

		if (used[i]) {
			continue;
		}
		for (uint32_t g = 0; g < NVT_GHOSTS; g++) {
			int dx = (int)peak_x[i] - nvt_ghost[g].x, dy = (int)peak_y[i] - nvt_ghost[g].y;

			ghost |= nvt_ghost[g].level != 0 && dx >= -2 && dx <= 2 && dy >= -2 && dy <= 2 &&
			    peak_v[i] < nvt_ghost[g].level * 3 / 2 + 40;
		}
		if (ghost) {
			continue;
		}
		if (peak_v[i] < thresh) {
			for (uint32_t k = 0; k < nvt_nweak && !before; k++) {
				int dx = (int)peak_x[i] - nvt_weak_x[k], dy = (int)peak_y[i] - nvt_weak_y[k];

				before = dx >= -2 && dx <= 2 && dy >= -2 && dy <= 2;
			}
			weak_x[nweak] = peak_x[i];
			weak_y[nweak++] = peak_y[i];
			if (peak_v[i] < need && !before) {
				nvt_zone_faint[nvt_zone(peak_x[i], peak_y[i])]++;
			}
			if (peak_v[i] < need || !before) {
				continue;
			}
		}
		for (uint32_t id = 0; id < NVT_MAX_TOUCHES; id++) {
			if (!nvt_contact[id].down) {
				nvt_contact[id].down = nvt_contact[id].seen = true;
				nvt_contact[id].miss = 0;
				nvt_contact[id].x = nvt_contact[id].fx = nx[i];
				nvt_contact[id].y = nvt_contact[id].fy = ny[i];
				nvt_trk[id].x = nvt_px10(nx[i], NVT_PANEL_W);
				nvt_trk[id].y = nvt_px10(ny[i], NVT_PANEL_H);
				nvt_trk[id].vx = nvt_trk[id].vy = 0;
				nvt_trk[id].level = peak_v[i];
				nvt_trk[id].low = 0;
				nvt_post(HAKIOS_TOUCH_DOWN, id, nx[i], ny[i]);
				nvt_downs++;
				nvt_zone_downs[nvt_zone(peak_x[i], peak_y[i])]++;
				nvt_zone_peak[nvt_zone(peak_x[i], peak_y[i])] += (uint32_t)peak_v[i];
				nvt_lite_blind += !nvt_lite_would_see(grid, peak_x[i], peak_y[i]);
				break;
			}
		}
	}
	if (!part) {
		memcpy(nvt_weak_x, weak_x, nweak);
		memcpy(nvt_weak_y, weak_y, nweak);
		nvt_nweak = nweak;
	}
	return true;
}

/* does a ghost lie on this cell? */
static bool
nvt_ghostly(uint32_t x, uint32_t y)
{
	for (uint32_t g = 0; g < NVT_GHOSTS; g++) {
		int dx = (int)x - nvt_ghost[g].x, dy = (int)y - nvt_ghost[g].y;

		if (nvt_track && nvt_ghost[g].level != 0 && dx >= -2 && dx <= 2 && dy >= -2 && dy <= 2) {
			return true;
		}
	}
	return false;
}

/*
 * With only columns lo..hi of it read (the rest zero), a frame is used only when it says nothing new: exactly the fingers
 * already down, each near where it was and none at the edge of what was read. Else nothing is posted or kept, and the
 * answer is READ_ALL: the same is then decided from a whole frame, as ever.
 */
static enum nvt_frame_result
nvt_thp_frame(const uint8_t *f, int32_t thresh, uint16_t *last_seq, bool *have_seq, uint32_t lo, uint32_t hi)
{
	const bool part = lo > 0 || hi < NVT_THP_X - 1;
	const uint8_t *grid = f + NVT_THP_HDR, *raw;
	uint32_t magic = nvt_le32(f + 8);
	uint16_t seq = (uint16_t)(f[2] | f[3] << 8), crc = (uint16_t)(f[4] | f[5] << 8);
	uint16_t crc_inv = (uint16_t)(f[12] | f[13] << 8);
	int32_t hold = thresh * NVT_TRACK_PCT / 100, max_v = 0;
	int16_t cand_v[32], peak_v[NVT_MAX_TOUCHES];
	uint8_t cand_x[32], cand_y[32], peak_x[NVT_MAX_TOUCHES], peak_y[NVT_MAX_TOUCHES];
	uint32_t ncand = 0, npeak = 0, nx[NVT_MAX_TOUCHES], ny[NVT_MAX_TOUCHES];
	bool used[NVT_MAX_TOUCHES] = { false }, anyone = false;
	uint8_t weak_x[NVT_MAX_TOUCHES], weak_y[NVT_MAX_TOUCHES], nweak = 0;

	/* (12-18: the length's complement at 16 is checked too, and 0x0509 -- a stylus frame -- is no finger frame) */
	if (f[0] != 0xa5 || f[1] != 0x5c || magic != NVT_THP_CHECK_WORDS || (crc ^ 0xffffu) != crc_inv ||
	    (magic ^ nvt_le32(f + 16)) != 0xffffffffu) {
		nvt_thp_bad++;
		return NVT_FRAME_BAD;
	}
	if (*have_seq && seq == *last_seq) {
		return NVT_FRAME_DONE;  /* the same frame as last time */
	}
	if (!part && !nvt_thp_checked(f)) {
		nvt_thp_bad++;
		return NVT_FRAME_BAD;
	}
	if (hold < 36) {
		hold = 36;
	}
	raw = grid;
	if (nvt_percell) {
		grid = nvt_relative(raw, lo, hi);
	}

	/* local 3x3 maxima above the hold level that spread into their neighbours (a finger, not a spike) */
	for (uint32_t y = 0; y < NVT_THP_Y; y++) {
		for (uint32_t x = 0; x < NVT_THP_X; x++) {
			int16_t v = nvt_cell(grid, x, y);
			int32_t nb_sum = 0, nb_max = 0;
			bool peak = true;

			if (v > max_v && v <= NVT_THP_SPIKE) {
				max_v = v;
			}
			if (v < hold || v > NVT_THP_SPIKE) {
				continue;
			}
			for (int dy = -1; dy <= 1 && peak; dy++) {
				for (int dx = -1; dx <= 1; dx++) {
					int px = (int)x + dx, py = (int)y + dy;
					int16_t nb;

					if ((dx == 0 && dy == 0) || px < 0 || py < 0 || px >= (int)NVT_THP_X || py >= (int)NVT_THP_Y) {
						continue;
					}
					nb = nvt_cell(grid, (uint32_t)px, (uint32_t)py);
					if (nb > NVT_THP_SPIKE) {
						continue;
					}
					if (nb > v || (nb == v && (py < (int)y || (py == (int)y && px < (int)x)))) {
						peak = false;
						break;
					}
					if (nb > 0) {
						nb_sum += nb;
						nb_max = nb > nb_max ? nb : nb_max;
					}
				}
			}
			if (peak && (nb_max >= 25 || nb_sum >= 45)) {
				uint32_t at = ncand;

				/* (12-18) all 32 taken (a noisy strip of glass, scanned first): the weakest gives way, not the finger */
				if (ncand == 32) {
					at = 0;
					for (uint32_t k = 1; k < 32; k++) {
						at = cand_v[k] < cand_v[at] ? k : at;
					}
					if (cand_v[at] >= v) {
						continue;
					}
				} else {
					ncand++;
				}
				cand_x[at] = (uint8_t)x;
				cand_y[at] = (uint8_t)y;
				cand_v[at] = v;
			}
		}
	}
	/*
	 * Strongest first; one finger per 5x5 cells so a thumb is not two -- (12-18) nor two peaks up to 4 cells apart with no
	 * real dip between them (a flat thumb: before, its second peak came down as a second finger).
	 */
	for (uint32_t i = 0; i < ncand; i++) {
		for (uint32_t j = i + 1; j < ncand; j++) {
			if (cand_v[j] > cand_v[i]) {
				int16_t tv = cand_v[i]; cand_v[i] = cand_v[j]; cand_v[j] = tv;
				uint8_t tx = cand_x[i]; cand_x[i] = cand_x[j]; cand_x[j] = tx;
				uint8_t ty = cand_y[i]; cand_y[i] = cand_y[j]; cand_y[j] = ty;
			}
		}
	}
	for (uint32_t i = 0; i < ncand && npeak < NVT_MAX_TOUCHES; i++) {
		bool near = false;

		for (uint32_t j = 0; j < npeak && !near; j++) {
			int dx = (int)cand_x[i] - peak_x[j], dy = (int)cand_y[i] - peak_y[j];

			near = dx >= -2 && dx <= 2 && dy >= -2 && dy <= 2;
			if (!near && dx >= -4 && dx <= 4 && dy >= -4 && dy <= 4) {
				/* (cand_v[i] is the weaker: strongest first) */
				near = nvt_valley(grid, cand_x[i], cand_y[i], peak_x[j], peak_y[j]) * 100 >=
				    (int32_t)cand_v[i] * NVT_VALLEY_PCT;
			}
		}
		if (!near) {
			peak_x[npeak] = cand_x[i];
			peak_y[npeak] = cand_y[i];
			peak_v[npeak++] = cand_v[i];
		}
	}
	/*
	 * Each peak's 3x3 centroid; where that is on the screen: nvt_pos_of. (12-18) Of each cell only what is
	 * above a fifth of the peak: when the strongest cell changes between two neighbours the window moves by a cell, and
	 * the weak edge cells it took in or left out made the point jump while the finger stood still.
	 */
	for (uint32_t i = 0; i < npeak; i++) {
		int64_t w = 0, wx = 0, wy = 0;
		int32_t floor_v = peak_v[i] / 5 > 20 ? peak_v[i] / 5 : 20;

		for (int dy = -1; dy <= 1; dy++) {
			for (int dx = -1; dx <= 1; dx++) {
				int px = peak_x[i] + dx, py = peak_y[i] + dy;
				int16_t c;

				if (px < 0 || py < 0 || px >= (int)NVT_THP_X || py >= (int)NVT_THP_Y) {
					continue;
				}
				c = nvt_cell(grid, (uint32_t)px, (uint32_t)py);
				if (c > floor_v && c <= NVT_THP_SPIKE) {
					w += c - floor_v;
					wx += (int64_t)(c - floor_v) * px;
					wy += (int64_t)(c - floor_v) * py;
				}
			}
		}
		if (w <= 0) {
			w = 1;
			wx = peak_x[i];
			wy = peak_y[i];
		}
		nx[i] = nvt_pos_of(wx, w, NVT_THP_X);
		ny[i] = nvt_pos_of(wy, w, NVT_THP_Y);
	}

	if (part) {
		uint32_t down = 0;
		bool taken[NVT_MAX_TOUCHES] = { false };

		for (uint32_t i = 0; i < npeak; i++) {
			if ((lo > 0 && peak_x[i] <= lo) || (hi < NVT_THP_X - 1 && peak_x[i] >= hi)) {
				return NVT_FRAME_READ_ALL;
			}
		}
		for (uint32_t id = 0; id < NVT_MAX_TOUCHES && !nvt_track; id++) {
			int64_t best_d2 = 12000LL * 12000LL;
			int best = -1;

			if (!nvt_contact[id].down) {
				continue;
			}
			down++;
			for (uint32_t i = 0; i < npeak; i++) {
				int64_t dx = (int64_t)nx[i] - nvt_contact[id].x, dy = (int64_t)ny[i] - nvt_contact[id].y;

				if (!taken[i] && dx * dx + dy * dy < best_d2) {
					best_d2 = dx * dx + dy * dy;
					best = (int)i;
				}
			}
			if (best < 0) {
				return NVT_FRAME_READ_ALL;
			}
			taken[best] = true;
		}
		if (!nvt_track && (down == 0 || down != npeak)) {
			return NVT_FRAME_READ_ALL;
		}
	}
	if (nvt_track) {
		if (!nvt_track_frame(grid, thresh, hold, part, *have_seq ? (uint16_t)(seq - *last_seq) : 1, npeak, peak_x, peak_y,
		    peak_v, nx, ny)) {
			return NVT_FRAME_READ_ALL;
		}
		*last_seq = seq;
		*have_seq = true;
		nvt_thp_ok++;
		goto learn;
	}
	*last_seq = seq;
	*have_seq = true;
	nvt_thp_ok++;
	for (uint32_t id = 0; id < NVT_MAX_TOUCHES; id++) {
		nvt_contact[id].seen = false;
	}
	/* a finger already down takes the nearest peak (held down to the lower level) */
	for (uint32_t id = 0; id < NVT_MAX_TOUCHES; id++) {
		int best = -1;
		uint64_t best_d2 = 12000ULL * 12000ULL;

		if (!nvt_contact[id].down) {
			continue;
		}
		for (uint32_t i = 0; i < npeak; i++) {
			int64_t dx = (int64_t)nx[i] - nvt_contact[id].x, dy = (int64_t)ny[i] - nvt_contact[id].y;
			uint64_t d2 = (uint64_t)(dx * dx + dy * dy);
			int64_t pxx = dx * (int64_t)(NVT_PANEL_W - 1) / 65535, pxy = dy * (int64_t)(NVT_PANEL_H - 1) / 65535;

			/* (12-18) not a peak farther than NVT_FOLLOW_PX, nor one within its cell's noise */
			if (nvt_percell && (pxx * pxx + pxy * pxy > (int64_t)NVT_FOLLOW_PX * NVT_FOLLOW_PX ||
			    peak_v[i] < nvt_cell_hold(peak_x[i], peak_y[i], hold, thresh))) {
				continue;
			}
			if (!used[i] && d2 < best_d2) {
				best_d2 = d2;
				best = (int)i;
			}
		}
		if (best >= 0) {
			/*
			 * Smoothing that follows a fast finger and steadies a still one. (12-18) Measured in pixels: the steps were
			 * 18/80/220 in the 0..65535 units (51 a pixel across, 24 down), so any jitter counted as a fast move and
			 * went to iOS as it was. Now as the touch that worked on this phone (annibale): under 1.5 px held, under
			 * 4 px a quarter of the way, under 15 px five eighths, beyond that at once.
			 */
			int64_t rdx = (int64_t)nx[best] - nvt_contact[id].fx, rdy = (int64_t)ny[best] - nvt_contact[id].fy;
			int64_t cpx = rdx * (int64_t)(NVT_PANEL_W - 1) * 10 / 65535;   /* tenths of a pixel */
			int64_t cpy = rdy * (int64_t)(NVT_PANEL_H - 1) * 10 / 65535;
			int64_t d2 = cpx * cpx + cpy * cpy;
			int64_t a = d2 < 15 * 15 ? 0 : d2 < 40 * 40 ? 2 : d2 < 150 * 150 ? 5 : 8;
			int64_t mx, my;

			used[best] = true;
			nvt_contact[id].seen = true;
			nvt_contact[id].miss = 0;
			nvt_contact[id].fx = (uint32_t)((int64_t)nvt_contact[id].fx + rdx * a / 8);
			nvt_contact[id].fy = (uint32_t)((int64_t)nvt_contact[id].fy + rdy * a / 8);
			mx = (int64_t)nvt_contact[id].fx - nvt_contact[id].x;
			my = (int64_t)nvt_contact[id].fy - nvt_contact[id].y;
			if ((mx < 0 ? -mx : mx) + (my < 0 ? -my : my) >= 12) {
				nvt_contact[id].x = nvt_contact[id].fx;
				nvt_contact[id].y = nvt_contact[id].fy;
				nvt_post(HAKIOS_TOUCH_MOVE, id, nvt_contact[id].x, nvt_contact[id].y);
			}
		}
	}
	/*
	 * A new finger needs its cell's threshold (nvt_cell_thresh: the full one with touch_cell=0); (12-18) one weaker than the
	 * full threshold must have been there in the frame before too, within 2 cells.
	 */
	for (uint32_t i = 0; i < npeak; i++) {
		int32_t need = nvt_cell_thresh(peak_x[i], peak_y[i], thresh);
		bool before = false;

		if (used[i]) {
			continue;
		}
		if (peak_v[i] < thresh) {
			for (uint32_t k = 0; k < nvt_nweak && !before; k++) {
				int dx = (int)peak_x[i] - nvt_weak_x[k], dy = (int)peak_y[i] - nvt_weak_y[k];

				before = dx >= -2 && dx <= 2 && dy >= -2 && dy <= 2;
			}
			if (!part && nweak < NVT_MAX_TOUCHES) {
				weak_x[nweak] = peak_x[i];
				weak_y[nweak++] = peak_y[i];
			}
			if (peak_v[i] < need && !before && !part) {
				nvt_zone_faint[nvt_zone(peak_x[i], peak_y[i])]++;     /* (a faint finger's first frame: counted once) */
			}
			if (peak_v[i] < need || !before) {
				continue;
			}
		}
		for (uint32_t id = 0; id < NVT_MAX_TOUCHES; id++) {
			if (!nvt_contact[id].down && !nvt_contact[id].seen) {
				nvt_contact[id].down = nvt_contact[id].seen = true;
				nvt_contact[id].miss = 0;
				nvt_contact[id].x = nvt_contact[id].fx = nx[i];
				nvt_contact[id].y = nvt_contact[id].fy = ny[i];
				nvt_post(HAKIOS_TOUCH_DOWN, id, nx[i], ny[i]);
				nvt_downs++;
				nvt_zone_downs[nvt_zone(peak_x[i], peak_y[i])]++;
				nvt_zone_peak[nvt_zone(peak_x[i], peak_y[i])] += (uint32_t)peak_v[i];
				nvt_lite_blind += !nvt_lite_would_see(grid, peak_x[i], peak_y[i]);
				break;
			}
		}
	}
	/*
	 * (12-18) A held finger whose own peak sank below the tracking level is kept down while a faint signal is still right
	 * under it (2 cells about where it was), for at most NVT_UNDER_FRAMES frames in a row: a light hold, not a lift. A
	 * real lift leaves nothing there, and the finger goes at once.
	 */
	for (uint32_t id = 0; id < NVT_MAX_TOUCHES; id++) {
		int32_t near_v = 0;
		int cx, cy;

		if (!nvt_contact[id].down || nvt_contact[id].seen || nvt_contact[id].miss >= NVT_UNDER_FRAMES) {
			continue;
		}
		/* (the cell whose centre sx/sy above put there, to the nearest) */
		cx = (int)nvt_cell_of(nvt_contact[id].x, NVT_THP_X);
		cy = (int)nvt_cell_of(nvt_contact[id].y, NVT_THP_Y);
		for (int x = cx - 2; x <= cx + 2; x++) {
			for (int y = cy - 2; y <= cy + 2; y++) {
				int16_t v;

				if (x < 0 || y < 0 || x >= (int)NVT_THP_X || y >= (int)NVT_THP_Y) {
					continue;
				}
				v = nvt_cell(grid, (uint32_t)x, (uint32_t)y);
				/* (12-18: on a noisy cell only what stands out of its noise) */
				if (v <= NVT_THP_SPIKE && v > near_v &&
				    v >= nvt_cell_hold((uint32_t)x, (uint32_t)y, thresh * NVT_FAINT_PCT / 100, thresh)) {
					near_v = v;
				}
			}
		}
		if (near_v >= thresh * NVT_FAINT_PCT / 100) {
			nvt_contact[id].seen = true;
			nvt_contact[id].miss++;
		}
	}
	nvt_release_missing(max_v >= thresh * NVT_FAINT_PCT / 100 ? NVT_LIFT_FRAMES : 1);
	if (!part) {
		memcpy(nvt_weak_x, weak_x, nweak);
		memcpy(nvt_weak_y, weak_y, nweak);
		nvt_nweak = nweak;
	}
learn:
	if (!part) {
		/*
		 * (12-18) the cells' zeros: from whole frames that nothing touches -- no finger down, and no peak out of its own
		 * cell's noise (to begin with: none as strong as a finger). A noisy cell's own peaks do not stop it.
		 */
		for (uint32_t id = 0; id < NVT_MAX_TOUCHES; id++) {
			anyone |= nvt_contact[id].down;
		}
		for (uint32_t i = 0; i < npeak && !anyone; i++) {
			anyone = !nvt_ghostly(peak_x[i], peak_y[i]) && peak_v[i] >= (nvt_cal < NVT_CAL_FRAMES ? thresh : nvt_cell_hold(peak_x[i], peak_y[i], hold, thresh));
		}
		if (!anyone && max_v < NVT_THP_SPIKE && (!nvt_track || nvt_cal < NVT_CAL_FRAMES || ++nvt_learn_wait >= NVT_LEARN_EVERY)) {
			nvt_learn_wait = 0;
			nvt_learn(raw);
		}
	}
	return NVT_FRAME_DONE;
}

/*
 * ---- less of a frame (2026-12-16) -----------------------------------------------------------------------------------------
 * While nothing touches: the header (is it a new frame?), then every third column. A cell is 4 mm, so a finger is on one
 * of those columns or next to it, and the whole frame is read as soon as one cell there is over nvt_lite_wake -- and every
 * NVT_LITE_ALL_MS whatever they say. While fingers are down: the header, the columns around them, and the same look at the
 * others, so that one more finger is as quickly seen; now and then a whole frame. Nothing is decided here: a finger goes
 * down, or up, from a whole frame alone.
 */
#define NVT_LITE_FIRST          1u
#define NVT_LITE_STEP           3u
#define NVT_LITE_WAKE           20              /* to begin with: a noisy glass raises it, to at most... */
#define NVT_LITE_WAKE_MOST      30              /* (12-18: was 60: light taps were not seen at all) */
#define NVT_LITE_ALL_MS         250u
#define NVT_LITE_AROUND         3u              /* columns each side of a finger */
#define NVT_LITE_WIDEST         11u             /* more columns than this: the whole frame */
#define NVT_LITE_IN_A_ROW       8u
#define NVT_COLUMN_BYTES        (NVT_THP_Y * 2u)

static uint32_t nvt_whole, nvt_looks, nvt_parts, nvt_woken, nvt_again;
static int32_t nvt_lite_wake = NVT_LITE_WAKE;

/* (12-18) the columns a short look reads: every third, and the outermost two (a finger at a side edge was missed) */
static inline bool
nvt_lite_looked(uint32_t c)
{
	return c == 0 || c == NVT_THP_X - 1 || (c >= NVT_LITE_FIRST && (c - NVT_LITE_FIRST) % NVT_LITE_STEP == 0);
}

/* reads one column into `to`; does it show something? */
static bool
nvt_lite_column(uint32_t c, uint8_t *to)
{
	nvt_read_run(NVT_THP_BUF + NVT_THP_HDR + c * NVT_COLUMN_BYTES, to, NVT_COLUMN_BYTES);
	for (uint32_t r = 0; r < NVT_THP_Y; r++) {
		int32_t v = nvt_cell(to, 0, r);

		if (v <= NVT_THP_SPIKE && nvt_percell) {
			v -= nvt_zero(c, r);
		}

		if (v >= nvt_lite_wake && v <= NVT_THP_SPIKE) {
			return true;
		}
	}
	return false;
}

/* does one of the looked-at columns have this finger, at the height it is? */
static bool
nvt_lite_would_see(const uint8_t *grid, uint32_t x, uint32_t y)
{
	for (uint32_t c = 0; c < NVT_THP_X; c++) {
		if (!nvt_lite_looked(c) || c + 1 < x || c > x + 1) {
			continue;
		}
		for (uint32_t r = y > 0 ? y - 1 : 0; r <= y + 1 && r < NVT_THP_Y; r++) {
			int16_t v = nvt_cell(grid, c, r);

			if (v >= nvt_lite_wake && v <= NVT_THP_SPIKE) {
				return true;
			}
		}
	}
	return false;
}

/*
 * Reads into frame[1..] (header, grid) what is needed of the next frame: *same, not a new one; otherwise columns *lo..*hi
 * are in it. False: a new frame, with nothing touching it (its number is kept in *last_seq).
 */
static bool
nvt_lite_frame(uint8_t *frame, bool any, uint64_t now_ns, uint16_t *last_seq, bool have_seq, bool *same, uint32_t *lo,
    uint32_t *hi)
{
	static uint64_t all_ns;
	static uint32_t in_a_row, looks, in_vain;
	static bool woke;
	static uint8_t column[NVT_COLUMN_BYTES];
	uint8_t *grid = frame + 1 + NVT_THP_HDR;
	uint32_t from = NVT_THP_X, to = 0;

	*lo = 0;
	*hi = NVT_THP_X - 1;
	(void)nvt_read_thp_fast(NVT_THP_BUF, frame, 16, have_seq, *last_seq, same);
	if (*same) {
		return true;
	}
	if (frame[1] != 0xa5 || frame[2] != 0x5c ||
	    nvt_le32(frame + 9) != NVT_THP_CHECK_WORDS ||
	    ((frame[5] ^ frame[13]) & (frame[6] ^ frame[14])) != 0xff) {
		goto all;               /* (not a frame: the whole of it, to be said and dealt with as ever) */
	}
	if (!any) {
		in_a_row = 0;
		in_vain += woke;        /* (the last look had the whole frame read, and it had no finger) */
		woke = false;
		if (now_ns - all_ns >= NVT_LITE_ALL_MS * 1000000ULL) {
			goto all;
		}
		nvt_looks++;
		if (++looks >= 256) {
			if (in_vain > looks / 4 && nvt_lite_wake < NVT_LITE_WAKE_MOST) {
				nvt_lite_wake += 10;
				hakios_say("novatek: the glass is noisy: a short look now wants %d\n", nvt_lite_wake);
			}
			looks = in_vain = 0;
		}
		for (uint32_t c = 0; c < NVT_THP_X; c++) {
			if (nvt_lite_looked(c) && nvt_lite_column(c, column)) {
				nvt_woken++;
				woke = true;
				goto all;
			}
		}
		*last_seq = (uint16_t)(frame[3] | frame[4] << 8);
		nvt_thp_ok++;
		return false;
	}
	woke = false;
	for (uint32_t id = 0; id < NVT_MAX_TOUCHES; id++) {
		if (nvt_contact[id].down) {
			/* (the column whose centre sx above puts there, to the nearest) */
			uint32_t c = nvt_cell_of(nvt_contact[id].x, NVT_THP_X);

			from = c < from ? c : from;
			to = c > to ? c : to;
		}
	}
	from = from > NVT_LITE_AROUND ? from - NVT_LITE_AROUND : 0;
	to = to + NVT_LITE_AROUND < NVT_THP_X ? to + NVT_LITE_AROUND : NVT_THP_X - 1;
	if (to < from || to - from + 1 > NVT_LITE_WIDEST || in_a_row >= NVT_LITE_IN_A_ROW) {
		goto all;
	}
	for (uint32_t c = 0; c < NVT_THP_X; c++) {
		if (nvt_lite_looked(c) && (c < from || c > to) && nvt_lite_column(c, column)) {
			goto all;
		}
	}
	in_a_row++;
	nvt_parts++;
	memset(grid, 0, NVT_THP_X * NVT_COLUMN_BYTES);
	nvt_read_run(NVT_THP_BUF + NVT_THP_HDR + from * NVT_COLUMN_BYTES, grid + from * NVT_COLUMN_BYTES,
	    (to - from + 1) * NVT_COLUMN_BYTES);
	*lo = from;
	*hi = to;
	return true;
all:
	in_a_row = 0;
	all_ns = now_ns;
	nvt_whole++;
	(void)nvt_read_thp_fast(NVT_THP_BUF, frame, NVT_THP_READ, false, 0, same);
	return true;
}

/* The point report: ten slots of six bytes -- id << 3 | event, X high, Y high, X low << 4 | Y low, ... */
static void
nvt_point_report(const uint8_t *report)
{
	uint32_t ids = 0;

	/* the whole report first: a torn read posts nothing */
	for (uint32_t slot = 0; slot < NVT_MAX_TOUCHES; slot++) {
		const uint8_t *p = report + 1 + slot * 6;
		uint32_t event = p[0] & 7, id = p[0] >> 3;

		if (p[0] == 0 || p[0] == 0xff) {
			continue;
		}
		if (id == 0 || id > NVT_MAX_TOUCHES || (event != 1 && event != 2 && event != 3) || (ids & 1u << (id - 1))) {
			return;
		}
		ids |= 1u << (id - 1);
		if (event != 3 && (((uint32_t)p[1] << 4 | p[3] >> 4) >= NVT_PANEL_W ||
		    ((uint32_t)p[2] << 4 | (p[3] & 0xf)) >= NVT_PANEL_H)) {
			return;
		}
	}
	for (uint32_t id = 0; id < NVT_MAX_TOUCHES; id++) {
		nvt_contact[id].seen = false;
	}
	for (uint32_t slot = 0; slot < NVT_MAX_TOUCHES; slot++) {
		const uint8_t *p = report + 1 + slot * 6;
		uint32_t event = p[0] & 7, id = (uint32_t)(p[0] >> 3) - 1, x, y;

		if (id >= NVT_MAX_TOUCHES || (event != 1 && event != 2)) {
			continue;
		}
		x = ((uint32_t)p[1] << 4 | p[3] >> 4) * 65535u / (NVT_PANEL_W - 1);
		y = ((uint32_t)p[2] << 4 | (p[3] & 0xf)) * 65535u / (NVT_PANEL_H - 1);
		nvt_contact[id].seen = true;
		if (!nvt_contact[id].down) {
			nvt_post(HAKIOS_TOUCH_DOWN, id, x, y);
		} else if (nvt_contact[id].x != x || nvt_contact[id].y != y) {
			nvt_post(HAKIOS_TOUCH_MOVE, id, x, y);
		}
		nvt_contact[id].down = true;
		nvt_contact[id].x = x;
		nvt_contact[id].y = y;
	}
	nvt_release_missing(1);
}

/*
 * (12-16) A finger never left down, as drivers/board/synaptics.c has it for popsicle: when frames stop, or stop being
 * frames, while something touches, nothing ever said that the finger had gone; iOS then takes every later touch for one
 * more finger of a gesture that never ends, and the phone looks frozen. No good new frame for NVT_STALE_MS: let go.
 */
#define NVT_STALE_MS            250u
#define NVT_HELD_MS             10000u          /* a finger down so long is said once: a ghost, or somebody's */
#define NVT_CHECK_MS            2000u           /* no new frame for so long: is the firmware still there? */

static uint32_t
nvt_let_go(void)
{
	uint32_t released = 0;

	for (uint32_t id = 0; id < NVT_MAX_TOUCHES; id++) {
		if (nvt_contact[id].down) {
			nvt_contact[id].down = false;
			nvt_contact[id].miss = 0;
			nvt_post(HAKIOS_TOUCH_UP, id, nvt_contact[id].x, nvt_contact[id].y);
			released++;
		}
	}
	return released;
}

static void
nvt_poll(const uint8_t *fw, uint64_t fw_size, bool alive_at_start)
{
	static uint8_t frame[NVT_THP_READ + 1];
	static uint8_t report[NVT_REPORT_BYTES];
	uint32_t idle_us = 4000, polls = 0;
	int32_t thresh = 130;
	uint16_t last_seq = 0;
	bool have_seq = false, announced = false;
	uint64_t hot_until = 0, good_ns = 0, checked_ns = 0, down_ns = 0;
	uint32_t lost = 0, dead = 0, reloads = 0;
	uint64_t touched_ns = 0;
	bool held_said = false, read_said = false;
	uint32_t lite = 1, said_polls = 0, said_frames = 0;
	uint64_t said_ns = 0, busy_ns = 0;
	uint32_t lite_us = 4200, hw_bad = 0;

	PE_parse_boot_argn("touch_lite", &lite, sizeof(lite));
	PE_parse_boot_argn("touch_lite_us", &lite_us, sizeof(lite_us));
	if (lite_us < 1000 || lite_us > 20000) {
		lite_us = 4200;
	}

	PE_parse_boot_argn("touch_poll_us", &idle_us, sizeof(idle_us));
	if (idle_us < 1000 || idle_us > 100000) {
		idle_us = 4000;
	}
	PE_parse_boot_argn("touch_thp_thresh", &thresh, sizeof(thresh));
	if (thresh < 20 || thresh > 5000) {
		thresh = 130;
	}
	hakios_say("novatek: polling the THP frame (0x31500) and point report (0x31400), every %u us idle\n", idle_us);
	for (;;) {
		uint64_t start = mach_absolute_time(), now_ns;
		bool any = false;

		bool same_seq = false;
		if (nvt_spi_show && !nvt_hw && nvt_hw_fails == 0 && __atomic_load_n(&ng_ready, __ATOMIC_ACQUIRE)) {
			(void)nvt_let_go();     /* (the steps on the bus take some 12 s, and nothing is read meanwhile) */
			nvt_hw_try();
			have_seq = false;
			good_ns = 0;
			start = mach_absolute_time();
		}
		uint32_t frames_before = nvt_thp_ok, lo = 0, hi = NVT_THP_X - 1;
		enum nvt_frame_result got = NVT_FRAME_DONE;
		bool nobody = false;

		if (lite && nvt_lite_blind >= 3 && nvt_lite_blind * 16 > nvt_downs) {
			lite = 0;
			hakios_say("novatek: touch work: THE SHORT LOOK MISSES FINGERS: every frame is read whole from now on\n");
		}
		if (lite && announced && nvt_bb_delay_us == 0 && !nvt_hw) {
			for (uint32_t id = 0; id < NVT_MAX_TOUCHES; id++) {
				any |= nvt_contact[id].down;
			}
			absolutetime_to_nanoseconds(start, &now_ns);
			nobody = !nvt_lite_frame(frame, any, now_ns, &last_seq, have_seq, &same_seq, &lo, &hi);
			any = false;
		} else if (!nvt_read_thp_fast(NVT_THP_BUF, frame, NVT_THP_READ, have_seq, last_seq, &same_seq)) {
			nvt_read(NVT_THP_BUF, frame, sizeof(frame));
		}
		if (same_seq) {
			/* unchanged sequence number: skip grid scan, poll again shortly */
		} else if (nobody) {
			/* a new frame, and nothing on it */
		} else if ((got = nvt_thp_frame(frame + 1, thresh, &last_seq, &have_seq, lo, hi)) != NVT_FRAME_BAD) {
			if (got == NVT_FRAME_READ_ALL) {
				nvt_again++;
				nvt_whole++;
				(void)nvt_read_thp_fast(NVT_THP_BUF, frame, NVT_THP_READ, false, 0, &same_seq);
				if (nvt_thp_frame(frame + 1, thresh, &last_seq, &have_seq, 0, NVT_THP_X - 1) == NVT_FRAME_BAD) {
					nvt_cached_page = 0xffffffffu;
				}
			}
			hw_bad = 0;
			if (!announced) {
				announced = true;
				hakios_say("novatek: THP frames arrive (18x39, sequence %#x): touch is live\n", last_seq);
			}
		} else {
			nvt_cached_page = 0xffffffffu;  /* force page re-select after a bad header */
			/* (the firmware may rest: the engine is to blame only if the info block does not read right either) */
			if (nvt_hw && ++hw_bad >= 4 * NVT_HW_BAD_RUN) {
				hw_bad = 0;
				if (!nvt_fw_alive() && nvt_hw) {
					nvt_hw_fails++;
					nvt_hw_off("no frames");
				}
			}
			if (!announced) {
				nvt_read(NVT_EVENT_BUF, report, sizeof(report));
				nvt_point_report(report);
			}
		}
		if (!same_seq && !nobody && lo == 0 && hi == NVT_THP_X - 1) {
			uint64_t took_ns;
			uint32_t us;

			absolutetime_to_nanoseconds(mach_absolute_time() - start, &took_ns);
			us = (uint32_t)(took_ns / 1000);
			nvt_read_us = nvt_read_us == 0 ? us : (nvt_read_us * 15 + us) / 16;
			nvt_read_max_us = us > nvt_read_max_us ? us : nvt_read_max_us;
		}
		if (++polls % 15000 == 0 || (!read_said && nvt_thp_ok == 500)) {
			read_said = true;
			hakios_say("novatek: %u polls, %u frames, %u not frames, %u touch events; a frame's read %u us, longest %u\n",
			    polls, nvt_thp_ok, nvt_thp_bad, nvt_points, nvt_read_us, nvt_read_max_us);
			nvt_read_max_us = 0;
		}
		for (uint32_t id = 0; id < NVT_MAX_TOUCHES; id++) {
			any |= nvt_contact[id].down;
		}
		absolutetime_to_nanoseconds(mach_absolute_time(), &now_ns);
		if (nvt_thp_ok != frames_before || good_ns == 0) {
			good_ns = checked_ns = now_ns;
			dead = 0;
		}
		if (any && announced && now_ns - good_ns > NVT_STALE_MS * 1000000ULL) {
			uint32_t n = nvt_let_go();

			any = false;
			if (lost++ < 20) {
				hakios_say("novatek: LET GO of %u finger(s): no new frame for %u ms (time %u; %u not frames)\n", n,
				    NVT_STALE_MS, lost, nvt_thp_bad);
			}
		}
		if (!any) {
			down_ns = now_ns;
			held_said = false;
		} else if (!held_said && now_ns - down_ns > NVT_HELD_MS * 1000000ULL) {
			held_said = true;
			for (uint32_t id = 0; id < NVT_MAX_TOUCHES; id++) {
				if (nvt_contact[id].down) {
					hakios_say("novatek: HELD: something has touched for %u s; finger %u at %u,%u\n", NVT_HELD_MS / 1000,
					    id, nvt_contact[id].x, nvt_contact[id].y);
				}
			}
		}
		/*
		 * Frames may simply rest while nothing touches: only a firmware whose info block was good at the start and is
		 * not, three looks in a row, is loaded again (its SRAM is all it has).
		 */
		if (alive_at_start && announced && reloads < 5 && now_ns - good_ns > NVT_CHECK_MS * 1000000ULL &&
		    now_ns - checked_ns > NVT_CHECK_MS * 1000000ULL) {
			checked_ns = now_ns;
			nvt_cached_page = 0xffffffffu;
			dead = nvt_fw_alive() ? 0 : dead + 1;
			if (dead >= 3) {
				bool ok;

				dead = 0;
				reloads++;
				nvt_cached_page = 0xffffffffu;
				nvt_hw_off("the firmware is loaded again over the GPIOs");
				ok = nvt_boot_rom() && nvt_load_firmware(fw, fw_size) && nvt_fw_alive();
				(void)nvt_extend_cmd(0x15, 1);
				if (ok) {
					nvt_hw_try();
				}
				have_seq = false;
				hakios_say("novatek: THE FIRMWARE HAD STOPPED: loaded again, %s (time %u)\n", ok ? "it runs" : "it does NOT run",
				    reloads);
				absolutetime_to_nanoseconds(mach_absolute_time(), &now_ns);
				good_ns = checked_ns = now_ns;
			}
		}
		if (any || touched_ns == 0) {
			touched_ns = now_ns;
		}
		if (any) {
			hot_until = now_ns + 250000000ULL;
		}
		/*
		 * The reads are this processor's own work, every bit of them. While something touches (and a quarter of a second
		 * after) as fast as frames come; else never more than half the time, however slow the bus makes a read, and 3 s
		 * after the last touch at half the rate: (12-16) this thread had a core to itself all the time.
		 */
		{
			bool hot = any || now_ns < hot_until;
			uint64_t spent_ns, spent_us, sleep_us, target_us;

			if (hot) {
				target_us = same_seq ? 300u : 1000u;
			} else {
				target_us = now_ns - touched_ns > 3000000000ULL ? 2u * idle_us : idle_us;
			}
			/*
			 * (lite: a new frame every 7 ms is more than the screen shows; what is saved is not spent on reading more)
			 * (12-18) now each of the firmware's frames while touched (240 a second, 4.2 ms), as HyperOS reads them:
			 * touch_lite_us, 7000 as before
			 */
			if (lite && announced && !same_seq && target_us < lite_us && !nvt_hw) {
				target_us = lite_us;
			}
			absolutetime_to_nanoseconds(mach_absolute_time() - start, &spent_ns);
			spent_us = spent_ns / 1000;
			sleep_us = spent_us < target_us ? target_us - spent_us : 100u;
			if (!hot && sleep_us < spent_us) {
				sleep_us = spent_us < 10000u ? spent_us : 10000u;
			}
			busy_ns += spent_ns;
			if (said_ns == 0) {
				said_ns = now_ns;
			} else if (now_ns - said_ns >= 30000000000ULL) {
				uint32_t ms = (uint32_t)((now_ns - said_ns) / 1000000);

				hakios_say("novatek: touch work: %u%% of a core in %u s: %u polls, %u frames; in all %u whole (%u us), %u looks "
				    "(%u woke, at %d), %u parts (%u read again), %u of %u blind; checksum %u good %u bad%s\n",
				    (uint32_t)(busy_ns / 10000 / ms), ms / 1000,
				    polls - said_polls, nvt_thp_ok - said_frames, nvt_whole, nvt_read_us, nvt_looks, nvt_woken, nvt_lite_wake, nvt_parts,
				    nvt_again, nvt_lite_blind, nvt_downs, nvt_sum_ok, nvt_sum_bad, nvt_sum_off ? " (OFF)" : "");
				said_ns = now_ns;
				busy_ns = 0;
				said_polls = polls;
				said_frames = nvt_thp_ok;
				nvt_say_zones();
			}
			nvt_sleep_us((uint32_t)sleep_us);
		}
	}
}

static void
nvt_thread(void *param __unused, wait_result_t res __unused)
{
	uint64_t size = 0;
	const uint8_t *fw = hakios_image_file("fw", NVT_FW_NAME, &size, NULL);

	hakios_cnoc_raise();            /* (drivers/board/ddr.c) the bus to the pins' registers */
	nvt_spi_init();
	hakios_say("novatek: NT38771 on GPIO SPI (MISO %u, MOSI %u, CLK %u, CS %u), firmware fw/%s %s\n",
	    NVT_PIN_MISO, NVT_PIN_MOSI, NVT_PIN_CLK, NVT_PIN_CS, NVT_FW_NAME, fw ? "found" : "MISSING");
	if (fw == NULL) {
		return;
	}
	if (!nvt_boot_rom() || !nvt_load_firmware(fw, size)) {
		return;
	}
	bool alive = nvt_fw_alive();

	if (!alive) {
		hakios_say("novatek: the firmware's info block is not valid\n");
	}
	/* report_coordinate: the point report at 0x31400 too, for when frames are not there */
	hakios_say("novatek: point reports %s\n", nvt_extend_cmd(0x15, 1) ? "on" : "not confirmed");
	if (alive && nvt_spi_want && nvt_spi_show) {
		thread_t th;

		if (kernel_thread_start(ng_show_thread, NULL, &th) == KERN_SUCCESS) {
			thread_set_thread_name(th, "novatek-dma");
			thread_deallocate(th);
		}
	} else if (alive) {
		nvt_hw_try();           /* (touch_spi=1: the engine takes the bus from here on) */
	}
	nvt_poll(fw, size, alive);
}

static void
hakios_novatek_init(void)
{
	int32_t on = 1;
	thread_t th;

	if (PE_parse_boot_argn("touchscreen", &on, sizeof(on)) && on == 0) {
		return;
	}
	PE_parse_boot_argn("touch_bb_delay_us", &nvt_bb_delay_us, sizeof(nvt_bb_delay_us));
	if (nvt_bb_delay_us > 10) {
		nvt_bb_delay_us = 10;
	}
	PE_parse_boot_argn("touch_dump", &nvt_dump, sizeof(nvt_dump));
	PE_parse_boot_argn("touch_cell", &nvt_percell, sizeof(nvt_percell));
	PE_parse_boot_argn("touch_track", &nvt_track, sizeof(nvt_track));
	PE_parse_boot_argn("touch_map", &nvt_map, sizeof(nvt_map));
	PE_parse_boot_argn("touch_spi", &nvt_spi_want, sizeof(nvt_spi_want));
	PE_parse_boot_argn("touch_spi_stage", &nvt_spi_stage, sizeof(nvt_spi_stage));
	PE_parse_boot_argn("touch_spi_show", &nvt_spi_show, sizeof(nvt_spi_show));
	PE_parse_boot_argn("touch_spi_gpii", &ng_n, sizeof(ng_n));
	if (ng_n > 4) {
		ng_n = 0;
	}
	nvt_tlmm = ml_io_map(NVT_TLMM_PHYS, NVT_TLMM_SIZE);
	if (nvt_tlmm == 0) {
		hakios_say("novatek: cannot map the TLMM\n");
		return;
	}
	if (kernel_thread_start_priority(nvt_thread, NULL, 95, &th) == KERN_SUCCESS) {
		thread_set_thread_name(th, "novatek-touch");
		thread_deallocate(th);
	}
}
