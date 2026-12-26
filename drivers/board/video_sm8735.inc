/*
 * (onyx, 2026-12-23) The phone's video coder, "Iris 3" with two pipes (vendor dt: qcom,tuna-vidc at 0xaa00000), as far as its
 * own processor answering: boot-arg vpu_test=1, one run a minute after the start, for 4K recording later. Nothing uses it yet.
 *
 * Each step is named on the screen (the save log's lines, fb_numbers=1) three seconds before it is taken, so that a phone that
 * reboots has said at which. It ends with the coder's processor given up to TrustZone, whatever came of it. vpu_test_stage=N:
 * the first N steps alone.
 *
 * Values are this phone's own, read out of its vendor's modules (msm_video.ko: tuna_data, __power_on_iris33,
 * __boot_firmware_iris33; videocc-tuna.ko; gcc-tuna.c) and its device tree; the messages ("HFI", second generation) are those
 * that Linux's iris driver describes. The code is ours. The firmware, vpu30_2v.mbn, is the phone's, from its odm partition.
 * Included by camera_sm8850.c, for its RPMh and the camera's votes: MMCX, MXC and MM1 are the video coder's as well, and a
 * second vote of this processor's would take the place of the camera's.
 */
#ifndef VPU_HOST_TEST
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
extern boolean_t pmap_valid_address(uint64_t pa);
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
#include "log.h"
#include "scm.h"
#endif

#define VPU_PHYS                0x0aa00000UL
#define VPU_SIZE                0x000f0000UL
#define VPU_CC_PHYS             0x0aaf0000UL
#define VPU_CC_SIZE             0x00010000UL
#define VPU_SMMU_PHYS           0x15000000UL
#define VPU_MEMORY              0x95f00000ull   /* video_region, no-map */
#define VPU_MEMORY_SIZE         0x00800000u
#define VPU_PAS                 9
#define VPU_STREAM              0x1940u         /* non_secure_cb: the queues and the coded pictures */
#define VPU_STREAM_PIXEL        0x1947u         /* non_secure_pixel_cb */

#define VPU_GCC_AHB             0x32004u
#define VPU_GCC_AXI0            0x32018u        /* bit 2: its reset */
#define VPU_GCC_XO              0x32038u

/* videocc-tuna.ko; the PLL (Lucid Ole, as the camera's) is at its start */
#define VPU_CC_SRC_CMD          0x8000u         /* video_cc_mvs0_clk_src: three times the coder's clock */
#define VPU_CC_MVS0C_GDSC       0x8034u         /* the controller's power */
#define VPU_CC_MVS0C            0x804cu
#define VPU_CC_MVS0C_DIV        0x8058u
#define VPU_CC_MVS0_GDSC        0x808cu         /* the coder's */
#define VPU_CC_MVS0             0x80a0u
#define VPU_CC_MVS0_DIV         0x80acu
#define VPU_CC_AHB              0x80dcu
#define VPU_CC_XO               0x810cu
#define VPU_CC_SLEEP            0x8128u
#define VPU_CC_ARES             (1u << 2)

/* what the coder's processor sees where (tuna_context_bank_table, tuna_device_region_table) */
#define VPU_IO_QUEUES           0x25800000u
#define VPU_QUEUES_SIZE         0x00300000u
#define VPU_IO_FAIL             0x25b00000u     /* where it writes why it failed ("SFR") */
#define VPU_FAIL_SIZE           0x00004000u
#define VPU_IO_DEVICES          0xffade000u
#define VPU_IO_DEVICES_SIZE     0x3000u

#define VPU_Q_FIRST             0x120u          /* the queues' headers */
#define VPU_Q_WORDS             0x32000u
#define VPU_Q_AT(q)             (0x1c8u + (q) * VPU_Q_WORDS * 4)
enum { VPU_Q_COMMANDS, VPU_Q_MESSAGES, VPU_Q_DEBUG, VPU_QUEUES };

#define VPU_HFI_INIT            0x01000001u
#define VPU_HFI_VERSION         0x03000001u     /* the firmware's name */
#define VPU_HFI_SETTING(n)      (0x03000003u + (n))     /* the memory's layout, ubwc_config_tuna */
#define VPU_HFI_INTERRUPT       1u
#define VPU_HFI_ANSWER          2u
#define VPU_HFI_KEEP            4u
#define VPU_HFI_GET             8u
#define VPU_HFI_OK              1u              /* the firmware's flags */
#define VPU_HFI_U32             1u

struct vpu_queue {
	uint32_t status, start, type, size, packet, dropped, rx_mark, tx_mark, rx_ask, tx_ask, rx_irq, tx_irq, read, write;
};
struct vpu_message {
	uint32_t size, session, id, reserved[4], packets;
};
struct vpu_packet {
	uint32_t size, type, flags, payload, port, id, reserved[2];
};

/* the firmware's file: an ELF of 32 bits, whose hashes TrustZone wants after its headers */
struct vpu_image {
	uint32_t headers, hashes_at, hashes, base, span, pieces;
	struct { uint32_t from, bytes, to, whole; } piece[24];
};

static bool
vpu_image_read(const uint8_t *file, uint64_t size, uint32_t room, struct vpu_image *im)
{
	uint32_t phoff, phnum, ph[8], end = 0;

	memset(im, 0, sizeof(*im));
	im->base = ~0u;
	if (file == NULL || size < 52 || size > (16u << 20) || memcmp(file, "\177ELF\1", 5) != 0) {
		return false;
	}
	memcpy(&phoff, file + 28, 4);
	phnum = file[44] | file[45] << 8;
	if (phnum == 0 || phnum > 64 || phoff > size || phnum * 32ull > size - phoff) {
		return false;
	}
	for (uint32_t i = 0; i < phnum; i++) {
		memcpy(ph, file + phoff + 32 * i, sizeof(ph));          /* type offset vaddr paddr filesz memsz flags align */
		if (ph[1] > size || ph[4] > size - ph[1]) {
			return false;
		}
		if (i == 0) {
			im->headers = ph[4];
		} else if ((ph[6] & 7u << 24) == 2u << 24) {
			im->hashes_at = ph[1];
			im->hashes = ph[4];
		} else if (ph[0] == 1 && ph[5] != 0) {
			if (im->pieces == sizeof(im->piece) / sizeof(im->piece[0]) || ph[4] > ph[5] || ph[5] > room ||
			    ph[3] > 0xffffffffu - ph[5]) {
				return false;
			}
			im->piece[im->pieces].from = ph[1];
			im->piece[im->pieces].bytes = ph[4];
			im->piece[im->pieces].to = ph[3];
			im->piece[im->pieces++].whole = ph[5];
			im->base = ph[3] < im->base ? ph[3] : im->base;
			end = ph[3] + ph[5] > end ? ph[3] + ph[5] : end;
		}
	}
	if (im->headers == 0 || im->hashes == 0 || im->pieces == 0 || (im->base & 0xfff) != 0 || end - im->base > room) {
		return false;
	}
	im->span = (end - im->base + 0xfff) & ~0xfffu;
	for (uint32_t i = 0; i < im->pieces; i++) {
		im->piece[i].to -= im->base;
	}
	return im->span <= room;
}

static inline void
vpu_barrier(void)
{
#if defined(__arm64__) || defined(__aarch64__)
	__asm__ volatile ("dsb sy" ::: "memory");
#else
	__asm__ volatile ("" ::: "memory");
#endif
}

/* WORDS into the ring RING of Q; false: no room, or the other side's place is nonsense */
static bool
vpu_ring_put(volatile struct vpu_queue *q, volatile uint32_t *ring, const uint32_t *words, uint32_t count)
{
	uint32_t at = q->write, read = q->read;

	if (at >= VPU_Q_WORDS || read >= VPU_Q_WORDS || count >= (read > at ? read - at : VPU_Q_WORDS - at + read)) {
		return false;
	}
	for (uint32_t i = 0; i < count; i++) {
		ring[(at + i) % VPU_Q_WORDS] = words[i];
	}
	vpu_barrier();
	q->write = (at + count) % VPU_Q_WORDS;
	return true;
}

/* the next message of the ring into WORDS (ROOM of them); its words, 0: none. One that cannot be is dropped with all after it. */
static uint32_t
vpu_ring_take(volatile struct vpu_queue *q, volatile uint32_t *ring, uint32_t *words, uint32_t room)
{
	uint32_t at = q->read, write = q->write, count, there;

	if (at == write || at >= VPU_Q_WORDS || write >= VPU_Q_WORDS) {
		return 0;
	}
	vpu_barrier();
	there = write > at ? write - at : VPU_Q_WORDS - at + write;
	count = ring[at] / 4;
	if (ring[at] % 4 != 0 || count == 0 || count > there || count > room) {
		q->read = write;
		return 0;
	}
	for (uint32_t i = 0; i < count; i++) {
		words[i] = ring[(at + i) % VPU_Q_WORDS];
	}
	if (words[0] != count * 4) {
		q->read = write;
		return 0;
	}
	q->read = (at + count) % VPU_Q_WORDS;
	return count;
}

/* the packet of type TYPE in a message of COUNT words, NULL: not there (or the message is not whole) */
static const struct vpu_packet *
vpu_find(const uint32_t *words, uint32_t count, uint32_t type)
{
	uint32_t at = sizeof(struct vpu_message) / 4;
	const struct vpu_message *m = (const struct vpu_message *)words;

	if (count < at || m->size != count * 4) {
		return NULL;
	}
	for (uint32_t i = 0; i < m->packets && count - at >= sizeof(struct vpu_packet) / 4; i++) {
		const struct vpu_packet *p = (const struct vpu_packet *)(words + at);

		if (p->size < sizeof(*p) || p->size % 4 != 0 || p->size / 4 > count - at) {
			return NULL;
		}
		if (p->type == type) {
			return p;
		}
		at += p->size / 4;
	}
	return NULL;
}

/* the first message: "start", the memory's layout, and the question for the firmware's name; its words */
static uint32_t
vpu_first_message(uint32_t *words)
{
	static const uint32_t layout[7] = { 8, 32, 16, 0, 1, 1, 1 };    /* ubwc_config_tuna */
	struct vpu_message *m = (struct vpu_message *)words;
	uint32_t at = sizeof(*m) / 4;

	memset(words, 0, sizeof(*m));
	for (uint32_t i = 0; i < 9; i++) {
		struct vpu_packet *p = (struct vpu_packet *)(words + at);
		const bool value = i < 8;

		memset(p, 0, sizeof(*p));
		p->size = sizeof(*p) + (value ? 4 : 0);
		p->type = i == 0 ? VPU_HFI_INIT : i < 8 ? VPU_HFI_SETTING(i - 1) : VPU_HFI_VERSION;
		p->flags = i == 0 ? VPU_HFI_INTERRUPT | VPU_HFI_ANSWER | VPU_HFI_KEEP :
		    i < 8 ? 0 : VPU_HFI_INTERRUPT | VPU_HFI_ANSWER | VPU_HFI_GET;
		p->payload = value ? VPU_HFI_U32 : 0;
		p->id = i + 1;
		if (value) {
			words[at + sizeof(*p) / 4] = i == 0 ? 1 : layout[i - 1];
		}
		at += p->size / 4;
	}
	m->size = at * 4;
	m->id = 1;
	m->packets = 9;
	return at;
}

/* the tables: level 1, level 2 for the first and the last GB, level 3 for the queues' two 2 MB and the devices' one */
#define VPU_TABLES              6
static uint64_t
vpu_page(uint64_t phys, bool device)
{
	return phys | 3 | 1u << 6 | 3u << 8 | 1u << 10 | (device ? 2u << 2 | 3ull << 53 : 0);
}

/* QUEUES and FAIL: every 4 KB page's address, asked of PHYS_OF; T, at TABLES_PHYS_OF(n), VPU_TABLES of 512 */
static void
vpu_tables_fill(uint64_t *t, uint64_t (*table)(uint32_t n), uint64_t (*page)(uint32_t offset))
{
	static const uint64_t devices[3] = { 0x17421000, 0x00508000, 0x0aae0000 };      /* the clock, the IPC's, "always on" */
	const uint32_t first = VPU_IO_QUEUES;

	t[first >> 30] = table(1) | 3;
	t[VPU_IO_DEVICES >> 30] = table(2) | 3;
	t[512 + (first >> 21 & 511)] = table(3) | 3;
	t[512 + (first >> 21 & 511) + 1] = table(4) | 3;
	t[1024 + (VPU_IO_DEVICES >> 21 & 511)] = table(5) | 3;
	for (uint32_t off = 0; off < VPU_QUEUES_SIZE + VPU_FAIL_SIZE; off += 4096) {
		t[1536 + off / 4096] = vpu_page(page(off), false);
	}
	for (uint32_t i = 0; i < 3; i++) {
		t[2560 + (VPU_IO_DEVICES >> 12 & 511) + i] = vpu_page(devices[i], true);
	}
}

#ifndef VPU_HOST_TEST
#define VPU_AFTER_S             60
#define VPU_STEPS               8
static vm_offset_t vpu, vpu_cc, vpu_smmu, vpu_smmu_bank, vpu_tables, vpu_memory;
static uint32_t vpu_stage = VPU_STEPS;
static volatile uint8_t *vpu_head, *vpu_in;     /* uncached views: the queues' headers and commands, and its messages */
static bool vpu_given;                          /* TrustZone has been asked to start its processor */

#define vpu_say(format, ...) hakios_say("hakios: save: video chip: " format "\n", ##__VA_ARGS__)

static bool
vpu_step(uint32_t n, const char *name)
{
	if (n > vpu_stage) {
		vpu_say("stopped before %u %s", n, name);
		return false;
	}
	vpu_say("next %u %s", n, name);
	ms(3000);
	return true;
}

static uint64_t vpu_table_phys(uint32_t n) { return kvtophys(vpu_tables + n * 4096ul); }
static uint64_t vpu_memory_phys(uint32_t offset) { return kvtophys(vpu_memory + offset); }

/* a power switch: closed already, or closed now and seen so (bit 31 of it, or bit 16 of the register after it) */
static bool
vpu_power(uint32_t gdsc)
{
	wr(vpu_cc + gdsc, rd(vpu_cc + gdsc) & ~3u);             /* bit 0: open; bit 1: the hardware's own business */
	for (int i = 0; i < 500; i++) {
		if ((rd(vpu_cc + gdsc) >> 31) != 0 || (rd(vpu_cc + gdsc + 4) & 1u << 16) != 0) {
			return true;
		}
		us(10);
	}
	vpu_say("power %#x off: %#x %#x", gdsc, rd(vpu_cc + gdsc), rd(vpu_cc + gdsc + 4));
	return false;
}

static bool
vpu_clock(vm_offset_t base, uint32_t off)
{
	wr(base + off, rd(base + off) | 1);
	/* (bit 1: the hardware stops it when idle; it may then read as off) */
	if (onyx_poll(base, off, 1u << 31, 0, 2000) || (rd(base + off) & 2) != 0) {
		return true;
	}
	vpu_say("clock %#x off: %#x", off, rd(base + off));
	return false;
}

static bool
vpu_pll(void)
{
	if ((rd(vpu_cc + PLL_OPMODE) & 1) == 0 || (rd(vpu_cc + PLL_MODE) & PLL_LOCK_DET) == 0) {
		/* video_cc_pll0_config: 30 x 19.2 = 576 MHz */
		wr(vpu_cc + PLL_L, 0x44440000u | 0x1eu);
		wr(vpu_cc + PLL_ALPHA, 0);
		wr(vpu_cc + PLL_CONFIG_CTL, 0x20485699u);
		wr(vpu_cc + PLL_CONFIG_CTL_U, 0x00182261u);
		wr(vpu_cc + PLL_CONFIG_CTL_U1, 0x82aa299cu);
		wr(vpu_cc + PLL_USER_CTL, 0);
		wr(vpu_cc + PLL_USER_CTL_U, 5);
		wr(vpu_cc + PLL_TEST_CTL, 0);
		wr(vpu_cc + PLL_TEST_CTL_U, 3);
		wr(vpu_cc + PLL_TEST_CTL_U + 4, 0x9000);
		wr(vpu_cc + PLL_TEST_CTL_U + 8, 0x34);
		wr(vpu_cc + PLL_MODE, rd(vpu_cc + PLL_MODE) & ~PLL_OUTCTRL);
		wr(vpu_cc + PLL_OPMODE, 0);
		wr(vpu_cc + PLL_MODE, rd(vpu_cc + PLL_MODE) | PLL_RESET_N);
		wr(vpu_cc + PLL_OPMODE, 1);
		if (!onyx_poll(vpu_cc, PLL_MODE, PLL_LOCK_DET, PLL_LOCK_DET, 2000)) {
			vpu_say("its clock source does not lock: %#x", rd(vpu_cc + PLL_MODE));
			return false;
		}
	}
	wr(vpu_cc + PLL_USER_CTL, rd(vpu_cc + PLL_USER_CTL) | 7);
	wr(vpu_cc + PLL_MODE, rd(vpu_cc + PLL_MODE) | PLL_OUTCTRL);
	wr(vpu_cc + VPU_CC_SRC_CMD, rd(vpu_cc + VPU_CC_SRC_CMD) | 2);
	wr(vpu_cc + VPU_CC_SRC_CMD + 4, (rd(vpu_cc + VPU_CC_SRC_CMD + 4) & ~0x71fu) | 1u << 8 | 1);  /* the PLL, undivided */
	wr(vpu_cc + VPU_CC_SRC_CMD, rd(vpu_cc + VPU_CC_SRC_CMD) | 1);
	if (!onyx_poll(vpu_cc, VPU_CC_SRC_CMD, 1, 0, 5000)) {
		vpu_say("its clock is not taken: %#x", rd(vpu_cc + VPU_CC_SRC_CMD));
		return false;
	}
	return true;
}

/* both streams to a bank of ours that shows them the queues and three pages of devices: as onyx_smmu_tables_on() */
static bool
vpu_smmu_on(void)
{
	static const uint32_t stream[2] = { VPU_STREAM, VPU_STREAM_PIXEL };
	uint32_t idr1, groups, slot[2] = { ~0u, ~0u }, old[2][2], bank = ~0u, set = 0;
	bool used[256] = { false }, ok = false;
	vm_offset_t cb = 0;
	uint64_t root;

	if (kmem_alloc(kernel_map, &vpu_tables, round_page(VPU_TABLES * 4096), KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS || kmem_alloc(kernel_map, &vpu_memory, round_page(VPU_QUEUES_SIZE + VPU_FAIL_SIZE),
	    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		vpu_say("no memory");
		return false;
	}
	vpu_tables_fill((uint64_t *)vpu_tables, vpu_table_phys, vpu_memory_phys);
	flush_dcache64((addr64_t)vpu_tables, round_page(VPU_TABLES * 4096), FALSE);
	flush_dcache64((addr64_t)vpu_memory, round_page(VPU_QUEUES_SIZE + VPU_FAIL_SIZE), FALSE);
	__asm__ volatile ("dsb sy" ::: "memory");
	/* (both sides write the headers, words of one cache line: never through the cache, as novatek_gpi.inc's rings) */
	vpu_head = (volatile uint8_t *)ml_io_map_wcomb(kvtophys(vpu_memory), PAGE_SIZE);
	vpu_in = (volatile uint8_t *)ml_io_map_wcomb(kvtophys(vpu_memory + trunc_page(VPU_Q_AT(VPU_Q_MESSAGES))), PAGE_SIZE);
	if (vpu_head == NULL || vpu_in == NULL) {
		return false;
	}
	root = kvtophys(vpu_tables);
	vpu_smmu = ml_io_map(VPU_SMMU_PHYS, 0x2000);
	if (vpu_smmu == 0) {
		return false;
	}

	lck_mtx_lock(&hakios_smmu_lock);
	idr1 = rd(vpu_smmu + 0x24);
	groups = rd(vpu_smmu + 0x20) & 0xff;
	if ((idr1 >> 31) != 0 || (2u << (idr1 >> 28 & 7)) != 128 || (rd(vpu_smmu) & 1u << 3) != 0) {
		goto out;
	}
	for (uint32_t n = 0; n < groups; n++) {
		const uint32_t smr = rd(vpu_smmu + 0x800 + 4 * n);

		if ((smr >> 31) == 0) {
			continue;
		}
		used[rd(vpu_smmu + 0xc00 + 4 * n) & 0xff] = true;
		for (int s = 0; s < 2; s++) {
			if (((smr ^ stream[s]) & ~(smr >> 16) & 0x7fff) == 0) {
				slot[s] = n;            /* (one that covers the stream already is kept, only sent to the bank) */
			}
		}
	}
	for (uint32_t n = 0; n < groups; n++) {
		if ((rd(vpu_smmu + 0x800 + 4 * n) >> 31) == 0) {
			if (slot[0] == ~0u) {
				slot[0] = n;
			} else if (slot[1] == ~0u && n != slot[0]) {
				slot[1] = n;
			}
		}
	}
	if (slot[0] == ~0u || slot[1] == ~0u) {
		goto out;
	}
	for (uint32_t b = MIN(idr1 & 0xffu, 128u); b-- > 0 && bank == ~0u;) {
		if (!used[b]) {
			cb = ml_io_map(VPU_SMMU_PHYS + (128 + b) * 0x1000ul, 0x1000);
			if (cb != 0 && (rd(cb) & 1) == 0) {
				bank = b;
			}
		}
	}
	if (bank == ~0u) {
		goto out;
	}
	wr(cb + 0x000, 0);
	wr(vpu_smmu + 0x1800 + 4 * bank, 1);                                    /* 64-bit tables */
	wr(vpu_smmu + 0x1000 + 4 * bank, 1u << 16 | 3u << 8 | 0xfu << 12);      /* stage 1 alone */
	wr(cb + 0x010, 7u << 15 | 2);
	wr(cb + 0x020, (uint32_t)root);
	wr(cb + 0x024, (uint32_t)(root >> 32));
	wr(cb + 0x030, 32 | 1u << 23);                                          /* 32 bits of address, 4 KB pages, walks uncached */
	wr(cb + 0x038, 0xf404ff44u);                                            /* attribute 0: uncached, 2: a device */
	wr(cb + 0x058, 0xffffffffu);
	wr(cb + 0x618, 0);
	wr(cb + 0x7f0, 0);
	(void)onyx_poll(cb, 0x7f4, 1, 0, 10000);
	wr(cb + 0x000, 1u << 0 | 1u << 1 | 1u << 2 | 1u << 5 | 1u << 6);        /* on; a fault ends, does not stall */
	ok = (rd(cb) & 1) != 0 && rd(cb + 0x020) == (uint32_t)root;
	for (; ok && set < 2; set++) {
		const vm_offset_t match = vpu_smmu + 0x800 + 4 * slot[set], way = vpu_smmu + 0xc00 + 4 * slot[set];
		uint32_t smr;

		old[set][0] = rd(match);
		old[set][1] = rd(way);
		smr = (old[set][0] >> 31) ? old[set][0] : 1u << 31 | stream[set];
		wr(way, bank);
		wr(match, smr);
		ok = rd(match) == smr && (rd(way) & 0x300ff) == bank;
	}
	if (!ok) {
		while (set-- > 0) {
			wr(vpu_smmu + 0x800 + 4 * slot[set], old[set][0]);
			wr(vpu_smmu + 0xc00 + 4 * slot[set], old[set][1]);
		}
		wr(cb + 0x000, 0);
	} else {
		vpu_smmu_bank = cb;
	}
out:
	lck_mtx_unlock(&hakios_smmu_lock);
	vpu_say("memory window: match %d %d bank %d%s", (int)slot[0], (int)slot[1], (int)bank, ok ? "" : " NOT TAKEN");
	return ok;
}

static int
vpu_trustzone(uint32_t command, uint64_t kinds, uint64_t second, uint64_t third)
{
	uint64_t answer = ~0ull;
	const int r = hakios_scm_call(SCM_64 | SCM_SIP | command, kinds, VPU_PAS, second, third, &answer);

	return r != 0 ? r : (int)answer;
}

static bool
vpu_firmware(const uint8_t *file, const struct vpu_image *im)
{
	volatile uint8_t *memory;
	vm_offset_t page = 0;
	int r;

	/* (iOS must not have that memory: the loader leaves it out; seen here before a byte of it is written) */
	for (uint32_t off = 0; off < VPU_MEMORY_SIZE; off += 4096) {
		if (pmap_valid_address(VPU_MEMORY + off)) {
			vpu_say("its memory at %#x is iOS's: left alone", (uint32_t)VPU_MEMORY + off);
			return false;
		}
	}
	if (im->headers + (uint64_t)im->hashes > PAGE_SIZE || kmem_alloc(kernel_map, &page, PAGE_SIZE, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		vpu_say("no memory for the signature");
		return false;
	}
	memcpy((void *)page, file, im->headers);
	memcpy((void *)(page + im->headers), file + im->hashes_at, im->hashes);
	flush_dcache64((addr64_t)page, PAGE_SIZE, FALSE);
	vpu_given = true;
	r = vpu_trustzone(SCM_PAS_INIT_IMAGE, SCM_VALUE_AND_BUFFER, kvtophys(page), 0);
	if (r != 0) {
		vpu_say("TrustZone refuses the signature: %d", r);
		return false;
	}
	r = vpu_trustzone(SCM_PAS_MEM_SETUP, SCM_THREE_VALUES, VPU_MEMORY, im->span);
	if (r != 0) {
		vpu_say("TrustZone refuses the memory: %d", r);
		return false;
	}
	memory = (volatile uint8_t *)ml_io_map_wcomb(VPU_MEMORY, VPU_MEMORY_SIZE);
	if (memory == NULL) {
		return false;
	}
	for (uint32_t i = 0; i < im->span; i += 8) {
		*(volatile uint64_t *)(memory + i) = 0;
	}
	for (uint32_t p = 0; p < im->pieces; p++) {
		for (uint32_t i = 0; i < im->piece[p].bytes; i++) {
			memory[im->piece[p].to + i] = file[im->piece[p].from + i];
		}
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	r = vpu_trustzone(SCM_PAS_AUTH_AND_RESET, SCM_ONE_VALUE, 0, 0);
	vpu_say("firmware %s: %d", r == 0 ? "ACCEPTED" : "refused", r);
	if (r == 0) {
		uint64_t answer = ~0ull;

		/* the ranges below the ordinary one are for protected pictures (tuna_context_bank_table) */
		const int p = hakios_scm_once4(SCM_64 | SCM_SIP | SCM_PROTECT_VIDEO, SCM_FOUR_VALUES, 0, VPU_IO_QUEUES, 0x01000000u,
		    VPU_IO_QUEUES - 0x01000000u, &answer);

		if (p != 0 || answer != 0) {
			vpu_say("address ranges not taken: %d %d", p, (int)answer);
		}
	}
	return r == 0;
}

/* why it failed, in its own words, and what the SMMU refused it */
static void
vpu_why(void)
{
	volatile uint32_t *fail = (volatile uint32_t *)(vpu_memory + VPU_QUEUES_SIZE);
	char text[64];

	flush_dcache64((addr64_t)fail, VPU_FAIL_SIZE, FALSE);
	for (uint32_t i = 0; i < sizeof(text) - 1; i++) {
		const char c = (char)((volatile uint8_t *)(fail + 1))[i];

		text[i] = c == 0 || (c >= 32 && c < 127) ? c : '.';
	}
	text[sizeof(text) - 1] = 0;
	if (text[0] != 0) {
		vpu_say("it says: %s", text);
	}
	if (vpu_smmu_bank != 0 && rd(vpu_smmu_bank + 0x58) != 0) {
		vpu_say("SMMU %#x at %#x", rd(vpu_smmu_bank + 0x58), rd(vpu_smmu_bank + 0x60));
	}
}

static bool
vpu_boot(void)
{
	static const struct { uint32_t off, value; } presets[] = {              /* tuna_reg_preset_table */
		{ 0xb0088, 0 }, { 0x10830, 0x33332211u }, { 0x10834, 0x44444444u }, { 0x10838, 0x1011u }, { 0xa013c, 0x99u },
		{ 0x13518, 1 }, { 0x13508, 3 }, { 0x13240, 1 },                 /* its NoC's error log cleared and on */
	};
	volatile uint32_t *table = (volatile uint32_t *)vpu_head;
	volatile struct vpu_queue *q = (volatile struct vpu_queue *)(vpu_head + VPU_Q_FIRST);
	uint32_t status = 0;

	table[1] = VPU_Q_AT(0);
	table[2] = VPU_Q_FIRST;
	table[3] = sizeof(*q);
	table[4] = table[5] = VPU_QUEUES;
	for (uint32_t i = 0; i < VPU_QUEUES; i++) {
		q[i].status = 1;
		q[i].start = VPU_IO_QUEUES + VPU_Q_AT(i);
		q[i].type = 0x01010000u | i;
		q[i].size = VPU_Q_WORDS;
		q[i].rx_mark = q[i].tx_mark = q[i].rx_ask = 1;
	}
	*(volatile uint32_t *)(vpu_memory + VPU_QUEUES_SIZE) = VPU_FAIL_SIZE;
	flush_dcache64((addr64_t)(vpu_memory + VPU_QUEUES_SIZE), VPU_FAIL_SIZE, FALSE);
	vpu_barrier();
	for (unsigned i = 0; i < sizeof(presets) / sizeof(presets[0]); i++) {
		wr(vpu + presets[i].off, presets[i].value);
	}
	wr(vpu + 0xb0010, rd(vpu + 0xb0010) & ~0xcu);
	wr(vpu + 0xa0064, VPU_IO_QUEUES);
	wr(vpu + 0xa0068, VPU_QUEUES_SIZE);
	wr(vpu + 0xa0054, VPU_IO_QUEUES);
	wr(vpu + 0xa0050, 1);
	wr(vpu + 0xa0024, VPU_IO_DEVICES);
	wr(vpu + 0xa0028, VPU_IO_DEVICES_SIZE);
	wr(vpu + 0xa005c, VPU_IO_FAIL | 1);
	wr(vpu + 0xa0048, 1);
	for (int i = 0; i < 2000 && (status & 0xf) == 0; i++) {
		us(100);
		status = rd(vpu + 0xa004c);
	}
	if ((status & 0xe) != 0 || (status & 1) == 0) {
		vpu_say("its processor does not start: %#x", status);
		vpu_why();
		return false;
	}
	wr(vpu + 0xa0148, 1);
	wr(vpu + 0xa0168, 0);
	vpu_say("PROCESSOR RUNS: %#x", status);
	return true;
}

static bool
vpu_talk(void)
{
	static uint32_t words[1024];
	volatile struct vpu_queue *q = (volatile struct vpu_queue *)(vpu_head + VPU_Q_FIRST);
	volatile uint32_t *in = (volatile uint32_t *)(vpu_in + VPU_Q_AT(VPU_Q_MESSAGES) % PAGE_SIZE);
	const uint32_t count = vpu_first_message(words);
	bool started = false, named = false;

	if (!vpu_ring_put(&q[VPU_Q_COMMANDS], (volatile uint32_t *)(vpu_head + VPU_Q_AT(VPU_Q_COMMANDS)), words, count)) {
		return false;
	}
	wr(vpu + 0xa0150, 1);
	for (int i = 0; i < 2000 && !(started && named); i++) {
		const struct vpu_packet *p;
		uint32_t got;

		ms(1);
		if (rd(vpu + 0xb000c) != 0) {
			wr(vpu + 0xa001c, 1);
		}
		/* (one page of its messages is seen here, many times what these few answers take) */
		if (q[VPU_Q_MESSAGES].read * 4 + sizeof(words) > PAGE_SIZE - VPU_Q_AT(VPU_Q_MESSAGES) % PAGE_SIZE) {
			break;
		}
		got = vpu_ring_take(&q[VPU_Q_MESSAGES], in, words, sizeof(words) / 4);
		if (got == 0) {
			continue;
		}
		if ((p = vpu_find(words, got, VPU_HFI_INIT)) != NULL) {
			started = (p->flags & VPU_HFI_OK) != 0;
			vpu_say("start: %s (%#x) after %d ms", started ? "OK" : "refused", p->flags, i);
		}
		if ((p = vpu_find(words, got, VPU_HFI_VERSION)) != NULL && p->size > sizeof(*p)) {
			vpu_say("%.*s", (int)MIN(p->size - sizeof(*p), 40u), (const char *)(p + 1));
			named = true;
		}
	}
	if (!started) {
		vpu_say("no answer: read %u of %u", q[VPU_Q_COMMANDS].read, count);
		vpu_why();
	}
	return started;
}

static bool
vpu_run(void)
{
	static struct vpu_image im;
	const uint8_t *file;
	uint64_t size = 0;

	if (!vpu_step(1, "firmware file")) return false;
	file = hakios_image_file("fw", "vpu30_2v.mbn", &size, NULL);
	if (!vpu_image_read(file, size, VPU_MEMORY_SIZE, &im)) {
		vpu_say("no good fw/vpu30_2v.mbn (%llu bytes)", size);
		return false;
	}
	if (gcc == 0 || rsc == 0) {
		vpu_say("the camera's driver is not up");
		return false;
	}
	if (!vpu_step(2, "votes and bus clocks") || !onyx_cam_votes()) return false;
	wr(gcc + VPU_GCC_AHB, rd(gcc + VPU_GCC_AHB) | 1);
	wr(gcc + VPU_GCC_XO, rd(gcc + VPU_GCC_XO) | 1);
	us(100);
	vpu_cc = ml_io_map(VPU_CC_PHYS, VPU_CC_SIZE);
	vpu = ml_io_map(VPU_PHYS, VPU_SIZE);
	if (vpu_cc == 0 || vpu == 0) return false;

	if (!vpu_step(3, "clock source")) return false;
	wr(vpu_cc + VPU_CC_AHB, rd(vpu_cc + VPU_CC_AHB) | 1);
	wr(vpu_cc + VPU_CC_SLEEP, rd(vpu_cc + VPU_CC_SLEEP) | 1);
	wr(vpu_cc + VPU_CC_XO, rd(vpu_cc + VPU_CC_XO) | 1);
	us(100);
	if (!vpu_pll()) return false;

	if (!vpu_step(4, "controller power")) return false;
	if (!vpu_power(VPU_CC_MVS0C_GDSC)) return false;
	wr(gcc + VPU_GCC_AXI0, rd(gcc + VPU_GCC_AXI0) | VPU_CC_ARES);
	wr(vpu_cc + VPU_CC_MVS0C, rd(vpu_cc + VPU_CC_MVS0C) | VPU_CC_ARES);
	ms(1);
	wr(gcc + VPU_GCC_AXI0, rd(gcc + VPU_GCC_AXI0) & ~VPU_CC_ARES);
	wr(vpu_cc + VPU_CC_MVS0C, rd(vpu_cc + VPU_CC_MVS0C) & ~VPU_CC_ARES);
	if (!vpu_clock(gcc, VPU_GCC_AXI0) || !vpu_clock(vpu_cc, VPU_CC_MVS0C)) return false;

	if (!vpu_step(5, "coder power")) return false;
	if (!vpu_power(VPU_CC_MVS0_GDSC) || !vpu_clock(vpu_cc, VPU_CC_MVS0)) return false;
	vpu_say("power OK, dividers %u %u", rd(vpu_cc + VPU_CC_MVS0_DIV) & 15, rd(vpu_cc + VPU_CC_MVS0C_DIV) & 15);

	if (!vpu_step(6, "memory window") || !vpu_smmu_on()) return false;
	if (!vpu_step(7, "firmware") || !vpu_firmware(file, &im)) return false;
	return vpu_step(8, "start and talk") && vpu_boot() && vpu_talk();
}

static void
vpu_thread(__unused void *arg, __unused wait_result_t r)
{
	bool good;

	ms(VPU_AFTER_S * 1000);
	good = vpu_run();
	if (vpu_given) {
		/* (nothing uses it yet: its processor is stopped, so that it writes nowhere) */
		vpu_say("stopped again: %d", vpu_trustzone(SCM_PAS_SHUTDOWN, SCM_ONE_VALUE, 0, 0));
	}
	vpu_say("%s", good ? "TEST PASSED" : "test ended early");
	thread_terminate(current_thread());
}

static void
vpu_test_init(void)
{
	thread_t thread;
	uint32_t on = 0;

	(void)PE_parse_boot_argn("vpu_test_stage", &vpu_stage, sizeof(vpu_stage));
	if (PE_parse_boot_argn("vpu_test", &on, sizeof(on)) && on != 0 &&
	    kernel_thread_start(vpu_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}
#endif /* !VPU_HOST_TEST */
