/*
 * The touch screen's GPI DMA driver (drivers/board/novatek_gpi.inc) against made-up registers: a DMA engine that reads the rings
 * through the driver's own SMMU tables, and a touch chip behind it.
 * cc -fsanitize=address,undefined -Wall -Wno-unused-function -I drivers/board tools/ios-hyper/tests/novatek-gpi-test.c && ./a.out
 */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

typedef uintptr_t vm_offset_t;
typedef uint64_t addr64_t;
typedef int lck_mtx_t, wait_result_t;
#define NG_HOST_TEST
#include "smmu.h"
#define NG_DSB()        __sync_synchronize()
#undef PAGE_SIZE
#define PAGE_SIZE       0x4000u
#define KERN_SUCCESS    0
#define KMA_KOBJECT     0
#define KMA_ZERO        0
#define KMA_DATA        0
#define VM_KERN_MEMORY_IOKIT 0
#define NSEC_PER_MSEC   1000000u
#define FALSE           0
#define hakios_say(...) say(__VA_ARGS__)
static char said[65536];
static void say(const char *f, ...) __attribute__((format(printf, 1, 2)));
#include <stdarg.h>
static void say(const char *f, ...) { va_list a; size_t n = strlen(said); va_start(a, f); vsnprintf(said + n, sizeof(said) - n, f, a); va_end(a); }

/* time, memory */
static uint64_t now_ns;
static void nvt_sleep_us(uint32_t us) { now_ns += us * 1000ull; }
static uint64_t mach_absolute_time(void) { return now_ns += 100; }
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns = t; }
static void clock_interval_to_deadline(uint32_t n, uint32_t scale, uint64_t *d) { *d = now_ns + (uint64_t)n * scale; }
#define PA0 0x8c0000000ull
static uint8_t ram[4][0x4000] __attribute__((aligned(0x4000)));
static unsigned pages;
static int kernel_map;
static int kmem_alloc(int m, vm_offset_t *p, uint32_t n, int f, int t) { (void)m; (void)n; (void)f; (void)t; assert(pages < 4); *p = (vm_offset_t)ram[pages++]; return 0; }
static uint64_t kvtophys(vm_offset_t v) { return PA0 + (v - (vm_offset_t)ram); }
static uint8_t *host(uint64_t pa) { assert(pa >= PA0 && pa < PA0 + sizeof(ram)); return (uint8_t *)ram + (pa - PA0); }
static void flush_dcache64(addr64_t a, unsigned n, int p) { (void)a; (void)n; (void)p; }
static vm_offset_t ml_io_map(uint64_t pa, uint64_t size) { (void)size; return (vm_offset_t)pa; }
static vm_offset_t ml_io_map_wcomb(uint64_t pa, uint64_t size) { (void)size; return (vm_offset_t)host(pa); }
static lck_mtx_t hakios_smmu_lock;
static int locked;
static void lck_mtx_lock(lck_mtx_t *l) { (void)l; assert(!locked); locked = 1; }
static void lck_mtx_unlock(lck_mtx_t *l) { (void)l; assert(locked); locked = 0; }
static uint32_t voted;
static const char *hakios_rpmh_bcm_vote(const char *n, uint32_t u) { assert(!strcmp(n, "QUP1")); voted = u; return NULL; }

/* the driver's surroundings (novatek_onyx.inc) */
#define NVT_PIN_MISO 16u
#define NVT_PIN_MOSI 17u
#define NVT_PIN_CLK 18u
#define NVT_PIN_CS 19u
#define NVT_CFG_PULL_UP 3u
#define NVT_CFG_DRIVE_6MA (2u << 6)
#define NVT_CFG_EGPIO_PRESENT (1u << 11)
#define NVT_CFG_EGPIO_ENABLE (1u << 12)
#define NVT_GPIO_CFG(n) (n)
#define NVT_FW_INFO 0x031478u
#define NVT_XFER_MAX 4096u
static uint32_t pin_cfg[32];
static uint32_t nvt_rd(uint32_t p) { return pin_cfg[p]; }
static void nvt_wr(uint32_t p, uint32_t v) { pin_cfg[p] = v; }
static void nvt_set(uint32_t p, bool h) { (void)p; (void)h; }
static void nvt_spi_init(void) { for (int i = 16; i < 20; i++) pin_cfg[i] = 0; }
static uint32_t nvt_cached_page = ~0u;
static uint8_t nvt_tx[NVT_XFER_MAX], nvt_rx[NVT_XFER_MAX];
static bool nvt_hw;
static uint32_t nvt_hw_fails;
static bool ng_xfer(const uint8_t *tx, uint8_t *rx, uint32_t length);
static void nvt_hw_off(const char *why);

/* the chip: a page, then what it holds there */
static uint32_t chip_page, sw_transfers, hw_transfers;
static bool chip_wrong;
static uint8_t chip_at(uint32_t a) { static const uint8_t info[4] = { 0x35, 0xca, 0x12, 0x27 }; /* (the phone's, 12-22: version, ~version, 18 x 39) */
	return a >= 0x31478 && a < 0x3147c ? info[a - 0x31478] : (uint8_t)(a * 31 + (a >> 8)); }
static void
chip(const uint8_t *tx, uint8_t *rx, uint32_t n)
{
	if (tx[0] == 0xff && n == 3) { chip_page = (uint32_t)tx[1] << 15 | (uint32_t)tx[2] << 7; return; }
	for (uint32_t i = 2; rx != NULL && i < n; i++) rx[i] = chip_at((chip_page | tx[0]) + i - 2 + 0);
}
static void
nvt_xfer(const uint8_t *tx, uint8_t *rx, uint32_t n)
{
	if (nvt_hw) {
		if (ng_xfer(tx, rx, n)) return;
		nvt_hw_fails++;
		nvt_hw_off(NULL);
	}
	assert((pin_cfg[NVT_PIN_CLK] >> 2 & 15) == 0);  /* (the software only with the pins as GPIOs) */
	sw_transfers++;
	chip(tx, rx, n);
}
static void
nvt_set_page(uint32_t a)
{
	uint8_t page[3] = { 0xff, (uint8_t)(a >> 15), (uint8_t)(a >> 7) };
	if (a >> 7 == nvt_cached_page) return;
	nvt_xfer(page, NULL, 3);
	nvt_cached_page = a >> 7;
}

static uint32_t ng_rd(vm_offset_t base, uint32_t off);
static void ng_wr(vm_offset_t base, uint32_t off, uint32_t v);
#include "novatek_gpi.inc"

/* the registers */
#define SMMU NG_SMMU_PHYS
static uint32_t gcc[0x60000 / 4], se[0x1000], gpi[0x60000 / 4], smr[128], s2cr[128], cbar[128], cba2r[128], cb[128][0x400];
static bool clocks_dead, refuse_s2cr;
static enum { GOOD, SILENT, BAD_CODE, BAD_RP, NO_RX_EVENT, ERROR_IRQ } mode;
static uint32_t rp[2];

static uint8_t *
through_smmu(uint32_t stream, uint32_t iova)
{
	uint32_t hits = 0, bank = ~0u;
	uint64_t e;

	for (int n = 0; n < 128; n++) {
		if ((smr[n] >> 31) && ((smr[n] ^ stream) & ~(smr[n] >> 16) & 0x7fff) == 0) { hits++; bank = s2cr[n]; }
	}
	assert(hits == 1 && (bank >> 16 & 3) == 0);
	bank &= 0xff;
	assert((cb[bank][0] & 1) && cbar[bank] >> 16 == 1 && cba2r[bank] == 1);
	e = (uint64_t)cb[bank][0x24 / 4] << 32 | cb[bank][0x20 / 4];
	e = ((uint64_t *)host(e))[iova >> 30 & 3];
	if ((e & 3) != 3) return NULL;
	e = ((uint64_t *)host(e & ~0xfffull))[iova >> 21 & 0x1ff];
	if ((e & 3) != 3) return NULL;
	e = ((uint64_t *)host(e & ~0xfffull))[iova >> 12 & 0x1ff];
	if ((e & 3) != 3) return NULL;
	assert((e & 0xfff) == (3 | 1 << 6 | 3 << 8 | 1 << 10));
	return host((e & ~0xfffull) + (iova & 0xfff));
}

static uint32_t *g(uint32_t off) { return &gpi[(off - NG_GPI_EE) / 4]; }
static void
event(uint32_t chid, uint32_t tre, uint32_t length, uint32_t code)
{
	uint32_t base = *g(NG_EV_CNTXT(0, 2)), at = *g(NG_EV_CNTXT(0, 4)), *e = (uint32_t *)through_smmu(NG_STREAM_GPI, at);

	assert(at != *g(NG_EV_DB(0)));                  /* (the ring is not full) */
	e[0] = tre; e[1] = 0; e[2] = code << 24 | length; e[3] = chid << 24 | 0x22u << 16;
	*g(NG_EV_CNTXT(0, 4)) = base + (at - base + 16) % *g(NG_EV_CNTXT(0, 1));
}
static uint32_t *
tre(uint32_t k, uint32_t *where)
{
	uint32_t base = *g(NG_CH_CNTXT(0, k, 2)), *t = (uint32_t *)through_smmu(NG_STREAM_GPI, rp[k]);

	*where = rp[k];
	rp[k] = base + (rp[k] - base + 16) % *g(NG_CH_CNTXT(0, k, 1));
	return t;
}
static void
send(void)                                              /* the TX doorbell: the whole transfer */
{
	static uint8_t in[4096], out[4096];
	uint32_t at, rat, *t, *r, n, a;

	assert((pin_cfg[NVT_PIN_CLK] >> 2 & 15) == 1 && se[0x258 / 4] == 1 && se[0x24 / 4] == 0x7f && (se[0xe18 / 4] & 15) == 15);
	t = tre(0, &at); assert(t[3] >> 16 == 0x22 && (t[3] & 1) && t[0] == (4 | 3u << 24));
	t = tre(0, &at); assert(t[3] >> 16 == 0x20 && t[0] == 3 && (t[3] & 0x801) == 0x801); n = t[2];
	t = tre(0, &at); assert(t[3] == (0x10u << 16 | 1u << 9) && t[2] == n);
	assert(rp[0] == *g(NG_CH_DB(0, 0)));
	r = tre(1, &rat); assert(r[3] == (0x10u << 16 | 1u << 9) && r[2] == n && rp[1] == *g(NG_CH_DB(0, 1)));
	if (mode == SILENT) return;
	if (mode == BAD_CODE) { event(0, at, n, 5); return; }
	if (mode == BAD_RP) { *g(NG_EV_CNTXT(0, 4)) = 0xdead0000; return; }
	if (mode == ERROR_IRQ) { *g(NG_GLOB_IRQ_STTS(0)) = 1; return; }
	for (a = 0; a < n; a++) out[a] = *through_smmu(NG_STREAM_QUP, t[0] + a);
	memset(in, 0, sizeof(in));
	chip(out, in, n);
	if (chip_wrong && n == 10) in[5] ^= 1;
	for (a = 0; a < n; a++) *through_smmu(NG_STREAM_QUP, r[0] + a) = in[a];
	*g(NG_CH_CNTXT(0, 1, 4)) = rp[1];
	if (mode != NO_RX_EVENT) event(1, rat, n, 2);
	event(0, at, n, 2);
	hw_transfers++;
}
static void
command(uint32_t *context, uint32_t op)
{
	static const uint8_t after[16] = { [0] = 1, [1] = 2, [2] = 3, [9] = 1, [10] = 0 };
	uint32_t state = *context >> 20 & 15;

	assert(op == 0 ? state == 0 : op == 1 ? state == 1 : op == 2 ? state == 2 : op == 9 ? state != 0 && state != 2 : state == 1);
	*context = (*context & ~(15u << 20)) | (uint32_t)after[op] << 20;
}

static uint32_t
ng_rd(vm_offset_t base, uint32_t off)
{
	if (base == NG_GCC_PHYS) {
		if (off == NG_CORE_CBCR || off == NG_CORE_2X_CBCR || off == NG_M_AHB_CBCR || off == NG_S_AHB_CBCR || off == NG_SE_CBCR)
			return voted && !clocks_dead && (gcc[NG_GCC_VOTE / 4] & NG_VOTES) == NG_VOTES ? 1 : 1u << 31;
		return gcc[off / 4];
	}
	if (base == SMMU) return off == 0x20 ? 128 : off == 0x24 ? 6u << 28 | 80 : off == 0 ? 0x400 : off < 0xc00 ? smr[(off - 0x800) / 4] : s2cr[(off - 0xc00) / 4];
	if (base >= SMMU + 0x80000) return off == 0x7f4 ? 0 : cb[(base - SMMU) / 0x1000 - 128][off / 4];
	/* (nothing of the wrapper's is touched before its clocks run) */
	assert(voted && !clocks_dead);
	if (base == NG_WRAP_PHYS) return 0x30000000;
	if (base == NG_SE_PHYS) return off == 0x68 ? 0x100 : off == 0x64 ? 1 : se[off / 4];
	assert(base == NG_GPI_PHYS && off < sizeof(gpi));
	return gpi[off / 4];
}
static void
ng_wr(vm_offset_t base, uint32_t off, uint32_t v)
{
	if (base == NG_GCC_PHYS) { gcc[off / 4] = v; return; }
	if (base == SMMU) { assert(locked); if (off < 0xc00) smr[(off - 0x800) / 4] = v; else s2cr[(off - 0xc00) / 4] = refuse_s2cr && v < 128 ? 2u << 16 : v; return; }
	if (base == SMMU + 0x1000) { if (off < 0x800) cbar[off / 4] = v; else cba2r[(off - 0x800) / 4] = v; return; }
	if (base >= SMMU + 0x80000) { cb[(base - SMMU) / 0x1000 - 128][off / 4] = v; return; }
	assert(voted && !clocks_dead);
	if (base == NG_SE_PHYS) { se[off / 4] = v; return; }
	assert(base == NG_GPI_PHYS);
	off += NG_GPI_EE;
	if (off == NG_CH_CMD(0)) { command(g(NG_CH_CNTXT(0, v & 255, 0)), v >> 24); return; }
	if (off == NG_EV_CMD(0)) { command(g(NG_EV_CNTXT(0, 0)), v >> 24); return; }
	if (off == NG_CH_CNTXT(0, 0, 0) || off == NG_CH_CNTXT(0, 1, 0) || off == NG_EV_CNTXT(0, 0)) v = (v & ~(15u << 20)) | (*g(off) & 15u << 20);
	if (off == NG_CH_CNTXT(0, 0, 2) || off == NG_CH_CNTXT(0, 1, 2)) rp[off == NG_CH_CNTXT(0, 1, 2)] = v;
	if (off == NG_EV_CNTXT(0, 2)) *g(NG_EV_CNTXT(0, 4)) = v;
	*g(off) = v;
	if (off == NG_CH_DB(0, 0)) send();
}

static void
fresh(void)
{
	memset(ram, 0, sizeof(ram)); memset(gcc, 0, sizeof(gcc)); memset(se, 0, sizeof(se)); memset(gpi, 0, sizeof(gpi));
	memset(smr, 0, sizeof(smr)); memset(cb, 0, sizeof(cb)); memset(cbar, 0, sizeof(cbar)); memset(cba2r, 0, sizeof(cba2r));
	for (int i = 0; i < 128; i++) s2cr[i] = 2u << 16;
	smr[0] = 1u << 31 | 0x800; s2cr[0] = 79;        /* (the display's, on the top bank) */
	cb[78][0] = 1;                                  /* (switched on, though no stream names it) */
	pages = voted = 0; clocks_dead = refuse_s2cr = chip_wrong = false; mode = GOOD; said[0] = 0; nvt_spi_init();
	nvt_spi_want = 1; nvt_spi_show = 0; nvt_spi_stage = NG_STEPS; nvt_hw = ng_started = ng_first_done = ng_ready = false;
	nvt_hw_fails = 0; nvt_cached_page = ~0u; ng_smmu_cb = ng_mem = 0; ng_clk_src = 0; sw_transfers = hw_transfers = 0;
}
static uint32_t bank_of(uint32_t stream) { for (int n = 0; n < 128; n++) if ((smr[n] >> 31) && ((smr[n] ^ stream) & ~(smr[n] >> 16) & 0x7fff) == 0) return s2cr[n]; return ~0u; }
static void software(const char *why) { nvt_hw_try(); if (nvt_hw || !strstr(nvt_hw_why, why)) printf("%s\n%s\n", nvt_hw_why, said); assert(!nvt_hw && nvt_hw_fails && strstr(nvt_hw_why, why) && !(pin_cfg[18] >> 2 & 15) && !locked);
	uint8_t b[10]; nvt_cached_page = ~0u; nvt_set_page(NVT_FW_INFO); nvt_tx[0] = 0x78; nvt_xfer(nvt_tx, b, 10); assert(b[2] == 0x35 && b[4] == 0x12); }

int
main(void)
{
	static uint8_t out[2049];
	bool same;

	/* it works: one bank for both streams, neither the display's nor one switched on; tables show the memory and no more */
	fresh(); nvt_hw_try();
	if (!nvt_hw) printf("%s\n%s", nvt_hw_why, said);
	assert(nvt_hw && voted == 3 && bank_of(0xb6) == 77 && bank_of(0xa3) == 77 && ng_stage_done == NG_STEPS && strstr(said, "dma: works"));
	assert(through_smmu(0xb6, 0x100000) == ram[0] && through_smmu(0xa3, 0x103fff) == ram[0] + 0x3fff);
	assert(!through_smmu(0xb6, 0xfffff) && !through_smmu(0xb6, 0x104000) && smr[0] == (1u << 31 | 0x800) && s2cr[0] == 79);
	/* thousands of frames, so that every ring wraps, the last events coming or not */
	for (int i = 0; i < 3000; i++) {
		mode = i % 3 ? GOOD : NO_RX_EVENT;
		assert(nvt_read_thp_hw(0x31500, out, 2048, false, 0, &same));
		for (uint32_t k = 0; k < 2048; k++) assert(out[k + 1] == chip_at(0x31500 + k));
	}
	assert(nvt_hw && nvt_hw_fails == 0);
	/* it stops answering later: the software takes over */
	mode = SILENT; assert(!nvt_read_thp_hw(0x31500, out, 2048, false, 0, &same) && !nvt_hw && nvt_hw_fails == 1 && !(pin_cfg[18] >> 2 & 15));

	/* channels and rings an earlier kernel left */
	fresh(); *g(NG_CH_CNTXT(0, 0, 0)) = 2u << 20; *g(NG_CH_CNTXT(0, 1, 0)) = 3u << 20; *g(NG_EV_CNTXT(0, 0)) = 1u << 20; nvt_hw_try(); assert(nvt_hw);
	/* a match register covers both streams already, with a mask */
	fresh(); smr[5] = 1u << 31 | 0x1fu << 16 | 0xa0; s2cr[5] = 1u << 16; nvt_hw_try();
	assert(nvt_hw && smr[5] == (1u << 31 | 0x1fu << 16 | 0xa0) && s2cr[5] == 77);
	for (int i = 0; i < 128; i++) assert(i == 0 || i == 5 || !smr[i]);
	/* ... and the SMMU refuses: all of it as it was */
	fresh(); smr[5] = 1u << 31 | 0x1fu << 16 | 0xa0; s2cr[5] = 1u << 16; refuse_s2cr = true; software("does not take");
	assert(s2cr[5] == 1u << 16 && smr[5] == (1u << 31 | 0x1fu << 16 | 0xa0) && cb[77][0] == 0);
	fresh(); refuse_s2cr = true; software("does not take");
	for (int i = 1; i < 128; i++) assert(!smr[i] && s2cr[i] == 2u << 16);

	fresh(); clocks_dead = true; software("clocks off");
	fresh(); mode = SILENT; software("no end");
	fresh(); mode = BAD_CODE; software("tx code 5");
	fresh(); mode = BAD_RP; software("event ring");
	fresh(); mode = ERROR_IRQ; software("error");
	fresh(); chip_wrong = true; software("read ");
	for (uint32_t n = 0; n < NG_STEPS; n++) {
		char why[32];
		fresh(); nvt_spi_stage = n; snprintf(why, sizeof(why), "stopped after step %u", n); software(why); assert(ng_stage_done == n);
	}
	/* shown: nothing before the other thread is through its steps, then 3 s a step */
	fresh(); nvt_spi_show = 1; nvt_hw_try(); assert(!nvt_hw && !nvt_hw_fails && !sw_transfers);
	assert(ng_prepare() && !hw_transfers && !(pin_cfg[18] >> 2 & 15)); ng_ready = true;
	uint64_t t = now_ns; nvt_hw_try(); assert(nvt_hw && now_ns - t > 12000000000ull && now_ns - t < 12100000000ull);
	for (int n = 1; n <= 11; n++) { char w[24]; snprintf(w, sizeof(w), "next: %d ", n); assert(strstr(said, w)); }
	puts("novatek gpi ok");
	return 0;
}
