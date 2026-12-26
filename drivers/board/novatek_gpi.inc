/*
 * (onyx, 2026-12-21) touch_spi=1: the NT38771 read through the SPI engine HyperOS reads it with -- QUPv3 wrapper 1's SE4
 * (0xa90000) -- by GPI DMA, instead of the four lines driven as GPIOs. The boot firmware leaves SE4 with its FIFO
 * interface closed (GENI_IF_DISABLE_RO bit 0): the engine is then only reachable through the wrapper's GPI DMA engine,
 * gpi_dma1 at 0xa00000 (vendor dt: qcom,gpi-ee-offset 0x10000; the touch bus's dmas = <&gpi_dma1 0|1 4 1 64 2>: TX/RX,
 * SE 4, SPI; of all the wrapper's buses only this one has the last cell 2, and qcom,static-gpii-mask is 1: GPII 0 is kept
 * for it, as popsicle's touch has it, while GPIIs 1-4 are handed to whoever asks: qcom,gpii-mask 0x1e). The bit-banged
 * reads cost this processor a core while a finger was down (84%: the GAME_CPU_REPORT of 12-21); the engine clocks the
 * bus at 19.2 MHz (the binding's spi-max-frequency) while this thread sleeps.
 *
 * Facts from upstream Linux drivers/dma/qcom/gpi.c (register map, TRE and event formats, command sequence) and from the
 * phone's own spi-geni-qcom.c / qcom-geni-se.c / gcc-tuna.c / pinctrl-tuna.c (GPI mode, clock, pins); the code is ours.
 * One GPII, polled: no interrupt is taken. A transfer is CONFIG0 + GO (full duplex, CS 0) + DMA on the TX channel and
 * one DMA on the RX channel; the end of both (EOT) in the event ring ends it.
 *
 * (12-22) The first version rebooted the phone at the Apple logo. Now as drivers/board/synaptics.c has it for popsicle, where
 * it runs: the GPII kept for touch; both streams -- the DMA engine's (0xb6) and the wrapper's (0xa3, which moves the data) --
 * through an SMMU bank with tables of ours, not "addresses pass"; the memory used uncached; the wrapper's bus clock voted for
 * (QUP1, spi-geni-qcom.c's qup-core path) and its core clocks seen running before any register of it is touched; the engine's
 * outputs and clock gates set up (geni_se_init()). touch_spi_show=1: some 45 s after the start, each step named on the screen
 * for 3 s before it is done, so that a phone that reboots has said at which.
 *
 * Any step that fails says why ("novatek: spi: software (...)"), the pins go back to GPIOs and the bit-banged reads
 * carry on as before. The firmware is always loaded over the GPIOs first (nvt_thread), then the engine takes over.
 */
#ifndef NG_HOST_TEST                            /* (tools/ios-hyper/tests/novatek-gpi-test.c has its own) */
#include <kern/locks.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>
#include "smmu.h"

extern lck_mtx_t hakios_smmu_lock;
extern uint64_t kvtophys(vm_offset_t va);
extern void flush_dcache64(addr64_t addr, unsigned count, int phys);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
#define NG_DSB()                __asm__ volatile ("dsb sy" ::: "memory")
extern const char *hakios_rpmh_bcm_vote(const char *name, uint32_t units);      /* (ddr.c) */
#endif

#define NG_GCC_PHYS             0x00100000UL
#define NG_GCC_SIZE             0x00060000UL
#define NG_GCC_VOTE             0x52008u        /* gcc-tuna.c: the apps' votes for wrapper 1's clocks */
#define NG_VOTES                ((1u << 18) | (1u << 19) | (1u << 20) | (1u << 21) | (1u << 26))  /* core 2x, core, m/s AHB, s4 */
#define NG_M_AHB_CBCR           0x23000u
#define NG_S_AHB_CBCR           0x23004u
#define NG_CORE_CBCR            0x23008u
#define NG_CORE_2X_CBCR         0x2301cu
#define NG_CORE_VOTE            3u              /* geni-se.h CORE_2X_50_MHZ, 2500 B/s, in the bus clock's kB/s */
#define NG_SE_CBCR              0x183ccu        /* gcc_qupv3_wrap1_s4_clk */
#define NG_SE_RCG               0x183dcu        /* gcc_qupv3_wrap1_s4_clk_src: CMD; CFG +4, M +8, N +0xc */
#define NG_RCG_DFSR             0x14u
#define NG_RCG_PERF_CFG(l)      (0x1cu + 4u * (l))
#define NG_RCG_PERF_M(l)        (0x5cu + 4u * (l))
#define NG_RCG_PERF_N(l)        (0x9cu + 4u * (l))
#define NG_XO_HZ                19200000u
#define NG_SPI_HZ               19200000u       /* the touch node's spi-max-frequency */

#define NG_SE_PHYS              0x00a90000UL
#define NG_WRAP_PHYS            0x00ac0000UL    /* qupv3_1: its hardware version at +4 */
#define NG_GPI_PHYS             0x00a00000UL
#define NG_GPI_SIZE             0x00060000UL
#define NG_GPI_EE               0x10000u        /* gpi.c: registers at (the block - ee offset) + offset */
#define NG_SMMU_PHYS            0x15000000UL
#define NG_STREAM_GPI           0xb6u           /* gpi_dma1's iommus: the rings and events */
#define NG_STREAM_QUP           0xa3u           /* qupv3_1's: the data */
#define NG_IOVA                 0x100000ull     /* dt: the addresses gpi_dma1 may be given (qup1_gpi_iommu_region) */
#define NG_SEID                 4u
#define NG_PROTO_SPI            1u              /* dt-bindings qcom-gpi.h QCOM_GPI_SPI, the dmas cell */
#define NG_PIN_FUNC_QUP         1u              /* pinctrl-tuna.c: gpio16-19 function 1 = qup1_se4_l0..l3 */

/* the GPII's registers, n the GPII, k the channel (0 TX, 1 RX) */
#define NG_CH_CNTXT(n, k, w)    (0x20000u + 0x4000u * (n) + 0x80u * (k) + 4u * (w))
#define NG_CH_QOS(n, k)         (0x2005cu + 0x4000u * (n) + 0x80u * (k))
#define NG_CH_SCRATCH(n, k, i)  (0x20060u + 0x4000u * (n) + 0x80u * (k) + 4u * (i))
#define NG_EV_CNTXT(n, w)       (0x21000u + 0x4000u * (n) + 4u * (w))
#define NG_CH_DB(n, k)          (0x22000u + 0x4000u * (n) + 0x8u * (k))
#define NG_EV_DB(n)             (0x22100u + 0x4000u * (n))
#define NG_CH_CMD(n)            (0x23008u + 0x4000u * (n))
#define NG_EV_CMD(n)            (0x23010u + 0x4000u * (n))
#define NG_TYPE_IRQ_MSK(n)      (0x23088u + 0x4000u * (n))
#define NG_SRC_CH_IRQ(n)        (0x23090u + 0x4000u * (n))
#define NG_SRC_EV_IRQ(n)        (0x23094u + 0x4000u * (n))
#define NG_SRC_CH_IRQ_CLR(n)    (0x230a0u + 0x4000u * (n))
#define NG_SRC_EV_IRQ_CLR(n)    (0x230a4u + 0x4000u * (n))
#define NG_IEOB_IRQ_CLR(n)      (0x230c0u + 0x4000u * (n))
#define NG_GLOB_IRQ_STTS(n)     (0x23100u + 0x4000u * (n))
#define NG_GLOB_IRQ_CLR(n)      (0x23110u + 0x4000u * (n))
#define NG_INTSET(n)            (0x23180u + 0x4000u * (n))
#define NG_ERROR_LOG(n)         (0x23200u + 0x4000u * (n))

#define NG_OP_ALLOCATE          0x00u
#define NG_OP_START             0x01u
#define NG_OP_STOP              0x02u
#define NG_OP_RESET             0x09u
#define NG_OP_DE_ALLOC          0x0au
#define NG_ST_NOT_ALLOCATED     0x0u
#define NG_ST_ALLOCATED         0x1u
#define NG_ST_STARTED           0x2u
#define NG_ST_STOPPED           0x3u

/* TRE dword 3 */
#define NG_TRE_TYPE(t)          ((uint32_t)(t) << 16)
#define NG_TRE_CHAIN            (1u << 0)
#define NG_TRE_IEOT             (1u << 9)
#define NG_TRE_LINK             (1u << 11)
#define NG_TRE_DMA              0x10u
#define NG_TRE_GO               0x20u
#define NG_TRE_CONFIG0          0x22u
#define NG_EV_XFER_COMPLETE     0x22u
#define NG_CODE_SUCCESS         1u
#define NG_CODE_EOT             2u
#define NG_CODE_EOB             4u

/* the memory: one physically contiguous piece; each ring aligned to its length (gpi.c); seen uncached */
#define NG_EV_OFF               0x0000u         /* 256 events of 16 bytes */
#define NG_EV_LEN               0x1000u
#define NG_TX_OFF               0x1000u         /* 64 TREs of 16 bytes */
#define NG_RX_OFF               0x1400u
#define NG_RING_LEN             0x0400u
#define NG_TXBUF_OFF            0x2000u
#define NG_RXBUF_OFF            0x3000u
#define NG_BUF_LEN              0x1000u
#define NG_MEM_LEN              0x4000u

static uint32_t nvt_spi_want = 0;               /* boot-arg touch_spi */
static uint32_t nvt_spi_show = 0;               /* boot-arg touch_spi_show: late, and each step named on the screen first */
/* boot-arg touch_spi_stage=N: only the first N steps (ng_step(); 0: the memory alone), then the GPIOs as before */
#define NG_STEPS                11u
static uint32_t nvt_spi_stage = NG_STEPS;
static uint32_t ng_stage_done;                  /* the last step passed, for the overlay */
#define NG_SHOW_AFTER_S         45u
#define NG_SHOW_US              3000000u
static bool nvt_hw;                             /* transfers through the engine now */
static char nvt_hw_why[48] = "off";             /* for the log and the overlay: what the bus is, or why not */
static uint32_t nvt_hw_us, nvt_hw_fails;        /* the last whole frame's transfer time; transfers that failed */

static vm_offset_t ng_gcc, ng_se, ng_wrap, ng_gpi, ng_smmu, ng_smmu_cb, ng_mem;
static uint64_t ng_phys;
static uint32_t ng_n;                           /* the GPII (boot-arg touch_spi_gpii) */
static uint32_t ng_clk_src, ng_clk_div;
static uint32_t ng_tx_wp, ng_rx_wp, ng_ev_rp, ng_ev_wp; /* offsets into their rings */
static bool ng_started;                         /* steps 1 to 7 done: the engine waits for the pins */
static bool ng_first_done;                      /* the first transfer's doorbells rung */
static bool ng_gave_up;                         /* (touch_spi_show) a step before that failed: why is in nvt_hw_why */
static bool ng_ready;                           /* (touch_spi_show) the touch thread may take the engine */

#ifndef NG_HOST_TEST
static inline uint32_t ng_rd(vm_offset_t base, uint32_t off) { uint32_t v = *(volatile uint32_t *)(base + off); __builtin_arm_dsb(0xf); return v; }
static inline void ng_wr(vm_offset_t base, uint32_t off, uint32_t v) { *(volatile uint32_t *)(base + off) = v; __builtin_arm_dsb(0xf); }
#endif
#define NG_G(off)               ((uint32_t)(off) - NG_GPI_EE)   /* a GPII register's offset in our mapping of the block */
static inline uint32_t ng_g_rd(uint32_t off) { return ng_rd(ng_gpi, NG_G(off)); }
static inline void ng_g_wr(uint32_t off, uint32_t v) { ng_wr(ng_gpi, NG_G(off), v); }

/* the rate an RCG gives from its configuration ([10:8] source: XO, GPLL0, -, -, -, -, GPLL0/2; [4:0] 2*div-1; [13:12] M/N) */
static uint32_t
ng_rcg_rate(uint32_t cfg, uint32_t m, uint32_t not_n_minus_m)
{
	static const uint32_t parent[8] = { NG_XO_HZ, 600000000u, 0, 0, 0, 0, 300000000u, 0 };
	uint64_t hz = parent[cfg >> 8 & 7];
	uint32_t divider = cfg & 0x1f;

	if (divider) {
		hz = hz * 2 / (divider + 1);
	}
	if (cfg >> 12 & 3) {
		uint32_t n = (~not_n_minus_m & 0xffff) + (m & 0xffff);

		if (n) {
			hz = hz * (m & 0xffff) / n;
		}
	}
	return (uint32_t)hz;
}

static void
ng_fail(const char *why)
{
	snprintf(nvt_hw_why, sizeof(nvt_hw_why), "%s", why);
}

/* step N is next: named (and with touch_spi_show left on the screen a while); false: it is beyond touch_spi_stage */
static bool
ng_step(uint32_t n, const char *name)
{
	ng_stage_done = n - 1;
	if (nvt_spi_stage < n) {
		snprintf(nvt_hw_why, sizeof(nvt_hw_why), "stopped after step %u", nvt_spi_stage);
		return false;
	}
	hakios_say("novatek: next: %u %s\n", n, name);
	if (nvt_spi_show && !ng_first_done) {
		nvt_sleep_us(NG_SHOW_US);
	}
	return true;
}

/* (an AHB or core branch under hardware control, bit 1, may read off while idle: vendor clk-branch.c does not wait for it) */
static bool
ng_branch_on(uint32_t cbcr)
{
	return !(cbcr >> 31) || (cbcr & 2) != 0;
}

/* the wrapper's clocks and the engine's own, voted on; the engine's rate (DFS level and divider) for 19.2 MHz */
static bool
ng_clocks(void)
{
	uint32_t os, ver, sclk = 0;
	const char *problem = hakios_rpmh_bcm_vote("QUP1", NG_CORE_VOTE);

	if (problem != NULL) {
		hakios_say("novatek: spi: no vote for the wrapper's bus clock: %s\n", problem);
	}
	ng_wr(ng_gcc, NG_GCC_VOTE, ng_rd(ng_gcc, NG_GCC_VOTE) | NG_VOTES);
	for (int i = 0; ; i++) {
		uint32_t m = ng_rd(ng_gcc, NG_M_AHB_CBCR), s = ng_rd(ng_gcc, NG_S_AHB_CBCR), se = ng_rd(ng_gcc, NG_SE_CBCR);
		uint32_t core = ng_rd(ng_gcc, NG_CORE_CBCR), core2x = ng_rd(ng_gcc, NG_CORE_2X_CBCR);

		if (ng_branch_on(m) && ng_branch_on(s) && ng_branch_on(core) && ng_branch_on(core2x) && !(se >> 31)) {
			break;
		}
		if (i > 1000) {
			snprintf(nvt_hw_why, sizeof(nvt_hw_why), "clocks off: ahb %u%u core %u%u se %u", m >> 31, s >> 31, core >> 31,
			    core2x >> 31, se >> 31);
			return false;
		}
		nvt_sleep_us(10);
	}
	ver = ng_rd(ng_wrap, 4);
	os = (ver >> 28 == 1 && (ver >> 16 & 0xfff) == 0) ? 2u : 1u;   /* spi-geni-qcom.c: QUP 1.0 oversamples twice */
	if (ng_rd(ng_gcc, NG_SE_RCG + NG_RCG_DFSR) & 1) {
		for (uint32_t l = 0; l < 8; l++) {
			uint32_t hz = ng_rcg_rate(ng_rd(ng_gcc, NG_SE_RCG + NG_RCG_PERF_CFG(l)), ng_rd(ng_gcc, NG_SE_RCG + NG_RCG_PERF_M(l)),
			    ng_rd(ng_gcc, NG_SE_RCG + NG_RCG_PERF_N(l)));

			if (hz >= NG_SPI_HZ * os && (sclk == 0 || hz < sclk)) {
				sclk = hz;
				ng_clk_src = l;
			}
		}
	} else {
		sclk = ng_rcg_rate(ng_rd(ng_gcc, NG_SE_RCG + 4), ng_rd(ng_gcc, NG_SE_RCG + 8), ng_rd(ng_gcc, NG_SE_RCG + 0xc));
		ng_clk_src = 0;
	}
	if (sclk == 0) {
		ng_fail("no clock rate for 19.2 MHz");
		return false;
	}
	ng_clk_div = (sclk + os * NG_SPI_HZ - 1) / (os * NG_SPI_HZ);
	ng_clk_div = ng_clk_div == 0 ? 1 : ng_clk_div > 0xfff ? 0xfff : ng_clk_div;
	hakios_say("novatek: spi: QUP %#x, source %u Hz (level %u), divider %u, x%u: %u Hz\n", ver, sclk, ng_clk_src, ng_clk_div, os,
	    sclk / (os * ng_clk_div));
	return true;
}

/* the match register that has STREAM already, or the highest free one but TAKEN; ~0u: none */
static uint32_t
ng_smmu_group(uint32_t groups, uint32_t stream, uint32_t taken)
{
	uint32_t smr, slot = ~0u;

	for (uint32_t n = 0; n < groups; n++) {
		smr = ng_rd(ng_smmu, SMMU_SMR(n));
		if ((smr >> 31) && ((smr ^ stream) & ~(smr >> 16) & 0x7fff) == 0) {
			return n;
		}
		if (!(smr >> 31) && n != taken) {
			slot = n;
		}
	}
	return slot;
}

/*
 * Both streams to a context bank of ours, whose tables show them NG_MEM_LEN at NG_IOVA and nothing else: as synaptics.c's
 * smmu_attach() (popsicle's touch) and sm8850_dsp.c's onyx_play_smmu_on() (this phone's microphones), from the top, as the
 * Wi-Fi and the sound take the lowest. A match register that covers a stream already is kept, only sent to the bank: a second
 * one for the same stream would be a conflict. What the SMMU does not keep is put back, and the engine is not used.
 */
static bool
ng_smmu_attach(void)
{
	static const uint32_t stream[2] = { NG_STREAM_GPI, NG_STREAM_QUP };
	uint32_t idr1, groups, banks, group[2], old_smr[2], old_s2cr[2], set = 0, bank = ~0u;
	bool used[256] = { false }, ok = false;
	volatile uint64_t *table;
	vm_offset_t page = 0, second, cb = 0;
	uint64_t root;

	ng_smmu = ml_io_map(NG_SMMU_PHYS, 0x2000);
	if (ng_smmu == 0 || kmem_alloc(kernel_map, &page, PAGE_SIZE, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) !=
	    KERN_SUCCESS) {
		ng_fail("the SMMU is not mapped");
		return false;
	}
	flush_dcache64((addr64_t)page, PAGE_SIZE, FALSE);       /* its zeros in memory: from now on only the uncached view */
	root = kvtophys(page);
	table = (volatile uint64_t *)ml_io_map_wcomb((vm_offset_t)root, 0x3000);
	if (table == NULL) {
		ng_fail("no page tables");
		return false;
	}
	/* level 1, 2 and 3, a page each; a page: attribute 0, read and write, inner shareable, accessed */
	table[NG_IOVA >> 30 & 3] = (root + 0x1000) | 3;
	table[0x200 + (NG_IOVA >> 21 & 0x1ff)] = (root + 0x2000) | 3;
	for (uint32_t off = 0; off < NG_MEM_LEN; off += 0x1000) {
		table[0x400 + ((NG_IOVA + off) >> 12 & 0x1ff)] = (ng_phys + off) | 3 | 1u << 6 | 3u << 8 | 1u << 10;
	}
	NG_DSB();

	lck_mtx_lock(&hakios_smmu_lock);
	idr1 = ng_rd(ng_smmu, SMMU_IDR1);
	groups = ng_rd(ng_smmu, SMMU_IDR0) & 0xff;
	banks = idr1 & 0xff;
	if ((idr1 >> 31) != 0 || (2u << (idr1 >> 28 & 7)) != 128 || (ng_rd(ng_smmu, SMMU_SCR0) & 1u << 3) != 0) {
		ng_fail("the SMMU is laid out otherwise");
		goto out;
	}
	for (uint32_t n = 0; n < groups; n++) {
		if (ng_rd(ng_smmu, SMMU_SMR(n)) >> 31) {
			used[ng_rd(ng_smmu, SMMU_S2CR(n)) & 0xff] = true;
		}
	}
	group[0] = ng_smmu_group(groups, stream[0], ~0u);
	group[1] = ng_smmu_group(groups, stream[1], group[0]);
	if (group[0] == ~0u || group[1] == ~0u) {
		ng_fail("no free SMMU match register");
		goto out;
	}
	for (uint32_t b = banks; b-- > 0 && bank == ~0u;) {
		if (!used[b]) {
			cb = ml_io_map(NG_SMMU_PHYS + (128 + b) * 0x1000ul, 0x1000);
			if (cb != 0 && !(ng_rd(cb, SMMU_CB_SCTLR) & 1)) {       /* (off: nobody translates through it) */
				bank = b;
			}
		}
	}
	if (bank == ~0u) {
		ng_fail("no free SMMU bank");
		goto out;
	}
	second = ng_smmu + 0x1000;
	ng_wr(cb, SMMU_CB_SCTLR, 0);
	ng_wr(second, SMMU_CBA2R(bank), SMMU_CBA2R_64_BIT);
	ng_wr(second, SMMU_CBAR(bank), SMMU_CBAR_STAGE_1);
	ng_wr(cb, SMMU_CB_TCR2, 7u << 15 | 2);                  /* 40 bits of physical address */
	ng_wr(cb, SMMU_CB_TTBR0, (uint32_t)root);
	ng_wr(cb, SMMU_CB_TTBR0 + 4, (uint32_t)(root >> 32));
	ng_wr(cb, SMMU_CB_TCR, 32 | 1u << 23);                  /* 32 bits of address, 4 KB pages, walks uncached */
	ng_wr(cb, SMMU_CB_MAIR0, 0x44);                         /* attribute 0: normal, uncached */
	ng_wr(cb, SMMU_CB_FSR, 0xffffffffu);
	ng_wr(cb, 0x618, 0);                                    /* TLBIALL */
	ng_wr(cb, SMMU_CB_TLBSYNC, 0);
	for (int i = 0; i < 1000 && (ng_rd(cb, SMMU_CB_TLBSTATUS) & 1); i++) {
		nvt_sleep_us(10);
	}
	ng_wr(cb, SMMU_CB_SCTLR, 1u << 0 | 1u << 1 | 1u << 2 | 1u << 5 | 1u << 6);      /* on; faults end, not stall */
	ok = (ng_rd(cb, SMMU_CB_SCTLR) & 1) && ng_rd(cb, SMMU_CB_TTBR0) == (uint32_t)root;
	for (; ok && set < 2; set++) {
		uint32_t g = group[set], smr;

		old_smr[set] = ng_rd(ng_smmu, SMMU_SMR(g));
		old_s2cr[set] = ng_rd(ng_smmu, SMMU_S2CR(g));
		smr = (old_smr[set] >> 31) ? old_smr[set] : 1u << 31 | stream[set];
		ng_wr(ng_smmu, SMMU_S2CR(g), bank);
		ng_wr(ng_smmu, SMMU_SMR(g), smr);
		ok = ng_rd(ng_smmu, SMMU_SMR(g)) == smr && (ng_rd(ng_smmu, SMMU_S2CR(g)) & 0x300ff) == bank;
		hakios_say("novatek: spi: SMMU stream %#x: match register %u (%#x, s2cr %#x before) to bank %u%s\n", stream[set], g,
		    old_smr[set], old_s2cr[set], bank, ok ? "" : ": NOT TAKEN");
	}
	if (!ok) {
		while (set-- > 0) {
			ng_wr(ng_smmu, SMMU_SMR(group[set]), old_smr[set]);
			ng_wr(ng_smmu, SMMU_S2CR(group[set]), old_s2cr[set]);
		}
		ng_wr(cb, SMMU_CB_SCTLR, 0);
		ng_fail("the SMMU does not take our bank");
		goto out;
	}
	ng_smmu_cb = cb;
out:
	lck_mtx_unlock(&hakios_smmu_lock);
	return ok;
}

/* a command to a channel (or to the event ring: chid ~0u) and the state it is to leave it in */
static bool
ng_cmd(uint32_t op, uint32_t chid, uint32_t want)
{
	bool ev = chid == ~0u;
	uint32_t state = 0;

	ng_g_wr(ev ? NG_EV_CMD(ng_n) : NG_CH_CMD(ng_n), op << 24 | (ev ? 0u : chid));
	for (int i = 0; i < 2500; i++) {        /* (250 ms, gpi.c's CMD_TIMEOUT_MS) */
		state = ng_g_rd(ev ? NG_EV_CNTXT(ng_n, 0) : NG_CH_CNTXT(ng_n, chid, 0)) >> 20 & 0xf;
		if (state == want) {
			ng_g_wr(NG_SRC_CH_IRQ_CLR(ng_n), ng_g_rd(NG_SRC_CH_IRQ(ng_n)));
			ng_g_wr(NG_SRC_EV_IRQ_CLR(ng_n), ng_g_rd(NG_SRC_EV_IRQ(ng_n)));
			return true;
		}
		nvt_sleep_us(100);
	}
	snprintf(nvt_hw_why, sizeof(nvt_hw_why), "gpii %u: command %#x to %s: state %u, not %u", ng_n, op, ev ? "ev" : chid ? "rx" : "tx",
	    state, want);
	return false;
}

/* a place in the memory, as the DMA engine addresses it */
static inline uint32_t ng_io(uint32_t off) { return (uint32_t)NG_IOVA + off; }
static inline uint32_t ng_ch_state(uint32_t k) { return ng_g_rd(NG_CH_CNTXT(ng_n, k, 0)) >> 20 & 0xf; }
static inline uint32_t ng_ev_state(void) { return ng_g_rd(NG_EV_CNTXT(ng_n, 0)) >> 20 & 0xf; }

/* the GPII as nobody uses it (an earlier kernel's or the firmware's channels ended first), and its event ring */
static bool
ng_ring_up(void)
{
	for (uint32_t k = 0; k < 2; k++) {
		if (ng_ch_state(k) == NG_ST_STARTED && !ng_cmd(NG_OP_STOP, k, NG_ST_STOPPED)) {
			return false;
		}
		if (ng_ch_state(k) != NG_ST_NOT_ALLOCATED &&
		    (!ng_cmd(NG_OP_RESET, k, NG_ST_ALLOCATED) || !ng_cmd(NG_OP_DE_ALLOC, k, NG_ST_NOT_ALLOCATED))) {
			return false;
		}
	}
	if (ng_ev_state() != NG_ST_NOT_ALLOCATED &&
	    (!ng_cmd(NG_OP_RESET, ~0u, NG_ST_ALLOCATED) || !ng_cmd(NG_OP_DE_ALLOC, ~0u, NG_ST_NOT_ALLOCATED))) {
		return false;
	}
	/* the interrupts as gpi.c sets them: nothing listens, but the engine is told to raise them */
	ng_g_wr(NG_TYPE_IRQ_MSK(ng_n), 0x4f);
	ng_g_wr(NG_INTSET(ng_n), 1);
	ng_g_wr(NG_ERROR_LOG(ng_n), 0);
	if (!ng_cmd(NG_OP_ALLOCATE, ~0u, NG_ST_ALLOCATED)) {
		return false;
	}
	ng_g_wr(NG_EV_CNTXT(ng_n, 0), 16u << 24 | 1u << 16 | 0x2u);     /* 16-byte elements, interrupt type IRQ, GPI events */
	ng_g_wr(NG_EV_CNTXT(ng_n, 1), NG_EV_LEN);
	ng_g_wr(NG_EV_CNTXT(ng_n, 2), ng_io(NG_EV_OFF));
	ng_g_wr(NG_EV_CNTXT(ng_n, 3), 0);
	ng_g_wr(NG_EV_DB(ng_n) + 4, 0);
	ng_g_wr(NG_EV_CNTXT(ng_n, 8), 0);
	for (uint32_t w = 10; w <= 13; w++) {
		ng_g_wr(NG_EV_CNTXT(ng_n, w), 0);
	}
	ng_ev_rp = 0;
	ng_ev_wp = NG_EV_LEN - 16;
	ng_g_wr(NG_EV_DB(ng_n), ng_io(NG_EV_OFF + ng_ev_wp));
	return true;
}

/* its two channels: allocated, their contexts written, started */
static bool
ng_channels_up(void)
{
	for (uint32_t k = 0; k < 2; k++) {
		uint32_t ring = k ? NG_RX_OFF : NG_TX_OFF;

		if (!ng_cmd(NG_OP_ALLOCATE, k, NG_ST_ALLOCATED)) {
			return false;
		}
		/* 16-byte elements, event ring 0, TX out (1) / RX in (0), GPI protocol (2) */
		ng_g_wr(NG_CH_CNTXT(ng_n, k, 0), 16u << 24 | (k ? 0u : 1u) << 3 | 0x2u);
		ng_g_wr(NG_CH_CNTXT(ng_n, k, 1), NG_RING_LEN);
		ng_g_wr(NG_CH_CNTXT(ng_n, k, 2), ng_io(ring));
		ng_g_wr(NG_CH_CNTXT(ng_n, k, 3), 0);
		ng_g_wr(NG_CH_DB(ng_n, k) + 4, 0);
		ng_g_wr(NG_CH_SCRATCH(ng_n, k, 0), (k ? 0u : 1u) << 16 | NG_PROTO_SPI << 4 | NG_SEID);  /* the pair, SPI, SE 4 */
		for (uint32_t i = 1; i <= 3; i++) {
			ng_g_wr(NG_CH_SCRATCH(ng_n, k, i), 0);
		}
		ng_g_wr(NG_CH_QOS(ng_n, k), 1);
	}
	ng_tx_wp = ng_rx_wp = 0;
	for (uint32_t k = 0; k < 2; k++) {
		if (!ng_cmd(NG_OP_START, k, NG_ST_STARTED)) {
			return false;
		}
	}
	return true;
}

/* the engine in GPI mode (qcom-geni-se.c geni_se_init(), geni_se_select_gpi_mode()) */
static void
ng_se_gpi_mode(void)
{
	uint32_t depth = ng_rd(ng_se, 0xe24) >> 16 & 0x3f;      /* SE_HW_PARAM_0: the FIFO's words */

	ng_wr(ng_se, 0xe18, 0);                                 /* SE_GSI_EVENT_EN */
	ng_wr(ng_se, 0x618, 0xffffffffu);                       /* GENI_M_IRQ_CLEAR */
	ng_wr(ng_se, 0x648, 0xffffffffu);                       /* GENI_S_IRQ_CLEAR */
	ng_wr(ng_se, 0xc44, 0xffffffffu);                       /* SE_DMA_TX_IRQ_CLR */
	ng_wr(ng_se, 0xd44, 0xffffffffu);                       /* SE_DMA_RX_IRQ_CLR */
	/* geni_se_init(): the clock gates, the outputs, the watermarks; spi_geni_init(): the chip select is not toggled */
	ng_wr(ng_se, 0x028, ng_rd(ng_se, 0x028) | 0x7f);        /* GENI_CGC_CTRL */
	ng_wr(ng_se, 0xe30, ng_rd(ng_se, 0xe30) | 0xf);         /* SE_DMA_GENERAL_CFG */
	ng_wr(ng_se, 0x024, 0x7f);                              /* GENI_OUTPUT_CTRL */
	ng_wr(ng_se, 0x020, 1);                                 /* GENI_FORCE_DEFAULT_REG */
	if (depth >= 4) {
		ng_wr(ng_se, 0x810, depth - 3);                 /* RX watermark, ready for receive */
		ng_wr(ng_se, 0x814, depth - 2);
	}
	ng_wr(ng_se, 0x25c, ng_rd(ng_se, 0x25c) & ~2u);         /* SE_SPI_TRANS_CFG: CS_TOGGLE */
	ng_wr(ng_se, 0xe1c, 0);                                 /* SE_IRQ_EN */
	ng_wr(ng_se, 0x614, ng_rd(ng_se, 0x614) & ~(1u << 0 | 1u << 26 | 1u << 27 | 1u << 30));   /* M_IRQ_EN: done, watermarks */
	ng_wr(ng_se, 0x258, 1);                                 /* GENI_DMA_MODE_EN */
	ng_wr(ng_se, 0xe18, ng_rd(ng_se, 0xe18) | 0xf);         /* SE_GSI_EVENT_EN: DMA RX/TX, M and S events */
}

/* the four lines to the engine (function 1), or back to GPIOs (nvt_spi_init) */
static void
ng_pins_to_engine(void)
{
	static const uint32_t pins[4] = { NVT_PIN_MISO, NVT_PIN_MOSI, NVT_PIN_CLK, NVT_PIN_CS };

	nvt_set(NVT_PIN_CS, true);
	for (uint32_t i = 0; i < 4; i++) {
		uint32_t cfg = (pins[i] == NVT_PIN_MISO ? NVT_CFG_PULL_UP : 0u) | NG_PIN_FUNC_QUP << 2 | NVT_CFG_DRIVE_6MA;

		if (nvt_rd(NVT_GPIO_CFG(pins[i])) & NVT_CFG_EGPIO_PRESENT) {
			cfg |= NVT_CFG_EGPIO_ENABLE;
		}
		nvt_wr(NVT_GPIO_CFG(pins[i]), cfg);
	}
}

static void
ng_put_tre(uint32_t ring, uint32_t *wp, uint32_t d0, uint32_t d1, uint32_t d2, uint32_t d3)
{
	volatile uint32_t *t = (volatile uint32_t *)(ng_mem + ring + *wp);

	t[0] = d0;
	t[1] = d1;
	t[2] = d2;
	t[3] = d3;
	*wp = (*wp + 16) % NG_RING_LEN;
}

/* the memory is seen uncached: whole words, each read or written once */
static void
ng_copy_out(uint32_t off, const uint8_t *from, uint32_t length)
{
	volatile uint64_t *to = (volatile uint64_t *)(ng_mem + off);

	for (uint32_t i = 0; i < length; i += 8) {
		uint64_t w = 0;

		if (from != NULL) {
			memcpy(&w, from + i, length - i < 8 ? length - i : 8);
		}
		to[i / 8] = w;
	}
}

static void
ng_copy_in(uint8_t *to, uint32_t off, uint32_t length)
{
	volatile uint64_t *from = (volatile uint64_t *)(ng_mem + off);

	for (uint32_t i = 0; i < length; i += 8) {
		uint64_t w = from[i / 8];

		memcpy(to + i, &w, length - i < 8 ? length - i : 8);
	}
}

static inline bool
ng_code_good(uint32_t code)
{
	return code == NG_CODE_SUCCESS || code == NG_CODE_EOT || code == NG_CODE_EOB;
}

/* a transfer did not end as it should: what the engine and the SMMU say of it (kept short: it is shown on the screen) */
static bool
ng_xfer_failed(const char *what, uint32_t code)
{
	uint32_t fsr = ng_smmu_cb != 0 ? ng_rd(ng_smmu_cb, SMMU_CB_FSR) : 0;

	snprintf(nvt_hw_why, sizeof(nvt_hw_why), "%s %x st%u%u log%x fsr%x", what, code, ng_ch_state(0), ng_ch_state(1),
	    ng_g_rd(NG_ERROR_LOG(ng_n)), fsr);
	hakios_say("novatek: spi: gpii %u: %s; read pointers tx %#x rx %#x events %#x; smmu fault %#x at %#x\n", ng_n, nvt_hw_why,
	    ng_g_rd(NG_CH_CNTXT(ng_n, 0, 4)), ng_g_rd(NG_CH_CNTXT(ng_n, 1, 4)), ng_g_rd(NG_EV_CNTXT(ng_n, 4)), fsr,
	    ng_smmu_cb != 0 ? ng_rd(ng_smmu_cb, SMMU_CB_FAR) : 0);
	return false;
}

/* One transfer through the engine, the chip selected throughout: LENGTH bytes out (zeros without TX) and as many in. */
static bool
ng_xfer(const uint8_t *tx, uint8_t *rx, uint32_t length)
{
	uint32_t expect_us = length * 8u / (NG_SPI_HZ / 1000000u) + 1u, rx_tre;
	bool tx_done = false, rx_done = false;
	uint64_t start, deadline, ns;

	if (!ng_started || length == 0 || length > NG_BUF_LEN) {
		ng_fail("no such transfer");
		return false;
	}
	ng_copy_out(NG_TXBUF_OFF, tx, length);
	/* RX first (spi-geni-qcom.c submits and issues it before TX): one DMA TRE */
	rx_tre = ng_io(NG_RX_OFF + ng_rx_wp);
	ng_put_tre(NG_RX_OFF, &ng_rx_wp, ng_io(NG_RXBUF_OFF), 0, length, NG_TRE_TYPE(NG_TRE_DMA) | NG_TRE_IEOT);
	/* TX: CONFIG0 (8-bit words, mode 0, packed both ways, the clock), GO (full duplex, CS 0, so many in), DMA (end of transfer) */
	ng_put_tre(NG_TX_OFF, &ng_tx_wp, (8u - 4u) | 1u << 24 | 1u << 25, 0, ng_clk_div | ng_clk_src << 16,
	    NG_TRE_TYPE(NG_TRE_CONFIG0) | NG_TRE_CHAIN);
	ng_put_tre(NG_TX_OFF, &ng_tx_wp, 3u, 0, length, NG_TRE_TYPE(NG_TRE_GO) | NG_TRE_CHAIN | NG_TRE_LINK);
	ng_put_tre(NG_TX_OFF, &ng_tx_wp, ng_io(NG_TXBUF_OFF), 0, length, NG_TRE_TYPE(NG_TRE_DMA) | NG_TRE_IEOT);
	NG_DSB();       /* (in memory before the engine is told to look) */
	if (!ng_first_done && !ng_step(9, "receive doorbell")) {
		return false;
	}
	start = mach_absolute_time();
	ng_g_wr(NG_CH_DB(ng_n, 1), ng_io(NG_RX_OFF + ng_rx_wp));
	if (!ng_first_done) {
		if (!ng_step(10, "send doorbell")) {
			return false;
		}
		start = mach_absolute_time();
	}
	ng_g_wr(NG_CH_DB(ng_n, 0), ng_io(NG_TX_OFF + ng_tx_wp));

	/* the wait: asleep for what the bus takes, then looking at the event ring every 20 us; 20 ms at most */
	if (expect_us > 60) {
		nvt_sleep_us(expect_us - 30);
	}
	clock_interval_to_deadline(20, NSEC_PER_MSEC, &deadline);
	for (;;) {
		bool late = mach_absolute_time() > deadline;    /* (before the look: one more after the last sleep, however long) */
		uint32_t hw = ng_g_rd(NG_EV_CNTXT(ng_n, 4)) - ng_io(NG_EV_OFF);
		bool any = false;

		if (hw >= NG_EV_LEN || (hw & 15) != 0) {
			return ng_xfer_failed("event ring at", hw);
		}
		for (; ng_ev_rp != hw; any = true) {
			volatile uint32_t *e = (volatile uint32_t *)(ng_mem + NG_EV_OFF + ng_ev_rp);
			uint32_t d0 = e[0], code = e[2] >> 24, d3 = e[3];

			ng_ev_rp = (ng_ev_rp + 16) % NG_EV_LEN;
			ng_ev_wp = (ng_ev_wp + 16) % NG_EV_LEN;
			if ((d3 >> 16 & 0xff) != NG_EV_XFER_COMPLETE) {
				continue;
			}
			if (!ng_code_good(code)) {
				return ng_xfer_failed(d3 >> 24 ? "rx code" : "tx code", code);
			}
			if ((d3 >> 24) == 0) {
				tx_done = true;
			} else if (d0 == rx_tre) {
				rx_done = true;         /* (this transfer's own: the last one's may come late) */
			}
		}
		if (any) {
			ng_g_wr(NG_EV_DB(ng_n), ng_io(NG_EV_OFF + ng_ev_wp));
		}
		/* the RX channel is through with our TRE, too, once its read pointer has passed it */
		rx_done = rx_done || (tx_done && ng_g_rd(NG_CH_CNTXT(ng_n, 1, 4)) == ng_io(NG_RX_OFF + ng_rx_wp));
		if (tx_done && rx_done) {
			break;
		}
		if (ng_g_rd(NG_GLOB_IRQ_STTS(ng_n)) & 1) {
			ng_g_wr(NG_GLOB_IRQ_CLR(ng_n), ng_g_rd(NG_GLOB_IRQ_STTS(ng_n)));
			return ng_xfer_failed("error", 0);
		}
		if (late) {
			return ng_xfer_failed("no end", (uint32_t)tx_done << 4 | rx_done);
		}
		nvt_sleep_us(20);
	}
	NG_DSB();
	if (rx != NULL) {
		ng_copy_in(rx, NG_RXBUF_OFF, length);
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - start, &ns);
	if (length > 256) {
		nvt_hw_us = (uint32_t)(ns / 1000);
	}
	if (!ng_first_done) {
		bool on = ng_step(11, "compare with software");

		ng_first_done = true;
		return on;
	}
	return true;
}

/* The memory and the steps that leave the bus alone, once: false, and the reason in nvt_hw_why, when the engine cannot be used. */
static bool
ng_prepare(void)
{
	vm_offset_t page = 0;

	if (ng_started) {
		return true;
	}
	ng_gcc = ml_io_map(NG_GCC_PHYS, NG_GCC_SIZE);
	ng_se = ml_io_map(NG_SE_PHYS, 0x4000);
	ng_wrap = ml_io_map(NG_WRAP_PHYS, 0x1000);
	ng_gpi = ml_io_map(NG_GPI_PHYS, NG_GPI_SIZE);
	if (ng_gcc == 0 || ng_se == 0 || ng_wrap == 0 || ng_gpi == 0) {
		ng_fail("registers not mapped");
		return false;
	}
	/* (one page of the kernel's, 16 KB, is one piece of memory) */
	if (PAGE_SIZE < NG_MEM_LEN || kmem_alloc(kernel_map, &page, PAGE_SIZE, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		ng_fail("no memory for the rings");
		return false;
	}
	flush_dcache64((addr64_t)page, PAGE_SIZE, FALSE);       /* its zeros in memory: from now on only the uncached view */
	ng_phys = kvtophys(page);
	ng_mem = ml_io_map_wcomb((vm_offset_t)ng_phys, NG_MEM_LEN);
	if (ng_mem == 0) {
		ng_fail("no uncached memory");
		return false;
	}
	if (!ng_step(1, "clocks") || !ng_clocks() || !ng_step(2, "engine registers")) {
		return false;
	}
	{
		uint32_t firmware = ng_rd(ng_se, 0x068);        /* GENI_FW_REVISION_RO: protocol 1 = SPI */

		hakios_say("novatek: spi: SE4 firmware %#x, fifo %s\n", firmware, (ng_rd(ng_se, 0x064) & 1) ? "closed" : "open");
		if ((firmware >> 8 & 0xff) != 1) {
			ng_fail("SE4 has no SPI firmware");
			return false;
		}
	}
	if (!ng_step(3, "DMA registers")) {
		return false;
	}
	hakios_say("novatek: spi: gpii %u as found: event ring %u, channels %u %u\n", ng_n, ng_ev_state(), ng_ch_state(0), ng_ch_state(1));
	if (!ng_step(4, "SMMU") || !ng_smmu_attach() || !ng_step(5, "event ring") || !ng_ring_up() ||
	    !ng_step(6, "channels") || !ng_channels_up() || !ng_step(7, "engine to DMA mode")) {
		return false;
	}
	ng_se_gpi_mode();
	ng_started = true;
	ng_stage_done = 7;
	return true;
}

#ifndef NG_HOST_TEST
/* touch_spi_show=1: the steps that leave the bus alone, late and slowly, beside the touch thread; that one does the rest */
static void
ng_show_thread(void *param __unused, wait_result_t res __unused)
{
	for (uint32_t s = 0; s < NG_SHOW_AFTER_S; s++) {
		nvt_sleep_us(1000000);
	}
	if (ng_prepare()) {
		__atomic_store_n(&ng_ready, true, __ATOMIC_RELEASE);
	} else {
		hakios_say("novatek: dma: off: %s\n", nvt_hw_why);
		ng_gave_up = true;
	}
}
#endif

/* the bus back to the GPIOs, and why */
static void
nvt_hw_off(const char *why)
{
	if (nvt_hw) {
		nvt_hw = false;
		nvt_spi_init();         /* (function 0 again on the four pins) */
		if (why != NULL) {
			ng_fail(why);
		}
		hakios_say("novatek: dma: off: %s\n", nvt_hw_why);
	}
}

/*
 * The engine takes the bus (touch_spi=1): what the firmware's info block reads over the GPIOs must read the same through
 * the engine, else the GPIOs keep it.
 */
static void
nvt_hw_try(void)
{
	uint8_t sw[10] = { 0 }, hw[10] = { 0 };
	bool same = false;

	if (!nvt_spi_want || nvt_hw || nvt_hw_fails != 0 || (nvt_spi_show && !__atomic_load_n(&ng_ready, __ATOMIC_ACQUIRE))) {
		return;
	}
	nvt_cached_page = 0xffffffffu;
	nvt_set_page(NVT_FW_INFO);
	nvt_tx[0] = (uint8_t)(NVT_FW_INFO & 0x7f);
	bzero(nvt_tx + 1, sizeof(sw));
	nvt_xfer(nvt_tx, sw, sizeof(sw));
	if (!ng_prepare() || !ng_step(8, "pins to the engine")) {
		nvt_hw_fails++;
		nvt_cached_page = 0xffffffffu;
		hakios_say("novatek: dma: off: %s\n", nvt_hw_why);
		return;
	}
	ng_pins_to_engine();
	nvt_hw = true;
	nvt_cached_page = 0xffffffffu;
	nvt_set_page(NVT_FW_INFO);
	if (nvt_hw && ng_xfer(nvt_tx, hw, sizeof(hw))) {
		/* (as nvt_fw_alive(): the version and its complement; then the grid's 18 x 39) */
		same = memcmp(sw + 2, hw + 2, 4) == 0 && (uint8_t)(hw[2] + hw[3]) == 0xff && hw[2] != 0 && hw[2] != 0xff;
		if (!same) {
			snprintf(nvt_hw_why, sizeof(nvt_hw_why), "read %02x%02x%02x%02x, not %02x%02x%02x%02x", hw[2], hw[3], hw[4],
			    hw[5], sw[2], sw[3], sw[4], sw[5]);
		}
	}
	if (!same) {
		nvt_hw_fails++;
		nvt_hw_off(NULL);
		nvt_cached_page = 0xffffffffu;
		return;
	}
	ng_stage_done = NG_STEPS;
	nvt_cached_page = 0xffffffffu;
	snprintf(nvt_hw_why, sizeof(nvt_hw_why), "gpii %u", ng_n);
	hakios_say("novatek: dma: works\n");
	hakios_say("novatek: spi: GPI DMA (gpii %u, %u Hz), firmware info %02x %02x read the same both ways%s\n", ng_n,
	    NG_SPI_HZ, hw[2], hw[3], memcmp(sw + 6, hw + 6, 4) == 0 ? "" : " (the four bytes after it not)");
}

/* a whole THP frame (or, with a sequence number to compare, its header first) through the engine; false: not read */
static bool
nvt_read_thp_hw(uint32_t address, uint8_t *out, uint32_t frame_bytes, bool have_seq, uint16_t last_seq, bool *same_seq_out)
{
	if (frame_bytes + 2 > NVT_XFER_MAX) {
		return false;
	}
	nvt_set_page(address);
	if (!nvt_hw) {
		return false;
	}
	bzero(nvt_tx, frame_bytes + 2);
	nvt_tx[0] = (uint8_t)(address & 0x7f);
	out[0] = nvt_tx[0];
	if (have_seq) {
		if (!ng_xfer(nvt_tx, nvt_rx, 18)) {
			goto lost;
		}
		memcpy(out + 1, nvt_rx + 2, 16);
		if (out[1] == 0xa5 && out[2] == 0x5c && (uint16_t)(out[3] | (uint16_t)out[4] << 8) == last_seq) {
			*same_seq_out = true;
			return true;
		}
	}
	if (!ng_xfer(nvt_tx, nvt_rx, frame_bytes + 2)) {
		goto lost;
	}
	memcpy(out + 1, nvt_rx + 2, frame_bytes);
	return true;
lost:
	nvt_hw_fails++;
	nvt_hw_off(NULL);
	return false;
}
