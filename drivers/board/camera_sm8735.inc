/*
 * SM8735 (POCO F7 / onyx) CamSS 980 camera backend for ios-hyper (/dev/hakios-camera).
 * Included by drivers/board/camera_sm8850.c when soc == "sm8735".
 *
 * Sensors:
 *   - DARWIN_BACK  (sensor 1): Rear Wide Sony IMX882 / LYT-600 (4096x3072 RAW10, 3-trio C-PHY on CSIPHY3)
 *   - DARWIN_FRONT (sensor 2): Front OmniVision OV20B40 (2592x1458 RAW10, 4-lane D-PHY on CSIPHY4)
 *   - sensor 3:                Rear Ultra Wide OmniVision OV08F (3264x2448 RAW10, 2-lane D-PHY on CSIPHY2)
 *
 * The sensor tables, power sequences, exposure registers and PHY tables are the phone's own (its sensor module files
 * and camera.ko); tools/ios-hyper/onyx/camera-tables.py makes the PHY's and the OV08F's.
 *
 * Hardware map (SM8735 / tuna CamSS 980):
 *   MCLKCC 0x01760000, CAMCC 0x0ade0000, CAM_CRM 0x0adcb000, CAM_CPAS 0x0ac04000,
 *   CSID-lite0 / VFE-lite0 0x0ad6d000, CSIPHY2 0x0adad000, CSIPHY3 0x0adaf000, CSIPHY4 0x0adb1000,
 *   APPS SMMU 0x15000000 (SID 0x1c00, a context bank of our own), RSC 0x17a20000.
 */

#include "camera_onyx_ov20b40.h"
#include "camera_onyx_imx882.h"

extern lck_mtx_t hakios_smmu_lock;
extern kern_return_t thread_wakeup(event_t event);
extern kern_return_t thread_terminate(thread_t thread);

#define ONYX_RSC_PHYS               0x17a20000UL
#define ONYX_CAMCC_PHYS             0x0ade0000UL
#define ONYX_CAMCC_SIZE             0x00020000UL
#define ONYX_CAM_CRM_PHYS           0x0adcb000UL
#define ONYX_CAM_CRM_SIZE           0x00005000UL
#define ONYX_CPAS_PHYS              0x0ac04000UL
#define ONYX_CAMNOC_RT_PHYS         0x0ad90000UL
#define ONYX_CAMNOC_RT_SIZE         0x00009000UL
#define ONYX_CSID_LITE0_PHYS        0x0ad6d000UL
#define ONYX_CSID_LITE0_SIZE        0x00002800UL
#define ONYX_CSIPHY_PHYS(n)         (0x0ada9000UL + 0x2000UL * (n))
#define ONYX_GCC_CAM_SF_AXI         0x26024u
#define ONYX_GCC_CAM_XO             0x26034u

#define ONYX_CAMCC_FAST_AHB_CMD     0x100dcu
#define ONYX_CAMCC_SLOW_AHB_CMD     0x10100u
/* (camcc-tuna.ko: csi2phytimer 0x10044, csi3 0x10064, csi4 0x10084) */
#define ONYX_CAMCC_PHY_TIMER_CMD(n) (0x10004u + 0x20u * (n))
#define ONYX_CAMCC_PHY_TIMER_CBCR(n) (0x1001cu + 0x20u * (n))
#define ONYX_CAMCC_PHY_RX_CBCR(n)   (0x10020u + 0x20u * (n))
#define ONYX_CAMCC_IFE_LITE_CMD     0x11150u
#define ONYX_CAMCC_IFE_LITE_CBCR    0x11168u
#define ONYX_CAMCC_CAMNOC_IFE_CBCR  0x11178u
#define ONYX_CAMCC_IFE_CSID_CMD     0x1117cu
#define ONYX_CAMCC_IFE_CSID_CBCR    0x11194u
#define ONYX_CAMCC_IFE_CPHY_CBCR    0x111a4u
#define ONYX_CAMCC_IFE_AHB_CBCR     0x111a8u
#define ONYX_CAMCC_CAMNOC_RT_CMD    0x112e8u
#define ONYX_CAMCC_CAMNOC_RT_CBCR   0x11300u
#define ONYX_CAMCC_CAMNOC_NRT_CBCR  0x11310u    /* (this and the next from Linux's camcc-sm8750.c, whose others are this phone's) */
#define ONYX_CAMCC_QDSS_XO_CBCR     0x11348u
#define ONYX_CAMCC_CAMNOC_DCD_XO    0x11320u
#define ONYX_CAMCC_CAMNOC_XO        0x11324u
#define ONYX_CAMCC_TITAN_GDSC       0x1134cu
#define ONYX_CAMCC_CORE_AHB_CBCR    0x11360u
#define ONYX_CAMCC_XO_CBCR          0x1137cu
#define ONYX_CAMCC_SLEEP_CBCR       0x11398u
#define ONYX_CAMCC_CPAS_FAHB_CBCR   0x1139cu
#define ONYX_CAMCC_CPAS_AHB_CBCR    0x113acu
#define ONYX_CAMCC_DRV_XO_CBCR      0x113c0u
#define ONYX_CAMCC_DRV_AHB_CBCR     0x113c4u

#define ONYX_CAM_CRM_C              0x2600u
#define ONYX_CAM_CRM_COMMON         0x4d00u
#define ONYX_CAM_CRM_RX_SW          (0x11cu + 7u * 0x20u)
#define ONYX_CAM_CRM_RX_IRQ         (ONYX_CAM_CRM_RX_SW + 0x10u)
#define ONYX_CAM_CRM_RT_SW          0x21cu
#define ONYX_CAM_CRM_RT_IRQ         0x24cu

#define ONYX_CAM980_RESET_CFG       0x00cu
#define ONYX_CAM980_RESET_CMD       0x010u
#define ONYX_CAM980_IRQ_CMD         0x014u
#define ONYX_CAM980_RUP_AUP         0x018u
#define ONYX_CAM980_TOP_STATUS      0x07cu
#define ONYX_CAM980_TOP_MASK        0x080u
#define ONYX_CAM980_TOP_CLEAR       0x084u
#define ONYX_CAM980_BUF_STATUS      0x08cu
#define ONYX_CAM980_BUF_MASK        0x090u
#define ONYX_CAM980_BUF_CLEAR       0x094u
#define ONYX_CAM980_RX_STATUS       0x09cu
#define ONYX_CAM980_RX_MASK         0x0a0u
#define ONYX_CAM980_RX_CLEAR        0x0a4u
#define ONYX_CAM980_PATH_STATUS     0x0ecu
#define ONYX_CAM980_PATH_MASK       0x0f0u
#define ONYX_CAM980_PATH_CLEAR      0x0f4u
#define ONYX_CAM980_RX_CFG0         0x200u
#define ONYX_CAM980_RX_CFG1         0x204u
/* (cam_ife_csid_lite_980_csi2_reg_info of camera.ko: which headers are kept, and the ones kept) */
#define ONYX_CAM980_RX_CAPTURE      0x208u
#define ONYX_CAM980_RX_UNMAP_HDR    0x210u
#define ONYX_CAM980_RX_LONG_HDR     0x220u
#define ONYX_CAM980_RX_PACKETS      0x240u
#define ONYX_CAM980_RX_CRC_ERRORS   0x248u
#define ONYX_CAM980_PATH_CFG0       0x500u
#define ONYX_CAM980_PATH_CTRL       0x504u
#define ONYX_CAM980_PATH_CFG1       0x510u
#define ONYX_CAM980_PATH_OVF        0x514u
#define ONYX_CAM980_WM_CFG          0x1700u
#define ONYX_CAM980_WM_ADDR         0x1704u
#define ONYX_CAM980_WM_FRAME_INCR   0x1708u
#define ONYX_CAM980_WM_IMG_CFG0     0x170cu
#define ONYX_CAM980_WM_IMG_CFG1     0x1710u
#define ONYX_CAM980_WM_IMG_CFG2     0x1714u
#define ONYX_CAM980_WM_PACKER       0x1718u
#define ONYX_CAM980_WM_IRQ_PERIOD   0x1730u
#define ONYX_CAM980_WM_IRQ_PATTERN  0x1734u
#define ONYX_CAM980_WM_PREFETCH     0x1760u
#define ONYX_CAM980_WM_PREF_MASK    0x1764u
#define ONYX_CAM980_WM_ADDR_CFG     0x1770u
#define ONYX_CAM980_BUF_DONE        0x1fu   /* a bit per output group: RDI 0 is group 1, and nothing else runs here */
#define ONYX_CAM980_BUS_CLEAR       0x1260u
#define ONYX_CAM980_BUS_VIOLATION   0x1264u
#define ONYX_CAM980_BUS_OVERFLOW    0x1268u
#define ONYX_CAM980_BUS_SIZE        0x1270u /* a line or a frame of another size than the writer was told */
#define ONYX_CAM980_WM_TAKEN_ADDR   0x1790u /* the address (>> 8) the writer took last: of the frame it writes, or has just written */

struct onyx_phy_reg {
	uint16_t off;
	uint8_t val, param;             /* param: 1 as it is, 4 / 8 the settle count's low / high byte, 64 skew calibration */
	uint16_t delay_us;
};

struct onyx_reg8 {
	uint8_t reg, val;
	uint16_t delay_us;
};

#include "camera_onyx_phy.h"
#include "camera_onyx_ov08f.h"
#include "camera_onyx_modes.h"

/* a step of a sensor's power sequence: a supply (its name in the command database), a pin, the reset pin, or the clock */
struct onyx_power_step {
	enum { P_RAIL, P_PIN, P_RESET, P_MCLK } what;
	const char *rail;
	uint16_t value;                 /* mV (0: off); the pin's number */
	uint8_t on, delay_ms;
};

#define ONYX_POWER_STEPS 7

struct onyx_cam_mode {
	uint32_t ios_id;                /* 1 = back wide IMX882, 2 = front OV20B40, 3 = back ultra wide OV08F */
	const char *name;
	const char *chip;
	bool cphy;
	uint8_t phy, lane_enable;
	const struct onyx_phy_reg *phy_regs;
	uint16_t phy_count;
	unsigned sda, scl, reset, mclk_pin, mclk;
	uint8_t addr;
	uint32_t width, height, stride, bayer, black;
	uint32_t lane_count, lane_assign, settle_count;
	uint32_t line_ns, fll_min, fll_max, margin;
	uint32_t gain_unity, gain_default, gain_max;
	uint8_t upside_down;
	const uint8_t *seq;             /* 16-bit registers; NULL: the OV08F's, of 8 bits */
	size_t seq_len;
	const uint8_t *patch;           /* what this mode has other than seq (the same sensor's another mode); NULL: nothing */
	size_t patch_len;
	uint8_t kind;                   /* ONYX_KIND_: which of the sensor's modes it is */
	struct onyx_power_step up[ONYX_POWER_STEPS], down[ONYX_POWER_STEPS];
};

#define ONYX_COUNT(a) (sizeof(a) / sizeof((a)[0]))
enum { ONYX_KIND_USUAL, ONYX_KIND_43, ONYX_KIND_60 };

static const struct onyx_cam_mode onyx_modes[] = {
	{
		.ios_id = 1, .name = "rear wide IMX882", .chip = "IMX882",
		.cphy = true, .phy = 3, .lane_enable = 0x2a, .phy_regs = onyx_phy_cphy, .phy_count = ONYX_COUNT(onyx_phy_cphy),
		.sda = 74, .scl = 75, .reset = 180, .mclk_pin = 67, .mclk = 3, .addr = 0x10,
		.width = 4096, .height = 3072, .stride = 5120, .bayer = 3, .black = 64,
		.lane_count = 3, .lane_assign = 0x210, .settle_count = 30,
		.line_ns = 8547, .fll_min = 3900, .fll_max = 7800, .margin = 56,
		.gain_unity = 256, .gain_default = 256, .gain_max = 4096, .upside_down = 0,
		.seq = onyx_imx882_wide_init, .seq_len = sizeof(onyx_imx882_wide_init),
		.up = {
			{ P_RESET, NULL, 0, 0, 2 }, { P_PIN, NULL, 123, 1, 0 }, { P_RAIL, "ldon4", 1800, 1, 0 },
			{ P_RAIL, "ldon1", 1104, 1, 1 }, { P_RESET, NULL, 0, 1, 2 }, { P_MCLK, NULL, 0, 1, 10 },
		},
		.down = {
			{ P_MCLK, NULL, 0, 0, 1 }, { P_RESET, NULL, 0, 0, 1 }, { P_RAIL, "ldon1", 0, 0, 0 },
			{ P_RAIL, "ldon4", 0, 0, 0 }, { P_PIN, NULL, 123, 0, 0 },
		},
	},
	{
		.ios_id = 2, .name = "front OV20B40", .chip = "OV20B40",
		.cphy = false, .phy = 4, .lane_enable = 0xd5, .phy_regs = onyx_phy_dphy, .phy_count = ONYX_COUNT(onyx_phy_dphy),
		.sda = 0, .scl = 1, .reset = 3, .mclk_pin = 68, .mclk = 4, .addr = 0x10,
		.width = 2592, .height = 1458, .stride = 3248, .bayer = 3, .black = 64,
		.lane_count = 4, .lane_assign = 0x3210, .settle_count = 31,
		.line_ns = 10000, .fll_min = 3333, .fll_max = 6666, .margin = 4,
		.gain_unity = 256, .gain_default = 1024, .gain_max = 4088, .upside_down = 1,
		.seq = onyx_ov20b40_front_init, .seq_len = sizeof(onyx_ov20b40_front_init),
		.up = {
			{ P_RESET, NULL, 0, 0, 1 }, { P_RAIL, "ldon5", 1800, 1, 1 }, { P_RAIL, "ldon6", 2800, 1, 1 },
			{ P_RAIL, "ldon2", 1250, 1, 5 }, { P_RESET, NULL, 0, 1, 7 }, { P_MCLK, NULL, 0, 1, 1 },
		},
		.down = {
			{ P_MCLK, NULL, 0, 0, 1 }, { P_RESET, NULL, 0, 0, 2 }, { P_RAIL, "ldon2", 0, 0, 0 },
			{ P_RAIL, "ldon6", 0, 0, 5 }, { P_RAIL, "ldon5", 0, 0, 0 },
		},
	},
	{
		/* (1e9 / (30.11 frames * 2501 lines) ns a line; the gain register is 16 for 1x, 15.5x at most) */
		.ios_id = 3, .name = "rear ultra wide OV08F", .chip = "OV08F",
		.cphy = false, .phy = 2, .lane_enable = 0x85, .phy_regs = onyx_phy_dphy_o10u, .phy_count = ONYX_COUNT(onyx_phy_dphy_o10u),
		.sda = 72, .scl = 73, .reset = 28, .mclk_pin = 65, .mclk = 1, .addr = 0x36,
		.width = 3264, .height = 2448, .stride = 4080, .bayer = 3, .black = 64,
		.lane_count = 2, .lane_assign = 0x10, .settle_count = 36,
		.line_ns = 13279, .fll_min = 2504, .fll_max = 5008, .margin = 20,
		.gain_unity = 16, .gain_default = 64, .gain_max = 248, .upside_down = 0,
		.up = {
			{ P_RESET, NULL, 0, 0, 1 }, { P_RAIL, "ldon4", 1800, 1, 1 }, { P_RAIL, "ldon7", 2850, 1, 0 },
			{ P_RAIL, "ldog1", 1230, 1, 5 }, { P_RESET, NULL, 0, 1, 1 }, { P_MCLK, NULL, 0, 1, 8 },
		},
		.down = {
			{ P_MCLK, NULL, 0, 0, 2 }, { P_RESET, NULL, 0, 0, 0 }, { P_RAIL, "ldog1", 0, 0, 0 },
			{ P_RAIL, "ldon7", 0, 0, 5 }, { P_RAIL, "ldon4", 0, 0, 0 },
		},
	},
	/*
	 * (2026-12-23) The same sensors' other modes (the front's 1458 lines were the middle 3/4 of what the 4:3 pictures of iOS
	 * show). Each usual one is above, before these: onyx_mode_for() falls back to it, and so does the loop where one gives no frame.
	 */
	{
		.ios_id = 2, .name = "front OV20B40", .chip = "OV20B40",
		.cphy = false, .phy = 4, .lane_enable = 0xd5, .phy_regs = onyx_phy_dphy, .phy_count = ONYX_COUNT(onyx_phy_dphy),
		.sda = 0, .scl = 1, .reset = 3, .mclk_pin = 68, .mclk = 4, .addr = 0x10,
		.width = 2592, .height = 1944, .stride = 3248, .bayer = 3, .black = 64,
		.lane_count = 4, .lane_assign = 0x3210, .settle_count = 31,
		.line_ns = 10000, .fll_min = 3333, .fll_max = 6666, .margin = 4,
		.gain_unity = 256, .gain_default = 1024, .gain_max = 4088, .upside_down = 1,
		.seq = onyx_ov20b40_front_init, .seq_len = sizeof(onyx_ov20b40_front_init),
		.patch = onyx_ov20b40_43, .patch_len = sizeof(onyx_ov20b40_43), .kind = ONYX_KIND_43,
		.up = {
			{ P_RESET, NULL, 0, 0, 1 }, { P_RAIL, "ldon5", 1800, 1, 1 }, { P_RAIL, "ldon6", 2800, 1, 1 },
			{ P_RAIL, "ldon2", 1250, 1, 5 }, { P_RESET, NULL, 0, 1, 7 }, { P_MCLK, NULL, 0, 1, 1 },
		},
		.down = {
			{ P_MCLK, NULL, 0, 0, 1 }, { P_RESET, NULL, 0, 0, 2 }, { P_RAIL, "ldon2", 0, 0, 0 },
			{ P_RAIL, "ldon6", 0, 0, 5 }, { P_RAIL, "ldon5", 0, 0, 0 },
		},
	},
	{
		.ios_id = 1, .name = "rear wide IMX882", .chip = "IMX882",
		.cphy = true, .phy = 3, .lane_enable = 0x2a, .phy_regs = onyx_phy_cphy, .phy_count = ONYX_COUNT(onyx_phy_cphy),
		.sda = 74, .scl = 75, .reset = 180, .mclk_pin = 67, .mclk = 3, .addr = 0x10,
		.width = 4096, .height = 2560, .stride = 5120, .bayer = 3, .black = 64,
		.lane_count = 3, .lane_assign = 0x210, .settle_count = 30,
		.line_ns = 5261, .fll_min = 3168, .fll_max = 6336, .margin = 56,
		.gain_unity = 256, .gain_default = 256, .gain_max = 4096, .upside_down = 0,
		.seq = onyx_imx882_wide_init, .seq_len = sizeof(onyx_imx882_wide_init),
		.patch = onyx_imx882_60, .patch_len = sizeof(onyx_imx882_60), .kind = ONYX_KIND_60,
		.up = {
			{ P_RESET, NULL, 0, 0, 2 }, { P_PIN, NULL, 123, 1, 0 }, { P_RAIL, "ldon4", 1800, 1, 0 },
			{ P_RAIL, "ldon1", 1104, 1, 1 }, { P_RESET, NULL, 0, 1, 2 }, { P_MCLK, NULL, 0, 1, 10 },
		},
		.down = {
			{ P_MCLK, NULL, 0, 0, 1 }, { P_RESET, NULL, 0, 0, 1 }, { P_RAIL, "ldon1", 0, 0, 0 },
			{ P_RAIL, "ldon4", 0, 0, 0 }, { P_PIN, NULL, 123, 0, 0 },
		},
	},
	{
		.ios_id = 2, .name = "front OV20B40", .chip = "OV20B40",
		.cphy = false, .phy = 4, .lane_enable = 0xd5, .phy_regs = onyx_phy_dphy, .phy_count = ONYX_COUNT(onyx_phy_dphy),
		.sda = 0, .scl = 1, .reset = 3, .mclk_pin = 68, .mclk = 4, .addr = 0x10,
		.width = 2560, .height = 1600, .stride = 3200, .bayer = 3, .black = 64,
		.lane_count = 4, .lane_assign = 0x3210, .settle_count = 31,
		.line_ns = 10000, .fll_min = 1666, .fll_max = 3332, .margin = 4,
		.gain_unity = 256, .gain_default = 1024, .gain_max = 4088, .upside_down = 1,
		.seq = onyx_ov20b40_front_init, .seq_len = sizeof(onyx_ov20b40_front_init),
		.patch = onyx_ov20b40_60, .patch_len = sizeof(onyx_ov20b40_60), .kind = ONYX_KIND_60,
		.up = {
			{ P_RESET, NULL, 0, 0, 1 }, { P_RAIL, "ldon5", 1800, 1, 1 }, { P_RAIL, "ldon6", 2800, 1, 1 },
			{ P_RAIL, "ldon2", 1250, 1, 5 }, { P_RESET, NULL, 0, 1, 7 }, { P_MCLK, NULL, 0, 1, 1 },
		},
		.down = {
			{ P_MCLK, NULL, 0, 0, 1 }, { P_RESET, NULL, 0, 0, 2 }, { P_RAIL, "ldon2", 0, 0, 0 },
			{ P_RAIL, "ldon6", 0, 0, 5 }, { P_RAIL, "ldon5", 0, 0, 0 },
		},
	},
};

static vm_offset_t onyx_camcc, onyx_crm, onyx_csid, onyx_phy[5], onyx_smmu;
/*
 * (2026-12-23) The pictures' memory, as popsicle's driver has it: some with the writer (two: the one it fills and the next), the
 * newest whole one for the readers, the rest free or being read. The writer takes an address per frame. There was one memory and
 * its address was given once: one picture came, then none, and the camera was started all over again, a picture every 5 s.
 * Boot-arg cam_ring=N: that many (4 at most; 1: as before).
 */
#define ONYX_BUFS       4u
#define ONYX_BUF_BYTES  (16u << 20)             /* (a picture is 15 MB at most; the four end where CAM_IOVA's table does) */
static struct onyx_buf {
	vm_offset_t va;
	uint64_t pa;
	uint32_t readers;
	struct hakios_camera_frame meta;
} onyx_buf[ONYX_BUFS];
static uint32_t onyx_bufs, onyx_dma_size;
static bool onyx_dma_mapped;            /* the camera sees them from CAM_IOVA on; else (cam_smmu=0) where they are */
static uint32_t onyx_hw[2], onyx_hw_count;      /* the writer's, in the order it was given them */
static int onyx_ready = -1;             /* the newest whole one */
static uint32_t onyx_taken_old;         /* what the writer's "address taken last" was before this start; 0 once it is another */
static bool onyx_smmu_ready;
static vm_offset_t onyx_smmu_cb;           /* (its fault status, 0x58, for the frame loop's report) */
static uint32_t onyx_smmu_slot = ~0u, onyx_smmu_bank = ~0u;
static LCK_GRP_DECLARE(onyx_cam_grp, "onyx-cam");
static LCK_MTX_DECLARE(onyx_cam_lock, &onyx_cam_grp);
static volatile bool onyx_cam_want, onyx_cam_running, onyx_cam_fault;
static volatile uint32_t onyx_cam_want_idx = 0;         /* into onyx_modes[] */
static volatile uint32_t onyx_ae_lines, onyx_ae_gain, onyx_ae_fll;
static volatile bool onyx_ae_dirty;
/*
 * (2026-12-23) What a frame's header says it was taken with. The sensor shows a new exposure two frames after it is written; the
 * header said the asked one at once, so iOS's side corrected the same error again and again and the picture's brightness went up
 * and down. Now the header says what the sensor was really given (the asked, held to the sensor's limits), and only from the
 * ONYX_AE_LATE-th frame after: late is a frame's wait, early is a wrong correction. Boot-arg cam_ae=0: as before.
 */
#define ONYX_AE_LATE    3u
struct onyx_exposure { uint32_t lines, gain, fll; };
static struct onyx_exposure onyx_ae_now, onyx_ae_was[ONYX_AE_LATE];     /* the sensor's; and the last frames', the oldest first */
static uint32_t onyx_ae_true = 1;       /* boot-arg cam_ae */

/* a way of 2026-12-23 (cam_ae, cam_lens, cam_43): on, unless its own boot-arg or cam_old=1, which is all of them, says not */
static uint32_t
onyx_cam_new(const char *name)
{
	uint32_t old = 0, on;

	(void)PE_parse_boot_argn("cam_old", &old, sizeof(old));
	on = old == 0;
	(void)PE_parse_boot_argn(name, &on, sizeof(on));
	return on;
}
/* (2026-12-23) the wide's lens motor: where it is, and where iOS wants it, 0 (the furthest) to 1023; none: HAKIOS_CAMERA_NO_FOCUS */
static uint32_t onyx_lens_at = HAKIOS_CAMERA_NO_FOCUS;
static volatile uint32_t onyx_lens_want = HAKIOS_CAMERA_NO_FOCUS;
static uint32_t onyx_kind_dry;          /* the windows without a frame since a mode other than the usual one began */
static uint32_t onyx_kind_bad;          /* a bit per onyx_modes[] that gave no frame: not taken again */
static uint32_t onyx_cam_reads;         /* pictures handed to iOS since the last count */
static uint64_t onyx_ready_seq;

static bool
onyx_poll(vm_offset_t base, uint32_t off, uint32_t mask, uint32_t exp, uint32_t max_us)
{
	for (uint32_t t = 0; t < max_us; t += 10) {
		if ((rd(base + off) & mask) == exp) return true;
		us(10);
	}
	return (rd(base + off) & mask) == exp;
}

static bool
onyx_vrm(const char *name, uint32_t mv, bool on, bool set_mode)
{
	uint32_t addr = rpmh_address(name);
	if (addr == 0) return false;
	if (on) {
		uint32_t a[3], v[3];
		unsigned n = 0;
		if (mv != 0) { a[n] = addr + 0x0; v[n] = mv; n++; }
		if (set_mode) { a[n] = addr + 0x8; v[n] = 7u; n++; }
		a[n] = addr + 0x4; v[n] = 1u; n++;
		return rpmh_write(a, v, n);
	} else {
		uint32_t a[1] = { addr + 0x4 }, v[1] = { 0u };
		return rpmh_write(a, v, 1);
	}
}

static void
onyx_cam_gpio(unsigned p, unsigned func, unsigned pull, unsigned ma, bool out, bool high)
{
	if (out) wr(pin(p) + 4, high ? 2u : 0u);
	pin_cfg(p, (pull & 3u) | ((func & 0xfu) << 2) | ((((ma / 2) - 1) & 7u) << 6) | (out ? (1u << 9) : 0u));
}

static bool
onyx_smmu_bypass_on(void)
{
	if (onyx_smmu_ready) return true;
	if (onyx_smmu == 0) onyx_smmu = ml_io_map(CAM_SMMU_PHYS, 0x2000);
	if (onyx_smmu == 0) return false;
	uint32_t idr0 = rd(onyx_smmu + 0x20), idr1 = rd(onyx_smmu + 0x24);
	uint32_t groups = idr0 & 0xffu, banks = idr1 & 0xffu;
	uint32_t page = (idr1 >> 31) ? 0x10000u : 0x1000u;
	uint32_t pages = 2u << ((idr1 >> 28) & 7u);
	uint32_t slot = ~0u, bank = ~0u;
	bool used[128] = { false };

	for (uint32_t n = 0; n < groups; n++) {
		uint32_t smr = rd(onyx_smmu + 0x800 + 4u * n);
		uint32_t s2cr = rd(onyx_smmu + 0xc00 + 4u * n);
		if (smr >> 31) {
			if ((s2cr & 0xffu) < 128) used[s2cr & 0xffu] = true;
			if ((smr & 0x7fffu) == CAM_STREAM) {
				slot = n;
				bank = s2cr & 0xffu;
			}
		} else if (slot == ~0u) {
			slot = n;
		}
	}
	if (slot == ~0u) return false;
	if (bank == ~0u) {
		for (uint32_t b = banks; b-- > 0;) {
			if (b < 128 && !used[b]) { bank = b; break; }
		}
	}
	if (bank == ~0u) return false;

	vm_offset_t gr1 = ml_io_map(CAM_SMMU_PHYS + page, page);
	vm_offset_t cb = ml_io_map(CAM_SMMU_PHYS + (pages + bank) * page, page);
	if (gr1 == 0 || cb == 0) return false;
	onyx_smmu_cb = cb;
	/* S1 bypass domain: TYPE_TRANS + CBAR S1_TRANS_S2_BYPASS + SCTLR.M=0 */
	wr(gr1 + 0x800u + 4u * bank, 1u);               /* CBA2R: 64-bit */
	wr(gr1 + 0x000u + 4u * bank, (1u << 16));       /* CBAR: S1_TRANS_S2_BYPASS */
	wr(cb + 0x000u, (2u << 26) | (2u << 24) | (1u << 22) | (1u << 20) | (15u << 16) | (1u << 6) | (1u << 5) | (1u << 2) | (1u << 1));
	wr(cb + 0x030u, (1u << 23) | (1u << 7));        /* TCR: EPD0|EPD1 no walks */
	wr(cb + 0x010u, (1u << 4) | (1u << 5) | (1u << 6));
	wr(cb + 0x058u, rd(cb + 0x058u));
	wr(onyx_smmu + 0xc00u + 4u * slot, bank);       /* S2CR: TYPE_TRANS -> bank */
	wr(onyx_smmu + 0x800u + 4u * slot, (1u << 31) | CAM_STREAM);
	onyx_smmu_slot = slot;
	onyx_smmu_bank = bank;
	onyx_smmu_ready = true;
	say("onyx cam: SMMU SID 0x1c00 -> S1-bypass slot %u bank %u\n", slot, bank);
	return true;
}

/*
 * (12-22) The camera's stream in a context bank of ours whose tables show it the frame buffer and nothing else, as this
 * phone's touch (novatek_gpi.inc) and sound (sm8850_dsp.c) have it: from the top, a match register that covers the stream
 * already kept and only sent to the bank, every setting read back, and what is not taken put back. A bank with translation
 * switched off, as it was before (boot-arg cam_smmu=0), did not let the touch screen's DMA through on this phone.
 */
static bool
onyx_smmu_tables_on(void)
{
	static vm_offset_t tables;              /* 4 KB each: level 1, level 2, then a level 3 for every 2 MB */
	const uint32_t l3s = (onyx_dma_size + (2u << 20) - 1) >> 21, bytes = (2 + l3s) * 4096;
	uint32_t idr0, idr1, groups, banks, slot = ~0u, bank = ~0u, old_smr, old_s2cr, smr;
	bool used[256] = { false }, ok = false;
	vm_offset_t cb = 0;
	uint64_t root;

	if (onyx_smmu == 0) onyx_smmu = ml_io_map(CAM_SMMU_PHYS, 0x2000);
	if (onyx_smmu == 0) return false;
	if (tables == 0) {
		uint64_t *t;

		if (kmem_alloc(kernel_map, &tables, round_page(bytes), KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) !=
		    KERN_SUCCESS) {
			tables = 0;
			return false;
		}
		t = (uint64_t *)tables;
		t[(CAM_IOVA >> 30) & 3] = kvtophys(tables + 4096) | 3;
		for (uint32_t i = 0; i < l3s; i++) {
			t[512 + ((CAM_IOVA >> 21) & 511) + i] = kvtophys(tables + (2 + i) * 4096ul) | 3;
		}
		for (uint32_t off = 0; off < onyx_dma_size; off += 4096) {
			/* a page: attribute 0, read and write, inner shareable, accessed */
			t[1024 + off / 4096] = (onyx_buf[off / ONYX_BUF_BYTES].pa + off % ONYX_BUF_BYTES) | 3 | 1u << 6 | 3u << 8 | 1u << 10;
		}
		flush_dcache64((addr64_t)tables, round_page(bytes), FALSE);
		__asm__ volatile ("dsb sy" ::: "memory");
	}
	root = kvtophys(tables);

	lck_mtx_lock(&hakios_smmu_lock);
	idr0 = rd(onyx_smmu + 0x20);
	idr1 = rd(onyx_smmu + 0x24);
	groups = idr0 & 0xffu;
	banks = MIN(idr1 & 0xffu, 128u);
	if ((idr1 >> 31) != 0 || (2u << (idr1 >> 28 & 7)) != 128 || (rd(onyx_smmu) & 1u << 3) != 0) {
		goto out;
	}
	for (uint32_t n = 0; n < groups; n++) {
		smr = rd(onyx_smmu + 0x800 + 4 * n);
		if (smr >> 31) {
			used[rd(onyx_smmu + 0xc00 + 4 * n) & 0xff] = true;
			if (((smr ^ CAM_STREAM) & ~(smr >> 16) & 0x7fff) == 0) {
				slot = n | 1u << 31;
			}
		} else if (!(slot >> 31) || slot == ~0u) {
			slot = n;
		}
	}
	if (slot == ~0u) goto out;
	slot &= 0x7fffffffu;
	for (uint32_t b = banks; b-- > 0 && bank == ~0u;) {
		if (!used[b]) {
			cb = ml_io_map(CAM_SMMU_PHYS + (128 + b) * 0x1000ul, 0x1000);
			if (cb != 0 && !(rd(cb) & 1)) bank = b;
		}
	}
	if (bank == ~0u) goto out;
	wr(cb + 0x000, 0);
	wr(onyx_smmu + 0x1800 + 4 * bank, 1);                           /* 64-bit tables */
	wr(onyx_smmu + 0x1000 + 4 * bank, 1u << 16 | 3u << 8 | 0xfu << 12);     /* stage 1 alone */
	wr(cb + 0x010, 7u << 15 | 2);
	wr(cb + 0x020, (uint32_t)root);
	wr(cb + 0x024, (uint32_t)(root >> 32));
	wr(cb + 0x030, 32 | 1u << 23);                                  /* 32 bits of address, 4 KB pages, walks uncached */
	wr(cb + 0x038, 0x44);
	wr(cb + 0x058, 0xffffffffu);
	wr(cb + 0x618, 0);
	wr(cb + 0x7f0, 0);
	(void)onyx_poll(cb, 0x7f4, 1, 0, 10000);
	wr(cb + 0x000, 1u << 0 | 1u << 1 | 1u << 2 | 1u << 5 | 1u << 6);        /* on; a fault ends, does not stall */
	ok = (rd(cb) & 1) != 0 && rd(cb + 0x020) == (uint32_t)root;
	if (ok) {
		old_smr = rd(onyx_smmu + 0x800 + 4 * slot);
		old_s2cr = rd(onyx_smmu + 0xc00 + 4 * slot);
		smr = (old_smr >> 31) ? old_smr : 1u << 31 | CAM_STREAM;
		wr(onyx_smmu + 0xc00 + 4 * slot, bank);
		wr(onyx_smmu + 0x800 + 4 * slot, smr);
		ok = rd(onyx_smmu + 0x800 + 4 * slot) == smr && (rd(onyx_smmu + 0xc00 + 4 * slot) & 0x300ff) == bank;
		if (!ok) {
			wr(onyx_smmu + 0x800 + 4 * slot, old_smr);
			wr(onyx_smmu + 0xc00 + 4 * slot, old_s2cr);
		}
	}
	if (!ok) wr(cb + 0x000, 0);
out:
	lck_mtx_unlock(&hakios_smmu_lock);
	if (ok) {
		onyx_smmu_cb = cb;
		onyx_dma_mapped = true;
	}
	say("onyx cam: SMMU SID 0x1c00 -> match %u, tables in bank %u%s\n", slot, bank, ok ? "" : ": NOT TAKEN");
	return ok;
}

static bool
onyx_smmu_on(void)
{
	uint32_t how = 1;

	if (onyx_smmu_ready) return true;
	(void)PE_parse_boot_argn("cam_smmu", &how, sizeof(how));
	if (how != 0 && onyx_smmu_tables_on()) {
		onyx_smmu_ready = true;
		return true;
	}
	return onyx_smmu_bypass_on();
}

/*
 * What the camera needs of the others before a register of its is touched: its voltage rails (vdd_mm, vdd_mxc) at nominal,
 * the crystal its MCLKs come from, and its way to memory. MM1 (the camera's port) and SH1 have an enable mask in
 * qnoc-tuna.ko: 1 / 1 is their whole vote. MM0, SH0 and MC0 are the display's too, and a vote of this slot's takes the
 * place of the last one: far above what the display needs, and never voted down.
 */
static bool
onyx_cam_votes(void)
{
	static bool done;
	uint32_t a, v = 3;

	if (done) return true;
	if (!rail("mmcx.lvl", 256) || !rail("mxc.lvl", 256)) {
		say("onyx cam: rails not voted: the camera's blocks are not touched\n");
		return false;
	}
	a = rpmh_address("xo.lvl");
	if (a == 0 || !rpmh_write(&a, &v, 1)) say("onyx cam: crystal (xo.lvl) not voted\n");
	v = 1u << 30 | 1u << 29 | 1u << 14 | 1u;
	a = rpmh_address("MM1");
	if (a == 0 || !rpmh_write(&a, &v, 1)) say("onyx cam: MM1 not voted: no way to memory\n");
	a = rpmh_address("SH1");
	if (a == 0 || !rpmh_write(&a, &v, 1)) say("onyx cam: SH1 not voted\n");
	(void)bcm_vote_node("MM0", 6000000, 8000000, 64);
	(void)bcm_vote_node("SH0", 6000000, 8000000, 64);
	(void)bcm_vote_node("MC0", 6000000, 8000000, 16);
	ms(1);
	done = true;
	return true;
}

/*
 * (2026-12-23) The camera's own way to memory (its NoC), which nothing here set up: a frame's start and lines came to the
 * receiver's path, and its writer overflowed (o1) with no fault of the SMMU's. popsicle's first runs gave the same, and this
 * cured it there (camera_sm8850.c, cpas_qchannels() and camnoc_rt_on()): the NoC's two channels asked to take traffic, then the
 * priorities of the port the small receivers write through. Offsets and values are this phone's own (camera.ko: cam980_cpas100_
 * qchannel_info_rt / _nrt, cam_cpas_v980_100_camnoc_specific_rt, port RT1). On popsicle its registers touched while the second
 * NoC clock stood still reset the whole phone: so only with both clocks seen running. Boot-arg cam_noc: bit 0 the channels,
 * bit 1 the priorities (3: both; 0: as before).
 */
static uint32_t onyx_noc_told;                  /* bit 0 / 1: that channel took it, 2: the priorities written and read back */

static void
onyx_noc_on(void)
{
	static const struct { uint16_t ctrl, status; } channels[] = { { 0xec, 0xf0 }, { 0xf4, 0xf8 } };
	static const struct { uint16_t off; uint32_t value; } qos[] = {
		{ 0x4830, 0x55544444u }, { 0x4834, 0x66666665u }, { 0x4838, 0x00001c40u }, { 0x4840, 0xffffff00u }, { 0x4848, 0xfu },
	};
	const uint32_t clocks[] = { ONYX_CAMCC_CAMNOC_NRT_CBCR, ONYX_CAMCC_QDSS_XO_CBCR };
	static vm_offset_t cpas, noc;
	uint32_t how = 3, same = 0;

	(void)PE_parse_boot_argn("cam_noc", &how, sizeof(how));
	onyx_noc_told = 0;
	if (how == 0) return;
	for (unsigned i = 0; i < ONYX_COUNT(clocks); i++) {
		/* (bit 1: the hardware stops it when idle; not while the camera runs, or "off" could not be told from "idle") */
		wr(onyx_camcc + clocks[i], (rd(onyx_camcc + clocks[i]) | 1u) & ~2u);
	}
	if (!onyx_poll(onyx_camcc, ONYX_CAMCC_CAMNOC_NRT_CBCR, 1u << 31, 0, 2000) ||
	    !onyx_poll(onyx_camcc, ONYX_CAMCC_CAMNOC_RT_CBCR, 1u << 31, 0, 2000)) {
		say("onyx cam: NoC clocks off (%#x %#x): left alone\n", rd(onyx_camcc + ONYX_CAMCC_CAMNOC_NRT_CBCR),
		    rd(onyx_camcc + ONYX_CAMCC_CAMNOC_RT_CBCR));
		return;
	}
	if (cpas == 0) cpas = ml_io_map(ONYX_CPAS_PHYS, 0x1000);
	if (noc == 0) noc = ml_io_map(ONYX_CAMNOC_RT_PHYS, ONYX_CAMNOC_RT_SIZE);
	if (cpas == 0 || noc == 0) return;
	for (unsigned i = 0; (how & 1) != 0 && i < ONYX_COUNT(channels); i++) {
		if (!onyx_poll(cpas, channels[i].status, 1u, 1u, 1000)) {
			wr(cpas + channels[i].ctrl, 1u);
			(void)onyx_poll(cpas, channels[i].status, 1u, 1u, 1000);
		}
		onyx_noc_told |= (rd(cpas + channels[i].status) & 1u) << i;
	}
	if ((how & 2) != 0) {
		for (unsigned i = 0; i < ONYX_COUNT(qos); i++) {
			wr(noc + qos[i].off, qos[i].value);
			same += rd(noc + qos[i].off) == qos[i].value;
		}
		onyx_noc_told |= same == ONYX_COUNT(qos) ? 4u : 0;
	}
	say("onyx cam: NoC: channels %#x %#x, priorities %u of %u\n", rd(cpas + 0xf0), rd(cpas + 0xf8), same,
	    (unsigned)ONYX_COUNT(qos));
}

static bool
onyx_clocks_on(const struct onyx_cam_mode *m)
{
	if (!onyx_cam_votes()) return false;
	if (!gcc_branch(GCC_CAM_BIST_MCLK_AHB, "cam_bist_mclk_ahb", true)) return false;
	mclkcc_usable = true;           /* (its bus clock runs: mclk() may touch the controller) */
	if (!gcc_branch(GCC_CAMERA_AHB, "camera_ahb", true)) return false;
	/* (gated by the hardware while idle: gcc-tuna.c has BRANCH_HALT_SKIP for both, so the halt bit is no failure) */
	wr(gcc + GCC_CAMERA_HF_AXI, rd(gcc + GCC_CAMERA_HF_AXI) | 1u);
	wr(gcc + ONYX_GCC_CAM_SF_AXI, rd(gcc + ONYX_GCC_CAM_SF_AXI) | 1u);
	us(10);
	if (!gcc_branch(ONYX_GCC_CAM_XO, "camera_xo", true)) return false;

	if (onyx_camcc == 0) onyx_camcc = ml_io_map(ONYX_CAMCC_PHYS, ONYX_CAMCC_SIZE);
	if (onyx_crm == 0) onyx_crm = ml_io_map(ONYX_CAM_CRM_PHYS, ONYX_CAM_CRM_SIZE);
	if (onyx_camcc == 0 || onyx_crm == 0) return false;

	/* Enable TITAN_TOP_GDSC */
	wr(onyx_camcc + ONYX_CAMCC_TITAN_GDSC, rd(onyx_camcc + ONYX_CAMCC_TITAN_GDSC) & ~1u);
	if (!onyx_poll(onyx_camcc, ONYX_CAMCC_TITAN_GDSC, 1u << 31, 1u << 31, 10000)) {
		say("onyx cam: the camera's power domain did not come on (%#x)\n", rd(onyx_camcc + ONYX_CAMCC_TITAN_GDSC));
		return false;
	}

	/* Enable CAMCC core/XO/DRV clocks BEFORE touching PLL0 or CAM_CRM (cam_crm requires drv_ahb + drv_xo!) */
	const uint32_t pre_branches[] = {
		ONYX_CAMCC_XO_CBCR, ONYX_CAMCC_SLEEP_CBCR, ONYX_CAMCC_DRV_XO_CBCR, ONYX_CAMCC_DRV_AHB_CBCR,
		ONYX_CAMCC_CPAS_AHB_CBCR, ONYX_CAMCC_CPAS_FAHB_CBCR, ONYX_CAMCC_CORE_AHB_CBCR,
		ONYX_CAMCC_CAMNOC_DCD_XO, ONYX_CAMCC_CAMNOC_XO,
	};
	for (unsigned i = 0; i < sizeof(pre_branches) / sizeof(pre_branches[0]); i++) {
		wr(onyx_camcc + pre_branches[i], rd(onyx_camcc + pre_branches[i]) | 1u);
		if (pre_branches[i] != ONYX_CAMCC_DRV_XO_CBCR && pre_branches[i] != ONYX_CAMCC_DRV_AHB_CBCR) {
			(void)onyx_poll(onyx_camcc, pre_branches[i], 1u << 31, 0, 2000);
		}
	}
	us(50);

	/* Lock CAMCC PLL0 (1200 MHz) if not already locked */
	if (!((rd(onyx_camcc + PLL_OPMODE) & 1u) && (rd(onyx_camcc + PLL_MODE) & PLL_LOCK_DET))) {
		/* (cam_cc_pll0_config of camcc-tuna.ko, written as clk_lucid_evo_pll_configure() does) */
		wr(onyx_camcc + PLL_L, 0x44440000u | 0x3eu);
		wr(onyx_camcc + PLL_ALPHA, 0x8000u);
		wr(onyx_camcc + PLL_CONFIG_CTL, 0x20485699u);
		wr(onyx_camcc + PLL_CONFIG_CTL_U, 0x00182261u);
		wr(onyx_camcc + PLL_CONFIG_CTL_U1, 0x82aa299cu);
		wr(onyx_camcc + PLL_USER_CTL, 0x00008400u);
		wr(onyx_camcc + PLL_USER_CTL_U, 0x00000005u);
		wr(onyx_camcc + PLL_TEST_CTL, 0);
		wr(onyx_camcc + PLL_TEST_CTL_U, 0);
		wr(onyx_camcc + PLL_MODE, rd(onyx_camcc + PLL_MODE) & ~PLL_OUTCTRL);
		wr(onyx_camcc + PLL_OPMODE, 0);
		wr(onyx_camcc + PLL_MODE, rd(onyx_camcc + PLL_MODE) | PLL_RESET_N);
		wr(onyx_camcc + PLL_OPMODE, 1);
		if (!onyx_poll(onyx_camcc, PLL_MODE, PLL_LOCK_DET, PLL_LOCK_DET, 2000)) {
			say("onyx cam: PLL0 does not lock (mode %#x)\n", rd(onyx_camcc + PLL_MODE));
			return false;
		}
		wr(onyx_camcc + PLL_USER_CTL, rd(onyx_camcc + PLL_USER_CTL) | 7u);
		wr(onyx_camcc + PLL_MODE, rd(onyx_camcc + PLL_MODE) | PLL_OUTCTRL);
	}

	/* Configure RCGs (keep HW_CLK_CTRL bit 20 set; CAMNOC_RT and CSIPHY_RX are CRM-controlled) */
	const struct { uint32_t cmd, cfg; } rcgs[] = {
		{ ONYX_CAMCC_FAST_AHB_CMD, (1u << 20) | (2u << 8) | 3u },
		{ ONYX_CAMCC_SLOW_AHB_CMD, (1u << 20) | (2u << 8) | 14u },
		{ ONYX_CAMCC_IFE_LITE_CMD, (1u << 20) | (1u << 8) | 8u },
		{ ONYX_CAMCC_IFE_CSID_CMD, (1u << 20) | (1u << 8) | 8u },
		{ ONYX_CAMCC_PHY_TIMER_CMD(m->phy), (1u << 20) | (1u << 8) | 5u },
	};
	for (unsigned i = 0; i < sizeof(rcgs) / sizeof(rcgs[0]); i++) {
		wr(onyx_camcc + rcgs[i].cmd, rd(onyx_camcc + rcgs[i].cmd) | 2u);
		wr(onyx_camcc + rcgs[i].cmd + 4u, (rd(onyx_camcc + rcgs[i].cmd + 4u) & ~(0x71fu | (3u << 12) | (1u << 20))) | rcgs[i].cfg);
		wr(onyx_camcc + rcgs[i].cmd, rd(onyx_camcc + rcgs[i].cmd) | 1u);
		if (!onyx_poll(onyx_camcc, rcgs[i].cmd, 1u, 0, 5000)) say("onyx cam: clock root %#x not updated\n", rcgs[i].cmd);
	}

	/* CRM SW DRV0 vote for RX (VCD 7, level 2) & CAMNOC RT (BCM 200 MHz with valid/commit/active bits) */
	wr(onyx_crm + ONYX_CAM_CRM_RX_IRQ + 4u, 1u);
	(void)onyx_poll(onyx_crm, ONYX_CAM_CRM_RX_IRQ, 1u, 0, 5000);
	wr(onyx_crm + ONYX_CAM_CRM_RX_IRQ + 8u, 1u);
	wr(onyx_crm + ONYX_CAM_CRM_RX_SW, 2u);
	if (!onyx_poll(onyx_crm, ONYX_CAM_CRM_RX_IRQ, 1u, 1u, 100000)) {
		say("onyx cam: CRM: no answer to the receive clock's vote\n");
	} else {
		wr(onyx_crm + ONYX_CAM_CRM_RX_IRQ + 4u, 1u);
		wr(onyx_crm + ONYX_CAM_CRM_RX_SW + 4u, 2u);
		wr(onyx_crm + ONYX_CAM_CRM_RX_SW + 8u, 2u);
	}

	uint32_t rt_bw = 0x60000000u | 200u;
	wr(onyx_crm + ONYX_CAM_CRM_RT_IRQ + 4u, 1u);
	(void)onyx_poll(onyx_crm, ONYX_CAM_CRM_RT_IRQ, 1u, 0, 5000);
	wr(onyx_crm + ONYX_CAM_CRM_RT_IRQ + 8u, 1u);
	wr(onyx_crm + ONYX_CAM_CRM_RT_SW, rt_bw | (1u << 31));
	if (!onyx_poll(onyx_crm, ONYX_CAM_CRM_RT_IRQ, 1u, 1u, 100000)) {
		say("onyx cam: CRM: no answer to the NoC clock's vote\n");
	} else {
		wr(onyx_crm + ONYX_CAM_CRM_RT_IRQ + 4u, 1u);
		wr(onyx_crm + ONYX_CAM_CRM_RT_SW + 4u, rt_bw);
		wr(onyx_crm + ONYX_CAM_CRM_RT_SW + 8u, rt_bw);
	}

	/* Enable CAMCC branches */
	const uint32_t branches[] = {
		ONYX_CAMCC_XO_CBCR, ONYX_CAMCC_CORE_AHB_CBCR, ONYX_CAMCC_CPAS_AHB_CBCR, ONYX_CAMCC_CPAS_FAHB_CBCR,
		ONYX_CAMCC_CAMNOC_RT_CBCR, ONYX_CAMCC_IFE_AHB_CBCR, ONYX_CAMCC_IFE_LITE_CBCR,
		ONYX_CAMCC_IFE_CSID_CBCR, ONYX_CAMCC_IFE_CPHY_CBCR, ONYX_CAMCC_CAMNOC_IFE_CBCR,
		ONYX_CAMCC_PHY_TIMER_CBCR(m->phy),
		ONYX_CAMCC_PHY_RX_CBCR(m->phy),
	};
	for (unsigned i = 0; i < sizeof(branches) / sizeof(branches[0]); i++) {
		wr(onyx_camcc + branches[i], rd(onyx_camcc + branches[i]) | 1u);
		if (!onyx_poll(onyx_camcc, branches[i], 1u << 31, 0, 2000)) {
			say("onyx cam: clock %#x stays off (%#x)\n", branches[i], rd(onyx_camcc + branches[i]));
		}
	}
	/* (the receive clock's root is the CRM's to set: what it came to, 0x11068) */
	say("onyx cam: PLL %x rx clock %x %x\n", rd(onyx_camcc + PLL_MODE), rd(onyx_camcc + 0x11068), rd(onyx_camcc + 0x1106c));
	onyx_noc_on();
	return true;
}

static void
onyx_phy_table(const struct onyx_cam_mode *m, vm_offset_t base, const struct onyx_phy_reg *t, unsigned count)
{
	for (unsigned i = 0; i < count; i++) {
		/* (skew calibration is for lanes of more than 1.5 Gbit/s: the front's are 1.35, the ultra wide's 1.44) */
		wr(base + t[i].off, t[i].param == 4 ? (m->settle_count & 0xffu) : t[i].param == 8 ? (m->settle_count >> 8) :
		    t[i].param == 64 ? 0u : t[i].val);
		if (t[i].delay_us) us(t[i].delay_us);
	}
}

static bool
onyx_phy_on(const struct onyx_cam_mode *m)
{
	if (onyx_phy[m->phy] == 0) onyx_phy[m->phy] = ml_io_map(ONYX_CSIPHY_PHYS(m->phy), CSIPHY_SIZE);
	vm_offset_t base = onyx_phy[m->phy];
	if (base == 0) return false;

	(void)onyx_vrm("ldob4", 1200, true, true);
	(void)onyx_vrm("ldob2", 880, true, true);
	wr(base + 0x1014u, 0);
	wr(base + 0x1000u, 1u);
	us(1);
	if (!onyx_poll(base, 0x10fcu, 1u << 7, 1u << 7, 10000)) {
		say("onyx cam: CSIPHY REFGEN timeout\n");
		return false;
	}
	wr(base + 0x1014u, m->lane_enable);
	wr(base + 0x1084u, 0);
	wr(base + 0x108cu, 0);
	us(1);
	wr(base + 0x101cu, 0x7au);
	wr(base + 0x1018u, 1u);

	/* (cam_csiphy_config_dev()'s order: the C-PHY's rows for the data rate first, then the PHY's own table) */
	if (m->cphy) onyx_phy_table(m, base, onyx_phy_cphy_rate, ONYX_COUNT(onyx_phy_cphy_rate));
	onyx_phy_table(m, base, m->phy_regs, m->phy_count);
	wr(base + 0x102cu, 0xffu); wr(base + 0x1030u, 0xffu); wr(base + 0x1034u, 0xfbu);
	wr(base + 0x1038u, 0xffu); wr(base + 0x103cu, 0x7fu); wr(base + 0x1040u, 0xffu);
	wr(base + 0x1044u, 0xffu); wr(base + 0x1048u, 0xefu); wr(base + 0x104cu, 0xffu);
	wr(base + 0x1050u, 0xffu); wr(base + 0x1054u, 0xffu);
	us(100);
	wr(base + 0x1000u, m->cphy ? 0x0eu : 2u);
	if (m->cphy) us(3048);
	return true;
}

/* the phone's own sequence, step by step; false if a supply did not answer */
static bool
onyx_power_steps(const struct onyx_cam_mode *m, const struct onyx_power_step *step)
{
	bool ok = true;

	for (unsigned i = 0; i < ONYX_POWER_STEPS; i++, step++) {
		switch (step->what) {
		case P_RAIL:
			if (step->rail == NULL) return ok;      /* (the table's end) */
			if (!onyx_vrm(step->rail, step->value, step->on, step->on)) {
				say("onyx cam: %s: supply %s did not go %s\n", m->name, step->rail, step->on ? "on" : "off");
				ok = false;
			}
			break;
		case P_PIN:
			onyx_cam_gpio(step->value, 0, 0, 2, true, step->on);
			break;
		case P_RESET:
			onyx_cam_gpio(m->reset, 0, 0, 2, true, step->on);
			break;
		case P_MCLK:
			if (!mclk(m->mclk, m->mclk_pin, step->on)) ok = false;
			break;
		}
		if (step->delay_ms) ms(step->delay_ms);
	}
	return ok;
}

static bool
onyx_sensor_power(const struct onyx_cam_mode *m, bool on)
{
	if (on) (void)onyx_vrm("bobb1", 3296, true, false);
	return onyx_power_steps(m, on ? m->up : m->down);
}

/* the OV08F: registers of 8 bits, in pages (0xfd) */
static bool
onyx_reg8_write(const struct onyx_cam_mode *m, uint8_t reg, uint8_t val)
{
	bool ok;

	i2c_start();
	ok = i2c_write((uint8_t)(m->addr << 1)) && i2c_write(reg) && i2c_write(val);
	i2c_stop();
	return ok;
}

static bool
onyx_reg8_table(const struct onyx_cam_mode *m, const struct onyx_reg8 *t, unsigned count)
{
	unsigned failed = 0;

	sda_pin = m->sda;
	scl_pin = m->scl;
	for (unsigned i = 0; i < count; i++) {
		if (!onyx_reg8_write(m, t[i].reg, t[i].val)) {
			if (failed++ == 0) say("onyx cam: %s: write %u (register 0x%02x) NOT acknowledged\n", m->name, i, t[i].reg);
			if (i == 0) return false;
		}
		if (t[i].delay_us) us(t[i].delay_us);
	}
	return failed == 0;
}

static bool
onyx_sensor_init(const struct onyx_cam_mode *m)
{
	if (m->seq == NULL) return onyx_reg8_table(m, onyx_ov08f_init, ONYX_COUNT(onyx_ov08f_init));
	sda_pin = m->sda;
	scl_pin = m->scl;
	return sensor_table(m->addr, m->seq, (unsigned)m->seq_len) &&
	    (m->patch == NULL || sensor_table(m->addr, m->patch, (unsigned)m->patch_len));
}

static bool
onyx_sensor_stream(const struct onyx_cam_mode *m, bool on)
{
	uint8_t v = on;
	bool ok;

	if (m->seq == NULL) {
		return on ? onyx_reg8_table(m, onyx_ov08f_stream_on, ONYX_COUNT(onyx_ov08f_stream_on)) :
		    onyx_reg8_table(m, onyx_ov08f_stream_off, ONYX_COUNT(onyx_ov08f_stream_off));
	}
	sda_pin = m->sda;
	scl_pin = m->scl;
	ok = i2c_burst(m->addr, 0x0100, &v, 1);
	if (on && m->ios_id == 1) ms(4);
	return ok;
}

/*
 * (2026-12-23) The wide's lens motor, a GT9764BER at 0x0c on the sensor's own bus, supply L3N. It was never powered: the lens lay
 * where gravity put it, and pictures were soft. From the phone's own sensor file: registers of a byte, 0x02 = 2 awake (1: down),
 * 0x03 / 0x04 the position, 10 bits, high byte first, 0x06 = 0x40 and 0x07 = 4 its damped moves; at rest it is in the middle,
 * 0x200, and the vendor moves it in steps of 50. iOS's positions 16 .. 768 are 142 .. 800 of it. Boot-arg cam_lens=0: left off.
 */
#define ONYX_LENS_ADDR  0x0cu
#define ONYX_LENS_REST  0x200u
#define ONYX_LENS_CODE(pos) (128u + (pos) * 7u / 8u)
#define ONYX_LENS_START 439u                    /* = the rest */

static bool
onyx_lens_write(uint8_t reg, const uint8_t *data, unsigned n)
{
	bool ok;

	i2c_start();
	ok = i2c_write((uint8_t)(ONYX_LENS_ADDR << 1)) && i2c_write(reg);
	for (unsigned i = 0; ok && i < n; i++) ok = i2c_write(data[i]);
	i2c_stop();
	return ok;
}

static bool
onyx_lens_code(uint32_t code)
{
	const uint8_t v[2] = { (uint8_t)(MIN(code, 1023u) >> 8), (uint8_t)MIN(code, 1023u) };

	return onyx_lens_write(0x03, v, 2);
}

static void
onyx_lens_start(const struct onyx_cam_mode *m)
{
	static const uint8_t set[][2] = { { 0x02, 0x02 }, { 0x03, 0x02 }, { 0x04, 0x00 }, { 0x06, 0x40 }, { 0x07, 0x04 } };
	const uint32_t on = onyx_cam_new("cam_lens");

	onyx_lens_at = onyx_lens_want = HAKIOS_CAMERA_NO_FOCUS;
	if (on == 0 || m->ios_id != 1) return;
	if (!onyx_vrm("ldon3", 3104, true, true)) {
		say("onyx cam: lens: its supply is refused: no focus\n");
		return;
	}
	ms(5);
	sda_pin = m->sda;
	scl_pin = m->scl;
	for (unsigned i = 0; i < ONYX_COUNT(set); i++) {
		if (!onyx_lens_write(set[i][0], &set[i][1], 1)) {
			say("onyx cam: lens: the motor does not answer (register %u): no focus\n", set[i][0]);
			(void)onyx_vrm("ldon3", 0, false, false);
			return;
		}
		us(100);
	}
	onyx_lens_at = onyx_lens_want = ONYX_LENS_START;
	say("onyx cam: lens: the motor is awake, at its middle\n");
}

/* the lens a step nearer to where iOS wants it: 50 of its codes at the most a frame, as the vendor's, or it knocks */
static void
onyx_lens_step(const struct onyx_cam_mode *m)
{
	uint32_t want = onyx_lens_want, at = onyx_lens_at;

	if (at == HAKIOS_CAMERA_NO_FOCUS || want == HAKIOS_CAMERA_NO_FOCUS || want == at) return;
	want = MIN(want, 1000u);
	at = want > at ? at + MIN(want - at, 56u) : at - MIN(at - want, 56u);
	sda_pin = m->sda;
	scl_pin = m->scl;
	if (onyx_lens_code(ONYX_LENS_CODE(at))) {
		onyx_lens_at = at;
	} else {
		say("onyx cam: lens: a move is refused: the focus stays\n");
		onyx_lens_want = onyx_lens_at;
	}
}

static void
onyx_lens_stop(const struct onyx_cam_mode *m)
{
	const uint8_t down = 1;

	if (onyx_lens_at == HAKIOS_CAMERA_NO_FOCUS) return;
	onyx_lens_want = ONYX_LENS_START;
	for (unsigned i = 0; i < 20 && onyx_lens_at != ONYX_LENS_START; i++) {
		onyx_lens_step(m);
		if (onyx_lens_want != ONYX_LENS_START) break;
		ms(2);
	}
	(void)onyx_lens_write(0x02, &down, 1);
	us(200);
	(void)onyx_vrm("ldon3", 0, false, false);
	onyx_lens_at = onyx_lens_want = HAKIOS_CAMERA_NO_FOCUS;
}

/* a running sensor stopped and powered down, and its PHY's lanes off */
static void
onyx_sensor_stop(const struct onyx_cam_mode *m)
{
	onyx_lens_stop(m);
	(void)onyx_sensor_stream(m, false);
	if (onyx_phy[m->phy] != 0) wr(onyx_phy[m->phy] + 0x1014u, 0);
	(void)onyx_sensor_power(m, false);
}

static void
onyx_sensor_apply_ae(const struct onyx_cam_mode *m, uint32_t lines, uint32_t gain, uint32_t fll)
{
	uint8_t b[3];
	/* (2026-12-23) length, exposure and gain all for the same frame: between the sensor's own hold and launch */
	const bool hold = onyx_ae_true != 0;

	sda_pin = m->sda;
	scl_pin = m->scl;
	if (m->ios_id == 3) {
		/*
		 * OV08F, as its library's FillExposureSettings: page 1; the blanking over the mode's 2501 lines and the exposure
		 * in half lines (0x05 / 0x06, 0x02 .. 0x04), the gain in 0x24; 0x01 takes them all for the next frame
		 */
		uint32_t blank = (fll - 2501u) * 2u, half = lines * 2u;
		const struct onyx_reg8 t[] = {
			{ 0xfd, 1, 0 }, { 0x05, (uint8_t)(blank >> 8), 0 }, { 0x06, (uint8_t)blank, 0 }, { 0x24, (uint8_t)gain, 0 },
			{ 0x02, (uint8_t)(half >> 16), 0 }, { 0x03, (uint8_t)(half >> 8), 0 }, { 0x04, (uint8_t)half, 0 },
			{ 0x01, 1, 0 },
		};
		(void)onyx_reg8_table(m, t, ONYX_COUNT(t));
	} else if (m->ios_id == 2) {
		/* OV20B40: FLL 0x380e..f, exp 0x3500..2, gain 0x3508..9 */
		const uint8_t begin = 0x03, end = 0x13, launch = 0xa3;

		if (hold) (void)i2c_burst(m->addr, 0x3208, &begin, 1);
		b[0] = (uint8_t)(fll >> 8); b[1] = (uint8_t)(fll & 0xffu);
		(void)i2c_burst(m->addr, 0x380e, b, 2);
		b[0] = (uint8_t)((lines >> 16) & 0xffu); b[1] = (uint8_t)((lines >> 8) & 0xffu); b[2] = (uint8_t)(lines & 0xffu);
		(void)i2c_burst(m->addr, 0x3500, b, 3);
		b[0] = (uint8_t)((gain >> 8) & 0xffu); b[1] = (uint8_t)(gain & 0xffu);
		(void)i2c_burst(m->addr, 0x3508, b, 2);
		if (hold) {
			(void)i2c_burst(m->addr, 0x3208, &end, 1);
			(void)i2c_burst(m->addr, 0x3208, &launch, 1);
		}
	} else {
		/* IMX882: FLL 0x0340..1, exp 0x0202..3, gain 0x0204..5 */
		const uint8_t begin = 1, end = 0;

		if (hold) (void)i2c_burst(m->addr, 0x0104, &begin, 1);
		b[0] = (uint8_t)(fll >> 8); b[1] = (uint8_t)(fll & 0xffu);
		(void)i2c_burst(m->addr, 0x0340, b, 2);
		b[0] = (uint8_t)((lines >> 8) & 0xffu); b[1] = (uint8_t)(lines & 0xffu);
		(void)i2c_burst(m->addr, 0x0202, b, 2);
		uint32_t gcode = gain > 256 ? (1024u - (1024u * 256u) / gain) : 0u;
		if (gcode > 960u) gcode = 960u;
		b[0] = (uint8_t)(gcode >> 8); b[1] = (uint8_t)(gcode & 0xffu);
		(void)i2c_burst(m->addr, 0x0204, b, 2);
		if (hold) (void)i2c_burst(m->addr, 0x0104, &end, 1);
	}
}

/* what is asked, held to what the sensor can do: an exposure, a gain, and a frame that holds the exposure (asked 0: the shortest) */
static struct onyx_exposure
onyx_ae_held(const struct onyx_cam_mode *m, uint32_t lines, uint32_t gain, uint32_t fll)
{
	struct onyx_exposure e;

	if (onyx_ae_true != 0) {
		e.lines = MIN(MAX(lines, 4u), m->fll_max - m->margin);
		e.fll = MIN(MAX(MAX(fll, e.lines + m->margin), m->fll_min), m->fll_max);
	} else {
		e.fll = fll >= m->fll_min ? MIN(fll, m->fll_max) : m->fll_min;
		e.lines = MIN(MAX(lines, 4u), e.fll - m->margin);
	}
	e.gain = MIN(MAX(gain, m->gain_unity), m->gain_max);
	if (m->ios_id == 3) e.fll = (e.fll + 3u) & ~3u;         /* (its library's: lengths of four lines) */
	return e;
}

/* a frame has ended: the exposure it was taken with (see ONYX_AE_LATE) */
static struct onyx_exposure
onyx_ae_frame(void)
{
	struct onyx_exposure e = onyx_ae_was[0];

	for (unsigned i = 0; i + 1 < ONYX_AE_LATE; i++) onyx_ae_was[i] = onyx_ae_was[i + 1];
	onyx_ae_was[ONYX_AE_LATE - 1] = onyx_ae_now;
	if (onyx_ae_true == 0) e = (struct onyx_exposure){ onyx_ae_lines, onyx_ae_gain, onyx_ae_fll };
	return e;
}

/* the sensor's mode for its number and the frames a second wanted (as HAKIOS_CAMERA_SENSOR has them); none: the count */
static uint32_t
onyx_mode_for(uint32_t ios_id, uint32_t fps)
{
	uint32_t usual = ONYX_COUNT(onyx_modes), best, always = 0, wide43 = onyx_cam_new("cam_43");

	(void)PE_parse_boot_argn("cam_fps", &always, sizeof(always));
	if (fps == ~0u) fps = 0;
	for (uint32_t i = 0; i < ONYX_COUNT(onyx_modes); i++) {
		if (onyx_modes[i].ios_id == ios_id && onyx_modes[i].kind == ONYX_KIND_USUAL) usual = i;
	}
	best = usual;
	for (uint32_t i = 0; i < ONYX_COUNT(onyx_modes); i++) {
		const struct onyx_cam_mode *m = &onyx_modes[i];

		if (m->ios_id != ios_id || (onyx_kind_bad & 1u << i)) continue;
		if (m->kind == ONYX_KIND_43 && wide43 != 0 && best == usual) best = i;
		if (m->kind == ONYX_KIND_60 && (fps == 60 || always == 60)) best = i;
	}
	return best;
}

/*
 * (12-22) How the receiver is told to sort what arrives. The phone's photo of the first try: rx 0x400077, a clean start and end
 * of transmission on all three lanes and "unmapped VC DT", and nothing on the path. That is what popsicle's telephoto gave too
 * (camera_sm8850.c, runs cam8c1 to 3): the picture is on virtual channel 0, a C-PHY sensor's focus data on channel 4, and only
 * with the channel's full width (RX_CFG1 bit 2) does the receiver tell the two apart. The path passes the lines as they come,
 * packed (decode 0xf): 2 unpacks them, for lines of another length than the writer is told. Bit 8: packets with no end of
 * transmission between them. (12-23) Bit 13 turns off the wait of a register update for a frame's edge: the phone's camera.ko
 * sets it only to change sensors while running, and the full width only for channels above 3, which this phone's sensors do not
 * use. So camera.ko's own setting is the first now, popsicle's the second; the others follow, a clean start each, while no frame
 * comes. Boot-arg cam_way=N: that one alone (1: the first; 7: as before 12-22).
 */
static const struct onyx_csid_way { uint8_t decode; bool wide, latch, epd; } onyx_csid_ways[] = {
	{ 0xf, false, false, false }, { 0xf, true, true, false }, { 0xf, true, false, false }, { 0xf, false, true, false },
	{ 0xf, false, false, true }, { 0xf, true, true, true },
	{ 2, false, false, false },
};
/*
 * (12-23) The receiver's reset. "Now" (0x11, hardware: what popsicle does) never says it is done here and nothing arrives after
 * it (the phone's photo: R0, rx 0); the one that waits for a frame's edge (12-22 and before) let packets in, but no path ran.
 * The domain has just been powered, so none is needed: none first, with every way; then the old one, then the software one.
 * Boot-arg cam_rst=N: that one alone (0 the old, 1 now, 2 software, 3 none).
 */
enum { ONYX_RST_OLD, ONYX_RST_NOW, ONYX_RST_SOFT, ONYX_RST_NONE, ONYX_RSTS };
static const uint8_t onyx_csid_rsts[] = { ONYX_RST_NONE, ONYX_RST_OLD, ONYX_RST_SOFT };
static unsigned onyx_csid_rst;                  /* the one in use, of the row above */
static struct { uint8_t pic, foc, frm; bool done; uint32_t path; } onyx_csid_told[ONYX_RSTS];   /* what each let through */

static unsigned
onyx_csid_rst_kind(void)
{
	uint32_t only = ONYX_RSTS;

	(void)PE_parse_boot_argn("cam_rst", &only, sizeof(only));
	return only < ONYX_RSTS ? only : onyx_csid_rsts[onyx_csid_rst];
}

static unsigned onyx_csid_way;                  /* the one in use: kept from one opening of the camera to the next */
static uint32_t onyx_csid_vc;                   /* the picture's virtual channel */
static bool onyx_csid_gave;                     /* frames came this way: kept, and only set up again when they stop */

/* the next way; or the same with another channel, when a picture's line was refused for its channel alone */
static void
onyx_csid_next(const struct onyx_cam_mode *m, uint32_t refused)
{
	uint32_t only = 0, vc = refused >> 22 & 0x1f, dt = refused >> 16 & 0x3f, length = refused & 0xffff;
	static uint32_t tried;                  /* channels tried so, a bit each */

	if (onyx_csid_gave) {
		return;
	}
	(void)PE_parse_boot_argn("cam_way", &only, sizeof(only));
	if (dt == 0x2b && length == m->width * 10 / 8 && vc != onyx_csid_vc && !(tried >> vc & 1)) {
		tried |= 1u << vc;
		onyx_csid_vc = vc;
		return;
	}
	onyx_csid_vc = 0;
	if (only != 0 || onyx_csid_way + 1 == ONYX_COUNT(onyx_csid_ways)) {
		onyx_csid_rst = (onyx_csid_rst + 1) % (unsigned)ONYX_COUNT(onyx_csid_rsts);
	}
	onyx_csid_way = only != 0 ? MIN(only, (uint32_t)ONYX_COUNT(onyx_csid_ways)) - 1 :
	    (onyx_csid_way + 1) % (unsigned)ONYX_COUNT(onyx_csid_ways);
	tried = 0;
}

/*
 * (12-22) Which streams arrive at all: the receiver keeps the header of one kind of packet (its channel and data type), and a
 * bit of its status says that one came. Asked one kind at a time, a frame's time each, while no frame comes. The phone's own
 * sensor file names channels 0 and 1 for both the picture (0x2b) and the focus data (0x30).
 */
static uint32_t onyx_csid_seen[3];              /* 0x2b, 0x30, frame starts and ends: a bit per channel */

static void
onyx_csid_look(const struct onyx_cam_mode *m)
{
	static const uint8_t dts[] = { 0x2b, 0x30 };

	memset(onyx_csid_seen, 0, sizeof(onyx_csid_seen));
	for (uint32_t vc = 0; vc < 5; vc++) {
		for (unsigned i = 0; i < ONYX_COUNT(dts); i++) {
			uint32_t status;

			wr(onyx_csid + ONYX_CAM980_RX_CAPTURE, 1u << 0 | 1u << 1 | (m->cphy ? 1u << 2 : 0) | (uint32_t)dts[i] << 4 |
			    vc << 10 | vc << 15 | (uint32_t)dts[i] << 20 | vc << 26);
			wr(onyx_csid + ONYX_CAM980_RX_CLEAR, 0xffffffffu);
			wr(onyx_csid + ONYX_CAM980_IRQ_CMD, 1u);
			ms(40);
			status = rd(onyx_csid + ONYX_CAM980_RX_STATUS);
			if (status & 1u << 8) onyx_csid_seen[i] |= 1u << vc;
			if (status & 1u << 9) onyx_csid_seen[2] |= 1u << vc;
		}
	}
}

/*
 * (12-23) The try that came furthest, for the overlay: a try's status went with the next one, and the photo showed the last.
 * How far: 1 packets, 2 a frame came in, 3 one started, 4 one ended, 5 the writer said done.
 */
static struct { unsigned far, way, vc, kind; uint32_t rx, path, ovf, size; } onyx_csid_best;

static void
onyx_csid_note(void)
{
	const uint32_t rx = rd(onyx_csid + ONYX_CAM980_RX_STATUS), path = rd(onyx_csid + ONYX_CAM980_PATH_STATUS);
	const unsigned far = rd(onyx_csid + ONYX_CAM980_BUF_STATUS) & ONYX_CAM980_BUF_DONE ? 5 : path & 1u << 3 ? 4 :
	    path & 1u << 4 ? 3 : path & 1u << 12 ? 2 : rx != 0 ? 1 : 0;

	if (onyx_csid_best.rx != 0 && far <= onyx_csid_best.far) return;
	onyx_csid_best.far = far;
	onyx_csid_best.way = onyx_csid_way;
	onyx_csid_best.vc = onyx_csid_vc;
	onyx_csid_best.kind = onyx_csid_rst_kind();
	onyx_csid_best.rx = rx;
	onyx_csid_best.path = path;
	onyx_csid_best.ovf = rd(onyx_csid + ONYX_CAM980_BUS_OVERFLOW);
	onyx_csid_best.size = rd(onyx_csid + ONYX_CAM980_BUS_SIZE) | rd(onyx_csid + ONYX_CAM980_BUS_VIOLATION) << 8;
}

/* the receiver off and reset, as camera.ko leaves it when a stream stops: only once the sensor sends nothing */
static void
onyx_csid_stop(void)
{
	if (onyx_csid == 0) return;
	wr(onyx_csid + ONYX_CAM980_PATH_CTRL, 0);
	wr(onyx_csid + ONYX_CAM980_WM_CFG, 0);
	wr(onyx_csid + ONYX_CAM980_PATH_CFG0, 0);
	wr(onyx_csid + ONYX_CAM980_RX_CFG0, 0);
	wr(onyx_csid + ONYX_CAM980_RX_CFG1, 0);
	wr(onyx_csid + ONYX_CAM980_RESET_CFG, 1u << 4 | 1u);
	wr(onyx_csid + ONYX_CAM980_RESET_CMD, 2u);
	ms(2);
}

static uint32_t
onyx_buf_address(uint32_t i)
{
	return (uint32_t)((onyx_dma_mapped ? CAM_IOVA + (uint64_t)i * ONYX_BUF_BYTES : onyx_buf[i].pa) >> 8);
}

/* (with the lock) one that nobody has: neither the writer nor a reader, and not the newest; onyx_bufs when there is none */
static uint32_t
onyx_buf_free(void)
{
	for (uint32_t i = 0; i < onyx_bufs; i++) {
		bool taken = onyx_buf[i].readers != 0 || onyx_ready == (int)i;

		for (uint32_t q = 0; q < onyx_hw_count; q++) {
			taken |= onyx_hw[q] == i;
		}
		if (!taken) return i;
	}
	return onyx_bufs;
}

/* an address to the writer, taken from the next frame's start on (popsicle's wm_queue()) */
static void
onyx_buf_queue(uint32_t i)
{
	wr(onyx_csid + ONYX_CAM980_WM_ADDR, onyx_buf_address(i));
	wr(onyx_csid + ONYX_CAM980_WM_ADDR_CFG, 0);
	wr(onyx_csid + ONYX_CAM980_RUP_AUP, 0x00100010u);
}

/* (with the lock) the writer given what it may have more of: two, or one where there are only two in all */
static void
onyx_ring_fill(void)
{
	while (onyx_bufs > 1 && onyx_hw_count < MIN(2u, onyx_bufs - 1u)) {
		uint32_t i = onyx_buf_free();

		if (i == onyx_bufs) return;
		onyx_hw[onyx_hw_count++] = i;
		onyx_buf_queue(i);
	}
}

/* (with the lock) all of it back but what is being read; and the one the writer begins with */
static uint32_t
onyx_ring_reset(void)
{
	uint32_t first;

	onyx_hw_count = 0;
	onyx_ready = -1;
	first = onyx_buf_free();
	if (first == onyx_bufs) first = 0;      /* (all being read: that one's reader sees a torn picture, once) */
	onyx_hw[onyx_hw_count++] = first;
	return first;
}

/*
 * How many of the writer's are whole now, from the address it took last and whether it said "done" (read in that order): those
 * before the one it writes; that one too when it has said so. A "done" with the address of none of them is the first one's.
 */
static uint32_t
onyx_ring_done(uint32_t taken, bool done)
{
	for (uint32_t q = 0; q < onyx_hw_count; q++) {
		if (onyx_buf_address(onyx_hw[q]) == taken) {
			return q != 0 ? q : done;
		}
	}
	return done && onyx_hw_count != 0;
}

static bool onyx_csid_reset_done;

static bool
onyx_csid_arm(const struct onyx_cam_mode *m)
{
	const struct onyx_csid_way *way = &onyx_csid_ways[onyx_csid_way];
	const uint32_t vc = onyx_csid_vc, dt = 0x2b;

	if (onyx_csid == 0) onyx_csid = ml_io_map(ONYX_CSID_LITE0_PHYS, ONYX_CSID_LITE0_SIZE);
	if (onyx_csid == 0) return false;

	const unsigned kind = onyx_csid_rst_kind();

	/* (armed again: the path and its writer stop first) */
	wr(onyx_csid + ONYX_CAM980_PATH_CTRL, 0);
	wr(onyx_csid + ONYX_CAM980_WM_CFG, 0);
	onyx_csid_reset_done = false;
	if (kind != ONYX_RST_NONE) {
		wr(onyx_csid + ONYX_CAM980_TOP_CLEAR, 0xffffffffu);
		wr(onyx_csid + ONYX_CAM980_IRQ_CMD, 1u);
		wr(onyx_csid + ONYX_CAM980_TOP_MASK, 1u);
		if (kind == ONYX_RST_SOFT) {    /* (camera.ko: the receiver off before a software reset) */
			wr(onyx_csid + ONYX_CAM980_RX_CFG0, 0);
			wr(onyx_csid + ONYX_CAM980_RX_CFG1, 0);
		}
		wr(onyx_csid + ONYX_CAM980_RESET_CFG, kind == ONYX_RST_OLD ? 1u : 1u << 4 | 1u);
		wr(onyx_csid + ONYX_CAM980_RESET_CMD, kind == ONYX_RST_SOFT ? 2u : 1u);
		onyx_csid_reset_done = onyx_poll(onyx_csid, ONYX_CAM980_TOP_STATUS, 1u, 1u, 25000);
	}
	wr(onyx_csid + ONYX_CAM980_TOP_CLEAR, 0xffffffffu);
	wr(onyx_csid + ONYX_CAM980_BUF_CLEAR, 0xffffffffu);
	wr(onyx_csid + ONYX_CAM980_RX_CLEAR, 0xffffffffu);
	wr(onyx_csid + ONYX_CAM980_PATH_CLEAR, 0xffffffffu);
	wr(onyx_csid + ONYX_CAM980_IRQ_CMD, 1u);
	wr(onyx_csid + ONYX_CAM980_BUF_MASK, ONYX_CAM980_BUF_DONE);
	wr(onyx_csid + ONYX_CAM980_RX_MASK, 0xfffffffu);        /* (looked at by the frame loop, no interrupt is taken) */
	wr(onyx_csid + ONYX_CAM980_PATH_MASK, 0x3fffffffu);     /* (also the register update taken, bit 23, and what was refused) */
	wr(onyx_csid + ONYX_CAM980_TOP_MASK, 1u | 0x2000u | 0x100u | 0x10u);

	uint32_t rx = (m->lane_count - 1u) | (m->lane_assign << 4) | ((m->phy + 1u) << 20) | (m->cphy ? (1u << 24) : 0u);
	wr(onyx_csid + ONYX_CAM980_RX_CFG0, rx);
	wr(onyx_csid + ONYX_CAM980_RX_CFG1, (1u << 6) | 1u | (way->wide || vc > 3 ? 1u << 2 : 0) | (way->latch ? 1u << 13 : 0) |
	    (way->epd ? 1u << 8 : 0));
	wr(onyx_csid + ONYX_CAM980_RX_CAPTURE, 1u << 0 | 1u << 1 | (m->cphy ? 1u << 2 : 0) | dt << 4 | vc << 10 | vc << 15 |
	    dt << 20 | vc << 26);

	uint32_t path = (vc << 22) | (dt << 16) | ((uint32_t)way->decode << 12) | (1u << 6) | (2u << 8);
	wr(onyx_csid + ONYX_CAM980_PATH_CFG0, path);
	wr(onyx_csid + ONYX_CAM980_PATH_CTRL, 0);
	/*
	 * (12-23) camera.ko does not write this register on this receiver (its description says to leave it: capability bit 5),
	 * and popsicle's driver does not either. Ours did, and frames came in but none was started. Boot-arg cam_cfg1=1: as before.
	 */
	{
		uint32_t cfg1 = 0;

		(void)PE_parse_boot_argn("cam_cfg1", &cfg1, sizeof(cfg1));
		if (cfg1 != 0) wr(onyx_csid + ONYX_CAM980_PATH_CFG1, 1u << 15);
	}
	wr(onyx_csid + ONYX_CAM980_PATH_OVF, 9u);
	wr(onyx_csid + ONYX_CAM980_PATH_CFG0, path | (1u << 31));

	wr(onyx_csid + ONYX_CAM980_WM_CFG, 0);
	wr(onyx_csid + ONYX_CAM980_WM_IMG_CFG0, (m->height << 16) | (m->stride / 16u));
	wr(onyx_csid + ONYX_CAM980_WM_IMG_CFG1, 0);
	wr(onyx_csid + ONYX_CAM980_WM_IMG_CFG2, m->stride);
	wr(onyx_csid + ONYX_CAM980_WM_PACKER, 0);
	wr(onyx_csid + ONYX_CAM980_WM_FRAME_INCR, (m->stride * m->height) >> 8);
	wr(onyx_csid + ONYX_CAM980_WM_IRQ_PERIOD, 0);
	wr(onyx_csid + ONYX_CAM980_WM_IRQ_PATTERN, 1u);
	wr(onyx_csid + ONYX_CAM980_WM_PREFETCH, 1u);
	wr(onyx_csid + ONYX_CAM980_WM_PREF_MASK, 0xffffffffu);
	{
		uint32_t first;

		lck_mtx_lock(&onyx_cam_lock);
		first = onyx_ring_reset();
		lck_mtx_unlock(&onyx_cam_lock);
		onyx_taken_old = rd(onyx_csid + ONYX_CAM980_WM_TAKEN_ADDR);
		wr(onyx_csid + ONYX_CAM980_WM_ADDR, onyx_buf_address(first));
		wr(onyx_csid + ONYX_CAM980_WM_ADDR_CFG, 0);
	}
	wr(onyx_csid + ONYX_CAM980_WM_CFG, 1u);
	wr(onyx_csid + ONYX_CAM980_RUP_AUP, 0x00100010u);
	/*
	 * (12-22) The path resumes at the next frame's start. This was never written: a path set up in full and left halted, so
	 * no frame ever came out of it. The phone's camera.ko (cam_ife_csid_ver2_enable_path) and popsicle's driver both do it last.
	 */
	wr(onyx_csid + ONYX_CAM980_PATH_CTRL, 1u);
	return true;
}

static int
onyx_cam_open(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	lck_mtx_lock(&onyx_cam_lock);
	onyx_cam_want = true;
	onyx_cam_fault = false;
	lck_mtx_unlock(&onyx_cam_lock);
	thread_wakeup((event_t)&onyx_cam_want);
	return 0;
}

static int
onyx_cam_close(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	lck_mtx_lock(&onyx_cam_lock);
	onyx_cam_want = false;
	onyx_ready = -1;                /* (the next to open it gets no picture of this time) */
	bzero(cam_readers, sizeof(cam_readers));
	lck_mtx_unlock(&onyx_cam_lock);
	thread_wakeup((event_t)&onyx_cam_want);
	return 0;
}

/* (12-23: as popsicle's: a read of the header alone takes nothing, each process has its own place, a picture read stays whole) */
static int
onyx_cam_read(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	const bool header_only = (size_t)uio_resid(uio) <= sizeof(struct hakios_camera_frame);
	const int pid = proc_selfpid();
	struct hakios_camera_frame meta;
	struct onyx_buf *b;
	uint32_t bytes;
	uint64_t deadline;
	int err, n;

	clock_interval_to_deadline(1000, NSEC_PER_MSEC, &deadline);
	lck_mtx_lock(&onyx_cam_lock);
	if (!onyx_cam_want) {
		onyx_cam_want = true;
		thread_wakeup((event_t)&onyx_cam_want);
	}
	while ((onyx_ready < 0 || (!header_only && onyx_ready_seq == *cam_reader_seq(pid))) && !onyx_cam_fault) {
		if (lck_mtx_sleep_deadline(&onyx_cam_lock, LCK_SLEEP_DEFAULT, (event_t)&onyx_ready_seq, THREAD_INTERRUPTIBLE,
		    deadline) != THREAD_AWAKENED) {
			break;
		}
	}
	if (onyx_cam_fault || onyx_ready < 0 || (!header_only && onyx_ready_seq == *cam_reader_seq(pid))) {
		err = onyx_cam_fault ? EIO : EAGAIN;
		lck_mtx_unlock(&onyx_cam_lock);
		return err;
	}
	b = &onyx_buf[onyx_ready];
	meta = b->meta;
	if (!header_only) {
		b->readers++;
		*cam_reader_seq(pid) = onyx_ready_seq;
		onyx_cam_reads++;
	}
	lck_mtx_unlock(&onyx_cam_lock);

	n = (int)MIN((size_t)uio_resid(uio), sizeof(meta));
	err = uiomove((caddr_t)&meta, n, uio);
	if (header_only) return err;
	bytes = (uint32_t)MIN((uint64_t)uio_resid(uio), MIN((uint64_t)meta.stride * meta.height, (uint64_t)ONYX_BUF_BYTES));
	if (err == 0 && bytes != 0) {
		/* (the camera wrote it past the cache; a virtual address: with TRUE it would be taken for a physical one) */
		flush_dcache64((addr64_t)b->va, bytes, FALSE);
		err = uiomove((caddr_t)b->va, (int)bytes, uio);
	}
	lck_mtx_lock(&onyx_cam_lock);
	b->readers--;
	lck_mtx_unlock(&onyx_cam_lock);
	return err;
}

static int
onyx_cam_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	struct hakios_camera_command cmd;
	int err;

	if (uio_resid(uio) < (user_ssize_t)sizeof(cmd)) return EINVAL;
	if ((err = uiomove((caddr_t)&cmd, (int)sizeof(cmd), uio)) != 0) return err;
	lck_mtx_lock(&onyx_cam_lock);
	if (cmd.command == HAKIOS_CAMERA_SENSOR) {
		const uint32_t idx = onyx_mode_for(cmd.a, cmd.b);

		if (idx == ONYX_COUNT(onyx_modes)) {
			lck_mtx_unlock(&onyx_cam_lock);
			return ENODEV;                  /* (no telephoto: the sensor that runs goes on) */
		}
		onyx_cam_want_idx = idx;
		thread_wakeup((event_t)&onyx_cam_want);
	} else if (cmd.command == HAKIOS_CAMERA_EXPOSURE) {
		onyx_ae_lines = cmd.a;
		onyx_ae_gain = cmd.b;
		onyx_ae_fll = cmd.c;
		onyx_ae_dirty = true;
	} else if (cmd.command == HAKIOS_CAMERA_FOCUS) {
		onyx_lens_want = MIN(cmd.a, 1023u);     /* (moved by the frame loop) */
	}
	lck_mtx_unlock(&onyx_cam_lock);
	return 0;
}

/* a whole picture waited for (MS at most): the newest is the readers' then, and the writer has its next address; false: none */
static bool
onyx_frame_take(const struct onyx_cam_mode *m, uint32_t wait_ms)
{
	uint32_t whole = 0, last;
	struct hakios_camera_frame *f;
	struct onyx_exposure taken_with;

	for (uint32_t waited = 0;; waited++) {
		/* (the address first: a frame that ends in between is still the one it names) */
		const uint32_t taken = rd(onyx_csid + ONYX_CAM980_WM_TAKEN_ADDR);
		const bool done = (rd(onyx_csid + ONYX_CAM980_BUF_STATUS) & ONYX_CAM980_BUF_DONE) != 0;

		if (done) {
			wr(onyx_csid + ONYX_CAM980_BUF_CLEAR, 0xffffffffu);
			wr(onyx_csid + ONYX_CAM980_IRQ_CMD, 1u);
		}
		if (taken != onyx_taken_old) onyx_taken_old = 0;
		if ((whole = onyx_ring_done(onyx_taken_old == 0 ? taken : 0, done)) != 0) break;
		if (waited >= wait_ms) return false;
		if (onyx_hw_count < 2) {
			/* (none was free at the last picture: a reader may be done with its own by now, and the writer waits for it) */
			lck_mtx_lock(&onyx_cam_lock);
			onyx_ring_fill();
			lck_mtx_unlock(&onyx_cam_lock);
		}
		ms(1);
	}
	lck_mtx_lock(&onyx_cam_lock);
	last = onyx_hw[whole - 1];
	if (onyx_bufs > 1) {
		onyx_hw_count -= whole;
		for (uint32_t q = 0; q < onyx_hw_count; q++) onyx_hw[q] = onyx_hw[q + whole];
	}
	onyx_ready = (int)last;
	f = &onyx_buf[last].meta;
	memset(f, 0, sizeof(*f));
	memcpy(f->magic, HAKIOS_CAMERA_MAGIC, 8);
	f->header_bytes = sizeof(*f);
	f->width = m->width;
	f->height = m->height;
	f->stride = m->stride;
	f->format = 1;
	f->bayer = m->bayer;
	f->black = m->black;
	f->sequence = ++onyx_ready_seq;
	f->time = mach_absolute_time();
	taken_with = onyx_ae_frame();
	f->exposure_lines = taken_with.lines;
	f->line_ns = m->line_ns;
	f->gain = taken_with.gain;
	f->gain_unity = m->gain_unity;
	f->gain_max = m->gain_max;
	f->frame_lines = taken_with.fll;
	f->frame_lines_min = m->fll_min;
	f->frame_lines_max = m->fll_max;
	f->margin = m->margin;
	f->sensor = m->ios_id;
	f->focus = onyx_lens_at;
	strlcpy(f->chip, m->chip, sizeof(f->chip));
	f->upside_down = m->upside_down;
	f->darwin_back = 1;
	f->darwin_front = 2;
	if (onyx_bufs > 1 && onyx_hw_count == 0 && onyx_buf_free() == onyx_bufs) {
		onyx_ready = -1;                /* (all the others are being read: this one goes back, its picture is dropped) */
	}
	onyx_ring_fill();
	lck_mtx_unlock(&onyx_cam_lock);
	return true;
}

static const struct cdevsw onyx_cam_cdevsw = {
	.d_open = onyx_cam_open, .d_close = onyx_cam_close,
	.d_read = onyx_cam_read, .d_write = onyx_cam_write,
	.d_ioctl = eno_ioctl, .d_stop = eno_stop, .d_reset = eno_reset,
	.d_select = eno_select, .d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0,
};

static void
onyx_cam_thread(__unused void *parameter, __unused wait_result_t result)
{
	uint32_t active_idx = ~0u;
	/* (12-17) what the frame loop saw, said each second for the stream's first 30 s, then each 10 s: the overlay's "cam" line */
	uint64_t window_start = 0, stream_start = 0;
	uint32_t frames_window = 0, misses_window = 0, misses_total = 0;

	tlmm = ml_io_map(TLMM_PHYS, TLMM_SIZE);
	gcc = ml_io_map(GCC_PHYS, GCC_SIZE);
	mclkcc = ml_io_map(MCLKCC_PHYS, MCLKCC_SIZE);
	cmd_db = ml_io_map(CMD_DB_PHYS, CMD_DB_SIZE);
	rsc = ml_io_map(ONYX_RSC_PHYS, RSC_SIZE);
	if (tlmm == 0 || gcc == 0 || mclkcc == 0 || cmd_db == 0 || rsc == 0) {
		say("onyx cam: MMIO map failed\n");
		thread_terminate(current_thread());
	}
	{
		uint32_t ring = ONYX_BUFS;

		(void)PE_parse_boot_argn("cam_ring", &ring, sizeof(ring));
		ring = MIN(MAX(ring, 1u), ONYX_BUFS);
		while (onyx_bufs < ring && kmem_alloc_contig(kernel_map, &onyx_buf[onyx_bufs].va, ONYX_BUF_BYTES, 0, 0, 0,
		    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) == KERN_SUCCESS) {
			struct onyx_buf *b = &onyx_buf[onyx_bufs++];

			b->pa = kvtophys(b->va);
			/* (its zeroes out of the cache now: written back later they would land on a frame the camera has put there) */
			flush_dcache64((addr64_t)b->va, ONYX_BUF_BYTES, FALSE);
		}
	}
	if (onyx_bufs == 0) {
		say("onyx cam: failed to allocate 16 MB of contiguous memory\n");
		thread_terminate(current_thread());
	}
	onyx_dma_size = onyx_bufs * ONYX_BUF_BYTES;

	int major = cdevsw_add(-1, &onyx_cam_cdevsw);
	if (major < 0 || devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "hakios-camera") == NULL) {
		say("onyx cam: /dev/hakios-camera creation failed\n");
		thread_terminate(current_thread());
	}
	onyx_ae_true = onyx_cam_new("cam_ae");
	onyx_cam_want_idx = onyx_mode_for(1, 0);
	say("onyx cam: SM8735 CamSS 980 ready on /dev/hakios-camera (back=IMX882, front=OV20B40, ultra wide=OV08F)\n");

	for (;;) {
		lck_mtx_lock(&onyx_cam_lock);
		while (!onyx_cam_want || onyx_cam_fault) {      /* (a fault: until the next open) */
			if (active_idx != ~0u) {
				onyx_sensor_stop(&onyx_modes[active_idx]);
				if (onyx_bufs > 1) onyx_csid_stop();    /* (addresses it still has would be the next start's first) */
				active_idx = ~0u;
			}
			lck_mtx_sleep(&onyx_cam_lock, LCK_SLEEP_DEFAULT, (event_t)&onyx_cam_want, THREAD_UNINT);
		}
		uint32_t want = onyx_cam_want_idx;
		lck_mtx_unlock(&onyx_cam_lock);

		if (active_idx != want) {
			if (active_idx != ~0u) {
				onyx_sensor_stop(&onyx_modes[active_idx]);
				if (onyx_bufs > 1) onyx_csid_stop();
				active_idx = ~0u;
			}
			const struct onyx_cam_mode *m = &onyx_modes[want];
			say("onyx cam: starting %s (%ux%u RAW10)\n", m->name, m->width, m->height);
			{
				uint32_t only = 0;

				if (PE_parse_boot_argn("cam_way", &only, sizeof(only)) && only != 0) {
					onyx_csid_way = MIN(only, (uint32_t)ONYX_COUNT(onyx_csid_ways)) - 1;
				}
			}
			const char *stage = !onyx_smmu_on() ? "SMMU" : !onyx_clocks_on(m) ? "clocks" : !onyx_phy_on(m) ? "PHY" :
			    !onyx_sensor_power(m, true) ? "power" : !onyx_sensor_init(m) ? "sensor" : !onyx_csid_arm(m) ? "CSID" : NULL;
			if (stage != NULL) {
				say("onyx cam: FAILED at %s: %s\n", stage, m->name);
				(void)onyx_sensor_power(m, false);
				onyx_cam_fault = true;
				thread_wakeup((event_t)&onyx_ready_seq);
				ms(500);
				continue;
			}
			onyx_ae_fll = m->fll_min;
			onyx_ae_lines = m->fll_min - m->margin;
			onyx_ae_gain = m->gain_default;
			onyx_ae_dirty = false;
			onyx_ae_now = (struct onyx_exposure){ onyx_ae_lines, onyx_ae_gain, onyx_ae_fll };
			for (unsigned i = 0; i < ONYX_AE_LATE; i++) onyx_ae_was[i] = onyx_ae_now;
			onyx_sensor_apply_ae(m, onyx_ae_lines, onyx_ae_gain, onyx_ae_fll);
			onyx_lens_start(m);
			(void)onyx_sensor_stream(m, true);
			lck_mtx_lock(&onyx_cam_lock);
			onyx_ring_fill();               /* (the second one: popsicle gives it once the sensor sends) */
			lck_mtx_unlock(&onyx_cam_lock);
			active_idx = want;
			stream_start = window_start = mach_absolute_time();
			frames_window = misses_window = misses_total = 0;
			say("onyx cam: %s streaming: waiting for its first frame\n", m->name);
		}

		const struct onyx_cam_mode *m = &onyx_modes[active_idx];
		if (onyx_ae_dirty) {
			lck_mtx_lock(&onyx_cam_lock);
			onyx_ae_now = onyx_ae_held(m, onyx_ae_lines, onyx_ae_gain, onyx_ae_fll);
			onyx_ae_dirty = false;
			lck_mtx_unlock(&onyx_cam_lock);
			onyx_sensor_apply_ae(m, onyx_ae_now.lines, onyx_ae_now.gain, onyx_ae_now.fll);
		}
		onyx_lens_step(m);
		{
			uint64_t now = mach_absolute_time(), since_ns, stream_ns;

			absolutetime_to_nanoseconds(now - window_start, &since_ns);
			absolutetime_to_nanoseconds(now - stream_start, &stream_ns);
			if (since_ns >= (stream_ns < 30ull * NSEC_PER_SEC ? 1ull : 10ull) * NSEC_PER_SEC) {
				uint32_t fsr = onyx_smmu_cb != 0 ? rd(onyx_smmu_cb + 0x058u) : 0;

				if (frames_window != 0) {
					onyx_csid_gave = true;
					onyx_kind_dry = 0;
					say("onyx cam: %s %u frames in %llu ms (%u missed in all); SMMU fault %#x\n", m->name, frames_window,
					    since_ns / NSEC_PER_MSEC, misses_total, fsr);
					/* (2026-12-23: the lines, frames and pictures iOS took a second, exposure, gain, focus: 40 characters are shown) */
					say("onyx cam: more: %u f%llu r%llu e%u g%u l%u q%x o%x\n", m->height, (frames_window * 1000ull + 500) / (since_ns / NSEC_PER_MSEC),
					    (onyx_cam_reads * 1000ull + 500) / (since_ns / NSEC_PER_MSEC), onyx_ae_now.lines, onyx_ae_now.gain,
					    onyx_lens_at == HAKIOS_CAMERA_NO_FOCUS ? 0 : onyx_lens_at, onyx_noc_told, rd(onyx_csid + ONYX_CAM980_BUS_OVERFLOW));
					wr(onyx_csid + ONYX_CAM980_BUS_CLEAR, rd(onyx_csid + ONYX_CAM980_BUS_OVERFLOW));    /* (as popsicle's loop) */
				} else {
					say("onyx cam: %s NO FRAME for %llu ms: csid top %#x rx %#x path %#x buf %#x; SMMU fault %#x\n", m->name,
					    since_ns / NSEC_PER_MSEC, rd(onyx_csid + ONYX_CAM980_TOP_STATUS), rd(onyx_csid + ONYX_CAM980_RX_STATUS),
					    rd(onyx_csid + ONYX_CAM980_PATH_STATUS), rd(onyx_csid + ONYX_CAM980_BUF_STATUS), fsr);
					/* (the last said is the overlay's, 40 characters: receiver, path, done, SMMU, writer, overflow, size) */
					say("onyx cam: NF%u r%x p%x b%x s%x w%x o%x v%x\n", onyx_csid_way + 1, rd(onyx_csid + ONYX_CAM980_RX_STATUS),
					    rd(onyx_csid + ONYX_CAM980_PATH_STATUS), rd(onyx_csid + ONYX_CAM980_BUF_STATUS), fsr,
					    rd(onyx_csid + ONYX_CAM980_WM_TAKEN_ADDR), rd(onyx_csid + ONYX_CAM980_BUS_OVERFLOW),
					    rd(onyx_csid + ONYX_CAM980_BUS_SIZE) | rd(onyx_csid + ONYX_CAM980_BUS_VIOLATION) << 8);
					{
						uint32_t refused = rd(onyx_csid + ONYX_CAM980_RX_UNMAP_HDR);

						uint32_t bad = rd(onyx_csid + ONYX_CAM980_RX_CRC_ERRORS);

						const unsigned kind = onyx_csid_rst_kind();
						uint32_t path = rd(onyx_csid + ONYX_CAM980_PATH_STATUS), halted = 0, clean = 1;
						const uint32_t clocks[] = { ONYX_CAMCC_IFE_LITE_CBCR, ONYX_CAMCC_IFE_CSID_CBCR,
						    ONYX_CAMCC_IFE_CPHY_CBCR, ONYX_CAMCC_IFE_AHB_CBCR, ONYX_CAMCC_CAMNOC_IFE_CBCR,
						    ONYX_CAMCC_PHY_RX_CBCR(m->phy) };

						onyx_csid_note();
						for (unsigned i = 0; i < ONYX_COUNT(clocks); i++) {
							halted |= (rd(onyx_camcc + clocks[i]) >> 31) << i;
						}
						onyx_csid_look(m);
						path |= rd(onyx_csid + ONYX_CAM980_PATH_STATUS);
						onyx_csid_told[kind].pic |= (uint8_t)onyx_csid_seen[0];
						onyx_csid_told[kind].foc |= (uint8_t)onyx_csid_seen[1];
						onyx_csid_told[kind].frm |= (uint8_t)onyx_csid_seen[2];
						onyx_csid_told[kind].done |= onyx_csid_reset_done;
						onyx_csid_told[kind].path |= path;
						/*
						 * (the overlay's second line, 40 characters: the try that came furthest, its reset (o the old, h at
						 * once, s software, n none), how far, receiver, path, overflow and size; then the channels, a bit each,
						 * on which a picture, focus data and frame marks came in any try, and the clocks halted)
						 */
						{
							uint8_t pic = 0, foc = 0, frm = 0;

							for (unsigned i = 0; i < ONYX_RSTS; i++) {
								pic |= onyx_csid_told[i].pic;
								foc |= onyx_csid_told[i].foc;
								frm |= onyx_csid_told[i].frm;
							}
							say("onyx cam: more: %u%c%u r%x p%x o%x v%x %x.%x.%x k%x q%x\n", onyx_csid_best.way + 1,
							    "ohsn"[onyx_csid_best.kind], onyx_csid_best.far, onyx_csid_best.rx, onyx_csid_best.path,
							    onyx_csid_best.ovf, onyx_csid_best.size, pic, foc, frm, halted, onyx_noc_told);
						}
						say("onyx way %u.%u reset %u: bad packets %u, path %#x\n", onyx_csid_way + 1, onyx_csid_vc, kind, bad, path);
						/* (a picture on another channel only: that one next, whatever header was refused) */
						if (onyx_csid_seen[0] != 0 && !(onyx_csid_seen[0] & 1)) {
							refused = (uint32_t)__builtin_ctz(onyx_csid_seen[0]) << 22 | 0x2bu << 16 | m->width * 10 / 8;
						}
						/* (2026-12-23) a mode never seen on a phone that gives nothing for 4 s: the sensor's usual one from now on */
						if (m->kind != ONYX_KIND_USUAL && ++onyx_kind_dry >= 4) {
							onyx_kind_dry = 0;
							onyx_kind_bad |= 1u << active_idx;
							say("onyx cam: %ux%u gives no frame: the usual mode instead\n", m->width, m->height);
							lck_mtx_lock(&onyx_cam_lock);
							if (onyx_cam_want_idx == active_idx) onyx_cam_want_idx = onyx_mode_for(m->ios_id, 0);
							lck_mtx_unlock(&onyx_cam_lock);
							onyx_sensor_stop(m);
							onyx_csid_stop();
							active_idx = ~0u;
							continue;
						}
						onyx_csid_next(m, refused);
						/*
						 * (12-23) Set up again under a sensor that sends, the receiver went dead: not even a packet's start.
						 * So a try is a whole start now: the sensor stopped, the receiver reset, then all of it in the order
						 * above, the receiver ready before the sensor sends. Boot-arg cam_clean=0: as before.
						 */
						(void)PE_parse_boot_argn("cam_clean", &clean, sizeof(clean));
						if (clean != 0) {
							onyx_sensor_stop(m);
							onyx_csid_stop();
							active_idx = ~0u;
							continue;
						}
						(void)onyx_csid_arm(m);
						lck_mtx_lock(&onyx_cam_lock);
						onyx_ring_fill();
						lck_mtx_unlock(&onyx_cam_lock);
					}
				}
				window_start = now;
				frames_window = misses_window = 0;
				onyx_cam_reads = 0;
			}
		}
		if (!onyx_frame_take(m, 200)) {
			misses_window++;
			misses_total++;
		} else {
			frames_window++;
			thread_wakeup((event_t)&onyx_ready_seq);
		}
	}
}

static void
onyx_cam_init(void)
{
	thread_t thread;

	if (kernel_thread_start(onyx_cam_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}
