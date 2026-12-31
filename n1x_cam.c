// SPDX-License-Identifier: GPL-2.0-only
/*
 * NVIDIA N1X / MediaTek mt8991 ISP8 V4L2 Camera Driver (OmniVision OV08X40)
 *
 * Copyright (C) 2026 Peter Favrholdt <linux@how.dk>
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/platform_device.h>
#include <linux/i2c.h>
#include <linux/kthread.h>
#include <linux/sched/rt.h>
#include <linux/cpumask.h>
#include <linux/workqueue.h>
#include <linux/interrupt.h>
#include <linux/wait.h>
#include <linux/completion.h>
#include <linux/atomic.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/vmalloc.h>
#include <linux/iommu.h>
#include <linux/acpi.h>
#include <linux/arm-smccc.h>
#include <linux/gpio.h>
#include <linux/gpio/driver.h>
#include <linux/gpio/consumer.h>
#include <linux/suspend.h>
#include <crypto/sha2.h>
#include <linux/videodev2.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-event.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-vmalloc.h>

#include "ov08x40_regs.h"
#include "n1x_rnr_tables.h"
#include "n1x_ltm_tables.h"
#include "n1x_p2_tables.h"
#include "n1x_c3d_tables.h"

#define DRV_NAME        "n1x_cam"
#define MAX_RAW_W       3840
#define MAX_RAW_H       2400
#define MAX_RAW_STRIDE  4800 /* 3840 * 10 / 8 */
#define MAX_RAW_SIZE    (MAX_RAW_STRIDE * MAX_RAW_H) /* 11,520,000 bytes */
#define MAX_NV12_SIZE   (MAX_RAW_W * MAX_RAW_H * 3 / 2) /* 13,824,000 bytes */
#define MAX_U02A_SIZE   PAGE_ALIGN(MAX_RAW_STRIDE * MAX_RAW_H * 3U / 2U) /* 17,280,000 bytes (4K 10-bit U02A) */
#define MAX_DMA_BUF_SZ  MAX_U02A_SIZE
#define RAW_IOVA_BASE0   0x80000000UL
#define RAW_IOVA_BASE1   0x84000000UL
#define RAW_IOVA_BASE2   0x86000000UL
#define RAW_IOVA_BASE3   0x88000000UL
#define LSC_IOVA_BASE    0x82000000UL
#define LSC_TBL_SIZE     SZ_32K
#define LSC_FW_SIZE      (3 * LSC_TBL_SIZE)
#define LSC_BUF_SIZE     (4 * LSC_TBL_SIZE) /* CT0/CT1/CT2 + Slot 3 live CT-blended 32KB table */
#define LTMSGO_IOVA_BASE 0x82040000UL
#define LTMSGO_BUF_SIZE  SZ_4K
#define LTMSBO_IOVA_BASE 0x82050000UL
#define LTMSBO_BUF_SIZE  SZ_32K
#define AAHO_IOVA_BASE   0x82060000UL
#define AAHO_BUF_SIZE    SZ_4K
#define AAO_IOVA_BASE    0x82080000UL
#define AAO_BUF_SIZE     SZ_512K
#define FLKO_IOVA_BASE   0x82100000UL
#define FLKO_BUF_SIZE    SZ_128K

/* Hardware physical addresses (mt8991 / N1X) */
#define MBOX0_PHYS      0x31160000UL
#define MBOX1_PHYS      0x31170000UL
#define GCE0_PHYS       0x33110000UL
#define GCE0_SIZE       0x8000UL
#define GCE_CMD_IOVA    0x80000000UL
#define GCE_CMD_SIZE    SZ_32K
#define IMGSYS_CQ_IOVA  0x90000000UL
#define IMGSYS_CQ_SIZE  SZ_512K
#define IMGSYS_IN0_IOVA 0x82000000UL
#define IMGSYS_IN1_IOVA 0x84000000UL
#define IMGSYS_IN2_IOVA 0x86000000UL
#define IMGSYS_IN3_IOVA 0x8c000000UL
#define IMGSYS_OUT0_IOVA 0x88000000UL
#define IMGSYS_OUT1_IOVA 0x8a000000UL
#define IMGSYS_OUT_SIZE  PAGE_ALIGN(MAX_RAW_STRIDE * MAX_RAW_H * 3U / 2U) /* 10-bit U02A IMG4O pre-TNC TNR ref up to 3840x2400 */
#define IMGSYS_TNRW0_IOVA 0x95000000UL
#define IMGSYS_TNRW1_IOVA 0x96000000UL
#define IMGSYS_TNRWI_SIZE PAGE_ALIGN(3840U * 2400U)
#define IMGSYS_TRAW_CQ_IOVA 0x97000000UL
#define IMGSYS_TRAW_CQ_SIZE SZ_256K
#define IMGSYS_TNCS_IOVA    0x97100000UL
#define IMGSYS_TNCS_SIZE    SZ_512K
#define IMGSYS_PYR_F1_IOVA  0x93000000UL
#define IMGSYS_PYR_F1_SIZE  PAGE_ALIGN(2400U * 1200U * 3U / 2U) /* 10-bit U02A F1 up to 1920x1200 (4.12 MB) */
#define IMGSYS_PYR_F2_IOVA  0x93600000UL
#define IMGSYS_PYR_F2_SIZE  PAGE_ALIGN(1200U * 600U * 3U / 2U)  /* 10-bit U02A F2 up to 960x600 (1.03 MB) */
#define IMGSYS_PYR_F3_IOVA  0x93800000UL
#define IMGSYS_PYR_F3_SIZE  PAGE_ALIGN(608U * 300U * 3U / 2U)   /* 10-bit U02A F3 up to 480x300 (276 KB) */
#define IMGSYS_ME_L0_0_IOVA 0x98600000UL
#define IMGSYS_ME_L0_1_IOVA 0x98680000UL
#define IMGSYS_ME_L0_SIZE   SZ_512K
#define IMGSYS_ME_L1_0_IOVA 0x98700000UL
#define IMGSYS_ME_L1_1_IOVA 0x98720000UL
#define IMGSYS_ME_L1_SIZE   SZ_128K
#define IMGSYS_ME_CQ_IOVA   0x98800000UL
#define IMGSYS_ME_CQ_SIZE   SZ_128K
#define IMGSYS_ME_WORK_IOVA 0x98840000UL
#define IMGSYS_ME_WORK_SIZE SZ_4M
#define ME_OFF_MV_L0_0      0x000000U
#define ME_OFF_MV_L0_1      0x020000U
#define ME_OFF_MV_L1_0      0x040000U
#define ME_OFF_MV_L1_1      0x050000U
#define ME_OFF_CONF         0x060000U
#define ME_OFF_WMAP_X       0x070000U /* 256 KB: up to (576/2+1)x(360/2+1) = 289x181x4 (1168B stride = 207 KB) */
#define ME_OFF_WMAP_Y       0x0b0000U /* 256 KB */
#define ME_OFF_FMB_L0       0x0f0000U
#define ME_OFF_FMB_L1       0x100000U
#define ME_OFF_BKI_L0       0x110000U
#define ME_OFF_BKI_L1       0x120000U
#define ME_OFF_FST          0x130000U
#define ME_OFF_FMV          0x140000U
#define ME_OFF_GLBMAP_X     0x150000U
#define ME_OFF_GLBMAP_Y     0x190000U
#define ME_OFF_MM_MIL       0x1d0000U
#define ME_OFF_MM_FST       0x1e0000U
#define ME_OFF_SCRATCH_0    0x200000U /* 256 KB (safe for WMAP-sized 3-pass outputs) */
#define ME_OFF_SCRATCH_1    0x240000U /* 256 KB */
#define ME_OFF_SCRATCH_2    0x280000U /* 256 KB */
#define ME_OFF_SCRATCH_3    0x2c0000U /* 256 KB */
#define ME_OFF_SCRATCH_4    0x300000U /* 256 KB (end 0x340000 < 4 MB) */
#define IMGSYS_F1_OUT0_IOVA 0x91000000UL
#define IMGSYS_F1_OUT1_IOVA 0x91800000UL
#define IMGSYS_F1_OUT_SIZE  PAGE_ALIGN(2400U * 1200U * 3U / 2U) /* 10-bit U02A F1 up to 1920x1200 */
#define IMGSYS_F2_OUT0_IOVA 0x92000000UL
#define IMGSYS_F2_OUT1_IOVA 0x92200000UL
#define IMGSYS_F2_OUT_SIZE  PAGE_ALIGN(1200U * 600U * 3U / 2U)  /* 10-bit U02A F2 up to 960x600 */
#define IMGSYS_F3_OUT0_IOVA 0x92400000UL
#define IMGSYS_F3_OUT1_IOVA 0x92480000UL
#define IMGSYS_F3_OUT_SIZE  PAGE_ALIGN(608U * 300U * 3U / 2U)   /* 10-bit U02A F3 up to 480x300 */
#define IMGSYS_MCNR_AUX_IOVA 0x99600000UL
#define IMGSYS_MCNR_AUX_SIZE (10U * SZ_1M)
#define MCNR_OFF_TNRMO_F1    0x000000U /* 2.25 MB (up to 1920x1200) */
#define MCNR_OFF_TNRMO_F2    0x240000U /* 640 KB (up to 960x600) */
#define MCNR_OFF_TNRMO_F3    0x2e0000U /* 192 KB (up to 480x300) */
#define MCNR_OFF_TNRW_F1_0   0x310000U /* 2.25 MB F1 TNRW ping-pong A */
#define MCNR_OFF_TNRW_F1_1   0x550000U /* 2.25 MB F1 TNRW ping-pong B */
#define MCNR_OFF_TNRW_F2_0   0x790000U /* 640 KB F2 TNRW ping-pong A */
#define MCNR_OFF_TNRW_F2_1   0x830000U /* 640 KB F2 TNRW ping-pong B */
#define MCNR_OFF_TNRW_F3_0   0x8d0000U /* 192 KB F3 TNRW ping-pong A */
#define MCNR_OFF_TNRW_F3_1   0x900000U /* 192 KB F3 TNRW ping-pong B */
#define MCNR_OFF_PYR_F4      0x930000U /* 80 KB 10-bit U02A / NV12 TRAW F4 (up to 240x152) */
#define MCNR_OFF_F4_OUT_0    0x944000U /* 80 KB F4 denoised history ping-pong A */
#define MCNR_OFF_F4_OUT_1    0x958000U /* 80 KB F4 denoised history ping-pong B */
#define MCNR_OFF_TNRMO_F4    0x96c000U /* 48 KB F4 TNRMO motion map Y8 */
#define MCNR_OFF_TNRW_F4_0   0x978000U /* 48 KB F4 TNRW ping-pong A */
#define MCNR_OFF_TNRW_F4_1   0x984000U /* 48 KB F4 TNRW ping-pong B */
#define MCNR_OFF_TNRSO_0     0x990000U /* 16 KB DIP_A TNRSO/TNRSI stats ping-pong A */
#define MCNR_OFF_TNRSO_1     0x994000U /* 16 KB DIP_A TNRSO/TNRSI stats ping-pong B */
#define MCNR_OFF_WPE_WMAP_X  0x998000U /* 16 KB WPE_EIS LDC/identity X warp map */
#define MCNR_OFF_WPE_WMAP_Y  0x99c000U /* 16 KB WPE_EIS LDC/identity Y warp map */
#define MCNR_OFF_PYR_F5      0x9a0000U /* 32 KB TRAW F5 1/32x (up to 120x72) */
#define MCNR_OFF_F5_OUT_0    0x9a8000U /* 32 KB F5 denoised history ping-pong A */
#define MCNR_OFF_F5_OUT_1    0x9b0000U /* 32 KB F5 denoised history ping-pong B */
#define MCNR_OFF_TNRMO_F5    0x9b8000U /* 16 KB F5 TNRMO motion map Y8 */
#define MCNR_OFF_TNRW_F5_0   0x9bc000U /* 16 KB F5 TNRW ping-pong A */
#define MCNR_OFF_TNRW_F5_1   0x9c0000U /* 16 KB F5 TNRW ping-pong B */
#define MCNR_OFF_PYR_F6      0x9c4000U /* 16 KB TRAW F6_C 1/64x (F6 IDI input) */
#define MCNR_OFF_F6_P        0x9c8000U /* 16 KB TRAW F6_P 1/64x (warped-history pyramid warped history) */
#define MCNR_OFF_IDI_OUT     0x9cc000U /* 16 KB DIP_A F6 IDI output -> F5 RECI_D1 */
#define MCNR_OFF_CONF_F3     0x9d0000U /* 4 KB TRAW downscaled ME CONF for F3 when f3 < conf */
#define MCNR_OFF_CONF_F4     0x9d1000U /* 4 KB TRAW downscaled ME CONF for F4 */
#define MCNR_OFF_CONF_F5     0x9d2000U /* 4 KB TRAW downscaled ME CONF for F5 */
#define MCNR_OFF_CONF_F6     0x9d3000U /* 4 KB TRAW downscaled ME CONF for F6 (end 0x9d4000 < 10 MB) */
#define IMGSYS_WPE_CQ_IOVA  0x9b000000UL
#define IMGSYS_WPE_CQ_SIZE  (4U * SZ_128K) /* 0x00000=OMC_TNR DL, 0x20000=WPE_EIS, 0x40000=PQDIP_B, 0x60000=PREP M2M */
#define IMGSYS_WPE_OUT_IOVA 0x9b100000UL
#define IMGSYS_WPE_OUT_SIZE MAX_U02A_SIZE /* 17.28 MB: supports 4K 10-bit U02A warped-history pyramid & NV12 staging */
#define IMGSYS_VB2_IOVA_BASE 0xa0000000UL
#define IMGSYS_VB2_SLOT_SIZE 0x01400000UL /* 20 MB per VB2 NV12/YUYV slot (4K YUYV = 18.43 MB) */
#define IMGSYS_VB2_MAX_SLOTS 24U          /* 0xa0000000..0xbdfe0000 (32-bit SMMU range) */
#define GCE_EV_TRAW_THR0_DONE  1U
#define GCE_EV_LTRAW_THR0_DONE 9U   /* 0x34040000 = ltraw-cq-thread0-frame-done (PD 8, parallel pyramid!) */
#define GCE_EV_ME_DONE         19U
#define GCE_EV_DIP_THR0_DONE   61U
#define GCE_EV_WPE_EIS_THR0    72U
#define GCE_EV_PQDIP_A_THR0    78U  /* 0x34210000 = pqa-cq-thread0-frame-done (0x34210000) */
#define GCE_EV_OMC_TNR_THR0    90U  /* 0x34540000 = omc-tnr-cq-thread0-frame-done (PD 11, DL -> TRAW/DIP) */
#define GCE_EV_PQDIP_B_THR0    96U  /* 0x34510000 = pqb-cq-thread0-frame-done (PD 11, HW digital zoom!) */
#define GCE_EV_WPE_TNR_THR0    108U /* 0x34600000 = wpe-lite-cq-thread0-frame-done (PD 12) */
#define GCE_EV_OMC_LITE_THR0   116U /* 0x34640000 = omc-lite-cq-thread0-frame-done (PD 12, weight-map warp) */
#define IMGSYS_MAIN_P   0x34000000UL
#define DIP_TOP_PHYS    0x34100000UL
#define DIP_NR1_PHYS    0x34110000UL
#define DIP_NR2_PHYS    0x34130000UL
#define PQDIP_A_PHYS    0x34500000UL
#define IMG_VCORE_PHYS  0x34700000UL /* TRAW_TOP */
#define IMGSYS_CG_PHYS  0x34780000UL
#define ROT0_PHYS       0x18010000UL
#define CCU0_PHYS       0x3C080000UL
#define CCU0_SIZE       0x50000UL
#define CCU_CTL_OFF     0x30000UL
#define CCU_IPC_TRIG    0x300A0UL
#define CCU_IPC_HDR     0x3C0C8UL
#define CCU_IPC_BUF     0x3C0E4UL

#define RXANA_A_PHYS    0x12A10000UL
#define RXANA_B_PHYS    0x12A11000UL
#define DPHY_PHYS       0x12A12000UL
#define MAC_TOP_PHYS    0x12A14000UL
#define MAC_CSIA_PHYS   0x12A15000UL

#define OUTMUX0_PHYS    0x3A100000UL
#define OUTMUX0_IN_PHYS 0x3A108000UL
#define OUTMUX6_PHYS    0x3A160000UL
#define OUTMUX6_IN_PHYS 0x3A168000UL
#define CAMSV0_CENT_P   0x3A500000UL
#define CAMSV0_DMA_P    0x3A501000UL
#define RAW_A_PHYS      0x3A800000UL
#define RAW_A_DMA_PHYS  0x3A810000UL
#define RMS_A_PHYS      0x3A840000UL
#define YUV_A_PHYS      0x3A880000UL
#define YUV_A_DMA_PHYS  0x3A890000UL

#define OV08X40_I2C_BUS  0
#define OV08X40_I2C_ADDR 0x10

struct n1x_buf {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
	u64 imgsys_iova;
	size_t imgsys_mapped_sz;
};

struct n1x_res {
	u32 w;
	u32 h;
};

static const struct n1x_res n1x_resolutions[] = {
	{ 1280, 720 },
	{ 1920, 1080 },
	{ 1920, 1200 },
	{ 2560, 1440 },
	{ 2592, 1944 },
	{ 3840, 2160 },
	{ 3840, 2400 },
	{ 960, 600 },
	{ 640, 480 },
	{ 640, 360 },
};

struct n1x_fps_mode {
	u32 fps;
	u16 vts_bin;  /* 1920x1200 / 1920x1080 2x2-binned VTS (96 MHz, HTS=720) */
	u16 vts_full; /* 3840x2400 / 3840x2160 full-res VTS (96 MHz, HTS=640) */
};

static const struct n1x_fps_mode n1x_fps_modes[] = {
	/*
	 * N1X MCLK0 runs at 24.0 MHz (SCLK = 120.0 MHz, MIPI = 1000 Mbps/lane,
	 * matching SENINF/DPHY calibration with zero packet drops in 4K & FHD):
	 * - 1920x1200 / 1920x1080 binned (HTS = 720): 166,666.7 lines/s
	 * - 3840x2400 / 3840x2160 full (HTS = 640): 187,500.0 lines/s
	 * Sorted descending so V4L2 apps (guvcview, etc.) list 60/50 fps above 30 fps.
	 */
	{ 60, 0x0ada, 0x186a },
	{ 50, 0x0d05, 0x186a },
	{ 30, 0x15b4, 0x186a },
	{ 25, 0x1a0b, 0x1d4c },
	{ 15, 0x2b67, 0x30d4 },
};

static bool privacy_mute;
module_param_named(privacy, privacy_mute, bool, 0644);
MODULE_PARM_DESC(privacy, "Privacy shutter mute (1 = emit black frames)");

static bool hw_isp = true;
module_param(hw_isp, bool, 0644);
MODULE_PARM_DESC(hw_isp, "Use ISP8 hardware pipeline RAW_A->RMS_A->YUV_A (1=hw, 0=sw CAMSV0)");

static bool p2_diag_dump;
module_param(p2_diag_dump, bool, 0644);
MODULE_PARM_DESC(p2_diag_dump, "Dump one-shot Pass-2 IMGSYS/CCU0 diagnostic registers on next batch (default=0)");

static bool p1_10b_en = true;
module_param(p1_10b_en, bool, 0644);
MODULE_PARM_DESC(p1_10b_en, "Use 10-bit packed U02A (0x21/0x23) on Pass-1 YUVO_R3 -> Pass-2 (default=1)");

static bool tnr = true;
module_param(tnr, bool, 0644);
MODULE_PARM_DESC(tnr, "Enable motion-adaptive temporal & chroma noise reduction on HW ISP (default=1)");

static bool ltm_en = true;
module_param(ltm_en, bool, 0644);
MODULE_PARM_DESC(ltm_en, "Enable Pass-1 HW LTMS_R1 + LTM_R1 local tone mapping (default=1)");

static bool bce_en = true;
module_param(bce_en, bool, 0644);
MODULE_PARM_DESC(bce_en, "Enable Pass-2 DIP_A HW TNC_BCE local block contrast enhancement (default=1)");

static bool traw_en = true;
module_param(traw_en, bool, 0644);
MODULE_PARM_DESC(traw_en, "Enable Pass-2 TRAW TNCS_T1 + multi-scale YUV pyramid (default=1)");

static bool me_en = true;
module_param(me_en, bool, 0644);
MODULE_PARM_DESC(me_en, "Enable Pass-2 ME hardware motion estimation engine (default=1)");

static bool me_3pass_en;
module_param(me_3pass_en, bool, 0644);
MODULE_PARM_DESC(me_3pass_en, "Enable 3-pass ME + HWMM global homography batch mode (default=0: Mode 2 local ME)");

static bool mcnr_ms_en = true;
module_param(mcnr_ms_en, bool, 0644);
MODULE_PARM_DESC(mcnr_ms_en, "Enable multi-scale Pass-2 DIP_A MCNR (F3->F2->F1->F0 + TNRCI) (default=1)");

static bool rec_en = true;
module_param(rec_en, bool, 0644);
MODULE_PARM_DESC(rec_en, "Enable DIP_A NR3D RECI_D1/RECBI_D1 multi-scale reconstruction (default=1)");

static bool tnrvbi_en;
module_param(tnrvbi_en, bool, 0644);
MODULE_PARM_DESC(tnrvbi_en, "Enable DIP_A TNRVBI_D1 (disabled: requires OMCO_TNR_VBO, not ME FMB_L0) (default=0)");

static uint tnrs_en = 3U;
module_param(tnrs_en, uint, 0644);
MODULE_PARM_DESC(tnrs_en, "DIP_A NR3D TNRSI/TNRSO mask (0=off, b0=TNRSI_D1, b1=TNRSO_D1, default=3)");

static int ae_dgn_delay = -1;
module_param(ae_dgn_delay, int, 0644);
MODULE_PARM_DESC(ae_dgn_delay, "Pass-1 DGN_R1 sync delay in sensor frames (-1=auto: 0 for Pass-1 EOF VBLANK sync; 0..3 manual)");

static uint ov_grp_mode = 1U;
module_param(ov_grp_mode, uint, 0644);
MODULE_PARM_DESC(ov_grp_mode, "OV08X40 exposure/gain write mode: 0=direct, 1=Group0 quick(0xe0), 2=Group0 delay(0xa0)");

static bool wpe_en = true;
module_param(wpe_en, bool, 0644);
MODULE_PARM_DESC(wpe_en, "Enable Pass-2 OMC_TNR hardware motion-compensation warp (default=1)");

static bool ltraw_en = true;
module_param(ltraw_en, bool, 0644);
MODULE_PARM_DESC(ltraw_en, "Enable dual TRAW+LTRAW (0x3470+0x3404, PD 8) parallel pyramid striping (default=1)");

static bool omc_traw_dl_en = true;
module_param(omc_traw_dl_en, bool, 0644);
MODULE_PARM_DESC(omc_traw_dl_en, "Enable concurrent 4-engine OMC_TNR+OMC_LITE+TRAW+LTRAW Pass-2 prep batch (default=1)");

static bool omc_lite_en = true;
module_param(omc_lite_en, bool, 0644);
MODULE_PARM_DESC(omc_lite_en, "Enable concurrent OMC_LITE (0x3464, PD 12) TNR weight warp (default=1)");

static bool gce_chain_en = true;
module_param(gce_chain_en, bool, 0644);
MODULE_PARM_DESC(gce_chain_en, "Chain Pass-2 GCE0 batches & overlap CPU CQ build with TRAW+ME silicon (default=1)");

static bool wpe_eis_en = true;
module_param(wpe_eis_en, bool, 0644);
MODULE_PARM_DESC(wpe_eis_en, "Enable Pass-2 WPE_EIS (0x34200000, PD 10) hardware LDC/stabilization warp (default=1)");

static bool wpe_eis_dl_en = true;
module_param(wpe_eis_dl_en, bool, 0644);
MODULE_PARM_DESC(wpe_eis_dl_en, "Enable WPE_EIS -> DIP_A WIF_D1 Direct Link (0 DRAM roundtrip, default=1)");

static bool wpe_eis_force = false;
module_param(wpe_eis_force, bool, 0644);
MODULE_PARM_DESC(wpe_eis_force, "Force WPE_EIS HW pass even on identity warp k1=0 (default=0: zero-copy bypass for max FPS/power)");

static int wpe_eis_ldc_k1 = 0;
module_param(wpe_eis_ldc_k1, int, 0644);
MODULE_PARM_DESC(wpe_eis_ldc_k1, "WPE_EIS radial LDC k1 coefficient in Q12 (0=identity bypass, non-zero=active HW warp, default=0)");

static bool lsc_tsf_en = true;
module_param(lsc_tsf_en, bool, 0644);
MODULE_PARM_DESC(lsc_tsf_en, "Enable Pass-1 LSC_R1 dynamic chromatic shading feedback (default=1)");

static bool tcy_t5_en = true;
module_param(tcy_t5_en, bool, 0644);
MODULE_PARM_DESC(tcy_t5_en, "Enable Pass-2 TRAW TCY_T5 dynamic 64-point contrast curve on ME_L0 (default=1)");

static bool msyuv_en = true;
module_param(msyuv_en, bool, 0644);
MODULE_PARM_DESC(msyuv_en, "Enable Pass-2 DIP_A full multi-scale MSYUV (SNRS+SNR+EECNR on F1..F5, default=1)");

static bool snr_tnr_en = true;
module_param(snr_tnr_en, bool, 0644);
MODULE_PARM_DESC(snr_tnr_en, "Enable Pass-2 DIP_A SNR_TNR_LINK weight-coupled spatial-temporal NR on F0..F5 (default=1)");

static uint traw_mask = 0x1fU;
module_param(traw_mask, uint, 0644);
MODULE_PARM_DESC(traw_mask, "TRAW output mask: b0=F1 b1=F2 b2=F3 b3=ME_L0 b4=TNCS (default=0x1f)");

#define N1X_PP_SLICES 8

struct n1x_cam_dev;

struct n1x_pp_slice {
	struct work_struct work;
	struct n1x_cam_dev *cam;
	const u8 *nv12;
	u8 *dst;
	u32 y_start;
	u32 y_end;
	bool tnr_ready;
	bool hw_p2_done;
};

struct n1x_cam_dev {
	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct vb2_queue vb2_q;
	struct v4l2_ctrl_handler ctrl_hdl;
	struct mutex lock;

	spinlock_t qlock;
	struct list_head buf_list;
	struct task_struct *thread;
	u32 sequence;

	struct v4l2_pix_format fmt;
	u32 raw_w;
	u32 raw_h;
	u32 raw_stride;
	u32 raw_size;
	u8 exp_shift;
	u32 fps;
	u16 vts;
	u16 cur_vts;
	u32 max_exp;

	/* Controls */
	bool ae_auto;
	bool face_ae_en;       /* 2D Face-ROI AE focus priority (default On) */
	s32 ev_bias_idx;       /* 0..8 -> -2.0..+2.0 EV in 0.5 EV steps (4 = 0.0 EV) */
	s32 power_line_freq;   /* V4L2_CID_POWER_LINE_FREQUENCY_* (default 50 Hz) */
	s32 wb_temp_k;         /* 2300..6500 K manual white balance temperature */
	s32 manual_exp;
	s32 manual_gain;
	s32 manual_dgain;
	s32 brightness;
	s32 contrast;
	s32 saturation;        /* 0..200 (100 = 1.0x neutral, default 100) */
	bool awb_auto;
	s32 red_balance;       /* Q9 R WB gain 440..1500 (512 = 1.0x, default 744) */
	s32 blue_balance;      /* Q9 B WB gain 640..1760 (512 = 1.0x, default 1162) */
	s32 gamma_val;         /* 50..150 (default 100 = IEC sRGB) */
	s32 black_level;       /* 0..32 fine post-OBC black trim (default 0) */
	s32 sharpness;         /* 0..6 noise-cored 2D edge enhancement (default 2) */
	s32 lsc_strength;      /* 0..100% HW LSC_R1 vignette correction (default 50) */
	s32 ltm_level;         /* unused in HW ISP (kept 0 for SW-ISP fallback) */
	s32 zoom_abs;          /* 100..400 (1.00x..4.00x) HW DRZS8T_R1/DRZH2N_R1 zoom */
	s32 lock_3a;           /* V4L2_LOCK_EXPOSURE | V4L2_LOCK_WHITE_BALANCE */
	s32 ae_metering;       /* V4L2_EXPOSURE_METERING_* (default MATRIX + 2D Face-ROI) */
	s32 snr_level;         /* 0=Off..10=Max (7 = 100% baseline) */
	s32 tnr_level;         /* 0=Off..10=Max (7 = 100% baseline) */
	bool cnr_en;           /* Spatial + Temporal Chroma NR on/off */
	s32 ccm_strength;      /* 0..100% 3x3 Color Correction Matrix strength (default 100) */
	bool bpc_en;           /* Hardware BPC_R1 on/off */
	bool wpe_ctrl_en;      /* Pass-2 WPE_TNR hardware motion warp bypass toggle */
	bool mcnr_ms_ctrl_en;  /* Pass-2 3-scale MCNR (F2->F1->F0) bypass toggle */
	bool tnc_ctrl_en;      /* Pass-2 TNC_D1 (GTM+BCE+C3D) bypass toggle */
	bool hw_ltm_en;        /* Pass-1 HW LTM_R1 local tone mapping bypass toggle */
	bool auto_lowlight_fps;/* Smoothly extend VTS to 50 ms (20 fps) in dark rooms */
	s32 backlight_comp;    /* 0=Off, 1=Normal (anti-ceiling-LED), 2=Strong */
	bool hflip;
	bool vflip;
	s32 test_pattern;      /* V4L2_CID_TEST_PATTERN: 0=Disabled, 1=100% Bars, 2=Shaded Bars */

	struct v4l2_ctrl *ctrl_exp;
	struct v4l2_ctrl *ctrl_gain;
	struct v4l2_ctrl *ctrl_dgain;
	struct v4l2_ctrl *ctrl_wb_temp;
	struct v4l2_ctrl *ctrl_wb_r;
	struct v4l2_ctrl *ctrl_wb_b;

	/* AE / AWB / 192-zone Matrix + 2D Face-ROI / LTM state */
	struct mutex ov_i2c_lock;
	spinlock_t ov_i2c_spin;
	struct work_struct ov_i2c_work;
	u16 hw_vts;
	u32 hw_exp;
	u32 hw_again;
	u16 ov_pend_vts;
	u32 ov_pend_exp;
	u32 ov_pend_again;
	bool ov_pend_dirty;
	u32 cur_exp;
	u32 cur_again;   /* 0x0100 .. 0x0f80 (1.0x .. 15.5x, OV08X40 HW step quantized in AE) */
	u32 cur_dgain;   /* 256 .. 2048 (Q8 mirror of active DGN_R1: 1.0x .. 8.0x) */
	u32 cur_dgain_q12;      /* Active Pass-1 DGN_R1 scalar gain (Q12: 4096=1.0x..32768=8.0x) */
	u32 ae_dgain_q12;       /* Latest AE-scheduled DGN_R1 gain paired with cur_exp/cur_again */
	u32 dgn_ring_q12[8];    /* Per-sensor-frame latency-sync FIFO for DGN_R1 (Q12) */
	u32 dgn_ring_seq[8];    /* Target p1_ready_seq validity tags for dgn_ring_q12 (0=empty) */
	u32 p1_cur_seq;         /* Pass-1 EOF sequence of the frame currently being processed */
	u64 ae_phys_energy;      /* Mode-invariant converged exposure energy across res/FPS switches */
	u64 ae_energy_hist[8];   /* Per-frame ringbuffer of applied (exp*ag*dg) for 3-frame latency AE */
	u64 ae_des_ema;          /* Smoothed target exposure energy for continuous per-frame glide */
	bool ae_hist_valid;
	u8 ae_stable_cnt;        /* Consecutive settled frames within +/-1.5% before engaging ae_locked */
	u32 wb_r_q9;     /* Q9 Bayer R gain for DGN_R1 (512 = 1.0x) */
	u32 wb_b_q9;     /* Q9 Bayer B gain for DGN_R1 (512 = 1.0x) */
	u32 cur_t_cct;   /* 0..400 5-illuminant CCT index (2300K..6500K) */
	u32 cur_dm_key;  /* (lo<<16)|w_q8 active continuous DM_R1 ISO blend */
	u32 cur_bpc_w_q8;/* 0..256 active BPC_R1 ISO blend (ISO 400..800) */
	u32 cur_rnr_key; /* (lo<<16)|w_q8 active RNR_R1 SensorGain blend */
	u32 cur_lsc_ct;  /* 0..3 active LSCI_R1 CCT shading slot (3 = live CT+TSF blend) */
	s32 cur_lsc_blend_cct; /* Last cur_t_cct blended into lsc_dma[3] (-1 = uninitialized) */
	u16 lsc_tsf_r_q8[4][4]; /* TSF 4x4 spatial R/G residual shading gain (256=1.0x) */
	u16 lsc_tsf_b_q8[4][4]; /* TSF 4x4 spatial B/G residual shading gain (256=1.0x) */
	u16 lsc_tsf_applied_r_q8[4][4]; /* Last TSF grid applied to LSC_R1 DMA slot 3 */
	u16 lsc_tsf_applied_b_q8[4][4];
	bool lsc_tsf_valid;
	bool lsc_tsf_dirty;
	u32 lsc_tsf_frame;
	u32 ccm_pos_max; /* Q9 max positive row sum of active CCM_R1 */
	s16 ccm_ref[3][3]; /* Active 100% OV08X40 5-CT CCM (Q9) for AAO_R1 skin chroma */
	u8 ae_unmap_lut[256]; /* Maps user-toned GGM_R1 Y back to neutral sRGB Y for 3A */
	u32 awb_r_q8;    /* SW fallback Q8 R gain */
	u32 awb_b_q8;    /* SW fallback Q8 B gain */
	u32 skin_ema_q4; /* Smoothed 2D Face-ROI blend weight (0..1360 = 0..85%) */
	u8 face_cx;      /* Tracked 2D Face-ROI top-left X in 16x12 grid (0..13) */
	u8 face_cy;      /* Tracked 2D Face-ROI top-left Y in 16x12 grid (0..9) */
	u8 face_conf;    /* Temporal Face-ROI lock confidence (0..16) */
	u8 face_luma;    /* Smoothed 2D Face-ROI skin luminance */
	u8 face_skin_ymax; /* Smoothed brightest skin-zone luma inside 3x3 Face-ROI */
	u16 zone_boost_q8[12][16]; /* Temporal-smoothed Q8 (0..3840) LSC+LTM boost grid */
	u16 stat_hist[64];
	u16 stat_zsum[12][16];
	u16 stat_zedge[12][16];
	u16 stat_zskin_y[12][16];
	u8 stat_zskin[12][16];
	u8 stat_zy[12][16];
	bool ae_locked;  /* AE hysteresis lock to prevent background pulsing */
	u8 ae_settle;    /* CMOS rolling-shutter settle frames after AE write */
	u8 awb_settle;   /* ISP vblank settle frames after AWB write */
	u32 frame_cnt;
	acpi_handle wmiu_handle;

	/* Hardware IRQ & DMA coherency */
	int raw_irq;
	wait_queue_head_t frame_wq;
	atomic_t frame_done;
	atomic_t irq_spurious;
	atomic_t yuv_done_mask;
	bool yuv_irq_works;
	bool dma_coherent;

	/* Hardware MMIO */
	void __iomem *mbox;
	void __iomem *rot;
	void __iomem *ccu;
	void __iomem *dphy;
	void __iomem *mac_top;
	void __iomem *mac_csi;
	void __iomem *outmux0;
	void __iomem *outmux0_in;
	void __iomem *outmux6;
	void __iomem *outmux6_in;
	void __iomem *sv_cent;
	void __iomem *sv_dma;
	void __iomem *raw_a;
	void __iomem *raw_dma_io;
	void __iomem *rms_a;
	void __iomem *yuv_a;
	void __iomem *yuv_dma;
	/* Pass-2 IMGSYS (NVDA2802) + GCE0 (NVDA2840) + MBOX1 */
	void __iomem *mbox1;
	void __iomem *gce0;
	void __iomem *imgsys_main;
	void __iomem *dip_top;
	void __iomem *dip_nr1;
	void __iomem *dip_nr2;
	void __iomem *pqdip_a;
	void __iomem *img_vcore;
	void __iomem *imgsys_cg;
	struct device *imgsys_dev;
	struct device *isp3_dev;
	struct device *mae_dev;
	struct device *gce_dev;
	struct platform_device *gce_smmu_pdev;
	struct iommu_domain *imgsys_domain;
	struct iommu_domain *gce_domain;
	bool isp3_attached;
	bool mae_attached;
	bool p2_diag_dumped;
	u32 ccu_p2_ack[2];
	int gce_irq;
	atomic_t gce_irq_cnt;
	u32 gce_last_irq_status;
	struct completion gce_done;
	void *gce_cmd_cpu;
	u64 *gce_cmd2_cpu;
	u32 *s0_tnc0_ptr;
	u32 *s0_tnc1_ptr;
	dma_addr_t gce_cmd_pa;
	void *dip_cq_cpu;
	u8 *p2_out_cpu[2];
	u8 *p2_tnrw_cpu[2];
	void *traw_cq_cpu;
	u8 *tncs_cpu;
	u8 *pyr_f1_cpu;
	u8 *pyr_f2_cpu;
	u8 *pyr_f3_cpu;
	u8 *me_l0_cpu[2];
	u8 *me_l1_cpu[2];
	void *me_cq_cpu;
	u8 *me_work_cpu;
	u8 *mcnr_f1_out_cpu[2];
	u8 *mcnr_f2_out_cpu[2];
	u8 *mcnr_f3_out_cpu[2];
	u8 *mcnr_aux_cpu;
	void *wpe_cq_cpu;
	u8 *wpe_out_cpu;
	bool traw_mapped;
	bool me_mapped;
	bool mcnr_mapped;
	bool wpe_mapped;
	bool wpe_inited;
	bool omc_lite_inited;
	bool wpe_eis_inited;
	bool pqdip_inited;
	bool wpe_valid;
	int wpe_eis_k1_cached;
	u32 wpe_eis_w_cached;
	u32 wpe_eis_h_cached;
	u32 wpe_eis_log_cnt;
	bool me_valid;
	bool me_3pass_failed;
	bool mcnr_f12_valid;
	bool mcnr_has_f3;
	bool mcnr_has_f4;
	bool mcnr_f4_seeded;
	bool mcnr_has_f5;
	bool mcnr_f5_seeded;
	bool pyr_10b;
	bool pyr_f4_10b;
	bool pyr_f5_10b;
	bool pyr_f6_10b;
	bool mcnr_has_f6;
	bool tncs_valid;
	u32 tncs_w;
	u32 tncs_h;
	u32 me_l0_w;
	u32 me_l0_h;
	u8 me_apl[2];
	u8 me_last_slot;
	u32 me_frame_cnt;
	u32 me_log_cnt;
	u32 mcnr_log_cnt;
	u32 wpe_log_cnt;
	u32 traw_log_cnt;
	u32 tncs_log_cnt;
	u8 p2_tnrwi_val;
	u8 tnrw_valid_slot;
	u8 mcnr_out_valid_slot;
	s32 p2_last_tnr_lvl;
	u32 p2_tnr_frame;
	u32 p2_tnr_w;
	u32 p2_tnr_h;
	u64 p2_last_out_iova;
	u32 c3d_lut_cache[4913];
	u32 c3d_cached_gsat;
	u8 c3d_hgain_tmp[36];
	u8 c3d_pt_tmp[36][6];
	u8 c3d_sgain_tmp[36][5][4];
	bool imgsys_mapped;
	bool imgsys_powered;
	bool use_hw_isp;
	bool hw_isp_powered;
	bool lsc_avail;
	bool ltms_avail;
	u32 ltms_blk_x;
	u32 ltms_blk_y;
	bool aa_avail;
	u32 aa_blk_x;
	u32 aa_blk_y;
	bool flk_avail;
	u32 flk_rows;
	u32 flk_prev_row[1280];
	bool flk_prev_valid;
	u32 flk_detected_hz; /* 50 or 60 Hz auto-detected from HW FLKO_R1 */
	s32 flk_vote;        /* Hysteresis counter: <= -6 -> 50Hz, >= +6 -> 60Hz */
	bool ltm_curve_valid;
	u16 ltm_curve[108][33];
	bool bce_curve_valid;
	u16 bce_curve[108][33];
	u16 tncs_bce_raw[108][33];
	u32 tncs_ho_bins[128];
	u16 tncs_kc_srgb[129];
	u32 bce_lut_cache[1188];
	bool kc_curve_valid;
	u16 kc_curve[129];
	u32 kc_curve_cache[65];
	u32 tcy_t5_regs[39];  /* Pass-2 TRAW TCY_T5 (0x0d3c0, 39 regs) dynamic ME_L0 contrast curve */
	u16 tcy_t5_y[65];     /* Temporal-smoothed 65-knot 11-bit curve (0..1024) for TCY_T5 */
	bool tcy_t5_valid;
	u16 ggm_lut[256];     /* Active 10-bit Pass-1 GGM_R1 LUT (for IGGM_T1 inversion) */
	u32 iggm_lut[256];    /* 256-entry 12-bit inverse-gamma LUT for TRAW IGGM_T1 */
	bool iggm_valid;
	bool hw_ltm_dirty;
	bool hw_ccm_dirty;
	bool hw_dgn_dirty;
	bool hw_obc_dirty;
	bool hw_ggm_dirty;
	bool hw_g2c_dirty;
	bool hw_bpc_dirty;
	bool hw_rnr_dirty;
	bool hw_dm_dirty;
	bool hw_lsc_dirty;
	bool hw_drz_dirty;
	bool hw_flip_dirty;
	u32 cur_lsc_ratio;
	u32 sw_zoom_q8;  /* Q8 (256 = 1.00x) residual >1:1 center-crop zoom upscale */
	u8 tnr_reset_frames; /* Re-seed TNR across 2-frame SOF/EOF HW ISP control latch */
	bool tnr_valid;
	u32 tnr_w;
	u32 tnr_h;

	/* Platform devices for DMA/firmware/IOMMU */
	struct device *ccu_dev;
	struct device *rot_dev;
	struct device *isp_dev;
	struct iommu_domain *isp_domain;
	struct i2c_adapter *i2c_adap;

	/* DMA buffers */
	void *fw_cpu;
	dma_addr_t fw_dma;
	void *log_cpu;
	dma_addr_t log_dma;
	void *raw_cpu[4];
	dma_addr_t raw_dma[4];
	spinlock_t p1_lock;
	int p1_pinned_idx;
	int p1_ready_idx;
	u32 p1_ready_seq;
	int p1_outer_idx;
	int p1_active_idx;
	bool p1_10b; /* true when Pass-1 YUVO_R3 streams 10-bit packed U02A (0x23) to Pass-2 */
	u32 p1_w;    /* Pass-1/Pass-2 internal processing width (>= fmt.width; PQDIP_B DL downscales) */
	u32 p1_h;    /* Pass-1/Pass-2 internal processing height (>= fmt.height; PQDIP_B DL downscales) */
	bool pqdip_zoomed; /* true when PQDIP_B already applied sw_zoom_q8 in hardware */
	void *lsc_cpu;
	dma_addr_t lsc_dma[4];
	void *ltmsgo_cpu;
	dma_addr_t ltmsgo_dma;
	void *ltmsbo_cpu;
	dma_addr_t ltmsbo_dma;
	void *aao_cpu;
	dma_addr_t aao_dma;
	void *flko_cpu;
	dma_addr_t flko_dma;
	u16 *raw16; /* Multi-frame TNR history (up to 3840x2400 Y+UV) & SW scratch */
	struct n1x_pp_slice pp_slices[N1X_PP_SLICES];

	struct notifier_block pm_nb;
	bool pm_registered;
	bool suspending;
	bool resume_stream;
	bool hw_inited;
	bool ccu_booted;
	bool fw_logged;
	bool streaming;
};

static struct n1x_cam_dev *g_cam;
static u8 gamma_lut[1024];
static u16 hw_tone_lut_q4[17][256]; /* L1-cached 12-bit (Q4) optional LTM tone family */

/* Exact IEC 61966-2-1 sRGB forward table (x in [0..256]/256 -> [0..254]) */
static const u8 srgb_lut_256[257] = {
	  0,  13,  22,  28,  33,  38,  42,  46,  49,  52,  55,  58,  61,  63,  66,  68,
	 70,  73,  75,  77,  79,  81,  82,  84,  86,  88,  89,  91,  93,  94,  96,  97,
	 99, 100, 102, 103, 104, 106, 107, 108, 110, 111, 112, 113, 115, 116, 117, 118,
	119, 121, 122, 123, 124, 125, 126, 127, 128, 129, 130, 131, 132, 133, 134, 135,
	136, 137, 138, 139, 140, 141, 142, 143, 144, 145, 146, 147, 148, 148, 149, 150,
	151, 152, 153, 154, 154, 155, 156, 157, 158, 159, 159, 160, 161, 162, 163, 163,
	164, 165, 166, 166, 167, 168, 169, 169, 170, 171, 172, 172, 173, 174, 174, 175,
	176, 177, 177, 178, 179, 179, 180, 181, 181, 182, 183, 183, 184, 185, 185, 186,
	187, 187, 188, 189, 189, 190, 191, 191, 192, 193, 193, 194, 194, 195, 196, 196,
	197, 197, 198, 199, 199, 200, 200, 201, 202, 202, 203, 203, 204, 205, 205, 206,
	206, 207, 207, 208, 209, 209, 210, 210, 211, 211, 212, 213, 213, 214, 214, 215,
	215, 216, 216, 217, 217, 218, 218, 219, 220, 220, 221, 221, 222, 222, 223, 223,
	224, 224, 225, 225, 226, 226, 227, 227, 228, 228, 229, 229, 230, 230, 231, 231,
	232, 232, 233, 233, 234, 234, 235, 235, 236, 236, 237, 237, 238, 238, 239, 239,
	239, 240, 240, 241, 241, 242, 242, 243, 243, 244, 244, 245, 245, 246, 246, 246,
	247, 247, 248, 248, 249, 249, 250, 250, 250, 251, 251, 252, 252, 253, 253, 254,
	254,
};

/* OV08X40 GGM_R1 baseline tone curve (256 x 10-bit, 0..1020) */
static const u16 n1x_ov08x40_ggm_curve0[256] = {
	   0,   26,   51,   71,   87,  101,  113,  124,  135,  144,  153,  162,  170,  177,  185,  192,
	 198,  205,  211,  217,  223,  229,  235,  240,  245,  250,  256,  260,  265,  270,  275,  279,
	 284,  288,  292,  297,  301,  305,  309,  313,  317,  321,  325,  328,  332,  336,  339,  343,
	 346,  350,  353,  357,  360,  363,  367,  370,  373,  376,  379,  382,  386,  389,  392,  395,
	 398,  401,  403,  406,  409,  412,  415,  418,  420,  423,  426,  429,  431,  434,  437,  440,
	 442,  445,  447,  450,  452,  455,  457,  460,  462,  465,  467,  470,  472,  474,  476,  479,
	 481,  484,  486,  488,  490,  493,  495,  497,  499,  502,  504,  506,  508,  510,  512,  515,
	 517,  519,  521,  523,  525,  527,  529,  531,  533,  536,  538,  540,  542,  544,  546,  548,
	 550,  554,  557,  561,  565,  569,  573,  577,  580,  584,  587,  591,  594,  598,  602,  606,
	 609,  612,  615,  619,  622,  626,  629,  632,  635,  639,  642,  645,  648,  652,  655,  658,
	 661,  664,  667,  670,  673,  676,  679,  682,  685,  688,  691,  694,  697,  700,  703,  706,
	 709,  712,  714,  717,  720,  723,  725,  728,  731,  734,  736,  739,  742,  745,  747,  750,
	 752,  758,  763,  768,  773,  778,  783,  788,  793,  798,  803,  808,  812,  817,  822,  827,
	 831,  836,  840,  845,  849,  854,  858,  863,  867,  871,  876,  880,  884,  889,  893,  897,
	 901,  905,  909,  914,  918,  922,  926,  930,  934,  938,  942,  945,  949,  953,  957,  961,
	 965,  968,  972,  976,  980,  983,  987,  991,  994,  998, 1002, 1005, 1009, 1012, 1016, 1020,
};

/* Exact inverse of OV08X40 GGM Curve 0 ([0..255] -> linear Q12 [0..4096]), built at init */
static u16 inv_srgb_q12[256];

static u16 n1x_eval_user_tone_10bit(int y10_in, s32 brightness, s32 contrast,
				    s32 black_level, s32 gamma_val)
{
	int y10 = clamp_t(int, y10_in, 0, 1020);
	int bl, gv, bl10, denom, v;

	/* Exact bit-for-bit identity at neutral defaults (Contrast=50, Brightness=0, BL=0, Gamma=100) */
	if (brightness == 0 && contrast == 50 && black_level == 0 && gamma_val == 100)
		return (u16)y10;

	bl = clamp_t(int, black_level, 0, 32);
	gv = clamp_t(int, gamma_val, 50, 150);
	bl10 = bl * 4;
	denom = 1020 - bl10;
	v = (y10 > bl10) ? (((y10 - bl10) * 1020 + (denom >> 1)) / denom) : 0;

	if (gv != 100) {
		s32 bend = (s32)div_s64((s64)(gv - 100) * v * (1020 - v),
					64LL * 1020LL);

		v = clamp_t(int, v + bend, 0, 1020);
	}
	if (contrast != 50 || brightness != 0)
		v = 510 + ((v - 510) * clamp_t(int, contrast, 0, 100)) / 50 +
		    (brightness * 4);
	return (u16)clamp_t(int, v, 0, 1020);
}

static void build_ltm_luts(void)
{
	/* Precompute 12-bit Q4 soft-shoulder LUTs for SW-ISP fallback */
	int b, i;

	for (i = 0; i < 256; i++)
		hw_tone_lut_q4[0][i] = (u16)(i << 4);

	for (b = 1; b < 16; b++) {
		u32 g_q8 = 256U + (u32)b * 15U; /* 1.06x .. 1.88x linear lift */

		for (i = 0; i < 256; i++) {
			u32 lin = inv_srgb_q12[i];
			u64 num = (u64)lin * (u64)g_q8 * 4096ULL;
			u32 den = 4096U * 256U + lin * (g_q8 - 256U);
			u32 lb = min_t(u32, (u32)div_u64(num + (den >> 1), den), 4096U);
			u32 idx = lb >> 4;
			u32 frac = lb & 15U;
			int s_q4;

			if (idx >= 256U) {
				s_q4 = 4080;
			} else {
				int s0 = srgb_lut_256[idx];
				int s1 = srgb_lut_256[idx + 1U];
				int s254_q4 = s0 * (16 - (int)frac) + s1 * (int)frac;

				s_q4 = (s254_q4 * 255 + 127) / 254;
			}
			s_q4 = clamp_t(int, s_q4, (int)hw_tone_lut_q4[b - 1][i], 4080);
			hw_tone_lut_q4[b][i] = (u16)s_q4;
		}
	}
	memcpy(hw_tone_lut_q4[16], hw_tone_lut_q4[15], sizeof(hw_tone_lut_q4[16]));
}

/* Build exact inverse of OV08X40 GGM Curve 0 + SW fallback 10->8 LUT */
static void build_gamma_lut(void)
{
	int i, gi;

	/*
	 * Invert 4-quarter piecewise 10-bit GGM Curve 0 (0..1020) into
	 * linear Q12 (0..4096) so AE linearization matches hardware GGM_R1 with
	 * zero curve mismatch (y=120 -> ~760/4096 = 47.5/255 = AE target).
	 */
	for (i = 0; i < 256; i++) {
		u32 y10 = (u32)i * 4U;
		u32 lin = 4096U;

		if (y10 == 0U) {
			lin = 0U;
		} else {
			for (gi = 0; gi < 255; gi++) {
				u32 c0 = n1x_ov08x40_ggm_curve0[gi];
				u32 c1 = n1x_ov08x40_ggm_curve0[gi + 1];

				if (y10 <= c1) {
					u32 q0 = (gi < 64)  ? ((u32)gi * 8U) :
						 (gi < 128) ? (512U + (u32)(gi - 64) * 8U) :
						 (gi < 192) ? (1024U + (u32)(gi - 128) * 16U) :
							      (2048U + ((u32)(gi - 192) * 2048U) / 63U);
					u32 g1 = gi + 1;
					u32 q1 = (g1 < 64)  ? (g1 * 8U) :
						 (g1 < 128) ? (512U + (g1 - 64U) * 8U) :
						 (g1 < 192) ? (1024U + (g1 - 128U) * 16U) :
							      (2048U + ((g1 - 192U) * 2048U) / 63U);

					if (c1 > c0 && y10 > c0)
						lin = q0 + ((q1 - q0) * (y10 - c0)) / (c1 - c0);
					else
						lin = q0;
					break;
				}
			}
		}
		inv_srgb_q12[i] = (u16)min_t(u32, lin, 4096U);
	}

	/* SW fallback 10->8 LUT: OV08X40 Curve 0 */
	for (i = 0; i < 1024; i++) {
		u32 idx;

		if (i < 128)
			idx = (u32)i >> 1;
		else if (i < 256)
			idx = 64U + (((u32)i - 128U) >> 1);
		else if (i < 512)
			idx = 128U + (((u32)i - 256U) >> 2);
		else
			idx = min_t(u32, 192U + (((u32)i - 512U) * 63U) / 511U, 255U);
		gamma_lut[i] = (u8)((n1x_ov08x40_ggm_curve0[idx] + 2U) >> 2);
	}
}

/* ==================== MBOX0 / MBOX1 Power & Clocks ==================== */

static int mbox_send_base(void __iomem *mbox, const u8 *msg, const char *tag)
{
	int i;
	u32 st;

	if (!mbox)
		return -ENODEV;
	st = readl(mbox + 0x104);
	if (st)
		writel(st, mbox + 0x10C);
	for (i = 0; i < 256; i += 4) {
		u32 w;
		memcpy(&w, msg + i, 4);
		writel(w, mbox + i);
	}
	wmb();
	writel(1U, mbox + 0x100);
	for (i = 0; i < 500; i++) {
		st = readl(mbox + 0x104);
		if (st)
			break;
		udelay(100);
	}
	if (!st) {
		pr_err(DRV_NAME ": mbox %s timeout\n", tag);
		return -ETIMEDOUT;
	}
	writel(st, mbox + 0x10C);
	return 0;
}

static int mbox_send(struct n1x_cam_dev *cam, const u8 *msg, const char *tag)
{
	return mbox_send_base(cam->mbox, msg, tag);
}

static noinline int mbox_set_dvfs(void __iomem *mbox, u32 user_id, u32 freq_mhz, const char *tag)
{
	u8 buf[256] = {0};

	buf[0] = 3;
	memcpy(buf + 1, &user_id, 4);
	memcpy(buf + 5, &freq_mhz, 4);
	return mbox_send_base(mbox, buf, tag);
}

static u32 n1x_select_camsys_mhz(const struct n1x_cam_dev *cam)
{
	/* mt8991 CAMSYS OPP frequencies: 173, 312, 416, 546, 688 MHz */
	if (cam->raw_w > 1920U || cam->raw_h > 1200U)
		return 546U;
	if (cam->fps > 30U)
		return 416U;
	return 312U;
}

static u32 n1x_select_imgsys_mhz(const struct n1x_cam_dev *cam)
{
	/* mt8991 IMGSYS OPP frequencies: 218, 364, 458, 624 MHz */
	u32 fps = cam->fps ? cam->fps : 30U;
	u32 pw = cam->p1_w ? cam->p1_w : cam->fmt.width;
	u32 ph = cam->p1_h ? cam->p1_h : cam->fmt.height;
	u64 pps = (u64)pw * (u64)ph * (u64)fps;

	if (fps >= 50U)
		return 624U;
	if (pps <= 1280ULL * 720ULL * 30ULL)
		return 218U;
	if (pps <= 1920ULL * 1200ULL * 30ULL)
		return 364U;
	return 624U;
}

static int mbox1_pd(struct n1x_cam_dev *cam, u32 pd_id, bool on)
{
	u8 buf[256] = {0};
	buf[0] = 1;
	memcpy(buf + 1, &pd_id, 4);
	buf[5] = on ? 1 : 0;
	return mbox_send_base(cam->mbox1, buf, on ? "MBOX1 PD ON" : "MBOX1 PD OFF");
}

static int mbox1_clks(struct n1x_cam_dev *cam, const u32 *clks, u8 count, bool on, const char *tag)
{
	u8 buf[256] = {0};
	int i;
	buf[0] = 2;
	for (i = 0; i < count; i++)
		memcpy(buf + 1 + i * 4, &clks[i], 4);
	buf[81] = on ? 1 : 0;
	buf[82] = count;
	return mbox_send_base(cam->mbox1, buf, tag);
}

/* mt8991 IMGSYS clock gate IDs */
static const u32 imgsys_clks_231f[58] = {
	/* PD 7: IMGSYS_MAIN / VCORE [0..35] */
	0x2200, 0x2201, 0x2202, 0x2203, 0x2204, 0x2205, 0x2206, 0x2207,
	0x2208, 0x2209, 0x220a, 0x220b, 0x220c, 0x220d, 0x220e, 0x220f,
	0x2210, 0x2211, 0x2212, 0x2213, 0x2214, 0x2215, 0x2216, 0x2217,
	0x2218, 0x2219, 0x221a, 0x221b, 0x221c, 0x221d, 0x221e, 0x221f,
	0x2220, 0x2221, 0x2222, 0x2223,
	/* PD 9: DIP [36..44] */
	0x2000, 0x2001, 0x2003, 0x2006, 0x2007, 0x1c00, 0x1c01, 0x1e00, 0x1e01,
	/* PD 10: WPE_EIS [45..47] */
	0x2a00, 0x2a01, 0x2a02,
	/* PD 11: WPE_TNR [48..50] */
	0x2c00, 0x2c01, 0x2c02,
	/* PD 12: WPE_LITE [51..53] */
	0x2e00, 0x2e01, 0x2e02,
	/* PD 8: TRAW/ME [54..57] */
	0x2600, 0x2601, 0x2602, 0x2400,
};

static int ccu_ipc_send(struct n1x_cam_dev *cam, u32 feat_id, u32 msg_id, const void *data, u32 len);
static int ccu_ipc_send_ack(struct n1x_cam_dev *cam, u32 feat_id, u32 msg_id,
			    const void *data, u32 len, u32 *ack_out);
static int boot_ccu(struct n1x_cam_dev *cam);

static inline void n1x_dcache_clean_range(const void *p, size_t len)
{
	size_t off;

	if (!p || !len)
		return;
	for (off = 0; off < len; off += 64)
		asm volatile("dc cvac, %0" :: "r"((const u8 *)p + off) : "memory");
}

static u64 n1x_buf_phys(const void *p)
{
	if (!p)
		return 0ULL;
	if (is_vmalloc_addr(p)) {
		struct page *pg = vmalloc_to_page(p);

		return pg ? page_to_phys(pg) : 0ULL;
	}
	return (u64)virt_to_phys((void *)p);
}

static void n1x_imgsys_pre_ungate_cg(struct n1x_cam_dev *cam)
{
	void __iomem *wpe_io;

	/*
	 * Ungate all IMGSYS sub-block clock gates before CCU0's IMGSYS(1,0xf)
	 * (initimgsysAidSid) writes Non-Secure AID/SID (0x33333333) across
	 * DIP, TRAW/LTRAW, PQDIP, WPE/OMC, and ME/HWMM.
	 */
	if (cam->imgsys_cg)
		writel(0xffffffffU, cam->imgsys_cg + 0x0008);
	if (cam->imgsys_main) {
		writel(0xffffffffU, cam->imgsys_main + 0x0008);
		writel(0xffffffffU, cam->imgsys_main + 0x0058);
	}
	if (cam->img_vcore) {
		writel(0xffffffffU, cam->img_vcore + 0x10008);
		writel(0xffffffffU, cam->img_vcore + 0x40008);
	}
	if (cam->dip_nr1)
		writel(0xffffffffU, cam->dip_nr1 + 0x0008);
	if (cam->dip_nr2) {
		writel(0xffffffffU, cam->dip_nr2 + 0x0008);
		writel(0xffffffffU, cam->dip_nr2 + 0x40008);
	}
	if (cam->pqdip_a) {
		writel(0xffffffffU, cam->pqdip_a + 0x0008);
		writel(0xffffffffU, cam->pqdip_a + 0x20008);
		writel(0xffffffffU, cam->pqdip_a + 0x4001c);
	}
	wpe_io = ioremap(0x34200000UL, 0x1000);
	if (wpe_io) {
		writel(0xffffffffU, wpe_io + 0x001c);
		iounmap(wpe_io);
	}
	wpe_io = ioremap(0x34600000UL, 0x50000);
	if (wpe_io) {
		writel(0xffffffffU, wpe_io + 0x0008);
		writel(0xffffffffU, wpe_io + 0x001c);
		writel(0xffffffffU, wpe_io + 0x20008);
		writel(0xffffffffU, wpe_io + 0x4001c);
		iounmap(wpe_io);
	}
	wmb();
	udelay(10);
}

static noinline void n1x_dump_p2_diag(struct n1x_cam_dev *cam)
{
	void __iomem *pqb;

	if (!cam || cam->p2_diag_dumped)
		return;
	cam->p2_diag_dumped = true;

	pr_err(DRV_NAME ": P2 diag CG/PA: main=(%08x,%08x) dl4c=%08x vcore_cg=%08x ccu_ack=(0x%x,0x%x) isp3=%d mae=%d cq_pa=(traw=0x%llx/%s,dip=0x%llx/%s,wpe=0x%llx/%s)\n",
	       cam->imgsys_main ? readl(cam->imgsys_main + 0x0000) : 0U,
	       cam->imgsys_main ? readl(cam->imgsys_main + 0x0050) : 0U,
	       cam->imgsys_main ? readl(cam->imgsys_main + 0x004c) : 0U,
	       cam->imgsys_cg   ? readl(cam->imgsys_cg + 0x0000)   : 0U,
	       cam->ccu_p2_ack[0], cam->ccu_p2_ack[1],
	       cam->isp3_attached, cam->mae_attached,
	       n1x_buf_phys(cam->traw_cq_cpu), is_vmalloc_addr(cam->traw_cq_cpu) ? "vm" : "dma32",
	       n1x_buf_phys(cam->dip_cq_cpu),  is_vmalloc_addr(cam->dip_cq_cpu)  ? "vm" : "dma32",
	       n1x_buf_phys(cam->wpe_cq_cpu),  is_vmalloc_addr(cam->wpe_cq_cpu)  ? "vm" : "dma32");

	if (cam->img_vcore) {
		pr_err(DRV_NAME ": P2 diag TRAW: en=%08x int=(%08x,%08x,%08x) cq=(%08x,%08x,%08x,%08x) aid=(%08x,%08x)\n",
		       readl(cam->img_vcore + 0x0000),
		       readl(cam->img_vcore + 0x00c0),
		       readl(cam->img_vcore + 0x00e4),
		       readl(cam->img_vcore + 0x0154),
		       readl(cam->img_vcore + 0x0408),
		       readl(cam->img_vcore + 0x040c),
		       readl(cam->img_vcore + 0x0410),
		       readl(cam->img_vcore + 0x0414),
		       readl(cam->img_vcore + 0x4020),
		       readl(cam->img_vcore + 0x4060));
	}
	pqb = cam->pqdip_a ? (cam->pqdip_a + 0x10000) : NULL;
	if (cam->dip_top) {
		pr_err(DRV_NAME ": P2 diag DIP/PQB: dip_en=%08x cq=(%08x,%08x,%08x,%08x) dip_aid=(%08x,%08x) pqb_aid=(%08x,%08x)\n",
		       readl(cam->dip_top + 0x0000),
		       readl(cam->dip_top + 0x0308),
		       readl(cam->dip_top + 0x030c),
		       readl(cam->dip_top + 0x0310),
		       readl(cam->dip_top + 0x0314),
		       readl(cam->dip_top + 0x1020),
		       readl(cam->dip_top + 0x1050),
		       pqb ? readl(pqb + 0x1020) : 0U,
		       pqb ? readl(pqb + 0x1028) : 0U);
	}
}

static int n1x_imgsys_power_on(struct n1x_cam_dev *cam)
{
	/* Power all 6 Pass-2 IMGSYS PDs: PD 7 (MAIN) + PD 8 (TRAW/LTRAW/ME) + PD 9 (DIP) + PD 10 (WPE_EIS) + PD 11 (OMC_TNR+PQDIP_B) + PD 12 (OMC_LITE) + 58 clks */
	static const u32 pds[] = { 7, 8, 9, 10, 11, 12 };
	u32 mhz = n1x_select_imgsys_mhz(cam);
	int i, ret, dret;

	if (cam->imgsys_powered)
		return 0;
	if (!cam->mbox1)
		return -ENODEV;

	for (i = 0; i < ARRAY_SIZE(pds); i++) {
		ret = mbox1_pd(cam, pds[i], true);
		if (ret) {
			pr_err(DRV_NAME ": IMGSYS PD %u ON failed: %d\n", pds[i], ret);
			return ret;
		}
	}
	/* Enable all 58 mt8991 IMGSYS clocks: MAIN+DIP [0..44], WPE_EIS [45..47], OMC_TNR [48..50], OMC_LITE [51..53], TRAW/LTRAW/ME [54..57] */
	for (i = 0; i < 45; i += 20) {
		u8 cnt = min_t(int, 20, 45 - i);
		ret = mbox1_clks(cam, &imgsys_clks_231f[i], cnt, true, "IMGSYS CLK ON");
		if (ret) {
			pr_err(DRV_NAME ": IMGSYS CLK batch %d ON failed: %d\n", i, ret);
			return ret;
		}
	}
	ret = mbox1_clks(cam, &imgsys_clks_231f[45], 3, true, "WPE_EIS CLK ON");
	if (ret) {
		pr_err(DRV_NAME ": WPE_EIS CLK ON failed: %d\n", ret);
		return ret;
	}
	ret = mbox1_clks(cam, &imgsys_clks_231f[48], 3, true, "OMC_TNR CLK ON");
	if (ret) {
		pr_err(DRV_NAME ": OMC_TNR CLK ON failed: %d\n", ret);
		return ret;
	}
	ret = mbox1_clks(cam, &imgsys_clks_231f[51], 3, true, "OMC_LITE CLK ON");
	if (ret) {
		pr_err(DRV_NAME ": OMC_LITE CLK ON failed: %d\n", ret);
		return ret;
	}
	ret = mbox1_clks(cam, &imgsys_clks_231f[54], 4, true, "TRAW/ME CLK ON");
	if (ret) {
		pr_err(DRV_NAME ": TRAW/ME CLK ON failed: %d\n", ret);
		return ret;
	}
	dret = mbox_set_dvfs(cam->mbox1, 1U, mhz, "IMGSYS DVFS");
	n1x_imgsys_pre_ungate_cg(cam);
	/* Boot CCU0 if needed and run IMGSYS init (feat=1, msg=0xf) + GCE init (feat=1, msg=0xd) */
	cam->ccu_p2_ack[0] = 0xffffffffU;
	cam->ccu_p2_ack[1] = 0xffffffffU;
	ret = boot_ccu(cam);
	if (!ret) {
		int r1 = ccu_ipc_send_ack(cam, 1, 0x0f, NULL, 0, &cam->ccu_p2_ack[0]);
		int r2 = ccu_ipc_send_ack(cam, 1, 0x0d, NULL, 0, &cam->ccu_p2_ack[1]);
		pr_info(DRV_NAME ": CCU0 Pass-2 init: IMGSYS(1,0xf)=%d(ack=0x%x) GCE(1,0xd)=%d(ack=0x%x)\n",
			r1, cam->ccu_p2_ack[0], r2, cam->ccu_p2_ack[1]);
	}
	cam->imgsys_powered = true;
	cam->p2_diag_dumped = false;
	cam->wpe_inited = false;
	cam->omc_lite_inited = false;
	cam->wpe_eis_inited = false;
	cam->pqdip_inited = false;
	cam->wpe_valid = false;
	pr_info(DRV_NAME ": Pass-2 IMGSYS powered ON (PDs 7..12 + 58 clks, DVFS=%uMHz ret=%d)\n",
		mhz, dret);
	return 0;
}

static void n1x_imgsys_power_off(struct n1x_cam_dev *cam)
{
	static const u32 pds[] = { 12, 11, 10, 9, 8, 7 };
	int i;

	if (!cam->imgsys_powered || !cam->mbox1)
		return;

	if (cam->ccu_booted)
		ccu_ipc_send(cam, 1, 0x0e, NULL, 0);

	mbox_set_dvfs(cam->mbox1, 1U, 0U, "IMGSYS DVFS IDLE");
	mbox1_clks(cam, &imgsys_clks_231f[54], 4, false, "TRAW/ME CLK OFF");
	mbox1_clks(cam, &imgsys_clks_231f[51], 3, false, "OMC_LITE CLK OFF");
	mbox1_clks(cam, &imgsys_clks_231f[48], 3, false, "OMC_TNR CLK OFF");
	mbox1_clks(cam, &imgsys_clks_231f[45], 3, false, "WPE_EIS CLK OFF");
	for (i = 0; i < 45; i += 20) {
		u8 cnt = min_t(int, 20, 45 - i);
		mbox1_clks(cam, &imgsys_clks_231f[i], cnt, false, "IMGSYS CLK OFF");
	}
	for (i = 0; i < ARRAY_SIZE(pds); i++)
		mbox1_pd(cam, pds[i], false);
	cam->imgsys_powered = false;
	cam->wpe_inited = false;
	cam->omc_lite_inited = false;
	cam->wpe_eis_inited = false;
	cam->pqdip_inited = false;
	cam->wpe_valid = false;
	pr_info(DRV_NAME ": Pass-2 IMGSYS powered OFF\n");
}

static irqreturn_t n1x_gce_isr(int irq, void *dev_id)
{
	struct n1x_cam_dev *cam = dev_id;
	void __iomem *thrd;
	u32 gce_irq_st, thr_st;

	if (!cam || !cam->gce0)
		return IRQ_NONE;

	gce_irq_st = readl(cam->gce0 + 0x3014);
	/* Bit 0 is active-low for thread 0 IRQ pending */
	if (gce_irq_st & BIT(0))
		return IRQ_NONE;

	thrd = cam->gce0 + 0x100;
	thr_st = readl(thrd + 0x10);
	cam->gce_last_irq_status |= thr_st;
	/* ACK by writing ~thr_st to CMDQ_THR_IRQ_STATUS (+0x10) */
	writel(~thr_st, thrd + 0x10);
	/* Disable thread on error to prevent re-trigger storm */
	if (thr_st & 0x12U)
		writel(0U, thrd + 0x04);
	atomic_inc(&cam->gce_irq_cnt);
	complete(&cam->gce_done);
	return IRQ_HANDLED;
}

static int n1x_gce_start_cmds(struct n1x_cam_dev *cam, const u64 *cmds, u32 ncmds)
{
	void __iomem *thrd;
	dma_addr_t curr_pa, end_pa;
	u32 i, v;

	if (!cam->gce0 || !cam->gce_cmd_cpu || !ncmds || ncmds > 4000U)
		return -EINVAL;

	thrd = cam->gce0 + 0x100; /* GCE0 thread 0 */
	if (cmds && cmds != cam->gce_cmd_cpu)
		memcpy(cam->gce_cmd_cpu, cmds, ncmds * sizeof(u64));
	n1x_dcache_clean_range(cam->gce_cmd_cpu, ncmds * sizeof(u64));
	n1x_dcache_clean_range(cam->traw_cq_cpu, IMGSYS_TRAW_CQ_SIZE);
	n1x_dcache_clean_range(cam->dip_cq_cpu, IMGSYS_CQ_SIZE);
	n1x_dcache_clean_range(cam->me_cq_cpu, IMGSYS_ME_CQ_SIZE);
	n1x_dcache_clean_range(cam->wpe_cq_cpu, IMGSYS_WPE_CQ_SIZE);
	dsb(sy);

	curr_pa = cam->gce_domain ? GCE_CMD_IOVA : cam->gce_cmd_pa;
	end_pa = curr_pa + ncmds * sizeof(u64);

	reinit_completion(&cam->gce_done);
	cam->gce_last_irq_status = 0;

	/* GCE0 hardware thread warm-reset + start sequence */
	writel(0U, thrd + 0x04); /* disable thread first */
	writel(1U, thrd + 0x00); /* WARM_RESET */
	for (i = 0; i < 500; i++) {
		if (!(readl(thrd + 0x00) & 1U))
			break;
		udelay(2);
	}
	writel(0x3200U, cam->gce0 + 0x30); /* GCE_GCTL_VALUE */
	writel(0U, cam->gce0 + 0x28);
	writel(0x80000000U, cam->gce0 + 0xd0);

	/* Clear any stale IRQ status */
	v = readl(thrd + 0x10);
	if (v)
		writel(~v, thrd + 0x10);

	writel(0U, thrd + 0x50);
	writel(0U, thrd + 0x28); /* EXEC_CNT = 0 */
	writel(1U, thrd + 0x40); /* priority = 1 */
	writel((u32)(end_pa >> 3), thrd + 0x24);
	writel((u32)(curr_pa >> 35), thrd + 0x78);
	writel((u32)(curr_pa >> 3), thrd + 0x20);
	wmb();
	writel(0x13U, thrd + 0x14); /* IRQ_ENABLE: DONE | ERR | INST_ERR */
	writel(1U, thrd + 0x04);    /* ENABLE_TASK */
	wmb();
	return 0;
}

static noinline int n1x_gce_wait_cmds(struct n1x_cam_dev *cam, const u64 *cmds, u32 ncmds)
{
	void __iomem *thrd = cam->gce0 + 0x100;
	dma_addr_t curr_pa = cam->gce_domain ? GCE_CMD_IOVA : cam->gce_cmd_pa;
	dma_addr_t end_pa = curr_pa + ncmds * sizeof(u64);
	unsigned long rem;

	rem = wait_for_completion_timeout(&cam->gce_done, msecs_to_jiffies(100));
	if (!rem) {
		const u64 *cbuf = cmds ? cmds : (const u64 *)cam->gce_cmd_cpu;
		u32 cur = readl(thrd + 0x20);
		u32 cidx = (cur >= (u32)(curr_pa >> 3)) ? (cur - (u32)(curr_pa >> 3)) : 0U;
		u64 cval = (cidx < ncmds) ? cbuf[cidx] : 0ULL;

		pr_err(DRV_NAME ": GCE0 timeout (ncmds=%u, pa=0x%llx..0x%llx): irq_cnt=%d thr_irq=0x%x gce_irq=0x%x curr=0x%x(idx=%u cmd=0x%016llx) end=0x%x st=0x%x\n",
		       ncmds, (u64)curr_pa, (u64)end_pa,
		       atomic_read(&cam->gce_irq_cnt), cam->gce_last_irq_status,
		       readl(cam->gce0 + 0x3014), cur, cidx, (u64)cval,
		       readl(thrd + 0x24), readl(thrd + 0x0c));
		n1x_dump_p2_diag(cam);
	} else if (unlikely(READ_ONCE(p2_diag_dump)) && !cam->p2_diag_dumped) {
		n1x_dump_p2_diag(cam);
	}
	writel(0U, thrd + 0x04);
	return rem ? 0 : -ETIMEDOUT;
}

static noinline int n1x_gce_run_cmds(struct n1x_cam_dev *cam, const u64 *cmds, u32 ncmds)
{
	int ret = n1x_gce_start_cmds(cam, cmds, ncmds);

	if (ret)
		return ret;
	return n1x_gce_wait_cmds(cam, cmds, ncmds);
}

static inline void gce_emit_write(u64 *cmds, u32 *ncmds, u32 *last_hi, u32 pa, u32 val)
{
	u32 hi = pa >> 16;

	if (*last_hi != hi) {
		cmds[(*ncmds)++] = 0xa080000000000000ULL | (u64)hi; /* ASSIGN SPR0 = pa>>16 */
		*last_hi = hi;
	}
	/* WRITE_S using SPR0 base (bit 1 of arg_a = 1) */
	cmds[(*ncmds)++] = 0x9000000000000000ULL | ((u64)((pa & 0xffffU) | 2U) << 32) | (u64)val;
}

static inline void gce_emit_clear_ev(u64 *cmds, u32 *ncmds, u32 ev)
{
	cmds[(*ncmds)++] = 0x2000000080000000ULL | ((u64)(ev & 0x3ffU) << 32);
}

static inline void gce_emit_wfe(u64 *cmds, u32 *ncmds, u32 ev)
{
	cmds[(*ncmds)++] = 0x2000000080008001ULL | ((u64)(ev & 0x3ffU) << 32);
}

static inline void gce_emit_eoc_jump(u64 *cmds, u32 *ncmds)
{
	cmds[(*ncmds)++] = 0x4000000000000001ULL; /* CMDQ_CODE_EOC | IRQ_EN */
	cmds[(*ncmds)++] = 0x1000000000000001ULL; /* CMDQ_CODE_JUMP relative +8 (>>3 = 1) */
}

struct dip_cq_desc {
	u32 cmd;
	u32 iova_lo;
	u32 iova_hi;
};

static inline void dip_cq_add(struct dip_cq_desc *descs, u32 *ndesc,
			      u32 hw_off, u32 cnt, u64 vreg_iova)
{
	while (cnt > 0U) {
		u32 chunk = min_t(u32, cnt, 1023U); /* 0x3ff is reserved CQ token! */
		u32 c = (hw_off & 0xffffU) | (((chunk - 1U) & 0x3ffU) << 16) |
			(((hw_off >> 16) & 0x7U) << 29);

		descs[*ndesc].cmd = c;
		descs[*ndesc].iova_lo = lower_32_bits(vreg_iova);
		descs[*ndesc].iova_hi = upper_32_bits(vreg_iova);
		(*ndesc)++;
		hw_off += chunk * 4U;
		vreg_iova += chunk * 4ULL;
		cnt -= chunk;
	}
}

static void dip_fill_dma14(u32 *r, u32 ofst_addr, u32 xsize_bytes, u32 ysize_lines, u32 stride, u32 fifo)
{
	memset(r, 0, 14 * sizeof(u32));
	r[0] = ofst_addr;                  /* OFST_ADDR */
	r[1] = 0;                          /* OFST_ADDR_MSB */
	r[2] = xsize_bytes - 1U;           /* XSIZE */
	r[3] = ysize_lines - 1U;           /* YSIZE */
	r[4] = stride & 0xffffU;           /* STRIDE */
	r[5] = 0;                          /* BASIC (8-bit, no swap) */
	r[6] = 0x10000000U | (fifo & 0xfffU); /* CON1 */
	r[7] = 0x10000000U;                /* CON2 */
	r[8] = ((fifo & 0xfffU) << 16) | (fifo & 0xfffU); /* CON3 */
	r[11] = 0xffffffffU;               /* ERR_STAT clear */
}

static void dip_fill_ndg6(u32 *r, u32 w, u32 h, u32 seed)
{
	/* Crop/range window */
	r[0] = 0xd9000000U | (seed & 0xffffU); /* RAN_0 */
	r[1] = 0x00000000U;                    /* RAN_1 */
	r[2] = 0x0000a0f3U;                    /* RAN_2 */
	r[3] = (((h + 31U) & ~31U) << 16) | ((w + 15U) & ~15U); /* RAN_3: IMG_SIZE */
	r[4] = (w - 1U) << 16;                 /* CROP_X */
	r[5] = (h - 1U) << 16;                 /* CROP_Y */
}

/* ==================== Pass-2 IMGSYS DIP_A Hardware Frame Engine ==================== */

static inline u32 n1x_line_rate_hz(const struct n1x_cam_dev *cam)
{
	u32 base_vts = cam->vts ? (u32)cam->vts : 0x15b4U;

	return max_t(u32, 1000U, (u32)(cam->fps ? cam->fps : 30U) * base_vts);
}

static inline u32 n1x_bin_sens(const struct n1x_cam_dev *cam)
{
	/*
	 * OV08X40 2x2-binned 1920x1200 / 1920x1080 enables both vertical charge
	 * summing (0x3820=0x02) and horizontal summing (0x3821=0x14), yielding an
	 * exact 4:1 physical sensitivity ratio vs unbinned 3840x2400 / 3840x2160.
	 */
	return (cam->raw_w >= 3840U) ? 1U : 4U;
}

static s32 n1x_calc_scene_lv10(const struct n1x_cam_dev *cam)
{
	/*
	 * Continuous physical EV100 (0.1 EV units, -30..+130 -> LV -3.0..+13.0)
	 * from exact OV08X40 line time (1 / n1x_line_rate_hz), shutter lines,
	 * analog gain, digital gain, and OV08X40 4:1 binned charge-summing ratio:
	 * EV100 = log2(N^2 / t_sec) - log2(ISO / 100), N=2.0 -> 220 - 10*log2(E_us)
	 * Both 1920x1200 (4x charge-summed) and 3840x2400 (1x unbinned) produce the
	 * exact same physical EV100 in identical room lighting.
	 */
	u32 lrate = n1x_line_rate_hz(cam);
	u64 t_us = max_t(u64, 50ULL,
			 div_u64((u64)max_t(u32, cam->cur_exp, 8U) * 1000000ULL + (lrate >> 1),
				 lrate));
	u32 dg_q12 = max_t(u32, cam->ae_dgain_q12 ? cam->ae_dgain_q12 :
			   ((cam->cur_dgain ? cam->cur_dgain : 256U) << 4), 4096U);
	u64 gain_q8 = ((u64)max_t(u32, cam->cur_again, 256U) * (u64)dg_q12) >> 12;
	u64 e_us = max_t(u64, 100ULL, ((t_us * gain_q8) >> 8) * (u64)n1x_bin_sens(cam));
	int msb = fls64(e_us) - 1;
	u32 frac_q4 = (msb >= 4) ? (u32)((e_us >> (msb - 4)) & 0xfU) : 0U;
	s32 log2_q4 = (msb << 4) + (s32)frac_q4;
	s32 lv10 = 220 - ((log2_q4 * 10 + 8) >> 4);

	return clamp_t(s32, lv10, -30, 130);
}

static u32 n1x_c3d_srgb_oetf_q14(s32 lin_q14)
{
	/* 2-zone exact sRGB OETF LUT (Q14 0..16384 -> 10-bit 0..1023, <= 1 LSB error) */
	static const u16 oetf_lo[129] = {
		   0,    6,   13,   19,   26,   32,   39,   45,   51,   56,   61,   66,   71,   75,   79,   83,
		  87,   90,   94,   97,  101,  104,  107,  110,  113,  116,  119,  121,  124,  127,  129,  132,
		 135,  137,  139,  142,  144,  146,  149,  151,  153,  155,  157,  160,  162,  164,  166,  168,
		 170,  172,  174,  175,  177,  179,  181,  183,  185,  186,  188,  190,  192,  193,  195,  197,
		 198,  200,  202,  203,  205,  207,  208,  210,  211,  213,  214,  216,  217,  219,  220,  222,
		 223,  225,  226,  228,  229,  230,  232,  233,  235,  236,  237,  239,  240,  241,  243,  244,
		 245,  247,  248,  249,  250,  252,  253,  254,  256,  257,  258,  259,  260,  262,  263,  264,
		 265,  266,  268,  269,  270,  271,  272,  274,  275,  276,  277,  278,  279,  280,  281,  283,
		 284,
	};
	static const u16 oetf_hi[129] = {
		 284,  300,  315,  329,  343,  356,  368,  380,  392,  403,  413,  424,  434,  444,  453,  463,
		 472,  480,  489,  498,  506,  514,  522,  530,  537,  545,  552,  560,  567,  574,  581,  588,
		 594,  601,  608,  614,  620,  627,  633,  639,  645,  651,  657,  663,  669,  674,  680,  686,
		 691,  697,  702,  707,  713,  718,  723,  728,  734,  739,  744,  749,  754,  758,  763,  768,
		 773,  778,  782,  787,  792,  796,  801,  805,  810,  814,  819,  823,  828,  832,  836,  841,
		 845,  849,  853,  857,  862,  866,  870,  874,  878,  882,  886,  890,  894,  898,  902,  905,
		 909,  913,  917,  921,  925,  928,  932,  936,  939,  943,  947,  950,  954,  958,  961,  965,
		 968,  972,  975,  979,  982,  986,  989,  993,  996, 1000, 1003, 1006, 1010, 1013, 1016, 1020,
		1023,
	};
	u32 v, i, rem;

	if (lin_q14 <= 0)
		return 0U;
	if (lin_q14 >= 16384)
		return 1023U;
	v = (u32)lin_q14;
	if (v < 1024U) {
		i = v >> 3;
		rem = v & 7U;
		return (u32)oetf_lo[i] + ((((u32)oetf_lo[i + 1U] - (u32)oetf_lo[i]) * rem + 4U) >> 3);
	}
	v -= 1024U;
	i = v / 120U;
	if (i >= 128U)
		return 1023U;
	rem = v - i * 120U;
	return (u32)oetf_hi[i] + (((u32)oetf_hi[i + 1U] - (u32)oetf_hi[i]) * rem + 60U) / 120U;
}

static u32 n1x_c3d_atan2_deg10(s32 y, s32 x)
{
	static const u16 atan_tbl[65] = {
		   0,    9,   18,   27,   36,   45,   54,   62,   71,   80,   89,   98,  106,  115,  123,  132,
		 140,  149,  157,  165,  174,  182,  190,  198,  206,  213,  221,  229,  236,  244,  251,  258,
		 266,  273,  280,  287,  294,  300,  307,  314,  320,  326,  333,  339,  345,  351,  357,  363,
		 369,  374,  380,  386,  391,  396,  402,  407,  412,  417,  422,  427,  432,  436,  441,  445,
		 450,
	};
	u32 ax, ay, t64;
	s32 a;

	if (x == 0 && y == 0)
		return 0U;
	ax = (u32)((x < 0) ? -x : x);
	ay = (u32)((y < 0) ? -y : y);
	if (ax >= ay) {
		t64 = (ay * 64U + (ax >> 1)) / ax;
		a = (s32)atan_tbl[min_t(u32, t64, 64U)];
	} else {
		t64 = (ax * 64U + (ay >> 1)) / ay;
		a = 900 - (s32)atan_tbl[min_t(u32, t64, 64U)];
	}
	if (x < 0)
		a = 1800 - a;
	if (y < 0)
		a = 3600 - a;
	if (a >= 3600)
		a -= 3600;
	return (u32)a;
}

static void n1x_c3d_sincos_deg10_q10(s32 deg10, s32 *sin_out, s32 *cos_out)
{
	static const u16 sin_q10[91] = {
		   0,   18,   36,   54,   71,   89,  107,  125,  143,  160,  178,  195,  213,  230,  248,  265,
		 282,  299,  316,  333,  350,  367,  384,  400,  416,  433,  449,  465,  481,  496,  512,  527,
		 543,  558,  573,  587,  602,  616,  630,  644,  658,  672,  685,  698,  711,  724,  737,  749,
		 761,  773,  784,  796,  807,  818,  828,  839,  849,  859,  868,  878,  887,  896,  904,  912,
		 920,  928,  935,  943,  949,  956,  962,  968,  974,  979,  984,  989,  994,  998, 1002, 1005,
		1008, 1011, 1014, 1016, 1018, 1020, 1021, 1022, 1023, 1024, 1024,
	};
	bool neg = deg10 < 0;
	u32 a = (u32)(neg ? -deg10 : deg10) % 3600U;
	s32 s = 0, c = 1024;

	if (a <= 900U) {
		u32 d = a / 10U, f = a % 10U, dc = 90U - d;

		s = (d < 90U) ? (s32)sin_q10[d] + (((s32)sin_q10[d + 1U] - (s32)sin_q10[d]) * (s32)f + 5) / 10 : 1024;
		c = (dc > 0U) ? (s32)sin_q10[dc] - (((s32)sin_q10[dc] - (s32)sin_q10[dc - 1U]) * (s32)f + 5) / 10 : 0;
	} else if (a <= 1800U) {
		u32 b = 1800U - a, d = b / 10U, f = b % 10U, dc = 90U - d;

		s = (d < 90U) ? (s32)sin_q10[d] + (((s32)sin_q10[d + 1U] - (s32)sin_q10[d]) * (s32)f + 5) / 10 : 1024;
		c = -((dc > 0U) ? (s32)sin_q10[dc] - (((s32)sin_q10[dc] - (s32)sin_q10[dc - 1U]) * (s32)f + 5) / 10 : 0);
	}
	*sin_out = neg ? -s : s;
	*cos_out = c;
}

static u32 n1x_c3d_gamut_kmax_q10(s32 c0, s32 c1, s32 c2, u32 yl_q14)
{
	const s32 cs[3] = { c0, c1, c2 };
	u32 kmax = 1024U * 1024U;
	u32 rem_y = (yl_q14 < 16384U) ? (16384U - yl_q14) : 0U;
	int i;

	for (i = 0; i < 3; i++) {
		s32 cc = cs[i];

		if (cc < 0) {
			u32 kl = (32768U * 1024U) / (3U * (u32)(-cc));

			if (kl < kmax)
				kmax = kl;
		} else if (cc > 0) {
			if (rem_y == 0U || yl_q14 == 0U) {
				kmax = 0U;
			} else {
				u32 ku = (u32)div_u64((u64)rem_y << 25,
						      3U * yl_q14 * (u32)cc);

				if (ku < kmax)
					kmax = ku;
			}
		}
	}
	return kmax;
}

static u32 n1x_c3d_eval_sat_curve_q4(const u8 pt[6], const u8 sgain[5][4],
				     u32 l_hk, u32 s_in_q4)
{
	u32 lp0 = pt[0];
	u32 lp1 = (pt[1] > pt[0]) ? pt[1] : (pt[0] + 1U);
	u32 lv0, lv1, lw_q8, seg, j;
	s32 sl[5];
	s32 acc;

	if (l_hk <= lp0) {
		lv0 = 0U;
		lv1 = 1U;
		lw_q8 = lp0 ? ((l_hk * 256U) / lp0) : 256U;
	} else if (l_hk <= lp1) {
		lv0 = 1U;
		lv1 = 2U;
		lw_q8 = ((l_hk - lp0) * 256U) / (lp1 - lp0);
	} else {
		lv0 = 2U;
		lv1 = 3U;
		lw_q8 = (lp1 < 255U) ? (((l_hk - lp1) * 256U) / (255U - lp1)) : 256U;
	}

	for (seg = 0U; seg < 5U; seg++) {
		u32 g0 = sgain[seg][lv0];
		u32 g1 = sgain[seg][lv1];

		sl[seg] = (s32)((g0 * (256U - lw_q8) + g1 * lw_q8 + 128U) >> 8);
	}

	/* Piecewise-linear saturation integration over 4 sat knots pt[2..5], unity = 128 */
	acc = sl[0] * (s32)s_in_q4;
	for (j = 0U; j < 4U; j++) {
		u32 kj_q4 = (u32)pt[2U + j] << 4;

		if (s_in_q4 > kj_q4)
			acc += (sl[j + 1U] - sl[j]) * (s32)(s_in_q4 - kj_q4);
	}
	if (acc <= 0)
		return 0U;
	return min_t(u32, (u32)((acc + 64) >> 7), 127U * 16U);
}

static void n1x_dip_update_c3d_lut(struct n1x_cam_dev *cam)
{
	/*
	 * OV08X40 17x17x17 C3D LUT builder (table +
	 * table, 6 LV x 10 CT x 36 hues x 5 sat segs x 4 luma vertices):
	 * - Exact piecewise-linear t_cct -> Kelvin mapping across {2300..6500} K
	 * - Bilinear interpolation across the 4 surrounding (LV, CT) grid cells
	 * - Linear-light chromaticity opponent space (primary angles 19.8/145.3/293.4 deg)
	 * with exact [0, 1]^3 gamut-ray saturation normalization (0..127),
	 * Helmholtz-Kohlrausch perceptual lightness preservation, and unity=128
	 * piecewise-linear per-hue/luma/sat integration + G_SAT (unity=128)
	 * - Strict neutral gray identity on all 17 diagonal nodes (R==G==B)
	 * - Cached per quantized (LV, CT) bucket: 0.00% steady-state CPU
	 */
	static const u16 ccm_k_tbl[5] = { 2300U, 2850U, 3750U, 5100U, 6500U };
	static const u16 srgb17_lin_q14[17] = {
		    0,    85,   235,   482,   835,  1306,  1905,  2638,
		 3514,  4540,  5722,  7067,  8580, 10266, 12132, 14182, 16384
	};
	u32 t_cct = min_t(u32, cam->cur_t_cct, 400U);
	u32 t_seg = min_t(u32, t_cct / 100U, 3U);
	u32 t_frac = t_cct - t_seg * 100U;
	u32 cct = (u32)ccm_k_tbl[t_seg] +
		  (((u32)ccm_k_tbl[t_seg + 1U] - (u32)ccm_k_tbl[t_seg]) * t_frac) / 100U;
	s32 lv10 = n1x_calc_scene_lv10(cam);
	u32 li = 0, ci = 0, lw = 0, cw = 0;
	u32 cache_key;
	u32 gsat, ghue;
	u32 w00, w01, w10, w11;
	u8 *hgain = cam->c3d_hgain_tmp;
	const u8 *hp00, *hp01, *hp10, *hp11;
	const struct n1x_c3d_sat_prof *sp00, *sp01, *sp10, *sp11;
	u32 h, sseg, lv, pk, r, g, b, idx = 0;

	if (lv10 <= n1x_ov08x40_c3d_lv_anchors[0]) {
		li = 0; lw = 0;
	} else if (lv10 >= n1x_ov08x40_c3d_lv_anchors[5]) {
		li = 4; lw = 256;
	} else {
		for (li = 0; li < 5; li++) {
			if (lv10 < n1x_ov08x40_c3d_lv_anchors[li + 1]) {
				s32 span = n1x_ov08x40_c3d_lv_anchors[li + 1] -
					   n1x_ov08x40_c3d_lv_anchors[li];
				lw = (u32)(((lv10 - n1x_ov08x40_c3d_lv_anchors[li]) * 256) / span);
				break;
			}
		}
	}

	if (cct <= n1x_ov08x40_c3d_ct_anchors[0]) {
		ci = 0; cw = 0;
	} else if (cct >= n1x_ov08x40_c3d_ct_anchors[9]) {
		ci = 8; cw = 256;
	} else {
		for (ci = 0; ci < 9; ci++) {
			if (cct < n1x_ov08x40_c3d_ct_anchors[ci + 1]) {
				u32 span = n1x_ov08x40_c3d_ct_anchors[ci + 1] -
					   n1x_ov08x40_c3d_ct_anchors[ci];
				cw = ((cct - n1x_ov08x40_c3d_ct_anchors[ci]) * 256U) / span;
				break;
			}
		}
	}

	cache_key = 0x80000000U | (li << 24) | ((lw >> 4) << 16) | (ci << 8) | (cw >> 4);
	if (cache_key == cam->c3d_cached_gsat)
		return;

	w00 = ((256U - lw) * (256U - cw)) >> 8;
	w01 = ((256U - lw) * cw) >> 8;
	w10 = (lw * (256U - cw)) >> 8;
	w11 = 256U - w00 - w01 - w10;

	gsat = ((u32)n1x_ov08x40_c3d_gsat[li][ci] * w00 +
		(u32)n1x_ov08x40_c3d_gsat[li][ci + 1] * w01 +
		(u32)n1x_ov08x40_c3d_gsat[li + 1][ci] * w10 +
		(u32)n1x_ov08x40_c3d_gsat[li + 1][ci + 1] * w11 + 128U) >> 8;
	ghue = ((u32)n1x_ov08x40_c3d_ghue[li][ci] * w00 +
		(u32)n1x_ov08x40_c3d_ghue[li][ci + 1] * w01 +
		(u32)n1x_ov08x40_c3d_ghue[li + 1][ci] * w10 +
		(u32)n1x_ov08x40_c3d_ghue[li + 1][ci + 1] * w11 + 128U) >> 8;

	hp00 = n1x_ov08x40_c3d_hue_profs[n1x_ov08x40_c3d_hue_map[li][ci]];
	hp01 = n1x_ov08x40_c3d_hue_profs[n1x_ov08x40_c3d_hue_map[li][ci + 1]];
	hp10 = n1x_ov08x40_c3d_hue_profs[n1x_ov08x40_c3d_hue_map[li + 1][ci]];
	hp11 = n1x_ov08x40_c3d_hue_profs[n1x_ov08x40_c3d_hue_map[li + 1][ci + 1]];

	sp00 = &n1x_ov08x40_c3d_sat_profs[n1x_ov08x40_c3d_sat_map[li][ci]];
	sp01 = &n1x_ov08x40_c3d_sat_profs[n1x_ov08x40_c3d_sat_map[li][ci + 1]];
	sp10 = &n1x_ov08x40_c3d_sat_profs[n1x_ov08x40_c3d_sat_map[li + 1][ci]];
	sp11 = &n1x_ov08x40_c3d_sat_profs[n1x_ov08x40_c3d_sat_map[li + 1][ci + 1]];

	for (h = 0U; h < 36U; h++) {
		hgain[h] = (u8)(((u32)hp00[h] * w00 + (u32)hp01[h] * w01 +
				 (u32)hp10[h] * w10 + (u32)hp11[h] * w11 + 128U) >> 8);
		for (pk = 0U; pk < 6U; pk++) {
			cam->c3d_pt_tmp[h][pk] = (u8)(((u32)sp00->pt[h][pk] * w00 +
						       (u32)sp01->pt[h][pk] * w01 +
						       (u32)sp10->pt[h][pk] * w10 +
						       (u32)sp11->pt[h][pk] * w11 + 128U) >> 8);
		}
		for (sseg = 0U; sseg < 5U; sseg++) {
			for (lv = 0U; lv < 4U; lv++) {
				cam->c3d_sgain_tmp[h][sseg][lv] =
					(u8)(((u32)sp00->gain[h][sseg][lv] * w00 +
					      (u32)sp01->gain[h][sseg][lv] * w01 +
					      (u32)sp10->gain[h][sseg][lv] * w10 +
					      (u32)sp11->gain[h][sseg][lv] * w11 + 128U) >> 8);
			}
		}
	}

	/* Populate 17x17x17 C3D LUT (idx = r*289 + g*17 + b, 10-bit RGB) */
	for (r = 0U; r < 17U; r++) {
		u32 rv0 = (r == 16U) ? 1023U : (r * 64U);
		s32 rl = (s32)srgb17_lin_q14[r];

		for (g = 0U; g < 17U; g++) {
			u32 gv0 = (g == 16U) ? 1023U : (g * 64U);
			s32 gl = (s32)srgb17_lin_q14[g];

			for (b = 0U; b < 17U; b++) {
				u32 bv0 = (b == 16U) ? 1023U : (b * 64U);
				s32 bl = (s32)srgb17_lin_q14[b];
				s32 s_rgb, den3, cr, cg, cb, ca, cbv;
				s32 cr_r, cg_r, cb_r, dh_deg10, hg;
				s32 rl_out, gl_out, bl_out;
				u32 yl, yl_out, kmax_in, kmax_out, k_scale_q10;
				u32 s_in_q4, s_mid0, s_mid1, s_mid_q4, s_out_q4;
				u32 hk_in_q10, hk_out_q10, l_hk;
				u32 h_deg10, hb0, hb1, hf;
				u32 h_out_deg10, hb0_o, hb1_o, hf_o;
				u32 rv, gv, bv;

				/* Strict identity on neutral diagonal (zero gray/white cast) */
				if (r == g && g == b) {
					cam->c3d_lut_cache[idx++] =
						rv0 | (gv0 << 10) | (bv0 << 20);
					continue;
				}

				s_rgb = rl + gl + bl;
				yl = (u32)((s_rgb + 1) / 3);
				den3 = 3 * s_rgb;
				cr = ((3 * rl - s_rgb) * 32768) / den3;
				cg = ((3 * gl - s_rgb) * 32768) / den3;
				cb = -(cr + cg);

				/* Zero-row-sum linear opponent plane (R=19.8, G=145.3, B=293.4 deg) */
				ca = (620 * cr - 1024 * cg + 404 * cb) >> 10;
				cbv = (223 * cr + 710 * cg - 933 * cb) >> 10;
				h_deg10 = n1x_c3d_atan2_deg10(cbv, ca);

				kmax_in = max_t(u32, n1x_c3d_gamut_kmax_q10(cr, cg, cb, yl), 1024U);
				s_in_q4 = min_t(u32, 127U * 16U,
						(127U * 16U * 1024U + (kmax_in >> 1)) / kmax_in);

				/* Helmholtz-Kohlrausch perceptual linear lightness L_hk (0..255) */
				hk_in_q10 = 1024U - (164U * s_in_q4) / 2032U;
				l_hk = min_t(u32, 255U, (u32)(((u64)yl * 265ULL * hk_in_q10) >> 24));

				hb0 = (h_deg10 / 100U) % 36U;
				hb1 = (hb0 + 1U) % 36U;
				hf = h_deg10 % 100U;
				hg = (s32)(((u32)hgain[hb0] * (100U - hf) +
					    (u32)hgain[hb1] * hf + 50U) / 100U);
				dh_deg10 = ((hg + (s32)ghue - 256) * 450) / 128;
				h_out_deg10 = (u32)((((s32)h_deg10 + dh_deg10) % 3600 + 3600) % 3600);

				hb0_o = (h_out_deg10 / 100U) % 36U;
				hb1_o = (hb0_o + 1U) % 36U;
				hf_o = h_out_deg10 % 100U;
				s_mid0 = n1x_c3d_eval_sat_curve_q4(cam->c3d_pt_tmp[hb0_o],
								   cam->c3d_sgain_tmp[hb0_o],
								   l_hk, s_in_q4);
				s_mid1 = n1x_c3d_eval_sat_curve_q4(cam->c3d_pt_tmp[hb1_o],
								   cam->c3d_sgain_tmp[hb1_o],
								   l_hk, s_in_q4);
				s_mid_q4 = (s_mid0 * (100U - hf_o) + s_mid1 * hf_o + 50U) / 100U;
				s_out_q4 = min_t(u32, 127U * 16U, (s_mid_q4 * gsat + 64U) >> 7);

				if (dh_deg10 != 0) {
					s32 sn, cs, ca2, cb2;

					n1x_c3d_sincos_deg10_q10(dh_deg10, &sn, &cs);
					ca2 = (ca * cs - cbv * sn + 512) >> 10;
					cb2 = (ca * sn + cbv * cs + 512) >> 10;
					cr_r = (859 * ca2 + 747 * cb2 + 512) >> 10;
					cg_r = (-604 * ca2 + 113 * cb2 + 512) >> 10;
					cb_r = -(cr_r + cg_r);
				} else {
					cr_r = cr;
					cg_r = cg;
					cb_r = cb;
				}

				hk_out_q10 = 1024U - (164U * s_out_q4) / 2032U;
				yl_out = min_t(u32, 16384U,
					       (yl * hk_in_q10 + (hk_out_q10 >> 1)) / hk_out_q10);
				kmax_out = n1x_c3d_gamut_kmax_q10(cr_r, cg_r, cb_r, yl_out);
				k_scale_q10 = (u32)div_u64((u64)kmax_out * s_out_q4 + 1016ULL,
							   127U * 16U);

				rl_out = (s32)yl_out +
					 (s32)((((s64)yl_out * 3LL * (s64)cr_r * (s64)k_scale_q10) +
						(1LL << 24)) >> 25);
				gl_out = (s32)yl_out +
					 (s32)((((s64)yl_out * 3LL * (s64)cg_r * (s64)k_scale_q10) +
						(1LL << 24)) >> 25);
				bl_out = (s32)yl_out +
					 (s32)((((s64)yl_out * 3LL * (s64)cb_r * (s64)k_scale_q10) +
						(1LL << 24)) >> 25);

				rv = n1x_c3d_srgb_oetf_q14(rl_out);
				gv = n1x_c3d_srgb_oetf_q14(gl_out);
				bv = n1x_c3d_srgb_oetf_q14(bl_out);
				cam->c3d_lut_cache[idx++] = rv | (gv << 10) | (bv << 20);
			}
		}
	}
	cam->c3d_cached_gsat = cache_key;
}

static const u32 n1x_ov08x40_tnc_y2r_r2y[12] = {
	0x00000200U, 0x000002ceU, 0x07500200U, 0x00000692U,
	0x038b0200U, 0x00000000U, 0x012d0099U, 0x0000003aU,
	0x075607aaU, 0x00000100U, 0x072a0100U, 0x000007d6U,
};

static const u32 n1x_ov08x40_tnchfe[12] = {
	0x00030006U, 0x0009000cU, 0x00030006U, 0x0009000cU,
	0x00102040U, 0x06060606U, 0x00000000U, 0x00000710U,
	0x000e0900U, 0x00001000U, 0x7f7f0000U, 0x000000ffU,
};

static const u32 n1x_ov08x40_tnchfr[4] = {
	0x10100000U, 0x002060e0U, 0x00404040U, 0x00000000U,
};

static void traw_fill_dma12(u32 *r, u32 xsize_bytes, u32 ysize_lines, u32 stride,
			    u32 fifo, bool is_rdma)
{
	memset(r, 0, 12 * sizeof(u32));
	r[0] = xsize_bytes - 1U;                            /* +0x10 XSIZE */
	r[1] = ysize_lines - 1U;                            /* +0x14 YSIZE */
	r[2] = stride & 0xffffU;                            /* +0x18 STRIDE */
	r[3] = 0U;                                          /* +0x1c BASIC (8-bit) */
	r[4] = 0x10000000U | (fifo & 0xfffU);               /* +0x20 CON2 */
	r[5] = 0x10000000U | (((fifo / 3U) & 0xfffU) << 16) |
	       ((fifo / 6U) & 0xfffU);                      /* +0x24 CON3 */
	r[6] = ((fifo & 0xfffU) << 16) | (fifo & 0xfffU);   /* +0x28 CON4 */
	r[9] = is_rdma ? 0x07ff07ffU : 0x00790079U;         /* +0x34 CROP/ERR */
}

static void traw_fill_drzh2n21(u32 *r, u32 in_w, u32 in_h, u32 out_w, u32 out_h,
			       bool is_luma)
{
	u32 h_step = (u32)div_u64(((u64)out_w << 20) + (in_w >> 1), in_w);
	u32 v_step = (u32)div_u64(((u64)out_h << 20) + (in_h >> 1), in_h);
	/* TBL_SEL=2 for downscale, 5 for 1:1 */
	u32 tbl = (in_w == out_w && in_h == out_h) ? 5U : 2U;

	memset(r, 0, 21 * sizeof(u32));
	r[0]  = 0x3U | (is_luma ? BIT(3) : 0U) | (tbl << 8) | (tbl << 16); /* CON1 */
	r[2]  = (in_h << 16) | in_w;                                       /* IN_IMG */
	r[3]  = (out_h << 16) | out_w;                                     /* OUT_IMG */
	r[19] = h_step & 0x1fffffU;                                        /* HORI_STEP */
	r[20] = v_step & 0x1fffffU;                                        /* VERT_STEP */
}

/*
 * Single Pass-2 TRAW hardware pass (width <= 1920px frame mode).
 * Supports horizontal stripe offsets/strides for 4K 2-stripe pyramid generation.
 */
/* Internal TRAW pass control flags (ORed into mask of n1x_traw_append_pass) */
#define TRAW_MASK_OMC_DL BIT(6) /* OMC_TNR -> TRAW WIF_T4 Direct Link input (no IMGI_T1) */
#define TRAW_MASK_LTRAW  BIT(7) /* Dispatch pass to LTRAW (0x34040000, ev=9) instead of TRAW (0x34700000, ev=1) */

struct n1x_traw_batch {
	u64 *cmds;
	u32 ncmds;
	u32 last_hi;
	u32 slot;
	u64 f3_override_iova;
	bool cg_inited;
	bool traw_int_inited;
	bool ltraw_int_inited;
	bool defer_start;
};

static void n1x_traw_batch_init(struct n1x_cam_dev *cam, struct n1x_traw_batch *b)
{
	memset(b, 0, sizeof(*b));
	b->cmds = (u64 *)cam->gce_cmd_cpu;
	b->last_hi = 0xffffffffU;
}

static inline void n1x_traw_emit_dual_start_wfe(struct n1x_traw_batch *b)
{
	gce_emit_clear_ev(b->cmds, &b->ncmds, GCE_EV_TRAW_THR0_DONE);
	gce_emit_clear_ev(b->cmds, &b->ncmds, GCE_EV_LTRAW_THR0_DONE);
	gce_emit_write(b->cmds, &b->ncmds, &b->last_hi, 0x34700000U, 0x1U);
	gce_emit_write(b->cmds, &b->ncmds, &b->last_hi, 0x34040000U, 0x1U);
	gce_emit_wfe(b->cmds, &b->ncmds, GCE_EV_TRAW_THR0_DONE);
	gce_emit_wfe(b->cmds, &b->ncmds, GCE_EV_LTRAW_THR0_DONE);
}

static int n1x_traw_batch_flush(struct n1x_cam_dev *cam, struct n1x_traw_batch *b)
{
	int ret;

	if (!b->ncmds)
		return 0;
	wmb();
	gce_emit_eoc_jump(b->cmds, &b->ncmds);
	ret = n1x_gce_run_cmds(cam, b->cmds, b->ncmds);
	b->ncmds = 0U;
	b->last_hi = 0xffffffffU;
	b->slot = 0U;
	return ret;
}

/*
 * Initialize Pass-2 TRAW TCY_T5 (0x0d3c0, 39 words) to TCY_T5
 * identity curve (y[i]=i*16 for i=0..64, TCY_GAIN=0x1010, slopes=0x20, word[33]|=1).
 */
static void n1x_traw_init_me_tcy(struct n1x_cam_dev *cam)
{
	u32 i;

	for (i = 0U; i <= 64U; i++)
		cam->tcy_t5_y[i] = (u16)(i * 16U);
	for (i = 0U; i < 32U; i++)
		cam->tcy_t5_regs[i] = ((u32)cam->tcy_t5_y[i * 2U + 2U] << 16) |
				      (u32)cam->tcy_t5_y[i * 2U + 1U];
	cam->tcy_t5_regs[32] = 0x00001010U; /* TCY_GAIN: C_GAIN=16, Y_GAIN=16 */
	cam->tcy_t5_regs[33] = 0x20202021U; /* mt8991 IMGSYS forces BIT(0) */
	cam->tcy_t5_regs[34] = 0x20202020U;
	cam->tcy_t5_regs[35] = 0x20202020U;
	cam->tcy_t5_regs[36] = 0x20202020U;
	cam->tcy_t5_regs[37] = 0x00002020U;
	cam->tcy_t5_regs[38] = 0x00000000U;
	cam->tcy_t5_valid = true;
}

/* MCNR DS2/DS4 pyramid sizing & ceil-even pyramid sizing */
static inline bool n1x_mcnr_is_ds4(u32 w, u32 h)
{
	return ((u64)w * (u64)h) >= 8000000ULL;
}

static inline u32 n1x_mcnr_div_even(u32 v, u32 div)
{
	return ((v + (div - 1U)) / div + 1U) & ~1U;
}

/*
 * Append one Pass-2 TRAW hardware pass to a GCE0 batch (<= 800px input width).
 * Each pass uses its own 8 KB CQ+vreg slot in IMGSYS_TRAW_CQ_IOVA (256 KB).
 */
static noinline void n1x_traw_append_pass(struct n1x_cam_dev *cam,
				 struct n1x_traw_batch *b,
				 u64 in_y_iova, u64 in_uv_iova,
				 u32 in_w, u32 in_h, u32 in_stride,
				 bool in_10b, bool out_10b, bool out_f2_10b,
				 u32 mask, u64 me_base_iova,
				 u64 f1_base_iova, u32 f1_xoff, u32 f1_stride,
				 u32 f1_w, u32 f1_h,
				 u64 f2_base_iova, u32 f2_xoff, u32 f2_stride,
				 u32 f2_w, u32 f2_h,
				 u32 f3_xoff, u32 f3_stride,
				 u32 f3_w, u32 f3_h,
				 u32 me_xoff, u32 me_stride,
				 u32 me_w, u32 me_h)
{
	static const u32 traw_cg_addrs[] = {
		0x34780008U, 0x34000008U, 0x34000058U, 0x34710008U, 0x34740008U,
	};
	bool en_f1     = !!(mask & BIT(0));
	bool en_f2     = !!(mask & BIT(1)) && en_f1;
	bool en_f3     = !!(mask & BIT(2)) && en_f2;
	bool en_mel0   = !!(mask & BIT(3));
	bool en_tncs   = !!(mask & BIT(4));
	bool en_tcy    = en_mel0 && !!(mask & BIT(5)) && READ_ONCE(tcy_t5_en);
	bool omc_dl    = !!(mask & TRAW_MASK_OMC_DL);
	bool use_ltraw = !!(mask & TRAW_MASK_LTRAW) && !en_mel0 && !en_tncs;
	u32 hw_base    = use_ltraw ? 0x34040000U : 0x34700000U;
	u32 hw_ev      = use_ltraw ? GCE_EV_LTRAW_THR0_DONE : GCE_EV_TRAW_THR0_DONE;
	u32 out_fmt    = out_10b    ? 0x23U : 0x03U;
	u32 out_f2_fmt = out_f2_10b ? 0x23U : 0x03U;
	u64 *cmds = b->cmds;
	u32 slot_off = (b->slot & 0x1fU) * 0x2000U;
	struct dip_cq_desc *descs;
	u32 ndesc = 0, desc_bytes;
	u32 *vreg;
	u64 cq_iova = IMGSYS_TRAW_CQ_IOVA + slot_off;
	u64 vreg_iova = IMGSYS_TRAW_CQ_IOVA + slot_off + 0x400ULL;
	u32 voff = 0;
	u64 tncso_iova  = IMGSYS_TNCS_IOVA + 0x00000ULL;
	u64 tncsbo_iova = IMGSYS_TNCS_IOVA + 0x40000ULL;
	u64 tncsho_iova = IMGSYS_TNCS_IOVA + 0x50000ULL;
	u32 gtms_w = min_t(u32, clamp_t(u32, (in_w / 10U + 2U) & ~1U, 128U, 480U), in_w & ~1U);
	u32 gtms_h = min_t(u32, clamp_t(u32, (in_h / 10U + 2U) & ~1U, 96U, 360U), in_h & ~1U);
	u32 slm_w  = min_t(u32, clamp_t(u32, (in_w / 10U + 2U) & ~1U, 64U, 384U), in_w & ~1U);
	u32 slm_h  = min_t(u32, clamp_t(u32, (in_h / 10U + 2U) & ~1U, 48U, 240U), in_h & ~1U);
	u32 bces_bx = 12U, bces_by = 9U;
	u32 bces_bw = max_t(u32, (min_t(u32, 480U, in_w) / bces_bx) & ~1U, 2U);
	u32 bces_bh = max_t(u32, (min_t(u32, 288U, in_h) / bces_by) & ~1U, 2U);
	u32 bces_w = bces_bw * bces_bx, bces_h = bces_bh * bces_by;
	u32 *ctl;
	u32 i;

	memset((u8 *)cam->traw_cq_cpu + slot_off, 0, en_tncs ? 0x1c00U : 0x1000U);
	descs = (struct dip_cq_desc *)((u8 *)cam->traw_cq_cpu + slot_off);
	vreg  = (u32 *)((u8 *)cam->traw_cq_cpu + slot_off + 0x400U);

	/* 1. TRAWCTL 0x0010..0x0084 (30 regs) — supports both IMGI_T1 M2M and OMC_TNR->TRAW WIF_T4 DL */
	ctl = &vreg[voff];
	/* 0x0010 TRAW_EN0: mt8991 IMGSYS (0x980 UNP_T2/T3+PLNR_T1 on OMC DL; +BIT20 on IMGI_T1) */
	ctl[0]  = omc_dl ? (BIT(7) | BIT(8) | BIT(11)) :
		  (BIT(7) | BIT(8) | BIT(11) | BIT(20) |
		   (en_tncs ? (BIT(13) | BIT(14)) : 0U));
	/* 0x0014 TRAW_EN1: C2G_T1 + IGGM_T1 for TNCS */
	ctl[1]  = en_tncs ? (BIT(2) | BIT(3)) : 0U;
	/* 0x0018 TRAW_EN2: WIF_T4 (0x00380000) for OMC DL + TNCS_T1 (bit 14) */
	ctl[2]  = (omc_dl ? 0x00380000U : 0U) | (en_tncs ? BIT(14) : 0U);
	/* 0x001c TRAW_EN3: DRZH2N_T1..T6 + PLNW_T2 + BIT(17) YUV420_T1/RZ_TOP */
	ctl[3]  = ((en_f1 || en_f2 || en_f3 || en_mel0) ? BIT(17) : 0U) |
		  (en_f1 ? (BIT(0) | BIT(1) | BIT(2)) : 0U) |
		  (en_f2 ? (BIT(6) | BIT(7)) : 0U) |
		  (en_f3 ? (BIT(8) | BIT(9)) : 0U);
	/* 0x0024 YUV_EN1: RZH1N2T_T1 (bit 5) + TCY_T5 (bit 6, ME_L0 only) */
	ctl[5]  = (en_mel0 ? BIT(5) : 0U) | (en_tcy ? BIT(6) : 0U);
	/* 0x003c DMA_EN0: 0 on OMC DL ; IMGI_T1 + IMGBI_T1 on M2M */
	ctl[11] = omc_dl ? 0U : (BIT(0) | BIT(1));
	/* 0x0040 DMA_EN1: YUVO_T2..T4 + RZH1N2TO_T1 (bit 27, ME L0) + TNCSO/BO/HO (bits 12..14) */
	ctl[12] = (en_f1 ? (BIT(5) | BIT(6)) : 0U) |
		  (en_f2 ? (BIT(7) | BIT(8)) : 0U) |
		  (en_f3 ? (BIT(9) | BIT(10)) : 0U) |
		  (en_mel0 ? BIT(27) : 0U) |
		  (en_tncs ? (BIT(12) | BIT(13) | BIT(14)) : 0U);
	/* 0x0058 MUX_SEL0: BIT(4) only on OMC DL ; +BIT(21)|BIT(26) on IMGI_T1 */
	ctl[18] = omc_dl ? BIT(4) : (BIT(4) | BIT(21) | BIT(26) | (en_tncs ? BIT(20) : 0U));
	/* 0x005c MUX_SEL1: BIT(25) OMC WIF_T4 DL mux or RZH1N2T_T1 ME_L0 */
	ctl[19] = omc_dl ? BIT(25) : (en_mel0 ? (BIT(24) | BIT(22)) : 0U);
	/* 0x0068 FMT_SEL0: [7:0]=0 on OMC DL , [31:24]=YUVO_T2 fmt */
	ctl[22] = (omc_dl ? 0U : (in_10b ? 0x23U : 0x03U)) | (en_f1 ? (out_fmt << 24) : 0U);
	/* 0x006c FMT_SEL1: YUVO_T3=out_f2_fmt, YUVO_T4=out_fmt<<8 */
	ctl[23] = (en_f2 ? out_f2_fmt : 0U) | (en_f3 ? (out_fmt << 8) : 0U);
	/* 0x0080 / 0x0084: 0 on OMC DL; 0x00440dd6 / 0x40 on IMGI_T1 */
	ctl[28] = omc_dl ? 0U : 0x00440dd6U;
	ctl[29] = omc_dl ? 0U : 0x00000040U;
	dip_cq_add(descs, &ndesc, 0x00010U, 30U, vreg_iova + voff * 4ULL);
	voff += 32U;

	/* 2. TRAWCTL_TDR_CTL 0x002d0..0x002dc (frame mode, TDR off, 0x2dc = 0x330) */
	vreg[voff + 0] = 0U;
	vreg[voff + 1] = 0U;
	vreg[voff + 2] = 0U;
	vreg[voff + 3] = 0x330U;
	dip_cq_add(descs, &ndesc, 0x002d0U, 4U, vreg_iova + voff * 4ULL);
	voff += 4U;

	/* 3. UNP_T2 (0x08200) + UNP_T3 (0x08240): clear UV_SIGN/OFST_EDB; skip IMGI_T1/IMGBI_T1 on OMC DL */
	if (omc_dl) {
		vreg[voff + 0] = 0U;
		vreg[voff + 1] = 0U;
		dip_cq_add(descs, &ndesc, 0x08200U, 2U, vreg_iova + voff * 4ULL);
		dip_cq_add(descs, &ndesc, 0x08240U, 2U, vreg_iova + voff * 4ULL);
		voff += 4U;
	} else {
		bool pad16 = in_10b && ((in_w & 63U) != 0U);
		u32 unp_edb = pad16 ? (((in_w * 10U) & 0x7fU) << 8) : 0U;
		u32 in_xbytes = in_10b ? (pad16 ? ALIGN((in_w * 5U) / 4U, 16U) : ((in_w * 5U) / 4U)) : in_w;

		vreg[voff + 0] = unp_edb;
		vreg[voff + 1] = 0U;
		dip_cq_add(descs, &ndesc, 0x08200U, 2U, vreg_iova + voff * 4ULL);
		dip_cq_add(descs, &ndesc, 0x08240U, 2U, vreg_iova + voff * 4ULL);
		voff += 4U;

		/* 4. IMGI_T1 (0x04210) + IMGBI_T1 (0x04280) */
		traw_fill_dma12(&vreg[voff], in_xbytes, in_h, in_stride, 0x2f0U, true);
		dip_cq_add(descs, &ndesc, 0x04210U, 12U, vreg_iova + voff * 4ULL);
		voff += 16U;

		traw_fill_dma12(&vreg[voff], in_xbytes, in_h >> 1, in_stride, 0x178U, true);
		dip_cq_add(descs, &ndesc, 0x04280U, 12U, vreg_iova + voff * 4ULL);
		voff += 16U;
	}

	/* 5. Pyramid outputs: F1 (1/2x), F2 (1/4x), F3 (1/8x), ME L0 */
	if (en_f1) {
		u32 f1_xbytes = out_10b ? ((f1_w * 5U) / 4U) : f1_w;

		traw_fill_drzh2n21(&vreg[voff], in_w, in_h, f1_w, f1_h, true);
		dip_cq_add(descs, &ndesc, 0x0b000U, 21U, vreg_iova + voff * 4ULL);
		voff += 24U;

		/* Chroma DRZH2N takes FULL (in_w, in_h) -> (f1_w, f1_h) in TRAW */
		traw_fill_drzh2n21(&vreg[voff], in_w, in_h, f1_w, f1_h, false);
		dip_cq_add(descs, &ndesc, 0x0b080U, 21U, vreg_iova + voff * 4ULL);
		voff += 24U;

		traw_fill_dma12(&vreg[voff], f1_xbytes, f1_h, f1_stride, 0x2f0U, false);
		dip_cq_add(descs, &ndesc, 0x05010U, 11U, vreg_iova + voff * 4ULL);
		voff += 16U;

		traw_fill_dma12(&vreg[voff], f1_xbytes, f1_h >> 1, f1_stride, 0x178U, false);
		dip_cq_add(descs, &ndesc, 0x05060U, 11U, vreg_iova + voff * 4ULL);
		voff += 16U;
	}
	if (en_f2) {
		u32 f2_xbytes = out_f2_10b ? ((f2_w * 5U) / 4U) : f2_w;

		traw_fill_drzh2n21(&vreg[voff], f1_w, f1_h, f2_w, f2_h, true);
		dip_cq_add(descs, &ndesc, 0x0b2c0U, 21U, vreg_iova + voff * 4ULL);
		voff += 24U;

		traw_fill_drzh2n21(&vreg[voff], f1_w, f1_h, f2_w, f2_h, false);
		dip_cq_add(descs, &ndesc, 0x0b340U, 21U, vreg_iova + voff * 4ULL);
		voff += 24U;

		traw_fill_dma12(&vreg[voff], f2_xbytes, f2_h, f2_stride, 0x178U, false);
		dip_cq_add(descs, &ndesc, 0x050b0U, 11U, vreg_iova + voff * 4ULL);
		voff += 16U;

		traw_fill_dma12(&vreg[voff], f2_xbytes, f2_h >> 1, f2_stride, 0xc0U, false);
		dip_cq_add(descs, &ndesc, 0x05100U, 11U, vreg_iova + voff * 4ULL);
		voff += 16U;
	}
	if (en_f3) {
		u32 f3_xbytes = out_10b ? ((f3_w * 5U) / 4U) : f3_w;

		traw_fill_drzh2n21(&vreg[voff], f2_w, f2_h, f3_w, f3_h, true);
		dip_cq_add(descs, &ndesc, 0x0b3c0U, 21U, vreg_iova + voff * 4ULL);
		voff += 24U;

		traw_fill_drzh2n21(&vreg[voff], f2_w, f2_h, f3_w, f3_h, false);
		dip_cq_add(descs, &ndesc, 0x0b440U, 21U, vreg_iova + voff * 4ULL);
		voff += 24U;

		traw_fill_dma12(&vreg[voff], f3_xbytes, f3_h, f3_stride, 0x178U, false);
		dip_cq_add(descs, &ndesc, 0x05150U, 11U, vreg_iova + voff * 4ULL);
		voff += 16U;

		traw_fill_dma12(&vreg[voff], f3_xbytes, f3_h >> 1, f3_stride, 0xc0U, false);
		dip_cq_add(descs, &ndesc, 0x051a0U, 11U, vreg_iova + voff * 4ULL);
		voff += 16U;
	}
	if (en_mel0) {
		u32 me_hs = (u32)div_u64(((u64)me_w << 20) + (in_w >> 1), in_w);
		u32 me_vs = (u32)div_u64(((u64)me_h << 20) + (in_h >> 1), in_h);

		/* RZH1N2T_T1 (0x0d380, 9 regs) */
		memset(&vreg[voff], 0, 9 * sizeof(u32));
		vreg[voff + 0] = 0x13U;
		vreg[voff + 1] = (in_h << 16) | in_w;
		vreg[voff + 2] = (me_h << 16) | me_w;
		vreg[voff + 3] = me_hs & 0x1fffffU;
		vreg[voff + 4] = me_vs & 0x1fffffU;
		dip_cq_add(descs, &ndesc, 0x0d380U, 9U, vreg_iova + voff * 4ULL);
		voff += 12U;

		traw_fill_dma12(&vreg[voff], me_w, me_h, me_stride, 0x40U, false);
		dip_cq_add(descs, &ndesc, 0x056f0U, 11U, vreg_iova + voff * 4ULL);
		voff += 16U;

		if (en_tcy) {
			/* TCY_T5 (0x0d3c0, 39 regs): dynamic ME_L0 contrast curve */
			if (!cam->tcy_t5_valid)
				n1x_traw_init_me_tcy(cam);
			memcpy(&vreg[voff], cam->tcy_t5_regs, sizeof(cam->tcy_t5_regs));
			dip_cq_add(descs, &ndesc, 0x0d3c0U, 39U, vreg_iova + voff * 4ULL);
			voff += 40U;
		}
	}

	/* 6. TNCS_T1 (C02_T1 -> C24_T1 -> C2G_T1 -> IGGM_T1 -> TNCS_T1) */
	if (en_tncs) {
		u32 *tncs;
		/* Q20 step = ((out << 20) + (in / 2)) / in */
		u32 gtms_hs = (u32)div_u64(((u64)gtms_w << 20) + (in_w >> 1), in_w);
		u32 gtms_vs = (u32)div_u64(((u64)gtms_h << 20) + (in_h >> 1), in_h);
		u32 slm_hs  = (u32)div_u64(((u64)slm_w  << 20) + (in_w >> 1), in_w);
		u32 slm_vs  = (u32)div_u64(((u64)slm_h  << 20) + (in_h >> 1), in_h);
		u32 bces_hs = (u32)div_u64(((u64)bces_w << 20) + (in_w >> 1), in_w);
		u32 bces_vs = (u32)div_u64(((u64)bces_h << 20) + (in_h >> 1), in_h);
		u32 bces_area = bces_bw * bces_bh;

		/* C02_T1 (0x08440, 5 regs) */
		vreg[voff + 0] = 0U;
		vreg[voff + 1] = 0xfU;
		vreg[voff + 2] = (in_w - 1U) << 16;
		vreg[voff + 3] = (in_h - 1U) << 16;
		vreg[voff + 4] = (in_w << 16) | in_h;
		dip_cq_add(descs, &ndesc, 0x08440U, 5U, vreg_iova + voff * 4ULL);
		voff += 8U;

		/* C24_T1 (0x08480, 1 reg) */
		vreg[voff] = 0xfU;
		dip_cq_add(descs, &ndesc, 0x08480U, 1U, vreg_iova + voff * 4ULL);
		voff += 2U;

		/* C2G_T1 (0x09180, 6 regs: exact BT.601 full-range YUV->RGB) */
		memcpy(&vreg[voff], n1x_ov08x40_tnc_y2r_r2y, 6 * sizeof(u32));
		dip_cq_add(descs, &ndesc, 0x09180U, 6U, vreg_iova + voff * 4ULL);
		voff += 8U;

		/* IGGM_T1 (0x091c0..0x095bc: 256-entry 12-bit inverse-gamma LUT + 0x095c0 = 0x01fffffeU) */
		if (cam->iggm_valid) {
			memcpy(&vreg[voff], cam->iggm_lut, 256U * sizeof(u32));
			dip_cq_add(descs, &ndesc, 0x091c0U, 256U, vreg_iova + voff * 4ULL);
			voff += 256U;
			vreg[voff] = 0x01fffffeU; /* IGGM_LNR=0, END_VAR=4095, EXTREME_END_VAR=4095 */
			dip_cq_add(descs, &ndesc, 0x095c0U, 1U, vreg_iova + voff * 4ULL);
			voff += 2U;
		} else {
			vreg[voff] = 0x1U;
			dip_cq_add(descs, &ndesc, 0x095c0U, 1U, vreg_iova + voff * 4ULL);
			voff += 2U;
		}

		/* TNCS_T1 (0x0a940..0x0ab00, 112 regs — 112 regs) */
		tncs = &vreg[voff];
		memset(tncs, 0, 112 * sizeof(u32));
		tncs[0x000 / 4] = (gtms_w << 21) | (gtms_h << 10);
		tncs[0x004 / 4] = (slm_w << 21) | (slm_h << 10);
		tncs[0x008 / 4] = (bces_w << 18) | (bces_h << 4);
		/* GTMS DRZS1N (+0x090..+0x0ac) */
		tncs[0x090 / 4] = (in_w << 16) | in_h;
		tncs[0x094 / 4] = 0x23U;
		tncs[0x098 / 4] = gtms_hs & 0x7fffffU;
		tncs[0x09c / 4] = gtms_vs & 0x7fffffU;
		/* SLM DRZS1N (+0x0b0..+0x0cc) */
		tncs[0x0b0 / 4] = (in_w << 16) | in_h;
		tncs[0x0b4 / 4] = 0x23U;
		tncs[0x0b8 / 4] = slm_hs & 0x7fffffU;
		tncs[0x0bc / 4] = slm_vs & 0x7fffffU;
		/* BCES DRZS1N (+0x0d0..+0x0ec) */
		tncs[0x0d0 / 4] = (in_w << 16) | in_h;
		tncs[0x0d4 / 4] = 0x23U;
		tncs[0x0d8 / 4] = bces_hs & 0x7fffffU;
		tncs[0x0dc / 4] = bces_vs & 0x7fffffU;
		/* BCES block grid (+0x0f0..+0x120) */
		tncs[0x0f0 / 4] = (bces_bx << 28) | (bces_by << 24);
		tncs[0x0f4 / 4] = (bces_bw << 18) | (bces_bh << 4);
		tncs[0x0f8 / 4] = ((bces_bw * bces_bw) & 0x0fffffffU) << 4;
		tncs[0x0fc / 4] = (12U << 27) | (12U << 23);
		tncs[0x100 / 4] = (bces_bw << 18) | (bces_bh << 4);
		tncs[0x104 / 4] = (bces_area & 0x0fffffffU) << 4;
		tncs[0x108 / 4] = (bces_area & 0x0fffffffU) << 4;
		tncs[0x10c / 4] = (bces_area & 0x0fffffffU) << 4;
		tncs[0x110 / 4] = (bces_area & 0x0fffffffU) << 4;
		tncs[0x114 / 4] = (bces_area & 0x3fffffffU) << 2;
		tncs[0x118 / 4] = (bces_area & 0x3fffffffU) << 2;
		tncs[0x11c / 4] = (bces_area & 0x3fffffffU) << 2;
		tncs[0x120 / 4] = (bces_area & 0x3fffffffU) << 2;
		/* TNCS_CTRL + tile active windows (+0x124..+0x13c) */
		tncs[0x124 / 4] = BIT(31) | BIT(30) | BIT(29); /* GTMS + SLM + BCES */
		tncs[0x128 / 4] = 0U;
		tncs[0x12c / 4] = ((gtms_w - 1U) << 21) | ((gtms_h - 1U) << 10);
		tncs[0x130 / 4] = 0U;
		tncs[0x134 / 4] = ((bces_w - 1U) << 18) | ((bces_h - 1U) << 4);
		tncs[0x138 / 4] = ((bces_bx - 1U) << 24) | ((bces_by - 1U) << 16) | 0xff00U;
		tncs[0x13c / 4] = 0U;
		/* BCES block L/T size & normalize areas (+0x158..+0x180) */
		tncs[0x158 / 4] = (bces_bw << 18) | (bces_bh << 4);
		tncs[0x15c / 4] = (bces_area & 0x0fffffffU) << 4;
		tncs[0x160 / 4] = (bces_area & 0x0fffffffU) << 4;
		tncs[0x164 / 4] = (bces_area & 0x0fffffffU) << 4;
		tncs[0x168 / 4] = (bces_area & 0x0fffffffU) << 4;
		tncs[0x16c / 4] = (bces_area & 0x3fffffffU) << 2;
		tncs[0x170 / 4] = (bces_area & 0x3fffffffU) << 2;
		tncs[0x174 / 4] = (bces_area & 0x3fffffffU) << 2;
		tncs[0x178 / 4] = ((bces_area * 3U) & 0x3fffffffU) << 2;
		tncs[0x17c / 4] = ((bces_area * 3U) & 0x3fffffffU) << 2;
		tncs[0x180 / 4] = ((bces_area * 3U) & 0x3fffffffU) << 2;
		dip_cq_add(descs, &ndesc, 0x0a940U, 112U, vreg_iova + voff * 4ULL);
		voff += 116U;

		/* TNCSO_T1 (0x05240), TNCSBO_T1 (0x05290), TNCSHO_T1 (0x052e0) */
		traw_fill_dma12(&vreg[voff], slm_w * 2U, slm_h, slm_w * 2U, 0x60U, false);
		dip_cq_add(descs, &ndesc, 0x05240U, 11U, vreg_iova + voff * 4ULL);
		voff += 16U;

		traw_fill_dma12(&vreg[voff], bces_bx * 40U, bces_by, bces_bx * 40U, 0x40U, false);
		dip_cq_add(descs, &ndesc, 0x05290U, 11U, vreg_iova + voff * 4ULL);
		voff += 16U;

		traw_fill_dma12(&vreg[voff], 516U, 1U, 516U, 0x70U, false);
		dip_cq_add(descs, &ndesc, 0x052e0U, 11U, vreg_iova + voff * 4ULL);
		voff += 16U;
	}

	/* CQ END descriptor */
	descs[ndesc].cmd = 0x1c000000U;
	descs[ndesc].iova_lo = 0U;
	descs[ndesc].iova_hi = 0U;
	ndesc++;
	desc_bytes = ndesc * sizeof(struct dip_cq_desc);

	/* GCE0 sequence: CG_CLR (once) -> DMA BaseAddrs -> CQ THR0 -> INT_EN (once) [-> START -> WFE] */
	if (!b->cg_inited) {
		for (i = 0; i < ARRAY_SIZE(traw_cg_addrs); i++)
			gce_emit_write(cmds, &b->ncmds, &b->last_hi, traw_cg_addrs[i], 0xffffffffU);
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, 0x34780060U, 1U);
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, 0x34000050U, 1U);
		b->cg_inited = true;
	}

	/* Input DMA base addresses (skipped on OMC_TNR -> TRAW Direct Link) */
	if (!omc_dl) {
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x4200U, lower_32_bits(in_y_iova));
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x4204U, upper_32_bits(in_y_iova));
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x4208U, 0U);
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x4270U, lower_32_bits(in_uv_iova));
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x4274U, upper_32_bits(in_uv_iova));
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x4278U, 0U);
	}

	if (en_f1) {
		u32 f1_y_sz = f1_stride * f1_h;
		u64 f1_y  = f1_base_iova + f1_xoff;
		u64 f1_uv = f1_base_iova + f1_y_sz + f1_xoff;
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x5000U, lower_32_bits(f1_y));
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x5004U, upper_32_bits(f1_y));
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x5008U, 0U);
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x5050U, lower_32_bits(f1_uv));
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x5054U, upper_32_bits(f1_uv));
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x5058U, 0U);
	}
	if (en_f2) {
		u32 f2_y_sz = f2_stride * f2_h;
		u64 f2_y  = f2_base_iova + f2_xoff;
		u64 f2_uv = f2_base_iova + f2_y_sz + f2_xoff;
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x50a0U, lower_32_bits(f2_y));
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x50a4U, upper_32_bits(f2_y));
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x50a8U, 0U);
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x50f0U, lower_32_bits(f2_uv));
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x50f4U, upper_32_bits(f2_uv));
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x50f8U, 0U);
	}
	if (en_f3) {
		u64 f3_base = b->f3_override_iova ? b->f3_override_iova : IMGSYS_PYR_F3_IOVA;
		u32 f3_y_sz = f3_stride * f3_h;
		u64 f3_y  = f3_base + f3_xoff;
		u64 f3_uv = f3_base + f3_y_sz + f3_xoff;
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x5140U, lower_32_bits(f3_y));
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x5144U, upper_32_bits(f3_y));
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x5148U, 0U);
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x5190U, lower_32_bits(f3_uv));
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x5194U, upper_32_bits(f3_uv));
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x5198U, 0U);
	}
	if (en_mel0) {
		u64 me_dst = me_base_iova + me_xoff;
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x56e0U, lower_32_bits(me_dst));
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x56e4U, upper_32_bits(me_dst));
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x56e8U, 0U);
	}
	if (en_tncs) {
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x5230U, lower_32_bits(tncso_iova));
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x5234U, upper_32_bits(tncso_iova));
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x5238U, 0U);
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x5280U, lower_32_bits(tncsbo_iova));
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x5284U, upper_32_bits(tncsbo_iova));
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x5288U, 0U);
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x52d0U, lower_32_bits(tncsho_iova));
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x52d4U, upper_32_bits(tncsho_iova));
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x52d8U, 0U);
	}

	/* TRAW/LTRAW CQ THR0 + Interrupt Enables (once per engine) */
	gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x0408U, 0x11U);
	gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x040cU, lower_32_bits(cq_iova));
	gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x0410U, upper_32_bits(cq_iova));
	gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x0414U, desc_bytes);
	if (use_ltraw ? !b->ltraw_int_inited : !b->traw_int_inited) {
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x00bcU, 0x0007ffffU);
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x00c8U, 0x07ffffffU);
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x00d4U, 0x0000000fU);
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x00e0U, 0xfc0001ffU);
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x0138U, 0xf807ffffU);
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x0144U, 0x0007ffffU);
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x0150U, 0x0007ffffU);
		if (use_ltraw)
			b->ltraw_int_inited = true;
		else
			b->traw_int_inited = true;
	}
	if (!b->defer_start) {
		gce_emit_clear_ev(cmds, &b->ncmds, hw_ev);
		gce_emit_write(cmds, &b->ncmds, &b->last_hi, hw_base + 0x0000U, 0x1U);
		gce_emit_wfe(cmds, &b->ncmds, hw_ev);
	}
	b->slot++;
}

static int n1x_me_append_cmds(struct n1x_cam_dev *cam, u32 curr_slot,
			      u64 *ext_cmds, u32 *ext_ncmds, u32 *ext_last_hi);

static int n1x_traw_run_frame_ex(struct n1x_cam_dev *cam,
				 u64 in_iova, u32 w, u32 h, u32 me_slot,
				 bool chain_me_async, u32 *async_ncmds)
{
	u32 mask = READ_ONCE(traw_mask);
	bool en_f1   = !!(mask & BIT(0));
	bool en_f2   = !!(mask & BIT(1)) && en_f1;
	bool en_f3   = !!(mask & BIT(2)) && en_f2;
	bool en_mel0 = !!(mask & BIT(3));
	bool en_tncs = !!(mask & BIT(4));
	bool ds4_mode = n1x_mcnr_is_ds4(w, h);
	u32 ds_div = ds4_mode ? 4U : 2U;
	u32 f1_w = n1x_mcnr_div_even(w, ds_div),    f1_h = n1x_mcnr_div_even(h, ds_div);
	u32 f2_w = n1x_mcnr_div_even(f1_w, ds_div), f2_h = n1x_mcnr_div_even(f1_h, ds_div);
	u32 f3_w = n1x_mcnr_div_even(f2_w, ds_div), f3_h = n1x_mcnr_div_even(f2_h, ds_div);
	u32 f4_w = ds4_mode ? 0U : n1x_mcnr_div_even(f3_w, 2U);
	u32 f4_h = ds4_mode ? 0U : n1x_mcnr_div_even(f3_h, 2U);
	u32 f5_w = ds4_mode ? 0U : n1x_mcnr_div_even(f4_w, 2U);
	u32 f5_h = ds4_mode ? 0U : n1x_mcnr_div_even(f4_h, 2U);
	u32 f6_w = ds4_mode ? 0U : n1x_mcnr_div_even(f5_w, 2U);
	u32 f6_h = ds4_mode ? 0U : n1x_mcnr_div_even(f5_h, 2U);
	bool in_10b = cam->p1_10b;
	/* 10-bit U02A pyramid (0x23) across ALL resolutions (incl. 2592x1944 & 1600x1200) */
	bool pyr_10b = in_10b && ((w & 15U) == 0U) &&
		       ((f1_w & 3U) == 0U) && ((f2_w & 3U) == 0U) && ((f3_w & 3U) == 0U);
	bool f4_10b  = pyr_10b && ((f4_w & 3U) == 0U);
	bool f5_10b  = f4_10b  && ((f5_w & 3U) == 0U);
	bool f6_10b  = f5_10b  && ((f6_w & 3U) == 0U);
	bool want_f4 = !ds4_mode && en_f3 && cam->mcnr_mapped && (f4_w >= 40U) && (f4_h >= 24U);
	bool want_f5 = want_f4 && (f5_w >= 40U) && (f5_h >= 24U);
	bool want_f6 = want_f5 && (f6_w >= 20U) && (f6_h >= 12U);
	u32 f1_st = pyr_10b ? ALIGN((f1_w * 5U) / 4U, 16U) : ALIGN(f1_w, 16U);
	u32 f2_st = pyr_10b ? ALIGN((f2_w * 5U) / 4U, 16U) : ALIGN(f2_w, 16U);
	u32 f3_st = pyr_10b ? ALIGN((f3_w * 5U) / 4U, 16U) : ALIGN(f3_w, 16U);
	u32 f4_st = f4_10b  ? ALIGN((f4_w * 5U) / 4U, 16U) : ALIGN(f4_w, 16U);
	u32 f5_st = f5_10b  ? ALIGN((f5_w * 5U) / 4U, 16U) : ALIGN(f5_w, 16U);
	u32 f6_st = f6_10b  ? ALIGN((f6_w * 5U) / 4U, 16U) : ALIGN(f6_w, 16U);
	u32 me_w = clamp_t(u32, (w >= 1920U) ? 576U : (w >> 1), 192U, 576U) & ~63U;
	u32 me_h = clamp_t(u32, (me_w * h) / w, 96U, 384U) & ~15U; /* 16px-aligned for HWMM 16x16 FMB grid */
	u32 me_l1_w = me_w >> 2;
	u32 me_l1_h = me_h >> 2;
	u64 me_l0_iova = (me_slot & 1U) ? IMGSYS_ME_L0_1_IOVA : IMGSYS_ME_L0_0_IOVA;
	u64 me_l1_iova = (me_slot & 1U) ? IMGSYS_ME_L1_1_IOVA : IMGSYS_ME_L1_0_IOVA;
	u64 pyr_f4_iova = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_PYR_F4;
	u64 pyr_f5_iova = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_PYR_F5;
	u64 pyr_f6_iova = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_PYR_F6;
	u32 in_stride = in_10b ? ALIGN((w * 5U) / 4U, 16U) : w;
	u32 y_sz = in_stride * h;
	struct n1x_traw_batch batch;
	bool f4_done = false;
	bool f5_done = false;
	bool f6_done = false;
	ktime_t t0;
	int ret = 0;

	if (!cam->traw_mapped || !cam->traw_cq_cpu || !cam->gce_cmd_cpu || !cam->gce_domain)
		return -ENODEV;
	if (!mask || w < 320U || h < 240U)
		return 0;

	t0 = ktime_get();
	n1x_traw_batch_init(cam, &batch);
	if (w <= 800U) {
		/* MT8991 TRAW single-pass line buffer limit is 832px: <=800px runs in 1 clean pass */
		u32 p1_mask = mask | (en_mel0 ? (BIT(0) | BIT(1) | BIT(5)) : 0U);

		n1x_traw_append_pass(cam, &batch, in_iova, in_iova + y_sz, w, h, in_stride,
				     in_10b, pyr_10b, pyr_10b, p1_mask, me_l0_iova,
				     IMGSYS_PYR_F1_IOVA, 0U, f1_st, f1_w, f1_h,
				     IMGSYS_PYR_F2_IOVA, 0U, f2_st, f2_w, f2_h,
				     0U, f3_st, f3_w, f3_h,
				     0U, me_w, me_w, me_h);
		if (want_f4) {
			n1x_traw_append_pass(cam, &batch, IMGSYS_PYR_F3_IOVA,
					     IMGSYS_PYR_F3_IOVA + (u64)f3_st * f3_h,
					     f3_w, f3_h, f3_st, pyr_10b, f4_10b, false,
					     BIT(0), me_l0_iova,
					     pyr_f4_iova, 0U, f4_st, f4_w, f4_h,
					     IMGSYS_PYR_F2_IOVA, 0U, f2_st, f2_w, f2_h,
					     0U, f3_st, f3_w, f3_h,
					     0U, me_w, me_w, me_h);
			f4_done = true;
		}
		if (en_mel0 && me_l1_w >= 32U && me_l1_h >= 24U) {
			/* Hardware ME_L0 -> ME_L1 (exact 1/4x Y8) via RZH1N2TO_T1 in same GCE batch — 0% CPU! */
			n1x_traw_append_pass(cam, &batch, me_l0_iova, me_l0_iova,
					     me_w, me_h, me_w, false, false, false,
					     BIT(3), me_l1_iova,
					     IMGSYS_PYR_F1_IOVA, 0U, f1_st, f1_w, f1_h,
					     IMGSYS_PYR_F2_IOVA, 0U, f2_st, f2_w, f2_h,
					     0U, f3_st, f3_w, f3_h,
					     0U, me_l1_w, me_l1_w, me_l1_h);
		}
		ret = chain_me_async ? 0 : n1x_traw_batch_flush(cam, &batch);
	} else if (ds4_mode) {
		/*
		 * 4K (>=8MP) MCNR DS4 Layer 5 pyramid:
		 * F0 (3840x2400/2160) --8x512 stripes (4 dual TRAW+LTRAW pairs)--> F1 (960x600/540, 10b U02A)
		 * F1 (960) --2 stripes 512+448 (1/4x)--> F2 (240x150/136, 10b U02A)
		 * F2 (240 <= 800) --1 pass (1/4x)--> F3 (60x38/34, 10b U02A) + TNCS_T1
		 * F1 (960) --2 stripes 320+640--> ME_L0 (576x352/320) -> ME_L1 (144x88/80)
		 */
		bool use_512 = (((w & 511U) == 0U || (w & 511U) >= 256U) &&
				DIV_ROUND_UP(w, 512U) <= 8U);
		u32 base_sw = use_512 ? 512U : 768U;
		u32 nstripes = DIV_ROUND_UP(w, base_sw);
		u32 sx = 0U, s;
		bool need_f2 = en_f2 || en_f3 || en_tncs;
		bool need_f3 = en_f3;

		bool use_dual = READ_ONCE(ltraw_en);

		if (en_f1 || need_f2 || en_mel0) {
			for (s = 0; s < nstripes; ) {
				bool pair = use_dual && (s + 1U < nstripes);
				u32 sw = (s == nstripes - 1U) ? (w - sx) : base_sw;
				u32 f1_sw = (s == nstripes - 1U) ? (f1_w - (sx >> 2)) : (sw >> 2);
				u32 sx_b = in_10b ? ((sx * 5U) / 4U) : sx;
				u32 f1_x = pyr_10b ? (((sx >> 2) * 5U) / 4U) : (sx >> 2);

				batch.defer_start = pair;
				n1x_traw_append_pass(cam, &batch, in_iova + sx_b,
						     in_iova + y_sz + sx_b,
						     sw, h, in_stride, in_10b, pyr_10b, false,
						     BIT(0), me_l0_iova,
						     IMGSYS_PYR_F1_IOVA, f1_x, f1_st, f1_sw, f1_h,
						     IMGSYS_PYR_F2_IOVA, 0U, f2_st, f2_w, f2_h,
						     0U, f3_st, f3_w, f3_h,
						     0U, me_w, me_w, me_h);
				sx += sw;
				s++;
				if (pair) {
					u32 sw2 = (s == nstripes - 1U) ? (w - sx) : base_sw;
					u32 f1_sw2 = (s == nstripes - 1U) ? (f1_w - (sx >> 2)) : (sw2 >> 2);
					u32 sx_b2 = in_10b ? ((sx * 5U) / 4U) : sx;
					u32 f1_x2 = pyr_10b ? (((sx >> 2) * 5U) / 4U) : (sx >> 2);

					n1x_traw_append_pass(cam, &batch, in_iova + sx_b2,
							     in_iova + y_sz + sx_b2,
							     sw2, h, in_stride, in_10b, pyr_10b, false,
							     BIT(0) | TRAW_MASK_LTRAW, me_l0_iova,
							     IMGSYS_PYR_F1_IOVA, f1_x2, f1_st, f1_sw2, f1_h,
							     IMGSYS_PYR_F2_IOVA, 0U, f2_st, f2_w, f2_h,
							     0U, f3_st, f3_w, f3_h,
							     0U, me_w, me_w, me_h);
					n1x_traw_emit_dual_start_wfe(&batch);
					batch.defer_start = false;
					sx += sw2;
					s++;
				}
			}
		}
		if (need_f2) {
			u64 f1_ysz = (u64)f1_st * f1_h;
			u32 f1_s0 = 512U; /* 512->128 (*5/4=160B, 16B-aligned!) + 448->112 */
			u32 f1_s0_b = pyr_10b ? ((f1_s0 * 5U) / 4U) : f1_s0;
			u32 f2_x1_b = pyr_10b ? (((f1_s0 >> 2) * 5U) / 4U) : (f1_s0 >> 2);

			batch.defer_start = use_dual;
			n1x_traw_append_pass(cam, &batch, IMGSYS_PYR_F1_IOVA,
					     IMGSYS_PYR_F1_IOVA + f1_ysz,
					     f1_s0, f1_h, f1_st, pyr_10b, pyr_10b, false,
					     BIT(0), me_l0_iova,
					     IMGSYS_PYR_F2_IOVA, 0U, f2_st, f1_s0 >> 2, f2_h,
					     IMGSYS_PYR_F2_IOVA, 0U, f2_st, f2_w, f2_h,
					     0U, f3_st, f3_w, f3_h,
					     0U, me_w, me_w, me_h);
			n1x_traw_append_pass(cam, &batch, IMGSYS_PYR_F1_IOVA + f1_s0_b,
					     IMGSYS_PYR_F1_IOVA + f1_ysz + f1_s0_b,
					     f1_w - f1_s0, f1_h, f1_st, pyr_10b, pyr_10b, false,
					     BIT(0) | (use_dual ? TRAW_MASK_LTRAW : 0U), me_l0_iova,
					     IMGSYS_PYR_F2_IOVA, f2_x1_b, f2_st, f2_w - (f1_s0 >> 2), f2_h,
					     IMGSYS_PYR_F2_IOVA, 0U, f2_st, f2_w, f2_h,
					     0U, f3_st, f3_w, f3_h,
					     0U, me_w, me_w, me_h);
			if (use_dual) {
				n1x_traw_emit_dual_start_wfe(&batch);
				batch.defer_start = false;
			}
		}
		if (need_f3 || en_tncs) {
			u32 sm = (need_f3 ? BIT(0) : 0U) | (en_tncs ? BIT(4) : 0U);

			n1x_traw_append_pass(cam, &batch, IMGSYS_PYR_F2_IOVA,
					     IMGSYS_PYR_F2_IOVA + (u64)f2_st * f2_h,
					     f2_w, f2_h, f2_st, pyr_10b, pyr_10b, false,
					     sm, me_l0_iova,
					     IMGSYS_PYR_F3_IOVA, 0U, f3_st, f3_w, f3_h,
					     IMGSYS_PYR_F2_IOVA, 0U, f2_st, f2_w, f2_h,
					     0U, f3_st, f3_w, f3_h,
					     0U, me_w, me_w, me_h);
		}
		if (en_mel0) {
			u64 f1_ysz = (u64)f1_st * f1_h;
			u32 hw_in = (pyr_10b && f1_w == 960U) ? 320U : ((f1_w >> 1) & ~15U);
			u32 hw_me = (pyr_10b && f1_w == 960U) ? (me_w / 3U) : (me_w >> 1);
			u32 hw_in_b = pyr_10b ? ((hw_in * 5U) / 4U) : hw_in;

			n1x_traw_append_pass(cam, &batch, IMGSYS_PYR_F1_IOVA,
					     IMGSYS_PYR_F1_IOVA + f1_ysz,
					     hw_in, f1_h, f1_st, pyr_10b, false, false,
					     BIT(3) | BIT(5), me_l0_iova,
					     IMGSYS_PYR_F1_IOVA, 0U, f1_st, f1_w, f1_h,
					     IMGSYS_PYR_F2_IOVA, 0U, f2_st, f2_w, f2_h,
					     0U, f3_st, f3_w, f3_h,
					     0U, me_w, hw_me, me_h);
			n1x_traw_append_pass(cam, &batch, IMGSYS_PYR_F1_IOVA + hw_in_b,
					     IMGSYS_PYR_F1_IOVA + f1_ysz + hw_in_b,
					     f1_w - hw_in, f1_h, f1_st, pyr_10b, false, false,
					     BIT(3) | BIT(5), me_l0_iova,
					     IMGSYS_PYR_F1_IOVA, 0U, f1_st, f1_w, f1_h,
					     IMGSYS_PYR_F2_IOVA, 0U, f2_st, f2_w, f2_h,
					     0U, f3_st, f3_w, f3_h,
					     hw_me, me_w, me_w - hw_me, me_h);
			if (me_l1_w >= 32U && me_l1_h >= 24U) {
				n1x_traw_append_pass(cam, &batch, me_l0_iova, me_l0_iova,
						     me_w, me_h, me_w, false, false, false,
						     BIT(3), me_l1_iova,
						     IMGSYS_PYR_F1_IOVA, 0U, f1_st, f1_w, f1_h,
						     IMGSYS_PYR_F2_IOVA, 0U, f2_st, f2_w, f2_h,
						     0U, f3_st, f3_w, f3_h,
						     0U, me_l1_w, me_l1_w, me_l1_h);
			}
		}
		ret = chain_me_async ? 0 : n1x_traw_batch_flush(cam, &batch);
	} else {
		/*
		 * non-4K (<8MP) MCNR DS2 Layer 7 pyramid (F0..F5):
		 * MT8991 TRAW HW line buffer is 832px: batch all <=800px stripes
		 * + HW F2->F3/F4 + F4->F5 + ME_L0 + ME_L1 + TNCS into ONE GCE0 submission.
		 */
		u32 pyr_mask = mask & 0x03U; /* F1 + F2 on striped F0 pass; F3/F4/F5/ME_L1 generated from F2..F4 */
		u32 nstripes, base_sw;
		bool inline_mel0;
		u32 sx = 0U, s;
		bool mel0_done = false, mel1_done = false, tncs_done = false;
		bool need_f3 = en_f3 || (en_tncs && f2_w > 800U) || (en_mel0 && f2_w > 800U);

		if (pyr_10b) {
			if (w <= 1280U) {
				nstripes = 2U;
				base_sw = 512U; /* 512 + 768 (both <=800, 16B-aligned on F0/F1/F2) */
			} else if (w <= 1792U) {
				nstripes = 3U;
				base_sw = 512U; /* 1600: 512+512+576 (avoids 64px sliver whose F2=16px hangs TRAW) */
			} else {
				nstripes = DIV_ROUND_UP(w, 768U);
				base_sw = 768U; /* 1920: 768+768+384; 2592: 3x768+288 */
			}
		} else {
			nstripes = DIV_ROUND_UP(w, 800U);
			base_sw = (w / nstripes) & (in_10b ? ~63U : ~15U);
		}
		inline_mel0 = en_mel0 && (w <= 1920U) &&
			      (w == base_sw * nstripes) &&
			      ((me_w % nstripes) == 0U) &&
			      (((me_w / nstripes) & 15U) == 0U);

		if ((en_mel0 || en_tncs || need_f3) && !(pyr_mask & BIT(0)))
			pyr_mask |= BIT(0);
		if (need_f3 || (en_tncs && f1_w > 800U) ||
		    (en_mel0 && (!inline_mel0 || f2_w <= 800U)))
			pyr_mask |= BIT(0) | BIT(1);

		if (pyr_mask) {
			u32 sm = pyr_mask | (inline_mel0 ? (BIT(3) | BIT(5)) : 0U);
			u32 me_sw = inline_mel0 ? (me_w / nstripes) : me_w;
			bool can_dual = !inline_mel0 && READ_ONCE(ltraw_en);

			for (s = 0; s < nstripes; ) {
				bool pair = can_dual && (s + 1U < nstripes);
				u32 sw = (s == nstripes - 1U) ? (w - sx) : base_sw;
				u32 f1_sw = (s == nstripes - 1U) ? (f1_w - (sx >> 1)) : (sw >> 1);
				u32 f2_sw = (s == nstripes - 1U) ? (f2_w - (sx >> 2)) : (sw >> 2);
				u32 sx_b = in_10b ? ((sx * 5U) / 4U) : sx;
				u32 f1_x = pyr_10b ? (((sx >> 1) * 5U) / 4U) : (sx >> 1);
				u32 f2_x = pyr_10b ? (((sx >> 2) * 5U) / 4U) : (sx >> 2);

				batch.defer_start = pair;
				n1x_traw_append_pass(cam, &batch, in_iova + sx_b,
						     in_iova + y_sz + sx_b,
						     sw, h, in_stride, in_10b, pyr_10b, pyr_10b,
						     sm, me_l0_iova,
						     IMGSYS_PYR_F1_IOVA, f1_x, f1_st, f1_sw, f1_h,
						     IMGSYS_PYR_F2_IOVA, f2_x, f2_st, f2_sw, f2_h,
						     0U, f3_st, f3_w, f3_h,
						     inline_mel0 ? (s * me_sw) : 0U,
						     me_w, me_sw, me_h);
				sx += sw;
				s++;
				if (pair) {
					u32 sw2 = (s == nstripes - 1U) ? (w - sx) : base_sw;
					u32 f1_sw2 = (s == nstripes - 1U) ? (f1_w - (sx >> 1)) : (sw2 >> 1);
					u32 f2_sw2 = (s == nstripes - 1U) ? (f2_w - (sx >> 2)) : (sw2 >> 2);
					u32 sx_b2 = in_10b ? ((sx * 5U) / 4U) : sx;
					u32 f1_x2 = pyr_10b ? (((sx >> 1) * 5U) / 4U) : (sx >> 1);
					u32 f2_x2 = pyr_10b ? (((sx >> 2) * 5U) / 4U) : (sx >> 2);

					n1x_traw_append_pass(cam, &batch, in_iova + sx_b2,
							     in_iova + y_sz + sx_b2,
							     sw2, h, in_stride, in_10b, pyr_10b, pyr_10b,
							     sm | TRAW_MASK_LTRAW, me_l0_iova,
							     IMGSYS_PYR_F1_IOVA, f1_x2, f1_st, f1_sw2, f1_h,
							     IMGSYS_PYR_F2_IOVA, f2_x2, f2_st, f2_sw2, f2_h,
							     0U, f3_st, f3_w, f3_h,
							     0U, me_w, me_sw, me_h);
					n1x_traw_emit_dual_start_wfe(&batch);
					batch.defer_start = false;
					sx += sw2;
					s++;
				}
			}
			if (inline_mel0)
				mel0_done = true;
		}
		if (need_f3 && f2_w >= 160U && f2_h >= 96U) {
			u64 f2_ysz = (u64)f2_st * f2_h;

			if (f2_w <= 800U) {
				/* 720p/1200p/1600p/2592p: 1 single HW pass generates F3 + F4 + TNCS together! */
				u32 sm = BIT(0) |
					 (want_f4 ? BIT(1) : 0U) |
					 (en_tncs ? BIT(4) : 0U);

				n1x_traw_append_pass(cam, &batch, IMGSYS_PYR_F2_IOVA,
						     IMGSYS_PYR_F2_IOVA + f2_ysz,
						     f2_w, f2_h, f2_st, pyr_10b, pyr_10b, f4_10b,
						     sm, me_l0_iova,
						     IMGSYS_PYR_F3_IOVA, 0U, f3_st, f3_w, f3_h,
						     pyr_f4_iova, 0U, f4_st, f4_w, f4_h,
						     0U, f3_st, f3_w, f3_h,
						     0U, me_w, me_w, me_h);
				if (want_f4)
					f4_done = true;
				if (en_tncs)
					tncs_done = true;
			} else {
				u32 f2_s0 = 512U;
				u32 f2_s0_b = pyr_10b ? ((f2_s0 * 5U) / 4U) : f2_s0;
				u32 f3_x1_b = pyr_10b ? (((f2_s0 >> 1) * 5U) / 4U) : (f2_s0 >> 1);

				n1x_traw_append_pass(cam, &batch, IMGSYS_PYR_F2_IOVA,
						     IMGSYS_PYR_F2_IOVA + f2_ysz,
						     f2_s0, f2_h, f2_st, pyr_10b, pyr_10b, pyr_10b,
						     BIT(0), me_l0_iova,
						     IMGSYS_PYR_F3_IOVA, 0U, f3_st, f2_s0 >> 1, f3_h,
						     IMGSYS_PYR_F2_IOVA, 0U, f2_st, f2_w, f2_h,
						     0U, f3_st, f3_w, f3_h,
						     0U, me_w, me_w, me_h);
				n1x_traw_append_pass(cam, &batch, IMGSYS_PYR_F2_IOVA + f2_s0_b,
						     IMGSYS_PYR_F2_IOVA + f2_ysz + f2_s0_b,
						     f2_w - f2_s0, f2_h, f2_st, pyr_10b, pyr_10b, pyr_10b,
						     BIT(0), me_l0_iova,
						     IMGSYS_PYR_F3_IOVA, f3_x1_b, f3_st, f3_w - (f2_s0 >> 1), f3_h,
						     IMGSYS_PYR_F2_IOVA, 0U, f2_st, f2_w, f2_h,
						     0U, f3_st, f3_w, f3_h,
						     0U, me_w, me_w, me_h);
			}
		}
		if (en_mel0 && !mel0_done) {
			bool use_f2_me = (f2_w >= me_w);
			u64 msrc_iova = use_f2_me ? IMGSYS_PYR_F2_IOVA : IMGSYS_PYR_F1_IOVA;
			u32 msrc_w    = use_f2_me ? f2_w : f1_w;
			u32 msrc_st   = use_f2_me ? f2_st : f1_st;
			u32 msrc_h    = use_f2_me ? f2_h : f1_h;
			u32 msrc_ysz  = msrc_st * msrc_h;

			if (msrc_w <= 800U) {
				u32 sm = BIT(3) | BIT(5) | ((en_tncs && !tncs_done) ? BIT(4) : 0U);
				n1x_traw_append_pass(cam, &batch, msrc_iova, msrc_iova + msrc_ysz,
						     msrc_w, msrc_h, msrc_st, pyr_10b, false, false,
						     sm, me_l0_iova,
						     IMGSYS_PYR_F1_IOVA, 0U, f1_st, f1_w, f1_h,
						     IMGSYS_PYR_F2_IOVA, 0U, f2_st, f2_w, f2_h,
						     0U, f3_st, f3_w, f3_h,
						     0U, me_w, me_w, me_h);
				if (en_tncs && !tncs_done)
					tncs_done = true;
			} else {
				u32 hw_in = (pyr_10b && msrc_w == 960U) ? 320U : ((msrc_w >> 1) & ~15U);
				u32 hw_me = (pyr_10b && msrc_w == 960U) ? (me_w / 3U) : (me_w >> 1);
				u32 hw_in_b = pyr_10b ? ((hw_in * 5U) / 4U) : hw_in;

				n1x_traw_append_pass(cam, &batch, msrc_iova, msrc_iova + msrc_ysz,
						     hw_in, msrc_h, msrc_st, pyr_10b, false, false,
						     BIT(3) | BIT(5), me_l0_iova,
						     IMGSYS_PYR_F1_IOVA, 0U, f1_st, f1_w, f1_h,
						     IMGSYS_PYR_F2_IOVA, 0U, f2_st, f2_w, f2_h,
						     0U, f3_st, f3_w, f3_h,
						     0U, me_w, hw_me, me_h);
				n1x_traw_append_pass(cam, &batch, msrc_iova + hw_in_b,
						     msrc_iova + msrc_ysz + hw_in_b,
						     msrc_w - hw_in, msrc_h, msrc_st,
						     pyr_10b, false, false, BIT(3) | BIT(5), me_l0_iova,
						     IMGSYS_PYR_F1_IOVA, 0U, f1_st, f1_w, f1_h,
						     IMGSYS_PYR_F2_IOVA, 0U, f2_st, f2_w, f2_h,
						     0U, f3_st, f3_w, f3_h,
						     hw_me, me_w, me_w - hw_me, me_h);
			}
		}
		if ((en_tncs && !tncs_done) || (want_f4 && !f4_done)) {
			if (f3_w <= 800U && need_f3 && f2_w > 800U) {
				bool do_f4 = want_f4 && !f4_done;
				u32 sm = (do_f4 ? BIT(0) : 0U) |
					 ((en_tncs && !tncs_done) ? BIT(4) : 0U);

				n1x_traw_append_pass(cam, &batch, IMGSYS_PYR_F3_IOVA,
						     IMGSYS_PYR_F3_IOVA + (u64)f3_st * f3_h,
						     f3_w, f3_h, f3_st, pyr_10b, f4_10b, false,
						     sm, me_l0_iova,
						     pyr_f4_iova, 0U, f4_st, f4_w, f4_h,
						     IMGSYS_PYR_F2_IOVA, 0U, f2_st, f2_w, f2_h,
						     0U, f3_st, f3_w, f3_h,
						     0U, me_w, me_w, me_h);
				if (do_f4)
					f4_done = true;
				if (en_tncs)
					tncs_done = true;
			} else if (f2_w <= 800U && en_tncs && !tncs_done) {
				n1x_traw_append_pass(cam, &batch, IMGSYS_PYR_F2_IOVA,
						     IMGSYS_PYR_F2_IOVA + (u64)f2_st * f2_h,
						     f2_w, f2_h, f2_st, pyr_10b, false, false,
						     BIT(4), me_l0_iova,
						     IMGSYS_PYR_F1_IOVA, 0U, f1_st, f1_w, f1_h,
						     IMGSYS_PYR_F2_IOVA, 0U, f2_st, f2_w, f2_h,
						     0U, f3_st, f3_w, f3_h,
						     0U, me_w, me_w, me_h);
				tncs_done = true;
			} else if (f1_w <= 800U && en_tncs && !tncs_done) {
				n1x_traw_append_pass(cam, &batch, IMGSYS_PYR_F1_IOVA,
						     IMGSYS_PYR_F1_IOVA + (u64)f1_st * f1_h,
						     f1_w, f1_h, f1_st, pyr_10b, false, false,
						     BIT(4), me_l0_iova,
						     IMGSYS_PYR_F1_IOVA, 0U, f1_st, f1_w, f1_h,
						     IMGSYS_PYR_F2_IOVA, 0U, f2_st, f2_w, f2_h,
						     0U, f3_st, f3_w, f3_h,
						     0U, me_w, me_w, me_h);
				tncs_done = true;
			}
		}
		if (f4_done && want_f5 && !f5_done) {
			/* 6th & 7th MCNR scales F5 (1/32x) + F6_C (1/64x F6 IDI) in ONE TRAW pass! */
			u32 sm = BIT(0) | (want_f6 ? BIT(1) : 0U);

			n1x_traw_append_pass(cam, &batch, pyr_f4_iova,
					     pyr_f4_iova + (u64)f4_st * f4_h,
					     f4_w, f4_h, f4_st, f4_10b, f5_10b, f6_10b,
					     sm, me_l0_iova,
					     pyr_f5_iova, 0U, f5_st, f5_w, f5_h,
					     pyr_f6_iova, 0U, f6_st, f6_w, f6_h,
					     0U, f3_st, f3_w, f3_h,
					     0U, me_w, me_w, me_h);
			f5_done = true;
			if (want_f6)
				f6_done = true;
		}
		if (en_mel0 && !mel1_done && me_l1_w >= 32U && me_l1_h >= 24U) {
			n1x_traw_append_pass(cam, &batch, me_l0_iova, me_l0_iova,
					     me_w, me_h, me_w, false, false, false,
					     BIT(3), me_l1_iova,
					     IMGSYS_PYR_F1_IOVA, 0U, f1_st, f1_w, f1_h,
					     IMGSYS_PYR_F2_IOVA, 0U, f2_st, f2_w, f2_h,
					     0U, f3_st, f3_w, f3_h,
					     0U, me_l1_w, me_l1_w, me_l1_h);
			mel1_done = true;
		}
		ret = chain_me_async ? 0 : n1x_traw_batch_flush(cam, &batch);
	}

	if (!ret && chain_me_async) {
		cam->pyr_10b = pyr_10b;
		cam->pyr_f4_10b = f4_done && f4_10b;
		cam->pyr_f5_10b = f5_done && f5_10b;
		cam->pyr_f6_10b = f6_done && f6_10b;
		cam->mcnr_has_f4 = f4_done;
		cam->mcnr_has_f5 = f5_done;
		cam->mcnr_has_f6 = f6_done;
		cam->tncs_valid = en_tncs;
		cam->tncs_w = w;
		cam->tncs_h = h;
		cam->me_l0_w = me_w;
		cam->me_l0_h = me_h;
		if (n1x_me_append_cmds(cam, me_slot, batch.cmds,
				       &batch.ncmds, &batch.last_hi) == 0) {
			wmb();
			gce_emit_eoc_jump(batch.cmds, &batch.ncmds);
			ret = n1x_gce_start_cmds(cam, batch.cmds, batch.ncmds);
			if (!ret) {
				if (async_ncmds)
					*async_ncmds = batch.ncmds;
				return 0;
			}
		} else {
			ret = n1x_traw_batch_flush(cam, &batch);
		}
	}

	if (ret) {
		pr_err_ratelimited(DRV_NAME ": TRAW %ux%u mask=0x%x pyr10=%d failed: ret=%d dt=%lldus\n",
				   w, h, mask, pyr_10b ? 1 : 0, ret, ktime_us_delta(ktime_get(), t0));
		cam->tncs_valid = false;
		cam->mcnr_has_f4 = false;
		cam->mcnr_has_f5 = false;
		cam->mcnr_has_f6 = false;
	} else {
		dma_rmb();
		cam->pyr_10b = pyr_10b;
		cam->pyr_f4_10b = f4_done && f4_10b;
		cam->pyr_f5_10b = f5_done && f5_10b;
		cam->pyr_f6_10b = f6_done && f6_10b;
		cam->mcnr_has_f4 = f4_done;
		cam->mcnr_has_f5 = f5_done;
		cam->mcnr_has_f6 = f6_done;
		cam->tncs_valid = en_tncs;
		cam->tncs_w = w;
		cam->tncs_h = h;
		cam->me_l0_w = me_w;
		cam->me_l0_h = me_h;
		if (cam->traw_log_cnt < 3U) {
			u32 i, ho_nz = 0, bo_nz = 0;
			u32 f1_y = en_f1 ? cam->pyr_f1_cpu[(f1_h >> 1) * f1_st + (f1_st >> 1)] : 0U;
			u32 f2_y = en_f2 ? cam->pyr_f2_cpu[(f2_h >> 1) * f2_st + (f2_st >> 1)] : 0U;
			u32 f3_y = en_f3 ? cam->pyr_f3_cpu[(f3_h >> 1) * f3_st + (f3_st >> 1)] : 0U;
			u32 f4_y = (f4_done && cam->mcnr_aux_cpu) ?
				   cam->mcnr_aux_cpu[MCNR_OFF_PYR_F4 + (f4_h >> 1) * f4_st + (f4_st >> 1)] : 0U;
			u32 f5_y = (f5_done && cam->mcnr_aux_cpu) ?
				   cam->mcnr_aux_cpu[MCNR_OFF_PYR_F5 + (f5_h >> 1) * f5_st + (f5_st >> 1)] : 0U;
			u32 m0_y = en_mel0 ? cam->me_l0_cpu[me_slot & 1U][(me_h >> 1) * me_w + (me_w >> 1)] : 0U;
			u32 m1_y = en_mel0 ? cam->me_l1_cpu[me_slot & 1U][(me_l1_h >> 1) * me_l1_w + (me_l1_w >> 1)] : 0U;
			if (en_tncs && cam->tncs_cpu) {
				const u32 *ho = (const u32 *)(cam->tncs_cpu + 0x50000U);
				const u32 *bo = (const u32 *)(cam->tncs_cpu + 0x40000U);
				for (i = 0; i < 129U; i++) if (ho[i]) ho_nz++;
				for (i = 0; i < 1080U; i++) if (bo[i]) bo_nz++;
			}
			pr_debug(DRV_NAME ": TRAW(%s) OK %ux%u mask=0x%x pyr10=%d f4_10=%d dt=%lldus F1(%ux%u)=%u F2(%ux%u)=%u F3(%ux%u)=%u F4(%ux%u)=%u F5(%ux%u)=%u MEL0(%ux%u)=%u MEL1(%ux%u)=%u TNCS(ho=%u bo=%u)\n",
				ds4_mode ? "DS4" : "DS2",
				w, h, mask, pyr_10b ? 1 : 0, cam->pyr_f4_10b ? 1 : 0,
				ktime_us_delta(ktime_get(), t0),
				f1_w, f1_h, f1_y, f2_w, f2_h, f2_y, f3_w, f3_h, f3_y,
				f4_done ? f4_w : 0U, f4_done ? f4_h : 0U, f4_y,
				f5_done ? f5_w : 0U, f5_done ? f5_h : 0U, f5_y,
				me_w, me_h, m0_y, me_l1_w, me_l1_h, m1_y, ho_nz, bo_nz);
			cam->traw_log_cnt++;
		}
	}
	return ret;
}

static inline int n1x_traw_run_frame(struct n1x_cam_dev *cam,
				     u64 in_iova, u32 w, u32 h, u32 me_slot)
{
	return n1x_traw_run_frame_ex(cam, in_iova, w, h, me_slot, false, NULL);
}

/* Downscale warped F0 history into F1_P..F6_P and ME CONF via TRAW */
static noinline int n1x_traw_run_ds_prev(struct n1x_cam_dev *cam,
				u64 warped_f0_iova, u32 w, u32 h,
				bool do_ds_prev,
				bool do_f3, bool do_f4, bool do_f5, bool do_f6,
				bool do_conf)
{
	bool ds4_mode = n1x_mcnr_is_ds4(w, h);
	u32 ds_div = ds4_mode ? 4U : 2U;
	u32 f1_w = n1x_mcnr_div_even(w, ds_div),    f1_h = n1x_mcnr_div_even(h, ds_div);
	u32 f2_w = n1x_mcnr_div_even(f1_w, ds_div), f2_h = n1x_mcnr_div_even(f1_h, ds_div);
	u32 f3_w = n1x_mcnr_div_even(f2_w, ds_div), f3_h = n1x_mcnr_div_even(f2_h, ds_div);
	u32 f4_w = ds4_mode ? 0U : n1x_mcnr_div_even(f3_w, 2U);
	u32 f4_h = ds4_mode ? 0U : n1x_mcnr_div_even(f3_h, 2U);
	u32 f5_w = ds4_mode ? 0U : n1x_mcnr_div_even(f4_w, 2U);
	u32 f5_h = ds4_mode ? 0U : n1x_mcnr_div_even(f4_h, 2U);
	u32 f6_w = ds4_mode ? 0U : n1x_mcnr_div_even(f5_w, 2U);
	u32 f6_h = ds4_mode ? 0U : n1x_mcnr_div_even(f5_h, 2U);
	bool pyr_10b = cam->pyr_10b;
	bool f4_10b  = cam->pyr_f4_10b;
	bool f5_10b  = cam->pyr_f5_10b;
	bool f6_10b  = cam->pyr_f6_10b;
	u32 f1_st = pyr_10b ? ALIGN((f1_w * 5U) / 4U, 16U) : ALIGN(f1_w, 16U);
	u32 f2_st = pyr_10b ? ALIGN((f2_w * 5U) / 4U, 16U) : ALIGN(f2_w, 16U);
	u32 f3_st = pyr_10b ? ALIGN((f3_w * 5U) / 4U, 16U) : ALIGN(f3_w, 16U);
	u32 f4_st = f4_10b  ? ALIGN((f4_w * 5U) / 4U, 16U) : ALIGN(f4_w, 16U);
	u32 f5_st = f5_10b  ? ALIGN((f5_w * 5U) / 4U, 16U) : ALIGN(f5_w, 16U);
	u32 f6_st = f6_10b  ? ALIGN((f6_w * 5U) / 4U, 16U) : ALIGN(f6_w, 16U);
	u64 f1_p_iova = IMGSYS_F1_OUT1_IOVA;
	u64 f2_p_iova = IMGSYS_F2_OUT1_IOVA;
	u64 f3_p_iova = IMGSYS_F3_OUT1_IOVA;
	u64 f4_p_iova = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_F4_OUT_1;
	u64 f5_p_iova = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_F5_OUT_1;
	u64 f6_p_iova = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_F6_P;
	u32 in_stride = ALIGN((w * 5U) / 4U, 16U);
	u32 y_sz = in_stride * h;
	struct n1x_traw_batch batch;

	if (!cam->traw_mapped || !cam->traw_cq_cpu || !cam->gce_cmd_cpu || !cam->gce_domain)
		return -ENODEV;
	if (!do_ds_prev && !do_conf)
		return 0;

	n1x_traw_batch_init(cam, &batch);
	batch.f3_override_iova = f3_p_iova;

	if (do_ds_prev) {
		if (w <= 800U) {
			u32 sm = BIT(0) | BIT(1) | (do_f3 ? BIT(2) : 0U);

			n1x_traw_append_pass(cam, &batch, warped_f0_iova, warped_f0_iova + y_sz,
					     w, h, in_stride, true, pyr_10b, pyr_10b,
					     sm, 0ULL,
					     f1_p_iova, 0U, f1_st, f1_w, f1_h,
					     f2_p_iova, 0U, f2_st, f2_w, f2_h,
					     0U, f3_st, f3_w, f3_h,
					     0U, 64U, 64U, 64U);
			if (do_f3 && do_f4) {
				u32 sm4 = BIT(0) | (do_f5 ? BIT(1) : 0U);

				n1x_traw_append_pass(cam, &batch, f3_p_iova,
						     f3_p_iova + (u64)f3_st * f3_h,
						     f3_w, f3_h, f3_st, pyr_10b, f4_10b, f5_10b,
						     sm4, 0ULL,
						     f4_p_iova, 0U, f4_st, f4_w, f4_h,
						     f5_p_iova, 0U, f5_st, f5_w, f5_h,
						     0U, f3_st, f3_w, f3_h,
						     0U, 64U, 64U, 64U);
			}
		} else if (ds4_mode) {
			u32 nstripes = DIV_ROUND_UP(w, 768U);
			u32 base_sw = 768U, sx = 0U, s;
			u64 f1_ysz = (u64)f1_st * f1_h;
			u32 f1_s0 = 512U;
			u32 f1_s0_b = pyr_10b ? ((f1_s0 * 5U) / 4U) : f1_s0;
			u32 f2_x1_b = pyr_10b ? (((f1_s0 >> 2) * 5U) / 4U) : (f1_s0 >> 2);

			for (s = 0; s < nstripes; s++) {
				u32 sw = (s == nstripes - 1U) ? (w - sx) : base_sw;
				u32 f1_sw = (s == nstripes - 1U) ? (f1_w - (sx >> 2)) : (sw >> 2);
				u32 sx_b = (sx * 5U) / 4U;
				u32 f1_x = pyr_10b ? (((sx >> 2) * 5U) / 4U) : (sx >> 2);

				n1x_traw_append_pass(cam, &batch, warped_f0_iova + sx_b,
						     warped_f0_iova + y_sz + sx_b,
						     sw, h, in_stride, true, pyr_10b, false,
						     BIT(0), 0ULL,
						     f1_p_iova, f1_x, f1_st, f1_sw, f1_h,
						     f2_p_iova, 0U, f2_st, f2_w, f2_h,
						     0U, f3_st, f3_w, f3_h,
						     0U, 64U, 64U, 64U);
				sx += sw;
			}
			n1x_traw_append_pass(cam, &batch, f1_p_iova, f1_p_iova + f1_ysz,
					     f1_s0, f1_h, f1_st, pyr_10b, pyr_10b, false,
					     BIT(0), 0ULL,
					     f2_p_iova, 0U, f2_st, f1_s0 >> 2, f2_h,
					     f2_p_iova, 0U, f2_st, f2_w, f2_h,
					     0U, f3_st, f3_w, f3_h,
					     0U, 64U, 64U, 64U);
			n1x_traw_append_pass(cam, &batch, f1_p_iova + f1_s0_b,
					     f1_p_iova + f1_ysz + f1_s0_b,
					     f1_w - f1_s0, f1_h, f1_st, pyr_10b, pyr_10b, false,
					     BIT(0), 0ULL,
					     f2_p_iova, f2_x1_b, f2_st, f2_w - (f1_s0 >> 2), f2_h,
					     f2_p_iova, 0U, f2_st, f2_w, f2_h,
					     0U, f3_st, f3_w, f3_h,
					     0U, 64U, 64U, 64U);
			if (do_f3) {
				n1x_traw_append_pass(cam, &batch, f2_p_iova,
						     f2_p_iova + (u64)f2_st * f2_h,
						     f2_w, f2_h, f2_st, pyr_10b, pyr_10b, false,
						     BIT(0), 0ULL,
						     f3_p_iova, 0U, f3_st, f3_w, f3_h,
						     f2_p_iova, 0U, f2_st, f2_w, f2_h,
						     0U, f3_st, f3_w, f3_h,
						     0U, 64U, 64U, 64U);
			}
		} else {
			u32 nstripes, base_sw, sx = 0U, s;
			bool f4_p_done = false;

			if (pyr_10b) {
				if (w <= 1280U) {
					nstripes = 2U;
					base_sw = 512U;
				} else if (w <= 1792U) {
					nstripes = 3U;
					base_sw = 512U;
				} else {
					nstripes = DIV_ROUND_UP(w, 768U);
					base_sw = 768U;
				}
			} else {
				nstripes = DIV_ROUND_UP(w, 800U);
				base_sw = (w / nstripes) & ~63U;
			}
			for (s = 0; s < nstripes; s++) {
				u32 sw = (s == nstripes - 1U) ? (w - sx) : base_sw;
				u32 f1_sw = (s == nstripes - 1U) ? (f1_w - (sx >> 1)) : (sw >> 1);
				u32 f2_sw = (s == nstripes - 1U) ? (f2_w - (sx >> 2)) : (sw >> 2);
				u32 sx_b = (sx * 5U) / 4U;
				u32 f1_x = pyr_10b ? (((sx >> 1) * 5U) / 4U) : (sx >> 1);
				u32 f2_x = pyr_10b ? (((sx >> 2) * 5U) / 4U) : (sx >> 2);

				n1x_traw_append_pass(cam, &batch, warped_f0_iova + sx_b,
						     warped_f0_iova + y_sz + sx_b,
						     sw, h, in_stride, true, pyr_10b, pyr_10b,
						     BIT(0) | BIT(1), 0ULL,
						     f1_p_iova, f1_x, f1_st, f1_sw, f1_h,
						     f2_p_iova, f2_x, f2_st, f2_sw, f2_h,
						     0U, f3_st, f3_w, f3_h,
						     0U, 64U, 64U, 64U);
				sx += sw;
			}
			if (do_f3 && f2_w >= 160U && f2_h >= 96U) {
				u64 f2_ysz = (u64)f2_st * f2_h;

				if (f2_w <= 800U) {
					u32 sm = BIT(0) | (do_f4 ? BIT(1) : 0U);

					n1x_traw_append_pass(cam, &batch, f2_p_iova, f2_p_iova + f2_ysz,
							     f2_w, f2_h, f2_st, pyr_10b, pyr_10b, f4_10b,
							     sm, 0ULL,
							     f3_p_iova, 0U, f3_st, f3_w, f3_h,
							     f4_p_iova, 0U, f4_st, f4_w, f4_h,
							     0U, f3_st, f3_w, f3_h,
							     0U, 64U, 64U, 64U);
					f4_p_done = do_f4;
				} else {
					u32 f2_s0 = 512U;
					u32 f2_s0_b = pyr_10b ? ((f2_s0 * 5U) / 4U) : f2_s0;
					u32 f3_x1_b = pyr_10b ? (((f2_s0 >> 1) * 5U) / 4U) : (f2_s0 >> 1);

					n1x_traw_append_pass(cam, &batch, f2_p_iova, f2_p_iova + f2_ysz,
							     f2_s0, f2_h, f2_st, pyr_10b, pyr_10b, false,
							     BIT(0), 0ULL,
							     f3_p_iova, 0U, f3_st, f2_s0 >> 1, f3_h,
							     f2_p_iova, 0U, f2_st, f2_w, f2_h,
							     0U, f3_st, f3_w, f3_h,
							     0U, 64U, 64U, 64U);
					n1x_traw_append_pass(cam, &batch, f2_p_iova + f2_s0_b,
							     f2_p_iova + f2_ysz + f2_s0_b,
							     f2_w - f2_s0, f2_h, f2_st, pyr_10b, pyr_10b, false,
							     BIT(0), 0ULL,
							     f3_p_iova, f3_x1_b, f3_st, f3_w - (f2_s0 >> 1), f3_h,
							     f2_p_iova, 0U, f2_st, f2_w, f2_h,
							     0U, f3_st, f3_w, f3_h,
							     0U, 64U, 64U, 64U);
					if (do_f4 && f3_w <= 800U) {
						n1x_traw_append_pass(cam, &batch, f3_p_iova,
								     f3_p_iova + (u64)f3_st * f3_h,
								     f3_w, f3_h, f3_st, pyr_10b, f4_10b, false,
								     BIT(0), 0ULL,
								     f4_p_iova, 0U, f4_st, f4_w, f4_h,
								     f2_p_iova, 0U, f2_st, f2_w, f2_h,
								     0U, f3_st, f3_w, f3_h,
								     0U, 64U, 64U, 64U);
						f4_p_done = true;
					}
				}
			}
			if (f4_p_done && do_f5) {
				u32 sm = BIT(0) | (do_f6 ? BIT(1) : 0U);

				n1x_traw_append_pass(cam, &batch, f4_p_iova,
						     f4_p_iova + (u64)f4_st * f4_h,
						     f4_w, f4_h, f4_st, f4_10b, f5_10b, f6_10b,
						     sm, 0ULL,
						     f5_p_iova, 0U, f5_st, f5_w, f5_h,
						     f6_p_iova, 0U, f6_st, f6_w, f6_h,
						     0U, f3_st, f3_w, f3_h,
						     0U, 64U, 64U, 64U);
			}
		}
	}

	if (do_conf) {
		u32 conf_w = cam->me_l0_w >> 2;
		u32 conf_h = cam->me_l0_h >> 2;
		u64 conf_iova = IMGSYS_ME_WORK_IOVA + ME_OFF_CONF;
		const struct {
			bool en;
			u32 w, h, off;
		} cjobs[4] = {
			{ do_f3, f3_w, f3_h, MCNR_OFF_CONF_F3 },
			{ do_f4, f4_w, f4_h, MCNR_OFF_CONF_F4 },
			{ do_f5, f5_w, f5_h, MCNR_OFF_CONF_F5 },
			{ do_f6, f6_w, f6_h, MCNR_OFF_CONF_F6 },
		};
		u32 ci;

		for (ci = 0U; ci < 4U; ci++) {
			if (cjobs[ci].en && cjobs[ci].w >= 20U && cjobs[ci].h >= 12U &&
			    (cjobs[ci].w < conf_w || cjobs[ci].h < conf_h)) {
				n1x_traw_append_pass(cam, &batch, conf_iova, conf_iova,
						     conf_w, conf_h, conf_w, false, false, false,
						     BIT(3), IMGSYS_MCNR_AUX_IOVA + cjobs[ci].off,
						     f1_p_iova, 0U, f1_st, f1_w, f1_h,
						     f2_p_iova, 0U, f2_st, f2_w, f2_h,
						     0U, f3_st, f3_w, f3_h,
						     0U, ALIGN(cjobs[ci].w, 16U), cjobs[ci].w, cjobs[ci].h);
			}
		}
	}

	return n1x_traw_batch_flush(cam, &batch);
}

static inline void me_cq_add(struct dip_cq_desc *descs, u32 *ndesc,
			     u32 hw_off, u32 cnt, u64 vreg_iova)
{
	/*
	 * ME CQ descriptor cmd encoding (mt8991 IMGSYS):
	 * bits [15:0] = reg_off & 0xffff
	 * bits [25:16] = count (1..1023, 1-based)
	 * bits [31:29] = (reg_off >> 16) & 0x7 (7 for ME 0x70000)
	 */
	while (cnt > 0U) {
		u32 chunk = min_t(u32, cnt, 1023U);
		u32 c = (hw_off & 0xffffU) | ((chunk & 0x3ffU) << 16) |
			(((hw_off >> 16) & 0x7U) << 29);

		descs[*ndesc].cmd = c;
		descs[*ndesc].iova_lo = lower_32_bits(vreg_iova);
		descs[*ndesc].iova_hi = upper_32_bits(vreg_iova);
		(*ndesc)++;
		hw_off += chunk * 4U;
		vreg_iova += chunk * 4ULL;
		cnt -= chunk;
	}
}

static inline void gce_emit_me_dma(u64 *cmds, u32 *ncmds, u32 *last_hi,
				   u32 reg_lo, u32 reg_hi, u64 iova)
{
	u64 shifted = iova >> 4;

	gce_emit_write(cmds, ncmds, last_hi, 0x34070000U | reg_lo,
		       lower_32_bits(shifted));
	gce_emit_write(cmds, ncmds, last_hi, 0x34070000U | reg_hi,
		       upper_32_bits(shifted));
}

static inline void gce_emit_hwmm_dma(u64 *cmds, u32 *ncmds, u32 *last_hi,
				     u32 reg_lo, u32 reg_hi, u64 iova)
{
	u64 shifted = iova >> 4;

	gce_emit_write(cmds, ncmds, last_hi, 0x34080000U | reg_lo,
		       lower_32_bits(shifted));
	gce_emit_write(cmds, ncmds, last_hi, 0x34080000U | reg_hi,
		       upper_32_bits(shifted));
}

static u8 n1x_me_apl_from_aao(const struct n1x_cam_dev *cam)
{
	u32 sum = 0U, r, c;

	for (r = 0U; r < 12U; r++)
		for (c = 0U; c < 16U; c++)
			sum += cam->stat_zy[r][c];
	if (!sum)
		return 128U;
	return (u8)clamp_t(u32, (sum + 96U) / 192U, 1U, 255U);
}

/* MEMM parameters */
static const u32 n1x_ov08x40_hwmm_regs[23] = {
	0x00000000U, /* 0x80100 MEMM_TOP (visual RANSAC homography, no gyro) */
	0x00000102U, /* 0x80104 MEMM_GYRO_ANA */
	0x0a060401U, /* 0x80108 MEMM_OR_PARAM1 */
	0x18100a0aU, /* 0x8010c MEMM_OR_PARAM2 */
	0x00080008U, /* 0x80110 MEMM_EVAL_PARAM1 */
	0x0000000cU, /* 0x80114 MEMM_EVAL_PARAM2 */
	0x00000010U, /* 0x80118 MEMM_CONF_PARAM1 */
	0x00000100U, /* 0x8011c MEMM_CONF_PARAM2 */
	0x00000080U, /* 0x80120 MEMM_CONF_PARAM3 */
	0x00000039U, /* 0x80124 MEMM_CONF_PARAM4 */
	0x000000b4U, /* 0x80128 MEMM_CONF_PARAM5 */
	0x000000cdU, /* 0x8012c MEMM_CONF_PARAM6 */
	0x0000001fU, /* 0x80130 MEMM_INL_VAR_PARAM1 */
	0x000000abU, /* 0x80134 MEMM_INL_VAR_PARAM2 */
	0x20084804U, /* 0x80138 MEMM_MMG_DIFF_THD_BASE */
	0x0000a060U, /* 0x8013c MEMM_MMG_DIFF_THD_BASE_SLOPE */
	0x20042000U, /* 0x80140 MEMM_MMG_DIFF_THD_ADAPT */
	0x231f170dU, /* 0x80144 MEMM_DIST_X_DIFF1 */
	0x00c08040U, /* 0x80148 MEMM_DIST_X_DIFF2 */
	0x14120e08U, /* 0x8014c MEMM_DIST_Y_DIFF1 */
	0x00c08040U, /* 0x80150 MEMM_DIST_Y_DIFF2 */
	0x00040202U, /* 0x80154 MEMM_BOARDER_DIFF */
	0x000000b4U, /* 0x80158 MEMM_ADAPTIVE_RATIO */
};

/* Continuous ISO interpolation for ME and MEMM registers (ISO 100..6400) */
static inline u32 n1x_me_lerp_u8(u32 a, u32 b, u32 w_q8)
{
	if (b >= a)
		return a + (((b - a) * w_q8 + 128U) >> 8);
	return a - (((a - b) * w_q8 + 128U) >> 8);
}

static inline u32 n1x_me_lerp_bytes(u32 va, u32 vb, u32 w_q8)
{
	u32 out = 0U;
	u32 sh;

	for (sh = 0U; sh < 32U; sh += 8U)
		out |= (n1x_me_lerp_u8((va >> sh) & 0xffU, (vb >> sh) & 0xffU, w_q8) & 0xffU) << sh;
	return out;
}

static inline u32 n1x_me_iso_pos_8(u32 iso, u32 *lo_out, u32 *hi_out)
{
	static const u32 anc[8] = { 100U, 200U, 400U, 800U, 1600U, 3200U, 4800U, 6400U };
	u32 i;

	if (iso <= anc[0]) {
		*lo_out = 0U; *hi_out = 0U; return 0U;
	}
	if (iso >= anc[7]) {
		*lo_out = 7U; *hi_out = 7U; return 0U;
	}
	for (i = 0U; i < 7U; i++) {
		if (iso <= anc[i + 1U]) {
			u32 span = anc[i + 1U] - anc[i];

			*lo_out = i;
			*hi_out = i + 1U;
			return ((iso - anc[i]) * 256U + (span >> 1)) / span;
		}
	}
	*lo_out = 7U; *hi_out = 7U; return 0U;
}

static inline u32 n1x_me_lerp_reg(u32 reg, u32 va, u32 vb, u32 w_q8)
{
	if (va == vb || w_q8 == 0U)
		return va;
	if (w_q8 >= 256U)
		return vb;
	switch (reg) {
	case 0x704c4U:
	case 0x70500U: {
		/* Bits [27:20] VAR_SLK_0, [19:8] const 0x210, [7:0] VAR_SLK_256 */
		u32 hi = n1x_me_lerp_u8((va >> 20) & 0xffU, (vb >> 20) & 0xffU, w_q8) & 0xffU;
		u32 lo = n1x_me_lerp_u8(va & 0xffU, vb & 0xffU, w_q8) & 0xffU;

		return (va & 0xf00fff00U) | (hi << 20) | lo;
	}
	case 0x7054cU: {
		/* Bits [3:0] CONF_MV_TH, [11:4] CONF_MV_STEP, [31:12] const */
		u32 th = n1x_me_lerp_u8(va & 0x0fU, vb & 0x0fU, w_q8) & 0x0fU;
		u32 st = n1x_me_lerp_u8((va >> 4) & 0xffU, (vb >> 4) & 0xffU, w_q8) & 0xffU;

		return (va & 0xfffff000U) | (st << 4) | th;
	}
	default:
		return n1x_me_lerp_bytes(va, vb, w_q8);
	}
}

static inline u32 n1x_calc_true_iso(const struct n1x_cam_dev *cam)
{
	u32 ag = max_t(u32, cam->cur_again, 0x0100U);
	u32 dg_q12 = max_t(u32, cam->ae_dgain_q12 ? cam->ae_dgain_q12 :
			   ((cam->cur_dgain ? cam->cur_dgain : 256U) << 4), 4096U);

	return (u32)(((u64)ag * (u64)dg_q12 * 100ULL) >> 20);
}

static inline u32 n1x_isp_profile(const struct n1x_cam_dev *cam)
{
	/* Sensor readout tuning profile: 0 = 2x2-binned 1920x1200, 1 = unbinned 3840x2400 */
	return (cam->raw_w > 1920U) ? 1U : 0U;
}

static inline void n1x_hwmm_fill_regs(u32 out[23], u32 iso, u32 prof)
{
	/* MEMM ISO thresholds */
	static const u8 fmb_thd[2][8] = {
		{ 16, 16, 16, 16, 16, 16, 16, 16 },
		{ 48, 48, 48, 48, 48, 16, 16, 16 },
	};
	static const u8 inl_lx0[2][8] = {
		{ 110, 110, 110, 110, 110, 110, 110, 110 },
		{ 110, 110, 110, 110, 110, 110, 110, 128 },
	};
	static const u8 inl_lslp[2][8] = {
		{ 60, 60, 60, 60, 60, 60, 60, 60 },
		{ 60, 60, 60, 60, 60, 60, 60, 57 },
	};
	static const u8 inl_hx0[2][8] = {
		{ 110, 110, 110, 110, 110, 110, 110, 110 },
		{ 110, 110, 110, 110, 110, 110, 110, 180 },
	};
	static const u8 inl_hslp[2][8] = {
		{ 60, 60, 60, 60, 60, 60, 60, 60 },
		{ 60, 60, 60, 60, 60, 60, 60, 205 },
	};
	u32 p = (prof == 1U) ? 1U : 0U;
	u32 lo8, hi8, w8 = n1x_me_iso_pos_8(iso, &lo8, &hi8);

	memcpy(out, n1x_ov08x40_hwmm_regs, 23U * sizeof(u32));
	out[6]  = n1x_me_lerp_u8(fmb_thd[p][lo8],  fmb_thd[p][hi8],  w8);
	out[8]  = n1x_me_lerp_u8(inl_lx0[p][lo8],  inl_lx0[p][hi8],  w8);
	out[9]  = n1x_me_lerp_u8(inl_lslp[p][lo8], inl_lslp[p][hi8], w8);
	out[10] = n1x_me_lerp_u8(inl_hx0[p][lo8],  inl_hx0[p][hi8],  w8);
	out[11] = n1x_me_lerp_u8(inl_hslp[p][lo8], inl_hslp[p][hi8], w8);
}

/* 15-register radial Shading Link (SLK) geometry in sensor TG coordinates */
static void n1x_dip_fill_slk_ex(const struct n1x_cam_dev *cam, u32 slk[15],
				u32 w, u32 h, bool is_p1_full)
{
	u32 tg_w = (cam && cam->raw_w) ? cam->raw_w : w;
	u32 tg_h = (cam && cam->raw_h) ? cam->raw_h : h;
	u32 cx = tg_w >> 1;
	u32 cy = tg_h >> 1;
	u32 r_diag = max_t(u32, ((cx + cy) * 1448U) >> 11, 16U);
	u32 r_max = max3(cx, cy, r_diag);
	u32 r0 = max_t(u32, (r_max * 3U) / 10U, 1U);
	u32 r1 = max_t(u32, (r_max * 6U) / 10U, r0 + 1U);
	u32 r2 = max_t(u32, (r_max * 8U) / 10U, r1 + 1U);
	u32 r3 = max_t(u32, r_max, r2 + 1U);
	u32 crop_x = 0U, crop_y = 0U, crop_w = tg_w, crop_h = tg_h;
	u32 hrz, vrz;

	if (!is_p1_full && cam) {
		u32 p1_out_w = cam->p1_w ? cam->p1_w : (cam->fmt.width ? cam->fmt.width : w);
		u32 p1_out_h = cam->p1_h ? cam->p1_h : (cam->fmt.height ? cam->fmt.height : h);
		u32 zoom = (u32)clamp_t(s32, cam->zoom_abs, 100, 400);
		u32 base_w = tg_w, base_h = tg_h, want_w, want_h;

		if (p1_out_w && p1_out_h) {
			if (p1_out_w * tg_h > p1_out_h * tg_w)
				base_h = ((tg_w * p1_out_h) / p1_out_w) & ~1U;
			else if (p1_out_w * tg_h < p1_out_h * tg_w)
				base_w = ((tg_h * p1_out_w) / p1_out_h) & ~1U;
			want_w = clamp_t(u32, ((base_w * 100U) / zoom) & ~1U, 64U, tg_w);
			want_h = clamp_t(u32, ((base_h * 100U) / zoom) & ~1U, 64U, tg_h);
			if (want_w >= p1_out_w && want_h >= p1_out_h) {
				crop_w = want_w;
				crop_h = want_h;
			} else {
				crop_w = min_t(u32, p1_out_w, tg_w);
				crop_h = min_t(u32, p1_out_h, tg_h);
			}
			crop_x = ((tg_w - crop_w) >> 1) & ~1U;
			crop_y = ((tg_h - crop_h) >> 1) & ~1U;
		}
	}

	hrz = ((crop_w << 11) + (max_t(u32, w, 1U) >> 1)) / max_t(u32, w, 1U);
	vrz = ((crop_h << 11) + (max_t(u32, h, 1U) >> 1)) / max_t(u32, h, 1U);

	{
		u32 lsc_pct = cam ? (u32)clamp_t(s32, READ_ONCE(cam->lsc_strength), 0, 100) : 100U;
		u32 g1 = (64U * lsc_pct + 50U) / 100U;
		u32 g2 = (128U * lsc_pct + 50U) / 100U;
		u32 g3 = (192U * lsc_pct + 50U) / 100U;
		u32 g4 = (255U * lsc_pct + 50U) / 100U;

		slk[0]  = (cy << 16) | cx;                   /* SLK_CEN (TG space) */
		slk[1]  = (r1 << 16) | r0;                   /* SLK_RR_CON0 */
		slk[2]  = (g1 << 24) | (0U << 16) | r2;      /* SLK_RR_CON1 (g0=0, g1, r2) */
		slk[3]  = (g4 << 16) | (g3 << 8) | g2;       /* SLK_GAIN (g2, g3, g4) */
		slk[4]  = hrz;                               /* SLK_HRZ_COMP (Q11) */
		slk[5]  = vrz;                               /* SLK_VRZ_COMP (Q11) */
		slk[6]  = 0U;                                /* SLK_CROPX */
		slk[7]  = 0U;                                /* SLK_CROPY */
		slk[8]  = crop_x << 11;                      /* SLK_XOFF base (+ in_x0 * SLK_HRZ per stripe) */
		slk[9]  = crop_y << 11;                      /* SLK_YOFF base */
		slk[10] = ((g1 << 16) + (r0 >> 1)) / r0;                   /* SLK_SLP_CON0 */
		slk[11] = (((g2 - g1) << 16) + ((r1 - r0) >> 1)) / (r1 - r0); /* SLK_SLP_CON1 */
		slk[12] = (((g3 - g2) << 16) + ((r2 - r1) >> 1)) / (r2 - r1); /* SLK_SLP_CON2 */
		slk[13] = (((g4 - g3) << 16) + ((r3 - r2) >> 1)) / (r3 - r2); /* SLK_SLP_CON3 */
		slk[14] = (h << 16) | w;                     /* SLK_SIZE */
	}
}

static int n1x_me_run_frame_ex(struct n1x_cam_dev *cam, u32 curr_slot,
			       u64 *ext_cmds, u32 *ext_ncmds, u32 *ext_last_hi)
{
	u32 l0_w = cam->me_l0_w;
	u32 l0_h = cam->me_l0_h;
	u32 l1_w = l0_w >> 2;
	u32 prev_slot = (curr_slot ^ 1U) & 1U;
	bool use_3pass = me_3pass_en && !cam->me_3pass_failed;
	bool chained = (ext_cmds != NULL && ext_ncmds != NULL && ext_last_hi != NULL);
	struct dip_cq_desc *descs;
	u32 *vreg;
	u64 *cmds;
	u32 ndesc = 0, desc_bytes, ncmds = 0, last_hi = 0xffffffffU;
	u64 cq_iova = IMGSYS_ME_CQ_IOVA;
	u64 vreg_iova = IMGSYS_ME_CQ_IOVA + 0x4000ULL;
	u64 base = IMGSYS_ME_WORK_IOVA;
	u64 l0_prev = prev_slot ? IMGSYS_ME_L0_1_IOVA : IMGSYS_ME_L0_0_IOVA;
	u64 l0_curr = curr_slot ? IMGSYS_ME_L0_1_IOVA : IMGSYS_ME_L0_0_IOVA;
	u64 l1_prev = prev_slot ? IMGSYS_ME_L1_1_IOVA : IMGSYS_ME_L1_0_IOVA;
	u64 l1_curr = curr_slot ? IMGSYS_ME_L1_1_IOVA : IMGSYS_ME_L1_0_IOVA;
	u64 mv0_prev = base + (prev_slot ? ME_OFF_MV_L0_1 : ME_OFF_MV_L0_0);
	u64 mv0_curr = base + (curr_slot ? ME_OFF_MV_L0_1 : ME_OFF_MV_L0_0);
	u64 mv1_prev = base + (prev_slot ? ME_OFF_MV_L1_1 : ME_OFF_MV_L1_0);
	u64 mv1_curr = base + (curr_slot ? ME_OFF_MV_L1_1 : ME_OFF_MV_L1_0);
	u8 apl_curr, apl_prev;
	u32 voff = 0U;
	ktime_t t0;
	int ret;

	if (!cam->me_mapped || !cam->me_cq_cpu || !cam->me_work_cpu ||
	    !cam->gce_cmd_cpu || !cam->gce_domain)
		return -ENODEV;
	if (l0_w < 192U || l0_h < 96U || (l0_w & 63U) || (l0_h & 7U))
		return 0;

	t0 = ktime_get();
	/* ME_L1 (1/4x Y8) is generated in hardware by TRAW RZH1N2TO_T1 (0% CPU!); APL from Pass-1 AAO_R1 */
	apl_curr = n1x_me_apl_from_aao(cam);
	cam->me_apl[curr_slot & 1U] = apl_curr;

	if (cam->me_frame_cnt == 0U) {
		memset(cam->me_work_cpu, 0, IMGSYS_ME_WORK_SIZE);
		cam->me_apl[prev_slot] = apl_curr;
		cam->me_frame_cnt = 1U;
		cam->me_valid = false;
		return 0;
	}
	apl_prev = cam->me_apl[prev_slot] ? cam->me_apl[prev_slot] : apl_curr;

retry_me:
	ndesc = 0U;
	ncmds = chained ? *ext_ncmds : 0U;
	last_hi = chained ? *ext_last_hi : 0xffffffffU;
	voff = 0U;
	memset(cam->me_cq_cpu, 0, 0x800U);
	memset((u8 *)cam->me_cq_cpu + 0x4000U, 0, 0x1000U);
	descs = (struct dip_cq_desc *)cam->me_cq_cpu;
	vreg  = (u32 *)((u8 *)cam->me_cq_cpu + 0x4000U);
	cmds  = chained ? ext_cmds : (u64 *)cam->gce_cmd_cpu;

	/*
	 * ME 3-pass batch (Mode 0 -> HWMM 0x34080000 -> Mode 1) or Mode 2 (1-PASS)
	 * ME registers:
	 * 0x70000 ME_TOP: BIT(0) [| BIT(1) SLK] [| BIT(3) MIL | BIT(4) MM_FST in 3-pass]
	 * 0x70004 ME_FLOW_CON: 3-pass = 0x03827b22 | BIT(26) FMVO | BIT(27) SCR0 | BIT(28) SCR1 | BIT(29) CONFO | BIT(30) WMAPO
	 * 1-pass = 0x03002b22 | BIT(29) CONFO | BIT(30) WMAPO
	 * 0x70008 ME_DMA_PITCH: (l1_stride>>4) | ((l0_stride>>4)<<8)
	 * 0x7000c ME_FRAME_SIZE: (l0_h << 16) | l0_w
	 * 0x7014c..0x7015c: DMA port cache/AXI mode (0x02 per 5-bit slot)
	 * 0x7016c/0x70170: BIT(0)
	 * 0x70178: (apl_curr << 8) | apl_prev (real frame APL!)
	 * 0x70460..0x7048c: 12-reg ME radial SLK 
	 */
	{
		bool me_slk_on = cam->lsc_avail && (READ_ONCE(cam->lsc_strength) > 0);

		vreg[0] = BIT(0) | (me_slk_on ? BIT(1) : 0U) |
			  (use_3pass ? (BIT(3) | BIT(4)) : 0U);
	}
	vreg[1] = (use_3pass ? (0x03827b22U | BIT(26) | BIT(27) | BIT(28)) : 0x03002b22U) |
		  BIT(29) | BIT(30);
	vreg[2] = ((l1_w >> 4) & 0x3fU) | (((l0_w >> 4) & 0x3fU) << 8) |
		  (use_3pass ? ((((ALIGN(l0_w >> 2, 16U) >> 4) & 0xfU) << 16) |
				(((l0_w >> 4) & 0x3fU) << 24)) : 0U);
	vreg[3] = (l0_h << 16) | l0_w;
	vreg[4] = 0x1U;
	vreg[5] = ((u32)apl_curr << 8) | (u32)apl_prev;
	vreg[17] = 0x10U;

	me_cq_add(descs, &ndesc, 0x70000U, 1U, vreg_iova + 0ULL);
	me_cq_add(descs, &ndesc, 0x70004U, 1U, vreg_iova + 4ULL);
	me_cq_add(descs, &ndesc, 0x70008U, 1U, vreg_iova + 8ULL);
	me_cq_add(descs, &ndesc, 0x7000cU, 1U, vreg_iova + 12ULL);
	me_cq_add(descs, &ndesc, 0x7016cU, 1U, vreg_iova + 16ULL);
	me_cq_add(descs, &ndesc, 0x70170U, 1U, vreg_iova + 16ULL);
	me_cq_add(descs, &ndesc, 0x70178U, 1U, vreg_iova + 20ULL);
	if (use_3pass)
		me_cq_add(descs, &ndesc, 0x70738U, 1U, vreg_iova + 17ULL * 4ULL);

	/* ME WMAP resampler (0x70030..0x70044) */
	{
		u32 l1_h = l0_h >> 2;
		u32 sx_w = (u32)div_u64((u64)l1_w * 32768ULL + l1_w, 2ULL * l1_w + 1ULL);
		u32 sy_w = (u32)div_u64((u64)l1_h * 32768ULL + l1_h, 2ULL * l1_h + 1ULL);
		s64 ox = (s64)(l1_w - 1U) * 16384LL -
			 (s64)div_u64((u64)l1_w * l1_w * 32768ULL + l1_w, 2ULL * l1_w + 1ULL);
		s64 oy = (s64)(l1_h - 1U) * 16384LL -
			 (s64)div_u64((u64)l1_h * l1_h * 32768ULL + l1_h, 2ULL * l1_h + 1ULL);
		s32 ox_int = (s32)(ox >> 15), ox_sub = (s32)(ox & 0x7fffLL);
		s32 oy_int = (s32)(oy >> 15), oy_sub = (s32)(oy & 0x7fffLL);

		vreg[6]  = sx_w & 0x7ffffU;
		vreg[7]  = sy_w & 0x7ffffU;
		vreg[8]  = (u32)ox_int & 0x1ffffU;
		vreg[9]  = (u32)ox_sub & 0x7fffU;
		vreg[10] = (u32)oy_int & 0x1ffffU;
		vreg[11] = (u32)oy_sub & 0x7fffU;
		me_cq_add(descs, &ndesc, 0x70030U, 6U, vreg_iova + 24ULL);
	}

	/* ME DMA port mode regs (0x7014c..0x7015c, id=7, OMC_TOP) */
	vreg[12] = 0x02020202U;
	vreg[13] = 0x02020202U;
	vreg[14] = 0x02020202U;
	vreg[15] = 0x02020202U;
	vreg[16] = 0x00000202U;
	me_cq_add(descs, &ndesc, 0x7014cU, 5U, vreg_iova + 48ULL);
	voff = 18U;

	/* ME radial Shading Link (SLK, 0x70460..0x7048c, 12 regs) */
	{
		u32 me_slk[15];
		u32 svoff = voff;

		n1x_dip_fill_slk_ex(cam, me_slk, l0_w, l0_h, false);
		vreg[voff++] = me_slk[0];                 /* 0x70460 SLK_CEN */
		vreg[voff++] = me_slk[1];                 /* 0x70464 SLK_RR_CON0 */
		vreg[voff++] = me_slk[2];                 /* 0x70468 SLK_RR_CON1 */
		vreg[voff++] = me_slk[3];                 /* 0x7046c SLK_GAIN */
		vreg[voff++] = me_slk[4];                 /* 0x70470 SLK_RZ_H (Q11) */
		vreg[voff++] = me_slk[5];                 /* 0x70474 SLK_RZ_V (Q11) */
		vreg[voff++] = me_slk[10] & 0xffffffU;    /* 0x70478 SLP_CON0 */
		vreg[voff++] = me_slk[11] & 0xffffffU;    /* 0x7047c SLP_CON1 */
		vreg[voff++] = me_slk[12] & 0xffffffU;    /* 0x70480 SLP_CON2 */
		vreg[voff++] = me_slk[13] & 0xffffffU;    /* 0x70484 SLP_CON3 */
		vreg[voff++] = me_slk[8];                 /* 0x70488 SLK_XOFF */
		vreg[voff++] = me_slk[9];                 /* 0x7048c SLK_YOFF */
		me_cq_add(descs, &ndesc, 0x70460U, 12U, vreg_iova + (u64)svoff * 4ULL);
	}

	{
		u32 iso = n1x_calc_true_iso(cam);
		u32 prof = n1x_isp_profile(cam);
		u32 lo8, hi8, w8 = n1x_me_iso_pos_8(iso, &lo8, &hi8);
		const u32 *va_tbl = n1x_ov08x40_me_var_iso[prof][lo8];
		const u32 *vb_tbl = n1x_ov08x40_me_var_iso[prof][hi8];
		u32 ri = 0U, vi = 0U;

		while (ri < ARRAY_SIZE(n1x_ov08x40_me_regs)) {
			u32 run_reg = n1x_ov08x40_me_regs[ri].reg;
			u32 run_voff = voff;
			u32 run_cnt = 0U;

			while (ri < ARRAY_SIZE(n1x_ov08x40_me_regs) &&
			       n1x_ov08x40_me_regs[ri].reg == run_reg + run_cnt * 4U) {
				u32 reg = n1x_ov08x40_me_regs[ri].reg;
				u32 val = n1x_ov08x40_me_regs[ri].val;

				while (vi < N1X_ME_VAR_CNT && n1x_ov08x40_me_var_reg[vi] < reg)
					vi++;
				if (vi < N1X_ME_VAR_CNT && n1x_ov08x40_me_var_reg[vi] == reg) {
					val = n1x_me_lerp_reg(reg, va_tbl[vi], vb_tbl[vi], w8);
					vi++;
				}
				vreg[voff++] = val;
				run_cnt++;
				ri++;
			}
			me_cq_add(descs, &ndesc, run_reg, run_cnt,
				  vreg_iova + (u64)run_voff * 4ULL);
		}
	}

	/* HWMM (0x34080000) registers inside same ME CQ (MEMM + mt8991 IMGSYS id=92..115) */
	if (use_3pass) {
		u32 iso = n1x_calc_true_iso(cam);
		u32 prof = n1x_isp_profile(cam);
		u32 hvoff = voff;

		vreg[voff++] = (l0_h << 16) | l0_w; /* 0x80000 HWMM_IMG_SIZE */
		vreg[voff++] = 0x10001000U;         /* 0x80004 HWMM_SCALE (1:1 Q12) */
		vreg[voff++] = 0U;                  /* 0x80008 HWMM_GYRO_SIZE (0 = disabled) */
		vreg[voff++] = 0x00400400U;         /* 0x8000c HWMM_FMB_STEP (1:1 Q10) */
		vreg[voff++] = 0x02000200U;         /* 0x80010 HWMM_FMB_OFS_V (0.5 Q10) */
		vreg[voff++] = 0x02000200U;         /* 0x80014 HWMM_FMB_OFS_H (0.5 Q10) */
		vreg[voff++] = 20U;                 /* 0x80018 MEMM_RANSAC_ITER_MAX */
		vreg[voff++] = 0U;                  /* 0x8001c */
		vreg[voff++] = 0x02020202U;         /* 0x8004c HWMM DMA cache/AXI mode */
		vreg[voff++] = 0x00000002U;         /* 0x80050 HWMM DMA cache/AXI mode */
		me_cq_add(descs, &ndesc, 0x80000U, 8U, vreg_iova + (u64)(hvoff + 0U) * 4ULL);
		me_cq_add(descs, &ndesc, 0x8004cU, 2U, vreg_iova + (u64)(hvoff + 8U) * 4ULL);

		hvoff = voff;
		n1x_hwmm_fill_regs(&vreg[voff], iso, prof);
		voff += ARRAY_SIZE(n1x_ov08x40_hwmm_regs);
		me_cq_add(descs, &ndesc, 0x80100U, ARRAY_SIZE(n1x_ov08x40_hwmm_regs),
			  vreg_iova + (u64)hvoff * 4ULL);
	}

	descs[ndesc].cmd = 0x1c000000U;
	descs[ndesc].iova_lo = 0U;
	descs[ndesc].iova_hi = 0U;
	ndesc++;
	desc_bytes = ndesc * sizeof(struct dip_cq_desc);

	/* Ensure IMGSYS_MAIN CG1 (0x08) + CG2 (0x58, HWMM/MMG!) are un-gated */
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34000008U, 0xffffffffU);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34000058U, 0xffffffffU);

	/* ME DMA addresses (all shifted right by 4 bits) */
	gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x048U, 0x050U, l0_prev);
	gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x04cU, 0x054U, l0_curr);
	gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x05cU, 0x058U, l1_prev);
	gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x060U, 0x064U, l1_curr);
	gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x0a4U, 0x0c8U, mv0_prev);
	gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x0a8U, 0x0d0U, mv1_prev);
	gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x0acU, 0x0d4U, mv0_curr);
	gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x0bcU, 0x0d8U, mv1_curr);
	gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x094U, 0x0b4U, base + ME_OFF_FMB_L0);
	gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x098U, 0x0b8U, base + ME_OFF_FMB_L1);
	gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x09cU, 0x0c0U, base + ME_OFF_BKI_L0);
	gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x0a0U, 0x0c4U, base + ME_OFF_BKI_L1);
	gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x0dcU, 0x0e4U, base + ME_OFF_CONF);
	gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x0fcU, 0x0f0U, base + ME_OFF_WMAP_X);
	gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x10cU, 0x0f4U, base + ME_OFF_WMAP_Y);
	gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x124U, 0x104U, base + ME_OFF_FST);
	gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x128U, 0x108U, base + ME_OFF_FST);
	if (use_3pass) {
		/* Extra 3-pass ME + HWMM (0x34080000) DMAs */
		gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x070U, 0x068U, base + ME_OFF_MM_MIL);
		gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x074U, 0x06cU, base + ME_OFF_MM_FST);
		gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x078U, 0x080U, base + ME_OFF_GLBMAP_X);
		gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x07cU, 0x084U, base + ME_OFF_GLBMAP_Y);
		gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x08cU, 0x088U, mv0_curr);
		gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x090U, 0x0b0U, base + ME_OFF_FMV);
		gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x0ccU, 0x0e0U, base + ME_OFF_FMV);
		gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x12cU, 0x110U, base + ME_OFF_FMV);
		gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x0ecU, 0x0e8U, base + ME_OFF_SCRATCH_0);
		gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x11cU, 0x0f8U, base + ME_OFF_SCRATCH_1);
		gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x120U, 0x100U, base + ME_OFF_SCRATCH_2);
		gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x130U, 0x114U, base + ME_OFF_SCRATCH_3);
		gce_emit_me_dma(cmds, &ncmds, &last_hi, 0x134U, 0x118U, base + ME_OFF_SCRATCH_4);
		gce_emit_hwmm_dma(cmds, &ncmds, &last_hi, 0x02cU, 0x078U, mv0_curr);
		gce_emit_hwmm_dma(cmds, &ncmds, &last_hi, 0x030U, 0x07cU, base + ME_OFF_FST);
		gce_emit_hwmm_dma(cmds, &ncmds, &last_hi, 0x034U, 0x080U, base + ME_OFF_FMB_L0);
		gce_emit_hwmm_dma(cmds, &ncmds, &last_hi, 0x038U, 0x084U, base + ME_OFF_MM_MIL);
		gce_emit_hwmm_dma(cmds, &ncmds, &last_hi, 0x03cU, 0x088U, base + ME_OFF_MM_FST);
		gce_emit_write(cmds, &ncmds, &last_hi, 0x3408001cU, 0x0U);
	}

	/* Clear ME done event, trigger ME CQ THR0, wait for GCE_EV_ME_DONE (19) */
	gce_emit_clear_ev(cmds, &ncmds, GCE_EV_ME_DONE);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34070174U, 0x1U);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x3407018cU, lower_32_bits(cq_iova));
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34070190U, upper_32_bits(cq_iova));
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34070194U, desc_bytes);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34070198U, 0x1U);
	gce_emit_wfe(cmds, &ncmds, GCE_EV_ME_DONE);
	if (chained) {
		*ext_ncmds = ncmds;
		*ext_last_hi = last_hi;
		cam->me_last_slot = (u8)(curr_slot & 1U);
		cam->me_frame_cnt++;
		cam->me_valid = true;
		return 0;
	}
	wmb();
	gce_emit_eoc_jump(cmds, &ncmds);

	dma_wmb();
	ret = n1x_gce_run_cmds(cam, cmds, ncmds);
	if (ret && use_3pass) {
		pr_warn(DRV_NAME ": ME 3-pass+HWMM %ux%u ret=%d (dt=%lldus), falling back to Mode 2\n",
			l0_w, l0_h, ret, ktime_us_delta(ktime_get(), t0));
		cam->me_3pass_failed = true;
		use_3pass = false;
		goto retry_me;
	}
	if (ret) {
		pr_err_ratelimited(DRV_NAME ": ME %ux%u failed: ret=%d dt=%lldus\n",
				   l0_w, l0_h, ret, ktime_us_delta(ktime_get(), t0));
		cam->me_valid = false;
	} else {
		dma_rmb();
		cam->me_last_slot = (u8)(curr_slot & 1U);
		cam->me_frame_cnt++;
		cam->me_valid = true;
		if (cam->me_log_cnt < 5U) {
			u32 blks = (l0_w >> 2) * (l0_h >> 2);
			u32 fmb_blks = (l0_w >> 4) * (l0_h >> 4);
			const u8 *conf = cam->me_work_cpu + ME_OFF_CONF;
			const u8 *fmb0 = cam->me_work_cpu + ME_OFF_FMB_L0;
			const u8 *mil  = cam->me_work_cpu + ME_OFF_MM_MIL;
			const u32 *mv0w = (const u32 *)(cam->me_work_cpu +
					 (curr_slot ? ME_OFF_MV_L0_1 : ME_OFF_MV_L0_0));
			const s16 *mv0 = (const s16 *)mv0w;
			const s32 *wx = (const s32 *)(cam->me_work_cpu + ME_OFF_WMAP_X);
			const s32 *wy = (const s32 *)(cam->me_work_cpu + ME_OFF_WMAP_Y);
			const u32 *fst = (const u32 *)(cam->me_work_cpu + ME_OFF_FST);
			const u32 *mm_fst = (const u32 *)(cam->me_work_cpu + ME_OFF_MM_FST);
			u32 i, conf_sum = 0, conf_nz = 0, mv_nz = 0, fst_nz = 0, mmfst_nz = 0, fmb_nz = 0, mil_nz = 0;
			u32 mv_abs = 0;

			for (i = 0; i < blks; i++) {
				if (conf[i]) {
					conf_nz++;
					conf_sum += conf[i];
				}
				if (mv0[i * 2] || mv0[i * 2 + 1]) {
					mv_nz++;
					mv_abs += abs(mv0[i * 2]) + abs(mv0[i * 2 + 1]);
				}
				if (mil[i])
					mil_nz++;
			}
			for (i = 0; i < fmb_blks; i++)
				if (fmb0[i]) fmb_nz++;
			for (i = 0; i < 64U; i++) {
				if (fst[i])
					fst_nz++;
				if (mm_fst[i])
					mmfst_nz++;
			}
			pr_debug(DRV_NAME ": ME(%s+SLK) OK %ux%u apl=%u/%u dt=%lldus conf(nz=%u/%u avg=%u) mv0(nz=%u abs=%u raw=0x%08x,0x%08x) fmb_nz=%u/%u mil_nz=%u/%u wmap[mid]=(%d,%d) fst=%u mmfst=%u(0x%08x,0x%08x)\n",
				use_3pass ? "3P+HWMM" : "1P",
				l0_w, l0_h, apl_prev, apl_curr, ktime_us_delta(ktime_get(), t0),
				conf_nz, blks, blks ? (conf_sum / blks) : 0U,
				mv_nz, blks ? (mv_abs / blks) : 0U,
				mv0w[0], mv0w[blks >> 1], fmb_nz, fmb_blks, mil_nz, blks,
				wx[blks >> 1], wy[blks >> 1], fst_nz, mmfst_nz, mm_fst[0], mm_fst[1]);
			cam->me_log_cnt++;
		}
	}
	return ret;
}

static int n1x_me_append_cmds(struct n1x_cam_dev *cam, u32 curr_slot,
			      u64 *ext_cmds, u32 *ext_ncmds, u32 *ext_last_hi)
{
	if (!cam->me_mapped || !cam->me_cq_cpu || !cam->me_work_cpu ||
	    cam->me_frame_cnt == 0U || cam->me_3pass_failed ||
	    cam->me_l0_w < 192U || cam->me_l0_h < 96U ||
	    (cam->me_l0_w & 63U) || (cam->me_l0_h & 7U))
		return -EAGAIN;
	return n1x_me_run_frame_ex(cam, curr_slot, ext_cmds, ext_ncmds, ext_last_hi);
}

static inline int n1x_me_run_frame(struct n1x_cam_dev *cam, u32 curr_slot)
{
	return n1x_me_run_frame_ex(cam, curr_slot, NULL, NULL, NULL);
}

/* Pass-2 OMC_TNR (0x34540000, PD 11, GCE ev 90) motion-compensation warp */
static const struct { u32 off; u32 val; } omc_init_tbl[] = {
	{ 0x0014U, 0x80000000U }, { 0x001cU, 0xffffffffU },
	{ 0x00c8U, 0x80000000U }, { 0x00d8U, 0xffffffffU },
	{ 0x00e0U, 0xffffffffU }, { 0x00e8U, 0xffffffffU },
	{ 0x0118U, 0x080a0a82U }, { 0x011cU, 0x00002001U },
	{ 0x0124U, 0x00010010U },
};

/* Build one OMC_TNR (0x3454) Direct Link CQ stripe to DIP_A WIF_D2 (to_traw=false) or TRAW WIF_T4 (to_traw=true) */
static u32 n1x_omc_build_dl_stripe_ex(struct n1x_cam_dev *cam, u32 s, u32 n_stripes,
				      u32 w, u32 h, u32 in_x0, u32 in_w,
				      u32 me_w, u32 me_h, bool to_traw)
{
	u64 cq_s_iova = IMGSYS_WPE_CQ_IOVA + (u64)s * 0x2000ULL;
	u64 vreg_iova = cq_s_iova + 0x1000ULL;
	struct dip_cq_desc *descs = (struct dip_cq_desc *)((u8 *)cam->wpe_cq_cpu + s * 0x2000U);
	u32 *vreg = (u32 *)((u8 *)cam->wpe_cq_cpu + s * 0x2000U + 0x1000U);
	u32 in_blk_w = me_w >> 2;
	u32 in_blk_h = me_h >> 2;
	u32 out_blk_w = (w + 7U) >> 3;
	u32 out_blk_h = (h + 7U) >> 3;
	u32 s_blk_w = (in_w + 7U) >> 3;
	u32 blk_x0 = in_x0 >> 3;
	u32 veci_stride = ALIGN(in_blk_w * 4U, 16U);
	u32 mv_scale_x = (u32)((((u64)w << 12) * 10ULL / (u64)me_w + 5ULL) / 10ULL);
	u32 mv_scale_y = (u32)((((u64)h << 12) * 10ULL / (u64)me_h + 5ULL) / 10ULL);
	u32 step_h = (u32)(((u64)(in_blk_w * 8U) << 15) / (u64)w);
	u32 step_v = (u32)(((u64)(in_blk_h * 8U) << 15) / (u64)h);
	s64 base_h_ofst = (((s64)(in_blk_w - 1U) << 15) - (s64)(out_blk_w - 1U) * (s64)step_h) >> 1;
	s64 base_v_ofst = (((s64)(in_blk_h - 1U) << 15) - (s64)(out_blk_h - 1U) * (s64)step_v) >> 1;
	s64 first_pos = base_h_ofst + (s64)blk_x0 * (s64)step_h;
	s64 last_pos  = base_h_ofst + (s64)(blk_x0 + s_blk_w - 1U) * (s64)step_h;
	s32 xs_raw = (first_pos >= 0) ? (s32)(first_pos >> 15) : -(s32)((32767LL - first_pos) >> 15);
	s32 xe_raw = (last_pos  >= 0) ? (s32)(last_pos  >> 15) : -(s32)((32767LL - last_pos)  >> 15);
	u32 in_xs = (n_stripes == 1U) ? 0U : (u32)clamp_t(s32, xs_raw, 0, (s32)in_blk_w - 1);
	u32 in_xe = (n_stripes == 1U) ? (in_blk_w - 1U) :
		    (u32)clamp_t(s32, xe_raw + 1, (s32)in_xs, (s32)in_blk_w - 1);
	u32 tile_in_blk_w = in_xe - in_xs + 1U;
	s64 tile_h_ofst = first_pos - ((s64)in_xs << 15);
	s32 h_int = (tile_h_ofst >= 0) ? (s32)(tile_h_ofst >> 15) : -(s32)((32767LL - tile_h_ofst) >> 15);
	u32 h_sub = (u32)(tile_h_ofst - ((s64)h_int << 15));
	s32 v_int = (base_v_ofst >= 0) ? (s32)(base_v_ofst >> 15) : -(s32)((32767LL - base_v_ofst) >> 15);
	u32 v_sub = (u32)(base_v_ofst - ((s64)v_int << 15));
	u32 mvrz_ctl = 0x0dU | ((in_blk_w * 8U <= w) ? 0x2U : 0U) |
		       ((step_h > 0x8000U) ? 0x2000U : 0U) |
		       ((step_v > 0x8000U) ? 0x0200U : 0U);
	u32 ndesc = 0, voff = 0;

	/* 1. OMC_TOP CTL_MOD_EN (0x0004) & CTL_DMA_EN (0x0008): OMC_TOP
	 * BIT(19)=0x80000 dip_dl_en vs BIT(20)=0x100000 traw_dl_en (OMC_TNR->TRAW DL) */
	vreg[voff + 0] = to_traw ? 0x20105000U : 0x20085000U;
	vreg[voff + 1] = 0x00000101U; /* cachi_en(0x1) | veci_en(0x100) */
	dip_cq_add(descs, &ndesc, 0x0004U, 2U, vreg_iova + voff * 4ULL);
	voff += 4U;

	/* 2. OMC_TOP CTL_CFG (0x000c) & CTL_FMT_SEL (0x0010): 10-bit packed U02A (0x0a) -> DIP DL YUV420 (2) */
	vreg[voff + 0] = 0x10002002U;
	vreg[voff + 1] = 0x20200a43U;
	dip_cq_add(descs, &ndesc, 0x000cU, 2U, vreg_iova + voff * 4ULL);
	voff += 4U;

	/* 3. TDR_CTL (0x01b0, 2 regs) (id=3: 0x01b0=0 frame mode, 0x01b4=0x2c) */
	vreg[voff + 0] = 0U;
	vreg[voff + 1] = 0x2cU;
	dip_cq_add(descs, &ndesc, 0x01b0U, 2U, vreg_iova + voff * 4ULL);
	voff += 4U;

	/* 4. OMC_MVRZ (0x0200, 19 regs) + CORE_CROP (0x024c, 2 regs) */
	memset(&vreg[voff], 0, 22U * sizeof(u32));
	vreg[voff + 0]  = 0x00000461U; /* EN=1, [6:4]=6, [11:10]=1 (10-bit U02A) */
	vreg[voff + 1]  = (w << 16) | h; /* Full source image size in CACHI DRAM */
	vreg[voff + 2]  = ((tile_in_blk_w & 0x1fffU) << 16) | (in_blk_h & 0x1fffU);
	vreg[voff + 3]  = ((s_blk_w & 0x1fffU) << 16) | (out_blk_h & 0x1fffU);
	vreg[voff + 4]  = (u32)h_int & 0x1ffffU;
	vreg[voff + 5]  = h_sub;
	vreg[voff + 6]  = (u32)v_int & 0x1ffffU;
	vreg[voff + 7]  = v_sub;
	vreg[voff + 8]  = ((blk_x0 & 0x1fffU) << 16);        /* 0x0220: out_xs | out_ys */
	vreg[voff + 9]  = ((in_xs & 0x1fffU) << 16);         /* 0x0224: in_xs | in_ys */
	vreg[voff + 10] = ((tile_in_blk_w & 0x1fffU) << 16) | (in_blk_h & 0x1fffU); /* 0x0228: tile in_blk size */
	vreg[voff + 11] = mv_scale_x;
	vreg[voff + 12] = mv_scale_y;
	vreg[voff + 13] = mvrz_ctl;
	vreg[voff + 16] = step_h;
	vreg[voff + 17] = step_v;
	vreg[voff + 18] = 0x00002043U;
	dip_cq_add(descs, &ndesc, 0x0200U, 19U, vreg_iova + voff * 4ULL);
	dip_cq_add(descs, &ndesc, 0x024cU, 2U, vreg_iova + (voff + 19U) * 4ULL);
	voff += 22U;

	/* 5. DL_CROP (0x0300 & 0x0380, 2 regs each) */
	vreg[voff + 0] = (in_w - 1U) << 16;
	vreg[voff + 1] = (h - 1U) << 16;
	dip_cq_add(descs, &ndesc, 0x0300U, 2U, vreg_iova + voff * 4ULL);
	dip_cq_add(descs, &ndesc, 0x0380U, 2U, vreg_iova + voff * 4ULL);
	voff += 4U;

	/* 6. VECI (0x0408, 5 regs) — ME MV0 stripe slice [in_xs .. in_xe] (4B/blk) */
	vreg[voff + 0] = in_xs * 4U;
	vreg[voff + 1] = 0U;
	vreg[voff + 2] = tile_in_blk_w * 4U - 1U;
	vreg[voff + 3] = in_blk_h - 1U;
	vreg[voff + 4] = veci_stride;
	dip_cq_add(descs, &ndesc, 0x0408U, 5U, vreg_iova + voff * 4ULL);
	voff += 6U;

	/* 7. CACHI (0x0b40..0x0b8c) & aux (0x0bc0, 0x0c00, 0x009c, 0x0104, 0x0ba0, 0x0ecc) */
	vreg[voff + 0] = 0U;
	vreg[voff + 1] = 0U;
	vreg[voff + 2] = ALIGN((w * 5U) / 4U, 16U); /* 10-bit packed U02A byte stride */
	dip_cq_add(descs, &ndesc, 0x0b54U, 3U, vreg_iova + voff * 4ULL);
	dip_cq_add(descs, &ndesc, 0x0b68U, 3U, vreg_iova + voff * 4ULL);
	voff += 4U;

	vreg[voff + 0] = 0x200U;
	dip_cq_add(descs, &ndesc, 0x0b40U, 1U, vreg_iova + voff * 4ULL);
	vreg[voff + 1] = 0x42110000U;
	dip_cq_add(descs, &ndesc, 0x0b48U, 1U, vreg_iova + (voff + 1U) * 4ULL);
	vreg[voff + 2] = 0x000a0008U;
	dip_cq_add(descs, &ndesc, 0x0b8cU, 1U, vreg_iova + (voff + 2U) * 4ULL);
	vreg[voff + 3] = 0x000c0010U;
	dip_cq_add(descs, &ndesc, 0x0bc0U, 1U, vreg_iova + (voff + 3U) * 4ULL);
	vreg[voff + 4] = 0x000c0000U;
	dip_cq_add(descs, &ndesc, 0x0c00U, 1U, vreg_iova + (voff + 4U) * 4ULL);
	vreg[voff + 5] = 0U;
	dip_cq_add(descs, &ndesc, 0x009cU, 1U, vreg_iova + (voff + 5U) * 4ULL);
	dip_cq_add(descs, &ndesc, 0x0104U, 1U, vreg_iova + (voff + 5U) * 4ULL);
	vreg[voff + 6] = 2U;
	dip_cq_add(descs, &ndesc, 0x0ba0U, 1U, vreg_iova + (voff + 6U) * 4ULL);
	vreg[voff + 7] = 2U;
	vreg[voff + 8] = 0U;
	dip_cq_add(descs, &ndesc, 0x0eccU, 2U, vreg_iova + (voff + 7U) * 4ULL);
	voff += 10U;

	if (s == 0U) {
		memset(&vreg[voff], 0, 32U * sizeof(u32));
		dip_cq_add(descs, &ndesc, 0x0f10U, 2U, vreg_iova + voff * 4ULL);
		dip_cq_add(descs, &ndesc, 0x0f18U, 32U, vreg_iova + voff * 4ULL);
		dip_cq_add(descs, &ndesc, 0x0fb8U, 2U, vreg_iova + voff * 4ULL);
		voff += 32U;
	}

	/* CQ END token */
	descs[ndesc].cmd = 0x1c000000U;
	descs[ndesc].iova_lo = 0U;
	descs[ndesc].iova_hi = 0U;
	ndesc++;
	return ndesc * sizeof(struct dip_cq_desc);
}

static inline u32 n1x_omc_build_dl_stripe(struct n1x_cam_dev *cam, u32 s, u32 n_stripes,
					  u32 w, u32 h, u32 in_x0, u32 in_w,
					  u32 me_w, u32 me_h)
{
	return n1x_omc_build_dl_stripe_ex(cam, s, n_stripes, w, h, in_x0, in_w,
					  me_w, me_h, false);
}

struct n1x_omc_m2m_job {
	u64 in_iova;
	u64 out_iova;
	u32 w;
	u32 h;
	bool is_u02a; /* true = 10-bit 2-plane U02A (warped-history pyramid), false = 8-bit 1-plane GREY (weight-map warp) */
};

/* Build one <=512px vertical OMC_TNR standalone M2M CQ stripe */
static noinline u32 n1x_omc_build_m2m_stripe(struct n1x_cam_dev *cam, u32 slot,
				    const struct n1x_omc_m2m_job *job,
				    u32 n_stripes, u32 s_x0, u32 s_w,
				    u32 me_w, u32 me_h)
{
	u64 cq_s_iova = IMGSYS_WPE_CQ_IOVA + (u64)slot * 0x1000ULL;
	u64 vreg_iova = cq_s_iova + 0x800ULL;
	struct dip_cq_desc *descs = (struct dip_cq_desc *)((u8 *)cam->wpe_cq_cpu + slot * 0x1000U);
	u32 *vreg = (u32 *)((u8 *)cam->wpe_cq_cpu + slot * 0x1000U + 0x800U);
	u32 w = job->w, h = job->h;
	bool is_u02a = job->is_u02a;
	u32 full_xbytes = is_u02a ? ((w * 5U) / 4U) : w;
	u32 stride = ALIGN(full_xbytes, 16U);
	u32 s_xofst = is_u02a ? ((s_x0 * 5U) / 4U) : s_x0;
	u32 s_xbytes = is_u02a ? ((s_w * 5U) / 4U) : s_w;
	u32 in_blk_w = me_w >> 2;
	u32 in_blk_h = me_h >> 2;
	u32 out_blk_w = (w + 7U) >> 3;
	u32 out_blk_h = (h + 7U) >> 3;
	u32 s_blk_w = (s_w + 7U) >> 3;
	u32 blk_x0 = s_x0 >> 3;
	u32 veci_stride = ALIGN(in_blk_w * 4U, 16U);
	u32 mv_scale_x = (u32)((((u64)w << 12) * 10ULL / (u64)me_w + 5ULL) / 10ULL);
	u32 mv_scale_y = (u32)((((u64)h << 12) * 10ULL / (u64)me_h + 5ULL) / 10ULL);
	u32 step_h = (u32)(((u64)(in_blk_w * 8U) << 15) / (u64)w);
	u32 step_v = (u32)(((u64)(in_blk_h * 8U) << 15) / (u64)h);
	s64 base_h_ofst = (((s64)(in_blk_w - 1U) << 15) - (s64)(out_blk_w - 1U) * (s64)step_h) >> 1;
	s64 base_v_ofst = (((s64)(in_blk_h - 1U) << 15) - (s64)(out_blk_h - 1U) * (s64)step_v) >> 1;
	s64 first_pos = base_h_ofst + (s64)blk_x0 * (s64)step_h;
	s64 last_pos  = base_h_ofst + (s64)(blk_x0 + s_blk_w - 1U) * (s64)step_h;
	s32 xs_raw = (first_pos >= 0) ? (s32)(first_pos >> 15) : -(s32)((32767LL - first_pos) >> 15);
	s32 xe_raw = (last_pos  >= 0) ? (s32)(last_pos  >> 15) : -(s32)((32767LL - last_pos)  >> 15);
	u32 in_xs = (n_stripes == 1U) ? 0U : (u32)clamp_t(s32, xs_raw, 0, (s32)in_blk_w - 1);
	u32 in_xe = (n_stripes == 1U) ? (in_blk_w - 1U) :
		    (u32)clamp_t(s32, xe_raw + 1, (s32)in_xs, (s32)in_blk_w - 1);
	u32 tile_in_blk_w = in_xe - in_xs + 1U;
	s64 tile_h_ofst = first_pos - ((s64)in_xs << 15);
	s32 h_int = (tile_h_ofst >= 0) ? (s32)(tile_h_ofst >> 15) : -(s32)((32767LL - tile_h_ofst) >> 15);
	u32 h_sub = (u32)(tile_h_ofst - ((s64)h_int << 15));
	s32 v_int = (base_v_ofst >= 0) ? (s32)(base_v_ofst >> 15) : -(s32)((32767LL - base_v_ofst) >> 15);
	u32 v_sub = (u32)(base_v_ofst - ((s64)v_int << 15));
	u32 mvrz_ctl = 0x0dU | ((in_blk_w * 8U <= w) ? 0x2U : 0U) |
		       ((step_h > 0x8000U) ? 0x2000U : 0U) |
		       ((step_v > 0x8000U) ? 0x0200U : 0U);
	u32 ndesc = 0, voff = 0;

	/* 1. OMC_TOP CTL_MOD_EN (0x0004) & CTL_DMA_EN (0x0008): mt8991 IMGSYS */
	vreg[voff + 0] = is_u02a ? 0x20036000U : 0x20026000U;
	vreg[voff + 1] = is_u02a ? 0x00030101U : 0x00010101U;
	dip_cq_add(descs, &ndesc, 0x0004U, 2U, vreg_iova + voff * 4ULL);
	voff += 4U;

	/* 2. OMC_TOP CTL_CFG (0x000c) & CTL_FMT_SEL (0x0010): DRAM out (BIT21=0), U02A=0xa / GREY=0x8 */
	vreg[voff + 0] = 0x10002002U;
	vreg[voff + 1] = is_u02a ? 0x20000a43U : 0x20000843U;
	dip_cq_add(descs, &ndesc, 0x000cU, 2U, vreg_iova + voff * 4ULL);
	voff += 4U;

	/* 3. TDR_CTL (0x01b0=0, 0x01b4=0x2c, 0x01c0=0 frame mode) */
	vreg[voff + 0] = 0U;
	vreg[voff + 1] = 0x2cU;
	vreg[voff + 2] = 0U;
	dip_cq_add(descs, &ndesc, 0x01b0U, 2U, vreg_iova + voff * 4ULL);
	dip_cq_add(descs, &ndesc, 0x01c0U, 1U, vreg_iova + (voff + 2U) * 4ULL);
	voff += 4U;

	/* 4. OMC_MVRZ (0x0200, 19 regs) + CORE_CROP (0x024c, 2 regs) */
	memset(&vreg[voff], 0, 22U * sizeof(u32));
	vreg[voff + 0]  = is_u02a ? 0x00000461U : 0x00000861U;
	vreg[voff + 1]  = (w << 16) | h;
	vreg[voff + 2]  = ((tile_in_blk_w & 0x1fffU) << 16) | (in_blk_h & 0x1fffU);
	vreg[voff + 3]  = ((s_blk_w & 0x1fffU) << 16) | (out_blk_h & 0x1fffU);
	vreg[voff + 4]  = (u32)h_int & 0x1ffffU;
	vreg[voff + 5]  = h_sub;
	vreg[voff + 6]  = (u32)v_int & 0x1ffffU;
	vreg[voff + 7]  = v_sub;
	vreg[voff + 8]  = ((blk_x0 & 0x1fffU) << 16);
	vreg[voff + 9]  = ((in_xs & 0x1fffU) << 16);
	vreg[voff + 10] = ((tile_in_blk_w & 0x1fffU) << 16) | (in_blk_h & 0x1fffU);
	vreg[voff + 11] = mv_scale_x;
	vreg[voff + 12] = mv_scale_y;
	vreg[voff + 13] = mvrz_ctl;
	vreg[voff + 16] = step_h;
	vreg[voff + 17] = step_v;
	vreg[voff + 18] = 0x00002043U;
	dip_cq_add(descs, &ndesc, 0x0200U, 19U, vreg_iova + voff * 4ULL);
	dip_cq_add(descs, &ndesc, 0x024cU, 2U, vreg_iova + (voff + 19U) * 4ULL);
	voff += 22U;

	/* 5. OMC_CROP (0x0300, 2 regs) + OMCO_CROP (0x0340, 2 regs) */
	vreg[voff + 0] = (s_w - 1U) << 16;
	vreg[voff + 1] = (h - 1U) << 16;
	dip_cq_add(descs, &ndesc, 0x0300U, 2U, vreg_iova + voff * 4ULL);
	dip_cq_add(descs, &ndesc, 0x0340U, 2U, vreg_iova + voff * 4ULL);
	voff += 4U;

	/* 6. VECI (0x0408, 5 regs) */
	vreg[voff + 0] = in_xs * 4U;
	vreg[voff + 1] = 0U;
	vreg[voff + 2] = tile_in_blk_w * 4U - 1U;
	vreg[voff + 3] = in_blk_h - 1U;
	vreg[voff + 4] = veci_stride;
	dip_cq_add(descs, &ndesc, 0x0408U, 5U, vreg_iova + voff * 4ULL);
	voff += 6U;

	/* 7. OMCO (0x0508, 8 regs) + [OMCO2 (0x05c8, 8 regs) for 2-plane U02A] */
	vreg[voff + 0] = s_xofst;
	vreg[voff + 1] = 0U;
	vreg[voff + 2] = s_xbytes - 1U;
	vreg[voff + 3] = h - 1U;
	vreg[voff + 4] = stride;
	vreg[voff + 5] = 0U;
	vreg[voff + 6] = 0x10000266U;
	vreg[voff + 7] = 0x119800ccU;
	dip_cq_add(descs, &ndesc, 0x0508U, 8U, vreg_iova + voff * 4ULL);
	voff += 8U;

	if (is_u02a) {
		vreg[voff + 0] = s_xofst;
		vreg[voff + 1] = 0U;
		vreg[voff + 2] = s_xbytes - 1U;
		vreg[voff + 3] = (h >> 1) - 1U;
		vreg[voff + 4] = stride;
		vreg[voff + 5] = 0U;
		vreg[voff + 6] = 0x10000134U;
		vreg[voff + 7] = 0x10cc0066U;
		dip_cq_add(descs, &ndesc, 0x05c8U, 8U, vreg_iova + voff * 4ULL);
		voff += 8U;
	}

	/* 8. CACHI (0x0b40..0x0b8c) + PAK_CON (0x0104:) + AXI */
	vreg[voff + 0] = 0U;
	vreg[voff + 1] = 0U;
	vreg[voff + 2] = stride;
	dip_cq_add(descs, &ndesc, 0x0b54U, 3U, vreg_iova + voff * 4ULL);
	if (is_u02a)
		dip_cq_add(descs, &ndesc, 0x0b68U, 3U, vreg_iova + voff * 4ULL);
	voff += 4U;

	vreg[voff + 0] = 0x200U;
	dip_cq_add(descs, &ndesc, 0x0b40U, 1U, vreg_iova + voff * 4ULL);
	vreg[voff + 1] = is_u02a ? 0x42110000U : 0xc0010000U; /* BIT31=1 8-bit single-plane GREY */
	dip_cq_add(descs, &ndesc, 0x0b48U, 1U, vreg_iova + (voff + 1U) * 4ULL);
	vreg[voff + 2] = 0x000a0008U;
	dip_cq_add(descs, &ndesc, 0x0b8cU, 1U, vreg_iova + (voff + 2U) * 4ULL);
	vreg[voff + 3] = 0x000c0010U;
	dip_cq_add(descs, &ndesc, 0x0bc0U, 1U, vreg_iova + (voff + 3U) * 4ULL);
	vreg[voff + 4] = 0x000c0000U;
	dip_cq_add(descs, &ndesc, 0x0c00U, 1U, vreg_iova + (voff + 4U) * 4ULL);
	vreg[voff + 5] = 0U;
	dip_cq_add(descs, &ndesc, 0x009cU, 1U, vreg_iova + (voff + 5U) * 4ULL);
	vreg[voff + 6] = is_u02a ? 0x02230225U : 0x02030205U;
	dip_cq_add(descs, &ndesc, 0x0104U, 1U, vreg_iova + (voff + 6U) * 4ULL);
	vreg[voff + 7] = 2U;
	dip_cq_add(descs, &ndesc, 0x0ba0U, 1U, vreg_iova + (voff + 7U) * 4ULL);
	vreg[voff + 8] = 0x02000002U;
	vreg[voff + 9] = is_u02a ? 0x00000002U : 0U;
	dip_cq_add(descs, &ndesc, 0x0eccU, 2U, vreg_iova + (voff + 8U) * 4ULL);
	voff += 10U;

	if (slot == 0U || slot == 16U || slot == 96U || slot == 112U) {
		memset(&vreg[voff], 0, 32U * sizeof(u32));
		dip_cq_add(descs, &ndesc, 0x0f10U, 2U, vreg_iova + voff * 4ULL);
		dip_cq_add(descs, &ndesc, 0x0f18U, 32U, vreg_iova + voff * 4ULL);
		dip_cq_add(descs, &ndesc, 0x0fb8U, 2U, vreg_iova + voff * 4ULL);
		voff += 32U;
	}

	descs[ndesc].cmd = 0x1c000000U;
	descs[ndesc].iova_lo = 0U;
	descs[ndesc].iova_hi = 0U;
	ndesc++;
	return ndesc * sizeof(struct dip_cq_desc);
}

struct n1x_omc_m2m_step {
	u8 job_idx;
	u8 slot;
	u16 desc_bytes;
};

static inline void n1x_omc_emit_m2m_setup(u64 *cmds, u32 *ncmds, u32 *last_hi,
					  u32 omc_base,
					  const struct n1x_omc_m2m_job *wjobs,
					  const struct n1x_omc_m2m_step *st,
					  u64 *cur_in_iova, bool *int_inited)
{
	u64 in_iova  = wjobs[st->job_idx].in_iova;
	u64 out_iova = wjobs[st->job_idx].out_iova;
	u64 cq_iova  = IMGSYS_WPE_CQ_IOVA + (u64)st->slot * 0x1000ULL;

	if (*cur_in_iova != in_iova) {
		gce_emit_write(cmds, ncmds, last_hi, omc_base + 0x0b4cU, lower_32_bits(in_iova));
		gce_emit_write(cmds, ncmds, last_hi, omc_base + 0x0b50U, upper_32_bits(in_iova));
		gce_emit_write(cmds, ncmds, last_hi, omc_base + 0x0500U, lower_32_bits(out_iova));
		gce_emit_write(cmds, ncmds, last_hi, omc_base + 0x0504U, upper_32_bits(out_iova));
		*cur_in_iova = in_iova;
	}
	if (!*int_inited) {
		gce_emit_write(cmds, ncmds, last_hi, omc_base + 0x001cU, 0xffffffffU);
		gce_emit_write(cmds, ncmds, last_hi, omc_base + 0x00d8U, 0xffffffffU);
		gce_emit_write(cmds, ncmds, last_hi, omc_base + 0x00e0U, 0xffffffffU);
		gce_emit_write(cmds, ncmds, last_hi, omc_base + 0x00e8U, 0xffffffffU);
		*int_inited = true;
	}
	gce_emit_write(cmds, ncmds, last_hi, omc_base + 0x0c48U, 0x11U);
	gce_emit_write(cmds, ncmds, last_hi, omc_base + 0x0c4cU, lower_32_bits(cq_iova));
	gce_emit_write(cmds, ncmds, last_hi, omc_base + 0x0c50U, upper_32_bits(cq_iova));
	gce_emit_write(cmds, ncmds, last_hi, omc_base + 0x0c54U, (u32)st->desc_bytes);
}

static inline void n1x_prep_finish_traw_step(struct n1x_traw_batch *b,
					     bool dual_ltraw,
					     u32 wpe_base, u32 wpe_ev,
					     const struct n1x_omc_m2m_job *wjobs,
					     const struct n1x_omc_m2m_step *wsteps,
					     u32 nwsteps, u32 *wk,
					     u64 *cur_in, bool *wpe_int_inited)
{
	bool with_wpe = (wpe_base != 0U) && (*wk < nwsteps);

	if (with_wpe)
		n1x_omc_emit_m2m_setup(b->cmds, &b->ncmds, &b->last_hi, wpe_base,
				       wjobs, &wsteps[*wk], cur_in, wpe_int_inited);

	gce_emit_clear_ev(b->cmds, &b->ncmds, GCE_EV_TRAW_THR0_DONE);
	if (dual_ltraw)
		gce_emit_clear_ev(b->cmds, &b->ncmds, GCE_EV_LTRAW_THR0_DONE);
	if (with_wpe)
		gce_emit_clear_ev(b->cmds, &b->ncmds, wpe_ev);

	gce_emit_write(b->cmds, &b->ncmds, &b->last_hi, 0x34700000U, 0x1U);
	if (dual_ltraw)
		gce_emit_write(b->cmds, &b->ncmds, &b->last_hi, 0x34040000U, 0x1U);
	if (with_wpe)
		gce_emit_write(b->cmds, &b->ncmds, &b->last_hi, wpe_base + 0x00a8U, 0x1U);

	gce_emit_wfe(b->cmds, &b->ncmds, GCE_EV_TRAW_THR0_DONE);
	if (dual_ltraw)
		gce_emit_wfe(b->cmds, &b->ncmds, GCE_EV_LTRAW_THR0_DONE);
	if (with_wpe) {
		gce_emit_wfe(b->cmds, &b->ncmds, wpe_ev);
		(*wk)++;
	}
}

/* Concurrent 4-engine Pass-2 prep batch: OMC_TNR + OMC_LITE + TRAW + LTRAW */
static noinline int n1x_omc_traw_run_prep(struct n1x_cam_dev *cam,
					  u64 prev_iova, u32 w, u32 h,
					  bool do_ds_prev,
					  bool do_f3, bool do_f4, bool do_f5, bool do_f6,
					  bool do_conf,
					  const struct n1x_omc_m2m_job *wjobs, u32 nwjobs,
					  u64 *ext_cmds, u32 *ext_ncmds, u32 *ext_last_hi)
{
	u32 mv_slot = cam->me_last_slot & 1U;
	u64 mv0_iova = IMGSYS_ME_WORK_IOVA + (mv_slot ? ME_OFF_MV_L0_1 : ME_OFF_MV_L0_0);
	u64 warped_f0_iova = IMGSYS_WPE_OUT_IOVA;
	u32 in_stride = ALIGN((w * 5U) / 4U, 16U);
	u64 prev_ysz = (u64)in_stride * h;
	bool ds4_mode = n1x_mcnr_is_ds4(w, h);
	u32 ds_div = ds4_mode ? 4U : 2U;
	u32 f1_w = n1x_mcnr_div_even(w, ds_div),    f1_h = n1x_mcnr_div_even(h, ds_div);
	u32 f2_w = n1x_mcnr_div_even(f1_w, ds_div), f2_h = n1x_mcnr_div_even(f1_h, ds_div);
	u32 f3_w = n1x_mcnr_div_even(f2_w, ds_div), f3_h = n1x_mcnr_div_even(f2_h, ds_div);
	u32 f4_w = ds4_mode ? 0U : n1x_mcnr_div_even(f3_w, 2U);
	u32 f4_h = ds4_mode ? 0U : n1x_mcnr_div_even(f3_h, 2U);
	u32 f5_w = ds4_mode ? 0U : n1x_mcnr_div_even(f4_w, 2U);
	u32 f5_h = ds4_mode ? 0U : n1x_mcnr_div_even(f4_h, 2U);
	u32 f6_w = ds4_mode ? 0U : n1x_mcnr_div_even(f5_w, 2U);
	u32 f6_h = ds4_mode ? 0U : n1x_mcnr_div_even(f5_h, 2U);
	bool pyr_10b = cam->pyr_10b;
	bool f4_10b  = cam->pyr_f4_10b;
	bool f5_10b  = cam->pyr_f5_10b;
	bool f6_10b  = cam->pyr_f6_10b;
	u32 f1_st = pyr_10b ? ALIGN((f1_w * 5U) / 4U, 16U) : ALIGN(f1_w, 16U);
	u32 f2_st = pyr_10b ? ALIGN((f2_w * 5U) / 4U, 16U) : ALIGN(f2_w, 16U);
	u32 f3_st = pyr_10b ? ALIGN((f3_w * 5U) / 4U, 16U) : ALIGN(f3_w, 16U);
	u32 f4_st = f4_10b  ? ALIGN((f4_w * 5U) / 4U, 16U) : ALIGN(f4_w, 16U);
	u32 f5_st = f5_10b  ? ALIGN((f5_w * 5U) / 4U, 16U) : ALIGN(f5_w, 16U);
	u32 f6_st = f6_10b  ? ALIGN((f6_w * 5U) / 4U, 16U) : ALIGN(f6_w, 16U);
	u64 f1_p_iova = IMGSYS_F1_OUT1_IOVA;
	u64 f2_p_iova = IMGSYS_F2_OUT1_IOVA;
	u64 f3_p_iova = IMGSYS_F3_OUT1_IOVA;
	u64 f4_p_iova = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_F4_OUT_1;
	u64 f5_p_iova = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_F5_OUT_1;
	u64 f6_p_iova = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_F6_P;
	bool use_lite = READ_ONCE(omc_lite_en);
	bool use_dual_traw = READ_ONCE(ltraw_en);
	u32 wpe_base = use_lite ? 0x34640000U : 0x34540000U;
	u32 wpe_ev   = use_lite ? GCE_EV_OMC_LITE_THR0 : GCE_EV_OMC_TNR_THR0;
	struct n1x_omc_m2m_step wsteps[16];
	u16 udesc_bytes[8];
	u16 uend_x[8];
	u32 nusteps = 0U, uk = 0U, nwsteps = 0U, wk = 0U, omc_done_x = 0U;
	u16 tx[8], tw[8];
	u32 nst = 0U, f0_sm = BIT(0), fk = 0U;
	u32 conf_w = cam->me_l0_w >> 2;
	u32 conf_h = cam->me_l0_h >> 2;
	u64 conf_iova = IMGSYS_ME_WORK_IOVA + ME_OFF_CONF;
	struct { u16 w, h; u32 off; } cact[4];
	u32 nconf = 0U, ck = 0U;
	u64 wpe_cur_in = ~0ULL;
	bool u_int_inited = false, wpe_int_inited = false;
	u32 j, s, i;
	struct n1x_traw_batch batch;
	ktime_t t0;
	int ret;

	if (!cam->wpe_mapped || !cam->wpe_cq_cpu || !cam->traw_mapped || !cam->traw_cq_cpu ||
	    !cam->gce_cmd_cpu || !cam->gce_domain || !cam->me_valid ||
	    cam->me_l0_w < 8U || cam->me_l0_h < 8U || (do_ds_prev && !cam->wpe_out_cpu))
		return -ENODEV;
	if (!do_ds_prev && !do_conf && !nwjobs)
		return 0;

	/* 1. Pre-build OMC_TNR warped-history pyramid 10b U02A stripe CQs in lower 64 KB (slots 0..7) */
	if (do_ds_prev) {
		struct n1x_omc_m2m_job ujob = {
			.in_iova  = prev_iova,
			.out_iova = warped_f0_iova,
			.w        = w,
			.h        = h,
			.is_u02a  = true,
		};
		u32 base_sw, sx = 0U;

		nusteps = DIV_ROUND_UP(w, 512U);
		if (nusteps > 8U)
			return -ENOSPC;
		for (s = 0U; s < nusteps; s++) {
			u32 s_x0 = s * 512U;
			u32 s_w = min_t(u32, 512U, w - s_x0);

			udesc_bytes[s] = (u16)n1x_omc_build_m2m_stripe(cam, 96U + s, &ujob,
								       nusteps, s_x0, s_w,
								       cam->me_l0_w, cam->me_l0_h);
			uend_x[s] = (u16)(s_x0 + s_w);
		}

		/* Plan TRAW(+LTRAW) F0_P -> F1_P[/F2_P] stripes matching n1x_traw_run_ds_prev */
		if (w <= 800U) {
			nst = 1U;
			base_sw = w;
			f0_sm = BIT(0) | BIT(1) | (do_f3 ? BIT(2) : 0U);
		} else if (ds4_mode) {
			if (((w & 511U) == 0U || (w & 511U) >= 256U) &&
			    DIV_ROUND_UP(w, 512U) <= 8U) {
				base_sw = 512U;
				nst = DIV_ROUND_UP(w, 512U);
			} else {
				base_sw = 768U;
				nst = DIV_ROUND_UP(w, 768U);
			}
			f0_sm = BIT(0);
		} else {
			if (pyr_10b) {
				if (w <= 1280U) {
					nst = 2U;
					base_sw = 512U;
				} else if (w <= 1792U) {
					nst = 3U;
					base_sw = 512U;
				} else {
					nst = DIV_ROUND_UP(w, 768U);
					base_sw = 768U;
				}
			} else {
				nst = DIV_ROUND_UP(w, 800U);
				base_sw = (w / nst) & ~63U;
			}
			f0_sm = BIT(0) | BIT(1);
		}
		for (s = 0U; s < nst; s++) {
			u32 sw = (s == nst - 1U) ? (w - sx) : base_sw;

			tx[s] = (u16)sx;
			tw[s] = (u16)sw;
			sx += sw;
		}
	}

	/* 2. Pre-build OMC_LITE weight-map warp GREY stripe CQs in upper 64 KB (slots 16..31) */
	for (j = 0U; j < nwjobs; j++) {
		u32 n_st = DIV_ROUND_UP(wjobs[j].w, 512U);

		if (nwsteps + n_st > 16U)
			return -ENOSPC;
		for (s = 0U; s < n_st; s++, nwsteps++) {
			u32 s_x0 = s * 512U;
			u32 s_w = min_t(u32, 512U, wjobs[j].w - s_x0);
			u32 mslot = 112U + nwsteps;

			wsteps[nwsteps].job_idx    = (u8)j;
			wsteps[nwsteps].slot       = (u8)mslot;
			wsteps[nwsteps].desc_bytes = (u16)n1x_omc_build_m2m_stripe(cam, mslot, &wjobs[j],
										   n_st, s_x0, s_w,
										   cam->me_l0_w, cam->me_l0_h);
		}
	}

	/* 3. Collect confidence downscale jobs (ready at omc_done_x == 0, hidden behind stripe 0!) */
	if (do_conf) {
		const struct { bool en; u32 w, h, off; } cjobs[4] = {
			{ do_f3, f3_w, f3_h, MCNR_OFF_CONF_F3 },
			{ do_f4, f4_w, f4_h, MCNR_OFF_CONF_F4 },
			{ do_f5, f5_w, f5_h, MCNR_OFF_CONF_F5 },
			{ do_f6, f6_w, f6_h, MCNR_OFF_CONF_F6 },
		};

		for (i = 0U; i < 4U; i++) {
			if (cjobs[i].en && cjobs[i].w >= 20U && cjobs[i].h >= 12U &&
			    (cjobs[i].w < conf_w || cjobs[i].h < conf_h)) {
				cact[nconf].w   = (u16)cjobs[i].w;
				cact[nconf].h   = (u16)cjobs[i].h;
				cact[nconf].off = cjobs[i].off;
				nconf++;
			}
		}
	}

	t0 = ktime_get();
	n1x_traw_batch_init(cam, &batch);
	if (ext_cmds && ext_ncmds && ext_last_hi) {
		batch.cmds = ext_cmds;
		batch.ncmds = *ext_ncmds;
		batch.last_hi = *ext_last_hi;
	}
	batch.slot = 16U; /* Upper 128 KB of TRAW_CQ (disjoint from Batch-1 TRAW slots 0..15!) */
	batch.f3_override_iova = f3_p_iova;
	batch.defer_start = true;

	/* Unmask IMGSYS_MAIN + PD 11 (OMC_TNR) + PD 12 (OMC_LITE) clock gates */
	gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34780008U, 0xffffffffU);
	gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34000008U, 0xffffffffU);
	gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34000058U, 0xffffffffU);
	gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x3400004cU, 0x0U);
	if (do_ds_prev || (!use_lite && nwsteps > 0U)) {
		gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34500008U, 0xffffffffU);
		gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34520008U, 0xffffffffU);
		if (!cam->wpe_inited) {
			for (i = 0U; i < ARRAY_SIZE(omc_init_tbl); i++)
				gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi,
					       0x34540000U + omc_init_tbl[i].off,
					       omc_init_tbl[i].val);
			gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34540c00U, 0x000c0000U);
		}
		gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34540014U, 0x80000000U);
		gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x345400c8U, 0x80000000U);
		gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34540400U, lower_32_bits(mv0_iova));
		gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34540404U, upper_32_bits(mv0_iova));
		if (do_ds_prev) {
			gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34540b4cU, lower_32_bits(prev_iova));
			gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34540b50U, upper_32_bits(prev_iova));
			gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34540b60U, lower_32_bits(prev_iova + prev_ysz));
			gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34540b64U, upper_32_bits(prev_iova + prev_ysz));
			gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34540500U, lower_32_bits(warped_f0_iova));
			gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34540504U, upper_32_bits(warped_f0_iova));
			gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x345405c0U, lower_32_bits(warped_f0_iova + prev_ysz));
			gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x345405c4U, upper_32_bits(warped_f0_iova + prev_ysz));
		}
	}
	if (use_lite && nwsteps > 0U) {
		gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34600008U, 0xffffffffU);
		gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34620008U, 0xffffffffU);
		if (!cam->omc_lite_inited) {
			for (i = 0U; i < ARRAY_SIZE(omc_init_tbl); i++)
				gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi,
					       0x34640000U + omc_init_tbl[i].off,
					       omc_init_tbl[i].val);
			gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34640c00U, 0x000c0000U);
		}
		gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34640014U, 0x80000000U);
		gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x346400c8U, 0x80000000U);
		gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34640400U, lower_32_bits(mv0_iova));
		gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34640404U, upper_32_bits(mv0_iova));
	}

	/*
	 * Phase 1: 4-engine pipelined execution in GCE0:
	 * OMC_TNR (U02A) || OMC_LITE (WPE_W) || TRAW + LTRAW (CONF + completed WPE_OUT stripes)
	 */
	while (uk < nusteps || fk < nst || ck < nconf) {
		bool run_u = (uk < nusteps);
		bool run_w = (wk < nwsteps) && (use_lite || !run_u);
		bool run_traw = false, run_ltraw = false;

		if (fk < nst && omc_done_x >= (u32)tx[fk] + tw[fk]) {
			bool dual = use_dual_traw && (fk + 1U < nst) &&
				    (omc_done_x >= (u32)tx[fk + 1U] + tw[fk + 1U]);
			u32 np = dual ? 2U : 1U, p;

			for (p = 0U; p < np; p++) {
				u32 idx = fk + p;
				u32 sx0 = tx[idx], sw = tw[idx];
				u32 sx_b = (sx0 * 5U) / 4U;
				u32 f1_sw = (idx == nst - 1U) ?
					    (f1_w - (ds4_mode ? (sx0 >> 2) : (sx0 >> 1))) :
					    (ds4_mode ? (sw >> 2) : (sw >> 1));
				u32 f2_sw = ds4_mode ? f2_w :
					    ((idx == nst - 1U) ? (f2_w - (sx0 >> 2)) : (sw >> 2));
				u32 f1_x = pyr_10b ?
					   (((ds4_mode ? (sx0 >> 2) : (sx0 >> 1)) * 5U) / 4U) :
					   (ds4_mode ? (sx0 >> 2) : (sx0 >> 1));
				u32 f2_x = ds4_mode ? 0U :
					   (pyr_10b ? (((sx0 >> 2) * 5U) / 4U) : (sx0 >> 2));

				n1x_traw_append_pass(cam, &batch,
						     warped_f0_iova + sx_b,
						     warped_f0_iova + prev_ysz + sx_b,
						     sw, h, in_stride, true, pyr_10b, pyr_10b,
						     f0_sm | (p ? TRAW_MASK_LTRAW : 0U), 0ULL,
						     f1_p_iova, f1_x, f1_st, f1_sw, f1_h,
						     f2_p_iova, f2_x, f2_st, f2_sw, f2_h,
						     0U, f3_st, f3_w, f3_h,
						     0U, 64U, 64U, 64U);
			}
			run_traw = true;
			run_ltraw = dual;
			fk += np;
		} else if (ck < nconf) {
			n1x_traw_append_pass(cam, &batch, conf_iova, conf_iova,
					     conf_w, conf_h, conf_w, false, false, false,
					     BIT(3), IMGSYS_MCNR_AUX_IOVA + cact[ck].off,
					     f1_p_iova, 0U, f1_st, f1_w, f1_h,
					     f2_p_iova, 0U, f2_st, f2_w, f2_h,
					     0U, f3_st, f3_w, f3_h,
					     0U, ALIGN((u32)cact[ck].w, 16U), cact[ck].w, cact[ck].h);
			run_traw = true;
			ck++;
		}

		if (run_u) {
			u64 ucq_iova = IMGSYS_WPE_CQ_IOVA + (u64)(96U + uk) * 0x1000ULL;

			if (!u_int_inited) {
				gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x3454001cU, 0xffffffffU);
				gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x345400d8U, 0xffffffffU);
				gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x345400e0U, 0xffffffffU);
				gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x345400e8U, 0xffffffffU);
				u_int_inited = true;
			}
			gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34540c48U, 0x11U);
			gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34540c4cU, lower_32_bits(ucq_iova));
			gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34540c50U, upper_32_bits(ucq_iova));
			gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34540c54U, (u32)udesc_bytes[uk]);
		}
		if (run_w)
			n1x_omc_emit_m2m_setup(batch.cmds, &batch.ncmds, &batch.last_hi,
					       wpe_base, wjobs, &wsteps[wk],
					       &wpe_cur_in, &wpe_int_inited);

		if (run_traw)
			gce_emit_clear_ev(batch.cmds, &batch.ncmds, GCE_EV_TRAW_THR0_DONE);
		if (run_ltraw)
			gce_emit_clear_ev(batch.cmds, &batch.ncmds, GCE_EV_LTRAW_THR0_DONE);
		if (run_u)
			gce_emit_clear_ev(batch.cmds, &batch.ncmds, GCE_EV_OMC_TNR_THR0);
		if (run_w)
			gce_emit_clear_ev(batch.cmds, &batch.ncmds, wpe_ev);

		if (run_traw)
			gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34700000U, 0x1U);
		if (run_ltraw)
			gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x34040000U, 0x1U);
		if (run_u)
			gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, 0x345400a8U, 0x1U);
		if (run_w)
			gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, wpe_base + 0x00a8U, 0x1U);

		if (run_u) {
			gce_emit_wfe(batch.cmds, &batch.ncmds, GCE_EV_OMC_TNR_THR0);
			omc_done_x = uend_x[uk];
			uk++;
		}
		if (run_traw)
			gce_emit_wfe(batch.cmds, &batch.ncmds, GCE_EV_TRAW_THR0_DONE);
		if (run_ltraw)
			gce_emit_wfe(batch.cmds, &batch.ncmds, GCE_EV_LTRAW_THR0_DONE);
		if (run_w) {
			gce_emit_wfe(batch.cmds, &batch.ncmds, wpe_ev);
			wk++;
		}
	}

	/* Phase 2: Remaining DS_PREV pyramid scales F2_P..F6_P || concurrent OMC_LITE WPE_W */
	if (do_ds_prev) {
		if (ds4_mode) {
			u64 f1_ysz = (u64)f1_st * f1_h;
			u32 f1_s0 = 512U;
			u32 f1_s0_b = pyr_10b ? ((f1_s0 * 5U) / 4U) : f1_s0;
			u32 f2_x1_b = pyr_10b ? (((f1_s0 >> 2) * 5U) / 4U) : (f1_s0 >> 2);

			n1x_traw_append_pass(cam, &batch, f1_p_iova, f1_p_iova + f1_ysz,
					     f1_s0, f1_h, f1_st, pyr_10b, pyr_10b, false,
					     BIT(0), 0ULL,
					     f2_p_iova, 0U, f2_st, f1_s0 >> 2, f2_h,
					     f2_p_iova, 0U, f2_st, f2_w, f2_h,
					     0U, f3_st, f3_w, f3_h,
					     0U, 64U, 64U, 64U);
			if (use_dual_traw) {
				n1x_traw_append_pass(cam, &batch, f1_p_iova + f1_s0_b,
						     f1_p_iova + f1_ysz + f1_s0_b,
						     f1_w - f1_s0, f1_h, f1_st, pyr_10b, pyr_10b, false,
						     BIT(0) | TRAW_MASK_LTRAW, 0ULL,
						     f2_p_iova, f2_x1_b, f2_st, f2_w - (f1_s0 >> 2), f2_h,
						     f2_p_iova, 0U, f2_st, f2_w, f2_h,
						     0U, f3_st, f3_w, f3_h,
						     0U, 64U, 64U, 64U);
				n1x_prep_finish_traw_step(&batch, true, wpe_base, wpe_ev,
							  wjobs, wsteps, nwsteps, &wk,
							  &wpe_cur_in, &wpe_int_inited);
			} else {
				n1x_prep_finish_traw_step(&batch, false, wpe_base, wpe_ev,
							  wjobs, wsteps, nwsteps, &wk,
							  &wpe_cur_in, &wpe_int_inited);
				n1x_traw_append_pass(cam, &batch, f1_p_iova + f1_s0_b,
						     f1_p_iova + f1_ysz + f1_s0_b,
						     f1_w - f1_s0, f1_h, f1_st, pyr_10b, pyr_10b, false,
						     BIT(0), 0ULL,
						     f2_p_iova, f2_x1_b, f2_st, f2_w - (f1_s0 >> 2), f2_h,
						     f2_p_iova, 0U, f2_st, f2_w, f2_h,
						     0U, f3_st, f3_w, f3_h,
						     0U, 64U, 64U, 64U);
				n1x_prep_finish_traw_step(&batch, false, wpe_base, wpe_ev,
							  wjobs, wsteps, nwsteps, &wk,
							  &wpe_cur_in, &wpe_int_inited);
			}
			if (do_f3) {
				n1x_traw_append_pass(cam, &batch, f2_p_iova,
						     f2_p_iova + (u64)f2_st * f2_h,
						     f2_w, f2_h, f2_st, pyr_10b, pyr_10b, false,
						     BIT(0), 0ULL,
						     f3_p_iova, 0U, f3_st, f3_w, f3_h,
						     f2_p_iova, 0U, f2_st, f2_w, f2_h,
						     0U, f3_st, f3_w, f3_h,
						     0U, 64U, 64U, 64U);
				n1x_prep_finish_traw_step(&batch, false, wpe_base, wpe_ev,
							  wjobs, wsteps, nwsteps, &wk,
							  &wpe_cur_in, &wpe_int_inited);
			}
		} else if (w > 800U && do_f3 && f2_w >= 160U && f2_h >= 96U) {
			u64 f2_ysz = (u64)f2_st * f2_h;
			bool f4_p_done = false;

			if (f2_w <= 800U) {
				u32 sm = BIT(0) | (do_f4 ? BIT(1) : 0U);

				n1x_traw_append_pass(cam, &batch, f2_p_iova, f2_p_iova + f2_ysz,
						     f2_w, f2_h, f2_st, pyr_10b, pyr_10b, f4_10b,
						     sm, 0ULL,
						     f3_p_iova, 0U, f3_st, f3_w, f3_h,
						     f4_p_iova, 0U, f4_st, f4_w, f4_h,
						     0U, f3_st, f3_w, f3_h,
						     0U, 64U, 64U, 64U);
				n1x_prep_finish_traw_step(&batch, false, wpe_base, wpe_ev,
							  wjobs, wsteps, nwsteps, &wk,
							  &wpe_cur_in, &wpe_int_inited);
				f4_p_done = do_f4;
			} else {
				u32 f2_s0 = 512U;
				u32 f2_s0_b = pyr_10b ? ((f2_s0 * 5U) / 4U) : f2_s0;
				u32 f3_x1_b = pyr_10b ? (((f2_s0 >> 1) * 5U) / 4U) : (f2_s0 >> 1);

				n1x_traw_append_pass(cam, &batch, f2_p_iova, f2_p_iova + f2_ysz,
						     f2_s0, f2_h, f2_st, pyr_10b, pyr_10b, false,
						     BIT(0), 0ULL,
						     f3_p_iova, 0U, f3_st, f2_s0 >> 1, f3_h,
						     f2_p_iova, 0U, f2_st, f2_w, f2_h,
						     0U, f3_st, f3_w, f3_h,
						     0U, 64U, 64U, 64U);
				if (use_dual_traw) {
					n1x_traw_append_pass(cam, &batch, f2_p_iova + f2_s0_b,
							     f2_p_iova + f2_ysz + f2_s0_b,
							     f2_w - f2_s0, f2_h, f2_st, pyr_10b, pyr_10b, false,
							     BIT(0) | TRAW_MASK_LTRAW, 0ULL,
							     f3_p_iova, f3_x1_b, f3_st, f3_w - (f2_s0 >> 1), f3_h,
							     f2_p_iova, 0U, f2_st, f2_w, f2_h,
							     0U, f3_st, f3_w, f3_h,
							     0U, 64U, 64U, 64U);
					n1x_prep_finish_traw_step(&batch, true, wpe_base, wpe_ev,
								  wjobs, wsteps, nwsteps, &wk,
								  &wpe_cur_in, &wpe_int_inited);
				} else {
					n1x_prep_finish_traw_step(&batch, false, wpe_base, wpe_ev,
								  wjobs, wsteps, nwsteps, &wk,
								  &wpe_cur_in, &wpe_int_inited);
					n1x_traw_append_pass(cam, &batch, f2_p_iova + f2_s0_b,
							     f2_p_iova + f2_ysz + f2_s0_b,
							     f2_w - f2_s0, f2_h, f2_st, pyr_10b, pyr_10b, false,
							     BIT(0), 0ULL,
							     f3_p_iova, f3_x1_b, f3_st, f3_w - (f2_s0 >> 1), f3_h,
							     f2_p_iova, 0U, f2_st, f2_w, f2_h,
							     0U, f3_st, f3_w, f3_h,
							     0U, 64U, 64U, 64U);
					n1x_prep_finish_traw_step(&batch, false, wpe_base, wpe_ev,
								  wjobs, wsteps, nwsteps, &wk,
								  &wpe_cur_in, &wpe_int_inited);
				}
				if (do_f4 && f3_w <= 800U) {
					n1x_traw_append_pass(cam, &batch, f3_p_iova,
							     f3_p_iova + (u64)f3_st * f3_h,
							     f3_w, f3_h, f3_st, pyr_10b, f4_10b, false,
							     BIT(0), 0ULL,
							     f4_p_iova, 0U, f4_st, f4_w, f4_h,
							     f2_p_iova, 0U, f2_st, f2_w, f2_h,
							     0U, f3_st, f3_w, f3_h,
							     0U, 64U, 64U, 64U);
					n1x_prep_finish_traw_step(&batch, false, wpe_base, wpe_ev,
								  wjobs, wsteps, nwsteps, &wk,
								  &wpe_cur_in, &wpe_int_inited);
					f4_p_done = true;
				}
			}
			if (f4_p_done && do_f5) {
				u32 sm = BIT(0) | (do_f6 ? BIT(1) : 0U);

				n1x_traw_append_pass(cam, &batch, f4_p_iova,
						     f4_p_iova + (u64)f4_st * f4_h,
						     f4_w, f4_h, f4_st, f4_10b, f5_10b, f6_10b,
						     sm, 0ULL,
						     f5_p_iova, 0U, f5_st, f5_w, f5_h,
						     f6_p_iova, 0U, f6_st, f6_w, f6_h,
						     0U, f3_st, f3_w, f3_h,
						     0U, 64U, 64U, 64U);
				n1x_prep_finish_traw_step(&batch, false, wpe_base, wpe_ev,
							  wjobs, wsteps, nwsteps, &wk,
							  &wpe_cur_in, &wpe_int_inited);
			}
		} else if (w <= 800U && do_f3 && do_f4) {
			u32 sm4 = BIT(0) | (do_f5 ? BIT(1) : 0U);

			n1x_traw_append_pass(cam, &batch, f3_p_iova,
					     f3_p_iova + (u64)f3_st * f3_h,
					     f3_w, f3_h, f3_st, pyr_10b, f4_10b, f5_10b,
					     sm4, 0ULL,
					     f4_p_iova, 0U, f4_st, f4_w, f4_h,
					     f5_p_iova, 0U, f5_st, f5_w, f5_h,
					     0U, f3_st, f3_w, f3_h,
					     0U, 64U, 64U, 64U);
			n1x_prep_finish_traw_step(&batch, false, wpe_base, wpe_ev,
						  wjobs, wsteps, nwsteps, &wk,
						  &wpe_cur_in, &wpe_int_inited);
		}
	}

	/* Phase 3: Drain any remaining weight-map warp stripes */
	for (; wk < nwsteps; wk++) {
		n1x_omc_emit_m2m_setup(batch.cmds, &batch.ncmds, &batch.last_hi,
				       wpe_base, wjobs, &wsteps[wk], &wpe_cur_in, &wpe_int_inited);
		gce_emit_clear_ev(batch.cmds, &batch.ncmds, wpe_ev);
		gce_emit_write(batch.cmds, &batch.ncmds, &batch.last_hi, wpe_base + 0x00a8U, 0x1U);
		gce_emit_wfe(batch.cmds, &batch.ncmds, wpe_ev);
	}

	if (ext_cmds && ext_ncmds && ext_last_hi) {
		*ext_ncmds = batch.ncmds;
		*ext_last_hi = batch.last_hi;
		if (do_ds_prev || (!use_lite && nwsteps > 0U)) {
			cam->wpe_inited = true;
			cam->wpe_valid = true;
		}
		if (use_lite && nwsteps > 0U) {
			cam->omc_lite_inited = true;
			cam->wpe_valid = true;
		}
		return 0;
	}

	ret = n1x_traw_batch_flush(cam, &batch);
	if (ret) {
		pr_err_ratelimited(DRV_NAME ": OMC+TRAW prep %ux%u (dsp=%d conf=%d wsteps=%u lite=%d) failed: %d (%lldus)\n",
				   w, h, do_ds_prev ? 1 : 0, do_conf ? 1 : 0, nwsteps,
				   use_lite ? 1 : 0, ret, ktime_us_delta(ktime_get(), t0));
	} else {
		if (do_ds_prev || (!use_lite && nwsteps > 0U)) {
			cam->wpe_inited = true;
			cam->wpe_valid = true;
		}
		if (use_lite && nwsteps > 0U) {
			cam->omc_lite_inited = true;
			cam->wpe_valid = true;
		}
		if (cam->wpe_log_cnt < 3U) {
			pr_debug(DRV_NAME ": 4-engine OMC_TNR+OMC_LITE+TRAW+LTRAW prep OK %ux%u (dsp=%d conf=%d usteps=%u wsteps=%u lite=%d ltraw=%d) dt=%lldus\n",
				 w, h, do_ds_prev ? 1 : 0, do_conf ? 1 : 0, nusteps, nwsteps,
				 use_lite ? 1 : 0, use_dual_traw ? 1 : 0,
				 ktime_us_delta(ktime_get(), t0));
			cam->wpe_log_cnt++;
		}
	}
	return ret;
}

/*
 * Execute a batch of standalone OMC_TNR M2M jobs (warped-history pyramid 'U02A' +
 * weight-map warp 'GREY' across F0..F5) in ONE GCE0 submission.
 */
static inline void n1x_omc_add_job(struct n1x_omc_m2m_job *jobs, u32 *njobs,
				   u64 in_iova, u64 out_iova,
				   u32 w, u32 h, bool is_u02a)
{
	struct n1x_omc_m2m_job *j = &jobs[(*njobs)++];

	j->in_iova  = in_iova;
	j->out_iova = out_iova;
	j->w        = w;
	j->h        = h;
	j->is_u02a  = is_u02a;
}

static noinline int n1x_omc_run_m2m_batch(struct n1x_cam_dev *cam,
				 const struct n1x_omc_m2m_job *jobs,
				 u32 njobs)
{
	u32 mv_slot = cam->me_last_slot & 1U;
	u64 mv0_iova = IMGSYS_ME_WORK_IOVA + (mv_slot ? ME_OFF_MV_L0_1 : ME_OFF_MV_L0_0);
	u64 *cmds = (u64 *)cam->gce_cmd_cpu;
	u32 ncmds = 0U, last_hi = 0xffffffffU, slot = 0U, j, s, i;
	int ret;

	if (!njobs || njobs > 8U)
		return -EINVAL;
	if (!cam->wpe_mapped || !cam->wpe_cq_cpu || !cam->gce_cmd_cpu || !cam->gce_domain ||
	    !cam->me_valid || cam->me_l0_w < 8U || cam->me_l0_h < 8U)
		return -ENODEV;

	gce_emit_write(cmds, &ncmds, &last_hi, 0x34780008U, 0xffffffffU);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34000008U, 0xffffffffU);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34000058U, 0xffffffffU);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34500008U, 0xffffffffU);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34520008U, 0xffffffffU);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x3400004cU, 0x0U);
	if (!cam->wpe_inited) {
		for (i = 0U; i < ARRAY_SIZE(omc_init_tbl); i++)
			gce_emit_write(cmds, &ncmds, &last_hi,
				       0x34540000U + omc_init_tbl[i].off,
				       omc_init_tbl[i].val);
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34540c00U, 0x000c0000U);
	}
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34540014U, 0x80000000U);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x345400c8U, 0x80000000U);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34540400U, lower_32_bits(mv0_iova));
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34540404U, upper_32_bits(mv0_iova));

	for (j = 0U; j < njobs; j++) {
		u32 n_stripes = DIV_ROUND_UP(jobs[j].w, 512U);
		u32 xbytes = jobs[j].is_u02a ? ((jobs[j].w * 5U) / 4U) : jobs[j].w;
		u64 y_sz = (u64)ALIGN(xbytes, 16U) * jobs[j].h;

		if (slot + n_stripes > 32U)
			return -ENOSPC;

		gce_emit_write(cmds, &ncmds, &last_hi, 0x34540b4cU, lower_32_bits(jobs[j].in_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34540b50U, upper_32_bits(jobs[j].in_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34540500U, lower_32_bits(jobs[j].out_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34540504U, upper_32_bits(jobs[j].out_iova));
		if (jobs[j].is_u02a) {
			gce_emit_write(cmds, &ncmds, &last_hi, 0x34540b60U, lower_32_bits(jobs[j].in_iova + y_sz));
			gce_emit_write(cmds, &ncmds, &last_hi, 0x34540b64U, upper_32_bits(jobs[j].in_iova + y_sz));
			gce_emit_write(cmds, &ncmds, &last_hi, 0x345405c0U, lower_32_bits(jobs[j].out_iova + y_sz));
			gce_emit_write(cmds, &ncmds, &last_hi, 0x345405c4U, upper_32_bits(jobs[j].out_iova + y_sz));
		}

		for (s = 0U; s < n_stripes; s++, slot++) {
			u32 s_x0 = s * 512U;
			u32 s_w = min_t(u32, 512U, jobs[j].w - s_x0);
			u64 omc_cq_iova = IMGSYS_WPE_CQ_IOVA + (u64)slot * 0x1000ULL;
			u32 desc_bytes = n1x_omc_build_m2m_stripe(cam, slot, &jobs[j],
								  n_stripes, s_x0, s_w,
								  cam->me_l0_w, cam->me_l0_h);

			gce_emit_write(cmds, &ncmds, &last_hi, 0x3454001cU, 0xffffffffU);
			gce_emit_write(cmds, &ncmds, &last_hi, 0x345400d8U, 0xffffffffU);
			gce_emit_write(cmds, &ncmds, &last_hi, 0x345400e0U, 0xffffffffU);
			gce_emit_write(cmds, &ncmds, &last_hi, 0x345400e8U, 0xffffffffU);
			gce_emit_write(cmds, &ncmds, &last_hi, 0x34540c48U, 0x11U);
			gce_emit_write(cmds, &ncmds, &last_hi, 0x34540c4cU, lower_32_bits(omc_cq_iova));
			gce_emit_write(cmds, &ncmds, &last_hi, 0x34540c50U, upper_32_bits(omc_cq_iova));
			gce_emit_write(cmds, &ncmds, &last_hi, 0x34540c54U, desc_bytes);
			gce_emit_clear_ev(cmds, &ncmds, GCE_EV_OMC_TNR_THR0);
			gce_emit_write(cmds, &ncmds, &last_hi, 0x345400a8U, 0x1U);
			gce_emit_wfe(cmds, &ncmds, GCE_EV_OMC_TNR_THR0);
		}
	}
	wmb();
	gce_emit_eoc_jump(cmds, &ncmds);

	ret = n1x_gce_run_cmds(cam, cmds, ncmds);
	if (ret) {
		pr_err_ratelimited(DRV_NAME ": OMC_TNR M2M batch (%u jobs, %u stripes) failed: %d\n",
				   njobs, slot, ret);
	} else {
		cam->wpe_inited = true;
		cam->wpe_valid = true;
	}
	return ret;
}

/* Pass-2 WPE_EIS (0x34200000, PD 10, GCE ev 72) 4-tap Lanczos warp engine */
static const struct { u32 off; u32 val; } wpe_eis_init_tbl[] = {
	{ 0x0014U, 0x80000000U }, { 0x001cU, 0xffffffffU },
	{ 0x00c8U, 0x80000000U }, { 0x00d8U, 0xffffffffU },
	{ 0x00e0U, 0xffffffffU }, { 0x00e8U, 0xffffffffU },
	{ 0x0118U, 0x080a0a82U }, { 0x011cU, 0x00010010U },
	{ 0x0124U, 0x000c0002U },
	{ 0x0660U, 0x10000040U }, { 0x0664U, 0x10400040U }, { 0x0668U, 0x00400040U },
	{ 0x06e0U, 0x10000040U }, { 0x06e4U, 0x10400040U }, { 0x06e8U, 0x00400040U },
	{ 0x0760U, 0x10000040U }, { 0x0764U, 0x10400040U }, { 0x0768U, 0x00400040U },
	{ 0x07e0U, 0x10000040U }, { 0x07e4U, 0x10400040U }, { 0x07e8U, 0x00400040U },
	{ 0x08a0U, 0x10000040U }, { 0x08a4U, 0x10400040U }, { 0x08a8U, 0x00400040U },
	{ 0x0960U, 0x10000040U }, { 0x0964U, 0x10400040U }, { 0x0968U, 0x00400040U },
	{ 0x0a80U, 0x00000000U }, { 0x0e60U, 0x80000000U },
	{ 0x0c48U, 0x00000011U }, { 0x0c58U, 0x00000011U },
	{ 0x0c68U, 0x00000011U }, { 0x0c78U, 0x00000011U },
};

/* 65-phase 4-tap Lanczos PSP interpolation coefficients */
static const u32 wpe_eis_psp_lut[33] = {
	0x03fe0400U, 0x03eb03f6U, 0x03c703dbU, 0x039503b0U,
	0x03580378U, 0x03100335U, 0x02c002e9U, 0x026c0297U,
	0x02140240U, 0x01bb01e7U, 0x0164018fU, 0x01100139U,
	0x00c200e8U, 0x007c009eU, 0x0041005dU, 0x00120028U,
	0x3ff10000U, 0x3fd83fe4U, 0x3fc73fcfU, 0x3fbc3fc1U,
	0x3fb53fb8U, 0x3fb43fb4U, 0x3fb73fb5U, 0x3fbc3fb9U,
	0x3fc43fc0U, 0x3fce3fc9U, 0x3fd83fd3U, 0x3fe33fdeU,
	0x3fed3fe8U, 0x3ff63ff1U, 0x3ffc3ff9U, 0x3fff3ffeU,
	0x00000000U,
};

static void n1x_wpe_eis_update_grid(struct n1x_cam_dev *cam, u32 w, u32 h, int k1)
{
	const u32 wmap_w = 33U, wmap_h = 21U;
	const u32 wmap_stride = ALIGN(wmap_w * 4U, 16U); /* 144 B */
	const u32 mv_ref_w = 576U, mv_ref_h = 352U;
	u8 *wx_base, *wy_base;
	u32 gx, gy;

	if (cam->wpe_eis_w_cached == w && cam->wpe_eis_h_cached == h &&
	    cam->wpe_eis_k1_cached == k1)
		return;

	wx_base = cam->mcnr_aux_cpu + MCNR_OFF_WPE_WMAP_X;
	wy_base = cam->mcnr_aux_cpu + MCNR_OFF_WPE_WMAP_Y;
	memset(wx_base, 0, wmap_stride * wmap_h);
	memset(wy_base, 0, wmap_stride * wmap_h);
	if (k1 != 0) {
		s32 k1_clamped = clamp_t(s32, k1, -1024, 1024);

		for (gy = 0; gy < wmap_h; gy++) {
			s32 *rx = (s32 *)(wx_base + gy * wmap_stride);
			s32 *ry = (s32 *)(wy_base + gy * wmap_stride);
			s32 ny_q10 = ((s32)gy * 2048) / (s32)(wmap_h - 1U) - 1024;

			for (gx = 0; gx < wmap_w; gx++) {
				s32 nx_q10 = ((s32)gx * 2048) / (s32)(wmap_w - 1U) - 1024;
				s32 r2_q10 = (nx_q10 * nx_q10 + ny_q10 * ny_q10) >> 10;
				s64 scale = ((s64)k1_clamped * (s64)r2_q10) >> 12;

				rx[gx] = (s32)((scale * (s64)nx_q10 * (s64)(mv_ref_w / 2U)) >> 15);
				ry[gx] = (s32)((scale * (s64)ny_q10 * (s64)(mv_ref_h / 2U)) >> 15);
			}
		}
	}
	dma_wmb();
	cam->wpe_eis_w_cached = w;
	cam->wpe_eis_h_cached = h;
	cam->wpe_eis_k1_cached = k1;
}

/* Build one WPE_EIS -> DIP_A WIF_D1 Direct Link CQ stripe */
static u32 n1x_wpe_eis_build_dl_stripe(struct n1x_cam_dev *cam, u32 s, u32 n_stripes,
				       u32 w, u32 h, u32 in_x0, u32 in_w,
				       bool in_10b, u32 in_stride)
{
	const u32 wmap_w = 33U, wmap_h = 21U;
	const u32 veci_xbytes = ALIGN(wmap_w * 4U, 8U);   /* 136 B */
	const u32 wmap_stride = ALIGN(wmap_w * 4U, 16U);  /* 144 B */
	const u32 mv_ref_w = 576U, mv_ref_h = 352U;
	u64 cq_s_iova = IMGSYS_WPE_CQ_IOVA + 0x20000ULL + (u64)s * 0x2000ULL;
	u64 vreg_iova = cq_s_iova + 0x1000ULL;
	struct dip_cq_desc *descs = (struct dip_cq_desc *)((u8 *)cam->wpe_cq_cpu + 0x20000U + s * 0x2000U);
	u32 *vreg = (u32 *)((u8 *)cam->wpe_cq_cpu + 0x20000U + s * 0x2000U + 0x1000U);
	u32 vgen_step_h = (u32)(((u64)(wmap_w - 1U) << 24) / (u64)(w - 1U));
	u32 vgen_step_v = (u32)(((u64)(wmap_h - 1U) << 24) / (u64)(h - 1U));
	u32 v2m_step_h  = (u32)((((u64)(w - 1U) * 327680ULL) / (u64)(wmap_w - 1U) + 5ULL) / 10ULL);
	u32 v2m_step_v  = (u32)((((u64)(h - 1U) * 327680ULL) / (u64)(wmap_h - 1U) + 5ULL) / 10ULL);
	u32 v2m_rt_h    = (u32)((((u64)w * 640ULL) / (u64)mv_ref_w + 5ULL) / 10ULL);
	u32 v2m_rt_v    = (u32)((((u64)h * 640ULL) / (u64)mv_ref_h + 5ULL) / 10ULL);
	u64 u_start     = (u64)in_x0 * (u64)vgen_step_h;
	u32 tile_edge   = (n_stripes == 1U) ? 0xfU :
			  (0xcU | (s == 0U ? 0x1U : 0U) | (s == n_stripes - 1U ? 0x2U : 0U));
	u32 ndesc = 0, voff = 0;

	/* 1. WPE_TOP CTL_MOD_EN (0x0004) & CTL_DMA_EN (0x0008): mt8991 IMGSYS (BIT7 ispcrop | BIT19 dip_dl_en) */
	vreg[voff + 0] = 0x3808629cU; /* WPEO/WPEO2 crops OFF, ISPCROP + DIP_DL ON */
	vreg[voff + 1] = 0x00001b01U; /* cachi + veci/vec2i/sveci/svec2i (WPEO/WPEO2 OFF) */
	dip_cq_add(descs, &ndesc, 0x0004U, 2U, vreg_iova + voff * 4ULL);
	voff += 4U;

	/* 2. WPE_TOP CTL_CFG (0x000c) & CTL_FMT_SEL (0x0010): psp2dl_fmt=2 (YUV420 DL), cachi=U02A(0xa)/NV12(0x8) */
	vreg[voff + 0] = 0x30002012U;
	vreg[voff + 1] = in_10b ? 0x20200a43U : 0x20200843U;
	dip_cq_add(descs, &ndesc, 0x000cU, 2U, vreg_iova + voff * 4ULL);
	voff += 4U;

	vreg[voff] = tile_edge;
	dip_cq_add(descs, &ndesc, 0x01b0U, 1U, vreg_iova + voff * 4ULL);
	voff += 2U;

	/* 3. ISPCROP (0x0280, 2 regs — DIP_A WIF_D1) for DIP_A WIF_D1 stream [0..in_w-1] x [0..h-1] */
	vreg[voff + 0] = (in_w - 1U) << 16;
	vreg[voff + 1] = (h - 1U) << 16;
	dip_cq_add(descs, &ndesc, 0x0280U, 2U, vreg_iova + voff * 4ULL);
	voff += 2U;

	/* 4. VECI / VEC2I / SVECI / SVEC2I (33x21 MV2MAP grid) */
	vreg[voff + 0] = 0U;
	vreg[voff + 1] = 0U;
	vreg[voff + 2] = veci_xbytes - 1U;
	vreg[voff + 3] = wmap_h - 1U;
	vreg[voff + 4] = wmap_stride;
	vreg[voff + 5] = 0U;
	vreg[voff + 6] = 0x10000080U;
	dip_cq_add(descs, &ndesc, 0x0648U, 7U, vreg_iova + voff * 4ULL);
	dip_cq_add(descs, &ndesc, 0x06c8U, 7U, vreg_iova + voff * 4ULL);
	voff += 8U;

	vreg[voff + 0] = 0U;
	vreg[voff + 1] = 0U;
	vreg[voff + 2] = (veci_xbytes << 2) - 1U;
	vreg[voff + 3] = wmap_h - 1U;
	vreg[voff + 4] = wmap_stride;
	vreg[voff + 5] = 0U;
	vreg[voff + 6] = 0x10000080U;
	dip_cq_add(descs, &ndesc, 0x0488U, 7U, vreg_iova + voff * 4ULL);
	dip_cq_add(descs, &ndesc, 0x0748U, 7U, vreg_iova + voff * 4ULL);
	voff += 8U;

	/* 5. CACHI 2D texture input (10-bit U02A or 8-bit NV12 Pass-1 buffer) */
	vreg[voff + 0] = 0U;
	vreg[voff + 1] = 0U;
	vreg[voff + 2] = in_stride;
	dip_cq_add(descs, &ndesc, 0x0b54U, 3U, vreg_iova + voff * 4ULL);
	dip_cq_add(descs, &ndesc, 0x0b68U, 3U, vreg_iova + voff * 4ULL);
	voff += 4U;

	vreg[voff + 0] = 0U;
	vreg[voff + 1] = 0U;
	vreg[voff + 2] = 0U;
	dip_cq_add(descs, &ndesc, 0x0b90U, 3U, vreg_iova + voff * 4ULL);
	voff += 4U;

	vreg[voff + 0] = in_10b ? 0x200U : 0x100U;
	dip_cq_add(descs, &ndesc, 0x0b40U, 1U, vreg_iova + voff * 4ULL);
	vreg[voff + 1] = in_10b ? 0x42110000U : 0x40010000U;
	dip_cq_add(descs, &ndesc, 0x0b48U, 1U, vreg_iova + (voff + 1U) * 4ULL);
	vreg[voff + 2] = 0x000a0008U;
	dip_cq_add(descs, &ndesc, 0x0b8cU, 1U, vreg_iova + (voff + 2U) * 4ULL);
	vreg[voff + 3] = in_10b ? 0x000c0010U : 0x00080010U;
	dip_cq_add(descs, &ndesc, 0x0bc0U, 1U, vreg_iova + (voff + 3U) * 4ULL);
	vreg[voff + 4] = in_10b ? 0x000c0000U : 0x00080010U;
	dip_cq_add(descs, &ndesc, 0x0c00U, 1U, vreg_iova + (voff + 4U) * 4ULL);
	vreg[voff + 5] = 0U;
	dip_cq_add(descs, &ndesc, 0x0104U, 1U, vreg_iova + (voff + 5U) * 4ULL);
	vreg[voff + 6] = 2U;
	dip_cq_add(descs, &ndesc, 0x0ba0U, 1U, vreg_iova + (voff + 6U) * 4ULL);
	vreg[voff + 7] = 0x02000000U;
	vreg[voff + 8] = 0x00000002U;
	dip_cq_add(descs, &ndesc, 0x0eccU, 2U, vreg_iova + (voff + 7U) * 4ULL);
	voff += 10U;

	if (s == 0U) {
		memset(&vreg[voff], 0, 32U * sizeof(u32));
		dip_cq_add(descs, &ndesc, 0x0f10U, 2U, vreg_iova + voff * 4ULL);
		dip_cq_add(descs, &ndesc, 0x0f18U, 32U, vreg_iova + voff * 4ULL);
		dip_cq_add(descs, &ndesc, 0x0fb8U, 2U, vreg_iova + voff * 4ULL);
		voff += 32U;
	}

	/* 6. VGEN (0x0a00, 20 regs) covering DIP_A stripe [in_x0 .. in_x0 + in_w - 1] */
	memset(&vreg[voff], 0, 20U * sizeof(u32));
	vreg[voff + 0]  = 0x80000010U;
	vreg[voff + 1]  = (wmap_h << 16) | wmap_w;
	vreg[voff + 2]  = (h << 16) | in_w;
	vreg[voff + 3]  = vgen_step_h;
	vreg[voff + 4]  = vgen_step_v;
	vreg[voff + 5]  = (u32)(u_start >> 24);
	vreg[voff + 6]  = (u32)(u_start & 0xffffffU);
	vreg[voff + 9]  = 0x1000U;
	vreg[voff + 12] = (h << 16) | w;
	vreg[voff + 13] = 0x200U;
	vreg[voff + 14] = v2m_step_h;
	vreg[voff + 15] = v2m_step_v;
	vreg[voff + 16] = ((v2m_rt_v & 0xfffU) << 16) | (v2m_rt_h & 0xfffU);
	vreg[voff + 18] = in_x0 & 0xffffU;
	vreg[voff + 19] = 0x20U;
	dip_cq_add(descs, &ndesc, 0x0a00U, 20U, vreg_iova + voff * 4ULL);
	voff += 20U;

	if (s == 0U) {
		memset(&vreg[voff], 0, 7U * sizeof(u32));
		vreg[voff + 1] = 0x00000003U;
		dip_cq_add(descs, &ndesc, 0x0500U, 7U, vreg_iova + voff * 4ULL);
		voff += 8U;

		memcpy(&vreg[voff], wpe_eis_psp_lut, 33U * sizeof(u32));
		dip_cq_add(descs, &ndesc, 0x051cU, 33U, vreg_iova + voff * 4ULL);
		voff += 34U;
	}

	descs[ndesc].cmd = 0x1c000000U;
	descs[ndesc].iova_lo = 0U;
	descs[ndesc].iova_hi = 0U;
	ndesc++;
	return ndesc * sizeof(struct dip_cq_desc);
}

struct n1x_dip_mcnr_cfg {
	u8 scale_idx;   /* 0=F0, 1=F1, 2=F2, 3=F3, 4=F4, 5=F5, 6=F6(IDI) */
	u8 scale_total; /* 2=single-scale, 4..7=multi-scale MCNR */
	bool idi_mode;  /* true for F6 IDI (7th layer F6: NR3D TNR_D1 mode 6 -> IDI_OUT + TNRSO) */
	bool tnr_only;  /* true when msyuv_en=0: NR3D only -> IMG3O + TNRMO */
	bool msyuv_scale; /* true for active F1..F5: full MSYUV (SNRS+TNR+REC+SNR+EECNR, no TNC/ANS/PQDIP) */
	bool pq_only;   /* true for F0b: SNR + TNC (GTM+BCE+C3D) + EECNR + ANS -> final IMG3O */
	bool with_snrs; /* true on F0a: run SNRS_D1 alongside TNR_D1 before clean ref_out */
	u64 tnrwi_iova; /* 0 = use default F0 ping-pong */
	u64 tnrwo_iova; /* 0 = disable TNRWO (or default F0 ping-pong when !tnr_only) */
	u64 tnrci_iova; /* ME confidence map (Y8, HW-upscaled via 0x5280) -> TNRCI_D1 */
	u32 tnrci_w;
	u32 tnrci_h;
	u64 tnrmi_iova; /* lower-scale TNRMO (Y8, HW-upscaled via 0x51c0) -> TNRMI_D1 */
	u32 tnrmi_w;
	u32 tnrmi_h;
	u64 tnrvbi_iova;/* warp Valid Bit Image (WPE_EIS/OMC MSKO -> LTR VBI downscale, unused in non-EIS preview) -> TNRVBI_D1 */
	u32 tnrvbi_w;
	u32 tnrvbi_h;
	u64 reci_iova;  /* lower-scale denoised YUV (U02A/NV12, HW-upscaled via 0x5480/0x5300) -> RECI_D1/RECBI_D1 */
	u64 tnrmo_iova; /* current-scale motion map out (w*h Y8) -> TNRMO_D1 */
	u64 tnrsi_iova; /* temporal stats in (160B STA_4BYTE) -> TNRSI_D1 (0x341016a0) */
	u64 tnrso_iova; /* temporal stats out (160B STA_4BYTE) -> TNRSO_D1 (0x341024c0) */
	u64 img4o_iova; /* IMG4O pre-TNC TNR ref: clean pre-PQ TNR ref (10-bit U02A) in same F0 pass */
	u64 pq_dst_iova;/* Target NV12/YUYV IOVA for PQDIP_B WROT_P1 (zero-copy V4L2 or WPE_OUT) */
	u32 reci_w;
	u32 reci_h;
	u32 pq_out_w;   /* Target PQDIP_B output width (fmt.width) */
	u32 pq_out_h;   /* Target PQDIP_B output height (fmt.height) */
	u32 pq_zoom_q8; /* 256 = 1.0x full FOV, >256 = center-crop digital zoom */
	bool rec_10b;
	bool wpe_dl;    /* OMC_TNR -> DIP_A: OMC_TNR (0x3454) -> DIP_A WIF_D2 direct link */
	bool wpe_eis_dl;/* WPE_EIS -> DIP_A: WPE_EIS (0x3420) -> DIP_A WIF_D1 direct link */
	bool in_10b;    /* 10-bit packed U02A (0x23) on IMGI_D1 (Pass-1 YUVO_R3 -> DIP_A F0) */
	bool out_10b;   /* 10-bit packed U02A (0x23) on IMG3O_D1 (F1/F2 10-bit MCNR history) */
	bool ref_10b;   /* 10-bit packed 2-plane YUV420 (U02A, 0x23) for IMG4O <-> OMC_TNR / VIPI */
	bool pqdip_dl;  /* DIP_A (WIF_D4) -> PQDIP_B (RZH4N6T_P1 + WROT_P1) Direct Link */
	bool pq_no_img3o; /* Skip IMG3O/IMG3BO DRAM write when PQDIP_B writes final output directly */
	bool ds4_mode;    /* 4K DS4 (4K >=8MP): TNR & SNR_TNR scale index = min(scale_idx*2, 5) */
};

/* Build one DIP_A WIF_D4 -> PQDIP_B (RZH4N6T_P1 + WROT_P1) Direct Link stripe */
static u32 n1x_pqdip_build_dl_stripe(struct n1x_cam_dev *cam, u32 s,
				     u32 in_w, u32 in_h,
				     u32 out_w, u32 out_h, u32 full_out_w,
				     u32 step_h, u32 step_v,
				     u32 h_int, u32 h_sub,
				     bool down_h, bool down_v)
{
	u64 cq_iova   = IMGSYS_WPE_CQ_IOVA + 0x40000ULL + (u64)s * 0x2000ULL;
	u64 vreg_iova = cq_iova + 0x1000ULL;
	struct dip_cq_desc *descs = (struct dip_cq_desc *)((u8 *)cam->wpe_cq_cpu + 0x40000U + s * 0x2000U);
	u32 *vreg = (u32 *)((u8 *)cam->wpe_cq_cpu + 0x40000U + s * 0x2000U + 0x1000U);
	u32 ndesc = 0, voff = 0;
	/* RZH4N6T_P1 filter selection: TBL 17 down, 7 1:1, 9 up */
	u32 hori_tbl = down_h ? 17U : ((step_h == 0x8000U) ? 7U : 9U);
	u32 vert_tbl = down_v ? 17U : ((step_v == 0x8000U) ? 7U : 9U);
	u32 ctrl1 = 0x00000003U | (down_h ? (2U << 5) : 0U) | (down_v ? (2U << 7) : 0U) |
		    (hori_tbl << 16) | (vert_tbl << 21);
	u32 ctrl2 = (down_v && (out_h * 2U > in_h)) ? 0x0c400000U : 0U;

	/* 1. PQDIPCTL Direct Link : pq_in_sel=0, RZH4N6T+WROT only */
	vreg[voff + 0] = 0x00000013U; /* bit0 | rzh4n6t(1) | wrot(4) */
	vreg[voff + 1] = 0x00000000U; /* DMA_EN = 0 (no PIMGI/PIMGBI) */
	dip_cq_add(descs, &ndesc, 0x10010U, 2U, vreg_iova + voff * 4ULL);
	voff += 2U;

	vreg[voff + 0] = 0x00000000U; /* 0x0020 MUX_SEL: pq_in_sel=0 (Direct Link from DIP_A) */
	vreg[voff + 1] = 0x00000000U; /* 0x0024 FMT_SEL */
	vreg[voff + 2] = 0x30000000U; /* 0x0028 MISC_SEL */
	vreg[voff + 3] = 0U;
	vreg[voff + 4] = 0U;          /* 0x0030 TDR_CTL = 0 (frame mode) */
	dip_cq_add(descs, &ndesc, 0x10020U, 3U, vreg_iova + voff * 4ULL);
	dip_cq_add(descs, &ndesc, 0x10030U, 1U, vreg_iova + (voff + 4U) * 4ULL);
	voff += 6U;

	vreg[voff + 0] = 0x64U;       /* 0x0178 */
	dip_cq_add(descs, &ndesc, 0x10178U, 1U, vreg_iova + voff * 4ULL);
	voff += 2U;

	/* 2. RZH4N6T_P1 (0x3000..0x304c, 20 regs incl. 0x304c TAP_ADAPT=0x00210808 + 0x30f0..0x3108, 7 zero regs) */
	memset(&vreg[voff], 0, 28U * sizeof(u32));
	vreg[voff + 0]  = 1U;                      /* 0x3000 EN */
	vreg[voff + 1]  = ctrl1;                   /* 0x3004 CONTROL_1 */
	vreg[voff + 2]  = ctrl2;                   /* 0x3008 CONTROL_2 */
	vreg[voff + 4]  = (in_h << 16) | in_w;     /* 0x3010 IN_IMAGE */
	vreg[voff + 5]  = (out_h << 16) | out_w;   /* 0x3014 OUT_IMAGE */
	vreg[voff + 6]  = step_h;                  /* 0x3018 HORI_COEFF_STEP */
	vreg[voff + 7]  = step_v;                  /* 0x301c VERT_COEFF_STEP */
	vreg[voff + 8]  = h_int;                   /* 0x3020 LUMA_HORI_INT_OFST */
	vreg[voff + 9]  = h_sub;                   /* 0x3024 LUMA_HORI_SUB_OFST */
	vreg[voff + 10] = 0U;                      /* 0x3028 LUMA_VERT_INT_OFST */
	vreg[voff + 11] = 0U;                      /* 0x302c LUMA_VERT_SUB_OFST */
	vreg[voff + 12] = h_int;                   /* 0x3030 CHROMA_HORI_INT_OFST */
	vreg[voff + 13] = h_sub;                   /* 0x3034 CHROMA_HORI_SUB_OFST */
	vreg[voff + 19] = 0x00210808U;             /* 0x304c RSZ_TAP_ADAPT */
	dip_cq_add(descs, &ndesc, 0x13000U, 20U, vreg_iova + voff * 4ULL);
	dip_cq_add(descs, &ndesc, 0x130f0U, 7U, vreg_iova + (voff + 20U) * 4ULL);
	voff += 28U;

	/* 3. WROT_P1 (0x2000..0x20f0, 61 regs + 0x2100..0x2114, 6 regs + 0x2f0c, 10 regs): NV12 */
	memset(&vreg[voff], 0, 78U * sizeof(u32));
	vreg[voff + 0]  = 0x0000100cU;             /* 0x2000 VIDO_CTRL: NV12 */
	vreg[voff + 2]  = (512U << 16) | (0x40U << 8); /* 0x2008 VIDO_MAIN_BUF_SIZE */
	vreg[voff + 7]  = 0x00000007U;             /* 0x201c VIDO_DMA_PERF */
	vreg[voff + 8]  = 0U;                      /* 0x2020 VIDO_OFST_ADDR */
	vreg[voff + 9]  = (out_h << 16) | out_w;   /* 0x2024 VIDO_IN_SIZE */
	vreg[voff + 10] = (out_h << 16) | out_w;   /* 0x2028 VIDO_TAR_SIZE */
	vreg[voff + 12] = full_out_w;              /* 0x2030 VIDO_STRIDE (Y) */
	vreg[voff + 15] = full_out_w;              /* 0x203c VIDO_STRIDE_C (UV) */
	vreg[voff + 22] = 0x00003c00U;             /* 0x2058 */
	vreg[voff + 27] = 0U;                      /* 0x206c VIDO_STRIDE_V */
	vreg[voff + 29] = (0xf6U << 12) | 0xf1U;   /* 0x2074 VIDO_DMA_PREULTRA */
	vreg[voff + 30] = (out_h << 16) | out_w;   /* 0x2078 VIDO_TAR_SIZE_2 */
	vreg[voff + 31] = 0x00000001U;             /* 0x207c VIDO_CTRL_2 */
	vreg[voff + 32] = 0x00000100U;             /* 0x2080 VIDO_RSV_1 */
	vreg[voff + 33] = 0x000000f1U;             /* 0x2084 VIDO_MAT_CTRL */
	vreg[voff + 56] = 0x04000000U;             /* 0x20e0 VIDO_SHADOW_CTRL */
	dip_cq_add(descs, &ndesc, 0x12000U, 61U, vreg_iova + voff * 4ULL);
	dip_cq_add(descs, &ndesc, 0x12100U, 6U, vreg_iova + (voff + 61U) * 4ULL);
	dip_cq_add(descs, &ndesc, 0x12f0cU, 10U, vreg_iova + (voff + 67U) * 4ULL);
	voff += 78U;

	descs[ndesc].cmd = 0x1c000000U;
	descs[ndesc].iova_lo = 0U;
	descs[ndesc].iova_hi = 0U;
	ndesc++;
	return ndesc * sizeof(struct dip_cq_desc);
}

static void n1x_iso_interp_pos(u32 iso, u32 *lo_out, u32 *hi_out, u32 *w_q8_out)
{
	u32 i;

	if (iso <= n1x_ov08x40_p2_iso_anchors[0]) {
		*lo_out = 0U;
		*hi_out = 0U;
		*w_q8_out = 0U;
		return;
	}
	if (iso >= n1x_ov08x40_p2_iso_anchors[7]) {
		*lo_out = 7U;
		*hi_out = 7U;
		*w_q8_out = 0U;
		return;
	}
	for (i = 0U; i < 7U; i++) {
		u32 a0 = n1x_ov08x40_p2_iso_anchors[i];
		u32 a1 = n1x_ov08x40_p2_iso_anchors[i + 1U];

		if (iso < a1) {
			*lo_out = i;
			*hi_out = i + 1U;
			*w_q8_out = ((iso - a0) * 256U + ((a1 - a0) >> 1)) / (a1 - a0);
			return;
		}
	}
	*lo_out = 7U;
	*hi_out = 7U;
	*w_q8_out = 0U;
}

static inline u32 n1x_lerp_u32(u32 a, u32 b, u32 w_q8)
{
	if (!w_q8 || a == b)
		return a;
	return (a * (256U - w_q8) + b * w_q8 + 128U) >> 8;
}

static inline u32 n1x_lerp_bf(u32 ra, u32 rb, u32 shift, u32 mask, u32 w_q8)
{
	u32 va = (ra >> shift) & mask;
	u32 vb = (rb >> shift) & mask;

	return n1x_lerp_u32(va, vb, w_q8) << shift;
}

/* Signed 2's-complement bitfield linear interpolation (for negative slopes/offsets) */
static inline u32 n1x_lerp_sbf(u32 ra, u32 rb, u32 shift, u32 bits, u32 w_q8)
{
	u32 mask = (1U << bits) - 1U;
	u32 sign = 1U << (bits - 1U);
	s32 va = (s32)(((ra >> shift) & mask) ^ sign) - (s32)sign;
	s32 vb = (s32)(((rb >> shift) & mask) ^ sign) - (s32)sign;
	s32 v;

	if (!w_q8 || va == vb)
		return ((u32)va & mask) << shift;
	v = va + (((vb - va) * (s32)w_q8 + ((vb >= va) ? 128 : -128)) / 256);
	return ((u32)v & mask) << shift;
}

static inline u32 n1x_lerp_u8x4(u32 ra, u32 rb, u32 w_q8)
{
	if (!w_q8 || ra == rb)
		return ra;
	return n1x_lerp_u32(ra & 0xffU, rb & 0xffU, w_q8) |
	       (n1x_lerp_u32((ra >> 8) & 0xffU, (rb >> 8) & 0xffU, w_q8) << 8) |
	       (n1x_lerp_u32((ra >> 16) & 0xffU, (rb >> 16) & 0xffU, w_q8) << 16) |
	       (n1x_lerp_u32(ra >> 24, rb >> 24, w_q8) << 24);
}

static inline u32 n1x_lerp_u16x2(u32 ra, u32 rb, u32 w_q8)
{
	if (!w_q8 || ra == rb)
		return ra;
	return n1x_lerp_u32(ra & 0xffffU, rb & 0xffffU, w_q8) |
	       (n1x_lerp_u32(ra >> 16, rb >> 16, w_q8) << 16);
}

/* Bitfield-preserving ISO interpolation across the 61 dynamic TNR_D1 words */
static inline u32 n1x_lerp_tnr_word(u32 k, u32 a, u32 b, u32 w_q8)
{
	if (!w_q8 || a == b)
		return a;
	switch (k) {
	case 0U: /* reg[6]: TNR_MS_ROLL_RATIO [23:8] (e.g. 4K F5 = 384 << 8 = 0x018000) */
		return (a & ~0x00ffff00U) | n1x_lerp_bf(a, b, 8, 0xffffU, w_q8);
	case 1U: case 2U: /* reg[8,9]: [11:0] */
		return (a & ~0x00000fffU) | n1x_lerp_bf(a, b, 0, 0xfffU, w_q8);
	case 3U: case 4U: case 9U: /* reg[10,14,21]: [5:0] & [19:12] */
		return (a & ~0x000ff03fU) |
		       n1x_lerp_bf(a, b, 0, 0x3fU, w_q8) |
		       n1x_lerp_bf(a, b, 12, 0xffU, w_q8);
	case 5U: case 10U: case 24U: case 33U: case 38U: case 41U: case 43U:
		/* [7:0] */
		return (a & ~0x000000ffU) | n1x_lerp_bf(a, b, 0, 0xffU, w_q8);
	case 8U: case 14U: case 19U: case 22U:
		/* reg[20,28,34,38]: 3x 10-bit unsigned slopes [9:0], [19:10], [29:20] */
		return (a & ~0x3fffffffU) |
		       n1x_lerp_bf(a, b, 0, 0x3ffU, w_q8) |
		       n1x_lerp_bf(a, b, 10, 0x3ffU, w_q8) |
		       n1x_lerp_bf(a, b, 20, 0x3ffU, w_q8);
	case 15U: /* reg[29]: [11:0] & [27:20] */
		return (a & ~0x0ff00fffU) |
		       n1x_lerp_bf(a, b, 0, 0xfffU, w_q8) |
		       n1x_lerp_bf(a, b, 20, 0xffU, w_q8);
	case 11U: case 29U: case 36U: case 37U: case 40U: case 44U: case 45U:
		/* Packed unsigned u8x4 fields */
		return n1x_lerp_u8x4(a, b, w_q8);
	case 23U: case 25U: case 27U: case 32U:
		/* [15:8] */
		return (a & ~0x0000ff00U) | n1x_lerp_bf(a, b, 8, 0xffU, w_q8);
	case 28U: case 31U:
		/* [31:24] */
		return (a & ~0xff000000U) | n1x_lerp_bf(a, b, 24, 0xffU, w_q8);
	case 34U: /* reg[255]: [24:16] (9-bit unsigned) */
		return (a & ~0x01ff0000U) | n1x_lerp_bf(a, b, 16, 0x1ffU, w_q8);
	case 60U: /* reg[796]: [0] (1-bit flag) */
		return (a & ~1U) | n1x_lerp_bf(a, b, 0, 1U, w_q8);
	case 26U: case 30U: case 35U: case 58U: case 59U:
		/* Constant across all 8 ISO anchors */
		return a;
	default:
		/* reg[17,18,25,26,30,31,32,35,36,605,608,679..690]: 2x 16-bit unsigned */
		return n1x_lerp_u16x2(a, b, w_q8);
	}
}

static void n1x_lerp_u8x4_tbl(u32 *dst, const u32 *a, const u32 *b, u32 n, u32 w_q8)
{
	u32 i;

	if (!w_q8 || a == b) {
		memcpy(dst, a, n * sizeof(u32));
		return;
	}
	for (i = 0U; i < n; i++) {
		u32 wa = a[i], wb = b[i];
		u32 b0 = n1x_lerp_u32(wa & 0xffU, wb & 0xffU, w_q8);
		u32 b1 = n1x_lerp_u32((wa >> 8) & 0xffU, (wb >> 8) & 0xffU, w_q8);
		u32 b2 = n1x_lerp_u32((wa >> 16) & 0xffU, (wb >> 16) & 0xffU, w_q8);
		u32 b3 = n1x_lerp_u32(wa >> 24, wb >> 24, w_q8);

		dst[i] = b0 | (b1 << 8) | (b2 << 16) | (b3 << 24);
	}
}

/* Program DIP_A NR3D input DMA (TNRMI_D1 / TNRCI_D1) + 9-reg bilinear upscaler */
static void dip_emit_nr3d_scaled_in(u32 *sv, u32 *loffp, u64 sv_iova,
				    struct dip_cq_desc *descs, u32 *ndescp,
				    u32 dma_reg, u32 sc_reg, u32 fifo,
				    u32 src_w, u32 src_h, u32 src_stride,
				    u32 full_w, u32 full_h,
				    u32 in_x0, u32 in_w, bool use_scaler)
{
	u32 loff = *loffp;

	if (!use_scaler) {
		dip_fill_dma14(&sv[loff], in_x0, in_w, full_h, src_stride, fifo);
		dip_cq_add(descs, ndescp, dma_reg, 14U, sv_iova + loff * 4ULL);
		*loffp = loff + 16U;
		return;
	}

	{
		u32 h_step = (u32)((((u64)src_w << 15) + (full_w >> 1)) / full_w);
		u32 v_step = (u32)((((u64)src_h << 15) + (full_h >> 1)) / full_h);
		u32 dma_x0 = 0U, dma_w = src_w;
		u32 h_int = 0U, h_sub = 0U;

		if (in_x0 > 0U || in_w < full_w) {
			u64 xs_q15 = (u64)in_x0 * (u64)h_step;
			u64 xe_q15 = (u64)(in_x0 + in_w - 1U) * (u64)h_step;
			u32 x_int = (u32)(xs_q15 >> 15);
			u32 x_end = (u32)(xe_q15 >> 15) + 4U;

			dma_x0 = x_int & ~1U;
			if (x_end > src_w)
				x_end = src_w;
			dma_w = (x_end - dma_x0 + 1U) & ~1U;
			if (dma_w < 2U)
				dma_w = 2U;
			if (dma_x0 + dma_w > src_w)
				dma_w = (src_w - dma_x0) & ~1U;
			h_int = x_int - dma_x0;
			h_sub = (u32)(xs_q15 & 0x7fffULL);
		}

		dip_fill_dma14(&sv[loff], dma_x0, dma_w, src_h, src_stride, fifo);
		dip_cq_add(descs, ndescp, dma_reg, 14U, sv_iova + loff * 4ULL);
		loff += 16U;

		sv[loff + 0] = 0x17U; /* CTL: H_EN | V_EN | bilinear */
		sv[loff + 1] = (src_h << 16) | dma_w;
		sv[loff + 2] = (full_h << 16) | in_w;
		sv[loff + 3] = h_step;
		sv[loff + 4] = v_step;
		sv[loff + 5] = h_int;
		sv[loff + 6] = h_sub;
		sv[loff + 7] = 0U;
		sv[loff + 8] = 0U;
		dip_cq_add(descs, ndescp, sc_reg, 9U, sv_iova + loff * 4ULL);
		*loffp = loff + 10U;
	}
}

/* Program DIP_A NR3D RECI_D1 (Y) and RECBI_D1 (UV) multi-scale upscalers */
static void dip_emit_nr3d_reci_pair(u32 *sv, u32 *loffp, u64 sv_iova,
				    struct dip_cq_desc *descs, u32 *ndescp,
				    u32 src_w, u32 src_h, bool is_10b,
				    u32 full_w, u32 full_h,
				    u32 in_x0, u32 in_w)
{
	u32 loff = *loffp;
	u32 h_step = (u32)((((u64)src_w << 15) + (full_w >> 1)) / full_w);
	u32 v_step = (u32)((((u64)src_h << 15) + (full_h >> 1)) / full_h);
	u32 dma_x0_px = 0U, dma_w_px = src_w;
	u32 h_int = 0U, h_sub = 0U;
	u32 src_stride = is_10b ? ALIGN((src_w * 5U) / 4U, 16U) : ALIGN(src_w, 16U);
	u32 dma_x0_b, dma_w_b;

	if (in_x0 > 0U || in_w < full_w) {
		u64 xs_q15 = (u64)in_x0 * (u64)h_step;
		u64 xe_q15 = (u64)(in_x0 + in_w - 1U) * (u64)h_step;
		u32 x_int = (u32)(xs_q15 >> 15);
		u32 x_end = (u32)(xe_q15 >> 15) + 4U;
		u32 align_mask = is_10b ? 63U : 15U; /* 64px = 80B (16B-aligned in 10-bit U02A Y & UV) */

		dma_x0_px = x_int & ~align_mask;
		if (x_end > src_w)
			x_end = src_w;
		dma_w_px = ALIGN(x_end - dma_x0_px, is_10b ? 16U : 2U);
		if (dma_w_px < (is_10b ? 16U : 2U))
			dma_w_px = is_10b ? 16U : 2U;
		if (dma_x0_px + dma_w_px > src_w)
			dma_w_px = (src_w - dma_x0_px) & (is_10b ? ~3U : ~1U);
		h_int = x_int - dma_x0_px;
		h_sub = (u32)(xs_q15 & 0x7fffULL);
	}

	dma_x0_b = is_10b ? ((dma_x0_px * 5U) / 4U) : dma_x0_px;
	dma_w_b  = is_10b ? ((dma_w_px * 5U) / 4U)  : dma_w_px;

	/* RECI_D1 (Y plane, 0x017a8, FIFO 0x2f0) */
	dip_fill_dma14(&sv[loff], dma_x0_b, dma_w_b, src_h, src_stride, 0x2f0U);
	dip_cq_add(descs, ndescp, 0x017a8U, 14U, sv_iova + loff * 4ULL);
	loff += 16U;

	/* RECBI_D1 (UV plane, 0x017e8, FIFO 0x178) */
	dip_fill_dma14(&sv[loff], dma_x0_b, dma_w_b, src_h >> 1, src_stride, 0x178U);
	dip_cq_add(descs, ndescp, 0x017e8U, 14U, sv_iova + loff * 4ULL);
	loff += 16U;

	/* Both 0x05480 (RECI_D1 Y scaler, BIT15) & 0x05300 (RECBI_D1 UV scaler, BIT11) take luma sizes */
	sv[loff + 0] = 0x17U;
	sv[loff + 1] = (src_h << 16) | dma_w_px;
	sv[loff + 2] = (full_h << 16) | in_w;
	sv[loff + 3] = h_step;
	sv[loff + 4] = v_step;
	sv[loff + 5] = h_int;
	sv[loff + 6] = h_sub;
	sv[loff + 7] = 0U;
	sv[loff + 8] = 0U;
	dip_cq_add(descs, ndescp, 0x05480U, 9U, sv_iova + loff * 4ULL);
	dip_cq_add(descs, ndescp, 0x05300U, 9U, sv_iova + loff * 4ULL);
	*loffp = loff + 10U;
}

/* 0..10 Spatial NR and Temporal NR hardware scaling tables (0=Off, 7=100%, 10=Max) */
static const u16 n1x_snr_str_q8[11] = {
	0, 48, 84, 120, 156, 190, 224, 256, 304, 352, 416
};

static const u16 n1x_snr_iso_q8[11] = {
	0, 64, 88, 112, 136, 172, 212, 256, 336, 424, 512
};

static const u8 n1x_tnr_max_fidx[11] = {
	0, 1, 1, 2, 3, 5, 10, 255, 255, 255, 255
};

static const u16 n1x_tnr_iso_q8[11] = {
	0, 48, 76, 108, 144, 180, 218, 256, 336, 424, 512
};

static inline u32 n1x_scale_bf_q8(u32 word, u32 shift, u32 mask, u32 sc_q8)
{
	u32 v = (word >> shift) & mask;

	v = min_t(u32, (v * sc_q8 + 128U) >> 8, mask);
	return (word & ~(mask << shift)) | (v << shift);
}

static noinline int n1x_dip_run_pass_ex(struct n1x_cam_dev *cam,
					u64 in_iova, u64 prev_iova, u64 out_iova,
					u32 w, u32 h, u32 tnr_frame_idx,
					const struct n1x_dip_mcnr_cfg *ms,
					u64 *ext_cmds, u32 *ext_ncmds, u32 *ext_last_hi)
{
	static const u32 cg_clr_addrs[] = {
		0x34780008U, 0x34000008U, 0x34000058U,
		0x34110008U, 0x34130008U, 0x34170008U, 0x34520008U,
	};
	bool chained = (ext_cmds != NULL && ext_ncmds != NULL && ext_last_hi != NULL);
	u64 *cmds;
	u32 ncmds = chained ? *ext_ncmds : 0U;
	u32 last_hi = chained ? *ext_last_hi : 0xffffffffU;
	u32 *shared_vreg;
	u64 shared_vreg_iova;
	u32 svoff = 0;
	u64 iova_ctl0, iova_ctl1, iova_nr3d_ctl = 0, iova_rec = 0, iova_snrs = 0, iova_tnr = 0;
	u64 iova_snr = 0, iova_tnc0 = 0, iova_tnc1 = 0, iova_tnc2 = 0, iova_c3d_ctl = 0, iova_c3d_lut = 0;
	u64 iova_ee = 0, iova_ans = 0;
	u32 *r_ctl0, *r_ctl1;
	u32 i, prof, iso, iso_lo = 0, iso_hi = 0, iso_w = 0;
	u32 snr_lo = 0, snr_hi = 0, snr_w = 0;
	u32 tnr_lo = 0, tnr_hi = 0, tnr_w = 0;
	u32 snr_u, tnr_u, snr_sc_q8, snr_iso_eff, tnr_iso_eff;
	u32 slk_regs[15];
	u32 n_stripes, s;
	u32 tile_out_w, halo;
	u32 st_x0[16], st_w[16];
	bool zoom_roi_stripes = false;
	s32 snr_lvl   = READ_ONCE(cam->snr_level);
	s32 tnr_lvl   = READ_ONCE(cam->tnr_level);
	bool cnr_on   = READ_ONCE(cam->cnr_en);
	bool slk_on   = cam->lsc_avail && (READ_ONCE(cam->lsc_strength) > 0);
	s32 sharp_lvl = READ_ONCE(cam->sharpness);
	bool idi_mode    = ms && ms->idi_mode;
	bool tnr_only    = ms && ms->tnr_only;
	bool msyuv_scale = ms && ms->msyuv_scale;
	bool pq_only     = ms && ms->pq_only;
	bool first_tnr   = (tnr_frame_idx == 0U);
	u8 scale_idx     = ms ? ms->scale_idx : 0U;
	u8 scale_total   = (ms && ms->scale_total >= 2U) ? ms->scale_total : 2U;
	bool ds4_mode    = ms && ms->ds4_mode;
	bool en_eecnr = !tnr_only && !idi_mode;
	bool en_snr   = !tnr_only && !idi_mode;
	bool en_ndg   = !tnr_only && !idi_mode;
	bool en_ans   = !tnr_only && !msyuv_scale && !idi_mode;
	bool en_snrs  = (!tnr_only && !pq_only && !idi_mode) || (ms && ms->with_snrs);
	bool en_tnr   = !pq_only && (tnr_lvl > 0) && (prev_iova != 0ULL) &&
			(cam->p2_tnrw_cpu[0] != NULL);
	bool en_vipi  = en_tnr;
	bool en_wpe_dl = en_vipi && !first_tnr && ms && ms->wpe_dl &&
			 cam->wpe_mapped && cam->me_valid &&
			 cam->me_l0_w >= 8U && cam->me_l0_h >= 8U;
	bool en_wpe_eis_dl = ms && ms->wpe_eis_dl && wpe_eis_en && wpe_eis_dl_en &&
			     cam->wpe_mapped && cam->mcnr_mapped && cam->wpe_cq_cpu &&
			     cam->mcnr_aux_cpu && (w >= 64U) && (h >= 64U) &&
			     ((w & 15U) == 0U) && ((h & 3U) == 0U);
	bool en_vipi_dma = en_vipi && !en_wpe_dl;
	bool en_tnrwi = en_tnr && !first_tnr && !idi_mode &&
			((scale_idx > 0U) ? (ms && ms->tnrwi_iova != 0ULL) :
					    (cam->p2_tnrw_cpu[0] != NULL));
	bool en_tnrwo = en_tnr && !idi_mode &&
			((scale_idx > 0U) ? (ms && ms->tnrwo_iova != 0ULL) :
					    (cam->p2_tnrw_cpu[0] != NULL));
	bool en_tnrci = en_tnr && !first_tnr && ms && (ms->tnrci_iova != 0ULL);
	bool en_tnrmi = en_tnr && !idi_mode && ms && (ms->tnrmi_iova != 0ULL);
	/*
	 * TNRVBI_D1 (+0x15c BIT(8)) is the warp
	 * Valid Bit Image (produced by WPE_EIS/OMC MSKO -> LTR VBI downscale, NOT ME FMB_L0):
	 * unused in OV08X40 non-EIS preview where all warped pixels are valid.
	 */
	bool en_tnrvbi = en_tnr && en_wpe_dl && tnrvbi_en && ms && (ms->tnrvbi_iova != 0ULL) &&
			 ms->tnrvbi_w && ms->tnrvbi_h;
	bool en_reci  = en_tnr && !idi_mode && rec_en && ms && (ms->reci_iova != 0ULL) &&
			ms->reci_w && ms->reci_h;
	bool en_tnrmo = en_tnr && !idi_mode && ms && (ms->tnrmo_iova != 0ULL);
	bool en_tnrsi = en_tnr && !idi_mode && (tnrs_en & 1U) && ms && (ms->tnrsi_iova != 0ULL);
	bool en_tnrso = en_tnr && (tnrs_en & 2U) && ms && (ms->tnrso_iova != 0ULL) && (w <= 640U);
	bool en_img4o = !tnr_only && !msyuv_scale && !pq_only && !idi_mode && ms && (ms->img4o_iova != 0ULL);
	bool en_pqdip_dl = !tnr_only && !msyuv_scale && !idi_mode && ms && ms->pqdip_dl &&
			   ms->pq_dst_iova != 0ULL && ms->pq_out_w >= 64U && ms->pq_out_h >= 64U &&
			   cam->wpe_mapped && cam->wpe_cq_cpu;
	bool en_img3o = !(en_pqdip_dl && ms->pq_no_img3o);
	u32 pq_out_w = en_pqdip_dl ? ms->pq_out_w : w;
	u32 pq_out_h = en_pqdip_dl ? ms->pq_out_h : h;
	u32 pq_zoom_q8 = (en_pqdip_dl && ms->pq_zoom_q8 > 256U) ? ms->pq_zoom_q8 : 256U;
	u32 pq_crop_w = (pq_zoom_q8 > 256U) ?
			clamp_t(u32, ((w * 256U) / pq_zoom_q8) & ~3U, 64U, w) : w;
	u32 pq_crop_h = (pq_zoom_q8 > 256U) ?
			clamp_t(u32, ((h * 256U) / pq_zoom_q8) & ~3U, 64U, h) : h;
	u32 pq_crop_x = ((w - pq_crop_w) >> 1) & ~1U;
	u32 pq_crop_y = ((h - pq_crop_h) >> 1) & ~1U;
	bool pq_down_h = en_pqdip_dl && (pq_out_w < pq_crop_w);
	bool pq_down_v = en_pqdip_dl && (pq_out_h < pq_crop_h);
	u32 pq_step_h = 0U, pq_step_v = 0U;
	bool in_10b   = ms && ms->in_10b;
	bool out_10b  = ms && ms->out_10b;
	bool ref_10b  = ms && ms->ref_10b;
	bool vipi_10b = first_tnr ? in_10b : ref_10b;
	bool rec_10b  = en_reci && ms->rec_10b;
	u32 in_stride  = in_10b  ? ALIGN((w * 5U) / 4U, 16U) : ALIGN(w, 16U);
	u32 in_y_sz    = in_stride * h;
	u32 out_stride = out_10b ? ALIGN((w * 5U) / 4U, 16U) :
			 ((scale_idx > 0U) ? ALIGN(w, 16U) : w);
	u32 out_y_sz   = out_stride * h;
	u32 ref_stride = ref_10b ? ALIGN((w * 5U) / 4U, 16U) : ALIGN(w, 16U);
	u32 ref_y_sz   = ref_stride * h;
	u32 vipi_stride = vipi_10b ? ALIGN((w * 5U) / 4U, 16U) : ALIGN(w, 16U);
	u32 vipi_y_sz   = vipi_stride * h;
	u32 rec_stride = en_reci ? (rec_10b ? ALIGN((ms->reci_w * 5U) / 4U, 16U) : ALIGN(ms->reci_w, 16U)) : 0U;
	u32 rec_y_sz   = en_reci ? (rec_stride * ms->reci_h) : 0U;
	bool sc_tnrmi = en_tnrmi && ms->tnrmi_w && ms->tnrmi_h &&
			(ms->tnrmi_w < w || ms->tnrmi_h < h);
	bool sc_tnrci = en_tnrci && ms->tnrci_w && ms->tnrci_h &&
			(ms->tnrci_w < w || ms->tnrci_h < h);
	bool sc_tnrvbi = en_tnrvbi && (ms->tnrvbi_w < w || ms->tnrvbi_h < h);
	u32 tnrw_in_idx = (tnr_frame_idx > 0U) ? ((tnr_frame_idx - 1U) & 1U) : 0U;
	u64 tnrwi_iova = (ms && ms->tnrwi_iova) ? ms->tnrwi_iova :
			 (tnrw_in_idx ? IMGSYS_TNRW1_IOVA : IMGSYS_TNRW0_IOVA);
	u64 tnrwo_iova = (ms && ms->tnrwo_iova) ? ms->tnrwo_iova :
			 (first_tnr ? IMGSYS_TNRW0_IOVA :
			  (tnrw_in_idx ? IMGSYS_TNRW0_IOVA : IMGSYS_TNRW1_IOVA));
	bool en_nr3d  = true;
	bool en_tnc   = !tnr_only && !msyuv_scale && !idi_mode && READ_ONCE(cam->tnc_ctrl_en);

	/* 64px-aligned tile/halo; OMC_TNR DL hardware line buffer max is 512px (384+64+64=512) */
	halo       = (in_10b || out_10b || ref_10b) ? 64U  : 16U;
	tile_out_w = en_wpe_dl ? (512U - 2U * halo) : ((in_10b || out_10b || ref_10b) ? 512U : 480U);
	if (en_pqdip_dl) {
		u32 max_tw = en_wpe_dl ? (512U - 2U * halo) : 512U;

		if (pq_zoom_q8 == 256U && pq_down_h) {
			/* Exact integer-pixel-aligned PQDIP_B stripes (<=384px when OMC_TNR DL active) */
			u32 tw;

			for (tw = max_tw & ~63U; tw >= 128U; tw -= 64U) {
				if (((u64)tw * pq_out_w) % (2ULL * w) == 0ULL) {
					tile_out_w = tw;
					break;
				}
			}
		} else if (!pq_down_h) {
			/*
			 * Upscale/Zoom Direct Link: partition active crop [pq_crop_x..pq_crop_x+pq_crop_w)
			 * into <=max_tw-output stripes plus +/-128px 64px-aligned motion-warp guard stripes,
			 * avoiding redundant DIP_A work on outer pixels cropped away during 4K zoom (1x..4x).
			 */
			u32 max_in = ((512U * pq_crop_w) / pq_out_w) & ~63U;
			u32 pq_tw = clamp_t(u32, max_in, 64U, max_tw);

			tile_out_w = pq_tw;
			if (pq_zoom_q8 > 256U && (in_10b || out_10b || ref_10b)) {
				u32 guard  = (pq_tw >= 256U) ? 128U : 0U;
				u32 crop_s = pq_crop_x & ~63U;
				u32 crop_e = min_t(u32, ALIGN(pq_crop_x + pq_crop_w, 64U), w);
				u32 act_s  = (crop_s > guard) ? (crop_s - guard) : 0U;
				u32 act_e  = min_t(u32, crop_e + guard, w);
				u32 cur_x  = act_s, ns = 0U;

				while (cur_x < act_e) {
					u32 step;

					if (ns >= 16U)
						return -E2BIG;
					if (cur_x < crop_s)
						step = min_t(u32, max_tw, crop_s - cur_x);
					else if (cur_x < crop_e)
						step = min_t(u32, pq_tw, crop_e - cur_x);
					else
						step = min_t(u32, max_tw, act_e - cur_x);
					st_x0[ns] = cur_x;
					st_w[ns]  = step;
					ns++;
					cur_x += step;
				}
				n_stripes = ns;
				zoom_roi_stripes = true;
			} else if (DIV_ROUND_UP(w, tile_out_w) > 16U) {
				return -E2BIG;
			}
		}
		pq_step_h = pq_down_h ?
			    (u32)div_u64(((u64)pq_out_w << 20) + pq_crop_w - 1ULL, pq_crop_w) :
			    (u32)div_u64(((u64)(pq_crop_w - 1U) << 15) + ((pq_out_w - 1U) >> 1), pq_out_w - 1U);
		pq_step_v = pq_down_v ?
			    (u32)div_u64(((u64)pq_out_h << 20) + pq_crop_h - 1ULL, pq_crop_h) :
			    (u32)div_u64(((u64)(pq_crop_h - 1U) << 15) + ((pq_out_h - 1U) >> 1), pq_out_h - 1U);
	}
	bool en_c3d   = en_tnc;
	bool en_bce   = en_tnc && bce_en && (READ_ONCE(cam->test_pattern) == 0);
	u32 bce_blk_x = 12U, bce_blk_y = 9U;
	u32 bce_blk_wd = 0U, bce_blk_ht = 0U;
	bool use_tiling = (w > 640U) || (en_pqdip_dl && pq_out_w > 640U);
	ktime_t t0;
	int ret;

	if (!cam->imgsys_mapped || !cam->dip_cq_cpu || !cam->gce_cmd_cpu || !cam->gce_domain)
		return -ENODEV;

	/*
	 * OV08X40 profile (0=FHD profile, 1=4K profile) + true sensor ISO
	 * interpolated linearly across 8-ISO table (100..6400) with zero
	 * ISO boost heuristics.
	 */
	prof = n1x_isp_profile(cam);
	iso  = n1x_calc_true_iso(cam);
	n1x_iso_interp_pos(iso, &iso_lo, &iso_hi, &iso_w);

	snr_u = (u32)clamp_t(s32, snr_lvl, 0, 10);
	tnr_u = (u32)clamp_t(s32, tnr_lvl, 0, 10);
	snr_sc_q8 = n1x_snr_str_q8[snr_u];
	snr_iso_eff = (iso * (u32)n1x_snr_iso_q8[snr_u] + 128U) >> 8;
	tnr_iso_eff = (iso * (u32)n1x_tnr_iso_q8[tnr_u] + 128U) >> 8;
	n1x_iso_interp_pos(clamp_t(u32, snr_iso_eff, 100U, 6400U),
			   &snr_lo, &snr_hi, &snr_w);
	n1x_iso_interp_pos(clamp_t(u32, tnr_iso_eff, 100U, 6400U),
			   &tnr_lo, &tnr_hi, &tnr_w);
	n1x_dip_fill_slk_ex(cam, slk_regs, w, h, false);

	u32 cq_base = (scale_idx == 0U) ? 0U : (0x30000U + ((u32)scale_idx - 1U) * 0xa000U);
	u32 sh_off  = (scale_idx == 0U) ? 0x8000U  : 0x2000U;
	u32 sv_base = (scale_idx == 0U) ? 0x20000U : 0x5000U;

	if (!zoom_roi_stripes)
		n_stripes = use_tiling ? DIV_ROUND_UP(w, tile_out_w) : 1U;
	if (n_stripes > ((scale_idx == 0U) ? 16U : 4U))
		return -EINVAL;

	cmds = chained ? ext_cmds : (u64 *)cam->gce_cmd_cpu;
	memset((u8 *)cam->dip_cq_cpu + cq_base, 0, n_stripes * 0x800U);
	shared_vreg = (u32 *)((u8 *)cam->dip_cq_cpu + cq_base + sh_off);
	shared_vreg_iova = IMGSYS_CQ_IOVA + cq_base + sh_off;
	memset(shared_vreg, 0, en_tnc ? 0xa000U : 0x3000U);
	if (scale_idx == 0U) {
		cam->s0_tnc0_ptr = NULL;
		cam->s0_tnc1_ptr = NULL;
	}

	/* Shared 1. DIPCTL 0x0010..0x0030 (9 regs: YUV_EN1..4, DMA_EN1..5)
	 * Native 4:2:0 DIP_A path: IMGI/IMGBI + [VIPI/VIPBI + TNRWI] -> PLNR_D1[/D2] ->
	 * [NR3D(SNRS+TNR)] -> [SNR_D1+NDG1/2] -> TNC_D1(HFE+HFR+C3D) -> EECNR_D1(EE+CNR+ABF)+NDG3 ->
	 * [ANS_D1(AKS+SPK)] -> PCRP0 -> PLNW_D1 -> IMG3O/IMG3BO
	 */
	r_ctl0 = &shared_vreg[svoff];
	iova_ctl0 = shared_vreg_iova + svoff * 4ULL;
	r_ctl0[0] = (en_wpe_eis_dl ? BIT(0) : (BIT(3) | BIT(4) | BIT(7))) | /* YUV_EN1: wif_d1_en OR unp_d1/d2+plnr_d1 */
		    (en_wpe_dl ? BIT(1) : 0U) |     /* YUV_EN1: wif_d2_en (OMC_TNR -> DIP_A DL) */
		    (en_nr3d ? BIT(10) : 0U);       /* YUV_EN1: nr3d_d1 */
	r_ctl0[1] = (en_snr ? BIT(4) : 0U) |
		    ((en_snr && en_ndg) ? (BIT(0) | BIT(1)) : 0U) | /* YUV_EN2: ndg_d1 (Y), ndg_d2 (UV), snr_d1 */
		    (en_tnc ? BIT(6) : 0U);                         /* YUV_EN2: tnc_d1 */
	r_ctl0[2] = (en_vipi_dma ? BIT(0) : 0U) | /* YUV_EN3: plnr_d2 */
		    (en_img4o ? (BIT(8) | BIT(12) | BIT(15) | BIT(18) | BIT(19)) : 0U); /* plnw_d2 + drzs8t_d2 + drzh2n_d2 + pak_d6/d7 (IMG4O) */
	r_ctl0[3] = (en_img3o ? (BIT(21) | BIT(22) | BIT(23)) : 0U) |
		    (en_pqdip_dl ? 0x2c000000U : 0U) |     /* YUV_EN4: BIT(26)|WIF_D4(27)|MCRP_D1(29) -> PQDIP_B DL */
		    (en_eecnr ? BIT(3) : 0U) |
		    ((en_eecnr && en_ndg) ? BIT(2) : 0U) | /* YUV_EN4: ndg_d3 (feeds eecnr_d1), eecnr_d1 */
		    (en_ans ? BIT(14) : 0U);               /* YUV_EN4: ans_d1 (AKS+SPK) */
	r_ctl0[4] = (en_wpe_eis_dl ? 0U : (BIT(1) | BIT(2))) | /* DMA_EN1: imgi_d1, imgbi_d1 (OFF when WIF_D1 DL) */
		    (en_tnrsi ? BIT(16) : 0U) |            /* DMA_EN1: tnrsi_d1 (0x16a0) */
		    (en_tnrwi ? BIT(17) : 0U) |            /* DMA_EN1: tnrwi_d1 (0x1520) */
		    (en_tnrmi ? BIT(18) : 0U) |            /* DMA_EN1: tnrmi_d1 (0x1560) */
		    (en_tnrvbi ? BIT(21) : 0U) |           /* DMA_EN1: tnrvbi_d1 (0x15e0, warp VBI mask) */
		    (en_tnrci ? BIT(23) : 0U) |            /* DMA_EN1: tnrci_d1 (0x15a0, ME CONF) */
		    (en_reci ? (BIT(26) | BIT(27)) : 0U);  /* DMA_EN1: reci_d1 (0x17a0), recbi_d1 (0x17e0) */
	r_ctl0[5] = (en_tnrmo ? BIT(26) : 0U) |            /* DMA_EN2: tnrmo_d1 (0x2470) */
		    (en_tnrso ? BIT(27) : 0U) |            /* DMA_EN2: tnrso_d1 (0x24c0) */
		    (en_tnrwo ? BIT(28) : 0U);             /* DMA_EN2: tnrwo_d1 (0x2420) */
	r_ctl0[6] = en_vipi_dma ? (BIT(2) | BIT(3)) : 0U;  /* DMA_EN3: vipi_d1, vipbi_d1 (OFF when WIF_D2 DL) */
	r_ctl0[7] = (en_img3o ? (BIT(13) | BIT(14)) : 0U) | /* DMA_EN4: img3o_d1, img3bo_d1 */
		    (en_img4o ? (BIT(21) | BIT(22)) : 0U); /* DMA_EN4: img4o_d1, img4bo_d1 (pre-PQ TNR ref) */
	svoff += 12U;

	/* Shared 2. DIPCTL 0x0048..0x005c (6 regs: MUX_SEL1, FMT_SEL1..4, MISC_SEL) */
	r_ctl1 = &shared_vreg[svoff];
	iova_ctl1 = shared_vreg_iova + svoff * 4ULL;
	r_ctl1[0] = (en_wpe_eis_dl ? BIT(1) : BIT(0)) | BIT(2) | /* plnr_d1_sel=2 (WIF_D1) or 1 (IMGI), ynr_d1_sel=1 */
		    (en_wpe_dl ? BIT(3) : 0U) | /* tnr_d1_sel=1 (select WIF_D2 instead of VIPI DRAM) */
		    (en_tnc ? BIT(5) : 0U) |
		    (en_img4o ? BIT(15) : 0U) |
		    ((en_img4o && en_tnc) ? ((en_snr ? 2U : 4U) << 12) : 0U); /* plnw_d2_sel=2 pre-TNC */
	r_ctl1[1] = (in_10b ? 0x23U : 0x03U) | /* imgi_d1_fmt=0x23(U02A) or 0x03(NV12) */
		    (en_reci ? ((rec_10b ? 0x23U : 0x03U) << 16) : 0U); /* reci_d1_fmt */
	r_ctl1[2] = ((out_10b ? 0x23U : 0x03U) << 16) | /* img3o_d1_fmt=0x23(U02A) or 0x03(NV12) */
		    (en_vipi_dma ? ((vipi_10b ? 0x23U : 0x03U) << 8) : 0U); /* vipi_d1_fmt=0x23(U02A)/0x03(NV12) */
	r_ctl1[3] = 0U;
	r_ctl1[4] = en_img4o ? (ref_10b ? 0x23U : 0x03U) : 0U;  /* FMT_SEL4: img4o_d1_fmt=0x23(U02A)/0x03(NV12) */
	r_ctl1[5] = (en_img4o && en_tnc) ? 0x10U : 0x18U;       /* MISC_SEL */
	svoff += 8U;

	/* Shared 2b. NR3D_CTL (0x005000, 7 regs) + SNRS_D1 (0x008000, 387 regs) + NR3D_TNR_D1 (0x006000, 868 regs) */
	if (en_nr3d) {
		u32 *r_nctl = &shared_vreg[svoff];

		iova_nr3d_ctl = shared_vreg_iova + svoff * 4ULL;
		r_nctl[0] = (en_snrs ? BIT(0) : 0U) |
			    (en_tnr  ? (BIT(3) | (idi_mode ? 0U : (BIT(16) | BIT(17)))) : 0U) |
			    (sc_tnrmi ? BIT(6) : 0U) |
			    (sc_tnrvbi ? BIT(7) : 0U) |
			    (sc_tnrci ? BIT(9) : 0U) |
			    (en_reci ? (BIT(11) | BIT(15) | BIT(18)) : 0U); /* snrs, tnr, lbs + TNRMI/TNRVBI/TNRCI/RECI scalers */
		r_nctl[1] = 0U;                      /* NR3D_CTL_DMA_EN */
		r_nctl[2] = 0x00040000U;             /* mt8991 IMGSYS */
		r_nctl[3] = 0U;
		r_nctl[4] = 0U;                      /* 0x5010 always 0 */
		r_nctl[5] = 0U;
		r_nctl[6] = 0U;                      /* NR3D_CTL_MUX_SEL (SS mode = 0) */
		svoff += 8U;
		if (en_reci) {
			/* REC_D1_COR (DIP_A + 0x05144): COR_SL=256[15:7], COR_TH=0[6:0] */
			shared_vreg[svoff] = 0x00008000U;
			iova_rec = shared_vreg_iova + svoff * 4ULL;
			svoff += 4U;
		}
	}
	if (en_snrs) {
		u32 *r_snrs = &shared_vreg[svoff];
		const u32 *sp_a = (scale_idx == 0U) ? n1x_ov08x40_snrs_iso[prof][snr_lo] :
				  n1x_ov08x40_ms_snrs_iso[prof][min_t(u32, scale_idx - 1U, 4U)][snr_lo];
		const u32 *sp_b = (scale_idx == 0U) ? n1x_ov08x40_snrs_iso[prof][snr_hi] :
				  n1x_ov08x40_ms_snrs_iso[prof][min_t(u32, scale_idx - 1U, 4U)][snr_hi];
		u32 con1;

		iova_snrs = shared_vreg_iova + svoff * 4ULL;
		n1x_lerp_u8x4_tbl(&r_snrs[0], n1x_ov08x40_snrstbl_iso[snr_lo],
				  n1x_ov08x40_snrstbl_iso[snr_hi], 256U, snr_w);
		/*
		 * Exact SNRS_D1 (ISP8) + MSYUV F1..F5:
		 * SNRS_SLK_LINK is BIT(11) (0x800) in SNRS_CON1 (0x0c100907/0x0c10090b).
		 * ISP8 low-ISO threshold , ISO IDX_00..02,
		 * i.e. ISO <= 400) sets SNRS_ENC_ENY_disable=1, disabling SNRS_D1 at low ISO.
		 */
		con1 = ((sp_a[0] & ~0x00ff003cU) |
			n1x_lerp_bf(sp_a[0], sp_b[0], 2, 0x0fU, snr_w) |     /* SNRS_Y_FLT_IDX [5:2] */
			n1x_lerp_bf(sp_a[0], sp_b[0], 16, 0xffU, snr_w)) |   /* SNRS_TBL_BASE_STD [23:16] */
		       0xf0000000U;
		if (snr_sc_q8 != 256U)
			con1 = n1x_scale_bf_q8(con1, 16, 0xffU, snr_sc_q8);
		if (!slk_on)
			con1 &= ~BIT(11); /* SNRS_SLK_LINK = BIT(11) */
		if (snr_u == 0U || snr_iso_eff <= 400U)
			con1 &= ~(BIT(0) | BIT(1)); /* HW bypass (off or low-ISO threshold SNRS_ENC_ENY_disable) */
		else if (!cnr_on)
			con1 &= ~BIT(0); /* SNRS_ENC */
		r_snrs[256] = con1;
		r_snrs[257] = (sp_a[1] & ~0x18U) |
			      n1x_lerp_bf(sp_a[1], sp_b[1], 3, 0x03U, snr_w); /* SNRS_C_SM_EDGE [4:3] */
		r_snrs[258] = n1x_lerp_u8x4(sp_a[2], sp_b[2], snr_w);         /* SNRS_Y_NLM_ACT_TH/SL */
		r_snrs[260] = n1x_lerp_u8x4(sp_a[4], sp_b[4], snr_w); /* CEN_GAIN_LO/HI_TH */
		r_snrs[261] = n1x_lerp_u8x4(sp_a[3], sp_b[3], snr_w); /* Y_SLOPE_V/H_TH */
		r_snrs[262] = sp_a[5];
		r_snrs[263] = sp_a[6];
		r_snrs[264] = sp_a[8];
		r_snrs[265] = sp_a[7];
		r_snrs[266] = sp_a[11];
		r_snrs[267] = sp_a[10];
		r_snrs[268] = sp_a[9];
		r_snrs[269] = sp_a[13];
		r_snrs[270] = sp_a[12];
		memcpy(&r_snrs[271], &sp_a[14], 30 * sizeof(u32));
		r_snrs[272] = n1x_lerp_u8x4(sp_a[15], sp_b[15], snr_w);
		r_snrs[273] = n1x_lerp_u8x4(sp_a[16], sp_b[16], snr_w);
		r_snrs[274] = (sp_a[17] & ~0xffU) | n1x_lerp_bf(sp_a[17], sp_b[17], 0, 0xffU, snr_w);
		r_snrs[275] = (sp_a[18] & ~0x3f3f0000U) |
			      n1x_lerp_bf(sp_a[18], sp_b[18], 16, 0x3fU, snr_w) |
			      n1x_lerp_bf(sp_a[18], sp_b[18], 24, 0x3fU, snr_w);
		r_snrs[277] = n1x_lerp_u8x4(sp_a[20], sp_b[20], snr_w); /* Y_ACT_CEN_OFT/GAIN/TH */
		r_snrs[278] = (sp_a[21] & ~0x07ff07ffU) |
			      n1x_lerp_bf(sp_a[21], sp_b[21], 0, 0x7ffU, snr_w) |
			      n1x_lerp_bf(sp_a[21], sp_b[21], 16, 0x7ffU, snr_w);
		r_snrs[279] = (sp_a[22] & ~0x07ff07ffU) |
			      n1x_lerp_bf(sp_a[22], sp_b[22], 0, 0x7ffU, snr_w) |
			      n1x_lerp_bf(sp_a[22], sp_b[22], 16, 0x7ffU, snr_w);
		if (snr_sc_q8 != 256U && snr_u > 0U) {
			r_snrs[278] = n1x_scale_bf_q8(r_snrs[278], 0, 0x7ffU, snr_sc_q8);
			r_snrs[278] = n1x_scale_bf_q8(r_snrs[278], 16, 0x7ffU, snr_sc_q8);
			r_snrs[279] = n1x_scale_bf_q8(r_snrs[279], 0, 0x7ffU, snr_sc_q8);
			r_snrs[279] = n1x_scale_bf_q8(r_snrs[279], 16, 0x7ffU, snr_sc_q8);
		}
		r_snrs[280] = (sp_a[23] & ~0x07ff0000U) |
			      n1x_lerp_bf(sp_a[23], sp_b[23], 16, 0x7ffU, snr_w); /* C_REF_Y_EDGE_STD */
		r_snrs[283] = (sp_a[26] & ~0x00f000f0U) |
			      n1x_lerp_bf(sp_a[26], sp_b[26], 4, 0x0fU, snr_w) |  /* Y_L1_RNG_RAT_TH [7:4] */
			      n1x_lerp_bf(sp_a[26], sp_b[26], 20, 0x0fU, snr_w);  /* Y_L1_RNG_RAT_SL [23:20] */
		r_snrs[284] = (sp_a[27] & ~0x00003f3fU) |
			      n1x_lerp_bf(sp_a[27], sp_b[27], 0, 0x3fU, snr_w) |  /* Y_L0_HF_W [5:0] */
			      n1x_lerp_bf(sp_a[27], sp_b[27], 8, 0x3fU, snr_w);   /* Y_L1_HF_W [13:8] */
		r_snrs[287] = (sp_a[30] & ~0xffU) | n1x_lerp_bf(sp_a[30], sp_b[30], 0, 0xffU, snr_w);
		r_snrs[288] = n1x_lerp_u8x4(sp_a[31], sp_b[31], snr_w);
		r_snrs[293] = n1x_lerp_u8x4(sp_a[36], sp_b[36], snr_w);
		r_snrs[294] = (sp_a[37] & ~0x00007f00U) |
			      n1x_lerp_bf(sp_a[37], sp_b[37], 8, 0x7fU, snr_w);   /* SNRS_C_BLD [14:8] */
		/* ISP8 operating thresholds (MCNR F0/F1..F5): SNRS_P1GN_D1A = OFF at all ISOs */
		r_snrs[295] &= ~BIT(0);
		r_snrs[301] = (h << 16) | w; /* +0x4b4 size */
		r_snrs[302] = sp_a[44];
		memcpy(&r_snrs[303], slk_regs, sizeof(slk_regs)); /* +0x4bc..+0x4f4 inline SLK */
		/* SNRS_D1 ISO interpolation (bypassed at ISO <= 400) */
		memcpy(&r_snrs[320], n1x_ov08x40_snrs_ggm, sizeof(n1x_ov08x40_snrs_ggm));
		r_snrs[355] = en_reci ? sp_a[45] : (sp_a[45] & ~BIT(0)); /* clear BIT(0) if RECI OFF */
		r_snrs[356] = (sp_a[46] & ~0x0000ffffU) |
			      n1x_lerp_bf(sp_a[46], sp_b[46], 0, 0xffU, snr_w) |
			      n1x_lerp_bf(sp_a[46], sp_b[46], 8, 0xffU, snr_w);
		r_snrs[357] = sp_a[47];
		r_snrs[386] = (sp_a[48] & ~0x007f7f7fU) |
			      n1x_lerp_bf(sp_a[48], sp_b[48], 0, 0x7fU, snr_w) |
			      n1x_lerp_bf(sp_a[48], sp_b[48], 8, 0x7fU, snr_w) |
			      n1x_lerp_bf(sp_a[48], sp_b[48], 16, 0x7fU, snr_w); /* UPNR_BLD_RATE_LOW/HIGH/SLOPE */
		svoff += 388U;
	}
	if (en_tnr) {
		u32 *r_tnr = &shared_vreg[svoff];
		/* TNR_D1 scale mapping: DS2 -> min(idx,5), DS4 -> min(idx*2,5) (F0=0,F1=2,F2=4,F3=5) */
		u32 tnr_sc = min_t(u32, ds4_mode ? ((u32)scale_idx * 2U) : (u32)scale_idx, 5U);
		const u32 *tnr_a = n1x_ov08x40_tnr_var_iso[prof][tnr_sc][tnr_lo];
		const u32 *tnr_b = n1x_ov08x40_tnr_var_iso[prof][tnr_sc][tnr_hi];
		u32 fidx = min_t(u32, tnr_frame_idx, (u32)n1x_tnr_max_fidx[tnr_u]);
		bool is_coarsest = ((u32)scale_idx + 2U == (u32)scale_total);

		iova_tnr = shared_vreg_iova + svoff * 4ULL;
		for (i = 0; i < ARRAY_SIZE(n1x_ov08x40_tnr_const); i++)
			r_tnr[n1x_ov08x40_tnr_const[i].idx] = n1x_ov08x40_tnr_const[i].val;
		/* Full continuous bitfield-exact TNR_D1 across all 61 words & all scales (F0..F6) */
		for (i = 0; i < ARRAY_SIZE(n1x_ov08x40_tnr_var_idx); i++)
			r_tnr[n1x_ov08x40_tnr_var_idx[i]] =
				n1x_lerp_tnr_word(i, tnr_a[i], tnr_b[i], tnr_w);
		/*
		 * ISP8 TNR_D1 +
		 * mt8991 IMGSYS :
		 * - r_tnr[0] [27:24] = 6 (F6 IDI) or 5 (normal MCNR)
		 * - BIT(16) = TNR_FUS_SS_EN (1 ONLY on coarsest scale when !en_reci; 0 when IDI feeds RECI)
		 * - BIT(2) = first frame (fidx==0), BIT(3) = last frame (fidx==TNR_FRAME_TOTAL-2==0)
		 * - BIT(4) = finest scale (scale_idx==0), BIT(5) = coarsest MCNR scale (scale_idx==scale_total-2)
		 * - BIT(29) = TNRSO_D1 stats output enable (DMA_EN2 BIT(27))
		 */
		r_tnr[0]   = (idi_mode ? 0xd6000003U : 0xd5000003U) |
			     (en_tnrso ? BIT(29) : 0U) |
			     ((!idi_mode && is_coarsest) ? BIT(5) : 0U) |
			     ((!idi_mode && is_coarsest && !en_reci) ? BIT(16) : 0U) |
			     ((!idi_mode && fidx == 0U) ? (BIT(2) | BIT(3)) : 0U) |
			     ((!idi_mode && scale_idx == 0U) ? BIT(4) : 0U);
		r_tnr[1]   = 0x02000000U | (((u32)scale_total & 0xfU) << 16) |
			     ((fidx & 0xffU) << 8) | (u32)scale_idx;
		r_tnr[49]  = 0U;
		if (en_tnrsi || en_tnrso) {
			r_tnr[71] = 0U;                          /* +0x11c: tile_roi_x1=0, tile_roi_y1=0 */
			r_tnr[72] = ((h - 1U) << 16) | (w - 1U); /* +0x120: tile_roi_x2=w-1, tile_roi_y2=h-1 */
		}
		/*
		 * r_tnr[87] (+0x15c): keep MCNR defaults (TNR_SLK_EN BIT(5), TNR_GF_EN BIT(1)=0;
		 * OV08X40 MCNR table 9..104 & ISP8
		 * keep TNR_GF_EN=0 on MCNR and only enable BIT(1) in MFNR, so TNRSO_D1 DMA writes
		 * 40 zero u32 words per pass in MCNR in MCNR mode).
		 */
		r_tnr[87] &= ~(BIT(3) | BIT(8) | BIT(10));
		if (!slk_on)
			r_tnr[87] &= ~BIT(5); /* TNR_SLK_EN = BIT(5) */
		if (en_tnrci)
			r_tnr[87] |= BIT(3);  /* +0x15c (0xd264): enable TNRCI ME confidence map */
		if (en_tnrvbi)
			r_tnr[87] |= BIT(8);  /* +0x15c (0xd264): enable TNRVBI warp valid-bit mask */
		r_tnr[155] = 0U;          /* +0x26c */
		memcpy(&r_tnr[531], slk_regs, sizeof(slk_regs)); /* +0x84c..+0x884 inline SLK */
		r_tnr[558] = 0x0000000fU; /* +0x8b8 TILE_EDGE */
		r_tnr[565] = (((r_tnr[0] & 0x0f000000U) != 0x06000000U) ? BIT(0) : 0U) |
			     ((scale_idx == 0U) ? BIT(8) : 0U); /* +0x8d4 PAD_ON_EN */
		r_tnr[572] &= ~BIT(4);    /* +0x8f0 (0xd9f8): clear TNRLYI bit4 */
		r_tnr[810] &= ~BIT(0);    /* +0xca8 (0xddb0): clear 2nd-plane TNRCI bit0 */
		r_tnr[840] &= ~BIT(0);    /* +0xd20 (0xde28): clear aux DMA bit0 */
		/*
		 * ISP8 low-ISO threshold ,
		 * ISO IDX_00..02 <= 400) & ISP8:
		 * clear TNR_MEMA_EN (+0x2bc b0), TNR_GD_MMM_EN (+0x16c b0),
		 * and TNR_GD_MMM_EN_INDEX (+0x460 [7:0]).
		 */
		if (iso <= 400U) {
			r_tnr[175] &= ~BIT(0);
			r_tnr[91]  &= ~BIT(0);
			r_tnr[280] &= ~0xffU;
		}
		svoff += 868U;
	}

	/* Shared 3. Pass-2 HW SNR_D1 body (0x054000, 407 regs; sizes updated per-stripe) */
	if (en_snr) {
		u32 *r_snr = &shared_vreg[svoff];
		const u32 *sp_a = (scale_idx == 0U) ? n1x_ov08x40_snr_iso[prof][snr_lo] :
				  n1x_ov08x40_ms_snr_iso[prof][min_t(u32, scale_idx - 1U, 4U)][snr_lo];
		const u32 *sp_b = (scale_idx == 0U) ? n1x_ov08x40_snr_iso[prof][snr_hi] :
				  n1x_ov08x40_ms_snr_iso[prof][min_t(u32, scale_idx - 1U, 4U)][snr_hi];
		bool do_snr_tnr = en_tnr && READ_ONCE(snr_tnr_en);
		u32 sp34_a, sp34_b, sp50_a, sp50_b;
		u32 con1;

		iova_snr = shared_vreg_iova + svoff * 4ULL;
		n1x_lerp_u8x4_tbl(&r_snr[0], n1x_ov08x40_snrtbl_iso[snr_lo],
				  n1x_ov08x40_snrtbl_iso[snr_hi], 256U, snr_w);
		/*
		 * Keep SNR_TNR_LINK BIT(2) when TNR active, and SNR_SLK_LINK BIT(3) when LSC active.
		 * BIT(5..7) in SNR_CON1 (SNRAUXI/SEG/CSMCSI skin-map DMA links) MUST stay 0 (mt8991 IMGSYS
		 * clears them whenever CSMCSI_D1 DMA is inactive, otherwise SNR_D1 stalls waiting for DMA).
		 */
		con1 = (sp_a[0] & ~(BIT(5) | BIT(6) | BIT(7))) | 0xf0000000U;
		if (!do_snr_tnr)
			con1 &= ~BIT(2);
		if (!slk_on)
			con1 &= ~BIT(3);
		if (snr_lvl <= 0)
			con1 &= ~(BIT(0) | BIT(1)); /* pure HW bypass when Spatial NR=0 */
		else if (!cnr_on)
			con1 &= ~BIT(1); /* SNR_ENC */
		r_snr[256] = con1;
		memcpy(&r_snr[257], &sp_a[1], 5 * sizeof(u32));
		r_snr[262] = sp_a[7];
		r_snr[263] = sp_a[8];
		r_snr[264] = sp_a[6];
		memcpy(&r_snr[265], &sp_a[9], 53 * sizeof(u32));
		sp34_a = sp_a[34]; sp34_b = sp_b[34];
		sp50_a = sp_a[50]; sp50_b = sp_b[50];
		if (ds4_mode && scale_idx >= 1U && scale_idx <= 3U) {
			sp34_a = n1x_ov08x40_ms_snr_ds4_patch[prof][scale_idx - 1U][snr_lo][0];
			sp34_b = n1x_ov08x40_ms_snr_ds4_patch[prof][scale_idx - 1U][snr_hi][0];
			sp50_a = n1x_ov08x40_ms_snr_ds4_patch[prof][scale_idx - 1U][snr_lo][1];
			sp50_b = n1x_ov08x40_ms_snr_ds4_patch[prof][scale_idx - 1U][snr_hi][1];
		}
		/* SNR_D1 exact bitfield-preserving ISO interpolation + MSYUV F1..F5 (13-bit STDs) */
		r_snr[257] = (sp_a[1] & ~0x00ff71f8U) |
			     n1x_lerp_bf(sp_a[1], sp_b[1], 3, 0x07U, snr_w) |  /* Y_FLT2_IDX [5:3] */
			     n1x_lerp_bf(sp_a[1], sp_b[1], 6, 0x07U, snr_w) |  /* Y_FLT3_IDX [8:6] */
			     n1x_lerp_bf(sp_a[1], sp_b[1], 12, 0x07U, snr_w) | /* Y_PFLT_IDX [14:12] */
			     n1x_lerp_bf(sp_a[1], sp_b[1], 16, 0xffU, snr_w);  /* TBL_BASE_STD [23:16] */
		if (snr_iso_eff <= 400U)
			r_snr[257] |= BIT(11); /* low-ISO threshold SNR_35X35_disable (SNR_Y_L3_OFF) */
		r_snr[258] = (sp_a[2] & ~0x1f000000U) |
			     n1x_lerp_bf(sp_a[2], sp_b[2], 24, 0x03U, snr_w) | /* C_SM_EDGE [25:24] */
			     n1x_lerp_bf(sp_a[2], sp_b[2], 26, 0x07U, snr_w);  /* C_SM_EDGE_STR [28:26] */
		r_snr[262] = n1x_lerp_u8x4(sp_a[7], sp_b[7], snr_w);           /* CEN_BLD_L0..L3 */
		r_snr[263] = n1x_lerp_u8x4(sp_a[8], sp_b[8], snr_w);           /* CEN_BLD_NLM */
		r_snr[265] = n1x_lerp_u8x4(sp_a[9], sp_b[9], snr_w);           /* IPC_VAR_TH0/TH1/SL */
		r_snr[266] = n1x_lerp_u8x4(sp_a[10], sp_b[10], snr_w);         /* IPC_EDGE_TH0/TH1/SL */
		r_snr[275] = n1x_lerp_u8x4(sp_a[19], sp_b[19], snr_w);
		r_snr[276] = n1x_lerp_u8x4(sp_a[20], sp_b[20], snr_w);
		r_snr[277] = (sp_a[21] & ~0xffU) | n1x_lerp_bf(sp_a[21], sp_b[21], 0, 0xffU, snr_w);
		r_snr[289] = (sp_a[33] & ~0x1fff1fffU) |
			     n1x_lerp_bf(sp_a[33], sp_b[33], 0, 0x1fffU, snr_w) |
			     n1x_lerp_bf(sp_a[33], sp_b[33], 16, 0x1fffU, snr_w);
		r_snr[290] = (sp34_a & ~0x1fff1fffU) |
			     n1x_lerp_bf(sp34_a, sp34_b, 0, 0x1fffU, snr_w) |
			     n1x_lerp_bf(sp34_a, sp34_b, 16, 0x1fffU, snr_w);
		r_snr[291] = (sp_a[35] & ~0x1fff0000U) |
			     n1x_lerp_bf(sp_a[35], sp_b[35], 16, 0x1fffU, snr_w); /* Y_L2_REF_C_STD */
		r_snr[292] = (sp_a[36] & ~0x1fff1fffU) |
			     n1x_lerp_bf(sp_a[36], sp_b[36], 0, 0x1fffU, snr_w) |
			     n1x_lerp_bf(sp_a[36], sp_b[36], 16, 0x1fffU, snr_w);
		r_snr[293] = (sp_a[37] & ~0x1fff1fffU) |
			     n1x_lerp_bf(sp_a[37], sp_b[37], 0, 0x1fffU, snr_w) |
			     n1x_lerp_bf(sp_a[37], sp_b[37], 16, 0x1fffU, snr_w);
		if (snr_sc_q8 != 256U && snr_u > 0U) {
			r_snr[257] = n1x_scale_bf_q8(r_snr[257], 16, 0xffU, snr_sc_q8);
			r_snr[289] = n1x_scale_bf_q8(r_snr[289], 0, 0x1fffU, snr_sc_q8);
			r_snr[289] = n1x_scale_bf_q8(r_snr[289], 16, 0x1fffU, snr_sc_q8);
			r_snr[290] = n1x_scale_bf_q8(r_snr[290], 0, 0x1fffU, snr_sc_q8);
			r_snr[290] = n1x_scale_bf_q8(r_snr[290], 16, 0x1fffU, snr_sc_q8);
			r_snr[292] = n1x_scale_bf_q8(r_snr[292], 0, 0x1fffU, snr_sc_q8);
			r_snr[292] = n1x_scale_bf_q8(r_snr[292], 16, 0x1fffU, snr_sc_q8);
		}
		r_snr[306] = (sp50_a & ~0x0000fff0U) |
			     n1x_lerp_bf(sp50_a, sp50_b, 4, 0x0fU, snr_w) |  /* L1_RNG_RAT_TH [7:4] */
			     n1x_lerp_bf(sp50_a, sp50_b, 8, 0x0fU, snr_w) |  /* L2_RNG_RAT_TH [11:8] */
			     n1x_lerp_bf(sp50_a, sp50_b, 12, 0x0fU, snr_w);  /* L3_RNG_RAT_TH [15:12] */
		r_snr[307] = n1x_lerp_u8x4(sp_a[51], sp_b[51], snr_w);
		r_snr[310] = n1x_lerp_u8x4(sp_a[54], sp_b[54], snr_w);           /* HF_ACT_Y0..Y3 */
		r_snr[311] = n1x_lerp_u8x4(sp_a[55], sp_b[55], snr_w);           /* HF_ACT_Y4, SP0..SP2 */
		r_snr[312] = (sp_a[56] & ~0xff00003fU) |
			     n1x_lerp_sbf(sp_a[56], sp_b[56], 0, 6U, snr_w) |    /* HF_ACT_SP3 signed 6b [5:0] */
			     n1x_lerp_bf(sp_a[56], sp_b[56], 24, 0xffU, snr_w);  /* SNR_Y_DITH [31:24] */
		r_snr[317] = n1x_lerp_u8x4(sp_a[61], sp_b[61], snr_w);           /* SNR_C_BLD, C_DITH_U/V */
		memcpy(&r_snr[319], &sp_a[62], 15 * sizeof(u32));
		/* SNR_D1 (ISP8): interpolate r_snr[327] (+0x51c, sp_a[70]) P1GN gains */
		r_snr[327] = (sp_a[70] & ~0x00007ffeU) |
			     n1x_lerp_bf(sp_a[70], sp_b[70], 1, 0x0fU, snr_w) |  /* SNR_P1GN_GAIN_PRC [4:1] */
			     n1x_lerp_bf(sp_a[70], sp_b[70], 5, 0x1fU, snr_w) |  /* SNR_P1GN_C_GAIN [9:5] */
			     n1x_lerp_bf(sp_a[70], sp_b[70], 10, 0x1fU, snr_w);  /* SNR_P1GN_CEN_GAIN [14:10] */
		memcpy(&r_snr[343], &sp_a[77], 11 * sizeof(u32));
		if (do_snr_tnr) {
			/* Multi-scale SNR-TNR coupling for DS2 (0..5) vs DS4 (0..3) */
			const u32 *st_a = ds4_mode ?
					  n1x_ov08x40_snr_tnr_ds4_iso[prof][min_t(u32, scale_idx, 3U)][snr_lo] :
					  n1x_ov08x40_snr_tnr_iso[prof][min_t(u32, scale_idx, 5U)][snr_lo];
			const u32 *st_b = ds4_mode ?
					  n1x_ov08x40_snr_tnr_ds4_iso[prof][min_t(u32, scale_idx, 3U)][snr_hi] :
					  n1x_ov08x40_snr_tnr_iso[prof][min_t(u32, scale_idx, 5U)][snr_hi];

			r_snr[318] = n1x_lerp_u8x4(st_a[0], st_b[0], snr_w);
			r_snr[357] = st_a[1]; /* SNR_TNR_MODE = 0 (linear weight space, TNR_WTC_MODE=0) */
			for (i = 2U; i < 11U; i++)
				r_snr[356U + i] = n1x_lerp_u8x4(st_a[i], st_b[i], snr_w);
		}
		r_snr[367] = (h << 16) | w;
		/*
		 * ISP8 operating thresholds (MCNR F0 = ON, F1..F4 = OFF) &
		 * table : SNR_CNT_D1A (0x545c4..0x5461c)
		 * suppresses low-saturation chroma tint/color noise in shadows/midtones.
		 */
		if (scale_idx == 0U && snr_lvl > 0 && cnr_on) {
			memcpy(&r_snr[369], n1x_ov08x40_snrcnt_f0, sizeof(n1x_ov08x40_snrcnt_f0));
			if (!slk_on)
				r_snr[369] &= ~BIT(1); /* SNR_CNT_SLK_LINK = BIT(1) */
		}
		memcpy(&r_snr[392], slk_regs, sizeof(slk_regs)); /* +0x620..+0x658 inline SLK */
		svoff += 408U;
	}

	/* Shared 3b. Pass-2 HW TNC_D1 (0x57000 1230 regs + 0x58340 129 regs + 0x59000 514 regs + 0x5a000 33 regs + 0x5a090 4913 C3D LUT) */
	if (en_tnc) {
		static const u32 n1x_c3d_bins[16] = {
			0x00000100U, 0x02000300U, 0x04000500U, 0x06000700U,
			0x08000900U, 0x0a000b00U, 0x0c000d00U, 0x0e000f00U,
			0x10001200U, 0x14001600U, 0x18001a00U, 0x1c001e00U,
			0x20002400U, 0x28002c00U, 0x30003400U, 0x38003c00U,
		};
		u32 *r_tnc0, *r_tnc1, *r_tnc2, *r_c3d;

		/* id=119: 0x57000 (1230 regs: BCE_FORMAT, BLK_NUM, BLK_ALPHA, BLK_SIZE, tile regs, CDTM, 1188-word 12x9x33 LUT) */
		r_tnc0 = &shared_vreg[svoff];
		iova_tnc0 = shared_vreg_iova + svoff * 4ULL;
		if (scale_idx == 0U && en_bce)
			cam->s0_tnc0_ptr = r_tnc0;
		if (en_bce) {
			u32 x_sft = 4U, y_sft = 2U, tmp, x_alpha, y_alpha;

			bce_blk_wd = max_t(u32, DIV_ROUND_UP(w, bce_blk_x), min_t(u32, 60U, w / bce_blk_x));
			bce_blk_ht = DIV_ROUND_UP(h, bce_blk_y);
			for (tmp = (w + 256U) >> 9; tmp; tmp >>= 1)
				x_sft++;
			x_alpha = ((1U << (x_sft + 9U)) + ((bce_blk_wd + 1U) >> 1)) / bce_blk_wd;
			for (tmp = (h + 256U) >> 9; tmp; tmp >>= 1)
				y_sft++;
			y_alpha = ((1U << (y_sft + 9U)) + ((bce_blk_ht + 1U) >> 1)) / bce_blk_ht;

			r_tnc0[0] = 2U << 8; /* 0x57000 TNC_BCE_FORMAT: 2 = 33-bin 10-bit LUT */
			r_tnc0[1] = (bce_blk_y << 16) | bce_blk_x; /* 0x57004 TNC_BCE_BLK_NUM */
			r_tnc0[2] = (y_sft << 28) | ((y_alpha & 0x1ffU) << 16) |
				    (x_sft << 12) | (x_alpha & 0x1ffU); /* 0x57008 TNC_BCE_BLK_ALPHA */
			r_tnc0[3] = (bce_blk_ht << 16) | bce_blk_wd; /* 0x5700c TNC_BCE_BLK_SIZE */
			r_tnc0[4] = ((bce_blk_x - 1U) << 16) | (bce_blk_y - 1U); /* 0x57010 */
			r_tnc0[5] = (w - 1U) - (bce_blk_x - 1U) * bce_blk_wd;    /* 0x57014 */
			r_tnc0[6] = (h - 1U) - (bce_blk_y - 1U) * bce_blk_ht;    /* 0x57018 */
			if (cam->bce_curve_valid) {
				memcpy(&r_tnc0[42], cam->bce_lut_cache,
				       sizeof(cam->bce_lut_cache));
			} else {
				u32 bi, wi;

				for (bi = 0U; bi < 108U; bi++) {
					for (wi = 0U; wi < 11U; wi++) {
						u32 k0 = wi * 3U;
						u32 y0 = min_t(u32, k0 * 32U, 1023U);
						u32 y1 = min_t(u32, (k0 + 1U) * 32U, 1023U);
						u32 y2 = min_t(u32, (k0 + 2U) * 32U, 1023U);

						r_tnc0[42U + bi * 11U + wi] =
							y0 | (y1 << 10) | (y2 << 20);
					}
				}
			}
		}
		svoff += 1232U;

		/* id=120: 0x58340 (129 regs: Y2R/R2Y, HFE, HFR, TNC_SIZE, TILE_EDGE, MODULE_EN, KC_FORMAT, KC_CURVE_Y000..Y128) */
		{
			bool en_kc = en_bce && cam->kc_curve_valid;

			r_tnc1 = &shared_vreg[svoff];
			iova_tnc1 = shared_vreg_iova + svoff * 4ULL;
			if (scale_idx == 0U && en_bce)
				cam->s0_tnc1_ptr = r_tnc1;
			memcpy(&r_tnc1[0], n1x_ov08x40_tnc_y2r_r2y, sizeof(n1x_ov08x40_tnc_y2r_r2y));
			/* OV08X40 TNC HFE & HFR tables are verified identical across all 8 ISO anchors */
			memcpy(&r_tnc1[12], n1x_ov08x40_tnchfe_iso[0], sizeof(n1x_ov08x40_tnchfe_iso[0])); /* 0x58370 */
			memcpy(&r_tnc1[33], n1x_ov08x40_tnchfr_iso[0], sizeof(n1x_ov08x40_tnchfr_iso[0])); /* 0x583c4 */
			r_tnc1[43] = (w << 16) | h;              /* 0x583ec TNC_SIZE (w hi16, h lo16!) */
			r_tnc1[44] = 0x0000000fU;                /* 0x583f0 TILE_EDGE */
			r_tnc1[45] = BIT(0) | (en_bce ? BIT(2) : 0U) |
				     (en_kc ? BIT(3) : 0U) | (en_c3d ? BIT(4) : 0U); /* 0x583f4 TNC_MODULE_EN */
			if (en_c3d)
				r_tnc1[54] = 1U;                 /* 0x58418 (ISP8) */
			r_tnc1[55] = 0U;                         /* 0x5841c TNC_KC_FORMAT: 0 = 129-point 12-bit LUT */
			if (en_kc)
				memcpy(&r_tnc1[56], cam->kc_curve_cache, sizeof(cam->kc_curve_cache)); /* 0x58420..0x58520 */
			svoff += 132U;
		}

		/* id=121: 0x59000 (514 regs: TGGM 0..256 + TIGGM 257..513; exact ISP8) */
		r_tnc2 = &shared_vreg[svoff];
		iova_tnc2 = shared_vreg_iova + svoff * 4ULL;
		if (cam->iggm_valid) {
			for (i = 0U; i < 256U; i++) {
				u32 g10 = (u32)cam->ggm_lut[i] & 0x3ffU;

				/* TNC_TGGM_LUT packs 3x10-bit (R,G,B) per word (ISP8) */
				r_tnc2[i] = g10 | (g10 << 10) | (g10 << 20);
			}
			r_tnc2[256] = 0x000f07feU;       /* 0x59400 TGGM_CTRL: LNR=0, END_VAR=1023 */
			memcpy(&r_tnc2[257], cam->iggm_lut, 256U * sizeof(u32));
			r_tnc2[513] = 0x01fffffeU;       /* 0x59804 TIGGM_CTRL: LNR=0, END_VAR=4095 */
		} else {
			r_tnc2[256] = 1U;                /* 0x59400 TGGM_CTRL: bypass */
			r_tnc2[513] = 1U;                /* 0x59804 TIGGM_CTRL: bypass */
		}
		svoff += 516U;

		/* id=122: 0x5a000 (33 regs: C3D_CTL + 16 bin-boundary regs) */
		r_c3d = &shared_vreg[svoff];
		iova_c3d_ctl = shared_vreg_iova + svoff * 4ULL;
		r_c3d[0]  = en_c3d ? 0x00000010U : 0U;   /* 0x5a000 C3D_CFG: BIT(4)=17x17x17 (ISP8) */
		r_c3d[8]  = (h << 16) | w;               /* 0x5a020 C3D_SIZE (h hi16, w lo16!) */
		memcpy(&r_c3d[14], n1x_c3d_bins, sizeof(n1x_c3d_bins)); /* 0x5a038..0x5a074 */
		r_c3d[31] = 0x00000009U;                 /* 0x5a07c */
		r_c3d[32] = 0x12345678U;                 /* 0x5a080 */
		svoff += 36U;

		if (en_c3d) {
			n1x_dip_update_c3d_lut(cam);
			iova_c3d_lut = shared_vreg_iova + svoff * 4ULL;
			memcpy(&shared_vreg[svoff], cam->c3d_lut_cache, sizeof(cam->c3d_lut_cache));
			svoff += 4916U;
		}
	}

	/* Shared 4. Pass-2 HW EECNR_D1 body (0x064040, 113 regs; sizes updated per-stripe) */
	if (en_eecnr) {
		u32 *r_ee = &shared_vreg[svoff];
		const u32 *ep_a = (scale_idx == 0U) ? n1x_ov08x40_ee_iso[prof][iso_lo] :
				  n1x_ov08x40_ms_ee_f1_iso[prof][iso_lo];
		const u32 *ep_b = (scale_idx == 0U) ? n1x_ov08x40_ee_iso[prof][iso_hi] :
				  n1x_ov08x40_ms_ee_f1_iso[prof][iso_hi];
		const u32 *cp_a = (scale_idx == 0U) ? n1x_ov08x40_cnr_iso[prof][iso_lo] :
				  n1x_ov08x40_ms_cnr_iso[prof][min_t(u32, scale_idx - 1U, 4U)][iso_lo];
		const u32 *cp_b = (scale_idx == 0U) ? n1x_ov08x40_cnr_iso[prof][iso_hi] :
				  n1x_ov08x40_ms_cnr_iso[prof][min_t(u32, scale_idx - 1U, 4U)][iso_hi];
		const u32 *ap_a = n1x_ov08x40_abf_iso[prof][iso_lo];
		const u32 *ap_b = n1x_ov08x40_abf_iso[prof][iso_hi];
		u32 ee_ctrl = (scale_idx >= 2U) ? 0U : ep_a[0];
		u32 cnr_ctrl = slk_on ? cp_a[0] : (cp_a[0] & ~BIT(7)); /* keep CNR_SLK_LINK BIT(7) */
		u32 abf_ctrl = (scale_idx >= 1U) ? 0U :
			       ((ap_a[0] & ~0x00001800U) |
				n1x_lerp_bf(ap_a[0], ap_b[0], 11, 0x03U, iso_w)); /* ABF_NSR_IDX [12:11] */
		u32 sh = (u32)clamp_t(s32, sharp_lvl, 0, 10);

		iova_ee = shared_vreg_iova + svoff * 4ULL;
		if (sh == 0U)
			ee_ctrl &= ~BIT(0);
		if (iso <= 400U)
			ee_ctrl &= ~BIT(1); /* low-ISO threshold EECA_disable */
		if (!cnr_on) {
			cnr_ctrl &= ~BIT(0);
			abf_ctrl &= ~BIT(0);
		}
		r_ee[0] = ee_ctrl;
		r_ee[1] = 0x0000000fU; /* TILE_EDGE */
		r_ee[2] = 1U;
		memcpy(&r_ee[3], &ep_a[1], 35 * sizeof(u32));
		/* EE_D1 + MSYUV_F1_EE exact bitfield-preserving ISO interpolation */
		r_ee[5]  = (ep_a[3] & ~0xff000000U) |
			   n1x_lerp_bf(ep_a[3], ep_b[3], 24, 0xffU, iso_w);   /* FLT_CORE_TH [31:24] */
		r_ee[6]  = n1x_lerp_u8x4(ep_a[4], ep_b[4], iso_w);
		r_ee[7]  = (ep_a[5] & ~0x3fffffffU) |
			   n1x_lerp_bf(ep_a[5], ep_b[5], 0, 0x3ffU, iso_w) |  /* LUMA_MOD_Y0 [9:0] */
			   n1x_lerp_bf(ep_a[5], ep_b[5], 10, 0x3ffU, iso_w) | /* LUMA_MOD_Y1 [19:10] */
			   n1x_lerp_bf(ep_a[5], ep_b[5], 20, 0x3ffU, iso_w);  /* LUMA_MOD_Y2 [29:20] */
		r_ee[8]  = (ep_a[6] & ~0x3fffffffU) |
			   n1x_lerp_bf(ep_a[6], ep_b[6], 0, 0x3ffU, iso_w) |  /* LUMA_MOD_Y3 [9:0] */
			   n1x_lerp_bf(ep_a[6], ep_b[6], 10, 0x3ffU, iso_w) | /* LUMA_MOD_Y4 [19:10] */
			   n1x_lerp_bf(ep_a[6], ep_b[6], 20, 0x3ffU, iso_w);  /* LUMA_MOD_Y5 [29:20] */
		r_ee[9]  = (ep_a[7] & ~0x07ffffffU) |
			   n1x_lerp_bf(ep_a[7], ep_b[7], 0, 0x1ffU, iso_w) |  /* SLNK_GN_Y0 [8:0] */
			   n1x_lerp_bf(ep_a[7], ep_b[7], 9, 0x1ffU, iso_w) |  /* SLNK_GN_Y1 [17:9] */
			   n1x_lerp_bf(ep_a[7], ep_b[7], 18, 0x1ffU, iso_w);  /* SLNK_GN_Y2 [26:18] */
		for (i = 8U; i <= 11U; i++)
			r_ee[2U + i] = ((i >= 10U) ?
					n1x_lerp_sbf(ep_a[i], ep_b[i], 0, 8U, iso_w) : /* GLUT_S3/S4 signed 8b! */
					n1x_lerp_bf(ep_a[i], ep_b[i], 0, 0xffU, iso_w)) |
				       n1x_lerp_bf(ep_a[i], ep_b[i], 8, 0xffU, iso_w) |
				       n1x_lerp_bf(ep_a[i], ep_b[i], 16, 0x3ffU, iso_w) |
				       (ep_a[i] & 0xfc000000U);
		r_ee[14] = (ep_a[12] & ~0xffU) |
			   n1x_lerp_sbf(ep_a[12], ep_b[12], 0, 8U, iso_w);    /* GLUT_S5 signed 8b [7:0] */
		r_ee[15] = (ep_a[13] & ~0x0000ffffU) |
			   n1x_lerp_bf(ep_a[13], ep_b[13], 0, 0xffU, iso_w) |
			   n1x_lerp_bf(ep_a[13], ep_b[13], 8, 0xffU, iso_w);
		r_ee[16] = (ep_a[14] & ~0xffU) |
			   n1x_lerp_bf(ep_a[14], ep_b[14], 0, 0x0fU, iso_w) | /* RESP_SMO_STR [3:0] */
			   n1x_lerp_bf(ep_a[14], ep_b[14], 4, 0x0fU, iso_w);  /* OVRSH_CLIP_STR [7:4] */
		r_ee[17] = n1x_lerp_u8x4(ep_a[15], ep_b[15], iso_w);
		r_ee[18] = (ep_a[16] & ~0x0000ffffU) |
			   n1x_lerp_bf(ep_a[16], ep_b[16], 0, 0xffU, iso_w) |
			   n1x_lerp_bf(ep_a[16], ep_b[16], 8, 0xffU, iso_w);
		r_ee[19] = (ep_a[17] & ~0x0000ffffU) |
			   n1x_lerp_bf(ep_a[17], ep_b[17], 0, 0xffU, iso_w) |
			   n1x_lerp_bf(ep_a[17], ep_b[17], 8, 0xffU, iso_w);
		r_ee[20] = n1x_lerp_u8x4(ep_a[18], ep_b[18], iso_w);
		r_ee[21] = (ep_a[19] & ~0x000fff00U) |
			   n1x_lerp_bf(ep_a[19], ep_b[19], 8, 0x0fU, iso_w) |  /* LUMA_CNTST_LV [11:8] */
			   n1x_lerp_bf(ep_a[19], ep_b[19], 12, 0x0fU, iso_w) | /* LUMA_MINI [15:12] */
			   n1x_lerp_bf(ep_a[19], ep_b[19], 16, 0x0fU, iso_w);  /* LUMA_MAXI [19:16] */
		r_ee[38] = 0U; /* EE_AI_GAIN off */
		/*
		 * Scale true EE_D1 master sharpening gain (r_ee[18] = EE_GN_CTRL_2:
		 * EE_MASTER_GN_NEG[7:0] & EE_MASTER_GN_POS[15:8], nominal 13..16) and
		 * max edge response clip (r_ee[17][7:0] = EE_RESP_CLIP, nominal 18)
		 * strictly from user Sharpness (default 5 = nominal baseline).
		 */
		{
			u32 scale_q8 = (sh * 256U + 2U) / 5U;

			if (sh > 0U && scale_q8 != 256U) {
				u32 gn = r_ee[18];
				u32 gneg = min_t(u32, ((gn & 0xffU) * scale_q8 + 128U) >> 8, 255U);
				u32 gpos = min_t(u32, (((gn >> 8) & 0xffU) * scale_q8 + 128U) >> 8, 255U);
				u32 cl = r_ee[17];
				u32 rclip = clamp_t(u32, ((cl & 0xffU) * scale_q8 + 128U) >> 8, 4U, 255U);

				r_ee[18] = (gn & ~0xffffU) | gneg | (gpos << 8);
				r_ee[17] = (cl & ~0xffU) | rclip;
			}
		}
		memcpy(&r_ee[42], &ep_a[36], 3 * sizeof(u32));
		r_ee[48] = cnr_ctrl;
		memcpy(&r_ee[49], &cp_a[1], 14 * sizeof(u32));
		/* CNR_D1 exact bitfield-preserving ISO interpolation + MSYUV F1..F5 (13-bit STDs) */
		r_ee[53] = n1x_lerp_u8x4(cp_a[5], cp_b[5], iso_w);
		r_ee[54] = n1x_lerp_u8x4(cp_a[6], cp_b[6], iso_w);
		r_ee[57] = (cp_a[9] & ~0x1fff1fffU) |
			   n1x_lerp_bf(cp_a[9], cp_b[9], 0, 0x1fffU, iso_w) |
			   n1x_lerp_bf(cp_a[9], cp_b[9], 16, 0x1fffU, iso_w);
		r_ee[58] = (cp_a[10] & ~0x1fff1fffU) |
			   n1x_lerp_bf(cp_a[10], cp_b[10], 0, 0x1fffU, iso_w) |
			   n1x_lerp_bf(cp_a[10], cp_b[10], 16, 0x1fffU, iso_w);
		r_ee[59] = n1x_lerp_u8x4(cp_a[11], cp_b[11], iso_w);
		r_ee[60] = n1x_lerp_bf(cp_a[12], cp_b[12], 0, 0xffU, iso_w) |
			   n1x_lerp_sbf(cp_a[12], cp_b[12], 8, 8U, iso_w) |  /* signed 8b SP0 [15:8]! */
			   n1x_lerp_bf(cp_a[12], cp_b[12], 16, 0xffU, iso_w) |
			   n1x_lerp_bf(cp_a[12], cp_b[12], 24, 0xffU, iso_w);
		r_ee[61] = (cp_a[13] & ~0x00ffffffU) |
			   n1x_lerp_sbf(cp_a[13], cp_b[13], 0, 8U, iso_w) |  /* signed 8b SP1 [7:0] */
			   n1x_lerp_sbf(cp_a[13], cp_b[13], 8, 8U, iso_w) |  /* signed 8b SP2 [15:8] */
			   n1x_lerp_sbf(cp_a[13], cp_b[13], 16, 8U, iso_w);  /* signed 8b SP3 [23:16] */
		r_ee[62] = (cp_a[14] & ~0x0ffff87fU) |
			   n1x_lerp_bf(cp_a[14], cp_b[14], 0, 0x7fU, iso_w) |  /* CNR_C_BLD [6:0] */
			   n1x_lerp_bf(cp_a[14], cp_b[14], 11, 0x3fU, iso_w) | /* CNR_C_DITH_U [16:11] */
			   n1x_lerp_bf(cp_a[14], cp_b[14], 17, 0x3fU, iso_w) | /* CNR_C_DITH_V [22:17] */
			   n1x_lerp_bf(cp_a[14], cp_b[14], 23, 0x03U, iso_w) | /* CNR_C_SM_EDGE [24:23] */
			   n1x_lerp_bf(cp_a[14], cp_b[14], 25, 0x07U, iso_w);  /* CNR_C_SM_EDGE_STR [27:25] */
		r_ee[68] = abf_ctrl;
		memcpy(&r_ee[69], &ap_a[1], 10 * sizeof(u32));
		/* ABF_D1 exact bitfield-preserving ISO interpolation across ALL 9 ISO-varying words */
		r_ee[69] = (ap_a[1] & ~0x3fffU) |
			   n1x_lerp_bf(ap_a[1], ap_b[1], 0, 0x3fU, iso_w) |   /* ABF_BF_U_OFST [5:0] */
			   n1x_lerp_bf(ap_a[1], ap_b[1], 6, 0x0fU, iso_w) |   /* ABF_NSR_R2_GAIN [9:6] */
			   n1x_lerp_bf(ap_a[1], ap_b[1], 10, 0x0fU, iso_w);   /* ABF_NSR_R1_GAIN [13:10] */
		r_ee[71] = n1x_lerp_u8x4(ap_a[3], ap_b[3], iso_w);
		r_ee[72] = n1x_lerp_u8x4(ap_a[4], ap_b[4], iso_w);
		r_ee[73] = n1x_lerp_u8x4(ap_a[5], ap_b[5], iso_w);
		r_ee[74] = (ap_a[6] & ~0x03ff03ffU) |
			   n1x_lerp_bf(ap_a[6], ap_b[6], 0, 0x3ffU, iso_w) |  /* ABF_Y_SP0 unsigned 10b */
			   n1x_lerp_sbf(ap_a[6], ap_b[6], 16, 10U, iso_w);    /* ABF_Y_SP1 signed 10b! */
		r_ee[75] = (ap_a[7] & ~0x03ff03ffU) |
			   n1x_lerp_bf(ap_a[7], ap_b[7], 0, 0x3ffU, iso_w) |  /* ABF_CX_SP0 unsigned 10b */
			   n1x_lerp_sbf(ap_a[7], ap_b[7], 16, 10U, iso_w);    /* ABF_CX_SP1 signed 10b! */
		r_ee[76] = (ap_a[8] & ~0x03ff03ffU) |
			   n1x_lerp_bf(ap_a[8], ap_b[8], 0, 0x3ffU, iso_w) |  /* ABF_CY_SP0 unsigned 10b */
			   n1x_lerp_sbf(ap_a[8], ap_b[8], 16, 10U, iso_w);    /* ABF_CY_SP1 signed 10b! */
		r_ee[77] = n1x_lerp_u8x4(ap_a[9], ap_b[9], iso_w);
		r_ee[95]  = (h << 16) | w;
		memcpy(&r_ee[98], slk_regs, sizeof(slk_regs)); /* +0x188..+0x1c0 CNR inline SLK */
		svoff += 116U;
	}

	/* Shared 5. Pass-2 HW ANS_D1 body (0x064380, 34 regs: AKS + SPK; sizes updated per-stripe) */
	if (en_ans) {
		u32 *r_ans = &shared_vreg[svoff];
		const u32 *aks = n1x_ov08x40_aks_iso[prof][0]; /* verified constant across all 8 ISO anchors */
		const u32 *spk_a = n1x_ov08x40_spk_iso[prof][snr_lo];
		const u32 *spk_b = n1x_ov08x40_spk_iso[prof][snr_hi];

		iova_ans = shared_vreg_iova + svoff * 4ULL;
		/*
		 * ISP8 operating thresholds :
		 * ISO <= 400 (IDX_00..02): ANS_SPK_D1A = OFF
		 * FPS >= 50 & ISO <= 400: ANS_AKS_D1A = OFF & ANS_SPK_D1A = OFF
		 */
		{
			bool top_spk_on = (iso > 400U);
			bool top_aks_on = !(cam->fps >= 50U && iso <= 400U);

			r_ans[0] = (snr_lvl > 0) ?
				   ((top_aks_on ? (aks[0] & 1U) : 0U) |
				    (top_spk_on ? (spk_a[0] & 2U) : 0U)) : 0U; /* AKS_EN | SPK_EN */
		}
		r_ans[1] = 0x0000000fU;                   /* TILE_EDGE */
		r_ans[2] = (h << 16) | w;                 /* AKS_SIZE */
		memcpy(&r_ans[3], &aks[1], 3 * sizeof(u32));
		memcpy(&r_ans[6], &spk_a[1], 10 * sizeof(u32));
		/* SPK_D1 linear ISO interpolation of spk[7] (r_ans[12]) */
		r_ans[12] = (spk_a[7] & ~0x0000ffffU) |
			    n1x_lerp_bf(spk_a[7], spk_b[7], 0, 0xffU, snr_w) |
			    n1x_lerp_bf(spk_a[7], spk_b[7], 8, 0xffU, snr_w);
		r_ans[16] = slk_on ? spk_a[11] : (spk_a[11] & ~BIT(0)); /* keep SPK_SLK_LINK BIT(0) */
		r_ans[17] = spk_a[12];
		r_ans[18] = spk_a[13];
		memcpy(&r_ans[19], slk_regs, sizeof(slk_regs)); /* +0x4c..+0x84 SPK inline SLK */
		svoff += 36U;
	}

	/* GCE0 packet header (emitted once per frame) */
	for (i = 0; i < ARRAY_SIZE(cg_clr_addrs); i++)
		gce_emit_write(cmds, &ncmds, &last_hi, cg_clr_addrs[i], 0xffffffffU);

	gce_emit_write(cmds, &ncmds, &last_hi, 0x34100084U, 0x1U);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34100250U, 0x0U);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34100260U, 0x0U);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34100308U, 0x11U);

	/* Input/Output DMA BASE_ADDR (per-stripe x-offsets use OFST_ADDR in CQ!) */
	if (!en_wpe_eis_dl) {
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34101200U, lower_32_bits(in_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34101204U, upper_32_bits(in_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34101270U, lower_32_bits(in_iova + in_y_sz));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34101274U, upper_32_bits(in_iova + in_y_sz));
	}
	if (en_vipi_dma) {
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34161200U, lower_32_bits(prev_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34161204U, upper_32_bits(prev_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34161240U, lower_32_bits(prev_iova + vipi_y_sz));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34161244U, upper_32_bits(prev_iova + vipi_y_sz));
	}
	{
		/* IMGSYS_MAIN Direct Link fabric :
		 * b0=DL_EN (DIP_A->PQDIP_B when b15=0), b8=WPE_EIS->DIP(WIF_D1), b11=OMC_TNR->DIP(WIF_D2) */
		u32 dl_mux = (en_wpe_dl || en_wpe_eis_dl || en_pqdip_dl) ?
			     (0x1U | (en_wpe_eis_dl ? 0x100U : 0U) | (en_wpe_dl ? 0x800U : 0U)) : 0U;
		gce_emit_write(cmds, &ncmds, &last_hi, 0x3400004cU, dl_mux);
	}
	if (en_pqdip_dl) {
		static const struct { u32 off; u32 val; } pqdip_dl_init_tbl[] = {
			{ 0x0068U, 0x80000000U }, { 0x0078U, 0x00000000U },
			{ 0x0088U, 0x00000000U }, { 0x0098U, 0x00000000U },
			{ 0x00b0U, 0x00000000U }, { 0x0180U, 0x00000001U },
			{ 0x0208U, 0x00000011U }, { 0x00b0U, 0x0000003fU },
			{ 0x00b4U, 0x80000000U }, { 0x0348U, 0x00000001U },
		};

		/* PD 11 CG unmask + PQDIP_B DL mux=2 (DIP->PQDIP_B: mt8991 IMGSYS) + one-time init */
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34500008U, 0xffffffffU);
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34520008U, 0xffffffffU);
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34550000U, 0x2U);
		if (!cam->pqdip_inited) {
			gce_emit_write(cmds, &ncmds, &last_hi, 0x34000058U, 0xffffffffU);
			for (i = 0; i < ARRAY_SIZE(pqdip_dl_init_tbl); i++)
				gce_emit_write(cmds, &ncmds, &last_hi,
					       0x34510000U + pqdip_dl_init_tbl[i].off,
					       pqdip_dl_init_tbl[i].val);
		}
	}
	if (en_wpe_eis_dl) {
		u64 wmap_x_iova = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_WPE_WMAP_X;
		u64 wmap_y_iova = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_WPE_WMAP_Y;

		n1x_wpe_eis_update_grid(cam, w, h, READ_ONCE(wpe_eis_ldc_k1));
		if (!cam->wpe_eis_inited) {
			gce_emit_write(cmds, &ncmds, &last_hi, 0x34200034U, 1U);
			gce_emit_write(cmds, &ncmds, &last_hi, 0x34200034U, 4U);
			gce_emit_write(cmds, &ncmds, &last_hi, 0x34200034U, 0U);
			for (i = 0; i < ARRAY_SIZE(wpe_eis_init_tbl); i++)
				gce_emit_write(cmds, &ncmds, &last_hi,
					       0x34200000U + wpe_eis_init_tbl[i].off,
					       wpe_eis_init_tbl[i].val);
		}
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34200014U, 0x80000000U);
		gce_emit_write(cmds, &ncmds, &last_hi, 0x342000c8U, 0x80000000U);
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34200640U, lower_32_bits(wmap_x_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34200644U, upper_32_bits(wmap_x_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34200480U, lower_32_bits(wmap_x_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34200484U, upper_32_bits(wmap_x_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x342006c0U, lower_32_bits(wmap_y_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x342006c4U, upper_32_bits(wmap_y_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34200740U, lower_32_bits(wmap_y_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34200744U, upper_32_bits(wmap_y_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34200b4cU, lower_32_bits(in_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34200b50U, upper_32_bits(in_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34200b60U, lower_32_bits(in_iova + in_y_sz));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34200b64U, upper_32_bits(in_iova + in_y_sz));
	}
	if (en_wpe_dl) {
		u32 mv_slot = (cam->me_frame_cnt > 0U) ? ((cam->me_frame_cnt - 1U) & 1U) : 0U;
		u64 mv0_iova = IMGSYS_ME_WORK_IOVA + (mv_slot ? ME_OFF_MV_L0_1 : ME_OFF_MV_L0_0);

		/* PD 11 OMC_TNR CG (0x34500008 + 0x34520008) */
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34500008U, 0xffffffffU);
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34520008U, 0xffffffffU);
		if (!cam->wpe_inited) {
			for (i = 0; i < ARRAY_SIZE(omc_init_tbl); i++)
				gce_emit_write(cmds, &ncmds, &last_hi,
					       0x34540000U + omc_init_tbl[i].off,
					       omc_init_tbl[i].val);
			gce_emit_write(cmds, &ncmds, &last_hi, 0x34540c00U, 0x000c0000U);
		}
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34540014U, 0x80000000U);
		gce_emit_write(cmds, &ncmds, &last_hi, 0x345400c8U, 0x80000000U);
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34540400U, lower_32_bits(mv0_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34540404U, upper_32_bits(mv0_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34540b4cU, lower_32_bits(prev_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34540b50U, upper_32_bits(prev_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34540b60U, lower_32_bits(prev_iova + ref_y_sz));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34540b64U, upper_32_bits(prev_iova + ref_y_sz));
	}
	if (en_tnrwi) {
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34101520U, lower_32_bits(tnrwi_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34101524U, upper_32_bits(tnrwi_iova));
	}
	if (en_tnrsi) {
		gce_emit_write(cmds, &ncmds, &last_hi, 0x341016a0U, lower_32_bits(ms->tnrsi_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x341016a4U, upper_32_bits(ms->tnrsi_iova));
	}
	if (en_tnrmi) {
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34101560U, lower_32_bits(ms->tnrmi_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34101564U, upper_32_bits(ms->tnrmi_iova));
	}
	if (en_tnrci) {
		gce_emit_write(cmds, &ncmds, &last_hi, 0x341015a0U, lower_32_bits(ms->tnrci_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x341015a4U, upper_32_bits(ms->tnrci_iova));
	}
	if (en_tnrvbi) {
		gce_emit_write(cmds, &ncmds, &last_hi, 0x341015e0U, lower_32_bits(ms->tnrvbi_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x341015e4U, upper_32_bits(ms->tnrvbi_iova));
	}
	if (en_reci) {
		gce_emit_write(cmds, &ncmds, &last_hi, 0x341017a0U, lower_32_bits(ms->reci_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x341017a4U, upper_32_bits(ms->reci_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x341017e0U, lower_32_bits(ms->reci_iova + rec_y_sz));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x341017e4U, upper_32_bits(ms->reci_iova + rec_y_sz));
	}
	if (en_tnrwo) {
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34102420U, lower_32_bits(tnrwo_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34102424U, upper_32_bits(tnrwo_iova));
	}
	if (en_tnrmo) {
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34102470U, lower_32_bits(ms->tnrmo_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34102474U, upper_32_bits(ms->tnrmo_iova));
	}
	if (en_tnrso) {
		gce_emit_write(cmds, &ncmds, &last_hi, 0x341024c0U, lower_32_bits(ms->tnrso_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x341024c4U, upper_32_bits(ms->tnrso_iova));
	}
	if (en_img3o) {
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34161a40U, lower_32_bits(out_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34161a44U, upper_32_bits(out_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34161af0U, lower_32_bits(out_iova + out_y_sz));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34161af4U, upper_32_bits(out_iova + out_y_sz));
	}
	if (en_img4o) {
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34161d00U, lower_32_bits(ms->img4o_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34161d04U, upper_32_bits(ms->img4o_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34161db0U, lower_32_bits(ms->img4o_iova + ref_y_sz));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34161db4U, upper_32_bits(ms->img4o_iova + ref_y_sz));
	}

	/* DIPCTL_INT1..9_EN */
	gce_emit_write(cmds, &ncmds, &last_hi, 0x3410008cU, 0xfffffe1eU);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34100098U, 0xffff8003U);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x341000a4U, 0xfffeffffU);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x341000b0U, 0x01ffff01U);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x341000bcU, 0x01ffffffU);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x341000c8U, 0x01ffffffU);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x341000d4U, 0x8f307ff3U);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x341000e0U, 0x0007ffffU);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x341000ecU, 0x0007ffffU);

	/* Chain vertical stripes (<= 512px input width with overlap halo cropped by C02_D1_PCRP0) */
	for (s = 0; s < n_stripes; s++) {
		u32 x0 = zoom_roi_stripes ? st_x0[s] : (use_tiling ? (s * tile_out_w) : 0U);
		u32 w_out = zoom_roi_stripes ? st_w[s] : (use_tiling ? min_t(u32, tile_out_w, w - x0) : w);
		u32 left_pad = (use_tiling && x0 >= halo) ? halo : 0U;
		u32 right_pad = (use_tiling && (x0 + w_out + halo) <= w) ? halo : 0U;
		u32 in_x0 = x0 - left_pad;
		u32 in_w = left_pad + w_out + right_pad;
		struct dip_cq_desc *descs = (struct dip_cq_desc *)((u8 *)cam->dip_cq_cpu + cq_base + s * 0x800U);
		u64 cq_iova = IMGSYS_CQ_IOVA + cq_base + s * 0x800ULL;
		u32 *sv = (u32 *)((u8 *)cam->dip_cq_cpu + cq_base + sv_base + s * 0x1000U);
		u64 sv_iova = IMGSYS_CQ_IOVA + cq_base + sv_base + s * 0x1000ULL;
		u32 ndesc = 0, loff = 0, desc_bytes;
		bool pq_stripe_on = false;
		u32 pq_ox0 = 0U, pq_ow = 0U, pq_mcrp_x0 = 0U, pq_mcrp_x1 = 0U;
		u32 pq_iw = 0U, pq_h_int = 0U, pq_h_sub = 0U;

		memset(sv, 0, 0x1000U);

		if (en_pqdip_dl) {
			if (pq_zoom_q8 == 256U && (pq_down_h || pq_out_w == w)) {
				pq_stripe_on = true;
				pq_ox0 = (u32)div_u64((u64)x0 * pq_out_w, w);
				pq_ow  = (u32)div_u64((u64)w_out * pq_out_w, w);
				pq_mcrp_x0 = left_pad;
				pq_mcrp_x1 = left_pad + w_out - 1U;
				pq_iw = w_out;
				pq_h_int = 0U;
				pq_h_sub = 0U;
			} else if (x0 + w_out > pq_crop_x && x0 < pq_crop_x + pq_crop_w) {
				u32 ox_s = (x0 <= pq_crop_x) ? 0U :
					   ((u32)div_u64((u64)(x0 - pq_crop_x) * pq_out_w, pq_crop_w) & ~1U);
				u32 ox_e = (x0 + w_out >= pq_crop_x + pq_crop_w) ? pq_out_w :
					   ((u32)div_u64((u64)(x0 + w_out - pq_crop_x) * pq_out_w, pq_crop_w) & ~1U);

				if (ox_e > ox_s) {
					pq_ox0 = ox_s;
					pq_ow  = ox_e - ox_s;
					if (!pq_down_h) {
						u64 p0 = (u64)pq_ox0 * (u64)pq_step_h;
						u64 p1 = (u64)(pq_ox0 + pq_ow - 1U) * (u64)pq_step_h;
						s32 raw_ix0 = (s32)(p0 >> 15) - 3;
						s32 raw_ix1 = (s32)(p1 >> 15) + 4;
						u32 ix0 = (u32)clamp_t(s32, raw_ix0, 0, (s32)pq_crop_w - 8) & ~1U;
						u32 ix1 = min_t(u32, (u32)max_t(s32, raw_ix1, (s32)ix0 + 7) | 1U, pq_crop_w - 1U);
						s32 rel_x0 = (s32)(pq_crop_x + ix0) - (s32)in_x0;
						s32 rel_x1 = (s32)(pq_crop_x + ix1) - (s32)in_x0;

						if (rel_x0 < 0) {
							ix0 = (in_x0 > pq_crop_x) ? (in_x0 - pq_crop_x) : 0U;
							rel_x0 = (s32)(pq_crop_x + ix0) - (s32)in_x0;
						}
						if (rel_x1 >= (s32)in_w) {
							rel_x1 = (s32)in_w - 1;
							ix1 = in_x0 + (u32)rel_x1 - pq_crop_x;
						}
						pq_mcrp_x0 = (u32)rel_x0;
						pq_mcrp_x1 = (u32)rel_x1;
						pq_iw = pq_mcrp_x1 - pq_mcrp_x0 + 1U;
						pq_h_int = (u32)(p0 >> 15) - ix0;
						pq_h_sub = (u32)(p0 & 0x7fffU);
						pq_stripe_on = true;
					} else {
						u32 ix0 = (u32)div_u64((u64)pq_ox0 * pq_crop_w, pq_out_w) & ~1U;
						u32 ix1 = min_t(u32,
								(u32)div_u64((u64)(pq_ox0 + pq_ow) * pq_crop_w + pq_out_w - 1ULL,
									     pq_out_w) | 1U,
								pq_crop_w - 1U);
						u64 rem = (u64)pq_ox0 * pq_crop_w - (u64)ix0 * pq_out_w;
						s32 rel_x0 = (s32)(pq_crop_x + ix0) - (s32)in_x0;
						s32 rel_x1 = (s32)(pq_crop_x + ix1) - (s32)in_x0;

						if (rel_x0 < 0)
							rel_x0 = 0;
						if (rel_x1 >= (s32)in_w)
							rel_x1 = (s32)in_w - 1;
						pq_mcrp_x0 = (u32)rel_x0;
						pq_mcrp_x1 = (u32)rel_x1;
						pq_iw = pq_mcrp_x1 - pq_mcrp_x0 + 1U;
						pq_h_int = 0U;
						pq_h_sub = (u32)div_u64(rem << 20, pq_crop_w) & 0xfffffU;
						pq_stripe_on = true;
					}
				}
			}
		}

		if ((en_tnrsi && s > 0U) || (en_pqdip_dl && !pq_stripe_on)) {
			memcpy(&sv[loff], r_ctl0, 9U * sizeof(u32));
			if (en_tnrsi && s > 0U)
				sv[loff + 4] &= ~BIT(16); /* tile_tnrsi_d1: tile 0 only */
			if (en_pqdip_dl && !pq_stripe_on)
				sv[loff + 3] &= ~0x2c000000U; /* non-ROI zoom stripe: disable WIF_D4/MCRP_D1 */
			dip_cq_add(descs, &ndesc, 0x00010U, 9U, sv_iova + loff * 4ULL);
			loff += 12U;
		} else {
			dip_cq_add(descs, &ndesc, 0x00010U, 9U, iova_ctl0);
		}
		dip_cq_add(descs, &ndesc, 0x00048U, 6U, iova_ctl1);

		if (en_nr3d) {
			u32 cx = (in_w - 1U) << 16;
			u32 cy = (h - 1U) << 16;

			dip_cq_add(descs, &ndesc, 0x05000U, 7U, iova_nr3d_ctl);
			if (en_reci && s == 0U)
				dip_cq_add(descs, &ndesc, 0x05144U, 1U, iova_rec);
			/* NR3D internal croppers: 0x5040 (Y in), 0x50e0 (UV in), [0x860c SNRS], [0x5080/0x5120 VIPI], 0x6d90 (TNR) */
			sv[loff + 0] = 1U;
			sv[loff + 1] = cx;
			sv[loff + 2] = cy;
			dip_cq_add(descs, &ndesc, 0x05040U, 5U, sv_iova + loff * 4ULL);
			dip_cq_add(descs, &ndesc, 0x050e0U, 3U, sv_iova + loff * 4ULL);
			if (en_snrs)
				dip_cq_add(descs, &ndesc, 0x0860cU, 7U, sv_iova + loff * 4ULL);
			if (en_vipi)
				dip_cq_add(descs, &ndesc, 0x05120U, 3U, sv_iova + loff * 4ULL);
			loff += 8U;

			/* 0x5080 & 0x5120 MUST ONLY be enabled when VIPI is active ! */
			if (en_vipi) {
				sv[loff + 0] = 3U; /* bit0 | bit1 */
				sv[loff + 1] = cx; sv[loff + 2] = cy;
				sv[loff + 3] = cx; sv[loff + 4] = cy;
				dip_cq_add(descs, &ndesc, 0x05080U, 5U, sv_iova + loff * 4ULL);
			} else {
				sv[loff + 0] = 0U;
				dip_cq_add(descs, &ndesc, 0x05080U, 5U, sv_iova + loff * 4ULL);
				dip_cq_add(descs, &ndesc, 0x05120U, 3U, sv_iova + loff * 4ULL);
			}
			loff += 8U;

			if (!en_snrs) {
				sv[loff + 0] = 0U;
				dip_cq_add(descs, &ndesc, 0x0860cU, 7U, sv_iova + loff * 4ULL);
				loff += 8U;
			}

			sv[loff + 0]  = (en_vipi ? 0x00000b83U : 0x00000281U) |
					(en_tnrwi ? BIT(3) : 0U) |
					(en_reci ? BIT(13) : 0U); /* bits 0,7,9 (+ 1,8,11 VIPI, + 3 TNRWI, + 13 RECI) */
			sv[loff + 1]  = cx; sv[loff + 2]  = cy;
			if (en_tnrwi) {
				sv[loff + 7] = cx; sv[loff + 8] = cy;
			}
			sv[loff + 15] = cx; sv[loff + 16] = cy;
			sv[loff + 19] = cx; sv[loff + 20] = cy;
			if (en_vipi) {
				sv[loff + 3]  = cx; sv[loff + 4]  = cy;
				sv[loff + 17] = cx; sv[loff + 18] = cy;
				sv[loff + 23] = cx; sv[loff + 24] = cy;
			}
			if (en_reci) {
				sv[loff + 27] = cx; sv[loff + 28] = cy;
			}
			dip_cq_add(descs, &ndesc, 0x06d90U, 33U, sv_iova + loff * 4ULL);
			loff += 36U;
		} else if (s == 0U) {
			/* Explicitly clear NR3D_CTL_EN + internal croppers when NR3D disabled mid-stream */
			sv[loff + 0] = 0U;
			dip_cq_add(descs, &ndesc, 0x05000U, 7U, sv_iova + loff * 4ULL);
			dip_cq_add(descs, &ndesc, 0x05040U, 5U, sv_iova + loff * 4ULL);
			dip_cq_add(descs, &ndesc, 0x05080U, 5U, sv_iova + loff * 4ULL);
			dip_cq_add(descs, &ndesc, 0x050e0U, 3U, sv_iova + loff * 4ULL);
			dip_cq_add(descs, &ndesc, 0x05120U, 3U, sv_iova + loff * 4ULL);
			dip_cq_add(descs, &ndesc, 0x0860cU, 7U, sv_iova + loff * 4ULL);
			dip_cq_add(descs, &ndesc, 0x08400U, 1U, sv_iova + loff * 4ULL);
			dip_cq_add(descs, &ndesc, 0x06000U, 1U, sv_iova + loff * 4ULL);
			loff += 8U;
		}

		if (en_snrs) {
			if (s == 0U)
				dip_cq_add(descs, &ndesc, 0x08000U, 387U, iova_snrs);
			sv[loff + 0] = (h << 16) | in_w;
			sv[loff + 1] = slk_regs[8] + in_x0 * slk_regs[4]; /* SLK_XOFF (+0x4dc) */
			dip_cq_add(descs, &ndesc, 0x084b4U, 1U, sv_iova + (loff + 0) * 4ULL);
			dip_cq_add(descs, &ndesc, 0x084dcU, 1U, sv_iova + (loff + 1) * 4ULL);
			dip_cq_add(descs, &ndesc, 0x084f4U, 1U, sv_iova + (loff + 0) * 4ULL);
			loff += 2U;
		} else if (en_nr3d) {
			/* explicitly clear SNRS_CON1 (0x08400) when SNRS disabled */
			sv[loff] = 0U;
			dip_cq_add(descs, &ndesc, 0x08400U, 1U, sv_iova + loff * 4ULL);
			loff += 2U;
		}

		if (en_tnr) {
			u32 wh = (h << 16) | in_w;

			if (s == 0U)
				dip_cq_add(descs, &ndesc, 0x06000U, 868U, iova_tnr);
			sv[loff + 0] = wh;
			sv[loff + 1] = 0U;
			sv[loff + 2] = wh;
			sv[loff + 3] = 0U;
			sv[loff + 4] = 0U;
			sv[loff + 5] = ((h - 1U) << 16) | (in_w - 1U);
			sv[loff + 6] = slk_regs[8] + in_x0 * slk_regs[4]; /* TNR SLK_XOFF (+0x86c) */
			dip_cq_add(descs, &ndesc, 0x06010U, 1U, sv_iova + (loff + 0) * 4ULL);
			dip_cq_add(descs, &ndesc, 0x0611cU, 2U, sv_iova + (loff + 4) * 4ULL);
			dip_cq_add(descs, &ndesc, 0x0686cU, 1U, sv_iova + (loff + 6) * 4ULL);
			dip_cq_add(descs, &ndesc, 0x06884U, 1U, sv_iova + (loff + 0) * 4ULL);
			dip_cq_add(descs, &ndesc, 0x068d8U, 4U, sv_iova + (loff + 0) * 4ULL);
			loff += 8U;

			if (en_vipi_dma) {
				u32 v_x0 = vipi_10b ? ((in_x0 * 5U) / 4U) : in_x0;
				u32 v_w  = vipi_10b ? ((in_w * 5U) / 4U) : in_w;

				/* DIP_B DMA_TOP (0x610bc): 0x0202 normal DRAM for both 8b NV12 & 10b U02A (0x12 is SLC!) */
				sv[loff + 0] = 0x00000202U;
				dip_cq_add(descs, &ndesc, 0x610bcU, 1U, sv_iova + loff * 4ULL);
				loff += 2U;

				dip_fill_dma14(&sv[loff], v_x0, v_w, h, vipi_stride, 0x2f0U);
				dip_cq_add(descs, &ndesc, 0x61208U, 14U, sv_iova + loff * 4ULL);
				loff += 16U;

				dip_fill_dma14(&sv[loff], v_x0, v_w, h >> 1, vipi_stride, 0x178U);
				dip_cq_add(descs, &ndesc, 0x61248U, 14U, sv_iova + loff * 4ULL);
				loff += 16U;
			}
			/*
			 * DIP_A DMA_TOP (0x010c0..0x010cc):
			 * set normal DRAM attribute 0x02 on EVERY active NR3D/TNR RDMA port:
			 * 0x10c0: [28:24]=TNRSI
			 * 0x10c4: [4:0]=TNRWI, [12:8]=TNRMI
			 * 0x10c8: [4:0]=TNRVBI, [20:16]=TNRCI
			 * 0x10cc: [12:8]=RECI, [20:16]=RECBI
			 */
			sv[loff + 0] = (en_tnrsi && s == 0U) ? 0x02000000U : 0U;
			sv[loff + 1] = (en_tnrwi ? 0x00000002U : 0U) |
				       (en_tnrmi ? 0x00000200U : 0U);
			sv[loff + 2] = (en_tnrvbi ? 0x00000002U : 0U) |
				       (en_tnrci ? 0x00020000U : 0U);
			sv[loff + 3] = en_reci ? 0x00020200U : 0U;
			dip_cq_add(descs, &ndesc, 0x010c0U, 4U, sv_iova + loff * 4ULL);
			loff += 4U;

			if (en_tnrwi) {
				dip_fill_dma14(&sv[loff], in_x0, in_w, h, ALIGN(w, 16U), 0x1f8U);
				dip_cq_add(descs, &ndesc, 0x01528U, 14U, sv_iova + loff * 4ULL);
				loff += 16U;
			}
			if (en_tnrsi && s == 0U) {
				/* TNRSI_D1 (0x016a8, 14 regs, FIFO=0x80, BUS_SIZE=3 MT32): 40x1 u32 = 160B */
				dip_fill_dma14(&sv[loff], 0U, 160U, 1U, 160U, 0x80U);
				sv[loff + 5] = 0x03000000U; /* BASIC: BUS_SIZE = 3 (32-bit STA_4BYTE) */
				dip_cq_add(descs, &ndesc, 0x016a8U, 14U, sv_iova + loff * 4ULL);
				loff += 16U;
			}
			if (en_tnrmi) {
				u32 mi_w = ms->tnrmi_w ? ms->tnrmi_w : w;

				dip_emit_nr3d_scaled_in(sv, &loff, sv_iova, descs, &ndesc,
							0x01568U, 0x051c0U, 0x80U,
							mi_w, ms->tnrmi_h ? ms->tnrmi_h : h,
							ALIGN(mi_w, 16U),
							w, h, in_x0, in_w, sc_tnrmi);
			}
			if (en_tnrci) {
				u32 ci_w = ms->tnrci_w ? ms->tnrci_w : w;

				dip_emit_nr3d_scaled_in(sv, &loff, sv_iova, descs, &ndesc,
							0x015a8U, 0x05280U, 0x80U,
							ci_w, ms->tnrci_h ? ms->tnrci_h : h,
							ALIGN(ci_w, 16U),
							w, h, in_x0, in_w, sc_tnrci);
			}
			if (en_tnrvbi)
				dip_emit_nr3d_scaled_in(sv, &loff, sv_iova, descs, &ndesc,
							0x015e8U, 0x05200U, 0x1f8U,
							ms->tnrvbi_w, ms->tnrvbi_h,
							ms->tnrvbi_w,
							w, h, in_x0, in_w, sc_tnrvbi);
			if (en_reci)
				dip_emit_nr3d_reci_pair(sv, &loff, sv_iova, descs, &ndesc,
							ms->reci_w, ms->reci_h, rec_10b,
							w, h, in_x0, in_w);
			if (en_tnrwo) {
				/* TNRWO_D1 (0x02428, 13 regs, FIFO=0x80 per) */
				dip_fill_dma14(&sv[loff], in_x0, in_w, h, ALIGN(w, 16U), 0x80U);
				dip_cq_add(descs, &ndesc, 0x02428U, 13U, sv_iova + loff * 4ULL);
				loff += 16U;
			}
			if (en_tnrmo) {
				/*
				 * TNRMO_D1 (0x2478..0x24ac, 14 DMA regs) + TNRMO_D1_PCRP0 (0x24b0..0x24b8):
				 * crop tile halo [left_pad .. left_pad + w_out - 1] and write clean (x0, w_out)
				 * with 16-byte aligned stride .
				 */
				dip_fill_dma14(&sv[loff], x0, w_out, h, ALIGN(w, 16U), 0x1f8U);
				sv[loff + 14] = 1U;
				sv[loff + 15] = ((left_pad + w_out - 1U) << 16) | left_pad;
				sv[loff + 16] = (h - 1U) << 16;
				dip_cq_add(descs, &ndesc, 0x02478U, 17U, sv_iova + loff * 4ULL);
				loff += 20U;
			}
			if (en_tnrmo || en_tnrso || en_tnrwo) {
				/* DIP_A DMA_TOP 0x10e0 : [4:0]=TNRMO, [12:8]=TNRSO, [20:16]=TNRWO */
				sv[loff] = (en_tnrmo ? 0x00000002U : 0U) |
					   (en_tnrso ? 0x00000200U : 0U) |
					   (en_tnrwo ? 0x00020000U : 0U);
				dip_cq_add(descs, &ndesc, 0x010e0U, 1U, sv_iova + loff * 4ULL);
				loff += 2U;
			}
			if (en_tnrso) {
				/* TNRSO_D1 (0x024c8, 13 regs, FIFO=0xfc, BUS_SIZE=3 MT32 per mt8991 IMGSYS port 0x2e): 40x1 u32 = 160B */
				dip_fill_dma14(&sv[loff], 0U, 160U, 1U, 160U, 0xfcU);
				sv[loff + 5] = 0x03000000U; /* BASIC: BUS_SIZE=3 (MT32); BIT(22) is IMG2O port 0x28 only */
				dip_cq_add(descs, &ndesc, 0x024c8U, 13U, sv_iova + loff * 4ULL);
				loff += 16U;
			}
		} else if (en_nr3d && s == 0U) {
			sv[loff] = 0U;
			dip_cq_add(descs, &ndesc, 0x06000U, 1U, sv_iova + loff * 4ULL);
			loff += 2U;
		}

		if (en_snr) {
			if (s == 0U)
				dip_cq_add(descs, &ndesc, 0x54000U, 407U, iova_snr);
			/* Per-stripe SNR_SIZE (+0x5bc), SNR SLK_XOFF (+0x640), & SLK_SIZE (+0x658) */
			sv[loff + 0] = (h << 16) | in_w;
			sv[loff + 1] = slk_regs[8] + in_x0 * slk_regs[4];
			dip_cq_add(descs, &ndesc, 0x545bcU, 1U, sv_iova + (loff + 0) * 4ULL);
			dip_cq_add(descs, &ndesc, 0x54640U, 1U, sv_iova + (loff + 1) * 4ULL);
			dip_cq_add(descs, &ndesc, 0x54658U, 1U, sv_iova + (loff + 0) * 4ULL);
			loff += 2U;

			if (en_ndg) {
				dip_fill_ndg6(&sv[loff], in_w, h, (cam->frame_cnt + s) * 2654435761U);
				dip_cq_add(descs, &ndesc, 0x54780U, 6U, sv_iova + loff * 4ULL);
				loff += 8U;

				dip_fill_ndg6(&sv[loff], in_w >> 1, h >> 1, (cam->frame_cnt + s + 17U) * 2654435761U);
				dip_cq_add(descs, &ndesc, 0x547c0U, 6U, sv_iova + loff * 4ULL);
				loff += 8U;
			}
		} else if (s == 0U) {
			sv[loff] = 0U;
			dip_cq_add(descs, &ndesc, 0x54400U, 1U, sv_iova + loff * 4ULL);
			loff += 2U;
		}

		if (en_tnc) {
			if (s == 0U) {
				dip_cq_add(descs, &ndesc, 0x57000U, 1230U, iova_tnc0);
				dip_cq_add(descs, &ndesc, 0x58340U, 129U, iova_tnc1);
				dip_cq_add(descs, &ndesc, 0x59000U, 514U, iova_tnc2);
				dip_cq_add(descs, &ndesc, 0x5a000U, 33U, iova_c3d_ctl);
				if (en_c3d)
					dip_cq_add(descs, &ndesc, 0x5a090U, 4913U, iova_c3d_lut);
			}
			/* Per-stripe TNC_SIZE (0x583ec: w hi16, h lo16), C3D_SIZE (0x5a020: h hi16, w lo16), TNC_PCRP0 (0x5ef00) */
			sv[loff + 0] = (in_w << 16) | h;
			sv[loff + 1] = (h << 16) | in_w;
			sv[loff + 2] = 1U;
			sv[loff + 3] = (in_w - 1U) << 16;
			sv[loff + 4] = (h - 1U) << 16;
			dip_cq_add(descs, &ndesc, 0x583ecU, 1U, sv_iova + (loff + 0) * 4ULL);
			dip_cq_add(descs, &ndesc, 0x5a020U, 1U, sv_iova + (loff + 1) * 4ULL);
			dip_cq_add(descs, &ndesc, 0x5ef00U, 3U, sv_iova + (loff + 2) * 4ULL);
			loff += 8U;

			/* Per-stripe TNC_BCE tile bounds (0x57010..0x57018 TNC_BCE tile) */
			if (en_bce) {
				u32 in_x1 = in_x0 + in_w - 1U;
				u32 bx0 = in_x0 / bce_blk_wd;
				u32 bx1 = in_x1 / bce_blk_wd;
				u32 by1 = (h - 1U) / bce_blk_ht;
				u32 fx = in_x0 - bx0 * bce_blk_wd;
				u32 lx = in_x1 - bx1 * bce_blk_wd;
				u32 ly = (h - 1U) - by1 * bce_blk_ht;

				sv[loff + 0] = (bx0 << 24) | (bx1 << 16) | by1;
				sv[loff + 1] = (fx << 16) | lx;
				sv[loff + 2] = ly;
				dip_cq_add(descs, &ndesc, 0x57010U, 3U, sv_iova + loff * 4ULL);
				loff += 4U;
			}
		}

		if (en_eecnr) {
			if (s == 0U)
				dip_cq_add(descs, &ndesc, 0x64040U, 113U, iova_ee);
			/* Per-stripe EE_SIZE (0x641bc), CNR SLK_XOFF (0x641e8), & CNR SLK_SIZE (0x64200) */
			sv[loff + 0] = (h << 16) | in_w;
			sv[loff + 1] = slk_regs[8] + in_x0 * slk_regs[4];
			dip_cq_add(descs, &ndesc, 0x641bcU, 1U, sv_iova + (loff + 0) * 4ULL);
			dip_cq_add(descs, &ndesc, 0x641e8U, 1U, sv_iova + (loff + 1) * 4ULL);
			dip_cq_add(descs, &ndesc, 0x64200U, 1U, sv_iova + (loff + 0) * 4ULL);
			loff += 2U;

			if (en_ndg) {
				dip_fill_ndg6(&sv[loff], in_w >> 1, h >> 1, (cam->frame_cnt + s + 37U) * 2654435761U);
				dip_cq_add(descs, &ndesc, 0x64240U, 6U, sv_iova + loff * 4ULL);
				loff += 8U;
			}
		}

		if (en_ans) {
			if (s == 0U)
				dip_cq_add(descs, &ndesc, 0x64380U, 34U, iova_ans);
			/* Per-stripe AKS_SIZE (0x64388), SPK SLK_XOFF (0x643ec), & SPK SLK_SIZE (0x64404) */
			sv[loff + 0] = (h << 16) | in_w;
			sv[loff + 1] = slk_regs[8] + in_x0 * slk_regs[4];
			dip_cq_add(descs, &ndesc, 0x64388U, 1U, sv_iova + (loff + 0) * 4ULL);
			dip_cq_add(descs, &ndesc, 0x643ecU, 1U, sv_iova + (loff + 1) * 4ULL);
			dip_cq_add(descs, &ndesc, 0x64404U, 1U, sv_iova + (loff + 0) * 4ULL);
			loff += 2U;
		} else if (s == 0U) {
			sv[loff] = 0U;
			dip_cq_add(descs, &ndesc, 0x64380U, 1U, sv_iova + loff * 4ULL);
			loff += 2U;
		}

		/* C02_D1_PCRP0 (0x646d4..0x646dc): crop halo [left_pad .. left_pad + w_out - 1] before PLNW_D1 */
		if (en_img3o) {
			sv[loff + 0] = use_tiling ? 1U : 0U;
			sv[loff + 1] = ((left_pad + w_out - 1U) << 16) | left_pad;
			sv[loff + 2] = (h - 1U) << 16;
			dip_cq_add(descs, &ndesc, 0x646d4U, 3U, sv_iova + loff * 4ULL);
			loff += 4U;
		}
		/* DIP_A -> PQDIP_B Direct Link: C02_D2 (0x64840, 5 regs) + C02_D2_PCRP0 (0x64854, 3 regs) +
		 * WIF_D4 (0x64880=0xf) + MCRP_D1 (0x65000..0x65004) */
		if (pq_stripe_on) {
			sv[loff + 0] = 0U;                     /* 0x64840 C02_D2_CON1 */
			sv[loff + 1] = 0x0000000fU;            /* 0x64844 C02_D2_CON2 (w25=0xf) */
			sv[loff + 2] = (in_w - 1U) << 16;      /* 0x64848 C02_D2_CROP_CON1 */
			sv[loff + 3] = (h - 1U) << 16;         /* 0x6484c C02_D2_CROP_CON2 */
			sv[loff + 4] = (in_w << 16) | h;       /* 0x64850 C02_D2_IMG_SIZE */
			dip_cq_add(descs, &ndesc, 0x64840U, 5U, sv_iova + loff * 4ULL);
			loff += 6U;

			sv[loff + 0] = 1U;                     /* 0x64854 C02_D2_PCRP0 EN */
			sv[loff + 1] = (in_w - 1U) << 16;      /* 0x64858 C02_D2_PCRP0 X */
			sv[loff + 2] = (h - 1U) << 16;         /* 0x6485c C02_D2_PCRP0 Y */
			dip_cq_add(descs, &ndesc, 0x64854U, 3U, sv_iova + loff * 4ULL);
			loff += 4U;

			sv[loff + 0] = 0x0000000fU;            /* 0x64880 WIF_D4 */
			dip_cq_add(descs, &ndesc, 0x64880U, 1U, sv_iova + loff * 4ULL);
			sv[loff + 1] = (pq_mcrp_x1 << 16) | pq_mcrp_x0;
			sv[loff + 2] = ((pq_crop_y + pq_crop_h - 1U) << 16) | pq_crop_y;
			dip_cq_add(descs, &ndesc, 0x65000U, 2U, sv_iova + (loff + 1U) * 4ULL);
			loff += 4U;
		} else if (en_pqdip_dl) {
			sv[loff + 0] = 0U;
			dip_cq_add(descs, &ndesc, 0x64854U, 1U, sv_iova + loff * 4ULL);
			loff += 2U;
		}

		/* IMGI_D1 (0x01208) + IMGBI_D1 (0x01278): 10-bit U02A or 8-bit NV12 — skipped on WIF_D1 DL */
		if (!en_wpe_eis_dl) {
			bool pad16 = in_10b && ((in_w & 63U) != 0U);
			u32 i_x0 = in_10b ? ((in_x0 * 5U) / 4U) : in_x0;
			u32 i_w  = in_10b ? (pad16 ? ALIGN((in_w * 5U) / 4U, 16U) : ((in_w * 5U) / 4U)) : in_w;

			dip_fill_dma14(&sv[loff], i_x0, i_w, h, in_stride, 0x2f0U);
			dip_cq_add(descs, &ndesc, 0x01208U, 14U, sv_iova + loff * 4ULL);
			loff += 16U;

			dip_fill_dma14(&sv[loff], i_x0, i_w, h >> 1, in_stride, 0x178U);
			dip_cq_add(descs, &ndesc, 0x01278U, 14U, sv_iova + loff * 4ULL);
			loff += 16U;
		}

		/* UNP_D1 (0x09000) + UNP_D2 (0x09040) & PAK_D1 (0x64740) + PAK_D2 (0x64780) */
		{
			bool pad16 = in_10b && ((in_w & 63U) != 0U);
			sv[loff + 0] = pad16 ? (((in_w * 10U) & 0x7fU) << 8) : 0U;
			sv[loff + 1] = 0U;
			if (!en_wpe_eis_dl) {
				dip_cq_add(descs, &ndesc, 0x09000U, 2U, sv_iova + loff * 4ULL);
				dip_cq_add(descs, &ndesc, 0x09040U, 2U, sv_iova + loff * 4ULL);
			}
			if (en_img3o) {
				sv[loff + 2] = 0x000c0000U; /* PAK_D1_CON (0x64740) & PAK_D2_CON (0x64780) */
				dip_cq_add(descs, &ndesc, 0x64740U, 1U, sv_iova + (loff + 2) * 4ULL);
				dip_cq_add(descs, &ndesc, 0x64780U, 1U, sv_iova + (loff + 2) * 4ULL);
			}
			loff += 4U;
		}

		/* Output WDMA IMG3O/IMG3BO (skipped when PQDIP_B DL writes final NV12 directly!) + PLNW_D1 size */
		if (en_img3o) {
			u32 o_x0 = out_10b ? ((x0 * 5U) / 4U) : x0;
			u32 o_w  = out_10b ? ((w_out * 5U) / 4U) : w_out;

			dip_fill_dma14(&sv[loff], o_x0, o_w, h, out_stride, 0x2f0U);
			dip_cq_add(descs, &ndesc, 0x61a48U, 14U, sv_iova + loff * 4ULL);
			loff += 16U;

			dip_fill_dma14(&sv[loff], o_x0, o_w, h >> 1, out_stride, 0x178U);
			dip_cq_add(descs, &ndesc, 0x61af8U, 14U, sv_iova + loff * 4ULL);
			loff += 16U;

			sv[loff] = (w_out << 16) | h;
			dip_cq_add(descs, &ndesc, 0x64700U, 1U, sv_iova + loff * 4ULL);
			loff += 4U;
		}

		if (en_img4o) {
			/*
			 * IMG4O pre-TNC TNR ref:
			 * PLNW_D2 (0x65300) + PCRP0 (0x65304) ->
			 * Y: DRZS8T_D2 (0x65600, 1:1) -> PAK_D6 (0x68100) -> IMG4O (0x61d08)
			 * UV: DRZH2N_D2 (0x65580/0x655cc, 1:1) -> PAK_D7 (0x68140) -> IMG4BO (0x61db8)
			 */
			sv[loff + 0] = (in_w << 16) | h;
			sv[loff + 1] = use_tiling ? 1U : 0U;
			sv[loff + 2] = ((left_pad + w_out - 1U) << 16) | left_pad;
			sv[loff + 3] = (h - 1U) << 16;
			dip_cq_add(descs, &ndesc, 0x65300U, 4U, sv_iova + loff * 4ULL);
			loff += 4U;

			/* DRZS8T_D2 (Luma 1:1) */
			sv[loff + 0] = 0x1f1f0001U; /* EN=1, h_tbl=31, v_tbl=31 */
			sv[loff + 1] = (h << 16) | w_out;
			sv[loff + 2] = (h << 16) | w_out;
			sv[loff + 3] = 32768U; /* H_STEP = 1.0 Q15 */
			sv[loff + 4] = 32768U; /* V_STEP = 1.0 Q15 */
			dip_cq_add(descs, &ndesc, 0x65600U, 9U, sv_iova + loff * 4ULL);
			loff += 10U;

			/* DRZH2N_D2 (Chroma 1:1) */
			sv[loff + 0] = 0x00050507U; /* EN=1, V_EN=1, H_EN=1, h_tbl=5, v_tbl=5 */
			sv[loff + 1] = 0U;
			sv[loff + 2] = (h << 16) | w_out;
			sv[loff + 3] = (h << 16) | w_out;
			dip_cq_add(descs, &ndesc, 0x65580U, 8U, sv_iova + loff * 4ULL);
			loff += 8U;

			sv[loff + 0] = 1048576U; /* H_STEP = 1.0 Q20 */
			sv[loff + 1] = 1048576U; /* V_STEP = 1.0 Q20 */
			dip_cq_add(descs, &ndesc, 0x655ccU, 2U, sv_iova + loff * 4ULL);
			loff += 2U;

			/* DRZH2N_D2_PCRP0 = 0 (3 regs) */
			dip_cq_add(descs, &ndesc, 0x655d8U, 3U, sv_iova + loff * 4ULL);
			loff += 4U;

			/* PAK_D6 (0x68100, 1+3 regs) + PAK_D7 (0x68140, 1+3 regs) */
			sv[loff + 0] = 0x000c0000U;
			dip_cq_add(descs, &ndesc, 0x68100U, 4U, sv_iova + loff * 4ULL);
			dip_cq_add(descs, &ndesc, 0x68140U, 4U, sv_iova + loff * 4ULL);
			loff += 4U;

			{
				u32 i4_x0 = ref_10b ? ((x0 * 5U) / 4U) : x0;
				u32 i4_w  = ref_10b ? ((w_out * 5U) / 4U) : w_out;

				dip_fill_dma14(&sv[loff], i4_x0, i4_w, h, ref_stride, 0x2f0U);
				dip_cq_add(descs, &ndesc, 0x61d08U, 14U, sv_iova + loff * 4ULL);
				loff += 16U;

				dip_fill_dma14(&sv[loff], i4_x0, i4_w, h >> 1, ref_stride, 0x178U);
				dip_cq_add(descs, &ndesc, 0x61db8U, 14U, sv_iova + loff * 4ULL);
				loff += 16U;
			}
		}

		/* CQ END descriptor */
		descs[ndesc].cmd = 0x1c000000U;
		descs[ndesc].iova_lo = 0;
		descs[ndesc].iova_hi = 0;
		ndesc++;
		desc_bytes = ndesc * sizeof(struct dip_cq_desc);

		/* GCE0 trigger + WFE (supports concurrent WPE_EIS->WIF_D1, OMC_TNR->WIF_D2, AND DIP_A->PQDIP_B DL!) */
		if (en_wpe_dl || en_wpe_eis_dl || pq_stripe_on) {
			if (pq_stripe_on) {
				u64 pq_cq_iova = IMGSYS_WPE_CQ_IOVA + 0x40000ULL + (u64)s * 0x2000ULL;
				u32 pq_desc_bytes = n1x_pqdip_build_dl_stripe(cam, s,
									      pq_iw, pq_crop_h,
									      pq_ow, pq_out_h, pq_out_w,
									      pq_step_h, pq_step_v,
									      pq_h_int, pq_h_sub,
									      pq_down_h, pq_down_v);
				u64 wy_iova  = ms->pq_dst_iova + pq_ox0;
				u64 wuv_iova = ms->pq_dst_iova + (u64)pq_out_w * pq_out_h + pq_ox0;

				gce_emit_write(cmds, &ncmds, &last_hi, 0x34512118U, lower_32_bits(wy_iova));
				gce_emit_write(cmds, &ncmds, &last_hi, 0x3451211cU, upper_32_bits(wy_iova));
				gce_emit_write(cmds, &ncmds, &last_hi, 0x345100fcU, lower_32_bits(wy_iova));
				gce_emit_write(cmds, &ncmds, &last_hi, 0x34510100U, upper_32_bits(wy_iova));
				gce_emit_write(cmds, &ncmds, &last_hi, 0x34512120U, lower_32_bits(wuv_iova));
				gce_emit_write(cmds, &ncmds, &last_hi, 0x34512124U, upper_32_bits(wuv_iova));
				gce_emit_write(cmds, &ncmds, &last_hi, 0x34510104U, lower_32_bits(wuv_iova));
				gce_emit_write(cmds, &ncmds, &last_hi, 0x34510108U, upper_32_bits(wuv_iova));
				gce_emit_write(cmds, &ncmds, &last_hi, 0x34510020U, 0x0U);
				gce_emit_write(cmds, &ncmds, &last_hi, 0x34510208U, 0x11U);
				gce_emit_write(cmds, &ncmds, &last_hi, 0x3451020cU, lower_32_bits(pq_cq_iova));
				gce_emit_write(cmds, &ncmds, &last_hi, 0x34510210U, upper_32_bits(pq_cq_iova));
				gce_emit_write(cmds, &ncmds, &last_hi, 0x34510214U, pq_desc_bytes);
				gce_emit_write(cmds, &ncmds, &last_hi, 0x34510074U, 0x1fU);
				gce_emit_write(cmds, &ncmds, &last_hi, 0x34510084U, 0xfe00003fU);
				gce_emit_write(cmds, &ncmds, &last_hi, 0x34510094U, 0xf807ffffU);
				gce_emit_write(cmds, &ncmds, &last_hi, 0x345100a4U, 0x7ffffU);
				gce_emit_write(cmds, &ncmds, &last_hi, 0x345100b8U, 0x7ffffU);
			}
			if (en_wpe_eis_dl) {
				u64 we_cq_iova = IMGSYS_WPE_CQ_IOVA + 0x20000ULL + (u64)s * 0x2000ULL;
				u32 we_desc_bytes = n1x_wpe_eis_build_dl_stripe(cam, s, n_stripes,
										w, h, in_x0, in_w,
										in_10b, in_stride);

				gce_emit_write(cmds, &ncmds, &last_hi, 0x3420001cU, 0xffffffffU);
				gce_emit_write(cmds, &ncmds, &last_hi, 0x342000d8U, 0xffffffffU);
				gce_emit_write(cmds, &ncmds, &last_hi, 0x342000e0U, 0xffffffffU);
				gce_emit_write(cmds, &ncmds, &last_hi, 0x342000e8U, 0xffffffffU);
				gce_emit_write(cmds, &ncmds, &last_hi, 0x34200c48U, 0x11U);
				gce_emit_write(cmds, &ncmds, &last_hi, 0x34200c4cU, lower_32_bits(we_cq_iova));
				gce_emit_write(cmds, &ncmds, &last_hi, 0x34200c50U, upper_32_bits(we_cq_iova));
				gce_emit_write(cmds, &ncmds, &last_hi, 0x34200c54U, we_desc_bytes);
			}
			if (en_wpe_dl) {
				u64 omc_cq_iova = IMGSYS_WPE_CQ_IOVA + (u64)s * 0x2000ULL;
				u32 omc_desc_bytes = n1x_omc_build_dl_stripe(cam, s, n_stripes,
									     w, h, in_x0, in_w,
									     cam->me_l0_w, cam->me_l0_h);

				gce_emit_write(cmds, &ncmds, &last_hi, 0x3454001cU, 0xffffffffU);
				gce_emit_write(cmds, &ncmds, &last_hi, 0x345400d8U, 0xffffffffU);
				gce_emit_write(cmds, &ncmds, &last_hi, 0x345400e0U, 0xffffffffU);
				gce_emit_write(cmds, &ncmds, &last_hi, 0x345400e8U, 0xffffffffU);
				gce_emit_write(cmds, &ncmds, &last_hi, 0x34540c48U, 0x11U);
				gce_emit_write(cmds, &ncmds, &last_hi, 0x34540c4cU, lower_32_bits(omc_cq_iova));
				gce_emit_write(cmds, &ncmds, &last_hi, 0x34540c50U, upper_32_bits(omc_cq_iova));
				gce_emit_write(cmds, &ncmds, &last_hi, 0x34540c54U, omc_desc_bytes);
			}

			gce_emit_write(cmds, &ncmds, &last_hi, 0x3410030cU, lower_32_bits(cq_iova));
			gce_emit_write(cmds, &ncmds, &last_hi, 0x34100310U, upper_32_bits(cq_iova));
			gce_emit_write(cmds, &ncmds, &last_hi, 0x34100314U, desc_bytes);

			if (pq_stripe_on)
				gce_emit_clear_ev(cmds, &ncmds, GCE_EV_PQDIP_B_THR0);
			if (en_wpe_eis_dl)
				gce_emit_clear_ev(cmds, &ncmds, GCE_EV_WPE_EIS_THR0);
			if (en_wpe_dl)
				gce_emit_clear_ev(cmds, &ncmds, GCE_EV_OMC_TNR_THR0);
			gce_emit_clear_ev(cmds, &ncmds, GCE_EV_DIP_THR0_DONE);
			/* Trigger consumer first (PQDIP_B), then DIP_A, then producers (OMC_TNR / WPE_EIS) */
			if (pq_stripe_on)
				gce_emit_write(cmds, &ncmds, &last_hi, 0x34510000U, 0x1U);
			gce_emit_write(cmds, &ncmds, &last_hi, 0x34100000U, 0x1U);
			if (en_wpe_dl)
				gce_emit_write(cmds, &ncmds, &last_hi, 0x345400a8U, 0x1U);
			if (en_wpe_eis_dl)
				gce_emit_write(cmds, &ncmds, &last_hi, 0x342000a8U, 0x1U);
			if (en_wpe_eis_dl)
				gce_emit_wfe(cmds, &ncmds, GCE_EV_WPE_EIS_THR0);
			if (en_wpe_dl)
				gce_emit_wfe(cmds, &ncmds, GCE_EV_OMC_TNR_THR0);
			gce_emit_wfe(cmds, &ncmds, GCE_EV_DIP_THR0_DONE);
			if (pq_stripe_on) {
				gce_emit_wfe(cmds, &ncmds, GCE_EV_PQDIP_B_THR0);
				gce_emit_write(cmds, &ncmds, &last_hi, 0x34510010U, 0x00000012U);
			}
		} else {
			gce_emit_clear_ev(cmds, &ncmds, GCE_EV_DIP_THR0_DONE);
			gce_emit_write(cmds, &ncmds, &last_hi, 0x3410030cU, lower_32_bits(cq_iova));
			gce_emit_write(cmds, &ncmds, &last_hi, 0x34100310U, upper_32_bits(cq_iova));
			gce_emit_write(cmds, &ncmds, &last_hi, 0x34100314U, desc_bytes);
			gce_emit_write(cmds, &ncmds, &last_hi, 0x34100000U, 0x1U);
			gce_emit_wfe(cmds, &ncmds, GCE_EV_DIP_THR0_DONE);
		}
	}
	if (en_pqdip_dl)
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34550000U, 0x0U); /* cleanup DL mux */
	if (chained) {
		*ext_ncmds = ncmds;
		*ext_last_hi = last_hi;
		if (en_wpe_dl) {
			cam->wpe_inited = true;
			cam->wpe_valid = true;
		}
		if (en_pqdip_dl)
			cam->pqdip_inited = true;
		if (en_wpe_eis_dl)
			cam->wpe_eis_inited = true;
		return 0;
	}
	wmb();
	gce_emit_eoc_jump(cmds, &ncmds);

	t0 = ktime_get();
	ret = n1x_gce_run_cmds(cam, cmds, ncmds);
	if (ret) {
		pr_err_ratelimited(DRV_NAME ": DIP_A S%u %ux%u failed: ret=%d dt=%lldus cq_st=0x%08x we_dl=%u omc_dl=%u pq_dl=%u\n",
				   scale_idx, w, h, ret, ktime_us_delta(ktime_get(), t0),
				   readl(cam->dip_top + 0x0308), en_wpe_eis_dl, en_wpe_dl, en_pqdip_dl);
		if (en_pqdip_dl && cam->pqdip_a) {
			void __iomem *pqb = cam->pqdip_a + 0x10000;

			pr_err_ratelimited(DRV_NAME ": PQDIP_B st: en=0x%08x mux=0x%08x cq=0x%08x i1=(%x,%x) i4=(%x,%x) rz=(%x,%x,%x->%x st=%x,%x) wrot=(%x,%x dbg=%x,%x,%x) dl4c=%x\n",
					   readl(pqb + 0x0010), readl(pqb + 0x0020), readl(pqb + 0x0208),
					   readl(pqb + 0x0070), readl(pqb + 0x0074),
					   readl(pqb + 0x00b0), readl(pqb + 0x00b4),
					   readl(pqb + 0x3000), readl(pqb + 0x3004),
					   readl(pqb + 0x3010), readl(pqb + 0x3014),
					   readl(pqb + 0x3038), readl(pqb + 0x303c),
					   readl(pqb + 0x2000), readl(pqb + 0x2024),
					   readl(pqb + 0x20d0), readl(pqb + 0x20d4), readl(pqb + 0x20d8),
					   cam->imgsys_main ? readl(cam->imgsys_main + 0x004c) : 0U);
		}
		cam->tnr_valid = false;
	} else {
		if (en_wpe_dl) {
			cam->wpe_inited = true;
			cam->wpe_valid = true;
		}
		if (en_pqdip_dl)
			cam->pqdip_inited = true;
		if (en_wpe_eis_dl) {
			cam->wpe_eis_inited = true;
			if (cam->wpe_eis_log_cnt < 3U) {
				pr_debug(DRV_NAME ": WPE_EIS->DIP_A WIF_D1 DL OK %ux%u (0x3420->0x3410 stripes=%u k1=%d in10b=%u omc_dl=%u pq_dl=%u) dt=%lldus\n",
					 w, h, n_stripes, READ_ONCE(wpe_eis_ldc_k1), in_10b, en_wpe_dl, en_pqdip_dl,
					 ktime_us_delta(ktime_get(), t0));
				cam->wpe_eis_log_cnt++;
			}
		}
		pr_debug(DRV_NAME ": DIP_A S%u %ux%u->%ux%u dt=%lldus dl=%u wedl=%u pqdl=%u bce=%u tnrwo=%u tnrmo=%u tnrci=%u tnrsi=%u tnrso=%u\n",
			 scale_idx, w, h, pq_out_w, pq_out_h, ktime_us_delta(ktime_get(), t0),
			 en_wpe_dl, en_wpe_eis_dl, en_pqdip_dl, en_bce, en_tnrwo, en_tnrmo, en_tnrci, en_tnrsi, en_tnrso);
	}
	return ret;
}

static inline int n1x_dip_run_pass(struct n1x_cam_dev *cam,
				   u64 in_iova, u64 prev_iova, u64 out_iova,
				   u32 w, u32 h, u32 tnr_frame_idx,
				   const struct n1x_dip_mcnr_cfg *ms)
{
	return n1x_dip_run_pass_ex(cam, in_iova, prev_iova, out_iova, w, h,
				   tnr_frame_idx, ms, NULL, NULL, NULL);
}

/* Pass-2 PQDIP_B M2M hardware digital zoom fallback (>16 Direct Link stripes) */
static int n1x_pqdip_run_zoom(struct n1x_cam_dev *cam, u64 src_iova, u64 dst_iova,
			      u32 w, u32 h, u32 zoom_q8)
{
	static const struct { u32 off; u32 val; } pqdip_init_tbl[] = {
		{ 0x0068U, 0x80000000U }, { 0x0078U, 0x00000000U },
		{ 0x0088U, 0x00000000U }, { 0x0098U, 0x00000000U },
		{ 0x00b0U, 0x00000000U }, { 0x0180U, 0x00000001U },
		{ 0x0208U, 0x00000011U }, { 0x00b0U, 0x0000003fU },
		{ 0x00b4U, 0x80000000U }, { 0x0348U, 0x00000001U },
	};
	u32 crop_w, crop_h, crop_x, crop_y;
	u32 step_h, step_v;
	u32 tile_out_w = 480U;
	bool use_tiling = (w > 640U);
	u32 n_stripes = use_tiling ? DIV_ROUND_UP(w, tile_out_w) : 1U;
	u32 y_sz = w * h;
	u64 *cmds;
	u32 ncmds = 0, last_hi = 0xffffffffU, s, i;
	ktime_t t0;
	int ret;

	if (!cam->wpe_mapped || !cam->wpe_cq_cpu || !cam->gce_cmd_cpu ||
	    !cam->gce_domain || n_stripes > 16U || zoom_q8 <= 256U)
		return -EINVAL;

	crop_w = clamp_t(u32, ((w * 256U) / zoom_q8) & ~3U, 64U, w);
	crop_h = clamp_t(u32, ((h * 256U) / zoom_q8) & ~3U, 64U, h);
	crop_x = ((w - crop_w) >> 1) & ~1U;
	crop_y = ((h - crop_h) >> 1) & ~1U;

	step_h = (u32)((((u64)(crop_w - 1U) << 15) + ((w - 1U) >> 1)) / (w - 1U));
	step_v = (u32)((((u64)(crop_h - 1U) << 15) + ((h - 1U) >> 1)) / (h - 1U));

	cmds = (u64 *)cam->gce_cmd_cpu;
	/* Ensure PD 11 CG unmasked & standalone mux = 0; emit PQDIP_B init table once per power-on */
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34500008U, 0xffffffffU);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34520008U, 0xffffffffU);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34550000U, 0x0U);
	if (!cam->pqdip_inited) {
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34000058U, 0xffffffffU);
		for (i = 0; i < ARRAY_SIZE(pqdip_init_tbl); i++)
			gce_emit_write(cmds, &ncmds, &last_hi,
				       0x34510000U + pqdip_init_tbl[i].off,
				       pqdip_init_tbl[i].val);
	}

	/* PIMGI_P1 (0x1200) & PIMGBI_P1 (0x1270) base addresses */
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34511200U, lower_32_bits(src_iova));
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34511204U, upper_32_bits(src_iova));
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34511270U, lower_32_bits(src_iova + y_sz));
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34511274U, upper_32_bits(src_iova + y_sz));

	for (s = 0; s < n_stripes; s++) {
		u32 ox0 = use_tiling ? (s * tile_out_w) : 0U;
		u32 ow = use_tiling ? min_t(u32, tile_out_w, w - ox0) : w;
		u64 p0 = (u64)ox0 * (u64)step_h;
		u64 p1 = (u64)(ox0 + ow - 1U) * (u64)step_h;
		s32 raw_ix0 = (s32)(p0 >> 15) - 3;
		s32 raw_ix1 = (s32)(p1 >> 15) + 4;
		u32 ix0 = (u32)clamp_t(s32, raw_ix0, 0, (s32)crop_w - 8) & ~1U;
		u32 ix1 = min_t(u32, (u32)max_t(s32, raw_ix1, (s32)ix0 + 7) | 1U, crop_w - 1U);
		u32 iw = ix1 - ix0 + 1U;
		u32 xsize_16 = ALIGN(iw, 16U);
		u32 ofst_edb = (iw * 8U) & 0x7fU;
		u32 h_int = (u32)(p0 >> 15) - ix0;
		u32 h_sub = (u32)(p0 & 0x7fffU);
		u32 out_h = h;
		u64 cq_iova = IMGSYS_WPE_CQ_IOVA + (u64)s * 0x2000ULL;
		u64 vreg_iova = cq_iova + 0x1000ULL;
		struct dip_cq_desc *descs = (struct dip_cq_desc *)((u8 *)cam->wpe_cq_cpu + s * 0x2000U);
		u32 *vreg = (u32 *)((u8 *)cam->wpe_cq_cpu + s * 0x2000U + 0x1000U);
		u32 ndesc = 0, voff = 0, desc_bytes;
		u64 wy_iova = dst_iova + ox0;
		u64 wuv_iova = dst_iova + y_sz + ox0;

		/* 1. PQDIPCTL (0x0010..0x0030 & 0x0178): mt8991 IMGSYS (w26=0x11!) */
		vreg[voff + 0] = 0x00000f73U; /* bit0|rzh4n6t(1)|wrot(4)|unp1(5)|unp2(6)|plnr(8)|c02(9)|c24(10)|mcrp(11) */
		vreg[voff + 1] = 0x00000003U; /* DMA_EN: pimgi_p1(0) | pimgbi_p1(1) */
		dip_cq_add(descs, &ndesc, 0x10010U, 2U, vreg_iova + voff * 4ULL);
		voff += 2U;

		vreg[voff + 0] = 0x00000001U; /* 0x0020 MUX_SEL: pq_in_sel=1 (PIMGI standalone) */
		vreg[voff + 1] = 0x00000003U; /* 0x0024 FMT_SEL: pimgi_p1_fmt=3 (NV12) */
		vreg[voff + 2] = 0x30000000U; /* 0x0028 MISC_SEL */
		vreg[voff + 3] = 0U;          /* 0x002c */
		vreg[voff + 4] = 0U;          /* 0x0030 TDR_CTL = 0 (frame mode) */
		dip_cq_add(descs, &ndesc, 0x10020U, 3U, vreg_iova + voff * 4ULL);
		dip_cq_add(descs, &ndesc, 0x10030U, 1U, vreg_iova + (voff + 4U) * 4ULL);
		voff += 6U;

		vreg[voff + 0] = 0x64U;       /* 0x0178 */
		dip_cq_add(descs, &ndesc, 0x10178U, 1U, vreg_iova + voff * 4ULL);
		voff += 2U;

		/* 1b. PQDIP DMA_TOP (0x10b4..0x10bc, MOD 5: mt8991 IMGSYS) */
		vreg[voff + 0] = 0x00000202U; /* 0x10b4: PIMGI=2, PIMGBI=2 */
		vreg[voff + 1] = 0U;          /* 0x10b8 */
		vreg[voff + 2] = 0U;          /* 0x10bc */
		dip_cq_add(descs, &ndesc, 0x110b4U, 3U, vreg_iova + voff * 4ULL);
		voff += 4U;

		/* 2. PIMGI_P1 (0x1208, 14 regs) & PIMGBI_P1 (0x1278, 14 regs) + UNP_P1/P2 (0x5000/0x5040) */
		/* 16-byte aligned XSIZE + UNP OFST_EDB = (8*iw)&0x7f */
		dip_fill_dma14(&vreg[voff], crop_y * w + (crop_x + ix0), xsize_16, crop_h, w, 0x270U);
		dip_cq_add(descs, &ndesc, 0x11208U, 14U, vreg_iova + voff * 4ULL);
		voff += 16U;

		dip_fill_dma14(&vreg[voff], (crop_y >> 1) * w + (crop_x + ix0), xsize_16, crop_h >> 1, w, 0x138U);
		dip_cq_add(descs, &ndesc, 0x11278U, 14U, vreg_iova + voff * 4ULL);
		voff += 16U;

		vreg[voff + 0] = ofst_edb << 8;
		vreg[voff + 1] = 0U;
		dip_cq_add(descs, &ndesc, 0x15000U, 2U, vreg_iova + voff * 4ULL);
		dip_cq_add(descs, &ndesc, 0x15040U, 2U, vreg_iova + voff * 4ULL);
		voff += 2U;

		/* 3. C02_P1 / PLNR_P1 (0x5100..0x511c, 8 regs) + C24_P1 (0x5140) */
		vreg[voff + 0] = 0U;
		vreg[voff + 1] = 0xfU;
		vreg[voff + 2] = (iw - 1U) << 16;
		vreg[voff + 3] = (crop_h - 1U) << 16;
		vreg[voff + 4] = (iw << 16) | crop_h;
		vreg[voff + 5] = 1U;
		vreg[voff + 6] = (iw - 1U) << 16;
		vreg[voff + 7] = (crop_h - 1U) << 16;
		dip_cq_add(descs, &ndesc, 0x15100U, 8U, vreg_iova + voff * 4ULL);
		voff += 8U;

		vreg[voff + 0] = 0xfU;
		dip_cq_add(descs, &ndesc, 0x15140U, 1U, vreg_iova + voff * 4ULL);
		voff += 2U;

		/* 3b. MCRP_P1 (0x5180..0x5184, MOD 29: mt8991 IMGSYS) */
		vreg[voff + 0] = (iw - 1U) << 16;
		vreg[voff + 1] = (crop_h - 1U) << 16;
		dip_cq_add(descs, &ndesc, 0x15180U, 2U, vreg_iova + voff * 4ULL);
		voff += 2U;

		/* 4. RZH4N6T_P1 (0x3000..0x304c, 20 regs + 0x30f0..0x3108): 6-tap polyphase upscaler */
		memset(&vreg[voff], 0, 28U * sizeof(u32));
		vreg[voff + 0]  = 1U;          /* 0x3000 EN */
		vreg[voff + 1]  = 0x00000003U |
				  (((step_h == 0x8000U) ? 7U : 9U) << 16) |
				  (((step_v == 0x8000U) ? 7U : 9U) << 21); /* 0x3004 CONTROL_1 */
		vreg[voff + 2]  = 0U;          /* 0x3008 CONTROL_2 */
		vreg[voff + 4]  = (crop_h << 16) | iw; /* 0x3010 IN_IMAGE */
		vreg[voff + 5]  = (h << 16) | ow;      /* 0x3014 OUT_IMAGE */
		vreg[voff + 6]  = step_h;      /* 0x3018 HORI_COEFF_STEP */
		vreg[voff + 7]  = step_v;      /* 0x301c VERT_COEFF_STEP */
		vreg[voff + 8]  = h_int;       /* 0x3020 LUMA_HORI_INT_OFST */
		vreg[voff + 9]  = h_sub;       /* 0x3024 LUMA_HORI_SUB_OFST */
		vreg[voff + 10] = 0U;          /* 0x3028 LUMA_VERT_INT_OFST */
		vreg[voff + 11] = 0U;          /* 0x302c LUMA_VERT_SUB_OFST */
		vreg[voff + 12] = h_int;       /* 0x3030 CHROMA_HORI_INT_OFST */
		vreg[voff + 13] = h_sub;       /* 0x3034 CHROMA_HORI_SUB_OFST */
		vreg[voff + 19] = 0x00210808U; /* 0x304c RSZ_TAP_ADAPT */
		dip_cq_add(descs, &ndesc, 0x13000U, 20U, vreg_iova + voff * 4ULL);
		dip_cq_add(descs, &ndesc, 0x130f0U, 7U, vreg_iova + (voff + 20U) * 4ULL); /* zeroed */
		voff += 28U;

		/* 5. WROT_P1 (0x2000..0x20f0, 61 regs + 0x2100..0x2114, 6 regs + 0x2f0c, 10 regs): NV12 2-plane WDMA */
		memset(&vreg[voff], 0, 78U * sizeof(u32));
		vreg[voff + 0]  = 0x0000100cU; /* 0x2000 VIDO_CTRL: EN(bit12)|NV12(0xc) (WROT_P1) */
		vreg[voff + 2]  = (512U << 16) | (0x40U << 8); /* 0x2008 VIDO_MAIN_BUF_SIZE */
		vreg[voff + 7]  = 0x00000007U; /* 0x201c VIDO_DMA_PERF */
		vreg[voff + 8]  = 0U;          /* 0x2020 VIDO_OFST_ADDR */
		vreg[voff + 9]  = (out_h << 16) | ow; /* 0x2024 VIDO_IN_SIZE */
		vreg[voff + 10] = (out_h << 16) | ow; /* 0x2028 VIDO_TAR_SIZE */
		vreg[voff + 12] = w;           /* 0x2030 VIDO_STRIDE (Y) */
		vreg[voff + 15] = w;           /* 0x203c VIDO_STRIDE_C (UV) */
		vreg[voff + 22] = 0x00003c00U; /* 0x2058 */
		vreg[voff + 27] = 0U;          /* 0x206c VIDO_STRIDE_V */
		vreg[voff + 29] = (0xf6U << 12) | 0xf1U; /* 0x2074 VIDO_DMA_PREULTRA */
		vreg[voff + 30] = (out_h << 16) | ow; /* 0x2078 VIDO_TAR_SIZE_2 */
		vreg[voff + 31] = 0x00000001U; /* 0x207c VIDO_CTRL_2 */
		vreg[voff + 32] = 0x00000100U; /* 0x2080 VIDO_RSV_1 */
		vreg[voff + 33] = 0x000000f1U; /* 0x2084 VIDO_MAT_CTRL: identity/bypass */
		vreg[voff + 56] = 0x04000000U; /* 0x20e0 VIDO_SHADOW_CTRL */
		dip_cq_add(descs, &ndesc, 0x12000U, 61U, vreg_iova + voff * 4ULL);
		dip_cq_add(descs, &ndesc, 0x12100U, 6U, vreg_iova + (voff + 61U) * 4ULL);
		dip_cq_add(descs, &ndesc, 0x12f0cU, 10U, vreg_iova + (voff + 67U) * 4ULL);
		voff += 78U;

		/* CQ END token */
		descs[ndesc].cmd = 0x1c000000U;
		descs[ndesc].iova_lo = 0U;
		descs[ndesc].iova_hi = 0U;
		ndesc++;
		desc_bytes = ndesc * sizeof(struct dip_cq_desc);

		/* GCE0: WROT_P1 Y/UV base addresses (+0x0fc..0x108 mirror) + CQ_THR0 + clear ints + trigger + WFE(96) */
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34512118U, lower_32_bits(wy_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x3451211cU, upper_32_bits(wy_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x345100fcU, lower_32_bits(wy_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34510100U, upper_32_bits(wy_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34512120U, lower_32_bits(wuv_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34512124U, upper_32_bits(wuv_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34510104U, lower_32_bits(wuv_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34510108U, upper_32_bits(wuv_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34510020U, 0x1U);
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34510208U, 0x11U);
		gce_emit_write(cmds, &ncmds, &last_hi, 0x3451020cU, lower_32_bits(cq_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34510210U, upper_32_bits(cq_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34510214U, desc_bytes);
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34510074U, 0x1fU);
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34510084U, 0xfe00003fU);
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34510094U, 0xf807ffffU);
		gce_emit_write(cmds, &ncmds, &last_hi, 0x345100a4U, 0x7ffffU);
		gce_emit_write(cmds, &ncmds, &last_hi, 0x345100b8U, 0x7ffffU);
		gce_emit_clear_ev(cmds, &ncmds, GCE_EV_PQDIP_B_THR0);
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34510000U, 0x1U);
		gce_emit_wfe(cmds, &ncmds, GCE_EV_PQDIP_B_THR0);
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34510010U, 0x00000f72U); /* clear bit 0 */
	}
	wmb();
	gce_emit_eoc_jump(cmds, &ncmds);

	t0 = ktime_get();
	ret = n1x_gce_run_cmds(cam, cmds, ncmds);
	if (ret) {
		pr_err_ratelimited(DRV_NAME ": PQDIP_B zoom %ux%u (crop %ux%u) failed: %d (%lldus)\n",
				   w, h, crop_w, crop_h, ret, ktime_us_delta(ktime_get(), t0));
	} else {
		cam->pqdip_inited = true;
		pr_debug(DRV_NAME ": PQDIP_B zoom %ux%u (crop %ux%u, %u stripes) dt=%lldus\n",
			 w, h, crop_w, crop_h, n_stripes, ktime_us_delta(ktime_get(), t0));
	}
	return ret;
}

static noinline void n1x_hw_tncs_process_stats(struct n1x_cam_dev *cam);

static int n1x_dip_run_frame(struct n1x_cam_dev *cam,
			     u64 in_iova, u64 prev_iova, u64 out_iova,
			     u64 ref_out_iova, u32 w, u32 h, u32 tnr_frame_idx,
			     bool use_wpe_eis_dl,
			     bool use_pqdip_dl, u64 pq_dst_iova,
			     u32 pq_out_w, u32 pq_out_h, u32 pq_zoom_q8,
			     bool b1_in_flight, u32 b1_ncmds)
{
	struct n1x_dip_mcnr_cfg f0_cfg = { .scale_idx = 0, .scale_total = 2 };
	struct n1x_dip_mcnr_cfg sc_cfg;
	s32 tnr_lvl = READ_ONCE(cam->tnr_level);
	bool first_tnr = (tnr_lvl > 0) && (tnr_frame_idx == 0U);
	bool want_tnr = (tnr_lvl > 0) && (prev_iova != 0ULL) && (tnr_frame_idx > 0U);
	bool chain_b2 = !first_tnr && READ_ONCE(gce_chain_en) &&
			(cam->gce_cmd2_cpu != NULL) &&
			(!want_tnr || READ_ONCE(omc_traw_dl_en));
	u64 *b2_cmds = chain_b2 ? cam->gce_cmd2_cpu : NULL;
	u32 b2_ncmds = 0U, b2_last_hi = 0xffffffffU;
	bool split_pq = (tnr_lvl > 0) && (ref_out_iova != 0ULL) && (ref_out_iova != out_iova);
	bool ms_on = mcnr_ms_en && READ_ONCE(cam->mcnr_ms_ctrl_en);
	bool use_ms = want_tnr && ms_on && cam->mcnr_mapped &&
		      cam->traw_mapped && cam->tncs_valid &&
		      (w >= 640U) && (h >= 360U);
	bool ds4_mode = n1x_mcnr_is_ds4(w, h);
	u32 ds_div = ds4_mode ? 4U : 2U;
	u32 f1_w = n1x_mcnr_div_even(w, ds_div),    f1_h = n1x_mcnr_div_even(h, ds_div);
	u32 f2_w = n1x_mcnr_div_even(f1_w, ds_div), f2_h = n1x_mcnr_div_even(f1_h, ds_div);
	u32 f3_w = n1x_mcnr_div_even(f2_w, ds_div), f3_h = n1x_mcnr_div_even(f2_h, ds_div);
	u32 f4_w = ds4_mode ? 0U : n1x_mcnr_div_even(f3_w, 2U);
	u32 f4_h = ds4_mode ? 0U : n1x_mcnr_div_even(f3_h, 2U);
	u32 f5_w = ds4_mode ? 0U : n1x_mcnr_div_even(f4_w, 2U);
	u32 f5_h = ds4_mode ? 0U : n1x_mcnr_div_even(f4_h, 2U);
	u32 f6_w = ds4_mode ? 0U : n1x_mcnr_div_even(f5_w, 2U);
	u32 f6_h = ds4_mode ? 0U : n1x_mcnr_div_even(f5_h, 2U);
	bool f1_10b = cam->pyr_10b && ((f1_w & 3U) == 0U);
	bool f2_10b = cam->pyr_10b && ((f2_w & 3U) == 0U);
	bool f3_10b = cam->pyr_10b && ((f3_w & 3U) == 0U);
	bool want_f3 = (f3_w >= 40U) && (f3_h >= 24U) && !!(READ_ONCE(traw_mask) & BIT(2));
	bool want_f4 = !ds4_mode && want_f3 && cam->mcnr_has_f4 && (f4_w >= 40U) && (f4_h >= 24U);
	bool want_f5 = !ds4_mode && want_f4 && cam->mcnr_has_f5 && (f5_w >= 40U) && (f5_h >= 24U);
	bool want_f6 = !ds4_mode && want_f5 && cam->mcnr_has_f6 && (f6_w >= 20U) && (f6_h >= 12U);
	u64 pyr_f4_iova = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_PYR_F4;
	u64 pyr_f5_iova = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_PYR_F5;
	u64 pyr_f6_iova = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_PYR_F6;
	u64 f6_p_iova   = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_F6_P;
	u64 idi_out_iova = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_IDI_OUT;
	u32 tnrso_in_idx = (tnr_frame_idx > 0U) ? ((tnr_frame_idx - 1U) & 1U) : 0U;
	u32 tnrso_out_idx = tnrso_in_idx ^ 1U;
	u64 tnrso_in_iova  = IMGSYS_MCNR_AUX_IOVA + (tnrso_in_idx  ? MCNR_OFF_TNRSO_1 : MCNR_OFF_TNRSO_0);
	u64 tnrso_out_iova = IMGSYS_MCNR_AUX_IOVA + (tnrso_out_idx ? MCNR_OFF_TNRSO_1 : MCNR_OFF_TNRSO_0);
	bool has_conf = want_tnr && cam->me_mapped && cam->me_valid &&
			cam->mcnr_mapped && cam->me_l0_w >= 192U && cam->me_l0_h >= 96U;
	bool omc_ok = wpe_en && READ_ONCE(cam->wpe_ctrl_en) &&
		      cam->wpe_mapped && cam->me_valid;
	bool msyuv_on = READ_ONCE(msyuv_en);
	u32 tnrw_src = cam->tnrw_valid_slot & 1U;
	u32 tnrw_dst = tnrw_src ^ 1U;
	bool wpe_w_done = false;
	bool ds_prev_done = false;
	bool conf_ds_done = false;
	int ret;

	/*
	 * Frame-0 hardware TNR_D1 initialization (0% CPU weight-map memset!):
	 * Runs DIP_A NR3D TNR_D1 with frame_idx=0 (BIT2|BIT3 first-frame HW init, TNRWI OFF,
	 * TNRWO ON -> Slot 0) across F5->F4->F3->F2->F1 (and F0 below), writing initial
	 * hardware-computed weight maps + TNRSO + OUT0 history directly in silicon!
	 */
	if (first_tnr && ms_on && cam->mcnr_mapped && cam->traw_mapped && cam->tncs_valid &&
	    w >= 640U && h >= 360U) {
		size_t f1_sz = (size_t)(f1_10b ? ALIGN((f1_w * 5U) / 4U, 16U) : ALIGN(f1_w, 16U)) * f1_h * 3U / 2U;
		size_t f2_sz = (size_t)(f2_10b ? ALIGN((f2_w * 5U) / 4U, 16U) : ALIGN(f2_w, 16U)) * f2_h * 3U / 2U;
		size_t f3_sz = (size_t)(f3_10b ? ALIGN((f3_w * 5U) / 4U, 16U) : ALIGN(f3_w, 16U)) * f3_h * 3U / 2U;
		size_t f4_sz = (size_t)(cam->pyr_f4_10b ? ALIGN((f4_w * 5U) / 4U, 16U) : ALIGN(f4_w, 16U)) *
			       f4_h * 3U / 2U;
		size_t f5_sz = (size_t)(cam->pyr_f5_10b ? ALIGN((f5_w * 5U) / 4U, 16U) : ALIGN(f5_w, 16U)) *
			       f5_h * 3U / 2U;
		bool do_f3 = want_f3 && (f3_sz <= IMGSYS_F3_OUT_SIZE);
		bool do_f4 = do_f3 && want_f4 && (f4_sz <= 0x14000U);
		bool do_f5 = do_f4 && want_f5 && (f5_sz <= 0x8000U);

		if (f1_sz <= IMGSYS_F1_OUT_SIZE && f2_sz <= IMGSYS_F2_OUT_SIZE) {
			u8 stot0 = do_f5 ? 7U : (do_f4 ? 6U : (do_f3 ? 5U : 4U));
			bool ok = true;

			memset(cam->mcnr_aux_cpu + MCNR_OFF_TNRSO_0, 0, 2048U);
			memset(cam->mcnr_aux_cpu + MCNR_OFF_TNRSO_1, 0, 2048U);
			dma_wmb();

			cam->mcnr_has_f3 = false;
			cam->mcnr_f4_seeded = false;
			cam->mcnr_f5_seeded = false;
			if (do_f5) {
				memset(&sc_cfg, 0, sizeof(sc_cfg));
				sc_cfg.scale_idx   = 5;
				sc_cfg.scale_total = 7;
				sc_cfg.tnr_only    = !msyuv_on;
				sc_cfg.msyuv_scale = msyuv_on;
				sc_cfg.in_10b      = cam->pyr_f5_10b;
				sc_cfg.out_10b     = cam->pyr_f5_10b;
				sc_cfg.ref_10b     = cam->pyr_f5_10b;
				sc_cfg.tnrwo_iova  = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_TNRW_F5_0;
				sc_cfg.tnrmo_iova  = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_TNRMO_F5;
				sc_cfg.tnrsi_iova  = tnrso_in_iova;
				sc_cfg.tnrso_iova  = tnrso_out_iova + 5U * 256U;
				if (n1x_dip_run_pass(cam, pyr_f5_iova, pyr_f5_iova,
						     IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_F5_OUT_0,
						     f5_w, f5_h, 0U, &sc_cfg) == 0)
					cam->mcnr_f5_seeded = true;
				else
					stot0 = 6U;
			}
			if (do_f4) {
				memset(&sc_cfg, 0, sizeof(sc_cfg));
				sc_cfg.scale_idx   = 4;
				sc_cfg.scale_total = stot0;
				sc_cfg.tnr_only    = !msyuv_on;
				sc_cfg.msyuv_scale = msyuv_on;
				sc_cfg.in_10b      = cam->pyr_f4_10b;
				sc_cfg.out_10b     = cam->pyr_f4_10b;
				sc_cfg.ref_10b     = cam->pyr_f4_10b;
				sc_cfg.tnrwo_iova  = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_TNRW_F4_0;
				sc_cfg.tnrmi_iova  = cam->mcnr_f5_seeded ? (IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_TNRMO_F5) : 0ULL;
				sc_cfg.tnrmi_w     = cam->mcnr_f5_seeded ? f5_w : 0U;
				sc_cfg.tnrmi_h     = cam->mcnr_f5_seeded ? f5_h : 0U;
				sc_cfg.reci_iova   = cam->mcnr_f5_seeded ? (IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_F5_OUT_0) : 0ULL;
				sc_cfg.reci_w      = cam->mcnr_f5_seeded ? f5_w : 0U;
				sc_cfg.reci_h      = cam->mcnr_f5_seeded ? f5_h : 0U;
				sc_cfg.rec_10b     = cam->pyr_f5_10b;
				sc_cfg.tnrmo_iova  = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_TNRMO_F4;
				sc_cfg.tnrsi_iova  = cam->mcnr_f5_seeded ? (tnrso_out_iova + 5U * 256U) : tnrso_in_iova;
				sc_cfg.tnrso_iova  = tnrso_out_iova + 4U * 256U;
				if (n1x_dip_run_pass(cam, pyr_f4_iova, pyr_f4_iova,
						     IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_F4_OUT_0,
						     f4_w, f4_h, 0U, &sc_cfg) == 0) {
					cam->mcnr_f4_seeded = true;
				} else {
					cam->mcnr_f5_seeded = false;
					stot0 = 5U;
				}
			}
			if (do_f3) {
				memset(&sc_cfg, 0, sizeof(sc_cfg));
				sc_cfg.scale_idx   = 3;
				sc_cfg.scale_total = stot0;
				sc_cfg.ds4_mode    = ds4_mode;
				sc_cfg.tnr_only    = !msyuv_on;
				sc_cfg.msyuv_scale = msyuv_on;
				sc_cfg.in_10b      = cam->pyr_10b;
				sc_cfg.out_10b     = f3_10b;
				sc_cfg.ref_10b     = f3_10b;
				sc_cfg.tnrwo_iova  = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_TNRW_F3_0;
				sc_cfg.tnrmi_iova  = cam->mcnr_f4_seeded ? (IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_TNRMO_F4) : 0ULL;
				sc_cfg.tnrmi_w     = cam->mcnr_f4_seeded ? f4_w : 0U;
				sc_cfg.tnrmi_h     = cam->mcnr_f4_seeded ? f4_h : 0U;
				sc_cfg.reci_iova   = cam->mcnr_f4_seeded ? (IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_F4_OUT_0) : 0ULL;
				sc_cfg.reci_w      = cam->mcnr_f4_seeded ? f4_w : 0U;
				sc_cfg.reci_h      = cam->mcnr_f4_seeded ? f4_h : 0U;
				sc_cfg.rec_10b     = cam->pyr_f4_10b;
				sc_cfg.tnrmo_iova  = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_TNRMO_F3;
				sc_cfg.tnrsi_iova  = cam->mcnr_f4_seeded ? (tnrso_out_iova + 4U * 256U) : tnrso_in_iova;
				sc_cfg.tnrso_iova  = tnrso_out_iova + 3U * 256U;
				if (n1x_dip_run_pass(cam, IMGSYS_PYR_F3_IOVA, IMGSYS_PYR_F3_IOVA,
						     IMGSYS_F3_OUT0_IOVA, f3_w, f3_h, 0U, &sc_cfg) == 0)
					cam->mcnr_has_f3 = true;
				else
					stot0 = 4U;
			}
			memset(&sc_cfg, 0, sizeof(sc_cfg));
			sc_cfg.scale_idx   = 2;
			sc_cfg.scale_total = stot0;
			sc_cfg.ds4_mode    = ds4_mode;
			sc_cfg.tnr_only    = !msyuv_on;
			sc_cfg.msyuv_scale = msyuv_on;
			sc_cfg.in_10b      = cam->pyr_10b;
			sc_cfg.out_10b     = f2_10b;
			sc_cfg.ref_10b     = f2_10b;
			sc_cfg.tnrwo_iova  = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_TNRW_F2_0;
			sc_cfg.tnrmi_iova  = cam->mcnr_has_f3 ? (IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_TNRMO_F3) : 0ULL;
			sc_cfg.tnrmi_w     = cam->mcnr_has_f3 ? f3_w : 0U;
			sc_cfg.tnrmi_h     = cam->mcnr_has_f3 ? f3_h : 0U;
			sc_cfg.reci_iova   = cam->mcnr_has_f3 ? IMGSYS_F3_OUT0_IOVA : 0ULL;
			sc_cfg.reci_w      = cam->mcnr_has_f3 ? f3_w : 0U;
			sc_cfg.reci_h      = cam->mcnr_has_f3 ? f3_h : 0U;
			sc_cfg.rec_10b     = f3_10b;
			sc_cfg.tnrmo_iova  = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_TNRMO_F2;
			sc_cfg.tnrsi_iova  = cam->mcnr_has_f3 ? (tnrso_out_iova + 3U * 256U) : tnrso_in_iova;
			sc_cfg.tnrso_iova  = tnrso_out_iova;
			if (n1x_dip_run_pass(cam, IMGSYS_PYR_F2_IOVA, IMGSYS_PYR_F2_IOVA,
					     IMGSYS_F2_OUT0_IOVA, f2_w, f2_h, 0U, &sc_cfg) != 0)
				ok = false;
			if (ok) {
				memset(&sc_cfg, 0, sizeof(sc_cfg));
				sc_cfg.scale_idx   = 1;
				sc_cfg.scale_total = stot0;
				sc_cfg.ds4_mode    = ds4_mode;
				sc_cfg.tnr_only    = !msyuv_on;
				sc_cfg.msyuv_scale = msyuv_on;
				sc_cfg.in_10b      = cam->pyr_10b;
				sc_cfg.out_10b     = f1_10b;
				sc_cfg.ref_10b     = f1_10b;
				sc_cfg.tnrwo_iova  = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_TNRW_F1_0;
				sc_cfg.tnrmi_iova  = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_TNRMO_F2;
				sc_cfg.tnrmi_w     = f2_w;
				sc_cfg.tnrmi_h     = f2_h;
				sc_cfg.reci_iova   = IMGSYS_F2_OUT0_IOVA;
				sc_cfg.reci_w      = f2_w;
				sc_cfg.reci_h      = f2_h;
				sc_cfg.rec_10b     = f2_10b;
				sc_cfg.tnrmo_iova  = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_TNRMO_F1;
				sc_cfg.tnrsi_iova  = tnrso_out_iova;
				if (n1x_dip_run_pass(cam, IMGSYS_PYR_F1_IOVA, IMGSYS_PYR_F1_IOVA,
						     IMGSYS_F1_OUT0_IOVA, f1_w, f1_h, 0U, &sc_cfg) != 0)
					ok = false;
			}
			if (ok) {
				f0_cfg.scale_total = stot0;
				f0_cfg.ds4_mode    = ds4_mode;
				f0_cfg.tnrmi_iova  = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_TNRMO_F1;
				f0_cfg.tnrmi_w     = f1_w;
				f0_cfg.tnrmi_h     = f1_h;
				f0_cfg.reci_iova   = IMGSYS_F1_OUT0_IOVA;
				f0_cfg.reci_w      = f1_w;
				f0_cfg.reci_h      = f1_h;
				f0_cfg.rec_10b     = f1_10b;
				f0_cfg.tnrsi_iova  = tnrso_out_iova;
				cam->mcnr_out_valid_slot = 0U;
				cam->mcnr_f12_valid = true;
			}
		}
	}

	/*
	 * Frame N >= 1: Run (OMC_TNR -> TRAW Direct Link warped-history pyramid
	 * + confidence downscale) concurrently in silicon with (OMC_LITE weight-map warp GREY
	 * warp of TNRWO -> TNRWI across F0..F5) in ONE GCE0 batch (0 DRAM 4K U02A roundtrip!).
	 */
	if (want_tnr && omc_ok) {
		bool ms_active = use_ms && cam->mcnr_f12_valid;
		bool use_f3 = ms_active && cam->mcnr_has_f3 && want_f3;
		bool use_f4 = use_f3 && cam->mcnr_f4_seeded && want_f4;
		bool use_f5 = use_f4 && cam->mcnr_f5_seeded && want_f5;
		bool use_f6 = use_f5 && want_f6;
		bool use_dl_prep = READ_ONCE(omc_traw_dl_en) && cam->traw_mapped;
		bool can_ds_prev = ms_active && split_pq && cam->wpe_out_cpu != NULL;
		struct n1x_omc_m2m_job jobs[8];
		u32 njobs = 0U;

		if (can_ds_prev && !use_dl_prep)
			n1x_omc_add_job(jobs, &njobs, prev_iova, IMGSYS_WPE_OUT_IOVA,
					w, h, true);
		if (cam->p2_tnrw_cpu[0] && cam->p2_tnrw_cpu[1])
			n1x_omc_add_job(jobs, &njobs,
					tnrw_src ? IMGSYS_TNRW1_IOVA : IMGSYS_TNRW0_IOVA,
					tnrw_dst ? IMGSYS_TNRW1_IOVA : IMGSYS_TNRW0_IOVA,
					w, h, false);
		if (ms_active) {
			n1x_omc_add_job(jobs, &njobs,
					IMGSYS_MCNR_AUX_IOVA + (tnrw_src ? MCNR_OFF_TNRW_F1_1 : MCNR_OFF_TNRW_F1_0),
					IMGSYS_MCNR_AUX_IOVA + (tnrw_dst ? MCNR_OFF_TNRW_F1_1 : MCNR_OFF_TNRW_F1_0),
					f1_w, f1_h, false);
			n1x_omc_add_job(jobs, &njobs,
					IMGSYS_MCNR_AUX_IOVA + (tnrw_src ? MCNR_OFF_TNRW_F2_1 : MCNR_OFF_TNRW_F2_0),
					IMGSYS_MCNR_AUX_IOVA + (tnrw_dst ? MCNR_OFF_TNRW_F2_1 : MCNR_OFF_TNRW_F2_0),
					f2_w, f2_h, false);
			if (use_f3)
				n1x_omc_add_job(jobs, &njobs,
						IMGSYS_MCNR_AUX_IOVA + (tnrw_src ? MCNR_OFF_TNRW_F3_1 : MCNR_OFF_TNRW_F3_0),
						IMGSYS_MCNR_AUX_IOVA + (tnrw_dst ? MCNR_OFF_TNRW_F3_1 : MCNR_OFF_TNRW_F3_0),
						f3_w, f3_h, false);
			if (use_f4)
				n1x_omc_add_job(jobs, &njobs,
						IMGSYS_MCNR_AUX_IOVA + (tnrw_src ? MCNR_OFF_TNRW_F4_1 : MCNR_OFF_TNRW_F4_0),
						IMGSYS_MCNR_AUX_IOVA + (tnrw_dst ? MCNR_OFF_TNRW_F4_1 : MCNR_OFF_TNRW_F4_0),
						f4_w, f4_h, false);
			if (use_f5)
				n1x_omc_add_job(jobs, &njobs,
						IMGSYS_MCNR_AUX_IOVA + (tnrw_src ? MCNR_OFF_TNRW_F5_1 : MCNR_OFF_TNRW_F5_0),
						IMGSYS_MCNR_AUX_IOVA + (tnrw_dst ? MCNR_OFF_TNRW_F5_1 : MCNR_OFF_TNRW_F5_0),
						f5_w, f5_h, false);
		}
		if (use_dl_prep) {
			bool want_conf_ds = ms_active && has_conf;

			if ((can_ds_prev || want_conf_ds || njobs > 0U) &&
			    n1x_omc_traw_run_prep(cam, prev_iova, w, h, can_ds_prev,
						  use_f3, use_f4, use_f5, use_f6,
						  want_conf_ds, jobs, njobs,
						  b2_cmds, &b2_ncmds, &b2_last_hi) == 0) {
				if (njobs > 0U)
					wpe_w_done = true;
				if (can_ds_prev)
					ds_prev_done = true;
				if (want_conf_ds)
					conf_ds_done = true;
			}
		} else if (njobs > 0U && n1x_omc_run_m2m_batch(cam, jobs, njobs) == 0) {
			wpe_w_done = true;
			if (can_ds_prev &&
			    n1x_traw_run_ds_prev(cam, IMGSYS_WPE_OUT_IOVA, w, h, true,
						 use_f3, use_f4, use_f5, use_f6, has_conf) == 0) {
				ds_prev_done = true;
				conf_ds_done = has_conf;
			}
		}
	}
	if (use_ms && cam->mcnr_f12_valid && has_conf && !conf_ds_done && !chain_b2) {
		bool use_f3 = cam->mcnr_has_f3 && want_f3;
		bool use_f4 = use_f3 && cam->mcnr_f4_seeded && want_f4;
		bool use_f5 = use_f4 && cam->mcnr_f5_seeded && want_f5;

		if (n1x_traw_run_ds_prev(cam, 0ULL, w, h, false,
					 use_f3, use_f4, use_f5, false, true) == 0)
			conf_ds_done = true;
	}

	if (use_ms && cam->mcnr_f12_valid) {
		bool use_f3 = cam->mcnr_has_f3 && want_f3;
		bool use_f4 = use_f3 && cam->mcnr_f4_seeded && want_f4;
		bool use_f5 = use_f4 && cam->mcnr_f5_seeded && want_f5;
		bool use_f6 = use_f5 && want_f6 && ds_prev_done;
		bool idi_done = false;
		u8 stot = use_f5 ? 7U : (use_f4 ? 6U : (use_f3 ? 5U : 4U));
		u32 conf_w = cam->me_l0_w >> 2;
		u32 conf_h = cam->me_l0_h >> 2;
		u64 conf_base = IMGSYS_ME_WORK_IOVA + ME_OFF_CONF;
		u32 tnrw_in_s  = wpe_w_done ? tnrw_dst : tnrw_src;
		u32 tnrw_out_s = wpe_w_done ? tnrw_src : tnrw_dst;
		u32 prev_ms = ds_prev_done ? 1U : (cam->mcnr_out_valid_slot & 1U);
		u32 curr_ms = ds_prev_done ? 0U : (prev_ms ^ 1U);
		u64 f1_out_curr = curr_ms ? IMGSYS_F1_OUT1_IOVA : IMGSYS_F1_OUT0_IOVA;
		u64 f1_out_prev = prev_ms ? IMGSYS_F1_OUT1_IOVA : IMGSYS_F1_OUT0_IOVA;
		u64 f2_out_curr = curr_ms ? IMGSYS_F2_OUT1_IOVA : IMGSYS_F2_OUT0_IOVA;
		u64 f2_out_prev = prev_ms ? IMGSYS_F2_OUT1_IOVA : IMGSYS_F2_OUT0_IOVA;
		u64 f3_out_curr = curr_ms ? IMGSYS_F3_OUT1_IOVA : IMGSYS_F3_OUT0_IOVA;
		u64 f3_out_prev = prev_ms ? IMGSYS_F3_OUT1_IOVA : IMGSYS_F3_OUT0_IOVA;
		u64 f4_out_curr = IMGSYS_MCNR_AUX_IOVA + (curr_ms ? MCNR_OFF_F4_OUT_1 : MCNR_OFF_F4_OUT_0);
		u64 f4_out_prev = IMGSYS_MCNR_AUX_IOVA + (prev_ms ? MCNR_OFF_F4_OUT_1 : MCNR_OFF_F4_OUT_0);
		u64 f5_out_curr = IMGSYS_MCNR_AUX_IOVA + (curr_ms ? MCNR_OFF_F5_OUT_1 : MCNR_OFF_F5_OUT_0);
		u64 f5_out_prev = IMGSYS_MCNR_AUX_IOVA + (prev_ms ? MCNR_OFF_F5_OUT_1 : MCNR_OFF_F5_OUT_0);
		bool f3_small_conf = conf_ds_done && (f3_w < conf_w || f3_h < conf_h);
		bool f4_small_conf = conf_ds_done && (f4_w < conf_w || f4_h < conf_h);
		bool f5_small_conf = conf_ds_done && (f5_w < conf_w || f5_h < conf_h);
		bool f6_small_conf = conf_ds_done && (f6_w < conf_w || f6_h < conf_h);
		ktime_t ms_t0 = ktime_get();

		ret = 0;
		if (use_f6) {
			/* Scale F6 (1/64x, F6 IDI): NR3D TNR_D1 mode 6 -> IDI_OUT + TNRSO */
			memset(&sc_cfg, 0, sizeof(sc_cfg));
			sc_cfg.scale_idx   = 6;
			sc_cfg.scale_total = 7;
			sc_cfg.idi_mode    = true;
			sc_cfg.in_10b      = cam->pyr_f6_10b;
			sc_cfg.out_10b     = cam->pyr_f6_10b;
			sc_cfg.ref_10b     = cam->pyr_f6_10b;
			sc_cfg.tnrci_iova  = has_conf ? (f6_small_conf ? (IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_CONF_F6) : conf_base) : 0ULL;
			sc_cfg.tnrci_w     = f6_small_conf ? f6_w : conf_w;
			sc_cfg.tnrci_h     = f6_small_conf ? f6_h : conf_h;
			sc_cfg.tnrso_iova  = tnrso_out_iova + 6U * 256U;
			if (n1x_dip_run_pass_ex(cam, pyr_f6_iova, f6_p_iova,
						idi_out_iova, f6_w, f6_h, tnr_frame_idx, &sc_cfg,
						b2_cmds, &b2_ncmds, &b2_last_hi) == 0)
				idi_done = true;
		}
		if (use_f5) {
			/* Scale F5 (1/32x, DS2): fuses F6 IDI RECI_D1 + F5_P VIPI_D1 + warped TNRWI */
			memset(&sc_cfg, 0, sizeof(sc_cfg));
			sc_cfg.scale_idx   = 5;
			sc_cfg.scale_total = 7;
			sc_cfg.tnr_only    = !msyuv_on;
			sc_cfg.msyuv_scale = msyuv_on;
			sc_cfg.in_10b      = cam->pyr_f5_10b;
			sc_cfg.out_10b     = cam->pyr_f5_10b;
			sc_cfg.ref_10b     = cam->pyr_f5_10b;
			sc_cfg.tnrwi_iova  = IMGSYS_MCNR_AUX_IOVA + (tnrw_in_s  ? MCNR_OFF_TNRW_F5_1 : MCNR_OFF_TNRW_F5_0);
			sc_cfg.tnrwo_iova  = IMGSYS_MCNR_AUX_IOVA + (tnrw_out_s ? MCNR_OFF_TNRW_F5_1 : MCNR_OFF_TNRW_F5_0);
			sc_cfg.tnrci_iova  = has_conf ? (f5_small_conf ? (IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_CONF_F5) : conf_base) : 0ULL;
			sc_cfg.tnrci_w     = f5_small_conf ? f5_w : conf_w;
			sc_cfg.tnrci_h     = f5_small_conf ? f5_h : conf_h;
			sc_cfg.reci_iova   = idi_done ? idi_out_iova : 0ULL;
			sc_cfg.reci_w      = idi_done ? f6_w : 0U;
			sc_cfg.reci_h      = idi_done ? f6_h : 0U;
			sc_cfg.rec_10b     = cam->pyr_f6_10b;
			sc_cfg.tnrmo_iova  = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_TNRMO_F5;
			sc_cfg.tnrsi_iova  = idi_done ? (tnrso_out_iova + 6U * 256U) : tnrso_in_iova;
			sc_cfg.tnrso_iova  = tnrso_out_iova + 5U * 256U;
			ret = n1x_dip_run_pass_ex(cam, pyr_f5_iova, f5_out_prev,
						  f5_out_curr, f5_w, f5_h, tnr_frame_idx, &sc_cfg,
						  b2_cmds, &b2_ncmds, &b2_last_hi);
		}
		if (!ret && use_f4) {
			/* Scale F4 (1/16x, DS2): MCNR scale + MSYUV + F5 REC/TNRMO + TNRSO chain */
			memset(&sc_cfg, 0, sizeof(sc_cfg));
			sc_cfg.scale_idx   = 4;
			sc_cfg.scale_total = stot;
			sc_cfg.tnr_only    = !msyuv_on;
			sc_cfg.msyuv_scale = msyuv_on;
			sc_cfg.in_10b      = cam->pyr_f4_10b;
			sc_cfg.out_10b     = cam->pyr_f4_10b;
			sc_cfg.ref_10b     = cam->pyr_f4_10b;
			sc_cfg.tnrwi_iova  = IMGSYS_MCNR_AUX_IOVA + (tnrw_in_s  ? MCNR_OFF_TNRW_F4_1 : MCNR_OFF_TNRW_F4_0);
			sc_cfg.tnrwo_iova  = IMGSYS_MCNR_AUX_IOVA + (tnrw_out_s ? MCNR_OFF_TNRW_F4_1 : MCNR_OFF_TNRW_F4_0);
			sc_cfg.tnrci_iova  = has_conf ? (f4_small_conf ? (IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_CONF_F4) : conf_base) : 0ULL;
			sc_cfg.tnrci_w     = f4_small_conf ? f4_w : conf_w;
			sc_cfg.tnrci_h     = f4_small_conf ? f4_h : conf_h;
			sc_cfg.tnrmi_iova  = use_f5 ? (IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_TNRMO_F5) : 0ULL;
			sc_cfg.tnrmi_w     = use_f5 ? f5_w : 0U;
			sc_cfg.tnrmi_h     = use_f5 ? f5_h : 0U;
			sc_cfg.reci_iova   = use_f5 ? f5_out_curr : 0ULL;
			sc_cfg.reci_w      = use_f5 ? f5_w : 0U;
			sc_cfg.reci_h      = use_f5 ? f5_h : 0U;
			sc_cfg.rec_10b     = cam->pyr_f5_10b;
			sc_cfg.tnrmo_iova  = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_TNRMO_F4;
			sc_cfg.tnrsi_iova  = use_f5 ? (tnrso_out_iova + 5U * 256U) : tnrso_in_iova;
			sc_cfg.tnrso_iova  = tnrso_out_iova + 4U * 256U;
			ret = n1x_dip_run_pass_ex(cam, pyr_f4_iova, f4_out_prev,
						  f4_out_curr, f4_w, f4_h, tnr_frame_idx, &sc_cfg,
						  b2_cmds, &b2_ncmds, &b2_last_hi);
		}
		if (!ret && use_f3) {
			/* Scale F3 (1/8x DS2 or 1/64x DS4 Layer 5): TRAW F3_C vs warped-history pyramid F3_P + MSYUV */
			memset(&sc_cfg, 0, sizeof(sc_cfg));
			sc_cfg.scale_idx   = 3;
			sc_cfg.scale_total = stot;
			sc_cfg.ds4_mode    = ds4_mode;
			sc_cfg.tnr_only    = !msyuv_on;
			sc_cfg.msyuv_scale = msyuv_on;
			sc_cfg.in_10b      = cam->pyr_10b;
			sc_cfg.out_10b     = f3_10b;
			sc_cfg.ref_10b     = f3_10b;
			sc_cfg.tnrwi_iova  = IMGSYS_MCNR_AUX_IOVA + (tnrw_in_s  ? MCNR_OFF_TNRW_F3_1 : MCNR_OFF_TNRW_F3_0);
			sc_cfg.tnrwo_iova  = IMGSYS_MCNR_AUX_IOVA + (tnrw_out_s ? MCNR_OFF_TNRW_F3_1 : MCNR_OFF_TNRW_F3_0);
			sc_cfg.tnrci_iova  = has_conf ? (f3_small_conf ? (IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_CONF_F3) : conf_base) : 0ULL;
			sc_cfg.tnrci_w     = f3_small_conf ? f3_w : conf_w;
			sc_cfg.tnrci_h     = f3_small_conf ? f3_h : conf_h;
			sc_cfg.tnrmi_iova  = use_f4 ? (IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_TNRMO_F4) : 0ULL;
			sc_cfg.tnrmi_w     = use_f4 ? f4_w : 0U;
			sc_cfg.tnrmi_h     = use_f4 ? f4_h : 0U;
			sc_cfg.reci_iova   = use_f4 ? f4_out_curr : 0ULL;
			sc_cfg.reci_w      = use_f4 ? f4_w : 0U;
			sc_cfg.reci_h      = use_f4 ? f4_h : 0U;
			sc_cfg.rec_10b     = cam->pyr_f4_10b;
			sc_cfg.tnrmo_iova  = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_TNRMO_F3;
			sc_cfg.tnrsi_iova  = use_f4 ? (tnrso_out_iova + 4U * 256U) : tnrso_in_iova;
			sc_cfg.tnrso_iova  = tnrso_out_iova + 3U * 256U;
			ret = n1x_dip_run_pass_ex(cam, IMGSYS_PYR_F3_IOVA, f3_out_prev,
						  f3_out_curr, f3_w, f3_h, tnr_frame_idx, &sc_cfg,
						  b2_cmds, &b2_ncmds, &b2_last_hi);
		}
		if (!ret) {
			/* Scale F2 (1/4x DS2 or 1/16x DS4): TRAW F2_C vs warped-history pyramid F2_P + MSYUV */
			memset(&sc_cfg, 0, sizeof(sc_cfg));
			sc_cfg.scale_idx   = 2;
			sc_cfg.scale_total = stot;
			sc_cfg.ds4_mode    = ds4_mode;
			sc_cfg.tnr_only    = !msyuv_on;
			sc_cfg.msyuv_scale = msyuv_on;
			sc_cfg.in_10b      = cam->pyr_10b;
			sc_cfg.out_10b     = f2_10b;
			sc_cfg.ref_10b     = f2_10b;
			sc_cfg.tnrwi_iova  = IMGSYS_MCNR_AUX_IOVA + (tnrw_in_s  ? MCNR_OFF_TNRW_F2_1 : MCNR_OFF_TNRW_F2_0);
			sc_cfg.tnrwo_iova  = IMGSYS_MCNR_AUX_IOVA + (tnrw_out_s ? MCNR_OFF_TNRW_F2_1 : MCNR_OFF_TNRW_F2_0);
			sc_cfg.tnrci_iova  = has_conf ? conf_base : 0ULL;
			sc_cfg.tnrci_w     = conf_w;
			sc_cfg.tnrci_h     = conf_h;
			sc_cfg.tnrmi_iova  = use_f3 ? (IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_TNRMO_F3) : 0ULL;
			sc_cfg.tnrmi_w     = use_f3 ? f3_w : 0U;
			sc_cfg.tnrmi_h     = use_f3 ? f3_h : 0U;
			sc_cfg.reci_iova   = use_f3 ? f3_out_curr : 0ULL;
			sc_cfg.reci_w      = use_f3 ? f3_w : 0U;
			sc_cfg.reci_h      = use_f3 ? f3_h : 0U;
			sc_cfg.rec_10b     = f3_10b;
			sc_cfg.tnrmo_iova  = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_TNRMO_F2;
			sc_cfg.tnrsi_iova  = use_f3 ? (tnrso_out_iova + 3U * 256U) : tnrso_in_iova;
			sc_cfg.tnrso_iova  = tnrso_out_iova;
			ret = n1x_dip_run_pass_ex(cam, IMGSYS_PYR_F2_IOVA, f2_out_prev,
						  f2_out_curr, f2_w, f2_h, tnr_frame_idx, &sc_cfg,
						  b2_cmds, &b2_ncmds, &b2_last_hi);
		}
		if (!ret) {
			/* Scale F1 (1/2x DS2 or 1/4x DS4): TRAW F1_C vs warped-history pyramid F1_P + MSYUV */
			memset(&sc_cfg, 0, sizeof(sc_cfg));
			sc_cfg.scale_idx   = 1;
			sc_cfg.scale_total = stot;
			sc_cfg.ds4_mode    = ds4_mode;
			sc_cfg.tnr_only    = !msyuv_on;
			sc_cfg.msyuv_scale = msyuv_on;
			sc_cfg.in_10b      = cam->pyr_10b;
			sc_cfg.out_10b     = f1_10b;
			sc_cfg.ref_10b     = f1_10b;
			sc_cfg.tnrwi_iova  = IMGSYS_MCNR_AUX_IOVA + (tnrw_in_s  ? MCNR_OFF_TNRW_F1_1 : MCNR_OFF_TNRW_F1_0);
			sc_cfg.tnrwo_iova  = IMGSYS_MCNR_AUX_IOVA + (tnrw_out_s ? MCNR_OFF_TNRW_F1_1 : MCNR_OFF_TNRW_F1_0);
			sc_cfg.tnrci_iova  = has_conf ? conf_base : 0ULL;
			sc_cfg.tnrci_w     = conf_w;
			sc_cfg.tnrci_h     = conf_h;
			sc_cfg.tnrmi_iova  = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_TNRMO_F2;
			sc_cfg.tnrmi_w     = f2_w;
			sc_cfg.tnrmi_h     = f2_h;
			sc_cfg.reci_iova   = f2_out_curr;
			sc_cfg.reci_w      = f2_w;
			sc_cfg.reci_h      = f2_h;
			sc_cfg.rec_10b     = f2_10b;
			sc_cfg.tnrmo_iova  = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_TNRMO_F1;
			sc_cfg.tnrsi_iova  = tnrso_out_iova;
			ret = n1x_dip_run_pass_ex(cam, IMGSYS_PYR_F1_IOVA, f1_out_prev,
						  f1_out_curr, f1_w, f1_h, tnr_frame_idx, &sc_cfg,
						  b2_cmds, &b2_ncmds, &b2_last_hi);
			if (!ret) {
				cam->mcnr_out_valid_slot = (u8)curr_ms;
				f0_cfg.scale_total = stot;
				f0_cfg.ds4_mode    = ds4_mode;
				f0_cfg.tnrmi_iova  = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_TNRMO_F1;
				f0_cfg.tnrmi_w     = f1_w;
				f0_cfg.tnrmi_h     = f1_h;
				f0_cfg.reci_iova   = f1_out_curr;
				f0_cfg.reci_w      = f1_w;
				f0_cfg.reci_h      = f1_h;
				f0_cfg.rec_10b     = f1_10b;
				f0_cfg.tnrsi_iova  = tnrso_out_iova;
				if (cam->mcnr_log_cnt < 3U) {
					pr_debug(DRV_NAME ": MCNR(%s L%u) %s%s%s%sF2(%ux%u)->F1(%ux%u) dsp=%d wpew=%d OK dt=%lldus conf=%ux%u\n",
						ds4_mode ? "DS4" : "DS2", stot,
						idi_done ? "F6(IDI)->" : "", use_f5 ? "F5->" : "",
						use_f4 ? "F4->" : "", use_f3 ? "F3->" : "",
						f2_w, f2_h, f1_w, f1_h,
						ds_prev_done ? 1 : 0, wpe_w_done ? 1 : 0,
						ktime_us_delta(ktime_get(), ms_t0),
						has_conf ? conf_w : 0U,
						has_conf ? conf_h : 0U);
					cam->mcnr_log_cnt++;
				}
			}
		}
	}

	if (has_conf) {
		f0_cfg.tnrci_iova  = IMGSYS_ME_WORK_IOVA + ME_OFF_CONF;
		f0_cfg.tnrci_w     = cam->me_l0_w >> 2;
		f0_cfg.tnrci_h     = cam->me_l0_h >> 2;
	}

	/* Scale F0 (1x): 10-bit U02A P1 input + WPE_EIS->DIP_A (WIF_D1) + OMC_TNR->DIP_A (WIF_D2) */
	f0_cfg.in_10b = cam->p1_10b;
	f0_cfg.wpe_eis_dl = use_wpe_eis_dl;
	if (first_tnr) {
		f0_cfg.tnrwo_iova = IMGSYS_TNRW0_IOVA;
	} else if (want_tnr) {
		u32 tnrw_in_s  = wpe_w_done ? tnrw_dst : tnrw_src;
		u32 tnrw_out_s = wpe_w_done ? tnrw_src : tnrw_dst;

		f0_cfg.tnrwi_iova = tnrw_in_s  ? IMGSYS_TNRW1_IOVA : IMGSYS_TNRW0_IOVA;
		f0_cfg.tnrwo_iova = tnrw_out_s ? IMGSYS_TNRW1_IOVA : IMGSYS_TNRW0_IOVA;
		if (split_pq && omc_ok && prev_iova != 0ULL)
			f0_cfg.wpe_dl = true;
	}

	/*
	 * Single-pass DIP_A F0 (IMG4O pre-TNC TNR ref + IMG3O output):
	 * Writes clean pre-TNC/pre-EE 10-bit U02A TNR history to IMG4O/IMG4BO (ref_out_iova)
	 * while simultaneously streaming SNR + TNC_D1 (GTM+BCE+C3D) + EECNR + ANS
	 * to final IMG3O/IMG3BO (out_iova, zero-copy V4L2 buffer) in ONE pass!
	 */
	if (split_pq) {
		f0_cfg.with_snrs = true;
		f0_cfg.img4o_iova = ref_out_iova;
		f0_cfg.ref_10b = true;
	}
	if (use_pqdip_dl && pq_dst_iova != 0ULL) {
		f0_cfg.pqdip_dl    = true;
		f0_cfg.pq_no_img3o = true;
		f0_cfg.pq_dst_iova = pq_dst_iova;
		f0_cfg.pq_out_w    = pq_out_w;
		f0_cfg.pq_out_h    = pq_out_h;
		f0_cfg.pq_zoom_q8  = pq_zoom_q8;
	}

	ret = n1x_dip_run_pass_ex(cam, in_iova, first_tnr ? in_iova : prev_iova, out_iova, w, h,
				  tnr_frame_idx, &f0_cfg, b2_cmds, &b2_ncmds, &b2_last_hi);
	if (b1_in_flight) {
		int b1_ret = n1x_gce_wait_cmds(cam, (const u64 *)cam->gce_cmd_cpu, b1_ncmds);

		if (b1_ret) {
			cam->me_valid = false;
			cam->tncs_valid = false;
			cam->tnr_valid = false;
			return b1_ret;
		}
		dma_rmb();
		if (cam->tncs_valid) {
			n1x_hw_tncs_process_stats(cam);
			if (cam->s0_tnc0_ptr && cam->bce_curve_valid)
				memcpy(&cam->s0_tnc0_ptr[42], cam->bce_lut_cache,
				       sizeof(cam->bce_lut_cache));
			if (cam->s0_tnc1_ptr && cam->kc_curve_valid) {
				cam->s0_tnc1_ptr[45] |= BIT(3);
				memcpy(&cam->s0_tnc1_ptr[56], cam->kc_curve_cache,
				       sizeof(cam->kc_curve_cache));
			}
		}
	}
	if (!ret && chain_b2 && b2_ncmds > 0U) {
		ktime_t b2_t0 = ktime_get();

		wmb();
		gce_emit_eoc_jump(b2_cmds, &b2_ncmds);
		ret = n1x_gce_run_cmds(cam, b2_cmds, b2_ncmds);
		if (ret) {
			pr_err_ratelimited(DRV_NAME ": Chained Batch-2 %ux%u (ncmds=%u) failed: %d (%lldus)\n",
					   w, h, b2_ncmds, ret, ktime_us_delta(ktime_get(), b2_t0));
			cam->wpe_inited = false;
			cam->omc_lite_inited = false;
			cam->pqdip_inited = false;
			cam->wpe_eis_inited = false;
			cam->tnr_valid = false;
		} else if (cam->wpe_log_cnt < 3U) {
			pr_debug(DRV_NAME ": 4-engine+MCNR+DIP_S0 Batch-2 OK %ux%u (ncmds=%u pqdl=%d) dt=%lldus\n",
				 w, h, b2_ncmds, use_pqdip_dl ? 1 : 0,
				 ktime_us_delta(ktime_get(), b2_t0));
			cam->wpe_log_cnt++;
		}
	}
	if (!ret) {
		if (first_tnr)
			cam->tnrw_valid_slot = 0U;
		else if (want_tnr)
			cam->tnrw_valid_slot = (u8)(wpe_w_done ? tnrw_src : tnrw_dst);
	}
	return ret;
}

/* Pass-2 WPE_EIS (0x34200000, PD 10, GCE ev 72) 4-tap Lanczos warp engine */
/* Standalone M2M fallback for WPE_EIS (used only when wpe_eis_dl_en=0) */
static int n1x_wpe_eis_run_frame(struct n1x_cam_dev *cam,
				 u64 in_iova, u64 out_iova,
				 u32 w, u32 h)
{
	const u32 wmap_w = 33U, wmap_h = 21U;
	const u32 veci_xbytes = ALIGN(wmap_w * 4U, 8U);   /* 136 B */
	const u32 wmap_stride = ALIGN(wmap_w * 4U, 16U);  /* 144 B */
	const u32 mv_ref_w = 576U, mv_ref_h = 352U;
	u64 wmap_x_iova = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_WPE_WMAP_X;
	u64 wmap_y_iova = IMGSYS_MCNR_AUX_IOVA + MCNR_OFF_WPE_WMAP_Y;
	u64 y_sz = (u64)w * (u64)h;
	u32 nstripes = 1U;
	u32 sw;
	u32 stripe_desc_bytes[4] = { 0 };

	if (w > 1920U) {
		if (w <= 3840U && (w % 2U) == 0U && ((w / 2U) & 15U) == 0U)
			nstripes = 2U;
		else if ((w % 4U) == 0U && ((w / 4U) & 15U) == 0U)
			nstripes = 4U;
	}
	sw = w / nstripes;
	u64 *cmds = cam->gce_cmd_cpu;
	u32 ncmds = 0, last_hi = 0xffffffffU, i, s;
	u32 vgen_step_h, vgen_step_v, v2m_step_h, v2m_step_v, v2m_rt_h, v2m_rt_v;
	int k1 = READ_ONCE(wpe_eis_ldc_k1);
	ktime_t t0 = ktime_get();
	int ret;

	if (!wpe_eis_en || !cam->wpe_mapped || !cam->mcnr_mapped ||
	    !cam->wpe_cq_cpu || !cam->mcnr_aux_cpu || !cam->gce0 ||
	    !cam->gce_cmd_cpu || !cam->imgsys_powered)
		return -ENODEV;
	if (w < 64U || h < 64U || (w & 15U) || (h & 3U))
		return -EINVAL;

	n1x_wpe_eis_update_grid(cam, w, h, k1);

	vgen_step_h = (u32)(((u64)(wmap_w - 1U) << 24) / (u64)(w - 1U));
	vgen_step_v = (u32)(((u64)(wmap_h - 1U) << 24) / (u64)(h - 1U));
	v2m_step_h  = (u32)((((u64)(w - 1U) * 327680ULL) / (u64)(wmap_w - 1U) + 5ULL) / 10ULL);
	v2m_step_v  = (u32)((((u64)(h - 1U) * 327680ULL) / (u64)(wmap_h - 1U) + 5ULL) / 10ULL);
	v2m_rt_h    = (u32)((((u64)w * 640ULL) / (u64)mv_ref_w + 5ULL) / 10ULL);
	v2m_rt_v    = (u32)((((u64)h * 640ULL) / (u64)mv_ref_h + 5ULL) / 10ULL);

	for (s = 0; s < nstripes; s++) {
		u64 cq_s_iova = IMGSYS_WPE_CQ_IOVA + (u64)s * 0x2000ULL;
		u64 vreg_iova = cq_s_iova + 0x1000ULL;
		u32 sx = s * sw;
		u64 u_start = (u64)sx * (u64)vgen_step_h;
		u32 ndesc = 0, voff = 0;
		u32 tile_edge = (nstripes == 1U) ? 0xfU :
				(0xcU | (s == 0U ? 0x1U : 0U) | (s == nstripes - 1U ? 0x2U : 0U));
		struct dip_cq_desc *descs = (struct dip_cq_desc *)((u8 *)cam->wpe_cq_cpu + s * 0x2000U);
		u32 *vreg = (u32 *)((u8 *)cam->wpe_cq_cpu + s * 0x2000U + 0x1000U);

		vreg[voff + 0] = 0x3803621cU;
		vreg[voff + 1] = 0x00031b01U;
		dip_cq_add(descs, &ndesc, 0x0004U, 2U, vreg_iova + voff * 4ULL);
		voff += 4U;

		vreg[voff + 0] = 0x30002012U;
		vreg[voff + 1] = 0x20070843U;
		dip_cq_add(descs, &ndesc, 0x000cU, 2U, vreg_iova + voff * 4ULL);
		voff += 4U;

		vreg[voff] = tile_edge;
		dip_cq_add(descs, &ndesc, 0x01b0U, 1U, vreg_iova + voff * 4ULL);
		voff += 2U;

		/* VECI / VEC2I / SVECI / SVEC2I */
		vreg[voff + 0] = 0U;
		vreg[voff + 1] = 0U;
		vreg[voff + 2] = veci_xbytes - 1U;
		vreg[voff + 3] = wmap_h - 1U;
		vreg[voff + 4] = wmap_stride;
		vreg[voff + 5] = 0U;
		vreg[voff + 6] = 0x10000080U;
		dip_cq_add(descs, &ndesc, 0x0648U, 7U, vreg_iova + voff * 4ULL);
		dip_cq_add(descs, &ndesc, 0x06c8U, 7U, vreg_iova + voff * 4ULL);
		voff += 8U;

		vreg[voff + 0] = 0U;
		vreg[voff + 1] = 0U;
		vreg[voff + 2] = (veci_xbytes << 2) - 1U;
		vreg[voff + 3] = wmap_h - 1U;
		vreg[voff + 4] = wmap_stride;
		vreg[voff + 5] = 0U;
		vreg[voff + 6] = 0x10000080U;
		dip_cq_add(descs, &ndesc, 0x0488U, 7U, vreg_iova + voff * 4ULL);
		dip_cq_add(descs, &ndesc, 0x0748U, 7U, vreg_iova + voff * 4ULL);
		voff += 8U;

		/* WPEO Y + WPEO2 UV crop & DMA */
		vreg[voff + 0] = (sw - 1U) << 16;
		vreg[voff + 1] = (h - 1U) << 16;
		dip_cq_add(descs, &ndesc, 0x0340U, 2U, vreg_iova + voff * 4ULL);
		voff += 2U;

		vreg[voff + 0] = ((sw >> 1) - 1U) << 16;
		vreg[voff + 1] = ((h >> 1) - 1U) << 16;
		dip_cq_add(descs, &ndesc, 0x0380U, 2U, vreg_iova + voff * 4ULL);
		voff += 2U;

		vreg[voff + 0] = sx;
		vreg[voff + 1] = 0U;
		vreg[voff + 2] = sw - 1U;
		vreg[voff + 3] = h - 1U;
		vreg[voff + 4] = w;
		vreg[voff + 5] = 0U;
		vreg[voff + 6] = 0x10000080U;
		dip_cq_add(descs, &ndesc, 0x07c8U, 7U, vreg_iova + voff * 4ULL);
		voff += 8U;

		vreg[voff + 0] = sx;
		vreg[voff + 1] = 0U;
		vreg[voff + 2] = sw - 1U;
		vreg[voff + 3] = (h >> 1) - 1U;
		vreg[voff + 4] = w;
		vreg[voff + 5] = 0U;
		vreg[voff + 6] = 0x10000040U;
		dip_cq_add(descs, &ndesc, 0x0888U, 7U, vreg_iova + voff * 4ULL);
		voff += 8U;

		/* CACHI 2D texture input */
		vreg[voff + 0] = 0U;
		vreg[voff + 1] = 0U;
		vreg[voff + 2] = w;
		dip_cq_add(descs, &ndesc, 0x0b54U, 3U, vreg_iova + voff * 4ULL);
		dip_cq_add(descs, &ndesc, 0x0b68U, 3U, vreg_iova + voff * 4ULL);
		voff += 4U;

		vreg[voff + 0] = 0U;
		vreg[voff + 1] = 0U;
		vreg[voff + 2] = 0U;
		dip_cq_add(descs, &ndesc, 0x0b90U, 3U, vreg_iova + voff * 4ULL);
		voff += 4U;

		vreg[voff + 0] = 0x100U;
		dip_cq_add(descs, &ndesc, 0x0b40U, 1U, vreg_iova + voff * 4ULL);
		vreg[voff + 1] = 0x40010000U;
		dip_cq_add(descs, &ndesc, 0x0b48U, 1U, vreg_iova + (voff + 1U) * 4ULL);
		vreg[voff + 2] = 0x000a0008U;
		dip_cq_add(descs, &ndesc, 0x0b8cU, 1U, vreg_iova + (voff + 2U) * 4ULL);
		vreg[voff + 3] = 0x00080010U;
		dip_cq_add(descs, &ndesc, 0x0bc0U, 1U, vreg_iova + (voff + 3U) * 4ULL);
		dip_cq_add(descs, &ndesc, 0x0c00U, 1U, vreg_iova + (voff + 3U) * 4ULL);
		vreg[voff + 4] = 0U;
		dip_cq_add(descs, &ndesc, 0x0104U, 1U, vreg_iova + (voff + 4U) * 4ULL);
		vreg[voff + 5] = 2U;
		dip_cq_add(descs, &ndesc, 0x0ba0U, 1U, vreg_iova + (voff + 5U) * 4ULL);
		vreg[voff + 6] = 0x02000000U;
		vreg[voff + 7] = 0x00000002U;
		dip_cq_add(descs, &ndesc, 0x0eccU, 2U, vreg_iova + (voff + 6U) * 4ULL);
		voff += 8U;

		if (s == 0U) {
			memset(&vreg[voff], 0, 32U * sizeof(u32));
			dip_cq_add(descs, &ndesc, 0x0f10U, 2U, vreg_iova + voff * 4ULL);
			dip_cq_add(descs, &ndesc, 0x0f18U, 32U, vreg_iova + voff * 4ULL);
			dip_cq_add(descs, &ndesc, 0x0fb8U, 2U, vreg_iova + voff * 4ULL);
			voff += 32U;
		}

		/* VGEN (0x0a00, 20 regs) */
		memset(&vreg[voff], 0, 20U * sizeof(u32));
		vreg[voff + 0]  = 0x80000010U;
		vreg[voff + 1]  = (wmap_h << 16) | wmap_w;
		vreg[voff + 2]  = (h << 16) | sw;
		vreg[voff + 3]  = vgen_step_h;
		vreg[voff + 4]  = vgen_step_v;
		vreg[voff + 5]  = (u32)(u_start >> 24);
		vreg[voff + 6]  = (u32)(u_start & 0xffffffU);
		vreg[voff + 9]  = 0x1000U;
		vreg[voff + 12] = (h << 16) | w;
		vreg[voff + 13] = 0x200U;
		vreg[voff + 14] = v2m_step_h;
		vreg[voff + 15] = v2m_step_v;
		vreg[voff + 16] = ((v2m_rt_v & 0xfffU) << 16) | (v2m_rt_h & 0xfffU);
		vreg[voff + 18] = sx & 0xffffU;
		vreg[voff + 19] = 0x20U;
		dip_cq_add(descs, &ndesc, 0x0a00U, 20U, vreg_iova + voff * 4ULL);
		voff += 20U;

		if (s == 0U) {
			memset(&vreg[voff], 0, 7U * sizeof(u32));
			vreg[voff + 1] = 0x00000003U;
			dip_cq_add(descs, &ndesc, 0x0500U, 7U, vreg_iova + voff * 4ULL);
			voff += 8U;

			memcpy(&vreg[voff], wpe_eis_psp_lut, 33U * sizeof(u32));
			dip_cq_add(descs, &ndesc, 0x051cU, 33U, vreg_iova + voff * 4ULL);
			voff += 34U;
		}

		descs[ndesc].cmd = 0x1c000000U;
		descs[ndesc].iova_lo = 0U;
		descs[ndesc].iova_hi = 0U;
		ndesc++;
		stripe_desc_bytes[s] = ndesc * sizeof(struct dip_cq_desc);
	}

	/* GCE0 commands targeting WPE_EIS (0x34200000, PD 10, GCE_EV_WPE_EIS_THR0 = 72) */
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34000008U, 0xffffffffU);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34000058U, 0xffffffffU);
	if (!cam->wpe_eis_inited) {
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34200034U, 1U);
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34200034U, 4U);
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34200034U, 0U);
		for (i = 0; i < ARRAY_SIZE(wpe_eis_init_tbl); i++)
			gce_emit_write(cmds, &ncmds, &last_hi,
				       0x34200000U + wpe_eis_init_tbl[i].off,
				       wpe_eis_init_tbl[i].val);
	}
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34200014U, 0x80000000U);
	gce_emit_write(cmds, &ncmds, &last_hi, 0x342000c8U, 0x80000000U);

	gce_emit_write(cmds, &ncmds, &last_hi, 0x34200640U, lower_32_bits(wmap_x_iova));
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34200644U, upper_32_bits(wmap_x_iova));
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34200480U, lower_32_bits(wmap_x_iova));
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34200484U, upper_32_bits(wmap_x_iova));
	gce_emit_write(cmds, &ncmds, &last_hi, 0x342006c0U, lower_32_bits(wmap_y_iova));
	gce_emit_write(cmds, &ncmds, &last_hi, 0x342006c4U, upper_32_bits(wmap_y_iova));
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34200740U, lower_32_bits(wmap_y_iova));
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34200744U, upper_32_bits(wmap_y_iova));
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34200b4cU, lower_32_bits(in_iova));
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34200b50U, upper_32_bits(in_iova));
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34200b60U, lower_32_bits(in_iova + y_sz));
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34200b64U, upper_32_bits(in_iova + y_sz));
	gce_emit_write(cmds, &ncmds, &last_hi, 0x342007c0U, lower_32_bits(out_iova));
	gce_emit_write(cmds, &ncmds, &last_hi, 0x342007c4U, upper_32_bits(out_iova));
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34200880U, lower_32_bits(out_iova + y_sz));
	gce_emit_write(cmds, &ncmds, &last_hi, 0x34200884U, upper_32_bits(out_iova + y_sz));

	for (s = 0; s < nstripes; s++) {
		u64 cq_s_iova = IMGSYS_WPE_CQ_IOVA + (u64)s * 0x2000ULL;

		gce_emit_write(cmds, &ncmds, &last_hi, 0x3420001cU, 0xffffffffU);
		gce_emit_write(cmds, &ncmds, &last_hi, 0x342000d8U, 0xffffffffU);
		gce_emit_write(cmds, &ncmds, &last_hi, 0x342000e0U, 0xffffffffU);
		gce_emit_write(cmds, &ncmds, &last_hi, 0x342000e8U, 0xffffffffU);

		gce_emit_write(cmds, &ncmds, &last_hi, 0x34200c48U, 0x11U);
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34200c4cU, lower_32_bits(cq_s_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34200c50U, upper_32_bits(cq_s_iova));
		gce_emit_write(cmds, &ncmds, &last_hi, 0x34200c54U, stripe_desc_bytes[s]);

		gce_emit_clear_ev(cmds, &ncmds, GCE_EV_WPE_EIS_THR0);
		gce_emit_write(cmds, &ncmds, &last_hi, 0x342000a8U, 1U);
		gce_emit_wfe(cmds, &ncmds, GCE_EV_WPE_EIS_THR0);
	}
	wmb();
	gce_emit_eoc_jump(cmds, &ncmds);

	dma_wmb();
	ret = n1x_gce_run_cmds(cam, cmds, ncmds);
	if (ret) {
		pr_err_ratelimited(DRV_NAME ": WPE_EIS %ux%u failed: %d\n", w, h, ret);
	} else {
		cam->wpe_eis_inited = true;
		if (cam->wpe_eis_log_cnt < 3U) {
			pr_debug(DRV_NAME ": WPE_EIS OK %ux%u (0x3420 PD10 ev=72 stripes=%u wmap=%ux%u k1=%d) dt=%lldus\n",
				 w, h, nstripes, wmap_w, wmap_h, k1,
				 ktime_us_delta(ktime_get(), t0));
			cam->wpe_eis_log_cnt++;
		}
	}
	return ret;
}

static int mbox_pd(struct n1x_cam_dev *cam, u32 pd_id, bool on)
{
	u8 buf[256] = {0};
	buf[0] = 1;
	memcpy(buf + 1, &pd_id, 4);
	buf[5] = on ? 1 : 0;
	return mbox_send(cam, buf, on ? "PD ON" : "PD OFF");
}

static int mbox_clks(struct n1x_cam_dev *cam, const u32 *clks, u8 count, bool on, const char *tag)
{
	u8 buf[256] = {0};
	int i;
	buf[0] = 2;
	for (i = 0; i < count; i++)
		memcpy(buf + 1 + i * 4, &clks[i], 4);
	buf[81] = on ? 1 : 0;
	buf[82] = count;
	return mbox_send(cam, buf, tag);
}

static int mbox_clk_rate(struct n1x_cam_dev *cam, u32 clk_id, u32 rate_mhz, const char *tag)
{
	u8 buf[256] = {0};
	buf[0] = 3;
	memcpy(buf + 1, &clk_id, 4);
	memcpy(buf + 5, &rate_mhz, 4);
	return mbox_send(cam, buf, tag);
}

/* ==================== ROT0 & CCU0 Boot + IPC ==================== */

static int rot_send(struct n1x_cam_dev *cam, u8 cmd, u8 subcmd, const u32 *payload, u8 count, u32 *reply_hdr)
{
	int i;
	u32 hdr;

	if (reply_hdr)
		*reply_hdr = 0xffffffffU;

	for (i = 0; i < 1000; i++) {
		if (readl(cam->rot + 0x20) & 1)
			break;
		udelay(100);
	}
	if (!(readl(cam->rot + 0x20) & 1))
		return -ETIMEDOUT;

	hdr = (u32)cmd | (((u32)count & 0xf) << 8) | ((u32)subcmd << 12);
	writel(hdr, cam->rot + 0x10);
	for (i = 0; i < count; i++)
		writel(payload[i], cam->rot + 0x10);
	wmb();
	writel(1U, cam->rot + 0x30);

	for (i = 0; i < 5000; i++) {
		if (readl(cam->rot + 0x80) & 1)
			break;
		udelay(100);
	}
	if (!(readl(cam->rot + 0x80) & 1))
		return -ETIMEDOUT;

	(void)readl(cam->rot + 0x70);
	for (i = 0; i < count; i++)
		(void)readl(cam->rot + 0x70);
	writel(1U, cam->rot + 0x90);

	for (i = 0; i < 10000; i++) {
		if (readl(cam->rot + 0x50) & 1)
			break;
		udelay(100);
	}
	if (readl(cam->rot + 0x50) & 1) {
		u32 r_stat = readl(cam->rot + 0x50);
		u32 r_hdr = readl(cam->rot + 0x40);
		u32 r_cnt = (r_stat >> 8) & 0xf;
		for (i = 0; i < r_cnt; i++)
			(void)readl(cam->rot + 0x40);
		writel(1U, cam->rot + 0x60);
		if (reply_hdr)
			*reply_hdr = r_hdr;
	}
	return 0;
}

static int ccu_ipc_send_ack(struct n1x_cam_dev *cam, u32 feat_id, u32 msg_id,
			    const void *data, u32 len, u32 *ack_out)
{
	void __iomem *hdr = cam->ccu + CCU_IPC_HDR;
	void __iomem *buf = cam->ccu + CCU_IPC_BUF;
	const u32 *src = data;
	u32 wcnt, ack = 0x66669999U;
	int i;

	for (i = 0; i < (len + 3) / 4; i++)
		writel(src[i], buf + i * 4);
	wmb();

	wcnt = readl(hdr + 0x00);
	writel(0x66669999U, hdr + 0x18);
	writel(wcnt == 0xffffffffU ? 0U : wcnt + 1U, hdr + 0x00);
	writel(feat_id, hdr + 0x08);
	writel(msg_id, hdr + 0x0c);
	writel((u32)(CCU0_PHYS + CCU_IPC_BUF), hdr + 0x10);
	writel(len, hdr + 0x14);
	wmb();
	writel(1U, cam->ccu + CCU_IPC_TRIG);

	for (i = 0; i < 2000; i++) {
		ack = readl(hdr + 0x18);
		if (ack != 0x66669999U)
			break;
		udelay(100);
	}
	if (ack_out)
		*ack_out = ack;
	if (ack == 0x66669999U) {
		pr_err(DRV_NAME ": CCU IPC feat=%u msg=0x%x timeout\n", feat_id, msg_id);
		return -ETIMEDOUT;
	}
	return 0;
}

static int ccu_ipc_send(struct n1x_cam_dev *cam, u32 feat_id, u32 msg_id, const void *data, u32 len)
{
	return ccu_ipc_send_ack(cam, feat_id, msg_id, data, len, NULL);
}

static const u8 n1x_ccu_verified_sha256[SHA256_DIGEST_SIZE] = {
	0xf5, 0x5a, 0xbf, 0x8c, 0x28, 0x61, 0xd1, 0xb1,
	0xeb, 0xb4, 0xf2, 0xc4, 0xa1, 0x4a, 0x69, 0x06,
	0x19, 0xfa, 0x66, 0x00, 0xaf, 0x79, 0xe8, 0x9a,
	0xee, 0x3a, 0x79, 0x0c, 0x00, 0xca, 0x04, 0x5e,
};

static int boot_ccu(struct n1x_cam_dev *cam)
{
	const struct firmware *fw = NULL;
	u32 fw_id, fw_total, fw_body, r_hdr = 0xffffffffU;
	u32 payload[3];
	int i, ret;

	/* Check if CCU is already booted and alive */
	if (readl(cam->ccu + CCU_CTL_OFF + 0x20) == 0xffff00a5U) {
		pr_info(DRV_NAME ": CCU0 already booted\n");
		cam->ccu_booted = true;
		return 0;
	}

	ret = request_firmware(&fw, "n1x_ccu.bin", cam->ccu_dev);
	if (ret) {
		pr_err(DRV_NAME ": request_firmware(n1x_ccu.bin) failed: %d\n", ret);
		return ret;
	}
	if (fw->size <= 4 || fw->size - 4 > SZ_256K) {
		pr_err(DRV_NAME ": invalid n1x_ccu.bin size (%zu bytes)\n", fw->size);
		release_firmware(fw);
		return -EINVAL;
	}
	if (!cam->fw_logged) {
		u8 fw_sha[SHA256_DIGEST_SIZE];

		sha256(fw->data, fw->size, fw_sha);
		if (!memcmp(fw_sha, n1x_ccu_verified_sha256, SHA256_DIGEST_SIZE))
			pr_info(DRV_NAME ": n1x_ccu.bin (%zu bytes, sha256=%*phN, verified)\n",
				fw->size, SHA256_DIGEST_SIZE, fw_sha);
		else
			pr_warn(DRV_NAME ": n1x_ccu.bin (%zu bytes, sha256=%*phN) differs from verified firmware (%*phN)\n",
				fw->size, SHA256_DIGEST_SIZE, fw_sha,
				SHA256_DIGEST_SIZE, n1x_ccu_verified_sha256);
		cam->fw_logged = true;
	}

	fw_id = *(const u32 *)fw->data;
	fw_total = (u32)fw->size;
	fw_body = (u32)(fw->size - 4);
	memcpy(cam->fw_cpu, fw->data + 4, fw_body);
	for (i = 0; i < fw_body; i += 64)
		asm volatile("dc cvac, %0" :: "r"(cam->fw_cpu + i) : "memory");
	dsb(sy);
	release_firmware(fw);

	memset(cam->log_cpu, 0, SZ_512K);
	*(u32 *)(cam->log_cpu) = 0xDDDDDDDD;
	*(u32 *)(cam->log_cpu + 0x20000) = 0xDDDDDDDD;
	wmb();

	writel((u32)(cam->log_dma >> 8), cam->ccu + CCU_CTL_OFF + 0x08);
	writel((u32)((cam->log_dma + 0x20000) >> 8), cam->ccu + CCU_CTL_OFF + 0x0C);
	writel((u32)((cam->log_dma + 0x40000) >> 8), cam->ccu + CCU_CTL_OFF + 0x1C);
	writel(6, cam->ccu + CCU_CTL_OFF + 0x10);
	writel(0, cam->ccu + CCU_CTL_OFF + 0x14);
	wmb();

	/* Drain stale ROT0 RX */
	while (readl(cam->rot + 0x50) & 1) {
		(void)readl(cam->rot + 0x40);
		writel(1U, cam->rot + 0x60);
		udelay(10);
	}

	payload[0] = fw_id;
	payload[1] = fw_body;
	payload[2] = (u32)cam->fw_dma;
	ret = rot_send(cam, 0x18, 0, payload, 3, &r_hdr);
	if (ret)
		return ret;
	if ((r_hdr >> 12) != 0) {
		payload[1] = fw_total;
		ret = rot_send(cam, 0x18, 0, payload, 3, &r_hdr);
		if (ret)
			return ret;
	}

	for (i = 0; i < 1000; i++) {
		if (readl(cam->ccu + CCU_CTL_OFF + 0x20) == 0xffff0000U)
			break;
		udelay(100);
	}
	writel(0U, cam->ccu + CCU_CTL_OFF + 0x20);
	wmb();
	for (i = 0; i < 2000; i++) {
		if (readl(cam->ccu + CCU_CTL_OFF + 0x20) == 0xffff00a5U)
			break;
		udelay(100);
	}
	if (readl(cam->ccu + CCU_CTL_OFF + 0x20) != 0xffff00a5U) {
		pr_err(DRV_NAME ": CCU0 handshake failed (CTL+20=0x%08x)\n",
		       readl(cam->ccu + CCU_CTL_OFF + 0x20));
		return -EIO;
	}
	cam->ccu_booted = true;
	pr_info(DRV_NAME ": CCU0 booted OK\n");
	return 0;
}

/* ==================== OV08X40 I2C Control ==================== */

static int ov_write_reg(struct n1x_cam_dev *cam, u16 reg, u8 val)
{
	u8 buf[3] = { reg >> 8, reg & 0xff, val };
	struct i2c_msg msg = {
		.addr = OV08X40_I2C_ADDR,
		.flags = 0,
		.len = 3,
		.buf = buf,
	};
	int ret = i2c_transfer(cam->i2c_adap, &msg, 1);
	return (ret == 1) ? 0 : (ret < 0 ? ret : -EIO);
}

static int ov_read_reg(struct n1x_cam_dev *cam, u16 reg, u8 *val)
{
	u8 rbuf[2] = { reg >> 8, reg & 0xff };
	struct i2c_msg msgs[2] = {
		{ .addr = OV08X40_I2C_ADDR, .flags = 0, .len = 2, .buf = rbuf },
		{ .addr = OV08X40_I2C_ADDR, .flags = I2C_M_RD, .len = 1, .buf = val },
	};
	int ret = i2c_transfer(cam->i2c_adap, msgs, 2);
	return (ret == 2) ? 0 : (ret < 0 ? ret : -EIO);
}

static int ov_fill_regs(struct n1x_cam_dev *cam, u16 start_reg, size_t count, u8 val)
{
	u8 buf[34];
	size_t off = 0;

	while (off < count) {
		size_t chunk = min_t(size_t, count - off, 32U);
		u16 reg = start_reg + (u16)off;
		struct i2c_msg msg = {
			.addr = OV08X40_I2C_ADDR,
			.flags = 0,
			.len = (u16)(2 + chunk),
			.buf = buf,
		};
		int ret;

		buf[0] = reg >> 8;
		buf[1] = reg & 0xff;
		memset(&buf[2], val, chunk);
		ret = i2c_transfer(cam->i2c_adap, &msg, 1);
		if (ret != 1)
			return (ret < 0) ? ret : -EIO;
		off += chunk;
	}
	return 0;
}

static int ov_write_table(struct n1x_cam_dev *cam, const struct ov08x40_regval *tbl, size_t n)
{
	size_t i;
	int ret;
	for (i = 0; i < n; i++) {
		ret = ov_write_reg(cam, tbl[i].reg, tbl[i].val);
		if (ret)
			return ret;
	}
	return 0;
}

static void n1x_calc_p1_dims(const struct n1x_cam_dev *cam, u32 *pw, u32 *ph)
{
	/*
	 * Pass-1 / Pass-2 resolution topology:
	 * Low-res V4L2 modes (<=1280x720) keep Pass-1 YUVO_R3 + full Pass-2
	 * (TRAW 10-bit pyramid + ME + MCNR + DIP_A) at full preview resolution
	 * and downscale at the end via DIP_A -> PQDIP_B Direct Link (0 DRAM roundtrip!).
	 */
	u32 w = cam->fmt.width;
	u32 h = cam->fmt.height;

	if (hw_isp && cam->imgsys_mapped) {
		if (w == 960U && h == 600U) {
			*pw = 1920U;
			*ph = 1200U;
			return;
		}
		if (w == 640U && h == 480U) {
			*pw = 1600U;
			*ph = 1200U;
			return;
		}
		if (w == 640U && h == 360U) {
			*pw = 1920U;
			*ph = 1080U;
			return;
		}
		if (w == 1280U && h == 720U) {
			*pw = 1920U;
			*ph = 1080U;
			return;
		}
	}
	*pw = w;
	*ph = h;
}

static void n1x_update_timing(struct n1x_cam_dev *cam)
{
	int i, best = 0;
	u32 best_diff = 0xffffffffU;
	bool over_fhd = (cam->fmt.width > 1920U || cam->fmt.height > 1200U);
	bool is_full;

	n1x_calc_p1_dims(cam, &cam->p1_w, &cam->p1_h);

	for (i = 0; i < ARRAY_SIZE(n1x_fps_modes); i++) {
		u32 diff;

		if (over_fhd && n1x_fps_modes[i].fps > 30)
			continue;
		diff = abs((int)cam->fps - (int)n1x_fps_modes[i].fps);
		if (diff < best_diff) {
			best_diff = diff;
			best = i;
		}
	}
	cam->fps = n1x_fps_modes[best].fps;
	if (over_fhd && cam->fps > 30)
		cam->fps = 30;

	/* Full 3840x2400 readout above 1920x1200; 2x2-binned 1920x1200 at <=1920x1200 */
	is_full = over_fhd;
	if (is_full) {
		cam->raw_w = 3840;
		cam->raw_h = hw_isp ? 2400 :
			     ((cam->fmt.width * 9U == cam->fmt.height * 16U) ?
			      2160 : 2400);
		cam->exp_shift = 1;
	} else {
		cam->raw_w = 1920;
		cam->raw_h = hw_isp ? 1200 :
			     ((cam->fmt.width == 1920U &&
			       cam->fmt.height == 1080U) ? 1080 : 1200);
		cam->exp_shift = 0;
	}
	cam->raw_stride = (cam->raw_w * 10) / 8;
	cam->raw_size = cam->raw_stride * cam->raw_h;
	cam->vts = is_full ? n1x_fps_modes[best].vts_full : n1x_fps_modes[best].vts_bin;
	cam->max_exp = (u32)cam->vts - 8;
}

static void ov_set_vts(struct n1x_cam_dev *cam, u16 vts)
{
	u8 buf[4] = { 0x38, 0x0e, (vts >> 8) & 0xff, vts & 0xff };
	struct i2c_msg msg = {
		.addr = OV08X40_I2C_ADDR,
		.flags = 0,
		.len = 4,
		.buf = buf,
	};

	if (!cam->i2c_adap)
		return;
	mutex_lock(&cam->ov_i2c_lock);
	if (i2c_transfer(cam->i2c_adap, &msg, 1) == 1)
		cam->hw_vts = vts;
	mutex_unlock(&cam->ov_i2c_lock);
}

static inline u32 n1x_max_again(const struct n1x_cam_dev *cam)
{
	/* Full OV08X40 15.5x analog gain (0x0f80), matching hardware P-line */
	(void)cam;
	return 0x0f80U;
}

static void ov_set_vts_exposure_gain_sync(struct n1x_cam_dev *cam, u16 vts, u32 exp, u32 again)
{
	u32 max_exp;
	u32 max_ag = n1x_max_again(cam);
	u32 gmode = READ_ONCE(ov_grp_mode);
	bool vts_chg, exp_chg, ag_chg, use_grp;
	u32 n_groups, n_msgs = 0;
	u8 grp_start[3] = { 0x32, 0x08, 0x00 };
	u8 vts_buf[4];
	u8 exp_buf[5];
	u8 ag_buf[4];
	u8 grp_end[3]   = { 0x32, 0x08, 0x10 };
	u8 grp_go[3];
	struct i2c_msg msgs[6];

	if (!cam->i2c_adap)
		return;
	if (!vts)
		vts = cam->vts ? cam->vts : 0x15b4;
	max_exp = (u32)vts - 8U;
	exp = clamp_t(u32, exp, 8U, max_exp);
	again = clamp_t(u32, again, 0x0100U, max_ag);

	/*
	 * Program OV08X40 VTS + Shutter + Analog Gain via multi-byte auto-increment
	 * I2C burst writes in a single i2c_transfer (matching hardware / upstream
	 * ov08x40.c). Skipping unchanged register groups and omitting 0x3208 group
	 * hold when only a single register pair changes cuts i2c-mt65xx latency from
	 * ~13ms (8 individual transfers) down to ~1.5ms (1 burst message), while
	 * still wrapping multi-group updates (e.g. P-line EXP+AG crossings) in an
	 * atomic Group-0 quick-launch (0xe0) burst so they latch on the exact same
	 * sensor frame without 0xa0 delay-launch starvation!
	 */
	mutex_lock(&cam->ov_i2c_lock);
	vts_chg = (vts != cam->hw_vts);
	exp_chg = (exp != cam->hw_exp);
	ag_chg  = (again != cam->hw_again);
	n_groups = (vts_chg ? 1U : 0U) + (exp_chg ? 1U : 0U) + (ag_chg ? 1U : 0U);
	if (!n_groups) {
		mutex_unlock(&cam->ov_i2c_lock);
		return;
	}

	use_grp = (gmode != 0U) && (n_groups >= 2U || gmode == 2U);
	if (use_grp) {
		msgs[n_msgs].addr  = OV08X40_I2C_ADDR;
		msgs[n_msgs].flags = 0;
		msgs[n_msgs].len   = 3;
		msgs[n_msgs].buf   = grp_start;
		n_msgs++;
	}
	if (vts_chg) {
		vts_buf[0] = 0x38;
		vts_buf[1] = 0x0e;
		vts_buf[2] = (vts >> 8) & 0xff;
		vts_buf[3] = vts & 0xff;
		msgs[n_msgs].addr  = OV08X40_I2C_ADDR;
		msgs[n_msgs].flags = 0;
		msgs[n_msgs].len   = 4;
		msgs[n_msgs].buf   = vts_buf;
		n_msgs++;
	}
	if (exp_chg) {
		exp_buf[0] = 0x35;
		exp_buf[1] = 0x00;
		exp_buf[2] = (exp >> 16) & 0xff;
		exp_buf[3] = (exp >> 8) & 0xff;
		exp_buf[4] = exp & 0xff;
		msgs[n_msgs].addr  = OV08X40_I2C_ADDR;
		msgs[n_msgs].flags = 0;
		msgs[n_msgs].len   = 5;
		msgs[n_msgs].buf   = exp_buf;
		n_msgs++;
	}
	if (ag_chg) {
		ag_buf[0] = 0x35;
		ag_buf[1] = 0x08;
		ag_buf[2] = (again >> 8) & 0x0f;
		ag_buf[3] = again & 0xff;
		msgs[n_msgs].addr  = OV08X40_I2C_ADDR;
		msgs[n_msgs].flags = 0;
		msgs[n_msgs].len   = 4;
		msgs[n_msgs].buf   = ag_buf;
		n_msgs++;
	}
	if (use_grp) {
		grp_go[0] = 0x32;
		grp_go[1] = 0x08;
		grp_go[2] = (gmode == 2U) ? 0xa0 : 0xe0;
		msgs[n_msgs].addr  = OV08X40_I2C_ADDR;
		msgs[n_msgs].flags = 0;
		msgs[n_msgs].len   = 3;
		msgs[n_msgs].buf   = grp_end;
		n_msgs++;
		msgs[n_msgs].addr  = OV08X40_I2C_ADDR;
		msgs[n_msgs].flags = 0;
		msgs[n_msgs].len   = 3;
		msgs[n_msgs].buf   = grp_go;
		n_msgs++;
	}

	if (i2c_transfer(cam->i2c_adap, msgs, n_msgs) == (int)n_msgs) {
		cam->hw_vts = vts;
		cam->hw_exp = exp;
		cam->hw_again = again;
	}
	cam->cur_vts = vts;
	mutex_unlock(&cam->ov_i2c_lock);
}

static void ov_i2c_work_fn(struct work_struct *work)
{
	struct n1x_cam_dev *cam = container_of(work, struct n1x_cam_dev, ov_i2c_work);
	unsigned long flags;
	u16 vts;
	u32 exp, again;

	for (;;) {
		spin_lock_irqsave(&cam->ov_i2c_spin, flags);
		if (!cam->ov_pend_dirty) {
			spin_unlock_irqrestore(&cam->ov_i2c_spin, flags);
			break;
		}
		vts = cam->ov_pend_vts;
		exp = cam->ov_pend_exp;
		again = cam->ov_pend_again;
		cam->ov_pend_dirty = false;
		spin_unlock_irqrestore(&cam->ov_i2c_spin, flags);

		if (!READ_ONCE(cam->streaming) || READ_ONCE(cam->suspending))
			break;
		ov_set_vts_exposure_gain_sync(cam, vts, exp, again);
	}
}

static void ov_set_vts_exposure_gain_async(struct n1x_cam_dev *cam, u16 vts, u32 exp, u32 again)
{
	unsigned long flags;

	if (!cam->i2c_adap)
		return;
	spin_lock_irqsave(&cam->ov_i2c_spin, flags);
	cam->ov_pend_vts = vts;
	cam->ov_pend_exp = exp;
	cam->ov_pend_again = again;
	cam->ov_pend_dirty = true;
	spin_unlock_irqrestore(&cam->ov_i2c_spin, flags);
	queue_work(system_highpri_wq, &cam->ov_i2c_work);
}

static void ov_set_vts_exposure_gain(struct n1x_cam_dev *cam, u16 vts, u32 exp, u32 again)
{
	unsigned long flags;

	spin_lock_irqsave(&cam->ov_i2c_spin, flags);
	cam->ov_pend_dirty = false;
	spin_unlock_irqrestore(&cam->ov_i2c_spin, flags);
	ov_set_vts_exposure_gain_sync(cam, vts, exp, again);
}

static void ov_set_exposure_gain(struct n1x_cam_dev *cam, u32 exp, u32 again)
{
	ov_set_vts_exposure_gain(cam, cam->cur_vts ? cam->cur_vts : cam->vts, exp, again);
}

static void ov_apply_flip(struct n1x_cam_dev *cam)
{
	/*
	 * OV08X40 hardware mirror/flip (0x3820 BIT(2)=VFlip, 0x3821 BIT(2)=HMirror)
	 * while preserving 2x2 binning bits (0x3820 BIT(1)=0x02, 0x3821 BIT(4)=0x10)
	 * in 1920x1200 binned mode! Yoga Pro 9 normal orientation uses HMirror=1.
	 * Group-0 hold latches atomically on frame boundary with 0% CPU and keeps
	 * zero-copy NV12 DMA active!
	 */
	u8 r3820 = ((cam->raw_w <= 1920U) ? 0x02U : 0x00U) | (cam->vflip ? 0x04U : 0x00U);
	u8 r3821 = ((cam->raw_w <= 1920U) ? 0x10U : 0x00U) | (cam->hflip ? 0x00U : 0x04U);
	u8 grp_start[3] = { 0x32, 0x08, 0x00 };
	u8 flip_buf[4]  = { 0x38, 0x20, r3820, r3821 };
	u8 grp_end[3]   = { 0x32, 0x08, 0x10 };
	u8 grp_go[3]    = { 0x32, 0x08, 0xe0 };
	struct i2c_msg msgs[4] = {
		{ .addr = OV08X40_I2C_ADDR, .flags = 0, .len = 3, .buf = grp_start },
		{ .addr = OV08X40_I2C_ADDR, .flags = 0, .len = 4, .buf = flip_buf },
		{ .addr = OV08X40_I2C_ADDR, .flags = 0, .len = 3, .buf = grp_end },
		{ .addr = OV08X40_I2C_ADDR, .flags = 0, .len = 3, .buf = grp_go },
	};

	if (!cam->i2c_adap)
		return;
	mutex_lock(&cam->ov_i2c_lock);
	i2c_transfer(cam->i2c_adap, msgs, 4);
	mutex_unlock(&cam->ov_i2c_lock);
}

static void n1x_sensor_gpio_wakeup(void)
{
	struct gpio_device *gdev;
	int base, pwr_gpio, rst_gpio;

	gdev = gpio_device_find_by_label("pinctrl_paris");
	if (!gdev)
		return;
	base = gpio_device_get_base(gdev);
	if (base < 0) {
		gpio_device_put(gdev);
		return;
	}
	pwr_gpio = base + 34; /* 0x22: OV08X40 power enable */
	rst_gpio = base + 39; /* 0x27: OV08X40 reset */

	if (gpio_request(pwr_gpio, "n1x_cam_pwr") == 0) {
		gpiod_direction_output(gpio_to_desc(pwr_gpio), 1);
		gpio_free(pwr_gpio);
	}
	if (gpio_request(rst_gpio, "n1x_cam_rst") == 0) {
		struct gpio_desc *d = gpio_to_desc(rst_gpio);
		gpiod_direction_output(d, 0);
		msleep(20);
		gpiod_set_value_cansleep(d, 1);
		msleep(50);
		gpio_free(rst_gpio);
	}
	gpio_device_put(gdev);
	pr_info(DRV_NAME ": OV08X40 cold-boot GPIO wake-up (pwr=%d, rst=%d)\n",
		pwr_gpio, rst_gpio);
}

static inline void n1x_save_ae_energy(struct n1x_cam_dev *cam,
				      u32 exp, u32 ag, u32 dg)
{
	cam->ae_phys_energy = div_u64((u64)exp * (u64)ag * (u64)dg *
				      (u64)n1x_bin_sens(cam) * 10000ULL,
				      n1x_line_rate_hz(cam));
}

static inline u32 n1x_ov08x40_quantize_again(u32 ag)
{
	/*
	 * OV08X40 0x3508/0x3509 analog gain (Q8, 0x0100=1.0x..0x0f80=15.5x)
	 * quantizes hardware gain in octave-doubling steps (verified live in silicon):
	 * 1.0x.. 2.0x (0x0100..0x01ff): step 0x10 (1/16x)
	 * 2.0x.. 4.0x (0x0200..0x03ff): step 0x20 (1/8x)
	 * 4.0x.. 8.0x (0x0400..0x07ff): step 0x40 (1/4x, up to +6.25% per step!)
	 * 8.0x..15.5x (0x0800..0x0f80): step 0x80 (1/2x, up to +6.25% per step!)
	 * Floor-quantize so the fractional residual target_ag / quant_ag is always
	 * in [1.000x .. 1.0625x) and compensated losslessly in Pass-1 DGN_R1
	 * (ISP8 3A ae_isp_gain).
	 */
	if (ag < 0x0100U)
		return 0x0100U;
	if (ag < 0x0200U)
		return ag & ~0x0fU;
	if (ag < 0x0400U)
		return ag & ~0x1fU;
	if (ag < 0x0800U)
		return ag & ~0x3fU;
	return min_t(u32, ag & ~0x7fU, 0x0f80U);
}

static inline void n1x_sync_ae_ctrls(struct n1x_cam_dev *cam)
{
	s32 exp_v = clamp_t(s32, (s32)cam->cur_exp, 8, 12492);
	s32 ag_v  = clamp_t(s32, (s32)cam->cur_again, 0x0100, 0x0f80);
	u32 dg_u  = cam->ae_dgain_q12 ? ((cam->ae_dgain_q12 + 8U) >> 4) :
		    (cam->cur_dgain ? cam->cur_dgain : 256U);
	s32 dg_v  = clamp_t(s32, (s32)dg_u, 256, 2048);

	if (cam->ctrl_exp)
		WRITE_ONCE(cam->ctrl_exp->val, (cam->ctrl_exp->cur.val = exp_v));
	if (cam->ctrl_gain)
		WRITE_ONCE(cam->ctrl_gain->val, (cam->ctrl_gain->cur.val = ag_v));
	if (cam->ctrl_dgain)
		WRITE_ONCE(cam->ctrl_dgain->val, (cam->ctrl_dgain->cur.val = dg_v));
}

static void n1x_ae_decompose_pline(const struct n1x_cam_dev *cam, u64 e_in,
				   u16 *out_vts, u32 *out_exp,
				   u32 *out_ag, u32 *out_dg_q12)
{
	/*
	 * Anti-flicker 8-stage P-line supporting 50 Hz (10/20/30/50 ms),
	 * 60 Hz (8.33/16.67/25/33.33/50 ms), and Disabled (continuous minimum-ISO
	 * shutter ramp). Holds full 30.0 fps up to 45x gain and uses a 50.0 ms
	 * (20.0 fps — exact multiple of BOTH 1/100 s and 1/120 s!) low-light floor.
	 */
	u32 max_ag = n1x_max_again(cam);
	u32 base_vts = cam->vts ? (u32)cam->vts : 0x15b4U;
	u32 base_max_exp = base_vts - 8U;
	u32 half_hz;

	if (cam->power_line_freq == V4L2_CID_POWER_LINE_FREQUENCY_60HZ)
		half_hz = 120U;
	else if (cam->power_line_freq == V4L2_CID_POWER_LINE_FREQUENCY_50HZ)
		half_hz = 100U;
	else if (cam->power_line_freq == V4L2_CID_POWER_LINE_FREQUENCY_AUTO)
		half_hz = (cam->flk_detected_hz == 60U) ? 120U : 100U;
	else
		half_hz = 0U;
	u32 lrate = n1x_line_rate_hz(cam);
	u32 lines_50ms = (lrate + 10U) / 20U;
	bool allow_ll_vts = cam->auto_lowlight_fps &&
			    cam->fps > 20U && cam->fps <= 30U &&
			    lines_50ms > base_max_exp;
	u32 ll_vts = allow_ll_vts ?
		     min_t(u32, 0x7ff0U, max_t(u32, base_vts, lines_50ms + 8U)) :
		     base_vts;
	u64 e_min = 8ULL * 0x0100ULL * 256ULL;
	u64 e_clamped = e_min;
	u16 new_vts = (u16)base_vts;
	u32 new_exp, new_ag, new_dg;

	if (half_hz == 0U) {
		/* Anti-flicker Disabled: continuous shutter up to max_exp at ISO 100,
		 * matching hardware OV08X40 AE gain breakpoints (45x / 64x) */
		u32 ll_exp = allow_ll_vts ? lines_50ms : base_max_exp;
		u32 dg_45x = clamp_t(u32, (45U * 65536U + (max_ag >> 1)) / max_ag, 256U, 2048U);
		u32 dg_64x = clamp_t(u32, (64U * 65536U + (max_ag >> 1)) / max_ag, 256U, 2048U);
		u64 e_max = (u64)ll_exp * (u64)max_ag * (u64)dg_64x;
		u64 e_next = clamp_t(u64, e_in, e_min, e_max);
		u64 e_sh_1x  = (u64)base_max_exp * 0x0100ULL * 256ULL;
		u64 e_sh_ag  = (u64)base_max_exp * (u64)max_ag * 256ULL;
		u64 e_sh_45x = (u64)base_max_exp * (u64)max_ag * (u64)dg_45x;

		e_clamped = e_next;
		if (e_next <= e_sh_1x) {
			u64 den = 0x0100ULL * 256ULL;

			new_exp = clamp_t(u32, (u32)div64_u64(e_next, den),
					  8U, base_max_exp);
			new_ag = 0x0100U;
			new_dg = 256U;
		} else if (e_next <= e_sh_ag) {
			u64 den = (u64)base_max_exp * 256ULL;

			new_exp = base_max_exp;
			new_ag = clamp_t(u32, (u32)div64_u64(e_next + (den >> 1), den),
					 0x0100U, max_ag);
			new_dg = 256U;
		} else if (!allow_ll_vts || e_next <= e_sh_45x) {
			u64 den = (u64)base_max_exp * (u64)max_ag;
			u32 dg_cap = allow_ll_vts ? dg_45x : dg_64x;

			new_exp = base_max_exp;
			new_ag = max_ag;
			new_dg = clamp_t(u32, (u32)div64_u64(e_next + (den >> 1), den),
					 256U, dg_cap);
		} else {
			u64 den = (u64)ll_exp * (u64)max_ag;

			new_vts = (u16)ll_vts;
			new_exp = ll_exp;
			new_ag = max_ag;
			new_dg = clamp_t(u32, (u32)div64_u64(e_next + (den >> 1), den),
					 256U, dg_64x);
		}
	} else {
		/*
		 * OV08X40 AE (anti-flicker P-line)
		 * 8-stage anti-flicker P-line:
		 * Stage 0: 15us..10ms @ 1.0x
		 * Stage 1: 10ms @ 1.0x..4.0x
		 * Stage 2-3: 20ms @ 2.0x..12.0x (pure analog gain, ZERO digital gain at 20ms!)
		 * Stage 4-5: 30ms @ 8.0x..45.0x (analog up to max_ag, then digital to 45x)
		 * Stage 6-7: 50ms (20fps) @ 27.0x..64.0x when auto_lowlight_fps is enabled
		 */
		u32 q1 = min_t(u32, (lrate + (half_hz >> 1)) / half_hz, base_max_exp);
		u32 q2 = (q1 * 2U <= base_max_exp) ? (q1 * 2U) : 0U;
		u32 q3 = (q1 * 4U <= base_max_exp && half_hz == 120U) ? (q1 * 4U) :
			 ((q1 * 3U <= base_max_exp) ? (q1 * 3U) : 0U);
		u32 top_sh = q3 ? q3 : (q2 ? q2 : q1);
		u32 ll_exp = allow_ll_vts ?
			     ((half_hz == 120U) ? (q1 * 6U) : (q1 * 5U)) : top_sh;
		u32 ag_12x = min_t(u32, 0x0c00U, max_ag);
		u32 dg_12x = (max_ag >= 0x0c00U) ? 256U :
			     clamp_t(u32, (12U * 65536U + (max_ag >> 1)) / max_ag, 256U, 2048U);
		u32 dg_45x = clamp_t(u32, (45U * 65536U + (max_ag >> 1)) / max_ag, 256U, 2048U);
		u32 dg_64x = clamp_t(u32, (64U * 65536U + (max_ag >> 1)) / max_ag, 256U, 2048U);
		u64 e_max = (u64)ll_exp * (u64)max_ag * (u64)dg_64x;
		u64 e_next = clamp_t(u64, e_in, e_min, e_max);

		e_clamped = e_next;
		if (allow_ll_vts && ll_exp + 8U > ll_vts)
			ll_vts = min_t(u32, 0x7ff0U, ll_exp + 8U);

		if (!q2) {
			u64 e_1_1x  = (u64)q1 * 0x0100ULL * 256ULL;
			u64 e_1_max = (u64)q1 * (u64)max_ag * 256ULL;

			if (e_next <= e_1_1x) {
				u64 den = 0x0100ULL * 256ULL;

				new_exp = clamp_t(u32, (u32)div64_u64(e_next, den),
						  8U, q1);
				new_ag = 0x0100U;
				new_dg = 256U;
			} else if (e_next <= e_1_max) {
				u64 den = (u64)q1 * 256ULL;

				new_exp = q1;
				new_ag = clamp_t(u32, (u32)div64_u64(e_next + (den >> 1), den),
						 0x0100U, max_ag);
				new_dg = 256U;
			} else {
				u64 den = (u64)q1 * (u64)max_ag;

				new_exp = q1;
				new_ag = max_ag;
				new_dg = clamp_t(u32, (u32)div64_u64(e_next + (den >> 1), den),
						 256U, dg_64x);
			}
		} else {
			u64 e_1_1x  = (u64)q1 * 0x0100ULL * 256ULL;
			u64 e_1_4x  = (u64)q1 * 0x0400ULL * 256ULL;
			u64 e_2_ag  = (u64)q2 * (u64)ag_12x * 256ULL;
			u64 e_2_12x = (u64)q2 * (u64)ag_12x * (u64)dg_12x;
			u64 e_3_ag  = (u64)top_sh * (u64)max_ag * 256ULL;
			u64 e_3_45x = (u64)top_sh * (u64)max_ag * (u64)dg_45x;
			/* +/-4% shutter-tier hysteresis prevents 10ms<->20ms<->30ms boundary chatter */
			u64 thr_1_4x  = (cam->cur_exp >= q2) ? ((e_1_4x * 245ULL) >> 8) : e_1_4x;
			u64 thr_2_12x = (q3 && cam->cur_exp >= top_sh) ? ((e_2_12x * 245ULL) >> 8) : e_2_12x;
			u64 thr_3_45x = (cam->cur_exp > top_sh) ? ((e_3_45x * 245ULL) >> 8) : e_3_45x;

			if (e_next <= e_1_1x) {
				u64 den = 0x0100ULL * 256ULL;

				new_exp = clamp_t(u32, (u32)div64_u64(e_next, den),
						  8U, q1);
				new_ag = 0x0100U;
				new_dg = 256U;
			} else if (e_next <= thr_1_4x) {
				u64 den = (u64)q1 * 256ULL;

				new_exp = q1;
				new_ag = clamp_t(u32, (u32)div64_u64(e_next + (den >> 1), den),
						 0x0100U, 0x0400U);
				new_dg = 256U;
			} else if (e_next <= e_2_ag) {
				u64 den = (u64)q2 * 256ULL;

				new_exp = q2;
				new_ag = clamp_t(u32, (u32)div64_u64(e_next + (den >> 1), den),
						 0x01e0U, ag_12x);
				new_dg = 256U;
			} else if (!q3 && !allow_ll_vts) {
				u64 den = (u64)q2 * (u64)max_ag;

				new_exp = q2;
				new_ag = max_ag;
				new_dg = clamp_t(u32, (u32)div64_u64(e_next + (den >> 1), den),
						 256U, dg_64x);
			} else if (e_next <= thr_2_12x) {
				u64 den = (u64)q2 * (u64)ag_12x;

				new_exp = q2;
				new_ag = ag_12x;
				new_dg = clamp_t(u32, (u32)div64_u64(e_next + (den >> 1), den),
						 256U, dg_12x);
			} else if (e_next <= e_3_ag) {
				u64 den = (u64)top_sh * 256ULL;

				new_exp = top_sh;
				new_ag = clamp_t(u32, (u32)div64_u64(e_next + (den >> 1), den),
						 0x03c0U, max_ag);
				new_dg = 256U;
			} else if (!allow_ll_vts || e_next <= thr_3_45x) {
				u64 den = (u64)top_sh * (u64)max_ag;
				u32 dg_cap = allow_ll_vts ? dg_45x : dg_64x;

				new_exp = top_sh;
				new_ag = max_ag;
				new_dg = clamp_t(u32, (u32)div64_u64(e_next + (den >> 1), den),
						 256U, dg_cap);
			} else {
				u64 den = (u64)ll_exp * (u64)max_ag;

				new_vts = (u16)ll_vts;
				new_exp = ll_exp;
				new_ag = max_ag;
				new_dg = clamp_t(u32, (u32)div64_u64(e_next + (den >> 1), den),
						 256U, dg_64x);
			}
		}
	}

	{
		/* Absorb 100% of sensor shutter-line & analog-gain quantization in Q12 DGN_R1 (0.024% step) */
		u32 q_ag = n1x_ov08x40_quantize_again(new_ag);
		u64 den = (u64)new_exp * (u64)q_ag;
		u32 dg_q12 = den ? clamp_t(u32, (u32)div64_u64(e_clamped * 16ULL + (den >> 1), den),
					   4096U, 32768U) : 4096U;

		(void)new_dg;

		*out_vts = new_vts;
		*out_exp = new_exp;
		*out_ag  = q_ag;
		*out_dg_q12 = dg_q12;
	}
}

static int ov_init_sensor(struct n1x_cam_dev *cam)
{
	u8 id0 = 0, id1 = 0, id2 = 0;
	int ret;

	n1x_update_timing(cam);

	ret = ov_read_reg(cam, 0x300a, &id0);
	if (ret || id0 != 0x56) {
		n1x_sensor_gpio_wakeup();
		ret = ov_read_reg(cam, 0x300a, &id0);
	}
	if (ret) {
		pr_err(DRV_NAME ": OV08X40 I2C read failed (%d) - check privacy switch\n", ret);
		return ret;
	}
	ov_read_reg(cam, 0x300b, &id1);
	ov_read_reg(cam, 0x300c, &id2);
	pr_info(DRV_NAME ": OV08X40 chip ID = 0x%02x%02x%02x (mode %ux%u @ %ufps)\n",
		id0, id1, id2, cam->raw_w, cam->raw_h, cam->fps);
	if (id0 != 0x56 || id1 != 0x08) {
		pr_err(DRV_NAME ": unexpected sensor ID\n");
		return -ENODEV;
	}

	/* Software reset */
	ov_write_reg(cam, 0x0103, 0x01);
	msleep(5);

	ret = ov_write_table(cam, ov08x40_800mbps_regs, ARRAY_SIZE(ov08x40_800mbps_regs));
	if (ret) return ret;
	ret = ov_write_table(cam, ov08x40_global_regs, ARRAY_SIZE(ov08x40_global_regs));
	if (ret) return ret;

	if (cam->raw_w == 3840) {
		if (cam->raw_h == 2400)
			ret = ov_write_table(cam, ov08x40_3840x2400_regs,
					     ARRAY_SIZE(ov08x40_3840x2400_regs));
		else
			ret = ov_write_table(cam, ov08x40_3840x2160_regs,
					     ARRAY_SIZE(ov08x40_3840x2160_regs));
	} else {
		ret = ov_write_table(cam, ov08x40_1920x1200_regs,
				     ARRAY_SIZE(ov08x40_1920x1200_regs));
		/* Sensor defaults 0x5000=0x55, 0x5001=0x00, 0x3426=0x10; keep 1080p vertical centering */
		if (!ret && cam->raw_h == 1080)
			ov_write_reg(cam, 0x3813, 0x3f);
	}
	/* Match OV08X40 CSI-2 init sequence: QCell crosstalk SRAM in ALL modes */
	if (!ret)
		ret = ov_fill_regs(cam, 0x5a80, 288, 0x75);
	if (!ret)
		ret = ov_fill_regs(cam, 0x5bc0, 864, 0x75);
	if (ret) return ret;

	/* Crop exact output size (+2 lines in HW ISP mode so TG_R1 can skip 1 line for GRBG->BGGR) */
	{
		u32 ov_h = hw_isp ? (cam->raw_h + 2) : cam->raw_h;
		ov_write_reg(cam, 0x3808, (cam->raw_w >> 8) & 0xff);
		ov_write_reg(cam, 0x3809, cam->raw_w & 0xff);
		ov_write_reg(cam, 0x380a, (ov_h >> 8) & 0xff);
		ov_write_reg(cam, 0x380b, ov_h & 0xff);
	}
	cam->hw_vts = 0;
	cam->hw_exp = 0;
	cam->hw_again = 0;
	ov_set_vts(cam, cam->vts);
	cam->cur_vts = cam->vts;
	ov_write_reg(cam, 0x4800, 0x64);
	if (cam->test_pattern > 0) {
		ov_write_reg(cam, 0x5000, 0x5f);
		ov_write_reg(cam, 0x53c1, 0x01);
		ov_write_reg(cam, 0x50c1, 0x01);
	}
	if (hw_isp) {
		ov_write_reg(cam, 0x3820, ((cam->raw_w <= 1920U) ? 0x02U : 0x00U) | (cam->vflip ? 0x04U : 0x00U));
		ov_write_reg(cam, 0x3821, ((cam->raw_w <= 1920U) ? 0x10U : 0x00U) | (cam->hflip ? 0x00U : 0x04U));
		cam->hw_flip_dirty = false;
	}

	/*
	 * Preserve converged physical exposure energy across resolution & FPS
	 * switches so guvcview mode changes open at exact steady-state brightness
	 * with zero dark/bright blink or AE hunting.
	 */
	memset(cam->dgn_ring_seq, 0, sizeof(cam->dgn_ring_seq));
	if (cam->ae_auto) {
		u16 init_vts = cam->vts;
		u32 init_dg_q12 = 4096U;

		if (cam->ae_phys_energy > 0) {
			u64 e_mode = div_u64(cam->ae_phys_energy *
					     (u64)n1x_line_rate_hz(cam),
					     (u64)n1x_bin_sens(cam) * 10000ULL);

			n1x_ae_decompose_pline(cam, e_mode, &init_vts,
					       &cam->cur_exp, &cam->cur_again,
					       &init_dg_q12);
			/*
			 * Always start a new mode/resolution at nominal VTS (e.g. 30fps)
			 * so switching 3840x2400 -> 1920x1200 never carries over stale
			 * low-light VTS hysteresis; AE will engage low-light VTS smoothly
			 * only if the new sensor mode itself genuinely needs >30ms shutter.
			 */
			if (init_vts > cam->vts) {
				init_vts = cam->vts;
				cam->cur_exp = min_t(u32, cam->cur_exp, cam->max_exp);
			}
			cam->cur_dgain_q12 = init_dg_q12;
			cam->ae_dgain_q12 = init_dg_q12;
			cam->cur_dgain = (init_dg_q12 + 8U) >> 4;
		} else {
			u32 lines_10ms = (n1x_line_rate_hz(cam) + 50U) / 100U;
			u32 exp_init = (lines_10ms * 2U <= cam->max_exp) ?
				       (lines_10ms * 2U) :
				       min_t(u32, lines_10ms, cam->max_exp);

			cam->cur_exp = clamp_t(u32, exp_init, 8U, cam->max_exp);
			cam->cur_again = (cam->raw_w >= 3840U) ? 0x07c0U : 0x0300U;
			cam->cur_dgain = (cam->raw_w >= 3840U) ? 400U : 256U;
			cam->cur_dgain_q12 = cam->cur_dgain << 4;
			cam->ae_dgain_q12 = cam->cur_dgain_q12;
			n1x_save_ae_energy(cam, cam->cur_exp, cam->cur_again,
					   cam->cur_dgain);
		}
		cam->ae_locked = false;
		cam->ae_settle = 2U;
		cam->awb_settle = 0U;
		ov_set_vts_exposure_gain(cam, init_vts, cam->cur_exp,
					 cam->cur_again);
		n1x_sync_ae_ctrls(cam);
	} else {
		cam->cur_exp = clamp_t(u32, (u32)cam->manual_exp, 8U, cam->max_exp);
		cam->cur_again = clamp_t(u32, (u32)cam->manual_gain,
					 0x0100U, n1x_max_again(cam));
		cam->cur_dgain = clamp_t(u32, (u32)cam->manual_dgain, 256U, 2048U);
		cam->cur_dgain_q12 = cam->cur_dgain << 4;
		cam->ae_dgain_q12 = cam->cur_dgain_q12;
		ov_set_vts_exposure_gain(cam, cam->cur_vts, cam->cur_exp,
					 cam->cur_again);
	}

	/* Stream ON */
	ov_write_reg(cam, 0x0100, 0x01);
	msleep(20);
	return 0;
}

/* ==================== Full Hardware Pipeline Setup ==================== */

static const u32 n1x_cisp_clks[] = {
	0x0A00, 0x0A01, 0x0A02, 0x0A03, 0x0A04, 0x0A09, 0x0A1D,
	0x0A20, 0x0A05, 0x0A06, 0x0A10, 0x0A11, 0x0A12, 0x0A13
};
static const u32 n1x_seninf_clks[] = { 0x0A04, 0x0A09, 0x0A0A };
static const u32 n1x_clv0_clks[] = {
	0x0A04, 0x0A01, 0x0A0B, 0x0A10, 0x0A11, 0x0A12, 0x0A13, 0x0A17
};
static const u32 n1x_mclk0_clk[] = { 0x0813 };
static const u32 n1x_ccu_clks[] = { 0x1A00, 0x1A01, 0x1A02, 0x1A04, 0x0652 };

static const u32 n1x_csuba_clks[] = {
	0x0A04, 0x0A05, 0x0A09, 0x0A10, 0x0A11, 0x0A12, 0x0A13
};
static const u32 n1x_clra_clks[] = { 0x0E00, 0x0E01, 0x0E02, 0x0E03, 0x0E04 };
static const u32 n1x_clya_clks[] = { 0x1600, 0x1601, 0x1602 };
static const u32 n1x_clsa_clks[] = { 0x1200, 0x1201 };

static struct i2c_adapter *n1x_get_ov08x40_adapter(void)
{
	struct i2c_adapter *adap = NULL;
	struct i2c_client *client;
	struct device *dev;

	dev = bus_find_device_by_name(&i2c_bus_type, NULL, "i2c-NVDA2810:00");
	if (dev) {
		client = i2c_verify_client(dev);
		if (client && client->adapter)
			adap = i2c_get_adapter(client->adapter->nr);
		put_device(dev);
		return adap;
	}
	if (acpi_dev_present("NVDA2810", NULL, -1))
		return NULL;
	return i2c_get_adapter(OV08X40_I2C_BUS);
}

static int n1x_hw_power_and_init(struct n1x_cam_dev *cam)
{
	struct arm_smccc_res res;
	int ret;

	if (cam->hw_inited)
		return 0;

	if (!cam->i2c_adap) {
		cam->i2c_adap = n1x_get_ov08x40_adapter();
		if (!cam->i2c_adap) {
			pr_err(DRV_NAME ": OV08X40 I2C adapter not available\n");
			return -ENODEV;
		}
		pr_info(DRV_NAME ": OV08X40 bound to i2c-%d (%s)\n",
			cam->i2c_adap->nr, cam->i2c_adap->name);
	}

	/* 1. Power domains & clocks */
	ret = mbox_pd(cam, 0, true);
	if (ret)
		return ret;
	ret = mbox_pd(cam, 2, true);
	if (ret)
		goto err_pd0;
	ret = mbox_pd(cam, 5, true);
	if (ret)
		goto err_pd2;
	ret = mbox_clks(cam, n1x_cisp_clks, ARRAY_SIZE(n1x_cisp_clks), true, "CISP_CLKS");
	if (ret)
		goto err_pd5;
	ret = mbox_clks(cam, n1x_seninf_clks, ARRAY_SIZE(n1x_seninf_clks), true, "SENINF_CLKS");
	if (ret)
		goto err_cisp;
	ret = mbox_clks(cam, n1x_clv0_clks, ARRAY_SIZE(n1x_clv0_clks), true, "CLV0_CLKS");
	if (ret)
		goto err_seninf;
	ret = mbox_clks(cam, n1x_mclk0_clk, ARRAY_SIZE(n1x_mclk0_clk), true, "MCLK0");
	if (ret)
		goto err_clv0;
	ret = mbox_clk_rate(cam, 6, 312, "CSI0_312MHz");
	if (ret)
		goto err_mclk0;
	ret = mbox_clks(cam, n1x_ccu_clks, ARRAY_SIZE(n1x_ccu_clks), true, "CCU_CLKS");
	if (ret)
		goto err_mclk0;

	/* 2. Unlock CSI0 PHY/MAC via SMC */
	arm_smccc_smc(0xC2000515, 2, 0, 0, 0, 0, 0, 0, &res);

	/* 3. Boot CCU0 firmware via ROT0 */
	ret = boot_ccu(cam);
	if (ret)
		goto err_ccu_clks;

	cam->hw_inited = true;
	return 0;

err_ccu_clks:
	mbox_clks(cam, n1x_ccu_clks, ARRAY_SIZE(n1x_ccu_clks), false, "CCU_CLKS OFF");
err_mclk0:
	mbox_clks(cam, n1x_mclk0_clk, ARRAY_SIZE(n1x_mclk0_clk), false, "MCLK0 OFF");
err_clv0:
	mbox_clks(cam, n1x_clv0_clks, ARRAY_SIZE(n1x_clv0_clks), false, "CLV0_CLKS OFF");
err_seninf:
	mbox_clks(cam, n1x_seninf_clks, ARRAY_SIZE(n1x_seninf_clks), false, "SENINF_CLKS OFF");
err_cisp:
	mbox_clks(cam, n1x_cisp_clks, ARRAY_SIZE(n1x_cisp_clks), false, "CISP_CLKS OFF");
err_pd5:
	mbox_pd(cam, 5, false);
err_pd2:
	mbox_pd(cam, 2, false);
err_pd0:
	mbox_pd(cam, 0, false);
	return ret;
}

static void n1x_hw_power_off(struct n1x_cam_dev *cam)
{
	if (!cam->hw_inited)
		return;

	if (cam->mac_csi)
		writel(0x00000000U, cam->mac_csi + 0x20);
	if (cam->dphy)
		writel(0x00000000U, cam->dphy + 0x00);
	if (cam->mac_top)
		writel(0x00000000U, cam->mac_top + 0x40);
	if (cam->ccu && cam->ccu_booted)
		writel(0x00000000U, cam->ccu + CCU_CTL_OFF + 0x20);
	wmb();

	mbox_clks(cam, n1x_ccu_clks, ARRAY_SIZE(n1x_ccu_clks), false, "CCU_CLKS OFF");
	mbox_clks(cam, n1x_mclk0_clk, ARRAY_SIZE(n1x_mclk0_clk), false, "MCLK0 OFF");
	mbox_clks(cam, n1x_clv0_clks, ARRAY_SIZE(n1x_clv0_clks), false, "CLV0_CLKS OFF");
	mbox_clks(cam, n1x_seninf_clks, ARRAY_SIZE(n1x_seninf_clks), false, "SENINF_CLKS OFF");
	mbox_clks(cam, n1x_cisp_clks, ARRAY_SIZE(n1x_cisp_clks), false, "CISP_CLKS OFF");

	mbox_pd(cam, 5, false);
	mbox_pd(cam, 2, false);
	mbox_pd(cam, 0, false);

	cam->ccu_booted = false;
	cam->hw_inited = false;
}

static int n1x_hw_isp_power_on(struct n1x_cam_dev *cam)
{
	int ret;

	if (cam->hw_isp_powered)
		return 0;
	ret = mbox_pd(cam, 3, true); /* CAM_SUBA */
	if (ret)
		return ret;
	mbox_clks(cam, n1x_csuba_clks, ARRAY_SIZE(n1x_csuba_clks), true, "CSUBA");
	mbox_clks(cam, n1x_clra_clks, ARRAY_SIZE(n1x_clra_clks), true, "CLRA");
	mbox_clks(cam, n1x_clya_clks, ARRAY_SIZE(n1x_clya_clks), true, "CLYA");
	mbox_clks(cam, n1x_clsa_clks, ARRAY_SIZE(n1x_clsa_clks), true, "CLSA");
	cam->hw_isp_powered = true;
	return 0;
}

static void n1x_hw_isp_power_off(struct n1x_cam_dev *cam)
{
	if (!cam->hw_isp_powered)
		return;
	mbox_clks(cam, n1x_clsa_clks, ARRAY_SIZE(n1x_clsa_clks), false, "CLSA OFF");
	mbox_clks(cam, n1x_clya_clks, ARRAY_SIZE(n1x_clya_clks), false, "CLYA OFF");
	mbox_clks(cam, n1x_clra_clks, ARRAY_SIZE(n1x_clra_clks), false, "CLRA OFF");
	mbox_clks(cam, n1x_csuba_clks, ARRAY_SIZE(n1x_csuba_clks), false, "CSUBA OFF");
	mbox_pd(cam, 3, false); /* CAM_SUBA */
	cam->hw_isp_powered = false;
}

static irqreturn_t n1x_raw_a_isr(int irq, void *data);
#define N1X_DGN_BASE_G      0x10000U /* Verified 1.0x linear full-scale unit into 10-bit GGM_R1 */
#define N1X_GGM_BASE_KNEE   256U     /* Full 256-entry 10-bit GGM_R1 curve */

static s32 n1x_log2_u32_q8(u32 v)
{
	static const u16 frac_lut[17] = {
		0, 22, 44, 64, 82, 100, 118, 134,
		150, 165, 179, 193, 207, 220, 232, 244, 256
	};
	int msb;
	u32 norm, idx, rem, frac;

	if (v <= 1U)
		return 0;
	msb = fls(v) - 1;
	norm = (msb >= 8) ? (v >> (msb - 8)) : (v << (8 - msb));
	idx = (norm - 256U) >> 4;
	rem = (norm - 256U) & 0xfU;
	frac = frac_lut[idx] + (((frac_lut[idx + 1U] - frac_lut[idx]) * rem + 8U) >> 4);
	return (msb << 8) + (s32)frac;
}

static void n1x_awb_rgb_to_xryr(u32 r, u32 g, u32 b, s32 *xr_out, s32 *yr_out)
{
	/*
	 * OV08X40 AWB (2D chromaticity locus)
	 * rotated 2D log2 chromaticity space (cos=4093/4096, sin=151/4096):
	 * X = 256 * log2(B / R) (CCT axis: warm negative, cool positive)
	 * Y = 256 * log2(R * B / G^2) (green-magenta tint axis: green negative)
	 */
	s32 lr = n1x_log2_u32_q8(max_t(u32, r, 1U));
	s32 lg = n1x_log2_u32_q8(max_t(u32, g, 1U));
	s32 lb = n1x_log2_u32_q8(max_t(u32, b, 1U));
	s32 x = lb - lr;
	s32 y = lr + lb - 2 * lg;

	*xr_out = (x * 4093 - y * 151) >> 12;
	*yr_out = (x * 151 + y * 4093) >> 12;
}

static u32 n1x_wb_to_cct_blend(u32 wb_r_q9, u32 wb_b_q9)
{
	/*
	 * Map WB gains onto OV08X40's exact table 5-illuminant CCT anchors
	 * (t in [0..400], 100 units per illuminant segment):
	 * 2300K (463,1701) -> Xr=-465 (t=0), 2850K (535,1495) -> -365 (t=100),
	 * 3750K (744,1162) -> -149 (t=200), 5100K (773,1165) -> -136 (t=300),
	 * 6500K (934, 846) -> +51 (t=400).
	 */
	static const s32 xr_knots[5] = { -465, -365, -149, -136, 51 };
	s32 lr = n1x_log2_u32_q8(max_t(u32, wb_r_q9, 128U));
	s32 lb = n1x_log2_u32_q8(max_t(u32, wb_b_q9, 128U));
	s32 x = lr - lb;          /* 256*log2(B_gray/R_gray) = 256*log2(wb_r/wb_b) */
	s32 y = 4608 - lr - lb;   /* 256*log2(512^2/(wb_r*wb_b)) */
	s32 xr = (x * 4093 - y * 151) >> 12;
	u32 seg;

	if (xr <= xr_knots[0])
		return 0U;
	if (xr >= xr_knots[4])
		return 400U;
	for (seg = 0U; seg < 4U; seg++) {
		if (xr <= xr_knots[seg + 1U])
			return seg * 100U +
			       (u32)(((xr - xr_knots[seg]) * 100) /
				     (xr_knots[seg + 1U] - xr_knots[seg]));
	}
	return 400U;
}

static void n1x_project_planckian_wb(u32 blk_r_q9, u32 blk_b_q9,
				     u32 *out_r_q9, u32 *out_b_q9)
{
	/*
	 * Extended OV08X40 Planckian locus (1900K candle/warm LED .. 7500K shade):
	 * maps any linear RAW neutral gain ratio (R/B in Q8) onto the closest
	 * illuminant point so AWB never locks out under 2200K lighting.
	 */
	static const u32 rb_knots[7] = {  47U,   70U,   92U,  164U,  224U,  283U,  353U };
	static const u32 r_tbl[7]    = { 380U,  463U,  535U,  744U,  773U,  934U, 1020U };
	static const u32 b_tbl[7]    = { 2080U, 1701U, 1495U, 1162U, 1165U,  836U,  740U };
	u32 ratio_q8 = (blk_r_q9 * 256U) / max_t(u32, blk_b_q9, 256U);
	u32 seg;

	if (ratio_q8 <= rb_knots[0]) {
		*out_r_q9 = r_tbl[0];
		*out_b_q9 = b_tbl[0];
		return;
	}
	if (ratio_q8 >= rb_knots[6]) {
		*out_r_q9 = r_tbl[6];
		*out_b_q9 = b_tbl[6];
		return;
	}
	for (seg = 0; seg < 6U; seg++) {
		if (ratio_q8 <= rb_knots[seg + 1U]) {
			u32 span = rb_knots[seg + 1U] - rb_knots[seg];
			u32 frac = ratio_q8 - rb_knots[seg];

			*out_r_q9 = (u32)((s32)r_tbl[seg] +
					  (((s32)r_tbl[seg + 1U] - (s32)r_tbl[seg]) * (s32)frac) / (s32)span);
			*out_b_q9 = (u32)((s32)b_tbl[seg] +
					  (((s32)b_tbl[seg + 1U] - (s32)b_tbl[seg]) * (s32)frac) / (s32)span);
			return;
		}
	}
	*out_r_q9 = r_tbl[6];
	*out_b_q9 = b_tbl[6];
}

static void n1x_kelvin_to_wb(s32 kelvin, u32 *out_r_q9, u32 *out_b_q9)
{
	/*
	 * Interpolate OV08X40 Planckian (wb_r_q9, wb_b_q9) across
	 * 1900 K (warm candle/2200K LED) .. 6500 K (CT4 D65).
	 */
	static const s32 k_tbl[6] = { 1900, 2300, 2850, 3750, 5100, 6500 };
	static const u32 r_tbl[6] = {  380,  463,  535,  744,  773,  934 };
	static const u32 b_tbl[6] = { 2080, 1701, 1495, 1162, 1165,  836 };
	s32 k = clamp_t(s32, kelvin, k_tbl[0], k_tbl[5]);
	int seg;

	for (seg = 0; seg < 5; seg++) {
		if (k <= k_tbl[seg + 1]) {
			s32 span = k_tbl[seg + 1] - k_tbl[seg];
			s32 frac = k - k_tbl[seg];

			*out_r_q9 = (u32)((s32)r_tbl[seg] +
					  (((s32)r_tbl[seg + 1] - (s32)r_tbl[seg]) * frac) / span);
			*out_b_q9 = (u32)((s32)b_tbl[seg] +
					  (((s32)b_tbl[seg + 1] - (s32)b_tbl[seg]) * frac) / span);
			return;
		}
	}
	*out_r_q9 = r_tbl[5];
	*out_b_q9 = b_tbl[5];
}

static s32 n1x_cct_to_kelvin(u32 t_cct)
{
	static const s32 k_tbl[5] = { 2300, 2850, 3750, 5100, 6500 };
	u32 t = min_t(u32, t_cct, 400U);
	u32 seg = min_t(u32, t / 100U, 3U);
	s32 frac = (s32)(t - seg * 100U);
	s32 k = k_tbl[seg] + ((k_tbl[seg + 1U] - k_tbl[seg]) * frac) / 100;

	return clamp_t(s32, ((k + 25) / 50) * 50, 2300, 6500);
}

static int n1x_calc_noise_sigma(const struct n1x_cam_dev *cam)
{
	/*
	 * post-sRGB 8-bit shot+read noise standard deviation (2..26 LSBs),
	 * accounting for hardware LSC_R1 peripheral vignette gain amplification.
	 */
	u32 ag = max_t(u32, cam->cur_again, 0x0100U);
	u32 dg = max_t(u32, cam->cur_dgain, 256U);
	u32 lsc_q8 = 256U + ((u32)clamp_t(s32, cam->lsc_strength, 0, 100) * 200U) / 100U;
	u32 eff_x = max_t(u32, 1U, (((ag * dg) >> 16) *
				    ((cam->raw_w >= 3840U) ? 2U : 1U) * lsc_q8) >> 8);

	return clamp_t(int, 2 + (int)((int_sqrt(eff_x * 64U) * 4UL) / 8UL), 2, 26);
}

static u32 n1x_calc_dm_key(const struct n1x_cam_dev *cam)
{
	/*
	 * Continuous DM_R1 key: (lo << 16) | w_q8 across 8-ISO table
	 * (100, 200, 400, 800, 1600, 3200, 4800, 6400) so DM_R1 tracks every ISO step.
	 */
	u32 lo, hi, w_q8;

	n1x_iso_interp_pos(n1x_calc_true_iso(cam), &lo, &hi, &w_q8);
	return (lo << 16) | (w_q8 & 0xffffU);
}

static u32 n1x_calc_bpc_w_q8(const struct n1x_cam_dev *cam)
{
	/*
	 * OV08X40 BPC_R1 (table):
	 * - 4K profile : all 8 ISO anchors equal the ISO 800 table (w_q8 = 256).
	 * - FHD profile : continuous linear blend between ISO 400 and ISO 800.
	 */
	u32 prof = n1x_isp_profile(cam);
	u32 iso;

	if (prof != 0U)
		return 256U;
	iso = n1x_calc_true_iso(cam);
	if (iso <= 400U)
		return 0U;
	if (iso >= 800U)
		return 256U;
	return ((iso - 400U) * 256U + 200U) / 400U;
}

static inline u32 n1x_lerp_u32_q8(u32 a, u32 b, u32 w_q8)
{
	if (b >= a)
		return a + (((b - a) * w_q8 + 128U) >> 8);
	return a - (((a - b) * w_q8 + 128U) >> 8);
}

static void n1x_hw_isp_update_bpc(struct n1x_cam_dev *cam)
{
	/*
	 * Hardware BPC_R1 + BPC_CT (RAW_A + 0x2680..0x27b4, 78 words):
	 * BPC_R1 interpolation between OV08X40 BPC_R1 ISO 400
	 * and ISO 800 anchors + BPC_CT crosstalk parameters,
	 * eliminating hot/dead pixels and Gr/Gb green cross-talk at 0.00% CPU.
	 */
	static const u32 bpc_ov08x40_base[36] = {
		/* FHD ISO 100..400 baseline (4K uses w_q8=256): BPC_BPC_EN=1, BPC_CT_EN=0, BPC_PDC_EN=0 */
		0x80000000U, 0x00000fffU, 0x0000ffffU, 0x00860032U,
		0x03200204U, 0x20400860U, 0x00003200U, 0x00008600U,
		0x00020400U, 0x01b90069U, 0x1b900690U, 0x00006900U,
		0x0001b900U, 0x00383838U, 0x02d301a8U, 0x2d301a80U,
		0x0001a800U, 0x0002d300U, 0x00393939U, 0x00d70061U,
		0x06100192U, 0x19200d70U, 0x00006100U, 0x0000d700U,
		0x00019200U, 0x02bc00a0U, 0x2bc00a00U, 0x0000a000U,
		0x0002bc00U, 0x00373737U, 0x029b0a24U, 0x00050519U,
		0x00000049U, 0x0000c800U, 0x00100020U, 0x00000000U,
	};
	static const u32 bpc_ct_win[5] = {
		0x00800000U, 0x00000019U, 0x00000000U, 0x00000000U, 0x00000021U,
	};
	u32 regs[36];
	u32 w_q8 = n1x_calc_bpc_w_q8(cam);
	u32 t0, t1, t2, c0, c1, c2, p30, p33;
	u32 w = cam->raw_w;
	u32 h = cam->raw_h;
	u32 i;

	if (!cam->raw_a || !cam->hw_isp_powered)
		return;

	memcpy(regs, bpc_ov08x40_base, sizeof(regs));
	if (w_q8 > 0U) {
		/* Exact bitfield-preserving BPC_R1 interpolation (ISO 400 -> 800) */
		t0  = n1x_lerp_u32_q8(0x032U, 0x07dU, w_q8);
		t1  = n1x_lerp_u32_q8(0x086U, 0x0d1U, w_q8);
		t2  = n1x_lerp_u32_q8(0x204U, 0x24fU, w_q8);
		c0  = n1x_lerp_u32_q8(0x061U, 0x03cU, w_q8);
		c1  = n1x_lerp_u32_q8(0x0d7U, 0x0b2U, w_q8);
		c2  = n1x_lerp_u32_q8(0x192U, 0x16dU, w_q8);
		p30 = n1x_lerp_u32_q8(0x24U,  0x2cU,  w_q8);
		p33 = n1x_lerp_u32_q8(0x00U,  0x05U,  w_q8);

		regs[3]  = (t1 << 16) | t0;
		regs[4]  = (t0 << 20) | t2;
		regs[5]  = (t2 << 20) | (t1 << 4);
		regs[6]  = t0 << 8;
		regs[7]  = t1 << 8;
		regs[8]  = t2 << 8;
		regs[19] = (c1 << 16) | c0;
		regs[20] = (c0 << 20) | c2;
		regs[21] = (c2 << 20) | (c1 << 4);
		regs[22] = c0 << 8;
		regs[23] = c1 << 8;
		regs[24] = c2 << 8;
		regs[30] = 0x029b0a00U | p30;
		regs[33] = 0x0000c800U | p33;
	}

	cam->cur_bpc_w_q8 = w_q8;
	writel((readl(cam->raw_a + 0x0004) & ~0x00008000U) |
	       (cam->bpc_en ? 0x00008000U : 0x00000000U) | 0x00000001U,
	       cam->raw_a + 0x0004);
	writel(cam->bpc_en ? regs[0] : 0x00000000U,
	       cam->raw_a + 0x2680);
	for (i = 1U; i < 36U; i++)
		writel(regs[i], cam->raw_a + 0x2680 + i * 4U);
	for (i = 0U; i < 5U; i++)
		writel(bpc_ct_win[i], cam->raw_a + 0x2710 + i * 4U);
	for (i = 0U; i < 31U; i++)
		writel(0x00000000U, cam->raw_a + 0x2724 + i * 4U); /* PDC=0 + pad */
	writel(0x0000001fU, cam->raw_a + 0x27a0); /* BPC_TILE (+0x120) */
	writel(0x00000000U, cam->raw_a + 0x27a4);
	writel(((h - 1U) << 16) | (w - 1U), cam->raw_a + 0x27a8);
	writel(0x00000000U, cam->raw_a + 0x27ac);
	writel(0x00000000U, cam->raw_a + 0x27b0);
	writel(0x00000000U, cam->raw_a + 0x27b4);
	pr_debug("n1x_cam: BPC_R1 iso=%u w_q8=%u r3=0x%08x r19=0x%08x r30=0x%08x\n",
		 n1x_calc_true_iso(cam), w_q8, regs[3], regs[19], regs[30]);
}

static void n1x_calc_rnr_pos(const struct n1x_cam_dev *cam,
			     u32 *lo_out, u32 *hi_out, u32 *w_q8_out)
{
	/*
	 * Sensor gain anchors: 1024(1x), 2048(2x), 4096(4x), 8192(8x), 16384(16x).
	 * Exact RNR sensor-gain curve:
	 * uses pure AE sensor gain with ZERO WB-gain inflation.
	 */
	static const u32 rnr_anc[5] = { 1024U, 2048U, 4096U, 8192U, 16384U };
	u32 sg = (cam->cur_again ? cam->cur_again : 0x0100U) << 2; /* Q10 */
	u32 lo;

	if (sg <= rnr_anc[0]) {
		*lo_out = 0U;
		*hi_out = 0U;
		*w_q8_out = 0U;
		return;
	}
	if (sg >= rnr_anc[4]) {
		*lo_out = 4U;
		*hi_out = 4U;
		*w_q8_out = 0U;
		return;
	}
	for (lo = 0U; lo < 4U; lo++) {
		if (sg <= rnr_anc[lo + 1U]) {
			u32 span = rnr_anc[lo + 1U] - rnr_anc[lo];

			*lo_out = lo;
			*hi_out = lo + 1U;
			*w_q8_out = ((sg - rnr_anc[lo]) * 256U + (span >> 1)) / span;
			return;
		}
	}
	*lo_out = 4U;
	*hi_out = 4U;
	*w_q8_out = 0U;
}

static u32 n1x_calc_rnr_key(const struct n1x_cam_dev *cam)
{
	u32 lo, hi, w_q8;
	u32 snr_u = (u32)clamp_t(s32, READ_ONCE(cam->snr_level), 0, 10);
	u32 iso_eff = (n1x_calc_true_iso(cam) * (u32)n1x_snr_iso_q8[snr_u] + 128U) >> 8;
	u32 en = (snr_u > 0U && (iso_eff > 400U || READ_ONCE(cam->zoom_abs) > 100)) ?
		 BIT(24) : 0U;

	n1x_calc_rnr_pos(cam, &lo, &hi, &w_q8);
	return (snr_u << 25) | en | (lo << 16) | w_q8;
}

static void n1x_hw_isp_update_rnr(struct n1x_cam_dev *cam)
{
	/*
	 * Hardware RNR_R1 (RAW_A + 0x2800..0x29f8, MOD2_EN BIT(16)):
	 * ISP8 RNR_R1 + RNR_R1 +
	 * 12-bit Q2 IVST + RNR_R1 
	 * with continuous SensorGain interpolation across OV08X40 5-anchor VST/IVST
	 * curves and exact recomputed piecewise-linear forward/inverse slopes.
	 */
	static const u8 fwd_sh[16] = {
		12, 14, 15, 15, 16, 16, 17, 17,
		17, 17, 17, 17, 18, 18, 18, 18,
	};
	static const u32 str_c_q16[5] = {
		1707897U, /* 26.060440 * 65536 */
		1269542U, /* 19.371670 * 65536 */
		638281U,  /* 9.739394 * 65536 */
		407992U,  /* 6.225468 * 65536 */
		94147U,   /* 1.436564 * 65536 */
	};
	u32 lo, hi, w_q8;
	const struct n1x_rnr_tier *t0, *t1;
	u32 vst_hw[34], ivst_hw[34];
	u32 vst_std_i, std_s, s0_q16;
	u32 snr_u = (u32)clamp_t(s32, READ_ONCE(cam->snr_level), 0, 10);
	u32 iso_eff = (n1x_calc_true_iso(cam) * (u32)n1x_snr_iso_q8[snr_u] + 128U) >> 8;
	u32 i, k, mod2;
	u64 base_q16;

	if (!cam->raw_a || !cam->hw_isp_powered)
		return;

	n1x_calc_rnr_pos(cam, &lo, &hi, &w_q8);
	mod2 = readl(cam->raw_a + 0x0004);
	/*
	 * ISP8 operating thresholds :
	 * RNR_R1 (BWRNR_R1) is OFF when Spatial NR == 0, or when effective ISO <= 400 AND Zoom == 1x.
	 */
	if (snr_u == 0U || (iso_eff <= 400U && READ_ONCE(cam->zoom_abs) <= 100)) {
		cam->cur_rnr_key = (snr_u << 25) | (lo << 16) | w_q8;
		writel(mod2 & ~0x00010000U, cam->raw_a + 0x0004);
		return;
	}
	t0 = &n1x_rnr_ov08x40[lo];
	t1 = &n1x_rnr_ov08x40[hi];
	vst_std_i = (w_q8 == 0U) ? t0->vst_std :
		    n1x_lerp_u32_q8(t0->vst_std, t1->vst_std, w_q8);
	s0_q16 = (w_q8 == 0U) ? t0->s0_q16 :
		 n1x_lerp_u32_q8(t0->s0_q16, t1->s0_q16, w_q8);
	if (n1x_snr_str_q8[snr_u] != 256U)
		s0_q16 = (u32)(((u64)s0_q16 * n1x_snr_str_q8[snr_u] + 128ULL) >> 8);
	std_s = (vst_std_i + 32U) >> 6; /* 16-bit -> 10-bit RAW10 scale */

	cam->cur_rnr_key = (snr_u << 25) | BIT(24) | (lo << 16) | w_q8;

	/* Words 0..2: NR thresholds (0.626, 0.375, 0.265) * vst_std * s1 */
	writel(min_t(u32, 65535U, (u32)(((u64)std_s * 41025ULL * s0_q16) >> 32)) & 0x3fffffU,
	       cam->raw_a + 0x2800);
	writel(min_t(u32, 65535U, (u32)(((u64)std_s * 24576ULL * s0_q16) >> 32)) & 0x3fffffU,
	       cam->raw_a + 0x2804);
	writel(min_t(u32, 65535U, (u32)(((u64)std_s * 17367ULL * s0_q16) >> 32)) & 0x3fffffU,
	       cam->raw_a + 0x2808);

	/* Words 3..36: 17 (x, y) forward VST points (10-bit RAW10, 0..1023) */
	for (i = 0U; i < 34U; i++) {
		u32 raw_v = (w_q8 == 0U) ? t0->vst[i] :
			    n1x_lerp_u32_q8(t0->vst[i], t1->vst[i], w_q8);
		u32 v = (raw_v + 32U) >> 6;

		vst_hw[i] = v; /* preserve unclamped 1024 at 65535 for exact slope */
		writel(min_t(u32, v, 1023U) & 0xfffffU, cam->raw_a + 0x280c + i * 4U);
	}
	/* Words 37..70: 17 (x, y) inverse VST points (18-bit >> 6 -> 12-bit Q2 0..4095,
	 * matching ISP8 12-bit Q2 IVST) */
	for (i = 0U; i < 34U; i++) {
		u32 raw_v = (w_q8 == 0U) ? t0->ivst[i] :
			    n1x_lerp_u32_q8(t0->ivst[i], t1->ivst[i], w_q8);
		u32 v = (raw_v + 32U) >> 6;

		ivst_hw[i] = v;
		writel(min_t(u32, v, 4095U) & 0x3fffffU, cam->raw_a + 0x2894 + i * 4U);
	}
	/* Words 71..102: 16 (fwd_slp 18b, inv_slp 20b) piecewise-exact slopes */
	for (k = 0U; k < 16U; k++) {
		u32 f_slp, i_slp;

		if (w_q8 == 0U) {
			f_slp = t0->slp[k * 2U];
			i_slp = t0->slp[k * 2U + 1U];
		} else {
			u32 dx = (vst_hw[2U * k + 2U] > vst_hw[2U * k]) ?
				 (vst_hw[2U * k + 2U] - vst_hw[2U * k]) : 1U;
			u32 dy = (vst_hw[2U * k + 3U] > vst_hw[2U * k + 1U]) ?
				 (vst_hw[2U * k + 3U] - vst_hw[2U * k + 1U]) : 0U;
			u32 idx = (ivst_hw[2U * k + 2U] > ivst_hw[2U * k]) ?
				  (ivst_hw[2U * k + 2U] - ivst_hw[2U * k]) : 1U;
			u32 idy = (ivst_hw[2U * k + 3U] > ivst_hw[2U * k + 1U]) ?
				  (ivst_hw[2U * k + 3U] - ivst_hw[2U * k + 1U]) : 0U;

			f_slp = min_t(u32, 0x3ffffU,
				      (u32)((((u64)dy << fwd_sh[k]) + (dx >> 1)) / dx));
			i_slp = min_t(u32, 0xfffffU,
				      (u32)((((u64)idy << 19) + (idx >> 1)) / idx));
		}
		writel(f_slp & 0x3ffffU, cam->raw_a + 0x291c + (k * 2U) * 4U);
		writel(i_slp & 0xfffffU, cam->raw_a + 0x291c + (k * 2U + 1U) * 4U);
	}
	/* Words 103..107: 5-band NR strength thresholds (26-bit masked) */
	base_q16 = ((u64)(std_s << 6) * (u64)s0_q16) >> 16;
	for (i = 0U; i < 5U; i++) {
		u64 v = (base_q16 * (u64)str_c_q16[i]) >> 16;
		if (v > 16777215ULL)
			v = 16777215ULL;
		writel((u32)v & 0x03ffffffU, cam->raw_a + 0x299c + i * 4U);
	}

	/* Words 108..121: RNR_R1 fixed control words */
	writel(0x04c00000U, cam->raw_a + 0x29b0);
	writel(0x00000000U, cam->raw_a + 0x29b4);
	writel(0x00000000U, cam->raw_a + 0x29b8);
	writel(0x00000000U, cam->raw_a + 0x29bc);
	writel(0x00000000U, cam->raw_a + 0x29c0);
	writel(0x00000000U, cam->raw_a + 0x29c4);
	writel(0x1f402010U, cam->raw_a + 0x29c8);
	writel(0x000003ffU, cam->raw_a + 0x29cc);
	writel(0x00002010U, cam->raw_a + 0x29d0);
	writel(0x80400000U, cam->raw_a + 0x29d4);
	writel(0x00000000U, cam->raw_a + 0x29d8);
	writel(0x00000000U, cam->raw_a + 0x29dc);
	writel(0x00000000U, cam->raw_a + 0x29e0);
	writel(0x00000000U, cam->raw_a + 0x29e4);

	/* Words 122..126: exact RNR_R1 (+0x1e8=0x0a VST_MODE=1, +0x1ec=0xf, +0x1f0=size) */
	writel(0x0000000aU, cam->raw_a + 0x29e8);
	writel(0x0000000fU, cam->raw_a + 0x29ec);
	writel((cam->raw_h << 16) | cam->raw_w, cam->raw_a + 0x29f0);
	writel(0x00000000U, cam->raw_a + 0x29f4);
	writel(0x00000000U, cam->raw_a + 0x29f8);

	writel(mod2 | 0x00010000U, cam->raw_a + 0x0004);
	pr_debug("n1x_cam: RNR_R1 anc=%u->%u w_q8=%u std=%u s0=%u\n",
		 lo, hi, w_q8, vst_std_i, s0_q16);
}

static void n1x_hw_isp_update_hlr(struct n1x_cam_dev *cam)
{
	/*
	 * Hardware HLR_R1 (RAW_A + 0x3280..0x3318, MOD3_EN BIT(5)):
	 * ISP8 3A HLR_R1 
	 * with OV08X40 highlight recovery parameters +
	 * table (HLR_DITH_GAIN = 8).
	 */
	u32 mod3, i;

	if (!cam->raw_a || !cam->hw_isp_powered)
		return;

	mod3 = readl(cam->raw_a + 0x0008);

	/* HLR_EST_Y0..Y3: Y = [0, 1024, 2304, 3136, 3600, 3844, 3969, 4096] */
	writel(0x04000000U, cam->raw_a + 0x3280);
	writel(0x0c400900U, cam->raw_a + 0x3284);
	writel(0x0f040e10U, cam->raw_a + 0x3288);
	writel(0x10000f81U, cam->raw_a + 0x328c);
	/* HLR_EST_X0..X3: X = [0, 2048, 3072, 3584, 3840, 3968, 4032, 4096] */
	writel(0x08000000U, cam->raw_a + 0x3290);
	writel(0x0e000c00U, cam->raw_a + 0x3294);
	writel(0x0f800f00U, cam->raw_a + 0x3298);
	writel(0x10000fc0U, cam->raw_a + 0x329c);
	/* HLR_EST_S0..S2: S = [32, 80, 104, 116, 122, 125, 127] */
	writel(0x06814020U, cam->raw_a + 0x32a0);
	writel(0x07d1e874U, cam->raw_a + 0x32a4);
	writel(0x0000007fU, cam->raw_a + 0x32a8);
	/* HLR_LMG, HLR_LMG_MAX, HLR_PRT, HLR_CLP, HLR_EFCT, HLR_EST_DYN */
	writel(0x04034012U, cam->raw_a + 0x32ac); /* lmg_ratio=18, thd=3328, slp=256 */
	writel(0x00000000U, cam->raw_a + 0x32b0); /* HLR_LMG_MAX */
	writel(0x01100400U, cam->raw_a + 0x32b4); /* prt_thd=1024, prt_slp=256, prt_en=1 */
	writel(0x0000ffffU, cam->raw_a + 0x32b8); /* HLR_CLP = 16-bit full-scale */
	writel(0x4000ffffU, cam->raw_a + 0x32bc); /* HLR_EFCT: efct_on=1 (bit30), 16-bit */
	writel(0x00041010U, cam->raw_a + 0x32c0); /* est_dyn: r=16, g=16, b=4 */
	/* HLR_CTL = 0xf, HLR_CTL2 = 0xffffffff */
	writel(0x0000000fU, cam->raw_a + 0x32c4);
	writel(0xffffffffU, cam->raw_a + 0x32c8);
	/* HLR_ETF_EG_* + HLR_DM_* + HLR_CONF_LK (0x32cc..0x3310 = 18 words = 0 for SDR) */
	for (i = 0U; i < 18U; i++)
		writel(0x00000000U, cam->raw_a + 0x32cc + i * 4U);
	/* HLR_DITH (+0x94 = 0x3314), HLR_ADBS (+0x98 = 0x3318: 0 when SDR HLR_ETF_EG/DM=0) */
	writel(0x00000008U, cam->raw_a + 0x3314); /* table = 8 */
	writel(0x00000000U, cam->raw_a + 0x3318);

	writel(mod3 | 0x00000020U, cam->raw_a + 0x0008);
}

static u32 n1x_ltm_calc_blk_div(u32 img_dim, u32 blk_dim, u32 *out_shift)
{
	/* Exact LTM_R1 */
	u32 shift = 4U;
	u32 tmp = (img_dim + 256U) >> 9;
	u32 num;

	while (tmp) {
		tmp >>= 1;
		shift++;
	}
	if (shift > 15U)
		shift = 15U;
	*out_shift = shift;
	num = (1U << (shift + 9U)) + ((blk_dim + 1U) >> 1);
	return (num / max_t(u32, blk_dim, 1U)) & 0x1ffU;
}

static void n1x_hw_isp_write_ltmtc(struct n1x_cam_dev *cam,
				   const u16 curve_12x9[108][33])
{
	u32 b, k;

	if (!cam->raw_a || !cam->raw_dma_io || !cam->hw_isp_powered)
		return;

	for (b = 0U; b < 108U; b++) {
		const u16 *c = curve_12x9 ? curve_12x9[b] : n1x_ltm_sdr_id;

		for (k = 0U; k < 16U; k++) {
			u32 lo = c[2U * k] & 0xfffU;
			u32 hi = c[2U * k + 1U] & 0xfffU;

			writel(lo | (hi << 16),
			       cam->raw_dma_io + 0x4000U + (b * 16U + k) * 4U);
		}
		writel(c[32] & 0xfffU, cam->raw_dma_io + 0x5b00U + b * 4U);
		writel(c[32] & 0xfffU, cam->raw_dma_io + 0x5cb0U + b * 4U);
	}
	writel(0x00000001U, cam->raw_a + 0x60cc); /* LTM_SRAM_PINGPONG = 1 */
}

static void n1x_hw_isp_update_ltm(struct n1x_cam_dev *cam,
				  const u16 curve_12x9[108][33],
				  u32 clip_th)
{
	/*
	 * Hardware LTM_R1 (RAW_A + 0x6000..0x6138, MOD6_EN RAW_A + 0x0014 BIT(0))
	 * + LTMTC_R1 SRAM (RAW_A + 0x14000 = RAW_A_DMA + 0x4000, 1944 u32 words):
	 * Exact LTM_R1 + ISP8
	 * LTM_R1 + LTMTC_R1 .
	 */
	static const u32 ltm_x_q16[33] = {
		    0,    32,   147,   359,   676,  1104,  1648,  2314,
		 3104,  4022,  5072,  6255,  7574,  9033, 10632, 12375,
		14263, 16298, 18482, 20817, 23303, 25944, 28740, 31692,
		34803, 38073, 41504, 45097, 48854, 52775, 56861, 61115,
		65536
	};
	u32 w = cam->raw_w;
	u32 h = cam->raw_h;
	u32 blk_x = 12U, blk_y = 9U;
	u32 blk_w, blk_h, divx, divy, divx_sh, divy_sh;
	u32 tx_num, ty_num, tx_cnt, ty_cnt;
	u32 c_shift, c_base, c_tmp, wgt_bsh, c_bits;
	u32 cvnode[33];
	u32 mod6, k;

	if (!cam->raw_a || !cam->raw_dma_io || !cam->hw_isp_powered)
		return;

	mod6 = readl(cam->raw_a + 0x0014);
	if (!ltm_en) {
		writel(mod6 & ~0x00000001U, cam->raw_a + 0x0014);
		return;
	}

	clip_th = clamp_t(u32, clip_th, 1024U, 65535U);
	blk_w = (w + blk_x - 1U) / blk_x;
	blk_h = (h + blk_y - 1U) / blk_y;
	divx = n1x_ltm_calc_blk_div(w, blk_w, &divx_sh);
	divy = n1x_ltm_calc_blk_div(h, blk_h, &divy_sh);
	tx_num = (w - 1U) / blk_w;
	ty_num = (h - 1U) / blk_h;
	tx_cnt = (w - 1U) - tx_num * blk_w;
	ty_cnt = (h - 1U) - ty_num * blk_h;

	/* LTM_MAX_DIV: exact LTM_R1 */
	c_tmp = (clip_th + 512U) >> 10;
	if (c_tmp) {
		c_shift = 5U;
		while (c_tmp) {
			c_tmp >>= 1;
			c_shift++;
		}
	} else {
		c_shift = 0U;
	}
	c_base = ((1U << (c_shift + 10U)) + (clip_th >> 1)) / clip_th;
	if (c_base > 1023U)
		c_base = 1023U;

	/* LTM_WGT_BSH & LTM_CVNODE[0..32]: exact 33-node LUT */
	c_bits = 1U;
	while (c_bits < 24U && clip_th >= (1U << c_bits))
		c_bits++;
	wgt_bsh = (c_bits > 12U) ? (c_bits - 12U) : 0U;
	for (k = 0U; k < 33U; k++) {
		u32 v = (u32)(((u64)ltm_x_q16[k] * clip_th +
			       (1ULL << (15U + wgt_bsh))) >> (16U + wgt_bsh));
		cvnode[k] = min_t(u32, v, 4095U);
	}

	/* Write LTM_R1 registers using exact LTM_R1 register map */
	writel(0x00000001U, cam->raw_a + 0x6000); /* LTM_CTRL: LTM_GAMMA_EN=1 */
	writel((blk_y << 8) | blk_x, cam->raw_a + 0x6004); /* LTM_BLK_NUM = 0x090c */
	writel((blk_h << 16) | blk_w, cam->raw_a + 0x6008); /* LTM_BLK_SZ */
	writel((divx_sh << 16) | divx, cam->raw_a + 0x600c); /* LTM_BLK_DIVX */
	writel((divy_sh << 16) | divy, cam->raw_a + 0x6010); /* LTM_BLK_DIVY */
	writel((c_shift << 16) | c_base, cam->raw_a + 0x6014); /* LTM_MAX_DIV */

	writel(((ty_num & 0x1fU) << 24) | ((tx_num & 0x1fU) << 8),
	       cam->raw_a + 0x601c); /* LTM_TILE_NUM */
	writel(tx_cnt << 16, cam->raw_a + 0x6020); /* LTM_TILE_CNTX */
	writel(ty_cnt << 16, cam->raw_a + 0x6024); /* LTM_TILE_CNTY */

	writel(0x00000001U, cam->raw_a + 0x602c); /* LTM_SRAM_CFG */

	writel((h << 16) | w, cam->raw_a + 0x604c); /* LTM_TILE_SIZE */
	writel(0x0000000fU, cam->raw_a + 0x6050); /* LTM_TILE_EDGE */
	writel(0x00000044U, cam->raw_a + 0x6054); /* LTM_TILE_CROP */
	writel(0x00000000U, cam->raw_a + 0x6058);
	writel(0x00000000U, cam->raw_a + 0x605c);

	writel(0x00000000U, cam->raw_a + 0x6074);
	writel(0x00000000U, cam->raw_a + 0x6078);
	writel((wgt_bsh << 24) | (clip_th & 0xffffffU), cam->raw_a + 0x607c); /* LTM_CLIP */
	writel(0x200f2850U, cam->raw_a + 0x6080); /* LTM_CFG (ISP8 3A default) */
	for (k = 0U; k < 16U; k++)
		writel(cvnode[2U * k] | (cvnode[2U * k + 1U] << 16),
		       cam->raw_a + 0x6084 + k * 4U);
	writel(cvnode[32], cam->raw_a + 0x60c4); /* LTM_CVNODE_GRP16 */
	writel(0x00000010U, cam->raw_a + 0x60c8); /* LTM_OUT_STR = 16 (1.0x) */

	writel(0x00000000U, cam->raw_a + 0x60d0); /* LTM_DBG_LUMA_EN = 0 */

	writel((w - 1U) << 16, cam->raw_a + 0x60f4); /* LTM_ACT_WIN_X */
	writel((h - 1U) << 16, cam->raw_a + 0x60f8); /* LTM_ACT_WIN_Y */
	for (k = 0U; k < 11U; k++)
		writel(0x00000000U, cam->raw_a + 0x60fc + k * 4U);
	writel((w - 1U) << 16, cam->raw_a + 0x6128);
	writel((h - 1U) << 16, cam->raw_a + 0x612c);

	writel(0x00000000U, cam->raw_a + 0x6138);

	/* Write LTMTC_R1 SRAM & latch ping-pong */
	n1x_hw_isp_write_ltmtc(cam, curve_12x9);

	if (READ_ONCE(cam->hw_ltm_en))
		writel(mod6 | 0x00000001U, cam->raw_a + 0x0014); /* MOD6_EN BIT(0) = LTM_R1 */
	else
		writel(mod6 & ~0x00000001U, cam->raw_a + 0x0014);
}

static void n1x_hw_isp_init_wdma_fifo(void __iomem *ch_base);

static void n1x_hw_isp_init_ltms(struct n1x_cam_dev *cam)
{
	/*
	 * Hardware QBIN_R4 (0x5600) -> QBIN_R5 (0x5640) -> LTMS_R1 (0x5000..0x5590)
	 * -> LTMSGO_R1 (RAW_A_DMA + 0x16e0) & LTMSBO_R1 (RAW_A_DMA + 0x1690):
	 * Exact LTMS_R1
	 * + LTMS_R1 register map.
	 */
	u32 w = cam->raw_w;
	u32 h = cam->raw_h;
	u32 qbin4_ratio, qbin5_ratio = 0U, bin_shift;
	u32 src_w, src_h, out_w, out_h;
	u32 blk_x = 10U, blk_y = 8U;
	u32 blk_w, blk_h, blk_area, blk_hist_area;
	u32 last_blk_w, last_blk_h;
	u32 r_hist_area, b_hist_area, rb_hist_area;
	u32 r_area, b_area, rb_area;
	u32 h_step, v_step, v_ofs_int, v_ofs_sub;
	u32 c_shift, c_base, c_tmp, clip_th;
	u32 blkhst_mb, int1, int2;
	u32 bo_xsize, k;
	s64 v_ofs_q20;
	u32 mod5, dma2;

	if (!cam->raw_a || !cam->raw_dma_io || !cam->hw_isp_powered || !cam->ltms_avail)
		return;

	mod5 = readl(cam->raw_a + 0x0010);
	dma2 = readl(cam->raw_a + 0x0028);
	if (!ltm_en) {
		writel(mod5 & ~0x00000007U, cam->raw_a + 0x0010);
		writel(dma2 & ~0x00018000U, cam->raw_a + 0x0028);
		return;
	}

	/* Horizontal bin in QBIN_R4 so src_w <= 1023 (1920->960, 3840->960) */
	if (w > 2046U)
		qbin4_ratio = 2U;
	else if (w > 1023U)
		qbin4_ratio = 1U;
	else
		qbin4_ratio = 0U;
	bin_shift = qbin4_ratio + qbin5_ratio;
	src_w = w >> qbin4_ratio;
	src_h = h;
	out_w = (bin_shift == 0U) ? (src_w >> 1) : src_w;
	out_h = (bin_shift == 0U) ? (src_h >> 1) : (src_h >> bin_shift);

	/* blk_num table */
	if (out_w >= 392U) {
		blk_x = 10U; blk_y = 8U;
	} else if (out_w >= 254U) {
		blk_x = 7U; blk_y = 5U;
	} else if (out_w >= 134U) {
		blk_x = 4U; blk_y = 3U;
	} else {
		blk_x = 2U; blk_y = 2U;
	}
	cam->ltms_blk_x = blk_x;
	cam->ltms_blk_y = blk_y;

	blk_w = (out_w + blk_x - 1U) / blk_x;
	blk_h = (out_h + blk_y - 1U) / blk_y;
	blk_area = blk_w * blk_h;
	blk_hist_area = (16U * blk_area + 4U) >> 3;
	last_blk_w = blk_w - (blk_x * blk_w - out_w);
	last_blk_h = blk_h - (blk_y * blk_h - out_h);

	r_hist_area  = (u32)(((u64)blk_hist_area * last_blk_w + (blk_w >> 1)) / blk_w);
	b_hist_area  = (u32)(((u64)blk_hist_area * last_blk_h + (blk_h >> 1)) / blk_h);
	rb_hist_area = (u32)(((u64)blk_hist_area * last_blk_w * last_blk_h + (blk_area >> 1)) / blk_area);
	r_area       = (u32)(((u64)blk_area * last_blk_w + (blk_w >> 1)) / blk_w);
	b_area       = (u32)(((u64)blk_area * last_blk_h + (blk_h >> 1)) / blk_h);
	rb_area      = (u32)(((u64)blk_area * last_blk_w * last_blk_h + (blk_area >> 1)) / blk_area);

	/* DRZS1N step & centered offset inside LTMS_R1 */
	h_step = (u32)((((u64)out_w << 20) + (src_w >> 1)) / src_w);
	v_step = (u32)((((u64)out_h << 20) + (src_h >> 1)) / src_h);
	v_ofs_q20 = (((s64)(src_h - 1U) * v_step) - ((s64)(out_h - 1U) << 20)) / 2;
	if (v_ofs_q20 < 0)
		v_ofs_q20 = 0;
	v_ofs_int = (u32)(v_ofs_q20 >> 20);
	v_ofs_sub = (u32)(v_ofs_q20 & 0xfffffLL);

	/* LTMS_MAX_DIV from SDR clip_th = 4095 */
	clip_th = 4095U;
	c_tmp = (clip_th + 512U) >> 10;
	if (c_tmp) {
		c_shift = 5U;
		while (c_tmp) {
			c_tmp >>= 1;
			c_shift++;
		}
	} else {
		c_shift = 0U;
	}
	c_base = ((1U << (c_shift + 10U)) + (clip_th >> 1)) / clip_th;
	if (c_base > 1023U)
		c_base = 1023U;

	/* ISP8 3A SDR histogram bin thresholds */
	blkhst_mb = 4095U;
	int1 = max_t(u32, (blkhst_mb + 16U) >> 5, 1U);
	int2 = max_t(u32, (0x4000fU - blkhst_mb) >> 5, 1U);

	/* 1. QBIN_R4 (RAW_A + 0x5600) & QBIN_R5 (RAW_A + 0x5640) */
	writel(0x000000f0U | (qbin4_ratio & 3U), cam->raw_a + 0x5600);
	writel(0x00000001U,                      cam->raw_a + 0x5604);
	writel((w - 1U) << 16,                   cam->raw_a + 0x5608);
	writel((h - 1U) << 16,                   cam->raw_a + 0x560c);
	writel(0x00000000U,                      cam->raw_a + 0x5610);
	writel(0x00000000U,                      cam->raw_a + 0x5614);

	writel(0x000000f0U | (qbin5_ratio & 3U), cam->raw_a + 0x5640);
	writel(0x00000001U,                      cam->raw_a + 0x5644);
	writel((src_w - 1U) << 16,               cam->raw_a + 0x5648);
	writel((src_h - 1U) << 16,               cam->raw_a + 0x564c);
	writel(0x00000000U,                      cam->raw_a + 0x5650);
	writel(0x00000000U,                      cam->raw_a + 0x5654);

	/* 2. LTMS_R1 (RAW_A + 0x5000..0x5590) via exact 12-range regmap */
	/* Range 0: st[0x00..0x0c] -> +0x5000..+0x500c */
	writel(bin_shift & 3U,                               cam->raw_a + 0x5000); /* LTMS_CTRL */
	writel((blk_x & 0x1fU) | ((blk_y & 0x1fU) << 8),     cam->raw_a + 0x5004); /* LTMS_BLK_NUM */
	writel((blk_w & 0xffffU) | ((blk_h & 0xffffU) << 16), cam->raw_a + 0x5008); /* LTMS_BLK_SZ */
	writel(blk_area & 0xfffffU,                          cam->raw_a + 0x500c); /* LTMS_BLK_AREA */

	/* Range 1: st[0x10] -> +0x5014 */
	writel(blk_hist_area & 0xffffffU,                    cam->raw_a + 0x5014); /* LTMS_DETAIL */

	/* Range 2: st[0x14..0x1c] -> +0x5020..+0x5028 */
	writel(0x000003ffU,                                  cam->raw_a + 0x5020); /* LTMS_HIST */
	writel((c_shift << 16) | c_base,                     cam->raw_a + 0x5024); /* LTMS_MAX_DIV */
	writel(0x00000000U,                                  cam->raw_a + 0x5028); /* LTMS_HIST_MODE */

	/* Range 3: st[0x20..0x3c] -> +0x507c..+0x5098 */
	writel((src_w & 0xffffU) | (src_h << 16),            cam->raw_a + 0x507c); /* LTMS_IN_SIZE */
	writel((out_w & 0xffffU) | (out_h << 16),            cam->raw_a + 0x5080); /* LTMS_OUT_SIZE */
	writel((out_w - 1U) << 16,                           cam->raw_a + 0x5084); /* LTMS_ACT_WINDOW_X */
	writel((out_h - 1U) << 16,                           cam->raw_a + 0x5088); /* LTMS_ACT_WINDOW_Y */
	writel(((blk_x * 28U) & 0xffffU) | (blk_y << 16),    cam->raw_a + 0x508c); /* LTMS_OUT_DATA_NUM */
	writel(0x00000082U,                                  cam->raw_a + 0x5090); /* LTMS_SRAM_CFG */
	writel(0x00000000U,                                  cam->raw_a + 0x5094);
	writel(0x00000000U,                                  cam->raw_a + 0x5098);

	/* Range 4: st[0x40..0x50] -> +0x50b8..+0x50c8 */
	writel(0x00000000U,                                  cam->raw_a + 0x50b8);
	writel(0x00000000U,                                  cam->raw_a + 0x50bc);
	writel(r_hist_area & 0xffffffU,                      cam->raw_a + 0x50c0);
	writel(b_hist_area & 0xffffffU,                      cam->raw_a + 0x50c4);
	writel(rb_hist_area & 0xffffffU,                     cam->raw_a + 0x50c8);

	/* Range 5: st[0x54..0x5c] -> +0x50d4..+0x50dc */
	writel(r_area & 0xfffffU,                            cam->raw_a + 0x50d4);
	writel(b_area & 0xfffffU,                            cam->raw_a + 0x50d8);
	writel(rb_area & 0xfffffU,                           cam->raw_a + 0x50dc);

	/* Range 6: st[0x60..0xc0] -> +0x50e4..+0x5144 */
	writel(0x00000000U,                                  cam->raw_a + 0x50e4); /* BLKHIST_LB = 0 */
	writel(blkhst_mb,                                    cam->raw_a + 0x50e8); /* BLKHIST_MB */
	writel(0x0003ffffU,                                  cam->raw_a + 0x50ec); /* BLKHIST_UB = 262143 */
	writel((int1 & 0xffffU) | (int2 << 16),              cam->raw_a + 0x50f0); /* BLKHIST_INT */
	writel(0x00ff000aU,                                  cam->raw_a + 0x50f4); /* CLP_HLTHD=10 | STARTBIN=255 */
	writel(4095U,                                        cam->raw_a + 0x50f8); /* CLP_LB */
	writel(65535U,                                       cam->raw_a + 0x50fc); /* CLP_HB */
	writel(0x00000000U,                                  cam->raw_a + 0x5100); /* CT_CTRL */
	writel(257U,                                         cam->raw_a + 0x5104); /* GLBHIST_INT = 257 */
	writel((out_w - 1U) << 16,                           cam->raw_a + 0x5108); /* GLBHIST_WINX */
	writel((out_h - 1U) << 16,                           cam->raw_a + 0x510c); /* GLBHIST_WINY */
	writel(0x00000003U,                                  cam->raw_a + 0x5110); /* DRZS1N_CTRL */
	writel((src_w << 16) | src_h,                        cam->raw_a + 0x5114); /* DRZS1N_IN_IMG */
	writel((out_w << 16) | out_h,                        cam->raw_a + 0x5118); /* DRZS1N_OUT_IMG */
	writel(0x00000000U,                                  cam->raw_a + 0x511c); /* DRZS1N_HORI_INT_OFST */
	writel(0x00000000U,                                  cam->raw_a + 0x5120); /* DRZS1N_HORI_SUB_OFST */
	writel(v_ofs_int & 0x1ffffU,                         cam->raw_a + 0x5124); /* DRZS1N_VERT_INT_OFST */
	writel(v_ofs_sub & 0xfffffU,                         cam->raw_a + 0x5128); /* DRZS1N_VERT_SUB_OFST */
	writel(h_step & 0x1fffffU,                           cam->raw_a + 0x512c); /* DRZS1N_HORI_STEP */
	writel(v_step & 0x1fffffU,                           cam->raw_a + 0x5130); /* DRZS1N_VERT_STEP */
	writel(0x00000003U,                                  cam->raw_a + 0x5134);
	writel(0x000000ffU,                                  cam->raw_a + 0x5138);
	writel((((blk_x - 1U) & 0x1fU) | (((blk_y - 1U) & 0x1fU) << 10)) << 5,
	       cam->raw_a + 0x513c); /* LTMS_TILE_NUM */
	writel(((out_w - 1U) % blk_w) << 16,                 cam->raw_a + 0x5140); /* LTMS_TILE_CNTX */
	writel(((out_h - 1U) % blk_h) << 16,                 cam->raw_a + 0x5144); /* LTMS_TILE_CNTY */

	/* Range 7 & 8: st[0xc4] -> +0x5178, st[0xc8] -> +0x5184 */
	writel(0x00000000U,                                  cam->raw_a + 0x5178);
	writel(0x00000000U,                                  cam->raw_a + 0x5184);

	/* Range 9: st[0xd0..0x430] -> +0x5200..+0x5560 (217-word LTMS gamma table) */
	for (k = 0U; k < 217U; k++)
		writel(n1x_ltms_gamma_tbl[k] & 0x3ffffU,     cam->raw_a + 0x5200 + k * 4U);

	/* Range 10: st[0x434..0x444] -> +0x5580..+0x5590 */
	writel(0x00000000U,                                  cam->raw_a + 0x5580);
	writel((src_w - 1U) << 16,                           cam->raw_a + 0x5584);
	writel((src_h - 1U) << 16,                           cam->raw_a + 0x5588);
	writel((src_w - 1U) << 16,                           cam->raw_a + 0x558c);
	writel((src_h - 1U) << 16,                           cam->raw_a + 0x5590);

	/* Range 11: st[0xcc] -> +0x518c = 1 (written last!) */
	writel(0x00000001U,                                  cam->raw_a + 0x518c);

	/* 3. Enable RAW_A_DMA QoS + program LTMSGO_R1 (+0x16e0) & LTMSBO_R1 (+0x1690) */
	memset(cam->ltmsgo_cpu, 0, LTMSGO_BUF_SIZE);
	memset(cam->ltmsbo_cpu, 0, LTMSBO_BUF_SIZE);
	writel(0x0000ffffU, cam->raw_dma_io + 0x0090);
	writel(0x0000ffffU, cam->raw_dma_io + 0x0094);

	/* LTMSGO_R1 (id=15, RAW_A_DMA + 0x16e0, FIFO=0xc0): 0x410 x 1 = 1040 bytes */
	writel(lower_32_bits(cam->ltmsgo_dma), cam->raw_dma_io + 0x16e0);
	writel(upper_32_bits(cam->ltmsgo_dma), cam->raw_dma_io + 0x16e4);
	writel(0x00000000U,                    cam->raw_dma_io + 0x16e8);
	writel(0x00000000U,                    cam->raw_dma_io + 0x16ec);
	writel(0x410U - 1U,                    cam->raw_dma_io + 0x16f0); /* XSIZE */
	writel(0U,                             cam->raw_dma_io + 0x16f4); /* YSIZE */
	writel(0x410U,                         cam->raw_dma_io + 0x16f8); /* STRIDE */
	writel(0x00000000U,                    cam->raw_dma_io + 0x16fc);
	n1x_hw_isp_init_wdma_fifo(cam->raw_dma_io + 0x16e0);
	writel(0x00000000U,                    cam->raw_dma_io + 0x1714);
	writel(0x00000000U,                    cam->raw_dma_io + 0x1718);
	writel(0x00000000U,                    cam->raw_dma_io + 0x171c);

	/* LTMSBO_R1 (id=16, RAW_A_DMA + 0x1690, FIFO=0xc0): (blk_x * 0xe0) x blk_y */
	bo_xsize = blk_x * 0xe0U;
	writel(lower_32_bits(cam->ltmsbo_dma), cam->raw_dma_io + 0x1690);
	writel(upper_32_bits(cam->ltmsbo_dma), cam->raw_dma_io + 0x1694);
	writel(0x00000000U,                    cam->raw_dma_io + 0x1698);
	writel(0x00000000U,                    cam->raw_dma_io + 0x169c);
	writel(bo_xsize - 1U,                  cam->raw_dma_io + 0x16a0); /* XSIZE */
	writel(blk_y - 1U,                     cam->raw_dma_io + 0x16a4); /* YSIZE */
	writel(bo_xsize,                       cam->raw_dma_io + 0x16a8); /* STRIDE */
	writel(0x00000000U,                    cam->raw_dma_io + 0x16ac);
	n1x_hw_isp_init_wdma_fifo(cam->raw_dma_io + 0x1690);
	writel(0x00000000U,                    cam->raw_dma_io + 0x16c4);
	writel(0x00000000U,                    cam->raw_dma_io + 0x16c8);
	writel(0x00000000U,                    cam->raw_dma_io + 0x16cc);

	/* 4. Enable MOD5_EN (LTMS_R1 | QBIN_R4 | QBIN_R5) & DMA2_EN (LTMSGO | LTMSBO) */
	writel(mod5 | 0x00000007U, cam->raw_a + 0x0010);
	writel(dma2 | 0x00018000U, cam->raw_a + 0x0028);
}

static void n1x_hw_isp_init_aa(struct n1x_cam_dev *cam)
{
	/*
	 * Hardware QBIN0 (0x5800) + QBIN8 (0x5c80) -> AA_R1 (0x5840..0x59e4)
	 * -> AAO_R1 (RAW_A_DMA + 0x14b0, DMA2_EN BIT(9)):
	 * Exact AA_R1 
	 * + 2-range AA_R1 regmap . Outputs 120x100x32B 12-bit linear RAW
	 * R, G, B, and Y (AE_YCOEF=0x295) per frame after LSC_R1 and before WB_R1.
	 */
	u32 w = cam->raw_w;
	u32 h = cam->raw_h;
	u32 qbin_ratio = 0U; /* 1-pix/clk matching SEPO+ bus */
	u32 src_w = w >> qbin_ratio;
	u32 src_h = h;
	u32 blk_x = 120U, blk_y = 100U;
	u32 win_w, win_h, bayer_quads, pix_cnt_inv, ae_cnt_inv, ae_sat_cnt;
	u32 aao_xsize, off;
	u32 mod5, dma2;

	if (!cam->raw_a || !cam->raw_dma_io || !cam->hw_isp_powered || !cam->aa_avail)
		return;

	win_w = max_t(u32, (src_w / blk_x) & ~1U, 2U);
	win_h = max_t(u32, (src_h / blk_y) & ~1U, 2U);
	cam->aa_blk_x = blk_x;
	cam->aa_blk_y = blk_y;

	bayer_quads = max_t(u32, (win_w * win_h) >> 2, 1U);
	pix_cnt_inv = (1U << 24) / bayer_quads;
	ae_cnt_inv  = 0x00ffffffU; /* 24-bit AE_HDR_INV_RTO (1.0x max) */
	ae_sat_cnt  = 40920U;      /* (hdr_ratio(1000) * 4092) / 100 */

	/* 1. QBIN0 (RAW_A + 0x5800) & QBIN8 (RAW_A + 0x5c80) */
	writel(0x000000d0U | (qbin_ratio & 3U), cam->raw_a + 0x5800);
	writel(0x00000001U,                     cam->raw_a + 0x5804);
	writel((w - 1U) << 16,                  cam->raw_a + 0x5808);
	writel((h - 1U) << 16,                  cam->raw_a + 0x580c);
	writel(0x00000000U,                     cam->raw_a + 0x5810);
	writel(0x00000000U,                     cam->raw_a + 0x5814);

	writel(0x00000010U | (qbin_ratio & 3U), cam->raw_a + 0x5c80);
	writel(0x00000001U,                     cam->raw_a + 0x5c84);
	writel((w - 1U) << 16,                  cam->raw_a + 0x5c88);
	writel((h - 1U) << 16,                  cam->raw_a + 0x5c8c);
	writel(0x00000000U,                     cam->raw_a + 0x5c90);
	writel(0x00000000U,                     cam->raw_a + 0x5c94);

	/* 2. Zero AA_R1 ranges [0x5840..0x5998] and [0x59dc..0x59e4] */
	for (off = 0x5840U; off <= 0x5998U; off += 4U)
		writel(0x00000000U, cam->raw_a + off);
	writel(0x00000000U, cam->raw_a + 0x59dcU);
	writel(0x00000000U, cam->raw_a + 0x59e0U);
	writel(0x00000000U, cam->raw_a + 0x59e4U);

	/* Range 0: AA_R1 + 0x000..0x158 (RAW_A + 0x5840..0x5998) — exact AA_R1 */
	writel(0x00000001U,                               cam->raw_a + 0x5840); /* AWB_STAT_EN = 1 */
	writel(0x00000001U,                               cam->raw_a + 0x5844); /* AA_EN = 1 */
	writel(0x00000000U,                               cam->raw_a + 0x5848); /* AWB_WIN_ORG = (0,0) */
	writel((win_w & 0x3fffU) | (win_h << 16),         cam->raw_a + 0x584c); /* AWB_WIN_SIZE */
	writel((win_w & 0x3fffU) | (win_h << 16),         cam->raw_a + 0x5850); /* AWB_WIN_PIT */
	writel((blk_x & 0xffU) | ((blk_y & 0xffU) << 16), cam->raw_a + 0x5854); /* AWB_WIN_NUM */
	writel(0x02000200U,                               cam->raw_a + 0x5858); /* AWB_GAIN1_0 (1.0x G, R) */
	writel(0x00000200U,                               cam->raw_a + 0x585c); /* AWB_GAIN1_1 (1.0x B) */
	writel(0x00000fffU,                               cam->raw_a + 0x5860); /* AWB_VALID_DATA_WIDTH */
	writel(0x0000ffffU,                               cam->raw_a + 0x5864); /* AWB/AE max clip (16-bit) */
	writel(0x00000fffU,                               cam->raw_a + 0x5868); /* AWB_LMT1_R */
	writel(0x00000fffU,                               cam->raw_a + 0x586c); /* AWB_LMT1_G */
	writel(0x00000fffU,                               cam->raw_a + 0x5870); /* AWB_LMT1_B */
	writel(pix_cnt_inv,                               cam->raw_a + 0x5874); /* AWB_PIXEL_CNT0 (R: 1/quad) */
	writel(pix_cnt_inv >> 1,                          cam->raw_a + 0x5878); /* AWB_PIXEL_CNT1 (G: 2/quad) */
	writel(pix_cnt_inv,                               cam->raw_a + 0x587c); /* AWB_PIXEL_CNT2 (B: 1/quad) */
	writel(0x00000000U,                               cam->raw_a + 0x5880); /* AWB_STAT_MODE (linear) */
	writel(0x00000000U,                               cam->raw_a + 0x5884); /* AWB_HDR_SUPPORT_EN = 0 */
	writel(0x02000200U,                               cam->raw_a + 0x5888); /* AWB_POSTGAIN_0 */
	writel(0x00000200U,                               cam->raw_a + 0x588c); /* AWB_POSTGAIN_1 */
	writel(0x02000200U,                               cam->raw_a + 0x5890); /* AWB_POSTGAIN2_H_0 */
	writel(0x00000200U,                               cam->raw_a + 0x5894); /* AWB_POSTGAIN2_H_1 */
	writel(0x02000200U,                               cam->raw_a + 0x5898); /* AWB_POSTGAIN2_M_0 */
	writel(0x00000200U,                               cam->raw_a + 0x589c); /* AWB_POSTGAIN2_M_1 */
	writel(0x02000200U,                               cam->raw_a + 0x58a0); /* AWB_POSTGAIN2_L_0 */
	writel(0x00000200U,                               cam->raw_a + 0x58a4); /* AWB_POSTGAIN2_L_1 */
	writel(0x00000100U,                               cam->raw_a + 0x58a8); /* AWB_ROT (C=256, S=0) */
	/* AWB/AE 3x3 RC_CNV identity matrix (Q9: diag=0x200, ACC=9) — ISP8 */
	writel(0x00000200U,                               cam->raw_a + 0x58ac);
	writel(0x00000000U,                               cam->raw_a + 0x58b0);
	writel(0x00000200U,                               cam->raw_a + 0x58b4);
	writel(0x00000000U,                               cam->raw_a + 0x58b8);
	writel(0x00090200U,                               cam->raw_a + 0x58bc);
	writel(0x02000200U,                               cam->raw_a + 0x58d0); /* AE_GAIN2_0 */
	writel(0x00000200U,                               cam->raw_a + 0x58d4); /* AE_GAIN2_1 */
	writel(0x02000200U,                               cam->raw_a + 0x58d8); /* AE_GAIN3_0 */
	writel(0x00000200U,                               cam->raw_a + 0x58dc); /* AE_GAIN3_1 */
	writel(0x0fff0fffU,                               cam->raw_a + 0x58e0); /* AE_LMT2 */
	writel(0x00000fffU,                               cam->raw_a + 0x58e4);
	writel(0x0fff0fffU,                               cam->raw_a + 0x58e8);
	writel(0x00000fffU,                               cam->raw_a + 0x58ec);
	writel(0x00000200U,                               cam->raw_a + 0x58f0); /* AE_RC_CNV identity Q9 */
	writel(0x00000000U,                               cam->raw_a + 0x58f4);
	writel(0x00000200U,                               cam->raw_a + 0x58f8);
	writel(0x00000000U,                               cam->raw_a + 0x58fc);
	writel(0x00090200U,                               cam->raw_a + 0x5900);
	writel(ae_sat_cnt,                                cam->raw_a + 0x5904); /* AE_OVER_EXPO_THR */
	writel(0x00000000U,                               cam->raw_a + 0x5908); /* AE_PIX_HST_CTL = 0 (use AAO 120x100) */
	writel(0x00000001U,                               cam->raw_a + 0x5968);
	writel(0x00000007U,                               cam->raw_a + 0x596c);
	writel(0x00000000U,                               cam->raw_a + 0x5970);
	writel(0x00000295U,                               cam->raw_a + 0x5974); /* AE_YCOEF (5R+9G+2B)/16 */
	writel((((src_w >> 2) - 1U) & 0xffffU) |
	       ((((src_h >> 1) - 1U) & 0xffffU) << 16),  cam->raw_a + 0x5978); /* AE_STAT_SIZE */
	writel(0x00000001U,                               cam->raw_a + 0x597c); /* AE_STAT_EN = 1 */
	writel(0x00000000U,                               cam->raw_a + 0x5980); /* 16-bit internal bus */
	writel(0x00000000U,                               cam->raw_a + 0x5984);
	writel(ae_cnt_inv,                                cam->raw_a + 0x5988); /* AE_HDR_INV_RTO */
	writel(0x013fffffU,                               cam->raw_a + 0x598c);
	writel(0x00000fffU,                               cam->raw_a + 0x5990);
	writel(0x00000000U,                               cam->raw_a + 0x5994);
	writel(0x00000001U,                               cam->raw_a + 0x5998);

	/* Range 1: AA_R1 + 0x19c..0x1a4 (RAW_A + 0x59dc..0x59e4) */
	writel(0x02000200U,                               cam->raw_a + 0x59dc);
	writel(0x00000200U,                               cam->raw_a + 0x59e0);
	writel(0x00000ffcU,                               cam->raw_a + 0x59e4);

	/* 3. AAO_R1 (id=12, RAW_A_DMA + 0x14b0) */
	memset(cam->aao_cpu, 0, AAO_BUF_SIZE);
	writel(0x0000ffffU, cam->raw_dma_io + 0x0090);
	writel(0x0000ffffU, cam->raw_dma_io + 0x0094);

	aao_xsize = blk_x * 32U;
	writel(lower_32_bits(cam->aao_dma),  cam->raw_dma_io + 0x14b0);
	writel(upper_32_bits(cam->aao_dma),  cam->raw_dma_io + 0x14b4);
	writel(0x00000000U,                  cam->raw_dma_io + 0x14b8);
	writel(0x00000000U,                  cam->raw_dma_io + 0x14bc);
	writel(aao_xsize - 1U,               cam->raw_dma_io + 0x14c0); /* XSIZE */
	writel(blk_y - 1U,                   cam->raw_dma_io + 0x14c4); /* YSIZE */
	writel(aao_xsize,                    cam->raw_dma_io + 0x14c8); /* STRIDE */
	writel(0x00000000U,                  cam->raw_dma_io + 0x14cc);
	n1x_hw_isp_init_wdma_fifo(cam->raw_dma_io + 0x14b0);
	writel(0x00000000U,                  cam->raw_dma_io + 0x14dc); /* id=12 */
	writel(0x00000000U,                  cam->raw_dma_io + 0x14e4);
	writel(0x00000000U,                  cam->raw_dma_io + 0x14e8);
	writel(0x00000000U,                  cam->raw_dma_io + 0x14ec);

	/* 4. Enable MOD5_EN (QBIN0=BIT6 | AA_R1=BIT7 | QBIN8=BIT10 = 0x4c0) & DMA2_EN (AAO=BIT9) */
	mod5 = readl(cam->raw_a + 0x0010);
	dma2 = readl(cam->raw_a + 0x0028);
	writel(mod5 | 0x000004c0U, cam->raw_a + 0x0010);
	writel(dma2 | 0x00000200U, cam->raw_a + 0x0028);
}

static void n1x_hw_isp_init_flk(struct n1x_cam_dev *cam)
{
	/*
	 * Hardware QBIN2 (0x3680) -> FLK_R1 (0x36c0..0x36f0) -> FLKO_R1 (RAW_A_DMA + 0x1410):
	 * Exact FLK_R1 .
	 * Produces 6-column x (3*size_y) per-scanline row sums (48 B/row) for hardware
	 * 50 Hz (100 Hz banding) vs 60 Hz (120 Hz banding) rolling-shutter auto-detection.
	 */
	u32 w = cam->raw_w;
	u32 h = cam->raw_h;
	u32 size_x, size_y, flk_rows;
	u32 mod3, dma2;

	cam->flk_prev_valid = false;
	cam->flk_vote = 0;

	if (!cam->raw_a || !cam->raw_dma_io || !cam->hw_isp_powered || !cam->flk_avail)
		return;

	size_x = max_t(u32, (w / 6U) & ~1U, 2U);
	size_y = max_t(u32, (h / 3U) & ~1U, 2U);
	flk_rows = size_y * 3U;
	if (flk_rows * 48U > FLKO_BUF_SIZE)
		return;
	cam->flk_rows = flk_rows;

	/* 1. QBIN2 (RAW_A + 0x3680) */
	writel(0x000000d0U,    cam->raw_a + 0x3680);
	writel(0x00000001U,    cam->raw_a + 0x3684);
	writel((w - 1U) << 16, cam->raw_a + 0x3688);
	writel((h - 1U) << 16, cam->raw_a + 0x368c);
	writel(0x00000000U,    cam->raw_a + 0x3690);
	writel(0x00000000U,    cam->raw_a + 0x3694);

	/* 2. FLK_R1 (RAW_A + 0x36c0..0x36f0): 3 vertical x 6 horizontal bands */
	writel(0x00000004U,              cam->raw_a + 0x36c0); /* FLK_CON (input_bit_sel=4 -> 12-bit) */
	writel(0x00000000U,              cam->raw_a + 0x36c4); /* FLK_OFST = (0, 0) */
	writel((size_y << 16) | size_x,  cam->raw_a + 0x36c8); /* FLK_SIZE */
	writel(0x00000036U,              cam->raw_a + 0x36cc); /* FLK_NUM = 3x6 */
	writel(16U,                      cam->raw_a + 0x36d0); /* SGG_PGN */
	writel(20U,                      cam->raw_a + 0x36d4); /* SGG_GMR1 */
	writel(29U,                      cam->raw_a + 0x36d8); /* SGG_GMR2 */
	writel(42U,                      cam->raw_a + 0x36dc); /* SGG_GMR3 */
	writel(62U,                      cam->raw_a + 0x36e0); /* SGG_GMR4 */
	writel(88U,                      cam->raw_a + 0x36e4); /* SGG_GMR5 */
	writel(126U,                     cam->raw_a + 0x36e8); /* SGG_GMR6 */
	writel(180U,                     cam->raw_a + 0x36ec); /* SGG_GMR7 */
	writel((255U << 16) | 4095U,     cam->raw_a + 0x36f0); /* FLK_ZHDR (noise_thr, sat_thr) */

	/* 3. FLKO_R1 (id=2, RAW_A_DMA + 0x1410): 48 B/row x (3*size_y) rows */
	memset(cam->flko_cpu, 0, FLKO_BUF_SIZE);
	writel(lower_32_bits(cam->flko_dma), cam->raw_dma_io + 0x1410);
	writel(upper_32_bits(cam->flko_dma), cam->raw_dma_io + 0x1414);
	writel(0x00000000U,                  cam->raw_dma_io + 0x1418);
	writel(0x00000000U,                  cam->raw_dma_io + 0x141c);
	writel(48U - 1U,                     cam->raw_dma_io + 0x1420); /* XSIZE = 48 - 1 */
	writel(flk_rows - 1U,                cam->raw_dma_io + 0x1424); /* YSIZE = 3*size_y - 1 */
	writel(48U,                          cam->raw_dma_io + 0x1428); /* STRIDE = 48 */
	writel(0x00000000U,                  cam->raw_dma_io + 0x142c);
	n1x_hw_isp_init_wdma_fifo(cam->raw_dma_io + 0x1410);
	writel(0x00000000U,                  cam->raw_dma_io + 0x143c); /* id=2 */
	writel(0x00000000U,                  cam->raw_dma_io + 0x1444);
	writel(0x00000000U,                  cam->raw_dma_io + 0x1448);
	writel(0x00000000U,                  cam->raw_dma_io + 0x144c);

	/* 4. Enable MOD3_EN (QBIN2=BIT13 | FLK_R1=BIT14 = 0x6000) & DMA2_EN (FLKO=BIT7 = 0x80) */
	mod3 = readl(cam->raw_a + 0x0008);
	dma2 = readl(cam->raw_a + 0x0028);
	writel(mod3 | 0x00006000U, cam->raw_a + 0x0008);
	writel(dma2 | 0x00000080U, cam->raw_a + 0x0028);
}

static void n1x_hw_flk_process_stats(struct n1x_cam_dev *cam)
{
	/*
	 * Hardware FLKO_R1 50/60 Hz auto-flicker detector (matching hardware ISP8 3A):
	 * Projects the 6-column FLKO_R1 row sums to a 1D per-scanline profile, takes
	 * frame-to-frame temporal difference to reject static vertical scene structure,
	 * and evaluates matched 100 Hz (50 Hz mains) vs 120 Hz (60 Hz mains) integer DFT
	 * energy using OV08X40's exact rolling-shutter line rate.
	 */
	static const s16 sin64[64] = {
		   0,  100,  199,  297,  392,  483,  569,  650,
		 724,  792,  851,  903,  946,  980, 1004, 1019,
		1024, 1019, 1004,  980,  946,  903,  851,  792,
		 724,  650,  569,  483,  392,  297,  199,  100,
		   0, -100, -199, -297, -392, -483, -569, -650,
		-724, -792, -851, -903, -946, -980,-1004,-1019,
		-1024,-1019,-1004,-980, -946, -903, -851, -792,
		-724, -650, -569, -483, -392, -297, -199, -100,
	};
	const u32 *flko;
	u32 rows, step, n, r, c, lrate;
	u32 ph100 = 0U, ph120 = 0U, step100, step120;
	s64 re100 = 0, im100 = 0, re120 = 0, im120 = 0;
	u64 e100, e120, dc_sum = 0;
	size_t j;

	if (!cam->flk_avail || !cam->flk_rows ||
	    cam->power_line_freq != V4L2_CID_POWER_LINE_FREQUENCY_AUTO ||
	    cam->test_pattern != 0)
		return;

	if (!cam->dma_coherent) {
		for (j = 0; j < cam->flk_rows * 48U; j += 64)
			asm volatile("dc civac, %0" :: "r"((u8 *)cam->flko_cpu + j) : "memory");
		dsb(sy);
	} else {
		dma_rmb();
	}

	flko = cam->flko_cpu;
	rows = cam->flk_rows;
	step = (rows > 1200U) ? 2U : 1U;
	n = min_t(u32, rows / step, 1280U);
	lrate = max_t(u32, n1x_line_rate_hz(cam), 1000U);

	/* Phase increments in Q16 turns (65536 = 1 full cycle = 2*pi) */
	step100 = (u32)div_u64((u64)100U * 65536ULL * step, lrate);
	step120 = (u32)div_u64((u64)120U * 65536ULL * step, lrate);

	for (r = 0U; r < n; r++) {
		const u32 *rp = flko + (r * step) * 12U; /* 48 bytes = 12 u32s per row */
		u32 rsum = 0U;

		for (c = 0U; c < 6U; c++)
			rsum += rp[c * 2U] & 0x00ffffffU;
		dc_sum += rsum;

		if (cam->flk_prev_valid) {
			s32 d = (s32)rsum - (s32)cam->flk_prev_row[r];
			u32 i100 = (ph100 >> 10) & 63U;
			u32 i120 = (ph120 >> 10) & 63U;

			re100 += (s64)d * sin64[(i100 + 16U) & 63U];
			im100 += (s64)d * sin64[i100];
			re120 += (s64)d * sin64[(i120 + 16U) & 63U];
			im120 += (s64)d * sin64[i120];
		}
		cam->flk_prev_row[r] = rsum;
		ph100 += step100;
		ph120 += step120;
	}

	if (!cam->flk_prev_valid) {
		cam->flk_prev_valid = true;
		return;
	}

	/* Require meaningful scene brightness to avoid dark-noise false triggers */
	if (dc_sum < (u64)n * 256ULL)
		return;

	re100 >>= 10; im100 >>= 10;
	re120 >>= 10; im120 >>= 10;
	e100 = (u64)(re100 * re100 + im100 * im100);
	e120 = (u64)(re120 * re120 + im120 * im120);

	/* Require clear 2x energy dominance and non-trivial AC ripple before voting */
	if (e100 > e120 * 2ULL && e100 > (dc_sum >> 8)) {
		if (cam->flk_vote > -8)
			cam->flk_vote--;
		if (cam->flk_vote <= -6 && cam->flk_detected_hz != 50U) {
			cam->flk_detected_hz = 50U;
			cam->ae_locked = false;
		}
	} else if (e120 > e100 * 2ULL && e120 > (dc_sum >> 8)) {
		if (cam->flk_vote < 8)
			cam->flk_vote++;
		if (cam->flk_vote >= 6 && cam->flk_detected_hz != 60U) {
			cam->flk_detected_hz = 60U;
			cam->ae_locked = false;
		}
	}
}

static void n1x_hw_ltm_process_stats(struct n1x_cam_dev *cam)
{
	/*
	 * Hardware-driven 12x9 Local Tone Mapping matching hardware ISP8 3A
	 * + OV08X40 local tone curve:
	 * - LV-indexed max shadow boost from LTM curve via n1x_calc_scene_lv10
	 * - tone curve global strength cap LTM curve=768/1000 & blend weights [384,512,384]
	 * - Global + local dynamic range ratio from LTMSGO_R1 & LTMSBO_R1
	 * - Separable 3:4:3 Gaussian spatial smoothing across the 10x8 LTMS grid
	 * - Highlight-protected shadow-midtone arch with LTM curve roll-off
	 * - 3/4 temporal IIR smoothing + dirty-delta skip (0.0% pixel CPU)
	 */
	static const u16 lv_max_boost_pm[14] = {
		2000, 2000, 1800, 1500, 1500, 1500, 1500,
		1500, 1500, 1500, 1500, 1500, 1500, 1500
	};
	/*
	 * Smooth 33-node Q10 local shadow-lift arch (0..1024): peaks around
	 * k=8..10 and rolls off across highlights across highlight bins
	 * ([1024, 896, 768, 576, 384, 192, 64] -> 0 at k=32).
	 */
	static const u16 ltm_arch_q10[33] = {
		   0,  218,  416,  592,  744,  868,  958, 1010,
		1024, 1018,  992,  948,  892,  826,  754,  676,
		 596,  516,  438,  364,  296,  234,  180,  134,
		  96,   66,   44,   28,   16,    8,    4,    2,
		   0
	};
	const u32 *go;
	const u32 *bo;
	u32 bx_num, by_num, x, y, k, b;
	u64 g_total = 0, g_dark = 0, g_bright = 0;
	u16 raw_mean[8][10];
	u16 tmp_mean[8][10];
	u16 sm_mean[8][10];
	u8 raw_spread[8][10];
	u8 sm_spread[8][10];
	u32 max_boost_q8, dr_scale_q8;
	u32 min_blk = 4095U, max_blk = 0U, max_diff = 0U;
	size_t j;

	if (!cam->ltms_avail || !ltm_en || !cam->raw_a || !cam->raw_dma_io)
		return;

	bx_num = cam->ltms_blk_x;
	by_num = cam->ltms_blk_y;
	if (!bx_num || !by_num || bx_num > 10U || by_num > 8U)
		return;

	if (!cam->dma_coherent) {
		for (j = 0; j < LTMSGO_BUF_SIZE; j += 64)
			asm volatile("dc civac, %0" :: "r"((u8 *)cam->ltmsgo_cpu + j) : "memory");
		for (j = 0; j < LTMSBO_BUF_SIZE; j += 64)
			asm volatile("dc civac, %0" :: "r"((u8 *)cam->ltmsbo_cpu + j) : "memory");
		dsb(sy);
	} else {
		dma_rmb();
	}

	go = cam->ltmsgo_cpu;
	bo = cam->ltmsbo_cpu;

	for (k = 0U; k <= 16U; k++) {
		u32 c = go[k];

		g_total += c;
		if (k <= 3U)
			g_dark += c;
		else if (k >= 11U)
			g_bright += c;
	}

	if (cam->test_pattern != 0 || g_total < 1000ULL) {
		if (!cam->ltm_curve_valid) {
			for (b = 0U; b < 108U; b++)
				memcpy(cam->ltm_curve[b], n1x_ltm_sdr_id,
				       sizeof(n1x_ltm_sdr_id));
			cam->ltm_curve_valid = true;
		} else {
			bool changed = false;

			for (b = 0U; b < 108U; b++) {
				for (k = 0U; k < 33U; k++) {
					if (cam->ltm_curve[b][k] != n1x_ltm_sdr_id[k]) {
						cam->ltm_curve[b][k] = n1x_ltm_sdr_id[k];
						changed = true;
					}
				}
			}
			if (changed)
				cam->hw_ltm_dirty = true;
		}
		if (!cam->tncs_valid) {
			for (b = 0U; b < 108U; b++) {
				for (k = 0U; k < 33U; k++)
					cam->bce_curve[b][k] = (u16)min_t(u32, k * 32U, 1023U);
				for (k = 0U; k < 11U; k++) {
					u32 k0 = k * 3U;

					cam->bce_lut_cache[b * 11U + k] =
						(u32)cam->bce_curve[b][k0] |
						((u32)cam->bce_curve[b][k0 + 1U] << 10) |
						((u32)cam->bce_curve[b][k0 + 2U] << 20);
				}
			}
			cam->bce_curve_valid = true;
		}
		return;
	}

	/* 1. Extract per-block mean luminance (0..4095) and IQR spread (0..255) from LTMSBO_R1 33-bin Q14 hist */
	for (y = 0U; y < by_num; y++) {
		for (x = 0U; x < bx_num; x++) {
			const u32 *blk = bo + (y * bx_num + x) * 56U;
			u64 wsum = 0, csum = 0, acc = 0, p15, p85;
			u32 m, k15 = 0U, k85 = 32U;

			for (k = 0U; k < 33U; k++) {
				u32 c = blk[2U + k] & 0x3fffU;

				csum += c;
				wsum += (u64)c * (k * 128U);
			}
			m = csum ? min_t(u32, (u32)(wsum / csum), 4095U) : 2048U;
			raw_mean[y][x] = m;
			p15 = (csum * 15ULL) / 100ULL;
			p85 = (csum * 85ULL) / 100ULL;
			for (k = 0U; k < 33U; k++) {
				acc += blk[2U + k] & 0x3fffU;
				if (acc < p15)
					k15 = k;
				if (acc <= p85)
					k85 = k;
			}
			raw_spread[y][x] = (u8)min_t(u32, (k85 > k15 ? (k85 - k15) : 0U) * 8U, 255U);
			if (m < min_blk)
				min_blk = m;
			if (m > max_blk)
				max_blk = m;
		}
	}

	/*
	 * 2. Compute LV-indexed max shadow boost (LTM curve) and combined
	 * global + spatial dynamic-range scale (LTM curve): strong local
	 * shadow lift when both dark subjects and bright highlights coexist, gentle
	 * near-identity in flat/uniform scenes.
	 */
	{
		s32 lv10 = clamp_t(s32, n1x_calc_scene_lv10(cam), 0, 130);
		u32 lv_i = (u32)(lv10 / 10);
		u32 lv_f = (u32)(lv10 % 10);
		u32 lv_i1 = min_t(u32, lv_i + 1U, 13U);
		u32 boost_pm = ((u32)lv_max_boost_pm[lv_i] * (10U - lv_f) +
				(u32)lv_max_boost_pm[lv_i1] * lv_f + 5U) / 10U;
		u32 dark_pct = (u32)((g_dark * 100ULL) / g_total);
		u32 bright_pct = (u32)((g_bright * 100ULL) / g_total);
		u32 contrast_prod = min_t(u32, dark_pct * bright_pct, 900U);
		u32 blk_dr_pm = (max_blk * 1000U) / max_t(u32, min_blk, 128U);
		u32 dr_hist_q8 = 40U + (contrast_prod * 216U) / 900U;
		u32 dr_blk_q8 = (blk_dr_pm <= 1500U) ? 40U :
				clamp_t(u32, 40U + ((blk_dr_pm - 1500U) * 216U) / 3500U,
					40U, 256U);

		/* tone curve : LTM curve=768 global strength cap + [384,512,384] weights */
		max_boost_q8 = (((boost_pm - 1000U) * 256U) / 1000U * 768U + 500U) / 1000U;

		/* Scale by backlight_comp (0=subtle 40%, 1=normal 100%, 2=strong 135%) */
		if (cam->backlight_comp == 0)
			max_boost_q8 = (max_boost_q8 * 40U) / 100U;
		else if (cam->backlight_comp >= 2)
			max_boost_q8 = (max_boost_q8 * 135U) / 100U;

		dr_scale_q8 = (dr_hist_q8 * 2U + dr_blk_q8 + 1U) / 3U; /* 40..256 */
	}

	/*
	 * 3. Separable 3:4:3 Gaussian spatial smoothing across the 10x8 LTMS grid
	 * to prevent halos and tile seams.
	 */
	for (y = 0U; y < by_num; y++) {
		for (x = 0U; x < bx_num; x++) {
			u32 xl = (x > 0U) ? (x - 1U) : 0U;
			u32 xr = (x + 1U < bx_num) ? (x + 1U) : (bx_num - 1U);

			tmp_mean[y][x] = (3U * raw_mean[y][xl] +
					  4U * raw_mean[y][x] +
					  3U * raw_mean[y][xr] + 5U) / 10U;
		}
	}
	for (y = 0U; y < by_num; y++) {
		u32 yu = (y > 0U) ? (y - 1U) : 0U;
		u32 yd = (y + 1U < by_num) ? (y + 1U) : (by_num - 1U);

		for (x = 0U; x < bx_num; x++) {
			u32 xl = (x > 0U) ? (x - 1U) : 0U;
			u32 xr = (x + 1U < bx_num) ? (x + 1U) : (bx_num - 1U);

			sm_mean[y][x] = (3U * tmp_mean[yu][x] +
					 4U * tmp_mean[y][x] +
					 3U * tmp_mean[yd][x] + 5U) / 10U;
			sm_spread[y][x] = (u8)((raw_spread[yu][x] + raw_spread[yd][x] +
						raw_spread[y][xl] + raw_spread[y][xr] +
						4U * raw_spread[y][x] + 4U) >> 3);
		}
	}

	/* 4. Bilinearly resample 10x8 -> 12x9 & synthesize Pass-1 LTM + Pass-2 TNC_BCE 33-node curves */
	for (b = 0U; b < 108U; b++) {
		u32 ly = b / 12U;
		u32 lx = b % 12U;
		u32 gx_q8 = (lx * (bx_num - 1U) * 256U) / 11U;
		u32 gy_q8 = (ly * (by_num - 1U) * 256U) / 8U;
		u32 x0 = min_t(u32, gx_q8 >> 8, bx_num - 1U);
		u32 y0 = min_t(u32, gy_q8 >> 8, by_num - 1U);
		u32 x1 = min_t(u32, x0 + 1U, bx_num - 1U);
		u32 y1 = min_t(u32, y0 + 1U, by_num - 1U);
		u32 fx = gx_q8 & 0xffU;
		u32 fy = gy_q8 & 0xffU;
		u32 m0 = ((sm_mean[y0][x0] * (256U - fx)) + (sm_mean[y0][x1] * fx)) >> 8;
		u32 m1 = ((sm_mean[y1][x0] * (256U - fx)) + (sm_mean[y1][x1] * fx)) >> 8;
		u32 loc_mean = ((m0 * (256U - fy)) + (m1 * fy)) >> 8; /* 0..4095 */
		u32 sp0 = ((sm_spread[y0][x0] * (256U - fx)) + (sm_spread[y0][x1] * fx)) >> 8;
		u32 sp1 = ((sm_spread[y1][x0] * (256U - fx)) + (sm_spread[y1][x1] * fx)) >> 8;
		u32 loc_spread = ((sp0 * (256U - fy)) + (sp1 * fy)) >> 8; /* 0..255 */
		u32 dark_w_q8, blk_lift_q8;
		u32 bce_apl, bce_flat_w, bce_str;
		u16 prev_node = 0, bce_prev = 0;

		/* Dark blocks (< 1680/4095) receive shadow lift; bright blocks stay neutral */
		if (loc_mean < 1680U)
			dark_w_q8 = ((1680U - loc_mean) * 256U) / 1680U;
		else
			dark_w_q8 = 0U;

		blk_lift_q8 = (max_boost_q8 * dark_w_q8 * dr_scale_q8) >> 16;
		if (blk_lift_q8 > 320U)
			blk_lift_q8 = 320U;

		/*
		 * Pass-2 TNC_BCE (DIP_A TNC_D1 12x9 local contrast enhancement,
		 * matching hardware OV08X40 local contrast curve):
		 * - Flat-area protection (flat_w = 0 on uniform walls/ceilings -> zero noise boost)
		 * - Gentle S-curve anchored at local sRGB APL with highlight protection & dark lift
		 */
		bce_apl = clamp_t(u32, int_sqrt(loc_mean << 12) >> 2, 160U, 864U);
		if (loc_spread <= 24U)
			bce_flat_w = 0U;
		else if (loc_spread >= 80U)
			bce_flat_w = 256U;
		else
			bce_flat_w = ((loc_spread - 24U) * 256U) / 56U;
		if (cam->backlight_comp <= 0)
			bce_str = 0U;
		else if (cam->backlight_comp >= 2)
			bce_str = (240U * bce_flat_w) >> 8;
		else
			bce_str = (180U * bce_flat_w) >> 8;

		for (k = 0U; k < 33U; k++) {
			u32 base = n1x_ltm_sdr_id[k];
			u32 tgt, next_v;
			u32 bce_x = (k == 32U) ? 1023U : (k * 32U);
			s32 bce_tgt = (s32)bce_x;
			u32 bce_next;

			if (k == 0U) {
				tgt = 0U;
			} else if (k == 32U) {
				tgt = 4095U;
			} else {
				/* Smooth Q10 shadow-midtone lift with highlight knee protection */
				u32 delta = (blk_lift_q8 * (u32)ltm_arch_q10[k] * 170U) >> 18;

				tgt = min_t(u32, base + delta, 4095U);

				if (bce_str > 0U) {
					if (bce_x < bce_apl) {
						u32 t = (bce_x * 256U) / bce_apl;
						u32 arch = (t * (256U - t)) >> 6; /* 0..256 */
						s32 d = (s32)((bce_str * arch * 26U) >> 16);

						bce_tgt -= d;
					} else {
						u32 span = max_t(u32, 1023U - bce_apl, 1U);
						u32 t = ((bce_x - bce_apl) * 256U) / span;
						u32 arch = (t * (256U - t)) >> 6; /* 0..256 */
						s32 d = (s32)((bce_str * arch * 26U) >> 16);

						bce_tgt += d;
					}
					bce_tgt = clamp_t(s32, bce_tgt, 0, 1023);
				}
			}

			if (!cam->ltm_curve_valid) {
				next_v = tgt;
				max_diff = 4095U;
			} else {
				u32 cur = cam->ltm_curve[b][k];
				u32 d;

				/* Smooth per-frame LTM temporal IIR (FPS-normalized) */
				next_v = (cam->fps > 30U) ?
					 ((cur * 15U + tgt + 8U) >> 4) :
					 ((cur * 7U + tgt + 4U) >> 3);
				d = (next_v > cur) ? (next_v - cur) : (cur - next_v);
				if (d > max_diff)
					max_diff = d;
			}

			if (k > 0U && next_v < prev_node)
				next_v = prev_node;
			cam->ltm_curve[b][k] = (u16)next_v;
			prev_node = (u16)next_v;

			if (!cam->tncs_valid) {
				if (!cam->bce_curve_valid) {
					bce_next = (u32)bce_tgt;
				} else {
					u32 bcur = cam->bce_curve[b][k];

					bce_next = (cam->fps > 30U) ?
						   ((bcur * 15U + (u32)bce_tgt + 8U) >> 4) :
						   ((bcur * 7U + (u32)bce_tgt + 4U) >> 3);
				}
				if (k > 0U && bce_next < bce_prev)
					bce_next = bce_prev;
				cam->bce_curve[b][k] = (u16)bce_next;
				bce_prev = (u16)bce_next;
			}
		}
		cam->ltm_curve[b][0] = 0U;
		cam->ltm_curve[b][32] = 4095U;
		if (!cam->tncs_valid) {
			cam->bce_curve[b][0] = 0U;
			cam->bce_curve[b][32] = 1023U;
			for (k = 0U; k < 11U; k++) {
				u32 k0 = k * 3U;

				cam->bce_lut_cache[b * 11U + k] =
					(u32)cam->bce_curve[b][k0] |
					((u32)cam->bce_curve[b][k0 + 1U] << 10) |
					((u32)cam->bce_curve[b][k0 + 2U] << 20);
			}
		}
	}
	cam->ltm_curve_valid = true;
	if (!cam->tncs_valid)
		cam->bce_curve_valid = true;
	if (max_diff >= 1U)
		cam->hw_ltm_dirty = true;
}

/* Evaluate active 256-entry Pass-1 GGM_R1 LUT (12-bit linear 0..4095 -> 10-bit sRGB 0..1020)
 * Exact MTK ISP8 hardware 3-zone GGM_R1 / TNC_TGGM X-axis:
 * i = 0..127: lin = i * 8 (0..1016)
 * i = 128..191: lin = 1024 + (i-128)*16 (1024..2032)
 * i = 192..255: lin = 2048 + (i-192)*32 (2048..4064)
 */
static u32 n1x_ggm_eval_12to10(const struct n1x_cam_dev *cam, u32 lin12)
{
	u32 idx, num, den, y0, y1;

	if (lin12 >= 4064U)
		return cam->ggm_lut[255];
	if (lin12 < 1024U) {
		idx = lin12 >> 3;
		num = lin12 & 7U;
		den = 8U;
	} else if (lin12 < 2048U) {
		u32 off = lin12 - 1024U;

		idx = 128U + (off >> 4);
		num = off & 15U;
		den = 16U;
	} else {
		u32 off = lin12 - 2048U;

		idx = 192U + (off >> 5);
		num = off & 31U;
		den = 32U;
	}
	y0 = cam->ggm_lut[idx];
	y1 = (idx < 255U) ? cam->ggm_lut[idx + 1U] : cam->ggm_lut[255];
	return y0 + (((y1 - y0) * num + (den >> 1)) / den);
}

/* Evaluate active 256-entry IGGM LUT (10-bit sRGB 0..1023 -> 12-bit linear 0..4095)
 * Exact MTK ISP8 hardware 3-zone IGGM X-axis (ISP8 3A):
 * i = 0.. 63: y_in = i * 8 (0..504)
 * i = 64..127: y_in = 512 + (i-64)*4 (512..764)
 * i = 128..255: y_in = 768 + (i-128)*2 (768..1022)
 */
static u32 n1x_iggm_eval_10to12(const struct n1x_cam_dev *cam, u32 srgb10)
{
	u32 idx, num, den, v0, v1;

	if (srgb10 >= 1023U)
		return 4095U;
	if (srgb10 < 512U) {
		idx = srgb10 >> 3;
		num = srgb10 & 7U;
		den = 8U;
	} else if (srgb10 < 768U) {
		u32 off = srgb10 - 512U;

		idx = 64U + (off >> 2);
		num = off & 3U;
		den = 4U;
	} else {
		u32 off = srgb10 - 768U;

		idx = 128U + (off >> 1);
		num = off & 1U;
		den = 2U;
	}
	v0 = cam->iggm_lut[idx];
	v1 = (idx < 255U) ? cam->iggm_lut[idx + 1U] : 4095U;
	return v0 + (((v1 - v0) * num + (den >> 1)) / den);
}

/* Synthesize monotonic 64-entry TRAW TCY_T5 (0x0d3c0) ME_L0 contrast curve from TNCSHO */
static void n1x_traw_update_me_tcy(struct n1x_cam_dev *cam,
				   const u32 *ho_bins, u64 ho_sum)
{
	u64 b17[17];
	u64 cdf_sum = 0ULL, acc = 0ULL;
	u16 cdf17[17];
	u16 cur_y[65];
	u8 slp[18];
	u32 iso, max_delta;
	u32 i, k;

	if (!cam->tcy_t5_valid)
		n1x_traw_init_me_tcy(cam);
	if (ho_sum < 64ULL || READ_ONCE(cam->test_pattern) != 0)
		return;

	/* Collapse 128 perceptual sRGB bins -> 17 windows (4 + 15*8 + 4 = 128) */
	b17[0] = (u64)ho_bins[0] + ho_bins[1] + ho_bins[2] + ho_bins[3];
	for (i = 1U; i <= 15U; i++) {
		u32 base = 4U + (i - 1U) * 8U;

		b17[i] = (u64)ho_bins[base + 0U] + ho_bins[base + 1U] +
			 (u64)ho_bins[base + 2U] + ho_bins[base + 3U] +
			 (u64)ho_bins[base + 4U] + ho_bins[base + 5U] +
			 (u64)ho_bins[base + 6U] + ho_bins[base + 7U];
	}
	b17[16] = (u64)ho_bins[124] + ho_bins[125] + ho_bins[126] + ho_bins[127];

	/* Clipped-PDF 17-knot CDF (prevents huge uniform walls from crushing faces) */
	{
		u64 tail_th = ho_sum >> 14;
		u64 clip_mid = max_t(u64, ho_sum >> 2, 1ULL);
		u64 clip_end = max_t(u64, ho_sum >> 3, 1ULL);

		for (i = 0U; i < 17U; i++) {
			u64 lim = (i == 0U || i == 16U) ? clip_end : clip_mid;

			if (b17[i] < tail_th)
				b17[i] = 0ULL;
			else if (b17[i] > lim)
				b17[i] = lim;
			cdf_sum += b17[i];
		}
	}
	if (cdf_sum == 0ULL)
		return;

	cdf17[0] = 0U;
	for (i = 0U; i < 16U; i++) {
		acc += (i == 0U) ? b17[0] : ((b17[i] + b17[i + 1U]) >> 1);
		cdf17[i + 1U] = (u16)min_t(u64, div64_u64(acc * 1024ULL + (cdf_sum >> 1), cdf_sum), 1024ULL);
	}
	cdf17[16] = 1024U;

	iso = n1x_calc_true_iso(cam);
	max_delta = (iso >= 4800U) ? 200U : 160U; /* max fine-tune delta */

	cur_y[0] = 0U;
	cur_y[64] = 1024U;
	for (i = 1U; i < 64U; i++) {
		u32 seg = i >> 2;
		u32 sub = i & 3U;
		u32 id_y = i * 16U;
		u32 c0 = cdf17[seg];
		u32 c1 = cdf17[seg + 1U];
		u32 cdf_y = c0 + (((c1 - c0) * sub + 2U) >> 2);
		/* DC_GAIN=32, AC_GAIN=32 (50% contrast blend) clamped to +/- max_delta */
		u32 tgt_y = (id_y + cdf_y + 1U) >> 1;
		u32 lo_y = (id_y > max_delta) ? (id_y - max_delta) : 0U;
		u32 hi_y = min_t(u32, id_y + max_delta, 1024U);

		tgt_y = clamp_t(u32, tgt_y, lo_y, hi_y);
		/* 960/1024 IIR */
		cur_y[i] = (u16)(((u32)cam->tcy_t5_y[i] * 960U + tgt_y * 64U + 512U) >> 10);
	}

	/* Enforce strict monotonicity (TCY_T5) */
	for (i = 1U; i < 64U; i++) {
		if (cur_y[i] <= cur_y[i - 1U])
			cur_y[i] = cur_y[i - 1U] + 1U;
	}
	for (i = 63U; i >= 1U; i--) {
		if (cur_y[i] >= cur_y[i + 1U])
			cur_y[i] = cur_y[i + 1U] - 1U;
	}
	memcpy(cam->tcy_t5_y, cur_y, sizeof(cur_y));

	/* Pack exact 39 hardware registers for TRAW TCY_T5 (0x0d3c0..0x0d458) */
	for (i = 0U; i < 32U; i++)
		cam->tcy_t5_regs[i] = ((u32)cur_y[i * 2U + 2U] << 16) |
				      (u32)cur_y[i * 2U + 1U];
	cam->tcy_t5_regs[32] = 0x00001010U;
	for (k = 0U; k < 16U; k++) {
		u32 dy = (cur_y[(k + 1U) * 4U] > cur_y[k * 4U]) ?
			 (cur_y[(k + 1U) * 4U] - cur_y[k * 4U]) : 0U;

		slp[k] = (u8)min_t(u32, (dy + 1U) >> 1, 255U);
	}
	slp[16] = slp[15];
	slp[17] = slp[15];
	for (k = 0U; k < 4U; k++)
		cam->tcy_t5_regs[33U + k] = (u32)slp[k * 4U + 0U] |
					    ((u32)slp[k * 4U + 1U] << 8) |
					    ((u32)slp[k * 4U + 2U] << 16) |
					    ((u32)slp[k * 4U + 3U] << 24);
	cam->tcy_t5_regs[33] |= 1U; /* mt8991 IMGSYS */
	cam->tcy_t5_regs[37] = (u32)slp[16] | ((u32)slp[17] << 8);
	cam->tcy_t5_regs[38] = 0U;
}

/* Update DIP_A TNC_D1 global tone curve and 12x9x33 BCE LUT from TRAW TNCS_T1 stats */
static noinline void n1x_hw_tncs_process_stats(struct n1x_cam_dev *cam)
{
	/* LV-indexed global & local tone contrast tables (LV 0..18) */
	static const u8 kc_str_lv[19] = {
		40, 40, 40, 40, 40, 41, 41, 41, 41, 41,
		42, 42, 42, 42, 44, 44, 44, 40, 40
	};
	static const u16 bce_str_lv[19] = {
		300, 300, 300, 300, 300, 300, 300, 250, 250, 300,
		350, 500, 500, 500, 600, 600, 600, 600, 600
	};
	const u8 *ho_bytes;
	const u8 *bo_bytes;
	u32 *ho_bins = cam->tncs_ho_bins;
	u16 *kc_srgb = cam->tncs_kc_srgb;
	u64 ho_sum = 0, clip_sum = 0, acc = 0;
	u32 p10 = 16U, p50 = 64U, p95 = 112U;
	u32 gtm_str_q8 = 0U, bce_base_q8 = 0U;
	u32 bce_active = 0U;
	bool lin_mode = cam->iggm_valid;
	u32 k, b, x, y;

	if (!cam->tncs_valid || !cam->tncs_cpu)
		return;

	ho_bytes = cam->tncs_cpu + 0x50000U;
	bo_bytes = cam->tncs_cpu + 0x40000U;

	/* Strength from backlight_comp (0=off/identity, 1=normal, 2=strong) */
	if (cam->backlight_comp >= 1) {
		s32 lv10 = clamp_t(s32, n1x_calc_scene_lv10(cam), 0, 180);
		u32 lv_i = (u32)(lv10 / 10);
		u32 lv_f = (u32)(lv10 % 10);
		u32 lv_i1 = min_t(u32, lv_i + 1U, 18U);
		u32 kc_lv = ((u32)kc_str_lv[lv_i] * (10U - lv_f) +
			     (u32)kc_str_lv[lv_i1] * lv_f + 5U) / 10U;
		u32 bce_lv = ((u32)bce_str_lv[lv_i] * (10U - lv_f) +
			      (u32)bce_str_lv[lv_i1] * lv_f + 5U) / 10U;
		u32 base_gtm = (cam->backlight_comp >= 2) ? 64U : 36U;
		u32 base_bce = (cam->backlight_comp >= 2) ? 56U : 32U;

		gtm_str_q8  = min_t(u32, (base_gtm * kc_lv + 20U) / 40U, 96U);
		bce_base_q8 = min_t(u32, (base_bce * bce_lv + 150U) / 300U, 112U);
	}

	/* 1. Parse ISP8 TNCSHO (516B = 128 x 32-bit LE global luma histogram bins + 1 status u32).
	 * When IGGM_T1 is active, TNCSHO bins are 12-bit linear (0..4095); spread each linear bin
	 * proportionally across its exact covered [b0..b1] sRGB bin interval before PDF clipping
	 * so shadow bins (e.g. k=0 spanning 17 sRGB bins) are never collapsed and erased!
	 */
	memset(ho_bins, 0, sizeof(cam->tncs_ho_bins));
	{
		const u32 *ho_u32 = (const u32 *)ho_bytes;

		for (k = 0U; k < 128U; k++) {
			u32 v = le32_to_cpu(ho_u32[k]) & 0x00ffffffU;

			if (lin_mode && v > 0U) {
				u32 lo_s10 = n1x_ggm_eval_12to10(cam, k * 32U);
				u32 hi_s10 = n1x_ggm_eval_12to10(cam, min_t(u32, (k + 1U) * 32U - 1U, 4095U));
				u32 b0 = min_t(u32, lo_s10 >> 3, 127U);
				u32 b1 = min_t(u32, hi_s10 >> 3, 127U);
				u32 span = (b1 >= b0) ? (b1 - b0 + 1U) : 1U;
				u32 q = v / span;
				u32 rem = v % span;
				u32 j;

				for (j = b0; j <= b1; j++)
					ho_bins[j] += q + (((j - b0) < rem) ? 1U : 0U);
			} else {
				ho_bins[k] += v;
			}
			ho_sum += v;
		}
	}

	/* Update Pass-2 TRAW TCY_T5 dynamic ME_L0 contrast curve from unclipped sRGB histogram */
	if (READ_ONCE(tcy_t5_en))
		n1x_traw_update_me_tcy(cam, ho_bins, ho_sum);

	if (ho_sum >= 64ULL && gtm_str_q8 > 0U) {
		u64 t10 = (ho_sum * 10ULL) / 100ULL;
		u64 t50 = (ho_sum * 50ULL) / 100ULL;
		u64 t95 = (ho_sum * 95ULL) / 100ULL;
		u32 clip_lim = (u32)max_t(u64, (ho_sum * 22ULL) / 1000ULL, 1ULL);
		u32 dr_span, eff_str_q8, mid_k, id_mid, cdf_mid;
		u64 mid_acc = 0ULL;
		bool got_p10 = false, got_p50 = false;
		u16 prev_y = 0U;

		acc = 0ULL;
		for (k = 0U; k < 128U; k++) {
			acc += ho_bins[k];
			if (!got_p10 && acc >= t10) {
				p10 = k;
				got_p10 = true;
			}
			if (!got_p50 && acc >= t50) {
				p50 = k;
				got_p50 = true;
			}
			if (acc >= t95) {
				p95 = k;
				break;
			}
		}
		/* Scale GTM gently by scene dynamic range (flat scenes stay near identity) */
		dr_span = (p95 > p10) ? (p95 - p10) : 0U;
		if (dr_span <= 24U)
			eff_str_q8 = gtm_str_q8 >> 2;
		else if (dr_span >= 80U)
			eff_str_q8 = gtm_str_q8;
		else
			eff_str_q8 = (gtm_str_q8 * (64U + ((dr_span - 24U) * 192U) / 56U)) >> 8;

		/* Clipped-PDF CDF in perceptual sRGB domain, anchored at scene median p50
		 * (matching hardware ISP8 3A APL/mt_y preservation -> zero darkening
		 * and zero chroma wash-out while enhancing shadow & highlight contrast) */
		mid_k = clamp_t(u32, p50, 16U, 112U);
		id_mid = mid_k * 32U;
		for (k = 0U; k < 128U; k++) {
			if (ho_bins[k] > clip_lim)
				ho_bins[k] = clip_lim;
			if (k < mid_k)
				mid_acc += ho_bins[k];
			clip_sum += ho_bins[k];
		}
		if (clip_sum == 0ULL)
			clip_sum = 1ULL;
		cdf_mid = (u32)min_t(u64, (mid_acc * 4095ULL + (clip_sum >> 1)) / clip_sum, 4095ULL);

		acc = 0ULL;
		for (k = 0U; k <= 128U; k++) {
			u32 id_y = (k == 128U) ? 4095U : (k * 32U);
			u32 cdf_raw = (k == 128U) ? 4095U :
				      (u32)min_t(u64, (acc * 4095ULL + (clip_sum >> 1)) / clip_sum, 4095ULL);
			u32 cdf_y;
			u32 local_str = eff_str_q8;
			u32 tgt_y;

			if (cdf_mid > 0U && cdf_mid < 4095U) {
				if (k <= mid_k)
					cdf_y = (u32)div_u64((u64)cdf_raw * id_mid + (cdf_mid >> 1), cdf_mid);
				else
					cdf_y = id_mid + (u32)div_u64((u64)(cdf_raw - cdf_mid) * (4095U - id_mid) +
								      ((4095U - cdf_mid) >> 1),
								      4095U - cdf_mid);
			} else {
				cdf_y = cdf_raw;
			}

			/* Highlight knee protection above 80% so white walls stay crisp */
			if (k > 104U && k < 128U)
				local_str = (local_str * (128U - k)) / 24U;

			tgt_y = (id_y * (256U - local_str) + cdf_y * local_str + 128U) >> 8;
			if (tgt_y < (id_y * 246U) >> 8)
				tgt_y = (id_y * 246U) >> 8;
			if (k == 0U)
				tgt_y = 0U;
			else if (k == 128U)
				tgt_y = 4095U;
			kc_srgb[k] = (u16)min_t(u32, tgt_y, 4095U);
			if (k < 128U)
				acc += ho_bins[k];
		}
		/* Project perceptual curve into 12-bit linear TNC_KC space when TIGGM/TGGM active */
		for (k = 0U; k <= 128U; k++) {
			u32 tgt_y;
			u32 next_y;

			if (lin_mode && k > 0U && k < 128U) {
				u32 g10 = n1x_ggm_eval_12to10(cam, k * 32U);
				u32 gk = min_t(u32, g10 >> 3, 127U);
				u32 gf = g10 & 7U;
				u32 s12 = kc_srgb[gk] + (((s32)kc_srgb[gk + 1U] - (s32)kc_srgb[gk]) * (s32)gf + 4) / 8;

				tgt_y = n1x_iggm_eval_10to12(cam, min_t(u32, (s12 + 2U) >> 2, 1023U));
			} else {
				tgt_y = kc_srgb[k];
			}

			if (!cam->kc_curve_valid)
				next_y = tgt_y;
			else
				next_y = ((u32)cam->kc_curve[k] * 5U + tgt_y + 3U) / 6U;

			if (k > 0U && k < 128U) {
				if (next_y < prev_y)
					next_y = prev_y;
				if (!lin_mode) {
					u32 lo = prev_y + 20U;
					u32 hi = min_t(u32, prev_y + 56U, 4095U);
					if (next_y < lo)
						next_y = lo;
					else if (next_y > hi)
						next_y = hi;
				}
			}
			cam->kc_curve[k] = (u16)min_t(u32, next_y, 4095U);
			prev_y = cam->kc_curve[k];
		}
		cam->kc_curve[0] = 0U;
		cam->kc_curve[128] = 4095U;
	} else {
		for (k = 0U; k <= 128U; k++)
			cam->kc_curve[k] = (u16)((k == 128U) ? 4095U : (k * 32U));
	}

	/* Pack 129-point 12-bit KC curve: (Y[2k] << 16) | Y[2k+1] (TNC_KC) */
	for (k = 0U; k < 64U; k++)
		cam->kc_curve_cache[k] = ((u32)cam->kc_curve[k * 2U] << 16) |
					 (u32)cam->kc_curve[k * 2U + 1U];
	cam->kc_curve_cache[64] = (u32)cam->kc_curve[128] << 16;
	cam->kc_curve_valid = true;

	/* 2. Parse TNCSBO (12x9 blocks x 40B; bytes [3..35] = 33 normalized u8 hist bins) */
	for (b = 0U; b < 108U; b++) {
		const u8 *hb = bo_bytes + b * 40U + 3U;
		u32 b_hist[33];
		u32 h_sum = 0U, b_clip_sum = 0U, b_acc = 0U;
		u32 k15 = 0U, k50 = 16U, k85 = 32U, iqr, flat_w, str_q8;
		bool got_15 = false, got_50 = false;

		memset(b_hist, 0, sizeof(b_hist));
		for (k = 0U; k < 33U; k++) {
			u32 v_q4 = (u32)hb[k] << 4;

			if (lin_mode && v_q4 > 0U) {
				u32 lo_lin = min_t(u32, k * 128U, 4095U);
				u32 hi_lin = (k < 32U) ? min_t(u32, (k + 1U) * 128U - 1U, 4095U) : 4095U;
				u32 b0 = min_t(u32, n1x_ggm_eval_12to10(cam, lo_lin) >> 5, 32U);
				u32 b1 = min_t(u32, n1x_ggm_eval_12to10(cam, hi_lin) >> 5, 32U);
				u32 span = (b1 >= b0) ? (b1 - b0 + 1U) : 1U;
				u32 q = v_q4 / span;
				u32 rem = v_q4 % span;
				u32 j;

				for (j = b0; j <= b1; j++)
					b_hist[j] += q + (((j - b0) < rem) ? 1U : 0U);
			} else {
				b_hist[k] += v_q4;
			}
			h_sum += v_q4;
		}
		if (h_sum < 256U || bce_base_q8 == 0U) {
			for (k = 0U; k < 33U; k++)
				cam->tncs_bce_raw[b][k] = (u16)((k == 32U) ? 1023U : (k * 32U));
			continue;
		}

		/* Flat-area protection via local IQR spread + block median k50 */
		b_acc = 0U;
		for (k = 0U; k < 33U; k++) {
			b_acc += b_hist[k];
			if (!got_15 && b_acc * 100U >= h_sum * 15U) {
				k15 = k;
				got_15 = true;
			}
			if (!got_50 && b_acc * 100U >= h_sum * 50U) {
				k50 = k;
				got_50 = true;
			}
			if (b_acc * 100U >= h_sum * 85U) {
				k85 = k;
				break;
			}
		}
		iqr = (k85 > k15) ? (k85 - k15) : 0U;
		if (iqr <= 3U)
			flat_w = 0U;
		else if (iqr >= 10U)
			flat_w = 256U;
		else
			flat_w = ((iqr - 3U) * 256U) / 7U;

		str_q8 = (bce_base_q8 * flat_w) >> 8;
		if (str_q8 > 0U)
			bce_active++;

		/* Clipped-PDF local CDF across 33 bins, anchored at block median k50 */
		{
			u32 clip_b = max_t(u32, h_sum / 10U, 64U);
			u32 mid_k = clamp_t(u32, k50, 4U, 28U);
			u32 id_mid = mid_k * 32U;
			u32 b_mid_acc = 0U, b_cdf_mid;

			for (k = 0U; k < 33U; k++) {
				if (b_hist[k] > clip_b)
					b_hist[k] = clip_b;
				if (k < mid_k)
					b_mid_acc += b_hist[k];
				b_clip_sum += b_hist[k];
			}
			if (b_clip_sum == 0U)
				b_clip_sum = 1U;
			b_cdf_mid = min_t(u32, (b_mid_acc * 1023U + (b_clip_sum >> 1)) / b_clip_sum, 1023U);
			b_acc = 0U;
			for (k = 0U; k < 33U; k++) {
				u32 id_y = (k == 32U) ? 1023U : (k * 32U);
				u32 cdf_raw = (k == 32U) ? 1023U :
					      min_t(u32, (b_acc * 1023U + (b_clip_sum >> 1)) / b_clip_sum, 1023U);
				u32 cdf_y;
				u32 loc_s = (k > 26U && k < 32U) ? ((str_q8 * (32U - k)) / 6U) : str_q8;
				u32 yv;

				if (b_cdf_mid > 0U && b_cdf_mid < 1023U) {
					if (k <= mid_k)
						cdf_y = (cdf_raw * id_mid + (b_cdf_mid >> 1)) / b_cdf_mid;
					else
						cdf_y = id_mid + ((cdf_raw - b_cdf_mid) * (1023U - id_mid) +
								  ((1023U - b_cdf_mid) >> 1)) / (1023U - b_cdf_mid);
				} else {
					cdf_y = cdf_raw;
				}
				yv = (id_y * (256U - loc_s) + cdf_y * loc_s + 128U) >> 8;
				cam->tncs_bce_raw[b][k] = (u16)min_t(u32, yv, 1023U);
				b_acc += b_hist[k];
			}
			cam->tncs_bce_raw[b][0] = 0U;
			cam->tncs_bce_raw[b][32] = 1023U;
		}
	}

	/* 3. 3x3 Gaussian spatial smoothing across 12x9 grid + temporal IIR -> packed 10-bit BCE LUT */
	for (y = 0U; y < 9U; y++) {
		u32 yu = (y > 0U) ? (y - 1U) : 0U;
		u32 yd = (y < 8U) ? (y + 1U) : 8U;

		for (x = 0U; x < 12U; x++) {
			u32 xl = (x > 0U) ? (x - 1U) : 0U;
			u32 xr = (x < 11U) ? (x + 1U) : 11U;
			u32 bi = y * 12U + x;
			u16 bce_prev = 0U;

			for (k = 0U; k < 33U; k++) {
				u32 sm = (u32)cam->tncs_bce_raw[yu * 12U + xl][k] +
					 2U * (u32)cam->tncs_bce_raw[yu * 12U + x][k] +
					 (u32)cam->tncs_bce_raw[yu * 12U + xr][k] +
					 2U * (u32)cam->tncs_bce_raw[y * 12U + xl][k] +
					 4U * (u32)cam->tncs_bce_raw[bi][k] +
					 2U * (u32)cam->tncs_bce_raw[y * 12U + xr][k] +
					 (u32)cam->tncs_bce_raw[yd * 12U + xl][k] +
					 2U * (u32)cam->tncs_bce_raw[yd * 12U + x][k] +
					 (u32)cam->tncs_bce_raw[yd * 12U + xr][k];
				u32 tgt = (sm + 8U) >> 4;
				u32 nxt = cam->bce_curve_valid ?
					  (((u32)cam->bce_curve[bi][k] * 5U + tgt + 3U) / 6U) : tgt;

				if (k > 0U && nxt < bce_prev)
					nxt = bce_prev;
				cam->bce_curve[bi][k] = (u16)min_t(u32, nxt, 1023U);
				bce_prev = cam->bce_curve[bi][k];
			}
			cam->bce_curve[bi][0] = 0U;
			cam->bce_curve[bi][32] = 1023U;
			for (k = 0U; k < 11U; k++) {
				u32 k0 = k * 3U;

				cam->bce_lut_cache[bi * 11U + k] =
					(u32)cam->bce_curve[bi][k0] |
					((u32)cam->bce_curve[bi][k0 + 1U] << 10) |
					((u32)cam->bce_curve[bi][k0 + 2U] << 20);
			}
		}
	}
	cam->bce_curve_valid = true;

	if (cam->tncs_log_cnt < 2U) {
		pr_debug(DRV_NAME ": TNCS->TNC: ho_sum=%llu p10/50/95=%u/%u/%u kc[32/64/96]=%u/%u/%u bce_active=%u/108\n",
			ho_sum, p10, p50, p95,
			cam->kc_curve[32], cam->kc_curve[64], cam->kc_curve[96], bce_active);
		cam->tncs_log_cnt++;
	}
}

static inline s32 n1x_lsc_decode_s20(u32 v)
{
	return (v & 0x80000U) ? -(s32)(v & 0x7ffffU) : (s32)(v & 0x7ffffU);
}

static inline u32 n1x_lsc_encode_s20(s32 s)
{
	if (s < 0) {
		u32 mag = (u32)min_t(s32, -s, 0x7ffff);
		return mag ? (0x80000U | mag) : 0U;
	}
	return (u32)min_t(s32, s, 0x7ffff);
}

static inline s64 n1x_lsc_rshift_s64(s64 v, unsigned int sh)
{
	s64 half = 1LL << (sh - 1U);

	return (v >= 0) ? ((v + half) >> sh) : -(((-v) + half) >> sh);
}

/*
 * Analytical 16:10 radial optical vignetting model for OV08X40 (Q15, 32768 = 1.0x):
 * G(x, y) = 32768 + w0*x + w1*y + w2*r^2 + w3*r^4 + w4*r^6 + w5*r^8 + w6*x*r^2 + w7*y*r^2
 * with x, y in [-1, 1] and r^2 = x^2 + (10/16)^2 * y^2 across 3 CCTs (2850K, 4000K, 6500K)
 * and 3 spectral bands (0=B, 1=Gb/Gr, 2=R), converted to C1-continuous 12-term Serendipity
 * bicubic block polynomials for hardware LSC_R1.
 */
static void n1x_lsc_eval_vertex(const s32 w[8], int col, int row,
				s32 *f, s32 *fu, s32 *fv)
{
	s64 ix = col - 8;
	s64 iy = row - 8;
	s64 x_q12 = ix * 512;
	s64 y_q12 = iy * 512;
	s64 r2_q12 = 64 * ix * ix + 25 * iy * iy;
	s64 r4_q12 = (r2_q12 * r2_q12 + 2048) >> 12;
	s64 r6_q12 = (r4_q12 * r2_q12 + 2048) >> 12;
	s64 r8_q12 = (r4_q12 * r4_q12 + 2048) >> 12;
	s64 xr2_q12 = n1x_lsc_rshift_s64(x_q12 * r2_q12, 12);
	s64 yr2_q12 = n1x_lsc_rshift_s64(y_q12 * r2_q12, 12);
	s64 acc = (s64)w[0] * x_q12 + (s64)w[1] * y_q12 +
		  (s64)w[2] * r2_q12 + (s64)w[3] * r4_q12 +
		  (s64)w[4] * r6_q12 + (s64)w[5] * r8_q12 +
		  (s64)w[6] * xr2_q12 + (s64)w[7] * yr2_q12;
	s64 dr = (s64)w[2] + n1x_lsc_rshift_s64(2LL * w[3] * r2_q12 +
						3LL * w[4] * r4_q12 +
						4LL * w[5] * r6_q12 +
						(s64)w[6] * x_q12 +
						(s64)w[7] * y_q12, 12);
	s64 dg_dx = (s64)w[0] + n1x_lsc_rshift_s64((s64)w[6] * r2_q12 +
						   2LL * x_q12 * dr, 12);
	s64 dg_dy = (s64)w[1] + n1x_lsc_rshift_s64((s64)w[7] * r2_q12 +
						   n1x_lsc_rshift_s64(50LL * y_q12 * dr, 6), 12);

	*f  = (s32)(32768 + n1x_lsc_rshift_s64(acc, 12));
	*fu = (s32)n1x_lsc_rshift_s64(dg_dx, 3);
	*fv = (s32)n1x_lsc_rshift_s64(dg_dy, 3);
}

static void n1x_lsc_build_tables(void *lsc_cpu)
{
	static const s32 lsc_poly[3][3][8] = {
		{ /* CT0 (~2850 K): B, G, R */
			{ -400, 1000, 53200,  75900, -130200, 67800,    0, 2000 },
			{  200,  700, 63100,  74900, -133500, 69400, -500, 1600 },
			{  400, 1000, 76500, 105600, -168500, 81400, -900, 1400 },
		},
		{ /* CT1 (~4000 K): B, G, R */
			{ -500, 1000, 48200,  61600, -109300, 59600,    0, 2000 },
			{  100,  600, 56700,  77700, -139600, 73700, -600, 1800 },
			{    0,  800, 59200,  71900, -130300, 70200, -600, 1500 },
		},
		{ /* CT2 (~6500 K): B, G, R */
			{    0, 1000, 52700,  57600,  -95500, 48400,  500,  400 },
			{  500, 1000, 59800,  59600, -101400, 51000,  300,  100 },
			{  800, 1300, 68900,  77200, -121800, 58500,  200, -100 },
		},
	};
	int ct, bnd, r, col;

	for (ct = 0; ct < 3; ct++) {
		u64 *tbl = (u64 *)((u8 *)lsc_cpu + (size_t)ct * LSC_TBL_SIZE);

		for (bnd = 0; bnd < 3; bnd++) {
			u32 ch_first = (bnd == 0) ? 0U : ((bnd == 1) ? 1U : 3U);
			u32 ch_last  = (bnd == 1) ? 2U : ch_first;
			u32 ch;

			for (r = 0; r < 16; r++) {
				for (col = 0; col < 16; col++) {
					s32 f00, fu00, fv00, f10, fu10, fv10;
					s32 f01, fu01, fv01, f11, fu11, fv11;

					n1x_lsc_eval_vertex(lsc_poly[ct][bnd], col,     r,     &f00, &fu00, &fv00);
					n1x_lsc_eval_vertex(lsc_poly[ct][bnd], col + 1, r,     &f10, &fu10, &fv10);
					n1x_lsc_eval_vertex(lsc_poly[ct][bnd], col,     r + 1, &f01, &fu01, &fv01);
					n1x_lsc_eval_vertex(lsc_poly[ct][bnd], col + 1, r + 1, &f11, &fu11, &fv11);
					s32 c11 = f00;
					s32 c9  = fu00;
					s32 c6  = 3 * (f10 - f00) - 2 * fu00 - fu10;
					s32 c2  = 2 * (f00 - f10) + fu00 + fu10;
					s32 tc6 = 3 * (f11 - f01) - 2 * fu01 - fu11;
					s32 tc2 = 2 * (f01 - f11) + fu01 + fu11;
					s32 c10 = fv00;
					s32 c8  = 3 * (f01 - f00) - 2 * fv00 - fv01;
					s32 c5  = 2 * (f00 - f01) + fv00 + fv01;
					s32 rc8 = 3 * (f11 - f10) - 2 * fv10 - fv11;
					s32 rc5 = 2 * (f10 - f11) + fv10 + fv11;
					s32 c0  = tc2 - c2;
					s32 c3  = tc6 - c6;
					s32 c1  = rc5 - c5;
					s32 c4  = rc8 - c8;
					s32 c7  = fu01 - c9 - c4 - c1;
					u64 q0  = (u64)n1x_lsc_encode_s20(c0) |
						  ((u64)n1x_lsc_encode_s20(c1) << 20) |
						  ((u64)n1x_lsc_encode_s20(c2) << 40);
					u64 q1  = (u64)n1x_lsc_encode_s20(c3) |
						  ((u64)n1x_lsc_encode_s20(c4) << 20) |
						  ((u64)n1x_lsc_encode_s20(c5) << 40);
					u64 q2  = (u64)n1x_lsc_encode_s20(c6) |
						  ((u64)n1x_lsc_encode_s20(c7) << 20) |
						  ((u64)n1x_lsc_encode_s20(c8) << 40);
					u64 q3  = (u64)n1x_lsc_encode_s20(c9) |
						  ((u64)n1x_lsc_encode_s20(c10) << 20) |
						  ((u64)n1x_lsc_encode_s20(c11) << 40);

					for (ch = ch_first; ch <= ch_last; ch++) {
						u64 *dst = &tbl[((r * 16 + col) * 4 + ch) * 4];

						dst[0] = q0;
						dst[1] = q1;
						dst[2] = q2;
						dst[3] = q3;
					}
				}
			}
		}
	}
	memcpy((u8 *)lsc_cpu + 3U * LSC_TBL_SIZE,
	       (u8 *)lsc_cpu + LSC_TBL_SIZE, LSC_TBL_SIZE);
}

/* Blend 16x16 bicubic LSC_R1 tables across CCT and 4x4 residual chromatic TSF grid */
static inline u32 n1x_lsc_tsf_sample(const u16 grid[4][4], u32 row, u32 col)
{
	/* Bilinear sample 4x4 TSF grid onto 16x16 LSC block (row=0..15, col=0..15) */
	u32 fy = (row * 3U * 256U) / 15U;
	u32 fx = (col * 3U * 256U) / 15U;
	u32 y0 = min_t(u32, fy >> 8, 2U);
	u32 x0 = min_t(u32, fx >> 8, 2U);
	u32 wy = fy - (y0 << 8);
	u32 wx = fx - (x0 << 8);
	u32 top = grid[y0][x0] * (256U - wx) + grid[y0][x0 + 1U] * wx;
	u32 bot = grid[y0 + 1U][x0] * (256U - wx) + grid[y0 + 1U][x0 + 1U] * wx;

	return ((top * (256U - wy) + bot * wy) + 32768U) >> 16;
}

static dma_addr_t n1x_lsc_prepare_ct_blend(struct n1x_cam_dev *cam, u32 t_cct)
{
	u32 t = min_t(u32, t_cct, 400U);
	bool use_tsf = lsc_tsf_en && cam->lsc_tsf_valid;
	u32 ct_a, ct_b, w_q8, i;
	const u64 *src_a, *src_b;
	u64 *dst;

	if (t <= 100U) {
		ct_a = 0U; ct_b = 0U; w_q8 = 0U;
	} else if (t >= 400U) {
		ct_a = 2U; ct_b = 2U; w_q8 = 0U;
	} else if (t < 220U) {
		ct_a = 0U; ct_b = 1U;
		w_q8 = ((t - 100U) * 256U + 60U) / 120U;
	} else {
		ct_a = 1U; ct_b = 2U;
		w_q8 = ((t - 220U) * 256U + 90U) / 180U;
	}
	if (!use_tsf && w_q8 == 0U) {
		cam->cur_lsc_ct = ct_a;
		cam->cur_lsc_blend_cct = (s32)t;
		cam->lsc_tsf_dirty = false;
		return cam->lsc_dma[ct_a];
	}
	if (!use_tsf && w_q8 >= 256U) {
		cam->cur_lsc_ct = ct_b;
		cam->cur_lsc_blend_cct = (s32)t;
		cam->lsc_tsf_dirty = false;
		return cam->lsc_dma[ct_b];
	}

	src_a = (const u64 *)((const u8 *)cam->lsc_cpu + (size_t)ct_a * LSC_TBL_SIZE);
	src_b = (const u64 *)((const u8 *)cam->lsc_cpu + (size_t)ct_b * LSC_TBL_SIZE);
	dst   = (u64 *)((u8 *)cam->lsc_cpu + 3U * LSC_TBL_SIZE);

	for (i = 0U; i < LSC_TBL_SIZE / sizeof(u64); i++) {
		u64 qa = src_a[i];
		u64 qb = src_b[i];
		s32 c0, c1, c2;

		if (w_q8 == 0U) {
			c0 = n1x_lsc_decode_s20((u32)(qa & 0xfffffULL));
			c1 = n1x_lsc_decode_s20((u32)((qa >> 20) & 0xfffffULL));
			c2 = n1x_lsc_decode_s20((u32)((qa >> 40) & 0xfffffULL));
		} else {
			c0 = (n1x_lsc_decode_s20((u32)(qa & 0xfffffULL)) * (s32)(256U - w_q8) +
			      n1x_lsc_decode_s20((u32)(qb & 0xfffffULL)) * (s32)w_q8 + 128) >> 8;
			c1 = (n1x_lsc_decode_s20((u32)((qa >> 20) & 0xfffffULL)) * (s32)(256U - w_q8) +
			      n1x_lsc_decode_s20((u32)((qb >> 20) & 0xfffffULL)) * (s32)w_q8 + 128) >> 8;
			c2 = (n1x_lsc_decode_s20((u32)((qa >> 40) & 0xfffffULL)) * (s32)(256U - w_q8) +
			      n1x_lsc_decode_s20((u32)((qb >> 40) & 0xfffffULL)) * (s32)w_q8 + 128) >> 8;
		}
		if (use_tsf) {
			/* Layout: 16 rows x 16 cols x 4 channels (0=B,1=Gb,2=Gr,3=R) x 4 qwords */
			u32 ch = (i >> 2) & 3U;

			if (ch == 0U || ch == 3U) {
				u32 blk = i >> 4;
				u32 row = blk >> 4;
				u32 col = blk & 15U;
				s32 g = (s32)((ch == 0U) ?
					      n1x_lsc_tsf_sample(cam->lsc_tsf_b_q8, row, col) :
					      n1x_lsc_tsf_sample(cam->lsc_tsf_r_q8, row, col));

				c0 = (c0 * g + (c0 >= 0 ? 128 : -128)) >> 8;
				c1 = (c1 * g + (c1 >= 0 ? 128 : -128)) >> 8;
				c2 = (c2 * g + (c2 >= 0 ? 128 : -128)) >> 8;
			}
		}

		dst[i] = (u64)n1x_lsc_encode_s20(c0) |
			 ((u64)n1x_lsc_encode_s20(c1) << 20) |
			 ((u64)n1x_lsc_encode_s20(c2) << 40);
	}
	if (!cam->dma_coherent) {
		for (i = 0U; i < LSC_TBL_SIZE; i += 64U)
			asm volatile("dc cvac, %0" :: "r"((u8 *)dst + i) : "memory");
		dsb(sy);
	} else {
		dma_wmb();
	}
	if (use_tsf) {
		memcpy(cam->lsc_tsf_applied_r_q8, cam->lsc_tsf_r_q8,
		       sizeof(cam->lsc_tsf_applied_r_q8));
		memcpy(cam->lsc_tsf_applied_b_q8, cam->lsc_tsf_b_q8,
		       sizeof(cam->lsc_tsf_applied_b_q8));
	}
	cam->cur_lsc_ct = 3U;
	cam->cur_lsc_blend_cct = (s32)t;
	cam->lsc_tsf_dirty = false;
	return cam->lsc_dma[3];
}

static u32 n1x_calc_lsc_ratio(const struct n1x_cam_dev *cam)
{
	/*
	 * OV08X40 LV-adaptive LSC (table + LV anchors):
	 * LV anchors (LV * 10) = { -30, -10, 30, 50, 100, 120 }
	 * lsc_ratio (0..32) = { 6, 16, 23, 26, 32, 32 }
	 * Uses exact physical scene EV100 (n1x_calc_scene_lv10, accounting for OV08X40
	 * 4:1 binned charge summing) so 1920x1200 and 3840x2400 match in low light.
	 */
	static const s32 lv_anchor[6]  = { -30, -10, 30, 50, 100, 120 };
	static const s32 rto_anchor[6] = {   6,  16, 23, 26,  32,  32 };
	s32 lv10 = n1x_calc_scene_lv10(cam);
	s32 fw_rto;
	int i;

	if (lv10 <= lv_anchor[0]) {
		fw_rto = rto_anchor[0];
	} else if (lv10 >= lv_anchor[5]) {
		fw_rto = rto_anchor[5];
	} else {
		fw_rto = rto_anchor[5];
		for (i = 0; i < 5; i++) {
			if (lv10 >= lv_anchor[i] && lv10 <= lv_anchor[i + 1]) {
				fw_rto = rto_anchor[i] +
					 ((rto_anchor[i + 1] - rto_anchor[i]) *
					  (lv10 - lv_anchor[i])) /
					 (lv_anchor[i + 1] - lv_anchor[i]);
				break;
			}
		}
	}
	return ((u32)clamp_t(s32, cam->lsc_strength, 0, 100) * (u32)fw_rto + 50U) / 100U;
}

static void n1x_hw_isp_init_lsc(struct n1x_cam_dev *cam)
{
	/*
	 * Hardware NDG_R1 (RAW_A + 0x3100) + LSC_R1 (RAW_A + 0x3140) +
	 * LSCI_R1 RDMA (RAW_A_DMA + 0x0a40):
	 * 16-bit linear Bayer 4-channel 16x16 bicubic optical lens shading
	 * correction with hardware dither (LSC_DITHER_STR=8) and LV-adaptive LSC ratio
	 * LV-adaptive ratio (6..32 / 32) — 0.00% CPU, zero contour rings.
	 */
	u32 w = cam->raw_w;
	u32 h = cam->raw_h;
	u32 half_w = w >> 1;
	u32 half_h = h >> 1;
	u32 blk_w = half_w >> 4;
	u32 blk_h = half_h >> 4;
	u32 last_w = (half_w - blk_w * 14U) >> 1;
	u32 first_w = half_w - last_w - blk_w * 14U;
	u32 last_h = (half_h - blk_h * 14U) >> 1;
	u32 first_h = half_h - last_h - blk_h * 14U;
	u32 ratio = n1x_calc_lsc_ratio(cam);
	dma_addr_t lsc_iova;

	if (!cam->raw_a || !cam->raw_dma_io || !cam->hw_isp_powered || !cam->lsc_avail)
		return;

	lsc_iova = n1x_lsc_prepare_ct_blend(cam, cam->cur_t_cct);
	cam->cur_lsc_ratio = ratio;

	/* Enable RAW_A_DMA ultra/pre-ultra QoS */
	writel(0x0000ffffU, cam->raw_dma_io + 0x0090);
	writel(0x0000ffffU, cam->raw_dma_io + 0x0094);

	/* LSCI_R1 (RAW_A_DMA + 0x0a40, FIFO size = 0x90): 16 rows x 2048 B/row */
	writel(lower_32_bits(lsc_iova), cam->raw_dma_io + 0x0a40);
	writel(upper_32_bits(lsc_iova), cam->raw_dma_io + 0x0a44);
	writel(0x00000000U, cam->raw_dma_io + 0x0a48);
	writel(0x00000000U, cam->raw_dma_io + 0x0a4c);
	writel(2047U,       cam->raw_dma_io + 0x0a50); /* XSIZE = 2048 - 1 */
	writel(15U,         cam->raw_dma_io + 0x0a54); /* YSIZE = 16 - 1 */
	writel(2048U,       cam->raw_dma_io + 0x0a58); /* STRIDE = 2048 */
	writel(0x00000000U, cam->raw_dma_io + 0x0a5c);
	writel(0x10000090U, cam->raw_dma_io + 0x0a60);
	writel(0x101c000eU, cam->raw_dma_io + 0x0a64);
	writel(0x1039002bU, cam->raw_dma_io + 0x0a68);
	writel(0x80560048U, cam->raw_dma_io + 0x0a6c);
	writel(0x800e0000U, cam->raw_dma_io + 0x0a70);

	/* NDG_R1 (RAW_A + 0x3100): hardware noise-dither generator for LSC_R1 */
	writel(0x00000000U, cam->raw_a + 0x3100);
	writel(0x00000000U, cam->raw_a + 0x3104);
	writel(0x000a0f30U, cam->raw_a + 0x3108);
	writel((((h + 31U) >> 5) << 21) | ((w + 15U) & ~15U), cam->raw_a + 0x310c);
	writel((w - 1U) << 16, cam->raw_a + 0x3110);
	writel((h - 1U) << 16, cam->raw_a + 0x3114);

	/* LSC_R1 (RAW_A + 0x3140): 16x16 bicubic shading grid + ratio 0..32 */
	writel(0x31000000U, cam->raw_a + 0x3140);
	writel(((16U << 13) | blk_w) & 0x3ffffU, cam->raw_a + 0x3144);
	writel(((16U << 13) | blk_h) & 0x3ffffU, cam->raw_a + 0x3148);
	writel(((first_w << 16) | first_h) & 0x1fff1fffU, cam->raw_a + 0x314c);
	writel(((last_w << 16) | last_h) & 0x1fff1fffU, cam->raw_a + 0x3150);
	writel(ratio,       cam->raw_a + 0x3154); /* LSC_RATIO (0..32) */
	writel(0x00000000U, cam->raw_a + 0x3158);
	writel(((w << 16) | h) & 0x3fff3fffU, cam->raw_a + 0x315c);
	writel(0x00000000U, cam->raw_a + 0x3160);
	writel(0x00000008U, cam->raw_a + 0x3164); /* LSC_DITHER_STR = 8 */
}

static void n1x_hw_isp_update_lsc(struct n1x_cam_dev *cam)
{
	u32 ratio = n1x_calc_lsc_ratio(cam);

	if (!cam->raw_a || !cam->raw_dma_io || !cam->hw_isp_powered || !cam->lsc_avail)
		return;

	if (cam->cur_lsc_blend_cct < 0 || cam->lsc_tsf_dirty ||
	    abs((s32)cam->cur_t_cct - cam->cur_lsc_blend_cct) >= 2) {
		dma_addr_t lsc_iova = n1x_lsc_prepare_ct_blend(cam, cam->cur_t_cct);

		writel(lower_32_bits(lsc_iova), cam->raw_dma_io + 0x0a40);
		writel(upper_32_bits(lsc_iova), cam->raw_dma_io + 0x0a44);
	}
	cam->cur_lsc_ratio = ratio;
	writel(ratio, cam->raw_a + 0x3154);
}

static void n1x_hw_isp_update_dm(struct n1x_cam_dev *cam)
{
	/*
	 * Hardware DM_R1 (YUV_A + 0x1000..0x10b0):
	 * - OV08X40 FHD profile & 4K profile 
	 * 8-ISO-anchor tables (ISO 100..6400: 100..6400) with DM_R1 linear ISO
	 * interpolation across NR/HF/EE registers and zero artificial low-ISO NR floor.
	 */
	u32 prof = n1x_isp_profile(cam);
	u32 iso = n1x_calc_true_iso(cam);
	u32 lo, hi, w_q8;
	const u32 *ra, *rb;
	u32 snr = (u32)clamp_t(s32, cam->snr_level, 0, 10);
	u32 sc_q8 = n1x_snr_str_q8[snr];
	u32 base_n0, base_n1, base_n2, n0, n1, n2, base_nofst, nofst;
	u32 sh = (u32)clamp_t(s32, cam->sharpness, 0, 10);
	u32 ha_b, h1_b, h2_b, h3_b, ha, h1, h2, h3, hi_rat, ee_gn;
	s32 snr_cor = ((s32)snr - 7) * 3;
	u32 sh_num = (sh > 5U) ? (11U - sh) : 6U; /* sh==5 -> 6/6 (calibrated) */
	u32 lwb0, upb0, lwb1, upb1, lwb2, upb2, r12_b, r12;
	u32 w = cam->raw_w;
	u32 h = cam->raw_h;
	u32 i;

	if (!cam->yuv_a || !cam->hw_isp_powered)
		return;

	n1x_iso_interp_pos(iso, &lo, &hi, &w_q8);
	ra = n1x_ov08x40_dm_iso[prof][lo];
	rb = n1x_ov08x40_dm_iso[prof][hi];

	/* Exact DM_R1 linear interpolation of NR, HF, and EE bitfields (no forced floor!) */
	base_n0 = n1x_lerp_u32((ra[7] >> 10) & 0x0fU, (rb[7] >> 10) & 0x0fU, w_q8);
	base_n1 = n1x_lerp_u32((ra[7] >> 5)  & 0x0fU, (rb[7] >> 5)  & 0x0fU, w_q8);
	base_n2 = n1x_lerp_u32(ra[7]         & 0x0fU, rb[7]         & 0x0fU, w_q8);
	n0 = min_t(u32, (base_n0 * sc_q8 + 128U) >> 8, 15U);
	n1 = min_t(u32, (base_n1 * sc_q8 + 128U) >> 8, 15U);
	n2 = min_t(u32, (base_n2 * sc_q8 + 128U) >> 8, 15U);
	base_nofst = n1x_lerp_u32((ra[8] >> 24) & 0x3fU, (rb[8] >> 24) & 0x3fU, w_q8);
	nofst = min_t(u32, (base_nofst * sc_q8 + 128U) >> 8, 63U);

	/* ISP8 pipeline Sharpness [0..10, default=5]: 5 = table */
	ha_b = n1x_lerp_u32((ra[9] >> 27) & 0x1fU, (rb[9] >> 27) & 0x1fU, w_q8);
	h1_b = n1x_lerp_u32((ra[9] >> 22) & 0x1fU, (rb[9] >> 22) & 0x1fU, w_q8);
	h2_b = n1x_lerp_u32((ra[9] >> 17) & 0x1fU, (rb[9] >> 17) & 0x1fU, w_q8);
	h3_b = n1x_lerp_u32((ra[9] >> 12) & 0x1fU, (rb[9] >> 12) & 0x1fU, w_q8);
	if (sh > 5U) {
		ha_b = max_t(u32, ha_b, 10U);
		h1_b = max_t(u32, h1_b, 8U);
		h2_b = max_t(u32, h2_b, 6U);
		h3_b = max_t(u32, h3_b, 6U);
	}
	ha = min_t(u32, (ha_b * sh + 2U) / 5U, 31U);
	h1 = min_t(u32, (h1_b * sh + 2U) / 5U, 31U);
	h2 = min_t(u32, (h2_b * sh + 2U) / 5U, 31U);
	h3 = min_t(u32, (h3_b * sh + 2U) / 5U, 31U);
	{
		u32 hr_b = n1x_lerp_u32((ra[9] >> 8) & 0x0fU, (rb[9] >> 8) & 0x0fU, w_q8);
		u32 eg_b = n1x_lerp_u32(ra[20] & 0x1fU, rb[20] & 0x1fU, w_q8);

		hi_rat = !sh ? 0U :
			 ((sh > 5U) ? min_t(u32, hr_b + (sh - 5U), 15U) : hr_b);
		ee_gn = sh ? min_t(u32, (eg_b * sh + 2U) / 5U, 31U) : 0U;
	}
	{
		s32 b_lwb0 = (s32)n1x_lerp_u32((ra[10] >> 24) & 0xffU, (rb[10] >> 24) & 0xffU, w_q8);
		s32 b_upb0 = (s32)n1x_lerp_u32((ra[10] >> 16) & 0xffU, (rb[10] >> 16) & 0xffU, w_q8);
		s32 b_lwb1 = (s32)n1x_lerp_u32((ra[10] >> 8)  & 0xffU, (rb[10] >> 8)  & 0xffU, w_q8);
		s32 b_upb1 = (s32)n1x_lerp_u32(ra[10]         & 0xffU, rb[10]         & 0xffU, w_q8);
		s32 b_lwb2 = (s32)n1x_lerp_u32((ra[11] >> 16) & 0xffU, (rb[11] >> 16) & 0xffU, w_q8);
		s32 b_upb2 = (s32)n1x_lerp_u32((ra[11] >> 8)  & 0xffU, (rb[11] >> 8)  & 0xffU, w_q8);

		lwb0 = (u32)clamp_t(s32, (b_lwb0 * (s32)sh_num) / 6 + snr_cor, 6, 180);
		upb0 = (u32)clamp_t(s32, max_t(s32, (b_upb0 * (s32)(sh_num + 2U)) / 8 +
					       (snr_cor >> 1), (s32)lwb0 + 16), 22, 240);
		lwb1 = (u32)clamp_t(s32, (b_lwb1 * (s32)sh_num) / 6 + snr_cor, 6, 180);
		upb1 = (u32)clamp_t(s32, max_t(s32, (b_upb1 * (s32)(sh_num + 2U)) / 8 +
					       (snr_cor >> 1), (s32)lwb1 + 16), 22, 240);
		lwb2 = (u32)clamp_t(s32, (b_lwb2 * (s32)sh_num) / 6 + snr_cor, 6, 180);
		upb2 = (u32)clamp_t(s32, max_t(s32, (b_upb2 * (s32)(sh_num + 2U)) / 8 +
					       (snr_cor >> 1), (s32)lwb2 + 16), 22, 240);
	}
	r12_b = (ra[12] & ~0x00ffff00U) |
		n1x_lerp_bf(ra[12], rb[12], 8, 0xffU, w_q8) |  /* DM_UN_TH [15:8] */
		n1x_lerp_bf(ra[12], rb[12], 16, 0xffU, w_q8);  /* DM_OV_TH [23:16] */
	r12 = !sh ? (r12_b & 0xffff0000U) :
	      ((sh > 5U) ? ((r12_b & 0xffff0000U) |
			    (min_t(u32, ((r12_b >> 8) & 0xffU) + (sh - 5U) * 10U, 0x7fU) << 8) |
			    min_t(u32, (r12_b & 0xffU) + (sh - 5U) * 10U, 0x7fU)) :
			   r12_b);

	if (sh > 5U) {
		n0 = (n0 * (12U - sh) + 3U) / 7U;
		n1 = (n1 * (12U - sh) + 3U) / 7U;
		n2 = (n2 * (12U - sh) + 3U) / 7U;
		nofst = (nofst * (12U - sh) + 3U) / 7U;
	}

	cam->cur_dm_key = (lo << 16) | (w_q8 & 0xffffU);
	{
		u32 slk_regs[15];
		bool slk_on = cam->lsc_avail && (READ_ONCE(cam->lsc_strength) > 0);
		u32 r0 = (ra[0] & ~0x0001fff0U) |
			 n1x_lerp_bf(ra[0], rb[0], 4, 0xffU, w_q8) |   /* DM_CDG_OFST [11:4] */
			 n1x_lerp_bf(ra[0], rb[0], 12, 0x1fU, w_q8);   /* DM_CDG_RAT [16:12] */
		u32 r1 = (ra[1] & ~0x000ff000U) |
			 n1x_lerp_bf(ra[1], rb[1], 12, 0xffU, w_q8);   /* DM_L0_OFST [19:12] */
		u32 r2 = (ra[2] & ~0xff0ff000U) |
			 n1x_lerp_bf(ra[2], rb[2], 12, 0xffU, w_q8) |  /* DM_L2_OFST [19:12] */
			 n1x_lerp_bf(ra[2], rb[2], 24, 0xffU, w_q8);   /* DM_L1_OFST [31:24] */
		u32 r3 = (ra[3] & ~0x0003ffffU) |
			 n1x_lerp_bf(ra[3], rb[3], 0, 0x1ffU, w_q8) |  /* DM_LM_Y2 [8:0] */
			 n1x_lerp_bf(ra[3], rb[3], 9, 0x1ffU, w_q8);   /* DM_LM_Y1 [17:9] */
		u32 r4 = (ra[4] & ~0x07ffffffU) |
			 n1x_lerp_bf(ra[4], rb[4], 0, 0x1ffU, w_q8) |  /* DM_LM_Y5 [8:0] */
			 n1x_lerp_bf(ra[4], rb[4], 9, 0x1ffU, w_q8) |  /* DM_LM_Y4 [17:9] */
			 n1x_lerp_bf(ra[4], rb[4], 18, 0x1ffU, w_q8);  /* DM_LM_Y3 [26:18] */
		u32 r5 = (ra[5] & ~0x003fffc0U) |
			 n1x_lerp_bf(ra[5], rb[5], 6, 0xffU, w_q8) |   /* DM_SL_Y2 [13:6] */
			 n1x_lerp_bf(ra[5], rb[5], 14, 0xffU, w_q8);   /* DM_SL_Y1 [21:14] */
		u32 r11_lo = (ra[11] & 0xf0U) | n1x_lerp_bf(ra[11], rb[11], 0, 0x0fU, w_q8); /* DM_HSLL [3:0] */
		u32 r18 = (ra[18] & ~0x1f000000U) |
			  n1x_lerp_bf(ra[18], rb[18], 24, 0x1fU, w_q8); /* DM_CD_SRC_BLD [28:24] */

		n1x_dip_fill_slk_ex(cam, slk_regs, w, h, true);
		writel(r0,                          cam->yuv_a + 0x1000);
		writel(r1,                          cam->yuv_a + 0x1004);
		writel(r2,                          cam->yuv_a + 0x1008);
		writel(r3,                          cam->yuv_a + 0x100c);
		writel(r4,                          cam->yuv_a + 0x1010);
		writel(slk_on ? r5 : (r5 & ~BIT(0)), cam->yuv_a + 0x1014); /* BIT(0)=DM_SL_EN */
		writel(ra[6],                       cam->yuv_a + 0x1018);
		writel((ra[7] & ~0x7fffU) | (n0 << 10) | (n1 << 5) | n2,
		       cam->yuv_a + 0x101c); /* DM_NR_STR */
		writel((nofst << 24) | (nofst << 16) | (nofst << 8) | (ra[8] & 0xffU),
		       cam->yuv_a + 0x1020); /* DM_NR_ACT */
		writel((ha << 27) | (h1 << 22) | (h2 << 17) | (h3 << 12) | (hi_rat << 8),
		       cam->yuv_a + 0x1024); /* DM_HF_STR */
		writel((lwb0 << 24) | (upb0 << 16) | (lwb1 << 8) | upb1,
		       cam->yuv_a + 0x1028); /* DM_HF_ACT1 */
		writel((lwb2 << 16) | (upb2 << 8) | r11_lo,
		       cam->yuv_a + 0x102c); /* DM_HF_ACT2 */
		writel(r12, cam->yuv_a + 0x1030);
		/* Exact DM_R1 */
		writel(ra[13] & ~BIT(10), cam->yuv_a + 0x1034); /* DM_P1_ACT (BIT(10)=0 required for color) */
		writel(0x0000000fU,       cam->yuv_a + 0x1038); /* hardcoded 0xf */
		writel(ra[14],      cam->yuv_a + 0x103c); /* DM_LR_RAT */
		writel(ra[15],      cam->yuv_a + 0x1040); /* DM_HFTD_CTL2 */
		writel(ra[16],      cam->yuv_a + 0x1044); /* DM_EST_CTL */
		writel(ra[17],      cam->yuv_a + 0x1048); /* DM_CD_CTL1 */
		writel(r18,         cam->yuv_a + 0x104c); /* DM_CD_CTL2 (DM_CD_SRC_BLD) */
		writel(ra[19],      cam->yuv_a + 0x1050); /* DM_INT_CTL */
		writel((ee_gn << 5) | ee_gn, cam->yuv_a + 0x1054); /* DM_EE */
		writel(ra[21],      cam->yuv_a + 0x1058); /* DM_SPARE_1 */
		writel(0x00000000U, cam->yuv_a + 0x105c); /* 0 */
		writel(ra[22],      cam->yuv_a + 0x1060); /* DM_LMT */
		writel(ra[23],      cam->yuv_a + 0x1064); /* DM_RCCC */
		/* Pass-1 DM_R1 inline 15-reg radial SLK (+0x1068..+0x10a0) */
		for (i = 0U; i < 15U; i++)
			writel(slk_regs[i], cam->yuv_a + 0x1068 + i * 4U);
	}
	writel((h << 16) | w, cam->yuv_a + 0x10a4);
	writel(0x00000000U,   cam->yuv_a + 0x10a8);
	writel((w - 1U) << 16, cam->yuv_a + 0x10ac);
	writel((h - 1U) << 16, cam->yuv_a + 0x10b0);
}

static void n1x_rebuild_ae_unmap_lut(struct n1x_cam_dev *cam)
{
	/*
	 * Build inverse lookup table mapping post-GGM_R1 user-toned 8-bit luma
	 * back to neutral baseline Curve 0 8-bit luma so Contrast (0..100, def=50),
	 * Brightness, Gamma, and Black Level run 100% in 10-bit GGM_R1 silicon
	 * without AE undoing them. At neutral defaults this is exact identity.
	 */
	u8 fwd[256];
	int y, m, best_y = 0;

	if (cam->brightness == 0 && cam->contrast == 50 &&
	    cam->black_level == 0 && cam->gamma_val == 100) {
		for (m = 0; m < 256; m++)
			cam->ae_unmap_lut[m] = (u8)m;
		return;
	}

	for (y = 0; y <= 255; y++) {
		u16 v10 = n1x_eval_user_tone_10bit(y * 4, cam->brightness, cam->contrast,
						   cam->black_level, cam->gamma_val);
		fwd[y] = (u8)((v10 + 2U) >> 2);
	}

	for (m = 0; m < 256; m++) {
		int best_err = 1000;

		for (y = best_y; y <= 255; y++) {
			int err = abs((int)fwd[y] - m);

			if (err <= best_err) {
				best_err = err;
				best_y = y;
			} else if ((int)fwd[y] > m) {
				break;
			}
		}
		cam->ae_unmap_lut[m] = (u8)best_y;
	}
}

static void n1x_rebuild_iggm_lut(struct n1x_cam_dev *cam)
{
	/*
	 * Build 256-entry 12-bit inverse-gamma LUT (0..4095) for
	 * Pass-2 TRAW IGGM_T1 (0x091c0..0x095bc, CTRL 0x095c0 = 0x01fffffeU) by
	 * inverting the active 10-bit Pass-1 GGM_R1 LUT on MTK's 3-zone IGGM X-axis:
	 * i = 0.. 63: y_in = i * 8
	 * i = 64..127: y_in = 512 + (i - 64) * 4
	 * i = 128..255: y_in = 768 + (i - 128) * 2
	 */
	u32 i, gi = 0U, prev = 0U;

	for (i = 0U; i < 256U; i++) {
		u32 y_in = (i < 64U) ? (i * 8U) :
			   ((i < 128U) ? (512U + (i - 64U) * 4U) :
					 (768U + (i - 128U) * 2U));
		u32 lin;

		while (gi < 255U && cam->ggm_lut[gi + 1U] < y_in)
			gi++;
		if (y_in <= cam->ggm_lut[0]) {
			lin = 0U;
		} else if (gi >= 255U) {
			u32 c0 = cam->ggm_lut[255];
			u32 span = (1023U > c0) ? (1023U - c0) : 1U;
			u32 d = min_t(u32, y_in - c0, span);

			lin = 4064U + (d * (4095U - 4064U) + (span >> 1)) / span;
		} else {
			u32 c0 = cam->ggm_lut[gi];
			u32 c1 = cam->ggm_lut[gi + 1U];
			u32 x0 = (gi < 128U) ? (gi * 8U) :
				 ((gi < 192U) ? (1024U + (gi - 128U) * 16U) :
						(2048U + (gi - 192U) * 32U));
			u32 gi1 = gi + 1U;
			u32 x1 = (gi1 < 128U) ? (gi1 * 8U) :
				 ((gi1 < 192U) ? (1024U + (gi1 - 128U) * 16U) :
						 (2048U + (gi1 - 192U) * 32U));

			if (c1 <= c0)
				lin = x0;
			else
				lin = x0 + ((y_in - c0) * (x1 - x0) + ((c1 - c0) >> 1)) / (c1 - c0);
		}
		if (lin < prev)
			lin = prev;
		if (lin > 4095U)
			lin = 4095U;
		cam->iggm_lut[i] = lin;
		prev = lin;
	}
	cam->iggm_valid = true;
}

static void n1x_hw_isp_write_ggm_lut(struct n1x_cam_dev *cam)
{
	/*
	 * Hardware GGM_R1 (YUV_A + 0x11c0..0x15bc):
	 * - OV08X40 256-entry 10-bit Curve 0 (0..1020) from
	 * OV08X40 10-bit tone curve feeding
	 * 10-bit G2C_R1 -> C40_R1 -> DRZ -> PAK_R5/R6 (0x000c0000, >>2 -> 8-bit NV12).
	 * - At neutral defaults (Contrast=50, Brightness=0, BL=0, Gamma=100),
	 * writes n1x_ov08x40_ggm_curve0[256] bit-for-bit untouched.
	 */
	u32 prev = 0;
	u32 gi;

	n1x_rebuild_ae_unmap_lut(cam);
	for (gi = 0; gi < 256U; gi++) {
		u32 v = n1x_eval_user_tone_10bit(n1x_ov08x40_ggm_curve0[gi],
						 cam->brightness, cam->contrast,
						 cam->black_level, cam->gamma_val);

		if (gi > 0U) {
			if (v < prev)
				v = prev;
			if (v > prev + 31U)
				v = prev + 31U;
		}
		if (v > 1020U)
			v = 1020U;
		cam->ggm_lut[gi] = (u16)v;
		if (cam->yuv_a && cam->hw_isp_powered)
			writel(v & 0x3ffU, cam->yuv_a + 0x11c0 + gi * 4U);
		prev = v;
	}
	n1x_rebuild_iggm_lut(cam);
}

static void n1x_hw_isp_update_g2c(struct n1x_cam_dev *cam)
{
	/*
	 * Hardware G2C_R1 (YUV_A + 0x1600..0x1614):
	 * - BT.601 full-range 10-bit RGB -> YUV matrix
	 * with ISP8 pipeline Saturation [0..100, default=50]
	 * (50 = neutral 0x075607aa / 0x0100 / 0x072a0100 / 0x07d6).
	 * - Exact zero-row-sum U and V rows guarantee neutral grays stay
	 * strictly achromatic (U=128, V=128) at every saturation setting.
	 */
	s32 sat = clamp_t(s32, cam->saturation, 0, 100);
	s32 u_r = (-86 * sat) / 50;
	s32 u_g = (-170 * sat) / 50;
	s32 u_b = -(u_r + u_g);
	s32 v_r = (256 * sat) / 50;
	s32 v_g = (-214 * sat) / 50;
	s32 v_b = -(v_r + v_g);

	if (!cam->yuv_a || !cam->hw_isp_powered)
		return;

	writel(0x012d0099U, cam->yuv_a + 0x1600);
	writel(0x0000003aU, cam->yuv_a + 0x1604);
	writel(((u32)(u_g & 0x7ff) << 16) | (u32)(u_r & 0x7ff), cam->yuv_a + 0x1608);
	writel((u32)(u_b & 0x7ff),                              cam->yuv_a + 0x160c);
	writel(((u32)(v_g & 0x7ff) << 16) | (u32)(v_r & 0x7ff), cam->yuv_a + 0x1610);
	writel((u32)(v_b & 0x7ff),                              cam->yuv_a + 0x1614);
}

static void n1x_split_phase_s64(s64 ph, u32 shift, u32 *out_int, u32 *out_sub)
{
	s64 unit = 1LL << shift;
	s64 mask = unit - 1LL;

	if (ph >= 0) {
		*out_int = (u32)(ph >> shift);
		*out_sub = (u32)(ph & mask);
	} else {
		s64 n = (mask - ph) >> shift;

		*out_int = (u32)(-(s32)n);
		*out_sub = (u32)(ph + (n << shift));
	}
}

static void n1x_hw_isp_update_drz(struct n1x_cam_dev *cam)
{
	/*
	 * Hardware DRZS8T_R2 (YUV_A + 0x4100, 8-tap polyphase Luma resizer, Q15
	 * step) + DRZH2N_R3 (YUV_A + 0x4300, 4:2:0 Chroma resizer, Q20 inverse
	 * step) feeding PAK_R5/R6 -> YUVO_R3/YUVBO_R3, matching hardware
	 * YUVO_R3 resizer (MOD4_EN = 0x12):
	 * - Performs aspect-ratio center crop (16:10 -> 16:9 / 4:3 / 16:10),
	 * live optical-center Zoom up to 1:1 sensor pixels, and 8-tap
	 * polyphase anti-aliased downscaling directly to (fmt.width,
	 * fmt.height) in YUV_A silicon at 0.00% CPU.
	 * - DRZS8T_R2 / DRZH2N_R3 are strict hardware down-resizers
	 * (crop_w >= out_w && crop_h >= out_h); any residual digital zoom
	 * beyond 1:1 sensor pixels (want_w < out_w) is applied via
	 * cam->sw_zoom_q8 (> 256) center-crop bilinear interpolation.
	 */
	u32 in_w = cam->raw_w;
	u32 in_h = cam->raw_h;
	u32 out_w = cam->p1_w ? cam->p1_w : cam->fmt.width;
	u32 out_h = cam->p1_h ? cam->p1_h : cam->fmt.height;
	u32 zoom = (u32)clamp_t(s32, cam->zoom_abs, 100, 400);
	u32 base_w = in_w, base_h = in_h;
	u32 want_w, want_h, crop_w, crop_h, crop_x, crop_y;
	u32 h_step, v_step, h_tbl, v_tbl, h_int, h_sub, v_int, v_sub;
	u32 ch_step, cv_step, tap, ch_int, ch_sub, cv_int, cv_sub;
	s64 diff_h, diff_v, ph_h, ph_v, cdiff_h, cdiff_v, cph_h, cph_v;

	if (!cam->yuv_a || !cam->hw_isp_powered || !out_w || !out_h)
		return;

	if (out_w * in_h > out_h * in_w)
		base_h = ((in_w * out_h) / out_w) & ~1U;
	else if (out_w * in_h < out_h * in_w)
		base_w = ((in_h * out_w) / out_h) & ~1U;

	want_w = clamp_t(u32, ((base_w * 100U) / zoom) & ~1U, 64U, in_w);
	want_h = clamp_t(u32, ((base_h * 100U) / zoom) & ~1U, 64U, in_h);
	if (want_w >= out_w && want_h >= out_h) {
		crop_w = want_w;
		crop_h = want_h;
		cam->sw_zoom_q8 = 256U;
	} else {
		crop_w = min_t(u32, out_w, in_w);
		crop_h = min_t(u32, out_h, in_h);
		cam->sw_zoom_q8 = clamp_t(u32,
					  (crop_w * 256U + (want_w >> 1)) / max_t(u32, want_w, 1U),
					  256U, 1024U);
	}
	crop_x = ((in_w - crop_w) >> 1) & ~1U;
	crop_y = ((in_h - crop_h) >> 1) & ~1U;

	/* DRZS8T_R2 (YUV_A + 0x4100): Luma 8-tap polyphase scaler (Q15 step) */
	h_step = (u32)div_u64((u64)crop_w * 32768ULL + (out_w >> 1), out_w);
	v_step = (u32)div_u64((u64)crop_h * 32768ULL + (out_h >> 1), out_h);
	h_tbl = (crop_w == out_w) ? 31U :
		(u32)clamp_t(s64, (5120LL - div_s64((s64)out_w * 5120LL + (crop_w >> 1),
						    crop_w) + 64LL) >> 7, 0LL, 30LL);
	v_tbl = (crop_h == out_h) ? 31U :
		(u32)clamp_t(s64, (5120LL - div_s64((s64)out_h * 5120LL + (crop_h >> 1),
						    crop_h) + 64LL) >> 7, 0LL, 30LL);
	diff_h = ((s64)crop_w << 15) - (s64)(out_w - 1U) * (s64)h_step - 32768LL;
	ph_h = ((diff_h >= 0) ? ((diff_h + 1) >> 1) : -((1 - diff_h) >> 1)) +
	       ((s64)crop_x << 15);
	diff_v = ((s64)crop_h << 15) - (s64)(out_h - 1U) * (s64)v_step - 32768LL;
	ph_v = ((diff_v >= 0) ? ((diff_v + 1) >> 1) : -((1 - diff_v) >> 1)) +
	       ((s64)crop_y << 15);
	n1x_split_phase_s64(ph_h, 15U, &h_int, &h_sub);
	n1x_split_phase_s64(ph_v, 15U, &v_int, &v_sub);

	writel(((v_tbl & 0x1fU) << 24) | ((h_tbl & 0x1fU) << 16), cam->yuv_a + 0x4100);
	writel((in_h << 16) | in_w,   cam->yuv_a + 0x4104);
	writel((out_h << 16) | out_w, cam->yuv_a + 0x4108);
	writel(h_step,                cam->yuv_a + 0x410c);
	writel(v_step,                cam->yuv_a + 0x4110);
	writel(h_int,                 cam->yuv_a + 0x4114);
	writel(h_sub,                 cam->yuv_a + 0x4118);
	writel(v_int,                 cam->yuv_a + 0x411c);
	writel(v_sub,                 cam->yuv_a + 0x4120);

	/* DRZH2N_R3 (YUV_A + 0x4300, OPS): 4:2:0 Chroma resizer (Q20 inv step) */
	ch_step = (u32)div_u64((u64)out_w * 1048576ULL + (crop_w >> 1), crop_w);
	cv_step = (u32)div_u64((u64)out_h * 1048576ULL + (crop_h >> 1), crop_h);
	tap = (crop_w == out_w && crop_h == out_h) ? 0x00050507U : 0x00020207U;
	cdiff_h = (s64)(crop_w - 1U) * (s64)ch_step - (s64)(out_w - 1U) * 1048576LL;
	cph_h = ((cdiff_h >= 0) ? ((cdiff_h + 2) >> 2) : -((2 - cdiff_h) >> 2)) +
		(((s64)crop_x * (s64)ch_step + 1) >> 1);
	cdiff_v = (s64)(crop_h - 1U) * (s64)cv_step - (s64)(out_h - 1U) * 1048576LL;
	cph_v = ((cdiff_v >= 0) ? ((cdiff_v + 2) >> 2) : -((2 - cdiff_v) >> 2)) +
		((1048578LL - (s64)cv_step) >> 2) +
		(((s64)crop_y * (s64)cv_step + 1) >> 1);
	n1x_split_phase_s64(cph_h, 20U, &ch_int, &ch_sub);
	n1x_split_phase_s64(cph_v, 20U, &cv_int, &cv_sub);

	writel(tap,                   cam->yuv_a + 0x4300);
	writel(0x00000000U,           cam->yuv_a + 0x4304);
	writel((in_h << 16) | in_w,   cam->yuv_a + 0x4308);
	writel((out_h << 16) | out_w, cam->yuv_a + 0x430c);
	writel(ch_int,                cam->yuv_a + 0x4310);
	writel(ch_sub,                cam->yuv_a + 0x4314);
	writel(cv_int,                cam->yuv_a + 0x4318);
	writel(cv_sub,                cam->yuv_a + 0x431c);
	writel(0x00000000U,           cam->yuv_a + 0x4320);
	writel(0x00000000U,           cam->yuv_a + 0x4330);
	writel(0x00000000U,           cam->yuv_a + 0x4344);
	writel(0x00000000U,           cam->yuv_a + 0x4348);
	writel(ch_step,               cam->yuv_a + 0x434c);
	writel(cv_step,               cam->yuv_a + 0x4350);
	writel(0x00000000U,           cam->yuv_a + 0x4358);
	writel(0x00000000U,           cam->yuv_a + 0x435c);
	writel(0x00000000U,           cam->yuv_a + 0x4360);
}

static void n1x_hw_isp_update_obc(struct n1x_cam_dev *cam)
{
	/*
	 * OBC_R1 (RAW_A + 0x2000) — OBC_R1 from OV08X40
	 * table (FHD profile K profile , ISO 100..6400
	 * 100..6400). Q12 negative offsets (-262144..-262656) are linearly
	 * interpolated per channel (R, Gr, Gb, B) and converted to 14-bit OBC
	 * pedestal ped14 = (ofst_q12 + 128) >> 8 (1024..1026), with matching
	 * per-channel OBC_GAIN_RB / OBC_GAIN_G.
	 */
	static const u32 n1x_obc_q12[2][4][8] = {
		{ /* Profile 0: FHD profile (table */
			{ 262144U, 262246U, 262349U, 262656U, 262144U, 262144U, 262656U, 262502U }, /* R */
			{ 262349U, 262554U, 262554U, 262656U, 262144U, 262144U, 262144U, 262400U }, /* Gr */
			{ 262349U, 262554U, 262554U, 262656U, 262144U, 262144U, 262144U, 262400U }, /* Gb */
			{ 262144U, 262246U, 262349U, 262656U, 262144U, 262144U, 262656U, 262528U }, /* B */
		},
		{ /* Profile 1: 4K profile (table */
			{ 262144U, 262246U, 262349U, 262656U, 262144U, 262144U, 262656U, 262502U }, /* R */
			{ 262349U, 262554U, 262554U, 262656U, 262144U, 262144U, 262144U, 262374U }, /* Gr */
			{ 262349U, 262554U, 262554U, 262656U, 262144U, 262144U, 262144U, 262374U }, /* Gb */
			{ 262144U, 262246U, 262349U, 262656U, 262144U, 262144U, 262656U, 262451U }, /* B */
		},
	};
	u32 prof = n1x_isp_profile(cam);
	u32 lo, hi, w_q8, c;
	u32 ped14[4], off[4], gain[4];

	if (!cam->raw_a || !cam->hw_isp_powered)
		return;

	n1x_iso_interp_pos(n1x_calc_true_iso(cam), &lo, &hi, &w_q8);
	for (c = 0U; c < 4U; c++) {
		u32 q12 = n1x_lerp_u32(n1x_obc_q12[prof][c][lo],
				       n1x_obc_q12[prof][c][hi], w_q8);
		u32 den;

		ped14[c] = (q12 + 128U) >> 8;
		off[c]   = (0x10000000U - ped14[c]) & 0x0fffffffU;
		den      = max_t(u32, 16368U - ped14[c], 1U);
		gain[c]  = ((16368U * 512U + (den >> 1)) / den) & 0xfffU;
	}

	writel(0x00000000U,                  cam->raw_a + 0x2000); /* OBC_CTL */
	writel(off[0],                       cam->raw_a + 0x2024); /* OBC_OFFSET_R */
	writel(off[1],                       cam->raw_a + 0x2028); /* OBC_OFFSET_GR */
	writel(off[2],                       cam->raw_a + 0x202c); /* OBC_OFFSET_GB */
	writel(off[3],                       cam->raw_a + 0x2030); /* OBC_OFFSET_B */
	writel(0x00000000U,                  cam->raw_a + 0x2034); /* OBC_OFFSET_W */
	writel(0x00ffffffU,                  cam->raw_a + 0x2040); /* OBC_CLIP_MAX */
	writel(0x00000000U,                  cam->raw_a + 0x2044); /* OBC_CLIP_MIN (clamp neg->0 for AA_R1) */
	writel((gain[3] << 12) | gain[0],    cam->raw_a + 0x2048); /* OBC_GAIN_RB */
	writel((gain[2] << 12) | gain[1],    cam->raw_a + 0x204c); /* OBC_GAIN_G */
	writel((cam->raw_w - 1U) << 16,      cam->raw_a + 0x2050); /* OBC_ACT_WIN_X */
	writel((cam->raw_h - 1U) << 16,      cam->raw_a + 0x2054); /* OBC_ACT_WIN_Y */
	writel(0x00000000U,                  cam->raw_a + 0x2058);
	writel(0x00000000U,                  cam->raw_a + 0x205c);
	writel(0x00000000U,                  cam->raw_a + 0x2060);
}

static void n1x_hw_isp_update_wb(struct n1x_cam_dev *cam)
{
	/*
	 * Hardware WB_R1 (RAW_A + 0x31c0, MOD3_EN BIT(4)) AFTER LSC_R1:
	 * WB_R1 register layout:
	 * +0x00 (0x31c0): (G_gain << 16) | B_gain (unity = 512 = 0x200)
	 * +0x04 (0x31c4): (R_gain << 16) | G_gain
	 * +0x08 (0x31c8): clip & 0xffffff (0x00ffffff)
	 * +0x0c (0x31cc): multi_en = 0
	 * +0x10 (0x31d0): 0
	 */
	u32 wb_r = clamp_t(u32, cam->wb_r_q9 ? cam->wb_r_q9 : 920U, 256U, 2560U);
	u32 wb_b = clamp_t(u32, cam->wb_b_q9 ? cam->wb_b_q9 : 836U, 256U, 2560U);
	u32 wb_g = 512U;

	if (!cam->raw_a || !cam->hw_isp_powered)
		return;

	if (cam->test_pattern == 2) {
		wb_r = 512U;
		wb_b = 512U;
	}

	writel((wb_g << 16) | (wb_b & 0xffffU), cam->raw_a + 0x31c0);
	writel(((wb_r & 0xffffU) << 16) | wb_g, cam->raw_a + 0x31c4);
	writel(0x00ffffffU, cam->raw_a + 0x31c8);
	writel(0x00000000U, cam->raw_a + 0x31cc);
	writel(0x00000000U, cam->raw_a + 0x31d0);
}

static void n1x_hw_isp_update_dgn(struct n1x_cam_dev *cam)
{
	/*
	 * DGN_R1 (RAW_A + 0x3080..0x3094): behavior
	 * : ALL 4 Bayer channels receive the SAME
	 * scalar digital gain (NO white balance here — WB runs in WB_R1 at
	 * RAW_A + 0x31c0 AFTER LSC_R1!).
	 */
	u32 dg_q12 = clamp_t(u32, cam->cur_dgain_q12 ? cam->cur_dgain_q12 :
			     ((cam->cur_dgain ? cam->cur_dgain : 256U) << 4),
			     4096U, 32768U);
	u32 dgn_val = (u32)(((u64)N1X_DGN_BASE_G * dg_q12) >> 12);

	if (dgn_val > 0x1fffffU)
		dgn_val = 0x1fffffU;

	if (!cam->raw_a || !cam->hw_isp_powered)
		return;

	writel(dgn_val, cam->raw_a + 0x3080); /* B */
	writel(dgn_val, cam->raw_a + 0x3084); /* Gb */
	writel(dgn_val, cam->raw_a + 0x3088); /* Gr */
	writel(dgn_val, cam->raw_a + 0x308c); /* R */
	writel(0x00000000U, cam->raw_a + 0x3090); /* DGN_LINK / shift = 0 */
	writel(0x00000000U, cam->raw_a + 0x3094);

	n1x_hw_isp_update_wb(cam);
}

static void n1x_hw_isp_update_ccm(struct n1x_cam_dev *cam)
{
	/*
	 * Pure 3x3 5-Illuminant Spectral Color Correction Matrix (Q9, 512 = 1.000)
	 * for OV08X40 across CT0 (2300 K) .. CT4 (6500 K D65).
	 * White Balance is applied upstream in 4-channel linear Bayer DGN_R1, so every
	 * row of CCM_R1 preserves exact neutral white (row_sum == 512).
	 */
	static const s32 ccm_ov08x40_5ct[5][3][3] = {
		/* CT0: ~2300 K Horizon / Warm Candle */
		{
			{  513,  151, -152 },
			{ -180,  761,  -69 },
			{ -152, -468, 1132 },
		},
		/* CT1: ~2850 K Tungsten / Warm Lamp */
		{
			{  513,   54,  -55 },
			{ -173,  746,  -61 },
			{ -111, -340,  963 },
		},
		/* CT2: ~3750 K Indoor Warm-White LED */
		{
			{  576,   10,  -74 },
			{ -139,  710,  -59 },
			{  -59, -135,  706 },
		},
		/* CT3: ~5100 K Cool-White LED / D50 */
		{
			{  781, -242,  -27 },
			{ -151,  684,  -21 },
			{  -36, -164,  712 },
		},
		/* CT4: ~6500 K D65 Daylight */
		{
			{  691, -114,  -65 },
			{  -78,  731, -141 },
			{   -8, -185,  705 },
		},
	};
	s32 m[3][3];
	s32 s = clamp_t(s32, cam->ccm_strength, 0, 100);
	s32 t = clamp_t(s32, (s32)cam->cur_t_cct, 0, 400);
	s32 seg = min_t(s32, t / 100, 3);
	s32 frac = t - seg * 100;
	s32 max_pos = 512;
	int row, col;

	if (!cam->yuv_a || !cam->hw_isp_powered)
		return;
	/*
	 * 5-illuminant CCM_R1 uses the
	 * 5-CT matrices (CT0..CT4) at full 100% strength across all ISO/LV levels
	 * without low-light desaturation.
	 */

	for (row = 0; row < 3; row++) {
		s32 row_sum = 0;
		s32 ref_sum = 0;
		s32 pos_sum = 0;

		for (col = 0; col < 3; col++) {
			s32 c0 = ccm_ov08x40_5ct[seg][row][col];
			s32 c1 = ccm_ov08x40_5ct[seg + 1][row][col];
			s32 ref = c0 + ((c1 - c0) * frac) / 100;
			s32 ident = (row == col) ? 512 : 0;
			s32 val = ident + ((ref - ident) * s) / 100;

			cam->ccm_ref[row][col] = (s16)clamp_t(s32, ref, -2048, 2047);
			ref_sum += cam->ccm_ref[row][col];
			m[row][col] = clamp_t(s32, val, -2048, 2047);
			row_sum += m[row][col];
		}
		/* Enforce exact row_sum == 512 after integer division rounding */
		cam->ccm_ref[row][row] += (s16)(512 - ref_sum);
		m[row][row] += (512 - row_sum);
		for (col = 0; col < 3; col++) {
			if (m[row][col] > 0)
				pos_sum += m[row][col];
		}
		if (pos_sum > max_pos)
			max_pos = pos_sum;
	}
	cam->ccm_pos_max = (u32)max_pos;

	/* CCM_R1 uses 13-bit signed 2's complement Q9 values (0x200 = +1.0, mask 0x1fff) */
	writel((u32)(m[0][0] & 0x1fff) | ((u32)(m[0][1] & 0x1fff) << 16), cam->yuv_a + 0x1140);
	writel((u32)(m[0][2] & 0x1fff),                                  cam->yuv_a + 0x1144);
	writel((u32)(m[1][0] & 0x1fff) | ((u32)(m[1][1] & 0x1fff) << 16), cam->yuv_a + 0x1148);
	writel((u32)(m[1][2] & 0x1fff),                                  cam->yuv_a + 0x114c);
	writel((u32)(m[2][0] & 0x1fff) | ((u32)(m[2][1] & 0x1fff) << 16), cam->yuv_a + 0x1150);
	writel((u32)(m[2][2] & 0x1fff),                                  cam->yuv_a + 0x1154);
	/* CCM_CFC_CTRL1..3 output clamp : 0x1fff0000 */
	writel(0x1fff0000U, cam->yuv_a + 0x115c);
	writel(0x1fff0000U, cam->yuv_a + 0x1160);
	writel(0x1fff0000U, cam->yuv_a + 0x1164);
	writel(0x1fff0000U, cam->yuv_a + 0x1168);
	writel(0x1fff0000U, cam->yuv_a + 0x116c);
}

#define N1X_YUVO_R3_DONE_MASK	0x00000003U /* YUV_A PASS1_DONE | SW_PASS1_DONE */

static void n1x_hw_isp_init_wdma_fifo(void __iomem *ch_base)
{
	u32 fifo = readl(ch_base + 0x20) & 0xfffU;
	u32 p2, p4, p6, p8;

	if (!fifo || fifo > 0x800U)
		fifo = 0x200U;
	p2 = (fifo * 2U) / 10U;
	p4 = (fifo * 4U) / 10U;
	p6 = (fifo * 6U) / 10U;
	p8 = (fifo * 8U) / 10U;

	writel(0x10000000U | fifo,                     ch_base + 0x20);
	writel(0x10000000U | (p4 << 16) | p2,          ch_base + 0x24);
	writel(0x10000000U | (p8 << 16) | p6,          ch_base + 0x28);
	writel(0x80000000U | ((fifo + p2) << 16) | fifo, ch_base + 0x2c);
	writel(0x80000000U | (p2 << 16),               ch_base + 0x30);
}

static void n1x_hw_isp_set_dma_buf(struct n1x_cam_dev *cam, int idx)
{
	dma_addr_t y_dma = cam->raw_dma[idx];
	u32 pw = cam->p1_w ? cam->p1_w : cam->fmt.width;
	u32 ph = cam->p1_h ? cam->p1_h : cam->fmt.height;
	u32 stride = cam->p1_10b ? ALIGN((pw * 5U) / 4U, 16U) : pw;
	dma_addr_t uv_dma = y_dma + (dma_addr_t)stride * ph;

	writel(lower_32_bits(y_dma),  cam->yuv_dma + 0x12c0);
	writel(upper_32_bits(y_dma),  cam->yuv_dma + 0x12c4);
	writel(lower_32_bits(uv_dma), cam->yuv_dma + 0x1370);
	writel(upper_32_bits(uv_dma), cam->yuv_dma + 0x1374);
}

static noinline int n1x_hw_isp_start(struct n1x_cam_dev *cam)
{
	u32 omux6 = 6;
	u32 aid_sid[2] = { 0x00000001U, 0x00000000U }; /* BIT(0) = CAM_SUBA SMMU SID */
	u32 w = cam->raw_w;
	u32 h = cam->raw_h;
	u32 out_w = cam->p1_w ? cam->p1_w : cam->fmt.width;
	u32 out_h = cam->p1_h ? cam->p1_h : cam->fmt.height;
	bool lsc_on = cam->lsc_avail && cam->raw_dma_io;
	u32 off;
	int ret;

	ret = n1x_hw_isp_power_on(cam);
	if (ret)
		return ret;

	/* Enable OUTMUX6 CG + RAW_A SMMU StreamID via CCU */
	ccu_ipc_send(cam, 4, 0x83, &omux6, 4);
	ccu_ipc_send(cam, 2, 4, aid_sid, sizeof(aid_sid));

	/* Route ASYNC0 -> OUTMUX6 (RAW_A) */
	writel(0x00000001U, cam->outmux6 + 0x34);
	udelay(10);
	writel(0x00000000U, cam->outmux6 + 0x34);
	writel(0x00000000U, cam->outmux6 + 0x00);
	writel(0x00000002U, cam->outmux6 + 0x04);
	writel(0x00000000U, cam->outmux6 + 0x08);
	writel(0x00000000U, cam->outmux6_in + 0x08);
	writel(0x001f0000U, cam->outmux6 + 0x0c);
	writel(0x001f0000U, cam->outmux6_in + 0x0c);
	writel(0x00000000U, cam->outmux6 + 0x10);
	writel(0x00000000U, cam->outmux6_in + 0x10);
	writel(0x002B0001U, cam->outmux6 + 0x80);
	writel((((h + 2) - 1) << 16) | (w - 1), cam->outmux6 + 0x84);
	writel(0x00000001U, cam->outmux6 + 0x00);
	writel(readl(cam->outmux6 + 0x20) | BIT(28), cam->outmux6 + 0x20);
	writel(0x00000000U, cam->outmux6 + 0x1c);
	writel(0x00000000U, cam->outmux6 + 0x2c);
	wmb();
	udelay(5);
	writel(0x00000001U, cam->outmux6 + 0x1c);
	writel(0x00000001U, cam->outmux6 + 0x2c);
	wmb();
	msleep(30);

	/* Soft reset RAW_A */
	writel(0x00000000U, cam->raw_a + 0x0430);
	writel(0x00000001U, cam->raw_a + 0x0430);
	udelay(10);
	writel(0x00000004U, cam->raw_a + 0x0430);
	udelay(10);
	writel(0x00000000U, cam->raw_a + 0x0430);
	udelay(10);

	/* Configure RAW_A: TG_R1 -> SEP_R1 -> OBC_R1 -> BPC_R1 -> RCNC_R18 -> DGN_R1 -> [NDG_R1 + LSC_R1 + LSCI_R1] -> RMS_A */
	writel(0x0000000bU, cam->raw_a + 0x0000); /* TG_R1 | SEP_R1 | RCNC_R18 */
	writel((cam->bpc_en ? 0x00008000U : 0x00000000U) | 0x00000001U, cam->raw_a + 0x0004); /* OBC_R1 | [BPC_R1] */
	writel(0x00000012U | (lsc_on ? 0x0000000cU : 0x00000000U), cam->raw_a + 0x0008); /* DGN_R1 | [NDG_R1 | LSC_R1] | WB_R1 */
	writel(0x00000000U, cam->raw_a + 0x000c);
	writel(0x00000000U, cam->raw_a + 0x0010);
	writel(0x00000000U, cam->raw_a + 0x0014);
	writel(0x00000000U, cam->raw_a + 0x0018);
	writel(0x00000000U, cam->raw_a + 0x001c);
	writel(0x00000000U, cam->raw_a + 0x0020);
	writel(lsc_on ? 0x00200000U : 0x00000000U, cam->raw_a + 0x0024); /* CAMCTL_MOD6_EN: [LSCI_R1] */
	writel(0x00000000U, cam->raw_a + 0x0028); /* CAMCTL_MOD7_EN: no RAW WDMA */
	writel(0x00000000U, cam->raw_a + 0x002c);
	for (off = 0x0040; off <= 0x006c; off += 4) {
		writel(0x00000000U, cam->raw_a + off);
		writel(0x00000000U, cam->rms_a + off);
		writel(0x00000000U, cam->yuv_a + off);
	}
	writel(0x00000000U, cam->raw_a + 0x0080);
	writel(0x00000000U, cam->raw_a + 0x0084);
	writel(0x00000001U, cam->raw_a + 0x0090); /* TG_FMT=RAW10, PIX_ (BGGR) */
	writel(0x0000003fU, cam->raw_a + 0x0094); /* TG/RAW_SEL/SEPI=8-pix, SEPO+=1-pix */
	writel(0x00000040U, cam->raw_a + 0x0098); /* CAMCTL_FMT3 BIT(6)=1 */
	writel(0x00000000U, cam->raw_a + 0x010c);
	writel(0x00000000U, cam->raw_a + 0x0128); /* WFBC_EN = 0 */
	writel(0x00000000U, cam->raw_a + 0x0400);
	writel(0x00000001U, cam->raw_a + 0x0440); /* Enable RAW_A -> RMS_A -> YUV_A bridge */
	writel(0x00000000U, cam->raw_a + 0x0500);
	writel(0x00002020U, cam->raw_a + 0x0810); /* OTF TG_R1 SOF RDMA auto-trigger (LSCI_R1) */
	writel(0x00000000U, cam->raw_a + 0x1000);
	writel(0x000014c4U, cam->raw_a + 0x1300); /* SEP_R1 */
	writel((w - 1) << 16, cam->raw_a + 0x1304);
	writel(h, cam->raw_a + 0x1308);
	writel(0x00007070U, cam->raw_a + 0x1400); /* RCNC_R18 */
	writel(0x00000000U, cam->raw_a + 0x1404);
	writel(0x00000000U, cam->raw_a + 0x1408);
	writel(0x00000000U, cam->raw_a + 0x140c);
	writel(0x00000000U, cam->raw_a + 0x1410);
	writel(0x0001100aU, cam->raw_a + 0x1414); /* RCNC_R18: 10-bit -> 16-bit (zero highlight wrap!) */

	/* Hardware OBC_R1 (RAW_A + 0x2000): ISO-interpolated per-channel optical black subtraction */
	n1x_hw_isp_update_obc(cam);

	/* BPC_R1 + BPC_CT (RAW_A + 0x2680): Full OV08X40 78-word BPC + CT */
	n1x_hw_isp_update_bpc(cam);

	/* RNR_R1 (RAW_A + 0x2800): 5-tier VST/IVST raw noise reduction */
	n1x_hw_isp_update_rnr(cam);

	/* HLR_R1 (RAW_A + 0x3280): OV08X40 highlight recovery */
	n1x_hw_isp_update_hlr(cam);

	/* LTM_R1 (RAW_A + 0x6000) + LTMTC_R1 (RAW_A + 0x14000): Local tone mapping */
	cam->ltm_curve_valid = false;
	cam->hw_ltm_dirty = false;
	n1x_hw_isp_update_ltm(cam, NULL, 4095U);

	/* LTMS_R1 (RAW_A + 0x5000) + QBIN_R4/R5 + LTMSGO_R1/LTMSBO_R1 stats DMA */
	n1x_hw_isp_init_ltms(cam);

	/* AA_R1 (RAW_A + 0x5840) + QBIN0/8 + AAO_R1 linear 3A stats DMA */
	n1x_hw_isp_init_aa(cam);

	/* FLK_R1 (RAW_A + 0x36c0) + QBIN2 + FLKO_R1 50/60 Hz flicker stats DMA */
	n1x_hw_isp_init_flk(cam);

	cam->tnr_valid = false;
	cam->tnr_reset_frames = 0U;
	cam->face_conf = 0;
	cam->face_skin_ymax = 0;
	cam->skin_ema_q4 = 0;
	memset(cam->zone_boost_q8, 0, sizeof(cam->zone_boost_q8));
	cam->hw_ccm_dirty = false;
	cam->hw_dgn_dirty = false;
	cam->hw_obc_dirty = false;
	cam->hw_ggm_dirty = false;
	cam->hw_g2c_dirty = false;
	cam->hw_bpc_dirty = false;
	cam->hw_rnr_dirty = false;
	cam->hw_dm_dirty = false;
	cam->hw_lsc_dirty = false;
	cam->hw_drz_dirty = false;

	/* Configure RMS_A: SEP_R2 (1-pix pass-through) */
	writel(0x00000010U, cam->rms_a + 0x0000);
	writel(0x00000000U, cam->rms_a + 0x000c);
	writel(0x00000000U, cam->rms_a + 0x0080);
	writel(0x00000000U, cam->rms_a + 0x0094);
	writel(0x000002c0U, cam->rms_a + 0x1140);
	writel((w - 1) << 16, cam->rms_a + 0x1144);
	writel(0x02120000U | h, cam->rms_a + 0x1148);

	/* Configure YUV_A: DM_R1 -> CCM_R1 -> GGM_R1 -> G2C_R1 -> C40_R1 -> PLNW_R2 -> DRZS8T_R2/DRZH2N_R3 -> PAK_R5/R6 -> YUVO_R3/YUVBO_R3 */
	writel(0x0000007dU, cam->yuv_a + 0x0000); /* DM|CCM1|GGM1|G2C1|C40|PLNW2 */
	writel(0x00000012U, cam->yuv_a + 0x000c); /* DRZS8T_R2 | DRZH2N_R3 (YUVO_R3 branch) */
	writel(0x000c0000U, cam->yuv_a + 0x0010); /* PAK_R5 | PAK_R6 */
	writel(0x000000c0U, cam->yuv_a + 0x0028); /* YUVO_R3 | YUVBO_R3 */
	writel(0x00000030U, cam->yuv_a + 0x0080); /* CAMCTL2_SEL = 0x30 */
	writel(0x00000000U, cam->yuv_a + 0x0084);
	writel(0x00000001U, cam->yuv_a + 0x0090); /* PIX_ (BGGR) */
	writel(0x00000000U, cam->yuv_a + 0x0094); /* 1-pix */
	writel(cam->p1_10b ? 0x00210000U : 0x00010000U, cam->yuv_a + 0x0098); /* YUVO_R3_FMT = 10-bit U02A (0x21) or 8-bit NV12 (0x01) */
	writel(0x00000000U, cam->yuv_a + 0x009c);
	writel(0x00000000U, cam->yuv_a + 0x00a0);
	writel(0x00000000U, cam->yuv_a + 0x0128); /* WFBC_EN = 0 */
	writel(0x00004000U, cam->yuv_a + 0x0810);

	/* DM_R1: Full 8-ISO-tier OV08X40 demosaic + Spatial NR + 2D Edge Sharpening */
	for (off = 0x1068; off <= 0x109c; off += 4)
		writel(0x00000000U, cam->yuv_a + off);
	n1x_hw_isp_update_dm(cam);

	/* Initialize WB gains, 5-illuminant CCM_R1, DGN_R1, LSC_R1/LSCI_R1, and 10-bit GGM_R1 */
	if (cam->awb_auto) {
		if (!cam->wb_r_q9 || !cam->wb_b_q9) {
			/* OV08X40 AWB D65 default (920, 512, 836) */
			cam->wb_r_q9 = 920U;
			cam->wb_b_q9 = 836U;
		}
	} else {
		cam->wb_r_q9 = (u32)cam->red_balance;
		cam->wb_b_q9 = (u32)cam->blue_balance;
	}
	cam->cur_t_cct = n1x_wb_to_cct_blend(cam->wb_r_q9, cam->wb_b_q9);
	n1x_hw_isp_update_ccm(cam);
	writel(0x00000009U, cam->yuv_a + 0x1158);
	n1x_hw_isp_update_dgn(cam);
	if (lsc_on)
		n1x_hw_isp_init_lsc(cam);

	writel(0x000f07feU, cam->yuv_a + 0x15c0); /* GGM_LNR=0 (use hardware LUT) */
	writel(0x00000000U, cam->yuv_a + 0x15c4);
	writel(0x00000000U, cam->yuv_a + 0x15c8);
	writel(0x00000000U, cam->yuv_a + 0x15cc);
	n1x_hw_isp_write_ggm_lut(cam);
	cam->hw_ggm_dirty = false;

	/* G2C_R1: BT.601 full-range RGB->YUV matrix + hardware Saturation */
	n1x_hw_isp_update_g2c(cam);

	/* C40_R1 (422 -> 420 chroma vertical subsample at full sensor resolution) */
	writel(0x00000000U, cam->yuv_a + 0x1640);
	writel(0x0000000fU, cam->yuv_a + 0x1644);
	writel((w - 1) << 16, cam->yuv_a + 0x1648);
	writel((h - 1) << 16, cam->yuv_a + 0x164c);

	/* PLNW_R2 (planar Y + UV feed into DRZS8T_R1 + DRZH2N_R1) */
	writel((w << 16) | h, cam->yuv_a + 0x1680);
	writel(0x00000000U, cam->yuv_a + 0x1684);
	writel((w - 1) << 16, cam->yuv_a + 0x1688);
	writel((h - 1) << 16, cam->yuv_a + 0x168c);

	/* DRZS8T_R1 + DRZH2N_R1: Hardware aspect crop, Zoom (1.0x..4.0x) & 8-tap polyphase scaler */
	n1x_hw_isp_update_drz(cam);

	/* PAK_R5 (Y plane) & PAK_R6 (UV plane): pak_set_yuv uses 0x000c0000 (10-bit -> 8-bit NV12!) */
	writel(0x000c0000U, cam->yuv_a + 0x5680);
	writel(0x00000001U, cam->yuv_a + 0x5684);
	writel((out_w - 1U) << 16, cam->yuv_a + 0x5688);
	writel((out_h - 1U) << 16, cam->yuv_a + 0x568c);

	writel(0x000c0000U, cam->yuv_a + 0x56c0);
	writel(0x00000001U, cam->yuv_a + 0x56c4);
	writel((out_w - 1U) << 16, cam->yuv_a + 0x56c8);
	writel((out_h / 2U - 1U) << 16, cam->yuv_a + 0x56cc);

	/* YUVO_R3 (Y plane) & YUVBO_R3 (UV plane) DMA at target (out_w, out_h) */
	writel(0x0000ffffU, cam->yuv_dma + 0x0090);
	writel(0x0000ffffU, cam->yuv_dma + 0x0094);
	cam->p1_pinned_idx = -1;
	cam->p1_ready_idx = -1;
	cam->p1_ready_seq = 0U;
	cam->p1_outer_idx = 0;
	cam->p1_active_idx = -1;
	{
		u32 p1_xbytes = cam->p1_10b ? ((out_w * 5U) / 4U) : out_w;
		u32 p1_stride = cam->p1_10b ? ALIGN(p1_xbytes, 16U) : out_w;

		n1x_hw_isp_set_dma_buf(cam, 0);
		writel(0, cam->yuv_dma + 0x12c8);
		writel(0, cam->yuv_dma + 0x12cc);
		writel(p1_xbytes - 1U, cam->yuv_dma + 0x12d0);
		writel(out_h - 1U, cam->yuv_dma + 0x12d4);
		writel(p1_stride, cam->yuv_dma + 0x12d8);
		writel(0x3000000fU, cam->yuv_dma + 0x12dc);
		n1x_hw_isp_init_wdma_fifo(cam->yuv_dma + 0x12c0);
		writel(0x00000001U, cam->yuv_dma + 0x12f4);

		writel(0, cam->yuv_dma + 0x1378);
		writel(0, cam->yuv_dma + 0x137c);
		writel(p1_xbytes - 1U, cam->yuv_dma + 0x1380);
		writel(out_h / 2U - 1U, cam->yuv_dma + 0x1384);
		writel(p1_stride, cam->yuv_dma + 0x1388);
		writel(0x3000000fU, cam->yuv_dma + 0x138c);
		n1x_hw_isp_init_wdma_fifo(cam->yuv_dma + 0x1370);
		writel(0x00000001U, cam->yuv_dma + 0x13a4);
	}

	/*
	 * Clear all pending status bits across RAW_A, RMS_A, and YUV_A, enable
	 * strictly end-of-frame TG_EXPDON (BIT(5) in RAW_A + 0x0910) plus YUV_A
	 * WDMA completion status (YUVO_R1_DONE | YUVBO_R1_DONE = 0x03 in
	 * YUV_A + 0x0900). Unlike BIT(4) (which fires at SOF / line 0 while DMA
	 * is actively overwriting the buffer), BIT(5) + YUV_A 0x03 fires at the
	 * exact end of active readout / start of vertical blanking.
	 */
	atomic_set(&cam->irq_spurious, 0);
	atomic_set(&cam->yuv_done_mask, 0);
	cam->yuv_irq_works = false;
	writel(0x00000000U, cam->raw_a + 0x0900);
	writel(0x00000000U, cam->raw_a + 0x0910);
	writel(0x00000000U, cam->raw_a + 0x0920);
	writel(0x00000000U, cam->raw_a + 0x0930);
	writel(0x00000000U, cam->rms_a + 0x0900);
	writel(0x00000000U, cam->rms_a + 0x0910);
	writel(0x00000000U, cam->yuv_a + 0x0900);
	writel(0x00000000U, cam->yuv_a + 0x0910);
	writel(0x00000000U, cam->yuv_a + 0x0920);
	writel(0x00000000U, cam->yuv_a + 0x0930);
	(void)readl(cam->raw_a + 0x0904);
	(void)readl(cam->raw_a + 0x0914);
	(void)readl(cam->raw_a + 0x0924);
	(void)readl(cam->raw_a + 0x0934);
	(void)readl(cam->rms_a + 0x0904);
	(void)readl(cam->rms_a + 0x0914);
	(void)readl(cam->yuv_a + 0x0904);
	(void)readl(cam->yuv_a + 0x0914);
	(void)readl(cam->yuv_a + 0x0924);
	(void)readl(cam->yuv_a + 0x0934);
	wmb();

	if (cam->raw_irq < 0) {
		int rirq = platform_get_irq_optional(to_platform_device(cam->isp_dev), 0);

		if (rirq > 0 &&
		    request_irq(rirq, n1x_raw_a_isr, IRQF_SHARED, DRV_NAME, cam) == 0)
			cam->raw_irq = rirq;
	}
	writel(0x00000003U, cam->yuv_a + 0x0900);
	writel(BIT(5), cam->raw_a + 0x0910);      /* End-of-frame TG_EXPDON GICv3 IRQ */
	writel(0x00000003U, cam->raw_a + 0x1210);
	writel(0x00000000U, cam->raw_a + 0x1214);
	writel(0x00000000U, cam->raw_a + 0x1218);
	writel(0x00000000U, cam->raw_a + 0x121c);
	writel(0x00000018U, cam->raw_a + 0x1224);
	writel(0xffffffffU, cam->raw_a + 0x1228);
	writel(0x00000020U, cam->raw_a + 0x122c);
	writel(0x00000000U, cam->raw_a + 0x1230);
	writel(0x00000000U, cam->raw_a + 0x125c);
	writel(0x00000000U, cam->raw_a + 0x1260);
	writel(0x00000000U, cam->raw_a + 0x1264);
	writel(0x00000101U, cam->raw_a + 0x1270);
	writel(0x00000002U, cam->raw_a + 0x127c);
	writel(w << 16, cam->raw_a + 0x1208);
	writel(((h + 1) << 16) | 1U, cam->raw_a + 0x120c); /* Skip line 0 -> shifts GRBG to BGGR! */
	writel(0x0000c031U, cam->raw_a + 0x1200);
	writel(0x00000002U, cam->outmux6 + 0x04);
	writel(0x00000001U, cam->raw_a + 0x1204); /* VFDATA_EN=1 */
	writel(0x00000000U, cam->outmux6 + 0x18);
	writel(0x00000000U, cam->outmux6_in + 0x18);
	(void)readl(cam->raw_a + 0x0914);
	writel(readl(cam->raw_a + 0x0414) & ~BIT(4), cam->raw_a + 0x0414);
	wmb();
	writel(readl(cam->raw_a + 0x0414) | BIT(4), cam->raw_a + 0x0414);
	wmb();
	/* Apply Pass-1 CAMSYS DVFS OPP matching sensor resolution & FPS */
	{
		u32 cam_mhz = n1x_select_camsys_mhz(cam);
		int dret = mbox_set_dvfs(cam->mbox, 2U, cam_mhz, "CAMSYS DVFS");

		pr_info(DRV_NAME ": Pass-1 CAMSYS DVFS=%uMHz (ret=%d)\n", cam_mhz, dret);
	}
	return 0;
}

static void n1x_hw_isp_stop(struct n1x_cam_dev *cam)
{
	if (cam->mbox)
		mbox_set_dvfs(cam->mbox, 2U, 0U, "CAMSYS DVFS IDLE");
	if (cam->raw_a && cam->hw_isp_powered) {
		writel(0x0U, cam->raw_a + 0x0900);
		writel(0x0U, cam->raw_a + 0x0910);
		writel(0x0U, cam->raw_a + 0x0920);
		writel(0x0U, cam->raw_a + 0x0930);
		writel(0x0U, cam->rms_a + 0x0900);
		writel(0x0U, cam->rms_a + 0x0910);
		writel(0x0U, cam->yuv_a + 0x0900);
		writel(0x0U, cam->yuv_a + 0x0910);
		writel(0x0U, cam->raw_a + 0x1204); /* VFDATA_EN=0 */
		writel(0x0U, cam->raw_a + 0x1200); /* CMOS_EN=0 */
		(void)readl(cam->raw_a + 0x0914);
		(void)readl(cam->yuv_a + 0x0904);
		wmb();
	}
	if (cam->raw_irq > 0) {
		free_irq(cam->raw_irq, cam);
		cam->raw_irq = -1;
	}
	if (cam->outmux6) {
		writel(0x0U, cam->outmux6 + 0x00);
		wmb();
	}
}

static int n1x_pipeline_start(struct n1x_cam_dev *cam)
{
	u32 iomem[11] = {
		1, 14, 6, 0x3A300000U, 0x3A301000U, 0x3A302000U,
		0x3A302200U, 0x3A302400U, 0x3A302600U, 0x3A302800U, 0x3A302A00U
	};
	u32 zero = 0, one = 1, all = 0xffffffffU;
	u32 async_en[4] = { 0, 1, 0, 1 }; /* async_idx=0, is_dphy=1, is_tm=0, en=1 */
	u32 pa0[4] = { 0, 0, 0, 0 }, pa1[4] = { 0, 0, 0, 1 }, pa2[4] = { 0, 0, 1, 1 }, pa3[4] = { 0, 0, 2, 1 };
	u32 pb0[4] = { 0, 1, 0, 0 }, pb1[4] = { 0, 1, 0, 1 }, pb2[4] = { 0, 1, 1, 1 }, pb3[4] = { 0, 1, 2, 1 };
	u32 a2_a[3] = { 0, 0, 0x10 }, a2_b[3] = { 0, 1, 0x10 };
	u32 a1_a[2] = { 0, 0 }, a1_b[2] = { 0, 1 };
	u32 a3_a[4] = { 0, 1, 0, 1 }, a3_b[4] = { 0, 1, 1, 1 };
	u32 r04_a[3]  = { 0x12A10004U, 0xffffffffU, 0x00420444U };
	u32 r04_b[3]  = { 0x12A11004U, 0xffffffffU, 0x00420044U };
	u32 r08_a[3]  = { 0x12A10008U, 0xffffffffU, 0x44001010U };
	u32 r08_b[3]  = { 0x12A11008U, 0xffffffffU, 0x44001010U };
	u32 r0c_a[3]  = { 0x12A1000cU, 0xffffffffU, 0x09001010U };
	u32 r0c_b[3]  = { 0x12A1100cU, 0xffffffffU, 0x09001010U };
	u32 r10_a[3]  = { 0x12A10010U, 0xffffffffU, 0x00001010U };
	u32 r10_b[3]  = { 0x12A11010U, 0xffffffffU, 0x00001010U };
	u32 r14_a[3]  = { 0x12A10014U, 0xffffffffU, 0x00000049U };
	u32 r14_b[3]  = { 0x12A11014U, 0xffffffffU, 0x40000049U };
	u32 r20_a[3]  = { 0x12A10020U, 0xffffffffU, 0x203f0100U };
	u32 r20_b[3]  = { 0x12A11020U, 0xffffffffU, 0x203f0100U };
	u32 r34_a[3]  = { 0x12A10034U, 0x0000000cU, 0x00000008U };
	u32 r100_a[3] = { 0x12A10100U, 0x00202020U, 0x00202020U };
	u32 r100_b[3] = { 0x12A11100U, 0x00202020U, 0x00202020U };
	u32 rf4_a[3]  = { 0x12A100f4U, 0xffffffffU, 0x00000200U };
	u32 rf4_b[3]  = { 0x12A110f4U, 0xffffffffU, 0x00000200U };
	int i, ret;

	ret = n1x_hw_power_and_init(cam);
	if (ret)
		return ret;

	/* 1. Start OV08X40 sensor */
	ret = ov_init_sensor(cam);
	if (ret) {
		n1x_hw_power_off(cam);
		return ret;
	}

	/* 2. Configure SENINF RXANA via CCU */
	ccu_ipc_send(cam, 4, 0x00, iomem, sizeof(iomem));
	ccu_ipc_send(cam, 4, 0xa0, rf4_a, 12);
	ccu_ipc_send(cam, 4, 0xa0, rf4_b, 12);
	ccu_ipc_send(cam, 4, 0xa2, a2_a, sizeof(a2_a));
	ccu_ipc_send(cam, 4, 0xa2, a2_b, sizeof(a2_b));
	ccu_ipc_send(cam, 4, 0xa1, a1_a, sizeof(a1_a));
	ccu_ipc_send(cam, 4, 0xa1, a1_b, sizeof(a1_b));
	ccu_ipc_send(cam, 4, 0xa4, pa0, sizeof(pa0));
	ccu_ipc_send(cam, 4, 0xa4, pb0, sizeof(pb0));
	udelay(200);
	ccu_ipc_send(cam, 4, 0xa4, pa1, sizeof(pa1));
	ccu_ipc_send(cam, 4, 0xa4, pb1, sizeof(pb1));
	udelay(30);
	ccu_ipc_send(cam, 4, 0xa4, pa2, sizeof(pa2));
	ccu_ipc_send(cam, 4, 0xa4, pb2, sizeof(pb2));
	udelay(5);
	ccu_ipc_send(cam, 4, 0xa4, pa3, sizeof(pa3));
	ccu_ipc_send(cam, 4, 0xa4, pb3, sizeof(pb3));
	ccu_ipc_send(cam, 4, 0xa3, a3_a, sizeof(a3_a));
	ccu_ipc_send(cam, 4, 0xa3, a3_b, sizeof(a3_b));
	ccu_ipc_send(cam, 4, 0xa0, r04_a, sizeof(r04_a));
	ccu_ipc_send(cam, 4, 0xa0, r04_b, sizeof(r04_b));
	ccu_ipc_send(cam, 4, 0xa0, r08_a, sizeof(r08_a));
	ccu_ipc_send(cam, 4, 0xa0, r08_b, sizeof(r08_b));
	ccu_ipc_send(cam, 4, 0xa0, r0c_a, sizeof(r0c_a));
	ccu_ipc_send(cam, 4, 0xa0, r0c_b, sizeof(r0c_b));
	ccu_ipc_send(cam, 4, 0xa0, r10_a, sizeof(r10_a));
	ccu_ipc_send(cam, 4, 0xa0, r10_b, sizeof(r10_b));
	ccu_ipc_send(cam, 4, 0xa0, r14_a, sizeof(r14_a));
	ccu_ipc_send(cam, 4, 0xa0, r14_b, sizeof(r14_b));
	ccu_ipc_send(cam, 4, 0xa0, r34_a, sizeof(r34_a));
	ccu_ipc_send(cam, 4, 0xa0, r20_a, sizeof(r20_a));
	ccu_ipc_send(cam, 4, 0xa0, r20_b, sizeof(r20_b));
	ccu_ipc_send(cam, 4, 0xa0, r100_a, sizeof(r100_a));
	ccu_ipc_send(cam, 4, 0xa0, r100_b, sizeof(r100_b));

	/* 3. Configure DPHY & CSIRX_MAC */
	writel(0x00000001U, cam->mac_top + 0x00); /* SW_RST */
	udelay(2);
	writel(0x00000000U, cam->mac_top + 0x00); /* RG_8PIX_SHARE_16PIX_DATA=0 */
	writel(0x00000001U, cam->mac_top + 0x40); /* PHY_SENINF_MUX0_DPHY_EN=1 */

	writel(0x00000000U, cam->dphy + 0x00);
	writel(0x80431002U, cam->dphy + 0x04); /* LD0=0, LD1=1, LD2=3, LD3=4, LC0=2 */
	writel(0x10000000U, cam->dphy + 0x10);
	writel(0x10000000U, cam->dphy + 0x14);
	writel(0x10100000U, cam->dphy + 0x20); /* settle=0x10 */
	writel(0x10100000U, cam->dphy + 0x24);
	writel(0x10100000U, cam->dphy + 0x28);
	writel(0x10100000U, cam->dphy + 0x2c);
	writel(readl(cam->dphy + 0x50) & ~(1U << 8), cam->dphy + 0x50); /* deskew off */
	writel(readl(cam->dphy + 0x180) | 0x8U, cam->dphy + 0x180); /* SYNC_METH_SEL=1 */
	writel(0x000000f1U, cam->dphy + 0x0f0);
	writel(0x00000f01U, cam->dphy + 0x00); /* LC0 + LD0..3 EN */

	writel(0x0000000fU, cam->mac_csi + 0x00); /* 4 lanes */
	writel(0x001d04b6U, cam->mac_csi + 0x04); /* CSI2_OPT */
	writel(0x0001011fU, cam->mac_csi + 0x10); /* RESYNC_MERGE_CTRL */
	writel(0x00200408U, cam->mac_csi + 0x14); /* RESYNC_MERGE_CTRL2 */
	writel(0x2e2d2c2bU, cam->mac_csi + 0x104); /* DT0: RAW10=0x2b */
	writel(0x002B0001U, cam->mac_csi + 0x20); /* VC=0, DT=0x2B, EN=1 */
	writel(0x00000000U, cam->mac_csi + 0x24);
	writel(0x00000000U, cam->mac_csi + 0x28);
	writel(0x00000000U, cam->mac_csi + 0x2c);
	writel(0xffffffffU, cam->mac_csi + 0xc8);

	/* 4. SENINF ASYNC0 CG & live routing */
	ccu_ipc_send(cam, 4, 0x86, &one, 4);
	ccu_ipc_send(cam, 4, 0x82, &all, 4);
	ccu_ipc_send(cam, 4, 0x85, &all, 4);
	ccu_ipc_send(cam, 4, 0x87, &all, 4);
	ccu_ipc_send(cam, 4, 0x80, &zero, 4);
	ccu_ipc_send(cam, 4, 0x89, async_en, sizeof(async_en));

	cam->use_hw_isp = hw_isp;
	cam->p1_10b = false;
	if (cam->use_hw_isp) {
		if (cam->imgsys_mapped) {
			int p2_ret = n1x_imgsys_power_on(cam);
			if (p2_ret)
				pr_warn(DRV_NAME ": Pass-2 IMGSYS power-on failed (%d), running Pass-1 only\n", p2_ret);
		}
		cam->p1_10b = p1_10b_en && cam->imgsys_powered && cam->imgsys_mapped;
		if (cam->imgsys_powered && cam->imgsys_mapped) {
			n1x_calc_p1_dims(cam, &cam->p1_w, &cam->p1_h);
		} else {
			cam->p1_w = cam->fmt.width;
			cam->p1_h = cam->fmt.height;
		}
		ret = n1x_hw_isp_start(cam);
		if (ret) {
			pr_warn(DRV_NAME ": HW ISP8 start failed (%d), falling back to SW ISP\n", ret);
			cam->use_hw_isp = false;
			cam->p1_10b = false;
		} else {
			cam->frame_cnt = 0;
			cam->traw_log_cnt = 0;
			cam->tncs_log_cnt = 0;
			cam->me_log_cnt = 0;
			cam->mcnr_log_cnt = 0;
			cam->wpe_log_cnt = 0;
			cam->wpe_eis_log_cnt = 0;
			cam->wpe_valid = false;
			cam->me_frame_cnt = 0;
			cam->me_valid = false;
			cam->mcnr_f12_valid = false;
			cam->kc_curve_valid = false;
			cam->bce_curve_valid = false;
			cam->tcy_t5_valid = false;
			cam->ae_hist_valid = false;
			cam->ae_settle = 0;
			pr_info(DRV_NAME ": HW ISP8 pipeline started (%ux%u RAW10 -> Pass-1 %ux%u %s%s -> %ux%u %4.4s)\n",
				cam->raw_w, cam->raw_h, cam->p1_w, cam->p1_h,
				cam->p1_10b ? "10-bit U02A" : "NV12",
				cam->imgsys_powered ? " -> Pass-2 TRAW+ME+OMC_TNR+MCNR DIP_A(+PQDIP_B DL)" : "",
				cam->fmt.width, cam->fmt.height,
				(const char *)&cam->fmt.pixelformat);
			return 0;
		}
	}

	ccu_ipc_send(cam, 4, 0x83, &zero, 4);

	/* 5. Configure OUTMUX0: ASYNC0 (src0=0, src1=0x1f disabled) -> TAG0 (RAW10) */
	writel(0x00000001U, cam->outmux0 + 0x34);
	udelay(10);
	writel(0x00000000U, cam->outmux0 + 0x34);
	writel(0x00000000U, cam->outmux0 + 0x00);
	writel(0x00000002U, cam->outmux0 + 0x04);
	writel(0x00000000U, cam->outmux0 + 0x08);
	writel(0x00000000U, cam->outmux0_in + 0x08);
	writel(0x001f0000U, cam->outmux0 + 0x0c);
	writel(0x001f0000U, cam->outmux0_in + 0x0c);
	writel(0x00000000U, cam->outmux0 + 0x10);
	writel(0x00000000U, cam->outmux0_in + 0x10);
	writel(0xffffffffU, cam->outmux0 + 0x40);
	writel(0x002B0001U, cam->outmux0 + 0x80);
	writel(((u32)(cam->raw_h - 1) << 16) | (u32)(cam->raw_w - 1), cam->outmux0 + 0x84);
	writel(0x00000000U, cam->outmux0 + 0x9c);
	writel(0x00000000U, cam->outmux0 + 0xb8);
	writel(0x00000000U, cam->outmux0 + 0xd4);
	writel(0x00000001U, cam->outmux0 + 0x00);
	writel(readl(cam->outmux0 + 0x20) | (1U << 28), cam->outmux0 + 0x20);
	writel(0x00000000U, cam->outmux0 + 0x1c);
	writel(0x00000000U, cam->outmux0 + 0x2c);
	wmb();
	udelay(5);
	writel(0x00000001U, cam->outmux0 + 0x1c);
	writel(0x00000001U, cam->outmux0 + 0x2c);
	wmb();
	msleep(50);

	/* 6. Reset & configure CAMSV0 */
	writel(0, cam->sv_dma + 0x0020);
	writel(1, cam->sv_dma + 0x0020);
	for (i = 0; i < 1000; i++) {
		if (readl(cam->sv_dma + 0x0020) & 0x2)
			break;
		udelay(10);
	}
	writel(0, cam->sv_cent + 0x007c);
	writel(0, cam->sv_cent + 0x01d0);
	writel(1, cam->sv_cent + 0x01d0);
	writel(0, cam->sv_dma + 0x0020);
	writel(0, cam->sv_cent + 0x01d0);

	/* Ensure CAMSV0 SMMU StreamID is set */
	{
		u32 aid_sid[2] = { 0x00000008U, 0x00000000U };
		ccu_ipc_send(cam, 2, 4, aid_sid, sizeof(aid_sid));
	}

	/* DMA FIFO thresholds */
	writel(0x12220111U, cam->sv_dma + 0x0000);
	writel(0x14440333U, cam->sv_dma + 0x0004);
	writel(0x86660555U, cam->sv_dma + 0x0008);
	writel(0x81110000U, cam->sv_dma + 0x000c);
	writel(0x12220111U, cam->sv_dma + 0x00e0);
	writel(0x14440333U, cam->sv_dma + 0x00e4);
	writel(0x86660555U, cam->sv_dma + 0x00e8);
	writel(0x81110000U, cam->sv_dma + 0x00ec);

	/* WDMA IMG0 & IMG1 -> raw_dma[0] */
	writel(0x00010006U, cam->sv_cent + 0x0fec);
	writel((u32)(cam->raw_dma[0] & 0xffffffffULL), cam->sv_dma + 0x0200);
	writel((u32)(cam->raw_dma[0] >> 32), cam->sv_dma + 0x0204);
	writel(0, cam->sv_dma + 0x0208);
	writel(0, cam->sv_dma + 0x020c);
	writel(((u32)cam->raw_stride << 16) | 0x10U, cam->sv_dma + 0x0210);
	writel(0x00010000U, cam->sv_dma + 0x0218);
	writel(((u32)cam->raw_h << 16) | (u32)cam->raw_h, cam->sv_dma + 0x0234);

	writel((u32)(cam->raw_dma[0] & 0xffffffffULL), cam->sv_dma + 0x0240);
	writel((u32)(cam->raw_dma[0] >> 32), cam->sv_dma + 0x0244);
	writel(0, cam->sv_dma + 0x0248);
	writel(0, cam->sv_dma + 0x024c);
	writel(((u32)cam->raw_stride << 16) | 0x10U, cam->sv_dma + 0x0250);
	writel(0x00010000U, cam->sv_dma + 0x0258);
	writel(((u32)cam->raw_h << 16) | (u32)cam->raw_h, cam->sv_dma + 0x0274);

	/* CAMSV Central config: Tag1, RAW10 */
	writel(0x3U, cam->sv_cent + 0x014c);
	writel(0x20U, cam->sv_cent + 0x0130);
	writel(1U << 30, cam->sv_cent + 0x01b4);
	writel(0x1U, cam->sv_cent + 0x01b8);
	writel(0x1U, cam->sv_cent + 0x01cc);
	writel(0x1U, cam->sv_cent + 0x01c8);
	writel(((u32)cam->raw_w << 16) | 0U, cam->sv_cent + 0x0548);
	writel(((u32)cam->raw_h << 16) | 0U, cam->sv_cent + 0x054c);
	writel(0x1U, cam->sv_cent + 0x0554);
	writel(0x0U, cam->sv_cent + 0x055c);
	writel(0x3U, cam->sv_cent + 0x0040);
	writel(0x00008000U, cam->sv_cent + 0x0540);
	writel(0x00008080U, cam->sv_cent + 0x0540);
	writel(0x00008080U, cam->sv_cent + 0x0540);

	writel(0xffffffffU, cam->sv_cent + 0x0344);
	writel(0xffffffffU, cam->sv_cent + 0x034c);
	writel(0xffffffffU, cam->sv_cent + 0x035c);
	(void)readl(cam->sv_cent + 0x0348);
	(void)readl(cam->sv_cent + 0x0350);
	(void)readl(cam->sv_cent + 0x0360);

	writel((1U << 30) | (1U << 26), cam->sv_cent + 0x01b4);
	writel(0x0000c001U, cam->sv_cent + 0x0140);
	writel(0x00000001U, cam->sv_cent + 0x0148);
	wmb();

	/* Release OUTMUX0 (0x18=0) AFTER CAMSV0 VFDATA_EN=1 so first frame starts cleanly */
	writel(0xffffffffU, cam->outmux0 + 0x40);
	writel(0x001f0000U, cam->outmux0 + 0x0c);
	writel(0x001f0000U, cam->outmux0_in + 0x0c);
	writel(0x00000000U, cam->outmux0 + 0x18);
	writel(0x00000000U, cam->outmux0_in + 0x18);
	writel(0x002B0001U, cam->outmux0 + 0x80);
	writel(((u32)(cam->raw_h - 1) << 16) | (u32)(cam->raw_w - 1), cam->outmux0 + 0x84);
	writel(0x00000001U, cam->outmux0 + 0x00);
	writel(readl(cam->outmux0 + 0x20) | (1U << 28), cam->outmux0 + 0x20);
	writel(0x00000001U, cam->outmux0 + 0x1c);
	writel(0x00000001U, cam->outmux0 + 0x2c);
	writel((1U << 30) | (1U << 26), cam->sv_cent + 0x01b4);
	wmb();

	cam->awb_r_q8 = 256;
	cam->awb_b_q8 = 320;
	cam->frame_cnt = 0;
	pr_info(DRV_NAME ": pipeline started (1920x1200 RAW10 -> %ux%u YUYV)\n",
		cam->fmt.width, cam->fmt.height);
	return 0;
}

static void n1x_pipeline_stop(struct n1x_cam_dev *cam)
{
	if (cam->imgsys_powered)
		n1x_imgsys_power_off(cam);
	if (cam->use_hw_isp) {
		n1x_hw_isp_stop(cam);
	} else if (cam->sv_cent && cam->hw_inited) {
		writel(0x0U, cam->sv_cent + 0x0148); /* VFDATA_EN=0 */
		writel(0x0U, cam->sv_cent + 0x0140); /* CMOS_EN=0 */
		wmb();
	}
	if (cam->i2c_adap && cam->hw_inited)
		ov_write_reg(cam, 0x0100, 0x00); /* OV08X40 stream OFF */
	n1x_hw_isp_power_off(cam);
	n1x_hw_power_off(cam);
	pr_info(DRV_NAME ": pipeline stopped (Pass-1/CCU powered OFF)\n");
}

/* ==================== Fast ISP: RAW10 SGRBG10 -> YUYV + AE/AWB ==================== */

static inline void rgb_to_yuyv_pair(u8 r0, u8 g0, u8 b0, u8 r1, u8 g1, u8 b1, u8 *dst)
{
	/* BT.601 full-range integer conversion */
	int y0 = (77 * r0 + 150 * g0 + 29 * b0) >> 8;
	int y1 = (77 * r1 + 150 * g1 + 29 * b1) >> 8;
	int rm = (r0 + r1) >> 1;
	int gm = (g0 + g1) >> 1;
	int bm = (b0 + b1) >> 1;
	int u  = ((-43 * rm - 85 * gm + 128 * bm) >> 8) + 128;
	int v  = ((128 * rm - 107 * gm - 21 * bm) >> 8) + 128;

	if (u < 0) u = 0; else if (u > 255) u = 255;
	if (v < 0) v = 0; else if (v > 255) v = 255;

	dst[0] = (u8)y0;
	dst[1] = (u8)u;
	dst[2] = (u8)y1;
	dst[3] = (u8)v;
}

static inline u8 apply_gain_gamma(int val, u32 gain_q8, s32 bright, s32 contrast_q6)
{
	int v = (val * (int)gain_q8) >> 8;
	if (v < 0) v = 0;
	if (v > 1023) v = 1023;
	v = (int)gamma_lut[v];
	if (contrast_q6 != 64)
		v = 128 + (((v - 128) * contrast_q6) >> 6);
	v += bright;
	if (v < 0) return 0;
	if (v > 255) return 255;
	return (u8)v;
}

static void process_frame(struct n1x_cam_dev *cam, const u8 *raw, u8 *dst_yuyv)
{
	u32 raw_w = cam->raw_w;
	u32 raw_h = cam->raw_h;
	u32 raw_stride = cam->raw_stride;
	u32 out_w = cam->fmt.width;
	u32 out_h = cam->fmt.height;
	u32 g_dgain = cam->cur_dgain; /* Q8 */
	u32 g_r = (cam->awb_r_q8 * g_dgain) >> 8;
	u32 g_g = g_dgain;
	u32 g_b = (cam->awb_b_q8 * g_dgain) >> 8;
	s32 bright = cam->brightness;
	s32 contrast_q6 = 64 + ((cam->contrast - 50) * 32) / 50; /* 64 = 1.0x at neutral default 50 */
	u64 sum_r = 0, sum_g = 0, sum_b = 0;
	u32 stat_cnt = 0;
	int y, x;

	/* 1. Fast unpack RAW10 (5 bytes -> 4 x 10-bit pixels, gentle black level 60) */
	for (y = 0; y < raw_h; y++) {
		const u8 *s = raw + y * raw_stride;
		u16 *d = cam->raw16 + y * raw_w;
		for (x = 0; x < raw_w; x += 4) {
			u32 b0 = s[0], b1 = s[1], b2 = s[2], b3 = s[3], b4 = s[4];
			int p0 = (int)(b0 | ((b1 & 0x03) << 8)) - 60;
			int p1 = (int)((b1 >> 2) | ((b2 & 0x0f) << 6)) - 60;
			int p2 = (int)((b2 >> 4) | ((b3 & 0x3f) << 4)) - 60;
			int p3 = (int)((b3 >> 6) | (b4 << 2)) - 60;
			d[0] = p0 > 0 ? p0 : 0;
			d[1] = p1 > 0 ? p1 : 0;
			d[2] = p2 > 0 ? p2 : 0;
			d[3] = p3 > 0 ? p3 : 0;
			s += 5;
			d += 4;
		}
	}

	/* 2. Collect subsampled AE/AWB stats (every 16th/32nd 2x2 Bayer block) */
	/* SGRBG10: (0,0)=Gr, (0,1)=R, (1,0)=B, (1,1)=Gb */
	for (y = 64; y < raw_h - 64; y += (raw_w >= 3840 ? 32 : 16)) {
		const u16 *r0 = cam->raw16 + y * raw_w;
		const u16 *r1 = r0 + raw_w;
		for (x = 64; x < raw_w - 64; x += (raw_w >= 3840 ? 32 : 16)) {
			sum_g += (r0[x] + r1[x + 1]) >> 1;
			sum_r += r0[x + 1];
			sum_b += r1[x];
			stat_cnt++;
		}
	}

	/* 3. Debayer & convert to YUYV for requested resolution */
	if (out_w == 960 && out_h == 600) {
		for (y = 0; y < 600; y++) {
			int sy = cam->vflip ? (599 - y) * 2 : y * 2;
			const u16 *row0 = cam->raw16 + sy * raw_w;
			const u16 *row1 = row0 + raw_w;
			u8 *out = dst_yuyv + y * 960 * 2;
			for (x = 0; x < 960; x += 2) {
				int sx0 = cam->hflip ? (959 - x) * 2 : x * 2;
				int sx1 = cam->hflip ? (958 - x) * 2 : (x + 1) * 2;
				u8 r0 = apply_gain_gamma(row0[sx0 + 1], g_r, bright, contrast_q6);
				u8 g0 = apply_gain_gamma((row0[sx0] + row1[sx0 + 1]) >> 1, g_g, bright, contrast_q6);
				u8 b0 = apply_gain_gamma(row1[sx0], g_b, bright, contrast_q6);
				u8 r1 = apply_gain_gamma(row0[sx1 + 1], g_r, bright, contrast_q6);
				u8 g1 = apply_gain_gamma((row0[sx1] + row1[sx1 + 1]) >> 1, g_g, bright, contrast_q6);
				u8 b1 = apply_gain_gamma(row1[sx1], g_b, bright, contrast_q6);
				rgb_to_yuyv_pair(r0, g0, b0, r1, g1, b1, out);
				out += 4;
			}
		}
	} else if (out_w == 1280 && out_h == 720) {
		/* Full-width 16:9: scale 1920x1080 (y=60..1139) by 2/3 -> 1280x720 using 2x2 Bayer blocks */
		for (y = 0; y < 720; y++) {
			int ry = 60 + ((cam->vflip ? (719 - y) : y) * 3) / 2;
			int sy = ry & ~1;
			const u16 *row0 = cam->raw16 + sy * raw_w;
			const u16 *row1 = row0 + raw_w;
			u8 *out = dst_yuyv + y * 1280 * 2;
			for (x = 0; x < 1280; x += 2) {
				int rx0 = ((cam->hflip ? (1279 - x) : x) * 3) / 2;
				int rx1 = ((cam->hflip ? (1278 - x) : (x + 1)) * 3) / 2;
				int sx0 = rx0 & ~1;
				int sx1 = rx1 & ~1;
				u8 r0 = apply_gain_gamma(row0[sx0 + 1], g_r, bright, contrast_q6);
				u8 g0 = apply_gain_gamma((row0[sx0] + row1[sx0 + 1]) >> 1, g_g, bright, contrast_q6);
				u8 b0 = apply_gain_gamma(row1[sx0], g_b, bright, contrast_q6);
				u8 r1 = apply_gain_gamma(row0[sx1 + 1], g_r, bright, contrast_q6);
				u8 g1 = apply_gain_gamma((row0[sx1] + row1[sx1 + 1]) >> 1, g_g, bright, contrast_q6);
				u8 b1 = apply_gain_gamma(row1[sx1], g_b, bright, contrast_q6);
				rgb_to_yuyv_pair(r0, g0, b0, r1, g1, b1, out);
				out += 4;
			}
		}
	} else {
		/* General / native 1:1 fast 2x2-block debayer */
		for (y = 0; y < out_h; y++) {
			int fy = cam->vflip ? (out_h - 1 - y) : y;
			int sy = ((fy * (int)raw_h) / (int)out_h) & ~1;
			const u16 *row0 = cam->raw16 + sy * raw_w;
			const u16 *row1 = row0 + raw_w;
			u8 *out = dst_yuyv + y * out_w * 2;
			for (x = 0; x < out_w; x += 2) {
				int cx = cam->hflip ? (out_w - 2 - x) : x;
				int fx = ((cx * (int)raw_w) / (int)out_w) & ~1;
				int r_v = row0[fx + 1];
				int b_v = row1[fx];
				int g_v = (row0[fx] + row1[fx + 1]) >> 1;
				u8 rc = apply_gain_gamma(r_v, g_r, bright, contrast_q6);
				u8 gc = apply_gain_gamma(g_v, g_g, bright, contrast_q6);
				u8 bc = apply_gain_gamma(b_v, g_b, bright, contrast_q6);
				rgb_to_yuyv_pair(rc, gc, bc, rc, gc, bc, out);
				out += 4;
			}
		}
	}

	/* 4. Update AWB & AE every 3 frames */
	cam->frame_cnt++;
	if (stat_cnt > 0 && (cam->frame_cnt % 3) == 0) {
		u32 mean_r = (u32)(sum_r / stat_cnt);
		u32 mean_g = (u32)(sum_g / stat_cnt);
		u32 mean_b = (u32)(sum_b / stat_cnt);

		/* Smooth Gray-World AWB */
		if (mean_r > 4 && mean_g > 4 && mean_b > 4) {
			u32 tgt_r = clamp_t(u32, (mean_g * 256U) / mean_r, 170U, 520U);
			u32 tgt_b = clamp_t(u32, (mean_g * 256U) / mean_b, 170U, 640U);
			cam->awb_r_q8 = (cam->awb_r_q8 * 7U + tgt_r) / 8U;
			cam->awb_b_q8 = (cam->awb_b_q8 * 7U + tgt_b) / 8U;
		}

		/* Proportional Auto Exposure + Analog Gain + Digital Gain */
		if (cam->ae_auto) {
			/* Target mean_g (after dgain) ~= 220 (out of 960 -> ~50% after gamma 2.2) */
			u32 eff_g = max_t(u32, 1, (mean_g * cam->cur_dgain) >> 8);
			u32 new_exp = cam->cur_exp;
			u32 new_again = cam->cur_again;
			u32 new_dgain = cam->cur_dgain;

			if (eff_g < 175) {
				u32 mult_q8 = clamp_t(u32, (220U * 256U) / eff_g, 288U, 512U); /* 1.12x..2.0x */
				if (new_exp < cam->max_exp) {
					new_exp = min_t(u32, cam->max_exp, (new_exp * mult_q8) >> 8);
				} else if (new_again < n1x_max_again(cam)) {
					new_again = min_t(u32, n1x_max_again(cam), (new_again * mult_q8) >> 8);
				} else if (new_dgain < 2048) {
					new_dgain = min_t(u32, 2048, (new_dgain * mult_q8) >> 8);
				}
			} else if (eff_g > 270) {
				u32 mult_q8 = clamp_t(u32, (220U * 256U) / eff_g, 128U, 230U); /* 0.5x..0.9x */
				if (new_dgain > 256) {
					new_dgain = max_t(u32, 256, (new_dgain * mult_q8) >> 8);
				} else if (new_again > 0x80) {
					new_again = max_t(u32, 0x80, (new_again * mult_q8) >> 8);
				} else if (new_exp > 8) {
					new_exp = max_t(u32, 8, (new_exp * mult_q8) >> 8);
				}
			}

			cam->cur_dgain = new_dgain;
			if (new_exp != cam->cur_exp || new_again != cam->cur_again) {
				cam->cur_exp = new_exp;
				cam->cur_again = new_again;
				ov_set_exposure_gain(cam, cam->cur_exp, cam->cur_again);
			}
		}
	}
}

/* ==================== Capture Thread ==================== */

static void fill_black_frame(u8 *dst, const struct v4l2_pix_format *pix)
{
	if (pix->pixelformat == V4L2_PIX_FMT_NV12) {
		size_t y_sz = (size_t)pix->width * pix->height;

		memset(dst, 0x00, y_sz);
		memset(dst + y_sz, 0x80, pix->sizeimage - y_sz);
	} else {
		u32 *p = (u32 *)dst;
		u32 words = pix->sizeimage / 4;
		u32 j;

		for (j = 0; j < words; j++)
			p[j] = 0x80008000U;
	}
}

static inline u32 n1x_tnr_blend_pix(u32 c, u32 p, int level, int th_pix,
				    bool very_still)
{
	int d = abs((int)c - (int)p);

	if (level == 1) {
		if (very_still && d <= (th_pix * 2) / 3)
			return (p * 3U + c + 2U) >> 2;
		if (d <= th_pix)
			return (p + c + 1U) >> 1;
		return c;
	}
	if (level == 2) {
		if (very_still && d <= (th_pix * 3) / 4)
			return (p * 7U + c + 4U) >> 3;
		if (d <= th_pix)
			return (p * 3U + c + 2U) >> 2;
		if (d <= (th_pix * 3) / 2)
			return (p + c + 1U) >> 1;
		return c;
	}
	/* level >= 3: Strong multi-frame low-light IIR inside stationary block */
	if (very_still && d <= th_pix)
		return (p * 15U + c + 8U) >> 4;
	if (d <= (th_pix * 3) / 2)
		return (p * 7U + c + 4U) >> 3;
	if (d <= th_pix * 2)
		return (p * 3U + c + 2U) >> 2;
	return c;
}

static inline void n1x_tnr_2x4(u32 *y4_0_p, u32 *y4_1_p,
			       u32 *prev0_p, u32 *prev1_p,
			       int level, int sigma_y,
			       bool *stationary_out, u32 *ym_out)
{
	/*
	 * Zero-ghosting 2x4 (8-pixel) coherent-DC-gated multi-frame Temporal NR:
	 * Zero-mean photon shot noise cancels across signed 4-pixel (2x2) and
	 * 8-pixel (2x4) block sums, whereas real moving edges/faces/hands produce
	 * a coherent signed DC shift that immediately resets history to 100% cur.
	 */
	u32 y0 = *y4_0_p, y1 = *y4_1_p;
	u32 p0_w = *prev0_p, p1_w = *prev1_p;
	u32 c00 = y0 & 0xffU,         c01 = (y0 >> 8) & 0xffU;
	u32 c02 = (y0 >> 16) & 0xffU, c03 = y0 >> 24;
	u32 c10 = y1 & 0xffU,         c11 = (y1 >> 8) & 0xffU;
	u32 c12 = (y1 >> 16) & 0xffU, c13 = y1 >> 24;
	u32 p00 = p0_w & 0xffU,         p01 = (p0_w >> 8) & 0xffU;
	u32 p02 = (p0_w >> 16) & 0xffU, p03 = p0_w >> 24;
	u32 p10 = p1_w & 0xffU,         p11 = (p1_w >> 8) & 0xffU;
	u32 p12 = (p1_w >> 16) & 0xffU, p13 = p1_w >> 24;
	u32 sum_cL = c00 + c01 + c10 + c11;
	u32 sum_pL = p00 + p01 + p10 + p11;
	u32 sum_cR = c02 + c03 + c12 + c13;
	u32 sum_pR = p02 + p03 + p12 + p13;
	int dcL = abs((int)sum_cL - (int)sum_pL);
	int dcR = abs((int)sum_cR - (int)sum_pR);
	int dc8 = abs((int)(sum_cL + sum_cR) - (int)(sum_pL + sum_pR));
	u32 ym = (sum_cL + sum_cR) >> 3;
	int sh = (ym < 76U) ? (int)(((76U - ym) * (u32)sigma_y) >> 6) : 0;
	int th_dc4 = 10 + level * 5 + sigma_y * 4 + sh;
	int th_dc8 = 18 + level * 10 + sigma_y * 6 + sh * 2;
	int th_pix = 8 + level * 6 + sigma_y * 2 + sh * 2;
	u32 out0, out1;

	*ym_out = ym;
	if (dc8 > th_dc8) {
		*stationary_out = false;
		*prev0_p = y0;
		*prev1_p = y1;
		return;
	}

	if (dcL <= th_dc4) {
		bool vsL = (dcL <= (th_dc4 * 2) / 3);

		c00 = n1x_tnr_blend_pix(c00, p00, level, th_pix, vsL);
		c01 = n1x_tnr_blend_pix(c01, p01, level, th_pix, vsL);
		c10 = n1x_tnr_blend_pix(c10, p10, level, th_pix, vsL);
		c11 = n1x_tnr_blend_pix(c11, p11, level, th_pix, vsL);
	}
	if (dcR <= th_dc4) {
		bool vsR = (dcR <= (th_dc4 * 2) / 3);

		c02 = n1x_tnr_blend_pix(c02, p02, level, th_pix, vsR);
		c03 = n1x_tnr_blend_pix(c03, p03, level, th_pix, vsR);
		c12 = n1x_tnr_blend_pix(c12, p12, level, th_pix, vsR);
		c13 = n1x_tnr_blend_pix(c13, p13, level, th_pix, vsR);
	}

	*stationary_out = (dcL <= th_dc4) && (dcR <= th_dc4);
	out0 = c00 | (c01 << 8) | (c02 << 16) | (c03 << 24);
	out1 = c10 | (c11 << 8) | (c12 << 16) | (c13 << 24);
	*prev0_p = out0;
	*prev1_p = out1;
	*y4_0_p = out0;
	*y4_1_p = out1;
}

static inline u32 n1x_tnr_1x4(u32 cur4, u32 *prev4_p, int level, int sigma_y,
			      bool *stationary_out, u32 *ym_out)
{
	u32 prev4 = *prev4_p;
	u32 c0 = cur4 & 0xffU,         c1 = (cur4 >> 8) & 0xffU;
	u32 c2 = (cur4 >> 16) & 0xffU, c3 = cur4 >> 24;
	u32 p0 = prev4 & 0xffU,         p1 = (prev4 >> 8) & 0xffU;
	u32 p2 = (prev4 >> 16) & 0xffU, p3 = prev4 >> 24;
	u32 csum = c0 + c1 + c2 + c3;
	u32 psum = p0 + p1 + p2 + p3;
	u32 ym = csum >> 2;
	int sh = (ym < 76U) ? (int)(((76U - ym) * (u32)sigma_y) >> 6) : 0;
	int th_dc4 = 10 + level * 5 + sigma_y * 4 + sh;
	int th_pix = 8 + level * 6 + sigma_y * 2 + sh * 2;
	int dc4 = abs((int)csum - (int)psum);
	bool vs;
	u32 out4;

	*ym_out = ym;
	if (dc4 > th_dc4) {
		*stationary_out = false;
		*prev4_p = cur4;
		return cur4;
	}

	vs = (dc4 <= (th_dc4 * 2) / 3);
	*stationary_out = true;
	c0 = n1x_tnr_blend_pix(c0, p0, level, th_pix, vs);
	c1 = n1x_tnr_blend_pix(c1, p1, level, th_pix, vs);
	c2 = n1x_tnr_blend_pix(c2, p2, level, th_pix, vs);
	c3 = n1x_tnr_blend_pix(c3, p3, level, th_pix, vs);
	out4 = c0 | (c1 << 8) | (c2 << 16) | (c3 << 24);
	*prev4_p = out4;
	return out4;
}

static inline void n1x_cnr_tap(u32 cu, u32 cv, u32 nu, u32 nv, int cth,
			       u32 *su, u32 *sv)
{
	int dist = abs((int)nu - (int)cu) + abs((int)nv - (int)cv);

	if (dist <= cth) {
		*su += nu;
		*sv += nv;
	} else if (dist <= cth * 2) {
		*su += (nu + cu + 1U) >> 1;
		*sv += (nv + cv + 1U) >> 1;
	} else {
		*su += cu;
		*sv += cv;
	}
}

static inline u32 n1x_cnr_spatial_uv4(u32 cur_uv4, u32 lt_uv4, u32 rt_uv4,
				      u32 up_uv4, u32 dn_uv4, int sigma_y)
{
	/*
	 * Division-free 5-tap 2D cross (6x6 luma-pixel span) bilateral spatial
	 * chroma denoiser: eliminates low-light Bayer color blotches even when
	 * Temporal NR is Off (TNR=0) and on moving subjects, while preserving
	 * saturated color boundaries using pure >> 3 right-shifts (0 UDIVs).
	 */
	u32 u0 = cur_uv4 & 0xffU,         v0 = (cur_uv4 >> 8) & 0xffU;
	u32 u1 = (cur_uv4 >> 16) & 0xffU, v1 = cur_uv4 >> 24;
	int cth = 8 + sigma_y * 2;
	u32 su0 = u0 << 2, sv0 = v0 << 2;
	u32 su1 = u1 << 2, sv1 = v1 << 2;

	n1x_cnr_tap(u0, v0, u1, v1, cth, &su0, &sv0);
	n1x_cnr_tap(u0, v0, (lt_uv4 >> 16) & 0xffU, lt_uv4 >> 24, cth, &su0, &sv0);
	n1x_cnr_tap(u0, v0, up_uv4 & 0xffU, (up_uv4 >> 8) & 0xffU, cth, &su0, &sv0);
	n1x_cnr_tap(u0, v0, dn_uv4 & 0xffU, (dn_uv4 >> 8) & 0xffU, cth, &su0, &sv0);

	n1x_cnr_tap(u1, v1, u0, v0, cth, &su1, &sv1);
	n1x_cnr_tap(u1, v1, rt_uv4 & 0xffU, (rt_uv4 >> 8) & 0xffU, cth, &su1, &sv1);
	n1x_cnr_tap(u1, v1, (up_uv4 >> 16) & 0xffU, up_uv4 >> 24, cth, &su1, &sv1);
	n1x_cnr_tap(u1, v1, (dn_uv4 >> 16) & 0xffU, dn_uv4 >> 24, cth, &su1, &sv1);

	u0 = (su0 + 4U) >> 3;
	v0 = (sv0 + 4U) >> 3;
	u1 = (su1 + 4U) >> 3;
	v1 = (sv1 + 4U) >> 3;
	return u0 | (v0 << 8) | (u1 << 16) | (v1 << 24);
}

static inline u32 n1x_tnr_uv4(u32 cur_uv4, u32 *prev_uv4_p,
			      bool luma_stationary, u32 ym,
			      int tnr_lvl, int sigma_y)
{
	u32 prev4 = *prev_uv4_p;
	u32 u0, v0, u1, v1, pu0, pv0, pu1, pv1, out4;
	int sh_uv = (ym < 80U) ? (int)(((80U - ym) * (u32)sigma_y) >> 6) : 0;
	int eff_uv = 10 + tnr_lvl * 6 + sigma_y * 2 + sh_uv * 2;
	int d0, d1;

	/* Gate chroma TNR strictly on luma stationarity so moving edges never trail color */
	if (!luma_stationary) {
		*prev_uv4_p = cur_uv4;
		return cur_uv4;
	}

	u0  = cur_uv4 & 0xffU;         v0  = (cur_uv4 >> 8) & 0xffU;
	u1  = (cur_uv4 >> 16) & 0xffU; v1  = cur_uv4 >> 24;
	pu0 = prev4 & 0xffU;           pv0 = (prev4 >> 8) & 0xffU;
	pu1 = (prev4 >> 16) & 0xffU;   pv1 = prev4 >> 24;

	d0 = abs((int)u0 - (int)pu0) + abs((int)v0 - (int)pv0);
	if (d0 <= eff_uv) {
		if (tnr_lvl >= 2) {
			u0 = (pu0 * 7U + u0 + 4U) >> 3;
			v0 = (pv0 * 7U + v0 + 4U) >> 3;
		} else {
			u0 = (pu0 * 3U + u0 + 2U) >> 2;
			v0 = (pv0 * 3U + v0 + 2U) >> 2;
		}
	} else if (d0 <= eff_uv * 2) {
		u0 = (pu0 + u0 + 1U) >> 1;
		v0 = (pv0 + v0 + 1U) >> 1;
	}

	d1 = abs((int)u1 - (int)pu1) + abs((int)v1 - (int)pv1);
	if (d1 <= eff_uv) {
		if (tnr_lvl >= 2) {
			u1 = (pu1 * 7U + u1 + 4U) >> 3;
			v1 = (pv1 * 7U + v1 + 4U) >> 3;
		} else {
			u1 = (pu1 * 3U + u1 + 2U) >> 2;
			v1 = (pv1 * 3U + v1 + 2U) >> 2;
		}
	} else if (d1 <= eff_uv * 2) {
		u1 = (pu1 + u1 + 1U) >> 1;
		v1 = (pv1 + v1 + 1U) >> 1;
	}

	out4 = u0 | (v0 << 8) | (u1 << 16) | (v1 << 24);
	*prev_uv4_p = out4;
	return out4;
}

static void n1x_update_zone_tone_map(struct n1x_cam_dev *cam,
				     const u8 zy_mean[12][16], u32 scene_dr)
{
	/*
	 * Build 16x12 local boost grid (Q8: 0..3840 -> LUT level 0..15) for
	 * optional Spatial Local Tone Mapping (LTM, 1..3), lifting mid-shadows
	 * in backlit / high-DR scenes while keeping true blacks (<=14) deep and
	 * highlights (>=134) untouched. Optical Vignette Correction (LSC) now
	 * runs 100% in 16-bit Bayer LSC_R1 + NDG_R1 + LSCI_R1 silicon.
	 */
	u32 ltm_lvl = clamp_t(u32, (u32)cam->ltm_level, 0U, 3U);
	u32 dr_scale = (ltm_lvl > 0 && scene_dr > 50U) ?
		       min_t(u32, scene_dr - 50U, 100U) : 0U;
	u32 zy, zx;

	for (zy = 0; zy < 12U; zy++) {
		u32 ym = (zy > 0) ? (zy - 1U) : 0U;
		u32 yp = (zy < 11U) ? (zy + 1U) : 11U;

		for (zx = 0; zx < 16U; zx++) {
			u32 b_ltm_q8 = 0;
			u32 target_q8, prev_q8;

			if (dr_scale > 0) {
				u32 xm = (zx > 0) ? (zx - 1U) : 0U;
				u32 xp = (zx < 15U) ? (zx + 1U) : 15U;
				u32 il = ((u32)zy_mean[ym][xm] + ((u32)zy_mean[ym][zx] << 1) + zy_mean[ym][xp] +
					  ((u32)zy_mean[zy][xm] << 1) + ((u32)zy_mean[zy][zx] << 2) + ((u32)zy_mean[zy][xp] << 1) +
					  zy_mean[yp][xm] + ((u32)zy_mean[yp][zx] << 1) + zy_mean[yp][xp] + 8U) >> 4;

				if (il > 14U && il < 134U) {
					u32 w_sh = 60U - (u32)abs((int)il - 74);

					b_ltm_q8 = ((w_sh * ltm_lvl * dr_scale) << 6) / 900U;
				}
			}

			target_q8 = min_t(u32, b_ltm_q8, 3840U);
			prev_q8 = cam->zone_boost_q8[zy][zx];
			cam->zone_boost_q8[zy][zx] =
				(u16)((prev_q8 * 3U + target_q8 + 2U) >> 2);
		}
	}
}

/* Sample 4x4 AAO_R1 neutral ratios every 4th frame for +/-8% chromatic LSC feedback */
static noinline void n1x_lsc_tsf_update(struct n1x_cam_dev *cam, const u32 *aao)
{
	u64 tr[4][4] = {{0}}, tg[4][4] = {{0}}, tb[4][4] = {{0}};
	u32 tc[4][4] = {{0}};
	u64 cr = 0, cg = 0, cb = 0;
	u32 ccnt = 0, by, bx, ty, tx;

	if (!cam->lsc_tsf_valid) {
		for (ty = 0U; ty < 4U; ty++)
			for (tx = 0U; tx < 4U; tx++) {
				cam->lsc_tsf_r_q8[ty][tx] = 256U;
				cam->lsc_tsf_b_q8[ty][tx] = 256U;
				cam->lsc_tsf_applied_r_q8[ty][tx] = 256U;
				cam->lsc_tsf_applied_b_q8[ty][tx] = 256U;
			}
		cam->lsc_tsf_valid = true;
	}
	for (by = 0U; by < 100U; by += 4U) {
		const u32 *row = aao + (by * 120U) * 8U;

		ty = by / 25U;
		for (bx = 0U; bx < 120U; bx += 4U) {
			const u32 *c = row + bx * 8U;
			u32 r0 = c[0] & 0xfffU;
			u32 g0 = c[1] & 0xfffU;
			u32 b0 = c[2] & 0xfffU;

			if (g0 >= 96U && r0 < 3500U && g0 < 3500U && b0 < 3500U) {
				tx = bx / 30U;
				tr[ty][tx] += r0;
				tg[ty][tx] += g0;
				tb[ty][tx] += b0;
				tc[ty][tx]++;
				if ((ty == 1U || ty == 2U) && (tx == 1U || tx == 2U)) {
					cr += r0;
					cg += g0;
					cb += b0;
					ccnt++;
				}
			}
		}
	}
	if (ccnt >= 48U && cg > 0ULL && cr > 0ULL && cb > 0ULL) {
		u32 rg_cen = (u32)div64_u64(cr << 10, cg);
		u32 bg_cen = (u32)div64_u64(cb << 10, cg);
		u32 max_delta = 0U;

		for (ty = 0U; ty < 4U; ty++) {
			for (tx = 0U; tx < 4U; tx++) {
				u32 tgt_r = 256U, tgt_b = 256U;
				u32 nr, nb, dr_a, db_a;

				if (tc[ty][tx] >= 12U && tg[ty][tx] > 0ULL &&
				    tr[ty][tx] > 0ULL && tb[ty][tx] > 0ULL) {
					u32 rg_z = (u32)div64_u64(tr[ty][tx] << 10, tg[ty][tx]);
					u32 bg_z = (u32)div64_u64(tb[ty][tx] << 10, tg[ty][tx]);
					u32 rr = rg_z ? ((rg_cen * 256U) / rg_z) : 256U;
					u32 rb = bg_z ? ((bg_cen * 256U) / bg_z) : 256U;

					/* Scene-color guard: only adapt on near-neutral shading drift */
					if (rr >= 185U && rr <= 350U && rb >= 185U && rb <= 350U) {
						tgt_r = clamp_t(u32, rr, 236U, 276U);
						tgt_b = clamp_t(u32, rb, 236U, 276U);
					}
				}
				nr = ((u32)cam->lsc_tsf_r_q8[ty][tx] * 15U + tgt_r + 8U) >> 4;
				nb = ((u32)cam->lsc_tsf_b_q8[ty][tx] * 15U + tgt_b + 8U) >> 4;
				cam->lsc_tsf_r_q8[ty][tx] = (u16)nr;
				cam->lsc_tsf_b_q8[ty][tx] = (u16)nb;
				dr_a = (nr > cam->lsc_tsf_applied_r_q8[ty][tx]) ?
				       (nr - cam->lsc_tsf_applied_r_q8[ty][tx]) :
				       (cam->lsc_tsf_applied_r_q8[ty][tx] - nr);
				db_a = (nb > cam->lsc_tsf_applied_b_q8[ty][tx]) ?
				       (nb - cam->lsc_tsf_applied_b_q8[ty][tx]) :
				       (cam->lsc_tsf_applied_b_q8[ty][tx] - nb);
				if (dr_a > max_delta) max_delta = dr_a;
				if (db_a > max_delta) max_delta = db_a;
			}
		}
		if (max_delta >= 2U) {
			cam->lsc_tsf_dirty = true;
			cam->hw_lsc_dirty = true;
			pr_debug(DRV_NAME ": LSC TSF updated (corner00 R=%u B=%u, center R=%u B=%u, d=%u)\n",
				 cam->lsc_tsf_r_q8[0][0], cam->lsc_tsf_b_q8[0][0],
				 cam->lsc_tsf_r_q8[1][1], cam->lsc_tsf_b_q8[1][1], max_delta);
		}
	}
}

static void n1x_run_hw_3a(struct n1x_cam_dev *cam, const u8 *y_plane,
			  const u8 *uv_plane)
{
	/*
	 * 192-Zone (16x12) DSLR 3D Color/Detail Evaluative Matrix + Spatial 2D
	 * Face-ROI Detection & Tracking + Planckian AWB + Spatial LTM Illumination.
	 */
	static const u8 row_spatial_w[12] = {
		1, 1, 3, 4, 5, 6, 5, 4, 2, 1, 1, 1
	};
	static const u8 col_spatial_w[16] = {
		1, 1, 2, 3, 4, 5, 6, 6, 6, 6, 5, 4, 3, 2, 1, 1
	};
	u16 *hist = cam->stat_hist;
	u16 (*zone_sum)[16] = cam->stat_zsum;
	u16 (*zone_edge)[16] = cam->stat_zedge;
	u8 (*zone_skin)[16] = cam->stat_zskin;
	u16 (*zone_skin_y)[16] = cam->stat_zskin_y;
	u8 (*zy_mean)[16] = cam->stat_zy;
	u32 sw = cam->fmt.width;
	u32 sh = cam->fmt.height;
	s32 sat = clamp_t(s32, cam->saturation, 0, 100);
	u32 awb_u = 0, awb_v = 0, awb_w = 0, awb_n = 0;
	u32 fb_u = 0, fb_v = 0, fb_n = 0;
	u32 total_samples = 0;
	u32 gy, gx;

	memset(cam->stat_hist, 0, sizeof(cam->stat_hist));
	memset(cam->stat_zsum, 0, sizeof(cam->stat_zsum));
	memset(cam->stat_zedge, 0, sizeof(cam->stat_zedge));
	memset(cam->stat_zskin, 0, sizeof(cam->stat_zskin));
	memset(cam->stat_zskin_y, 0, sizeof(cam->stat_zskin_y));

	/*
	 * 1. Collect 192-zone (16x12) Luma, Edge, Skin & Linear RAW AWB stats.
	 * Primary path: Hardware Pass-1 AAO_R1 (120x100 12-bit linear RAW R/G/B/Y
	 * tapped after LSC_R1 and before WB_R1 — 0.0% NV12 pixel reads and 100%
	 * immune to user brightness/contrast/saturation/LTM/GGM feedback!).
	 */
	if (cam->aa_avail && cam->aao_cpu && cam->aa_blk_x == 120U && cam->aa_blk_y == 100U) {
		/*
		 * OV08X40 AWB (2D chromaticity locus):
		 * - brightness-weighted brightness-probability curve
		 * - 7 2D rotated (Xr, Yr) light-source bounding boxes:
		 * [1]Tungsten [2]WarmFluo [3]Fluo [4]CWF [5]Daylight [6]Shade [7]DayFluo
		 * - LV illuminant prior LV-indexed illuminant probability table (LV 0..22)
		 * - low-neutral LV fallback weight & prior gains when neutral blocks < 20
		 */
		static const u16 pb_x[6] = { 0, 3, 8, 20, 70, 120 };
		static const u16 pb_w[6] = { 0, 64, 90, 111, 128, 156 };
		static const s16 awb_box[7][4] = {
			/* { X_left, X_right, Y_bot, Y_top } for classes 1..7 */
			{ -785, -243, -446, -258 }, /* [1] Tungsten */
			{ -881, -243, -647, -446 }, /* [2] WarmFluo */
			{ -243,  -97, -497, -317 }, /* [3] Fluo */
			{ -243,  -76, -627, -497 }, /* [4] CWF */
			{  -97,   88, -497, -293 }, /* [5] Daylight */
			{   88,  295, -497, -293 }, /* [6] Shade */
			{  -76,   88, -627, -497 }, /* [7] DayFluo */
		};
		static const u8 lv_illum_w[7][23] = {
			/* [1] Tungsten */
			{  95,  95,  95, 100, 100, 100, 100, 100, 100, 100,  70, 100, 100, 100,  95,  95, 100,  75,  50,  25,   0,   0,   0 },
			/* [2] WarmFluo */
			{  95,  95,  95,  95, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100,  75,  50,  25,  25,  25,   0,   0,   0 },
			/* [3] Fluo */
			{ 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100,  90,  90,  90,  90,  75,  75,  25,  25,  25,   0,   0,   0 },
			/* [4] CWF */
			{  90,  90,  90,  90,  90,  90,  80,  90,  90,  80,  90,  90,  90,  90,  80,  55,  30,  30,  30,  30,   0,   0,   0 },
			/* [5] Daylight */
			{ 100, 100, 100, 100, 100, 100, 100, 100, 100,  90,  80,  80,  80, 100,  90, 100, 100, 100,  75,  55,  40,  30,  20 },
			/* [6] Shade */
			{ 100, 100, 100, 100, 100, 100,  80,  80,  80, 100, 100,  70,  80, 100, 100, 100, 100,  50,  25,   0,   0,   0,   0 },
			/* [7] DayFluo */
			{  90,  90,  90,  90,  90,  90,  90,  90,  90,  90,  90,  90,  90,  90,  80,  55,  30,  30,  30,  30,   0,   0,   0 },
		};
		const u32 *aao = cam->aao_cpu;
		u32 wb_r = cam->wb_r_q9 ? cam->wb_r_q9 : 920U;
		u32 wb_b = cam->wb_b_q9 ? cam->wb_b_q9 : 836U;
		u8 zcnt[12][16];
		u64 ls_r[7] = {0}, ls_g[7] = {0}, ls_b[7] = {0}, ls_wt[7] = {0};
		u32 ls_cnt[7] = {0};
		u64 fb_r = 0, fb_g = 0, fb_b = 0, fb_wt = 0;
		u64 face_r = 0, face_g = 0, face_b = 0;
		u32 awb_cnt = 0, fb_cnt = 0, face_cnt = 0;
		u32 noise_floor = (u32)n1x_calc_noise_sigma(cam);
		bool has_face_roi = (cam->face_ae_en && cam->face_conf >= 8U);
		bool have_ccm = (cam->ccm_ref[0][0] != 0 || cam->ccm_ref[1][1] != 0);
		s32 c00 = have_ccm ? cam->ccm_ref[0][0] : 691;
		s32 c01 = have_ccm ? cam->ccm_ref[0][1] : -114;
		s32 c02 = have_ccm ? cam->ccm_ref[0][2] : -65;
		s32 c10 = have_ccm ? cam->ccm_ref[1][0] : -78;
		s32 c11 = have_ccm ? cam->ccm_ref[1][1] : 731;
		s32 c12 = have_ccm ? cam->ccm_ref[1][2] : -141;
		s32 c20 = have_ccm ? cam->ccm_ref[2][0] : -8;
		s32 c21 = have_ccm ? cam->ccm_ref[2][1] : -185;
		s32 c22 = have_ccm ? cam->ccm_ref[2][2] : 705;
		u32 by, bx;
		size_t j;

		if (!cam->dma_coherent) {
			for (j = 0; j < AAO_BUF_SIZE; j += 64)
				asm volatile("dc civac, %0" :: "r"((u8 *)cam->aao_cpu + j) : "memory");
			dsb(sy);
		} else {
			dma_rmb();
		}

		memset(zcnt, 0, sizeof(zcnt));

		/* Sample 60x50 = 3,000 hardware-averaged linear RAW blocks (<35 us) */
		for (by = 0U; by < 100U; by += 2U) {
			u32 zy = (by * 12U) / 100U;
			const u32 *row = aao + (by * 120U) * 8U;
			const u32 *row_dn = aao + (min_t(u32, by + 2U, 99U) * 120U) * 8U;

			for (bx = 0U; bx < 120U; bx += 2U) {
				u32 zx = (bx * 16U) / 120U;
				const u32 *c = row + bx * 8U;
				const u32 *c_rt = row + min_t(u32, bx + 2U, 119U) * 8U;
				const u32 *c_dn = row_dn + bx * 8U;
				u32 r_raw = c[0] & 0xfffU;
				u32 g_raw = c[1] & 0xfffU;
				u32 b_raw = c[2] & 0xfffU;
				u32 rc = min_t(u32, (r_raw * wb_r) >> 9, 4095U);
				u32 gc = g_raw;
				u32 bc = min_t(u32, (b_raw * wb_b) >> 9, 4095U);
				u32 y_wb = (5U * rc + 9U * gc + 2U * bc) >> 4;
				u32 yv = gamma_lut[min_t(u32, y_wb >> 2, 1023U)];
				u32 y_rt_lin = (5U * min_t(u32, ((c_rt[0] & 0xfffU) * wb_r) >> 9, 4095U) +
						9U * (c_rt[1] & 0xfffU) +
						2U * min_t(u32, ((c_rt[2] & 0xfffU) * wb_b) >> 9, 4095U)) >> 4;
				u32 y_dn_lin = (5U * min_t(u32, ((c_dn[0] & 0xfffU) * wb_r) >> 9, 4095U) +
						9U * (c_dn[1] & 0xfffU) +
						2U * min_t(u32, ((c_dn[2] & 0xfffU) * wb_b) >> 9, 4095U)) >> 4;
				u32 y_rt = gamma_lut[min_t(u32, y_rt_lin >> 2, 1023U)];
				u32 y_dn = gamma_lut[min_t(u32, y_dn_lin >> 2, 1023U)];
				u32 raw_grad = (u32)abs((int)yv - (int)y_rt) +
					       (u32)abs((int)yv - (int)y_dn);
				u32 grad = (raw_grad > noise_floor) ? (raw_grad - noise_floor) : 0U;

				hist[yv >> 2]++;
				zone_sum[zy][zx] += (u16)yv;
				zone_edge[zy][zx] += (u16)min_t(u32, grad, 64U);
				zcnt[zy][zx]++;
				total_samples++;

				/*
				 * 2D Face-ROI skin locus from linear RAW -> 5-CT CCM -> sRGB -> BT.601 UV.
				 * Normalize dark backlit chroma (yv = 16..95, g_raw >= 20) up to 2.4x so a dark
				 * backlit face silhouette in front of bright windows retains full skin chroma!
				 */
				if (yv >= 16U && yv <= 232U && g_raw >= 20U) {
					u32 r_ccm = (u32)clamp_t(s32, ((s32)rc * c00 + (s32)gc * c01 + (s32)bc * c02 + 256) >> 9, 0, 4095);
					u32 g_ccm = (u32)clamp_t(s32, ((s32)rc * c10 + (s32)gc * c11 + (s32)bc * c12 + 256) >> 9, 0, 4095);
					u32 b_ccm = (u32)clamp_t(s32, ((s32)rc * c20 + (s32)gc * c21 + (s32)bc * c22 + 256) >> 9, 0, 4095);
					int rs = gamma_lut[r_ccm >> 2];
					int gs = gamma_lut[g_ccm >> 2];
					int bs = gamma_lut[b_ccm >> 2];
					int du = (-43 * rs - 85 * gs + 128 * bs) >> 8;
					int dv = (128 * rs - 107 * gs - 21 * bs) >> 8;
					int norm_q8 = (yv < 96U) ? (int)min_t(u32, 614U, (96U * 256U) / max_t(u32, yv, 40U)) : 256;
					int u = clamp_t(int, 128 + ((du * norm_q8) >> 8), 0, 255);
					int v = clamp_t(int, 128 + ((dv * norm_q8) >> 8), 0, 255);

					if (u >= 88 && u <= 126 && v >= 132 && v <= 178) {
						int vu_diff = v - u;

						if (vu_diff >= 12 && vu_diff <= 76) {
							zone_skin[zy][zx]++;
							zone_skin_y[zy][zx] += (u16)yv;
							if (has_face_roi &&
							    zy >= cam->face_cy && zy <= cam->face_cy + 2U &&
							    zx >= cam->face_cx && zx <= cam->face_cx + 2U &&
							    g_raw >= 64U && r_raw < 3600U &&
							    g_raw < 3600U && b_raw < 3600U) {
								face_r += r_raw;
								face_g += g_raw;
								face_b += b_raw;
								face_cnt++;
							}
						}
					}
				}

				/*
				 * 2D rotated (Xr, Yr) gate:
				 * classifies unclipped linear RAW blocks into the 7 calibrated
				 * OV08X40 illuminant boxes (separating green-tint fluorescent
				 * along Yr from Planckian Xr while rejecting saturated colors).
				 */
				if (g_raw >= 24U && r_raw >= 12U && b_raw >= 8U &&
				    r_raw < 3800U && g_raw < 3800U && b_raw < 3800U) {
					s32 xr, yr;
					u32 g8 = g_raw >> 4;
					u32 pw = pb_w[5];
					u32 pi, li;
					bool matched = false;

					n1x_awb_rgb_to_xryr(r_raw, g_raw, b_raw, &xr, &yr);
					for (pi = 0U; pi < 5U; pi++) {
						if (g8 < pb_x[pi + 1U]) {
							u32 span = pb_x[pi + 1U] - pb_x[pi];

							pw = pb_w[pi] +
							     ((g8 - pb_x[pi]) *
							      (pb_w[pi + 1U] - pb_w[pi])) / span;
							break;
						}
					}
					if (pw > 0U && xr >= -881 && xr <= 295 &&
					    yr >= -647 && yr <= -258) {
						for (li = 0U; li < 7U; li++) {
							if (xr >= awb_box[li][0] && xr <= awb_box[li][1] &&
							    yr >= awb_box[li][2] && yr <= awb_box[li][3]) {
								ls_r[li] += (u64)r_raw * pw;
								ls_g[li] += (u64)g_raw * pw;
								ls_b[li] += (u64)b_raw * pw;
								ls_wt[li] += pw;
								ls_cnt[li]++;
								awb_cnt++;
								matched = true;
								break;
							}
						}
					}
					if (!matched && xr >= -960 && xr <= 360 &&
					    yr >= -720 && yr <= -190) {
						u32 fpw = (g_raw >= 256U) ? 128U : 64U;

						fb_r += (u64)r_raw * fpw;
						fb_g += (u64)g_raw * fpw;
						fb_b += (u64)b_raw * fpw;
						fb_wt += fpw;
						fb_cnt++;
					}
				}
			}
		}

		for (gy = 0; gy < 12U; gy++)
			for (gx = 0; gx < 16U; gx++)
				zy_mean[gy][gx] = zcnt[gy][gx] ?
					(u8)(zone_sum[gy][gx] / zcnt[gy][gx]) : 0U;

		/* 2. 2D (Xr, Yr) + LV illuminant prior LV-weighted AWB — smooth every-frame update */
		if (cam->awb_settle > 0) {
			cam->awb_settle--;
		} else if (cam->awb_auto && !(cam->lock_3a & V4L2_LOCK_WHITE_BALANCE) &&
			   cam->test_pattern == 0) {
			s32 lv_idx = clamp_t(s32, (n1x_calc_scene_lv10(cam) + 5) / 10, 0, 22);
			u64 awb_r = 0, awb_g = 0, awb_b = 0, awb_wt = 0;
			u32 li;

			/* Weight each of the 7 light-source classes by LV-indexed illuminant prior */
			for (li = 0U; li < 7U; li++) {
				u32 dp = lv_illum_w[li][lv_idx];

				if (ls_wt[li] > 0ULL && dp > 0U) {
					awb_r  += (ls_r[li] * dp) >> 6;
					awb_g  += (ls_g[li] * dp) >> 6;
					awb_b  += (ls_b[li] * dp) >> 6;
					awb_wt += (ls_wt[li] * dp) >> 6;
				}
			}

			{
				bool use_primary = (awb_cnt >= 20U && awb_wt >= 512ULL);
				u64 use_r = use_primary ? awb_r : fb_r;
				u64 use_g = use_primary ? awb_g : fb_g;
				u64 use_b = use_primary ? awb_b : fb_b;
				u64 use_w = use_primary ? awb_wt : fb_wt;
				u32 raw_r_q9, raw_b_q9;
				bool have_est = false;

				if (use_w >= 256ULL && use_r >= use_w * 6ULL &&
				    use_g >= use_w * 12ULL && use_b >= use_w * 3ULL) {
					raw_r_q9 = (u32)clamp_t(u64, div64_u64(use_g * 512ULL, use_r), 330ULL, 1500ULL);
					raw_b_q9 = (u32)clamp_t(u64, div64_u64(use_g * 512ULL, use_b), 420ULL, 1920ULL);
					have_est = true;
				} else {
					/* prior neutral fallback when scene has almost zero neutral blocks */
					raw_r_q9 = (lv_idx >= 15) ? 920U : ((lv_idx <= 6) ? 669U : 867U);
					raw_b_q9 = (lv_idx >= 15) ? 836U : ((lv_idx <= 6) ? 1121U : 881U);
					have_est = true;
				}

				if (have_est) {
					u32 pl_r = 920U, pl_b = 836U;
					u32 tgt_r, tgt_b;
					int dr, db;
					int awb_div = (cam->fps > 30U) ? 10 : 6;
					bool wb_changed = false;

					/* low-neutral fallback pull when neutral count < 20 */
					if (!use_primary) {
						u32 pwb_r = (lv_idx >= 15) ? 920U : ((lv_idx <= 6) ? 669U : 867U);
						u32 pwb_b = (lv_idx >= 15) ? 836U : ((lv_idx <= 6) ? 1121U : 881U);

						raw_r_q9 = (raw_r_q9 * 3U + pwb_r + 2U) >> 2;
						raw_b_q9 = (raw_b_q9 * 3U + pwb_b + 2U) >> 2;
					}

					/*
					 * OV08X40 AWB face anchor: when neutral white
					 * blocks are scarce (<20) and a Face-ROI is locked, blend a
					 * gentle 25% illuminant anchor from canonical OV08X40 skin
					 * linear ratios to prevent wall-tint drift.
					 */
					if (!use_primary && face_cnt >= 8U &&
					    face_r >= face_cnt * 16ULL && face_b >= face_cnt * 8ULL) {
						u32 fr_q9 = (u32)clamp_t(u64, div64_u64(face_g * 635ULL, face_r), 340ULL, 1180ULL);
						u32 fb_q9 = (u32)clamp_t(u64, div64_u64(face_g * 400ULL, face_b), 680ULL, 2200ULL);

						raw_r_q9 = (raw_r_q9 * 3U + fr_q9 + 2U) >> 2;
						raw_b_q9 = (raw_b_q9 * 3U + fb_q9 + 2U) >> 2;
					}

					/* Gentle 10% Planckian anchor (preserves real green-tint CWF/Fluo Yr correction!) */
					n1x_project_planckian_wb(raw_r_q9, raw_b_q9, &pl_r, &pl_b);
					tgt_r = (raw_r_q9 * 9U + pl_r + 5U) / 10U;
					tgt_b = (raw_b_q9 * 9U + pl_b + 5U) / 10U;

					dr = (int)tgt_r - (int)cam->wb_r_q9;
					db = (int)tgt_b - (int)cam->wb_b_q9;

					if (abs(dr) > 2) {
						int step_r = clamp_t(int, dr / awb_div, -24, 24);
						if (!step_r)
							step_r = (dr > 0) ? 1 : -1;
						cam->wb_r_q9 = (u32)clamp_t(int, (int)cam->wb_r_q9 + step_r, 330, 1500);
						wb_changed = true;
					}
					if (abs(db) > 2) {
						int step_b = clamp_t(int, db / awb_div, -32, 32);
						if (!step_b)
							step_b = (db > 0) ? 1 : -1;
						cam->wb_b_q9 = (u32)clamp_t(int, (int)cam->wb_b_q9 + step_b, 420, 1920);
						wb_changed = true;
					}
					if (wb_changed) {
						u32 new_t = n1x_wb_to_cct_blend(cam->wb_r_q9, cam->wb_b_q9);

						cam->hw_dgn_dirty = true;
						if (cam->ctrl_wb_r)
							cam->ctrl_wb_r->val = cam->ctrl_wb_r->cur.val = (s32)cam->wb_r_q9;
						if (cam->ctrl_wb_b)
							cam->ctrl_wb_b->val = cam->ctrl_wb_b->cur.val = (s32)cam->wb_b_q9;
						if (new_t != cam->cur_t_cct) {
							cam->cur_t_cct = new_t;
							cam->wb_temp_k = n1x_cct_to_kelvin(new_t);
							if (cam->ctrl_wb_temp)
								cam->ctrl_wb_temp->val = cam->ctrl_wb_temp->cur.val = cam->wb_temp_k;
							cam->hw_ccm_dirty = true;
							cam->hw_lsc_dirty = true;
						}
					}
				}
			}
		}
		/*
		 * ISP8 TSF (Temporal Shading Feedback):
		 * Every 4th frame, samples AAO_R1 linear RGB on a 4x4 spatial grid,
		 * compares peripheral neutral R/G & B/G ratios against the central 2x2
		 * reference, rejects colored objects (>30% chromatic deviation), and
		 * applies gentle temporally-smoothed +/-8% chromatic shading correction
		 * directly into LSC_R1 DMA slot 3 (<40 us, ~0.03% CPU).
		 */
		if (lsc_tsf_en && cam->lsc_avail && ((++cam->lsc_tsf_frame & 3U) == 0U))
			n1x_lsc_tsf_update(cam, aao);
		goto ae_eval;
	}

	/* Fallback NV12 CPU sampler if AAO_R1 is unavailable */
	{
		u32 noise_floor = (u32)n1x_calc_noise_sigma(cam);

		for (gy = 0; gy < 48U; gy++) {
			u32 sy = ((gy * 2U + 1U) * sh) / 96U;
			u32 sy1 = min_t(u32, sy + 1U, sh - 1U);
			u32 sy_dn = min_t(u32, sy + 6U, sh - 1U);
			u32 sy_dn1 = min_t(u32, sy + 7U, sh - 1U);
			u32 zy = gy >> 2; /* 0..11 */
			const u8 *yp = y_plane + (size_t)sy * sw;
			const u8 *yp1 = y_plane + (size_t)sy1 * sw;
			const u8 *yp_dn = y_plane + (size_t)sy_dn * sw;
			const u8 *yp_dn1 = y_plane + (size_t)sy_dn1 * sw;
			const u8 *uvp = uv_plane + (size_t)(sy >> 1) * sw;

			for (gx = 0; gx < 64U; gx++) {
				u32 sx = (((gx * 2U + 1U) * sw) / 128U) & ~1U;
				u32 sx1 = min_t(u32, sx + 1U, sw - 1U);
				u32 sx_rt = min_t(u32, sx + 6U, sw - 2U);
				u32 zx = gx >> 2; /* 0..15 */
				u32 y_box = ((u32)yp[sx] + yp[sx1] + yp1[sx] + yp1[sx1] + 2U) >> 2;
				u32 y_rt = ((u32)yp[sx_rt] + yp[sx_rt + 1U] +
					    yp1[sx_rt] + yp1[sx_rt + 1U] + 2U) >> 2;
				u32 y_dn = ((u32)yp_dn[sx] + yp_dn[sx1] +
					    yp_dn1[sx] + yp_dn1[sx1] + 2U) >> 2;
				u32 raw_grad = (u32)abs((int)y_box - (int)y_rt) +
					       (u32)abs((int)y_box - (int)y_dn);
				u32 grad = (raw_grad > noise_floor) ?
					   (raw_grad - noise_floor) : 0U;
				u32 yv = cam->ae_unmap_lut[min_t(u32, y_box, 255U)];
				u32 u = uvp[sx];
				u32 v = uvp[sx + 1U];

				if (sat > 0 && sat != 100) {
					u = (u32)clamp_t(int, 128 + (((int)u - 128) * 100) / sat, 0, 255);
					v = (u32)clamp_t(int, 128 + (((int)v - 128) * 100) / sat, 0, 255);
				}

				hist[yv >> 2]++;
				zone_sum[zy][zx] += (u16)yv;
				zone_edge[zy][zx] += (u16)min_t(u32, grad, 64U);
				total_samples++;

				/* Per-zone skin-locus accumulator across warm indoor (2400K) to D65 */
				if (yv >= 28U && yv <= 232U &&
				    u >= 88U && u <= 126U && v >= 132U && v <= 178U) {
					int vu_diff = (int)v - (int)u;

					if (vu_diff >= 12 && vu_diff <= 76) {
						zone_skin[zy][zx]++;
						zone_skin_y[zy][zx] += (u16)yv;
					}
				}

				/* Unclipped neutral white/gray gate up to Y=246 for Planckian AWB */
				if (yv >= 28U && yv <= 246U) {
					u32 chroma_dist = (u32)abs((int)u - 128) +
							  (u32)abs((int)v - 128);

					if (chroma_dist <= 32U) {
						u32 pw = (yv >= 110U) ? 2U : 1U;

						awb_u += u * pw;
						awb_v += v * pw;
						awb_w += pw;
						awb_n++;
					}
					if (chroma_dist <= 76U) {
						fb_u += u;
						fb_v += v;
						fb_n++;
					}
				}
			}
		}
	}

	for (gy = 0; gy < 12U; gy++)
		for (gx = 0; gx < 16U; gx++)
			zy_mean[gy][gx] = (u8)(zone_sum[gy][gx] >> 4);

	/* 2. Planckian-constrained Gray-World AWB (with vblank settle guard & 3A lock) */
	if ((cam->frame_cnt & 1U) == 0U) {
	if (cam->awb_settle > 0) {
		cam->awb_settle--;
	} else if (cam->awb_auto && !(cam->lock_3a & V4L2_LOCK_WHITE_BALANCE) &&
		   sat > 0) {
		u32 use_u = (awb_n >= 24U) ? awb_u : fb_u;
		u32 use_v = (awb_n >= 24U) ? awb_v : fb_v;
		u32 use_w = (awb_n >= 24U) ? awb_w : fb_n;

		if (use_w >= 16U) {
			int mean_u = (int)(use_u / use_w);
			int mean_v = (int)(use_v / use_w);
			int err_v = 128 - mean_v; /* >0 => boost Red */
			int err_u = 128 - mean_u; /* >0 => boost Blue */
			bool wb_changed = false;

			if (abs(err_v) > 2) {
				int lim_r = (abs(err_v) > 8) ? 48 : 16;
				int step_r = clamp_t(int, err_v * 4, -lim_r, lim_r);
				u32 nr = (u32)clamp_t(int, (int)cam->wb_r_q9 + step_r,
						      256, 2048);

				if (nr != cam->wb_r_q9) {
					cam->wb_r_q9 = nr;
					wb_changed = true;
				}
			}
			if (abs(err_u) > 2) {
				int lim_b = (abs(err_u) > 8) ? 48 : 16;
				int step_b = clamp_t(int, err_u * 4, -lim_b, lim_b);
				u32 nb = (u32)clamp_t(int, (int)cam->wb_b_q9 + step_b,
						      256, 2048);

				if (nb != cam->wb_b_q9) {
					cam->wb_b_q9 = nb;
					wb_changed = true;
				}
			}
			if (wb_changed) {
				u32 new_t = n1x_wb_to_cct_blend(cam->wb_r_q9,
								cam->wb_b_q9);

				cam->hw_dgn_dirty = true;
				/* 3A already runs every 2nd frame, matching DGN_R1 SOF latch */
				cam->awb_settle = (abs(err_u) <= 6 && abs(err_v) <= 6) ? 1U : 0U;
				if (abs((int)new_t - (int)cam->cur_t_cct) >= 12) {
					cam->cur_t_cct = new_t;
					cam->hw_ccm_dirty = true;
					cam->hw_lsc_dirty = true;
				}
			}
		}
	}
	}

	/* 3. Compute scene percentiles for LTM dynamic range & DSLR Matrix AE */
ae_eval:
	if (total_samples > 0) {
		u32 t_p20 = (total_samples * 80U) / 100U;
		u32 t_p75 = (total_samples * 25U) / 100U;
		u32 t_p85 = (total_samples * 15U) / 100U;
		u32 t_p94 = (total_samples * 6U) / 100U;
		u32 acc = 0, y_p20 = 0, y_p75 = 0, y_p85 = 0, y_p94 = 0;
		int bin;

		for (bin = 63; bin >= 0; bin--) {
			u32 bin_y = (u32)(bin << 2) + 2U;

			acc += hist[bin];
			if (!y_p94 && acc >= t_p94)
				y_p94 = bin_y;
			if (!y_p85 && acc >= t_p85)
				y_p85 = bin_y;
			if (!y_p75 && acc >= t_p75)
				y_p75 = bin_y;
			if (!y_p20 && acc >= t_p20) {
				y_p20 = bin_y;
				break;
			}
		}

		/* Update optional 2D LTM local illumination map when LTM is enabled */
		if (cam->ltm_level > 0)
			n1x_update_zone_tone_map(cam, zy_mean,
						 (y_p85 > y_p20) ? (y_p85 - y_p20) : 0U);

		/*
		 * 4. Spatial 2D Connected Face-ROI Detection & Tracking across 16x12:
		 * Slide a 3x3 head window anywhere in the frame (by=0..9, bx=0..13).
		 * A true 3D human face requires BOTH:
		 * - Connected multi-zone skin blob (>=3 active zones, >=20 samples)
		 * - Internal facial detail/contrast (eyes/brows/glasses/mouth:
		 * edge energy >= 70 or intra-box luma range >= 20), rejecting
		 * flat beige walls, doors, or warm background surfaces.
		 */
		if (!cam->face_ae_en) {
			cam->face_conf = 0;
			cam->face_skin_ymax = 0;
			cam->skin_ema_q4 = 0;
		} else {
			static const u8 face_row_w[10] = { 5, 8, 10, 10, 10, 10, 9, 8, 7, 6 };
			static const u8 face_col_w[14] = { 6, 7, 8, 9, 10, 10, 10, 10, 10, 10, 9, 8, 7, 6 };
			u32 best_score = 0, best_bx = 0, best_by = 0;
			u32 best_skin_y = 0, best_skin_n = 0, best_skin_ymax = 0;
			u32 row0_skin_cols = 0;
			u32 by, bx, dy, dx;

			for (bx = 0; bx < 16U; bx++) {
				if (zone_skin[0][bx] >= 6U)
					row0_skin_cols++;
			}

			for (by = 0; by <= 9U; by++) {
				for (bx = 0; bx <= 13U; bx++) {
					u32 b_skin = 0, b_zones = 0, b_sy = 0, b_edge = 0, b_sk_ymax = 0;
					u32 flank_l = 0, flank_r = 0, flank_skin, iso_skin;
					u32 y_min = 255U, y_max = 0U, score;

					for (dy = 0; dy < 3U; dy++) {
						for (dx = 0; dx < 3U; dx++) {
							u32 sk = zone_skin[by + dy][bx + dx];
							u32 zm = zy_mean[by + dy][bx + dx];

							b_skin += sk;
							if (sk >= 3U) {
								u32 z_sy = zone_skin_y[by + dy][bx + dx] / sk;

								b_zones++;
								if (z_sy > b_sk_ymax)
									b_sk_ymax = z_sy;
							}
							b_sy += zone_skin_y[by + dy][bx + dx];
							b_edge += zone_edge[by + dy][bx + dx];
							if (zm < y_min)
								y_min = zm;
							if (zm > y_max)
								y_max = zm;
						}
						if (bx >= 2U)
							flank_l += zone_skin[by + dy][bx - 2U];
						else if (bx == 1U)
							flank_l += zone_skin[by + dy][0];
						if (bx + 4U <= 15U)
							flank_r += zone_skin[by + dy][bx + 4U];
						else if (bx + 3U <= 15U)
							flank_r += zone_skin[by + dy][15];
					}
					if (b_zones < 3U || b_skin < 18U)
						continue;
					if (b_edge < 46U && !(b_edge >= 26U && (y_max - y_min) >= 24U))
						continue;
					/* Reject wide ceiling/wall slabs extending horizontally on both sides */
					if (by == 0U && row0_skin_cols >= 8U && flank_l >= 14U && flank_r >= 14U)
						continue;

					flank_skin = flank_l + flank_r;
					iso_skin = (b_skin > flank_skin) ? (b_skin - flank_skin) : (b_skin >> 2);
					score = iso_skin * 6U + b_skin * 2U + min_t(u32, b_edge, 220U);
					score = (score * (u32)face_row_w[by] * (u32)face_col_w[bx]) / 100U;
					if (by == 0U && row0_skin_cols >= 7U)
						score >>= 1;

					/* Temporal tracking lock bonus near previous Face-ROI */
					if (cam->face_conf > 0 &&
					    abs((int)bx - (int)cam->face_cx) <= 2 &&
					    abs((int)by - (int)cam->face_cy) <= 2)
						score = (score * 5U) >> 2;

					if (score > best_score) {
						best_score = score;
						best_bx = bx;
						best_by = by;
						best_skin_y = b_sy;
						best_skin_n = b_skin;
						best_skin_ymax = b_sk_ymax;
					}
				}
			}

			if (best_score > 0 && best_skin_n > 0) {
				u32 f_y = best_skin_y / best_skin_n;
				u32 f_ymax = max_t(u32, best_skin_ymax, f_y);

				cam->face_cx = (u8)best_bx;
				cam->face_cy = (u8)best_by;
				cam->face_luma = cam->face_conf ?
					(u8)((cam->face_luma * 3U + f_y + 2U) >> 2) :
					(u8)f_y;
				cam->face_skin_ymax = cam->face_conf ?
					(u8)((cam->face_skin_ymax * 3U + f_ymax + 2U) >> 2) :
					(u8)f_ymax;
				cam->face_conf = min_t(u8, cam->face_conf + 1U, 16U);
			} else if (cam->face_conf > 0) {
				/* Hold tracked ROI briefly across head turns, fading smoothly */
				u32 roi_sum = 0;

				cam->face_conf--;
				for (dy = 0; dy < 3U; dy++)
					for (dx = 0; dx < 3U; dx++)
						roi_sum += zy_mean[min_t(u32, cam->face_cy + dy, 11U)]
								  [min_t(u32, cam->face_cx + dx, 15U)];
				cam->face_luma = (u8)((cam->face_luma * 3U + (roi_sum / 9U) + 2U) >> 2);
			}
		}

		/* Wait for CMOS rolling-shutter pipeline latency after manual/mode reset only */
		if (cam->ae_settle > 0) {
			u32 max_ag_s = n1x_max_again(cam);
			u32 cur_ag_s = clamp_t(u32, cam->cur_again, 0x0100U, max_ag_s);
			u32 cur_dg_q12_s = clamp_t(u32, cam->ae_dgain_q12 ? cam->ae_dgain_q12 :
						   ((cam->cur_dgain ? cam->cur_dgain : 256U) << 4),
						   4096U, 32768U);

			cam->ae_energy_hist[cam->frame_cnt & 7U] =
				max_t(u64, 1ULL,
				      div_u64((u64)cam->cur_exp * (u64)cur_ag_s * (u64)cur_dg_q12_s + 8ULL, 16U));
			cam->ae_settle--;
			return;
		}

		/* 5. DSLR 192-Zone Evaluative Matrix / Metering Mode Auto-Exposure */
		if (cam->ae_auto && !(cam->lock_3a & V4L2_LOCK_EXPOSURE)) {
			u32 zone_cap = (cam->backlight_comp <= 0) ? 240U :
				       ((cam->backlight_comp >= 2) ? 155U : 175U);
			u32 p85_cap  = (cam->backlight_comp <= 0) ? 210U :
				       ((cam->backlight_comp >= 2) ? 242U : 228U);
			u32 p94_cap  = (cam->backlight_comp <= 0) ? 232U :
				       ((cam->backlight_comp >= 2) ? 252U : 245U);
			u32 dark_floor = (y_p75 >= 75U &&
					  cam->ae_metering != V4L2_EXPOSURE_METERING_SPOT) ?
					 min_t(u32, 115U, (y_p75 * 52U) / 100U) : 0U;
			u64 sum_y_w = 0, w_tot = 0;
			u32 raw_face_q4 = 0, face_pct = 0;
			u32 y_cw, y_meter, y_target;
			u32 l_meter, l_target, ratio_scene_q10, ratio_p85_q10, ratio_p94_q10, ratio_q10;

			for (gy = 0; gy < 12U; gy++) {
				for (gx = 0; gx < 16U; gx++) {
					u32 zy = zy_mean[gy][gx];
					u32 w = 1U;

					switch (cam->ae_metering) {
					case V4L2_EXPOSURE_METERING_AVERAGE:
						w = 4U;
						zy = min_t(u32, zy, zone_cap);
						break;
					case V4L2_EXPOSURE_METERING_SPOT:
						w = (gy >= 4U && gy <= 7U &&
						     gx >= 6U && gx <= 9U) ? 16U : 0U;
						break;
					case V4L2_EXPOSURE_METERING_CENTER_WEIGHTED:
						w = (gy >= 2U && gy <= 8U &&
						     gx >= 4U && gx <= 11U) ? 6U : 1U;
						zy = clamp_t(u32, zy, dark_floor, zone_cap);
						break;
					case V4L2_EXPOSURE_METERING_MATRIX:
					default: {
						/*
						 * DSLR Evaluative weight: spatial portrait
						 * prior * in-focus edge/detail activity so
						 * sharp foreground subjects outweigh flat
						 * walls and dark clothing.
						 */
						u32 sp_w = (u32)row_spatial_w[gy] *
							   (u32)col_spatial_w[gx];
						u32 ed_w = 2U + min_t(u32,
								      zone_edge[gy][gx] >> 5,
								      6U);

						w = sp_w * ed_w;
						zy = clamp_t(u32, zy, dark_floor, zone_cap);
						break;
					}
					}

					if (w) {
						sum_y_w += (u64)zy * w;
						w_tot += w;
					}
				}
			}
			if (!w_tot)
				return;

			y_cw = (u32)div64_u64(sum_y_w, w_tot);

			/* In Matrix / Center-Weighted mode, smoothly focus onto tracked 2D Face-ROI (up to 85% weight) */
			if (cam->face_ae_en &&
			    cam->ae_metering != V4L2_EXPOSURE_METERING_SPOT &&
			    cam->face_conf > 0)
				raw_face_q4 = ((u32)cam->face_conf * 1360U) / 16U;
			cam->skin_ema_q4 = (cam->skin_ema_q4 * 7U + raw_face_q4 + 4U) >> 3;
			face_pct = cam->skin_ema_q4 >> 4; /* 0..85 */

			if (face_pct > 0) {
				y_meter = ((u32)cam->face_luma * face_pct +
					   y_cw * (100U - face_pct) + 50U) / 100U;
			} else {
				y_meter = y_cw;
			}
			/*
			 * OV08X40 AE flow LV target curve:
			 * Normal/bright LV (>= 3.0): 120 sRGB (47/255 linear)
			 * Very low light (LV < 3.0): gently taper down to 108 sRGB so dark
			 * scenes stay natural without excessive ISO noise amplification,
			 * +Face AE natural skin target (+8 -> 128 sRGB), +backlit ratio lift
			 * on the non-face scene portion.
			 */
			{
				s32 lv10 = n1x_calc_scene_lv10(cam);
				u32 base_tgt = (lv10 >= 30) ? 120U :
					       (lv10 <= -10) ? 108U :
					       (u32)(108 + ((lv10 + 10) * 12) / 40);

				y_target = base_tgt + (8U * face_pct) / 85U;
			}
			if (cam->backlight_comp >= 1 &&
			    cam->ae_metering != V4L2_EXPOSURE_METERING_SPOT) {
				u32 l_hi = inv_srgb_q12[min_t(u32, y_p94, 255U)];
				u32 l_lo = max_t(u32, inv_srgb_q12[min_t(u32, y_p20, 255U)], 64U);
				u32 bl_ratio_pm = (l_hi * 1000U) / l_lo;

				if (bl_ratio_pm > 1500U) {
					u32 max_bl = (cam->backlight_comp >= 2) ? 14U : 10U;
					u32 bl_add = min_t(u32, max_bl,
							   ((bl_ratio_pm - 1500U) * max_bl) / 4500U);

					y_target += (bl_add * (85U - face_pct)) / 85U;
				}
			}

			{
				/* Half-stop EV compensation table (-2.0..+2.0 EV in Q8, 256 = 0.0 EV) */
				static const u16 ev_mult_q8[9] = {
					64, 91, 128, 181, 256, 362, 512, 724, 1024
				};
				u32 ev_idx = (u32)clamp_t(s32, cam->ev_bias_idx, 0, 8);

				l_target = clamp_t(u32,
						   ((u32)inv_srgb_q12[min_t(u32, y_target, 255U)] *
						    (u32)ev_mult_q8[ev_idx]) >> 8,
						   24U, 3700U);
				if (ev_idx > 4U) {
					p85_cap = min_t(u32, 252U, p85_cap + (ev_idx - 4U) * 6U);
					p94_cap = min_t(u32, 254U, p94_cap + (ev_idx - 4U) * 3U);
				}
			}
			l_meter = max_t(u32, inv_srgb_q12[min_t(u32, y_meter, 255U)], 8U);
			ratio_scene_q10 = clamp_t(u32, (l_target << 10) / l_meter,
						  128U, (y_meter < 40U) ? 6144U : 4096U);

			if (cam->ae_metering == V4L2_EXPOSURE_METERING_SPOT) {
				ratio_q10 = ratio_scene_q10;
			} else {
				u32 ev_idx = (u32)clamp_t(s32, cam->ev_bias_idx, 0, 8);

				ratio_p85_q10 = ((u32)inv_srgb_q12[p85_cap] << 10) /
						max_t(u32, inv_srgb_q12[min_t(u32, y_p85, 255U)], 16U);
				ratio_p94_q10 = ((u32)inv_srgb_q12[p94_cap] << 10) /
						max_t(u32, inv_srgb_q12[min_t(u32, y_p94, 255U)], 16U);
				/* Explicit user +EV override permits background highlights to clip */
				if (ev_idx > 4U) {
					static const u16 pos_ev_q8[5] = { 256, 362, 512, 724, 1024 };
					u32 mult = pos_ev_q8[ev_idx - 4U];

					ratio_p85_q10 = (ratio_p85_q10 * mult) >> 8;
					ratio_p94_q10 = (ratio_p94_q10 * mult) >> 8;
				}
				if (face_pct > 0U) {
					/*
					 * When Face-ROI is locked, override background window highlight
					 * caps (p85/p94) so bright backlighting behind the user never keep the
					 * face in silhouette, while guarding skin highlights inside the
					 * Face-ROI (<= sRGB 218) from clipping!
					 */
					u32 ratio_bg_oe = min(ratio_p85_q10, ratio_p94_q10);
					u32 f_hi = max_t(u32, cam->face_skin_ymax, cam->face_luma);
					u32 ratio_face_hi = ((u32)inv_srgb_q12[218] << 10) /
							    max_t(u32, inv_srgb_q12[min_t(u32, f_hi, 255U)], 16U);
					u32 ratio_oe = (face_pct >= 85U) ? ratio_face_hi :
						       ((ratio_bg_oe * (85U - face_pct) +
							 ratio_face_hi * face_pct + 42U) / 85U);

					ratio_q10 = min(ratio_scene_q10, ratio_oe);
				} else {
					ratio_q10 = min3(ratio_scene_q10, ratio_p85_q10, ratio_p94_q10);
				}
			}
			ratio_q10 = clamp_t(u32, ratio_q10, 128U,
					    (y_meter < 40U) ? 6144U : 4096U);

			/*
			 * ISP8 3A per-frame smooth AE with 3-frame exposure
			 * history ringbuffer: compute latency-invariant scene target
			 * e_des = e_captured * ratio_q10 from the exact (exp*ag*dg) that
			 * exposed THIS frame (frame_cnt - 3), then glide e_cur -> e_des
			 * smoothly on EVERY frame (25/30/50/60 Hz) with zero 4 Hz stepping
			 * and zero latency overshoot!
			 */
			{
				u32 max_ag = n1x_max_again(cam);
				u32 cur_dg_q12 = clamp_t(u32, cam->ae_dgain_q12 ? cam->ae_dgain_q12 :
							 ((cam->cur_dgain ? cam->cur_dgain : 256U) << 4),
							 4096U, 32768U);
				u32 cur_ag = clamp_t(u32, cam->cur_again, 0x0100U, max_ag);
				u64 e_cur = max_t(u64, 1ULL,
						  div_u64((u64)cam->cur_exp * (u64)cur_ag *
							  (u64)cur_dg_q12 + 8ULL, 16U));
				u64 e_min = 8ULL * 0x0100ULL * 256ULL;
				u64 e_captured, e_des, e_next, e_applied;
				s64 delta, diff_des;
				u16 new_vts;
				u32 new_exp, new_ag, new_dg_q12, new_dm_key;
				u32 err_q10;
				bool sensor_changed, fast_fps = (cam->fps > 30U);
				s64 damp;
				u32 hi;

				if (!cam->ae_hist_valid || cam->frame_cnt <= 3U) {
					for (hi = 0U; hi < 8U; hi++)
						cam->ae_energy_hist[hi] = e_cur;
					cam->ae_des_ema = e_cur;
					cam->ae_stable_cnt = 0U;
					cam->ae_hist_valid = true;
				}
				e_captured = cam->ae_energy_hist[(cam->frame_cnt - 3U) & 7U];
				if (!e_captured)
					e_captured = e_cur;
				e_des = div_u64(e_captured * (u64)ratio_q10 + 512ULL, 1024U);
				if (!cam->ae_des_ema)
					cam->ae_des_ema = e_des;
				else
					cam->ae_des_ema = (cam->ae_des_ema * 2ULL + e_des * 2ULL + 2ULL) >> 2;
				diff_des = (s64)cam->ae_des_ema - (s64)e_cur;

				/*
				 * Continuous per-frame smooth convergence without mid-ramp staircase locking:
				 * stay unlocked throughout the entire transition, engaging steady-state micro-lock
				 * ONLY after 12+ consecutive frames settled within +/-1.5% of final target.
				 */
				if (cam->ae_locked) {
					if (ratio_q10 >= 990U && ratio_q10 <= 1058U) {
						cam->ae_energy_hist[cam->frame_cnt & 7U] = e_cur;
						cam->ae_des_ema = e_cur;
						return;
					}
					cam->ae_locked = false;
					cam->ae_stable_cnt = 0U;
				} else if (ratio_q10 >= 1008U && ratio_q10 <= 1040U &&
					   (u64)abs(diff_des) * 64ULL <= e_cur) {
					if (++cam->ae_stable_cnt >= 12U) {
						cam->ae_locked = true;
						cam->ae_energy_hist[cam->frame_cnt & 7U] = e_cur;
						cam->ae_des_ema = e_cur;
						return;
					}
				} else {
					cam->ae_stable_cnt = 0U;
				}

				/* FPS-normalized continuous sub-perceptual per-frame glide (30/50/60 Hz) */
				err_q10 = (ratio_q10 > 1024U) ? (ratio_q10 - 1024U) : (1024U - ratio_q10);
				if (fast_fps)
					damp = (ratio_q10 < 384U) ? 8LL : ((err_q10 < 350U) ? 3LL : 4LL);
				else
					damp = (ratio_q10 < 384U) ? 13LL : ((err_q10 < 350U) ? 5LL : 7LL);

				delta = div_s64(diff_des * damp, 100);
				if (delta >= 0) {
					u64 max_step = div_u64(e_cur * (fast_fps ? 5ULL : 8ULL), 100U);

					if (y_meter < 28U)
						max_step = div_u64(e_cur * (fast_fps ? 7ULL : 11ULL), 100U);
					e_next = e_cur + min_t(u64, (u64)delta, max_step);
				} else {
					u64 max_down = div_u64(e_cur * ((ratio_q10 < 384U) ?
									(fast_fps ? 10ULL : 15ULL) :
									(fast_fps ? 5ULL : 8ULL)),
							       100U);
					u64 step = min_t(u64, (u64)(-delta), max_down);

					e_next = (e_cur > e_min + step) ? (e_cur - step) : e_min;
				}

				if (diff_des > 0 && e_next <= e_cur)
					e_next = e_cur + max_t(u64, 4096ULL, e_cur >> 10);
				else if (diff_des < 0 && e_next >= e_cur)
					e_next = (e_cur > e_min + 4096ULL) ?
						 (e_cur - max_t(u64, 1ULL, e_cur >> 10)) : e_min;

				n1x_ae_decompose_pline(cam, e_next, &new_vts,
						       &new_exp, &new_ag, &new_dg_q12);
				n1x_save_ae_energy(cam, new_exp, new_ag, (new_dg_q12 + 8U) >> 4);

				sensor_changed = (new_vts != cam->cur_vts ||
						  new_exp != cam->cur_exp ||
						  new_ag != cam->cur_again);
				if (sensor_changed || new_dg_q12 != cam->ae_dgain_q12) {
					int d_param = READ_ONCE(ae_dgn_delay);
					u32 d = (d_param < 0) ? 0U :
						min_t(u32, (u32)d_param, 3U);

					if (sensor_changed) {
						cam->cur_vts = new_vts;
						cam->cur_exp = new_exp;
						cam->cur_again = new_ag;
						cam->hw_obc_dirty = true;
						if (cam->cur_t_cct < 180U)
							cam->hw_ccm_dirty = true;
						ov_set_vts_exposure_gain_async(cam, new_vts,
									       new_exp, new_ag);
					}
					cam->ae_dgain_q12 = new_dg_q12;
					if (d == 0U || !cam->p1_cur_seq) {
						if (new_dg_q12 != cam->cur_dgain_q12) {
							cam->cur_dgain_q12 = new_dg_q12;
							cam->cur_dgain = (new_dg_q12 + 8U) >> 4;
							cam->hw_dgn_dirty = true;
							cam->hw_obc_dirty = true;
						}
					} else {
						u32 target_seq = cam->p1_cur_seq + d;

						if (!target_seq)
							target_seq = 1U;
						cam->dgn_ring_q12[target_seq & 7U] = new_dg_q12;
						cam->dgn_ring_seq[target_seq & 7U] = target_seq;
					}
					n1x_sync_ae_ctrls(cam);
				}
				e_applied = max_t(u64, 1ULL,
						  div_u64((u64)cam->cur_exp * (u64)cam->cur_again *
							  (u64)max_t(u32, cam->ae_dgain_q12, 4096U) + 8ULL,
							  16U));
				cam->ae_energy_hist[cam->frame_cnt & 7U] = e_applied;
				new_dm_key = n1x_calc_dm_key(cam);
				if (new_dm_key != cam->cur_dm_key)
					cam->hw_dm_dirty = true;
				if (n1x_calc_bpc_w_q8(cam) != cam->cur_bpc_w_q8)
					cam->hw_bpc_dirty = true;
				if (n1x_calc_rnr_key(cam) != cam->cur_rnr_key)
					cam->hw_rnr_dirty = true;
				/* LV-adaptive LSC ratio: dynamically update LSC_RATIO (6..32 / 32) from scene LV */
				if (cam->lsc_avail &&
				    n1x_calc_lsc_ratio(cam) != cam->cur_lsc_ratio)
					cam->hw_lsc_dirty = true;
			}
		}
	}
}

static inline u8 n1x_tone_eval_fast(const u16 *lut0, const u16 *lut1,
				    u32 bf, u32 dn, u32 dither4)
{
	/* Branchless 12-bit Q4 tone lookup: t0..t1 <= 4080, dither4 <= 14 => >>4 <= 255 */
	u32 t0 = lut0[dn];

	return (u8)((t0 + (((lut1[dn] - t0) * bf) >> 8) + dither4) >> 4);
}

static void n1x_build_row_boost(const struct n1x_cam_dev *cam, u32 ry, u32 dh,
				u32 row_b_q8[17])
{
	u32 fy = (dh > 1U) ? ((ry * 11U << 8) / (dh - 1U)) : 0U;
	u32 zy0 = min_t(u32, fy >> 8, 10U);
	u32 zy1 = zy0 + 1U;
	u32 wy = fy & 255U;
	u32 zx;

	for (zx = 0; zx < 16U; zx++) {
		u32 gx_idx = (cam->hflip && !cam->use_hw_isp) ? (15U - zx) : zx;
		u32 b0 = cam->zone_boost_q8[zy0][gx_idx];
		u32 b1 = cam->zone_boost_q8[zy1][gx_idx];

		row_b_q8[zx] = min_t(u32, (b0 * (256U - wy) + b1 * wy + 128U) >> 8, 3840U);
	}
	row_b_q8[16] = row_b_q8[15];
}

static void n1x_process_slice(struct n1x_cam_dev *cam, const u8 *nv12, u8 *dst,
			      u32 y_start, u32 y_end, bool tnr_ready, bool hw_p2_done)
{
	/*
	 * Parallel slice worker: when Pass-2 HW IMGSYS DIP_A ran (hw_p2_done=true),
	 * all TNR/SNRS/SNR/NDG/TNC(C3D+HFE+HFR)/EECNR(EE+CNR+ABF)/ANS(AKS+SPK)
	 * have already completed in silicon, so CPU performs zero DSP loops (only
	 * branchless 64-bit NV12->YUYV packing or optional HFlip/VFlip/SW-Zoom).
	 */
	u32 dw = cam->fmt.width;
	u32 dh = cam->fmt.height;
	bool out_nv12 = (cam->fmt.pixelformat == V4L2_PIX_FMT_NV12);
	const u8 *y_plane = nv12;
	const u8 *uv_plane = nv12 + (size_t)dw * dh;
	int tnr_lvl = (!hw_p2_done && tnr && cam->tnr_level > 0) ?
		      clamp_t(int, (cam->tnr_level + 2) / 3, 1, 3) : 0;
	bool use_tnr = (tnr_lvl > 0) && cam->raw16;
	bool use_cnr = !hw_p2_done && cam->cnr_en;
	bool use_spatial = (!cam->use_hw_isp && cam->ltm_level > 0);
	int sigma_y = n1x_calc_noise_sigma(cam);
	u8 *tnr_y = use_tnr ? (u8 *)cam->raw16 : NULL;
	u8 *tnr_uv = use_tnr ? (tnr_y + (size_t)dw * dh) : NULL;
	u8 *dst_uv_plane = out_nv12 ? (dst + (size_t)dw * dh) : NULL;
	u32 nwords = dw >> 2;
	u32 uv_rows = dh >> 1;
	u32 fx_step2 = (dw > 2U) ? ((15U << 16) / (dw - 2U)) : 0U;
	u32 zoom_q8 = (hw_p2_done && cam->pqdip_zoomed) ? 256U : max_t(u32, cam->sw_zoom_q8, 256U);
	u32 ry, x;

	/* Residual >1:1 center-crop bilinear digital zoom path when zoom exceeds 1:1 sensor pixels */
	if (zoom_q8 > 256U) {
		u32 zw_q8 = (dw << 16) / zoom_q8;
		u32 zh_q8 = (dh << 16) / zoom_q8;
		u32 x0_q8 = ((dw << 8) - zw_q8) >> 1;
		u32 y0_q8 = ((dh << 8) - zh_q8) >> 1;
		u32 step_q8 = 65536U / zoom_q8;
		u32 uvw = dw >> 1;
		u32 uvh = dh >> 1;

		for (ry = y_start; ry + 1U < y_end; ry += 2U) {
			u32 uvr = ry >> 1;
			u32 out_ry0 = (cam->vflip && !cam->use_hw_isp) ? (dh - 1U - ry) : ry;
			u32 out_ry1 = (cam->vflip && !cam->use_hw_isp) ? (dh - 2U - ry) : (ry + 1U);
			u32 sy0_q8 = y0_q8 + out_ry0 * step_q8;
			u32 sy1_q8 = y0_q8 + out_ry1 * step_q8;
			u32 r0_y0 = min_t(u32, sy0_q8 >> 8, dh - 1U);
			u32 r0_y1 = min_t(u32, r0_y0 + 1U, dh - 1U);
			u32 r0_fy = sy0_q8 & 255U;
			u32 r1_y0 = min_t(u32, sy1_q8 >> 8, dh - 1U);
			u32 r1_y1 = min_t(u32, r1_y0 + 1U, dh - 1U);
			u32 r1_fy = sy1_q8 & 255U;
			const u8 *yr00 = y_plane + (size_t)r0_y0 * dw;
			const u8 *yr01 = y_plane + (size_t)r0_y1 * dw;
			const u8 *yr10 = y_plane + (size_t)r1_y0 * dw;
			const u8 *yr11 = y_plane + (size_t)r1_y1 * dw;
			u32 cuy_q8 = sy0_q8 >> 1;
			u32 uy0 = min_t(u32, cuy_q8 >> 8, uvh - 1U);
			u32 uy1 = min_t(u32, uy0 + 1U, uvh - 1U);
			u32 ufy = cuy_q8 & 255U;
			const u8 *uvr0 = uv_plane + (size_t)uy0 * dw;
			const u8 *uvr1 = uv_plane + (size_t)uy1 * dw;
			u32 *ty0 = use_tnr ? (u32 *)(tnr_y + (size_t)ry * dw) : NULL;
			u32 *ty1 = use_tnr ? (u32 *)(tnr_y + (size_t)(ry + 1U) * dw) : NULL;
			u32 *tuv = use_tnr ? (u32 *)(tnr_uv + (size_t)uvr * dw) : NULL;

			for (x = 0; x < dw; x += 4U) {
				u32 idx4 = x >> 2;
				u32 d0[4], d1[4], cu[2], cv[2];
				u32 y4_0, y4_1, uv4;
				u32 d00, d01, d02, d03, d10, d11, d12, d13;
				u32 u0, v0, u1, v1;
				bool luma_stat = false;
				u32 ym = 128U;
				int k;

				for (k = 0; k < 4; k++) {
					u32 ox = (cam->hflip && !cam->use_hw_isp) ? (dw - 1U - (x + (u32)k)) : (x + (u32)k);
					u32 sx_q8 = x0_q8 + ox * step_q8;
					u32 ix0 = min_t(u32, sx_q8 >> 8, dw - 1U);
					u32 ix1 = min_t(u32, ix0 + 1U, dw - 1U);
					u32 fx_q8 = sx_q8 & 255U;
					u32 yt0 = ((u32)yr00[ix0] * (256U - fx_q8) + (u32)yr00[ix1] * fx_q8) >> 8;
					u32 yb0 = ((u32)yr01[ix0] * (256U - fx_q8) + (u32)yr01[ix1] * fx_q8) >> 8;
					u32 yt1 = ((u32)yr10[ix0] * (256U - fx_q8) + (u32)yr10[ix1] * fx_q8) >> 8;
					u32 yb1 = ((u32)yr11[ix0] * (256U - fx_q8) + (u32)yr11[ix1] * fx_q8) >> 8;

					d0[k] = (yt0 * (256U - r0_fy) + yb0 * r0_fy + 128U) >> 8;
					d1[k] = (yt1 * (256U - r1_fy) + yb1 * r1_fy + 128U) >> 8;
					if (!(k & 1)) {
						u32 cux_q8 = sx_q8 >> 1;
						u32 ux0 = min_t(u32, cux_q8 >> 8, uvw - 1U);
						u32 ux1 = min_t(u32, ux0 + 1U, uvw - 1U);
						u32 ufx = cux_q8 & 255U;
						u32 ut = ((u32)uvr0[ux0 * 2U] * (256U - ufx) +
							  (u32)uvr0[ux1 * 2U] * ufx) >> 8;
						u32 ub = ((u32)uvr1[ux0 * 2U] * (256U - ufx) +
							  (u32)uvr1[ux1 * 2U] * ufx) >> 8;
						u32 vt = ((u32)uvr0[ux0 * 2U + 1U] * (256U - ufx) +
							  (u32)uvr0[ux1 * 2U + 1U] * ufx) >> 8;
						u32 vb = ((u32)uvr1[ux0 * 2U + 1U] * (256U - ufx) +
							  (u32)uvr1[ux1 * 2U + 1U] * ufx) >> 8;

						cu[k >> 1] = (ut * (256U - ufy) + ub * ufy + 128U) >> 8;
						cv[k >> 1] = (vt * (256U - ufy) + vb * ufy + 128U) >> 8;
					}
				}

				y4_0 = d0[0] | (d0[1] << 8) | (d0[2] << 16) | (d0[3] << 24);
				y4_1 = d1[0] | (d1[1] << 8) | (d1[2] << 16) | (d1[3] << 24);
				uv4  = cu[0] | (cv[0] << 8) | (cu[1] << 16) | (cv[1] << 24);

				if (use_tnr) {
					if (tnr_ready) {
						n1x_tnr_2x4(&y4_0, &y4_1, &ty0[idx4], &ty1[idx4],
							    tnr_lvl, sigma_y, &luma_stat, &ym);
						if (use_cnr)
							uv4 = n1x_tnr_uv4(uv4, &tuv[idx4],
									  luma_stat, ym,
									  tnr_lvl, sigma_y);
						else
							tuv[idx4] = uv4;
					} else {
						ty0[idx4] = y4_0;
						ty1[idx4] = y4_1;
						tuv[idx4] = uv4;
					}
				}

				d00 = y4_0 & 0xffU;         d01 = (y4_0 >> 8) & 0xffU;
				d02 = (y4_0 >> 16) & 0xffU; d03 = y4_0 >> 24;
				d10 = y4_1 & 0xffU;         d11 = (y4_1 >> 8) & 0xffU;
				d12 = (y4_1 >> 16) & 0xffU; d13 = y4_1 >> 24;
				u0  = uv4 & 0xffU;          v0  = (uv4 >> 8) & 0xffU;
				u1  = (uv4 >> 16) & 0xffU;  v1  = uv4 >> 24;

				if (out_nv12) {
					*(u32 *)(dst + (size_t)ry * dw + x) = y4_0;
					*(u32 *)(dst + (size_t)(ry + 1U) * dw + x) = y4_1;
					*(u32 *)(dst_uv_plane + (size_t)uvr * dw + x) = uv4;
				} else {
					*(u64 *)(dst + ((size_t)ry * dw + x) * 2U) =
						(u64)d00 | ((u64)u0 << 8) |
						((u64)d01 << 16) | ((u64)v0 << 24) |
						((u64)d02 << 32) | ((u64)u1 << 40) |
						((u64)d03 << 48) | ((u64)v1 << 56);
					*(u64 *)(dst + ((size_t)(ry + 1U) * dw + x) * 2U) =
						(u64)d10 | ((u64)u0 << 8) |
						((u64)d11 << 16) | ((u64)v0 << 24) |
						((u64)d12 << 32) | ((u64)u1 << 40) |
						((u64)d13 << 48) | ((u64)v1 << 56);
				}
			}
		}
		return;
	}

	/* Fast 1:1 2x4 macro-block path across all resolutions when unflipped (or HW-flipped in OV08X40) */
	if (cam->use_hw_isp || (!cam->hflip && !cam->vflip)) {
		if (!use_tnr && !use_cnr && !use_spatial && !out_nv12) {
			/* Pure branchless 64-bit NV12 -> YUYV pack when TNR/CNR/LTM are off */
			for (ry = y_start; ry + 1U < y_end; ry += 2U) {
				const u32 *yp0 = (const u32 *)(y_plane + (size_t)ry * dw);
				const u32 *yp1 = (const u32 *)(y_plane + (size_t)(ry + 1U) * dw);
				const u32 *uvp = (const u32 *)(uv_plane + (size_t)(ry >> 1) * dw);

				for (x = 0; x < dw; x += 4U) {
					u32 idx4 = x >> 2;
					u32 y0 = yp0[idx4], y1 = yp1[idx4], uv = uvp[idx4];
					u64 u0 = uv & 0xffU, v0 = (uv >> 8) & 0xffU;
					u64 u1 = (uv >> 16) & 0xffU, v1 = uv >> 24;
					u64 *out0 = (u64 *)(dst + ((size_t)ry * dw + x) * 2U);
					u64 *out1 = (u64 *)(dst + ((size_t)(ry + 1U) * dw + x) * 2U);

					*out0 = (u64)(y0 & 0xffU) | (u0 << 8) |
						((u64)((y0 >> 8) & 0xffU) << 16) | (v0 << 24) |
						((u64)((y0 >> 16) & 0xffU) << 32) | (u1 << 40) |
						((u64)(y0 >> 24) << 48) | (v1 << 56);
					*out1 = (u64)(y1 & 0xffU) | (u0 << 8) |
						((u64)((y1 >> 8) & 0xffU) << 16) | (v0 << 24) |
						((u64)((y1 >> 16) & 0xffU) << 32) | (u1 << 40) |
						((u64)(y1 >> 24) << 48) | (v1 << 56);
				}
			}
			return;
		}

		for (ry = y_start; ry + 1U < y_end; ry += 2U) {
			u32 uvr = ry >> 1;
			const u32 *yp0 = (const u32 *)(y_plane + (size_t)ry * dw);
			const u32 *yp1 = (const u32 *)(y_plane + (size_t)(ry + 1U) * dw);
			const u32 *uvp = (const u32 *)(uv_plane + (size_t)uvr * dw);
			const u32 *uvp_up = (const u32 *)(uv_plane +
					    (size_t)(uvr > 0U ? uvr - 1U : 0U) * dw);
			const u32 *uvp_dn = (const u32 *)(uv_plane +
					    (size_t)(uvr + 1U < uv_rows ? uvr + 1U : uvr) * dw);
			u32 *ty0 = use_tnr ? (u32 *)(tnr_y + (size_t)ry * dw) : NULL;
			u32 *ty1 = use_tnr ? (u32 *)(tnr_y + (size_t)(ry + 1U) * dw) : NULL;
			u32 *tuv = use_tnr ? (u32 *)(tnr_uv + (size_t)uvr * dw) : NULL;
			u32 row_b_q8[17];
			u32 fx = 0;

			if (use_spatial)
				n1x_build_row_boost(cam, ry, dh, row_b_q8);

			for (x = 0; x < dw; x += 4U) {
				u32 idx4 = x >> 2;
				u32 y4_0 = yp0[idx4];
				u32 y4_1 = yp1[idx4];
				u32 uv4  = uvp[idx4];
				u32 d00, d01, d02, d03, d10, d11, d12, d13;
				u32 u0, v0, u1, v1;
				bool luma_stat = false;
				u32 ym = 128U;

				if (use_cnr) {
					u32 lt_uv = (idx4 > 0U) ? uvp[idx4 - 1U] : uv4;
					u32 rt_uv = (idx4 + 1U < nwords) ? uvp[idx4 + 1U] : uv4;

					uv4 = n1x_cnr_spatial_uv4(uv4, lt_uv, rt_uv,
								  uvp_up[idx4], uvp_dn[idx4],
								  sigma_y);
				}

				if (use_tnr) {
					if (tnr_ready) {
						n1x_tnr_2x4(&y4_0, &y4_1, &ty0[idx4], &ty1[idx4],
							    tnr_lvl, sigma_y, &luma_stat, &ym);
						if (use_cnr)
							uv4 = n1x_tnr_uv4(uv4, &tuv[idx4],
									  luma_stat, ym,
									  tnr_lvl, sigma_y);
						else
							tuv[idx4] = uv4;
					} else {
						ty0[idx4] = y4_0;
						ty1[idx4] = y4_1;
						tuv[idx4] = uv4;
					}
				}

				d00 = y4_0 & 0xffU;         d01 = (y4_0 >> 8) & 0xffU;
				d02 = (y4_0 >> 16) & 0xffU; d03 = y4_0 >> 24;
				d10 = y4_1 & 0xffU;         d11 = (y4_1 >> 8) & 0xffU;
				d12 = (y4_1 >> 16) & 0xffU; d13 = y4_1 >> 24;
				u0  = uv4 & 0xffU;          v0  = (uv4 >> 8) & 0xffU;
				u1  = (uv4 >> 16) & 0xffU;  v1  = uv4 >> 24;

				if (use_spatial) {
					u32 ix = fx >> 16;
					u32 wx = (fx >> 8) & 255U;
					u32 b_q8 = (u32)((int)row_b_q8[ix] +
							 ((((int)row_b_q8[ix + 1U] -
							    (int)row_b_q8[ix]) * (int)wx) >> 8));
					const u16 *lut0 = hw_tone_lut_q4[b_q8 >> 8];
					const u16 *lut1 = lut0 + 256;
					u32 bf = b_q8 & 255U;

					fx += fx_step2 * 2U;
					d00 = n1x_tone_eval_fast(lut0, lut1, bf, d00, 2U);
					d01 = n1x_tone_eval_fast(lut0, lut1, bf, d01, 10U);
					d02 = n1x_tone_eval_fast(lut0, lut1, bf, d02, 2U);
					d03 = n1x_tone_eval_fast(lut0, lut1, bf, d03, 10U);
					d10 = n1x_tone_eval_fast(lut0, lut1, bf, d10, 14U);
					d11 = n1x_tone_eval_fast(lut0, lut1, bf, d11, 6U);
					d12 = n1x_tone_eval_fast(lut0, lut1, bf, d12, 14U);
					d13 = n1x_tone_eval_fast(lut0, lut1, bf, d13, 6U);
				}

				if (out_nv12) {
					u32 *dy0 = (u32 *)(dst + (size_t)ry * dw + x);
					u32 *dy1 = (u32 *)(dst + (size_t)(ry + 1U) * dw + x);
					u32 *duv = (u32 *)(dst_uv_plane + (size_t)(ry >> 1) * dw + x);

					*dy0 = d00 | (d01 << 8) | (d02 << 16) | (d03 << 24);
					*dy1 = d10 | (d11 << 8) | (d12 << 16) | (d13 << 24);
					*duv = u0  | (v0  << 8) | (u1  << 16) | (v1  << 24);
				} else {
					u64 *out0 = (u64 *)(dst + ((size_t)ry * dw + x) * 2U);
					u64 *out1 = (u64 *)(dst + ((size_t)(ry + 1U) * dw + x) * 2U);

					*out0 = (u64)d00 | ((u64)u0 << 8) |
						((u64)d01 << 16) | ((u64)v0 << 24) |
						((u64)d02 << 32) | ((u64)u1 << 40) |
						((u64)d03 << 48) | ((u64)v1 << 56);
					*out1 = (u64)d10 | ((u64)u0 << 8) |
						((u64)d11 << 16) | ((u64)v0 << 24) |
						((u64)d12 << 32) | ((u64)u1 << 40) |
						((u64)d13 << 48) | ((u64)v1 << 56);
				}
			}
		}
		return;
	}

	/* 1:1 mirrored path when hflip or vflip is active */
	for (ry = y_start; ry < y_end; ry++) {
		u32 sy = cam->vflip ? (dh - 1U - ry) : ry;
		const u8 *yp = y_plane + (size_t)sy * dw;
		const u8 *uvp = uv_plane + (size_t)(sy >> 1) * dw;
		u32 *ty4 = use_tnr ? (u32 *)(tnr_y + (size_t)ry * dw) : NULL;
		u32 *tuv4 = (use_tnr && !(ry & 1U)) ?
			    (u32 *)(tnr_uv + (size_t)(ry >> 1) * dw) : NULL;
		const u32 *tuv4_ro = use_tnr ?
				     (const u32 *)(tnr_uv + (size_t)(ry >> 1) * dw) : NULL;
		u32 dither0 = (ry & 1U) ? 14U : 2U;
		u32 dither1 = (ry & 1U) ? 6U : 10U;
		u32 row_b_q8[17];
		u32 fx = 0;

		if (use_spatial)
			n1x_build_row_boost(cam, ry, dh, row_b_q8);

		for (x = 0; x < dw; x += 4U) {
			u32 idx4 = x >> 2;
			u32 sx[4], d[4];
			u32 y4, uv4, u0, v0, u1, v1;
			int k;

			for (k = 0; k < 4; k++) {
				u32 s = cam->hflip ? (dw - 1U - (x + (u32)k)) : (x + (u32)k);

				sx[k] = s;
				d[k] = yp[s];
			}
			y4 = d[0] | (d[1] << 8) | (d[2] << 16) | (d[3] << 24);

			{
				u32 s0 = sx[0] & ~1U, s2 = sx[2] & ~1U;

				uv4 = (u32)uvp[s0] | ((u32)uvp[s0 + 1U] << 8) |
				      ((u32)uvp[s2] << 16) | ((u32)uvp[s2 + 1U] << 24);
				if (use_cnr) {
					u32 uvr = sy >> 1;
					const u8 *uv_up_p = uv_plane +
						(size_t)(uvr > 0U ? uvr - 1U : 0U) * dw;
					const u8 *uv_dn_p = uv_plane +
						(size_t)(uvr + 1U < uv_rows ? uvr + 1U : uvr) * dw;
					u32 sl = (s0 >= 2U) ? (s0 - 2U) : s0;
					u32 sr = (s2 + 3U < dw) ? (s2 + 2U) : s2;
					u32 lt_uv = ((u32)uvp[sl] << 16) | ((u32)uvp[sl + 1U] << 24);
					u32 rt_uv = (u32)uvp[sr] | ((u32)uvp[sr + 1U] << 8);
					u32 up_uv = (u32)uv_up_p[s0] | ((u32)uv_up_p[s0 + 1U] << 8) |
						    ((u32)uv_up_p[s2] << 16) | ((u32)uv_up_p[s2 + 1U] << 24);
					u32 dn_uv = (u32)uv_dn_p[s0] | ((u32)uv_dn_p[s0 + 1U] << 8) |
						    ((u32)uv_dn_p[s2] << 16) | ((u32)uv_dn_p[s2 + 1U] << 24);

					uv4 = n1x_cnr_spatial_uv4(uv4, lt_uv, rt_uv,
								  up_uv, dn_uv, sigma_y);
				}
			}

			if (use_tnr) {
				if (tnr_ready) {
					bool luma_stat = false;
					u32 ym = 128U;

					y4 = n1x_tnr_1x4(y4, &ty4[idx4], tnr_lvl,
							 sigma_y, &luma_stat, &ym);
					if (tuv4) {
						if (use_cnr)
							uv4 = n1x_tnr_uv4(uv4, &tuv4[idx4],
									  luma_stat, ym,
									  tnr_lvl, sigma_y);
						else
							tuv4[idx4] = uv4;
					} else if (use_cnr) {
						uv4 = tuv4_ro[idx4];
					}
				} else {
					ty4[idx4] = y4;
					if (tuv4)
						tuv4[idx4] = uv4;
				}
			}

			d[0] = y4 & 0xffU;         d[1] = (y4 >> 8) & 0xffU;
			d[2] = (y4 >> 16) & 0xffU; d[3] = y4 >> 24;
			u0   = uv4 & 0xffU;         v0   = (uv4 >> 8) & 0xffU;
			u1   = (uv4 >> 16) & 0xffU; v1   = uv4 >> 24;

			if (use_spatial) {
				u32 ix = fx >> 16;
				u32 wx = (fx >> 8) & 255U;
				u32 b_q8 = (u32)((int)row_b_q8[ix] +
						 ((((int)row_b_q8[ix + 1U] -
						    (int)row_b_q8[ix]) * (int)wx) >> 8));
				const u16 *lut0 = hw_tone_lut_q4[b_q8 >> 8];
				const u16 *lut1 = lut0 + 256;
				u32 bf = b_q8 & 255U;

				fx += fx_step2 * 2U;
				d[0] = n1x_tone_eval_fast(lut0, lut1, bf, d[0], dither0);
				d[1] = n1x_tone_eval_fast(lut0, lut1, bf, d[1], dither1);
				d[2] = n1x_tone_eval_fast(lut0, lut1, bf, d[2], dither0);
				d[3] = n1x_tone_eval_fast(lut0, lut1, bf, d[3], dither1);
			}

			if (out_nv12) {
				*(u32 *)(dst + (size_t)ry * dw + x) =
					d[0] | (d[1] << 8) | (d[2] << 16) | (d[3] << 24);
				if (!(ry & 1U))
					*(u32 *)(dst_uv_plane + (size_t)(ry >> 1) * dw + x) =
						u0 | (v0 << 8) | (u1 << 16) | (v1 << 24);
			} else {
				*(u64 *)(dst + ((size_t)ry * dw + x) * 2U) =
					(u64)d[0] | ((u64)u0 << 8) |
					((u64)d[1] << 16) | ((u64)v0 << 24) |
					((u64)d[2] << 32) | ((u64)u1 << 40) |
					((u64)d[3] << 48) | ((u64)v1 << 56);
			}
		}
	}
}

static void n1x_pp_slice_work(struct work_struct *work)
{
	struct n1x_pp_slice *sl = container_of(work, struct n1x_pp_slice, work);

	n1x_process_slice(sl->cam, sl->nv12, sl->dst,
			  sl->y_start, sl->y_end, sl->tnr_ready, sl->hw_p2_done);
}

static void n1x_process_hw_nv12(struct n1x_cam_dev *cam, const u8 *nv12, u8 *dst,
				bool hw_p2_done, bool run_3a)
{
	u32 dw = cam->fmt.width;
	u32 dh = cam->fmt.height;
	bool out_nv12 = (cam->fmt.pixelformat == V4L2_PIX_FMT_NV12);
	const u8 *y_plane = nv12;
	const u8 *uv_plane = nv12 + (size_t)dw * dh;
	int tnr_lvl = (!hw_p2_done && tnr) ? cam->tnr_level : 0;
	bool use_tnr = (tnr_lvl > 0) && cam->raw16;
	bool use_cnr = !hw_p2_done && cam->cnr_en;
	bool use_spatial = (!cam->use_hw_isp && cam->ltm_level > 0);
	bool tnr_ready = use_tnr && cam->tnr_valid &&
			 cam->tnr_w == dw && cam->tnr_h == dh;

	if (unlikely(!dw || !dh || dw > MAX_RAW_W))
		return;

	if (!use_tnr && !hw_p2_done)
		cam->tnr_valid = false;

	/* Zero-loop DMA pass-through for NV12 whenever Pass-2 HW ran (or CPU TNR/CNR/LTM are off) */
	if (out_nv12 && (cam->use_hw_isp || (!cam->hflip && !cam->vflip)) &&
	    (cam->sw_zoom_q8 <= 256U || (hw_p2_done && cam->pqdip_zoomed)) &&
	    !use_tnr && !use_cnr && !use_spatial) {
		memcpy(dst, nv12, (size_t)dw * dh * 3 / 2);
		goto run_3a;
	}

	if (dh >= N1X_PP_SLICES * 4U) {
		u32 slice_h = ((dh / N1X_PP_SLICES) + 1U) & ~1U;
		int self_cpu = raw_smp_processor_id();
		int cpu = self_cpu;
		int s;

		for (s = 0; s < N1X_PP_SLICES - 1; s++) {
			u32 ys = min_t(u32, (u32)s * slice_h, dh);
			u32 ye = min_t(u32, ys + slice_h, dh);

			cpu = cpumask_next(cpu, cpu_online_mask);
			if (cpu >= nr_cpu_ids)
				cpu = cpumask_first(cpu_online_mask);

			cam->pp_slices[s].cam = cam;
			cam->pp_slices[s].nv12 = nv12;
			cam->pp_slices[s].dst = dst;
			cam->pp_slices[s].y_start = ys;
			cam->pp_slices[s].y_end = ye;
			cam->pp_slices[s].tnr_ready = tnr_ready;
			cam->pp_slices[s].hw_p2_done = hw_p2_done;
			queue_work_on(cpu, system_highpri_wq, &cam->pp_slices[s].work);
		}
		n1x_process_slice(cam, nv12, dst,
				  min_t(u32, (u32)(N1X_PP_SLICES - 1) * slice_h, dh),
				  dh, tnr_ready, hw_p2_done);
		for (s = 0; s < N1X_PP_SLICES - 1; s++)
			flush_work(&cam->pp_slices[s].work);
	} else {
		n1x_process_slice(cam, nv12, dst, 0U, dh, tnr_ready, hw_p2_done);
	}

	if (use_tnr) {
		cam->tnr_valid = true;
		cam->tnr_w = dw;
		cam->tnr_h = dh;
	}

run_3a:
	cam->frame_cnt++;
	if (run_3a)
		n1x_run_hw_3a(cam, y_plane, uv_plane);
}

static void n1x_p1_isr_on_eof(struct n1x_cam_dev *cam)
{
	unsigned long flags;
	u32 inner_y = readl(cam->yuv_dma + 0x92c0);
	int active_idx = -1;
	int done_idx, i, next_outer;

	for (i = 0; i < 4; i++) {
		if (inner_y == lower_32_bits(cam->raw_dma[i])) {
			active_idx = i;
			break;
		}
	}

	spin_lock_irqsave(&cam->p1_lock, flags);
	if (active_idx < 0)
		active_idx = cam->p1_outer_idx;

	/*
	 * MT8991 YUV_A 0x0904 (0x3) fires right after YUV_DMA latches outer
	 * (0x12c0) into inner (0x92c0) for the new frame:
	 * - active_idx (= inner 0x92c0): Pass-1 JUST STARTED writing this now!
	 * - done_idx (= previous p1_active_idx): 100% COMPLETE in DRAM!
	 * - cam->p1_pinned_idx: locked by Pass-2 (TRAW / DIP_A)
	 * With 4 buffers {0,1,2,3}, picking next_outer distinct from
	 * {active_idx, done_idx, p1_pinned_idx} guarantees Pass-1 NEVER writes
	 * into the pinned Pass-2 buffer or the newly published ready buffer.
	 */
	done_idx = cam->p1_active_idx;
	next_outer = (active_idx + 1) & 3;
	for (i = 0; i < 4; i++) {
		int cand = (active_idx + 1 + i) & 3;

		if (cand != active_idx &&
		    cand != done_idx &&
		    cand != cam->p1_pinned_idx) {
			next_outer = cand;
			break;
		}
	}

	cam->p1_active_idx = active_idx;
	cam->p1_outer_idx = next_outer;
	n1x_hw_isp_set_dma_buf(cam, next_outer);

	if (done_idx >= 0 && done_idx != active_idx &&
	    done_idx != cam->p1_pinned_idx) {
		cam->p1_ready_idx = done_idx;
		cam->p1_ready_seq++;
	}
	spin_unlock_irqrestore(&cam->p1_lock, flags);
}

static irqreturn_t n1x_raw_a_isr(int irq, void *data)
{
	struct n1x_cam_dev *cam = data;
	u32 y0, r1;

	if (!cam->hw_isp_powered || !cam->raw_a || !cam->yuv_a)
		return IRQ_NONE;

	/*
	 * NVDA2801 GSI 511 (CAM_SUBA) combines RAW_A + RMS_A + YUV_A: read and
	 * clear both YUV_A WDMA done (0x0904) and RAW_A TG status (0x0914) in
	 * the ISR so neither block ever holds the shared level IRQ asserted.
	 */
	y0 = readl(cam->yuv_a + 0x0904);
	r1 = readl(cam->raw_a + 0x0914);
	if (!y0 && !r1) {
		if (atomic_inc_return(&cam->irq_spurious) > 16) {
			writel(0U, cam->raw_a + 0x0910);
			writel(0U, cam->yuv_a + 0x0900);
			wake_up_interruptible(&cam->frame_wq);
		}
		return IRQ_NONE;
	}

	if (y0 & N1X_YUVO_R3_DONE_MASK) {
		u32 mask;

		if (!cam->yuv_irq_works) {
			cam->yuv_irq_works = true;
			writel(0U, cam->raw_a + 0x0910);
		}
		mask = atomic_fetch_or(y0 & N1X_YUVO_R3_DONE_MASK, &cam->yuv_done_mask) |
		       (y0 & N1X_YUVO_R3_DONE_MASK);
		if ((mask & N1X_YUVO_R3_DONE_MASK) == N1X_YUVO_R3_DONE_MASK) {
			atomic_set(&cam->yuv_done_mask, 0);
			atomic_set(&cam->irq_spurious, 0);
			n1x_p1_isr_on_eof(cam);
			atomic_inc(&cam->frame_done);
			wake_up_interruptible(&cam->frame_wq);
		}
		return IRQ_HANDLED;
	}

	if ((r1 & BIT(5)) && !cam->yuv_irq_works) {
		atomic_set(&cam->irq_spurious, 0);
		n1x_p1_isr_on_eof(cam);
		atomic_inc(&cam->frame_done);
		wake_up_interruptible(&cam->frame_wq);
		return IRQ_HANDLED;
	}

	return IRQ_HANDLED;
}

static void n1x_hw_isp_apply_dirty(struct n1x_cam_dev *cam)
{
	bool touched = false;

	if (cam->hw_obc_dirty) {
		n1x_hw_isp_update_obc(cam);
		cam->hw_obc_dirty = false;
		touched = true;
	}
	if (cam->hw_bpc_dirty) {
		n1x_hw_isp_update_bpc(cam);
		cam->hw_bpc_dirty = false;
		touched = true;
	}
	if (cam->hw_rnr_dirty) {
		n1x_hw_isp_update_rnr(cam);
		cam->hw_rnr_dirty = false;
		touched = true;
	}
	if (cam->hw_dm_dirty) {
		n1x_hw_isp_update_dm(cam);
		cam->hw_dm_dirty = false;
		touched = true;
	}
	if (cam->hw_ccm_dirty) {
		n1x_hw_isp_update_ccm(cam);
		cam->hw_ccm_dirty = false;
		cam->hw_dgn_dirty = true;
		touched = true;
	}
	if (cam->hw_dgn_dirty) {
		n1x_hw_isp_update_dgn(cam);
		cam->hw_dgn_dirty = false;
		touched = true;
	}
	if (cam->hw_lsc_dirty) {
		n1x_hw_isp_update_lsc(cam);
		cam->hw_lsc_dirty = false;
		touched = true;
	}
	if (cam->hw_ggm_dirty) {
		n1x_hw_isp_write_ggm_lut(cam);
		cam->hw_ggm_dirty = false;
		touched = true;
	}
	if (cam->hw_g2c_dirty) {
		n1x_hw_isp_update_g2c(cam);
		cam->hw_g2c_dirty = false;
		touched = true;
	}
	if (cam->hw_drz_dirty) {
		n1x_hw_isp_update_drz(cam);
		cam->hw_drz_dirty = false;
		touched = true;
	}
	if (cam->hw_ltm_dirty) {
		if (ltm_en && READ_ONCE(cam->hw_ltm_en)) {
			n1x_hw_isp_write_ltmtc(cam, cam->ltm_curve);
			writel(readl(cam->raw_a + 0x0014) | 0x00000001U, cam->raw_a + 0x0014);
		} else {
			writel(readl(cam->raw_a + 0x0014) & ~0x00000001U, cam->raw_a + 0x0014);
		}
		cam->hw_ltm_dirty = false;
		touched = true;
	}
	if (cam->hw_flip_dirty) {
		ov_apply_flip(cam);
		cam->hw_flip_dirty = false;
		touched = true;
	}
	if (touched)
		wmb();
}

static int n1x_capture_thread(void *data)
{
	struct n1x_cam_dev *cam = data;
	int cur_idx = 0;
	u32 warmup = 0;
	u32 last_p1_seq = 0;
	int last_done;
	u64 last_emit_ns = 0;

	sched_set_fifo_low(current);
	last_done = atomic_read(&cam->frame_done);

	while (!kthread_should_stop()) {
		u32 done = 0;
		u64 period_ns = div_u64(NSEC_PER_SEC, cam->fps ? cam->fps : 30);
		int max_wait_ms = (int)div_u64(period_ns * 3, NSEC_PER_MSEC);
		int wait_ms = 0;
		struct n1x_buf *buf = NULL;
		unsigned long flags;
		size_t j;
		int next_idx = 0;
		bool frame_ok;
		bool p1_pinned = false;

		if (max_wait_ms < 300)
			max_wait_ms = 300;

		if (cam->use_hw_isp) {
			u32 ydone = 0;

			if (cam->raw_irq > 0 && atomic_read(&cam->irq_spurious) > 16) {
				free_irq(cam->raw_irq, cam);
				cam->raw_irq = -1;
				writel(N1X_YUVO_R3_DONE_MASK, cam->yuv_a + 0x0900);
			}

			if (cam->raw_irq > 0) {
				int cur_done = atomic_read(&cam->frame_done);
				int drain;

				if (READ_ONCE(cam->p1_ready_seq) == last_p1_seq) {
					wait_event_interruptible_timeout(
						cam->frame_wq,
						kthread_should_stop() ||
						READ_ONCE(cam->p1_ready_seq) != last_p1_seq ||
						atomic_read(&cam->irq_spurious) > 16,
						msecs_to_jiffies(max_wait_ms));
					if (atomic_read(&cam->irq_spurious) > 16) {
						free_irq(cam->raw_irq, cam);
						cam->raw_irq = -1;
						writel(N1X_YUVO_R3_DONE_MASK, cam->yuv_a + 0x0900);
						continue;
					}
				}
				cur_done = atomic_read(&cam->frame_done);
				frame_ok = (READ_ONCE(cam->p1_ready_seq) != last_p1_seq);
				last_done = cur_done;

				if (frame_ok && !cam->yuv_irq_works) {
					ydone = atomic_xchg(&cam->yuv_done_mask, 0) &
						N1X_YUVO_R3_DONE_MASK;
					for (drain = 0; drain < 150 &&
					     ydone != N1X_YUVO_R3_DONE_MASK; drain++) {
						ydone |= readl(cam->yuv_a + 0x0904) &
							 N1X_YUVO_R3_DONE_MASK;
						if (ydone == N1X_YUVO_R3_DONE_MASK)
							break;
						udelay(2);
					}
				} else if (!frame_ok && !kthread_should_stop()) {
					ydone = (atomic_xchg(&cam->yuv_done_mask, 0) |
						 readl(cam->yuv_a + 0x0904)) &
						N1X_YUVO_R3_DONE_MASK;
					done = readl(cam->raw_a + 0x0914);
					frame_ok = (ydone == N1X_YUVO_R3_DONE_MASK) ||
						   !!(done & BIT(5));
					if (frame_ok)
						n1x_p1_isr_on_eof(cam);
				}
			} else {
				/* Fallback polling if GICv3 IRQ is unavailable */
				while (!kthread_should_stop() && wait_ms < max_wait_ms) {
					ydone |= readl(cam->yuv_a + 0x0904) &
						 N1X_YUVO_R3_DONE_MASK;
					if (ydone == N1X_YUVO_R3_DONE_MASK)
						break;
					usleep_range(300, 500);
					wait_ms += 1;
				}
				done = ydone;
				frame_ok = (ydone == N1X_YUVO_R3_DONE_MASK);
				if (frame_ok)
					n1x_p1_isr_on_eof(cam);
			}
			if (!frame_ok && cam->sequence == 0 && !kthread_should_stop()) {
				pr_warn(DRV_NAME ": HW ISP8 timeout: Y904=%08x Y914=%08x R904=%08x R914=%08x TG1238=%08x YUV_A00=%08x FMT98=%08x PAK5=%08x DMA12d0=%08x/%08x\n",
					ydone, readl(cam->yuv_a + 0x0914),
					readl(cam->raw_a + 0x0904), readl(cam->raw_a + 0x0914),
					readl(cam->raw_a + 0x1238), readl(cam->yuv_a + 0x0000),
					readl(cam->yuv_a + 0x0098), readl(cam->yuv_a + 0x5680),
					readl(cam->yuv_dma + 0x12d0), readl(cam->yuv_dma + 0x12d8));
			}
			if (kthread_should_stop())
				break;

			/*
			 * Atomically acquire & pin the latest completed Pass-1 buffer
			 * from the ISR-driven 4-buffer ring so Pass-1 DMA is guaranteed
			 * never to overwrite cur_idx while Pass-2 (TRAW/DIP) reads it.
			 */
			if (frame_ok) {
				spin_lock_irqsave(&cam->p1_lock, flags);
				if (cam->p1_ready_idx >= 0 && cam->p1_ready_idx < 4) {
					cur_idx = cam->p1_ready_idx;
					last_p1_seq = cam->p1_ready_seq;
					cam->p1_cur_seq = last_p1_seq;
					if (warmup >= 2U) {
						cam->p1_pinned_idx = cur_idx;
						p1_pinned = true;
					}
				} else {
					frame_ok = false;
				}
				spin_unlock_irqrestore(&cam->p1_lock, flags);
			}
			if (frame_ok && cam->ae_auto && !(cam->lock_3a & V4L2_LOCK_EXPOSURE)) {
				u32 best_seq = 0U, best_q12 = 0U, ri;

				for (ri = 0U; ri < 8U; ri++) {
					u32 rseq = cam->dgn_ring_seq[ri];

					if (rseq && (s32)(last_p1_seq - rseq) >= 0) {
						if (!best_seq || (s32)(rseq - best_seq) > 0) {
							best_seq = rseq;
							best_q12 = cam->dgn_ring_q12[ri];
						}
						cam->dgn_ring_seq[ri] = 0U;
					}
				}
				if (best_seq && best_q12 != cam->cur_dgain_q12) {
					cam->cur_dgain_q12 = best_q12;
					cam->cur_dgain = (best_q12 + 8U) >> 4;
					cam->hw_dgn_dirty = true;
					cam->hw_obc_dirty = true;
				}
			}
			n1x_hw_isp_apply_dirty(cam);
			if (cam->tnr_reset_frames > 0U) {
				cam->tnr_reset_frames--;
				cam->tnr_valid = false;
			}
			wmb();

			/*
			 * Drop the first 2 CMOS integration + YUV_DMA ring warmup
			 * frames so V4L2 sequence 0 starts cleanly in sync with
			 * zero startup flash on open or resolution switch.
			 */
			if (frame_ok && warmup < 2U) {
				warmup++;
				if (warmup == 2U && !cam->yuv_irq_works &&
				    (readl(cam->raw_a + 0x0008) & 0x0cU)) {
					/* Fail-safe: bypass LSC_R1 if LSCI_R1 RDMA did not trigger */
					writel(readl(cam->raw_a + 0x0008) & ~0x0000000cU,
					       cam->raw_a + 0x0008);
					writel(0x00000000U, cam->raw_a + 0x0024);
					wmb();
					warmup = 0U;
				}
				continue;
			}
		} else {
			/* Wait for CAMSV0 frame done (bit 0) */
			while (!kthread_should_stop() && wait_ms < max_wait_ms) {
				done = readl(cam->sv_cent + 0x0348);
				if (done & 1U)
					break;
				usleep_range(1000, 1500);
				wait_ms += 1;
			}
			frame_ok = !!(done & 1U);
			if (kthread_should_stop())
				break;
			next_idx = cur_idx ^ 1;
			writel((u32)(cam->raw_dma[next_idx] & 0xffffffffULL), cam->sv_dma + 0x0200);
			writel((u32)(cam->raw_dma[next_idx] >> 32), cam->sv_dma + 0x0204);
			writel((u32)(cam->raw_dma[next_idx] & 0xffffffffULL), cam->sv_dma + 0x0240);
			writel((u32)(cam->raw_dma[next_idx] >> 32), cam->sv_dma + 0x0244);
			writel(0x00008080U, cam->sv_cent + 0x0540); /* FBC_EN | RCNT_INC */
			wmb();
		}

		/* Dequeue a V4L2 buffer if one is waiting */
		spin_lock_irqsave(&cam->qlock, flags);
		if (!list_empty(&cam->buf_list)) {
			buf = list_first_entry(&cam->buf_list, struct n1x_buf, list);
			list_del(&buf->list);
		}
		spin_unlock_irqrestore(&cam->qlock, flags);

		if (buf) {
			u8 *dst = vb2_plane_vaddr(&buf->vb.vb2_buf, 0);
			if (!frame_ok || privacy_mute) {
				if (dst)
					fill_black_frame(dst, &cam->fmt);
			} else if (cam->use_hw_isp) {
				u8 *src = cam->raw_cpu[cur_idx];
				u32 pw = cam->p1_w ? cam->p1_w : cam->fmt.width;
				u32 ph = cam->p1_h ? cam->p1_h : cam->fmt.height;
				u32 p1_stride = cam->p1_10b ? ALIGN((pw * 5U) / 4U, 16U) : pw;
				size_t inv_sz = (size_t)p1_stride * ph * 3 / 2;

				if (cam->dma_coherent) {
					dma_rmb();
				} else {
					for (j = 0; j < inv_sz; j += 64)
						asm volatile("dc civac, %0" :: "r"(src + j) : "memory");
					dsb(sy);
				}
				if (dst) {
					bool hw_p2_done = false;
					bool zero_copy = false;
					bool aa_3a_done = false;

					cam->pqdip_zoomed = false;
					n1x_hw_flk_process_stats(cam);
					n1x_hw_ltm_process_stats(cam);
					/*
					 * Run Pass-1 HW AAO_R1 3A immediately after Pass-1 EOF
					 * BEFORE Pass-2 MCNR/DIP (matching hardware P1 3A timing).
					 * In 3840x2400@30fps VBLANK is 6.67ms while Pass-2 takes
					 * ~8-11ms; running 3A here guarantees OV08X40 I2C + Pass-1
					 * shadow regs always latch cleanly before Frame N+1 SOF
					 * across ALL resolutions (4K, 1200p@30, 1200p@60) with
					 * identical 1-frame DGN_R1 sync latency and zero jitter.
					 */
					if (cam->aa_avail && cam->aao_cpu &&
					    cam->aa_blk_x == 120U && cam->aa_blk_y == 100U) {
						n1x_run_hw_3a(cam, NULL, NULL);
						n1x_hw_isp_apply_dirty(cam);
						aa_3a_done = true;
					}
					if (cam->imgsys_powered && cam->imgsys_mapped) {
						u32 out_idx = 0U;
						u64 in_iova = (cur_idx == 3) ? IMGSYS_IN3_IOVA :
							      (cur_idx == 2) ? IMGSYS_IN2_IOVA :
							      (cur_idx == 1) ? IMGSYS_IN1_IOVA : IMGSYS_IN0_IOVA;
						u64 out_iova, prev_iova, ref_out_iova = 0ULL;
						u64 pq_dst_iova = 0ULL;
						u32 tnr_f;

						s32 cur_tnr_lvl = READ_ONCE(cam->tnr_level);

						if (cam->p2_tnr_w != pw ||
						    cam->p2_tnr_h != ph ||
						    cam->frame_cnt == 0U || !cam->tnr_valid ||
						    (cam->p2_last_tnr_lvl <= 0 && cur_tnr_lvl > 0)) {
							cam->p2_tnr_frame = 0U;
							cam->p2_tnr_w = pw;
							cam->p2_tnr_h = ph;
							cam->p2_last_out_iova = 0ULL;
							cam->me_frame_cnt = 0U;
							cam->me_valid = false;
							cam->mcnr_f12_valid = false;
						}
						cam->p2_last_tnr_lvl = cur_tnr_lvl;
						bool want_wpe_eis = wpe_eis_en &&
								    (READ_ONCE(wpe_eis_ldc_k1) != 0 || READ_ONCE(wpe_eis_force)) &&
								    cam->wpe_mapped && cam->mcnr_mapped &&
								    cam->wpe_cq_cpu && cam->mcnr_aux_cpu &&
								    (pw & 15U) == 0U &&
								    (ph & 3U) == 0U;
						bool use_wpe_eis_dl = want_wpe_eis && wpe_eis_dl_en;
						bool use_wpe_eis_m2m = want_wpe_eis && !use_wpe_eis_dl &&
								       cam->wpe_out_cpu &&
								       pw == cam->fmt.width && ph == cam->fmt.height &&
								       cam->fmt.pixelformat == V4L2_PIX_FMT_NV12 &&
								       cam->sw_zoom_q8 <= 256U &&
								       buf->imgsys_iova != 0ULL &&
								       buf->imgsys_mapped_sz >= PAGE_ALIGN(cam->fmt.sizeimage);
						bool need_pq_scale = (pw != cam->fmt.width) || (ph != cam->fmt.height) ||
								     (cam->sw_zoom_q8 > 256U);
						bool vb2_nv12_ok = (cam->fmt.pixelformat == V4L2_PIX_FMT_NV12 &&
								    buf->imgsys_iova != 0ULL &&
								    buf->imgsys_mapped_sz >= PAGE_ALIGN(cam->fmt.sizeimage));
						/* DIP_A -> PQDIP_B Direct Link handles both downscale AND digital zoom up to 16 stripes */
						bool can_pq_dl = need_pq_scale && !use_wpe_eis_m2m &&
								 cam->wpe_mapped && cam->wpe_cq_cpu &&
								 (vb2_nv12_ok || cam->wpe_out_cpu != NULL);
						if (can_pq_dl && cam->sw_zoom_q8 > 256U) {
							u32 cw = clamp_t(u32, ((pw * 256U) / cam->sw_zoom_q8) & ~3U, 64U, pw);
							if (cam->fmt.width >= cw) {
								u32 max_tw = (wpe_en && READ_ONCE(cam->wpe_ctrl_en)) ? 384U : 512U;
								u32 max_in = ((512U * cw) / cam->fmt.width) & ~63U;
								u32 tw = clamp_t(u32, max_in, 64U, max_tw);
								u32 cx = ((pw - cw) >> 1) & ~1U;
								u32 cs = cx & ~63U;
								u32 ce = min_t(u32, ALIGN(cx + cw, 64U), pw);
								u32 ns = (cs > 0U ? 1U : 0U) +
									 DIV_ROUND_UP(ce - cs, tw) +
									 (ce < pw ? 1U : 0U);
								if (ns > 16U)
									can_pq_dl = false;
							}
						}
						zero_copy = (!use_wpe_eis_m2m && vb2_nv12_ok &&
							     (!need_pq_scale || can_pq_dl));
						if (can_pq_dl) {
							pq_dst_iova = zero_copy ? buf->imgsys_iova : IMGSYS_WPE_OUT_IOVA;
							out_iova = IMGSYS_WPE_OUT_IOVA;
							ref_out_iova = (cam->p2_tnr_frame & 1U) ?
								       IMGSYS_OUT1_IOVA : IMGSYS_OUT0_IOVA;
							if (ref_out_iova == cam->p2_last_out_iova)
								ref_out_iova = (ref_out_iova == IMGSYS_OUT0_IOVA) ?
									       IMGSYS_OUT1_IOVA : IMGSYS_OUT0_IOVA;
						} else if (zero_copy) {
							out_iova = buf->imgsys_iova;
							ref_out_iova = (cam->p2_tnr_frame & 1U) ?
								       IMGSYS_OUT1_IOVA : IMGSYS_OUT0_IOVA;
							if (ref_out_iova == cam->p2_last_out_iova)
								ref_out_iova = (ref_out_iova == IMGSYS_OUT0_IOVA) ?
									       IMGSYS_OUT1_IOVA : IMGSYS_OUT0_IOVA;
						} else if (use_wpe_eis_m2m ||
							   (cam->wpe_mapped && cam->wpe_out_cpu &&
							    READ_ONCE(cam->tnr_level) > 0)) {
							/* Keep clean pre-TNC TNR history in OUT0/OUT1 and
							 * stage DIP_A F0 NV12 in WPE_OUT (fed to WPE_EIS/PQDIP)! */
							ref_out_iova = (cam->p2_tnr_frame & 1U) ?
								       IMGSYS_OUT1_IOVA : IMGSYS_OUT0_IOVA;
							if (ref_out_iova == cam->p2_last_out_iova)
								ref_out_iova = (ref_out_iova == IMGSYS_OUT0_IOVA) ?
									       IMGSYS_OUT1_IOVA : IMGSYS_OUT0_IOVA;
							out_iova = IMGSYS_WPE_OUT_IOVA;
						} else {
							out_idx = cam->p2_tnr_frame & 1U;
							out_iova = out_idx ? IMGSYS_OUT1_IOVA : IMGSYS_OUT0_IOVA;
							if (out_iova == cam->p2_last_out_iova) {
								out_idx ^= 1U;
								out_iova = out_idx ? IMGSYS_OUT1_IOVA : IMGSYS_OUT0_IOVA;
							}
						}
						if (cam->p2_tnr_frame > 0U &&
						    cam->p2_last_out_iova != 0ULL &&
						    cam->p2_last_out_iova != out_iova &&
						    cam->p2_last_out_iova != ref_out_iova) {
							prev_iova = cam->p2_last_out_iova;
							tnr_f = cam->p2_tnr_frame;
						} else {
							prev_iova = 0ULL;
							tnr_f = 0U;
						}
						u32 b1_ncmds = 0U;
						if (traw_en && cam->traw_mapped) {
							u32 me_slot = cam->p2_tnr_frame & 1U;
							bool can_async_b1 = READ_ONCE(gce_chain_en) &&
									    (tnr_f > 0U) &&
									    me_en && cam->me_mapped &&
									    cam->me_frame_cnt > 0U &&
									    !cam->me_3pass_failed &&
									    (cam->gce_cmd2_cpu != NULL);
							if (n1x_traw_run_frame_ex(cam, in_iova,
										  pw, ph,
										  me_slot,
										  can_async_b1,
										  &b1_ncmds) == 0 &&
							    b1_ncmds == 0U) {
								if (cam->tncs_valid)
									n1x_hw_tncs_process_stats(cam);
								if (me_en && cam->me_mapped)
									n1x_me_run_frame(cam, me_slot);
							}
						}
						if (n1x_dip_run_frame(cam, in_iova, prev_iova, out_iova,
								      ref_out_iova,
								      pw, ph,
								      tnr_f, use_wpe_eis_dl,
								      can_pq_dl, pq_dst_iova,
								      cam->fmt.width, cam->fmt.height,
								      cam->sw_zoom_q8,
								      b1_ncmds > 0U, b1_ncmds) == 0) {
							if (can_pq_dl)
								cam->pqdip_zoomed = true;
							/* Standalone WPE_EIS M2M fallback (only when wpe_eis_dl_en=0) */
							if (use_wpe_eis_m2m &&
							    n1x_wpe_eis_run_frame(cam, out_iova, buf->imgsys_iova,
										  cam->fmt.width, cam->fmt.height) == 0) {
								zero_copy = true;
							}
							/* PQDIP_B M2M fallback for >2x 4K zoom (>16 DL stripes) */
							if (!zero_copy && !can_pq_dl && cam->sw_zoom_q8 > 256U &&
							    vb2_nv12_ok &&
							    n1x_pqdip_run_zoom(cam, out_iova, buf->imgsys_iova,
									       cam->fmt.width, cam->fmt.height,
									       cam->sw_zoom_q8) == 0) {
								zero_copy = true;
								cam->pqdip_zoomed = true;
							}
							dma_rmb();
							if (!zero_copy)
								src = (out_iova == IMGSYS_WPE_OUT_IOVA) ?
								      cam->wpe_out_cpu : cam->p2_out_cpu[out_idx];
							cam->p2_last_out_iova = ref_out_iova ? ref_out_iova : out_iova;
							cam->p2_tnr_frame = tnr_f + 1U;
							cam->tnr_valid = true;
							hw_p2_done = true;
						} else {
							zero_copy = false;
						}
					}
					if (hw_p2_done && zero_copy) {
						/* True zero-copy: DIP_A wrote directly into V4L2 buffer */
						cam->frame_cnt++;
						if (!aa_3a_done)
							n1x_run_hw_3a(cam, dst,
								      dst + (size_t)cam->fmt.width * cam->fmt.height);
					} else if (!hw_p2_done &&
						   (cam->p1_10b || pw != cam->fmt.width || ph != cam->fmt.height)) {
						/*
						 * Pass-1 wrote 10-bit packed MTISP_U02A or full sensor-mode pw x ph;
						 * never copy raw 10-bit U02A bytes as 8-bit NV12 on a Pass-2 error.
						 * Re-queue buf to the head of buf_list so the next frame fills it cleanly.
						 */
						n1x_hw_isp_apply_dirty(cam);
						spin_lock_irqsave(&cam->qlock, flags);
						list_add(&buf->list, &cam->buf_list);
						spin_unlock_irqrestore(&cam->qlock, flags);
						buf = NULL;
					} else {
						n1x_process_hw_nv12(cam, src, dst, hw_p2_done, !aa_3a_done);
					}
					if (buf)
						n1x_hw_isp_apply_dirty(cam);
				}
			} else {
				u8 *raw = cam->raw_cpu[cur_idx];
				size_t inv_sz = (size_t)cam->raw_size;

				if (cam->dma_coherent) {
					dma_rmb();
				} else {
					for (j = 0; j < inv_sz; j += 64)
						asm volatile("dc civac, %0" :: "r"(raw + j) : "memory");
					dsb(sy);
				}
				if (dst)
					process_frame(cam, raw, dst);
			}

			/* Pace SW-ISP delivery; HW ISP8 is already hardware-paced by OV08X40 VTS */
			if (!cam->use_hw_isp) {
				if (last_emit_ns) {
					u64 now = ktime_get_ns();
					u64 target_ns = last_emit_ns + period_ns;
					if (now < target_ns) {
						u64 rem_us = div_u64(target_ns - now, 1000);
						if (rem_us > 300 && rem_us < 100000)
							usleep_range(rem_us - 150, rem_us + 150);
						last_emit_ns = target_ns;
					} else {
						last_emit_ns = now;
					}
				} else {
					last_emit_ns = ktime_get_ns();
				}
			}

			if (buf) {
				buf->vb.vb2_buf.timestamp = ktime_get_ns();
				buf->vb.sequence = cam->sequence++;
				buf->vb.field = V4L2_FIELD_NONE;
				vb2_set_plane_payload(&buf->vb.vb2_buf, 0, cam->fmt.sizeimage);
				vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
			}
		}

		if (p1_pinned) {
			spin_lock_irqsave(&cam->p1_lock, flags);
			cam->p1_pinned_idx = -1;
			spin_unlock_irqrestore(&cam->p1_lock, flags);
		}

		if (!cam->use_hw_isp)
			cur_idx = next_idx;
	}
	return 0;
}

/* ==================== VB2 Operations ==================== */

static int n1x_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			   unsigned int *nplanes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct n1x_cam_dev *cam = vb2_get_drv_priv(vq);

	if (*nbuffers < 4)
		*nbuffers = 4;
	if (*nplanes)
		return sizes[0] < cam->fmt.sizeimage ? -EINVAL : 0;

	*nplanes = 1;
	sizes[0] = cam->fmt.sizeimage;
	return 0;
}

static int n1x_map_vmalloc_iova(struct iommu_domain *dom, unsigned long iova,
				void *vaddr, size_t size, int prot);

static int n1x_buf_init(struct vb2_buffer *vb)
{
	struct n1x_cam_dev *cam = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct n1x_buf *buf = container_of(vbuf, struct n1x_buf, vb);

	buf->imgsys_iova = 0ULL;
	buf->imgsys_mapped_sz = 0;

	/*
	 * Zero-copy NV12 DMA: map V4L2 MMAP buffer backing pages directly into
	 * Pass-2 IMGSYS SMMU v3 (IO-coherent) so DIP_A IMG3O/IMG3BO writes
	 * straight into userspace / DMABUF-exported memory with zero memcpy.
	 */
	if (cam->imgsys_domain && cam->imgsys_mapped &&
	    (cam->fmt.pixelformat == V4L2_PIX_FMT_NV12 ||
	     cam->fmt.pixelformat == V4L2_PIX_FMT_YUYV) &&
	    vb->memory == VB2_MEMORY_MMAP &&
	    vb->index < IMGSYS_VB2_MAX_SLOTS) {
		void *vaddr = vb2_plane_vaddr(vb, 0);
		size_t sz = PAGE_ALIGN(vb2_plane_size(vb, 0));

		if (vaddr && PAGE_ALIGNED(vaddr) && is_vmalloc_addr(vaddr) &&
		    sz > 0 && sz <= IMGSYS_VB2_SLOT_SIZE) {
			u64 iova = IMGSYS_VB2_IOVA_BASE +
				   (u64)vb->index * IMGSYS_VB2_SLOT_SIZE;

			if (n1x_map_vmalloc_iova(cam->imgsys_domain, iova, vaddr, sz,
						 IOMMU_READ | IOMMU_WRITE | IOMMU_CACHE) == 0) {
				buf->imgsys_iova = iova;
				buf->imgsys_mapped_sz = sz;
			}
		}
	}
	return 0;
}

static void n1x_buf_cleanup(struct vb2_buffer *vb)
{
	struct n1x_cam_dev *cam = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct n1x_buf *buf = container_of(vbuf, struct n1x_buf, vb);

	if (buf->imgsys_iova && buf->imgsys_mapped_sz && cam->imgsys_domain) {
		iommu_unmap(cam->imgsys_domain, buf->imgsys_iova, buf->imgsys_mapped_sz);
		if (cam->p2_last_out_iova == buf->imgsys_iova)
			cam->p2_last_out_iova = 0ULL;
		buf->imgsys_iova = 0ULL;
		buf->imgsys_mapped_sz = 0;
	}
}

static int n1x_buf_prepare(struct vb2_buffer *vb)
{
	struct n1x_cam_dev *cam = vb2_get_drv_priv(vb->vb2_queue);
	if (vb2_plane_size(vb, 0) < cam->fmt.sizeimage)
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, cam->fmt.sizeimage);
	return 0;
}

static void n1x_buf_queue(struct vb2_buffer *vb)
{
	struct n1x_cam_dev *cam = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct n1x_buf *buf = container_of(vbuf, struct n1x_buf, vb);
	unsigned long flags;

	spin_lock_irqsave(&cam->qlock, flags);
	list_add_tail(&buf->list, &cam->buf_list);
	spin_unlock_irqrestore(&cam->qlock, flags);
}

static void return_all_buffers(struct n1x_cam_dev *cam, enum vb2_buffer_state state)
{
	struct n1x_buf *buf, *tmp;
	unsigned long flags;

	spin_lock_irqsave(&cam->qlock, flags);
	list_for_each_entry_safe(buf, tmp, &cam->buf_list, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
	spin_unlock_irqrestore(&cam->qlock, flags);
}

static int n1x_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct n1x_cam_dev *cam = vb2_get_drv_priv(vq);
	int ret;

	if (cam->suspending) {
		return_all_buffers(cam, VB2_BUF_STATE_QUEUED);
		return -EBUSY;
	}
	cam->sequence = 0;
	ret = n1x_pipeline_start(cam);
	if (ret) {
		return_all_buffers(cam, VB2_BUF_STATE_QUEUED);
		return ret;
	}

	cam->streaming = true;
	cam->thread = kthread_run(n1x_capture_thread, cam, "n1x_cam_cap");
	if (IS_ERR(cam->thread)) {
		ret = PTR_ERR(cam->thread);
		cam->thread = NULL;
		cam->streaming = false;
		n1x_pipeline_stop(cam);
		return_all_buffers(cam, VB2_BUF_STATE_QUEUED);
		return ret;
	}
	return 0;
}

static void n1x_stop_streaming(struct vb2_queue *vq)
{
	struct n1x_cam_dev *cam = vb2_get_drv_priv(vq);
	unsigned long flags;

	if (cam->thread) {
		wake_up_interruptible(&cam->frame_wq);
		kthread_stop(cam->thread);
		cam->thread = NULL;
	}
	WRITE_ONCE(cam->streaming, false);
	spin_lock_irqsave(&cam->ov_i2c_spin, flags);
	cam->ov_pend_dirty = false;
	spin_unlock_irqrestore(&cam->ov_i2c_spin, flags);
	cancel_work_sync(&cam->ov_i2c_work);
	cam->p2_last_out_iova = 0ULL;
	cam->p2_tnr_frame = 0U;
	cam->tnr_valid = false;
	cam->me_frame_cnt = 0U;
	cam->me_valid = false;
	cam->mcnr_f12_valid = false;
	n1x_pipeline_stop(cam);
	return_all_buffers(cam, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops n1x_vb2_ops = {
	.queue_setup     = n1x_queue_setup,
	.buf_init        = n1x_buf_init,
	.buf_cleanup     = n1x_buf_cleanup,
	.buf_prepare     = n1x_buf_prepare,
	.buf_queue       = n1x_buf_queue,
	.start_streaming = n1x_start_streaming,
	.stop_streaming  = n1x_stop_streaming,
};

/* ==================== V4L2 IOCTLs ==================== */

static int n1x_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, DRV_NAME, sizeof(cap->driver));
	strscpy(cap->card, "Lenovo Yoga Pro 9 Camera (OV08X40)", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:n1x-isp8", sizeof(cap->bus_info));
	return 0;
}

static bool n1x_valid_pixfmt(u32 pixfmt)
{
	return pixfmt == V4L2_PIX_FMT_YUYV ||
	       (hw_isp && pixfmt == V4L2_PIX_FMT_NV12);
}

static int n1x_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (hw_isp) {
		if (f->index == 0) {
			f->pixelformat = V4L2_PIX_FMT_NV12;
			return 0;
		}
		if (f->index == 1) {
			f->pixelformat = V4L2_PIX_FMT_YUYV;
			return 0;
		}
	} else if (f->index == 0) {
		f->pixelformat = V4L2_PIX_FMT_YUYV;
		return 0;
	}
	return -EINVAL;
}

static void n1x_fill_fmt(struct v4l2_pix_format *pix, u32 w, u32 h, u32 pixfmt)
{
	if (!n1x_valid_pixfmt(pixfmt))
		pixfmt = hw_isp ? V4L2_PIX_FMT_NV12 : V4L2_PIX_FMT_YUYV;

	pix->width = w;
	pix->height = h;
	pix->pixelformat = pixfmt;
	pix->field = V4L2_FIELD_NONE;
	if (pixfmt == V4L2_PIX_FMT_NV12) {
		pix->bytesperline = w;
		pix->sizeimage = w * h * 3 / 2;
	} else {
		pix->bytesperline = w * 2;
		pix->sizeimage = w * h * 2;
	}
	pix->colorspace = V4L2_COLORSPACE_SRGB;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_601;
	pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	pix->xfer_func = V4L2_XFER_FUNC_SRGB;
}

static int n1x_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	int i, best = 0;
	u32 best_diff = 0xffffffffU;

	for (i = 0; i < ARRAY_SIZE(n1x_resolutions); i++) {
		u32 diff = abs((int)f->fmt.pix.width - (int)n1x_resolutions[i].w) +
			   abs((int)f->fmt.pix.height - (int)n1x_resolutions[i].h);
		if (diff < best_diff) {
			best_diff = diff;
			best = i;
		}
	}
	n1x_fill_fmt(&f->fmt.pix, n1x_resolutions[best].w,
		     n1x_resolutions[best].h, f->fmt.pix.pixelformat);
	return 0;
}

static int n1x_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct n1x_cam_dev *cam = video_drvdata(file);
	f->fmt.pix = cam->fmt;
	return 0;
}

static int n1x_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct n1x_cam_dev *cam = video_drvdata(file);

	if (vb2_is_busy(&cam->vb2_q))
		return -EBUSY;
	n1x_try_fmt(file, priv, f);
	cam->fmt = f->fmt.pix;
	n1x_update_timing(cam);
	cam->cur_vts = cam->vts;
	cam->ae_locked = false;
	return 0;
}

static int n1x_enum_framesizes(struct file *file, void *priv, struct v4l2_frmsizeenum *fsize)
{
	if (!n1x_valid_pixfmt(fsize->pixel_format))
		return -EINVAL;
	if (fsize->index >= ARRAY_SIZE(n1x_resolutions))
		return -EINVAL;
	fsize->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	fsize->discrete.width = n1x_resolutions[fsize->index].w;
	fsize->discrete.height = n1x_resolutions[fsize->index].h;
	return 0;
}

static int n1x_enum_frameintervals(struct file *file, void *priv, struct v4l2_frmivalenum *fival)
{
	u32 start_idx = (fival->width > 1920U || fival->height > 1200U) ? 2 : 0;
	u32 idx = start_idx + fival->index;

	if (!n1x_valid_pixfmt(fival->pixel_format))
		return -EINVAL;
	if (idx >= ARRAY_SIZE(n1x_fps_modes))
		return -EINVAL;
	fival->type = V4L2_FRMIVAL_TYPE_DISCRETE;
	fival->discrete.numerator = 1;
	fival->discrete.denominator = n1x_fps_modes[idx].fps;
	return 0;
}

static int n1x_enum_input(struct file *file, void *priv, struct v4l2_input *inp)
{
	if (inp->index != 0)
		return -EINVAL;
	inp->type = V4L2_INPUT_TYPE_CAMERA;
	strscpy(inp->name, "Integrated Camera", sizeof(inp->name));
	return 0;
}

static int n1x_g_input(struct file *file, void *priv, unsigned int *i)
{
	*i = 0;
	return 0;
}

static int n1x_s_input(struct file *file, void *priv, unsigned int i)
{
	return i == 0 ? 0 : -EINVAL;
}

static int n1x_g_parm(struct file *file, void *priv, struct v4l2_streamparm *sp)
{
	struct n1x_cam_dev *cam = video_drvdata(file);

	if (sp->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	sp->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
	sp->parm.capture.timeperframe.numerator = 1;
	sp->parm.capture.timeperframe.denominator = cam->fps;
	sp->parm.capture.readbuffers = 4;
	return 0;
}

static int n1x_s_parm(struct file *file, void *priv, struct v4l2_streamparm *sp)
{
	struct n1x_cam_dev *cam = video_drvdata(file);
	u32 old_raw_w = cam->raw_w;
	u32 old_raw_h = cam->raw_h;
	u32 req_fps = 30;

	if (sp->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;

	if (sp->parm.capture.timeperframe.numerator &&
	    sp->parm.capture.timeperframe.denominator) {
		req_fps = sp->parm.capture.timeperframe.denominator /
			  sp->parm.capture.timeperframe.numerator;
	}

	cam->fps = req_fps;
	n1x_update_timing(cam);

	if (cam->streaming && !cam->suspending) {
		if (cam->raw_w != old_raw_w || cam->raw_h != old_raw_h) {
			/* Seamlessly restart pipeline if sensor readout geometry changes */
			unsigned long flags;

			if (cam->thread) {
				wake_up_interruptible(&cam->frame_wq);
				kthread_stop(cam->thread);
				cam->thread = NULL;
			}
			spin_lock_irqsave(&cam->ov_i2c_spin, flags);
			cam->ov_pend_dirty = false;
			spin_unlock_irqrestore(&cam->ov_i2c_spin, flags);
			cancel_work_sync(&cam->ov_i2c_work);
			cam->p2_last_out_iova = 0ULL;
			cam->p2_tnr_frame = 0U;
			cam->tnr_valid = false;
			n1x_pipeline_stop(cam);
			msleep(5);
			if (n1x_pipeline_start(cam) == 0) {
				cam->thread = kthread_run(n1x_capture_thread, cam,
							  "n1x_cam_cap");
				if (IS_ERR(cam->thread)) {
					cam->thread = NULL;
					WRITE_ONCE(cam->streaming, false);
					n1x_pipeline_stop(cam);
					return_all_buffers(cam, VB2_BUF_STATE_ERROR);
				}
			} else {
				WRITE_ONCE(cam->streaming, false);
				return_all_buffers(cam, VB2_BUF_STATE_ERROR);
			}
		} else {
			if (cam->hw_isp_powered && cam->mbox)
				mbox_set_dvfs(cam->mbox, 2U, n1x_select_camsys_mhz(cam),
					      "CAMSYS DVFS");
			if (cam->imgsys_powered && cam->mbox1)
				mbox_set_dvfs(cam->mbox1, 1U, n1x_select_imgsys_mhz(cam),
					      "IMGSYS DVFS");
			if (cam->ae_auto && cam->ae_phys_energy > 0) {
				u16 new_vts = cam->vts;
				u32 new_dg_q12 = cam->ae_dgain_q12 ? cam->ae_dgain_q12 : 4096U;
				u64 e_mode = div_u64(cam->ae_phys_energy *
						     (u64)n1x_line_rate_hz(cam),
						     (u64)n1x_bin_sens(cam) * 10000ULL);

				n1x_ae_decompose_pline(cam, e_mode, &new_vts,
						       &cam->cur_exp, &cam->cur_again,
						       &new_dg_q12);
				ov_set_vts_exposure_gain(cam, new_vts, cam->cur_exp,
							 cam->cur_again);
				memset(cam->dgn_ring_seq, 0, sizeof(cam->dgn_ring_seq));
				cam->ae_dgain_q12 = new_dg_q12;
				if (new_dg_q12 != cam->cur_dgain_q12) {
					cam->cur_dgain_q12 = new_dg_q12;
					cam->cur_dgain = (new_dg_q12 + 8U) >> 4;
					cam->hw_dgn_dirty = true;
				}
				n1x_sync_ae_ctrls(cam);
				cam->hw_obc_dirty = true;
				cam->hw_dm_dirty = true;
				cam->ae_locked = false;
				cam->ae_settle = 2U;
			} else {
				cam->cur_vts = cam->vts;
				cam->hw_vts = 0;
				cam->hw_exp = 0;
				cam->hw_again = 0;
				ov_set_vts(cam, cam->vts);
				if (cam->cur_exp > cam->max_exp) {
					cam->cur_exp = cam->max_exp;
					ov_set_vts_exposure_gain(cam, cam->vts,
								 cam->cur_exp,
								 cam->cur_again);
				}
			}
		}
	} else {
		cam->cur_vts = cam->vts;
	}

	pr_info(DRV_NAME ": framerate set to %u fps (VTS=0x%04x, max_exp=%u)\n",
		cam->fps, cam->vts, cam->max_exp);
	return n1x_g_parm(file, priv, sp);
}

static const struct v4l2_ioctl_ops n1x_ioctl_ops = {
	.vidioc_querycap           = n1x_querycap,
	.vidioc_enum_fmt_vid_cap   = n1x_enum_fmt,
	.vidioc_g_fmt_vid_cap      = n1x_g_fmt,
	.vidioc_s_fmt_vid_cap      = n1x_s_fmt,
	.vidioc_try_fmt_vid_cap    = n1x_try_fmt,
	.vidioc_enum_framesizes    = n1x_enum_framesizes,
	.vidioc_enum_frameintervals = n1x_enum_frameintervals,
	.vidioc_enum_input         = n1x_enum_input,
	.vidioc_g_input            = n1x_g_input,
	.vidioc_s_input            = n1x_s_input,
	.vidioc_g_parm             = n1x_g_parm,
	.vidioc_s_parm             = n1x_s_parm,
	.vidioc_reqbufs            = vb2_ioctl_reqbufs,
	.vidioc_querybuf           = vb2_ioctl_querybuf,
	.vidioc_qbuf               = vb2_ioctl_qbuf,
	.vidioc_dqbuf              = vb2_ioctl_dqbuf,
	.vidioc_create_bufs        = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf        = vb2_ioctl_prepare_buf,
	.vidioc_expbuf             = vb2_ioctl_expbuf,
	.vidioc_streamon           = vb2_ioctl_streamon,
	.vidioc_streamoff          = vb2_ioctl_streamoff,
	.vidioc_subscribe_event    = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event  = v4l2_event_unsubscribe,
};

static const struct v4l2_file_operations n1x_fops = {
	.owner          = THIS_MODULE,
	.open           = v4l2_fh_open,
	.release        = vb2_fop_release,
	.read           = vb2_fop_read,
	.poll           = vb2_fop_poll,
	.mmap           = vb2_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

/* ==================== V4L2 Controls ==================== */

#define N1X_CID_USER_CUSTOM_BASE (V4L2_CID_USER_BASE + 0x1000)
#define N1X_CID_CAM_CUSTOM_BASE  (V4L2_CID_CAMERA_CLASS_BASE + 0x1000)
#define N1X_CID_PROC_CUSTOM_BASE (V4L2_CID_IMAGE_PROC_CLASS_BASE + 0x1000)

/* 1. Noise Reduction & Color/Tone Calibration (after Sharpness & Backlight Comp) */
#define N1X_CID_SNR_LEVEL      (N1X_CID_USER_CUSTOM_BASE + 0)
#define N1X_CID_TNR_LEVEL      (N1X_CID_USER_CUSTOM_BASE + 1)
#define N1X_CID_CHROMA_NR      (N1X_CID_USER_CUSTOM_BASE + 2)
#define N1X_CID_CCM_STR        (N1X_CID_USER_CUSTOM_BASE + 3)
#define N1X_CID_LSC_STR        (N1X_CID_USER_CUSTOM_BASE + 4)
#define N1X_CID_BLACK_LEVEL    (N1X_CID_USER_CUSTOM_BASE + 5)

/* 2. Camera & Auto-Exposure Group (with Exposure Metering & 3A Lock) */
#define N1X_CID_FACE_AE        (N1X_CID_CAM_CUSTOM_BASE + 0)

/*
 * 3. Reset Defaults & Hardware ISP Pipeline Block Toggles (bottom section).
 * Keep N1X_CID_RESET_DEFAULTS (WRITE_ONLY button) before readable booleans so
 * every V4L2 control class ends on a readable control (guvcview G_EXT_CTRLS quirk).
 */
#define N1X_CID_RESET_DEFAULTS (N1X_CID_PROC_CUSTOM_BASE + 0)
#define N1X_CID_HW_BPC         (N1X_CID_PROC_CUSTOM_BASE + 1)
#define N1X_CID_HW_LTM_EN      (N1X_CID_PROC_CUSTOM_BASE + 2)
#define N1X_CID_WPE_EN         (N1X_CID_PROC_CUSTOM_BASE + 3)
#define N1X_CID_MCNR_MS_EN     (N1X_CID_PROC_CUSTOM_BASE + 4)
#define N1X_CID_TNC_BCE_EN     (N1X_CID_PROC_CUSTOM_BASE + 5)

static const s64 n1x_ev_bias_qmenu[] = {
	-2000, -1500, -1000, -500, 0, 500, 1000, 1500, 2000
};

static int n1x_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct n1x_cam_dev *cam = container_of(ctrl->handler, struct n1x_cam_dev, ctrl_hdl);

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE_AUTO: {
		bool was_auto = cam->ae_auto;

		cam->ae_auto = (ctrl->val == V4L2_EXPOSURE_AUTO ||
				ctrl->val == V4L2_EXPOSURE_APERTURE_PRIORITY);
		cam->ae_locked = false;
		cam->ae_hist_valid = false;
		cam->ae_settle = 1;
		if (!cam->ae_auto) {
			/* Seamlessly adopt live converged AE values when entering Manual */
			if (was_auto && cam->cur_exp > 0U) {
				u32 adopt_dg = cam->ae_dgain_q12 ?
					       ((cam->ae_dgain_q12 + 8U) >> 4) : cam->cur_dgain;

				cam->manual_exp = clamp_t(s32, (s32)cam->cur_exp, 8, 12492);
				cam->manual_gain = clamp_t(s32, (s32)cam->cur_again, 0x0100, 0x0f80);
				cam->manual_dgain = clamp_t(s32, (s32)adopt_dg, 256, 2048);
				if (cam->ctrl_exp)
					cam->ctrl_exp->val = cam->ctrl_exp->cur.val = cam->manual_exp;
				if (cam->ctrl_gain)
					cam->ctrl_gain->val = cam->ctrl_gain->cur.val = cam->manual_gain;
				if (cam->ctrl_dgain)
					cam->ctrl_dgain->val = cam->ctrl_dgain->cur.val = cam->manual_dgain;
			}
			memset(cam->dgn_ring_seq, 0, sizeof(cam->dgn_ring_seq));
			cam->cur_exp = clamp_t(u32, (u32)cam->manual_exp, 8U,
					       cam->max_exp ? cam->max_exp : 12492U);
			cam->cur_again = clamp_t(u32, (u32)cam->manual_gain, 0x0100U, 0x0f80U);
			cam->cur_dgain = clamp_t(u32, (u32)cam->manual_dgain, 256U, 2048U);
			cam->cur_dgain_q12 = cam->cur_dgain << 4;
			cam->ae_dgain_q12 = cam->cur_dgain_q12;
			cam->hw_obc_dirty = true;
			cam->hw_dgn_dirty = true;
			cam->hw_dm_dirty = true;
			cam->hw_bpc_dirty = true;
			cam->hw_rnr_dirty = true;
			if (cam->streaming && !cam->suspending)
				ov_set_vts_exposure_gain(cam, cam->vts,
							 cam->cur_exp, cam->cur_again);
		}
		break;
	}
	case V4L2_CID_EXPOSURE_AUTO_PRIORITY:
		cam->auto_lowlight_fps = !!ctrl->val;
		cam->ae_locked = false;
		if (!cam->auto_lowlight_fps && cam->cur_vts > cam->vts) {
			cam->cur_exp = min_t(u32, cam->cur_exp, cam->max_exp);
			if (cam->streaming && !cam->suspending)
				ov_set_vts_exposure_gain(cam, cam->vts, cam->cur_exp,
							 cam->cur_again);
			else
				cam->cur_vts = cam->vts;
			n1x_save_ae_energy(cam, cam->cur_exp, cam->cur_again, cam->cur_dgain);
		}
		break;
	case V4L2_CID_AUTO_EXPOSURE_BIAS:
		cam->ev_bias_idx = clamp_t(s32, ctrl->val, 0,
					   (s32)ARRAY_SIZE(n1x_ev_bias_qmenu) - 1);
		cam->ae_locked = false;
		break;
	case V4L2_CID_EXPOSURE:
		cam->manual_exp = ctrl->val;
		if (!cam->ae_auto) {
			cam->cur_exp = clamp_t(u32, (u32)cam->manual_exp, 8U,
					       cam->max_exp ? cam->max_exp : 12492U);
			cam->hw_obc_dirty = true;
			if (cam->streaming && !cam->suspending)
				ov_set_vts_exposure_gain(cam, cam->vts,
							 cam->cur_exp, cam->cur_again);
		}
		break;
	case V4L2_CID_GAIN:
		cam->manual_gain = ctrl->val;
		if (!cam->ae_auto) {
			cam->cur_again = (u32)cam->manual_gain;
			cam->hw_obc_dirty = true;
			cam->hw_dm_dirty = true;
			cam->hw_bpc_dirty = true;
			cam->hw_rnr_dirty = true;
			if (cam->streaming && !cam->suspending)
				ov_set_vts_exposure_gain(cam, cam->vts,
							 cam->cur_exp, cam->cur_again);
		}
		break;
	case V4L2_CID_DIGITAL_GAIN:
		cam->manual_dgain = ctrl->val;
		if (!cam->ae_auto) {
			memset(cam->dgn_ring_seq, 0, sizeof(cam->dgn_ring_seq));
			cam->cur_dgain = (u32)cam->manual_dgain;
			cam->cur_dgain_q12 = cam->cur_dgain << 4;
			cam->ae_dgain_q12 = cam->cur_dgain_q12;
			cam->hw_dgn_dirty = true;
			cam->hw_dm_dirty = true;
			cam->hw_bpc_dirty = true;
			cam->hw_rnr_dirty = true;
		}
		break;
	case V4L2_CID_BRIGHTNESS:
		cam->brightness = ctrl->val;
		n1x_rebuild_ae_unmap_lut(cam);
		cam->hw_ggm_dirty = true;
		break;
	case V4L2_CID_CONTRAST:
		cam->contrast = ctrl->val;
		n1x_rebuild_ae_unmap_lut(cam);
		cam->hw_ggm_dirty = true;
		cam->tnr_reset_frames = 4U;
		break;
	case V4L2_CID_SATURATION:
		cam->saturation = ctrl->val;
		cam->hw_g2c_dirty = true;
		cam->tnr_reset_frames = 4U;
		break;
	case V4L2_CID_AUTO_WHITE_BALANCE: {
		bool was_awb = cam->awb_auto;

		cam->awb_auto = !!ctrl->val;
		if (!cam->awb_auto) {
			if (was_awb && cam->wb_r_q9 && cam->wb_b_q9) {
				cam->red_balance = clamp_t(s32, (s32)cam->wb_r_q9, 256, 2048);
				cam->blue_balance = clamp_t(s32, (s32)cam->wb_b_q9, 256, 2048);
				cam->wb_temp_k = n1x_cct_to_kelvin(cam->cur_t_cct);
				if (cam->ctrl_wb_r)
					cam->ctrl_wb_r->val = cam->ctrl_wb_r->cur.val = cam->red_balance;
				if (cam->ctrl_wb_b)
					cam->ctrl_wb_b->val = cam->ctrl_wb_b->cur.val = cam->blue_balance;
				if (cam->ctrl_wb_temp)
					cam->ctrl_wb_temp->val = cam->ctrl_wb_temp->cur.val = cam->wb_temp_k;
			}
			cam->wb_r_q9 = (u32)cam->red_balance;
			cam->wb_b_q9 = (u32)cam->blue_balance;
			cam->cur_t_cct = n1x_wb_to_cct_blend(cam->wb_r_q9, cam->wb_b_q9);
			cam->hw_ccm_dirty = true;
			cam->hw_dgn_dirty = true;
			cam->hw_lsc_dirty = true;
			cam->tnr_valid = false;
			cam->tnr_reset_frames = 4U;
		}
		break;
	}
	case V4L2_CID_WHITE_BALANCE_TEMPERATURE: {
		u32 r_q9 = 920U, b_q9 = 836U;

		cam->wb_temp_k = ctrl->val;
		n1x_kelvin_to_wb(cam->wb_temp_k, &r_q9, &b_q9);
		cam->red_balance = (s32)r_q9;
		cam->blue_balance = (s32)b_q9;
		if (cam->ctrl_wb_r)
			cam->ctrl_wb_r->val = cam->ctrl_wb_r->cur.val = cam->red_balance;
		if (cam->ctrl_wb_b)
			cam->ctrl_wb_b->val = cam->ctrl_wb_b->cur.val = cam->blue_balance;
		if (!cam->awb_auto) {
			cam->wb_r_q9 = r_q9;
			cam->wb_b_q9 = b_q9;
			cam->cur_t_cct = n1x_wb_to_cct_blend(cam->wb_r_q9, cam->wb_b_q9);
			cam->hw_ccm_dirty = true;
			cam->hw_dgn_dirty = true;
			cam->hw_lsc_dirty = true;
			cam->tnr_valid = false;
			cam->tnr_reset_frames = 4U;
		}
		break;
	}
	case V4L2_CID_RED_BALANCE:
		cam->red_balance = ctrl->val;
		if (!cam->awb_auto) {
			cam->wb_r_q9 = (u32)cam->red_balance;
			cam->cur_t_cct = n1x_wb_to_cct_blend(cam->wb_r_q9, cam->wb_b_q9);
			cam->wb_temp_k = n1x_cct_to_kelvin(cam->cur_t_cct);
			if (cam->ctrl_wb_temp)
				cam->ctrl_wb_temp->val = cam->ctrl_wb_temp->cur.val = cam->wb_temp_k;
			cam->hw_ccm_dirty = true;
			cam->hw_dgn_dirty = true;
			cam->hw_lsc_dirty = true;
			cam->tnr_valid = false;
			cam->tnr_reset_frames = 4U;
		}
		break;
	case V4L2_CID_BLUE_BALANCE:
		cam->blue_balance = ctrl->val;
		if (!cam->awb_auto) {
			cam->wb_b_q9 = (u32)cam->blue_balance;
			cam->cur_t_cct = n1x_wb_to_cct_blend(cam->wb_r_q9, cam->wb_b_q9);
			cam->wb_temp_k = n1x_cct_to_kelvin(cam->cur_t_cct);
			if (cam->ctrl_wb_temp)
				cam->ctrl_wb_temp->val = cam->ctrl_wb_temp->cur.val = cam->wb_temp_k;
			cam->hw_ccm_dirty = true;
			cam->hw_dgn_dirty = true;
			cam->hw_lsc_dirty = true;
			cam->tnr_valid = false;
			cam->tnr_reset_frames = 4U;
		}
		break;
	case V4L2_CID_GAMMA:
		cam->gamma_val = ctrl->val;
		n1x_rebuild_ae_unmap_lut(cam);
		cam->hw_ggm_dirty = true;
		cam->tnr_reset_frames = 4U;
		break;
	case V4L2_CID_SHARPNESS:
		cam->sharpness = ctrl->val;
		cam->hw_dm_dirty = true;
		cam->tnr_reset_frames = 4U;
		break;
	case V4L2_CID_BACKLIGHT_COMPENSATION:
		cam->backlight_comp = ctrl->val;
		cam->ae_locked = false;
		break;
	case V4L2_CID_POWER_LINE_FREQUENCY:
		cam->power_line_freq = ctrl->val;
		cam->ae_locked = false;
		break;
	case V4L2_CID_EXPOSURE_METERING:
		cam->ae_metering = ctrl->val;
		cam->ae_locked = false;
		break;
	case V4L2_CID_ZOOM_ABSOLUTE:
		cam->zoom_abs = ctrl->val;
		cam->hw_drz_dirty = true;
		cam->hw_rnr_dirty = true;
		cam->tnr_valid = false;
		cam->tnr_reset_frames = 4U;
		break;
	case V4L2_CID_3A_LOCK:
		cam->lock_3a = ctrl->val;
		if (cam->lock_3a & V4L2_LOCK_EXPOSURE)
			memset(cam->dgn_ring_seq, 0, sizeof(cam->dgn_ring_seq));
		else
			cam->ae_locked = false;
		break;
	case N1X_CID_FACE_AE:
		cam->face_ae_en = !!ctrl->val;
		if (!cam->face_ae_en) {
			cam->face_conf = 0;
			cam->face_skin_ymax = 0;
			cam->skin_ema_q4 = 0;
		}
		cam->ae_locked = false;
		break;
	case N1X_CID_LSC_STR:
		cam->lsc_strength = ctrl->val;
		cam->hw_lsc_dirty = true;
		cam->hw_dm_dirty = true;
		cam->hw_dgn_dirty = true;
		cam->tnr_reset_frames = 4U;
		break;
	case N1X_CID_BLACK_LEVEL:
		cam->black_level = ctrl->val;
		n1x_rebuild_ae_unmap_lut(cam);
		cam->hw_ggm_dirty = true;
		cam->tnr_reset_frames = 4U;
		break;
	case N1X_CID_SNR_LEVEL:
		cam->snr_level = ctrl->val;
		cam->hw_dm_dirty = true;
		cam->hw_rnr_dirty = true;
		cam->tnr_reset_frames = 4U;
		break;
	case N1X_CID_TNR_LEVEL:
		cam->tnr_level = ctrl->val;
		if (cam->tnr_level == 0)
			cam->tnr_valid = false;
		break;
	case N1X_CID_CHROMA_NR:
		cam->cnr_en = !!ctrl->val;
		break;
	case N1X_CID_CCM_STR:
		cam->ccm_strength = ctrl->val;
		cam->hw_ccm_dirty = true;
		cam->tnr_valid = false;
		cam->tnr_reset_frames = 4U;
		break;
	case N1X_CID_HW_BPC:
		cam->bpc_en = !!ctrl->val;
		cam->hw_bpc_dirty = true;
		break;
	case N1X_CID_WPE_EN:
		cam->wpe_ctrl_en = !!ctrl->val;
		cam->tnr_reset_frames = 4U;
		break;
	case N1X_CID_MCNR_MS_EN:
		cam->mcnr_ms_ctrl_en = !!ctrl->val;
		cam->mcnr_f12_valid = false;
		cam->tnr_reset_frames = 4U;
		break;
	case N1X_CID_TNC_BCE_EN:
		cam->tnc_ctrl_en = !!ctrl->val;
		break;
	case N1X_CID_HW_LTM_EN:
		cam->hw_ltm_en = !!ctrl->val;
		cam->hw_ltm_dirty = true;
		cam->tnr_reset_frames = 4U;
		break;
	case N1X_CID_RESET_DEFAULTS: {
		struct v4l2_ctrl *c;

		list_for_each_entry(c, &cam->ctrl_hdl.ctrls, node) {
			if (c == ctrl ||
			    c->type == V4L2_CTRL_TYPE_CTRL_CLASS ||
			    c->type == V4L2_CTRL_TYPE_BUTTON)
				continue;
			__v4l2_ctrl_s_ctrl(c, c->default_value);
		}
		/* Preserve converged live AWB gains when AWB stays Automatic so Reset Defaults never flashes pink/warm */
		if (!cam->awb_auto) {
			cam->wb_r_q9 = 920;
			cam->wb_b_q9 = 836;
			cam->cur_t_cct = n1x_wb_to_cct_blend(cam->wb_r_q9, cam->wb_b_q9);
		}
		cam->hw_ccm_dirty = true;
		cam->hw_dgn_dirty = true;
		cam->hw_dm_dirty = true;
		cam->hw_bpc_dirty = true;
		cam->hw_lsc_dirty = true;
		cam->hw_ggm_dirty = true;
		cam->hw_g2c_dirty = true;
		cam->hw_drz_dirty = true;
		cam->hw_ltm_dirty = true;
		cam->hw_rnr_dirty = true;
		cam->tnr_reset_frames = 4U;
		cam->ae_locked = false;
		cam->ae_hist_valid = false;
		cam->ae_settle = 1;
		memset(cam->dgn_ring_seq, 0, sizeof(cam->dgn_ring_seq));
		break;
	}
	case V4L2_CID_HFLIP:
		cam->hflip = ctrl->val;
		cam->tnr_valid = false;
		if (cam->use_hw_isp) {
			cam->hw_flip_dirty = true;
			cam->tnr_reset_frames = 3U;
		}
		break;
	case V4L2_CID_VFLIP:
		cam->vflip = ctrl->val;
		cam->tnr_valid = false;
		if (cam->use_hw_isp) {
			cam->hw_flip_dirty = true;
			cam->tnr_reset_frames = 3U;
		}
		break;
	case V4L2_CID_TEST_PATTERN:
		cam->test_pattern = ctrl->val;
		cam->hw_dgn_dirty = true;
		if (cam->streaming) {
			if (cam->test_pattern == 0) {
				ov_write_reg(cam, 0x50c1, 0x00);
				ov_write_reg(cam, 0x53c1, 0x00);
				ov_write_reg(cam, 0x5000, (cam->raw_w == 3840U) ? 0x5d : 0x55);
			} else {
				ov_write_reg(cam, 0x5000, 0x5f);
				ov_write_reg(cam, 0x53c1, 0x01);
				ov_write_reg(cam, 0x50c1, 0x01);
			}
			cam->tnr_valid = false;
			cam->tnr_reset_frames = 4U;
			cam->ae_locked = false;
		}
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const char * const n1x_test_pattern_menu[] = {
	"Disabled",
	"100% Color Bars",
	"Midtone Color Bars",
};

static const struct v4l2_ctrl_ops n1x_ctrl_ops = {
	.s_ctrl = n1x_s_ctrl,
};

static const struct v4l2_ctrl_config n1x_custom_ctrls[] = {
	{
		.ops = &n1x_ctrl_ops,
		.id = N1X_CID_RESET_DEFAULTS,
		.name = "Reset Defaults",
		.type = V4L2_CTRL_TYPE_BUTTON,
	},
	{
		.ops = &n1x_ctrl_ops,
		.id = N1X_CID_FACE_AE,
		.name = "Face Detection AE",
		.type = V4L2_CTRL_TYPE_BOOLEAN,
		.min = 0, .max = 1, .step = 1, .def = 1,
	},
	{
		.ops = &n1x_ctrl_ops,
		.id = N1X_CID_SNR_LEVEL,
		.name = "Spatial NR (0=Off..10=Max)",
		.type = V4L2_CTRL_TYPE_INTEGER,
		.min = 0, .max = 10, .step = 1, .def = 2,
	},
	{
		.ops = &n1x_ctrl_ops,
		.id = N1X_CID_TNR_LEVEL,
		.name = "Temporal NR (0=Off..10=Max)",
		.type = V4L2_CTRL_TYPE_INTEGER,
		.min = 0, .max = 10, .step = 1, .def = 4,
	},
	{
		.ops = &n1x_ctrl_ops,
		.id = N1X_CID_CHROMA_NR,
		.name = "Chroma NR",
		.type = V4L2_CTRL_TYPE_BOOLEAN,
		.min = 0, .max = 1, .step = 1, .def = 1,
	},
	{
		.ops = &n1x_ctrl_ops,
		.id = N1X_CID_LSC_STR,
		.name = "Vignette Correction (LSC %)",
		.type = V4L2_CTRL_TYPE_INTEGER,
		.min = 0, .max = 100, .step = 1, .def = 50,
	},
	{
		.ops = &n1x_ctrl_ops,
		.id = N1X_CID_BLACK_LEVEL,
		.name = "Black Level",
		.type = V4L2_CTRL_TYPE_INTEGER,
		.min = 0, .max = 32, .step = 1, .def = 0,
	},
	{
		.ops = &n1x_ctrl_ops,
		.id = N1X_CID_CCM_STR,
		.name = "Color Matrix (CCM %)",
		.type = V4L2_CTRL_TYPE_INTEGER,
		.min = 0, .max = 100, .step = 5, .def = 100,
	},
	{
		.ops = &n1x_ctrl_ops,
		.id = N1X_CID_HW_BPC,
		.name = "HW Bad Pixel Correction",
		.type = V4L2_CTRL_TYPE_BOOLEAN,
		.min = 0, .max = 1, .step = 1, .def = 1,
	},
	{
		.ops = &n1x_ctrl_ops,
		.id = N1X_CID_WPE_EN,
		.name = "HW Motion Warp (WPE)",
		.type = V4L2_CTRL_TYPE_BOOLEAN,
		.min = 0, .max = 1, .step = 1, .def = 1,
	},
	{
		.ops = &n1x_ctrl_ops,
		.id = N1X_CID_MCNR_MS_EN,
		.name = "HW Multi-Scale MCNR",
		.type = V4L2_CTRL_TYPE_BOOLEAN,
		.min = 0, .max = 1, .step = 1, .def = 1,
	},
	{
		.ops = &n1x_ctrl_ops,
		.id = N1X_CID_TNC_BCE_EN,
		.name = "HW Tone Mapping (TNC)",
		.type = V4L2_CTRL_TYPE_BOOLEAN,
		.min = 0, .max = 1, .step = 1, .def = 1,
	},
	{
		.ops = &n1x_ctrl_ops,
		.id = N1X_CID_HW_LTM_EN,
		.name = "HW Pass-1 LTM",
		.type = V4L2_CTRL_TYPE_BOOLEAN,
		.min = 0, .max = 1, .step = 1, .def = 1,
	},
};

/* ==================== ACPI Privacy Switch (Lenovo WMIU) ==================== */

#define N1X_WMIU_NOTIFY_OSD   0xD0
#define N1X_OSD_CAM_OPEN      0x0C
#define N1X_OSD_CAM_CLOSED    0x0D

static void n1x_wmiu_notify(acpi_handle handle, u32 event, void *data)
{
	union acpi_object param = {
		.integer = {
			.type = ACPI_TYPE_INTEGER,
			.value = event,
		},
	};
	struct acpi_object_list args = {
		.count = 1,
		.pointer = &param,
	};
	unsigned long long val = 0;

	if (event != N1X_WMIU_NOTIFY_OSD)
		return;

	if (ACPI_FAILURE(acpi_evaluate_integer(handle, "_WED", &args, &val)))
		return;

	if (val == N1X_OSD_CAM_CLOSED) {
		privacy_mute = true;
		pr_info(DRV_NAME ": privacy switch CLOSED (camera muted)\n");
	} else if (val == N1X_OSD_CAM_OPEN) {
		privacy_mute = false;
		pr_info(DRV_NAME ": privacy switch OPEN (camera active)\n");
	}
}

static int n1x_pm_notify(struct notifier_block *nb, unsigned long mode,
			 void *unused)
{
	struct n1x_cam_dev *cam = container_of(nb, struct n1x_cam_dev, pm_nb);

	switch (mode) {
	case PM_SUSPEND_PREPARE:
	case PM_HIBERNATION_PREPARE:
		mutex_lock(&cam->lock);
		cam->suspending = true;
		cam->resume_stream = false;
		if (cam->streaming) {
			if (cam->thread) {
				wake_up_interruptible(&cam->frame_wq);
				kthread_stop(cam->thread);
				cam->thread = NULL;
			}
			{
				unsigned long flags;

				spin_lock_irqsave(&cam->ov_i2c_spin, flags);
				cam->ov_pend_dirty = false;
				spin_unlock_irqrestore(&cam->ov_i2c_spin, flags);
			}
			cancel_work_sync(&cam->ov_i2c_work);
			n1x_pipeline_stop(cam);
			msleep(5);
			cam->resume_stream = true;
		}
		n1x_hw_isp_power_off(cam);
		n1x_hw_power_off(cam);
		mutex_unlock(&cam->lock);
		break;

	case PM_POST_SUSPEND:
	case PM_POST_HIBERNATION:
		mutex_lock(&cam->lock);
		cam->suspending = false;
		if (cam->resume_stream && cam->streaming) {
			if (n1x_pipeline_start(cam) == 0) {
				cam->thread = kthread_run(n1x_capture_thread, cam,
							  "n1x_cam_cap");
				if (IS_ERR(cam->thread)) {
					cam->thread = NULL;
					cam->streaming = false;
					n1x_pipeline_stop(cam);
				}
			} else {
				cam->streaming = false;
			}
		}
		cam->resume_stream = false;
		mutex_unlock(&cam->lock);
		break;
	default:
		break;
	}
	return NOTIFY_DONE;
}

/* ==================== SMMU v3 Raw & LSC Buffer Mapping ==================== */

static void *n1x_alloc_cq_buf(size_t size)
{
	void *p = alloc_pages_exact(size, GFP_KERNEL | GFP_DMA32 | __GFP_NOWARN | __GFP_ZERO);

	return p ? p : vzalloc(size);
}

static void n1x_free_cq_buf(void *p, size_t size)
{
	if (!p)
		return;
	if (is_vmalloc_addr(p))
		vfree(p);
	else
		free_pages_exact(p, size);
}

static int n1x_map_vmalloc_iova(struct iommu_domain *dom, unsigned long iova,
				void *vaddr, size_t size, int prot)
{
	size_t off;
	int ret;

	for (off = 0; off < size; off += PAGE_SIZE) {
		struct page *pg = is_vmalloc_addr(vaddr) ?
				  vmalloc_to_page(vaddr + off) :
				  virt_to_page(vaddr + off);
		if (!pg) {
			ret = -EFAULT;
			goto err_unmap;
		}
		ret = iommu_map(dom, iova + off, page_to_phys(pg), PAGE_SIZE,
				prot, GFP_KERNEL);
		if (ret)
			goto err_unmap;
	}
	return 0;

err_unmap:
	if (off)
		iommu_unmap(dom, iova, off);
	return ret;
}

static int n1x_alloc_raw_bufs(struct n1x_cam_dev *cam)
{
	size_t sz = PAGE_ALIGN(MAX_DMA_BUF_SZ);
	int prot = IOMMU_READ | IOMMU_WRITE | IOMMU_CACHE;
	size_t i;
	int ret;

	cam->raw_cpu[0] = vmalloc(sz);
	cam->raw_cpu[1] = vmalloc(sz);
	cam->raw_cpu[2] = vmalloc(sz);
	cam->raw_cpu[3] = vmalloc(sz);
	cam->raw16 = vmalloc((size_t)MAX_RAW_W * MAX_RAW_H * sizeof(u16));
	if (!cam->raw_cpu[0] || !cam->raw_cpu[1] || !cam->raw_cpu[2] ||
	    !cam->raw_cpu[3] || !cam->raw16)
		return -ENOMEM;

	cam->isp_domain = iommu_paging_domain_alloc(cam->isp_dev);
	if (IS_ERR(cam->isp_domain)) {
		ret = PTR_ERR(cam->isp_domain);
		cam->isp_domain = NULL;
		pr_err(DRV_NAME ": iommu_paging_domain_alloc failed: %d\n", ret);
		return ret;
	}
	ret = iommu_attach_device(cam->isp_domain, cam->isp_dev);
	if (ret) {
		pr_err(DRV_NAME ": iommu_attach_device(NVDA2801:00) failed: %d\n", ret);
		iommu_domain_free(cam->isp_domain);
		cam->isp_domain = NULL;
		return ret;
	}
	ret = n1x_map_vmalloc_iova(cam->isp_domain, RAW_IOVA_BASE0,
				   cam->raw_cpu[0], sz, prot);
	if (ret) {
		prot = IOMMU_READ | IOMMU_WRITE;
		ret = n1x_map_vmalloc_iova(cam->isp_domain, RAW_IOVA_BASE0,
					   cam->raw_cpu[0], sz, prot);
		if (ret)
			goto err_detach;
	}
	ret = n1x_map_vmalloc_iova(cam->isp_domain, RAW_IOVA_BASE1,
				   cam->raw_cpu[1], sz, prot);
	if (ret) {
		iommu_unmap(cam->isp_domain, RAW_IOVA_BASE0, sz);
		goto err_detach;
	}
	ret = n1x_map_vmalloc_iova(cam->isp_domain, RAW_IOVA_BASE2,
				   cam->raw_cpu[2], sz, prot);
	if (ret) {
		iommu_unmap(cam->isp_domain, RAW_IOVA_BASE1, sz);
		iommu_unmap(cam->isp_domain, RAW_IOVA_BASE0, sz);
		goto err_detach;
	}
	ret = n1x_map_vmalloc_iova(cam->isp_domain, RAW_IOVA_BASE3,
				   cam->raw_cpu[3], sz, prot);
	if (ret) {
		iommu_unmap(cam->isp_domain, RAW_IOVA_BASE2, sz);
		iommu_unmap(cam->isp_domain, RAW_IOVA_BASE1, sz);
		iommu_unmap(cam->isp_domain, RAW_IOVA_BASE0, sz);
		goto err_detach;
	}

	cam->dma_coherent = !!(prot & IOMMU_CACHE);
	cam->raw_dma[0] = RAW_IOVA_BASE0;
	cam->raw_dma[1] = RAW_IOVA_BASE1;
	cam->raw_dma[2] = RAW_IOVA_BASE2;
	cam->raw_dma[3] = RAW_IOVA_BASE3;

	/* Synthesize 3-illuminant 16x16 bicubic LSC_R1 tables + 4th live CT-blend slot */
	cam->lsc_avail = false;
	cam->cur_lsc_blend_cct = -1;
	cam->lsc_cpu = vmalloc(LSC_BUF_SIZE);
	if (cam->lsc_cpu) {
		int lsc_prot = IOMMU_READ | (prot & IOMMU_CACHE);

		n1x_lsc_build_tables(cam->lsc_cpu);
		for (i = 0; i < LSC_BUF_SIZE; i += 64)
			asm volatile("dc cvac, %0" :: "r"(cam->lsc_cpu + i) : "memory");
		dsb(sy);
		if (n1x_map_vmalloc_iova(cam->isp_domain, LSC_IOVA_BASE,
					 cam->lsc_cpu, LSC_BUF_SIZE, lsc_prot) == 0) {
			cam->lsc_dma[0] = LSC_IOVA_BASE;
			cam->lsc_dma[1] = LSC_IOVA_BASE + LSC_TBL_SIZE;
			cam->lsc_dma[2] = LSC_IOVA_BASE + 2 * LSC_TBL_SIZE;
			cam->lsc_dma[3] = LSC_IOVA_BASE + 3 * LSC_TBL_SIZE;
			cam->lsc_avail = true;
		} else {
			vfree(cam->lsc_cpu);
			cam->lsc_cpu = NULL;
		}
	}

	/* Allocate and map LTMSGO_R1 (4KB) & LTMSBO_R1 (32KB) HW LTM stats DMA buffers */
	cam->ltms_avail = false;
	cam->ltmsgo_cpu = vmalloc(LTMSGO_BUF_SIZE);
	cam->ltmsbo_cpu = vmalloc(LTMSBO_BUF_SIZE);
	if (cam->ltmsgo_cpu && cam->ltmsbo_cpu) {
		memset(cam->ltmsgo_cpu, 0, LTMSGO_BUF_SIZE);
		memset(cam->ltmsbo_cpu, 0, LTMSBO_BUF_SIZE);
		if (n1x_map_vmalloc_iova(cam->isp_domain, LTMSGO_IOVA_BASE,
					 cam->ltmsgo_cpu, LTMSGO_BUF_SIZE, prot) == 0 &&
		    n1x_map_vmalloc_iova(cam->isp_domain, LTMSBO_IOVA_BASE,
					 cam->ltmsbo_cpu, LTMSBO_BUF_SIZE, prot) == 0) {
			cam->ltmsgo_dma = LTMSGO_IOVA_BASE;
			cam->ltmsbo_dma = LTMSBO_IOVA_BASE;
			cam->ltms_avail = true;
		} else {
			iommu_unmap(cam->isp_domain, LTMSGO_IOVA_BASE, LTMSGO_BUF_SIZE);
			vfree(cam->ltmsgo_cpu); cam->ltmsgo_cpu = NULL;
			vfree(cam->ltmsbo_cpu); cam->ltmsbo_cpu = NULL;
		}
	} else {
		if (cam->ltmsgo_cpu) { vfree(cam->ltmsgo_cpu); cam->ltmsgo_cpu = NULL; }
		if (cam->ltmsbo_cpu) { vfree(cam->ltmsbo_cpu); cam->ltmsbo_cpu = NULL; }
	}

	/* Allocate and map AAO_R1 (512KB) HW 3A stats DMA buffer */
	cam->aa_avail = false;
	cam->aao_cpu = vmalloc(AAO_BUF_SIZE);
	if (cam->aao_cpu) {
		memset(cam->aao_cpu, 0, AAO_BUF_SIZE);
		if (n1x_map_vmalloc_iova(cam->isp_domain, AAO_IOVA_BASE,
					 cam->aao_cpu, AAO_BUF_SIZE, prot) == 0) {
			cam->aao_dma = AAO_IOVA_BASE;
			cam->aa_avail = true;
		} else {
			vfree(cam->aao_cpu);
			cam->aao_cpu = NULL;
		}
	}

	/* Allocate and map FLKO_R1 (128KB) HW 50/60 Hz flicker stats DMA buffer */
	cam->flk_avail = false;
	cam->flk_detected_hz = 50U;
	cam->flko_cpu = vmalloc(FLKO_BUF_SIZE);
	if (cam->flko_cpu) {
		memset(cam->flko_cpu, 0, FLKO_BUF_SIZE);
		if (n1x_map_vmalloc_iova(cam->isp_domain, FLKO_IOVA_BASE,
					 cam->flko_cpu, FLKO_BUF_SIZE, prot) == 0) {
			cam->flko_dma = FLKO_IOVA_BASE;
			cam->flk_avail = true;
		} else {
			vfree(cam->flko_cpu);
			cam->flko_cpu = NULL;
		}
	}

	/* Allocate and map Pass-2 IMGSYS (NVDA2802:00, Sx81, IO-coherent) buffers */
	cam->imgsys_mapped = false;
	if (cam->imgsys_domain) {
		int p2_prot = IOMMU_READ | IOMMU_WRITE | IOMMU_CACHE;

		cam->dip_cq_cpu = n1x_alloc_cq_buf(IMGSYS_CQ_SIZE);
		cam->gce_cmd2_cpu = vmalloc(GCE_CMD_SIZE);
		cam->p2_out_cpu[0] = vmalloc(IMGSYS_OUT_SIZE);
		cam->p2_out_cpu[1] = vmalloc(IMGSYS_OUT_SIZE);
		cam->p2_tnrw_cpu[0] = vmalloc(IMGSYS_TNRWI_SIZE);
		cam->p2_tnrw_cpu[1] = vmalloc(IMGSYS_TNRWI_SIZE);
		cam->p2_tnrwi_val = 0x40U;
		if (cam->p2_tnrw_cpu[0])
			memset(cam->p2_tnrw_cpu[0], cam->p2_tnrwi_val, IMGSYS_TNRWI_SIZE);
		if (cam->p2_tnrw_cpu[1])
			memset(cam->p2_tnrw_cpu[1], cam->p2_tnrwi_val, IMGSYS_TNRWI_SIZE);
		if (cam->dip_cq_cpu && cam->p2_out_cpu[0] && cam->p2_out_cpu[1] &&
		    cam->p2_tnrw_cpu[0] && cam->p2_tnrw_cpu[1] &&
		    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_CQ_IOVA,
					 cam->dip_cq_cpu, IMGSYS_CQ_SIZE, p2_prot) == 0 &&
		    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_IN0_IOVA,
					 cam->raw_cpu[0], sz, p2_prot) == 0 &&
		    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_IN1_IOVA,
					 cam->raw_cpu[1], sz, p2_prot) == 0 &&
		    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_IN2_IOVA,
					 cam->raw_cpu[2], sz, p2_prot) == 0 &&
		    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_IN3_IOVA,
					 cam->raw_cpu[3], sz, p2_prot) == 0 &&
		    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_OUT0_IOVA,
					 cam->p2_out_cpu[0], IMGSYS_OUT_SIZE, p2_prot) == 0 &&
		    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_OUT1_IOVA,
					 cam->p2_out_cpu[1], IMGSYS_OUT_SIZE, p2_prot) == 0 &&
		    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_TNRW0_IOVA,
					 cam->p2_tnrw_cpu[0], IMGSYS_TNRWI_SIZE, p2_prot) == 0 &&
		    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_TNRW1_IOVA,
					 cam->p2_tnrw_cpu[1], IMGSYS_TNRWI_SIZE, p2_prot) == 0) {
			cam->imgsys_mapped = true;
			pr_info(DRV_NAME ": mapped Pass-2 IMGSYS SMMU (CQ 0x%lx, IN 4x 0x%lx..0x%lx, OUT 0x%lx/0x%lx, TNRW 0x%lx/0x%lx)\n",
				IMGSYS_CQ_IOVA, IMGSYS_IN0_IOVA, IMGSYS_IN3_IOVA,
				IMGSYS_OUT0_IOVA, IMGSYS_OUT1_IOVA,
				IMGSYS_TNRW0_IOVA, IMGSYS_TNRW1_IOVA);
			/* Allocate and map Pass-2 TRAW + TNCS + Pyramid + ME buffers */
			cam->traw_cq_cpu  = n1x_alloc_cq_buf(IMGSYS_TRAW_CQ_SIZE);
			cam->tncs_cpu     = vmalloc(IMGSYS_TNCS_SIZE);
			cam->pyr_f1_cpu   = vmalloc(IMGSYS_PYR_F1_SIZE);
			cam->pyr_f2_cpu   = vmalloc(IMGSYS_PYR_F2_SIZE);
			cam->pyr_f3_cpu   = vmalloc(IMGSYS_PYR_F3_SIZE);
			cam->me_l0_cpu[0] = vmalloc(IMGSYS_ME_L0_SIZE);
			cam->me_l0_cpu[1] = vmalloc(IMGSYS_ME_L0_SIZE);
			cam->me_l1_cpu[0] = vmalloc(IMGSYS_ME_L1_SIZE);
			cam->me_l1_cpu[1] = vmalloc(IMGSYS_ME_L1_SIZE);
			if (cam->traw_cq_cpu && cam->tncs_cpu &&
			    cam->pyr_f1_cpu && cam->pyr_f2_cpu && cam->pyr_f3_cpu &&
			    cam->me_l0_cpu[0] && cam->me_l0_cpu[1] &&
			    cam->me_l1_cpu[0] && cam->me_l1_cpu[1] &&
			    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_TRAW_CQ_IOVA,
						 cam->traw_cq_cpu, IMGSYS_TRAW_CQ_SIZE, p2_prot) == 0 &&
			    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_TNCS_IOVA,
						 cam->tncs_cpu, IMGSYS_TNCS_SIZE, p2_prot) == 0 &&
			    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_PYR_F1_IOVA,
						 cam->pyr_f1_cpu, IMGSYS_PYR_F1_SIZE, p2_prot) == 0 &&
			    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_PYR_F2_IOVA,
						 cam->pyr_f2_cpu, IMGSYS_PYR_F2_SIZE, p2_prot) == 0 &&
			    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_PYR_F3_IOVA,
						 cam->pyr_f3_cpu, IMGSYS_PYR_F3_SIZE, p2_prot) == 0 &&
			    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_ME_L0_0_IOVA,
						 cam->me_l0_cpu[0], IMGSYS_ME_L0_SIZE, p2_prot) == 0 &&
			    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_ME_L0_1_IOVA,
						 cam->me_l0_cpu[1], IMGSYS_ME_L0_SIZE, p2_prot) == 0 &&
			    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_ME_L1_0_IOVA,
						 cam->me_l1_cpu[0], IMGSYS_ME_L1_SIZE, p2_prot) == 0 &&
			    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_ME_L1_1_IOVA,
						 cam->me_l1_cpu[1], IMGSYS_ME_L1_SIZE, p2_prot) == 0) {
				memset(cam->tncs_cpu, 0, IMGSYS_TNCS_SIZE);
				cam->traw_mapped = true;
				pr_info(DRV_NAME ": mapped Pass-2 TRAW SMMU (CQ 0x%lx, TNCS 0x%lx, PYR 0x%lx..0x%lx, ME 0x%lx..0x%lx)\n",
					IMGSYS_TRAW_CQ_IOVA, IMGSYS_TNCS_IOVA,
					IMGSYS_PYR_F1_IOVA, IMGSYS_PYR_F3_IOVA,
					IMGSYS_ME_L0_0_IOVA, IMGSYS_ME_L1_1_IOVA);
				cam->me_cq_cpu   = n1x_alloc_cq_buf(IMGSYS_ME_CQ_SIZE);
				cam->me_work_cpu = vmalloc(IMGSYS_ME_WORK_SIZE);
				if (cam->me_cq_cpu && cam->me_work_cpu &&
				    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_ME_CQ_IOVA,
							 cam->me_cq_cpu, IMGSYS_ME_CQ_SIZE, p2_prot) == 0 &&
				    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_ME_WORK_IOVA,
							 cam->me_work_cpu, IMGSYS_ME_WORK_SIZE, p2_prot) == 0) {
					memset(cam->me_work_cpu, 0, IMGSYS_ME_WORK_SIZE);
					cam->me_mapped = true;
					pr_info(DRV_NAME ": mapped Pass-2 ME SMMU (CQ 0x%lx, WORK 0x%lx %uKB)\n",
						IMGSYS_ME_CQ_IOVA, IMGSYS_ME_WORK_IOVA,
						IMGSYS_ME_WORK_SIZE / 1024U);
					cam->mcnr_f1_out_cpu[0] = vmalloc(IMGSYS_F1_OUT_SIZE);
					cam->mcnr_f1_out_cpu[1] = vmalloc(IMGSYS_F1_OUT_SIZE);
					cam->mcnr_f2_out_cpu[0] = vmalloc(IMGSYS_F2_OUT_SIZE);
					cam->mcnr_f2_out_cpu[1] = vmalloc(IMGSYS_F2_OUT_SIZE);
					cam->mcnr_f3_out_cpu[0] = vmalloc(IMGSYS_F3_OUT_SIZE);
					cam->mcnr_f3_out_cpu[1] = vmalloc(IMGSYS_F3_OUT_SIZE);
					cam->mcnr_aux_cpu       = vmalloc(IMGSYS_MCNR_AUX_SIZE);
					if (cam->mcnr_f1_out_cpu[0] && cam->mcnr_f1_out_cpu[1] &&
					    cam->mcnr_f2_out_cpu[0] && cam->mcnr_f2_out_cpu[1] &&
					    cam->mcnr_f3_out_cpu[0] && cam->mcnr_f3_out_cpu[1] &&
					    cam->mcnr_aux_cpu &&
					    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_F1_OUT0_IOVA,
								 cam->mcnr_f1_out_cpu[0], IMGSYS_F1_OUT_SIZE, p2_prot) == 0 &&
					    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_F1_OUT1_IOVA,
								 cam->mcnr_f1_out_cpu[1], IMGSYS_F1_OUT_SIZE, p2_prot) == 0 &&
					    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_F2_OUT0_IOVA,
								 cam->mcnr_f2_out_cpu[0], IMGSYS_F2_OUT_SIZE, p2_prot) == 0 &&
					    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_F2_OUT1_IOVA,
								 cam->mcnr_f2_out_cpu[1], IMGSYS_F2_OUT_SIZE, p2_prot) == 0 &&
					    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_F3_OUT0_IOVA,
								 cam->mcnr_f3_out_cpu[0], IMGSYS_F3_OUT_SIZE, p2_prot) == 0 &&
					    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_F3_OUT1_IOVA,
								 cam->mcnr_f3_out_cpu[1], IMGSYS_F3_OUT_SIZE, p2_prot) == 0 &&
					    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_MCNR_AUX_IOVA,
								 cam->mcnr_aux_cpu, IMGSYS_MCNR_AUX_SIZE, p2_prot) == 0) {
						memset(cam->mcnr_aux_cpu, 0, IMGSYS_MCNR_AUX_SIZE);
						cam->mcnr_mapped = true;
						pr_info(DRV_NAME ": mapped Pass-2 4-scale MCNR SMMU (F1..F3 0x%lx..0x%lx, AUX 10MB per-scale TNRW)\n",
							IMGSYS_F1_OUT0_IOVA, IMGSYS_F3_OUT1_IOVA);
						cam->wpe_cq_cpu  = n1x_alloc_cq_buf(IMGSYS_WPE_CQ_SIZE);
						cam->wpe_out_cpu = vmalloc(IMGSYS_WPE_OUT_SIZE);
						if (cam->wpe_cq_cpu && cam->wpe_out_cpu &&
						    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_WPE_CQ_IOVA,
									 cam->wpe_cq_cpu, IMGSYS_WPE_CQ_SIZE, p2_prot) == 0 &&
						    n1x_map_vmalloc_iova(cam->imgsys_domain, IMGSYS_WPE_OUT_IOVA,
									 cam->wpe_out_cpu, IMGSYS_WPE_OUT_SIZE, p2_prot) == 0) {
							memset(cam->wpe_cq_cpu, 0, IMGSYS_WPE_CQ_SIZE);
							memset(cam->wpe_out_cpu, 0, IMGSYS_WPE_OUT_SIZE);
							cam->wpe_mapped = true;
							pr_info(DRV_NAME ": mapped Pass-2 WPE_TNR SMMU (CQ 0x%lx, OUT 0x%lx %luKB)\n",
								IMGSYS_WPE_CQ_IOVA, IMGSYS_WPE_OUT_IOVA,
								(unsigned long)(IMGSYS_WPE_OUT_SIZE / 1024U));
						} else {
							pr_warn(DRV_NAME ": Pass-2 WPE_TNR SMMU mapping failed\n");
						}
					} else {
						pr_warn(DRV_NAME ": Pass-2 MCNR MS SMMU mapping failed\n");
					}
				} else {
					pr_warn(DRV_NAME ": Pass-2 ME SMMU mapping failed\n");
				}
			} else {
				pr_warn(DRV_NAME ": Pass-2 TRAW SMMU mapping failed\n");
			}
		} else {
			pr_warn(DRV_NAME ": Pass-2 IMGSYS SMMU mapping failed\n");
		}
	}

	pr_info(DRV_NAME ": mapped 4x %zuKB Pass-1 ring buffers via SMMU v3 (%s, IOVA %pad..%pad%s%s%s%s)\n",
		sz / 1024, cam->dma_coherent ? "IO-coherent" : "non-coherent",
		&cam->raw_dma[0], &cam->raw_dma[3],
		cam->lsc_avail ? ", +96KB HW-LSC" : "",
		cam->ltms_avail ? ", +36KB HW-LTMS" : "",
		cam->aa_avail ? ", +512KB HW-AAO" : "",
		cam->flk_avail ? ", +128KB HW-FLKO" : "");
	return 0;

err_detach:
	iommu_detach_device(cam->isp_domain, cam->isp_dev);
	iommu_domain_free(cam->isp_domain);
	cam->isp_domain = NULL;
	return ret;
}

static void n1x_free_raw_bufs(struct n1x_cam_dev *cam)
{
	size_t sz = PAGE_ALIGN(MAX_DMA_BUF_SZ);

	if (cam->imgsys_domain && cam->wpe_mapped) {
		iommu_unmap(cam->imgsys_domain, IMGSYS_WPE_OUT_IOVA, IMGSYS_WPE_OUT_SIZE);
		iommu_unmap(cam->imgsys_domain, IMGSYS_WPE_CQ_IOVA, IMGSYS_WPE_CQ_SIZE);
		cam->wpe_mapped = false;
	}
	if (cam->wpe_out_cpu) { vfree(cam->wpe_out_cpu); cam->wpe_out_cpu = NULL; }
	if (cam->wpe_cq_cpu)  { n1x_free_cq_buf(cam->wpe_cq_cpu, IMGSYS_WPE_CQ_SIZE); cam->wpe_cq_cpu = NULL; }
	if (cam->imgsys_domain && cam->mcnr_mapped) {
		iommu_unmap(cam->imgsys_domain, IMGSYS_MCNR_AUX_IOVA, IMGSYS_MCNR_AUX_SIZE);
		iommu_unmap(cam->imgsys_domain, IMGSYS_F3_OUT1_IOVA, IMGSYS_F3_OUT_SIZE);
		iommu_unmap(cam->imgsys_domain, IMGSYS_F3_OUT0_IOVA, IMGSYS_F3_OUT_SIZE);
		iommu_unmap(cam->imgsys_domain, IMGSYS_F2_OUT1_IOVA, IMGSYS_F2_OUT_SIZE);
		iommu_unmap(cam->imgsys_domain, IMGSYS_F2_OUT0_IOVA, IMGSYS_F2_OUT_SIZE);
		iommu_unmap(cam->imgsys_domain, IMGSYS_F1_OUT1_IOVA, IMGSYS_F1_OUT_SIZE);
		iommu_unmap(cam->imgsys_domain, IMGSYS_F1_OUT0_IOVA, IMGSYS_F1_OUT_SIZE);
		cam->mcnr_mapped = false;
	}
	if (cam->mcnr_aux_cpu)       { vfree(cam->mcnr_aux_cpu);       cam->mcnr_aux_cpu = NULL; }
	if (cam->mcnr_f3_out_cpu[1]) { vfree(cam->mcnr_f3_out_cpu[1]); cam->mcnr_f3_out_cpu[1] = NULL; }
	if (cam->mcnr_f3_out_cpu[0]) { vfree(cam->mcnr_f3_out_cpu[0]); cam->mcnr_f3_out_cpu[0] = NULL; }
	if (cam->mcnr_f2_out_cpu[1]) { vfree(cam->mcnr_f2_out_cpu[1]); cam->mcnr_f2_out_cpu[1] = NULL; }
	if (cam->mcnr_f2_out_cpu[0]) { vfree(cam->mcnr_f2_out_cpu[0]); cam->mcnr_f2_out_cpu[0] = NULL; }
	if (cam->mcnr_f1_out_cpu[1]) { vfree(cam->mcnr_f1_out_cpu[1]); cam->mcnr_f1_out_cpu[1] = NULL; }
	if (cam->mcnr_f1_out_cpu[0]) { vfree(cam->mcnr_f1_out_cpu[0]); cam->mcnr_f1_out_cpu[0] = NULL; }

	if (cam->imgsys_domain && cam->me_mapped) {
		iommu_unmap(cam->imgsys_domain, IMGSYS_ME_WORK_IOVA, IMGSYS_ME_WORK_SIZE);
		iommu_unmap(cam->imgsys_domain, IMGSYS_ME_CQ_IOVA, IMGSYS_ME_CQ_SIZE);
		cam->me_mapped = false;
	}
	if (cam->me_work_cpu) { vfree(cam->me_work_cpu); cam->me_work_cpu = NULL; }
	if (cam->me_cq_cpu)   { n1x_free_cq_buf(cam->me_cq_cpu, IMGSYS_ME_CQ_SIZE); cam->me_cq_cpu = NULL; }

	if (cam->imgsys_domain && cam->traw_mapped) {
		iommu_unmap(cam->imgsys_domain, IMGSYS_ME_L1_1_IOVA, IMGSYS_ME_L1_SIZE);
		iommu_unmap(cam->imgsys_domain, IMGSYS_ME_L1_0_IOVA, IMGSYS_ME_L1_SIZE);
		iommu_unmap(cam->imgsys_domain, IMGSYS_ME_L0_1_IOVA, IMGSYS_ME_L0_SIZE);
		iommu_unmap(cam->imgsys_domain, IMGSYS_ME_L0_0_IOVA, IMGSYS_ME_L0_SIZE);
		iommu_unmap(cam->imgsys_domain, IMGSYS_PYR_F3_IOVA, IMGSYS_PYR_F3_SIZE);
		iommu_unmap(cam->imgsys_domain, IMGSYS_PYR_F2_IOVA, IMGSYS_PYR_F2_SIZE);
		iommu_unmap(cam->imgsys_domain, IMGSYS_PYR_F1_IOVA, IMGSYS_PYR_F1_SIZE);
		iommu_unmap(cam->imgsys_domain, IMGSYS_TNCS_IOVA, IMGSYS_TNCS_SIZE);
		iommu_unmap(cam->imgsys_domain, IMGSYS_TRAW_CQ_IOVA, IMGSYS_TRAW_CQ_SIZE);
		cam->traw_mapped = false;
	}
	if (cam->me_l1_cpu[1]) { vfree(cam->me_l1_cpu[1]); cam->me_l1_cpu[1] = NULL; }
	if (cam->me_l1_cpu[0]) { vfree(cam->me_l1_cpu[0]); cam->me_l1_cpu[0] = NULL; }
	if (cam->me_l0_cpu[1]) { vfree(cam->me_l0_cpu[1]); cam->me_l0_cpu[1] = NULL; }
	if (cam->me_l0_cpu[0]) { vfree(cam->me_l0_cpu[0]); cam->me_l0_cpu[0] = NULL; }
	if (cam->pyr_f3_cpu)   { vfree(cam->pyr_f3_cpu);   cam->pyr_f3_cpu = NULL; }
	if (cam->pyr_f2_cpu)   { vfree(cam->pyr_f2_cpu);   cam->pyr_f2_cpu = NULL; }
	if (cam->pyr_f1_cpu)   { vfree(cam->pyr_f1_cpu);   cam->pyr_f1_cpu = NULL; }
	if (cam->tncs_cpu)     { vfree(cam->tncs_cpu);     cam->tncs_cpu = NULL; }
	if (cam->traw_cq_cpu)  { n1x_free_cq_buf(cam->traw_cq_cpu, IMGSYS_TRAW_CQ_SIZE); cam->traw_cq_cpu = NULL; }

	if (cam->imgsys_domain && cam->imgsys_mapped) {
		iommu_unmap(cam->imgsys_domain, IMGSYS_TNRW1_IOVA, IMGSYS_TNRWI_SIZE);
		iommu_unmap(cam->imgsys_domain, IMGSYS_TNRW0_IOVA, IMGSYS_TNRWI_SIZE);
		iommu_unmap(cam->imgsys_domain, IMGSYS_OUT1_IOVA, IMGSYS_OUT_SIZE);
		iommu_unmap(cam->imgsys_domain, IMGSYS_OUT0_IOVA, IMGSYS_OUT_SIZE);
		iommu_unmap(cam->imgsys_domain, IMGSYS_IN3_IOVA, sz);
		iommu_unmap(cam->imgsys_domain, IMGSYS_IN2_IOVA, sz);
		iommu_unmap(cam->imgsys_domain, IMGSYS_IN1_IOVA, sz);
		iommu_unmap(cam->imgsys_domain, IMGSYS_IN0_IOVA, sz);
		iommu_unmap(cam->imgsys_domain, IMGSYS_CQ_IOVA, IMGSYS_CQ_SIZE);
		cam->imgsys_mapped = false;
	}
	if (cam->p2_tnrw_cpu[1]) { vfree(cam->p2_tnrw_cpu[1]); cam->p2_tnrw_cpu[1] = NULL; }
	if (cam->p2_tnrw_cpu[0]) { vfree(cam->p2_tnrw_cpu[0]); cam->p2_tnrw_cpu[0] = NULL; }
	if (cam->p2_out_cpu[1]) { vfree(cam->p2_out_cpu[1]); cam->p2_out_cpu[1] = NULL; }
	if (cam->p2_out_cpu[0]) { vfree(cam->p2_out_cpu[0]); cam->p2_out_cpu[0] = NULL; }
	if (cam->gce_cmd2_cpu) { vfree(cam->gce_cmd2_cpu); cam->gce_cmd2_cpu = NULL; }
	if (cam->dip_cq_cpu) { n1x_free_cq_buf(cam->dip_cq_cpu, IMGSYS_CQ_SIZE); cam->dip_cq_cpu = NULL; }

	if (cam->isp_domain) {
		if (cam->flk_avail) {
			iommu_unmap(cam->isp_domain, FLKO_IOVA_BASE, FLKO_BUF_SIZE);
			cam->flk_avail = false;
		}
		if (cam->aa_avail) {
			iommu_unmap(cam->isp_domain, AAO_IOVA_BASE, AAO_BUF_SIZE);
			cam->aa_avail = false;
		}
		if (cam->ltms_avail) {
			iommu_unmap(cam->isp_domain, LTMSBO_IOVA_BASE, LTMSBO_BUF_SIZE);
			iommu_unmap(cam->isp_domain, LTMSGO_IOVA_BASE, LTMSGO_BUF_SIZE);
			cam->ltms_avail = false;
		}
		if (cam->lsc_avail) {
			iommu_unmap(cam->isp_domain, LSC_IOVA_BASE, LSC_BUF_SIZE);
			cam->lsc_avail = false;
		}
		iommu_unmap(cam->isp_domain, RAW_IOVA_BASE3, sz);
		iommu_unmap(cam->isp_domain, RAW_IOVA_BASE2, sz);
		iommu_unmap(cam->isp_domain, RAW_IOVA_BASE1, sz);
		iommu_unmap(cam->isp_domain, RAW_IOVA_BASE0, sz);
		iommu_detach_device(cam->isp_domain, cam->isp_dev);
		iommu_domain_free(cam->isp_domain);
		cam->isp_domain = NULL;
	}
	if (cam->flko_cpu) { vfree(cam->flko_cpu); cam->flko_cpu = NULL; }
	if (cam->aao_cpu) { vfree(cam->aao_cpu); cam->aao_cpu = NULL; }
	if (cam->ltmsgo_cpu) { vfree(cam->ltmsgo_cpu); cam->ltmsgo_cpu = NULL; }
	if (cam->ltmsbo_cpu) { vfree(cam->ltmsbo_cpu); cam->ltmsbo_cpu = NULL; }
	if (cam->lsc_cpu) { vfree(cam->lsc_cpu); cam->lsc_cpu = NULL; }
	if (cam->raw16) { vfree(cam->raw16); cam->raw16 = NULL; }
	if (cam->raw_cpu[3]) { vfree(cam->raw_cpu[3]); cam->raw_cpu[3] = NULL; }
	if (cam->raw_cpu[2]) { vfree(cam->raw_cpu[2]); cam->raw_cpu[2] = NULL; }
	if (cam->raw_cpu[1]) { vfree(cam->raw_cpu[1]); cam->raw_cpu[1] = NULL; }
	if (cam->raw_cpu[0]) { vfree(cam->raw_cpu[0]); cam->raw_cpu[0] = NULL; }
}

/* ==================== Module Init / Exit ==================== */

static int __init n1x_cam_init(void)
{
	struct n1x_cam_dev *cam;
	static u64 rot_dmamask = DMA_BIT_MASK(32);
	int ret;

	build_gamma_lut();
	build_ltm_luts();

	cam = kzalloc(sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;
	g_cam = cam;

	mutex_init(&cam->lock);
	spin_lock_init(&cam->qlock);
	spin_lock_init(&cam->p1_lock);
	init_waitqueue_head(&cam->frame_wq);
	atomic_set(&cam->frame_done, 0);
	atomic_set(&cam->irq_spurious, 0);
	cam->raw_irq = -1;
	INIT_LIST_HEAD(&cam->buf_list);
	cam->ae_auto = true;
	cam->face_ae_en = true;
	cam->ev_bias_idx = 4; /* 0.0 EV */
	cam->backlight_comp = 1;
	cam->power_line_freq = V4L2_CID_POWER_LINE_FREQUENCY_AUTO;
	cam->ae_metering = V4L2_EXPOSURE_METERING_MATRIX;
	cam->manual_exp = 3332;
	cam->manual_gain = 0x300;
	cam->manual_dgain = 256;
	cam->cur_dgain = 256;
	cam->cur_dgain_q12 = 4096;
	cam->ae_dgain_q12 = 4096;
	cam->contrast = 50;
	cam->saturation = 50;
	cam->sharpness = 5;
	cam->lsc_strength = 50;
	cam->ltm_level = 0;
	cam->zoom_abs = 100;
	cam->lock_3a = 0;
	cam->awb_auto = true;
	cam->wb_temp_k = 6500;
	cam->red_balance = 920;
	cam->blue_balance = 836;
	cam->wb_r_q9 = 920;
	cam->wb_b_q9 = 836;
	cam->cur_t_cct = n1x_wb_to_cct_blend(cam->wb_r_q9, cam->wb_b_q9);
	cam->cur_lsc_ct = 2;
	cam->cur_lsc_ratio = 13;
	cam->ccm_pos_max = 781;
	cam->gamma_val = 100;
	cam->black_level = 0;
	cam->snr_level = 2;
	cam->tnr_level = 4;
	cam->cnr_en = true;
	cam->ccm_strength = 100;
	cam->bpc_en = true;
	cam->wpe_ctrl_en = true;
	cam->mcnr_ms_ctrl_en = true;
	cam->tnc_ctrl_en = true;
	cam->hw_ltm_en = true;
	cam->auto_lowlight_fps = true;
	cam->backlight_comp = 1;
	cam->fps = 30;
	n1x_rebuild_ae_unmap_lut(cam);
	{
		int s;

		for (s = 0; s < N1X_PP_SLICES; s++)
			INIT_WORK(&cam->pp_slices[s].work, n1x_pp_slice_work);
	}
	mutex_init(&cam->ov_i2c_lock);
	spin_lock_init(&cam->ov_i2c_spin);
	INIT_WORK(&cam->ov_i2c_work, ov_i2c_work_fn);
	n1x_fill_fmt(&cam->fmt, 1280, 720, hw_isp ? V4L2_PIX_FMT_NV12 : V4L2_PIX_FMT_YUYV);
	n1x_update_timing(cam);
	cam->cur_vts = cam->vts;

	cam->ccu_dev = bus_find_device_by_name(&platform_bus_type, NULL, "NVDA2808:00");
	cam->rot_dev = bus_find_device_by_name(&platform_bus_type, NULL, "NVDA8600:00");
	cam->isp_dev = bus_find_device_by_name(&platform_bus_type, NULL, "NVDA2801:00");
	cam->imgsys_dev = bus_find_device_by_name(&platform_bus_type, NULL, "NVDA2802:00");
	cam->isp3_dev   = bus_find_device_by_name(&platform_bus_type, NULL, "NVDA2803:00");
	cam->mae_dev    = bus_find_device_by_name(&platform_bus_type, NULL, "NVDA2830:00");
	cam->gce_dev = bus_find_device_by_name(&platform_bus_type, NULL, "NVDA2840:00");
	if (!cam->ccu_dev || !cam->rot_dev || !cam->isp_dev) {
		pr_err(DRV_NAME ": NVDA2808/NVDA8600/NVDA2801 not found\n");
		ret = -ENODEV;
		goto err_free;
	}
	init_completion(&cam->gce_done);
	atomic_set(&cam->gce_irq_cnt, 0);
	cam->rot_dev->dma_mask = &rot_dmamask;
	cam->rot_dev->coherent_dma_mask = DMA_BIT_MASK(32);
	dma_set_mask_and_coherent(cam->ccu_dev, DMA_BIT_MASK(32));

	cam->i2c_adap = n1x_get_ov08x40_adapter();
	if (cam->i2c_adap)
		pr_info(DRV_NAME ": OV08X40 bound to i2c-%d (%s)\n",
			cam->i2c_adap->nr, cam->i2c_adap->name);

	/* Map MMIO regions */
	cam->mbox       = ioremap(MBOX0_PHYS, 0x1000);
	cam->rot        = ioremap(ROT0_PHYS, 0x1000);
	cam->ccu        = ioremap(CCU0_PHYS, CCU0_SIZE);
	cam->dphy       = ioremap(DPHY_PHYS, 0x1000);
	cam->mac_top    = ioremap(MAC_TOP_PHYS, 0x1000);
	cam->mac_csi    = ioremap(MAC_CSIA_PHYS, 0x1000);
	cam->outmux0    = ioremap(OUTMUX0_PHYS, 0x1000);
	cam->outmux0_in = ioremap(OUTMUX0_IN_PHYS, 0x1000);
	cam->outmux6    = ioremap(OUTMUX6_PHYS, 0x1000);
	cam->outmux6_in = ioremap(OUTMUX6_IN_PHYS, 0x1000);
	cam->sv_cent    = ioremap(CAMSV0_CENT_P, 0x1000);
	cam->sv_dma     = ioremap(CAMSV0_DMA_P, 0x1000);
	cam->raw_a      = ioremap(RAW_A_PHYS, 0x8000);
	cam->raw_dma_io = ioremap(RAW_A_DMA_PHYS, 0x10000);
	cam->rms_a      = ioremap(RMS_A_PHYS, 0x8000);
	cam->yuv_a      = ioremap(YUV_A_PHYS, 0x8000);
	cam->yuv_dma    = ioremap(YUV_A_DMA_PHYS, 0x10000);
	cam->mbox1       = ioremap(MBOX1_PHYS, 0x1000);
	cam->gce0        = ioremap(GCE0_PHYS, GCE0_SIZE);
	cam->imgsys_main = ioremap(IMGSYS_MAIN_P, 0x4000);
	cam->dip_top     = ioremap(DIP_TOP_PHYS, 0x10000);
	cam->dip_nr1     = ioremap(DIP_NR1_PHYS, 0x20000);
	cam->dip_nr2     = ioremap(DIP_NR2_PHYS, 0x50000);
	cam->pqdip_a     = ioremap(PQDIP_A_PHYS, 0x50000);
	cam->img_vcore   = ioremap(IMG_VCORE_PHYS, 0x50000);
	cam->imgsys_cg   = ioremap(IMGSYS_CG_PHYS, 0x10000);
	if (!cam->mbox || !cam->rot || !cam->ccu || !cam->dphy || !cam->mac_top ||
	    !cam->mac_csi || !cam->outmux0 || !cam->outmux0_in || !cam->outmux6 ||
	    !cam->outmux6_in || !cam->sv_cent || !cam->sv_dma || !cam->raw_a ||
	    !cam->raw_dma_io || !cam->rms_a || !cam->yuv_a || !cam->yuv_dma) {
		ret = -ENOMEM;
		goto err_iounmap;
	}

	/* Allocate DMA32 buffers for CCU FW, CCU log, and SMMU-mapped ping-pong RAW10 frames */
	cam->fw_cpu = alloc_pages_exact(SZ_256K, GFP_KERNEL | GFP_DMA32);
	cam->log_cpu = dma_alloc_coherent(cam->ccu_dev, SZ_512K, &cam->log_dma, GFP_KERNEL);
	if (!cam->fw_cpu || !cam->log_cpu) {
		ret = -ENOMEM;
		goto err_bufs;
	}
	cam->fw_dma = virt_to_phys(cam->fw_cpu);
	cam->gce_cmd_cpu = alloc_pages_exact(GCE_CMD_SIZE, GFP_KERNEL | GFP_DMA32);
	if (cam->gce_cmd_cpu)
		cam->gce_cmd_pa = virt_to_phys(cam->gce_cmd_cpu);
	if (cam->imgsys_dev) {
		cam->imgsys_domain = iommu_paging_domain_alloc(cam->imgsys_dev);
		if (IS_ERR(cam->imgsys_domain)) {
			pr_warn(DRV_NAME ": imgsys iommu_paging_domain_alloc failed: %ld\n",
				PTR_ERR(cam->imgsys_domain));
			cam->imgsys_domain = NULL;
		} else if (iommu_attach_device(cam->imgsys_domain, cam->imgsys_dev) != 0) {
			pr_warn(DRV_NAME ": iommu_attach_device(NVDA2802:00) failed\n");
			iommu_domain_free(cam->imgsys_domain);
			cam->imgsys_domain = NULL;
		} else {
			/*
			 * DSDT ISP2 (_DEP: GCE0, ISP3, CCU0) pairs NVDA2802:00 (SID=0x81)
			 * with NVDA2803:00 (ISP3, SID=0x91 = 0x81|0x10) and NVDA2830:00
			 * (MAE0, SID=0x82) on arm-smmu-v3.3.auto. Attach them to the same
			 * Pass-2 paging domain so alternate AID/SID transactions never hit
			 * the kernel's default Passthrough identity domain.
			 */
			if (cam->isp3_dev &&
			    iommu_attach_device(cam->imgsys_domain, cam->isp3_dev) == 0)
				cam->isp3_attached = true;
			if (cam->mae_dev &&
			    iommu_attach_device(cam->imgsys_domain, cam->mae_dev) == 0)
				cam->mae_attached = true;
			pr_info(DRV_NAME ": NVDA2802:00 (Pass-2 IMGSYS) IOMMU domain attached (ISP3=%d MAE0=%d)\n",
				cam->isp3_attached, cam->mae_attached);
		}
	}
	if (cam->gce_dev) {
		struct iommu_fwspec *fwspec;
		struct device *gce_iommu_dev = cam->gce_dev;
		int girq, dret = 0;

		if (!device_iommu_mapped(cam->gce_dev))
			dret = acpi_dma_configure(cam->gce_dev, DEV_DMA_COHERENT);
		fwspec = dev_iommu_fwspec_get(cam->gce_dev);
		/*
		 * NVDA2840:00 (GCE0) lacks _CCA in DSDT so boot-time ACPI scan
		 * skipped iommu_probe_device even though IORT maps it to Sx85
		 * on arm-smmu-v3.3.auto. Register a child platform_device with
		 * the IORT-discovered fwnode+SID so arm-smmu-v3 probes Sx85.
		 */
		if (!device_iommu_mapped(cam->gce_dev) && fwspec && fwspec->num_ids > 0) {
			struct platform_device *pdev;
			u32 sid = fwspec->ids[0];

			pdev = platform_device_alloc("n1x_gce0_smmu", PLATFORM_DEVID_NONE);
			if (pdev) {
				if (iommu_fwspec_init(&pdev->dev, fwspec->iommu_fwnode) == 0 &&
				    iommu_fwspec_add_ids(&pdev->dev, &sid, 1) == 0 &&
				    platform_device_add(pdev) == 0) {
					cam->gce_smmu_pdev = pdev;
					gce_iommu_dev = &pdev->dev;
				} else {
					platform_device_put(pdev);
				}
			}
		}
		cam->gce_domain = iommu_paging_domain_alloc(gce_iommu_dev);
		if (IS_ERR(cam->gce_domain)) {
			pr_warn(DRV_NAME ": gce iommu_paging_domain_alloc failed: %ld\n",
				PTR_ERR(cam->gce_domain));
			cam->gce_domain = NULL;
		} else if (iommu_attach_device(cam->gce_domain, gce_iommu_dev) != 0) {
			pr_warn(DRV_NAME ": iommu_attach_device(GCE0) failed\n");
			iommu_domain_free(cam->gce_domain);
			cam->gce_domain = NULL;
		} else if (cam->gce_cmd_cpu &&
			   iommu_map(cam->gce_domain, GCE_CMD_IOVA, cam->gce_cmd_pa,
				     GCE_CMD_SIZE, IOMMU_READ | IOMMU_WRITE | IOMMU_CACHE, GFP_KERNEL) == 0) {
			pr_info(DRV_NAME ": NVDA2840:00 (GCE0) SMMU SID=0x%x attached (CMD IOVA 0x%lx -> PA 0x%llx)\n",
				fwspec ? fwspec->ids[0] : 0, GCE_CMD_IOVA, (u64)cam->gce_cmd_pa);
		} else {
			pr_warn(DRV_NAME ": gce iommu_map failed\n");
			iommu_detach_device(cam->gce_domain, gce_iommu_dev);
			iommu_domain_free(cam->gce_domain);
			cam->gce_domain = NULL;
		}

		girq = platform_get_irq_optional(to_platform_device(cam->gce_dev), 0);
		if (girq > 0 &&
		    request_irq(girq, n1x_gce_isr, IRQF_SHARED, DRV_NAME "_gce0", cam) == 0) {
			cam->gce_irq = girq;
			pr_info(DRV_NAME ": NVDA2840:00 (GCE0) IRQ %d registered\n", girq);
		}
	}
	ret = n1x_alloc_raw_bufs(cam);
	if (ret)
		goto err_bufs;

	/* Register V4L2 device (dev=NULL since NVDA2808:00 has no bound driver) */
	strscpy(cam->v4l2_dev.name, DRV_NAME, sizeof(cam->v4l2_dev.name));
	ret = v4l2_device_register(NULL, &cam->v4l2_dev);
	if (ret)
		goto err_bufs;

	v4l2_ctrl_handler_init(&cam->ctrl_hdl, 36);
	v4l2_ctrl_new_std_menu(&cam->ctrl_hdl, &n1x_ctrl_ops, V4L2_CID_EXPOSURE_AUTO,
			       V4L2_EXPOSURE_APERTURE_PRIORITY,
			       BIT(V4L2_EXPOSURE_SHUTTER_PRIORITY),
			       V4L2_EXPOSURE_AUTO);
	v4l2_ctrl_new_std(&cam->ctrl_hdl, &n1x_ctrl_ops,
			  V4L2_CID_EXPOSURE_AUTO_PRIORITY, 0, 1, 1, 1);
	v4l2_ctrl_new_int_menu(&cam->ctrl_hdl, &n1x_ctrl_ops,
			       V4L2_CID_AUTO_EXPOSURE_BIAS,
			       ARRAY_SIZE(n1x_ev_bias_qmenu) - 1, 4,
			       n1x_ev_bias_qmenu);
	v4l2_ctrl_new_std_menu(&cam->ctrl_hdl, &n1x_ctrl_ops, V4L2_CID_EXPOSURE_METERING,
			       V4L2_EXPOSURE_METERING_MATRIX, 0,
			       V4L2_EXPOSURE_METERING_MATRIX);
	cam->ctrl_exp = v4l2_ctrl_new_std(&cam->ctrl_hdl, &n1x_ctrl_ops,
					  V4L2_CID_EXPOSURE, 8, 12492, 1, 3332);
	cam->ctrl_gain = v4l2_ctrl_new_std(&cam->ctrl_hdl, &n1x_ctrl_ops,
					   V4L2_CID_GAIN, 0x0100, 0x0f80, 1, 0x0300);
	cam->ctrl_dgain = v4l2_ctrl_new_std(&cam->ctrl_hdl, &n1x_ctrl_ops,
					    V4L2_CID_DIGITAL_GAIN, 256, 2048, 1, 256);
	v4l2_ctrl_new_std(&cam->ctrl_hdl, &n1x_ctrl_ops, V4L2_CID_BRIGHTNESS, -64, 64, 1, 0);
	v4l2_ctrl_new_std(&cam->ctrl_hdl, &n1x_ctrl_ops, V4L2_CID_CONTRAST, 0, 100, 1, 50);
	v4l2_ctrl_new_std(&cam->ctrl_hdl, &n1x_ctrl_ops, V4L2_CID_SATURATION, 0, 100, 1, 50);
	v4l2_ctrl_new_std(&cam->ctrl_hdl, &n1x_ctrl_ops, V4L2_CID_SHARPNESS, 0, 10, 1, 5);
	v4l2_ctrl_new_std(&cam->ctrl_hdl, &n1x_ctrl_ops,
			  V4L2_CID_BACKLIGHT_COMPENSATION, 0, 2, 1, 1);
	v4l2_ctrl_new_std_menu(&cam->ctrl_hdl, &n1x_ctrl_ops,
			       V4L2_CID_POWER_LINE_FREQUENCY,
			       V4L2_CID_POWER_LINE_FREQUENCY_AUTO, 0,
			       V4L2_CID_POWER_LINE_FREQUENCY_AUTO);
	v4l2_ctrl_new_std(&cam->ctrl_hdl, &n1x_ctrl_ops, V4L2_CID_AUTO_WHITE_BALANCE, 0, 1, 1, 1);
	cam->ctrl_wb_temp = v4l2_ctrl_new_std(&cam->ctrl_hdl, &n1x_ctrl_ops,
					      V4L2_CID_WHITE_BALANCE_TEMPERATURE,
					      1900, 6500, 50, 6500);
	cam->ctrl_wb_r = v4l2_ctrl_new_std(&cam->ctrl_hdl, &n1x_ctrl_ops,
					   V4L2_CID_RED_BALANCE, 256, 2048, 1, 920);
	cam->ctrl_wb_b = v4l2_ctrl_new_std(&cam->ctrl_hdl, &n1x_ctrl_ops,
					   V4L2_CID_BLUE_BALANCE, 256, 2560, 1, 836);
	v4l2_ctrl_new_std(&cam->ctrl_hdl, &n1x_ctrl_ops, V4L2_CID_GAMMA, 50, 150, 1, 100);
	v4l2_ctrl_new_std(&cam->ctrl_hdl, &n1x_ctrl_ops,
			  V4L2_CID_ZOOM_ABSOLUTE, 100, 400, 1, 100);
	v4l2_ctrl_new_std(&cam->ctrl_hdl, &n1x_ctrl_ops, V4L2_CID_3A_LOCK, 0,
			  V4L2_LOCK_EXPOSURE | V4L2_LOCK_WHITE_BALANCE, 0, 0);
	v4l2_ctrl_new_std(&cam->ctrl_hdl, &n1x_ctrl_ops, V4L2_CID_HFLIP, 0, 1, 1, 0);
	v4l2_ctrl_new_std(&cam->ctrl_hdl, &n1x_ctrl_ops, V4L2_CID_VFLIP, 0, 1, 1, 0);
	v4l2_ctrl_new_std_menu_items(&cam->ctrl_hdl, &n1x_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(n1x_test_pattern_menu) - 1,
				     0, 0, n1x_test_pattern_menu);
	{
		int ci;

		for (ci = 0; ci < ARRAY_SIZE(n1x_custom_ctrls); ci++)
			v4l2_ctrl_new_custom(&cam->ctrl_hdl,
					     &n1x_custom_ctrls[ci], NULL);
	}
	if (cam->ctrl_hdl.error) {
		ret = cam->ctrl_hdl.error;
		goto err_ctrl;
	}
	cam->v4l2_dev.ctrl_handler = &cam->ctrl_hdl;

	/* Setup VB2 queue */
	cam->vb2_q.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	cam->vb2_q.io_modes = VB2_MMAP | VB2_USERPTR | VB2_DMABUF | VB2_READ;
	cam->vb2_q.drv_priv = cam;
	cam->vb2_q.buf_struct_size = sizeof(struct n1x_buf);
	cam->vb2_q.ops = &n1x_vb2_ops;
	cam->vb2_q.mem_ops = &vb2_vmalloc_memops;
	cam->vb2_q.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	cam->vb2_q.min_queued_buffers = 1;
	cam->vb2_q.lock = &cam->lock;
	ret = vb2_queue_init(&cam->vb2_q);
	if (ret)
		goto err_ctrl;

	/* Register video device (/dev/video0) */
	strscpy(cam->vdev.name, "Lenovo Yoga Pro 9 Camera", sizeof(cam->vdev.name));
	cam->vdev.v4l2_dev = &cam->v4l2_dev;
	cam->vdev.dev_parent = cam->ccu_dev;
	cam->vdev.fops = &n1x_fops;
	cam->vdev.ioctl_ops = &n1x_ioctl_ops;
	cam->vdev.release = video_device_release_empty;
	cam->vdev.queue = &cam->vb2_q;
	cam->vdev.lock = &cam->lock;
	cam->vdev.device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING | V4L2_CAP_READWRITE;
	video_set_drvdata(&cam->vdev, cam);

	ret = video_register_device(&cam->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_ctrl;

	if (ACPI_SUCCESS(acpi_get_handle(NULL, "\\_SB.WMIU", &cam->wmiu_handle))) {
		if (ACPI_FAILURE(acpi_install_notify_handler(cam->wmiu_handle,
							     ACPI_DEVICE_NOTIFY,
							     n1x_wmiu_notify, cam)))
			cam->wmiu_handle = NULL;
	}

	cam->pm_nb.notifier_call = n1x_pm_notify;
	if (register_pm_notifier(&cam->pm_nb) == 0)
		cam->pm_registered = true;

	pr_info(DRV_NAME ": registered /dev/%s (OV08X40 640x360..3840x2400 YUYV/NV12, 15-60fps%s%s%s)\n",
		video_device_node_name(&cam->vdev),
		platform_get_irq_optional(to_platform_device(cam->isp_dev), 0) > 0 ? ", HW-IRQ" : "",
		cam->lsc_avail ? ", HW-LSC" : "",
		cam->wmiu_handle ? ", privacy-switch" : "");
	return 0;

err_ctrl:
	v4l2_ctrl_handler_free(&cam->ctrl_hdl);
	v4l2_device_unregister(&cam->v4l2_dev);
err_bufs:
	n1x_free_raw_bufs(cam);
	if (cam->gce_irq > 0) free_irq(cam->gce_irq, cam);
	if (cam->gce_domain) {
		struct device *gdev = cam->gce_smmu_pdev ? &cam->gce_smmu_pdev->dev : cam->gce_dev;
		iommu_unmap(cam->gce_domain, GCE_CMD_IOVA, GCE_CMD_SIZE);
		iommu_detach_device(cam->gce_domain, gdev);
		iommu_domain_free(cam->gce_domain);
	}
	if (cam->gce_smmu_pdev)
		platform_device_unregister(cam->gce_smmu_pdev);
	if (cam->imgsys_domain) {
		if (cam->mae_attached && cam->mae_dev)
			iommu_detach_device(cam->imgsys_domain, cam->mae_dev);
		if (cam->isp3_attached && cam->isp3_dev)
			iommu_detach_device(cam->imgsys_domain, cam->isp3_dev);
		iommu_detach_device(cam->imgsys_domain, cam->imgsys_dev);
		iommu_domain_free(cam->imgsys_domain);
	}
	if (cam->gce_cmd_cpu) free_pages_exact(cam->gce_cmd_cpu, GCE_CMD_SIZE);
	if (cam->log_cpu) dma_free_coherent(cam->ccu_dev, SZ_512K, cam->log_cpu, cam->log_dma);
	if (cam->fw_cpu) free_pages_exact(cam->fw_cpu, SZ_256K);
err_iounmap:
	if (cam->imgsys_cg) iounmap(cam->imgsys_cg);
	if (cam->img_vcore) iounmap(cam->img_vcore);
	if (cam->pqdip_a) iounmap(cam->pqdip_a);
	if (cam->dip_nr2) iounmap(cam->dip_nr2);
	if (cam->dip_nr1) iounmap(cam->dip_nr1);
	if (cam->dip_top) iounmap(cam->dip_top);
	if (cam->imgsys_main) iounmap(cam->imgsys_main);
	if (cam->gce0) iounmap(cam->gce0);
	if (cam->mbox1) iounmap(cam->mbox1);
	if (cam->yuv_dma) iounmap(cam->yuv_dma);
	if (cam->yuv_a) iounmap(cam->yuv_a);
	if (cam->rms_a) iounmap(cam->rms_a);
	if (cam->raw_dma_io) iounmap(cam->raw_dma_io);
	if (cam->raw_a) iounmap(cam->raw_a);
	if (cam->sv_dma) iounmap(cam->sv_dma);
	if (cam->sv_cent) iounmap(cam->sv_cent);
	if (cam->outmux6_in) iounmap(cam->outmux6_in);
	if (cam->outmux6) iounmap(cam->outmux6);
	if (cam->outmux0_in) iounmap(cam->outmux0_in);
	if (cam->outmux0) iounmap(cam->outmux0);
	if (cam->mac_csi) iounmap(cam->mac_csi);
	if (cam->mac_top) iounmap(cam->mac_top);
	if (cam->dphy) iounmap(cam->dphy);
	if (cam->ccu) iounmap(cam->ccu);
	if (cam->rot) iounmap(cam->rot);
	if (cam->mbox) iounmap(cam->mbox);
	if (cam->i2c_adap)
		i2c_put_adapter(cam->i2c_adap);
	if (cam->gce_dev) put_device(cam->gce_dev);
	if (cam->mae_dev) put_device(cam->mae_dev);
	if (cam->isp3_dev) put_device(cam->isp3_dev);
	if (cam->imgsys_dev) put_device(cam->imgsys_dev);
	if (cam->isp_dev) put_device(cam->isp_dev);
	if (cam->rot_dev) put_device(cam->rot_dev);
	if (cam->ccu_dev) put_device(cam->ccu_dev);
err_free:
	kfree(cam);
	g_cam = NULL;
	return ret;
}

static void __exit n1x_cam_exit(void)
{
	struct n1x_cam_dev *cam = g_cam;
	if (!cam)
		return;

	if (cam->pm_registered)
		unregister_pm_notifier(&cam->pm_nb);

	if (cam->wmiu_handle)
		acpi_remove_notify_handler(cam->wmiu_handle, ACPI_DEVICE_NOTIFY, n1x_wmiu_notify);

	video_unregister_device(&cam->vdev);
	vb2_queue_release(&cam->vb2_q);
	cancel_work_sync(&cam->ov_i2c_work);
	v4l2_ctrl_handler_free(&cam->ctrl_hdl);
	v4l2_device_unregister(&cam->v4l2_dev);

	n1x_imgsys_power_off(cam);
	n1x_hw_isp_power_off(cam);
	n1x_hw_power_off(cam);

	if (cam->raw_irq > 0)
		free_irq(cam->raw_irq, cam);
	if (cam->gce_irq > 0)
		free_irq(cam->gce_irq, cam);

	n1x_free_raw_bufs(cam);
	if (cam->gce_domain) {
		struct device *gdev = cam->gce_smmu_pdev ? &cam->gce_smmu_pdev->dev : cam->gce_dev;
		iommu_unmap(cam->gce_domain, GCE_CMD_IOVA, GCE_CMD_SIZE);
		iommu_detach_device(cam->gce_domain, gdev);
		iommu_domain_free(cam->gce_domain);
	}
	if (cam->gce_smmu_pdev)
		platform_device_unregister(cam->gce_smmu_pdev);
	if (cam->imgsys_domain) {
		if (cam->mae_attached && cam->mae_dev)
			iommu_detach_device(cam->imgsys_domain, cam->mae_dev);
		if (cam->isp3_attached && cam->isp3_dev)
			iommu_detach_device(cam->imgsys_domain, cam->isp3_dev);
		iommu_detach_device(cam->imgsys_domain, cam->imgsys_dev);
		iommu_domain_free(cam->imgsys_domain);
	}
	if (cam->gce_cmd_cpu) free_pages_exact(cam->gce_cmd_cpu, GCE_CMD_SIZE);
	if (cam->log_cpu) dma_free_coherent(cam->ccu_dev, SZ_512K, cam->log_cpu, cam->log_dma);
	if (cam->fw_cpu) free_pages_exact(cam->fw_cpu, SZ_256K);

	if (cam->imgsys_cg) iounmap(cam->imgsys_cg);
	if (cam->img_vcore) iounmap(cam->img_vcore);
	if (cam->pqdip_a) iounmap(cam->pqdip_a);
	if (cam->dip_nr2) iounmap(cam->dip_nr2);
	if (cam->dip_nr1) iounmap(cam->dip_nr1);
	if (cam->dip_top) iounmap(cam->dip_top);
	if (cam->imgsys_main) iounmap(cam->imgsys_main);
	if (cam->gce0) iounmap(cam->gce0);
	if (cam->mbox1) iounmap(cam->mbox1);
	iounmap(cam->yuv_dma);
	iounmap(cam->yuv_a);
	iounmap(cam->rms_a);
	iounmap(cam->raw_dma_io);
	iounmap(cam->raw_a);
	iounmap(cam->sv_dma);
	iounmap(cam->sv_cent);
	iounmap(cam->outmux6_in);
	iounmap(cam->outmux6);
	iounmap(cam->outmux0_in);
	iounmap(cam->outmux0);
	iounmap(cam->mac_csi);
	iounmap(cam->mac_top);
	iounmap(cam->dphy);
	iounmap(cam->ccu);
	iounmap(cam->rot);
	iounmap(cam->mbox);

	if (cam->i2c_adap)
		i2c_put_adapter(cam->i2c_adap);
	if (cam->gce_dev)
		put_device(cam->gce_dev);
	if (cam->mae_dev)
		put_device(cam->mae_dev);
	if (cam->isp3_dev)
		put_device(cam->isp3_dev);
	if (cam->imgsys_dev)
		put_device(cam->imgsys_dev);
	if (cam->isp_dev)
		put_device(cam->isp_dev);
	put_device(cam->rot_dev);
	put_device(cam->ccu_dev);
	kfree(cam);
	g_cam = NULL;
	pr_info(DRV_NAME ": unloaded\n");
}

module_init(n1x_cam_init);
module_exit(n1x_cam_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Peter Favrholdt <linux@how.dk>");
MODULE_DESCRIPTION("Lenovo Yoga Pro 9 15N1X11 (N1X ISP8 + OV08X40) V4L2 Camera Driver");
