/* SPDX-License-Identifier: GPL-2.0 */
/*
 * NVIDIA N1X / MediaTek mt8991 ISP8 Camera Subsystem - Internal Header
 */
#ifndef _N1X_ISP_H_
#define _N1X_ISP_H_

#include <linux/types.h>
#include <linux/device.h>
#include <linux/iommu.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>
#include <media/media-device.h>
#include <media/videobuf2-v4l2.h>

#define N1X_ISP_DRV_NAME	"n1x-isp"
#define N1X_CCU_FIRMWARE	"nvidia/n1x/ccu.bin"

/* Hardware register blocks (from ACPI DSDT / platform resources) */
#define N1X_MBOX0_PHYS		0x31160000UL
#define N1X_ROT0_PHYS		0x18010000UL
#define N1X_CCU0_PHYS		0x3C080000UL
#define N1X_CCU0_SIZE		0x50000UL

#define N1X_RXANA_A_PHYS	0x12A10000UL
#define N1X_RXANA_B_PHYS	0x12A11000UL
#define N1X_DPHY_PHYS		0x12A12000UL
#define N1X_MAC_TOP_PHYS	0x12A14000UL
#define N1X_MAC_CSIA_PHYS	0x12A15000UL

#define N1X_OUTMUX0_PHYS	0x3A100000UL
#define N1X_OUTMUX0_IN_PHYS	0x3A108000UL
#define N1X_OUTMUX6_PHYS	0x3A160000UL
#define N1X_OUTMUX6_IN_PHYS	0x3A168000UL
#define N1X_CAMSV0_CENT_PHYS	0x3A500000UL
#define N1X_CAMSV0_DMA_PHYS	0x3A501000UL
#define N1X_RAW_A_PHYS		0x3A800000UL
#define N1X_RMS_A_PHYS		0x3A840000UL
#define N1X_YUV_A_PHYS		0x3A880000UL
#define N1X_YUV_A_DMA_PHYS	0x3A890000UL

/* CCU IPC feature IDs */
#define N1X_CCU_FEAT_CAMSYS	2
#define N1X_CCU_FEAT_SENINF	4

/* CCU IPC message IDs */
#define N1X_CCU_MSG_SET_AID_SID	0x04

struct n1x_isp_dev;

/* n1x-mbox.c: Power domain & clock control via Mbox0 */
int n1x_mbox_power_on(struct n1x_isp_dev *isp);
int n1x_mbox_power_off(struct n1x_isp_dev *isp);
int n1x_mbox_isp_power_on(struct n1x_isp_dev *isp);

/* n1x-ccu.c: ROT0 firmware load + CCU0 IPC */
int n1x_ccu_boot(struct n1x_isp_dev *isp);
int n1x_ccu_ipc_send(struct n1x_isp_dev *isp, u32 feat_id, u32 msg_id,
		     const void *data, u32 len);
int n1x_ccu_set_camsv0_smmu(struct n1x_isp_dev *isp);

/* n1x-seninf.c: MIPI CSI-2 D-PHY + CSIRX_MAC + SENINF_ASYNC0 + OUTMUX0 */
int n1x_seninf_start(struct n1x_isp_dev *isp, u32 width, u32 height);
void n1x_seninf_release_outmux(struct n1x_isp_dev *isp, u32 width, u32 height);
void n1x_seninf_stop(struct n1x_isp_dev *isp);

/* n1x-raw-isp.c: Full ISP8 Pass-1 hardware pipeline (RAW_A -> RMS_A -> YUV_A NV12) */
int n1x_raw_isp_start(struct n1x_isp_dev *isp, u32 width, u32 height,
		      dma_addr_t nv12_dma, bool bpc_en);
void n1x_raw_isp_stop(struct n1x_isp_dev *isp);
void n1x_raw_isp_set_dma_buf(struct n1x_isp_dev *isp, dma_addr_t nv12_dma,
			     u32 width, u32 height);
void n1x_raw_isp_update_obc(struct n1x_isp_dev *isp, u32 width, u32 exp_lines,
			    u32 again_q8);
void n1x_raw_isp_update_dgn(struct n1x_isp_dev *isp, u32 dgain_q8,
			    u32 wb_r_q9, u32 wb_b_q9, u32 ccm_pos_max,
			    u32 *ggm_extra_q8);
void n1x_raw_isp_update_dm(struct n1x_isp_dev *isp, u32 width, u32 height,
			   u32 again_q8, u32 dgain_q8, s32 sharpness);
void n1x_raw_isp_update_ccm(struct n1x_isp_dev *isp, u32 t_cct,
			    s32 ccm_strength, u32 *ccm_pos_max);
void n1x_raw_isp_write_ggm_lut(struct n1x_isp_dev *isp, s32 gamma_val,
			       u32 ggm_extra_q8);

struct n1x_isp_dev {
	struct device *dev;
	struct device *ccu_dev;
	struct device *rot_dev;

	/* Media Controller + V4L2 */
	struct media_device mdev;
	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct media_pad vid_pad;
	struct vb2_queue vb2_q;
	struct mutex lock;

	/* MMIO */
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
	void __iomem *rms_a;
	void __iomem *yuv_a;
	void __iomem *yuv_dma;
	bool isp_suba_powered;

	/* CCU firmware & log buffers */
	void *fw_cpu;
	dma_addr_t fw_dma;
	void *log_cpu;
	dma_addr_t log_dma;
	bool ccu_booted;

	/* RAW10 capture state */
	struct v4l2_pix_format fmt;
	spinlock_t qlock;
	struct list_head buf_list;
	struct task_struct *cap_thread;
	u32 sequence;
};

#endif /* _N1X_ISP_H_ */
