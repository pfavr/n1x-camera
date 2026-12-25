// SPDX-License-Identifier: GPL-2.0
/*
 * NVIDIA N1X / MediaTek mt8991 ISP8 Pass-1 Hardware ISP Pipeline
 *
 * Pipeline: OUTMUX6 -> RAW_A (TG_R1 -> SEP_R1 -> OBC_R1 -> BPC_R1 -> RCNC_R18 -> DGN_R1)
 *                   -> RMS_A (SEP_R2)
 *                   -> YUV_A (DM_R1 -> CCM_R1 -> GGM_R1 -> G2C_R1 -> C40_R1 -> PLNW_R2 -> PAK_R2/3 -> YUVO_R1 NV12)
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include "n1x-isp.h"

#define N1X_DGN_BASE_G		0x1500U
#define N1X_GGM_BASE_KNEE	24U

static const u8 n1x_srgb_lut_256[257] = {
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

void n1x_raw_isp_set_dma_buf(struct n1x_isp_dev *isp, dma_addr_t nv12_dma,
			     u32 width, u32 height)
{
	dma_addr_t uv_dma = nv12_dma + (dma_addr_t)width * height;

	writel(lower_32_bits(nv12_dma), isp->yuv_dma + 0x1000);
	writel(upper_32_bits(nv12_dma), isp->yuv_dma + 0x1004);
	writel(lower_32_bits(uv_dma), isp->yuv_dma + 0x10b0);
	writel(upper_32_bits(uv_dma), isp->yuv_dma + 0x10b4);
}

void n1x_raw_isp_update_obc(struct n1x_isp_dev *isp, u32 width, u32 exp_lines,
			    u32 again_q8)
{
	u32 ped_rg, ped_b;
	u32 off_b, off_rg, g_b, g_rg;

	if (!isp->raw_a || !isp->isp_suba_powered)
		return;

	(void)exp_lines;
	(void)again_q8;
	ped_rg = (width >= 3840U) ? 66U : 59U;
	ped_b  = ped_rg;

	off_b  = (0x10000000U - (ped_b  << 4)) & 0x0fffffffU;
	off_rg = (0x10000000U - (ped_rg << 4)) & 0x0fffffffU;
	g_b    = ((1023U * 512U) / (1023U - ped_b))  & 0xfffU;
	g_rg   = ((1023U * 512U) / (1023U - ped_rg)) & 0xfffU;

	writel(off_rg, isp->raw_a + 0x2024); /* OBC_OFFSET_R */
	writel(off_rg, isp->raw_a + 0x2028); /* OBC_OFFSET_GR */
	writel(off_rg, isp->raw_a + 0x202c); /* OBC_OFFSET_GB */
	writel(off_b,  isp->raw_a + 0x2030); /* OBC_OFFSET_B */
	writel((g_rg << 12) | g_rg, isp->raw_a + 0x2048);
	writel((g_b  << 12) | g_rg, isp->raw_a + 0x204c);
}

void n1x_raw_isp_update_dgn(struct n1x_isp_dev *isp, u32 dgain_q8,
			    u32 wb_r_q9, u32 wb_b_q9, u32 ccm_pos_max,
			    u32 *ggm_extra_q8)
{
	u32 dg = clamp_t(u32, dgain_q8 ? dgain_q8 : 256U, 256U, 2048U);
	u32 wb_r = clamp_t(u32, wb_r_q9 ? wb_r_q9 : 744U, 440U, 1500U);
	u32 wb_b = clamp_t(u32, wb_b_q9 ? wb_b_q9 : 1162U, 640U, 1760U);
	u32 ccm_pos = max_t(u32, ccm_pos_max, 512U);
	u32 dgn_limit = (0x7c00U * 512U) / ccm_pos;
	u32 want_g = (N1X_DGN_BASE_G * dg) >> 8;
	u32 want_r = (u32)(((u64)want_g * wb_r) >> 9);
	u32 want_b = (u32)(((u64)want_g * wb_b) >> 9);
	u32 want_max = max3(want_r, want_g, want_b);
	u32 dgn_b, dgn_g, dgn_r, extra_q8;

	if (!isp->raw_a || !isp->isp_suba_powered)
		return;

	if (want_max > dgn_limit && want_max > 0) {
		dgn_g = (u32)div_u64((u64)want_g * dgn_limit, want_max);
		dgn_r = (u32)div_u64((u64)want_r * dgn_limit, want_max);
		dgn_b = (u32)div_u64((u64)want_b * dgn_limit, want_max);
		extra_q8 = (u32)div_u64((u64)want_max * 256ULL +
					(dgn_limit >> 1), dgn_limit);
	} else {
		dgn_g = want_g;
		dgn_r = want_r;
		dgn_b = want_b;
		extra_q8 = 256U;
	}

	writel(dgn_b & 0x1fffffU, isp->raw_a + 0x3080); /* B */
	writel(dgn_g & 0x1fffffU, isp->raw_a + 0x3084); /* Gb */
	writel(dgn_g & 0x1fffffU, isp->raw_a + 0x3088); /* Gr */
	writel(dgn_r & 0x1fffffU, isp->raw_a + 0x308c); /* R */

	if (ggm_extra_q8)
		*ggm_extra_q8 = extra_q8;
}

void n1x_raw_isp_update_dm(struct n1x_isp_dev *isp, u32 width, u32 height,
			   u32 again_q8, u32 dgain_q8, s32 sharpness)
{
	struct n1x_dm_iso_cfg {
		u8 l0_ofst, l1_ofst, l2_ofst;
		u16 lm_y1, lm_y2, lm_y3, lm_y4, lm_y5;
		u8 sl_y1, sl_y2;
		u8 n0_str, n1_str, n2_str, n_ofst;
		u8 ha_str, h1_gn, h2_gn, h3_gn;
		u8 hf_lwb, hf_upb, hsll;
		u8 src_bld;
	};
	static const struct n1x_dm_iso_cfg dm_tbl[5] = {
		{  10,  8,  4, 193, 138,  87,  67,  67, 173, 143,  0, 0, 0,  0, 18, 22, 13, 6,  18,  56, 5,   0 },
		{  20, 13, 13, 205, 135,  82,  71,  73, 184, 163,  3, 2, 0,  0, 15, 18, 12, 6,  24,  68, 6,   0 },
		{  38, 13, 13, 293, 186, 117, 108, 113, 194, 168,  5, 4, 2, 12, 13, 14, 10, 5,  34,  84, 7,  64 },
		{  80, 45, 24, 370, 230, 162, 143, 141, 200, 181, 10, 6, 3, 30, 11, 11,  8, 5,  46, 104, 8, 128 },
		{ 103, 56, 30, 262, 201, 134, 142, 122, 200, 183, 14, 8, 4, 43, 10,  9,  7, 5,  56, 118, 8, 160 },
	};
	u32 tot_q8 = (max_t(u32, again_q8, 0x0100U) *
		      max_t(u32, dgain_q8, 256U)) >> 8;
	u32 eff_iso = ((tot_q8 * 100U) >> 8) * ((width >= 3840U) ? 2U : 1U);
	u32 tier = (eff_iso < 250U) ? 0U :
		   ((eff_iso < 900U) ? 1U :
		    ((eff_iso < 2000U) ? 2U :
		     ((eff_iso < 4200U) ? 3U : 4U)));
	const struct n1x_dm_iso_cfg *c = &dm_tbl[tier];
	u32 sh = (u32)clamp_t(s32, sharpness, 0, 6);
	u32 ha = min_t(u32, ((u32)c->ha_str * sh + 1U) >> 1, 31U);
	u32 h1 = min_t(u32, ((u32)c->h1_gn  * sh + 1U) >> 1, 31U);
	u32 h2 = min_t(u32, ((u32)c->h2_gn  * sh + 1U) >> 1, 31U);
	u32 h3 = min_t(u32, ((u32)c->h3_gn  * sh + 1U) >> 1, 31U);
	u32 ee_gn = sh ? min_t(u32, 8U + sh * 4U, 31U) : 0U;
	u32 hi_rat = sh ? 8U : 0U;

	if (!isp->yuv_a || !isp->isp_suba_powered)
		return;

	writel(0x200cc006U, isp->yuv_a + 0x1000);
	writel((10U << 25) | (3U << 20) | ((u32)c->l0_ofst << 12) | (6U << 8) | 63U,
	       isp->yuv_a + 0x1004);
	writel(((u32)c->l1_ofst << 24) | (6U << 20) | ((u32)c->l2_ofst << 12) | (6U << 8),
	       isp->yuv_a + 0x1008);
	writel((511U << 18) | ((u32)c->lm_y1 << 9) | (u32)c->lm_y2,
	       isp->yuv_a + 0x100c);
	writel(((u32)c->lm_y3 << 18) | ((u32)c->lm_y4 << 9) | (u32)c->lm_y5,
	       isp->yuv_a + 0x1010);
	writel(((u32)c->sl_y1 << 14) | ((u32)c->sl_y2 << 6) | (16U << 1),
	       isp->yuv_a + 0x1014);
	writel(0x08421000U, isp->yuv_a + 0x1018);
	writel((16U << 27) | (32U << 19) | (5U << 15) |
	       ((u32)c->n0_str << 10) | ((u32)c->n1_str << 5) | (u32)c->n2_str,
	       isp->yuv_a + 0x101c);
	writel(((u32)c->n_ofst << 24) | ((u32)c->n_ofst << 16) |
	       ((u32)c->n_ofst << 8) | 0x97U,
	       isp->yuv_a + 0x1020);
	writel((ha << 27) | (h1 << 22) | (h2 << 17) | (h3 << 12) | (hi_rat << 8),
	       isp->yuv_a + 0x1024);
	writel(((u32)c->hf_lwb << 24) | ((u32)c->hf_upb << 16) |
	       ((u32)c->hf_lwb << 8)  | (u32)c->hf_upb,
	       isp->yuv_a + 0x1028);
	writel(((u32)c->hf_lwb << 16) | ((u32)c->hf_upb << 8) | (8U << 4) | (u32)c->hsll,
	       isp->yuv_a + 0x102c);
	writel(0x00eb1717U, isp->yuv_a + 0x1030);
	writel(0x00004bffU, isp->yuv_a + 0x1034);
	writel(0x0000000fU, isp->yuv_a + 0x1038);
	writel(0x00000410U, isp->yuv_a + 0x103c);
	writel(0x00000000U, isp->yuv_a + 0x1040);
	writel(0x10100c08U, isp->yuv_a + 0x1044);
	writel((1U << 30) | ((u32)c->src_bld << 22) | 0x0004080cU,
	       isp->yuv_a + 0x1048);
	writel(0x00000053U, isp->yuv_a + 0x104c);
	writel(0x00000000U, isp->yuv_a + 0x1050);
	writel((ee_gn << 5) | ee_gn, isp->yuv_a + 0x1054);
	writel(0x00000000U, isp->yuv_a + 0x1058);
	writel(0x00000000U, isp->yuv_a + 0x105c);
	writel(0x00007894U, isp->yuv_a + 0x1060);
	writel(0x00000000U, isp->yuv_a + 0x1064);
	writel((height << 16) | width, isp->yuv_a + 0x10a0);
	writel((height << 16) | width, isp->yuv_a + 0x10a4);
	writel(0x00000000U, isp->yuv_a + 0x10a8);
	writel((width - 1U) << 16, isp->yuv_a + 0x10ac);
	writel((height - 1U) << 16, isp->yuv_a + 0x10b0);
}

void n1x_raw_isp_update_ccm(struct n1x_isp_dev *isp, u32 t_cct,
			    s32 ccm_strength, u32 *ccm_pos_max)
{
	static const s32 ccm_ov08x40_5ct[5][3][3] = {
		{
			{  513,  151, -152 },
			{ -180,  761,  -69 },
			{ -152, -468, 1132 },
		},
		{
			{  513,   54,  -55 },
			{ -173,  746,  -61 },
			{ -111, -340,  963 },
		},
		{
			{  576,   10,  -74 },
			{ -139,  710,  -59 },
			{  -59, -135,  706 },
		},
		{
			{  781, -242,  -27 },
			{ -151,  684,  -21 },
			{  -36, -164,  712 },
		},
		{
			{  691, -114,  -65 },
			{  -78,  731, -141 },
			{   -8, -185,  705 },
		},
	};
	s32 m[3][3];
	s32 s = clamp_t(s32, ccm_strength, 0, 100);
	s32 t = clamp_t(s32, (s32)t_cct, 0, 400);
	s32 seg = min_t(s32, t / 100, 3);
	s32 frac = t - seg * 100;
	s32 max_pos = 512;
	int row, col;

	if (!isp->yuv_a || !isp->isp_suba_powered)
		return;

	for (row = 0; row < 3; row++) {
		s32 row_sum = 0;
		s32 pos_sum = 0;

		for (col = 0; col < 3; col++) {
			s32 c0 = ccm_ov08x40_5ct[seg][row][col];
			s32 c1 = ccm_ov08x40_5ct[seg + 1][row][col];
			s32 ref = c0 + ((c1 - c0) * frac) / 100;
			s32 ident = (row == col) ? 512 : 0;
			s32 val = ident + ((ref - ident) * s) / 100;

			m[row][col] = clamp_t(s32, val, -2048, 2047);
			row_sum += m[row][col];
		}
		m[row][row] += (512 - row_sum);
		for (col = 0; col < 3; col++) {
			if (m[row][col] > 0)
				pos_sum += m[row][col];
		}
		if (pos_sum > max_pos)
			max_pos = pos_sum;
	}
	if (ccm_pos_max)
		*ccm_pos_max = (u32)max_pos;

	/* 13-bit signed 2's complement Q9 entries (0x200 = +1.0) */
	writel((u32)(m[0][0] & 0x1fff) | ((u32)(m[0][1] & 0x1fff) << 16),
	       isp->yuv_a + 0x1140);
	writel((u32)(m[0][2] & 0x1fff), isp->yuv_a + 0x1144);
	writel((u32)(m[1][0] & 0x1fff) | ((u32)(m[1][1] & 0x1fff) << 16),
	       isp->yuv_a + 0x1148);
	writel((u32)(m[1][2] & 0x1fff), isp->yuv_a + 0x114c);
	writel((u32)(m[2][0] & 0x1fff) | ((u32)(m[2][1] & 0x1fff) << 16),
	       isp->yuv_a + 0x1150);
	writel((u32)(m[2][2] & 0x1fff), isp->yuv_a + 0x1154);
}

void n1x_raw_isp_write_ggm_lut(struct n1x_isp_dev *isp, s32 gamma_val,
			       u32 ggm_extra_q8)
{
	u32 extra_q8 = max_t(u32, ggm_extra_q8, 256U);
	u32 gi_knee = clamp_t(u32,
			      (N1X_GGM_BASE_KNEE * 256U + (extra_q8 >> 1)) /
			      extra_q8,
			      4U, 64U);
	s32 gv = clamp_t(s32, gamma_val, 50, 150);
	u32 prev = 0;
	u32 gi;

	if (!isp->yuv_a || !isp->isp_suba_powered)
		return;

	for (gi = 0; gi < 256U; gi++) {
		u32 v;

		if (gi >= gi_knee) {
			v = 254U;
		} else {
			u32 idx_q4 = (gi * 4096U + (gi_knee >> 1)) / gi_knee;
			u32 idx = min_t(u32, idx_q4 >> 4, 255U);
			u32 frac = (idx_q4 >= 4096U) ? 16U : (idx_q4 & 15U);
			s32 base = ((s32)n1x_srgb_lut_256[idx] * (16 - (s32)frac) +
				    (s32)n1x_srgb_lut_256[idx + 1U] * (s32)frac + 8) >> 4;

			if (gv != 100) {
				s32 bend = ((gv - 100) * base * (254 - base)) /
					   (50 * 127);

				base = clamp_t(s32, base + bend, 0, 254);
			}
			v = (u32)base;
		}
		if (v < prev)
			v = prev;
		if (v > 254U)
			v = 254U;
		writel(v, isp->yuv_a + 0x11c0 + gi * 4U);
		prev = v;
	}
}

int n1x_raw_isp_start(struct n1x_isp_dev *isp, u32 width, u32 height,
		      dma_addr_t nv12_dma, bool bpc_en)
{
	u32 omux6 = 6;
	u32 aid_sid[2] = { 0x00000001U, 0x00000000U }; /* BIT(0) = RAW_A SID */
	u32 ccm_pos_max = 624U;
	u32 ggm_extra_q8 = 256U;
	u32 off;
	int ret;

	ret = n1x_mbox_isp_power_on(isp);
	if (ret)
		return ret;

	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0x83, &omux6, sizeof(omux6));
	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_CAMSYS, N1X_CCU_MSG_SET_AID_SID,
			 aid_sid, sizeof(aid_sid));

	/* Route ASYNC0 -> OUTMUX6 (RAW_A) */
	writel(0x00000001U, isp->outmux6 + 0x34);
	udelay(10);
	writel(0x00000000U, isp->outmux6 + 0x34);
	writel(0x00000000U, isp->outmux6 + 0x00);
	writel(0x00000002U, isp->outmux6 + 0x04);
	writel(0x00000000U, isp->outmux6 + 0x08);
	writel(0x00000000U, isp->outmux6_in + 0x08);
	writel(0x001f0000U, isp->outmux6 + 0x0c);
	writel(0x001f0000U, isp->outmux6_in + 0x0c);
	writel(0x00000000U, isp->outmux6 + 0x10);
	writel(0x00000000U, isp->outmux6_in + 0x10);
	writel(0x002b0001U, isp->outmux6 + 0x80);
	writel((((height + 2) - 1) << 16) | (width - 1), isp->outmux6 + 0x84);
	writel(0x00000001U, isp->outmux6 + 0x00);
	writel(readl(isp->outmux6 + 0x20) | BIT(28), isp->outmux6 + 0x20);
	writel(0x00000000U, isp->outmux6 + 0x1c);
	writel(0x00000000U, isp->outmux6 + 0x2c);
	wmb(); /* Ensure OUTMUX6 disable completes before re-arming */
	udelay(5);
	writel(0x00000001U, isp->outmux6 + 0x1c);
	writel(0x00000001U, isp->outmux6 + 0x2c);
	wmb(); /* Commit OUTMUX6 double-buffered config */
	msleep(30);

	/* Soft-reset RAW_A */
	writel(0x00000001U, isp->raw_a + 0x0430);
	udelay(10);
	writel(0x00000000U, isp->raw_a + 0x0430);
	udelay(10);

	/* RAW_A: TG_R1 -> SEP_R1 -> OBC_R1 -> [BPC_R1] -> RCNC_R18 -> DGN_R1 */
	writel(0x0000000bU, isp->raw_a + 0x0000);
	writel((bpc_en ? 0x00008000U : 0x00000000U) | 0x00000001U,
	       isp->raw_a + 0x0004);
	writel(0x00000002U, isp->raw_a + 0x0008);
	for (off = 0x0040; off <= 0x006c; off += 4) {
		writel(0x00000000U, isp->raw_a + off);
		writel(0x00000000U, isp->rms_a + off);
		writel(0x00000000U, isp->yuv_a + off);
	}
	writel(0x00000001U, isp->raw_a + 0x0090); /* RAW10, PIX_ID=0 (BGGR) */
	writel(0x0000003fU, isp->raw_a + 0x0094);
	writel(0x00000000U, isp->raw_a + 0x0128); /* WFBC_EN = 0 */
	writel(0x00000001U, isp->raw_a + 0x0440); /* RAW_A -> RMS_A -> YUV_A */
	writel(0x000014c4U, isp->raw_a + 0x1300); /* SEP_R1 */
	writel((width - 1) << 16, isp->raw_a + 0x1304);
	writel(height, isp->raw_a + 0x1308);
	writel(0x00007070U, isp->raw_a + 0x1400); /* RCNC_R18 */
	writel(0x0001100aU, isp->raw_a + 0x1414); /* 10-bit -> 16-bit */

	n1x_raw_isp_update_obc(isp, width, 3332U, 0x0200U);

	/* BPC_R1: Bad Pixel Correction */
	writel(bpc_en ? 0x80000000U : 0x00000000U, isp->raw_a + 0x2680);
	writel(0x0000001fU, isp->raw_a + 0x27a0);
	writel(((height - 1) << 16) | (width - 1), isp->raw_a + 0x27a8);
	writel(0x00000000U, isp->raw_a + 0x27ac);
	writel(0x00000000U, isp->raw_a + 0x27b0);
	writel(0x00000000U, isp->raw_a + 0x27b4);

	/* RMS_A: SEP_R2 1-pix pass-through */
	writel(0x00000010U, isp->rms_a + 0x0000);
	writel(0x000002c0U, isp->rms_a + 0x1140);
	writel((width - 1) << 16, isp->rms_a + 0x1144);
	writel(0x02120000U | height, isp->rms_a + 0x1148);

	/* YUV_A: DM_R1 -> CCM_R1 -> GGM_R1 -> G2C_R1 -> C40_R1 -> PLNW_R2 -> PAK_R2/3 */
	writel(0x0000007dU, isp->yuv_a + 0x0000);
	writel(0x00018000U, isp->yuv_a + 0x0010);
	writel(0x00000003U, isp->yuv_a + 0x0028);
	writel(0x00000001U, isp->yuv_a + 0x0090);
	writel(0x00000001U, isp->yuv_a + 0x0098); /* NV12 2-plane 8-bit */
	writel(0x00000000U, isp->yuv_a + 0x0128);

	/* DM_R1: Hardware demosaic + 3-band Spatial NR + 3-band 2D Edge Sharpening */
	for (off = 0x1068; off <= 0x109c; off += 4)
		writel(0x00000000U, isp->yuv_a + off);
	n1x_raw_isp_update_dm(isp, width, height, 0x0300U, 256U, 2);

	/* CCM_R1 + DGN_R1 + GGM_R1 + G2C_R1 (BT.601 full-range) */
	n1x_raw_isp_update_ccm(isp, 200U, 100, &ccm_pos_max);
	writel(0x00000009U, isp->yuv_a + 0x1158);
	n1x_raw_isp_update_dgn(isp, 256U, 744U, 1162U, ccm_pos_max,
			       &ggm_extra_q8);
	writel(0x000f07feU, isp->yuv_a + 0x15c0);
	n1x_raw_isp_write_ggm_lut(isp, 100, ggm_extra_q8);
	writel(0x012d0099U, isp->yuv_a + 0x1600);
	writel(0x0000003aU, isp->yuv_a + 0x1604);
	writel(0x075607aaU, isp->yuv_a + 0x1608);
	writel(0x00000100U, isp->yuv_a + 0x160c);
	writel(0x072a0100U, isp->yuv_a + 0x1610);
	writel(0x000007d6U, isp->yuv_a + 0x1614);

	/* C40_R1 + PLNW_R2 + PAK_R2/R3 (10-bit -> 8-bit) */
	writel(0x0000000fU, isp->yuv_a + 0x1644);
	writel((width - 1) << 16, isp->yuv_a + 0x1648);
	writel((height - 1) << 16, isp->yuv_a + 0x164c);
	writel((width << 16) | height, isp->yuv_a + 0x1680);
	writel((width - 1) << 16, isp->yuv_a + 0x1688);
	writel((height - 1) << 16, isp->yuv_a + 0x168c);

	writel(0x000a0000U, isp->yuv_a + 0x55c0);
	writel(0x00000001U, isp->yuv_a + 0x55c4);
	writel((width - 1) << 16, isp->yuv_a + 0x55c8);
	writel((height - 1) << 16, isp->yuv_a + 0x55cc);

	writel(0x000a0000U, isp->yuv_a + 0x5600);
	writel(0x00000001U, isp->yuv_a + 0x5604);
	writel((width - 1) << 16, isp->yuv_a + 0x5608);
	writel((height / 2 - 1) << 16, isp->yuv_a + 0x560c);

	/* YUVO_R1 / YUVBO_R1 DMA */
	n1x_raw_isp_set_dma_buf(isp, nv12_dma, width, height);
	writel(width - 1, isp->yuv_dma + 0x1010);
	writel(height - 1, isp->yuv_dma + 0x1014);
	writel(width, isp->yuv_dma + 0x1018);
	writel(0x00000001U, isp->yuv_dma + 0x1034);
	writel(width - 1, isp->yuv_dma + 0x10c0);
	writel(height / 2 - 1, isp->yuv_dma + 0x10c4);
	writel(width, isp->yuv_dma + 0x10c8);
	writel(0x00000001U, isp->yuv_dma + 0x10e4);

	/*
	 * Enable end-of-frame RAW_A TG_EXPDON interrupt (BIT(5) @ 0x0910) plus
	 * YUV_A WDMA completion status (YUVO_R1_DONE | YUVBO_R1_DONE = 0x03 @ 0x0900).
	 */
	(void)readl(isp->raw_a + 0x0914);
	(void)readl(isp->yuv_a + 0x0904);
	writel(0x00000003U, isp->yuv_a + 0x0900);
	writel(0x00000000U, isp->raw_a + 0x0900);
	writel(BIT(5),      isp->raw_a + 0x0910);
	writel(0x00000000U, isp->raw_a + 0x0920);
	writel(0x00000000U, isp->raw_a + 0x0930);
	writel(width << 16, isp->raw_a + 0x1208);
	writel(((height + 1) << 16) | 1U, isp->raw_a + 0x120c);
	writel(0x0000c031U, isp->raw_a + 0x1200);
	writel(0x00000001U, isp->raw_a + 0x1204);
	wmb(); /* Commit TG_R1 enable before waiting for frames */

	return 0;
}

void n1x_raw_isp_stop(struct n1x_isp_dev *isp)
{
	if (isp->raw_a) {
		writel(0x0U, isp->raw_a + 0x0910);
		writel(0x0U, isp->raw_a + 0x1204);
		writel(0x0U, isp->raw_a + 0x1200);
		(void)readl(isp->raw_a + 0x0914);
		wmb(); /* Flush TG_R1 stop before disabling OUTMUX6 */
	}
	if (isp->outmux6) {
		writel(0x0U, isp->outmux6 + 0x00);
		wmb(); /* Flush OUTMUX6 disable */
	}
}
