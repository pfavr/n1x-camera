// SPDX-License-Identifier: GPL-2.0
/*
 * NVIDIA N1X / MediaTek mt8991 ISP8 SENINF & MIPI CSI-2 D-PHY Receiver
 */

#include <linux/arm-smccc.h>
#include <linux/delay.h>
#include <linux/io.h>
#include "n1x-isp.h"

int n1x_seninf_start(struct n1x_isp_dev *isp, u32 width, u32 height)
{
	static const u32 iomem[11] = {
		1, 14, 6, 0x3A300000U, 0x3A301000U, 0x3A302000U,
		0x3A302200U, 0x3A302400U, 0x3A302600U, 0x3A302800U, 0x3A302A00U,
	};
	static const u32 async_en[4] = { 0, 1, 0, 1 };
	static const u32 pa0[4] = { 0, 0, 0, 0 }, pa1[4] = { 0, 0, 0, 1 };
	static const u32 pa2[4] = { 0, 0, 1, 1 }, pa3[4] = { 0, 0, 2, 1 };
	static const u32 pb0[4] = { 0, 1, 0, 0 }, pb1[4] = { 0, 1, 0, 1 };
	static const u32 pb2[4] = { 0, 1, 1, 1 }, pb3[4] = { 0, 1, 2, 1 };
	static const u32 a2_a[3] = { 0, 0, 0x10 }, a2_b[3] = { 0, 1, 0x10 };
	static const u32 a1_a[2] = { 0, 0 }, a1_b[2] = { 0, 1 };
	static const u32 a3_a[4] = { 0, 1, 0, 1 }, a3_b[4] = { 0, 1, 1, 1 };
	static const u32 rxana_init[][3] = {
		{ 0x12A10004U, 0xffffffffU, 0x00420444U },
		{ 0x12A11004U, 0xffffffffU, 0x00420044U },
		{ 0x12A10008U, 0xffffffffU, 0x44001010U },
		{ 0x12A11008U, 0xffffffffU, 0x44001010U },
		{ 0x12A1000cU, 0xffffffffU, 0x09001010U },
		{ 0x12A1100cU, 0xffffffffU, 0x09001010U },
		{ 0x12A10010U, 0xffffffffU, 0x00001010U },
		{ 0x12A11010U, 0xffffffffU, 0x00001010U },
		{ 0x12A10014U, 0xffffffffU, 0x00000049U },
		{ 0x12A11014U, 0xffffffffU, 0x40000049U },
		{ 0x12A10034U, 0x0000000cU, 0x00000008U },
		{ 0x12A10020U, 0xffffffffU, 0x203f0100U },
		{ 0x12A11020U, 0xffffffffU, 0x203f0100U },
		{ 0x12A10100U, 0x00202020U, 0x00202020U }, /* 16-bit deserializer alignment */
		{ 0x12A11100U, 0x00202020U, 0x00202020U },
	};
	static const u32 rf4_a[3] = { 0x12A100f4U, 0xffffffffU, 0x00000200U };
	static const u32 rf4_b[3] = { 0x12A110f4U, 0xffffffffU, 0x00000200U };
	u32 zero = 0, one = 1, all = 0xffffffffU;
	struct arm_smccc_res res;
	int i;

	/* Unlock CSI0 PHY/MAC */
	arm_smccc_smc(0xC2000515, 2, 0, 0, 0, 0, 0, 0, &res);

	/* Configure SENINF RXANA via CCU TZ proxy */
	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0x00, iomem, sizeof(iomem));
	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0xa0, rf4_a, sizeof(rf4_a));
	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0xa0, rf4_b, sizeof(rf4_b));
	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0xa2, a2_a, sizeof(a2_a));
	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0xa2, a2_b, sizeof(a2_b));
	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0xa1, a1_a, sizeof(a1_a));
	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0xa1, a1_b, sizeof(a1_b));
	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0xa4, pa0, sizeof(pa0));
	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0xa4, pb0, sizeof(pb0));
	udelay(200);
	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0xa4, pa1, sizeof(pa1));
	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0xa4, pb1, sizeof(pb1));
	udelay(30);
	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0xa4, pa2, sizeof(pa2));
	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0xa4, pb2, sizeof(pb2));
	udelay(5);
	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0xa4, pa3, sizeof(pa3));
	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0xa4, pb3, sizeof(pb3));
	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0xa3, a3_a, sizeof(a3_a));
	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0xa3, a3_b, sizeof(a3_b));
	for (i = 0; i < ARRAY_SIZE(rxana_init); i++)
		n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0xa0,
				 rxana_init[i], sizeof(rxana_init[i]));

	/* 4-lane D-PHY & CSIRX_MAC */
	writel(0x00000001U, isp->mac_top + 0x00);
	udelay(2);
	writel(0x00000000U, isp->mac_top + 0x00);
	writel(0x00000001U, isp->mac_top + 0x40);

	writel(0x00000000U, isp->dphy + 0x00);
	writel(0x80431002U, isp->dphy + 0x04);
	writel(0x10000000U, isp->dphy + 0x10);
	writel(0x10000000U, isp->dphy + 0x14);
	writel(0x10100000U, isp->dphy + 0x20);
	writel(0x10100000U, isp->dphy + 0x24);
	writel(0x10100000U, isp->dphy + 0x28);
	writel(0x10100000U, isp->dphy + 0x2c);
	writel(readl(isp->dphy + 0x50) & ~BIT(8), isp->dphy + 0x50);
	writel(readl(isp->dphy + 0x180) | 0x8U, isp->dphy + 0x180);
	writel(0x000000f1U, isp->dphy + 0x0f0);
	writel(0x00000f01U, isp->dphy + 0x00);

	writel(0x0000000fU, isp->mac_csi + 0x00);
	writel(0x001d04b6U, isp->mac_csi + 0x04);
	writel(0x0001011fU, isp->mac_csi + 0x10);
	writel(0x00200408U, isp->mac_csi + 0x14);
	writel(0x2e2d2c2bU, isp->mac_csi + 0x104);
	writel(0x002B0001U, isp->mac_csi + 0x20);
	writel(0x00000000U, isp->mac_csi + 0x24);
	writel(0x00000000U, isp->mac_csi + 0x28);
	writel(0x00000000U, isp->mac_csi + 0x2c);
	writel(0xffffffffU, isp->mac_csi + 0xc8);

	/* Route CSI0 -> ASYNC0 -> OUTMUX0 */
	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0x86, &one, 4);
	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0x82, &all, 4);
	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0x85, &all, 4);
	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0x87, &all, 4);
	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0x80, &zero, 4);
	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0x83, &zero, 4);
	n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_SENINF, 0x89, async_en, sizeof(async_en));

	/* Configure OUTMUX0 (paused on +0x18 until CAMSV0 VFDATA_EN=1) */
	writel(0x00000001U, isp->outmux0 + 0x34);
	udelay(10);
	writel(0x00000000U, isp->outmux0 + 0x34);
	writel(0x00000000U, isp->outmux0 + 0x00);
	writel(0x00000002U, isp->outmux0 + 0x04);
	writel(0x00000000U, isp->outmux0 + 0x08);
	writel(0x00000000U, isp->outmux0_in + 0x08);
	writel(0x001f0000U, isp->outmux0 + 0x0c);
	writel(0x001f0000U, isp->outmux0_in + 0x0c);
	writel(0x00000000U, isp->outmux0 + 0x10);
	writel(0x00000000U, isp->outmux0_in + 0x10);
	writel(0xffffffffU, isp->outmux0 + 0x40);
	writel(0x002B0001U, isp->outmux0 + 0x80);
	writel(((height - 1) << 16) | (width - 1), isp->outmux0 + 0x84);
	writel(0x00000000U, isp->outmux0 + 0x9c);
	writel(0x00000000U, isp->outmux0 + 0xb8);
	writel(0x00000000U, isp->outmux0 + 0xd4);
	writel(0x00000001U, isp->outmux0 + 0x00);
	writel(readl(isp->outmux0 + 0x20) | BIT(28), isp->outmux0 + 0x20);
	writel(0x00000000U, isp->outmux0 + 0x1c);
	writel(0x00000000U, isp->outmux0 + 0x2c);
	wmb();
	udelay(5);
	writel(0x00000001U, isp->outmux0 + 0x1c);
	writel(0x00000001U, isp->outmux0 + 0x2c);
	wmb();
	msleep(50);
	return 0;
}

void n1x_seninf_release_outmux(struct n1x_isp_dev *isp, u32 width, u32 height)
{
	writel(0xffffffffU, isp->outmux0 + 0x40);
	writel(0x001f0000U, isp->outmux0 + 0x0c);
	writel(0x001f0000U, isp->outmux0_in + 0x0c);
	writel(0x00000000U, isp->outmux0 + 0x18);
	writel(0x00000000U, isp->outmux0_in + 0x18);
	writel(0x002B0001U, isp->outmux0 + 0x80);
	writel(((height - 1) << 16) | (width - 1), isp->outmux0 + 0x84);
	writel(0x00000001U, isp->outmux0 + 0x00);
	writel(readl(isp->outmux0 + 0x20) | BIT(28), isp->outmux0 + 0x20);
	writel(0x00000001U, isp->outmux0 + 0x1c);
	writel(0x00000001U, isp->outmux0 + 0x2c);
	wmb();
}

void n1x_seninf_stop(struct n1x_isp_dev *isp)
{
	if (isp->outmux0)
		writel(0x00000000U, isp->outmux0 + 0x00);
	if (isp->dphy)
		writel(0x00000000U, isp->dphy + 0x00);
}
