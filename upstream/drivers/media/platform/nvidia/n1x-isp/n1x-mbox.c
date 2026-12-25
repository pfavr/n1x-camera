// SPDX-License-Identifier: GPL-2.0
/*
 * NVIDIA N1X ISP8 Mbox0 Power Domain & Clock Control
 *
 * NOTE for upstreaming: In mainline, this mailbox protocol should be exposed
 * via standard genpd (power-domain) and CCF (clk) providers bound to the
 * platform mailbox node so n1x-camsv/n1x-seninf/ov08x40 consume them via
 * pm_runtime and devm_clk_get.
 */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/string.h>
#include "n1x-isp.h"

#define MBOX_IN_SET	0x100
#define MBOX_OUT_STAT	0x104
#define MBOX_OUT_CLR	0x10C

static int n1x_mbox_send(struct n1x_isp_dev *isp, const u8 *msg)
{
	int i;
	u32 st = readl(isp->mbox + MBOX_OUT_STAT);

	if (st)
		writel(st, isp->mbox + MBOX_OUT_CLR);

	for (i = 0; i < 256; i += 4) {
		u32 w;
		memcpy(&w, msg + i, 4);
		writel(w, isp->mbox + i);
	}
	wmb();
	writel(1U, isp->mbox + MBOX_IN_SET);

	for (i = 0; i < 500; i++) {
		st = readl(isp->mbox + MBOX_OUT_STAT);
		if (st)
			break;
		udelay(100);
	}
	if (!st)
		return -ETIMEDOUT;

	writel(st, isp->mbox + MBOX_OUT_CLR);
	return 0;
}

static int n1x_mbox_pd(struct n1x_isp_dev *isp, u32 pd_id, bool on)
{
	u8 buf[256] = { 0 };

	buf[0] = 1;
	memcpy(buf + 1, &pd_id, 4);
	buf[5] = on ? 1 : 0;
	return n1x_mbox_send(isp, buf);
}

static int n1x_mbox_clks(struct n1x_isp_dev *isp, const u32 *clks, u8 count, bool on)
{
	u8 buf[256] = { 0 };
	int i;

	buf[0] = 2;
	for (i = 0; i < count; i++)
		memcpy(buf + 1 + i * 4, &clks[i], 4);
	buf[81] = on ? 1 : 0;
	buf[82] = count;
	return n1x_mbox_send(isp, buf);
}

static int n1x_mbox_clk_rate(struct n1x_isp_dev *isp, u32 clk_id, u32 rate_mhz)
{
	u8 buf[256] = { 0 };

	buf[0] = 3;
	memcpy(buf + 1, &clk_id, 4);
	memcpy(buf + 5, &rate_mhz, 4);
	return n1x_mbox_send(isp, buf);
}

int n1x_mbox_power_on(struct n1x_isp_dev *isp)
{
	static const u32 cisp_clks[] = {
		0x0A00, 0x0A01, 0x0A02, 0x0A03, 0x0A04, 0x0A09, 0x0A1D,
		0x0A20, 0x0A05, 0x0A06, 0x0A10, 0x0A11, 0x0A12, 0x0A13,
	};
	static const u32 seninf_clks[] = { 0x0A04, 0x0A09, 0x0A0A };
	static const u32 clv0_clks[] = {
		0x0A04, 0x0A01, 0x0A0B, 0x0A10, 0x0A11, 0x0A12, 0x0A13, 0x0A17,
	};
	static const u32 mclk0_clk[] = { 0x0813 };
	static const u32 ccu_clks[] = { 0x1A00, 0x1A01, 0x1A02, 0x1A04, 0x0652 };
	int ret;

	ret = n1x_mbox_pd(isp, 0, true);
	if (ret) return ret;
	ret = n1x_mbox_pd(isp, 2, true);
	if (ret) return ret;
	ret = n1x_mbox_pd(isp, 5, true);
	if (ret) return ret;
	ret = n1x_mbox_clks(isp, cisp_clks, ARRAY_SIZE(cisp_clks), true);
	if (ret) return ret;
	ret = n1x_mbox_clks(isp, seninf_clks, ARRAY_SIZE(seninf_clks), true);
	if (ret) return ret;
	ret = n1x_mbox_clks(isp, clv0_clks, ARRAY_SIZE(clv0_clks), true);
	if (ret) return ret;
	ret = n1x_mbox_clks(isp, mclk0_clk, ARRAY_SIZE(mclk0_clk), true);
	if (ret) return ret;
	ret = n1x_mbox_clk_rate(isp, 6, 312);
	if (ret) return ret;
	return n1x_mbox_clks(isp, ccu_clks, ARRAY_SIZE(ccu_clks), true);
}

int n1x_mbox_power_off(struct n1x_isp_dev *isp)
{
	static const u32 mclk0_clk[] = { 0x0813 };

	return n1x_mbox_clks(isp, mclk0_clk, ARRAY_SIZE(mclk0_clk), false);
}

int n1x_mbox_isp_power_on(struct n1x_isp_dev *isp)
{
	static const u32 csuba[] = {
		0x0A04, 0x0A05, 0x0A09, 0x0A10, 0x0A11, 0x0A12, 0x0A13,
	};
	static const u32 clra[] = { 0x0E00, 0x0E01, 0x0E02, 0x0E03, 0x0E04 };
	static const u32 clya[] = { 0x1600, 0x1601, 0x1602 };
	static const u32 clsa[] = { 0x1200, 0x1201 };
	int ret;

	if (isp->isp_suba_powered)
		return 0;

	ret = n1x_mbox_pd(isp, 3, true); /* CAM_SUBA */
	if (ret)
		return ret;

	n1x_mbox_clks(isp, csuba, ARRAY_SIZE(csuba), true);
	n1x_mbox_clks(isp, clra, ARRAY_SIZE(clra), true);
	n1x_mbox_clks(isp, clya, ARRAY_SIZE(clya), true);
	n1x_mbox_clks(isp, clsa, ARRAY_SIZE(clsa), true);
	isp->isp_suba_powered = true;
	return 0;
}
