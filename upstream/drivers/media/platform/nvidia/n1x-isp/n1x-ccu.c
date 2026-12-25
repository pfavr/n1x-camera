// SPDX-License-Identifier: GPL-2.0
/*
 * NVIDIA N1X ROT0 Firmware Loader & CCU0 IPC Client
 *
 * Loads signed CCU0 firmware via the Root-of-Trust mailbox (ROT0 / NVDA8600)
 * and communicates with the MediaTek ISP8 CCU0 co-processor (NVDA2808).
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/string.h>
#include "n1x-isp.h"

#define CCU_CTL_OFF	0x30000UL
#define CCU_IPC_TRIG	0x300A0UL
#define CCU_IPC_HDR	0x3C0C8UL
#define CCU_IPC_BUF	0x3C0E4UL

static int n1x_rot_send(struct n1x_isp_dev *isp, u8 cmd, u8 subcmd,
			const u32 *payload, u8 count, u32 *reply_hdr)
{
	int i;
	u32 hdr;

	if (reply_hdr)
		*reply_hdr = 0xffffffffU;

	for (i = 0; i < 1000; i++) {
		if (readl(isp->rot + 0x20) & 1)
			break;
		udelay(100);
	}
	if (!(readl(isp->rot + 0x20) & 1))
		return -ETIMEDOUT;

	hdr = (u32)cmd | (((u32)count & 0xf) << 8) | ((u32)subcmd << 12);
	writel(hdr, isp->rot + 0x10);
	for (i = 0; i < count; i++)
		writel(payload[i], isp->rot + 0x10);
	wmb();
	writel(1U, isp->rot + 0x30);

	for (i = 0; i < 5000; i++) {
		if (readl(isp->rot + 0x80) & 1)
			break;
		udelay(100);
	}
	if (!(readl(isp->rot + 0x80) & 1))
		return -ETIMEDOUT;

	(void)readl(isp->rot + 0x70);
	for (i = 0; i < count; i++)
		(void)readl(isp->rot + 0x70);
	writel(1U, isp->rot + 0x90);

	for (i = 0; i < 10000; i++) {
		if (readl(isp->rot + 0x50) & 1)
			break;
		udelay(100);
	}
	if (readl(isp->rot + 0x50) & 1) {
		u32 r_stat = readl(isp->rot + 0x50);
		u32 r_hdr = readl(isp->rot + 0x40);
		u32 r_cnt = (r_stat >> 8) & 0xf;
		for (i = 0; i < r_cnt; i++)
			(void)readl(isp->rot + 0x40);
		writel(1U, isp->rot + 0x60);
		if (reply_hdr)
			*reply_hdr = r_hdr;
	}
	return 0;
}

int n1x_ccu_boot(struct n1x_isp_dev *isp)
{
	const struct firmware *fw = NULL;
	u32 fw_id, fw_total, fw_body, r_hdr = 0xffffffffU;
	u32 payload[3];
	int i, ret;

	if (readl(isp->ccu + CCU_CTL_OFF + 0x20) == 0xffff00a5U) {
		isp->ccu_booted = true;
		return 0;
	}

	ret = request_firmware(&fw, N1X_CCU_FIRMWARE, isp->ccu_dev);
	if (ret) {
		dev_err(isp->dev, "failed to load %s (%d)\n", N1X_CCU_FIRMWARE, ret);
		return ret;
	}

	fw_id = *(const u32 *)fw->data;
	fw_total = (u32)fw->size;
	fw_body = (u32)(fw->size - 4);
	memcpy(isp->fw_cpu, fw->data + 4, fw_body);
	for (i = 0; i < fw_body; i += 64)
		asm volatile("dc cvac, %0" :: "r"(isp->fw_cpu + i) : "memory");
	dsb(sy);
	release_firmware(fw);

	memset(isp->log_cpu, 0, SZ_512K);
	*(u32 *)(isp->log_cpu) = 0xDDDDDDDD;
	*(u32 *)(isp->log_cpu + 0x20000) = 0xDDDDDDDD;
	wmb();

	writel((u32)(isp->log_dma >> 8), isp->ccu + CCU_CTL_OFF + 0x08);
	writel((u32)((isp->log_dma + 0x20000) >> 8), isp->ccu + CCU_CTL_OFF + 0x0C);
	writel((u32)((isp->log_dma + 0x40000) >> 8), isp->ccu + CCU_CTL_OFF + 0x1C);
	writel(6, isp->ccu + CCU_CTL_OFF + 0x10);
	writel(0, isp->ccu + CCU_CTL_OFF + 0x14);
	wmb();

	while (readl(isp->rot + 0x50) & 1) {
		(void)readl(isp->rot + 0x40);
		writel(1U, isp->rot + 0x60);
		udelay(10);
	}

	payload[0] = fw_id;
	payload[1] = fw_body;
	payload[2] = (u32)isp->fw_dma;
	ret = n1x_rot_send(isp, 0x18, 0, payload, 3, &r_hdr);
	if (ret)
		return ret;
	if ((r_hdr >> 12) != 0) {
		payload[1] = fw_total;
		ret = n1x_rot_send(isp, 0x18, 0, payload, 3, &r_hdr);
		if (ret)
			return ret;
	}

	for (i = 0; i < 1000; i++) {
		if (readl(isp->ccu + CCU_CTL_OFF + 0x20) == 0xffff0000U)
			break;
		udelay(100);
	}
	writel(0U, isp->ccu + CCU_CTL_OFF + 0x20);
	wmb();
	for (i = 0; i < 2000; i++) {
		if (readl(isp->ccu + CCU_CTL_OFF + 0x20) == 0xffff00a5U)
			break;
		udelay(100);
	}
	if (readl(isp->ccu + CCU_CTL_OFF + 0x20) != 0xffff00a5U)
		return -EIO;

	isp->ccu_booted = true;
	return 0;
}

int n1x_ccu_ipc_send(struct n1x_isp_dev *isp, u32 feat_id, u32 msg_id,
		     const void *data, u32 len)
{
	void __iomem *hdr = isp->ccu + CCU_IPC_HDR;
	void __iomem *buf = isp->ccu + CCU_IPC_BUF;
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
	writel((u32)(N1X_CCU0_PHYS + CCU_IPC_BUF), hdr + 0x10);
	writel(len, hdr + 0x14);
	wmb();
	writel(1U, isp->ccu + CCU_IPC_TRIG);

	for (i = 0; i < 2000; i++) {
		ack = readl(hdr + 0x18);
		if (ack != 0x66669999U)
			break;
		udelay(100);
	}
	return (ack == 0x66669999U) ? -ETIMEDOUT : 0;
}

int n1x_ccu_set_camsv0_smmu(struct n1x_isp_dev *isp)
{
	/* Map CAMSV0 (BIT(3) = 0x8) to non-secure SMMU StreamID 0x80 */
	u32 aid_sid[2] = { BIT(3), 0 };

	return n1x_ccu_ipc_send(isp, N1X_CCU_FEAT_CAMSYS, N1X_CCU_MSG_SET_AID_SID,
				aid_sid, sizeof(aid_sid));
}
