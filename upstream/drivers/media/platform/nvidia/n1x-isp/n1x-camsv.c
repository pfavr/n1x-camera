// SPDX-License-Identifier: GPL-2.0
/*
 * NVIDIA N1X / MediaTek mt8991 ISP8 CAMSV0 RAW10 Capture Driver
 *
 * Exposes a standard Media Controller + V4L2 video capture node delivering
 * raw packed 10-bit Bayer frames (V4L2_PIX_FMT_SGRBG10P) for userspace
 * processing by libcamera SoftISP (simple pipeline handler).
 */

#include <linux/acpi.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/videodev2.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-fh.h>
#include <media/videobuf2-dma-contig.h>
#include "n1x-isp.h"

struct n1x_raw_buf {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
	dma_addr_t dma_addr;
};

static void n1x_camsv_program_dma(struct n1x_isp_dev *isp, dma_addr_t addr)
{
	u32 stride = isp->fmt.bytesperline;
	u32 height = isp->fmt.height;

	writel(0x00010006U, isp->sv_cent + 0x0fec);

	writel(lower_32_bits(addr), isp->sv_dma + 0x0200);
	writel(upper_32_bits(addr), isp->sv_dma + 0x0204);
	writel(0, isp->sv_dma + 0x0208);
	writel(0, isp->sv_dma + 0x020c);
	writel((stride << 16) | 0x10U, isp->sv_dma + 0x0210);
	writel(0x00010000U, isp->sv_dma + 0x0218);
	writel((height << 16) | height, isp->sv_dma + 0x0234);

	writel(lower_32_bits(addr), isp->sv_dma + 0x0240);
	writel(upper_32_bits(addr), isp->sv_dma + 0x0244);
	writel(0, isp->sv_dma + 0x0248);
	writel(0, isp->sv_dma + 0x024c);
	writel((stride << 16) | 0x10U, isp->sv_dma + 0x0250);
	writel(0x00010000U, isp->sv_dma + 0x0258);
	writel((height << 16) | height, isp->sv_dma + 0x0274);
}

static int n1x_camsv_hw_start(struct n1x_isp_dev *isp, dma_addr_t first_dma)
{
	int i, ret;

	/* Reset CAMSV0 */
	writel(0, isp->sv_dma + 0x0020);
	writel(1, isp->sv_dma + 0x0020);
	for (i = 0; i < 1000; i++) {
		if (readl(isp->sv_dma + 0x0020) & 0x2)
			break;
		udelay(10);
	}
	writel(0, isp->sv_cent + 0x007c);
	writel(0, isp->sv_cent + 0x01d0);
	writel(1, isp->sv_cent + 0x01d0);
	writel(0, isp->sv_dma + 0x0020);
	writel(0, isp->sv_cent + 0x01d0);

	ret = n1x_ccu_set_camsv0_smmu(isp);
	if (ret)
		return ret;

	/* DMA FIFO thresholds */
	writel(0x12220111U, isp->sv_dma + 0x0000);
	writel(0x14440333U, isp->sv_dma + 0x0004);
	writel(0x86660555U, isp->sv_dma + 0x0008);
	writel(0x81110000U, isp->sv_dma + 0x000c);
	writel(0x12220111U, isp->sv_dma + 0x00e0);
	writel(0x14440333U, isp->sv_dma + 0x00e4);
	writel(0x86660555U, isp->sv_dma + 0x00e8);
	writel(0x81110000U, isp->sv_dma + 0x00ec);

	n1x_camsv_program_dma(isp, first_dma);

	/* Tag 1 -> Group 0, RAW10 packed */
	writel(0x3U, isp->sv_cent + 0x014c);
	writel(0x20U, isp->sv_cent + 0x0130);
	writel(BIT(30), isp->sv_cent + 0x01b4);
	writel(0x1U, isp->sv_cent + 0x01b8);
	writel(0x1U, isp->sv_cent + 0x01cc);
	writel(0x1U, isp->sv_cent + 0x01c8);
	writel(isp->fmt.width << 16, isp->sv_cent + 0x0548);
	writel(isp->fmt.height << 16, isp->sv_cent + 0x054c);
	writel(0x1U, isp->sv_cent + 0x0554); /* RAW10 packed */
	writel(0x0U, isp->sv_cent + 0x055c);
	writel(0x3U, isp->sv_cent + 0x0040); /* DMA_EN_IMG */
	writel(0x00008000U, isp->sv_cent + 0x0540);
	writel(0x00008080U, isp->sv_cent + 0x0540);
	writel(0x00008080U, isp->sv_cent + 0x0540);

	writel(0xffffffffU, isp->sv_cent + 0x0344);
	writel(0xffffffffU, isp->sv_cent + 0x034c);
	writel(0xffffffffU, isp->sv_cent + 0x035c);
	(void)readl(isp->sv_cent + 0x0348);
	(void)readl(isp->sv_cent + 0x0350);
	(void)readl(isp->sv_cent + 0x0360);

	writel(BIT(30) | BIT(26), isp->sv_cent + 0x01b4);
	writel(0x0000c001U, isp->sv_cent + 0x0140); /* CMOS_EN */
	writel(0x00000001U, isp->sv_cent + 0x0148); /* VFDATA_EN */
	wmb();

	n1x_seninf_release_outmux(isp, isp->fmt.width, isp->fmt.height);
	writel(BIT(30) | BIT(26), isp->sv_cent + 0x01b4);
	wmb();
	return 0;
}

static void n1x_camsv_hw_stop(struct n1x_isp_dev *isp)
{
	writel(0x0U, isp->sv_cent + 0x0148);
	writel(0x0U, isp->sv_cent + 0x0140);
	wmb();
}

static int n1x_camsv_thread(void *data)
{
	struct n1x_isp_dev *isp = data;

	while (!kthread_should_stop()) {
		struct n1x_raw_buf *cur = NULL, *next = NULL;
		unsigned long flags;
		u32 done = 0;
		int wait_ms = 0;

		while (!kthread_should_stop() && wait_ms < 200) {
			done = readl(isp->sv_cent + 0x0348);
			if (done & 1U)
				break;
			usleep_range(1000, 1500);
			wait_ms++;
		}
		if (kthread_should_stop())
			break;
		if (!(done & 1U))
			continue;

		spin_lock_irqsave(&isp->qlock, flags);
		if (!list_empty(&isp->buf_list)) {
			cur = list_first_entry(&isp->buf_list, struct n1x_raw_buf, list);
			list_del(&cur->list);
			if (!list_empty(&isp->buf_list))
				next = list_first_entry(&isp->buf_list, struct n1x_raw_buf, list);
		}
		spin_unlock_irqrestore(&isp->qlock, flags);

		if (next) {
			writel(lower_32_bits(next->dma_addr), isp->sv_dma + 0x0200);
			writel(upper_32_bits(next->dma_addr), isp->sv_dma + 0x0204);
			writel(lower_32_bits(next->dma_addr), isp->sv_dma + 0x0240);
			writel(upper_32_bits(next->dma_addr), isp->sv_dma + 0x0244);
			writel(0x00008080U, isp->sv_cent + 0x0540);
			wmb();
		}

		if (cur) {
			cur->vb.vb2_buf.timestamp = ktime_get_ns();
			cur->vb.sequence = isp->sequence++;
			cur->vb.field = V4L2_FIELD_NONE;
			vb2_set_plane_payload(&cur->vb.vb2_buf, 0, isp->fmt.sizeimage);
			vb2_buffer_done(&cur->vb.vb2_buf, VB2_BUF_STATE_DONE);
		}
	}
	return 0;
}

/* ==================== VB2 Ops ==================== */

static int n1x_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			   unsigned int *nplanes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct n1x_isp_dev *isp = vb2_get_drv_priv(vq);

	if (*nbuffers < 3)
		*nbuffers = 3;
	if (*nplanes)
		return sizes[0] < isp->fmt.sizeimage ? -EINVAL : 0;

	*nplanes = 1;
	sizes[0] = isp->fmt.sizeimage;
	return 0;
}

static int n1x_buf_prepare(struct vb2_buffer *vb)
{
	struct n1x_isp_dev *isp = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct n1x_raw_buf *buf = container_of(vbuf, struct n1x_raw_buf, vb);

	if (vb2_plane_size(vb, 0) < isp->fmt.sizeimage)
		return -EINVAL;
	buf->dma_addr = vb2_dma_contig_plane_dma_addr(vb, 0);
	vb2_set_plane_payload(vb, 0, isp->fmt.sizeimage);
	return 0;
}

static void n1x_buf_queue(struct vb2_buffer *vb)
{
	struct n1x_isp_dev *isp = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct n1x_raw_buf *buf = container_of(vbuf, struct n1x_raw_buf, vb);
	unsigned long flags;

	spin_lock_irqsave(&isp->qlock, flags);
	list_add_tail(&buf->list, &isp->buf_list);
	spin_unlock_irqrestore(&isp->qlock, flags);
}

static void n1x_return_buffers(struct n1x_isp_dev *isp, enum vb2_buffer_state state)
{
	struct n1x_raw_buf *buf, *tmp;
	unsigned long flags;

	spin_lock_irqsave(&isp->qlock, flags);
	list_for_each_entry_safe(buf, tmp, &isp->buf_list, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
	spin_unlock_irqrestore(&isp->qlock, flags);
}

static int n1x_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct n1x_isp_dev *isp = vb2_get_drv_priv(vq);
	struct n1x_raw_buf *first;
	unsigned long flags;
	int ret;

	ret = n1x_mbox_power_on(isp);
	if (ret)
		goto err_ret;
	ret = n1x_ccu_boot(isp);
	if (ret)
		goto err_ret;
	ret = n1x_seninf_start(isp, isp->fmt.width, isp->fmt.height);
	if (ret)
		goto err_ret;

	spin_lock_irqsave(&isp->qlock, flags);
	first = list_first_entry_or_null(&isp->buf_list, struct n1x_raw_buf, list);
	spin_unlock_irqrestore(&isp->qlock, flags);
	if (!first) {
		ret = -EINVAL;
		goto err_ret;
	}

	isp->sequence = 0;
	ret = n1x_camsv_hw_start(isp, first->dma_addr);
	if (ret)
		goto err_ret;

	isp->cap_thread = kthread_run(n1x_camsv_thread, isp, "n1x_camsv0");
	if (IS_ERR(isp->cap_thread)) {
		ret = PTR_ERR(isp->cap_thread);
		isp->cap_thread = NULL;
		n1x_camsv_hw_stop(isp);
		goto err_ret;
	}
	return 0;

err_ret:
	n1x_return_buffers(isp, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void n1x_stop_streaming(struct vb2_queue *vq)
{
	struct n1x_isp_dev *isp = vb2_get_drv_priv(vq);

	if (isp->cap_thread) {
		kthread_stop(isp->cap_thread);
		isp->cap_thread = NULL;
	}
	n1x_camsv_hw_stop(isp);
	n1x_seninf_stop(isp);
	n1x_return_buffers(isp, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops n1x_vb2_ops = {
	.queue_setup     = n1x_queue_setup,
	.buf_prepare     = n1x_buf_prepare,
	.buf_queue       = n1x_buf_queue,
	.start_streaming = n1x_start_streaming,
	.stop_streaming  = n1x_stop_streaming,
};

/* ==================== V4L2 IOCTLs (RAW10 SGRBG10P) ==================== */

static int n1x_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, N1X_ISP_DRV_NAME, sizeof(cap->driver));
	strscpy(cap->card, "NVIDIA N1X ISP8 CAMSV0", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:n1x-isp", sizeof(cap->bus_info));
	return 0;
}

static int n1x_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index != 0)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_SGRBG10P;
	return 0;
}

static void n1x_fill_raw_fmt(struct v4l2_pix_format *pix, u32 w, u32 h)
{
	pix->width = w;
	pix->height = h;
	pix->pixelformat = V4L2_PIX_FMT_SGRBG10P;
	pix->field = V4L2_FIELD_NONE;
	pix->bytesperline = (w * 10) / 8;
	pix->sizeimage = pix->bytesperline * h;
	pix->colorspace = V4L2_COLORSPACE_RAW;
}

static int n1x_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	u32 w = clamp_t(u32, ALIGN(f->fmt.pix.width, 16), 640, 3840);
	u32 h = clamp_t(u32, ALIGN(f->fmt.pix.height, 2), 480, 2400);

	n1x_fill_raw_fmt(&f->fmt.pix, w, h);
	return 0;
}

static int n1x_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct n1x_isp_dev *isp = video_drvdata(file);

	f->fmt.pix = isp->fmt;
	return 0;
}

static int n1x_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct n1x_isp_dev *isp = video_drvdata(file);

	if (vb2_is_busy(&isp->vb2_q))
		return -EBUSY;
	n1x_try_fmt(file, priv, f);
	isp->fmt = f->fmt.pix;
	return 0;
}

static const struct v4l2_ioctl_ops n1x_ioctl_ops = {
	.vidioc_querycap         = n1x_querycap,
	.vidioc_enum_fmt_vid_cap = n1x_enum_fmt,
	.vidioc_g_fmt_vid_cap    = n1x_g_fmt,
	.vidioc_s_fmt_vid_cap    = n1x_s_fmt,
	.vidioc_try_fmt_vid_cap  = n1x_try_fmt,
	.vidioc_reqbufs          = vb2_ioctl_reqbufs,
	.vidioc_querybuf         = vb2_ioctl_querybuf,
	.vidioc_qbuf             = vb2_ioctl_qbuf,
	.vidioc_dqbuf            = vb2_ioctl_dqbuf,
	.vidioc_streamon         = vb2_ioctl_streamon,
	.vidioc_streamoff        = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations n1x_fops = {
	.owner          = THIS_MODULE,
	.open           = v4l2_fh_open,
	.release        = vb2_fop_release,
	.poll           = vb2_fop_poll,
	.mmap           = vb2_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

/* ==================== Platform Probe / Remove ==================== */

static int n1x_isp_probe(struct platform_device *pdev)
{
	struct n1x_isp_dev *isp;
	int ret;

	isp = devm_kzalloc(&pdev->dev, sizeof(*isp), GFP_KERNEL);
	if (!isp)
		return -ENOMEM;

	isp->dev = &pdev->dev;
	platform_set_drvdata(pdev, isp);
	mutex_init(&isp->lock);
	spin_lock_init(&isp->qlock);
	INIT_LIST_HEAD(&isp->buf_list);
	n1x_fill_raw_fmt(&isp->fmt, 1920, 1200);

	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	isp->ccu_dev = bus_find_device_by_name(&platform_bus_type, NULL, "NVDA2808:00");
	isp->rot_dev = bus_find_device_by_name(&platform_bus_type, NULL, "NVDA8600:00");
	if (!isp->ccu_dev || !isp->rot_dev)
		return -EPROBE_DEFER;

	isp->mbox       = devm_ioremap(&pdev->dev, N1X_MBOX0_PHYS, 0x1000);
	isp->rot        = devm_ioremap(&pdev->dev, N1X_ROT0_PHYS, 0x1000);
	isp->ccu        = devm_ioremap(&pdev->dev, N1X_CCU0_PHYS, N1X_CCU0_SIZE);
	isp->dphy       = devm_ioremap(&pdev->dev, N1X_DPHY_PHYS, 0x1000);
	isp->mac_top    = devm_ioremap(&pdev->dev, N1X_MAC_TOP_PHYS, 0x1000);
	isp->mac_csi    = devm_ioremap(&pdev->dev, N1X_MAC_CSIA_PHYS, 0x1000);
	isp->outmux0    = devm_ioremap(&pdev->dev, N1X_OUTMUX0_PHYS, 0x1000);
	isp->outmux0_in = devm_ioremap(&pdev->dev, N1X_OUTMUX0_IN_PHYS, 0x1000);
	isp->sv_cent    = devm_ioremap(&pdev->dev, N1X_CAMSV0_CENT_PHYS, 0x1000);
	isp->sv_dma     = devm_ioremap(&pdev->dev, N1X_CAMSV0_DMA_PHYS, 0x1000);
	if (!isp->mbox || !isp->rot || !isp->ccu || !isp->dphy || !isp->mac_top ||
	    !isp->mac_csi || !isp->outmux0 || !isp->outmux0_in || !isp->sv_cent || !isp->sv_dma)
		return -ENOMEM;

	isp->fw_cpu = alloc_pages_exact(SZ_256K, GFP_KERNEL | GFP_DMA32);
	isp->log_cpu = dma_alloc_coherent(isp->ccu_dev, SZ_512K, &isp->log_dma, GFP_KERNEL);
	if (!isp->fw_cpu || !isp->log_cpu)
		return -ENOMEM;
	isp->fw_dma = virt_to_phys(isp->fw_cpu);

	isp->mdev.dev = &pdev->dev;
	strscpy(isp->mdev.model, "NVIDIA N1X ISP8", sizeof(isp->mdev.model));
	media_device_init(&isp->mdev);

	isp->v4l2_dev.mdev = &isp->mdev;
	ret = v4l2_device_register(&pdev->dev, &isp->v4l2_dev);
	if (ret)
		return ret;

	isp->vb2_q.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	isp->vb2_q.io_modes = VB2_MMAP | VB2_DMABUF;
	isp->vb2_q.drv_priv = isp;
	isp->vb2_q.buf_struct_size = sizeof(struct n1x_raw_buf);
	isp->vb2_q.ops = &n1x_vb2_ops;
	isp->vb2_q.mem_ops = &vb2_dma_contig_memops;
	isp->vb2_q.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	isp->vb2_q.min_queued_buffers = 2;
	isp->vb2_q.dev = &pdev->dev;
	isp->vb2_q.lock = &isp->lock;
	ret = vb2_queue_init(&isp->vb2_q);
	if (ret)
		goto err_v4l2;

	isp->vid_pad.flags = MEDIA_PAD_FL_SINK;
	ret = media_entity_pads_init(&isp->vdev.entity, 1, &isp->vid_pad);
	if (ret)
		goto err_v4l2;

	strscpy(isp->vdev.name, "n1x-camsv0", sizeof(isp->vdev.name));
	isp->vdev.v4l2_dev = &isp->v4l2_dev;
	isp->vdev.fops = &n1x_fops;
	isp->vdev.ioctl_ops = &n1x_ioctl_ops;
	isp->vdev.release = video_device_release_empty;
	isp->vdev.queue = &isp->vb2_q;
	isp->vdev.lock = &isp->lock;
	isp->vdev.device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
	video_set_drvdata(&isp->vdev, isp);

	ret = video_register_device(&isp->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_entity;

	ret = media_device_register(&isp->mdev);
	if (ret)
		goto err_vdev;

	dev_info(&pdev->dev, "registered /dev/%s (RAW10 SGRBG10P for libcamera SoftISP)\n",
		 video_device_node_name(&isp->vdev));
	return 0;

err_vdev:
	video_unregister_device(&isp->vdev);
err_entity:
	media_entity_cleanup(&isp->vdev.entity);
err_v4l2:
	v4l2_device_unregister(&isp->v4l2_dev);
	media_device_cleanup(&isp->mdev);
	return ret;
}

static void n1x_isp_remove(struct platform_device *pdev)
{
	struct n1x_isp_dev *isp = platform_get_drvdata(pdev);

	media_device_unregister(&isp->mdev);
	video_unregister_device(&isp->vdev);
	media_entity_cleanup(&isp->vdev.entity);
	v4l2_device_unregister(&isp->v4l2_dev);
	media_device_cleanup(&isp->mdev);
	if (isp->log_cpu)
		dma_free_coherent(isp->ccu_dev, SZ_512K, isp->log_cpu, isp->log_dma);
	if (isp->fw_cpu)
		free_pages_exact(isp->fw_cpu, SZ_256K);
	put_device(isp->rot_dev);
	put_device(isp->ccu_dev);
}

static const struct acpi_device_id n1x_isp_acpi_match[] = {
	{ "NVDA2801", 0 },
	{ }
};
MODULE_DEVICE_TABLE(acpi, n1x_isp_acpi_match);

static struct platform_driver n1x_isp_driver = {
	.probe  = n1x_isp_probe,
	.remove = n1x_isp_remove,
	.driver = {
		.name = N1X_ISP_DRV_NAME,
		.acpi_match_table = n1x_isp_acpi_match,
	},
};
module_platform_driver(n1x_isp_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("NVIDIA N1X / MediaTek ISP8 CAMSV0 RAW10 Capture Driver");
MODULE_FIRMWARE(N1X_CCU_FIRMWARE);
