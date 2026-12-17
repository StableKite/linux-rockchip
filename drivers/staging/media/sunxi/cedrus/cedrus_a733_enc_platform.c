// SPDX-License-Identifier: GPL-2.0-only

#include <linux/kref.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/soc/sunxi/sun60i-iommu.h>
#include <media/v4l2-device.h>
#include <media/v4l2-mem2mem.h>

#include "cedrus_a733_enc_job.h"
#include "cedrus_a733_enc_power.h"

struct cedrus_a733_encoder {
	struct device *dev;
	struct video_device vfd;
	struct v4l2_device v4l2;
	struct cedrus_a733_enc_power power;
	struct cedrus_a733_enc_engine engine;
	struct kref ref;
	struct mutex lock;
	struct list_head sessions;
	bool online;
	bool quarantined;
};

static void cedrus_a733_enc_release(struct kref *ref)
{
	struct cedrus_a733_encoder *encoder = container_of(ref, struct cedrus_a733_encoder, ref);

	v4l2_m2m_release(encoder->engine.m2m);
	/* Outstanding DMA retains its buffers, device and resource handles until reboot. */
	if (encoder->quarantined)
		return;
	put_device(encoder->dev);
	kfree(encoder);
}

static void cedrus_a733_enc_video_release(struct video_device *vfd)
{
	struct cedrus_a733_encoder *encoder = video_get_drvdata(vfd);

	kref_put(&encoder->ref, cedrus_a733_enc_release);
}

static int cedrus_a733_enc_open(struct file *file)
{
	struct cedrus_a733_encoder *encoder = video_drvdata(file);
	struct cedrus_a733_enc_session *session;
	struct v4l2_fh *fh;
	int ret;

	if (mutex_lock_interruptible(&encoder->lock))
		return -ERESTARTSYS;
	if (!encoder->online) {
		ret = -ENODEV;
		goto unlock;
	}

	session = kzalloc(sizeof(*session), GFP_KERNEL);
	if (!session) {
		ret = -ENOMEM;
		goto unlock;
	}
	fh = &session->video.fh;
	v4l2_fh_init(fh, video_devdata(file));
	ret = cedrus_a733_enc_session_init(session, &encoder->engine, &encoder->lock);
	if (ret) {
		v4l2_fh_exit(fh);
		kfree(session);
		goto unlock;
	}
	file->private_data = fh;
	v4l2_fh_add(fh);
	list_add_tail(&session->entry, &encoder->sessions);
unlock:
	mutex_unlock(&encoder->lock);
	return ret;
}

static int cedrus_a733_enc_close(struct file *file)
{
	struct cedrus_a733_encoder *encoder = video_drvdata(file);
	struct cedrus_a733_enc_session *session;
	struct v4l2_fh *fh = file->private_data;

	session = container_of(fh, struct cedrus_a733_enc_session, video.fh);
	mutex_lock(&encoder->lock);
	list_del(&session->entry);
	v4l2_fh_del(fh);
	cedrus_a733_enc_session_cleanup(session);
	v4l2_fh_exit(fh);
	kfree(session);
	mutex_unlock(&encoder->lock);
	return 0;
}

static const struct v4l2_file_operations cedrus_a733_enc_fops = {
	.owner = THIS_MODULE,
	.open = cedrus_a733_enc_open,
	.release = cedrus_a733_enc_close,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static int cedrus_a733_enc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct cedrus_a733_encoder *encoder;
	void __iomem *base;
	int irq, ret;

	if (!sun60i_iommu_dma_ready(dev))
		return dev_err_probe(dev, -EPROBE_DEFER, "waiting for encoder DMA translation\n");
	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	encoder = kzalloc(sizeof(*encoder), GFP_KERNEL);
	if (!encoder)
		return -ENOMEM;
	encoder->dev = get_device(dev);
	kref_init(&encoder->ref);
	mutex_init(&encoder->lock);
	INIT_LIST_HEAD(&encoder->sessions);

	ret = cedrus_a733_enc_power_init(&encoder->power, dev, base);
	if (ret)
		goto put;
	ret = cedrus_a733_enc_engine_init(&encoder->engine, &encoder->power, irq);
	if (ret)
		goto release_power;
	ret = v4l2_device_register(dev, &encoder->v4l2);
	if (ret)
		goto stop_engine;
	ret = pm_runtime_set_suspended(dev);
	if (ret)
		goto unregister_v4l2;

	encoder->vfd = (struct video_device) {
		.name = "cedrus-a733-enc",
		.v4l2_dev = &encoder->v4l2,
		.fops = &cedrus_a733_enc_fops,
		.ioctl_ops = &cedrus_a733_enc_video_ioctl_ops,
		.release = cedrus_a733_enc_video_release,
		.lock = &encoder->lock,
		.vfl_dir = VFL_DIR_M2M,
		.device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING,
	};
	video_set_drvdata(&encoder->vfd, encoder);
	pm_runtime_enable(dev);
	encoder->online = true;
	kref_get(&encoder->ref);
	ret = video_register_device(&encoder->vfd, VFL_TYPE_VIDEO, -1);
	if (!ret)
		return 0;

	kref_put(&encoder->ref, cedrus_a733_enc_release);
	pm_runtime_disable(dev);
unregister_v4l2:
	v4l2_device_unregister(&encoder->v4l2);
stop_engine:
	cedrus_a733_enc_engine_stop(&encoder->engine);
release_power:
	cedrus_a733_enc_power_cleanup(&encoder->power);
	dev_set_drvdata(dev, NULL);
put:
	kref_put(&encoder->ref, cedrus_a733_enc_release);
	return ret;
}

static void cedrus_a733_enc_remove(struct platform_device *pdev)
{
	struct cedrus_a733_enc_power *power = platform_get_drvdata(pdev);
	struct cedrus_a733_encoder *encoder = container_of(power, struct cedrus_a733_encoder, power);
	struct cedrus_a733_enc_session *session;
	struct device *dev = &pdev->dev;
	int ret;

	mutex_lock(&encoder->lock);
	encoder->online = false;
	video_unregister_device(&encoder->vfd);
	list_for_each_entry(session, &encoder->sessions, entry) {
		struct cedrus_a733_enc_video *video = &session->video;
		struct v4l2_m2m_ctx *m2m = video->fh.m2m_ctx;

		WRITE_ONCE(video->aborted, true);
		vb2_queue_error(v4l2_m2m_get_src_vq(m2m));
		vb2_queue_error(v4l2_m2m_get_dst_vq(m2m));
	}
	cedrus_a733_enc_engine_stop(&encoder->engine);
	list_for_each_entry(session, &encoder->sessions, entry) {
		struct v4l2_m2m_ctx *m2m = session->video.fh.m2m_ctx;

		if (vb2_is_streaming(v4l2_m2m_get_src_vq(m2m)))
			v4l2_m2m_streamoff(NULL, m2m, V4L2_BUF_TYPE_VIDEO_OUTPUT);
		if (vb2_is_streaming(v4l2_m2m_get_dst_vq(m2m)))
			v4l2_m2m_streamoff(NULL, m2m, V4L2_BUF_TYPE_VIDEO_CAPTURE);
		cedrus_a733_enc_session_release_buffers(session);
	}

	if (encoder->engine.held) {
		pm_runtime_disable(dev);
		/* The independent domain reference survives platform detachment. */
		pm_runtime_put_noidle(dev);
		ret = -EBUSY;
	} else {
		ret = pm_runtime_force_suspend(dev);
		if (ret)
			pm_runtime_disable(dev);
	}
	if (ret) {
		sun60i_iommu_dma_quarantine(dev);
		encoder->quarantined = true;
		dev_warn(dev, "retaining encoder resources after failed stop: %d\n", ret);
	} else {
		cedrus_a733_enc_power_cleanup(power);
	}

	v4l2_device_unregister(&encoder->v4l2);
	platform_set_drvdata(pdev, NULL);
	mutex_unlock(&encoder->lock);
	kref_put(&encoder->ref, cedrus_a733_enc_release);
}

static const struct of_device_id cedrus_a733_enc_match[] = {
	{ .compatible = "allwinner,sun60i-a733-video-engine-enc" },
	{}
};
MODULE_DEVICE_TABLE(of, cedrus_a733_enc_match);

static struct platform_driver cedrus_a733_enc_driver = {
	.probe = cedrus_a733_enc_probe,
	.remove_new = cedrus_a733_enc_remove,
	.driver = {
		.name = "cedrus-a733-enc",
		.of_match_table = cedrus_a733_enc_match,
		.pm = &cedrus_a733_enc_pm_ops,
	},
};
module_platform_driver(cedrus_a733_enc_driver);

MODULE_DESCRIPTION("Allwinner A733 video encoder");
MODULE_LICENSE("GPL");
