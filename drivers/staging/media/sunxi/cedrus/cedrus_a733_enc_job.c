// SPDX-License-Identifier: GPL-2.0-only

#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/soc/sunxi/sun60i-iommu.h>
#include <media/v4l2-mem2mem.h>

#include "cedrus_a733_enc_avc.h"
#include "cedrus_a733_enc_dma.h"
#include "cedrus_a733_enc_job.h"
#include "cedrus_a733_enc_power.h"

#define A733_ENC_JOB_TIMEOUT_MS	2000
#define A733_ENC_GOP_LENGTH	30
#define A733_ENC_DEFAULT_QP	26

struct cedrus_a733_enc_buffers {
	struct cedrus_a733_enc_frame frame;
	struct cedrus_a733_enc_avc_workspace avc;
	void *input;
	void *output;
};

static void cedrus_a733_enc_buffers_free(struct device *dev,
					 struct cedrus_a733_enc_buffers *buffers)
{
	if (!buffers || WARN_ON(cedrus_a733_enc_avc_free(&buffers->avc)))
		return;
	if (buffers->output)
		dma_free_coherent(dev, buffers->frame.output_size, buffers->output,
				  buffers->frame.output_dma);
	if (buffers->input)
		dma_free_coherent(dev, buffers->frame.input_size, buffers->input,
				  buffers->frame.input_dma);
	kfree(buffers);
}

static int cedrus_a733_enc_buffers_get(struct cedrus_a733_enc_session *session)
{
	struct cedrus_a733_enc_video *video = &session->video;
	struct device *dev = video->dev;
	struct cedrus_a733_enc_buffers *buffers = session->buffers;
	u32 input_size = video->source.sizeimage;
	u32 output_size = cedrus_a733_enc_capture_size(video);
	bool hevc = video->capture_format == V4L2_PIX_FMT_HEVC;
	int ret = -ENOMEM;

	if (buffers && buffers->frame.input_size == input_size &&
	    buffers->frame.output_size == output_size && buffers->avc.width == video->source.width &&
	    buffers->avc.height == video->source.height && buffers->avc.hevc == hevc)
		return 0;

	cedrus_a733_enc_buffers_free(dev, buffers);
	session->buffers = NULL;
	buffers = kzalloc(sizeof(*buffers), GFP_KERNEL);
	if (!buffers)
		return -ENOMEM;
	buffers->frame.input_size = input_size;
	buffers->frame.output_size = output_size;
	buffers->input = dma_alloc_coherent(dev, input_size, &buffers->frame.input_dma, GFP_KERNEL);
	if (!buffers->input)
		goto error;
	buffers->output = dma_alloc_coherent(dev, output_size, &buffers->frame.output_dma, GFP_KERNEL);
	if (!buffers->output)
		goto error;
	ret = cedrus_a733_enc_avc_alloc(dev, &buffers->avc, video->source.width, video->source.height, hevc);
	if (ret)
		goto error;
	session->buffers = buffers;
	return 0;

error:
	cedrus_a733_enc_buffers_free(dev, buffers);
	return ret;
}

static irqreturn_t cedrus_a733_enc_irq(int irq, void *data)
{
	struct cedrus_a733_enc_engine *engine = data;
	int result = cedrus_a733_enc_avc_irq(engine->base);

	if (!result)
		return IRQ_NONE;
	if (result < 0 || !READ_ONCE(engine->irq_result))
		WRITE_ONCE(engine->irq_result, result);
	complete(&engine->finished);
	return IRQ_HANDLED;
}

static int cedrus_a733_enc_execute(struct cedrus_a733_enc_session *session,
				   struct vb2_v4l2_buffer *src, struct vb2_v4l2_buffer *dst)
{
	struct cedrus_a733_enc_engine *engine = session->engine;
	struct cedrus_a733_enc_video *video = &session->video;
	struct cedrus_a733_enc_avc_picture picture = { .qp = A733_ENC_DEFAULT_QP };
	struct cedrus_a733_enc_buffers *buffers;
	struct cedrus_a733_enc_avc_workspace *avc;
	u32 bits;
	int ret;

	if (engine->held || !sun60i_iommu_dma_ready(video->dev)) {
		ret = -EIO;
		goto queue_error;
	}
	if (READ_ONCE(video->aborted))
		return -ECANCELED;
	ret = cedrus_a733_enc_buffers_get(session);
	if (ret)
		return ret;
	buffers = session->buffers;
	avc = &buffers->avc;
	picture.idr = READ_ONCE(video->force_idr) || !avc->ref_valid ||
		      avc->last_picture.frame_num >= A733_ENC_GOP_LENGTH - 1;
	picture.idr_pic_id = avc->last_picture.idr_pic_id ^ picture.idr;
	if (!picture.idr) {
		picture.frame_num = avc->last_picture.frame_num + 1;
		picture.poc_lsb = avc->last_picture.poc_lsb + (avc->hevc ? 1 : 2);
	}
	ret = cedrus_a733_enc_video_stage(video, &src->vb2_buf, buffers->input,
					 &buffers->frame, &picture);
	if (ret)
		return ret;
	ret = pm_runtime_resume_and_get(engine->dev);
	if (ret < 0)
		return ret;
	if (!READ_ONCE(engine->power->ready)) {
		ret = -EIO;
		goto put;
	}
	if (READ_ONCE(video->aborted)) {
		ret = -ECANCELED;
		goto put;
	}
	if (!sun60i_iommu_dma_ready(engine->dev))
		goto close_unsubmitted;
	ret = cedrus_a733_enc_power_set_format(engine->power, video->capture_format);
	if (ret)
		goto put;

	reinit_completion(&engine->finished);
	WRITE_ONCE(engine->irq_result, 0);
	dma_wmb();
	ret = cedrus_a733_enc_avc_submit(engine->base, avc, &buffers->frame, &picture);
	if (ret)
		goto check_dma;

	/* The dedicated level IRQ latches a finish that precedes enable_irq(). */
	enable_irq(engine->irq);
	wait_for_completion_timeout(&engine->finished, msecs_to_jiffies(A733_ENC_JOB_TIMEOUT_MS));
	disable_irq(engine->irq);
	ret = READ_ONCE(engine->irq_result);
	if (ret <= 0) {
		if (!ret)
			ret = -ETIMEDOUT;
		goto check_dma;
	}
	if (!sun60i_iommu_dma_ready(engine->dev)) {
		ret = -EIO;
		goto check_dma;
	}
	bits = cedrus_a733_enc_read_bits(engine->base);
	dma_rmb();
	if (READ_ONCE(video->aborted))
		ret = -ECANCELED;
	else
		ret = cedrus_a733_enc_video_publish(src, dst, buffers->output,
						   buffers->frame.output_size, bits, picture.idr);
	cedrus_a733_enc_avc_finish(avc, !ret);
	goto put;

check_dma:
	if (avc->active) {
		/* AVC errors and header timeouts do not prove that the bus has drained. */
		sun60i_iommu_dma_quarantine(engine->dev);
		WRITE_ONCE(engine->power->dma_uncertain, true);
		engine->held = buffers;
		session->buffers = NULL;
		goto queue_error;
	}
	if (ret == -ESHUTDOWN)
		goto close_unsubmitted;
put:
	pm_runtime_put(engine->dev);
	return ret;

close_unsubmitted:
	pm_runtime_put(engine->dev);
	ret = -EIO;
queue_error:
	vb2_queue_error(v4l2_m2m_get_src_vq(video->fh.m2m_ctx));
	vb2_queue_error(v4l2_m2m_get_dst_vq(video->fh.m2m_ctx));
	return ret;
}

static void cedrus_a733_enc_work(struct work_struct *work)
{
	struct cedrus_a733_enc_engine *engine = container_of(work, struct cedrus_a733_enc_engine, work);
	struct cedrus_a733_enc_video *video = v4l2_m2m_get_curr_priv(engine->m2m);
	struct cedrus_a733_enc_session *session = container_of(video, struct cedrus_a733_enc_session,
							      video);
	struct v4l2_m2m_ctx *m2m = video->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(m2m);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(m2m);
	int ret;

	ret = cedrus_a733_enc_execute(session, src, dst);
	cedrus_a733_enc_video_job_finish(video, src, dst, !ret);
}

static void cedrus_a733_enc_device_run(void *priv)
{
	struct cedrus_a733_enc_session *session = container_of(priv, struct cedrus_a733_enc_session,
							      video);

	schedule_work(&session->engine->work);
}

static void cedrus_a733_enc_job_abort(void *priv)
{
	struct cedrus_a733_enc_video *video = priv;

	/* Let a submitted frame prove completion, even if its output is discarded. */
	WRITE_ONCE(video->aborted, true);
}

static const struct v4l2_m2m_ops cedrus_a733_enc_m2m_ops = {
	.device_run = cedrus_a733_enc_device_run,
	.job_abort = cedrus_a733_enc_job_abort,
};

int cedrus_a733_enc_engine_init(struct cedrus_a733_enc_engine *engine,
				struct cedrus_a733_enc_power *power, int irq)
{
	struct device *dev = power->dev;
	int ret;

	engine->dev = dev;
	engine->base = power->base;
	engine->power = power;
	engine->irq = irq;
	engine->held = NULL;
	mutex_init(&engine->state_lock);
	init_completion(&engine->finished);
	INIT_WORK(&engine->work, cedrus_a733_enc_work);
	ret = request_irq(irq, cedrus_a733_enc_irq, IRQF_NO_AUTOEN, dev_name(dev), engine);
	if (ret)
		return ret;
	engine->m2m = v4l2_m2m_init(&cedrus_a733_enc_m2m_ops);
	if (!IS_ERR(engine->m2m))
		return 0;
	ret = PTR_ERR(engine->m2m);
	engine->m2m = NULL;
	free_irq(irq, engine);
	return ret;
}

void cedrus_a733_enc_engine_stop(struct cedrus_a733_enc_engine *engine)
{
	v4l2_m2m_suspend(engine->m2m);
	cancel_work_sync(&engine->work);
	free_irq(engine->irq, engine);
}

int cedrus_a733_enc_session_init(struct cedrus_a733_enc_session *session,
				 struct cedrus_a733_enc_engine *engine, struct mutex *lock)
{
	struct cedrus_a733_enc_video *video = &session->video;

	session->engine = engine;
	session->buffers = NULL;
	cedrus_a733_enc_video_init(video, engine->dev, lock, &engine->state_lock);
	video->fh.m2m_ctx = v4l2_m2m_ctx_init(engine->m2m, video, cedrus_a733_enc_video_queue_init);
	return PTR_ERR_OR_ZERO(video->fh.m2m_ctx);
}

void cedrus_a733_enc_session_cleanup(struct cedrus_a733_enc_session *session)
{
	v4l2_m2m_ctx_release(session->video.fh.m2m_ctx);
	cedrus_a733_enc_session_release_buffers(session);
}

void cedrus_a733_enc_session_release_buffers(struct cedrus_a733_enc_session *session)
{
	cedrus_a733_enc_buffers_free(session->engine->dev, session->buffers);
	session->buffers = NULL;
}
