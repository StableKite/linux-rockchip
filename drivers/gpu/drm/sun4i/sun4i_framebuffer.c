// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright (C) 2015 Free Electrons
 * Copyright (C) 2015 NextThing Co
 *
 * Maxime Ripard <maxime.ripard@free-electrons.com>
 */

#include <linux/completion.h>
#include <linux/dma-fence.h>
#include <linux/jiffies.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_drv.h>
#include <drm/drm_gem_framebuffer_helper.h>

#include "sun4i_drv.h"
#include "sun4i_framebuffer.h"

static int sun4i_de_atomic_check(struct drm_device *dev,
				 struct drm_atomic_state *state)
{
	int ret;

	ret = drm_atomic_helper_check_modeset(dev, state);
	if (ret)
		return ret;

	ret = drm_atomic_normalize_zpos(dev, state);
	if (ret)
		return ret;

	return drm_atomic_helper_check_planes(dev, state);
}

static int sun4i_de_atomic_commit(struct drm_device *drm,
				  struct drm_atomic_state *state, bool nonblock)
{
	struct sun4i_drv *drv = drm->dev_private;
	int idx, ret;

	if (!drv->commit_workqueue)
		return drm_atomic_helper_commit(drm, state, nonblock);

	/* Only the synchronous teardown modeset can enter after unplug. */
	if (!nonblock && READ_ONCE(drv->shutdown_task) == current)
		return drm_atomic_helper_commit(drm, state, false);

	if (READ_ONCE(drv->stopping))
		return -ENODEV;

	if (!drm_dev_enter(drm, &idx))
		return -ENODEV;
	ret = drm_atomic_helper_commit_with_workqueue(drm, state, nonblock,
						     drv->commit_workqueue);
	drm_dev_exit(idx);
	return ret;
}

static const struct drm_mode_config_funcs sun4i_de_mode_config_funcs = {
	.atomic_check		= sun4i_de_atomic_check,
	.atomic_commit		= sun4i_de_atomic_commit,
	.fb_create		= drm_gem_fb_create,
};

static const struct drm_mode_config_helper_funcs sun4i_de_mode_config_helpers = {
	.atomic_commit_tail	= drm_atomic_helper_commit_tail_rpm,
};

static int sun4i_wait_pre_swap_fence(struct drm_device *drm,
				    struct dma_fence *fence)
{
	struct sun4i_drv *drv = drm->dev_private;
	long ret;

	/*
	 * Unplug waits for active ioctls through SRCU. Use bounded waits so
	 * an external fence cannot hold the ioctl in SRCU after unbind starts.
	 */
	do {
		if (READ_ONCE(drv->stopping))
			return -ENODEV;

		ret = dma_fence_wait_timeout(fence, true, msecs_to_jiffies(100));
	} while (!ret);

	if (ret < 0)
		return ret;

	return READ_ONCE(drv->stopping) ? -ENODEV : 0;
}

static long sun4i_wait_pre_swap_completion(struct drm_device *drm,
					  struct completion *done,
					  unsigned long timeout)
{
	struct sun4i_drv *drv = drm->dev_private;

	if (READ_ONCE(drv->shutdown_task) == current)
		return wait_for_completion_interruptible_timeout(done, timeout);

	do {
		unsigned long period = min(timeout, msecs_to_jiffies(100));
		long ret;

		if (READ_ONCE(drv->stopping))
			return -ENODEV;

		ret = wait_for_completion_interruptible_timeout(done, period);
		if (ret < 0)
			return ret;
		if (READ_ONCE(drv->stopping))
			return -ENODEV;
		if (ret)
			return timeout - period + ret;
		if (timeout != MAX_SCHEDULE_TIMEOUT)
			timeout -= period;
	} while (timeout);

	return 0;
}

static const struct drm_mode_config_helper_funcs sun4i_a733_mode_config_helpers = {
	.atomic_commit_tail		= drm_atomic_helper_commit_tail_rpm,
	.atomic_wait_pre_swap_fence	= sun4i_wait_pre_swap_fence,
	.atomic_wait_pre_swap_completion = sun4i_wait_pre_swap_completion,
};

static bool sun4i_lcd_commit_is_retiring(struct drm_device *drm)
{
	struct sun4i_drv *drv = drm->dev_private;

	return READ_ONCE(drv->stopping) &&
	       READ_ONCE(drv->shutdown_task) != current;
}

static const struct drm_mode_config_helper_funcs sun4i_a733_lcd_mode_config_helpers = {
	.atomic_commit_tail		= drm_atomic_helper_commit_tail_rpm,
	.atomic_wait_pre_swap_fence	= sun4i_wait_pre_swap_fence,
	.atomic_wait_pre_swap_completion = sun4i_wait_pre_swap_completion,
	.atomic_commit_is_retiring	= sun4i_lcd_commit_is_retiring,
};

void sun4i_framebuffer_init(struct drm_device *drm)
{
	struct sun4i_drv *drv = drm->dev_private;

	drm_mode_config_reset(drm);

	drm->mode_config.max_width = 8192;
	drm->mode_config.max_height = 8192;

	drm->mode_config.funcs = &sun4i_de_mode_config_funcs;
	drm->mode_config.fbdev_detach_kms = !!drv->commit_workqueue;
	if (drv->a733_dsi1)
		drm->mode_config.helper_private = &sun4i_a733_lcd_mode_config_helpers;
	else if (drv->commit_workqueue)
		drm->mode_config.helper_private = &sun4i_a733_mode_config_helpers;
	else
		drm->mode_config.helper_private = &sun4i_de_mode_config_helpers;
}
