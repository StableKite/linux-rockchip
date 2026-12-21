/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Copyright (C) 2015 Free Electrons
 * Copyright (C) 2015 NextThing Co
 *
 * Maxime Ripard <maxime.ripard@free-electrons.com>
 */

#ifndef _SUN4I_DRV_H_
#define _SUN4I_DRV_H_

#include <linux/clk.h>
#include <linux/list.h>
#include <linux/regmap.h>
#include <linux/rwsem.h>

struct sun4i_drv {
	struct list_head	engine_list;
	struct list_head	frontend_list;
	struct list_head	tcon_list;
	struct workqueue_struct *commit_workqueue;
	struct rw_semaphore	close_lock;
	bool			a733_dsi1;
	bool			stopping;
	struct task_struct	*shutdown_task;
};

#endif /* _SUN4I_DRV_H_ */
