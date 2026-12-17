/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __CEDRUS_A733_ENC_POWER_H
#define __CEDRUS_A733_ENC_POWER_H

#include <linux/clk.h>
#include <linux/io.h>

struct dev_pm_ops;
struct reset_control;

struct cedrus_a733_enc_power {
	struct device *dev;
	struct device *domain;
	void __iomem *base;
	struct reset_control *reset;
	struct clk_bulk_data clocks[5];
	u32 capture_format;
	bool clocks_on;
	bool ready;
	bool dma_uncertain;
};

extern const struct dev_pm_ops cedrus_a733_enc_pm_ops;

/* Sets driver data for the runtime PM callbacks. The caller enables runtime PM. */
int cedrus_a733_enc_power_init(struct cedrus_a733_enc_power *power, struct device *dev,
			       void __iomem *base);
void cedrus_a733_enc_power_cleanup(struct cedrus_a733_enc_power *power);
/* The serialized worker holds runtime PM and has no DMA in flight. */
int cedrus_a733_enc_power_set_format(struct cedrus_a733_enc_power *power, u32 format);

#endif
