/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _PHY_SUN60I_A733_SERDES_H_
#define _PHY_SUN60I_A733_SERDES_H_

#include <linux/types.h>

struct device;

u32 sun60i_a733_serdes_read(struct device *dev, u32 reg);
void sun60i_a733_serdes_update(struct device *dev, u32 reg, u32 mask, u32 val);

#endif
