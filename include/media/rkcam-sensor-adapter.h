/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MEDIA_RKCAM_SENSOR_ADAPTER_H
#define _MEDIA_RKCAM_SENSOR_ADAPTER_H

#include <linux/types.h>

int rkcam_sensor_enable_mclk(u8 i2cdev, u32 mclk_index, u32 mclk_rate);
int rkcam_sensor_disable_mclk(u8 i2cdev, u32 mclk_index);

#endif /* _MEDIA_RKCAM_SENSOR_ADAPTER_H */
