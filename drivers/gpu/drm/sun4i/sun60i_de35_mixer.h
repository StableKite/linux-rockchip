/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef _SUN60I_DE35_MIXER_H_
#define _SUN60I_DE35_MIXER_H_

struct device;
struct drm_device;

int sun60i_de35_bind(struct device *dev, struct drm_device *drm);
void sun60i_de35_unbind(struct device *dev);

#endif
