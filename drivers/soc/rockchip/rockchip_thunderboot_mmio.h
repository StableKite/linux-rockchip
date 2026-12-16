/* SPDX-License-Identifier: GPL-2.0+ */
#ifndef ROCKCHIP_THUNDERBOOT_MMIO_H
#define ROCKCHIP_THUNDERBOOT_MMIO_H

#include <linux/errno.h>
#include <linux/ioport.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>

static inline int rk_tb_controller_resource(struct platform_device *pdev,
					    const char *compatible,
					    struct resource *res)
{
	struct device_node *node = pdev->dev.of_node, *controller;
	struct resource *direct;
	int ret;

	if (!of_property_present(node, "rockchip,boot-controller")) {
		direct = platform_get_resource(pdev, IORESOURCE_MEM, 0);
		if (!direct)
			return -ENODEV;
		*res = *direct;
		return 0;
	}

	if (of_property_present(node, "reg") ||
	    of_property_count_u32_elems(node, "rockchip,boot-controller") != 1)
		return -EINVAL;

	controller = of_parse_phandle(node, "rockchip,boot-controller", 0);
	if (!controller)
		return -ENODEV;

	ret = of_device_is_compatible(controller, compatible) ?
		of_address_to_resource(controller, 0, res) : -EINVAL;
	of_node_put(controller);
	if (ret)
		return ret;

	if (resource_type(res) != IORESOURCE_MEM || res->end < res->start ||
	    resource_size(res) != SZ_16K)
		return -EINVAL;

	/* The early driver uses the translated aperture without owning the OF node. */
	res->name = NULL;
	return 0;
}

#endif
