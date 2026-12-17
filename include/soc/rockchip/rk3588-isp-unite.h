/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _SOC_ROCKCHIP_RK3588_ISP_UNITE_H
#define _SOC_ROCKCHIP_RK3588_ISP_UNITE_H

#include <linux/errno.h>
#include <linux/ioport.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/sizes.h>
#include <linux/string.h>

#define RK3588_ISP_UNITE_BANKS 2
#define RK3588_ISP_UNITE_MMU "rockchip,rk3588-isp-unite-iommu"

struct rk3588_isp_unite_regs {
	struct resource isp[RK3588_ISP_UNITE_BANKS];
	struct resource mmu[RK3588_ISP_UNITE_BANKS];
};

static inline int rk3588_isp_unite_get_bank(struct device_node *node, int index,
					  struct resource *isp_res,
					  struct resource *mmu_res)
{
	resource_size_t start = 0xfdcb0000 + index * SZ_64K;
	struct device_node *isp, *mmu, *peer;
	const char *isp_status, *mmu_status;
	int ret = -EINVAL;

	isp = of_parse_phandle(node, "rockchip,shared-isp", index);
	mmu = of_parse_phandle(node, "rockchip,shared-registers", index);
	if (!isp || !mmu ||
	    !of_device_is_compatible(isp, "rockchip,rk3588-rkisp") ||
	    !of_device_is_compatible(mmu, "rockchip,iommu-v2"))
		goto put_nodes;

	/* The joined device can claim the banks only in the exclusive mode. */
	if (of_property_read_string(isp, "status", &isp_status) ||
	    of_property_read_string(mmu, "status", &mmu_status) ||
	    strcmp(isp_status, "disabled") || strcmp(mmu_status, "disabled")) {
		ret = -EBUSY;
		goto put_nodes;
	}

	if (of_property_count_u32_elems(isp, "iommus") != 1)
		goto put_nodes;
	peer = of_parse_phandle(isp, "iommus", 0);
	if (peer == mmu)
		ret = of_address_to_resource(isp, 0, isp_res);
	of_node_put(peer);
	if (ret)
		goto put_nodes;
	ret = of_address_to_resource(mmu, 0, mmu_res);
	if (ret)
		goto put_nodes;
	if (resource_type(isp_res) != IORESOURCE_MEM ||
	    resource_type(mmu_res) != IORESOURCE_MEM ||
	    isp_res->start != start || resource_size(isp_res) != 0x7f00 ||
	    mmu_res->start != start + 0x7f00 || resource_size(mmu_res) != SZ_256) {
		ret = -EINVAL;
		goto put_nodes;
	}

	isp_res->name = NULL;
	mmu_res->name = NULL;
put_nodes:
	of_node_put(mmu);
	of_node_put(isp);
	return ret;
}

static inline int rk3588_isp_unite_get_regs(struct device_node *node,
					  struct rk3588_isp_unite_regs *regs)
{
	int i, ret;

	if (!of_device_is_compatible(node, RK3588_ISP_UNITE_MMU) ||
	    of_property_present(node, "reg") ||
	    of_property_count_u32_elems(node, "rockchip,shared-isp") != RK3588_ISP_UNITE_BANKS ||
	    of_property_count_u32_elems(node, "rockchip,shared-registers") != RK3588_ISP_UNITE_BANKS)
		return -EINVAL;

	for (i = 0; i < RK3588_ISP_UNITE_BANKS; i++) {
		ret = rk3588_isp_unite_get_bank(node, i, &regs->isp[i], &regs->mmu[i]);
		if (ret)
			return ret;
	}
	return 0;
}

#endif
