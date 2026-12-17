// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Allwinner A733 Universal Flash Storage host controller.
 * Based on the A733 BSP UFS driver, Copyright (c) Allwinner Technology.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/slab.h>
#include <ufs/ufshcd.h>
#include <ufs/unipro.h>

#include "ufshcd-pltfrm.h"
#include "ufshci-dwc.h"

#define SUNXI_UFS_CFG			0x200
#define SUNXI_UFS_CLK_GATE		0x204
#define SUNXI_UFS_PPU_ACTIVE		0x32c
#define SUNXI_UFS_SRAM_READY		BIT(24)
#define SUNXI_UFS_SRAM_BYPASS		BIT(20)
#define SUNXI_UFS_SRAM_LOADED		BIT(19)
#define SUNXI_UFS_CFG_FREQ		GENMASK(13, 8)
#define SUNXI_UFS_CFG_19_2MHZ		0x13
#define SUNXI_UFS_REF_SEL		GENMASK(5, 4)
#define SUNXI_UFS_APP_REF_ENABLE	BIT(3)
#define SUNXI_UFS_DEVICE_RESET_N	BIT(2)
#define SUNXI_UFS_REF_FREQ		GENMASK(1, 0)
#define SUNXI_UFS_REF_26MHZ		1
#define SUNXI_UFS_CFG_GATES		GENMASK(17, 16)
#define SUNXI_UFS_KEEP_CLOCKS		(BIT(31) | GENMASK(9, 0))
#define SUNXI_UFS_CARD_IRQS		GENMASK(31, 29)

#define SUNXI_UFS_VS_MPHY_DISABLE	0xd0c1
#define SUNXI_UFS_VS_DEBUG_TIME		0xd0a0
#define SUNXI_UFS_VS_MUX_TIMER		0xd0fb
#define SUNXI_UFS_RXSQ			0x8009
#define SUNXI_UFS_RX_HOLD		0x8013
#define SUNXI_UFS_CB_RATE		0x8114
#define SUNXI_UFS_CB_ADDR_LO		0x8116
#define SUNXI_UFS_CB_ADDR_HI		0x8117
#define SUNXI_UFS_CB_WRITE_LO		0x8118
#define SUNXI_UFS_CB_WRITE_HI		0x8119
#define SUNXI_UFS_CB_READ_LO		0x811a
#define SUNXI_UFS_CB_READ_HI		0x811b
#define SUNXI_UFS_CB_RW			0x811c
#define SUNXI_UFS_CB_CTRL		0x811f
#define SUNXI_UFS_CB_REFCLK		0x8132
#define SUNXI_UFS_COARSE_A		0x814d
#define SUNXI_UFS_COARSE_B		0x814e

#define SUNXI_UFS_RX_LANE_0		4
#define SUNXI_UFS_RX_LANE_1		5
#define SUNXI_UFS_CR_PLL_CAL		0x0020
#define SUNXI_UFS_CR_PLL_COARSE		0x0028
#define SUNXI_UFS_CR_LANES_COARSE	0x7014
#define SUNXI_UFS_CR_SRAM_TEST		0xc002

enum sunxi_ufs_reset {
	SUNXI_UFS_PHY,
	SUNXI_UFS_CORE,
	SUNXI_UFS_AXI,
	SUNXI_UFS_AHB,
	SUNXI_UFS_NUM_RESETS,
};

struct sunxi_ufs {
	struct reset_control_bulk_data resets[SUNXI_UFS_NUM_RESETS];
	u8 pll_a;
	u8 pll_b;
	u8 afe[4];
	u8 hs_rate;
	bool phy_ready;
	bool wrapper_on;
};

struct sunxi_ufs_attr {
	u32 selector;
	u32 value;
};

static int sunxi_ufs_set_attrs(struct ufs_hba *hba,
		const struct sunxi_ufs_attr *attrs, unsigned int count)
{
	int ret;

	for (; count; attrs++, count--) {
		ret = ufshcd_dme_set(hba, attrs->selector, attrs->value);
		if (ret)
			return ret;
	}
	return 0;
}

static int sunxi_ufs_cr_access(struct ufs_hba *hba, u16 address, u16 *value,
			       bool write)
{
	const struct sunxi_ufs_attr select[] = {
		{ UIC_ARG_MIB(SUNXI_UFS_CB_ADDR_LO), address & 0xff },
		{ UIC_ARG_MIB(SUNXI_UFS_CB_ADDR_HI), address >> 8 },
	};
	const struct sunxi_ufs_attr data[] = {
		{ UIC_ARG_MIB(SUNXI_UFS_CB_WRITE_LO), *value & 0xff },
		{ UIC_ARG_MIB(SUNXI_UFS_CB_WRITE_HI), *value >> 8 },
	};
	const struct sunxi_ufs_attr commit[] = {
		{ UIC_ARG_MIB(SUNXI_UFS_CB_RW), write },
		{ UIC_ARG_MIB(VS_MPHYCFGUPDT), 1 },
	};
	u32 lo, hi;
	int ret;

	ret = sunxi_ufs_set_attrs(hba, select, ARRAY_SIZE(select));
	if (ret)
		return ret;
	if (write) {
		ret = sunxi_ufs_set_attrs(hba, data, ARRAY_SIZE(data));
		if (ret)
			return ret;
	}
	ret = sunxi_ufs_set_attrs(hba, commit, ARRAY_SIZE(commit));
	if (ret || write)
		return ret;
	ret = ufshcd_dme_get(hba, UIC_ARG_MIB(SUNXI_UFS_CB_READ_LO), &lo);
	if (ret)
		return ret;
	ret = ufshcd_dme_get(hba, UIC_ARG_MIB(SUNXI_UFS_CB_READ_HI), &hi);
	if (ret)
		return ret;
	*value = ((hi & 0xff) << 8) | (lo & 0xff);
	return 0;
}

static int sunxi_ufs_cr_write(struct ufs_hba *hba, u16 address, u16 value)
{
	return sunxi_ufs_cr_access(hba, address, &value, true);
}

static int sunxi_ufs_calibrate(struct ufs_hba *hba, const struct sunxi_ufs *host)
{
	static const u16 afe_registers[] = { 0x4000, 0x4100, 0x4001, 0x4101 };
	u16 coarse = host->pll_b ?: host->pll_a;
	u16 value = 0;
	unsigned int i;
	int ret;

	ret = sunxi_ufs_cr_access(hba, SUNXI_UFS_CR_SRAM_TEST, &value, false);
	if (ret)
		return ret;
	ret = sunxi_ufs_cr_write(hba, SUNXI_UFS_CR_SRAM_TEST, value);
	if (ret)
		return ret;
	if (coarse) {
		ret = sunxi_ufs_cr_write(hba, SUNXI_UFS_CR_LANES_COARSE, coarse);
		if (ret)
			return ret;
		ret = sunxi_ufs_cr_write(hba, SUNXI_UFS_CR_PLL_COARSE, coarse);
		if (ret)
			return ret;
	}

	ret = sunxi_ufs_cr_write(hba, 0x401c, 0x0004);
	if (ret)
		return ret;
	ret = sunxi_ufs_cr_write(hba, 0x411c, 0x0004);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(host->afe); i++)
		if (!host->afe[i] || host->afe[i] == 0xff)
			break;

	if (i == ARRAY_SIZE(host->afe)) {
		for (i = 0; i < ARRAY_SIZE(afe_registers); i++) {
			ret = sunxi_ufs_cr_write(hba, afe_registers[i], host->afe[i]);
			if (ret)
				return ret;
		}
		ret = sunxi_ufs_cr_write(hba, 0x401e, 0x0a00);
		if (ret)
			return ret;
		ret = sunxi_ufs_cr_write(hba, 0x411e, 0x0a00);
		if (ret)
			return ret;
	}

	if (!coarse)
		return sunxi_ufs_cr_write(hba, SUNXI_UFS_CR_PLL_CAL, 0x0008);
	return 0;
}

static int sunxi_ufs_prepare_phy(struct ufs_hba *hba)
{
	struct sunxi_ufs *host = ufshcd_get_variant(hba);
	const struct sunxi_ufs_attr prepare[] = {
		{ UIC_ARG_MIB(SUNXI_UFS_CB_RATE), host->hs_rate == PA_HS_MODE_B },
		{ UIC_ARG_MIB(SUNXI_UFS_CB_REFCLK), 0x90 },
		{ UIC_ARG_MIB_SEL(SUNXI_UFS_RXSQ, SUNXI_UFS_RX_LANE_0), 1 },
		{ UIC_ARG_MIB_SEL(SUNXI_UFS_RXSQ, SUNXI_UFS_RX_LANE_1), 1 },
		{ UIC_ARG_MIB_SEL(SUNXI_UFS_RX_HOLD, SUNXI_UFS_RX_LANE_0), 2 },
		{ UIC_ARG_MIB_SEL(SUNXI_UFS_RX_HOLD, SUNXI_UFS_RX_LANE_1), 2 },
		{ UIC_ARG_MIB(SUNXI_UFS_COARSE_A), host->pll_a ?: 0x02 },
		{ UIC_ARG_MIB(SUNXI_UFS_COARSE_B), host->pll_b ?: 0x80 },
		{ UIC_ARG_MIB(SUNXI_UFS_CB_CTRL), 1 },
		{ UIC_ARG_MIB(VS_MPHYCFGUPDT), 1 },
	};
	const struct sunxi_ufs_attr activate[] = {
		{ UIC_ARG_MIB(VS_MPHYCFGUPDT), 1 },
		{ UIC_ARG_MIB(SUNXI_UFS_VS_MPHY_DISABLE), 0 },
		{ UIC_ARG_MIB(SUNXI_UFS_VS_DEBUG_TIME), 0x1b },
		{ UIC_ARG_MIB(SUNXI_UFS_VS_MUX_TIMER), 0x0a },
	};
	u32 val;
	int ret;

	if (host->phy_ready)
		return 0;
	ufshcd_writel(hba, DWC_UFS_REG_HCLKDIV_DIV_200, DWC_UFS_REG_HCLKDIV);
	ret = reset_control_assert(host->resets[SUNXI_UFS_PHY].rstc);
	if (ret)
		return ret;
	ufshcd_rmwl(hba, SUNXI_UFS_SRAM_LOADED, 0, SUNXI_UFS_CFG);
	ret = sunxi_ufs_set_attrs(hba, prepare, ARRAY_SIZE(prepare));
	if (ret)
		return ret;
	ret = reset_control_deassert(host->resets[SUNXI_UFS_PHY].rstc);
	if (ret)
		return ret;
	ret = read_poll_timeout(ufshcd_readl, val, val & SUNXI_UFS_SRAM_READY,
				10, 10000, false, hba, SUNXI_UFS_CFG);
	if (ret)
		goto assert_phy;
	ret = sunxi_ufs_calibrate(hba, host);
	if (ret)
		goto assert_phy;
	ufshcd_rmwl(hba, SUNXI_UFS_SRAM_LOADED, SUNXI_UFS_SRAM_LOADED, SUNXI_UFS_CFG);
	ret = sunxi_ufs_set_attrs(hba, activate, ARRAY_SIZE(activate));
	if (ret)
		goto assert_phy;
	host->phy_ready = true;
	return 0;

assert_phy:
	ufshcd_rmwl(hba, SUNXI_UFS_SRAM_LOADED, 0, SUNXI_UFS_CFG);
	if (reset_control_assert(host->resets[SUNXI_UFS_PHY].rstc))
		dev_err(hba->dev, "failed to put M-PHY back in reset\n");
	return ret;
}

static int sunxi_ufs_link_startup(struct ufs_hba *hba,
				 enum ufs_notify_change_status status)
{
	static const struct sunxi_ufs_attr connect[] = {
		{ UIC_ARG_MIB(T_CONNECTIONSTATE), 0 },
		{ UIC_ARG_MIB(T_CPORTFLAGS), 6 },
		{ UIC_ARG_MIB(T_CONNECTIONSTATE), 1 },
	};
	u32 value;
	int ret;

	if (status == PRE_CHANGE)
		return sunxi_ufs_prepare_phy(hba);
	ret = ufshcd_dme_get(hba, UIC_ARG_MIB(VS_POWERSTATE), &value);
	if (ret)
		return ret;
	if (value != UFSHCD_LINK_IS_UP)
		return -ENOLINK;
	ret = sunxi_ufs_set_attrs(hba, connect, ARRAY_SIZE(connect));
	if (ret)
		return ret;
	ret = ufshcd_dme_get(hba, UIC_ARG_MIB(T_CONNECTIONSTATE), &value);
	if (ret)
		return ret;
	if (value != 1)
		return -ENOLINK;
	ufshcd_set_link_active(hba);
	return 0;
}

static int sunxi_ufs_hce_enable(struct ufs_hba *hba,
				 enum ufs_notify_change_status status)
{
	struct sunxi_ufs *host = ufshcd_get_variant(hba);

	if (status == PRE_CHANGE)
		host->phy_ready = false;
	return 0;
}

static int sunxi_ufs_power_mode(struct ufs_hba *hba,
			       enum ufs_notify_change_status status,
			       struct ufs_pa_layer_attr *maximum,
			       struct ufs_pa_layer_attr *requested)
{
	struct sunxi_ufs *host = ufshcd_get_variant(hba);
	struct ufs_dev_params limits;
	int ret;

	if (status != PRE_CHANGE)
		return 0;
	ufshcd_init_pwr_dev_param(&limits);
	limits.hs_rx_gear = UFS_HS_G4;
	limits.hs_tx_gear = UFS_HS_G4;
	limits.hs_rate = host->hs_rate;
	ret = ufshcd_get_pwr_dev_param(&limits, maximum, requested);
	if (ret)
		return ret;
	return ufshcd_dme_configure_adapt(hba, requested->gear_tx, PA_INITIAL_ADAPT);
}

static int sunxi_ufs_device_reset(struct ufs_hba *hba)
{
	ufshcd_rmwl(hba, SUNXI_UFS_DEVICE_RESET_N, 0, SUNXI_UFS_CFG);
	/* Flush the posted write before measuring the minimum pulse. */
	ufshcd_readl(hba, SUNXI_UFS_CFG);
	usleep_range(15, 25);
	ufshcd_rmwl(hba, SUNXI_UFS_DEVICE_RESET_N, SUNXI_UFS_DEVICE_RESET_N, SUNXI_UFS_CFG);
	ufshcd_readl(hba, SUNXI_UFS_CFG);
	usleep_range(15000, 16000);
	return 0;
}

static int sunxi_ufs_wrapper_on(struct ufs_hba *hba)
{
	struct sunxi_ufs *host = ufshcd_get_variant(hba);
	struct reset_control_bulk_data *resets = host->resets;
	u32 mask, config;
	int ret;

	ret = reset_control_bulk_assert(SUNXI_UFS_NUM_RESETS, resets);
	if (ret)
		return ret;
	ret = reset_control_bulk_deassert(2, &resets[SUNXI_UFS_AXI]);
	if (ret)
		return ret;

	mask = SUNXI_UFS_SRAM_BYPASS | SUNXI_UFS_SRAM_LOADED | SUNXI_UFS_CFG_FREQ |
		SUNXI_UFS_REF_SEL | SUNXI_UFS_APP_REF_ENABLE | SUNXI_UFS_REF_FREQ;
	config = FIELD_PREP(SUNXI_UFS_CFG_FREQ, SUNXI_UFS_CFG_19_2MHZ) |
		SUNXI_UFS_APP_REF_ENABLE | FIELD_PREP(SUNXI_UFS_REF_FREQ, SUNXI_UFS_REF_26MHZ);
	ufshcd_rmwl(hba, mask, config, SUNXI_UFS_CFG);
	ufshcd_rmwl(hba, SUNXI_UFS_CFG_GATES, 0, SUNXI_UFS_CLK_GATE);
	ufshcd_rmwl(hba, BIT(0), 0, SUNXI_UFS_PPU_ACTIVE);
	ufshcd_rmwl(hba, SUNXI_UFS_KEEP_CLOCKS, SUNXI_UFS_KEEP_CLOCKS, SUNXI_UFS_CLK_GATE);
	ufshcd_readl(hba, SUNXI_UFS_CLK_GATE);

	ret = reset_control_deassert(resets[SUNXI_UFS_CORE].rstc);
	if (ret) {
		reset_control_bulk_assert(2, &resets[SUNXI_UFS_AXI]);
		return ret;
	}
	ufshcd_rmwl(hba, SUNXI_UFS_CARD_IRQS, 0, REG_INTERRUPT_ENABLE);
	ufshcd_writel(hba, SUNXI_UFS_CARD_IRQS, REG_INTERRUPT_STATUS);
	host->phy_ready = false;
	host->wrapper_on = true;
	return 0;
}

static int sunxi_ufs_wrapper_off(struct ufs_hba *hba)
{
	struct sunxi_ufs *host = ufshcd_get_variant(hba);
	int ret;

	if (!host->wrapper_on)
		return 0;
	ret = reset_control_bulk_assert(SUNXI_UFS_NUM_RESETS, host->resets);
	if (ret)
		return ret;
	host->phy_ready = false;
	host->wrapper_on = false;
	return 0;
}

static int sunxi_ufs_suspend(struct ufs_hba *hba, enum ufs_pm_op pm_op,
			    enum ufs_notify_change_status status)
{
	if (status == POST_CHANGE && ufshcd_is_link_off(hba))
		return sunxi_ufs_wrapper_off(hba);
	return 0;
}

static int sunxi_ufs_resume(struct ufs_hba *hba, enum ufs_pm_op pm_op)
{
	struct sunxi_ufs *host = ufshcd_get_variant(hba);

	if (!host->wrapper_on)
		return sunxi_ufs_wrapper_on(hba);
	return 0;
}

static int sunxi_ufs_read_calibration(struct device *dev, struct sunxi_ufs *host)
{
	struct nvmem_cell *cell;
	u8 *bytes;
	size_t len;

	cell = devm_nvmem_cell_get(dev, "ufs-calibration");
	if (IS_ERR(cell))
		return PTR_ERR(cell);
	bytes = nvmem_cell_read(cell, &len);
	if (IS_ERR(bytes))
		return PTR_ERR(bytes);
	if (len != 8) {
		kfree(bytes);
		return -EINVAL;
	}

	host->pll_a = bytes[6];
	host->pll_b = bytes[7];
	if (host->pll_a < 0x14 || host->pll_a > 0x4b)
		host->pll_a = 0;
	if (host->pll_b < 0x4b || host->pll_b > 0x73)
		host->pll_b = 0;
	host->afe[0] = bytes[2];
	host->afe[1] = bytes[4];
	host->afe[2] = bytes[3];
	host->afe[3] = bytes[5];
	host->hs_rate = !host->pll_b && host->pll_a ? PA_HS_MODE_A : PA_HS_MODE_B;
	kfree(bytes);
	return 0;
}

static int sunxi_ufs_check_clocks(struct device *dev)
{
	static const struct {
		const char *name;
		unsigned long rate;
	} required[] = {
		{ "ref_clk", 26000000 },
		{ "cfg", 19200000 },
		{ "axi", 200000000 },
	};
	struct clk *clk;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(required); i++) {
		clk = devm_clk_get(dev, required[i].name);
		if (IS_ERR(clk))
			return PTR_ERR(clk);
		if (clk_get_rate(clk) != required[i].rate)
			return dev_err_probe(dev, -EINVAL, "unexpected rate for %s\n", required[i].name);
	}
	return 0;
}

static int sunxi_ufs_init(struct ufs_hba *hba)
{
	struct device *dev = hba->dev;
	struct sunxi_ufs *host;
	int ret;

	host = devm_kzalloc(dev, sizeof(*host), GFP_KERNEL);
	if (!host)
		return -ENOMEM;
	ret = sunxi_ufs_check_clocks(dev);
	if (ret)
		return ret;
	ret = sunxi_ufs_read_calibration(dev, host);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read M-PHY calibration\n");
	host->resets[SUNXI_UFS_AHB].id = "ahb";
	host->resets[SUNXI_UFS_AXI].id = "axi";
	host->resets[SUNXI_UFS_CORE].id = "core";
	host->resets[SUNXI_UFS_PHY].id = "phy";
	ret = devm_reset_control_bulk_get_exclusive(dev, SUNXI_UFS_NUM_RESETS, host->resets);
	if (ret)
		return dev_err_probe(dev, ret, "cannot get UFS resets\n");
	ufshcd_set_variant(hba, host);
	ret = sunxi_ufs_wrapper_on(hba);
	if (ret)
		return ret;
	hba->dev_ref_clk_freq = REF_CLK_FREQ_26_MHZ;
	hba->quirks |= UFSHCD_QUIRK_STRICT_VARIANT_SETUP;
	hba->caps |= UFSHCD_CAP_WB_EN;
	hba->spm_lvl = UFS_PM_LVL_5;
	return 0;
}

static void sunxi_ufs_exit(struct ufs_hba *hba)
{
	if (sunxi_ufs_wrapper_off(hba))
		dev_err(hba->dev, "cannot assert UFS resets during teardown\n");
}

static const struct ufs_hba_variant_ops sunxi_ufs_ops = {
	.name = "allwinner-a733-ufs",
	.init = sunxi_ufs_init,
	.exit = sunxi_ufs_exit,
	.hce_enable_notify = sunxi_ufs_hce_enable,
	.link_startup_notify = sunxi_ufs_link_startup,
	.pwr_change_notify = sunxi_ufs_power_mode,
	.device_reset = sunxi_ufs_device_reset,
	.suspend = sunxi_ufs_suspend,
	.resume = sunxi_ufs_resume,
};

static int sunxi_ufs_probe(struct platform_device *pdev)
{
	return ufshcd_pltfrm_init(pdev, &sunxi_ufs_ops);
}

static int sunxi_ufs_remove(struct platform_device *pdev)
{
	struct ufs_hba *hba = platform_get_drvdata(pdev);
	struct device *dev = &pdev->dev;

	pm_runtime_get_sync(dev);
	pm_runtime_disable(dev);
	ufshcd_remove(hba);
	ufshcd_dealloc_host(hba);
	pm_runtime_put_noidle(dev);
	return 0;
}

static const struct of_device_id sunxi_ufs_of_match[] = {
	{ .compatible = "allwinner,sun60i-a733-ufs" },
	{ }
};
MODULE_DEVICE_TABLE(of, sunxi_ufs_of_match);

static const struct dev_pm_ops sunxi_ufs_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(ufshcd_system_suspend, ufshcd_system_resume)
	SET_RUNTIME_PM_OPS(ufshcd_runtime_suspend, ufshcd_runtime_resume, NULL)
	.prepare = ufshcd_suspend_prepare,
	.complete = ufshcd_resume_complete,
};

static struct platform_driver sunxi_ufs_driver = {
	.probe = sunxi_ufs_probe,
	.remove = sunxi_ufs_remove,
	.shutdown = ufshcd_pltfrm_shutdown,
	.driver = {
		.name = "ufs-sunxi",
		.of_match_table = sunxi_ufs_of_match,
		.pm = &sunxi_ufs_pm_ops,
	},
};
module_platform_driver(sunxi_ufs_driver);

MODULE_DESCRIPTION("Allwinner A733 UFS host controller");
MODULE_LICENSE("GPL");
