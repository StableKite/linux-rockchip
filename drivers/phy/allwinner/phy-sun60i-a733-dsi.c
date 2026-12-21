// SPDX-License-Identifier: GPL-2.0-only
/*
 * Allwinner A733 DSI1 combo PHY, MIPI D-PHY transmit mode.
 * Register settings are based on the Allwinner/Xunlong sun60iw2 PHY.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/slab.h>

#define DPHY_CTL		0x000
#define DPHY_CTL_EN		BIT(0)
#define DPHY_CTL_LANES		GENMASK(5, 4)
#define DPHY_TX_CTL		0x004
#define DPHY_TX_CONT_CLK	BIT(28)
#define DPHY_TX_TIM0		0x010
#define DPHY_TX_TIM0_MASK	(GENMASK(31, 16) | GENMASK(7, 0))
#define DPHY_TX_TIM1		0x014
#define DPHY_TX_TIM2		0x018
#define DPHY_TX_TIM2_MASK	(BIT(28) | GENMASK(23, 0))
#define DPHY_TX_TIM3		0x01c
#define DPHY_TX_TIM4		0x020
#define DPHY_ANA0		0x04c
#define DPHY_ANA0_MASK		(GENMASK(23, 8) | GENMASK(6, 4) | GENMASK(2, 0))
#define DPHY_ANA1		0x050
#define DPHY_ANA1_VTTMODE	BIT(31)
#define DPHY_ANA2		0x054
#define DPHY_ANA2_BIAS_EN	BIT(1)
#define DPHY_ANA2_CLK_EN	BIT(4)
#define DPHY_ANA2_P2S		GENMASK(27, 24)
#define DPHY_ANA3		0x058
#define DPHY_ANA3_LDOS		(GENMASK(23, 22) | BIT(18))
#define DPHY_ANA3_DIV_EN	BIT(24)
#define DPHY_ANA3_CLK_TERM	BIT(25)
#define DPHY_ANA3_DATA_TERM	GENMASK(31, 28)
#define DPHY_ANA4		0x05c
#define DPHY_ANA4_MASK		0xf7f777ffU
#define DPHY_DBG0		0x0e0
#define DPHY_DBG0_PLL_LOCK	BIT(26)
#define DPHY_PLL0		0x104
#define DPHY_PLL0_M1		GENMASK(3, 0)
#define DPHY_PLL0_M0		GENMASK(5, 4)
#define DPHY_PLL0_N		GENMASK(15, 8)
#define DPHY_PLL0_P		GENMASK(19, 16)
#define DPHY_PLL0_ENABLES	GENMASK(22, 20)
#define DPHY_PLL0_M3		GENMASK(27, 24)
#define DPHY_PLL0_M2		GENMASK(29, 28)
#define DPHY_PLL0_UPDATE	BIT(31)
#define DPHY_PLL1		0x108
#define DPHY_PLL1_LOCKDET	BIT(12)
#define DPHY_PLL1_OUTPUTS	GENMASK(22, 21)
#define DPHY_PLL2		0x10c
#define DPHY_PLL2_MODULATION	GENMASK(31, 29)
#define DPHY_COMBO0		0x110
#define DPHY_COMBO0_MASK	GENMASK(5, 0)
#define DPHY_COMBO0_DSI		(BIT(0) | BIT(1) | BIT(3))
#define DPHY_COMBO2		0x118

#define A733_DSI_REF_HZ		24000000UL
#define A733_DSI_PLL_MULT	68
#define A733_DSI_HS_DIV		4
#define A733_DSI_LS_DIV_A	3
#define A733_DSI_LS_DIV_B	8
#define A733_DSI_VCO_HZ		(A733_DSI_REF_HZ * A733_DSI_PLL_MULT)
#define A733_DSI_HS_HZ		(A733_DSI_VCO_HZ / A733_DSI_HS_DIV)
#define A733_DSI_LS_HZ		(A733_DSI_VCO_HZ / A733_DSI_LS_DIV_A / A733_DSI_LS_DIV_B)
#define A733_DSI_PANEL_HS_HZ	409291200UL

struct a733_dsi_phy {
	void __iomem *base;
	struct clk_bulk_data clocks[2];
	struct reset_control *reset;
	bool configured;
};

static void a733_dsi_update(struct a733_dsi_phy *priv, u32 reg, u32 mask, u32 value)
{
	u32 old = readl(priv->base + reg);

	writel((old & ~mask) | value, priv->base + reg);
}

static int a733_dsi_set_mode(struct phy *phy, enum phy_mode mode, int submode)
{
	return mode == PHY_MODE_MIPI_DPHY && !submode ? 0 : -EOPNOTSUPP;
}

static int a733_dsi_configure(struct phy *phy, union phy_configure_opts *opts)
{
	struct a733_dsi_phy *priv = phy_get_drvdata(phy);
	struct phy_configure_opts_mipi_dphy *config = &opts->mipi_dphy;
	int ret;

	ret = phy_mipi_dphy_config_validate(config);
	if (ret)
		return ret;

	/* Accept the vendor mode and its rounded, integer-PLL realization. */
	if (config->lanes != 4 ||
	    (config->hs_clk_rate != A733_DSI_HS_HZ &&
	     DIV_ROUND_CLOSEST(config->hs_clk_rate, 6000) !=
	     DIV_ROUND_CLOSEST(A733_DSI_PANEL_HS_HZ, 6000)))
		return -EINVAL;

	priv->configured = true;
	return 0;
}

static int a733_dsi_enable_pll(struct a733_dsi_phy *priv)
{
	u32 div_mask = DPHY_PLL0_N | DPHY_PLL0_M0 | DPHY_PLL0_M1 |
		       DPHY_PLL0_M2 | DPHY_PLL0_M3 | DPHY_PLL0_P;
	u32 div = FIELD_PREP(DPHY_PLL0_N, A733_DSI_PLL_MULT) |
		  FIELD_PREP(DPHY_PLL0_M1, A733_DSI_HS_DIV - 1) |
		  FIELD_PREP(DPHY_PLL0_M2, A733_DSI_LS_DIV_A - 1) |
		  FIELD_PREP(DPHY_PLL0_M3, A733_DSI_LS_DIV_B - 1);
	u32 status;

	a733_dsi_update(priv, DPHY_PLL0, DPHY_PLL0_UPDATE | div_mask, div);
	a733_dsi_update(priv, DPHY_PLL2, DPHY_PLL2_MODULATION, 0);
	a733_dsi_update(priv, DPHY_PLL1, DPHY_PLL1_LOCKDET, DPHY_PLL1_LOCKDET);
	a733_dsi_update(priv, DPHY_PLL0, DPHY_PLL0_ENABLES | DPHY_PLL0_UPDATE,
			DPHY_PLL0_ENABLES | DPHY_PLL0_UPDATE);

	return readl_poll_timeout(priv->base + DPHY_DBG0, status,
				  status & DPHY_DBG0_PLL_LOCK, 5, 20000);
}

static void a733_dsi_enable_lanes(struct a733_dsi_phy *priv)
{
	/* A733 PHY1 analog trim and timing counts from the vendor four-lane mode. */
	a733_dsi_update(priv, DPHY_TX_TIM0, DPHY_TX_TIM0_MASK, 0x0906000e);
	a733_dsi_update(priv, DPHY_ANA4, DPHY_ANA4_MASK, 0x64b4327f);
	a733_dsi_update(priv, DPHY_ANA2, DPHY_ANA2_BIAS_EN | DPHY_ANA2_CLK_EN,
			DPHY_ANA2_BIAS_EN | DPHY_ANA2_CLK_EN);
	a733_dsi_update(priv, DPHY_ANA3, DPHY_ANA3_LDOS, DPHY_ANA3_LDOS);
	a733_dsi_update(priv, DPHY_ANA0, DPHY_ANA0_MASK, 0x00777777);
	a733_dsi_update(priv, DPHY_COMBO0, DPHY_COMBO0_MASK, DPHY_COMBO0_DSI);
	a733_dsi_update(priv, DPHY_ANA4, BIT(31), BIT(31));
	a733_dsi_update(priv, DPHY_COMBO2, GENMASK(7, 0), 20);
	udelay(1);
	a733_dsi_update(priv, DPHY_ANA3, DPHY_ANA3_DIV_EN | DPHY_ANA3_CLK_TERM,
			DPHY_ANA3_DIV_EN | DPHY_ANA3_CLK_TERM);
	a733_dsi_update(priv, DPHY_ANA1, DPHY_ANA1_VTTMODE, DPHY_ANA1_VTTMODE);
	a733_dsi_update(priv, DPHY_TX_CTL, DPHY_TX_CONT_CLK, DPHY_TX_CONT_CLK);
	writel(0x0a033207, priv->base + DPHY_TX_TIM1);
	a733_dsi_update(priv, DPHY_TX_TIM2, DPHY_TX_TIM2_MASK, 30);
	a733_dsi_update(priv, DPHY_TX_TIM3, GENMASK(19, 0), 0);
	a733_dsi_update(priv, DPHY_TX_TIM4, GENMASK(15, 0), 0x0303);
	a733_dsi_update(priv, DPHY_ANA3, DPHY_ANA3_DATA_TERM, DPHY_ANA3_DATA_TERM);
	a733_dsi_update(priv, DPHY_ANA2, DPHY_ANA2_P2S, DPHY_ANA2_P2S);
	a733_dsi_update(priv, DPHY_CTL, DPHY_CTL_LANES | DPHY_CTL_EN,
			FIELD_PREP(DPHY_CTL_LANES, 3) | DPHY_CTL_EN);
}

static void a733_dsi_disable(struct a733_dsi_phy *priv)
{
	a733_dsi_update(priv, DPHY_CTL, DPHY_CTL_EN, 0);
	a733_dsi_update(priv, DPHY_ANA2, DPHY_ANA2_P2S, 0);
	a733_dsi_update(priv, DPHY_ANA1, DPHY_ANA1_VTTMODE, 0);
	udelay(1);
	a733_dsi_update(priv, DPHY_ANA2, DPHY_ANA2_CLK_EN, 0);
	udelay(1);
	a733_dsi_update(priv, DPHY_ANA3, DPHY_ANA3_DIV_EN, 0);
	udelay(1);
	a733_dsi_update(priv, DPHY_ANA3, DPHY_ANA3_DATA_TERM | DPHY_ANA3_CLK_TERM, 0);
	udelay(1);
	a733_dsi_update(priv, DPHY_ANA3, DPHY_ANA3_LDOS, 0);
	udelay(5);
	a733_dsi_update(priv, DPHY_ANA2, DPHY_ANA2_BIAS_EN, 0);
	a733_dsi_update(priv, DPHY_COMBO0, DPHY_COMBO0_MASK, 0);
	a733_dsi_update(priv, DPHY_ANA4, DPHY_ANA4_MASK, 0);
	a733_dsi_update(priv, DPHY_PLL1, DPHY_PLL1_OUTPUTS | DPHY_PLL1_LOCKDET, 0);
	a733_dsi_update(priv, DPHY_PLL0, DPHY_PLL0_ENABLES | DPHY_PLL0_UPDATE, 0);
	readl(priv->base + DPHY_PLL0);
}

static int a733_dsi_power_on(struct phy *phy)
{
	struct a733_dsi_phy *priv = phy_get_drvdata(phy);
	int ret;

	if (!priv->configured || phy_get_mode(phy) != PHY_MODE_MIPI_DPHY)
		return -EINVAL;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(priv->clocks), priv->clocks);
	if (ret)
		return ret;
	ret = reset_control_deassert(priv->reset);
	if (ret)
		goto disable_bus;

	a733_dsi_enable_lanes(priv);
	ret = a733_dsi_enable_pll(priv);
	if (!ret) {
		a733_dsi_update(priv, DPHY_PLL1, DPHY_PLL1_OUTPUTS, DPHY_PLL1_OUTPUTS);
		return 0;
	}

	a733_dsi_disable(priv);
	reset_control_assert(priv->reset);
disable_bus:
	clk_bulk_disable_unprepare(ARRAY_SIZE(priv->clocks), priv->clocks);
	return ret;
}

static int a733_dsi_power_off(struct phy *phy)
{
	struct a733_dsi_phy *priv = phy_get_drvdata(phy);
	int ret;

	a733_dsi_disable(priv);
	ret = reset_control_assert(priv->reset);
	if (ret)
		return ret;
	clk_bulk_disable_unprepare(ARRAY_SIZE(priv->clocks), priv->clocks);
	return 0;
}

static const struct phy_ops a733_dsi_ops = {
	.set_mode = a733_dsi_set_mode,
	.configure = a733_dsi_configure,
	.power_on = a733_dsi_power_on,
	.power_off = a733_dsi_power_off,
	.owner = THIS_MODULE,
};

static int a733_dsi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_hw_onecell_data *clocks;
	struct phy_provider *provider;
	struct a733_dsi_phy *priv;
	struct phy *phy;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);
	priv->clocks[0].id = "bus";
	priv->clocks[1].id = "ref";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(priv->clocks), priv->clocks);
	if (ret)
		return dev_err_probe(dev, ret, "cannot get PHY clocks\n");
	if (clk_get_rate(priv->clocks[1].clk) != A733_DSI_REF_HZ)
		return dev_err_probe(dev, -EINVAL, "PLL reference must run at 24 MHz\n");
	priv->reset = devm_reset_control_get_shared(dev, NULL);
	if (IS_ERR(priv->reset))
		return dev_err_probe(dev, PTR_ERR(priv->reset), "cannot get DSI1 reset\n");

	/* The PHY owns PLL power. Consumers use these clocks only for their rates. */
	clocks = devm_kzalloc(dev, struct_size(clocks, hws, 2), GFP_KERNEL);
	if (!clocks)
		return -ENOMEM;
	clocks->num = 2;
	clocks->hws[0] = devm_clk_hw_register_fixed_rate(dev, "a733-dsi1-hs", NULL, 0, A733_DSI_HS_HZ);
	if (IS_ERR(clocks->hws[0]))
		return PTR_ERR(clocks->hws[0]);
	clocks->hws[1] = devm_clk_hw_register_fixed_rate(dev, "a733-dsi1-ls", NULL, 0, A733_DSI_LS_HZ);
	if (IS_ERR(clocks->hws[1]))
		return PTR_ERR(clocks->hws[1]);
	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, clocks);
	if (ret)
		return ret;
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	phy = devm_phy_create(dev, NULL, &a733_dsi_ops);
	if (IS_ERR(phy))
		return PTR_ERR(phy);
	phy_set_drvdata(phy, priv);
	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id a733_dsi_match[] = {
	{ .compatible = "allwinner,sun60i-a733-dsi1-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, a733_dsi_match);

static struct platform_driver a733_dsi_driver = {
	.probe = a733_dsi_probe,
	.driver = {
		.name = "phy-sun60i-a733-dsi1",
		.of_match_table = a733_dsi_match,
	},
};
module_platform_driver(a733_dsi_driver);

MODULE_DESCRIPTION("Allwinner A733 DSI1 combo PHY");
MODULE_LICENSE("GPL");
