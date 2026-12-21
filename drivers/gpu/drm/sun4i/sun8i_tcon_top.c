// SPDX-License-Identifier: GPL-2.0+
/* Copyright (c) 2018 Jernej Skrabec <jernej.skrabec@siol.net> */


#include <linux/bitfield.h>
#include <linux/component.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of_device.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

#include <dt-bindings/clock/sun8i-tcon-top.h>

#include "sun8i_tcon_top.h"

struct sun8i_tcon_top_quirks {
	bool has_tcon_tv1;
	bool has_dsi;
	u8 tcon_tv1_gate;
	/*
	 * DE-to-TCON routing is handled in DE3.5 TOP; pre-route TCON_TV0
	 * to HDMI and clear TVE mode in TCON_TOP_TCON_TV_SETUP_REG.
	 */
	bool no_de_mux;
	bool a733_lcd1;
};

#define A733_TCON_TOP0_CLK_SRC_REG		0x0c
#define A733_TCON_TOP0_LCD1_DISPLL		BIT(1)
#define A733_TCON_TOP0_PHY1_DISPLL		BIT(5)
#define A733_TCON_TOP0_DE0_PORT			GENMASK(3, 0)
#define A733_TCON_TOP0_DE1_PORT			GENMASK(7, 4)

static void sun60i_a733_tcon_top0_setup(struct sun8i_tcon_top *top)
{
	u32 ports = readl(top->regs + TCON_TOP_PORT_SEL_REG);
	u32 clocks = readl(top->regs + A733_TCON_TOP0_CLK_SRC_REG);

	/* Route DE0 to LCD1, preserving the previous DE0 destination for DE1. */
	if (FIELD_GET(A733_TCON_TOP0_DE1_PORT, ports) == 1) {
		u32 old_de0 = FIELD_GET(A733_TCON_TOP0_DE0_PORT, ports);

		ports &= ~A733_TCON_TOP0_DE1_PORT;
		ports |= FIELD_PREP(A733_TCON_TOP0_DE1_PORT, old_de0);
	}
	ports &= ~A733_TCON_TOP0_DE0_PORT;
	ports |= FIELD_PREP(A733_TCON_TOP0_DE0_PORT, 1);
	writel(ports, top->regs + TCON_TOP_PORT_SEL_REG);
	writel(clocks | A733_TCON_TOP0_LCD1_DISPLL | A733_TCON_TOP0_PHY1_DISPLL,
	       top->regs + A733_TCON_TOP0_CLK_SRC_REG);
}

static bool sun8i_tcon_top_node_is_tcon_top(struct device_node *node)
{
	return !!of_match_node(sun8i_tcon_top_of_table, node);
}

int sun8i_tcon_top_set_hdmi_src(struct device *dev, int tcon)
{
	struct sun8i_tcon_top *tcon_top = dev_get_drvdata(dev);
	unsigned long flags;
	u32 val;

	if (!sun8i_tcon_top_node_is_tcon_top(dev->of_node)) {
		dev_err(dev, "Device is not TCON TOP!\n");
		return -EINVAL;
	}
	if (tcon_top->a733_lcd1)
		return -EINVAL;

	if (tcon < 2 || tcon > 3) {
		dev_err(dev, "TCON index must be 2 or 3!\n");
		return -EINVAL;
	}

	spin_lock_irqsave(&tcon_top->reg_lock, flags);

	val = readl(tcon_top->regs + TCON_TOP_GATE_SRC_REG);
	val &= ~TCON_TOP_HDMI_SRC_MSK;
	val |= FIELD_PREP(TCON_TOP_HDMI_SRC_MSK, tcon - 1);
	writel(val, tcon_top->regs + TCON_TOP_GATE_SRC_REG);

	spin_unlock_irqrestore(&tcon_top->reg_lock, flags);

	return 0;
}
EXPORT_SYMBOL(sun8i_tcon_top_set_hdmi_src);

int sun8i_tcon_top_de_config(struct device *dev, int mixer, int tcon)
{
	struct sun8i_tcon_top *tcon_top = dev_get_drvdata(dev);
	unsigned long flags;
	u32 reg;

	if (!sun8i_tcon_top_node_is_tcon_top(dev->of_node)) {
		dev_err(dev, "Device is not TCON TOP!\n");
		return -EINVAL;
	}

	if (tcon_top->no_de_mux)
		return 0;

	if (mixer > 1) {
		dev_err(dev, "Mixer index is too high!\n");
		return -EINVAL;
	}

	if (tcon > 3) {
		dev_err(dev, "TCON index is too high!\n");
		return -EINVAL;
	}

	spin_lock_irqsave(&tcon_top->reg_lock, flags);

	reg = readl(tcon_top->regs + TCON_TOP_PORT_SEL_REG);
	if (mixer == 0) {
		reg &= ~TCON_TOP_PORT_DE0_MSK;
		reg |= FIELD_PREP(TCON_TOP_PORT_DE0_MSK, tcon);
	} else {
		reg &= ~TCON_TOP_PORT_DE1_MSK;
		reg |= FIELD_PREP(TCON_TOP_PORT_DE1_MSK, tcon);
	}
	writel(reg, tcon_top->regs + TCON_TOP_PORT_SEL_REG);

	spin_unlock_irqrestore(&tcon_top->reg_lock, flags);

	return 0;
}
EXPORT_SYMBOL(sun8i_tcon_top_de_config);


static struct clk_hw *sun8i_tcon_top_register_gate(struct device *dev,
						   const char *parent,
						   void __iomem *regs,
						   spinlock_t *lock,
						   u8 bit, int name_index)
{
	const char *clk_name, *parent_name;
	int ret, index;

	index = of_property_match_string(dev->of_node, "clock-names", parent);
	if (index < 0)
		return ERR_PTR(index);

	parent_name = of_clk_get_parent_name(dev->of_node, index);

	ret = of_property_read_string_index(dev->of_node,
					    "clock-output-names", name_index,
					    &clk_name);
	if (ret)
		return ERR_PTR(ret);

	return clk_hw_register_gate(dev, clk_name, parent_name,
				    CLK_SET_RATE_PARENT,
				    regs + TCON_TOP_GATE_SRC_REG,
				    bit, 0, lock);
};

/* H616 has one TV encoder, fed by TV TCON0 on the CVBS pipeline. */
static bool sun50i_h616_tv0_uses_tve0(struct device_node *node)
{
	struct device_node *tcon, *encoder;
	bool cvbs = false;

	tcon = of_graph_get_remote_node(node, 1, 2);
	if (!tcon)
		return false;
	encoder = of_graph_get_remote_node(tcon, 1, -1);
	if (encoder)
		cvbs = of_device_is_compatible(encoder, "allwinner,sun50i-h616-tv-encoder");
	of_node_put(encoder);
	of_node_put(tcon);
	return cvbs;
}

static int sun8i_tcon_top_bind(struct device *dev, struct device *master,
			       void *data)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct clk_hw_onecell_data *clk_data;
	struct sun8i_tcon_top *tcon_top;
	const struct sun8i_tcon_top_quirks *quirks;
	const char *tv0_parent = "tcon-tv0";
	void __iomem *regs;
	int ret, i;

	quirks = of_device_get_match_data(&pdev->dev);

	tcon_top = devm_kzalloc(dev, sizeof(*tcon_top), GFP_KERNEL);
	if (!tcon_top)
		return -ENOMEM;

	clk_data = devm_kzalloc(dev, struct_size(clk_data, hws, CLK_NUM),
				GFP_KERNEL);
	if (!clk_data)
		return -ENOMEM;
	tcon_top->clk_data = clk_data;
	tcon_top->no_de_mux = quirks->no_de_mux;
	tcon_top->a733_lcd1 = quirks->a733_lcd1;

	spin_lock_init(&tcon_top->reg_lock);

	if (quirks->no_de_mux)
		tcon_top->rst = devm_reset_control_array_get_exclusive(dev);
	else
		tcon_top->rst = devm_reset_control_get(dev, NULL);
	if (IS_ERR(tcon_top->rst)) {
		dev_err(dev, "Couldn't get our reset line\n");
		return PTR_ERR(tcon_top->rst);
	}

	tcon_top->bus = devm_clk_get(dev, "bus");
	if (IS_ERR(tcon_top->bus)) {
		dev_err(dev, "Couldn't get the bus clock\n");
		return PTR_ERR(tcon_top->bus);
	}

	if (quirks->no_de_mux) {
		tcon_top->ahb = devm_clk_get(dev, "ahb");
		if (IS_ERR(tcon_top->ahb))
			return PTR_ERR(tcon_top->ahb);
	}

	regs = devm_platform_ioremap_resource(pdev, 0);
	tcon_top->regs = regs;
	if (IS_ERR(regs))
		return PTR_ERR(regs);

	if (quirks->no_de_mux) {
		pm_runtime_enable(dev);
		ret = pm_runtime_resume_and_get(dev);
		if (ret < 0)
			goto err_pm_disable;
	}

	ret = reset_control_deassert(tcon_top->rst);
	if (ret) {
		dev_err(dev, "Could not deassert ctrl reset control\n");
		goto err_pm_put;
	}

	ret = clk_prepare_enable(tcon_top->ahb);
	if (ret)
		goto err_assert_reset;

	ret = clk_prepare_enable(tcon_top->bus);
	if (ret) {
		dev_err(dev, "Could not enable bus clock\n");
		goto err_disable_ahb;
	}

	if (quirks->a733_lcd1) {
		sun60i_a733_tcon_top0_setup(tcon_top);
	} else if (quirks->no_de_mux) {
		writel(readl(regs + TCON_TOP_TCON_TV_SETUP_REG) &
		       ~TCON_TOP_TV_SETUP_TVE_MODE,
		       regs + TCON_TOP_TCON_TV_SETUP_REG);
		/* Pre-route TCON TV0 for CPU access to the HDMI controller. */
		writel(FIELD_PREP(TCON_TOP_HDMI_SRC_MSK, 1),
		       regs + TCON_TOP_GATE_SRC_REG);
	} else {
		/* Clear reset defaults before configuring the legacy mux. */
		writel(0, regs + TCON_TOP_PORT_SEL_REG);
		writel(0, regs + TCON_TOP_GATE_SRC_REG);
	}

	if (of_device_is_compatible(dev->of_node, "allwinner,sun50i-h616-tcon-top")) {
		u32 val = readl(regs + TCON_TOP_TV_SETUP_REG);

		val &= ~TCON_TOP_TV0_SRC_TVE0;
		if (sun50i_h616_tv0_uses_tve0(dev->of_node)) {
			val |= TCON_TOP_TV0_SRC_TVE0;
			tv0_parent = "tve0";
		}
		writel(val, regs + TCON_TOP_TV_SETUP_REG);
	}

	i = 0;
	if (!quirks->a733_lcd1)
		clk_data->hws[CLK_TCON_TOP_TV0] =
			sun8i_tcon_top_register_gate(dev, tv0_parent, regs,
						     &tcon_top->reg_lock,
						     TCON_TOP_TCON_TV0_GATE, i++);

	if (quirks->has_tcon_tv1)
		clk_data->hws[CLK_TCON_TOP_TV1] =
			sun8i_tcon_top_register_gate(dev, "tcon-tv1", regs,
						     &tcon_top->reg_lock,
						     quirks->tcon_tv1_gate, i++);

	if (quirks->has_dsi)
		clk_data->hws[CLK_TCON_TOP_DSI] =
			sun8i_tcon_top_register_gate(dev, "dsi", regs,
						     &tcon_top->reg_lock,
						     quirks->a733_lcd1 ? TCON_TOP_A733_DSI1_GATE :
						     TCON_TOP_TCON_DSI_GATE, i++);

	for (i = 0; i < CLK_NUM; i++)
		if (IS_ERR(clk_data->hws[i])) {
			ret = PTR_ERR(clk_data->hws[i]);
			goto err_unregister_gates;
		}

	clk_data->num = CLK_NUM;

	ret = of_clk_add_hw_provider(dev->of_node, of_clk_hw_onecell_get,
				     clk_data);
	if (ret)
		goto err_unregister_gates;

	dev_set_drvdata(dev, tcon_top);

	return 0;

err_unregister_gates:
	for (i = 0; i < CLK_NUM; i++)
		if (!IS_ERR_OR_NULL(clk_data->hws[i]))
			clk_hw_unregister_gate(clk_data->hws[i]);
	clk_disable_unprepare(tcon_top->bus);
err_disable_ahb:
	clk_disable_unprepare(tcon_top->ahb);
err_assert_reset:
	reset_control_assert(tcon_top->rst);
err_pm_put:
	if (quirks->no_de_mux)
		pm_runtime_put_sync(dev);
err_pm_disable:
	if (quirks->no_de_mux)
		pm_runtime_disable(dev);

	return ret;
}

static void sun8i_tcon_top_unbind(struct device *dev, struct device *master,
				  void *data)
{
	struct sun8i_tcon_top *tcon_top = dev_get_drvdata(dev);
	struct clk_hw_onecell_data *clk_data = tcon_top->clk_data;
	int i;

	of_clk_del_provider(dev->of_node);
	for (i = 0; i < CLK_NUM; i++)
		if (clk_data->hws[i])
			clk_hw_unregister_gate(clk_data->hws[i]);

	clk_disable_unprepare(tcon_top->bus);
	clk_disable_unprepare(tcon_top->ahb);
	reset_control_assert(tcon_top->rst);
	if (tcon_top->no_de_mux) {
		pm_runtime_put_sync(dev);
		pm_runtime_disable(dev);
	}
}

static const struct component_ops sun8i_tcon_top_ops = {
	.bind	= sun8i_tcon_top_bind,
	.unbind	= sun8i_tcon_top_unbind,
};

static int sun8i_tcon_top_probe(struct platform_device *pdev)
{
	return component_add(&pdev->dev, &sun8i_tcon_top_ops);
}

static int sun8i_tcon_top_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &sun8i_tcon_top_ops);

	return 0;
}

static const struct sun8i_tcon_top_quirks sun8i_r40_tcon_top_quirks = {
	.has_tcon_tv1	= true,
	.has_dsi	= true,
	.tcon_tv1_gate	= TCON_TOP_R40_TCON_TV1_GATE,
};

static const struct sun8i_tcon_top_quirks sun20i_d1_tcon_top_quirks = {
	.has_dsi	= true,
};

static const struct sun8i_tcon_top_quirks sun50i_h6_tcon_top_quirks = {
	/* Nothing special */
};

static const struct sun8i_tcon_top_quirks sun50i_h616_tcon_top_quirks = {
	.has_tcon_tv1	= true,
	.tcon_tv1_gate	= TCON_TOP_H616_TCON_TV1_GATE,
};

static const struct sun8i_tcon_top_quirks sun60i_a733_tcon_top_quirks = {
	.no_de_mux	= true,
};

static const struct sun8i_tcon_top_quirks sun60i_a733_tcon_top0_quirks = {
	.no_de_mux	= true,
	.has_dsi	= true,
	.a733_lcd1	= true,
};

/* sun4i_drv uses this list to check if a device node is a TCON TOP */
const struct of_device_id sun8i_tcon_top_of_table[] = {
	{
		.compatible = "allwinner,sun8i-r40-tcon-top",
		.data = &sun8i_r40_tcon_top_quirks
	},
	{
		.compatible = "allwinner,sun20i-d1-tcon-top",
		.data = &sun20i_d1_tcon_top_quirks
	},
	{
		.compatible = "allwinner,sun50i-h6-tcon-top",
		.data = &sun50i_h6_tcon_top_quirks
	},
	{
		.compatible = "allwinner,sun50i-h616-tcon-top",
		.data = &sun50i_h616_tcon_top_quirks,
	},
	{
		.compatible = "allwinner,sun60i-a733-tcon-top",
		.data = &sun60i_a733_tcon_top_quirks
	},
	{
		.compatible = "allwinner,sun60i-a733-tcon-top0",
		.data = &sun60i_a733_tcon_top0_quirks,
	},
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sun8i_tcon_top_of_table);
EXPORT_SYMBOL(sun8i_tcon_top_of_table);

static struct platform_driver sun8i_tcon_top_platform_driver = {
	.probe		= sun8i_tcon_top_probe,
	.remove		= sun8i_tcon_top_remove,
	.driver		= {
		.name		= "sun8i-tcon-top",
		.of_match_table	= sun8i_tcon_top_of_table,
	},
};
module_platform_driver(sun8i_tcon_top_platform_driver);

MODULE_AUTHOR("Jernej Skrabec <jernej.skrabec@siol.net>");
MODULE_DESCRIPTION("Allwinner R40 TCON TOP driver");
MODULE_LICENSE("GPL");
