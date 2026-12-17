// SPDX-License-Identifier: GPL-2.0
/*
 * GPADC driver for Allwinner D1, T113-S3, R329, A523 and A733.
 * Copyright (c) 2023 Maksim Kiselev <bigunclemax@gmail.com>
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/reset.h>
#include <linux/slab.h>
#include <linux/sysfs.h>
#include <linux/units.h>

#include <linux/iio/iio.h>

#define SUN20I_GPADC_SR			0x00
#define SUN20I_GPADC_CTRL		0x04
#define SUN20I_GPADC_CS_EN		0x08
#define SUN20I_GPADC_DATA_INTC		0x28
#define SUN20I_GPADC_DATA_INTS		0x38
#define SUN20I_GPADC_CH_DATA(ch)		(0x80 + (ch) * 4)

#define SUN20I_GPADC_AUTOCALI		BIT(23)
#define SUN20I_GPADC_ENABLE		BIT(16)
#define SUN20I_GPADC_DATA_MASK		GENMASK(11, 0)
#define SUN20I_GPADC_MAX_CHANNELS	16
#define A733_GPADC_MAX_CHANNELS		7
#define A733_GPADC_CLOCK_RATE		(24 * HZ_PER_MHZ)
/* A733 UM 18.12.8.1: 50 kHz sample divider and 2 us acquisition at 24 MHz. */
#define A733_GPADC_SAMPLE_RATE		0x01df002f

struct sun20i_gpadc_variant {
	unsigned int max_channels;
	bool a733;
};

struct sun20i_gpadc_iio {
	void __iomem *regs;
	struct reset_control *reset;
	struct completion completion;
	struct mutex lock;
	const struct sun20i_gpadc_variant *variant;
	const char **labels;
	int irq;
	bool reset_failed;
};

static void a733_gpadc_init(struct sun20i_gpadc_iio *info)
{
	writel(SUN20I_GPADC_AUTOCALI, info->regs + SUN20I_GPADC_CTRL);
	writel(0, info->regs + SUN20I_GPADC_DATA_INTC);
	writel(0, info->regs + SUN20I_GPADC_CS_EN);
	writel(A733_GPADC_SAMPLE_RATE, info->regs + SUN20I_GPADC_SR);
	writel(GENMASK(A733_GPADC_MAX_CHANNELS - 1, 0),
	       info->regs + SUN20I_GPADC_DATA_INTS);
}

static int a733_gpadc_read(struct sun20i_gpadc_iio *info, unsigned int ch, int *val)
{
	void __iomem *regs = info->regs;
	u32 active = BIT(ch);
	u32 status;
	int ret;

	if (info->reset_failed)
		return -EIO;

	/* Clear old pending status before arming this single conversion. */
	writel(active, regs + SUN20I_GPADC_DATA_INTS);
	writel(active, regs + SUN20I_GPADC_CS_EN);
	writel(SUN20I_GPADC_AUTOCALI | SUN20I_GPADC_ENABLE, regs + SUN20I_GPADC_CTRL);

	ret = readl_poll_timeout(regs + SUN20I_GPADC_DATA_INTS, status,
				  status & active, 10, 10000);
	if (!ret)
		*val = readl(regs + SUN20I_GPADC_CH_DATA(ch)) & SUN20I_GPADC_DATA_MASK;

	writel(SUN20I_GPADC_AUTOCALI, regs + SUN20I_GPADC_CTRL);
	writel(0, regs + SUN20I_GPADC_CS_EN);
	writel(active, regs + SUN20I_GPADC_DATA_INTS);
	readl(regs + SUN20I_GPADC_DATA_INTS);

	if (ret) {
		/* Drain a timed-out conversion before a new read of this channel. */
		info->reset_failed = reset_control_reset(info->reset) != 0;
		if (!info->reset_failed)
			a733_gpadc_init(info);
	}

	return ret ?: IIO_VAL_INT;
}

static int sun20i_gpadc_adc_read(struct sun20i_gpadc_iio *info,
				 unsigned int ch, int *val)
{
	int ret = IIO_VAL_INT;

	if (info->reset_failed)
		return -EIO;

	writel(BIT(ch), info->regs + SUN20I_GPADC_DATA_INTS);
	reinit_completion(&info->completion);

	writel(BIT(ch), info->regs + SUN20I_GPADC_CS_EN);
	writel(BIT(ch), info->regs + SUN20I_GPADC_DATA_INTC);
	writel(SUN20I_GPADC_AUTOCALI | SUN20I_GPADC_ENABLE,
	       info->regs + SUN20I_GPADC_CTRL);

	if (wait_for_completion_timeout(&info->completion, msecs_to_jiffies(10)))
		*val = readl(info->regs + SUN20I_GPADC_CH_DATA(ch)) & SUN20I_GPADC_DATA_MASK;
	else
		ret = -ETIMEDOUT;

	writel(0, info->regs + SUN20I_GPADC_DATA_INTC);
	writel(SUN20I_GPADC_AUTOCALI, info->regs + SUN20I_GPADC_CTRL);
	writel(0, info->regs + SUN20I_GPADC_CS_EN);
	readl(info->regs + SUN20I_GPADC_CS_EN);
	synchronize_irq(info->irq);
	if (ret < 0)
		info->reset_failed = reset_control_reset(info->reset) != 0;

	return ret;
}

static int sun20i_gpadc_read_raw(struct iio_dev *indio_dev,
				 const struct iio_chan_spec *chan, int *val,
				 int *val2, long mask)
{
	struct sun20i_gpadc_iio *info = iio_priv(indio_dev);
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		mutex_lock(&info->lock);
		if (info->variant->a733)
			ret = a733_gpadc_read(info, chan->channel, val);
		else
			ret = sun20i_gpadc_adc_read(info, chan->channel, val);
		mutex_unlock(&info->lock);
		return ret;
	case IIO_CHAN_INFO_SCALE:
		*val = 1800;
		*val2 = 12;
		return IIO_VAL_FRACTIONAL_LOG2;
	default:
		return -EINVAL;
	}
}

static int sun20i_gpadc_read_label(struct iio_dev *indio_dev,
				  const struct iio_chan_spec *chan, char *buf)
{
	struct sun20i_gpadc_iio *info = iio_priv(indio_dev);
	const char *label = info->labels[chan->channel];

	if (label)
		return sysfs_emit(buf, "%s\n", label);

	return sysfs_emit(buf, "voltage%d\n", chan->channel);
}

static irqreturn_t sun20i_gpadc_irq_handler(int irq, void *data)
{
	struct sun20i_gpadc_iio *info = data;
	u32 pending;

	pending = readl(info->regs + SUN20I_GPADC_DATA_INTS) &
		  readl(info->regs + SUN20I_GPADC_DATA_INTC);
	if (!pending)
		return IRQ_NONE;

	writel(pending, info->regs + SUN20I_GPADC_DATA_INTS);
	complete(&info->completion);

	return IRQ_HANDLED;
}

static int sun20i_gpadc_fwnode_xlate(struct iio_dev *indio_dev,
				    const struct fwnode_reference_args *iiospec)
{
	unsigned int i;

	if (iiospec->nargs != 1)
		return -EINVAL;

	for (i = 0; i < indio_dev->num_channels; i++)
		if (indio_dev->channels[i].channel == iiospec->args[0])
			return i;

	return -EINVAL;
}

static const struct iio_info sun20i_gpadc_iio_info = {
	.read_raw = sun20i_gpadc_read_raw,
	.read_label = sun20i_gpadc_read_label,
	.fwnode_xlate = sun20i_gpadc_fwnode_xlate,
};

struct sun20i_gpadc_clocks {
	struct clk_bulk_data *clks;
	int count;
};

static void sun20i_gpadc_disable_clocks(void *data)
{
	struct sun20i_gpadc_clocks *clocks = data;

	clk_bulk_disable_unprepare(clocks->count, clocks->clks);
}

static int sun20i_gpadc_enable_clocks(struct device *dev, bool a733)
{
	struct sun20i_gpadc_clocks *clocks;
	struct clk *mod;
	int ret;

	clocks = devm_kzalloc(dev, sizeof(*clocks), GFP_KERNEL);
	if (!clocks)
		return -ENOMEM;

	clocks->count = devm_clk_bulk_get_all(dev, &clocks->clks);
	if (clocks->count < 0)
		return clocks->count;
	if (!clocks->count)
		return -EINVAL;

	if (a733) {
		mod = devm_clk_get(dev, "mod");
		if (IS_ERR(mod))
			return PTR_ERR(mod);
		if (clk_get_rate(mod) != A733_GPADC_CLOCK_RATE)
			return -EINVAL;
	}

	ret = clk_bulk_prepare_enable(clocks->count, clocks->clks);
	if (ret)
		return ret;

	return devm_add_action_or_reset(dev, sun20i_gpadc_disable_clocks, clocks);
}

static void sun20i_gpadc_reset_assert(void *data)
{
	reset_control_assert(data);
}

static const struct iio_chan_spec sun20i_gpadc_chan_template = {
	.type = IIO_VOLTAGE,
	.indexed = 1,
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),
};

static int sun20i_gpadc_alloc_channels(struct iio_dev *indio_dev, struct device *dev)
{
	struct sun20i_gpadc_iio *info = iio_priv(indio_dev);
	unsigned int limit = info->variant->max_channels;
	struct fwnode_handle *child;
	struct iio_chan_spec *channels;
	unsigned long seen = 0;
	unsigned int count = 0;
	const char *label;
	u32 index;
	int ret;

	channels = devm_kcalloc(dev, limit, sizeof(*channels), GFP_KERNEL);
	info->labels = devm_kcalloc(dev, limit, sizeof(*info->labels), GFP_KERNEL);
	if (!channels || !info->labels)
		return -ENOMEM;

	device_for_each_child_node(dev, child) {
		if (!fwnode_device_is_available(child))
			continue;

		ret = fwnode_property_read_u32(child, "reg", &index);
		if (ret || index >= limit || (seen & BIT(index))) {
			fwnode_handle_put(child);
			return -EINVAL;
		}

		seen |= BIT(index);
		channels[count] = sun20i_gpadc_chan_template;
		channels[count++].channel = index;

		if (!fwnode_property_read_string(child, "label", &label)) {
			info->labels[index] = devm_kstrdup(dev, label, GFP_KERNEL);
			if (!info->labels[index]) {
				fwnode_handle_put(child);
				return -ENOMEM;
			}
		}
	}
	if (!count)
		return -EINVAL;

	indio_dev->channels = channels;
	indio_dev->num_channels = count;

	return 0;
}

static int sun20i_gpadc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sun20i_gpadc_iio *info;
	struct iio_dev *indio_dev;
	int irq, ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*info));
	if (!indio_dev)
		return -ENOMEM;

	info = iio_priv(indio_dev);
	info->variant = device_get_match_data(dev);
	if (!info->variant)
		return -ENODEV;

	mutex_init(&info->lock);
	init_completion(&info->completion);

	ret = sun20i_gpadc_alloc_channels(indio_dev, dev);
	if (ret)
		return dev_err_probe(dev, ret, "invalid ADC channel description\n");

	indio_dev->info = &sun20i_gpadc_iio_info;
	indio_dev->name = "sun20i-gpadc";
	indio_dev->modes = INDIO_DIRECT_MODE;

	info->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(info->regs))
		return PTR_ERR(info->regs);

	ret = sun20i_gpadc_enable_clocks(dev, info->variant->a733);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable ADC clocks\n");

	info->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(info->reset))
		return dev_err_probe(dev, PTR_ERR(info->reset), "failed to get reset\n");

	if (info->variant->a733)
		ret = reset_control_reset(info->reset);
	else
		ret = reset_control_deassert(info->reset);
	if (ret)
		return dev_err_probe(dev, ret, "failed to reset ADC\n");

	ret = devm_add_action_or_reset(dev, sun20i_gpadc_reset_assert, info->reset);
	if (ret)
		return ret;

	if (info->variant->a733) {
		a733_gpadc_init(info);
	} else {
		irq = platform_get_irq(pdev, 0);
		if (irq < 0)
			return irq;

		info->irq = irq;
		ret = devm_request_irq(dev, irq, sun20i_gpadc_irq_handler, 0,
				       dev_name(dev), info);
		if (ret)
			return dev_err_probe(dev, ret, "failed to request IRQ\n");

		writel(SUN20I_GPADC_AUTOCALI, info->regs + SUN20I_GPADC_CTRL);
	}

	return devm_iio_device_register(dev, indio_dev);
}

static const struct sun20i_gpadc_variant sun20i_gpadc_default = {
	.max_channels = SUN20I_GPADC_MAX_CHANNELS,
};

static const struct sun20i_gpadc_variant a733_gpadc = {
	.max_channels = A733_GPADC_MAX_CHANNELS,
	.a733 = true,
};

static const struct of_device_id sun20i_gpadc_of_id[] = {
	{ .compatible = "allwinner,sun20i-d1-gpadc", .data = &sun20i_gpadc_default },
	{ .compatible = "allwinner,sun55i-a523-gpadc", .data = &sun20i_gpadc_default },
	{ .compatible = "allwinner,sun60i-a733-gpadc", .data = &a733_gpadc },
	{ }
};
MODULE_DEVICE_TABLE(of, sun20i_gpadc_of_id);

static struct platform_driver sun20i_gpadc_driver = {
	.driver = {
		.name = "sun20i-gpadc",
		.of_match_table = sun20i_gpadc_of_id,
	},
	.probe = sun20i_gpadc_probe,
};
module_platform_driver(sun20i_gpadc_driver);

MODULE_DESCRIPTION("ADC driver for sunxi platforms");
MODULE_AUTHOR("Maksim Kiselev <bigunclemax@gmail.com>");
MODULE_LICENSE("GPL");
