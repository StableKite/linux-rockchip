// SPDX-License-Identifier: GPL-2.0-only
/*
 * Allwinner H616 Audio Hub, APBIF1 playback to the internal HDMI I2S1.
 * Register and PCM lane assignments follow the H616 manual and Allwinner BSP.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <sound/dmaengine_pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#define AHUB_CTL		0x000
#define AHUB_HDMI_SOURCE	BIT(4)
#define AHUB_RST		0x008
#define AHUB_GAT		0x00c
#define AHUB_APBIF1		BIT(30)
#define AHUB_I2S1		BIT(22)

#define AHUB_TX_CTL		0x040
#define AHUB_TX_WIDTH		GENMASK(18, 16)
#define AHUB_TX_CHANNELS	GENMASK(11, 8)
#define AHUB_TX_START		BIT(4)
#define AHUB_TX_IRQ_CTL		0x044
#define AHUB_TX_DRQ		BIT(3)
#define AHUB_TX_STATUS		0x048
#define AHUB_TX_OVERFLOW	BIT(2)
#define AHUB_TX_EMPTY		BIT(0)
#define AHUB_FIFO_CTL		0x050
#define AHUB_FIFO_FLUSH		BIT(12)
#define AHUB_FIFO_LEVEL		GENMASK(9, 4)
#define AHUB_FIFO_LSB		BIT(0)
#define AHUB_FIFO		0x060
#define AHUB_FIFO_COUNT		0x064

#define AHUB_I2S_CTL		0x300
#define AHUB_I2S_CLK_OUT	BIT(18)
#define AHUB_I2S_SDO_MASK	GENMASK(11, 8)
#define AHUB_I2S_MUTE		BIT(6)
#define AHUB_I2S_MODE		GENMASK(5, 4)
#define AHUB_I2S_TX		BIT(2)
#define AHUB_I2S_ENABLE		BIT(0)
#define AHUB_I2S_FMT0		0x304
#define AHUB_LRCK_PERIOD	GENMASK(17, 8)
#define AHUB_SAMPLE_WIDTH	GENMASK(6, 4)
#define AHUB_SLOT_WIDTH		GENMASK(2, 0)
#define AHUB_I2S_FMT1		0x308
#define AHUB_I2S_CLKD		0x30c
#define AHUB_BCLK_DIV		GENMASK(7, 4)
#define AHUB_I2S_INPUT		0x320
#define AHUB_I2S_CHCFG		0x324
#define AHUB_I2S_TX_CHANS	GENMASK(3, 0)
#define AHUB_I2S_OUT_SLOT(n)	(0x330 + (n) * 0x10)
#define AHUB_I2S_OUT_MAP(n)	(0x334 + (n) * 0x10)
#define AHUB_I2S_OFFSET		BIT(20)
#define AHUB_I2S_STEREO		(BIT(16) | GENMASK(1, 0))
#define AHUB_WIDTH_16		3
#define AHUB_WIDTH_24		5
#define AHUB_WIDTH_32		7

struct sun50i_ahub {
	struct regmap *map;
	struct reset_control *reset;
	struct clk_bulk_data clocks[2];
	struct snd_dmaengine_dai_dma_data dma;
	unsigned long clock_rate;
	unsigned int divider;
	unsigned int channels;
	unsigned int width;
};

static const unsigned int sun50i_ahub_divisors[] = {
	0, 1, 2, 4, 6, 8, 12, 16, 24, 32, 48, 64, 96, 128, 176, 192,
};

static int sun50i_ahub_clock_config(unsigned int rate, unsigned long *mclk)
{
	unsigned int i, bclk;

	switch (rate) {
	case 44100:
	case 88200:
	case 176400:
		*mclk = 22579200;
		break;
	case 32000:
	case 48000:
	case 96000:
	case 192000:
		*mclk = 24576000;
		break;
	default:
		return -EINVAL;
	}

	/* I2S emits two 32-bit slots on each enabled lane. */
	bclk = 64 * rate;
	for (i = 1; i < ARRAY_SIZE(sun50i_ahub_divisors); i++)
		if (bclk * sun50i_ahub_divisors[i] == *mclk)
			return i;

	return -EINVAL;
}

static void sun50i_ahub_set_params(struct sun50i_ahub *ahub)
{
	static const u8 pcm_map[] = { 0x10, 0x23, 0x54, 0x76 };
	struct regmap *map = ahub->map;
	unsigned int lane, lanes = ahub->channels / 2;

	regmap_write(map, AHUB_TX_CTL, FIELD_PREP(AHUB_TX_WIDTH, ahub->width) |
		     FIELD_PREP(AHUB_TX_CHANNELS, ahub->channels - 1));
	regmap_write(map, AHUB_FIFO_CTL, AHUB_FIFO_LSB | FIELD_PREP(AHUB_FIFO_LEVEL, 0x20));
	regmap_write(map, AHUB_I2S_FMT0, FIELD_PREP(AHUB_LRCK_PERIOD, 31) |
		     FIELD_PREP(AHUB_SAMPLE_WIDTH, ahub->width) |
		     FIELD_PREP(AHUB_SLOT_WIDTH, AHUB_WIDTH_32));
	regmap_write(map, AHUB_I2S_FMT1, 0x30);
	regmap_write(map, AHUB_I2S_CLKD, FIELD_PREP(AHUB_BCLK_DIV, ahub->divider));
	regmap_update_bits(map, AHUB_I2S_CHCFG, AHUB_I2S_TX_CHANS, ahub->channels - 1);

	for (lane = 0; lane < ARRAY_SIZE(pcm_map); lane++) {
		u8 mapping = pcm_map[lane];

		/* In the HDMI 7.1 layout the last lane carries side L/R. */
		if (lanes == 4 && lane >= 2)
			mapping = pcm_map[5 - lane];
		regmap_write(map, AHUB_I2S_OUT_MAP(lane), mapping);
		regmap_write(map, AHUB_I2S_OUT_SLOT(lane),
			     AHUB_I2S_OFFSET | (lane < lanes ? AHUB_I2S_STEREO : 0));
	}
}

static void sun50i_ahub_stop(struct sun50i_ahub *ahub)
{
	struct regmap *map = ahub->map;

	regmap_clear_bits(map, AHUB_TX_IRQ_CTL, AHUB_TX_DRQ);
	regmap_clear_bits(map, AHUB_TX_CTL, AHUB_TX_START);
	regmap_update_bits(map, AHUB_I2S_CTL, AHUB_I2S_MUTE | AHUB_I2S_TX |
			   AHUB_I2S_SDO_MASK, AHUB_I2S_MUTE);
}

static int sun50i_ahub_hw_params(struct snd_pcm_substream *substream,
				struct snd_pcm_hw_params *params, struct snd_soc_dai *dai)
{
	struct sun50i_ahub *ahub = snd_soc_dai_get_drvdata(dai);
	unsigned int width, channels = params_channels(params);
	unsigned long mclk;
	int ret, divider;

	if (channels < 2 || channels > 8 || channels % 2)
		return -EINVAL;

	switch (params_format(params)) {
	case SNDRV_PCM_FORMAT_S16_LE:
		width = AHUB_WIDTH_16;
		break;
	case SNDRV_PCM_FORMAT_S24_LE:
		width = AHUB_WIDTH_24;
		break;
	case SNDRV_PCM_FORMAT_S32_LE:
		width = AHUB_WIDTH_32;
		break;
	default:
		return -EINVAL;
	}

	divider = sun50i_ahub_clock_config(params_rate(params), &mclk);
	if (divider < 0)
		return divider;

	if (ahub->clock_rate && ahub->clock_rate != mclk)
		return -EBUSY;
	if (!ahub->clock_rate) {
		ret = clk_set_rate_exclusive(ahub->clocks[1].clk, mclk);
		if (ret)
			return ret;
		if (clk_get_rate(ahub->clocks[1].clk) != mclk) {
			clk_rate_exclusive_put(ahub->clocks[1].clk);
			return -ERANGE;
		}
		ahub->clock_rate = mclk;
	}

	ahub->divider = divider;
	ahub->channels = channels;
	ahub->width = width;
	ahub->dma.addr_width = width == AHUB_WIDTH_16 ? DMA_SLAVE_BUSWIDTH_2_BYTES :
						      DMA_SLAVE_BUSWIDTH_4_BYTES;
	sun50i_ahub_set_params(ahub);
	return 0;
}

static int sun50i_ahub_hw_free(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	struct sun50i_ahub *ahub = snd_soc_dai_get_drvdata(dai);

	if (ahub->clock_rate) {
		sun50i_ahub_stop(ahub);
		clk_rate_exclusive_put(ahub->clocks[1].clk);
		ahub->clock_rate = 0;
	}
	return 0;
}

static int sun50i_ahub_prepare(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	struct sun50i_ahub *ahub = snd_soc_dai_get_drvdata(dai);

	regmap_set_bits(ahub->map, AHUB_FIFO_CTL, AHUB_FIFO_FLUSH);
	regmap_write(ahub->map, AHUB_TX_STATUS, AHUB_TX_OVERFLOW | AHUB_TX_EMPTY);
	return regmap_write(ahub->map, AHUB_FIFO_COUNT, 0);
}

static int sun50i_ahub_trigger(struct snd_pcm_substream *substream, int cmd,
			       struct snd_soc_dai *dai)
{
	struct sun50i_ahub *ahub = snd_soc_dai_get_drvdata(dai);
	struct regmap *map = ahub->map;
	u32 lanes;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
	case SNDRV_PCM_TRIGGER_RESUME:
		if (!ahub->clock_rate)
			return -EINVAL;
		lanes = BIT(ahub->channels / 2) - 1;
		regmap_update_bits(map, AHUB_I2S_CTL,
				   AHUB_I2S_MUTE | AHUB_I2S_TX | AHUB_I2S_SDO_MASK,
				   AHUB_I2S_TX | FIELD_PREP(AHUB_I2S_SDO_MASK, lanes));
		regmap_set_bits(map, AHUB_TX_CTL, AHUB_TX_START);
		return regmap_set_bits(map, AHUB_TX_IRQ_CTL, AHUB_TX_DRQ);

	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		sun50i_ahub_stop(ahub);
		return 0;
	default:
		return -EINVAL;
	}
}

static int sun50i_ahub_startup(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	int ret;

	ret = snd_pcm_hw_constraint_step(substream->runtime, 0, SNDRV_PCM_HW_PARAM_CHANNELS, 2);
	if (ret)
		return ret;
	return pm_runtime_resume_and_get(dai->dev);
}

static void sun50i_ahub_shutdown(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	sun50i_ahub_hw_free(substream, dai);
	pm_runtime_put_sync(dai->dev);
}

static int sun50i_ahub_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	unsigned int mask = SND_SOC_DAIFMT_FORMAT_MASK | SND_SOC_DAIFMT_INV_MASK |
			    SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK;

	return (fmt & mask) == (SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
				SND_SOC_DAIFMT_BP_FP) ? 0 : -EINVAL;
}

static int sun50i_ahub_dai_probe(struct snd_soc_dai *dai)
{
	struct sun50i_ahub *ahub = snd_soc_dai_get_drvdata(dai);

	snd_soc_dai_init_dma_data(dai, &ahub->dma, NULL);
	return 0;
}

static const struct snd_soc_dai_ops sun50i_ahub_dai_ops = {
	.startup = sun50i_ahub_startup,
	.shutdown = sun50i_ahub_shutdown,
	.set_fmt = sun50i_ahub_set_fmt,
	.hw_params = sun50i_ahub_hw_params,
	.hw_free = sun50i_ahub_hw_free,
	.prepare = sun50i_ahub_prepare,
	.trigger = sun50i_ahub_trigger,
};

static struct snd_soc_dai_driver sun50i_ahub_dai = {
	.name = "h616-hdmi-i2s",
	.probe = sun50i_ahub_dai_probe,
	.playback = {
		.stream_name = "HDMI Playback",
		.channels_min = 2,
		.channels_max = 8,
		.rates = SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000 |
			 SNDRV_PCM_RATE_88200 | SNDRV_PCM_RATE_96000 |
			 SNDRV_PCM_RATE_176400 | SNDRV_PCM_RATE_192000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE |
			   SNDRV_PCM_FMTBIT_S32_LE,
	},
	.ops = &sun50i_ahub_dai_ops,
};

static const struct snd_soc_component_driver sun50i_ahub_component = {
	.name = "sun50i-h616-ahub",
};

static int sun50i_ahub_runtime_resume(struct device *dev)
{
	struct sun50i_ahub *ahub = dev_get_drvdata(dev);
	struct regmap *map = ahub->map;
	int ret;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(ahub->clocks), ahub->clocks);
	if (ret)
		return ret;

	ret = reset_control_deassert(ahub->reset);
	if (ret) {
		clk_bulk_disable_unprepare(ARRAY_SIZE(ahub->clocks), ahub->clocks);
		return ret;
	}

	regmap_set_bits(map, AHUB_RST, AHUB_APBIF1 | AHUB_I2S1);
	regmap_set_bits(map, AHUB_GAT, AHUB_APBIF1 | AHUB_I2S1);
	regmap_set_bits(map, AHUB_CTL, AHUB_HDMI_SOURCE);
	regmap_write(map, AHUB_I2S_INPUT, AHUB_APBIF1);
	regmap_write(map, AHUB_I2S_CTL, AHUB_I2S_CLK_OUT | AHUB_I2S_MUTE |
		     FIELD_PREP(AHUB_I2S_MODE, 1) | AHUB_I2S_ENABLE);
	if (ahub->clock_rate)
		sun50i_ahub_set_params(ahub);
	return 0;
}

static int sun50i_ahub_runtime_suspend(struct device *dev)
{
	struct sun50i_ahub *ahub = dev_get_drvdata(dev);
	int ret;

	sun50i_ahub_stop(ahub);
	ret = reset_control_assert(ahub->reset);
	if (ret)
		return ret;

	clk_bulk_disable_unprepare(ARRAY_SIZE(ahub->clocks), ahub->clocks);
	return 0;
}

static const struct dev_pm_ops sun50i_ahub_pm_ops = {
	SET_RUNTIME_PM_OPS(sun50i_ahub_runtime_suspend, sun50i_ahub_runtime_resume, NULL)
	SET_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
};

static const struct regmap_config sun50i_ahub_regmap = {
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = AHUB_I2S_OUT_MAP(3),
	.use_raw_spinlock = true,
};

static void sun50i_ahub_remove_pm(void *data)
{
	struct device *dev = data;
	struct sun50i_ahub *ahub = dev_get_drvdata(dev);

	pm_runtime_disable(dev);
	if (!pm_runtime_status_suspended(dev))
		sun50i_ahub_runtime_suspend(dev);
	if (ahub->clock_rate)
		clk_rate_exclusive_put(ahub->clocks[1].clk);
}

static int sun50i_ahub_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sun50i_ahub *ahub;
	struct resource *res;
	void __iomem *regs;
	int ret;

	ahub = devm_kzalloc(dev, sizeof(*ahub), GFP_KERNEL);
	if (!ahub)
		return -ENOMEM;

	regs = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(regs))
		return PTR_ERR(regs);
	if (resource_size(res) < AHUB_I2S_OUT_MAP(3) + sizeof(u32))
		return -EINVAL;
	ahub->map = devm_regmap_init_mmio(dev, regs, &sun50i_ahub_regmap);
	if (IS_ERR(ahub->map))
		return PTR_ERR(ahub->map);

	ahub->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(ahub->reset))
		return dev_err_probe(dev, PTR_ERR(ahub->reset), "Failed to get reset\n");

	ahub->clocks[0].id = "bus";
	ahub->clocks[1].id = "mod";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(ahub->clocks), ahub->clocks);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get clocks\n");

	ahub->dma.addr = res->start + AHUB_FIFO;
	ahub->dma.maxburst = 8;
	platform_set_drvdata(pdev, ahub);
	pm_runtime_enable(dev);
	ret = devm_add_action_or_reset(dev, sun50i_ahub_remove_pm, dev);
	if (ret)
		return ret;

	ret = devm_snd_dmaengine_pcm_register(dev, NULL, 0);
	if (ret)
		return ret;
	return devm_snd_soc_register_component(dev, &sun50i_ahub_component, &sun50i_ahub_dai, 1);
}

static const struct of_device_id sun50i_ahub_of_match[] = {
	{ .compatible = "allwinner,sun50i-h616-audio-hub" },
	{ }
};
MODULE_DEVICE_TABLE(of, sun50i_ahub_of_match);

static struct platform_driver sun50i_ahub_driver = {
	.probe = sun50i_ahub_probe,
	.driver = {
		.name = "sun50i-h616-ahub",
		.of_match_table = sun50i_ahub_of_match,
		.pm = &sun50i_ahub_pm_ops,
	},
};
module_platform_driver(sun50i_ahub_driver);

MODULE_DESCRIPTION("Allwinner H616 Audio Hub HDMI playback driver");
MODULE_LICENSE("GPL");
