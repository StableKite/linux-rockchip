/*
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/rfkill.h>
#include <linux/slab.h>
#include "aic_bsp_export.h"
#include "rfkill.h"

struct aic_bt_power {
	struct rfkill *rfkill;
	struct gpio_desc *wake;
	struct mutex lock;
	bool powered;
};

static int bluetooth_set_power(void *data, bool blocked)
{
	struct aic_bt_power *bt = data;
	int ret;

	mutex_lock(&bt->lock);
	if (blocked && bt->wake && bt->powered)
		gpiod_set_value_cansleep(bt->wake, 0);

	ret = aicbsp_set_subsys(AIC_BLUETOOTH,
			       blocked ? AIC_PWR_OFF : AIC_PWR_ON);
	if (ret >= 0) {
		/* The BSP returns the shared radio power state on success. */
		bt->powered = !blocked;
		ret = 0;
	}
	/* Keep the UART awake while Bluetooth is powered, including a failed block. */
	if (bt->wake && bt->powered)
		gpiod_set_value_cansleep(bt->wake, 1);
	mutex_unlock(&bt->lock);
	return ret;
}

static struct rfkill_ops rfkill_bluetooth_ops = {
	.set_block = bluetooth_set_power,
};

int rfkill_bluetooth_init(struct platform_device *pdev)
{
	struct aic_bt_power *bt;
	int ret;

	bt = devm_kzalloc(&pdev->dev, sizeof(*bt), GFP_KERNEL);
	if (!bt)
		return -ENOMEM;

	if (pdev->dev.of_node) {
		bt->wake = devm_gpiod_get(&pdev->dev, "device-wake", GPIOD_OUT_LOW);
		if (IS_ERR(bt->wake))
			return dev_err_probe(&pdev->dev, PTR_ERR(bt->wake),
					     "failed to get Bluetooth wake GPIO\n");
	}

	mutex_init(&bt->lock);
	bt->rfkill = rfkill_alloc("bluetooth", &pdev->dev, RFKILL_TYPE_BLUETOOTH,
				  &rfkill_bluetooth_ops, bt);
	if (!bt->rfkill)
		return -ENOMEM;

	rfkill_init_sw_state(bt->rfkill, true);
	ret = rfkill_register(bt->rfkill);
	if (ret) {
		rfkill_destroy(bt->rfkill);
		return ret;
	}
	platform_set_drvdata(pdev, bt);
	return 0;
}

int rfkill_bluetooth_remove(struct platform_device *dev)
{
	struct aic_bt_power *bt = platform_get_drvdata(dev);
	int ret = 0;

	rfkill_unregister(bt->rfkill);
	/* Unregister first so no new rfkill callback can acquire power. */
	if (bt->powered) {
		ret = bluetooth_set_power(bt, true);
		if (ret)
			dev_warn(&dev->dev, "failed to release Bluetooth power: %d\n", ret);
	}
	rfkill_destroy(bt->rfkill);
	return ret;
}
