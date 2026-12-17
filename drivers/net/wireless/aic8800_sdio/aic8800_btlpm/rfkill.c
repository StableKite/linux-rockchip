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

#include <linux/kernel.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/rfkill.h>
#include <linux/gpio.h>
#include <linux/ioport.h>
#include <linux/clk.h>
#include <linux/of_gpio.h>
#include <linux/version.h>
#include "aic_bsp_export.h"
#include "rfkill.h"

static struct rfkill *bt_rfk;
static const char bt_name[] = "bluetooth";
static DEFINE_MUTEX(bt_power_lock);
static bool bt_powered;

static int bluetooth_set_power(void *data, bool blocked)
{
	int ret;

	mutex_lock(&bt_power_lock);
	ret = aicbsp_set_subsys(AIC_BLUETOOTH,
			       blocked ? AIC_PWR_OFF : AIC_PWR_ON);
	if (ret >= 0) {
		/* The BSP returns the shared radio power state on success. */
		bt_powered = !blocked;
		ret = 0;
	}
	mutex_unlock(&bt_power_lock);
	return ret;
}

static struct rfkill_ops rfkill_bluetooth_ops = {
	.set_block = bluetooth_set_power,
};

int rfkill_bluetooth_init(struct platform_device *pdev)
{

	int rc = 0;

	pr_info("-->%s\n", __func__);
	bt_rfk = rfkill_alloc(bt_name, &pdev->dev, RFKILL_TYPE_BLUETOOTH,
			&rfkill_bluetooth_ops, NULL);
	if (!bt_rfk) {
		rc = -ENOMEM;
		goto err_rfkill_alloc;
	}
	/* userspace cannot take exclusive control */
	rfkill_init_sw_state(bt_rfk, true);
	rc = rfkill_register(bt_rfk);
	if (rc)
		goto err_rfkill_reg;

	pr_info("<--%s\n", __func__);

	return 0;

err_rfkill_reg:
	rfkill_destroy(bt_rfk);
err_rfkill_alloc:
	return rc;
}

int rfkill_bluetooth_remove(struct platform_device *dev)
{
	int ret = 0;

	pr_info("-->%s\n", __func__);
	rfkill_unregister(bt_rfk);
	/* Unregister first so no new rfkill callback can acquire power. */
	if (bt_powered) {
		ret = bluetooth_set_power(NULL, true);
		if (ret)
			dev_warn(&dev->dev, "failed to release Bluetooth power: %d\n", ret);
	}
	rfkill_destroy(bt_rfk);
	bt_rfk = NULL;
	pr_info("<--%s\n", __func__);
	return ret;
}

