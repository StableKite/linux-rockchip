#include <linux/module.h>
#include <linux/inetdevice.h>
#include <linux/errno.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/version.h>
#include <linux/platform_device.h>
#include "lpm.h"
#include "rfkill.h"

#define DRV_CONFIG_FW_NAME    "fw.bin"
#define DRV_DESCRIPTION       "AIC BLUETOOTH"
#define DRV_COPYRIGHT         "Copyright(c) 2015-2020 AICSemi"
#define DRV_AUTHOR            "AICSemi"
#define DRV_VERS_MOD          "1.0"

static struct platform_device *aicbt_pdev;

static const struct of_device_id aicbt_of_match[] = {
	{ .compatible = "xunlong,orangepi-zero3w-bt-wake" },
	{}
};
MODULE_DEVICE_TABLE(of, aicbt_of_match);

static struct platform_driver aicbt_driver = {
	.probe = rfkill_bluetooth_init,
	.remove = rfkill_bluetooth_remove,
	.driver = {
		.name = "aic_bt",
		.of_match_table = aicbt_of_match,
	},
};

static int __init aic_bluetooth_mod_init(void)
{
	struct device_node *np;
	int ret;

	np = of_find_matching_node(NULL, aicbt_of_match);
	if (np) {
		of_node_put(np);
		return platform_driver_register(&aicbt_driver);
	}

	aicbt_pdev = platform_device_register_simple("aic-bt", PLATFORM_DEVID_NONE, NULL, 0);
	if (IS_ERR(aicbt_pdev)) {
		ret = PTR_ERR(aicbt_pdev);
		pr_err("register platform device failed: %d\n", ret);
		return ret;
	}

	ret = rfkill_bluetooth_init(aicbt_pdev);
	if (ret) {
		pr_err("rfkill init fail\n");
		goto err_device;
	}
#if defined(ANDROID_PLATFORM) && !defined(CONFIG_PLATFORM_ROCKCHIP) && !defined(CONFIG_PLATFORM_ROCKCHIP2)
	ret = bluesleep_init(aicbt_pdev);
	if (ret) {
		pr_err("bluesleep init fail\n");
		goto err_rfkill;
	}
#endif

	return 0;

#if defined(ANDROID_PLATFORM) && !defined(CONFIG_PLATFORM_ROCKCHIP) && !defined(CONFIG_PLATFORM_ROCKCHIP2)
err_rfkill:
	rfkill_bluetooth_remove(aicbt_pdev);
#endif
err_device:
	platform_device_unregister(aicbt_pdev);
	return ret;
}

static void __exit aic_bluetooth_mod_exit(void)
{
	if (!aicbt_pdev) {
		platform_driver_unregister(&aicbt_driver);
		return;
	}

#if defined(ANDROID_PLATFORM) && !defined(CONFIG_PLATFORM_ROCKCHIP) && !defined(CONFIG_PLATFORM_ROCKCHIP2)
	bluesleep_exit(aicbt_pdev);
#endif
	rfkill_bluetooth_remove(aicbt_pdev);
	platform_device_unregister(aicbt_pdev);
}

module_init(aic_bluetooth_mod_init);
module_exit(aic_bluetooth_mod_exit);

MODULE_DESCRIPTION(DRV_DESCRIPTION);
MODULE_VERSION(DRV_VERS_MOD);
MODULE_AUTHOR(DRV_COPYRIGHT " " DRV_AUTHOR);
MODULE_LICENSE("GPL");
