/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef RFKILL_RK_GPIO_H
#define RFKILL_RK_GPIO_H

static inline int rfkill_rk_get_gpio(struct device_node *node, const char *name,
				     const char *legacy, enum of_gpio_flags *flags)
{
	if (!of_property_present(node, name))
		name = legacy;

	return of_get_named_gpio_flags(node, name, 0, flags);
}

#endif /* RFKILL_RK_GPIO_H */
