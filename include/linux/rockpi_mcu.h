// SPDX-License-Identifier: GPL-2.0-only
#ifndef _LINUX_ROCKPI_MCU_H
#define _LINUX_ROCKPI_MCU_H

int rockpi_mcu_screen_power_up(void);
int rockpi_mcu_set_bright(int bright);
int rockpi_mcu_is_connected(void);

#endif /* _LINUX_ROCKPI_MCU_H */
