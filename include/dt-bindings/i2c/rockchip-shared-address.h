/* SPDX-License-Identifier: (GPL-2.0-only OR BSD-2-Clause) */
#ifndef _DT_BINDINGS_ROCKCHIP_SHARED_ADDRESS_H
#define _DT_BINDINGS_ROCKCHIP_SHARED_ADDRESS_H

#ifdef ROCKCHIP_I2C_SHARED_ADDRESSES
#define RK_I2C_ADDRESS_CELLS #address-cells
#define RK_I2C_SIZE_CELLS #size-cells
#define RK_I2C_SHARED_BEGIN(physical) \
	shared-address@physical { \
		compatible = "rockchip,i2c-shared-address"; \
		reg = <0x ## physical>; \
		RK_I2C_ADDRESS_CELLS = <1>; \
		RK_I2C_SIZE_CELLS = <0>;
#define RK_I2C_SHARED_NODE(name, index, address) name@index
#define RK_I2C_SHARED_REG(index, address) index
#define RK_I2C_SHARED_END };
#else
#define RK_I2C_SHARED_BEGIN(address)
#define RK_I2C_SHARED_NODE(name, index, address) name@address
#define RK_I2C_SHARED_REG(index, address) 0x ## address
#define RK_I2C_SHARED_END
#endif

#endif
