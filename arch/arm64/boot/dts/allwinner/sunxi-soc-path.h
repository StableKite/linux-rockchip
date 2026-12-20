/* SPDX-License-Identifier: (GPL-2.0+ OR MIT) */
#ifndef ALLWINNER_SUNXI_SOC_PATH_H
#define ALLWINNER_SUNXI_SOC_PATH_H

#ifdef SUNXI_LEGACY_SOC_PATH
#define SUNXI_SOC_NODE soc
#define SUNXI_SOC_REF &{/soc}
#define SUNXI_SOC_EMAC1_PATH "/soc/ethernet@5030000"
#else
#define SUNXI_SOC_NODE soc@0
#define SUNXI_SOC_REF &{/soc@0}
#define SUNXI_SOC_EMAC1_PATH "/soc@0/ethernet@5030000"
#endif

#endif
