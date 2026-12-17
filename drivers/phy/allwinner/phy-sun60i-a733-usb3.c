// SPDX-License-Identifier: GPL-2.0-only
/*
 * Allwinner A733 COMB0 USB3 PHY.
 * Copyright (c) 2026 Alastair D'Silva <alastair@d-silva.org>
 *
 * The tuning tables and lane pairing come from the A733 USB3 support
 * series by Alastair D'Silva. COMB0 glue registers are accessed through
 * the SerDes parent so that PCIe and USB share the same register lock.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/usb/typec_mux.h>

#include "phy-sun60i-a733-serdes.h"

#define SERDES_USB3_BGR			0x0008
#define USB3_FALLBACK_CLOCKS		(BIT(21) | BIT(20))
#define USB3_PORT_RESET_N		(BIT(5) | BIT(1) | BIT(0))
#define SERDES_DBG_CTL			0x00f0
#define COMB0_AUTOGATE_DISABLE		BIT(28)
#define COMB0_CTRL0			0x1000
#define COMB0_ORIENTATION		BIT(12)
#define COMB0_LINK_RESET_N		(BIT(8) | BIT(4))
#define COMB0_PHY_RESET_N		BIT(0)
#define COMB0_RESET_N			(COMB0_LINK_RESET_N | COMB0_PHY_RESET_N)
#define COMB0_CTRL1			0x1004
#define COMB0_INTERNAL_REF		(BIT(24) | BIT(20) | BIT(0))
#define COMB0_CTRL2			0x1008
#define COMB0_IDDQ			(BIT(1) | BIT(0))
#define COMB0_CTRL3			0x100c
#define COMB0_LANE_POWER_MASK		GENMASK(9, 4)
#define COMB0_LANE_PLL_ENABLE		BIT(0)
#define COMB0_STATUS			0x1900
#define COMB0_COMMON_READY		BIT(0)
#define SERDES_ISO_CTRL			0x6004
#define USB3_ISO_MASK			0x0ff1
#define USB3_PIPE_CLK_MAP		0x6100
#define USB3_PIPE_RXD_MAP		0x6104
#define USB3_PIPE_MAP_MASK		GENMASK(3, 0)
#define SERDES_TOP_PIPE_MAP		0x6c24
#define SERDES_TOP_PIPE_MASK		GENMASK(15, 0)
#define SERDES_COMB0_SEL		0x6c40
#define SERDES_COMB0_SEL_MASK		GENMASK(3, 0)
#define COMB0_PMA_CMN_CTRL		0xc008
#define COMB0_PMA_CMN_RST_MASK		GENMASK(11, 8)

struct sun60i_usb3_phy {
	struct device *dev;
	struct device *serdes;
	void __iomem *base;
	struct clk *ref;
	struct regulator *supply;
	struct mutex lock;
	enum typec_orientation orientation;
	bool initialized;
	bool ready;
	bool handover;
};

struct sun60i_usb3_reg {
	u16 offset;
	u16 val;
};

/*
 * Vendor BSP Cadence Torrent USB3 PHY tuning sequence:
 * CMN PLL0/1 configuration, lane Tx/Rx equalization, and PMA isolation.
 */
/* Cadence Torrent PHY register offsets */
#define TX_LANE(ln, reg)		(0x4000 + ((ln) << 9) + (reg))
#define RX_LANE(ln, reg)		(0x8000 + ((ln) << 9) + (reg))

#define CMN_SSM_BIAS_TMR                0x0022
#define CMN_PLLSM0_PLLPRE_TMR           0x002a
#define CMN_PLLSM0_PLLLOCK_TMR          0x002c
#define CMN_PLLSM1_PLLPRE_TMR           0x0032
#define CMN_PLLSM1_PLLLOCK_TMR          0x0034
#define CMN_CDIAG_CDB_PWRI_OVRD         0x0041
#define CMN_CDIAG_XCVRC_PWRI_OVRD       0x0047
#define CMN_BGCAL_INIT_TMR              0x0064
#define CMN_BGCAL_ITER_TMR              0x0065
#define CMN_IBCAL_INIT_TMR              0x0074
#define CMN_PLL0_VCOCAL_TCTRL           0x0082
#define CMN_PLL0_VCOCAL_INIT_TMR        0x0084
#define CMN_PLL0_VCOCAL_ITER_TMR        0x0085
#define CMN_PLL0_VCOCAL_REFTIM_START    0x0086
#define CMN_PLL0_VCOCAL_PLLCNT_START    0x0088
#define CMN_PLL0_INTDIV_M0              0x0090
#define CMN_PLL0_FRACDIVL_M0            0x0091
#define CMN_PLL0_FRACDIVH_M0            0x0092
#define CMN_PLL0_HIGH_THR_M0            0x0093
#define CMN_PLL0_DSM_DIAG_M0            0x0094
#define CMN_PLL0_SS_CTRL1_M0            0x0098
#define CMN_PLL0_SS_CTRL2_M0            0x0099
#define CMN_PLL0_SS_CTRL3_M0            0x009a
#define CMN_PLL0_SS_CTRL4_M0            0x009b
#define CMN_PLL0_LOCK_REFCNT_START      0x009c
#define CMN_PLL0_LOCK_PLLCNT_START      0x009e
#define CMN_PLL0_LOCK_PLLCNT_THR        0x009f
#define CMN_PLL1_VCOCAL_TCTRL           0x00c2
#define CMN_PLL1_VCOCAL_INIT_TMR        0x00c4
#define CMN_PLL1_VCOCAL_ITER_TMR        0x00c5
#define CMN_PLL1_VCOCAL_REFTIM_START    0x00c6
#define CMN_PLL1_VCOCAL_PLLCNT_START    0x00c8
#define CMN_PLL1_INTDIV_M0              0x00d0
#define CMN_PLL1_FRACDIVL_M0            0x00d1
#define CMN_PLL1_FRACDIVH_M0            0x00d2
#define CMN_PLL1_HIGH_THR_M0            0x00d3
#define CMN_PLL1_DSM_DIAG_M0            0x00d4
#define CMN_PLL1_SS_CTRL1_M0            0x00d8
#define CMN_PLL1_SS_CTRL2_M0            0x00d9
#define CMN_PLL1_SS_CTRL3_M0            0x00da
#define CMN_PLL1_SS_CTRL4_M0            0x00db
#define CMN_PLL1_LOCK_REFCNT_START      0x00dc
#define CMN_PLL1_LOCK_PLLCNT_START      0x00de
#define CMN_PLL1_LOCK_PLLCNT_THR        0x00df
#define CMN_TXPUCAL_TUNE                0x0103
#define CMN_TXPUCAL_INIT_TMR            0x0104
#define CMN_TXPUCAL_ITER_TMR            0x0105
#define CMN_TXPDCAL_TUNE                0x010b
#define CMN_TXPDCAL_INIT_TMR            0x010c
#define CMN_TXPDCAL_ITER_TMR            0x010d
#define CMN_RXCAL_INIT_TMR              0x0114
#define CMN_RXCAL_ITER_TMR              0x0115
#define CMN_SD_CAL_INIT_TMR             0x0124
#define CMN_SD_CAL_ITER_TMR             0x0125
#define CMN_SD_CAL_REFTIM_START         0x0126
#define CMN_SD_CAL_PLLCNT_START         0x0128
#define CMN_PDIAG_PLL0_CTRL_M0          0x01a0
#define CMN_PDIAG_PLL0_CLK_SEL_M0       0x01a1
#define CMN_PDIAG_PLL0_CP_PADJ_M0       0x01a4
#define CMN_PDIAG_PLL0_CP_IADJ_M0       0x01a5
#define CMN_PDIAG_PLL0_FILT_PADJ_M0     0x01a6
#define CMN_PDIAG_PLL1_CTRL_M0          0x01c0
#define CMN_PDIAG_PLL1_CLK_SEL_M0       0x01c1
#define CMN_PDIAG_PLL1_CP_PADJ_M0       0x01c4
#define CMN_PDIAG_PLL1_CP_IADJ_M0       0x01c5
#define CMN_PDIAG_PLL1_FILT_PADJ_M0     0x01c6

#define TX_TXCC_CTRL                    0x0040
#define TX_TXCC_CPOST_MULT_01           0x004d
#define XCVR_DIAG_PLLDRC_CTRL           0x00e5
#define XCVR_DIAG_HSCLK_SEL             0x00e6
#define XCVR_DIAG_HSCLK_DIV             0x00e7
#define XCVR_DIAG_BIDI_CTRL             0x00ea
#define XCVR_DIAG_PSC_OVRD              0x00eb
#define TX_PSC_A0                       0x0100
#define TX_PSC_A1                       0x0101
#define TX_PSC_A2                       0x0102
#define TX_PSC_A3                       0x0103
#define TX_RCVDET_ST_TMR                0x0123

#define RX_PSC_A0                       0x0000
#define RX_PSC_A1                       0x0001
#define RX_PSC_A2                       0x0002
#define RX_PSC_A3                       0x0003
#define RX_SDCAL0_INIT_TMR              0x0044
#define RX_SDCAL0_ITER_TMR              0x0045
#define RX_SDCAL1_INIT_TMR              0x004c
#define RX_SDCAL1_ITER_TMR              0x004d
#define RX_CDRLF_CNFG                   0x0080
#define RX_CDRLF_CNFG3                  0x0082
#define RX_SIGDET_HL_FILT_TMR           0x0090
#define RX_REE_GCSM1_CTRL               0x0108
#define RX_REE_ATTEN_THR                0x0149
#define RX_REE_TAP1_CLIP                0x0171
#define RX_REE_TAP2TON_CLIP             0x0172
#define RX_REE_SMGM_CTRL1               0x0177
#define RX_REE_SMGM_CTRL2               0x0178
#define RX_DIAG_DFE_AMP_TUNE_2          0x01e2
#define RX_DIAG_DFE_AMP_TUNE_3          0x01e3
#define RX_DIAG_NQST_CTRL               0x01e5
#define RX_DIAG_SIGDET_TUNE             0x01e8
#define RX_DIAG_PI_RATE                 0x01f4
#define RX_DIAG_PI_CAP                  0x01f5
#define RX_DIAG_ACYA                    0x01ff

#define PHY_PMA_ISOLATION_CTRL          0xc010
#define PHY_PMA_ISOLATION_DATA0         0xc011
#define PHY_PMA_ISOLATION_DATA1         0xc018
#define PHY_PMA_ISOLATION_DATA2         0xc01a
#define PHY_PMA_ISOLATION_DATA3         0xc01b
#define PHY_PCS_PLL_RAW_CTRL            0xe003

static const struct sun60i_usb3_reg sun60i_usb3_regs[] = {
	{ CMN_SSM_BIAS_TMR, 0x001a },
	{ CMN_PLLSM0_PLLPRE_TMR, 0x0034 },
	{ CMN_PLLSM0_PLLLOCK_TMR, 0x00da },
	{ CMN_PLLSM1_PLLPRE_TMR, 0x0034 },
	{ CMN_PLLSM1_PLLLOCK_TMR, 0x00da },
	{ CMN_BGCAL_INIT_TMR, 0x0082 },
	{ CMN_BGCAL_ITER_TMR, 0x0082 },
	{ CMN_IBCAL_INIT_TMR, 0x001a },
	{ CMN_TXPUCAL_INIT_TMR, 0x0020 },
	{ CMN_TXPUCAL_ITER_TMR, 0x0007 },
	{ CMN_TXPDCAL_INIT_TMR, 0x0020 },
	{ CMN_TXPDCAL_ITER_TMR, 0x0007 },
	{ CMN_RXCAL_INIT_TMR, 0x030c },
	{ CMN_RXCAL_ITER_TMR, 0x0007 },
	{ CMN_SD_CAL_INIT_TMR, 0x0007 },
	{ CMN_SD_CAL_ITER_TMR, 0x0003 },
	{ CMN_SD_CAL_REFTIM_START, 0x000f },
	{ CMN_SD_CAL_PLLCNT_START, 0x0132 },
	{ RX_LANE(0, RX_SDCAL0_INIT_TMR), 0x001a },
	{ RX_LANE(1, RX_SDCAL0_INIT_TMR), 0x001a },
	{ RX_LANE(2, RX_SDCAL0_INIT_TMR), 0x001a },
	{ RX_LANE(3, RX_SDCAL0_INIT_TMR), 0x001a },
	{ RX_LANE(0, RX_SDCAL0_ITER_TMR), 0x0082 },
	{ RX_LANE(1, RX_SDCAL0_ITER_TMR), 0x0082 },
	{ RX_LANE(2, RX_SDCAL0_ITER_TMR), 0x0082 },
	{ RX_LANE(3, RX_SDCAL0_ITER_TMR), 0x0082 },
	{ RX_LANE(0, RX_SDCAL1_INIT_TMR), 0x001a },
	{ RX_LANE(1, RX_SDCAL1_INIT_TMR), 0x001a },
	{ RX_LANE(2, RX_SDCAL1_INIT_TMR), 0x001a },
	{ RX_LANE(3, RX_SDCAL1_INIT_TMR), 0x001a },
	{ RX_LANE(0, RX_SDCAL1_ITER_TMR), 0x0082 },
	{ RX_LANE(1, RX_SDCAL1_ITER_TMR), 0x0082 },
	{ RX_LANE(2, RX_SDCAL1_ITER_TMR), 0x0082 },
	{ RX_LANE(3, RX_SDCAL1_ITER_TMR), 0x0082 },
	{ TX_LANE(0, TX_RCVDET_ST_TMR), 0x0a28 },
	{ TX_LANE(1, TX_RCVDET_ST_TMR), 0x0a28 },
	{ TX_LANE(2, TX_RCVDET_ST_TMR), 0x0a28 },
	{ TX_LANE(3, TX_RCVDET_ST_TMR), 0x0a28 },
	{ CMN_PDIAG_PLL0_CLK_SEL_M0, 0x8600 },
	{ CMN_PDIAG_PLL1_CLK_SEL_M0, 0x0701 },
	{ TX_LANE(2, XCVR_DIAG_PLLDRC_CTRL), 0x0012 },
	{ TX_LANE(3, XCVR_DIAG_PLLDRC_CTRL), 0x0012 },
	{ TX_LANE(0, XCVR_DIAG_HSCLK_SEL), 0x0000 },
	{ TX_LANE(1, XCVR_DIAG_HSCLK_SEL), 0x0000 },
	{ TX_LANE(0, XCVR_DIAG_HSCLK_DIV), 0x0001 },
	{ TX_LANE(1, XCVR_DIAG_HSCLK_DIV), 0x0001 },
	{ TX_LANE(0, XCVR_DIAG_PLLDRC_CTRL), 0x0012 },
	{ TX_LANE(1, XCVR_DIAG_PLLDRC_CTRL), 0x0012 },
	{ TX_LANE(0, XCVR_DIAG_PLLDRC_CTRL), 0x0041 },
	{ TX_LANE(1, XCVR_DIAG_PLLDRC_CTRL), 0x0041 },
	{ TX_LANE(2, XCVR_DIAG_HSCLK_SEL), 0x0001 },
	{ TX_LANE(3, XCVR_DIAG_HSCLK_SEL), 0x0001 },
	{ TX_LANE(2, XCVR_DIAG_HSCLK_DIV), 0x0001 },
	{ TX_LANE(3, XCVR_DIAG_HSCLK_DIV), 0x0001 },
	{ TX_LANE(2, XCVR_DIAG_PLLDRC_CTRL), 0x0019 },
	{ TX_LANE(3, XCVR_DIAG_PLLDRC_CTRL), 0x0019 },
	{ CMN_PLL0_DSM_DIAG_M0, 0x0004 },
	{ CMN_PLL1_DSM_DIAG_M0, 0x0004 },
	{ CMN_PDIAG_PLL0_CP_PADJ_M0, 0x0509 },
	{ CMN_PDIAG_PLL1_CP_PADJ_M0, 0x0509 },
	{ CMN_PDIAG_PLL0_CP_IADJ_M0, 0x0f00 },
	{ CMN_PDIAG_PLL1_CP_IADJ_M0, 0x0f00 },
	{ CMN_PDIAG_PLL0_FILT_PADJ_M0, 0x0f08 },
	{ CMN_PDIAG_PLL1_FILT_PADJ_M0, 0x0f08 },
	{ CMN_PLL0_INTDIV_M0, 0x0180 },
	{ CMN_PLL1_INTDIV_M0, 0x019f },
	{ CMN_PLL0_FRACDIVL_M0, 0x9d8a },
	{ CMN_PLL1_FRACDIVL_M0, 0x6276 },
	{ CMN_PLL0_FRACDIVH_M0, 0x0002 },
	{ CMN_PLL1_FRACDIVH_M0, 0x0002 },
	{ CMN_PLL0_HIGH_THR_M0, 0x0102 },
	{ CMN_PLL1_HIGH_THR_M0, 0x0116 },
	{ CMN_PDIAG_PLL0_CTRL_M0, 0x0002 },
	{ CMN_PDIAG_PLL1_CTRL_M0, 0x0002 },
	{ CMN_PLL0_SS_CTRL1_M0, 0x0001 },
	{ CMN_PLL1_SS_CTRL1_M0, 0x0002 },
	{ CMN_PLL0_SS_CTRL2_M0, 0x045f },
	{ CMN_PLL1_SS_CTRL2_M0, 0x04c4 },
	{ CMN_PLL0_SS_CTRL3_M0, 0x006b },
	{ CMN_PLL1_SS_CTRL3_M0, 0x006a },
	{ CMN_PLL0_SS_CTRL4_M0, 0x0004 },
	{ CMN_PLL1_SS_CTRL4_M0, 0x0004 },
	{ CMN_PLL0_VCOCAL_INIT_TMR, 0x0104 },
	{ CMN_PLL1_VCOCAL_INIT_TMR, 0x0104 },
	{ CMN_PLL0_VCOCAL_ITER_TMR, 0x0005 },
	{ CMN_PLL1_VCOCAL_ITER_TMR, 0x0005 },
	{ CMN_PLL0_VCOCAL_REFTIM_START, 0x0337 },
	{ CMN_PLL1_VCOCAL_REFTIM_START, 0x0337 },
	{ CMN_PLL0_VCOCAL_PLLCNT_START, 0x0335 },
	{ CMN_PLL1_VCOCAL_PLLCNT_START, 0x0335 },
	{ CMN_PLL0_VCOCAL_TCTRL, 0x0003 },
	{ CMN_PLL1_VCOCAL_TCTRL, 0x0003 },
	{ CMN_PLL0_LOCK_REFCNT_START, 0x00cf },
	{ CMN_PLL1_LOCK_REFCNT_START, 0x00cf },
	{ CMN_PLL0_LOCK_PLLCNT_START, 0x00ce },
	{ CMN_PLL1_LOCK_PLLCNT_START, 0x00ce },
	{ CMN_PLL0_LOCK_PLLCNT_THR, 0x0005 },
	{ CMN_PLL1_LOCK_PLLCNT_THR, 0x0005 },
	{ PHY_PMA_ISOLATION_CTRL, 0x5100 },
	{ PHY_PMA_ISOLATION_DATA0, 0x0100 },
	{ PHY_PMA_ISOLATION_DATA1, 0x0a0a },
	{ PHY_PMA_ISOLATION_DATA2, 0x1000 },
	{ PHY_PMA_ISOLATION_DATA3, 0x0010 },
	{ CMN_CDIAG_CDB_PWRI_OVRD, 0x8200 },
	{ CMN_CDIAG_XCVRC_PWRI_OVRD, 0x8200 },
};

static void sun60i_usb3_write(struct sun60i_usb3_phy *cphy,
					u16 offset, u16 val)
{
	writew(val, cphy->base + (offset << 1));
}

static void sun60i_usb3_config_lanes(struct sun60i_usb3_phy *cphy,
					       unsigned int tx_lane,
					       unsigned int rx_lane,
					       bool active)
{
	sun60i_usb3_write(cphy, TX_LANE(tx_lane, TX_PSC_A0),
				    active ? 0x02ff : 0x00ff);
	sun60i_usb3_write(cphy, TX_LANE(tx_lane, TX_PSC_A1),
				    active ? 0x06af : 0x04af);
	sun60i_usb3_write(cphy, TX_LANE(tx_lane, TX_PSC_A2),
				    active ? 0x06ae : 0x04ae);
	sun60i_usb3_write(cphy, TX_LANE(tx_lane, TX_PSC_A3),
				    active ? 0x06ae : 0x04ae);
	sun60i_usb3_write(cphy, RX_LANE(rx_lane, RX_PSC_A0),
				    active ? 0x0d1d : 0x091d);
	sun60i_usb3_write(cphy, RX_LANE(rx_lane, RX_PSC_A1),
				    active ? 0x0d1d : 0x091d);
	sun60i_usb3_write(cphy, RX_LANE(rx_lane, RX_PSC_A2),
				    active ? 0x0d00 : 0x0900);
	sun60i_usb3_write(cphy, RX_LANE(rx_lane, RX_PSC_A3),
				    active ? 0x0500 : 0x0000);
	sun60i_usb3_write(cphy, TX_LANE(tx_lane, TX_TXCC_CTRL),
				    active ? 0x2a82 : 0x2a84);
	sun60i_usb3_write(cphy, TX_LANE(tx_lane, TX_TXCC_CPOST_MULT_01),
				    active ? 0x0014 : 0x0011);
	sun60i_usb3_write(cphy, RX_LANE(rx_lane, RX_SIGDET_HL_FILT_TMR),
				    active ? 0x0013 : 0x000c);
	sun60i_usb3_write(cphy, RX_LANE(rx_lane, RX_REE_GCSM1_CTRL),
				    active ? 0x0000 : 0x0009);
	sun60i_usb3_write(cphy, RX_LANE(rx_lane, RX_REE_ATTEN_THR),
				    0x0c02);
	sun60i_usb3_write(cphy, RX_LANE(rx_lane, RX_REE_SMGM_CTRL1),
				    active ? 0x0330 : 0x06f6);
	sun60i_usb3_write(cphy, RX_LANE(rx_lane, RX_REE_SMGM_CTRL2),
				    active ? 0x0300 : 0x4606);
	sun60i_usb3_write(cphy, TX_LANE(rx_lane, XCVR_DIAG_PSC_OVRD),
				    active ? 0x0003 : 0x0006);
	sun60i_usb3_write(cphy, RX_LANE(rx_lane, RX_REE_TAP1_CLIP),
				    active ? 0x0019 : 0x0519);
	sun60i_usb3_write(cphy, RX_LANE(rx_lane, RX_REE_TAP2TON_CLIP),
				    active ? 0x0019 : 0x0519);
	sun60i_usb3_write(cphy, RX_LANE(rx_lane, RX_DIAG_SIGDET_TUNE),
				    active ? 0x1004 : 0x1002);
	sun60i_usb3_write(cphy, RX_LANE(rx_lane, RX_DIAG_NQST_CTRL),
				    active ? 0x00f9 : 0x0b98);
	sun60i_usb3_write(cphy, RX_LANE(rx_lane, RX_DIAG_DFE_AMP_TUNE_2),
				    0x0c01);
	sun60i_usb3_write(cphy, RX_LANE(rx_lane, RX_DIAG_DFE_AMP_TUNE_3),
				    active ? 0x0002 : 0x0000);
	sun60i_usb3_write(cphy, RX_LANE(rx_lane, RX_DIAG_PI_CAP),
				    0x0000);
	sun60i_usb3_write(cphy, RX_LANE(rx_lane, RX_DIAG_PI_RATE),
				    active ? 0x0031 : 0x0311);
	sun60i_usb3_write(cphy, RX_LANE(rx_lane, RX_DIAG_ACYA),
				    active ? 0x0001 : 0x0000);
	sun60i_usb3_write(cphy, RX_LANE(tx_lane, RX_DIAG_ACYA),
				    active ? 0x0002 : 0x0000);
	sun60i_usb3_write(cphy, RX_LANE(rx_lane, RX_CDRLF_CNFG),
				    active ? 0x018c : 0x010a);
	sun60i_usb3_write(cphy, RX_LANE(rx_lane, RX_CDRLF_CNFG3),
				    0x0003);
	sun60i_usb3_write(cphy, TX_LANE(tx_lane, XCVR_DIAG_BIDI_CTRL),
				    active ? 0x000f : 0x00ff);
	sun60i_usb3_write(cphy, TX_LANE(rx_lane, XCVR_DIAG_BIDI_CTRL),
				    active ? 0x00f0 : 0x00ff);
}

static void sun60i_usb3_update(struct sun60i_usb3_phy *cphy, u32 reg,
			      u32 mask, u32 val)
{
	sun60i_a733_serdes_update(cphy->serdes, reg, mask, val);
}

/* Leave the controller on its CCU clocks while stopping a combo link. */
static void sun60i_usb3_park(struct sun60i_usb3_phy *cphy)
{
	sun60i_usb3_update(cphy, SERDES_USB3_BGR, USB3_FALLBACK_CLOCKS,
			   USB3_FALLBACK_CLOCKS);
	sun60i_usb3_update(cphy, COMB0_CTRL3,
			   COMB0_LANE_POWER_MASK | COMB0_LANE_PLL_ENABLE, 0);
	sun60i_usb3_update(cphy, COMB0_CTRL0, COMB0_RESET_N, 0);
	sun60i_usb3_update(cphy, COMB0_CTRL2, COMB0_IDDQ, COMB0_IDDQ);
}

static int sun60i_usb3_apply_orientation(struct sun60i_usb3_phy *cphy,
					 enum typec_orientation orientation)
{
	bool reverse = orientation == TYPEC_ORIENTATION_REVERSE;
	void __iomem *pma = cphy->base + (COMB0_PMA_CMN_CTRL << 1);
	u32 val;

	sun60i_usb3_update(cphy, COMB0_CTRL0,
			   COMB0_PHY_RESET_N | COMB0_ORIENTATION,
			   reverse ? COMB0_ORIENTATION : 0);

	sun60i_usb3_config_lanes(cphy, 0, 1, !reverse);
	sun60i_usb3_config_lanes(cphy, 3, 2, reverse);
	sun60i_usb3_write(cphy, PHY_PCS_PLL_RAW_CTRL, 0x0003);
	sun60i_usb3_write(cphy, CMN_TXPUCAL_TUNE, 0x007f);
	sun60i_usb3_write(cphy, CMN_TXPDCAL_TUNE, 0x007f);

	usleep_range(1000, 1500);
	sun60i_usb3_update(cphy, COMB0_CTRL0, COMB0_RESET_N, COMB0_RESET_N);
	usleep_range(1000, 1500);
	sun60i_usb3_update(cphy, COMB0_CTRL3,
			   COMB0_LANE_POWER_MASK | COMB0_LANE_PLL_ENABLE,
			   FIELD_PREP(COMB0_LANE_POWER_MASK, 1) | COMB0_LANE_PLL_ENABLE);

	if (sun60i_a733_serdes_read(cphy->serdes, COMB0_STATUS) & COMB0_COMMON_READY)
		return 0;

	usleep_range(10000, 12000);
	writew(readw(pma) & ~COMB0_PMA_CMN_RST_MASK, pma);

	return read_poll_timeout(sun60i_a733_serdes_read, val,
				 val & COMB0_COMMON_READY, 50, 50000, false,
				 cphy->serdes, COMB0_STATUS);
}

static void sun60i_usb3_handover(struct sun60i_usb3_phy *cphy)
{
	sun60i_usb3_update(cphy, SERDES_USB3_BGR,
			   USB3_FALLBACK_CLOCKS | USB3_PORT_RESET_N, 0);
}

static void sun60i_usb3_setup(struct sun60i_usb3_phy *cphy)
{
	unsigned int i;

	sun60i_usb3_update(cphy, SERDES_USB3_BGR, USB3_FALLBACK_CLOCKS,
			   USB3_FALLBACK_CLOCKS);
	sun60i_usb3_update(cphy, SERDES_DBG_CTL, COMB0_AUTOGATE_DISABLE, 0);
	sun60i_usb3_update(cphy, SERDES_ISO_CTRL, USB3_ISO_MASK, USB3_ISO_MASK);
	sun60i_usb3_update(cphy, USB3_PIPE_CLK_MAP, USB3_PIPE_MAP_MASK, 0);
	sun60i_usb3_update(cphy, USB3_PIPE_RXD_MAP, USB3_PIPE_MAP_MASK, 0);
	sun60i_usb3_update(cphy, SERDES_TOP_PIPE_MAP, SERDES_TOP_PIPE_MASK,
			   SERDES_TOP_PIPE_MASK);
	sun60i_usb3_update(cphy, SERDES_COMB0_SEL, SERDES_COMB0_SEL_MASK, 0);
	sun60i_usb3_update(cphy, COMB0_CTRL0, COMB0_RESET_N, 0);
	sun60i_usb3_update(cphy, COMB0_CTRL2, COMB0_IDDQ, 0);
	sun60i_usb3_update(cphy, COMB0_CTRL1, COMB0_INTERNAL_REF, COMB0_INTERNAL_REF);

	for (i = 0; i < ARRAY_SIZE(sun60i_usb3_regs); i++)
		sun60i_usb3_write(cphy, sun60i_usb3_regs[i].offset, sun60i_usb3_regs[i].val);
}

static int sun60i_usb3_init(struct phy *phy)
{
	struct sun60i_usb3_phy *cphy = phy_get_drvdata(phy);
	int ret;

	mutex_lock(&cphy->lock);
	ret = pm_runtime_resume_and_get(cphy->dev);
	if (ret < 0)
		goto unlock;

	if (cphy->supply) {
		ret = regulator_enable(cphy->supply);
		if (ret)
			goto put_pm;
	}

	ret = clk_prepare_enable(cphy->ref);
	if (ret)
		goto disable_supply;
	if (clk_get_rate(cphy->ref) != 26000000) {
		ret = -EINVAL;
		dev_err(cphy->dev, "COMB0 requires a 26 MHz input clock\n");
		goto disable_clk;
	}

	sun60i_usb3_setup(cphy);
	ret = sun60i_usb3_apply_orientation(cphy, cphy->orientation);
	if (ret) {
		sun60i_usb3_park(cphy);
		goto disable_clk;
	}

	cphy->initialized = true;
	cphy->ready = true;
	goto unlock;

disable_clk:
	clk_disable_unprepare(cphy->ref);
disable_supply:
	if (cphy->supply)
		regulator_disable(cphy->supply);
put_pm:
	pm_runtime_put_sync(cphy->dev);
unlock:
	mutex_unlock(&cphy->lock);
	return ret;
}

static int sun60i_usb3_exit(struct phy *phy)
{
	struct sun60i_usb3_phy *cphy = phy_get_drvdata(phy);

	mutex_lock(&cphy->lock);
	if (cphy->initialized) {
		cphy->initialized = false;
		cphy->ready = false;
		cphy->handover = false;
		sun60i_usb3_park(cphy);
		clk_disable_unprepare(cphy->ref);
		if (cphy->supply)
			regulator_disable(cphy->supply);
		pm_runtime_put_sync(cphy->dev);
	}
	mutex_unlock(&cphy->lock);

	return 0;
}

static int sun60i_usb3_calibrate(struct phy *phy)
{
	struct sun60i_usb3_phy *cphy = phy_get_drvdata(phy);
	int ret = 0;

	mutex_lock(&cphy->lock);
	if (cphy->ready) {
		sun60i_usb3_handover(cphy);
		cphy->handover = true;
	} else {
		ret = -EIO;
	}
	mutex_unlock(&cphy->lock);

	return ret;
}

static const struct phy_ops sun60i_usb3_ops = {
	.init = sun60i_usb3_init,
	.exit = sun60i_usb3_exit,
	.calibrate = sun60i_usb3_calibrate,
	.owner = THIS_MODULE,
};

static int sun60i_usb3_orientation_set(struct typec_switch_dev *sw,
				      enum typec_orientation orientation)
{
	struct sun60i_usb3_phy *cphy = typec_switch_get_drvdata(sw);
	int ret = 0;

	mutex_lock(&cphy->lock);
	if (orientation == TYPEC_ORIENTATION_NONE)
		goto unlock;

	if (cphy->initialized) {
		if (cphy->ready && orientation == cphy->orientation)
			goto unlock;

		if (!cphy->ready)
			sun60i_usb3_setup(cphy);
		ret = sun60i_usb3_apply_orientation(cphy, orientation);
		if (ret) {
			cphy->ready = !sun60i_usb3_apply_orientation(cphy, cphy->orientation);
			if (!cphy->ready)
				sun60i_usb3_park(cphy);
		} else {
			cphy->ready = true;
		}

		if (cphy->ready && cphy->handover)
			sun60i_usb3_handover(cphy);
		if (ret)
			goto unlock;
	}
	cphy->orientation = orientation;
unlock:
	mutex_unlock(&cphy->lock);
	return ret;
}

static void sun60i_usb3_unregister_switch(void *data)
{
	typec_switch_unregister(data);
}

static int sun60i_usb3_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phy_provider *provider;
	struct typec_switch_dev *sw;
	struct sun60i_usb3_phy *cphy;
	struct phy *phy;
	int ret;

	if (!dev->parent ||
	    !of_device_is_compatible(dev->parent->of_node, "allwinner,sun60i-a733-serdes"))
		return -ENODEV;

	cphy = devm_kzalloc(dev, sizeof(*cphy), GFP_KERNEL);
	if (!cphy)
		return -ENOMEM;

	cphy->dev = dev;
	cphy->serdes = dev->parent;
	cphy->orientation = TYPEC_ORIENTATION_NORMAL;
	mutex_init(&cphy->lock);
	cphy->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(cphy->base))
		return PTR_ERR(cphy->base);

	cphy->ref = devm_clk_get(dev, "refclk");
	if (IS_ERR(cphy->ref))
		return dev_err_probe(dev, PTR_ERR(cphy->ref), "failed to get reference clock\n");

	cphy->supply = devm_regulator_get_optional(dev, "vdda");
	if (IS_ERR(cphy->supply)) {
		ret = PTR_ERR(cphy->supply);
		if (ret != -ENODEV)
			return dev_err_probe(dev, ret, "failed to get analog supply\n");
		cphy->supply = NULL;
	}

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	if (of_property_read_bool(dev->of_node, "orientation-switch")) {
		struct typec_switch_desc desc = {
			.fwnode = dev_fwnode(dev),
			.drvdata = cphy,
			.set = sun60i_usb3_orientation_set,
		};

		sw = typec_switch_register(dev, &desc);
		if (IS_ERR(sw))
			return PTR_ERR(sw);
		ret = devm_add_action_or_reset(dev, sun60i_usb3_unregister_switch, sw);
		if (ret)
			return ret;
	}

	phy = devm_phy_create(dev, NULL, &sun60i_usb3_ops);
	if (IS_ERR(phy))
		return PTR_ERR(phy);
	phy_set_drvdata(phy, cphy);

	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id sun60i_usb3_of_match[] = {
	{ .compatible = "allwinner,sun60i-a733-usb3-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, sun60i_usb3_of_match);

static struct platform_driver sun60i_usb3_driver = {
	.probe = sun60i_usb3_probe,
	.driver = {
		.name = "sun60i-a733-usb3-phy",
		.of_match_table = sun60i_usb3_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(sun60i_usb3_driver);

MODULE_DESCRIPTION("Allwinner A733 COMB0 USB3 PHY");
MODULE_LICENSE("GPL");
