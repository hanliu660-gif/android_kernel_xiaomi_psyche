// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm PCIe root complex driver
 *
 * Copyright (c) 2014-2015, The Linux Foundation. All rights reserved.
 * Copyright 2015 Linaro Limited.
 *
 * Author: Stanimir Varbanov <svarbanov@mm-sol.com>
 */

#include <linux/clk.h>
#include <linux/crc8.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/limits.h>
#include <linux/init.h>
#include <linux/mhi.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_pci.h>
#include <linux/pci.h>
#include <linux/pci-ecam.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeirq.h>
#include <linux/platform_device.h>
#include <linux/phy/pcie.h>
#include <linux/phy/phy.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/rpmsg.h>
#include <linux/slab.h>
#include <linux/suspend.h>
#include <linux/types.h>
#include <linux/units.h>

#include "../../../soc/qcom/psyche-pcie.h"
#include "../../pci.h"
#include "../pci-host-common.h"
#include "pcie-designware.h"
#include "pcie-qcom-common.h"

/* PARF registers */
#define PARF_SYS_CTRL				0x00
#define PARF_PM_CTRL				0x20
#define PARF_PM_STTS				0x24
#define PM_ENTER_L23				BIT(5)
#define PARF_PCS_DEEMPH				0x34
#define PARF_PCS_SWING				0x38
#define PARF_PHY_CTRL				0x40
#define PARF_PHY_REFCLK				0x4c
#define PARF_CONFIG_BITS			0x50
#define PARF_DBI_BASE_ADDR			0x168
#define PARF_SLV_ADDR_SPACE_SIZE		0x16c
#define PARF_MHI_CLOCK_RESET_CTRL		0x174
#define PARF_AXI_MSTR_WR_ADDR_HALT		0x178
#define PARF_AXI_MSTR_WR_ADDR_HALT_V2		0x1a8
#define PARF_Q2A_FLUSH				0x1ac
#define PARF_LTSSM				0x1b0
#define PARF_SLV_DBI_ELBI			0x1b4
#define PARF_SID_OFFSET				0x234
#define PARF_BDF_TRANSLATE_CFG			0x24c
#define PARF_DBI_BASE_ADDR_V2			0x350
#define PARF_DBI_BASE_ADDR_V2_HI		0x354
#define PARF_SLV_ADDR_SPACE_SIZE_V2		0x358
#define PARF_SLV_ADDR_SPACE_SIZE_V2_HI		0x35c
#define PARF_BLOCK_SLV_AXI_WR_BASE		0x360
#define PARF_BLOCK_SLV_AXI_WR_BASE_HI		0x364
#define PARF_BLOCK_SLV_AXI_WR_LIMIT		0x368
#define PARF_BLOCK_SLV_AXI_WR_LIMIT_HI		0x36c
#define PARF_BLOCK_SLV_AXI_RD_BASE		0x370
#define PARF_BLOCK_SLV_AXI_RD_BASE_HI		0x374
#define PARF_BLOCK_SLV_AXI_RD_LIMIT		0x378
#define PARF_BLOCK_SLV_AXI_RD_LIMIT_HI		0x37c
#define PARF_ECAM_BASE				0x380
#define PARF_ECAM_BASE_HI			0x384
#define PARF_NO_SNOOP_OVERRIDE			0x3d4
#define PARF_ATU_BASE_ADDR			0x634
#define PARF_ATU_BASE_ADDR_HI			0x638
#define PARF_DEVICE_TYPE			0x1000
#define PARF_BDF_TO_SID_TABLE_N			0x2000
#define PARF_BDF_TO_SID_CFG			0x2c00

/* ELBI registers */
#define ELBI_SYS_CTRL				0x04

/* DBI registers */
#define AXI_MSTR_RESP_COMP_CTRL0		0x818
#define AXI_MSTR_RESP_COMP_CTRL1		0x81c

/* MHI registers */
#define PARF_DEBUG_CNT_PM_LINKST_IN_L2		0xc04
#define PARF_DEBUG_CNT_PM_LINKST_IN_L1		0xc0c
#define PARF_DEBUG_CNT_PM_LINKST_IN_L0S		0xc10
#define PARF_DEBUG_CNT_AUX_CLK_IN_L1SUB_L1	0xc84
#define PARF_DEBUG_CNT_AUX_CLK_IN_L1SUB_L2	0xc88

/* PARF_SYS_CTRL register fields */
#define MAC_PHY_POWERDOWN_IN_P2_D_MUX_EN	BIT(29)
#define PCIE_ECAM_BLOCKER_EN			BIT(26)
#define MST_WAKEUP_EN				BIT(13)
#define SLV_WAKEUP_EN				BIT(12)
#define MSTR_ACLK_CGC_DIS			BIT(10)
#define SLV_ACLK_CGC_DIS			BIT(9)
#define CORE_CLK_CGC_DIS			BIT(6)
#define AUX_PWR_DET				BIT(4)
#define L23_CLK_RMV_DIS				BIT(2)
#define L1_CLK_RMV_DIS				BIT(1)

/* PARF_PM_CTRL register fields */
#define REQ_NOT_ENTR_L1				BIT(5)

/* PARF_PCS_DEEMPH register fields */
#define PCS_DEEMPH_TX_DEEMPH_GEN1(x)		FIELD_PREP(GENMASK(21, 16), x)
#define PCS_DEEMPH_TX_DEEMPH_GEN2_3_5DB(x)	FIELD_PREP(GENMASK(13, 8), x)
#define PCS_DEEMPH_TX_DEEMPH_GEN2_6DB(x)	FIELD_PREP(GENMASK(5, 0), x)

/* PARF_PCS_SWING register fields */
#define PCS_SWING_TX_SWING_FULL(x)		FIELD_PREP(GENMASK(14, 8), x)
#define PCS_SWING_TX_SWING_LOW(x)		FIELD_PREP(GENMASK(6, 0), x)

/* PARF_PHY_CTRL register fields */
#define PHY_CTRL_PHY_TX0_TERM_OFFSET_MASK	GENMASK(20, 16)
#define PHY_CTRL_PHY_TX0_TERM_OFFSET(x)		FIELD_PREP(PHY_CTRL_PHY_TX0_TERM_OFFSET_MASK, x)
#define PHY_TEST_PWR_DOWN			BIT(0)

/* PARF_PHY_REFCLK register fields */
#define PHY_REFCLK_SSP_EN			BIT(16)
#define PHY_REFCLK_USE_PAD			BIT(12)

/* PARF_CONFIG_BITS register fields */
#define PHY_RX0_EQ(x)				FIELD_PREP(GENMASK(26, 24), x)

/* PARF_SLV_ADDR_SPACE_SIZE register value */
#define SLV_ADDR_SPACE_SZ			0x80000000

/* PARF_MHI_CLOCK_RESET_CTRL register fields */
#define AHB_CLK_EN				BIT(0)
#define MSTR_AXI_CLK_EN				BIT(1)
#define BYPASS					BIT(4)

/* PARF_AXI_MSTR_WR_ADDR_HALT register fields */
#define EN					BIT(31)

/* PARF_LTSSM register fields */
#define LTSSM_EN				BIT(8)

/* PARF_SLV_DBI_ELBI */
#define SLV_DBI_ELBI_ADDR_BASE			GENMASK(11, 0)

/* PARF_NO_SNOOP_OVERRIDE register fields */
#define WR_NO_SNOOP_OVERRIDE_EN			BIT(1)
#define RD_NO_SNOOP_OVERRIDE_EN			BIT(3)

/* PARF_DEVICE_TYPE register fields */
#define DEVICE_TYPE_RC				0x4

/* PARF_BDF_TO_SID_CFG fields */
#define BDF_TO_SID_BYPASS			BIT(0)

/* ELBI_SYS_CTRL register fields */
#define ELBI_PME_TURN_OFF			BIT(4)
#define ELBI_SYS_CTRL_LT_ENABLE			BIT(0)

/* AXI_MSTR_RESP_COMP_CTRL0 register fields */
#define CFG_REMOTE_RD_REQ_BRIDGE_SIZE_2K	0x4
#define CFG_REMOTE_RD_REQ_BRIDGE_SIZE_4K	0x5

/* AXI_MSTR_RESP_COMP_CTRL1 register fields */
#define CFG_BRIDGE_SB_INIT			BIT(0)

/* PCI_EXP_SLTCAP register fields */
#define PCIE_CAP_SLOT_POWER_LIMIT_VAL		FIELD_PREP(PCI_EXP_SLTCAP_SPLV, 250)
#define PCIE_CAP_SLOT_POWER_LIMIT_SCALE		FIELD_PREP(PCI_EXP_SLTCAP_SPLS, 1)
#define PCIE_CAP_SLOT_VAL			(PCI_EXP_SLTCAP_ABP | \
						PCI_EXP_SLTCAP_PCP | \
						PCI_EXP_SLTCAP_MRLSP | \
						PCI_EXP_SLTCAP_AIP | \
						PCI_EXP_SLTCAP_PIP | \
						PCI_EXP_SLTCAP_HPS | \
						PCI_EXP_SLTCAP_EIP | \
						PCIE_CAP_SLOT_POWER_LIMIT_VAL | \
						PCIE_CAP_SLOT_POWER_LIMIT_SCALE)

#define PERST_DELAY_US				1000

#define QCOM_PCIE_CRC8_POLYNOMIAL		(BIT(2) | BIT(1) | BIT(0))

#define QCOM_PCIE_LINK_SPEED_TO_BW(speed) \
		Mbps_to_icc(PCIE_SPEED2MBS_ENC(pcie_link_speed[speed]))

struct qcom_pcie_resources_1_0_0 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control *core;
	struct regulator *vdda;
};

#define QCOM_PCIE_2_1_0_MAX_RESETS		6
#define QCOM_PCIE_2_1_0_MAX_SUPPLY		3
struct qcom_pcie_resources_2_1_0 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control_bulk_data resets[QCOM_PCIE_2_1_0_MAX_RESETS];
	int num_resets;
	struct regulator_bulk_data supplies[QCOM_PCIE_2_1_0_MAX_SUPPLY];
};

#define QCOM_PCIE_2_3_2_MAX_SUPPLY		2
struct qcom_pcie_resources_2_3_2 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct regulator_bulk_data supplies[QCOM_PCIE_2_3_2_MAX_SUPPLY];
};

#define QCOM_PCIE_2_3_3_MAX_RESETS		7
struct qcom_pcie_resources_2_3_3 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control_bulk_data rst[QCOM_PCIE_2_3_3_MAX_RESETS];
};

#define QCOM_PCIE_2_4_0_MAX_RESETS		12
struct qcom_pcie_resources_2_4_0 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control_bulk_data resets[QCOM_PCIE_2_4_0_MAX_RESETS];
	int num_resets;
};

#define QCOM_PCIE_2_7_0_MAX_SUPPLIES		2
struct qcom_pcie_resources_2_7_0 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct regulator_bulk_data supplies[QCOM_PCIE_2_7_0_MAX_SUPPLIES];
	struct reset_control *rst;
};

struct qcom_pcie_resources_2_9_0 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control *rst;
};

union qcom_pcie_resources {
	struct qcom_pcie_resources_1_0_0 v1_0_0;
	struct qcom_pcie_resources_2_1_0 v2_1_0;
	struct qcom_pcie_resources_2_3_2 v2_3_2;
	struct qcom_pcie_resources_2_3_3 v2_3_3;
	struct qcom_pcie_resources_2_4_0 v2_4_0;
	struct qcom_pcie_resources_2_7_0 v2_7_0;
	struct qcom_pcie_resources_2_9_0 v2_9_0;
};

struct qcom_pcie;

struct qcom_pcie_ops {
	int (*get_resources)(struct qcom_pcie *pcie);
	int (*init)(struct qcom_pcie *pcie);
	int (*post_init)(struct qcom_pcie *pcie);
	void (*host_post_init)(struct qcom_pcie *pcie);
	void (*deinit)(struct qcom_pcie *pcie);
	void (*ltssm_enable)(struct qcom_pcie *pcie);
	int (*config_sid)(struct qcom_pcie *pcie);
};

 /**
  * struct qcom_pcie_cfg - Per SoC config struct
  * @ops: qcom PCIe ops structure
  * @override_no_snoop: Override NO_SNOOP attribute in TLP to enable cache
  * snooping
  * @firmware_managed: Set if the Root Complex is firmware managed
  */
struct qcom_pcie_cfg {
	const struct qcom_pcie_ops *ops;
	bool override_no_snoop;
	bool firmware_managed;
	bool no_l0s;
};

struct qcom_pcie_port {
	struct list_head list;
	struct gpio_desc *reset;
	struct phy *phy;
};

struct qcom_pcie {
	struct dw_pcie *pci;
	void __iomem *parf;			/* DT parf */
	void __iomem *mhi;
	union qcom_pcie_resources res;
	struct icc_path *icc_mem;
	struct icc_path *icc_cpu;
	const struct qcom_pcie_cfg *cfg;
	struct dentry *debugfs;
	struct list_head ports;
	bool suspended;
	struct pci_bus *wifi_bus;
	struct pci_ops *wifi_root_ops;
	struct pci_ops *wifi_child_ops;
	struct gpio_desc *wake_gpio;
	int wake_irq;
	bool wake_registered;
	bool wake_irq_armed;
	bool use_pm_opp;
	bool mission_quiesced;
};

#define to_qcom_pcie(x)		dev_get_drvdata((x)->dev)

static void qcom_perst_assert(struct qcom_pcie *pcie, bool assert)
{
	struct qcom_pcie_port *port;
	int val = assert ? 1 : 0;

	list_for_each_entry(port, &pcie->ports, list)
		gpiod_set_value_cansleep(port->reset, val);

	usleep_range(PERST_DELAY_US, PERST_DELAY_US + 500);
}

static void qcom_ep_reset_assert(struct qcom_pcie *pcie)
{
	qcom_perst_assert(pcie, true);
}

static void qcom_ep_reset_deassert(struct qcom_pcie *pcie)
{
	/* Ensure that PERST has been asserted for at least 100 ms */
	msleep(PCIE_T_PVPERL_MS);
	qcom_perst_assert(pcie, false);
}

static void qcom_pci_config_ecam(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct qcom_pcie *pcie = to_qcom_pcie(pci);
	u64 addr, addr_end;
	u32 val;

	writel_relaxed(lower_32_bits(pci->dbi_phys_addr), pcie->parf + PARF_ECAM_BASE);
	writel_relaxed(upper_32_bits(pci->dbi_phys_addr), pcie->parf + PARF_ECAM_BASE_HI);

	/*
	 * The only device on the root bus is a single Root Port. If we try to
	 * access any devices other than Device/Function 00.0 on Bus 0, the TLP
	 * will go outside of the controller to the PCI bus. But with CFG Shift
	 * Feature (ECAM) enabled in iATU, there is no guarantee that the
	 * response is going to be all F's. Hence, to make sure that the
	 * requester gets all F's response for accesses other than the Root
	 * Port, configure iATU to block the transactions starting from
	 * function 1 of the root bus to the end of the root bus (i.e., from
	 * dbi_base + 4KB to dbi_base + 1MB).
	 */
	addr = pci->dbi_phys_addr + SZ_4K;
	writel_relaxed(lower_32_bits(addr), pcie->parf + PARF_BLOCK_SLV_AXI_WR_BASE);
	writel_relaxed(upper_32_bits(addr), pcie->parf + PARF_BLOCK_SLV_AXI_WR_BASE_HI);

	writel_relaxed(lower_32_bits(addr), pcie->parf + PARF_BLOCK_SLV_AXI_RD_BASE);
	writel_relaxed(upper_32_bits(addr), pcie->parf + PARF_BLOCK_SLV_AXI_RD_BASE_HI);

	addr_end = pci->dbi_phys_addr + SZ_1M - 1;

	writel_relaxed(lower_32_bits(addr_end), pcie->parf + PARF_BLOCK_SLV_AXI_WR_LIMIT);
	writel_relaxed(upper_32_bits(addr_end), pcie->parf + PARF_BLOCK_SLV_AXI_WR_LIMIT_HI);

	writel_relaxed(lower_32_bits(addr_end), pcie->parf + PARF_BLOCK_SLV_AXI_RD_LIMIT);
	writel_relaxed(upper_32_bits(addr_end), pcie->parf + PARF_BLOCK_SLV_AXI_RD_LIMIT_HI);

	val = readl_relaxed(pcie->parf + PARF_SYS_CTRL);
	val |= PCIE_ECAM_BLOCKER_EN;
	writel_relaxed(val, pcie->parf + PARF_SYS_CTRL);
}

static int qcom_pcie_start_link(struct dw_pcie *pci)
{
	struct qcom_pcie *pcie = to_qcom_pcie(pci);

	qcom_pcie_common_set_equalization(pci);

	if (pcie_link_speed[pci->max_link_speed] == PCIE_SPEED_16_0GT)
		qcom_pcie_common_set_16gt_lane_margining(pci);

	/* Enable Link Training state machine */
	if (pcie->cfg->ops->ltssm_enable)
		pcie->cfg->ops->ltssm_enable(pcie);

	return 0;
}

static void qcom_pcie_clear_aspm_l0s(struct dw_pcie *pci)
{
	struct qcom_pcie *pcie = to_qcom_pcie(pci);
	u16 offset;
	u32 val;

	if (!pcie->cfg->no_l0s)
		return;

	offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);

	dw_pcie_dbi_ro_wr_en(pci);

	val = readl(pci->dbi_base + offset + PCI_EXP_LNKCAP);
	val &= ~PCI_EXP_LNKCAP_ASPM_L0S;
	writel(val, pci->dbi_base + offset + PCI_EXP_LNKCAP);

	dw_pcie_dbi_ro_wr_dis(pci);
}

static void qcom_pcie_set_slot_nccs(struct dw_pcie *pci)
{
	u16 offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	u32 val;

	dw_pcie_dbi_ro_wr_en(pci);

	/*
	 * Qcom PCIe Root Ports do not support generating command completion
	 * notifications for the Hot-Plug commands. So set the NCCS field to
	 * avoid waiting for the completions.
	 */
	val = readl(pci->dbi_base + offset + PCI_EXP_SLTCAP);
	val |= PCI_EXP_SLTCAP_NCCS;
	writel(val, pci->dbi_base + offset + PCI_EXP_SLTCAP);

	dw_pcie_dbi_ro_wr_dis(pci);
}

static void qcom_pcie_configure_dbi_base(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;

	if (pci->dbi_phys_addr) {
		/*
		 * PARF_DBI_BASE_ADDR register is in CPU domain and require to
		 * be programmed with CPU physical address.
		 */
		writel(lower_32_bits(pci->dbi_phys_addr), pcie->parf +
							PARF_DBI_BASE_ADDR);
		writel(SLV_ADDR_SPACE_SZ, pcie->parf +
						PARF_SLV_ADDR_SPACE_SIZE);
	}
}

static void qcom_pcie_configure_dbi_atu_base(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;

	if (pci->dbi_phys_addr) {
		/*
		 * PARF_DBI_BASE_ADDR_V2 and PARF_ATU_BASE_ADDR registers are
		 * in CPU domain and require to be programmed with CPU
		 * physical addresses.
		 */
		writel(lower_32_bits(pci->dbi_phys_addr), pcie->parf +
							PARF_DBI_BASE_ADDR_V2);
		writel(upper_32_bits(pci->dbi_phys_addr), pcie->parf +
						PARF_DBI_BASE_ADDR_V2_HI);

		if (pci->atu_phys_addr) {
			writel(lower_32_bits(pci->atu_phys_addr), pcie->parf +
							PARF_ATU_BASE_ADDR);
			writel(upper_32_bits(pci->atu_phys_addr), pcie->parf +
							PARF_ATU_BASE_ADDR_HI);
		}

		writel(0x0, pcie->parf + PARF_SLV_ADDR_SPACE_SIZE_V2);
		writel(SLV_ADDR_SPACE_SZ, pcie->parf +
					PARF_SLV_ADDR_SPACE_SIZE_V2_HI);
	}
}

static void qcom_pcie_2_1_0_ltssm_enable(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	u32 val;

	if (!pci->elbi_base) {
		dev_err(pci->dev, "ELBI is not present\n");
		return;
	}
	/* enable link training */
	val = readl(pci->elbi_base + ELBI_SYS_CTRL);
	val |= ELBI_SYS_CTRL_LT_ENABLE;
	writel(val, pci->elbi_base + ELBI_SYS_CTRL);
}

static int qcom_pcie_get_resources_2_1_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_1_0 *res = &pcie->res.v2_1_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	bool is_apq = of_device_is_compatible(dev->of_node, "qcom,pcie-apq8064");
	int ret;

	res->supplies[0].supply = "vdda";
	res->supplies[1].supply = "vdda_phy";
	res->supplies[2].supply = "vdda_refclk";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(res->supplies),
				      res->supplies);
	if (ret)
		return ret;

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	res->resets[0].id = "pci";
	res->resets[1].id = "axi";
	res->resets[2].id = "ahb";
	res->resets[3].id = "por";
	res->resets[4].id = "phy";
	res->resets[5].id = "ext";

	/* ext is optional on APQ8016 */
	res->num_resets = is_apq ? 5 : 6;
	ret = devm_reset_control_bulk_get_exclusive(dev, res->num_resets, res->resets);
	if (ret < 0)
		return ret;

	return 0;
}

static void qcom_pcie_deinit_2_1_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_1_0 *res = &pcie->res.v2_1_0;

	clk_bulk_disable_unprepare(res->num_clks, res->clks);
	reset_control_bulk_assert(res->num_resets, res->resets);

	writel(1, pcie->parf + PARF_PHY_CTRL);

	regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);
}

static int qcom_pcie_init_2_1_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_1_0 *res = &pcie->res.v2_1_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	/* reset the PCIe interface as uboot can leave it undefined state */
	ret = reset_control_bulk_assert(res->num_resets, res->resets);
	if (ret < 0) {
		dev_err(dev, "cannot assert resets\n");
		return ret;
	}

	ret = regulator_bulk_enable(ARRAY_SIZE(res->supplies), res->supplies);
	if (ret < 0) {
		dev_err(dev, "cannot enable regulators\n");
		return ret;
	}

	ret = reset_control_bulk_deassert(res->num_resets, res->resets);
	if (ret < 0) {
		dev_err(dev, "cannot deassert resets\n");
		regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);
		return ret;
	}

	return 0;
}

static int qcom_pcie_post_init_2_1_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_1_0 *res = &pcie->res.v2_1_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	struct device_node *node = dev->of_node;
	u32 val;
	int ret;

	/* enable PCIe clocks and resets */
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val &= ~PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
	if (ret)
		return ret;

	if (of_device_is_compatible(node, "qcom,pcie-ipq8064") ||
	    of_device_is_compatible(node, "qcom,pcie-ipq8064-v2")) {
		writel(PCS_DEEMPH_TX_DEEMPH_GEN1(24) |
			       PCS_DEEMPH_TX_DEEMPH_GEN2_3_5DB(24) |
			       PCS_DEEMPH_TX_DEEMPH_GEN2_6DB(34),
		       pcie->parf + PARF_PCS_DEEMPH);
		writel(PCS_SWING_TX_SWING_FULL(120) |
			       PCS_SWING_TX_SWING_LOW(120),
		       pcie->parf + PARF_PCS_SWING);
		writel(PHY_RX0_EQ(4), pcie->parf + PARF_CONFIG_BITS);
	}

	if (of_device_is_compatible(node, "qcom,pcie-ipq8064")) {
		/* set TX termination offset */
		val = readl(pcie->parf + PARF_PHY_CTRL);
		val &= ~PHY_CTRL_PHY_TX0_TERM_OFFSET_MASK;
		val |= PHY_CTRL_PHY_TX0_TERM_OFFSET(7);
		writel(val, pcie->parf + PARF_PHY_CTRL);
	}

	/* enable external reference clock */
	val = readl(pcie->parf + PARF_PHY_REFCLK);
	/* USE_PAD is required only for ipq806x */
	if (!of_device_is_compatible(node, "qcom,pcie-apq8064"))
		val &= ~PHY_REFCLK_USE_PAD;
	val |= PHY_REFCLK_SSP_EN;
	writel(val, pcie->parf + PARF_PHY_REFCLK);

	/* wait for clock acquisition */
	usleep_range(1000, 1500);

	/* Set the Max TLP size to 2K, instead of using default of 4K */
	writel(CFG_REMOTE_RD_REQ_BRIDGE_SIZE_2K,
	       pci->dbi_base + AXI_MSTR_RESP_COMP_CTRL0);
	writel(CFG_BRIDGE_SB_INIT,
	       pci->dbi_base + AXI_MSTR_RESP_COMP_CTRL1);

	qcom_pcie_set_slot_nccs(pcie->pci);

	return 0;
}

static int qcom_pcie_get_resources_1_0_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_1_0_0 *res = &pcie->res.v1_0_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;

	res->vdda = devm_regulator_get(dev, "vdda");
	if (IS_ERR(res->vdda))
		return PTR_ERR(res->vdda);

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	res->core = devm_reset_control_get_exclusive(dev, "core");
	return PTR_ERR_OR_ZERO(res->core);
}

static void qcom_pcie_deinit_1_0_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_1_0_0 *res = &pcie->res.v1_0_0;

	reset_control_assert(res->core);
	clk_bulk_disable_unprepare(res->num_clks, res->clks);
	regulator_disable(res->vdda);
}

static int qcom_pcie_init_1_0_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_1_0_0 *res = &pcie->res.v1_0_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	ret = reset_control_deassert(res->core);
	if (ret) {
		dev_err(dev, "cannot deassert core reset\n");
		return ret;
	}

	ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
	if (ret) {
		dev_err(dev, "cannot prepare/enable clocks\n");
		goto err_assert_reset;
	}

	ret = regulator_enable(res->vdda);
	if (ret) {
		dev_err(dev, "cannot enable vdda regulator\n");
		goto err_disable_clks;
	}

	return 0;

err_disable_clks:
	clk_bulk_disable_unprepare(res->num_clks, res->clks);
err_assert_reset:
	reset_control_assert(res->core);

	return ret;
}

static int qcom_pcie_post_init_1_0_0(struct qcom_pcie *pcie)
{
	qcom_pcie_configure_dbi_base(pcie);

	if (IS_ENABLED(CONFIG_PCI_MSI)) {
		u32 val = readl(pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT);

		val |= EN;
		writel(val, pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT);
	}

	qcom_pcie_set_slot_nccs(pcie->pci);

	return 0;
}

static void qcom_pcie_2_3_2_ltssm_enable(struct qcom_pcie *pcie)
{
	u32 val;

	/* enable link training */
	val = readl(pcie->parf + PARF_LTSSM);
	val |= LTSSM_EN;
	writel(val, pcie->parf + PARF_LTSSM);
}

static int qcom_pcie_get_resources_2_3_2(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_3_2 *res = &pcie->res.v2_3_2;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	res->supplies[0].supply = "vdda";
	res->supplies[1].supply = "vddpe-3v3";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(res->supplies),
				      res->supplies);
	if (ret)
		return ret;

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	return 0;
}

static void qcom_pcie_deinit_2_3_2(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_3_2 *res = &pcie->res.v2_3_2;

	clk_bulk_disable_unprepare(res->num_clks, res->clks);
	regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);
}

static int qcom_pcie_init_2_3_2(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_3_2 *res = &pcie->res.v2_3_2;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(res->supplies), res->supplies);
	if (ret < 0) {
		dev_err(dev, "cannot enable regulators\n");
		return ret;
	}

	ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
	if (ret) {
		dev_err(dev, "cannot prepare/enable clocks\n");
		regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);
		return ret;
	}

	return 0;
}

static int qcom_pcie_post_init_2_3_2(struct qcom_pcie *pcie)
{
	u32 val;

	/* enable PCIe clocks and resets */
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val &= ~PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	qcom_pcie_configure_dbi_base(pcie);

	/* MAC PHY_POWERDOWN MUX DISABLE  */
	val = readl(pcie->parf + PARF_SYS_CTRL);
	val &= ~MAC_PHY_POWERDOWN_IN_P2_D_MUX_EN;
	writel(val, pcie->parf + PARF_SYS_CTRL);

	val = readl(pcie->parf + PARF_MHI_CLOCK_RESET_CTRL);
	val |= BYPASS;
	writel(val, pcie->parf + PARF_MHI_CLOCK_RESET_CTRL);

	val = readl(pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT_V2);
	val |= EN;
	writel(val, pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT_V2);

	qcom_pcie_set_slot_nccs(pcie->pci);

	return 0;
}

static int qcom_pcie_get_resources_2_4_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_4_0 *res = &pcie->res.v2_4_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	bool is_ipq = of_device_is_compatible(dev->of_node, "qcom,pcie-ipq4019");
	int ret;

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	res->resets[0].id = "axi_m";
	res->resets[1].id = "axi_s";
	res->resets[2].id = "axi_m_sticky";
	res->resets[3].id = "pipe_sticky";
	res->resets[4].id = "pwr";
	res->resets[5].id = "ahb";
	res->resets[6].id = "pipe";
	res->resets[7].id = "axi_m_vmid";
	res->resets[8].id = "axi_s_xpu";
	res->resets[9].id = "parf";
	res->resets[10].id = "phy";
	res->resets[11].id = "phy_ahb";

	res->num_resets = is_ipq ? 12 : 6;

	ret = devm_reset_control_bulk_get_exclusive(dev, res->num_resets, res->resets);
	if (ret < 0)
		return ret;

	return 0;
}

static void qcom_pcie_deinit_2_4_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_4_0 *res = &pcie->res.v2_4_0;

	reset_control_bulk_assert(res->num_resets, res->resets);
	clk_bulk_disable_unprepare(res->num_clks, res->clks);
}

static int qcom_pcie_init_2_4_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_4_0 *res = &pcie->res.v2_4_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	ret = reset_control_bulk_assert(res->num_resets, res->resets);
	if (ret < 0) {
		dev_err(dev, "cannot assert resets\n");
		return ret;
	}

	usleep_range(10000, 12000);

	ret = reset_control_bulk_deassert(res->num_resets, res->resets);
	if (ret < 0) {
		dev_err(dev, "cannot deassert resets\n");
		return ret;
	}

	usleep_range(10000, 12000);

	ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
	if (ret) {
		reset_control_bulk_assert(res->num_resets, res->resets);
		return ret;
	}

	return 0;
}

static int qcom_pcie_get_resources_2_3_3(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_3_3 *res = &pcie->res.v2_3_3;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	res->rst[0].id = "axi_m";
	res->rst[1].id = "axi_s";
	res->rst[2].id = "pipe";
	res->rst[3].id = "axi_m_sticky";
	res->rst[4].id = "sticky";
	res->rst[5].id = "ahb";
	res->rst[6].id = "sleep";

	ret = devm_reset_control_bulk_get_exclusive(dev, ARRAY_SIZE(res->rst), res->rst);
	if (ret < 0)
		return ret;

	return 0;
}

static void qcom_pcie_deinit_2_3_3(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_3_3 *res = &pcie->res.v2_3_3;

	clk_bulk_disable_unprepare(res->num_clks, res->clks);
}

static int qcom_pcie_init_2_3_3(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_3_3 *res = &pcie->res.v2_3_3;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	ret = reset_control_bulk_assert(ARRAY_SIZE(res->rst), res->rst);
	if (ret < 0) {
		dev_err(dev, "cannot assert resets\n");
		return ret;
	}

	usleep_range(2000, 2500);

	ret = reset_control_bulk_deassert(ARRAY_SIZE(res->rst), res->rst);
	if (ret < 0) {
		dev_err(dev, "cannot deassert resets\n");
		return ret;
	}

	/*
	 * Don't have a way to see if the reset has completed.
	 * Wait for some time.
	 */
	usleep_range(2000, 2500);

	ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
	if (ret) {
		dev_err(dev, "cannot prepare/enable clocks\n");
		goto err_assert_resets;
	}

	return 0;

err_assert_resets:
	/*
	 * Not checking for failure, will anyway return
	 * the original failure in 'ret'.
	 */
	reset_control_bulk_assert(ARRAY_SIZE(res->rst), res->rst);

	return ret;
}

static int qcom_pcie_post_init_2_3_3(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	u16 offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	u32 val;

	val = readl(pcie->parf + PARF_PHY_CTRL);
	val &= ~PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	qcom_pcie_configure_dbi_atu_base(pcie);

	writel(MST_WAKEUP_EN | SLV_WAKEUP_EN | MSTR_ACLK_CGC_DIS
		| SLV_ACLK_CGC_DIS | CORE_CLK_CGC_DIS |
		AUX_PWR_DET | L23_CLK_RMV_DIS | L1_CLK_RMV_DIS,
		pcie->parf + PARF_SYS_CTRL);
	writel(0, pcie->parf + PARF_Q2A_FLUSH);

	writel(PCI_COMMAND_MASTER, pci->dbi_base + PCI_COMMAND);

	dw_pcie_dbi_ro_wr_en(pci);

	writel(PCIE_CAP_SLOT_VAL, pci->dbi_base + offset + PCI_EXP_SLTCAP);

	val = readl(pci->dbi_base + offset + PCI_EXP_LNKCAP);
	val &= ~PCI_EXP_LNKCAP_ASPMS;
	writel(val, pci->dbi_base + offset + PCI_EXP_LNKCAP);

	writel(PCI_EXP_DEVCTL2_COMP_TMOUT_DIS, pci->dbi_base + offset +
		PCI_EXP_DEVCTL2);

	dw_pcie_dbi_ro_wr_dis(pci);

	return 0;
}

static int qcom_pcie_get_resources_2_7_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_7_0 *res = &pcie->res.v2_7_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	res->rst = devm_reset_control_array_get_exclusive(dev);
	if (IS_ERR(res->rst))
		return PTR_ERR(res->rst);

	res->supplies[0].supply = "vdda";
	res->supplies[1].supply = "vddpe-3v3";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(res->supplies),
				      res->supplies);
	if (ret)
		return ret;

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	return 0;
}

static int qcom_pcie_init_2_7_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_7_0 *res = &pcie->res.v2_7_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	u32 val;
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(res->supplies), res->supplies);
	if (ret < 0) {
		dev_err(dev, "cannot enable regulators\n");
		return ret;
	}

	ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
	if (ret < 0)
		goto err_disable_regulators;

	ret = reset_control_assert(res->rst);
	if (ret) {
		dev_err(dev, "reset assert failed (%d)\n", ret);
		goto err_disable_clocks;
	}

	usleep_range(1000, 1500);

	ret = reset_control_deassert(res->rst);
	if (ret) {
		dev_err(dev, "reset deassert failed (%d)\n", ret);
		goto err_disable_clocks;
	}

	/* Wait for reset to complete, required on SM8450 */
	usleep_range(1000, 1500);

	/* configure PCIe to RC mode */
	writel(DEVICE_TYPE_RC, pcie->parf + PARF_DEVICE_TYPE);

	/* enable PCIe clocks and resets */
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val &= ~PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	qcom_pcie_configure_dbi_atu_base(pcie);

	/* MAC PHY_POWERDOWN MUX DISABLE  */
	val = readl(pcie->parf + PARF_SYS_CTRL);
	val &= ~MAC_PHY_POWERDOWN_IN_P2_D_MUX_EN;
	writel(val, pcie->parf + PARF_SYS_CTRL);

	val = readl(pcie->parf + PARF_MHI_CLOCK_RESET_CTRL);
	val |= BYPASS;
	writel(val, pcie->parf + PARF_MHI_CLOCK_RESET_CTRL);

	/* Enable L1 and L1SS */
	val = readl(pcie->parf + PARF_PM_CTRL);
	val &= ~REQ_NOT_ENTR_L1;
	writel(val, pcie->parf + PARF_PM_CTRL);

	pci->l1ss_support = true;

	val = readl(pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT_V2);
	val |= EN;
	writel(val, pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT_V2);

	return 0;
err_disable_clocks:
	clk_bulk_disable_unprepare(res->num_clks, res->clks);
err_disable_regulators:
	regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);

	return ret;
}

static int qcom_pcie_post_init_2_7_0(struct qcom_pcie *pcie)
{
	const struct qcom_pcie_cfg *pcie_cfg = pcie->cfg;

	if (pcie_cfg->override_no_snoop)
		writel(WR_NO_SNOOP_OVERRIDE_EN | RD_NO_SNOOP_OVERRIDE_EN,
				pcie->parf + PARF_NO_SNOOP_OVERRIDE);

	qcom_pcie_set_slot_nccs(pcie->pci);

	return 0;
}

static int qcom_pcie_enable_aspm(struct pci_dev *pdev, void *userdata)
{
	/*
	 * Downstream devices need to be in D0 state before enabling PCI PM
	 * substates.
	 */
	pci_set_power_state_locked(pdev, PCI_D0);
	pci_enable_link_state_locked(pdev, PCIE_LINK_STATE_ALL);

	return 0;
}

static void qcom_pcie_host_post_init_2_7_0(struct qcom_pcie *pcie)
{
	struct dw_pcie_rp *pp = &pcie->pci->pp;

	pci_walk_bus(pp->bridge->bus, qcom_pcie_enable_aspm, NULL);
}

static void qcom_pcie_deinit_2_7_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_7_0 *res = &pcie->res.v2_7_0;

	clk_bulk_disable_unprepare(res->num_clks, res->clks);

	regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);
}

static int qcom_pcie_config_sid_1_9_0(struct qcom_pcie *pcie)
{
	/* iommu map structure */
	struct {
		u32 bdf;
		u32 phandle;
		u32 smmu_sid;
		u32 smmu_sid_len;
	} *map;
	void __iomem *bdf_to_sid_base = pcie->parf + PARF_BDF_TO_SID_TABLE_N;
	struct device *dev = pcie->pci->dev;
	u8 qcom_pcie_crc8_table[CRC8_TABLE_SIZE];
	int i, nr_map, size = 0;
	u32 smmu_sid_base;
	u32 val;

	of_get_property(dev->of_node, "iommu-map", &size);
	if (!size)
		return 0;

	/* Enable BDF to SID translation by disabling bypass mode (default) */
	val = readl(pcie->parf + PARF_BDF_TO_SID_CFG);
	val &= ~BDF_TO_SID_BYPASS;
	writel(val, pcie->parf + PARF_BDF_TO_SID_CFG);

	map = kzalloc(size, GFP_KERNEL);
	if (!map)
		return -ENOMEM;

	of_property_read_u32_array(dev->of_node, "iommu-map", (u32 *)map,
				   size / sizeof(u32));

	nr_map = size / (sizeof(*map));

	crc8_populate_msb(qcom_pcie_crc8_table, QCOM_PCIE_CRC8_POLYNOMIAL);

	/* Registers need to be zero out first */
	memset_io(bdf_to_sid_base, 0, CRC8_TABLE_SIZE * sizeof(u32));

	/* Extract the SMMU SID base from the first entry of iommu-map */
	smmu_sid_base = map[0].smmu_sid;

	/* Look for an available entry to hold the mapping */
	for (i = 0; i < nr_map; i++) {
		__be16 bdf_be = cpu_to_be16(map[i].bdf);
		u32 val;
		u8 hash;

		hash = crc8(qcom_pcie_crc8_table, (u8 *)&bdf_be, sizeof(bdf_be), 0);

		val = readl(bdf_to_sid_base + hash * sizeof(u32));

		/* If the register is already populated, look for next available entry */
		while (val) {
			u8 current_hash = hash++;
			u8 next_mask = 0xff;

			/* If NEXT field is NULL then update it with next hash */
			if (!(val & next_mask)) {
				val |= (u32)hash;
				writel(val, bdf_to_sid_base + current_hash * sizeof(u32));
			}

			val = readl(bdf_to_sid_base + hash * sizeof(u32));
		}

		/* BDF [31:16] | SID [15:8] | NEXT [7:0] */
		val = map[i].bdf << 16 | (map[i].smmu_sid - smmu_sid_base) << 8 | 0;
		writel(val, bdf_to_sid_base + hash * sizeof(u32));
	}

	kfree(map);

	return 0;
}

static int qcom_pcie_get_resources_2_9_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_9_0 *res = &pcie->res.v2_9_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	res->rst = devm_reset_control_array_get_exclusive(dev);
	if (IS_ERR(res->rst))
		return PTR_ERR(res->rst);

	return 0;
}

static void qcom_pcie_deinit_2_9_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_9_0 *res = &pcie->res.v2_9_0;

	clk_bulk_disable_unprepare(res->num_clks, res->clks);
}

static int qcom_pcie_init_2_9_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_9_0 *res = &pcie->res.v2_9_0;
	struct device *dev = pcie->pci->dev;
	int ret;

	ret = reset_control_assert(res->rst);
	if (ret) {
		dev_err(dev, "reset assert failed (%d)\n", ret);
		return ret;
	}

	/*
	 * Delay periods before and after reset deassert are working values
	 * from downstream Codeaurora kernel
	 */
	usleep_range(2000, 2500);

	ret = reset_control_deassert(res->rst);
	if (ret) {
		dev_err(dev, "reset deassert failed (%d)\n", ret);
		return ret;
	}

	usleep_range(2000, 2500);

	return clk_bulk_prepare_enable(res->num_clks, res->clks);
}

static int qcom_pcie_post_init_2_9_0(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	u16 offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	u32 val;
	int i;

	val = readl(pcie->parf + PARF_PHY_CTRL);
	val &= ~PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	qcom_pcie_configure_dbi_atu_base(pcie);

	writel(DEVICE_TYPE_RC, pcie->parf + PARF_DEVICE_TYPE);
	writel(BYPASS | MSTR_AXI_CLK_EN | AHB_CLK_EN,
		pcie->parf + PARF_MHI_CLOCK_RESET_CTRL);
	writel(GEN3_RELATED_OFF_RXEQ_RGRDLESS_RXTS |
		GEN3_RELATED_OFF_GEN3_ZRXDC_NONCOMPL,
		pci->dbi_base + GEN3_RELATED_OFF);

	writel(MST_WAKEUP_EN | SLV_WAKEUP_EN | MSTR_ACLK_CGC_DIS |
		SLV_ACLK_CGC_DIS | CORE_CLK_CGC_DIS |
		AUX_PWR_DET | L23_CLK_RMV_DIS | L1_CLK_RMV_DIS,
		pcie->parf + PARF_SYS_CTRL);

	writel(0, pcie->parf + PARF_Q2A_FLUSH);

	dw_pcie_dbi_ro_wr_en(pci);

	writel(PCIE_CAP_SLOT_VAL, pci->dbi_base + offset + PCI_EXP_SLTCAP);

	val = readl(pci->dbi_base + offset + PCI_EXP_LNKCAP);
	val &= ~PCI_EXP_LNKCAP_ASPMS;
	writel(val, pci->dbi_base + offset + PCI_EXP_LNKCAP);

	writel(PCI_EXP_DEVCTL2_COMP_TMOUT_DIS, pci->dbi_base + offset +
			PCI_EXP_DEVCTL2);

	dw_pcie_dbi_ro_wr_dis(pci);

	for (i = 0; i < 256; i++)
		writel(0, pcie->parf + PARF_BDF_TO_SID_TABLE_N + (4 * i));

	return 0;
}

static bool qcom_pcie_link_up(struct dw_pcie *pci)
{
	u16 offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	u16 val = readw(pci->dbi_base + offset + PCI_EXP_LNKSTA);

	return val & PCI_EXP_LNKSTA_DLLLA;
}

static void qcom_pcie_phy_power_off(struct qcom_pcie *pcie)
{
	struct qcom_pcie_port *port;

	list_for_each_entry(port, &pcie->ports, list)
		phy_power_off(port->phy);
}

static int qcom_pcie_phy_power_on(struct qcom_pcie *pcie)
{
	struct qcom_pcie_port *port;
	int ret;

	list_for_each_entry(port, &pcie->ports, list) {
		ret = phy_set_mode_ext(port->phy, PHY_MODE_PCIE, PHY_MODE_PCIE_RC);
		if (ret)
			return ret;

		ret = phy_power_on(port->phy);
		if (ret) {
			qcom_pcie_phy_power_off(pcie);
			return ret;
		}
	}

	return 0;
}

static int qcom_pcie_host_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct qcom_pcie *pcie = to_qcom_pcie(pci);
	u16 offset;
	int ret;

	qcom_ep_reset_assert(pcie);

	ret = pcie->cfg->ops->init(pcie);
	if (ret)
		return ret;

	if (pp->ecam_enabled) {
		/*
		 * Override ELBI when ECAM is enabled, as when ECAM is enabled,
		 * ELBI moves under the 'config' space.
		 */
		offset = FIELD_GET(SLV_DBI_ELBI_ADDR_BASE, readl(pcie->parf + PARF_SLV_DBI_ELBI));
		pci->elbi_base = pci->dbi_base + offset;

		qcom_pci_config_ecam(pp);
	}

	ret = qcom_pcie_phy_power_on(pcie);
	if (ret)
		goto err_deinit;

	if (pcie->cfg->ops->post_init) {
		ret = pcie->cfg->ops->post_init(pcie);
		if (ret)
			goto err_disable_phy;
	}

	qcom_pcie_clear_aspm_l0s(pcie->pci);

	qcom_ep_reset_deassert(pcie);

	if (pcie->cfg->ops->config_sid) {
		ret = pcie->cfg->ops->config_sid(pcie);
		if (ret)
			goto err_assert_reset;
	}

	return 0;

err_assert_reset:
	qcom_ep_reset_assert(pcie);
err_disable_phy:
	qcom_pcie_phy_power_off(pcie);
err_deinit:
	pcie->cfg->ops->deinit(pcie);

	return ret;
}

static void qcom_pcie_host_deinit(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct qcom_pcie *pcie = to_qcom_pcie(pci);

	qcom_ep_reset_assert(pcie);
	qcom_pcie_phy_power_off(pcie);
	pcie->cfg->ops->deinit(pcie);
}

static void qcom_pcie_host_post_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct qcom_pcie *pcie = to_qcom_pcie(pci);

	if (pcie->cfg->ops->host_post_init)
		pcie->cfg->ops->host_post_init(pcie);
}

static const struct dw_pcie_host_ops qcom_pcie_dw_ops = {
	.init		= qcom_pcie_host_init,
	.deinit		= qcom_pcie_host_deinit,
	.post_init	= qcom_pcie_host_post_init,
};

/* Qcom IP rev.: 2.1.0	Synopsys IP rev.: 4.01a */
static const struct qcom_pcie_ops ops_2_1_0 = {
	.get_resources = qcom_pcie_get_resources_2_1_0,
	.init = qcom_pcie_init_2_1_0,
	.post_init = qcom_pcie_post_init_2_1_0,
	.deinit = qcom_pcie_deinit_2_1_0,
	.ltssm_enable = qcom_pcie_2_1_0_ltssm_enable,
};

/* Qcom IP rev.: 1.0.0	Synopsys IP rev.: 4.11a */
static const struct qcom_pcie_ops ops_1_0_0 = {
	.get_resources = qcom_pcie_get_resources_1_0_0,
	.init = qcom_pcie_init_1_0_0,
	.post_init = qcom_pcie_post_init_1_0_0,
	.deinit = qcom_pcie_deinit_1_0_0,
	.ltssm_enable = qcom_pcie_2_1_0_ltssm_enable,
};

/* Qcom IP rev.: 2.3.2	Synopsys IP rev.: 4.21a */
static const struct qcom_pcie_ops ops_2_3_2 = {
	.get_resources = qcom_pcie_get_resources_2_3_2,
	.init = qcom_pcie_init_2_3_2,
	.post_init = qcom_pcie_post_init_2_3_2,
	.deinit = qcom_pcie_deinit_2_3_2,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
};

/* Qcom IP rev.: 2.4.0	Synopsys IP rev.: 4.20a */
static const struct qcom_pcie_ops ops_2_4_0 = {
	.get_resources = qcom_pcie_get_resources_2_4_0,
	.init = qcom_pcie_init_2_4_0,
	.post_init = qcom_pcie_post_init_2_3_2,
	.deinit = qcom_pcie_deinit_2_4_0,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
};

/* Qcom IP rev.: 2.3.3	Synopsys IP rev.: 4.30a */
static const struct qcom_pcie_ops ops_2_3_3 = {
	.get_resources = qcom_pcie_get_resources_2_3_3,
	.init = qcom_pcie_init_2_3_3,
	.post_init = qcom_pcie_post_init_2_3_3,
	.deinit = qcom_pcie_deinit_2_3_3,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
};

/* Qcom IP rev.: 2.7.0	Synopsys IP rev.: 4.30a */
static const struct qcom_pcie_ops ops_2_7_0 = {
	.get_resources = qcom_pcie_get_resources_2_7_0,
	.init = qcom_pcie_init_2_7_0,
	.post_init = qcom_pcie_post_init_2_7_0,
	.deinit = qcom_pcie_deinit_2_7_0,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
};

/* Qcom IP rev.: 1.9.0 */
static const struct qcom_pcie_ops ops_1_9_0 = {
	.get_resources = qcom_pcie_get_resources_2_7_0,
	.init = qcom_pcie_init_2_7_0,
	.post_init = qcom_pcie_post_init_2_7_0,
	.host_post_init = qcom_pcie_host_post_init_2_7_0,
	.deinit = qcom_pcie_deinit_2_7_0,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
	.config_sid = qcom_pcie_config_sid_1_9_0,
};

/* Qcom IP rev.: 1.21.0  Synopsys IP rev.: 5.60a */
static const struct qcom_pcie_ops ops_1_21_0 = {
	.get_resources = qcom_pcie_get_resources_2_7_0,
	.init = qcom_pcie_init_2_7_0,
	.post_init = qcom_pcie_post_init_2_7_0,
	.host_post_init = qcom_pcie_host_post_init_2_7_0,
	.deinit = qcom_pcie_deinit_2_7_0,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
};

/* Qcom IP rev.: 2.9.0  Synopsys IP rev.: 5.00a */
static const struct qcom_pcie_ops ops_2_9_0 = {
	.get_resources = qcom_pcie_get_resources_2_9_0,
	.init = qcom_pcie_init_2_9_0,
	.post_init = qcom_pcie_post_init_2_9_0,
	.deinit = qcom_pcie_deinit_2_9_0,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
};

static const struct qcom_pcie_cfg cfg_1_0_0 = {
	.ops = &ops_1_0_0,
};

static const struct qcom_pcie_cfg cfg_1_9_0 = {
	.ops = &ops_1_9_0,
};

static const struct qcom_pcie_cfg cfg_1_34_0 = {
	.ops = &ops_1_9_0,
	.override_no_snoop = true,
};

static const struct qcom_pcie_cfg cfg_2_1_0 = {
	.ops = &ops_2_1_0,
};

static const struct qcom_pcie_cfg cfg_2_3_2 = {
	.ops = &ops_2_3_2,
	.no_l0s = true,
};

static const struct qcom_pcie_cfg cfg_2_3_3 = {
	.ops = &ops_2_3_3,
};

static const struct qcom_pcie_cfg cfg_2_4_0 = {
	.ops = &ops_2_4_0,
};

static const struct qcom_pcie_cfg cfg_2_7_0 = {
	.ops = &ops_2_7_0,
};

static const struct qcom_pcie_cfg cfg_2_9_0 = {
	.ops = &ops_2_9_0,
};

static const struct qcom_pcie_cfg cfg_sc8280xp = {
	.ops = &ops_1_21_0,
	.no_l0s = true,
};

static const struct qcom_pcie_cfg cfg_fw_managed = {
	.firmware_managed = true,
};

static const struct dw_pcie_ops dw_pcie_ops = {
	.link_up = qcom_pcie_link_up,
	.start_link = qcom_pcie_start_link,
};

static int qcom_pcie_icc_init(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	int ret;

	pcie->icc_mem = devm_of_icc_get(pci->dev, "pcie-mem");
	if (IS_ERR(pcie->icc_mem))
		return PTR_ERR(pcie->icc_mem);

	pcie->icc_cpu = devm_of_icc_get(pci->dev, "cpu-pcie");
	if (IS_ERR(pcie->icc_cpu))
		return PTR_ERR(pcie->icc_cpu);
	/*
	 * Some Qualcomm platforms require interconnect bandwidth constraints
	 * to be set before enabling interconnect clocks.
	 *
	 * Set an initial peak bandwidth corresponding to single-lane Gen 1
	 * for the pcie-mem path.
	 */
	ret = icc_set_bw(pcie->icc_mem, 0, QCOM_PCIE_LINK_SPEED_TO_BW(1));
	if (ret) {
		dev_err(pci->dev, "Failed to set bandwidth for PCIe-MEM interconnect path: %d\n",
			ret);
		return ret;
	}

	/*
	 * Since the CPU-PCIe path is only used for activities like register
	 * access of the host controller and endpoint Config/BAR space access,
	 * HW team has recommended to use a minimal bandwidth of 1KBps just to
	 * keep the path active.
	 */
	ret = icc_set_bw(pcie->icc_cpu, 0, kBps_to_icc(1));
	if (ret) {
		dev_err(pci->dev, "Failed to set bandwidth for CPU-PCIe interconnect path: %d\n",
			ret);
		icc_set_bw(pcie->icc_mem, 0, 0);
		return ret;
	}

	return 0;
}

static void qcom_pcie_icc_opp_update(struct qcom_pcie *pcie)
{
	u32 offset, status, width, speed;
	struct dw_pcie *pci = pcie->pci;
	unsigned long freq_kbps;
	struct dev_pm_opp *opp;
	int ret, freq_mbps;

	offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	status = readw(pci->dbi_base + offset + PCI_EXP_LNKSTA);

	/* Only update constraints if link is up. */
	if (!(status & PCI_EXP_LNKSTA_DLLLA))
		return;

	speed = FIELD_GET(PCI_EXP_LNKSTA_CLS, status);
	width = FIELD_GET(PCI_EXP_LNKSTA_NLW, status);

	if (pcie->icc_mem) {
		ret = icc_set_bw(pcie->icc_mem, 0,
				 width * QCOM_PCIE_LINK_SPEED_TO_BW(speed));
		if (ret) {
			dev_err(pci->dev, "Failed to set bandwidth for PCIe-MEM interconnect path: %d\n",
				ret);
		}
	} else if (pcie->use_pm_opp) {
		freq_mbps = pcie_dev_speed_mbps(pcie_link_speed[speed]);
		if (freq_mbps < 0)
			return;

		freq_kbps = freq_mbps * KILO;
		opp = dev_pm_opp_find_freq_exact(pci->dev, freq_kbps * width,
						 true);
		if (!IS_ERR(opp)) {
			ret = dev_pm_opp_set_opp(pci->dev, opp);
			if (ret)
				dev_err(pci->dev, "Failed to set OPP for freq (%lu): %d\n",
					freq_kbps * width, ret);
			dev_pm_opp_put(opp);
		}
	}
}

static DEFINE_MUTEX(psyche_host_lock);

static int qcom_pcie_link_transition_count(struct seq_file *s, void *data)
{
	struct qcom_pcie *pcie = (struct qcom_pcie *)dev_get_drvdata(s->private);

	guard(mutex)(&psyche_host_lock);
	if (pcie->suspended || pcie->pci->ops != &dw_pcie_ops)
		return -EBUSY;

	seq_printf(s, "L0s transition count: %u\n",
		   readl_relaxed(pcie->mhi + PARF_DEBUG_CNT_PM_LINKST_IN_L0S));

	seq_printf(s, "L1 transition count: %u\n",
		   readl_relaxed(pcie->mhi + PARF_DEBUG_CNT_PM_LINKST_IN_L1));

	seq_printf(s, "L1.1 transition count: %u\n",
		   readl_relaxed(pcie->mhi + PARF_DEBUG_CNT_AUX_CLK_IN_L1SUB_L1));

	seq_printf(s, "L1.2 transition count: %u\n",
		   readl_relaxed(pcie->mhi + PARF_DEBUG_CNT_AUX_CLK_IN_L1SUB_L2));

	seq_printf(s, "L2 transition count: %u\n",
		   readl_relaxed(pcie->mhi + PARF_DEBUG_CNT_PM_LINKST_IN_L2));

	return 0;
}

static void psyche_host_init(struct qcom_pcie *pcie);

static void qcom_pcie_init_debugfs(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	char *name;

	name = devm_kasprintf(dev, GFP_KERNEL, "%pOFP", dev->of_node);
	if (!name)
		return;

	pcie->debugfs = debugfs_create_dir(name, NULL);
	debugfs_create_devm_seqfile(dev, "link_transition_count", pcie->debugfs,
				    qcom_pcie_link_transition_count);
}

static void qcom_pci_free_msi(void *ptr)
{
	struct dw_pcie_rp *pp = (struct dw_pcie_rp *)ptr;

	if (pp && pp->has_msi_ctrl)
		dw_pcie_free_msi(pp);
}

static int qcom_pcie_ecam_host_init(struct pci_config_window *cfg)
{
	struct device *dev = cfg->parent;
	struct dw_pcie_rp *pp;
	struct dw_pcie *pci;
	int ret;

	pci = devm_kzalloc(dev, sizeof(*pci), GFP_KERNEL);
	if (!pci)
		return -ENOMEM;

	pci->dev = dev;
	pp = &pci->pp;
	pci->dbi_base = cfg->win;
	pp->num_vectors = MSI_DEF_NUM_VECTORS;

	ret = dw_pcie_msi_host_init(pp);
	if (ret)
		return ret;

	pp->has_msi_ctrl = true;
	dw_pcie_msi_init(pp);

	return devm_add_action_or_reset(dev, qcom_pci_free_msi, pp);
}

static const struct pci_ecam_ops pci_qcom_ecam_ops = {
	.init		= qcom_pcie_ecam_host_init,
	.pci_ops	= {
		.map_bus	= pci_ecam_map_bus,
		.read		= pci_generic_config_read,
		.write		= pci_generic_config_write,
	}
};

static int qcom_pcie_parse_port(struct qcom_pcie *pcie, struct device_node *node)
{
	struct device *dev = pcie->pci->dev;
	struct qcom_pcie_port *port;
	struct gpio_desc *reset;
	struct phy *phy;
	int ret;

	reset = devm_fwnode_gpiod_get(dev, of_fwnode_handle(node),
				      "reset", GPIOD_OUT_HIGH, "PERST#");
	if (IS_ERR(reset))
		return PTR_ERR(reset);

	phy = devm_of_phy_get(dev, node, NULL);
	if (IS_ERR(phy))
		return PTR_ERR(phy);

	port = devm_kzalloc(dev, sizeof(*port), GFP_KERNEL);
	if (!port)
		return -ENOMEM;

	ret = phy_init(phy);
	if (ret)
		return ret;

	port->reset = reset;
	port->phy = phy;
	INIT_LIST_HEAD(&port->list);
	list_add_tail(&port->list, &pcie->ports);

	return 0;
}

static int qcom_pcie_parse_ports(struct qcom_pcie *pcie)
{
	struct device *dev = pcie->pci->dev;
	struct qcom_pcie_port *port, *tmp;
	int ret = -ENOENT;

	for_each_available_child_of_node_scoped(dev->of_node, of_port) {
		if (!of_node_is_type(of_port, "pci"))
			continue;
		ret = qcom_pcie_parse_port(pcie, of_port);
		if (ret)
			goto err_port_del;
	}

	return ret;

err_port_del:
	list_for_each_entry_safe(port, tmp, &pcie->ports, list) {
		phy_exit(port->phy);
		list_del(&port->list);
	}

	return ret;
}

static int qcom_pcie_parse_legacy_binding(struct qcom_pcie *pcie)
{
	struct device *dev = pcie->pci->dev;
	struct qcom_pcie_port *port;
	struct gpio_desc *reset;
	struct phy *phy;
	int ret;

	phy = devm_phy_optional_get(dev, "pciephy");
	if (IS_ERR(phy))
		return PTR_ERR(phy);

	reset = devm_gpiod_get_optional(dev, "perst", GPIOD_OUT_HIGH);
	if (IS_ERR(reset))
		return PTR_ERR(reset);

	ret = phy_init(phy);
	if (ret)
		return ret;

	port = devm_kzalloc(dev, sizeof(*port), GFP_KERNEL);
	if (!port)
		return -ENOMEM;

	port->reset = reset;
	port->phy = phy;
	INIT_LIST_HEAD(&port->list);
	list_add_tail(&port->list, &pcie->ports);

	return 0;
}

static bool psyche_pcie_async_pm;
module_param(psyche_pcie_async_pm, bool, 0644);
MODULE_PARM_DESC(psyche_pcie_async_pm, "Allow async Psyche RC PM at the next prepare");

static bool psyche_pm_host(struct device *dev)
{
	return (!strcmp(dev_name(dev), "1c00000.pcie") ||
		!strcmp(dev_name(dev), "1c10000.pcie")) &&
	       of_machine_is_compatible("xiaomi,psyche");
}

/*
 * Probe and DPM prepare hold the device lock. Userspace is frozen before
 * prepare and is_prepared is still clear, so both RCs pick up the same
 * policy before any async callbacks, without retaining device pointers.
 */
static int psyche_pcie_prepare(struct device *dev)
{
	if (psyche_pm_host(dev)) {
		if (READ_ONCE(psyche_pcie_async_pm))
			device_enable_async_suspend(dev);
		else
			device_disable_async_suspend(dev);
	}
	return 0;
}

static void psyche_wake_release(void *data)
{
	struct device *dev = data;

	dev_pm_clear_wake_irq(dev);
	device_init_wakeup(dev, false);
}

static void psyche_pcie0_wake_release(void *data)
{
	device_init_wakeup(data, false);
}

static irqreturn_t psyche_pcie0_wake_isr(int irq, void *data)
{
	pm_wakeup_dev_event(data, 0, true);
	return IRQ_HANDLED;
}

static int psyche_pcie0_wake_setup(struct qcom_pcie *pcie, int irq)
{
	struct device *dev = pcie->pci->dev;
	int ret;

	ret = device_init_wakeup(dev, true);
	if (ret) {
		device_init_wakeup(dev, false);
		return ret;
	}
	ret = devm_add_action_or_reset(dev, psyche_pcie0_wake_release, dev);
	if (ret)
		return ret;
	ret = devm_request_irq(dev, irq, psyche_pcie0_wake_isr,
			       IRQF_TRIGGER_FALLING | IRQF_NO_AUTOEN,
			       "1c00000.pcie:wakeup", dev);
	if (ret) {
		devm_release_action(dev, psyche_pcie0_wake_release, dev);
		return ret;
	}
	pcie->wake_irq = irq;
	pcie->wake_registered = true;
	return 0;
}

static int psyche_wake_setup(struct qcom_pcie *pcie, int irq)
{
	struct device *dev = pcie->pci->dev;
	int ret;

	ret = irq_set_irq_type(irq, IRQ_TYPE_EDGE_FALLING);
	if (ret)
		return ret;
	ret = device_init_wakeup(dev, true);
	if (ret) {
		device_init_wakeup(dev, false);
		return ret;
	}
	ret = dev_pm_set_dedicated_wake_irq(dev, irq);
	if (ret) {
		device_init_wakeup(dev, false);
		return ret;
	}
	ret = devm_add_action_or_reset(dev, psyche_wake_release, dev);
	if (!ret)
		pcie->wake_registered = true;
	return ret;
}

static int qcom_pcie_probe(struct platform_device *pdev)
{
	const struct qcom_pcie_cfg *pcie_cfg;
	unsigned long max_freq = ULONG_MAX;
	struct qcom_pcie_port *port, *tmp;
	struct device *dev = &pdev->dev;
	struct dev_pm_opp *opp;
	struct qcom_pcie *pcie;
	struct dw_pcie_rp *pp;
	struct resource *res;
	struct dw_pcie *pci;
	int ret;

	pcie_cfg = of_device_get_match_data(dev);
	if (!pcie_cfg) {
		dev_err(dev, "No platform data\n");
		return -ENODATA;
	}

	if (!pcie_cfg->firmware_managed && !pcie_cfg->ops) {
		dev_err(dev, "No platform ops\n");
		return -ENODATA;
	}

	pm_runtime_enable(dev);
	ret = pm_runtime_get_sync(dev);
	if (ret < 0)
		goto err_pm_runtime_put;

	if (pcie_cfg->firmware_managed) {
		struct pci_host_bridge *bridge;
		struct pci_config_window *cfg;

		bridge = devm_pci_alloc_host_bridge(dev, 0);
		if (!bridge) {
			ret = -ENOMEM;
			goto err_pm_runtime_put;
		}

		/* Parse and map our ECAM configuration space area */
		cfg = pci_host_common_ecam_create(dev, bridge,
				&pci_qcom_ecam_ops);
		if (IS_ERR(cfg)) {
			ret = PTR_ERR(cfg);
			goto err_pm_runtime_put;
		}

		bridge->sysdata = cfg;
		bridge->ops = (struct pci_ops *)&pci_qcom_ecam_ops.pci_ops;
		bridge->msi_domain = true;

		ret = pci_host_probe(bridge);
		if (ret)
			goto err_pm_runtime_put;

		return 0;
	}

	pcie = devm_kzalloc(dev, sizeof(*pcie), GFP_KERNEL);
	if (!pcie) {
		ret = -ENOMEM;
		goto err_pm_runtime_put;
	}

	pci = devm_kzalloc(dev, sizeof(*pci), GFP_KERNEL);
	if (!pci) {
		ret = -ENOMEM;
		goto err_pm_runtime_put;
	}

	INIT_LIST_HEAD(&pcie->ports);

	pci->dev = dev;
	pci->ops = &dw_pcie_ops;
	pp = &pci->pp;

	pcie->pci = pci;

	pcie->cfg = pcie_cfg;

	pcie->parf = devm_platform_ioremap_resource_byname(pdev, "parf");
	if (IS_ERR(pcie->parf)) {
		ret = PTR_ERR(pcie->parf);
		goto err_pm_runtime_put;
	}

	/* MHI region is optional */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "mhi");
	if (res) {
		pcie->mhi = devm_ioremap_resource(dev, res);
		if (IS_ERR(pcie->mhi)) {
			ret = PTR_ERR(pcie->mhi);
			goto err_pm_runtime_put;
		}
	}

	/* OPP table is optional */
	ret = devm_pm_opp_of_add_table(dev);
	if (ret && ret != -ENODEV) {
		dev_err_probe(dev, ret, "Failed to add OPP table\n");
		goto err_pm_runtime_put;
	}

	/*
	 * Before the PCIe link is initialized, vote for highest OPP in the OPP
	 * table, so that we are voting for maximum voltage corner for the
	 * link to come up in maximum supported speed. At the end of the
	 * probe(), OPP will be updated using qcom_pcie_icc_opp_update().
	 */
	if (!ret) {
		opp = dev_pm_opp_find_freq_floor(dev, &max_freq);
		if (IS_ERR(opp)) {
			ret = PTR_ERR(opp);
			dev_err_probe(pci->dev, ret,
				      "Unable to find max freq OPP\n");
			goto err_pm_runtime_put;
		} else {
			ret = dev_pm_opp_set_opp(dev, opp);
		}

		dev_pm_opp_put(opp);
		if (ret) {
			dev_err_probe(pci->dev, ret,
				      "Failed to set OPP for freq %lu\n",
				      max_freq);
			goto err_pm_runtime_put;
		}

		pcie->use_pm_opp = true;
	} else {
		/* Skip ICC init if OPP is supported as it is handled by OPP */
		ret = qcom_pcie_icc_init(pcie);
		if (ret)
			goto err_pm_runtime_put;
	}

	ret = pcie->cfg->ops->get_resources(pcie);
	if (ret)
		goto err_pm_runtime_put;

	pp->ops = &qcom_pcie_dw_ops;

	ret = qcom_pcie_parse_ports(pcie);
	if (ret) {
		if (ret != -ENOENT) {
			dev_err_probe(pci->dev, ret,
				      "Failed to parse Root Port: %d\n", ret);
			goto err_pm_runtime_put;
		}

		/*
		 * In the case of properties not populated in Root Port node,
		 * fallback to the legacy method of parsing the Host Bridge
		 * node. This is to maintain DT backwards compatibility.
		 */
		ret = qcom_pcie_parse_legacy_binding(pcie);
		if (ret)
			goto err_pm_runtime_put;
	}

	platform_set_drvdata(pdev, pcie);

	ret = dw_pcie_host_init(pp);
	if (ret) {
		dev_err(dev, "cannot initialize host\n");
		goto err_phy_exit;
	}

	qcom_pcie_icc_opp_update(pcie);

	if (of_property_read_bool(dev->of_node, "wakeup-source")) {
		pcie->wake_gpio = devm_gpiod_get_optional(dev, "wake", GPIOD_IN);
		if (IS_ERR(pcie->wake_gpio)) {
			dev_warn(dev, "WAKE# GPIO unavailable: %ld\n", PTR_ERR(pcie->wake_gpio));
			pcie->wake_gpio = NULL;
		}
		if (pcie->wake_gpio) {
			int wake_irq = gpiod_to_irq(pcie->wake_gpio);

			if (of_machine_is_compatible("xiaomi,psyche") &&
			    !strcmp(dev_name(dev), "1c10000.pcie")) {
				ret = wake_irq > 0 ? psyche_wake_setup(pcie, wake_irq) :
					(wake_irq ?: -EINVAL);
				if (ret)
					dev_err(dev, "WAKE# setup failed: %d\n", ret);
			} else if (of_machine_is_compatible("xiaomi,psyche") &&
				   !strcmp(dev_name(dev), "1c00000.pcie")) {
				ret = wake_irq > 0 ? psyche_pcie0_wake_setup(pcie, wake_irq) :
					(wake_irq ?: -EINVAL);
				if (ret)
					dev_err(dev, "WAKE# setup failed: %d\n", ret);
			} else if (wake_irq > 0) {
				irq_set_irq_type(wake_irq, IRQ_TYPE_EDGE_FALLING);
				ret = dev_pm_set_dedicated_wake_irq(dev, wake_irq);
				if (ret) {
					dev_warn(dev, "failed to set PCIe wake IRQ %d: %d\n",
						 wake_irq, ret);
				} else {
					device_init_wakeup(dev, true);
					dev_info(dev, "registered PCIe WAKE# IRQ %d (raw=%d)\n",
						 wake_irq,
						 gpiod_get_raw_value_cansleep(pcie->wake_gpio));
				}
			}
		}
	}

	if (pcie->mhi)
		qcom_pcie_init_debugfs(pcie);
	psyche_pcie_prepare(dev);
	if (psyche_pm_host(dev))
		psyche_host_init(pcie);

	return 0;

err_phy_exit:
	list_for_each_entry_safe(port, tmp, &pcie->ports, list) {
		phy_exit(port->phy);
		list_del(&port->list);
	}
err_pm_runtime_put:
	pm_runtime_put(dev);
	pm_runtime_disable(dev);

	return ret;
}

#define PSYCHE_PARF_TIMER	0x180
#define PSYCHE_PARF_DEBUG	0x190
#define PSYCHE_PARF_DRV		0x2b0

/*
 * Only the fixed, single-function Wi-Fi hierarchy may lose power.
 * Guard both config buses while PERST is asserted and DBI is offline.
 */
static int psyche_cfg_read(struct pci_bus *bus, unsigned int devfn, int where,
			   int size, u32 *val)
{
	*val = ~0U;
	return PCIBIOS_DEVICE_NOT_FOUND;
}

static int psyche_cfg_write(struct pci_bus *bus, unsigned int devfn, int where,
			    int size, u32 val)
{
	return PCIBIOS_DEVICE_NOT_FOUND;
}

static struct pci_ops psyche_offline_ops = {
	.read = psyche_cfg_read,
	.write = psyche_cfg_write,
};

/*
 * DWC bottom mask/unmask bypass pci_bus ops. Keep their software mask
 * updates, but defer the DBI writes until dw_pcie_msi_init() replays them.
 * The chained parent IRQs are disabled before changing the ops.
 */
static void psyche_wifi_write_dbi(struct dw_pcie *pci, void __iomem *base,
				  u32 reg, size_t size, u32 val)
{
	if (reg >= PCIE_MSI_INTR0_ENABLE &&
	    reg < PCIE_MSI_INTR0_ENABLE + MAX_MSI_CTRLS * MSI_REG_CTRL_BLOCK_SIZE)
		return;

	dw_pcie_write(base + reg, size, val);
}

static const struct dw_pcie_ops psyche_wifi_quiet_ops = {
	.link_up = qcom_pcie_link_up,
	.start_link = qcom_pcie_start_link,
	.write_dbi = psyche_wifi_write_dbi,
};

static void psyche_wifi_msi(struct dw_pcie_rp *pp, bool enable)
{
	unsigned int i;

	for (i = 0; i < pp->num_vectors / MAX_MSI_IRQS_PER_CTRL; i++) {
		if (pp->msi_irq[i] <= 0)
			continue;
		if (enable)
			enable_irq(pp->msi_irq[i]);
		else
			disable_irq(pp->msi_irq[i]);
	}
}

static void psyche_wifi_quiet(struct dw_pcie *pci, bool quiet)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&pci->pp.lock, flags);
	pci->ops = quiet ? &psyche_wifi_quiet_ops : &dw_pcie_ops;
	raw_spin_unlock_irqrestore(&pci->pp.lock, flags);
}

static void psyche_wifi_unblock(struct qcom_pcie *pcie)
{
	struct dw_pcie_rp *pp = &pcie->pci->pp;

	pci_bus_set_ops(pp->bridge->bus, pcie->wifi_root_ops);
	pci_bus_set_ops(pcie->wifi_bus, pcie->wifi_child_ops);
	pcie->wifi_bus = NULL;
	psyche_wifi_msi(pp, true);
}

static int psyche_wifi_restore(struct qcom_pcie *pcie, bool restore_gdsc)
{
	struct dw_pcie *pci = pcie->pci;
	struct dw_pcie_rp *pp = &pci->pp;
	u32 gdsc = 0;
	int ret = -EIO, attempt;

	if (restore_gdsc && IS_BUILTIN(CONFIG_PCIE_QCOM) && IS_BUILTIN(CONFIG_SM_GCC_8250)) {
		for (attempt = 0; attempt < 2; attempt++) {
			ret = psyche_pcie0_gdsc(false, &gdsc);
			if (!ret)
				break;
			dev_err(pci->dev, "Wi-Fi GDSC restore try=%d ret=%d gdsc=0x%08x\n",
				attempt + 1, ret, gdsc);
		}
		/* Leave both buses guarded and MSI disabled if power is unconfirmed. */
		if (ret)
			return ret;
	}

	for (attempt = 0; attempt < 2; attempt++) {
		ret = qcom_pcie_host_init(pp);
		if (!ret) {
			psyche_wifi_quiet(pci, false);
			ret = dw_pcie_setup_rc(pp);
			if (!ret)
				ret = dw_pcie_start_link(pci);
			if (!ret)
				ret = dw_pcie_wait_for_link(pci);
			if (!ret)
				break;

			/* Leave DBI powered on the last training failure. */
			if (attempt)
				break;
			psyche_wifi_quiet(pci, true);
			qcom_pcie_host_deinit(pp);
		}
		dev_warn(pci->dev, "wifi_l2_resume init/training error=%d try=%d\n",
			 ret, attempt + 1);
	}

	if (pci->ops == &psyche_wifi_quiet_ops) {
		/* No live DBI. Do not reopen config access to an unpowered RC. */
		dev_err(pci->dev, "wifi_l2_resume host unavailable: %d\n", ret);
		return ret;
	}

	pcie->suspended = false;
	psyche_wifi_unblock(pcie);

	/* PCI noirq restore owns BARs, MSI and paired L1SS state. */
	return ret;
}

#ifdef CONFIG_PM_SLEEP
static bool psyche_wifi_ready(struct pci_dev *rp, struct pci_dev *ep)
{
	u16 pm, msi, link;
	u32 id;

	if (!rp || !ep || strcmp(pci_name(ep), "0000:01:00.0") ||
	    ep->vendor != PCI_VENDOR_ID_QCOM || ep->device != 0x1101 ||
	    !ep->dev.driver || strcmp(ep->dev.driver->name, "ath11k_pci") ||
	    !list_is_singular(&ep->bus->devices) ||
	    device_may_wakeup(&ep->dev) || !ep->pm_cap || !ep->msi_cap ||
	    !ep->dev.power.is_noirq_suspended || !rp->dev.power.is_noirq_suspended ||
	    !ep->state_saved || !rp->state_saved || ep->skip_bus_pm || rp->skip_bus_pm ||
	    dev_pm_skip_resume(&ep->dev) || dev_pm_skip_resume(&rp->dev))
		return false;

	return !pcie_capability_read_word(rp, PCI_EXP_LNKSTA, &link) &&
	       (link & PCI_EXP_LNKSTA_DLLLA) && !(link & PCI_EXP_LNKSTA_LT) &&
	       !pci_read_config_dword(ep, PCI_VENDOR_ID, &id) &&
	       id == ((u32)ep->device << 16 | ep->vendor) &&
	       !pci_read_config_word(ep, ep->pm_cap + PCI_PM_CTRL, &pm) &&
	       (pm & (PCI_PM_CTRL_STATE_MASK | PCI_PM_CTRL_PME_ENABLE)) == (__force u16)PCI_D3hot &&
	       !pci_read_config_word(ep, ep->msi_cap + PCI_MSI_FLAGS, &msi) &&
	       !(msi & PCI_MSI_FLAGS_ENABLE);
}

static int psyche_wifi_suspend(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	struct dw_pcie_rp *pp = &pci->pp;
	struct pci_dev *rp, *ep;
	u32 val, status, gdsc = 0;
	int ret, err;

	if (pm_suspend_target_state != PM_SUSPEND_TO_IDLE ||
	    strcmp(dev_name(pci->dev), "1c00000.pcie") ||
	    !of_machine_is_compatible("xiaomi,psyche"))
		return 0;

	if (!pci->elbi_base || pp->ecam_enabled || !pp->has_msi_ctrl ||
	    IS_ENABLED(CONFIG_PCI_LOCKLESS_CONFIG) || pci->ops != &dw_pcie_ops)
		return 0;

	rp = pci_get_slot(pp->bridge->bus, PCI_DEVFN(0, 0));
	ep = rp && rp->subordinate ? pci_get_slot(rp->subordinate, PCI_DEVFN(0, 0)) : NULL;
	if (!psyche_wifi_ready(rp, ep) ||
	    (readl(pcie->parf + PARF_PM_STTS) & PM_ENTER_L23) ||
	    (readl(pci->elbi_base + ELBI_SYS_CTRL) & ELBI_PME_TURN_OFF)) {
		pci_dev_put(ep);
		pci_dev_put(rp);
		return 0;
	}
	pcie->wifi_bus = ep->bus;
	pci_dev_put(ep);
	pci_dev_put(rp);

	psyche_wifi_msi(pp, false);
	pcie->wifi_child_ops = pci_bus_set_ops(pcie->wifi_bus, &psyche_offline_ops);
	pcie->wifi_root_ops = pci_bus_set_ops(pp->bridge->bus, &psyche_offline_ops);
	psyche_wifi_quiet(pci, true);

	/* Kona ELBI PME_Turn_Off and PARF PM_Enter_L23 acknowledgment. */
	val = readl(pci->elbi_base + ELBI_SYS_CTRL);
	writel(val | ELBI_PME_TURN_OFF, pci->elbi_base + ELBI_SYS_CTRL);
	ret = readl_poll_timeout(pcie->parf + PARF_PM_STTS, status,
				 status & PM_ENTER_L23, 10000, 100000);
	if (ret || status == ~0U) {
		dev_warn(pci->dev, "wifi_l2_suspend timeout status=%#x\n", status);
		writel(val, pci->elbi_base + ELBI_SYS_CTRL);
		/* A late acknowledgment can strand the link. Recover locally. */
		if (!dw_pcie_link_up(pci)) {
			qcom_pcie_host_deinit(pp);
			pcie->suspended = true;
			ret = psyche_wifi_restore(pcie, false);
			if (ret)
				return ret;
		} else {
			psyche_wifi_quiet(pci, false);
			dw_pcie_msi_init(pp);
			psyche_wifi_unblock(pcie);
		}
		if (!pcie->suspended)
			qcom_pcie_icc_opp_update(pcie);
		return -EBUSY;
	}

	qcom_pcie_host_deinit(pp);
	pcie->suspended = true;
	if (IS_BUILTIN(CONFIG_PCIE_QCOM) && IS_BUILTIN(CONFIG_SM_GCC_8250)) {
		ret = psyche_pcie0_gdsc(true, &gdsc);
		if (ret) {
			dev_err(pci->dev, "Wi-Fi GDSC collapse ret=%d gdsc=0x%08x\n",
				ret, gdsc);
			/* A failing suspend_noirq gets no matching resume_noirq. */
			err = psyche_wifi_restore(pcie, true);
			if (!pcie->suspended)
				qcom_pcie_icc_opp_update(pcie);
			return err ?: ret;
		}
	}
	return 0;
}

#else
static int psyche_wifi_suspend(struct qcom_pcie *pcie)
{
	return 0;
}
#endif

#if IS_BUILTIN(CONFIG_PCIE_QCOM) && IS_BUILTIN(CONFIG_PHY_QCOM_QMP_PCIE) && \
	IS_BUILTIN(CONFIG_RPMSG) && defined(CONFIG_PM_SLEEP)
/* Private built-in interface. These are borrowed votes, not new consumers. */
int psyche_qmp_drv_clocks(struct phy *phy, struct clk_bulk_data *out);

#define PSYCHE_DRV_SUSPEND	0xc0000000
#define PSYCHE_DRV_RESUME	0xc0000001
#define PSYCHE_DRV_RC0_TMO_MS	10
#define PSYCHE_DRV_RC2_TMO_MS	100

static unsigned int psyche_drv_mode = 2;
module_param(psyche_drv_mode, uint, 0644);
MODULE_PARM_DESC(psyche_drv_mode, "PCIe2 DRV: 0 off, 1 handshake, 2 gate, 3 gate at Gen1");

static unsigned int psyche_drv_rc0_mode = 2;
module_param(psyche_drv_rc0_mode, uint, 0644);
MODULE_PARM_DESC(psyche_drv_rc0_mode, "PCIe0 DRV: 0 off, 1 handshake, 2 gate");

static unsigned int psyche_drv_rc0_l1_wait_ms = 20;
module_param(psyche_drv_rc0_l1_wait_ms, uint, 0644);
MODULE_PARM_DESC(psyche_drv_rc0_l1_wait_ms, "PCIe0 DRV L1 idle timeout (5-200 ms)");

static bool psyche_drv_msi_wake = true;
module_param(psyche_drv_msi_wake, bool, 0644);
MODULE_PARM_DESC(psyche_drv_msi_wake,
		 "PCIe DRV: intercept MSI parent IRQs for hard wake without DBI access");

struct psyche_drv_hdr {
	__le32 version;
	__le16 cmd, seq, reply, len;
	__le32 rc, reserved[2];
};

struct psyche_drv_req {
	struct psyche_drv_hdr hdr;
	__le32 op, rc, timeout_ms, reserved;
};

struct psyche_drv_ack {
	struct psyche_drv_hdr hdr;
	__le32 status;
};

static_assert(sizeof(struct psyche_drv_req) == 40);
static_assert(sizeof(struct psyche_drv_ack) == 28);

enum psyche_drv_slot {
	PSYCHE_DRV_SLOT_RC0 = 0,
	PSYCHE_DRV_SLOT_RC2 = 1,
	PSYCHE_DRV_NUM_SLOTS = 2,
};

struct psyche_drv_rc_cfg {
	u32 rc_id;
	const char *dev_name;
	const char *ep_bdf;
	u16 ep_vendor;
	u16 ep_device;
	u8 max_lanes;
	u32 timeout_ms;
	bool allow_scale;
	bool require_fast_m3;
};

static const struct psyche_drv_rc_cfg psyche_drv_cfgs[PSYCHE_DRV_NUM_SLOTS] = {
	[PSYCHE_DRV_SLOT_RC0] = {
		.rc_id = 0,
		.dev_name = "1c00000.pcie",
		.ep_bdf = "0000:01:00.0",
		.ep_vendor = PCI_VENDOR_ID_QCOM,
		.ep_device = 0x1101,
		.max_lanes = 1,
		.timeout_ms = PSYCHE_DRV_RC0_TMO_MS,
		.allow_scale = false,
		.require_fast_m3 = true,
	},
	[PSYCHE_DRV_SLOT_RC2] = {
		.rc_id = 2,
		.dev_name = "1c10000.pcie",
		.ep_bdf = "0002:01:00.0",
		.ep_vendor = PCI_VENDOR_ID_QCOM,
		.ep_device = 0x0306,
		.max_lanes = 2,
		.timeout_ms = PSYCHE_DRV_RC2_TMO_MS,
		.allow_scale = true,
		.require_fast_m3 = false,
	},
};

/*
 * Shared ADSP pcie_drv RPMSG bus. GLINK RX can run in hard IRQ.
 * drv_tx_lock serializes full RPC transactions across async RC0/RC2 PM
 * (never acquired by psyche_drv_remove() so teardown cannot deadlock on ACK).
 */
static DEFINE_MUTEX(drv_tx_lock);
static DEFINE_MUTEX(drv_bind_lock);
static DEFINE_SPINLOCK(drv_rx_lock);
static atomic_t drv_msi_armed_cnt = ATOMIC_INIT(0);

static struct {
	struct rpmsg_device *rpdev;
	unsigned int epoch;
	u16 next;
} drv_bus;

struct psyche_drv_rc {
	const struct psyche_drv_rc_cfg *cfg;
	struct completion done;
	unsigned int session;
	u16 expected;
	bool waiting, armed;
	int result;

	/* Protected by msi_lock and parent disable_irq synchronization. */
	raw_spinlock_t msi_lock;
	struct dw_pcie_rp *msi_pp;
	bool msi_armed, msi_wake_mode, msi_intercept, msi_woke;
	u32 msi_masked_mask;

	/* Only accessed by this RC's system PM, including suspend unwind. */
	bool active, gated, scaled, unowned, timer_saved, ops_guarded;
	bool fast_m3, saved_wake_set;
	u16 speed, width, target;
	u32 timer, debug, ltssm;
	int num_clocks;
	struct clk_bulk_data clocks[10];
	struct pci_bus *bus;
	struct pci_ops *root_ops, *child_ops;
	u32 bw;
};

static struct psyche_drv_rc drv_rc[PSYCHE_DRV_NUM_SLOTS] = {
	[PSYCHE_DRV_SLOT_RC0] = {
		.cfg = &psyche_drv_cfgs[PSYCHE_DRV_SLOT_RC0],
		.done = COMPLETION_INITIALIZER(drv_rc[PSYCHE_DRV_SLOT_RC0].done),
		.msi_lock = __RAW_SPIN_LOCK_UNLOCKED(drv_rc[PSYCHE_DRV_SLOT_RC0].msi_lock),
	},
	[PSYCHE_DRV_SLOT_RC2] = {
		.cfg = &psyche_drv_cfgs[PSYCHE_DRV_SLOT_RC2],
		.done = COMPLETION_INITIALIZER(drv_rc[PSYCHE_DRV_SLOT_RC2].done),
		.msi_lock = __RAW_SPIN_LOCK_UNLOCKED(drv_rc[PSYCHE_DRV_SLOT_RC2].msi_lock),
	},
};

static struct psyche_drv_rc *psyche_drv_rc_for_pcie(struct qcom_pcie *pcie)
{
	const char *name;
	int i;

	if (!pcie || !pcie->pci || !pcie->pci->dev)
		return NULL;
	name = dev_name(pcie->pci->dev);
	for (i = 0; i < PSYCHE_DRV_NUM_SLOTS; i++) {
		if (!strcmp(name, drv_rc[i].cfg->dev_name))
			return &drv_rc[i];
	}
	return NULL;
}

static struct psyche_drv_rc *psyche_drv_rc_by_id(u32 rc_id)
{
	int i;

	for (i = 0; i < PSYCHE_DRV_NUM_SLOTS; i++) {
		if (drv_rc[i].cfg->rc_id == rc_id)
			return &drv_rc[i];
	}
	return NULL;
}

static unsigned int psyche_drv_get_mode(const struct psyche_drv_rc *rc)
{
	unsigned int mode;

	if (rc->cfg->rc_id == 0)
		mode = READ_ONCE(psyche_drv_rc0_mode);
	else
		mode = READ_ONCE(psyche_drv_mode);

	if (mode > (rc->cfg->allow_scale ? 3 : 2))
		return 0;
	return mode;
}

static void psyche_drv_disable_mode(const struct psyche_drv_rc *rc)
{
	if (rc->cfg->rc_id == 0)
		WRITE_ONCE(psyche_drv_rc0_mode, 0);
	else
		WRITE_ONCE(psyche_drv_mode, 0);
}

static void psyche_drv_msi_setup(struct qcom_pcie *pcie)
{
	struct dw_pcie_rp *pp = &pcie->pci->pp;
	unsigned int ctrl, num_ctrls;

	if (!pp->has_msi_ctrl)
		return;

	num_ctrls = min_t(unsigned int,
			  pp->num_vectors / MAX_MSI_IRQS_PER_CTRL,
			  MAX_MSI_CTRLS);
	for (ctrl = 0; ctrl < num_ctrls; ctrl++) {
		if (pp->msi_irq[ctrl] > 0)
			irq_set_status_flags(pp->msi_irq[ctrl], IRQ_DISABLE_UNLAZY);
	}
}

static void psyche_drv_msi_release(struct qcom_pcie *pcie)
{
	struct psyche_drv_rc *rc = psyche_drv_rc_for_pcie(pcie);
	unsigned long flags;

	if (!rc)
		return;

	raw_spin_lock_irqsave(&rc->msi_lock, flags);
	if (rc->msi_intercept) {
		/* Pairs with smp_load_acquire() in psyche_pcie_msi_intercept(). */
		smp_store_release(&rc->msi_intercept, false);
		atomic_dec_return_release(&drv_msi_armed_cnt);
	}
	WRITE_ONCE(rc->msi_pp, NULL);
	raw_spin_unlock_irqrestore(&rc->msi_lock, flags);
}

bool psyche_pcie_msi_intercept(struct dw_pcie_rp *pp, unsigned int irq)
{
	unsigned int ctrl, num_ctrls;
	unsigned long flags;
	bool intercepted = false, first = false;
	int i;

	if (likely(!atomic_read_acquire(&drv_msi_armed_cnt)))
		return false;

	for (i = 0; i < PSYCHE_DRV_NUM_SLOTS; i++) {
		struct psyche_drv_rc *rc = &drv_rc[i];

		/* Pairs with smp_store_release() in psyche_drv_msi_arm(). */
		if (!smp_load_acquire(&rc->msi_intercept) ||
		    READ_ONCE(rc->msi_pp) != pp)
			continue;

		raw_spin_lock_irqsave(&rc->msi_lock, flags);
		if (rc->msi_intercept && rc->msi_pp == pp) {
			intercepted = true;
			num_ctrls = min_t(unsigned int,
					  pp->num_vectors / MAX_MSI_IRQS_PER_CTRL,
					  MAX_MSI_CTRLS);
			for (ctrl = 0; ctrl < num_ctrls; ctrl++) {
				if (pp->msi_irq[ctrl] == (int)irq) {
					if (!(rc->msi_masked_mask & BIT(ctrl))) {
						rc->msi_masked_mask |= BIT(ctrl);
						/*
						 * IRQ_DISABLE_UNLAZY is set on
						 * GICv3 parent SPIs, so this
						 * writes GICD_ICENABLER + RWP
						 * wait before EOI, preventing a
						 * level-high IRQ storm.
						 */
						disable_irq_nosync(irq);
					}
					break;
				}
			}
			first = !rc->msi_woke;
			WRITE_ONCE(rc->msi_woke, true);
		}
		raw_spin_unlock_irqrestore(&rc->msi_lock, flags);
		if (intercepted)
			break;
	}

	if (first) {
		struct device *dev = to_dw_pcie_from_pp(pp)->dev;

		pm_wakeup_dev_event(dev, 0, false);
		if (irq)
			pm_system_irq_wakeup(irq);
		else
			pm_system_wakeup();
	}
	return intercepted;
}

static void psyche_drv_status(struct qcom_pcie *pcie, bool *active,
			      bool *gated, bool *unowned)
{
	struct psyche_drv_rc *rc = psyche_drv_rc_for_pcie(pcie);

	if (!rc) {
		*active = false;
		*gated = false;
		*unowned = false;
		return;
	}
	*active = READ_ONCE(rc->active);
	*gated = READ_ONCE(rc->gated);
	*unowned = READ_ONCE(rc->unowned);
}

static int psyche_drv_rx(struct rpmsg_device *rpdev, void *data, int len,
			 void *priv, u32 src)
{
	struct psyche_drv_ack ack;
	unsigned long flags;
	bool match;
	u32 status, rc_id;
	u16 reply;

	if (READ_ONCE(drv_bus.rpdev) != rpdev)
		return 0;

	while (len >= (int)sizeof(ack)) {
		struct psyche_drv_rc *rc;

		memcpy(&ack, data, sizeof(ack));
		data += sizeof(ack);
		len -= sizeof(ack);
		reply = le16_to_cpu(ack.hdr.reply);
		status = le32_to_cpu(ack.status);
		rc_id = le32_to_cpu(ack.hdr.rc);
		rc = psyche_drv_rc_by_id(rc_id);

		spin_lock_irqsave(&drv_rx_lock, flags);
		match = rc && drv_bus.rpdev == rpdev && rc->waiting &&
			reply == rc->expected &&
			ack.hdr.version == cpu_to_le32(1) &&
			ack.hdr.cmd == cpu_to_le16(10) &&
			ack.hdr.len == cpu_to_le16(4);
		if (match) {
			rc->result = status ? -EREMOTEIO : 0;
			rc->waiting = false;
			complete(&rc->done);
		}
		spin_unlock_irqrestore(&drv_rx_lock, flags);
		if (!match || status)
			dev_warn_ratelimited(&rpdev->dev,
					     "DRV v=%u cmd=%u seq=%u reply=%u len=%u rc=%u status=%#x\n",
					     le32_to_cpu(ack.hdr.version), le16_to_cpu(ack.hdr.cmd),
					     le16_to_cpu(ack.hdr.seq), reply,
					     le16_to_cpu(ack.hdr.len),
					     rc_id, status);
	}
	if (len)
		dev_warn_ratelimited(&rpdev->dev, "DRV trailing bytes=%d\n", len);
	return 0;
}

static int psyche_drv_probe(struct rpmsg_device *rpdev)
{
	const char *label;

	if (of_property_read_string(rpdev->dev.parent->of_node, "label", &label) ||
	    (strcmp(label, "lpass") && strcmp(label, "adsp")))
		return 0;

	mutex_lock(&drv_bind_lock);
	if (!drv_bus.rpdev) {
		spin_lock_irq(&drv_rx_lock);
		WRITE_ONCE(drv_bus.epoch, drv_bus.epoch + 1);
		WRITE_ONCE(drv_bus.rpdev, rpdev);
		spin_unlock_irq(&drv_rx_lock);
		dev_info(&rpdev->dev, "PCIe DRV bound on %s\n", label);
	}
	mutex_unlock(&drv_bind_lock);
	return 0;
}

static void psyche_drv_remove(struct rpmsg_device *rpdev)
{
	bool wake = false;
	int i;

	mutex_lock(&drv_bind_lock);
	spin_lock_irq(&drv_rx_lock);
	if (drv_bus.rpdev == rpdev) {
		WRITE_ONCE(drv_bus.rpdev, NULL);
		WRITE_ONCE(drv_bus.epoch, drv_bus.epoch + 1);
		for (i = 0; i < PSYCHE_DRV_NUM_SLOTS; i++) {
			struct psyche_drv_rc *rc = &drv_rc[i];

			wake |= rc->armed;
			if (rc->waiting) {
				rc->waiting = false;
				rc->result = -ENODEV;
				complete(&rc->done);
			}
		}
	}
	spin_unlock_irq(&drv_rx_lock);
	mutex_unlock(&drv_bind_lock);
	if (wake)
		pm_system_wakeup();
}

static const struct rpmsg_device_id psyche_drv_ids[] = {
	{ .name = "pcie_drv" },
	{}
};

static struct rpmsg_driver psyche_drv_driver = {
	.drv.name = "psyche_pcie_drv",
	.id_table = psyche_drv_ids,
	.probe = psyche_drv_probe,
	.remove = psyche_drv_remove,
	.callback = psyche_drv_rx,
};

static int __init psyche_drv_init(void)
{
	if (!of_machine_is_compatible("xiaomi,psyche"))
		return 0;
	return register_rpmsg_driver(&psyche_drv_driver);
}
late_initcall(psyche_drv_init);

static enum psyche_pcie_link_state psyche_pcie_rc_link_state(struct qcom_pcie *pcie);

static bool psyche_drv_handoff_valid(struct psyche_drv_rc *rc, struct qcom_pcie *pcie,
				     unsigned int mode);

static int psyche_drv_send(struct psyche_drv_rc *rc, struct qcom_pcie *pcie,
			   unsigned int mode, u32 timeout_ms, bool *sent)
{
	bool suspend = mode != 0;
	struct psyche_drv_req req = {
		.hdr.version = cpu_to_le32(1),
		.hdr.cmd = cpu_to_le16(12),
		.hdr.len = cpu_to_le16(16),
		.hdr.rc = cpu_to_le32(rc->cfg->rc_id),
		.op = cpu_to_le32(suspend ? PSYCHE_DRV_SUSPEND : PSYCHE_DRV_RESUME),
		.rc = cpu_to_le32(rc->cfg->rc_id),
		.timeout_ms = cpu_to_le32(suspend ? timeout_ms : 0),
	};
	bool req_sent;
	int ret;

	if (sent)
		*sent = false;

	guard(mutex)(&drv_tx_lock);

	/* The other RC may have held the transport for an entire ACK timeout. */
	if (suspend && !psyche_drv_handoff_valid(rc, pcie, mode))
		return -ECANCELED;

	/* Pin the endpoint through trysend only. Never block remove on an ACK. */
	mutex_lock(&drv_bind_lock);
	if (!drv_bus.rpdev || (!suspend && rc->session != drv_bus.epoch)) {
		mutex_unlock(&drv_bind_lock);
		return -ENOTCONN;
	}
	spin_lock_irq(&drv_rx_lock);
	rc->session = drv_bus.epoch;
	rc->armed = true;
	rc->expected = drv_bus.next++;
	if (drv_bus.next == U16_MAX)
		drv_bus.next = 0;
	req.hdr.seq = cpu_to_le16(rc->expected);
	reinit_completion(&rc->done);
	rc->waiting = true;
	rc->result = -ETIMEDOUT;
	spin_unlock_irq(&drv_rx_lock);
	ret = rpmsg_trysend(drv_bus.rpdev->ept, &req, sizeof(req));
	mutex_unlock(&drv_bind_lock);
	req_sent = !ret;
	if (sent)
		*sent = req_sent;
	if (req_sent)
		wait_for_completion_timeout(&rc->done, msecs_to_jiffies(250));

	spin_lock_irq(&drv_rx_lock);
	if (req_sent)
		ret = rc->session == drv_bus.epoch ? rc->result : -ENODEV;
	rc->waiting = false;
	if ((!suspend && ret != -EBUSY && ret != -EAGAIN) ||
	    (suspend && (!req_sent || ret == -EREMOTEIO)))
		rc->armed = false;
	spin_unlock_irq(&drv_rx_lock);
	return ret;
}

static bool psyche_drv_l12(struct pci_dev *pdev)
{
	u32 ctl;

	return pdev->l1ss && !pci_read_config_dword(pdev, pdev->l1ss + PCI_L1SS_CTL1, &ctl) &&
	       ctl != U32_MAX && (ctl & PCI_L1SS_CTL1_ASPM_L1_2);
}

static int psyche_match_mhi_cntrl(struct device *dev, const void *data)
{
	if (!dev->bus || strcmp(dev->bus->name, "mhi"))
		return 0;
	return container_of(dev, struct mhi_device, dev)->dev_type ==
	       MHI_DEVICE_CONTROLLER;
}

static struct mhi_controller *psyche_drv_find_mhi(struct psyche_drv_rc *rc,
						  struct qcom_pcie *pcie,
						  struct device **mhi_out)
{
	struct pci_bus *root = pcie->pci->pp.bridge->bus;
	struct pci_dev *rp, *ep;
	struct device *mhi;
	struct mhi_controller *c = NULL;

	*mhi_out = NULL;
	rp = pci_get_slot(root, PCI_DEVFN(0, 0));
	ep = rp && rp->subordinate ?
	     pci_get_slot(rp->subordinate, PCI_DEVFN(0, 0)) : NULL;
	if (!ep || strcmp(pci_name(ep), rc->cfg->ep_bdf) ||
	    ep->vendor != rc->cfg->ep_vendor ||
	    ep->device != rc->cfg->ep_device)
		goto out;

	mhi = device_find_child(&ep->dev, NULL, psyche_match_mhi_cntrl);
	if (mhi) {
		c = container_of(mhi, struct mhi_device, dev)->mhi_cntrl;
		*mhi_out = mhi;
	}
out:
	pci_dev_put(ep);
	pci_dev_put(rp);
	return c;
}

static bool psyche_drv_fast_recheck(struct psyche_drv_rc *rc,
				    struct qcom_pcie *pcie)
{
	struct device *mhi = NULL;
	struct mhi_controller *c;
	struct psyche_fast_contract fc;

	c = psyche_drv_find_mhi(rc, pcie, &mhi);
	if (!c)
		return false;
	psyche_mhi_fast_query(c, &fc);
	put_device(mhi);
	return fc.fast_active && fc.ready;
}

static bool psyche_drv_handoff_valid(struct psyche_drv_rc *rc, struct qcom_pcie *pcie,
				     unsigned int mode)
{
	struct mhi_controller *c;
	struct device *mhi = NULL;
	bool ready;

	if (gpiod_get_raw_value(pcie->wake_gpio) != 1 || pm_wakeup_pending() ||
	    READ_ONCE(rc->msi_woke) || psyche_pcie_rc_link_state(pcie) != PSYCHE_PCIE_LINK_UP)
		return false;

	if (mode >= 2) {
		rc->ltssm = readl(pcie->parf + PARF_LTSSM) & 0x3f;
		if (rc->ltssm != 0x14)
			return false;
	}

	if (rc->fast_m3)
		return psyche_drv_fast_recheck(rc, pcie);

	c = psyche_drv_find_mhi(rc, pcie, &mhi);
	ready = c && READ_ONCE(c->dev_state) == MHI_STATE_M3;
	put_device(mhi);
	return ready;
}

static bool psyche_drv_ready(struct psyche_drv_rc *rc, struct qcom_pcie *pcie,
			     bool *is_fast)
{
	struct pci_bus *root = pcie->pci->pp.bridge->bus;
	struct pci_dev *rp, *ep;
	struct device *mhi = NULL;
	struct mhi_controller *c;
	struct psyche_fast_contract fc = {};
	bool ready = false;
	u16 pm, link;
	u32 speed, width;

	if (is_fast)
		*is_fast = false;
	rc->fast_m3 = false;

	rp = pci_get_slot(root, PCI_DEVFN(0, 0));
	ep = rp && rp->subordinate ? pci_get_slot(rp->subordinate, PCI_DEVFN(0, 0)) : NULL;
	if (!ep || strcmp(pci_name(ep), rc->cfg->ep_bdf) ||
	    ep->vendor != rc->cfg->ep_vendor ||
	    ep->device != rc->cfg->ep_device)
		goto out;

	mhi = device_find_child(&ep->dev, NULL, psyche_match_mhi_cntrl);
	if (!mhi)
		goto out;
	c = container_of(mhi, struct mhi_device, dev)->mhi_cntrl;
	psyche_mhi_fast_query(c, &fc);
	if (is_fast)
		*is_fast = fc.fast_active;

	if (!ep->pm_cap || !list_is_singular(&ep->bus->devices) ||
	    !rp->dev.power.is_noirq_suspended || !ep->dev.power.is_noirq_suspended ||
	    pcie_capability_read_word(rp, PCI_EXP_LNKSTA, &link) ||
	    !(link & PCI_EXP_LNKSTA_DLLLA) || (link & PCI_EXP_LNKSTA_LT) ||
	    pci_read_config_word(ep, ep->pm_cap + PCI_PM_CTRL, &pm) ||
	    (pm & PCI_PM_CTRL_STATE_MASK) || !psyche_drv_l12(rp) || !psyche_drv_l12(ep))
		goto put_mhi;

	speed = FIELD_GET(PCI_EXP_LNKSTA_CLS, link);
	width = FIELD_GET(PCI_EXP_LNKSTA_NLW, link);
	if (!speed || speed > 3 || !width || width > rc->cfg->max_lanes)
		goto put_mhi;

	if (fc.fast_active) {
		if (!fc.ready || !pcie->pci->pp.has_msi_ctrl ||
		    pcie->pci->pp.msi_irq[0] <= 0)
			goto put_mhi;
		rc->fast_m3 = true;
		rc->saved_wake_set = fc.saved_wake_set;
	} else {
		if (rc->cfg->require_fast_m3 ||
		    READ_ONCE(c->dev_state) != MHI_STATE_M3)
			goto put_mhi;
		rc->fast_m3 = false;
		rc->saved_wake_set = READ_ONCE(c->wake_set);
	}

	rc->bus = ep->bus;
	rc->speed = speed;
	rc->width = width;
	rc->bw = width * QCOM_PCIE_LINK_SPEED_TO_BW(speed);
	ready = true;
put_mhi:
	put_device(mhi);
out:
	pci_dev_put(ep);
	pci_dev_put(rp);
	return ready;
}

static bool psyche_drv_get_clocks(struct psyche_drv_rc *rc,
				  struct qcom_pcie *pcie)
{
	static const char * const ids[] = {
		"aux", "cfg", "bus_master", "bus_slave", "slave_q2a", "pipe"
	};
	struct qcom_pcie_resources_2_7_0 *res = &pcie->res.v2_7_0;
	struct dw_pcie *pci = pcie->pci;
	struct qcom_pcie_port *port;
	int i, j, count;

	if (pcie->cfg != &cfg_1_9_0 || !list_is_singular(&pcie->ports) ||
	    pci->pp.ecam_enabled || !pci->pp.has_msi_ctrl ||
	    IS_ENABLED(CONFIG_PCI_LOCKLESS_CONFIG) || pci->ops != &dw_pcie_ops)
		return false;

	port = list_first_entry(&pcie->ports, struct qcom_pcie_port, list);
	count = psyche_qmp_drv_clocks(port->phy, rc->clocks);
	if (count < 0)
		return false;

	/* Both clients vote for CFG and PIPE. Balance both sets of references. */
	for (i = 0; i < ARRAY_SIZE(ids); i++) {
		for (j = 0; j < res->num_clks; j++)
			if (res->clks[j].id && !strcmp(res->clks[j].id, ids[i]))
				break;
		if (j == res->num_clks || !res->clks[j].clk)
			return false;
		rc->clocks[count + i] = res->clks[j];
	}
	/* Both PIPE votes must come up last and go away first. */
	rc->num_clocks = count + ARRAY_SIZE(ids);
	for (i = count - 1; i < rc->num_clocks - 2; i++)
		swap(rc->clocks[i], rc->clocks[i + 1]);
	return true;
}

static void psyche_drv_msi_arm(struct psyche_drv_rc *rc, struct dw_pcie *pci,
			       bool block, bool use_wake)
{
	struct dw_pcie_rp *pp = &pci->pp;
	unsigned int ctrl, num_ctrls;
	unsigned long flags;
	u32 masked;

	num_ctrls = min_t(unsigned int,
			  pp->num_vectors / MAX_MSI_IRQS_PER_CTRL,
			  MAX_MSI_CTRLS);

	if (block) {
		if (rc->msi_armed)
			return;
		/*
		 * Disable and synchronize every parent MSI line first. With
		 * IRQ_DISABLE_UNLAZY, GICD_ICENABLER + RWP wait + GICD_ISACTIVER
		 * synchronization prove zero dw_chained_msi_isr instances remain
		 * active before publishing the guarded ownership state.
		 */
		psyche_wifi_msi(pp, false);
		raw_spin_lock_irqsave(&rc->msi_lock, flags);
		rc->msi_masked_mask = 0;
		WRITE_ONCE(rc->msi_woke, false);
		rc->msi_wake_mode = use_wake;
		rc->msi_armed = true;
		WRITE_ONCE(rc->msi_pp, use_wake ? pp : NULL);
		if (use_wake) {
			/* Publish msi_pp before enabling lockless intercept fast-path. */
			smp_store_release(&rc->msi_intercept, true);
			atomic_inc_return_release(&drv_msi_armed_cnt);
		}
		raw_spin_unlock_irqrestore(&rc->msi_lock, flags);
		if (use_wake)
			psyche_wifi_msi(pp, true);
		return;
	}

	if (!rc->msi_armed)
		return;

	if (!rc->msi_wake_mode) {
		raw_spin_lock_irqsave(&rc->msi_lock, flags);
		rc->msi_armed = false;
		WRITE_ONCE(rc->msi_pp, NULL);
		raw_spin_unlock_irqrestore(&rc->msi_lock, flags);
		psyche_wifi_msi(pp, true);
		return;
	}

	raw_spin_lock_irqsave(&rc->msi_lock, flags);
	if (rc->msi_intercept) {
		/* Pairs with smp_load_acquire() in psyche_pcie_msi_intercept(). */
		smp_store_release(&rc->msi_intercept, false);
		atomic_dec_return_release(&drv_msi_armed_cnt);
	}
	WRITE_ONCE(rc->msi_pp, NULL);
	masked = rc->msi_masked_mask;
	rc->msi_masked_mask = 0;
	rc->msi_armed = false;
	rc->msi_wake_mode = false;
	raw_spin_unlock_irqrestore(&rc->msi_lock, flags);

	/* Re-enable only the exact parent lines masked by the intercept ISR. */
	for (ctrl = 0; ctrl < num_ctrls; ctrl++) {
		if ((masked & BIT(ctrl)) && pp->msi_irq[ctrl] > 0) {
			synchronize_irq(pp->msi_irq[ctrl]);
			enable_irq(pp->msi_irq[ctrl]);
		}
	}
}

/* Permanently silence all parent MSI lines after unconfirmed DRV reclaim. */
static void psyche_drv_msi_lockdown(struct psyche_drv_rc *rc,
				    struct dw_pcie *pci)
{
	struct dw_pcie_rp *pp = &pci->pp;
	unsigned int ctrl, num_ctrls;
	unsigned long flags;

	if (!rc->msi_armed) {
		psyche_wifi_msi(pp, false);
		return;
	}
	if (!rc->msi_wake_mode)
		return;

	num_ctrls = min_t(unsigned int,
			  pp->num_vectors / MAX_MSI_IRQS_PER_CTRL,
			  MAX_MSI_CTRLS);
	for (ctrl = 0; ctrl < num_ctrls; ctrl++) {
		if (pp->msi_irq[ctrl] <= 0)
			continue;
		raw_spin_lock_irqsave(&rc->msi_lock, flags);
		if (!(rc->msi_masked_mask & BIT(ctrl))) {
			rc->msi_masked_mask |= BIT(ctrl);
			disable_irq_nosync(pp->msi_irq[ctrl]);
		}
		raw_spin_unlock_irqrestore(&rc->msi_lock, flags);
		synchronize_irq(pp->msi_irq[ctrl]);
	}

	raw_spin_lock_irqsave(&rc->msi_lock, flags);
	if (rc->msi_intercept) {
		/* Pairs with smp_load_acquire() in psyche_pcie_msi_intercept(). */
		smp_store_release(&rc->msi_intercept, false);
		atomic_dec_return_release(&drv_msi_armed_cnt);
	}
	WRITE_ONCE(rc->msi_pp, NULL);
	raw_spin_unlock_irqrestore(&rc->msi_lock, flags);
}

static void psyche_drv_ops_guard(struct psyche_drv_rc *rc, struct dw_pcie *pci,
				 bool block)
{
	struct dw_pcie_rp *pp = &pci->pp;
	struct pci_bus *root = pp->bridge->bus;

	if (block == rc->ops_guarded)
		return;

	/* Reuse the per-host DBI/config guards without entering Wi-Fi L2. */
	if (block) {
		rc->child_ops = pci_bus_set_ops(rc->bus, &psyche_offline_ops);
		rc->root_ops = pci_bus_set_ops(root, &psyche_offline_ops);
		psyche_wifi_quiet(pci, true);
	} else {
		psyche_wifi_quiet(pci, false);
		dw_pcie_msi_init(pp);
		pci_bus_set_ops(root, rc->root_ops);
		pci_bus_set_ops(rc->bus, rc->child_ops);
	}
	rc->ops_guarded = block;
}

static int psyche_drv_reclaim(struct psyche_drv_rc *rc, struct qcom_pcie *pcie)
{
	struct device *dev = pcie->pci->dev;
	void __iomem *reg = pcie->parf + PSYCHE_PARF_DRV;
	int ret, i;

	for (i = 0; i < 3; i++) {
		ret = psyche_drv_send(rc, pcie, 0, 0, NULL);
		if (ret != -EBUSY && ret != -EAGAIN)
			break;
		usleep_range(1000, 2000);
	}
	if (ret) {
		spin_lock_irq(&drv_rx_lock);
		rc->armed = false;
		spin_unlock_irq(&drv_rx_lock);
		psyche_drv_msi_lockdown(rc, pcie->pci);
		if (pcie->pci->ops == &dw_pcie_ops)
			psyche_drv_ops_guard(rc, pcie->pci, true);
		WRITE_ONCE(rc->active, true);
		WRITE_ONCE(rc->unowned, true);
		dev_err(dev, "DRV rc=%u reclaim unconfirmed: %d, disabling handoff\n",
			rc->cfg->rc_id, ret);
		psyche_drv_disable_mode(rc);
		return ret;
	}

	/* Kona clears these separately, flushing each posted write. */
	writel(readl(reg) & ~BIT(1), reg);
	readl(reg);
	writel(readl(reg) & ~BIT(3), reg);
	readl(reg);
	WRITE_ONCE(rc->unowned, false);
	return 0;
}

/*
 * Kona fast-suspend Gen1 scaling (RC2 only; stock skips QCA6390 0x1101).
 * Hold L0 across link retrain so L1.2 exit latency cannot race with
 * PCI_EXP_LNKSTA_LT polling, and verify both negotiated speed and link width.
 */
static int psyche_drv_speed(struct psyche_drv_rc *rc, u16 speed)
{
	struct pci_dev *rp = rc->bus->self;
	unsigned long deadline;
	bool l0_held = false;
	u16 link = 0;
	int ret;

#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	if (rc->cfg->rc_id == 2) {
		u32 before, after, wait_us;
		int l0_ret;

		l0_ret = psyche_pcie2_l0_acquire(&before, &after, &wait_us);
		if (l0_ret == -ENOLINK)
			return -EIO;
		if (!l0_ret)
			l0_held = true;
	}
#endif
	if (pcie_capability_clear_and_set_word(rp, PCI_EXP_LNKCTL2, PCI_EXP_LNKCTL2_TLS,
					       speed)) {
		ret = -EIO;
		goto out;
	}
	ret = pcie_retrain_link(rp, true);
	if (ret)
		goto out;

	deadline = jiffies + msecs_to_jiffies(50);
	for (;;) {
		if (pcie_capability_read_word(rp, PCI_EXP_LNKSTA, &link) ||
		    !(link & PCI_EXP_LNKSTA_DLLLA)) {
			ret = -EIO;
			goto out;
		}
		if (!(link & PCI_EXP_LNKSTA_LT) &&
		    FIELD_GET(PCI_EXP_LNKSTA_CLS, link) == speed &&
		    (!rc->width || FIELD_GET(PCI_EXP_LNKSTA_NLW, link) == rc->width)) {
			ret = 0;
			goto out;
		}
		if (time_after_eq(jiffies, deadline)) {
			ret = -EIO;
			goto out;
		}
		usleep_range(500, 1000);
	}
out:
#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	if (l0_held)
		psyche_pcie2_l0_release();
#endif
	return ret;
}

static void psyche_drv_timer_load(void __iomem *parf, u32 val)
{
	u32 base = val & ~BIT(31);

	/* Match Kona L1SS_TMR BIT(31) load pulse so stale ADSP timeout clears. */
	writel(BIT(31), parf + PSYCHE_PARF_TIMER);
	readl(parf + PSYCHE_PARF_TIMER);
	usleep_range(3, 4);
	if (base) {
		writel(BIT(31) | base, parf + PSYCHE_PARF_TIMER);
		readl(parf + PSYCHE_PARF_TIMER);
		usleep_range(1, 2);
	}
	writel(base, parf + PSYCHE_PARF_TIMER);
	readl(parf + PSYCHE_PARF_TIMER);
}

static int psyche_drv_timer_prepare(struct psyche_drv_rc *rc,
				    struct qcom_pcie *pcie)
{
	void __iomem *parf = pcie->parf;

	rc->debug = readl(parf + PSYCHE_PARF_DEBUG);
	rc->timer = readl(parf + PSYCHE_PARF_TIMER);
	if (rc->debug == U32_MAX || rc->timer == U32_MAX)
		return -EIO;
	rc->timer_saved = true;
	writel(rc->debug & ~BIT(0), parf + PSYCHE_PARF_DEBUG);
	readl(parf + PSYCHE_PARF_DEBUG);
	writel(0, parf + PSYCHE_PARF_TIMER);
	readl(parf + PSYCHE_PARF_TIMER);
	return 0;
}

static void psyche_drv_timer_restore(struct psyche_drv_rc *rc,
				     struct qcom_pcie *pcie)
{
	void __iomem *parf = pcie->parf;

	if (!rc->timer_saved)
		return;
	rc->timer_saved = false;
	psyche_drv_timer_load(parf, rc->timer);
	writel(rc->debug, parf + PSYCHE_PARF_DEBUG);
	readl(parf + PSYCHE_PARF_DEBUG);
}

static int psyche_drv_unscale(struct psyche_drv_rc *rc, struct qcom_pcie *pcie)
{
	int ret = 0;

	if (!rc->scaled)
		return 0;
	rc->scaled = false;
	if (rc->speed != PCI_EXP_LNKCTL2_TLS_2_5GT) {
		ret = psyche_drv_speed(rc, rc->speed);
		if (pcie_capability_clear_and_set_word(rc->bus->self, PCI_EXP_LNKCTL2,
						       PCI_EXP_LNKCTL2_TLS, rc->target))
			ret = -EIO;
	}
	return ret;
}

static int psyche_drv_scale(struct psyche_drv_rc *rc, struct qcom_pcie *pcie)
{
	u16 ctl;
	int ret = 0;

	if (pcie_capability_read_word(rc->bus->self, PCI_EXP_LNKCTL2, &ctl))
		return -EIO;
	rc->target = ctl & PCI_EXP_LNKCTL2_TLS;
	if (!rc->target)
		return -EIO;
	rc->scaled = true;
	if (rc->speed != PCI_EXP_LNKCTL2_TLS_2_5GT)
		ret = psyche_drv_speed(rc, PCI_EXP_LNKCTL2_TLS_2_5GT);
	return ret;
}

#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
static bool psyche_drv_is_scaled(struct qcom_pcie *pcie)
{
	struct psyche_drv_rc *rc = psyche_drv_rc_for_pcie(pcie);

	return rc && READ_ONCE(rc->scaled);
}

static int psyche_drv_unscale_pcie(struct qcom_pcie *pcie)
{
	struct psyche_drv_rc *rc = psyche_drv_rc_for_pcie(pcie);

	return rc ? psyche_drv_unscale(rc, pcie) : 0;
}

static void psyche_drv_unscale_abort(struct qcom_pcie *pcie)
{
	struct psyche_drv_rc *rc = psyche_drv_rc_for_pcie(pcie);

	if (rc)
		rc->scaled = false;
}
#endif

static bool psyche_drv_abort(struct psyche_drv_rc *rc, struct qcom_pcie *pcie)
{
	return gpiod_get_raw_value(pcie->wake_gpio) != 1 || pm_wakeup_pending() ||
	       READ_ONCE(rc->msi_woke) || READ_ONCE(drv_bus.epoch) != rc->session;
}

static int psyche_drv_restore_clocks(struct psyche_drv_rc *rc)
{
	int i, ret;

	for (i = 0; i < 3; i++) {
		ret = clk_bulk_prepare_enable(rc->num_clocks, rc->clocks);
		if (!ret)
			return 0;
		usleep_range(1000, 2000);
	}
	psyche_drv_disable_mode(rc);
	return ret;
}

static u32 psyche_drv_wait_l1_idle(struct psyche_drv_rc *rc, struct qcom_pcie *pcie)
{
	ktime_t start = ktime_get();
	u32 state, ms = 20;

	if (!rc->cfg->rc_id)
		ms = clamp(READ_ONCE(psyche_drv_rc0_l1_wait_ms), 5U, 200U);

	readl_poll_timeout(pcie->parf + PARF_LTSSM, state,
			   (state & 0x3f) == 0x14 ||
			   !dw_pcie_link_up(pcie->pci) ||
			   pm_wakeup_pending() ||
			   gpiod_get_raw_value(pcie->wake_gpio) != 1,
			   250, ms * USEC_PER_MSEC);
	rc->ltssm = state & 0x3f;
	return ktime_us_delta(ktime_get(), start);
}

static int psyche_drv_suspend(struct qcom_pcie *pcie)
{
	struct psyche_drv_rc *rc;
	struct device *dev = pcie->pci->dev;
	bool sent = false, fast = false, ready, use_msi_wake;
	unsigned int mode;
	const char *stage = "ready";
	u32 drv_timeout_ms, wait_us = 0;
	int ret;

	if (pm_suspend_target_state != PM_SUSPEND_TO_IDLE ||
	    !of_machine_is_compatible("xiaomi,psyche"))
		return 0;

	rc = psyche_drv_rc_for_pcie(pcie);
	if (!rc)
		return 0;

	mode = psyche_drv_get_mode(rc);
	if (!mode)
		return 0;

	WRITE_ONCE(rc->msi_woke, false);
	rc->ltssm = U32_MAX;
	ready = psyche_drv_ready(rc, pcie, &fast);

	if (!pcie->wake_registered || !pcie->wake_gpio ||
	    (rc->cfg->rc_id == 0 && !pcie->wake_irq_armed)) {
		if (fast && mode >= 2)
			goto unwind;
		return 0;
	}

	if (gpiod_get_raw_value(pcie->wake_gpio) != 1 || pm_wakeup_pending()) {
		if (fast)
			goto unwind;
		return 0;
	}

	if (!ready) {
		if (fast)
			goto unwind;
		return 0;
	}

	stage = "prepare";
	if (mode >= 2 && !psyche_drv_get_clocks(rc, pcie)) {
		if (fast)
			goto unwind;
		return 0;
	}

	if (!READ_ONCE(drv_bus.rpdev)) {
		if (fast && mode >= 2)
			goto unwind;
		return 0;
	}

	if (mode >= 2 && psyche_drv_timer_prepare(rc, pcie)) {
		dev_warn(dev, "DRV rc=%u skip mode=%u PARF timer read failed\n",
			 rc->cfg->rc_id, mode);
		if (fast)
			goto unwind;
		return 0;
	}
	stage = "scale";
	if (mode == 3 && rc->cfg->allow_scale &&
	    (psyche_drv_scale(rc, pcie) || !dw_pcie_link_up(pcie->pci) ||
	     pm_wakeup_pending() ||
	     gpiod_get_raw_value(pcie->wake_gpio) != 1))
		goto unwind;

	if (mode >= 2) {
		stage = "l1";
		wait_us = psyche_drv_wait_l1_idle(rc, pcie);
		if (rc->ltssm != 0x14 || !dw_pcie_link_up(pcie->pci) ||
		    pm_wakeup_pending() ||
		    gpiod_get_raw_value(pcie->wake_gpio) != 1) {
			if (rc->scaled || fast)
				goto unwind;
			psyche_drv_timer_restore(rc, pcie);
			return 0;
		}
	}

	stage = "fast-m3";
	if (rc->fast_m3 && !psyche_drv_fast_recheck(rc, pcie))
		goto unwind;

	/* Match stock conditional DRV timeout: rc->cfg->timeout_ms when !wake_set, else 0. */
	drv_timeout_ms = rc->saved_wake_set ? 0 : rc->cfg->timeout_ms;
	use_msi_wake = READ_ONCE(psyche_drv_msi_wake);

	/* Protect parent MSI before transferring RC ownership to DRV. */
	stage = "msi";
	psyche_drv_msi_arm(rc, pcie->pci, true, use_msi_wake);
	if (READ_ONCE(rc->msi_woke) || pm_wakeup_pending()) {
		psyche_drv_msi_arm(rc, pcie->pci, false, false);
		goto unwind;
	}

	stage = "send";
	{
		int tries;

		for (tries = 0; tries < 3; tries++) {
			ret = psyche_drv_send(rc, pcie, mode, drv_timeout_ms, &sent);
			if (sent || (ret != -EBUSY && ret != -EAGAIN) ||
			    psyche_drv_abort(rc, pcie))
				break;
			usleep_range(1000, 2000);
		}
	}
	if (ret == -ECANCELED && !sent) {
		psyche_drv_msi_arm(rc, pcie->pci, false, false);
		goto unwind;
	}
	if (ret) {
		dev_warn(dev, "DRV rc=%u fallback mode=%u sent=%d ret=%d clocks on\n",
			 rc->cfg->rc_id, mode, sent, ret);
		/*
		 * Only an unsent request or explicit rejection (-EREMOTEIO)
		 * leaves AP ownership certain; timeout or session loss after
		 * send must reclaim or stay guarded as unowned.
		 */
		if (sent && ret != -EREMOTEIO && psyche_drv_reclaim(rc, pcie))
			return -EIO;
		psyche_drv_msi_arm(rc, pcie->pci, false, false);
		psyche_drv_timer_restore(rc, pcie);
		if (psyche_drv_unscale(rc, pcie) || (fast && mode >= 2))
			goto busy;
		return 0;
	}

	stage = "ack";
	if (psyche_drv_abort(rc, pcie) ||
	    (rc->fast_m3 && !psyche_drv_fast_recheck(rc, pcie)))
		goto cancel;

	if (mode >= 2) {
		stage = "gate";
		psyche_drv_ops_guard(rc, pcie->pci, true);
		/* Keep PHY power, resets, PERST, TBU and external reference intact. */
		clk_bulk_disable_unprepare(rc->num_clocks, rc->clocks);
		WRITE_ONCE(rc->gated, true);
		ret = icc_set_bw(pcie->icc_mem, 0, 0);
		if (ret || psyche_drv_abort(rc, pcie)) {
			ret = icc_set_bw(pcie->icc_mem, 0, rc->bw);
			if (ret)
				dev_err(dev, "DRV rc=%u bandwidth rollback failed: %d\n",
					rc->cfg->rc_id, ret);
			ret = psyche_drv_restore_clocks(rc);
			if (ret) {
				WRITE_ONCE(rc->active, true);
				WRITE_ONCE(rc->unowned, true);
				psyche_drv_msi_lockdown(rc, pcie->pci);
				dev_crit(dev, "DRV rc=%u clock rollback failed: %d, DBI blocked\n",
					 rc->cfg->rc_id, ret);
				return -EIO;
			}
			WRITE_ONCE(rc->gated, false);
			if (psyche_drv_reclaim(rc, pcie))
				return -EIO;
			psyche_drv_ops_guard(rc, pcie->pci, false);
			psyche_drv_msi_arm(rc, pcie->pci, false, false);
			goto unwind;
		}
	}
	WRITE_ONCE(rc->active, true);
	return 0;

cancel:
	if (psyche_drv_reclaim(rc, pcie))
		return -EIO;
	psyche_drv_msi_arm(rc, pcie->pci, false, false);
unwind:
	psyche_drv_timer_restore(rc, pcie);
	ret = psyche_drv_unscale(rc, pcie);
	if (ret)
		dev_err(dev, "DRV rc=%u suspend unwind link speed restore failed: %d\n",
			rc->cfg->rc_id, ret);
busy:
	qcom_pcie_icc_opp_update(pcie);
	dev_info_ratelimited(dev, "DRV rc=%u unwind stage=%s ltssm=%#x wait_us=%u msi_woke=%d wake_pend=%d wake_gpio=%d\n",
			     rc->cfg->rc_id, stage, rc->ltssm, wait_us,
			     READ_ONCE(rc->msi_woke), pm_wakeup_pending(),
			     pcie->wake_gpio ? gpiod_get_raw_value(pcie->wake_gpio) : -1);
	return -EBUSY;
}

static int psyche_drv_resume(struct qcom_pcie *pcie)
{
	struct psyche_drv_rc *rc = psyche_drv_rc_for_pcie(pcie);
	struct device *dev = pcie->pci->dev;
	int ret, bw_ret = 0;

	if (!rc || !rc->active)
		return 0;

	if (rc->unowned)
		return -EIO;

	if (rc->gated) {
		bw_ret = icc_set_bw(pcie->icc_mem, 0, rc->bw);
		if (bw_ret)
			dev_err(dev, "DRV rc=%u bandwidth restore failed: %d\n",
				rc->cfg->rc_id, bw_ret);
		ret = psyche_drv_restore_clocks(rc);
		if (ret) {
			dev_crit(dev, "DRV rc=%u clock restore failed: %d, DBI blocked\n",
				 rc->cfg->rc_id, ret);
			return ret;
		}
	}
	ret = psyche_drv_reclaim(rc, pcie);
	if (ret)
		return ret;
	if (rc->gated)
		psyche_drv_ops_guard(rc, pcie->pci, false);
	psyche_drv_msi_arm(rc, pcie->pci, false, false);
	psyche_drv_timer_restore(rc, pcie);
	WRITE_ONCE(rc->gated, false);
	WRITE_ONCE(rc->active, false);
#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	if (bw_ret && rc->scaled)
		psyche_drv_unscale(rc, pcie);
#else
	if (rc->scaled && psyche_drv_unscale(rc, pcie))
		ret = -EIO;
	return ret ?: bw_ret;
#endif
	return bw_ret;
}

static int psyche_pcie_suspend_late(struct device *dev)
{
	struct qcom_pcie *pcie = dev_get_drvdata(dev);
	int ret;

	if (!pcie || pm_suspend_target_state != PM_SUSPEND_TO_IDLE ||
	    !of_machine_is_compatible("xiaomi,psyche") ||
	    strcmp(dev_name(dev), "1c00000.pcie") ||
	    !pcie->wake_registered || !pcie->wake_gpio || pcie->wake_irq <= 0 ||
	    !device_may_wakeup(dev) || pcie->suspended || pcie->wifi_bus ||
	    pcie->pci->ops != &dw_pcie_ops ||
	    READ_ONCE(drv_rc[PSYCHE_DRV_SLOT_RC0].unowned))
		return 0;

	if (!psyche_drv_fast_recheck(&drv_rc[PSYCHE_DRV_SLOT_RC0], pcie))
		return 0;

	if (gpiod_get_raw_value(pcie->wake_gpio) != 1)
		return -EBUSY;

	/* Clear any stale GICv3 edge latched while Wi-Fi was OFF / in L2. */
	irq_set_irqchip_state(pcie->wake_irq, IRQCHIP_STATE_PENDING, false);
	ret = enable_irq_wake(pcie->wake_irq);
	if (ret) {
		dev_warn(dev, "WAKE# enable_irq_wake failed: %d\n", ret);
		return 0;
	}
	enable_irq(pcie->wake_irq);
	pcie->wake_irq_armed = true;
	return 0;
}

static int psyche_pcie_resume_early(struct device *dev)
{
	struct qcom_pcie *pcie = dev_get_drvdata(dev);

	if (!pcie || !pcie->wake_irq_armed)
		return 0;

	disable_irq_wake(pcie->wake_irq);
	disable_irq(pcie->wake_irq);
	pcie->wake_irq_armed = false;
	return 0;
}
#else
static void psyche_drv_msi_setup(struct qcom_pcie *pcie)
{
}

static void psyche_drv_msi_release(struct qcom_pcie *pcie)
{
}

#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
static bool psyche_drv_is_scaled(struct qcom_pcie *pcie)
{
	return false;
}

static int psyche_drv_unscale_pcie(struct qcom_pcie *pcie)
{
	return 0;
}

static void psyche_drv_unscale_abort(struct qcom_pcie *pcie)
{
}
#endif

static int psyche_drv_suspend(struct qcom_pcie *pcie)
{
	return 0;
}

static void psyche_drv_status(struct qcom_pcie *pcie, bool *active,
			      bool *gated, bool *unowned)
{
	*active = false;
	*gated = false;
	*unowned = false;
}

static int psyche_drv_resume(struct qcom_pcie *pcie)
{
	return 0;
}

static int psyche_pcie_suspend_late(struct device *dev)
{
	return 0;
}

static int psyche_pcie_resume_early(struct device *dev)
{
	return 0;
}
#endif

static struct qcom_pcie *psyche_pcie0;
static struct qcom_pcie *psyche_pcie2;

static bool psyche_mmio_ok(struct qcom_pcie *pcie)
{
	bool suspended = READ_ONCE(pcie->suspended);
	bool ops_ok = READ_ONCE(pcie->pci->ops) == &dw_pcie_ops;
	bool active = false, gated = false, unowned = false;

	if (pcie == READ_ONCE(psyche_pcie0) || pcie == READ_ONCE(psyche_pcie2))
		psyche_drv_status(pcie, &active, &gated, &unowned);

	return !suspended && ops_ok && pcie->parf && !active && !gated && !unowned;
}

static __maybe_unused enum psyche_pcie_link_state psyche_pcie_rc_link_state(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci;
	u16 cap, link;

	if (!pcie || !psyche_mmio_ok(pcie) ||
	    READ_ONCE(pcie->mission_quiesced))
		return PSYCHE_PCIE_LINK_UNKNOWN;

	pci = pcie->pci;
	if (!pci->dbi_base)
		return PSYCHE_PCIE_LINK_UNKNOWN;
	cap = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	if (!cap)
		return PSYCHE_PCIE_LINK_UNKNOWN;

	link = readw(pci->dbi_base + cap + PCI_EXP_LNKSTA);
	if (link == U16_MAX)
		return PSYCHE_PCIE_LINK_UNKNOWN;

	/* L1 exit can assert LT during Recovery while the data link stays active. */
	if (link & PCI_EXP_LNKSTA_DLLLA)
		return PSYCHE_PCIE_LINK_UP;
	if (link & PCI_EXP_LNKSTA_LT)
		return PSYCHE_PCIE_LINK_UNKNOWN;

	return PSYCHE_PCIE_LINK_DOWN;
}

#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
static unsigned int db_mode = 1;

static int psyche_l0_db_mode_set(const char *val, const struct kernel_param *kp)
{
	unsigned int mode;
	int ret;

	ret = kstrtouint(val, 0, &mode);
	if (ret || mode > 1)
		return -EINVAL;

	WRITE_ONCE(db_mode, mode);
	return 0;
}

static const struct kernel_param_ops psyche_l0_db_mode_ops = {
	.set = psyche_l0_db_mode_set,
	.get = param_get_uint,
};
module_param_cb(psyche_l0_db_mode, &psyche_l0_db_mode_ops, &db_mode, 0644);
MODULE_PARM_DESC(psyche_l0_db_mode, "SDX55M EFS doorbells: 0 direct, 1 require L0");

static DEFINE_MUTEX(psyche_l0_lock);
static unsigned int l0_users;
static bool l0_restore_pending;
static u32 saved_req;

unsigned int psyche_l0_db_mode(void)
{
	return READ_ONCE(db_mode);
}

static bool psyche_l0_ready(struct qcom_pcie *pcie)
{
	return pcie && psyche_mmio_ok(pcie) &&
	       !READ_ONCE(pcie->mission_quiesced) &&
	       dw_pcie_link_up(pcie->pci);
}

/* Lockless atomic check used right before BAR0 DB writes under MHI PM exclusion. */
bool psyche_pcie2_link_ready(void)
{
	return psyche_l0_ready(READ_ONCE(psyche_pcie2));
}

enum psyche_pcie_link_state psyche_pcie2_link_state(void)
{
	return psyche_pcie_rc_link_state(READ_ONCE(psyche_pcie2));
}
EXPORT_SYMBOL_GPL(psyche_pcie2_link_state);

static bool psyche_pcie_rc_resume_ready(struct qcom_pcie *pcie)
{
	return psyche_pcie_rc_link_state(pcie) == PSYCHE_PCIE_LINK_UP;
}

bool psyche_pcie0_resume_ready(void)
{
	return psyche_pcie_rc_resume_ready(READ_ONCE(psyche_pcie0));
}

bool psyche_pcie2_resume_ready(void)
{
	return psyche_pcie_rc_resume_ready(READ_ONCE(psyche_pcie2));
}
EXPORT_SYMBOL_GPL(psyche_pcie2_resume_ready);

/* Direct mode runs under MHI PM exclusion and cannot take a mutex. */
u32 psyche_pcie2_ltssm(void)
{
	struct qcom_pcie *pcie = READ_ONCE(psyche_pcie2);

	if (!psyche_l0_ready(pcie))
		return U32_MAX;

	return readl(pcie->parf + PARF_LTSSM) & 0x3f;
}

static bool psyche_l0_restore(struct qcom_pcie *pcie)
{
	void __iomem *pm = pcie->parf + PARF_PM_CTRL;

	writel((readl(pm) & ~REQ_NOT_ENTR_L1) | saved_req, pm);
	if ((readl(pm) & REQ_NOT_ENTR_L1) != saved_req) {
		dev_err(pcie->pci->dev, "PARF L1 restore failed\n");
		return false;
	}
	WRITE_ONCE(l0_restore_pending, false);
	return true;
}

static void psyche_pcie2_l0_try_restore(struct qcom_pcie *pcie)
{
	if (!READ_ONCE(l0_restore_pending))
		return;

	guard(mutex)(&psyche_l0_lock);
	guard(mutex)(&psyche_host_lock);
	if (l0_users || !l0_restore_pending || pcie != psyche_pcie2 ||
	    !psyche_l0_ready(pcie))
		return;

	psyche_l0_restore(pcie);
}

static int psyche_pcie2_l0_acquire_timeout(u32 *before, u32 *after,
					   u32 *wait_us, u32 timeout_us)
{
	struct qcom_pcie *pcie;
	void __iomem *pm;
	ktime_t start;
	int ret = -EIO;

	*before = *after = U32_MAX;
	*wait_us = 0;
	guard(mutex)(&psyche_l0_lock);
	guard(mutex)(&psyche_host_lock);
	pcie = psyche_pcie2;
	if (!pcie || !psyche_mmio_ok(pcie) ||
	    READ_ONCE(pcie->mission_quiesced))
		return -ENODEV;
	if (!dw_pcie_link_up(pcie->pci))
		return -ENOLINK;

	*before = readl(pcie->parf + PARF_LTSSM) & 0x3f;
	if (!l0_users) {
		pm = pcie->parf + PARF_PM_CTRL;
		if (l0_restore_pending) {
			/* Restore the preserved PARF L1 snapshot first. */
			if (!psyche_l0_restore(pcie))
				return -EIO;
			*before = readl(pcie->parf + PARF_LTSSM) & 0x3f;
		} else {
			saved_req = readl(pm) & REQ_NOT_ENTR_L1;
		}

		/*
		 * Hold L0 via PARF_PM_CTRL.REQ_NOT_ENTR_L1 only; clearing RP
		 * PCI_EXP_LNKCTL_ASPM_L1 alone while EP L1 and L1.2 remain
		 * enabled violates PCIe r6.2 sec 5.5.4.
		 */
		writel(readl(pm) | REQ_NOT_ENTR_L1, pm);
		if (!(readl(pm) & REQ_NOT_ENTR_L1))
			goto restore;
	}

	start = ktime_get();
	do {
		*after = readl(pcie->parf + PARF_LTSSM) & 0x3f;
		*wait_us = ktime_us_delta(ktime_get(), start);
		if (!dw_pcie_link_up(pcie->pci)) {
			ret = -ENOLINK;
			goto failed;
		}
		if (*after == 0x11) {
			l0_users++;
			return 0;
		}
		if (*wait_us >= timeout_us)
			break;
		if (*wait_us < 2000)
			usleep_range(50, 100);
		else
			usleep_range(200, 500);
	} while (true);

	ret = -ETIMEDOUT;
failed:
	if (l0_users)
		return ret;
restore:
	if (!psyche_l0_ready(pcie) || !psyche_l0_restore(pcie))
		WRITE_ONCE(l0_restore_pending, true);
	return ret;
}

int psyche_pcie2_l0_acquire(u32 *before, u32 *after, u32 *wait_us)
{
	return psyche_pcie2_l0_acquire_timeout(before, after, wait_us, 50000);
}

void psyche_pcie2_l0_release(void)
{
	struct qcom_pcie *pcie;

	guard(mutex)(&psyche_l0_lock);
	guard(mutex)(&psyche_host_lock);
	if (WARN_ON_ONCE(!l0_users))
		return;
	if (--l0_users)
		return;

	pcie = psyche_pcie2;
	if (!psyche_l0_ready(pcie) || !psyche_l0_restore(pcie))
		WRITE_ONCE(l0_restore_pending, true);
}

static unsigned int psyche_mission_cycle = 2;
module_param(psyche_mission_cycle, uint, 0444);
MODULE_PARM_DESC(psyche_mission_cycle, "SDX55M first AMSS: 0 skip, 1 M3, 2 M3 and PCIe L2");

bool psyche_mission_registered(void)
{
	guard(mutex)(&psyche_host_lock);
	return psyche_pcie2 && !psyche_pcie2->suspended;
}

unsigned int psyche_mission_mode(void)
{
	return psyche_mission_cycle <= 2 ? psyche_mission_cycle : 0;
}

static bool psyche_mission_ready(struct qcom_pcie *pcie, struct pci_dev *ep)
{
	struct pci_dev *rp = pci_upstream_bridge(ep);
	struct dw_pcie *pci = pcie->pci;
	struct dw_pcie_rp *pp = &pci->pp;
	bool single = list_is_singular(&pcie->ports);
	struct qcom_pcie_port *port = single ?
		list_first_entry(&pcie->ports, struct qcom_pcie_port, list) : NULL;
	int raw = port && port->reset ? gpiod_get_raw_value_cansleep(port->reset) : -ENODEV;
	bool active_low = port && port->reset && gpiod_is_active_low(port->reset);
	bool mmio = psyche_mmio_ok(pcie);
	bool up = mmio && dw_pcie_link_up(pci);
	bool one_ep = list_is_singular(&ep->bus->devices);
	bool root = rp && rp->bus == pp->bridge->bus;
	bool kona = pcie->cfg == &cfg_1_9_0;
	int count = atomic_read(&ep->enable_cnt);
	u32 pm = U32_MAX, ctrl = U32_MAX;
	bool released;

	/* msm_gpio_get samples IN even when GPIO85 is driven by OE/OUT. */
	released = raw == 1 || psyche_perst_driven_high();
	if (mmio && pci->elbi_base) {
		pm = readl(pcie->parf + PARF_PM_STTS);
		ctrl = readl(pci->elbi_base + ELBI_SYS_CTRL);
	}

	if (root && !strcmp(pci_name(rp), "0002:00:00.0") &&
	    !strcmp(pci_name(ep), "0002:01:00.0") && ep->vendor == PCI_VENDOR_ID_QCOM &&
	    ep->device == 0x0306 && !ep->is_physfn && one_ep && single && kona &&
	    mmio && pci->elbi_base && !pp->ecam_enabled &&
	    !IS_ENABLED(CONFIG_PCI_LOCKLESS_CONFIG) &&
	    pp->has_msi_ctrl && pp->msi_irq[0] > 0 && pp->msi_data == 0x20000000 &&
	    ep->msi_enabled && ep->msi_cap && ep->pm_cap && !ep->state_saved &&
	    count == 1 && ep->current_state == PCI_D0 && rp->current_state == PCI_D0 && up &&
	    active_low && released && !(pm & PM_ENTER_L23) && !(ctrl & ELBI_PME_TURN_OFF))
		return true;

	dev_warn(&ep->dev, "mission link prerequisites unavailable\n");
	return false;
}

static int psyche_mission_train(struct qcom_pcie *pcie, bool *rc_ready)
{
	struct dw_pcie *pci = pcie->pci;
	struct dw_pcie_rp *pp = &pci->pp;
	int ret, i;

	for (i = 0; i < 2; i++) {
		qcom_pcie_host_deinit(pp);
		pcie->suspended = true;
		ret = qcom_pcie_host_init(pp);
		if (ret) {
			dev_warn(pci->dev, "mission host init failed %d, retrying\n", ret);
			ret = qcom_pcie_host_init(pp);
			if (ret)
				return ret;
		}
		pcie->suspended = false;
		psyche_wifi_quiet(pci, false);
		/* setup_rc replays iATU and iMSI-RX from the original pp. */
		ret = dw_pcie_setup_rc(pp);
		*rc_ready = !ret;
		if (!ret)
			ret = dw_pcie_start_link(pci);
		if (!ret)
			ret = dw_pcie_wait_for_link(pci);
		if (!ret && !dw_pcie_link_up(pci))
			ret = -ENOLINK;
		if (!ret || i)
			break;
		psyche_wifi_quiet(pci, true);
	}
	return ret;
}

struct psyche_mission_msi {
	u32 lo, hi, mask;
	u16 data, flags;
};

static int psyche_mission_read_msi(struct pci_dev *ep, struct psyche_mission_msi *msi)
{
	int cap = ep->msi_cap;
	bool wide;

	if (pci_read_config_word(ep, cap + PCI_MSI_FLAGS, &msi->flags) ||
	    msi->flags == U16_MAX || !(msi->flags & PCI_MSI_FLAGS_ENABLE))
		return -EIO;

	wide = msi->flags & PCI_MSI_FLAGS_64BIT;
	if (pci_read_config_dword(ep, cap + PCI_MSI_ADDRESS_LO, &msi->lo) ||
	    (wide && pci_read_config_dword(ep, cap + PCI_MSI_ADDRESS_HI, &msi->hi)) ||
	    pci_read_config_word(ep, cap + (wide ? PCI_MSI_DATA_64 : PCI_MSI_DATA_32),
				 &msi->data))
		return -EIO;
	if ((msi->flags & PCI_MSI_FLAGS_MASKBIT) &&
	    pci_read_config_dword(ep, cap + (wide ? PCI_MSI_MASK_64 : PCI_MSI_MASK_32),
				  &msi->mask))
		return -EIO;

	return 0;
}

struct psyche_mission_cfg {
	u32 ctl1, ctl2, ltr, mem, pref, base_hi, limit_hi;
	u16 cmd, link, devctl, devctl2, ss_pos, ltr_pos;
};

struct psyche_mission_state {
	struct pci_saved_state *root, *endpoint;
	struct pci_ops *root_ops, *child_ops;
	struct psyche_mission_cfg rp_cfg, ep_cfg;
	struct psyche_mission_msi msi;
	u64 bar;
	bool saved_rp, saved_ep, msi_disabled, ep_disabled;
	bool ops_offline, host_off, rc_ready, ep_restored;
};

static int psyche_mission_config(struct pci_dev *dev, struct psyche_mission_cfg *cfg)
{
	int ltr = pci_find_ext_capability(dev, PCI_EXT_CAP_ID_LTR);
	int ss = dev->l1ss;

	cfg->ss_pos = ss;
	cfg->ltr_pos = ltr;
	if (pci_read_config_word(dev, PCI_COMMAND, &cfg->cmd) || cfg->cmd == U16_MAX ||
	    pcie_capability_read_word(dev, PCI_EXP_LNKCTL, &cfg->link) ||
	    pcie_capability_read_word(dev, PCI_EXP_DEVCTL, &cfg->devctl) ||
	    pcie_capability_read_word(dev, PCI_EXP_DEVCTL2, &cfg->devctl2))
		return -EIO;

	if (ss && (pci_read_config_dword(dev, ss + PCI_L1SS_CTL1, &cfg->ctl1) ||
		   pci_read_config_dword(dev, ss + PCI_L1SS_CTL2, &cfg->ctl2)))
		return -EIO;
	if (ltr && pci_read_config_dword(dev, ltr + PCI_LTR_MAX_SNOOP_LAT, &cfg->ltr))
		return -EIO;
	if (pci_is_bridge(dev) &&
	    (pci_read_config_dword(dev, PCI_MEMORY_BASE, &cfg->mem) ||
	     pci_read_config_dword(dev, PCI_PREF_MEMORY_BASE, &cfg->pref) ||
	     pci_read_config_dword(dev, PCI_PREF_BASE_UPPER32, &cfg->base_hi) ||
	     pci_read_config_dword(dev, PCI_PREF_LIMIT_UPPER32, &cfg->limit_hi)))
		return -EIO;

	return 0;
}

static int psyche_mission_bar0(struct pci_dev *ep, u64 *bar)
{
	u32 lo, hi = 0;

	if (pci_read_config_dword(ep, PCI_BASE_ADDRESS_0, &lo) ||
	    (lo & PCI_BASE_ADDRESS_SPACE_IO))
		return -EIO;
	if ((lo & PCI_BASE_ADDRESS_MEM_TYPE_MASK) == PCI_BASE_ADDRESS_MEM_TYPE_64 &&
	    pci_read_config_dword(ep, PCI_BASE_ADDRESS_1, &hi))
		return -EIO;

	*bar = (u64)hi << 32 | lo;
	if (!(*bar & ~0xfULL) || (*bar & ~0xfULL) != pci_bus_address(ep, 0))
		return -EIO;
	return 0;
}

static bool psyche_mission_vectors(struct dw_pcie *pci, struct psyche_mission_msi *msi)
{
	struct dw_pcie_rp *pp = &pci->pp;
	u32 en, mask, cached, lo, hi;
	unsigned long flags;

	/* The fixed single MSI is allocated from the first DWC block. */
	if (msi->data >= MAX_MSI_IRQS_PER_CTRL)
		return false;

	raw_spin_lock_irqsave(&pp->lock, flags);
	en = dw_pcie_readl_dbi(pci, PCIE_MSI_INTR0_ENABLE);
	mask = dw_pcie_readl_dbi(pci, PCIE_MSI_INTR0_MASK);
	cached = pp->irq_mask[0];
	lo = dw_pcie_readl_dbi(pci, PCIE_MSI_ADDR_LO);
	hi = dw_pcie_readl_dbi(pci, PCIE_MSI_ADDR_HI);
	raw_spin_unlock_irqrestore(&pp->lock, flags);

	return (en & BIT(msi->data)) && !(mask & BIT(msi->data)) && mask == cached &&
	       !(msi->mask & BIT(0)) && ((u64)hi << 32 | lo) == pp->msi_data &&
	       ((u64)msi->hi << 32 | msi->lo) == pp->msi_data;
}

static void psyche_mission_guard(struct dw_pcie *pci, struct pci_dev *ep,
				 struct psyche_mission_state *s, bool block)
{
	struct pci_bus *bus = pci->pp.bridge->bus;

	if (block == s->ops_offline)
		return;
	if (block) {
		s->child_ops = pci_bus_set_ops(ep->bus, &psyche_offline_ops);
		s->root_ops = pci_bus_set_ops(bus, &psyche_offline_ops);
		psyche_wifi_quiet(pci, true);
	} else {
		psyche_wifi_quiet(pci, false);
		pci_bus_set_ops(bus, s->root_ops);
		pci_bus_set_ops(ep->bus, s->child_ops);
	}
	s->ops_offline = block;
}

/* Called with psyche_host_lock held. Never re-enable this terminal mask. */
static void psyche_mission_stop(struct qcom_pcie *pcie, struct pci_dev *ep, bool masked)
{
	struct psyche_mission_state terminal = {};
	struct dw_pcie *pci = pcie->pci;
	u16 cmd, flags, pm;
	bool msi_off = !ep->msi_cap;

	lockdep_assert_held(&psyche_host_lock);
	if (pcie->mission_quiesced || pcie->suspended)
		return;
	if (!psyche_mmio_ok(pcie))
		goto offline;

	if (!masked)
		psyche_wifi_msi(&pci->pp, false);
	synchronize_irq(ep->irq);
	WRITE_ONCE(pcie->mission_quiesced, true);
	if (!dw_pcie_link_up(pci))
		goto offline;

	pci_clear_master(ep);
	if (ep->msi_cap &&
	    !pci_read_config_word(ep, ep->msi_cap + PCI_MSI_FLAGS, &flags) && flags != U16_MAX) {
		pci_write_config_word(ep, ep->msi_cap + PCI_MSI_FLAGS,
				      flags & ~PCI_MSI_FLAGS_ENABLE);
		msi_off = !pci_read_config_word(ep, ep->msi_cap + PCI_MSI_FLAGS, &flags) &&
			  !(flags & PCI_MSI_FLAGS_ENABLE);
	}

	if (!pci_read_config_word(ep, PCI_COMMAND, &cmd) && cmd != U16_MAX) {
		cmd &= ~(PCI_COMMAND_MASTER | PCI_COMMAND_MEMORY);
		pci_write_config_word(ep, PCI_COMMAND, cmd | PCI_COMMAND_INTX_DISABLE);
		if (!pci_read_config_word(ep, PCI_COMMAND, &cmd) &&
		    !(cmd & (PCI_COMMAND_MASTER | PCI_COMMAND_MEMORY)) && msi_off &&
		    pci_wait_for_pending_transaction(ep)) {
			dev_info(&ep->dev, "mission fatal DMA stopped CMD=%04x MSI off\n", cmd);
			goto guard;
		}
	}

	if (!dw_pcie_link_up(pci))
		goto offline;
	if (ep->pm_cap && !pci_set_power_state(ep, PCI_D3hot) && dw_pcie_link_up(pci) &&
	    !pci_read_config_word(ep, ep->pm_cap + PCI_PM_CTRL, &pm) && pm != U16_MAX &&
	    (pm & PCI_PM_CTRL_STATE_MASK) == PCI_D3hot) {
		dev_warn(&ep->dev, "mission fatal DMA isolated by D3hot\n");
		goto guard;
	}

offline:
	/* A down link can retrain. Hold the endpoint in reset via TLMM. */
	qcom_ep_reset_assert(pcie);
	WRITE_ONCE(pcie->mission_quiesced, true);
	dev_err(&ep->dev, "mission fatal physical isolation: PERST# asserted\n");
guard:
	/* Keep config space offline so recovery cannot re-enable BusMaster. */
	psyche_mission_guard(pci, ep, &terminal, true);
}

void psyche_mission_quiesce(struct device *dev)
{
	struct qcom_pcie *pcie;
	struct pci_dev *ep, *rp;

	guard(mutex)(&psyche_host_lock);
	pcie = psyche_pcie2;
	if (!dev_is_pci(dev))
		return;

	ep = to_pci_dev(dev);
	if (!pcie) {
		dev_warn(dev, "mission PCIe2 unregistered, clearing bus master only\n");
		if (!pci_dev_is_disconnected(ep))
			pci_clear_master(ep);
		return;
	}
	if (pcie->suspended) {
		dev_warn(dev, "mission PCIe2 powered off, retaining software offline guard only\n");
		return;
	}

	rp = pci_upstream_bridge(ep);
	if (rp && rp->bus == pcie->pci->pp.bridge->bus && ep->vendor == PCI_VENDOR_ID_QCOM &&
	    ep->device == 0x0306 && !strcmp(pci_name(ep), "0002:01:00.0"))
		psyche_mission_stop(pcie, ep, false);
}

static int psyche_mission_l2(struct qcom_pcie *pcie, struct pci_dev *ep,
			     struct psyche_mission_state *s)
{
	struct dw_pcie *pci = pcie->pci;
	void __iomem *ctrl = pci->elbi_base + ELBI_SYS_CTRL;
	u32 val, status;
	bool timeout;
	int ret;

	psyche_mission_guard(pci, ep, s, true);
	val = readl(ctrl);
	writel(val | ELBI_PME_TURN_OFF, ctrl);
	ret = readl_poll_timeout(pcie->parf + PARF_PM_STTS, status,
				 status & PM_ENTER_L23, 1000, 100000);
	timeout = ret || status == U32_MAX;
	if (timeout) {
		dev_warn(pci->dev, "mission L2 timeout, rolling back\n");
		writel(val, ctrl);
		if (dw_pcie_link_up(pci))
			return -EUCLEAN;
	}

	ret = psyche_mission_train(pcie, &s->rc_ready);
	s->host_off = pcie->suspended;
	if (ret)
		return -EIO;
	return timeout ? -EUCLEAN : 0;
}

static bool psyche_mission_required(struct qcom_pcie *pcie, struct pci_dev *ep,
				    struct psyche_mission_state *s)
{
	struct pci_dev *rp = pci_upstream_bridge(ep);
	u16 required = PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER;

	return rp && rp->bus == pcie->pci->pp.bridge->bus && ep->msi_enabled &&
	       ep->msi_cap && pcie->pci->pp.has_msi_ctrl && pcie->pci->pp.msi_irq[0] > 0 &&
	       pcie->pci->pp.msi_data == 0x20000000 && !psyche_mission_bar0(ep, &s->bar) &&
	       !psyche_mission_config(rp, &s->rp_cfg) &&
	       (s->rp_cfg.cmd & required) == required &&
	       !psyche_mission_config(ep, &s->ep_cfg) &&
	       (s->ep_cfg.cmd & required) == required &&
	       !psyche_mission_read_msi(ep, &s->msi) && psyche_mission_vectors(pcie->pci, &s->msi);
}

static int psyche_mission_save(struct pci_dev *ep, struct psyche_mission_state *s)
{
	struct pci_dev *rp = pci_upstream_bridge(ep);
	int ret;

	/* pci_save_state may set state_saved even on a partial failure. */
	ret = pci_save_state(rp);
	s->saved_rp = rp->state_saved;
	if (ret)
		return ret;
	ret = pci_save_state(ep);
	s->saved_ep = ep->state_saved;
	if (ret)
		return ret;

	/* D3hot ASPM policy updates may change the PCI core's saved L1SS. */
	s->root = pci_store_saved_state(rp);
	s->endpoint = pci_store_saved_state(ep);
	return s->root && s->endpoint ? 0 : -ENOMEM;
}

static bool psyche_mission_accessible(struct pci_dev *ep, u64 expected)
{
	u16 cmd, pm;
	u64 bar;
	u32 id;

	return ep->pm_cap && !pci_read_config_dword(ep, PCI_VENDOR_ID, &id) &&
	       id == ((u32)ep->device << 16 | ep->vendor) &&
	       !pci_read_config_word(ep, ep->pm_cap + PCI_PM_CTRL, &pm) &&
	       !(pm & PCI_PM_CTRL_STATE_MASK) && ep->current_state == PCI_D0 &&
	       !psyche_mission_bar0(ep, &bar) && (!expected || bar == expected) &&
	       !pci_read_config_word(ep, PCI_COMMAND, &cmd) && cmd != U16_MAX &&
	       (cmd & PCI_COMMAND_MASTER) && (cmd & PCI_COMMAND_MEMORY);
}

/* Only ASPM control, L1 substates and LTR may drift across a valid restore. */
static int psyche_mission_compare(struct pci_dev *dev, const struct psyche_mission_cfg *old,
				  const struct psyche_mission_cfg *now)
{
	u16 required = PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER;

	if ((now->cmd & required) != required || old->cmd != now->cmd ||
	    old->mem != now->mem || old->pref != now->pref ||
	    old->base_hi != now->base_hi || old->limit_hi != now->limit_hi ||
	    old->devctl != now->devctl || old->ss_pos != now->ss_pos ||
	    old->ltr_pos != now->ltr_pos ||
	    ((old->link ^ now->link) & ~PCI_EXP_LNKCTL_ASPMC) ||
	    ((old->devctl2 ^ now->devctl2) & ~PCI_EXP_DEVCTL2_LTR_EN)) {
		dev_err(&dev->dev, "mission required PCI configuration mismatch\n");
		return -EIO;
	}
	if (old->link == now->link && old->devctl2 == now->devctl2 &&
	    old->ctl1 == now->ctl1 && old->ctl2 == now->ctl2 && old->ltr == now->ltr)
		return 0;

	dev_warn(&dev->dev, "mission optional drift LNKCTL=%04x->%04x DEVCTL2=%04x->%04x L1SS_CTL1=%08x->%08x L1SS_CTL2=%08x->%08x LTR=%08x->%08x\n",
		 old->link, now->link, old->devctl2, now->devctl2, old->ctl1, now->ctl1,
		 old->ctl2, now->ctl2, old->ltr, now->ltr);
	return -EUCLEAN;
}

static int psyche_mission_restore(struct qcom_pcie *pcie, struct pci_dev *ep,
				  struct psyche_mission_state *s)
{
	struct pci_dev *rp = pci_upstream_bridge(ep);
	struct psyche_mission_cfg root = {}, endpoint = {};
	struct psyche_mission_msi msi = {};
	int rp_ret, ep_ret;
	u32 id;

	s->ep_restored = false;
	if (pci_load_saved_state(rp, s->root))
		return -EIO;
	pci_restore_state(rp);
	s->saved_rp = false;
	if (pci_read_config_dword(ep, PCI_VENDOR_ID, &id) ||
	    id != ((u32)ep->device << 16 | ep->vendor))
		return -EIO;

	/*
	 * Use the full D0 path so ASPM recomputes its software state after
	 * D3hot. pci_power_up alone would bypass pcie_aspm_pm_state_change.
	 * Reload both private snapshots after that update, including L1SS.
	 */
	if (pci_set_power_state(ep, PCI_D0) || ep->current_state != PCI_D0)
		return -EIO;
	if (pci_load_saved_state(rp, s->root))
		return -EIO;
	pci_restore_state(rp);
	if (pci_load_saved_state(ep, s->endpoint))
		return -EIO;
	pci_restore_state(ep);
	s->saved_ep = false;
	pci_set_master(ep);
	if (!psyche_mission_accessible(ep, s->bar))
		return -EIO;

	if (psyche_mission_config(rp, &root) || psyche_mission_config(ep, &endpoint))
		return -EIO;
	rp_ret = psyche_mission_compare(rp, &s->rp_cfg, &root);
	ep_ret = psyche_mission_compare(ep, &s->ep_cfg, &endpoint);
	if (rp_ret == -EIO || ep_ret == -EIO)
		return -EIO;
	if (psyche_mission_read_msi(ep, &msi) || memcmp(&msi, &s->msi, sizeof(msi)) ||
	    !psyche_mission_vectors(pcie->pci, &msi)) {
		dev_err(&ep->dev, "mission mandatory EP MSI or iMSI-RX verification failed\n");
		return -EIO;
	}

	s->ep_disabled = false;
	s->ep_restored = true;
	return rp_ret || ep_ret ? -EUCLEAN : 0;
}

static bool psyche_mission_up(struct qcom_pcie *pcie, struct psyche_mission_state *s)
{
	return !s->host_off && !pcie->suspended && s->rc_ready && dw_pcie_link_up(pcie->pci);
}

static int psyche_mission_finish(struct qcom_pcie *pcie, struct pci_dev *ep,
				 struct psyche_mission_state *s, int error)
{
	struct dw_pcie *pci = pcie->pci;
	struct pci_dev *rp = pci_upstream_bridge(ep);
	int ret = error;

	if (s->msi_disabled && psyche_mission_up(pcie, s)) {
		psyche_mission_guard(pci, ep, s, false);
		if (!error || error == -EUCLEAN) {
			dw_pcie_msi_init(&pci->pp);
			ret = psyche_mission_restore(pcie, ep, s);
			if (!ret && error == -EUCLEAN)
				ret = -EUCLEAN;
		}
	}

	if (!psyche_mission_up(pcie, s)) {
		if (!s->msi_disabled) {
			psyche_wifi_msi(&pci->pp, false);
			s->msi_disabled = true;
		}
		psyche_mission_guard(pci, ep, s, true);
		psyche_wifi_quiet(pci, true);
		ret = -EIO;
	} else if (s->msi_disabled) {
		if ((ret == 0 || ret == -EUCLEAN) && s->ep_restored && !s->ep_disabled) {
			psyche_wifi_msi(&pci->pp, true);
			s->msi_disabled = false;
		} else {
			psyche_mission_stop(pcie, ep, true);
			s->ep_disabled = true;
			ret = -EIO;
		}
	} else if (!psyche_mission_accessible(ep, s->bar)) {
		ret = -EIO;
	}

	if (ret == -EUCLEAN && error)
		dev_warn(&ep->dev, "mission safe F1 fallback, mandatory PCI/MSI checks passed\n");
	else if (ret == -EUCLEAN)
		dev_warn(&ep->dev, "mission F2 mandatory checks passed with optional drift\n");
	else if (ret)
		dev_err(&ep->dev, "mission critical PCI/MSI failure, entering fatal\n");

	/* NULL only clears state_saved, including when the link is gone. */
	if (s->saved_rp || rp->state_saved)
		pci_load_saved_state(rp, NULL);
	if (s->saved_ep || ep->state_saved)
		pci_load_saved_state(ep, NULL);
	kfree(s->root);
	kfree(s->endpoint);
	s->root = NULL;
	s->endpoint = NULL;
	return ret;
}

int psyche_mission_link(struct device *dev)
{
	struct psyche_mission_state s = { .rc_ready = true };
	struct qcom_pcie *pcie;
	struct pci_dev *ep;
	u16 cmd;
	int ret;

	guard(mutex)(&psyche_host_lock);
	pcie = psyche_pcie2;
	if (!pcie || !dev_is_pci(dev) || !psyche_mmio_ok(pcie) ||
	    !dw_pcie_link_up(pcie->pci)) {
		dev_err(dev, "mission critical PCI link unavailable, entering fatal\n");
		return -EIO;
	}

	ep = to_pci_dev(dev);
	if (!psyche_mission_accessible(ep, 0) || !psyche_mission_required(pcie, ep, &s)) {
		dev_err(dev, "mission critical PCI/MSI preflight failure, entering fatal\n");
		return -EIO;
	}
	if (!psyche_mission_ready(pcie, ep)) {
		dev_warn(dev, "mission safe F1 fallback, keeping verified D0\n");
		return -EUCLEAN;
	}

	ret = psyche_mission_save(ep, &s);
	if (ret) {
		dev_warn(dev, "mission PCI snapshot failed %d, retaining D0\n", ret);
		return psyche_mission_finish(pcie, ep, &s, -EUCLEAN);
	}

	psyche_wifi_msi(&pcie->pci->pp, false);
	s.msi_disabled = true;
	synchronize_irq(ep->irq);
	/*
	 * Keep pcim_enable_device's one reference even if the RC never
	 * returns. Disable DMA and BAR decoding without dropping ownership.
	 * pci_restore_state restores COMMAND before the M3 context check.
	 */
	pci_clear_master(ep);
	s.ep_disabled = true;
	ret = pci_write_config_word(ep, PCI_COMMAND,
				    s.ep_cfg.cmd & ~(PCI_COMMAND_MASTER | PCI_COMMAND_MEMORY));
	if (ret || pci_read_config_word(ep, PCI_COMMAND, &cmd) ||
	    (cmd & (PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER)))
		return psyche_mission_finish(pcie, ep, &s, -EIO);

	ret = pci_set_power_state(ep, PCI_D3hot);
	if (!ret && ep->current_state == PCI_D3hot)
		ret = psyche_mission_l2(pcie, ep, &s);
	else
		ret = -EUCLEAN;

	return psyche_mission_finish(pcie, ep, &s, ret);
}
#endif

static void psyche_host_release(void *data)
{
	struct qcom_pcie *pcie = data;

	debugfs_remove_recursive(pcie->debugfs);
#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	guard(mutex)(&psyche_l0_lock);
#endif
	guard(mutex)(&psyche_host_lock);
	if (psyche_pcie0 == pcie) {
		psyche_drv_msi_release(pcie);
		WRITE_ONCE(psyche_pcie0, NULL);
	}
	if (psyche_pcie2 == pcie) {
		psyche_drv_msi_release(pcie);
		WRITE_ONCE(psyche_pcie2, NULL);
#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
		WRITE_ONCE(l0_restore_pending, false);
#endif
	}
}

static void psyche_host_init(struct qcom_pcie *pcie)
{
	struct device *dev = pcie->pci->dev;

	if (devm_add_action(dev, psyche_host_release, pcie))
		return;

	if (!strcmp(dev_name(dev), "1c00000.pcie")) {
		guard(mutex)(&psyche_host_lock);
		if (!pcie->parf || psyche_pcie0)
			return;
		WRITE_ONCE(psyche_pcie0, pcie);
		psyche_drv_msi_setup(pcie);
	} else if (!strcmp(dev_name(dev), "1c10000.pcie")) {
		guard(mutex)(&psyche_host_lock);
		if (!pcie->parf || psyche_pcie2)
			return;
		WRITE_ONCE(psyche_pcie2, pcie);
		psyche_drv_msi_setup(pcie);
	}
}

static int qcom_pcie_suspend_noirq(struct device *dev)
{
	struct pci_host_bridge *bridge;
	struct qcom_pcie *pcie;
	bool rc2;
	int ret = 0;

	pcie = dev_get_drvdata(dev);
	if (!pcie)
		return 0;

	/* A previous failed host init must not lead to an unclocked DBI read. */
	if (pcie->suspended || pcie->wifi_bus || pcie->pci->ops == &psyche_wifi_quiet_ops)
		return -EIO;

	/*
	 * A wakeup request may arrive after the MHI fast-suspend handoff but
	 * before the root-complex noirq callback.  Do not start PCIe DRV,
	 * link scaling, or resource gating in that window.  Returning busy
	 * here keeps the modem in D0 and lets the PM core retry cleanly.
	 */
	if (pm_wakeup_pending())
		return -EBUSY;

	rc2 = pcie == READ_ONCE(psyche_pcie2);
	bridge = pcie->pci->pp.bridge;
	if (pcie->wake_gpio &&
	    (rc2 ? dw_pcie_link_up(pcie->pci) : pcie->wake_irq_armed) &&
	    gpiod_get_raw_value(pcie->wake_gpio) == 0) {
		dev_dbg(dev, "WAKE# asserted during suspend_noirq\n");
		return -EBUSY;
	}

	/*
	 * Set minimum bandwidth required to keep data path functional during
	 * suspend.
	 */
	if (pcie->icc_mem) {
		ret = icc_set_bw(pcie->icc_mem, 0, kBps_to_icc(1));
		if (ret) {
			dev_err(dev,
				"Failed to set bandwidth for PCIe-MEM interconnect path: %d\n",
				ret);
			return ret;
		}
	}

	/*
	 * Turn OFF the resources only for controllers without active PCIe
	 * devices. For controllers with active devices, the resources are kept
	 * ON and the link is expected to be in L0/L1 (sub)states.
	 *
	 * Turning OFF the resources for controllers with active PCIe devices
	 * will trigger access violation during the end of the suspend cycle,
	 * as kernel tries to access the PCIe devices config space for masking
	 * MSIs.
	 *
	 * Also, it is not desirable to put the link into L2/L3 state as that
	 * implies VDD supply will be removed and the devices may go into
	 * powerdown state. This will affect the lifetime of the storage devices
	 * like NVMe.
	 */
	/* Enumerated RC2 devices still need DBI during resume and removal. */
	if (!dw_pcie_link_up(pcie->pci) &&
	    !(rc2 && bridge && bridge->bus && !list_empty(&bridge->bus->devices))) {
		qcom_pcie_host_deinit(&pcie->pci->pp);
		pcie->suspended = true;
	}
	if (!pcie->suspended) {
		ret = psyche_wifi_suspend(pcie);
		if (ret)
			return ret;
	}

	/*
	 * Only disable CPU-PCIe interconnect path if the suspend is non-S2RAM.
	 * Because on some platforms, DBI access can happen very late during the
	 * S2RAM and a non-active CPU-PCIe interconnect path may lead to NoC
	 * error.
	 */
	if (pm_suspend_target_state != PM_SUSPEND_MEM &&
	    pm_suspend_target_state != PM_SUSPEND_TO_IDLE) {
		ret = icc_disable(pcie->icc_cpu);
		if (ret)
			dev_err(dev, "Failed to disable CPU-PCIe interconnect path: %d\n", ret);

		if (pcie->use_pm_opp)
			dev_pm_opp_set_opp(pcie->pci->dev, NULL);
	}
#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	if (!ret && !pcie->suspended && pcie == READ_ONCE(psyche_pcie2))
		psyche_pcie2_l0_try_restore(pcie);
#endif
	if (!ret && !pcie->suspended)
		ret = psyche_drv_suspend(pcie);
	return ret;
}

static int qcom_pcie_resume_noirq(struct device *dev)
{
	struct qcom_pcie *pcie;
	int ret;

	pcie = dev_get_drvdata(dev);
	if (!pcie)
		return 0;

	ret = psyche_drv_resume(pcie);
	if (ret) {
		if (pcie->pci->ops != &psyche_wifi_quiet_ops)
			qcom_pcie_icc_opp_update(pcie);
		return ret;
	}

	if (pm_suspend_target_state != PM_SUSPEND_MEM &&
	    pm_suspend_target_state != PM_SUSPEND_TO_IDLE) {
		ret = icc_enable(pcie->icc_cpu);
		if (ret) {
			dev_err(dev, "Failed to enable CPU-PCIe interconnect path: %d\n", ret);
			return ret;
		}
	}

	if (pcie->wifi_bus) {
		ret = psyche_wifi_restore(pcie, true);
		if (ret)
			return ret;
	} else if (pcie->suspended) {
		ret = qcom_pcie_host_init(&pcie->pci->pp);
		if (ret)
			return ret;

		pcie->suspended = false;
	}

	{
#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
		bool l0_held = false;
		int unscale_ret = 0;

		if (pm_suspend_target_state == PM_SUSPEND_TO_IDLE &&
		    !pcie->suspended && pcie == READ_ONCE(psyche_pcie2) &&
		    psyche_drv_is_scaled(pcie) && dw_pcie_link_up(pcie->pci)) {
			u32 before, after, wait_us;
			int l0_ret;

			l0_ret = psyche_pcie2_l0_acquire_timeout(&before, &after,
								 &wait_us, 100000);
			if (!l0_ret) {
				l0_held = true;
			} else {
				dev_warn(dev,
					 "resume_noirq L0 acquire failed ret=%d ltssm=%02x->%02x us=%u\n",
					 l0_ret, before, after, wait_us);
			}
		}
		if (l0_held) {
			unscale_ret = psyche_drv_unscale_pcie(pcie);
			if (unscale_ret)
				dev_err(dev, "DRV link speed restore failed: %d\n",
					unscale_ret);
			psyche_pcie2_l0_release();
		} else if (pcie == READ_ONCE(psyche_pcie2)) {
			psyche_drv_unscale_abort(pcie);
		}
		if (!pcie->suspended && pcie == READ_ONCE(psyche_pcie2))
			psyche_pcie2_l0_try_restore(pcie);
		if (unscale_ret) {
			qcom_pcie_icc_opp_update(pcie);
			return unscale_ret;
		}
#endif
	}
	qcom_pcie_icc_opp_update(pcie);

	return 0;
}

static const struct of_device_id qcom_pcie_match[] = {
	{ .compatible = "qcom,pcie-apq8064", .data = &cfg_2_1_0 },
	{ .compatible = "qcom,pcie-apq8084", .data = &cfg_1_0_0 },
	{ .compatible = "qcom,pcie-ipq4019", .data = &cfg_2_4_0 },
	{ .compatible = "qcom,pcie-ipq5018", .data = &cfg_2_9_0 },
	{ .compatible = "qcom,pcie-ipq6018", .data = &cfg_2_9_0 },
	{ .compatible = "qcom,pcie-ipq8064", .data = &cfg_2_1_0 },
	{ .compatible = "qcom,pcie-ipq8064-v2", .data = &cfg_2_1_0 },
	{ .compatible = "qcom,pcie-ipq8074", .data = &cfg_2_3_3 },
	{ .compatible = "qcom,pcie-ipq8074-gen3", .data = &cfg_2_9_0 },
	{ .compatible = "qcom,pcie-ipq9574", .data = &cfg_2_9_0 },
	{ .compatible = "qcom,pcie-msm8996", .data = &cfg_2_3_2 },
	{ .compatible = "qcom,pcie-qcs404", .data = &cfg_2_4_0 },
	{ .compatible = "qcom,pcie-sa8255p", .data = &cfg_fw_managed },
	{ .compatible = "qcom,pcie-sa8540p", .data = &cfg_sc8280xp },
	{ .compatible = "qcom,pcie-sa8775p", .data = &cfg_1_34_0},
	{ .compatible = "qcom,pcie-sc7280", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sc8180x", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sc8280xp", .data = &cfg_sc8280xp },
	{ .compatible = "qcom,pcie-sdm845", .data = &cfg_2_7_0 },
	{ .compatible = "qcom,pcie-sdx55", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sm8150", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sm8250", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sm8350", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sm8450-pcie0", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sm8450-pcie1", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sm8550", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-x1e80100", .data = &cfg_sc8280xp },
	{ }
};

static void qcom_fixup_class(struct pci_dev *dev)
{
	dev->class = PCI_CLASS_BRIDGE_PCI_NORMAL;
}
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x0101, qcom_fixup_class);
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x0104, qcom_fixup_class);
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x0106, qcom_fixup_class);
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x0107, qcom_fixup_class);
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x0302, qcom_fixup_class);
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x1000, qcom_fixup_class);
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x1001, qcom_fixup_class);

static const struct dev_pm_ops qcom_pcie_pm_ops = {
	.prepare = psyche_pcie_prepare,
	LATE_SYSTEM_SLEEP_PM_OPS(psyche_pcie_suspend_late, psyche_pcie_resume_early)
	NOIRQ_SYSTEM_SLEEP_PM_OPS(qcom_pcie_suspend_noirq, qcom_pcie_resume_noirq)
};

static struct platform_driver qcom_pcie_driver = {
	.probe = qcom_pcie_probe,
	.driver = {
		.name = "qcom-pcie",
		.suppress_bind_attrs = true,
		.of_match_table = qcom_pcie_match,
		.pm = &qcom_pcie_pm_ops,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
};
builtin_platform_driver(qcom_pcie_driver);
