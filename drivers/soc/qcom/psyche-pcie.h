/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef PSYCHE_PCIE_H
#define PSYCHE_PCIE_H

#include <linux/errno.h>
#include <linux/types.h>

#if IS_BUILTIN(CONFIG_PCIE_QCOM) && IS_BUILTIN(CONFIG_SM_GCC_8250)
int psyche_pcie0_gdsc(bool collapse, u32 *raw);
#else
static inline int psyche_pcie0_gdsc(bool collapse, u32 *raw)
{
	return -ENODEV;
}
#endif

#if IS_BUILTIN(CONFIG_PINCTRL_MSM)
bool psyche_perst_driven_high(void);
#else
static inline bool psyche_perst_driven_high(void)
{
	return false;
}
#endif

enum psyche_pcie_link_state {
	PSYCHE_PCIE_LINK_UP = 0,
	PSYCHE_PCIE_LINK_DOWN,
	PSYCHE_PCIE_LINK_UNKNOWN,
};

#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
struct device;
struct mhi_controller;

struct psyche_fast_contract {
	bool fast_active;
	bool ready;
	bool saved_wake_set;
};

void psyche_mhi_fast_query(struct mhi_controller *c,
			   struct psyche_fast_contract *out);

unsigned int psyche_l0_db_mode(void);
int psyche_pcie2_l0_acquire(u32 *before, u32 *after, u32 *wait_us);
void psyche_pcie2_l0_release(void);
bool psyche_pcie2_link_ready(void);
enum psyche_pcie_link_state psyche_pcie2_link_state(void);
bool psyche_pcie0_resume_ready(void);
bool psyche_pcie2_resume_ready(void);
u32 psyche_pcie2_ltssm(void);
unsigned int psyche_mission_mode(void);
bool psyche_mission_registered(void);
int psyche_mission_link(struct device *dev);
void psyche_mission_quiesce(struct device *dev);
#else
struct mhi_controller;

struct psyche_fast_contract {
	bool fast_active;
	bool ready;
	bool saved_wake_set;
};

static inline void psyche_mhi_fast_query(struct mhi_controller *c,
					 struct psyche_fast_contract *out)
{
	out->fast_active = false;
	out->ready = false;
	out->saved_wake_set = false;
}

static inline enum psyche_pcie_link_state psyche_pcie2_link_state(void)
{
	return PSYCHE_PCIE_LINK_UP;
}

static inline bool psyche_pcie0_resume_ready(void)
{
	return true;
}

static inline bool psyche_pcie2_resume_ready(void)
{
	return true;
}
#endif

struct dw_pcie_rp;

#if IS_BUILTIN(CONFIG_PCIE_QCOM) && IS_BUILTIN(CONFIG_PHY_QCOM_QMP_PCIE) && \
	IS_BUILTIN(CONFIG_RPMSG) && defined(CONFIG_PM_SLEEP)
bool psyche_pcie_msi_intercept(struct dw_pcie_rp *pp, unsigned int irq);
#else
static inline bool psyche_pcie_msi_intercept(struct dw_pcie_rp *pp,
					     unsigned int irq)
{
	return false;
}
#endif

#endif
