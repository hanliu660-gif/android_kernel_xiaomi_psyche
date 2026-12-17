// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2018-2020, The Linux Foundation. All rights reserved.
 *
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-direction.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/list.h>
#include <linux/mhi.h>
#include <linux/module.h>
#ifndef __GENKSYMS__
#include <linux/of.h>
#include <linux/pci.h>
#endif
#include <linux/slab.h>
#ifndef __GENKSYMS__
#include <linux/suspend.h>
#endif
#include <linux/wait.h>
#include "../../../soc/qcom/psyche-pcie.h"
#include "internal.h"
#include "trace.h"

/*
 * Not all MHI state transitions are synchronous. Transitions like Linkdown,
 * SYS_ERR, and shutdown can happen anytime asynchronously. This function will
 * transition to a new state only if we're allowed to.
 *
 * Priority increases as we go down. For instance, from any state in L0, the
 * transition can be made to states in L1, L2 and L3. A notable exception to
 * this rule is state DISABLE.  From DISABLE state we can only transition to
 * POR state. Also, while in L2 state, user cannot jump back to previous
 * L1 or L0 states.
 *
 * Valid transitions:
 * L0: DISABLE <--> POR
 *     POR <--> POR
 *     POR -> M0 -> M2 --> M0
 *     POR -> FW_DL_ERR
 *     FW_DL_ERR <--> FW_DL_ERR
 *     M0 <--> M0
 *     M0 -> FW_DL_ERR
 *     M0 -> M3_ENTER -> M3 -> M3_EXIT --> M0
 * L1: SYS_ERR_DETECT -> SYS_ERR_PROCESS
 *     SYS_ERR_PROCESS -> SYS_ERR_FAIL
 *     SYS_ERR_FAIL -> SYS_ERR_DETECT
 *     SYS_ERR_PROCESS --> POR
 * L2: SHUTDOWN_PROCESS -> LD_ERR_FATAL_DETECT
 *     SHUTDOWN_PROCESS -> DISABLE
 * L3: LD_ERR_FATAL_DETECT <--> LD_ERR_FATAL_DETECT
 *     LD_ERR_FATAL_DETECT -> DISABLE
 */
static const struct mhi_pm_transitions dev_state_transitions[] = {
	/* L0 States */
	{
		MHI_PM_DISABLE,
		MHI_PM_POR
	},
	{
		MHI_PM_POR,
		MHI_PM_POR | MHI_PM_DISABLE | MHI_PM_M0 |
		MHI_PM_SYS_ERR_DETECT | MHI_PM_SHUTDOWN_PROCESS |
		MHI_PM_LD_ERR_FATAL_DETECT | MHI_PM_FW_DL_ERR
	},
	{
		MHI_PM_M0,
		MHI_PM_M0 | MHI_PM_M2 | MHI_PM_M3_ENTER |
		MHI_PM_SYS_ERR_DETECT | MHI_PM_SHUTDOWN_PROCESS |
		MHI_PM_LD_ERR_FATAL_DETECT | MHI_PM_FW_DL_ERR
	},
	{
		MHI_PM_M2,
		MHI_PM_M0 | MHI_PM_SYS_ERR_DETECT | MHI_PM_SHUTDOWN_PROCESS |
		MHI_PM_LD_ERR_FATAL_DETECT
	},
	{
		MHI_PM_M3_ENTER,
		MHI_PM_M3 | MHI_PM_SYS_ERR_DETECT | MHI_PM_SHUTDOWN_PROCESS |
		MHI_PM_LD_ERR_FATAL_DETECT
	},
	{
		MHI_PM_M3,
		MHI_PM_M3_EXIT | MHI_PM_SYS_ERR_DETECT |
		MHI_PM_LD_ERR_FATAL_DETECT
	},
	{
		MHI_PM_M3_EXIT,
		MHI_PM_M0 | MHI_PM_SYS_ERR_DETECT | MHI_PM_SHUTDOWN_PROCESS |
		MHI_PM_LD_ERR_FATAL_DETECT
	},
	{
		MHI_PM_FW_DL_ERR,
		MHI_PM_FW_DL_ERR | MHI_PM_SYS_ERR_DETECT |
		MHI_PM_SHUTDOWN_PROCESS | MHI_PM_LD_ERR_FATAL_DETECT
	},
	/* L1 States */
	{
		MHI_PM_SYS_ERR_DETECT,
		MHI_PM_SYS_ERR_PROCESS | MHI_PM_SHUTDOWN_PROCESS |
		MHI_PM_LD_ERR_FATAL_DETECT
	},
	{
		MHI_PM_SYS_ERR_PROCESS,
		MHI_PM_POR | MHI_PM_SYS_ERR_FAIL | MHI_PM_SHUTDOWN_PROCESS |
		MHI_PM_LD_ERR_FATAL_DETECT
	},
	{
		MHI_PM_SYS_ERR_FAIL,
		MHI_PM_SYS_ERR_DETECT | MHI_PM_SHUTDOWN_PROCESS |
		MHI_PM_LD_ERR_FATAL_DETECT
	},
	/* L2 States */
	{
		MHI_PM_SHUTDOWN_PROCESS,
		MHI_PM_DISABLE | MHI_PM_LD_ERR_FATAL_DETECT
	},
	/* L3 States */
	{
		MHI_PM_LD_ERR_FATAL_DETECT,
		MHI_PM_LD_ERR_FATAL_DETECT | MHI_PM_DISABLE
	},
};

enum mhi_pm_state __must_check mhi_tryset_pm_state(struct mhi_controller *mhi_cntrl,
						   enum mhi_pm_state state)
{
	unsigned long cur_state = mhi_cntrl->pm_state;
	int index = find_last_bit(&cur_state, 32);

	if (unlikely(index >= ARRAY_SIZE(dev_state_transitions)))
		return cur_state;

	if (unlikely(dev_state_transitions[index].from_state != cur_state))
		return cur_state;

	if (unlikely(!(dev_state_transitions[index].to_states & state)))
		return cur_state;

	trace_mhi_tryset_pm_state(mhi_cntrl, state);
	mhi_cntrl->pm_state = state;
	return mhi_cntrl->pm_state;
}

void mhi_set_mhi_state(struct mhi_controller *mhi_cntrl, enum mhi_state state)
{
	struct device *dev = &mhi_cntrl->mhi_dev->dev;
	int ret;

	if (state == MHI_STATE_RESET) {
		ret = mhi_write_reg_field(mhi_cntrl, mhi_cntrl->regs, MHICTRL,
					  MHICTRL_RESET_MASK, 1);
	} else {
		ret = mhi_write_reg_field(mhi_cntrl, mhi_cntrl->regs, MHICTRL,
					  MHICTRL_MHISTATE_MASK, state);
	}

	if (ret)
		dev_err(dev, "Failed to set MHI state to: %s\n",
			mhi_state_str(state));
}

/* NOP for backward compatibility, host allowed to ring DB in M2 state */
static void mhi_toggle_dev_wake_nop(struct mhi_controller *mhi_cntrl)
{
}

static void mhi_toggle_dev_wake(struct mhi_controller *mhi_cntrl)
{
	mhi_cntrl->wake_get(mhi_cntrl, false);
	mhi_cntrl->wake_put(mhi_cntrl, true);
}

/* Handle device ready state transition */
int mhi_ready_state_transition(struct mhi_controller *mhi_cntrl)
{
	struct mhi_event *mhi_event;
	enum mhi_pm_state cur_state;
	struct device *dev = &mhi_cntrl->mhi_dev->dev;
	u32 interval_us = 25000; /* poll register field every 25 milliseconds */
	u32 timeout_ms;
	int ret, i;

	/* Check if device entered error state */
	if (MHI_PM_IN_FATAL_STATE(mhi_cntrl->pm_state)) {
		dev_err(dev, "Device link is not accessible\n");
		return -EIO;
	}

	/* Wait for RESET to be cleared and READY bit to be set by the device */
	ret = mhi_poll_reg_field(mhi_cntrl, mhi_cntrl->regs, MHICTRL,
				 MHICTRL_RESET_MASK, 0, interval_us,
				 mhi_cntrl->timeout_ms);
	if (ret) {
		dev_err(dev, "Device failed to clear MHI Reset\n");
		return ret;
	}

	timeout_ms = mhi_cntrl->ready_timeout_ms ?
		mhi_cntrl->ready_timeout_ms : mhi_cntrl->timeout_ms;
	ret = mhi_poll_reg_field(mhi_cntrl, mhi_cntrl->regs, MHISTATUS,
				 MHISTATUS_READY_MASK, 1, interval_us,
				 timeout_ms);
	if (ret) {
		dev_err(dev, "Device failed to enter MHI Ready\n");
		return ret;
	}

	dev_dbg(dev, "Device in READY State\n");
	write_lock_irq(&mhi_cntrl->pm_lock);
	cur_state = mhi_tryset_pm_state(mhi_cntrl, MHI_PM_POR);
	mhi_cntrl->dev_state = MHI_STATE_READY;
	write_unlock_irq(&mhi_cntrl->pm_lock);

	if (cur_state != MHI_PM_POR) {
		dev_err(dev, "Error moving to state %s from %s\n",
			to_mhi_pm_state_str(MHI_PM_POR),
			to_mhi_pm_state_str(cur_state));
		return -EIO;
	}

	read_lock_bh(&mhi_cntrl->pm_lock);
	if (!MHI_REG_ACCESS_VALID(mhi_cntrl->pm_state)) {
		dev_err(dev, "Device registers not accessible\n");
		goto error_mmio;
	}

	/* Configure MMIO registers */
	ret = mhi_init_mmio(mhi_cntrl);
	if (ret) {
		dev_err(dev, "Error configuring MMIO registers\n");
		goto error_mmio;
	}

	/* Add elements to all SW event rings */
	mhi_event = mhi_cntrl->mhi_event;
	for (i = 0; i < mhi_cntrl->total_ev_rings; i++, mhi_event++) {
		struct mhi_ring *ring = &mhi_event->ring;

		/* Skip if this is an offload or HW event */
		if (mhi_event->offload_ev || mhi_event->hw_ring)
			continue;

		ring->wp = ring->base + ring->len - ring->el_size;
		*ring->ctxt_wp = cpu_to_le64(ring->iommu_base + ring->len - ring->el_size);
		/* Update all cores */
		smp_wmb();

		/* Ring the event ring db */
		spin_lock_irq(&mhi_event->lock);
		mhi_ring_er_db(mhi_event);
		spin_unlock_irq(&mhi_event->lock);
	}

#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	psyche_efs_start(mhi_cntrl, false);
#endif
	/* Set MHI to M0 state */
	mhi_set_mhi_state(mhi_cntrl, MHI_STATE_M0);
	read_unlock_bh(&mhi_cntrl->pm_lock);

	return 0;

error_mmio:
	read_unlock_bh(&mhi_cntrl->pm_lock);

	return -EIO;
}

/* Only the initial AMSS window has unposted hardware event rings. */
static struct mhi_controller *psyche_posting;

int mhi_pm_m0_transition(struct mhi_controller *mhi_cntrl)
{
	enum mhi_pm_state cur_state;
	struct mhi_chan *mhi_chan;
	struct device *dev = &mhi_cntrl->mhi_dev->dev;
	int i;

	write_lock_irq(&mhi_cntrl->pm_lock);
	mhi_cntrl->dev_state = MHI_STATE_M0;
	cur_state = mhi_tryset_pm_state(mhi_cntrl, MHI_PM_M0);
	write_unlock_irq(&mhi_cntrl->pm_lock);
	if (unlikely(cur_state != MHI_PM_M0)) {
		dev_err(dev, "Unable to transition to M0 state\n");
		return -EIO;
	}
	mhi_cntrl->M0++;

	/* Wake up the device */
	read_lock_bh(&mhi_cntrl->pm_lock);
	mhi_cntrl->wake_get(mhi_cntrl, true);

	/* Ring all event rings and CMD ring only if we're in mission mode */
	if (MHI_IN_MISSION_MODE(mhi_cntrl->ee)) {
		struct mhi_event *mhi_event = mhi_cntrl->mhi_event;
		struct mhi_cmd *mhi_cmd =
			&mhi_cntrl->mhi_cmd[PRIMARY_CMD_RING];

		for (i = 0; i < mhi_cntrl->total_ev_rings; i++, mhi_event++) {
			if (mhi_event->offload_ev)
				continue;

			spin_lock_irq(&mhi_event->lock);
			if (READ_ONCE(psyche_posting) == mhi_cntrl && mhi_event->hw_ring &&
			    READ_ONCE(mhi_event->ring.wp) == mhi_event->ring.base) {
				spin_unlock_irq(&mhi_event->lock);
				continue;
			}
			mhi_ring_er_db(mhi_event);
			spin_unlock_irq(&mhi_event->lock);
		}

		/* Only ring primary cmd ring if ring is not empty */
		spin_lock_irq(&mhi_cmd->lock);
		if (mhi_cmd->ring.rp != mhi_cmd->ring.wp)
			mhi_ring_cmd_db(mhi_cntrl, mhi_cmd);
		spin_unlock_irq(&mhi_cmd->lock);
	}

	/* Ring channel DB registers */
	mhi_chan = mhi_cntrl->mhi_chan;
	for (i = 0; i < mhi_cntrl->max_chan; i++, mhi_chan++) {
		struct mhi_ring *tre_ring = &mhi_chan->tre_ring;

		if (mhi_chan->db_cfg.reset_req) {
			write_lock_irq(&mhi_chan->lock);
			mhi_chan->db_cfg.db_mode = true;
			write_unlock_irq(&mhi_chan->lock);
		}

		read_lock_irq(&mhi_chan->lock);

		/* Only ring DB if ring is not empty */
		if (tre_ring->base && tre_ring->wp  != tre_ring->rp &&
		    mhi_chan->ch_state == MHI_CH_STATE_ENABLED)
			mhi_ring_chan_db(mhi_cntrl, mhi_chan);
		read_unlock_irq(&mhi_chan->lock);
	}

	mhi_cntrl->wake_put(mhi_cntrl, false);
	read_unlock_bh(&mhi_cntrl->pm_lock);
#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	psyche_efs_m0(mhi_cntrl);
#endif
	wake_up_all(&mhi_cntrl->state_event);

	return 0;
}

/*
 * After receiving the MHI state change event from the device indicating the
 * transition to M1 state, the host can transition the device to M2 state
 * for keeping it in low power state.
 */
void mhi_pm_m1_transition(struct mhi_controller *mhi_cntrl)
{
	enum mhi_pm_state state;
	struct device *dev = &mhi_cntrl->mhi_dev->dev;

	write_lock_irq(&mhi_cntrl->pm_lock);
	state = mhi_tryset_pm_state(mhi_cntrl, MHI_PM_M2);
	if (state == MHI_PM_M2) {
		mhi_set_mhi_state(mhi_cntrl, MHI_STATE_M2);
		mhi_cntrl->dev_state = MHI_STATE_M2;

		write_unlock_irq(&mhi_cntrl->pm_lock);

		mhi_cntrl->M2++;
		wake_up_all(&mhi_cntrl->state_event);

		/* If there are any pending resources, exit M2 immediately */
		if (unlikely(atomic_read(&mhi_cntrl->pending_pkts) ||
			     atomic_read(&mhi_cntrl->dev_wake))) {
			dev_dbg(dev,
				"Exiting M2, pending_pkts: %d dev_wake: %d\n",
				atomic_read(&mhi_cntrl->pending_pkts),
				atomic_read(&mhi_cntrl->dev_wake));
			read_lock_bh(&mhi_cntrl->pm_lock);
			mhi_cntrl->wake_get(mhi_cntrl, true);
			mhi_cntrl->wake_put(mhi_cntrl, true);
			read_unlock_bh(&mhi_cntrl->pm_lock);
		} else {
			mhi_cntrl->status_cb(mhi_cntrl, MHI_CB_IDLE);
		}
	} else {
		write_unlock_irq(&mhi_cntrl->pm_lock);
	}
}

/* MHI M3 completion handler */
int mhi_pm_m3_transition(struct mhi_controller *mhi_cntrl)
{
	enum mhi_pm_state state;
	struct device *dev = &mhi_cntrl->mhi_dev->dev;

	write_lock_irq(&mhi_cntrl->pm_lock);
	mhi_cntrl->dev_state = MHI_STATE_M3;
	state = mhi_tryset_pm_state(mhi_cntrl, MHI_PM_M3);
	write_unlock_irq(&mhi_cntrl->pm_lock);
	if (state != MHI_PM_M3) {
		dev_err(dev, "Unable to transition to M3 state\n");
		return -EIO;
	}

	mhi_cntrl->M3++;
	wake_up_all(&mhi_cntrl->state_event);

	return 0;
}

#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
static int psyche_mission_context(struct mhi_controller *c)
{
	struct mhi_ctxt *ctx = c->mhi_ctxt;
	u32 ee, status, ctrl, cl, ch, el, eh, rl, rh;
	void __iomem *base = c->regs;
	u64 cca, eca, crc;

	if (!ctx || !base || !c->bhi || READ_ONCE(c->pm_state) != MHI_PM_M3 ||
	    mhi_read_reg(c, c->bhi, BHI_EXECENV, &ee) ||
	    mhi_read_reg(c, base, MHISTATUS, &status) ||
	    mhi_read_reg(c, base, MHICTRL, &ctrl) ||
	    mhi_read_reg(c, base, CCABAP_LOWER, &cl) ||
	    mhi_read_reg(c, base, CCABAP_HIGHER, &ch) ||
	    mhi_read_reg(c, base, ECABAP_LOWER, &el) ||
	    mhi_read_reg(c, base, ECABAP_HIGHER, &eh) ||
	    mhi_read_reg(c, base, CRCBAP_LOWER, &rl) ||
	    mhi_read_reg(c, base, CRCBAP_HIGHER, &rh))
		return -EIO;

	cca = (u64)ch << 32 | cl;
	eca = (u64)eh << 32 | el;
	crc = (u64)rh << 32 | rl;
	if (ee != MHI_EE_AMSS || status == U32_MAX || ctrl == U32_MAX ||
	    (status & MHISTATUS_SYSERR_MASK) || (ctrl & MHICTRL_RESET_MASK) ||
	    FIELD_GET(MHISTATUS_MHISTATE_MASK, status) != MHI_STATE_M3 ||
	    cca != ctx->chan_ctxt_addr || eca != ctx->er_ctxt_addr || crc != ctx->cmd_ctxt_addr)
		return -EIO;
	return 0;
}

static int psyche_mission_resume(struct mhi_controller *c)
{
	struct device *dev = c->cntrl_dev;
	u32 m0 = READ_ONCE(c->M0);
	int ret;

	ret = psyche_mission_context(c);
	if (ret) {
		dev_err(dev, "mission M3 context invalid, refusing M0\n");
		return ret;
	}

	/* Only __mhi_pm_resume rearms the poller, after M3_EXIT. */
	ret = mhi_pm_resume_force(c);
	if (!ret && READ_ONCE(c->M0) == m0)
		wait_event_timeout(c->state_event, READ_ONCE(c->M0) != m0,
				   msecs_to_jiffies(100));
	if (ret || READ_ONCE(c->M0) == m0 ||
	    (c->pm_state != MHI_PM_M0 && c->pm_state != MHI_PM_M2))
		return ret ?: -EIO;

	return 0;
}

static int psyche_mission_run(struct mhi_controller *c, unsigned int mode, bool *cycled)
{
	struct device *dev = c->cntrl_dev;
	int i, ret, retry = 0;

	if (!MHI_REG_ACCESS_VALID(READ_ONCE(c->pm_state)) ||
	    MHI_PM_IN_ERROR_STATE(READ_ONCE(c->pm_state)))
		return -EIO;
	for (;;) {
		ret = mhi_pm_suspend(c);
		if (ret != -EBUSY || retry == 20)
			break;
		retry++;
		msleep(100);
	}
	if (ret && READ_ONCE(c->pm_state) == MHI_PM_M3_ENTER)
		wait_event_timeout(c->state_event, READ_ONCE(c->pm_state) != MHI_PM_M3_ENTER,
				   msecs_to_jiffies(100));
	if (ret && READ_ONCE(c->pm_state) != MHI_PM_M3) {
		dev_warn(dev, "mission skipping link cycle after suspend error %d\n", ret);
		return c->pm_state == MHI_PM_M0 || c->pm_state == MHI_PM_M2 ? 0 : ret;
	}

	*cycled = true;
	/* Successful suspend already drained the poller. Handle late M3 too. */
	if (ret) {
		psyche_mhi_er_poll_pause(c);
	} else if (mode == 2) {
		/* M3 can wake us before the control tasklet has returned. */
		for (i = 0; i < c->total_ev_rings; i++)
			if (!c->mhi_event[i].offload_ev)
				tasklet_disable(&c->mhi_event[i].task);

		psyche_mission_bar(c, true);
		ret = READ_ONCE(c->pm_state) == MHI_PM_M3 ? psyche_mission_link(dev) : -EIO;
		if (ret == -EUCLEAN) {
			dev_warn(dev, "mission PCI safe fallback or ASPM drift, verifying M3\n");
			ret = 0;
		}
		if (!ret)
			psyche_mission_bar(c, false);

		for (i = 0; i < c->total_ev_rings; i++)
			if (!c->mhi_event[i].offload_ev)
				tasklet_enable(&c->mhi_event[i].task);
		if (ret)
			return ret;
	}

	return psyche_mission_resume(c);
}

enum psyche_mission_phase {
	PSYCHE_UNRUN,
	PSYCHE_RUNNING,
	PSYCHE_DONE,
	PSYCHE_FAILED,
};

static void psyche_mission_fatal(struct mhi_controller *c, int ret)
{
	int i;

	lockdep_assert_held(&c->pm_mutex);
	/* Drain software users before removing EP memory decoding. */
	psyche_efs_stop(c, true);
	psyche_mhi_er_poll_pause(c);
	for (i = 0; i < c->total_ev_rings; i++)
		if (!c->mhi_event[i].offload_ev)
			tasklet_disable(&c->mhi_event[i].task);

	/* No pm_lock across PCI operations or IRQ synchronization. */
	psyche_mission_quiesce(c->cntrl_dev);
	psyche_mission_bar(c, true);
	write_lock_irq(&c->pm_lock);
	c->pm_state = MHI_PM_LD_ERR_FATAL_DETECT;
	c->ee = MHI_EE_DISABLE_TRANSITION;
	c->dev_state = MHI_STATE_RESET;
	WRITE_ONCE(psyche_posting, NULL);
	write_unlock_irq(&c->pm_lock);
	psyche_mhi_er_poll_stop(c);
	for (i = 0; i < c->total_ev_rings; i++)
		if (!c->mhi_event[i].offload_ev)
			tasklet_enable(&c->mhi_event[i].task);
	wake_up_all(&c->state_event);
	dev_err(c->cntrl_dev, "mission fatal error=%d, MMIO blocked and poller stopped\n", ret);
}

static atomic_t psyche_cycle_state = ATOMIC_INIT(PSYCHE_UNRUN);

static int psyche_mission_once(struct mhi_controller *c)
{
	struct device *dev = c->cntrl_dev;
	unsigned int mode = psyche_mission_mode();
	bool cycled = false;
	int ret;

	if (READ_ONCE(psyche_posting) != c)
		return 0;
	if (!mode || mode > 2)
		goto skip;
	if (!psyche_mission_registered()) {
		dev_warn(dev, "mission PCIe2 unavailable, skipping M3 cycle\n");
		goto skip;
	}

	/* Removal can be flushing this worker. Never wait for its device lock. */
	if (!device_trylock(dev)) {
		dev_warn(dev, "mission device busy, cycle not claimed\n");
		goto skip;
	}
	if (atomic_cmpxchg(&psyche_cycle_state, PSYCHE_UNRUN,
			   PSYCHE_RUNNING) != PSYCHE_UNRUN) {
		device_unlock(dev);
		goto skip;
	}

	mutex_lock(&c->pm_mutex);
	ret = psyche_mission_run(c, mode, &cycled);
	if (ret)
		psyche_mission_fatal(c, ret);
	if (!ret && !cycled)
		atomic_set(&psyche_cycle_state, PSYCHE_UNRUN);
	else
		atomic_set(&psyche_cycle_state, ret ? PSYCHE_FAILED : PSYCHE_DONE);
	mutex_unlock(&c->pm_mutex);
	device_unlock(dev);
	if (ret || cycled)
		return ret;

skip:
	write_lock_irq(&c->pm_lock);
	if (READ_ONCE(psyche_posting) == c)
		WRITE_ONCE(psyche_posting, NULL);
	write_unlock_irq(&c->pm_lock);
	wake_up_all(&c->state_event);
	return 0;
}
#endif

/* Handle device Mission Mode transition */
static int mhi_pm_mission_mode_transition(struct mhi_controller *mhi_cntrl)
{
	struct mhi_event *mhi_event;
	struct device *dev = &mhi_cntrl->mhi_dev->dev;
	enum mhi_ee_type ee = MHI_EE_MAX, current_ee = mhi_cntrl->ee;
	int i, ret;

	dev_dbg(dev, "Processing Mission Mode transition\n");

	write_lock_irq(&mhi_cntrl->pm_lock);
	if (MHI_REG_ACCESS_VALID(mhi_cntrl->pm_state))
		ee = mhi_get_exec_env(mhi_cntrl);

	if (!MHI_IN_MISSION_MODE(ee)) {
		mhi_cntrl->pm_state = MHI_PM_LD_ERR_FATAL_DETECT;
		write_unlock_irq(&mhi_cntrl->pm_lock);
		wake_up_all(&mhi_cntrl->state_event);
		return -EIO;
	}
	if (current_ee == ee && MHI_IN_MISSION_MODE(current_ee)) {
		write_unlock_irq(&mhi_cntrl->pm_lock);
		dev_info(dev, "Already in Mission Mode (ee=%d), skipping duplicate transition\n", ee);
		return 0;
	}
	if (ee == MHI_EE_AMSS && psyche_mission_enabled(mhi_cntrl))
		WRITE_ONCE(psyche_posting, mhi_cntrl);
	mhi_cntrl->ee = ee;
	write_unlock_irq(&mhi_cntrl->pm_lock);

	if (READ_ONCE(psyche_posting) != mhi_cntrl)
		wake_up_all(&mhi_cntrl->state_event);

	device_for_each_child(&mhi_cntrl->mhi_dev->dev, &current_ee,
			      mhi_destroy_device);
#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	/* Before runtime PM is allowed and before taking the M0 wake vote. */
	ret = psyche_mission_once(mhi_cntrl);
	if (ret)
		return ret;
#endif
	if (READ_ONCE(psyche_posting) != mhi_cntrl) {
		mhi_cntrl->status_cb(mhi_cntrl, MHI_CB_EE_MISSION_MODE);
		mhi_uevent_notify(mhi_cntrl, mhi_cntrl->ee);
	}

	/* Force MHI to be in M0 state before continuing */
	ret = __mhi_device_get_sync(mhi_cntrl);
	if (ret)
		return ret;

	read_lock_bh(&mhi_cntrl->pm_lock);

	if (MHI_PM_IN_ERROR_STATE(mhi_cntrl->pm_state)) {
		ret = -EIO;
		goto error_mission_mode;
	}

	/* Add elements to all HW event rings */
	mhi_event = mhi_cntrl->mhi_event;
	for (i = 0; i < mhi_cntrl->total_ev_rings; i++, mhi_event++) {
		struct mhi_ring *ring = &mhi_event->ring;
		bool posting = READ_ONCE(psyche_posting) == mhi_cntrl;

		if (mhi_event->offload_ev || !mhi_event->hw_ring)
			continue;

		/* Serialize WP publication with the M0 replay during the cycle. */
		if (posting)
			spin_lock_irq(&mhi_event->lock);
		ring->wp = ring->base + ring->len - ring->el_size;
		*ring->ctxt_wp = cpu_to_le64(ring->iommu_base + ring->len - ring->el_size);
		/* Update to all cores */
		smp_wmb();

		if (!posting)
			spin_lock_irq(&mhi_event->lock);
		if (posting && (mhi_event->db_cfg.reset_req ||
				mhi_event->db_cfg.brstmode == MHI_DB_BRST_ENABLE))
			mhi_event->db_cfg.db_mode = true;
		if (MHI_DB_ACCESS_VALID(mhi_cntrl))
			mhi_ring_er_db(mhi_event);
		spin_unlock_irq(&mhi_event->lock);
	}

	read_unlock_bh(&mhi_cntrl->pm_lock);

	if (READ_ONCE(psyche_posting) == mhi_cntrl) {
		write_lock_irq(&mhi_cntrl->pm_lock);
		if (mhi_cntrl->ee != MHI_EE_AMSS ||
		    MHI_PM_IN_ERROR_STATE(mhi_cntrl->pm_state)) {
			write_unlock_irq(&mhi_cntrl->pm_lock);
			ret = -EIO;
			read_lock_bh(&mhi_cntrl->pm_lock);
			goto error_mission_mode;
		}
		WRITE_ONCE(psyche_posting, NULL);
		write_unlock_irq(&mhi_cntrl->pm_lock);
		wake_up_all(&mhi_cntrl->state_event);
		mhi_cntrl->status_cb(mhi_cntrl, MHI_CB_EE_MISSION_MODE);
		mhi_uevent_notify(mhi_cntrl, mhi_cntrl->ee);
	}

	if (mhi_cntrl->name && !strcmp(mhi_cntrl->name, "qcom-sdx55m"))
		psyche_mhi_sfr_init(mhi_cntrl);

	/*
	 * The MHI devices are only created when the client device switches its
	 * Execution Environment (EE) to either SBL or AMSS states
	 */
	mhi_create_devices(mhi_cntrl);

	read_lock_bh(&mhi_cntrl->pm_lock);

error_mission_mode:
	mhi_cntrl->wake_put(mhi_cntrl, false);
	read_unlock_bh(&mhi_cntrl->pm_lock);

	return ret;
}

/* Check the raw value first: all ones also satisfies MHISTATUS_READY. */
static int psyche_poll_shutdown(struct mhi_controller *c, u32 offset, u32 mask, u32 value)
{
	u32 raw, retry = c->timeout_ms / 25;

	while (retry--) {
		if (psyche_pcie2_link_state() != PSYCHE_PCIE_LINK_UP ||
		    mhi_read_reg(c, c->regs, offset, &raw) || raw == U32_MAX)
			return -ENOLINK;
		if ((raw & mask) == value)
			return 0;
		fsleep(25000);
	}
	return -ETIMEDOUT;
}

static void psyche_modem_reset(struct mhi_controller *c)
{
	struct device *dev = &c->mhi_dev->dev;
	u32 ctrl, ee;
	int ret;

	if (psyche_pcie2_link_state() != PSYCHE_PCIE_LINK_UP)
		return;
	if (c->rddm_image && (mhi_read_reg(c, c->bhi, BHI_EXECENV, &ee) ||
			      ee == U32_MAX || ee == MHI_EE_RDDM))
		return;
	if (mhi_read_reg(c, c->regs, MHICTRL, &ctrl) || ctrl == U32_MAX ||
	    psyche_pcie2_link_state() != PSYCHE_PCIE_LINK_UP)
		return;
	mhi_write_reg(c, c->regs, MHICTRL, ctrl | MHICTRL_RESET_MASK);

	ret = psyche_poll_shutdown(c, MHICTRL, MHICTRL_RESET_MASK, 0);
	if (ret) {
		dev_err(dev, "MHI reset failed: %d\n", ret);
		return;
	}

	if (psyche_pcie2_link_state() != PSYCHE_PCIE_LINK_UP)
		return;
	mhi_write_reg(c, c->bhi, BHI_INTVEC, 0);
	if (psyche_pcie2_link_state() != PSYCHE_PCIE_LINK_UP ||
	    mhi_read_reg(c, c->bhi, BHI_EXECENV, &ee) || ee == U32_MAX || MHI_IN_PBL(ee))
		return;
	ret = psyche_poll_shutdown(c, MHISTATUS, MHISTATUS_READY_MASK, MHISTATUS_READY_MASK);
	if (ret)
		dev_err(dev, "MHI READY failed: %d\n", ret);
}

/* Handle shutdown transitions */
static void mhi_pm_disable_transition(struct mhi_controller *mhi_cntrl,
				      bool destroy_device)
{
	enum mhi_pm_state cur_state;
	struct mhi_event *mhi_event;
	struct mhi_cmd_ctxt *cmd_ctxt;
	struct mhi_cmd *mhi_cmd;
	struct mhi_event_ctxt *er_ctxt;
	struct device *dev = &mhi_cntrl->mhi_dev->dev;
	int ret, i;

	dev_dbg(dev, "Processing disable transition with PM state: %s\n",
		to_mhi_pm_state_str(mhi_cntrl->pm_state));

	mutex_lock(&mhi_cntrl->pm_mutex);

#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	psyche_efs_stop(mhi_cntrl, true);
	psyche_runtime_fatal_flush(mhi_cntrl);
#endif
	/* Trigger MHI RESET so that the device will not access host memory */
	if (!MHI_PM_IN_FATAL_STATE(mhi_cntrl->pm_state)) {
		if (psyche_is_modem(mhi_cntrl)) {
			psyche_modem_reset(mhi_cntrl);
			goto skip_mhi_reset;
		}

		/* Skip MHI RESET if in RDDM state */
		if (mhi_cntrl->rddm_image && mhi_get_exec_env(mhi_cntrl) == MHI_EE_RDDM)
			goto skip_mhi_reset;

		dev_dbg(dev, "Triggering MHI Reset in device\n");
		mhi_set_mhi_state(mhi_cntrl, MHI_STATE_RESET);

		/* Wait for the reset bit to be cleared by the device */
		ret = mhi_poll_reg_field(mhi_cntrl, mhi_cntrl->regs, MHICTRL,
				 MHICTRL_RESET_MASK, 0, 25000, mhi_cntrl->timeout_ms);
		if (ret)
			dev_err(dev, "Device failed to clear MHI Reset\n");

		/*
		 * Device will clear BHI_INTVEC as a part of RESET processing,
		 * hence re-program it
		 */
		mhi_write_reg(mhi_cntrl, mhi_cntrl->bhi, BHI_INTVEC, 0);

		if (!MHI_IN_PBL(mhi_get_exec_env(mhi_cntrl))) {
			/* wait for ready to be set */
			ret = mhi_poll_reg_field(mhi_cntrl, mhi_cntrl->regs,
						 MHISTATUS, MHISTATUS_READY_MASK,
						 1, 25000, mhi_cntrl->timeout_ms);
			if (ret)
				dev_err(dev, "Device failed to enter READY state\n");
		}
	}

skip_mhi_reset:
	dev_dbg(dev,
		 "Waiting for all pending event ring processing to complete\n");
	mhi_event = mhi_cntrl->mhi_event;
	for (i = 0; i < mhi_cntrl->total_ev_rings; i++, mhi_event++) {
		if (mhi_event->offload_ev)
			continue;
		disable_irq(mhi_cntrl->irq[mhi_event->irq]);
		tasklet_kill(&mhi_event->task);
	}

	/* Release lock and wait for all pending threads to complete */
	mutex_unlock(&mhi_cntrl->pm_mutex);
	dev_dbg(dev, "Waiting for all pending threads to complete\n");
	wake_up_all(&mhi_cntrl->state_event);

	/*
	 * Only destroy the 'struct device' for channels if indicated by the
	 * 'destroy_device' flag. Because, during system suspend or hibernation
	 * state, there is no need to destroy the 'struct device' as the endpoint
	 * device would still be physically attached to the machine.
	 */
	if (destroy_device) {
		dev_dbg(dev, "Reset all active channels and remove MHI devices\n");
		device_for_each_child(&mhi_cntrl->mhi_dev->dev, NULL, mhi_destroy_device);
	}

	mutex_lock(&mhi_cntrl->pm_mutex);

	WARN_ON(atomic_read(&mhi_cntrl->dev_wake));
	WARN_ON(atomic_read(&mhi_cntrl->pending_pkts));

	/* Reset the ev rings and cmd rings */
	dev_dbg(dev, "Resetting EV CTXT and CMD CTXT\n");
	mhi_cmd = mhi_cntrl->mhi_cmd;
	cmd_ctxt = mhi_cntrl->mhi_ctxt->cmd_ctxt;
	for (i = 0; i < NR_OF_CMD_RINGS; i++, mhi_cmd++, cmd_ctxt++) {
		struct mhi_ring *ring = &mhi_cmd->ring;

		ring->rp = ring->base;
		ring->wp = ring->base;
		cmd_ctxt->rp = cmd_ctxt->rbase;
		cmd_ctxt->wp = cmd_ctxt->rbase;
	}

	mhi_event = mhi_cntrl->mhi_event;
	er_ctxt = mhi_cntrl->mhi_ctxt->er_ctxt;
	for (i = 0; i < mhi_cntrl->total_ev_rings; i++, er_ctxt++,
		     mhi_event++) {
		struct mhi_ring *ring = &mhi_event->ring;

		/* Skip offload events */
		if (mhi_event->offload_ev)
			continue;

		ring->rp = ring->base;
		ring->wp = ring->base;
		er_ctxt->rp = er_ctxt->rbase;
		er_ctxt->wp = er_ctxt->rbase;
	}

	/* Move to disable state */
	write_lock_irq(&mhi_cntrl->pm_lock);
	cur_state = mhi_tryset_pm_state(mhi_cntrl, MHI_PM_DISABLE);
	write_unlock_irq(&mhi_cntrl->pm_lock);
	if (unlikely(cur_state != MHI_PM_DISABLE))
		dev_err(dev, "Error moving from PM state: %s to: %s\n",
			to_mhi_pm_state_str(cur_state),
			to_mhi_pm_state_str(MHI_PM_DISABLE));

	dev_dbg(dev, "Exiting with PM state: %s, MHI state: %s\n",
		to_mhi_pm_state_str(mhi_cntrl->pm_state),
		mhi_state_str(mhi_cntrl->dev_state));

	mutex_unlock(&mhi_cntrl->pm_mutex);
}

/* Handle system error transitions */
static void mhi_pm_sys_error_transition(struct mhi_controller *mhi_cntrl)
{
	enum mhi_pm_state cur_state, prev_state;
	enum dev_st_transition next_state;
	struct mhi_event *mhi_event;
	struct mhi_cmd_ctxt *cmd_ctxt;
	struct mhi_cmd *mhi_cmd;
	struct mhi_event_ctxt *er_ctxt;
	struct device *dev = &mhi_cntrl->mhi_dev->dev;
	bool reset_device = false;
	int ret, i;

	dev_dbg(dev, "Transitioning from PM state: %s to: %s\n",
		to_mhi_pm_state_str(mhi_cntrl->pm_state),
		to_mhi_pm_state_str(MHI_PM_SYS_ERR_PROCESS));

	/* We must notify MHI control driver so it can clean up first */
	mhi_cntrl->status_cb(mhi_cntrl, MHI_CB_SYS_ERROR);

	mutex_lock(&mhi_cntrl->pm_mutex);
	write_lock_irq(&mhi_cntrl->pm_lock);
	psyche_mhi_fast_reset_locked(mhi_cntrl);
	prev_state = mhi_cntrl->pm_state;
	cur_state = mhi_tryset_pm_state(mhi_cntrl, MHI_PM_SYS_ERR_PROCESS);
	write_unlock_irq(&mhi_cntrl->pm_lock);

	if (cur_state != MHI_PM_SYS_ERR_PROCESS) {
		dev_err(dev, "Failed to transition from PM state: %s to: %s\n",
			to_mhi_pm_state_str(cur_state),
			to_mhi_pm_state_str(MHI_PM_SYS_ERR_PROCESS));
		goto exit_sys_error_transition;
	}

	mhi_cntrl->ee = MHI_EE_DISABLE_TRANSITION;
	mhi_cntrl->dev_state = MHI_STATE_RESET;

	/* Wake up threads waiting for state transition */
	wake_up_all(&mhi_cntrl->state_event);

	mhi_uevent_notify(mhi_cntrl, mhi_cntrl->ee);

	if (MHI_REG_ACCESS_VALID(prev_state)) {
		/*
		 * If the device is in PBL or SBL, it will only respond to
		 * RESET if the device is in SYSERR state. SYSERR might
		 * already be cleared at this point.
		 */
		enum mhi_state cur_state = mhi_get_mhi_state(mhi_cntrl);
		enum mhi_ee_type cur_ee = mhi_get_exec_env(mhi_cntrl);

		if (cur_state == MHI_STATE_SYS_ERR)
			reset_device = true;
		else if (cur_ee != MHI_EE_PBL && cur_ee != MHI_EE_SBL)
			reset_device = true;
	}

#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	psyche_efs_stop(mhi_cntrl, true);
	psyche_runtime_fatal_flush(mhi_cntrl);
#endif
	/* Trigger MHI RESET so that the device will not access host memory */
	if (reset_device) {
		u32 in_reset = -1;
		unsigned long timeout = msecs_to_jiffies(mhi_cntrl->timeout_ms);

		dev_dbg(dev, "Triggering MHI Reset in device\n");
		mhi_set_mhi_state(mhi_cntrl, MHI_STATE_RESET);

		/* Wait for the reset bit to be cleared by the device */
		ret = wait_event_timeout(mhi_cntrl->state_event,
					 mhi_read_reg_field(mhi_cntrl,
							    mhi_cntrl->regs,
							    MHICTRL,
							    MHICTRL_RESET_MASK,
							    &in_reset) ||
					!in_reset, timeout);
		if (!ret || in_reset) {
			dev_err(dev, "Device failed to exit MHI Reset state\n");
			write_lock_irq(&mhi_cntrl->pm_lock);
			cur_state = mhi_tryset_pm_state(mhi_cntrl,
							MHI_PM_SYS_ERR_FAIL);
			write_unlock_irq(&mhi_cntrl->pm_lock);
			/* Shutdown may have occurred, otherwise cleanup now */
			if (cur_state != MHI_PM_SYS_ERR_FAIL)
				goto exit_sys_error_transition;
		}

		/*
		 * Device will clear BHI_INTVEC as a part of RESET processing,
		 * hence re-program it
		 */
		mhi_write_reg(mhi_cntrl, mhi_cntrl->bhi, BHI_INTVEC, 0);
	}

	dev_dbg(dev,
		"Waiting for all pending event ring processing to complete\n");
	mhi_event = mhi_cntrl->mhi_event;
	for (i = 0; i < mhi_cntrl->total_ev_rings; i++, mhi_event++) {
		if (mhi_event->offload_ev)
			continue;
		tasklet_kill(&mhi_event->task);
	}

	/* Release lock and wait for all pending threads to complete */
	mutex_unlock(&mhi_cntrl->pm_mutex);
	dev_dbg(dev, "Waiting for all pending threads to complete\n");
	wake_up_all(&mhi_cntrl->state_event);

	dev_dbg(dev, "Reset all active channels and remove MHI devices\n");
	device_for_each_child(&mhi_cntrl->mhi_dev->dev, NULL, mhi_destroy_device);

	mutex_lock(&mhi_cntrl->pm_mutex);

	WARN_ON(atomic_read(&mhi_cntrl->dev_wake));
	WARN_ON(atomic_read(&mhi_cntrl->pending_pkts));

	/* Reset the ev rings and cmd rings */
	dev_dbg(dev, "Resetting EV CTXT and CMD CTXT\n");
	mhi_cmd = mhi_cntrl->mhi_cmd;
	cmd_ctxt = mhi_cntrl->mhi_ctxt->cmd_ctxt;
	for (i = 0; i < NR_OF_CMD_RINGS; i++, mhi_cmd++, cmd_ctxt++) {
		struct mhi_ring *ring = &mhi_cmd->ring;

		ring->rp = ring->base;
		ring->wp = ring->base;
		cmd_ctxt->rp = cmd_ctxt->rbase;
		cmd_ctxt->wp = cmd_ctxt->rbase;
	}

	mhi_event = mhi_cntrl->mhi_event;
	er_ctxt = mhi_cntrl->mhi_ctxt->er_ctxt;
	for (i = 0; i < mhi_cntrl->total_ev_rings; i++, er_ctxt++,
	     mhi_event++) {
		struct mhi_ring *ring = &mhi_event->ring;

		/* Skip offload events */
		if (mhi_event->offload_ev)
			continue;

		ring->rp = ring->base;
		ring->wp = ring->base;
		er_ctxt->rp = er_ctxt->rbase;
		er_ctxt->wp = er_ctxt->rbase;
	}

	/* Transition to next state */
	if (MHI_IN_PBL(mhi_get_exec_env(mhi_cntrl))) {
		write_lock_irq(&mhi_cntrl->pm_lock);
		cur_state = mhi_tryset_pm_state(mhi_cntrl, MHI_PM_POR);
		write_unlock_irq(&mhi_cntrl->pm_lock);
		if (cur_state != MHI_PM_POR) {
			dev_err(dev, "Error moving to state %s from %s\n",
				to_mhi_pm_state_str(MHI_PM_POR),
				to_mhi_pm_state_str(cur_state));
			goto exit_sys_error_transition;
		}
		next_state = DEV_ST_TRANSITION_PBL;
	} else {
		next_state = DEV_ST_TRANSITION_READY;
	}

	mhi_queue_state_transition(mhi_cntrl, next_state);

exit_sys_error_transition:
	dev_dbg(dev, "Exiting with PM state: %s, MHI state: %s\n",
		to_mhi_pm_state_str(mhi_cntrl->pm_state),
		mhi_state_str(mhi_cntrl->dev_state));

	mutex_unlock(&mhi_cntrl->pm_mutex);
}

/* Queue a new work item and schedule work */
int mhi_queue_state_transition(struct mhi_controller *mhi_cntrl,
			       enum dev_st_transition state)
{
	struct state_transition *item = kmalloc(sizeof(*item), GFP_ATOMIC);
	unsigned long flags;

	if (!item)
		return -ENOMEM;

	item->state = state;
	spin_lock_irqsave(&mhi_cntrl->transition_lock, flags);
	list_add_tail(&item->node, &mhi_cntrl->transition_list);
	spin_unlock_irqrestore(&mhi_cntrl->transition_lock, flags);

	queue_work(mhi_cntrl->hiprio_wq, &mhi_cntrl->st_worker);

	return 0;
}

/* SYS_ERR worker */
void mhi_pm_sys_err_handler(struct mhi_controller *mhi_cntrl)
{
	struct device *dev = &mhi_cntrl->mhi_dev->dev;

	/* skip if controller supports RDDM */
	if (mhi_cntrl->rddm_image) {
		dev_dbg(dev, "Controller supports RDDM, skip SYS_ERROR\n");
		return;
	}

	mhi_queue_state_transition(mhi_cntrl, DEV_ST_TRANSITION_SYS_ERR);
}

/* Device State Transition worker */
void mhi_pm_st_worker(struct work_struct *work)
{
	struct state_transition *itr, *tmp;
	LIST_HEAD(head);
	struct mhi_controller *mhi_cntrl = container_of(work,
							struct mhi_controller,
							st_worker);
	int ret;

	spin_lock_irq(&mhi_cntrl->transition_lock);
	list_splice_tail_init(&mhi_cntrl->transition_list, &head);
	spin_unlock_irq(&mhi_cntrl->transition_lock);

	list_for_each_entry_safe(itr, tmp, &head, node) {
		list_del(&itr->node);

		/* Discard stale firmware work after a fatal failure. */
		if (MHI_PM_IN_FATAL_STATE(READ_ONCE(mhi_cntrl->pm_state)) &&
		    (psyche_mission_enabled(mhi_cntrl) ||
		     psyche_runtime_fatal_active(mhi_cntrl)) &&
		    itr->state != DEV_ST_TRANSITION_DISABLE &&
		    itr->state != DEV_ST_TRANSITION_DISABLE_DESTROY_DEVICE) {
			kfree(itr);
			continue;
		}

		trace_mhi_pm_st_transition(mhi_cntrl, itr->state);

		switch (itr->state) {
		case DEV_ST_TRANSITION_PBL:
			write_lock_irq(&mhi_cntrl->pm_lock);
			if (MHI_REG_ACCESS_VALID(mhi_cntrl->pm_state))
				mhi_cntrl->ee = mhi_get_exec_env(mhi_cntrl);
			write_unlock_irq(&mhi_cntrl->pm_lock);
			mhi_fw_load_handler(mhi_cntrl);
			break;
		case DEV_ST_TRANSITION_SBL:
			write_lock_irq(&mhi_cntrl->pm_lock);
			mhi_cntrl->ee = MHI_EE_SBL;
			write_unlock_irq(&mhi_cntrl->pm_lock);
			/*
			 * The MHI devices are only created when the client
			 * device switches its Execution Environment (EE) to
			 * either SBL or AMSS states
			 */
			mhi_create_devices(mhi_cntrl);
			if (mhi_cntrl->fbc_download)
				mhi_download_amss_image(mhi_cntrl);

			mhi_uevent_notify(mhi_cntrl, mhi_cntrl->ee);
			break;
		case DEV_ST_TRANSITION_MISSION_MODE:
			ret = mhi_pm_mission_mode_transition(mhi_cntrl);
			if (!ret)
				break;
#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
			/* Also cover failure of the final M0 vote before HW posting. */
			if (READ_ONCE(psyche_posting) == mhi_cntrl &&
			    atomic_read(&psyche_cycle_state) == PSYCHE_DONE) {
				mutex_lock(&mhi_cntrl->pm_mutex);
				psyche_mission_fatal(mhi_cntrl, ret);
				atomic_set(&psyche_cycle_state, PSYCHE_FAILED);
				mutex_unlock(&mhi_cntrl->pm_mutex);
			}
#endif
			dev_err(mhi_cntrl->cntrl_dev, "Mission failed ret=%d pm=%x\n",
				ret, mhi_cntrl->pm_state);
			break;
		case DEV_ST_TRANSITION_FP:
			write_lock_irq(&mhi_cntrl->pm_lock);
			mhi_cntrl->ee = MHI_EE_FP;
			write_unlock_irq(&mhi_cntrl->pm_lock);
			mhi_create_devices(mhi_cntrl);
			mhi_uevent_notify(mhi_cntrl, mhi_cntrl->ee);
			break;
		case DEV_ST_TRANSITION_READY:
			mhi_ready_state_transition(mhi_cntrl);
			break;
		case DEV_ST_TRANSITION_SYS_ERR:
			mhi_pm_sys_error_transition(mhi_cntrl);
			break;
		case DEV_ST_TRANSITION_DISABLE:
			mhi_pm_disable_transition(mhi_cntrl, false);
			break;
		case DEV_ST_TRANSITION_DISABLE_DESTROY_DEVICE:
			mhi_pm_disable_transition(mhi_cntrl, true);
			break;
		default:
			break;
		}
		kfree(itr);
	}
}

int mhi_pm_suspend(struct mhi_controller *mhi_cntrl)
{
	struct mhi_chan *itr, *tmp;
	struct device *dev = &mhi_cntrl->mhi_dev->dev;
	enum mhi_pm_state new_state;
	int ret;

	if (mhi_cntrl->pm_state == MHI_PM_DISABLE)
		return -EINVAL;

	if (MHI_PM_IN_ERROR_STATE(mhi_cntrl->pm_state))
		return -EIO;

	/* Return busy if there are any pending resources */
	if (atomic_read(&mhi_cntrl->dev_wake) ||
	    atomic_read(&mhi_cntrl->pending_pkts))
		return -EBUSY;

	/* Take MHI out of M2 state */
	read_lock_bh(&mhi_cntrl->pm_lock);
	mhi_cntrl->wake_get(mhi_cntrl, false);
	read_unlock_bh(&mhi_cntrl->pm_lock);

	ret = wait_event_timeout(mhi_cntrl->state_event,
				 mhi_cntrl->dev_state == MHI_STATE_M0 ||
				 mhi_cntrl->dev_state == MHI_STATE_M1 ||
				 MHI_PM_IN_ERROR_STATE(mhi_cntrl->pm_state),
				 msecs_to_jiffies(mhi_cntrl->timeout_ms));

	read_lock_bh(&mhi_cntrl->pm_lock);
	mhi_cntrl->wake_put(mhi_cntrl, false);
	read_unlock_bh(&mhi_cntrl->pm_lock);

	if (!ret || MHI_PM_IN_ERROR_STATE(mhi_cntrl->pm_state)) {
		dev_err(dev,
			"Could not enter M0/M1 state");
		return -EIO;
	}

#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	psyche_efs_stop(mhi_cntrl, false);
#endif
	write_lock_irq(&mhi_cntrl->pm_lock);

	if (atomic_read(&mhi_cntrl->dev_wake) ||
	    atomic_read(&mhi_cntrl->pending_pkts)) {
		write_unlock_irq(&mhi_cntrl->pm_lock);
#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
		psyche_efs_start(mhi_cntrl, true);
#endif
		return -EBUSY;
	}

	dev_dbg(dev, "Allowing M3 transition\n");
	new_state = mhi_tryset_pm_state(mhi_cntrl, MHI_PM_M3_ENTER);
	if (new_state != MHI_PM_M3_ENTER) {
		write_unlock_irq(&mhi_cntrl->pm_lock);
#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
		psyche_efs_start(mhi_cntrl, true);
#endif
		dev_err(dev,
			"Error setting to PM state: %s from: %s\n",
			to_mhi_pm_state_str(MHI_PM_M3_ENTER),
			to_mhi_pm_state_str(mhi_cntrl->pm_state));
		return -EIO;
	}

	/* Set MHI to M3 and wait for completion */
	mhi_set_mhi_state(mhi_cntrl, MHI_STATE_M3);
	write_unlock_irq(&mhi_cntrl->pm_lock);
	dev_dbg(dev, "Waiting for M3 completion\n");

	ret = wait_event_timeout(mhi_cntrl->state_event,
				 mhi_cntrl->dev_state == MHI_STATE_M3 ||
				 MHI_PM_IN_ERROR_STATE(mhi_cntrl->pm_state),
				 msecs_to_jiffies(mhi_cntrl->timeout_ms));

	if (!ret || MHI_PM_IN_ERROR_STATE(mhi_cntrl->pm_state)) {
		dev_err(dev,
			"Did not enter M3 state, MHI state: %s, PM state: %s\n",
			mhi_state_str(mhi_cntrl->dev_state),
			to_mhi_pm_state_str(mhi_cntrl->pm_state));
		return -EIO;
	}

	/* Notify clients about entering LPM */
	list_for_each_entry_safe(itr, tmp, &mhi_cntrl->lpm_chans, node) {
		mutex_lock(&itr->mutex);
		if (itr->mhi_dev)
			mhi_notify(itr->mhi_dev, MHI_CB_LPM_ENTER);
		mutex_unlock(&itr->mutex);
	}

	psyche_mhi_er_poll_pause(mhi_cntrl);

	return 0;
}
EXPORT_SYMBOL_GPL(mhi_pm_suspend);

#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
static int psyche_m0_blocked(struct device *dev, const char *why)
{
	dev_err(dev, "M0 blocked: %s\n", why);
	return -EIO;
}

static bool psyche_mhi_rc_resume_ready(struct mhi_controller *mhi_cntrl)
{
	if (psyche_is_modem(mhi_cntrl))
		return psyche_pcie2_resume_ready();
	if (psyche_is_wifi(mhi_cntrl))
		return psyche_pcie0_resume_ready();
	return true;
}
#endif

static int __mhi_pm_resume(struct mhi_controller *mhi_cntrl, bool force)
{
	enum mhi_state state;
	bool modem;
	struct mhi_chan *itr, *tmp;
	struct device *dev = &mhi_cntrl->mhi_dev->dev;
	enum mhi_pm_state cur_state;
	int ret;

	dev_dbg(dev, "Entered with PM state: %s, MHI state: %s\n",
		to_mhi_pm_state_str(mhi_cntrl->pm_state),
		mhi_state_str(mhi_cntrl->dev_state));

	if (mhi_cntrl->pm_state == MHI_PM_DISABLE)
		return 0;

	if (MHI_PM_IN_ERROR_STATE(mhi_cntrl->pm_state))
		return -EIO;

	modem = psyche_is_modem(mhi_cntrl);
#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	if (modem) {
		u32 status;

		if (!psyche_pcie2_resume_ready())
			return psyche_m0_blocked(dev, "RC/link unavailable before MHISTATUS");
		if (!mhi_cntrl->regs ||
		    mhi_read_reg(mhi_cntrl, mhi_cntrl->regs, MHISTATUS, &status))
			return psyche_m0_blocked(dev, "MHISTATUS read failed");
		if (status == U32_MAX)
			return psyche_m0_blocked(dev, "MHISTATUS all ones");

		/* SYSERR is independent of the encoded MHISTATE field. */
		state = FIELD_GET(MHISTATUS_MHISTATE_MASK, status);
		if ((status & MHISTATUS_SYSERR_MASK) || state == MHI_STATE_SYS_ERR)
			return psyche_m0_blocked(dev, "MHISTATUS SYSERR");
	} else
#endif
		state = mhi_get_mhi_state(mhi_cntrl);
	if (state != MHI_STATE_M3) {
		dev_warn(dev, "Resuming from non M3 state (%s)\n",
			 mhi_state_str(state));
		if (!force)
			return -EINVAL;
	}

	/* Notify clients about exiting LPM */
	list_for_each_entry_safe(itr, tmp, &mhi_cntrl->lpm_chans, node) {
		mutex_lock(&itr->mutex);
		if (itr->mhi_dev)
			mhi_notify(itr->mhi_dev, MHI_CB_LPM_EXIT);
		mutex_unlock(&itr->mutex);
	}

	write_lock_irq(&mhi_cntrl->pm_lock);
#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	/* Client callbacks can sleep. Recheck before committing M3_EXIT. */
	if (modem && !psyche_pcie2_resume_ready()) {
		write_unlock_irq(&mhi_cntrl->pm_lock);
		return psyche_m0_blocked(dev, "RC/link unavailable before M3_EXIT");
	}
#endif
	cur_state = mhi_tryset_pm_state(mhi_cntrl, MHI_PM_M3_EXIT);
	if (cur_state != MHI_PM_M3_EXIT) {
		write_unlock_irq(&mhi_cntrl->pm_lock);
		dev_info(dev,
			 "Error setting to PM state: %s from: %s\n",
			 to_mhi_pm_state_str(MHI_PM_M3_EXIT),
			 to_mhi_pm_state_str(mhi_cntrl->pm_state));
		return -EIO;
	}

#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	psyche_efs_start(mhi_cntrl, false);
#endif
	/* Set MHI to M0 and wait for completion */
	mhi_set_mhi_state(mhi_cntrl, MHI_STATE_M0);
	write_unlock_irq(&mhi_cntrl->pm_lock);

	psyche_mhi_er_poll_resume(mhi_cntrl);

	ret = wait_event_timeout(mhi_cntrl->state_event,
				 mhi_cntrl->dev_state == MHI_STATE_M0 ||
				 mhi_cntrl->dev_state == MHI_STATE_M2 ||
				 MHI_PM_IN_ERROR_STATE(mhi_cntrl->pm_state),
				 msecs_to_jiffies(mhi_cntrl->timeout_ms));

	if (!ret || MHI_PM_IN_ERROR_STATE(mhi_cntrl->pm_state)) {
		dev_err(dev,
			"Did not enter M0 state, MHI state: %s, PM state: %s\n",
			mhi_state_str(mhi_cntrl->dev_state),
			to_mhi_pm_state_str(mhi_cntrl->pm_state));
		return -EIO;
	}

	return 0;
}

int mhi_pm_resume(struct mhi_controller *mhi_cntrl)
{
	return __mhi_pm_resume(mhi_cntrl, false);
}
EXPORT_SYMBOL_GPL(mhi_pm_resume);

int mhi_pm_resume_force(struct mhi_controller *mhi_cntrl)
{
	return __mhi_pm_resume(mhi_cntrl, true);
}
EXPORT_SYMBOL_GPL(mhi_pm_resume_force);

static void mhi_assert_dev_wake(struct mhi_controller *mhi_cntrl, bool force);

static void psyche_mhi_fast_sync_wake(struct mhi_controller *mhi_cntrl)
{
	unsigned long wflags;

	if (likely(!atomic_read(&mhi_cntrl->dev_wake) &&
		   !atomic_read(&mhi_cntrl->pending_pkts)))
		return;

	read_lock_bh(&mhi_cntrl->pm_lock);
	if (atomic_read(&mhi_cntrl->dev_wake) > 0) {
		if (mhi_cntrl->wake_get == mhi_assert_dev_wake &&
		    mhi_cntrl->wake_db) {
			spin_lock_irqsave(&mhi_cntrl->wlock, wflags);
			if (atomic_read(&mhi_cntrl->dev_wake) > 0 &&
			    MHI_WAKE_DB_FORCE_SET_VALID(mhi_cntrl->pm_state) &&
			    !mhi_cntrl->wake_set) {
				mhi_write_db(mhi_cntrl, mhi_cntrl->wake_db, 1);
				mhi_cntrl->wake_set = true;
			}
			spin_unlock_irqrestore(&mhi_cntrl->wlock, wflags);
		} else if (mhi_cntrl->pm_state == MHI_PM_M2) {
			mhi_cntrl->wake_get(mhi_cntrl, true);
			mhi_cntrl->wake_put(mhi_cntrl, true);
		}
	} else if (atomic_read(&mhi_cntrl->pending_pkts) > 0 &&
		   mhi_cntrl->pm_state == MHI_PM_M2) {
		mhi_cntrl->wake_get(mhi_cntrl, true);
		mhi_cntrl->wake_put(mhi_cntrl, true);
	}
	read_unlock_bh(&mhi_cntrl->pm_lock);
}

static void psyche_mhi_fast_unwind(struct mhi_controller *mhi_cntrl,
				   enum mhi_pm_state saved_pm,
				   enum mhi_state saved_dev)
{
	write_lock_irq(&mhi_cntrl->pm_lock);
	if (mhi_cntrl->pm_state == MHI_PM_M3 &&
	    mhi_cntrl->dev_state == MHI_STATE_M3_FAST) {
		if (mhi_tryset_pm_state(mhi_cntrl, MHI_PM_M3_EXIT) == MHI_PM_M3_EXIT &&
		    mhi_tryset_pm_state(mhi_cntrl, MHI_PM_M0) == MHI_PM_M0) {
			if (saved_pm == MHI_PM_M2)
				WARN_ON_ONCE(mhi_tryset_pm_state(mhi_cntrl, MHI_PM_M2) !=
					     MHI_PM_M2);
			mhi_cntrl->dev_state = saved_dev;
		}
	}
	psyche_mhi_fast_reset_locked(mhi_cntrl);
	write_unlock_irq(&mhi_cntrl->pm_lock);

	psyche_mhi_fast_sync_wake(mhi_cntrl);

#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	psyche_efs_start(mhi_cntrl, true);
#endif
	psyche_mhi_er_poll_resume(mhi_cntrl);
	psyche_mhi_replay_events(mhi_cntrl);
	wake_up_all(&mhi_cntrl->state_event);
}

int psyche_mhi_fast_suspend(struct mhi_controller *mhi_cntrl)
{
	struct mhi_chan *itr, *tmp;
	struct device *dev = &mhi_cntrl->mhi_dev->dev;
	enum mhi_pm_state saved_pm;
	enum mhi_state saved_dev;
	bool saved_wake_set;
	unsigned long deadline;
	int i, ret;

	if (!psyche_mhi_fast_supported(mhi_cntrl))
		return -EOPNOTSUPP;

	/*
	 * Verify controller health before draining in-flight TX. Keep live TX
	 * unblocked throughout the drain and M2 wait windows so active frames
	 * are never dropped; tx_blocked and prepared commit atomically under
	 * pm_lock write exclusion alongside MHI_STATE_M3_FAST below.
	 */
	read_lock_bh(&mhi_cntrl->pm_lock);
	if (mhi_cntrl->pm_state == MHI_PM_DISABLE) {
		read_unlock_bh(&mhi_cntrl->pm_lock);
		return -EINVAL;
	}
	if (MHI_PM_IN_ERROR_STATE(mhi_cntrl->pm_state) ||
	    psyche_runtime_fatal_active(mhi_cntrl) ||
	    (psyche_is_modem(mhi_cntrl) && psyche_pcie2_link_state() == PSYCHE_PCIE_LINK_DOWN)) {
		read_unlock_bh(&mhi_cntrl->pm_lock);
		return -EIO;
	}
	if (mhi_cntrl->ee != MHI_EE_AMSS) {
		read_unlock_bh(&mhi_cntrl->pm_lock);
		return -EINVAL;
	}
	if (atomic_read(&mhi_cntrl->dev_wake) ||
	    (mhi_cntrl->pm_state != MHI_PM_M0 && mhi_cntrl->pm_state != MHI_PM_M2)) {
		read_unlock_bh(&mhi_cntrl->pm_lock);
		return -EBUSY;
	}
	read_unlock_bh(&mhi_cntrl->pm_lock);

	/* Drain any in-flight host TX packets without dropping new TX. */
	deadline = jiffies + msecs_to_jiffies(50);
	while (atomic_read(&mhi_cntrl->pending_pkts)) {
		if (MHI_PM_IN_ERROR_STATE(READ_ONCE(mhi_cntrl->pm_state)) ||
		    psyche_runtime_fatal_active(mhi_cntrl))
			return -EIO;
		if (time_after_eq(jiffies, deadline) ||
		    atomic_read(&mhi_cntrl->dev_wake) ||
		    pm_wakeup_pending())
			return -EBUSY;
		usleep_range(1000, 2000);
	}

	/*
	 * Give SDX55M a bounded window to complete an autonomous M1->M2
	 * transition (matching stock mhi_pm_fast_suspend), while still
	 * permitting a healthy idle M0 state if M2 does not occur.
	 */
	if (READ_ONCE(mhi_cntrl->dev_state) != MHI_STATE_M2) {
		u32 wait_ms = min_t(u32, mhi_cntrl->timeout_ms, 100);

		wait_event_timeout(mhi_cntrl->state_event,
				   READ_ONCE(mhi_cntrl->dev_state) == MHI_STATE_M2 ||
				   MHI_PM_IN_ERROR_STATE(READ_ONCE(mhi_cntrl->pm_state)) ||
				   psyche_runtime_fatal_active(mhi_cntrl) ||
				   atomic_read(&mhi_cntrl->dev_wake) ||
				   atomic_read(&mhi_cntrl->pending_pkts) ||
				   pm_wakeup_pending(),
				   msecs_to_jiffies(wait_ms));
	}

	if (MHI_PM_IN_ERROR_STATE(READ_ONCE(mhi_cntrl->pm_state)) ||
	    psyche_runtime_fatal_active(mhi_cntrl))
		return -EIO;
	if (atomic_read(&mhi_cntrl->pending_pkts) ||
	    atomic_read(&mhi_cntrl->dev_wake) ||
	    pm_wakeup_pending())
		return -EBUSY;

#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	psyche_efs_stop(mhi_cntrl, false);
#endif
	psyche_mhi_er_poll_pause(mhi_cntrl);

	/* Synchronize control and data event tasklets across state commit. */
	for (i = 0; i < mhi_cntrl->total_ev_rings; i++) {
		if (!mhi_cntrl->mhi_event[i].offload_ev)
			tasklet_disable(&mhi_cntrl->mhi_event[i].task);
	}

	write_lock_irq(&mhi_cntrl->pm_lock);
	if (MHI_PM_IN_ERROR_STATE(mhi_cntrl->pm_state) ||
	    psyche_runtime_fatal_active(mhi_cntrl) ||
	    (psyche_is_modem(mhi_cntrl) && psyche_pcie2_link_state() == PSYCHE_PCIE_LINK_DOWN) ||
	    mhi_cntrl->ee != MHI_EE_AMSS) {
		ret = -EIO;
		goto err_unlock_pm;
	}
	if (atomic_read(&mhi_cntrl->pending_pkts) ||
	    atomic_read(&mhi_cntrl->dev_wake) ||
	    (mhi_cntrl->pm_state != MHI_PM_M0 && mhi_cntrl->pm_state != MHI_PM_M2) ||
	    (mhi_cntrl->dev_state != MHI_STATE_M0 && mhi_cntrl->dev_state != MHI_STATE_M2) ||
	    psyche_mhi_has_pending_events(mhi_cntrl) ||
	    pm_wakeup_pending()) {
		ret = -EBUSY;
		goto err_unlock_pm;
	}

	saved_pm = mhi_cntrl->pm_state;
	saved_dev = mhi_cntrl->dev_state;
	spin_lock(&mhi_cntrl->wlock);
	saved_wake_set = mhi_cntrl->wake_set;
	spin_unlock(&mhi_cntrl->wlock);

	/*
	 * Transition host PM through valid MHI edges (M0/M2 -> M0 -> M3_ENTER
	 * -> M3) and record software MHI_STATE_M3_FAST WITHOUT issuing hardware
	 * MHICTRL = MHI_STATE_M3 (0x500), matching stock mhi_pm_fast_suspend.
	 */
	if (mhi_tryset_pm_state(mhi_cntrl, MHI_PM_M0) != MHI_PM_M0 ||
	    mhi_tryset_pm_state(mhi_cntrl, MHI_PM_M3_ENTER) != MHI_PM_M3_ENTER ||
	    mhi_tryset_pm_state(mhi_cntrl, MHI_PM_M3) != MHI_PM_M3) {
		mhi_cntrl->pm_state = saved_pm;
		mhi_cntrl->dev_state = saved_dev;
		ret = -EIO;
		goto err_unlock_pm;
	}
	mhi_cntrl->dev_state = MHI_STATE_M3_FAST;
	ret = psyche_mhi_fast_commit(mhi_cntrl, saved_pm, saved_dev, saved_wake_set);
	if (ret) {
		mhi_cntrl->pm_state = saved_pm;
		mhi_cntrl->dev_state = saved_dev;
		goto err_unlock_pm;
	}
	write_unlock_irq(&mhi_cntrl->pm_lock);

	for (i = 0; i < mhi_cntrl->total_ev_rings; i++) {
		if (!mhi_cntrl->mhi_event[i].offload_ev)
			tasklet_enable(&mhi_cntrl->mhi_event[i].task);
	}

	/* Flush doorbell work and drain any IRQ racing with state publication. */
#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	psyche_efs_stop(mhi_cntrl, false);
#endif
	for (i = 0; i < mhi_cntrl->nr_irqs; i++)
		synchronize_irq(mhi_cntrl->irq[i]);

	if (MHI_PM_IN_ERROR_STATE(READ_ONCE(mhi_cntrl->pm_state)) ||
	    psyche_runtime_fatal_active(mhi_cntrl)) {
		psyche_mhi_fast_unwind(mhi_cntrl, saved_pm, saved_dev);
		return -EIO;
	}
	if (psyche_mhi_fast_wake_pending(mhi_cntrl) ||
	    psyche_mhi_has_pending_events(mhi_cntrl) ||
	    atomic_read(&mhi_cntrl->pending_pkts) ||
	    atomic_read(&mhi_cntrl->dev_wake) ||
	    psyche_efs_busy(mhi_cntrl) ||
	    pm_wakeup_pending()) {
		psyche_mhi_fast_unwind(mhi_cntrl, saved_pm, saved_dev);
		return -EBUSY;
	}

	/* Notify clients about entering LPM */
	list_for_each_entry_safe(itr, tmp, &mhi_cntrl->lpm_chans, node) {
		mutex_lock(&itr->mutex);
		if (itr->mhi_dev)
			mhi_notify(itr->mhi_dev, MHI_CB_LPM_ENTER);
		mutex_unlock(&itr->mutex);
	}

	dev_dbg(dev, "Entered M3_FAST (saved_pm=%s saved_dev=%s wake_set=%d)\n",
		to_mhi_pm_state_str(saved_pm), mhi_state_str(saved_dev),
		saved_wake_set);
	return 0;

err_unlock_pm:
	psyche_mhi_fast_reset_locked(mhi_cntrl);
	write_unlock_irq(&mhi_cntrl->pm_lock);
	for (i = 0; i < mhi_cntrl->total_ev_rings; i++) {
		if (!mhi_cntrl->mhi_event[i].offload_ev)
			tasklet_enable(&mhi_cntrl->mhi_event[i].task);
	}
	psyche_mhi_er_poll_resume(mhi_cntrl);
#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	psyche_efs_start(mhi_cntrl, true);
#endif
	psyche_mhi_replay_events(mhi_cntrl);
	return ret;
}
EXPORT_SYMBOL_GPL(psyche_mhi_fast_suspend);

int psyche_mhi_fast_resume(struct mhi_controller *mhi_cntrl)
{
	struct mhi_chan *itr, *tmp;
	struct device *dev = &mhi_cntrl->mhi_dev->dev;
	enum mhi_pm_state saved_pm, cur_state;
	enum mhi_state saved_dev, hw_state;
	enum mhi_ee_type hw_ee;
	u32 raw_ee, status;
	bool need_hw_m0 = false, need_m0_reconcile = false, ctrl_pending = false;
	int ret;

	if (!psyche_mhi_fast_supported(mhi_cntrl))
		return -EOPNOTSUPP;

	if (!psyche_mhi_fast_snapshot(mhi_cntrl, &saved_pm, &saved_dev)) {
		if (mhi_cntrl->pm_state == MHI_PM_DISABLE)
			return 0;
		return -EINVAL;
	}

	if (mhi_cntrl->pm_state == MHI_PM_DISABLE) {
		psyche_mhi_fast_reset(mhi_cntrl);
		return 0;
	}
	if (MHI_PM_IN_ERROR_STATE(mhi_cntrl->pm_state) ||
	    psyche_runtime_fatal_active(mhi_cntrl)) {
		psyche_mhi_fast_reset(mhi_cntrl);
		return -EIO;
	}

	/* Preserve M3_FAST and its TX block for recovery on transient access failures. */
#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	if (!psyche_mhi_rc_resume_ready(mhi_cntrl)) {
		psyche_m0_blocked(dev, "fast resume RC/link unavailable");
		return -EHOSTDOWN;
	}
#endif

	if (!mhi_cntrl->regs || !mhi_cntrl->bhi ||
	    mhi_read_reg(mhi_cntrl, mhi_cntrl->bhi, BHI_EXECENV, &raw_ee) ||
	    mhi_read_reg(mhi_cntrl, mhi_cntrl->regs, MHISTATUS, &status)) {
#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
		return psyche_m0_blocked(dev, "fast resume EE/MHISTATUS read failed");
#else
		return -EIO;
#endif
	}
	if (raw_ee == U32_MAX || status == U32_MAX) {
#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
		return psyche_m0_blocked(dev, "fast resume MMIO all ones");
#else
		return -EIO;
#endif
	}

	hw_ee = raw_ee;
	hw_state = FIELD_GET(MHISTATUS_MHISTATE_MASK, status);

	if (hw_ee == MHI_EE_RDDM) {
		dev_err(dev, "fast resume detected RDDM (status=%#x state=%s)\n",
			status, mhi_state_str(hw_state));
		write_lock_irq(&mhi_cntrl->pm_lock);
		psyche_mhi_fast_reset_locked(mhi_cntrl);
		cur_state = mhi_tryset_pm_state(mhi_cntrl, MHI_PM_SYS_ERR_DETECT);
		if (cur_state == MHI_PM_SYS_ERR_DETECT)
			mhi_cntrl->ee = MHI_EE_RDDM;
		write_unlock_irq(&mhi_cntrl->pm_lock);
		if (cur_state == MHI_PM_SYS_ERR_DETECT) {
			if (mhi_cntrl->rddm_image) {
				mhi_cntrl->status_cb(mhi_cntrl, MHI_CB_EE_RDDM);
				mhi_uevent_notify(mhi_cntrl, MHI_EE_RDDM);
				wake_up_all(&mhi_cntrl->state_event);
			} else {
				mhi_cntrl->status_cb(mhi_cntrl, MHI_CB_FATAL_ERROR);
				mhi_uevent_notify(mhi_cntrl, MHI_EE_RDDM);
				wake_up_all(&mhi_cntrl->state_event);
				mhi_pm_sys_err_handler(mhi_cntrl);
			}
		} else {
			wake_up_all(&mhi_cntrl->state_event);
		}
		return -EIO;
	}

	if ((status & MHISTATUS_SYSERR_MASK) || hw_state == MHI_STATE_SYS_ERR) {
		dev_err(dev, "fast resume detected SYSERR (ee=%u status=%#x)\n",
			hw_ee, status);
		write_lock_irq(&mhi_cntrl->pm_lock);
		psyche_mhi_fast_reset_locked(mhi_cntrl);
		cur_state = mhi_tryset_pm_state(mhi_cntrl, MHI_PM_SYS_ERR_DETECT);
		write_unlock_irq(&mhi_cntrl->pm_lock);
		wake_up_all(&mhi_cntrl->state_event);
		if (cur_state == MHI_PM_SYS_ERR_DETECT)
			mhi_pm_sys_err_handler(mhi_cntrl);
		return -EIO;
	}

	if (hw_ee != MHI_EE_AMSS ||
	    (hw_state != MHI_STATE_M0 && hw_state != MHI_STATE_M1 &&
	     hw_state != MHI_STATE_M2 && hw_state != MHI_STATE_M3)) {
		dev_err(dev, "fast resume invalid EE=%u state=%s status=%#x\n",
			hw_ee, mhi_state_str(hw_state), status);
		psyche_mhi_fast_reset(mhi_cntrl);
		return -EIO;
	}

	/* Notify clients about exiting LPM */
	list_for_each_entry_safe(itr, tmp, &mhi_cntrl->lpm_chans, node) {
		mutex_lock(&itr->mutex);
		if (itr->mhi_dev)
			mhi_notify(itr->mhi_dev, MHI_CB_LPM_EXIT);
		mutex_unlock(&itr->mutex);
	}

	write_lock_irq(&mhi_cntrl->pm_lock);
	if (MHI_PM_IN_ERROR_STATE(mhi_cntrl->pm_state) ||
	    mhi_cntrl->pm_state != MHI_PM_M3) {
		psyche_mhi_fast_reset_locked(mhi_cntrl);
		write_unlock_irq(&mhi_cntrl->pm_lock);
		return -EIO;
	}

#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	if (!psyche_mhi_rc_resume_ready(mhi_cntrl)) {
		write_unlock_irq(&mhi_cntrl->pm_lock);
		psyche_m0_blocked(dev, "fast resume RC/link unavailable before restore");
		return -EHOSTDOWN;
	}
#endif

	cur_state = mhi_tryset_pm_state(mhi_cntrl, MHI_PM_M3_EXIT);
	if (cur_state != MHI_PM_M3_EXIT) {
		psyche_mhi_fast_reset_locked(mhi_cntrl);
		write_unlock_irq(&mhi_cntrl->pm_lock);
		return -EIO;
	}

	if (hw_state == MHI_STATE_M3) {
		need_hw_m0 = true;
#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
		psyche_efs_start(mhi_cntrl, false);
#endif
		mhi_set_mhi_state(mhi_cntrl, MHI_STATE_M0);
		psyche_mhi_fast_reset_locked(mhi_cntrl);
	} else {
		if (mhi_tryset_pm_state(mhi_cntrl, MHI_PM_M0) != MHI_PM_M0) {
			psyche_mhi_fast_reset_locked(mhi_cntrl);
			write_unlock_irq(&mhi_cntrl->pm_lock);
			return -EIO;
		}
		if (hw_state == MHI_STATE_M2) {
			if (mhi_tryset_pm_state(mhi_cntrl, MHI_PM_M2) != MHI_PM_M2) {
				psyche_mhi_fast_reset_locked(mhi_cntrl);
				write_unlock_irq(&mhi_cntrl->pm_lock);
				return -EIO;
			}
			mhi_cntrl->dev_state = MHI_STATE_M2;
		} else {
			mhi_cntrl->dev_state = MHI_STATE_M0;
			if (hw_state == MHI_STATE_M0 && saved_dev != MHI_STATE_M0)
				need_m0_reconcile = true;
		}
		/*
		 * Snapshot ER0 state while prepared still blocks concurrent
		 * mhi_ctrl_ev_task() and keep fast state armed across the
		 * synchronous M0/M1 reconciliation below.
		 */
		ctrl_pending = psyche_mhi_ctrl_pending(mhi_cntrl);
	}

	write_unlock_irq(&mhi_cntrl->pm_lock);

	if (need_hw_m0) {
		psyche_mhi_er_poll_resume(mhi_cntrl);
		ret = wait_event_timeout(mhi_cntrl->state_event,
					 mhi_cntrl->dev_state == MHI_STATE_M0 ||
					 mhi_cntrl->dev_state == MHI_STATE_M2 ||
					 MHI_PM_IN_ERROR_STATE(mhi_cntrl->pm_state),
					 msecs_to_jiffies(mhi_cntrl->timeout_ms));
		if (!ret || MHI_PM_IN_ERROR_STATE(mhi_cntrl->pm_state)) {
			dev_err(dev,
				"fast resume HW M0 failed, MHI state: %s, PM state: %s\n",
				mhi_state_str(mhi_cntrl->dev_state),
				to_mhi_pm_state_str(mhi_cntrl->pm_state));
			return -EIO;
		}
	} else {
#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
		psyche_efs_start(mhi_cntrl, !need_m0_reconcile);
#endif
		if (need_m0_reconcile) {
			ret = mhi_pm_m0_transition(mhi_cntrl);
			if (ret) {
				psyche_mhi_fast_reset(mhi_cntrl);
				return ret;
			}
		} else if (hw_state == MHI_STATE_M1 && !ctrl_pending) {
			mhi_pm_m1_transition(mhi_cntrl);
		}

		write_lock_irq(&mhi_cntrl->pm_lock);
		psyche_mhi_fast_reset_locked(mhi_cntrl);
		write_unlock_irq(&mhi_cntrl->pm_lock);

		psyche_mhi_fast_sync_wake(mhi_cntrl);

		psyche_mhi_er_poll_resume(mhi_cntrl);
		psyche_mhi_replay_events(mhi_cntrl);
		wake_up_all(&mhi_cntrl->state_event);
	}

	dev_dbg(dev, "Fast resumed (saved=%s/%s hw=%s)\n",
		to_mhi_pm_state_str(saved_pm), mhi_state_str(saved_dev),
		mhi_state_str(hw_state));
	return 0;
}
EXPORT_SYMBOL_GPL(psyche_mhi_fast_resume);

bool psyche_mhi_is_operational(struct mhi_controller *mhi_cntrl)
{
	bool ok;

	if (!mhi_cntrl)
		return false;

	read_lock_bh(&mhi_cntrl->pm_lock);
	ok = (mhi_cntrl->pm_state == MHI_PM_M0 ||
	      mhi_cntrl->pm_state == MHI_PM_M2) &&
	     (mhi_cntrl->dev_state == MHI_STATE_M0 ||
	      mhi_cntrl->dev_state == MHI_STATE_M2) &&
	     mhi_cntrl->ee == MHI_EE_AMSS &&
	     !psyche_mhi_fast_is_prepared(mhi_cntrl) &&
	     !psyche_runtime_fatal_active(mhi_cntrl);
	read_unlock_bh(&mhi_cntrl->pm_lock);

	return ok;
}
EXPORT_SYMBOL_GPL(psyche_mhi_is_operational);

int __mhi_device_get_sync(struct mhi_controller *mhi_cntrl)
{
	int ret;

	/* Wake up the device */
	read_lock_bh(&mhi_cntrl->pm_lock);
	if (MHI_PM_IN_ERROR_STATE(mhi_cntrl->pm_state)) {
		read_unlock_bh(&mhi_cntrl->pm_lock);
		return -EIO;
	}
	mhi_cntrl->wake_get(mhi_cntrl, true);
	if (MHI_PM_IN_SUSPEND_STATE(mhi_cntrl->pm_state)) {
		if (unlikely(psyche_mhi_fast_try_wake(mhi_cntrl, false))) {
			psyche_mhi_hard_wake(mhi_cntrl);
		} else {
			mhi_trigger_resume(mhi_cntrl);
		}
	}
	read_unlock_bh(&mhi_cntrl->pm_lock);

	ret = wait_event_timeout(mhi_cntrl->state_event,
				 mhi_cntrl->pm_state == MHI_PM_M0 ||
				 MHI_PM_IN_ERROR_STATE(mhi_cntrl->pm_state),
				 msecs_to_jiffies(mhi_cntrl->timeout_ms));

	if (!ret || MHI_PM_IN_ERROR_STATE(mhi_cntrl->pm_state)) {
		read_lock_bh(&mhi_cntrl->pm_lock);
		mhi_cntrl->wake_put(mhi_cntrl, false);
		read_unlock_bh(&mhi_cntrl->pm_lock);
		return -EIO;
	}

	return 0;
}

/* Assert device wake db */
static void mhi_assert_dev_wake(struct mhi_controller *mhi_cntrl, bool force)
{
	unsigned long flags;

	/*
	 * If force flag is set, then increment the wake count value and
	 * ring wake db
	 */
	if (unlikely(force)) {
		spin_lock_irqsave(&mhi_cntrl->wlock, flags);
		atomic_inc(&mhi_cntrl->dev_wake);
		if (MHI_WAKE_DB_FORCE_SET_VALID(mhi_cntrl->pm_state) &&
		    !mhi_cntrl->wake_set) {
			mhi_write_db(mhi_cntrl, mhi_cntrl->wake_db, 1);
			mhi_cntrl->wake_set = true;
		}
		spin_unlock_irqrestore(&mhi_cntrl->wlock, flags);
	} else {
		/*
		 * If resources are already requested, then just increment
		 * the wake count value and return
		 */
		if (likely(atomic_add_unless(&mhi_cntrl->dev_wake, 1, 0)))
			return;

		spin_lock_irqsave(&mhi_cntrl->wlock, flags);
		if ((atomic_inc_return(&mhi_cntrl->dev_wake) == 1) &&
		    MHI_WAKE_DB_SET_VALID(mhi_cntrl->pm_state) &&
		    !mhi_cntrl->wake_set) {
			mhi_write_db(mhi_cntrl, mhi_cntrl->wake_db, 1);
			mhi_cntrl->wake_set = true;
		}
		spin_unlock_irqrestore(&mhi_cntrl->wlock, flags);
	}
}

/* De-assert device wake db */
static void mhi_deassert_dev_wake(struct mhi_controller *mhi_cntrl,
				  bool override)
{
	unsigned long flags;

	/*
	 * Only continue if there is a single resource, else just decrement
	 * and return
	 */
	if (likely(atomic_add_unless(&mhi_cntrl->dev_wake, -1, 1)))
		return;

	spin_lock_irqsave(&mhi_cntrl->wlock, flags);
	if ((atomic_dec_return(&mhi_cntrl->dev_wake) == 0) &&
	    MHI_WAKE_DB_CLEAR_VALID(mhi_cntrl->pm_state) && !override &&
	    mhi_cntrl->wake_set) {
		mhi_write_db(mhi_cntrl, mhi_cntrl->wake_db, 0);
		mhi_cntrl->wake_set = false;
	}
	spin_unlock_irqrestore(&mhi_cntrl->wlock, flags);
}

int mhi_async_power_up(struct mhi_controller *mhi_cntrl)
{
	struct mhi_event *mhi_event = mhi_cntrl->mhi_event;
	enum mhi_state state;
	enum mhi_ee_type current_ee;
	enum dev_st_transition next_state;
	struct device *dev = &mhi_cntrl->mhi_dev->dev;
	u32 interval_us = 25000; /* poll register field every 25 milliseconds */
	int ret, i;

	dev_info(dev, "Requested to power ON\n");

	/* Supply default wake routines if not provided by controller driver */
	if (!mhi_cntrl->wake_get || !mhi_cntrl->wake_put ||
	    !mhi_cntrl->wake_toggle) {
		mhi_cntrl->wake_get = mhi_assert_dev_wake;
		mhi_cntrl->wake_put = mhi_deassert_dev_wake;
		mhi_cntrl->wake_toggle = (mhi_cntrl->db_access & MHI_PM_M2) ?
			mhi_toggle_dev_wake_nop : mhi_toggle_dev_wake;
	}

	mutex_lock(&mhi_cntrl->pm_mutex);
	if (psyche_runtime_fatal_active(mhi_cntrl)) {
		mutex_unlock(&mhi_cntrl->pm_mutex);
		return -ENOLINK;
	}
	mhi_cntrl->pm_state = MHI_PM_DISABLE;

	/* Setup BHI INTVEC */
	write_lock_irq(&mhi_cntrl->pm_lock);
	mhi_write_reg(mhi_cntrl, mhi_cntrl->bhi, BHI_INTVEC, 0);
	mhi_cntrl->pm_state = MHI_PM_POR;
	mhi_cntrl->ee = MHI_EE_MAX;
	current_ee = mhi_get_exec_env(mhi_cntrl);
	write_unlock_irq(&mhi_cntrl->pm_lock);

	/* Confirm that the device is in valid exec env */
	if (!MHI_POWER_UP_CAPABLE(current_ee)) {
		dev_err(dev, "%s is not a valid EE for power on\n",
			TO_MHI_EXEC_STR(current_ee));
		ret = -EIO;
		goto error_exit;
	}

	state = mhi_get_mhi_state(mhi_cntrl);
	dev_dbg(dev, "Attempting power on with EE: %s, state: %s\n",
		TO_MHI_EXEC_STR(current_ee), mhi_state_str(state));

	if (state == MHI_STATE_SYS_ERR) {
		mhi_set_mhi_state(mhi_cntrl, MHI_STATE_RESET);
		ret = mhi_poll_reg_field(mhi_cntrl, mhi_cntrl->regs, MHICTRL,
				 MHICTRL_RESET_MASK, 0, interval_us,
				 mhi_cntrl->timeout_ms);
		if (ret) {
			dev_info(dev, "Failed to reset MHI due to syserr state\n");
			goto error_exit;
		}

		/*
		 * device cleares INTVEC as part of RESET processing,
		 * re-program it
		 */
		mhi_write_reg(mhi_cntrl, mhi_cntrl->bhi, BHI_INTVEC, 0);
	}

	/* IRQs have been requested during probe, so we just need to enable them. */
	enable_irq(mhi_cntrl->irq[0]);

	for (i = 0; i < mhi_cntrl->total_ev_rings; i++, mhi_event++) {
		if (mhi_event->offload_ev)
			continue;

		enable_irq(mhi_cntrl->irq[mhi_event->irq]);
	}

	/* Transition to next state */
	next_state = MHI_IN_PBL(current_ee) ?
		DEV_ST_TRANSITION_PBL : DEV_ST_TRANSITION_READY;

	mhi_queue_state_transition(mhi_cntrl, next_state);

	mutex_unlock(&mhi_cntrl->pm_mutex);

	dev_info(dev, "Power on setup success\n");

	return 0;

error_exit:
	mhi_cntrl->pm_state = MHI_PM_DISABLE;
	mutex_unlock(&mhi_cntrl->pm_mutex);

	return ret;
}
EXPORT_SYMBOL_GPL(mhi_async_power_up);

static void __mhi_power_down(struct mhi_controller *mhi_cntrl, bool graceful,
			     bool destroy_device)
{
	enum mhi_pm_state cur_state, transition_state;
	struct device *dev = &mhi_cntrl->mhi_dev->dev;
	int ret;

	mutex_lock(&mhi_cntrl->pm_mutex);
#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	/*
	 * On forced unbind, isolate the disconnected modem before dropping
	 * the TX block or waking clients that may unmap their buffers.
	 */
	if (!graceful && psyche_is_modem(mhi_cntrl) &&
	    pci_dev_is_disconnected(to_pci_dev(mhi_cntrl->cntrl_dev))) {
		psyche_mission_bar(mhi_cntrl, true);
		psyche_mission_quiesce(mhi_cntrl->cntrl_dev);
	}
#endif
	write_lock_irq(&mhi_cntrl->pm_lock);
	psyche_mhi_fast_reset_locked(mhi_cntrl);
	cur_state = mhi_cntrl->pm_state;
	if (cur_state == MHI_PM_DISABLE) {
		write_unlock_irq(&mhi_cntrl->pm_lock);
		mutex_unlock(&mhi_cntrl->pm_mutex);
		return; /* Already powered down */
	}

	/* If it's not a graceful shutdown, force MHI to linkdown state */
	transition_state = (graceful) ? MHI_PM_SHUTDOWN_PROCESS :
			   MHI_PM_LD_ERR_FATAL_DETECT;

	cur_state = mhi_tryset_pm_state(mhi_cntrl, transition_state);
	if (cur_state != transition_state) {
		dev_err(dev, "Failed to move to state: %s from: %s\n",
			to_mhi_pm_state_str(transition_state),
			to_mhi_pm_state_str(mhi_cntrl->pm_state));
		/* Force link down or error fatal detected state */
		mhi_cntrl->pm_state = MHI_PM_LD_ERR_FATAL_DETECT;
	}

	/* mark device inactive to avoid any further host processing */
	mhi_cntrl->ee = MHI_EE_DISABLE_TRANSITION;
	mhi_cntrl->dev_state = MHI_STATE_RESET;

	wake_up_all(&mhi_cntrl->state_event);

	write_unlock_irq(&mhi_cntrl->pm_lock);
	mutex_unlock(&mhi_cntrl->pm_mutex);

	mhi_uevent_notify(mhi_cntrl, mhi_cntrl->ee);

	ret = mhi_queue_state_transition(mhi_cntrl, destroy_device ?
					 DEV_ST_TRANSITION_DISABLE_DESTROY_DEVICE :
					 DEV_ST_TRANSITION_DISABLE);

	/* Wait for shutdown to complete even if allocating the work item failed. */
	psyche_mhi_er_poll_stop(mhi_cntrl);
	flush_work(&mhi_cntrl->st_worker);
	if (ret && psyche_is_modem(mhi_cntrl))
		mhi_pm_disable_transition(mhi_cntrl, destroy_device);

	disable_irq(mhi_cntrl->irq[0]);
}

void mhi_power_down(struct mhi_controller *mhi_cntrl, bool graceful)
{
	__mhi_power_down(mhi_cntrl, graceful, true);
}
EXPORT_SYMBOL_GPL(mhi_power_down);

void mhi_power_down_keep_dev(struct mhi_controller *mhi_cntrl,
			       bool graceful)
{
	__mhi_power_down(mhi_cntrl, graceful, false);
}
EXPORT_SYMBOL_GPL(mhi_power_down_keep_dev);

/* One locked snapshot for both the wait predicate and its final result. */
static int mhi_power_up_status(struct mhi_controller *c)
{
	guard(read_lock_irqsave)(&c->pm_lock);
	if (MHI_PM_IN_FATAL_STATE(c->pm_state) || MHI_PM_IN_ERROR_STATE(c->pm_state))
		return -EIO;
	if (!MHI_IN_MISSION_MODE(c->ee) || READ_ONCE(psyche_posting) == c)
		return -EAGAIN;
	return 0;
}

int mhi_sync_power_up(struct mhi_controller *mhi_cntrl)
{
	int ret = mhi_async_power_up(mhi_cntrl);
	u32 timeout_ms;

	if (ret)
		return ret;

	/* Some devices need more time to set ready during power up */
	timeout_ms = mhi_cntrl->ready_timeout_ms ?
		mhi_cntrl->ready_timeout_ms : mhi_cntrl->timeout_ms;
	wait_event_timeout(mhi_cntrl->state_event,
			   mhi_power_up_status(mhi_cntrl) != -EAGAIN,
			   msecs_to_jiffies(timeout_ms));

	ret = mhi_power_up_status(mhi_cntrl);
	if (ret == -EAGAIN)
		ret = -ETIMEDOUT;
	if (ret)
		mhi_power_down(mhi_cntrl, false);

	return ret;
}
EXPORT_SYMBOL(mhi_sync_power_up);

int mhi_force_rddm_mode(struct mhi_controller *mhi_cntrl)
{
	struct device *dev = &mhi_cntrl->mhi_dev->dev;
	int ret;

	/* Check if device is already in RDDM */
	if (mhi_cntrl->ee == MHI_EE_RDDM)
		return 0;

	dev_dbg(dev, "Triggering SYS_ERR to force RDDM state\n");
	mhi_set_mhi_state(mhi_cntrl, MHI_STATE_SYS_ERR);

	/* Wait for RDDM event */
	ret = wait_event_timeout(mhi_cntrl->state_event,
				 mhi_cntrl->ee == MHI_EE_RDDM,
				 msecs_to_jiffies(mhi_cntrl->timeout_ms));
	ret = ret ? 0 : -EIO;

	return ret;
}
EXPORT_SYMBOL_GPL(mhi_force_rddm_mode);

int mhi_device_get_sync(struct mhi_device *mhi_dev)
{
	struct mhi_controller *mhi_cntrl = mhi_dev->mhi_cntrl;
	int ret;

	ret = __mhi_device_get_sync(mhi_cntrl);
	if (!ret)
		mhi_dev->dev_wake++;

	return ret;
}
EXPORT_SYMBOL_GPL(mhi_device_get_sync);

void mhi_device_put(struct mhi_device *mhi_dev)
{
	struct mhi_controller *mhi_cntrl = mhi_dev->mhi_cntrl;

	mhi_dev->dev_wake--;
	read_lock_bh(&mhi_cntrl->pm_lock);
	if (MHI_PM_IN_SUSPEND_STATE(mhi_cntrl->pm_state)) {
		if (unlikely(psyche_mhi_fast_try_wake(mhi_cntrl, false))) {
			psyche_mhi_hard_wake(mhi_cntrl);
		} else {
			mhi_trigger_resume(mhi_cntrl);
		}
	}

	mhi_cntrl->wake_put(mhi_cntrl, false);
	read_unlock_bh(&mhi_cntrl->pm_lock);
}
EXPORT_SYMBOL_GPL(mhi_device_put);

void mhi_uevent_notify(struct mhi_controller *mhi_cntrl, enum mhi_ee_type ee)
{
	struct device *dev = &mhi_cntrl->mhi_dev->dev;
	char *buf[2];
	int ret;

#ifndef __GENKSYMS__
	if (pm_suspend_target_state != PM_SUSPEND_ON)
		return;
#endif

	buf[0] = kasprintf(GFP_KERNEL, "EXEC_ENV=%s", TO_MHI_EXEC_STR(ee));
	buf[1] = NULL;

	if (!buf[0])
		return;

	ret = kobject_uevent_env(&dev->kobj, KOBJ_CHANGE, buf);
	if (ret)
		dev_err(dev, "Failed to send %s uevent\n", TO_MHI_EXEC_STR(ee));

	kfree(buf[0]);
}
