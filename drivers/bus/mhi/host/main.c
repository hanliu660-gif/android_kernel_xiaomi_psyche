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
#include <linux/notifier.h>
#include <linux/skbuff.h>
#ifndef __GENKSYMS__
#include <linux/of.h>
#include <linux/pci.h>
#include <linux/suspend.h>
#endif
#include <linux/slab.h>
#include "../../../soc/qcom/psyche-pcie.h"
#include "internal.h"
#include "trace.h"

#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
/* Drain in-flight SDX55M accesses, including callers outside the PM worker. */
static DEFINE_RAW_SPINLOCK(psyche_bar_lock);
static struct mhi_controller *psyche_bar_owner;
static bool psyche_bar_blocked;

static void psyche_mission_track(struct mhi_controller *c)
{
	guard(raw_spinlock_irqsave)(&psyche_bar_lock);
	WRITE_ONCE(psyche_bar_owner, c);
	if (!c)
		psyche_bar_blocked = false;
}

static void psyche_set_bar_blocked(struct mhi_controller *c, bool block)
{
	guard(raw_spinlock_irqsave)(&psyche_bar_lock);
	if (psyche_bar_owner == c &&
	    (block || !MHI_PM_IN_FATAL_STATE(READ_ONCE(c->pm_state))))
		WRITE_ONCE(psyche_bar_blocked, block);
}

void psyche_mission_bar(struct mhi_controller *c, bool block)
{
	lockdep_assert_held(&c->pm_mutex);
	psyche_set_bar_blocked(c, block);
}
#endif

int __must_check mhi_read_reg(struct mhi_controller *mhi_cntrl,
			      void __iomem *base, u32 offset, u32 *out)
{
#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	if (unlikely(READ_ONCE(psyche_bar_owner) == mhi_cntrl)) {
		guard(raw_spinlock_irqsave)(&psyche_bar_lock);
		if (psyche_bar_blocked)
			return -ENOLINK;
		return mhi_cntrl->read_reg(mhi_cntrl, base + offset, out);
	}
#endif
	return mhi_cntrl->read_reg(mhi_cntrl, base + offset, out);
}

int __must_check mhi_read_reg_field(struct mhi_controller *mhi_cntrl,
				    void __iomem *base, u32 offset,
				    u32 mask, u32 *out)
{
	u32 tmp;
	int ret;

	ret = mhi_read_reg(mhi_cntrl, base, offset, &tmp);
	if (ret)
		return ret;

	*out = (tmp & mask) >> __ffs(mask);

	return 0;
}

int __must_check mhi_poll_reg_field(struct mhi_controller *mhi_cntrl,
				    void __iomem *base, u32 offset,
				    u32 mask, u32 val, u32 delayus,
				    u32 timeout_ms)
{
	int ret;
	u32 out, retry = (timeout_ms * 1000) / delayus;

	while (retry--) {
		ret = mhi_read_reg_field(mhi_cntrl, base, offset, mask, &out);
		if (ret)
			return ret;

		if (out == val)
			return 0;

		fsleep(delayus);
	}

	return -ETIMEDOUT;
}

void mhi_write_reg(struct mhi_controller *mhi_cntrl, void __iomem *base,
		   u32 offset, u32 val)
{
#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	if (unlikely(READ_ONCE(psyche_bar_owner) == mhi_cntrl)) {
		guard(raw_spinlock_irqsave)(&psyche_bar_lock);
		if (!psyche_bar_blocked)
			mhi_cntrl->write_reg(mhi_cntrl, base + offset, val);
		return;
	}
#endif
	mhi_cntrl->write_reg(mhi_cntrl, base + offset, val);
}

int __must_check mhi_write_reg_field(struct mhi_controller *mhi_cntrl,
				     void __iomem *base, u32 offset, u32 mask,
				     u32 val)
{
	int ret;
	u32 tmp;

	ret = mhi_read_reg(mhi_cntrl, base, offset, &tmp);
	if (ret)
		return ret;

	tmp &= ~mask;
	tmp |= (val << __ffs(mask));
	mhi_write_reg(mhi_cntrl, base, offset, tmp);

	return 0;
}

void mhi_write_db(struct mhi_controller *mhi_cntrl, void __iomem *db_addr,
		  dma_addr_t db_val)
{
	mhi_write_reg(mhi_cntrl, db_addr, 4, upper_32_bits(db_val));
	mhi_write_reg(mhi_cntrl, db_addr, 0, lower_32_bits(db_val));
}

void mhi_db_brstmode(struct mhi_controller *mhi_cntrl,
		     struct db_cfg *db_cfg,
		     void __iomem *db_addr,
		     dma_addr_t db_val)
{
	if (db_cfg->db_mode) {
		db_cfg->db_val = db_val;
		mhi_write_db(mhi_cntrl, db_addr, db_val);
		db_cfg->db_mode = 0;
	}
}

void mhi_db_brstmode_disable(struct mhi_controller *mhi_cntrl,
			     struct db_cfg *db_cfg,
			     void __iomem *db_addr,
			     dma_addr_t db_val)
{
	db_cfg->db_val = db_val;
	mhi_write_db(mhi_cntrl, db_addr, db_val);
}

void mhi_ring_er_db(struct mhi_event *mhi_event)
{
	struct mhi_ring *ring = &mhi_event->ring;

	mhi_event->db_cfg.process_db(mhi_event->mhi_cntrl, &mhi_event->db_cfg,
				     ring->db_addr, le64_to_cpu(*ring->ctxt_wp));
}

void mhi_ring_cmd_db(struct mhi_controller *mhi_cntrl, struct mhi_cmd *mhi_cmd)
{
	dma_addr_t db;
	struct mhi_ring *ring = &mhi_cmd->ring;

	db = ring->iommu_base + (ring->wp - ring->base);
	*ring->ctxt_wp = cpu_to_le64(db);
	mhi_write_db(mhi_cntrl, ring->db_addr, db);
}

static void psyche_mhi_er_poll_kick(struct mhi_controller *mhi_cntrl);

static DEFINE_SPINLOCK(psyche_sfr_lock);
static struct mhi_controller *psyche_sfr_owner;
static char *psyche_sfr_buf;
static dma_addr_t psyche_sfr_dma;
static bool psyche_sfr_logged;
static bool psyche_sfr_ready;
#define PSYCHE_MHI_SFR_LEN 4096
#define PSYCHE_MHI_CMD_SFR_CFG 0x49

static bool psyche_sfr_copy(struct mhi_controller *c, char *dst, size_t len,
			    u8 hdr[4], bool *first_log)
{
	size_t copy_len;

	if (len)
		dst[0] = '\0';
	if (hdr)
		memset(hdr, 0, 4);
	if (first_log)
		*first_log = false;

	guard(spinlock_irqsave)(&psyche_sfr_lock);
	if (!psyche_sfr_ready || psyche_sfr_owner != c || !psyche_sfr_buf ||
	    !READ_ONCE(psyche_sfr_buf[0]))
		return false;

	/* Order payload reads after observing the non-zero first SFR byte. */
	dma_rmb();
	if (hdr)
		memcpy(hdr, psyche_sfr_buf, 4);
	if (len > 1) {
		copy_len = min_t(size_t, len - 1, PSYCHE_MHI_SFR_LEN - 1);
		memcpy(dst, psyche_sfr_buf, copy_len);
		dst[copy_len] = '\0';
	}
	if (first_log && !psyche_sfr_logged) {
		psyche_sfr_logged = true;
		*first_log = true;
	}
	return true;
}

#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
struct psyche_db {
	struct work_struct work;
	void __iomem *addr;
	dma_addr_t val;
	u32 gen;
	u32 pending_gen;
	bool pending;
	bool deferred_loss;
};

/* One PCIe2 endpoint. Registration owns the queue until its last flush. */
static DEFINE_MUTEX(efs_owner_lock);
static DEFINE_SPINLOCK(efs_lock);
static struct psyche_db efs_db[2];
static struct workqueue_struct *efs_wq;
static struct mhi_controller *efs_owner;
static bool efs_stopped;
static atomic_t psyche_fatal_logged = ATOMIC_INIT(0);

static noinline bool psyche_runtime_fatal(struct mhi_controller *c, int hw_ee);
static void psyche_runtime_fatal_fn(struct work_struct *work);
static DECLARE_WORK(psyche_runtime_fatal_work, psyche_runtime_fatal_fn);

static void psyche_efs_write_locked(struct mhi_controller *c,
				    struct psyche_db *db)
{
	lockdep_assert_held(&efs_lock);
	mhi_write_db(c, db->addr, db->val);
	db->pending = false;
}

static void psyche_db_worker(struct work_struct *work)
{
	struct psyche_db *db = container_of(work, struct psyche_db, work);
	struct mhi_controller *c = READ_ONCE(efs_owner);
	bool link_down = false;
	struct mhi_chan *ch;
	u32 before = U32_MAX, after = U32_MAX, wait = 0, gen;
	bool need_l0, pending;
	int ret = 0;

	if (!c)
		return;

	ch = &c->mhi_chan[10 + (db - efs_db)];
	scoped_guard(spinlock_irqsave, &efs_lock) {
		pending = db->pending && !efs_stopped;
		gen = db->pending_gen;
	}
	if (!pending)
		return;

	need_l0 = psyche_l0_db_mode() == 1;
	if (need_l0) {
		ret = psyche_pcie2_l0_acquire(&before, &after, &wait);
		if (ret == -ENOLINK) {
			usleep_range(10000, 12000);
			if (!psyche_pcie2_link_ready()) {
				dev_err_ratelimited(c->cntrl_dev,
						    "chan=%u L0 link lost ltssm=%#x->%#x wait_us=%u\n",
						    ch->chan, before, after, wait);
				psyche_runtime_fatal(c, -ENOLINK);
				return;
			}
			dev_warn_ratelimited(c->cntrl_dev,
					     "chan=%u transient L0 -ENOLINK ltssm=%#x->%#x wait_us=%u\n",
					     ch->chan, before, after, wait);
			msleep(20);
		} else if (ret) {
			dev_err_ratelimited(c->cntrl_dev,
					    "chan=%u L0 error=%d ltssm=%#x->%#x wait_us=%u\n",
					    ch->chan, ret, before, after, wait);
			msleep(20);
		}
	}

	read_lock_bh(&c->pm_lock);
	read_lock_irq(&ch->lock);
	scoped_guard(spinlock, &efs_lock) {
		if (db->pending && !efs_stopped &&
		    MHI_DB_ACCESS_VALID(c) && !READ_ONCE(psyche_bar_blocked)) {
			if (ch->ch_state != MHI_CH_STATE_ENABLED ||
			    db->pending_gen != db->gen) {
				db->pending = false;
			} else if (gen != db->gen) {
				/* Channel was reprepared; handle the new gen cleanly. */
				queue_work(efs_wq, work);
			} else if (!ret) {
				if (!need_l0) {
					before = psyche_pcie2_ltssm();
					after = before;
				}
				if (need_l0 ? !psyche_pcie2_link_ready() :
					      before == U32_MAX) {
					db->pending = false;
					link_down = true;
				} else {
					psyche_efs_write_locked(c, db);
				}
			} else {
				queue_work(efs_wq, work);
			}
		}
	}
	read_unlock_irq(&ch->lock);
	read_unlock_bh(&c->pm_lock);

	if (need_l0 && !ret)
		psyche_pcie2_l0_release();
	if (link_down)
		psyche_runtime_fatal(c, -ENOLINK);
}

static void psyche_efs_submit(struct mhi_controller *c, struct mhi_chan *ch,
			      bool posting)
{
	struct psyche_db *db = &efs_db[ch->chan - 10];
	struct mhi_ring *ring = &ch->tre_ring;
	u32 state;

	/*
	 * Caller holds pm_lock (read) and ch->lock (read or write).
	 * Serialize WP publication, mode changes and the final pair of writes.
	 */
	guard(spinlock_irqsave)(&efs_lock);
	if (ch->ch_state != MHI_CH_STATE_ENABLED || !ring->base || !ring->ctxt_wp)
		return;

	db->addr = ring->db_addr;
	db->val = ring->iommu_base + (ring->wp - ring->base);
	/* Ensure TRE writes are visible before publishing the context WP. */
	dma_wmb();
	*ring->ctxt_wp = cpu_to_le64(db->val);
	/* Ensure ctxt_wp is visible before ringing or deferring the doorbell. */
	dma_wmb();
	ch->db_cfg.db_val = db->val;
	db->pending_gen = db->gen;
	db->pending = true;
	if (efs_stopped || READ_ONCE(psyche_bar_blocked))
		return;
	if (psyche_l0_db_mode() == 1) {
		queue_work(efs_wq, &db->work);
		return;
	}

	state = psyche_pcie2_ltssm();
	if (state == U32_MAX) {
		db->pending = false;
		if ((c->pm_state == MHI_PM_M0 || c->pm_state == MHI_PM_M2) &&
		    c->ee == MHI_EE_AMSS) {
			if (posting)
				db->deferred_loss = true;
			queue_work(system_unbound_wq, &psyche_runtime_fatal_work);
		}
		return;
	}
	psyche_efs_write_locked(c, db);
}

int psyche_efs_init(struct mhi_controller *c)
{
	int i;

	if (!c->name || strcmp(c->name, "qcom-sdx55m") ||
	    !of_machine_is_compatible("xiaomi,psyche"))
		return 0;

	guard(mutex)(&efs_owner_lock);
	if (efs_owner)
		return -EBUSY;

	efs_wq = alloc_ordered_workqueue("psyche_mhi_db", WQ_HIGHPRI | WQ_MEM_RECLAIM);
	if (!efs_wq)
		return -ENOMEM;

	efs_stopped = false;
	for (i = 0; i < ARRAY_SIZE(efs_db); i++) {
		INIT_WORK(&efs_db[i].work, psyche_db_worker);
		efs_db[i].pending = false;
		efs_db[i].gen = 0;
		efs_db[i].pending_gen = 0;
		efs_db[i].deferred_loss = false;
	}
	atomic_set(&psyche_fatal_logged, 0);
	psyche_mission_track(c);
	WRITE_ONCE(efs_owner, c);
	return 0;
}

void psyche_efs_reset(struct mhi_controller *c, unsigned int chan)
{
	struct mhi_chan *ch;
	unsigned long flags;

	if (c != READ_ONCE(efs_owner) || (chan != 10 && chan != 11))
		return;

	ch = &c->mhi_chan[chan];
	write_lock_irqsave(&ch->lock, flags);
	scoped_guard(spinlock, &efs_lock) {
		efs_db[chan - 10].gen++;
		efs_db[chan - 10].pending = false;
	}
	write_unlock_irqrestore(&ch->lock, flags);
}

void psyche_efs_stop(struct mhi_controller *c, bool disable)
{
	int i;

	if (c != READ_ONCE(efs_owner))
		return;

	scoped_guard(spinlock_irqsave, &efs_lock) {
		efs_stopped = true;
		if (disable) {
			efs_db[0].pending = false;
			efs_db[1].pending = false;
		}
	}
	for (i = 0; i < ARRAY_SIZE(efs_db); i++) {
		if (disable)
			cancel_work_sync(&efs_db[i].work);
		else
			flush_work(&efs_db[i].work);
	}
}

static void psyche_efs_replay_chan(struct mhi_controller *c, unsigned int idx,
				   bool *link_down)
{
	struct psyche_db *db = &efs_db[idx];
	struct mhi_chan *ch = &c->mhi_chan[10 + idx];
	u32 state;

	read_lock_irq(&ch->lock);
	spin_lock(&efs_lock);
	if (!db->pending || efs_stopped || READ_ONCE(psyche_bar_blocked))
		goto out;
	if (ch->ch_state != MHI_CH_STATE_ENABLED || db->pending_gen != db->gen) {
		db->pending = false;
		goto out;
	}
	if (psyche_l0_db_mode() == 1) {
		queue_work(efs_wq, &db->work);
		goto out;
	}

	state = psyche_pcie2_ltssm();
	if (state == U32_MAX) {
		db->pending = false;
		*link_down = true;
	} else {
		psyche_efs_write_locked(c, db);
	}
out:
	spin_unlock(&efs_lock);
	read_unlock_irq(&ch->lock);
}

void psyche_efs_start(struct mhi_controller *c, bool replay)
{
	bool link_down = false;
	int i;

	if (c != READ_ONCE(efs_owner))
		return;

	if (!replay) {
		/* M3_EXIT and POR publish current ring positions on entry to M0. */
		guard(spinlock_irqsave)(&efs_lock);
		if (!MHI_PM_IN_ERROR_STATE(c->pm_state) &&
		    !READ_ONCE(psyche_bar_blocked))
			efs_stopped = false;
		return;
	}

	read_lock_bh(&c->pm_lock);
	if (MHI_PM_IN_ERROR_STATE(c->pm_state) ||
	    READ_ONCE(psyche_bar_blocked)) {
		read_unlock_bh(&c->pm_lock);
		return;
	}

	scoped_guard(spinlock_irqsave, &efs_lock)
		efs_stopped = false;

	if (MHI_DB_ACCESS_VALID(c)) {
		for (i = 0; i < ARRAY_SIZE(efs_db); i++)
			psyche_efs_replay_chan(c, i, &link_down);
	}
	read_unlock_bh(&c->pm_lock);

	if (link_down)
		psyche_runtime_fatal(c, -ENOLINK);
}

bool psyche_runtime_fatal_active(struct mhi_controller *c)
{
	return c == READ_ONCE(efs_owner) && READ_ONCE(psyche_bar_blocked);
}

void psyche_runtime_fatal_flush(struct mhi_controller *c)
{
	if (c != READ_ONCE(efs_owner))
		return;

	flush_work(&psyche_runtime_fatal_work);
}

static noinline void psyche_runtime_fatal_log_once(struct mhi_controller *c,
						   int hw_ee)
{
	char sfr_copy[257];

	if (atomic_cmpxchg(&psyche_fatal_logged, 0, 1))
		return;

	psyche_sfr_copy(c, sfr_copy, sizeof(sfr_copy), NULL, NULL);
	dev_err(c->cntrl_dev, "runtime link lost hw_ee=%d reason=%.256s\n", hw_ee, sfr_copy);
}

static void psyche_runtime_fatal_fn(struct work_struct *work)
{
	struct mhi_controller *c = READ_ONCE(efs_owner);

	if (!c)
		return;

	usleep_range(10000, 12000);
	psyche_runtime_fatal(c, -ENOLINK);
}

void psyche_efs_destroy(struct mhi_controller *c)
{
	guard(mutex)(&efs_owner_lock);
	if (c != READ_ONCE(efs_owner))
		return;

	psyche_mhi_er_poll_stop(c);
	psyche_efs_stop(c, true);
	flush_work(&psyche_runtime_fatal_work);
	psyche_mhi_fast_reset(c);
	psyche_mhi_sfr_free(c);
	WRITE_ONCE(efs_owner, NULL);
	atomic_set(&psyche_fatal_logged, 0);
	destroy_workqueue(efs_wq);
	psyche_mission_track(NULL);
}

void psyche_efs_m0(struct mhi_controller *c)
{
	bool link_down = false;
	int i;

	if (c != READ_ONCE(efs_owner))
		return;

	scoped_guard(spinlock_irqsave, &efs_lock) {
		for (i = 0; i < ARRAY_SIZE(efs_db); i++) {
			link_down |= efs_db[i].deferred_loss;
			efs_db[i].deferred_loss = false;
		}
	}
	if (link_down)
		psyche_runtime_fatal(c, -ENOLINK);
}

bool psyche_efs_busy(struct mhi_controller *c)
{
	bool busy = false;
	int i;

	if (c != READ_ONCE(efs_owner))
		return false;

	for (i = 0; i < ARRAY_SIZE(efs_db); i++) {
		if (work_busy(&efs_db[i].work))
			return true;
	}

	scoped_guard(spinlock_irqsave, &efs_lock) {
		if (!efs_stopped)
			busy = true;
	}
	return busy;
}
#endif

static void __mhi_ring_chan_db(struct mhi_controller *mhi_cntrl,
			       struct mhi_chan *mhi_chan, bool posting)
{
	struct mhi_ring *ring = &mhi_chan->tre_ring;
	dma_addr_t db;

#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	if (mhi_cntrl == READ_ONCE(efs_owner) && (mhi_chan->chan == 10 || mhi_chan->chan == 11)) {
		psyche_efs_submit(mhi_cntrl, mhi_chan, posting);
		psyche_mhi_er_poll_kick(mhi_cntrl);
		return;
	}
#endif
	db = ring->iommu_base + (ring->wp - ring->base);

	/*
	 * Writes to the new ring element must be visible to the hardware
	 * before letting h/w know there is new element to fetch.
	 */
	dma_wmb();
	*ring->ctxt_wp = cpu_to_le64(db);

	mhi_chan->db_cfg.process_db(mhi_cntrl, &mhi_chan->db_cfg,
				    ring->db_addr, db);
	psyche_mhi_er_poll_kick(mhi_cntrl);
}

void mhi_ring_chan_db(struct mhi_controller *mhi_cntrl,
		      struct mhi_chan *mhi_chan)
{
	__mhi_ring_chan_db(mhi_cntrl, mhi_chan, true);
}

enum mhi_ee_type mhi_get_exec_env(struct mhi_controller *mhi_cntrl)
{
	u32 exec;
	int ret = mhi_read_reg(mhi_cntrl, mhi_cntrl->bhi, BHI_EXECENV, &exec);

	return (ret) ? MHI_EE_MAX : exec;
}
EXPORT_SYMBOL_GPL(mhi_get_exec_env);

enum mhi_state mhi_get_mhi_state(struct mhi_controller *mhi_cntrl)
{
	u32 state;
	int ret = mhi_read_reg_field(mhi_cntrl, mhi_cntrl->regs, MHISTATUS,
				     MHISTATUS_MHISTATE_MASK, &state);
	return ret ? MHI_STATE_MAX : state;
}
EXPORT_SYMBOL_GPL(mhi_get_mhi_state);

void mhi_soc_reset(struct mhi_controller *mhi_cntrl)
{
	if (mhi_cntrl->reset) {
		mhi_cntrl->reset(mhi_cntrl);
		return;
	}

	/* Generic MHI SoC reset */
	mhi_write_reg(mhi_cntrl, mhi_cntrl->regs, MHI_SOC_RESET_REQ_OFFSET,
		      MHI_SOC_RESET_REQ);
}
EXPORT_SYMBOL_GPL(mhi_soc_reset);

int mhi_map_single_no_bb(struct mhi_controller *mhi_cntrl,
			 struct mhi_buf_info *buf_info)
{
	buf_info->p_addr = dma_map_single(mhi_cntrl->cntrl_dev,
					  buf_info->v_addr, buf_info->len,
					  buf_info->dir);
	if (dma_mapping_error(mhi_cntrl->cntrl_dev, buf_info->p_addr))
		return -ENOMEM;

	return 0;
}

int mhi_map_single_use_bb(struct mhi_controller *mhi_cntrl,
			  struct mhi_buf_info *buf_info)
{
	void *buf = dma_alloc_coherent(mhi_cntrl->cntrl_dev, buf_info->len,
				       &buf_info->p_addr, GFP_ATOMIC);

	if (!buf)
		return -ENOMEM;

	if (buf_info->dir == DMA_TO_DEVICE)
		memcpy(buf, buf_info->v_addr, buf_info->len);

	buf_info->bb_addr = buf;

	return 0;
}

void mhi_unmap_single_no_bb(struct mhi_controller *mhi_cntrl,
			    struct mhi_buf_info *buf_info)
{
	dma_unmap_single(mhi_cntrl->cntrl_dev, buf_info->p_addr, buf_info->len,
			 buf_info->dir);
}

void mhi_unmap_single_use_bb(struct mhi_controller *mhi_cntrl,
			     struct mhi_buf_info *buf_info)
{
	if (buf_info->dir == DMA_FROM_DEVICE)
		memcpy(buf_info->v_addr, buf_info->bb_addr, buf_info->len);

	dma_free_coherent(mhi_cntrl->cntrl_dev, buf_info->len,
			  buf_info->bb_addr, buf_info->p_addr);
}

static int get_nr_avail_ring_elements(struct mhi_controller *mhi_cntrl,
				      struct mhi_ring *ring)
{
	int nr_el;

	if (ring->wp < ring->rp) {
		nr_el = ((ring->rp - ring->wp) / ring->el_size) - 1;
	} else {
		nr_el = (ring->rp - ring->base) / ring->el_size;
		nr_el += ((ring->base + ring->len - ring->wp) /
			  ring->el_size) - 1;
	}

	return nr_el;
}

static void *mhi_to_virtual(struct mhi_ring *ring, dma_addr_t addr)
{
	return (addr - ring->iommu_base) + ring->base;
}

static void mhi_add_ring_element(struct mhi_controller *mhi_cntrl,
				 struct mhi_ring *ring)
{
	ring->wp += ring->el_size;
	if (ring->wp >= (ring->base + ring->len))
		ring->wp = ring->base;
	/* smp update */
	smp_wmb();
}

static void mhi_del_ring_element(struct mhi_controller *mhi_cntrl,
				 struct mhi_ring *ring)
{
	ring->rp += ring->el_size;
	if (ring->rp >= (ring->base + ring->len))
		ring->rp = ring->base;
	/* smp update */
	smp_wmb();
}

static bool is_valid_ring_ptr(struct mhi_ring *ring, dma_addr_t addr)
{
	return addr >= ring->iommu_base && addr < ring->iommu_base + ring->len &&
			!(addr & (sizeof(struct mhi_ring_element) - 1));
}

#define PSYCHE_MHI_FAST_SLOTS	4

struct psyche_fast_pm {
	struct mhi_controller *owner;
	enum mhi_pm_state saved_pm;
	enum mhi_state saved_dev;
	bool saved_wake_set;
	bool tx_blocked;
	bool prepared;
	bool wake_pending;
	bool events_pending;
};

static DEFINE_RAW_SPINLOCK(psyche_fast_lock);
static atomic_t psyche_fast_active_cnt = ATOMIC_INIT(0);
static struct psyche_fast_pm psyche_fast_slots[PSYCHE_MHI_FAST_SLOTS];

static struct psyche_fast_pm *psyche_fast_find_locked(struct mhi_controller *c)
{
	int i;

	if (!c)
		return NULL;
	for (i = 0; i < PSYCHE_MHI_FAST_SLOTS; i++) {
		if (psyche_fast_slots[i].owner == c)
			return &psyche_fast_slots[i];
	}
	return NULL;
}

void psyche_mhi_hard_wake(struct mhi_controller *mhi_cntrl)
{
	if (mhi_cntrl && mhi_cntrl->mhi_dev) {
		struct device *dev = &mhi_cntrl->mhi_dev->dev;

		pm_wakeup_dev_event(dev, 0, true);
		if (!device_may_wakeup(dev))
			pm_system_wakeup();
	} else {
		pm_system_wakeup();
	}
}

int psyche_mhi_fast_commit(struct mhi_controller *mhi_cntrl,
			   enum mhi_pm_state saved_pm,
			   enum mhi_state saved_dev,
			   bool saved_wake_set)
{
	struct psyche_fast_pm *slot;
	unsigned long flags;
	bool was_prepared;
	int i;

	if (!mhi_cntrl)
		return -EINVAL;

	raw_spin_lock_irqsave(&psyche_fast_lock, flags);
	slot = psyche_fast_find_locked(mhi_cntrl);
	if (!slot) {
		for (i = 0; i < PSYCHE_MHI_FAST_SLOTS; i++) {
			if (!psyche_fast_slots[i].owner) {
				slot = &psyche_fast_slots[i];
				break;
			}
		}
	}
	if (!slot) {
		raw_spin_unlock_irqrestore(&psyche_fast_lock, flags);
		return -ENOSPC;
	}
	was_prepared = slot->prepared;
	WRITE_ONCE(slot->owner, mhi_cntrl);
	slot->saved_pm = saved_pm;
	slot->saved_dev = saved_dev;
	slot->saved_wake_set = saved_wake_set;
	slot->wake_pending = false;
	slot->events_pending = false;
	WRITE_ONCE(slot->tx_blocked, true);
	/* Pairs with smp_load_acquire() in psyche_mhi_fast_is_prepared(). */
	smp_store_release(&slot->prepared, true);
	if (!was_prepared)
		atomic_inc_return_release(&psyche_fast_active_cnt);
	raw_spin_unlock_irqrestore(&psyche_fast_lock, flags);
	return 0;
}

void psyche_mhi_fast_reset_locked(struct mhi_controller *mhi_cntrl)
{
	struct psyche_fast_pm *slot;
	unsigned long flags;

	raw_spin_lock_irqsave(&psyche_fast_lock, flags);
	slot = psyche_fast_find_locked(mhi_cntrl);
	if (slot) {
		bool was_prepared = slot->prepared;

		/* Pairs with smp_load_acquire() in psyche_mhi_fast_is_prepared(). */
		smp_store_release(&slot->prepared, false);
		WRITE_ONCE(slot->tx_blocked, false);
		slot->wake_pending = false;
		slot->events_pending = false;
		slot->saved_pm = MHI_PM_DISABLE;
		slot->saved_dev = MHI_STATE_RESET;
		slot->saved_wake_set = false;
		if (was_prepared)
			atomic_dec_return_release(&psyche_fast_active_cnt);
		WRITE_ONCE(slot->owner, NULL);
	}
	raw_spin_unlock_irqrestore(&psyche_fast_lock, flags);
}

void psyche_mhi_fast_reset(struct mhi_controller *mhi_cntrl)
{
	psyche_mhi_fast_reset_locked(mhi_cntrl);
}

bool psyche_mhi_fast_is_prepared(struct mhi_controller *mhi_cntrl)
{
	int i;

	if (!mhi_cntrl)
		return false;

	/* Pairs with atomic_inc_return_release() in psyche_mhi_fast_commit(). */
	if (likely(!atomic_read_acquire(&psyche_fast_active_cnt)))
		return false;

	for (i = 0; i < PSYCHE_MHI_FAST_SLOTS; i++) {
		/* Pairs with smp_store_release() in psyche_mhi_fast_commit(). */
		if (smp_load_acquire(&psyche_fast_slots[i].prepared) &&
		    READ_ONCE(psyche_fast_slots[i].owner) == mhi_cntrl)
			return true;
	}
	return false;
}

bool psyche_mhi_fast_try_wake(struct mhi_controller *mhi_cntrl, bool events)
{
	struct psyche_fast_pm *slot;
	unsigned long flags;
	bool handled = false;

	if (likely(!psyche_mhi_fast_is_prepared(mhi_cntrl)))
		return false;

	raw_spin_lock_irqsave(&psyche_fast_lock, flags);
	slot = psyche_fast_find_locked(mhi_cntrl);
	if (slot && slot->prepared) {
		slot->wake_pending = true;
		if (events)
			slot->events_pending = true;
		handled = true;
	}
	raw_spin_unlock_irqrestore(&psyche_fast_lock, flags);
	return handled;
}

bool psyche_mhi_fast_tx_try_block(struct mhi_controller *mhi_cntrl)
{
	struct psyche_fast_pm *slot;
	unsigned long flags;
	bool blocked = false;

	if (!mhi_cntrl)
		return false;

	if (likely(!atomic_read_acquire(&psyche_fast_active_cnt)))
		return false;

	raw_spin_lock_irqsave(&psyche_fast_lock, flags);
	slot = psyche_fast_find_locked(mhi_cntrl);
	if (slot && slot->tx_blocked) {
		slot->wake_pending = true;
		blocked = true;
	}
	raw_spin_unlock_irqrestore(&psyche_fast_lock, flags);
	return blocked;
}

bool psyche_mhi_fast_wake_pending(struct mhi_controller *mhi_cntrl)
{
	struct psyche_fast_pm *slot;
	unsigned long flags;
	bool pending;

	raw_spin_lock_irqsave(&psyche_fast_lock, flags);
	slot = psyche_fast_find_locked(mhi_cntrl);
	pending = slot && (slot->wake_pending || slot->events_pending);
	raw_spin_unlock_irqrestore(&psyche_fast_lock, flags);
	return pending;
}

bool psyche_mhi_fast_snapshot(struct mhi_controller *mhi_cntrl,
			      enum mhi_pm_state *saved_pm,
			      enum mhi_state *saved_dev)
{
	struct psyche_fast_pm *slot;
	unsigned long flags;
	bool ok;

	raw_spin_lock_irqsave(&psyche_fast_lock, flags);
	slot = psyche_fast_find_locked(mhi_cntrl);
	ok = slot && slot->prepared;
	if (ok) {
		if (saved_pm)
			*saved_pm = slot->saved_pm;
		if (saved_dev)
			*saved_dev = slot->saved_dev;
	}
	raw_spin_unlock_irqrestore(&psyche_fast_lock, flags);
	return ok;
}

static bool psyche_mhi_er_has_pending(struct mhi_controller *mhi_cntrl,
				      struct mhi_event *mhi_event)
{
	struct mhi_ring *ev_ring = &mhi_event->ring;
	struct mhi_event_ctxt *er_ctxt;
	dma_addr_t ptr;

	if (!mhi_cntrl->mhi_ctxt || !mhi_cntrl->mhi_ctxt->er_ctxt ||
	    !ev_ring->base || mhi_event->er_index >= mhi_cntrl->total_ev_rings)
		return false;

	er_ctxt = &mhi_cntrl->mhi_ctxt->er_ctxt[mhi_event->er_index];
	dma_rmb();
	/* er_ctxt->rp is __packed __aligned(4); never use READ_ONCE() on it. */
	ptr = le64_to_cpu(er_ctxt->rp);
	return is_valid_ring_ptr(ev_ring, ptr) &&
	       READ_ONCE(ev_ring->rp) != mhi_to_virtual(ev_ring, ptr);
}

bool psyche_mhi_has_pending_events(struct mhi_controller *mhi_cntrl)
{
	int i;

	if (!mhi_cntrl->mhi_ctxt || !mhi_cntrl->mhi_ctxt->er_ctxt)
		return false;

	for (i = 0; i < mhi_cntrl->total_ev_rings; i++) {
		struct mhi_event *ev = &mhi_cntrl->mhi_event[i];

		if (ev->offload_ev || !ev->ring.base)
			continue;
		if (psyche_mhi_er_has_pending(mhi_cntrl, ev))
			return true;
	}
	return false;
}

bool psyche_mhi_ctrl_pending(struct mhi_controller *mhi_cntrl)
{
	int i;

	if (!mhi_cntrl->mhi_ctxt || !mhi_cntrl->mhi_ctxt->er_ctxt)
		return false;

	for (i = 0; i < mhi_cntrl->total_ev_rings; i++) {
		struct mhi_event *ev = &mhi_cntrl->mhi_event[i];

		if (ev->offload_ev || !ev->ring.base || ev->data_type != MHI_ER_CTRL)
			continue;
		if (psyche_mhi_er_has_pending(mhi_cntrl, ev))
			return true;
	}
	return false;
}

void psyche_mhi_replay_events(struct mhi_controller *mhi_cntrl)
{
	int i;

	if (!mhi_cntrl->mhi_ctxt || !mhi_cntrl->mhi_ctxt->er_ctxt)
		return;

	dma_rmb();
	for (i = 0; i < mhi_cntrl->total_ev_rings; i++) {
		struct mhi_event *ev = &mhi_cntrl->mhi_event[i];

		if (ev->offload_ev || !ev->ring.base || ev->data_type != MHI_ER_CTRL)
			continue;
		mhi_irq_handler(0, ev);
	}
	for (i = 0; i < mhi_cntrl->total_ev_rings; i++) {
		struct mhi_event *ev = &mhi_cntrl->mhi_event[i];

		if (ev->offload_ev || !ev->ring.base || ev->data_type == MHI_ER_CTRL)
			continue;
		mhi_irq_handler(0, ev);
	}
}

#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
void psyche_mhi_fast_query(struct mhi_controller *c,
			   struct psyche_fast_contract *out)
{
	struct psyche_fast_pm *slot;
	unsigned long flags;
	bool prepared = false, tx_blocked = false;
	bool wake_pending = false, events_pending = false;
	bool saved_valid, efs_busy, ring_pending, fatal;
	enum mhi_pm_state saved_pm = MHI_PM_DISABLE, pm_state;
	enum mhi_state saved_dev = MHI_STATE_RESET, dev_state;
	int pending_pkts, dev_wake;

	memset(out, 0, sizeof(*out));
	if (!c)
		return;

	raw_spin_lock_irqsave(&psyche_fast_lock, flags);
	slot = psyche_fast_find_locked(c);
	if (slot) {
		prepared = slot->prepared;
		tx_blocked = slot->tx_blocked;
		wake_pending = slot->wake_pending;
		events_pending = slot->events_pending;
		saved_pm = slot->saved_pm;
		saved_dev = slot->saved_dev;
		out->saved_wake_set = prepared ? slot->saved_wake_set :
						 READ_ONCE(c->wake_set);
	} else {
		out->saved_wake_set = READ_ONCE(c->wake_set);
	}
	raw_spin_unlock_irqrestore(&psyche_fast_lock, flags);

	out->fast_active = prepared;
	if (!prepared)
		return;

	pm_state = READ_ONCE(c->pm_state);
	dev_state = READ_ONCE(c->dev_state);
	pending_pkts = atomic_read(&c->pending_pkts);
	dev_wake = atomic_read(&c->dev_wake);

	saved_valid = (saved_pm == MHI_PM_M0 || saved_pm == MHI_PM_M2) &&
		      (saved_dev == MHI_STATE_M0 || saved_dev == MHI_STATE_M2);
	efs_busy = psyche_efs_busy(c);
	ring_pending = psyche_mhi_has_pending_events(c);
	fatal = psyche_runtime_fatal_active(c);

	out->ready = tx_blocked && saved_valid && !wake_pending &&
		     !events_pending && !efs_busy && !ring_pending && !fatal &&
		     pm_state == MHI_PM_M3 &&
		     dev_state == MHI_STATE_M3_FAST &&
		     pending_pkts == 0 && dev_wake == 0;
}
#endif

int mhi_destroy_device(struct device *dev, void *data)
{
	struct mhi_chan *ul_chan, *dl_chan;
	struct mhi_device *mhi_dev;
	struct mhi_controller *mhi_cntrl;
	enum mhi_ee_type ee = MHI_EE_MAX;

	if (dev->bus != &mhi_bus_type)
		return 0;

	mhi_dev = to_mhi_device(dev);
	mhi_cntrl = mhi_dev->mhi_cntrl;

	/* Only destroy virtual devices thats attached to bus */
	if (mhi_dev->dev_type == MHI_DEVICE_CONTROLLER)
		return 0;

	ul_chan = mhi_dev->ul_chan;
	dl_chan = mhi_dev->dl_chan;

	/*
	 * If execution environment is specified, remove only those devices that
	 * started in them based on ee_mask for the channels as we move on to a
	 * different execution environment
	 */
	if (data)
		ee = *(enum mhi_ee_type *)data;

	/*
	 * For the suspend and resume case, this function will get called
	 * without mhi_unregister_controller(). Hence, we need to drop the
	 * references to mhi_dev created for ul and dl channels. We can
	 * be sure that there will be no instances of mhi_dev left after
	 * this.
	 */
	if (ul_chan) {
		if (ee != MHI_EE_MAX && !(ul_chan->ee_mask & BIT(ee)))
			return 0;

		put_device(&ul_chan->mhi_dev->dev);
	}

	if (dl_chan) {
		if (ee != MHI_EE_MAX && !(dl_chan->ee_mask & BIT(ee)))
			return 0;

		put_device(&dl_chan->mhi_dev->dev);
	}

	dev_dbg(&mhi_cntrl->mhi_dev->dev, "destroy device for chan:%s\n",
		 mhi_dev->name);

	/* Notify the client and remove the device from MHI bus */
	device_del(dev);
	put_device(dev);

	return 0;
}

int mhi_get_free_desc_count(struct mhi_device *mhi_dev,
				enum dma_data_direction dir)
{
	struct mhi_controller *mhi_cntrl = mhi_dev->mhi_cntrl;
	struct mhi_chan *mhi_chan = (dir == DMA_TO_DEVICE) ?
		mhi_dev->ul_chan : mhi_dev->dl_chan;
	struct mhi_ring *tre_ring = &mhi_chan->tre_ring;

	return get_nr_avail_ring_elements(mhi_cntrl, tre_ring);
}
EXPORT_SYMBOL_GPL(mhi_get_free_desc_count);

#if IS_ENABLED(CONFIG_MHI_BUS_SAT)
/* PCI fatal callbacks can run in atomic context while SAT is unloading. */
struct atomic_notifier_head mhi_sat_fatal_chain = ATOMIC_NOTIFIER_INIT(mhi_sat_fatal_chain);
EXPORT_SYMBOL_GPL(mhi_sat_fatal_chain);

void mhi_sat_fatal(struct mhi_controller *cntrl)
{
	atomic_notifier_call_chain(&mhi_sat_fatal_chain, MHI_CB_FATAL_ERROR, cntrl);
}
EXPORT_SYMBOL_GPL(mhi_sat_fatal);
#endif

void mhi_notify(struct mhi_device *mhi_dev, enum mhi_callback cb_reason)
{
	struct mhi_driver *mhi_drv;

	if (!mhi_dev->dev.driver)
		return;

	mhi_drv = to_mhi_driver(mhi_dev->dev.driver);

	if (mhi_drv->status_cb)
		mhi_drv->status_cb(mhi_dev, cb_reason);
}
EXPORT_SYMBOL_GPL(mhi_notify);

/* Bind MHI channels to MHI devices */
void mhi_create_devices(struct mhi_controller *mhi_cntrl)
{
	struct mhi_chan *mhi_chan;
	struct mhi_device *mhi_dev;
	struct device *dev = &mhi_cntrl->mhi_dev->dev;
	int i, ret;

	mhi_chan = mhi_cntrl->mhi_chan;
	for (i = 0; i < mhi_cntrl->max_chan; i++, mhi_chan++) {
		if (!mhi_chan->configured || mhi_chan->mhi_dev ||
		    !(mhi_chan->ee_mask & BIT(mhi_cntrl->ee)))
			continue;
		mhi_dev = mhi_alloc_device(mhi_cntrl);
		if (IS_ERR(mhi_dev))
			return;

		mhi_dev->dev_type = MHI_DEVICE_XFER;
		switch (mhi_chan->dir) {
		case DMA_TO_DEVICE:
			mhi_dev->ul_chan = mhi_chan;
			mhi_dev->ul_chan_id = mhi_chan->chan;
			break;
		case DMA_FROM_DEVICE:
			/* We use dl_chan as offload channels */
			mhi_dev->dl_chan = mhi_chan;
			mhi_dev->dl_chan_id = mhi_chan->chan;
			break;
		default:
			dev_err(dev, "Direction not supported\n");
			put_device(&mhi_dev->dev);
			return;
		}

		get_device(&mhi_dev->dev);
		mhi_chan->mhi_dev = mhi_dev;

		/* Check next channel if it matches */
		if ((i + 1) < mhi_cntrl->max_chan && mhi_chan[1].configured) {
			if (!strcmp(mhi_chan[1].name, mhi_chan->name)) {
				i++;
				mhi_chan++;
				if (mhi_chan->dir == DMA_TO_DEVICE) {
					mhi_dev->ul_chan = mhi_chan;
					mhi_dev->ul_chan_id = mhi_chan->chan;
				} else {
					mhi_dev->dl_chan = mhi_chan;
					mhi_dev->dl_chan_id = mhi_chan->chan;
				}
				get_device(&mhi_dev->dev);
				mhi_chan->mhi_dev = mhi_dev;
			}
		}

		/* Channel name is same for both UL and DL */
		mhi_dev->name = mhi_chan->name;
		dev_set_name(&mhi_dev->dev, "%s_%s",
			     dev_name(&mhi_cntrl->mhi_dev->dev),
			     mhi_dev->name);

		/* Init wakeup source if available */
		if (mhi_dev->dl_chan && mhi_dev->dl_chan->wake_capable)
			device_init_wakeup(&mhi_dev->dev, true);

		ret = device_add(&mhi_dev->dev);
		if (ret)
			put_device(&mhi_dev->dev);
	}
}

irqreturn_t mhi_irq_handler(int irq_number, void *dev)
{
	struct mhi_event *mhi_event = dev;
	struct mhi_controller *mhi_cntrl = mhi_event->mhi_cntrl;
	struct mhi_event_ctxt *er_ctxt;
	struct mhi_ring *ev_ring = &mhi_event->ring;
	dma_addr_t ptr;
	void *dev_rp;

	/*
	 * If CONFIG_DEBUG_SHIRQ is set, the IRQ handler will get invoked during __free_irq()
	 * and by that time mhi_ctxt() would've freed. So check for the existence of mhi_ctxt
	 * before handling the IRQs.
	 */
	if (!mhi_cntrl->mhi_ctxt) {
		dev_dbg(&mhi_cntrl->mhi_dev->dev,
			"mhi_ctxt has been freed\n");
		return IRQ_HANDLED;
	}

	er_ctxt = &mhi_cntrl->mhi_ctxt->er_ctxt[mhi_event->er_index];
	ptr = le64_to_cpu(er_ctxt->rp);

	if (!is_valid_ring_ptr(ev_ring, ptr)) {
		dev_err(&mhi_cntrl->mhi_dev->dev,
			"Event ring rp points outside of the event ring\n");
		return IRQ_HANDLED;
	}

	dev_rp = mhi_to_virtual(ev_ring, ptr);

	/* Only proceed if event ring has pending events */
	if (ev_ring->rp == dev_rp)
		return IRQ_HANDLED;

	if (unlikely(psyche_mhi_fast_try_wake(mhi_cntrl, true))) {
		psyche_mhi_hard_wake(mhi_cntrl);
		return IRQ_HANDLED;
	}

	/* For client managed event ring, notify pending data */
	if (mhi_event->cl_manage) {
		struct mhi_chan *mhi_chan = mhi_event->mhi_chan;
		struct mhi_device *mhi_dev = mhi_chan->mhi_dev;

		if (mhi_dev)
			mhi_notify(mhi_dev, MHI_CB_PENDING_DATA);
	} else {
		tasklet_schedule(&mhi_event->task);
	}

	return IRQ_HANDLED;
}

/* Control lock nests outside the worker lock, including across cancellation. */
static DEFINE_MUTEX(psyche_poll_control_lock);
static DEFINE_SPINLOCK(psyche_poll_kick_lock);
static DEFINE_MUTEX(psyche_mhi_poll_lock);
static struct mhi_controller *psyche_poll_cntrl;
static bool psyche_poll_paused;
static unsigned int psyche_down_cnt;
static u64 psyche_first_down_ns;
static bool psyche_sbl_queued;
static bool psyche_amss_queued;
static bool psyche_link_lost_logged;
static unsigned long psyche_sbl_seen_jiffies;
static unsigned long psyche_amss_seen_jiffies;
static unsigned long psyche_last_active_jiffies;
static void psyche_mhi_er_poll_fn(struct work_struct *work);
static DECLARE_DELAYED_WORK(psyche_er_poll_work, psyche_mhi_er_poll_fn);

static void psyche_mhi_er_poll_kick(struct mhi_controller *mhi_cntrl)
{
	if (READ_ONCE(psyche_poll_cntrl) != mhi_cntrl)
		return;

	/* Channel doorbells can run in atomic context. */
	guard(spinlock_irqsave)(&psyche_poll_kick_lock);
	if (psyche_poll_cntrl == mhi_cntrl && !psyche_poll_paused &&
	    time_after(jiffies, READ_ONCE(psyche_last_active_jiffies) +
				msecs_to_jiffies(200))) {
		WRITE_ONCE(psyche_last_active_jiffies, jiffies);
		mod_delayed_work(system_wq, &psyche_er_poll_work, 1);
	}
}

#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
/* Route confirmed runtime link loss through standard MHI SYS_ERR handling. */
static noinline bool psyche_runtime_fatal(struct mhi_controller *c, int hw_ee)
{
	enum mhi_pm_state cur_state;
	unsigned long flags;

	if (c != READ_ONCE(efs_owner))
		return false;

	if (psyche_pcie2_link_ready()) {
		dev_warn_ratelimited(c->cntrl_dev,
				     "ignoring transient link/EE glitch (hw_ee=%d)\n",
				     hw_ee);
		return false;
	}

	write_lock_irqsave(&c->pm_lock, flags);
	if ((c->pm_state != MHI_PM_M0 && c->pm_state != MHI_PM_M2) ||
	    c->ee != MHI_EE_AMSS) {
		write_unlock_irqrestore(&c->pm_lock, flags);
		return false;
	}

	psyche_mhi_fast_reset_locked(c);
	cur_state = mhi_tryset_pm_state(c, MHI_PM_SYS_ERR_DETECT);
	write_unlock_irqrestore(&c->pm_lock, flags);

	if (cur_state != MHI_PM_SYS_ERR_DETECT)
		return false;

	psyche_runtime_fatal_log_once(c, hw_ee);
	c->status_cb(c, MHI_CB_FATAL_ERROR);
	wake_up_all(&c->state_event);
	mhi_pm_sys_err_handler(c);
	return true;
}
#endif

static void psyche_clear_link_samples(void)
{
	lockdep_assert_held(&psyche_mhi_poll_lock);
	psyche_down_cnt = 0;
	psyche_first_down_ns = 0;
}

static bool psyche_link_down(struct mhi_controller *c)
{
	lockdep_assert_held(&c->pm_lock);
	return psyche_is_modem(c) && c->ee == MHI_EE_AMSS &&
	       (c->pm_state == MHI_PM_M0 || c->pm_state == MHI_PM_M2) &&
	       !psyche_mhi_fast_is_prepared(c) && !psyche_runtime_fatal_active(c) &&
	       psyche_pcie2_link_state() == PSYCHE_PCIE_LINK_DOWN;
}

static void psyche_link_loss_fn(struct work_struct *work)
{
	struct mhi_controller *c;
	bool fatal = false;
	int i;

	mutex_lock(&psyche_mhi_poll_lock);
	c = psyche_poll_cntrl;
	if (!c || psyche_poll_paused || psyche_down_cnt < 2 || !c->mhi_ctxt) {
		mutex_unlock(&psyche_mhi_poll_lock);
		return;
	}

	psyche_clear_link_samples();
	write_lock_irq(&c->pm_lock);
	if (!MHI_PM_IN_FATAL_STATE(c->pm_state) && psyche_link_down(c))
		fatal = mhi_tryset_pm_state(c, MHI_PM_LD_ERR_FATAL_DETECT) ==
			MHI_PM_LD_ERR_FATAL_DETECT;
#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	/* Drain racing BAR accesses and keep the window closed until unregister. */
	if (fatal)
		psyche_set_bar_blocked(c, true);
#endif
	write_unlock_irq(&c->pm_lock);
	if (!fatal) {
		schedule_delayed_work(&psyche_er_poll_work, 1);
		mutex_unlock(&psyche_mhi_poll_lock);
		return;
	}
	mutex_unlock(&psyche_mhi_poll_lock);

	/* poll_stop() drains this work before releasing the channel array. */
	for (i = 0; i < c->max_chan; i++) {
		struct mhi_chan *chan = &c->mhi_chan[i];

		if (!chan->configured)
			continue;
		write_lock_irq(&chan->lock);
		chan->ccs = MHI_EV_CC_INVALID;
		complete_all(&chan->completion);
		write_unlock_irq(&chan->lock);
	}
	wake_up_all(&c->state_event);
	dev_err(&c->mhi_dev->dev,
		"SDX55M PCIe2 link lost (DLLLA=0); initiating non-graceful teardown\n");
	c->status_cb(c, MHI_CB_FATAL_ERROR);
}

static DECLARE_WORK(psyche_link_loss_work, psyche_link_loss_fn);

static void psyche_mhi_er_poll_fn(struct work_struct *work)
{
	struct mhi_controller *mhi_cntrl;
	enum mhi_ee_type cur_ee, hw_ee = MHI_EE_MAX;
	enum mhi_pm_state cur_pm;
	bool active = false, polled_ee = false, down;
	int i;

	mutex_lock(&psyche_mhi_poll_lock);
	mhi_cntrl = psyche_poll_cntrl;
	if (!mhi_cntrl || psyche_poll_paused ||
	    !mhi_cntrl->mhi_ctxt ||
	    !MHI_REG_ACCESS_VALID(mhi_cntrl->pm_state) ||
	    MHI_PM_IN_ERROR_STATE(mhi_cntrl->pm_state)) {
		psyche_clear_link_samples();
		mutex_unlock(&psyche_mhi_poll_lock);
		return;
	}

	read_lock_irq(&mhi_cntrl->pm_lock);
	down = psyche_link_down(mhi_cntrl);
	read_unlock_irq(&mhi_cntrl->pm_lock);
	if (down) {
		u64 now = ktime_get_ns();

		if (!psyche_down_cnt)
			psyche_first_down_ns = now;
		psyche_down_cnt++;
		if (psyche_down_cnt >= 2 &&
		    now - psyche_first_down_ns >= PSYCHE_LINK_DOWN_MIN_NS) {
			mutex_unlock(&psyche_mhi_poll_lock);
			schedule_work(&psyche_link_loss_work);
			return;
		}
		schedule_delayed_work(&psyche_er_poll_work,
				      msecs_to_jiffies(PSYCHE_LINK_RECHECK_MS));
		mutex_unlock(&psyche_mhi_poll_lock);
		return;
	}
	psyche_clear_link_samples();

	for (i = 0; i < mhi_cntrl->total_ev_rings; i++) {
		struct mhi_event *mhi_event = &mhi_cntrl->mhi_event[i];
		struct mhi_event_ctxt *er_ctxt;
		struct mhi_ring *ev_ring;
		dma_addr_t ptr;

		if (mhi_event->offload_ev || !mhi_event->ring.base)
			continue;
		er_ctxt = &mhi_cntrl->mhi_ctxt->er_ctxt[mhi_event->er_index];
		ev_ring = &mhi_event->ring;
		ptr = le64_to_cpu(er_ctxt->rp);
		if (is_valid_ring_ptr(ev_ring, ptr) &&
		    ev_ring->rp != mhi_to_virtual(ev_ring, ptr)) {
			active = true;
			mhi_irq_handler(0, mhi_event);
		}
	}

	if (active)
		WRITE_ONCE(psyche_last_active_jiffies, jiffies);

	/*
	 * Poll BHI_EXECENV only before AMSS mission mode so steady-state AMSS
	 * performs zero periodic BAR0 MMIO reads.
	 */
	read_lock_bh(&mhi_cntrl->pm_lock);
	cur_ee = mhi_cntrl->ee;
	cur_pm = mhi_cntrl->pm_state;
	if (cur_pm == MHI_PM_M0 && cur_ee != MHI_EE_AMSS) {
		hw_ee = mhi_get_exec_env(mhi_cntrl);
		polled_ee = true;
	}
	read_unlock_bh(&mhi_cntrl->pm_lock);

	if (polled_ee) {
		char sfr_copy[257];
		bool first_log;
		bool has_sfr;
		u8 sfr_hdr[4];

		has_sfr = psyche_sfr_copy(mhi_cntrl, sfr_copy, sizeof(sfr_copy),
					  sfr_hdr, &first_log);
		if (has_sfr && first_log)
			dev_err(&mhi_cntrl->mhi_dev->dev,
				"sdx55m: SFR CRASH REASON: %s\n", sfr_copy);
		if (hw_ee == MHI_EE_DISABLE_TRANSITION || hw_ee >= MHI_EE_MAX) {
			if (!psyche_link_lost_logged) {
				psyche_link_lost_logged = true;
				dev_warn(&mhi_cntrl->mhi_dev->dev,
					 "sdx55m: link/EE lost (hw_ee=%d cur_ee=%d pm_state=0x%x)\n",
					 hw_ee, cur_ee, cur_pm);
				if (has_sfr)
					dev_err(&mhi_cntrl->mhi_dev->dev,
						"sdx55m: SFR on link-lost: [%02x %02x %02x %02x] str='%.256s'\n",
						sfr_hdr[0], sfr_hdr[1], sfr_hdr[2],
						sfr_hdr[3], sfr_copy);
			}
		} else if (hw_ee == MHI_EE_SBL && cur_ee != MHI_EE_SBL &&
			   !psyche_sbl_queued) {
			if (!psyche_sbl_seen_jiffies)
				psyche_sbl_seen_jiffies = jiffies;
			else if (time_after(jiffies, psyche_sbl_seen_jiffies + msecs_to_jiffies(500))) {
				psyche_sbl_queued = true;
				dev_info(&mhi_cntrl->mhi_dev->dev,
					 "sdx55m: fallback queueing SBL after 500ms\n");
				mhi_queue_state_transition(mhi_cntrl, DEV_ST_TRANSITION_SBL);
			}
		} else if (hw_ee == MHI_EE_AMSS && cur_ee != MHI_EE_AMSS &&
			   !psyche_amss_queued) {
			if (!psyche_amss_seen_jiffies)
				psyche_amss_seen_jiffies = jiffies;
			else if (time_after(jiffies, psyche_amss_seen_jiffies + msecs_to_jiffies(3000))) {
				psyche_amss_queued = true;
				dev_info(&mhi_cntrl->mhi_dev->dev,
					 "sdx55m: fallback queueing MISSION_MODE after 3000ms\n");
				mhi_queue_state_transition(mhi_cntrl, DEV_ST_TRANSITION_MISSION_MODE);
			}
		}
	}

	{
		unsigned long delay;
		unsigned long last_act = READ_ONCE(psyche_last_active_jiffies);

		if (active)
			delay = 1;
		else if (cur_ee != MHI_EE_AMSS ||
			 time_before(jiffies, last_act + msecs_to_jiffies(500)))
			delay = msecs_to_jiffies(12);
		else if (time_before(jiffies, last_act + msecs_to_jiffies(3000)))
			delay = msecs_to_jiffies(40);
		else
			delay = msecs_to_jiffies(500);
		schedule_delayed_work(&psyche_er_poll_work, delay);
	}
	mutex_unlock(&psyche_mhi_poll_lock);
}

void psyche_mhi_er_poll_start(struct mhi_controller *mhi_cntrl)
{
	guard(mutex)(&psyche_poll_control_lock);
	mutex_lock(&psyche_mhi_poll_lock);
	scoped_guard(spinlock_irqsave, &psyche_poll_kick_lock) {
		psyche_poll_paused = false;
		WRITE_ONCE(psyche_poll_cntrl, mhi_cntrl);
	}
	psyche_clear_link_samples();
	psyche_sbl_queued = false;
	psyche_amss_queued = false;
	psyche_link_lost_logged = false;
	psyche_sbl_seen_jiffies = 0;
	psyche_amss_seen_jiffies = 0;
	WRITE_ONCE(psyche_last_active_jiffies, jiffies);
	schedule_delayed_work(&psyche_er_poll_work, msecs_to_jiffies(20));
	mutex_unlock(&psyche_mhi_poll_lock);
}

void psyche_mhi_sfr_free(struct mhi_controller *mhi_cntrl)
{
	char *buf = NULL;
	dma_addr_t dma = 0;

	psyche_mhi_fast_reset(mhi_cntrl);
	scoped_guard(spinlock_irqsave, &psyche_sfr_lock) {
		if (psyche_sfr_owner != mhi_cntrl)
			return;
		WRITE_ONCE(psyche_sfr_ready, false);
		buf = psyche_sfr_buf;
		dma = psyche_sfr_dma;
		WRITE_ONCE(psyche_sfr_buf, NULL);
		psyche_sfr_dma = 0;
		psyche_sfr_owner = NULL;
		psyche_sfr_logged = false;
	}
	if (buf)
		dma_free_coherent(mhi_cntrl->cntrl_dev, PSYCHE_MHI_SFR_LEN,
				  buf, dma);
}

void psyche_mhi_sfr_init(struct mhi_controller *mhi_cntrl)
{
	struct mhi_cmd *mhi_cmd = &mhi_cntrl->mhi_cmd[PRIMARY_CMD_RING];
	struct mhi_ring *ring = &mhi_cmd->ring;
	struct mhi_ring_element *cmd_tre;
	struct device *dev = &mhi_cntrl->mhi_dev->dev;
	char *new_buf = NULL;
	dma_addr_t new_dma = 0, sfr_dma = 0;
	bool need_alloc, valid = false;

	scoped_guard(spinlock_irqsave, &psyche_sfr_lock) {
		if (psyche_sfr_owner && psyche_sfr_owner != mhi_cntrl) {
			dev_warn(dev, "sdx55m: SFR already bound to another controller\n");
			return;
		}
		need_alloc = !psyche_sfr_buf;
	}

	if (need_alloc) {
		new_buf = dma_alloc_coherent(mhi_cntrl->cntrl_dev,
					     PSYCHE_MHI_SFR_LEN,
					     &new_dma, GFP_KERNEL);
		if (!new_buf) {
			dev_err(dev, "sdx55m: SFR dma_alloc_coherent failed\n");
			return;
		}
	}

	scoped_guard(spinlock_irqsave, &psyche_sfr_lock) {
		if (!psyche_sfr_owner || psyche_sfr_owner == mhi_cntrl) {
			WRITE_ONCE(psyche_sfr_ready, false);
			if (!psyche_sfr_buf && new_buf) {
				WRITE_ONCE(psyche_sfr_buf, new_buf);
				psyche_sfr_dma = new_dma;
				psyche_sfr_owner = mhi_cntrl;
				new_buf = NULL;
			}
			if (psyche_sfr_buf) {
				memset(psyche_sfr_buf, 0, PSYCHE_MHI_SFR_LEN);
				psyche_sfr_logged = false;
				sfr_dma = psyche_sfr_dma;
				valid = true;
			}
		}
	}
	if (new_buf)
		dma_free_coherent(mhi_cntrl->cntrl_dev, PSYCHE_MHI_SFR_LEN,
				  new_buf, new_dma);
	if (!valid)
		return;

	spin_lock_bh(&mhi_cmd->lock);
	if (!get_nr_avail_ring_elements(mhi_cntrl, ring)) {
		spin_unlock_bh(&mhi_cmd->lock);
		dev_err(dev, "sdx55m: SFR cmd ring full\n");
		return;
	}
	cmd_tre = ring->wp;
	cmd_tre->ptr = cpu_to_le64(sfr_dma);
	cmd_tre->dword[0] = cpu_to_le32(PSYCHE_MHI_SFR_LEN - 1);
	cmd_tre->dword[1] = cpu_to_le32(PSYCHE_MHI_CMD_SFR_CFG << 16);
	mhi_add_ring_element(mhi_cntrl, ring);
	read_lock_bh(&mhi_cntrl->pm_lock);
	if (likely(MHI_DB_ACCESS_VALID(mhi_cntrl)))
		mhi_ring_cmd_db(mhi_cntrl, mhi_cmd);
	read_unlock_bh(&mhi_cntrl->pm_lock);
	spin_unlock_bh(&mhi_cmd->lock);

	scoped_guard(spinlock_irqsave, &psyche_sfr_lock) {
		if (psyche_sfr_owner == mhi_cntrl && psyche_sfr_buf)
			WRITE_ONCE(psyche_sfr_ready, true);
	}
}

void psyche_mhi_er_poll_stop(struct mhi_controller *mhi_cntrl)
{
	guard(mutex)(&psyche_poll_control_lock);
	mutex_lock(&psyche_mhi_poll_lock);
	if (psyche_poll_cntrl == mhi_cntrl) {
		scoped_guard(spinlock_irqsave, &psyche_poll_kick_lock) {
			WRITE_ONCE(psyche_poll_cntrl, NULL);
			psyche_poll_paused = false;
		}
		psyche_clear_link_samples();
		psyche_sbl_queued = false;
		psyche_amss_queued = false;
		psyche_link_lost_logged = false;
		psyche_sbl_seen_jiffies = 0;
		psyche_amss_seen_jiffies = 0;
		mutex_unlock(&psyche_mhi_poll_lock);
		cancel_delayed_work_sync(&psyche_er_poll_work);
		cancel_work_sync(&psyche_link_loss_work);
		return;
	}
	mutex_unlock(&psyche_mhi_poll_lock);
}

static bool psyche_sdx55m_controller(struct mhi_controller *cntrl)
{
	struct device *dev = cntrl->cntrl_dev;

	/* Mirror psyche_is_sdx55m() without depending on the PCI module. */
	return dev_is_pci(dev) && to_pci_dev(dev)->vendor == PCI_VENDOR_ID_QCOM &&
	       to_pci_dev(dev)->device == 0x0306 &&
	       of_machine_is_compatible("xiaomi,psyche");
}

bool psyche_is_modem(struct mhi_controller *cntrl)
{
	return psyche_sdx55m_controller(cntrl) &&
	       !strcmp(dev_name(cntrl->cntrl_dev), "0002:01:00.0");
}

bool psyche_is_wifi(struct mhi_controller *cntrl)
{
	struct device *dev;

	if (!cntrl || !cntrl->cntrl_dev)
		return false;
	dev = cntrl->cntrl_dev;
	return dev_is_pci(dev) &&
	       to_pci_dev(dev)->vendor == PCI_VENDOR_ID_QCOM &&
	       to_pci_dev(dev)->device == 0x1101 &&
	       !strcmp(dev_name(dev), "0000:01:00.0") &&
	       of_machine_is_compatible("xiaomi,psyche");
}

bool psyche_mhi_fast_supported(struct mhi_controller *cntrl)
{
	return psyche_is_modem(cntrl) || psyche_is_wifi(cntrl);
}

static int psyche_poll_control(struct mhi_controller *cntrl, bool pause)
{
	guard(mutex)(&psyche_poll_control_lock);
	scoped_guard(mutex, &psyche_mhi_poll_lock) {
		if (psyche_poll_cntrl != cntrl)
			return -ENODEV;

		psyche_clear_link_samples();
		/* Finish any in-flight kick before dropping the worker lock. */
		scoped_guard(spinlock_irqsave, &psyche_poll_kick_lock) {
			psyche_poll_paused = pause;
		}

		if (!pause) {
			WRITE_ONCE(psyche_last_active_jiffies, jiffies);
			mod_delayed_work(system_wq, &psyche_er_poll_work, 1);
			return 0;
		}
	}

	cancel_delayed_work_sync(&psyche_er_poll_work);
	cancel_work_sync(&psyche_link_loss_work);
	return 0;
}

void psyche_mhi_er_poll_pause(struct mhi_controller *mhi_cntrl)
{
	psyche_poll_control(mhi_cntrl, true);
}

void psyche_mhi_er_poll_resume(struct mhi_controller *mhi_cntrl)
{
	psyche_poll_control(mhi_cntrl, false);
}

irqreturn_t mhi_intvec_threaded_handler(int irq_number, void *priv)
{
	struct mhi_controller *mhi_cntrl = priv;
	struct device *dev = &mhi_cntrl->mhi_dev->dev;
	enum mhi_state state;
	enum mhi_pm_state pm_state = 0;
	enum mhi_ee_type ee;

	write_lock_irq(&mhi_cntrl->pm_lock);
	if (!MHI_REG_ACCESS_VALID(mhi_cntrl->pm_state)) {
		write_unlock_irq(&mhi_cntrl->pm_lock);
		goto exit_intvec;
	}

	state = mhi_get_mhi_state(mhi_cntrl);
	ee = mhi_get_exec_env(mhi_cntrl);

	trace_mhi_intvec_states(mhi_cntrl, ee, state);
	if (state == MHI_STATE_SYS_ERR) {
		dev_dbg(dev, "System error detected\n");
		pm_state = mhi_tryset_pm_state(mhi_cntrl,
					       MHI_PM_SYS_ERR_DETECT);
	}
	write_unlock_irq(&mhi_cntrl->pm_lock);

	if (pm_state != MHI_PM_SYS_ERR_DETECT)
		goto exit_intvec;

	switch (ee) {
	case MHI_EE_RDDM:
		/* proceed if power down is not already in progress */
		if (mhi_cntrl->rddm_image && mhi_is_active(mhi_cntrl)) {
			mhi_cntrl->status_cb(mhi_cntrl, MHI_CB_EE_RDDM);
			mhi_cntrl->ee = ee;
			mhi_uevent_notify(mhi_cntrl, mhi_cntrl->ee);
			wake_up_all(&mhi_cntrl->state_event);
		} else if (!mhi_cntrl->rddm_image && mhi_is_active(mhi_cntrl)) {
			mhi_cntrl->ee = ee;
			mhi_cntrl->status_cb(mhi_cntrl, MHI_CB_FATAL_ERROR);
			mhi_uevent_notify(mhi_cntrl, mhi_cntrl->ee);
			wake_up_all(&mhi_cntrl->state_event);
			mhi_pm_sys_err_handler(mhi_cntrl);
		}
		break;
	case MHI_EE_PBL:
	case MHI_EE_EDL:
	case MHI_EE_PTHRU:
		mhi_cntrl->status_cb(mhi_cntrl, MHI_CB_FATAL_ERROR);
		mhi_cntrl->ee = ee;
		wake_up_all(&mhi_cntrl->state_event);
		mhi_pm_sys_err_handler(mhi_cntrl);
		break;
	default:
		wake_up_all(&mhi_cntrl->state_event);
		mhi_pm_sys_err_handler(mhi_cntrl);
		break;
	}

exit_intvec:

	return IRQ_HANDLED;
}

irqreturn_t mhi_intvec_handler(int irq_number, void *dev)
{
	struct mhi_controller *mhi_cntrl = dev;

	/* Wake up events waiting for state change */
	wake_up_all(&mhi_cntrl->state_event);

	if (unlikely(psyche_mhi_fast_try_wake(mhi_cntrl, false))) {
		psyche_mhi_hard_wake(mhi_cntrl);
		return IRQ_HANDLED;
	}

	return IRQ_WAKE_THREAD;
}

static void mhi_recycle_ev_ring_element(struct mhi_controller *mhi_cntrl,
					struct mhi_ring *ring)
{
	/* Update the WP */
	ring->wp += ring->el_size;

	if (ring->wp >= (ring->base + ring->len))
		ring->wp = ring->base;

	*ring->ctxt_wp = cpu_to_le64(ring->iommu_base + (ring->wp - ring->base));

	/* Update the RP */
	ring->rp += ring->el_size;
	if (ring->rp >= (ring->base + ring->len))
		ring->rp = ring->base;

	/* Update to all cores */
	smp_wmb();
}

static int parse_xfer_event(struct mhi_controller *mhi_cntrl,
			    struct mhi_ring_element *event,
			    struct mhi_chan *mhi_chan)
{
	struct mhi_ring *buf_ring, *tre_ring;
	struct device *dev = &mhi_cntrl->mhi_dev->dev;
	struct mhi_result result;
	unsigned long flags = 0, pm_lock_flags = 0;
	u32 ev_code;

	ev_code = MHI_TRE_GET_EV_CODE(event);
	buf_ring = &mhi_chan->buf_ring;
	tre_ring = &mhi_chan->tre_ring;

	result.transaction_status = (ev_code == MHI_EV_CC_OVERFLOW) ?
		-EOVERFLOW : 0;

	/*
	 * If it's a DB Event then we need to grab pm_lock before mhi_chan->lock
	 * to preserve the global pm_lock -> mhi_chan->lock ordering.
	 */
	if (ev_code >= MHI_EV_CC_OOB) {
		read_lock_irqsave(&mhi_cntrl->pm_lock, pm_lock_flags);
		write_lock_irqsave(&mhi_chan->lock, flags);
	} else {
		read_lock_bh(&mhi_chan->lock);
	}

	if (mhi_chan->ch_state != MHI_CH_STATE_ENABLED)
		goto end_process_tx_event;

	switch (ev_code) {
	case MHI_EV_CC_OVERFLOW:
	case MHI_EV_CC_EOB:
	case MHI_EV_CC_EOT:
	{
		dma_addr_t ptr = MHI_TRE_GET_EV_PTR(event);
		struct mhi_ring_element *local_rp, *ev_tre;
		void *dev_rp, *next_rp;
		struct mhi_buf_info *buf_info;
		u16 xfer_len;

		if (!is_valid_ring_ptr(tre_ring, ptr)) {
			dev_err(&mhi_cntrl->mhi_dev->dev,
				"Event element points outside of the tre ring\n");
			break;
		}
		/* Get the TRB this event points to */
		ev_tre = mhi_to_virtual(tre_ring, ptr);

		dev_rp = ev_tre + 1;
		if (dev_rp >= (tre_ring->base + tre_ring->len))
			dev_rp = tre_ring->base;

		result.dir = mhi_chan->dir;

		local_rp = tre_ring->rp;

		next_rp = local_rp + 1;
		if (next_rp >= tre_ring->base + tre_ring->len)
			next_rp = tre_ring->base;
		if (dev_rp != next_rp && !MHI_TRE_DATA_GET_CHAIN(local_rp)) {
			dev_err(&mhi_cntrl->mhi_dev->dev,
				"Event element points to an unexpected TRE\n");
			break;
		}

		while (local_rp != dev_rp) {
			buf_info = buf_ring->rp;
			/* If it's the last TRE, get length from the event */
			if (local_rp == ev_tre)
				xfer_len = MHI_TRE_GET_EV_LEN(event);
			else
				xfer_len = buf_info->len;

			/* Unmap if it's not pre-mapped by client */
			if (likely(!buf_info->pre_mapped))
				mhi_cntrl->unmap_single(mhi_cntrl, buf_info);

			result.buf_addr = buf_info->cb_buf;

			/* truncate to buf len if xfer_len is larger */
			result.bytes_xferd =
				min_t(u16, xfer_len, buf_info->len);
			mhi_del_ring_element(mhi_cntrl, buf_ring);
			mhi_del_ring_element(mhi_cntrl, tre_ring);
			local_rp = tre_ring->rp;

			read_unlock_bh(&mhi_chan->lock);

			/* notify client */
			mhi_chan->xfer_cb(mhi_chan->mhi_dev, &result);

			if (mhi_chan->dir == DMA_TO_DEVICE) {
				atomic_dec(&mhi_cntrl->pending_pkts);
				/* Release the reference got from mhi_queue() */
				mhi_cntrl->runtime_put(mhi_cntrl);
			}

			/*
			 * Recycle the buffer if buffer is pre-allocated,
			 * if there is an error, not much we can do apart
			 * from dropping the packet
			 */
			if (mhi_chan->pre_alloc) {
				if (mhi_queue_buf(mhi_chan->mhi_dev,
						  mhi_chan->dir,
						  buf_info->cb_buf,
						  buf_info->len, MHI_EOT)) {
					dev_err(dev,
						"Error recycling buffer for chan:%d\n",
						mhi_chan->chan);
					kfree(buf_info->cb_buf);
				}
			}

			read_lock_bh(&mhi_chan->lock);
		}
		break;
	} /* CC_EOT */
	case MHI_EV_CC_OOB:
	case MHI_EV_CC_DB_MODE:
		mhi_chan->db_cfg.db_mode = 1;
		if (tre_ring->wp != tre_ring->rp &&
		    MHI_DB_ACCESS_VALID(mhi_cntrl))
			__mhi_ring_chan_db(mhi_cntrl, mhi_chan, false);
		break;
	case MHI_EV_CC_BAD_TRE:
	default:
		dev_err(dev, "Unknown event 0x%x\n", ev_code);
		break;
	} /* switch(MHI_EV_READ_CODE(EV_TRB_CODE,event)) */

end_process_tx_event:
	if (ev_code >= MHI_EV_CC_OOB) {
		write_unlock_irqrestore(&mhi_chan->lock, flags);
		read_unlock_irqrestore(&mhi_cntrl->pm_lock, pm_lock_flags);
	} else {
		read_unlock_bh(&mhi_chan->lock);
	}

	return 0;
}

static int parse_rsc_event(struct mhi_controller *mhi_cntrl,
			   struct mhi_ring_element *event,
			   struct mhi_chan *mhi_chan)
{
	struct mhi_ring *buf_ring, *tre_ring;
	struct mhi_buf_info *buf_info;
	struct mhi_result result;
	int ev_code;
	u32 cookie; /* offset to local descriptor */
	u16 xfer_len;

	buf_ring = &mhi_chan->buf_ring;
	tre_ring = &mhi_chan->tre_ring;

	ev_code = MHI_TRE_GET_EV_CODE(event);
	cookie = MHI_TRE_GET_EV_COOKIE(event);
	xfer_len = MHI_TRE_GET_EV_LEN(event);

	/* Received out of bound cookie */
	WARN_ON(cookie >= buf_ring->len);

	buf_info = buf_ring->base + cookie;

	result.transaction_status = (ev_code == MHI_EV_CC_OVERFLOW) ?
		-EOVERFLOW : 0;

	/* truncate to buf len if xfer_len is larger */
	result.bytes_xferd = min_t(u16, xfer_len, buf_info->len);
	result.buf_addr = buf_info->cb_buf;
	result.dir = mhi_chan->dir;

	read_lock_bh(&mhi_chan->lock);

	if (mhi_chan->ch_state != MHI_CH_STATE_ENABLED)
		goto end_process_rsc_event;

	WARN_ON(!buf_info->used);

	/* notify the client */
	mhi_chan->xfer_cb(mhi_chan->mhi_dev, &result);

	/*
	 * Note: We're arbitrarily incrementing RP even though, completion
	 * packet we processed might not be the same one, reason we can do this
	 * is because device guaranteed to cache descriptors in order it
	 * receive, so even though completion event is different we can re-use
	 * all descriptors in between.
	 * Example:
	 * Transfer Ring has descriptors: A, B, C, D
	 * Last descriptor host queue is D (WP) and first descriptor
	 * host queue is A (RP).
	 * The completion event we just serviced is descriptor C.
	 * Then we can safely queue descriptors to replace A, B, and C
	 * even though host did not receive any completions.
	 */
	mhi_del_ring_element(mhi_cntrl, tre_ring);
	buf_info->used = false;

end_process_rsc_event:
	read_unlock_bh(&mhi_chan->lock);

	return 0;
}

static void mhi_process_cmd_completion(struct mhi_controller *mhi_cntrl,
				       struct mhi_ring_element *tre)
{
	dma_addr_t ptr = MHI_TRE_GET_EV_PTR(tre);
	struct mhi_cmd *cmd_ring = &mhi_cntrl->mhi_cmd[PRIMARY_CMD_RING];
	struct mhi_ring *mhi_ring = &cmd_ring->ring;
	struct mhi_ring_element *cmd_pkt;
	struct mhi_chan *mhi_chan;
	u32 chan;

	if (!is_valid_ring_ptr(mhi_ring, ptr)) {
		dev_err(&mhi_cntrl->mhi_dev->dev,
			"Event element points outside of the cmd ring\n");
		return;
	}

	cmd_pkt = mhi_to_virtual(mhi_ring, ptr);

	if (((le32_to_cpu(cmd_pkt->dword[1]) >> 16) & 0xff) == PSYCHE_MHI_CMD_SFR_CFG) {
		dev_info(&mhi_cntrl->mhi_dev->dev,
			 "sdx55m: SFR_CFG cmd completed ccs=%lu\n",
			 MHI_TRE_GET_EV_CODE(tre));
		mhi_del_ring_element(mhi_cntrl, mhi_ring);
		return;
	}

	chan = MHI_TRE_GET_CMD_CHID(cmd_pkt);

	if (chan < mhi_cntrl->max_chan &&
	    mhi_cntrl->mhi_chan[chan].configured) {
		mhi_chan = &mhi_cntrl->mhi_chan[chan];
		write_lock_bh(&mhi_chan->lock);
		mhi_chan->ccs = MHI_TRE_GET_EV_CODE(tre);
		complete(&mhi_chan->completion);
		write_unlock_bh(&mhi_chan->lock);
	} else {
		dev_err(&mhi_cntrl->mhi_dev->dev,
			"Completion packet for invalid channel ID: %d\n", chan);
	}

	mhi_del_ring_element(mhi_cntrl, mhi_ring);
}

int mhi_process_ctrl_ev_ring(struct mhi_controller *mhi_cntrl,
			     struct mhi_event *mhi_event,
			     u32 event_quota)
{
	struct mhi_ring_element *dev_rp, *local_rp;
	struct mhi_ring *ev_ring = &mhi_event->ring;
	struct mhi_event_ctxt *er_ctxt =
		&mhi_cntrl->mhi_ctxt->er_ctxt[mhi_event->er_index];
	struct mhi_chan *mhi_chan;
	struct device *dev = &mhi_cntrl->mhi_dev->dev;
	u32 chan;
	int count = 0;
	dma_addr_t ptr = le64_to_cpu(er_ctxt->rp);

	/*
	 * This is a quick check to avoid unnecessary event processing
	 * in case MHI is already in error state, but it's still possible
	 * to transition to error state while processing events
	 */
	if (unlikely(MHI_EVENT_ACCESS_INVALID(mhi_cntrl->pm_state)))
		return -EIO;

	if (!is_valid_ring_ptr(ev_ring, ptr)) {
		dev_err(&mhi_cntrl->mhi_dev->dev,
			"Event ring rp points outside of the event ring\n");
		return -EIO;
	}

	dev_rp = mhi_to_virtual(ev_ring, ptr);
	local_rp = ev_ring->rp;

	while (dev_rp != local_rp) {
		enum mhi_pkt_type type = MHI_TRE_GET_EV_TYPE(local_rp);

		trace_mhi_ctrl_event(mhi_cntrl, local_rp);

		switch (type) {
		case MHI_PKT_TYPE_BW_REQ_EVENT:
		{
			struct mhi_link_info *link_info;

			link_info = &mhi_cntrl->mhi_link_info;
			write_lock_irq(&mhi_cntrl->pm_lock);
			link_info->target_link_speed =
				MHI_TRE_GET_EV_LINKSPEED(local_rp);
			link_info->target_link_width =
				MHI_TRE_GET_EV_LINKWIDTH(local_rp);
			write_unlock_irq(&mhi_cntrl->pm_lock);
			dev_dbg(dev, "Received BW_REQ event\n");
			mhi_cntrl->status_cb(mhi_cntrl, MHI_CB_BW_REQ);
			break;
		}
		case MHI_PKT_TYPE_STATE_CHANGE_EVENT:
		{
			enum mhi_state new_state;

			new_state = MHI_TRE_GET_EV_STATE(local_rp);

			dev_dbg(dev, "State change event to state: %s\n",
				mhi_state_str(new_state));

			switch (new_state) {
			case MHI_STATE_M0:
				mhi_pm_m0_transition(mhi_cntrl);
				break;
			case MHI_STATE_M1:
				mhi_pm_m1_transition(mhi_cntrl);
				break;
			case MHI_STATE_M3:
				mhi_pm_m3_transition(mhi_cntrl);
				break;
			case MHI_STATE_SYS_ERR:
			{
				enum mhi_pm_state pm_state;

				dev_dbg(dev, "System error detected\n");
				write_lock_irq(&mhi_cntrl->pm_lock);
				pm_state = mhi_tryset_pm_state(mhi_cntrl,
							MHI_PM_SYS_ERR_DETECT);
				write_unlock_irq(&mhi_cntrl->pm_lock);
				if (pm_state == MHI_PM_SYS_ERR_DETECT)
					mhi_pm_sys_err_handler(mhi_cntrl);
				break;
			}
			default:
				dev_err(dev, "Invalid state: %s\n",
					mhi_state_str(new_state));
			}

			break;
		}
		case MHI_PKT_TYPE_CMD_COMPLETION_EVENT:
			mhi_process_cmd_completion(mhi_cntrl, local_rp);
			break;
		case MHI_PKT_TYPE_EE_EVENT:
		{
			enum dev_st_transition st = DEV_ST_TRANSITION_MAX;
			enum mhi_ee_type event = MHI_TRE_GET_EV_EXECENV(local_rp);

			dev_dbg(dev, "Received EE event: %s\n",
				TO_MHI_EXEC_STR(event));
			switch (event) {
			case MHI_EE_SBL:
				st = DEV_ST_TRANSITION_SBL;
				break;
			case MHI_EE_WFW:
			case MHI_EE_AMSS:
				st = DEV_ST_TRANSITION_MISSION_MODE;
				break;
			case MHI_EE_FP:
				st = DEV_ST_TRANSITION_FP;
				break;
			case MHI_EE_RDDM:
				mhi_cntrl->status_cb(mhi_cntrl, MHI_CB_EE_RDDM);
				write_lock_irq(&mhi_cntrl->pm_lock);
				mhi_cntrl->ee = event;
				write_unlock_irq(&mhi_cntrl->pm_lock);
				wake_up_all(&mhi_cntrl->state_event);
				break;
			default:
				dev_err(dev,
					"Unhandled EE event: 0x%x\n", type);
			}
			if (st != DEV_ST_TRANSITION_MAX)
				mhi_queue_state_transition(mhi_cntrl, st);

			break;
		}
		case MHI_PKT_TYPE_TX_EVENT:
			chan = MHI_TRE_GET_EV_CHID(local_rp);

			WARN_ON(chan >= mhi_cntrl->max_chan);

			/*
			 * Only process the event ring elements whose channel
			 * ID is within the maximum supported range.
			 */
			if (chan < mhi_cntrl->max_chan) {
				mhi_chan = &mhi_cntrl->mhi_chan[chan];
				if (!mhi_chan->configured)
					break;
				parse_xfer_event(mhi_cntrl, local_rp, mhi_chan);
			}
			break;
		default:
			dev_err(dev, "Unhandled event type: %d\n", type);
			break;
		}

		mhi_recycle_ev_ring_element(mhi_cntrl, ev_ring);
		local_rp = ev_ring->rp;

		ptr = le64_to_cpu(er_ctxt->rp);
		if (!is_valid_ring_ptr(ev_ring, ptr)) {
			dev_err(&mhi_cntrl->mhi_dev->dev,
				"Event ring rp points outside of the event ring\n");
			return -EIO;
		}

		dev_rp = mhi_to_virtual(ev_ring, ptr);
		count++;
	}

	read_lock_bh(&mhi_cntrl->pm_lock);

	/* Ring EV DB only if there is any pending element to process */
	if (likely(MHI_DB_ACCESS_VALID(mhi_cntrl)) && count)
		mhi_ring_er_db(mhi_event);
	read_unlock_bh(&mhi_cntrl->pm_lock);

	return count;
}

int mhi_process_data_event_ring(struct mhi_controller *mhi_cntrl,
				struct mhi_event *mhi_event,
				u32 event_quota)
{
	struct mhi_ring_element *dev_rp, *local_rp;
	struct mhi_ring *ev_ring = &mhi_event->ring;
	struct mhi_event_ctxt *er_ctxt =
		&mhi_cntrl->mhi_ctxt->er_ctxt[mhi_event->er_index];
	int count = 0;
	u32 chan;
	struct mhi_chan *mhi_chan;
	dma_addr_t ptr = le64_to_cpu(er_ctxt->rp);

	if (unlikely(MHI_EVENT_ACCESS_INVALID(mhi_cntrl->pm_state)))
		return -EIO;

	if (!is_valid_ring_ptr(ev_ring, ptr)) {
		dev_err(&mhi_cntrl->mhi_dev->dev,
			"Event ring rp points outside of the event ring\n");
		return -EIO;
	}

	dev_rp = mhi_to_virtual(ev_ring, ptr);
	local_rp = ev_ring->rp;

	while (dev_rp != local_rp && event_quota > 0) {
		enum mhi_pkt_type type = MHI_TRE_GET_EV_TYPE(local_rp);

		trace_mhi_data_event(mhi_cntrl, local_rp);

		chan = MHI_TRE_GET_EV_CHID(local_rp);

		WARN_ON(chan >= mhi_cntrl->max_chan);

		/*
		 * Only process the event ring elements whose channel
		 * ID is within the maximum supported range.
		 */
		if (chan < mhi_cntrl->max_chan &&
		    mhi_cntrl->mhi_chan[chan].configured) {
			mhi_chan = &mhi_cntrl->mhi_chan[chan];

			if (likely(type == MHI_PKT_TYPE_TX_EVENT)) {
				parse_xfer_event(mhi_cntrl, local_rp, mhi_chan);
				event_quota--;
			} else if (type == MHI_PKT_TYPE_RSC_TX_EVENT) {
				parse_rsc_event(mhi_cntrl, local_rp, mhi_chan);
				event_quota--;
			}
		}

		mhi_recycle_ev_ring_element(mhi_cntrl, ev_ring);
		local_rp = ev_ring->rp;

		ptr = le64_to_cpu(er_ctxt->rp);
		if (!is_valid_ring_ptr(ev_ring, ptr)) {
			dev_err(&mhi_cntrl->mhi_dev->dev,
				"Event ring rp points outside of the event ring\n");
			return -EIO;
		}

		dev_rp = mhi_to_virtual(ev_ring, ptr);
		count++;
	}
	read_lock_bh(&mhi_cntrl->pm_lock);

	/* Ring EV DB only if there is any pending element to process */
	if (likely(MHI_DB_ACCESS_VALID(mhi_cntrl)) && count)
		mhi_ring_er_db(mhi_event);
	read_unlock_bh(&mhi_cntrl->pm_lock);

	return count;
}

void mhi_ev_task(unsigned long data)
{
	struct mhi_event *mhi_event = (struct mhi_event *)data;
	struct mhi_controller *mhi_cntrl = mhi_event->mhi_cntrl;

	if (unlikely(psyche_mhi_fast_try_wake(mhi_cntrl, true))) {
		psyche_mhi_hard_wake(mhi_cntrl);
		return;
	}

	/* process all pending events */
	spin_lock_bh(&mhi_event->lock);
	mhi_event->process_event(mhi_cntrl, mhi_event, U32_MAX);
	spin_unlock_bh(&mhi_event->lock);
}

void mhi_ctrl_ev_task(unsigned long data)
{
	struct mhi_event *mhi_event = (struct mhi_event *)data;
	struct mhi_controller *mhi_cntrl = mhi_event->mhi_cntrl;
	struct device *dev = &mhi_cntrl->mhi_dev->dev;
	enum mhi_state state;
	enum mhi_pm_state pm_state = 0;
	int ret;

	if (unlikely(psyche_mhi_fast_try_wake(mhi_cntrl, true))) {
		psyche_mhi_hard_wake(mhi_cntrl);
		return;
	}

	/*
	 * We can check PM state w/o a lock here because there is no way
	 * PM state can change from reg access valid to no access while this
	 * thread being executed.
	 */
	if (!MHI_REG_ACCESS_VALID(mhi_cntrl->pm_state)) {
		/*
		 * We may have a pending event but not allowed to
		 * process it since we are probably in a suspended state,
		 * so trigger a resume.
		 */
		if (!MHI_PM_IN_FATAL_STATE(READ_ONCE(mhi_cntrl->pm_state)) ||
		    (!psyche_mission_enabled(mhi_cntrl) &&
		     !psyche_runtime_fatal_active(mhi_cntrl)))
			mhi_trigger_resume(mhi_cntrl);

		return;
	}

	/* Process ctrl events */
	ret = mhi_event->process_event(mhi_cntrl, mhi_event, U32_MAX);

	/*
	 * We received an IRQ but no events to process, maybe device went to
	 * SYS_ERR state? Check the state to confirm.
	 */
	if (!ret) {
		write_lock_irq(&mhi_cntrl->pm_lock);
		state = mhi_get_mhi_state(mhi_cntrl);
		if (state == MHI_STATE_SYS_ERR) {
			dev_dbg(dev, "System error detected\n");
			pm_state = mhi_tryset_pm_state(mhi_cntrl,
						       MHI_PM_SYS_ERR_DETECT);
		}
		write_unlock_irq(&mhi_cntrl->pm_lock);
		if (pm_state == MHI_PM_SYS_ERR_DETECT)
			mhi_pm_sys_err_handler(mhi_cntrl);
	}
}

static bool mhi_is_ring_full(struct mhi_controller *mhi_cntrl,
			     struct mhi_ring *ring)
{
	void *tmp = ring->wp + ring->el_size;

	if (tmp >= (ring->base + ring->len))
		tmp = ring->base;

	return (tmp == ring->rp);
}

static int __mhi_gen_tre(struct mhi_controller *mhi_cntrl,
			 struct mhi_chan *mhi_chan,
			 struct mhi_buf_info *info, enum mhi_flags flags);

static int mhi_queue(struct mhi_device *mhi_dev, struct mhi_buf_info *buf_info,
		     enum dma_data_direction dir, enum mhi_flags mflags)
{
	struct mhi_controller *mhi_cntrl = mhi_dev->mhi_cntrl;
	struct mhi_chan *mhi_chan = (dir == DMA_TO_DEVICE) ? mhi_dev->ul_chan :
							     mhi_dev->dl_chan;
	unsigned long flags;
	int ret;

	read_lock_irqsave(&mhi_cntrl->pm_lock, flags);
	if (unlikely(MHI_PM_IN_ERROR_STATE(mhi_cntrl->pm_state) ||
		     mhi_cntrl->pm_state == MHI_PM_DISABLE ||
		     psyche_runtime_fatal_active(mhi_cntrl))) {
		read_unlock_irqrestore(&mhi_cntrl->pm_lock, flags);
		return -EIO;
	}

	if (unlikely(dir == DMA_TO_DEVICE &&
		     psyche_mhi_fast_tx_try_block(mhi_cntrl))) {
		read_unlock_irqrestore(&mhi_cntrl->pm_lock, flags);
		psyche_mhi_hard_wake(mhi_cntrl);
		return -EBUSY;
	}

	write_lock(&mhi_chan->lock);
	ret = __mhi_gen_tre(mhi_cntrl, mhi_chan, buf_info, mflags);
	if (unlikely(ret))
		goto err_unlock_chan;

	/* Packet is queued, take a usage ref to exit M3 if necessary
	 * for host->device buffer, balanced put is done on buffer completion
	 * for device->host buffer, balanced put is after ringing the DB
	 */
	mhi_cntrl->runtime_get(mhi_cntrl);

	/* Assert dev_wake (to exit/prevent M1/M2)*/
	mhi_cntrl->wake_toggle(mhi_cntrl);

	if (mhi_chan->dir == DMA_TO_DEVICE)
		atomic_inc(&mhi_cntrl->pending_pkts);

	if (likely(MHI_DB_ACCESS_VALID(mhi_cntrl)))
		__mhi_ring_chan_db(mhi_cntrl, mhi_chan, false);

	if (dir == DMA_FROM_DEVICE)
		mhi_cntrl->runtime_put(mhi_cntrl);

	write_unlock(&mhi_chan->lock);
	read_unlock_irqrestore(&mhi_cntrl->pm_lock, flags);

	return 0;

err_unlock_chan:
	write_unlock(&mhi_chan->lock);
	read_unlock_irqrestore(&mhi_cntrl->pm_lock, flags);
	return ret;
}

int mhi_queue_skb(struct mhi_device *mhi_dev, enum dma_data_direction dir,
		  struct sk_buff *skb, size_t len, enum mhi_flags mflags)
{
	struct mhi_chan *mhi_chan = (dir == DMA_TO_DEVICE) ? mhi_dev->ul_chan :
							     mhi_dev->dl_chan;
	struct mhi_buf_info buf_info = { };

	buf_info.v_addr = skb->data;
	buf_info.cb_buf = skb;
	buf_info.len = len;

	if (unlikely(mhi_chan->pre_alloc))
		return -EINVAL;

	return mhi_queue(mhi_dev, &buf_info, dir, mflags);
}
EXPORT_SYMBOL_GPL(mhi_queue_skb);

static int __mhi_gen_tre(struct mhi_controller *mhi_cntrl,
			 struct mhi_chan *mhi_chan,
			 struct mhi_buf_info *info, enum mhi_flags flags)
{
	struct mhi_ring *buf_ring, *tre_ring;
	struct mhi_ring_element *mhi_tre;
	struct mhi_buf_info *buf_info;
	int eot, eob, chain, bei;
	int ret;

	lockdep_assert_held_write(&mhi_chan->lock);

	if (mhi_chan->ch_state != MHI_CH_STATE_ENABLED)
		return -ENODEV;

	buf_ring = &mhi_chan->buf_ring;
	tre_ring = &mhi_chan->tre_ring;

	if (unlikely(mhi_is_ring_full(mhi_cntrl, tre_ring)))
		return -EAGAIN;

	buf_info = buf_ring->wp;
	WARN_ON(buf_info->used);
	buf_info->pre_mapped = info->pre_mapped;
	if (info->pre_mapped)
		buf_info->p_addr = info->p_addr;
	else
		buf_info->v_addr = info->v_addr;
	buf_info->cb_buf = info->cb_buf;
	buf_info->wp = tre_ring->wp;
	buf_info->dir = mhi_chan->dir;
	buf_info->len = info->len;

	if (!info->pre_mapped) {
		ret = mhi_cntrl->map_single(mhi_cntrl, buf_info);
		if (ret)
			return ret;
	}

	eob = !!(flags & MHI_EOB);
	eot = !!(flags & MHI_EOT);
	chain = !!(flags & MHI_CHAIN);
	bei = !!(mhi_chan->intmod);

	mhi_tre = tre_ring->wp;
	mhi_tre->ptr = MHI_TRE_DATA_PTR(buf_info->p_addr);
	mhi_tre->dword[0] = MHI_TRE_DATA_DWORD0(info->len);
	mhi_tre->dword[1] = MHI_TRE_DATA_DWORD1(bei, eot, eob, chain);

	trace_mhi_gen_tre(mhi_cntrl, mhi_chan, mhi_tre);
	/* increment WP */
	mhi_add_ring_element(mhi_cntrl, tre_ring);
	mhi_add_ring_element(mhi_cntrl, buf_ring);

	return 0;
}

int mhi_gen_tre(struct mhi_controller *mhi_cntrl, struct mhi_chan *mhi_chan,
		struct mhi_buf_info *info, enum mhi_flags flags)
{
	int ret;

	/* Protect accesses for reading and incrementing WP */
	write_lock_bh(&mhi_chan->lock);
	ret = __mhi_gen_tre(mhi_cntrl, mhi_chan, info, flags);
	write_unlock_bh(&mhi_chan->lock);

	return ret;
}

int mhi_queue_buf(struct mhi_device *mhi_dev, enum dma_data_direction dir,
		  void *buf, size_t len, enum mhi_flags mflags)
{
	struct mhi_buf_info buf_info = { };

	buf_info.v_addr = buf;
	buf_info.cb_buf = buf;
	buf_info.len = len;

	return mhi_queue(mhi_dev, &buf_info, dir, mflags);
}
EXPORT_SYMBOL_GPL(mhi_queue_buf);

bool mhi_queue_is_full(struct mhi_device *mhi_dev, enum dma_data_direction dir)
{
	struct mhi_controller *mhi_cntrl = mhi_dev->mhi_cntrl;
	struct mhi_chan *mhi_chan = (dir == DMA_TO_DEVICE) ?
					mhi_dev->ul_chan : mhi_dev->dl_chan;
	struct mhi_ring *tre_ring = &mhi_chan->tre_ring;

	return mhi_is_ring_full(mhi_cntrl, tre_ring);
}
EXPORT_SYMBOL_GPL(mhi_queue_is_full);

int mhi_send_cmd(struct mhi_controller *mhi_cntrl,
		 struct mhi_chan *mhi_chan,
		 enum mhi_cmd_type cmd)
{
	struct mhi_ring_element *cmd_tre = NULL;
	struct mhi_cmd *mhi_cmd = &mhi_cntrl->mhi_cmd[PRIMARY_CMD_RING];
	struct mhi_ring *ring = &mhi_cmd->ring;
	struct device *dev = &mhi_cntrl->mhi_dev->dev;
	int chan = 0;

	if (mhi_chan)
		chan = mhi_chan->chan;

	spin_lock_bh(&mhi_cmd->lock);
	if (!get_nr_avail_ring_elements(mhi_cntrl, ring)) {
		spin_unlock_bh(&mhi_cmd->lock);
		return -ENOMEM;
	}

	/* prepare the cmd tre */
	cmd_tre = ring->wp;
	switch (cmd) {
	case MHI_CMD_RESET_CHAN:
		cmd_tre->ptr = MHI_TRE_CMD_RESET_PTR;
		cmd_tre->dword[0] = MHI_TRE_CMD_RESET_DWORD0;
		cmd_tre->dword[1] = MHI_TRE_CMD_RESET_DWORD1(chan);
		break;
	case MHI_CMD_STOP_CHAN:
		cmd_tre->ptr = MHI_TRE_CMD_STOP_PTR;
		cmd_tre->dword[0] = MHI_TRE_CMD_STOP_DWORD0;
		cmd_tre->dword[1] = MHI_TRE_CMD_STOP_DWORD1(chan);
		break;
	case MHI_CMD_START_CHAN:
		cmd_tre->ptr = MHI_TRE_CMD_START_PTR;
		cmd_tre->dword[0] = MHI_TRE_CMD_START_DWORD0;
		cmd_tre->dword[1] = MHI_TRE_CMD_START_DWORD1(chan);
		break;
	default:
		dev_err(dev, "Command not supported\n");
		break;
	}

	/* queue to hardware */
	mhi_add_ring_element(mhi_cntrl, ring);
	read_lock_bh(&mhi_cntrl->pm_lock);
	if (likely(MHI_DB_ACCESS_VALID(mhi_cntrl)))
		mhi_ring_cmd_db(mhi_cntrl, mhi_cmd);
	read_unlock_bh(&mhi_cntrl->pm_lock);
	spin_unlock_bh(&mhi_cmd->lock);

	return 0;
}

static int mhi_update_channel_state(struct mhi_controller *mhi_cntrl,
				    struct mhi_chan *mhi_chan,
				    enum mhi_ch_state_type to_state)
{
	struct device *dev = &mhi_chan->mhi_dev->dev;
	enum mhi_cmd_type cmd = MHI_CMD_NOP;
	int ret;

	trace_mhi_channel_command_start(mhi_cntrl, mhi_chan, to_state, TPS("Updating"));
	switch (to_state) {
	case MHI_CH_STATE_TYPE_RESET:
		write_lock_irq(&mhi_chan->lock);
		if (mhi_chan->ch_state != MHI_CH_STATE_STOP &&
		    mhi_chan->ch_state != MHI_CH_STATE_ENABLED &&
		    mhi_chan->ch_state != MHI_CH_STATE_SUSPENDED) {
			write_unlock_irq(&mhi_chan->lock);
			return -EINVAL;
		}
		mhi_chan->ch_state = MHI_CH_STATE_DISABLED;
		write_unlock_irq(&mhi_chan->lock);

		cmd = MHI_CMD_RESET_CHAN;
		break;
	case MHI_CH_STATE_TYPE_STOP:
		if (mhi_chan->ch_state != MHI_CH_STATE_ENABLED)
			return -EINVAL;

		cmd = MHI_CMD_STOP_CHAN;
		break;
	case MHI_CH_STATE_TYPE_START:
		if (mhi_chan->ch_state != MHI_CH_STATE_STOP &&
		    mhi_chan->ch_state != MHI_CH_STATE_DISABLED)
			return -EINVAL;

		cmd = MHI_CMD_START_CHAN;
		break;
	default:
		dev_err(dev, "%d: Channel state update to %s not allowed\n",
			mhi_chan->chan, TO_CH_STATE_TYPE_STR(to_state));
		return -EINVAL;
	}

	/* bring host and device out of suspended states */
	ret = mhi_device_get_sync(mhi_cntrl->mhi_dev);
	if (ret)
		return ret;
	mhi_cntrl->runtime_get(mhi_cntrl);

	/* Serialize rearming with publication of terminal link loss. */
	read_lock_irq(&mhi_cntrl->pm_lock);
	if (MHI_PM_IN_FATAL_STATE(mhi_cntrl->pm_state)) {
		read_unlock_irq(&mhi_cntrl->pm_lock);
		ret = -EIO;
		goto exit_channel_update;
	}
	reinit_completion(&mhi_chan->completion);
	read_unlock_irq(&mhi_cntrl->pm_lock);
	ret = mhi_send_cmd(mhi_cntrl, mhi_chan, cmd);
	if (ret) {
		dev_err(dev, "%d: Failed to send %s channel command\n",
			mhi_chan->chan, TO_CH_STATE_TYPE_STR(to_state));
		goto exit_channel_update;
	}

	ret = wait_for_completion_timeout(&mhi_chan->completion,
				       msecs_to_jiffies(mhi_cntrl->timeout_ms));
	if (!ret || mhi_chan->ccs != MHI_EV_CC_SUCCESS) {
		dev_err(dev,
			"%d: Failed to receive %s channel command completion\n",
			mhi_chan->chan, TO_CH_STATE_TYPE_STR(to_state));
		ret = -EIO;
		goto exit_channel_update;
	}

	ret = 0;

	if (to_state != MHI_CH_STATE_TYPE_RESET) {
		write_lock_irq(&mhi_chan->lock);
		mhi_chan->ch_state = (to_state == MHI_CH_STATE_TYPE_START) ?
				      MHI_CH_STATE_ENABLED : MHI_CH_STATE_STOP;
		write_unlock_irq(&mhi_chan->lock);
	}

	trace_mhi_channel_command_end(mhi_cntrl, mhi_chan, to_state, TPS("Updated"));
exit_channel_update:
	mhi_cntrl->runtime_put(mhi_cntrl);
	mhi_device_put(mhi_cntrl->mhi_dev);

	return ret;
}

static void mhi_unprepare_channel(struct mhi_controller *mhi_cntrl,
				  struct mhi_chan *mhi_chan)
{
	int ret;
	struct device *dev = &mhi_chan->mhi_dev->dev;

	mutex_lock(&mhi_chan->mutex);

	if (!(BIT(mhi_cntrl->ee) & mhi_chan->ee_mask)) {
		dev_dbg(dev, "Current EE: %s Required EE Mask: 0x%x\n",
			TO_MHI_EXEC_STR(mhi_cntrl->ee), mhi_chan->ee_mask);
		goto exit_unprepare_channel;
	}

	if (psyche_is_modem(mhi_cntrl) &&
	    (MHI_PM_IN_FATAL_STATE(READ_ONCE(mhi_cntrl->pm_state)) ||
	     psyche_pcie2_link_state() == PSYCHE_PCIE_LINK_DOWN))
		goto exit_unprepare_channel;

	/* no more processing events for this channel */
	ret = mhi_update_channel_state(mhi_cntrl, mhi_chan,
				       MHI_CH_STATE_TYPE_RESET);
	if (ret)
		dev_err(dev, "%d: Failed to reset channel, still resetting\n",
			mhi_chan->chan);

exit_unprepare_channel:
	write_lock_irq(&mhi_chan->lock);
	mhi_chan->ch_state = MHI_CH_STATE_DISABLED;
	write_unlock_irq(&mhi_chan->lock);

	if (!mhi_chan->offload_ch) {
		mhi_reset_chan(mhi_cntrl, mhi_chan);
		mhi_deinit_chan_ctxt(mhi_cntrl, mhi_chan);
	}
	dev_dbg(dev, "%d: successfully reset\n", mhi_chan->chan);

	mutex_unlock(&mhi_chan->mutex);
}

static int mhi_prepare_channel(struct mhi_controller *mhi_cntrl,
			struct mhi_chan *mhi_chan, unsigned int flags)
{
	int ret = 0;
	struct device *dev = &mhi_chan->mhi_dev->dev;

	if (!(BIT(mhi_cntrl->ee) & mhi_chan->ee_mask)) {
		dev_err(dev, "Current EE: %s Required EE Mask: 0x%x\n",
			TO_MHI_EXEC_STR(mhi_cntrl->ee), mhi_chan->ee_mask);
		return -ENOTCONN;
	}

	mutex_lock(&mhi_chan->mutex);

	/* Check of client manages channel context for offload channels */
	if (!mhi_chan->offload_ch) {
		if (mhi_chan->ch_state == MHI_CH_STATE_ENABLED || mhi_chan->tre_ring.base ||
		    mhi_chan->buf_ring.base || mhi_chan->tre_ring.ctxt_wp) {
			ret = -EBUSY;
			goto error_init_chan;
		}
		ret = mhi_init_chan_ctxt(mhi_cntrl, mhi_chan);
		if (ret)
			goto error_init_chan;
	}

	ret = mhi_update_channel_state(mhi_cntrl, mhi_chan,
				       MHI_CH_STATE_TYPE_START);
	if (ret)
		goto error_pm_state;

	if (mhi_chan->dir == DMA_FROM_DEVICE)
		mhi_chan->pre_alloc = !!(flags & MHI_CH_INBOUND_ALLOC_BUFS);

	/* Pre-allocate buffer for xfer ring */
	if (mhi_chan->pre_alloc) {
		int nr_el = get_nr_avail_ring_elements(mhi_cntrl,
						       &mhi_chan->tre_ring);
		size_t len = mhi_cntrl->buffer_len;

		while (nr_el--) {
			void *buf;
			struct mhi_buf_info info = { };

			buf = kmalloc(len, GFP_KERNEL);
			if (!buf) {
				ret = -ENOMEM;
				goto error_pre_alloc;
			}

			/* Prepare transfer descriptors */
			info.v_addr = buf;
			info.cb_buf = buf;
			info.len = len;
			ret = mhi_gen_tre(mhi_cntrl, mhi_chan, &info, MHI_EOT);
			if (ret) {
				kfree(buf);
				goto error_pre_alloc;
			}
		}

		read_lock_bh(&mhi_cntrl->pm_lock);
		if (MHI_DB_ACCESS_VALID(mhi_cntrl)) {
			read_lock_irq(&mhi_chan->lock);
			__mhi_ring_chan_db(mhi_cntrl, mhi_chan, false);
			read_unlock_irq(&mhi_chan->lock);
		}
		read_unlock_bh(&mhi_cntrl->pm_lock);
	}

	mutex_unlock(&mhi_chan->mutex);

	return 0;

error_pm_state:
	if (!mhi_chan->offload_ch)
		mhi_deinit_chan_ctxt(mhi_cntrl, mhi_chan);

error_init_chan:
	mutex_unlock(&mhi_chan->mutex);

	return ret;

error_pre_alloc:
	mutex_unlock(&mhi_chan->mutex);
	mhi_unprepare_channel(mhi_cntrl, mhi_chan);

	return ret;
}

static void mhi_mark_stale_events(struct mhi_controller *mhi_cntrl,
				  struct mhi_event *mhi_event,
				  struct mhi_event_ctxt *er_ctxt,
				  int chan)

{
	struct mhi_ring_element *dev_rp, *local_rp;
	struct mhi_ring *ev_ring;
	struct device *dev = &mhi_cntrl->mhi_dev->dev;
	unsigned long flags;
	dma_addr_t ptr;

	dev_dbg(dev, "Marking all events for chan: %d as stale\n", chan);

	ev_ring = &mhi_event->ring;

	/* mark all stale events related to channel as STALE event */
	spin_lock_irqsave(&mhi_event->lock, flags);

	ptr = le64_to_cpu(er_ctxt->rp);
	if (!is_valid_ring_ptr(ev_ring, ptr)) {
		dev_err(&mhi_cntrl->mhi_dev->dev,
			"Event ring rp points outside of the event ring\n");
		dev_rp = ev_ring->rp;
	} else {
		dev_rp = mhi_to_virtual(ev_ring, ptr);
	}

	local_rp = ev_ring->rp;
	while (dev_rp != local_rp) {
		if (MHI_TRE_GET_EV_TYPE(local_rp) == MHI_PKT_TYPE_TX_EVENT &&
		    chan == MHI_TRE_GET_EV_CHID(local_rp))
			local_rp->dword[1] = MHI_TRE_EV_DWORD1(chan,
					MHI_PKT_TYPE_STALE_EVENT);
		local_rp++;
		if (local_rp == (ev_ring->base + ev_ring->len))
			local_rp = ev_ring->base;
	}

	dev_dbg(dev, "Finished marking events as stale events\n");
	spin_unlock_irqrestore(&mhi_event->lock, flags);
}

static void mhi_reset_data_chan(struct mhi_controller *mhi_cntrl,
				struct mhi_chan *mhi_chan)
{
	struct mhi_ring *buf_ring, *tre_ring;
	struct mhi_result result;

	/* Reset any pending buffers */
	buf_ring = &mhi_chan->buf_ring;
	tre_ring = &mhi_chan->tre_ring;
	result.transaction_status = -ENOTCONN;
	result.bytes_xferd = 0;
	while (tre_ring->rp != tre_ring->wp) {
		struct mhi_buf_info *buf_info = buf_ring->rp;

		if (mhi_chan->dir == DMA_TO_DEVICE) {
			atomic_dec(&mhi_cntrl->pending_pkts);
			/* Release the reference got from mhi_queue() */
			mhi_cntrl->runtime_put(mhi_cntrl);
		}

		if (!buf_info->pre_mapped)
			mhi_cntrl->unmap_single(mhi_cntrl, buf_info);

		mhi_del_ring_element(mhi_cntrl, buf_ring);
		mhi_del_ring_element(mhi_cntrl, tre_ring);

		if (mhi_chan->pre_alloc) {
			kfree(buf_info->cb_buf);
		} else {
			result.buf_addr = buf_info->cb_buf;
			mhi_chan->xfer_cb(mhi_chan->mhi_dev, &result);
		}
	}
}

void mhi_reset_chan(struct mhi_controller *mhi_cntrl, struct mhi_chan *mhi_chan)
{
	struct mhi_event *mhi_event;
	struct mhi_event_ctxt *er_ctxt;
	int chan = mhi_chan->chan;

	/* Nothing to reset, client doesn't queue buffers */
	if (mhi_chan->offload_ch)
		return;

	read_lock_bh(&mhi_cntrl->pm_lock);
#if IS_BUILTIN(CONFIG_MHI_BUS) && IS_BUILTIN(CONFIG_PCIE_QCOM)
	psyche_efs_reset(mhi_cntrl, mhi_chan->chan);
#endif
	mhi_event = &mhi_cntrl->mhi_event[mhi_chan->er_index];
	er_ctxt = &mhi_cntrl->mhi_ctxt->er_ctxt[mhi_chan->er_index];

	mhi_mark_stale_events(mhi_cntrl, mhi_event, er_ctxt, chan);

	mhi_reset_data_chan(mhi_cntrl, mhi_chan);

	read_unlock_bh(&mhi_cntrl->pm_lock);
}

static int __mhi_prepare_for_transfer(struct mhi_device *mhi_dev, unsigned int flags)
{
	int ret, dir;
	struct mhi_controller *mhi_cntrl = mhi_dev->mhi_cntrl;
	struct mhi_chan *mhi_chan;

	for (dir = 0; dir < 2; dir++) {
		mhi_chan = dir ? mhi_dev->dl_chan : mhi_dev->ul_chan;
		if (!mhi_chan)
			continue;

		ret = mhi_prepare_channel(mhi_cntrl, mhi_chan, flags);
		if (ret)
			goto error_open_chan;
	}

	return 0;

error_open_chan:
	for (--dir; dir >= 0; dir--) {
		mhi_chan = dir ? mhi_dev->dl_chan : mhi_dev->ul_chan;
		if (!mhi_chan)
			continue;

		mhi_unprepare_channel(mhi_cntrl, mhi_chan);
	}

	return ret;
}

int mhi_prepare_for_transfer(struct mhi_device *mhi_dev)
{
	return __mhi_prepare_for_transfer(mhi_dev, 0);
}
EXPORT_SYMBOL_GPL(mhi_prepare_for_transfer);

int mhi_prepare_for_transfer_autoqueue(struct mhi_device *mhi_dev)
{
	return __mhi_prepare_for_transfer(mhi_dev, MHI_CH_INBOUND_ALLOC_BUFS);
}
EXPORT_SYMBOL_GPL(mhi_prepare_for_transfer_autoqueue);

void mhi_unprepare_from_transfer(struct mhi_device *mhi_dev)
{
	struct mhi_controller *mhi_cntrl = mhi_dev->mhi_cntrl;
	struct mhi_chan *mhi_chan;
	int dir;

	for (dir = 0; dir < 2; dir++) {
		mhi_chan = dir ? mhi_dev->ul_chan : mhi_dev->dl_chan;
		if (!mhi_chan)
			continue;

		mhi_unprepare_channel(mhi_cntrl, mhi_chan);
	}
}
EXPORT_SYMBOL_GPL(mhi_unprepare_from_transfer);

int mhi_get_channel_doorbell_offset(struct mhi_controller *mhi_cntrl, u32 *chdb_offset)
{
	struct device *dev = &mhi_cntrl->mhi_dev->dev;
	void __iomem *base = mhi_cntrl->regs;
	int ret;

	ret = mhi_read_reg(mhi_cntrl, base, CHDBOFF, chdb_offset);
	if (ret) {
		dev_err(dev, "Unable to read CHDBOFF register\n");
		return -EIO;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(mhi_get_channel_doorbell_offset);
