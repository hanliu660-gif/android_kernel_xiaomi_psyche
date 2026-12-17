// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2014 Red Hat
 * Author: Rob Clark <robdclark@gmail.com>
 */

#include <linux/of.h>
#include <drm/drm_atomic_uapi.h>
#include <drm/drm_blend.h>
#include <drm/drm_self_refresh_helper.h>
#include <drm/drm_vblank.h>

#include "msm_atomic_trace.h"
#include "msm_drv.h"
#include "msm_gem.h"
#include "msm_kms.h"

#if IS_ENABLED(CONFIG_DRM_MSM_DPU)
extern bool psyche_dpu_seamless_fps_ready(void);
extern void psyche_dpu_crtc_set_seamless_fps(struct drm_crtc *crtc,
					     struct drm_crtc_state *state, u32 fps);
extern u32 psyche_dpu_crtc_get_seamless_fps(struct drm_crtc *crtc,
					    struct drm_crtc_state *state);
#else
static inline bool psyche_dpu_seamless_fps_ready(void) { return false; }
static inline void psyche_dpu_crtc_set_seamless_fps(struct drm_crtc *crtc,
						    struct drm_crtc_state *state,
						    u32 fps) {}
static inline u32 psyche_dpu_crtc_get_seamless_fps(struct drm_crtc *crtc,
						   struct drm_crtc_state *state) { return 0; }
#endif

static u32 psyche_normalize_fps(const struct drm_display_mode *mode)
{
	int vrefresh = drm_mode_vrefresh(mode);

	if (vrefresh >= 115 && vrefresh <= 125)
		return 120;
	if (vrefresh >= 85 && vrefresh <= 95)
		return 90;
	if (vrefresh >= 55 && vrefresh <= 65)
		return 60;
	return 0;
}

/*
 * Helpers to control vblanks while we flush.. basically just to ensure
 * that vblank accounting is switched on, so we get valid seqn/timestamp
 * on pageflip events (if requested)
 */

static void vblank_get(struct msm_kms *kms, unsigned crtc_mask)
{
	struct drm_crtc *crtc;

	for_each_crtc_mask(kms->dev, crtc, crtc_mask) {
		if (!crtc->state->active)
			continue;
		drm_crtc_vblank_get(crtc);
	}
}

static void vblank_put(struct msm_kms *kms, unsigned crtc_mask)
{
	struct drm_crtc *crtc;

	for_each_crtc_mask(kms->dev, crtc, crtc_mask) {
		if (!crtc->state->active)
			continue;
		drm_crtc_vblank_put(crtc);
	}
}

static void lock_crtcs(struct msm_kms *kms, unsigned int crtc_mask)
{
	int crtc_index;
	struct drm_crtc *crtc;

	for_each_crtc_mask(kms->dev, crtc, crtc_mask) {
		crtc_index = drm_crtc_index(crtc);
		mutex_lock_nested(&kms->commit_lock[crtc_index], crtc_index);
	}
}

static void unlock_crtcs(struct msm_kms *kms, unsigned int crtc_mask)
{
	struct drm_crtc *crtc;

	for_each_crtc_mask_reverse(kms->dev, crtc, crtc_mask)
		mutex_unlock(&kms->commit_lock[drm_crtc_index(crtc)]);
}

static void msm_atomic_async_commit(struct msm_kms *kms, int crtc_idx)
{
	unsigned crtc_mask = BIT(crtc_idx);

	trace_msm_atomic_async_commit_start(crtc_mask);

	lock_crtcs(kms, crtc_mask);

	if (!(kms->pending_crtc_mask & crtc_mask)) {
		unlock_crtcs(kms, crtc_mask);
		goto out;
	}

	kms->pending_crtc_mask &= ~crtc_mask;

	kms->funcs->enable_commit(kms);

	vblank_get(kms, crtc_mask);

	/*
	 * Flush hardware updates:
	 */
	trace_msm_atomic_flush_commit(crtc_mask);
	kms->funcs->flush_commit(kms, crtc_mask);

	/*
	 * Wait for flush to complete:
	 */
	trace_msm_atomic_wait_flush_start(crtc_mask);
	kms->funcs->wait_flush(kms, crtc_mask);
	trace_msm_atomic_wait_flush_finish(crtc_mask);

	vblank_put(kms, crtc_mask);

	kms->funcs->complete_commit(kms, crtc_mask);
	unlock_crtcs(kms, crtc_mask);
	kms->funcs->disable_commit(kms);

out:
	trace_msm_atomic_async_commit_finish(crtc_mask);
}

static void msm_atomic_pending_work(struct kthread_work *work)
{
	struct msm_pending_timer *timer = container_of(work,
			struct msm_pending_timer, work.work);

	msm_atomic_async_commit(timer->kms, timer->crtc_idx);
}

int msm_atomic_init_pending_timer(struct msm_pending_timer *timer,
		struct msm_kms *kms, int crtc_idx)
{
	timer->kms = kms;
	timer->crtc_idx = crtc_idx;

	timer->worker = kthread_run_worker(0, "atomic-worker-%d", crtc_idx);
	if (IS_ERR(timer->worker)) {
		int ret = PTR_ERR(timer->worker);
		timer->worker = NULL;
		return ret;
	}
	sched_set_fifo(timer->worker->task);

	msm_hrtimer_work_init(&timer->work, timer->worker,
			      msm_atomic_pending_work,
			      CLOCK_MONOTONIC, HRTIMER_MODE_ABS);

	return 0;
}

void msm_atomic_destroy_pending_timer(struct msm_pending_timer *timer)
{
	if (timer->worker)
		kthread_destroy_worker(timer->worker);
}

static bool can_do_async(struct drm_atomic_state *state,
		struct drm_crtc **async_crtc)
{
	struct drm_connector_state *connector_state;
	struct drm_connector *connector;
	struct drm_crtc_state *crtc_state;
	struct drm_crtc *crtc;
	int i, num_crtcs = 0;

	if (!(state->legacy_cursor_update || state->async_update))
		return false;

	/* any connector change, means slow path: */
	for_each_new_connector_in_state(state, connector, connector_state, i)
		return false;

	for_each_new_crtc_in_state(state, crtc, crtc_state, i) {
		if (drm_atomic_crtc_needs_modeset(crtc_state))
			return false;
		if (psyche_dpu_crtc_get_seamless_fps(crtc, crtc_state))
			return false;
		if (!crtc_state->active)
			return false;
		if (++num_crtcs > 1)
			return false;
		*async_crtc = crtc;
	}

	return true;
}

/* Get bitmask of crtcs that will need to be flushed.  The bitmask
 * can be used with for_each_crtc_mask() iterator, to iterate
 * effected crtcs without needing to preserve the atomic state.
 */
static unsigned get_crtc_mask(struct drm_atomic_state *state)
{
	struct drm_crtc_state *crtc_state;
	struct drm_crtc *crtc;
	unsigned i, mask = 0;

	for_each_new_crtc_in_state(state, crtc, crtc_state, i)
		mask |= drm_crtc_mask(crtc);

	return mask;
}

int msm_atomic_check(struct drm_device *dev, struct drm_atomic_state *state)
{
	struct msm_drm_private *priv = dev->dev_private;
	struct msm_kms *kms = priv->kms;
	struct drm_crtc_state *old_crtc_state, *new_crtc_state;
	struct drm_crtc *crtc;
	int i, ret = 0;

	/*
	 * FIXME: stop setting allow_modeset and move this check to the DPU
	 * driver.
	 */
	for_each_oldnew_crtc_in_state(state, crtc, old_crtc_state,
				      new_crtc_state, i) {
		if ((old_crtc_state->ctm && !new_crtc_state->ctm) ||
		    (!old_crtc_state->ctm && new_crtc_state->ctm)) {
			new_crtc_state->mode_changed = true;
			state->allow_modeset = true;
		}
	}

	if (kms && kms->funcs && kms->funcs->check_mode_changed)
		ret = kms->funcs->check_mode_changed(kms, state);
	if (ret)
		return ret;

	if (!of_machine_is_compatible("xiaomi,psyche"))
		return drm_atomic_helper_check(dev, state);

	{
		unsigned int force_modeset_mask = 0;
		struct drm_framebuffer *splash_fb = READ_ONCE(psyche_boot_splash_fb);

		/*
		 * Seamless 0ms boot splash handoff: on the first userspace atomic
		 * commit that attaches an overlay/HWC plane to a CRTC still scanning
		 * out the kernel fbdev MI splash on crtc->primary, detach crtc->primary
		 * in the exact same VSYNC commit so no black blanking frame is sent.
		 */
		if (current->mm && splash_fb) {
			struct drm_plane *plane;
			struct drm_plane_state *pstate;
			int pi;

			for_each_new_plane_in_state(state, plane, pstate, pi) {
				struct drm_crtc *p_crtc = pstate->crtc;
				struct drm_plane *prim;
				struct drm_plane_state *prim_state;
				struct drm_crtc_state *cstate;

				if (!p_crtc || !pstate->fb || pstate->fb == splash_fb)
					continue;
				prim = p_crtc->primary;
				if (!prim || plane == prim)
					continue;
				if (!prim->state || prim->state->fb != splash_fb)
					continue;
				if (drm_atomic_get_new_plane_state(state, prim))
					continue;
				prim_state = drm_atomic_get_plane_state(state, prim);
				if (IS_ERR(prim_state))
					return PTR_ERR(prim_state);
				cstate = drm_atomic_get_crtc_state(state, p_crtc);
				if (IS_ERR(cstate))
					return PTR_ERR(cstate);
				ret = drm_atomic_set_crtc_for_plane(prim_state, NULL);
				if (ret)
					return ret;
				drm_atomic_set_fb_for_plane(prim_state, NULL);
				cstate->planes_changed = true;
				dev_info_once(dev->dev,
					      "psyche atomic handoff: detaching fbdev MI splash plane on first userspace frame\n");
			}
		}

		for_each_new_crtc_in_state(state, crtc, new_crtc_state, i) {
			if (new_crtc_state->mode_changed)
				force_modeset_mask |= drm_crtc_mask(crtc);
		}

		ret = drm_atomic_helper_check_modeset(dev, state);
		if (ret)
			return ret;

		if (psyche_dpu_seamless_fps_ready() && is_power_of_2(get_crtc_mask(state))) {
			for_each_oldnew_crtc_in_state(state, crtc, old_crtc_state,
						      new_crtc_state, i) {
				u32 old_fps, new_fps, applied_fps;
				unsigned long flags;

				if (force_modeset_mask & drm_crtc_mask(crtc))
					continue;
				if (!old_crtc_state->enable || !old_crtc_state->active ||
				    !new_crtc_state->enable || !new_crtc_state->active)
					continue;
				if (old_crtc_state->self_refresh_active ||
				    new_crtc_state->self_refresh_active ||
				    hweight32(new_crtc_state->encoder_mask) != 1 ||
				    new_crtc_state->active_changed ||
				    new_crtc_state->connectors_changed ||
				    old_crtc_state->encoder_mask != new_crtc_state->encoder_mask)
					continue;
				if (old_crtc_state->mode.hdisplay != 1080 ||
				    old_crtc_state->mode.vdisplay != 2400 ||
				    new_crtc_state->mode.hdisplay != 1080 ||
				    new_crtc_state->mode.vdisplay != 2400)
					continue;
				old_fps = psyche_normalize_fps(&old_crtc_state->mode);
				new_fps = psyche_normalize_fps(&new_crtc_state->mode);
				if (!old_fps || !new_fps ||
				    drm_mode_vrefresh(&new_crtc_state->adjusted_mode) != new_fps)
					continue;

				/* Nonblocking tails can run without crtc->mutex. */
				spin_lock_irqsave(&dev->vblank_time_lock, flags);
				applied_fps = psyche_normalize_fps(&crtc->hwmode);
				spin_unlock_irqrestore(&dev->vblank_time_lock, flags);

				/* Retry failed switches even on a plain page flip. */
				if (old_fps == new_fps && (!applied_fps || applied_fps == new_fps))
					continue;

				/*
				 * Same 1080x2400 DSC 1.1Gbps command-mode link: perform an
				 * in-place MIPI DCS timing switch without tearing down the
				 * OLED panel, DSI PHY/PLL, or touchscreen.
				 */
				psyche_dpu_crtc_set_seamless_fps(crtc, new_crtc_state, new_fps);
				new_crtc_state->mode_changed = false;
			}
		}

		if (dev->mode_config.normalize_zpos) {
			ret = drm_atomic_normalize_zpos(dev, state);
			if (ret)
				return ret;
		}

		ret = drm_atomic_helper_check_planes(dev, state);
		if (ret)
			return ret;

		if (state->legacy_cursor_update)
			state->async_update = !drm_atomic_helper_async_check(dev, state);

		drm_self_refresh_helper_alter_state(state);
		return 0;
	}
}

static void msm_commit_modeset_disables(struct drm_atomic_state *state, unsigned int mask)
{
	struct drm_device *dev = state->dev;
	struct drm_crtc_state *new_state;
	struct drm_crtc *crtc;
	int i;

	/*
	 * For a seamless commit nothing needs disabling or reprogramming here.
	 * The generic helper would publish the requested timestamps even on
	 * failure, and overwrite the locked timestamp update on success.
	 */
	if (is_power_of_2(mask)) {
		for_each_new_crtc_in_state(state, crtc, new_state, i) {
			struct drm_display_mode applied;

			if (!psyche_dpu_crtc_get_seamless_fps(crtc, new_state) ||
			    drm_atomic_crtc_needs_modeset(new_state))
				break;

			applied = crtc->mode;
			drm_atomic_helper_update_legacy_modeset_state(dev, state);
			crtc->mode = applied;
			return;
		}
	}

	drm_atomic_helper_commit_modeset_disables(dev, state);
}

void msm_atomic_commit_tail(struct drm_atomic_state *state)
{
	struct drm_device *dev = state->dev;
	struct msm_drm_private *priv = dev->dev_private;
	struct msm_kms *kms = priv->kms;
	struct drm_crtc *async_crtc = NULL;
	unsigned crtc_mask = get_crtc_mask(state);
	bool async = can_do_async(state, &async_crtc);

	trace_msm_atomic_commit_tail_start(async, crtc_mask);

	kms->funcs->enable_commit(kms);

	/*
	 * Ensure any previous (potentially async) commit has
	 * completed:
	 */
	lock_crtcs(kms, crtc_mask);
	trace_msm_atomic_wait_flush_start(crtc_mask);
	kms->funcs->wait_flush(kms, crtc_mask);
	trace_msm_atomic_wait_flush_finish(crtc_mask);

	atomic_set(&kms->fault_snapshot_capture, 0);

	/*
	 * Now that there is no in-progress flush, prepare the
	 * current update:
	 */
	if (kms->funcs->prepare_commit)
		kms->funcs->prepare_commit(kms, state);

	/*
	 * Push atomic updates down to hardware:
	 */
	msm_commit_modeset_disables(state, crtc_mask);
	drm_atomic_helper_commit_planes(dev, state, 0);
	drm_atomic_helper_commit_modeset_enables(dev, state);

	if (async) {
		struct msm_pending_timer *timer =
			&kms->pending_timers[drm_crtc_index(async_crtc)];

		/* async updates are limited to single-crtc updates: */
		WARN_ON(crtc_mask != drm_crtc_mask(async_crtc));

		/*
		 * Start timer if we don't already have an update pending
		 * on this crtc:
		 */
		if (!(kms->pending_crtc_mask & crtc_mask)) {
			ktime_t vsync_time, wakeup_time;

			kms->pending_crtc_mask |= crtc_mask;

			if (drm_crtc_next_vblank_start(async_crtc, &vsync_time))
				goto fallback;

			wakeup_time = ktime_sub(vsync_time, ms_to_ktime(1));

			msm_hrtimer_queue_work(&timer->work, wakeup_time,
					HRTIMER_MODE_ABS);
		}

		kms->funcs->disable_commit(kms);
		unlock_crtcs(kms, crtc_mask);
		/*
		 * At this point, from drm core's perspective, we
		 * are done with the atomic update, so we can just
		 * go ahead and signal that it is done:
		 */
		drm_atomic_helper_commit_hw_done(state);
		drm_atomic_helper_cleanup_planes(dev, state);

		trace_msm_atomic_commit_tail_finish(async, crtc_mask);

		return;
	}

fallback:
	/*
	 * If there is any async flush pending on updated crtcs, fold
	 * them into the current flush.
	 */
	kms->pending_crtc_mask &= ~crtc_mask;

	vblank_get(kms, crtc_mask);

	/*
	 * Flush hardware updates:
	 */
	trace_msm_atomic_flush_commit(crtc_mask);
	kms->funcs->flush_commit(kms, crtc_mask);
	unlock_crtcs(kms, crtc_mask);
	/*
	 * Wait for flush to complete:
	 */
	trace_msm_atomic_wait_flush_start(crtc_mask);
	kms->funcs->wait_flush(kms, crtc_mask);
	trace_msm_atomic_wait_flush_finish(crtc_mask);

	vblank_put(kms, crtc_mask);

	lock_crtcs(kms, crtc_mask);
	kms->funcs->complete_commit(kms, crtc_mask);
	unlock_crtcs(kms, crtc_mask);
	kms->funcs->disable_commit(kms);

	drm_atomic_helper_commit_hw_done(state);
	drm_atomic_helper_cleanup_planes(dev, state);

	trace_msm_atomic_commit_tail_finish(async, crtc_mask);
}
