// SPDX-License-Identifier: BSD-3-Clause-Clear
/*
 * Copyright (c) 2020 The Linux Foundation. All rights reserved.
 * Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/delay.h>
#include <linux/moduleparam.h>
#include <linux/of.h>

#include "mac.h"

#include <net/mac80211.h>
#include "core.h"
#include "hif.h"
#include "pcic.h"
#include "debug.h"
#include "wmi.h"
#include "wow.h"
#include "dp_rx.h"

/* This tree groups WoW pattern commands under WMI debug. */
#define ATH11K_DBG_WOW ATH11K_DBG_WMI

static bool ath11k_wow_data_only_pattern;
module_param_named(wow_data_only_pattern, ath11k_wow_data_only_pattern, bool, 0644);
MODULE_PARM_DESC(wow_data_only_pattern, "Restrict Psyche native Wi-Fi unicast wake to data frames");

static bool ath11k_wow_drv_en = true;
module_param_named(wow_drv_en, ath11k_wow_drv_en, bool, 0644);
MODULE_PARM_DESC(wow_drv_en,
		 "Enable Psyche QCA6390 Connected WoW + DRV fast-suspend");

static bool ath11k_psyche_wow_drv(struct ath11k_base *ab)
{
	return ab->hw_rev == ATH11K_HW_QCA6390_HW20 &&
	       of_machine_is_compatible("xiaomi,psyche");
}

static const struct wiphy_wowlan_support ath11k_wowlan_support = {
	.flags = WIPHY_WOWLAN_DISCONNECT |
		 WIPHY_WOWLAN_MAGIC_PKT |
		 WIPHY_WOWLAN_SUPPORTS_GTK_REKEY |
		 WIPHY_WOWLAN_GTK_REKEY_FAILURE,
	.pattern_min_len = WOW_MIN_PATTERN_SIZE,
	.pattern_max_len = WOW_MAX_PATTERN_SIZE,
	.max_pkt_offset = WOW_MAX_PKT_OFFSET,
};

int ath11k_wow_enable(struct ath11k_base *ab)
{
	struct ath11k *ar = ath11k_ab_to_ar(ab, 0);
	int i, ret;

	clear_bit(ATH11K_FLAG_HTC_SUSPEND_COMPLETE, &ab->dev_flags);

	for (i = 0; i < ATH11K_WOW_RETRY_NUM; i++) {
		reinit_completion(&ab->htc_suspend);

		ret = ath11k_wmi_wow_enable(ar);
		if (ret) {
			ath11k_warn(ab, "failed to issue wow enable: %d\n", ret);
			return ret;
		}

		ret = wait_for_completion_timeout(&ab->htc_suspend, 3 * HZ);
		if (ret == 0) {
			ath11k_warn(ab,
				    "timed out while waiting for htc suspend completion\n");
			return -ETIMEDOUT;
		}

		if (test_bit(ATH11K_FLAG_HTC_SUSPEND_COMPLETE, &ab->dev_flags))
			/* success, suspend complete received */
			return 0;

		ath11k_warn(ab, "htc suspend not complete, retrying (try %d)\n",
			    i);
		msleep(ATH11K_WOW_RETRY_WAIT_MS);
	}

	ath11k_warn(ab, "htc suspend not complete, failing after %d tries\n", i);

	return -ETIMEDOUT;
}

static int __ath11k_wow_wakeup(struct ath11k_base *ab, bool reinit)
{
	struct ath11k *ar = ath11k_ab_to_ar(ab, 0);
	int ret;

	/* In the case of WCN6750, WoW wakeup is done
	 * by sending SMP2P power save exit message
	 * to the target processor.
	 */
	if (ab->hw_params.smp2p_wow_exit)
		return 0;

	if (reinit)
		reinit_completion(&ab->wow.wakeup_completed);

	ret = ath11k_wmi_wow_host_wakeup_ind(ar);
	if (ret) {
		ath11k_warn(ab, "failed to send wow wakeup indication: %d\n",
			    ret);
		return ret;
	}

	ret = wait_for_completion_timeout(&ab->wow.wakeup_completed, 3 * HZ);
	if (ret == 0) {
		ath11k_warn(ab, "timed out while waiting for wow wakeup completion\n");
		return -ETIMEDOUT;
	}

	return 0;
}

int ath11k_wow_wakeup(struct ath11k_base *ab)
{
	return __ath11k_wow_wakeup(ab, true);
}

static int ath11k_wow_vif_cleanup(struct ath11k_vif *arvif)
{
	struct ath11k *ar = arvif->ar;
	int i, ret;

	for (i = 0; i < WOW_EVENT_MAX; i++) {
		ret = ath11k_wmi_wow_add_wakeup_event(ar, arvif->vdev_id, i, 0);
		if (ret) {
			ath11k_warn(ar->ab, "failed to issue wow wakeup for event %s on vdev %i: %d\n",
				    wow_wakeup_event(i), arvif->vdev_id, ret);
			return ret;
		}
	}

	for (i = 0; i < ar->wow.max_num_patterns; i++) {
		ret = ath11k_wmi_wow_del_pattern(ar, arvif->vdev_id, i);
		if (ret) {
			ath11k_warn(ar->ab, "failed to delete wow pattern %d for vdev %i: %d\n",
				    i, arvif->vdev_id, ret);
			return ret;
		}
	}

	return 0;
}

static int ath11k_wow_cleanup(struct ath11k *ar)
{
	struct ath11k_vif *arvif;
	int ret;

	lockdep_assert_held(&ar->conf_mutex);

	list_for_each_entry(arvif, &ar->arvifs, list) {
		ret = ath11k_wow_vif_cleanup(arvif);
		if (ret) {
			ath11k_warn(ar->ab, "failed to clean wow wakeups on vdev %i: %d\n",
				    arvif->vdev_id, ret);
			return ret;
		}
	}

	return 0;
}

/* Convert a 802.3 format to a 802.11 format.
 *         +------------+-----------+--------+----------------+
 * 802.3:  |dest mac(6B)|src mac(6B)|type(2B)|     body...    |
 *         +------------+-----------+--------+----------------+
 *                |__         |_______    |____________  |________
 *                   |                |                |          |
 *         +--+------------+----+-----------+---------------+-----------+
 * 802.11: |4B|dest mac(6B)| 6B |src mac(6B)|  8B  |type(2B)|  body...  |
 *         +--+------------+----+-----------+---------------+-----------+
 */
/* clang stack usage explodes if this is inlined */
static noinline_for_stack
void ath11k_wow_convert_8023_to_80211(struct cfg80211_pkt_pattern *new,
				      const struct cfg80211_pkt_pattern *old)
{
	u8 hdr_8023_pattern[ETH_HLEN] = {};
	u8 hdr_8023_bit_mask[ETH_HLEN] = {};
	u8 hdr_80211_pattern[WOW_HDR_LEN] = {};
	u8 hdr_80211_bit_mask[WOW_HDR_LEN] = {};
	u8 bytemask[WOW_MAX_PATTERN_SIZE] = {};

	int total_len = old->pkt_offset + old->pattern_len;
	int hdr_80211_end_offset;

	struct ieee80211_hdr_3addr *new_hdr_pattern =
		(struct ieee80211_hdr_3addr *)hdr_80211_pattern;
	struct ieee80211_hdr_3addr *new_hdr_mask =
		(struct ieee80211_hdr_3addr *)hdr_80211_bit_mask;
	struct ethhdr *old_hdr_pattern = (struct ethhdr *)hdr_8023_pattern;
	struct ethhdr *old_hdr_mask = (struct ethhdr *)hdr_8023_bit_mask;
	int hdr_len = sizeof(*new_hdr_pattern);

	struct rfc1042_hdr *new_rfc_pattern =
		(struct rfc1042_hdr *)(hdr_80211_pattern + hdr_len);
	struct rfc1042_hdr *new_rfc_mask =
		(struct rfc1042_hdr *)(hdr_80211_bit_mask + hdr_len);
	int rfc_len = sizeof(*new_rfc_pattern);
	int i;

	/* convert bitmask to bytemask */
	for (i = 0; i < old->pattern_len; i++)
		if (old->mask[i / 8] & BIT(i % 8))
			bytemask[i] = 0xff;

	memcpy(hdr_8023_pattern + old->pkt_offset,
	       old->pattern, ETH_HLEN - old->pkt_offset);
	memcpy(hdr_8023_bit_mask + old->pkt_offset,
	       bytemask, ETH_HLEN - old->pkt_offset);

	/* Copy destination address */
	memcpy(new_hdr_pattern->addr1, old_hdr_pattern->h_dest, ETH_ALEN);
	memcpy(new_hdr_mask->addr1, old_hdr_mask->h_dest, ETH_ALEN);

	/* Copy source address */
	memcpy(new_hdr_pattern->addr3, old_hdr_pattern->h_source, ETH_ALEN);
	memcpy(new_hdr_mask->addr3, old_hdr_mask->h_source, ETH_ALEN);

	/* Copy logic link type */
	memcpy(&new_rfc_pattern->snap_type,
	       &old_hdr_pattern->h_proto,
	       sizeof(old_hdr_pattern->h_proto));
	memcpy(&new_rfc_mask->snap_type,
	       &old_hdr_mask->h_proto,
	       sizeof(old_hdr_mask->h_proto));

	/* Compute new pkt_offset */
	if (old->pkt_offset < ETH_ALEN)
		new->pkt_offset = old->pkt_offset +
			offsetof(struct ieee80211_hdr_3addr, addr1);
	else if (old->pkt_offset < offsetof(struct ethhdr, h_proto))
		new->pkt_offset = old->pkt_offset +
			offsetof(struct ieee80211_hdr_3addr, addr3) -
			offsetof(struct ethhdr, h_source);
	else
		new->pkt_offset = old->pkt_offset + hdr_len + rfc_len - ETH_HLEN;

	/* Compute new hdr end offset */
	if (total_len > ETH_HLEN)
		hdr_80211_end_offset = hdr_len + rfc_len;
	else if (total_len > offsetof(struct ethhdr, h_proto))
		hdr_80211_end_offset = hdr_len + rfc_len + total_len - ETH_HLEN;
	else if (total_len > ETH_ALEN)
		hdr_80211_end_offset = total_len - ETH_ALEN +
			offsetof(struct ieee80211_hdr_3addr, addr3);
	else
		hdr_80211_end_offset = total_len +
			offsetof(struct ieee80211_hdr_3addr, addr1);

	new->pattern_len = hdr_80211_end_offset - new->pkt_offset;

	memcpy((u8 *)new->pattern,
	       hdr_80211_pattern + new->pkt_offset,
	       new->pattern_len);
	memcpy((u8 *)new->mask,
	       hdr_80211_bit_mask + new->pkt_offset,
	       new->pattern_len);

	if (total_len > ETH_HLEN) {
		/* Copy frame body */
		memcpy((u8 *)new->pattern + new->pattern_len,
		       (void *)old->pattern + ETH_HLEN - old->pkt_offset,
		       total_len - ETH_HLEN);
		memcpy((u8 *)new->mask + new->pattern_len,
		       bytemask + ETH_HLEN - old->pkt_offset,
		       total_len - ETH_HLEN);

		new->pattern_len += total_len - ETH_HLEN;
	}
}

static int ath11k_wmi_pno_check_and_convert(struct ath11k *ar, u32 vdev_id,
					    struct cfg80211_sched_scan_request *nd_config,
					    struct wmi_pno_scan_req *pno)
{
	int i, j;
	u8 ssid_len;

	pno->enable = 1;
	pno->vdev_id = vdev_id;
	pno->uc_networks_count = nd_config->n_match_sets;

	if (!pno->uc_networks_count ||
	    pno->uc_networks_count > WMI_PNO_MAX_SUPP_NETWORKS)
		return -EINVAL;

	if (nd_config->n_channels > WMI_PNO_MAX_NETW_CHANNELS_EX)
		return -EINVAL;

	/* Filling per profile params */
	for (i = 0; i < pno->uc_networks_count; i++) {
		ssid_len = nd_config->match_sets[i].ssid.ssid_len;

		if (ssid_len == 0 || ssid_len > 32)
			return -EINVAL;

		pno->a_networks[i].ssid.ssid_len = ssid_len;

		memcpy(pno->a_networks[i].ssid.ssid,
		       nd_config->match_sets[i].ssid.ssid,
		       nd_config->match_sets[i].ssid.ssid_len);
		pno->a_networks[i].authentication = 0;
		pno->a_networks[i].encryption     = 0;
		pno->a_networks[i].bcast_nw_type  = 0;

		/* Copying list of valid channel into request */
		pno->a_networks[i].channel_count = nd_config->n_channels;
		pno->a_networks[i].rssi_threshold = nd_config->match_sets[i].rssi_thold;

		for (j = 0; j < nd_config->n_channels; j++) {
			pno->a_networks[i].channels[j] =
					nd_config->channels[j]->center_freq;
		}
	}

	/* set scan to passive if no SSIDs are specified in the request */
	if (nd_config->n_ssids == 0)
		pno->do_passive_scan = true;
	else
		pno->do_passive_scan = false;

	for (i = 0; i < nd_config->n_ssids; i++) {
		j = 0;
		while (j < pno->uc_networks_count) {
			if (pno->a_networks[j].ssid.ssid_len ==
				nd_config->ssids[i].ssid_len &&
			(memcmp(pno->a_networks[j].ssid.ssid,
				nd_config->ssids[i].ssid,
				pno->a_networks[j].ssid.ssid_len) == 0)) {
				pno->a_networks[j].bcast_nw_type = BCAST_HIDDEN;
				break;
			}
			j++;
		}
	}

	if (nd_config->n_scan_plans == 2) {
		pno->fast_scan_period = nd_config->scan_plans[0].interval * MSEC_PER_SEC;
		pno->fast_scan_max_cycles = nd_config->scan_plans[0].iterations;
		pno->slow_scan_period =
			nd_config->scan_plans[1].interval * MSEC_PER_SEC;
	} else if (nd_config->n_scan_plans == 1) {
		pno->fast_scan_period = nd_config->scan_plans[0].interval * MSEC_PER_SEC;
		pno->fast_scan_max_cycles = 1;
		pno->slow_scan_period = nd_config->scan_plans[0].interval * MSEC_PER_SEC;
	} else {
		ath11k_warn(ar->ab, "Invalid number of scan plans %d !!",
			    nd_config->n_scan_plans);
	}

	if (nd_config->flags & NL80211_SCAN_FLAG_RANDOM_ADDR) {
		/* enable mac randomization */
		pno->enable_pno_scan_randomization = 1;
		memcpy(pno->mac_addr, nd_config->mac_addr, ETH_ALEN);
		memcpy(pno->mac_addr_mask, nd_config->mac_addr_mask, ETH_ALEN);
	}

	pno->delay_start_time = nd_config->delay;

	/* Current FW does not support min-max range for dwell time */
	pno->active_max_time = WMI_ACTIVE_MAX_CHANNEL_TIME;
	pno->passive_max_time = WMI_PASSIVE_MAX_CHANNEL_TIME;

	return 0;
}

static int ath11k_vif_wow_set_wakeups(struct ath11k_vif *arvif,
				      struct cfg80211_wowlan *wowlan)
{
	int ret, i;
	unsigned long wow_mask = 0;
	struct ath11k *ar = arvif->ar;
	bool psyche_drv = ath11k_psyche_wow_drv(ar->ab);
	bool wake_all = wowlan->any ||
			(psyche_drv && !wowlan->n_patterns &&
			 wowlan->magic_pkt && !wowlan->disconnect);
	const struct cfg80211_pkt_pattern *patterns = wowlan->patterns;
	int pattern_id = 0;

	/* Setup requested WOW features */
	switch (arvif->vdev_type) {
	case WMI_VDEV_TYPE_IBSS:
		if (!arvif->is_up)
			return 0;
		__set_bit(WOW_BEACON_EVENT, &wow_mask);
		fallthrough;
	case WMI_VDEV_TYPE_AP:
		if (!arvif->is_up)
			return 0;
		__set_bit(WOW_DEAUTH_RECVD_EVENT, &wow_mask);
		__set_bit(WOW_DISASSOC_RECVD_EVENT, &wow_mask);
		__set_bit(WOW_PROBE_REQ_WPS_IE_EVENT, &wow_mask);
		__set_bit(WOW_AUTH_REQ_EVENT, &wow_mask);
		__set_bit(WOW_ASSOC_REQ_EVENT, &wow_mask);
		__set_bit(WOW_HTT_EVENT, &wow_mask);
		__set_bit(WOW_RA_MATCH_EVENT, &wow_mask);
		break;
	case WMI_VDEV_TYPE_STA:
		if (arvif->is_up) {
			if (wake_all || wowlan->disconnect) {
				__set_bit(WOW_DEAUTH_RECVD_EVENT, &wow_mask);
				__set_bit(WOW_DISASSOC_RECVD_EVENT, &wow_mask);
				__set_bit(WOW_BMISS_EVENT, &wow_mask);
				__set_bit(WOW_CSA_IE_EVENT, &wow_mask);
			}

			if (wake_all) {
				__set_bit(WOW_HTT_EVENT, &wow_mask);
				__set_bit(WOW_RA_MATCH_EVENT, &wow_mask);
				if (arvif->rekey_data.enable_offload) {
					__set_bit(WOW_GTK_ERR_EVENT, &wow_mask);
				} else {
					__set_bit(WOW_EAPOL_RECVD_EVENT, &wow_mask);
					__set_bit(WOW_FOURWAY_HSHAKE_EVENT, &wow_mask);
				}
			}

			if (wowlan->magic_pkt)
				__set_bit(WOW_MAGIC_PKT_RECVD_EVENT, &wow_mask);
		}

		if (wowlan->nd_config) {
			struct wmi_pno_scan_req *pno;
			int ret;

			pno = kzalloc(sizeof(*pno), GFP_KERNEL);
			if (!pno)
				return -ENOMEM;

			ar->nlo_enabled = true;

			ret = ath11k_wmi_pno_check_and_convert(ar, arvif->vdev_id,
							       wowlan->nd_config, pno);
			if (!ret) {
				ath11k_wmi_wow_config_pno(ar, arvif->vdev_id, pno);
				__set_bit(WOW_NLO_DETECTED_EVENT, &wow_mask);
			}

			kfree(pno);
		}
		if (!arvif->is_up)
			goto apply_events;
		break;
	default:
		break;
	}

	for (i = 0; i < wowlan->n_patterns; i++) {
		u8 ath_pattern[WOW_MAX_PATTERN_SIZE] = {};
		u8 ath_bitmask[WOW_MAX_PATTERN_SIZE] = {};
		struct cfg80211_pkt_pattern new_pattern = {};

		new_pattern.pattern = ath_pattern;
		new_pattern.mask = ath_bitmask;
		if (patterns[i].pattern_len > WOW_MAX_PATTERN_SIZE)
			continue;

		if (ar->wmi->wmi_ab->wlan_resource_config.rx_decap_mode ==
		    ATH11K_HW_TXRX_NATIVE_WIFI) {
			if (patterns[i].pkt_offset < ETH_HLEN) {
				ath11k_wow_convert_8023_to_80211(&new_pattern,
								 &patterns[i]);
			} else {
				int j;

				new_pattern = patterns[i];
				new_pattern.mask = ath_bitmask;

				/* convert bitmask to bytemask */
				for (j = 0; j < patterns[i].pattern_len; j++)
					if (patterns[i].mask[j / 8] & BIT(j % 8))
						ath_bitmask[j] = 0xff;

				new_pattern.pkt_offset += WOW_HDR_LEN - ETH_HLEN;
			}
		}

		if (WARN_ON(new_pattern.pattern_len > WOW_MAX_PATTERN_SIZE))
			return -EINVAL;

		ret = ath11k_wmi_wow_add_pattern(ar, arvif->vdev_id,
						 pattern_id,
						 new_pattern.pattern,
						 new_pattern.mask,
						 new_pattern.pattern_len,
						 new_pattern.pkt_offset);
		if (ret) {
			ath11k_warn(ar->ab, "failed to add pattern %i to vdev %i: %d\n",
				    pattern_id,
				    arvif->vdev_id, ret);
			return ret;
		}

		pattern_id++;
		__set_bit(WOW_PATTERN_MATCH_EVENT, &wow_mask);
	}

	/*
	 * On Psyche QCA6390 Connected WoW, WOW_RA_MATCH_EVENT is IPv6 Router
	 * Advertisement and WOW_HTT_EVENT is HTT control only. Mirror stock
	 * qca_cld3 pmo_register_wow_default_patterns() by matching the STA's
	 * live unicast destination MAC directly via WMI_WOW_ADD_WAKE_PATTERN
	 * and enabling WOW_PATTERN_MATCH_EVENT so incoming unicast ICMP/TCP
	 * wakes the AP from s2idle.
	 */
	if (psyche_drv && arvif->vdev_type == WMI_VDEV_TYPE_STA &&
	    arvif->is_up && wake_all && pattern_id < ar->wow.max_num_patterns) {
		bool native_wifi =
			(ar->wmi->wmi_ab->wlan_resource_config.rx_decap_mode ==
			 ATH11K_HW_TXRX_NATIVE_WIFI) &&
			!(arvif->vif->offload_flags &
			  IEEE80211_OFFLOAD_DECAP_ENABLED);
		bool data_only = native_wifi && READ_ONCE(ath11k_wow_data_only_pattern);
		u8 uc_pat[10] = { [0] = IEEE80211_FTYPE_DATA };
		u8 uc_mask[10] = { [0] = IEEE80211_FCTL_FTYPE };
		int start = data_only ? 0 : 4;
		int offset = native_wifi ? start : 0;
		int len = sizeof(uc_pat) - start;

		ether_addr_copy(uc_pat + 4, arvif->vif->addr);
		memset(uc_mask + 4, 0xff, ETH_ALEN);
		ath11k_dbg(ar->ab, ATH11K_DBG_WOW,
			   "wow unicast vdev=%u pattern_id=%u offset=%d len=%d ipv4_count=%u ipv6_count=%u data_only=%d\n",
			   arvif->vdev_id, pattern_id, offset, len,
			   arvif->arp_ns_offload.ipv4_count, arvif->arp_ns_offload.ipv6_count,
			   data_only);
		ret = ath11k_wmi_wow_add_pattern(ar, arvif->vdev_id, pattern_id,
						 uc_pat + start, uc_mask + start, len, offset);
		if (ret) {
			ath11k_warn(ar->ab,
				    "failed to add default unicast wow pattern to vdev %i: %d\n",
				    arvif->vdev_id, ret);
			return ret;
		}
		pattern_id++;
		__set_bit(WOW_PATTERN_MATCH_EVENT, &wow_mask);

		if (!arvif->arp_ns_offload.ipv4_count &&
		    pattern_id < ar->wow.max_num_patterns) {
			static const u8 arp_pat[2] = { 0x08, 0x06 };
			static const u8 arp_mask[2] = { 0xff, 0xff };
			int arp_off = native_wifi ?
				sizeof(struct ieee80211_hdr_3addr) +
				offsetof(struct rfc1042_hdr, snap_type) :
				offsetof(struct ethhdr, h_proto);

			ret = ath11k_wmi_wow_add_pattern(ar, arvif->vdev_id,
							 pattern_id,
							 arp_pat, arp_mask,
							 sizeof(arp_pat),
							 arp_off);
			if (ret) {
				ath11k_warn(ar->ab,
					    "failed to add default arp wow pattern to vdev %i: %d\n",
					    arvif->vdev_id, ret);
				return ret;
			}
			pattern_id++;
		}
	}

apply_events:
	for (i = 0; i < WOW_EVENT_MAX; i++) {
		if (!test_bit(i, &wow_mask))
			continue;
		ret = ath11k_wmi_wow_add_wakeup_event(ar, arvif->vdev_id, i, 1);
		if (ret) {
			ath11k_warn(ar->ab, "failed to enable wakeup event %s on vdev %i: %d\n",
				    wow_wakeup_event(i), arvif->vdev_id, ret);
			return ret;
		}
	}

	return 0;
}

static int ath11k_wow_set_wakeups(struct ath11k *ar,
				  struct cfg80211_wowlan *wowlan)
{
	struct ath11k_vif *arvif;
	int ret;

	lockdep_assert_held(&ar->conf_mutex);

	list_for_each_entry(arvif, &ar->arvifs, list) {
		ret = ath11k_vif_wow_set_wakeups(arvif, wowlan);
		if (ret) {
			ath11k_warn(ar->ab, "failed to set wow wakeups on vdev %i: %d\n",
				    arvif->vdev_id, ret);
			return ret;
		}
	}

	return 0;
}

static int ath11k_vif_wow_clean_nlo(struct ath11k_vif *arvif)
{
	int ret = 0;
	struct ath11k *ar = arvif->ar;

	switch (arvif->vdev_type) {
	case WMI_VDEV_TYPE_STA:
		if (ar->nlo_enabled) {
			struct wmi_pno_scan_req *pno;

			pno = kzalloc(sizeof(*pno), GFP_KERNEL);
			if (!pno)
				return -ENOMEM;

			pno->enable = 0;
			ar->nlo_enabled = false;
			ret = ath11k_wmi_wow_config_pno(ar, arvif->vdev_id, pno);
			kfree(pno);
		}
		break;
	default:
		break;
	}
	return ret;
}

static int ath11k_wow_nlo_cleanup(struct ath11k *ar)
{
	struct ath11k_vif *arvif;
	int ret;

	lockdep_assert_held(&ar->conf_mutex);

	list_for_each_entry(arvif, &ar->arvifs, list) {
		ret = ath11k_vif_wow_clean_nlo(arvif);
		if (ret) {
			ath11k_warn(ar->ab, "failed to clean nlo settings on vdev %i: %d\n",
				    arvif->vdev_id, ret);
			return ret;
		}
	}

	return 0;
}

static int ath11k_wow_set_hw_filter(struct ath11k *ar)
{
	struct ath11k_vif *arvif;
	u32 bitmap;
	int ret;

	lockdep_assert_held(&ar->conf_mutex);

	list_for_each_entry(arvif, &ar->arvifs, list) {
		if (arvif->vdev_type != WMI_VDEV_TYPE_STA || !arvif->is_up)
			continue;

		bitmap = WMI_HW_DATA_FILTER_DROP_NON_ICMPV6_MC |
			WMI_HW_DATA_FILTER_DROP_NON_ARP_BC;
		ret = ath11k_wmi_hw_data_filter_cmd(ar, arvif->vdev_id,
						    bitmap,
						    true);
		if (ret) {
			ath11k_warn(ar->ab, "failed to set hw data filter on vdev %i: %d\n",
				    arvif->vdev_id, ret);
			return ret;
		}
	}

	return 0;
}

static int ath11k_wow_clear_hw_filter(struct ath11k *ar)
{
	struct ath11k_vif *arvif;
	int ret;

	lockdep_assert_held(&ar->conf_mutex);

	list_for_each_entry(arvif, &ar->arvifs, list) {
		if (arvif->vdev_type != WMI_VDEV_TYPE_STA || !arvif->is_up)
			continue;

		ret = ath11k_wmi_hw_data_filter_cmd(ar, arvif->vdev_id, 0, false);

		if (ret) {
			ath11k_warn(ar->ab, "failed to clear hw data filter on vdev %i: %d\n",
				    arvif->vdev_id, ret);
			return ret;
		}
	}

	return 0;
}

static int ath11k_wow_arp_ns_offload(struct ath11k *ar, bool enable)
{
	struct ath11k_vif *arvif;
	int ret;

	lockdep_assert_held(&ar->conf_mutex);

	list_for_each_entry(arvif, &ar->arvifs, list) {
		if (arvif->vdev_type != WMI_VDEV_TYPE_STA || !arvif->is_up)
			continue;

		ret = ath11k_wmi_arp_ns_offload(ar, arvif, enable);

		if (ret) {
			ath11k_warn(ar->ab, "failed to set arp ns offload vdev %i: enable %d, ret %d\n",
				    arvif->vdev_id, enable, ret);
			return ret;
		}
	}

	return 0;
}

static int ath11k_gtk_rekey_offload(struct ath11k *ar, bool enable)
{
	struct ath11k_vif *arvif;
	int ret;

	lockdep_assert_held(&ar->conf_mutex);

	list_for_each_entry(arvif, &ar->arvifs, list) {
		if (arvif->vdev_type != WMI_VDEV_TYPE_STA ||
		    !arvif->is_up ||
		    !arvif->rekey_data.enable_offload)
			continue;

		/* get rekey info before disable rekey offload */
		if (!enable) {
			ret = ath11k_wmi_gtk_rekey_getinfo(ar, arvif);
			if (ret) {
				ath11k_warn(ar->ab, "failed to request rekey info vdev %i, ret %d\n",
					    arvif->vdev_id, ret);
				return ret;
			}
		}

		ret = ath11k_wmi_gtk_rekey_offload(ar, arvif, enable);

		if (ret) {
			ath11k_warn(ar->ab, "failed to offload gtk reky vdev %i: enable %d, ret %d\n",
				    arvif->vdev_id, enable, ret);
			return ret;
		}
	}

	return 0;
}

static int ath11k_wow_protocol_offload(struct ath11k *ar, bool enable)
{
	int ret;

	ret = ath11k_wow_arp_ns_offload(ar, enable);
	if (ret) {
		ath11k_warn(ar->ab, "failed to offload ARP and NS %d %d\n",
			    enable, ret);
		return ret;
	}

	ret = ath11k_gtk_rekey_offload(ar, enable);
	if (ret) {
		ath11k_warn(ar->ab, "failed to offload gtk rekey %d %d\n",
			    enable, ret);
		return ret;
	}

	return 0;
}

static int ath11k_wow_set_keepalive(struct ath11k *ar,
				    enum wmi_sta_keepalive_method method,
				    u32 interval)
{
	struct ath11k_vif *arvif;
	int ret;

	lockdep_assert_held(&ar->conf_mutex);

	list_for_each_entry(arvif, &ar->arvifs, list) {
		if (arvif->vdev_type != WMI_VDEV_TYPE_STA || !arvif->is_up)
			continue;

		ret = ath11k_mac_vif_set_keepalive(arvif, method, interval);
		if (ret)
			return ret;
	}

	return 0;
}

static u32 ath11k_wow_awake_keepalive(struct ath11k_base *ab)
{
	if (ab->hw_rev == ATH11K_HW_QCA6390_HW20)
		return WMI_STA_KEEPALIVE_INTERVAL_DEFAULT;

	return WMI_STA_KEEPALIVE_INTERVAL_DISABLE;
}

static void ath11k_wow_schedule_reset(struct ath11k_base *ab)
{
	set_bit(ATH11K_FLAG_CRASH_FLUSH, &ab->dev_flags);
	if (!test_bit(ATH11K_FLAG_UNREGISTERING, &ab->dev_flags) &&
	    !READ_ONCE(ab->is_reset) &&
	    !atomic_read(&ab->reset_count) &&
	    !work_busy(&ab->reset_work))
		queue_work(ab->workqueue_aux, &ab->reset_work);
}

int ath11k_wow_op_suspend(struct ieee80211_hw *hw,
			  struct cfg80211_wowlan *wowlan)
{
	struct ath11k *ar = hw->priv;
	struct ath11k_base *ab = ar->ab;
	bool psyche_drv = ath11k_psyche_wow_drv(ab);
	int ret, wakeup_ret;

	if (psyche_drv && !READ_ONCE(ath11k_wow_drv_en))
		return 1;

	ret = ath11k_mac_wait_tx_complete(ar);
	if (ret) {
		ath11k_warn(ab, "failed to wait tx complete: %d\n", ret);
		return psyche_drv ? -EBUSY : ret;
	}

	mutex_lock(&ar->conf_mutex);

	if (ar->state == ATH11K_STATE_WEDGED) {
		ret = 1;
		goto exit;
	}
	if (psyche_drv &&
	    (ar->state == ATH11K_STATE_RESTARTING ||
	     ar->state == ATH11K_STATE_RESTARTED ||
	     READ_ONCE(ab->is_reset) ||
	     atomic_read(&ab->reset_count) ||
	     test_bit(ATH11K_FLAG_CRASH_FLUSH, &ab->dev_flags) ||
	     test_bit(ATH11K_FLAG_RECOVERY, &ab->dev_flags))) {
		ret = -EBUSY;
		goto exit;
	}
	if (ar->state != ATH11K_STATE_ON) {
		ret = 1;
		goto exit;
	}

	if (psyche_drv) {
		ath11k_mac_11d_scan_stop(ar);
		cancel_work_sync(&ab->update_11d_work);
		cancel_work_sync(&ar->channel_update_work);
		cancel_work_sync(&ar->regd_update_work);
	}

	ret = ath11k_dp_rx_pktlog_stop(ab, true);
	if (ret) {
		ath11k_warn(ab,
			    "failed to stop dp rx (and timer) pktlog during wow suspend: %d\n",
			    ret);
		goto exit;
	}

	ret = ath11k_wow_cleanup(ar);
	if (ret) {
		ath11k_warn(ab, "failed to clear wow wakeup events: %d\n",
			    ret);
		goto err_pktlog;
	}

	ret = ath11k_wow_set_wakeups(ar, wowlan);
	if (ret) {
		ath11k_warn(ab, "failed to set wow wakeup events: %d\n",
			    ret);
		goto err_cleanup;
	}

	ret = ath11k_wow_protocol_offload(ar, true);
	if (ret) {
		ath11k_warn(ab, "failed to set wow protocol offload events: %d\n",
			    ret);
		goto err_offload;
	}

	ret = ath11k_wow_set_hw_filter(ar);
	if (ret) {
		ath11k_warn(ab, "failed to set hw filter: %d\n",
			    ret);
		goto err_hw_filter;
	}

	ret = ath11k_wow_set_keepalive(ar,
				       WMI_STA_KEEPALIVE_METHOD_NULL_FRAME,
				       WMI_STA_KEEPALIVE_INTERVAL_DEFAULT);
	if (ret) {
		ath11k_warn(ab, "failed to enable wow keepalive: %d\n", ret);
		goto err_keepalive;
	}

	if (psyche_drv)
		ath11k_pcic_wake_irq_drain(ab);

	/* Arm wakeup_completed before wow_enable so early target wakes are never lost. */
	reinit_completion(&ab->wow.wakeup_completed);

	ret = ath11k_wow_enable(ab);
	if (ret) {
		ath11k_warn(ab, "failed to start wow: %d\n", ret);
		goto err_keepalive;
	}

	ret = ath11k_dp_rx_pktlog_stop(ab, false);
	if (ret) {
		ath11k_warn(ab,
			    "failed to stop dp rx pktlog during wow suspend: %d\n",
			    ret);
		goto err_wow_wakeup;
	}

	ath11k_hif_irq_disable(ab);
	ath11k_hif_ce_irq_disable(ab);

	if (psyche_drv && completion_done(&ab->wow.wakeup_completed)) {
		ret = -EBUSY;
		goto err_hif_suspend;
	}

	if (psyche_drv && ab->hw_params.single_pdev_only)
		ath11k_dp_rx_frags_flush_all(ar);

	if (psyche_drv) {
		ath11k_pcic_ce_wake_irq_arm(ab);
		cancel_work_sync(&ab->update_11d_work);
		cancel_work_sync(&ar->channel_update_work);
		cancel_work_sync(&ar->regd_update_work);
		if (test_bit(ATH11K_FLAG_WOW_WAKE_SEEN, &ab->dev_flags) ||
		    test_bit(ATH11K_FLAG_WOW_MSI_WAKE_SEEN, &ab->dev_flags)) {
			ret = -EBUSY;
			goto err_hif_suspend;
		}
	}

	ar->wow.rx_refill_pending = timer_delete_sync(&ar->dp.rx_refill_retry);
	timer_delete_sync(&ab->rx_replenish_retry);

	ath11k_ce_stop_shadow_timers(ab);
	ath11k_dp_stop_shadow_timers(ab);

	ret = ath11k_hif_suspend(ab);
	if (ret) {
		if (ret != -EBUSY)
			ath11k_warn(ab, "failed to suspend hif: %d\n", ret);
		goto err_hif_suspend;
	}

	goto exit;

err_hif_suspend:
	if (psyche_drv)
		ath11k_pcic_ce_wake_irq_disarm(ab);
	if (psyche_drv && ret == -EIO) {
		ath11k_warn(ab, "hif suspend fatal (%d), scheduling async reset\n", ret);
		ath11k_wow_schedule_reset(ab);
		ret = -EBUSY;
		goto exit;
	}
	if (psyche_drv) {
		local_bh_disable();
		ath11k_ce_per_engine_service(ab, ATH11K_PCI_CE_WAKE_IRQ);
		local_bh_enable();
	}
	ath11k_hif_ce_irq_enable(ab);
	ath11k_hif_irq_enable(ab);
	ath11k_ce_rx_post_buf(ab);
	if (ar->wow.rx_refill_pending) {
		ar->wow.rx_refill_pending = false;
		mod_timer(&ar->dp.rx_refill_retry, jiffies + 1);
	}

err_wow_wakeup:
	wakeup_ret = __ath11k_wow_wakeup(ab, false);
	if (wakeup_ret) {
		ath11k_warn(ab, "failed to wake target during suspend unwind: %d\n",
			    wakeup_ret);
		if (psyche_drv) {
			ath11k_wow_schedule_reset(ab);
			ret = -EBUSY;
			goto exit;
		}
	}

err_keepalive:
	ath11k_wow_set_keepalive(ar,
				 WMI_STA_KEEPALIVE_METHOD_NULL_FRAME,
				 ath11k_wow_awake_keepalive(ab));

err_hw_filter:
	ath11k_wow_clear_hw_filter(ar);

err_offload:
	ath11k_wow_protocol_offload(ar, false);

err_cleanup:
	ath11k_wow_nlo_cleanup(ar);
	ath11k_wow_cleanup(ar);

err_pktlog:
	ath11k_dp_rx_pktlog_start(ab);

exit:
	mutex_unlock(&ar->conf_mutex);
	if (psyche_drv && ret == -EBUSY)
		return -EBUSY;
	return ret ? 1 : 0;
}

void ath11k_wow_op_set_wakeup(struct ieee80211_hw *hw, bool enabled)
{
	struct ath11k *ar = hw->priv;

	mutex_lock(&ar->conf_mutex);
	/*
	 * On Psyche QCA6390, wakeup is owned by 1c00000.pcie (GPIO 81 WAKE# +
	 * SPI 141 MSI intercept). Keep EP wakeup disabled so Wi-Fi OFF never
	 * sets PCI_PM_CTRL_PME_ENABLE and breaks L2 + PERST# + GDSC collapse.
	 */
	if (ath11k_psyche_wow_drv(ar->ab) && enabled) {
		mutex_unlock(&ar->conf_mutex);
		return;
	}
	device_set_wakeup_enable(ar->ab->dev, enabled);
	mutex_unlock(&ar->conf_mutex);
}

int ath11k_wow_op_resume(struct ieee80211_hw *hw)
{
	struct ath11k *ar = hw->priv;
	struct ath11k_base *ab = ar->ab;
	bool psyche_drv = ath11k_psyche_wow_drv(ab);
	int ret;

	mutex_lock(&ar->conf_mutex);

	ret = ath11k_hif_resume(ab);
	if (psyche_drv)
		ath11k_pcic_ce_wake_irq_disarm(ab);
	if (ret) {
		ath11k_warn(ab, "failed to resume hif: %d\n", ret);
		goto exit;
	}

	if (psyche_drv) {
		local_bh_disable();
		ath11k_ce_per_engine_service(ab, ATH11K_PCI_CE_WAKE_IRQ);
		local_bh_enable();
	}

	ath11k_hif_ce_irq_enable(ab);
	ath11k_hif_irq_enable(ab);
	ath11k_ce_rx_post_buf(ab);
	if (ar->wow.rx_refill_pending) {
		ar->wow.rx_refill_pending = false;
		mod_timer(&ar->dp.rx_refill_retry, jiffies + 1);
	}

	ret = ath11k_dp_rx_pktlog_start(ab);
	if (ret) {
		ath11k_warn(ab, "failed to start rx pktlog from wow: %d\n", ret);
		goto exit;
	}

	ret = __ath11k_wow_wakeup(ab, false);
	if (ret) {
		ath11k_warn(ab, "failed to wakeup from wow: %d\n", ret);
		goto exit;
	}

	ret = ath11k_wow_nlo_cleanup(ar);
	if (ret) {
		ath11k_warn(ab, "failed to cleanup nlo: %d\n", ret);
		goto exit;
	}

	ret = ath11k_wow_clear_hw_filter(ar);
	if (ret) {
		ath11k_warn(ab, "failed to clear hw filter: %d\n", ret);
		goto exit;
	}

	ret = ath11k_wow_protocol_offload(ar, false);
	if (ret) {
		ath11k_warn(ab, "failed to clear wow protocol offload events: %d\n",
			    ret);
		goto exit;
	}

	ret = ath11k_wow_set_keepalive(ar,
				       WMI_STA_KEEPALIVE_METHOD_NULL_FRAME,
				       ath11k_wow_awake_keepalive(ab));
	if (ret) {
		ath11k_warn(ab, "failed to restore awake keepalive: %d\n", ret);
		goto exit;
	}

exit:
	if (ret) {
		if (psyche_drv && ret == -EHOSTDOWN) {
			ath11k_err(ab, "wow resume RC0 unavailable, wedging radio without BAR0 reset\n");
			set_bit(ATH11K_FLAG_CRASH_FLUSH, &ab->dev_flags);
			ar->state = ATH11K_STATE_WEDGED;
			ret = -EIO;
		} else if (psyche_drv && ar->state == ATH11K_STATE_RESTARTING &&
			   (READ_ONCE(ab->is_reset) || atomic_read(&ab->reset_count))) {
			ath11k_warn(ab, "wow resume saw in-progress reset (%d), deferring to recovery\n",
				    ret);
			ret = 0;
		} else if (psyche_drv && ar->state == ATH11K_STATE_ON) {
			ath11k_warn(ab, "wow resume failed (%d), scheduling async reset\n",
				    ret);
			ath11k_wow_schedule_reset(ab);
			ret = 0;
		} else {
			switch (ar->state) {
			case ATH11K_STATE_ON:
				ar->state = ATH11K_STATE_RESTARTING;
				ret = 1;
				break;
			case ATH11K_STATE_OFF:
			case ATH11K_STATE_RESTARTING:
			case ATH11K_STATE_RESTARTED:
			case ATH11K_STATE_WEDGED:
			case ATH11K_STATE_FTM:
				ath11k_warn(ab, "encountered unexpected device state %d on resume, cannot recover\n",
					    ar->state);
				ret = -EIO;
				break;
			}
		}
	}

	mutex_unlock(&ar->conf_mutex);
	return ret;
}

int ath11k_wow_init(struct ath11k *ar)
{
	bool psyche_drv = ath11k_psyche_wow_drv(ar->ab);

	if (!test_bit(WMI_TLV_SERVICE_WOW, ar->wmi->wmi_ab->svc_map))
		return 0;

	/*
	 * Stock Android QCA6390 firmware (amss20.bin) requires DRV_WOW |
	 * SYSTEM_SUSPEND_WOW (flags=0x30) paired with ADSP pcie_drv + M3_FAST.
	 * Enable Connected WoW on Psyche; keep non-Psyche QCA6390 on PM_DEFAULT.
	 */
	if (ar->ab->hw_rev == ATH11K_HW_QCA6390_HW20 && !psyche_drv)
		return 0;

	ar->wow.wowlan_support = ath11k_wowlan_support;
	if (psyche_drv)
		ar->wow.wowlan_support.flags |= WIPHY_WOWLAN_ANY;

	if (ar->wmi->wmi_ab->wlan_resource_config.rx_decap_mode ==
	    ATH11K_HW_TXRX_NATIVE_WIFI) {
		ar->wow.wowlan_support.pattern_max_len -= WOW_MAX_REDUCE;
		ar->wow.wowlan_support.max_pkt_offset -= WOW_MAX_REDUCE;
	}

	if (test_bit(WMI_TLV_SERVICE_NLO, ar->wmi->wmi_ab->svc_map)) {
		ar->wow.wowlan_support.flags |= WIPHY_WOWLAN_NET_DETECT;
		ar->wow.wowlan_support.max_nd_match_sets = WMI_PNO_MAX_SUPP_NETWORKS;
	}

	ar->wow.max_num_patterns = ATH11K_WOW_PATTERNS;
	ar->wow.wowlan_support.n_patterns = ar->wow.max_num_patterns;
	ar->hw->wiphy->wowlan = &ar->wow.wowlan_support;

	if (!psyche_drv)
		device_set_wakeup_capable(ar->ab->dev, true);

	return 0;
}

int ath11k_wow_set_default_config(struct ath11k *ar)
{
	struct wiphy *wiphy = ar->hw->wiphy;
	struct cfg80211_wowlan *wowlan_cfg;

	if (!ath11k_psyche_wow_drv(ar->ab) || !wiphy->wowlan)
		return 0;

	wiphy_lock(wiphy);
	if (!wiphy->wowlan_config) {
		wowlan_cfg = kzalloc(sizeof(*wowlan_cfg), GFP_KERNEL);
		if (!wowlan_cfg) {
			wiphy_unlock(wiphy);
			return -ENOMEM;
		}
		wowlan_cfg->any = true;
		wiphy->wowlan_config = wowlan_cfg;
	}
	wiphy_unlock(wiphy);
	return 0;
}
