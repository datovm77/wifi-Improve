/*
 * Copyright (c) 2010 Broadcom Corporation
 * Copyright (c) 2013 Hauke Mehrtens <hauke@hauke-m.de>
 *
 * Permission to use, copy, modify, and/or distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY
 * SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN ACTION
 * OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF OR IN
 * CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 */

/* Loaded only with the supervised BCM43224 daily parameter set. */
#define __UNDEF_NO_VERSION__
#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/etherdevice.h>
#include <linux/sched.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/ktime.h>
#include <linux/bcma/bcma.h>
#include <net/mac80211.h>
#include <defs.h>
#include "phy/phy_int.h"
#include "d11.h"
#include "channel.h"
#include "scb.h"
#include "ampdu.h"
#include "pub.h"
#include "ucode_loader.h"
#include "mac80211_if.h"
#include "main.h"
#include "dma.h"
#include "dma_fence.h"
#include "debug.h"
#include "led.h"

#define N_TX_QUEUES	4 /* #tx queues on mac80211<->driver interface */
#define BRCMS_FLUSH_TIMEOUT	500 /* msec */

/* Flags we support */
#define MAC_FILTERS (FIF_ALLMULTI | \
	FIF_FCSFAIL | \
	FIF_CONTROL | \
	FIF_OTHER_BSS | \
	FIF_BCN_PRBRESP_PROMISC | \
	FIF_PSPOLL)

#define CHAN2GHZ(channel, freqency, chflags)  { \
	.band = NL80211_BAND_2GHZ, \
	.center_freq = (freqency), \
	.hw_value = (channel), \
	.flags = chflags, \
	.max_antenna_gain = 0, \
	.max_power = 19, \
}

#define CHAN5GHZ(channel, chflags)  { \
	.band = NL80211_BAND_5GHZ, \
	.center_freq = 5000 + 5*(channel), \
	.hw_value = (channel), \
	.flags = chflags, \
	.max_antenna_gain = 0, \
	.max_power = 21, \
}

#define RATE(rate100m, _flags) { \
	.bitrate = (rate100m), \
	.flags = (_flags), \
	.hw_value = (rate100m / 5), \
}

struct firmware_hdr {
	__le32 offset;
	__le32 len;
	__le32 idx;
};

static const char * const brcms_firmwares[MAX_FW_IMAGES] = {
	"brcm/gateway666/bcm43xx",
	NULL
};

/* Owned by mac80211; our ASSOC entry/exit delegates to sta_add/sta_remove.
 * Phase 1 uses this SCB for ordinary/non-A-MPDU frames only.  The
 * existing single-STA A-MPDU experiment keeps its global SCB and guards.
 * Never keep a pointer into drv_priv in a DMA descriptor or work item.
 */
struct brcms_sta_priv {
	struct scb unicast_scb;
	struct brcms_exp_peer *peer;
};

static int n_adapters_found;

MODULE_AUTHOR("Broadcom Corporation");
MODULE_DESCRIPTION("Broadcom 802.11n wireless LAN driver.");
MODULE_LICENSE("GPL");
static bool experimental_43224_regdb;
module_param(experimental_43224_regdb, bool, 0444);
MODULE_PARM_DESC(experimental_43224_regdb,
		 "Opt-in cfg80211 regdb for empty-country BCM43224 rev1 NPHY6, 36/40 only");
/* Deliberately limited to BCM43224 B1 rev23/N-PHY6, AP channel 36+40. */
static bool experimental_43224_ht40;
module_param_named(experimental_43224_ht40, experimental_43224_ht40,
		   bool, 0444);
MODULE_PARM_DESC(experimental_43224_ht40,
		 "Opt-in BCM43224 rev1 5GHz channel 36+40 experiment (no A-MPDU)");
/* One-shot TX aggregation is independent of the HT40/regdb opt-ins. */
static uint experimental_43224_wake_grace_ms;
module_param(experimental_43224_wake_grace_ms, uint, 0444);
MODULE_PARM_DESC(experimental_43224_wake_grace_ms, "Diagnostic wake settling delay, clamped to 0..10ms");
static uint experimental_43224_stream_tid;
module_param(experimental_43224_stream_tid, uint, 0444);
MODULE_PARM_DESC(experimental_43224_stream_tid, "Diagnostic BE TID: 0 ordinary traffic, 3 legacy marked probe; other values disable stream");
static bool experimental_43224_ampdu_stream;
module_param(experimental_43224_ampdu_stream, bool, 0444);
MODULE_PARM_DESC(experimental_43224_ampdu_stream,
		 "Bounded one-STA selectable BE-TID stream, 64 raw slots, 1048576 MPDUs/180s");

/* Q26: one logical owner by default; exactly two different peers opt-in. */
static unsigned int experimental_43224_stream_owner_mode = 1;
static int brcms_stream_owner_mode_set(const char *val, const struct kernel_param *kp)
{
 unsigned int mode;
 int ret = kstrtouint(val, 0, &mode);
 if (ret)
  return ret;
 if (mode != 1 && mode != 2)
  return -EINVAL;
 *(unsigned int *)kp->arg = mode;
 return 0;
}
static const struct kernel_param_ops brcms_stream_owner_mode_ops = {
 .set = brcms_stream_owner_mode_set,
 .get = param_get_uint,
};
module_param_cb(experimental_43224_stream_owner_mode,
                &brcms_stream_owner_mode_ops,
                &experimental_43224_stream_owner_mode, 0444);
MODULE_PARM_DESC(experimental_43224_stream_owner_mode,
                "Q26 logical owner limit: 1 single-owner default, 2 distinct peers (offline research)");

static bool experimental_43224_dma_fence_validation;
module_param(experimental_43224_dma_fence_validation, bool, 0444);
MODULE_PARM_DESC(experimental_43224_dma_fence_validation,
                "Explicit no-data fence lab only; default HOLD, owner1/RX8/wait1 required");
static atomic64_t dma_fence_validation_data_rejected;
static int brcms_fence_data_rejected_get(char *buffer, const struct kernel_param *kp)
{
 (void)kp;
 return scnprintf(buffer, PAGE_SIZE, "%lld\n", (long long)atomic64_read(&dma_fence_validation_data_rejected));
}
static const struct kernel_param_ops brcms_fence_data_rejected_ops = {.get = brcms_fence_data_rejected_get};
module_param_cb(dma_fence_validation_data_rejected, &brcms_fence_data_rejected_ops, NULL, 0444);
MODULE_PARM_DESC(dma_fence_validation_data_rejected, "80211 data rejected before publication in fence lab");

static bool experimental_43224_stream_daily;
module_param(experimental_43224_stream_daily, bool, 0444);
MODULE_PARM_DESC(experimental_43224_stream_daily, "Multi-peer trial without diagnostic lifetime limits");
/* Q24 changes only the first raw frame's bounded collection deadline. */
static uint experimental_43224_stream_collect_wait_ticks = 1;
static int brcms_collect_wait_set(const char *value, const struct kernel_param *kp)
{
	unsigned int ticks;
	int err = kstrtouint(value, 0, &ticks);

	if (err)
		return err;
	if (ticks > 1)
		return -EINVAL;
	*(unsigned int *)kp->arg = ticks;
	return 0;
}
static const struct kernel_param_ops brcms_collect_wait_ops = {
	.set = brcms_collect_wait_set,
	.get = param_get_uint,
};
module_param_cb(experimental_43224_stream_collect_wait_ticks,
		&brcms_collect_wait_ops,
		&experimental_43224_stream_collect_wait_ticks, 0444);
MODULE_PARM_DESC(experimental_43224_stream_collect_wait_ticks,
		"Q24 daily HT40 AP first-raw collection wait: exactly 1 or 0 ticks at load");

static unsigned int brcms_stream_collect_wait(struct brcms_info *wl)
{
	lockdep_assert_held(&wl->lock);
	if (experimental_43224_stream_daily && wl->experimental_tx4_enabled &&
	    wl->experimental_ht40_active && wl->wlc->vif &&
	    wl->wlc->vif->type == NL80211_IFTYPE_AP)
		return experimental_43224_stream_collect_wait_ticks;
	return 1;
}

static bool experimental_43224_stream_fault;
/* Read-only at module load. This is an isolated candidate; no live toggle. */
static bool experimental_43224_sgi40;
module_param(experimental_43224_sgi40, bool, 0444);
MODULE_PARM_DESC(experimental_43224_sgi40,
                 "Opt-in one-generation HT40 TX SGI candidate (default off)");
static char experimental_43224_sgi40_sta[18];
module_param_string(experimental_43224_sgi40_sta,
                    experimental_43224_sgi40_sta,
                    sizeof(experimental_43224_sgi40_sta), 0444);
MODULE_PARM_DESC(experimental_43224_sgi40_sta,
                 "Single-STA exact MAC; required unless explicit multi-TX mode");
/* Experimental multi-STA TX extension. RX BA remains forbidden unless the
 * independent host-only multi-RXBA opt-in is explicitly selected.
 * No MAC fallback to the one-STA TX claim is permitted.
 */
static bool experimental_43224_sgi40_multi_tx;
module_param(experimental_43224_sgi40_multi_tx, bool, 0444);
MODULE_PARM_DESC(experimental_43224_sgi40_multi_tx,
                 "Opt-in per-STA TX SGI40/MCS15; RX BA requires a separate opt-in");
static unsigned int stream_sgi40_claim_generation;
static unsigned int stream_sgi40_tx_requests;
static unsigned int stream_sgi40_tx_denied;
/* Isolated MCS15 primary probe; both opt-ins required, never a rate-mask change. */
static bool experimental_43224_sgi40_mcs15;
module_param(experimental_43224_sgi40_mcs15, bool, 0444);
MODULE_PARM_DESC(experimental_43224_sgi40_mcs15,
                 "Opt-in MCS15/SGI primary for the one claimed SGI40 STA only");
static unsigned int stream_sgi40_mcs15_requests;
static unsigned int stream_sgi40_mcs15_denied;
module_param(stream_sgi40_mcs15_requests, uint, 0444);
module_param(stream_sgi40_mcs15_denied, uint, 0444);
static bool experimental_43224_adaptive_rate = true;
module_param(experimental_43224_adaptive_rate, bool, 0444);
MODULE_PARM_DESC(experimental_43224_adaptive_rate,
                 "Daily UX retry/BAR-aware MCS15/SGI40 adaptive rate guard (default on)");
static unsigned int stream_mcs15_adaptive_backoffs;
static unsigned int stream_sgi40_adaptive_backoffs;
module_param(stream_mcs15_adaptive_backoffs, uint, 0444);
module_param(stream_sgi40_adaptive_backoffs, uint, 0444);
/* Read-only, load-time-only host turnaround probe. No TX-path changes when N.
 * This does NOT measure RF medium idle time or PHY GI on air.
 */
static bool experimental_43224_batchgap;
module_param(experimental_43224_batchgap, bool, 0444);
MODULE_PARM_DESC(experimental_43224_batchgap,
                 "Observe full-backlog terminal-to-next-publication gap for claimed SGI STA only");
static u64 batchgap_terminal_ns;
static unsigned int batchgap_terminal_generation;
static u8 batchgap_terminal_slot;
/* Split-only token: first post-terminal drain entry and successful publish. */
static u64 batchgap3_terminal_ns, batchgap3_dispatch_ns;
static unsigned int batchgap3_terminal_generation;
static u8 batchgap3_terminal_slot;
static unsigned int stream_gap_full, stream_gap_pairs, stream_gap_other_peer, stream_gap_stale;
static unsigned int stream_gap_no_backlog, stream_gap_eagain, stream_gap_max_us;
static unsigned long long stream_gap_sum_us;
static unsigned int stream_gap_us_bins[8];
static unsigned int stream_gap_bins_count = ARRAY_SIZE(stream_gap_us_bins);
module_param(stream_gap_full, uint, 0444);
module_param(stream_gap_pairs, uint, 0444);
module_param(stream_gap_other_peer, uint, 0444);
module_param(stream_gap_stale, uint, 0444);
module_param(stream_gap_no_backlog, uint, 0444);
module_param(stream_gap_eagain, uint, 0444);
module_param(stream_gap_max_us, uint, 0444);
module_param(stream_gap_sum_us, ullong, 0444);
/* <=50, <=100, <=250, <=500, <=1000, <=2000, <=5000, >5000 us */
module_param_array_named(stream_gap_us_bins, stream_gap_us_bins, uint,
                         &stream_gap_bins_count, 0444);
static unsigned int stream_gap3_split_pairs;
static unsigned long long stream_gap3_dispatch_sum_us, stream_gap3_prep_sum_us;
static unsigned int stream_gap3_dispatch_max_us, stream_gap3_prep_max_us;
static unsigned int stream_gap3_dispatch_bins[8], stream_gap3_prep_bins[8];
static unsigned int stream_gap3_preexisting, stream_gap3_ps_blocked;
static unsigned int stream_gap3_eagain, stream_gap3_empty, stream_gap3_crosspeer;
static unsigned int stream_gap3_stale, stream_gap3_short_batch;
static unsigned int stream_gap3_dispatch_bins_count = 8;
static unsigned int stream_gap3_prep_bins_count = 8;
/* Both arrays use <=50, <=100, <=250, <=500, <=1000, <=2000, <=5000, >5000 us. */
#define GAP3_PARAM(name, type) module_param(name, type, 0444)
GAP3_PARAM(stream_gap3_split_pairs, uint);
GAP3_PARAM(stream_gap3_dispatch_sum_us, ullong);
GAP3_PARAM(stream_gap3_prep_sum_us, ullong);
GAP3_PARAM(stream_gap3_dispatch_max_us, uint);
GAP3_PARAM(stream_gap3_prep_max_us, uint);
GAP3_PARAM(stream_gap3_preexisting, uint);
GAP3_PARAM(stream_gap3_ps_blocked, uint);
GAP3_PARAM(stream_gap3_eagain, uint);
GAP3_PARAM(stream_gap3_empty, uint);
GAP3_PARAM(stream_gap3_crosspeer, uint);
GAP3_PARAM(stream_gap3_stale, uint);
GAP3_PARAM(stream_gap3_short_batch, uint);
module_param_array_named(stream_gap3_dispatch_bins, stream_gap3_dispatch_bins, uint, &stream_gap3_dispatch_bins_count, 0444);
module_param_array_named(stream_gap3_prep_bins, stream_gap3_prep_bins, uint, &stream_gap3_prep_bins_count, 0444);
#undef GAP3_PARAM
module_param(stream_sgi40_claim_generation, uint, 0444);
module_param(stream_sgi40_tx_requests, uint, 0444);
module_param(stream_sgi40_tx_denied, uint, 0444);
module_param(experimental_43224_stream_fault, bool, 0444);
/* RX BA responder probe: negotiation only. Firmware BA response is unproven. */
static bool experimental_43224_rxba;
module_param(experimental_43224_rxba, bool, 0444);
MODULE_PARM_DESC(experimental_43224_rxba,
                 "Opt-in single-association RX BA probe; no HW BA responder guarantee");
/* Independent multi-STA RX BA negotiation candidate, TID0 only. All stored
 * state is host-side; no claim about firmware BlockAck responder behavior.
 */
static bool experimental_43224_rxba_multi;
module_param(experimental_43224_rxba_multi, bool, 0444);
MODULE_PARM_DESC(experimental_43224_rxba_multi,
                 "Opt-in per-STA TID0 RX BA for multi-TX only; firmware unverified");
static char experimental_43224_rxba_sta[18];
static unsigned int experimental_43224_rxba_tid;
module_param(experimental_43224_rxba_tid, uint, 0444);
MODULE_PARM_DESC(experimental_43224_rxba_tid,
                 "Only this QoS TID may negotiate RX BA (0 by default)");
module_param_string(experimental_43224_rxba_sta, experimental_43224_rxba_sta,
                    sizeof(experimental_43224_rxba_sta), 0444);
MODULE_PARM_DESC(experimental_43224_rxba_sta,
                 "Exact STA MAC, required for experimental RX BA probe");
static unsigned int rxba_accepts, rxba_rejects, rxba_stops, rxba_qos_mpdu;
static unsigned int rxba_aggstatus_nonzero, rxba_respflag;
static unsigned int rxba_active_tids, rxba_bound_generation;
module_param(rxba_active_tids, uint, 0444);
module_param(rxba_bound_generation, uint, 0444);
module_param(rxba_accepts, uint, 0444);
module_param(rxba_rejects, uint, 0444);
module_param(rxba_stops, uint, 0444);
module_param(rxba_qos_mpdu, uint, 0444);
module_param(rxba_aggstatus_nonzero, uint, 0444);
module_param(rxba_respflag, uint, 0444);

/* Independent, generation-scoped per-slot host RX BA diagnostics. Distinct
 * from the legacy single-target rxba_* counters and module parameters.
 */
static unsigned int rxba_multi_active[BRCMS_STREAM_PEERS];
static unsigned int rxba_multi_generation[BRCMS_STREAM_PEERS];
static unsigned int rxba_multi_accepts[BRCMS_STREAM_PEERS];
static unsigned int rxba_multi_stops[BRCMS_STREAM_PEERS];
static unsigned int rxba_multi_rejects[BRCMS_STREAM_PEERS];
static unsigned int rxba_multi_qos[BRCMS_STREAM_PEERS];
static unsigned int rxba_multi_agg_nonzero[BRCMS_STREAM_PEERS];
static unsigned int rxba_multi_stats_count = BRCMS_STREAM_PEERS;
#define RXBA_MULTI_STAT(name) \
 module_param_array_named(name, name, uint, &rxba_multi_stats_count, 0444)
RXBA_MULTI_STAT(rxba_multi_active);
RXBA_MULTI_STAT(rxba_multi_generation);
RXBA_MULTI_STAT(rxba_multi_accepts);
RXBA_MULTI_STAT(rxba_multi_stops);
RXBA_MULTI_STAT(rxba_multi_rejects);
RXBA_MULTI_STAT(rxba_multi_qos);
RXBA_MULTI_STAT(rxba_multi_agg_nonzero);
#undef RXBA_MULTI_STAT

static unsigned int stream_batches[BRCMS_STREAM_PEERS];
static unsigned int stream_acked[BRCMS_STREAM_PEERS];
static unsigned int stream_failed[BRCMS_STREAM_PEERS];
static unsigned int stream_bar_status[BRCMS_STREAM_PEERS];
static unsigned int stream_bar_acked[BRCMS_STREAM_PEERS];
static unsigned int stream_stats_count = BRCMS_STREAM_PEERS;
module_param_array_named(stream_bar_status, stream_bar_status, uint, &stream_stats_count, 0444);
module_param_array_named(stream_bar_acked, stream_bar_acked, uint, &stream_stats_count, 0444);
module_param_array_named(stream_batches, stream_batches, uint, &stream_stats_count, 0444);
module_param_array_named(stream_acked, stream_acked, uint, &stream_stats_count, 0444);
module_param_array_named(stream_failed, stream_failed, uint, &stream_stats_count, 0444);

/* Association-scoped diagnostics only. All writers hold wl->lock; readers
 * must compare generation before and after sampling the independent arrays.
 * These counters never change queue admission, DMA ownership or TX status.
 */
#define STREAM_DIAG_ARRAY(name) \
	static unsigned int name[BRCMS_STREAM_PEERS]; \
	module_param_array_named(name, name, uint, &stream_stats_count, 0444)
STREAM_DIAG_ARRAY(stream_peer_generation);
STREAM_DIAG_ARRAY(stream_raw_full_reject);
STREAM_DIAG_ARRAY(stream_raw_invalid_reject);
STREAM_DIAG_ARRAY(stream_raw_high_water);
STREAM_DIAG_ARRAY(stream_held_timeout_mpdu);
STREAM_DIAG_ARRAY(stream_owner_ge50ms);
STREAM_DIAG_ARRAY(stream_owner_ge100ms);
STREAM_DIAG_ARRAY(stream_owner_max_ms);
STREAM_DIAG_ARRAY(stream_bar_failed);
#undef STREAM_DIAG_ARRAY

/* Refuse unsupported load-time choices before registering the BCMA driver. */
static int brcms_daily_admit(void)
{
	if (!brcms_txs_continuous_requested() || experimental_43224_dma_fence_validation ||
	    experimental_43224_ampdu_stream || experimental_43224_batchgap ||
	    experimental_43224_rxba || experimental_43224_sgi40_sta[0] ||
	    experimental_43224_rxba_sta[0] || experimental_43224_stream_fault ||
	    experimental_43224_stream_tid || experimental_43224_rxba_tid)
		return -EOPNOTSUPP;
	if (!experimental_43224_regdb || !experimental_43224_stream_daily ||
	    !experimental_43224_ht40 || !experimental_43224_sgi40_multi_tx ||
	    !experimental_43224_rxba_multi || !experimental_43224_sgi40 ||
	    !experimental_43224_sgi40_mcs15 || !experimental_43224_adaptive_rate ||
	    experimental_43224_stream_owner_mode != 1 ||
	    experimental_43224_stream_collect_wait_ticks != 1)
		return -EINVAL;
	return 0;
}

static bool brcms_fence_validation_blocks_data(__le16 frame_control)
{
 return experimental_43224_dma_fence_validation && ieee80211_is_data(frame_control);
}

static void brcms_stream_diag_new_peer(struct brcms_info *wl, unsigned int slot)
{
	if (batchgap3_terminal_ns && batchgap3_terminal_slot == slot) {
		stream_gap3_stale++;
		batchgap3_terminal_ns = 0;
		batchgap3_dispatch_ns = 0;
	}
	if (experimental_43224_batchgap && batchgap_terminal_ns &&
	    batchgap_terminal_slot == slot) {
		batchgap_terminal_ns = 0;
		batchgap3_terminal_ns = 0;
	}
	stream_peer_generation[slot] = wl->stream_assoc_generation[slot];
	stream_batches[slot] = stream_acked[slot] = stream_failed[slot] = 0;
	stream_bar_status[slot] = stream_bar_acked[slot] = 0;
	stream_bar_failed[slot] = 0;
	stream_raw_full_reject[slot] = stream_raw_invalid_reject[slot] = 0;
	stream_raw_high_water[slot] = stream_held_timeout_mpdu[slot] = 0;
	stream_owner_ge50ms[slot] = stream_owner_ge100ms[slot] = 0;
	stream_owner_max_ms[slot] = 0;
	if (wl->stream_peers) {
		struct brcms_exp_peer *p = &wl->stream_peers[slot];

		p->ux_prev_terminal = 0;
		p->ux_prev_ack = 0;
		p->ux_prev_retries = 0;
		p->ux_prev_bar_failed = 0;
		p->ux_win_samples = 0;
		p->ux_win_bad = 0;
		p->ux_win_mcs15 = 0;
		p->ux_win_sgi = 0;
		p->ux_mcs15_backoff_until = 0;
		p->ux_sgi_backoff_until = 0;
		p->ux_mcs15_used_in_batch = false;
		p->ux_sgi_used_in_batch = false;
	}
}

/* completion_deadline is set once, at successful physical publication. */
static void brcms_stream_diag_terminal(struct brcms_exp_tx4 *e)
{
	unsigned long start = e->completion_deadline - msecs_to_jiffies(1500);
	unsigned int ms = jiffies_to_msecs(jiffies - start);

	if (ms >= 50)
		stream_owner_ge50ms[e->slot]++;
	if (ms >= 100)
		stream_owner_ge100ms[e->slot]++;
	if (ms > stream_owner_max_ms[e->slot])
		stream_owner_max_ms[e->slot] = ms;

	if (experimental_43224_adaptive_rate && e->slot < BRCMS_STREAM_PEERS) {
		struct brcms_exp_peer *p = container_of(e, struct brcms_exp_peer, tx);
		u32 d_term = e->terminal_total >= p->ux_prev_terminal ?
			     e->terminal_total - p->ux_prev_terminal : 0;
		u32 d_ack = e->ack_total >= p->ux_prev_ack ?
			    e->ack_total - p->ux_prev_ack : 0;
		u32 d_ret = e->retries >= p->ux_prev_retries ?
			    e->retries - p->ux_prev_retries : 0;
		u32 d_barf = e->bar_tx_failed >= p->ux_prev_bar_failed ?
			     e->bar_tx_failed - p->ux_prev_bar_failed : 0;
		u32 d_fail = d_term >= d_ack ? d_term - d_ack : 0;
		u32 bad = min_t(u32, d_term, d_ret + d_fail);
		unsigned long until = jiffies + msecs_to_jiffies(4000);

		if (!until)
			until = 1;

		p->ux_prev_terminal = e->terminal_total;
		p->ux_prev_ack = e->ack_total;
		p->ux_prev_retries = e->retries;
		p->ux_prev_bar_failed = e->bar_tx_failed;

		p->ux_win_samples += d_term;
		p->ux_win_bad += bad;
		if (p->ux_mcs15_used_in_batch)
			p->ux_win_mcs15 += d_term;
		if (p->ux_sgi_used_in_batch)
			p->ux_win_sgi += d_term;

		if (d_barf > 0) {
			if (p->ux_mcs15_used_in_batch) {
				p->ux_mcs15_backoff_until = until;
				stream_mcs15_adaptive_backoffs++;
			} else if (p->ux_sgi_used_in_batch) {
				p->ux_sgi_backoff_until = until;
				stream_sgi40_adaptive_backoffs++;
			}
		} else if (p->ux_win_samples >= 32) {
			if ((p->ux_win_mcs15 > 0 || p->ux_mcs15_used_in_batch) &&
			    p->ux_win_bad * 8 >= p->ux_win_samples) {
				p->ux_mcs15_backoff_until = until;
				stream_mcs15_adaptive_backoffs++;
			} else if ((p->ux_win_sgi > 0 || p->ux_sgi_used_in_batch) &&
				   p->ux_win_bad * 4 >= p->ux_win_samples) {
				p->ux_sgi_backoff_until = until;
				stream_sgi40_adaptive_backoffs++;
			}
		}
		if (p->ux_win_samples >= 32) {
			p->ux_win_samples = 0;
			p->ux_win_bad = 0;
			p->ux_win_mcs15 = 0;
			p->ux_win_sgi = 0;
		}
		p->ux_mcs15_used_in_batch = false;
		p->ux_sgi_used_in_batch = false;
	}
}

/* This needs to be adjusted when brcms_firmwares changes */
MODULE_FIRMWARE("brcm/gateway666/bcm43xx-0.fw");
MODULE_FIRMWARE("brcm/gateway666/bcm43xx_hdr-0.fw");

/* recognized BCMA Core IDs */
static struct bcma_device_id brcms_coreid_table[] = {
	BCMA_CORE(BCMA_MANUF_BCM, BCMA_CORE_80211, 17, BCMA_ANY_CLASS),
	BCMA_CORE(BCMA_MANUF_BCM, BCMA_CORE_80211, 23, BCMA_ANY_CLASS),
	BCMA_CORE(BCMA_MANUF_BCM, BCMA_CORE_80211, 24, BCMA_ANY_CLASS),
	{},
};
MODULE_DEVICE_TABLE(bcma, brcms_coreid_table);


#define BRCMS_EXPERIMENTAL_HT40_CHSPEC 0x1d26

static void brcms_ht40_count_sta(void *data, struct ieee80211_sta *sta)
{
	unsigned int *count = data;

	(void)sta;
	(*count)++;
}

static bool brcms_ht40_target(struct brcms_info *wl)
{
	struct bcma_device *core = wl->wlc->hw->d11core;

	return experimental_43224_ht40 &&
		core->bus->chipinfo.id == BCMA_CHIP_ID_BCM43224 &&
		core->bus->chipinfo.rev == 1 && core->id.rev == 23 &&
		wl->pub->_nbands > 1 &&
		wl->wlc->bandstate[BAND_5G_INDEX]->phytype == PHY_TYPE_N &&
		wl->wlc->bandstate[BAND_5G_INDEX]->phyrev == 6 &&
		wl->wlc->bandstate[BAND_5G_INDEX]->mimo_cap_40;
}

/* Only HT40+ 36/40, and only if *both* 20 MHz segments may initiate. */
static int brcms_ht40_chandef(struct ieee80211_hw *hw,
			     struct cfg80211_chan_def *chandef, u16 *chspec)
{
	struct ieee80211_channel *secondary;
	u32 deny = IEEE80211_CHAN_DISABLED | IEEE80211_CHAN_NO_IR |
		   IEEE80211_CHAN_RADAR;

	if (!chandef->chan || !cfg80211_chandef_valid(chandef) ||
	    chandef->width != NL80211_CHAN_WIDTH_40 ||
	    chandef->chan->band != NL80211_BAND_5GHZ ||
	    chandef->chan->center_freq != 5180 ||
	    chandef->center_freq1 != 5190 || chandef->center_freq2)
		return -EINVAL;

	secondary = ieee80211_get_channel(hw->wiphy, 5200);
	if (!secondary || secondary->band != NL80211_BAND_5GHZ ||
	    (chandef->chan->flags | secondary->flags) & deny ||
	    (chandef->chan->flags & IEEE80211_CHAN_NO_HT40PLUS) ||
	    (secondary->flags & IEEE80211_CHAN_NO_HT40MINUS) ||
	    !cfg80211_chandef_usable(hw->wiphy, chandef, deny) ||
	    !cfg80211_reg_can_beacon(hw->wiphy, chandef,
				    NL80211_IFTYPE_AP))
		return -EPERM;

	*chspec = BRCMS_EXPERIMENTAL_HT40_CHSPEC;
	return 0;
}
#if defined(CONFIG_BRCMDBG)
/*
 * Module parameter for setting the debug message level. Available
 * flags are specified by the BRCM_DL_* macros in
 * drivers/net/wireless/brcm80211/include/defs.h.
 */
module_param_named(debug, brcm_msg_level, uint, 0644);
#endif

static struct ieee80211_channel brcms_2ghz_chantable[] = {
	CHAN2GHZ(1, 2412, IEEE80211_CHAN_NO_HT40MINUS),
	CHAN2GHZ(2, 2417, IEEE80211_CHAN_NO_HT40MINUS),
	CHAN2GHZ(3, 2422, IEEE80211_CHAN_NO_HT40MINUS),
	CHAN2GHZ(4, 2427, IEEE80211_CHAN_NO_HT40MINUS),
	CHAN2GHZ(5, 2432, 0),
	CHAN2GHZ(6, 2437, 0),
	CHAN2GHZ(7, 2442, 0),
	CHAN2GHZ(8, 2447, IEEE80211_CHAN_NO_HT40PLUS),
	CHAN2GHZ(9, 2452, IEEE80211_CHAN_NO_HT40PLUS),
	CHAN2GHZ(10, 2457, IEEE80211_CHAN_NO_HT40PLUS),
	CHAN2GHZ(11, 2462, IEEE80211_CHAN_NO_HT40PLUS),
	CHAN2GHZ(12, 2467,
		 IEEE80211_CHAN_NO_IR |
		 IEEE80211_CHAN_NO_HT40PLUS),
	CHAN2GHZ(13, 2472,
		 IEEE80211_CHAN_NO_IR |
		 IEEE80211_CHAN_NO_HT40PLUS),
	CHAN2GHZ(14, 2484,
		 IEEE80211_CHAN_NO_IR |
		 IEEE80211_CHAN_NO_HT40PLUS | IEEE80211_CHAN_NO_HT40MINUS |
		 IEEE80211_CHAN_NO_OFDM)
};

static struct ieee80211_channel brcms_5ghz_nphy_chantable[] = {
	/* UNII-1 */
	CHAN5GHZ(36, IEEE80211_CHAN_NO_HT40MINUS),
	CHAN5GHZ(40, IEEE80211_CHAN_NO_HT40PLUS),
	CHAN5GHZ(44, IEEE80211_CHAN_NO_HT40MINUS),
	CHAN5GHZ(48, IEEE80211_CHAN_NO_HT40PLUS),
	/* UNII-2 */
	CHAN5GHZ(52,
		 IEEE80211_CHAN_RADAR |
		 IEEE80211_CHAN_NO_IR | IEEE80211_CHAN_NO_HT40MINUS),
	CHAN5GHZ(56,
		 IEEE80211_CHAN_RADAR |
		 IEEE80211_CHAN_NO_IR | IEEE80211_CHAN_NO_HT40PLUS),
	CHAN5GHZ(60,
		 IEEE80211_CHAN_RADAR |
		 IEEE80211_CHAN_NO_IR | IEEE80211_CHAN_NO_HT40MINUS),
	CHAN5GHZ(64,
		 IEEE80211_CHAN_RADAR |
		 IEEE80211_CHAN_NO_IR | IEEE80211_CHAN_NO_HT40PLUS),
	/* MID */
	CHAN5GHZ(100,
		 IEEE80211_CHAN_RADAR |
		 IEEE80211_CHAN_NO_IR | IEEE80211_CHAN_NO_HT40MINUS),
	CHAN5GHZ(104,
		 IEEE80211_CHAN_RADAR |
		 IEEE80211_CHAN_NO_IR | IEEE80211_CHAN_NO_HT40PLUS),
	CHAN5GHZ(108,
		 IEEE80211_CHAN_RADAR |
		 IEEE80211_CHAN_NO_IR | IEEE80211_CHAN_NO_HT40MINUS),
	CHAN5GHZ(112,
		 IEEE80211_CHAN_RADAR |
		 IEEE80211_CHAN_NO_IR | IEEE80211_CHAN_NO_HT40PLUS),
	CHAN5GHZ(116,
		 IEEE80211_CHAN_RADAR |
		 IEEE80211_CHAN_NO_IR | IEEE80211_CHAN_NO_HT40MINUS),
	CHAN5GHZ(120,
		 IEEE80211_CHAN_RADAR |
		 IEEE80211_CHAN_NO_IR | IEEE80211_CHAN_NO_HT40PLUS),
	CHAN5GHZ(124,
		 IEEE80211_CHAN_RADAR |
		 IEEE80211_CHAN_NO_IR | IEEE80211_CHAN_NO_HT40MINUS),
	CHAN5GHZ(128,
		 IEEE80211_CHAN_RADAR |
		 IEEE80211_CHAN_NO_IR | IEEE80211_CHAN_NO_HT40PLUS),
	CHAN5GHZ(132,
		 IEEE80211_CHAN_RADAR |
		 IEEE80211_CHAN_NO_IR | IEEE80211_CHAN_NO_HT40MINUS),
	CHAN5GHZ(136,
		 IEEE80211_CHAN_RADAR |
		 IEEE80211_CHAN_NO_IR | IEEE80211_CHAN_NO_HT40PLUS),
	CHAN5GHZ(140,
		 IEEE80211_CHAN_RADAR |
		 IEEE80211_CHAN_NO_IR | IEEE80211_CHAN_NO_HT40PLUS |
		 IEEE80211_CHAN_NO_HT40MINUS),
	/* UNII-3 */
	CHAN5GHZ(149, IEEE80211_CHAN_NO_HT40MINUS),
	CHAN5GHZ(153, IEEE80211_CHAN_NO_HT40PLUS),
	CHAN5GHZ(157, IEEE80211_CHAN_NO_HT40MINUS),
	CHAN5GHZ(161, IEEE80211_CHAN_NO_HT40PLUS),
	CHAN5GHZ(165, IEEE80211_CHAN_NO_HT40PLUS | IEEE80211_CHAN_NO_HT40MINUS)
};

/*
 * The rate table is used for both 2.4G and 5G rates. The
 * latter being a subset as it does not support CCK rates.
 */
static struct ieee80211_rate legacy_ratetable[] = {
	RATE(10, 0),
	RATE(20, IEEE80211_RATE_SHORT_PREAMBLE),
	RATE(55, IEEE80211_RATE_SHORT_PREAMBLE),
	RATE(110, IEEE80211_RATE_SHORT_PREAMBLE),
	RATE(60, 0),
	RATE(90, 0),
	RATE(120, 0),
	RATE(180, 0),
	RATE(240, 0),
	RATE(360, 0),
	RATE(480, 0),
	RATE(540, 0),
};

static const struct ieee80211_supported_band brcms_band_2GHz_nphy_template = {
	.band = NL80211_BAND_2GHZ,
	.channels = brcms_2ghz_chantable,
	.n_channels = ARRAY_SIZE(brcms_2ghz_chantable),
	.bitrates = legacy_ratetable,
	.n_bitrates = ARRAY_SIZE(legacy_ratetable),
	.ht_cap = {
		   /* from include/linux/ieee80211.h */
		   .cap = IEEE80211_HT_CAP_GRN_FLD |
			  IEEE80211_HT_CAP_SGI_20 | IEEE80211_HT_CAP_SGI_40,
		   .ht_supported = true,
		   .ampdu_factor = IEEE80211_HT_MAX_AMPDU_64K,
		   .ampdu_density = AMPDU_DEF_MPDU_DENSITY,
		   .mcs = {
			   /* placeholders for now */
			   .rx_mask = {0xff, 0xff, 0, 0, 0, 0, 0, 0, 0, 0},
			   .rx_highest = cpu_to_le16(500),
			   .tx_params = IEEE80211_HT_MCS_TX_DEFINED}
		   }
};

static const struct ieee80211_supported_band brcms_band_5GHz_nphy_template = {
	.band = NL80211_BAND_5GHZ,
	.channels = brcms_5ghz_nphy_chantable,
	.n_channels = ARRAY_SIZE(brcms_5ghz_nphy_chantable),
	.bitrates = legacy_ratetable + BRCMS_LEGACY_5G_RATE_OFFSET,
	.n_bitrates = ARRAY_SIZE(legacy_ratetable) -
			BRCMS_LEGACY_5G_RATE_OFFSET,
	.ht_cap = {
		   .cap = IEEE80211_HT_CAP_GRN_FLD | IEEE80211_HT_CAP_SGI_20 |
			  IEEE80211_HT_CAP_SGI_40,
		   .ht_supported = true,
		   .ampdu_factor = IEEE80211_HT_MAX_AMPDU_64K,
		   .ampdu_density = AMPDU_DEF_MPDU_DENSITY,
		   .mcs = {
			   /* placeholders for now */
			   .rx_mask = {0xff, 0xff, 0, 0, 0, 0, 0, 0, 0, 0},
			   .rx_highest = cpu_to_le16(500),
			   .tx_params = IEEE80211_HT_MCS_TX_DEFINED}
		   }
};

/* flags the given rate in rateset as requested */
static void brcms_set_basic_rate(struct brcm_rateset *rs, u16 rate, bool is_br)
{
	u32 i;

	for (i = 0; i < rs->count; i++) {
		if (rate != (rs->rates[i] & 0x7f))
			continue;

		if (is_br)
			rs->rates[i] |= BRCMS_RATE_FLAG;
		else
			rs->rates[i] &= BRCMS_RATE_MASK;
		return;
	}
}

/*
 * This function frees the WL per-device resources.
 *
 * This function frees resources owned by the WL device pointed to
 * by the wl parameter.
 *
 * precondition: can both be called locked and unlocked
 */
/* Process context, perimeter lock not held. Works for normal remove and
 * partially attached unwind; no timer may retain wlc/di after this join. */
static bool brcms_core_ready(struct brcms_info *wl);
void brcms_core_schedule(struct brcms_c_info *wlc);
static void brcms_core_block_locked(struct brcms_info *wl);
static void brcms_core_open_locked(struct brcms_info *wl);
static void brcms_core_relay(struct work_struct *work);
static bool brcms_pull_open(const struct brcms_info *wl);
enum { WAKE_CORE = 1, WAKE_PULL = 2 };
/* CORE/PULL cover only a running wiphy callback. Relays already
 * waiting on wiphy keep their place; new requests share the existing
 * wake mask until the last active producer releases it. */
enum { PROD_DPC = 1, PROD_TX = 2, PROD_CORE = 4, PROD_PULL = 8 };

/* Keep callbacks separate. One relay waits for wiphy and forwards both
 * requests in arrival order. No station or frame is retained here. */
static void brcms_wake_request(struct brcms_info *wl, u8 which)
{
	lockdep_assert_held(&wl->lock);
	if (wl->wake_mask) {
		wl->wake_mask |= which;
		wl->wlc->cc.merged++;
	} else if (!wl->wlc->cc.adaptive || (wl->wlc->cc.scalar && !wl->producers)) {
		schedule_work(which == WAKE_CORE ? &wl->core_relay : &wl->pull_relay);
	} else {
		wl->wake_mask = wl->wake_first = which;
		wl->wake_deferred = !!wl->producers;
		if (!wl->wake_deferred)
			schedule_work(&wl->core_relay);
	}
}

static void brcms_wake_end(struct brcms_info *wl, u8 producer)
{
	lockdep_assert_held(&wl->lock);
	wl->producers &= ~producer;
	if (!wl->producers && wl->wake_deferred) {
		wl->wake_deferred = false;
		if (wl->wake_mask)
			schedule_work(&wl->core_relay);
	}
}
static unsigned int brcms_core_drain(struct brcms_info *wl, unsigned int budget, bool closing);
static bool brcms_ps_ready(struct brcms_info *wl);
static void brcms_continuous_stop_owners(struct brcms_info *wl);
static void brcms_ps_finish_empty(struct brcms_info *wl, struct brcms_exp_peer *p);
static void brcms_ps_service(struct brcms_info *wl);
static int brcms_ps_publish(struct brcms_info *wl, struct brcms_exp_peer *p);
static unsigned int brcms_ps_private_count(struct brcms_exp_peer *p);
static bool brcms_ps_native_more(struct brcms_info *wl, struct brcms_exp_peer *p);
static void brcms_core_work(struct wiphy *wiphy, struct wiphy_work *work);
static void brcms_core_quiesce(struct brcms_info *wl);
static bool brcms_core_close(struct brcms_info *wl);

static void brcms_pull_block_locked(struct brcms_info *wl);
static void brcms_pull_open_locked(struct brcms_info *wl);
static void brcms_pull_close(struct brcms_info *wl);
static void brcms_pull_relay(struct work_struct *work);
static void brcms_pull_work(struct wiphy *wiphy, struct wiphy_work *work);

void brcms_quiesce_callbacks(struct brcms_info *wl)
{
 struct brcms_timer *t;
 cancel_delayed_work_sync(&wl->txs_raw_deadline);
 spin_lock_bh(&wl->lock);
 brcms_pull_block_locked(wl);
 brcms_core_block_locked(wl);
 wl->tearing_down = true;
 wl->stream_stopping = true;
 for (t = wl->timers; t; t = t->next)
  brcms_del_timer(t);
 spin_unlock_bh(&wl->lock);
 cancel_delayed_work_sync(&wl->stream_watchdog);
 cancel_work_sync(&wl->stream_drain);
 for (t = wl->timers; t; t = t->next)
  cancel_delayed_work_sync(&t->dly_wrk);
 while (atomic_read(&wl->callbacks))
  schedule();
}

void brcms_start_abort_join(struct brcms_info *wl)
{
	struct brcms_timer *t;
	unsigned long flags;

	/* wl->lock is held by the sole .start caller. Publish closure before
	 * dropping it: running callbacks may be waiting for this exact lock. */
	spin_lock_irqsave(&wl->isr_lock, flags);
	wl->pub->up = false;
	wl->wlc->hw->up = false;
	wl->wlc->macintmask = 0;
	wl->wlc->macintstatus = 0;
	wl->resched = false;
	spin_unlock_irqrestore(&wl->isr_lock, flags);
	brcms_pull_block_locked(wl);
 brcms_core_block_locked(wl);
	wl->stream_stopping = true;
	wl->wlc->WDarmed = false;
	ieee80211_stop_queues(wl->pub->ieee_hw);
	for (t = wl->timers; t; t = t->next)
		brcms_del_timer(t);
	spin_unlock_bh(&wl->lock);
	if (wl->irq)
		synchronize_irq(wl->irq);
	tasklet_kill(&wl->tasklet);
	cancel_delayed_work_sync(&wl->stream_watchdog);
	cancel_work_sync(&wl->stream_drain);
	for (t = wl->timers; t; t = t->next)
		if (cancel_delayed_work_sync(&t->dly_wrk))
			atomic_dec(&wl->callbacks);
	spin_lock_bh(&wl->lock);
}

static void brcms_free(struct brcms_info *wl)
{
	struct brcms_timer *t, *next;
    if (wl->wlc && wl->wlc->hw->txs.runtime &&
        (brcms_txs_continuous_profile(wl->wlc->hw) || brcms_txs_capture_active(wl->wlc->hw) ||
         wl->wlc->hw->txs.runtime->lab.state == BRCMS_RAW_CLOSING))
        brcms_txs_raw_stop_sync(wl);
    brcms_quiesce_callbacks(wl);
	if (wl->pull_initialized)
		cancel_work_sync(&wl->pull_relay);
	if (wl->core_initialized)
		cancel_work_sync(&wl->core_relay);
	/* Producers have joined. This call site is remove/attach unwind, outside
	 * the wiphy mutex; .stop/remove_interface cancel under their core lock. */
	if (wl->cont_notify_initialized || wl->pull_initialized || wl->core_initialized) {
		wiphy_lock(wl->wiphy);
		brcms_pull_close(wl);
		brcms_core_quiesce(wl);
		brcms_continuous_stop_owners(wl);
		if (wl->cont_notify_initialized) {
			wiphy_delayed_work_cancel(wl->wiphy, &wl->ba_work);
			wiphy_work_cancel(wl->wiphy, &wl->cont_notify);
		}
		wiphy_unlock(wl->wiphy);
	}
	/* free ucode data */
	if (wl->fw.fw_cnt)
		brcms_ucode_data_free(&wl->ucode);
	if (wl->irq)
		free_irq(wl->irq, wl);

	/* kill dpc */
	tasklet_kill(&wl->tasklet);
	/* IRQ/DPC are now joined; settle any final known completion that
	 * arrived after the first closure. No relay can be rearmed. */
	if (wl->core_initialized) {
		wiphy_lock(wl->wiphy);
		brcms_core_close(wl);
		wiphy_unlock(wl->wiphy);
	}

	if (wl->pub) {
		brcms_debugfs_detach(wl->pub);
		brcms_c_module_unregister(wl->pub, "linux", wl);
	}

	/* free common resources */
	if (wl->wlc) {
		brcms_txs_raw_free(wl->wlc->hw);
		brcms_c_detach(wl->wlc);
		wl->wlc = NULL;
		wl->pub = NULL;
	}

	/* virtual interface deletion is deferred so we cannot spinwait */

	/* wait for all pending callbacks to complete */
	while (atomic_read(&wl->callbacks) > 0)
		schedule();

	/* free timers */
	for (t = wl->timers; t; t = next) {
		next = t->next;
#ifdef DEBUG
		kfree(t->name);
#endif
		kfree(t);
	}
	kvfree(wl->stream_peers);
	wl->stream_peers = NULL;
}

/*
* called from both kernel as from this kernel module (error flow on attach)
* precondition: perimeter lock is not acquired.
*/
static void brcms_remove(struct bcma_device *pdev)
{
	struct ieee80211_hw *hw = bcma_get_drvdata(pdev);
	struct brcms_info *wl = hw->priv;

	if (wl->wlc) {
		brcms_led_unregister(wl);
		wiphy_rfkill_set_hw_state(wl->pub->ieee_hw->wiphy, false);
		wiphy_rfkill_stop_polling(wl->pub->ieee_hw->wiphy);
		ieee80211_unregister_hw(hw);
	}

	cancel_delayed_work_sync(&wl->stream_watchdog);
	cancel_work_sync(&wl->stream_drain);
	brcms_free(wl);

	bcma_set_drvdata(pdev, NULL);
	ieee80211_free_hw(hw);
}

/*
 * Precondition: Since this function is called in brcms_pci_probe() context,
 * no locking is required.
 */
static void brcms_release_fw(struct brcms_info *wl)
{
	int i;
	for (i = 0; i < MAX_FW_IMAGES; i++) {
		release_firmware(wl->fw.fw_bin[i]);
		release_firmware(wl->fw.fw_hdr[i]);
	}
}

/*
 * Precondition: Since this function is called in brcms_pci_probe() context,
 * no locking is required.
 */
static int brcms_request_fw(struct brcms_info *wl, struct bcma_device *pdev)
{
	int status;
	struct device *device = &pdev->dev;
	char fw_name[100];
	int i;

	memset(&wl->fw, 0, sizeof(struct brcms_firmware));
	for (i = 0; i < MAX_FW_IMAGES; i++) {
		if (brcms_firmwares[i] == NULL)
			break;
		sprintf(fw_name, "%s-%d.fw", brcms_firmwares[i],
			UCODE_LOADER_API_VER);
		status = request_firmware(&wl->fw.fw_bin[i], fw_name, device);
		if (status) {
			wiphy_err(wl->wiphy, "%s: fail to load firmware %s\n",
				  KBUILD_MODNAME, fw_name);
			return status;
		}
		sprintf(fw_name, "%s_hdr-%d.fw", brcms_firmwares[i],
			UCODE_LOADER_API_VER);
		status = request_firmware(&wl->fw.fw_hdr[i], fw_name, device);
		if (status) {
			wiphy_err(wl->wiphy, "%s: fail to load firmware %s\n",
				  KBUILD_MODNAME, fw_name);
			return status;
		}
		wl->fw.hdr_num_entries[i] =
		    wl->fw.fw_hdr[i]->size / (sizeof(struct firmware_hdr));
	}
	wl->fw.fw_cnt = i;
	status = brcms_ucode_data_init(wl, &wl->ucode);
	brcms_release_fw(wl);
	return status;
}

/* Per-peer stream state lives in the device pool, never in mac80211 STA
 * storage. All lookups and queue ownership changes hold wl->lock. Only the
 * two device work items are scheduled; peer state contains no work objects. */
static struct brcms_exp_peer *brcms_stream_peer(struct ieee80211_sta *sta)
{
	struct brcms_sta_priv *sp;
	if (!sta)
		return NULL;
	sp = (void *)sta->drv_priv;
	return sp->peer;
}

/* All multi-RXBA state is protected by wl->lock. Never dereference a
 * stored STA pointer in RX DPC or teardown: it is identity only.
 */
static void brcms_rxba_multi_clear_peer(struct brcms_exp_peer *p)
{
 u8 slot = p->tx.slot;

 if (slot >= BRCMS_STREAM_PEERS)
  return;
 memset(&p->rxba, 0, sizeof(p->rxba));
 rxba_multi_active[slot] = 0;
}

static void brcms_rxba_multi_clear_all(struct brcms_info *wl)
{
 unsigned int i;

 if (!experimental_43224_rxba_multi || !wl->stream_peers)
  return;
 for (i = 0; i < BRCMS_STREAM_PEERS; i++) {
  struct brcms_exp_peer *p = &wl->stream_peers[i];

  /* A detached slot may be kept around for DMA owner completion. */
  memset(&p->rxba, 0, sizeof(p->rxba));
  rxba_multi_active[i] = 0;
 }
}

static bool brcms_rxba_multi_peer_valid(struct brcms_info *wl,
                                        const struct brcms_exp_peer *p,
                                        const struct ieee80211_sta *sta)
{
 u8 slot;

 if (!p || !wl->stream_peers || !sta || !p->used || p->detached ||
     p->tx.sta != sta || p->tx.scb != &p->scb)
  return false;
 slot = p->tx.slot;
 return slot < BRCMS_STREAM_PEERS && p == &wl->stream_peers[slot] &&
        wl->stream_assoc_generation[slot] != 0;
}

/* Negotiation only: firmware BA response across peers is not validated.
 * No TX BA operational or PS-awake requirement: these are RX sessions.
 */
static int brcms_rxba_multi_start(struct brcms_info *wl,
                                  struct ieee80211_vif *vif,
                                  struct ieee80211_ampdu_params *params)
{
 struct ieee80211_sta *sta = params->sta;
 struct brcms_exp_peer *p = NULL;
 struct bcma_device *core;
 unsigned int slot;
 int ret = -EOPNOTSUPP;

 spin_lock_bh(&wl->lock);
 if (sta && wl->stream_peers)
  p = brcms_stream_peer(sta);
 if (!experimental_43224_rxba_multi || !wl->experimental_tx4_enabled ||
     !wl->stream_peers || !wl->wlc || !wl->wlc->hw ||
     !wl->pub || !wl->pub->ieee_hw || !wl->pub->up || wl->mute_tx ||
     wl->stream_stopping || wl->stream_fault ||
     !wl->experimental_ht40_active || !vif ||
     wl->wlc->vif != vif ||
     vif->type != NL80211_IFTYPE_AP || !sta ||
     params->tid != 0 || params->amsdu ||
     params->buf_size < 1 || params->buf_size > 64 ||
     params->ssn >= 4096 ||
     wl->pub->ieee_hw->conf.chandef.width != NL80211_CHAN_WIDTH_40 ||
     !wl->pub->ieee_hw->conf.chandef.chan ||
     wl->pub->ieee_hw->conf.chandef.chan->center_freq != 5180 ||
     wl->pub->ieee_hw->conf.chandef.center_freq1 != 5190 ||
     !sta->deflink.ht_cap.ht_supported ||
     !(sta->deflink.ht_cap.cap & IEEE80211_HT_CAP_SUP_WIDTH_20_40) ||
     sta->deflink.bandwidth < IEEE80211_STA_RX_BW_40)
  goto out;
 core = wl->wlc->hw->d11core;
 if (!core || core->bus->chipinfo.id != BCMA_CHIP_ID_BCM43224 ||
     core->bus->chipinfo.rev != 1 || core->id.rev != 23 ||
     !wl->wlc->band || wl->wlc->band->phytype != PHY_TYPE_N ||
     wl->wlc->band->phyrev != 6)
  goto out;
 if (!brcms_rxba_multi_peer_valid(wl, p, sta))
  goto out;
 slot = p->tx.slot;
 if (p->rxba.active) {
  ret = -EALREADY;
  goto out;
 }
 /* STOP->START on the same association is expected and permitted. The
  * mac80211 wiphy lock serializes RX START/STOP for this STA/TID.
  */
 p->rxba.sta = sta;
 p->rxba.generation = wl->stream_assoc_generation[slot];
 p->rxba.ssn = params->ssn;
 p->rxba.buf_size = params->buf_size;
 ether_addr_copy(p->rxba.mac, sta->addr);
 p->rxba.active = true;
 rxba_multi_generation[slot] = p->rxba.generation;
 rxba_multi_active[slot] = 1;
 rxba_multi_accepts[slot]++;
 ret = 0;
out:
 if (ret && brcms_rxba_multi_peer_valid(wl, p, sta))
  rxba_multi_rejects[p->tx.slot]++;
 spin_unlock_bh(&wl->lock);
 return ret;
}

/* RX_STOP must succeed. Do not dereference params->sta: it can refer to a
 * disappearing STA. A current generation/identity match is mandatory.
 */
static int brcms_rxba_multi_stop(struct brcms_info *wl,
                                 struct ieee80211_ampdu_params *params)
{
 unsigned int i;

 if (params->tid != 0)
  return 0;
 spin_lock_bh(&wl->lock);
 for (i = 0; wl->stream_peers && i < BRCMS_STREAM_PEERS; i++) {
  struct brcms_exp_peer *p = &wl->stream_peers[i];

  if (!p->rxba.active || p->rxba.sta != params->sta ||
      !brcms_rxba_multi_peer_valid(wl, p, params->sta) ||
      p->rxba.generation != wl->stream_assoc_generation[i])
   continue;
  brcms_rxba_multi_clear_peer(p);
  rxba_multi_stops[i]++;
  break;
 }
 spin_unlock_bh(&wl->lock);
 return 0;
}

static void brcms_rxba_multi_note(struct brcms_info *wl,
                                  struct ieee80211_hdr *hdr,
                                  struct d11rxhdr *rxh)
{
 unsigned int i;
 u8 tid;

 if (!experimental_43224_rxba_multi || !wl->stream_peers ||
     wl->stream_fault || wl->stream_stopping || !wl->pub->up ||
     !wl->wlc->vif || wl->wlc->vif->type != NL80211_IFTYPE_AP ||
     (rxh->RxStatus1 & (RXS_FCSERR | RXS_DECERR)) ||
     !ieee80211_is_data_qos(hdr->frame_control))
  return;
 tid = ieee80211_get_qos_ctl(hdr)[0] & IEEE80211_QOS_CTL_TID_MASK;
 if (tid != 0)
  return;
 for (i = 0; i < BRCMS_STREAM_PEERS; i++) {
  struct brcms_exp_peer *p = &wl->stream_peers[i];

  if (!p->rxba.active || !p->used || p->detached ||
      p->tx.slot != i || p->tx.sta != p->rxba.sta ||
      p->rxba.generation != wl->stream_assoc_generation[i] ||
      !ether_addr_equal(hdr->addr2, p->rxba.mac))
   continue;
  rxba_multi_qos[i]++;
  if (rxh->RxStatus2 & RXS_AGGTYPE_MASK)
   rxba_multi_agg_nonzero[i]++;
  return;
 }
}

/* Called under wl->lock. RX BA state never borrows TX BA/TID state. */
static void brcms_rxba_invalidate(struct brcms_info *wl,
                                 struct ieee80211_sta *sta)
{
	if (wl->rxba_sta != sta)
		return;
	wl->rxba_tids = 0;
	rxba_active_tids = 0;
	wl->rxba_sta = NULL;
	/* rxba_claimed deliberately stays true until module unload. */
}

/* Decision only: does not configure firmware BlockAck responder. */
static bool brcms_rxba_eligible(struct brcms_info *wl,
                                struct ieee80211_vif *vif,
                                struct ieee80211_ampdu_params *params)
{
	struct ieee80211_sta *sta = params->sta;
	struct brcms_exp_peer *p;
	struct brcms_sta_priv *sp;
	u8 target[ETH_ALEN];
	u16 tid = params->tid;

	if (!experimental_43224_rxba || !experimental_43224_rxba_sta[0] ||
	    !mac_pton(experimental_43224_rxba_sta, target) ||
	    !is_valid_ether_addr(target) ||
	    !wl->experimental_tx4_enabled || !brcms_ht40_target(wl) ||
	    !wl->experimental_ht40_active ||
	    !wl->pub->up || wl->mute_tx || wl->stream_fault ||
	    wl->stream_stopping || !vif || vif->type != NL80211_IFTYPE_AP ||
	    !sta || !ether_addr_equal(sta->addr, target) ||
	    tid >= IEEE80211_FIRST_TSPEC_TSID ||
	    tid != experimental_43224_rxba_tid ||
	    params->amsdu || params->buf_size < 1 || params->buf_size > 64 ||
	    !wl->pub->ieee_hw ||
	    wl->pub->ieee_hw->conf.chandef.width != NL80211_CHAN_WIDTH_40 ||
	    !wl->pub->ieee_hw->conf.chandef.chan ||
	    wl->pub->ieee_hw->conf.chandef.chan->center_freq != 5180 ||
	    wl->pub->ieee_hw->conf.chandef.center_freq1 != 5190 ||
	    !sta->deflink.ht_cap.ht_supported ||
	    !(sta->deflink.ht_cap.cap & IEEE80211_HT_CAP_SUP_WIDTH_20_40) ||
	    sta->deflink.bandwidth < IEEE80211_STA_RX_BW_40)
		return false;

	sp = (void *)sta->drv_priv;
	p = sp->peer;
	if (!p || !p->used || p->detached || p->tx.sta != sta ||
	    p->tx.quiescing || p->tx.slot >= BRCMS_STREAM_PEERS ||
	    &p->scb != p->tx.scb)
		return false;

	if (wl->rxba_claimed)
		return wl->rxba_sta == sta && wl->rxba_slot == p->tx.slot &&
		       wl->rxba_generation == wl->stream_assoc_generation[p->tx.slot];

	return true;
}

/* One STA association per module lifetime; one RX TID at a time. */
static int brcms_rxba_start(struct brcms_info *wl,
                            struct ieee80211_vif *vif,
                            struct ieee80211_ampdu_params *params)
{
	struct ieee80211_sta *sta = params->sta;
	struct brcms_exp_peer *p;
	int ret = -EOPNOTSUPP;

	spin_lock_bh(&wl->lock);
	if (!brcms_rxba_eligible(wl, vif, params))
		goto out;
	if (wl->rxba_tids & BIT(params->tid)) {
		ret = -EALREADY;
		goto out;
	}
	/* Legacy host-only single-target trial; multi-session firmware BA
	 * response behavior is unknown, not disproved by scratch registers.
	 */
	if (wl->rxba_tids) {
		ret = -EBUSY;
		goto out;
	}
	p = brcms_stream_peer(sta);
	if (!wl->rxba_claimed) {
		wl->rxba_sta = sta;
		wl->rxba_slot = p->tx.slot;
		wl->rxba_generation = wl->stream_assoc_generation[p->tx.slot];
		rxba_bound_generation = wl->rxba_generation;
		wl->rxba_claimed = true;
	}
	wl->rxba_tids |= BIT(params->tid);
	rxba_active_tids = wl->rxba_tids;
	rxba_accepts++;
	ret = 0;
out:
	if (ret)
		rxba_rejects++;
	spin_unlock_bh(&wl->lock);
	return ret;
}

/* mac80211 requires RX_STOP to succeed, including after STA disappearance. */
static int brcms_rxba_stop(struct brcms_info *wl,
                           struct ieee80211_ampdu_params *params)
{
	spin_lock_bh(&wl->lock);
	if (params->sta == wl->rxba_sta &&
	    params->tid < IEEE80211_FIRST_TSPEC_TSID &&
	    (wl->rxba_tids & BIT(params->tid))) {
		wl->rxba_tids &= ~BIT(params->tid);
		rxba_active_tids = wl->rxba_tids;
		rxba_stops++;
	}
	spin_unlock_bh(&wl->lock);
	return 0;
}

/* Diagnostic only; called on the RX DPC path under wl->lock.
 * RxStatus2 aggregate-type is undocumented here: nonzero != proof of BA.
 */
void brcms_rxba_note(struct brcms_c_info *wlc, struct ieee80211_hdr *hdr,
                     struct d11rxhdr *rxh)
{
	struct brcms_info *wl = wlc->wl;
	u8 tid;
	if (experimental_43224_rxba_multi) {
		brcms_rxba_multi_note(wl, hdr, rxh);
		return;
	}
	if (!wl->rxba_sta || !wl->rxba_tids ||
	    (rxh->RxStatus1 & (RXS_FCSERR | RXS_DECERR)) ||
	    !ieee80211_is_data_qos(hdr->frame_control) ||
	    !ether_addr_equal(hdr->addr2, wl->rxba_sta->addr))
		return;
	tid = ieee80211_get_qos_ctl(hdr)[0] & IEEE80211_QOS_CTL_TID_MASK;
	if (tid >= IEEE80211_FIRST_TSPEC_TSID ||
	    !(wl->rxba_tids & BIT(tid)))
		return;
	rxba_qos_mpdu++;
	if (rxh->RxStatus2 & RXS_AGGTYPE_MASK)
		rxba_aggstatus_nonzero++;
	if (rxh->RxStatus1 & RXS_RESPFRAMETX)
		rxba_respflag++;
}

/* This is a device-wide AC_BE gate, not per-peer mac80211 TXQ flow
 * control. Under wl->lock, latch at 60 and release only after every
 * eligible/awake peer has drained to <=32. A sleeping, stopped or detached
 * peer cannot hold the whole BE AC stopped indefinitely.
 * Counters count latch transitions, not direct mac80211 queue operations.
 */
static unsigned int stream_raw_be_pressure_on;
static unsigned int stream_raw_be_pressure_off;
module_param(stream_raw_be_pressure_on, uint, 0444);
module_param(stream_raw_be_pressure_off, uint, 0444);

static unsigned int brcms_peer_span(const struct brcms_info *wl)
{
	lockdep_assert_held(&wl->lock);
	return min_t(unsigned int, wl->stream_span, BRCMS_STREAM_PEERS);
}

bool brcms_stream_raw_be_pressure(struct brcms_c_info *wlc)
{
	struct brcms_info *wl = wlc->wl;
	bool high = false, above_low = false;
	unsigned int i, slots;

	if (!wl->experimental_tx4_enabled || !wl->stream_peers)
		return false;
	slots = brcms_peer_span(wl);
	for (i = 0; i < slots; i++) {
		struct brcms_exp_peer *p = &wl->stream_peers[i];
		struct brcms_exp_tx4 *e = &p->tx;

		if (!p->used || p->detached || e->quiescing ||
		    !e->operational || e->ps_sleeping)
			continue;
		if (e->n_pending >= BRCMS_STREAM_RAW_HIGH)
			high = true;
		if (e->n_pending > BRCMS_STREAM_RAW_LOW)
			above_low = true;
	}
	if (wl->stream_raw_be_blocked) {
		if (!above_low) {
			wl->stream_raw_be_blocked = false;
			stream_raw_be_pressure_off++;
		}
	} else if (high) {
		wl->stream_raw_be_blocked = true;
		stream_raw_be_pressure_on++;
	}
	return wl->stream_raw_be_blocked;
}

/* Caller holds wl->lock. This is per-association TX entitlement only;
 * it does not allocate a second physical FIFO or enable RX aggregation.
 * STOP permanently consumes this association's claim, while sta_add of a
 * different association reinitializes its slot before incrementing generation.
 */
static void brcms_sgi40_multi_claim(struct brcms_info *wl,
                                   struct brcms_exp_peer *p,
                                   struct ieee80211_sta *sta)
{
    struct bcma_device *core = wl->wlc->hw->d11core;
    struct ieee80211_hw *hw = wl->pub->ieee_hw;
    struct brcms_exp_tx4 *e = &p->tx;
    u16 cap = sta->deflink.ht_cap.cap;

    if (!experimental_43224_sgi40_multi_tx ||
        !experimental_43224_sgi40 ||
        !experimental_43224_sgi40_mcs15 || experimental_43224_rxba ||
        experimental_43224_sgi40_sta[0] ||
        !wl->experimental_tx4_enabled || !wl->experimental_ht40_active ||
        !wl->pub->up || wl->mute_tx || wl->stream_fault ||
        wl->stream_stopping || !wl->wlc->vif ||
        wl->wlc->vif->type != NL80211_IFTYPE_AP ||
        !hw || hw->conf.chandef.width != NL80211_CHAN_WIDTH_40 ||
        !hw->conf.chandef.chan ||
        hw->conf.chandef.chan->center_freq != 5180 ||
        hw->conf.chandef.center_freq1 != 5190 ||
        !core || core->bus->chipinfo.id != BCMA_CHIP_ID_BCM43224 ||
        core->bus->chipinfo.rev != 1 || core->id.rev != 23 ||
        wl->wlc->band->phytype != PHY_TYPE_N ||
        wl->wlc->band->phyrev != 6 ||
        !sta->deflink.ht_cap.ht_supported ||
        !(cap & IEEE80211_HT_CAP_SUP_WIDTH_20_40) ||
        !(cap & IEEE80211_HT_CAP_SGI_40) ||
        sta->deflink.bandwidth < IEEE80211_STA_RX_BW_40 ||
        !p->used || p->detached || p->sgi40_multi_claim_consumed ||
        p->sgi40_eligible || e->slot >= BRCMS_STREAM_PEERS ||
        e->sta != sta || e->scb != &p->scb ||
        ((struct brcms_sta_priv *)sta->drv_priv)->peer != p ||
        e->quiescing || e->ps_sleeping || !e->started ||
        !e->operational || !wl->stream_assoc_generation[e->slot])
        return;

    p->sgi40_multi_claim_consumed = true;
    p->sgi40_generation = wl->stream_assoc_generation[e->slot];
    p->sgi40_eligible = true;
}

/* Legacy single-target claim stays one-use-per-device/module lifetime.
 * Multi-TX is a separate, explicitly selected branch, never an implicit
 * alternative when the exact target MAC is missing.
 */
static void brcms_sgi40_claim(struct brcms_info *wl,
                             struct brcms_exp_peer *p,
                             struct ieee80211_sta *sta)
{
    struct bcma_device *core = wl->wlc->hw->d11core;
    u8 target[ETH_ALEN];
    u16 cap = sta->deflink.ht_cap.cap;

    if (experimental_43224_sgi40_multi_tx) {
        brcms_sgi40_multi_claim(wl, p, sta);
        return;
    }
    if (!experimental_43224_sgi40 || wl->sgi40_claim_consumed ||
        !experimental_43224_sgi40_sta[0] ||
        !mac_pton(experimental_43224_sgi40_sta, target) ||
        !is_valid_ether_addr(target) ||
        !ether_addr_equal(target, sta->addr) ||
        !wl->experimental_tx4_enabled || !wl->experimental_ht40_active ||
        wl->stream_fault || wl->stream_stopping || !wl->pub->up ||
        !core || core->bus->chipinfo.id != BCMA_CHIP_ID_BCM43224 ||
        core->bus->chipinfo.rev != 1 || core->id.rev != 23 ||
        wl->wlc->band->phytype != PHY_TYPE_N ||
        wl->wlc->band->phyrev != 6 ||
        !sta->deflink.ht_cap.ht_supported ||
        !(cap & IEEE80211_HT_CAP_SUP_WIDTH_20_40) ||
        !(cap & IEEE80211_HT_CAP_SGI_40) ||
        sta->deflink.bandwidth < IEEE80211_STA_RX_BW_40 ||
        !p->used || p->detached || p->tx.quiescing ||
        !p->tx.started || !p->tx.operational || p->tx.sta != sta)
        return;
    wl->sgi40_claim_consumed = true;
    p->sgi40_eligible = true;
    p->sgi40_generation = wl->stream_assoc_generation[p->tx.slot];
    stream_sgi40_claim_generation = p->sgi40_generation;
}

/* Real descriptor gate; caller holds wl->lock and this gate is deliberately
 * read-only with respect to tx_info and DMA/cookie state. Every PPDU is
 * independently gated. Primary is SGI, fallback stays LGI.
 */
bool brcms_sgi40_tx_allowed(struct brcms_c_info *wlc, struct scb *scb,
                            struct sk_buff *skb, bool peer40)
{
    struct brcms_info *wl = wlc->wl;
    struct brcms_exp_peer *p = wl->stream_build_peer;
    struct brcms_exp_tx4 *e;
    struct ieee80211_sta *sta;
    struct ieee80211_tx_info *ti = IEEE80211_SKB_CB(skb);
    struct ieee80211_hdr *hdr = (void *)skb->data;
    struct ieee80211_hw *hw = wl->pub->ieee_hw;
    u16 cap;
    unsigned int i;

    if (!experimental_43224_sgi40 ||
        (!experimental_43224_sgi40_multi_tx &&
         !experimental_43224_sgi40_sta[0]) ||
        !wl->experimental_tx4_enabled || !wl->experimental_ht40_active ||
        !wl->pub->up || wl->stream_fault || wl->stream_stopping ||
        !p || !p->sgi40_eligible || !p->used || p->detached || !peer40 ||
        !hw || hw->conf.chandef.width != NL80211_CHAN_WIDTH_40 ||
        !hw->conf.chandef.chan ||
        hw->conf.chandef.chan->center_freq != 5180 ||
        hw->conf.chandef.center_freq1 != 5190)
        return false;
    e = &p->tx;
    sta = e->sta;
    if (!sta || !e->operational || !e->started || e->quiescing ||
        e->ps_sleeping || e->scb != scb || &p->scb != scb ||
        e->slot >= BRCMS_STREAM_PEERS ||
        p->sgi40_generation != wl->stream_assoc_generation[e->slot] ||
        (!experimental_43224_sgi40_multi_tx &&
         p->sgi40_generation != stream_sgi40_claim_generation) ||
        ((struct brcms_sta_priv *)sta->drv_priv)->peer != p ||
        !(ti->flags & IEEE80211_TX_CTL_AMPDU) ||
        !ieee80211_is_data_qos(hdr->frame_control) ||
        is_multicast_ether_addr(hdr->addr1) ||
        !ether_addr_equal(hdr->addr1, sta->addr) ||
        (skb->priority != e->tid) ||
        ieee80211_get_tid(hdr) != e->tid ||
        (ti->flags & IEEE80211_TX_CTL_ASSIGN_SEQ) ||
        BRCMS_STF_SS_STBC_TX(wlc, scb))
        goto denied;
    if (experimental_43224_sgi40_multi_tx) {
        struct bcma_device *core = wlc->hw->d11core;

        if (experimental_43224_rxba ||
            experimental_43224_sgi40_sta[0] ||
            !wl->wlc->vif ||
            wl->wlc->vif->type != NL80211_IFTYPE_AP ||
            !core || core->bus->chipinfo.id != BCMA_CHIP_ID_BCM43224 ||
            core->bus->chipinfo.rev != 1 || core->id.rev != 23 ||
            wlc->band->phytype != PHY_TYPE_N ||
            wlc->band->phyrev != 6 ||
            !p->sgi40_multi_claim_consumed)
            goto denied;
    }
    cap = sta->deflink.ht_cap.cap;
    if (!sta->deflink.ht_cap.ht_supported ||
        !(cap & IEEE80211_HT_CAP_SUP_WIDTH_20_40) ||
        !(cap & IEEE80211_HT_CAP_SGI_40) ||
        sta->deflink.bandwidth < IEEE80211_STA_RX_BW_40)
        goto denied;
    if (experimental_43224_adaptive_rate) {
        bool probe = !!(ti->flags & IEEE80211_TX_CTL_RATE_CTRL_PROBE);
        bool minstrel_sgi = !!(ti->control.rates[0].flags & IEEE80211_TX_RC_SHORT_GI);

        if (probe && !minstrel_sgi)
            goto denied;
        if (!probe && !minstrel_sgi &&
            (ti->control.rates[0].idx < 12 ||
             (p->ux_sgi_backoff_until &&
              time_before(jiffies, p->ux_sgi_backoff_until))))
            goto denied;
    }
    for (i = 0; i < 2; i++) {
        const struct ieee80211_tx_rate *r = &ti->control.rates[i];
        int max_mcs = (i == 0 && experimental_43224_adaptive_rate &&
                       experimental_43224_sgi40_mcs15) ? 15 : 14;
        if (r->idx < 0 || r->idx > max_mcs ||
            !(r->flags & IEEE80211_TX_RC_MCS) ||
            !(sta->deflink.ht_cap.mcs.rx_mask[r->idx / 8] &
              BIT(r->idx % 8)))
            goto denied;
    }
    p->ux_sgi_used_in_batch = true;
    stream_sgi40_tx_requests++;
    return true;
denied:
    stream_sgi40_tx_denied++;
    return false;
}

/* Call after the full real SGI40 descriptor gate, with wl->lock held.
 * The input SGI entitlement includes peer/scb/addr1/TID/BA/generation,
 * hardware, HT40 and non-STBC checks; no early raw-queue mutation.
 * In daily-UX adaptive mode, never hijack lower Minstrel MCS (0..13),
 * non-MCS15 probes, or peers currently in retry/BAR backoff.
 */
bool brcms_sgi40_mcs15_allowed(struct brcms_c_info *wlc,
                               struct sk_buff *skb,
                               bool sgi40_entitled)
{
    struct brcms_info *wl = wlc->wl;
    struct brcms_exp_peer *p;
    struct ieee80211_sta *sta;
    struct ieee80211_tx_info *ti;

    if (!experimental_43224_sgi40_mcs15 || !sgi40_entitled) {
        return false;
    }
    p = wl->stream_build_peer;
    if (!p || !p->sgi40_eligible || !p->used || p->detached ||
        !p->tx.started || !p->tx.operational || p->tx.quiescing ||
        p->tx.slot >= BRCMS_STREAM_PEERS ||
        p->sgi40_generation != wl->stream_assoc_generation[p->tx.slot])
        goto deny;
    sta = p->tx.sta;
    if (!sta || !skb || !sta->deflink.ht_cap.ht_supported ||
        !(sta->deflink.ht_cap.mcs.rx_mask[1] & BIT(7)))
        goto deny;
    ti = IEEE80211_SKB_CB(skb);
    if (experimental_43224_adaptive_rate) {
        if (ti->flags & IEEE80211_TX_CTL_RATE_CTRL_PROBE) {
            if (ti->control.rates[0].idx != 15)
                goto deny;
        } else {
            if (ti->control.rates[0].idx < 14)
                goto deny;
            if (ti->control.rates[0].idx == 14 &&
                p->ux_mcs15_backoff_until &&
                time_before(jiffies, p->ux_mcs15_backoff_until))
                goto deny;
        }
    }
    /* Static HT capabilities do not describe the STA's current RX NSS.
     * Check live link state for each descriptor, not just at BA claim.
     * An unknown (zero) NSS or SMPS mode must never authorize 2SS.
     */
    if (READ_ONCE(sta->deflink.rx_nss) < 2)
        goto deny;
    switch (READ_ONCE(sta->deflink.smps_mode)) {
    case IEEE80211_SMPS_OFF:
        break;
    case IEEE80211_SMPS_DYNAMIC:
        /* Minstrel permits 2SS dynamic-SMPS rates only behind RTS/CTS.
         * Respect the primary rate's explicit protection request. The
         * TX4 path makes the first MPDU's RTS effective for the AMPDU.
         * Never infer protection from a fallback rate or a CTS-only flag.
         */
        if (!(ti->control.rates[0].flags &
              IEEE80211_TX_RC_USE_RTS_CTS))
            goto deny;
        break;
    default:
        /* STATIC and AUTOMATIC are not valid 2SS TX entitlements. */
        goto deny;
    }
    /* MCS15 is 2 spatial streams; reject a degraded one-chain state. */
    if (wlc->stf->txstreams < 2 ||
        !(wlc->band->hw_rateset.mcs[15 / 8] & BIT(15 % 8)) ||
        (wlc->mimo_40txbw != AUTO &&
         wlc->mimo_40txbw != PHY_TXC1_BW_40MHZ))
        goto deny;
    p->ux_mcs15_used_in_batch = true;
    stream_sgi40_mcs15_requests++;
    return true;
deny:
    stream_sgi40_mcs15_denied++;
    return false;
}

/* Cookies are unique for this device/module lifetime. Exhaustion closes the
 * gate rather than allowing an old DMA/status token to alias a new batch. */
struct brcms_pipeline_stat {
 u32 unit, generation, publish_cookie, terminal_cookie;
 u64 published, terminals, overlap_published, blocked_episodes, blocked_ns;
};
static struct brcms_pipeline_stat stream_pipeline_stats[BRCMS_STREAM_PEERS];
#define BRCMS_PIPELINE_EVENTS 16
struct brcms_pipeline_event {
 u64 sequence, ns;
 u32 kind, unit, slot, generation, cookie, others;
};
static struct brcms_pipeline_event stream_pipeline_events[BRCMS_PIPELINE_EVENTS];
static u64 stream_pipeline_event_sequence;
static DEFINE_SPINLOCK(stream_pipeline_diag_lock);
static u64 stream_pipeline_epoch_ns;
static bool stream_pipeline_multiple_units;

/* No identifiers or payload; generation/cookie are module-lifetime tokens.
 * Durations are lower bounds from first observed eligible/cap-full check to
 * the actual release edge. They exclude eligibility before that check. */
static void brcms_pipeline_record(struct brcms_info *wl, struct brcms_exp_tx4 *e,
                                  unsigned int kind, unsigned int others, u64 ns)
{
 struct brcms_pipeline_stat *st = &stream_pipeline_stats[e->slot];
 unsigned long flags;
 spin_lock_irqsave(&stream_pipeline_diag_lock, flags);
 if (st->generation && st->unit != wl->pub->unit)
  stream_pipeline_multiple_units = true;
 if (st->generation != wl->stream_assoc_generation[e->slot] || st->unit != wl->pub->unit) {
  memset(st, 0, sizeof(*st));
  st->unit = wl->pub->unit;
  st->generation = wl->stream_assoc_generation[e->slot];
 }
 if (kind == 1) {
  st->published++;
  st->overlap_published += !!others;
  st->publish_cookie = e->cookie;
 } else if (kind == 2) {
  st->terminals++;
  st->terminal_cookie = e->cookie;
 } else if (kind == 3) {
  st->blocked_episodes++;
 } else if (kind == 4) {
  st->blocked_ns += ns;
 }
 if ((kind == 1 || kind == 2) && stream_pipeline_event_sequence != U64_MAX) {
  struct brcms_pipeline_event *ev;
  u64 sequence = ++stream_pipeline_event_sequence;
  ev = &stream_pipeline_events[(sequence - 1) % BRCMS_PIPELINE_EVENTS];
  ev->sequence = sequence;
  ev->ns = ktime_get_ns();
  ev->kind = kind;
  ev->unit = wl->pub->unit;
  ev->slot = e->slot;
  ev->generation = wl->stream_assoc_generation[e->slot];
  ev->cookie = e->cookie;
  ev->others = others;
 }
 spin_unlock_irqrestore(&stream_pipeline_diag_lock, flags);
}

static void brcms_pipeline_unblock(struct brcms_info *wl, struct brcms_exp_tx4 *e)
{
 if (e->owner_block_since_ns) {
  brcms_pipeline_record(wl, e, 4, 0, ktime_get_ns() - e->owner_block_since_ns);
  e->owner_block_since_ns = 0;
 }
}

static void brcms_pipeline_unblock_all(struct brcms_info *wl)
{
 unsigned int i;
 for (i = 0; wl->stream_peers && i < BRCMS_STREAM_PEERS; i++)
  brcms_pipeline_unblock(wl, &wl->stream_peers[i].tx);
}

static int brcms_pipeline_snapshot_get(char *buffer, const struct kernel_param *kp)
{
 unsigned int i;
 unsigned long flags;
 int len;
 bool comma = false, truncated = false;
 u64 begin = ktime_get_ns();
 (void)kp;
 spin_lock_irqsave(&stream_pipeline_diag_lock, flags);
 len = scnprintf(buffer, PAGE_SIZE,
  "{\"schema\":1,\"module_epoch_ns\":%llu,\"begin_ns\":%llu,\"mode\":%u,"
  "\"multiple_units\":%s,\"dma_vs_cpu_held\":\"unknown\",\"raw_pressure_wait\":\"unmeasured\","
  "\"row_fields\":[\"unit\",\"slot\",\"generation\",\"published\",\"terminals\","
  "\"overlap_published\",\"blocked_episodes\",\"blocked_ns_lower_bound\","
  "\"last_publish_cookie\",\"last_terminal_cookie\"],\"rows\":[",
  stream_pipeline_epoch_ns, begin, experimental_43224_stream_owner_mode,
  stream_pipeline_multiple_units ? "true" : "false");
 for (i = 0; i < BRCMS_STREAM_PEERS; i++) {
  struct brcms_pipeline_stat *st = &stream_pipeline_stats[i];
  if (!st->generation)
   continue;
  if (len > PAGE_SIZE - 320) {
   truncated = true;
   break;
  }
  len += scnprintf(buffer + len, PAGE_SIZE - len,
   "%s[%u,%u,%u,%llu,%llu,%llu,%llu,%llu,%u,%u]", comma ? "," : "",
   st->unit, i, st->generation, st->published, st->terminals,
   st->overlap_published, st->blocked_episodes, st->blocked_ns,
   st->publish_cookie, st->terminal_cookie);
  comma = true;
 }
 len += scnprintf(buffer + len, PAGE_SIZE - len,
  "],\"event_total\":%llu,\"event_fields\":[\"sequence\",\"ns\",\"kind_publish1_terminal2\","
  "\"unit\",\"slot\",\"generation\",\"cookie\",\"other_owners_at_publish\"],\"events\":[",
  stream_pipeline_event_sequence);
 comma = false;
 for (i = 0; i < BRCMS_PIPELINE_EVENTS; i++) {
  u64 first = stream_pipeline_event_sequence > BRCMS_PIPELINE_EVENTS ?
              stream_pipeline_event_sequence - BRCMS_PIPELINE_EVENTS + 1 : 1;
  u64 sequence = first + i;
  struct brcms_pipeline_event *ev;
  if (sequence > stream_pipeline_event_sequence)
   break;
  if (len > PAGE_SIZE - 280) {
   truncated = true;
   break;
  }
  ev = &stream_pipeline_events[(sequence - 1) % BRCMS_PIPELINE_EVENTS];
  len += scnprintf(buffer + len, PAGE_SIZE - len,
   "%s[%llu,%llu,%u,%u,%u,%u,%u,%u]", comma ? "," : "",
   ev->sequence, ev->ns, ev->kind, ev->unit, ev->slot,
   ev->generation, ev->cookie, ev->others);
  comma = true;
 }
 spin_unlock_irqrestore(&stream_pipeline_diag_lock, flags);
 return len + scnprintf(buffer + len, PAGE_SIZE - len,
  "],\"truncated\":%s,\"end_ns\":%llu}\n", truncated ? "true" : "false", ktime_get_ns());
}
static const struct kernel_param_ops brcms_pipeline_snapshot_ops = {
 .get = brcms_pipeline_snapshot_get,
};
module_param_cb(stream_pipeline_snapshot, &brcms_pipeline_snapshot_ops, NULL, 0444);
MODULE_PARM_DESC(stream_pipeline_snapshot, "Q26 per-generation logical owner mechanism counters; DMA/held split unknown");

static bool brcms_stream_next_cookie(struct brcms_info *wl, u32 *cookie)
{
 if (wl->stream_cookie == U32_MAX) {
  brcms_exp_tx4_poison(wl->wlc, "owner cookie exhausted");
  return false;
 }
 *cookie = ++wl->stream_cookie;
 return true;
}

static unsigned int brcms_stream_owner_count(struct brcms_info *wl)
{
 unsigned int i, count = 0;
 for (i = 0; wl->stream_peers && i < BRCMS_STREAM_PEERS; i++)
  if (wl->stream_peers[i].used && (wl->stream_peers[i].tx.submitted ||
      wl->stream_peers[i].cont_stop.reserves_lease))
   count++;
 return count;
}

static bool brcms_stream_can_publish(struct brcms_info *wl, struct brcms_exp_peer *p)
{
 struct brcms_exp_tx4 *e = &p->tx;
 bool idle_continuous = brcms_txs_continuous_profile(wl->wlc->hw) &&
                        (!wl->wlc->cc.adaptive || e->n_pending) &&
                        !experimental_43224_dma_fence_validation &&
                        dma_tx_grant_ready(wl->wlc->hw);
 if (wl->stream_fault || wl->stream_stopping || !wl->pub->up ||
     !p->used || p->detached || !e->operational || e->quiescing ||
     e->ps_sleeping || e->submitted || !e->n_pending ||
     (!idle_continuous && e->n_pending < BRCMS_EXP_TX16_BATCH &&
      time_before(jiffies, e->collect_deadline))) {
  brcms_pipeline_unblock(wl, e);
  return false;
 }
 if (brcms_txs_continuous_profile(wl->wlc->hw)) {
  brcms_pipeline_unblock(wl, e);
  return (wl->wlc->cc.adaptive && idle_continuous) || dma_tx_grant_ready(wl->wlc->hw);
 }
 if (brcms_stream_owner_count(wl) >= experimental_43224_stream_owner_mode) {
  if (!e->owner_block_since_ns) {
   e->owner_block_since_ns = ktime_get_ns();
   brcms_pipeline_record(wl, e, 3, 0, 0);
  }
  return false;
 }
 brcms_pipeline_unblock(wl, e);
 return true;
}

struct brcms_exp_tx4 *brcms_exp_owner(struct brcms_c_info *wlc,
                                    struct ieee80211_tx_info *ti,
                                    bool allow_quiescing)
{
 struct brcms_info *wl = wlc->wl;
 unsigned long token = (unsigned long)ti->rate_driver_data[1];
 unsigned int i;
 if (!wl->experimental_tx4_enabled || !token || token > U32_MAX)
  return NULL;
 for (i = 0; wl->stream_peers && i < BRCMS_STREAM_PEERS; i++) {
  struct brcms_exp_peer *p = &wl->stream_peers[i];
  struct brcms_exp_tx4 *e = &p->tx;
  if (!p->used || !e->submitted || e->cookie != token)
   continue;
  if (e->slot != i || !e->owner_generation ||
      e->owner_generation != wl->stream_assoc_generation[i] || e->scb != &p->scb)
   return NULL;
  if (e->quiescing)
   return allow_quiescing &&
          (!ti->rate_driver_data[0] || ti->rate_driver_data[0] == e->sta) ? e : NULL;
  return !p->detached && e->sta && ti->rate_driver_data[0] == e->sta ? e : NULL;
 }
 return NULL;
}

bool brcms_exp_owner_matches(struct brcms_c_info *wlc,
                             struct brcms_exp_tx4 *e, struct sk_buff *skb)
{
 struct ieee80211_hdr *h;
 u16 off;
 if (!e || skb->len < D11_TXH_LEN + D11_PHY_HDR_LEN + 24 ||
     !(IEEE80211_SKB_CB(skb)->flags & IEEE80211_TX_CTL_AMPDU) ||
     brcms_exp_owner(wlc, IEEE80211_SKB_CB(skb), true) != e ||
     skb->priority != e->tid)
  return false;
 h = (void *)(skb->data + D11_TXH_LEN + D11_PHY_HDR_LEN);
 off = ((le16_to_cpu(h->seq_ctrl) >> 4) - e->batch_ssn) & 4095;
 return off < e->inflight && !(e->completed & BIT(off));
}

bool brcms_exp_aggregate_member(struct brcms_c_info *wlc,
                                struct brcms_exp_tx4 *e, struct sk_buff *skb,
                                unsigned int ordinal, u32 *seen, u8 fifo)
{
 struct d11txh *txh;
 struct ieee80211_hdr *h;
 u16 off, type;
 if (ordinal >= BRCMS_EXP_TX16_BATCH ||
     !brcms_exp_owner_matches(wlc, e, skb))
  return false;
 txh = (void *)skb->data;
 type = (le16_to_cpu(txh->MacTxControlLow) & TXC_AMPDU_MASK) >> TXC_AMPDU_SHIFT;
 if ((le16_to_cpu(txh->TxFrameID) & TXFID_QUEUE_MASK) != fifo ||
     (ordinal == 0 ? type != TXC_AMPDU_FIRST && type != TXC_AMPDU_LAST :
                      type != TXC_AMPDU_MIDDLE && type != TXC_AMPDU_LAST))
  return false;
 h = (void *)(skb->data + D11_TXH_LEN + D11_PHY_HDR_LEN);
 off = ((le16_to_cpu(h->seq_ctrl) >> 4) - e->batch_ssn) & 4095;
 if (*seen & BIT(off))
  return false;
 *seen |= BIT(off);
 return true;
}

/* Only a DMA_RANGE_TRANSMITTED-reclaimed/unmapped skb may enter here.
 * Fault is not a stop proof. This offline prototype does not reap quarantine. */
void brcms_exp_quarantine(struct brcms_c_info *wlc, struct sk_buff *skb,
                          const char *reason)
{
 brcms_exp_tx4_poison(wlc, reason);
 if (skb)
  __skb_queue_tail(&wlc->wl->stream_quarantine, skb);
}

static bool brcms_stream_queue(struct brcms_info *wl)
{
	if (!wl->stream_stopping)
		return schedule_work(&wl->stream_drain);
	return false;
}

/* wl->lock; scheduling never publishes inside the caller's TXS batch.
 * The following P3 stage merges native and peer runnable selection. */
int brcms_native_lease_allows(struct brcms_c_info *wlc,
                             const struct brcms_native_pending *entry)
{
	struct brcms_hardware *hw = wlc->hw;
	struct brcms_info *wl = wlc->wl;
	struct brcms_exp_peer *p;
	u16 slot;
	u32 generation;
	brcms_txs_raw_identity(hw->wlc, entry->sta, 0, &slot, &generation);
	if (entry->generation &&
	    (entry->slot != slot || entry->generation != generation))
		goto bad;
	if (!generation)
		return 1; /* unassociated/multicast control has no BA lease */
	if (!wl->stream_peers || slot >= BRCMS_STREAM_PEERS)
		goto bad;
	p = &wl->stream_peers[slot];
	if (p->ps.phase && entry->enqueue_serial != p->ps.native_serial)
		return 0;
	/* PS responses carry an explicit core exemption. Ordinary frames must
	 * leave this bounded CPU queue through the filtered handback worker. */
	if (p->tx.ps_sleeping &&
	    !(IEEE80211_SKB_CB(entry->skb)->flags & IEEE80211_TX_CTL_NO_PS_BUFFER))
		return 0;
	if (!p->cont_stop.reserves_lease)
		return 1;
	if (p->cont_stop.assoc_generation != generation ||
	    p->cont_stop.native_cutoff > hw->txs.runtime->native_enqueue_serial)
		goto bad;
	return p->cont_stop.state == BRCMS_CONT_DRAINING &&
		entry->enqueue_serial <= p->cont_stop.native_cutoff;
bad:
	hw->txs.runtime->native_queue_unknown = true;
	brcms_txs_hold(hw, -EPROTO, "continuous native lease association/cutoff mismatch");
	return -EPROTO;
}

void brcms_native_schedule(struct brcms_c_info *wlc)
{
	struct brcms_info *wl = wlc->wl;
	const struct brcms_tx_runtime *r = wlc->hw->txs.runtime;
	unsigned int i, slots;
	bool pending = r && r->native_queued;
	if (!brcms_txs_continuous_profile(wlc->hw))
		return;
	lockdep_assert_held(&wl->lock);
	slots = brcms_peer_span(wl);
	for (i = 0; wl->stream_peers && i < slots; i++)
		wl->stream_peers[i].ps.waiting = false;
	brcms_core_schedule(wlc);
	for (i = 0; !pending && wl->stream_peers && i < slots; i++) {
		const struct brcms_exp_peer *p = &wl->stream_peers[i];
		pending = p->used && !p->detached && !p->tx.quiescing &&
			(p->ps.phase == 2 || p->cont_stop.state == BRCMS_CONT_DRAINING ||
			 (!p->tx.ps_sleeping && (p->tx.n_pending || p->tx.n_sleep_retry)));
	}
	if (r && r->running && pending && !r->native_queue_unknown &&
	    !brcms_txs_halted(wlc->hw) && wlc->pub->up &&
	    !wl->stream_stopping && !wl->stream_fault && !wl->tearing_down)
		brcms_stream_queue(wl);
}

/* wl->lock. A diagnostic lookup never changes admission or peer ownership. */
static struct brcms_ps_diag *
brcms_stream_ps_diag(struct brcms_info *wl, const struct brcms_exp_tx4 *e)
{
	struct brcms_tx_runtime *r;
	if (!wl->wlc || !wl->wlc->hw)
		return NULL;
	r = wl->wlc->hw->txs.runtime;
	if (!brcms_txs_service_profile(wl->wlc->hw) || !r || !r->observer ||
	    !r->observer->ps_diag || !r->observer->ps_diag->enabled ||
	    r->observer->ps_diag->closed)
		return NULL;
	if (e) {
		if (!r->lab.target_selected || !wl->stream_peers ||
		    r->lab.target_slot >= BRCMS_STREAM_PEERS) {
			brcms_ps_diag_discontinuity(r->observer->ps_diag);
			return NULL;
		}
		if (e != &wl->stream_peers[r->lab.target_slot].tx)
			return NULL; /* An unselected STA is not an observation gap. */
		if (e->slot != r->lab.target_slot ||
		    wl->stream_assoc_generation[r->lab.target_slot] != r->lab.target_generation) {
			brcms_ps_diag_discontinuity(r->observer->ps_diag);
			return NULL;
		}
	}
	return r->observer->ps_diag;
}

/* wl->lock. Native CPU queue ownership is checked separately by DMA. */
bool brcms_stream_skb_conflict(struct brcms_c_info *wlc,
			       const struct sk_buff *skb)
{
	struct brcms_info *wl = wlc->wl;
	struct sk_buff *queued;
	unsigned int slot, i;
	if (brcms_core_report_skb_owned(wlc->hw, skb))
		return true;
	skb_queue_walk(&wl->stream_quarantine, queued)
		if (queued == skb)
			return true;
	for (slot = 0; wl->stream_peers && slot < BRCMS_STREAM_PEERS; slot++) {
		const struct brcms_exp_peer *p = &wl->stream_peers[slot];
		const struct brcms_exp_tx4 *e = &p->tx;
		if (!p->used)
			continue;
		if (e->n_pending > BRCMS_EXP_TX16_LIMIT || e->raw_head >= BRCMS_EXP_TX16_LIMIT ||
		    e->n_sleep_retry > BRCMS_EXP_TX16_BATCH || e->sleep_head >= BRCMS_EXP_TX16_BATCH)
			return true;
		for (i = 0; i < e->n_pending; i++)
			if (e->pending[(e->raw_head + i) % BRCMS_EXP_TX16_LIMIT] == skb)
				return true;
		for (i = 0; i < e->n_sleep_retry; i++)
			if (e->sleep_retry[(e->sleep_head + i) % BRCMS_EXP_TX16_BATCH] == skb)
				return true;
		for (i = 0; i < BRCMS_CONT_MEMBERS; i++) {
			const struct brcms_cont_member *member = &p->cont_bank.members[i];
			if ((member->cpu_pending || member->posted || member->report_pending) &&
			    member->skb == skb)
				return true;
		}
	}
	return false;
}

/* Anonymous identity only. No STA or payload is retained by the observer. */
void brcms_txs_raw_identity(struct brcms_c_info *wlc, const void *sta, u32 cookie,
                            u16 *slot, u32 *generation)
{
 struct brcms_info *wl = wlc->wl;
 unsigned int i;
 *slot = 0xffff;
 *generation = 0;
 if (!sta)
  return;
 for (i = 0; wlc->wl->stream_peers && i < BRCMS_STREAM_PEERS; i++) {
  struct brcms_exp_peer *p = &wlc->wl->stream_peers[i];
  if (!p->used || p->detached || p->tx.sta != sta || p->tx.slot != i ||
      p->tx.scb != &p->scb || !wl->stream_assoc_generation[i])
   continue;
  /* Native management has no logical batch cookie yet. Its STA identity
   * still has a live slot generation; this is observation, not ownership. */
  if (cookie && (p->tx.cookie != cookie ||
                 p->tx.owner_generation != wl->stream_assoc_generation[i]))
   continue;
  *slot = i;
  *generation = wl->stream_assoc_generation[i];
  return;
 }
}

/* The capture stores only a slot/generation lease. Never dereference a saved
 * STA pointer to validate it; the pool entry supplies the live identity. */
bool brcms_txs_native_target_valid(struct brcms_c_info *wlc)
{
 struct brcms_info *wl = wlc->wl;
 struct brcms_tx_runtime *r = wlc->hw->txs.runtime;
 struct brcms_exp_peer *p;
 if (!r || !r->lab.target_selected || !wl->stream_peers ||
     r->lab.target_slot >= BRCMS_STREAM_PEERS || !r->lab.target_generation ||
     wl->stream_stopping || wl->stream_fault)
  return false;
 p = &wl->stream_peers[r->lab.target_slot];
 return p->used && !p->detached && p->authorized && p->tx.sta &&
        p->tx.scb == &p->scb && p->tx.slot == r->lab.target_slot &&
        wl->stream_assoc_generation[r->lab.target_slot] == r->lab.target_generation &&
        p->tx.tid == r->lab.target_tid && !p->tx.quiescing;
}

/* STOP removes BA entitlement, not the live association. Caller holds wl->lock.
 * No saved STA pointer is dereferenced before slot/generation validation. */
bool brcms_cont_peer_live(struct brcms_c_info *wlc,
			 const struct brcms_cont_ref *ref)
{
	struct brcms_info *wl = wlc->wl;
	struct brcms_exp_peer *p;
	if (!wl->experimental_tx4_enabled || !wl->stream_peers ||
	    ref->slot >= BRCMS_STREAM_PEERS || !ref->assoc_generation ||
	    wl->stream_stopping || wl->stream_fault ||
	    wl->tearing_down || !wlc->pub->up || wl->mute_tx || !wlc->vif ||
	    wlc->vif->type != NL80211_IFTYPE_AP)
		return false;
	p = &wl->stream_peers[ref->slot];
	return p->used && !p->detached && (p->authorized || brcms_txs_continuous_profile(wlc->hw)) && p->tx.sta &&
	       p->tx.slot == ref->slot && p->tx.scb == &p->scb &&
	       !p->tx.quiescing && !p->tx.started && !p->tx.operational &&
	       wl->stream_assoc_generation[ref->slot] == ref->assoc_generation &&
	       p->ba_generation == ref->ba_generation &&
	       (p->cont_stop.state == BRCMS_CONT_DRAINING || p->cont_stop.state == BRCMS_CONT_READY) &&
	       p->cont_stop.assoc_generation == ref->assoc_generation &&
	       p->cont_stop.ba_generation == ref->ba_generation &&
	       p->cont_stop.vif_generation == wl->cont_vif_generation && wl->cont_vif_generation;
}

bool brcms_txs_native_target_operational(struct brcms_c_info *wlc)
{
 struct brcms_tx_runtime *r = wlc->hw->txs.runtime;
 struct brcms_exp_tx4 *e;
 if (!brcms_txs_native_target_valid(wlc) ||
     !r->lab.target_ba_started || !r->lab.target_ba_operational)
  return false;
 e = &wlc->wl->stream_peers[r->lab.target_slot].tx;
 return e->started && e->operational;
}

/* WARMUP/ARM additionally needs an awake target. Normal SERVICE lifetime
 * remains valid while mac80211 buffers traffic for a sleeping station. */
bool brcms_txs_native_target_ready(struct brcms_c_info *wlc)
{
 if (!brcms_txs_native_target_operational(wlc))
  return false;
 return !wlc->wl->stream_peers[wlc->hw->txs.runtime->lab.target_slot].tx.ps_sleeping;
}

int brcms_txs_native_target_select(struct brcms_c_info *wlc, u16 slot,
                                 u32 generation, u16 tid)
{
 struct brcms_info *wl = wlc->wl;
 struct brcms_tx_runtime *r = wlc->hw->txs.runtime;
 struct brcms_exp_peer *p;
 if (!brcms_txs_warmup_profile(wlc->hw) || !r ||
     r->lab.state != BRCMS_RAW_WARMUP || !brcms_txs_publish_allowed(wlc->hw))
  return -ESHUTDOWN;
 if (r->lab.target_selected)
  return -EALREADY;
 if (!wl->experimental_tx4_enabled || !wl->stream_peers ||
     slot >= BRCMS_STREAM_PEERS || !generation || tid != wl->exp_tx4.tid ||
     wl->stream_stopping || wl->stream_fault)
  return -EINVAL;
 p = &wl->stream_peers[slot];
 if (!p->used || p->detached || !p->authorized || !p->tx.sta ||
     p->tx.slot != slot || p->tx.scb != &p->scb || p->tx.tid != tid ||
     wl->stream_assoc_generation[slot] != generation || p->tx.quiescing ||
     p->tx.started || p->tx.operational)
  return -ESTALE;
 r->lab.target_slot = slot;
 r->lab.target_generation = generation;
 r->lab.target_tid = tid;
 r->lab.target_selected = true;
 r->lab.target_select_ns = ktime_get_ns();
 return 0;
}

int brcms_txs_native_request_ba(struct brcms_c_info *wlc)
{
 struct brcms_info *wl = wlc->wl;
 struct brcms_tx_runtime *r;
 struct ieee80211_sta *sta;
 u16 tid;
 int result;
 /* This serializes STA removal and the core's TX_OPERATIONAL work. The
  * driver perimeter is deliberately NOT held while entering mac80211. */
 lockdep_assert_wiphy(wl->wiphy);
 spin_lock_bh(&wl->lock);
 r = wlc->hw->txs.runtime;
 if (!brcms_txs_warmup_profile(wlc->hw) || !r || r->lab.state != BRCMS_RAW_WARMUP ||
     !brcms_txs_publish_allowed(wlc->hw) || !brcms_txs_native_target_valid(wlc)) {
  spin_unlock_bh(&wl->lock);
  return -ESHUTDOWN;
 }
 if (r->lab.target_ba_requested || r->lab.target_ba_started) {
  spin_unlock_bh(&wl->lock);
  return 0; /* asynchronous request exists; wait for actual OPERATIONAL */
 }
 sta = wl->stream_peers[r->lab.target_slot].tx.sta;
 tid = r->lab.target_tid;
 spin_unlock_bh(&wl->lock);
 result = ieee80211_start_tx_ba_session(sta, tid, 0);
 if (result)
  return result; /* EAGAIN is pending core state, not permission to fake BA */
 spin_lock_bh(&wl->lock);
 r->lab.target_ba_requested = true;
 result = r->lab.state == BRCMS_RAW_WARMUP && brcms_txs_native_target_valid(wlc) ?
          0 : -ESHUTDOWN;
 spin_unlock_bh(&wl->lock);
 return result;
}

/* Root-only lab request through mac80211's real STOP path. This neither
 * invokes our ampdu_action directly nor manufactures a completion callback. */
int brcms_txs_native_stop_ba(struct brcms_c_info *wlc)
{
	struct brcms_info *wl = wlc->wl;
	struct brcms_tx_runtime *r;
	struct ieee80211_sta *sta;
	struct brcms_exp_peer *p;
	u16 tid;
	lockdep_assert_wiphy(wl->wiphy);
	spin_lock_bh(&wl->lock);
	r = wlc->hw->txs.runtime;
	if (!brcms_txs_service_profile(wlc->hw) || !r ||
	    (r->lab.state != BRCMS_RAW_WARMUP && r->lab.state != BRCMS_RAW_QUIESCE &&
	     r->lab.state != BRCMS_NATIVE_SERVICE) ||
	    brcms_txs_halted(wlc->hw) || ktime_get_ns() >= r->lab.deadline_ns ||
	    !brcms_txs_native_target_valid(wlc)) {
		spin_unlock_bh(&wl->lock);
		return -ESHUTDOWN;
	}
	p = &wl->stream_peers[r->lab.target_slot];
	if (!p->tx.started || p->cont_stop.state != BRCMS_CONT_IDLE) {
		spin_unlock_bh(&wl->lock);
		return -EALREADY;
	}
	sta = p->tx.sta;
	tid = p->tx.tid;
	spin_unlock_bh(&wl->lock);
	return ieee80211_stop_tx_ba_session(sta, tid);
}

/* Called by the root-only local controller. Target selection asserts that
 * user space checked this authorized peer's address readiness; it is not
 * inferred from a successful radio transmission. */
int brcms_txs_native_control(struct brcms_c_info *wlc, unsigned int command,
                            const u8 *addr, u16 tid)
{
 struct brcms_info *wl = wlc->wl;
 unsigned int i;
 int result;
 if (command == 4) {
  if ((!brcms_txs_service_profile(wlc->hw) && !brcms_txs_continuous_profile(wlc->hw)) ||
      !wlc->hw->txs.runtime)
   return -EOPNOTSUPP;
  brcms_txs_raw_close(wlc->hw, BRCMS_RAW_USER_STOP, 0, false);
  return 0; /* request only; independent work supplies the stop evidence */
 }
 if (command == 0) {
  if (!addr || !wl->stream_peers)
   return -ENOENT;
  for (i = 0; i < BRCMS_STREAM_PEERS; i++) {
   struct brcms_exp_peer *p = &wl->stream_peers[i];
   if (p->used && !p->detached && p->tx.sta &&
       ether_addr_equal(p->tx.sta->addr, addr))
    return brcms_txs_native_target_select(wlc, i, wl->stream_assoc_generation[i], tid);
  }
  return -ENOENT;
 }
 if (command != 1 && command != 2)
  return -EINVAL;
 result = brcms_txs_native_transition(wlc->hw, command == 2);
 if (!result && command == 2)
  brcms_stream_queue(wl); /* ARM runs after TX_OPERATIONAL has returned */
 return result;
}

static void brcms_native_target_invalidate(struct brcms_info *wl,
                                          struct brcms_exp_peer *p)
{
 struct brcms_tx_runtime *r = wl->wlc->hw->txs.runtime;
 if (!brcms_txs_warmup_profile(wl->wlc->hw) || !r || !r->lab.target_selected ||
     !wl->stream_peers || r->lab.target_slot >= BRCMS_STREAM_PEERS ||
     p != &wl->stream_peers[r->lab.target_slot])
  return;
 /* Keep the original identity and selection consumed, even on slot reuse. */
 r->lab.target_ba_started = r->lab.target_ba_operational = false;
 brcms_txs_raw_close(wl->wlc->hw, BRCMS_RAW_PROTOCOL, -ESTALE, false);
}

static int brcms_native_ba_admit(struct brcms_info *wl,
                               struct brcms_exp_peer *p,
                               const struct ieee80211_sta *sta, u16 tid,
                               enum ieee80211_ampdu_mlme_action action)
{
 struct brcms_tx_runtime *r = wl->wlc->hw->txs.runtime;
 if (brcms_txs_continuous_profile(wl->wlc->hw)) {
  if (action != IEEE80211_AMPDU_TX_START && action != IEEE80211_AMPDU_TX_OPERATIONAL)
   return 0;
  return brcms_txs_publish_allowed(wl->wlc->hw) && p->authorized && !p->ps.phase ? 0 : -EBUSY;
 }
 if (!brcms_txs_warmup_profile(wl->wlc->hw))
  return 0;
 if (action != IEEE80211_AMPDU_TX_START &&
     action != IEEE80211_AMPDU_TX_OPERATIONAL)
  return 0; /* RX BA is independent; STOP must always reach cleanup. */
 if (!r || r->lab.state != BRCMS_RAW_WARMUP ||
     !brcms_txs_publish_allowed(wl->wlc->hw) ||
     !brcms_txs_native_target_valid(wl->wlc) ||
     p != &wl->stream_peers[r->lab.target_slot] || p->tx.sta != sta ||
     tid != r->lab.target_tid)
  return -EOPNOTSUPP;
 if (action == IEEE80211_AMPDU_TX_START)
  return r->lab.target_ba_started ? -EALREADY : 0;
 return r->lab.target_ba_started && !r->lab.target_ba_operational ? 0 : -EINVAL;
}

void brcms_exp_tx4_poison(struct brcms_c_info *wlc, const char *reason)
{
	struct brcms_info *wl = wlc->wl;
	if (!wl->experimental_tx4_enabled || wl->stream_fault)
		return;
	if (brcms_txs_service_active(wlc->hw))
		brcms_txs_raw_close(wlc->hw, BRCMS_RAW_PROTOCOL, -EPROTO, false);
	wl->stream_fault = true;
	brcms_pipeline_unblock_all(wl);
	brcms_rxba_multi_clear_all(wl);
	experimental_43224_stream_fault = true;
	wiphy_warn(wl->wiphy, "TXMULTI fault=%s\n", reason);
	brcms_stream_queue(wl);
}

/* Return unsubmitted frames as real failures. No DMA-owned skb reaches this
 * path. Frames already carrying a D11 header are held retries, not raw data. */
static void brcms_stream_fail_skb(struct brcms_info *wl, struct sk_buff *skb,
				 bool prepared, bool status)
{
	struct ieee80211_tx_info *ti = IEEE80211_SKB_CB(skb);
	if (prepared)
		skb_pull(skb, D11_TXH_LEN + D11_PHY_HDR_LEN);
	/* Continuous prepared expiration has a reserved report path. Remaining
	 * CPU rejects/cancels are truthful frees, including never-submitted raw. */
	if (!status || brcms_txs_continuous_profile(wl->wlc->hw)) {
		ieee80211_free_txskb(wl->pub->ieee_hw, skb);
		return;
	}
	ieee80211_tx_info_clear_status(ti);
	ti->flags |= IEEE80211_TX_STAT_AMPDU | IEEE80211_TX_STAT_AMPDU_NO_BACK;
	ti->status.ampdu_len = 1;
	ieee80211_tx_status_irqsafe(wl->pub->ieee_hw, skb);
}

/* Caller holds wl->lock and the queue is nonempty. CPU ownership leaves
 * exactly once, before a retry or terminal callback. No descriptor, ACK
 * state or deadline is changed here. */
static struct sk_buff *brcms_stream_held_pop(struct brcms_exp_tx4 *e)
{
	struct sk_buff *skb = e->sleep_retry[e->sleep_head];

	e->sleep_retry[e->sleep_head] = NULL;
	e->sleep_fifo[e->sleep_head] = 0;
	e->sleep_head = (e->sleep_head + 1) % BRCMS_EXP_TX16_BATCH;
	if (!--e->n_sleep_retry)
		e->sleep_head = 0;
	return skb;
}

/* The shared CPU-owner validation and timeout predicates are defined below. */
static bool brcms_stream_retry_unique(struct brcms_c_info *wlc,
                                      struct brcms_exp_tx4 *owner,
                                      struct sk_buff *skb, bool queued);
static bool brcms_stream_batch_expired(struct brcms_info *wl,
                                      const struct brcms_exp_tx4 *e);

static int brcms_cont_running_fault(struct brcms_info *wl,
                                    struct brcms_exp_peer *p, const char *why)
{
	p->cont_stop.state = BRCMS_CONT_ABORTED_WAIT_CORE_TEARDOWN;
	if (wl->wlc->hw->txs.runtime)
		wl->wlc->hw->txs.runtime->native_queue_unknown = true;
	brcms_txs_hold(wl->wlc->hw, -EPROTO, why);
	return -EPROTO;
}

/* wl->lock. This closes only this STOP's identities; another peer may own a
 * posted grant. The shared reader still must have left its handler batch. */
static bool brcms_cont_running_closed(struct brcms_c_info *wlc,
                                      struct brcms_exp_peer *p)
{
	const struct brcms_tx_runtime *r = wlc->hw->txs.runtime;
	const struct brcms_cont_stop *s = &p->cont_stop;
	struct brcms_cont_ref ref = {.slot = p->tx.slot,
		.assoc_generation = s->assoc_generation, .ba_generation = s->ba_generation};
	if (!r || r->native_queue_unknown || brcms_txs_halted(wlc->hw) ||
	    wlc->hw->txs.in_batch || wlc->hw->txs.state != BRCMS_TXS_FIRST ||
	    !s->reserves_lease || !brcms_cont_peer_live(wlc, &ref) ||
	    brcms_pull_pending(wlc, p->tx.slot, s->assoc_generation) ||
	    brcms_core_report_pending(wlc->hw, p->tx.slot, s->assoc_generation) ||
	    p->tx.submitted || p->tx.n_pending || p->tx.n_sleep_retry ||
	    s->raw_left || brcms_cont_bank_busy(p))
		return false;
	return !dma_native_before_pending(wlc->hw, p->tx.sta, p->tx.slot,
					 s->assoc_generation, s->native_cutoff);
}

static void brcms_cont_running_begin(struct brcms_info *wl,
                                     struct brcms_exp_peer *p)
{
	struct brcms_c_info *wlc = wl->wlc;
	struct brcms_tx_runtime *r = wlc->hw->txs.runtime;
	struct brcms_exp_tx4 *e = &p->tx;
	struct brcms_cont_stop *s = &p->cont_stop;
	struct dma_pub *dma = wlc->hw->di[TX_AC_BE_FIFO];
	struct brcms_cont_ref ref;
	unsigned int i;
	lockdep_assert_held(&wl->lock);
	if (s->state != BRCMS_CONT_IDLE)
		return;
	if (!wl->stream_peers || e->slot >= BRCMS_STREAM_PEERS ||
	    p != &wl->stream_peers[e->slot] || s->reserves_lease ||
	    e->n_pending > BRCMS_EXP_TX16_LIMIT || e->raw_head >= BRCMS_EXP_TX16_LIMIT ||
	    e->n_sleep_retry > BRCMS_EXP_TX16_BATCH || e->sleep_head >= BRCMS_EXP_TX16_BATCH) {
		brcms_cont_running_fault(wl, p, "continuous CONT begin ownership/geometry");
		return;
	}
	memset(s, 0, sizeof(*s));
	s->assoc_generation = wl->stream_assoc_generation[e->slot];
	s->ba_generation = p->ba_generation;
	s->vif_generation = wl->cont_vif_generation;
	s->native_cutoff = r ? r->native_enqueue_serial : 0;
	s->raw_left = e->n_pending;
	s->reserves_lease = true;
	s->state = BRCMS_CONT_DRAINING;
	e->start.expires = 0;
	e->started = e->operational = false;
	p->sgi40_eligible = false;
	brcms_pipeline_unblock(wl, e);
	ref = (struct brcms_cont_ref){.slot = e->slot,
		.assoc_generation = s->assoc_generation, .ba_generation = s->ba_generation};
	if (!r || !dma || r->native_queue_unknown || !brcms_txs_publish_allowed(wlc->hw) ||
	    !brcms_cont_peer_live(wlc, &ref) ||
	    (!p->ba_generation && (e->submitted || e->n_pending || e->n_sleep_retry || brcms_cont_bank_busy(p)))) {
		s->state = BRCMS_CONT_ABORTED_WAIT_CORE_TEARDOWN;
		return;
	}
	if (r->cont_native_blocked || r->cont_native_prefix) {
		brcms_cont_running_fault(wl, p, "continuous CONT inherited LAB ingress policy");
		return;
	}
	/* Validate the whole external retry queue before moving its first owner. */
	for (i = 0; i < e->n_sleep_retry; i++) {
		unsigned int at = (e->sleep_head + i) % BRCMS_EXP_TX16_BATCH;
		struct sk_buff *skb = e->sleep_retry[at];
		if (!skb || e->sleep_fifo[at] != TX_AC_BE_FIFO ||
		    brcms_cont_old_ref(wlc, e, skb, &ref) ||
		    !brcms_stream_retry_unique(wlc, e, skb, true)) {
			brcms_cont_running_fault(wl, p, "continuous CONT retry handoff conflict");
			return;
		}
	}
	if (e->submitted && dma_ampdu_take_unposted(dma, e))
		goto bad;
	while (e->n_sleep_retry) {
		struct sk_buff *skb = e->sleep_retry[e->sleep_head];
		if (brcms_cont_old_ref(wlc, e, skb, &ref) ||
		    brcms_cont_take_cpu(wlc, &ref, skb, e->held_deadline))
			goto bad;
		brcms_stream_held_pop(e);
	}
	e->held_deadline = 0;
	brcms_c_native_queue_flow(wlc);
	brcms_stream_queue(wl);
	return;
bad:
	brcms_cont_running_fault(wl, p, "continuous CONT CPU transfer failed");
}

/* Maintenance never publishes. A selected turn may hand off one single.
 * Sleeping CPU work retains its lease without retaining the physical grant. */
static int brcms_cont_running_step(struct brcms_info *wl,
                                   struct brcms_exp_peer *p, bool publish)
{
	struct brcms_c_info *wlc = wl->wlc;
	struct brcms_tx_runtime *r = wlc->hw->txs.runtime;
	struct brcms_cont_stop *s = &p->cont_stop;
	struct brcms_cont_bank *b = &p->cont_bank;
	struct brcms_cont_ref ref = {.slot = p->tx.slot,
		.assoc_generation = s->assoc_generation, .ba_generation = s->ba_generation};
	unsigned int i;
	int error;
	if (s->state != BRCMS_CONT_DRAINING)
		return 0;
	if (!r || !brcms_cont_peer_live(wlc, &ref) || !brcms_txs_publish_allowed(wlc->hw)) {
		s->state = BRCMS_CONT_ABORTED_WAIT_CORE_TEARDOWN;
		return -ESHUTDOWN;
	}
	if (!s->reserves_lease || p->tx.n_sleep_retry || p->tx.n_pending != s->raw_left)
		return brcms_cont_running_fault(wl, p, "continuous CONT lost local CPU obligations");
	if (brcms_stream_batch_expired(wl, &p->tx) ||
	    (r->grant.state == BRCMS_GRANT_POSTED && r->grant.kind == BRCMS_GRANT_CONT &&
	     r->grant.serial == s->physical_serial &&
	     time_after_eq(jiffies, s->physical_deadline))) {
		s->state = BRCMS_CONT_ABORTED_WAIT_CORE_TEARDOWN;
		brcms_txs_hold(wlc->hw, -ETIMEDOUT, "continuous CONT physical publication timeout");
		return -ETIMEDOUT;
	}
	brcms_cont_reap_bank(wlc, p);
	if (!p->tx.submitted && !brcms_cont_bank_busy(p) && s->raw_left) {
		struct sk_buff *skb;
		if (p->tx.raw_head >= BRCMS_EXP_TX16_LIMIT || s->raw_left > BRCMS_EXP_TX16_LIMIT)
			return brcms_cont_running_fault(wl, p, "continuous CONT raw ring geometry");
		skb = p->tx.pending[p->tx.raw_head];
		if (!skb || !dma_tx_skb_cpu_only(wlc->hw, skb) || brcms_cont_take_raw(wlc, p, skb, &ref))
			return brcms_cont_running_fault(wl, p, "continuous CONT raw owner handoff");
		p->tx.pending[p->tx.raw_head] = NULL;
		p->tx.raw_head = (p->tx.raw_head + 1) % BRCMS_EXP_TX16_LIMIT;
		p->tx.n_pending--; s->raw_left--; s->raw_ordinal++;
	}
	for (i = 0; i < BRCMS_CONT_MEMBERS; i++) {
		struct brcms_cont_member *m = &b->members[i];
		bool retry;
		u16 sequence;
		if (!m->cpu_pending || m->posted || m->report_pending || m->terminal)
			continue;
		ref.origin = b->origin; ref.batch_cookie = b->batch_cookie;
		ref.member = b->origin == BRCMS_CONT_RAW_DRAIN ? b->raw_member : i;
		if (m->held_deadline && time_after_eq(jiffies, m->held_deadline)) {
			error = brcms_cont_fail_cpu(wlc, &ref, m->skb);
			if (error == -EAGAIN)
				return 0;
			if (error)
				return brcms_cont_running_fault(wl, p, "continuous CONT expired CPU owner");
			continue;
		}
		if (!publish || !dma_tx_grant_ready(wlc->hw) ||
		    dma_native_before_pending(wlc->hw, p->tx.sta, p->tx.slot,
					    s->assoc_generation, s->native_cutoff))
			continue;
		error = brcms_c_cont_prepare_single(wlc, &ref);
		if (error == -ETIME || error == -ERANGE || error == -EPERM) {
			error = brcms_cont_fail_cpu(wlc, &ref, m->skb);
			if (error == -EAGAIN)
				return 0;
			if (error)
				return brcms_cont_running_fault(wl, p, "continuous CONT rejected CPU owner");
			continue;
		}
		if (error == -EAGAIN)
			return 0;
		retry = ref.origin == BRCMS_CONT_OLD_BATCH && m->ever_posted;
		sequence = m->seq_ctrl >> 4;
		if (!error && retry && brcms_ampdu_retry_count(&p->scb, p->tx.tid, sequence) == U8_MAX)
			return brcms_cont_running_fault(wl, p, "continuous CONT retry budget overflow");
		if (!error)
			error = dma_cont_try_submit(wlc->hw->di[TX_AC_BE_FIFO], m->skb, &ref);
		if (error == -EAGAIN || error == -ENOSPC)
			return 0;
		if (error) {
			s->state = BRCMS_CONT_ABORTED_WAIT_CORE_TEARDOWN;
			brcms_txs_hold(wlc->hw, error, "continuous CONT single publication failed");
			return error;
		}
		s->physical_serial = r->grant.serial;
		s->physical_deadline = jiffies + msecs_to_jiffies(1500);
		if (retry) {
			brcms_ampdu_retry_increment(&p->scb, p->tx.tid, sequence);
			brcms_exp_tx4_note(wlc, &p->tx, sequence, false, false);
		}
		return 1;
	}
	brcms_cont_reap_bank(wlc, p);
	if (brcms_cont_running_closed(wlc, p)) {
		s->state = BRCMS_CONT_READY;
		wiphy_work_queue(wl->wiphy, &wl->cont_notify);
		wake_up(&wl->tx_flush_wq);
	}
	return 0;
}

static void brcms_cont_release_ingress(struct brcms_info *wl)
{
	struct brcms_tx_runtime *r = wl->wlc->hw->txs.runtime;
	unsigned int i;
	if (brcms_txs_continuous_profile(wl->wlc->hw)) {
		brcms_c_native_queue_flow(wl->wlc);
		brcms_native_schedule(wl->wlc);
		brcms_pull_schedule(wl->wlc);
		return;
	}
	if (!r || !r->cont_native_blocked)
		return;
	for (i = 0; wl->stream_peers && i < BRCMS_STREAM_PEERS; i++)
		if (wl->stream_peers[i].cont_stop.reserves_lease)
			return;
	r->cont_native_blocked = false;
	r->cont_native_prefix = 0;
	dma_native_kick(wl->wlc->hw);
	brcms_c_native_queue_flow(wl->wlc);
}

static bool brcms_cont_prefix_done(struct brcms_c_info *wlc)
{
	struct brcms_tx_runtime *r = wlc->hw->txs.runtime;
	return !r || (!r->cont_native_prefix &&
	       (!brcms_txs_native_service(wlc->hw) || !r->native_inflight));
}

/* wiphy mutex is held by cfg80211 for the entire callback. wl is released
 * before the mac80211 API; same-MAC reassociation cannot interleave. */
static void brcms_cont_notify(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct brcms_info *wl = container_of(work, struct brcms_info, cont_notify);
	unsigned int i;
	for (i = 0; i < BRCMS_STREAM_PEERS; i++) {
		struct brcms_exp_peer *p;
		struct brcms_cont_ref ref;
		struct ieee80211_vif *vif;
		bool continuous;
		u8 address[ETH_ALEN], tid;
		spin_lock_bh(&wl->lock);
		if (!wl->wlc || !wl->stream_peers) {
			spin_unlock_bh(&wl->lock);
			return;
		}
		p = &wl->stream_peers[i];
		if (p->cont_stop.state != BRCMS_CONT_READY) {
			spin_unlock_bh(&wl->lock);
			continue;
		}
		ref = (struct brcms_cont_ref){ .slot = i,
			.assoc_generation = p->cont_stop.assoc_generation,
			.ba_generation = p->cont_stop.ba_generation };
		continuous = brcms_txs_continuous_profile(wl->wlc->hw);
		if (wiphy != wl->wiphy || !brcms_cont_peer_live(wl->wlc, &ref) ||
		    !brcms_txs_publish_allowed(wl->wlc->hw) ||
		    (continuous ? !brcms_cont_running_closed(wl->wlc, p) :
		     (!brcms_cont_prefix_done(wl->wlc) ||
		      p->tx.submitted || p->tx.n_pending || p->tx.n_sleep_retry ||
		      brcms_cont_bank_busy(p) || !brcms_c_stream_reports_idle(wl->wlc)))) {
			p->cont_stop.state = BRCMS_CONT_ABORTED_WAIT_CORE_TEARDOWN;
			spin_unlock_bh(&wl->lock);
			continue;
		}
		vif = wl->wlc->vif;
		tid = p->tx.tid;
		ether_addr_copy(address, p->tx.sta->addr);
		p->cont_stop.state = BRCMS_CONT_NOTIFIED;
		p->cont_stop.reserves_lease = continuous; /* hold until actual callback returns */
		spin_unlock_bh(&wl->lock);
		ieee80211_stop_tx_ba_cb_irqsafe(vif, address, tid);
		if (continuous) {
			spin_lock_bh(&wl->lock);
			if (wl->wlc && wl->stream_peers) {
				p = &wl->stream_peers[i];
				if (p->cont_stop.state == BRCMS_CONT_NOTIFIED &&
				    p->cont_stop.assoc_generation == ref.assoc_generation &&
				    p->cont_stop.ba_generation == ref.ba_generation &&
				    p->cont_stop.vif_generation == wl->cont_vif_generation)
					p->cont_stop.reserves_lease = false;
			}
			spin_unlock_bh(&wl->lock);
		}
	}
	spin_lock_bh(&wl->lock);
	if (wl->wlc)
		brcms_cont_release_ingress(wl);
	spin_unlock_bh(&wl->lock);
}

/* STOP only closes BA admission. Existing aggregates keep their completion
 * grammar, CPU queues transfer once, and raw gets a bounded frozen count. */
static void brcms_cont_begin(struct brcms_info *wl, struct brcms_exp_peer *p)
{
	struct brcms_exp_tx4 *e = &p->tx;
	struct brcms_cont_stop *s = &p->cont_stop;
	struct brcms_tx_runtime *r = wl->wlc->hw->txs.runtime;
	struct dma_pub *dma = wl->wlc->hw->di[TX_AC_BE_FIFO];
	if (brcms_txs_continuous_profile(wl->wlc->hw)) {
		brcms_cont_running_begin(wl, p);
		return;
	}
	if (s->state != BRCMS_CONT_IDLE)
		return;
	s->assoc_generation = wl->stream_assoc_generation[e->slot];
	s->ba_generation = p->ba_generation;
	s->vif_generation = wl->cont_vif_generation;
	s->raw_left = e->n_pending;
	s->raw_ordinal = 0;
	s->reserves_lease = true;
	s->state = BRCMS_CONT_DRAINING;
	e->start.expires = 0;
	e->started = e->operational = false;
	p->sgi40_eligible = false;
	brcms_pipeline_unblock(wl, e);
	if (!wl->cont_vif_generation || !dma || !r ||
	    (!p->ba_generation && (e->submitted || e->n_pending || e->n_sleep_retry || brcms_cont_bank_busy(p))) ||
	    (r->lab.state != BRCMS_RAW_WARMUP && r->lab.state != BRCMS_RAW_QUIESCE &&
	     r->lab.state != BRCMS_NATIVE_ONLY && r->lab.state != BRCMS_NATIVE_SERVICE) ||
	    (!brcms_txs_publish_allowed(wl->wlc->hw) &&
	     !(r && r->lab.state == BRCMS_RAW_QUIESCE && !brcms_txs_halted(wl->wlc->hw) &&
	       ktime_get_ns() < r->lab.deadline_ns))) {
		s->state = BRCMS_CONT_ABORTED_WAIT_CORE_TEARDOWN;
		return;
	}
	if (r) {
		if (r->lab.state == BRCMS_RAW_WARMUP || r->lab.state == BRCMS_RAW_QUIESCE) {
			/* No new arm_ns/deadline/exposure/credit is manufactured. */
			r->lab.state = BRCMS_NATIVE_ONLY;
			r->lab.target_ba_operational = false;
		}
		if (!r->cont_native_blocked) {
			r->cont_native_prefix = r->native_queued;
			r->cont_native_blocked = true;
		}
	}
	ieee80211_stop_queues(wl->pub->ieee_hw);
	if (e->submitted && dma_ampdu_take_unposted(dma, e))
		goto fault;
	while (e->n_sleep_retry) {
		struct sk_buff *skb = e->sleep_retry[e->sleep_head];
		struct brcms_cont_ref ref;
		if (e->sleep_fifo[e->sleep_head] != TX_AC_BE_FIFO ||
		    brcms_cont_old_ref(wl->wlc, e, skb, &ref) ||
		    brcms_cont_take_cpu(wl->wlc, &ref, skb, e->held_deadline))
			goto fault;
		brcms_stream_held_pop(e);
	}
	e->held_deadline = 0;
	brcms_stream_queue(wl);
	return;
fault:
	s->state = BRCMS_CONT_ABORTED_WAIT_CORE_TEARDOWN;
	brcms_txs_hold(wl->wlc->hw, -EPROTO, "CONT queue transfer failed");
}

/* One bounded pass; a busy skb retains its format and bank ownership. */
static bool brcms_cont_drain(struct brcms_info *wl)
{
	struct brcms_c_info *wlc = wl->wlc;
	unsigned int slot, i;
	bool pending = false;
	for (slot = 0; wl->stream_peers && slot < BRCMS_STREAM_PEERS; slot++) {
		struct brcms_exp_peer *p = &wl->stream_peers[slot];
		struct brcms_cont_stop *s = &p->cont_stop;
		struct brcms_cont_bank *b = &p->cont_bank;
		struct brcms_cont_ref ref = { .slot = slot, .assoc_generation = s->assoc_generation,
			.ba_generation = s->ba_generation };
		int error;
		if (s->state != BRCMS_CONT_DRAINING)
			continue;
		if (!brcms_cont_peer_live(wlc, &ref) || !brcms_txs_publish_allowed(wlc->hw)) {
			s->state = BRCMS_CONT_ABORTED_WAIT_CORE_TEARDOWN;
			continue;
		}
		if (p->tx.submitted && p->tx.completion_deadline &&
		    time_after_eq(jiffies, p->tx.completion_deadline)) {
			brcms_txs_hold(wlc->hw, -ETIMEDOUT, "CONT old batch completion deadline");
			s->state = BRCMS_CONT_ABORTED_WAIT_CORE_TEARDOWN;
			continue;
		}
		if (p->tx.session_deadline && time_after_eq(jiffies, p->tx.session_deadline)) {
			s->state = BRCMS_CONT_ABORTED_WAIT_CORE_TEARDOWN;
			brcms_txs_raw_close(wlc->hw, BRCMS_RAW_DEADLINE, 0, false);
			continue;
		}
		pending = true;
		dma_native_kick(wlc->hw);
		brcms_cont_reap_bank(wlc, p);
		if (!p->tx.submitted && !brcms_cont_bank_busy(p) && s->raw_left) {
			struct sk_buff *skb = p->tx.pending[p->tx.raw_head];
			if (!p->tx.n_pending || p->tx.n_pending != s->raw_left || !skb ||
			    brcms_cont_take_raw(wlc, p, skb, &ref))
				goto fault;
			p->tx.pending[p->tx.raw_head] = NULL;
			p->tx.raw_head = (p->tx.raw_head + 1) % BRCMS_EXP_TX16_LIMIT;
			p->tx.n_pending--;
			s->raw_left--;
			s->raw_ordinal++;
		}
		for (i = 0; i < BRCMS_CONT_MEMBERS; i++) {
			struct brcms_cont_member *m = &b->members[i];
			if (!m->cpu_pending || m->posted || m->report_pending || m->terminal)
				continue;
			ref.origin = b->origin;
			ref.batch_cookie = b->batch_cookie;
			ref.member = b->origin == BRCMS_CONT_RAW_DRAIN ? b->raw_member : i;
			error = brcms_c_cont_prepare_single(wlc, &ref);
			if (error == -ETIME || error == -ERANGE || error == -EPERM) {
				if (brcms_cont_fail_cpu(wlc, &ref, m->skb))
					goto fault;
				continue;
			}
			if (error == -EAGAIN)
				continue;
			if (error)
				goto fault;
			error = dma_cont_try_submit(wlc->hw->di[TX_AC_BE_FIFO], m->skb, &ref);
			if (error == -EAGAIN)
				break;
			if (error)
				goto fault;
		}
		brcms_cont_reap_bank(wlc, p);
		if (!p->tx.submitted && !p->tx.n_pending && !s->raw_left &&
		    !p->tx.n_sleep_retry && !brcms_cont_bank_busy(p) &&
		    brcms_cont_prefix_done(wlc) &&
		    brcms_c_stream_reports_idle(wlc)) {
			s->state = BRCMS_CONT_READY;
			wiphy_work_queue(wl->wiphy, &wl->cont_notify);
			/* A synchronous .flush may hold the notifier's wiphy mutex. */
			wake_up(&wl->tx_flush_wq);
		}
		continue;
fault:
		s->state = BRCMS_CONT_ABORTED_WAIT_CORE_TEARDOWN;
		brcms_txs_hold(wlc->hw, -EPROTO, "CONT drain lost publication contract");
	}
	return pending;
}

static void brcms_stream_drop_software(struct brcms_info *wl,
				     struct brcms_exp_tx4 *e)
{
	struct brcms_ps_diag *diag;
	if (wl->wlc->hw->txs.runtime && wl->wlc->hw->txs.runtime->native_queue_unknown)
		return; /* Retained aliases must survive the queued fault worker too. */
	diag = brcms_stream_ps_diag(wl, e);
	if (diag && e->n_sleep_retry)
		brcms_ps_diag_end(diag, BRCMS_PS_END_CANCEL, ktime_get_ns());
	while (e->n_pending) {
		struct sk_buff *skb = e->pending[e->raw_head];
		e->pending[e->raw_head] = NULL;
		e->raw_head = (e->raw_head + 1) % BRCMS_EXP_TX16_LIMIT;
		e->n_pending--;
		if (skb)
			brcms_stream_fail_skb(wl, skb, false, false);
	}
	while (e->n_sleep_retry)
		brcms_stream_fail_skb(wl, brcms_stream_held_pop(e), true, false);
}

/* Reset requires software queues, physical ownership and CPU/report users
 * to be gone. An empty DMA walker alone cannot establish this boundary. */
static void brcms_stream_finish_quiesce(struct brcms_info *wl,
				      struct brcms_exp_peer *p)
{
	struct ieee80211_sta *sta = p->tx.sta;
	u8 slot = p->tx.slot;
	bool ps_sleeping = sta && !p->detached && p->tx.ps_sleeping;
	/* Faulted state must not recycle an owner even when the DMA walker
	 * happens to count zero outstanding descriptors. */
	if (wl->stream_fault || brcms_pull_pending(wl->wlc, slot, 0) ||
	    brcms_core_report_pending(wl->wlc->hw, slot, 0) ||
	    !p->tx.quiescing || p->tx.orphan_dma_pending ||
	    p->tx.n_pending || p->tx.n_sleep_retry ||
	    !brcms_c_stream_reports_idle(wl->wlc))
		return;
	if (!brcms_cont_cancel_bank(wl->wlc, p))
		return;
	brcms_pipeline_unblock(wl, &p->tx);
	memset(&p->tx, 0, sizeof(p->tx));
	brcms_pipeline_unblock_all(wl);
	p->tx.tid = wl->exp_tx4.tid;
	p->tx.slot = slot;
	p->tx.sta = sta;
	p->tx.scb = &p->scb;
	/* PS belongs to this association, not to the BA session being reset. */
	p->tx.ps_sleeping = ps_sleeping;
	memset(p->scb.scb_ampdu.ini, 0, sizeof(p->scb.scb_ampdu.ini));
	if (p->ps.phase) {
		if (p->detached)
			p->ps.phase = 0;
		else
			brcms_ps_finish_empty(wl, p);
	}
	if (p->detached) {
		p->used = false;
		p->detached = false;
		p->tx.sta = NULL;
	}
	memset(&p->cont_stop, 0, sizeof(p->cont_stop));
	brcms_cont_release_ingress(wl);
	brcms_stream_queue(wl);
}

/* wl->lock, after the full handler/report batch and brcms_txs_end().
 * Nothing here touches an skb, fabricates an ACK, or sends a BA callback. */
void brcms_stream_reap_quiesced(struct brcms_c_info *wlc)
{
	struct brcms_info *wl = wlc->wl;
	unsigned int i;

	if (!wl->experimental_tx4_enabled || !wl->stream_peers)
		return;
	for (i = 0; i < brcms_peer_span(wl); i++) {
		struct brcms_exp_peer *p = &wl->stream_peers[i];
		if (!p->used)
			continue;
		if (p->cont_bank.retiring)
			brcms_cont_reap_bank(wlc, p);
		if (p->tx.quiescing)
			brcms_stream_finish_quiesce(wl, p);
		else if (p->cont_stop.state == BRCMS_CONT_DRAINING)
			brcms_stream_queue(wl);
	}
}

void brcms_exp_tx4_orphan_mark(struct brcms_c_info *wlc,
                              struct ieee80211_tx_info *ti)
{
 struct brcms_exp_tx4 *e = brcms_exp_owner(wlc, ti, true);
 if (!wlc->wl->experimental_tx4_enabled)
  return;
 if (!e || !e->quiescing || !ti->rate_driver_data[0] ||
     e->orphan_dma_pending >= e->inflight) {
  brcms_exp_tx4_poison(wlc, "orphan admission/cookie mismatch");
  return;
 }
 e->orphan_dma_pending++;
}

/* wl->lock, after DMA and AMPDU group preflight. A retry may publish a
 * subset, so physical index i need not equal the logical sequence offset. */
static bool brcms_exp_tx4_orphan_valid(struct brcms_c_info *wlc,
		struct brcms_exp_tx4 *e, const struct brcms_dma_tx_completion *done)
{
	unsigned int i;

	if (e->orphan_dma_pending < done->count || done->handled ||
	    done->reports_queued || done->reports_released)
		return false;
	for (i = 0; i < done->count; i++) {
		const struct brcms_cont_ref *ref = &done->cont[i];
		struct sk_buff *skb = done->frames[i];
		struct brcms_cont_ref logical;

		if (IEEE80211_SKB_CB(skb)->rate_driver_data[0] ||
		    brcms_cont_old_ref(wlc, e, skb, &logical) ||
		    ref->origin != BRCMS_CONT_OLD_BATCH || ref->slot != e->slot ||
		    ref->assoc_generation != e->owner_generation ||
		    ref->member != logical.member ||
		    !brcms_cont_report_valid(wlc, ref, skb))
			return false;
	}
	return true;
}

bool brcms_exp_tx4_orphan_terminal(struct brcms_c_info *wlc, struct sk_buff *skb,
				   struct brcms_dma_tx_completion *done)
{
	struct ieee80211_tx_info *ti = IEEE80211_SKB_CB(skb);
	struct brcms_exp_tx4 *e = brcms_exp_owner(wlc, ti, true);
	bool continuous = brcms_txs_continuous_profile(wlc->hw);

	if (!wlc->wl->experimental_tx4_enabled && !continuous)
		return true;
	if (!e || !e->quiescing || !e->orphan_dma_pending || ti->rate_driver_data[0]) {
		brcms_exp_tx4_poison(wlc, "orphan terminal/cookie mismatch");
		return false;
	}
	if (continuous) {
		unsigned int i = done ? done->processed : 0;

		if (!done || done->count > BRCMS_FID_MAX_MEMBERS || i >= done->count ||
		    (done->handled & BIT(i)) ||
		    (!i && !brcms_exp_tx4_orphan_valid(wlc, e, done))) {
			brcms_exp_tx4_poison(wlc, "orphan physical/logical report mismatch");
			return false;
		}
		/* No ACK or mac80211 status for a detached frame. Retire the
		 * reservation before free. FID finish still checks every report. */
		if (dma_fid_report_cpu(wlc, done, i, skb))
			return false;
		brcms_cont_note_terminal(wlc, e, (e->batch_ssn + done->cont[i].member) & 4095);
		pr_info_once("brcmsmac: settled quiescing AMPDU report\n");
	}
	ti->rate_driver_data[1] = NULL;
	e->orphan_dma_pending--;
	e->orphan_dma_terminal++;
	return true;
}

/* BAR completion may arrive after STA removal. Compare the identity token
 * against live device slots, without dereferencing a possibly stale STA. */
void brcms_exp_bar_status(struct brcms_c_info *wlc,
                         struct ieee80211_tx_info *ti, bool acked)
{
	struct brcms_info *wl = wlc->wl;
	unsigned int i;
	if (!ti->rate_driver_data[0])
		return;
	for (i = 0; wl->stream_peers && i < BRCMS_STREAM_PEERS; i++) {
		struct brcms_exp_peer *p = &wl->stream_peers[i];
		if (p->used && !p->detached && p->tx.sta == ti->rate_driver_data[0]) {
			p->tx.bar_txstatus++;
			stream_bar_status[i] = p->tx.bar_txstatus;
			if (acked)
				stream_bar_acked[i] = ++p->tx.bar_tx_acked;
			else
				p->tx.bar_tx_failed++;
			stream_bar_failed[i] = p->tx.bar_tx_failed;
			return;
		}
	}
}

/* Every writer is under wl->lock. A peer switch invalidates the sample.
 * At least 32 raw frames at the last terminal status is required.
 */
static void brcms_batchgap_published(struct brcms_exp_peer *p)
{
	u64 delta_us;
	unsigned int bin;
	static const unsigned int ceiling[7] = {50, 100, 250, 500,
						   1000, 2000, 5000};

	if (!experimental_43224_batchgap || !batchgap_terminal_ns)
		return;
	if (p->tx.slot != batchgap_terminal_slot) {
		stream_gap_other_peer++;
		batchgap_terminal_ns = 0;
		return;
	}
	if (p->sgi40_generation != batchgap_terminal_generation ||
	    !p->sgi40_eligible) {
		stream_gap_stale++;
		batchgap_terminal_ns = 0;
		return;
	}
	delta_us = div_u64(ktime_get_ns() - batchgap_terminal_ns, 1000);
	batchgap_terminal_ns = 0;
	stream_gap_pairs++;
	stream_gap_sum_us += delta_us;
	if (delta_us > stream_gap_max_us)
		stream_gap_max_us = min_t(u64, delta_us, UINT_MAX);
	for (bin = 0; bin < ARRAY_SIZE(ceiling); bin++)
		if (delta_us <= ceiling[bin])
			break;
	stream_gap_us_bins[bin]++;
}

/* Called only with wl->lock held. entry_ns was sampled before taking it. */
static void brcms_batchgap3_drain_entry(struct brcms_info *wl, u64 entry_ns)
{
	struct brcms_exp_peer *p;

	if (!experimental_43224_batchgap || !batchgap3_terminal_ns)
		return;
	if (entry_ns <= batchgap3_terminal_ns) {
		stream_gap3_preexisting++;
		batchgap3_terminal_ns = 0;
		batchgap3_dispatch_ns = 0;
		return;
	}
	if (!wl->stream_peers || batchgap3_terminal_slot >= BRCMS_STREAM_PEERS) {
		stream_gap3_stale++;
		batchgap3_terminal_ns = batchgap3_dispatch_ns = 0;
		return;
	}
	if (wl->stream_stopping || wl->stream_fault || !wl->pub->up) {
		stream_gap3_stale++;
		batchgap3_terminal_ns = batchgap3_dispatch_ns = 0;
		batchgap3_dispatch_ns = 0;
		return;
	}
	p = &wl->stream_peers[batchgap3_terminal_slot];
	if (!p->used || p->detached || !p->sgi40_eligible ||
	    p->sgi40_generation != batchgap3_terminal_generation) {
		stream_gap3_stale++;
		batchgap3_terminal_ns = batchgap3_dispatch_ns = 0;
		return;
	}
	if (p->tx.ps_sleeping) {
		stream_gap3_ps_blocked++;
		batchgap3_terminal_ns = 0;
		return;
	}
	if (!p->tx.n_pending) {
		stream_gap3_empty++;
		batchgap3_terminal_ns = batchgap3_dispatch_ns = 0;
		return;
	}
	/* A second drain must not replace the first post-terminal entry. */
	if (!batchgap3_dispatch_ns)
		batchgap3_dispatch_ns = entry_ns;
}

/* Called only after successful publish while wl->lock is held. */
static void brcms_batchgap3_published(struct brcms_exp_peer *p, u64 publish_ns)
{
	u64 dispatch_us, prep_us;
	unsigned int bin;
	static const unsigned int ceiling[7] = {50, 100, 250, 500,
						   1000, 2000, 5000};

	if (!experimental_43224_batchgap || !batchgap3_terminal_ns)
		return;
	if (p->tx.slot != batchgap3_terminal_slot) {
		stream_gap3_crosspeer++;
		batchgap3_terminal_ns = batchgap3_dispatch_ns = 0;
		return;
	}
	if (p->sgi40_generation != batchgap3_terminal_generation ||
	    !p->sgi40_eligible) {
		stream_gap3_stale++;
		batchgap3_terminal_ns = batchgap3_dispatch_ns = 0;
		return;
	}
	if (p->tx.inflight < BRCMS_EXP_TX16_BATCH) {
		stream_gap3_short_batch++;
		batchgap3_terminal_ns = batchgap3_dispatch_ns = 0;
		return;
	}
	if (!batchgap3_dispatch_ns || publish_ns < batchgap3_dispatch_ns ||
	    batchgap3_dispatch_ns < batchgap3_terminal_ns) {
		stream_gap3_preexisting++;
		batchgap3_terminal_ns = batchgap3_dispatch_ns = 0;
		return;
	}
	dispatch_us = div_u64(batchgap3_dispatch_ns - batchgap3_terminal_ns, 1000);
	prep_us = div_u64(publish_ns - batchgap3_dispatch_ns, 1000);
	batchgap3_terminal_ns = batchgap3_dispatch_ns = 0;
	stream_gap3_split_pairs++;
	stream_gap3_dispatch_sum_us += dispatch_us;
	stream_gap3_prep_sum_us += prep_us;
	if (dispatch_us > stream_gap3_dispatch_max_us)
		stream_gap3_dispatch_max_us = min_t(u64, dispatch_us, UINT_MAX);
	if (prep_us > stream_gap3_prep_max_us)
		stream_gap3_prep_max_us = min_t(u64, prep_us, UINT_MAX);
	for (bin = 0; bin < ARRAY_SIZE(ceiling); bin++) {
		if (dispatch_us <= ceiling[bin])
			break;
	}
	stream_gap3_dispatch_bins[bin]++;
	for (bin = 0; bin < ARRAY_SIZE(ceiling); bin++) {
		if (prep_us <= ceiling[bin])
			break;
	}
	stream_gap3_prep_bins[bin]++;
}

void brcms_exp_tx4_note(struct brcms_c_info *wlc, struct brcms_exp_tx4 *e,
			u16 seq, bool ack,
			bool terminal)
{
	struct brcms_info *wl = wlc->wl;
	struct brcms_exp_peer *p = &wl->stream_peers[e->slot];
	u16 off = (seq - e->batch_ssn) & 4095;
	u32 mask;
	if (!wl->experimental_tx4_enabled ||
	    e->quiescing || !e->submitted)
		return;
	if (off >= e->inflight || (e->completed & BIT(off))) {
		brcms_exp_tx4_poison(wlc, "out-of-batch/repeated status");
		return;
	}
	if (!terminal) {
		e->retries++;
		return;
	}
	brcms_cont_note_terminal(wlc, e, seq);
	e->completed |= BIT(off);
	if (ack)
		e->acked |= BIT(off);
	else
		e->failed++;
	mask = U32_MAX >> (32 - e->inflight);
	if (e->completed != mask)
		return;
	if (experimental_43224_batchgap && p->sgi40_eligible &&
	    p->sgi40_generation ==
		wl->stream_assoc_generation[e->slot]) {
		/* Count only a ready, continuously backlogged target session.
		 * The next physical batch may belong to a different peer.
		 */
		if (e->n_pending >= BRCMS_EXP_TX16_BATCH &&
		    e->buf_size >= BRCMS_EXP_TX16_BATCH) {
			stream_gap_full++;
			batchgap_terminal_slot = e->slot;
			batchgap_terminal_generation =
				wl->stream_assoc_generation[e->slot];
			batchgap_terminal_ns = ktime_get_ns();
			if (e->ps_sleeping) {
				stream_gap3_ps_blocked++;
				batchgap3_terminal_ns = 0;
				batchgap3_dispatch_ns = 0;
			} else {
				batchgap3_terminal_ns = batchgap_terminal_ns;
				batchgap3_terminal_slot = batchgap_terminal_slot;
				batchgap3_terminal_generation = batchgap_terminal_generation;
				batchgap3_dispatch_ns = 0;
			}
		} else {
			stream_gap_no_backlog++;
			batchgap_terminal_ns = 0;
			batchgap3_terminal_ns = 0;
			batchgap3_dispatch_ns = 0;
		}
	}
	e->ack_total += hweight32(e->acked);
	e->terminal_total += e->inflight;
	stream_acked[e->slot] = e->ack_total;
	stream_failed[e->slot] = e->failed;
	brcms_pack_terminal(wl, p);
	brcms_stream_diag_terminal(e);
	brcms_pipeline_record(wl, e, 2, 0, 0);
	e->submitted = false;
	brcms_pipeline_unblock_all(wl);
	e->completion_deadline = 0;
	if (experimental_43224_stream_owner_mode == 1)
		wl->stream_rr = (e->slot + 1) % BRCMS_STREAM_PEERS;
	brcms_stream_queue(wl);
}

/* wl->lock. A report or CPU queue is the owner; a snapshot is identity only. */
static int brcms_stream_retry_fault(struct brcms_c_info *wlc, const char *why)
{
	if (wlc->hw->txs.runtime)
		wlc->hw->txs.runtime->native_queue_unknown = true;
	brcms_txs_hold(wlc->hw, -EPROTO, why);
	return -EPROTO;
}

static bool brcms_stream_retry_unique(struct brcms_c_info *wlc,
				      struct brcms_exp_tx4 *owner,
				      struct sk_buff *skb, bool queued)
{
	struct brcms_info *wl = wlc->wl;
	struct sk_buff *q;
	unsigned int slot, i, found = 0, bank_refs = 0;

	if (skb->next || skb->prev || !dma_tx_skb_cpu_only(wlc->hw, skb))
		return false;
	skb_queue_walk(&wl->stream_quarantine, q)
		if (q == skb)
			return false;
	for (slot = 0; wl->stream_peers && slot < BRCMS_STREAM_PEERS; slot++) {
		struct brcms_exp_peer *p = &wl->stream_peers[slot];
		struct brcms_exp_tx4 *e = &p->tx;
		if (!p->used)
			continue;
		if (e->n_pending > BRCMS_EXP_TX16_LIMIT || e->raw_head >= BRCMS_EXP_TX16_LIMIT ||
		    e->n_sleep_retry > BRCMS_EXP_TX16_BATCH || e->sleep_head >= BRCMS_EXP_TX16_BATCH)
			return false;
		for (i = 0; i < e->n_pending; i++)
			if (e->pending[(e->raw_head + i) % BRCMS_EXP_TX16_LIMIT] == skb) {
				if (owner)
					return false;
				found++;
			}
		for (i = 0; i < e->n_sleep_retry; i++)
			if (e->sleep_retry[(e->sleep_head + i) % BRCMS_EXP_TX16_BATCH] == skb) {
				if (e != owner || !queued)
					return false;
				found++;
			}
		for (i = 0; i < BRCMS_CONT_MEMBERS; i++) {
			struct brcms_cont_member *m = &p->cont_bank.members[i];
			if (m->format == BRCMS_CONT_EMPTY || m->skb != skb ||
			    (m->terminal && !m->posted && !m->report_pending && !m->cpu_pending))
				continue;
			if (e != owner || m->posted || m->terminal || m->cpu_pending)
				return false;
			bank_refs++;
		}
	}
	return found == (queued ? 1U : 0U) && bank_refs == !!owner;
}

static struct brcms_cont_member *
brcms_stream_retry_member(struct brcms_c_info *wlc, struct brcms_exp_tx4 *e,
			  struct sk_buff *skb, bool report)
{
	struct brcms_cont_publication publication;
	struct brcms_cont_member *m;
	if (!e || !brcms_exp_owner_matches(wlc, e, skb) ||
	    brcms_cont_prepare_publication(wlc, skb, NULL, 0, true, &publication) ||
	    publication.ref.origin != BRCMS_CONT_OLD_BATCH || publication.ref.slot != e->slot)
		return NULL;
	m = publication.member;
	if (!m->retry_template_valid || !m->ever_posted ||
	    m->report_pending != report || m->posted || m->terminal || m->cpu_pending)
		return NULL;
	return m;
}

/* Cover one delayed listen opportunity (100 TU plus scheduling
 * margin). Set once per logical batch. Reposts and subsequent sleep
 * notifications cannot buy another interval for the same frames.
 */
static void brcms_stream_sleep_bound(struct brcms_exp_tx4 *e, unsigned long now)
{
	if (!e->sleep_cutoff)
		e->sleep_cutoff = e->held_deadline ?:
			((now + msecs_to_jiffies(150)) ?: 1);
	if (!e->held_deadline || time_before(e->sleep_cutoff, e->held_deadline))
		e->held_deadline = e->sleep_cutoff;
}

static bool brcms_stream_defer_prepared(struct brcms_c_info *wlc,
				       struct brcms_exp_tx4 *e,
				       struct sk_buff *skb, u8 fifo)
{
	struct brcms_tx_runtime *r = wlc->hw->txs.runtime;
	struct brcms_cont_member *m;
	unsigned int tail;
	lockdep_assert_held(&wlc->wl->lock);
	if (!r || r->native_queue_unknown || !wlc->hw->txs.in_batch ||
	    r->grant.state != BRCMS_GRANT_REPORT || r->grant.fifo != fifo ||
	    !e || e->quiescing || !e->submitted ||
	    e->n_sleep_retry >= BRCMS_EXP_TX16_BATCH || e->sleep_head >= BRCMS_EXP_TX16_BATCH)
		goto bad;
	m = brcms_stream_retry_member(wlc, e, skb, true);
	if (!m || !brcms_stream_retry_unique(wlc, e, skb, false))
		goto bad;
	tail = (e->sleep_head + e->n_sleep_retry) % BRCMS_EXP_TX16_BATCH;
	if (e->sleep_retry[tail])
		goto bad;
	/* All physical members are unmapped before the handler. It saved this
	 * member's old shape before calling us; MAC/SEQ/IV/payload are untouched. */
	memcpy(skb->data, m->retry_template, sizeof(m->retry_template));
	e->sleep_retry[tail] = skb;
	e->sleep_fifo[tail] = fifo;
	e->n_sleep_retry++;
	if (e->ps_sleeping) {
		e->sleep_deferred++;
		brcms_stream_sleep_bound(e, jiffies);
	}
	return true;
bad:
	brcms_stream_retry_fault(wlc, "prepared retry report ownership conflict");
	return true; /* Retain the report identity; never recurse to old staging. */
}

static bool brcms_stream_expire_held(struct brcms_info *wl,
                                    struct brcms_exp_tx4 *e, bool cancelled)
{
	unsigned int n = e->n_sleep_retry;
	unsigned int i;
	if (n > BRCMS_EXP_TX16_BATCH || e->sleep_head >= BRCMS_EXP_TX16_BATCH)
		goto bad;
	for (i = 0; i < n; i++) {
		unsigned int at = (e->sleep_head + i) % BRCMS_EXP_TX16_BATCH;
		struct sk_buff *skb = e->sleep_retry[at];
		struct brcms_cont_member *m;
		if (!skb || e->sleep_fifo[at] != TX_AC_BE_FIFO ||
		    !(m = brcms_stream_retry_member(wl->wlc, e, skb, false)) ||
		    (cancelled &&
		     (memcmp(skb->data, m->retry_template, sizeof(m->retry_template)) ||
		      IEEE80211_SKB_CB(skb)->control.enqueue_time !=
		      IEEE80211_SKB_CB(e->sleep_retry[e->sleep_head])->control.enqueue_time)) ||
		    !brcms_stream_retry_unique(wl->wlc, e, skb, true))
			goto bad;
	}
	while (n--) {
		struct sk_buff *skb = e->sleep_retry[e->sleep_head];
		struct brcms_cont_bank *bank = &wl->stream_peers[e->slot].cont_bank;
		struct brcms_core_report_ref ref = {.slot = e->slot, .tid = e->tid,
			.assoc_generation = bank->assoc_generation, .ba_generation = bank->ba_generation,
			.vif_generation = wl->cont_vif_generation};
		struct brcms_core_report_token token = {0};
		struct ieee80211_tx_info *ti;
		struct ieee80211_hdr *h;
		u16 seq;
		int error = brcms_core_report_reserve(wl->wlc, &ref, skb, &token);
		if (error == -EAGAIN)
			return true; /* Keep the unprocessed suffix and its original deadline. */
		if (error)
			goto bad;
		skb = brcms_stream_held_pop(e);
		h = (void *)(skb->data + D11_TXH_LEN + D11_PHY_HDR_LEN);
		seq = le16_to_cpu(h->seq_ctrl) >> 4;
		brcms_ampdu_retry_clear(e->scb, e->tid, seq);
		if (cancelled)
			wl->wlc->cc.closed_retry++;
		else
			stream_held_timeout_mpdu[e->slot]++;
		brcms_exp_tx4_note(wl->wlc, e, seq, false, true);
		skb_pull(skb, D11_TXH_LEN + D11_PHY_HDR_LEN);
		ti = IEEE80211_SKB_CB(skb);
		ieee80211_tx_info_clear_status(ti);
		ti->flags &= ~(IEEE80211_TX_STAT_ACK | IEEE80211_TX_STAT_TX_FILTERED |
			       IEEE80211_TX_STAT_NOACK_TRANSMITTED);
		ti->flags |= IEEE80211_TX_STAT_AMPDU | IEEE80211_TX_STAT_AMPDU_NO_BACK;
		ti->status.ampdu_len = 1;
		if (brcms_core_report_enqueue(wl->wlc, &token, skb))
			return false; /* UNKNOWN retains credit identity after the handoff. */
	}
	e->held_deadline = 0;
	return true;
bad:
	brcms_stream_retry_fault(wl->wlc, "prepared retry expiration lost CPU ownership");
	return false;
}

/* One CPU prefix transaction. A positive return is the exact handed-off count.
 * The old report/reader must have retired before entering the constructor. */
static int brcms_stream_retry_submit(struct brcms_c_info *wlc,
				     struct brcms_exp_peer *p)
{
	struct brcms_info *wl = wlc->wl;
	struct brcms_exp_tx4 *e = &p->tx;
	struct sk_buff *frames[BRCMS_EXP_TX16_BATCH];
	struct brcms_cont_member *members[BRCMS_EXP_TX16_BATCH];
	struct ieee80211_tx_rate rates[BRCMS_EXP_TX16_BATCH][2];
	u16 sequences[BRCMS_EXP_TX16_BATCH];
	struct dma_pub *dma = wlc->hw->di[TX_AC_BE_FIFO];
	u32 mcs = e->last_mcs;
	unsigned int i, n;
	int ret;

	lockdep_assert_held(&wl->lock);
	if (!brcms_txs_continuous_profile(wlc->hw) || !p->used || p->detached ||
	    !e->operational || !e->submitted || e->quiescing || e->ps_sleeping ||
	    p->cont_stop.state != BRCMS_CONT_IDLE || !e->n_sleep_retry ||
	    !wlc->pub->up || wl->stream_stopping || wl->stream_fault || wl->tearing_down ||
	    !dma_tx_grant_ready(wlc->hw))
		return 0;
	if (!dma || wl->stream_build_peer || e->n_sleep_retry > BRCMS_EXP_TX16_BATCH ||
	    e->sleep_head >= BRCMS_EXP_TX16_BATCH)
		return brcms_stream_retry_fault(wlc, "prepared retry queue geometry");
	n = min_t(unsigned int, e->n_sleep_retry, dma->txavail);
	if (!n)
		return 0;
	for (i = 0; i < n; i++) {
		unsigned int at = (e->sleep_head + i) % BRCMS_EXP_TX16_BATCH;
		struct ieee80211_hdr *h;
		frames[i] = e->sleep_retry[at];
		if (!frames[i] || e->sleep_fifo[at] != TX_AC_BE_FIFO)
			return brcms_stream_retry_fault(wlc, "prepared retry FIFO/member");
		members[i] = brcms_stream_retry_member(wlc, e, frames[i], false);
		if (!members[i] || !brcms_stream_retry_unique(wlc, e, frames[i], true) ||
		    memcmp(frames[i]->data, members[i]->retry_template, sizeof(members[i]->retry_template)))
			return brcms_stream_retry_fault(wlc, "prepared retry CPU template/identity");
		/* Idle grant, unmapped CPU batch. Never renew a revoked retry. */
		if (!p->authorized || brcms_cc_revoked(wlc, frames[i], TXOFF))
			return brcms_stream_expire_held(wl, e, true) ? 0 : -EPROTO;
		h = (void *)(frames[i]->data + D11_TXH_LEN + D11_PHY_HDR_LEN);
		sequences[i] = le16_to_cpu(h->seq_ctrl) >> 4;
		if (brcms_ampdu_retry_count(e->scb, e->tid, sequences[i]) == U8_MAX)
			return brcms_stream_retry_fault(wlc, "prepared retry budget overflow");
		memcpy(rates[i], IEEE80211_SKB_CB(frames[i])->status.rates, sizeof(rates[i]));
	}
	wl->stream_build_peer = p;
	ret = dma_tx4_submit(dma, frames, n, e->scb, e->sta, &mcs, e->cookie);
	wl->stream_build_peer = NULL;
	if (ret > (int)n || !ret)
		return brcms_stream_retry_fault(wlc, "prepared retry invalid commit count");
	/* Only unsubmitted CPU members may be inspected/restored after return. */
	for (i = ret > 0 ? ret : 0; i < n; i++) {
		memcpy(frames[i]->data, members[i]->retry_template, sizeof(members[i]->retry_template));
		memcpy(IEEE80211_SKB_CB(frames[i])->status.rates, rates[i], sizeof(rates[i]));
	}
	if (ret < 0) {
		if (ret == -EAGAIN || ret == -ENOSPC)
			return 0;
		pr_err("brcmsmac: prepared retry error %d\n", ret);
		brcms_txs_hold(wlc->hw, ret, "prepared retry publication failed");
		return ret;
	}
	for (i = 0; i < (unsigned int)ret; i++) {
		brcms_stream_held_pop(e); /* clears CPU entries without touching skb */
		brcms_ampdu_retry_increment(e->scb, e->tid, sequences[i]);
		brcms_exp_tx4_note(wlc, e, sequences[i], false, false);
	}
	e->last_mcs = mcs;
	e->completion_deadline = jiffies + msecs_to_jiffies(1500);
	if (!e->n_sleep_retry)
		e->held_deadline = 0;
	return ret;
}

bool brcms_exp_stream_defer_retry(struct brcms_c_info *wlc,
				 struct brcms_exp_tx4 *e,
				 struct sk_buff *skb, u8 fifo)
{
	unsigned int tail;
	unsigned long old_deadline;
	struct brcms_ps_diag *diag;

	if (brcms_txs_continuous_profile(wlc->hw))
		return brcms_stream_defer_prepared(wlc, e, skb, fifo);

	if (!wlc->wl->experimental_tx4_enabled || !e || !e->submitted ||
	    e->quiescing || !e->ps_sleeping)
		return false;
	if (e->n_sleep_retry >= BRCMS_EXP_TX16_BATCH) {
		brcms_exp_tx4_poison(wlc, "held retry overflow");
		brcms_stream_fail_skb(wlc->wl, skb, true, false);
		return true;
	}
	tail = (e->sleep_head + e->n_sleep_retry) % BRCMS_EXP_TX16_BATCH;
	old_deadline = e->held_deadline;
	e->sleep_retry[tail] = skb;
	e->sleep_fifo[tail] = fifo;
	e->n_sleep_retry++;
	e->sleep_deferred++;
	if (!e->held_deadline)
		e->held_deadline = jiffies + msecs_to_jiffies(100);
	diag = brcms_stream_ps_diag(wlc->wl, e);
	if (diag)
		brcms_ps_diag_defer(diag, e->cookie, tail, e->n_sleep_retry - 1,
				    old_deadline, e->held_deadline, jiffies, ktime_get_ns());
	return true;
}

static void brcms_ops_sta_notify(struct ieee80211_hw *hw,
		struct ieee80211_vif *vif, enum sta_notify_cmd cmd,
		struct ieee80211_sta *sta)
{
	struct brcms_info *wl = hw->priv;
	(void)vif;
	struct brcms_exp_peer *p;
	struct brcms_ps_diag *diag;
	u64 entry_ns = brcms_txs_service_profile(wl->wlc->hw) ? ktime_get_ns() : 0;
	if (!wl->experimental_tx4_enabled)
		return;
	spin_lock_bh(&wl->lock);
	p = brcms_stream_peer(sta);
	if (p && p->used && !p->detached) {
		bool before = p->tx.ps_sleeping;
		diag = brcms_stream_ps_diag(wl, &p->tx);
		p->tx.ps_sleeping = cmd == STA_NOTIFY_SLEEP;
		if (before != p->tx.ps_sleeping && brcms_txs_continuous_profile(wl->wlc->hw)) {
			if (p->ps_generation == ~(u64)0)
				brcms_txs_hold(wl->wlc->hw, -EOVERFLOW, "core dequeue PS generation exhausted");
			else
				p->ps_generation++;
		}
		if (diag)
			brcms_ps_diag_notify(diag, before, p->tx.ps_sleeping,
					     entry_ns, ktime_get_ns(), jiffies);
		if (p->tx.ps_sleeping)
			brcms_pipeline_unblock(wl, &p->tx);
		if (p->tx.ps_sleeping && batchgap3_terminal_ns &&
		    batchgap3_terminal_slot == p->tx.slot) {
			if (batchgap3_terminal_generation == p->sgi40_generation)
				stream_gap3_ps_blocked++;
			else
				stream_gap3_stale++;
			batchgap3_terminal_ns = 0;
			batchgap3_dispatch_ns = 0;
		}
		if (p->tx.ps_sleeping) {
			brcms_pack_pause(p);
			p->tx.ps_entries++;
		}
		else {
			u64 request_ns = diag ? ktime_get_ns() : 0;
			bool queued;

			if (before)
				brcms_pack_wake(p);
			queued = brcms_stream_queue(wl);
			if (before)
				brcms_pull_schedule(wl->wlc);
			if (diag)
				brcms_ps_diag_request(diag, queued, request_ns);
		}
		/* Ignore a sleeping peer's raw backlog until it can run again. */
		brcms_c_stream_be_flow(wl->wlc);
		if (brcms_txs_continuous_profile(wl->wlc->hw))
			brcms_core_schedule(wl->wlc);
	}
	spin_unlock_bh(&wl->lock);
}

/* Never free descriptors here. This walker only invalidates STA identity and
 * counts packets which are still owned by the physical FIFO. */
static void brcms_stream_quiesce(struct brcms_info *wl,
				struct brcms_exp_peer *p, bool detached)
{
	struct brcms_exp_tx4 *e = &p->tx;
	int native_removed = 0;

	e->start.expires = 0;
	if (detached && !p->detached && e->sta) {
		native_removed = dma_native_cancel_sta(wl->wlc->hw, e->sta);
		if (native_removed < 0)
			brcms_exp_tx4_poison(wl->wlc, "native CPU cancellation rejected");
	}
	brcms_native_target_invalidate(wl, p);
	if (wl->wlc->hw->txs.runtime && wl->wlc->hw->txs.runtime->native_queue_unknown) {
		/* Do not consume a second alias after native preflight retained it. */
		p->sgi40_eligible = false;
		e->quiescing = true;
		e->started = e->operational = false;
		if (detached) {
			p->detached = true;
			e->sta = NULL;
		}
		return;
	}
	if (p->cont_stop.state == BRCMS_CONT_DRAINING || p->cont_stop.state == BRCMS_CONT_READY)
		p->cont_stop.state = BRCMS_CONT_ABORTED_WAIT_CORE_TEARDOWN;
	brcms_cont_drop_cpu(wl->wlc, p);
	if (experimental_43224_batchgap && batchgap3_terminal_ns &&
	    batchgap3_terminal_slot == e->slot) {
		stream_gap3_stale++;
		batchgap3_terminal_ns = 0;
		batchgap3_dispatch_ns = 0;
	}
	brcms_pipeline_unblock(wl, e);
	/* Clear the SGI candidate before orphan/DMA handling. Never inherit. */
	p->sgi40_eligible = false;
	if (detached)
		p->detached = true;
	if (!e->quiescing) {
		e->quiescing = true;
		e->operational = e->started = false;
		/* Retried MPDUs may still be staged in the legacy DMA
		 * AMPDU session. They are NOT in txp[] and must not be
		 * mistaken for completed or orphaned DMA packets. */
		if (e->submitted &&
		    brcms_c_stream_abort_unposted(wl->wlc, e->cookie))
			brcms_exp_tx4_poison(wl->wlc,
					"foreign/invalid staged AMPDU retry");
		brcms_stream_drop_software(wl, e);
		if (e->submitted) {
			e->orphan_dma_pending = 0;
			brcms_c_ampdu_flush(wl->wlc, e->sta, e->tid);
		}
	}
	if (detached)
		e->sta = NULL;
	brcms_stream_finish_quiesce(wl, p);
	/* BA STOP/STA remove can eliminate the only pressured peer. The
	 * physical gate remains authoritative if DMA is still below 4.
	 */
	if (native_removed > 0) {
		if (brcms_txs_continuous_profile(wl->wlc->hw))
			brcms_native_schedule(wl->wlc);
		else
			dma_native_kick(wl->wlc->hw);
		brcms_c_native_queue_flow(wl->wlc);
	}
	brcms_c_stream_be_flow(wl->wlc);
}

static void brcms_continuous_stop_owners(struct brcms_info *wl)
{
	struct brcms_tx_runtime *r;
	unsigned int i;
	if (!wl->wlc || !brcms_txs_continuous_profile(wl->wlc->hw))
		return;
	spin_lock_bh(&wl->lock);
	r = wl->wlc->hw->txs.runtime;
	if (r && r->stop_finished && r->dma_safe && !r->native_queue_unknown &&
	    !brcms_txs_halted(wl->wlc->hw) && !r->stop_error && !r->irq_error) {
		for (i = 0; wl->stream_peers && i < BRCMS_STREAM_PEERS; i++)
			if (wl->stream_peers[i].used)
				brcms_stream_quiesce(wl, &wl->stream_peers[i], false);
		if (r->native_head >= BRCMS_NATIVE_QUEUE_MAX || r->native_queued > BRCMS_NATIVE_QUEUE_MAX) {
			r->native_queue_unknown = true;
			brcms_txs_hold(wl->wlc->hw, -EPROTO, "stopped native queue geometry");
		}
		while (r->native_queued && !r->native_queue_unknown) {
			const void *sta = r->native_pending[r->native_head].sta;
			if (dma_native_cancel_sta(wl->wlc->hw, sta) <= 0)
				break;
		}
		brcms_c_stopped_reclaim(wl->wlc);
	}
	spin_unlock_bh(&wl->lock);
}

static void brcms_stream_publish_commit(struct brcms_info *wl,
                                        struct brcms_exp_peer *p,
                                        unsigned int ret, u64 publish_ns)
{
 struct brcms_exp_tx4 *e = &p->tx;
 unsigned int i;
		for (i = 0; i < ret; i++) {
			e->pending[e->raw_head] = NULL;
			e->raw_head = (e->raw_head + 1) % BRCMS_EXP_TX16_LIMIT;
		}
		e->n_pending -= ret;
		e->sleep_cutoff = 0; /* first publication of a new batch */
		e->posted += ret;
		e->inflight = ret;
		e->completed = e->acked = 0;
		e->submitted = true;
		brcms_pipeline_record(wl, e, 1, brcms_stream_owner_count(wl) - 1, 0);
		/* DMA publication and cookie ownership have already completed.
		 * Do not touch any skb or rates after this point.
		 */
		brcms_batchgap_published(p);
		if (experimental_43224_batchgap)
			brcms_batchgap3_published(p, publish_ns);
		e->next_batch++;
		stream_batches[e->slot] = e->next_batch;
		e->completion_deadline = jiffies + msecs_to_jiffies(1500);
		e->collect_deadline = jiffies;
		if (experimental_43224_stream_owner_mode == 2) {
			wl->stream_rr = (e->slot + 1) % BRCMS_STREAM_PEERS;
			if (brcms_stream_owner_count(wl) < 2)
				brcms_stream_queue(wl);
		}
	brcms_pull_schedule(wl->wlc);
}

/* A CPU-retained logical batch has no physical deadline. In continuous
 * mode only its exact posted aggregate grant can expire this timer. */
static bool brcms_stream_batch_expired(struct brcms_info *wl,
                                      const struct brcms_exp_tx4 *e)
{
	const struct brcms_tx_runtime *r = wl->wlc->hw->txs.runtime;
	if (!brcms_txs_continuous_profile(wl->wlc->hw))
		return time_after_eq(jiffies, e->completion_deadline);
	return r && r->grant.state == BRCMS_GRANT_POSTED &&
		r->grant.kind == BRCMS_GRANT_AGGREGATE &&
		r->grant.slot == e->slot && r->grant.batch_cookie == e->cookie &&
		r->grant.assoc_generation == e->owner_generation &&
		time_after_eq(jiffies, e->completion_deadline);
}

/* One fresh logical batch; caller already checked this peer's admission.
 * Shared by legacy LAB scheduling and the continuous physical arbiter. */
static int brcms_stream_fresh_submit(struct brcms_info *wl,
                                     struct brcms_exp_peer *p)
{
	struct brcms_exp_tx4 *e = &p->tx;
	struct sk_buff *batch[BRCMS_EXP_TX16_BATCH];
	unsigned int n, k;
	bool peer40;
	u64 publish_ns;
	int ret;

	n = min_t(unsigned int, e->n_pending,
		min_t(unsigned int, brcms_pack_limit(p), e->buf_size));
	for (k = 0; k < n; k++) {
		struct ieee80211_hdr *h;
		batch[k] = e->pending[(e->raw_head + k) % BRCMS_EXP_TX16_LIMIT];
		if (k && IEEE80211_SKB_CB(batch[0])->control.enqueue_time !=
			 IEEE80211_SKB_CB(batch[k])->control.enqueue_time)
			break;
		if (!k && brcms_cc_revoked(wl->wlc, batch[k], 0)) {
			if (!brcms_stream_retry_unique(wl->wlc, NULL, batch[k], true))
				return brcms_stream_retry_fault(wl->wlc, "revoked raw owner conflict");
			e->pending[e->raw_head] = NULL;
			e->raw_head = (e->raw_head + 1) % BRCMS_EXP_TX16_LIMIT;
			e->n_pending--;
			brcms_stream_fail_skb(wl, batch[k], false, false);
			brcms_pull_schedule(wl->wlc);
			return 0;
		}
		h = (void *)batch[k]->data;
		if (!k)
			e->batch_ssn = le16_to_cpu(h->seq_ctrl) >> 4;
		else if ((le16_to_cpu(h->seq_ctrl) >> 4) != ((e->batch_ssn + k) & 4095))
			break;
	}
	n = k;
	peer40 = e->sta->deflink.bandwidth >= IEEE80211_STA_RX_BW_40 &&
		(e->sta->deflink.ht_cap.cap & IEEE80211_HT_CAP_SUP_WIDTH_20_40);
	if (peer40)
		e->scb->flags |= SCB_IS40;
	else
		e->scb->flags &= ~SCB_IS40;
	wl->stream_build_peer = p;
	if (!brcms_stream_next_cookie(wl, &e->cookie)) {
		wl->stream_build_peer = NULL;
		return -EOVERFLOW;
	}
	e->owner_generation = wl->stream_assoc_generation[e->slot];
	if (brcms_cont_bank_begin(wl->wlc, p)) {
		wl->stream_build_peer = NULL;
		return -EIO;
	}
	ret = brcms_c_tx4_prepare_submit(wl->wlc, wl->pub->ieee_hw,
		batch, n, peer40, e->density, e->tid, e->scb, e->sta,
		&e->last_mcs, e->cookie);
	wl->stream_build_peer = NULL;
	if (ret == -EAGAIN) {
		if (experimental_43224_batchgap && batchgap_terminal_ns &&
		    batchgap_terminal_slot == e->slot)
			stream_gap_eagain++;
		if (experimental_43224_batchgap && batchgap3_terminal_ns) {
			stream_gap3_eagain++;
			batchgap3_terminal_ns = batchgap3_dispatch_ns = 0;
		}
		return ret;
	}
	if (brcms_txs_expected_close(wl->wlc->hw, ret))
		return ret;
	if (ret <= 0 || (unsigned int)ret > n) {
		brcms_exp_tx4_poison(wl->wlc, "prepare/DMA publication error");
		return ret ? ret : -EIO;
	}
	publish_ns = experimental_43224_batchgap ? ktime_get_ns() : 0;
	brcms_stream_publish_commit(wl, p, ret, publish_ns);
	return ret;
}


/* One turn visits at most every peer plus the native producer once, and
 * commits at most one physical group. A group is the initial fairness
 * quantum; airtime/performance policy is not inferred from this mechanism.
 * CONT singles participate in the same bounded selection. */
static bool brcms_stream_continuous_drain(struct brcms_info *wl)
{
	struct brcms_c_info *wlc = wl->wlc;
	struct brcms_tx_runtime *r = wlc->hw->txs.runtime;
	unsigned int i, visited;
	bool pending;
	lockdep_assert_held(&wl->lock);
	if (!r || !wl->stream_peers || wl->stream_stopping || !wl->pub->up || wl->tearing_down)
		return false;
	if (wl->stream_fault) {
		for (i = 0; i < BRCMS_STREAM_PEERS; i++)
			brcms_stream_drop_software(wl, &wl->stream_peers[i].tx);
		return false;
	}
	if (r->native_queue_unknown || brcms_txs_publication_check(wlc->hw))
		return false;
	if (r->grant.state == BRCMS_GRANT_POSTED && time_after_eq(jiffies, r->grant.deadline)) {
		brcms_txs_hold(wlc->hw, -ETIMEDOUT, "continuous physical grant timeout");
		return false;
	}
	if (r->schedule_next > BRCMS_STREAM_PEERS) {
		brcms_txs_hold(wlc->hw, -EPROTO, "continuous scheduler cursor invalid");
		return false;
	}
	pending = r->native_queued != 0;
	/* CPU expiration is housekeeping, not a physical publication turn. */
	for (i = 0; i < BRCMS_STREAM_PEERS; i++) {
		struct brcms_exp_peer *p = &wl->stream_peers[i];
		struct brcms_exp_tx4 *e = &p->tx;
		if (!p->used)
			continue;
		if (p->ps.phase) {
			pending = true;
			/* A PS request must not block the old STOP lease from reaching
			 * its core notification. This maintenance never publishes. */
			if (p->ps.phase == 1 && p->cont_stop.state == BRCMS_CONT_DRAINING &&
			    brcms_cont_running_step(wl, p, false) < 0)
				return false;
			if (p->ps.phase != 4 && time_after_eq(jiffies, p->ps.deadline)) {
				brcms_txs_hold(wlc->hw, -ETIMEDOUT, "PS-Poll service period timeout");
				return false;
			}
			continue;
		}
		pending |= e->submitted || e->n_pending || e->n_sleep_retry ||
			p->cont_stop.state == BRCMS_CONT_DRAINING;
		if (p->cont_stop.state == BRCMS_CONT_DRAINING) {
			if (brcms_cont_running_step(wl, p, false) < 0)
				return false;
			continue;
		}
		if (p->cont_stop.state != BRCMS_CONT_IDLE || !e->submitted || e->quiescing)
			continue;
		if (brcms_stream_batch_expired(wl, e)) {
			brcms_exp_tx4_poison(wlc, "physical batch terminal timeout");
			return false;
		}
		if (e->n_sleep_retry && e->held_deadline &&
		    time_after_eq(jiffies, e->held_deadline) && !brcms_stream_expire_held(wl, e, false))
			return false;
	}
	if (!dma_tx_grant_ready(wlc->hw))
		return pending;
	for (visited = 0; visited <= BRCMS_STREAM_PEERS; visited++) {
		unsigned int choice = (r->schedule_next + visited) % (BRCMS_STREAM_PEERS + 1);
		u64 serial = r->grant.serial;
		int ret = 0;
		if (choice == BRCMS_STREAM_PEERS) {
			dma_native_kick(wlc->hw);
			if (r->grant.state == BRCMS_GRANT_POSTED)
				ret = 1;
		} else {
			struct brcms_exp_peer *p = &wl->stream_peers[choice];
			struct brcms_exp_tx4 *e = &p->tx;
			if (!p->used || p->detached || e->quiescing)
				continue;
			if (p->ps.phase == 2)
				ret = brcms_ps_publish(wl, p);
			else if (p->ps.phase)
				continue;
			else if (p->cont_stop.state == BRCMS_CONT_DRAINING)
				ret = brcms_cont_running_step(wl, p, true);
			else if (p->cont_stop.state != BRCMS_CONT_IDLE || e->ps_sleeping)
				continue;
			else if (e->submitted && e->n_sleep_retry) {
				/* Expired CPU work waits for report capacity, even after wake. */
				if (e->held_deadline && time_after_eq(jiffies, e->held_deadline))
					continue;
				ret = brcms_stream_retry_submit(wlc, p);
			}
			else if (brcms_stream_can_publish(wl, p))
				ret = brcms_stream_fresh_submit(wl, p);
		}
		if (wl->stream_fault || brcms_txs_halted(wlc->hw))
			return false;
		if (ret < 0 && ret != -EAGAIN && ret != -ENOSPC)
			return false;
		if (ret <= 0)
			continue;
		if (r->grant.state != BRCMS_GRANT_POSTED || r->grant.serial == serial) {
			r->native_queue_unknown = true;
			brcms_txs_hold(wlc->hw, -EPROTO, "continuous turn lost physical grant");
			return false;
		}
		r->schedule_next = (choice + 1) % (BRCMS_STREAM_PEERS + 1);
		return true;
	}
	return pending;
}

/* Sleep-only backlog waits for RX/credit/wake events. Maintenance is armed
 * only at an existing absolute deadline, never by periodic empty polling. */
static unsigned long brcms_continuous_delay(struct brcms_info *wl)
{
	struct brcms_tx_runtime *r = wl->wlc->hw->txs.runtime;
	unsigned long next = 0, d;
	unsigned int i, j;
	if (r->grant.state == BRCMS_GRANT_POSTED)
		next = r->grant.deadline;
	for (i = 0; wl->stream_peers && i < BRCMS_STREAM_PEERS; i++) {
		struct brcms_exp_peer *p = &wl->stream_peers[i];
		if (!p->used)
			continue;
		d = p->ps.phase ? p->ps.deadline : 0;
		if (d && time_after(d, jiffies) && (!next || time_before(d, next))) next = d;
		d = p->tx.n_sleep_retry ? p->tx.held_deadline : 0;
		if (d && time_after(d, jiffies) && (!next || time_before(d, next))) next = d;
		d = !p->tx.ps_sleeping && p->tx.n_pending && !p->tx.submitted ? p->tx.collect_deadline : 0;
		if (d && time_after(d, jiffies) && (!next || time_before(d, next))) next = d;
		for (j = 0; j < BRCMS_CONT_MEMBERS; j++) {
			struct brcms_cont_member *m = &p->cont_bank.members[j];
			d = m->cpu_pending ? m->held_deadline : 0;
			if (d && time_after(d, jiffies) && (!next || time_before(d, next))) next = d;
		}
	}
	return next ? time_after(next, jiffies) ? next - jiffies : 1 : 0;
}

static void brcms_exp_tx16_drain(struct work_struct *work)
{
	u64 drain_entry_ns;
	u64 ps_entry_ns, ps_lock_ns;
	struct brcms_ps_diag *diag;
	struct brcms_info *wl = container_of(work, struct brcms_info, stream_drain);
	struct brcms_exp_peer *p;
	struct brcms_exp_tx4 *e;
	unsigned int i, n, k;
	unsigned long held_now;
	int ret;
	bool pending = false;

	drain_entry_ns = experimental_43224_batchgap ? ktime_get_ns() : 0;
	ps_entry_ns = brcms_txs_service_profile(wl->wlc->hw) ? ktime_get_ns() : 0;
	spin_lock_bh(&wl->lock);
	wl->producers |= PROD_TX;
	diag = brcms_stream_ps_diag(wl, NULL);
	ps_lock_ns = diag ? ktime_get_ns() : 0;
	brcms_batchgap3_drain_entry(wl, drain_entry_ns);
	if (brcms_txs_continuous_profile(wl->wlc->hw)) {
		pending = brcms_stream_continuous_drain(wl);
		goto out;
	}
	pending = brcms_cont_drain(wl);
	if (!wl->stream_peers || wl->stream_stopping || !wl->pub->up) {
		brcms_ps_diag_gate(diag, BRCMS_PS_GATE_DOWN, ps_entry_ns, ps_lock_ns);
		goto out;
	}
	if (wl->stream_fault) {
		brcms_ps_diag_gate(diag, BRCMS_PS_GATE_FAULT, ps_entry_ns, ps_lock_ns);
		for (i = 0; i < BRCMS_STREAM_PEERS; i++)
			brcms_stream_drop_software(wl, &wl->stream_peers[i].tx);
		goto out;
	}
	if (brcms_txs_publication_check(wl->wlc->hw)) {
		brcms_ps_diag_gate(diag, BRCMS_PS_GATE_PUBLICATION, ps_entry_ns, ps_lock_ns);
		goto out; /* raw queue and held retries retain CPU ownership */
	}
	/* Native warmup/QUIESCE leaves target AMPDU data CPU owned. The one
	 * RAW ARM will queue this worker again after physical drain. */
	if (brcms_txs_native_service(wl->wlc->hw)) {
		brcms_ps_diag_gate(diag, BRCMS_PS_GATE_NATIVE, ps_entry_ns, ps_lock_ns);
		goto out;
	}
	/* Each retained logical owner has independent deadlines and PS-held. */
	for (i = 0; i < BRCMS_STREAM_PEERS; i++) {
		p = &wl->stream_peers[i];
		if (!p->used || !p->tx.submitted)
			continue;
		if (p->cont_stop.state != BRCMS_CONT_IDLE)
			continue;
		/* Raw never retires or retries this batch. Its independent deadline
		 * owns closure; normal completion timeouts would invent a failure. */
		if (brcms_txs_native_profile(wl->wlc->hw) && wl->wlc->hw->txs.runtime &&
		    wl->wlc->hw->txs.runtime->lab.state == BRCMS_RAW_ARMED)
			goto out;
		pending = true;
		e = &p->tx;
		diag = brcms_stream_ps_diag(wl, e);
		if (diag)
			brcms_ps_diag_visit(diag, e->ps_sleeping, e->n_sleep_retry,
					   e->held_deadline, jiffies,
					   ps_entry_ns, ps_lock_ns, ktime_get_ns());
		if (brcms_stream_batch_expired(wl, e)) {
			brcms_ps_diag_gate(diag, BRCMS_PS_GATE_COMPLETION, ps_entry_ns, ps_lock_ns);
			brcms_exp_tx4_poison(wl->wlc, "physical batch terminal timeout");
			goto out;
		}
		if (e->quiescing) {
			brcms_ps_diag_gate(diag, BRCMS_PS_GATE_QUIESCE, ps_entry_ns, ps_lock_ns);
			continue;
		}
		/* Held retries are software-owned. Bound a sleeping peer's hold
		 * on the shared physical batch, reporting truthful NO_BACK. */
		if (e->n_sleep_retry && e->held_deadline &&
		    time_after_eq((held_now = jiffies), e->held_deadline)) {
			n = e->n_sleep_retry;
			if (diag)
				brcms_ps_diag_timeout(diag, e->ps_sleeping, n,
						     e->held_deadline, held_now, ktime_get_ns());
			stream_held_timeout_mpdu[e->slot] += n;
			for (k = 0; k < n; k++) {
				struct sk_buff *skb = brcms_stream_held_pop(e);
				struct ieee80211_hdr *h = (void *)(skb->data + D11_TXH_LEN + D11_PHY_HDR_LEN);
				u16 seq = le16_to_cpu(h->seq_ctrl) >> 4;
				brcms_ampdu_retry_clear(e->scb, e->tid, seq);
				brcms_exp_tx4_note(wl->wlc, e, seq, false, true);
				brcms_stream_fail_skb(wl, skb, true, true);
			}
			e->held_deadline = 0;
			if (diag)
				brcms_ps_diag_end(diag, BRCMS_PS_END_TIMEOUT, ktime_get_ns());
		} else if (e->n_sleep_retry && !e->ps_sleeping) {
			/* Other clients may have used descriptors reclaimed while
			 * this peer slept. Keep ownership until a descriptor really
			 * is available; native retry enqueue consumes skb on error.
			 */
			while (e->n_sleep_retry) {
				struct sk_buff *skb;
				u8 fifo = e->sleep_fifo[e->sleep_head];
				bool ready = brcms_c_stream_retry_ready(wl->wlc, fifo);
				if (diag)
					brcms_ps_diag_ready(diag, ready, jiffies, ktime_get_ns());
				if (!ready)
					break;
				brcms_ps_diag_handoff(diag, e->sleep_head, e->n_sleep_retry);
				skb = brcms_stream_held_pop(e);
				ret = brcms_c_ampdu_resume_sleep_retry(wl->wlc, skb, fifo, e->scb);
				if (ret) {
					brcms_exp_tx4_poison(wl->wlc, "held retry enqueue after readiness check failed");
					break;
				}
			}
			if (!e->n_sleep_retry) {
				e->held_deadline = 0;
				if (diag)
					brcms_ps_diag_end(diag, BRCMS_PS_END_DRAINED, ktime_get_ns());
			}
		}
		if (wl->stream_fault)
			goto out;
	}
	/* Mode 1 turns at terminal; mode 2 turns at publication. One batch/peer. */
	for (k = 0; k < BRCMS_STREAM_PEERS; k++) {
		i = (wl->stream_rr + k) % BRCMS_STREAM_PEERS;
		p = &wl->stream_peers[i];
		e = &p->tx;
		if (p->used && !experimental_43224_stream_daily && e->session_deadline &&
		    time_after_eq(jiffies, e->session_deadline)) {
			brcms_exp_tx4_poison(wl->wlc, "diagnostic lifetime budget");
			goto out;
		}
		if (!p->used || p->detached || !e->operational || e->quiescing ||
		    e->ps_sleeping || e->submitted || !e->n_pending)
			continue;
		pending = true;
		if (e->n_pending < BRCMS_EXP_TX16_BATCH &&
		    time_before(jiffies, e->collect_deadline))
			continue;
		if (!brcms_stream_can_publish(wl, p))
			continue;
		ret = brcms_stream_fresh_submit(wl, p);
		if (ret == -EAGAIN)
			goto arm;
		if (ret <= 0)
			goto out;
		goto arm;
	}
	if (!pending)
		goto out;
arm:
	mod_delayed_work(system_wq, &wl->stream_watchdog, 1);
out:
	/* Synchronize the physical BE stop/wake after atomic DMA publication.
	 * The legacy publisher bypasses brcms_c_txfifo() entirely.
	 */
	if (pending && !wl->stream_stopping && !wl->stream_fault &&
	    brcms_txs_publish_allowed(wl->wlc->hw)) {
		unsigned long delay = brcms_txs_continuous_profile(wl->wlc->hw) ?
			brcms_continuous_delay(wl) : 1;
		if (delay)
			mod_delayed_work(system_wq, &wl->stream_watchdog, delay);
	}
	brcms_c_stream_be_flow(wl->wlc);
	if (brcms_txs_continuous_profile(wl->wlc->hw))
		brcms_core_schedule(wl->wlc);
	brcms_wake_end(wl, PROD_TX);
	spin_unlock_bh(&wl->lock);
}

static void brcms_exp_tx4_watchdog(struct work_struct *work)
{
	struct brcms_info *wl = container_of(to_delayed_work(work),
					struct brcms_info, stream_watchdog);
	brcms_stream_queue(wl);
}

static bool brcms_stream_rates(struct ieee80211_sta *sta,
			       struct ieee80211_tx_info *ti, bool peer40)
{
	const u8 *mask = sta->deflink.ht_cap.mcs.rx_mask;
	u16 supported = mask[0] | (mask[1] << 8);
	int i;

	if (!supported)
		return false;
	for (i = 0; i < 2; i++) {
		struct ieee80211_tx_rate *r = &ti->control.rates[i];
		if (r->idx < 0)
			continue;
		if (!(r->flags & IEEE80211_TX_RC_MCS))
			return false;
		if (r->idx > 15 || !(supported & BIT(r->idx)))
			r->idx = fls(supported) - 1;
		if (!peer40)
			r->flags &= ~IEEE80211_TX_RC_40_MHZ_WIDTH;
	}
	return ti->control.rates[0].idx >= 0;
}

/* wl->lock. A capacity/lifecycle reservation is not a physical grant. The
 * caller retains BH/RCU across core dequeue and handling of the returned skb.
 * No borrowed core pointer is retained in the runtime or stack token. */
static int brcms_pull_fault(struct brcms_info *wl, const char *why)
{
	if (wl->wlc->hw->txs.runtime)
		wl->wlc->hw->txs.runtime->native_queue_unknown = true;
	brcms_txs_hold(wl->wlc->hw, -EPROTO, why);
	return -EPROTO;
}

bool brcms_pull_pending(struct brcms_c_info *wlc, u16 slot, u32 generation)
{
	const struct brcms_tx_runtime *r = wlc->hw->txs.runtime;
	return brcms_txs_continuous_profile(wlc->hw) && r && r->pull_active &&
		(slot == 0xffff || (r->pull_slot == slot && (!generation || r->pull_assoc == generation)));
}

unsigned int brcms_pull_native_reserved(struct brcms_hardware *hw)
{
	const struct brcms_tx_runtime *r = hw->txs.runtime;
	return brcms_txs_continuous_profile(hw) && r && r->pull_active && !r->pull_committing;
}

unsigned int brcms_pull_raw_reserved(struct brcms_info *wl,
				     const struct brcms_exp_tx4 *e)
{
	const struct brcms_tx_runtime *r = wl->wlc->hw->txs.runtime;
	return e->slot < BRCMS_STREAM_PEERS && brcms_pull_native_reserved(wl->wlc->hw) && r->pull_raw &&
		r->pull_slot == e->slot && r->pull_assoc == wl->stream_assoc_generation[e->slot];
}

static bool brcms_pull_token_matches(const struct brcms_tx_runtime *r,
				      const struct brcms_pull_token *t)
{
	return r && t && t->serial && r->pull_active == t->serial &&
		r->pull_slot == t->slot && r->pull_tid == t->tid && r->pull_raw == t->raw &&
		r->pull_assoc == t->assoc_generation && r->pull_ba == t->ba_generation &&
		r->pull_vif == t->vif_generation && r->pull_ps == t->ps_generation;
}

/* Both the raw slot (when applicable) and one native fallback slot are real
 * capacity. Core may change AMPDU eligibility before returning a frame. */
int brcms_pull_reserve(struct brcms_info *wl, u16 slot, u16 tid, bool raw,
			struct brcms_pull_token *t)
{
	struct brcms_hardware *hw = wl->wlc->hw;
	struct brcms_tx_runtime *r = hw->txs.runtime;
	struct brcms_exp_peer *p = NULL;
	unsigned int limit;
	lockdep_assert_held(&wl->lock);
	if (!t || t->serial)
		return brcms_pull_fault(wl, "core dequeue token already owned");
	if (wl->pull_closed || !brcms_txs_continuous_profile(hw) || !r || !brcms_txs_publish_allowed(hw) ||
	    wl->stream_stopping || wl->stream_fault || wl->tearing_down || wl->mute_tx ||
	    !wl->pub->up || !wl->wlc->vif || wl->wlc->vif->type != NL80211_IFTYPE_AP ||
	    !wl->cont_vif_generation)
		return -ESHUTDOWN;
	if (r->native_queue_unknown || r->native_queued > BRCMS_NATIVE_QUEUE_MAX ||
	    r->native_head >= BRCMS_NATIVE_QUEUE_MAX)
		return brcms_pull_fault(wl, "core dequeue native capacity identity");
	if (r->pull_active || r->native_queued == BRCMS_NATIVE_QUEUE_MAX)
		return -EAGAIN;
	if (tid > IEEE80211_NUM_TIDS || (raw && tid >= IEEE80211_NUM_TIDS))
		return -EINVAL;
	if (slot != 0xffff) {
		if (!wl->stream_peers || slot >= BRCMS_STREAM_PEERS)
			return -EINVAL;
		p = &wl->stream_peers[slot];
		if (!p->used || p->detached || !p->tx.sta || p->tx.slot != slot ||
		    p->tx.scb != &p->scb || !wl->stream_assoc_generation[slot] ||
		    p->tx.quiescing || (p->tx.ps_sleeping && !p->ps.pulling) || p->cont_stop.reserves_lease)
			return -EAGAIN;
	} else if (raw) {
		return -EINVAL;
	}
	if (raw) {
		if (!p->authorized || !p->tx.started || !p->tx.operational ||
		    p->cont_stop.state != BRCMS_CONT_IDLE || p->tx.tid != tid)
			return -EAGAIN;
		if (p->tx.n_pending > BRCMS_EXP_TX16_LIMIT || p->tx.raw_head >= BRCMS_EXP_TX16_LIMIT ||
		    p->tx.raw_tail >= BRCMS_EXP_TX16_LIMIT)
			return brcms_pull_fault(wl, "core dequeue raw capacity identity");
		limit = min_t(unsigned int, brcms_pack_limit(p), p->tx.buf_size);
		if (!limit || p->tx.n_pending >= limit)
			return -EAGAIN;
		if (p->tx.large_slots && p->tx.n_pending) {
			u64 mask = BIT_ULL(p->tx.n_pending) - 1;
			u64 large = ror64(p->tx.large_slots, p->tx.raw_head) & mask;

			if (p->tx.n_pending + hweight64(large) >= limit)
				return -EAGAIN;
		}
	}
	if (r->pull_serial == ~(u64)0)
		return brcms_pull_fault(wl, "core dequeue serial exhausted");
	*t = (struct brcms_pull_token){.serial = ++r->pull_serial, .slot = slot,
		.tid = tid, .raw = raw, .vif_generation = wl->cont_vif_generation,
		.assoc_generation = p ? wl->stream_assoc_generation[slot] : 0,
		.ba_generation = p ? p->ba_generation : 0,
		.ps_generation = p ? p->ps_generation : 0};
	r->pull_active = t->serial; r->pull_slot = slot; r->pull_tid = tid;
	r->pull_raw = raw; r->pull_committing = false;
	r->pull_assoc = t->assoc_generation; r->pull_ba = t->ba_generation;
	r->pull_vif = t->vif_generation; r->pull_ps = t->ps_generation;
	return 0;
}

/* A stale policy/association is a normal cancellation, not an ownership
 * contradiction. The caller still owns the returned skb and must consume it
 * once before release. Success requires wl to stay locked through handling. */
int brcms_pull_commit(struct brcms_info *wl, const struct brcms_pull_token *t)
{
	struct brcms_tx_runtime *r = wl->wlc->hw->txs.runtime;
	struct brcms_exp_peer *p;
	lockdep_assert_held(&wl->lock);
	if (!brcms_pull_token_matches(r, t) || r->pull_committing)
		return brcms_pull_fault(wl, "core dequeue commit token mismatch");
	if (wl->pull_closed || !brcms_txs_publish_allowed(wl->wlc->hw) || r->native_queue_unknown ||
	    !wl->pub->up || wl->stream_stopping || wl->stream_fault || wl->tearing_down ||
	    wl->mute_tx || !wl->wlc->vif || wl->wlc->vif->type != NL80211_IFTYPE_AP ||
	    t->vif_generation != wl->cont_vif_generation)
		return -ESHUTDOWN;
	if (t->slot != 0xffff) {
		if (!wl->stream_peers || t->slot >= BRCMS_STREAM_PEERS)
			return -ESTALE;
		p = &wl->stream_peers[t->slot];
		if (!p->used || p->detached || p->tx.slot != t->slot || !p->tx.sta ||
		    p->tx.scb != &p->scb || p->tx.quiescing || (p->tx.ps_sleeping && !p->ps.pulling) ||
		    p->cont_stop.reserves_lease ||
		    wl->stream_assoc_generation[t->slot] != t->assoc_generation ||
		    p->ba_generation != t->ba_generation || p->ps_generation != t->ps_generation ||
		    (t->raw && (!p->authorized || !p->tx.started || !p->tx.operational ||
				p->tx.tid != t->tid || p->cont_stop.state != BRCMS_CONT_IDLE)))
			return -ESTALE;
	}
	/* Capacity becomes available to this locked consumer, while the active
 * lifecycle record still excludes physical publication and teardown. */
	r->pull_committing = true;
	return 0;
}

int brcms_pull_release(struct brcms_info *wl, struct brcms_pull_token *t)
{
	struct brcms_hardware *hw = wl->wlc->hw;
	struct brcms_tx_runtime *r = hw->txs.runtime;
	lockdep_assert_held(&wl->lock);
	if (!brcms_pull_token_matches(r, t))
		return brcms_pull_fault(wl, "core dequeue release token mismatch");
	r->pull_active = 0;
	r->pull_committing = r->pull_raw = false;
	r->pull_slot = r->pull_tid = 0;
	r->pull_assoc = r->pull_ba = r->pull_vif = 0; r->pull_ps = 0;
	t->serial = 0;
	dma_tx_grant_retire(hw);
	brcms_stream_reap_quiesced(wl->wlc);
	brcms_native_schedule(wl->wlc);
	wake_up(&wl->tx_flush_wq);
	return 0;
}

static void brcms_ops_tx_locked(struct ieee80211_hw *hw,
			 struct ieee80211_tx_control *control, struct sk_buff *skb)
{
	struct brcms_info *wl = hw->priv;
	struct ieee80211_tx_info *ti = IEEE80211_SKB_CB(skb);
	struct ieee80211_hdr *hdr = (void *)skb->data;
	struct brcms_exp_peer *p;
	struct brcms_exp_tx4 *e;
	struct scb *scb = &wl->wlc->pri_scb;
	bool peer40;
	lockdep_assert_held(&wl->lock);
    if (brcms_fence_validation_blocks_data(hdr->frame_control)) {
        atomic64_inc(&dma_fence_validation_data_rejected);
        goto drop; /* True unsubmitted free, no ACK/status fabrication. */
    }
	if (!brcms_cc_admit(wl->wlc, skb))
		goto drop;
	hdr = (void *)skb->data; /* software may have expanded tailroom */
	p = brcms_stream_peer(control->sta);
	peer40 = wl->experimental_ht40_active && control->sta &&
		control->sta->deflink.bandwidth >= IEEE80211_STA_RX_BW_40 &&
		(control->sta->deflink.ht_cap.cap & IEEE80211_HT_CAP_SUP_WIDTH_20_40);
	if (!wl->pub->up || wl->stream_stopping || wl->stream_fault)
		goto drop;
	if (brcms_txs_continuous_profile(wl->wlc->hw) && p && p->used && !p->detached &&
	    (ti->flags & IEEE80211_TX_CTL_NO_PS_BUFFER) && ieee80211_is_data(hdr->frame_control) &&
	    ((p->authorized && brcms_ps_private_count(p)) || brcms_ps_native_more(wl, p)))
		hdr->frame_control |= cpu_to_le16(IEEE80211_FCTL_MOREDATA);
	if (wl->experimental_tx4_enabled && (ti->flags & IEEE80211_TX_CTL_AMPDU)) {
		if (!p || !p->used || p->detached)
			goto fail;
		e = &p->tx;
		/* The aggregate profile must remain convertible without changing
		 * authenticated QoS bits in an already encrypted MPDU. */
		if (skb_is_nonlinear(skb) || skb->len < 26 ||
		    !ieee80211_is_data_qos(hdr->frame_control) ||
		    skb->len < ieee80211_hdrlen(hdr->frame_control) ||
		    ieee80211_has_morefrags(hdr->frame_control) ||
		    (le16_to_cpu(hdr->seq_ctrl) & IEEE80211_SCTL_FRAG) ||
		    (ti->flags & IEEE80211_TX_CTL_NO_ACK) ||
		    (*ieee80211_get_qos_ctl(hdr) & IEEE80211_QOS_CTL_ACK_POLICY_MASK))
			goto drop;
		if (!e->operational || e->quiescing || skb->priority != e->tid ||
		    !ieee80211_is_data_qos(hdr->frame_control) ||
		    ieee80211_get_tid(hdr) != e->tid ||
		    (ti->flags & IEEE80211_TX_CTL_ASSIGN_SEQ) ||
		    is_multicast_ether_addr(hdr->addr1) ||
		    !brcms_stream_rates(control->sta, ti, peer40)) {
			stream_raw_invalid_reject[e->slot]++;
			goto fail;
		}
		if (e->n_pending + brcms_pull_raw_reserved(wl, e) >= BRCMS_EXP_TX16_LIMIT) {
			stream_raw_full_reject[e->slot]++;
			goto fail;
		}
		if (!experimental_43224_stream_daily &&
		    e->accepted >= BRCMS_EXP_STREAM_BUDGET)
			goto fail;
		/* Charge a full pair twice against prefetch. The bitmap records
		 * storage shape only; ownership stays in the existing ring.
		 */
		BUILD_BUG_ON(BRCMS_EXP_TX16_LIMIT != 64);
		if (skb->len > 2000)
			e->large_slots |= BIT_ULL(e->raw_tail);
		else if (e->large_slots)
			e->large_slots &= ~BIT_ULL(e->raw_tail);
		e->pending[e->raw_tail] = skb;
		e->raw_tail = (e->raw_tail + 1) % BRCMS_EXP_TX16_LIMIT;
		e->n_pending++;
		if (e->n_pending > stream_raw_high_water[e->slot])
			stream_raw_high_water[e->slot] = e->n_pending;
		e->accepted++;
		if (!experimental_43224_stream_daily && !e->session_deadline)
			e->session_deadline = jiffies + msecs_to_jiffies(180000);
		if (e->n_pending == 1)
			e->collect_deadline = jiffies + brcms_stream_collect_wait(wl);
		/* Stop before the 64-slot ring fills, leaving late TX slack. */
		brcms_c_stream_be_flow(wl->wlc);
		if (wl->pull_running)
			wl->pull_stream_enqueued = true;
		else
			brcms_stream_queue(wl);
		goto out;
	}
	if (control->sta) {
		struct brcms_sta_priv *sp = (void *)control->sta->drv_priv;
		scb = p && p->used ? &p->scb : &sp->unicast_scb;
		if (peer40)
			scb->flags |= SCB_IS40;
		else
			scb->flags &= ~SCB_IS40;
	}
	brcms_c_sendpkt_mac80211(wl->wlc, skb, hw, peer40, scb, control->sta);
	goto out;
fail:
	brcms_stream_fail_skb(wl, skb, false, true);
	goto out;
drop:
	ieee80211_free_txskb(hw, skb);
out:
	return;
}

static void brcms_ops_tx(struct ieee80211_hw *hw,
                         struct ieee80211_tx_control *control, struct sk_buff *skb)
{
 struct brcms_info *wl = hw->priv;
 spin_lock_bh(&wl->lock);
 brcms_ops_tx_locked(hw, control, skb);
 spin_unlock_bh(&wl->lock);
}

/* One core producer, serialized by wiphy. wl protects admission, capacity and
 * closure. No core pointer escapes a BH/RCU-protected dequeue transaction. */
#define BRCMS_PULL_BUDGET 64
#define BRCMS_PULL_NONBE_BUDGET 16
#define BRCMS_PULL_VISITS (BRCMS_STREAM_PEERS * (IEEE80211_NUM_TIDS + 1) + IEEE80211_NUM_ACS)

/* Private PS shares the W/BH/RCU consumer with RX and TX status. */
static bool brcms_ps_live(struct brcms_info *wl, struct brcms_exp_peer *p)
{
	/* Association identity protects core control-port/EAPOL service before
	 * authorization. Private data has separate selection/publication gates. */
	return p->used && !p->detached && p->tx.sta &&
		p->tx.slot < BRCMS_STREAM_PEERS && p->tx.scb == &p->scb && !p->tx.quiescing &&
		p->ps.assoc_generation == wl->stream_assoc_generation[p->tx.slot] &&
		p->ps.ba_generation == p->ba_generation && p->ps.vif_generation == wl->cont_vif_generation &&
		wl->wlc->vif && wl->wlc->vif->type == NL80211_IFTYPE_AP && wl->pub->up &&
		!wl->tearing_down && !wl->stream_stopping && !wl->stream_fault;
}

bool brcms_ps_ref_live(struct brcms_c_info *wlc, const struct brcms_cont_ref *ref)
{
	struct brcms_info *wl = wlc->wl;
	struct brcms_exp_peer *p;
	if (!brcms_txs_continuous_profile(wlc->hw) || !wl->stream_peers ||
	    !ref || ref->slot >= BRCMS_STREAM_PEERS)
		return false;
	p = &wl->stream_peers[ref->slot];
	return p->ps.phase == 2 && brcms_ps_live(wl, p) &&
		ref->assoc_generation == p->ps.ref.assoc_generation &&
		ref->ba_generation == p->ps.ref.ba_generation && ref->batch_cookie == p->ps.ref.batch_cookie &&
		ref->slot == p->ps.ref.slot && ref->origin == p->ps.ref.origin && ref->member == p->ps.ref.member;
}

static bool brcms_mechanism_ps_matches(struct brcms_mechanism_ps *m,
				      struct brcms_exp_peer *p)
{
	return m->stage && m->serial == p->ps.serial && m->slot == p->tx.slot &&
		m->assoc == p->ps.assoc_generation && m->ba == p->ps.ba_generation &&
		m->vif == p->ps.vif_generation;
}

static void brcms_mechanism_ps_selected(struct brcms_info *wl,
				      struct brcms_exp_peer *p)
{
	struct brcms_mechanism_diag *d = &wl->wlc->hw->txs.runtime->mechanism;
	struct brcms_mechanism_ps *m = &d->ps;
	brcms_mechanism_inc(&d->ps_selected);
	if (m->stage == 4 && m->sta_live && m->eosp)
		return;
	if (m->stage)
		brcms_mechanism_inc(&d->ps_replaced);
	*m = (struct brcms_mechanism_ps){
		.stage = 1, .serial = p->ps.serial, .slot = p->tx.slot,
		.assoc = p->ps.assoc_generation, .ba = p->ps.ba_generation,
		.vif = p->ps.vif_generation, .cookie = p->ps.ref.batch_cookie,
		.origin = p->ps.ref.origin, .member = p->ps.ref.member,
		.sleeping = p->tx.ps_sleeping,
	};
}

static void brcms_mechanism_ps_returned(struct brcms_info *wl, u64 serial,
				      bool sta_live, u32 flags)
{
	struct brcms_mechanism_ps *m = &wl->wlc->hw->txs.runtime->mechanism.ps;
	if (m->stage != 3 || m->report_serial != serial)
		return;
	m->stage = 4;
	m->sta_live = sta_live;
	m->eosp = !!(flags & IEEE80211_TX_STATUS_EOSP);
	m->ack = !!(flags & IEEE80211_TX_STAT_ACK);
}

static unsigned int brcms_ps_private_count(struct brcms_exp_peer *p)
{
	unsigned int i, owned = 0;
	for (i = 0; i < BRCMS_CONT_MEMBERS; i++) {
		struct brcms_cont_member *m = &p->cont_bank.members[i];
		owned += m->format != BRCMS_CONT_EMPTY && !m->terminal;
	}
	return p->tx.n_pending + max_t(unsigned int, owned, p->tx.n_sleep_retry);
}

static u16 brcms_ps_tim(struct brcms_exp_peer *p)
{
	return p->used && !p->detached && p->authorized && p->tx.sta && p->tx.ps_sleeping &&
		p->tx.tid < IEEE80211_NUM_TIDS && brcms_ps_private_count(p) ? BIT(p->tx.tid) : 0;
}

static bool brcms_ps_ready(struct brcms_info *wl)
{
	unsigned int i, slots;
	if (!wl->stream_peers || !wl->wlc->hw->txs.runtime)
		return false;
	slots = brcms_peer_span(wl);
	for (i = 0; i < slots; i++) {
		struct brcms_exp_peer *p = &wl->stream_peers[i];
		if (!p->used || p->detached || !p->tx.sta)
			continue;
		if (p->ps.tim != brcms_ps_tim(p) ||
		    (p->ps.phase == 1 && !p->ps.waiting && dma_tx_grant_ready(wl->wlc->hw)) ||
		    (p->ps.phase == 4 && p->ps.fence <= wl->wlc->hw->txs.runtime->reports.last_order))
			return true;
	}
	return false;
}

static void brcms_ops_release_buffered_frames(struct ieee80211_hw *hw,
	struct ieee80211_sta *sta, u16 tids, int num_frames,
	enum ieee80211_frame_release_type reason, bool more_data)
{
	struct brcms_info *wl = hw->priv;
	struct brcms_exp_peer *p;
	if (!brcms_txs_continuous_profile(wl->wlc->hw))
		return;
	spin_lock_bh(&wl->lock);
	p = brcms_stream_peer(sta);
	if (!p || !p->used || p->detached || p->tx.sta != sta || p->tx.quiescing)
		goto out;
	if (reason != IEEE80211_FRAME_RELEASE_PSPOLL || num_frames != 1 || !tids ||
	    p->ps.phase || p->ps.serial == ~(u64)0) {
		brcms_txs_hold(wl->wlc->hw, -EPROTO, "PS release outside single PS-Poll contract");
		goto out;
	}
	p->ps.serial++;
	p->ps.assoc_generation = wl->stream_assoc_generation[p->tx.slot];
	p->ps.ba_generation = p->ba_generation;
	p->ps.vif_generation = wl->cont_vif_generation;
	p->ps.tids = tids; p->ps.more = more_data; p->ps.phase = 1;
	p->ps.waiting = false;
	p->ps.deadline = jiffies + msecs_to_jiffies(1500);
	p->ps.native_serial = p->ps.physical_serial = p->ps.report_serial = 0;
	memset(&p->ps.ref, 0, sizeof(p->ps.ref));
	brcms_core_schedule(wl->wlc);
	mod_delayed_work(system_wq, &wl->stream_watchdog, 1);
out:
	spin_unlock_bh(&wl->lock);
}

/* Core-owned responses already carry NO_PS_BUFFER and EOSP. */
static void brcms_ops_allow_buffered_frames(struct ieee80211_hw *hw,
	struct ieee80211_sta *sta, u16 tids, int num_frames,
	enum ieee80211_frame_release_type reason, bool more_data)
{
	struct brcms_info *wl = hw->priv;
	(void)sta; (void)more_data;
	if (!brcms_txs_continuous_profile(wl->wlc->hw))
		return;
	spin_lock_bh(&wl->lock);
	if (reason != IEEE80211_FRAME_RELEASE_PSPOLL || num_frames != 1 || !tids)
		brcms_txs_hold(wl->wlc->hw, -EPROTO, "core PS allowance outside PS-Poll contract");
	spin_unlock_bh(&wl->lock);
}

static void brcms_ps_bits(struct sk_buff *skb, bool prepared, bool more)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct ieee80211_hdr *hdr = (void *)(skb->data + (prepared ? D11_TXH_LEN + D11_PHY_HDR_LEN : 0));
	if (more)
		hdr->frame_control |= cpu_to_le16(IEEE80211_FCTL_MOREDATA);
	else
		hdr->frame_control &= ~cpu_to_le16(IEEE80211_FCTL_MOREDATA);
	if (ieee80211_is_data_qos(hdr->frame_control))
		*ieee80211_get_qos_ctl(hdr) &= ~IEEE80211_QOS_CTL_EOSP;
	if (prepared) {
		struct d11txh *txh = (void *)skb->data;
		txh->MacFrameControl = hdr->frame_control;
		txh->MacTxControlLow |= cpu_to_le16(TXC_IGNOREPMQ);
	}
	info->flags |= IEEE80211_TX_CTL_NO_PS_BUFFER | IEEE80211_TX_CTL_REQ_TX_STATUS | IEEE80211_TX_STATUS_EOSP;
}

static bool brcms_ps_core_more(struct brcms_exp_peer *p)
{
	unsigned int tid;
	for (tid = 0; tid < IEEE80211_NUM_TIDS; tid++) {
		unsigned long frames = 0, bytes = 0;
		if (p->tx.sta->txq[tid])
			ieee80211_txq_get_depth(p->tx.sta->txq[tid], &frames, &bytes);
		if (frames)
			return true;
	}
	return false;
}

/* Driver-native owners and queued filtered handbacks are not yet represented
 * in the core's PS queues when release_buffered_frames supplies more_data. */
static bool brcms_ps_native_more(struct brcms_info *wl, struct brcms_exp_peer *p)
{
	struct brcms_tx_runtime *r = wl->wlc->hw->txs.runtime;
	unsigned int i;
	u32 generation = wl->stream_assoc_generation[p->tx.slot];
	if (!r || r->native_queue_unknown || r->native_head >= BRCMS_NATIVE_QUEUE_MAX ||
	    r->native_queued > BRCMS_NATIVE_QUEUE_MAX)
		return true; /* invalid ownership is separately retained, never suppressed */
	for (i = 0; i < r->native_queued; i++) {
		struct brcms_native_pending *e = &r->native_pending[(r->native_head + i) % BRCMS_NATIVE_QUEUE_MAX];
		if (e->slot == p->tx.slot && e->generation == generation)
			return true;
	}
	for (i = 0; i < BRCMS_CORE_TX_REPORT_MAX; i++) {
		struct brcms_core_report_entry *e = &r->reports.entries[i];
		if (e->state == BRCMS_REPORT_QUEUED && e->ref.slot == p->tx.slot &&
		    e->ref.assoc_generation == generation && e->skb &&
		    (IEEE80211_SKB_CB(e->skb)->flags & IEEE80211_TX_STAT_TX_FILTERED))
			return true;
	}
	return false;
}

/* W/BH/RCU and wl on entry/return. Save what was actually announced, so a
 * concurrent producer's changed desired state remains dirty after callback. */
static void brcms_ps_sync_tim(struct brcms_info *wl, struct brcms_exp_peer *p)
{
	struct ieee80211_sta *sta = p->tx.sta;
	u32 assoc = wl->stream_assoc_generation[p->tx.slot];
	u16 desired = brcms_ps_tim(p), changed = desired ^ p->ps.tim;
	unsigned int tid;
	if (!changed)
		return;
	spin_unlock_bh(&wl->lock);
	for (tid = 0; tid < IEEE80211_NUM_TIDS; tid++)
		if (changed & BIT(tid))
			ieee80211_sta_set_buffered(sta, tid, !!(desired & BIT(tid)));
	spin_lock_bh(&wl->lock);
	if (p->used && !p->detached && p->tx.sta == sta &&
	    wl->stream_assoc_generation[p->tx.slot] == assoc)
		p->ps.tim = desired;
}

static void brcms_ps_finish_empty(struct brcms_info *wl, struct brcms_exp_peer *p)
{
	p->ps.phase = 4;
	p->ps.fence = wl->wlc->hw->txs.runtime->reports.order_serial;
}

/* True if completing a power-save response asked for native work. */
bool brcms_ps_report_returned(struct brcms_info *wl, u64 serial, bool live, u32 flags)
{
	unsigned int i, slots;
	bool changed = false;

	lockdep_assert_held(&wl->lock);
	brcms_mechanism_ps_returned(wl, serial, live, flags);
	if (!wl->stream_peers)
		return false;
	slots = brcms_peer_span(wl);
	for (i = 0; i < slots; i++) {
		struct brcms_exp_peer *p = &wl->stream_peers[i];
		if (p->ps.phase == 3 && p->ps.report_serial == serial) {
			/* The real core status/EOSP call has returned. */
			p->ps.phase = 0; p->ps.report_serial = 0;
			p->ps.native_serial = p->ps.physical_serial = 0;
			memset(&p->ps.ref, 0, sizeof(p->ps.ref));
			brcms_native_schedule(wl->wlc);
			changed = true;
		}
	}
	return changed;
}

void brcms_ps_report_queued(struct brcms_c_info *wlc,
	struct brcms_dma_tx_completion *done, unsigned int member)
{
	struct brcms_tx_runtime *r = wlc->hw->txs.runtime;
	struct brcms_exp_peer *p;
	if (!r || !done || member || done->count != 1 || !wlc->wl->stream_peers ||
	    r->grant.slot >= BRCMS_STREAM_PEERS)
		return;
	p = &wlc->wl->stream_peers[r->grant.slot];
	if (p->ps.phase != 3 || p->ps.assoc_generation != r->grant.assoc_generation ||
	    p->ps.vif_generation != r->grant.vif_generation)
		return;
	if ((p->ps.physical_serial && p->ps.physical_serial == done->grant_serial) ||
	    (p->ps.native_serial && p->ps.native_serial == r->grant.native_enqueue_serial)) {
		p->ps.report_serial = done->reports[0].serial;
		if (r->mechanism.ps.stage == 2 &&
		    brcms_mechanism_ps_matches(&r->mechanism.ps, p) &&
		    r->mechanism.ps.physical_serial == done->grant_serial) {
			r->mechanism.ps.report_serial = done->reports[0].serial;
			r->mechanism.ps.stage = 3;
		}
	}
}

/* Choose old private owners before a later core sequence. */
static int brcms_ps_select_private(struct brcms_info *wl, struct brcms_exp_peer *p)
{
	struct brcms_exp_tx4 *e = &p->tx;
	struct brcms_cont_bank *b = &p->cont_bank;
	struct brcms_cont_ref ref = {.slot = e->slot, .assoc_generation = p->ps.assoc_generation,
		.ba_generation = p->ps.ba_generation};
	struct sk_buff *skb;
	unsigned int i;
	/* Keep every private owner intact while unauthorized. mac80211's core
	 * dequeue still filters the port and can return permitted EAPOL/NULL. */
	if (!p->authorized)
		return 0;
	if (!(p->ps.tids & BIT(e->tid)))
		return brcms_ps_private_count(p) ? -EAGAIN : 0;
	brcms_cont_reap_bank(wl->wlc, p);
	for (i = 0; i < BRCMS_CONT_MEMBERS; i++) {
		struct brcms_cont_member *m = &b->members[i];
		if (!m->cpu_pending || m->posted || m->report_pending || m->terminal)
			continue;
		ref.origin = b->origin; ref.batch_cookie = b->batch_cookie;
		ref.member = b->origin == BRCMS_CONT_RAW_DRAIN ? b->raw_member : i;
		p->ps.ref = ref; p->ps.phase = 2;
		return 1;
	}
	if (e->n_sleep_retry) {
		if (e->n_sleep_retry > BRCMS_EXP_TX16_BATCH || e->sleep_head >= BRCMS_EXP_TX16_BATCH ||
		    e->sleep_fifo[e->sleep_head] != TX_AC_BE_FIFO)
			return -EPROTO;
		skb = e->sleep_retry[e->sleep_head];
		if (!skb || !brcms_stream_retry_member(wl->wlc, e, skb, false) ||
		    !brcms_stream_retry_unique(wl->wlc, e, skb, true) ||
		    brcms_cont_old_ref(wl->wlc, e, skb, &ref))
			return -EPROTO;
		p->ps.ref = ref; p->ps.phase = 2;
		if (brcms_cont_take_cpu(wl->wlc, &ref, skb, e->held_deadline))
			return -EPROTO;
		brcms_stream_held_pop(e);
		return 1;
	}
	if (e->submitted || brcms_cont_bank_busy(p))
		return -EAGAIN;
	if (!e->n_pending)
		return 0;
	if (e->n_pending > BRCMS_EXP_TX16_LIMIT || e->raw_head >= BRCMS_EXP_TX16_LIMIT ||
	    (p->cont_stop.state == BRCMS_CONT_DRAINING && !p->cont_stop.raw_left))
		return -EPROTO;
	skb = e->pending[e->raw_head];
	ref.origin = BRCMS_CONT_RAW_DRAIN;
	ref.member = p->cont_stop.state == BRCMS_CONT_DRAINING ? p->cont_stop.raw_ordinal : 0;
	p->ps.ref = ref; p->ps.phase = 2;
	if (!skb || !dma_tx_skb_cpu_only(wl->wlc->hw, skb) || brcms_cont_take_raw(wl->wlc, p, skb, &ref))
		return -EPROTO;
	e->pending[e->raw_head] = NULL;
	e->raw_head = (e->raw_head + 1) % BRCMS_EXP_TX16_LIMIT; e->n_pending--;
	if (p->cont_stop.state == BRCMS_CONT_DRAINING) {
		p->cont_stop.raw_left--; p->cont_stop.raw_ordinal++;
	}
	return 1;
}

static struct sk_buff *brcms_ps_null_response(struct brcms_info *wl,
	struct ieee80211_sta *sta, unsigned int tid, bool more)
{
	struct sk_buff *skb;
	struct ieee80211_hdr *h;
	struct ieee80211_sta *prepared_sta = NULL;
	struct ieee80211_vif *vif = wl->wlc->vif;
	/* A PS-Poll empty response is a data null, never the UAPSD
	 * convenience API. tx_prepare_skb consumes on false.
	 */
	skb = dev_alloc_skb(wl->pub->ieee_hw->extra_tx_headroom + 24);
	if (skb) {
		skb_reserve(skb, wl->pub->ieee_hw->extra_tx_headroom);
		h = skb_put_zero(skb, 24);
		h->frame_control = cpu_to_le16(IEEE80211_FTYPE_DATA |
			IEEE80211_STYPE_NULLFUNC | IEEE80211_FCTL_FROMDS |
			(more ? IEEE80211_FCTL_MOREDATA : 0));
		ether_addr_copy(h->addr1, sta->addr);
		ether_addr_copy(h->addr2, vif->addr);
		ether_addr_copy(h->addr3, vif->addr);
		skb->priority = tid;
		skb_set_queue_mapping(skb, (const u8[]){2, 3, 3, 2, 1, 1, 0, 0}[skb->priority & 7]);
		IEEE80211_SKB_CB(skb)->flags = IEEE80211_TX_CTL_NO_PS_BUFFER |
			IEEE80211_TX_CTL_REQ_TX_STATUS;
		if (!ieee80211_tx_prepare_skb(wl->pub->ieee_hw, vif, skb,
			NL80211_BAND_5GHZ, &prepared_sta)) {
			skb = NULL;
		} else if (prepared_sta != sta) {
			ieee80211_free_txskb(wl->pub->ieee_hw, skb);
			skb = NULL;
		}
	}
	return skb;
}

static void brcms_ps_service(struct brcms_info *wl)
{
	struct ieee80211_hw *hw = wl->pub->ieee_hw;
	unsigned int i;
	if (!wl->stream_peers || wl->core_closed)
		return;
	for (i = 0; i < BRCMS_STREAM_PEERS; i++) {
		struct brcms_exp_peer *p = &wl->stream_peers[i];
		struct brcms_pull_token token = {0};
		struct ieee80211_tx_control control = {0};
		struct sk_buff *skb;
		struct ieee80211_txq *txq = NULL;
		unsigned int tid;
		int error;
		if (!p->used || p->detached || !p->tx.sta)
			continue;
		brcms_ps_sync_tim(wl, p);
		if (!p->ps.phase || !brcms_ps_live(wl, p))
			continue;
		if (p->ps.phase == 4 && p->ps.fence <= wl->wlc->hw->txs.runtime->reports.last_order) {
			struct ieee80211_sta *sta = p->tx.sta;
			p->ps.phase = 0;
			spin_unlock_bh(&wl->lock);
			ieee80211_sta_eosp(sta);
			spin_lock_bh(&wl->lock);
			continue;
		}
		if (p->ps.phase != 1 || !dma_tx_grant_ready(wl->wlc->hw))
			continue;
		error = brcms_ps_select_private(wl, p);
		if (error == -EAGAIN) {
			p->ps.waiting = true;
			continue;
		}
		if (error < 0) {
			brcms_stream_retry_fault(wl->wlc, "PS private CPU selection conflict");
			return;
		}
		if (error > 0) {
			brcms_mechanism_ps_selected(wl, p);
			p->ps.more |= brcms_ps_core_more(p) || brcms_ps_native_more(wl, p);
			brcms_stream_queue(wl);
			continue;
		}
		for (tid = 0; tid < IEEE80211_NUM_TIDS; tid++)
			if ((p->ps.tids & BIT(tid)) && p->tx.sta->txq[tid]) {
				txq = p->tx.sta->txq[tid]; break;
			}
		if (!txq)
			tid = __ffs(p->ps.tids);
		p->ps.pulling = true;
		error = brcms_pull_reserve(wl, p->tx.slot, tid, false, &token);
		if (error) {
			p->ps.pulling = false;
			p->ps.waiting = true;
			continue;
		}
		control.sta = p->tx.sta;
		spin_unlock_bh(&wl->lock);
		skb = txq ? ieee80211_tx_dequeue(hw, txq) : NULL;
		if (!skb)
			skb = brcms_ps_null_response(wl, control.sta, tid, p->ps.more);
		spin_lock_bh(&wl->lock);
		error = skb ? brcms_pull_commit(wl, &token) : 0;
		if (skb && !error) {
			IEEE80211_SKB_CB(skb)->flags &= ~IEEE80211_TX_CTL_AMPDU;
			brcms_ps_bits(skb, false, p->ps.more || brcms_ps_core_more(p));
			p->ps.phase = 3;
			p->ps.native_serial = wl->wlc->hw->txs.runtime->native_enqueue_serial + 1;
			brcms_ops_tx_locked(hw, &control, skb);
			if (!p->ps.native_serial || p->ps.native_serial != wl->wlc->hw->txs.runtime->native_enqueue_serial)
				brcms_ps_finish_empty(wl, p);
		} else {
			if (skb) {
				if (error == -EPROTO)
					brcms_exp_quarantine(wl->wlc, skb, "PS dequeue token conflict");
				else
					ieee80211_free_txskb(hw, skb);
			}
			brcms_ps_finish_empty(wl, p);
		}
		p->ps.pulling = false;
		if (error != -EPROTO)
			brcms_pull_release(wl, &token);
	}
}

static int brcms_ps_publish(struct brcms_info *wl, struct brcms_exp_peer *p)
{
	struct brcms_cont_member *m;
	struct ieee80211_hdr *hdr;
	struct brcms_cont_ref *ref = &p->ps.ref;
	int error;
	if (p->ps.phase != 2 || !brcms_ps_ref_live(wl->wlc, ref))
		return 0;
	m = brcms_cont_cpu_member(wl->wlc, ref);
	if (!m)
		return -EPROTO;
	if (!dma_tx_grant_ready(wl->wlc->hw))
		return 0;
	error = brcms_c_cont_prepare_single(wl->wlc, ref);
	if (error == -EAGAIN)
		return 0;
	if (error == -ETIME || error == -ERANGE || error == -EPERM) {
		IEEE80211_SKB_CB(m->skb)->flags &= ~IEEE80211_TX_STATUS_EOSP;
		error = brcms_cont_fail_cpu(wl->wlc, ref, m->skb);
		if (!error)
			brcms_ps_finish_empty(wl, p);
		return error == -EAGAIN ? 0 : error;
	}
	if (error)
		return error;
	brcms_ps_bits(m->skb, true, p->ps.more || brcms_ps_private_count(p) > 1 ||
		      brcms_ps_native_more(wl, p));
	hdr = (void *)(m->skb->data + D11_TXH_LEN + D11_PHY_HDR_LEN);
	/* Only MoreData changes the bank's FC validation image. */
	m->frame_control = (m->frame_control & ~IEEE80211_FCTL_MOREDATA) |
		(le16_to_cpu(hdr->frame_control) & IEEE80211_FCTL_MOREDATA);
	error = dma_cont_try_submit(wl->wlc->hw->di[TX_AC_BE_FIFO], m->skb, ref);
	if (error == -EAGAIN || error == -ENOSPC)
		return 0;
	if (error)
		return error;
	p->ps.physical_serial = wl->wlc->hw->txs.runtime->grant.serial;
	p->ps.phase = 3;
	brcms_mechanism_inc(&wl->wlc->hw->txs.runtime->mechanism.ps_published);
	if (wl->wlc->hw->txs.runtime->mechanism.ps.stage == 1 &&
	    brcms_mechanism_ps_matches(&wl->wlc->hw->txs.runtime->mechanism.ps, p)) {
		wl->wlc->hw->txs.runtime->mechanism.ps.physical_serial = p->ps.physical_serial;
		wl->wlc->hw->txs.runtime->mechanism.ps.stage = 2;
	}
	return 1;
}

static bool brcms_core_ready(struct brcms_info *wl)
{
	struct brcms_tx_runtime *r;
	if (!wl->core_initialized || !wl->wlc ||
	    !brcms_txs_continuous_profile(wl->wlc->hw))
		return false;
	r = wl->wlc->hw->txs.runtime;
	return r && !r->native_queue_unknown && !wl->wlc->hw->txs.in_batch &&
		(r->reports.queued || r->rx.queued || dma_native_ps_pending(wl->wlc->hw) || brcms_ps_ready(wl));
}

void brcms_core_schedule(struct brcms_c_info *wlc)
{
	struct brcms_info *wl = wlc->wl;
	lockdep_assert_held(&wl->lock);
	if (!wl->core_closed && !wl->core_running && brcms_core_ready(wl))
		brcms_wake_request(wl, WAKE_CORE);
	wake_up(&wl->tx_flush_wq);
}

static void brcms_core_block_locked(struct brcms_info *wl)
{
	lockdep_assert_held(&wl->lock);
	wl->wake_mask &= ~WAKE_CORE;
	if (wl->wake_first == WAKE_CORE)
		wl->wake_first = wl->wake_mask;
	wl->core_closed = true;
	wl->core_rx_closed = true;
}

static void brcms_core_open_locked(struct brcms_info *wl)
{
	lockdep_assert_held(&wl->lock);
	if (!wl->core_initialized || !wl->wlc ||
	    !brcms_txs_continuous_profile(wl->wlc->hw) || !wl->wlc->hw->txs.runtime ||
	    !wl->pub->up || wl->tearing_down || wl->stream_stopping)
		return;
	if (!wl->core_closed)
		return; /* Repeated producer-open is not a new core epoch. */
	if (wl->core_running || brcms_core_pending(wl->wlc->hw) ||
	    wl->wlc->hw->txs.runtime->native_queue_unknown || brcms_txs_halted(wl->wlc->hw)) {
		brcms_txs_hold(wl->wlc->hw, -EPROTO, "core open with unresolved events");
		return;
	}
	wl->core_closed = false;
	wl->core_rx_closed = false;
}

static void brcms_core_relay(struct work_struct *work)
{
	struct brcms_info *wl = container_of(work, struct brcms_info, core_relay);
	wiphy_lock(wl->wiphy);
	spin_lock_bh(&wl->lock);
	if (wl->wake_mask & WAKE_PULL && wl->wake_first == WAKE_PULL && brcms_pull_open(wl))
		wiphy_work_queue(wl->wiphy, &wl->pull_work);
	if (!wl->core_closed && brcms_core_ready(wl))
		wiphy_work_queue(wl->wiphy, &wl->core_work);
	if (wl->wake_mask & WAKE_PULL && wl->wake_first != WAKE_PULL && brcms_pull_open(wl))
		wiphy_work_queue(wl->wiphy, &wl->pull_work);
	wl->wake_mask = 0;
	spin_unlock_bh(&wl->lock);
	wiphy_unlock(wl->wiphy);
}

/* Process context with wiphy held. Also used by .flush, which cannot wait
 * behind its own wiphy work. No unrelated mac80211 work is executed. */
static unsigned int brcms_core_drain(struct brcms_info *wl, unsigned int budget, bool closing)
{
	unsigned int consumed = 0;
	struct brcms_core_delivery d = {0};
	int event;
	lockdep_assert_wiphy(wl->wiphy);
	local_bh_disable();
	rcu_read_lock();
	spin_lock_bh(&wl->lock);
	if (!wl->core_initialized || !wl->wlc || wl->core_running ||
	    !brcms_txs_continuous_profile(wl->wlc->hw) || !wl->wlc->hw->txs.runtime ||
	    (wl->core_closed && !closing))
		goto out;
	wl->core_running = true;
	if (!closing) {
		wl->producers |= PROD_CORE;
		brcms_ps_service(wl);
	}
	budget = min_t(unsigned int, budget, BRCMS_CORE_BUDGET);
	event = brcms_core_step(wl->wlc, &d, BRCMS_CORE_NONE, closing, budget != 0);
	while (event > BRCMS_CORE_NONE) {
		struct ieee80211_sta *sta = NULL;

		if (event == BRCMS_CORE_TX) {
			sta = brcms_core_report_sta(wl->wlc, &d.tx.ref);
			d.sta_live = !!sta;
			d.flags = IEEE80211_SKB_CB(d.tx.skb)->flags;
		} else {
			d.receive = !wl->core_rx_closed && !wl->tearing_down && wl->pub->up &&
				wl->wlc->vif && d.rx.vif_generation == wl->cont_vif_generation &&
				(d.rx.cc_slot == 0x80 ?
				 !d.rx.cc_epoch && !(IEEE80211_SKB_RXCB(d.rx.skb)->flag & RX_FLAG_DECRYPTED) :
				 ((IEEE80211_SKB_RXCB(d.rx.skb)->flag & RX_FLAG_DECRYPTED) &&
				  d.rx.cc_epoch == wl->wlc->cc.used && (wl->wlc->cc.sw || wl->wlc->cc.rx_on) &&
				  brcms_cc_live(wl->wlc, d.rx.cc_slot)));
			if (!d.receive)
				wl->wlc->hw->txs.runtime->rx.dropped++;
		}
		spin_unlock_bh(&wl->lock);
		if (event == BRCMS_CORE_TX) {
			struct ieee80211_tx_status status = {.sta = sta,
				.info = IEEE80211_SKB_CB(d.tx.skb), .skb = d.tx.skb};
			/* Explicit NULL for stale assoc/BA: no address-based STA lookup.
			 * The core skips filtered requeue without a STA; ACK is unchanged. */
			ieee80211_tx_status_ext(wl->pub->ieee_hw, &status);
		} else if (d.receive) {
			ieee80211_rx_napi(wl->pub->ieee_hw, NULL, d.rx.skb, NULL);
		} else {
			brcmu_pkt_buf_free_skb(d.rx.skb);
		}
		spin_lock_bh(&wl->lock);
		consumed++;
		event = brcms_core_step(wl->wlc, &d, event, closing, consumed < budget);
	}
	if (d.tx_released)
		brcms_core_report_flush_released(wl->wlc);
	wl->core_running = false;
	if (!wl->core_closed && brcms_core_ready(wl))
		brcms_core_schedule(wl->wlc); /* relay waits for this wiphy turn */
	if (!closing)
		brcms_wake_end(wl, PROD_CORE);
out:
	spin_unlock_bh(&wl->lock);
	rcu_read_unlock();
	local_bh_enable();
	if (consumed)
		wake_up(&wl->tx_flush_wq);
	return consumed;
}

static void brcms_core_work(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct brcms_info *wl = container_of(work, struct brcms_info, core_work);
	lockdep_assert_wiphy(wiphy);
	brcms_core_drain(wl, BRCMS_CORE_BUDGET, false);
}

/* Close producers and consume deliverable callbacks. RESERVED credits still
 * belong to exact DMA owners until real stop/reclaim; they are not an error
 * at remove_interface, which mac80211 calls before the final .stop callback. */
static void brcms_core_quiesce(struct brcms_info *wl)
{
	lockdep_assert_wiphy(wl->wiphy);
	spin_lock_bh(&wl->lock);
	brcms_core_block_locked(wl);
	spin_unlock_bh(&wl->lock);
	if (!wl->core_initialized)
		return;
	wiphy_work_cancel(wl->wiphy, &wl->core_work);
	brcms_core_drain(wl, BRCMS_CORE_BUDGET, true);
}

/* Final assertion only after stopped owners and report credits were reclaimed.
 * A real ledger contradiction still retains ownership and enters HOLD. */
static bool brcms_core_close(struct brcms_info *wl)
{
	bool empty = true;
	brcms_core_quiesce(wl);
	spin_lock_bh(&wl->lock);
	if (wl->wlc && brcms_txs_continuous_profile(wl->wlc->hw)) {
		empty = !wl->core_running && !brcms_core_pending(wl->wlc->hw) &&
			(!wl->wlc->hw->txs.runtime || !wl->wlc->hw->txs.runtime->native_queue_unknown);
		if (!empty) {
			if (wl->wlc->hw->txs.runtime)
				wl->wlc->hw->txs.runtime->native_queue_unknown = true;
			brcms_txs_hold(wl->wlc->hw, -EPROTO, "core close retains pending ownership");
		}
	}
	spin_unlock_bh(&wl->lock);
	return empty;
}

static bool brcms_pull_open(const struct brcms_info *wl)
{
	return wl->pull_initialized && !wl->pull_closed && wl->wlc &&
		brcms_txs_continuous_profile(wl->wlc->hw) &&
		brcms_txs_publish_allowed(wl->wlc->hw) && wl->pub->up &&
		!wl->stream_stopping && !wl->stream_fault && !wl->tearing_down && !wl->mute_tx &&
		wl->wlc->vif && wl->wlc->vif->type == NL80211_IFTYPE_AP;
}

void brcms_pull_schedule(struct brcms_c_info *wlc)
{
	struct brcms_info *wl = wlc->wl;
	lockdep_assert_held(&wl->lock);
	if (!brcms_pull_open(wl))
		return;
	if (wl->pull_running)
		wl->pull_resched = true;
	else
		brcms_wake_request(wl, WAKE_PULL);
}

static void brcms_pull_block_locked(struct brcms_info *wl)
{
	lockdep_assert_held(&wl->lock);
	wl->wake_mask &= ~WAKE_PULL;
	if (wl->wake_first == WAKE_PULL)
		wl->wake_first = wl->wake_mask;
	wl->pull_closed = true;
	wl->pull_resched = false;
	wl->pull_stream_enqueued = false;
}

static void brcms_pull_open_locked(struct brcms_info *wl)
{
	lockdep_assert_held(&wl->lock);
	brcms_core_open_locked(wl);
	if (!wl->pull_initialized || !wl->wlc ||
	    !brcms_txs_continuous_profile(wl->wlc->hw) ||
	    !brcms_txs_publish_allowed(wl->wlc->hw) ||
	    !wl->pub->up || wl->stream_stopping || wl->stream_fault || wl->tearing_down)
		return;
	if (wl->core_closed)
		return;
	wl->pull_closed = false;
	brcms_pull_schedule(wl->wlc);
}

/* Core callers hold wiphy. Do not join a relay which may wait for this lock.
 * Final free joins it outside wiphy after the gate has permanently closed. */
static void brcms_pull_close(struct brcms_info *wl)
{
	lockdep_assert_wiphy(wl->wiphy);
	spin_lock_bh(&wl->lock);
	brcms_pull_block_locked(wl);
	spin_unlock_bh(&wl->lock);
	if (wl->pull_initialized)
		wiphy_work_cancel(wl->wiphy, &wl->pull_work);
}

static void brcms_pull_relay(struct work_struct *work)
{
	struct brcms_info *wl = container_of(work, struct brcms_info, pull_relay);
	wiphy_lock(wl->wiphy);
	spin_lock_bh(&wl->lock);
	if (brcms_pull_open(wl))
		wiphy_work_queue(wl->wiphy, &wl->pull_work);
	spin_unlock_bh(&wl->lock);
	wiphy_unlock(wl->wiphy);
}

static int brcms_pull_prepare_txq(struct brcms_info *wl,
				  struct ieee80211_txq *txq,
				  struct brcms_pull_token *token)
{
	struct brcms_exp_peer *p;
	u16 slot = 0xffff;
	bool raw;
	int error;
	spin_lock_bh(&wl->lock);
	if (!brcms_pull_open(wl)) {
		error = -ESHUTDOWN;
		goto out;
	}
	if (txq->vif != wl->wlc->vif || txq->ac >= IEEE80211_NUM_ACS ||
	    txq->tid > IEEE80211_NUM_TIDS) {
		error = -EAGAIN;
		goto out;
	}
	p = brcms_stream_peer(txq->sta);
	if (txq->sta) {
		if (!p || !wl->stream_peers || p->tx.slot >= BRCMS_STREAM_PEERS ||
		    p != &wl->stream_peers[p->tx.slot] || p->tx.sta != txq->sta) {
			error = -EAGAIN;
			goto out;
		}
		slot = p->tx.slot;
	}
	raw = p && p->authorized && txq->ac == IEEE80211_AC_BE && txq->tid == p->tx.tid &&
		p->tx.started && p->tx.operational;
	error = brcms_pull_reserve(wl, slot, txq->tid, raw, token);
out:
	spin_unlock_bh(&wl->lock);
	return error;
}

static bool brcms_pull_round(struct brcms_info *wl, u8 first_ac)
{
	struct ieee80211_hw *hw = wl->pub->ieee_hw;
	unsigned int budget = BRCMS_PULL_BUDGET, nonbe = BRCMS_PULL_NONBE_BUDGET;
	unsigned int visits = 0, ac_count;
	bool again = false, closed = false;
	(void)first_ac;
	/* Strict QoS order (VO -> VI -> BE -> BK) prevents BE bulk traffic
	 * from consuming the pull budget before VO/VI latency frames, while
	 * nonbe headroom prevents VO/VI bursts from starving BE. */
	for (ac_count = 0; ac_count < IEEE80211_NUM_ACS && budget && !closed; ac_count++) {
		u8 ac = ac_count;
		struct ieee80211_txq *txq;
		if (ac != IEEE80211_AC_BE && !nonbe)
			continue;
		ieee80211_txq_schedule_start(hw, ac);
		while (budget && (ac == IEEE80211_AC_BE || nonbe) && visits < BRCMS_PULL_VISITS &&
		       (txq = ieee80211_next_txq(hw, ac))) {
			struct ieee80211_tx_control control = {.sta = txq->sta};
			unsigned int quantum = ac == IEEE80211_AC_BE ? BRCMS_EXP_TX16_BATCH : 4;
			visits++;
			while (budget && quantum && (ac == IEEE80211_AC_BE || nonbe)) {
				struct brcms_pull_token token = {0};
				struct sk_buff *skb;
				bool taken;
				int error = brcms_pull_prepare_txq(wl, txq, &token);
				if (error) {
					closed = error != -EAGAIN;
					break;
				}
				skb = ieee80211_tx_dequeue(hw, txq);
				taken = skb != NULL;
				spin_lock_bh(&wl->lock);
				if (skb) {
					error = brcms_pull_commit(wl, &token);
					if (!error && !token.raw &&
					    (IEEE80211_SKB_CB(skb)->flags & IEEE80211_TX_CTL_AMPDU))
						/* No raw capacity was reserved for this class. The
						 * core-owned frame is now a known CPU discard. */
						ieee80211_free_txskb(hw, skb);
					else if (!error)
						brcms_ops_tx_locked(hw, &control, skb);
					else if (error == -EPROTO || wl->wlc->hw->txs.runtime->native_queue_unknown)
						brcms_exp_quarantine(wl->wlc, skb, "core dequeue retained after token conflict");
					else
						ieee80211_free_txskb(hw, skb);
					budget--; quantum--;
					if (ac != IEEE80211_AC_BE)
						nonbe--;
				}
				/* A forged/missing runtime token is retained, never silently
				 * replaced by a new transaction after the core returned. */
				if (error != -EPROTO && brcms_pull_release(wl, &token))
					error = -EPROTO;
				closed = !brcms_pull_open(wl);
				spin_unlock_bh(&wl->lock);
				if (!taken || closed || error)
					break;
			}
			again |= !quantum;
			ieee80211_return_txq(hw, txq, false);
			if (closed)
				break;
		}
		ieee80211_txq_schedule_end(hw, ac);
	}
	return again || !budget || !nonbe;
}

/* At the end of a real PULL callback we already own wiphy. Forward a
 * lone deferred CORE notification to its usual queue. Same-class repeats
 * and all CORE exits still go through the relay to yield the mutex. */
static void brcms_pull_forward_core(struct brcms_info *wl)
{
	lockdep_assert_wiphy(wl->wiphy);
	lockdep_assert_held(&wl->lock);
	if (wl->producers != PROD_PULL || !wl->wake_deferred ||
	    wl->wake_mask != WAKE_CORE || !wl->wlc->cc.adaptive ||
	    wl->wlc->cc.scalar || wl->core_closed || !brcms_core_ready(wl))
		return;

	wiphy_work_queue(wl->wiphy, &wl->core_work);
	wl->wake_mask = wl->wake_first = 0;
	wl->wlc->cc.forwarded++;
}

static void brcms_pull_work(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct brcms_info *wl = container_of(work, struct brcms_info, pull_work);
	bool again;
	u8 first_ac;
	lockdep_assert_wiphy(wiphy);
	local_bh_disable();
	rcu_read_lock();
	spin_lock_bh(&wl->lock);
	if (!brcms_pull_open(wl))
		goto out;
	if (wl->pull_running || wl->pull_next_ac >= IEEE80211_NUM_ACS) {
		brcms_pull_fault(wl, "core producer reentry/cursor conflict");
		goto out;
	}
	wl->pull_running = true;
	wl->producers |= PROD_PULL;
	wl->pull_resched = false;
	first_ac = wl->pull_next_ac;
	wl->pull_next_ac = (first_ac + 1) % IEEE80211_NUM_ACS;
	spin_unlock_bh(&wl->lock);
	again = brcms_pull_round(wl, first_ac);
	spin_lock_bh(&wl->lock);
	again |= wl->pull_resched;
	wl->pull_running = wl->pull_resched = false;
	if (wl->pull_stream_enqueued) {
		wl->pull_stream_enqueued = false;
		brcms_stream_queue(wl);
	}
	if (again)
		brcms_pull_schedule(wl->wlc); /* relay waits for this wiphy round to return */
	brcms_pull_forward_core(wl);
	brcms_wake_end(wl, PROD_PULL);
out:
	spin_unlock_bh(&wl->lock);
	rcu_read_unlock();
	local_bh_enable();
}

static void brcms_ops_wake_tx_queue(struct ieee80211_hw *hw,
				   struct ieee80211_txq *txq)
{
	struct brcms_info *wl = hw->priv;
	if (!brcms_txs_continuous_profile(wl->wlc->hw)) {
		ieee80211_handle_wake_tx_queue(hw, txq);
		return;
	}
	spin_lock_bh(&wl->lock);
	brcms_pull_schedule(wl->wlc);
	brcms_native_schedule(wl->wlc);
	spin_unlock_bh(&wl->lock);
}

static int brcms_ops_start(struct ieee80211_hw *hw)
{
	struct brcms_info *wl = hw->priv;
	bool blocked;
	int err;
	bool committed;

	/* In particular, precede rfkill's temporary core enable and the
	 * stream_stopping reset. Only a successful abort may reopen retry. */
	err = READ_ONCE(wl->wlc->hw->start_abort_error);
	if (err)
		return err;
	if (brcms_txs_halted(wl->wlc->hw))
		return -EIO;

	if (!wl->ucode.bcm43xx_bomminor) {
		err = brcms_request_fw(wl, wl->wlc->hw->d11core);
		if (err)
			return -ENOENT;
	}

	if (wl->experimental_tx4_enabled) {
		unsigned int i;
		for (i = 0; wl->stream_peers && i < BRCMS_STREAM_PEERS; i++)
			if (wl->stream_peers[i].used && wl->stream_stopping)
				return -EBUSY;
		wl->stream_stopping = false;
	}
	/* No HT40 cold start/resume in this one-shot experiment. */
	if (hw->conf.chandef.width == NL80211_CHAN_WIDTH_40)
		return -EOPNOTSUPP;
	wl->experimental_ht40_active = false;

	spin_lock_bh(&wl->lock);
	blocked = brcms_rfkill_set_hw_state(wl);
	spin_unlock_bh(&wl->lock);
	if (!blocked)
		wiphy_rfkill_stop_polling(wl->pub->ieee_hw->wiphy);

	spin_lock_bh(&wl->lock);
	/* avoid acknowledging frames before a non-monitor device is added */
	wl->mute_tx = true;

	if (!wl->pub->up)
		if (!blocked)
			err = brcms_up(wl);
		else
			err = -ERFKILL;
	else
		err = -ENODEV;
	committed = !err && wl->pub->up && wl->wlc->hw->up;
    if (committed && brcms_txs_native_profile(wl->wlc->hw)) {
        err = brcms_txs_continuous_start(wl->wlc->hw);
        if (err) {
            brcms_txs_raw_close(wl->wlc->hw, BRCMS_RAW_PROTOCOL, err, false);
            committed = false;
        }
    }
	if (committed) {
		brcms_pull_open_locked(wl);
		/* Keep an already-expired/closed startup stopped, then serialize
		 * the ordinary wake with both software and physical pressure. */
		if (brcms_txs_publish_allowed(wl->wlc->hw))
			ieee80211_wake_queues(hw);
		else
			ieee80211_stop_queues(hw);
		brcms_c_native_queue_flow(wl->wlc);
		if (wl->experimental_tx4_enabled)
			brcms_c_stream_be_flow(wl->wlc);
	}
	spin_unlock_bh(&wl->lock);

	if (err != 0)
		brcms_err(wl->wlc->hw->d11core, "%s: brcms_up() returned %d\n",
			  __func__, err);

	if (committed)
		bcma_core_pci_power_save(wl->wlc->hw->d11core->bus, true);
	return err;
}

static void brcms_ops_stop(struct ieee80211_hw *hw, bool suspend)
{
	struct brcms_info *wl = hw->priv;
	int status;

	/* mac80211 holds wiphy; no cancel_work_sync that waits for this mutex. */
	brcms_pull_close(wl);
	spin_lock_bh(&wl->lock);
	wl->core_rx_closed = true;
	spin_unlock_bh(&wl->lock);
	wiphy_delayed_work_cancel(wl->wiphy, &wl->ba_work);
	wiphy_work_cancel(wl->wiphy, &wl->cont_notify);
	spin_lock_bh(&wl->lock);
	if (wl->wlc)
		brcms_cont_abort_all(wl->wlc);
	spin_unlock_bh(&wl->lock);
	ieee80211_stop_queues(hw);
	if (wl->wlc && brcms_txs_native_profile(wl->wlc->hw)) {
		brcms_txs_raw_stop_sync(wl);
		brcms_continuous_stop_owners(wl);
		brcms_core_close(wl);
		spin_lock_bh(&wl->lock);
		dma_tx_grant_stop_retire(wl->wlc->hw);
		brcms_stream_reap_quiesced(wl->wlc);
		spin_unlock_bh(&wl->lock);
		return;
	}
	if (wl->wlc && (READ_ONCE(wl->wlc->hw->start_abort_error) ||
	    READ_ONCE(wl->wlc->hw->start_cold) || brcms_txs_access_lost(wl->wlc->hw)))
		return; /* failed-start join already closed callbacks; no unsafe MMIO */
	if (wl->experimental_tx4_enabled) {
		unsigned int i;
		spin_lock_bh(&wl->lock);
		wl->stream_stopping = true;
	brcms_pipeline_unblock_all(wl);
		brcms_rxba_multi_clear_all(wl);
		for (i = 0; wl->stream_peers && i < BRCMS_STREAM_PEERS; i++)
			if (wl->stream_peers[i].used)
				brcms_stream_quiesce(wl, &wl->stream_peers[i], false);
		spin_unlock_bh(&wl->lock);
		cancel_delayed_work_sync(&wl->stream_watchdog);
		cancel_work_sync(&wl->stream_drain);
	}

	if (wl->wlc == NULL)
		return;

	spin_lock_bh(&wl->lock);
	status = brcms_c_chipmatch(wl->wlc->hw->d11core);
	spin_unlock_bh(&wl->lock);
	if (!status) {
		brcms_err(wl->wlc->hw->d11core,
			  "wl: brcms_ops_stop: chipmatch failed\n");
		return;
	}

	bcma_core_pci_power_save(wl->wlc->hw->d11core->bus, false);

	/* put driver in down state */
	spin_lock_bh(&wl->lock);
	brcms_down(wl);
	/* Invalidate without calling mac80211 from inside the driver lock. */
	if (wl->rxba_sta)
		brcms_rxba_invalidate(wl, wl->rxba_sta);
	wl->experimental_ht40_active = false;
	/* brcms_c_flushqueues() reclaims DMA_RANGE_ALL without invoking
	 * AMPDU TXstatus/orphan_terminal. Reconcile only after the device
	 * is down and all descriptor owners have actually been reclaimed.
	 */
	if (wl->experimental_tx4_enabled && wl->stream_peers) {
		unsigned int i;
		if (!brcms_c_stream_tx_dma_empty(wl->wlc)) {
			brcms_exp_tx4_poison(wl->wlc,
					"stop left DMA descriptors owned");
		} else {
            /* OFFLINE ONLY: software ring empty is not a hardware stop proof.
             * Retain unknown CPU skbs; no quarantine reap is authorized here. */
            if (wl->stream_fault)
                goto stream_stop_done;
			for (i = 0; i < BRCMS_STREAM_PEERS; i++) {
				struct brcms_exp_peer *p = &wl->stream_peers[i];
				if (!p->used || !p->tx.quiescing)
					continue;
				/* Reclaim happened at driver-down, not as ACK. */
				p->tx.orphan_dma_terminal += p->tx.orphan_dma_pending;
				p->tx.orphan_dma_pending = 0;
				brcms_stream_finish_quiesce(wl, p);
			}
			wl->stream_build_peer = NULL;
			wl->stream_stopping = false;
		}
	}
stream_stop_done:
	spin_unlock_bh(&wl->lock);
}

static int
brcms_ops_add_interface(struct ieee80211_hw *hw, struct ieee80211_vif *vif)
{
	struct brcms_info *wl = hw->priv;

	/* Just STA, AP and ADHOC for now */
	if (vif->type != NL80211_IFTYPE_STATION &&
	    vif->type != NL80211_IFTYPE_AP &&
	    vif->type != NL80211_IFTYPE_ADHOC) {
		brcms_err(wl->wlc->hw->d11core,
			  "%s: Attempt to add type %d, only STA, AP and AdHoc for now\n",
			  __func__, vif->type);
		return -EOPNOTSUPP;
	}

	spin_lock_bh(&wl->lock);
	if (brcms_core_pending(wl->wlc->hw)) {
		spin_unlock_bh(&wl->lock);
		return -EBUSY;
	}
	if (wl->cont_vif_generation == U32_MAX) {
		spin_unlock_bh(&wl->lock);
		return -EOVERFLOW;
	}
	wl->cont_vif_generation++;
	wl->wlc->vif = vif;
	wl->mute_tx = false;
	brcms_c_mute(wl->wlc, false);
	if (vif->type == NL80211_IFTYPE_STATION)
		brcms_c_start_station(wl->wlc, vif->addr);
	else if (vif->type == NL80211_IFTYPE_AP)
		brcms_c_start_ap(wl->wlc, vif->addr, vif->bss_conf.bssid,
				 vif->cfg.ssid, vif->cfg.ssid_len);
	else if (vif->type == NL80211_IFTYPE_ADHOC)
		brcms_c_start_adhoc(wl->wlc, vif->addr);
	brcms_pull_open_locked(wl);
	spin_unlock_bh(&wl->lock);

	return 0;
}

static void
brcms_ops_remove_interface(struct ieee80211_hw *hw, struct ieee80211_vif *vif)
{
	struct brcms_info *wl = hw->priv;
	unsigned int i;

	brcms_pull_close(wl);
	spin_lock_bh(&wl->lock);
	brcms_core_block_locked(wl);
	spin_unlock_bh(&wl->lock);
	wiphy_delayed_work_cancel(wl->wiphy, &wl->ba_work);
	wiphy_work_cancel(wl->wiphy, &wl->cont_notify);
	spin_lock_bh(&wl->lock);
	if (brcms_txs_capture_active(wl->wlc->hw))
		brcms_txs_raw_close(wl->wlc->hw, BRCMS_RAW_USER_STOP, 0, false);
	for (i = 0; wl->stream_peers && i < BRCMS_STREAM_PEERS; i++) {
		struct brcms_exp_peer *p = &wl->stream_peers[i];
		if (!p->used)
			continue;
		brcms_stream_quiesce(wl, p, false);
	}
	brcms_rxba_multi_clear_all(wl);
	spin_unlock_bh(&wl->lock);
	brcms_core_quiesce(wl);
	spin_lock_bh(&wl->lock);
	wl->wlc->vif = NULL;
	spin_unlock_bh(&wl->lock);
}

static int brcms_ops_config(struct ieee80211_hw *hw, u32 changed)
{
	struct ieee80211_conf *conf = &hw->conf;
	struct brcms_info *wl = hw->priv;
	struct bcma_device *core = wl->wlc->hw->d11core;
	int err = 0;
	int new_int;

	spin_lock_bh(&wl->lock);
	if (wl->wlc->hw->start_abort_error || brcms_txs_access_lost(wl->wlc->hw)) {
		err = wl->wlc->hw->start_abort_error ? wl->wlc->hw->start_abort_error : -EIO;
		goto config_out;
	}
	if (changed & IEEE80211_CONF_CHANGE_LISTEN_INTERVAL) {
		brcms_c_set_beacon_listen_interval(wl->wlc,
						   conf->listen_interval);
	}
	if (changed & IEEE80211_CONF_CHANGE_MONITOR)
		brcms_dbg_info(core, "%s: change monitor mode: %s\n",
			       __func__, conf->flags & IEEE80211_CONF_MONITOR ?
			       "true" : "false");
	if (changed & IEEE80211_CONF_CHANGE_PS)
		brcms_dbg_info(core, "%s: ignore PS flag change (%s) in AP/no-PS mode\n",
			       __func__, conf->flags & IEEE80211_CONF_PS ?
			       "true" : "false");

	if (changed & IEEE80211_CONF_CHANGE_POWER) {
		err = brcms_c_set_tx_power(wl->wlc, conf->power_level);
		if (err < 0) {
			brcms_err(core, "%s: Error setting power_level\n",
				  __func__);
			goto config_out;
		}
		new_int = brcms_c_get_tx_power(wl->wlc);
		if (new_int != conf->power_level)
			brcms_err(core,
				  "%s: Power level req != actual, %d %d\n",
				  __func__, conf->power_level,
				  new_int);
	}
	if (changed & IEEE80211_CONF_CHANGE_CHANNEL) {
		if (conf->chandef.width == NL80211_CHAN_WIDTH_20 ||
		    conf->chandef.width == NL80211_CHAN_WIDTH_20_NOHT) {
			err = brcms_c_set_channel(wl->wlc,
						  conf->chandef.chan->hw_value);
			if (!err)
				wl->experimental_ht40_active = false;
		} else if (conf->chandef.width == NL80211_CHAN_WIDTH_40 &&
			   brcms_ht40_target(wl)) {
			u16 chspec;
			unsigned int stations = 0;

			ieee80211_iterate_stations_atomic(hw, brcms_ht40_count_sta,
							   &stations);
			if (stations)
				err = -EBUSY;
			else
				err = brcms_ht40_chandef(hw, &conf->chandef,
							&chspec);
			if (!err)
				err = brcms_c_set_chanspec_config(wl->wlc,
								chspec);
			if (!err)
				wl->experimental_ht40_active = true;
			else
				goto config_out;
		} else {
			err = -ENOTSUPP;
		}
	}
	if (changed & IEEE80211_CONF_CHANGE_RETRY_LIMITS)
		err = brcms_c_set_rate_limit(wl->wlc,
					     conf->short_frame_max_tx_count,
					     conf->long_frame_max_tx_count);

 config_out:
	spin_unlock_bh(&wl->lock);
	return err;
}

static void
brcms_ops_bss_info_changed(struct ieee80211_hw *hw,
			struct ieee80211_vif *vif,
			struct ieee80211_bss_conf *info, u64 changed)
{
	struct brcms_info *wl = hw->priv;
	struct bcma_device *core = wl->wlc->hw->d11core;

	if (changed & BSS_CHANGED_ASSOC) {
		/* association status changed (associated/disassociated)
		 * also implies a change in the AID.
		 */
		brcms_err(core, "%s: %s: %sassociated\n", KBUILD_MODNAME,
			  __func__, vif->cfg.assoc ? "" : "dis");
		spin_lock_bh(&wl->lock);
		brcms_c_associate_upd(wl->wlc, vif->cfg.assoc);
		spin_unlock_bh(&wl->lock);
	}
	if (changed & BSS_CHANGED_ERP_SLOT) {
		s8 val;

		/* slot timing changed */
		if (info->use_short_slot)
			val = 1;
		else
			val = 0;
		spin_lock_bh(&wl->lock);
		brcms_c_set_shortslot_override(wl->wlc, val);
		spin_unlock_bh(&wl->lock);
	}

	if (changed & BSS_CHANGED_HT) {
		/* 802.11n parameters changed */
		u16 mode = info->ht_operation_mode;

		spin_lock_bh(&wl->lock);
		brcms_c_protection_upd(wl->wlc, BRCMS_PROT_N_CFG,
			mode & IEEE80211_HT_OP_MODE_PROTECTION);
		brcms_c_protection_upd(wl->wlc, BRCMS_PROT_N_NONGF,
			mode & IEEE80211_HT_OP_MODE_NON_GF_STA_PRSNT);
		brcms_c_protection_upd(wl->wlc, BRCMS_PROT_N_OBSS,
			mode & IEEE80211_HT_OP_MODE_NON_HT_STA_PRSNT);
		spin_unlock_bh(&wl->lock);
	}
	if (changed & BSS_CHANGED_BASIC_RATES) {
		struct ieee80211_supported_band *bi;
		u32 br_mask, i;
		u16 rate;
		struct brcm_rateset rs;
		int error;

		/* retrieve the current rates */
		spin_lock_bh(&wl->lock);
		brcms_c_get_current_rateset(wl->wlc, &rs);
		spin_unlock_bh(&wl->lock);

		br_mask = info->basic_rates;
		bi = hw->wiphy->bands[brcms_c_get_curband(wl->wlc)];
		for (i = 0; i < bi->n_bitrates; i++) {
			/* convert to internal rate value */
			rate = (bi->bitrates[i].bitrate << 1) / 10;

			/* set/clear basic rate flag */
			brcms_set_basic_rate(&rs, rate, br_mask & 1);
			br_mask >>= 1;
		}

		/* update the rate set */
		spin_lock_bh(&wl->lock);
		error = brcms_c_set_rateset(wl->wlc, &rs);
		spin_unlock_bh(&wl->lock);
		if (error)
			brcms_err(core, "changing basic rates failed: %d\n",
				  error);
	}
	if (changed & BSS_CHANGED_BEACON_INT) {
		/* Beacon interval changed */
		spin_lock_bh(&wl->lock);
		brcms_c_set_beacon_period(wl->wlc, info->beacon_int);
		spin_unlock_bh(&wl->lock);
	}
	if (changed & BSS_CHANGED_BSSID) {
		/* BSSID changed, for whatever reason (IBSS and managed mode) */
		spin_lock_bh(&wl->lock);
		brcms_c_set_addrmatch(wl->wlc, RCM_BSSID_OFFSET, info->bssid);
		spin_unlock_bh(&wl->lock);
	}
	if (changed & BSS_CHANGED_SSID) {
		/* BSSID changed, for whatever reason (IBSS and managed mode) */
		spin_lock_bh(&wl->lock);
		brcms_c_set_ssid(wl->wlc, vif->cfg.ssid, vif->cfg.ssid_len);
		spin_unlock_bh(&wl->lock);
	}
	if (changed & BSS_CHANGED_BEACON) {
		/* Beacon data changed, retrieve new beacon (beaconing modes) */
		struct sk_buff *beacon;
		u16 tim_offset = 0;

		spin_lock_bh(&wl->lock);
		beacon = ieee80211_beacon_get_tim(hw, vif, &tim_offset, NULL, 0);
		brcms_c_set_new_beacon(wl->wlc, beacon, tim_offset,
				       info->dtim_period);
		spin_unlock_bh(&wl->lock);
	}

	if (changed & BSS_CHANGED_AP_PROBE_RESP) {
		struct sk_buff *probe_resp;

		spin_lock_bh(&wl->lock);
		probe_resp = ieee80211_proberesp_get(hw, vif);
		brcms_c_set_new_probe_resp(wl->wlc, probe_resp);
		spin_unlock_bh(&wl->lock);
	}

	if (changed & BSS_CHANGED_BEACON_ENABLED) {
		/* Beaconing should be enabled/disabled (beaconing modes) */
		brcms_err(core, "%s: Beacon enabled: %s\n", __func__,
			  info->enable_beacon ? "true" : "false");
		if (info->enable_beacon &&
		    hw->wiphy->flags & WIPHY_FLAG_AP_PROBE_RESP_OFFLOAD) {
			brcms_c_enable_probe_resp(wl->wlc, true);
		} else {
			brcms_c_enable_probe_resp(wl->wlc, false);
		}
	}

	if (changed & BSS_CHANGED_CQM) {
		/* Connection quality monitor config changed */
		brcms_err(core, "%s: cqm change: threshold %d, hys %d "
			  " (implement)\n", __func__, info->cqm_rssi_thold,
			  info->cqm_rssi_hyst);
	}

	if (changed & BSS_CHANGED_IBSS) {
		/* IBSS join status changed */
		brcms_err(core, "%s: IBSS joined: %s (implement)\n",
			  __func__, vif->cfg.ibss_joined ? "true" : "false");
	}

	if (changed & BSS_CHANGED_ARP_FILTER) {
		/* Hardware ARP filter address list or state changed */
		brcms_err(core, "%s: arp filtering: %d addresses"
			  " (implement)\n", __func__, vif->cfg.arp_addr_cnt);
	}

	if (changed & BSS_CHANGED_QOS) {
		/*
		 * QoS for this association was enabled/disabled.
		 * Note that it is only ever disabled for station mode.
		 */
		brcms_err(core, "%s: qos enabled: %s (implement)\n",
			  __func__, info->qos ? "true" : "false");
	}
	return;
}

static void
brcms_ops_configure_filter(struct ieee80211_hw *hw,
			unsigned int changed_flags,
			unsigned int *total_flags, u64 multicast)
{
	struct brcms_info *wl = hw->priv;
	struct bcma_device *core = wl->wlc->hw->d11core;

	changed_flags &= MAC_FILTERS;
	*total_flags &= MAC_FILTERS;

	if (changed_flags & FIF_ALLMULTI)
		brcms_dbg_info(core, "FIF_ALLMULTI\n");
	if (changed_flags & FIF_FCSFAIL)
		brcms_dbg_info(core, "FIF_FCSFAIL\n");
	if (changed_flags & FIF_CONTROL)
		brcms_dbg_info(core, "FIF_CONTROL\n");
	if (changed_flags & FIF_OTHER_BSS)
		brcms_dbg_info(core, "FIF_OTHER_BSS\n");
	if (changed_flags & FIF_PSPOLL)
		brcms_dbg_info(core, "FIF_PSPOLL\n");
	if (changed_flags & FIF_BCN_PRBRESP_PROMISC)
		brcms_dbg_info(core, "FIF_BCN_PRBRESP_PROMISC\n");

	spin_lock_bh(&wl->lock);
	brcms_c_mac_promisc(wl->wlc, *total_flags);
	spin_unlock_bh(&wl->lock);
	return;
}

static void brcms_ops_sw_scan_start(struct ieee80211_hw *hw,
				    struct ieee80211_vif *vif,
				    const u8 *mac_addr)
{
	struct brcms_info *wl = hw->priv;
	spin_lock_bh(&wl->lock);
	brcms_c_scan_start(wl->wlc);
	spin_unlock_bh(&wl->lock);
	return;
}

static void brcms_ops_sw_scan_complete(struct ieee80211_hw *hw,
				       struct ieee80211_vif *vif)
{
	struct brcms_info *wl = hw->priv;
	spin_lock_bh(&wl->lock);
	brcms_c_scan_stop(wl->wlc);
	spin_unlock_bh(&wl->lock);
	return;
}

static int
brcms_ops_conf_tx(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
		  unsigned int link_id, u16 queue,
		  const struct ieee80211_tx_queue_params *params)
{
	struct brcms_info *wl = hw->priv;

	spin_lock_bh(&wl->lock);
	brcms_c_wme_setparams(wl->wlc, queue, params, true);
	spin_unlock_bh(&wl->lock);

	return 0;
}

static int
brcms_ops_sta_add(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
                  struct ieee80211_sta *sta)
{
	struct brcms_info *wl = hw->priv;
	struct brcms_sta_priv *sp = (void *)sta->drv_priv;
	unsigned int i;
	int error = -EBUSY;
	brcms_c_init_scb(&sp->unicast_scb);
	sp->peer = NULL;
	spin_lock_bh(&wl->lock);
	if (!wl->experimental_tx4_enabled) {
		brcms_c_init_scb(&wl->wlc->pri_scb);
		wl->pub->global_ampdu = &wl->wlc->pri_scb.scb_ampdu;
		wl->pub->global_ampdu->max_pdu = 16;
		spin_unlock_bh(&wl->lock);
		return 0;
	}
	if (vif->type != NL80211_IFTYPE_AP || wl->stream_fault || wl->stream_stopping)
		goto busy;
	for (i = 0; i < BRCMS_STREAM_PEERS; i++) {
		struct brcms_exp_peer *p = &wl->stream_peers[i];
		if (p->used)
			continue;
		/* Never alias an old association, including retained DMA owners.
		 * Counters survive pool reclamation for the device lifetime. */
		if (wl->stream_assoc_generation[i] == U32_MAX) {
			error = -EOVERFLOW;
			continue;
		}
		wl->stream_assoc_generation[i]++;
		memset(p, 0, sizeof(*p)); /* no work objects in pool slots */
		wl->stream_span = max_t(unsigned int, wl->stream_span, i + 1);
		p->used = true;
		brcms_c_init_scb(&p->scb);
		p->scb.scb_ampdu.max_pdu = BRCMS_EXP_TX16_BATCH;
		p->scb.scb_ampdu.release = BRCMS_EXP_TX16_BATCH;
		p->tx.sta = sta;
		p->tx.scb = &p->scb;
		p->tx.slot = i;
		p->tx.tid = wl->exp_tx4.tid;
		sp->peer = p;
		brcms_stream_diag_new_peer(wl, i);
		if (experimental_43224_rxba_multi) {
			rxba_multi_generation[i] = wl->stream_assoc_generation[i];
			rxba_multi_active[i] = rxba_multi_accepts[i] = 0;
			rxba_multi_stops[i] = rxba_multi_rejects[i] = 0;
			rxba_multi_qos[i] = rxba_multi_agg_nonzero[i] = 0;
		}
		spin_unlock_bh(&wl->lock);
		wiphy_info(wl->wiphy, "TXMULTI add slot=%u\n", i);
		return 0;
	}
busy:
	spin_unlock_bh(&wl->lock);
	return error;
}

static int brcms_ops_sta_remove(struct ieee80211_hw *hw,
                                struct ieee80211_vif *vif,
                                struct ieee80211_sta *sta)
{
	struct brcms_info *wl = hw->priv;
	struct brcms_sta_priv *sp = (void *)sta->drv_priv;
	spin_lock_bh(&wl->lock);
	brcms_rxba_invalidate(wl, sta);
	if (experimental_43224_rxba_multi && sp->peer &&
	    brcms_rxba_multi_peer_valid(wl, sp->peer, sta))
		brcms_rxba_multi_clear_peer(sp->peer);
	if (wl->experimental_tx4_enabled && sp->peer) {
		brcms_stream_quiesce(wl, sp->peer, true);
		sp->peer = NULL;
	} else {
		brcms_c_ampdu_flush(wl->wlc, sta, 0);
	}
	spin_unlock_bh(&wl->lock);
	return 0;
}

/* Preserve the exact legacy add/remove transitions from drv_sta_state.
 * Down transitions must succeed, including failed upward association. */
static int brcms_ops_sta_state(struct ieee80211_hw *hw,
                              struct ieee80211_vif *vif,
                              struct ieee80211_sta *sta,
                              enum ieee80211_sta_state old_state,
                              enum ieee80211_sta_state new_state)
{
 struct brcms_info *wl = hw->priv;
 struct brcms_exp_peer *p;
 if (old_state == IEEE80211_STA_AUTH && new_state == IEEE80211_STA_ASSOC)
  return brcms_ops_sta_add(hw, vif, sta);
 if (old_state == IEEE80211_STA_ASSOC && new_state == IEEE80211_STA_AUTH) {
  brcms_ops_sta_remove(hw, vif, sta);
  return 0;
 }
 if ((old_state == IEEE80211_STA_ASSOC && new_state == IEEE80211_STA_AUTHORIZED) ||
     (old_state == IEEE80211_STA_AUTHORIZED && new_state == IEEE80211_STA_ASSOC)) {
  spin_lock_bh(&wl->lock);
  p = brcms_stream_peer(sta);
  if (p && p->used && !p->detached && p->tx.sta == sta) {
   p->authorized = new_state == IEEE80211_STA_AUTHORIZED;
   if (!p->authorized)
    brcms_native_target_invalidate(wl, p);
   if (brcms_txs_continuous_profile(wl->wlc->hw)) {
    brcms_native_schedule(wl->wlc);
    brcms_pull_schedule(wl->wlc);
   }
  }
  spin_unlock_bh(&wl->lock);
 }
 /* NONE -> NOTEXIST also covers a STA that never associated.
  * Its pointer is an object-lifetime key here, never dereferenced. */
 if (old_state == IEEE80211_STA_NONE && new_state == IEEE80211_STA_NOTEXIST) {
  int removed;
  spin_lock_bh(&wl->lock);
  removed = dma_native_cancel_sta(wl->wlc->hw, sta);
  if (removed < 0)
   brcms_exp_tx4_poison(wl->wlc, "unassociated native CPU cancellation rejected");
  if (removed > 0) {
   dma_native_kick(wl->wlc->hw);
   brcms_c_native_queue_flow(wl->wlc);
  }
  spin_unlock_bh(&wl->lock);
 }
 return 0;
}

/* mac80211 has stopped just this TXQ and fixed the SSN. While an older
 * ordinary packet is still waiting for DMA/report completion, keep the
 * queue stopped via the regular DELAY_ADDBA contract. Never wait inside
 * ampdu_action: the wiphy mutex must be available for CORE to retire it.
 */
static bool brcms_ba_outstanding(struct brcms_info *wl, struct brcms_exp_tx4 *e)
{
	struct brcms_hardware *hw = wl->wlc->hw;

	lockdep_assert_held(&wl->lock);
	return dma_native_before_pending(hw, e->sta, e->slot,
					 wl->stream_assoc_generation[e->slot],
					 hw->txs.runtime->native_enqueue_serial) ||
	       brcms_core_report_pending(hw, e->slot, 0) ||
	       brcms_pull_pending(wl->wlc, e->slot, 0);
}

static void brcms_ba_work(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct brcms_info *wl = container_of(work, struct brcms_info, ba_work.work);
	bool again = false;
	unsigned int i;

	lockdep_assert_wiphy(wiphy);
	spin_lock_bh(&wl->lock);
	for (i = 0; wl->stream_peers && i < wl->stream_span; i++) {
		struct brcms_exp_peer *p = &wl->stream_peers[i];
		struct brcms_exp_tx4 *e = &p->tx;
		struct brcms_ba_start *s = &e->start;
		struct ieee80211_sta *sta;
		struct ieee80211_vif *vif;
		bool stop;
		u8 tid;

		if (!s->expires)
			continue;
		if (!p->used || p->detached || e->quiescing || e->slot != i ||
		    !e->started || e->operational || !e->sta || e->scb != &p->scb ||
		    p->cont_stop.state != BRCMS_CONT_IDLE ||
		    !wl->wlc || !wl->wlc->vif || !s->vif ||
		    s->assoc != wl->stream_assoc_generation[i] ||
		    s->vif != wl->cont_vif_generation || s->ba != p->ba_generation) {
			s->expires = 0; /* never call through a stale STA */
			continue;
		}

		stop = time_after_eq(jiffies, s->expires) || !p->authorized ||
		       !wl->experimental_ht40_active || wl->stream_stopping ||
		       wl->stream_fault || wl->tearing_down || !wl->pub->up ||
		       !brcms_txs_publish_allowed(wl->wlc->hw) ||
		       !wl->wlc->hw->txs.runtime;
		if (!stop && (p->ps.phase || e->ps_sleeping ||
			      brcms_ba_outstanding(wl, e))) {
			again = true;
			continue;
		}
		tid = e->tid;
		sta = e->sta;
		vif = wl->wlc->vif;
		s->expires = 0;
		if (stop)
			wl->ba_expired++;
		else
			wl->ba_ready++;

		/* Station removal, STOP and interface teardown need this same
		 * wiphy lock. No perimeter lock enters mac80211.
		 */
		spin_unlock_bh(&wl->lock);
		if (stop)
			ieee80211_stop_tx_ba_session(sta, tid);
		else
			ieee80211_start_tx_ba_cb_irqsafe(vif, sta->addr, tid);
		spin_lock_bh(&wl->lock);
	}
	spin_unlock_bh(&wl->lock);
	if (again)
		wiphy_delayed_work_queue(wiphy, &wl->ba_work, 1);
}

static int
brcms_ops_ampdu_action(struct ieee80211_hw *hw,
		    struct ieee80211_vif *vif,
		    struct ieee80211_ampdu_params *params)
{
	struct brcms_info *wl = hw->priv;
	struct scb *scb = &wl->wlc->pri_scb;
	int status;
	struct ieee80211_sta *sta = params->sta;
	enum ieee80211_ampdu_mlme_action action = params->action;
	u16 tid = params->tid;

	/* With multi-TX, RX BA requires its own explicit opt-in. A failed
	 * stream setup must never silently enable the legacy RX BA handler.
	 */
	if (experimental_43224_sgi40_multi_tx &&
	    action == IEEE80211_AMPDU_RX_START) {
		if (experimental_43224_rxba_multi)
			return brcms_rxba_multi_start(wl, vif, params);
		return -EOPNOTSUPP;
	}
	if (experimental_43224_sgi40_multi_tx &&
	    action == IEEE80211_AMPDU_RX_STOP) {
		if (experimental_43224_rxba_multi)
			return brcms_rxba_multi_stop(wl, params);
		return 0;
	}
	if (!wl->experimental_tx4_enabled && WARN_ON(scb->magic != SCB_MAGIC))
		return -EIDRM;
	if (wl->experimental_tx4_enabled) {
		struct brcms_exp_peer *p;
		struct brcms_exp_tx4 *e;
		bool delay = false;
		int result = 0;
		if (action == IEEE80211_AMPDU_RX_START)
			return brcms_rxba_start(wl, vif, params);
		if (action == IEEE80211_AMPDU_RX_STOP)
			return brcms_rxba_stop(wl, params);
		spin_lock_bh(&wl->lock);
		p = brcms_stream_peer(sta);
		if (!p || !p->used || p->detached || tid != wl->exp_tx4.tid ||
		    ((wl->stream_fault || wl->stream_stopping) &&
		     action != IEEE80211_AMPDU_TX_STOP_CONT &&
		     action != IEEE80211_AMPDU_TX_STOP_FLUSH &&
		     action != IEEE80211_AMPDU_TX_STOP_FLUSH_CONT)) {
			result = -EOPNOTSUPP;
			goto multi_out;
		}
		e = &p->tx;
		scb = &p->scb;
		result = brcms_native_ba_admit(wl, p, sta, tid, action);
		if (result)
			goto multi_out;
		switch (action) {
		case IEEE80211_AMPDU_TX_START:
			if (brcms_txs_continuous_profile(wl->wlc->hw)) {
				if (!wl->wlc->hw->txs.runtime || e->sta != sta || e->slot >= wl->stream_span ||
				    &wl->stream_peers[e->slot] != p || wl->wlc->vif != vif ||
				    e->ps_sleeping || !wl->cont_vif_generation ||
				    !wl->stream_assoc_generation[e->slot] || p->cont_stop.reserves_lease) {
					result = -EBUSY;
					break;
				}
				delay = brcms_ba_outstanding(wl, e);
				if (delay && !brcms_core_native_only(wl->wlc->hw, e->slot,
								    wl->stream_assoc_generation[e->slot],
								    wl->cont_vif_generation)) {
					result = -EBUSY;
					break;
				}
			}
			if (brcms_pull_pending(wl->wlc, e->slot, 0) ||
			    (!delay && brcms_core_report_pending(wl->wlc->hw, e->slot, 0)) ||
			    e->quiescing || e->started || e->submitted || e->n_pending || e->n_sleep_retry ||
			    p->ps.phase || brcms_cont_bank_busy(p) ||
			    (p->cont_stop.state != BRCMS_CONT_IDLE && p->cont_stop.state != BRCMS_CONT_NOTIFIED) ||
			    !wl->experimental_ht40_active ||
			    !sta->deflink.ht_cap.ht_supported ||
			    sta->deflink.ht_cap.ampdu_density > 7 ||
			    sta->deflink.ht_cap.ampdu_factor > 3) {
				result = -EBUSY;
				break;
			}
			if (p->ba_generation == U32_MAX) {
				result = -EOVERFLOW;
				break;
			}
			p->ba_generation++;
			brcms_pack_begin(p, false);
			memset(scb->scb_ampdu.ini[tid].txretry, 0, sizeof(scb->scb_ampdu.ini[tid].txretry));
			if (brcms_txs_continuous_profile(wl->wlc->hw)) {
				p->sgi40_multi_claim_consumed = false;
				p->sgi40_eligible = false;
			}
			memset(&p->cont_stop, 0, sizeof(p->cont_stop));
			e->started = true;
			if (brcms_txs_warmup_profile(wl->wlc->hw)) {
				wl->wlc->hw->txs.runtime->lab.target_ba_started = true;
				wl->wlc->hw->txs.runtime->lab.target_ba_start_ns = ktime_get_ns();
			}
			e->ssn = params->ssn & 4095;
			e->density = sta->deflink.ht_cap.ampdu_density;
			e->factor = sta->deflink.ht_cap.ampdu_factor;
			if (sta->deflink.bandwidth >= IEEE80211_STA_RX_BW_40)
				scb->flags |= SCB_IS40;
			else
				scb->flags &= ~SCB_IS40;
			e->start.expires = 0;
			if (delay) {
				e->start.assoc = wl->stream_assoc_generation[e->slot];
				e->start.ba = p->ba_generation;
				e->start.vif = wl->cont_vif_generation;
				e->start.expires = (jiffies + msecs_to_jiffies(96)) ?: 1;
				wl->ba_waits++;
				wiphy_delayed_work_queue(wl->wiphy, &wl->ba_work, 1);
				result = IEEE80211_AMPDU_TX_START_DELAY_ADDBA;
			} else {
				result = IEEE80211_AMPDU_TX_START_IMMEDIATE;
			}
			break;
		case IEEE80211_AMPDU_TX_OPERATIONAL:
			if (!e->started || e->start.expires || e->quiescing || p->cont_stop.state != BRCMS_CONT_IDLE || params->buf_size < 1 ||
			    params->buf_size > AMPDU_TX_BA_MAX_WSIZE) {
				result = -EINVAL;
				break;
			}
			e->buf_size = params->buf_size;
			brcms_pack_begin(p, params->amsdu && !tid && e->buf_size >= 16 &&
					 brcms_txs_continuous_profile(wl->wlc->hw));
			scb->scb_ampdu.max_pdu = BRCMS_EXP_TX16_BATCH;
			scb->scb_ampdu.release = BRCMS_EXP_TX16_BATCH;
			brcms_c_ampdu_tx_operational(wl->wlc, scb, tid,
				(1U << (13 + e->factor)) - 1);
			e->operational = true;
			if (brcms_txs_warmup_profile(wl->wlc->hw)) {
				wl->wlc->hw->txs.runtime->lab.target_ba_operational = true;
				wl->wlc->hw->txs.runtime->lab.target_ba_operational_ns = ktime_get_ns();
			}
			brcms_sgi40_claim(wl, p, sta);
			wiphy_info(wl->wiphy, "TXMULTI BA slot=%u window=%u\n", e->slot, e->buf_size);
			break;
		case IEEE80211_AMPDU_TX_STOP_CONT:
			brcms_cont_begin(wl, p);
			break;
		case IEEE80211_AMPDU_TX_STOP_FLUSH:
		case IEEE80211_AMPDU_TX_STOP_FLUSH_CONT:
			brcms_stream_quiesce(wl, p, false);
			break;
		default:
			result = -EOPNOTSUPP;
		}
 multi_out:
		spin_unlock_bh(&wl->lock);
		/* CONT's wiphy work notifies only after all old obligations retire.
		 * FLUSH variants are canceled by mac80211, with no stop callback. */
		return result;
	}
	/* Lab opt-in only: no BA at any width, including warm-up HT20. */
	if (wl->experimental_ht40_enabled &&
	    (action == IEEE80211_AMPDU_RX_START ||
	     action == IEEE80211_AMPDU_TX_START))
		return -EOPNOTSUPP;
	switch (action) {
	case IEEE80211_AMPDU_RX_START:
		break;
	case IEEE80211_AMPDU_RX_STOP:
		break;
	case IEEE80211_AMPDU_TX_START:
		spin_lock_bh(&wl->lock);
		status = brcms_c_aggregatable(wl->wlc, tid);
		spin_unlock_bh(&wl->lock);
		if (!status) {
			brcms_dbg_ht(wl->wlc->hw->d11core,
				     "START: tid %d is not agg\'able\n", tid);
			return -EINVAL;
		}
		return IEEE80211_AMPDU_TX_START_IMMEDIATE;

	case IEEE80211_AMPDU_TX_STOP_CONT:
	case IEEE80211_AMPDU_TX_STOP_FLUSH:
	case IEEE80211_AMPDU_TX_STOP_FLUSH_CONT:
		spin_lock_bh(&wl->lock);
		brcms_c_ampdu_flush(wl->wlc, sta, tid);
		spin_unlock_bh(&wl->lock);
		if (action == IEEE80211_AMPDU_TX_STOP_CONT)
			ieee80211_stop_tx_ba_cb_irqsafe(vif, sta->addr, tid);
		break;
	case IEEE80211_AMPDU_TX_OPERATIONAL:
		/*
		 * BA window size from ADDBA response ('buf_size') defines how
		 * many outstanding MPDUs are allowed for the BA stream by
		 * recipient and traffic class (this is actually unused by the
		 * rest of the driver). 'ampdu_factor' gives maximum AMPDU size.
		 */
		spin_lock_bh(&wl->lock);
		brcms_c_ampdu_tx_operational(wl->wlc, scb, tid,
			(1 << (IEEE80211_HT_MAX_AMPDU_FACTOR +
			 sta->deflink.ht_cap.ampdu_factor)) - 1);
		spin_unlock_bh(&wl->lock);
		/* Power save wakeup */
		break;
	default:
		brcms_err(wl->wlc->hw->d11core,
			  "%s: Invalid command, ignoring\n", __func__);
	}

	return 0;
}

static void brcms_ops_rfkill_poll(struct ieee80211_hw *hw)
{
	struct brcms_info *wl = hw->priv;
	bool blocked;

	spin_lock_bh(&wl->lock);
	if (wl->wlc->hw->start_abort_error || brcms_txs_access_lost(wl->wlc->hw)) {
		spin_unlock_bh(&wl->lock);
		return;
	}
	blocked = brcms_c_check_radio_disabled(wl->wlc);
	spin_unlock_bh(&wl->lock);

	wiphy_rfkill_set_hw_state(wl->pub->ieee_hw->wiphy, blocked);
}

static bool brcms_tx_flush_completed(struct brcms_info *wl)
{
	bool result;

	/* mac80211 invokes .flush under wiphy. Its queued notifier cannot
	 * acquire that same mutex while this callback waits. Drain only our
	 * own ready records, outside wl->lock; never run unrelated core work. */
	lockdep_assert_wiphy(wl->wiphy);
	if (wl->core_initialized) {
		wiphy_work_cancel(wl->wiphy, &wl->core_work);
		brcms_core_drain(wl, BRCMS_CORE_BUDGET, false);
	}
	if (wl->cont_notify_initialized) {
		wiphy_work_cancel(wl->wiphy, &wl->cont_notify);
		brcms_cont_notify(wl->wiphy, &wl->cont_notify);
	}

	spin_lock_bh(&wl->lock);
	result = brcms_c_tx_flush_completed(wl->wlc);
	spin_unlock_bh(&wl->lock);
	return result;
}

static void brcms_ops_flush(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			    u32 queues, bool drop)
{
	struct brcms_info *wl = hw->priv;
	int ret;

	no_printk("%s: drop = %s\n", __func__, drop ? "true" : "false");

	ret = wait_event_timeout(wl->tx_flush_wq,
				 brcms_tx_flush_completed(wl),
				 msecs_to_jiffies(BRCMS_FLUSH_TIMEOUT));

	brcms_dbg_mac80211(wl->wlc->hw->d11core,
			   "ret=%d\n", jiffies_to_msecs(ret));
}

static u64 brcms_ops_get_tsf(struct ieee80211_hw *hw, struct ieee80211_vif *vif)
{
	struct brcms_info *wl = hw->priv;
	u64 tsf;

	spin_lock_bh(&wl->lock);
	tsf = brcms_c_tsf_get(wl->wlc);
	spin_unlock_bh(&wl->lock);

	return tsf;
}

static void brcms_ops_set_tsf(struct ieee80211_hw *hw,
			   struct ieee80211_vif *vif, u64 tsf)
{
	struct brcms_info *wl = hw->priv;

	spin_lock_bh(&wl->lock);
	brcms_c_tsf_set(wl->wlc, tsf);
	spin_unlock_bh(&wl->lock);
}

static int brcms_ops_beacon_set_tim(struct ieee80211_hw *hw,
				 struct ieee80211_sta *sta, bool set)
{
	struct brcms_info *wl = hw->priv;
	struct sk_buff *beacon = NULL;
	u16 tim_offset = 0;

	spin_lock_bh(&wl->lock);
	if (wl->wlc->vif)
		beacon = ieee80211_beacon_get_tim(hw, wl->wlc->vif,
						  &tim_offset, NULL, 0);
	if (beacon)
		brcms_c_set_new_beacon(wl->wlc, beacon, tim_offset,
				       wl->wlc->vif->bss_conf.dtim_period);
	spin_unlock_bh(&wl->lock);

	return 0;
}

static const struct ieee80211_ops brcms_ops = {
	.add_chanctx = ieee80211_emulate_add_chanctx,
	.remove_chanctx = ieee80211_emulate_remove_chanctx,
	.change_chanctx = ieee80211_emulate_change_chanctx,
	.switch_vif_chanctx = ieee80211_emulate_switch_vif_chanctx,
	.tx = brcms_ops_tx,
	.wake_tx_queue = brcms_ops_wake_tx_queue,
	.start = brcms_ops_start,
	.stop = brcms_ops_stop,
	.add_interface = brcms_ops_add_interface,
	.remove_interface = brcms_ops_remove_interface,
	.config = brcms_ops_config,
	.bss_info_changed = brcms_ops_bss_info_changed,
	.configure_filter = brcms_ops_configure_filter,
	.sw_scan_start = brcms_ops_sw_scan_start,
	.sw_scan_complete = brcms_ops_sw_scan_complete,
	.conf_tx = brcms_ops_conf_tx,
	.sta_notify = brcms_ops_sta_notify,
	.release_buffered_frames = brcms_ops_release_buffered_frames,
	.allow_buffered_frames = brcms_ops_allow_buffered_frames,
	.sta_state = brcms_ops_sta_state,
	.set_key = brcms_key,
	.can_aggregate_in_amsdu = brcms_pack_accept,
	.ampdu_action = brcms_ops_ampdu_action,
	.rfkill_poll = brcms_ops_rfkill_poll,
	.flush = brcms_ops_flush,
	.get_tsf = brcms_ops_get_tsf,
	.set_tsf = brcms_ops_set_tsf,
	.set_tim = brcms_ops_beacon_set_tim,
};

void brcms_dpc(struct tasklet_struct *t)
{
	struct brcms_info *wl;

	wl = from_tasklet(wl, t, tasklet);

	spin_lock_bh(&wl->lock);

	wl->producers |= PROD_DPC;
	/* call the common second level interrupt handler */
	if (wl->pub->up) {
		if (wl->resched) {
			unsigned long flags;

			spin_lock_irqsave(&wl->isr_lock, flags);
			brcms_c_intrsupd(wl->wlc);
			spin_unlock_irqrestore(&wl->isr_lock, flags);
		}

		wl->resched = brcms_c_dpc(wl->wlc, true);
	}

	/* brcms_c_dpc() may bring the driver down */
	if (!wl->pub->up)
		goto done;

	/* re-schedule dpc */
	if (wl->resched)
		tasklet_schedule(&wl->tasklet);
	else
		/* re-enable interrupts */
		brcms_intrson(wl);

 done:
	brcms_wake_end(wl, PROD_DPC);
	spin_unlock_bh(&wl->lock);
	wake_up(&wl->tx_flush_wq);
}

static irqreturn_t brcms_isr(int irq, void *dev_id)
{
	struct brcms_info *wl;
	irqreturn_t ret = IRQ_NONE;

	wl = (struct brcms_info *) dev_id;

	spin_lock(&wl->isr_lock);

	/* call common first level interrupt handler */
	if (brcms_c_isr(wl->wlc)) {
		/* schedule second level handler */
		tasklet_schedule(&wl->tasklet);
		ret = IRQ_HANDLED;
	}

	spin_unlock(&wl->isr_lock);

	return ret;
}

/*
 * is called in brcms_pci_probe() context, therefore no locking required.
 */
static bool brcms_43224_regdb_target(struct brcms_info *wl)
{
	struct brcms_c_info *wlc = wl->wlc;
	struct bcma_device *core = wlc->hw->d11core;
	struct bcma_bus *bus = core->bus;

	return experimental_43224_regdb &&
	       bus->hosttype == BCMA_HOSTTYPE_PCI &&
	       bus->chipinfo.id == BCMA_CHIP_ID_BCM43224 &&
	       bus->chipinfo.rev == 1 &&
	       core->id.rev == 23 &&
	       wlc->pub->_nbands == 2 &&
	       wlc->bandstate[BAND_2G_INDEX] &&
	       wlc->bandstate[BAND_5G_INDEX] &&
	       wlc->bandstate[BAND_2G_INDEX]->phytype == PHY_TYPE_N &&
	       wlc->bandstate[BAND_2G_INDEX]->phyrev == 6 &&
	       wlc->bandstate[BAND_5G_INDEX]->phytype == PHY_TYPE_N &&
	       wlc->bandstate[BAND_5G_INDEX]->phyrev == 6 &&
	       !bus->sprom.alpha2[0] && !bus->sprom.alpha2[1] &&
	       !wlc->pub->srom_ccode[0];
}

static void brcms_43224_prepare_regdb(struct ieee80211_hw *hw)
{
	struct brcms_info *wl = hw->priv;
	struct ieee80211_supported_band *sband;
	size_t i;

	BUILD_BUG_ON(ARRAY_SIZE(brcms_2ghz_chantable) != 14);
	memcpy(wl->experimental_2g_channels, brcms_2ghz_chantable,
	       sizeof(wl->experimental_2g_channels));
	for (i = 0; i < ARRAY_SIZE(wl->experimental_2g_channels); i++)
		wl->experimental_2g_channels[i].flags |= IEEE80211_CHAN_DISABLED;
	sband = hw->wiphy->bands[NL80211_BAND_2GHZ];
	sband->channels = wl->experimental_2g_channels;
	sband->n_channels = ARRAY_SIZE(wl->experimental_2g_channels);

	/* Hardware capability baseline, before cfg80211 records orig_flags. */
	wl->experimental_5g_channels[0] = (struct ieee80211_channel)
		CHAN5GHZ(36, IEEE80211_CHAN_NO_HT40MINUS);
	wl->experimental_5g_channels[1] = (struct ieee80211_channel)
		CHAN5GHZ(40, IEEE80211_CHAN_NO_HT40PLUS);
	sband = hw->wiphy->bands[NL80211_BAND_5GHZ];
	sband->channels = wl->experimental_5g_channels;
	sband->n_channels = ARRAY_SIZE(wl->experimental_5g_channels);
}


static int ieee_hw_rate_init(struct ieee80211_hw *hw)
{
	struct brcms_info *wl = hw->priv;
	struct brcms_c_info *wlc = wl->wlc;
	struct ieee80211_supported_band *band;
	u16 phy_type;

	hw->wiphy->bands[NL80211_BAND_2GHZ] = NULL;
	hw->wiphy->bands[NL80211_BAND_5GHZ] = NULL;

	phy_type = brcms_c_get_phy_type(wl->wlc, 0);
	if (phy_type == PHY_TYPE_N || phy_type == PHY_TYPE_LCN) {
		band = &wlc->bandstate[BAND_2G_INDEX]->band;
		*band = brcms_band_2GHz_nphy_template;
		if (phy_type == PHY_TYPE_LCN) {
			/* Single stream */
			band->ht_cap.mcs.rx_mask[1] = 0;
			band->ht_cap.mcs.rx_highest = cpu_to_le16(72);
		}
		hw->wiphy->bands[NL80211_BAND_2GHZ] = band;
	} else {
		return -EPERM;
	}

	/* Assume all bands use the same phy.  True for 11n devices. */
	if (wl->pub->_nbands > 1) {
		if (phy_type == PHY_TYPE_N || phy_type == PHY_TYPE_LCN) {
			band = &wlc->bandstate[BAND_5G_INDEX]->band;
			*band = brcms_band_5GHz_nphy_template;
			wl->experimental_ht40_enabled = brcms_ht40_target(wl);
			if (wl->experimental_ht40_enabled) {
				band->ht_cap.cap |=
					IEEE80211_HT_CAP_SUP_WIDTH_20_40;
				hw->wiphy->features |=
					NL80211_FEATURE_AP_MODE_CHAN_WIDTH_CHANGE;
			}
			hw->wiphy->bands[NL80211_BAND_5GHZ] = band;
		} else {
			return -EPERM;
		}
	}
	return 0;
}

/*
 * is called in brcms_pci_probe() context, therefore no locking required.
 */
static int ieee_hw_init(struct ieee80211_hw *hw)
{
	ieee80211_hw_set(hw, AMPDU_AGGREGATION);
	ieee80211_hw_set(hw, SUPPORT_FAST_XMIT);
	ieee80211_hw_set(hw, SIGNAL_DBM);
	ieee80211_hw_set(hw, REPORTS_TX_ACK_STATUS);
	ieee80211_hw_set(hw, MFP_CAPABLE);

	hw->extra_tx_headroom = brcms_c_get_header_len();
	hw->queues = N_TX_QUEUES;
	hw->max_rates = 2;	/* Primary rate and 1 fallback rate */

	/* channel change time is dependent on chip and band  */
	hw->wiphy->interface_modes = BIT(NL80211_IFTYPE_STATION) |
				     BIT(NL80211_IFTYPE_AP) |
				     BIT(NL80211_IFTYPE_ADHOC);

	/*
	 * deactivate sending probe responses by ucude, because this will
	 * cause problems when WPS is used.
	 *
	 * hw->wiphy->flags |= WIPHY_FLAG_AP_PROBE_RESP_OFFLOAD;
	 */

	wiphy_ext_feature_set(hw->wiphy, NL80211_EXT_FEATURE_CQM_RSSI_LIST);

	hw->rate_control_algorithm = "minstrel_ht";

	hw->sta_data_size = sizeof(struct brcms_sta_priv);
	return ieee_hw_rate_init(hw);
}

/*
 * attach to the WL device.
 *
 * Attach to the WL device identified by vendor and device parameters.
 * regs is a host accessible memory address pointing to WL device registers.
 *
 * is called in brcms_bcma_probe() context, therefore no locking required.
 */
static struct brcms_info *brcms_attach(struct bcma_device *pdev)
{
	struct brcms_info *wl = NULL;
	int unit, err;
	struct ieee80211_hw *hw;
	u8 perm[ETH_ALEN];

	unit = n_adapters_found;
	err = 0;

	if (unit < 0)
		return NULL;

	/* allocate private info */
	hw = bcma_get_drvdata(pdev);
	if (hw != NULL)
		wl = hw->priv;
	if (WARN_ON(hw == NULL) || WARN_ON(wl == NULL))
		return NULL;
	wl->wiphy = hw->wiphy;

	atomic_set(&wl->callbacks, 0);

	init_waitqueue_head(&wl->tx_flush_wq);

	/* setup the bottom half handler */
	tasklet_setup(&wl->tasklet, brcms_dpc);

	spin_lock_init(&wl->lock);
	spin_lock_init(&wl->isr_lock);
	INIT_DELAYED_WORK(&wl->stream_watchdog, brcms_exp_tx4_watchdog);
	INIT_WORK(&wl->stream_drain, brcms_exp_tx16_drain);
	wiphy_delayed_work_init(&wl->ba_work, brcms_ba_work);
	wiphy_work_init(&wl->cont_notify, brcms_cont_notify);
	wl->cont_notify_initialized = true;
	INIT_WORK(&wl->pull_relay, brcms_pull_relay);
	wiphy_work_init(&wl->pull_work, brcms_pull_work);
	wl->pull_closed = true;
	wl->pull_initialized = true;
	INIT_WORK(&wl->core_relay, brcms_core_relay);
	wiphy_work_init(&wl->core_work, brcms_core_work);
	wl->core_closed = wl->core_rx_closed = true;
	wl->core_initialized = true;
	INIT_DELAYED_WORK(&wl->txs_raw_deadline, brcms_txs_raw_work);
	skb_queue_head_init(&wl->stream_quarantine);

	/* common load-time initialization */
	wl->wlc = brcms_c_attach((void *)wl, pdev, unit, false, &err);
	if (!wl->wlc) {
		wiphy_err(wl->wiphy, "%s: attach() failed with code %d\n",
			  KBUILD_MODNAME, err);
		goto fail;
	}
	wl->pub = brcms_c_pub(wl->wlc);

	wl->pub->ieee_hw = hw;
	err = brcms_txs_raw_prepare(wl->wlc->hw);
	if (err)
		goto fail;
	brcms_c_init_scb(&wl->wlc->pri_scb);
	wl->pub->global_ampdu = &wl->wlc->pri_scb.scb_ampdu;

	/* register our interrupt handler */
	if (request_irq(pdev->irq, brcms_isr,
			IRQF_SHARED, KBUILD_MODNAME, wl)) {
		wiphy_err(wl->wiphy, "wl%d: request_irq() failed\n", unit);
		goto fail;
	}
	wl->irq = pdev->irq;

	/* register module */
	brcms_c_module_register(wl->pub, "linux", wl, NULL);

	if (ieee_hw_init(hw)) {
		wiphy_err(wl->wiphy, "wl%d: %s: ieee_hw_init failed!\n", unit,
			  __func__);
		goto fail;
	}

	wl->experimental_43224_regdb = brcms_43224_regdb_target(wl);
	wl->exp_tx4.tid = experimental_43224_stream_tid == 3 ? 3 : 0;
	/* Daily and bounded diagnostic opt-ins are distinct, and cannot be
	 * combined. Neither bypasses target-device / regulatory gating. */
	if (experimental_43224_stream_daily && experimental_43224_ampdu_stream) {
		err = -EINVAL;
		goto fail;
	}
	wl->experimental_tx4_enabled =
		(experimental_43224_ampdu_stream || experimental_43224_stream_daily) &&
		(experimental_43224_stream_tid == 0 || experimental_43224_stream_tid == 3) &&
		wl->experimental_43224_regdb && wl->experimental_ht40_enabled;
	if (wl->experimental_tx4_enabled && experimental_43224_stream_daily &&
	    !experimental_43224_stream_tid) {
		/* Never advertise TX_FRAG_LIST: DMA maps one linear skb. */
		hw->max_tx_fragments = 2;
		ieee80211_hw_set(hw, TX_AMSDU);
	}
	if (wl->experimental_tx4_enabled) {
		wl->stream_span = 0;
		wl->stream_peers = kvcalloc(BRCMS_STREAM_PEERS, sizeof(*wl->stream_peers), GFP_KERNEL);
		if (!wl->stream_peers)
			goto fail;
	}
	if (wl->experimental_43224_regdb) {
		brcms_43224_prepare_regdb(hw);
		wiphy_info(wl->wiphy, "experimental BCM43224 regdb: only 36/40, 2G disabled\n");
	}

	brcms_c_regd_init(wl->wlc);

	memcpy(perm, &wl->pub->cur_etheraddr, ETH_ALEN);
	if (WARN_ON(!is_valid_ether_addr(perm)))
		goto fail;
	SET_IEEE80211_PERM_ADDR(hw, perm);

	err = ieee80211_register_hw(hw);
	if (err)
		wiphy_err(wl->wiphy, "%s: ieee80211_register_hw failed, status"
			  "%d\n", __func__, err);

	if (wl->pub->srom_ccode[0] &&
	    regulatory_hint(wl->wiphy, wl->pub->srom_ccode))
		wiphy_err(wl->wiphy, "%s: regulatory hint failed\n", __func__);

	brcms_debugfs_attach(wl->pub);
	brcms_debugfs_create_files(wl->pub);
	n_adapters_found++;
	return wl;

fail:
	brcms_free(wl);
	return NULL;
}



/*
 * determines if a device is a WL device, and if so, attaches it.
 *
 * This function determines if a device pointed to by pdev is a WL device,
 * and if so, performs a brcms_attach() on it.
 *
 * Perimeter lock is initialized in the course of this function.
 */
static int brcms_bcma_probe(struct bcma_device *pdev)
{
	struct brcms_info *wl;
	struct ieee80211_hw *hw;
	int ret;

	/* Check the physical core before any revision mask can fold a test. */
	if (pdev->bus->chipinfo.id != BCMA_CHIP_ID_BCM43224 || pdev->id.rev != 23)
		return -ENODEV;

    ret = brcms_dma_target_check(pdev);
    if (ret) {
        return ret;
    }
	dev_info(&pdev->dev, "mfg %x core %x rev %d class %d irq %d\n",
		 pdev->id.manuf, pdev->id.id, pdev->id.rev, pdev->id.class,
		 pdev->irq);

	if ((pdev->id.manuf != BCMA_MANUF_BCM) ||
	    (pdev->id.id != BCMA_CORE_80211))
		return -ENODEV;

	hw = ieee80211_alloc_hw(sizeof(struct brcms_info), &brcms_ops);
	if (!hw) {
		pr_err("%s: ieee80211_alloc_hw failed\n", __func__);
		return -ENOMEM;
	}

	SET_IEEE80211_DEV(hw, &pdev->dev);

	bcma_set_drvdata(pdev, hw);

	memset(hw->priv, 0, sizeof(*wl));

	wl = brcms_attach(pdev);
	if (!wl) {
		pr_err("%s: brcms_attach failed!\n", __func__);
		ret = -ENODEV;
		goto err_free_ieee80211;
	}
	brcms_led_register(wl);

	return 0;

err_free_ieee80211:
	bcma_set_drvdata(pdev, NULL);
	ieee80211_free_hw(hw);
	return ret;
}

static int brcms_suspend(struct bcma_device *pdev)
{
	struct brcms_info *wl;
	struct ieee80211_hw *hw;

	hw = bcma_get_drvdata(pdev);
	wl = hw->priv;
	if (!wl) {
		pr_err("%s: %s: no driver private struct!\n", KBUILD_MODNAME,
		       __func__);
		return -ENODEV;
	}

	spin_lock_bh(&wl->lock);
    /* BCMA 6.12.111 ignores child suspend errno: this cannot veto sleep.
     * Close the memory gates before parent PM and permanently invalidate any
     * exposure that was not already stopped. The short trial also excludes
     * system sleep externally; that exclusion is not a DMA stop proof. */
    wl->wlc->hw->dma_pm_blocked = true;
    brcms_txs_pm_close(wl->wlc->hw);
    if (!brcms_c_dma_stopped(wl->wlc)) {
        brcms_c_dma_invalidate(wl->wlc, -EHOSTDOWN);
        spin_unlock_bh(&wl->lock);
        return -EIO;
    }
	wl->pub->hw_up = false;
	spin_unlock_bh(&wl->lock);

	brcms_dbg_info(wl->wlc->hw->d11core, "brcms_suspend ok\n");

	return 0;
}

static int brcms_resume(struct bcma_device *pdev)
{
    struct ieee80211_hw *hw = bcma_get_drvdata(pdev);
    struct brcms_info *wl = hw->priv;
    spin_lock_bh(&wl->lock);
    wl->wlc->hw->dma_pm_blocked = false;
    spin_unlock_bh(&wl->lock);
	return 0;
}

static struct bcma_driver brcms_bcma_driver = {
	.name     = KBUILD_MODNAME,
	.probe    = brcms_bcma_probe,
	.suspend  = brcms_suspend,
	.resume   = brcms_resume,
	.remove   = brcms_remove,
	.id_table = brcms_coreid_table,
};

/*
 * This is the main entry point for the brcmsmac driver.
 *
 * This function is scheduled upon module initialization and
 * does the driver registration, which result in brcms_bcma_probe()
 * call resulting in the driver bringup.
 */
static void brcms_driver_init(struct work_struct *work)
{
	int error;

	error = bcma_driver_register(&brcms_bcma_driver);
	if (error)
		pr_err("%s: register returned %d\n", __func__, error);
}

static DECLARE_WORK(brcms_driver_work, brcms_driver_init);

static int __init brcms_module_init(void)
{
	int error = brcms_daily_admit();

	if (error) {
		pr_err("BCM43224 daily module: unsupported parameter profile\n");
		return error;
	}
	stream_pipeline_epoch_ns = ktime_get_ns();
	brcms_dma_fence_epoch_init();
	brcms_c_rx_gather_epoch_init();
	brcms_debugfs_init();
	if (!schedule_work(&brcms_driver_work))
		return -EBUSY;

	return 0;
}

/*
 * This function unloads the brcmsmac driver from the system.
 *
 * This function unconditionally unloads the brcmsmac driver module from the
 * system.
 *
 */
static void __exit brcms_module_exit(void)
{
	cancel_work_sync(&brcms_driver_work);
	bcma_driver_unregister(&brcms_bcma_driver);
	brcms_debugfs_exit();
}

module_init(brcms_module_init);
module_exit(brcms_module_exit);

/*
 * precondition: perimeter lock has been acquired
 */
void brcms_txflowcontrol(struct brcms_info *wl, struct brcms_if *wlif,
			 bool state, int prio)
{
	brcms_err(wl->wlc->hw->d11core, "Shouldn't be here %s\n", __func__);
}

/*
 * precondition: perimeter lock has been acquired
 */
int brcms_init(struct brcms_info *wl, struct brcms_start_ctx *start)
{
    int error;
	brcms_dbg_info(wl->wlc->hw->d11core, "Initializing wl%d\n",
		       wl->pub->unit);
	brcms_reset(wl, &error);
    if (error) {
        return error;
    }
	return brcms_c_init(wl->wlc, wl->mute_tx, start);
}

/*
 * precondition: perimeter lock has been acquired
 */
uint brcms_reset(struct brcms_info *wl, int *error)
{
	brcms_dbg_info(wl->wlc->hw->d11core, "Resetting wl%d\n", wl->pub->unit);
	brcms_rxba_multi_clear_all(wl);
	*error = brcms_c_reset(wl->wlc);

	/* dpc will not be rescheduled */
	wl->resched = false;

	/* inform publicly that interface is down */
	wl->pub->up = false;

	return 0;
}

void brcms_fatal_error(struct brcms_info *wl)
{
	brcms_err(wl->wlc->hw->d11core, "wl%d: fatal error, checking reset eligibility\n",
		  wl->wlc->pub->unit);
    int error;
	brcms_reset(wl, &error);
    if (error) {
        ieee80211_stop_queues(wl->pub->ieee_hw);
        return;
    }
	ieee80211_restart_hw(wl->pub->ieee_hw);
}

/*
 * These are interrupt on/off entry points. Disable interrupts
 * during interrupt state transition.
 */
void brcms_intrson(struct brcms_info *wl)
{
	unsigned long flags;
    if (wl->wlc->hw->dma_error) {
        return;
    }

	spin_lock_irqsave(&wl->isr_lock, flags);
	brcms_c_intrson(wl->wlc);
	spin_unlock_irqrestore(&wl->isr_lock, flags);
}

u32 brcms_intrsoff(struct brcms_info *wl)
{
	unsigned long flags;
	u32 status;

	spin_lock_irqsave(&wl->isr_lock, flags);
	status = brcms_c_intrsoff(wl->wlc);
	spin_unlock_irqrestore(&wl->isr_lock, flags);
	return status;
}

void brcms_intrsrestore(struct brcms_info *wl, u32 macintmask)
{
	unsigned long flags;
    if (wl->wlc->hw->dma_error) {
        return;
    }

	spin_lock_irqsave(&wl->isr_lock, flags);
	brcms_c_intrsrestore(wl->wlc, macintmask);
	spin_unlock_irqrestore(&wl->isr_lock, flags);
}

/*
 * precondition: perimeter lock has been acquired
 */
int brcms_up(struct brcms_info *wl)
{
	int error = 0;

	if (wl->pub->up)
		return 0;

	error = brcms_c_up(wl->wlc);

	return error;
}

/*
 * precondition: perimeter lock has been acquired
 */
void brcms_down(struct brcms_info *wl)
	__must_hold(&wl->lock)
{
	uint callbacks, ret_val = 0;

	/* call common down function */
	ret_val = brcms_c_down(wl->wlc);
	callbacks = atomic_read(&wl->callbacks) - ret_val;

	/* wait for down callbacks to complete */
	spin_unlock_bh(&wl->lock);

	/* For HIGH_only driver, it's important to actually schedule other work,
	 * not just spin wait since everything runs at schedule level
	 */
	SPINWAIT((atomic_read(&wl->callbacks) > callbacks), 100 * 1000);

	spin_lock_bh(&wl->lock);
}

/*
* precondition: perimeter lock is not acquired
 */
static void _brcms_timer(struct work_struct *work)
{
	struct brcms_timer *t = container_of(work, struct brcms_timer,
					     dly_wrk.work);

	spin_lock_bh(&t->wl->lock);

    if (t->wl->wlc && (t->wl->wlc->hw->dma_error || t->wl->wlc->hw->dma_pm_blocked ||
                      t->wl->wlc->hw->start_abort_error || brcms_txs_access_lost(t->wl->wlc->hw) || brcms_txs_raw_closed(t->wl->wlc->hw))) {
        t->set = false;
    }
	if (t->set && !t->wl->tearing_down) {
		if (t->periodic) {
			atomic_inc(&t->wl->callbacks);
			ieee80211_queue_delayed_work(t->wl->pub->ieee_hw,
						     &t->dly_wrk,
						     msecs_to_jiffies(t->ms));
		} else {
			t->set = false;
		}

		t->fn(t->arg);
	}

	atomic_dec(&t->wl->callbacks);

	spin_unlock_bh(&t->wl->lock);
}

/*
 * Adds a timer to the list. Caller supplies a timer function.
 * Is called from wlc.
 *
 * precondition: perimeter lock has been acquired
 */
struct brcms_timer *brcms_init_timer(struct brcms_info *wl,
				     void (*fn) (void *arg),
				     void *arg, const char *name)
{
	struct brcms_timer *t;

    if (wl->tearing_down) {
        return NULL;
    }
	t = kzalloc(sizeof(*t), GFP_ATOMIC);
	if (!t)
		return NULL;

	INIT_DELAYED_WORK(&t->dly_wrk, _brcms_timer);
	t->wl = wl;
	t->fn = fn;
	t->arg = arg;
	t->next = wl->timers;
	wl->timers = t;

#ifdef DEBUG
	t->name = kstrdup(name, GFP_ATOMIC);
#endif

	return t;
}

/*
 * adds only the kernel timer since it's going to be more accurate
 * as well as it's easier to make it periodic
 *
 * precondition: perimeter lock has been acquired
 */
void brcms_add_timer(struct brcms_timer *t, uint ms, int periodic)
{
	struct ieee80211_hw *hw = t->wl->pub->ieee_hw;
    if (t->wl->tearing_down || (t->wl->wlc &&
        (t->wl->wlc->hw->start_abort_error || brcms_txs_access_lost(t->wl->wlc->hw) || brcms_txs_raw_closed(t->wl->wlc->hw)))) {
        return;
    }
#ifdef DEBUG
	if (t->set)
		brcms_dbg_info(t->wl->wlc->hw->d11core,
			       "%s: Already set. Name: %s, per %d\n",
			       __func__, t->name, periodic);
#endif
	t->ms = ms;
	t->periodic = (bool) periodic;
	if (!t->set) {
		t->set = true;
		atomic_inc(&t->wl->callbacks);
	}

	ieee80211_queue_delayed_work(hw, &t->dly_wrk, msecs_to_jiffies(ms));
}

/*
 * return true if timer successfully deleted, false if still pending
 *
 * precondition: perimeter lock has been acquired
 */
bool brcms_del_timer(struct brcms_timer *t)
{
	if (t->set) {
		t->set = false;
		if (!cancel_delayed_work(&t->dly_wrk))
			return false;

		atomic_dec(&t->wl->callbacks);
	}

	return true;
}

/*
 * precondition: perimeter lock has been acquired
 */
void brcms_free_timer(struct brcms_timer *t)
{
	struct brcms_info *wl = t->wl;
	struct brcms_timer *tmp;

	/* delete the timer in case it is active */
	brcms_del_timer(t);

	if (wl->timers == t) {
		wl->timers = wl->timers->next;
#ifdef DEBUG
		kfree(t->name);
#endif
		kfree(t);
		return;

	}

	tmp = wl->timers;
	while (tmp) {
		if (tmp->next == t) {
			tmp->next = t->next;
#ifdef DEBUG
			kfree(t->name);
#endif
			kfree(t);
			return;
		}
		tmp = tmp->next;
	}

}

/*
 * precondition: no locking required
 */
int brcms_ucode_init_buf(struct brcms_info *wl, void **pbuf, u32 idx)
{
	int i, entry;
	const u8 *pdata;
	struct firmware_hdr *hdr;
	for (i = 0; i < wl->fw.fw_cnt; i++) {
		hdr = (struct firmware_hdr *)wl->fw.fw_hdr[i]->data;
		for (entry = 0; entry < wl->fw.hdr_num_entries[i];
		     entry++, hdr++) {
			u32 len = le32_to_cpu(hdr->len);
			if (le32_to_cpu(hdr->idx) == idx) {
				pdata = wl->fw.fw_bin[i]->data +
					le32_to_cpu(hdr->offset);
				*pbuf = kvmemdup(pdata, len, GFP_KERNEL);
				if (*pbuf == NULL)
					return -ENOMEM;
				return 0;
			}
		}
	}
	brcms_err(wl->wlc->hw->d11core,
		  "ERROR: ucode buf tag:%d can not be found!\n", idx);
	*pbuf = NULL;
	return -ENODATA;
}

/*
 * Precondition: Since this function is called in brcms_bcma_probe() context,
 * no locking is required.
 */
int brcms_ucode_init_uint(struct brcms_info *wl, size_t *n_bytes, u32 idx)
{
	int i, entry;
	const u8 *pdata;
	struct firmware_hdr *hdr;
	for (i = 0; i < wl->fw.fw_cnt; i++) {
		hdr = (struct firmware_hdr *)wl->fw.fw_hdr[i]->data;
		for (entry = 0; entry < wl->fw.hdr_num_entries[i];
		     entry++, hdr++) {
			if (le32_to_cpu(hdr->idx) == idx) {
				pdata = wl->fw.fw_bin[i]->data +
					le32_to_cpu(hdr->offset);
				if (le32_to_cpu(hdr->len) != 4) {
					brcms_err(wl->wlc->hw->d11core,
						  "ERROR: fw hdr len\n");
					return -ENOMSG;
				}
				*n_bytes = le32_to_cpu(*((__le32 *) pdata));
				return 0;
			}
		}
	}
	brcms_err(wl->wlc->hw->d11core,
		  "ERROR: ucode tag:%d can not be found!\n", idx);
	return -ENOMSG;
}

/*
 * precondition: can both be called locked and unlocked
 */
void brcms_ucode_free_buf(void *p)
{
	kvfree(p);
}

/*
 * checks validity of all firmware images loaded from user space
 *
 * Precondition: Since this function is called in brcms_bcma_probe() context,
 * no locking is required.
 */
int brcms_check_firmwares(struct brcms_info *wl)
{
	int i;
	int entry;
	int rc = 0;
	const struct firmware *fw;
	const struct firmware *fw_hdr;
	struct firmware_hdr *ucode_hdr;
	for (i = 0; i < MAX_FW_IMAGES && rc == 0; i++) {
		fw =  wl->fw.fw_bin[i];
		fw_hdr = wl->fw.fw_hdr[i];
		if (fw == NULL && fw_hdr == NULL) {
			break;
		} else if (fw == NULL || fw_hdr == NULL) {
			wiphy_err(wl->wiphy, "%s: invalid bin/hdr fw\n",
				  __func__);
			rc = -EBADF;
		} else if (fw_hdr->size % sizeof(struct firmware_hdr)) {
			wiphy_err(wl->wiphy, "%s: non integral fw hdr file "
				"size %zu/%zu\n", __func__, fw_hdr->size,
				sizeof(struct firmware_hdr));
			rc = -EBADF;
		} else if (fw->size < MIN_FW_SIZE || fw->size > MAX_FW_SIZE) {
			wiphy_err(wl->wiphy, "%s: out of bounds fw file size %zu\n",
				  __func__, fw->size);
			rc = -EBADF;
		} else {
			/* check if ucode section overruns firmware image */
			ucode_hdr = (struct firmware_hdr *)fw_hdr->data;
			for (entry = 0; entry < wl->fw.hdr_num_entries[i] &&
			     !rc; entry++, ucode_hdr++) {
				if (le32_to_cpu(ucode_hdr->offset) +
				    le32_to_cpu(ucode_hdr->len) >
				    fw->size) {
					wiphy_err(wl->wiphy,
						  "%s: conflicting bin/hdr\n",
						  __func__);
					rc = -EBADF;
				}
			}
		}
	}
	if (rc == 0 && wl->fw.fw_cnt != i) {
		wiphy_err(wl->wiphy, "%s: invalid fw_cnt=%d\n", __func__,
			wl->fw.fw_cnt);
		rc = -EBADF;
	}
	return rc;
}

/*
 * precondition: perimeter lock has been acquired
 */
bool brcms_rfkill_set_hw_state(struct brcms_info *wl)
	__must_hold(&wl->lock)
{
	bool blocked = brcms_c_check_radio_disabled(wl->wlc);

	spin_unlock_bh(&wl->lock);
	wiphy_rfkill_set_hw_state(wl->pub->ieee_hw->wiphy, blocked);
	if (blocked)
		wiphy_rfkill_start_polling(wl->pub->ieee_hw->wiphy);
	spin_lock_bh(&wl->lock);
	return blocked;
}
