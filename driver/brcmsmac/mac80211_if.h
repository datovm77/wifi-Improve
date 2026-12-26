/*
 * Copyright (c) 2010 Broadcom Corporation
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

#ifndef _BRCM_MAC80211_IF_H_
#define _BRCM_MAC80211_IF_H_

#include <linux/timer.h>
#include <linux/interrupt.h>
#include <linux/workqueue.h>
#include <linux/leds.h>
#include <net/cfg80211.h>

#include "ucode_loader.h"
#include "led.h"
#include "scb.h"
#include "tx_continue.h"
#include "burst.h"

struct ieee80211_tx_info;
/*
 * Starting index for 5G rates in the
 * legacy rate table.
 */
#define BRCMS_LEGACY_5G_RATE_OFFSET	4

/* softmac ioctl definitions */
#define BRCMS_SET_SHORTSLOT_OVERRIDE		146

struct brcms_timer {
	struct delayed_work dly_wrk;
	struct brcms_info *wl;
	void (*fn) (void *);	/* function called upon expiration */
	void *arg;		/* fixed argument provided to called function */
	uint ms;
	bool periodic;
	bool set;		/* indicates if timer is active */
	struct brcms_timer *next;	/* for freeing on unload */
#ifdef DEBUG
	char *name;		/* Description of the timer */
#endif
};

struct brcms_if {
	uint subunit;		/* WDS/BSS unit */
	struct pci_dev *pci_dev;
};

#define MAX_FW_IMAGES		4
struct brcms_firmware {
	u32 fw_cnt;
	const struct firmware *fw_bin[MAX_FW_IMAGES];
	const struct firmware *fw_hdr[MAX_FW_IMAGES];
	u32 hdr_num_entries[MAX_FW_IMAGES];
};

/* A batch can contain up to BRCMS_EXP_TX16_BATCH MPDUs.
 * pending[] owns only raw, never-DMA-submitted skbs. wl->lock guards all.
 */
#define BRCMS_EXP_TX16_LIMIT 64
/* Leave four raw-ring slots for frames already dispatched before BE stop. */
#define BRCMS_STREAM_RAW_HIGH 60
#define BRCMS_STREAM_RAW_LOW 32
#define BRCMS_EXP_TX16_BATCH 32
#define BRCMS_EXP_STREAM_BUDGET 1048576
#define BRCMS_EXP_MAX_OWNED (BRCMS_EXP_TX16_LIMIT + BRCMS_EXP_TX16_BATCH)
/* A deferred start owns no frame, credit, callback pointer or key.
 * Generation checks precede every asynchronous handoff to mac80211.
 */
struct brcms_ba_start {
	unsigned long expires;
	u32 assoc, ba, vif;
};

struct brcms_exp_tx4 {
 struct brcms_ba_start start;
 u8 tid; /* Immutable diagnostic selection: ordinary BE=0 or legacy probe=3. */
 struct ieee80211_sta *sta;
 struct sk_buff *pending[BRCMS_EXP_TX16_LIMIT];
 u64 large_slots; /* only [raw_head, raw_head + n_pending) is live */
 struct sk_buff *sleep_retry[BRCMS_EXP_TX16_BATCH];
 /* CPU-owned held retries, FIFO order under wl->lock. */
 u8 sleep_fifo[BRCMS_EXP_TX16_BATCH], sleep_head, n_sleep_retry;
 bool ps_sleeping;
 unsigned long wake_deadline;
 u32 ps_entries, sleep_deferred, sleep_resumed;
 /* Diagnostic only; all updates are under wl->lock. */
 u32 awake_notifies, ps_drain_blocks, wake_gate_hits, wake_due_runs;
 u32 held_retry_peak, held_overflows, invariant_failures;
 u32 wake_attempts, wake_dma_denied, wake_calls;
 u32 lowwater_still_stopped, txstatus_wake_attempts;
 u32 bar_txstatus, bar_tx_acked, bar_tx_failed;
 u32 batch_terminal_timeouts, batch_timeouts_with_held;
 unsigned long max_queue_block_ticks;
 unsigned long collect_deadline, completion_deadline, session_deadline;
 unsigned long queue_deadline, queue_stop_started, blocked_jiffies;
 u32 accepted, posted, next_batch, ack_total, retries;
 unsigned long next_report;
 u32 last_mcs;
 u32 groups[BRCMS_EXP_TX16_BATCH + 1], stops, high_water, ba_missing, failed, terminal_total, bars;
 u16 ssn, buf_size;
 u8 density, factor, n_pending, inflight;
 u8 raw_head, raw_tail, slot;
 u16 batch_ssn;
 u32 cookie, owner_generation, orphan_dma_pending, orphan_dma_terminal;
 u64 owner_block_since_ns;
 unsigned long held_deadline, sleep_cutoff;
 struct scb *scb;
 bool quiescing;
 u32 completed, acked;
 bool started, operational, submitted, poisoned, retired, backpressure;
};

#define BRCMS_STREAM_PEERS 32
/* Per-association host RX BA bookkeeping only. Not a firmware BA context.
 * Protected by wl->lock; no STA dereference from RX DPC.
 */
struct brcms_rxba_peer {
 struct ieee80211_sta *sta;
 u32 generation;
 u16 ssn, buf_size;
 u8 mac[ETH_ALEN];
 bool active; /* TID0 only */
};

/* Stack-only scalar identity; RCU/BH cover dequeue and skb handling. */
struct brcms_pull_token {
	u64 serial, ps_generation;
	u32 assoc_generation, ba_generation, vif_generation;
	u16 slot, tid;
	bool raw;
};

struct brcms_exp_peer {
 struct brcms_exp_tx4 tx;
 struct brcms_pack pack;
 u32 ba_generation; /* per-association BA identity, outside tx reset */
 u64 ps_generation; /* sleep/awake identity, outside BA reset; never wraps */
 /* One PS-Poll service period. No borrowed core pointer crosses a worker. */
 struct {
  struct brcms_cont_ref ref;
  u64 serial, native_serial, physical_serial, report_serial, fence;
  u32 assoc_generation, ba_generation, vif_generation;
  unsigned long deadline;
  u16 tids, tim;
  u8 phase; /* 0 idle, 1 request, 2 private CPU, 3 posted, 4 empty EOSP */
  bool more, pulling, waiting;
 } ps;
 struct brcms_cont_bank cont_bank;
 struct brcms_cont_stop cont_stop;
 struct scb scb;
 struct brcms_rxba_peer rxba; /* outside tx: TX BA STOP must not erase RX */
 bool used, detached;
 bool authorized; /* mac80211 STA state, protected by wl->lock */
 bool sgi40_eligible; /* current TX BA generation, wl->lock */
 bool sgi40_multi_claim_consumed; /* one claim per STA association */
 u32 sgi40_generation; /* wl->lock */
 /* Daily-UX adaptive rate & BAR backoff tracking under wl->lock. */
 u32 ux_prev_terminal, ux_prev_ack, ux_prev_retries, ux_prev_bar_failed;
 u32 ux_win_samples, ux_win_bad, ux_win_mcs15, ux_win_sgi;
 unsigned long ux_mcs15_backoff_until;
 unsigned long ux_sgi_backoff_until;
 bool ux_mcs15_used_in_batch;
 bool ux_sgi_used_in_batch;
};

struct brcms_info {
	struct brcms_pub *pub;		/* pointer to public wlc state */
	struct brcms_c_info *wlc;	/* pointer to private common data */
	u32 magic;

	int irq;

	spinlock_t lock;	/* per-device perimeter lock */
	spinlock_t isr_lock;	/* per-device ISR synchronization lock */

	/* tx flush */
	wait_queue_head_t tx_flush_wq;

	/* timer related fields */
	atomic_t callbacks;	/* # outstanding callback functions */
	struct brcms_timer *timers;	/* timer cleanup queue */

	struct tasklet_struct tasklet;	/* dpc tasklet */
	bool resched;		/* dpc needs to be and is rescheduled */
	struct brcms_firmware fw;
	struct wiphy *wiphy;
	struct brcms_ucode ucode;
	/* Only for the opt-in 36+40 path; protected by wl->lock. */
	bool experimental_ht40_active;
	bool experimental_ht40_enabled;
	bool mute_tx;
	bool experimental_43224_regdb;
	struct ieee80211_channel experimental_2g_channels[14];
	struct ieee80211_channel experimental_5g_channels[2];
	bool experimental_tx4_enabled;
	struct brcms_exp_tx4 exp_tx4; /* device defaults/counters, no peer ownership */
	struct brcms_exp_peer *stream_peers, *stream_build_peer;
	/* wl->lock; authoritative identity, never reset with diagnostics or slots. */
	u32 stream_assoc_generation[BRCMS_STREAM_PEERS];
	/* Reclaimed CPU skbs with untrusted identity; never an ACK or DMA free. */
	struct sk_buff_head stream_quarantine;
	struct work_struct stream_drain;
	struct wiphy_work cont_notify;
	struct wiphy_delayed_work ba_work;
	struct brcms_pack_radio pack_radio;
	u64 ba_waits, ba_ready, ba_expired;
	struct work_struct core_relay;
	struct wiphy_work core_work;
	u8 wake_mask, wake_first, producers;
	bool wake_deferred;
	bool core_initialized, core_closed, core_rx_closed, core_running;
	struct work_struct pull_relay; /* never join under the wiphy mutex */
	struct wiphy_work pull_work; /* sole bounded core producer */
	bool pull_initialized, pull_closed, pull_running, pull_resched;
	bool pull_stream_enqueued;
	u8 pull_next_ac;
	u32 cont_vif_generation;
	bool cont_notify_initialized;
	struct delayed_work stream_watchdog;
	struct delayed_work txs_raw_deadline;
	u32 stream_cookie;
	u8 stream_rr;
	/* wl->lock: one past the highest slot ever assigned in this pool.
	 * Holes and detached owners stay in range. Not a live station count. */
	u8 stream_span;
	bool stream_fault, stream_stopping, tearing_down;
	bool sgi40_claim_consumed; /* never re-claim after BA STOP/STA remove */
	bool stream_raw_be_blocked; /* wl->lock, hysteresis across live peers */
	/* Independent RX BA probe state. All accesses under wl->lock. */
	struct ieee80211_sta *rxba_sta;
	u32 rxba_generation;
	u16 rxba_tids;
	u8 rxba_slot;
	bool rxba_claimed; /* one association for this module lifetime */
	struct brcms_led radio_led;
	struct led_classdev led_dev;
};

/* RX diagnostics: caller holds wl->lock and supplies validated header. */
void brcms_rxba_note(struct brcms_c_info *wlc, struct ieee80211_hdr *hdr,
                     struct d11rxhdr *rxh);

/* Caller holds wl->lock (TX status/DPC paths already do). */
void brcms_exp_tx4_poison(struct brcms_c_info *wlc, const char *reason);
void brcms_exp_tx4_note(struct brcms_c_info *wlc, struct brcms_exp_tx4 *e,
			u16 seq, bool ack,
			bool terminal);

/* wl->lock: read cookie before any status union clear; no STA dereference. */
struct brcms_exp_tx4 *brcms_exp_owner(struct brcms_c_info *wlc,
                                    struct ieee80211_tx_info *ti,
                                    bool allow_quiescing);
bool brcms_exp_owner_matches(struct brcms_c_info *wlc,
                             struct brcms_exp_tx4 *e, struct sk_buff *skb);
bool brcms_exp_aggregate_member(struct brcms_c_info *wlc,
                                struct brcms_exp_tx4 *e, struct sk_buff *skb,
                                unsigned int ordinal, u32 *seen, u8 fifo);
void brcms_exp_quarantine(struct brcms_c_info *wlc, struct sk_buff *skb,
                          const char *reason);
void brcms_exp_bar_status(struct brcms_c_info *wlc,
                         struct ieee80211_tx_info *ti, bool acked);
void brcms_exp_tx4_orphan_mark(struct brcms_c_info *wlc,
                             struct ieee80211_tx_info *ti);
bool brcms_exp_tx4_orphan_terminal(struct brcms_c_info *wlc, struct sk_buff *skb,
				   struct brcms_dma_tx_completion *done);
void brcms_exp_stream_wake(struct brcms_c_info *wlc, u16 queue);
void brcms_c_stream_be_flow(struct brcms_c_info *wlc);
void brcms_c_native_queue_flow(struct brcms_c_info *wlc);
void brcms_stream_reap_quiesced(struct brcms_c_info *wlc);
/* wl->lock; deferred native progress, never recursive publication. */
void brcms_native_schedule(struct brcms_c_info *wlc);
void brcms_pull_schedule(struct brcms_c_info *wlc);
void brcms_core_schedule(struct brcms_c_info *wlc);
struct brcms_native_pending;
int brcms_native_lease_allows(struct brcms_c_info *wlc,
                             const struct brcms_native_pending *entry);
bool brcms_native_queue_blocked(struct brcms_c_info *wlc);
bool brcms_stream_raw_be_pressure(struct brcms_c_info *wlc);
bool brcms_sgi40_tx_allowed(struct brcms_c_info *wlc, struct scb *scb,
                            struct sk_buff *skb, bool peer40);
bool brcms_sgi40_mcs15_allowed(struct brcms_c_info *wlc,
                               struct sk_buff *skb,
                               bool sgi40_entitled);
bool brcms_exp_stream_defer_retry(struct brcms_c_info *wlc,
                                  struct brcms_exp_tx4 *e,
                                  struct sk_buff *p, u8 fifo);
int brcms_c_ampdu_resume_sleep_retry(struct brcms_c_info *wlc, struct sk_buff *p,
				     u8 fifo, struct scb *scb);

/* wl->lock; peer/raw/held/CONT/quarantine ownership, not the native CPU queue. */
bool brcms_stream_skb_conflict(struct brcms_c_info *wlc, const struct sk_buff *skb);

/* wl->lock; release only after NULL or the returned skb has a definite owner.
 * slot 0xffff means no STA for reserve, any transaction for pending;
 * pending generation 0 means any generation of that slot. */
int brcms_pull_reserve(struct brcms_info *wl, u16 slot, u16 tid, bool raw,
                      struct brcms_pull_token *token);
int brcms_pull_commit(struct brcms_info *wl, const struct brcms_pull_token *token);
int brcms_pull_release(struct brcms_info *wl, struct brcms_pull_token *token);
bool brcms_pull_pending(struct brcms_c_info *wlc, u16 slot, u32 generation);
unsigned int brcms_pull_native_reserved(struct brcms_hardware *hw);
unsigned int brcms_pull_raw_reserved(struct brcms_info *wl, const struct brcms_exp_tx4 *e);

/* misc callbacks */
void brcms_quiesce_callbacks(struct brcms_info *wl);
struct brcms_start_ctx;
int brcms_init(struct brcms_info *wl, struct brcms_start_ctx *start);
/* Process context; drops/reacquires wl->lock while joining closed callbacks. */
void brcms_start_abort_join(struct brcms_info *wl);
uint brcms_reset(struct brcms_info *wl, int *error);
void brcms_intrson(struct brcms_info *wl);
u32 brcms_intrsoff(struct brcms_info *wl);
void brcms_intrsrestore(struct brcms_info *wl, u32 macintmask);
int brcms_up(struct brcms_info *wl);
void brcms_down(struct brcms_info *wl);
void brcms_txflowcontrol(struct brcms_info *wl, struct brcms_if *wlif,
			 bool state, int prio);
bool brcms_rfkill_set_hw_state(struct brcms_info *wl);

/* timer functions */
struct brcms_timer *brcms_init_timer(struct brcms_info *wl,
				     void (*fn) (void *arg), void *arg,
				     const char *name);
void brcms_free_timer(struct brcms_timer *timer);
void brcms_add_timer(struct brcms_timer *timer, uint ms, int periodic);
bool brcms_del_timer(struct brcms_timer *timer);
void brcms_dpc(struct tasklet_struct *t);
void brcms_timer(struct brcms_timer *t);
void brcms_fatal_error(struct brcms_info *wl);

#endif				/* _BRCM_MAC80211_IF_H_ */
