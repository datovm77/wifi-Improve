/* SPDX-License-Identifier: ISC */
#ifndef BRCMS_TXSTATUS_H
#define BRCMS_TXSTATUS_H

#include <linux/types.h>
#include "ps_diag.h"

struct brcms_hardware;
struct tx_status;
struct brcms_info;
struct brcms_c_info;
struct work_struct;
struct sk_buff;
struct ieee80211_sta;

#define TXSBND 8

#define BRCMS_NATIVE_QUEUE_MAX 64
#define BRCMS_NATIVE_PUB_MAX 64
#define BRCMS_NATIVE_READ_MAX 512
#define BRCMS_NATIVE_WINDOW_NS (30ULL * 1000000000ULL)
#define BRCMS_SERVICE_WINDOW_NS (180ULL * 1000000000ULL)

#define BRCMS_RAW_SETUP_MAX 16
#define BRCMS_RAW_DATA_MAX 32
#define BRCMS_RAW_PUB_MAX (BRCMS_RAW_SETUP_MAX + BRCMS_RAW_DATA_MAX)
#define BRCMS_RAW_READ_MAX 512
#define BRCMS_RAW_WINDOW_NS (8ULL * 1000000000ULL)

/* Chosen once before DMA attach; phase changes never change FID policy. */
enum brcms_tx_profile {
	BRCMS_TX_PROFILE_LEGACY,
	BRCMS_TX_PROFILE_RAW,
	BRCMS_TX_PROFILE_WARMUP_RAW,
	BRCMS_TX_PROFILE_SERVICE,
	/* Internal runtime contract; no module selector until P3-P5 are complete. */
	BRCMS_TX_PROFILE_CONTINUOUS,
};

enum brcms_raw_state {
	BRCMS_RAW_PREPARED,
	BRCMS_RAW_ARMED,
	BRCMS_RAW_CLOSING,
	BRCMS_RAW_STOPPED,
	BRCMS_RAW_RETAINED,
	/* Keep the established raw terminal ABI values; compare by predicates. */
	BRCMS_RAW_WARMUP,
	BRCMS_RAW_QUIESCE,
	BRCMS_NATIVE_SERVICE,
	BRCMS_NATIVE_ONLY, /* pre-ARM CONT cancels aggregate admission permanently */
};

enum brcms_raw_reason {
	BRCMS_RAW_NONE,
	BRCMS_RAW_DEADLINE,
	BRCMS_RAW_QUOTA,
	BRCMS_RAW_CAPACITY,
	BRCMS_RAW_ACCESS,
	BRCMS_RAW_PROTOCOL,
	BRCMS_RAW_USER_STOP,
};

struct brcms_raw_pub {
	u64 ns;
	u32 event, group, cookie, generation;
	u16 fifo, descriptor, fid, sequence, slot, frame_control;
	u8 ordinal, count, shape, data;
};

struct brcms_raw_read {
	u64 ns;
	u32 event, value;
	u16 reg;
};

/* Optional records only. No skb ownership, publication credit, FID mode
 * or experiment deadline depends on this allocation. */
struct brcms_txs_observer {
	struct brcms_ps_diag *ps_diag; /* SERVICE only; separately allocated */
	struct brcms_raw_pub native_published[BRCMS_NATIVE_PUB_MAX];
	struct brcms_raw_read native_reads[BRCMS_NATIVE_READ_MAX];
	struct brcms_raw_pub published[BRCMS_RAW_PUB_MAX];
	struct brcms_raw_read reads[BRCMS_RAW_READ_MAX];
};

struct brcms_native_pending {
 struct sk_buff *skb; /* CPU owned: never mapped while in this queue */
 const void *sta; /* identity only; never dereferenced */
 u32 generation;
 u64 enqueue_serial; /* continuous accepted CPU identity; never wraps */
 u16 fifo, slot;
};

/* Allocated once before registration; no hot-path allocation or overwrite.
 * Exported records contain scalars only. Pending/active pointers below are
 * private ownership state and must never be serialized to debugfs. */
/* Bounded experiment policy only; no skb ownership or DMA stop permit. */
struct brcms_tx_lab {
	enum brcms_raw_state state;
	enum brcms_raw_reason reason;
	u64 arm_ns, deadline_ns, close_ns, stopped_ns;
	u64 warm_start_ns, warm_deadline_ns;
	u64 target_select_ns, target_ba_start_ns, target_ba_operational_ns, quiesce_ns;
	u32 target_generation;
	u16 target_slot, target_tid;
	bool target_selected, target_ba_started, target_ba_operational;
	bool target_ba_requested; /* core accepted one request, not BA success */
	u32 event, groups, pub_count, read_count, setup_used, data_used;
	bool initial_more;
	u32 native_pub_count, native_read_count;
	u64 native_read_total;
	bool native_log_truncated; /* both warm logs are one bounded event prefix */
};

/* Mandatory ownership and lifecycle state for the admitted TX profile.
 * The embedded lab controller preserves current bounded admission. */
enum brcms_tx_grant_state {
	BRCMS_GRANT_IDLE,
	BRCMS_GRANT_RESERVED,
	BRCMS_GRANT_POSTED,
	BRCMS_GRANT_REPORT,
	BRCMS_GRANT_DRAINED,
};

enum brcms_tx_grant_kind {
	BRCMS_GRANT_NATIVE,
	BRCMS_GRANT_AGGREGATE,
	BRCMS_GRANT_CONT,
};

/* Immutable publication identity until the full report/reader retires.
 * CPU-held logical batches do not own this physical resource. */
struct brcms_tx_grant {
	u64 serial, batch_cookie;
	unsigned long deadline; /* absolute physical publication timeout */
	u64 native_enqueue_serial; /* zero for non-native or direct internal callers */
	u32 assoc_generation, ba_generation, vif_generation;
	u32 stopped_members; /* exact descriptor ordinals aborted after stop permit */
	u16 slot, tid;
	u8 state, kind, fifo, members, dma_members, report_members;
};

#define BRCMS_CORE_TX_REPORT_MAX 64

enum brcms_core_report_state {
	BRCMS_REPORT_FREE,
	BRCMS_REPORT_RESERVED,
	BRCMS_REPORT_QUEUED,
	BRCMS_REPORT_ACTIVE,
};

/* Scalar association identity; ba_generation 0 is ordinary native traffic. */
struct brcms_core_report_ref {
	u32 assoc_generation, ba_generation, vif_generation;
	u16 slot, tid;
};

struct brcms_core_report_token {
	u64 serial;
	u16 index;
};

struct brcms_core_report_entry {
	/* RESERVED: identity only, caller owns. QUEUED: pool owns CPU skb.
	 * ACTIVE: NULL, core may already have freed/reused the address. */
	struct sk_buff *skb;
	struct brcms_core_report_ref ref;
	u64 serial, order;
	u8 state;
};

struct brcms_core_report_delivery {
	struct sk_buff *skb;
	struct brcms_core_report_ref ref;
	struct brcms_core_report_token token;
};

/* wl->lock. One wiphy-serialized consumer; encoded indices are index + 1. */
struct brcms_core_reports {
	struct brcms_core_report_entry entries[BRCMS_CORE_TX_REPORT_MAX];
	u8 queue[BRCMS_CORE_TX_REPORT_MAX];
	u16 head, queued, reserved, used;
	u8 active, cursor;
	u64 serial, order_serial, last_order;
};

#define BRCMS_CORE_RX_MAX 128
#define BRCMS_CORE_BUDGET 192

struct brcms_core_rx_entry {
	struct sk_buff *skb;
	u64 order;
	u32 vif_generation;
	u32 cc_epoch;
	u8 cc_slot;
};

struct brcms_core_rx {
	struct brcms_core_rx_entry entries[BRCMS_CORE_RX_MAX];
	u16 head, queued;
	u64 active_order, dropped;
	u32 active_vif;
};

enum brcms_core_event {
	BRCMS_CORE_NONE,
	BRCMS_CORE_RX,
	BRCMS_CORE_TX,
};

/* wl->lock, scalar observations only. Never consulted by ownership/admission.
 * Keep the first complete private PS sample; replace incomplete samples.
 * No skb/STA address survives a callback, and counters saturate independently
 * of the authoritative identities. A new module instance starts from zero. */
struct brcms_mechanism_ps {
	u64 serial, physical_serial, report_serial;
	u32 stage, slot, assoc, ba, vif, cookie, origin, member;
	u32 sleeping, sta_live, eosp, ack;
};

struct brcms_mechanism_diag {
	u64 ps_selected, ps_published, ps_replaced;
	struct brcms_mechanism_ps ps;
	u64 stop_reclaimed, stop_serial, stop_exposure;
	u32 stop_fifo, stop_members, stop_bitmap, stop_mismatch;
};

static inline void brcms_mechanism_inc(u64 *counter)
{
	if (*counter != ~(u64)0)
		(*counter)++;
}

struct brcms_tx_runtime {
	bool running; /* continuous runtime only; never inferred from lab.state */
	bool stopping, stop_finished; /* independent of the bounded LAB controller */
	struct brcms_tx_grant grant;
	struct brcms_core_reports reports;
	struct brcms_core_rx rx;
	struct brcms_mechanism_diag mechanism;
	/* Single bounded core producer; active survives unlocked dequeue. */
	u64 pull_serial, pull_active, pull_ps;
	u32 pull_assoc, pull_ba, pull_vif;
	u16 pull_slot, pull_tid;
	bool pull_raw, pull_committing;
	bool native_queue_unknown; /* permanent CPU/grant ownership conflict; retain until reboot */
	struct brcms_tx_lab lab;

	u64 service_published, service_completed;
	u64 service_first_status, service_pairs, service_empty_reads;
	int observation_error, irq_error, stop_error;
	bool stop_started, dma_safe;
	u32 native_inflight;
	u64 native_published_total, native_completed;
	u64 native_enqueue_serial;
	u16 native_head, native_queued;
	u8 schedule_next; /* bounded peer slots plus one native producer */
	bool native_pressure; /* wl->lock; shared CPU queue, independent of txavail */
	bool cont_native_blocked;
	u16 cont_native_prefix; /* queued before STOP, excludes later suffix */
	struct sk_buff *native_active_skb; /* identity only until terminal report */
	struct brcms_native_pending native_pending[BRCMS_NATIVE_QUEUE_MAX];
	struct brcms_txs_observer *observer;
	struct brcms_raw_pub staged[BRCMS_RAW_DATA_MAX]; /* wl->lock scratch, never exported */
};

enum brcms_txs_state {
	BRCMS_TXS_FIRST,
	BRCMS_TXS_BA,
	BRCMS_TXS_HOLD,
};

enum brcms_txs_result {
	BRCMS_TXS_HELD = -1,
	BRCMS_TXS_EMPTY = 0,
	BRCMS_TXS_READY = 1,
};

struct brcms_txs_reader {
	enum brcms_tx_profile profile;
	bool profile_frozen; /* set once before DMA attach, never reset in service */
	enum brcms_txs_state state;
	int error; /* first fault, not a DMA stop result */
	u16 first_fid;
	bool in_batch;
	bool access_bad;
	struct brcms_tx_runtime *runtime;
};

struct brcms_txs_pair {
	u32 s1, s2;
	bool valid;
};

/* All mutating calls hold wl->lock. Only this module reads TXS registers.
 * begin checks access once for the serialized DPC batch on the admitted BCMA
 * topology. Completion still needs its own checked DMA/CD/owner preflight.
 * HOLD survives reset/init; no API here establishes a fresh TXS epoch. */
bool brcms_txs_halted(const struct brcms_hardware *hw);
bool brcms_txs_access_lost(const struct brcms_hardware *hw);
bool brcms_txs_reset_allowed(struct brcms_hardware *hw);
void brcms_txs_pm_close(struct brcms_hardware *hw);
int brcms_txs_hold(struct brcms_hardware *hw, int error, const char *reason);
int brcms_txs_begin(struct brcms_hardware *hw);
int brcms_txs_first(struct brcms_hardware *hw, struct tx_status *txs);
int brcms_txs_ba(struct brcms_hardware *hw, const struct tx_status *first,
		 struct brcms_txs_pair *pair);
void brcms_txs_end(struct brcms_hardware *hw);

int brcms_txs_configure(struct brcms_hardware *hw);
bool brcms_txs_continuous_profile(const struct brcms_hardware *hw);
bool brcms_txs_native_profile(const struct brcms_hardware *hw);
bool brcms_txs_warmup_profile(const struct brcms_hardware *hw);
bool brcms_txs_service_profile(const struct brcms_hardware *hw);
bool brcms_txs_service_active(const struct brcms_hardware *hw);
bool brcms_txs_completion_service(const struct brcms_hardware *hw);
bool brcms_txs_continuous_requested(void);
int brcms_txs_continuous_start(struct brcms_hardware *hw);
bool brcms_txs_native_service(const struct brcms_hardware *hw);
bool brcms_txs_capture_active(const struct brcms_hardware *hw);
bool brcms_txs_raw_closed(const struct brcms_hardware *hw);
bool brcms_txs_publish_allowed(const struct brcms_hardware *hw);
int brcms_txs_publication_check(struct brcms_hardware *hw);
bool brcms_txs_expected_close(const struct brcms_hardware *hw, int error);
int brcms_txs_runtime_prepare(struct brcms_hardware *hw, bool observe);
int brcms_txs_raw_prepare(struct brcms_hardware *hw);
void brcms_txs_raw_free(struct brcms_hardware *hw);
void brcms_txs_raw_close(struct brcms_hardware *hw, enum brcms_raw_reason reason,
			 int error, bool access_bad);
int brcms_txs_raw_commit(struct brcms_hardware *hw,
			 struct brcms_raw_pub *records, unsigned int count);
bool brcms_txs_raw_read(struct brcms_hardware *hw, unsigned int budget);
void brcms_txs_raw_work(struct work_struct *work);
void brcms_txs_raw_stop_sync(struct brcms_info *wl);
int brcms_c_txs_raw_stop(struct brcms_c_info *wlc, int *irq_error);
void brcms_txs_raw_identity(struct brcms_c_info *wlc, const void *sta, u32 cookie,
			    u16 *slot, u32 *generation);
/* wl->lock; target identity is single-use within this capture, not a pointer. */
int brcms_txs_native_target_select(struct brcms_c_info *wlc, u16 slot,
                                 u32 generation, u16 tid);
int brcms_txs_native_stop_ba(struct brcms_c_info *wlc);
bool brcms_txs_native_target_valid(struct brcms_c_info *wlc);
bool brcms_txs_native_target_operational(struct brcms_c_info *wlc);
bool brcms_txs_native_target_ready(struct brcms_c_info *wlc);
int brcms_txs_native_transition(struct brcms_hardware *hw, bool arm);
int brcms_txs_native_control(struct brcms_c_info *wlc, unsigned int command,
                            const u8 *addr, u16 tid);
/* Process context with wiphy mutex held, never with wl->lock held. */
int brcms_txs_native_request_ba(struct brcms_c_info *wlc);

/* All calls hold wl->lock (raw_free runs after joining all callers).
 * The serialized consumer owns one delivery until its callback returns.
 * reserve/release never consume an skb; enqueue success transfers CPU ownership.
 * No helper grants DMA permission or changes ACK/status. Generation 0 in
 * pending means any generation; slot 0xffff means any report. */
bool brcms_core_report_pending(const struct brcms_hardware *hw, u16 slot, u32 generation);
bool brcms_core_native_only(const struct brcms_hardware *hw, u16 slot, u32 assoc, u32 vif);
int brcms_core_report_reserve_many(struct brcms_c_info *wlc,
		const struct brcms_core_report_ref *ref, struct sk_buff *frames[],
		unsigned int count, struct brcms_core_report_token *tokens);
int brcms_core_report_reserve(struct brcms_c_info *wlc,
        const struct brcms_core_report_ref *ref, struct sk_buff *skb,
        struct brcms_core_report_token *token);
int brcms_core_report_release(struct brcms_c_info *wlc, struct brcms_core_report_token *token);
int brcms_core_report_enqueue_physical(struct brcms_c_info *wlc,
		const struct brcms_core_report_token *token, struct sk_buff *skb,
		const struct brcms_core_report_ref *ref);
int brcms_core_report_enqueue(struct brcms_c_info *wlc,
        const struct brcms_core_report_token *token, struct sk_buff *skb);
void brcms_core_report_flush_released(struct brcms_c_info *wlc);
struct ieee80211_sta *brcms_core_report_sta(struct brcms_c_info *wlc,
        const struct brcms_core_report_ref *ref);

/* Read-only exact credit proof, under wl->lock. */
struct brcms_dma_tx_completion;
bool brcms_core_group_owned(const struct brcms_hardware *hw,
        const struct brcms_core_report_ref *ref,
        const struct brcms_dma_tx_completion *done, unsigned int n);
bool brcms_core_report_owned(const struct brcms_hardware *hw,
        const struct brcms_core_report_token *token, const struct sk_buff *skb,
        const struct brcms_core_report_ref *ref, u8 state);
bool brcms_core_group_finished(const struct brcms_hardware *hw,
		const struct brcms_core_report_ref *ref,
		const struct brcms_dma_tx_completion *done);

bool brcms_core_report_skb_owned(const struct brcms_hardware *hw, const struct sk_buff *skb);

/* wl->lock, scalar event identities; RX enqueue consumes unique CPU input. */
bool brcms_core_pending(const struct brcms_hardware *hw);
void brcms_core_rx_enqueue(struct brcms_c_info *wlc, struct sk_buff *skb, u8 slot);
/* Stack-local to one drain. After the callback only scalar receipts survive.
 * No field can authorize skipping a ledger check on a later lock acquisition. */
struct brcms_core_delivery {
	struct brcms_core_report_delivery tx;
	struct brcms_core_rx_entry rx;
	u32 flags;
	bool sta_live, receive, tx_released;
};

bool brcms_ps_report_returned(struct brcms_info *wl, u64 serial, bool live, u32 flags);
int brcms_core_step(struct brcms_c_info *wlc, struct brcms_core_delivery *d,
		    enum brcms_core_event previous, bool closing, bool more);

#endif
