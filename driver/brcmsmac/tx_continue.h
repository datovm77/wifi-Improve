/* SPDX-License-Identifier: ISC */
#ifndef _BRCMS_TX_CONTINUE_H_
#define _BRCMS_TX_CONTINUE_H_

#include <net/mac80211.h>

struct brcms_c_info;
struct brcms_exp_peer;
struct brcms_exp_tx4;

#define BRCMS_CONT_MEMBERS 32
/* D11 (112) + PLCP (6); brcms_cont_prepared checks the ABI at compile time. */
#define BRCMS_CONT_RETRY_PREFIX_LEN 118

enum brcms_cont_origin {
	BRCMS_CONT_NONE,
	BRCMS_CONT_OLD_BATCH,
	BRCMS_CONT_RAW_DRAIN,
};

/* Logical identity only; never a replacement for FIFO/FID/exposure/ticket. */
struct brcms_cont_ref {
	u32 assoc_generation, ba_generation, batch_cookie;
	u8 slot, origin, member;
};

enum brcms_cont_format {
	BRCMS_CONT_EMPTY,
	BRCMS_CONT_RESERVED,
	BRCMS_CONT_PREPARED,
	BRCMS_CONT_SINGLE_READY,
};

enum brcms_cont_stop_state {
	BRCMS_CONT_IDLE,
	BRCMS_CONT_DRAINING,
	BRCMS_CONT_READY,
	BRCMS_CONT_NOTIFIED,
	BRCMS_CONT_ABORTED_WAIT_CORE_TEARDOWN,
};

/* A core STOP obligation outlives tx.submitted and its final report. */
struct brcms_cont_stop {
	u32 assoc_generation, ba_generation, vif_generation;
	u64 native_cutoff; /* continuous: this association accepted before STOP */
	u64 physical_serial;
	unsigned long physical_deadline; /* only the matching CONT publication */
	u8 state, raw_left, raw_ordinal;
	bool reserves_lease;
};

struct brcms_cont_member {
	struct sk_buff *skb; /* identity only after terminal consumption */
	struct ieee80211_tx_rate source_rates[2];
	u32 mpdu_len;
	u16 seq_ctrl, frame_control, header_len, queue_mapping;
	/* Canonical D11/PHY after spacing, before aggregate mutations. */
	u8 retry_template[BRCMS_CONT_RETRY_PREFIX_LEN];
	bool retry_template_valid;
	u8 format;
	/* A retry may already be posted while the previous report is pending.
	 * Terminal members retire only after DMA, CPU and report obligations end.
	 */
	bool ever_posted, posted, report_pending, terminal, cpu_pending;
	unsigned long held_deadline; /* original absolute deadline, never renewed */
};

/* Stack-only publication receipt. Only ref may enter a DMA sidecar.
 * Prepared, consumed and discarded in one wl->lock critical section.
 */
struct brcms_cont_publication {
	struct brcms_cont_ref ref;
	struct brcms_cont_member *member;
};

struct brcms_cont_bank {
	u32 assoc_generation, ba_generation, batch_cookie;
	u32 retiring; /* scan hint only. Never proof of an empty slot. */
	u8 origin, raw_member;
	struct brcms_cont_member members[BRCMS_CONT_MEMBERS];
};

/* All calls hold wl->lock. Reap additionally requires the TXS batch ended. */
int brcms_cont_bank_begin(struct brcms_c_info *wlc, struct brcms_exp_peer *peer);
int brcms_cont_reserve(struct brcms_c_info *wlc, struct sk_buff *skb,
		       unsigned int member);
void brcms_cont_prepared(struct brcms_c_info *wlc, unsigned int member);
void brcms_cont_rollback(struct brcms_c_info *wlc, struct sk_buff *skb,
			unsigned int member);
bool brcms_cont_bank_busy(const struct brcms_exp_peer *peer);
void brcms_cont_reap_bank(struct brcms_c_info *wlc, struct brcms_exp_peer *peer);
bool brcms_cont_cancel_bank(struct brcms_c_info *wlc, struct brcms_exp_peer *peer);
void brcms_cont_note_terminal(struct brcms_c_info *wlc,
			      struct brcms_exp_tx4 *owner, u16 sequence);

int brcms_cont_prepare_publication(struct brcms_c_info *wlc, struct sk_buff *skb,
			       struct ieee80211_sta *sta, u32 cookie, bool ampdu,
			       struct brcms_cont_publication *publication);
bool brcms_cont_posted_valid(struct brcms_c_info *wlc,
			     const struct brcms_cont_ref *ref,
			     const struct sk_buff *skb);
bool brcms_cont_stopped_member(struct brcms_c_info *wlc,
		const struct brcms_cont_ref *ref, struct sk_buff *skb, bool aggregate, bool commit);
void brcms_cont_publish_prevalidated_locked(struct brcms_c_info *wlc,
					    const struct brcms_cont_publication *publication);
void brcms_cont_report_begin(struct brcms_c_info *wlc,
			     const struct brcms_cont_ref *ref, struct sk_buff *skb);
bool brcms_cont_report_valid(struct brcms_c_info *wlc,
			     const struct brcms_cont_ref *ref,
			     const struct sk_buff *skb);
void brcms_cont_report_end(struct brcms_c_info *wlc,
			   const struct brcms_cont_ref *ref, struct sk_buff *skb);

bool brcms_cont_peer_live(struct brcms_c_info *wlc,
			 const struct brcms_cont_ref *ref);
bool brcms_ps_ref_live(struct brcms_c_info *wlc, const struct brcms_cont_ref *ref);
struct brcms_dma_tx_completion;
void brcms_ps_report_queued(struct brcms_c_info *wlc,
		struct brcms_dma_tx_completion *done, unsigned int member);
/* The caller must transfer a known CPU queue/report owner, never infer it
 * from the absence of a DMA descriptor. Conversion waits for report_end. */
int brcms_cont_take_cpu(struct brcms_c_info *wlc,
			const struct brcms_cont_ref *ref, struct sk_buff *skb,
			unsigned long held_deadline);
struct brcms_cont_member *brcms_cont_cpu_member(struct brcms_c_info *wlc,
					       const struct brcms_cont_ref *ref);
int brcms_c_cont_prepare_single(struct brcms_c_info *wlc,
			       const struct brcms_cont_ref *ref);
void brcms_cont_single_built_locked(struct brcms_c_info *wlc, struct brcms_cont_member *member);
struct brcms_cont_member *brcms_cont_single_member(struct brcms_c_info *wlc,
			     const struct brcms_cont_ref *ref, struct sk_buff *skb);
bool brcms_cont_single_complete(struct brcms_c_info *wlc,
				const struct brcms_cont_ref *ref,
				struct sk_buff *skb, bool ack);
bool brcms_cont_draining(struct brcms_c_info *wlc, const struct brcms_exp_tx4 *e);
int brcms_cont_old_ref(struct brcms_c_info *wlc, struct brcms_exp_tx4 *e,
		       struct sk_buff *skb, struct brcms_cont_ref *ref);
int brcms_cont_take_raw(struct brcms_c_info *wlc, struct brcms_exp_peer *peer,
			struct sk_buff *skb, struct brcms_cont_ref *ref);
void brcms_cont_drop_cpu(struct brcms_c_info *wlc, struct brcms_exp_peer *peer);
void brcms_cont_abort_all(struct brcms_c_info *wlc);
int brcms_cont_fail_cpu(struct brcms_c_info *wlc,
			const struct brcms_cont_ref *ref, struct sk_buff *skb);

struct brcms_dma_tx_completion;
int brcms_cont_fail_report(struct brcms_c_info *wlc,
        const struct brcms_cont_ref *ref, struct sk_buff *skb,
        struct brcms_dma_tx_completion *done, unsigned int member);

#endif
