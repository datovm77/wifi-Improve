// SPDX-License-Identifier: ISC
#include <linux/bcma/bcma.h>
#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/hash.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <net/mac80211.h>
#include "pub.h"
#include "main.h"
#include "mac80211_if.h"
#include "dma_fence.h"
#include "dma.h"
#include "txstatus.h"
#include "debug.h"

static bool brcms_core_report_ref_valid(const struct brcms_core_report_ref *ref)
{
	return ref && ref->vif_generation && ref->tid <= IEEE80211_NUM_TIDS &&
		(!ref->ba_generation || ref->tid < IEEE80211_NUM_TIDS) &&
		(ref->slot == 0xffff ? !ref->assoc_generation && !ref->ba_generation :
		 ref->slot < BRCMS_STREAM_PEERS && ref->assoc_generation);
}

/* Bounded read-only audit. A query never repairs an ambiguous owner. */
static bool brcms_core_reports_valid(const struct brcms_core_reports *q)
{
	unsigned int i, reserved = 0, queued = 0, active = 0;
	u64 seen = 0, previous = q->last_order;
	if (q->head >= BRCMS_CORE_TX_REPORT_MAX || q->cursor >= BRCMS_CORE_TX_REPORT_MAX ||
	    q->last_order > q->order_serial ||
	    q->used > BRCMS_CORE_TX_REPORT_MAX || q->queued > q->used ||
	    q->reserved > q->used || q->active > BRCMS_CORE_TX_REPORT_MAX ||
	    q->used != q->queued + q->reserved + !!q->active)
		return false;
	/* The inactive part of the FIFO is all zero, including across wrap.
	 * A nonzero byte there is an invalid ledger even if all counts agree. */
	{
		unsigned int tail = (q->head + q->queued) % BRCMS_CORE_TX_REPORT_MAX;
		unsigned int unused = BRCMS_CORE_TX_REPORT_MAX - q->queued;
		unsigned int first = min_t(unsigned int, unused, BRCMS_CORE_TX_REPORT_MAX - tail);

		if ((first && memchr_inv(q->queue + tail, 0, first)) ||
		    (unused > first && memchr_inv(q->queue, 0, unused - first)))
			return false;
	}
	for (i = 0; i < q->queued; i++) {
		unsigned int encoded = q->queue[(q->head + i) % BRCMS_CORE_TX_REPORT_MAX];
		if (!encoded || encoded > BRCMS_CORE_TX_REPORT_MAX ||
		    (seen & (1ULL << (encoded - 1))) ||
		    q->entries[encoded - 1].state != BRCMS_REPORT_QUEUED)
			return false;
		if (!q->entries[encoded - 1].order || q->entries[encoded - 1].order <= previous)
			return false;
		previous = q->entries[encoded - 1].order;
		seen |= 1ULL << (encoded - 1);
	}
	for (i = 0; i < BRCMS_CORE_TX_REPORT_MAX; i++) {
		const struct brcms_core_report_entry *e = &q->entries[i];
		if (e->state == BRCMS_REPORT_FREE) {
			if (((unsigned long)e->skb | e->serial | e->order |
			     e->ref.assoc_generation | e->ref.ba_generation |
			     e->ref.vif_generation | e->ref.slot | e->ref.tid) != 0)
				return false;
			continue;
		}
		if (!e->serial || e->serial > q->serial || !brcms_core_report_ref_valid(&e->ref) ||
		    (e->state == BRCMS_REPORT_RESERVED ? e->order != 0 :
		     !e->order || e->order > q->order_serial))
			return false;
		switch (e->state) {
		case BRCMS_REPORT_RESERVED:
			if (!e->skb)
				return false;
			reserved++;
			break;
		case BRCMS_REPORT_QUEUED:
			if (!e->skb || !(seen & (1ULL << i)))
				return false;
			queued++;
			break;
		case BRCMS_REPORT_ACTIVE:
			if (e->skb || q->active != i + 1 || e->order != q->last_order)
				return false;
			active++;
			break;
		default:
			return false;
		}
	}
	return reserved == q->reserved && queued == q->queued && active == !!q->active;
}

/* Validate only ownership fields. Independent accumulators let the CPU
 * check multiple entries without testing padding or branching per word. */
static bool brcms_core_rx_empty(const struct brcms_core_rx_entry *entries,
				unsigned int count)
{
	while (count) {
		unsigned int i, n = min_t(unsigned int, count, 4);
		unsigned long pointers = 0;
		u64 orders = 0;
		u32 generations = 0;
		u8 slots = 0;

		for (i = 0; i < n; i++) {
			pointers |= (unsigned long)entries[i].skb;
			orders |= entries[i].order;
			generations |= entries[i].vif_generation | entries[i].cc_epoch;
			slots |= entries[i].cc_slot;
		}
		if (pointers | orders | generations | slots)
			return false;
		entries += n;
		count -= n;
	}
	return true;
}

static bool brcms_core_rx_valid(const struct brcms_tx_runtime *r)
{
	const struct brcms_core_rx *q = &r->rx;
	u64 previous = r->reports.last_order;
	unsigned int i, tail, unused, first;
	if (q->head >= BRCMS_CORE_RX_MAX || q->queued + !!q->active_order > BRCMS_CORE_RX_MAX ||
	    (q->active_order && (r->reports.active || q->active_order != r->reports.last_order)) ||
	    !!q->active_order != !!q->active_vif || q->active_order > r->reports.order_serial)
		return false;
	for (i = 0; i < q->queued; i++) {
		const struct brcms_core_rx_entry *e = &q->entries[(q->head + i) % BRCMS_CORE_RX_MAX];

		if (!e->skb || !e->vif_generation || !e->order ||
		    e->order <= previous || e->order > r->reports.order_serial)
			return false;
		previous = e->order;
	}
	tail = (q->head + q->queued) % BRCMS_CORE_RX_MAX;
	unused = BRCMS_CORE_RX_MAX - q->queued;
	first = min_t(unsigned int, unused, BRCMS_CORE_RX_MAX - tail);
	return brcms_core_rx_empty(&q->entries[tail], first) &&
		brcms_core_rx_empty(q->entries, unused - first);
}

/* Called under wl->lock immediately after both ledgers have been checked.
 * FREE and ACTIVE TX slots hold no skb. RX slots outside the checked
 * occupied span are empty; count every live reference, including RESERVED. */
static unsigned int brcms_core_skb_refs(const struct brcms_tx_runtime *r,
		const struct sk_buff *skb)
{
	unsigned int i, found = 0;

	if (r->reports.used)
		for (i = 0; i < BRCMS_CORE_TX_REPORT_MAX; i++)
			found += r->reports.entries[i].skb == skb;
	for (i = 0; i < r->rx.queued; i++)
		found += r->rx.entries[(r->rx.head + i) % BRCMS_CORE_RX_MAX].skb == skb;
	return found;
}

static int brcms_core_report_fault(struct brcms_c_info *wlc, const char *why)
{
	if (wlc->hw->txs.runtime)
		wlc->hw->txs.runtime->native_queue_unknown = true;
	brcms_txs_hold(wlc->hw, -EPROTO, why);
	return -EPROTO;
}

/* RESERVED still belongs to its caller/DMA path. Only QUEUED is a second
 * CPU owner. ACTIVE deliberately retains no potentially recycled address. */
bool brcms_core_report_skb_owned(const struct brcms_hardware *hw, const struct sk_buff *skb)
{
	const struct brcms_tx_runtime *r = hw->txs.runtime;
	unsigned int i;
	if (!brcms_txs_continuous_profile(hw) || !r)
		return false;
	if (r->native_queue_unknown || (!brcms_core_reports_valid(&r->reports) || !brcms_core_rx_valid(r)))
		return true;
	for (i = 0; i < BRCMS_CORE_TX_REPORT_MAX; i++)
		if (r->reports.entries[i].state == BRCMS_REPORT_QUEUED && r->reports.entries[i].skb == skb)
			return true;
	for (i = 0; i < BRCMS_CORE_RX_MAX; i++)
		if (r->rx.entries[i].skb == skb)
			return true;
	return false;
}

/* A native report does not name a BA generation. Only that class can
 * survive allocation of the next BA identity, never the actual ADDBA.
 * All of these reports must retire before we signal driver readiness.
 */
bool brcms_core_native_only(const struct brcms_hardware *hw, u16 slot, u32 assoc, u32 vif)
{
	const struct brcms_tx_runtime *r = hw->txs.runtime;
	unsigned int i;

	lockdep_assert_held(&hw->wlc->wl->lock);
	if (!r || !assoc || !vif || slot >= BRCMS_STREAM_PEERS ||
	    r->native_queue_unknown || !brcms_core_reports_valid(&r->reports) ||
	    !brcms_core_rx_valid(r))
		return false;
	for (i = 0; i < BRCMS_CORE_TX_REPORT_MAX; i++) {
		const struct brcms_core_report_entry *e = &r->reports.entries[i];

		if (e->state != BRCMS_REPORT_FREE && e->ref.slot == slot &&
		    (e->ref.ba_generation || e->ref.assoc_generation != assoc ||
		     e->ref.vif_generation != vif))
			return false;
	}
	return true;
}

bool brcms_core_report_pending(const struct brcms_hardware *hw, u16 slot, u32 generation)
{
	const struct brcms_tx_runtime *r = hw->txs.runtime;
	unsigned int i;
	if (!brcms_txs_continuous_profile(hw) || !r)
		return false;
	if (!brcms_core_reports_valid(&r->reports) || !brcms_core_rx_valid(r))
		return true;
	if (slot == 0xffff)
		return r->reports.used != 0;
	for (i = 0; i < BRCMS_CORE_TX_REPORT_MAX; i++) {
		const struct brcms_core_report_entry *e = &r->reports.entries[i];
		if (e->state != BRCMS_REPORT_FREE && e->ref.slot == slot &&
		    (!generation || e->ref.assoc_generation == generation))
			return true;
	}
	return false;
}

/* Index candidates, not the live ledger. This scratch directory cannot
 * survive an unlock, and no address is dereferenced. Bucket collisions
 * always take an exact pointer comparison. Index + 1 reserves zero for
 * the empty chain. A repeated candidate fails at the later occurrence,
 * so all error paths retain precisely the original credit prefix.
 */
struct brcms_candidates {
	u8 head[64];
	u8 next[BRCMS_FID_MAX_MEMBERS];
};

static u32 brcms_aliases(const struct brcms_candidates *index,
			 struct sk_buff *const *frames, const struct sk_buff *skb)
{
	u32 matches = 0;
	u8 link;

	if (!skb)
		return 0;
	link = index->head[hash_ptr(skb, 6)];
	while (link) {
		if (frames[link - 1] == skb)
			matches |= BIT(link - 1);
		link = index->next[link - 1];
	}
	return matches;
}

static u32 brcms_batch_conflicts(const struct brcms_tx_runtime *r,
				 struct sk_buff *const *frames, unsigned int count)
{
	struct brcms_candidates index = {};
	const struct brcms_core_reports *q = &r->reports;
	u32 mask = 0;
	unsigned int i;

	BUILD_BUG_ON(BRCMS_FID_MAX_MEMBERS > 32);
	for (i = 0; i < count; i++) {
		unsigned int bucket = hash_ptr(frames[i], 6);

		if (index.head[bucket] && brcms_aliases(&index, frames, frames[i]))
			mask |= BIT(i);
		index.next[i] = index.head[bucket];
		index.head[bucket] = i + 1;
	}
	if (q->used)
		for (i = 0; i < BRCMS_CORE_TX_REPORT_MAX; i++)
			mask |= brcms_aliases(&index, frames, q->entries[i].skb);
	for (i = 0; i < r->rx.queued; i++) {
		unsigned int n = (r->rx.head + i) % BRCMS_CORE_RX_MAX;

		mask |= brcms_aliases(&index, frames, r->rx.entries[n].skb);
	}
	return mask;
}

/* Credit is not permission to publish. Known CPU cleanup may reserve while
 * the hardware is held/stopped; physical callers must check their own gate. */
int brcms_core_report_reserve_many(struct brcms_c_info *wlc,
		const struct brcms_core_report_ref *ref, struct sk_buff *frames[],
		unsigned int count, struct brcms_core_report_token *tokens)
{
	struct brcms_tx_runtime *r = wlc->hw->txs.runtime;
	unsigned int member;
	bool indexed = false;
	u32 conflicts = 0;

	lockdep_assert_held(&wlc->wl->lock);
	if (!tokens)
		return brcms_core_report_fault(wlc, "core report token already owned");
	if (!frames || !count || count > BRCMS_FID_MAX_MEMBERS)
		return -EINVAL;
	for (member = 0; member < count; member++) {
		struct brcms_core_report_token *token = &tokens[member];
		struct sk_buff *skb = frames[member];
		struct brcms_core_reports *q;
		unsigned int i, index = BRCMS_CORE_TX_REPORT_MAX;

		if (token->serial)
			return brcms_core_report_fault(wlc, "core report token already owned");
		if (!brcms_txs_continuous_profile(wlc->hw) || !r)
			return -ESHUTDOWN;
		q = &r->reports;
		/* Reservation neither calls out nor drops the perimeter. Receive
		 * scheduling policy cannot affect this proof. Only FREE -> RESERVED
		 * and cursor/serial updates are possible until the final audit.
		 */
		if (r->native_queue_unknown ||
		    ((!member || !wlc->cc.adaptive || (wlc->cc.scalar && !indexed)) &&
		     (!brcms_core_reports_valid(q) || !brcms_core_rx_valid(r))))
			return brcms_core_report_fault(wlc, "core report ledger invalid");
		if (!skb || !brcms_core_report_ref_valid(ref))
			return -EINVAL;
		if (!member && count >= 16 && wlc->cc.adaptive) {
			conflicts = brcms_batch_conflicts(r, frames, count);
			indexed = true;
		}
		if (indexed ? (conflicts & BIT(member)) : brcms_core_skb_refs(r, skb))
			return brcms_core_report_fault(wlc, "core reservation aliases queued RX/TX");
		if (q->used == BRCMS_CORE_TX_REPORT_MAX)
			return -EAGAIN;
		for (i = 0; i < BRCMS_CORE_TX_REPORT_MAX; i++) {
			unsigned int n = (q->cursor + i) % BRCMS_CORE_TX_REPORT_MAX;
			/* The same lock still protects the full alias check above. */
			if (q->entries[n].state == BRCMS_REPORT_FREE) {
				index = n;
				break;
			}
		}
		if (index == BRCMS_CORE_TX_REPORT_MAX)
			return -EAGAIN;
		if (q->serial == ~(u64)0)
			return brcms_core_report_fault(wlc, "core report serial exhausted");
		q->entries[index] = (struct brcms_core_report_entry){.skb = skb, .ref = *ref,
			.serial = ++q->serial, .state = BRCMS_REPORT_RESERVED};
		q->reserved++; q->used++;
		q->cursor = (index + 1) % BRCMS_CORE_TX_REPORT_MAX;
		*token = (struct brcms_core_report_token){.serial = q->serial, .index = index};
	}
	if (indexed && (!brcms_core_reports_valid(&r->reports) || !brcms_core_rx_valid(r)))
		return brcms_core_report_fault(wlc, "core report ledger invalid");
	return 0;
}

int brcms_core_report_reserve(struct brcms_c_info *wlc,
		const struct brcms_core_report_ref *ref, struct sk_buff *skb,
		struct brcms_core_report_token *token)
{
	return brcms_core_report_reserve_many(wlc, ref, &skb, 1, token);
}

static bool brcms_core_report_matches(const struct brcms_core_reports *q,
		const struct brcms_core_report_token *token, u8 state)
{
	return token && token->serial && token->index < BRCMS_CORE_TX_REPORT_MAX &&
		q->entries[token->index].serial == token->serial &&
		q->entries[token->index].state == state;
}

static bool cc_report_member(const struct brcms_hardware *hw,
        const struct brcms_core_report_token *token, const struct sk_buff *skb,
        const struct brcms_core_report_ref *ref, u8 state)
{
	const struct brcms_tx_runtime *r = hw->txs.runtime;
	const struct brcms_core_report_entry *e;
	if (!ref || !skb ||
	    (state != BRCMS_REPORT_RESERVED && state != BRCMS_REPORT_QUEUED) ||
	    !brcms_core_report_matches(&r->reports, token, state))
		return false;
	e = &r->reports.entries[token->index];
	return e->skb == skb && e->ref.slot == ref->slot && e->ref.tid == ref->tid &&
		e->ref.assoc_generation == ref->assoc_generation &&
		e->ref.ba_generation == ref->ba_generation && e->ref.vif_generation == ref->vif_generation;
}

bool brcms_core_report_owned(const struct brcms_hardware *hw,
        const struct brcms_core_report_token *token, const struct sk_buff *skb,
        const struct brcms_core_report_ref *ref, u8 state)
{
	const struct brcms_tx_runtime *r = hw->txs.runtime;
	if (!brcms_txs_continuous_profile(hw) || !r || r->native_queue_unknown ||
	    (!brcms_core_reports_valid(&r->reports) || !brcms_core_rx_valid(r)))
		return false;
	return cc_report_member(hw, token, skb, ref, state);
}

bool brcms_core_group_owned(const struct brcms_hardware *hw,
        const struct brcms_core_report_ref *ref,
        const struct brcms_dma_tx_completion *done, unsigned int n)
{
	const struct brcms_tx_runtime *r = hw->txs.runtime;
	unsigned int i;
	lockdep_assert_held(&hw->wlc->wl->lock);
	if (!done || !n || n > BRCMS_FID_MAX_MEMBERS || !brcms_txs_continuous_profile(hw) || !r || r->native_queue_unknown ||
	    (!brcms_core_reports_valid(&r->reports) || !brcms_core_rx_valid(r)))
		return false;
	for (i = 0; i < n; i++)
		if (!cc_report_member(hw, &done->reports[i], done->frames[i], ref,
				      BRCMS_REPORT_RESERVED))
			return false;
	return true;
}

bool brcms_core_group_finished(const struct brcms_hardware *hw,
		const struct brcms_core_report_ref *ref,
		const struct brcms_dma_tx_completion *done)
{
	const struct brcms_tx_runtime *r = hw->txs.runtime;
	unsigned int i;
	bool batch = hw->wlc->cc.adaptive;
	u32 all;

	lockdep_assert_held(&hw->wlc->wl->lock);
	if (!brcms_txs_continuous_profile(hw) || !r || r->native_queue_unknown ||
	    !ref || !done || !done->count || done->count > BRCMS_FID_MAX_MEMBERS)
		return false;
	all = done->count == 32 ? U32_MAX : BIT(done->count) - 1;
	if ((done->reports_queued | done->reports_released) != all ||
	    (done->reports_queued & done->reports_released))
		return false;
	/* All member lookups are read-only under the same lock. */
	for (i = 0; i < done->count; i++) {
		const struct brcms_core_report_token *token = &done->reports[i];

		if ((!i || !batch) &&
		    (!brcms_core_reports_valid(&r->reports) || !brcms_core_rx_valid(r)))
			return false;
		if (done->reports_queued & BIT(i)) {
			if (!cc_report_member(hw, token, done->frames[i], ref,
					      BRCMS_REPORT_QUEUED))
				return false;
		} else if (!token->serial || token->serial > r->reports.serial ||
			   token->index >= BRCMS_CORE_TX_REPORT_MAX ||
			   r->reports.entries[token->index].serial == token->serial) {
			return false;
		}
	}
	return true;
}

static void brcms_core_report_released(struct brcms_c_info *wlc)
{
	brcms_stream_reap_quiesced(wlc);
	brcms_native_schedule(wlc);
	brcms_pull_schedule(wlc);
	wake_up(&wlc->wl->tx_flush_wq);
}

int brcms_core_report_release(struct brcms_c_info *wlc, struct brcms_core_report_token *token)
{
	struct brcms_tx_runtime *r = wlc->hw->txs.runtime;
	struct brcms_core_reports *q;
	lockdep_assert_held(&wlc->wl->lock);
	if (!brcms_txs_continuous_profile(wlc->hw) || !r || r->native_queue_unknown ||
	    (!brcms_core_reports_valid(&r->reports) || !brcms_core_rx_valid(r)) ||
	    !brcms_core_report_matches(&r->reports, token, BRCMS_REPORT_RESERVED))
		return brcms_core_report_fault(wlc, "core report reservation release mismatch");
	q = &r->reports;
	memset(&q->entries[token->index], 0, sizeof(q->entries[token->index]));
	q->reserved--; q->used--;
	token->serial = 0;
	brcms_core_report_released(wlc);
	return 0;
}

/* Both callers validated the RESERVED entry under wl->lock. No callback
 * or unlock may separate that validation from this transition. */
static int brcms_core_report_queue_reserved(struct brcms_c_info *wlc,
		const struct brcms_core_report_token *token)
{
	struct brcms_core_reports *q = &wlc->hw->txs.runtime->reports;

	lockdep_assert_held(&wlc->wl->lock);
	if (q->order_serial == ~(u64)0)
		return brcms_core_report_fault(wlc, "core event order exhausted");
	q->entries[token->index].order = ++q->order_serial;
	q->queue[(q->head + q->queued) % BRCMS_CORE_TX_REPORT_MAX] = token->index + 1;
	q->entries[token->index].state = BRCMS_REPORT_QUEUED;
	q->reserved--; q->queued++;
	brcms_core_schedule(wlc);
	return 0;
}

int brcms_core_report_enqueue(struct brcms_c_info *wlc,
		const struct brcms_core_report_token *token, struct sk_buff *skb)
{
	struct brcms_tx_runtime *r = wlc->hw->txs.runtime;
	lockdep_assert_held(&wlc->wl->lock);
	if (!brcms_txs_continuous_profile(wlc->hw) || !r || r->native_queue_unknown ||
	    (!brcms_core_reports_valid(&r->reports) || !brcms_core_rx_valid(r)) ||
	    !brcms_core_report_matches(&r->reports, token, BRCMS_REPORT_RESERVED) ||
	    r->reports.entries[token->index].skb != skb)
		return brcms_core_report_fault(wlc, "core report CPU enqueue mismatch");
	return brcms_core_report_queue_reserved(wlc, token);
}

int brcms_core_report_enqueue_physical(struct brcms_c_info *wlc,
		const struct brcms_core_report_token *token, struct sk_buff *skb,
		const struct brcms_core_report_ref *ref)
{
	lockdep_assert_held(&wlc->wl->lock);
	if (!brcms_core_report_owned(wlc->hw, token, skb, ref, BRCMS_REPORT_RESERVED))
		return -ESTALE;
	return brcms_core_report_queue_reserved(wlc, token);
}

/* Private to the checked head selector. Both locks remain held. */
static int brcms_core_report_take_audited(struct brcms_c_info *wlc, struct brcms_core_report_delivery *delivery)
{
	struct brcms_tx_runtime *r = wlc->hw->txs.runtime;
	struct brcms_core_reports *q;
	struct brcms_core_report_entry *e;
	unsigned int index;
	lockdep_assert_held(&wlc->wl->lock);
	lockdep_assert_wiphy(wlc->wl->wiphy);
	if (!brcms_txs_continuous_profile(wlc->hw) || !r || r->native_queue_unknown ||
	    !delivery || delivery->skb || delivery->token.serial)
		return brcms_core_report_fault(wlc, "core report delivery state invalid");
	q = &r->reports;
	if (!q->queued || q->active || r->rx.active_order || wlc->hw->txs.in_batch)
		return -EAGAIN;
	index = q->queue[q->head] - 1;
	e = &q->entries[index];
	if (r->rx.queued && r->rx.entries[r->rx.head].order <= e->order)
		return brcms_core_report_fault(wlc, "TX take bypassed an earlier RX event");
	*delivery = (struct brcms_core_report_delivery){.skb = e->skb, .ref = e->ref,
		.token = {.serial = e->serial, .index = index}};
	q->queue[q->head] = 0;
	q->head = (q->head + 1) % BRCMS_CORE_TX_REPORT_MAX;
	q->queued--; q->active = index + 1;
	q->last_order = e->order;
	e->state = BRCMS_REPORT_ACTIVE;
	e->skb = NULL; /* No retained address after transferring to the consumer. */
	return 0;
}

static int brcms_core_tx_complete(struct brcms_c_info *wlc,
		const struct brcms_core_report_token *token)
{
	struct brcms_tx_runtime *r = wlc->hw->txs.runtime;
	struct brcms_core_reports *q;
	lockdep_assert_held(&wlc->wl->lock);
	lockdep_assert_wiphy(wlc->wl->wiphy);
	if (!brcms_txs_continuous_profile(wlc->hw) || !r || r->native_queue_unknown ||
	    (!brcms_core_reports_valid(&r->reports) || !brcms_core_rx_valid(r)) ||
	    !brcms_core_report_matches(&r->reports, token, BRCMS_REPORT_ACTIVE))
		return brcms_core_report_fault(wlc, "core report completion token mismatch");
	q = &r->reports;
	memset(&q->entries[token->index], 0, sizeof(q->entries[token->index]));
	q->active = 0; q->used--;
	return 0;
}

void brcms_core_report_flush_released(struct brcms_c_info *wlc)
{
	lockdep_assert_held(&wlc->wl->lock);
	lockdep_assert_wiphy(wlc->wl->wiphy);
	brcms_core_report_released(wlc);
}

struct ieee80211_sta *brcms_core_report_sta(struct brcms_c_info *wlc,
		const struct brcms_core_report_ref *ref)
{
	struct brcms_info *wl = wlc->wl;
	struct brcms_exp_peer *p;
	lockdep_assert_held(&wl->lock);
	lockdep_assert_wiphy(wl->wiphy);
	if (!brcms_txs_continuous_profile(wlc->hw) || !brcms_core_report_ref_valid(ref) ||
	    ref->slot == 0xffff || !wl->stream_peers || !wlc->vif ||
	    wlc->vif->type != NL80211_IFTYPE_AP || ref->vif_generation != wl->cont_vif_generation)
		return NULL;
	p = &wl->stream_peers[ref->slot];
	if (!p->used || p->detached || !p->tx.sta || p->tx.slot != ref->slot ||
	    p->tx.scb != &p->scb || wl->stream_assoc_generation[ref->slot] != ref->assoc_generation ||
	    (ref->ba_generation && ref->ba_generation != p->ba_generation))
		return NULL;
	/* Status/control frames do not require data authorization or live BA. */
	return p->tx.sta;
}

bool brcms_core_pending(const struct brcms_hardware *hw)
{
	const struct brcms_tx_runtime *r = hw->txs.runtime;
	if (!brcms_txs_continuous_profile(hw) || !r)
		return false;
	/* The wildcard query already validates both ledgers under this lock. */
	return brcms_core_report_pending(hw, 0xffff, 0) ||
		r->rx.queued || r->rx.active_order;
}

/* Every unique incoming CPU RX skb is consumed or queued. Ambiguous aliases
 * are retained without adding a second owner. No streaming DMA data here. */
void brcms_core_rx_enqueue(struct brcms_c_info *wlc, struct sk_buff *skb, u8 slot)
{
	struct brcms_info *wl = wlc->wl;
	struct brcms_tx_runtime *r = wlc->hw->txs.runtime;
	struct brcms_core_rx *q;
	struct brcms_core_rx_entry *e;
	lockdep_assert_held(&wl->lock);
	if (!brcms_txs_continuous_profile(wlc->hw)) {
		ieee80211_rx_irqsafe(wlc->pub->ieee_hw, skb);
		return;
	}
	if (!r || !skb) {
		brcms_core_report_fault(wlc, "RX without runtime or CPU object");
		return;
	}
	q = &r->rx;
	if (r->native_queue_unknown || !brcms_core_reports_valid(&r->reports) ||
	    !brcms_core_rx_valid(r) || brcms_core_skb_refs(r, skb)) {
		brcms_core_report_fault(wlc, "RX queue ownership conflict");
		return;
	}
	if (!wl->core_initialized || wl->core_closed || wl->core_rx_closed ||
	    wl->tearing_down || wl->stream_stopping || !wl->pub->up ||
	    !wlc->vif || !wl->cont_vif_generation || brcms_txs_halted(wlc->hw) ||
	    q->queued + !!q->active_order == BRCMS_CORE_RX_MAX) {
		q->dropped++;
		brcmu_pkt_buf_free_skb(skb);
		return;
	}
	if (r->reports.order_serial == ~(u64)0) {
		brcms_core_report_fault(wlc, "core event order exhausted");
		q->dropped++;
		brcmu_pkt_buf_free_skb(skb); /* unique incoming CPU object */
		return;
	}
	e = &q->entries[(q->head + q->queued) % BRCMS_CORE_RX_MAX];
	*e = (struct brcms_core_rx_entry){.skb = skb, .cc_slot = slot, .cc_epoch = slot == 0x80 ? 0 : wlc->cc.used,
		.order = ++r->reports.order_serial, .vif_generation = wl->cont_vif_generation};
	q->queued++;
	brcms_core_schedule(wlc);
}

static int brcms_core_rx_complete(struct brcms_c_info *wlc, u64 order, u32 vif_generation)
{
	struct brcms_tx_runtime *r = wlc->hw->txs.runtime;
	lockdep_assert_held(&wlc->wl->lock);
	lockdep_assert_wiphy(wlc->wl->wiphy);
	if (!r || r->native_queue_unknown || !brcms_core_reports_valid(&r->reports) ||
	    !brcms_core_rx_valid(r) || !order || r->rx.active_order != order ||
	    r->rx.active_vif != vif_generation)
		return brcms_core_report_fault(wlc, "RX completion lost active event");
	r->rx.active_order = 0;
	r->rx.active_vif = 0;
	return 0;
}

/* Both FIFO heads share one enqueue order. Later RX cannot starve an older
 * TX report, and already-collected RX cannot be overtaken by later TX. */
static int brcms_core_next_audited(struct brcms_c_info *wlc,
		struct brcms_core_report_delivery *tx, struct brcms_core_rx_entry *rx)
{
	struct brcms_tx_runtime *r = wlc->hw->txs.runtime;
	struct brcms_core_report_entry *e = NULL;
	struct brcms_core_rx_entry *received = NULL;
	lockdep_assert_held(&wlc->wl->lock);
	lockdep_assert_wiphy(wlc->wl->wiphy);
	if (!tx || !rx || tx->skb || tx->token.serial || rx->skb || rx->order)
		return brcms_core_report_fault(wlc, "core event queue invalid");
	if (wlc->hw->txs.in_batch || r->reports.active || r->rx.active_order)
		return BRCMS_CORE_NONE;
	if (r->reports.queued)
		e = &r->reports.entries[r->reports.queue[r->reports.head] - 1];
	if (r->rx.queued)
		received = &r->rx.entries[r->rx.head];
	if (!e && !received)
		return BRCMS_CORE_NONE;
	if (e && received && e->order == received->order)
		return brcms_core_report_fault(wlc, "duplicate core event order");
	if (received && (!e || received->order < e->order)) {
		if (brcms_core_skb_refs(r, received->skb) != 1)
			return brcms_core_report_fault(wlc, "RX head has another owner");
		*rx = *received;
		memset(received, 0, sizeof(*received));
		r->rx.head = (r->rx.head + 1) % BRCMS_CORE_RX_MAX;
		r->rx.queued--;
		r->rx.active_order = rx->order;
		r->reports.last_order = rx->order;
		r->rx.active_vif = rx->vif_generation;
		return BRCMS_CORE_RX;
	}
	/* An interface must drain its reports before invalidation. Unlike a
 * stale STA, stale vif/control completion is not safely re-attributable. */
	if (!wlc->vif || wlc->vif->type != NL80211_IFTYPE_AP ||
	    e->ref.vif_generation != wlc->wl->cont_vif_generation ||
	    brcms_core_skb_refs(r, e->skb) != 1)
		return brcms_core_report_fault(wlc, "TX report lost interface or unique owner");
	/* Both ledgers were audited above; only read-only head/alias checks
	 * followed while wl and wiphy remained held. */
	return brcms_core_report_take_audited(wlc, tx) ? -EPROTO : BRCMS_CORE_TX;
}

/* Always audit after reacquiring wl->lock. Completing an ACTIVE event only
 * clears its identity and (for TX) decrements used. This preserves both
 * checked ledgers. Recheck after side effects, never across a callback. */
int brcms_core_step(struct brcms_c_info *wlc, struct brcms_core_delivery *d,
		    enum brcms_core_event previous, bool closing, bool more)
{
	struct brcms_tx_runtime *r = wlc->hw->txs.runtime;
	bool checked = false;
	int error;

	lockdep_assert_held(&wlc->wl->lock);
	lockdep_assert_wiphy(wlc->wl->wiphy);
	if (previous == BRCMS_CORE_TX) {
		error = brcms_core_tx_complete(wlc, &d->tx.token);
		if (error)
			return error;
		d->tx_released = true;
		checked = !brcms_ps_report_returned(wlc->wl, d->tx.token.serial,
						   d->sta_live, d->flags);
		d->tx = (struct brcms_core_report_delivery){0};
	} else if (previous == BRCMS_CORE_RX) {
		error = brcms_core_rx_complete(wlc, d->rx.order, d->rx.vif_generation);
		if (error)
			return error;
		if (d->receive && wlc->cc.quarantine)
			brcms_cc_rx_done(wlc, d->rx.cc_epoch, d->rx.cc_slot);
		else
			checked = true;
		d->rx = (struct brcms_core_rx_entry){0};
	} else if (previous != BRCMS_CORE_NONE) {
		return brcms_core_report_fault(wlc, "invalid core delivery kind");
	}
	if (!more)
		return BRCMS_CORE_NONE;
	if (!closing) {
		if (r && r->native_queued)
			checked = false;
		error = dma_native_ps_handoff(wlc->hw);
		if (error < 0)
			return error;
		if (error)
			checked = false;
	}
	if (!r || r->native_queue_unknown ||
	    ((!checked || closing || wlc->wl->core_closed || !wlc->cc.adaptive || wlc->cc.scalar) &&
	     (!brcms_core_reports_valid(&r->reports) || !brcms_core_rx_valid(r))))
		return brcms_core_report_fault(wlc, "core event queue invalid");
	return brcms_core_next_audited(wlc, &d->tx, &d->rx);
}

static bool raw_requested;
static bool warmup_requested;
static bool service_requested;
static bool continuous_requested;
module_param_named(experimental_43224_continuous, continuous_requested, bool, 0444);
MODULE_PARM_DESC(experimental_43224_continuous, "Explicit fixed continuous TXQ/PS profile; no LAB deadline or target selection; cold reload after stop");
module_param_named(experimental_43224_native_service, service_requested, bool, 0444);
MODULE_PARM_DESC(experimental_43224_native_service, "One 30s native warmup then bounded 180s single-owner native-FID completion service");
module_param_named(experimental_43224_native_warmup_raw, warmup_requested, bool, 0444);
MODULE_PARM_DESC(experimental_43224_native_warmup_raw, "One native 30s/64pub warmup, explicit target BA and drain, then one raw 8s window; no ordinary service");
module_param_named(experimental_43224_txs_raw, raw_requested, bool, 0444);
MODULE_PARM_DESC(experimental_43224_txs_raw, "One-shot 8s native-FID TXS raw capture; no TX completion");

int brcms_txs_configure(struct brcms_hardware *hw)
{
	if (!brcms_txs_continuous_requested())
		return -EINVAL;
	if (hw->txs.profile_frozen)
		return brcms_txs_continuous_profile(hw) ? 0 : -EPROTO;
	hw->txs.profile = BRCMS_TX_PROFILE_CONTINUOUS;
	hw->txs.profile_frozen = true;
	return 0;
}

bool brcms_txs_continuous_profile(const struct brcms_hardware *hw)
{
	return hw->txs.profile_frozen && hw->txs.profile == BRCMS_TX_PROFILE_CONTINUOUS;
}

bool brcms_txs_native_profile(const struct brcms_hardware *hw)
{
	return brcms_txs_continuous_profile(hw);
}

bool brcms_txs_warmup_profile(const struct brcms_hardware *hw)
{
	return false;
}

bool brcms_txs_service_profile(const struct brcms_hardware *hw)
{
	return false;
}





bool brcms_txs_service_active(const struct brcms_hardware *hw)
{
	return brcms_txs_continuous_profile(hw) && hw->txs.runtime &&
		!brcms_txs_halted(hw) && hw->txs.runtime->running;
}

bool brcms_txs_completion_service(const struct brcms_hardware *hw)
{
	return brcms_txs_service_active(hw);
}

bool brcms_txs_continuous_requested(void)
{
	return continuous_requested && !raw_requested && !warmup_requested && !service_requested;
}



bool brcms_txs_native_service(const struct brcms_hardware *hw)
{
	return false;
}

bool brcms_txs_raw_closed(const struct brcms_hardware *hw)
{
	return false;
}

bool brcms_txs_capture_active(const struct brcms_hardware *hw)
{
	return false;
}

bool brcms_txs_publish_allowed(const struct brcms_hardware *hw)
{
	return brcms_txs_service_active(hw) && !hw->txs.runtime->native_queue_unknown &&
		!hw->wlc->wl->core_closed;
}

/* Caller holds wl->lock. These helpers never grant a DMA stop permit.
 * -ESHUTDOWN means this caller still owns its unpublished frames. Do not
 * infer an expected close merely from wall time after a real submit error. */
bool brcms_txs_expected_close(const struct brcms_hardware *hw, int error)
{
	return false;
}

int brcms_txs_publication_check(struct brcms_hardware *hw)
{
	if (!brcms_txs_continuous_profile(hw) || !hw->txs.runtime || brcms_txs_halted(hw))
		return -EIO;
	return brcms_txs_publish_allowed(hw) ? 0 : -ESHUTDOWN;
}

int brcms_txs_runtime_prepare(struct brcms_hardware *hw, bool observe)
{
	struct brcms_tx_runtime *r;
	int error = brcms_txs_configure(hw);
	if (error)
		return error;
	if (!brcms_txs_native_profile(hw))
		return 0;
	if (hw->txs.runtime)
		return -EALREADY;
	r = kzalloc(sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;
	if (observe) {
		r->observer = kzalloc(sizeof(*r->observer), GFP_KERNEL);
		if (!r->observer) {
			kfree(r);
			return -ENOMEM;
		}
		if (brcms_txs_service_profile(hw) || brcms_txs_continuous_profile(hw)) {
			r->observer->ps_diag = kzalloc(sizeof(*r->observer->ps_diag), GFP_KERNEL);
			if (!r->observer->ps_diag) {
				kfree(r->observer);
				kfree(r);
				return -ENOMEM;
			}
		}
	}
	/* Publish the fully prepared ownership/controller object once. */
	hw->txs.runtime = r;
	return 0;
}

int brcms_txs_raw_prepare(struct brcms_hardware *hw)
{
	return brcms_txs_runtime_prepare(hw, true);
}

void brcms_txs_raw_free(struct brcms_hardware *hw)
{
	/* Caller has removed debugfs and joined the independent close work. */
	if (brcms_txs_continuous_profile(hw) && hw->txs.runtime &&
	    (hw->txs.runtime->grant.state != BRCMS_GRANT_IDLE || hw->txs.runtime->pull_active ||
	     brcms_core_pending(hw)))
		hw->txs.runtime->native_queue_unknown = true;
	dma_native_pending_purge(hw);
	if (hw->txs.runtime && hw->txs.runtime->observer) {
		kfree(hw->txs.runtime->observer->ps_diag);
		kfree(hw->txs.runtime->observer);
		hw->txs.runtime->observer = NULL;
	}
	if (hw->txs.runtime && hw->txs.runtime->native_queue_unknown) {
		/* Joined callbacks cannot revisit this detached identity-only record. */
		pr_err("brcmsmac: retained native CPU queue after ownership conflict\n");
		return;
	}
	kfree(hw->txs.runtime);
	hw->txs.runtime = NULL;
}

bool brcms_txs_halted(const struct brcms_hardware *hw)
{
	return READ_ONCE(hw->txs.state) == BRCMS_TXS_HOLD;
}

bool brcms_txs_access_lost(const struct brcms_hardware *hw)
{
	return READ_ONCE(hw->txs.access_bad);
}

bool brcms_txs_reset_allowed(struct brcms_hardware *hw)
{
 if ((!hw->txs.runtime || !hw->txs.runtime->native_queue_unknown) &&
     !brcms_txs_halted(hw) &&
     (!brcms_txs_continuous_profile(hw) || !hw->txs.runtime ||
      (!hw->txs.runtime->running && !hw->txs.runtime->stopping && !hw->txs.runtime->stop_started &&
       hw->txs.runtime->grant.state == BRCMS_GRANT_IDLE)) &&
     (!hw->txs.runtime || hw->txs.runtime->lab.state == BRCMS_RAW_PREPARED))
  return true;
 brcms_txs_hold(hw, -EPROTO, "reset would replace an active TXS lifecycle");
 return false;
}

void brcms_txs_pm_close(struct brcms_hardware *hw)
{
 if (brcms_txs_capture_active(hw) || (brcms_txs_continuous_profile(hw) &&
     hw->txs.runtime && hw->txs.runtime->running))
  brcms_txs_raw_close(hw, BRCMS_RAW_ACCESS, -EHOSTDOWN, true);
}

static void brcms_txs_mask_irq(struct brcms_hardware *hw, int error)
{
	struct brcms_info *wl = hw->wlc->wl;
	unsigned long flags;
	bool accessible = false;

	/* Protocol faults can happen in TX publication, outside DPC. Close the
	 * physical TXS interrupt then, rather than waiting for a later intrson.
	 * Known access errors never trigger another attempt at ordinary MMIO. */
	if ((error == -EPROTO || error == -ETIMEDOUT) && hw->clk &&
	    !hw->dma_error && !hw->dma_pm_blocked && !hw->start_abort_error)
		accessible = !brcms_dma_access_begin(hw->d11core);
	spin_lock_irqsave(&wl->isr_lock, flags);
	if (hw->txs.access_bad) {
		hw->wlc->macintmask = 0;
		hw->wlc->macintstatus = 0;
		wl->resched = false;
	} else {
		hw->wlc->macintmask &= ~MI_TFS;
	}
	if (accessible)
		bcma_write32(hw->d11core, D11REGOFFS(macintmask), hw->wlc->macintmask);
	spin_unlock_irqrestore(&wl->isr_lock, flags);
}

int brcms_txs_hold(struct brcms_hardware *hw, int error, const char *reason)
{
	if (hw->txs.runtime && !brcms_txs_continuous_profile(hw)) {
		if (!brcms_txs_halted(hw))
			brcms_err(hw->d11core, "TXS first HOLD error=%d reason=%s\n", error, reason);
		brcms_txs_raw_close(hw, BRCMS_RAW_PROTOCOL, error,
				   error != -EPROTO && error != -ETIMEDOUT);
		return BRCMS_TXS_HELD;
	}
	if (hw->txs.runtime && brcms_txs_continuous_profile(hw))
		hw->txs.runtime->running = false;
	if (!brcms_txs_halted(hw)) {
		hw->txs.error = error ? error : -EPROTO;
		WRITE_ONCE(hw->txs.access_bad,
			   hw->txs.error != -EPROTO && hw->txs.error != -ETIMEDOUT);
		WRITE_ONCE(hw->txs.state, BRCMS_TXS_HOLD);
		brcms_txs_mask_irq(hw, hw->txs.error);
		ieee80211_stop_queues(hw->wlc->pub->ieee_hw);
		brcms_exp_tx4_poison(hw->wlc, reason);
	}
	if (brcms_txs_continuous_profile(hw) && hw->txs.runtime)
		brcms_txs_raw_close(hw, BRCMS_RAW_PROTOCOL, hw->txs.error, hw->txs.access_bad);
	return BRCMS_TXS_HELD;
}

int brcms_txs_begin(struct brcms_hardware *hw)
{
	int error;
	if (hw->txs.runtime && !brcms_txs_completion_service(hw))
		return brcms_txs_hold(hw, -EPROTO, "service reader in raw mode");

	if (brcms_txs_halted(hw))
		return BRCMS_TXS_HELD;
	if (hw->txs.in_batch || hw->txs.state != BRCMS_TXS_FIRST)
		return brcms_txs_hold(hw, -EPROTO, "TXS batch reentry/unfinished pair");
	if (hw->dma_error || hw->dma_pm_blocked || hw->start_abort_error)
		return brcms_txs_hold(hw, -EIO, "TXS access while lifecycle closed");
	error = brcms_dma_access_begin(hw->d11core);
	if (error)
		return brcms_txs_hold(hw, error, "TXS checked access failed");
	hw->txs.in_batch = true;
	return 0;
}

static u32 brcms_txs_raw_word(struct brcms_hardware *hw, u16 reg);
static bool brcms_txs_raw_live(struct brcms_hardware *hw);

int brcms_txs_first(struct brcms_hardware *hw, struct tx_status *txs)
{
	u32 s1, s2;
	u16 fifo;
	bool native = brcms_txs_native_service(hw);

	memset(txs, 0, sizeof(*txs));
	if (brcms_txs_halted(hw))
		return BRCMS_TXS_HELD;
	if (!hw->txs.in_batch || hw->txs.state != BRCMS_TXS_FIRST)
		return brcms_txs_hold(hw, -EPROTO, "TXS first requested during pair");
 if (native) {
  if (!brcms_txs_raw_live(hw))
   return BRCMS_TXS_HELD;
  if (hw->txs.runtime->lab.native_read_total > ~(u64)0 - 2)
   return brcms_txs_hold(hw, -EOVERFLOW, "native read counter exhausted");
  if (hw->txs.runtime->lab.native_read_count > BRCMS_NATIVE_READ_MAX - 2) {
   if (!brcms_txs_service_profile(hw)) {
    brcms_txs_raw_close(hw, BRCMS_RAW_CAPACITY, -ENOSPC, false);
    return BRCMS_TXS_HELD;
   }
   hw->txs.runtime->lab.native_log_truncated = true;
  }
 }
 s1 = native ? brcms_txs_raw_word(hw, D11REGOFFS(frmtxstatus)) :
      bcma_read32(hw->d11core, D11REGOFFS(frmtxstatus));
	if (s1 == U32_MAX)
		return brcms_txs_hold(hw, -ENODEV, "TXS inaccessible first word");
	if (!(s1 & TXS_V)) {
		if (brcms_txs_service_active(hw))
			hw->txs.runtime->service_empty_reads++;
		return BRCMS_TXS_EMPTY;
	}
	if (brcms_txs_service_active(hw))
		hw->txs.runtime->service_first_status++;
	fifo = ((s1 & TXS_FID_MASK) >> TXS_FID_SHIFT) & TXFID_QUEUE_MASK;
	if (fifo >= NFIFO || !hw->di[fifo])
		return brcms_txs_hold(hw, -EPROTO, "TXS unconfigured FIFO");
 if (native && !brcms_txs_raw_live(hw))
  return BRCMS_TXS_HELD;
 s2 = native ? brcms_txs_raw_word(hw, D11REGOFFS(frmtxstatus2)) :
      bcma_read32(hw->d11core, D11REGOFFS(frmtxstatus2));
	txs->status = s1 & TXS_STATUS_MASK;
	txs->frameid = (s1 & TXS_FID_MASK) >> TXS_FID_SHIFT;
	txs->sequence = s2 & TXS_SEQ_MASK;
	txs->phyerr = (s2 & TXS_PTX_MASK) >> TXS_PTX_SHIFT;
	if (native && (txs->status & TX_STATUS_AMPDU))
		return brcms_txs_hold(hw, -EPROTO, "AMPDU status during native service");
	if ((txs->status & (TX_STATUS_AMPDU | TX_STATUS_ACK_RCV)) ==
	    (TX_STATUS_AMPDU | TX_STATUS_ACK_RCV)) {
		if (!(txs->status & TX_STATUS_INTERMEDIATE))
			return brcms_txs_hold(hw, -EPROTO, "TXS AMPDU ACK first shape");
		hw->txs.first_fid = txs->frameid;
		hw->txs.state = BRCMS_TXS_BA;
	}
	return BRCMS_TXS_READY;
}

int brcms_txs_ba(struct brcms_hardware *hw, const struct tx_status *first,
		 struct brcms_txs_pair *pair)
{
	u32 s1 = 0;
	unsigned int i;

	memset(pair, 0, sizeof(*pair));
	if (brcms_txs_halted(hw))
		return BRCMS_TXS_HELD;
	if (!hw->txs.in_batch || hw->txs.state != BRCMS_TXS_BA ||
	    hw->txs.first_fid != first->frameid)
		return brcms_txs_hold(hw, -EPROTO, "TXS continuation without first");
	/* Preserve the existing bounded wait. A timeout does not resynchronize
	 * the stream: it permanently closes service until a proven new epoch. */
	for (i = 0; i <= 10; i++) {
		s1 = bcma_read32(hw->d11core, D11REGOFFS(frmtxstatus));
		if (s1 == U32_MAX)
			return brcms_txs_hold(hw, -ENODEV, "TXS inaccessible continuation");
		if (s1 & TXS_V)
			break;
		udelay(1);
	}
	if (!(s1 & TXS_V))
		return brcms_txs_hold(hw, -ETIMEDOUT, "TXS missing continuation");
	if ((s1 & TX_STATUS_INTERMEDIATE) || !(s1 & TX_STATUS_AMPDU))
		return brcms_txs_hold(hw, -EPROTO, "TXS continuation shape");
	pair->s1 = s1;
	/* All-one bitmap data is legal; do not reinterpret it as an access
	 * error or another FID. This still relies on the target pair grammar. */
	pair->s2 = bcma_read32(hw->d11core, D11REGOFFS(frmtxstatus2));
	pair->valid = true;
	if (brcms_txs_service_active(hw))
		hw->txs.runtime->service_pairs++;
	hw->txs.state = BRCMS_TXS_FIRST;
	return BRCMS_TXS_READY;
}

void brcms_txs_end(struct brcms_hardware *hw)
{
	if (hw->txs.state == BRCMS_TXS_BA)
		brcms_txs_hold(hw, -EPROTO, "TXS batch ended with pending continuation");
	hw->txs.in_batch = false;
	dma_tx_grant_retire(hw);
	brcms_core_schedule(hw->wlc);
}

/* Called only after the real .start committed up in the bounded lab mode. */
int brcms_txs_continuous_start(struct brcms_hardware *hw)
{
	struct brcms_tx_runtime *r = hw->txs.runtime;
	struct tx_status initial;
	int result;
	if (!brcms_txs_continuous_profile(hw) || !r || r->running || r->stopping ||
	    r->stop_started || r->stop_finished || r->native_queue_unknown ||
	    r->grant.state != BRCMS_GRANT_IDLE || r->pull_active || brcms_core_pending(hw) ||
	    r->native_queued || hw->txs.in_batch || hw->txs.state != BRCMS_TXS_FIRST ||
	    hw->dma_error || hw->dma_pm_blocked || hw->start_abort_error ||
	    !hw->wlc->pub->up || !hw->up)
		return -EBUSY;
	/* Core publication gate remains closed during this exact initial read. */
	r->running = true;
	result = brcms_txs_begin(hw);
	if (!result) {
		result = brcms_txs_first(hw, &initial);
		if (result == BRCMS_TXS_READY)
			brcms_txs_hold(hw, -EPROTO, "unowned initial continuous TXS");
		brcms_txs_end(hw);
	}
	if (result != BRCMS_TXS_EMPTY || brcms_txs_halted(hw)) {
		r->running = false;
		return -EIO;
	}
	return 0;
}

/* Process-context control under wl->lock, never from TX_OPERATIONAL. The
 * mac80211 BA state becomes operational only after that callback returns. */
int brcms_txs_native_transition(struct brcms_hardware *hw, bool arm)
{
	return -EOPNOTSUPP;
}

void brcms_txs_raw_close(struct brcms_hardware *hw, enum brcms_raw_reason reason,
			 int error, bool access_bad)
{
	struct brcms_tx_runtime *r = hw->txs.runtime;

	if (!brcms_txs_continuous_profile(hw))
		return;
	if (!r || r->stopping || r->stop_finished)
		return;
	r->running = false;
	r->stopping = true;
	r->observation_error = error;
	/* Normal close does not turn into a protocol fault. Existing HOLD,
	 * access loss and UNKNOWN are never cleared by successful stopping. */
	if (access_bad)
		WRITE_ONCE(hw->txs.access_bad, true);
	hw->wlc->wl->pull_closed = true;
	hw->wlc->wl->core_rx_closed = true;
	hw->wlc->wl->stream_stopping = true;
	ieee80211_stop_queues(hw->wlc->pub->ieee_hw);
	brcms_txs_mask_irq(hw, access_bad ? -EIO : -EPROTO);
	mod_delayed_work(system_wq, &hw->wlc->wl->txs_raw_deadline, 0);
}

static bool brcms_txs_raw_live(struct brcms_hardware *hw)
{
	struct brcms_tx_runtime *r = hw->txs.runtime;

	if (brcms_txs_continuous_profile(hw))
		return brcms_txs_publish_allowed(hw);
	if (!brcms_txs_capture_active(hw))
		return false;
	if (ktime_get_ns() >= r->lab.deadline_ns) {
		brcms_txs_raw_close(hw, BRCMS_RAW_DEADLINE, 0, false);
		return false;
	}
	return true;
}

int brcms_txs_raw_commit(struct brcms_hardware *hw,
			 struct brcms_raw_pub *records, unsigned int count)
{
	struct brcms_tx_runtime *r = hw->txs.runtime;

	if (!brcms_txs_continuous_profile(hw) || !r)
		return -EIO;
	if (!brcms_txs_publish_allowed(hw))
		return -ESHUTDOWN;
	if (!count || count > BRCMS_RAW_DATA_MAX) {
		brcms_txs_raw_close(hw, BRCMS_RAW_PROTOCOL, -EINVAL, false);
		return -EINVAL;
	}
	r->service_published += count;
	return 0;
}

static u32 brcms_txs_raw_word(struct brcms_hardware *hw, u16 reg)
{
	struct brcms_tx_runtime *r = hw->txs.runtime;
	struct brcms_raw_read *entry = NULL;
	u32 value = bcma_read32(hw->d11core, reg);
	u32 event;
	u64 ns;

	if (brcms_txs_native_service(hw)) {
		r->lab.native_read_total++;
		if (r->lab.native_log_truncated)
			return value;
		if (r->observer)
			entry = &r->observer->native_reads[r->lab.native_read_count];
		r->lab.native_read_count++;
	} else {
		if (r->observer)
			entry = &r->observer->reads[r->lab.read_count];
		r->lab.read_count++;
	}
	/* The original finite LAB budget is policy, not recording capacity. */
	ns = ktime_get_ns();
	event = ++r->lab.event;
	if (entry) {
		entry->ns = ns;
		entry->event = event;
		entry->reg = reg;
		entry->value = value;
	}
	return value;
}

bool brcms_txs_raw_read(struct brcms_hardware *hw, unsigned int budget)
{
	return false;
}

void brcms_txs_raw_work(struct work_struct *work)
{
	struct brcms_info *wl = container_of(to_delayed_work(work),
					   struct brcms_info, txs_raw_deadline);
	struct brcms_tx_runtime *r;

	spin_lock_bh(&wl->lock);
	if (wl->wlc && brcms_txs_continuous_profile(wl->wlc->hw) &&
	    (r = wl->wlc->hw->txs.runtime) && r->stopping && !r->stop_started) {
		r->stop_started = true;
		r->stop_error = brcms_c_txs_raw_stop(wl->wlc, &r->irq_error);
		r->dma_safe = brcms_c_dma_stopped(wl->wlc);
		r->stop_finished = true;
	}
	spin_unlock_bh(&wl->lock);
}

void brcms_txs_raw_stop_sync(struct brcms_info *wl)
{
	spin_lock_bh(&wl->lock);
	brcms_txs_raw_close(wl->wlc->hw, BRCMS_RAW_USER_STOP, 0, false);
	spin_unlock_bh(&wl->lock);
	flush_delayed_work(&wl->txs_raw_deadline);
}
