/* SPDX-License-Identifier: ISC */
#include <linux/errno.h>
#include <linux/bitops.h>
#include <linux/string.h>
#include "main.h"
#include "mac80211_if.h"
#include "tx_continue.h"
#include "dma.h"
#include "ampdu.h"

static int brcms_cont_fault(struct brcms_c_info *wlc, const char *reason)
{
	brcms_txs_hold(wlc->hw, -EPROTO, reason);
	return -EPROTO;
}

static struct brcms_cont_member *
brcms_cont_lookup(struct brcms_c_info *wlc, const struct brcms_cont_ref *ref,
		  const struct sk_buff *skb)
{
	struct brcms_exp_peer *p;
	struct brcms_cont_bank *b;
	struct brcms_cont_member *m;

	lockdep_assert_held(&wlc->wl->lock);
	if (!wlc->wl->stream_peers || ref->slot >= BRCMS_STREAM_PEERS ||
	    (ref->origin != BRCMS_CONT_OLD_BATCH && ref->origin != BRCMS_CONT_RAW_DRAIN))
		return NULL;
	p = &wlc->wl->stream_peers[ref->slot];
	b = &p->cont_bank;
	if (!p->used || !ref->assoc_generation || !ref->ba_generation ||
	    b->origin != ref->origin || b->assoc_generation != ref->assoc_generation ||
	    b->ba_generation != ref->ba_generation ||
	    p->ba_generation != ref->ba_generation || b->batch_cookie != ref->batch_cookie)
		return NULL;
	if (ref->origin == BRCMS_CONT_OLD_BATCH) {
		if (!ref->batch_cookie || ref->member >= BRCMS_CONT_MEMBERS)
			return NULL;
		m = &b->members[ref->member];
	} else {
		if (ref->batch_cookie || ref->member >= BRCMS_EXP_TX16_LIMIT ||
		    b->raw_member != ref->member)
			return NULL;
		m = &b->members[0];
	}
	return m->format != BRCMS_CONT_EMPTY && m->skb == skb ? m : NULL;
}

bool brcms_cont_bank_busy(const struct brcms_exp_peer *peer)
{
	unsigned int i;

	/* A zero hint is never sufficient to recycle an identity. Check
	 * every member at the less frequent allocation/STOP boundary.
	 */
	if (peer->cont_bank.retiring)
		return true;
	for (i = 0; i < BRCMS_CONT_MEMBERS; i++) {
		const struct brcms_cont_member *m = &peer->cont_bank.members[i];

		if (m->format != BRCMS_CONT_EMPTY || m->skb || m->posted ||
		    m->cpu_pending || m->report_pending || m->terminal || m->ever_posted)
			return true;
	}
	return false;
}

static void brcms_cont_terminal(struct brcms_exp_peer *p,
				struct brcms_cont_member *m)
{
	/* A raw-drain ref names the software ring ordinal. Its bank
	 * member is always zero, so index the actual member instead.
	 */
	BUILD_BUG_ON(BRCMS_CONT_MEMBERS != 32);
	m->terminal = true;
	p->cont_bank.retiring |= BIT(m - p->cont_bank.members);
}

/* Exact stopped descriptor receipt; neither an ACK nor a normal TX status.
 * The caller proves the direction's stop permit before either call. */
bool brcms_cont_stopped_member(struct brcms_c_info *wlc,
		const struct brcms_cont_ref *ref, struct sk_buff *skb, bool aggregate, bool commit)
{
	struct brcms_cont_member *m;
	struct brcms_exp_tx4 *e;
	if (ref->origin == BRCMS_CONT_NONE)
		return true;
	m = brcms_cont_lookup(wlc, ref, skb);
	if (!m || !m->posted || m->cpu_pending || m->report_pending || m->terminal)
		return false;
	e = &wlc->wl->stream_peers[ref->slot].tx;
	if (!e->quiescing || (aggregate && (!e->submitted || !e->orphan_dma_pending)))
		return false;
	if (commit) {
		m->posted = false;
		brcms_cont_terminal(&wlc->wl->stream_peers[ref->slot], m);
		if (aggregate) {
			e->orphan_dma_pending--;
			e->orphan_dma_terminal++;
		}
	}
	return true;
}

void brcms_cont_reap_bank(struct brcms_c_info *wlc, struct brcms_exp_peer *peer)
{
	struct brcms_cont_bank *b = &peer->cont_bank;
	u32 todo = b->retiring;

	lockdep_assert_held(&wlc->wl->lock);
	if (!todo || wlc->hw->txs.in_batch || brcms_txs_halted(wlc->hw))
		return;
	while (todo) {
		unsigned int i = __ffs(todo);
		struct brcms_cont_member *m = &b->members[i];

		todo &= todo - 1;
		if (!m->terminal || m->posted || m->report_pending || m->cpu_pending)
			continue;
		memset(m, 0, sizeof(*m));
		b->retiring &= ~BIT(i);
	}
}

/* Destructive quiesce already consumed its CPU queues and joined reports.
 * Forced driver-down reclaim may not have emitted logical TXS callbacks;
 * only the existing physical-stop/empty-ring proof permits that case. */
bool brcms_cont_cancel_bank(struct brcms_c_info *wlc, struct brcms_exp_peer *peer)
{
	unsigned int i;
	bool posted = false;
	if (!peer->tx.quiescing || peer->tx.n_pending || peer->tx.n_sleep_retry ||
	    peer->tx.orphan_dma_pending || !brcms_c_stream_reports_idle(wlc))
		return false;
	for (i = 0; i < BRCMS_CONT_MEMBERS; i++) {
		if (peer->cont_bank.members[i].report_pending ||
		    peer->cont_bank.members[i].cpu_pending)
			return false;
		posted |= peer->cont_bank.members[i].posted;
	}
	if (posted && !brcms_c_stream_tx_dma_empty(wlc))
		return false;
	memset(&peer->cont_bank, 0, sizeof(peer->cont_bank));
	return true;
}

int brcms_cont_bank_begin(struct brcms_c_info *wlc, struct brcms_exp_peer *p)
{
	BUILD_BUG_ON(BRCMS_CONT_MEMBERS != BRCMS_EXP_TX16_BATCH);
	brcms_cont_reap_bank(wlc, p);
	if (!p->used || p->detached || p->tx.submitted || p->tx.quiescing ||
	    !p->tx.cookie || !p->tx.owner_generation || !p->ba_generation ||
	    brcms_cont_bank_busy(p))
		return brcms_cont_fault(wlc, "CONT bank reused before retirement");
	/* All members were zeroed by reap, rollback or initial allocation.
	 * Do not rewrite the entire retry template bank on every new batch.
	 */
	memset(&p->cont_bank, 0, offsetof(struct brcms_cont_bank, members));
	p->cont_bank.assoc_generation = p->tx.owner_generation;
	p->cont_bank.ba_generation = p->ba_generation;
	p->cont_bank.batch_cookie = p->tx.cookie;
	p->cont_bank.origin = BRCMS_CONT_OLD_BATCH;
	return 0;
}

static void brcms_cont_snapshot_raw(struct brcms_cont_member *m, struct sk_buff *skb,
				    unsigned int hdrlen)
{
	struct ieee80211_tx_info *ti = IEEE80211_SKB_CB(skb);
	const struct ieee80211_hdr *h = (const void *)skb->data;

	m->skb = skb;
	memcpy(m->source_rates, ti->control.rates, sizeof(m->source_rates));
	m->mpdu_len = skb->len;
	m->seq_ctrl = le16_to_cpu(h->seq_ctrl);
	m->frame_control = le16_to_cpu(h->frame_control);
	m->header_len = hdrlen;
	m->queue_mapping = skb_get_queue_mapping(skb);
	m->format = BRCMS_CONT_RESERVED;
}

int brcms_cont_reserve(struct brcms_c_info *wlc, struct sk_buff *skb,
		       unsigned int member)
{
	struct brcms_exp_peer *p = wlc->wl->stream_build_peer;
	struct brcms_cont_member *m;
	struct ieee80211_tx_info *ti = IEEE80211_SKB_CB(skb);
	struct ieee80211_hdr *h = (void *)skb->data;
	unsigned int hdrlen;

	if (!p || member >= BRCMS_CONT_MEMBERS || !p->used || p->detached ||
	    p->cont_bank.batch_cookie != p->tx.cookie ||
	    p->cont_bank.assoc_generation != p->tx.owner_generation ||
	    p->cont_bank.ba_generation != p->ba_generation ||
	    skb_is_nonlinear(skb) || skb->len < 26 ||
	    !(ti->flags & IEEE80211_TX_CTL_AMPDU) ||
	    (ti->flags & (IEEE80211_TX_CTL_ASSIGN_SEQ | IEEE80211_TX_CTL_NO_ACK)) ||
	    !ieee80211_is_data_qos(h->frame_control) ||
	    ieee80211_has_morefrags(h->frame_control) ||
	    (le16_to_cpu(h->seq_ctrl) & IEEE80211_SCTL_FRAG))
		return -EINVAL;
	hdrlen = ieee80211_hdrlen(h->frame_control);
	if (skb->len < hdrlen || is_multicast_ether_addr(h->addr1) ||
	    skb->priority != p->tx.tid || ieee80211_get_tid(h) != p->tx.tid ||
	    (*ieee80211_get_qos_ctl(h) & IEEE80211_QOS_CTL_ACK_POLICY_MASK) ||
	    (((le16_to_cpu(h->seq_ctrl) >> 4) - p->tx.batch_ssn) & 4095) != member)
		return -EINVAL;
	m = &p->cont_bank.members[member];
	if (m->format != BRCMS_CONT_EMPTY)
		return brcms_cont_fault(wlc, "CONT snapshot slot already owned");
	brcms_cont_snapshot_raw(m, skb, hdrlen);
	return 0;
}

void brcms_cont_prepared(struct brcms_c_info *wlc, unsigned int member)
{
	struct brcms_cont_member *m = &wlc->wl->stream_build_peer->cont_bank.members[member];
	BUILD_BUG_ON(sizeof(m->retry_template) != D11_TXH_LEN + D11_PHY_HDR_LEN);
	memcpy(m->retry_template, m->skb->data, sizeof(m->retry_template));
	m->retry_template_valid = true;
	m->format = BRCMS_CONT_PREPARED;
}

void brcms_cont_rollback(struct brcms_c_info *wlc, struct sk_buff *skb,
			unsigned int member)
{
	struct brcms_cont_member *m = &wlc->wl->stream_build_peer->cont_bank.members[member];
	if (m->skb != skb || m->posted || m->report_pending || m->ever_posted) {
		brcms_cont_fault(wlc, "CONT rollback crosses publication ownership");
		return;
	}
	memset(m, 0, sizeof(*m));
}

int brcms_cont_prepare_publication(struct brcms_c_info *wlc, struct sk_buff *skb,
			       struct ieee80211_sta *sta, u32 cookie, bool ampdu,
			       struct brcms_cont_publication *publication)
{
	struct brcms_cont_ref *ref = &publication->ref;
	struct brcms_exp_tx4 *e;
	struct brcms_exp_peer *p;
	struct brcms_cont_member *m;
	struct ieee80211_hdr *h;
	unsigned int member;

	lockdep_assert_held(&wlc->wl->lock);
	publication->member = NULL;
	memset(ref, 0, sizeof(*ref));
	if (!ampdu || !wlc->wl->experimental_tx4_enabled)
		return 0;
	if (sta && cookie) {
		p = wlc->wl->stream_build_peer;
		if (!p || p->tx.sta != sta || p->tx.cookie != cookie)
			goto bad;
		e = &p->tx;
	} else {
		e = brcms_exp_owner(wlc, IEEE80211_SKB_CB(skb), false);
		if (!e || e->slot >= BRCMS_STREAM_PEERS)
			goto bad;
		p = &wlc->wl->stream_peers[e->slot];
	}
	if (p->detached || !p->used || e->quiescing ||
	    p->cont_bank.batch_cookie != e->cookie ||
	    p->cont_bank.assoc_generation != e->owner_generation ||
	    skb->len < D11_TXH_LEN + D11_PHY_HDR_LEN + 26)
		goto bad;
	h = (void *)(skb->data + D11_TXH_LEN + D11_PHY_HDR_LEN);
	member = ((le16_to_cpu(h->seq_ctrl) >> 4) - e->batch_ssn) & 4095;
	if (member >= BRCMS_CONT_MEMBERS)
		goto bad;
	ref->assoc_generation = p->cont_bank.assoc_generation;
	ref->ba_generation = p->cont_bank.ba_generation;
	ref->batch_cookie = p->cont_bank.batch_cookie;
	ref->slot = e->slot; ref->origin = BRCMS_CONT_OLD_BATCH; ref->member = member;
	m = brcms_cont_lookup(wlc, ref, skb);
	if (!m || m->format != BRCMS_CONT_PREPARED || m->posted || m->terminal || m->cpu_pending ||
	    skb_is_nonlinear(skb) || skb->priority != e->tid ||
	    skb_get_queue_mapping(skb) != m->queue_mapping ||
	    ((le16_to_cpu(h->frame_control) ^ m->frame_control) & ~IEEE80211_FCTL_RETRY) ||
	    m->seq_ctrl != le16_to_cpu(h->seq_ctrl) ||
	    m->mpdu_len + D11_TXH_LEN + D11_PHY_HDR_LEN != skb->len)
		goto bad;
	publication->member = m;
	return 0;
bad:
	return brcms_cont_fault(wlc, "CONT publication lost original member");
}

bool brcms_cont_posted_valid(struct brcms_c_info *wlc,
			     const struct brcms_cont_ref *ref, const struct sk_buff *skb)
{
	struct brcms_cont_member *m;
	if (ref->origin == BRCMS_CONT_NONE)
		return true;
	m = brcms_cont_lookup(wlc, ref, skb);
	return m && m->posted && m->ever_posted && !m->report_pending && !m->terminal;
}

void brcms_cont_publish_prevalidated_locked(struct brcms_c_info *wlc,
					    const struct brcms_cont_publication *publication)
{
	struct brcms_cont_member *m = publication->member;

	lockdep_assert_held(&wlc->wl->lock);
	if (!m)
		return; /* This publication is outside the continuation protocol. */
	m->posted = m->ever_posted = true;
	m->cpu_pending = false;
}

void brcms_cont_report_begin(struct brcms_c_info *wlc,
			     const struct brcms_cont_ref *ref, struct sk_buff *skb)
{
	struct brcms_cont_member *m;
	if (ref->origin == BRCMS_CONT_NONE)
		return;
	m = brcms_cont_lookup(wlc, ref, skb);
	m->posted = false;
	m->report_pending = true;
}

bool brcms_cont_report_valid(struct brcms_c_info *wlc,
			     const struct brcms_cont_ref *ref, const struct sk_buff *skb)
{
	struct brcms_cont_member *m;
	if (ref->origin == BRCMS_CONT_NONE)
		return true;
	m = brcms_cont_lookup(wlc, ref, skb);
	return m && m->report_pending && !(m->terminal && m->posted);
}

void brcms_cont_report_end(struct brcms_c_info *wlc,
			   const struct brcms_cont_ref *ref, struct sk_buff *skb)
{
	struct brcms_cont_member *m;
	if (ref->origin == BRCMS_CONT_NONE)
		return;
	m = brcms_cont_lookup(wlc, ref, skb);
	m->report_pending = false; /* a retry may already have posted again */
}

void brcms_cont_note_terminal(struct brcms_c_info *wlc,
			      struct brcms_exp_tx4 *e, u16 sequence)
{
	struct brcms_cont_member *m;
	unsigned int member = (sequence - e->batch_ssn) & 4095;

	lockdep_assert_held(&wlc->wl->lock);
	if (member >= BRCMS_CONT_MEMBERS || !wlc->wl->stream_peers ||
	    e->slot >= BRCMS_STREAM_PEERS || e != &wlc->wl->stream_peers[e->slot].tx)
		return;
	m = &wlc->wl->stream_peers[e->slot].cont_bank.members[member];
	if (m->format != BRCMS_CONT_EMPTY) {
		/* A converted old MPDU terminates through the single/CPU path,
		 * bypassing AMPDU's normal retry-slot retirement. The validated
		 * owner reaches here before its report consumes the skb. */
		brcms_ampdu_retry_clear(&wlc->wl->stream_peers[e->slot].scb, e->tid, sequence);
		brcms_cont_terminal(&wlc->wl->stream_peers[e->slot], m);
	}
}

int brcms_cont_take_cpu(struct brcms_c_info *wlc,
			const struct brcms_cont_ref *ref, struct sk_buff *skb,
			unsigned long held_deadline)
{
	struct brcms_cont_member *m = brcms_cont_lookup(wlc, ref, skb);
	if (!m || m->format != BRCMS_CONT_PREPARED || m->posted ||
	    m->terminal || m->cpu_pending ||
	    (!brcms_cont_peer_live(wlc, ref) && !brcms_ps_ref_live(wlc, ref)))
		return brcms_cont_fault(wlc, "CONT CPU transfer has no unique owner");
	m->cpu_pending = true;
	m->held_deadline = held_deadline;
	return 0;
}

struct brcms_cont_member *brcms_cont_cpu_member(struct brcms_c_info *wlc,
					       const struct brcms_cont_ref *ref)
{
	struct brcms_exp_peer *p;
	struct brcms_cont_member *m;
	if (!brcms_cont_peer_live(wlc, ref) && !brcms_ps_ref_live(wlc, ref))
		return NULL;
	p = &wlc->wl->stream_peers[ref->slot];
	if (p->cont_stop.state != BRCMS_CONT_DRAINING && !brcms_ps_ref_live(wlc, ref))
		return NULL;
	if (ref->origin != BRCMS_CONT_OLD_BATCH && ref->origin != BRCMS_CONT_RAW_DRAIN)
		return NULL;
	if (ref->origin == BRCMS_CONT_OLD_BATCH && ref->member >= BRCMS_CONT_MEMBERS)
		return NULL;
	m = &p->cont_bank.members[ref->origin == BRCMS_CONT_RAW_DRAIN ? 0 : ref->member];
	if (brcms_cont_lookup(wlc, ref, m->skb) != m || !m->cpu_pending ||
	    m->posted || m->report_pending || m->terminal)
		return NULL;
	return m;
}

/* The header builder has already replaced the prefix. Set the CPU-owned
 * layout before checking the resulting header so teardown sees the new layout
 * even if that check puts the device on HOLD.
 */
void brcms_cont_single_built_locked(struct brcms_c_info *wlc, struct brcms_cont_member *member)
{
	lockdep_assert_held(&wlc->wl->lock);
	member->format = BRCMS_CONT_SINGLE_READY;
}

struct brcms_cont_member *brcms_cont_single_member(struct brcms_c_info *wlc,
			     const struct brcms_cont_ref *ref, struct sk_buff *skb)
{
	struct brcms_cont_member *m = brcms_cont_cpu_member(wlc, ref);
	return m && m->skb == skb && m->format == BRCMS_CONT_SINGLE_READY &&
	       wlc->wl->stream_peers[ref->slot].authorized &&
	       !(IEEE80211_SKB_CB(skb)->flags & IEEE80211_TX_CTL_AMPDU) ? m : NULL;
}

/* Called with the report's independent receipt before clear_status/consume.
 * A disappearing association may finish an already posted frame; never
 * dereference its STA and never reinterpret the single ACK as a BA bitmap. */
bool brcms_cont_single_complete(struct brcms_c_info *wlc,
				const struct brcms_cont_ref *ref,
				struct sk_buff *skb, bool ack)
{
	struct brcms_cont_member *m = brcms_cont_lookup(wlc, ref, skb);
	struct ieee80211_hdr *h;
	struct brcms_exp_tx4 *e;
	if (!m || m->format != BRCMS_CONT_SINGLE_READY || !m->report_pending ||
	    m->posted || m->cpu_pending || m->terminal ||
	    skb->len != D11_TXH_LEN + D11_PHY_HDR_LEN + m->mpdu_len ||
	    m->mpdu_len < 26 || (IEEE80211_SKB_CB(skb)->flags & IEEE80211_TX_CTL_AMPDU))
		return false;
	h = (void *)(skb->data + D11_TXH_LEN + D11_PHY_HDR_LEN);
	if (le16_to_cpu(h->seq_ctrl) != m->seq_ctrl ||
	    ieee80211_has_morefrags(h->frame_control) ||
	    ((le16_to_cpu(h->frame_control) ^ m->frame_control) & ~IEEE80211_FCTL_RETRY))
		return false;
	e = &wlc->wl->stream_peers[ref->slot].tx;
	if (ref->origin == BRCMS_CONT_OLD_BATCH)
		brcms_exp_tx4_note(wlc, e, m->seq_ctrl >> 4, ack, true);
	else {
		e->terminal_total++;
		if (ack)
			e->ack_total++;
		else
			e->failed++;
	}
	/* Quiescing teardown deliberately skips tx accounting. */
	brcms_cont_terminal(&wlc->wl->stream_peers[ref->slot], m);
	return true;
}

bool brcms_cont_draining(struct brcms_c_info *wlc, const struct brcms_exp_tx4 *e)
{
	return e && wlc->wl->stream_peers && e->slot < BRCMS_STREAM_PEERS &&
	       e == &wlc->wl->stream_peers[e->slot].tx &&
	       wlc->wl->stream_peers[e->slot].cont_stop.state == BRCMS_CONT_DRAINING;
}

int brcms_cont_old_ref(struct brcms_c_info *wlc, struct brcms_exp_tx4 *e,
		       struct sk_buff *skb, struct brcms_cont_ref *ref)
{
	struct brcms_exp_peer *p;
	struct ieee80211_hdr *h;
	struct brcms_cont_member *m;
	unsigned int member;
	if (!e || !wlc->wl->stream_peers || e->slot >= BRCMS_STREAM_PEERS ||
	    e != &wlc->wl->stream_peers[e->slot].tx ||
	    skb->len < D11_TXH_LEN + D11_PHY_HDR_LEN + 26)
		return -EINVAL;
	p = &wlc->wl->stream_peers[e->slot];
	h = (void *)(skb->data + D11_TXH_LEN + D11_PHY_HDR_LEN);
	member = ((le16_to_cpu(h->seq_ctrl) >> 4) - e->batch_ssn) & 4095;
	if (member >= BRCMS_CONT_MEMBERS)
		return -EINVAL;
	*ref = (struct brcms_cont_ref){ .assoc_generation = p->cont_bank.assoc_generation,
		.ba_generation = p->cont_bank.ba_generation, .batch_cookie = e->cookie,
		.slot = e->slot, .origin = BRCMS_CONT_OLD_BATCH, .member = member };
	m = brcms_cont_lookup(wlc, ref, skb);
	return m && m->format == BRCMS_CONT_PREPARED && !m->posted &&
	       !m->cpu_pending && !m->terminal ? 0 : -EINVAL;
}

int brcms_cont_take_raw(struct brcms_c_info *wlc, struct brcms_exp_peer *p,
			struct sk_buff *skb, struct brcms_cont_ref *ref)
{
	struct brcms_cont_bank *b = &p->cont_bank;
	struct brcms_cont_member *m = &b->members[0];
	struct ieee80211_tx_info *ti = IEEE80211_SKB_CB(skb);
	struct ieee80211_hdr *h = (void *)skb->data;
	unsigned int hdrlen;
	*ref = (struct brcms_cont_ref){
		.assoc_generation = p->ps.phase == 2 ? p->ps.assoc_generation : p->cont_stop.assoc_generation,
		.ba_generation = p->ps.phase == 2 ? p->ps.ba_generation : p->cont_stop.ba_generation,
		.slot = p->tx.slot, .origin = BRCMS_CONT_RAW_DRAIN,
		.member = p->ps.phase == 2 ? p->ps.ref.member : p->cont_stop.raw_ordinal };
	if ((!brcms_cont_peer_live(wlc, ref) && !brcms_ps_ref_live(wlc, ref)) || p->tx.submitted ||
	    (p->ps.phase != 2 && (!p->cont_stop.raw_left || p->cont_stop.raw_ordinal >= BRCMS_EXP_TX16_LIMIT)) ||
	    brcms_cont_bank_busy(p) || skb_is_nonlinear(skb) || skb->len < 26 ||
	    !(ti->flags & IEEE80211_TX_CTL_AMPDU) ||
	    (ti->flags & (IEEE80211_TX_CTL_ASSIGN_SEQ | IEEE80211_TX_CTL_NO_ACK)) ||
	    !ieee80211_is_data_qos(h->frame_control) ||
	    ieee80211_has_morefrags(h->frame_control) ||
	    (le16_to_cpu(h->seq_ctrl) & IEEE80211_SCTL_FRAG))
		return -EINVAL;
	hdrlen = ieee80211_hdrlen(h->frame_control);
	if (hdrlen > skb->len || is_multicast_ether_addr(h->addr1) ||
	    skb->priority != p->tx.tid || ieee80211_get_tid(h) != p->tx.tid ||
	    (*ieee80211_get_qos_ctl(h) & IEEE80211_QOS_CTL_ACK_POLICY_MASK))
		return -EINVAL;
	memset(b, 0, offsetof(struct brcms_cont_bank, members));
	b->assoc_generation = ref->assoc_generation;
	b->ba_generation = ref->ba_generation;
	b->origin = BRCMS_CONT_RAW_DRAIN;
	b->raw_member = ref->member;
	brcms_cont_snapshot_raw(m, skb, hdrlen);
	m->cpu_pending = true;
	return 0; /* caller now removes exactly this raw-ring head */
}

void brcms_cont_drop_cpu(struct brcms_c_info *wlc, struct brcms_exp_peer *p)
{
	unsigned int i;
	if (wlc->hw->txs.runtime && wlc->hw->txs.runtime->native_queue_unknown)
		return;
	for (i = 0; i < BRCMS_CONT_MEMBERS; i++) {
		struct brcms_cont_member *m = &p->cont_bank.members[i];
		struct sk_buff *skb;
		if (!m->cpu_pending || m->posted || m->report_pending)
			continue;
		skb = m->skb;
		if (m->format == BRCMS_CONT_PREPARED || m->format == BRCMS_CONT_SINGLE_READY)
			skb_pull(skb, D11_TXH_LEN + D11_PHY_HDR_LEN);
		m->cpu_pending = false;
		brcms_cont_terminal(p, m);
		ieee80211_free_txskb(wlc->pub->ieee_hw, skb);
	}
}

void brcms_cont_abort_all(struct brcms_c_info *wlc)
{
	unsigned int i;
	for (i = 0; wlc->wl->stream_peers && i < BRCMS_STREAM_PEERS; i++) {
		struct brcms_cont_stop *s = &wlc->wl->stream_peers[i].cont_stop;
		if (s->state == BRCMS_CONT_DRAINING || s->state == BRCMS_CONT_READY)
			s->state = BRCMS_CONT_ABORTED_WAIT_CORE_TEARDOWN;
	}
}

/* Known CPU object receives no further transmission. Do not request BAR for
 * the stopped BA or invent attempts at a different single PHY rate. */
static int brcms_cont_fail_cpu_prepare(struct brcms_c_info *wlc,
			const struct brcms_cont_ref *ref, struct sk_buff *skb)
{
	struct brcms_cont_member *m = brcms_cont_lookup(wlc, ref, skb);
	struct ieee80211_tx_info *ti;
	struct brcms_exp_tx4 *e;
	unsigned int i;
	if (!m || !m->cpu_pending || m->posted || m->terminal)
		return brcms_cont_fault(wlc, "CONT terminal failure lacks CPU ownership");
	e = &wlc->wl->stream_peers[ref->slot].tx;
	if (m->format != BRCMS_CONT_RESERVED)
		skb_pull(skb, D11_TXH_LEN + D11_PHY_HDR_LEN);
	ti = IEEE80211_SKB_CB(skb);
	ieee80211_tx_info_clear_status(ti);
	ti->flags &= ~(IEEE80211_TX_CTL_AMPDU | IEEE80211_TX_STAT_ACK |
		IEEE80211_TX_STAT_TX_FILTERED | IEEE80211_TX_STAT_AMPDU |
		IEEE80211_TX_STAT_AMPDU_NO_BACK | IEEE80211_TX_STAT_NOACK_TRANSMITTED);
	for (i = 0; i < IEEE80211_TX_MAX_RATES; i++) {
		ti->status.rates[i].idx = -1;
		ti->status.rates[i].count = 0;
	}
	m->cpu_pending = false;
	if (ref->origin == BRCMS_CONT_OLD_BATCH)
		brcms_exp_tx4_note(wlc, e, m->seq_ctrl >> 4, false, true);
	else {
		e->terminal_total++;
		e->failed++;
	}
	brcms_cont_terminal(&wlc->wl->stream_peers[ref->slot], m);
	return 0;
}
int brcms_cont_fail_cpu(struct brcms_c_info *wlc,
			const struct brcms_cont_ref *ref, struct sk_buff *skb)
{
	struct brcms_core_report_token token = {0};
	bool continuous = brcms_txs_continuous_profile(wlc->hw);
	int error;
	if (continuous) {
		struct brcms_cont_member *m = brcms_cont_lookup(wlc, ref, skb);
		struct brcms_exp_peer *p;
		struct brcms_core_report_ref report;
		if (!m || !m->cpu_pending || m->posted || m->terminal || m->report_pending)
			return brcms_cont_fault(wlc, "CPU-only terminal lacks an independent owner");
		p = &wlc->wl->stream_peers[ref->slot];
		report = (struct brcms_core_report_ref){.slot = ref->slot, .tid = p->tx.tid,
			.assoc_generation = ref->assoc_generation, .ba_generation = ref->ba_generation,
			.vif_generation = p->cont_stop.reserves_lease ? p->cont_stop.vif_generation :
				wlc->wl->cont_vif_generation};
		/* EAGAIN leaves the original bytes, CPU bank, deadline and retry slot. */
		error = brcms_core_report_reserve(wlc, &report, skb, &token);
		if (error)
			return error;
	}
	error = brcms_cont_fail_cpu_prepare(wlc, ref, skb);
	if (error) {
		if (token.serial && brcms_core_report_release(wlc, &token))
			return -EPROTO;
		return error;
	}
	if (continuous)
		return brcms_core_report_enqueue(wlc, &token, skb);
	ieee80211_tx_status_irqsafe(wlc->pub->ieee_hw, skb);
	return 0;
}

int brcms_cont_fail_report(struct brcms_c_info *wlc,
		const struct brcms_cont_ref *ref, struct sk_buff *skb,
		struct brcms_dma_tx_completion *done, unsigned int member)
{
	int error = brcms_cont_fail_cpu_prepare(wlc, ref, skb);
	if (error)
		return error;
	return dma_fid_report_tx(wlc, done, member, skb);
}

