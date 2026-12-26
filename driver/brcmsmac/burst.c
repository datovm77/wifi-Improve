// SPDX-License-Identifier: ISC
/* Per-BA transmit packing. No timers, packet retention or changes to rates. */
#include <linux/etherdevice.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/in.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <net/mac80211.h>

#include <defs.h>
#include <brcmu_wifi.h>
#include <brcmu_utils.h>
#include "types.h"
#include "main.h"
#include "mac80211_if.h"
#include "dma.h"
#include "burst.h"

/* mac80211 supplies the pair itself. Only coalesce consecutive TCP data
 * already waiting on the same queue. The first header includes an 8-byte
 * CCMP IV reservation followed by an 8-byte RFC 1042 header.
 */
#define PACK_HEAD	(26 + IEEE80211_CCMP_HDR_LEN + 8)
#define PACK_MIN	1024
#define PACK_BATCH_MAX	(BRCMS_EXP_TX16_BATCH * 1568U)
#define PACK_SAMPLE	12

static bool pack_snap(const u8 *p)
{
	return !memcmp(p, "\xaa\xaa\x03\0\0\0", 6) &&
	       (get_unaligned_be16(p + 6) == ETH_P_IP ||
		get_unaligned_be16(p + 6) == ETH_P_IPV6);
}

struct pack_tcp {
	const u8 *flow;
	u32 seq;
	u16 payload;
};

/* Exclude options on the network header, IPv6 extension chains, IP
 * fragments, control TCP segments and unfinalised checksum offloads.
 * TCP options are allowed and are accounted for in the sequence check.
 */
static bool pack_tcp(const struct sk_buff *skb, unsigned int off, u16 proto,
		     struct pack_tcp *seg)
{
	const u8 *ip, *tcp;
	unsigned int len, n = proto == ETH_P_IP ? 20 : 40;
	unsigned int tcp_len;

	if (skb_is_gso(skb) || skb->ip_summed == CHECKSUM_PARTIAL ||
	    skb_headlen(skb) < off + n + 20)
		return false;
	len = skb->len - off;
	if (len < PACK_MIN || len > ETH_DATA_LEN)
		return false;
	ip = skb->data + off;
	if (proto == ETH_P_IP) {
		if (ip[0] != 0x45 || ip[9] != IPPROTO_TCP ||
		    get_unaligned_be16(ip + 2) != len ||
		    (get_unaligned_be16(ip + 6) & 0x3fff))
			return false;
		seg->flow = ip + 12;
	} else {
		if ((ip[0] >> 4) != 6 || ip[6] != IPPROTO_TCP ||
		    get_unaligned_be16(ip + 4) != len - n)
			return false;
		seg->flow = ip + 8;
	}
	tcp = ip + n;
	tcp_len = (tcp[12] >> 4) * 4;
	if (tcp_len < 20 || tcp_len >= len - n || (tcp[13] & 0x27))
		return false;
	seg->seq = get_unaligned_be32(tcp + 4);
	seg->payload = len - n - tcp_len;
	return true;
}

static bool pack_match(struct sk_buff *head, struct sk_buff *skb)
{
	const struct ieee80211_tx_info *info = IEEE80211_SKB_CB(head);
	const struct ieee80211_hdr *h = (const void *)head->data;
	struct pack_tcp first, next;
	u16 proto;

	if (!(info->control.flags & IEEE80211_TX_CTRL_FAST_XMIT) ||
	    (info->control.flags & IEEE80211_TX_CTRL_AMSDU) ||
	    (info->flags & (IEEE80211_TX_CTL_REQ_TX_STATUS |
			    IEEE80211_TX_CTL_RATE_CTRL_PROBE | IEEE80211_TX_CTL_NO_ACK)) ||
	    !info->control.vif || info->control.vif->type != NL80211_IFTYPE_AP ||
	    head->priority || skb->priority || skb_headlen(head) < PACK_HEAD ||
	    skb_headlen(skb) < ETH_HLEN || !ieee80211_is_data_qos(h->frame_control) ||
	    !ieee80211_is_data_present(h->frame_control) ||
	    !ieee80211_has_protected(h->frame_control) ||
	    !ieee80211_has_fromds(h->frame_control) || ieee80211_has_tods(h->frame_control) ||
	    ieee80211_has_order(h->frame_control) || ieee80211_has_morefrags(h->frame_control) ||
	    head->data[24] || !is_valid_ether_addr(h->addr1) ||
	    !is_valid_ether_addr(h->addr3) ||
	    !ether_addr_equal(h->addr1, skb->data) ||
	    !ether_addr_equal(h->addr3, skb->data + ETH_ALEN) ||
	    !pack_snap(head->data + PACK_HEAD - 8))
		return false;
	proto = get_unaligned_be16(head->data + PACK_HEAD - 2);
	if (get_unaligned_be16(skb->data + 12) != proto ||
	    !pack_tcp(head, PACK_HEAD, proto, &first) ||
	    !pack_tcp(skb, ETH_HLEN, proto, &next))
		return false;
	return first.seq + first.payload == next.seq &&
	       !memcmp(first.flow, next.flow, proto == ETH_P_IP ? 12 : 36);
}

static bool pack_busy(const struct brcms_info *wl, unsigned long now)
{
	return wl->pack_radio.busy_until && time_before(now, wl->pack_radio.busy_until);
}

bool brcms_pack_accept(struct ieee80211_hw *hw, struct sk_buff *head,
		       struct sk_buff *skb)
{
	struct brcms_info *wl = hw->priv;
	const struct ieee80211_hdr *h = (const void *)head->data;
	unsigned long now = jiffies;
	bool allow = false;
	unsigned int i;

	/* FQ owns both buffers. Do not invert the FQ/perimeter lock order.
	 * No outstanding credit or grant is consumed by a failed offer.
	 */
	if (!pack_match(head, skb) || !spin_trylock(&wl->lock))
		return false;
	if (unlikely(!wl->stream_peers || wl->stream_stopping || wl->stream_fault ||
		     wl->tearing_down || !wl->experimental_ht40_active ||
		     wl->wlc->vif != IEEE80211_SKB_CB(head)->control.vif ||
		     !ether_addr_equal(h->addr2, wl->wlc->vif->addr) ||
		     !brcms_txs_continuous_profile(wl->wlc->hw) ||
		     !brcms_txs_publish_allowed(wl->wlc->hw)) || pack_busy(wl, now))
		goto out;
	for (i = 0; i < wl->stream_span; i++) {
		struct brcms_exp_peer *p = &wl->stream_peers[i];
		struct brcms_exp_tx4 *e = &p->tx;
		struct brcms_pack *b = &p->pack;

		if (!p->used || p->detached || !p->authorized || !e->sta ||
		    !ether_addr_equal(e->sta->addr, h->addr1))
			continue;
		allow = b->negotiated && b->mode != BRCMS_PACK_WATCH &&
			b->allow_until && time_before(now, b->allow_until) &&
			e->started && e->operational && !e->quiescing &&
			!e->ps_sleeping && !p->ps.phase && !e->n_sleep_retry &&
			!e->tid && e->buf_size >= 16 && e->slot == i &&
			e->sta->deflink.bandwidth >= IEEE80211_STA_RX_BW_40 &&
			p->cont_stop.state == BRCMS_CONT_IDLE;
		if (allow)
			b->offers++;
		break;
	}
out:
	spin_unlock(&wl->lock);
	return allow;
}

/* For a hardware-owned key the packet body is still plaintext at driver
 * admission. mac80211 may have prepared the first subframe but failed to
 * grow the second. A well-formed single subframe remains valid in that case.
 */
bool brcms_pack_body(const struct ieee80211_hdr *h, unsigned int len)
{
	const u8 *data = (const u8 *)h + 26 + IEEE80211_CCMP_HDR_LEN;
	unsigned int i, size, padded;

	if (len < PACK_HEAD + ETH_HLEN || len > 26 + 8 + 2 * (ETH_HLEN + 8 + ETH_DATA_LEN) + 3)
		return false;
	len -= 26 + IEEE80211_CCMP_HDR_LEN;
	for (i = 0; i < 2; i++) {
		if (len < ETH_HLEN + 8 || !ether_addr_equal(data, h->addr1) ||
		    !is_valid_ether_addr(data + ETH_ALEN) || !pack_snap(data + ETH_HLEN))
			return false;
		size = ETH_HLEN + get_unaligned_be16(data + 2 * ETH_ALEN);
		if (size < ETH_HLEN + 8 + PACK_MIN || size > ETH_HLEN + 8 + ETH_DATA_LEN ||
		    size > len)
			return false;
		if (size == len)
			return true;
		padded = ALIGN(size, 4);
		if (i || padded >= len || memchr_inv(data + size, 0, padded - size))
			return false;
		data += padded;
		len -= padded;
	}
	return false;
}

void brcms_pack_begin(struct brcms_exp_peer *p, bool negotiated)
{
	memset(&p->pack, 0, sizeof(p->pack));
	p->pack.negotiated = negotiated;
}

static unsigned long pack_until(unsigned long now, unsigned int ms)
{
	return (now + msecs_to_jiffies(ms)) ?: 1;
}

static void pack_reset(struct brcms_pack *b, unsigned int ms)
{
	b->mode = BRCMS_PACK_WATCH;
	b->rest_until = pack_until(jiffies, ms);
	b->allow_until = 0;
	b->misses = 0;
	memset(&b->sample, 0, sizeof(b->sample));
}

/* Only shrink new work. The retry list and posted grant must retain
 * their exact geometry. Charge a turn at successful publication, never
 * on a failed reservation. Skip the guard for idle/sparse wakeups.
 */
unsigned int brcms_pack_limit(const struct brcms_exp_peer *p)
{
	const struct brcms_pack *b = &p->pack;

	if (b->wake_turns)
		return b->wake_turns == 2 ? 8 : 16;
	return b->short_turns ? 20 : BRCMS_EXP_TX16_BATCH;
}

void brcms_pack_wake(struct brcms_exp_peer *p)
{
	struct brcms_pack *b = &p->pack;

	if (b->negotiated && (p->tx.n_pending || p->tx.submitted)) {
		b->wake_turns = 2;
		b->recoveries++;
	}
}

void brcms_pack_pause(struct brcms_exp_peer *p)
{
	pack_reset(&p->pack, 64);
	p->pack.was_backlogged = false;
}

void brcms_pack_upload(struct brcms_info *wl)
{
	/* A full-sized upstream frame is sufficient to stop making new
	 * pairs. ACKs and small interactive packets do not masquerade as a
	 * sustained upload. This hint provides no authentication or credit.
	 */
	lockdep_assert_held(&wl->lock);
	wl->pack_radio.busy_until = pack_until(jiffies, 32);
}

u32 brcms_pack_max_bytes(struct brcms_info *wl, u32 kbps)
{
	/* At most 1.5 ms of payload for a packed PPDU, 1 ms when the
	 * direction changes. Peer, FIFO and duration limits still apply.
	 * A legal first MPDU always fits irrespective of its selected rate.
	 */
	u32 limit = pack_busy(wl, jiffies) ? kbps / 8 : kbps * 3 / 16;

	return min_t(u32, PACK_BATCH_MAX, limit);
}

void brcms_pack_commit(struct brcms_info *wl, struct brcms_exp_peer *p,
		       u32 cookie, unsigned int frames, u32 bytes, u8 large, u8 mcs)
{
	struct brcms_pack_radio *radio = &wl->pack_radio;
	struct brcms_pack *b = &p->pack;
	struct brcms_exp_tx4 *e = &p->tx;
	unsigned long now = jiffies;

	lockdep_assert_held(&wl->lock);
	if (e->submitted || !e->operational || !cookie || cookie != e->cookie)
		return; /* prepared retries do not create new traffic samples */
	if (bytes >= 4096) {
		if (radio->last_down && e->slot != radio->last_slot &&
		    time_before(now, radio->last_down))
			radio->busy_until = pack_until(now, 32);
		radio->last_slot = e->slot;
		radio->last_down = pack_until(now, 16);
	}
	if (!b->negotiated)
		return;

	if (b->wake_turns) {
		b->wake_turns--;
		b->limited++;
	} else if (b->short_turns) {
		b->short_turns--;
		b->limited++;
	}
	b->cookie = cookie;
	b->commit_ns = ktime_get_ns();
	b->retry_base = e->retries;
	b->mcs = mcs;
	b->large = large;
	/* Estimate useful data, excluding D11, CCMP, MAC and LLC overhead.
	 * A full pair additionally carries two subframe headers, a second
	 * LLC header and up to three bytes of padding. Bias against pairs.
	 */
	b->bytes = bytes - min_t(u32, bytes, frames * (TXOFF + 50) + large * 39);
	b->frames += frames;
	b->groups++;
	b->bytes_sent += b->bytes;
	b->pairs += large;
}

/* The windows use measured service time per byte. Cross products are
 * bounded by 12 * 65535 bytes and 12 * 8000 us per window. This costs
 * nothing per MPDU beyond the size and type accounting at selection.
 */
static bool pack_worthwhile(struct brcms_pack *b)
{
	const struct brcms_pack_window *s = &b->sample, *base = &b->base;
	u64 cost = (u64)s->us * base->bytes;
	u64 reference = (u64)base->us * s->bytes;

	if (!s->pairs || !base->bytes || !s->frames ||
	    s->retries * 32 > s->frames ||
	    s->longest > max(3500U, base->longest + 500))
		return false;

	/* Keep a throughput gain, or accept a one-percent tie only if
	 * there's at least a fifth less per-frame work per byte.
	 */
	return cost * 100 <= reference * 98 ||
	       (cost * 100 <= reference * 101 &&
		(u64)s->frames * base->bytes * 5 <= (u64)base->frames * s->bytes * 4);
}

void brcms_pack_terminal(struct brcms_info *wl, struct brcms_exp_peer *p)
{
	struct brcms_exp_tx4 *e = &p->tx;
	struct brcms_pack *b = &p->pack;
	struct brcms_pack_window *s = &b->sample;
	unsigned long now = jiffies;
	u64 end, elapsed, start;
	u32 retries;
	bool good;

	lockdep_assert_held(&wl->lock);
	if (!b->negotiated || !b->cookie || b->cookie != e->cookie)
		return;
	b->cookie = 0;
	end = ktime_get_ns();
	start = b->was_backlogged ? b->last_terminal_ns : b->commit_ns;
	b->last_terminal_ns = end;
	b->was_backlogged = !!e->n_pending;
	elapsed = end - start;
	retries = e->retries - b->retry_base;

	if (!e->operational || e->ps_sleeping || p->ps.phase || !p->authorized ||
	    p->cont_stop.state != BRCMS_CONT_IDLE || pack_busy(wl, now)) {
		b->mixed++;
		/* Use actual DMA service time, not a gap waiting for new work.
		 * A long full batch under contention should not be followed by
		 * another deep prefetch. Never cut the BA window itself.
		 */
		if (!e->ps_sleeping && !p->ps.phase && e->operational &&
		    e->inflight >= 24 && e->n_pending && pack_busy(wl, now) &&
		    end - b->commit_ns >= 3500 * NSEC_PER_USEC) {
			b->short_turns = 3;
			b->congested++;
		}
		brcms_pack_pause(p);
		return;
	}
	if (b->rest_until && time_before(now, b->rest_until))
		return;
	if (b->mode != BRCMS_PACK_WATCH &&
	    (time_after_eq(now, b->allow_until) || time_after_eq(now, b->learn_until))) {
		pack_reset(b, 32);
		return;
	}
	if (b->mcs < 13 || b->mcs > 15 || !e->inflight ||
	    hweight32(e->acked) != e->inflight || retries * 8 >= e->inflight ||
	    elapsed >= 8 * NSEC_PER_MSEC || !elapsed) {
		b->weak++;
		pack_reset(b, 160);
		return;
	}
	/* One interactive packet, or a run ending without backlog, must
	 * not be treated as a bulk rate sample. No delay to collect more.
	 */
	if (b->bytes < 10000 || !b->was_backlogged) {
		if (b->mode != BRCMS_PACK_WATCH)
			pack_reset(b, 16);
		else
			memset(s, 0, sizeof(*s));
		return;
	}
	if (b->mode == BRCMS_PACK_WATCH && b->large)
		return; /* old FQ pairs are never part of the unpaired baseline */

	s->groups++;
	s->retries += retries;
	s->pairs += b->large;
	s->frames += e->inflight;
	s->bytes += b->bytes;
	s->us += max_t(u32, 1, div_u64(elapsed, NSEC_PER_USEC));
	s->longest = max_t(u32, s->longest, div_u64(elapsed, NSEC_PER_USEC));
	if (s->groups < PACK_SAMPLE)
		return;

	if (b->mode == BRCMS_PACK_WATCH) {
		if (s->retries * 64 > s->frames || s->longest > 4500) {
			pack_reset(b, 64);
			return;
		}
		b->base = *s;
		b->mode = BRCMS_PACK_TRIAL;
		b->trials++;
		b->learn_until = pack_until(now, 1600);
	} else {
		good = pack_worthwhile(b);
		if (good) {
			b->misses = 0;
			b->wins++;
			b->mode = BRCMS_PACK_BULK;
		} else if (b->mode == BRCMS_PACK_TRIAL || ++b->misses >= 2) {
			b->slow++;
			pack_reset(b, 320);
			return;
		}
	}
	memset(s, 0, sizeof(*s));
	b->allow_until = pack_until(now, 80);
}

/* Copy only statistics while holding the lock. A reader can compare slot,
 * association and BA generations; it never sees a key, packet or address.
 */
int brcms_pack_show(struct seq_file *seq, void *unused)
{
	struct brcms_info *wl = ((struct brcms_c_info *)seq->private)->wl;
	struct snapshot {
		struct brcms_pack stats;
		u32 assoc, ba;
		u8 slot;
	} *rows;
	unsigned int i, n = 0;
	u64 waits, ready, expired, binds, waiting, sw;

	rows = kcalloc(BRCMS_STREAM_PEERS, sizeof(*rows), GFP_KERNEL);
	if (!rows)
		return -ENOMEM;
	spin_lock_bh(&wl->lock);
	waits = wl->ba_waits;
	ready = wl->ba_ready;
	expired = wl->ba_expired;
	binds = wl->wlc->cc.lease_binds;
	waiting = wl->wlc->cc.lease_wait;
	sw = wl->wlc->cc.lease_sw;
	for (i = 0; wl->stream_peers && i < wl->stream_span; i++) {
		const struct brcms_exp_peer *p = &wl->stream_peers[i];

		if (!p->used || p->detached)
			continue;
		rows[n].slot = i;
		rows[n].assoc = wl->stream_assoc_generation[i];
		rows[n].ba = p->ba_generation;
		rows[n++].stats = p->pack;
	}
	spin_unlock_bh(&wl->lock);

	seq_printf(seq, "{\"ba_waits\":%llu,\"ba_ready\":%llu,\"ba_expired\":%llu,"
		   "\"lease_binds\":%llu,\"lease_wait\":%llu,\"lease_sw\":%llu,\"peers\":[",
		   waits, ready, expired, binds, waiting, sw);
	for (i = 0; i < n; i++) {
		const struct brcms_pack *b = &rows[i].stats;

		seq_printf(seq, "%s{\"slot\":%u,\"assoc\":%u,\"ba\":%u,\"allowed\":%u,"
			   "\"mode\":%u,\"offers\":%u,\"trials\":%u,\"wins\":%u,"
			   "\"slow\":%u,\"mixed\":%u,\"weak\":%u,\"groups\":%llu,"
			   "\"recoveries\":%u,\"congested\":%u,\"limited\":%u,"
			   "\"frames\":%llu,\"pairs\":%llu,\"estimated_bytes\":%llu}",
			   i ? "," : "", rows[i].slot, rows[i].assoc, rows[i].ba,
			   b->negotiated, b->mode, b->offers, b->trials, b->wins,
			   b->slow, b->mixed, b->weak, b->groups,
			   b->recoveries, b->congested, b->limited, b->frames, b->pairs,
			   b->bytes_sent);
	}
	seq_puts(seq, "]}\n");
	kfree(rows);
	return 0;
}
