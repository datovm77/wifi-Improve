/* SPDX-License-Identifier: ISC */
#ifndef BRCMS_BURST_H
#define BRCMS_BURST_H

#include <linux/types.h>

struct brcms_info;
struct brcms_exp_peer;
struct ieee80211_hw;
struct ieee80211_hdr;
struct sk_buff;
struct seq_file;

/* wl->lock throughout. All state dies with its BA or station identity.
 * Traffic observation can only inhibit pairing, never permit a transmission.
 */
enum brcms_pack_mode {
	BRCMS_PACK_WATCH,
	BRCMS_PACK_TRIAL,
	BRCMS_PACK_BULK,
};

struct brcms_pack_window {
	u32 bytes, us, frames, retries, pairs, longest;
	u16 groups;
};

struct brcms_pack {
	struct brcms_pack_window base, sample;
	u64 last_terminal_ns, commit_ns;
	unsigned long allow_until, rest_until, learn_until;
	u32 cookie, retry_base, bytes;
	u32 offers, trials, wins, slow, mixed, weak;
	u32 recoveries, congested, limited;
	u8 wake_turns, short_turns;
	u64 groups, frames, pairs, bytes_sent;
	u8 mode, large, mcs, misses;
	bool negotiated, was_backlogged;
};

struct brcms_pack_radio {
	unsigned long last_down, busy_until;
	u8 last_slot;
};

bool brcms_pack_accept(struct ieee80211_hw *hw, struct sk_buff *head,
		       struct sk_buff *skb);
bool brcms_pack_body(const struct ieee80211_hdr *h, unsigned int len);
void brcms_pack_begin(struct brcms_exp_peer *p, bool negotiated);
unsigned int brcms_pack_limit(const struct brcms_exp_peer *p);
void brcms_pack_wake(struct brcms_exp_peer *p);
void brcms_pack_pause(struct brcms_exp_peer *p);
void brcms_pack_upload(struct brcms_info *wl);
u32 brcms_pack_max_bytes(struct brcms_info *wl, u32 kbps);
void brcms_pack_commit(struct brcms_info *wl, struct brcms_exp_peer *p,
		       u32 cookie, unsigned int frames, u32 bytes, u8 large, u8 mcs);
void brcms_pack_terminal(struct brcms_info *wl, struct brcms_exp_peer *p);
int brcms_pack_show(struct seq_file *seq, void *unused);

#endif
