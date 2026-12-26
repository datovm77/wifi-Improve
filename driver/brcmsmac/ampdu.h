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

#ifndef _BRCM_AMPDU_H_
#define _BRCM_AMPDU_H_

#include "scb.h"
struct brcms_exp_tx4;
struct brcms_dma_tx_completion;
struct brcms_txs_pair;

/*
 * Data structure representing an in-progress session for accumulating
 * frames for AMPDU.
 *
 * wlc: pointer to common driver data
 * skb_list: queue of skb's for AMPDU
 * max_ampdu_len: maximum length for this AMPDU
 * max_ampdu_frames: maximum number of frames for this AMPDU
 * ampdu_len: total number of bytes accumulated for this AMPDU
 * dma_len: DMA length of this AMPDU
 */
struct brcms_ampdu_session {
	struct brcms_c_info *wlc;
	struct sk_buff_head skb_list;
	unsigned max_ampdu_len;
	u16 max_ampdu_frames;
	u16 ampdu_len;
	u32 dma_len; /* D11/PLCP prefixes are not part of the 16-bit wire length */
	u32 pack_limit;
	u8 large;
};

/* BA retry slots are indexed by sequence within one station and TID. */
static inline u8 brcms_ampdu_retry_count(const struct scb *scb, u8 tid, u16 seq)
{
	return scb->scb_ampdu.ini[tid].txretry[seq % AMPDU_TX_BA_MAX_WSIZE];
}

static inline void brcms_ampdu_retry_increment(struct scb *scb, u8 tid, u16 seq)
{
	scb->scb_ampdu.ini[tid].txretry[seq % AMPDU_TX_BA_MAX_WSIZE]++;
}

static inline void brcms_ampdu_retry_clear(struct scb *scb, u8 tid, u16 seq)
{
	scb->scb_ampdu.ini[tid].txretry[seq % AMPDU_TX_BA_MAX_WSIZE] = 0;
}

void brcms_c_ampdu_reset_session(struct brcms_ampdu_session *session,
				 struct brcms_c_info *wlc);
int brcms_c_ampdu_add_frame(struct brcms_ampdu_session *session,
			    struct sk_buff *p, struct scb *scb);
void brcms_c_ampdu_finalize(struct brcms_ampdu_session *session);

struct ampdu_info *brcms_c_ampdu_attach(struct brcms_c_info *wlc);
void brcms_c_ampdu_detach(struct ampdu_info *ampdu);
void brcms_c_ampdu_dotxstatus(struct ampdu_info *ampdu, struct scb *scb,
                              struct brcms_exp_tx4 *owner,
			      struct sk_buff *p, struct tx_status *txs,
			      struct brcms_dma_tx_completion *done,
                         const struct brcms_txs_pair *pair);
void brcms_c_ampdu_macaddr_upd(struct brcms_c_info *wlc);
void brcms_c_ampdu_shm_upd(struct ampdu_info *ampdu);

#endif				/* _BRCM_AMPDU_H_ */
