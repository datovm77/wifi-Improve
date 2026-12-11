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

#ifndef	_BRCM_DMA_H_
#define	_BRCM_DMA_H_

#include <linux/delay.h>
#include <linux/skbuff.h>
#include "types.h"		/* forward structure declarations */
#include "tx_continue.h"
#include "txstatus.h"

struct scb;
struct ieee80211_hw;
struct dma_pub;
struct tx_status;
struct brcms_hardware;
/* wl->lock; ready never retires state or grants physical stop permission. */
bool dma_tx_grant_ready(struct brcms_hardware *hw);
bool dma_native_before_pending(struct brcms_hardware *hw, const void *sta,
                               u16 slot, u32 generation, u64 cutoff);
bool dma_tx_skb_cpu_only(struct brcms_hardware *hw, const struct sk_buff *skb);
void dma_tx_grant_retire(struct brcms_hardware *hw);
void dma_tx_grant_stop_retire(struct brcms_hardware *hw);
void dma_native_kick(struct brcms_hardware *hw);
bool dma_native_drained(struct brcms_hardware *hw);
void dma_native_raw_release(struct brcms_hardware *hw);
void dma_native_pending_purge(struct brcms_hardware *hw);
/* wl->lock; call while the STA object is still alive, before invalidation. */
int dma_native_cancel_sta(struct brcms_hardware *hw, const void *sta);
bool dma_native_ps_pending(struct brcms_hardware *hw);
int dma_native_ps_handoff(struct brcms_hardware *hw);

/* Bounded validation namespace: token zero detects uninstrumented BE traffic.
 * Tokens are never reused, including across reset/init, for this attachment. */
#define BRCMS_FID_MAX_TOKEN 1023
#define BRCMS_FID_MAX_MEMBERS 32
struct brcms_dma_tx_completion {
	u64 grant_serial;
	struct brcms_core_report_token reports[BRCMS_FID_MAX_MEMBERS];
	u32 reports_queued, reports_released;
	struct brcms_cont_ref cont[BRCMS_FID_MAX_MEMBERS];
	u64 host_ids[BRCMS_FID_MAX_MEMBERS];
	bool reusable;
	struct sk_buff *frames[BRCMS_FID_MAX_MEMBERS];
	u16 tokens[BRCMS_FID_MAX_MEMBERS];
	u16 fids[BRCMS_FID_MAX_MEMBERS];
	u16 frame_controls[BRCMS_FID_MAX_MEMBERS];
	unsigned int count;
	unsigned int processed;
	u32 handled; /* each CPU skb has been handed off or explicitly held */
	u32 s1, s2;
};

/* wl->lock; physical report routing and successful CPU retry retention. */
int dma_fid_report_tx(struct brcms_c_info *wlc, struct brcms_dma_tx_completion *done,
        unsigned int member, struct sk_buff *skb);
int dma_fid_report_cpu(struct brcms_c_info *wlc, struct brcms_dma_tx_completion *done,
        unsigned int member, struct sk_buff *skb);
bool dma_fid_blocked(struct dma_pub *pub);
/* Software ownership only; no MMIO and no physical-stop permission. */
bool dma_fid_reports_pending(struct dma_pub *pub);
/* Terminal software ledger only. Counts do not imply ACK or a stop permit. */
struct brcms_dma_tx_accounting {
	u32 fifo, descriptors, ring_pending, ring_skb, posted_tickets, report_tickets;
	u32 retired_tickets, aborted_tickets, cpu_held, staged_skb;
	u32 inconsistencies;
	bool ledger_present, fault;
};
void dma_tx_accounting(struct dma_pub *pub, struct brcms_dma_tx_accounting *out);
/* Already CPU-owned after reclaim; never call on a DMA-owned skb. */
void dma_txs_cpu_hold(struct dma_pub *pub, struct sk_buff *skb);
void dma_fid_detach_cleanup(struct dma_pub *pub);
int dma_fid_status_prepare(struct dma_pub *pub, struct tx_status *txs,
			   struct brcms_dma_tx_completion *done);
void dma_fid_status_finish(struct dma_pub *pub,
			   struct brcms_dma_tx_completion *done);
/* map/unmap direction */
#define	DMA_TX	1		/* TX direction for DMA */
#define	DMA_RX	2		/* RX direction for DMA */

/* DMA structure:
 *  support two DMA engines: 32 bits address or 64 bit addressing
 *  basic DMA register set is per channel(transmit or receive)
 *  a pair of channels is defined for convenience
 */

/* 32 bits addressing */

struct dma32diag {	/* diag access */
	u32 fifoaddr;	/* diag address */
	u32 fifodatalow;	/* low 32bits of data */
	u32 fifodatahigh;	/* high 32bits of data */
	u32 pad;		/* reserved */
};

/* 64 bits addressing */

/* dma registers per channel(xmt or rcv) */
struct dma64regs {
	u32 control;	/* enable, et al */
	u32 ptr;	/* last descriptor posted to chip */
	u32 addrlow;	/* desc ring base address low 32-bits (8K aligned) */
	u32 addrhigh;	/* desc ring base address bits 63:32 (8K aligned) */
	u32 status0;	/* current descriptor, xmt state */
	u32 status1;	/* active descriptor, xmt error */
};

/* range param for dma_getnexttxp() and dma_txreclaim */
enum txd_range {
	DMA_RANGE_ALL = 1,
	DMA_RANGE_TRANSMITTED,
	DMA_RANGE_TRANSFERED
};

/*
 * Exported data structure (read-only)
 */
/* export structure */
struct dma_pub {
	uint txavail;		/* # free tx descriptors */
	uint dmactrlflags;	/* dma control flags */

	/* rx error counters */
	uint rxgiants;		/* rx giant frames */
	uint rxnobuf;		/* rx out of dma descriptors */
	/* tx error counters */
	uint txnobuf;		/* tx out of dma descriptors */
};

extern struct dma_pub *dma_attach(char *name, struct brcms_c_info *wlc,
				  uint txregbase, uint rxregbase,
				  uint ntxd, uint nrxd,
				  uint rxbufsize, int rxextheadroom,
				  uint nrxpost, uint rxoffset);

int dma_rxinit(struct dma_pub *pub);
/* Optional count of proven completions. Initialize to zero per locked
 * gather and discard before refill, reset or dropping the lock. */
int dma_rx(struct dma_pub *pub, struct sk_buff_head *skb_list, unsigned int *completed);
bool dma_rxfill(struct dma_pub *pub);
void brcms_dma_fence_epoch_init(void);
bool dma_tx_publish_allowed(struct dma_pub *pub);
int dma_tx_completion_snapshot(struct dma_pub *pub, u32 *status0);
bool dma_memory_safe(struct dma_pub *pub);
void dma_stop_invalidate(struct dma_pub *pub, int error);
int dma_verify_stopped(struct dma_pub *pub);
bool dma_rxreset(struct dma_pub *pub);
bool dma_txreset(struct dma_pub *pub);
int dma_txinit(struct dma_pub *pub);
/* Consumes p0 on every return; the result never returns skb ownership. */
int dma_txfast(struct brcms_c_info *wlc, struct dma_pub *pub,
	       struct sk_buff *p0);
/* Atomic, all-or-none four descriptor publication. Caller owns on error. */
int dma_stream_prepare(struct dma_pub *pub);
int dma_cont_try_submit(struct dma_pub *pub, struct sk_buff *skb,
			const struct brcms_cont_ref *ref);
int dma_tx4_submit(struct dma_pub *pub, struct sk_buff *frames[],
			   unsigned int count, struct scb *scb,
			   struct ieee80211_sta *sta, u32 *last_mcs, u32 cookie);
/* Discard only software-owned AMPDU retries from the legacy staging queue.
 * Must hold wl->lock, caller verifies that cookie identifies active owner.
 */
bool dma_ampdu_staged(struct dma_pub *pub);
int dma_ampdu_abort_unposted(struct dma_pub *pub, u32 cookie,
                             struct ieee80211_hw *hw);
int dma_ampdu_take_unposted(struct dma_pub *pub, struct brcms_exp_tx4 *owner);
void dma_txflush(struct dma_pub *pub);
int dma_txpending(struct dma_pub *pub);
bool dma_tx_retry_ready(struct dma_pub *pub);
void dma_kick_tx(struct dma_pub *pub);
void dma_txsuspend(struct dma_pub *pub);
bool dma_txsuspended(struct dma_pub *pub);
void dma_txresume(struct dma_pub *pub);
void dma_txreclaim(struct dma_pub *pub, enum txd_range range);
void dma_rxreclaim(struct dma_pub *pub);
bool dma_detach(struct dma_pub *pub);
unsigned long dma_getvar(struct dma_pub *pub, const char *name);
struct sk_buff *dma_getnexttxp(struct dma_pub *pub, enum txd_range range);
void dma_counterreset(struct dma_pub *pub);

void dma_walk_packets(struct dma_pub *dmah, void (*callback_fnc)
		      (void *pkt, void *arg_a), void *arg_a);

/*
 * DMA(Bug) on bcm47xx chips seems to declare that the packet is ready, but
 * the packet length is not updated yet (by DMA) on the expected time.
 * Workaround is to hold processor till DMA updates the length, and stay off
 * the bus to allow DMA update the length in buffer
 */
static inline void dma_spin_for_len(uint len, struct sk_buff *head)
{
#if defined(CONFIG_BCM47XX)
	if (!len) {
		while (!(len = *(u16 *) KSEG1ADDR(head->data)))
			udelay(1);

		*(u16 *) (head->data) = cpu_to_le16((u16) len);
	}
#endif				/* defined(CONFIG_BCM47XX) */
}

#endif				/* _BRCM_DMA_H_ */
