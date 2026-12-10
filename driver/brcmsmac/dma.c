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

#include <linux/slab.h>
#include <linux/delay.h>
#include <linux/pci.h>
#include <linux/module.h>
#include <linux/ktime.h>
#include <net/cfg80211.h>
#include <net/mac80211.h>

#include <brcmu_utils.h>
#include <aiutils.h>
#include "types.h"
#include "main.h"
#include "mac80211_if.h"
#include "dma.h"
#include "dma_fence.h"
#include "soc.h"
#include "scb.h"
#include "ampdu.h"
#include "debug.h"
#include "brcms_trace_events.h"

/*
 * dma register field offset calculation
 */
#define DMA64REGOFFS(field)		offsetof(struct dma64regs, field)
#define DMA64TXREGOFFS(di, field)	(di->d64txregbase + DMA64REGOFFS(field))
#define DMA64RXREGOFFS(di, field)	(di->d64rxregbase + DMA64REGOFFS(field))

/*
 * DMA hardware requires each descriptor ring to be 8kB aligned, and fit within
 * a contiguous 8kB physical address.
 */
#define D64RINGALIGN_BITS	13
#define	D64MAXRINGSZ		(1 << D64RINGALIGN_BITS)
#define	D64RINGALIGN		(1 << D64RINGALIGN_BITS)

#define	D64MAXDD	(D64MAXRINGSZ / sizeof(struct dma64desc))

/* transmit channel control */
#define	D64_XC_XE		0x00000001	/* transmit enable */
#define	D64_XC_SE		0x00000002	/* transmit suspend request */
#define	D64_XC_LE		0x00000004	/* loopback enable */
#define	D64_XC_FL		0x00000010	/* flush request */
#define	D64_XC_PD		0x00000800	/* parity check disable */
#define	D64_XC_AE		0x00030000	/* address extension bits */
#define	D64_XC_AE_SHIFT		16

/* transmit descriptor table pointer */
#define	D64_XP_LD_MASK		0x00000fff	/* last valid descriptor */

/* transmit channel status */
#define	D64_XS0_CD_MASK		0x00001fff	/* current descriptor pointer */
#define	D64_XS0_XS_MASK		0xf0000000	/* transmit state */
#define	D64_XS0_XS_SHIFT		28
#define	D64_XS0_XS_DISABLED	0x00000000	/* disabled */
#define	D64_XS0_XS_ACTIVE	0x10000000	/* active */
#define	D64_XS0_XS_IDLE		0x20000000	/* idle wait */
#define	D64_XS0_XS_STOPPED	0x30000000	/* stopped */
#define	D64_XS0_XS_SUSP		0x40000000	/* suspend pending */

#define	D64_XS1_AD_MASK		0x00001fff	/* active descriptor */
#define	D64_XS1_XE_MASK		0xf0000000	/* transmit errors */
#define	D64_XS1_XE_SHIFT		28
#define	D64_XS1_XE_NOERR	0x00000000	/* no error */
#define	D64_XS1_XE_DPE		0x10000000	/* descriptor protocol error */
#define	D64_XS1_XE_DFU		0x20000000	/* data fifo underrun */
#define	D64_XS1_XE_DTE		0x30000000	/* data transfer error */
#define	D64_XS1_XE_DESRE	0x40000000	/* descriptor read error */
#define	D64_XS1_XE_COREE	0x50000000	/* core error */

/* receive channel control */
/* receive enable */
#define	D64_RC_RE		0x00000001
/* receive frame offset */
#define	D64_RC_RO_MASK		0x000000fe
#define	D64_RC_RO_SHIFT		1
/* direct fifo receive (pio) mode */
#define	D64_RC_FM		0x00000100
/* separate rx header descriptor enable */
#define	D64_RC_SH		0x00000200
/* overflow continue */
#define	D64_RC_OC		0x00000400
/* parity check disable */
#define	D64_RC_PD		0x00000800
/* address extension bits */
#define	D64_RC_AE		0x00030000
#define	D64_RC_AE_SHIFT		16

/* flags for dma controller */
/* partity enable */
#define DMA_CTRL_PEN		(1 << 0)
/* rx overflow continue */
#define DMA_CTRL_ROC		(1 << 1)
/* allow rx scatter to multiple descriptors */
#define DMA_CTRL_RXMULTI	(1 << 2)
/* Unframed Rx/Tx data */
#define DMA_CTRL_UNFRAMED	(1 << 3)

/* receive descriptor table pointer */
#define	D64_RP_LD_MASK		0x00000fff	/* last valid descriptor */

/* receive channel status */
#define	D64_RS0_CD_MASK		0x00001fff	/* current descriptor pointer */
#define	D64_RS0_RS_MASK		0xf0000000	/* receive state */
#define	D64_RS0_RS_SHIFT		28
#define	D64_RS0_RS_DISABLED	0x00000000	/* disabled */
#define	D64_RS0_RS_ACTIVE	0x10000000	/* active */
#define	D64_RS0_RS_IDLE		0x20000000	/* idle wait */
#define	D64_RS0_RS_STOPPED	0x30000000	/* stopped */
#define	D64_RS0_RS_SUSP		0x40000000	/* suspend pending */

#define	D64_RS1_AD_MASK		0x0001ffff	/* active descriptor */
#define	D64_RS1_RE_MASK		0xf0000000	/* receive errors */
#define	D64_RS1_RE_SHIFT		28
#define	D64_RS1_RE_NOERR	0x00000000	/* no error */
#define	D64_RS1_RE_DPO		0x10000000	/* descriptor protocol error */
#define	D64_RS1_RE_DFU		0x20000000	/* data fifo overflow */
#define	D64_RS1_RE_DTE		0x30000000	/* data transfer error */
#define	D64_RS1_RE_DESRE	0x40000000	/* descriptor read error */
#define	D64_RS1_RE_COREE	0x50000000	/* core error */

/* fifoaddr */
#define	D64_FA_OFF_MASK		0xffff	/* offset */
#define	D64_FA_SEL_MASK		0xf0000	/* select */
#define	D64_FA_SEL_SHIFT	16
#define	D64_FA_SEL_XDD		0x00000	/* transmit dma data */
#define	D64_FA_SEL_XDP		0x10000	/* transmit dma pointers */
#define	D64_FA_SEL_RDD		0x40000	/* receive dma data */
#define	D64_FA_SEL_RDP		0x50000	/* receive dma pointers */
#define	D64_FA_SEL_XFD		0x80000	/* transmit fifo data */
#define	D64_FA_SEL_XFP		0x90000	/* transmit fifo pointers */
#define	D64_FA_SEL_RFD		0xc0000	/* receive fifo data */
#define	D64_FA_SEL_RFP		0xd0000	/* receive fifo pointers */
#define	D64_FA_SEL_RSD		0xe0000	/* receive frame status data */
#define	D64_FA_SEL_RSP		0xf0000	/* receive frame status pointers */

/* descriptor control flags 1 */
#define D64_CTRL_COREFLAGS	0x0ff00000	/* core specific flags */
#define	D64_CTRL1_EOT		((u32)1 << 28)	/* end of descriptor table */
#define	D64_CTRL1_IOC		((u32)1 << 29)	/* interrupt on completion */
#define	D64_CTRL1_EOF		((u32)1 << 30)	/* end of frame */
#define	D64_CTRL1_SOF		((u32)1 << 31)	/* start of frame */

/* descriptor control flags 2 */
/* buffer byte count. real data len must <= 16KB */
#define	D64_CTRL2_BC_MASK	0x00007fff
/* address extension bits */
#define	D64_CTRL2_AE		0x00030000
#define	D64_CTRL2_AE_SHIFT	16
/* parity bit */
#define D64_CTRL2_PARITY	0x00040000

/* control flags in the range [27:20] are core-specific and not defined here */
#define	D64_CTRL_CORE_MASK	0x0ff00000

#define D64_RX_FRM_STS_LEN	0x0000ffff	/* frame length mask */
#define D64_RX_FRM_STS_OVFL	0x00800000	/* RxOverFlow */
#define D64_RX_FRM_STS_DSCRCNT	0x0f000000  /* no. of descriptors used - 1 */
#define D64_RX_FRM_STS_DATATYPE	0xf0000000	/* core-dependent data type */

/*
 * packet headroom necessary to accommodate the largest header
 * in the system, (i.e TXOFF). By doing, we avoid the need to
 * allocate an extra buffer for the header when bridging to WL.
 * There is a compile time check in wlc.c which ensure that this
 * value is at least as big as TXOFF. This value is used in
 * dma_rxfill().
 */

#define BCMEXTRAHDROOM 172

#define	MAXNAMEL	8	/* 8 char names */

/* macros to convert between byte offsets and indexes */
#define	B2I(bytes, type)	((bytes) / sizeof(type))
#define	I2B(index, type)	((index) * sizeof(type))

#define	PCI32ADDR_HIGH		0xc0000000	/* address[31:30] */
#define	PCI32ADDR_HIGH_SHIFT	30	/* address[31:30] */

#define	PCI64ADDR_HIGH		0x80000000	/* address[63] */
#define	PCI64ADDR_HIGH_SHIFT	31	/* address[63] */

/*
 * DMA Descriptor
 * Descriptors are only read by the hardware, never written back.
 */
struct dma64desc {
	__le32 ctrl1;	/* misc control bits & bufcount */
	__le32 ctrl2;	/* buffer count and address extension */
	__le32 addrlow;	/* memory address of the date buffer, bits 31:0 */
	__le32 addrhigh; /* memory address of the date buffer, bits 63:32 */
};

struct brcms_dma_fid_entry {
	u64 grant_serial;
	struct brcms_core_report_token report;
	struct brcms_cont_ref cont;
	u64 host_id; /* software publication generation; never written to wire */
	u64 exposure;
	u16 frame_control;
	bool native;
	struct sk_buff *skb;
	dma_addr_t address;
	unsigned int length;
	u16 fid;
	u16 token;
	u8 ordinal, count, shape;
};

/* dma engine software state */
struct dma_info {
	struct dma_pub dma; /* exported structure */
	struct brcms_dma_direction tx_fence, rx_fence;
	bool quarantined, dmadev_ref;
	u8 tx_fifo;
	char name[MAXNAMEL];	/* callers name for diag msgs */

	struct bcma_device *core;
	struct device *dmadev;

	/* session information for AMPDU */
	struct brcms_ampdu_session ampdu_session;

	bool dma64;	/* this dma engine is operating in 64-bit mode */
	bool addrext;	/* this dma engine supports DmaExtendedAddrChanges */

	/* 64-bit dma tx engine registers */
	uint d64txregbase;
	/* 64-bit dma rx engine registers */
	uint d64rxregbase;
	/* pointer to dma64 tx descriptor ring */
	struct dma64desc *txd64;
	/* pointer to dma64 rx descriptor ring */
	struct dma64desc *rxd64;

	u16 dmadesc_align;	/* alignment requirement for dma descriptors */

	u16 ntxd;		/* # tx descriptors tunable */
	u16 txin;		/* index of next descriptor to reclaim */
	u16 txout;		/* index of next descriptor to post */
	/* pointer to parallel array of pointers to packets */
	struct sk_buff **txp;
	/* All BE publishers share this physical namespace, independent of owners.
	 * Neither txinit nor forced reclaim clears tokens/tombstones. */
	struct brcms_dma_fid_entry *fid_ring;
	u8 fid_state[BRCMS_FID_MAX_TOKEN + 1];
	u64 fid_ids[BRCMS_FID_MAX_TOKEN + 1]; /* CPU report tickets outlive ring reuse */
	u16 fid_next;
	u64 fid_serial;
	bool fid_fault;
	struct sk_buff_head fid_cpu_hold;
	/* Aligned physical address of descriptor ring */
	dma_addr_t txdpa;
	/* Original physical address of descriptor ring */
	dma_addr_t txdpaorig;
	u16 txdalign;	/* #bytes added to alloc'd mem to align txd */
	u32 txdalloc;	/* #bytes allocated for the ring */
	u32 xmtptrbase;	/* When using unaligned descriptors, the ptr register
			 * is not just an index, it needs all 13 bits to be
			 * an offset from the addr register.
			 */

	u16 nrxd;	/* # rx descriptors tunable */
	u16 rxin;	/* index of next descriptor to reclaim */
	u16 rxout;	/* index of next descriptor to post */
	/* pointer to parallel array of pointers to packets */
	struct sk_buff **rxp;
	/* Aligned physical address of descriptor ring */
	dma_addr_t rxdpa;
	/* Original physical address of descriptor ring */
	dma_addr_t rxdpaorig;
	u16 rxdalign;	/* #bytes added to alloc'd mem to align rxd */
	u32 rxdalloc;	/* #bytes allocated for the ring */
	u32 rcvptrbase;	/* Base for ptr reg when using unaligned descriptors */

	/* tunables */
	unsigned int rxbufsize;	/* rx buffer size in bytes, not including
				 * the extra headroom
				 */
	uint rxextrahdrroom;	/* extra rx headroom, reverseved to assist upper
				 * stack, e.g. some rx pkt buffers will be
				 * bridged to tx side without byte copying.
				 * The extra headroom needs to be large enough
				 * to fit txheader needs. Some dongle driver may
				 * not need it.
				 */
	uint nrxpost;		/* # rx buffers to keep posted */
	unsigned int rxoffset;	/* rxcontrol offset */
	/* add to get dma address of descriptor ring, low 32 bits */
	uint ddoffsetlow;
	/*   high 32 bits */
	uint ddoffsethigh;
	/* add to get dma address of data buffer, low 32 bits */
	uint dataoffsetlow;
	/*   high 32 bits */
	uint dataoffsethigh;
	/* descriptor base need to be aligned or not */
	bool aligndesc_4k;
};

/* Read-only copied evidence. No getter dereferences a possibly detached di.
 * A row is the last captured transition for one unit/register/direction, not
 * a simultaneous hardware snapshot. read_valid distinguishes stale raw bits. */
#define BRCMS_DMA_REPORTS 32
struct brcms_dma_report {
 bool used;
 u32 unit, base, direction;
 u64 sequence, ns;
 struct brcms_dma_direction fence;
};
static struct brcms_dma_report dma_reports[BRCMS_DMA_REPORTS];
static DEFINE_SPINLOCK(dma_report_lock);
static u64 dma_report_sequence;
static u64 dma_fence_module_epoch_ns;

void brcms_dma_fence_epoch_init(void)
{
 dma_fence_module_epoch_ns = ktime_get_ns();
}
static bool dma_report_overflow;

static void dma_fence_record(struct dma_info *di, bool tx)
{
 struct brcms_c_info *wlc = di->ampdu_session.wlc;
 u32 unit = wlc && wlc->pub ? wlc->pub->unit : U32_MAX;
 u32 base = tx ? di->d64txregbase : di->d64rxregbase;
 unsigned int i;
 unsigned long flags;
 spin_lock_irqsave(&dma_report_lock, flags);
 for (i = 0; i < BRCMS_DMA_REPORTS; i++) {
  struct brcms_dma_report *row = &dma_reports[i];
  if (!row->used || (row->unit == unit && row->base == base && row->direction == !tx)) {
   row->used = true;
   row->unit = unit;
   row->base = base;
   row->direction = !tx;
   row->sequence = ++dma_report_sequence;
   row->ns = ktime_get_ns();
   row->fence = tx ? di->tx_fence : di->rx_fence;
   break;
  }
 }
 if (i == BRCMS_DMA_REPORTS)
  dma_report_overflow = true;
 spin_unlock_irqrestore(&dma_report_lock, flags);
}

static int dma_fence_snapshot_get(char *buffer, const struct kernel_param *kp)
{
 unsigned long flags;
 unsigned int i;
 int len;
 bool comma = false, truncated = false;
 u64 begin = ktime_get_ns();
 (void)kp;
 spin_lock_irqsave(&dma_report_lock, flags);
 len = scnprintf(buffer, PAGE_SIZE,
  "{\"schema\":1,\"module_epoch_ns\":%llu,\"begin_ns\":%llu,\"sequence\":%llu,\"overflow\":%s,"
  "\"states\":[\"never\",\"running\",\"stopping\",\"stopped\",\"unknown\",\"gone\"],"
  "\"fields\":[\"unit\",\"regbase\",\"rx1_tx0\",\"seq\",\"ns\",\"state\","
  "\"exposure\",\"permit\",\"error\",\"status_raw\",\"control_raw\",\"read_valid\"],\"rows\":[",
  dma_fence_module_epoch_ns, begin, dma_report_sequence, dma_report_overflow ? "true" : "false");
 for (i = 0; i < BRCMS_DMA_REPORTS; i++) {
  struct brcms_dma_report *row = &dma_reports[i];
  if (!row->used)
   continue;
  if (len > PAGE_SIZE - 380) { truncated = true; break; }
  len += scnprintf(buffer + len, PAGE_SIZE - len,
   "%s[%u,%u,%u,%llu,%llu,%u,%llu,%llu,%d,%u,%u,%u]", comma ? "," : "",
   row->unit, row->base, row->direction, row->sequence, row->ns, row->fence.state,
   row->fence.exposure, row->fence.permit, row->fence.error,
   row->fence.status, row->fence.control, row->fence.read_valid);
  comma = true;
 }
 spin_unlock_irqrestore(&dma_report_lock, flags);
 return len + scnprintf(buffer + len, PAGE_SIZE - len,
  "],\"truncated\":%s,\"end_ns\":%llu}\n", truncated ? "true" : "false", ktime_get_ns());
}
static const struct kernel_param_ops dma_fence_snapshot_ops = {.get = dma_fence_snapshot_get};
module_param_cb(dma_fence_snapshot, &dma_fence_snapshot_ops, NULL, 0444);
MODULE_PARM_DESC(dma_fence_snapshot, "Copied per-engine checked stop evidence; no MMIO in getter");

/* Each DMA instance owns its permit. No caller can pass a boolean stop proof. */
/* CPU ownership ambiguity survives a successful physical stop. */
static bool dma_host_ownership_known(const struct dma_info *di)
{
 const struct brcms_c_info *wlc = di->ampdu_session.wlc;
 return !wlc || !wlc->hw->txs.runtime || !wlc->hw->txs.runtime->native_queue_unknown;
}

static bool dma_direction_safe(const struct brcms_dma_direction *f)
{
 return (f->state == BRCMS_DMA_NEVER && !f->exposure && !f->permit) ||
        (f->state == BRCMS_DMA_STOPPED && f->permit == f->exposure && !f->error);
}

static int dma_fail(struct dma_info *di, struct brcms_dma_direction *f, int error)
{
 struct brcms_c_info *wlc = di->ampdu_session.wlc;
 f->error = error ? error : -EIO;
 if (f->exposure)
  f->state = error == -ENODEV ? BRCMS_DMA_GONE : BRCMS_DMA_UNKNOWN;
 if (wlc && wlc->hw && !wlc->hw->dma_error) {
  wlc->hw->dma_error = f->error;
  if (wlc->wl->experimental_tx4_enabled)
   brcms_exp_tx4_poison(wlc, "DMA stop/access fence failed; resources retained");
 }
 dma_fence_record(di, f == &di->tx_fence);
 return f->error;
}

void dma_stop_invalidate(struct dma_pub *pub, int error)
{
 struct dma_info *di = container_of(pub, struct dma_info, dma);
 if (di->tx_fence.state != BRCMS_DMA_NEVER)
  dma_fail(di, &di->tx_fence, error);
 if (di->rx_fence.state != BRCMS_DMA_NEVER)
  dma_fail(di, &di->rx_fence, error);
}

bool dma_memory_safe(struct dma_pub *pub)
{
 struct dma_info *di = container_of(pub, struct dma_info, dma);
 return !di->quarantined && dma_host_ownership_known(di) && dma_direction_safe(&di->tx_fence) &&
        dma_direction_safe(&di->rx_fence);
}

static bool dma_operational(struct dma_info *di, bool tx)
{
 struct brcms_c_info *wlc = di->ampdu_session.wlc;
 struct brcms_dma_direction *f = tx ? &di->tx_fence : &di->rx_fence;
 return !di->quarantined && wlc && !wlc->hw->dma_pm_blocked && !wlc->hw->dma_error &&
        !wlc->hw->start_abort_error && !brcms_txs_access_lost(wlc->hw) &&
        (!tx || (brcms_txs_publish_allowed(wlc->hw) &&
                 (!brcms_txs_native_profile(wlc->hw) || di->fid_ring))) &&
        (!tx || !wlc->hw->di[TX_AC_BE_FIFO] ||
         !dma_fid_blocked(wlc->hw->di[TX_AC_BE_FIFO])) &&
        f->state == BRCMS_DMA_RUNNING && !f->error;
}

bool dma_tx_publish_allowed(struct dma_pub *pub)
{
 return dma_operational(container_of(pub, struct dma_info, dma), true);
}

/* One checked read per physical completion, before any pop/unmap/ACK.
 * FID preflight consumes this snapshot; it cannot bypass the stop fence. */
static bool dma_completion_allowed(struct dma_info *di)
{
 struct brcms_c_info *wlc = di->ampdu_session.wlc;
 struct brcms_hardware *hw;
 if (!wlc)
  return false;
 hw = wlc->hw;
 if (!brcms_txs_completion_service(hw))
  return dma_operational(di, true);
 return !di->quarantined && !hw->dma_error && !hw->dma_pm_blocked &&
        !hw->start_abort_error && !brcms_txs_access_lost(hw) && !di->fid_fault &&
        di->tx_fence.state == BRCMS_DMA_RUNNING && !di->tx_fence.error;
}

int dma_tx_completion_snapshot(struct dma_pub *pub, u32 *status0)
{
 struct dma_info *di = container_of(pub, struct dma_info, dma);
 u32 raw, state;
 int error;
 if (!status0 || !dma_completion_allowed(di))
  return -EIO;
 error = brcms_dma_access_begin(di->core);
 if (error) {
  brcms_err(di->core, "DMA completion reject phase=begin base=%u error=%d sampled=0\n",
            di->d64txregbase, error);
  return dma_fail(di, &di->tx_fence, error);
 }
 raw = bcma_read32(di->core, DMA64TXREGOFFS(di, status0));
 state = raw & D64_XS0_XS_MASK;
 error = brcms_dma_access_verify(di->core);
 /* Diagnostic only: use the already sampled word, no additional MMIO.
  * sampled=1 is not a successful access/stop proof. The unchanged failure
  * path retains every owner; subsequent calls fail the gate above. */
 if (error) {
  brcms_err(di->core, "DMA completion reject phase=verify base=%u error=%d sampled=1 status0=%08x\n",
            di->d64txregbase, error, raw);
  return dma_fail(di, &di->tx_fence, error);
 }
 if (raw == U32_MAX || state < D64_XS0_XS_ACTIVE || state > D64_XS0_XS_SUSP) {
  brcms_err(di->core, "DMA completion reject phase=status base=%u error=%d sampled=1 status0=%08x\n",
            di->d64txregbase, -EIO, raw);
  return dma_fail(di, &di->tx_fence, -EIO);
 }
 *status0 = raw;
 return 0;
}

static int dma_expose(struct dma_info *di, struct brcms_dma_direction *f)
{
 bool tx = f == &di->tx_fence;
 u32 base = tx ? di->d64txregbase : di->d64rxregbase;
 u32 mask = tx ? D64_XS0_XS_MASK : D64_RS0_RS_MASK;
 u32 disabled = tx ? D64_XS0_XS_DISABLED : D64_RS0_RS_DISABLED;
 u32 enable = tx ? D64_XC_XE : D64_RC_RE;
 u32 raw, control;
 int error;
 if (!dma_direction_safe(f) || f->error || di->quarantined ||
     (di->ampdu_session.wlc && (di->ampdu_session.wlc->hw->dma_error ||
                                di->ampdu_session.wlc->hw->dma_pm_blocked ||
                                di->ampdu_session.wlc->hw->start_abort_error ||
                                (tx && brcms_txs_halted(di->ampdu_session.wlc->hw)))))
  return -EIO;
 error = brcms_dma_access_begin(di->core);
 if (error)
  return dma_fail(di, f, error);
 /* NEVER means our allocation was not exposed; it does not certify the
  * physical engine. Recheck disabled before changing any index or base. */
 raw = bcma_read32(di->core, base + DMA64REGOFFS(status0));
 control = bcma_read32(di->core, base + DMA64REGOFFS(control));
 error = brcms_dma_access_verify(di->core);
 if (error || raw == U32_MAX || control == U32_MAX ||
     (raw & mask) != disabled || (control & enable))
  return dma_fail(di, f, error ? error : -EIO);
 if (f->exposure == U64_MAX)
  return dma_fail(di, f, -EOVERFLOW);
 /* Before the first base-address or enable write, not after publication. */
 f->exposure++;
 f->permit = 0;
 f->state = BRCMS_DMA_RUNNING;
 f->read_valid = 0;
 dma_fence_record(di, f == &di->tx_fence);
 return 0;
}


/* Check for odd number of 1's */
static u32 parity32(__le32 data)
{
	/* no swap needed for counting 1's */
	u32 par_data = *(u32 *)&data;

	par_data ^= par_data >> 16;
	par_data ^= par_data >> 8;
	par_data ^= par_data >> 4;
	par_data ^= par_data >> 2;
	par_data ^= par_data >> 1;

	return par_data & 1;
}

static bool dma64_dd_parity(struct dma64desc *dd)
{
	return parity32(dd->addrlow ^ dd->addrhigh ^ dd->ctrl1 ^ dd->ctrl2);
}

/* descriptor bumping functions */

static uint xxd(uint x, uint n)
{
	return x & (n - 1); /* faster than %, but n must be power of 2 */
}

static uint txd(struct dma_info *di, uint x)
{
	return xxd(x, di->ntxd);
}

static uint rxd(struct dma_info *di, uint x)
{
	return xxd(x, di->nrxd);
}

static uint nexttxd(struct dma_info *di, uint i)
{
	return txd(di, i + 1);
}

static uint prevtxd(struct dma_info *di, uint i)
{
	return txd(di, i - 1);
}

static uint nextrxd(struct dma_info *di, uint i)
{
	return rxd(di, i + 1);
}

static uint ntxdactive(struct dma_info *di, uint h, uint t)
{
	return txd(di, t-h);
}

static uint nrxdactive(struct dma_info *di, uint h, uint t)
{
	return rxd(di, t-h);
}

static uint _dma_ctrlflags(struct dma_info *di, uint mask, uint flags)
{
	uint dmactrlflags;

	if (di == NULL)
		return 0;

	dmactrlflags = di->dma.dmactrlflags;
	dmactrlflags &= ~mask;
	dmactrlflags |= flags;

	/* If trying to enable parity, check if parity is actually supported */
	if (dmactrlflags & DMA_CTRL_PEN) {
		u32 control;

		control = bcma_read32(di->core, DMA64TXREGOFFS(di, control));
		bcma_write32(di->core, DMA64TXREGOFFS(di, control),
		      control | D64_XC_PD);
		if (bcma_read32(di->core, DMA64TXREGOFFS(di, control)) &
		    D64_XC_PD)
			/* We *can* disable it so it is supported,
			 * restore control register
			 */
			bcma_write32(di->core, DMA64TXREGOFFS(di, control),
				     control);
		else
			/* Not supported, don't allow it to be enabled */
			dmactrlflags &= ~DMA_CTRL_PEN;
	}

	di->dma.dmactrlflags = dmactrlflags;

	return dmactrlflags;
}

static bool _dma64_addrext(struct dma_info *di, uint ctrl_offset)
{
	u32 w;
	bcma_set32(di->core, ctrl_offset, D64_XC_AE);
	w = bcma_read32(di->core, ctrl_offset);
	bcma_mask32(di->core, ctrl_offset, ~D64_XC_AE);
	return (w & D64_XC_AE) == D64_XC_AE;
}

/*
 * return true if this dma engine supports DmaExtendedAddrChanges,
 * otherwise false
 */
static bool _dma_isaddrext(struct dma_info *di)
{
	/* DMA64 supports full 32- or 64-bit operation. AE is always valid */

	/* not all tx or rx channel are available */
	if (di->d64txregbase != 0) {
		if (!_dma64_addrext(di, DMA64TXREGOFFS(di, control)))
			brcms_dbg_dma(di->core,
				      "%s: DMA64 tx doesn't have AE set\n",
				      di->name);
		return true;
	} else if (di->d64rxregbase != 0) {
		if (!_dma64_addrext(di, DMA64RXREGOFFS(di, control)))
			brcms_dbg_dma(di->core,
				      "%s: DMA64 rx doesn't have AE set\n",
				      di->name);
		return true;
	}

	return false;
}

static bool _dma_descriptor_align(struct dma_info *di)
{
	u32 addrl;

	/* Check to see if the descriptors need to be aligned on 4K/8K or not */
	if (di->d64txregbase != 0) {
		bcma_write32(di->core, DMA64TXREGOFFS(di, addrlow), 0xff0);
		addrl = bcma_read32(di->core, DMA64TXREGOFFS(di, addrlow));
		if (addrl != 0)
			return false;
	} else if (di->d64rxregbase != 0) {
		bcma_write32(di->core, DMA64RXREGOFFS(di, addrlow), 0xff0);
		addrl = bcma_read32(di->core, DMA64RXREGOFFS(di, addrlow));
		if (addrl != 0)
			return false;
	}
	return true;
}

/*
 * Descriptor table must start at the DMA hardware dictated alignment, so
 * allocated memory must be large enough to support this requirement.
 */
static void *dma_alloc_consistent(struct dma_info *di, uint size,
				  u16 align_bits, uint *alloced,
				  dma_addr_t *pap)
{
	if (align_bits) {
		u16 align = (1 << align_bits);
		if (!IS_ALIGNED(PAGE_SIZE, align))
			size += align;
		*alloced = size;
	}
	return dma_alloc_coherent(di->dmadev, size, pap, GFP_ATOMIC);
}

static
u8 dma_align_sizetobits(uint size)
{
	u8 bitpos = 0;
	while (size >>= 1)
		bitpos++;
	return bitpos;
}

/* This function ensures that the DMA descriptor ring will not get allocated
 * across Page boundary. If the allocation is done across the page boundary
 * at the first time, then it is freed and the allocation is done at
 * descriptor ring size aligned location. This will ensure that the ring will
 * not cross page boundary
 */
static void *dma_ringalloc(struct dma_info *di, u32 boundary, uint size,
			   u16 *alignbits, uint *alloced,
			   dma_addr_t *descpa)
{
	void *va;
	u32 desc_strtaddr;
	u32 alignbytes = 1 << *alignbits;

	va = dma_alloc_consistent(di, size, *alignbits, alloced, descpa);

	if (NULL == va)
		return NULL;

	desc_strtaddr = (u32) roundup((unsigned long)va, alignbytes);
	if (((desc_strtaddr + size - 1) & boundary) != (desc_strtaddr
							& boundary)) {
		*alignbits = dma_align_sizetobits(size);
		dma_free_coherent(di->dmadev, *alloced, va, *descpa);
		va = dma_alloc_consistent(di, size, *alignbits,
			alloced, descpa);
	}
	return va;
}

static bool dma64_alloc(struct dma_info *di, uint direction)
{
	u16 size;
	uint ddlen;
	void *va;
	uint alloced = 0;
	u16 align;
	u16 align_bits;

	ddlen = sizeof(struct dma64desc);

	size = (direction == DMA_TX) ? (di->ntxd * ddlen) : (di->nrxd * ddlen);
	align_bits = di->dmadesc_align;
	align = (1 << align_bits);

	if (direction == DMA_TX) {
		va = dma_ringalloc(di, D64RINGALIGN, size, &align_bits,
			&alloced, &di->txdpaorig);
		if (va == NULL) {
			brcms_dbg_dma(di->core,
				      "%s: DMA_ALLOC_CONSISTENT(ntxd) failed\n",
				      di->name);
			return false;
		}
		align = (1 << align_bits);
		di->txd64 = (struct dma64desc *)
					roundup((unsigned long)va, align);
		di->txdalign = (uint) ((s8 *)di->txd64 - (s8 *) va);
		di->txdpa = di->txdpaorig + di->txdalign;
		di->txdalloc = alloced;
	} else {
		va = dma_ringalloc(di, D64RINGALIGN, size, &align_bits,
			&alloced, &di->rxdpaorig);
		if (va == NULL) {
			brcms_dbg_dma(di->core,
				      "%s: DMA_ALLOC_CONSISTENT(nrxd) failed\n",
				      di->name);
			return false;
		}
		align = (1 << align_bits);
		di->rxd64 = (struct dma64desc *)
					roundup((unsigned long)va, align);
		di->rxdalign = (uint) ((s8 *)di->rxd64 - (s8 *) va);
		di->rxdpa = di->rxdpaorig + di->rxdalign;
		di->rxdalloc = alloced;
	}

	return true;
}

static bool _dma_alloc(struct dma_info *di, uint direction)
{
	return dma64_alloc(di, direction);
}

struct dma_pub *dma_attach(char *name, struct brcms_c_info *wlc,
			   uint txregbase, uint rxregbase, uint ntxd, uint nrxd,
			   uint rxbufsize, int rxextheadroom,
			   uint nrxpost, uint rxoffset)
{
	struct si_pub *sih = wlc->hw->sih;
	struct bcma_device *core = wlc->hw->d11core;
	struct dma_info *di;
	u8 rev = core->id.rev;
	uint size;
	struct si_info *sii = container_of(sih, struct si_info, pub);

	if (!wlc->hw->txs.profile_frozen)
		return NULL;
	/* allocate private info structure */
	di = kzalloc(sizeof(*di), GFP_ATOMIC);
	if (di == NULL)
		return NULL;
    brcms_c_ampdu_reset_session(&di->ampdu_session, wlc);
	skb_queue_head_init(&di->fid_cpu_hold);
	di->fid_next = 1;
	di->dma64 =
		((bcma_aread32(core, BCMA_IOST) & SISF_DMA64) == SISF_DMA64);

	/* init dma reg info */
	di->core = core;
	di->d64txregbase = txregbase;
	di->d64rxregbase = rxregbase;
    di->tx_fifo = NFIFO;
    if (ntxd) {
        unsigned int fifo;
        for (fifo = 0; fifo < NFIFO; fifo++)
            if (txregbase == offsetof(struct d11regs, fifo64regs[0].dmaxmt) +
                fifo * sizeof(((struct d11regs *)0)->fifo64regs[0]))
                di->tx_fifo = fifo;
    }

    {
        u32 txs = 0, txc = 0, rxs = 0, rxc = 0;
        int error = brcms_dma_access_begin(core);
        if (!error && ntxd) {
            txs = bcma_read32(core, txregbase + DMA64REGOFFS(status0));
            txc = bcma_read32(core, txregbase + DMA64REGOFFS(control));
            if (txs == U32_MAX || (txs & D64_XS0_XS_MASK) != D64_XS0_XS_DISABLED ||
                txc == U32_MAX || (txc & D64_XC_XE))
                error = -EIO;
        }
        if (!error && nrxd) {
            rxs = bcma_read32(core, rxregbase + DMA64REGOFFS(status0));
            rxc = bcma_read32(core, rxregbase + DMA64REGOFFS(control));
            if (rxs == U32_MAX || (rxs & D64_RS0_RS_MASK) != D64_RS0_RS_DISABLED ||
                rxc == U32_MAX || (rxc & D64_RC_RE))
                error = -EIO;
        }
        if (!error)
            error = brcms_dma_access_verify(core);
        if (error) {
            dma_fail(di, &di->tx_fence, error);
            goto fail;
        }
    }
	/*
	 * Default flags (which can be changed by the driver calling
	 * dma_ctrlflags before enable): For backwards compatibility
	 * both Rx Overflow Continue and Parity are DISABLED.
	 */
	_dma_ctrlflags(di, DMA_CTRL_ROC | DMA_CTRL_PEN, 0);

	brcms_dbg_dma(di->core, "%s: %s flags 0x%x ntxd %d nrxd %d "
		      "rxbufsize %d rxextheadroom %d nrxpost %d rxoffset %d "
		      "txregbase %u rxregbase %u\n", name, "DMA64",
		      di->dma.dmactrlflags, ntxd, nrxd, rxbufsize,
		      rxextheadroom, nrxpost, rxoffset, txregbase, rxregbase);

	/* make a private copy of our callers name */
	strscpy(di->name, name, sizeof(di->name));

	di->dmadev = core->dma_dev;
	get_device(di->dmadev);
	di->dmadev_ref = true;

	/* save tunables */
	di->ntxd = (u16) ntxd;
	di->nrxd = (u16) nrxd;

	/* the actual dma size doesn't include the extra headroom */
	di->rxextrahdrroom =
	    (rxextheadroom == -1) ? BCMEXTRAHDROOM : rxextheadroom;
	if (rxbufsize > BCMEXTRAHDROOM)
		di->rxbufsize = (u16) (rxbufsize - di->rxextrahdrroom);
	else
		di->rxbufsize = (u16) rxbufsize;

	di->nrxpost = (u16) nrxpost;
	di->rxoffset = (u8) rxoffset;

	/*
	 * figure out the DMA physical address offset for dd and data
	 *     PCI/PCIE: they map silicon backplace address to zero
	 *     based memory, need offset
	 *     Other bus: use zero SI_BUS BIGENDIAN kludge: use sdram
	 *     swapped region for data buffer, not descriptor
	 */
	di->ddoffsetlow = 0;
	di->dataoffsetlow = 0;
	/* for pci bus, add offset */
	if (sii->icbus->hosttype == BCMA_HOSTTYPE_PCI) {
		/* add offset for pcie with DMA64 bus */
		di->ddoffsetlow = 0;
		di->ddoffsethigh = SI_PCIE_DMA_H32;
	}
	di->dataoffsetlow = di->ddoffsetlow;
	di->dataoffsethigh = di->ddoffsethigh;

	/* WAR64450 : DMACtl.Addr ext fields are not supported in SDIOD core. */
	if ((core->id.id == BCMA_CORE_SDIO_DEV)
	    && ((rev > 0) && (rev <= 2)))
		di->addrext = false;
	else if ((core->id.id == BCMA_CORE_I2S) &&
		 ((rev == 0) || (rev == 1)))
		di->addrext = false;
	else
		di->addrext = _dma_isaddrext(di);

	/* does the descriptor need to be aligned and if yes, on 4K/8K or not */
	di->aligndesc_4k = _dma_descriptor_align(di);
	if (di->aligndesc_4k) {
		di->dmadesc_align = D64RINGALIGN_BITS;
		if ((ntxd < D64MAXDD / 2) && (nrxd < D64MAXDD / 2))
			/* for smaller dd table, HW relax alignment reqmnt */
			di->dmadesc_align = D64RINGALIGN_BITS - 1;
	} else {
		di->dmadesc_align = 4;	/* 16 byte alignment */
	}

	brcms_dbg_dma(di->core, "DMA descriptor align_needed %d, align %d\n",
		      di->aligndesc_4k, di->dmadesc_align);

	/* allocate tx packet pointer vector */
	if (ntxd) {
		size = ntxd * sizeof(void *);
		di->txp = kzalloc(size, GFP_ATOMIC);
		if (di->txp == NULL)
			goto fail;
		if (brcms_txs_native_profile(wlc->hw) || txregbase == offsetof(struct d11regs,
					 fifo64regs[TX_AC_BE_FIFO].dmaxmt)) {
			di->fid_ring = kcalloc(ntxd, sizeof(*di->fid_ring), GFP_ATOMIC);
			if (!di->fid_ring)
				goto fail;
		}
	}

	/* allocate rx packet pointer vector */
	if (nrxd) {
		size = nrxd * sizeof(void *);
		di->rxp = kzalloc(size, GFP_ATOMIC);
		if (di->rxp == NULL)
			goto fail;
	}

	/*
	 * allocate transmit descriptor ring, only need ntxd descriptors
	 * but it must be aligned
	 */
	if (ntxd) {
		if (!_dma_alloc(di, DMA_TX))
			goto fail;
	}

	/*
	 * allocate receive descriptor ring, only need nrxd descriptors
	 * but it must be aligned
	 */
	if (nrxd) {
		if (!_dma_alloc(di, DMA_RX))
			goto fail;
	}

	if ((di->ddoffsetlow != 0) && !di->addrext) {
		if (di->txdpa > SI_PCI_DMA_SZ) {
			brcms_dbg_dma(di->core,
				      "%s: txdpa 0x%x: addrext not supported\n",
				      di->name, (u32)di->txdpa);
			goto fail;
		}
		if (di->rxdpa > SI_PCI_DMA_SZ) {
			brcms_dbg_dma(di->core,
				      "%s: rxdpa 0x%x: addrext not supported\n",
				      di->name, (u32)di->rxdpa);
			goto fail;
		}
	}

	/* Initialize AMPDU session */
	brcms_c_ampdu_reset_session(&di->ampdu_session, wlc);

	brcms_dbg_dma(di->core,
		      "ddoffsetlow 0x%x ddoffsethigh 0x%x dataoffsetlow 0x%x dataoffsethigh 0x%x addrext %d\n",
		      di->ddoffsetlow, di->ddoffsethigh,
		      di->dataoffsetlow, di->dataoffsethigh,
		      di->addrext);

	return (struct dma_pub *) di;

 fail:
	dma_detach((struct dma_pub *)di);
	return NULL;
}

static inline void
dma64_dd_upd(struct dma_info *di, struct dma64desc *ddring,
	     dma_addr_t pa, uint outidx, u32 *flags, u32 bufcount)
{
	u32 ctrl2 = bufcount & D64_CTRL2_BC_MASK;

	/* PCI bus with big(>1G) physical address, use address extension */
	if ((di->dataoffsetlow == 0) || !(pa & PCI32ADDR_HIGH)) {
		ddring[outidx].addrlow = cpu_to_le32(pa + di->dataoffsetlow);
		ddring[outidx].addrhigh = cpu_to_le32(di->dataoffsethigh);
		ddring[outidx].ctrl1 = cpu_to_le32(*flags);
		ddring[outidx].ctrl2 = cpu_to_le32(ctrl2);
	} else {
		/* address extension for 32-bit PCI */
		u32 ae;

		ae = (pa & PCI32ADDR_HIGH) >> PCI32ADDR_HIGH_SHIFT;
		pa &= ~PCI32ADDR_HIGH;

		ctrl2 |= (ae << D64_CTRL2_AE_SHIFT) & D64_CTRL2_AE;
		ddring[outidx].addrlow = cpu_to_le32(pa + di->dataoffsetlow);
		ddring[outidx].addrhigh = cpu_to_le32(di->dataoffsethigh);
		ddring[outidx].ctrl1 = cpu_to_le32(*flags);
		ddring[outidx].ctrl2 = cpu_to_le32(ctrl2);
	}
	if (di->dma.dmactrlflags & DMA_CTRL_PEN) {
		if (dma64_dd_parity(&ddring[outidx]))
			ddring[outidx].ctrl2 =
			     cpu_to_le32(ctrl2 | D64_CTRL2_PARITY);
	}
}

/* !! may be called with core in reset */
bool dma_detach(struct dma_pub *pub)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);

    if (!dma_memory_safe(pub)) {
        /* Quiesced caller has joined IRQ/tasklet/work/timers. Preserve every
         * mapping, payload, vector, coherent ring and device ref until reboot.
         * This detached record has no callback and never dereferences wlc/STA. */
        di->quarantined = true;
        di->ampdu_session.wlc = NULL;
        di->core = NULL;
        pr_err("brcmsmac: DMA detach quarantined unverified TX/RX resources\n");
        return false;
    }
    dma_txreclaim(pub, DMA_RANGE_ALL);
    dma_rxreclaim(pub);
    dma_fid_detach_cleanup(pub); /* Only after current physical-stop permits. */
    while (!skb_queue_empty(&di->ampdu_session.skb_list)) {
        struct sk_buff *cpu = skb_dequeue(&di->ampdu_session.skb_list);
        brcmu_pkt_buf_free_skb(cpu);
    }
	/* free dma descriptor rings */
	if (di->txd64)
		dma_free_coherent(di->dmadev, di->txdalloc,
				  ((s8 *)di->txd64 - di->txdalign),
				  (di->txdpaorig));
	if (di->rxd64)
		dma_free_coherent(di->dmadev, di->rxdalloc,
				  ((s8 *)di->rxd64 - di->rxdalign),
				  (di->rxdpaorig));

	/* free packet pointer vectors */
	kfree(di->txp);
	kfree(di->rxp);

	/* free our private info structure */
    if (di->dmadev_ref) {
        put_device(di->dmadev);
    }
	kfree(di);
    return true;
}

/* initialize descriptor table base address */
static void
_dma_ddtable_init(struct dma_info *di, uint direction, dma_addr_t pa)
{
	if (!di->aligndesc_4k) {
		if (direction == DMA_TX)
			di->xmtptrbase = pa;
		else
			di->rcvptrbase = pa;
	}

	if ((di->ddoffsetlow == 0)
	    || !(pa & PCI32ADDR_HIGH)) {
		if (direction == DMA_TX) {
			bcma_write32(di->core, DMA64TXREGOFFS(di, addrlow),
				     pa + di->ddoffsetlow);
			bcma_write32(di->core, DMA64TXREGOFFS(di, addrhigh),
				     di->ddoffsethigh);
		} else {
			bcma_write32(di->core, DMA64RXREGOFFS(di, addrlow),
				     pa + di->ddoffsetlow);
			bcma_write32(di->core, DMA64RXREGOFFS(di, addrhigh),
				     di->ddoffsethigh);
		}
	} else {
		/* DMA64 32bits address extension */
		u32 ae;

		/* shift the high bit(s) from pa to ae */
		ae = (pa & PCI32ADDR_HIGH) >> PCI32ADDR_HIGH_SHIFT;
		pa &= ~PCI32ADDR_HIGH;

		if (direction == DMA_TX) {
			bcma_write32(di->core, DMA64TXREGOFFS(di, addrlow),
				     pa + di->ddoffsetlow);
			bcma_write32(di->core, DMA64TXREGOFFS(di, addrhigh),
				     di->ddoffsethigh);
			bcma_maskset32(di->core, DMA64TXREGOFFS(di, control),
				       D64_XC_AE, (ae << D64_XC_AE_SHIFT));
		} else {
			bcma_write32(di->core, DMA64RXREGOFFS(di, addrlow),
				     pa + di->ddoffsetlow);
			bcma_write32(di->core, DMA64RXREGOFFS(di, addrhigh),
				     di->ddoffsethigh);
			bcma_maskset32(di->core, DMA64RXREGOFFS(di, control),
				       D64_RC_AE, (ae << D64_RC_AE_SHIFT));
		}
	}
}

static void _dma_rxenable(struct dma_info *di)
{
	uint dmactrlflags = di->dma.dmactrlflags;
	u32 control;

	brcms_dbg_dma(di->core, "%s:\n", di->name);

	control = D64_RC_RE | (bcma_read32(di->core,
					   DMA64RXREGOFFS(di, control)) &
			       D64_RC_AE);

	if ((dmactrlflags & DMA_CTRL_PEN) == 0)
		control |= D64_RC_PD;

	if (dmactrlflags & DMA_CTRL_ROC)
		control |= D64_RC_OC;

	bcma_write32(di->core, DMA64RXREGOFFS(di, control),
		((di->rxoffset << D64_RC_RO_SHIFT) | control));
}

int dma_rxinit(struct dma_pub *pub)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);

	brcms_dbg_dma(di->core, "%s:\n", di->name);

	if (di->nrxd == 0)
		return 0;
    if (!dma_direction_safe(&di->rx_fence) ||
        di->rxin != di->rxout)
        return -EBUSY;
    {
        int error = dma_expose(di, &di->rx_fence);
        if (error)
            return error;
    }

	di->rxin = di->rxout = 0;

	/* clear rx descriptor ring */
	memset(di->rxd64, '\0', di->nrxd * sizeof(struct dma64desc));

	/* DMA engine with out alignment requirement requires table to be inited
	 * before enabling the engine
	 */
	if (!di->aligndesc_4k)
		_dma_ddtable_init(di, DMA_RX, di->rxdpa);

	_dma_rxenable(di);

	if (di->aligndesc_4k)
		_dma_ddtable_init(di, DMA_RX, di->rxdpa);
    {
        u32 control_read = bcma_read32(di->core, DMA64RXREGOFFS(di, control));
        int error = brcms_dma_access_verify(di->core);
        if (error || control_read == U32_MAX || !(control_read & D64_RC_RE)) {
            return dma_fail(di, &di->rx_fence, error ? error : -EIO);
        }
    }
    return 0;
}

static struct sk_buff *dma64_getnextrxp(struct dma_info *di, bool forceall)
{
	uint i, curr;
	struct sk_buff *rxp;
	dma_addr_t pa;

    if (forceall ? !dma_direction_safe(&di->rx_fence) : !dma_operational(di, false)) {
        return NULL;
    }
	i = di->rxin;

	/* return if no packets posted */
	if (i == di->rxout)
		return NULL;

    curr = di->rxout;
    if (!forceall) {
        u32 raw = bcma_read32(di->core, DMA64RXREGOFFS(di, status0));
        if (raw == U32_MAX || ((raw & D64_RS0_RS_MASK) < D64_RS0_RS_ACTIVE ||
            (raw & D64_RS0_RS_MASK) > D64_RS0_RS_SUSP)) {
            dma_fail(di, &di->rx_fence, -EIO);
            return NULL;
        }
        curr = B2I(((raw & D64_RS0_CD_MASK) - di->rcvptrbase) &
                   D64_RS0_CD_MASK, struct dma64desc);
        if (curr >= di->nrxd || nrxdactive(di, i, curr) > nrxdactive(di, i, di->rxout)) {
            dma_fail(di, &di->rx_fence, -EIO);
            return NULL;
        }
    }

	/* ignore curr if forceall */
	if (!forceall && (i == curr))
		return NULL;

	/* get the packet pointer that corresponds to the rx descriptor */
	rxp = di->rxp[i];
	di->rxp[i] = NULL;

	pa = le32_to_cpu(di->rxd64[i].addrlow) - di->dataoffsetlow;

	/* clear this packet from the descriptor ring */
	dma_unmap_single(di->dmadev, pa, di->rxbufsize, DMA_FROM_DEVICE);

	di->rxd64[i].addrlow = cpu_to_le32(0xdeadbeef);
	di->rxd64[i].addrhigh = cpu_to_le32(0xdeadbeef);

	di->rxin = nextrxd(di, i);

	return rxp;
}

static struct sk_buff *_dma_getnextrxp(struct dma_info *di, bool forceall)
{
	if (di->quarantined || !dma_host_ownership_known(di))
		return NULL;
	if (di->nrxd == 0)
		return NULL;

	return dma64_getnextrxp(di, forceall);
}

/*
 * !! rx entry routine
 * returns the number packages in the next frame, or 0 if there are no more
 *   if DMA_CTRL_RXMULTI is defined, DMA scattering(multiple buffers) is
 *   supported with pkts chain
 *   otherwise, it's treated as giant pkt and will be tossed.
 *   The DMA scattering starts with normal DMA header, followed by first
 *   buffer data. After it reaches the max size of buffer, the data continues
 *   in next DMA descriptor buffer WITHOUT DMA header
 */
int dma_rx(struct dma_pub *pub, struct sk_buff_head *skb_list)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);
	struct sk_buff_head dma_frames;
	struct sk_buff *p, *next;
	uint len;
	uint pkt_len;
	int resid = 0;
	int pktcnt = 1;

	skb_queue_head_init(&dma_frames);
 next_frame:
	p = _dma_getnextrxp(di, false);
	if (p == NULL)
		return 0;

	len = le16_to_cpu(*(__le16 *) (p->data));
	brcms_dbg_dma(di->core, "%s: dma_rx len %d\n", di->name, len);
	dma_spin_for_len(len, p);

	/* set actual length */
	pkt_len = min((di->rxoffset + len), di->rxbufsize);
	__skb_trim(p, pkt_len);
	skb_queue_tail(&dma_frames, p);
	resid = len - (di->rxbufsize - di->rxoffset);

	/* check for single or multi-buffer rx */
	if (resid > 0) {
		while ((resid > 0) && (p = _dma_getnextrxp(di, false))) {
			pkt_len = min_t(uint, resid, di->rxbufsize);
			__skb_trim(p, pkt_len);
			skb_queue_tail(&dma_frames, p);
			resid -= di->rxbufsize;
			pktcnt++;
		}

#ifdef DEBUG
		if (resid > 0) {
			uint cur;
			cur =
			    B2I(((bcma_read32(di->core,
					      DMA64RXREGOFFS(di, status0)) &
				  D64_RS0_CD_MASK) - di->rcvptrbase) &
				D64_RS0_CD_MASK, struct dma64desc);
			brcms_dbg_dma(di->core,
				      "rxin %d rxout %d, hw_curr %d\n",
				      di->rxin, di->rxout, cur);
		}
#endif				/* DEBUG */

		if ((di->dma.dmactrlflags & DMA_CTRL_RXMULTI) == 0) {
			brcms_dbg_dma(di->core, "%s: bad frame length (%d)\n",
				      di->name, len);
			skb_queue_walk_safe(&dma_frames, p, next) {
				skb_unlink(p, &dma_frames);
				brcmu_pkt_buf_free_skb(p);
			}
			di->dma.rxgiants++;
			pktcnt = 1;
			goto next_frame;
		}
	}

	skb_queue_splice_tail(&dma_frames, skb_list);
	return pktcnt;
}

static bool dma64_rxidle(struct dma_info *di)
{
	brcms_dbg_dma(di->core, "%s:\n", di->name);

	if (di->nrxd == 0)
		return true;

	return ((bcma_read32(di->core,
			     DMA64RXREGOFFS(di, status0)) & D64_RS0_CD_MASK) ==
		(bcma_read32(di->core, DMA64RXREGOFFS(di, ptr)) &
		 D64_RS0_CD_MASK));
}

static bool dma64_txidle(struct dma_info *di)
{
	if (di->ntxd == 0)
		return true;

	return ((bcma_read32(di->core,
			     DMA64TXREGOFFS(di, status0)) & D64_XS0_CD_MASK) ==
		(bcma_read32(di->core, DMA64TXREGOFFS(di, ptr)) &
		 D64_XS0_CD_MASK));
}

/*
 * post receive buffers
 * Commit every successfully mapped prefix, including on a later failure.
 * The return value reports an idle ring with no buffer supplied, not a
 * general success flag or any proof of DMA ownership transfer.
 */
bool dma_rxfill(struct dma_pub *pub)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);
	struct sk_buff *p;
	u16 rxin, rxout;
	u32 flags = 0;
	uint n;
	uint i;
	dma_addr_t pa;
	uint extra_offset = 0;
	bool ring_empty;

	if (!dma_operational(di, false))
		return false;
	ring_empty = false;

	/*
	 * Determine how many receive buffers we're lacking
	 * from the full complement, allocate, initialize,
	 * and post them, then update the chip rx lastdscr.
	 */

	rxin = di->rxin;
	rxout = di->rxout;

	n = di->nrxpost - nrxdactive(di, rxin, rxout);

	brcms_dbg_dma(di->core, "%s: post %d\n", di->name, n);

	if (di->rxbufsize > BCMEXTRAHDROOM)
		extra_offset = di->rxextrahdrroom;

	for (i = 0; i < n; i++) {
		/*
		 * the di->rxbufsize doesn't include the extra headroom,
		 * we need to add it to the size to be allocated
		 */
		p = brcmu_pkt_buf_get_skb(di->rxbufsize + extra_offset);

		if (p == NULL) {
			brcms_dbg_dma(di->core, "%s: out of rxbufs\n",
				      di->name);
			if (i == 0 && dma64_rxidle(di)) {
				brcms_dbg_dma(di->core, "%s: ring is empty !\n",
					      di->name);
				ring_empty = true;
			}
			di->dma.rxnobuf++;
			break;
		}
		/* reserve an extra headroom, if applicable */
		if (extra_offset)
			skb_pull(p, extra_offset);

		/* Do a cached write instead of uncached write since DMA_MAP
		 * will flush the cache.
		 */
		*(u32 *) (p->data) = 0;

		pa = dma_map_single(di->dmadev, p->data, di->rxbufsize,
				    DMA_FROM_DEVICE);
		if (dma_mapping_error(di->dmadev, pa)) {
			brcmu_pkt_buf_free_skb(p);
			if (i == 0 && dma64_rxidle(di))
				ring_empty = true;
			di->dma.rxnobuf++;
			break;
		}

		/* save the free packet pointer */
		di->rxp[rxout] = p;

		/* reset flags for each descriptor */
		flags = 0;
		if (rxout == (di->nrxd - 1))
			flags = D64_CTRL1_EOT;

		dma64_dd_upd(di, di->rxd64, pa, rxout, &flags,
			     di->rxbufsize);
		rxout = nextrxd(di, rxout);
	}

	di->rxout = rxout;

	/* update the chip lastdscr pointer */
	bcma_write32(di->core, DMA64RXREGOFFS(di, ptr),
	      di->rcvptrbase + I2B(rxout, struct dma64desc));

	return ring_empty;
}

void dma_rxreclaim(struct dma_pub *pub)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);
	struct sk_buff *p;

	brcms_dbg_dma(di->core, "%s:\n", di->name);

	while ((p = _dma_getnextrxp(di, true)))
		brcmu_pkt_buf_free_skb(p);
}

void dma_counterreset(struct dma_pub *pub)
{
	/* reset all software counters */
	pub->rxgiants = 0;
	pub->rxnobuf = 0;
	pub->txnobuf = 0;
}

/* get the address of the var in order to change later */
unsigned long dma_getvar(struct dma_pub *pub, const char *name)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);

	if (!strcmp(name, "&txavail"))
		return (unsigned long)&(di->dma.txavail);
	return 0;
}

/* 64-bit DMA functions */

int dma_txinit(struct dma_pub *pub)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);
	u32 control = D64_XC_XE;

	brcms_dbg_dma(di->core, "%s:\n", di->name);

	if (di->ntxd == 0)
		return 0;
    if (!dma_direction_safe(&di->tx_fence) ||
        di->txin != di->txout || !skb_queue_empty(&di->ampdu_session.skb_list))
        return -EBUSY;
    {
        int error = dma_expose(di, &di->tx_fence);
        if (error)
            return error;
    }

	di->txin = di->txout = 0;
	di->dma.txavail = di->ntxd - 1;

	/* clear tx descriptor ring */
	memset(di->txd64, '\0', (di->ntxd * sizeof(struct dma64desc)));

	/* DMA engine with out alignment requirement requires table to be inited
	 * before enabling the engine
	 */
	if (!di->aligndesc_4k)
		_dma_ddtable_init(di, DMA_TX, di->txdpa);

	if ((di->dma.dmactrlflags & DMA_CTRL_PEN) == 0)
		control |= D64_XC_PD;
	bcma_set32(di->core, DMA64TXREGOFFS(di, control), control);

	/* DMA engine with alignment requirement requires table to be inited
	 * before enabling the engine
	 */
	if (di->aligndesc_4k)
		_dma_ddtable_init(di, DMA_TX, di->txdpa);
    {
        u32 control_read = bcma_read32(di->core, DMA64TXREGOFFS(di, control));
        int error = brcms_dma_access_verify(di->core);
        if (error || control_read == U32_MAX || !(control_read & D64_XC_XE)) {
            return dma_fail(di, &di->tx_fence, error ? error : -EIO);
        }
    }
    return 0;
}

void dma_txsuspend(struct dma_pub *pub)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);

	brcms_dbg_dma(di->core, "%s:\n", di->name);

	if (!dma_operational(di, true) || di->ntxd == 0)
		return;

	bcma_set32(di->core, DMA64TXREGOFFS(di, control), D64_XC_SE);
}

void dma_txresume(struct dma_pub *pub)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);

	brcms_dbg_dma(di->core, "%s:\n", di->name);

	if (!dma_operational(di, true) || di->ntxd == 0)
		return;

	bcma_mask32(di->core, DMA64TXREGOFFS(di, control), ~D64_XC_SE);
}

bool dma_txsuspended(struct dma_pub *pub)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);

	return (di->ntxd == 0) ||
	       ((bcma_read32(di->core,
			     DMA64TXREGOFFS(di, control)) & D64_XC_SE) ==
		D64_XC_SE);
}

void dma_txreclaim(struct dma_pub *pub, enum txd_range range)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);
	struct sk_buff *p;

	brcms_dbg_dma(di->core, "%s: %s\n",
		      di->name,
		      range == DMA_RANGE_ALL ? "all" :
		      range == DMA_RANGE_TRANSMITTED ? "transmitted" :
		      "transferred");

	if (di->txin == di->txout)
		return;

	while ((p = dma_getnexttxp(pub, range))) {
		/* For unframed data, we don't have any packets to free */
		if (!(di->dma.dmactrlflags & DMA_CTRL_UNFRAMED))
			brcmu_pkt_buf_free_skb(p);
	}
}

static bool dma_reset_direction(struct dma_info *di, bool tx)
{
 struct brcms_dma_direction *f = tx ? &di->tx_fence : &di->rx_fence;
 unsigned int n, base = tx ? di->d64txregbase : di->d64rxregbase;
 u32 mask = tx ? D64_XS0_XS_MASK : D64_RS0_RS_MASK;
 u32 disabled = tx ? D64_XS0_XS_DISABLED : D64_RS0_RS_DISABLED;
 u32 raw = 0, control;
 int error;
 if (tx ? !di->ntxd : !di->nrxd)
  return true;
 if (dma_direction_safe(f))
  return true; /* NEVER or a current already-confirmed permit; no stale upgrade. */
 if (f->state != BRCMS_DMA_RUNNING || f->error || di->quarantined)
  return false;
 f->state = BRCMS_DMA_STOPPING;
 f->read_valid = 0;
 dma_fence_record(di, tx);
 error = brcms_dma_access_begin(di->core);
 if (error)
  goto fail;
 if (tx) {
  bcma_write32(di->core, base + DMA64REGOFFS(control), D64_XC_SE);
  for (n = 0; n < 10000; n++) {
   raw = bcma_read32(di->core, base + DMA64REGOFFS(status0));
   if (raw == U32_MAX) { error = -EIO; goto fail; }
   if ((raw & mask) == disabled || (raw & mask) == D64_XS0_XS_IDLE ||
       (raw & mask) == D64_XS0_XS_STOPPED)
    break;
   udelay(1);
  }
 }
 bcma_write32(di->core, base + DMA64REGOFFS(control), 0);
 for (n = 0; n < 10000; n++) {
  raw = bcma_read32(di->core, base + DMA64REGOFFS(status0));
  f->status = raw;
  f->read_valid |= 1;
  if (raw == U32_MAX) { error = -EIO; goto fail; }
  if ((raw & mask) == disabled)
   break;
  udelay(1);
 }
 if (n == 10000) { error = -ETIMEDOUT; goto fail; }
 /* Preserve stock TX transaction drain and apply it conservatively to RX. */
 udelay(300);
 raw = bcma_read32(di->core, base + DMA64REGOFFS(status0));
 f->status = raw;
 f->read_valid = 1;
 if (raw == U32_MAX) { error = -EIO; goto fail; }
 control = bcma_read32(di->core, base + DMA64REGOFFS(control));
 f->control = control;
 f->read_valid |= 2;
 if (control == U32_MAX) { error = -EIO; goto fail; }
 error = brcms_dma_access_verify(di->core);
 if (error)
  goto fail;
 if ((raw & mask) != disabled || control != 0) {
  error = -EIO;
  goto fail;
 }
 f->state = BRCMS_DMA_STOPPED;
 f->permit = f->exposure;
 f->error = 0;
 dma_fence_record(di, tx);
 return true;
fail:
 dma_fail(di, f, error);
 return false;
}

bool dma_txreset(struct dma_pub *pub)
{
 return dma_reset_direction(container_of(pub, struct dma_info, dma), true);
}

bool dma_rxreset(struct dma_pub *pub)
{
 return dma_reset_direction(container_of(pub, struct dma_info, dma), false);
}

int dma_verify_stopped(struct dma_pub *pub)
{
 struct dma_info *di = container_of(pub, struct dma_info, dma);
 unsigned int direction;
 int error;
 for (direction = 0; direction < 2; direction++) {
  struct brcms_dma_direction *f = direction ? &di->rx_fence : &di->tx_fence;
  u32 base = direction ? di->d64rxregbase : di->d64txregbase;
  u32 mask = direction ? D64_RS0_RS_MASK : D64_XS0_XS_MASK;
  u32 disabled = direction ? D64_RS0_RS_DISABLED : D64_XS0_XS_DISABLED;
  /* Core enable may retain RX ReceiveOffset, never RX enable. Normal
   * dma_reset_direction still requires exact zero after its zero write. */
  u32 allowed_control = direction ? D64_RC_RO_MASK : 0;
  if (f->state == BRCMS_DMA_NEVER)
   continue;
  if (!dma_direction_safe(f))
   return -EIO;
  error = brcms_dma_access_begin(di->core);
  if (error)
   return dma_fail(di, f, error);
  f->status = bcma_read32(di->core, base + DMA64REGOFFS(status0));
  f->control = bcma_read32(di->core, base + DMA64REGOFFS(control));
  f->read_valid = 3;
  error = brcms_dma_access_verify(di->core);
  if (error || f->status == U32_MAX || (f->status & mask) != disabled ||
      (f->control & ~allowed_control))
   return dma_fail(di, f, error ? error : -EIO);
  dma_fence_record(di, !direction);
 }
 return 0;
}

/* BE validation is deliberately finite. STOP/RESET never replenishes this
 * namespace: a DMA stop proof does not prove that old TX statuses vanished. */
static void dma_update_txavail(struct dma_info *di);

static int dma_fid_fail(struct dma_info *di, const char *reason)
{
	struct brcms_c_info *wlc = di->ampdu_session.wlc;

	if (!di->fid_fault) {
		WRITE_ONCE(di->fid_fault, true);
		di->dma.txavail = 0;
		brcms_err(di->core, "BE FID HOLD: %s next=%u\n", reason, di->fid_next);
		brcms_txs_hold(wlc->hw, -EPROTO, reason);
	}
	return -EIO;
}

void dma_txs_cpu_hold(struct dma_pub *pub, struct sk_buff *skb)
{
 struct dma_info *di = container_of(pub, struct dma_info, dma);
 __skb_queue_tail(&di->fid_cpu_hold, skb);
}

bool dma_fid_blocked(struct dma_pub *pub)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);

	return di->fid_ring && READ_ONCE(di->fid_fault);
}

/* wl->lock. A reclaimed descriptor is not a retired report: state 2 and
 * CPU-held frames survive removal from txp[] and fid_ring[]. A fault pins
 * ownership even if its physical walker is now empty. */
bool dma_fid_reports_pending(struct dma_pub *pub)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);
	unsigned int token;

	if (di->fid_fault || !skb_queue_empty(&di->fid_cpu_hold))
		return true;
	if (!di->fid_ring)
		return false;
	for (token = 1; token <= BRCMS_FID_MAX_TOKEN; token++)
		if (di->fid_state[token] == 2)
			return true;
	return false;
}

/* Caller holds wl->lock after the stop worker has joined callbacks. Read
 * software sidecars only: no MMIO, skb payload access, reclaim or mutation.
 * CPU-held/staged counts are separate diagnostics, not additive tickets. */
void dma_tx_accounting(struct dma_pub *pub, struct brcms_dma_tx_accounting *out)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);
	u8 seen[BRCMS_FID_MAX_TOKEN + 1] = {};
	unsigned int i;

	memset(out, 0, sizeof(*out));
	out->fifo = di->tx_fifo;
	out->descriptors = di->ntxd;
	out->ledger_present = di->fid_ring != NULL;
	out->fault = di->fid_fault;
	out->cpu_held = skb_queue_len(&di->fid_cpu_hold);
	out->staged_skb = skb_queue_len(&di->ampdu_session.skb_list);
	if (!di->ntxd)
		return;
	if (!di->fid_ring || !di->txp || di->txin >= di->ntxd || di->txout >= di->ntxd) {
		out->inconsistencies++;
		return;
	}
	out->ring_pending = ntxdactive(di, di->txin, di->txout);
	for (i = 0; i < di->ntxd; i++) {
		const struct brcms_dma_fid_entry *e = &di->fid_ring[i];
		bool active = ntxdactive(di, di->txin, i) < out->ring_pending;
		u16 token = e->token;

		out->ring_skb += di->txp[i] != NULL;
		if (!active) {
			out->inconsistencies += !!(di->txp[i] || e->skb || token);
			continue;
		}
		if (!di->txp[i] || di->txp[i] != e->skb || !token || token > BRCMS_FID_MAX_TOKEN) {
			out->inconsistencies++;
			continue;
		}
		if (seen[token] || di->fid_state[token] != 1 ||
		    di->fid_ids[token] != e->host_id || e->exposure != di->tx_fence.exposure)
			out->inconsistencies++;
		seen[token] = 1;
	}
	for (i = 1; i <= BRCMS_FID_MAX_TOKEN; i++) {
		u8 state = di->fid_state[i];
		out->posted_tickets += state == 1;
		out->report_tickets += state == 2;
		out->retired_tickets += state == 3;
		out->aborted_tickets += state == 4;
		out->inconsistencies += state > 4 || ((state == 1) != !!seen[i]);
	}
}

/* Call only after the physical-stop layer permits actual detach, including
 * attach failure before exposure. UNKNOWN keeps the complete dma_info alive. */
static int dma_grant_fault(struct brcms_hardware *hw, const char *reason);

void dma_fid_detach_cleanup(struct dma_pub *pub)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);
	struct sk_buff *p;

	if (di->quarantined || !dma_host_ownership_known(di))
		return;
	if (di->ampdu_session.wlc && brcms_txs_continuous_profile(di->ampdu_session.wlc->hw) &&
	    !skb_queue_empty(&di->fid_cpu_hold) &&
	    brcms_core_report_pending(di->ampdu_session.wlc->hw, 0xffff, 0)) {
		dma_grant_fault(di->ampdu_session.wlc->hw, "CPU hold still has report obligations");
		return;
	}
	while ((p = skb_dequeue(&di->fid_cpu_hold)))
		brcmu_pkt_buf_free_skb(p);
	if (di->ampdu_session.wlc)
		while ((p = skb_dequeue(&di->ampdu_session.skb_list)))
			brcmu_pkt_buf_free_skb(p);
	kfree(di->fid_ring);
	di->fid_ring = NULL;
}

/* Caller retains every CPU skb on failure. One shared publication function
 * covers native singles/BARs, native AMPDU, retries and the direct publisher.
 * Tokens are assigned before map and committed only with the whole group. */
/* wl->lock. A grant is a physical publication, not the lifetime of a batch. */
static int dma_grant_fault(struct brcms_hardware *hw, const char *reason)
{
	if (hw->txs.runtime)
		hw->txs.runtime->native_queue_unknown = true;
	brcms_txs_hold(hw, -EPROTO, reason);
	return -EIO;
}

bool dma_tx_grant_ready(struct brcms_hardware *hw)
{
	struct brcms_tx_runtime *r = hw->txs.runtime;

	if (!brcms_txs_continuous_profile(hw))
		return true;
	return r && r->running && !r->native_queue_unknown && !r->pull_active &&
		r->grant.state == BRCMS_GRANT_IDLE && !hw->txs.in_batch &&
		hw->txs.state == BRCMS_TXS_FIRST &&
		brcms_txs_publish_allowed(hw) &&
		brcms_c_stream_reports_idle(hw->wlc) && dma_native_drained(hw);
}

static int dma_grant_reserve(struct dma_info *di, unsigned int count,
			     bool ampdu, bool single,
			     const struct brcms_cont_ref *ref,
			     const struct brcms_raw_pub *record, u16 tid,
			     u64 native_enqueue_serial, u64 *serial)
{
	struct brcms_hardware *hw = di->ampdu_session.wlc->hw;
	struct brcms_tx_grant *g;

	*serial = 0;
	if (!brcms_txs_continuous_profile(hw))
		return 0;
	if (!dma_tx_grant_ready(hw))
		return -EAGAIN;
	if (native_enqueue_serial && (ampdu || single ||
	    native_enqueue_serial > hw->txs.runtime->native_enqueue_serial))
		return dma_grant_fault(hw, "physical grant lost native ingress identity");
	g = &hw->txs.runtime->grant;
	if (g->serial == ~(u64)0)
		return dma_grant_fault(hw, "physical grant serial exhausted");
	g->serial++;
	g->native_enqueue_serial = native_enqueue_serial;
	g->state = BRCMS_GRANT_RESERVED;
	g->kind = single ? BRCMS_GRANT_CONT : ampdu ? BRCMS_GRANT_AGGREGATE : BRCMS_GRANT_NATIVE;
	g->fifo = di->tx_fifo;
	g->members = count;
	g->tid = tid;
	g->slot = ref->origin ? ref->slot : record->slot;
	g->assoc_generation = ref->origin ? ref->assoc_generation : record->generation;
	g->ba_generation = ref->origin ? ref->ba_generation : 0;
	g->batch_cookie = ref->origin ? ref->batch_cookie : 0;
	g->vif_generation = hw->wlc->wl->cont_vif_generation;
	*serial = g->serial;
	return 0;
}

static void dma_grant_abort(struct brcms_hardware *hw, u64 serial)
{
	struct brcms_tx_grant *g;

	if (!serial)
		return;
	g = &hw->txs.runtime->grant;
	if (g->serial != serial || g->state != BRCMS_GRANT_RESERVED ||
	    g->dma_members || g->report_members) {
		dma_grant_fault(hw, "physical grant rollback lost reservation");
		return;
	}
	memset(g, 0, sizeof(*g));
	g->serial = serial; /* Even failed attempts consume their serial. */
}

static int dma_grant_commit(struct brcms_hardware *hw, u64 serial)
{
	struct brcms_tx_grant *g;

	if (!serial)
		return 0;
	g = &hw->txs.runtime->grant;
	if (g->serial != serial || g->state != BRCMS_GRANT_RESERVED ||
	    !g->members || g->dma_members || g->report_members)
		return dma_grant_fault(hw, "physical grant commit lost reservation");
	g->dma_members = g->members;
	g->deadline = jiffies + msecs_to_jiffies(1500);
	g->state = BRCMS_GRANT_POSTED;
	return 0;
}

static bool dma_grant_report_valid(struct dma_info *di, u64 serial,
				    unsigned int count, bool prepared)
{
	struct brcms_hardware *hw = di->ampdu_session.wlc->hw;
	const struct brcms_tx_grant *g;

	if (!brcms_txs_continuous_profile(hw))
		return !serial;
	if (!hw->txs.runtime || !serial)
		return false;
	g = &hw->txs.runtime->grant;
	return g->serial == serial && g->fifo == di->tx_fifo &&
		count && g->members == count &&
		g->state == (prepared ? BRCMS_GRANT_REPORT : BRCMS_GRANT_POSTED) &&
		g->dma_members == (prepared ? 0 : count) &&
		g->report_members == (prepared ? count : 0);
}

void dma_tx_grant_retire(struct brcms_hardware *hw)
{
	struct brcms_tx_runtime *r = hw->txs.runtime;
	struct brcms_tx_grant *g;
	u64 serial;

	if (!brcms_txs_continuous_profile(hw) || !r ||
	    brcms_txs_halted(hw) || r->native_queue_unknown || r->pull_active)
		return;
	g = &r->grant;
	if (g->state != BRCMS_GRANT_DRAINED || hw->txs.in_batch ||
	    hw->txs.state != BRCMS_TXS_FIRST || g->dma_members || g->report_members ||
	    !brcms_c_stream_reports_idle(hw->wlc) || !dma_native_drained(hw))
		return;
	serial = g->serial;
	memset(g, 0, sizeof(*g));
	g->serial = serial;
	if (hw->wlc->cc.retire)
		brcms_cc_wipe(hw->wlc);
	brcms_native_schedule(hw->wlc);
	brcms_pull_schedule(hw->wlc);
}

void dma_tx_grant_stop_retire(struct brcms_hardware *hw)
{
	struct brcms_tx_runtime *r = hw->txs.runtime;
	unsigned int fifo, i;
	u64 serial;
	if (!brcms_txs_continuous_profile(hw) || !r || !r->stop_finished || !r->dma_safe ||
	    r->stop_error || r->irq_error || r->native_queue_unknown || brcms_txs_halted(hw) ||
	    r->pull_active || hw->txs.in_batch || hw->txs.state != BRCMS_TXS_FIRST ||
	    brcms_core_pending(hw) || !brcms_c_stream_reports_idle(hw->wlc) ||
	    r->native_queued || r->native_inflight || r->native_active_skb ||
	    r->grant.state != BRCMS_GRANT_DRAINED || r->grant.dma_members || r->grant.report_members)
		return;
	for (fifo = 0; fifo < NFIFO; fifo++) {
		struct dma_info *di;
		if (!hw->di[fifo])
			continue;
		di = container_of(hw->di[fifo], struct dma_info, dma);
		if (!dma_direction_safe(&di->tx_fence) || !dma_direction_safe(&di->rx_fence) ||
		    !dma_host_ownership_known(di) || di->quarantined || di->txin != di->txout ||
		    !skb_queue_empty(&di->fid_cpu_hold) || !skb_queue_empty(&di->ampdu_session.skb_list))
			return;
		for (i = 0; i < di->ntxd; i++)
			if (di->txp[i] || (di->fid_ring && di->fid_ring[i].skb))
				return;
		for (i = 1; di->fid_ring && i <= BRCMS_FID_MAX_TOKEN; i++)
			if (di->fid_state[i] == 1 || di->fid_state[i] == 2 || di->fid_ids[i])
				return;
	}
	serial = r->grant.serial;
	memset(&r->grant, 0, sizeof(r->grant));
	r->grant.serial = serial; /* physical serial is never reused */
}

static struct brcms_core_report_ref dma_report_ref(struct brcms_hardware *hw)
{
	const struct brcms_tx_grant *g = &hw->txs.runtime->grant;
	return (struct brcms_core_report_ref){.slot = g->slot, .tid = g->tid,
		.assoc_generation = g->assoc_generation, .ba_generation = g->ba_generation,
		.vif_generation = g->vif_generation};
}

static bool dma_report_reserved(struct brcms_hardware *hw,
		const struct brcms_core_report_token *token, struct sk_buff *skb)
{
	struct brcms_core_report_ref ref;
	if (!brcms_txs_continuous_profile(hw))
		return !token->serial;
	if (!hw->txs.runtime)
		return false;
	ref = dma_report_ref(hw);
	return brcms_core_report_owned(hw, token, skb, &ref, BRCMS_REPORT_RESERVED);
}

static int dma_report_reserve(struct brcms_hardware *hw, struct sk_buff *frames[],
		unsigned int count, struct brcms_core_report_token *tokens)
{
	struct brcms_core_report_ref ref;
	unsigned int i;
	int error;
	if (!brcms_txs_continuous_profile(hw))
		return 0;
	ref = dma_report_ref(hw);
	for (i = 0; i < count; i++) {
		error = brcms_core_report_reserve(hw->wlc, &ref, frames[i], &tokens[i]);
		if (error)
			return error;
	}
	return 0;
}

/* Called before publication only, after unmapping the known mapped prefix.
 * Validate the entire credit prefix before releasing any of it. */
static int dma_report_rollback(struct brcms_hardware *hw, struct sk_buff *frames[],
		unsigned int count, struct brcms_core_report_token *tokens)
{
	unsigned int i;
	if (!brcms_txs_continuous_profile(hw))
		return 0;
	if (hw->txs.runtime->native_queue_unknown)
		return -EPROTO;
	for (i = 0; i < count; i++)
		if (tokens[i].serial && !dma_report_reserved(hw, &tokens[i], frames[i]))
			return dma_grant_fault(hw, "report rollback lost reserved prefix");
	for (i = 0; i < count; i++)
		if (tokens[i].serial && brcms_core_report_release(hw->wlc, &tokens[i]))
			return -EPROTO;
	return 0;
}

/* CPU-owned terminal skb, with status and header already prepared. The
 * continuous queue owns on success; a protocol failure retains UNKNOWN. */
int dma_fid_report_tx(struct brcms_c_info *wlc, struct brcms_dma_tx_completion *done,
		unsigned int member, struct sk_buff *skb)
{
	if (!brcms_txs_continuous_profile(wlc->hw)) {
		ieee80211_tx_status_irqsafe(wlc->pub->ieee_hw, skb);
		return 0;
	}
	if (!done || member >= done->count || done->frames[member] != skb ||
	    ((done->reports_queued | done->reports_released) & BIT(member)) ||
	    !dma_report_reserved(wlc->hw, &done->reports[member], skb))
		return dma_grant_fault(wlc->hw, "terminal report lost physical credit");
	if (brcms_core_report_enqueue(wlc, &done->reports[member], skb))
		return -EPROTO;
	done->reports_queued |= BIT(member);
	brcms_ps_report_queued(wlc, done, member);
	return 0;
}

/* Caller has successfully retained this unmapped member in its CPU retry
 * bank/queue. The old physical attempt no longer needs a core report. */
int dma_fid_report_cpu(struct brcms_c_info *wlc, struct brcms_dma_tx_completion *done,
		unsigned int member, struct sk_buff *skb)
{
	struct brcms_core_report_token token;
	if (!brcms_txs_continuous_profile(wlc->hw))
		return 0;
	if (!done || member >= done->count || done->frames[member] != skb ||
	    brcms_txs_halted(wlc->hw) || wlc->wl->stream_fault ||
	    ((done->reports_queued | done->reports_released) & BIT(member)) ||
	    !dma_report_reserved(wlc->hw, &done->reports[member], skb))
		return dma_grant_fault(wlc->hw, "CPU retry lost physical report credit");
	token = done->reports[member];
	if (brcms_core_report_release(wlc, &token))
		return -EPROTO;
	done->reports_released |= BIT(member);
	return 0;
}

static bool dma_report_finished(struct brcms_hardware *hw,
		const struct brcms_dma_tx_completion *done)
{
	struct brcms_core_report_ref ref;
	unsigned int i;
	u32 all;
	if (!brcms_txs_continuous_profile(hw))
		return true;
	if (!done->count || done->count > BRCMS_FID_MAX_MEMBERS)
		return false;
	all = done->count == 32 ? U32_MAX : BIT(done->count) - 1;
	if ((done->reports_queued | done->reports_released) != all ||
	    (done->reports_queued & done->reports_released))
		return false;
	ref = dma_report_ref(hw);
	for (i = 0; i < done->count; i++) {
		if (done->reports_queued & BIT(i)) {
			if (!brcms_core_report_owned(hw, &done->reports[i], done->frames[i],
						     &ref, BRCMS_REPORT_QUEUED))
				return false;
		} else if (!brcms_core_report_retired(hw, &done->reports[i])) {
			return false;
		}
	}
	return true;
}

static int dma_fid_publish_owned(struct dma_info *di, struct sk_buff *frames[],
			   unsigned int count, struct ieee80211_sta *sta, u32 cookie,
			   const struct brcms_cont_ref *single_ref, u64 native_enqueue_serial)
{
	dma_addr_t addr[BRCMS_FID_MAX_MEMBERS];
	u16 oldfid[BRCMS_FID_MAX_MEMBERS];
	u16 tickets[BRCMS_FID_MAX_MEMBERS], next_ticket = di->fid_next;
	struct brcms_cont_ref cont[BRCMS_FID_MAX_MEMBERS];
	unsigned int i, j, mapped = 0;
	u16 index;
	u64 grant_serial = 0;
	struct brcms_core_report_token reports[BRCMS_FID_MAX_MEMBERS] = {0};
	bool ampdu;
	struct brcms_hardware *hw = di->ampdu_session.wlc->hw;
	/* Native FID authority belongs to the fixed instance profile, never the observer. */
	bool native_fid = brcms_txs_native_profile(hw);
	struct brcms_raw_pub *records = native_fid && hw->txs.runtime ? hw->txs.runtime->staged : NULL;
	bool reusable = (brcms_txs_service_profile(hw) || brcms_txs_continuous_profile(hw)) &&
		brcms_txs_completion_service(hw);
	u8 expected_fifo = native_fid ? di->tx_fifo : TX_AC_BE_FIFO;
	int error = -EINVAL;

	if (!hw->txs.profile_frozen || (native_fid && !hw->txs.runtime))
		return -EIO;
	if (expected_fifo >= NFIFO || !di->fid_ring || !count || count > BRCMS_FID_MAX_MEMBERS || !frames[0])
		return -EINVAL;
	if (di->fid_fault)
		return -EIO;
	if (!dma_tx_publish_allowed(&di->dma)) {
		error = brcms_txs_publication_check(hw);
		return error ? error : -EIO;
	}
	if (brcms_txs_continuous_profile(hw) && !dma_tx_grant_ready(hw))
		return -EAGAIN;
	if (brcms_txs_native_service(hw) && hw->txs.runtime->native_inflight)
		return -EAGAIN; /* before mapping: only one native physical owner */
 if (brcms_txs_native_service(hw) && !brcms_txs_service_profile(hw) &&
     hw->txs.runtime->lab.native_pub_count >= BRCMS_NATIVE_PUB_MAX) {
  brcms_txs_raw_close(hw, BRCMS_RAW_QUOTA, -ENOSPC, false);
  return -ENOSPC;
 }
	if (reusable && di->fid_serial == ~(u64)0)
		return dma_fid_fail(di, "software publication generation exhausted");
	if (!reusable && (!di->fid_next || di->fid_next > BRCMS_FID_MAX_TOKEN + 1))
		return dma_fid_fail(di, "invalid finite token cursor");
	if (di->ntxd - ntxdactive(di, di->txin, di->txout) - 1 < count)
		return -ENOSPC;
	if (!reusable && count > (unsigned int)(BRCMS_FID_MAX_TOKEN + 1 - di->fid_next))
		return dma_fid_fail(di, "finite non-reuse namespace exhausted");
 if (reusable) {
  unsigned int scanned = 0, found = 0;
  if (next_ticket == BRCMS_FID_MAX_TOKEN + 1)
   next_ticket = 1; /* warmup may have consumed its last finite ticket */
  if (!next_ticket || next_ticket > BRCMS_FID_MAX_TOKEN)
   return dma_fid_fail(di, "invalid reusable ticket cursor");
  while (scanned++ < BRCMS_FID_MAX_TOKEN && found < count) {
   if ((di->fid_state[next_ticket] == 0 || di->fid_state[next_ticket] == 3) &&
       !di->fid_ids[next_ticket])
    tickets[found++] = next_ticket;
   next_ticket = next_ticket == BRCMS_FID_MAX_TOKEN ? 1 : next_ticket + 1;
  }
  if (found != count)
   return dma_fid_fail(di, "bounded CPU report ticket pool exhausted");
 }

	ampdu = !!(IEEE80211_SKB_CB(frames[0])->flags & IEEE80211_TX_CTL_AMPDU);
	if (single_ref && (ampdu || count != 1 || sta || cookie ||
	    !brcms_cont_single_valid(di->ampdu_session.wlc, single_ref, frames[0])))
		return dma_fid_fail(di, "CONT single publication lost CPU receipt");
	if (reusable && ampdu && expected_fifo != TX_AC_BE_FIFO)
		return dma_fid_fail(di, "service AMPDU outside the single BE owner domain");
	if (brcms_txs_native_service(hw) && ampdu)
		return dma_fid_fail(di, "AMPDU publication during native service");
	if (!ampdu && count != 1)
		return dma_fid_fail(di, "non-AMPDU publication has multiple members");
	index = di->txout;
	for (i = 0; i < count; i++, index = nexttxd(di, index)) {
		struct d11txh *h;
		u8 shape, expected;

		if (!frames[i] || frames[i]->len < D11_TXH_LEN + D11_PHY_HDR_LEN ||
		    frames[i]->len > D64_CTRL2_BC_MASK ||
		    di->txp[index] || di->fid_ring[index].skb ||
		    !!(IEEE80211_SKB_CB(frames[i])->flags & IEEE80211_TX_CTL_AMPDU) != ampdu)
			return dma_fid_fail(di, "publication member/slot mismatch");
		for (j = 0; j < i; j++)
			if (frames[j] == frames[i])
				return dma_fid_fail(di, "duplicate publication skb");
		h = (void *)frames[i]->data;
		shape = (le16_to_cpu(h->MacTxControlLow) & TXC_AMPDU_MASK) >> TXC_AMPDU_SHIFT;
		expected = !ampdu ? TXC_AMPDU_NONE :
			(count == 1 || i == count - 1 ? TXC_AMPDU_LAST :
			 i == 0 ? TXC_AMPDU_FIRST : TXC_AMPDU_MIDDLE);
		if (shape != expected || (le16_to_cpu(h->TxFrameID) & TXFID_QUEUE_MASK) != expected_fifo ||
		    (!reusable && di->fid_state[di->fid_next + i]))
			return dma_fid_fail(di, "publication shape/FIFO/token mismatch");
		if (!brcms_cc_publish(hw->wlc, frames[i]) ||
		    (i && IEEE80211_SKB_CB(frames[0])->control.enqueue_time !=
			  IEEE80211_SKB_CB(frames[i])->control.enqueue_time))
			return -ENOKEY;
		oldfid[i] = le16_to_cpu(h->TxFrameID);
		if (single_ref) {
			cont[i] = *single_ref;
			error = 0;
		} else {
			error = brcms_cont_publication_ref(di->ampdu_session.wlc,
					frames[i], sta, cookie, ampdu, &cont[i]);
		}
		if (error)
			return error;
        if (native_fid) {
            struct ieee80211_hdr *mac = (void *)(frames[i]->data + D11_TXH_LEN + D11_PHY_HDR_LEN);
            struct ieee80211_tx_info *ti = IEEE80211_SKB_CB(frames[i]);
            if (frames[i]->len < D11_TXH_LEN + D11_PHY_HDR_LEN + 2)
                return dma_fid_fail(di, "short raw publication header");
            memset(&records[i], 0, sizeof(records[i]));
            records[i].frame_control = le16_to_cpu(mac->frame_control);
            if (brcms_txs_completion_service(hw) &&
                frames[i]->len < D11_TXH_LEN + D11_PHY_HDR_LEN +
                                  ieee80211_hdrlen(mac->frame_control))
                return dma_fid_fail(di, "short native MAC header");
            if (brcms_txs_service_active(hw) && ieee80211_is_back_req(mac->frame_control)) {
                const struct ieee80211_bar *bar = (const void *)mac;
                if (frames[i]->len < D11_TXH_LEN + D11_PHY_HDR_LEN + sizeof(*bar))
                    return dma_fid_fail(di, "short service BAR body");
                if (le16_to_cpu(bar->control) & IEEE80211_BAR_CTRL_MULTI_TID)
                    return dma_fid_fail(di, "multi-TID BAR outside service contract");
            }
            if ((brcms_txs_completion_service(hw) &&
                 ieee80211_has_morefrags(mac->frame_control)) ||
                (brcms_txs_native_service(hw) && ieee80211_is_back_req(mac->frame_control)))
                return dma_fid_fail(di, "fragment or warmup BAR outside completion contract");
            records[i].fifo = expected_fifo;
            records[i].descriptor = index;
            records[i].fid = oldfid[i];
            records[i].sequence = frames[i]->len >= D11_TXH_LEN + D11_PHY_HDR_LEN + 24 ?
                le16_to_cpu(mac->seq_ctrl) >> 4 : 0xffff;
            records[i].shape = shape;
            records[i].ordinal = i;
            records[i].count = count;
            records[i].data = ieee80211_is_data(mac->frame_control);
            records[i].cookie = cookie ? cookie : (u32)(unsigned long)ti->rate_driver_data[1];
            brcms_txs_raw_identity(di->ampdu_session.wlc, sta ? sta : ti->rate_driver_data[0],
                                  records[i].cookie, &records[i].slot, &records[i].generation);
            if (single_ref) {
                records[i].cookie = single_ref->batch_cookie;
                records[i].slot = single_ref->slot;
                records[i].generation = single_ref->assoc_generation;
            }
        }
		if (ampdu) {
			struct ieee80211_hdr *mac = (void *)(frames[i]->data + D11_TXH_LEN + D11_PHY_HDR_LEN);
			struct ieee80211_hdr *first = (void *)(frames[0]->data + D11_TXH_LEN + D11_PHY_HDR_LEN);
			if (frames[i]->len < D11_TXH_LEN + D11_PHY_HDR_LEN + 24 ||
			    frames[i]->priority != frames[0]->priority ||
			    memcmp(mac->addr1, first->addr1, 6))
				return dma_fid_fail(di, "AMPDU mixes peer/TID");
			for (j = 0; j < i; j++) {
				struct ieee80211_hdr *prev = (void *)(frames[j]->data + D11_TXH_LEN + D11_PHY_HDR_LEN);
				if (mac->seq_ctrl == prev->seq_ctrl)
					return dma_fid_fail(di, "AMPDU repeats MAC sequence");
			}
		}
	}
	/* Never hand hardware plaintext to aggregate DMA, even on retries. */
	if ((le16_to_cpu(((struct d11txh *)frames[0]->data)->MacTxControlHigh) &
	     TXC_SECTYPE_MASK) && (ampdu || count != 1))
		return -ENOKEY;
	if (ampdu && IEEE80211_SKB_CB(frames[0])->control.enqueue_time > 1 &&
	    (IEEE80211_SKB_CB(frames[0])->control.enqueue_time & 1)) {
		if (count > hw->wlc->cc.max_batch)
			hw->wlc->cc.max_batch = count;
		if (count > 16)
			hw->wlc->cc.large_batches++;
	}
	error = dma_grant_reserve(di, count, ampdu, single_ref != NULL,
				  &cont[0], records, frames[0]->priority, native_enqueue_serial, &grant_serial);
	if (error)
		return error;
	error = dma_report_reserve(hw, frames, count, reports);
	if (error)
		goto rollback;
	for (i = 0; !native_fid && i < count; i++) {
		struct d11txh *h = (void *)frames[i]->data;

		h->TxFrameID = cpu_to_le16((oldfid[i] & ~TXFID_SEQ_MASK) |
					 ((di->fid_next + i) << TXFID_SEQ_SHIFT));
	}
	for (i = 0; i < count; i++) {
		addr[i] = dma_map_single(di->dmadev, frames[i]->data, frames[i]->len, DMA_TO_DEVICE);
		if (dma_mapping_error(di->dmadev, addr[i])) {
			error = -EIO;
			goto rollback;
		}
		mapped++;
	}
	/* Driver metadata is not DMA payload; publish it while the caller lock
	 * still excludes TXS, before the descriptor/doorbell commits ownership. */
	if (sta)
		for (i = 0; i < count; i++) {
			IEEE80211_SKB_CB(frames[i])->rate_driver_data[0] = sta;
			IEEE80211_SKB_CB(frames[i])->rate_driver_data[1] = (void *)(unsigned long)cookie;
		}
    if (native_fid) {
        error = brcms_txs_raw_commit(hw, records, count);
        if (error)
            goto rollback;
    }
	error = dma_grant_commit(hw, grant_serial);
	if (error)
		goto rollback;
	if (brcms_txs_native_service(hw))
		hw->txs.runtime->native_active_skb = frames[0];
	if (reusable)
		di->fid_serial++;
	/* No failure point follows the first descriptor/sidecar write. */
	index = di->txout;
	for (i = 0; i < count; i++) {
		struct brcms_dma_fid_entry *entry = &di->fid_ring[index];
		u32 flags = D64_CTRL1_SOF | D64_CTRL1_IOC | D64_CTRL1_EOF;

		if (index == di->ntxd - 1)
			flags |= D64_CTRL1_EOT;
		entry->grant_serial = grant_serial;
		entry->report = reports[i];
		entry->exposure = di->tx_fence.exposure;
		entry->cont = cont[i];
		entry->host_id = reusable ? di->fid_serial : 0;
		entry->native = native_fid;
		entry->frame_control = native_fid ? records[i].frame_control : 0;
		entry->skb = frames[i];
		entry->address = addr[i];
		entry->length = frames[i]->len;
		entry->fid = native_fid ? oldfid[i] : (oldfid[i] & ~TXFID_SEQ_MASK) |
			     ((di->fid_next + i) << TXFID_SEQ_SHIFT);
		entry->token = reusable ? tickets[i] : di->fid_next + i;
		di->fid_ids[entry->token] = entry->host_id;
		entry->ordinal = i;
		entry->count = count;
		/* Header is streaming mapped: use the prevalidated shape formula. */
		entry->shape = !ampdu ? TXC_AMPDU_NONE :
			(count == 1 || i == count - 1 ? TXC_AMPDU_LAST :
			 i == 0 ? TXC_AMPDU_FIRST : TXC_AMPDU_MIDDLE);
		dma64_dd_upd(di, di->txd64, addr[i], index, &flags, frames[i]->len);
		di->txp[index] = frames[i];
		di->fid_state[entry->token] = 1; /* published */
		brcms_cont_published(di->ampdu_session.wlc, &entry->cont, frames[i]);
		index = nexttxd(di, index);
	}
	if (reusable)
		di->fid_next = next_ticket;
	else
		di->fid_next += count;
	di->txout = index;
	dma_update_txavail(di);
	bcma_write32(di->core, DMA64TXREGOFFS(di, ptr),
		     di->xmtptrbase + I2B(di->txout, struct dma64desc));
	return 0;

rollback:
	for (i = 0; i < mapped; i++)
		dma_unmap_single(di->dmadev, addr[i], frames[i]->len, DMA_TO_DEVICE);
	for (i = 0; i < count; i++) {
		struct d11txh *h = (void *)frames[i]->data;
		h->TxFrameID = cpu_to_le16(oldfid[i]);
	}
	if (dma_report_rollback(hw, frames, count, reports))
		return -EPROTO; /* UNKNOWN retains the grant and all remaining credits. */
	dma_grant_abort(hw, grant_serial);
	return error;
}

static int dma_fid_publish(struct dma_info *di, struct sk_buff *frames[],
			   unsigned int count, struct ieee80211_sta *sta, u32 cookie)
{
	return dma_fid_publish_owned(di, frames, count, sta, cookie, NULL, 0);
}

/* Never queues or consumes on failure. The drain bank remains the CPU owner
 * until the same checked publication commits its physical descriptor. */
int dma_cont_try_submit(struct dma_pub *pub, struct sk_buff *skb,
			const struct brcms_cont_ref *ref)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);
	struct brcms_hardware *hw = di->ampdu_session.wlc->hw;
	struct sk_buff *one[] = { skb };
	int error;
	if (di->tx_fifo != TX_AC_BE_FIFO || !di->fid_ring ||
	    !brcms_cont_single_valid(hw->wlc, ref, skb))
		return dma_fid_fail(di, "CONT try-submit invalid CPU owner");
	if (!dma_tx_publish_allowed(pub)) {
		error = brcms_txs_publication_check(hw);
		return error ? error : -EIO;
	}
	if (di->ntxd - ntxdactive(di, di->txin, di->txout) - 1 <= TX_HEADROOM ||
	    (hw->txs.runtime && hw->txs.runtime->cont_native_prefix) ||
	    (brcms_txs_native_service(hw) && hw->txs.runtime->native_inflight))
		return -EAGAIN;
	return dma_fid_publish_owned(di, one, 1, NULL, 0, ref, 0);
}

/* Validate both TXS stages and every physical member before the first pop or
 * unmap. A mismatch stops; it never scans/skips another owner in the FIFO. */
int dma_fid_status_prepare(struct dma_pub *pub, struct tx_status *txs,
			   struct brcms_dma_tx_completion *done)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);
	struct brcms_dma_fid_entry *head;
	u32 raw;
	u16 end, index;
	unsigned int i, j, count;
	bool ampdu;
	struct brcms_c_info *wlc = di->ampdu_session.wlc;
	bool service = wlc && brcms_txs_service_active(wlc->hw);
	bool native = wlc && brcms_txs_completion_service(wlc->hw);
	bool reusable = native && (brcms_txs_service_profile(wlc->hw) || brcms_txs_continuous_profile(wlc->hw));

	bool group = wlc && !wlc->cc.scalar && brcms_txs_continuous_profile(wlc->hw);
	memset(done, 0, sizeof(*done));
	done->reusable = reusable;
	if (!wlc)
		return -EIO; /* detached quarantine has no callback target */
	if (brcms_txs_native_profile(di->ampdu_session.wlc->hw) && !native)
		return -EPERM; /* raw TXS never grants packet completion */
	if (!di->fid_ring || di->fid_fault || !dma_completion_allowed(di) ||
	    di->txin == di->txout)
		return dma_fid_fail(di, "status without active physical head");
	head = &di->fid_ring[di->txin];
	count = head->count;
	ampdu = head->shape != TXC_AMPDU_NONE;
	if (!head->skb || head->ordinal || !count || count > BRCMS_FID_MAX_MEMBERS ||
	    !head->token || head->token > BRCMS_FID_MAX_TOKEN ||
	    di->fid_state[head->token] != 1 ||
	    txs->frameid != head->fid ||
	    (native ? (!head->native || (reusable &&
		(!head->host_id || di->fid_ids[head->token] != head->host_id)) ||
		(!service && (ampdu || count != 1 || wlc->hw->txs.runtime->native_inflight != 1 ||
		 wlc->hw->txs.runtime->native_active_skb != head->skb))) :
		((head->fid & TXFID_SEQ_MASK) >> TXFID_SEQ_SHIFT) != head->token) ||
	    head->exposure != di->tx_fence.exposure ||
	    !!(txs->status & TX_STATUS_AMPDU) != ampdu ||
	    (txs->frameid & TXFID_QUEUE_MASK) != (native ? di->tx_fifo : TX_AC_BE_FIFO))
		return dma_fid_fail(di, "TXS FID/type differs from expected physical head");

	if (!dma_grant_report_valid(di, head->grant_serial, count, false))
		return dma_grant_fault(wlc->hw, "physical head lost grant identity");
	if (native && !ampdu && (txs->status & TX_STATUS_INTERMEDIATE))
		return 1; /* Valid intermediate keeps the physical head and credit. */
	/* INTERMEDIATE also marks the first AMPDU status package. Only ACK_RCV
	 * requires a BA continuation (as in brcms_c_ampdu_dotxstatus). A no-ACK
	 * AMPDU uses this status alone; keep CD/group/owner checks before reclaim
	 * and let the existing completion path retry or report NO_BACK. */

	if (ampdu && (txs->status & TX_STATUS_ACK_RCV)) {
		if (!(txs->status & TX_STATUS_INTERMEDIATE))
			return dma_fid_fail(di, "AMPDU ACK first-stage shape");
		/* Other FIFO first-status words have no BE sidecar. This short
		 * validation mode requires them drained before accepting a pair. */
		for (i = 0; !service && i < NFIFO; i++) {
			struct dma_pub *other = di->ampdu_session.wlc->hw->di[i];
			if (i != TX_AC_BE_FIFO && other && dma_txpending(other))
				return dma_fid_fail(di, "paired status with another FIFO outstanding");
		}
        {
            struct brcms_txs_pair pair;
            if (brcms_txs_ba(di->ampdu_session.wlc->hw, txs, &pair) != BRCMS_TXS_READY)
                return dma_fid_fail(di, "missing/invalid paired AMPDU status");
            done->s1 = pair.s1;
            done->s2 = pair.s2;
        }
		/* Missing second stage followed by a legal no-ACK first stage
		 * otherwise also passes V/AMPDU/!INTERMEDIATE. Reject that ambiguity,
		 * including used/retired tokens, before it can become a BA bitmap. */
		if (!service) {
			u16 candidate = (done->s1 & TXS_FID_MASK) >> TXS_FID_SHIFT;
			u16 token = (candidate & TXFID_SEQ_MASK) >> TXFID_SEQ_SHIFT;
			if ((candidate & TXFID_QUEUE_MASK) == TX_AC_BE_FIFO && token && di->fid_state[token])
				return dma_fid_fail(di, "paired word can be another BE first status");
		}
	}
	/* Status0 CD must be a valid ring position and cover the entire group. */
	if (dma_tx_completion_snapshot(pub, &raw))
		return dma_fid_fail(di, "unverified DMA completion snapshot");
	raw = ((raw & D64_XS0_CD_MASK) - di->xmtptrbase) & D64_XS0_CD_MASK;
	if (raw % sizeof(struct dma64desc))
		return dma_fid_fail(di, "unaligned DMA completion pointer");
	end = B2I(raw, struct dma64desc);
	if (end >= di->ntxd || ntxdactive(di, di->txin, end) < count ||
	    ntxdactive(di, di->txin, end) > ntxdactive(di, di->txin, di->txout))
		return dma_fid_fail(di, "DMA pointer does not cover physical group");
	index = di->txin;
	for (i = 0; i < count; i++, index = nexttxd(di, index)) {
		struct brcms_dma_fid_entry *entry = &di->fid_ring[index];
		u8 expected = !ampdu ? TXC_AMPDU_NONE :
			(count == 1 || i == count - 1 ? TXC_AMPDU_LAST :
			 i == 0 ? TXC_AMPDU_FIRST : TXC_AMPDU_MIDDLE);

		if (entry->grant_serial != head->grant_serial)
			return dma_grant_fault(wlc->hw, "physical group mixed grant serials");
		if (!entry->skb || entry->skb != di->txp[index] || entry->ordinal != i ||
		    entry->count != count || entry->shape != expected || !entry->token ||
		    (!reusable && entry->token != head->token + i) || entry->token > BRCMS_FID_MAX_TOKEN ||
		    (reusable && (entry->host_id != head->host_id ||
		                 di->fid_ids[entry->token] != entry->host_id)) ||
		    (!native && ((entry->fid & TXFID_SEQ_MASK) >> TXFID_SEQ_SHIFT) != entry->token) ||
		    entry->native != native || entry->exposure != di->tx_fence.exposure ||
		    di->fid_state[entry->token] != 1 ||
		    le32_to_cpu(di->txd64[index].addrlow) - di->dataoffsetlow != entry->address ||
		    (le32_to_cpu(di->txd64[index].ctrl2) & D64_CTRL2_BC_MASK) != entry->length)
			return dma_fid_fail(di, "physical group sidecar mismatch");
		if ((ampdu && wlc->wl->experimental_tx4_enabled &&
		     entry->cont.origin != BRCMS_CONT_OLD_BATCH) ||
		    !brcms_cont_posted_valid(wlc, &entry->cont, entry->skb))
			return dma_fid_fail(di, "physical group lost CONT receipt");
		if (reusable)
			for (j = 0; j < i; j++)
				if (done->tokens[j] == entry->token || done->frames[j] == entry->skb)
					return dma_fid_fail(di, "duplicate physical group member/ticket");
		if (!group && !dma_report_reserved(wlc->hw, &entry->report, entry->skb))
			return dma_grant_fault(wlc->hw, "physical member lost reserved report credit");
		done->reports[i] = entry->report;
		done->frames[i] = entry->skb;
		done->cont[i] = entry->cont;
		done->tokens[i] = entry->token;
		done->host_ids[i] = entry->host_id;
		done->fids[i] = entry->fid;
		done->frame_controls[i] = entry->frame_control;
	}
	if (group) {
		struct brcms_core_report_ref ref;
		if (!wlc->hw->txs.runtime)
			return dma_grant_fault(wlc->hw, "missing report ledger");
		ref = dma_report_ref(wlc->hw);
		if (!brcms_core_group_owned(wlc->hw, &ref, done, count))
			return dma_grant_fault(wlc->hw, "invalid group report owner");
	}
	done->grant_serial = head->grant_serial;
	if (done->grant_serial) {
		struct brcms_tx_grant *g = &wlc->hw->txs.runtime->grant;
		g->dma_members = 0;
		g->report_members = count;
		g->state = BRCMS_GRANT_REPORT;
	}
	/* Reclaim exactly the group covered by the one validated hardware CD.
	 * No second MMIO read or fallible operation is allowed after the first unmap. */
	index = di->txin;
	for (i = 0; i < count; i++) {
		dma_addr_t pa = le32_to_cpu(di->txd64[index].addrlow) - di->dataoffsetlow;
		unsigned int size = le32_to_cpu(di->txd64[index].ctrl2) & D64_CTRL2_BC_MASK;

		dma_unmap_single(di->dmadev, pa, size, DMA_TO_DEVICE);
		di->txd64[index].addrlow = cpu_to_le32(0xdeadbeef);
		di->txd64[index].addrhigh = cpu_to_le32(0xdeadbeef);
		di->txp[index] = NULL;
		memset(&di->fid_ring[index], 0, sizeof(di->fid_ring[index]));
		di->fid_state[done->tokens[i]] = 2; /* CPU-owned, awaiting all callbacks */
		brcms_cont_report_begin(wlc, &done->cont[i], done->frames[i]);
		index = nexttxd(di, index);
	}
	di->txin = index;
	dma_update_txavail(di);
	done->count = count;
	/* Entire group is now CPU-owned. Check all actual headers before the
	 * first ACK callback; corruption holds every member, never a suffix. */
	for (i = 0; i < count; i++) {
		struct d11txh *h = (void *)done->frames[i]->data;
		u8 expected = !ampdu ? TXC_AMPDU_NONE :
			(count == 1 || i == count - 1 ? TXC_AMPDU_LAST :
			 i == 0 ? TXC_AMPDU_FIRST : TXC_AMPDU_MIDDLE);
		if (le16_to_cpu(h->TxFrameID) != done->fids[i] ||
		    ((le16_to_cpu(h->MacTxControlLow) & TXC_AMPDU_MASK) >> TXC_AMPDU_SHIFT) != expected ||
            (native && (done->frames[i]->len < D11_TXH_LEN + D11_PHY_HDR_LEN + 2 ||
              le16_to_cpu(((struct ieee80211_hdr *)(done->frames[i]->data + D11_TXH_LEN + D11_PHY_HDR_LEN))->frame_control) != done->frame_controls[i]))) {
			for (i = 0; i < count; i++)
				__skb_queue_tail(&di->fid_cpu_hold, done->frames[i]);
			done->count = 0;
			return dma_fid_fail(di, "CPU group header differs from publication");
		}
	}
	return 0;
}

void dma_fid_status_finish(struct dma_pub *pub,
			   struct brcms_dma_tx_completion *done)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);
	unsigned int i;

	if (!dma_grant_report_valid(di, done->grant_serial, done->count, true)) {
		dma_grant_fault(di->ampdu_session.wlc->hw, "report lost current grant identity");
		return;
	}
	if (!dma_report_finished(di->ampdu_session.wlc->hw, done)) {
		pr_warn_ratelimited("brcmsmac: TX report count=%u processed=%u handled=%08x queued=%08x released=%08x\n",
			done->count, done->processed, done->handled,
			done->reports_queued, done->reports_released);
		dma_grant_fault(di->ampdu_session.wlc->hw, "physical report credit not settled");
		return; /* Do not add another queue owner after an ambiguous handoff. */
	}
	if (!done->count || done->processed != done->count ||
	    done->handled != (done->count == 32 ? U32_MAX : BIT(done->count) - 1)) {
		for (i = 0; i < done->count; i++)
			if (!(done->handled & BIT(i))) {
				__skb_queue_tail(&di->fid_cpu_hold, done->frames[i]);
				done->handled |= BIT(i);
			}
		dma_fid_fail(di, "incomplete physical completion callbacks");
		return;
	}
	for (i = 0; i < done->count; i++) {
		if (!(done->handled & BIT(i)) || !done->tokens[i] || done->tokens[i] > BRCMS_FID_MAX_TOKEN ||
		    di->fid_state[done->tokens[i]] != 2 ||
		    (!done->reusable && di->fid_ids[done->tokens[i]]) ||
		    (done->reusable && (!done->host_ids[i] ||
		      di->fid_ids[done->tokens[i]] != done->host_ids[i]))) {
			dma_fid_fail(di, "physical token retired twice");
			return;
		}
		if (!brcms_cont_report_valid(di->ampdu_session.wlc,
					    &done->cont[i], done->frames[i])) {
			dma_fid_fail(di, "CONT report receipt changed before retirement");
			return;
		}
	}
	for (i = 0; i < done->count; i++) {
		di->fid_state[done->tokens[i]] = done->reusable ? 0 : 3;
		if (done->reusable)
			di->fid_ids[done->tokens[i]] = 0;
	}
 if (brcms_txs_service_active(di->ampdu_session.wlc->hw))
  di->ampdu_session.wlc->hw->txs.runtime->service_completed += done->count;
 if (brcms_txs_native_service(di->ampdu_session.wlc->hw)) {
  struct brcms_tx_runtime *r = di->ampdu_session.wlc->hw->txs.runtime;
  if (done->count != 1 || r->native_inflight != 1 ||
      r->native_active_skb != done->frames[0]) {
   dma_fid_fail(di, "native report credit mismatch");
   return;
  }
  /* Callback may already have freed the skb. Compare identity only. */
  r->native_active_skb = NULL;
  r->native_inflight = 0;
  r->native_completed++;
 }
	for (i = 0; i < done->count; i++)
		brcms_cont_report_end(di->ampdu_session.wlc,
				     &done->cont[i], done->frames[i]);
	if (done->grant_serial && !brcms_txs_halted(di->ampdu_session.wlc->hw)) {
		struct brcms_tx_grant *g = &di->ampdu_session.wlc->hw->txs.runtime->grant;
		g->report_members = 0;
		g->state = BRCMS_GRANT_DRAINED;
	}
}


/* Submit/kick hold wl->lock; final purge instead follows callback/work join.
 * Prepared CPU frames keep their original D11 headers; draining never
 * prepares them twice or dereferences a stored STA. */
/* No MMIO or DMA stop inference. All inspected containers are wl->lock owned. */
/* wl->lock. Check physical/native ownership without treating the caller's
 * validated report/peer CPU queue as an alias of itself. */
bool dma_tx_skb_cpu_only(struct brcms_hardware *hw, const struct sk_buff *skb)
{
	const struct brcms_tx_runtime *r = hw->txs.runtime;
	struct sk_buff *q;
	unsigned int i, fifo;
	if (!r || r->native_queue_unknown || brcms_core_report_skb_owned(hw, skb) || skb == r->native_active_skb ||
	    r->native_queued > BRCMS_NATIVE_QUEUE_MAX || r->native_head >= BRCMS_NATIVE_QUEUE_MAX)
		return false;
	for (i = 0; i < r->native_queued; i++)
		if (r->native_pending[(r->native_head + i) % BRCMS_NATIVE_QUEUE_MAX].skb == skb)
			return false;
	for (fifo = 0; fifo < NFIFO; fifo++) {
		struct dma_info *di;
		if (!hw->di[fifo])
			continue;
		di = container_of(hw->di[fifo], struct dma_info, dma);
		for (i = 0; i < di->ntxd; i++)
			if (di->txp[i] == skb || (di->fid_ring && di->fid_ring[i].skb == skb))
				return false;
		skb_queue_walk(&di->fid_cpu_hold, q)
			if (q == skb)
				return false;
		skb_queue_walk(&di->ampdu_session.skb_list, q)
			if (q == skb)
				return false;
	}
	return true;
}

static bool dma_native_cpu_unshared(struct brcms_hardware *hw,
				    const struct sk_buff *skb)
{
	unsigned int fifo, i;
	struct sk_buff *queued;
	if (skb == hw->txs.runtime->native_active_skb ||
	    brcms_stream_skb_conflict(hw->wlc, skb))
		return false;
	for (fifo = 0; fifo < NFIFO; fifo++) {
		struct dma_info *di;
		if (!hw->di[fifo])
			continue;
		di = container_of(hw->di[fifo], struct dma_info, dma);
		for (i = 0; i < di->ntxd; i++)
			if (di->txp[i] == skb || (di->fid_ring && di->fid_ring[i].skb == skb))
				return false;
		skb_queue_walk(&di->fid_cpu_hold, queued)
			if (queued == skb)
				return false;
		skb_queue_walk(&di->ampdu_session.skb_list, queued)
			if (queued == skb)
				return false;
	}
	return true;
}

/* Cancel before the STA object leaves driver callbacks. Nonzero association
 * tags must match its current identity. The canonical zero tag denotes a
 * pre-association/control frame tied only to this still-live STA object.
 * Validate every entry before mutating; a conflict retains the whole queue. */
int dma_native_cancel_sta(struct brcms_hardware *hw, const void *sta)
{
	struct brcms_tx_runtime *r = hw->txs.runtime;
	struct sk_buff_head cancelled;
	struct sk_buff *skb;
	unsigned int i, j, kept = 0, prefix = 0, removed = 0, count;
	u16 slot;
	u32 generation;
	if (!sta && (!r || !r->stopping || !r->stop_finished))
		return -EINVAL;
	if (!r)
		return 0;
	if (r->native_head >= BRCMS_NATIVE_QUEUE_MAX || r->native_queued > BRCMS_NATIVE_QUEUE_MAX ||
	    r->cont_native_prefix > r->native_queued ||
	    (!r->cont_native_blocked && r->cont_native_prefix))
		goto conflict;
	if (!r->native_queued)
		return 0;
	if (r->native_queue_unknown || brcms_txs_halted(hw) || hw->wlc->wl->stream_fault)
		return -EIO;
	brcms_txs_raw_identity(hw->wlc, sta, 0, &slot, &generation);
	count = r->native_queued;
	for (i = 0; i < count; i++) {
		const struct brcms_native_pending *e = &r->native_pending[(r->native_head + i) % BRCMS_NATIVE_QUEUE_MAX];
		if (!e->skb || e->fifo >= NFIFO || !hw->di[e->fifo] ||
		    e->skb->len < D11_TXH_LEN + D11_PHY_HDR_LEN + 2 ||
		    e->skb->next || e->skb->prev ||
		    (IEEE80211_SKB_CB(e->skb)->flags & IEEE80211_TX_CTL_AMPDU) ||
		    IEEE80211_SKB_CB(e->skb)->rate_driver_data[0] != e->sta ||
		    (e->generation ? (!e->sta || e->slot >= BRCMS_STREAM_PEERS) : e->slot != 0xffff) ||
		    !dma_native_cpu_unshared(hw, e->skb))
			goto conflict;
		if (brcms_txs_continuous_profile(hw) &&
		    (!e->enqueue_serial || e->enqueue_serial > r->native_enqueue_serial ||
		     (i && r->native_pending[(r->native_head + i - 1) % BRCMS_NATIVE_QUEUE_MAX].enqueue_serial >= e->enqueue_serial)))
			goto conflict;
		for (j = 0; j < i; j++)
			if (r->native_pending[(r->native_head + j) % BRCMS_NATIVE_QUEUE_MAX].skb == e->skb)
				goto conflict;
		if (e->sta == sta && e->generation &&
		    (e->slot != slot || e->generation != generation))
			goto conflict;
	}
	skb_queue_head_init(&cancelled);
	for (i = 0; i < count; i++) {
		struct brcms_native_pending entry = r->native_pending[(r->native_head + i) % BRCMS_NATIVE_QUEUE_MAX];
		memset(&r->native_pending[(r->native_head + i) % BRCMS_NATIVE_QUEUE_MAX], 0, sizeof(entry));
		if (entry.sta == sta) {
			__skb_queue_tail(&cancelled, entry.skb);
			removed++;
		} else {
			r->native_pending[(r->native_head + kept) % BRCMS_NATIVE_QUEUE_MAX] = entry;
			kept++;
			if (i < r->cont_native_prefix)
				prefix++;
		}
	}
	r->native_queued = kept;
	r->cont_native_prefix = prefix;
	/* Queue/lease bookkeeping is complete before the first external release. */
	while ((skb = skb_dequeue(&cancelled))) {
		skb_pull(skb, D11_TXH_LEN + D11_PHY_HDR_LEN);
		ieee80211_free_txskb(hw->wlc->pub->ieee_hw, skb);
	}
	if (removed)
		brcms_pull_schedule(hw->wlc);
	return removed;
conflict:
	r->native_queue_unknown = true;
	brcms_txs_hold(hw, -EPROTO, "native CPU cancellation ownership conflict");
	return -EPROTO;
}

void dma_native_pending_purge(struct brcms_hardware *hw)
{
 struct brcms_tx_runtime *r = hw->txs.runtime;
 if (!r || r->native_queue_unknown)
  return;
 while (r->native_queued) {
  struct brcms_native_pending *e = &r->native_pending[r->native_head];
  struct sk_buff *skb = e->skb;
  memset(e, 0, sizeof(*e));
  r->native_head = (r->native_head + 1) % BRCMS_NATIVE_QUEUE_MAX;
  r->native_queued--;
  brcmu_pkt_buf_free_skb(skb); /* CPU queue only, no DMA unmap */
 }
 /* Final teardown has exclusive ownership; clearing bookkeeping is not
  * permission to wake queues or publish another frame. */
 r->native_pressure = false;
}

/* A continuous native frame enters one bounded CPU queue. Even an idle
 * transmitter uses the worker, so producer traffic cannot reserve the next
 * grant ahead of already scheduled peers. P3's unified peer selection follows. */
static bool dma_native_cpu_header_valid(struct sk_buff *skb)
{
	const struct ieee80211_hdr *mac;

	if (skb->len < D11_TXH_LEN + D11_PHY_HDR_LEN + 2 ||
	    (IEEE80211_SKB_CB(skb)->flags & IEEE80211_TX_CTL_AMPDU))
		return false;
	mac = (const void *)(skb->data + D11_TXH_LEN + D11_PHY_HDR_LEN);
	if (skb->len < D11_TXH_LEN + D11_PHY_HDR_LEN + ieee80211_hdrlen(mac->frame_control) ||
	    ieee80211_has_morefrags(mac->frame_control))
		return false;
	if (ieee80211_is_back_req(mac->frame_control)) {
		const struct ieee80211_bar *bar = (const void *)mac;
		if (skb->len < D11_TXH_LEN + D11_PHY_HDR_LEN + sizeof(*bar) ||
		    (le16_to_cpu(bar->control) & IEEE80211_BAR_CTRL_MULTI_TID))
			return false;
	}
	return true;
}

/* Only ordinary, unsubmitted native frames can use mac80211's filtered
 * retransmission path. Private aggregate/raw/held/CONT owners never enter it.
 * The STA pointer is compared as an identity, never dereferenced here. */
static bool dma_native_ps_eligible(struct brcms_hardware *hw,
		const struct brcms_native_pending *entry)
{
	struct brcms_exp_peer *p;
	struct ieee80211_tx_info *info;
	if (!entry->generation || entry->slot >= BRCMS_STREAM_PEERS ||
	    !hw->wlc->wl->stream_peers || !entry->skb)
		return false;
	p = &hw->wlc->wl->stream_peers[entry->slot];
	if (!p->used || p->detached || p->tx.sta != entry->sta ||
	    p->tx.slot != entry->slot || p->tx.scb != &p->scb ||
	    hw->wlc->wl->stream_assoc_generation[entry->slot] != entry->generation || !p->tx.ps_sleeping)
		return false;
	info = IEEE80211_SKB_CB(entry->skb);
	return !(info->flags & (IEEE80211_TX_CTL_AMPDU | IEEE80211_TX_CTL_NO_PS_BUFFER |
			      IEEE80211_TX_CTL_HW_80211_ENCAP));
}

bool dma_native_ps_pending(struct brcms_hardware *hw)
{
	struct brcms_tx_runtime *r = hw->txs.runtime;
	unsigned int i;
	if (!brcms_txs_continuous_profile(hw) || !r || r->native_queue_unknown ||
	    r->reports.used >= BRCMS_CORE_TX_REPORT_MAX)
		return false;
	if (r->native_head >= BRCMS_NATIVE_QUEUE_MAX || r->native_queued > BRCMS_NATIVE_QUEUE_MAX)
		return true; /* Let the owner audit retain a malformed queue. */
	for (i = 0; i < r->native_queued; i++)
		if (dma_native_ps_eligible(hw,
		    &r->native_pending[(r->native_head + i) % BRCMS_NATIVE_QUEUE_MAX]))
			return true;
	return false;
}

/* wl->lock, bounded core consumer only. Validate the WHOLE queue before
 * changing it, reserve a report first, detach the chosen owner, then enqueue.
 * No external callback or publication occurs while the old owner exists. */
int dma_native_ps_handoff(struct brcms_hardware *hw)
{
	struct brcms_tx_runtime *r = hw->txs.runtime;
	struct brcms_native_pending entry;
	struct brcms_core_report_ref ref;
	struct brcms_core_report_token token = {0};
	struct ieee80211_tx_info *info;
	u64 previous = 0;
	unsigned int i, j, chosen = BRCMS_NATIVE_QUEUE_MAX;
	int error;
	lockdep_assert_held(&hw->wlc->wl->lock);
	if (!brcms_txs_continuous_profile(hw) || !r || r->native_queue_unknown)
		return 0;
	if (!dma_native_ps_pending(hw))
		return 0;
	if (r->native_head >= BRCMS_NATIVE_QUEUE_MAX || r->native_queued > BRCMS_NATIVE_QUEUE_MAX ||
	    r->cont_native_prefix > r->native_queued ||
	    (!r->cont_native_blocked && r->cont_native_prefix))
		goto bad;
	for (i = 0; i < r->native_queued; i++) {
		const struct brcms_native_pending *e =
			&r->native_pending[(r->native_head + i) % BRCMS_NATIVE_QUEUE_MAX];
		u16 slot;
		u32 generation;
		if (!e->skb || !e->enqueue_serial || e->enqueue_serial <= previous ||
		    e->enqueue_serial > r->native_enqueue_serial || e->fifo >= NFIFO || !hw->di[e->fifo] ||
		    e->skb->next || e->skb->prev || !dma_native_cpu_header_valid(e->skb) ||
		    !dma_native_cpu_unshared(hw, e->skb) ||
		    IEEE80211_SKB_CB(e->skb)->rate_driver_data[0] != e->sta ||
		    (e->generation ? (!e->sta || e->slot >= BRCMS_STREAM_PEERS) : e->slot != 0xffff))
			goto bad;
		brcms_txs_raw_identity(hw->wlc, e->sta, 0, &slot, &generation);
		if (e->generation && (e->slot != slot || e->generation != generation))
			goto bad;
		for (j = 0; j < i; j++)
			if (r->native_pending[(r->native_head + j) % BRCMS_NATIVE_QUEUE_MAX].skb == e->skb)
				goto bad;
		previous = e->enqueue_serial;
		if (chosen == BRCMS_NATIVE_QUEUE_MAX && dma_native_ps_eligible(hw, e))
			chosen = i;
	}
	if (chosen == BRCMS_NATIVE_QUEUE_MAX)
		return 0;
	if (r->reports.order_serial == ~(u64)0)
		goto bad;
	entry = r->native_pending[(r->native_head + chosen) % BRCMS_NATIVE_QUEUE_MAX];
	ref = (struct brcms_core_report_ref){.slot = entry.slot,
		.assoc_generation = entry.generation, .vif_generation = hw->wlc->wl->cont_vif_generation,
		.tid = min_t(unsigned int, entry.skb->priority, IEEE80211_NUM_TIDS)};
	error = brcms_core_report_reserve(hw->wlc, &ref, entry.skb, &token);
	if (error == -EAGAIN)
		return 0;
	if (error)
		return error;
	for (i = chosen; i + 1 < r->native_queued; i++)
		r->native_pending[(r->native_head + i) % BRCMS_NATIVE_QUEUE_MAX] =
			r->native_pending[(r->native_head + i + 1) % BRCMS_NATIVE_QUEUE_MAX];
	memset(&r->native_pending[(r->native_head + r->native_queued - 1) % BRCMS_NATIVE_QUEUE_MAX],
	       0, sizeof(entry));
	r->native_queued--;
	if (r->cont_native_blocked && chosen < r->cont_native_prefix)
		r->cont_native_prefix--;
	/* Restore only the original 802.11 view; SEQ, crypto bytes and PN stay
	 * intact. The core sets RETRANSMISSION before its late TX dispatcher. */
	skb_pull(entry.skb, D11_TXH_LEN + D11_PHY_HDR_LEN);
	info = IEEE80211_SKB_CB(entry.skb);
	ieee80211_tx_info_clear_status(info);
	info->flags &= ~(IEEE80211_TX_STAT_ACK | IEEE80211_TX_STAT_NOACK_TRANSMITTED |
			 IEEE80211_TX_STAT_AMPDU | IEEE80211_TX_STAT_AMPDU_NO_BACK |
			 IEEE80211_TX_STATUS_EOSP);
	info->flags |= IEEE80211_TX_STAT_TX_FILTERED;
	error = brcms_core_report_enqueue(hw->wlc, &token, entry.skb);
	if (error)
		return error; /* The reserved identity retains this known CPU frame. */
	brcms_c_native_queue_flow(hw->wlc);
	brcms_pull_schedule(hw->wlc);
	return 1;
bad:
	return dma_grant_fault(hw, "native PS handback ownership conflict");
}

static int dma_continuous_native_submit(struct dma_info *di, struct sk_buff *skb)
{
	struct brcms_hardware *hw = di->ampdu_session.wlc->hw;
	struct brcms_tx_runtime *r = hw->txs.runtime;
	struct brcms_native_pending *entry;
	unsigned int i;
	int error;

	lockdep_assert_held(&hw->wlc->wl->lock);
	if (!r) {
		brcms_txs_hold(hw, -EIO, "continuous native submission without runtime");
		error = -EIO;
		goto hold;
	}
	/* Never add a second list owner when this handoff is ambiguous. */
	if (r->native_head >= BRCMS_NATIVE_QUEUE_MAX || r->native_queued > BRCMS_NATIVE_QUEUE_MAX ||
	    r->cont_native_prefix > r->native_queued ||
	    (!r->cont_native_blocked && r->cont_native_prefix) || skb->next || skb->prev)
		return dma_grant_fault(hw, "continuous native CPU queue geometry/link conflict");
	for (i = 0; i < r->native_queued; i++)
		if (r->native_pending[(r->native_head + i) % BRCMS_NATIVE_QUEUE_MAX].skb == skb)
			return dma_grant_fault(hw, "duplicate continuous native CPU handoff");
	if (!dma_native_cpu_unshared(hw, skb))
		return dma_grant_fault(hw, "continuous native handoff aliases another owner");
	if (!dma_native_cpu_header_valid(skb)) {
		error = dma_fid_fail(di, "continuous native CPU header outside contract");
		goto hold;
	}
	if (r->native_queue_unknown || brcms_txs_halted(hw)) {
		error = -EIO;
		goto hold;
	}
	if (!r->running || !hw->wlc->pub->up || hw->wlc->wl->stream_stopping ||
	    hw->wlc->wl->stream_fault) {
		/* This unique CPU frame was never submitted. Preserve truthful drop
		 * bookkeeping, with its original 802.11 header restored. */
		skb_pull(skb, D11_TXH_LEN + D11_PHY_HDR_LEN);
		ieee80211_free_txskb(hw->wlc->pub->ieee_hw, skb);
		return -ESHUTDOWN;
	}
	if (!di->fid_ring || di->tx_fifo >= NFIFO || !dma_completion_allowed(di)) {
		error = dma_fid_fail(di, "continuous native submission lost DMA contract");
		goto hold;
	}
	if (r->native_queued + brcms_pull_native_reserved(hw) >= BRCMS_NATIVE_QUEUE_MAX) {
		/* Late/non-TXQ arrivals can exhaust the reserved CPU headroom. A
		 * known unsubmitted frame is locally dropped, never a global HOLD. */
		skb_pull(skb, D11_TXH_LEN + D11_PHY_HDR_LEN);
		ieee80211_free_txskb(hw->wlc->pub->ieee_hw, skb);
		brcms_c_native_queue_flow(hw->wlc);
		return -ENOSPC;
	}
	entry = &r->native_pending[(r->native_head + r->native_queued) % BRCMS_NATIVE_QUEUE_MAX];
	if (entry->skb || entry->enqueue_serial)
		return dma_grant_fault(hw, "continuous native queue tail already owned");
	if (r->native_enqueue_serial == ~(u64)0) {
		error = dma_fid_fail(di, "continuous native enqueue serial exhausted");
		goto hold;
	}
	entry->enqueue_serial = ++r->native_enqueue_serial;
	entry->skb = skb;
	entry->fifo = di->tx_fifo;
	entry->sta = IEEE80211_SKB_CB(skb)->rate_driver_data[0];
	brcms_txs_raw_identity(hw->wlc, entry->sta, 0, &entry->slot, &entry->generation);
	r->native_queued++;
	brcms_c_native_queue_flow(hw->wlc);
	brcms_native_schedule(hw->wlc);
	brcms_core_schedule(hw->wlc);
	return 0; /* accepted CPU ownership; no map, publication or ACK */
hold:
	__skb_queue_tail(&di->fid_cpu_hold, skb);
	return error;
}

bool dma_native_before_pending(struct brcms_hardware *hw, const void *sta,
                               u16 slot, u32 generation, u64 cutoff)
{
	const struct brcms_tx_runtime *r = hw->txs.runtime;
	unsigned int i;
	u64 previous = 0;
	u16 current_slot;
	u32 current_generation;
	bool pending = false;
	lockdep_assert_held(&hw->wlc->wl->lock);
	if (!r || r->native_queue_unknown || brcms_txs_halted(hw))
		return true;
	if (!brcms_txs_continuous_profile(hw) || !sta || !generation ||
	    slot >= BRCMS_STREAM_PEERS || cutoff > r->native_enqueue_serial ||
	    r->native_head >= BRCMS_NATIVE_QUEUE_MAX || r->native_queued > BRCMS_NATIVE_QUEUE_MAX)
		goto bad;
	brcms_txs_raw_identity(hw->wlc, sta, 0, &current_slot, &current_generation);
	if (current_slot != slot || current_generation != generation)
		goto bad;
	for (i = 0; i < r->native_queued; i++) {
		const struct brcms_native_pending *e = &r->native_pending[(r->native_head + i) % BRCMS_NATIVE_QUEUE_MAX];
		if (!e->skb || !e->enqueue_serial || e->enqueue_serial <= previous ||
		    e->enqueue_serial > r->native_enqueue_serial)
			goto bad;
		previous = e->enqueue_serial;
		if (e->sta != sta)
			continue;
		if (e->generation && (e->generation != generation || e->slot != slot))
			goto bad;
		pending |= e->enqueue_serial <= cutoff;
	}
	if (r->grant.state != BRCMS_GRANT_IDLE && r->grant.kind == BRCMS_GRANT_NATIVE &&
	    r->grant.slot == slot && r->grant.assoc_generation == generation) {
		if (r->grant.native_enqueue_serial > r->native_enqueue_serial)
			goto bad;
		/* Zero belongs to a direct internal publication with no CPU serial.
		 * Never declare it newer than the cutoff; wait for actual retirement. */
		pending |= !r->grant.native_enqueue_serial || r->grant.native_enqueue_serial <= cutoff;
	}
	return pending;
bad:
	dma_grant_fault(hw, "continuous native prefix closure lost identity");
	return true;
}

static void dma_continuous_native_kick(struct brcms_hardware *hw)
{
	struct brcms_tx_runtime *r = hw->txs.runtime;
	struct brcms_native_pending *entry;
	struct dma_info *di;
	struct sk_buff *one[1];
	unsigned int i, j, chosen = BRCMS_NATIVE_QUEUE_MAX;
	u64 previous = 0;
	int error;

	lockdep_assert_held(&hw->wlc->wl->lock);
	if (!r || !r->running || r->native_queue_unknown || brcms_txs_halted(hw) ||
	    !hw->wlc->pub->up || hw->wlc->wl->stream_stopping || hw->wlc->wl->stream_fault ||
	    !r->native_queued || !dma_tx_grant_ready(hw))
		return;
	if (r->native_head >= BRCMS_NATIVE_QUEUE_MAX || r->native_queued > BRCMS_NATIVE_QUEUE_MAX ||
	    r->cont_native_prefix > r->native_queued ||
	    (!r->cont_native_blocked && r->cont_native_prefix)) {
		dma_grant_fault(hw, "continuous native kick lost queue geometry");
		return;
	}
	for (i = 0; i < r->native_queued; i++) {
		entry = &r->native_pending[(r->native_head + i) % BRCMS_NATIVE_QUEUE_MAX];
		if (!entry->skb || !entry->enqueue_serial || entry->enqueue_serial <= previous ||
		    entry->enqueue_serial > r->native_enqueue_serial || entry->fifo >= NFIFO ||
		    !hw->di[entry->fifo] ||
		    (entry->generation ? (!entry->sta || entry->slot >= BRCMS_STREAM_PEERS) : entry->slot != 0xffff)) {
			dma_grant_fault(hw, "continuous native queue metadata/serial conflict");
			return;
		}
		previous = entry->enqueue_serial;
		error = brcms_native_lease_allows(hw->wlc, entry);
		if (error < 0)
			return;
		if (error && chosen == BRCMS_NATIVE_QUEUE_MAX)
			chosen = i;
	}
	if (chosen == BRCMS_NATIVE_QUEUE_MAX)
		return;
	entry = &r->native_pending[(r->native_head + chosen) % BRCMS_NATIVE_QUEUE_MAX];
	if (entry->skb->next || entry->skb->prev ||
	    !dma_native_cpu_unshared(hw, entry->skb) || !dma_native_cpu_header_valid(entry->skb) ||
	    IEEE80211_SKB_CB(entry->skb)->rate_driver_data[0] != entry->sta) {
		dma_grant_fault(hw, "continuous native kick lost CPU ownership");
		return;
	}
	for (j = 0; j < r->native_queued; j++)
		if (j != chosen && r->native_pending[(r->native_head + j) % BRCMS_NATIVE_QUEUE_MAX].skb == entry->skb) {
			dma_grant_fault(hw, "continuous native selected duplicate CPU identity");
			return;
		}
	di = container_of(hw->di[entry->fifo], struct dma_info, dma);
	one[0] = entry->skb;
	if (brcms_cc_revoked(hw->wlc, one[0], TXOFF))
		goto remove_cpu;
	error = dma_fid_publish_owned(di, one, 1, NULL, 0, NULL, entry->enqueue_serial);
	if (error == -EAGAIN || error == -ENOSPC)
		return;
	if (error) {
		dma_fid_fail(di, "continuous native queued publication failed");
		return;
	}
	one[0] = NULL;
remove_cpu:
	/* Only queue metadata moves after handoff; never read submitted payload. */
	if (!chosen) {
		memset(entry, 0, sizeof(*entry));
		r->native_head = (r->native_head + 1) % BRCMS_NATIVE_QUEUE_MAX;
	} else {
		for (i = chosen; i + 1 < r->native_queued; i++)
			r->native_pending[(r->native_head + i) % BRCMS_NATIVE_QUEUE_MAX] =
				r->native_pending[(r->native_head + i + 1) % BRCMS_NATIVE_QUEUE_MAX];
		memset(&r->native_pending[(r->native_head + r->native_queued - 1) % BRCMS_NATIVE_QUEUE_MAX],
		       0, sizeof(*entry));
	}
	r->native_queued--;
	if (r->cont_native_blocked && chosen < r->cont_native_prefix)
		r->cont_native_prefix--;
	if (one[0]) {
		skb_pull(one[0], TXOFF);
		ieee80211_free_txskb(hw->wlc->pub->ieee_hw, one[0]);
	}
	brcms_c_native_queue_flow(hw->wlc);
	brcms_pull_schedule(hw->wlc);
}

static int dma_native_submit(struct dma_info *di, struct sk_buff *skb)
{
 struct brcms_hardware *hw = di->ampdu_session.wlc->hw;
 struct brcms_tx_runtime *r = hw->txs.runtime;
 struct brcms_native_pending *e;
 struct ieee80211_tx_info *ti = IEEE80211_SKB_CB(skb);
 unsigned int i;
 struct sk_buff *one[1] = { skb };
 int error;

 if (brcms_txs_continuous_profile(hw))
  return dma_continuous_native_submit(di, skb);

 /* A duplicated handoff must not put a DMA-owned pointer in a CPU queue. */
 if (skb == r->native_active_skb)
  return dma_fid_fail(di, "duplicate active native skb handoff");
 for (i = 0; i < r->native_queued; i++)
  if (r->native_pending[(r->native_head + i) % BRCMS_NATIVE_QUEUE_MAX].skb == skb)
   return dma_fid_fail(di, "duplicate queued native skb handoff");
 if (!di->fid_ring || !dma_completion_allowed(di) ||
     (ti->flags & IEEE80211_TX_CTL_AMPDU) ||
     di->tx_fifo >= NFIFO || skb->len < D11_TXH_LEN + D11_PHY_HDR_LEN + 2) {
  error = dma_fid_fail(di, "native submission outside checked contract");
  goto hold;
 }
 if (ktime_get_ns() >= r->lab.deadline_ns) {
  brcms_txs_raw_close(hw, BRCMS_RAW_DEADLINE, 0, false);
  error = -ESHUTDOWN;
  goto hold;
 }
 if (!r->native_inflight && !r->native_queued && !r->cont_native_blocked &&
     (r->lab.state == BRCMS_RAW_WARMUP || r->lab.state == BRCMS_NATIVE_ONLY)) {
  error = dma_fid_publish(di, one, 1, NULL, 0);
  if (!error)
   return 0;
  if (!brcms_txs_expected_close(hw, error))
   dma_fid_fail(di, "native direct publication failed");
  goto hold;
 }
 if (r->native_queued >= BRCMS_NATIVE_QUEUE_MAX) {
  error = dma_fid_fail(di, "native CPU queue limit");
  goto hold;
 }
 e = &r->native_pending[(r->native_head + r->native_queued) % BRCMS_NATIVE_QUEUE_MAX];
 e->skb = skb;
 e->fifo = di->tx_fifo;
 e->sta = ti->rate_driver_data[0];
 brcms_txs_raw_identity(hw->wlc, e->sta, 0, &e->slot, &e->generation);
 r->native_queued++;
 brcms_c_native_queue_flow(hw->wlc);
 return 0; /* accepted CPU ownership, not a physical publication */
hold:
 __skb_queue_tail(&di->fid_cpu_hold, skb);
 return brcms_txs_expected_close(hw, error) ? 0 : error;
}

void dma_native_kick(struct brcms_hardware *hw)
{
 struct brcms_tx_runtime *r = hw->txs.runtime;
 struct brcms_native_pending *e;
 struct dma_info *di;
 struct sk_buff *one[1];
 u16 slot;
 u32 generation;
 int error;

 if (brcms_txs_continuous_profile(hw)) {
  dma_continuous_native_kick(hw);
  return;
 }
 if (!r || brcms_txs_halted(hw) ||
     (r->lab.state != BRCMS_RAW_WARMUP && r->lab.state != BRCMS_NATIVE_ONLY &&
      !(brcms_txs_warmup_profile(hw) &&
        (r->lab.state == BRCMS_RAW_ARMED || r->lab.state == BRCMS_NATIVE_SERVICE))) ||
     r->native_inflight || !r->native_queued ||
     (r->cont_native_blocked && !r->cont_native_prefix))
  return;
 e = &r->native_pending[r->native_head];
 if (!e->skb || e->fifo >= NFIFO || !hw->di[e->fifo]) {
  brcms_txs_hold(hw, -EPROTO, "native CPU queue lost FIFO identity");
  return;
 }
 di = container_of(hw->di[e->fifo], struct dma_info, dma);
 if (!(r->lab.state == BRCMS_RAW_ARMED ? dma_operational(di, true) :
       dma_completion_allowed(di))) {
  dma_fid_fail(di, "native queued publication lost DMA access");
  return;
 }
 if (ktime_get_ns() >= r->lab.deadline_ns) {
  brcms_txs_raw_close(hw, BRCMS_RAW_DEADLINE, 0, false);
  return;
 }
 if (r->lab.state == BRCMS_NATIVE_SERVICE &&
     di->ntxd - ntxdactive(di, di->txin, di->txout) - 1 == 0)
  return; /* keep CPU ownership until a completion returns ring space */
 if (e->generation) {
  brcms_txs_raw_identity(hw->wlc, e->sta, 0, &slot, &generation);
  if (slot != e->slot || generation != e->generation) {
   dma_fid_fail(di, "native queued STA lifetime changed");
   return; /* queued skb remains CPU owned */
  }
 }
 one[0] = e->skb;
 memset(e, 0, sizeof(*e));
 r->native_head = (r->native_head + 1) % BRCMS_NATIVE_QUEUE_MAX;
 r->native_queued--;
 if (r->cont_native_blocked && r->cont_native_prefix)
  r->cont_native_prefix--;
 error = dma_fid_publish(di, one, 1, NULL, 0);
 if (error) {
  if (!brcms_txs_expected_close(hw, error))
   dma_fid_fail(di, "queued native publication failed");
  __skb_queue_tail(&di->fid_cpu_hold, one[0]);
 }
 brcms_c_native_queue_flow(hw->wlc);
}

/* Called only with publication closed. This verifies software ownership,
 * not a new hardware epoch. Native terminal preflight already checked CD. */
bool dma_native_drained(struct brcms_hardware *hw)
{
 unsigned int fifo, i;
 for (fifo = 0; fifo < NFIFO; fifo++) {
  struct dma_info *di;
  if (!hw->di[fifo])
   continue;
  di = container_of(hw->di[fifo], struct dma_info, dma);
  if (!di->ntxd)
   continue;
  if (!dma_completion_allowed(di) || !di->fid_ring ||
      di->txin != di->txout || !skb_queue_empty(&di->fid_cpu_hold) ||
      !skb_queue_empty(&di->ampdu_session.skb_list))
   return false;
  for (i = 0; i < di->ntxd; i++)
   if (di->txp[i] || di->fid_ring[i].skb)
    return false;
  if (!hw->wlc->cc.scalar &&
      !memchr_inv(di->fid_state, 0, sizeof(di->fid_state)) &&
      !memchr_inv(di->fid_ids, 0, sizeof(di->fid_ids)))
   continue;
  for (i = 1; i <= BRCMS_FID_MAX_TOKEN; i++)
   if (di->fid_state[i] == 1 || di->fid_state[i] == 2 || di->fid_ids[i])
    return false; /* posted or CPU/report ticket not retired */
 }
 return true;
}

void dma_native_raw_release(struct brcms_hardware *hw)
{
 struct brcms_tx_runtime *r = hw->txs.runtime;
 unsigned int i;
 /* Bounded CPU queue crosses ARM without unmapping or re-preparing. Its
  * publications now consume the ordinary raw setup/data quotas. */
 for (i = 0; r && i < BRCMS_NATIVE_QUEUE_MAX &&
      (r->lab.state == BRCMS_RAW_ARMED || r->lab.state == BRCMS_NATIVE_SERVICE) &&
      r->native_queued; i++) {
  unsigned int before = r->native_queued;
  dma_native_kick(hw);
  if (r->native_queued == before)
   break; /* bounded continuation resumes from the actual TXS callback */
 }
 /* ARM can follow a denied QUIESCE wake even with no pending CPU frame. */
 brcms_c_native_queue_flow(hw->wlc);
}

/* Consumes this CPU skb on every return, including map/fence failure. */
static int dma_txenq(struct dma_info *di, struct sk_buff *p)
{
	unsigned char *data;
	uint len;
	u16 txout;
	u32 flags = 0;
	dma_addr_t pa;

	if (brcms_txs_native_service(di->ampdu_session.wlc->hw) ||
	    (brcms_txs_continuous_profile(di->ampdu_session.wlc->hw) &&
	     !(IEEE80211_SKB_CB(p)->flags & IEEE80211_TX_CTL_AMPDU)))
		return dma_native_submit(di, p);

    if (!dma_operational(di, true)) {
        int expected = di->fid_ring && di->ampdu_session.wlc ?
            brcms_txs_publication_check(di->ampdu_session.wlc->hw) : 0;
        if (di->fid_ring)
            __skb_queue_tail(&di->fid_cpu_hold, p);
        else
            brcmu_pkt_buf_free_skb(p);
        /* CPU entry consumed; no mapping or descriptor changed. */
        return expected == -ESHUTDOWN ? 0 : -EIO;
    }

	if (di->fid_ring) {
		struct sk_buff *frames[1] = { p };
		int error = dma_fid_publish(di, frames, 1, NULL, 0);
		if (error) {
			if (!brcms_txs_expected_close(di->ampdu_session.wlc->hw, error))
				dma_fid_fail(di, "native single publication refused");
			__skb_queue_tail(&di->fid_cpu_hold, p);
		}
		return brcms_txs_expected_close(di->ampdu_session.wlc->hw, error) ? 0 : error;
	}
	txout = di->txout;

	if (nexttxd(di, txout) == di->txin) {
		brcmu_pkt_buf_free_skb(p);
		return -ENOSPC;
	}

	/*
	 * obtain and initialize transmit descriptor entry.
	 */
	data = p->data;
	len = p->len;

	/* get physical address of buffer start */
	pa = dma_map_single(di->dmadev, data, len, DMA_TO_DEVICE);
	/* if mapping failed, free skb */
	if (dma_mapping_error(di->dmadev, pa)) {
		struct brcms_c_info *wlc = di->ampdu_session.wlc;
		struct ieee80211_tx_info *ti = IEEE80211_SKB_CB(p);

		if (wlc && wlc->wl->experimental_tx4_enabled &&
		    p->priority == wlc->wl->exp_tx4.tid && (ti->flags & IEEE80211_TX_CTL_AMPDU)) {
			brcms_exp_tx4_poison(wlc, "retry DMA mapping error");
			ieee80211_free_txskb(wlc->pub->ieee_hw, p);
		} else {
			brcmu_pkt_buf_free_skb(p);
		}
		return -EIO;
	}
	/* With a DMA segment list, Descriptor table is filled
	 * using the segment list instead of looping over
	 * buffers in multi-chain DMA. Therefore, EOF for SGLIST
	 * is when end of segment list is reached.
	 */
	flags = D64_CTRL1_SOF | D64_CTRL1_IOC | D64_CTRL1_EOF;
	if (txout == (di->ntxd - 1))
		flags |= D64_CTRL1_EOT;

	dma64_dd_upd(di, di->txd64, pa, txout, &flags, len);

	txout = nexttxd(di, txout);

	/* save the packet */
	di->txp[prevtxd(di, txout)] = p;

	/* bump the tx descriptor index */
	di->txout = txout;
	return 0;
}

/* Experimental retries have already crossed a real DMA reclaim/unmap.
 * Map all, verify all shape marks, then publish all; failure preserves the
 * CPU-owned frames in quarantine and never exposes a partial aggregate. */
static void ampdu_stream_finalize(struct dma_info *di)
{
 struct brcms_ampdu_session *s = &di->ampdu_session;
 struct brcms_c_info *wlc = s->wlc;
 struct sk_buff *frames[BRCMS_EXP_TX16_BATCH], *p;
 dma_addr_t addr[BRCMS_EXP_TX16_BATCH];
 struct brcms_exp_tx4 *owner = NULL;
 unsigned int n = 0, i, mapped = 0;
 u16 txout;
 const char *reason = "retry aggregate owner/shape mismatch";
 if (!dma_operational(di, true) || wlc->wl->stream_fault)
  return;
 if (di->fid_ring) {
  dma_fid_fail(di, "legacy retry publisher bypassed BE allocator");
  return;
 }
 if (wlc->wl->stream_fault)
  return;
 skb_queue_walk(&s->skb_list, p) {
  if (n >= BRCMS_EXP_TX16_BATCH)
   goto fail;
  if (!owner)
   owner = brcms_exp_owner(wlc, IEEE80211_SKB_CB(p), false);
  if (!owner || !brcms_exp_owner_matches(wlc, owner, p))
   goto fail;
  frames[n++] = p;
 }
 if (!n || di->ntxd - ntxdactive(di, di->txin, di->txout) - 1 < n)
  goto fail;
 brcms_c_ampdu_finalize(s);
 for (i = 0; i < n; i++) {
  struct d11txh *txh = (void *)frames[i]->data;
  u16 type = (le16_to_cpu(txh->MacTxControlLow) & TXC_AMPDU_MASK) >> TXC_AMPDU_SHIFT;
  if (type != (n == 1 || i == n - 1 ? TXC_AMPDU_LAST :
               i == 0 ? TXC_AMPDU_FIRST : TXC_AMPDU_MIDDLE))
   goto fail;
  addr[i] = dma_map_single(di->dmadev, frames[i]->data, frames[i]->len, DMA_TO_DEVICE);
  if (dma_mapping_error(di->dmadev, addr[i])) {
   reason = "retry atomic DMA mapping error";
   goto fail;
  }
  mapped++;
 }
 for (i = 0; i < n; i++)
  WARN_ON_ONCE(skb_dequeue(&s->skb_list) != frames[i]);
 txout = di->txout;
 for (i = 0; i < n; i++) {
  u32 flags = D64_CTRL1_SOF | D64_CTRL1_IOC | D64_CTRL1_EOF;
  if (txout == di->ntxd - 1)
   flags |= D64_CTRL1_EOT;
  dma64_dd_upd(di, di->txd64, addr[i], txout, &flags, frames[i]->len);
  di->txp[txout] = frames[i];
  txout = nexttxd(di, txout);
 }
 di->txout = txout;
 bcma_write32(di->core, DMA64TXREGOFFS(di, ptr),
              di->xmtptrbase + I2B(di->txout, struct dma64desc));
 brcms_c_ampdu_reset_session(s, wlc);
 return;
fail:
 for (i = 0; i < mapped; i++)
  dma_unmap_single(di->dmadev, addr[i], frames[i]->len, DMA_TO_DEVICE);
 brcms_exp_tx4_poison(wlc, reason);
 while ((p = skb_dequeue(&s->skb_list)))
  brcms_exp_quarantine(wlc, p, reason);
 brcms_c_ampdu_reset_session(s, wlc);
}

static void ampdu_finalize(struct dma_info *di)
{
	struct brcms_ampdu_session *session = &di->ampdu_session;
	struct sk_buff *p;
	if (!dma_operational(di, true)) {
		if (session->wlc)
			brcms_txs_publication_check(session->wlc->hw);
		return; /* untouched CPU staging is purged at teardown */
	}
	if (WARN_ON(skb_queue_empty(&session->skb_list)))
		return;
	if (di->fid_ring) {
		struct sk_buff *frames[BRCMS_FID_MAX_MEMBERS];
		struct brcms_exp_tx4 *owner = NULL;
		unsigned int count = 0;
		int ret;
		skb_queue_walk(&session->skb_list, p) {
			if (count == BRCMS_FID_MAX_MEMBERS) {
				dma_fid_fail(di, "staging member overflow");
				return;
			}
			if (session->wlc->wl->experimental_tx4_enabled) {
				if (!owner)
					owner = brcms_exp_owner(session->wlc, IEEE80211_SKB_CB(p), false);
				if (!owner || !brcms_exp_owner_matches(session->wlc, owner, p)) {
					while ((p = skb_dequeue(&session->skb_list)))
						__skb_queue_tail(&di->fid_cpu_hold, p);
					brcms_c_ampdu_reset_session(session, session->wlc);
					dma_fid_fail(di, "staged BE owner/cookie/generation mismatch");
					return;
				}
			}
			frames[count++] = p;
		}
		brcms_c_ampdu_finalize(session);
		while (skb_dequeue(&session->skb_list))
			;
		ret = dma_fid_publish(di, frames, count, NULL, 0);
		if (ret) {
			unsigned int i;
			for (i = 0; i < count; i++)
				__skb_queue_tail(&di->fid_cpu_hold, frames[i]);
		}
		brcms_c_ampdu_reset_session(session, session->wlc);
		if (ret && !brcms_txs_expected_close(session->wlc->hw, ret))
			dma_fid_fail(di, "staged BE publication refused");
		return;
	}
	if (session->wlc->wl->experimental_tx4_enabled) {
		ampdu_stream_finalize(di);
		return;
	}
	brcms_c_ampdu_finalize(session);
	while ((p = skb_dequeue(&session->skb_list)))
		dma_txenq(di, p);
	bcma_write32(di->core, DMA64TXREGOFFS(di, ptr),
		     di->xmtptrbase + I2B(di->txout, struct dma64desc));
	brcms_c_ampdu_reset_session(session, session->wlc);
}

static void prep_ampdu_frame(struct dma_info *di, struct sk_buff *p)
{
 struct brcms_ampdu_session *session = &di->ampdu_session;
 struct brcms_c_info *wlc = session->wlc;
 struct brcms_exp_tx4 *owner = NULL;
 struct sk_buff *first;
 int ret;
 if (wlc->wl->experimental_tx4_enabled) {
  owner = brcms_exp_owner(wlc, IEEE80211_SKB_CB(p), false);
  if (!owner || !brcms_exp_owner_matches(wlc, owner, p)) {
   brcms_exp_quarantine(wlc, p, "retry incoming owner mismatch");
   return;
  }
  first = skb_peek(&session->skb_list);
  if (first && brcms_exp_owner(wlc, IEEE80211_SKB_CB(first), false) != owner)
   ampdu_finalize(di);
  if (wlc->wl->stream_fault) {
   brcms_exp_quarantine(wlc, p, "retry after staging fault");
   return;
  }
 }
 ret = brcms_c_ampdu_add_frame(session, p, owner ? owner->scb : &wlc->pri_scb);
 if (ret == -ENOSPC) {
  ampdu_finalize(di);
  if (wlc->wl->stream_fault) {
   brcms_exp_quarantine(wlc, p, "retry after staging publication fault");
   return;
  }
  ret = brcms_c_ampdu_add_frame(session, p, owner ? owner->scb : &wlc->pri_scb);
 }
 if (ret && owner)
  brcms_exp_quarantine(wlc, p, "retry staging rejected");
 WARN_ON(ret);
}

/* Update count of available tx descriptors based on current DMA state */
static void dma_update_txavail(struct dma_info *di)
{
	if (di->fid_fault) {
		di->dma.txavail = 0;
		return;
	}
	/*
	 * Available space is number of descriptors less the number of
	 * active descriptors and the number of queued AMPDU frames.
	 */
	di->dma.txavail = di->ntxd - ntxdactive(di, di->txin, di->txout) -
			  skb_queue_len(&di->ampdu_session.skb_list) - 1;
}

/* The legacy retry path stages skb in ampdu_session.skb_list, not txp[].
 * Thus DMA walker/orphan counting cannot see these software-owned packets.
 * A quiescing active peer must cancel them before its pool slot is recycled.
 */
int dma_ampdu_abort_unposted(struct dma_pub *pub, u32 cookie,
                             struct ieee80211_hw *hw)
{
    struct dma_info *di = container_of(pub, struct dma_info, dma);
    struct brcms_ampdu_session *s = &di->ampdu_session;
    struct sk_buff *p;
    struct ieee80211_tx_info *ti;

    u32 stage_cookie = 0;
    if (di->quarantined || !dma_host_ownership_known(di))
        return -EIO;
    skb_queue_walk(&s->skb_list, p) {
        ti = IEEE80211_SKB_CB(p);
        if (!stage_cookie)
            stage_cookie = (u32)(unsigned long)ti->rate_driver_data[1];
        if (!stage_cookie ||
            (u32)(unsigned long)ti->rate_driver_data[1] != stage_cookie ||
            !brcms_exp_owner_matches(s->wlc, brcms_exp_owner(s->wlc, ti, true), p))
            return -EINVAL;
    }
    if (stage_cookie && stage_cookie != cookie) {
        return 0;
    } /* Valid homogeneous foreign staging survives target quiesce. */
    while ((p = skb_dequeue(&s->skb_list))) {
        skb_pull(p, D11_TXH_LEN + D11_PHY_HDR_LEN);
        ieee80211_free_txskb(hw, p);
    }
    brcms_c_ampdu_reset_session(s, s->wlc);
    dma_update_txavail(di);
    return 0;
}

/* Validate the entire staging queue before moving any member. No DMA or
 * consuming callback participates; a valid foreign batch remains staged. */
int dma_ampdu_take_unposted(struct dma_pub *pub, struct brcms_exp_tx4 *owner)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);
	struct brcms_ampdu_session *s = &di->ampdu_session;
	struct brcms_cont_ref refs[BRCMS_CONT_MEMBERS];
	struct sk_buff *skb;
	struct brcms_exp_tx4 *stage_owner = NULL;
	unsigned int count = 0, i;
	u32 seen = 0;
	int error;
	skb_queue_walk(&s->skb_list, skb) {
		struct brcms_exp_tx4 *e = brcms_exp_owner(s->wlc, IEEE80211_SKB_CB(skb), false);
		if (!e || (stage_owner && stage_owner != e) || count >= BRCMS_CONT_MEMBERS ||
		    !brcms_exp_owner_matches(s->wlc, e, skb))
			return -EINVAL;
		stage_owner = e;
		if (e == owner) {
			if (brcms_cont_old_ref(s->wlc, e, skb, &refs[count]) ||
			    (seen & BIT(refs[count].member)))
				return -EINVAL;
			seen |= BIT(refs[count].member);
		}
		count++;
	}
	if (stage_owner && stage_owner != owner)
		return 0;
	for (i = 0; i < count; i++) {
		skb = skb_peek(&s->skb_list);
		error = brcms_cont_take_cpu(s->wlc, &refs[i], skb, 0);
		if (error)
			return error;
		skb_dequeue(&s->skb_list);
	}
	brcms_c_ampdu_reset_session(s, s->wlc);
	dma_update_txavail(di);
	return 0;
}

int dma_stream_prepare(struct dma_pub *pub)
{
 struct dma_info *di = container_of(pub, struct dma_info, dma);
 int error;
 if (!di->ampdu_session.wlc || di->ampdu_session.wlc->wl->stream_fault)
  return -EIO;
 if (!dma_tx_publish_allowed(pub)) {
  error = brcms_txs_publication_check(di->ampdu_session.wlc->hw);
  return error ? error : -EIO;
 }
 if (!skb_queue_empty(&di->ampdu_session.skb_list)) {
  ampdu_finalize(di);
  dma_update_txavail(di);
 }
 if (di->ampdu_session.wlc->wl->stream_fault)
  return -EIO;
 return brcms_txs_publication_check(di->ampdu_session.wlc->hw);
}

/* Only used for the bounded, at-most-16 MPDU diagnostic. This never calls the generic
 * idle-finalize path and never publishes a partial DMA descriptor set.
 * On error all skb pointers remain owned by the caller.
 */
int dma_tx4_submit(struct dma_pub *pub, struct sk_buff *frames[],
			   unsigned int count, struct scb *scb,
			   struct ieee80211_sta *sta, u32 *last_mcs, u32 cookie)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);
	struct brcms_ampdu_session *s = &di->ampdu_session;
	dma_addr_t addr[BRCMS_EXP_TX16_BATCH];
	u16 txout;
	unsigned int i, j;
	int ret;
    if (!dma_tx_publish_allowed(pub)) {
        ret = s->wlc ? brcms_txs_publication_check(s->wlc->hw) : 0;
        return ret ? ret : -EIO;
    }
	if (!count || count > BRCMS_EXP_TX16_BATCH || !scb || !sta ||
	    !last_mcs)
		return -EINVAL;

	if (!skb_queue_empty(&s->skb_list) || pub->txavail < count ||
	    di->ntxd - ntxdactive(di, di->txin, di->txout) - 1 < count)
		return -EAGAIN;

	for (i = 0; i < count; i++) {
		ret = brcms_c_ampdu_add_frame(s, frames[i], scb);
		if (ret == -ENOSPC && i > 0) {
			count = i;
			break;
		}
		if (ret)
			goto undo_session;
	}
	/* The selected prefix must exactly match the software session. */
	if (skb_queue_len(&s->skb_list) != count) {
		ret = -EINVAL;
		goto undo_session;
	}
	brcms_c_ampdu_finalize(s);
	if (di->fid_ring) {
		*last_mcs = ((u8 *)((struct d11txh *)frames[0]->data + 1))[0] & MIMO_PLCP_MCS_MASK;
		for (i = 0; i < count; i++)
			WARN_ON_ONCE(skb_dequeue(&s->skb_list) != frames[i]);
		ret = dma_fid_publish(di, frames, count, sta, cookie);
		if (ret)
			goto undo_session;
		brcms_c_ampdu_reset_session(s, s->wlc);
		return count;
	}
	for (i = 0; i < count; i++) {
		addr[i] = dma_map_single(di->dmadev, frames[i]->data,
					 frames[i]->len, DMA_TO_DEVICE);
		if (dma_mapping_error(di->dmadev, addr[i])) {
			ret = -EIO;
			goto undo_mapping;
		}
	}

	/* Verify the actual variable-length D11 shape before publication. */
	for (i = 0; i < count; i++) {
		struct d11txh *txh = (void *)frames[i]->data;
		u16 mcl = le16_to_cpu(txh->MacTxControlLow);
		u8 type = (mcl & TXC_AMPDU_MASK) >> TXC_AMPDU_SHIFT;

		if (type != (count == 1 || i == count - 1 ? TXC_AMPDU_LAST :
			      i == 0 ? TXC_AMPDU_FIRST : TXC_AMPDU_MIDDLE)) {
			ret = -EINVAL;
			i = count;
			goto undo_mapping;
		}
	}
	/* ampdu_finalize() consumes tx_info->status.rates, which shares a
	 * union with control/driver data. Set the peer only after finalize and
	 * all successful mappings, before publishing any descriptor to DMA.
	 */
	for (i = 0; i < count; i++) {
		IEEE80211_SKB_CB(frames[i])->rate_driver_data[0] = sta;
		IEEE80211_SKB_CB(frames[i])->rate_driver_data[1] = (void *)(unsigned long)cookie;
	}

	/* DMA takes ownership only after every mapping succeeded. Detach the
	 * temporary skb_list links before the status path can reclaim frames.
	 */
	for (i = 0; i < count; i++)
		WARN_ON_ONCE(skb_dequeue(&s->skb_list) != frames[i]);

	txout = di->txout;
	for (i = 0; i < count; i++) {
		u32 flags = D64_CTRL1_SOF | D64_CTRL1_IOC | D64_CTRL1_EOF;
		u16 here = txout;

		if (here == di->ntxd - 1)
			flags |= D64_CTRL1_EOT;
		dma64_dd_upd(di, di->txd64, addr[i], here,
				     &flags, frames[i]->len);
		di->txp[here] = frames[i];
		txout = nexttxd(di, txout);
	}
	di->txout = txout;
	dma_update_txavail(di);
	/* All selected D11 marks were checked before DMA ownership transfer. */
	*last_mcs =
		((u8 *)((struct d11txh *)frames[0]->data + 1))[0] &
		MIMO_PLCP_MCS_MASK;
	bcma_write32(di->core, DMA64TXREGOFFS(di, ptr),
		     di->xmtptrbase + I2B(di->txout, struct dma64desc));
	brcms_c_ampdu_reset_session(s, s->wlc);
	return count;

undo_mapping:
	for (j = 0; j < i; j++)
		dma_unmap_single(di->dmadev, addr[j], frames[j]->len,
				 DMA_TO_DEVICE);
undo_session:
	while (!skb_queue_empty(&s->skb_list))
		skb_dequeue(&s->skb_list);
	brcms_c_ampdu_reset_session(s, s->wlc);
	return ret;
}

/*
 * !! tx entry routine
 * Consumes p on success and failure; a negative return is status only.
 *   the error(toss frames) could be fatal and cause many subsequent hard
 *   to debug problems
 */
int dma_txfast(struct brcms_c_info *wlc, struct dma_pub *pub,
	       struct sk_buff *p)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);
	struct brcms_ampdu_session *session = &di->ampdu_session;
	struct ieee80211_tx_info *tx_info;
	bool is_ampdu;
	int ret;

	if (brcms_txs_native_service(wlc->hw) ||
	    (brcms_txs_continuous_profile(wlc->hw) &&
	     !(IEEE80211_SKB_CB(p)->flags & IEEE80211_TX_CTL_AMPDU)))
		return dma_txenq(di, p);

	if (di->fid_ring && (di->fid_fault || !dma_tx_publish_allowed(pub))) {
		if (!di->fid_fault)
			brcms_txs_publication_check(wlc->hw);
		__skb_queue_tail(&di->fid_cpu_hold, p);
		return 0;
	}
    if (!dma_tx_publish_allowed(pub)) {
        if (wlc->wl->experimental_tx4_enabled)
            brcms_exp_quarantine(wlc, p, "CPU retry after DMA fence closure");
        else
            brcmu_pkt_buf_free_skb(p);
        return -EIO; /* Consumes this CPU skb, never any DMA-owned packet. */
    }
	/* no use to transmit a zero length packet */
	if (p->len == 0) {
		brcmu_pkt_buf_free_skb(p);
		return -EINVAL;
	}

	/* return nonzero if out of tx descriptors */
	if (di->dma.txavail == 0 || nexttxd(di, di->txout) == di->txin)
		goto outoftxd;

	tx_info = IEEE80211_SKB_CB(p);
	is_ampdu = tx_info->flags & IEEE80211_TX_CTL_AMPDU;
	if (is_ampdu)
		prep_ampdu_frame(di, p);
	else {
		ret = dma_txenq(di, p);
		if (ret)
			return ret;
	}

	/* A faulted staging operation consumed p into CPU quarantine. */
	if (wlc->wl->experimental_tx4_enabled && wlc->wl->stream_fault) {
		dma_update_txavail(di);
		return 0;
	}
	/* tx flow control */
	dma_update_txavail(di);

	/* kick the chip */
	if (di->fid_ring && di->fid_fault)
		return 0;
	if (is_ampdu) {
		/*
		 * Start sending data if we've got a full AMPDU, there's
		 * no more space in the DMA ring, or the ring isn't
		 * currently transmitting.
		 */
		if (skb_queue_len(&session->skb_list) == session->max_ampdu_frames ||
		    di->dma.txavail == 0 || dma64_txidle(di))
			ampdu_finalize(di);
	} else if (!di->fid_ring) {
		bcma_write32(di->core, DMA64TXREGOFFS(di, ptr),
			     di->xmtptrbase + I2B(di->txout, struct dma64desc));
	}

	return 0;

 outoftxd:
	brcms_dbg_dma(di->core, "%s: out of txds !!!\n", di->name);
	brcmu_pkt_buf_free_skb(p);
	di->dma.txavail = 0;
	di->dma.txnobuf++;
	return -ENOSPC;
}

/* Caller holds wl->lock. Software-staged retries reserve txavail too. */
/* wl->lock; software staging remains ownership even with zero DMA pending. */
bool dma_ampdu_staged(struct dma_pub *pub)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);
	return !skb_queue_empty(&di->ampdu_session.skb_list);
}

bool dma_tx_retry_ready(struct dma_pub *pub)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);
	return dma_operational(di, true) && di->dma.txavail > 0 &&
           nexttxd(di, di->txout) != di->txin;
}

void dma_txflush(struct dma_pub *pub)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);
	struct brcms_ampdu_session *session = &di->ampdu_session;

	if (!skb_queue_empty(&session->skb_list))
		ampdu_finalize(di);
}

int dma_txpending(struct dma_pub *pub)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);
	return ntxdactive(di, di->txin, di->txout);
}

/*
 * If we have an active AMPDU session and are not transmitting,
 * this function will force tx to start.
 */
void dma_kick_tx(struct dma_pub *pub)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);
	struct brcms_ampdu_session *session = &di->ampdu_session;

	if (di->fid_fault || (session->wlc->wl->experimental_tx4_enabled && session->wlc->wl->stream_fault))
        return;
	if (!skb_queue_empty(&session->skb_list) && dma64_txidle(di))
		ampdu_finalize(di);
}

/*
 * Reclaim next completed txd (txds if using chained buffers) in the range
 * specified and return associated packet.
 * If range is DMA_RANGE_TRANSMITTED, reclaim descriptors that have be
 * transmitted as noted by the hardware "CurrDescr" pointer.
 * If range is DMA_RANGE_TRANSFERED, reclaim descriptors that have be
 * transferred by the DMA as noted by the hardware "ActiveDescr" pointer.
 * If range is DMA_RANGE_ALL, reclaim all txd(s) posted to the ring and
 * return associated packet regardless of the value of hardware pointers.
 */
struct sk_buff *dma_getnexttxp(struct dma_pub *pub, enum txd_range range)
{
	struct dma_info *di = container_of(pub, struct dma_info, dma);
	u16 start, end, i;
	u16 active_desc;
	struct sk_buff *txp;

	if (di->quarantined || !dma_host_ownership_known(di))
		return NULL;

	brcms_dbg_dma(di->core, "%s: %s\n",
		      di->name,
		      range == DMA_RANGE_ALL ? "all" :
		      range == DMA_RANGE_TRANSMITTED ? "transmitted" :
		      "transferred");

	if (di->ntxd == 0)
		return NULL;
	if (range != DMA_RANGE_ALL && brcms_txs_native_profile(di->ampdu_session.wlc->hw))
		return NULL;
    if (range == DMA_RANGE_ALL ? !dma_direction_safe(&di->tx_fence) : !dma_operational(di, true)) {
        return NULL;
    }
	if (di->fid_ring && range != DMA_RANGE_ALL) {
		dma_fid_fail(di, "legacy reclaim bypassed BE physical status preflight");
		return NULL;
	}

	txp = NULL;

	start = di->txin;
	if (range == DMA_RANGE_ALL)
		end = di->txout;
	else {
        u32 raw = bcma_read32(di->core, DMA64TXREGOFFS(di, status0));
        if (raw == U32_MAX || ((raw & D64_XS0_XS_MASK) < D64_XS0_XS_ACTIVE ||
            (raw & D64_XS0_XS_MASK) > D64_XS0_XS_SUSP)) {
            dma_fail(di, &di->tx_fence, -EIO);
            return NULL;
        }
        end = B2I(((raw & D64_XS0_CD_MASK) - di->xmtptrbase) &
                  D64_XS0_CD_MASK, struct dma64desc);
        if (end >= di->ntxd || ntxdactive(di, start, end) > ntxdactive(di, start, di->txout)) {
            dma_fail(di, &di->tx_fence, -EIO);
            return NULL;
        }

		if (range == DMA_RANGE_TRANSFERED) {
			active_desc =
				(u16)(bcma_read32(di->core,
						  DMA64TXREGOFFS(di, status1)) &
				      D64_XS1_AD_MASK);
			active_desc =
			    (active_desc - di->xmtptrbase) & D64_XS0_CD_MASK;
			active_desc = B2I(active_desc, struct dma64desc);
			if (end != active_desc)
				end = prevtxd(di, active_desc);
		}
	}

    if (end >= di->ntxd || ntxdactive(di, start, end) > ntxdactive(di, start, di->txout)) {
        dma_fail(di, &di->tx_fence, -EIO);
        goto bogus;
    }

	for (i = start; i != end && !txp; i = nexttxd(di, i)) {
		dma_addr_t pa;
		uint size;
		struct brcms_core_report_token report = {0};
		struct brcms_dma_fid_entry stopped = {0};
		struct brcms_hardware *hw = di->ampdu_session.wlc->hw;
		if (di->fid_ring && range == DMA_RANGE_ALL &&
		    brcms_txs_continuous_profile(hw)) {
			struct brcms_tx_grant *g = &hw->txs.runtime->grant;
			struct brcms_dma_fid_entry *e = &di->fid_ring[i];
			if (!di->txp[i] || di->fid_ring[i].skb != di->txp[i] ||
			    !dma_report_reserved(hw, &e->report, di->txp[i]) ||
			    !hw->txs.runtime->stop_finished || !hw->txs.runtime->dma_safe ||
			    hw->txs.in_batch || g->state != BRCMS_GRANT_POSTED ||
			    !g->members || g->members > BRCMS_FID_MAX_MEMBERS ||
			    hweight32(g->stopped_members) + g->dma_members != g->members ||
			    !g->dma_members || g->report_members || g->fifo != di->tx_fifo ||
			    e->grant_serial != g->serial || e->count != g->members || e->ordinal >= g->members ||
			    (g->stopped_members & BIT(e->ordinal)) ||
			    !e->token || e->token > BRCMS_FID_MAX_TOKEN || di->fid_state[e->token] != 1 ||
			    di->fid_ids[e->token] != e->host_id ||
			    e->exposure != di->tx_fence.exposure ||
			    e->address != le32_to_cpu(di->txd64[i].addrlow) - di->dataoffsetlow ||
			    e->length != (le32_to_cpu(di->txd64[i].ctrl2) & D64_CTRL2_BC_MASK) ||
			    !brcms_cont_stopped_member(hw->wlc, &e->cont, e->skb, e->shape != TXC_AMPDU_NONE, false)) {
				dma_grant_fault(di->ampdu_session.wlc->hw, "stopped descriptor lost report credit");
				return NULL;
			}
			report = di->fid_ring[i].report;
			stopped = *e;
		}

		pa = le32_to_cpu(di->txd64[i].addrlow) - di->dataoffsetlow;

		size =
		    (le32_to_cpu(di->txd64[i].ctrl2) &
		     D64_CTRL2_BC_MASK);

		di->txd64[i].addrlow = cpu_to_le32(0xdeadbeef);
		di->txd64[i].addrhigh = cpu_to_le32(0xdeadbeef);

		txp = di->txp[i];
		di->txp[i] = NULL;
		if (di->fid_ring && range == DMA_RANGE_ALL) {
			u16 token = di->fid_ring[i].token;
			if (token && token <= BRCMS_FID_MAX_TOKEN)
				di->fid_state[token] = 4; /* aborted, not reusable */
			if (report.serial)
				di->fid_ids[token] = 0;
			memset(&di->fid_ring[i], 0, sizeof(di->fid_ring[i]));
		}

		dma_unmap_single(di->dmadev, pa, size, DMA_TO_DEVICE);
		if (report.serial) {
			struct brcms_tx_grant *g = &hw->txs.runtime->grant;
			if (brcms_core_report_release(di->ampdu_session.wlc, &report) ||
			    !brcms_cont_stopped_member(hw->wlc, &stopped.cont, txp,
						stopped.shape != TXC_AMPDU_NONE, true)) {
				/* The frame is CPU-owned now. Record it before returning a
				 * fault; never lose it between a cleared ring and old txin. */
				di->txin = nexttxd(di, i);
				__skb_queue_tail(&di->fid_cpu_hold, txp);
				dma_grant_fault(hw, "stopped CPU receipt retained after unmap");
				return NULL;
			}
			g->stopped_members |= BIT(stopped.ordinal);
			g->dma_members--;
			/* Evidence after the real stop-permit checks, unmap and exact
			 * owner/credit terminal receipts. Never a release permission. */
			{
				struct brcms_mechanism_diag *d = &hw->txs.runtime->mechanism;
				brcms_mechanism_inc(&d->stop_reclaimed);
				if (!d->stop_serial) {
					d->stop_serial = g->serial;
					d->stop_exposure = di->tx_fence.exposure;
					d->stop_fifo = g->fifo;
					d->stop_members = g->members;
				}
				if (d->stop_serial == g->serial &&
				    d->stop_exposure == di->tx_fence.exposure &&
				    d->stop_fifo == g->fifo && d->stop_members == g->members)
					d->stop_bitmap |= BIT(stopped.ordinal);
				else
					d->stop_mismatch = 1;
			}
			if (!g->dma_members) {
				u32 all = g->members == 32 ? U32_MAX : BIT(g->members) - 1;
				if (g->stopped_members == all)
					g->state = BRCMS_GRANT_DRAINED;
				else
					dma_grant_fault(hw, "stopped grant ordinal mismatch");
			}
		}
	}

	di->txin = i;

	/* tx flow control */
	dma_update_txavail(di);

	return txp;

 bogus:
	brcms_dbg_dma(di->core, "bogus curr: start %d end %d txout %d\n",
		      start, end, di->txout);
	return NULL;
}

/*
 * Mac80211 initiated actions sometimes require packets in the DMA queue to be
 * modified. The modified portion of the packet is not under control of the DMA
 * engine. This function calls a caller-supplied function for each packet in
 * the caller specified dma chain.
 */
void dma_walk_packets(struct dma_pub *dmah, void (*callback_fnc)
		      (void *pkt, void *arg_a), void *arg_a)
{
	struct dma_info *di = container_of(dmah, struct dma_info, dma);
	uint i =   di->txin;
	uint end = di->txout;
	struct sk_buff *skb;
	struct ieee80211_tx_info *tx_info;

	while (i != end) {
		skb = di->txp[i];
		if (skb != NULL) {
			tx_info = (struct ieee80211_tx_info *)skb->cb;
			(callback_fnc)(tx_info, arg_a);
		}
		i = nexttxd(di, i);
	}
}
