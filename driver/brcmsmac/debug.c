/*
 * Copyright (c) 2012 Broadcom Corporation
 * Copyright (c) 2012 Canonical Ltd.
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
#include <linux/debugfs.h>
#include <linux/if_ether.h>
#include <linux/if.h>
#include <linux/net.h>
#include <linux/netdevice.h>
#include <linux/ieee80211.h>
#include <linux/module.h>
#include <linux/ktime.h>
#include <linux/etherdevice.h>
#include <linux/uaccess.h>
#include <net/mac80211.h>

#include <defs.h>
#include <brcmu_wifi.h>
#include <brcmu_utils.h>
#include "types.h"
#include "main.h"
#include "debug.h"
#include "dma.h"
#include "brcms_trace_events.h"
#include "phy/phy_int.h"

static struct dentry *root_folder;

void brcms_debugfs_init(void)
{
	root_folder = debugfs_create_dir(KBUILD_MODNAME, NULL);
}

void brcms_debugfs_exit(void)
{
	debugfs_remove_recursive(root_folder);
	root_folder = NULL;
}

void brcms_debugfs_attach(struct brcms_pub *drvr)
{
	drvr->dbgfs_dir = debugfs_create_dir(
		 dev_name(&drvr->wlc->hw->d11core->dev), root_folder);
}

void brcms_debugfs_detach(struct brcms_pub *drvr)
{
	debugfs_remove_recursive(drvr->dbgfs_dir);
}

struct dentry *brcms_debugfs_get_devdir(struct brcms_pub *drvr)
{
	return drvr->dbgfs_dir;
}

static
int brcms_debugfs_hardware_read(struct seq_file *s, void *data)
{
	struct brcms_pub *drvr = s->private;
	struct brcms_hardware *hw = drvr->wlc->hw;
	struct bcma_device *core = hw->d11core;
	struct bcma_bus *bus = core->bus;
	char boardrev[BRCMU_BOARDREV_LEN];

	seq_printf(s, "chipnum 0x%x\n"
		   "chiprev 0x%x\n"
		   "chippackage 0x%x\n"
		   "corerev 0x%x\n"
		   "boardid 0x%x\n"
		   "boardvendor 0x%x\n"
		   "boardrev %s\n"
		   "boardflags 0x%x\n"
		   "boardflags2 0x%x\n"
		   "ucoderev 0x%x\n"
		   "radiorev 0x%x\n"
		   "phytype 0x%x\n"
		   "phyrev 0x%x\n"
		   "anarev 0x%x\n"
		   "nvramrev %d\n",
		   bus->chipinfo.id, bus->chipinfo.rev, bus->chipinfo.pkg,
		   core->id.rev, bus->boardinfo.type, bus->boardinfo.vendor,
		   brcmu_boardrev_str(hw->boardrev, boardrev),
		   drvr->wlc->hw->boardflags, drvr->wlc->hw->boardflags2,
		   drvr->wlc->ucode_rev, hw->band->radiorev,
		   hw->band->phytype, hw->band->phyrev, hw->band->pi->ana_rev,
		   hw->sromrev);
	return 0;
}

static int brcms_debugfs_macstat_read(struct seq_file *s, void *data)
{
	struct brcms_pub *drvr = s->private;
	struct brcms_info *wl = drvr->ieee_hw->priv;
	struct macstat stats;
	int i;

	spin_lock_bh(&wl->lock);
	stats = *(drvr->wlc->core->macstat_snapshot);
	spin_unlock_bh(&wl->lock);

	seq_printf(s, "txallfrm: %d\n", stats.txallfrm);
	seq_printf(s, "txrtsfrm: %d\n", stats.txrtsfrm);
	seq_printf(s, "txctsfrm: %d\n", stats.txctsfrm);
	seq_printf(s, "txackfrm: %d\n", stats.txackfrm);
	seq_printf(s, "txdnlfrm: %d\n", stats.txdnlfrm);
	seq_printf(s, "txbcnfrm: %d\n", stats.txbcnfrm);
	seq_printf(s, "txfunfl[8]:");
	for (i = 0; i < ARRAY_SIZE(stats.txfunfl); i++)
		seq_printf(s, " %d", stats.txfunfl[i]);
	seq_printf(s, "\ntxtplunfl: %d\n", stats.txtplunfl);
	seq_printf(s, "txphyerr: %d\n", stats.txphyerr);
	seq_printf(s, "pktengrxducast: %d\n", stats.pktengrxducast);
	seq_printf(s, "pktengrxdmcast: %d\n", stats.pktengrxdmcast);
	seq_printf(s, "rxfrmtoolong: %d\n", stats.rxfrmtoolong);
	seq_printf(s, "rxfrmtooshrt: %d\n", stats.rxfrmtooshrt);
	seq_printf(s, "rxinvmachdr: %d\n", stats.rxinvmachdr);
	seq_printf(s, "rxbadfcs: %d\n", stats.rxbadfcs);
	seq_printf(s, "rxbadplcp: %d\n", stats.rxbadplcp);
	seq_printf(s, "rxcrsglitch: %d\n", stats.rxcrsglitch);
	seq_printf(s, "rxstrt: %d\n", stats.rxstrt);
	seq_printf(s, "rxdfrmucastmbss: %d\n", stats.rxdfrmucastmbss);
	seq_printf(s, "rxmfrmucastmbss: %d\n", stats.rxmfrmucastmbss);
	seq_printf(s, "rxcfrmucast: %d\n", stats.rxcfrmucast);
	seq_printf(s, "rxrtsucast: %d\n", stats.rxrtsucast);
	seq_printf(s, "rxctsucast: %d\n", stats.rxctsucast);
	seq_printf(s, "rxackucast: %d\n", stats.rxackucast);
	seq_printf(s, "rxdfrmocast: %d\n", stats.rxdfrmocast);
	seq_printf(s, "rxmfrmocast: %d\n", stats.rxmfrmocast);
	seq_printf(s, "rxcfrmocast: %d\n", stats.rxcfrmocast);
	seq_printf(s, "rxrtsocast: %d\n", stats.rxrtsocast);
	seq_printf(s, "rxctsocast: %d\n", stats.rxctsocast);
	seq_printf(s, "rxdfrmmcast: %d\n", stats.rxdfrmmcast);
	seq_printf(s, "rxmfrmmcast: %d\n", stats.rxmfrmmcast);
	seq_printf(s, "rxcfrmmcast: %d\n", stats.rxcfrmmcast);
	seq_printf(s, "rxbeaconmbss: %d\n", stats.rxbeaconmbss);
	seq_printf(s, "rxdfrmucastobss: %d\n", stats.rxdfrmucastobss);
	seq_printf(s, "rxbeaconobss: %d\n", stats.rxbeaconobss);
	seq_printf(s, "rxrsptmout: %d\n", stats.rxrsptmout);
	seq_printf(s, "bcntxcancl: %d\n", stats.bcntxcancl);
	seq_printf(s, "rxf0ovfl: %d\n", stats.rxf0ovfl);
	seq_printf(s, "rxf1ovfl: %d\n", stats.rxf1ovfl);
	seq_printf(s, "rxf2ovfl: %d\n", stats.rxf2ovfl);
	seq_printf(s, "txsfovfl: %d\n", stats.txsfovfl);
	seq_printf(s, "pmqovfl: %d\n", stats.pmqovfl);
	seq_printf(s, "rxcgprqfrm: %d\n", stats.rxcgprqfrm);
	seq_printf(s, "rxcgprsqovfl: %d\n", stats.rxcgprsqovfl);
	seq_printf(s, "txcgprsfail: %d\n", stats.txcgprsfail);
	seq_printf(s, "txcgprssuc: %d\n", stats.txcgprssuc);
	seq_printf(s, "prs_timeout: %d\n", stats.prs_timeout);
	seq_printf(s, "rxnack: %d\n", stats.rxnack);
	seq_printf(s, "frmscons: %d\n", stats.frmscons);
	seq_printf(s, "txnack: %d\n", stats.txnack);
	seq_printf(s, "txglitch_nack: %d\n", stats.txglitch_nack);
	seq_printf(s, "txburst: %d\n", stats.txburst);
	seq_printf(s, "bphy_rxcrsglitch: %d\n", stats.bphy_rxcrsglitch);
	seq_printf(s, "phywatchdog: %d\n", stats.phywatchdog);
	seq_printf(s, "bphy_badplcp: %d\n", stats.bphy_badplcp);
	return 0;
}

struct brcms_debugfs_entry {
	int (*read)(struct seq_file *seq, void *data);
	struct brcms_pub *drvr;
};

static int brcms_debugfs_entry_open(struct inode *inode, struct file *f)
{
	struct brcms_debugfs_entry *entry = inode->i_private;

	return single_open(f, entry->read, entry->drvr);
}

static const struct file_operations brcms_debugfs_def_ops = {
	.owner = THIS_MODULE,
	.open = brcms_debugfs_entry_open,
	.release = single_release,
	.read = seq_read,
	.llseek = seq_lseek
};

static void
brcms_debugfs_add_entry(struct brcms_pub *drvr, const char *fn,
			int (*read_fn)(struct seq_file *seq, void *data))
{
	struct device *dev = &drvr->wlc->hw->d11core->dev;
	struct dentry *dentry =  drvr->dbgfs_dir;
	struct brcms_debugfs_entry *entry;

	entry = devm_kzalloc(dev, sizeof(*entry), GFP_KERNEL);
	if (!entry)
		return;

	entry->read = read_fn;
	entry->drvr = drvr;

	debugfs_create_file(fn, 0444, dentry, entry, &brcms_debugfs_def_ops);
}

static void brcms_debugfs_raw_pubs(struct seq_file *s,
                                   const struct brcms_raw_pub *pubs,
                                   unsigned int count, bool native_schema)
{
 unsigned int i;
 for (i = 0; i < count; i++) {
  const struct brcms_raw_pub *p = &pubs[i];
  seq_printf(s, "%s[%llu,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u", i ? "," : "",
   (unsigned long long)p->ns,p->event,p->group,p->fifo,p->descriptor,p->fid,p->sequence,
   p->slot,p->generation,p->cookie,p->ordinal,p->count,p->shape,p->data);
  if (native_schema)
   seq_printf(s, ",%u", p->frame_control);
  seq_puts(s, "]");
 }
}

static void brcms_debugfs_raw_words(struct seq_file *s,
                                    const struct brcms_raw_read *reads,
                                    unsigned int count)
{
 unsigned int i;
 for (i = 0; i < count; i++) {
  const struct brcms_raw_read *p = &reads[i];
  seq_printf(s, "%s[%llu,%u,%u,%u]", i ? "," : "", (unsigned long long)p->ns,p->event,p->reg,p->value);
 }
}

static int brcms_debugfs_raw_read(struct seq_file *s, void *data)
{
 struct brcms_pub *pub = s->private;
 struct brcms_info *wl = pub->wlc->wl;
 struct brcms_tx_runtime *copy;
 struct brcms_txs_observer *observed;
 bool native_schema = brcms_txs_warmup_profile(wl->wlc->hw);
 bool service_schema = brcms_txs_service_profile(wl->wlc->hw);
 int error = 0;
 (void)data;
 copy = kmalloc(sizeof(*copy), GFP_KERNEL);
 if (!copy)
  return -ENOMEM;
 observed = kmalloc(sizeof(*observed), GFP_KERNEL);
 if (!observed) {
  kfree(copy);
  return -ENOMEM;
 }
 spin_lock_bh(&wl->lock);
 if (!pub->wlc->hw->txs.runtime || !pub->wlc->hw->txs.runtime->observer)
  error = -ENODATA;
 else if ((pub->wlc->hw->txs.runtime->lab.state != BRCMS_RAW_STOPPED &&
          pub->wlc->hw->txs.runtime->lab.state != BRCMS_RAW_RETAINED))
  error = -EAGAIN;
 else {
  memcpy(copy, pub->wlc->hw->txs.runtime, sizeof(*copy));
  memcpy(observed, copy->observer, sizeof(*observed));
  copy->observer = observed;
 }
 spin_unlock_bh(&wl->lock);
 if (error)
  goto out;
 if (copy->lab.pub_count > BRCMS_RAW_PUB_MAX || copy->lab.read_count > BRCMS_RAW_READ_MAX ||
     copy->lab.native_pub_count > BRCMS_NATIVE_PUB_MAX ||
     copy->lab.native_read_count > BRCMS_NATIVE_READ_MAX) {
  error = -EOVERFLOW;
  goto out;
 }
 seq_printf(s, "{\"schema\":%u,\"state\":%u,\"reason\":%u,\"arm_ns\":%llu,\"deadline_ns\":%llu,\"close_ns\":%llu,\"stopped_ns\":%llu,\"dma_safe\":%s,\"initial_more\":%s,\"observation_error\":%d,\"irq_error\":%d,\"stop_error\":%d,\"setup_used\":%u,\"data_used\":%u,\"publication_fields\":[\"ns\",\"event\",\"group\",\"fifo\",\"descriptor\",\"native_fid\",\"sequence\",\"slot\",\"generation\",\"cookie\",\"ordinal\",\"count\",\"shape\",\"data\"%s],\"publications\":[",
  service_schema ? 4 : native_schema ? 2 : 1, copy->lab.state, copy->lab.reason, (unsigned long long)copy->lab.arm_ns, (unsigned long long)copy->lab.deadline_ns,
  (unsigned long long)copy->lab.close_ns, (unsigned long long)copy->lab.stopped_ns,
  copy->dma_safe ? "true" : "false", copy->lab.initial_more ? "true" : "false", copy->observation_error, copy->irq_error, copy->stop_error,
  copy->lab.setup_used, copy->lab.data_used, native_schema ? ",\"frame_control\"" : "");
 brcms_debugfs_raw_pubs(s, copy->observer->published, copy->lab.pub_count, native_schema);
 seq_puts(s, "],\"read_fields\":[\"ns\",\"event\",\"register\",\"value\"],\"reads\":[");
 brcms_debugfs_raw_words(s, copy->observer->reads, copy->lab.read_count);
 seq_puts(s, "]");
 if (native_schema) {
  seq_printf(s, ",\"warm_start_ns\":%llu,\"warm_deadline_ns\":%llu,\"target_select_ns\":%llu,\"target_ba_start_ns\":%llu,\"target_ba_operational_ns\":%llu,\"quiesce_ns\":%llu,\"target_selected\":%u,\"target_slot\":%u,\"target_generation\":%u,\"target_tid\":%u,\"native_completed\":%llu,\"native_inflight\":%u,\"native_queued\":%u,\"native_publications\":[",
   (unsigned long long)copy->lab.warm_start_ns,(unsigned long long)copy->lab.warm_deadline_ns,
   (unsigned long long)copy->lab.target_select_ns,(unsigned long long)copy->lab.target_ba_start_ns,
   (unsigned long long)copy->lab.target_ba_operational_ns,(unsigned long long)copy->lab.quiesce_ns,
   copy->lab.target_selected,copy->lab.target_slot,copy->lab.target_generation,copy->lab.target_tid,
   (unsigned long long)copy->native_completed,copy->native_inflight,copy->native_queued);
  brcms_debugfs_raw_pubs(s, copy->observer->native_published, copy->lab.native_pub_count, true);
  seq_puts(s, "],\"native_reads\":[");
  brcms_debugfs_raw_words(s, copy->observer->native_reads, copy->lab.native_read_count);
  seq_puts(s, "]");
 }
 if (service_schema) {
  seq_printf(s, ",\"native_published_total\":%llu,\"native_read_total\":%llu,\"native_log_truncated\":%u",
   (unsigned long long)copy->native_published_total,
   (unsigned long long)copy->lab.native_read_total,copy->lab.native_log_truncated);
  seq_printf(s, ",\"service_window_ns\":%llu,\"service_published\":%llu,\"service_completed\":%llu,\"service_first_status\":%llu,\"service_pairs\":%llu,\"service_empty_reads\":%llu",
   (unsigned long long)BRCMS_SERVICE_WINDOW_NS,
   (unsigned long long)copy->service_published,(unsigned long long)copy->service_completed,
   (unsigned long long)copy->service_first_status,(unsigned long long)copy->service_pairs,
   (unsigned long long)copy->service_empty_reads);
 }
 seq_puts(s, "}\n");
 out:
 kfree(observed);
 kfree(copy);
 return error;
}

/* Dedicated versioned export; the established raw terminal ABI is unchanged. */
static void brcms_debugfs_ps_time(struct seq_file *s, const char *key,
				u64 value, u64 origin)
{
	seq_printf(s, ",\"%s\":", key);
	if (value)
		seq_printf(s, "%lld", (long long)(value - origin));
	else
		seq_puts(s, "null");
}

static void brcms_debugfs_ps_record(struct seq_file *s,
				   const struct brcms_ps_diag_record *r, u64 origin)
{
	seq_printf(s, "{\"held\":%llu,\"batch\":%llu,\"count\":%u,\"flags\":%u,\"gate_mask\":%u,\"end\":%u",
		(unsigned long long)r->held, (unsigned long long)r->batch,
		r->count, r->flags, r->gate_mask, r->end);
	seq_printf(s, ",\"deadline_offset_ticks\":%lld,\"decision_delta_ticks\":%lld",
		(long long)r->deadline_offset_ticks, (long long)r->decision_delta_ticks);
	seq_printf(s, ",\"sleep_edges\":%llu,\"wake_edges\":%llu,\"awake_visits\":%llu,\"not_ready\":%llu,\"requests\":%llu,\"scheduled\":%llu,\"handoffs\":%llu",
		(unsigned long long)r->sleep_edges, (unsigned long long)r->wake_edges,
		(unsigned long long)r->awake_visits, (unsigned long long)r->not_ready,
		(unsigned long long)r->requests, (unsigned long long)r->scheduled,
		(unsigned long long)r->handoffs);
#define PS_TIME(member) brcms_debugfs_ps_time(s, #member, r->member, origin)
	PS_TIME(begin_ns); PS_TIME(end_ns);
	PS_TIME(wake_entry_ns); PS_TIME(wake_effect_ns); PS_TIME(request_ns);
	PS_TIME(worker_entry_ns); PS_TIME(worker_lock_ns); PS_TIME(visit_ns);
	PS_TIME(first_awake_entry_ns); PS_TIME(first_awake_lock_ns);
	PS_TIME(first_awake_ns); PS_TIME(last_awake_ns);
	PS_TIME(first_not_ready_ns); PS_TIME(last_not_ready_ns);
	PS_TIME(oldest_member_ns); PS_TIME(newest_member_ns);
#undef PS_TIME
	seq_puts(s, "}");
}

static int brcms_debugfs_ps_read(struct seq_file *s, void *data)
{
	struct brcms_pub *pub = s->private;
	struct brcms_info *wl = pub->wlc->wl;
	struct brcms_tx_runtime *r;
	struct brcms_ps_diag *copy;
	unsigned int i;
	int error = 0;
	(void)data;
	BUILD_BUG_ON(sizeof(struct brcms_tx_runtime) > 65536);
	BUILD_BUG_ON(sizeof(struct brcms_txs_observer) > 65536);
	BUILD_BUG_ON(sizeof(struct brcms_ps_diag) > 65536);
	copy = kmalloc(sizeof(*copy), GFP_KERNEL);
	if (!copy)
		return -ENOMEM;
	spin_lock_bh(&wl->lock);
	r = pub->wlc->hw->txs.runtime;
	if (!brcms_txs_service_profile(pub->wlc->hw) || !r || !r->observer ||
	    !r->observer->ps_diag || !r->observer->ps_diag->enabled)
		error = -ENODATA;
	else if (r->lab.state != BRCMS_RAW_STOPPED && r->lab.state != BRCMS_RAW_RETAINED)
		error = -EAGAIN;
	else
		memcpy(copy, r->observer->ps_diag, sizeof(*copy));
	spin_unlock_bh(&wl->lock);
	if (error)
		goto out;
	if (copy->used > BRCMS_PS_DIAG_RECORDS) {
		error = -EOVERFLOW;
		goto out;
	}
	seq_printf(s, "{\"schema\":1,\"arm_ns\":%llu,\"hz\":%u,\"closed\":%s,\"close_reason\":%u,\"errors\":%llu,\"counter_overflow\":%s,\"capacity\":%u,\"overflow_records\":%llu",
		(unsigned long long)copy->start_ns, HZ, copy->closed ? "true" : "false",
		copy->close_reason, (unsigned long long)copy->errors,
		copy->counter_overflow ? "true" : "false", BRCMS_PS_DIAG_RECORDS,
		(unsigned long long)copy->overflow_records);
	seq_printf(s, ",\"held_episodes\":%llu,\"deferred\":%llu,\"late_deferred\":%llu,\"handoffs\":%llu,\"timeout_episodes\":%llu,\"timeout_mpdu\":%llu,\"drained\":%llu,\"cancelled\":%llu,\"records\":[",
		(unsigned long long)copy->next_held, (unsigned long long)copy->deferred,
		(unsigned long long)copy->late_deferred, (unsigned long long)copy->handoffs,
		(unsigned long long)copy->timeout_episodes, (unsigned long long)copy->timeout_mpdu,
		(unsigned long long)copy->drained, (unsigned long long)copy->cancelled);
	for (i = 0; i < copy->used; i++) {
		if (i)
			seq_puts(s, ",");
		brcms_debugfs_ps_record(s, &copy->records[i], copy->start_ns);
	}
	seq_puts(s, "],\"close_record\":");
	if (copy->close_record.held)
		brcms_debugfs_ps_record(s, &copy->close_record, copy->start_ns);
	else
		seq_puts(s, "null");
	seq_puts(s, "}\n");
out:
	kfree(copy);
	return error;
}

static int brcms_debugfs_native_read(struct seq_file *s, void *data)
{
 struct brcms_pub *pub = s->private;
 struct brcms_info *wl = pub->wlc->wl;
 struct brcms_tx_runtime *r;
 char text[1024];
 int length;
 bool service_schema = brcms_txs_service_profile(wl->wlc->hw);
 (void)data;
 spin_lock_bh(&wl->lock);
 r = pub->wlc->hw->txs.runtime;
 if (!r || !brcms_txs_warmup_profile(wl->wlc->hw)) {
  spin_unlock_bh(&wl->lock);
  return -EOPNOTSUPP;
 }
 length = scnprintf(text, sizeof(text),
  "{\"schema\":%u,\"state\":%u,\"target_selected\":%u,\"slot\":%u,\"generation\":%u,\"tid\":%u,\"ba_started\":%u,\"ba_operational\":%u,\"target_ready\":%u,\"native_inflight\":%u,\"native_queued\":%u,\"native_published\":%llu,\"native_completed\":%llu,\"warm_deadline_ns\":%llu,\"arm_ns\":%llu",
  service_schema ? 3 : 1,r->lab.state,r->lab.target_selected,r->lab.target_slot,r->lab.target_generation,r->lab.target_tid,
  r->lab.target_ba_started,r->lab.target_ba_operational,brcms_txs_native_target_ready(pub->wlc),
  r->native_inflight,r->native_queued,
  (unsigned long long)(service_schema ? r->native_published_total : r->lab.native_pub_count),
  (unsigned long long)r->native_completed,
  (unsigned long long)r->lab.warm_deadline_ns,(unsigned long long)r->lab.arm_ns);
 if (service_schema)
  length += scnprintf(text + length, sizeof(text) - length,
   ",\"target_operational\":%u,\"observed_ns\":%llu,\"deadline_ns\":%llu,\"service_window_ns\":%llu,\"service_published\":%llu,\"service_completed\":%llu",
   brcms_txs_native_target_operational(pub->wlc),
   (unsigned long long)ktime_get_ns(),(unsigned long long)r->lab.deadline_ns,
   (unsigned long long)BRCMS_SERVICE_WINDOW_NS,
   (unsigned long long)r->service_published,(unsigned long long)r->service_completed);
 scnprintf(text + length, sizeof(text) - length, "}\n");
 spin_unlock_bh(&wl->lock);
 seq_puts(s, text);
 return 0;
}

static int brcms_debugfs_native_open(struct inode *inode, struct file *file)
{
 return single_open(file, brcms_debugfs_native_read, inode->i_private);
}

static ssize_t brcms_debugfs_native_write(struct file *file,
                                         const char __user *buf,
                                         size_t count, loff_t *ppos)
{
 struct seq_file *s = file->private_data;
 struct brcms_pub *pub = s->private;
 struct brcms_info *wl = pub->wlc->wl;
 char text[64], mac[18], extra;
 u8 addr[ETH_ALEN] = {};
 unsigned int command, tid = 0;
 int error;
 if (!count || count >= sizeof(text))
  return -EINVAL;
 if (copy_from_user(text, buf, count))
  return -EFAULT;
 if (memchr(text, 0, count))
  return -EINVAL;
 text[count] = 0;
 if (sysfs_streq(text, "quiesce"))
  command = 1;
 else if (sysfs_streq(text, "arm"))
  command = 2;
 else if (sysfs_streq(text, "ba"))
  command = 3;
 else if (sysfs_streq(text, "stop"))
  command = 4;
 else if (sysfs_streq(text, "ba-stop"))
  command = 5;
 else if (sscanf(text, "target %17s %u %c", mac, &tid, &extra) == 2 &&
          tid < 16 && mac_pton(mac, addr))
  command = 0;
 else
  return -EINVAL;
 /* Same lock order as mac80211 callbacks; no ARM can race the core's
  * post-callback transition to OPERATIONAL under the wiphy mutex. */
 wiphy_lock(wl->wiphy);
 if (command == 3)
  error = brcms_txs_native_request_ba(pub->wlc);
 else if (command == 5)
  error = brcms_txs_native_stop_ba(pub->wlc);
 else {
  spin_lock_bh(&wl->lock);
  error = brcms_txs_native_control(pub->wlc, command, addr, tid);
  spin_unlock_bh(&wl->lock);
 }
 wiphy_unlock(wl->wiphy);
 return error ? error : count;
}

static const struct file_operations brcms_debugfs_native_ops = {
 .owner = THIS_MODULE,
 .open = brcms_debugfs_native_open,
 .read = seq_read,
 .write = brcms_debugfs_native_write,
 .llseek = seq_lseek,
 .release = single_release,
};

/* Separate scalar ABI: the existing service/native_control schema is intact. */
static int brcms_debugfs_cont_read(struct seq_file *s, void *data)
{
	struct brcms_pub *pub = s->private;
	struct brcms_info *wl = pub->wlc->wl;
	struct brcms_tx_runtime *r;
	struct brcms_exp_peer *p;
	u32 cpu = 0, posted = 0, reports = 0, live = 0;
	unsigned int i;
	char text[512];
	(void)data;
	spin_lock_bh(&wl->lock);
	r = pub->wlc->hw->txs.runtime;
	if (!r || !r->lab.target_selected || !wl->stream_peers || r->lab.target_slot >= BRCMS_STREAM_PEERS) {
		spin_unlock_bh(&wl->lock);
		return -ENODATA;
	}
	p = &wl->stream_peers[r->lab.target_slot];
	for (i = 0; i < BRCMS_CONT_MEMBERS; i++) {
		struct brcms_cont_member *m = &p->cont_bank.members[i];
		cpu += m->cpu_pending;
		posted += m->posted;
		reports += m->report_pending;
		live += m->format != BRCMS_CONT_EMPTY;
	}
	scnprintf(text, sizeof(text),
		"{\"schema\":1,\"capture_state\":%u,\"state\":%u,\"assoc_generation\":%u,\"ba_generation\":%u,\"vif_generation\":%u,\"raw_left\":%u,\"raw_ordinal\":%u,\"lease\":%u,\"cpu\":%u,\"posted\":%u,\"reports\":%u,\"bank_live\":%u,\"native_prefix\":%u,\"ingress_blocked\":%u}\n",
		r->lab.state, p->cont_stop.state, p->cont_stop.assoc_generation,
		p->cont_stop.ba_generation, p->cont_stop.vif_generation,
		p->cont_stop.raw_left, p->cont_stop.raw_ordinal, p->cont_stop.reserves_lease,
		cpu, posted, reports, live, r->cont_native_prefix, r->cont_native_blocked);
	spin_unlock_bh(&wl->lock);
	seq_puts(s, text);
	return 0;
}

static int brcms_debugfs_cont_open(struct inode *inode, struct file *file)
{
	return single_open(file, brcms_debugfs_cont_read, inode->i_private);
}

static const struct file_operations brcms_debugfs_cont_ops = {
	.owner = THIS_MODULE,
	.open = brcms_debugfs_cont_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

/* One atomic software snapshot after terminal stop; no hardware reads or
 * completion accounting changes. The existing txs_raw ABI remains intact. */
static int brcms_debugfs_tx_accounting_read(struct seq_file *s, void *data)
{
	struct brcms_pub *pub = s->private;
	struct brcms_info *wl = pub->wlc->wl;
	struct brcms_hardware *hw = pub->wlc->hw;
	struct brcms_tx_runtime *r;
	struct brcms_dma_tx_accounting fifo[NFIFO] = {};
	bool present[NFIFO] = {};
	u64 arm, stopped, observed, published, completed, native_published, native_completed;
	unsigned int state, i;
	(void)data;

	spin_lock_bh(&wl->lock);
	r = hw->txs.runtime;
	if (!brcms_txs_service_profile(hw) || !r) {
		spin_unlock_bh(&wl->lock);
		return -ENODATA;
	}
	if (r->lab.state != BRCMS_RAW_STOPPED && r->lab.state != BRCMS_RAW_RETAINED) {
		spin_unlock_bh(&wl->lock);
		return -EAGAIN;
	}
	state = r->lab.state;
	arm = r->lab.arm_ns;
	stopped = r->lab.stopped_ns;
	published = r->service_published;
	completed = r->service_completed;
	native_published = r->native_published_total;
	native_completed = r->native_completed;
	for (i = 0; i < NFIFO; i++) {
		if (!hw->di[i])
			continue;
		present[i] = true;
		dma_tx_accounting(hw->di[i], &fifo[i]);
	}
	observed = ktime_get_ns();
	spin_unlock_bh(&wl->lock);
	seq_printf(s, "{\"schema\":1,\"state\":%u,\"arm_ns\":%llu,\"stopped_ns\":%llu,\"observed_ns\":%llu,\"service_published\":%llu,\"service_completed\":%llu,\"native_published\":%llu,\"native_completed\":%llu,\"fifo\":[",
		state, (unsigned long long)arm, (unsigned long long)stopped,
		(unsigned long long)observed, (unsigned long long)published,
		(unsigned long long)completed, (unsigned long long)native_published,
		(unsigned long long)native_completed);
	for (i = 0; i < NFIFO; i++) {
		const struct brcms_dma_tx_accounting *f = &fifo[i];
		seq_printf(s, "%s{\"slot\":%u,\"present\":%u,\"fifo\":%u,\"descriptors\":%u,\"ledger_present\":%u,\"fault\":%u,\"ring_pending\":%u,\"ring_skb\":%u,\"posted_tickets\":%u,\"report_tickets\":%u,\"retired_tickets\":%u,\"aborted_tickets\":%u,\"cpu_held\":%u,\"staged_skb\":%u,\"inconsistencies\":%u}",
			i ? "," : "", i, present[i], f->fifo, f->descriptors, f->ledger_present,
			f->fault, f->ring_pending, f->ring_skb, f->posted_tickets,
			f->report_tickets, f->retired_tickets, f->aborted_tickets,
			f->cpu_held, f->staged_skb, f->inconsistencies);
	}
	seq_puts(s, "]}\n");
	return 0;
}

/* Continuous has no LAB target or LAB terminal state. This separate, atomic
 * scalar ABI is usable during running and after a real physical stop. */
static int brcms_debugfs_runtime_read(struct seq_file *s, void *data)
{
 struct brcms_pub *pub = s->private;
 struct brcms_info *wl = pub->wlc->wl;
 struct brcms_hardware *hw = pub->wlc->hw;
 struct runtime_snapshot {
  struct brcms_tx_runtime runtime;
  struct brcms_dma_tx_accounting fifo[NFIFO];
  bool present[NFIFO], safe[NFIFO];
  u32 peer[BRCMS_STREAM_PEERS][10];
  bool held, core_closed, pull_closed;
 } *copy;
 unsigned int i, j;
 (void)data;
 copy = kzalloc(sizeof(*copy), GFP_KERNEL);
 if (!copy)
  return -ENOMEM;
 spin_lock_bh(&wl->lock);
 if (!brcms_txs_continuous_profile(hw) || !hw->txs.runtime) {
  spin_unlock_bh(&wl->lock);
  kfree(copy);
  return -EOPNOTSUPP;
 }
 memcpy(&copy->runtime, hw->txs.runtime, sizeof(copy->runtime));
 copy->held = brcms_txs_halted(hw);
 copy->core_closed = wl->core_closed;
 copy->pull_closed = wl->pull_closed;
 for (i = 0; i < NFIFO; i++) {
  if (!hw->di[i])
   continue;
  copy->present[i] = true;
  copy->safe[i] = dma_memory_safe(hw->di[i]);
  dma_tx_accounting(hw->di[i], &copy->fifo[i]);
 }
 for (i = 0; wl->stream_peers && i < BRCMS_STREAM_PEERS; i++) {
  struct brcms_exp_peer *p = &wl->stream_peers[i];
  copy->peer[i][0] = p->used;
  copy->peer[i][1] = wl->stream_assoc_generation[i];
  copy->peer[i][2] = p->ba_generation;
  copy->peer[i][3] = p->tx.n_pending;
  copy->peer[i][4] = p->tx.n_sleep_retry;
  copy->peer[i][5] = p->ps.phase;
  copy->peer[i][6] = p->cont_stop.reserves_lease;
  copy->peer[i][7] = p->tx.orphan_dma_pending;
  for (j = 0; j < BRCMS_CONT_MEMBERS; j++) {
   copy->peer[i][8] += p->cont_bank.members[j].cpu_pending;
   copy->peer[i][9] += p->cont_bank.members[j].posted || p->cont_bank.members[j].report_pending;
  }
 }
 spin_unlock_bh(&wl->lock);
 {
  const struct brcms_tx_runtime *r = &copy->runtime;
  const struct brcms_tx_grant *g = &r->grant;
  seq_printf(s, "{\"schema\":1,\"profile\":\"continuous\",\"running\":%u,\"stopping\":%u,\"stop_finished\":%u,\"dma_safe\":%u,\"irq_error\":%d,\"stop_error\":%d,\"hold\":%u,\"unknown\":%u,\"core_closed\":%u,\"pull_closed\":%u,\"native_queued\":%u,\"pull_active\":%llu,\"published\":%llu,\"completed\":%llu,\"grant\":[%u,%llu,%u,%u,%u,%u,%u],\"core_reports\":[%u,%u,%u,%u],\"core_rx\":[%u,%llu],\"fifo\":[",
   r->running,r->stopping,r->stop_finished,r->dma_safe,r->irq_error,r->stop_error,
   copy->held,r->native_queue_unknown,copy->core_closed,copy->pull_closed,r->native_queued,
   (unsigned long long)r->pull_active,(unsigned long long)r->service_published,
   (unsigned long long)r->service_completed,g->state,(unsigned long long)g->serial,
   g->fifo,g->members,g->dma_members,g->report_members,g->stopped_members,
   r->reports.used,r->reports.reserved,r->reports.queued,r->reports.active,
   r->rx.queued,(unsigned long long)r->rx.active_order);
 }
 for (i = 0; i < NFIFO; i++) {
  const struct brcms_dma_tx_accounting *f = &copy->fifo[i];
  seq_printf(s,"%s{\"slot\":%u,\"present\":%u,\"safe\":%u,\"ring_pending\":%u,\"ring_skb\":%u,\"posted_tickets\":%u,\"report_tickets\":%u,\"aborted_tickets\":%u,\"cpu_held\":%u,\"staged_skb\":%u,\"inconsistencies\":%u}",
   i ? "," : "",i,copy->present[i],copy->safe[i],f->ring_pending,f->ring_skb,
   f->posted_tickets,f->report_tickets,f->aborted_tickets,f->cpu_held,f->staged_skb,f->inconsistencies);
 }
 seq_puts(s,"],\"peer_fields\":[\"used\",\"assoc\",\"ba\",\"raw\",\"held\",\"ps_phase\",\"lease\",\"orphan_dma\",\"bank_cpu\",\"bank_physical\"],\"peers\":[");
 for (i = 0; i < BRCMS_STREAM_PEERS; i++) {
  seq_puts(s,i ? ",[" : "[");
  for (j = 0; j < 10; j++)
   seq_printf(s,"%s%u",j ? "," : "",copy->peer[i][j]);
  seq_puts(s,"]");
 }
 seq_puts(s,"]}\n");
 kfree(copy);
 return 0;
}

/* Separate observation ABI: no change to runtime_state or its clean-stop gate. */
static int brcms_debugfs_mechanism_read(struct seq_file *s, void *data)
{
	struct brcms_pub *pub = s->private;
	struct brcms_info *wl = pub->wlc->wl;
	struct brcms_hardware *hw = pub->wlc->hw;
	struct brcms_mechanism_diag d;
	const struct brcms_mechanism_ps *m = &d.ps;
	(void)data;
	spin_lock_bh(&wl->lock);
	if (!brcms_txs_continuous_profile(hw) || !hw->txs.runtime) {
		spin_unlock_bh(&wl->lock);
		return -EOPNOTSUPP;
	}
	d = hw->txs.runtime->mechanism;
	spin_unlock_bh(&wl->lock);
	seq_printf(s, "{\"schema\":1,\"profile\":\"continuous\",\"ps_counts\":[%llu,%llu,%llu],",
		(unsigned long long)d.ps_selected, (unsigned long long)d.ps_published,
		(unsigned long long)d.ps_replaced);
	seq_printf(s, "\"ps\":{\"stage\":%u,\"serial\":%llu,\"physical_serial\":%llu,\"report_serial\":%llu,\"slot\":%u,\"assoc\":%u,\"ba\":%u,\"vif\":%u,\"cookie\":%u,\"origin\":%u,\"member\":%u,\"sleeping\":%u,\"sta_live\":%u,\"eosp\":%u,\"ack\":%u},",
		m->stage, (unsigned long long)m->serial, (unsigned long long)m->physical_serial,
		(unsigned long long)m->report_serial, m->slot, m->assoc, m->ba, m->vif,
		m->cookie, m->origin, m->member, m->sleeping, m->sta_live, m->eosp, m->ack);
	seq_printf(s, "\"stop\":{\"reclaimed\":%llu,\"serial\":%llu,\"exposure\":%llu,\"fifo\":%u,\"members\":%u,\"bitmap\":%u,\"mismatch\":%u}}\n",
		(unsigned long long)d.stop_reclaimed, (unsigned long long)d.stop_serial,
		(unsigned long long)d.stop_exposure, d.stop_fifo, d.stop_members,
		d.stop_bitmap, d.stop_mismatch);
	return 0;
}

void brcms_debugfs_create_files(struct brcms_pub *drvr)
{
	brcms_cc_debug(drvr);
	debugfs_create_file("native_control", 0600, drvr->dbgfs_dir, drvr,
	                    &brcms_debugfs_native_ops);
	debugfs_create_file("cont_state", 0400, drvr->dbgfs_dir, drvr,
	                    &brcms_debugfs_cont_ops);
	brcms_debugfs_add_entry(drvr, "txs_raw", brcms_debugfs_raw_read);
	brcms_debugfs_add_entry(drvr, "runtime_state", brcms_debugfs_runtime_read);
	brcms_debugfs_add_entry(drvr, "mechanism_state", brcms_debugfs_mechanism_read);
	brcms_debugfs_add_entry(drvr, "tx_accounting", brcms_debugfs_tx_accounting_read);
	brcms_debugfs_add_entry(drvr, "ps_held", brcms_debugfs_ps_read);
	brcms_debugfs_add_entry(drvr, "hardware", brcms_debugfs_hardware_read);
	brcms_debugfs_add_entry(drvr, "macstat", brcms_debugfs_macstat_read);
}

#define __brcms_fn(fn)						\
void __brcms_ ##fn(struct device *dev, const char *fmt, ...)	\
{								\
	struct va_format vaf = {				\
		.fmt = fmt,					\
	};							\
	va_list args;						\
								\
	va_start(args, fmt);					\
	vaf.va = &args;						\
	dev_ ##fn(dev, "%pV", &vaf);				\
	trace_brcms_ ##fn(&vaf);				\
	va_end(args);						\
}

__brcms_fn(info)
__brcms_fn(warn)
__brcms_fn(err)
__brcms_fn(crit)

#if defined(CONFIG_BRCMDBG) || defined(CONFIG_BRCM_TRACING)
void __brcms_dbg(struct device *dev, u32 level, const char *func,
		 const char *fmt, ...)
{
	struct va_format vaf = {
		.fmt = fmt,
	};
	va_list args;

	va_start(args, fmt);
	vaf.va = &args;
#ifdef CONFIG_BRCMDBG
	if ((brcm_msg_level & level) && net_ratelimit())
		dev_err(dev, "%s %pV", func, &vaf);
#endif
	trace_brcms_dbg(level, func, &vaf);
	va_end(args);
}
#endif
