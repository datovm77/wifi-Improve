/* SPDX-License-Identifier: ISC */
#include <linux/string.h>
#include <linux/jiffies.h>
#include "ps_diag.h"

static bool ps_live(const struct brcms_ps_diag *d)
{
	return d && d->enabled && !d->closed;
}

static void ps_add(struct brcms_ps_diag *d, u64 *value, u64 amount)
{
	if (~(u64)0 - *value < amount) {
		*value = ~(u64)0;
		d->counter_overflow = true;
	} else {
		*value += amount;
	}
}

static void ps_unknown(struct brcms_ps_diag *d)
{
	ps_add(d, &d->errors, 1);
	d->held_record.flags |= BRCMS_PS_DIAG_UNKNOWN;
}

void brcms_ps_diag_begin(struct brcms_ps_diag *d, u64 ns, unsigned long ticks)
{
	/* The existing SERVICE ARM requires the selected target awake. */
	memset(d, 0, sizeof(*d));
	d->enabled = true;
	d->start_ns = ns;
	d->start_jiffies = ticks;
}

void brcms_ps_diag_discontinuity(struct brcms_ps_diag *d)
{
	if (ps_live(d))
		ps_unknown(d);
}

void brcms_ps_diag_notify(struct brcms_ps_diag *d, bool before, bool after,
			u64 entry_ns, u64 effect_ns, unsigned long ticks)
{
	if (!ps_live(d))
		return;
	if (before != d->sleeping)
		ps_unknown(d);
	d->sleeping = after;
	if (!d->active || before == after)
		return;
	if (after) {
		ps_add(d, &d->held_record.sleep_edges, 1);
	} else {
		ps_add(d, &d->held_record.wake_edges, 1);
		/* Keep the first edge paired with the first awake peer visit.
		 * Multiple edges remain explicitly mixed, never a single cause. */
		if (!d->held_record.wake_effect_ns) {
			d->held_record.wake_entry_ns = entry_ns;
			d->held_record.wake_effect_ns = effect_ns;
		}
		if (time_before(ticks, d->deadline))
			d->held_record.flags |= BRCMS_PS_DIAG_WAKE_BEFORE;
	}
}

void brcms_ps_diag_request(struct brcms_ps_diag *d, bool queued, u64 ns)
{
	if (!ps_live(d) || !d->active)
		return;
	d->held_record.request_ns = ns;
	ps_add(d, &d->held_record.requests, 1);
	if (queued)
		ps_add(d, &d->held_record.scheduled, 1);
	/* false is work coalescing/stopping evidence, not a lost-wake claim. */
}

void brcms_ps_diag_defer(struct brcms_ps_diag *d, u32 cookie, unsigned int index,
			unsigned int before, unsigned long old_deadline,
			unsigned long deadline, unsigned long ticks, u64 ns)
{
	if (!ps_live(d))
		return;
	if (index >= BRCMS_PS_DIAG_MEMBERS || before >= BRCMS_PS_DIAG_MEMBERS) {
		ps_unknown(d);
		return;
	}
	if (!before) {
		if (d->active)
			ps_unknown(d);
		memset(&d->held_record, 0, sizeof(d->held_record));
		memset(d->member_ns, 0, sizeof(d->member_ns));
		ps_add(d, &d->next_held, 1);
		if (cookie != d->cookie_private || !d->next_batch) {
			ps_add(d, &d->next_batch, 1);
			d->cookie_private = cookie;
		}
		d->held_record.held = d->next_held;
		d->held_record.batch = d->next_batch;
		d->held_record.begin_ns = ns;
		d->deadline = deadline;
		d->held_record.deadline_offset_ticks = (long)(deadline - d->start_jiffies);
		d->active = true;
		if (old_deadline)
			d->held_record.flags |= BRCMS_PS_DIAG_STALE_DEADLINE;
	} else if (!d->active || cookie != d->cookie_private ||
		   before != d->held_record.count || deadline != d->deadline) {
		ps_unknown(d);
	}
	if (!d->sleeping || !deadline || !cookie || d->member_ns[index])
		ps_unknown(d);
	/* Joining an already expired, still nonempty queue is legal policy. */
	if (before && !time_before(ticks, deadline))
		ps_add(d, &d->late_deferred, 1);
	if (d->errors || d->counter_overflow)
		d->held_record.flags |= BRCMS_PS_DIAG_UNKNOWN;
	d->member_ns[index] = ns;
	d->held_record.count = before + 1;
	ps_add(d, &d->deferred, 1);
}

void brcms_ps_diag_visit(struct brcms_ps_diag *d, bool sleeping, unsigned int count,
			unsigned long deadline, unsigned long ticks,
			u64 entry_ns, u64 lock_ns, u64 ns)
{
	if (!ps_live(d) || !d->active)
		return;
	if (count != d->held_record.count || deadline != d->deadline || sleeping != d->sleeping)
		ps_unknown(d);
	d->held_record.worker_entry_ns = entry_ns;
	d->held_record.worker_lock_ns = lock_ns;
	d->held_record.visit_ns = ns;
	if (!sleeping) {
		ps_add(d, &d->held_record.awake_visits, 1);
		if (!d->held_record.first_awake_ns) {
			d->held_record.first_awake_ns = ns;
			d->held_record.first_awake_entry_ns = entry_ns;
			d->held_record.first_awake_lock_ns = lock_ns;
		}
		d->held_record.last_awake_ns = ns;
		if (time_before(ticks, deadline))
			d->held_record.flags |= BRCMS_PS_DIAG_VISIT_BEFORE;
	}
}

void brcms_ps_diag_gate(struct brcms_ps_diag *d, unsigned int gate,
		       u64 entry_ns, u64 lock_ns)
{
	if (!ps_live(d) || !d->active)
		return;
	d->held_record.gate_mask |= gate;
	d->held_record.worker_entry_ns = entry_ns;
	d->held_record.worker_lock_ns = lock_ns;
}

void brcms_ps_diag_ready(struct brcms_ps_diag *d, bool ready,
			unsigned long ticks, u64 ns)
{
	if (!ps_live(d) || !d->active || ready)
		return;
	ps_add(d, &d->held_record.not_ready, 1);
	if (!d->held_record.first_not_ready_ns)
		d->held_record.first_not_ready_ns = ns;
	d->held_record.last_not_ready_ns = ns;
	if (time_before(ticks, d->deadline))
		d->held_record.flags |= BRCMS_PS_DIAG_NOT_READY_BEFORE;
}

void brcms_ps_diag_handoff(struct brcms_ps_diag *d, unsigned int index,
			  unsigned int before)
{
	if (!ps_live(d) || !d->active)
		return;
	if (index >= BRCMS_PS_DIAG_MEMBERS || !before || before != d->held_record.count) {
		ps_unknown(d);
		return;
	}
	if (!d->member_ns[index])
		ps_unknown(d);
	d->member_ns[index] = 0;
	d->held_record.count = before - 1;
	ps_add(d, &d->held_record.handoffs, 1);
	ps_add(d, &d->handoffs, 1);
}

static void ps_snapshot_members(struct brcms_ps_diag *d)
{
	unsigned int i;
	d->held_record.oldest_member_ns = d->held_record.newest_member_ns = 0;
	for (i = 0; i < BRCMS_PS_DIAG_MEMBERS; i++) {
		u64 ns = d->member_ns[i];
		if (!ns)
			continue;
		if (!d->held_record.oldest_member_ns || ns < d->held_record.oldest_member_ns)
			d->held_record.oldest_member_ns = ns;
		if (ns > d->held_record.newest_member_ns)
			d->held_record.newest_member_ns = ns;
	}
}

void brcms_ps_diag_timeout(struct brcms_ps_diag *d, bool sleeping,
			  unsigned int count, unsigned long deadline,
			  unsigned long ticks, u64 ns)
{
	if (!ps_live(d) || !d->active)
		return;
	if (count != d->held_record.count || deadline != d->deadline ||
	    !count || time_before(ticks, deadline))
		ps_unknown(d);
	d->held_record.end = BRCMS_PS_END_TIMEOUT;
	d->held_record.end_ns = ns;
	d->held_record.decision_delta_ticks = (long)(ticks - deadline);
	if (sleeping)
		d->held_record.flags |= BRCMS_PS_DIAG_SLEEP;
	ps_snapshot_members(d);
	ps_add(d, &d->timeout_episodes, 1);
	ps_add(d, &d->timeout_mpdu, count);
	if (d->used < BRCMS_PS_DIAG_RECORDS)
		d->records[d->used++] = d->held_record;
	else
		ps_add(d, &d->overflow_records, 1);
	/* Records describe the decision before pop/status callbacks, not a
 * claim that asynchronous mac80211 terminal reporting has finished. */
}

void brcms_ps_diag_end(struct brcms_ps_diag *d, enum brcms_ps_diag_end why, u64 ns)
{
	if (!ps_live(d) || !d->active)
		return;
	if (why == BRCMS_PS_END_DRAINED) {
		if (d->held_record.count)
			ps_unknown(d);
		ps_add(d, &d->drained, 1);
	} else if (why == BRCMS_PS_END_CANCEL) {
		ps_add(d, &d->cancelled, 1);
	}
	d->held_record.end = why;
	d->held_record.end_ns = ns;
	d->held_record.count = 0;
	d->active = false;
	memset(d->member_ns, 0, sizeof(d->member_ns));
}

void brcms_ps_diag_close(struct brcms_ps_diag *d, unsigned int reason, u64 ns)
{
	if (!ps_live(d))
		return;
	d->close_reason = reason;
	if (d->active) {
		ps_snapshot_members(d);
		d->close_record = d->held_record;
		d->close_record.end = BRCMS_PS_END_CLOSE;
		d->close_record.end_ns = ns;
	}
	d->closed = true;
}
