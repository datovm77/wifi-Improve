/* SPDX-License-Identifier: ISC */
#ifndef BRCMS_PS_DIAG_H
#define BRCMS_PS_DIAG_H
#include <linux/types.h>

#define BRCMS_PS_DIAG_RECORDS 32
#define BRCMS_PS_DIAG_MEMBERS 32

enum brcms_ps_diag_flags {
	BRCMS_PS_DIAG_SLEEP = 1U << 0,
	BRCMS_PS_DIAG_WAKE_BEFORE = 1U << 1,
	BRCMS_PS_DIAG_VISIT_BEFORE = 1U << 2,
	BRCMS_PS_DIAG_NOT_READY_BEFORE = 1U << 3,
	BRCMS_PS_DIAG_STALE_DEADLINE = 1U << 4,
	BRCMS_PS_DIAG_UNKNOWN = 1U << 5,
};
enum brcms_ps_diag_gate {
	BRCMS_PS_GATE_DOWN = 1U << 0,
	BRCMS_PS_GATE_FAULT = 1U << 1,
	BRCMS_PS_GATE_PUBLICATION = 1U << 2,
	BRCMS_PS_GATE_NATIVE = 1U << 3,
	BRCMS_PS_GATE_COMPLETION = 1U << 4,
	BRCMS_PS_GATE_QUIESCE = 1U << 5,
};
enum brcms_ps_diag_end {
	BRCMS_PS_END_NONE,
	BRCMS_PS_END_TIMEOUT,
	BRCMS_PS_END_DRAINED,
	BRCMS_PS_END_CANCEL,
	BRCMS_PS_END_CLOSE,
};

/* Scalar-only record. Times are internal monotonic ns; the debugfs exporter
 * emits relative times, never private owner tokens, addresses or pointers. */
struct brcms_ps_diag_record {
	u64 held, batch, begin_ns, end_ns;
	u64 wake_entry_ns, wake_effect_ns, request_ns;
	u64 worker_entry_ns, worker_lock_ns, visit_ns;
	u64 first_awake_entry_ns, first_awake_lock_ns;
	u64 first_awake_ns, last_awake_ns, first_not_ready_ns, last_not_ready_ns;
	u64 oldest_member_ns, newest_member_ns;
	u64 sleep_edges, wake_edges, awake_visits, not_ready;
	u64 requests, scheduled, handoffs;
	s64 deadline_offset_ticks, decision_delta_ticks;
	u32 count, flags, gate_mask, end;
};

/* One selected SERVICE target. Lives outside peer->tx and is freed with the
 * optional observer after callbacks/work/debugfs have been joined.
 * Every update holds wl->lock. No allocation, MMIO, scheduling or admission. */
struct brcms_ps_diag {
	bool enabled, closed, sleeping, active, counter_overflow;
	u64 start_ns, next_held, next_batch, errors, overflow_records;
	u64 deferred, late_deferred, handoffs, timeout_episodes, timeout_mpdu, drained, cancelled;
	unsigned long start_jiffies, deadline;
	u32 cookie_private, used, close_reason;
	u64 member_ns[BRCMS_PS_DIAG_MEMBERS];
	struct brcms_ps_diag_record held_record, close_record;
	struct brcms_ps_diag_record records[BRCMS_PS_DIAG_RECORDS];
};

void brcms_ps_diag_begin(struct brcms_ps_diag *d, u64 ns, unsigned long ticks);
void brcms_ps_diag_discontinuity(struct brcms_ps_diag *d);
void brcms_ps_diag_notify(struct brcms_ps_diag *d, bool before, bool after,
			u64 entry_ns, u64 effect_ns, unsigned long ticks);
void brcms_ps_diag_request(struct brcms_ps_diag *d, bool queued, u64 ns);
void brcms_ps_diag_defer(struct brcms_ps_diag *d, u32 cookie, unsigned int index,
			unsigned int before, unsigned long old_deadline,
			unsigned long deadline, unsigned long ticks, u64 ns);
void brcms_ps_diag_visit(struct brcms_ps_diag *d, bool sleeping, unsigned int count,
			unsigned long deadline, unsigned long ticks,
			u64 entry_ns, u64 lock_ns, u64 ns);
void brcms_ps_diag_gate(struct brcms_ps_diag *d, unsigned int gate,
		       u64 entry_ns, u64 lock_ns);
void brcms_ps_diag_ready(struct brcms_ps_diag *d, bool ready,
			unsigned long ticks, u64 ns);
void brcms_ps_diag_handoff(struct brcms_ps_diag *d, unsigned int index,
			  unsigned int before);
void brcms_ps_diag_timeout(struct brcms_ps_diag *d, bool sleeping,
			  unsigned int count, unsigned long deadline,
			  unsigned long ticks, u64 ns);
void brcms_ps_diag_end(struct brcms_ps_diag *d, enum brcms_ps_diag_end why, u64 ns);
void brcms_ps_diag_close(struct brcms_ps_diag *d, unsigned int reason, u64 ns);
#endif
