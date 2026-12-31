//! Whether each ranked executor yields to its equals before each look (#661),
//! from the interceptor's `YieldTally` events.
//!
//! `check` states `RANKED_TIE_PREMISE` for a thread that runs its callbacks
//! by rank beside threads of its own priority: play_launch_container's
//! `RankedExecutor` calls `sched_yield()` before each `rcl_wait` under
//! SCHED_FIFO and SCHED_RR. The interceptor counts, on each thread that
//! executor announced, the looks and those with no yield since the one
//! before (`play_launch_interception::ties`). This keeps the latest totals
//! per thread for the Health task, which judges them
//! (`health::premises::ranked_ties`).

use super::InterceptionEvent;
use std::{
    collections::{BTreeMap, BTreeSet},
    sync::{Mutex, OnceLock},
};

/// The members expected to run a ranked executor: the containers that host
/// a composable the order ranks (`execution::callback_order`), and whether
/// the run intercepts. Unset where the run has none.
static EXPECTED: OnceLock<(BTreeSet<String>, bool)> = OnceLock::new();
/// The latest totals of every announced thread, for the Health task.
static ROWS: Mutex<Vec<Tally>> = Mutex::new(Vec::new());

pub fn expect(members: BTreeSet<String>, intercepted: bool) {
    let _ = EXPECTED.set((members, intercepted));
}

/// The members expected to run a ranked executor and whether the run
/// intercepts; `None` when the run has none, so the premise is not one of
/// its premises.
pub fn expected() -> Option<(&'static BTreeSet<String>, bool)> {
    EXPECTED
        .get()
        .filter(|(m, _)| !m.is_empty())
        .map(|(m, i)| (m, *i))
}

pub fn latest() -> Vec<Tally> {
    ROWS.lock().unwrap().clone()
}

/// One announced thread's running totals.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Tally {
    pub member: String,
    pub tid: u32,
    /// `rcl_wait` calls since it announced itself.
    pub looks: u64,
    /// Those with no `sched_yield` on the thread since the look before.
    pub unyielded: u64,
    /// `SCHED_*`, or -1 where the interceptor could not read it.
    pub policy: i32,
    /// Whether its ranked loop still ran at the last tally.
    pub running: bool,
}

impl Tally {
    /// Whether the thread runs under a policy whose executor yields.
    pub fn yields_by_policy(&self) -> bool {
        self.policy == libc::SCHED_FIFO || self.policy == libc::SCHED_RR
    }
}

#[derive(Debug, Default)]
pub struct TieBook {
    by_thread: BTreeMap<(String, u32), Tally>,
}

impl TieBook {
    pub(super) fn observe(&mut self, member: &str, e: &InterceptionEvent) {
        let tally = Tally {
            member: member.to_string(),
            tid: e.tid,
            looks: e.handle,
            unyielded: e.topic_hash,
            policy: e.stamp_sec,
            running: e.stamp_nanosec != 0,
        };
        self.by_thread
            .insert((tally.member.clone(), tally.tid), tally);
        *ROWS.lock().unwrap() = self.by_thread.values().cloned().collect();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_latest_tally_of_each_thread_is_kept() {
        let mut book = TieBook::default();
        let event = |tid, looks, unyielded| InterceptionEvent {
            kind: super::super::EventKind::YieldTally,
            tid,
            handle: looks,
            topic_hash: unyielded,
            stamp_sec: libc::SCHED_FIFO,
            stamp_nanosec: 1,
            _pad: [0; 3],
            monotonic_ns: 0,
            cpu_ns: 0,
            payload_bytes: 0,
            recv_ns: 0,
        };
        book.observe("/c", &event(7, 10, 0));
        book.observe("/c", &event(8, 4, 1));
        book.observe("/c", &event(7, 20, 0));
        let rows: Vec<(u32, u64, u64)> = book
            .by_thread
            .values()
            .map(|t| (t.tid, t.looks, t.unyielded))
            .collect();
        assert_eq!(rows, [(7, 20, 0), (8, 4, 1)]);
        assert!(book.by_thread.values().all(Tally::yields_by_policy));
    }
}
