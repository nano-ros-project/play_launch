//! Which threads take which middleware locks, at which priority (#124 B,
//! step 1 of `docs/design/middleware-lock-inheritance.md`): `LockUser`,
//! `ThreadName` and `LockMapping` events into the `sharing` section of
//! `interception/locks.json`.
//!
//! Priority inheritance acts only where a real-time thread waits for a lock
//! a thread of lower priority holds. This finds those locks: per lock, the
//! threads that held it with the policy and priority the kernel gave each,
//! and the longest hold of each. A lock in a shared file mapping (Fast DDS's
//! shared-memory transport) is one lock in every process that maps it, and
//! is named by file and offset, so its users in several processes are
//! joined; with `interception.locks_processes: real_time`, its users in
//! processes that are not measured are not seen.
//!
//! As the hold times, these are the largest seen, never a bound. A thread's
//! priority is as last read, once a second, while it held the lock.

use super::{
    EventKind, InterceptionEvent, TopicNameAssembly, decode_topic_name_chunk, run_phase::Phase,
};
use serde::Serialize;
use std::collections::{BTreeMap, HashMap};

/// Locks listed, most contended first; the rest are counted.
const LISTED: usize = 50;

#[derive(Debug, Clone)]
struct Thread {
    name: String,
    policy: u8,
    priority: u8,
    nice: i64,
}

/// A thread named before any policy was read is not known to be `other`.
impl Default for Thread {
    fn default() -> Self {
        Thread {
            name: String::new(),
            policy: 0xff,
            priority: 0,
            nice: 0,
        }
    }
}

impl Thread {
    /// Higher runs first: a deadline thread, then real-time priorities, then
    /// every other policy alike. `None`: the thread had ended.
    fn rank(&self) -> Option<u32> {
        match self.policy {
            6 => Some(1000),
            1 | 2 => Some(100 + u32::from(self.priority)),
            0 | 3 | 5 => Some(0),
            _ => None,
        }
    }

    fn policy_name(&self) -> &'static str {
        match self.policy {
            0 => "other",
            1 => "fifo",
            2 => "rr",
            3 => "batch",
            5 => "idle",
            6 => "deadline",
            _ => "ended",
        }
    }
}

/// One thread's holds of one lock, per phase: (holds, longest ns).
type PerPhase = BTreeMap<Phase, (u64, u64)>;

#[derive(Debug, Default)]
pub(super) struct Users {
    /// (ring, lock) -> thread -> holds per phase.
    by_lock: HashMap<(usize, u64), BTreeMap<i32, PerPhase>>,
    /// (ring, thread): the latest policy read, and its name.
    threads: HashMap<(usize, i32), Thread>,
    /// (ring, lock): "path+0xoffset" of a lock in a shared file mapping.
    mappings: HashMap<(usize, u64), TopicNameAssembly>,
}

fn counted(phase: Phase) -> bool {
    matches!(phase, Phase::Steady | Phase::GraphChange)
}

fn us(ns: u64) -> f64 {
    ns as f64 / 1e3
}

#[derive(Debug, Serialize)]
struct UserRow {
    member: String,
    tid: i32,
    name: String,
    policy: &'static str,
    /// The real-time priority, for `fifo` and `rr`.
    #[serde(skip_serializing_if = "Option::is_none")]
    priority: Option<u8>,
    #[serde(skip_serializing_if = "Option::is_none")]
    nice: Option<i64>,
    holds: u64,
    /// In the steady state and graph changes; `None` when it held the lock
    /// in neither.
    largest_hold_us: Option<f64>,
    largest_hold_run_us: f64,
}

#[derive(Debug, Serialize)]
struct SharedLock {
    library: &'static str,
    /// The address in its one process, or "path+0xoffset" in shared memory.
    lock: String,
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    in_shared_memory: bool,
    /// The real-time threads of the highest priority that held it.
    highest: Vec<UserRow>,
    /// The threads of lower priority that held it.
    lower: Vec<UserRow>,
    /// Threads that had ended when their priority was read.
    #[serde(skip_serializing_if = "Option::is_none")]
    ended: Option<usize>,
    /// The longest hold by a thread of lower priority, in the steady state
    /// and graph changes; `None` when none held it there.
    longest_lower_hold_us: Option<f64>,
    longest_lower_hold_run_us: f64,
}

#[derive(Debug, Serialize)]
pub(super) struct Sharing {
    note: &'static str,
    /// Real-time threads (`fifo`, `rr`, `deadline`) seen holding any lock.
    real_time_threads: usize,
    /// Middleware locks a real-time thread held.
    locks_taken_by_real_time: usize,
    /// Of them, those a thread of lower priority held too.
    shared_with_lower: usize,
    /// Of those, the ones in shared memory, users in several processes.
    in_shared_memory: usize,
    /// Locks seen in a shared file mapping, whoever held them.
    shared_memory_locks: usize,
    /// The longest hold of such a lock by a thread of lower priority, in the
    /// steady state and graph changes, and over the whole run.
    longest_lower_hold_us: Option<f64>,
    longest_lower_hold_run_us: Option<f64>,
    locks: Vec<SharedLock>,
    locks_not_listed: usize,
}

impl Users {
    pub(super) fn name(&mut self, ring: usize, e: &InterceptionEvent) {
        debug_assert_eq!(e.kind, EventKind::ThreadName);
        let mut b = [0u8; 16];
        b[..8].copy_from_slice(&e.topic_hash.to_ne_bytes());
        b[8..].copy_from_slice(&e.handle.to_ne_bytes());
        let n = b.iter().position(|c| *c == 0).unwrap_or(16);
        self.threads.entry((ring, e.tid as i32)).or_default().name =
            String::from_utf8_lossy(&b[..n]).into_owned();
    }

    pub(super) fn mapping(&mut self, ring: usize, e: &InterceptionEvent) {
        let (idx, total, n, buf) = decode_topic_name_chunk(e);
        self.mappings
            .entry((ring, e.topic_hash))
            .or_insert_with(|| TopicNameAssembly::new(total.max(1)))
            .add(idx, &buf[..n]);
    }

    pub(super) fn count(&mut self, ring: usize, phase: Phase, e: &InterceptionEvent) {
        debug_assert_eq!(e.kind, EventKind::LockUser);
        let tid = e.tid as i32;
        let t = self.threads.entry((ring, tid)).or_default();
        // An ended thread keeps the policy it was last read with.
        if e._pad[0] != 0xff || t.rank().is_none() {
            (t.policy, t.priority, t.nice) = (e._pad[0], e._pad[1], e.cpu_ns as i64);
        }
        let held = self
            .by_lock
            .entry((ring, e.handle))
            .or_default()
            .entry(tid)
            .or_default()
            .entry(phase)
            .or_default();
        held.0 += e.stamp_sec.max(0) as u64;
        held.1 = held.1.max(e.topic_hash);
    }

    fn row(
        &self,
        member: &dyn Fn(usize) -> String,
        ring: usize,
        tid: i32,
        p: &PerPhase,
    ) -> UserRow {
        let t = self.threads.get(&(ring, tid)).cloned().unwrap_or_default();
        let rt = matches!(t.policy, 1 | 2);
        UserRow {
            member: member(ring),
            tid,
            name: t.name.clone(),
            policy: t.policy_name(),
            priority: rt.then_some(t.priority),
            nice: (matches!(t.policy, 0 | 3)).then_some(t.nice),
            holds: p.values().map(|h| h.0).sum(),
            largest_hold_us: p
                .iter()
                .filter(|(ph, _)| counted(**ph))
                .map(|(_, h)| h.1)
                .max()
                .map(us),
            largest_hold_run_us: us(p.values().map(|h| h.1).max().unwrap_or(0)),
        }
    }

    /// `library`: the library of a process's lock, as its holds named it.
    pub(super) fn sharing(
        &self,
        library: &dyn Fn(usize, u64) -> Option<u8>,
        member: &dyn Fn(usize) -> String,
    ) -> Sharing {
        // A lock in shared memory is one lock in each process that maps it.
        // Keyed (in shared memory, name): the file and offset, else the
        // process and address.
        let mut groups: BTreeMap<(bool, String), Vec<(usize, u64)>> = BTreeMap::new();
        for &(ring, lock) in self.by_lock.keys() {
            let key = match self
                .mappings
                .get(&(ring, lock))
                .and_then(TopicNameAssembly::assembled)
            {
                Some(name) => (true, name),
                None => (false, format!("{ring}:{lock:#x}")),
            };
            groups.entry(key).or_default().push((ring, lock));
        }
        let shared_memory_locks = groups.keys().filter(|k| k.0).count();
        let real_time_threads = self
            .threads
            .values()
            .filter(|t| t.rank().is_some_and(|r| r >= 100))
            .count();
        let (mut taken, mut shared) = (0, Vec::new());
        for ((in_shm, key), members) in groups {
            let lib = members
                .iter()
                .filter_map(|&(r, l)| library(r, l))
                .max()
                .unwrap_or(0);
            if !(1..=4).contains(&lib) {
                continue;
            }
            let users: Vec<(usize, i32, &PerPhase, Option<u32>)> = members
                .iter()
                .flat_map(|&(ring, lock)| {
                    self.by_lock[&(ring, lock)]
                        .iter()
                        .map(move |(tid, p)| (ring, *tid, p))
                })
                .map(|(ring, tid, p)| {
                    let rank = self.threads.get(&(ring, tid)).and_then(Thread::rank);
                    (ring, tid, p, rank)
                })
                .collect();
            let Some(top) = users.iter().filter_map(|u| u.3).max() else {
                continue;
            };
            if top < 100 {
                continue;
            }
            taken += 1;
            let lower: Vec<_> = users
                .iter()
                .filter(|u| u.3.is_some_and(|r| r < top))
                .collect();
            if lower.is_empty() {
                continue;
            }
            let rows = |of: Vec<&(usize, i32, &PerPhase, Option<u32>)>| {
                let mut v: Vec<UserRow> =
                    of.iter().map(|u| self.row(member, u.0, u.1, u.2)).collect();
                v.sort_by(|a, b| b.largest_hold_run_us.total_cmp(&a.largest_hold_run_us));
                v
            };
            let lower_rows = rows(lower);
            let highest = rows(users.iter().filter(|u| u.3 == Some(top)).collect());
            shared.push(SharedLock {
                library: super::locks::library(lib),
                lock: if in_shm {
                    key
                } else {
                    format!("{:#x}", members[0].1)
                },
                in_shared_memory: in_shm,
                longest_lower_hold_us: lower_rows
                    .iter()
                    .filter_map(|r| r.largest_hold_us)
                    .max_by(f64::total_cmp),
                longest_lower_hold_run_us: lower_rows
                    .iter()
                    .map(|r| r.largest_hold_run_us)
                    .fold(0.0, f64::max),
                ended: Some(users.iter().filter(|u| u.3.is_none()).count()).filter(|n| *n > 0),
                highest,
                lower: lower_rows,
            });
        }
        shared.sort_by(|a, b| {
            b.longest_lower_hold_us
                .unwrap_or(-1.0)
                .total_cmp(&a.longest_lower_hold_us.unwrap_or(-1.0))
                .then(
                    b.longest_lower_hold_run_us
                        .total_cmp(&a.longest_lower_hold_run_us),
                )
                .then(a.lock.cmp(&b.lock))
        });
        let in_shared_memory = shared.iter().filter(|s| s.in_shared_memory).count();
        let longest_lower_hold_us = shared
            .iter()
            .filter_map(|s| s.longest_lower_hold_us)
            .max_by(f64::total_cmp);
        let longest_lower_hold_run_us = shared
            .iter()
            .map(|s| s.longest_lower_hold_run_us)
            .max_by(f64::total_cmp);
        let shared_with_lower = shared.len();
        let locks_not_listed = shared_with_lower.saturating_sub(LISTED);
        shared.truncate(LISTED);
        Sharing {
            note: "Middleware locks a real-time thread held that a thread of lower priority \
                   held too: where priority inheritance would act. Each thread's policy and \
                   priority are as the kernel had them when last read, once a second; a hold \
                   is the largest seen, never a bound. A lock in a shared file mapping is \
                   named by file and offset and joined across the processes measured; with \
                   `interception.locks_processes: real_time`, users in other processes are \
                   not seen. Semaphores and futex waits are not measured.",
            real_time_threads,
            locks_taken_by_real_time: taken,
            shared_with_lower,
            in_shared_memory,
            shared_memory_locks,
            longest_lower_hold_us,
            longest_lower_hold_run_us,
            locks: shared,
            locks_not_listed,
        }
    }

    /// For the shutdown log: (locks shared with lower, longest such hold us
    /// in the steady state and graph changes).
    pub(super) fn summary(
        &self,
        library: &dyn Fn(usize, u64) -> Option<u8>,
        member: &dyn Fn(usize) -> String,
    ) -> (usize, usize, Option<f64>) {
        let s = self.sharing(library, member);
        (
            s.locks_taken_by_real_time,
            s.shared_with_lower,
            s.longest_lower_hold_us,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn user(lock: u64, tid: i32, policy: u8, priority: u8, wall: u64) -> InterceptionEvent {
        InterceptionEvent {
            kind: EventKind::LockUser,
            _pad: [policy, priority, 0],
            topic_hash: wall,
            stamp_sec: 1,
            stamp_nanosec: 0,
            handle: lock,
            monotonic_ns: 0,
            cpu_ns: 0,
            tid: tid as u32,
            payload_bytes: 0,
        }
    }

    fn member(ring: usize) -> String {
        format!("/p{ring}")
    }

    #[test]
    fn a_lock_a_real_time_thread_shares_with_a_lower_one_is_listed() {
        let mut u = Users::default();
        // Ring 0: lock 1 by a FIFO 80 and an OTHER thread; lock 2 by two
        // FIFO 80 threads; lock 3 by OTHER only; lock 4 is not middleware.
        for e in [
            user(1, 10, 1, 80, 2_000),
            user(1, 11, 0, 0, 30_000),
            user(2, 10, 1, 80, 1_000),
            user(2, 12, 1, 80, 9_000),
            user(3, 11, 0, 0, 50_000),
            user(4, 10, 1, 80, 1_000),
            user(4, 11, 0, 0, 70_000),
        ] {
            u.count(0, Phase::Steady, &e);
        }
        // Startup's holds count only over the run.
        u.count(0, Phase::Startup, &user(1, 11, 0, 0, 90_000));
        let lib = |_: usize, l: u64| Some(if l == 4 { 0 } else { 1 });
        let s = u.sharing(&lib, &member);
        assert_eq!(s.real_time_threads, 2);
        assert_eq!(s.locks_taken_by_real_time, 2, "locks 1 and 2");
        assert_eq!(s.shared_with_lower, 1, "lock 1 only");
        assert_eq!(s.longest_lower_hold_us, Some(30.0));
        assert_eq!(s.longest_lower_hold_run_us, Some(90.0));
        let l = &s.locks[0];
        assert_eq!(l.lock, "0x1");
        assert_eq!((l.highest[0].tid, l.highest[0].priority), (10, Some(80)));
        assert_eq!((l.lower[0].tid, l.lower[0].policy), (11, "other"));
        assert_eq!(l.lower[0].holds, 2);
    }

    #[test]
    fn a_lock_in_shared_memory_is_joined_across_processes() {
        let mut u = Users::default();
        let name = "/dev/shm/fastrtps_port7411+0x40";
        for (ring, lock) in [(0, 0x1000), (1, 0x2000)] {
            for (i, part) in name.as_bytes().chunks(24).enumerate() {
                let mut b = [0u8; 24];
                b[..part.len()].copy_from_slice(part);
                let chunk = InterceptionEvent {
                    kind: EventKind::LockMapping,
                    _pad: [i as u8, name.len().div_ceil(24) as u8, part.len() as u8],
                    topic_hash: lock,
                    stamp_sec: i32::from_ne_bytes(b[0..4].try_into().unwrap()),
                    stamp_nanosec: u32::from_ne_bytes(b[4..8].try_into().unwrap()),
                    handle: u64::from_ne_bytes(b[8..16].try_into().unwrap()),
                    monotonic_ns: u64::from_ne_bytes(b[16..24].try_into().unwrap()),
                    cpu_ns: 0,
                    tid: 0,
                    payload_bytes: 0,
                };
                u.mapping(ring, &chunk);
            }
        }
        u.count(0, Phase::Steady, &user(0x1000, 10, 1, 90, 1_000));
        u.count(1, Phase::Steady, &user(0x2000, 20, 0, 0, 40_000));
        // Two FIFO priorities in two processes: the lower one is lower.
        u.count(1, Phase::Steady, &user(0x2000, 21, 1, 50, 5_000));
        let s = u.sharing(&|_, _| Some(1), &member);
        assert_eq!((s.shared_with_lower, s.in_shared_memory), (1, 1));
        let l = &s.locks[0];
        assert_eq!(l.lock, name);
        assert_eq!(l.highest[0].member, "/p0");
        let lower: Vec<(String, i32)> = l.lower.iter().map(|r| (r.member.clone(), r.tid)).collect();
        assert_eq!(lower, [("/p1".to_string(), 20), ("/p1".to_string(), 21)]);
        assert_eq!(s.longest_lower_hold_us, Some(40.0));
    }

    #[test]
    fn an_ended_thread_is_neither_higher_nor_lower() {
        let mut u = Users::default();
        u.count(0, Phase::Steady, &user(1, 10, 1, 80, 1_000));
        u.count(0, Phase::Steady, &user(1, 11, 0xff, 0, 9_000));
        let s = u.sharing(&|_, _| Some(1), &member);
        assert_eq!((s.locks_taken_by_real_time, s.shared_with_lower), (1, 0));
        // Its policy read before it ended is kept.
        u.count(0, Phase::Steady, &user(1, 12, 0, 0, 3_000));
        u.count(0, Phase::Steady, &user(1, 12, 0xff, 0, 3_000));
        let s = u.sharing(&|_, _| Some(1), &member);
        assert_eq!(s.shared_with_lower, 1);
        assert_eq!(s.locks[0].ended, Some(1));
        assert_eq!(s.locks[0].lower[0].tid, 12);
    }
}
