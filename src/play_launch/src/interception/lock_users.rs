//! Which threads hold and wait for which middleware locks, at which priority
//! (#124 B, step 1 of `docs/design/middleware-lock-inheritance.md`):
//! `LockUser`, `LockWait`, `ThreadName` and `LockMapping` events into the
//! `sharing` section of `interception/locks.json`.
//!
//! Priority inheritance acts only where a real-time thread WAITS for a lock
//! that a thread of lower priority holds. Two things are measured toward
//! that, and neither is that event itself:
//!
//! - **Co-use**: per lock, every thread that held it, with the policy and
//!   priority the kernel gave it and its longest hold. A lock a real-time
//!   thread and a lower thread both held, over the run, is one where such a
//!   wait can happen; not one where it did.
//! - **Waits**: per lock and thread, how often a thread found the lock held
//!   and how long it waited. The holder at that moment is not known, so a
//!   real-time thread's wait on a lock shared with lower threads is an upper
//!   bound on what inheritance could shorten there, never a measure of it.
//!
//! A lock is keyed by its address and its generation (a new one at each
//! `pthread_mutex_init` or `destroy` at the address, so a reused address is
//! another lock), and a thread by a serial `locks.c` gives it (so a reused
//! thread id is another thread). A lock in a shared mapping (Fast DDS's
//! shared-memory transport) is one lock in every process that maps it, named
//! by the mapped object's device, inode and offset, so its users in several
//! processes are joined; with `interception.locks_processes: real_time`, its
//! users in processes that are not measured are not seen.
//!
//! Every thread of a real-time process is given that process's priority, so
//! a lock inside one process is shared with a lower thread only where the
//! process's threads differ: "none inside a process" follows from how
//! play_launch schedules, not from the measurement.
//!
//! As the hold times, these are the largest seen, never a bound.

use super::{
    EventKind, InterceptionEvent, TopicNameAssembly, decode_topic_name_chunk, run_phase::Phase,
};
use serde::Serialize;
use std::collections::{BTreeMap, HashMap};

/// Locks listed, most contended first; the rest are counted.
const LISTED: usize = 50;

#[derive(Debug, Clone)]
struct Thread {
    tid: i32,
    name: String,
    policy: u8,
    priority: u8,
    nice: i8,
}

/// A thread named before any policy was read is not known to be `other`.
impl Default for Thread {
    fn default() -> Self {
        Thread {
            tid: 0,
            name: String::new(),
            policy: 0xff,
            priority: 0,
            nice: 0,
        }
    }
}

impl Thread {
    /// Higher runs first: a deadline thread, then real-time priorities, then
    /// every other policy alike. `None`: its policy was never read (it ended
    /// before the first reading).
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
            _ => "unknown",
        }
    }
}

/// Per phase: (count, longest ns).
type PerPhase = BTreeMap<Phase, (u64, u64)>;

#[derive(Debug, Default, Clone)]
struct Use {
    holds: PerPhase,
    waits: PerPhase,
}

/// (ring, lock address, generation)
type LockKey = (usize, u64, u32);

#[derive(Debug, Default)]
pub(super) struct Users {
    by_lock: HashMap<LockKey, BTreeMap<u32, Use>>,
    /// (ring, thread serial)
    threads: HashMap<(usize, u32), Thread>,
    mappings: HashMap<LockKey, TopicNameAssembly>,
    /// Per ring: holds and waits the table had no room for, and the inits and
    /// destroys of a held lock, as last read (both count from the start).
    lost: HashMap<usize, (u64, u64)>,
}

fn counted(phase: Phase) -> bool {
    matches!(phase, Phase::Steady | Phase::GraphChange)
}

fn us(ns: u64) -> f64 {
    ns as f64 / 1e3
}

/// (count, longest in the steady state and graph changes, longest over the run)
fn totals(p: &PerPhase) -> (u64, Option<u64>, u64) {
    (
        p.values().map(|h| h.0).sum(),
        p.iter()
            .filter(|(ph, _)| counted(**ph))
            .map(|(_, h)| h.1)
            .max(),
        p.values().map(|h| h.1).max().unwrap_or(0),
    )
}

#[derive(Debug, Serialize)]
struct UserRow {
    member: String,
    tid: i32,
    name: String,
    /// `unknown` when the thread ended before its policy was first read.
    policy: &'static str,
    /// The real-time priority, for `fifo` and `rr`.
    #[serde(skip_serializing_if = "Option::is_none")]
    priority: Option<u8>,
    #[serde(skip_serializing_if = "Option::is_none")]
    nice: Option<i8>,
    holds: u64,
    /// In the steady state and graph changes; `None` when it held the lock
    /// in neither.
    largest_hold_us: Option<f64>,
    largest_hold_run_us: f64,
    /// Times it found the lock held and waited, and the longest wait.
    #[serde(skip_serializing_if = "is_zero")]
    waits: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    largest_wait_us: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    largest_wait_run_us: Option<f64>,
}

fn is_zero(n: &u64) -> bool {
    *n == 0
}

#[derive(Debug, Serialize)]
struct SharedLock {
    library: &'static str,
    /// The address in its one process, or "dev:inode+0xoffset path" in a
    /// shared mapping.
    lock: String,
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    in_shared_memory: bool,
    /// The real-time threads of the highest priority that held it.
    highest: Vec<UserRow>,
    /// The threads of lower priority that held it.
    lower: Vec<UserRow>,
    /// Threads whose policy was never read, so neither higher nor lower.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    unknown: Vec<UserRow>,
    /// The longest hold by a lower thread, in the steady state and graph
    /// changes; `None` when none held it there.
    longest_lower_hold_us: Option<f64>,
    longest_lower_hold_run_us: f64,
    /// The longest wait for it by a thread of the highest priority, in the
    /// steady state and graph changes; `None` when none waited there.
    longest_highest_wait_us: Option<f64>,
}

#[derive(Debug, Serialize)]
pub(super) struct Sharing {
    note: &'static str,
    /// Real-time threads (`fifo`, `rr`, `deadline`) seen holding a lock.
    real_time_threads: usize,
    /// Middleware locks a real-time thread held.
    locks_taken_by_real_time: usize,
    /// Of them, those a thread of lower priority held too: co-use over the
    /// run, not contention.
    shared_with_lower: usize,
    /// Of those, the ones in shared memory, users in several processes.
    in_shared_memory: usize,
    /// Of those, the ones a real-time thread waited for, in the steady state
    /// and graph changes.
    waited_for_by_real_time: usize,
    /// Locks in a shared mapping, whoever held them.
    shared_memory_locks: usize,
    /// The longest hold of a shared lock by a lower thread, in the steady
    /// state and graph changes, and over the whole run.
    longest_lower_hold_us: Option<f64>,
    longest_lower_hold_run_us: Option<f64>,
    /// The longest wait of a real-time thread for a lock it shares with
    /// lower threads, in the steady state and graph changes: what inheritance
    /// could shorten there is at most this.
    longest_real_time_wait_us: Option<f64>,
    /// Holds and waits by threads whose policy was never read.
    holds_of_unknown_threads: u64,
    /// Holds and waits the (lock, thread) table had no room for, over all
    /// processes; above 0, a sharing may be missing.
    holds_not_counted: u64,
    /// Inits and destroys of a lock that had been held: each starts the
    /// lock at that address anew.
    lock_generations: u64,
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
        let t = self.threads.entry((ring, e.stamp_nanosec)).or_default();
        t.name = String::from_utf8_lossy(&b[..n]).into_owned();
        t.tid = e.tid as i32;
    }

    pub(super) fn mapping(&mut self, ring: usize, e: &InterceptionEvent) {
        let (idx, total, n, buf) = decode_topic_name_chunk(e);
        self.mappings
            .entry((ring, e.topic_hash, e.cpu_ns as u32))
            .or_insert_with(|| TopicNameAssembly::new(total.max(1)))
            .add(idx, &buf[..n]);
    }

    /// Holds and waits of process `ring` the (lock, thread) table had no
    /// room for.
    pub(super) fn not_counted(&self, ring: usize) -> Option<u64> {
        self.lost.get(&ring).map(|l| l.0).filter(|n| *n > 0)
    }

    /// `locks.c`'s `users_lost` and `generations`, as last read.
    pub(super) fn lost(&mut self, ring: usize, e: &InterceptionEvent) {
        self.lost.insert(ring, (e.topic_hash, e.cpu_ns));
    }

    /// A `LockUser` or `LockWait` event.
    pub(super) fn count(&mut self, ring: usize, phase: Phase, e: &InterceptionEvent) {
        let serial = e.stamp_nanosec;
        let t = self.threads.entry((ring, serial)).or_default();
        t.tid = e.tid as i32;
        if e._pad[0] != 0xff {
            (t.policy, t.priority, t.nice) = (e._pad[0], e._pad[1], e._pad[2] as i8);
        }
        let u = self
            .by_lock
            .entry((ring, e.handle, e.cpu_ns as u32))
            .or_default()
            .entry(serial)
            .or_default();
        let into = if e.kind == EventKind::LockWait {
            &mut u.waits
        } else {
            &mut u.holds
        };
        let c = into.entry(phase).or_default();
        c.0 += e.stamp_sec.max(0) as u64;
        c.1 = c.1.max(e.topic_hash);
    }

    fn row(&self, member: &dyn Fn(usize) -> String, ring: usize, serial: u32, u: &Use) -> UserRow {
        let t = self
            .threads
            .get(&(ring, serial))
            .cloned()
            .unwrap_or_default();
        let (holds, hold, hold_run) = totals(&u.holds);
        let (waits, wait, wait_run) = totals(&u.waits);
        UserRow {
            member: member(ring),
            tid: t.tid,
            name: t.name.clone(),
            policy: t.policy_name(),
            priority: matches!(t.policy, 1 | 2).then_some(t.priority),
            nice: matches!(t.policy, 0 | 3).then_some(t.nice),
            holds,
            largest_hold_us: hold.map(us),
            largest_hold_run_us: us(hold_run),
            waits,
            largest_wait_us: wait.map(us),
            largest_wait_run_us: (waits > 0).then(|| us(wait_run)),
        }
    }

    /// `library`: the library of a process's lock, as its holds named it.
    pub(super) fn sharing(
        &self,
        library: &dyn Fn(usize, u64) -> Option<u8>,
        member: &dyn Fn(usize) -> String,
    ) -> Sharing {
        // A lock in shared memory is one lock in each process that maps it:
        // joined by the part of its name before the space.
        let mut groups: BTreeMap<(bool, String), Vec<LockKey>> = BTreeMap::new();
        for &key in self.by_lock.keys() {
            let shared = self
                .mappings
                .get(&key)
                .and_then(TopicNameAssembly::assembled);
            let group = match shared {
                Some(name) => (
                    true,
                    name.split_once(' ')
                        .map_or(name.clone(), |(k, _)| k.to_string()),
                ),
                None => (false, format!("{}:{:#x}:{}", key.0, key.1, key.2)),
            };
            groups.entry(group).or_default().push(key);
        }
        let shared_memory_locks = groups.keys().filter(|k| k.0).count();
        let real_time_threads = self
            .threads
            .values()
            .filter(|t| t.rank().is_some_and(|r| r >= 100))
            .count();
        let holds_of_unknown_threads = self
            .by_lock
            .iter()
            .flat_map(|(k, users)| users.iter().map(move |(s, u)| (k.0, *s, u)))
            .filter(|(ring, s, _)| {
                self.threads
                    .get(&(*ring, *s))
                    .is_none_or(|t| t.rank().is_none())
            })
            .map(|(_, _, u)| totals(&u.holds).0 + totals(&u.waits).0)
            .sum();
        let (mut taken, mut shared) = (0, Vec::new());
        for ((in_shm, _), members) in groups {
            let lib = members
                .iter()
                .filter_map(|&(r, l, _)| library(r, l))
                .max()
                .unwrap_or(0);
            if !(1..=4).contains(&lib) {
                continue;
            }
            type User<'a> = (usize, u32, &'a Use, Option<u32>);
            let users: Vec<User> = members
                .iter()
                .flat_map(|key| {
                    self.by_lock[key]
                        .iter()
                        .map(move |(serial, u)| (key.0, *serial, u))
                })
                .map(|(ring, serial, u)| {
                    let rank = self.threads.get(&(ring, serial)).and_then(Thread::rank);
                    (ring, serial, u, rank)
                })
                .collect();
            let Some(top) = users.iter().filter_map(|u| u.3).max() else {
                continue;
            };
            if top < 100 {
                continue;
            }
            taken += 1;
            if !users.iter().any(|u| u.3.is_some_and(|r| r < top)) {
                continue;
            }
            let rows = |pick: &dyn Fn(&User) -> bool| {
                let mut v: Vec<UserRow> = users
                    .iter()
                    .filter(|u| pick(u))
                    .map(|u| self.row(member, u.0, u.1, u.2))
                    .collect();
                v.sort_by(|a, b| b.largest_hold_run_us.total_cmp(&a.largest_hold_run_us));
                v
            };
            let lower = rows(&|u| u.3.is_some_and(|r| r < top));
            let highest = rows(&|u| u.3 == Some(top));
            let unknown = rows(&|u| u.3.is_none());
            let first = members[0];
            shared.push(SharedLock {
                library: super::locks::library(lib),
                lock: if in_shm {
                    self.mappings
                        .get(&first)
                        .and_then(TopicNameAssembly::assembled)
                        .unwrap_or_default()
                } else {
                    format!("{:#x}", first.1)
                },
                in_shared_memory: in_shm,
                longest_lower_hold_us: lower
                    .iter()
                    .filter_map(|r| r.largest_hold_us)
                    .max_by(f64::total_cmp),
                longest_lower_hold_run_us: lower
                    .iter()
                    .map(|r| r.largest_hold_run_us)
                    .fold(0.0, f64::max),
                longest_highest_wait_us: highest
                    .iter()
                    .filter_map(|r| r.largest_wait_us)
                    .max_by(f64::total_cmp),
                highest,
                lower,
                unknown,
            });
        }
        shared.sort_by(|a, b| {
            b.longest_highest_wait_us
                .unwrap_or(-1.0)
                .total_cmp(&a.longest_highest_wait_us.unwrap_or(-1.0))
                .then(
                    b.longest_lower_hold_us
                        .unwrap_or(-1.0)
                        .total_cmp(&a.longest_lower_hold_us.unwrap_or(-1.0)),
                )
                .then(a.lock.cmp(&b.lock))
        });
        let max = |f: &dyn Fn(&SharedLock) -> Option<f64>| {
            shared.iter().filter_map(f).max_by(f64::total_cmp)
        };
        let longest_lower_hold_us = max(&|s| s.longest_lower_hold_us);
        let longest_lower_hold_run_us = max(&|s| Some(s.longest_lower_hold_run_us));
        let longest_real_time_wait_us = max(&|s| s.longest_highest_wait_us);
        let in_shared_memory = shared.iter().filter(|s| s.in_shared_memory).count();
        let waited_for_by_real_time = shared
            .iter()
            .filter(|s| s.longest_highest_wait_us.is_some())
            .count();
        let shared_with_lower = shared.len();
        let locks_not_listed = shared_with_lower.saturating_sub(LISTED);
        shared.truncate(LISTED);
        Sharing {
            note: "Co-use, not contention: the middleware locks a real-time thread held that a \
                   thread of lower priority also held, somewhere in the run. Each thread's \
                   waits for a lock are timed too (a lock found held), but not who held it \
                   then, so a real-time thread's wait on a shared lock bounds from above \
                   what priority inheritance could shorten there; it does not show that it \
                   would. Holds and waits are the largest seen, never a bound. A thread's \
                   policy is as last read while it lived, once a second; `unknown` when it \
                   ended first. Every thread of a real-time process gets that process's \
                   priority, so a lock inside one process is shared with lower threads only \
                   where its threads differ. A lock in a shared mapping is named by its \
                   object (device, inode) and offset and joined across the processes \
                   measured; with `interception.locks_processes: real_time`, users in \
                   other processes are not seen. Semaphores and futex waits are not \
                   measured.",
            real_time_threads,
            locks_taken_by_real_time: taken,
            shared_with_lower,
            in_shared_memory,
            waited_for_by_real_time,
            shared_memory_locks,
            longest_lower_hold_us,
            longest_lower_hold_run_us,
            longest_real_time_wait_us,
            holds_of_unknown_threads,
            holds_not_counted: self.lost.values().map(|l| l.0).sum(),
            lock_generations: self.lost.values().map(|l| l.1).sum(),
            locks: shared,
            locks_not_listed,
        }
    }

    /// For the shutdown log: (locks real-time threads held, of them shared
    /// with lower, longest lower hold us, longest real-time wait us), in the
    /// steady state and graph changes.
    pub(super) fn summary(
        &self,
        library: &dyn Fn(usize, u64) -> Option<u8>,
        member: &dyn Fn(usize) -> String,
    ) -> (usize, usize, Option<f64>, Option<f64>) {
        let s = self.sharing(library, member);
        (
            s.locks_taken_by_real_time,
            s.shared_with_lower,
            s.longest_lower_hold_us,
            s.longest_real_time_wait_us,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A `LockUser` (or with `wait`, a `LockWait`) of lock `lock`, generation
    /// 0, by thread `serial` (its id the same number).
    fn user(lock: u64, serial: u32, policy: u8, priority: u8, wall: u64) -> InterceptionEvent {
        InterceptionEvent {
            kind: EventKind::LockUser,
            _pad: [policy, priority, 0],
            topic_hash: wall,
            stamp_sec: 1,
            stamp_nanosec: serial,
            handle: lock,
            monotonic_ns: 0,
            cpu_ns: 0,
            tid: serial,
            payload_bytes: 0,
        }
    }

    fn wait(lock: u64, serial: u32, policy: u8, priority: u8, wall: u64) -> InterceptionEvent {
        InterceptionEvent {
            kind: EventKind::LockWait,
            ..user(lock, serial, policy, priority, wall)
        }
    }

    fn member(ring: usize) -> String {
        format!("/p{ring}")
    }

    fn mapped(u: &mut Users, ring: usize, lock: u64, generation: u32, name: &str) {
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
                cpu_ns: generation.into(),
                tid: 0,
                payload_bytes: 0,
            };
            u.mapping(ring, &chunk);
        }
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
        assert_eq!(s.longest_real_time_wait_us, None, "nobody waited");
        let l = &s.locks[0];
        assert_eq!(l.lock, "0x1");
        assert_eq!((l.highest[0].tid, l.highest[0].priority), (10, Some(80)));
        assert_eq!((l.lower[0].tid, l.lower[0].policy), (11, "other"));
        assert_eq!(l.lower[0].holds, 2);
    }

    /// Two threads at one priority share nothing with a lower one.
    #[test]
    fn equal_priorities_share_nothing() {
        let mut u = Users::default();
        u.count(0, Phase::Steady, &user(1, 10, 1, 20, 1_000));
        u.count(1, Phase::Steady, &user(1, 20, 1, 20, 1_000));
        let s = u.sharing(&|_, _| Some(1), &member);
        assert_eq!((s.locks_taken_by_real_time, s.shared_with_lower), (2, 0));
    }

    #[test]
    fn a_real_time_threads_wait_is_kept_beside_the_lower_holds() {
        let mut u = Users::default();
        u.count(0, Phase::Steady, &user(1, 10, 1, 80, 1_000));
        u.count(0, Phase::Steady, &wait(1, 10, 1, 80, 7_000));
        u.count(0, Phase::Startup, &wait(1, 10, 1, 80, 99_000));
        u.count(0, Phase::Steady, &user(1, 11, 0, 0, 30_000));
        let s = u.sharing(&|_, _| Some(1), &member);
        assert_eq!(s.waited_for_by_real_time, 1);
        assert_eq!(s.longest_real_time_wait_us, Some(7.0));
        let top = &s.locks[0].highest[0];
        assert_eq!(top.waits, 2);
        assert_eq!(top.largest_wait_run_us, Some(99.0));
    }

    #[test]
    fn a_lock_in_shared_memory_is_joined_across_processes() {
        let mut u = Users::default();
        mapped(
            &mut u,
            0,
            0x1000,
            0,
            "00:1a:77+0x40 /dev/shm/fastrtps_port7411",
        );
        mapped(
            &mut u,
            1,
            0x2000,
            0,
            "00:1a:77+0x40 /dev/shm/fastrtps_port7411",
        );
        // The same path, another object: not joined.
        mapped(
            &mut u,
            1,
            0x3000,
            0,
            "00:1a:78+0x40 /dev/shm/fastrtps_port7411",
        );
        u.count(0, Phase::Steady, &user(0x1000, 10, 1, 90, 1_000));
        u.count(1, Phase::Steady, &user(0x2000, 20, 0, 0, 40_000));
        // Two FIFO priorities in two processes: the lower one is lower.
        u.count(1, Phase::Steady, &user(0x2000, 21, 1, 50, 5_000));
        u.count(1, Phase::Steady, &user(0x3000, 22, 0, 0, 80_000));
        let s = u.sharing(&|_, _| Some(1), &member);
        assert_eq!(s.shared_memory_locks, 2);
        assert_eq!((s.shared_with_lower, s.in_shared_memory), (1, 1));
        let l = &s.locks[0];
        assert!(l.lock.starts_with("00:1a:77+0x40 "), "{}", l.lock);
        assert_eq!(l.highest[0].member, "/p0");
        let lower: Vec<(String, i32)> = l.lower.iter().map(|r| (r.member.clone(), r.tid)).collect();
        assert_eq!(lower, [("/p1".to_string(), 20), ("/p1".to_string(), 21)]);
        assert_eq!(s.longest_lower_hold_us, Some(40.0));
    }

    /// A lock initialized again at its address is another lock.
    #[test]
    fn a_reused_address_is_another_lock() {
        let mut u = Users::default();
        u.count(0, Phase::Steady, &user(1, 10, 1, 80, 1_000));
        let mut later = user(1, 11, 0, 0, 30_000);
        later.cpu_ns = 2;
        u.count(0, Phase::Steady, &later);
        let s = u.sharing(&|_, _| Some(1), &member);
        assert_eq!((s.locks_taken_by_real_time, s.shared_with_lower), (1, 0));
    }

    /// A reused thread id is another thread: its serial differs.
    #[test]
    fn a_reused_thread_id_is_another_thread() {
        let mut u = Users::default();
        u.count(0, Phase::Steady, &user(1, 10, 1, 80, 1_000));
        let mut again = user(1, 11, 0, 0, 30_000);
        again.tid = 10;
        u.count(0, Phase::Steady, &again);
        let s = u.sharing(&|_, _| Some(1), &member);
        assert_eq!(s.shared_with_lower, 1);
        let l = &s.locks[0];
        assert_eq!((l.highest[0].tid, l.lower[0].tid), (10, 10));
        assert_eq!((l.highest[0].policy, l.lower[0].policy), ("fifo", "other"));
    }

    /// A thread that ended before its policy was read is counted, not dropped.
    #[test]
    fn a_thread_never_read_is_counted_as_unknown() {
        let mut u = Users::default();
        u.count(0, Phase::Steady, &user(1, 10, 1, 80, 1_000));
        u.count(0, Phase::Steady, &user(1, 11, 0xff, 0, 9_000));
        let s = u.sharing(&|_, _| Some(1), &member);
        assert_eq!((s.locks_taken_by_real_time, s.shared_with_lower), (1, 0));
        assert_eq!(s.holds_of_unknown_threads, 1);
        // A policy read earlier is kept after the thread ends.
        u.count(0, Phase::Steady, &user(1, 12, 0, 0, 3_000));
        u.count(0, Phase::Steady, &user(1, 12, 0xff, 0, 3_000));
        let s = u.sharing(&|_, _| Some(1), &member);
        assert_eq!(s.shared_with_lower, 1);
        let l = &s.locks[0];
        assert_eq!(l.lower[0].tid, 12);
        assert_eq!(l.lower[0].holds, 2);
        assert_eq!(l.unknown[0].policy, "unknown");
    }

    #[test]
    fn what_the_table_had_no_room_for_is_reported() {
        let mut u = Users::default();
        let lost = |n: u64, g: u64| InterceptionEvent {
            kind: EventKind::LockHolds,
            _pad: [0, 0, 2],
            topic_hash: n,
            cpu_ns: g,
            ..user(0, 0, 0, 0, 0)
        };
        u.lost(0, &lost(5, 1));
        u.lost(0, &lost(7, 2));
        u.lost(1, &lost(3, 0));
        let s = u.sharing(&|_, _| Some(1), &member);
        assert_eq!((s.holds_not_counted, s.lock_generations), (10, 2));
    }
}
