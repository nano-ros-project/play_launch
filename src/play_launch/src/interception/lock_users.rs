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
    /// The policy as last read in each phase.
    by_phase: BTreeMap<Phase, (u8, u8, i8)>,
    /// When it was first seen alive (its name was sent).
    seen_ns: Option<u64>,
    /// When it was last seen alive, once it ended; `None` while it lives.
    ended_alive_ns: Option<u64>,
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
            by_phase: BTreeMap::new(),
            seen_ns: None,
            ended_alive_ns: None,
        }
    }
}

impl Thread {
    /// Higher runs first: a deadline thread, then real-time priorities, then
    /// every other policy alike. `None`: its policy was never read (it ended
    /// before the first reading).
    fn rank(&self) -> Option<u32> {
        rank_of(self.policy, self.priority)
    }

    /// Its rank as last read in `phase`; `None` if it was not read there.
    fn rank_in(&self, phase: Phase) -> Option<u32> {
        self.by_phase.get(&phase).and_then(|p| rank_of(p.0, p.1))
    }

    fn read(&mut self, phase: Phase, e: &InterceptionEvent) {
        if e._pad[0] != 0xff {
            (self.policy, self.priority, self.nice) = (e._pad[0], e._pad[1], e._pad[2] as i8);
            self.by_phase
                .insert(phase, (e._pad[0], e._pad[1], e._pad[2] as i8));
        }
    }

    /// Whether this thread is known to have lived from before `start` to
    /// after `end`, so that its id meant it alone in its namespace then.
    fn lived(&self, start: u64, end: u64) -> bool {
        self.seen_ns.is_some_and(|s| s <= start) && self.ended_alive_ns.is_none_or(|a| a >= end)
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

fn rank_of(policy: u8, priority: u8) -> Option<u32> {
    match policy {
        6 => Some(1000),
        1 | 2 => Some(100 + u32::from(priority)),
        0 | 3 | 5 => Some(0),
        _ => None,
    }
}

/// Waits of one thread for one lock by one holder, in one phase: their
/// count, the longest, and the span they fell in (monotonic ns).
#[derive(Debug, Clone, Copy)]
struct HolderWaits {
    n: u64,
    longest: u64,
    start: u64,
    end: u64,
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

/// (ring, lock address, generation's low 16 bits, waiter serial, holder id)
type HolderKey = (usize, u64, u32, u32, i32);

#[derive(Debug, Default)]
pub(super) struct Users {
    by_lock: HashMap<LockKey, BTreeMap<u32, Use>>,
    /// (ring, thread serial)
    threads: HashMap<(usize, u32), Thread>,
    mappings: HashMap<LockKey, TopicNameAssembly>,
    /// Per ring: holds and waits the table had no room for, and the inits and
    /// destroys of a held lock, as last read (both count from the start).
    lost: HashMap<usize, (u64, u64)>,
    /// (ring, lock, generation's low 16 bits, waiter serial, holder id as
    /// read in the waiter's pid namespace): waits per phase (option 4).
    holders: HashMap<HolderKey, BTreeMap<Phase, HolderWaits>>,
    /// Per ring: its pid namespace (inode), from `ThreadName`.
    namespaces: HashMap<usize, u64>,
    /// Per ring: whether its holders can be read (the self-test passed).
    readable: HashMap<usize, bool>,
}

/// Why a wait's holder is not known.
const NOT_READ: &str = "not read";
const NOT_MEASURED: &str = "not a measured thread of the waiter's pid namespace";
const AMBIGUOUS: &str = "more than one measured thread with its id";
const MIXED: &str = "the lock is shared with a process in another or an unread pid namespace";
const NOT_LIVED: &str = "the thread with its id was not known to live through the wait";
const NO_POLICY: &str = "the holder's policy was not read in that phase";

#[derive(Debug, Serialize)]
struct ThreadRef {
    member: String,
    tid: i32,
    name: String,
    policy: &'static str,
    #[serde(skip_serializing_if = "Option::is_none")]
    priority: Option<u8>,
}

#[derive(Debug, Default, Serialize)]
struct WaitClass {
    /// Waits in the steady state and graph changes.
    waits: u64,
    longest_us: Option<f64>,
    /// Over the whole run.
    waits_run: u64,
    longest_run_us: Option<f64>,
}

impl WaitClass {
    fn add(&mut self, phase: Phase, w: &HolderWaits) {
        if counted(phase) {
            self.waits += w.n;
            self.longest_us = Some(self.longest_us.unwrap_or(0.0).max(us(w.longest)));
        }
        self.waits_run += w.n;
        if w.n > 0 {
            self.longest_run_us = Some(self.longest_run_us.unwrap_or(0.0).max(us(w.longest)));
        }
    }
}

#[derive(Debug, Serialize)]
struct WaitRow {
    library: &'static str,
    lock: String,
    waiter: ThreadRef,
    holder: ThreadRef,
    waits: u64,
    longest_us: Option<f64>,
    longest_run_us: f64,
}

#[derive(Debug, Default, Serialize)]
pub(super) struct Waits {
    note: &'static str,
    /// Processes whose holders cannot be read: their load-time self-test of
    /// glibc's lock layout failed, so every holder there reads unknown.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    holder_unreadable_in: Vec<String>,
    /// A real-time thread's waits for a middleware lock, by who held it:
    /// a thread of lower priority, one of the same or higher, or unknown.
    on_lower: WaitClass,
    on_equal_or_higher: WaitClass,
    holder_unknown: WaitClass,
    /// The unknown ones in the steady state and graph changes, by reason.
    holder_unknown_why: BTreeMap<&'static str, u64>,
    /// Waits of threads whose policy was not read in that phase, so not
    /// known to be real-time: (steady and graph changes, whole run).
    waiter_policy_unknown: (u64, u64),
    /// The waits on a lower holder, longest first in the steady state and
    /// graph changes (20 at most).
    longest_on_lower: Vec<WaitRow>,
}

/// What the `single_level_locks` premise reads of one process (#124 B),
/// over the steady state and graph changes.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Levels {
    /// The levels its threads held a middleware lock at, each with those
    /// threads ("name (tid)"); `None`: a thread whose policy was not read in
    /// a phase it held one in.
    pub levels: BTreeMap<Option<String>, Vec<String>>,
    /// The locks it held that lie in memory shared with other processes.
    pub shared: Vec<String>,
    /// Its threads' waits for a middleware lock whose holder was another
    /// process's thread or ran at another level than the waiter.
    pub waits_elsewhere: Vec<String>,
    /// Its threads' waits whose holder, or the level of either, is not known,
    /// by reason.
    pub waits_unknown: BTreeMap<&'static str, u64>,
    /// The ids of its threads that took or waited for a middleware lock, by
    /// which the audit's process is found.
    pub tids: std::collections::BTreeSet<i32>,
}

fn level_text(policy: u8, priority: u8) -> Option<String> {
    match policy {
        1 => Some(format!("fifo {priority}")),
        2 => Some(format!("rr {priority}")),
        6 => Some("deadline".into()),
        0 | 3 | 5 => Some("not real-time".into()),
        _ => None,
    }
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
    /// Who held the locks real-time threads waited for (option 4).
    real_time_waits: Waits,
}

/// What the shutdown log says of `sharing`, in the steady state and graph
/// changes.
pub(super) struct Summary {
    /// Middleware locks real-time threads held, and those a lower thread held.
    pub taken: usize,
    pub shared: usize,
    pub longest_lower_hold_us: Option<f64>,
    /// The longest wait of a real-time thread for a shared lock.
    pub longest_wait_us: Option<f64>,
    /// Waits of a real-time thread on a lower-priority holder, the longest.
    pub on_lower: u64,
    pub on_lower_longest_us: Option<f64>,
}

/// A lock's group: (in shared memory, its name), and its (ring, lock,
/// generation) in each process.
type Group<'a> = (&'a (bool, String), &'a Vec<LockKey>);

impl Users {
    pub(super) fn name(&mut self, ring: usize, e: &InterceptionEvent) {
        debug_assert_eq!(e.kind, EventKind::ThreadName);
        let mut b = [0u8; 16];
        b[..8].copy_from_slice(&e.topic_hash.to_ne_bytes());
        b[8..].copy_from_slice(&e.handle.to_ne_bytes());
        let n = b.iter().position(|c| *c == 0).unwrap_or(16);
        let t = self.threads.entry((ring, e.stamp_nanosec)).or_default();
        if e._pad[0] == 1 {
            // Its end, dated when it was last seen alive.
            t.ended_alive_ns = Some(e.monotonic_ns);
            return;
        }
        t.name = String::from_utf8_lossy(&b[..n]).into_owned();
        t.tid = e.tid as i32;
        if e.monotonic_ns != 0 {
            t.seen_ns = Some(t.seen_ns.map_or(e.monotonic_ns, |s| s.min(e.monotonic_ns)));
        }
        if e.cpu_ns != 0 {
            self.namespaces.insert(ring, e.cpu_ns);
        }
    }

    /// A `LockHolder` event: waits of one thread for a lock, by its holder.
    pub(super) fn holder(&mut self, ring: usize, phase: Phase, e: &InterceptionEvent) {
        let t = self.threads.entry((ring, e.stamp_nanosec)).or_default();
        if t.tid == 0 {
            t.tid = e.payload_bytes as i32;
        }
        t.read(phase, e);
        // The waits ended within the round read (about a second), the
        // longest began its length before that.
        let (end, start) = (
            e.monotonic_ns,
            e.monotonic_ns.saturating_sub(1_000_000_000 + e.topic_hash),
        );
        let n = e.stamp_sec.max(0) as u64;
        self.holders
            .entry((
                ring,
                e.handle,
                e.cpu_ns as u32 & 0xffff,
                e.stamp_nanosec,
                e.tid as i32,
            ))
            .or_default()
            .entry(phase)
            .and_modify(|w| {
                w.n += n;
                w.longest = w.longest.max(e.topic_hash);
                w.start = w.start.min(start);
                w.end = w.end.max(end);
            })
            .or_insert(HolderWaits {
                n,
                longest: e.topic_hash,
                start,
                end,
            });
    }

    fn thread_ref(&self, member: &dyn Fn(usize) -> String, ring: usize, serial: u32) -> ThreadRef {
        let t = self
            .threads
            .get(&(ring, serial))
            .cloned()
            .unwrap_or_default();
        ThreadRef {
            member: member(ring),
            tid: t.tid,
            name: t.name.clone(),
            policy: t.policy_name(),
            priority: matches!(t.policy, 1 | 2).then_some(t.priority),
        }
    }

    /// The measured thread that held a lock of `members` when a thread of
    /// `ring` read `holder` from it, in the span of `w`. A thread id means
    /// one living thread only within one pid namespace, so: every process
    /// that took the lock must be in the waiter's namespace (else an id read
    /// could be another namespace's thread, measured or not), and the thread
    /// must have taken the lock and be known to live through the span (else
    /// the id could have been reused). An id that no such thread has is a
    /// process's that is not measured.
    fn resolve(
        &self,
        members: &[LockKey],
        ring: usize,
        holder: i32,
        w: &HolderWaits,
    ) -> Result<(usize, u32), &'static str> {
        if holder == 0 {
            return Err(NOT_READ);
        }
        let Some(ns) = self.namespaces.get(&ring).filter(|n| **n != 0) else {
            return Err(MIXED);
        };
        if members
            .iter()
            .any(|k| self.namespaces.get(&k.0) != Some(ns))
        {
            return Err(MIXED);
        }
        let mut found: Vec<(usize, u32)> = members
            .iter()
            .flat_map(|k| self.by_lock[k].keys().map(move |s| (k.0, *s)))
            .filter(|(r, s)| self.threads.get(&(*r, *s)).is_some_and(|t| t.tid == holder))
            .collect();
        found.sort_unstable();
        found.dedup();
        let lived: Vec<_> = found
            .iter()
            .copied()
            .filter(|k| self.threads[k].lived(w.start, w.end))
            .collect();
        match (lived.as_slice(), found.len()) {
            ([one], _) => Ok(*one),
            ([], 0) => Err(NOT_MEASURED),
            ([], _) => Err(NOT_LIVED),
            _ => Err(AMBIGUOUS),
        }
    }

    fn waits(
        &self,
        groups: &BTreeMap<(bool, String), Vec<LockKey>>,
        library: &dyn Fn(usize, u64) -> Option<u8>,
        member: &dyn Fn(usize) -> String,
    ) -> Waits {
        let mut group_of: HashMap<(usize, u64, u32), Group> = HashMap::new();
        for (g, members) in groups {
            for k in members {
                group_of.insert((k.0, k.1, k.2 & 0xffff), (g, members));
            }
        }
        let mut out = Waits {
            note: "Each wait of a real-time thread for a middleware lock, by the thread found \
                   holding it: when a try to take the lock fails, the holder's thread id is read \
                   from the lock (a layout glibc's self-test confirmed in each process) before \
                   waiting. That holder is the one found then; it can let go, and another take \
                   the lock, before the waiter takes it, so a class says who held the lock when \
                   the wait began, not who the whole wait was for. An id is taken for a \
                   measured thread only when every process that took the lock is in the \
                   waiter's pid namespace, and exactly one thread there that took the lock had \
                   that id and was known to live through the wait; otherwise the holder is \
                   unknown, with the reason. A process outside the measurement that maps the \
                   same shared memory from another namespace cannot be seen: on a host where one \
                   does, its holders could be taken for a local thread with the same id. Both \
                   threads are ranked by the policy read in the phase of the wait, as it was at \
                   the end of a round of about a second.",
            holder_unreadable_in: self
                .readable
                .iter()
                .filter(|(_, ok)| !**ok)
                .map(|(r, _)| member(*r))
                .collect(),
            ..Default::default()
        };
        out.holder_unreadable_in.sort();
        let mut rows: BTreeMap<HolderKey, WaitRow> = BTreeMap::new();
        for (&(ring, lock, low, serial, holder), per) in &self.holders {
            let Some(&(g, members)) = group_of.get(&(ring, lock, low)) else {
                continue;
            };
            let lib = members
                .iter()
                .filter_map(|&(r, l, _)| library(r, l))
                .max()
                .unwrap_or(0);
            if !(1..=4).contains(&lib) {
                continue;
            }
            let Some(waiter_thread) = self.threads.get(&(ring, serial)) else {
                continue;
            };
            for (&phase, w) in per {
                let Some(waiter) = waiter_thread.rank_in(phase) else {
                    if counted(phase) {
                        out.waiter_policy_unknown.0 += w.n;
                    }
                    out.waiter_policy_unknown.1 += w.n;
                    continue;
                };
                if waiter < 100 {
                    continue;
                }
                let why = match self.resolve(members, ring, holder, w) {
                    Err(why) => Some(why),
                    Ok((hr, hs)) => match self.threads[&(hr, hs)].rank_in(phase) {
                        None => Some(NO_POLICY),
                        Some(r) if r < waiter => {
                            out.on_lower.add(phase, w);
                            let row = rows
                                .entry((ring, lock, low, serial, holder))
                                .or_insert_with(|| WaitRow {
                                    library: super::locks::library(lib),
                                    lock: if g.0 {
                                        self.mappings
                                            .get(&members[0])
                                            .and_then(TopicNameAssembly::assembled)
                                            .unwrap_or_default()
                                    } else {
                                        format!("{lock:#x}")
                                    },
                                    waiter: self.thread_ref(member, ring, serial),
                                    holder: self.thread_ref(member, hr, hs),
                                    waits: 0,
                                    longest_us: None,
                                    longest_run_us: 0.0,
                                });
                            row.waits += w.n;
                            if counted(phase) {
                                row.longest_us =
                                    Some(row.longest_us.unwrap_or(0.0).max(us(w.longest)));
                            }
                            row.longest_run_us = row.longest_run_us.max(us(w.longest));
                            None
                        }
                        Some(_) => {
                            out.on_equal_or_higher.add(phase, w);
                            None
                        }
                    },
                };
                if let Some(why) = why {
                    out.holder_unknown.add(phase, w);
                    if counted(phase) {
                        *out.holder_unknown_why.entry(why).or_default() += w.n;
                    }
                }
            }
        }
        let mut rows: Vec<WaitRow> = rows.into_values().collect();
        rows.sort_by(|a, b| {
            b.longest_us
                .unwrap_or(-1.0)
                .total_cmp(&a.longest_us.unwrap_or(-1.0))
                .then(b.longest_run_us.total_cmp(&a.longest_run_us))
        });
        rows.truncate(20);
        out.longest_on_lower = rows;
        out
    }

    pub(super) fn mapping(&mut self, ring: usize, e: &InterceptionEvent) {
        let (idx, total, n, buf) = decode_topic_name_chunk(e);
        self.mappings
            .entry((ring, e.topic_hash, e.cpu_ns as u32))
            .or_insert_with(|| TopicNameAssembly::new(total.max(1)))
            .add(idx, &buf[..n]);
    }

    /// What `single_level_locks` reads of process `ring` (#124 B).
    pub(super) fn levels(&self, ring: usize) -> Levels {
        let mut out = Levels::default();
        let level_in = |serial: u32, phase: Phase| -> Option<String> {
            let t = self.threads.get(&(ring, serial))?;
            let p = t.by_phase.get(&phase)?;
            level_text(p.0, p.1)
        };
        let name = |serial: u32| {
            let t = self
                .threads
                .get(&(ring, serial))
                .cloned()
                .unwrap_or_default();
            format!("{} ({})", t.name, t.tid)
        };
        for (key, by_thread) in self.by_lock.iter().filter(|(k, _)| k.0 == ring) {
            let mut held = false;
            for (serial, u) in by_thread {
                for phase in u
                    .holds
                    .iter()
                    .filter(|(p, c)| counted(**p) && c.0 > 0)
                    .map(|(p, _)| *p)
                {
                    held = true;
                    let threads = out.levels.entry(level_in(*serial, phase)).or_default();
                    let n = name(*serial);
                    if !threads.contains(&n) {
                        threads.push(n);
                    }
                }
            }
            if held && let Some(m) = self.mappings.get(key) {
                let text = m.assembled().unwrap_or_else(|| "a shared mapping".into());
                if !out.shared.contains(&text) {
                    out.shared.push(text);
                }
            }
        }
        for (key, by_phase) in self.holders.iter().filter(|(k, _)| k.0 == ring) {
            let &(_, lock, generation, waiter, holder) = key;
            let members: Vec<LockKey> = self
                .by_lock
                .keys()
                .filter(|k| k.0 == ring && k.1 == lock && k.2 & 0xffff == generation)
                .copied()
                .collect();
            for (phase, w) in by_phase.iter().filter(|(p, w)| counted(**p) && w.n > 0) {
                let mut unknown = |why: &'static str| {
                    *out.waits_unknown.entry(why).or_default() += w.n;
                };
                let held_by = match self.resolve(&members, ring, holder, w) {
                    Ok(k) => k,
                    Err(why) => {
                        unknown(why);
                        continue;
                    }
                };
                let (Some(mine), Some(theirs)) =
                    (level_in(waiter, *phase), level_in(held_by.1, *phase))
                else {
                    unknown(NO_POLICY);
                    continue;
                };
                if held_by.0 != ring || mine != theirs {
                    out.waits_elsewhere.push(format!(
                        "{} at {mine} waited {} time(s) for {} at {theirs}",
                        name(waiter),
                        w.n,
                        if held_by.0 == ring {
                            name(held_by.1)
                        } else {
                            "a thread of another process".to_string()
                        }
                    ));
                }
            }
        }
        out.tids = self
            .threads
            .iter()
            .filter(|((r, _), t)| *r == ring && t.tid != 0)
            .map(|(_, t)| t.tid)
            .collect();
        out.shared.sort();
        out.waits_elsewhere.sort();
        out
    }

    /// Holds and waits of process `ring` the (lock, thread) table had no
    /// room for.
    pub(super) fn not_counted(&self, ring: usize) -> Option<u64> {
        self.lost.get(&ring).map(|l| l.0).filter(|n| *n > 0)
    }

    /// `locks.c`'s `users_lost` and `generations`, as last read, and
    /// whether the holder of a lock can be read there.
    pub(super) fn lost(&mut self, ring: usize, e: &InterceptionEvent) {
        self.lost.insert(ring, (e.topic_hash, e.cpu_ns));
        self.readable.insert(ring, e.stamp_sec == 1);
    }

    /// A `LockUser` or `LockWait` event.
    pub(super) fn count(&mut self, ring: usize, phase: Phase, e: &InterceptionEvent) {
        let serial = e.stamp_nanosec;
        let t = self.threads.entry((ring, serial)).or_default();
        if t.tid == 0 {
            t.tid = e.tid as i32;
        }
        t.read(phase, e);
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
        let real_time_waits = self.waits(&groups, library, member);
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
            real_time_waits,
        }
    }

    /// For the shutdown log.
    pub(super) fn summary(
        &self,
        library: &dyn Fn(usize, u64) -> Option<u8>,
        member: &dyn Fn(usize) -> String,
    ) -> Summary {
        let s = self.sharing(library, member);
        Summary {
            taken: s.locks_taken_by_real_time,
            shared: s.shared_with_lower,
            longest_lower_hold_us: s.longest_lower_hold_us,
            longest_wait_us: s.longest_real_time_wait_us,
            on_lower: s.real_time_waits.on_lower.waits,
            on_lower_longest_us: s.real_time_waits.on_lower.longest_us,
        }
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
            recv_ns: 0,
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
                recv_ns: 0,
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

    /// Names thread `serial` of `ring` (id `tid`, pid namespace `ns`), seen
    /// alive from the start.
    fn named(u: &mut Users, ring: usize, serial: u32, tid: i32, ns: u64) {
        let mut b = [0u8; 16];
        b[..1].copy_from_slice(b"t");
        u.name(
            ring,
            &InterceptionEvent {
                kind: EventKind::ThreadName,
                _pad: [0; 3],
                topic_hash: u64::from_ne_bytes(b[..8].try_into().unwrap()),
                handle: 0,
                cpu_ns: ns,
                stamp_sec: 0,
                stamp_nanosec: serial,
                monotonic_ns: 1,
                tid: tid as u32,
                payload_bytes: 0,
                recv_ns: 0,
            },
        );
    }

    /// Thread `serial` of `ring` ended, last seen alive at `alive_ns`.
    fn ended(u: &mut Users, ring: usize, serial: u32, tid: i32, alive_ns: u64) {
        u.name(
            ring,
            &InterceptionEvent {
                kind: EventKind::ThreadName,
                _pad: [1, 0, 0],
                monotonic_ns: alive_ns,
                tid: tid as u32,
                ..user(0, serial, 0, 0, 0)
            },
        );
    }

    /// Thread `serial` (id `serial` + 1000) waited for lock `lock`, held by
    /// thread id `holder`, in the round read at `at_ns`.
    fn held_by(
        lock: u64,
        serial: u32,
        (policy, prio): (u8, u8),
        holder: i32,
        wall: u64,
        at_ns: u64,
    ) -> InterceptionEvent {
        InterceptionEvent {
            kind: EventKind::LockHolder,
            tid: holder as u32,
            payload_bytes: serial + 1000,
            monotonic_ns: at_ns,
            ..user(lock, serial, policy, prio, wall)
        }
    }

    const S: u64 = 1_000_000_000;

    /// #124 B: the levels a process's threads held its middleware locks at,
    /// its locks in shared memory, and its waits on a holder elsewhere, over
    /// the steady state and graph changes only.
    #[test]
    fn a_processs_levels_are_read_from_its_holds_and_waits() {
        let mut u = Users::default();
        for (serial, tid) in [(1, 1001), (2, 1002), (3, 1003)] {
            named(&mut u, 0, serial, tid, 77);
        }
        // One level: two threads at FIFO 50, and a startup hold at OTHER
        // that does not count.
        u.count(0, Phase::Steady, &user(0x10, 1, 1, 50, 1_000));
        u.count(0, Phase::GraphChange, &user(0x10, 2, 1, 50, 1_000));
        u.count(0, Phase::Startup, &user(0x10, 3, 0, 0, 1_000));
        let l = u.levels(0);
        assert_eq!(l.levels.len(), 1, "{l:?}");
        assert_eq!(
            l.levels[&Some("fifo 50".to_string())],
            ["t (1001)", "t (1002)"]
        );
        assert!(l.shared.is_empty() && l.waits_elsewhere.is_empty() && l.waits_unknown.is_empty());
        // A third thread holds in the steady state at FIFO 60, and the FIFO
        // 50 one waits for it there; a lock in shared memory.
        u.count(0, Phase::Steady, &user(0x10, 3, 1, 60, 1_000));
        u.holder(
            0,
            Phase::Steady,
            &held_by(0x10, 1, (1, 50), 1003, 2_000, 2 * S),
        );
        mapped(&mut u, 0, 0x20, 0, "00:1a:7+0x40 /dev/shm/fastrtps_port1");
        u.count(0, Phase::Steady, &user(0x20, 1, 1, 50, 1_000));
        // A wait whose holder was not read.
        u.holder(
            0,
            Phase::Steady,
            &held_by(0x10, 2, (1, 50), 0, 2_000, 2 * S),
        );
        let l = u.levels(0);
        assert_eq!(l.levels.len(), 2, "{l:?}");
        assert_eq!(l.levels[&Some("fifo 60".to_string())], ["t (1003)"]);
        assert_eq!(l.shared, ["00:1a:7+0x40 /dev/shm/fastrtps_port1"]);
        assert_eq!(
            l.waits_elsewhere,
            ["t (1001) at fifo 50 waited 1 time(s) for t (1003) at fifo 60"]
        );
        assert_eq!(l.waits_unknown[NOT_READ], 1);
        // Another process's are its own.
        assert_eq!(u.levels(1), Levels::default());
    }

    /// Option 4: each real-time wait by the thread found holding the lock. A
    /// holder is a measured thread of the waiter's namespace that took the
    /// same lock and lived through the wait; anything else is unknown, never
    /// a thread that happens to share its id.
    #[test]
    fn a_real_time_wait_is_counted_by_its_holder() {
        let mut u = Users::default();
        let port = "00:1a:7+0x40 /dev/shm/fastrtps_port1";
        let lock = 0x1000;
        mapped(&mut u, 0, lock, 0, port);
        mapped(&mut u, 1, 0x2000, 0, port);
        // Ring 0: the waiter (serial 1, id 1001) at FIFO 50, and serial 5
        // (id 1005), whose policy is never read. Ring 1, same namespace:
        // ids 2001 (other), 2002 (FIFO 60), 2003 (FIFO 50, the waiter's
        // own priority) and 2004 (other), which ended at 5 s.
        named(&mut u, 0, 1, 1001, 77);
        named(&mut u, 0, 5, 1005, 77);
        for (serial, tid) in [(1, 2001), (2, 2002), (3, 2003), (4, 2004)] {
            named(&mut u, 1, serial, tid, 77);
        }
        ended(&mut u, 1, 4, 2004, 5 * S);
        u.count(0, Phase::Steady, &user(lock, 1, 1, 50, 1_000));
        u.count(1, Phase::Startup, &user(0x2000, 1, 0, 0, 30_000));
        u.count(1, Phase::Steady, &user(0x2000, 1, 0, 0, 30_000));
        u.count(1, Phase::Steady, &user(0x2000, 2, 1, 60, 3_000));
        u.count(1, Phase::Steady, &user(0x2000, 3, 1, 50, 3_000));
        u.count(1, Phase::Steady, &user(0x2000, 4, 0, 0, 3_000));
        for (holder, wall) in [
            (2001, 40_000),
            (2002, 5_000),
            (2003, 4_000),
            (0, 1_000),
            (4242, 2_000),
            (2004, 3_000),
        ] {
            u.holder(
                0,
                Phase::Steady,
                &held_by(lock, 1, (1, 50), holder, wall, 10 * S),
            );
        }
        u.holder(
            0,
            Phase::Startup,
            &held_by(lock, 1, (1, 50), 2001, 90_000, 3 * S),
        );
        u.holder(
            0,
            Phase::Steady,
            &held_by(lock, 5, (0xff, 0), 2001, 7_000, 10 * S),
        );
        let w = u.sharing(&|_, _| Some(1), &member).real_time_waits;
        assert_eq!((w.on_lower.waits, w.on_lower.waits_run), (1, 2));
        assert_eq!(w.on_lower.longest_us, Some(40.0));
        assert_eq!(w.on_lower.longest_run_us, Some(90.0));
        // A holder at the waiter's own priority is not lower.
        assert_eq!(w.on_equal_or_higher.waits, 2);
        assert_eq!(w.holder_unknown.waits, 3);
        assert_eq!(w.holder_unknown_why[NOT_READ], 1);
        assert_eq!(w.holder_unknown_why[NOT_MEASURED], 1);
        assert_eq!(w.holder_unknown_why[NOT_LIVED], 1);
        assert_eq!(w.waiter_policy_unknown, (1, 1));
        let row = &w.longest_on_lower[0];
        assert_eq!((row.waiter.tid, row.holder.tid), (1001, 2001));
        assert_eq!(
            (row.holder.member.as_str(), row.holder.policy),
            ("/p1", "other")
        );

        // A process in another namespace takes the lock too: an id read
        // could be its thread's, so no holder of the lock is known.
        mapped(&mut u, 2, 0x3000, 0, port);
        named(&mut u, 2, 1, 2001, 99);
        u.count(2, Phase::Steady, &user(0x3000, 1, 0, 0, 3_000));
        let w = u.sharing(&|_, _| Some(1), &member).real_time_waits;
        assert_eq!(w.on_lower.waits + w.on_equal_or_higher.waits, 0);
        assert_eq!(w.holder_unknown_why[MIXED], 5);
        assert_eq!(w.holder_unknown_why[NOT_READ], 1);

        // In the same namespace, two threads with the id: ambiguous.
        named(&mut u, 2, 1, 2001, 77);
        let w = u.sharing(&|_, _| Some(1), &member).real_time_waits;
        assert_eq!(w.on_lower.waits, 0);
        assert_eq!(w.holder_unknown_why[AMBIGUOUS], 1);
    }

    /// Option 4: a thread is ranked by the policy read in the phase of the
    /// wait, not by its last: promoted after startup, a waiter's startup
    /// waits are not real-time ones.
    #[test]
    fn a_wait_is_ranked_by_the_policy_of_its_phase() {
        let mut u = Users::default();
        let port = "00:1a:7+0x40 /dev/shm/fastrtps_port1";
        mapped(&mut u, 0, 0x1000, 0, port);
        mapped(&mut u, 1, 0x2000, 0, port);
        named(&mut u, 0, 1, 1001, 77);
        named(&mut u, 1, 1, 2001, 77);
        u.count(0, Phase::Steady, &user(0x1000, 1, 1, 50, 1_000));
        u.count(1, Phase::Startup, &user(0x2000, 1, 0, 0, 3_000));
        u.count(1, Phase::Steady, &user(0x2000, 1, 0, 0, 3_000));
        u.holder(
            0,
            Phase::Startup,
            &held_by(0x1000, 1, (0, 0), 2001, 9_000, 3 * S),
        );
        u.holder(
            0,
            Phase::Steady,
            &held_by(0x1000, 1, (1, 50), 2001, 4_000, 10 * S),
        );
        let w = u.sharing(&|_, _| Some(1), &member).real_time_waits;
        assert_eq!((w.on_lower.waits, w.on_lower.waits_run), (1, 1));
        assert_eq!(w.on_lower.longest_run_us, Some(4.0));
    }

    #[test]
    fn a_process_whose_holders_cannot_be_read_is_named() {
        let mut u = Users::default();
        let lost = |readable: i32| InterceptionEvent {
            kind: EventKind::LockHolds,
            _pad: [0, 0, 2],
            stamp_sec: readable,
            ..user(0, 0, 0, 0, 0)
        };
        u.lost(0, &lost(1));
        u.lost(1, &lost(0));
        let w = u.sharing(&|_, _| Some(1), &member).real_time_waits;
        assert_eq!(w.holder_unreadable_in, ["/p1"]);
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
