//! A middleware measurement run (#628, ros-contract #171): the jobs of the
//! real-time processes' threads, as the CPU watch's system-call programs saw
//! them, written to `middleware_jobs.json` at every reading.
//!
//! The file holds what was observed and nothing decided: each thread's system
//! calls, and for each call that can end a job (a blocking receive, a timed
//! sleep, a wait) the jobs that call would cut, with their CPU time. Which
//! call ends a thread's jobs, and whether the thread is a task at all, is
//! decided by `play_launch measure` (`classify`), from those calls alone,
//! never from a thread's or a topic's name. The thread's name is recorded
//! only as the `match` a platform file would find it by.
//!
//! The programs run on every system call of the host, and they slow the
//! threads they measure, so a run attaches them only when asked
//! (`realtime.measure_middleware`, `--measure-middleware`), and every figure
//! here was taken under them. Measured costs: `docs/design/middleware-locks.md`,
//! section 4.2.

use serde::{Deserialize, Serialize};
use std::{
    collections::{BTreeMap, BTreeSet, HashMap},
    path::Path,
};

use super::cpu_watch::protocol::{Cut, Jobs};

pub const FILE_NAME: &str = "middleware_jobs.json";

/// What the system-call programs added on host 118 (AMD Threadripper 7960X,
/// 6.8, not PREEMPT_RT), 2027-01-01, medians of 15 rounds: per system call
/// of a measured thread (146 ns), and per context switch of one (264 ns: a
/// switch of the bench's measured thread took 556 ns more than with no
/// program, and each follows one write and one read, 2 x 146 ns). Another
/// host's are other figures; they are printed with the host they came from,
/// as an estimate of the probe's share (docs/design/middleware-locks.md 4.2).
pub const PROBE_NS_PER_CALL_HOST118: u64 = 146;
pub const PROBE_NS_PER_SWITCH_HOST118: u64 = 264;

/// The file.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Snapshot {
    pub note: String,
    /// The run directory's name, and the host it ran on.
    pub run: String,
    pub host: Host,
    /// When this reading was taken, `CLOCK_MONOTONIC` ns, and when the
    /// measurement began.
    pub read_ns: u64,
    pub since_ns: u64,
    /// Events of threads that found no free place and were not measured:
    /// above 0, not every thread is listed.
    pub clashes: u64,
    /// Where each thread's futex wakers come from (#684): the kernel
    /// function that takes a waiter off its futex (`futex_wake_mark`,
    /// `mark_wake_futex`), or `sched_waking`, which misses a waiter that
    /// noticed its wake before it slept (counted as `woken_unseen`).
    #[serde(default)]
    pub waker_source: String,
    pub processes: Vec<Process>,
}

#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Host {
    pub name: String,
    pub kernel: String,
    pub machine: String,
}

/// One real-time process.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Process {
    pub pid: u32,
    /// As the scheduling audit names it.
    pub member: String,
    /// `RMW_IMPLEMENTATION` in its environment; `None` where unset (the
    /// distribution's default).
    pub rmw: Option<String>,
    /// `ROS_DOMAIN_ID` in its environment, else 0, for the RTPS port mapping.
    pub domain: u32,
    /// The lock census's facts for this process, joined by thread id; `None`
    /// without `interception.locks`, or before the census listed it.
    pub census: Option<Census>,
    pub threads: Vec<Thread>,
}

/// What the lock census saw of one process (`interception/locks.json`),
/// found by its threads' ids.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Census {
    /// The census's name for it, which `premises.json` is keyed by.
    pub member: String,
    /// Its threads that took or waited for a middleware lock.
    pub takers: BTreeSet<i32>,
}

/// One thread.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Thread {
    pub tid: u32,
    /// `comm` as the kernel has it at the reading.
    pub comm: String,
    pub calls: u64,
    pub other_calls: u64,
    pub cpu_ns: u64,
    /// The sockets its receives returned messages on.
    pub received: Vec<Received>,
    /// Messages on sockets past the four the programs keep.
    pub received_elsewhere: u64,
    /// Who woke its futex waits that returned 0 (#684), most first; a wait
    /// that timed out or failed had no waker and is not counted here.
    #[serde(default)]
    pub wakers: Vec<WakerOf>,
    /// Wakes by wakers past the eight the programs keep.
    #[serde(default)]
    pub wakers_elsewhere: u64,
    /// Returns of 0 no wakeup was seen for.
    #[serde(default)]
    pub woken_unseen: u64,
    pub cuts: Vec<Cut>,
}

/// One thread that woke a thread's futex waits (#684), named as the kernel
/// names it at the reading (empty where it has exited).
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct WakerOf {
    pub tid: u32,
    pub process: u32,
    pub comm: String,
    pub wakes: u64,
}

/// Messages received on one descriptor, and what its port is by the RTPS
/// port mapping (`PB + DG * domain + offset`: d0 and d1 metatraffic, d2 and
/// d3 user data).
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Received {
    pub fd: u32,
    pub messages: u64,
    pub port: Option<u16>,
    pub kind: SocketKind,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SocketKind {
    /// Discovery and the builtin endpoints (d0, d1).
    Metatraffic,
    /// User topics (d2, d3): contracted and not, which the port cannot tell
    /// apart.
    UserData,
    /// A UDP port outside the domain's RTPS ports.
    OtherUdp,
    /// Not a UDP socket play_launch could find, or gone by the reading.
    #[default]
    Unknown,
}

/// RTPS's default port mapping (DDSI-RTPS 2.5, 9.6.1.1), which Fast DDS and
/// Cyclone DDS both use unless configured otherwise: PB 7400, DG 250, PG 2,
/// d0 0, d1 10, d2 1, d3 11.
pub fn port_kind(port: u16, domain: u32) -> SocketKind {
    let base = 7400 + 250 * domain;
    let Some(off) = u32::from(port).checked_sub(base) else {
        return SocketKind::OtherUdp;
    };
    match off {
        0 => SocketKind::Metatraffic,
        1 => SocketKind::UserData,
        o if (10..250).contains(&o) && o % 2 == 0 => SocketKind::Metatraffic,
        o if (11..250).contains(&o) => SocketKind::UserData,
        _ => SocketKind::OtherUdp,
    }
}

/// A process's threads, as the audit lists them, for [`assemble`].
pub struct Planned {
    pub pid: u32,
    pub member: String,
    pub tids: BTreeSet<u32>,
}

/// A census process: its name and the threads that took a middleware lock.
pub struct CensusProcess {
    pub member: String,
    pub takers: BTreeSet<i32>,
}

/// What [`assemble`] reads of the system, so it can be tested without one.
pub trait System {
    fn comm(&self, pid: u32, tid: u32) -> String;
    fn env(&self, pid: u32, name: &str) -> Option<String>;
    /// The local UDP port of descriptor `fd` of `pid`, if it is one.
    fn udp_port(&self, pid: u32, fd: u32) -> Option<u16>;
}

/// Group the helper's threads by process, and join what the system and the
/// census say of each.
pub fn assemble(
    jobs: &Jobs,
    planned: &[Planned],
    census: &[CensusProcess],
    sys: &dyn System,
) -> Vec<Process> {
    let mut by_pid: BTreeMap<u32, Vec<&super::cpu_watch::protocol::ThreadJobs>> = BTreeMap::new();
    for t in &jobs.threads {
        by_pid.entry(t.process).or_default().push(t);
    }
    by_pid
        .into_iter()
        // Only the audit's processes: the CPU watch plans play_launch's own
        // process too, for its monitor thread, and that is no node.
        .filter_map(|(pid, threads)| Some((planned.iter().find(|p| p.pid == pid)?, threads)))
        .map(|(p, mut threads)| {
            threads.sort_by_key(|t| t.tid);
            let pid = p.pid;
            let member = p.member.clone();
            let domain = sys
                .env(pid, "ROS_DOMAIN_ID")
                .and_then(|d| d.trim().parse().ok())
                .unwrap_or(0);
            let ours: BTreeSet<i32> = p
                .tids
                .iter()
                .map(|&t| t as i32)
                .chain(threads.iter().map(|t| t.tid as i32))
                .collect();
            let census = census
                .iter()
                .find(|c| !c.takers.is_disjoint(&ours))
                .map(|c| Census {
                    member: c.member.clone(),
                    takers: c.takers.clone(),
                });
            Process {
                pid,
                member,
                rmw: sys.env(pid, "RMW_IMPLEMENTATION"),
                domain,
                census,
                threads: threads
                    .into_iter()
                    .map(|t| Thread {
                        tid: t.tid,
                        comm: sys.comm(pid, t.tid),
                        calls: t.calls,
                        other_calls: t.other_calls,
                        cpu_ns: t.cpu_ns,
                        received: t
                            .received_on
                            .iter()
                            .map(|&(fd, messages)| {
                                let port = sys.udp_port(pid, fd);
                                Received {
                                    fd,
                                    messages,
                                    port,
                                    kind: port
                                        .map_or(SocketKind::Unknown, |p| port_kind(p, domain)),
                                }
                            })
                            .collect(),
                        received_elsewhere: t.received_elsewhere,
                        wakers: {
                            let mut w: Vec<WakerOf> = t
                                .wakers
                                .iter()
                                .map(|w| WakerOf {
                                    tid: w.tid,
                                    process: w.process,
                                    comm: sys.comm(w.process, w.tid),
                                    wakes: w.wakes,
                                })
                                .collect();
                            w.sort_by_key(|w| (std::cmp::Reverse(w.wakes), w.tid));
                            w
                        },
                        wakers_elsewhere: t.wakers_elsewhere,
                        woken_unseen: t.woken_unseen,
                        cuts: t.cuts.clone(),
                    })
                    .collect(),
            }
        })
        .collect()
}

/// The running system, through `/proc`.
pub struct Proc;

impl System for Proc {
    fn comm(&self, pid: u32, tid: u32) -> String {
        std::fs::read_to_string(format!("/proc/{pid}/task/{tid}/comm"))
            .map(|s| s.trim_end().to_string())
            .unwrap_or_default()
    }

    fn env(&self, pid: u32, name: &str) -> Option<String> {
        let bytes = std::fs::read(format!("/proc/{pid}/environ")).ok()?;
        let prefix = format!("{name}=");
        bytes
            .split(|&b| b == 0)
            .filter_map(|e| std::str::from_utf8(e).ok())
            .find_map(|e| e.strip_prefix(&prefix).map(str::to_string))
    }

    fn udp_port(&self, pid: u32, fd: u32) -> Option<u16> {
        let link = std::fs::read_link(format!("/proc/{pid}/fd/{fd}")).ok()?;
        let inode = link
            .to_str()?
            .strip_prefix("socket:[")?
            .strip_suffix(']')?
            .to_string();
        ["udp", "udp6"].iter().find_map(|t| {
            let table = std::fs::read_to_string(format!("/proc/{pid}/net/{t}")).ok()?;
            udp_port_of(&table, &inode)
        })
    }
}

/// The local port of the socket with `inode` in a `/proc/net/udp` table.
fn udp_port_of(table: &str, inode: &str) -> Option<u16> {
    table.lines().skip(1).find_map(|line| {
        let cols: Vec<&str> = line.split_whitespace().collect();
        if cols.get(9) != Some(&inode) {
            return None;
        }
        let port = cols.get(1)?.rsplit(':').next()?;
        u16::from_str_radix(port, 16).ok()
    })
}

/// This host, as `uname` names it.
pub fn host() -> Host {
    let read = |p: &str| {
        std::fs::read_to_string(p)
            .map(|s| s.trim().to_string())
            .unwrap_or_default()
    };
    Host {
        name: read("/proc/sys/kernel/hostname"),
        kernel: read("/proc/sys/kernel/osrelease"),
        machine: std::env::consts::ARCH.to_string(),
    }
}

pub const NOTE: &str = "Observed in one run, under the system-call probe, never a bound. \
    Each thread's jobs are listed per call that could end one; `play_launch measure` \
    decides which call ends a thread's jobs from these calls alone, and says why a thread \
    is not a task. The probe adds time to every system call and context switch of the \
    measured threads (docs/design/middleware-locks.md, section 4.2), so a cost here is \
    inflated by it and a gap or a best case is not this thread's unprobed one.";

/// The census's processes as [`assemble`] reads them.
pub fn census_processes() -> Vec<CensusProcess> {
    crate::interception::locks::latest()
        .map(|now| {
            now.processes
                .into_iter()
                .map(|p| CensusProcess {
                    member: p.member,
                    takers: p.levels.tids,
                })
                .collect()
        })
        .unwrap_or_default()
}

/// The audit's real-time processes as [`assemble`] reads them.
pub fn planned() -> Vec<Planned> {
    let pids: HashMap<String, u32> = super::sched_audit::real_time_processes()
        .into_iter()
        .filter_map(|pid| Some((super::sched_audit::member_of(pid)?, pid)))
        .collect();
    super::sched_audit::planned_cpus()
        .into_iter()
        .filter_map(|p| {
            Some(Planned {
                pid: *pids.get(&p.member)?,
                member: p.member,
                tids: p.tids,
            })
        })
        .collect()
}

/// Write `snapshot` into the run directory.
pub async fn write(log_dir: &Path, snapshot: &Snapshot) {
    let file = log_dir.join(FILE_NAME);
    match serde_json::to_string_pretty(snapshot) {
        Ok(text) => {
            if let Err(e) = tokio::fs::write(&file, text).await {
                tracing::debug!("could not write {}: {e}", file.display());
            }
        }
        Err(e) => tracing::debug!("could not serialize {}: {e}", file.display()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::execution::cpu_watch::protocol::ThreadJobs;

    struct Fake;
    impl System for Fake {
        fn comm(&self, _: u32, tid: u32) -> String {
            format!("t{tid}")
        }
        fn env(&self, _: u32, name: &str) -> Option<String> {
            (name == "ROS_DOMAIN_ID").then(|| "3".into())
        }
        fn udp_port(&self, _: u32, fd: u32) -> Option<u16> {
            // Domain 3: base 8150. fd 5 metatraffic unicast (d1 + 2 * 1),
            // fd 6 user unicast (d3 + 2 * 1), fd 7 not a UDP socket.
            match fd {
                5 => Some(8150 + 12),
                6 => Some(8150 + 13),
                _ => None,
            }
        }
    }

    #[test]
    fn rtps_ports_are_told_apart_by_the_mapping() {
        assert_eq!(port_kind(7400, 0), SocketKind::Metatraffic);
        assert_eq!(port_kind(7401, 0), SocketKind::UserData);
        assert_eq!(port_kind(7410, 0), SocketKind::Metatraffic);
        assert_eq!(port_kind(7411, 0), SocketKind::UserData);
        assert_eq!(port_kind(7412, 0), SocketKind::Metatraffic);
        assert_eq!(port_kind(7413, 0), SocketKind::UserData);
        assert_eq!(port_kind(7650, 1), SocketKind::Metatraffic);
        assert_eq!(port_kind(7399, 0), SocketKind::OtherUdp);
        // Offsets 2 to 9 are no RTPS port.
        assert_eq!(port_kind(7405, 0), SocketKind::OtherUdp);
        assert_eq!(port_kind(7650, 0), SocketKind::OtherUdp);
    }

    #[test]
    fn the_udp_table_gives_a_sockets_local_port() {
        let table = "  sl  local_address rem_address   st tx_queue rx_queue tr tm->when retrnsmt   uid  timeout inode ref pointer drops\n\
             12: 00000000:1CF2 00000000:0000 07 00000000:00000000 00:00000000 00000000  1000        0 424242 2 0000000000000000 0\n";
        assert_eq!(udp_port_of(table, "424242"), Some(0x1CF2));
        assert_eq!(udp_port_of(table, "1"), None);
    }

    #[test]
    fn threads_are_grouped_and_joined_by_id() {
        let jobs = Jobs {
            threads: vec![
                ThreadJobs {
                    tid: 11,
                    process: 10,
                    received_on: vec![(5, 7), (6, 3), (7, 1)],
                    ..Default::default()
                },
                ThreadJobs {
                    tid: 10,
                    process: 10,
                    ..Default::default()
                },
            ],
            clashes: 0,
            ..Default::default()
        };
        let planned = [Planned {
            pid: 10,
            member: "/safety/brake_box".into(),
            tids: [10, 11].into(),
        }];
        let census = [
            CensusProcess {
                member: "other".into(),
                takers: [99].into(),
            },
            CensusProcess {
                member: "brake_box".into(),
                takers: [11].into(),
            },
        ];
        let out = assemble(&jobs, &planned, &census, &Fake);
        assert_eq!(out.len(), 1);
        let p = &out[0];
        assert_eq!(p.member, "/safety/brake_box");
        assert_eq!(p.domain, 3);
        assert_eq!(p.census.as_ref().unwrap().member, "brake_box");
        assert_eq!(p.threads[1].comm, "t11");
        let kinds: Vec<_> = p.threads[1].received.iter().map(|r| r.kind).collect();
        assert_eq!(
            kinds,
            [
                SocketKind::Metatraffic,
                SocketKind::UserData,
                SocketKind::Unknown
            ]
        );
    }

    /// #684: a thread's futex wakers reach `middleware_jobs.json`, named and
    /// most first, with what no place was left for and what was not seen.
    #[test]
    fn a_threads_wakers_are_named_most_first() {
        use crate::execution::cpu_watch::protocol::Waker;
        let jobs = Jobs {
            threads: vec![ThreadJobs {
                tid: 11,
                process: 10,
                wakers: vec![
                    Waker {
                        tid: 12,
                        process: 10,
                        wakes: 3,
                    },
                    Waker {
                        tid: 40,
                        process: 20,
                        wakes: 9,
                    },
                ],
                wakers_elsewhere: 2,
                woken_unseen: 1,
                ..Default::default()
            }],
            clashes: 0,
            ..Default::default()
        };
        let planned = [Planned {
            pid: 10,
            member: "/a".into(),
            tids: [11].into(),
        }];
        let out = assemble(&jobs, &planned, &[], &Fake);
        let t = &out[0].threads[0];
        let named: Vec<_> = t
            .wakers
            .iter()
            .map(|w| (w.tid, w.process, w.comm.as_str(), w.wakes))
            .collect();
        assert_eq!(named, [(40, 20, "t40", 9), (12, 10, "t12", 3)]);
        assert_eq!((t.wakers_elsewhere, t.woken_unseen), (2, 1));
    }
}

// ---------------------------------------------------------------------------
// `play_launch measure`: which call ends a thread's jobs, and the fragment.
// ---------------------------------------------------------------------------

/// What a thread is, by the calls it was seen to block in.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Class {
    /// A task whose jobs the call `boundary` ends.
    Task { unit: Unit, boundary: String },
    /// Not a task, and why.
    Unclassified { why: String },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unit {
    /// From one return of a blocking receive (or the wait a receive loop
    /// blocks in) to the next call of it.
    Receive,
    /// One wake-up of a timed wait.
    Timer,
}

impl Unit {
    pub fn name(self) -> &'static str {
        match self {
            Unit::Receive => "receive",
            Unit::Timer => "timer",
        }
    }
}

const RECEIVES: [&str; 3] = ["recvmsg", "recvfrom", "recvmmsg"];
const WAITS: [&str; 6] = [
    "epoll_wait",
    "epoll_pwait",
    "poll",
    "ppoll",
    "select",
    "pselect6",
];
const SLEEPS: [&str; 2] = ["clock_nanosleep", "nanosleep"];

/// Another call the thread blocked in for at least this share of the time it
/// blocked in the chosen one makes its jobs ambiguous.
const OTHER_BLOCKING_SHARE: f64 = 0.1;

/// Which call ends `t`'s jobs, from the calls it blocked in: the one it
/// blocked in longest, if no other took a tenth as long.
///
/// - a receive (`recvmsg`, `recvfrom`, `recvmmsg`): `receive`, cut there;
/// - a wait for descriptors (`epoll_wait`, `poll`, `select`, ...) in a thread
///   that also received: `receive`, cut at the wait, the receives inside the
///   job;
/// - a sleep (`clock_nanosleep`, `nanosleep`): `timer`;
/// - a futex wait that always timed out: `timer`, since no other thread woke
///   it; one that another thread woke (a condition variable, or a
///   shared-memory transport's signal) is not a task (nros 241 on
///   ros-contract #171: the signaler's link is not stated), nor is one that
///   ever failed (an interrupted or refused wait, a wake-up no tick made).
///
/// Anything else is unclassified, never guessed.
pub fn classify(t: &Thread) -> Class {
    let blocking = t.cuts.iter().max_by_key(|c| (c.blocked_ns, c.entered));
    let Some(b) = blocking.filter(|c| c.blocked_ns > 0) else {
        return Class::Unclassified {
            why: "it blocked in no call that can end a job (a receive, a wait for \
                  descriptors, a sleep or a futex wait)"
                .into(),
        };
    };
    let received: u64 = t
        .cuts
        .iter()
        .filter(|c| RECEIVES.contains(&c.call.as_str()))
        .map(|c| c.received)
        .sum();
    let rival = t.cuts.iter().find(|c| {
        c.call != b.call
            && !(WAITS.contains(&b.call.as_str()) && RECEIVES.contains(&c.call.as_str()))
            && c.blocked_ns as f64 >= OTHER_BLOCKING_SHARE * b.blocked_ns as f64
    });
    if let Some(r) = rival {
        return Class::Unclassified {
            why: format!(
                "it blocks in both {} ({:.1} ms) and {} ({:.1} ms), so no one call ends its jobs",
                b.call,
                b.blocked_ns as f64 / 1e6,
                r.call,
                r.blocked_ns as f64 / 1e6
            ),
        };
    }
    let call = b.call.as_str();
    let task = |unit| Class::Task {
        unit,
        boundary: b.call.clone(),
    };
    if RECEIVES.contains(&call) {
        task(Unit::Receive)
    } else if WAITS.contains(&call) {
        if received > 0 {
            task(Unit::Receive)
        } else {
            Class::Unclassified {
                why: format!(
                    "it waits in {call} and received nothing through recvmsg, recvfrom or \
                     recvmmsg, so what ends its jobs is not known"
                ),
            }
        }
    } else if SLEEPS.contains(&call) {
        task(Unit::Timer)
    } else if call == "futex_wait" {
        if b.returned_zero == 0 && b.failed == 0 && b.timed_out > 0 {
            task(Unit::Timer)
        } else if b.returned_zero == 0 && b.failed > 0 {
            Class::Unclassified {
                why: format!(
                    "its futex wait failed {} time{} ({} timed out): a wake-up that is neither \
                     a tick nor another thread's, so it is not a timer (#690)",
                    b.failed,
                    if b.failed == 1 { "" } else { "s" },
                    b.timed_out
                ),
            }
        } else {
            Class::Unclassified {
                why: format!(
                    "another thread woke its futex wait {} time{} ({} timed out): a condition \
                     variable or a shared-memory transport's signal, whose signaler is not \
                     stated, so it is not a task (ros-contract #171)",
                    b.returned_zero,
                    if b.returned_zero == 1 { "" } else { "s" },
                    b.timed_out
                ),
            }
        }
    } else {
        Class::Unclassified {
            why: format!("it blocks in {call}, which ends no unit ros-contract #171 defines"),
        }
    }
}

/// One premise part as `premises.json` has it.
#[derive(Debug, Clone, Deserialize)]
pub struct PremisePart {
    pub part: String,
    pub status: String,
    pub detail: String,
    #[serde(default)]
    pub count: Option<u64>,
}

/// The parts of `single_level_locks` a middleware task's lock rests on
/// (nros 241 on ros-contract #171): one level and one CPU, and no blocking
/// or suspending call while a lock is held.
const PARTS: [&str; 5] = [
    "one_level",
    "one_cpu",
    "no_suspension",
    "no_cond_wait",
    "no_yield",
];

/// `single_level_locks`' parts per census process, from a `premises.json`.
pub fn premise_parts(premises: &serde_json::Value) -> BTreeMap<String, Vec<PremisePart>> {
    let list = premises
        .get("premises")
        .and_then(|p| p.as_array())
        .cloned()
        .or_else(|| premises.as_array().cloned())
        .unwrap_or_default();
    list.iter()
        .find(|p| p.get("premise").and_then(|i| i.as_str()) == Some("single_level_locks"))
        .and_then(|p| p.get("processes"))
        .and_then(|p| serde_json::from_value(p.clone()).ok())
        .unwrap_or_default()
}

/// The RMW a process uses: its `RMW_IMPLEMENTATION`, else Fast DDS's, the
/// default of every distribution play_launch ships.
fn rmw_of(p: &Process) -> (String, bool) {
    match &p.rmw {
        Some(r) if !r.is_empty() => (r.clone(), false),
        _ => ("rmw_fastrtps_cpp".into(), true),
    }
}

/// One role: a kind of thread in every process of one RMW (ros-contract
/// bf1d5a7). `count` is the most that match in any one process, and cost and
/// releases bound every process's threads. The threads it matches, by pid.
struct Role<'a> {
    unit: Unit,
    boundary: String,
    comm: String,
    by_process: BTreeMap<u32, Vec<&'a Thread>>,
}

/// What `play_launch measure` prints of a measurement run: comments (what is
/// not a task and why, the premises), and the lines of
/// `measured.<target>.middleware_tasks` (ros-contract #171, host-facts.md
/// 3.7), indented to sit under `measured:` / `  <target>:`; empty where no
/// thread is a task.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Fragment {
    pub comments: String,
    pub lines: String,
}

impl Fragment {
    /// The fragment alone, under `measured.<target>`.
    pub fn standalone(&self, target: &str) -> String {
        if self.lines.is_empty() {
            self.comments.clone()
        } else {
            format!("{}\nmeasured:\n  {target}:\n{}", self.comments, self.lines)
        }
    }
}

pub fn render(snap: &Snapshot, premises: Option<&BTreeMap<String, Vec<PremisePart>>>) -> Fragment {
    let o = render_text(snap, premises);
    let Some(at) = o.find("# measured:\n") else {
        return Fragment {
            comments: o,
            lines: String::new(),
        };
    };
    let lines = o[at..]
        .lines()
        .skip(2) // `# measured:` and `#   <target>:`
        .map(|l| format!("{}\n", l.get(2..).unwrap_or("")))
        .collect();
    Fragment {
        comments: o[..at].to_string(),
        lines,
    }
}

/// A receive role's wake-ups that no message released (#690): its boundary
/// call's returns of 0, timeouts and failures over every thread of the role,
/// and the shortest gap between any two of its returns.
#[derive(Debug, Default, PartialEq, Eq)]
struct Woken {
    zero: u64,
    timed_out: u64,
    failed: u64,
    gap_min: Option<u64>,
}

impl Woken {
    fn total(&self) -> u64 {
        self.zero + self.timed_out + self.failed
    }

    fn text(&self) -> String {
        format!(
            "{} time(s) ({} returned 0, {} timed out, {} failed)",
            self.total(),
            self.zero,
            self.timed_out,
            self.failed
        )
    }
}

/// [`Woken`] for `role`, and how many gaps its threads' boundary cuts timed.
fn no_message_wakeups(role: &Role) -> (Woken, u64) {
    let mut w = Woken::default();
    let mut gaps = 0;
    for c in role
        .by_process
        .values()
        .flatten()
        .filter_map(|t| t.cuts.iter().find(|c| c.call == role.boundary))
    {
        w.zero += c.returned_zero;
        w.timed_out += c.timed_out;
        w.failed += c.failed;
        gaps += c.jobs;
        if c.gap_min_ns > 0 {
            w.gap_min = Some(w.gap_min.map_or(c.gap_min_ns, |g| g.min(c.gap_min_ns)));
        }
    }
    (w, gaps)
}

/// The fragment as comments throughout, the key lines included.
fn render_text(snap: &Snapshot, premises: Option<&BTreeMap<String, Vec<PremisePart>>>) -> String {
    use std::fmt::Write;
    let mut o = String::new();
    let secs = snap.read_ns.saturating_sub(snap.since_ns) as f64 / 1e9;
    let _ = writeln!(
        o,
        "# middleware_tasks: the real-time processes' middleware threads as tasks \
         (ros-contract #171), OBSERVED in run {} on {} ({}, {}) over {:.0} s.",
        snap.run, snap.host.name, snap.host.kernel, snap.host.machine, secs
    );
    let _ = writeln!(
        o,
        "#   Taken under the system-call probe, which adds to every system call and context \
         switch of these threads (host 118: about {PROBE_NS_PER_CALL_HOST118} ns and \
         {PROBE_NS_PER_SWITCH_HOST118} ns): a cost includes it, and a gap is not the \
         unprobed one. A maximum is evidence from this run, not a bound."
    );
    if snap.clashes > 0 {
        let _ = writeln!(
            o,
            "#   {} event(s) of threads that found no free place were not measured: the \
             list is not every thread.",
            snap.clashes
        );
    }
    let any_wakers = snap
        .processes
        .iter()
        .flat_map(|p| &p.threads)
        .any(|t| !t.wakers.is_empty() || t.woken_unseen > 0);
    if any_wakers {
        let _ = writeln!(
            o,
            "#   A thread woken by another names its wakers (#684), from {}{}. They are \
             the signalers ros-contract #239's `unit: wait` would state; that key is not in \
             the pinned ros-contract, so they are comments only.",
            if snap.waker_source.is_empty() {
                "an unnamed source"
            } else {
                &snap.waker_source
            },
            if snap.waker_source == "sched_waking" {
                ", which misses a waiter that noticed its wake before it slept: those are \
                 counted as not seen"
            } else {
                ""
            }
        );
    }
    // Per process: what is not a task, and the premises.
    let mut roles: BTreeMap<(String, String), Role> = BTreeMap::new();
    for p in &snap.processes {
        let (rmw, defaulted) = rmw_of(p);
        let _ = writeln!(
            o,
            "#   {} (pid {}, {}{}, domain {}):",
            p.member,
            p.pid,
            rmw,
            if defaulted {
                ", RMW_IMPLEMENTATION unset: the default"
            } else {
                ""
            },
            p.domain
        );
        let mut tasks = BTreeSet::new();
        for t in &p.threads {
            match classify(t) {
                Class::Task { unit, boundary } => {
                    tasks.insert(t.tid as i32);
                    let name = format!("{}_{}", unit.name(), role_word(&t.comm));
                    let role = roles.entry((rmw.clone(), name)).or_insert_with(|| Role {
                        unit,
                        boundary: boundary.clone(),
                        comm: t.comm.clone(),
                        by_process: BTreeMap::new(),
                    });
                    if role.unit == unit && role.boundary == boundary {
                        role.by_process.entry(p.pid).or_default().push(t);
                    } else {
                        let _ = writeln!(
                            o,
                            "#     not a task: {:?} (tid {}): the same name is a {} ending at \
                             {} in another thread, so one role cannot state both",
                            t.comm,
                            t.tid,
                            role.unit.name(),
                            role.boundary
                        );
                    }
                    // A task can be woken too, in a smaller futex wait that
                    // does not end its jobs: named, so a cycle through it
                    // never names a thread whose wakers are not printed.
                    if let Some(line) = wakers_line(p, t) {
                        let _ = writeln!(
                            o,
                            "#     task {:?} (tid {}, {}): {line}",
                            t.comm,
                            t.tid,
                            waker_role(p, t.tid)
                        );
                    }
                }
                Class::Unclassified { why } => {
                    let _ = writeln!(o, "#     not a task: {:?} (tid {}): {why}", t.comm, t.tid);
                    if let Some(line) = wakers_line(p, t) {
                        let _ = writeln!(o, "#       {line}");
                    }
                }
            }
        }
        for cycle in signal_cycles(p) {
            let _ = writeln!(
                o,
                "#     signal cycle: {}: ros-contract #239 refuses a cycle of signalers, so \
                 these stay unstated unless a timeout arm breaks it",
                cycle.join(" -> ")
            );
        }
        let _ = write!(o, "{}", render_premises(p, &tasks, premises));
    }
    // #690: a receive's wake-ups that no message released (its boundary
    // returned 0, timed out or failed) are releases `per_message` does not
    // count. Where no two returns were timed, no `extra` can be stated, so
    // the role is left out.
    roles.retain(|(rmw, name), role| {
        let (woken, _) = no_message_wakeups(role);
        if role.unit != Unit::Receive || woken.total() == 0 || woken.gap_min.is_some() {
            return true;
        }
        let _ = writeln!(
            o,
            "#   not stated: {rmw} {name}: its {} woke {} without a message, and no gap \
             between two of its returns was timed, so no extra release can be stated",
            role.boundary,
            woken.text()
        );
        false
    });
    if roles.is_empty() {
        let _ = writeln!(o, "#   No thread is a task, so there is nothing to state.");
        return o;
    }
    let conditions = format!(
        "{{ runner: {:?}, kernel: {:?}, load: \"under the system-call probe\" }}",
        snap.host.name, snap.host.kernel
    );
    let term = |bound: &str, ns: u64, n: u64| {
        format!(
            "{{ {bound}: {}, source: measured, n: {n}, run: {:?}, conditions: {conditions} }}",
            fmt_duration(ns),
            snap.run
        )
    };
    let _ = writeln!(o, "# measured:");
    let _ = writeln!(o, "#   <target>:");
    let _ = writeln!(o, "#     middleware_tasks:");
    let mut last_rmw = String::new();
    for ((rmw, name), role) in &roles {
        if *rmw != last_rmw {
            let _ = writeln!(o, "#       {rmw}:");
            last_rmw = rmw.clone();
        }
        let cut_of = |t: &&Thread| t.cuts.iter().find(|c| c.call == role.boundary).cloned();
        let all: Vec<Cut> = role
            .by_process
            .values()
            .flatten()
            .filter_map(cut_of)
            .collect();
        let jobs: u64 = all.iter().map(|c| c.jobs).sum();
        let cost = all.iter().map(|c| c.cost_max_ns).max().unwrap_or(0);
        let calls = all.iter().map(|c| c.calls_per_job_max).max().unwrap_or(0);
        let counts: BTreeSet<usize> = role.by_process.values().map(Vec::len).collect();
        let count = counts.iter().max().copied().unwrap_or(0);
        let _ = writeln!(o, "#         {name}:");
        let _ = writeln!(o, "#           match: {{ comm: {:?} }}", role.comm);
        let _ = writeln!(o, "#           count: {count}");
        let _ = writeln!(o, "#           unit: {}", role.unit.name());
        let _ = writeln!(o, "#           cost: {}", term("max", cost, jobs));
        let _ = writeln!(o, "#           releases:");
        match role.unit {
            Unit::Receive if no_message_wakeups(role).0.total() > 0 => {
                let (woken, gaps) = no_message_wakeups(role);
                let gap = woken.gap_min.expect("a role without a gap was left out");
                let _ = writeln!(o, "#             per_message: true");
                let _ = writeln!(o, "#             extra:");
                let _ = writeln!(o, "#               period: {}", term("min", gap, gaps));
                let _ = writeln!(o, "#               jitter: {}", term("max", 0, gaps));
                let _ = writeln!(
                    o,
                    "#             # extra: its {} woke {} without a message (#690). Their \
                     own gaps were not timed apart from the others', so the period is the \
                     shortest gap between any two returns: sound, since any two wake-ups are \
                     at least that far apart, and pessimistic.",
                    role.boundary,
                    woken.text()
                );
            }
            Unit::Receive => {
                let _ = writeln!(o, "#             per_message: true");
                let _ = writeln!(
                    o,
                    "#             # extra: not sized. This run counted what the receives \
                     returned ({}), but not the gaps between them, so no period and jitter \
                     for traffic no contract states can be read from it. Without extra the \
                     release is unbounded for that traffic.",
                    received_text(
                        &role
                            .by_process
                            .values()
                            .flatten()
                            .copied()
                            .collect::<Vec<_>>()
                    )
                );
            }
            Unit::Timer => {
                let gap_min = all.iter().map(|c| c.gap_min_ns).filter(|&g| g > 0).min();
                let gap_max = all.iter().map(|c| c.gap_max_ns).max().unwrap_or(0);
                let gaps = all.iter().map(|c| c.jobs).sum::<u64>();
                match gap_min {
                    Some(g) => {
                        let _ = writeln!(o, "#             period: {}", term("min", g, gaps));
                        let _ = writeln!(
                            o,
                            "#             jitter: {}",
                            term("max", gap_max - g, gaps)
                        );
                    }
                    None => {
                        let _ = writeln!(
                            o,
                            "#             # period, jitter: not seen (fewer than two wake-ups)"
                        );
                    }
                }
            }
        }
        let _ = writeln!(
            o,
            "#           # ends at {}; at most {calls} system calls in one job, so the probe's \
             share of a job is at most about {}us on host 118",
            role.boundary,
            fmt_us(calls * PROBE_NS_PER_CALL_HOST118)
        );
        if role.by_process.len() > 1 || counts.len() > 1 {
            let per: Vec<String> = role
                .by_process
                .iter()
                .map(|(pid, ts)| {
                    let c = ts
                        .iter()
                        .filter_map(cut_of)
                        .map(|c| c.cost_max_ns)
                        .max()
                        .unwrap_or(0);
                    format!("pid {pid}: {} thread(s), cost {}us", ts.len(), fmt_us(c))
                })
                .collect();
            let _ = writeln!(
                o,
                "#           # per process: {}{}",
                per.join("; "),
                if counts.len() > 1 {
                    ". The counts differ: count is the most in any one process, and a \
                     process with fewer is charged tasks it does not have (pessimistic, not \
                     unsound; ros-contract bf1d5a7)"
                } else {
                    ""
                }
            );
        }
    }
    o
}

/// Microseconds to one decimal.
fn fmt_us(ns: u64) -> String {
    format!("{:.1}", ns as f64 / 1e3)
}

/// A duration with its unit: microseconds below 10 ms, else milliseconds.
fn fmt_duration(ns: u64) -> String {
    if ns < 10_000_000 {
        format!("{}us", fmt_us(ns))
    } else {
        format!("{:.3}ms", ns as f64 / 1e6)
    }
}

/// A role name from a thread's name: its letters and digits, the rest `_`.
fn role_word(comm: &str) -> String {
    let w: String = comm
        .chars()
        .map(|c| if c.is_ascii_alphanumeric() { c } else { '_' })
        .collect();
    if w.is_empty() { "thread".into() } else { w }
}

/// What a thread of `p` is, as a waker: its role where it is a task.
fn waker_role(p: &Process, tid: u32) -> String {
    match p.threads.iter().find(|t| t.tid == tid).map(classify) {
        Some(Class::Task { unit, .. }) => {
            let comm = &p.threads.iter().find(|t| t.tid == tid).unwrap().comm;
            format!("{}_{}", unit.name(), role_word(comm))
        }
        Some(Class::Unclassified { .. }) => "not a task".into(),
        None => "not measured".into(),
    }
}

/// Who woke `t`'s futex waits (#684), as one line; `None` where it names
/// nobody.
fn wakers_line(p: &Process, t: &Thread) -> Option<String> {
    if t.wakers.is_empty() && t.woken_unseen == 0 {
        return None;
    }
    let woken: u64 =
        t.wakers.iter().map(|w| w.wakes).sum::<u64>() + t.wakers_elsewhere + t.woken_unseen;
    let mut by: Vec<String> = t
        .wakers
        .iter()
        .map(|w| {
            let comm = if w.comm.is_empty() {
                "(exited)".to_string()
            } else {
                format!("{:?}", w.comm)
            };
            let what = if w.process == p.pid {
                waker_role(p, w.tid)
            } else {
                format!("process {}", w.process)
            };
            format!("{comm} (tid {}, {what}) {}", w.tid, w.wakes)
        })
        .collect();
    if t.wakers_elsewhere > 0 {
        by.push(format!(
            "{} by wakers past the eight kept",
            t.wakers_elsewhere
        ));
    }
    if t.woken_unseen > 0 {
        by.push(format!("{} not seen", t.woken_unseen));
    }
    Some(format!("woken {woken} time(s) by: {}", by.join(", ")))
}

/// The cycles among `p`'s threads' signalers, by thread name (#684): a
/// name woken by a name that is, in turn, woken by it. Each cycle once,
/// from its least name; a name that wakes its own kind is a cycle of one.
fn signal_cycles(p: &Process) -> Vec<Vec<String>> {
    let mut edges: BTreeMap<&str, BTreeSet<&str>> = BTreeMap::new();
    for t in &p.threads {
        for w in t
            .wakers
            .iter()
            .filter(|w| w.process == p.pid && !w.comm.is_empty())
        {
            edges
                .entry(t.comm.as_str())
                .or_default()
                .insert(w.comm.as_str());
        }
    }
    let mut cycles: BTreeSet<Vec<String>> = BTreeSet::new();
    // A short walk from each name: the graphs are a handful of names.
    fn walk<'a>(
        start: &'a str,
        at: &'a str,
        path: &mut Vec<&'a str>,
        edges: &BTreeMap<&'a str, BTreeSet<&'a str>>,
        out: &mut BTreeSet<Vec<String>>,
    ) {
        for &next in edges.get(at).into_iter().flatten() {
            if next == start {
                let mut c: Vec<String> = path.iter().map(|s| s.to_string()).collect();
                c.push(start.to_string());
                out.insert(c);
            } else if next > start && !path.contains(&next) && path.len() < 8 {
                path.push(next);
                walk(start, next, path, edges, out);
                path.pop();
            }
        }
    }
    for &start in edges.keys() {
        walk(start, start, &mut vec![start], &edges, &mut cycles);
    }
    cycles.into_iter().collect()
}

/// What a receive role's threads received, by the kind of socket.
fn received_text(ts: &[&Thread]) -> String {
    let mut by: BTreeMap<&'static str, u64> = BTreeMap::new();
    let mut elsewhere = 0;
    for t in ts {
        for r in &t.received {
            let k = match r.kind {
                SocketKind::Metatraffic => "metatraffic (discovery, builtins)",
                SocketKind::UserData => "user data (contracted and not: the port cannot tell)",
                SocketKind::OtherUdp => {
                    "a port outside the RTPS mapping (Cyclone DDS's default unicast port, \
                     which carries metatraffic and user data alike)"
                }
                SocketKind::Unknown => "a socket whose port was not read",
            };
            *by.entry(k).or_default() += r.messages;
        }
        elsewhere += t.received_elsewhere;
    }
    let mut parts: Vec<String> = by.into_iter().map(|(k, n)| format!("{n} on {k}")).collect();
    if elsewhere > 0 {
        parts.push(format!("{elsewhere} on sockets past the four kept"));
    }
    if parts.is_empty() {
        "nothing through recvmsg, recvfrom or recvmmsg".into()
    } else {
        parts.join(", ")
    }
}

/// The premises a middleware task's lock rests on, for one process.
fn render_premises(
    p: &Process,
    tasks: &BTreeSet<i32>,
    premises: Option<&BTreeMap<String, Vec<PremisePart>>>,
) -> String {
    use std::fmt::Write;
    let mut o = String::new();
    let Some(census) = &p.census else {
        let _ = writeln!(
            o,
            "#     premises: unknown: the lock census did not list this process (run with \
             `interception: {{ locks: cpu }}`)"
        );
        return o;
    };
    // The main thread runs the executor, whose callbacks are stated tasks of
    // their own: assumed from how rclcpp spins, not observed.
    let other: Vec<i32> = census
        .takers
        .iter()
        .copied()
        .filter(|t| *t as u32 != p.pid && !tasks.contains(t))
        .collect();
    let _ = writeln!(
        o,
        "#     takers_complete: {} ({} thread(s) took a middleware lock; the main thread is \
         taken to be the executor, whose callbacks are stated elsewhere{})",
        if other.is_empty() { "held" } else { "failed" },
        census.takers.len(),
        if other.is_empty() {
            String::new()
        } else {
            format!("; not a task: {other:?}")
        }
    );
    let parts = premises.and_then(|m| m.get(&census.member));
    match parts {
        None => {
            let _ = writeln!(
                o,
                "#     single_level_locks: unknown: premises.json has no entry for {}",
                census.member
            );
        }
        Some(parts) => {
            for name in PARTS {
                match parts.iter().find(|x| x.part == name) {
                    Some(x) => {
                        let _ = writeln!(o, "#     {name}: {}: {}", x.status, x.detail);
                    }
                    None => {
                        let _ = writeln!(o, "#     {name}: unknown: not in premises.json");
                    }
                }
            }
        }
    }
    let _ = writeln!(
        o,
        "#     hold_within_job: judged only where the call that ends a job blocked (a hold \
         across it is then a hold the holder blocked in, no_suspension above); a hold across \
         one that returned at once is not seen"
    );
    let _ = writeln!(
        o,
        "#     count: as of the last reading; threads that came and went between readings \
         are not counted"
    );
    o
}

#[cfg(test)]
mod classify_tests {
    use super::*;

    fn cut(call: &str, blocked_ms: u64) -> Cut {
        Cut {
            call: call.into(),
            entered: 10,
            blocked_ns: blocked_ms * 1_000_000,
            jobs: 9,
            cost_sum_ns: 9_000,
            cost_max_ns: 2_000,
            calls_per_job_max: 3,
            gap_max_ns: 10_000_000,
            gap_min_ns: 9_000_000,
            ..Default::default()
        }
    }

    fn thread(cuts: Vec<Cut>) -> Thread {
        Thread {
            tid: 2,
            comm: "recvUC".into(),
            cuts,
            ..Default::default()
        }
    }

    fn unit(t: &Thread) -> Option<Unit> {
        match classify(t) {
            Class::Task { unit, .. } => Some(unit),
            Class::Unclassified { .. } => None,
        }
    }

    #[test]
    fn a_blocking_receive_is_a_receive_task() {
        assert_eq!(
            unit(&thread(vec![cut("recvmsg", 900)])),
            Some(Unit::Receive)
        );
    }

    #[test]
    fn a_wait_is_a_receive_only_where_the_thread_received() {
        let mut recv = cut("recvmsg", 0);
        recv.received = 5;
        assert_eq!(
            unit(&thread(vec![cut("poll", 900), recv.clone()])),
            Some(Unit::Receive)
        );
        recv.received = 0;
        assert_eq!(unit(&thread(vec![cut("poll", 900), recv])), None);
    }

    #[test]
    fn a_futex_wait_is_a_timer_only_where_no_thread_woke_it() {
        let mut f = cut("futex_wait", 900);
        f.timed_out = 9;
        assert_eq!(unit(&thread(vec![f.clone()])), Some(Unit::Timer));
        f.returned_zero = 1;
        let Class::Unclassified { why } = classify(&thread(vec![f])) else {
            panic!("a woken wait is a task");
        };
        assert!(why.contains("woke its futex wait 1 time"), "{why}");
    }

    /// #684: a thread woken by others names them, each by its role where it
    /// is a task; a cycle among them is named as one ros-contract #239
    /// refuses.
    #[test]
    fn a_woken_thread_names_its_signalers_and_their_cycles() {
        let woken = |tid: u32, comm: &str, by: Vec<WakerOf>, unseen: u64| {
            let mut f = cut("futex_wait", 900);
            f.returned_zero = by.iter().map(|w| w.wakes).sum::<u64>() + unseen;
            Thread {
                tid,
                comm: comm.into(),
                cuts: vec![f],
                wakers: by,
                woken_unseen: unseen,
                ..Default::default()
            }
        };
        let w = |tid: u32, process: u32, comm: &str, wakes: u64| WakerOf {
            tid,
            process,
            comm: comm.into(),
            wakes,
        };
        let snap = Snapshot {
            run: "r".into(),
            waker_source: "futex_wake_mark".into(),
            processes: vec![Process {
                pid: 1,
                member: "/a".into(),
                threads: vec![
                    // A receive task woken in a smaller futex wait, by dq.
                    Thread {
                        wakers: vec![w(3, 1, "dq", 4)],
                        ..thread(vec![cut("recvmsg", 900), {
                            let mut f = cut("futex_wait", 50);
                            f.returned_zero = 4;
                            f
                        }])
                    },
                    woken(3, "dq", vec![w(2, 1, "recvUC", 7), w(99, 5, "other", 1)], 2),
                    woken(4, "gc", vec![w(5, 1, "du", 3)], 0),
                    woken(5, "du", vec![w(4, 1, "gc", 2), w(77, 1, "", 1)], 0),
                ],
                ..Default::default()
            }],
            ..Default::default()
        };
        let text = render(&snap, None).comments;
        assert!(
            text.contains("names its wakers (#684), from futex_wake_mark."),
            "{text}"
        );
        assert!(
            text.contains(
                "woken 10 time(s) by: \"recvUC\" (tid 2, receive_recvUC) 7, \"other\" (tid 99, \
                 process 5) 1, 2 not seen"
            ),
            "{text}"
        );
        assert!(
            text.contains("woken 3 time(s) by: \"gc\" (tid 4, not a task) 2, (exited) (tid 77, not measured) 1"),
            "{text}"
        );
        assert!(text.contains("signal cycle: du -> gc -> du:"), "{text}");
        // The task's wakers are printed, and its cycle with dq is named.
        assert!(
            text.contains(
                "task \"recvUC\" (tid 2, receive_recvUC): woken 4 time(s) by: \"dq\" (tid 3, not \
                 a task) 4"
            ),
            "{text}"
        );
        assert!(text.contains("signal cycle: dq -> recvUC -> dq:"), "{text}");
        assert_eq!(text.matches("signal cycle").count(), 2, "{text}");
        // The source that misses some says so.
        let mut fallback = snap.clone();
        fallback.waker_source = "sched_waking".into();
        let text = render(&fallback, None).comments;
        assert!(
            text.contains("which misses a waiter that noticed its wake"),
            "{text}"
        );
    }

    /// #690: a futex wait that failed is no timer, though none woke it.
    #[test]
    fn a_futex_wait_that_failed_is_not_a_timer() {
        let mut f = cut("futex_wait", 900);
        f.timed_out = 9;
        assert_eq!(unit(&thread(vec![f.clone()])), Some(Unit::Timer));
        f.failed = 2;
        let Class::Unclassified { why } = classify(&thread(vec![f])) else {
            panic!("a failed wait is a timer");
        };
        assert!(
            why.contains("futex wait failed 2 times (9 timed out)"),
            "{why}"
        );
    }

    /// #690: a receive whose boundary woke without a message states those
    /// wake-ups as `extra`, at the shortest gap between its returns; with no
    /// gap timed, the role is left out, naming them. With none, as before.
    #[test]
    fn a_receive_woken_without_a_message_states_them_as_extra() {
        let snap = |recv: Cut| Snapshot {
            run: "r".into(),
            processes: vec![Process {
                pid: 1,
                member: "/a".into(),
                threads: vec![thread(vec![recv])],
                ..Default::default()
            }],
            ..Default::default()
        };
        let task = |f: &Fragment| {
            let yaml = f.standalone("posix");
            let yaml = &yaml[yaml.find("measured:").expect(&yaml)..];
            let m: ros_launch_manifest_types::measured::Measured =
                serde_yaml_ng::from_str(yaml.trim_start_matches("measured:\n").trim_end())
                    .unwrap_or_else(|e| panic!("{e}:\n{yaml}"));
            m.targets["posix"].middleware_tasks["rmw_fastrtps_cpp"]["receive_recvUC"]
                .releases
                .clone()
        };
        use ros_launch_manifest_types::host_facts::TaskReleases;
        // None: per message, no extra.
        let plain = render(&snap(cut("recvmsg", 900)), None);
        assert!(
            matches!(task(&plain), TaskReleases::PerMessage { extra: None }),
            "{}",
            plain.lines
        );
        // Woken without a message: extra at the shortest gap, 9 ms here.
        let mut woken = cut("recvmsg", 900);
        (woken.returned_zero, woken.timed_out, woken.failed) = (3, 1, 2);
        let f = render(&snap(woken.clone()), None);
        let TaskReleases::PerMessage { extra: Some(extra) } = task(&f) else {
            panic!("{}", f.lines)
        };
        assert!(f.lines.contains("period: { min: 9000.0us"), "{}", f.lines);
        let _ = extra;
        assert!(
            f.lines
                .contains("woke 6 time(s) (3 returned 0, 1 timed out, 2 failed)"),
            "{}",
            f.lines
        );
        // No gap timed: left out, naming them.
        woken.gap_min_ns = 0;
        let f = render(&snap(woken), None);
        assert!(f.lines.is_empty(), "{}", f.lines);
        assert!(
            f.comments.contains(
                "not stated: rmw_fastrtps_cpp receive_recvUC: its recvmsg woke 6 time(s)"
            ),
            "{}",
            f.comments
        );
    }

    #[test]
    fn two_calls_blocked_in_leave_a_thread_unclassified() {
        // 100 ms is a ninth of 900: ambiguous.
        assert_eq!(
            unit(&thread(vec![
                cut("clock_nanosleep", 900),
                cut("recvmsg", 100)
            ])),
            None
        );
        // 80 ms is under a tenth.
        assert_eq!(
            unit(&thread(vec![
                cut("clock_nanosleep", 900),
                cut("recvmsg", 80)
            ])),
            Some(Unit::Timer)
        );
    }

    #[test]
    fn a_thread_that_never_blocked_is_not_a_task() {
        assert_eq!(unit(&thread(vec![])), None);
        assert_eq!(unit(&thread(vec![cut("recvmsg", 0)])), None);
    }

    #[test]
    fn the_name_decides_nothing() {
        // A thread named like a receive thread that sleeps is a timer.
        let t = thread(vec![cut("clock_nanosleep", 900)]);
        assert_eq!(t.comm, "recvUC");
        assert_eq!(unit(&t), Some(Unit::Timer));
    }

    #[test]
    fn premise_parts_are_read_from_premises_json() {
        let file = serde_json::json!({
            "format": 1,
            "run": { "start_unix_ms": 0, "end_unix_ms": 1 },
            "premises": [
                { "premise": "priorities", "status": "held", "detail": "" },
                { "premise": "single_level_locks", "status": "held", "detail": "",
                  "processes": { "brake_box": [
                      { "part": "one_cpu", "status": "held", "detail": "CPU 8" } ] } }
            ]
        });
        let parts = premise_parts(&file);
        assert_eq!(parts["brake_box"][0].part, "one_cpu");
        assert_eq!(parts["brake_box"][0].detail, "CPU 8");
    }

    #[test]
    fn the_fragment_says_observed_under_the_probe_and_judges_the_takers() {
        let snap = Snapshot {
            run: "2027-01-01_00-00-00".into(),
            host: Host {
                name: "host118".into(),
                kernel: "6.8".into(),
                machine: "x86_64".into(),
            },
            read_ns: 90_000_000_000,
            since_ns: 0,
            processes: vec![Process {
                pid: 1,
                member: "/safety/brake_box".into(),
                census: Some(Census {
                    member: "brake_box".into(),
                    takers: [1, 2, 3].into(),
                }),
                threads: vec![
                    thread(vec![cut("recvmsg", 900)]),
                    Thread {
                        tid: 4,
                        comm: "periodic".into(),
                        cuts: vec![cut("clock_nanosleep", 900)],
                        ..Default::default()
                    },
                    Thread {
                        tid: 3,
                        comm: "dq".into(),
                        cuts: vec![{
                            let mut f = cut("futex_wait", 900);
                            f.returned_zero = 4;
                            f
                        }],
                        ..Default::default()
                    },
                ],
                ..Default::default()
            }],
            ..Default::default()
        };
        let parts: BTreeMap<String, Vec<PremisePart>> = [(
            "brake_box".to_string(),
            vec![PremisePart {
                part: "no_suspension".into(),
                status: "held".into(),
                detail: "no hold blocked".into(),
                count: None,
            }],
        )]
        .into();
        let fragment = render(&snap, Some(&parts));
        let text = &fragment.comments;
        let lines = &fragment.lines;
        assert!(
            text.contains("OBSERVED in run 2027-01-01_00-00-00 on host118"),
            "{text}"
        );
        assert!(text.contains("under the system-call probe"), "{text}");
        assert!(text.contains("not a task: \"dq\" (tid 3)"), "{text}");
        assert!(text.contains("takers_complete: failed"), "{text}");
        assert!(text.contains("not a task: [3]"), "{text}");
        assert!(
            text.contains("no_suspension: held: no hold blocked"),
            "{text}"
        );
        assert!(
            text.contains("one_level: unknown: not in premises.json"),
            "{text}"
        );
        // The comments are comments; the key's lines sit under a target.
        assert!(text.lines().all(|l| l.starts_with('#')), "{text}");
        assert!(
            lines.starts_with("    middleware_tasks:\n      rmw_fastrtps_cpp:\n"),
            "{lines}"
        );

        // The key parses as ros-contract's `measured.<target>` terms
        // (v0.3.102, #171), with what the run observed.
        let yaml = fragment.standalone("posix");
        let yaml = &yaml[yaml.find("measured:").expect(&yaml)..];
        let measured: ros_launch_manifest_types::measured::Measured =
            serde_yaml_ng::from_str(yaml.trim_start_matches("measured:\n").trim_end())
                .unwrap_or_else(|e| panic!("{e}:\n{yaml}"));
        let task =
            &measured.targets["posix"].middleware_tasks["rmw_fastrtps_cpp"]["receive_recvUC"];
        assert_eq!(task.count, 1);
        assert_eq!(task.matcher.comm, "recvUC");
        let timer =
            &measured.targets["posix"].middleware_tasks["rmw_fastrtps_cpp"]["timer_periodic"];
        assert_eq!(timer.count, 1);
        assert!(lines.contains("period: { min: 9000.0us"), "{lines}");
        assert!(lines.contains("jitter: { max: 1000.0us"), "{lines}");
    }
}
