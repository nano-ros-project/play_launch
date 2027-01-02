//! What a Linux host adds to a response time (issue #0130,
//! `docs/design/linux-guarantee-chain.md` section 6).
//!
//! `check --host <file>` reads it, from `host_model.json` as play_launch writes
//! it in a run and from a file of measured terms, or both. The platform file's
//! `measured.<target>` (rlm host facts) states the same terms for the target
//! the plan is made for (#235); a term `--host` states wins, as `--sched` wins
//! over a discovered platform file, and where the two give different values
//! both are shown. What none states is named as missing; no kernel is
//! assumed.

use super::host_clock::HostClock;
use ros_launch_manifest_types::{
    duration::Duration,
    host_facts::{self as hf, HostTerms, Role},
};
use ros_launch_rt_engine::{Arrival, Blocking, Fact, Load, Ns};
use serde::Deserialize;
use std::{
    collections::{BTreeMap, BTreeSet},
    path::Path,
};

const MS: Ns = 1_000_000;
/// Linux 6.12 and later: a server above every fixed priority gives ordinary
/// work 50 ms of each second, unless root changed it.
const FAIR_SERVER: (Ns, Ns) = (50 * MS, 1_000 * MS);

/// The name of the fair server's load, which `sched_rta` looks for.
pub const FAIR_SERVER_NAME: &str = "the kernel's server for ordinary work";

#[derive(Debug, Clone, Default)]
pub struct Host {
    model: Option<Model>,
    terms: Terms,
    /// Blocking the platform file states that `--host`'s vocabulary has no
    /// key for: rlm's `kernel_blocking` and `interrupts_off_max`, once per
    /// job each. (`--host`'s `terms.kernel_blocking` is the old name of the
    /// release latency, a different quantity.)
    platform_blocking: Vec<Blocking>,
    /// The platform file's interrupt rows, each its own sporadic load. A
    /// `--host` `terms.interrupts` replaces them all.
    platform_interrupts: Vec<Load>,
    /// Each of [`Self::platform_interrupts`]: what it is, and its source.
    platform_sources: Vec<(String, String)>,
    /// Each of [`Self::platform_blocking`]: what it is, and its source.
    platform_blocking_sources: Vec<(String, String)>,
    sources: Sources,
    /// The stated release latency holds although no run has shown the kernel
    /// to be PREEMPT_RT. Only for comparing plans ([`Host::for_search`]).
    taken_as_stated: bool,
    /// Per CPU, why each real-time process's middleware locks are not
    /// analysable there (#124 C, [`super::lock_reasons`]).
    lock_reasons: BTreeMap<u32, Vec<String>>,
    /// `measured.<target>.dispatch_lag` (ros-contract v0.3.87, #151): Δ.
    dispatch_lag: Option<DispatchLag>,
    /// Each platform interrupt row's affinity and response, by its load's
    /// name (ros-contract v0.3.87).
    irq_rows: BTreeMap<String, IrqRow>,
    /// `measured.<target>.middleware_transport` (ros-contract v0.3.94, #628).
    platform_transport: Option<hf::MiddlewareTransportBounds>,
    /// `measured.<target>.middleware_tasks` (ros-contract v0.3.102, #171):
    /// each RMW's threads as tasks, by role, with the target they are of.
    platform_tasks: Option<(String, MiddlewareTasks)>,
    /// The RMW each real-time process runs, by process (the executor's
    /// name), as the launch and the environment set it (#643).
    process_rmw: BTreeMap<String, String>,
    /// `measured.<target>.middleware_lock_sites` (ros-contract v0.3.103,
    /// #250): each RMW's locks by role, with the target they are of. Its
    /// roles become threads once each process's RMW is known
    /// ([`Self::set_process_rmw`]).
    platform_lock_sites: Option<(String, BTreeMap<String, hf::MiddlewareLockSites>)>,
    /// Whether a `--host` file states `terms.middleware_locks`, which wins
    /// over the platform file's table.
    host_states_locks: bool,
    /// The clock its terms are given on: see [`Host::on_clock`].
    clock: HostClock,
}

/// The dispatch lag Δ of a target's clusters, and where it was read.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DispatchLag {
    pub lag: Ns,
    /// Its `source` is `measured`: a figure of a run, never a guarantee.
    pub measured: bool,
    pub source: String,
}

/// What a platform interrupt row states besides its handler and rate.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct IrqRow {
    /// The CPUs it can interrupt, as configured. `None`: every CPU.
    pub cpus: Option<Vec<u32>>,
    /// The longest from its arrival to its handler's end, other handlers
    /// included. `None`: its handler's cost, where handlers do not nest.
    pub response: Option<Ns>,
}

/// Where each stated term was read, and what was not used.
#[derive(Debug, Clone, Default)]
struct Sources {
    /// Term key -> where its value was read.
    from: BTreeMap<&'static str, String>,
    /// Terms `--host` and the platform file both state with different values.
    differs: Vec<String>,
    /// What the platform file states that this analysis does not charge.
    unread: Vec<String>,
}

#[derive(Debug, Clone, Default, Deserialize)]
struct File {
    host: Option<Model>,
    terms: Option<Terms>,
}

/// The part of `host_model.json` the analysis reads.
#[derive(Debug, Clone, Default, Deserialize)]
struct Model {
    #[serde(default)]
    facts: BTreeMap<String, Reading>,
    /// The CPUs of each core type, where there is more than one.
    #[serde(default)]
    core_types: BTreeMap<String, Vec<u32>>,
    /// The online CPUs of each core that has several.
    #[serde(default)]
    core_siblings: Vec<Vec<u32>>,
    /// Each cpufreq governor, to the CPUs it runs.
    #[serde(default)]
    governor: BTreeMap<String, Vec<u32>>,
    /// Interrupts that fired since boot, and the CPUs each runs on.
    #[serde(default)]
    interrupts: Vec<Interrupt>,
}

/// An interrupt line of the host model.
#[derive(Debug, Clone, Default, Deserialize)]
pub struct Interrupt {
    pub irq: u32,
    #[serde(default)]
    pub name: String,
    #[serde(default)]
    pub cpus: Vec<u32>,
}

#[derive(Debug, Clone, Default, Deserialize)]
struct Reading {
    value: Option<String>,
}

/// Measured on the target, or stated.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct Terms {
    /// How late the kernel can wake a real-time thread (`rtla timerlat`).
    kernel_release_latency: Option<Longest>,
    /// The same, under the name every file used before it was charged as
    /// release jitter: what those files recorded is timerlat's maximum.
    kernel_blocking: Option<Longest>,
    interrupts: Option<Work>,
    middleware_threads: Option<MiddlewareThreads>,
    middleware_locks: Option<Lock>,
    /// The CPUs of the partition `SCHED_DEADLINE` threads run in, where the
    /// host model does not say (#0129).
    reservation_partition: Option<Partition>,
    /// What answering its parameter services costs each rclcpp node, on its
    /// own executor (#0130).
    parameter_services: Option<Work>,
    /// ros-contract's `overheads.release`: the CPU time one release takes beside
    /// its callback. Charged for the timers of play_launch's own executor: the
    /// thread that wakes it on time, and the round after it (#344). For every
    /// other callback the stated execution time holds the executor's work.
    release_overhead: Option<Longest>,
    /// What one run of a callback costs an rclcpp `MultiThreadedExecutor`'s
    /// workers besides the callback (#35), all four: the worker that waits
    /// takes the run and lets the executor's lock go; when the callback ends,
    /// rclcpp triggers the executor's guard condition and the waiting worker
    /// wakes, rebuilds its wait set and looks again, whether or not anything
    /// is ready; the one that ran it signals the executor and asks for the
    /// lock; and one that gets it goes back to waiting. Charged on every
    /// callback such an executor runs.
    executor_handoff: Option<Longest>,
    /// The message size and rate the real-time processes' transport was
    /// measured for (#628 P2; see the block below).
    middleware_transport: Option<hf::MiddlewareTransportBounds>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Partition {
    cpus: u32,
    source: String,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Longest {
    longest: Duration,
    source: String,
}

/// How long a lock a real-time thread needs is held, and the protocol that
/// decides how often a thread can wait for it.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Lock {
    longest: Duration,
    source: String,
    protocol: Option<Protocol>,
    /// Whether a thread can take one of these locks while it holds another.
    /// Absent is unknown, which the certificate does not state. Where true,
    /// a section includes the sections taken inside it.
    nested: Option<bool>,
    /// Every lock of the middleware's that a real-time thread takes, one by
    /// one. Absent: the assumed form, one lock on each CPU that every thread
    /// there takes for `longest`.
    locks: Option<Vec<LockRow>>,
}

/// The longest section any taker holds any lock of the tables for, or why
/// there is none.
fn lock_sites_longest(
    sites: &BTreeMap<String, hf::MiddlewareLockSites>,
) -> Result<Duration, String> {
    let mut longest: Option<Duration> = None;
    for s in sites.values() {
        for lock in s.locks.values() {
            for t in lock.takers.values() {
                let d = t
                    .section
                    .bound(Role::Cost)
                    .ok_or_else(|| "states a section with no `max`".to_string())?;
                if longest.is_none_or(|l| d > l) {
                    longest = Some(d);
                }
            }
        }
    }
    longest.ok_or_else(|| "states no lock".to_string())
}

/// The locks the platform file's tables state (ros-contract #250), for the
/// processes whose RMW has a table: a row per process and `<library>+<site>`
/// (`<key> in <process>`), since each process has its own copy of a lock,
/// whose takers are the roles in that process (`executor` the process's
/// executor, another role `<process>#<role>`, as [`Host::middleware_tasks`]
/// names its threads). A lock in shared memory, taken by several processes,
/// is not stated this way. `None` where no process runs an RMW with a table. An error
/// where a table breaks ros-contract's rules (`has_role` says which roles the
/// RMW's `middleware_tasks` has), or the tables that apply disagree on the
/// protocol.
fn lock_from_sites(
    at: &str,
    sites: &BTreeMap<String, hf::MiddlewareLockSites>,
    process_rmw: &BTreeMap<String, String>,
    has_role: impl Fn(&str, &str) -> bool,
) -> Result<Option<Lock>, String> {
    // A process whose RMW has no table takes locks nothing states: rather
    // than charge the others' rows and leave its locks absent, no table is
    // read.
    let mut untabled: BTreeMap<&str, Vec<&str>> = BTreeMap::new();
    for (p, r) in process_rmw {
        if !sites.contains_key(r) {
            untabled.entry(r.as_str()).or_default().push(p.as_str());
        }
    }
    if !untabled.is_empty() && process_rmw.values().any(|r| sites.contains_key(r)) {
        let which: Vec<String> = untabled
            .iter()
            .map(|(r, ps)| format!("{r} ({})", ps.join(", ")))
            .collect();
        return Err(format!(
            "{at} states no table for {}: the locks of those processes are not known, so no \
             table is read",
            which.join("; ")
        ));
    }
    let mut used: Vec<&str> = Vec::new();
    let mut protocol: Option<hf::MiddlewareLockProtocol> = None;
    let mut nested: Option<Option<bool>> = None;
    let mut rows: Vec<LockRow> = Vec::new();
    let mut longest: Option<Duration> = None;
    for (rmw, table) in sites {
        let processes: Vec<&str> = process_rmw
            .iter()
            .filter(|(_, r)| r.as_str() == rmw)
            .map(|(p, _)| p.as_str())
            .collect();
        if processes.is_empty() {
            continue;
        }
        let here = format!("{at}.{rmw}");
        table.check(&here, |role| has_role(rmw, role))?;
        match protocol {
            Some(p) if p != table.protocol.value => {
                return Err(format!(
                    "{at}: the RMWs of the real-time processes state different protocols, so \
                     no one protocol is charged"
                ));
            }
            _ => protocol = Some(table.protocol.value),
        }
        nested = Some(match nested {
            None => table.nested,
            Some(n) if n == table.nested => n,
            Some(_) => None,
        });
        used.push(rmw);
        // A lock lives in one process's memory, so each process of the RMW
        // has its own copy of each: one row per process and lock, whose
        // takers are that process's threads.
        for (key, lock) in &table.locks {
            let mut sections = Vec::new();
            for (role, t) in &lock.takers {
                let section = t.section.bound(Role::Cost).ok_or_else(|| {
                    format!("{here}.locks.{key}.takers.{role}.section states no `max`")
                })?;
                if longest.is_none_or(|l| section > l) {
                    longest = Some(section);
                }
                sections.push((role.as_str(), section));
            }
            let ceiling = match lock.ceiling {
                None => None,
                Some(c) => Some(i32::try_from(c).map_err(|_| {
                    format!("{here}.locks.{key}.ceiling is {c}, which no priority is: malformed")
                })?),
            };
            for p in &processes {
                rows.push(LockRow {
                    key: format!("{key} in {p}"),
                    ceiling,
                    takers: sections
                        .iter()
                        .map(|(role, section)| TakerRow {
                            thread: if *role == "executor" {
                                p.to_string()
                            } else {
                                format!("{p}#{role}")
                            },
                            section: *section,
                        })
                        .collect(),
                });
            }
        }
    }
    let (Some(protocol), Some(longest)) = (protocol, longest) else {
        return Ok(None);
    };
    let protocol = match protocol {
        hf::MiddlewareLockProtocol::Plain => Protocol::Plain,
        hf::MiddlewareLockProtocol::Ceiling => Protocol::Ceiling,
        hf::MiddlewareLockProtocol::Stack => Protocol::Stack,
        hf::MiddlewareLockProtocol::Inherit => Protocol::Inherit,
        hf::MiddlewareLockProtocol::None => Protocol::None,
    };
    let by: Vec<String> = used
        .iter()
        .map(|r| format!("{r}: {}", sites[*r].protocol.by))
        .collect();
    Ok(Some(Lock {
        longest,
        source: format!(
            "{at}.{{{}}} (protocol by {})",
            used.join(","),
            by.join("; ")
        ),
        protocol: Some(protocol),
        nested: nested.flatten(),
        locks: Some(rows),
    }))
}

/// One lock of the middleware's.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct LockRow {
    /// `<library>+<site>`, as a run's `locks.json` names it.
    key: String,
    /// The priority a holder runs at, under `protocol: ceiling`. Absent: its
    /// most urgent taker's.
    ceiling: Option<i32>,
    takers: Vec<TakerRow>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct TakerRow {
    /// `<member FQN>` for its executor, `<member FQN>#<thread>` for one of
    /// `terms.middleware_threads.threads`.
    thread: String,
    /// The longest it holds the lock.
    section: Duration,
}

/// A locking protocol. Only a ceiling or a stack resource policy bounds a
/// thread's blocking to one critical section per job; that is what charging
/// `longest` once means. Under priority inheritance a job can wait once per
/// lock and per lower-priority thread, and with no protocol a thread holding
/// the lock can be preempted by any medium-priority one, so the wait has no
/// bound at all (host-facts fix b).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
enum Protocol {
    Ceiling,
    Stack,
    /// Plain mutexes, no protocol, whose takers all have one priority on one
    /// CPU under `SCHED_FIFO`: no taker can preempt a holder, so none waits.
    /// Judged from `locks:`, and refused where a taker is elsewhere.
    Plain,
    Inherit,
    None,
}

/// At most `cost` of CPU time in any `period`, on each CPU; or, with
/// `windows:`, several such pairs measured on the same work (#161), each a
/// bound, of which the least is charged in each window.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Work {
    cost: Option<Duration>,
    period: Option<Duration>,
    windows: Option<Vec<Pair>>,
    source: String,
    /// A sporadic term's release jitter (from the platform file). Absent:
    /// the cost can fall at the end of one period and the start of the
    /// next, so the jitter is the period less the cost.
    #[serde(skip)]
    jitter: Option<Duration>,
}

/// The middleware's own threads: together, as [`Work`] on each CPU, or one by
/// one in `threads:`.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct MiddlewareThreads {
    cost: Option<Duration>,
    period: Option<Duration>,
    windows: Option<Vec<Pair>>,
    source: String,
    #[serde(skip)]
    jitter: Option<Duration>,
    threads: Option<Vec<ThreadRow>>,
    /// The most participants the domain will hold (#628 P3, design 2.5):
    /// a stated requirement of the deployment, which a run's
    /// `single_level_locks` is judged against by `check --against`.
    participants: Option<ParticipantsBound>,
    /// Discovery's arrival curve: at most `max` graph changes in any `in`.
    graph_changes: Option<GraphChangesBound>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
struct ParticipantsBound {
    max: u32,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct GraphChangesBound {
    max: u32,
    #[serde(rename = "in")]
    within: Duration,
}

/// One thread of the middleware's, under `SCHED_FIFO` at its process's
/// priority.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ThreadRow {
    /// `<member FQN>#<thread>`.
    pub name: String,
    pub cpu: u32,
    pub priority: i32,
    cost: Duration,
    period: Duration,
    jitter: Duration,
}

impl ThreadRow {
    /// The member whose process it is in.
    pub fn member(&self) -> &str {
        member_of(&self.name)
    }

    pub fn cost(&self) -> Ns {
        nanos(&self.cost)
    }

    pub fn arrival(&self) -> Arrival {
        Arrival {
            period: nanos(&self.period),
            jitter: nanos(&self.jitter),
        }
    }
}

/// `measured.<target>.middleware_tasks`: by RMW, then by role.
pub type MiddlewareTasks = BTreeMap<String, BTreeMap<String, hf::MiddlewareTask>>;

/// The member a thread's name says it is of.
fn member_of(thread: &str) -> &str {
    thread.split_once('#').map_or(thread, |(m, _)| m)
}

impl MiddlewareThreads {
    /// Stated together; `None` where each thread is stated.
    fn work(&self) -> Option<Work> {
        // A block that states only the participants or the graph changes
        // states no work; one that states nothing is refused as before.
        let only_bounds = self.cost.is_none()
            && self.period.is_none()
            && self.windows.is_none()
            && (self.participants.is_some() || self.graph_changes.is_some());
        (self.threads.is_none() && !only_bounds).then(|| Work {
            cost: self.cost,
            period: self.period,
            windows: self.windows.clone(),
            source: self.source.clone(),
            jitter: self.jitter,
        })
    }

    /// Why what it states cannot be read.
    fn refused(&self) -> Option<String> {
        let Some(rows) = &self.threads else {
            return None;
        };
        if self.cost.is_some() || self.period.is_some() || self.windows.is_some() {
            return Some("states both `threads:` and `cost`/`period`/`windows:`".into());
        }
        let mut seen = std::collections::BTreeSet::new();
        rows.iter().find_map(|t| {
            let n = &t.name;
            if n.split_once('#')
                .is_none_or(|(m, th)| m.is_empty() || th.is_empty())
            {
                return Some(format!("`threads:` names `{n}`, not `<member>#<thread>`"));
            }
            if !seen.insert(n.as_str()) {
                return Some(format!("`threads:` lists {n} twice"));
            }
            if t.period.as_nanos() <= 0 {
                return Some(format!("{n}: `period` is not positive"));
            }
            (t.cost.as_nanos() < 0 || t.jitter.as_nanos() < 0)
                .then(|| format!("{n}: `cost` or `jitter` is negative"))
        })
    }
}

impl From<Work> for MiddlewareThreads {
    fn from(w: Work) -> Self {
        Self {
            cost: w.cost,
            period: w.period,
            windows: w.windows,
            source: w.source,
            jitter: w.jitter,
            threads: None,
            participants: None,
            graph_changes: None,
        }
    }
}

impl Lock {
    /// Why what it states cannot be read.
    fn refused(&self) -> Option<String> {
        let rows = self.locks.as_ref()?;
        if !matches!(self.protocol, Some(Protocol::Ceiling | Protocol::Plain)) {
            return Some("states `locks:`, which need `protocol: plain` or `ceiling`".into());
        }
        let mut seen = std::collections::BTreeSet::new();
        rows.iter().find_map(|l| {
            let key = &l.key;
            if !seen.insert(key.as_str()) {
                return Some(format!("`locks:` lists {key} twice"));
            }
            if l.takers.is_empty() {
                return Some(format!("{key} lists no taker"));
            }
            if l.ceiling.is_some() && self.protocol != Some(Protocol::Ceiling) {
                return Some(format!(
                    "{key} states a `ceiling` without `protocol: ceiling`"
                ));
            }
            let mut takers = std::collections::BTreeSet::new();
            l.takers.iter().find_map(|t| {
                if !takers.insert(t.thread.as_str()) {
                    return Some(format!("{key} lists {} twice", t.thread));
                }
                if t.section.as_nanos() < 0 {
                    return Some(format!("{key}: the section of {} is negative", t.thread));
                }
                (t.section.as_nanos() > self.longest.as_nanos()).then(|| {
                    format!(
                        "{key}: {} holds it for {}, past the `longest` of {}",
                        t.thread, t.section, self.longest
                    )
                })
            })
        })
    }
}

/// A real-time thread on one CPU, as [`Host::locks_on`] reads it.
#[derive(Debug, Clone, Copy)]
pub struct OnCpu<'a> {
    pub name: &'a str,
    pub priority: i32,
}

/// The locks `terms.middleware_locks.locks` states, on one CPU, in a form a
/// certificate states.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StatedLocks {
    pub plain: bool,
    /// Whether one can be taken inside another, as the terms state it.
    pub nested: bool,
    /// What the wait for one adds to a job, once: 0 where all its takers have
    /// one priority.
    pub blocking: Ns,
    pub locks: Vec<StatedLock>,
    /// What keeps it from being proved, with the charge still a bound.
    pub unproved: Option<&'static str>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StatedLock {
    /// Each taker's thread, and the longest it holds the lock.
    pub takers: Vec<(String, Ns)>,
}

const NESTED_UNSTATED: &str = "the certificate states whether a lock is taken inside another, \
     and `terms.middleware_locks.nested` is not stated";
const NESTED_TRUE: &str = "`terms.middleware_locks.nested` is true, and under a ceiling the proof \
     covers no lock taken inside another";

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Pair {
    cost: Duration,
    period: Duration,
}

impl Work {
    /// Its pairs, `(cost, period)`, or why it states none it may.
    fn pairs(&self) -> Result<Vec<(Duration, Duration)>, &'static str> {
        match (&self.cost, &self.period, &self.windows) {
            (Some(c), Some(p), None) => Ok(vec![(*c, *p)]),
            (None, None, Some(w)) if !w.is_empty() => {
                Ok(w.iter().map(|p| (p.cost, p.period)).collect())
            }
            (None, None, Some(_)) => Err("`windows:` lists no pair"),
            (_, _, Some(_)) => Err("states both `cost`/`period` and `windows:`"),
            _ => Err("needs `cost` and `period`, or `windows:`"),
        }
    }
}

impl Host {
    /// Read every file; a later one replaces what an earlier one states.
    pub fn read<P: AsRef<Path>>(files: &[P]) -> eyre::Result<Self> {
        Self::read_with(files, None)
    }

    /// Read every `--host` file over the platform file's `measured.<target>`
    /// terms, `(target, terms)`: a term a file states wins, and one both
    /// state with different values is recorded with both.
    pub fn read_with<P: AsRef<Path>>(
        files: &[P],
        platform: Option<(&str, &HostTerms)>,
    ) -> eyre::Result<Self> {
        let mut out = Self::read_files(files)?;
        out.host_states_locks = out.terms.middleware_locks.is_some();
        if let Some((target, terms)) = platform {
            out.fold_platform(target, terms);
            out.platform_transport = terms.middleware_transport.clone();
            if !terms.middleware_tasks.is_empty() {
                out.platform_tasks = Some((target.to_string(), terms.middleware_tasks.clone()));
            }
            if !terms.middleware_lock_sites.is_empty() {
                out.platform_lock_sites =
                    Some((target.to_string(), terms.middleware_lock_sites.clone()));
            }
        }
        Ok(out)
    }

    fn read_files<P: AsRef<Path>>(files: &[P]) -> eyre::Result<Self> {
        let mut out = Self::default();
        for path in files {
            let path = path.as_ref();
            let text = std::fs::read_to_string(path)
                .map_err(|e| eyre::eyre!("--host {}: {e}", path.display()))?;
            // JSON is YAML.
            let file: File = serde_yaml_ng::from_str(&text)
                .map_err(|e| eyre::eyre!("--host {}: {e}", path.display()))?;
            if file.host.is_none() && file.terms.is_none() {
                eyre::bail!(
                    "--host {}: it has neither `host:` (the host_model.json of a run) nor \
                     `terms:`",
                    path.display()
                );
            }
            if file.host.is_some() {
                out.model = file.host;
            }
            if let Some(t) = file.terms {
                for (key, why) in [
                    (
                        "middleware_threads",
                        t.middleware_threads.as_ref().and_then(|m| m.refused()),
                    ),
                    (
                        "middleware_locks",
                        t.middleware_locks.as_ref().and_then(|l| l.refused()),
                    ),
                ] {
                    if let Some(why) = why {
                        eyre::bail!("--host {}: terms.{key} {why}", path.display());
                    }
                }
                for (key, d) in [
                    ("interrupts", t.interrupts.clone()),
                    (
                        "middleware_threads",
                        t.middleware_threads.as_ref().and_then(|m| m.work()),
                    ),
                    ("parameter_services", t.parameter_services.clone()),
                ] {
                    let Some(w) = d else { continue };
                    let pairs = w.pairs().map_err(|why| {
                        eyre::eyre!("--host {}: terms.{key} {why}", path.display())
                    })?;
                    if pairs.iter().any(|(_, p)| p.as_nanos() <= 0) {
                        eyre::bail!(
                            "--host {}: terms.{key}.period is not positive",
                            path.display()
                        );
                    }
                    // One more callback on the node's own thread: one pair.
                    if key == "parameter_services" && pairs.len() > 1 {
                        eyre::bail!(
                            "--host {}: terms.parameter_services takes one `cost` and `period`, \
                             not `windows:`",
                            path.display()
                        );
                    }
                }
                let from = format!("--host {}", path.display());
                for (key, stated) in [
                    ("kernel_release_latency", t.kernel_release_latency.is_some()),
                    ("kernel_release_latency", t.kernel_blocking.is_some()),
                    ("interrupts", t.interrupts.is_some()),
                    ("middleware_threads", t.middleware_threads.is_some()),
                    ("middleware_locks", t.middleware_locks.is_some()),
                    ("reservation_partition", t.reservation_partition.is_some()),
                    ("parameter_services", t.parameter_services.is_some()),
                    ("release_overhead", t.release_overhead.is_some()),
                    ("executor_handoff", t.executor_handoff.is_some()),
                    ("middleware_transport", t.middleware_transport.is_some()),
                ] {
                    if stated {
                        out.sources.from.insert(key, from.clone());
                    }
                }
                let o = &mut out.terms;
                o.kernel_blocking = t.kernel_blocking.or(o.kernel_blocking.take());
                o.kernel_release_latency =
                    t.kernel_release_latency.or(o.kernel_release_latency.take());
                o.interrupts = t.interrupts.or(o.interrupts.take());
                o.middleware_threads = t.middleware_threads.or(o.middleware_threads.take());
                o.middleware_locks = t.middleware_locks.or(o.middleware_locks.take());
                o.reservation_partition =
                    t.reservation_partition.or(o.reservation_partition.take());
                o.parameter_services = t.parameter_services.or(o.parameter_services.take());
                o.release_overhead = t.release_overhead.or(o.release_overhead.take());
                o.executor_handoff = t.executor_handoff.or(o.executor_handoff.take());
                if let Some(r) = &t.middleware_transport {
                    r.check("terms.middleware_transport")
                        .map_err(|why| eyre::eyre!("--host {}: {why}", path.display()))?;
                }
                o.middleware_transport = t.middleware_transport.or(o.middleware_transport.take());
            }
        }
        Ok(out)
    }

    /// Take each term the platform file states that no `--host` file does.
    fn fold_platform(&mut self, target: &str, p: &HostTerms) {
        let here = |key: &str| {
            // What `--host` files call by another name.
            let key = match key {
                "release_overhead" => "overheads.release",
                same => same,
            };
            format!("measured.{target}.{key}")
        };
        let src = |key: &str, t: &hf::Term| {
            let how = match t.source {
                hf::Source::Measured => "measured",
                hf::Source::Stated => "stated",
            };
            match &t.run {
                Some(run) => format!("{}, {how}: {run}", here(key)),
                None => format!("{}, {how}", here(key)),
            }
        };
        let mut theirs = Terms::default();
        let mut notes = Vec::new();
        if let Some(t) = &p.kernel_release_latency {
            match t.bound(Role::Cost) {
                Some(longest) => {
                    theirs.kernel_release_latency = Some(Longest {
                        longest,
                        source: src("kernel_release_latency", t),
                    })
                }
                None => notes.push(format!(
                    "{} states no `max`",
                    here("kernel_release_latency")
                )),
            }
        }
        if let Some(t) = &p.middleware_locks {
            match t.bound(Role::Cost) {
                // rlm states no protocol, so the hold time bounds no wait
                // until `--host` names one (`lock_blocking`).
                Some(longest) => {
                    theirs.middleware_locks = Some(Lock {
                        longest,
                        source: src("middleware_locks", t),
                        protocol: None,
                        nested: None,
                        locks: None,
                    })
                }
                None => notes.push(format!("{} states no `max`", here("middleware_locks"))),
            }
        }
        // ros-contract v0.3.103 (#250): where the table is stated it is read
        // in place of the bare term. Here only its longest section, which a
        // run's holds are judged against; its rows, once each process's RMW
        // is known ([`Self::set_process_rmw`]).
        if !p.middleware_lock_sites.is_empty() {
            match lock_sites_longest(&p.middleware_lock_sites) {
                Ok(longest) => {
                    if p.middleware_locks.is_some() {
                        notes.push(format!(
                            "{} is not read: {} states the same locks one by one",
                            here("middleware_locks"),
                            here("middleware_lock_sites")
                        ));
                    }
                    theirs.middleware_locks = Some(Lock {
                        longest,
                        source: format!("{}, longest section", here("middleware_lock_sites")),
                        protocol: None,
                        nested: None,
                        locks: None,
                    });
                }
                Err(why) => notes.push(format!("{} {why}", here("middleware_lock_sites"))),
            }
        }
        let mut together: Option<Work> = None;
        for (key, work, slot) in [
            ("middleware_threads", &p.middleware_threads, &mut together),
            (
                "parameter_services",
                &p.parameter_services,
                &mut theirs.parameter_services,
            ),
        ] {
            let Some(w) = work else { continue };
            match platform_work(w, |t| src(key, t)) {
                Ok(w) => *slot = Some(w),
                Err(why) => notes.push(format!("{} {why}", here(key))),
            }
        }
        theirs.middleware_threads = together.map(MiddlewareThreads::from);
        if let Some(part) = &p.reservation_partition {
            theirs.reservation_partition = Some(Partition {
                cpus: part.cores,
                source: here("reservation_partition"),
            });
        }
        self.dispatch_lag = p
            .dispatch_lag
            .as_ref()
            .and_then(|t| match t.bound(Role::Cost) {
                Some(lag) => Some(DispatchLag {
                    lag: nanos(&lag),
                    measured: t.source == hf::Source::Measured,
                    source: src("dispatch_lag", t),
                }),
                None => {
                    notes.push(format!("{} states no `max`", here("dispatch_lag")));
                    None
                }
            });
        let mut interrupts = Vec::new();
        let mut platform_sources = Vec::new();
        self.irq_rows.clear();
        for row in &p.interrupts {
            let key = format!("interrupts.{}", row.name);
            let cost = row.handler.bound(Role::Cost);
            let gap = row.min_interarrival.bound(Role::Spacing);
            let name = format!("interrupt {} ({})", row.name, src(&key, &row.handler));
            platform_sources.push((format!("interrupt {}", row.name), src(&key, &row.handler)));
            self.irq_rows.insert(
                name.clone(),
                IrqRow {
                    cpus: row.cpus.clone(),
                    response: row
                        .response
                        .as_ref()
                        .and_then(|t| t.bound(Role::Cost))
                        .map(|d| nanos(&d)),
                },
            );
            interrupts.push(Load {
                name,
                above: None,
                also: Vec::new(),
                work: match (cost, gap) {
                    (Some(c), Some(g)) if g.as_nanos() > 0 => {
                        let (c, g) = (nanos(&c), nanos(&g));
                        Fact::Known((
                            c,
                            Arrival {
                                period: g,
                                jitter: 0,
                            },
                        ))
                    }
                    _ => Fact::Missing(format!(
                        "{}: a handler `max` and a positive `min_interarrival` `min`",
                        here(&key)
                    )),
                },
                after: None,
            });
        }
        let mut blocking = Vec::new();
        let mut blocking_sources = Vec::new();
        for (key, term, what) in [
            (
                "kernel_blocking",
                &p.kernel_blocking,
                "the kernel blocking a thread once",
            ),
            (
                "interrupts_off_max",
                &p.interrupts_off_max,
                "interrupts kept off",
            ),
        ] {
            let Some(t) = term else { continue };
            blocking_sources.push((what.to_string(), src(key, t)));
            blocking.push(Blocking {
                name: format!("{what} ({})", src(key, t)),
                longest: match t.bound(Role::Cost) {
                    Some(d) => Fact::Known(nanos(&d)),
                    None => Fact::Missing(format!("{}: a `max`", here(key))),
                },
            });
            self.sources.from.insert(key_name(key), here(key));
        }
        self.platform_blocking = blocking;
        self.platform_blocking_sources = blocking_sources;
        for (key, stated) in p.overheads.iter().flat_map(|o| o.entries()) {
            let key = format!("overheads.{key}");
            match stated {
                hf::Overhead::Included { included_in, run } if key == "overheads.release" => {
                    // Only where that term is charged as CPU time, above every
                    // thread, with the value it is said to be in.
                    let charged = match included_in.as_str() {
                        "middleware_threads" => {
                            theirs.middleware_threads.is_some()
                                && self.terms.middleware_threads.is_none()
                        }
                        "interrupts" => !interrupts.is_empty() && self.terms.interrupts.is_none(),
                        _ => false,
                    };
                    if charged {
                        theirs.release_overhead = Some(Longest {
                            longest: Duration::from_nanos(0),
                            source: format!("{}, in {included_in}: {run}", here(&key)),
                        })
                    } else {
                        notes.push(format!(
                            "{} is said to be in `{included_in}`, which this analysis does not \
                             charge as CPU time from the platform file (only \
                             `middleware_threads` and `interrupts`)",
                            here(&key)
                        ))
                    }
                }
                hf::Overhead::Term(t) if key == "overheads.release" => match t.bound(Role::Cost) {
                    Some(longest) => {
                        theirs.release_overhead = Some(Longest {
                            longest,
                            source: src(&key, t),
                        })
                    }
                    None => notes.push(format!("{} states no `max`", here(&key))),
                },
                _ => notes.push(format!("{} is not charged by this analysis", here(&key))),
            }
        }
        if !p.supply.is_empty() {
            notes.push(format!(
                "{} is not charged by this analysis",
                here("supply")
            ));
        }
        self.sources.unread = notes;

        // `--host` wins; a term both state with different values shows both.
        let mine = std::mem::take(&mut self.terms);
        let mine_latency = mine
            .kernel_release_latency
            .clone()
            .or(mine.kernel_blocking.clone());
        let mut fold = |key: &'static str, m: Option<String>, t: Option<String>| match (m, t) {
            (Some(m), Some(t)) if m != t => {
                let from = self.sources.from.get(key).cloned().unwrap_or_default();
                self.sources.differs.push(format!(
                    "`{key}`: {from} states {m}; {} states {t}. {from} is charged",
                    here(key)
                ));
            }
            (None, Some(_)) => {
                self.sources.from.insert(key, here(key));
            }
            _ => {}
        };
        fold(
            "kernel_release_latency",
            mine_latency.as_ref().map(show_longest),
            theirs.kernel_release_latency.as_ref().map(show_longest),
        );
        fold(
            "release_overhead",
            mine.release_overhead.as_ref().map(show_longest),
            theirs.release_overhead.as_ref().map(show_longest),
        );
        fold(
            "middleware_locks",
            mine.middleware_locks
                .as_ref()
                .map(|l| show_longest_of(&l.longest)),
            theirs
                .middleware_locks
                .as_ref()
                .map(|l| show_longest_of(&l.longest)),
        );
        fold(
            "middleware_threads",
            mine.middleware_threads.as_ref().map(show_threads),
            theirs.middleware_threads.as_ref().map(show_threads),
        );
        fold(
            "parameter_services",
            mine.parameter_services.as_ref().map(show_work),
            theirs.parameter_services.as_ref().map(show_work),
        );
        fold(
            "reservation_partition",
            mine.reservation_partition
                .as_ref()
                .map(|p| format!("{} CPUs", p.cpus)),
            theirs
                .reservation_partition
                .as_ref()
                .map(|p| format!("{} CPUs", p.cpus)),
        );
        let platform_interrupts = (!interrupts.is_empty()).then(|| {
            interrupts
                .iter()
                .map(|l| match &l.work {
                    Fact::Known((c, a)) => format!("{} ns every {} ns", c, a.period),
                    Fact::Missing(_) => "a row with a missing bound".into(),
                })
                .collect::<Vec<_>>()
                .join(" + ")
        });
        fold(
            "interrupts",
            mine.interrupts.as_ref().map(show_work),
            platform_interrupts,
        );
        if mine.interrupts.is_none() {
            self.platform_interrupts = interrupts;
            self.platform_sources = platform_sources;
        }
        self.terms = Terms {
            kernel_release_latency: mine.kernel_release_latency.or(
                if mine.kernel_blocking.is_some() {
                    None
                } else {
                    theirs.kernel_release_latency
                },
            ),
            kernel_blocking: mine.kernel_blocking,
            interrupts: mine.interrupts,
            middleware_threads: mine.middleware_threads.or(theirs.middleware_threads),
            middleware_locks: mine.middleware_locks.or(theirs.middleware_locks),
            reservation_partition: mine.reservation_partition.or(theirs.reservation_partition),
            parameter_services: mine.parameter_services.or(theirs.parameter_services),
            release_overhead: mine.release_overhead.or(theirs.release_overhead),
            // Only a `--host` file states it.
            executor_handoff: mine.executor_handoff,
            // A `--host` file only, until the platform file's key
            // (ros-contract v0.3.94) is folded in (#628 P2).
            middleware_transport: mine.middleware_transport,
        };
    }

    /// Where each host term was read, terms `--host` and the platform file
    /// state differently, and what the platform file states that is not
    /// charged: for `check --explain`. Empty when no term is stated.
    pub fn render_sources(&self) -> String {
        let s = &self.sources;
        if s.from.is_empty() && s.unread.is_empty() {
            return String::new();
        }
        let mut out = String::from("Host terms, where each was read:\n");
        for (key, from) in &s.from {
            out.push_str(&format!("  {key:<24} {from}\n"));
        }
        for d in &s.differs {
            out.push_str(&format!("  differs: {d}\n"));
        }
        for u in &s.unread {
            out.push_str(&format!("  not used: {u}\n"));
        }
        out
    }

    /// Whether any term is stated, by `--host` or by the platform file.
    pub fn states_terms(&self) -> bool {
        !self.sources.from.is_empty()
    }

    /// The terms the platform file states for `target`, without any `--host`,
    /// to compare plans by. Not for a verdict: nothing here shows that the
    /// target's kernel is PREEMPT_RT, and the release latency is taken as
    /// stated all the same, since the plan is made for a target it holds on.
    pub fn for_search(
        target: &str,
        measured: &ros_launch_manifest_types::measured::Measured,
    ) -> Self {
        let mut out = Self {
            taken_as_stated: true,
            ..Self::default()
        };
        if let Some(terms) = measured.targets.get(target) {
            out.fold_platform(target, terms);
        }
        out
    }

    /// The stated longest hold of a middleware lock, in ns, with where it was
    /// stated (`terms.middleware_locks`): what a run's holds are judged
    /// against (play_launch #124, the `middleware_locks` premise).
    pub fn lock_longest(&self) -> Option<(Ns, String)> {
        let lock = self.terms.middleware_locks.as_ref()?;
        Some((nanos(&lock.longest), lock.source.clone()))
    }

    /// Terms `--host` and the platform file state with different values, one
    /// line each. Shown whether or not `--explain` is given, so a stale
    /// platform file is seen.
    pub fn differences(&self) -> &[String] {
        &self.sources.differs
    }

    fn value(&self, name: &str) -> Option<&str> {
        self.model.as_ref()?.facts.get(name)?.value.as_deref()
    }

    /// Whether a run's host model was given (`--host host_model.json`).
    pub fn has_model(&self) -> bool {
        self.model.is_some()
    }

    /// A fact of the host model, as read.
    pub fn fact(&self, name: &str) -> Option<&str> {
        self.value(name)
    }

    /// Each cpufreq governor, to the CPUs it runs.
    pub fn governors(&self) -> Option<&BTreeMap<String, Vec<u32>>> {
        self.model.as_ref().map(|m| &m.governor)
    }

    /// The interrupts the run saw fire, with their CPUs.
    pub fn interrupts(&self) -> &[Interrupt] {
        self.model.as_ref().map_or(&[], |m| &m.interrupts)
    }

    /// Whether the kernel is PREEMPT_RT.
    pub fn is_preempt_rt(&self) -> bool {
        self.preempt_rt()
    }

    /// Whether the kernel release is at least `major.minor`.
    pub fn release_at_least(&self, major: u32, minor: u32) -> bool {
        self.release().is_some_and(|r| r >= (major, minor))
    }

    /// `(major, minor)`.
    fn release(&self) -> Option<(u32, u32)> {
        let mut n = self
            .value("kernel_release")?
            .split(|c: char| !c.is_ascii_digit());
        Some((n.next()?.parse().ok()?, n.next()?.parse().ok()?))
    }

    fn preempt_rt(&self) -> bool {
        self.value("preempt_rt") == Some("1")
            || self
                .value("kernel_version")
                .is_some_and(|v| v.contains("PREEMPT_RT"))
    }

    /// The CPUs the host has online, `None` when nobody read them.
    pub fn cpus(&self) -> Option<Vec<u32>> {
        let mut out = Vec::new();
        for part in self.value("cpus_online")?.split(',') {
            let (a, b) = part.split_once('-').unwrap_or((part, part));
            out.extend(a.trim().parse::<u32>().ok()?..=b.trim().parse().ok()?);
        }
        Some(out)
    }

    /// The CPUs of each core type; empty where they are alike or unread.
    pub fn core_types(&self) -> &BTreeMap<String, Vec<u32>> {
        static NONE: BTreeMap<String, Vec<u32>> = BTreeMap::new();
        self.model.as_ref().map_or(&NONE, |m| &m.core_types)
    }

    /// The online CPUs of each core that has several.
    pub fn core_siblings(&self) -> &[Vec<u32>] {
        self.model.as_ref().map_or(&[], |m| &m.core_siblings)
    }

    /// The CPUs of the partition the run's `SCHED_DEADLINE` threads had.
    pub fn partition_cpus(&self) -> Option<BTreeSet<u32>> {
        self.value("reservation_partition_cpus")?
            .split(',')
            .map(|c| c.trim().parse().ok())
            .collect()
    }

    /// How many CPUs the partition of the `SCHED_DEADLINE` threads has, and
    /// where that was read: a stated term, else the run's probe, else what is
    /// missing.
    pub fn reservation_cpus(&self) -> Fact<(u32, String)> {
        if let Some(p) = &self.terms.reservation_partition {
            return Fact::Known((p.cpus, p.source.clone()));
        }
        match self.value("reservation_partition_cpus").and_then(|v| {
            v.split(',')
                .map(str::parse::<u32>)
                .collect::<Result<Vec<_>, _>>()
                .ok()
        }) {
            Some(cpus) if !cpus.is_empty() => {
                Fact::Known((cpus.len() as u32, "the run's host model".into()))
            }
            _ => Fact::Missing(
                "the CPUs of the partition SCHED_DEADLINE threads run in: the host_model.json \
                 of a run started inside one (`--host`), or `terms.reservation_partition`"
                    .into(),
            ),
        }
    }

    /// The parameter services of one node as one more callback on its
    /// thread, `(cost, arrival, source)`, where a term states them. The cost
    /// can fall at the end of one period and the start of the next.
    pub fn parameter_services(&self) -> Option<(Ns, Arrival, String)> {
        let t = self.terms.parameter_services.as_ref()?;
        let (cost, period) = *t.pairs().ok()?.first()?;
        let (cost, period) = (nanos(&cost), nanos(&period));
        Some((
            self.clock.cpu(cost),
            Arrival {
                period: self.clock.spacing(period),
                jitter: t.jitter.as_ref().map_or(period.saturating_sub(cost), nanos),
            },
            t.source.clone(),
        ))
    }

    /// What each release of a timer costs an executor that runs by rank, beside
    /// the callback (#344), and where that was stated.
    pub fn release_overhead(&self) -> (Fact<Ns>, String) {
        let t = &self.terms.release_overhead;
        let cost = longest(
            t,
            "what waking play_launch's executor for a timer costs: `overheads.release` under \
             the target's `measured:` in the platform file, or `terms.release_overhead` \
             (`--host`)",
        );
        (cost, name("the timer's alarm", t))
    }

    /// What one run of a callback costs a multi-threaded executor's workers
    /// besides the callback (#35), and where that was stated. Never a default:
    /// missing, it names the term.
    pub fn executor_handoff(&self) -> (Fact<Ns>, String) {
        let t = &self.terms.executor_handoff;
        let cost = longest(
            t,
            "what a multi-threaded executor's workers cost each callback run besides it \
             (the take, the look after it ends, the release and the return to waiting): \
             `terms.executor_handoff` (`--host`)",
        );
        (cost, name("the executor's hand-off", t))
    }

    /// The CPUs the kernel isolates at boot (`isolcpus`), from the host
    /// model's `cpus_isolated` (`/sys/devices/system/cpu/isolated`): `None`
    /// where the model does not say.
    pub fn isolated_cpus(&self) -> Option<Vec<u32>> {
        let list = self.value("cpus_isolated")?.trim().to_string();
        let mut out = Vec::new();
        for part in list.split(',').filter(|p| !p.is_empty()) {
            match part.split_once('-') {
                Some((a, b)) => out.extend(a.parse::<u32>().ok()?..=b.parse::<u32>().ok()?),
                None => out.push(part.parse().ok()?),
            }
        }
        Some(out)
    }

    /// The target's dispatch lag Δ, where the platform file states one.
    pub fn dispatch_lag(&self) -> Option<&DispatchLag> {
        self.dispatch_lag.as_ref()
    }

    /// The affinity and response of the platform interrupt row whose load is
    /// `name`; `None` for a `--host` term, which states neither.
    pub fn irq_row(&self, name: &str) -> Option<&IrqRow> {
        self.irq_rows.get(name)
    }

    /// Whether real-time throttling is off (`sched_rt_runtime_us` = -1), as
    /// the host model read it: `None` where it does not say.
    pub fn rt_throttling_off(&self) -> Option<bool> {
        Some(self.value("rt_runtime_us")?.trim() == "-1")
    }

    /// The share of time the kernel allows real-time work, `(runtime, period)`,
    /// where it stops them at that share: before 6.12.
    pub fn throttle(&self) -> Option<(Ns, Ns)> {
        if self.release()? >= (6, 12) {
            return None;
        }
        let us = |name| self.value(name)?.parse::<i64>().ok();
        let runtime = us("rt_runtime_us").filter(|&r| r >= 0)? as Ns;
        let period = us("rt_period_us").filter(|&p| p > 0)? as Ns;
        // The kernel counts the runtime in CPU time, which can pass faster.
        (runtime < period).then_some((self.clock.cpu_stated(runtime * 1_000), period * 1_000))
    }

    /// This host with every term as long as it can take on `clock` (#680).
    /// What it is told is otherwise given as stated, which is what a run is
    /// judged against.
    pub fn on_clock(&self, clock: HostClock) -> Host {
        let mut out = self.clone();
        out.clock = clock;
        if clock.cost_skew.is_none() && clock.drift.is_none() {
            return out;
        }
        let cpu = |ns| clock.cpu(ns);
        let t = &mut out.terms;
        for l in [
            &mut t.kernel_release_latency,
            &mut t.kernel_blocking,
            &mut t.release_overhead,
            &mut t.executor_handoff,
        ]
        .into_iter()
        .flatten()
        {
            HostClock::duration(&mut l.longest, cpu);
        }
        if let Some(l) = &mut t.middleware_locks {
            HostClock::duration(&mut l.longest, cpu);
            for taker in l.locks.iter_mut().flatten().flat_map(|l| &mut l.takers) {
                HostClock::duration(&mut taker.section, cpu);
            }
        }
        for row in t
            .middleware_threads
            .iter_mut()
            .flat_map(|m| m.threads.iter_mut().flatten())
        {
            HostClock::duration(&mut row.cost, cpu);
            HostClock::duration(&mut row.period, |ns| clock.spacing(ns));
        }
        for b in &mut out.platform_blocking {
            if let Fact::Known(ns) = &mut b.longest {
                *ns = clock.cpu(*ns);
            }
        }
        for l in &mut out.platform_interrupts {
            on_clock(l, clock);
        }
        for row in out.irq_rows.values_mut() {
            row.response = row.response.map(cpu);
        }
        if let Some(d) = &mut out.dispatch_lag {
            d.lag = clock.cpu(d.lag);
        }
        out
    }

    /// The kernel's release latency term: the new name, else the old one.
    fn latency_term(&self) -> &Option<Longest> {
        match &self.terms.kernel_release_latency {
            Some(_) => &self.terms.kernel_release_latency,
            None => &self.terms.kernel_blocking,
        }
    }

    /// How late the kernel can wake a released thread: what `rtla timerlat`
    /// measures. It is release jitter, not blocking (nros 241's review of the
    /// host-facts note): a job's release is late by up to this, which delays
    /// the job itself and lets every thread above it come that much closer
    /// together. Charged once per job as blocking it missed the second part,
    /// so a bound could be too low.
    pub fn release_latency(&self) -> Fact<Ns> {
        match (self.model.is_some(), self.preempt_rt()) {
            (false, _) if self.taken_as_stated && self.latency_term().is_some() => {
                longest(self.latency_term(), "")
            }
            (false, _) => Fact::Missing(
                "the target host: pass the host_model.json of a run there (`--host`)".into(),
            ),
            (true, false) => Fact::Missing(format!(
                "how late the kernel wakes a real-time thread: {} is not PREEMPT_RT, so \
                 nothing bounds it",
                self.value("kernel_release").unwrap_or("this kernel")
            )),
            (true, true) => longest(
                self.latency_term(),
                "how late the kernel wakes a real-time thread: measure it with `rtla timerlat` \
                 and state `terms.kernel_release_latency` (`--host`)",
            ),
        }
    }

    /// Every term the host states that a bound can rest on, each named with
    /// the `source` its file gives it (#372): what a Certified bound assumes,
    /// whether the source says measured, stated or assumed. Read from each
    /// term's source field, never from its name.
    pub fn stated_terms(&self) -> Vec<String> {
        let mut out = Vec::new();
        let mut put = |what: &str, source: &str| {
            let t = format!("{what} ({source})");
            if !out.contains(&t) {
                out.push(t);
            }
        };
        if let Some(t) = self.latency_term() {
            put("how late the kernel wakes a real-time thread", &t.source);
        }
        if let Some(w) = &self.terms.interrupts {
            put("interrupts", &w.source);
        } else {
            for (what, source) in &self.platform_sources {
                put(what, source);
            }
        }
        for (what, source) in &self.platform_blocking_sources {
            put(what, source);
        }
        if let Some(m) = &self.terms.middleware_threads {
            put("the middleware's own threads", &m.source);
        }
        if let Some(l) = &self.terms.middleware_locks {
            put("the middleware's locks", &l.source);
        }
        if let Some(t) = &self.terms.release_overhead {
            put("the timer's alarm", &t.source);
        }
        if let Some(t) = &self.terms.executor_handoff {
            put("the executor's hand-off", &t.source);
        }
        if let Some(w) = &self.terms.parameter_services {
            put("each node's parameter services", &w.source);
        }
        if let Some(p) = &self.terms.reservation_partition {
            put("the reservation partition", &p.source);
        }
        out
    }

    /// Where the release latency was stated, for the reader.
    pub fn release_latency_name(&self) -> String {
        name("waking the thread (the kernel)", self.latency_term())
    }

    /// What delays a thread once, each. A kernel without a known release
    /// latency is listed here, so that what is missing is named.
    pub fn blocking(&self) -> Vec<Blocking> {
        let mut out = Vec::new();
        if let Fact::Missing(m) = self.release_latency() {
            out.push(Blocking {
                name: self.release_latency_name(),
                longest: Fact::Missing(m),
            });
        }
        out.push(self.lock_blocking());
        out.extend(self.platform_blocking.iter().cloned());
        out
    }

    /// The sections the kernel keeps a CPU in, preempted by no thread
    /// (`kernel_blocking`, `interrupts_off_max`): what global analysis counts
    /// as sections (#134), unlike a lock or the release latency.
    pub fn sections(&self) -> Vec<Blocking> {
        self.platform_blocking.clone()
    }

    /// The platform file's middleware tasks (#643), with their target. `None`
    /// where it states none, or a `--host` file lists the threads one by one
    /// (`terms.middleware_threads.threads`), which wins as every `--host` term
    /// does.
    pub fn middleware_tasks(&self) -> Option<(&str, &MiddlewareTasks)> {
        if self.middleware_rows().is_some() {
            return None;
        }
        self.platform_tasks.as_ref().map(|(t, m)| (t.as_str(), m))
    }

    /// Where a `--host` file's thread rows replace the platform file's tasks:
    /// the target whose tasks are not read.
    pub fn middleware_tasks_ignored(&self) -> Option<&str> {
        self.middleware_rows()
            .and(self.platform_tasks.as_ref())
            .map(|(t, _)| t.as_str())
    }

    /// The RMW each process runs, by the executor's name (#643). The
    /// platform file's lock table, where stated and no `--host` file states
    /// the locks, becomes the locks the analysis charges, its roles expanded
    /// per process of the RMW.
    pub fn set_process_rmw(&mut self, rmw: BTreeMap<String, String>) {
        self.process_rmw = rmw;
        let Some((target, sites)) = self.platform_lock_sites.clone() else {
            return;
        };
        let at = format!("measured.{target}.middleware_lock_sites");
        if self.host_states_locks {
            self.sources.differs.push(format!(
                "`middleware_locks`: a --host file states `terms.middleware_locks`; {at} is not \
                 read. --host is charged"
            ));
            return;
        }
        let roles = |rmw: &str, role: &str| {
            self.platform_tasks
                .as_ref()
                .and_then(|(_, t)| t.get(rmw))
                .is_some_and(|r| r.contains_key(role))
        };
        match lock_from_sites(&at, &sites, &self.process_rmw, roles) {
            Ok(Some(lock)) => {
                self.sources
                    .from
                    .insert("middleware_locks", lock.source.clone());
                self.terms.middleware_locks = Some(lock);
            }
            Ok(None) => {}
            Err(why) => {
                self.sources.unread.push(why);
                // What the table states cannot be read as rows, so no
                // protocol rests on it; its longest still bounds the holds.
                if let Some(l) = &mut self.terms.middleware_locks {
                    l.protocol = None;
                    l.locks = None;
                }
            }
        }
    }

    /// The RMW `process` runs, where known.
    pub fn rmw_of(&self, process: &str) -> Option<&str> {
        self.process_rmw.get(process).map(String::as_str)
    }

    /// Name, for each CPU, why its real-time processes' middleware locks
    /// are not analysable there (#124 C).
    pub fn set_lock_reasons(&mut self, reasons: BTreeMap<u32, Vec<String>>) {
        self.lock_reasons = reasons;
    }

    /// [`Self::lock_blocking`] on one CPU: where the locks are plain (or
    /// their protocol unstated) and the bound is withheld, the reason names
    /// what each real-time process there lacks (#124 C). No verdict changes.
    pub fn lock_blocking_on(&self, cpu: u32) -> Blocking {
        let mut b = self.lock_blocking();
        let plain = self
            .terms
            .middleware_locks
            .as_ref()
            .is_none_or(|l| matches!(l.protocol, None | Some(Protocol::None)));
        if let (true, Fact::Missing(m), Some(lines)) =
            (plain, &b.longest, self.lock_reasons.get(&cpu))
        {
            b.longest = Fact::Missing(super::lock_reasons::explain(m, lines));
        }
        b
    }

    /// A middleware lock is charged once per job only under a protocol that
    /// bounds it so.
    pub fn lock_blocking(&self) -> Blocking {
        const WHAT: &str = "a lock in the middleware";
        let Some(lock) = &self.terms.middleware_locks else {
            return Blocking {
                name: WHAT.into(),
                longest: Fact::Missing(
                    "how long the middleware holds a lock a real-time thread needs, and under \
                     which protocol: `terms.middleware_locks`"
                        .into(),
                ),
            };
        };
        let name = format!("{WHAT} ({})", lock.source);
        let longest = match lock.protocol {
            Some(Protocol::Ceiling | Protocol::Stack) => Fact::Known(nanos(&lock.longest)),
            Option::None => Fact::Missing(
                "the protocol of the middleware's locks (`terms.middleware_locks.protocol`): \
                 its longest hold bounds a thread's wait only under a ceiling or stack protocol"
                    .into(),
            ),
            Some(Protocol::Plain) => Fact::Missing(
                "a bound on waiting for the middleware's plain locks: only where \
                 `terms.middleware_locks.locks` lists the takers of each, all on one CPU at one \
                 priority, is there none"
                    .into(),
            ),
            Some(Protocol::Inherit) => Fact::Missing(
                "a bound on waiting for the middleware's locks: under priority inheritance a \
                 job can wait once per lock and per lower-priority thread, which the terms do \
                 not count"
                    .into(),
            ),
            Some(Protocol::None) => Fact::Missing(
                "a bound on waiting for the middleware's locks: with no locking protocol a \
                 thread holding one can be preempted by any other, so the wait is unbounded"
                    .into(),
            ),
        };
        Blocking { name, longest }
    }

    /// The middleware's locks as a certificate states them: how long one is
    /// held, where they follow a priority ceiling and none is taken inside
    /// another. `Err` with what keeps a lock that [`Self::lock_blocking`]
    /// charges from being stated; `None` where it charges nothing.
    pub fn ceiling_lock(&self) -> Option<Result<Ns, &'static str>> {
        let lock = self.terms.middleware_locks.as_ref()?;
        let longest = nanos(&lock.longest);
        if longest == 0 {
            return None;
        }
        match (lock.protocol?, lock.nested) {
            (Protocol::Ceiling, Some(false)) => Some(Ok(longest)),
            (Protocol::Ceiling, Some(true)) => Some(Err(NESTED_TRUE)),
            (Protocol::Ceiling, None) => Some(Err(NESTED_UNSTATED)),
            (Protocol::Stack, _) => Some(Err(
                "the certificate states it only under `protocol: ceiling`, not `stack`",
            )),
            (Protocol::Plain | Protocol::Inherit | Protocol::None, _) => None,
        }
    }

    /// Whether each lock is stated (`terms.middleware_locks.locks`), or all
    /// of them as one of [`Self::ceiling_lock`].
    pub fn locks_stated(&self) -> bool {
        self.terms
            .middleware_locks
            .as_ref()
            .is_some_and(|l| l.locks.is_some())
    }

    /// The stated locks on `cpu`, whose real-time threads are `here`. `Err`
    /// names what keeps a wait for one from having a bound. `None` where the
    /// locks are not stated one by one.
    pub fn locks_on(&self, cpu: u32, here: &[OnCpu]) -> Option<Result<StatedLocks, String>> {
        let lock = self.terms.middleware_locks.as_ref()?;
        let rows = lock.locks.as_ref()?;
        Some(self.judge_locks(lock, rows, cpu, here))
    }

    fn judge_locks(
        &self,
        lock: &Lock,
        rows: &[LockRow],
        cpu: u32,
        here: &[OnCpu],
    ) -> Result<StatedLocks, String> {
        let plain = lock.protocol == Some(Protocol::Plain);
        let of = |name: &str| here.iter().find(|t| t.name == name);
        let mut out = StatedLocks {
            plain,
            nested: lock.nested == Some(true),
            blocking: 0,
            locks: Vec::new(),
            unproved: match lock.nested {
                Some(false) => None,
                // No taker ever waits for a plain lock taken on one level,
                // whatever it holds already.
                Some(true) if plain => None,
                Some(true) => Some(NESTED_TRUE),
                None => Some(NESTED_UNSTATED),
            },
        };
        for l in rows {
            let key = &l.key;
            // A lock no process of this CPU takes delays nothing here.
            if !l.takers.iter().any(|t| {
                here.iter()
                    .any(|h| member_of(h.name) == member_of(&t.thread))
            }) {
                continue;
            }
            let mut takers: Vec<(&OnCpu, Ns)> = Vec::new();
            for t in &l.takers {
                let Some(thread) = of(&t.thread) else {
                    return Err(format!(
                        "a bound on waiting for {key}: {} takes it, and is not a real-time \
                         thread the plan or `terms.middleware_threads.threads` puts on CPU {cpu}",
                        t.thread
                    ));
                };
                takers.push((thread, nanos(&t.section)));
            }
            let most = takers.iter().map(|(t, _)| t.priority).max().unwrap_or(0);
            if plain {
                if let Some((t, _)) = takers.iter().find(|(t, _)| t.priority != most) {
                    return Err(format!(
                        "a bound on waiting for {key}: it is a plain lock, and {} at priority {} \
                         takes it beside a thread at priority {most}, so a thread between them \
                         can preempt its holder",
                        t.name, t.priority
                    ));
                }
            } else {
                match l.ceiling {
                    Some(c) if c < most => {
                        return Err(format!(
                            "a bound on waiting for {key}: its ceiling, {c}, is below priority \
                             {most} of a thread that takes it"
                        ));
                    }
                    Some(c) if c > most => {
                        return Err(format!(
                            "a bound on waiting for {key}: its ceiling, {c}, is above its most \
                             urgent taker's priority {most}, which would delay threads that \
                             never take it; that delay is not analysed"
                        ));
                    }
                    _ => {}
                }
                // A thread above the ceiling waits for none; one at or below
                // it, at most once for a holder less urgent than the ceiling.
                let longest = takers
                    .iter()
                    .filter(|(t, _)| t.priority < most)
                    .map(|(_, s)| *s)
                    .max()
                    .unwrap_or(0);
                out.blocking = out.blocking.max(longest);
            }
            out.locks.push(StatedLock {
                takers: takers
                    .into_iter()
                    .map(|(t, s)| (t.name.to_string(), s))
                    .collect(),
            });
        }
        // A process whose middleware takes no lock is not one anything
        // measured: what it takes is not known.
        if let Some(t) = here.iter().find(|t| {
            !rows
                .iter()
                .any(|l| l.takers.iter().any(|k| k.thread == t.name))
        }) {
            return Err(format!(
                "which of the middleware's locks {} takes: `terms.middleware_locks.locks` lists \
                 it for none (a thread that takes none is a taker with `section: 0us`)",
                t.name
            ));
        }
        // A plain lock inside another can wait where one alone does not.
        if let (true, Some(why)) = (plain, out.unproved) {
            return Err(format!(
                "a bound on waiting for the middleware's plain locks: {why}"
            ));
        }
        Ok(out)
    }

    /// The middleware's threads, where the terms state each.
    pub fn middleware_rows(&self) -> Option<&[ThreadRow]> {
        self.terms.middleware_threads.as_ref()?.threads.as_deref()
    }

    /// The interrupts on one real-time CPU, above everything: the platform
    /// file's rows, each a load of its own, else the `--host` term.
    pub fn interrupt_loads(&self) -> Vec<Load> {
        if !self.platform_interrupts.is_empty() {
            return self.platform_interrupts.clone();
        }
        vec![load(
            self.clock,
            "interrupts",
            &self.terms.interrupts,
            "interrupt time on the CPU: measure it with `rtla osnoise` and state \
             `terms.interrupts`",
        )]
    }

    /// The CPU time of the middleware's own threads on one real-time CPU,
    /// where the terms state it for all of them together. Where they state
    /// each thread ([`Self::middleware_rows`]) it is missing here: an analysis
    /// that takes the sum has none.
    pub fn middleware_load(&self) -> Load {
        if self.middleware_rows().is_some() {
            return Load {
                name: MIDDLEWARE_NAME.into(),
                above: None,
                also: Vec::new(),
                work: Fact::Missing(
                    "CPU time of the middleware's own threads together: \
                     `terms.middleware_threads.threads` states each one, which only the analysis \
                     of a CPU whose threads are all pinned to it counts"
                        .into(),
                ),
                after: None,
            };
        }
        load(
            self.clock,
            MIDDLEWARE_NAME,
            &self
                .terms
                .middleware_threads
                .as_ref()
                .and_then(|m| m.work()),
            "CPU time of the middleware's own threads, which have their node's priority: \
             `terms.middleware_threads`",
        )
    }

    /// Whether the kernel has a deadline server for ordinary work on each CPU
    /// (6.12 and later).
    pub fn has_fair_server(&self) -> bool {
        self.release().is_some_and(|r| r >= (6, 12))
    }

    /// What delays every thread again and again, except the throttle.
    pub fn loads(&self) -> Vec<Load> {
        let mut out = self.interrupt_loads();
        out.push(self.middleware_load());
        if self.has_fair_server() {
            let (cost, period) = FAIR_SERVER;
            let mut server = Load {
                name: FAIR_SERVER_NAME.into(),
                above: None,
                also: Vec::new(),
                // It can run at the end of one period and the start of the next.
                work: Fact::Known((
                    cost,
                    Arrival {
                        period,
                        jitter: period - cost,
                    },
                )),
                after: None,
            };
            on_clock(&mut server, self.clock);
            out.push(server);
        }
        out
    }
}

/// `load` as `clock` has it. Its jitter stays as stated: the count of its
/// events in a window grows by no more than its shorter spacing gives.
fn on_clock(load: &mut Load, clock: HostClock) {
    let known = match &mut load.work {
        Fact::Known(w) => Some(w),
        Fact::Missing(_) => None,
    };
    for (cost, arrival) in known.into_iter().chain(&mut load.also) {
        *cost = clock.cpu(*cost);
        arrival.period = clock.spacing(arrival.period);
    }
}

/// [`Host::middleware_load`]'s name.
pub const MIDDLEWARE_NAME: &str = "the middleware's threads";

fn nanos(d: &Duration) -> Ns {
    d.as_nanos().max(0) as Ns
}

/// The key a blocking term is listed under in [`Host::render_sources`].
fn key_name(key: &str) -> &'static str {
    match key {
        "kernel_blocking" => "kernel_blocking",
        _ => "interrupts_off_max",
    }
}

fn show_longest(l: &Longest) -> String {
    show_longest_of(&l.longest)
}

fn show_longest_of(d: &Duration) -> String {
    d.to_string()
}

fn show_threads(m: &MiddlewareThreads) -> String {
    match (m.work(), &m.threads) {
        (Some(w), _) => show_work(&w),
        (None, rows) => format!("{} threads one by one", rows.iter().flatten().count()),
    }
}

fn show_work(w: &Work) -> String {
    match w.pairs() {
        Ok(p) => p
            .iter()
            .map(|(c, per)| format!("{c} in {per}"))
            .collect::<Vec<_>>()
            .join(", "),
        Err(why) => why.into(),
    }
}

/// rlm's interfering work as a `--host` term: a rate-limited term is a
/// `cost` in any `window`; a sporadic one a `cost` every
/// `min_interarrival` with its stated `jitter`, absent meaning missing.
fn platform_work(w: &hf::Work, src: impl Fn(&hf::Term) -> String) -> Result<Work, String> {
    match w {
        hf::Work::RateLimited { cost, window, .. } => Ok(Work {
            cost: Some(cost.bound(Role::Cost).ok_or("states no `cost.max`")?),
            period: Some(
                window
                    .bound(Role::Spacing)
                    .ok_or("states no `window.min`")?,
            ),
            windows: None,
            source: src(cost),
            jitter: None,
        }),
        hf::Work::Sporadic {
            cost,
            min_interarrival,
            jitter,
            ..
        } => Ok(Work {
            cost: Some(cost.bound(Role::Cost).ok_or("states no `cost.max`")?),
            period: Some(
                min_interarrival
                    .bound(Role::Spacing)
                    .ok_or("states no `min_interarrival.min`")?,
            ),
            windows: None,
            source: src(cost),
            jitter: Some(
                jitter
                    .as_ref()
                    .and_then(|j| j.bound(Role::Cost))
                    .ok_or("states no `jitter`, which is missing, not 0")?,
            ),
        }),
    }
}

fn name(what: &str, term: &Option<Longest>) -> String {
    match term {
        Some(t) => format!("{what} ({})", t.source),
        None => what.into(),
    }
}

fn longest(term: &Option<Longest>, missing: &str) -> Fact<Ns> {
    match term {
        Some(t) => Fact::Known(nanos(&t.longest)),
        None => Fact::Missing(missing.into()),
    }
}

fn load(clock: HostClock, what: &str, term: &Option<Work>, missing: &str) -> Load {
    // Each pair's cost can fall at the end of one period and the start of the
    // next. `read` refused a term with no pair.
    let pairs: Vec<(Ns, Arrival)> = term
        .iter()
        .flat_map(|t| {
            let jitter = t.jitter.as_ref().map(nanos);
            t.pairs()
                .unwrap_or_default()
                .into_iter()
                .map(move |p| (p, jitter))
        })
        .map(|((c, p), jitter)| {
            let (cost, period) = (nanos(&c), nanos(&p));
            (
                cost,
                Arrival {
                    period,
                    jitter: jitter.unwrap_or(period.saturating_sub(cost)),
                },
            )
        })
        .collect();
    let mut out = Load {
        name: match term {
            Some(t) => format!("{what} ({})", t.source),
            None => what.into(),
        },
        above: None,
        also: pairs.iter().skip(1).copied().collect(),
        work: match pairs.first() {
            Some(w) => Fact::Known(*w),
            None => Fact::Missing(missing.into()),
        },
        after: None,
    };
    on_clock(&mut out, clock);
    out
}

/// The longest hold of a middleware lock that the platform file a model
/// was resolved with states for `target` (`measured.<target>.middleware_locks`),
/// with where it is stated: what a run judges its holds against (play_launch
/// #124). The file is found among the model's `meta.inputs`, as written or
/// under one of `bases`, and must still have the hash it had when the model
/// was resolved. `Ok(None)`: the model was resolved with no platform file for
/// `target`, or that file states no longest. `Err`: a reason the stated value
/// cannot be read, for the reader.
pub fn stated_lock_longest(
    model: &ros_launch_manifest_model::SystemModel,
    target: &str,
    bases: &[&Path],
) -> Result<Option<(Ns, String)>, String> {
    use sha2::Digest as _;
    let suffix = format!(".system.{target}.yaml");
    let inputs: Vec<&ros_launch_manifest_model::InputHash> = model
        .meta
        .inputs
        .iter()
        .filter(|i| i.path.ends_with(&suffix))
        .collect();
    if inputs.is_empty() {
        return Ok(None);
    }
    // Every candidate of every such input; the one whose content has the
    // hash the model recorded for it is the file it was resolved with.
    let mut changed = None;
    let mut found = None;
    'inputs: for input in &inputs {
        let written = Path::new(&input.path);
        let candidates: Vec<std::path::PathBuf> = if written.is_absolute() {
            vec![written.to_path_buf()]
        } else {
            bases.iter().map(|b| b.join(written)).collect()
        };
        for path in candidates {
            let Ok(bytes) = std::fs::read(&path) else {
                continue;
            };
            if format!("{:x}", sha2::Sha256::digest(&bytes)) == input.sha256 {
                found = Some(path);
                break 'inputs;
            }
            changed.get_or_insert(path);
        }
    }
    let Some(path) = found else {
        return Err(match changed {
            Some(path) => format!(
                "{} has changed since the model was resolved",
                path.display()
            ),
            None => format!(
                "the platform file the model was resolved with ({}) was not found",
                inputs
                    .iter()
                    .map(|i| i.path.as_str())
                    .collect::<Vec<_>>()
                    .join(", ")
            ),
        });
    };
    let file = ros_launch_manifest_sched::parse_platform_file(&path)
        .map_err(|e| format!("{} could not be read: {e}", path.display()))?;
    Ok(Host::for_search(target, &file.measured)
        .lock_longest()
        .map(|(ns, source)| (ns, format!("{source} in {}", path.display()))))
}

// ---- The middleware transport (#628 P2) ----
//
// The platform file states the transport the real-time processes use
// (`realization.middleware.transport`) and the message size and rate its
// cost was measured for (`measured.<target>.middleware_transport`, also
// `terms.middleware_transport` in a `--host` file, which wins). The plan's
// figures for the transport hold only up to these; a run applies the
// transport and flags a real-time topic past either bound
// (`rt_transport_unmeasured`). Kept apart from the lock and thread terms.

/// See [`Host::run_facts`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct RunFacts {
    pub nested: Option<bool>,
    pub participants: Option<u32>,
    pub graph_changes: Option<(u32, Ns)>,
}

/// The measured range, read.
#[derive(Debug, Clone, PartialEq)]
pub struct MiddlewareTransport {
    pub max_message_bytes: u64,
    pub max_rate_hz: f64,
    /// The run that measured it, and how many samples.
    pub run: String,
}

fn transport_range(b: &hf::MiddlewareTransportBounds) -> MiddlewareTransport {
    let run = b.run.clone().unwrap_or_default();
    MiddlewareTransport {
        max_message_bytes: b.max_message.bytes(),
        max_rate_hz: b.max_rate_hz,
        run: match b.n {
            Some(n) => format!("{run}, n = {n}"),
            None => run,
        },
    }
}

impl Host {
    /// What the `--host` terms state that a run's `single_level_locks`
    /// records without judging (#628 P3): whether a middleware lock may be
    /// taken inside another, the most participants, and the graph-change
    /// curve `(max, in)`.
    pub fn run_facts(&self) -> RunFacts {
        let threads = self.terms.middleware_threads.as_ref();
        RunFacts {
            nested: self.terms.middleware_locks.as_ref().and_then(|l| l.nested),
            participants: threads.and_then(|t| t.participants).map(|p| p.max),
            graph_changes: threads
                .and_then(|t| t.graph_changes.as_ref())
                .map(|g| (g.max, nanos(&g.within))),
        }
    }

    /// The size and rate the real-time processes' transport was measured
    /// for: a `--host` file's, else the platform file's.
    pub fn middleware_transport(&self) -> Option<MiddlewareTransport> {
        self.terms
            .middleware_transport
            .as_ref()
            .or(self.platform_transport.as_ref())
            .map(transport_range)
    }
}

/// What the platform file states about the real-time processes' middleware.
pub type StatedTransport = (
    Option<ros_launch_manifest_types::realization::MiddlewareTransport>,
    Option<MiddlewareTransport>,
    String,
);

/// What the platform file a model was resolved with states about the
/// real-time processes' middleware for `target`: the transport
/// (`realization.middleware.transport`), the range it was measured for
/// (`measured.<target>.middleware_transport`), and the file's path. The file
/// is found as [`stated_lock_longest`] finds it.
pub fn stated_transport(
    model: &ros_launch_manifest_model::SystemModel,
    target: &str,
    bases: &[&Path],
) -> Result<Option<StatedTransport>, String> {
    let Some(path) = resolved_platform_file(model, target, bases)? else {
        return Ok(None);
    };
    stated_transport_in(&path, target).map(Some)
}

/// What the platform file at `path` states about the real-time processes'
/// middleware for `target`, for a verb with no model (`run`).
pub fn stated_transport_in(path: &Path, target: &str) -> Result<StatedTransport, String> {
    let file = ros_launch_manifest_sched::parse_platform_file(path)
        .map_err(|e| format!("{} could not be read: {e}", path.display()))?;
    let transport = file
        .realization
        .as_ref()
        .and_then(|r| r.middleware)
        .and_then(|m| m.transport);
    let range = file
        .measured
        .targets
        .get(target)
        .and_then(|t| t.middleware_transport.as_ref())
        .map(transport_range);
    Ok((transport, range, path.display().to_string()))
}

/// The platform file for `target` among the model's `meta.inputs`, as
/// written or under one of `bases`, with the hash the model recorded.
/// `stated_lock_longest` does the same lookup; the two are to be one
/// function once both have landed.
fn resolved_platform_file(
    model: &ros_launch_manifest_model::SystemModel,
    target: &str,
    bases: &[&Path],
) -> Result<Option<std::path::PathBuf>, String> {
    use sha2::Digest as _;
    let suffix = format!(".system.{target}.yaml");
    let inputs: Vec<&ros_launch_manifest_model::InputHash> = model
        .meta
        .inputs
        .iter()
        .filter(|i| i.path.ends_with(&suffix))
        .collect();
    if inputs.is_empty() {
        return Ok(None);
    }
    let mut changed = None;
    for input in &inputs {
        let written = Path::new(&input.path);
        let candidates: Vec<std::path::PathBuf> = if written.is_absolute() {
            vec![written.to_path_buf()]
        } else {
            bases.iter().map(|b| b.join(written)).collect()
        };
        for path in candidates {
            let Ok(bytes) = std::fs::read(&path) else {
                continue;
            };
            if format!("{:x}", sha2::Sha256::digest(&bytes)) == input.sha256 {
                return Ok(Some(path));
            }
            changed.get_or_insert(path);
        }
    }
    Err(match changed {
        Some(path) => format!(
            "{} has changed since the model was resolved",
            path.display()
        ),
        None => format!(
            "the platform file the model was resolved with ({}) was not found",
            inputs
                .iter()
                .map(|i| i.path.as_str())
                .collect::<Vec<_>>()
                .join(", ")
        ),
    })
}

#[cfg(test)]
mod transport_tests {
    use super::*;

    #[test]
    fn the_transports_measured_range_is_read_as_ros_contract_writes_it() {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("t.yaml");
        std::fs::write(
            &file,
            "terms:\n  middleware_transport: { max_message: 38B, max_rate: 50Hz, \
             run: \"host118 r\", source: measured, n: 4218 }\n",
        )
        .unwrap();
        let h = Host::read(&[&file]).unwrap();
        assert_eq!(
            h.middleware_transport(),
            Some(MiddlewareTransport {
                max_message_bytes: 38,
                max_rate_hz: 50.0,
                run: "host118 r, n = 4218".into(),
            })
        );
        assert!(h.render_sources().contains("middleware_transport"));
        for (bad, why) in [
            (
                "max_message: 38, max_rate: 50Hz, run: r, source: stated",
                "a bare number",
            ),
            (
                "max_message: 38B, max_rate: 50Hz, run: r, source: measured",
                "no `n`",
            ),
            (
                "max_message: 0B, max_rate: 50Hz, run: r, source: stated",
                "0B",
            ),
        ] {
            std::fs::write(
                &file,
                format!("terms:\n  middleware_transport: {{ {bad} }}\n"),
            )
            .unwrap();
            assert!(Host::read(&[&file]).is_err(), "{why} is refused");
        }
    }

    /// #628 P3: the participant ceiling and the graph-change curve are read
    /// beside the lock terms' `nested`, and a block that states only them
    /// states no work of the middleware's threads.
    #[test]
    fn the_stated_facts_a_runs_single_level_premise_is_judged_against_are_read() {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("t.yaml");
        std::fs::write(
            &file,
            "terms:\n  middleware_threads: { source: design, participants: { max: 12 }, \
             graph_changes: { max: 1, in: 10s } }\n  middleware_locks: { longest: 40us, \
             source: x, protocol: plain, nested: true }\n",
        )
        .unwrap();
        let h = Host::read(&[&file]).unwrap();
        assert_eq!(
            h.run_facts(),
            RunFacts {
                nested: Some(true),
                participants: Some(12),
                graph_changes: Some((1, 10_000_000_000)),
            }
        );
        assert!(h.middleware_rows().is_none());
        assert_eq!(Host::default().run_facts(), RunFacts::default());
        std::fs::write(
            &file,
            "terms:\n  middleware_threads: { source: d, participants: { max: 12, min: 1 } }\n",
        )
        .unwrap();
        assert!(Host::read(&[&file]).is_err(), "an unknown key is refused");
    }

    /// The platform file's two keys, found through the model it resolved.
    #[test]
    fn the_platform_files_transport_and_range_are_read_for_the_run() {
        use sha2::Digest as _;
        let dir = tempfile::tempdir().unwrap();
        let text = "target: posix\npriority_assignment: manual\nrealization:\n  middleware:\n    \
                    transport: udpv4\nmeasured:\n  posix:\n    middleware_transport: \
                    { max_message: 1KiB, max_rate: 50Hz, run: probe, source: measured, n: 9 }\n";
        std::fs::write(dir.path().join("b.system.posix.yaml"), text).unwrap();
        let mut model = ros_launch_manifest_model::SystemModel::default();
        model
            .meta
            .inputs
            .push(ros_launch_manifest_model::InputHash {
                path: "b.system.posix.yaml".into(),
                sha256: format!("{:x}", sha2::Sha256::digest(text.as_bytes())),
            });
        let (t, range, _) = stated_transport(&model, "posix", &[dir.path()])
            .unwrap()
            .expect("found");
        assert_eq!(
            t,
            Some(ros_launch_manifest_types::realization::MiddlewareTransport::Udpv4)
        );
        assert_eq!(range.map(|r| r.max_message_bytes), Some(1024));
        assert_eq!(stated_transport(&model, "nros", &[dir.path()]), Ok(None));
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// play_launch #124: a run reads the stated longest hold from the
    /// platform file its model was resolved with, unchanged.
    #[test]
    fn a_runs_stated_lock_longest_is_the_models_platform_files() {
        use sha2::Digest as _;
        let dir = tempfile::tempdir().unwrap();
        let text = "target: posix\npriority_assignment: manual\nmeasured:\n  posix:\n    \
                    middleware_locks: { max: 30us, source: measured, n: 1000, run: probe }\n";
        std::fs::write(dir.path().join("b.system.posix.yaml"), text).unwrap();
        let mut model = ros_launch_manifest_model::SystemModel::default();
        model
            .meta
            .inputs
            .push(ros_launch_manifest_model::InputHash {
                path: "b.system.posix.yaml".into(),
                sha256: format!("{:x}", sha2::Sha256::digest(text.as_bytes())),
            });
        let (ns, source) = stated_lock_longest(&model, "posix", &[dir.path()])
            .unwrap()
            .unwrap();
        assert_eq!(ns, 30_000);
        assert!(
            source.contains("measured.posix.middleware_locks"),
            "{source}"
        );
        // Not found, or changed since: a reason, never a value.
        assert!(stated_lock_longest(&model, "posix", &[]).is_err());
        std::fs::write(
            dir.path().join("b.system.posix.yaml"),
            text.replace("30us", "300us"),
        )
        .unwrap();
        let e = stated_lock_longest(&model, "posix", &[dir.path()]).unwrap_err();
        assert!(e.contains("has changed"), "{e}");
        // The file with the recorded hash is taken, wherever it is among the
        // candidates.
        let other = tempfile::tempdir().unwrap();
        std::fs::write(other.path().join("b.system.posix.yaml"), text).unwrap();
        let (ns, _) = stated_lock_longest(&model, "posix", &[dir.path(), other.path()])
            .unwrap()
            .unwrap();
        assert_eq!(ns, 30_000);
        // No platform file for the target: nothing stated.
        assert_eq!(stated_lock_longest(&model, "nros", &[dir.path()]), Ok(None));
    }

    pub(crate) fn host(text: &[&str]) -> eyre::Result<Host> {
        let dir = tempfile::tempdir().unwrap();
        let files: Vec<_> = text
            .iter()
            .enumerate()
            .map(|(i, t)| {
                let p = dir.path().join(format!("{i}.yaml"));
                std::fs::write(&p, t).unwrap();
                p
            })
            .collect();
        Host::read(&files)
    }

    pub(crate) fn model(release: &str, rt: bool, runtime: i64) -> String {
        format!(
            "{{\"host\":{{\"facts\":{{\"kernel_release\":{{\"value\":\"{release}\",\"from\":\"x\"}},\
             \"kernel_version\":{{\"value\":\"#1 SMP {}\"}},\"rt_runtime_us\":{{\"value\":\"{runtime}\"}},\
             \"rt_period_us\":{{\"value\":\"1000000\"}},\"cpus_online\":{{\"value\":\"0-2,5\"}}}}}},\
             \"weaknesses\":[]}}",
            if rt { "PREEMPT_RT" } else { "PREEMPT_DYNAMIC" }
        )
    }

    pub(crate) const TERMS: &str = "terms:\n  \
         kernel_blocking: { longest: 100us, source: rtla timerlat }\n  \
         interrupts: { cost: 50us, period: 10ms, source: rtla osnoise }\n  \
         middleware_threads: { cost: 100us, period: 10ms, source: measured }\n  \
         middleware_locks: { longest: 20us, source: measured, protocol: ceiling }\n";

    fn missing(h: &Host) -> usize {
        let b = h.blocking();
        let l = h.loads();
        b.iter()
            .filter(|b| matches!(b.longest, Fact::Missing(_)))
            .count()
            + l.iter()
                .filter(|l| matches!(l.work, Fact::Missing(_)))
                .count()
    }

    #[test]
    fn a_kernel_without_preempt_rt_has_no_bound_whatever_was_measured() {
        let old = host(&[&model("5.15.0-176", false, 950_000), TERMS]).unwrap();
        assert_eq!(missing(&old), 1);
        let rt = host(&[&model("6.12.3-rt", true, 950_000), TERMS]).unwrap();
        assert_eq!(missing(&rt), 0);
        assert_eq!(missing(&Host::default()), 4);
    }

    #[test]
    fn the_kernel_release_decides_between_throttle_and_server() {
        let of = |r, runtime| host(&[&model(r, true, runtime)]).unwrap();
        let old = of("6.8.0-138-generic", 950_000);
        assert_eq!(old.throttle(), Some((950 * MS, 1_000 * MS)));
        assert_eq!(old.loads().len(), 2);
        let new = of("6.12.0", 950_000);
        assert_eq!((new.throttle(), new.loads().len()), (None, 3));
        assert_eq!(of("6.8.0", -1).throttle(), None, "switched off");
        assert_eq!(old.cpus(), Some(vec![0, 1, 2, 5]));
    }

    /// A lock's longest hold bounds the wait only under a ceiling or stack
    /// protocol; otherwise the wait is named as missing, never charged once.
    #[test]
    fn a_middleware_lock_is_charged_once_only_under_a_bounding_protocol() {
        let rt = model("6.12.3-rt", true, 950_000);
        let lock = |p: &str| {
            let terms = TERMS.replace(", protocol: ceiling", p);
            let h = host(&[&rt, &terms]).unwrap();
            h.lock_blocking().longest
        };
        assert!(matches!(lock(", protocol: ceiling"), Fact::Known(20_000)));
        assert!(matches!(lock(", protocol: stack"), Fact::Known(20_000)));
        for (p, why) in [
            ("", "the protocol of the middleware's locks"),
            (", protocol: inherit", "priority inheritance"),
            (", protocol: none", "unbounded"),
        ] {
            match lock(p) {
                Fact::Missing(m) => assert!(m.contains(why), "{p}: {m}"),
                Fact::Known(n) => panic!("{p}: charged {n} ns"),
            }
        }
        let bad = TERMS.replace("protocol: ceiling", "protocol: mutex");
        assert!(host(&[&rt, &bad]).is_err());
    }

    #[test]
    fn a_file_that_says_nothing_or_misspells_a_term_is_refused() {
        assert!(host(&["{}"]).unwrap_err().to_string().contains("neither"));
        assert!(host(&["terms: { kernel_blocking_us: 3 }"]).is_err());
        let zero = "terms: { interrupts: { cost: 1us, period: 0us, source: x } }";
        assert!(host(&[zero]).is_err());
    }

    /// The middleware's threads and locks listed one by one (#620): what a
    /// row leaves out, states twice or states against another key is refused.
    #[test]
    fn a_listed_thread_or_lock_that_cannot_be_read_is_refused() {
        let good = "terms: { middleware_threads: { source: x, threads: [\
             { name: \"/a#rx\", cpu: 2, priority: 30, cost: 1us, period: 1ms, jitter: 0us }, \
             { name: \"/a#tx\", cpu: 2, priority: 30, cost: 1us, period: 1ms, jitter: 0us }] }, \
             middleware_locks: { longest: 40us, source: x, protocol: ceiling, nested: false, \
             locks: [{ key: shm, ceiling: 30, takers: [{ thread: \"/a\", section: 40us }, \
             { thread: \"/a#rx\", section: 1us }] }] } }";
        let h = host(&[good]).unwrap();
        assert_eq!(h.middleware_rows().unwrap()[1].member(), "/a");
        assert!(h.locks_stated());
        // Together they have no one load: only an analysis of each counts them.
        assert!(matches!(h.middleware_load().work, Fact::Missing(_)));
        for (from, to, says) in [
            (
                "threads: [",
                "cost: 1us, period: 1ms, threads: [",
                "states both `threads:` and",
            ),
            ("/a#tx", "/a#rx", "lists /a#rx twice"),
            ("/a#tx", "/a", "names `/a`, not `<member>#<thread>`"),
            ("period: 1ms", "period: 0ms", "`period` is not positive"),
            (", jitter: 0us", "", "missing field `jitter`"),
            (", priority: 30", "", "missing field `priority`"),
            ("section: 40us", "section: 41us", "past the `longest`"),
            (", section: 40us", "", "missing field `section`"),
            (
                "\"/a#rx\", section",
                "\"/a\", section",
                "shm lists /a twice",
            ),
            (
                "protocol: ceiling",
                "protocol: plain",
                "states a `ceiling` without `protocol: ceiling`",
            ),
            (
                "protocol: ceiling",
                "protocol: inherit",
                "need `protocol: plain` or `ceiling`",
            ),
            (
                "locks: [",
                "locks: [{ key: shm, takers: [{ thread: \"/a\", section: 1us }] }, ",
                "lists shm twice",
            ),
            (
                "locks: [",
                "locks: [{ key: other, takers: [] }, ",
                "other lists no taker",
            ),
        ] {
            let bad = good.replace(from, to);
            assert_ne!(bad, good, "{says}");
            let e = host(&[&bad]).unwrap_err().to_string();
            assert!(e.contains(says), "{says}: {e}");
        }
    }

    /// #161: a term may list several windows; the first is the load's pair,
    /// the rest are charged beside it. A term stating both forms, or none,
    /// is refused, and so is a list for the parameter services, which are
    /// one more callback.
    #[test]
    fn a_host_term_may_state_several_windows() {
        let terms = "terms: { middleware_threads: { windows: [{ cost: 1666us, period: 10ms }, \
                     { cost: 3882us, period: 100ms }], source: trace } }";
        let h = host(&[terms]).unwrap();
        let mw = h
            .loads()
            .into_iter()
            .find(|l| l.name.starts_with("the middleware"))
            .unwrap();
        let pair = |cost: Ns, period: Ns| {
            (
                cost,
                Arrival {
                    period,
                    jitter: period - cost,
                },
            )
        };
        assert_eq!(mw.work, Fact::Known(pair(1_666_000, 10 * MS)));
        assert_eq!(mw.also, vec![pair(3_882_000, 100 * MS)]);
        for bad in [
            "terms: { interrupts: { cost: 1us, period: 1ms, windows: [], source: x } }",
            "terms: { interrupts: { windows: [], source: x } }",
            "terms: { interrupts: { source: x } }",
            "terms: { interrupts: { windows: [{ cost: 1us, period: 0us }], source: x } }",
            "terms: { parameter_services: { windows: [{ cost: 1us, period: 1ms }, \
             { cost: 2us, period: 3ms }], source: x } }",
        ] {
            assert!(host(&[bad]).is_err(), "{bad}");
        }
    }

    /// The platform file's `measured.posix` (#235), parsed as rlm parses it.
    pub(crate) fn platform(yaml: &str) -> HostTerms {
        serde_yaml_ng::from_str(yaml).expect("host terms")
    }

    pub(crate) fn with_platform(files: &[&str], yaml: &str) -> Host {
        let dir = tempfile::tempdir().unwrap();
        let paths: Vec<_> = files
            .iter()
            .enumerate()
            .map(|(i, t)| {
                let p = dir.path().join(format!("{i}.yaml"));
                std::fs::write(&p, t).unwrap();
                p
            })
            .collect();
        let terms = platform(yaml);
        Host::read_with(&paths, Some(("posix", &terms))).unwrap()
    }

    /// #680: what the host adds is in CPU time, so each term takes the skew
    /// longer on the host's clock and comes that much closer, and the kernel's
    /// share for real-time work can pass sooner. The host as stated is not
    /// changed: a run is judged by it.
    #[test]
    fn every_term_takes_the_stated_skew_longer() {
        let terms = "terms:\n  \
             kernel_release_latency: { longest: 100us, source: t }\n  \
             kernel_blocking: { longest: 50us, source: t }\n  \
             interrupts: { windows: [{ cost: 50us, period: 10ms }, { cost: 200us, period: \
             100ms }], source: t }\n  \
             middleware_threads: { source: t, threads: [{ name: \"/a#rx\", cpu: 2, priority: 5, \
             cost: 100us, period: 10ms, jitter: 0us }] }\n  \
             middleware_locks: { longest: 20us, source: t, protocol: ceiling, nested: false }\n  \
             release_overhead: { longest: 10us, source: t }\n  \
             executor_handoff: { longest: 30us, source: t }\n  \
             parameter_services: { cost: 1ms, period: 100ms, source: t }\n";
        let host = host(&[&model("6.8.0-rt", true, 950_000), terms]).unwrap();
        let clock = HostClock {
            drift: None,
            cost_skew: Some(100_000_000),
        };
        let on = host.on_clock(clock);
        fn known<T>(f: Fact<T>) -> T {
            match f {
                Fact::Known(x) => x,
                Fact::Missing(m) => panic!("{m}"),
            }
        }
        let costs = |h: &Host| {
            let mut out = vec![
                known(h.release_latency()),
                known(h.release_overhead().0),
                known(h.executor_handoff().0),
                h.parameter_services().unwrap().0,
                h.ceiling_lock().unwrap().unwrap(),
                h.middleware_rows().unwrap()[0].cost(),
            ];
            out.extend(h.sections().into_iter().map(|b| known(b.longest)));
            out.extend(h.blocking().into_iter().map(|b| known(b.longest)));
            for l in h.interrupt_loads() {
                out.extend(
                    [known(l.work).0]
                        .into_iter()
                        .chain(l.also.iter().map(|w| w.0)),
                );
            }
            out
        };
        let (plain, longer) = (costs(&host), costs(&on));
        assert!(
            plain.len() >= 9 && plain.iter().all(|c| *c > 0),
            "{plain:?}"
        );
        let tenth: Vec<Ns> = plain.iter().map(|c| c + c / 10).collect();
        assert_eq!(longer, tenth);
        let gaps = |h: &Host| {
            let mut out = vec![
                h.parameter_services().unwrap().1.period,
                h.middleware_rows().unwrap()[0].arrival().period,
            ];
            for l in h.interrupt_loads() {
                let of = |w: &(Ns, Arrival)| w.1.period;
                out.extend(
                    [of(&known(l.work))]
                        .into_iter()
                        .chain(l.also.iter().map(of)),
                );
            }
            out
        };
        let closer: Vec<Ns> = gaps(&host).iter().map(|p| p - p / 10).collect();
        assert_eq!(gaps(&on), closer);
        assert_eq!(host.throttle(), Some((950_000_000, 1_000_000_000)));
        assert_eq!(on.throttle(), Some((863_636_363, 1_000_000_000)));

        // The platform file's own sections, and each taker of a stated lock.
        let sections =
            |h: &Host| -> Vec<Ns> { h.sections().into_iter().map(|b| known(b.longest)).collect() };
        let platform = with_platform(
            &[&model("6.8.0-rt", true, -1)],
            "kernel_blocking: { max: 30us, source: stated, run: vendor }\n",
        );
        assert_eq!(sections(&platform.on_clock(clock)), [33_000]);
    }

    const PLATFORM: &str = "\
kernel_release_latency: { max: 80us, source: measured, n: 1000, run: timerlat 24h }
kernel_blocking: { max: 30us, source: stated, run: vendor }
interrupts:
  - name: nic
    handler: { max: 12us, source: measured, n: 100 }
    min_interarrival: { min: 1ms, source: measured, n: 100 }
middleware_threads:
  cost: { max: 2ms, source: measured, n: 10 }
  window: { min: 100ms, source: measured, n: 10 }
  above: all
overheads:
  release: { max: 46us, source: measured, run: play_launch measure }
  context_switch: { included_in: kernel_release_latency, run: in each sample }
";

    #[test]
    fn the_platform_files_terms_are_charged_when_no_host_file_states_them() {
        let h = with_platform(&[&model("6.12.1", true, -1)], PLATFORM);
        assert_eq!(h.release_latency(), Fact::Known(80_000));
        let loads = h.loads();
        let nic = loads
            .iter()
            .find(|l| l.name.starts_with("interrupt nic"))
            .unwrap();
        assert_eq!(
            nic.work,
            Fact::Known((
                12_000,
                Arrival {
                    period: 1_000_000,
                    jitter: 0
                }
            ))
        );
        assert!(
            !loads.iter().any(|l| l.name == "interrupts"),
            "the rows replace the missing interrupts term"
        );
        let threads = loads
            .iter()
            .find(|l| l.name.starts_with("the middleware's threads"))
            .unwrap();
        assert_eq!(
            threads.work,
            Fact::Known((
                2_000_000,
                Arrival {
                    period: 100_000_000,
                    jitter: 98_000_000
                }
            ))
        );
        let blocking = h.blocking();
        assert!(
            blocking
                .iter()
                .any(|b| b.name.contains("measured.posix.kernel_blocking")
                    && b.longest == Fact::Known(30_000))
        );
        let sources = h.render_sources();
        assert!(
            sources.contains("measured.posix.kernel_release_latency"),
            "{sources}"
        );
        let (cost, name) = h.release_overhead();
        assert_eq!(cost, Fact::Known(46_000));
        assert!(name.contains("measured.posix.overheads.release"), "{name}");
        assert!(!sources.contains("not used: measured.posix.overheads.release"));
        assert!(
            sources.contains("not used: measured.posix.overheads.context_switch"),
            "{sources}"
        );
        assert!(h.differences().is_empty());
    }

    /// #344: plans are compared with what the check will charge, and a missing
    /// fact is missing in both.
    #[test]
    fn plans_are_compared_with_the_release_overhead_the_platform_file_states() {
        let measured = |yaml: &str| {
            let mut m = ros_launch_manifest_types::measured::Measured::default();
            m.targets.insert("posix".into(), platform(yaml));
            Host::for_search("posix", &m).release_overhead().0
        };
        let stated = "overheads:\n  release: { max: 46us, source: stated, run: r }\n";
        assert_eq!(measured(stated), Fact::Known(46_000));
        assert!(matches!(measured("overheads: {}\n"), Fact::Missing(_)));
        // In another term only where that one is charged as CPU time.
        let inside =
            |term: &str| format!("overheads:\n  release: {{ included_in: {term}, run: r }}\n");
        let threads = "middleware_threads:\n  cost: { max: 2ms, source: stated }\n  \
                       window: { min: 100ms, source: stated }\n  above: all\n";
        let with = |term| measured(&format!("{threads}{}", inside(term)));
        assert_eq!(with("middleware_threads"), Fact::Known(0));
        assert!(matches!(
            measured(&inside("middleware_threads")),
            Fact::Missing(_)
        ));
        for term in ["interrupts", "kernel_release_latency", "parameter_services"] {
            assert!(matches!(with(term), Fact::Missing(_)), "{term}");
        }
        // `--host` replaces the term it was said to be in.
        let host = "terms:\n  middleware_threads: { cost: 1ms, period: 100ms, source: t }\n";
        let text = format!("{threads}{}", inside("middleware_threads"));
        let h = with_platform(&[&model("6.8.0-rt", true, -1), host], &text);
        assert!(matches!(h.release_overhead().0, Fact::Missing(_)));
        assert!(
            h.render_sources()
                .contains("said to be in `middleware_threads`")
        );
    }

    #[test]
    fn a_host_file_wins_and_a_different_value_is_shown_with_both() {
        let terms = "terms:\n  kernel_release_latency: { longest: 120us, source: timerlat }\n";
        let h = with_platform(&[&model("6.12.1", true, -1), terms], PLATFORM);
        assert_eq!(
            h.release_latency(),
            Fact::Known(120_000),
            "--host is charged"
        );
        let d = h.differences();
        assert_eq!(d.len(), 1, "{d:?}");
        assert!(d[0].contains("120us") && d[0].contains("80us"), "{d:?}");
        assert!(
            h.render_sources()
                .contains("kernel_release_latency   --host")
        );
        // Negative control: the same value is no difference.
        let same = "terms:\n  kernel_release_latency: { longest: 80us, source: timerlat }\n";
        let h = with_platform(&[&model("6.12.1", true, -1), same], PLATFORM);
        assert!(h.differences().is_empty(), "{:?}", h.differences());
    }

    #[test]
    fn a_sporadic_term_without_jitter_is_missing_not_zero() {
        let h = with_platform(
            &[&model("6.12.1", true, -1)],
            "middleware_threads:\n  cost: { max: 2ms, source: measured, n: 1 }\n  \
             min_interarrival: { min: 10ms, source: measured, n: 1 }\n  above: all\n",
        );
        let threads = h
            .loads()
            .into_iter()
            .find(|l| l.name.starts_with("the middleware's threads"))
            .unwrap();
        assert!(matches!(threads.work, Fact::Missing(_)));
        assert!(h.render_sources().contains("missing, not 0"));
        // With a jitter it is charged as stated.
        let h = with_platform(
            &[&model("6.12.1", true, -1)],
            "middleware_threads:\n  cost: { max: 2ms, source: measured, n: 1 }\n  \
             min_interarrival: { min: 10ms, source: measured, n: 1 }\n  \
             jitter: { max: 1ms, source: measured, n: 1 }\n  above: all\n",
        );
        let threads = h
            .loads()
            .into_iter()
            .find(|l| l.name.starts_with("the middleware's threads"))
            .unwrap();
        assert_eq!(
            threads.work,
            Fact::Known((
                2_000_000,
                Arrival {
                    period: 10_000_000,
                    jitter: 1_000_000
                }
            ))
        );
    }

    /// #372: the terms a Certified bound assumes are read from each term's
    /// `source`, whatever it says, and a term the host does not state is not
    /// named.
    #[test]
    fn stated_terms_name_each_term_by_its_source() {
        let terms = "terms:\n  \
             kernel_release_latency: { longest: 34us, source: \"cyclictest, four hours\" }\n  \
             interrupts: { cost: 428us, period: 10ms, source: \"rtla osnoise\" }\n  \
             middleware_threads: { cost: 1us, period: 20ms, source: \"ASSUMED per thread\" }\n";
        let h = host(&[&model("6.8.0-rt", true, -1), terms]).unwrap();
        assert_eq!(
            h.stated_terms(),
            [
                "how late the kernel wakes a real-time thread (cyclictest, four hours)",
                "interrupts (rtla osnoise)",
                "the middleware's own threads (ASSUMED per thread)",
            ]
        );
    }
}
