//! The premises of the response-time proof, read on the run
//! (`docs/design/linux-realization-map.md`, sections 3 and 5.3).
//!
//! `check --explain` calls a bound proved when its configuration's row names
//! rlm's `answer_sound` and the plan meets every premise it can show. Four
//! premises only a run can show: the kernel holds the planned priorities, no
//! budget limits real-time work, no callback suspends partway through, and no
//! run of one publishes several messages on a topic that releases another. A
//! fifth, `middleware_locks`, holds where every hold of a middleware lock in a
//! real-time process stayed within the stated longest (#124); `check
//! --against` asks for it only of bounds that rest on a stated longest. A
//! sixth, `callback_costs`, is judged node by node: no callback ran longer
//! than the execution time the analysis charges it (#437); `check
//! --against` asks it of the nodes a bound rests on. A seventh,
//! `single_level_locks`, is whether each real-time process kept the monitored
//! premise of ros-contract's single-level plain lock (#124 B, #138). `check
//! --against` asks for it only of a bound proved with plain middleware locks
//! (#620). No condition is raised for it.
//! Each is held, failed or unknown, and unknown is not held: a premise
//! nothing read lowers a proved bound just as a failed one does.
//!
//! The Health task writes them to `premises.json` with the window they were
//! read over, and opens an issue for each one that is not held.
//! `check --explain --against <run>` reads the file and lowers each proved
//! bound to bounded, naming the premise, or says it is backed for that run's
//! window only.

use super::{Condition, Severity, Subject};
use crate::{execution::sched_audit::Finding, interception::jobs::CallbackUse};
use serde::Serialize;
use std::{collections::BTreeMap, path::Path};

pub const FILE_NAME: &str = "premises.json";
/// The version of the file's layout, which `check --against` reads.
pub const FORMAT: u32 = 1;

/// The host reads the throttling premise needs, from the host model.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct HostReads {
    pub kernel_release: Option<String>,
    pub rt_runtime_us: Option<i64>,
    pub rt_period_us: Option<i64>,
}

impl HostReads {
    /// The reads from a host model.
    pub fn of(host: &crate::execution::host_model::HostModel) -> Self {
        let read = |name: &str| host.facts.get(name).and_then(|f| f.value.clone());
        HostReads {
            kernel_release: read("kernel_release"),
            rt_runtime_us: read("rt_runtime_us").and_then(|v| v.trim().parse().ok()),
            rt_period_us: read("rt_period_us").and_then(|v| v.trim().parse().ok()),
        }
    }

    /// Whether these reads leave the throttling premise worse off than
    /// `other`'s: failed is worse than unknown, unknown than held.
    pub fn worse_than(&self, other: &HostReads) -> bool {
        let rank = |r: &HostReads| match throttling(Some(r)).status {
            Status::Held => 0,
            Status::Unknown | Status::NotJudged => 1,
            Status::Failed => 2,
        };
        rank(self) > rank(other)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Status {
    Held,
    Failed,
    Unknown,
    /// A part that rests on a stated fact the run does not read (#628 P3:
    /// `--host terms.middleware_{locks,threads}`): the run records what it
    /// saw, `check --explain --against <run> --host <terms>` judges it.
    /// Never read as held.
    #[serde(rename = "not_judged")]
    NotJudged,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Premise {
    /// `priorities`, `throttling`, `suspension`, `single_publish` or
    /// `message_order` or `middleware_locks`.
    pub premise: &'static str,
    pub status: Status,
    /// What was read, in a sentence.
    pub detail: String,
    /// `middleware_locks` only: the longest counted hold over every
    /// real-time process, ns. Written only where every one was measured
    /// completely, so `check --against` can judge it against the longest it
    /// states, which may not be the one the run read.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub largest_ns: Option<u64>,
    /// `middleware_locks` only: the longest the run judged against, ns.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub stated_ns: Option<u64>,
    /// `callback_costs` only: each real-time node's own status, so `check
    /// --against` lowers only the bounds that rest on a node's costs
    /// (#437). `None` where no callback was reported (interception off).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub nodes: Option<BTreeMap<String, NodePremise>>,
    /// `single_level_locks` only: each real-time process's parts.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub processes: Option<BTreeMap<String, Vec<Part>>>,
    /// `single_level_locks` only: the parts of the run as a whole, which
    /// rest on stated facts (#628 P3): the participants in the domain and
    /// the graph changes.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub run_parts: Option<Vec<Part>>,
    /// `single_level_locks` only: when each graph change after startup was
    /// seen, ms since the epoch, to the Health task's reading (every
    /// `AUDIT_PERIOD`), for `check --against` to judge the stated curve.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub graph_changes_unix_ms: Option<Vec<u64>>,
    /// `single_level_locks` only: the longest time between two readings,
    /// ms, never less than `AUDIT_PERIOD`. A graph change's time is its
    /// reading's, so two changes may have been this much closer than their
    /// times say; `check --against` widens the stated curve's `in` by it.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reading_interval_ms: Option<u64>,
    /// `single_level_locks` only: the run window by window (#628 P3).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub windows: Option<Vec<PremiseWindow>>,
    /// `dispatch_lag` and `cluster_interrupts` only (#653): whether every
    /// wait or interrupt was counted. An incomplete figure refutes nothing
    /// and backs nothing: `check --against` reads it as unknown.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub complete: Option<bool>,
    /// `cluster_interrupts` only: how time was added up over a window,
    /// `binned` (fixed bins, with the busiest two adjacent ones beside the
    /// busiest one, which is never less than the busiest sliding window).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub window: Option<&'static str>,
    /// `dispatch_lag` only: each timed thread.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub threads: Option<Vec<LagThreadPremise>>,
    /// `cluster_interrupts` only: what the run saw.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub interrupts: Option<InterruptsPremise>,
    /// `pool_confined` only: each pinned pool's readings (#694).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pools: Option<Vec<crate::execution::irq_confinement::PoolState>>,
    /// `publish_not_before_best` only: by real-time node, how soon after a
    /// run's start its callbacks published on a topic that releases a
    /// real-time node (#718).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub offsets: Option<BTreeMap<String, NodeOffsets>>,
}

/// One node's publishes on topics that release a real-time node (#718).
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize)]
pub struct NodeOffsets {
    /// The least time from a run's start to a message it sent, ns; `None`
    /// where no run sent one.
    pub least_ns: Option<u64>,
    /// Messages its threads sent outside any run of a callback.
    pub outside: u64,
}

/// One thread's dispatch lag (#653).
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct LagThreadPremise {
    pub tid: u32,
    /// The member whose process it is; `None` where the audit no longer has
    /// it (the process ended).
    pub member: Option<String>,
    /// Its affinity at its last wakeup, and the plan's CPUs for it where
    /// they are known. An affinity that is not the plan's is reported, and
    /// its lag is about that set, not the plan's.
    pub cpus: Vec<u32>,
    pub planned_cpus: Option<Vec<u32>>,
    pub affinity_changes: u64,
    pub waits: u64,
    pub starved: u64,
    pub starved_at_wake: u64,
    pub longest_ns: u64,
    /// Its waits that found the table full and were not timed: above 0, its
    /// figure is incomplete.
    pub untimed: u64,
    pub complete: bool,
}

/// The interrupt time on the planned clusters' CPUs (#653).
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct InterruptsPremise {
    /// The bins' width, ns.
    pub bin_ns: u64,
    /// Each source: `hard`, `soft`, `thread` (irq/N), `ksoftirqd`,
    /// `ktimers`, with its number where it has one.
    pub sources: Vec<InterruptSource>,
    /// Each cluster CPU's busiest bin and busiest two adjacent bins.
    pub cpus: Vec<InterruptCpu>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct InterruptSource {
    pub kind: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub number: Option<u32>,
    pub count: u64,
    pub longest_ns: u64,
    pub total_ns: u64,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct InterruptCpu {
    pub cpu: u32,
    pub total_ns: u64,
    pub busiest_bin_ns: u64,
    pub busiest_pair_ns: u64,
}

/// A span of the run over which `single_level_locks` read the same:
/// consecutive readings with the same phase, the same live status and the
/// same parts broken are one window.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct PremiseWindow {
    pub start_unix_ms: u64,
    pub end_unix_ms: u64,
    /// `startup` (before the plan's first release: no bound covers it),
    /// `steady` or `graph_change`.
    pub phase: &'static str,
    /// The parts the run judges itself: `held`, `failed`, `unknown`, or
    /// `excluded` in startup.
    pub live: &'static str,
    /// What broke a failed window, or left an unknown one unshown.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub broken: Vec<String>,
    /// The parts that rest on a stated fact are never judged here.
    pub stated: &'static str,
    /// What those parts saw in the window.
    pub nested: u64,
    pub graph_changes: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub participants_max: Option<u32>,
}

/// One part of `single_level_locks` for one process: held, failed (not
/// held, with the evidence) or unknown (with why).
#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
pub struct Part {
    pub part: &'static str,
    pub status: Status,
    pub detail: String,
    /// A `not_judged` part's figure, for `check --against` (#628 P3): the
    /// nested takes, the most participants seen, the graph changes.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub count: Option<u64>,
}

/// One node's part of the `callback_costs` premise.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct NodePremise {
    pub status: Status,
    pub detail: String,
}

/// What the `middleware_locks` premise is read from (#124).
#[derive(Debug, Clone, Default)]
pub struct LockInputs {
    /// `interception.locks` is on.
    pub measuring: bool,
    /// The real-time processes whose holds are measured.
    pub expected: Vec<String>,
    pub now: Option<crate::interception::locks::LocksNow>,
    /// The stated longest hold and where it is stated, `None` when nothing
    /// states one, or why it could not be read.
    pub stated: Option<Result<Option<(u64, String)>, String>>,
    /// The holder's CPU time is kept (`interception.locks: cpu`).
    pub cpu_time: bool,
    /// The CPUs the plan pins each real-time process to, as the audit has
    /// entered them (`sched_audit::planned_cpus`).
    pub cpus: Vec<crate::execution::sched_audit::PlannedCpus>,
    /// What each real-time process has open, read back from its mappings
    /// (#628 P2); empty before the first reading.
    pub transports: Vec<super::transport::ProcessTransport>,
    /// The participants in the domain, as Health's discovery source counts
    /// them; `None` before it was read.
    pub participants: Option<u32>,
}

/// The stated longest hold this run judges against, read once at the start
/// (`ros::host_terms::stated_lock_longest`).
static STATED: std::sync::OnceLock<Result<Option<(u64, String)>, String>> =
    std::sync::OnceLock::new();

pub fn set_stated_lock_longest(stated: Result<Option<(u64, String)>, String>) {
    let _ = STATED.set(stated);
}

/// Where a model's relative `meta.inputs` may be found: the directories its
/// verb knows (the model file's, the launch file's bringup root).
static BASES: std::sync::OnceLock<Vec<std::path::PathBuf>> = std::sync::OnceLock::new();

pub fn set_input_bases(bases: Vec<std::path::PathBuf>) {
    let _ = BASES.set(bases);
}

/// The bases `set_input_bases` gave, the platform file named on the command
/// line's directory, and the working directory.
pub fn input_bases(explicit: Option<&Path>) -> Vec<std::path::PathBuf> {
    let mut out: Vec<std::path::PathBuf> = BASES.get().cloned().unwrap_or_default();
    out.extend(explicit.and_then(Path::parent).map(Path::to_path_buf));
    out.extend(std::env::current_dir().ok());
    out
}

impl LockInputs {
    /// This run's: what the interception task and `set_stated_lock_longest`
    /// published.
    pub fn of_run() -> Self {
        LockInputs {
            measuring: crate::interception::locks::is_measuring(),
            expected: crate::interception::locks::expected(),
            now: crate::interception::locks::latest(),
            stated: STATED.get().cloned(),
            cpu_time: crate::interception::locks::is_measuring_cpu(),
            cpus: crate::execution::sched_audit::planned_cpus(),
            transports: Vec::new(),
            participants: None,
        }
    }
}

#[derive(Debug, Serialize)]
struct File<'a> {
    format: u32,
    /// The window the premises were read over, in ms since the epoch: from
    /// the Health task's start to this write. A premise held in it says
    /// nothing of another run.
    run: Window,
    premises: &'a [Premise],
}

#[derive(Debug, Serialize)]
struct Window {
    start_unix_ms: u64,
    end_unix_ms: u64,
}

/// The premises, from one audit.
///
/// `planned` counts the real-time processes the audit compares; `expected`
/// is the real-time nodes whose callbacks the interceptor reports, `None`
/// when it reports none (interception off).
pub fn judge(
    findings: &[Finding],
    planned: usize,
    host: Option<&HostReads>,
    rows: &[CallbackUse],
    expected: Option<&[String]>,
    locks: &LockInputs,
    ties: &TieInputs,
) -> Vec<Premise> {
    let mut out = vec![
        priorities(findings, planned),
        throttling(host),
        suspension(rows, expected),
        single_publish(rows, expected),
        publish_not_before_best(rows, expected),
        message_order(rows, expected),
        middleware_locks(locks),
        single_level_locks(findings, locks),
    ];
    out.extend(ranked_ties(ties));
    out
}

/// The premise that a ranked executor yields to its equals before each look
/// (#661): `check`'s `RANKED_TIE_PREMISE`.
pub const RANKED_TIES: &str = "ranked_ties";

/// One warning per member whose ranked executor looked for work without
/// first yielding to its equals (#661), under SCHED_FIFO or SCHED_RR.
pub fn tie_conditions(ties: &TieInputs) -> Vec<Condition> {
    let mut by_member: BTreeMap<&str, Vec<String>> = BTreeMap::new();
    for t in &ties.tallies {
        if t.unyielded > 0 {
            by_member.entry(&t.member).or_default().push(format!(
                "thread {}: {} of {} looks without a yield",
                t.tid, t.unyielded, t.looks
            ));
        }
    }
    by_member
        .into_iter()
        .map(|(member, threads)| Condition {
            key: format!("rt_tie_unyielded:{member}"),
            kind: "rt_tie_unyielded",
            severity: Severity::Warning,
            subject: Subject {
                kind: "member",
                name: member.to_string(),
            },
            title: "a ranked executor does not yield to its equals before it looks for work"
                .to_string(),
            detail: format!(
                "{}. A thread of the same priority on its CPU waits until it has run every \
                 ready callback, which the response times do not count ({RANKED_TIES})",
                threads.join("; ")
            ),
            link: None,
        })
        .collect()
}

/// What the `ranked_ties` premise is read from (#661).
#[derive(Debug, Clone, Default)]
pub struct TieInputs {
    /// The members expected to run a ranked executor, and whether the run
    /// intercepts; `None` when the run has none.
    pub expected: Option<(std::collections::BTreeSet<String>, bool)>,
    /// The latest tally of each thread a ranked executor announced.
    pub tallies: Vec<crate::interception::ties::Tally>,
}

impl TieInputs {
    pub fn of_run() -> Self {
        TieInputs {
            expected: crate::interception::ties::expected().map(|(m, i)| (m.clone(), i)),
            tallies: crate::interception::ties::latest(),
        }
    }
}

/// Whether every ranked executor's thread yielded before each look under
/// SCHED_FIFO and SCHED_RR. Only the threads the executor announced are
/// judged: a ranked process has other threads that wait without a yield.
/// The interceptor counts only the looks of seconds that began and ended
/// under those policies, so looks before the schedule reached a thread,
/// under which the executor rightly does not yield, are not misses.
/// A member expected to run one that announced none is not shown. Absent
/// where the run has no ranked executor, since it is no premise of it.
fn ranked_ties(ties: &TieInputs) -> Option<Premise> {
    let (members, intercepted) = ties.expected.as_ref()?;
    if !intercepted {
        return Some(premise(
            RANKED_TIES,
            Status::Unknown,
            "the interceptor is off, so whether each ranked executor yields to its equals \
             before each look is not known"
                .to_string(),
        ));
    }
    let judged: Vec<&crate::interception::ties::Tally> =
        ties.tallies.iter().filter(|t| t.looks > 0).collect();
    let missed: Vec<String> = judged
        .iter()
        .filter(|t| t.unyielded > 0)
        .map(|t| {
            format!(
                "{} thread {} ({} of {} looks without a yield)",
                t.member, t.tid, t.unyielded, t.looks
            )
        })
        .collect();
    if !missed.is_empty() {
        return Some(premise(
            RANKED_TIES,
            Status::Failed,
            format!(
                "a ranked executor looked for work without first yielding to its equals: {}",
                missed.join(", ")
            ),
        ));
    }
    let silent: Vec<&str> = members
        .iter()
        .filter(|m| !ties.tallies.iter().any(|t| &t.member == *m))
        .map(String::as_str)
        .collect();
    if !silent.is_empty() {
        return Some(premise(
            RANKED_TIES,
            Status::Unknown,
            format!(
                "no ranked executor announced itself in {} (an older container, or \
                 `realtime.executor: stock`)",
                silent.join(", ")
            ),
        ));
    }
    let looks: u64 = judged.iter().map(|t| t.looks).sum();
    if looks == 0 {
        return Some(premise(
            RANKED_TIES,
            Status::Unknown,
            "no ranked executor under SCHED_FIFO or SCHED_RR has looked for work yet".to_string(),
        ));
    }
    Some(premise(
        RANKED_TIES,
        Status::Held,
        format!(
            "{} ranked executor thread(s) under SCHED_FIFO or SCHED_RR yielded before each of \
             {looks} looks",
            judged.len()
        ),
    ))
}

/// A premise recorded as evidence, with nothing beside its status and
/// detail (#714's accelerator premises).
pub(crate) fn evidence(premise: &'static str, status: Status, detail: String) -> Premise {
    self::premise(premise, status, detail)
}

fn premise(premise: &'static str, status: Status, detail: String) -> Premise {
    Premise {
        premise,
        status,
        detail,
        largest_ns: None,
        stated_ns: None,
        nodes: None,
        processes: None,
        run_parts: None,
        graph_changes_unix_ms: None,
        reading_interval_ms: None,
        windows: None,
        complete: None,
        window: None,
        threads: None,
        interrupts: None,
        pools: None,
        offsets: None,
    }
}

/// The premise that no device interrupt can run on two or more of a pinned
/// pool's CPUs (#694): format 11's `confined`, as ros-contract rules it
/// (#172, comment 8297886192, and nros 241's follow-up). A line's allowed
/// mask meeting two or more CPUs of the set in any reading, or its delivery
/// over the run doing so, fails it; an unreadable mask is not known. A line
/// allowed on one CPU of the set keeps it, and is listed for the
/// certificate to charge as an `above` entry there, as are the per-CPU
/// sources (the local timer, the IPIs), which it does not cover. Judged at
/// run time only, a warning under every `--sched-apply` mode: IRQ routing
/// is a premise of the proof, not part of the plan.
pub const POOL_CONFINED: &str = "pool_confined";

/// `pool_confined` from the run's readings; `None` without a pinned pool.
pub fn pool_confined(states: &[crate::execution::irq_confinement::PoolState]) -> Option<Premise> {
    if states.is_empty() {
        return None;
    }
    let cpus = |c: &[u32]| c.iter().map(u32::to_string).collect::<Vec<_>>().join(",");
    let mut parts = Vec::new();
    for st in states {
        let who = format!("{} on CPUs {}", st.members.join(", "), cpus(&st.cpus));
        if st.readings == 0 {
            parts.push(format!("{who}: not read"));
            continue;
        }
        let mut line = if st.failed() {
            let spanning: Vec<String> = st
                .spanning
                .iter()
                .map(|(l, c)| format!("irq {} {} on CPUs {}", l.irq, l.name, cpus(c)))
                .collect();
            format!(
                "{who}: may run on two or more of its CPUs: {}",
                spanning.join(", ")
            )
        } else if !st.unread.is_empty() {
            format!(
                "{who}: not known, the allowed CPUs of irq {} were unreadable",
                st.unread
                    .iter()
                    .map(u32::to_string)
                    .collect::<Vec<_>>()
                    .join(", ")
            )
        } else {
            format!("{who}: no device interrupt may run on two or more of its CPUs")
        };
        if !st.pinned.is_empty() {
            line += &format!(
                "; allowed on one of its CPUs, to be charged there: {}",
                st.pinned
                    .iter()
                    .map(|(l, c)| format!("irq {} {} on CPU {c}", l.irq, l.name))
                    .collect::<Vec<_>>()
                    .join(", ")
            );
        }
        parts.push(line);
    }
    let failed = states.iter().any(|s| s.failed());
    let held = states.iter().all(|s| s.held());
    let irqbalance = states.iter().any(|s| s.irqbalance);
    let per_cpu = states
        .first()
        .map(|s| s.per_cpu.join(", "))
        .unwrap_or_default();
    let detail = format!(
        "{}{}. The per-CPU sources ({per_cpu}) are on every CPU and are not covered by this \
         premise: the certificate must charge each on each CPU of the set",
        parts.join("; "),
        if irqbalance { "; irqbalance runs" } else { "" }
    );
    let status = if failed {
        Status::Failed
    } else if held {
        Status::Held
    } else {
        Status::Unknown
    };
    Some(Premise {
        pools: Some(states.to_vec()),
        ..premise(POOL_CONFINED, status, detail)
    })
}

/// The premise that a cluster's stated dispatch lag covers how late a
/// planned thread is dispatched (#653): `check`'s `DISPATCH_LAG_PREMISE`.
pub const DISPATCH_LAG: &str = "dispatch_lag";
/// The premise that a cluster's stated interrupt sources cover the
/// interrupt time on its CPUs (#653).
pub const CLUSTER_INTERRUPTS: &str = "cluster_interrupts";

/// What a dispatch-lag measurement run read (#653), and the plan's CPUs
/// for each real-time process.
pub struct DispatchInputs {
    pub lag: Option<crate::execution::cpu_watch::protocol::Lag>,
    pub planned: Vec<crate::execution::sched_audit::PlannedCpus>,
    /// play_launch's own process: planned for its monitor thread, which the
    /// CPU watch counts as the plan's, but no cluster's thread, so its waits
    /// are left out.
    pub own: u32,
}

impl DispatchInputs {
    pub fn of_run() -> Self {
        DispatchInputs {
            lag: crate::execution::cpu_watch::lag_latest(),
            planned: crate::execution::sched_audit::planned_cpus(),
            own: std::process::id(),
        }
    }
}

/// The two premises a dispatch-lag measurement run records (#653), none on
/// any other run. Both are `not_judged`: the run records what it saw, and
/// `check --explain --against <run>` judges it against the lag and the
/// interrupt sources the cluster's case states. A run can refute those; it
/// never confirms them.
pub fn dispatch(inputs: &DispatchInputs) -> Vec<Premise> {
    let Some(lag) = &inputs.lag else {
        return Vec::new();
    };
    let planned_of = |tid: u32| {
        inputs
            .planned
            .iter()
            .find(|p| p.tids.contains(&tid))
            .map(|p| (p.member.clone(), p.cpus.clone()))
    };
    let threads: Vec<LagThreadPremise> = lag
        .threads
        .iter()
        .filter(|t| t.process != inputs.own)
        .map(|t| {
            let (member, planned_cpus) = match planned_of(t.tid) {
                Some((m, c)) => (Some(m), c),
                None => (None, None),
            };
            LagThreadPremise {
                tid: t.tid,
                member,
                cpus: t.cpus.clone(),
                planned_cpus,
                affinity_changes: t.affinity_changes,
                waits: t.waits,
                starved: t.starved,
                starved_at_wake: t.starved_at_wake,
                longest_ns: t.max_ns,
                untimed: t.overflows,
                complete: t.overflows == 0,
            }
        })
        .collect();
    let complete =
        lag.thread_overflows == 0 && lag.high_cpu == 0 && threads.iter().all(|t| t.complete);
    let longest = threads.iter().map(|t| t.longest_ns).max();
    let off_plan: Vec<String> = threads
        .iter()
        .filter(|t| t.planned_cpus.as_ref().is_some_and(|p| *p != t.cpus))
        .map(|t| {
            format!(
                "thread {} ran on CPUs {:?}, not the plan's {:?}",
                t.tid,
                t.cpus,
                t.planned_cpus.as_deref().unwrap_or_default()
            )
        })
        .collect();
    let mut detail = match longest {
        Some(l) => format!(
            "{} thread(s) on CPU sets of more than one CPU, the longest dispatch lag {}",
            threads.len(),
            us(l)
        ),
        None => "no planned real-time thread on a CPU set of more than one CPU woke".into(),
    };
    if !complete {
        detail += &format!(
            "; incomplete: {} wait(s) found the table full, {} thread(s) found no place, {} \
             switch(es) on a CPU numbered 64 or above",
            lag.overflows, lag.thread_overflows, lag.high_cpu
        );
    }
    if !off_plan.is_empty() {
        detail += &format!("; {}", off_plan.join(", "));
    }
    let lag_premise = Premise {
        largest_ns: complete.then_some(longest).flatten(),
        complete: Some(complete),
        threads: Some(threads),
        ..premise(DISPATCH_LAG, Status::NotJudged, detail)
    };
    let sources: Vec<InterruptSource> = lag
        .interrupts
        .iter()
        .map(|i| InterruptSource {
            kind: i.kind.clone(),
            number: i.number,
            count: i.count,
            longest_ns: i.max_ns,
            total_ns: i.sum_ns,
        })
        .collect();
    let cpus: Vec<InterruptCpu> = lag
        .cpus
        .iter()
        .map(|c| InterruptCpu {
            cpu: c.cpu,
            total_ns: c.total_ns,
            busiest_bin_ns: c.busiest_bin_ns,
            busiest_pair_ns: c.busiest_pair_ns,
        })
        .collect();
    let irq_complete = lag.high_cpu == 0;
    let busiest = cpus.iter().map(|c| c.busiest_pair_ns).max().unwrap_or(0);
    let longest_handler = sources.iter().map(|s| s.longest_ns).max().unwrap_or(0);
    let irq_premise = Premise {
        complete: Some(irq_complete),
        window: Some("binned"),
        largest_ns: irq_complete.then_some(longest_handler),
        interrupts: Some(InterruptsPremise {
            bin_ns: lag.bin_ns,
            sources,
            cpus,
        }),
        ..premise(
            CLUSTER_INTERRUPTS,
            Status::NotJudged,
            format!(
                "the longest interrupt {} and the busiest two adjacent {} ms bins {} on the \
                 clusters' CPUs (threaded handlers, ksoftirqd and ktimers counted by their \
                 time on the CPU); evidence that can refute the stated sources, never confirm \
                 them",
                us(longest_handler),
                lag.bin_ns / 1_000_000,
                us(busiest)
            ),
        )
    };
    vec![lag_premise, irq_premise]
}

/// The premise of a single-level plain lock, recorded as evidence (#124 B).
pub const SINGLE_LEVEL_LOCKS: &str = "single_level_locks";

/// Whether each real-time process kept the monitored premise of
/// ros-contract's single-level plain lock (#138, `SingleLevelPlain`) over
/// the steady state and graph changes, part by part:
///
/// - `one_level`: every thread that held a middleware lock ran at one level;
/// - `one_cpu`: the plan pins the process to one CPU and the audit found no
///   thread off it (sampled every `AUDIT_PERIOD`);
/// - `not_shared`: no middleware lock it held lies in memory shared with
///   another process;
/// - `no_suspension`: no holder blocked off the CPU holding the lock, which
///   is only measured with `interception.locks: cpu`. A hold only preempted
///   on its own CPU keeps it held, since the analysis charges that time as
///   interference; one not told apart leaves it unknown;
/// - `no_cond_wait`: no condition wait while holding another middleware
///   lock (#628 P3);
/// - `transport`: the process maps no Fast DDS shared memory (#628 P2's
///   read-back);
/// - `nesting`: not judged here. The nested takes are recorded for `check
///   --against`, which reads `terms.middleware_locks.nested`;
/// - `no_yield`: no `sched_yield` while holding one;
/// - `waits_on_level`: every wait for one was on a thread of the process at
///   the waiter's level (#420's holder);
/// - `complete`: no hold was lost, since a lost hold hides from each part.
///
/// Each part is held, failed or unknown, or `not_judged` where it rests on
/// a stated fact the run does not read; so are the run's own parts, the
/// participants and the graph changes (`run_parts`). A process holds the
/// premise only where every part is held. The premise is held only where
/// every process does and nothing is left unjudged, and `not_judged` where
/// only stated facts are left: never held on facts it did not compare.
/// [`Windows`] records it window by window.
fn single_level_locks(findings: &[Finding], locks: &LockInputs) -> Premise {
    let unknown = |detail: String| premise(SINGLE_LEVEL_LOCKS, Status::Unknown, detail);
    if !locks.measuring {
        return unknown(
            "interception.locks is off, so which threads held the middleware's locks was not \
             measured"
                .to_string(),
        );
    }
    if locks.expected.is_empty() {
        return unknown("no real-time process has its lock holds measured".to_string());
    }
    let Some(now) = locks.now.as_ref().filter(|n| n.startup_completed) else {
        return unknown("the run has not completed startup, so no hold is steady yet".to_string());
    };
    let mut processes = BTreeMap::new();
    for member in &locks.expected {
        let p = now.processes.iter().find(|p| &p.member == member);
        processes.insert(member.clone(), parts(findings, locks, p));
    }
    let worst = |ps: &[Part]| {
        if ps.iter().any(|p| p.status == Status::Failed) {
            Status::Failed
        } else if ps.iter().any(|p| p.status == Status::Unknown) {
            Status::Unknown
        } else if ps.iter().any(|p| p.status == Status::NotJudged) {
            Status::NotJudged
        } else {
            Status::Held
        }
    };
    let by: Vec<(String, Status, &Vec<Part>)> = processes
        .iter()
        .map(|(m, ps)| (m.clone(), worst(ps), ps))
        .collect();
    let status = worst(
        &by.iter()
            .map(|(_, s, _)| Part {
                part: "",
                status: *s,
                detail: String::new(),
                count: None,
            })
            .collect::<Vec<_>>(),
    );
    let run_parts = run_parts(locks);
    // The run's own parts rest on stated facts only: they never make the
    // premise held, and never better than the processes'.
    let status = match status {
        Status::Held if run_parts.iter().any(|p| p.status == Status::NotJudged) => {
            Status::NotJudged
        }
        s => s,
    };
    let named = |s: Status| -> Vec<String> {
        by.iter()
            .filter(|(_, st, _)| *st == s)
            .map(|(m, _, ps)| {
                let which: Vec<String> = ps
                    .iter()
                    .filter(|p| p.status == s)
                    .map(|p| format!("{}: {}", p.part, p.detail))
                    .collect();
                format!("{m} ({})", which.join("; "))
            })
            .collect()
    };
    let detail = match status {
        Status::Held => format!(
            "all {} real-time process(es) kept every part: one level, one CPU, no shared lock, \
             no hold off the CPU, no yield while holding, every wait on their own level",
            by.len()
        ),
        Status::NotJudged => format!(
            "all {} real-time process(es) kept every part the run judges: one level, one CPU, \
             no shared lock, UDP only, no holder that slept, no condition wait in a section, no \
             yield while holding, every wait on their own level. Nesting, the participants and \
             the graph changes are not judged: needs --host (`check --explain --against <run> \
             --host <terms>`)",
            by.len()
        ),
        Status::Failed => format!("not held by {}", named(Status::Failed).join(", ")),
        Status::Unknown => format!("not shown for {}", named(Status::Unknown).join(", ")),
    };
    Premise {
        processes: Some(processes),
        run_parts: Some(run_parts),
        ..premise(SINGLE_LEVEL_LOCKS, status, detail)
    }
}

/// What a part that rests on a stated fact says it was not judged against.
const NEEDS_HOST: &str = "not judged: needs --host";

/// The parts of the run as a whole (#628 P3), each resting on a fact the
/// `--host` terms state: `terms.middleware_threads.participants.max` and
/// `.graph_changes: { max, in }`.
fn run_parts(locks: &LockInputs) -> Vec<Part> {
    let graph_changes = locks.now.as_ref().map(|n| n.graph_changes as u64);
    vec![
        Part {
            part: "participants",
            status: Status::NotJudged,
            detail: match locks.participants {
                Some(n) => format!(
                    "at most {n} participant(s) in the domain were seen; {NEEDS_HOST} \
                     (terms.middleware_threads.participants)"
                ),
                None => format!("the domain's participants were not read; {NEEDS_HOST}"),
            },
            count: locks.participants.map(u64::from),
        },
        Part {
            part: "graph_changes",
            status: Status::NotJudged,
            detail: match graph_changes {
                Some(n) => format!(
                    "{n} graph change(s) after startup; {NEEDS_HOST} \
                     (terms.middleware_threads.graph_changes)"
                ),
                None => format!("no lock reading yet; {NEEDS_HOST}"),
            },
            count: graph_changes,
        },
    ]
}

/// The parts of `single_level_locks` for one process, as `p` reports it.
fn parts(
    findings: &[Finding],
    locks: &LockInputs,
    p: Option<&crate::interception::locks::ProcessHold>,
) -> Vec<Part> {
    let part = |part, status, detail: String| Part {
        part,
        status,
        detail,
        count: None,
    };
    use Status::{Failed, Held, Unknown};
    let Some(p) = p else {
        return vec![part(
            "complete",
            Unknown,
            "the process reported no lock hold".into(),
        )];
    };
    let mut out = Vec::new();
    out.push(match p.lost {
        Some(n) => part(
            "complete",
            Unknown,
            format!("{n} hold(s) were not counted, and any part could rest on them"),
        ),
        None => part("complete", Held, "every hold was counted".into()),
    });
    let levels = &p.levels.levels;
    out.push(if levels.is_empty() {
        part(
            "one_level",
            Unknown,
            "no thread's hold of a middleware lock was counted yet".into(),
        )
    } else if levels.len() > 1 {
        let each: Vec<String> = levels
            .iter()
            .map(|(l, ts)| {
                format!(
                    "{} by {}",
                    l.as_deref().unwrap_or("an unread level"),
                    ts.join(", ")
                )
            })
            .collect();
        let status = if levels.keys().filter(|l| l.is_some()).count() > 1 {
            Failed
        } else {
            Unknown
        };
        part(
            "one_level",
            status,
            format!("middleware locks were held at {}", each.join("; ")),
        )
    } else {
        let (l, ts) = levels.iter().next().unwrap();
        match l {
            Some(l) => part(
                "one_level",
                Held,
                format!("{} thread(s) held middleware locks, all at {l}", ts.len()),
            ),
            None => part(
                "one_level",
                Unknown,
                format!("the level of {} was not read", ts.join(", ")),
            ),
        }
    });
    // The audit names a process as play_launch does, the interceptor by its
    // node: the one whose threads are the process's.
    let planned = locks.cpus.iter().find(|c| {
        p.levels
            .tids
            .iter()
            .any(|t| u32::try_from(*t).is_ok_and(|t| c.tids.contains(&t)))
    });
    let moved: Vec<String> = findings
        .iter()
        .filter(|f| planned.is_some_and(|c| c.member == f.member))
        .flat_map(|f| &f.deviations)
        .filter(|d| d.held.starts_with("cpus ") || d.planned.starts_with("cpus "))
        .map(|d| {
            format!(
                "{} ({}) on {}, planned {}",
                d.comm, d.tid, d.held, d.planned
            )
        })
        .collect();
    out.push(match planned.map(|c| &c.cpus) {
        None => part(
            "one_cpu",
            Unknown,
            "the audit has not entered the process".into(),
        ),
        Some(None) => part("one_cpu", Failed, "the plan pins it to no CPU".into()),
        Some(Some(cpus)) if cpus.len() != 1 => part(
            "one_cpu",
            Failed,
            format!("the plan pins it to CPUs {cpus:?}"),
        ),
        Some(Some(_)) if !moved.is_empty() => part("one_cpu", Failed, moved.join(", ")),
        Some(Some(cpus)) => part(
            "one_cpu",
            Held,
            format!(
                "every thread on CPU {}, as the audit read them every {} s",
                cpus[0],
                crate::execution::sched_audit::AUDIT_PERIOD.as_secs()
            ),
        ),
    });
    out.push(if p.levels.shared.is_empty() {
        part(
            "not_shared",
            Held,
            "no middleware lock it held lies in shared memory".into(),
        )
    } else {
        part(
            "not_shared",
            Failed,
            format!(
                "it held locks in shared memory: {}",
                p.levels.shared.join(", ")
            ),
        )
    });
    // #635 tells a hold its holder blocked in from one it was preempted in.
    // Preempted on its own CPU, the holder waited for more urgent work the
    // analysis charges anyway; blocked, it suspended holding the lock.
    out.push(if !locks.cpu_time {
        part(
            "no_suspension",
            Unknown,
            "a hold's time off the CPU is measured only with `interception.locks: cpu`".into(),
        )
    } else if p.off_cpu_blocked > 0 {
        part(
            "no_suspension",
            Failed,
            format!(
                "{} hold(s) in which the holder blocked, off the CPU holding the lock \
                 (`locks.json` names each lock and what its holder slept for)",
                p.off_cpu_blocked
            ),
        )
    } else if p.off_cpu > p.off_cpu_preempted {
        part(
            "no_suspension",
            Unknown,
            format!(
                "{} hold(s) spent more than 20 us off the CPU, and {} of them were not told \
                 apart as blocked or preempted",
                p.off_cpu,
                p.off_cpu - p.off_cpu_preempted
            ),
        )
    } else if p.off_cpu_preempted > 0 {
        part(
            "no_suspension",
            Held,
            format!(
                "no holder blocked; {} hold(s) were preempted on their own CPU, which the \
                 analysis charges as interference",
                p.off_cpu_preempted
            ),
        )
    } else {
        part(
            "no_suspension",
            Held,
            "no hold spent more than 20 us off the CPU".into(),
        )
    });
    out.push(if p.cond_waits_holding > 0 {
        part(
            "no_cond_wait",
            Failed,
            format!(
                "{} condition wait(s) made while holding another middleware lock: the section \
                 suspended",
                p.cond_waits_holding
            ),
        )
    } else {
        part(
            "no_cond_wait",
            Held,
            "no condition wait while holding a middleware lock".into(),
        )
    });
    // The transport the process uses, read back from its mappings (#628
    // P2), matched by its pid among the audit's threads.
    let transport = planned.and_then(|c| locks.transports.iter().find(|t| c.tids.contains(&t.pid)));
    out.push(match transport {
        None => part(
            "transport",
            Unknown,
            "its mappings were not read back yet".into(),
        ),
        Some(t) if t.shm_files > 0 => part(
            "transport",
            Failed,
            format!(
                "it maps {} Fast DDS shared-memory file(s): a lock there is taken by other \
                 processes, at other levels",
                t.shm_files
            ),
        ),
        Some(_) => part(
            "transport",
            Held,
            "it maps no Fast DDS shared memory: UDP only".into(),
        ),
    });
    out.push(Part {
        part: "nesting",
        status: Status::NotJudged,
        detail: format!(
            "{} middleware lock take(s) while holding another; {NEEDS_HOST} \
             (terms.middleware_locks.nested)",
            p.nested
        ),
        count: Some(p.nested),
    });
    out.push(match p.yields_holding {
        None => part(
            "no_yield",
            Unknown,
            "no count of yields while holding was read in the steady state".into(),
        ),
        Some(0) => part(
            "no_yield",
            Held,
            "no `sched_yield` while holding a middleware lock".into(),
        ),
        Some(n) => part(
            "no_yield",
            Failed,
            format!("{n} `sched_yield` call(s) while holding a middleware lock"),
        ),
    });
    let w = &p.levels;
    out.push(if !w.waits_elsewhere.is_empty() {
        part("waits_on_level", Failed, w.waits_elsewhere.join("; "))
    } else if !w.waits_unknown.is_empty() {
        let why: Vec<String> = w
            .waits_unknown
            .iter()
            .map(|(why, n)| format!("{n} with the holder {why}"))
            .collect();
        part(
            "waits_on_level",
            Unknown,
            format!("waits {}", why.join(", ")),
        )
    } else {
        part(
            "waits_on_level",
            Held,
            "every wait for a middleware lock was on a thread at the waiter's level".into(),
        )
    });
    out
}

/// The premises read from what the interceptor reported.
const FROM_EVENTS: &[&str] = &[
    "suspension",
    "single_publish",
    "message_order",
    "middleware_locks",
    CALLBACK_COSTS,
    SINGLE_LEVEL_LOCKS,
    PUBLISH_NOT_BEFORE_BEST,
];

/// Events lost from the interceptor (P22): each ring's count by its node's
/// name, as `interception::monitor` names it, and those no ring is known
/// for (#236).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Losses {
    pub by_ring: BTreeMap<String, u64>,
    pub unattributed: u64,
}

impl Losses {
    pub fn total(&self) -> u64 {
        self.by_ring.values().sum::<u64>() + self.unattributed
    }

    /// The losses that can touch what `member`'s own process reported: its
    /// ring's and the unattributed. A member no ring is named for (a node in
    /// a container, whose ring is the container's) is touched by all.
    pub fn of(&self, member: &str) -> u64 {
        match self.by_ring.get(member) {
            Some(n) => n + self.unattributed,
            None => self.total(),
        }
    }
}

/// With events lost from the interceptor's rings (P22), a premise read from
/// them that held may have held only because what broke it was lost: it is
/// unknown, saying so. A failed one stays failed, since what failed it was
/// seen. A premise judged node by node (`callback_costs`) reads each node's
/// own process alone, so a node is touched only by its own ring's losses and
/// the unattributed ones (#236); the premise as a whole by all of them.
pub fn after_loss(premises: &mut [Premise], losses: &Losses) {
    let lost = losses.total();
    if lost == 0 {
        return;
    }
    let why = |n: u64| {
        format!("; {n} event(s) were lost from the interceptor, so this is not shown (unverified)")
    };
    for p in premises
        .iter_mut()
        .filter(|p| FROM_EVENTS.contains(&p.premise))
    {
        if matches!(p.status, Status::Held | Status::NotJudged) {
            p.status = Status::Unknown;
            p.detail.push_str(&why(lost));
        }
        for (node, n) in p.nodes.iter_mut().flat_map(|n| n.iter_mut()) {
            let mine = losses.of(node);
            if n.status == Status::Held && mine > 0 {
                n.status = Status::Unknown;
                n.detail.push_str(&why(mine));
            }
        }
        // `single_level_locks`: each process's parts are read from its own
        // lock holds, so only its ring's losses and the unattributed ones
        // touch them (#236).
        for (member, parts) in p.processes.iter_mut().flat_map(|ps| ps.iter_mut()) {
            let mine = losses.of(member);
            for part in parts.iter_mut() {
                if part.status == Status::Held && mine > 0 {
                    part.status = Status::Unknown;
                    part.detail.push_str(&why(mine));
                }
            }
        }
    }
}

/// The windows of `single_level_locks`, kept across readings (#628 P3).
#[derive(Debug, Default)]
pub struct Windows {
    /// Per process, the counts at the last reading: holds blocked in,
    /// condition waits in a section, yields while holding, nested takes.
    last: BTreeMap<String, [u64; 4]>,
    last_graph_changes: u64,
    last_end_ms: Option<u64>,
    windows: Vec<PremiseWindow>,
    graph_changes_unix_ms: Vec<u64>,
    /// The longest time between two readings so far, ms.
    longest_gap_ms: u64,
}

/// Windows kept in the file; past this the oldest are merged into one.
const WINDOWS_KEPT: usize = 1000;

impl Windows {
    /// Add the reading that ends at `end_ms` to `single_level_locks` in
    /// `premises`, and write the windows so far into it.
    pub fn track(&mut self, premises: &mut [Premise], end_ms: u64, locks: &LockInputs) {
        let Some(p) = premises
            .iter_mut()
            .find(|p| p.premise == SINGLE_LEVEL_LOCKS)
        else {
            return;
        };
        let start_ms = self.last_end_ms.unwrap_or(end_ms);
        self.last_end_ms = Some(end_ms);
        self.longest_gap_ms = self.longest_gap_ms.max(end_ms.saturating_sub(start_ms));
        let now = locks.now.as_ref();
        let started = now.is_some_and(|n| n.startup_completed);
        let graph_changes = now.map_or(0, |n| n.graph_changes as u64);
        let new_changes = graph_changes.saturating_sub(self.last_graph_changes);
        self.last_graph_changes = graph_changes;
        let mut broken = Vec::new();
        let mut nested = 0;
        for h in now.map(|n| n.processes.as_slice()).unwrap_or_default() {
            if !locks.expected.contains(&h.member) {
                continue;
            }
            let counts = [
                h.off_cpu_blocked,
                h.cond_waits_holding,
                h.yields_holding.unwrap_or(0),
                h.nested,
            ];
            let last = self.last.insert(h.member.clone(), counts).unwrap_or([0; 4]);
            let d = |i: usize| counts[i].saturating_sub(last[i]);
            for (i, what) in [
                (0, "hold(s) in which the holder blocked"),
                (1, "condition wait(s) in a section"),
                (2, "yield(s) while holding"),
            ] {
                if d(i) > 0 {
                    broken.push(format!("{}: {} {what}", h.member, d(i)));
                }
            }
            nested += d(3);
        }
        // The parts that are not counts read as they stand.
        for (member, parts) in p.processes.iter().flat_map(|ps| ps.iter()) {
            for q in parts.iter().filter(|q| {
                q.status == Status::Failed
                    && !matches!(q.part, "no_suspension" | "no_cond_wait" | "no_yield")
            }) {
                broken.push(format!("{member}: {}: {}", q.part, q.detail));
            }
        }
        let unknown = matches!(p.status, Status::Unknown);
        let (phase, live) = if !started {
            ("startup", "excluded")
        } else if broken.is_empty() {
            (
                if new_changes > 0 {
                    "graph_change"
                } else {
                    "steady"
                },
                if unknown { "unknown" } else { "held" },
            )
        } else {
            (
                if new_changes > 0 {
                    "graph_change"
                } else {
                    "steady"
                },
                "failed",
            )
        };
        if unknown && live == "held" {
            broken.push(p.detail.clone());
        }
        if started && new_changes > 0 {
            self.graph_changes_unix_ms
                .extend(std::iter::repeat_n(end_ms, new_changes as usize));
        }
        let w = PremiseWindow {
            start_unix_ms: start_ms,
            end_unix_ms: end_ms,
            phase,
            live,
            broken,
            stated: NEEDS_HOST,
            nested,
            graph_changes: if started { new_changes } else { 0 },
            participants_max: locks.participants,
        };
        match self.windows.last_mut() {
            Some(l)
                if l.phase == w.phase
                    && l.live == w.live
                    && l.broken == w.broken
                    && l.end_unix_ms == w.start_unix_ms =>
            {
                l.end_unix_ms = w.end_unix_ms;
                l.nested += w.nested;
                l.graph_changes += w.graph_changes;
                l.participants_max = l.participants_max.max(w.participants_max);
            }
            _ => self.windows.push(w),
        }
        if self.windows.len() > WINDOWS_KEPT {
            let b = self.windows.remove(1);
            let a = &mut self.windows[0];
            a.end_unix_ms = b.end_unix_ms;
            a.nested += b.nested;
            a.graph_changes += b.graph_changes;
            a.participants_max = a.participants_max.max(b.participants_max);
            if a.phase != b.phase || a.live != b.live {
                a.phase = "merged";
                a.live = if a.live == "failed" || b.live == "failed" {
                    "failed"
                } else {
                    "unknown"
                };
                a.broken = vec!["older windows merged to keep the file bounded".into()];
            }
        }
        p.windows = Some(self.windows.clone());
        p.graph_changes_unix_ms = Some(self.graph_changes_unix_ms.clone());
        p.reading_interval_ms = Some(
            self.longest_gap_ms
                .max(crate::execution::sched_audit::AUDIT_PERIOD.as_millis() as u64),
        );
    }
}

/// The premise a run records for the stated execution times (#437).
pub const CALLBACK_COSTS: &str = "callback_costs";

/// No callback of a real-time node ran longer than the execution time the
/// response-time analysis charges it (#437). Judged node by node, on the
/// figures `interception::jobs` judged each callback against
/// (`ros::callback_figures`):
///
/// - failed: a callback judged against exactly what the analysis charges it
///   ran over it;
/// - unknown: a callback was judged against another figure (`budget_exact`
///   false), a callback the model names did not run (the node's timer, a
///   subscription of a path), no callback of the node ran, the run lost
///   events, or a callback may have been over it for time the kernel's clock
///   missed (`interception::cpu_gap`, #471);
/// - held: otherwise.
///
/// `figures` is the real-time nodes and their figures, `None` when the
/// interceptor reports no callbacks.
pub fn callback_costs(
    rows: &[CallbackUse],
    figures: Option<&std::collections::HashMap<String, crate::interception::jobs::Figures>>,
) -> Premise {
    let Some(figures) = figures else {
        return premise(
            CALLBACK_COSTS,
            Status::Unknown,
            "the interceptor reports no callbacks (interception is off), so whether one ran \
             longer than its stated execution time is not known"
                .to_string(),
        );
    };
    let mut nodes = BTreeMap::new();
    for (node, f) in figures {
        let rows: Vec<&CallbackUse> = rows
            .iter()
            .filter(|r| &r.node == node && r.callback != crate::interception::jobs::NOTHING)
            .collect();
        let over: Vec<String> = rows
            .iter()
            .filter(|r| r.budget_exact && r.over_budget > 0)
            .map(|r| {
                format!(
                    "{}: {} of {} runs over {:.0} us ({})",
                    r.callback,
                    r.over_budget,
                    r.runs,
                    r.budget_us.unwrap_or_default(),
                    r.budget_from.as_deref().unwrap_or("its figure")
                )
            })
            .collect();
        let mut unknown: Vec<String> = rows
            .iter()
            .filter(|r| !r.budget_exact)
            .map(|r| {
                format!(
                    "{} judged against {}",
                    r.callback,
                    r.budget_from.as_deref().unwrap_or("no figure")
                )
            })
            .collect();
        let ran = |callback: &str| rows.iter().any(|r| r.callback == callback && r.runs > 0);
        if f.timer.is_some() && !ran("timer") {
            unknown.push("its timer did not run".to_string());
        }
        for topic in f.topics.keys() {
            if !ran(&format!("message on {topic}")) {
                unknown.push(format!("no message on {topic} ran"));
            }
        }
        if rows.is_empty() {
            unknown.push("no callback ran".to_string());
        }
        for r in rows.iter().filter(|r| r.may_be_over > 0) {
            unknown.push(format!(
                "{}: {} of {} runs may have been over {:.0} us: this kernel's CPU clock can miss \
                 time (the host's \"CPU clock\" weakness names the remedy)",
                r.callback,
                r.may_be_over,
                r.runs,
                r.budget_us.unwrap_or_default()
            ));
        }
        if rows.iter().any(|r| r.order_lost) {
            unknown.push("the run lost events, so not every run was counted".to_string());
        }
        let (status, detail) = if !over.is_empty() {
            (Status::Failed, over.join("; "))
        } else if !unknown.is_empty() {
            (Status::Unknown, unknown.join("; "))
        } else {
            (
                Status::Held,
                format!(
                    "{} callback{} within {}",
                    rows.len(),
                    if rows.len() == 1 { "" } else { "s" },
                    if rows.len() == 1 {
                        "its figure"
                    } else {
                        "their figures"
                    }
                ),
            )
        };
        nodes.insert(node.clone(), NodePremise { status, detail });
    }
    let of = |s: Status| -> Vec<String> {
        nodes
            .iter()
            .filter(|(_, n)| n.status == s)
            .map(|(name, n)| format!("{name} ({})", n.detail))
            .collect()
    };
    let (status, detail) = if !of(Status::Failed).is_empty() {
        (
            Status::Failed,
            format!(
                "callbacks ran longer than the analysis charges them: {}",
                of(Status::Failed).join(", ")
            ),
        )
    } else if !of(Status::Unknown).is_empty() {
        (
            Status::Unknown,
            format!("not shown for {}", of(Status::Unknown).join(", ")),
        )
    } else {
        (
            Status::Held,
            format!(
                "every callback of {} real-time node{} ran within what the analysis charges it",
                nodes.len(),
                if nodes.len() == 1 { "" } else { "s" }
            ),
        )
    };
    Premise {
        nodes: Some(nodes),
        ..premise(CALLBACK_COSTS, status, detail)
    }
}

fn us(ns: u64) -> String {
    if ns < 1_000 {
        format!("{ns} ns")
    } else {
        format!("{:.1} us", ns as f64 / 1e3)
    }
}

/// Every counted hold of a middleware lock in a real-time process stayed
/// within the stated longest (#124). Counted: the steady state, and graph
/// changes once the run had one (`interception::locks::LocksNow`).
fn middleware_locks(locks: &LockInputs) -> Premise {
    let unknown = |detail: String| premise("middleware_locks", Status::Unknown, detail);
    if !locks.measuring {
        return unknown(
            "interception.locks is off, so how long the middleware held its locks was not \
             measured"
                .to_string(),
        );
    }
    if locks.expected.is_empty() {
        return unknown("no real-time process has its lock holds measured".to_string());
    }
    let Some(now) = locks.now.as_ref() else {
        return unknown("no real-time process has reported a lock hold yet".to_string());
    };
    // A process that never reported shows nothing: it is not 0.
    let silent: Vec<&str> = locks
        .expected
        .iter()
        .filter(|m| !now.processes.iter().any(|p| &p.member == *m))
        .map(String::as_str)
        .collect();
    if !silent.is_empty() {
        return unknown(format!(
            "no lock hold was reported by {}",
            silent.join(", ")
        ));
    }
    // With `interception.locks_processes: all`, the others report too; the
    // premise is the real-time processes'.
    let processes: Vec<&crate::interception::locks::ProcessHold> = now
        .processes
        .iter()
        .filter(|p| locks.expected.contains(&p.member))
        .collect();
    if !now.startup_completed {
        return unknown("the run has not completed startup, so no hold is steady yet".to_string());
    }
    let lost: Vec<&str> = processes
        .iter()
        .copied()
        .filter(|p| p.lost.is_some())
        .map(|p| p.member.as_str())
        .collect();
    if !lost.is_empty() {
        return unknown(format!(
            "holds were lost in {} (no slot left to count them), so the longest is not known",
            lost.join(", ")
        ));
    }
    // A process with no counted hold shows nothing yet: its holds wait a
    // few seconds for their phase to be known, and every DDS node takes
    // its locks all the time.
    let quiet: Vec<&str> = processes
        .iter()
        .copied()
        .filter(|p| p.largest_ns.is_none())
        .map(|p| p.member.as_str())
        .collect();
    if !quiet.is_empty() {
        return unknown(format!(
            "no steady hold of a middleware lock was counted yet for {}",
            quiet.join(", ")
        ));
    }
    let worst = processes
        .iter()
        .copied()
        .filter_map(|p| Some((p.largest_ns?, p)))
        .max_by_key(|(ns, _)| *ns);
    let counted = if now.graph_changes > 0 {
        format!(
            "in the steady state and {} graph change(s)",
            now.graph_changes
        )
    } else {
        "in the steady state".to_string()
    };
    let (largest, what) = match worst {
        Some((ns, p)) => (
            ns,
            format!(
                "{} held a middleware lock {}{} {counted}",
                p.member,
                us(ns),
                p.site
                    .as_deref()
                    .map(|s| format!(", taken at {s},"))
                    .unwrap_or_default()
            ),
        ),
        None => (0, format!("no middleware lock was held {counted}")),
    };
    let with = |status, detail: String, stated: Option<u64>| Premise {
        largest_ns: Some(largest),
        stated_ns: stated,
        ..premise("middleware_locks", status, detail)
    };
    match &locks.stated {
        Some(Ok(Some((stated, source)))) if largest > *stated => with(
            Status::Failed,
            format!("{what}, past the stated {} ({source})", us(*stated)),
            Some(*stated),
        ),
        Some(Ok(Some((stated, source)))) => with(
            Status::Held,
            format!("{what}, within the stated {} ({source})", us(*stated)),
            Some(*stated),
        ),
        Some(Err(why)) => with(
            Status::Unknown,
            format!("{what}; the stated longest was not read: {why}"),
            None,
        ),
        Some(Ok(None)) | None => with(
            Status::Unknown,
            format!(
                "{what}; no longest hold is stated (`measured.<target>.middleware_locks` in the \
                 platform file)"
            ),
            None,
        ),
    }
}

fn priorities(findings: &[Finding], planned: usize) -> Premise {
    let (status, detail) = if !findings.is_empty() {
        let members: Vec<&str> = findings.iter().map(|f| f.member.as_str()).collect();
        (
            Status::Failed,
            format!(
                "the kernel does not hold the planned schedule of {}",
                members.join(", ")
            ),
        )
    } else if planned == 0 {
        (
            Status::Unknown,
            "no real-time process has been compared with the plan yet".to_string(),
        )
    } else {
        (
            Status::Held,
            format!("all {planned} real-time process(es) hold their planned policy and priority"),
        )
    };
    premise("priorities", status, detail)
}

/// The release as (major, minor).
fn release(text: &str) -> Option<(u32, u32)> {
    let mut parts = text.split(|c: char| !c.is_ascii_digit());
    Some((parts.next()?.parse().ok()?, parts.next()?.parse().ok()?))
}

fn throttling(host: Option<&HostReads>) -> Premise {
    let (status, detail) = match host {
        None => (
            Status::Unknown,
            "the host model was not read, so whether a budget limits real-time work is not \
             known"
                .to_string(),
        ),
        Some(h) => match (
            h.kernel_release.as_deref().and_then(release),
            h.rt_runtime_us,
            h.rt_period_us,
        ) {
            (Some(r), _, _) if r >= (6, 12) => (
                Status::Failed,
                format!(
                    "kernel {}: its server for ordinary work is a budget on real-time work, and \
                     it was not read as off",
                    h.kernel_release.as_deref().unwrap_or("?")
                ),
            ),
            (Some(_), Some(-1), _) => (
                Status::Held,
                "real-time throttling is off (sched_rt_runtime_us = -1)".to_string(),
            ),
            (Some(_), Some(rt), Some(p)) if rt >= p => (
                Status::Held,
                format!("real-time throttling never engages (sched_rt_runtime_us {rt} of {p})"),
            ),
            (Some(_), Some(rt), Some(p)) => (
                Status::Failed,
                format!(
                    "real-time throttling is on (sched_rt_runtime_us {rt} of {p}); whether it \
                     engaged is not read"
                ),
            ),
            _ => (
                Status::Unknown,
                "the kernel release or sched_rt_runtime_us could not be read".to_string(),
            ),
        },
    };
    premise("throttling", status, detail)
}

fn suspension(rows: &[CallbackUse], expected: Option<&[String]>) -> Premise {
    let make = |status, detail| premise("suspension", status, detail);
    let Some(expected) = expected else {
        return make(
            Status::Unknown,
            "the interceptor reports no callbacks (interception is off), so whether one \
             suspended is not known"
                .to_string(),
        );
    };
    // An executor's wake-ups with nothing to run are no callback's (#280).
    let rows: Vec<&CallbackUse> = rows
        .iter()
        .filter(|r| r.callback != crate::interception::jobs::NOTHING)
        .collect();
    let blocked: Vec<String> = rows
        .iter()
        .filter(|r| r.blocked.is_some_and(|n| n > 0))
        .map(|r| format!("{} {}", r.node, r.callback))
        .collect();
    if !blocked.is_empty() {
        return make(
            Status::Failed,
            format!(
                "callbacks gave up the CPU while they ran: {}",
                blocked.join(", ")
            ),
        );
    }
    let mut unknown: Vec<String> = rows
        .iter()
        .filter(|r| r.blocked.is_none())
        .map(|r| format!("{} (an executor with several threads)", r.node))
        .collect();
    unknown.extend(
        expected
            .iter()
            .filter(|n| !rows.iter().any(|r| &r.node == *n && r.runs > 0))
            .map(|n| format!("{n} (no callback ran)")),
    );
    unknown.dedup();
    if !unknown.is_empty() {
        return make(
            Status::Unknown,
            format!("not shown for {}", unknown.join(", ")),
        );
    }
    let runs: u64 = rows.iter().map(|r| r.runs).sum();
    make(
        Status::Held,
        format!("no callback of a real-time node gave up the CPU in {runs} runs"),
    )
}

pub const PUBLISH_NOT_BEFORE_BEST: &str = "publish_not_before_best";

/// How soon after a run's start each real-time node's callbacks published on
/// a topic that releases a real-time node (#718). ros-contract's stream lets
/// a callback publish before it ends, but no sooner than the stream's best
/// case after its run's release; the run records the least offset, and
/// `check --against` judges it against each stream's best case, which only
/// it knows. A run's start is its callback's start on the wall clock (the
/// interceptor's end less its elapsed time), never before its release, so
/// the offset from the release is never less than the one recorded.
fn publish_not_before_best(rows: &[CallbackUse], expected: Option<&[String]>) -> Premise {
    let Some(expected) = expected else {
        return premise(
            PUBLISH_NOT_BEFORE_BEST,
            Status::Unknown,
            "the interceptor reports no callbacks (interception is off), so when a run \
             published is not known"
                .to_string(),
        );
    };
    let mut offsets: BTreeMap<String, NodeOffsets> = BTreeMap::new();
    for r in rows {
        for o in &r.publish_offsets {
            let n = offsets.entry(r.node.clone()).or_default();
            n.least_ns = match (n.least_ns, o.least_ns) {
                (Some(a), Some(b)) => Some(a.min(b)),
                (a, b) => a.or(b),
            };
            n.outside += o.outside;
        }
    }
    let ran: usize = expected
        .iter()
        .filter(|n| rows.iter().any(|r| &r.node == *n && r.runs > 0))
        .count();
    Premise {
        offsets: Some(offsets),
        ..premise(
            PUBLISH_NOT_BEFORE_BEST,
            Status::NotJudged,
            format!(
                "the least time from a run's start to a message on a topic that releases a \
                 real-time node, for each of {ran} real-time nodes that ran; check --against \
                 judges it against each stream's best case. Messages from another thread or \
                 inside one process are not seen"
            ),
        )
    }
}

/// A run releases a subscriber once (#393). A message from another thread than
/// the callback's, or inside one process, is not seen; the detail says so.
fn single_publish(rows: &[CallbackUse], expected: Option<&[String]>) -> Premise {
    let make = |status, detail| premise("single_publish", status, detail);
    let Some(expected) = expected else {
        return make(
            Status::Unknown,
            "the interceptor reports no callbacks (interception is off), so how many messages \
             a run published is not known"
                .to_string(),
        );
    };
    let several: Vec<String> = rows
        .iter()
        .flat_map(|r| r.sent_several.iter().map(move |s| (r, s)))
        .map(|(r, s)| format!("{} {}, {} on {}", r.node, r.callback, s.most, s.topic))
        .collect();
    if !several.is_empty() {
        return make(
            Status::Failed,
            format!(
                "callbacks published several messages in a run: {}",
                several.join("; ")
            ),
        );
    }
    let quiet: Vec<&str> = expected
        .iter()
        .filter(|n| {
            !rows.iter().any(|r| {
                &r.node == *n && r.runs > 0 && r.callback != crate::interception::jobs::NOTHING
            })
        })
        .map(String::as_str)
        .collect();
    if !quiet.is_empty() {
        return make(
            Status::Unknown,
            format!("not shown for {} (no callback ran)", quiet.join(", ")),
        );
    }
    make(
        Status::Held,
        "no run of a real-time callback published more than one message on a topic that releases \
         a real-time node; messages from another thread or inside one process are not seen"
            .to_string(),
    )
}

const MESSAGE_ORDER: &str = "message_order";

/// A subscription takes a sender's messages in the order they were sent (#359).
/// No proof needs it: the figures that count runs one by one do.
fn message_order(rows: &[CallbackUse], expected: Option<&[String]>) -> Premise {
    let make = |status, detail| premise(MESSAGE_ORDER, status, detail);
    if expected.is_none() {
        return make(
            Status::Unknown,
            "the interceptor reports no callbacks (interception is off), so in which order \
             messages were taken is not known"
                .to_string(),
        );
    }
    let of_messages = || {
        rows.iter()
            .filter(|r| r.callback.starts_with("message on ") && r.runs > 0)
    };
    let names = |rows: Vec<&CallbackUse>| {
        let names: Vec<String> = rows
            .iter()
            .map(|r| format!("{} {}", r.node, r.callback))
            .collect();
        names.join(", ")
    };
    let out: Vec<_> = of_messages().filter(|r| r.out_of_order > 0).collect();
    if !out.is_empty() {
        return make(
            Status::Failed,
            format!("messages were taken after later ones: {}", names(out)),
        );
    }
    let lost: Vec<_> = of_messages().filter(|r| r.order_lost).collect();
    if !lost.is_empty() {
        return make(
            Status::Unknown,
            format!(
                "events of the run were lost, so the order is not known for {}",
                names(lost)
            ),
        );
    }
    let forgotten: Vec<_> = of_messages().filter(|r| r.order_forgotten > 0).collect();
    if !forgotten.is_empty() {
        return make(
            Status::Unknown,
            format!(
                "more senders started than play_launch remembers, so the order is not known for {}",
                names(forgotten)
            ),
        );
    }
    let unjudged: Vec<_> = of_messages().filter(|r| r.order_judged == 0).collect();
    if !unjudged.is_empty() {
        return make(
            Status::Unknown,
            format!("no message could be judged for {}", names(unjudged)),
        );
    }
    let judged: u64 = rows.iter().map(|r| r.order_judged).sum();
    if judged == 0 {
        return make(
            Status::Unknown,
            "no message of a real-time callback was judged".to_string(),
        );
    }
    let left: u64 = rows.iter().map(|r| r.order_unjudged).sum();
    make(
        Status::Held,
        format!(
            "{judged} messages were taken in the order their senders sent them; {left} could not \
             be judged"
        ),
    )
}

/// One Health issue per premise not held.
pub fn conditions(premises: &[Premise]) -> Vec<Condition> {
    premises
        .iter()
        .filter(|p| {
            p.status != Status::Held
                && p.premise != SINGLE_LEVEL_LOCKS
                && p.premise != DISPATCH_LAG
                && p.premise != CLUSTER_INTERRUPTS
                // Judged against each stream's best case by check (#718).
                && p.premise != PUBLISH_NOT_BEFORE_BEST
                // One issue per pool instead (`sched::pool_conditions`).
                && p.premise != POOL_CONFINED
                // One issue per device or client instead (`accelerator`).
                && p.premise != super::accelerator::ACCELERATOR_CLOCKS
                && p.premise != super::accelerator::ACCELERATOR_EXCLUSIVE
                && p.premise != super::accelerator::ACCELERATOR_CONTEXTS
        })
        .map(|p| {
            let (kind, severity, verb) = match p.status {
                Status::Failed => ("premise_failed", Severity::Warning, "does not hold"),
                _ => ("premise_unknown", Severity::Info, "is not shown"),
            };
            let effect = if p.premise == MESSAGE_ORDER {
                "Response times that count runs one by one are not backed by this run"
            } else {
                "A bound `check --explain` calls proved is only bounded for this run"
            };
            Condition {
                key: format!("{kind}:{}", p.premise),
                kind,
                severity,
                subject: Subject {
                    kind: "host",
                    name: "host".to_string(),
                },
                title: format!(
                    "a premise of the response times {verb} on this run: {}",
                    p.premise
                ),
                detail: format!(
                    "{}. {effect} (`check --explain --against` names it)",
                    p.detail
                ),
                link: None,
            }
        })
        .collect()
}

/// Write `premises.json`: best effort, as the other files of a run.
pub fn write(log_dir: &Path, start_unix_ms: u64, end_unix_ms: u64, premises: &[Premise]) {
    let file = File {
        format: FORMAT,
        run: Window {
            start_unix_ms,
            end_unix_ms,
        },
        premises,
    };
    match serde_json::to_string_pretty(&file) {
        Ok(text) => {
            let path = log_dir.join(FILE_NAME);
            let tmp = log_dir.join(format!("{FILE_NAME}.tmp"));
            if std::fs::write(&tmp, text).is_ok() {
                let _ = std::fs::rename(&tmp, &path);
            }
        }
        Err(e) => tracing::debug!("could not write {FILE_NAME}: {e}"),
    }
}

#[cfg(test)]
mod tests {
    /// #653: what a dispatch-lag measurement run records, and what it marks
    /// incomplete.
    mod dispatch_premises {
        use super::super::*;
        use crate::execution::{cpu_watch::protocol, sched_audit::PlannedCpus};

        fn thread(tid: u32, cpus: Vec<u32>, max_ns: u64, overflows: u64) -> protocol::LagThread {
            protocol::LagThread {
                tid,
                process: 1000,
                cpus,
                affinity_changes: 0,
                waits: 600,
                starved: 600,
                starved_at_wake: 598,
                max_ns,
                sum_ns: max_ns * 100,
                overflows,
            }
        }

        fn lag(threads: Vec<protocol::LagThread>) -> protocol::Lag {
            protocol::Lag {
                threads,
                interrupts: vec![
                    protocol::IrqSource {
                        kind: "hard".into(),
                        number: Some(42),
                        count: 10,
                        max_ns: 7_000,
                        sum_ns: 30_000,
                    },
                    protocol::IrqSource {
                        kind: "ksoftirqd".into(),
                        number: None,
                        count: 3,
                        max_ns: 20_000,
                        sum_ns: 40_000,
                    },
                ],
                cpus: vec![protocol::IrqCpu {
                    cpu: 4,
                    total_ns: 70_000,
                    busiest_bin_ns: 25_000,
                    busiest_pair_ns: 41_000,
                }],
                bin_ns: 10_000_000,
                ..Default::default()
            }
        }

        fn planned(tids: &[u32], cpus: Vec<u32>) -> Vec<PlannedCpus> {
            vec![PlannedCpus {
                member: "node:/k".into(),
                tids: tids.iter().copied().collect(),
                cpus: Some(cpus),
            }]
        }

        #[test]
        fn an_ordinary_run_records_neither() {
            let none = DispatchInputs {
                lag: None,
                planned: planned(&[1], vec![4, 5]),
                own: 1,
            };
            assert!(dispatch(&none).is_empty());
        }

        #[test]
        fn a_complete_run_records_the_longest_lag_and_the_interrupts() {
            let read = dispatch(&DispatchInputs {
                lag: Some(lag(vec![
                    thread(1, vec![4, 5], 9_000, 0),
                    thread(2, vec![4, 5], 1_100_000, 0),
                ])),
                planned: planned(&[1, 2], vec![4, 5]),
                own: 1,
            });
            let [l, i] = read.as_slice() else {
                panic!("{read:?}")
            };
            assert_eq!((l.premise, l.status), (DISPATCH_LAG, Status::NotJudged));
            assert_eq!((l.complete, l.largest_ns), (Some(true), Some(1_100_000)));
            let threads = l.threads.as_ref().unwrap();
            assert_eq!(threads[1].member.as_deref(), Some("node:/k"));
            assert!(!l.detail.contains("not the plan's"), "{}", l.detail);
            assert_eq!(
                (i.premise, i.status),
                (CLUSTER_INTERRUPTS, Status::NotJudged)
            );
            assert_eq!((i.complete, i.window), (Some(true), Some("binned")));
            assert_eq!(i.largest_ns, Some(20_000));
            let irq = i.interrupts.as_ref().unwrap();
            assert_eq!(irq.cpus[0].busiest_pair_ns, 41_000);
            assert!(i.detail.contains("never confirm"), "{}", i.detail);
            // Neither raises a Health issue: the measurement is its own.
            assert!(conditions(&read).is_empty());
        }

        #[test]
        fn a_wait_not_timed_makes_the_figure_incomplete() {
            let read = dispatch(&DispatchInputs {
                lag: Some(lag(vec![
                    thread(1, vec![4, 5], 9_000, 0),
                    thread(2, vec![4, 5], 3_000, 2),
                ])),
                planned: planned(&[1, 2], vec![4, 5]),
                own: 1,
            });
            let l = &read[0];
            assert_eq!((l.complete, l.largest_ns), (Some(false), None));
            assert!(!l.threads.as_ref().unwrap()[1].complete);
            assert!(l.detail.contains("incomplete"), "{}", l.detail);
            // So is a thread that found no place at all.
            let mut no_place = lag(vec![thread(1, vec![4, 5], 9_000, 0)]);
            no_place.thread_overflows = 1;
            let l = &dispatch(&DispatchInputs {
                lag: Some(no_place),
                planned: planned(&[1], vec![4, 5]),
                own: 1,
            })[0];
            assert_eq!(l.complete, Some(false));
        }

        #[test]
        fn play_launchs_own_threads_are_left_out() {
            let mut own = thread(7, vec![0, 1, 2], 5_000_000, 0);
            own.process = 4242;
            let read = dispatch(&DispatchInputs {
                lag: Some(lag(vec![thread(1, vec![4, 5], 9_000, 0), own])),
                planned: planned(&[1], vec![4, 5]),
                own: 4242,
            });
            assert_eq!(read[0].largest_ns, Some(9_000));
            assert_eq!(read[0].threads.as_ref().unwrap().len(), 1);
        }

        #[test]
        fn an_affinity_not_the_plans_is_named() {
            let read = dispatch(&DispatchInputs {
                lag: Some(lag(vec![thread(1, vec![4, 5, 6], 9_000, 0)])),
                planned: planned(&[1], vec![4, 5]),
                own: 1,
            });
            assert!(
                read[0]
                    .detail
                    .contains("thread 1 ran on CPUs [4, 5, 6], not the plan's [4, 5]"),
                "{}",
                read[0].detail
            );
        }
    }

    /// #236: `callback_costs` is judged node by node on each node's own
    /// process, so a loss in one ring leaves the other nodes held. A node no
    /// ring is named for (one in a container) is touched by every loss, and
    /// a loss no ring is known for touches every node. The premise as a
    /// whole is touched by any loss.
    /// #236, seeded: over random losses by ring, every premise read from
    /// events and spanning processes (suspension, single_publish,
    /// message_order, middleware_locks) turns unknown after any loss; a
    /// node's or process's part stays held only where neither its own ring
    /// nor an unattributed loss lost anything (the oracle), and one whose
    /// ring is unknown is touched by every loss. The engine leaves more held
    /// than a global rule, over the seeds (it narrows).
    #[test]
    fn a_loss_touches_only_what_reads_its_ring_over_seeds() {
        let names = ["/a", "/b", "/c", "/in_container"];
        let rings = ["/a", "/b", "/c", "/container"];
        let mut narrowed = 0;
        for seed in 0u64..200 {
            let mut x = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            let mut next = || {
                x = x
                    .wrapping_mul(6364136223846793005)
                    .wrapping_add(1442695040888963407);
                (x >> 33) % 4
            };
            let losses = Losses {
                by_ring: rings.iter().map(|r| (r.to_string(), next() / 2)).collect(),
                unattributed: u64::from(next() == 0),
            };
            let held = |n: &str| NodePremise {
                status: Status::Held,
                detail: n.into(),
            };
            let part = || Part {
                part: "one_level",
                status: Status::Held,
                detail: String::new(),
                count: None,
            };
            let mut ps: Vec<Premise> = [
                "suspension",
                "single_publish",
                "message_order",
                "middleware_locks",
            ]
            .into_iter()
            .map(|n| premise(n, Status::Held, "ok".into()))
            .collect();
            ps.push(Premise {
                nodes: Some(names.iter().map(|n| (n.to_string(), held(n))).collect()),
                ..premise(CALLBACK_COSTS, Status::Held, "ok".into())
            });
            ps.push(Premise {
                processes: Some(
                    names
                        .iter()
                        .map(|n| (n.to_string(), vec![part()]))
                        .collect(),
                ),
                ..premise(SINGLE_LEVEL_LOCKS, Status::Held, "ok".into())
            });
            after_loss(&mut ps, &losses);
            let total = losses.total();
            for p in &ps {
                assert_eq!(
                    p.status == Status::Held,
                    total == 0,
                    "{seed}: {}",
                    p.premise
                );
            }
            let mine = |n: &str| match losses.by_ring.get(n) {
                Some(k) => k + losses.unattributed,
                None => total,
            };
            let nodes = ps[4].nodes.as_ref().unwrap();
            let procs = ps[5].processes.as_ref().unwrap();
            for n in names {
                let oracle = mine(n) == 0;
                assert_eq!(nodes[n].status == Status::Held, oracle, "{seed}: node {n}");
                assert_eq!(
                    procs[n][0].status == Status::Held,
                    oracle,
                    "{seed}: process {n}"
                );
                if oracle && total > 0 {
                    narrowed += 1;
                }
            }
        }
        assert!(narrowed > 50, "narrowed {narrowed}");
    }

    #[test]
    fn a_loss_in_one_ring_leaves_the_other_nodes_costs() {
        let costs = || {
            vec![Premise {
                nodes: Some(
                    ["/a", "/b", "/in_container"]
                        .into_iter()
                        .map(|n| {
                            (
                                n.to_string(),
                                NodePremise {
                                    status: Status::Held,
                                    detail: "ok".into(),
                                },
                            )
                        })
                        .collect(),
                ),
                ..premise(CALLBACK_COSTS, Status::Held, "ok".into())
            }]
        };
        let status = |p: &[Premise], n: &str| p[0].nodes.as_ref().unwrap()[n].status;
        let by_ring = |r: &[(&str, u64)], un: u64| Losses {
            by_ring: r.iter().map(|(k, v)| (k.to_string(), *v)).collect(),
            unattributed: un,
        };
        // /a's ring lost 2; /b's and the container's lost none.
        let mut p = costs();
        after_loss(
            &mut p,
            &by_ring(&[("/a", 2), ("/b", 0), ("/container", 0)], 0),
        );
        assert_eq!(p[0].status, Status::Unknown);
        assert_eq!(status(&p, "/a"), Status::Unknown);
        assert!(
            p[0].nodes.as_ref().unwrap()["/a"]
                .detail
                .contains("2 event(s)")
        );
        assert_eq!(status(&p, "/b"), Status::Held, "the negative control");
        assert_eq!(
            status(&p, "/in_container"),
            Status::Unknown,
            "no ring of its own"
        );
        // A loss no ring is known for touches every node.
        let mut p = costs();
        after_loss(&mut p, &by_ring(&[("/a", 0), ("/b", 0)], 1));
        assert_eq!(status(&p, "/b"), Status::Unknown);
        // No loss: nothing changes.
        let mut p = costs();
        after_loss(&mut p, &by_ring(&[("/a", 0)], 0));
        assert_eq!(p, costs());
    }

    /// P22: with events lost, a premise read from the interceptor that held
    /// is unknown, naming the loss, a failed one stays failed, and one not
    /// read from events is untouched. With none lost nothing changes.
    #[test]
    fn a_premise_read_from_events_is_not_held_after_a_loss() {
        let all = || {
            vec![
                premise("suspension", Status::Held, "ok".into()),
                premise("single_publish", Status::Failed, "seen".into()),
                premise("throttling", Status::Held, "ok".into()),
                Premise {
                    nodes: Some(BTreeMap::from([(
                        "/n".to_string(),
                        NodePremise {
                            status: Status::Held,
                            detail: "ok".into(),
                        },
                    )])),
                    ..premise(CALLBACK_COSTS, Status::Held, "ok".into())
                },
            ]
        };
        let mut none = all();
        after_loss(
            &mut none,
            &Losses {
                unattributed: 0,
                ..Default::default()
            },
        );
        assert_eq!(none, all());
        let mut lost = all();
        after_loss(
            &mut lost,
            &Losses {
                unattributed: 3,
                ..Default::default()
            },
        );
        let status: Vec<Status> = lost.iter().map(|p| p.status).collect();
        assert_eq!(
            status,
            [
                Status::Unknown,
                Status::Failed,
                Status::Held,
                Status::Unknown
            ]
        );
        assert!(lost[0].detail.contains("3 event(s) were lost"));
        let node = &lost[3].nodes.as_ref().unwrap()["/n"];
        assert_eq!(node.status, Status::Unknown);
    }

    use super::*;

    fn host(release: &str, runtime: i64) -> HostReads {
        HostReads {
            kernel_release: Some(release.into()),
            rt_runtime_us: Some(runtime),
            rt_period_us: Some(1_000_000),
        }
    }

    fn row(node: &str, runs: u64, blocked: Option<u64>) -> CallbackUse {
        CallbackUse {
            node: node.into(),
            callback: "timer".into(),
            runs,
            blocked,
            ..Default::default()
        }
    }

    fn status(p: &[Premise], name: &str) -> Status {
        p.iter().find(|p| p.premise == name).unwrap().status
    }

    fn hold(member: &str, ns: Option<u64>) -> crate::interception::locks::ProcessHold {
        crate::interception::locks::ProcessHold {
            member: member.into(),
            largest_ns: ns,
            site: Some("libfastrtps.so+0x10 eprosima::X".into()),
            lost: None,
            ..Default::default()
        }
    }

    fn locks_with(
        processes: Vec<crate::interception::locks::ProcessHold>,
        stated: Option<Result<Option<(u64, String)>, String>>,
    ) -> LockInputs {
        let expected = processes.iter().map(|p| p.member.clone()).collect();
        LockInputs {
            measuring: true,
            expected,
            now: Some(crate::interception::locks::LocksNow {
                startup_completed: true,
                graph_changes: 0,
                processes,
            }),
            stated,
            ..Default::default()
        }
    }

    fn held_locks() -> LockInputs {
        locks_with(
            vec![hold("/lidar", Some(20_000))],
            Some(Ok(Some((30_000, "measured.posix.middleware_locks".into())))),
        )
    }

    /// A process that kept every part of #138's monitored premise (#124 B).
    fn single_level(member: &str) -> crate::interception::locks::ProcessHold {
        let mut levels = crate::interception::locks::Levels::default();
        levels.levels.insert(
            Some("fifo 20".into()),
            vec!["recvUC (41)".into(), "main (40)".into()],
        );
        levels.tids = [40, 41].into();
        crate::interception::locks::ProcessHold {
            yields_holding: Some(0),
            levels,
            ..hold(member, Some(20_000))
        }
    }

    /// The audit's entry of the process, by another name and with one more
    /// thread than took a lock.
    fn pinned(cpus: Option<Vec<u32>>) -> crate::execution::sched_audit::PlannedCpus {
        crate::execution::sched_audit::PlannedCpus {
            member: "lidar".into(),
            tids: [40, 41, 44].into(),
            cpus,
        }
    }

    fn single_inputs(p: crate::interception::locks::ProcessHold) -> LockInputs {
        LockInputs {
            cpu_time: true,
            cpus: vec![pinned(Some(vec![4]))],
            // Read back by its pid, the process's first thread.
            transports: vec![super::super::transport::ProcessTransport {
                member: "lidar".into(),
                pid: 40,
                shm_files: 0,
            }],
            participants: Some(11),
            ..locks_with(vec![p], None)
        }
    }

    fn proc_of(i: &mut LockInputs) -> &mut crate::interception::locks::ProcessHold {
        &mut i.now.as_mut().unwrap().processes[0]
    }

    fn part_of(p: &Premise, member: &str, part: &str) -> (Status, String) {
        let q = &p.processes.as_ref().unwrap()[member];
        let q = q.iter().find(|q| q.part == part).unwrap();
        (q.status, q.detail.clone())
    }

    /// #124 B: held only where every part is held; each negative control
    /// breaks one part, which fails it or, where the evidence cannot tell,
    /// leaves it unknown. Never a condition, and not one of `check
    /// --against`'s.
    #[test]
    fn single_level_locks_is_held_only_where_every_part_is() {
        let ok = single_level_locks(&[], &single_inputs(single_level("/lidar")));
        // #628 P3: every part the run judges held, and the parts that rest
        // on a stated fact are not judged, so the premise is not held.
        assert_eq!(ok.status, Status::NotJudged, "{}", ok.detail);
        assert!(ok.detail.contains("needs --host"), "{}", ok.detail);
        let ps = &ok.processes.as_ref().unwrap()["/lidar"];
        assert_eq!(ps.len(), 10);
        for q in ps {
            let stated = q.part == "nesting";
            assert_eq!(
                q.status,
                if stated {
                    Status::NotJudged
                } else {
                    Status::Held
                },
                "{}: {}",
                q.part,
                q.detail
            );
        }
        let run = ok.run_parts.as_ref().unwrap();
        assert!(
            run.iter()
                .all(|q| q.status == Status::NotJudged && q.detail.contains("needs --host"))
        );
        assert_eq!(run[0].count, Some(11), "participants");
        let json = serde_json::to_string(&ok).unwrap();
        assert!(json.contains(r#""status":"not_judged""#), "{json}");
        assert!(conditions(std::slice::from_ref(&ok)).is_empty());
        // P22: with events lost it is read from events, so held parts turn
        // unknown, naming the loss.
        let ring = |r: &[(&str, u64)], un: u64| Losses {
            by_ring: r.iter().map(|(k, v)| (k.to_string(), *v)).collect(),
            unattributed: un,
        };
        let mut lost = vec![ok.clone()];
        after_loss(&mut lost, &ring(&[("/lidar", 2)], 0));
        assert_eq!(lost[0].status, Status::Unknown);
        let (s, d) = part_of(&lost[0], "/lidar", "one_level");
        assert_eq!(s, Status::Unknown);
        assert!(d.contains("2 event(s) were lost"), "{d}");
        // #236: a process's parts read its own lock holds, so a loss in
        // another process's ring leaves them held (the negative control);
        // the premise as a whole is still unknown. A loss no ring is known
        // for touches them.
        let mut other = vec![ok.clone()];
        after_loss(&mut other, &ring(&[("/lidar", 0), ("/planner", 3)], 0));
        assert_eq!(other[0].status, Status::Unknown);
        assert_eq!(part_of(&other[0], "/lidar", "one_level").0, Status::Held);
        let mut unknown = vec![ok.clone()];
        after_loss(&mut unknown, &ring(&[("/lidar", 0)], 1));
        assert_eq!(
            part_of(&unknown[0], "/lidar", "one_level").0,
            Status::Unknown
        );

        let with = |f: &dyn Fn(&mut LockInputs)| {
            let mut i = single_inputs(single_level("/lidar"));
            f(&mut i);
            single_level_locks(&[], &i)
        };
        // Two levels.
        let p = with(&|i| {
            proc_of(i)
                .levels
                .levels
                .insert(Some("fifo 22".into()), vec!["tev (42)".into()]);
        });
        assert_eq!(p.status, Status::Failed);
        let (s, d) = part_of(&p, "/lidar", "one_level");
        assert_eq!(s, Status::Failed);
        assert!(
            d.contains("fifo 20 by recvUC (41), main (40); fifo 22 by tev (42)"),
            "{d}"
        );
        assert!(
            !conditions(std::slice::from_ref(&p))
                .iter()
                .any(|c| c.key.contains(SINGLE_LEVEL_LOCKS))
        );
        // A level not read: unknown, never held.
        let p = with(&|i| {
            proc_of(i).levels.levels = [(None, vec!["dq.builtins (43)".to_string()])].into();
        });
        assert_eq!(part_of(&p, "/lidar", "one_level").0, Status::Unknown);
        assert_eq!(p.status, Status::Unknown);
        // Two CPUs, no pin, not entered by the audit.
        let p = with(&|i| i.cpus = vec![pinned(Some(vec![4, 6]))]);
        assert_eq!(part_of(&p, "/lidar", "one_cpu").0, Status::Failed);
        let p = with(&|i| i.cpus = vec![pinned(None)]);
        assert_eq!(part_of(&p, "/lidar", "one_cpu").0, Status::Failed);
        let p = with(&|i| i.cpus.clear());
        assert_eq!(part_of(&p, "/lidar", "one_cpu").0, Status::Unknown);
        // Another process's threads are not this one's.
        let p = with(&|i| i.cpus[0].tids = [50].into());
        assert_eq!(part_of(&p, "/lidar", "one_cpu").0, Status::Unknown);
        // A thread the audit found off the CPU.
        let moved = Finding {
            member: "lidar".into(),
            pid: 7,
            task_name: "lidar".into(),
            was_held: true,
            deviations: vec![crate::sched::Deviation {
                tid: 43,
                comm: "dq.builtins".into(),
                held: "cpus 0-7".into(),
                planned: "cpus 4".into(),
                shift: None,
            }],
            overtakes: vec![],
        };
        let p = single_level_locks(&[moved], &single_inputs(single_level("/lidar")));
        let (s, d) = part_of(&p, "/lidar", "one_cpu");
        assert_eq!(s, Status::Failed);
        assert!(d.contains("dq.builtins (43) on cpus 0-7"), "{d}");
        // A lock in shared memory (Fast DDS's shared-memory transport).
        let p = with(&|i| {
            proc_of(i).levels.shared = vec!["00:1a:77+0x40 /dev/shm/fastrtps_port7411".into()];
        });
        assert_eq!(part_of(&p, "/lidar", "not_shared").0, Status::Failed);
        // Holds off the CPU not told apart: unknown. Blocked: failed.
        // Preempted only: held, charged as interference. Unknown without
        // the CPU time at all.
        let p = with(&|i| proc_of(i).off_cpu = 3);
        assert_eq!(part_of(&p, "/lidar", "no_suspension").0, Status::Unknown);
        let p = with(&|i| {
            proc_of(i).off_cpu = 3;
            proc_of(i).off_cpu_blocked = 1;
            proc_of(i).off_cpu_preempted = 2;
        });
        assert_eq!(part_of(&p, "/lidar", "no_suspension").0, Status::Failed);
        assert_eq!(p.status, Status::Failed);
        let p = with(&|i| {
            proc_of(i).off_cpu = 2;
            proc_of(i).off_cpu_preempted = 2;
        });
        let (s, d) = part_of(&p, "/lidar", "no_suspension");
        assert_eq!(s, Status::Held, "{d}");
        assert!(d.contains("2 hold(s) were preempted"), "{d}");
        // A condition wait in a section.
        let p = with(&|i| proc_of(i).cond_waits_holding = 1);
        assert_eq!(part_of(&p, "/lidar", "no_cond_wait").0, Status::Failed);
        // Shared memory mapped, and not read back yet.
        let p = with(&|i| i.transports[0].shm_files = 3);
        assert_eq!(part_of(&p, "/lidar", "transport").0, Status::Failed);
        let p = with(&|i| i.transports.clear());
        assert_eq!(part_of(&p, "/lidar", "transport").0, Status::Unknown);
        // Nesting is recorded, never judged here.
        let p = with(&|i| proc_of(i).nested = 7);
        let q = &p.processes.as_ref().unwrap()["/lidar"];
        let n = q.iter().find(|q| q.part == "nesting").unwrap();
        assert_eq!((n.status, n.count), (Status::NotJudged, Some(7)));
        assert_eq!(p.status, Status::NotJudged);
        let p = with(&|i| i.cpu_time = false);
        let (s, d) = part_of(&p, "/lidar", "no_suspension");
        assert_eq!(s, Status::Unknown);
        assert!(d.contains("`interception.locks: cpu`"), "{d}");
        // A yield while holding; no count read.
        let p = with(&|i| proc_of(i).yields_holding = Some(2));
        assert_eq!(part_of(&p, "/lidar", "no_yield").0, Status::Failed);
        let p = with(&|i| proc_of(i).yields_holding = None);
        assert_eq!(part_of(&p, "/lidar", "no_yield").0, Status::Unknown);
        // A wait on a holder at another level; a holder not known.
        let p = with(&|i| {
            proc_of(i).levels.waits_elsewhere =
                vec!["main (40) at fifo 20 waited 1 time(s) for tev (42) at fifo 22".into()];
        });
        assert_eq!(part_of(&p, "/lidar", "waits_on_level").0, Status::Failed);
        let p = with(&|i| {
            proc_of(i).levels.waits_unknown = [("not read", 5)].into();
        });
        assert_eq!(part_of(&p, "/lidar", "waits_on_level").0, Status::Unknown);
        // Holds lost.
        let p = with(&|i| proc_of(i).lost = Some(9));
        assert_eq!(part_of(&p, "/lidar", "complete").0, Status::Unknown);
        // A process that never reported; measuring off.
        let p = with(&|i| i.expected.push("/radar".into()));
        assert_eq!(part_of(&p, "/radar", "complete").0, Status::Unknown);
        assert_eq!(p.status, Status::Unknown);
        let p = single_level_locks(&[], &LockInputs::default());
        assert_eq!(p.status, Status::Unknown);
        assert!(
            p.detail.contains("interception.locks is off"),
            "{}",
            p.detail
        );
    }

    /// #628 P3: the run window by window. A count that grew in a reading
    /// breaks that window only; startup is excluded; equal readings merge;
    /// the stated parts are never judged in any window.
    #[test]
    fn single_level_locks_is_recorded_window_by_window() {
        let mut w = Windows::default();
        let read = |w: &mut Windows, end: u64, f: &dyn Fn(&mut LockInputs)| {
            let mut i = single_inputs(single_level("/lidar"));
            f(&mut i);
            let mut ps = vec![single_level_locks(&[], &i)];
            w.track(&mut ps, end, &i);
            ps.remove(0)
        };
        let early = |i: &mut LockInputs| i.now.as_mut().unwrap().startup_completed = false;
        read(&mut w, 1_000, &early);
        read(&mut w, 6_000, &early);
        read(&mut w, 11_000, &|_| {});
        read(&mut w, 16_000, &|_| {});
        // A holder blocked once between 16 s and 21 s, and a graph change.
        let blocked = |i: &mut LockInputs| {
            proc_of(i).off_cpu = 1;
            proc_of(i).off_cpu_blocked = 1;
            proc_of(i).nested = 4;
            i.now.as_mut().unwrap().graph_changes = 1;
        };
        read(&mut w, 21_000, &blocked);
        let p = read(&mut w, 26_000, &blocked);
        let ws = p.windows.as_ref().unwrap();
        let shape: Vec<_> = ws
            .iter()
            .map(|w| (w.start_unix_ms, w.end_unix_ms, w.phase, w.live))
            .collect();
        assert_eq!(
            shape,
            [
                (1_000, 6_000, "startup", "excluded"),
                (6_000, 16_000, "steady", "held"),
                (16_000, 21_000, "graph_change", "failed"),
                (21_000, 26_000, "steady", "held"),
            ],
            "{ws:#?}"
        );
        assert!(
            ws[2].broken[0].contains("/lidar: 1 hold(s) in which the holder blocked"),
            "{:?}",
            ws[2].broken
        );
        assert_eq!((ws[2].nested, ws[2].graph_changes), (4, 1));
        assert!(ws.iter().all(|w| w.stated == NEEDS_HOST));
        assert_eq!(ws[1].participants_max, Some(11));
        assert_eq!(p.graph_changes_unix_ms, Some(vec![21_000]));
        assert_eq!(p.reading_interval_ms, Some(5_000), "readings 5 s apart");
        // The premise over the run stays failed: a window broke it.
        assert_eq!(p.status, Status::Failed);
    }

    /// #124: held only where every real-time process was measured
    /// completely and its longest counted hold is within the stated one.
    #[test]
    fn the_middleware_locks_premise_compares_holds_with_the_stated_longest() {
        let p = |l: &LockInputs| middleware_locks(l);
        let ok = p(&held_locks());
        assert_eq!(ok.status, Status::Held, "{ok:?}");
        assert_eq!((ok.largest_ns, ok.stated_ns), (Some(20_000), Some(30_000)));

        let past = p(&locks_with(
            vec![hold("/lidar", Some(20_000)), hold("/brake", Some(45_000))],
            Some(Ok(Some((30_000, "measured.posix.middleware_locks".into())))),
        ));
        assert_eq!(past.status, Status::Failed);
        assert!(
            past.detail
                .contains("/brake held a middleware lock 45.0 us"),
            "{}",
            past.detail
        );
        assert!(past.detail.contains("eprosima::X"), "{}", past.detail);
        assert!(
            past.detail.contains("past the stated 30.0 us"),
            "{}",
            past.detail
        );
        let c = conditions(std::slice::from_ref(&past));
        assert_eq!(c[0].key, "premise_failed:middleware_locks");
        assert!(c[0].detail.contains("/brake"), "{}", c[0].detail);

        // Unknown, with no largest: off, nothing reported, before startup
        // completes, or holds lost.
        let unknown_without = |l: LockInputs, says: &str| {
            let q = p(&l);
            assert_eq!(q.status, Status::Unknown, "{says}");
            assert_eq!(q.largest_ns, None, "{says}");
            assert!(q.detail.contains(says), "{says}: {}", q.detail);
        };
        unknown_without(LockInputs::default(), "interception.locks is off");
        unknown_without(
            LockInputs {
                measuring: true,
                ..Default::default()
            },
            "no real-time process",
        );
        // An expected process that never reported is not shown to hold.
        let mut silent = held_locks();
        silent.expected.push("/brake".into());
        unknown_without(silent, "no lock hold was reported by /brake");
        let mut early = held_locks();
        early.now.as_mut().unwrap().startup_completed = false;
        unknown_without(early, "not completed startup");
        let mut lost = held_locks();
        lost.now.as_mut().unwrap().processes[0].lost = Some(3);
        unknown_without(lost, "holds were lost in /lidar");

        // Unknown, with the largest, where nothing is stated or it was not
        // read: `check --against` judges it against its own.
        for stated in [None, Some(Ok(None)), Some(Err("changed".to_string()))] {
            let q = p(&locks_with(vec![hold("/lidar", Some(20_000))], stated));
            assert_eq!(q.status, Status::Unknown);
            assert_eq!(q.largest_ns, Some(20_000));
        }
        // A hold equal to the stated longest is within it.
        let q = p(&locks_with(
            vec![hold("/lidar", Some(30_000))],
            Some(Ok(Some((30_000, "s".into())))),
        ));
        assert_eq!(q.status, Status::Held);
        // With every process measured (`locks_processes: all`), one that is
        // not real-time is not the premise's.
        let mut others = locks_with(
            vec![hold("/lidar", Some(20_000)), hold("/rviz", Some(9_000_000))],
            Some(Ok(Some((30_000, "s".into())))),
        );
        others.expected.retain(|m| m == "/lidar");
        let q = p(&others);
        assert_eq!((q.status, q.largest_ns), (Status::Held, Some(20_000)));
        // A process with no counted hold yet shows nothing: it is not 0.
        unknown_without(
            locks_with(
                vec![hold("/lidar", Some(5)), hold("/brake", None)],
                Some(Ok(Some((10, "s".into())))),
            ),
            "counted yet for /brake",
        );
    }

    #[test]
    fn each_premise_is_held_only_where_something_shows_it() {
        let nodes = vec!["/lidar".to_string()];
        let ok = judge(
            &[],
            1,
            Some(&host("6.8.0-rt", -1)),
            &[
                row("/lidar", 10, Some(0)),
                CallbackUse {
                    callback: "message on /scan".into(),
                    order_judged: 10,
                    ..row("/lidar", 10, Some(0))
                },
            ],
            Some(&nodes),
            &LockInputs {
                stated: held_locks().stated,
                ..single_inputs(single_level("/lidar"))
            },
            &TieInputs::default(),
        );
        // Every premise held but `single_level_locks`, whose stated parts
        // the run does not judge (#628 P3), and `publish_not_before_best`,
        // judged against each stream's best case by check (#718).
        assert!(
            ok.iter().all(|p| p.status
                == if p.premise == SINGLE_LEVEL_LOCKS || p.premise == PUBLISH_NOT_BEFORE_BEST {
                    Status::NotJudged
                } else {
                    Status::Held
                }),
            "{ok:?}"
        );
        assert!(conditions(&ok).is_empty());

        // Nothing read: every premise unknown, none held.
        let none = judge(
            &[],
            0,
            None,
            &[],
            None,
            &LockInputs::default(),
            &TieInputs::default(),
        );
        assert!(none.iter().all(|p| p.status == Status::Unknown), "{none:?}");
        assert_eq!(conditions(&none).len(), 6);

        // Throttling: on, the fair server, and a runtime of the whole period.
        let on = |h: HostReads| {
            status(
                &judge(
                    &[],
                    1,
                    Some(&h),
                    &[],
                    None,
                    &LockInputs::default(),
                    &TieInputs::default(),
                ),
                "throttling",
            )
        };
        assert_eq!(on(host("6.8.0-rt", 950_000)), Status::Failed);
        assert_eq!(on(host("6.12.3-rt", -1)), Status::Failed);
        assert_eq!(on(host("6.8.0-rt", 1_000_000)), Status::Held);
        assert_eq!(
            on(HostReads {
                kernel_release: Some("6.8.0".into()),
                ..Default::default()
            }),
            Status::Unknown
        );

        // Suspension: a blocked run fails it; a node with no run, or several
        // threads, leaves it unknown.
        let s = |rows: &[CallbackUse]| {
            status(
                &judge(
                    &[],
                    1,
                    None,
                    rows,
                    Some(&nodes),
                    &LockInputs::default(),
                    &TieInputs::default(),
                ),
                "suspension",
            )
        };
        assert_eq!(s(&[row("/lidar", 10, Some(2))]), Status::Failed);
        assert_eq!(s(&[row("/lidar", 10, None)]), Status::Unknown);
        assert_eq!(s(&[]), Status::Unknown);
        assert_eq!(s(&[row("/lidar", 0, Some(0))]), Status::Unknown);
        // Wake-ups with nothing to run say nothing of a callback, either way.
        let mut nothing = row("/lidar", 5, None);
        nothing.callback = crate::interception::jobs::NOTHING.into();
        assert_eq!(s(std::slice::from_ref(&nothing)), Status::Unknown);
        assert_eq!(s(&[nothing, row("/lidar", 10, Some(0))]), Status::Held);

        // Several messages in a run fail their own premise only.
        let mut twice = row("/lidar", 10, Some(0));
        twice.sent_several = vec![crate::interception::jobs::SentSeveral {
            topic: "/scan".into(),
            runs: 1,
            most: 2,
        }];
        let p = judge(
            &[],
            1,
            None,
            &[twice],
            Some(&nodes),
            &LockInputs::default(),
            &TieInputs::default(),
        );
        assert_eq!(status(&p, "single_publish"), Status::Failed);
        assert_eq!(status(&p, "suspension"), Status::Held);
        let p = judge(
            &[],
            1,
            None,
            &[row("/lidar", 0, Some(0))],
            Some(&nodes),
            &LockInputs::default(),
            &TieInputs::default(),
        );
        assert_eq!(status(&p, "single_publish"), Status::Unknown);

        // The order of messages: judged, out of order, lost, and never judged.
        let took = |judged, out, lost| CallbackUse {
            callback: "message on /scan".into(),
            order_judged: judged,
            out_of_order: out,
            order_unjudged: 1,
            order_lost: lost,
            ..row("/lidar", 10, Some(0))
        };
        for (row, want) in [
            (took(9, 0, false), Status::Held),
            (took(9, 1, false), Status::Failed),
            (took(0, 0, true), Status::Unknown),
            // By number, some are known all the same.
            (took(9, 0, true), Status::Unknown),
            (took(0, 0, false), Status::Unknown),
            (
                CallbackUse {
                    order_forgotten: 1,
                    ..took(9, 0, false)
                },
                Status::Unknown,
            ),
        ] {
            let p = judge(
                &[],
                1,
                None,
                std::slice::from_ref(&row),
                Some(&nodes),
                &LockInputs::default(),
                &TieInputs::default(),
            );
            assert_eq!(status(&p, "message_order"), want, "{row:?}");
            assert_eq!(status(&p, "suspension"), Status::Held);
        }
        // Timers only.
        let p = judge(
            &[],
            1,
            None,
            &[row("/lidar", 10, Some(0))],
            Some(&nodes),
            &LockInputs::default(),
            &TieInputs::default(),
        );
        assert_eq!(status(&p, "message_order"), Status::Unknown);

        // A process that lost its schedule.
        let lost = Finding {
            member: "lidar".into(),
            pid: 7,
            task_name: "lidar".into(),
            was_held: true,
            deviations: vec![],
            overtakes: vec![],
        };
        let p = judge(
            &[lost],
            1,
            None,
            &[],
            None,
            &LockInputs::default(),
            &TieInputs::default(),
        );
        assert_eq!(status(&p, "priorities"), Status::Failed);
        assert!(
            conditions(&p)
                .iter()
                .any(|c| c.key == "premise_failed:priorities")
        );
    }
}

#[cfg(test)]
mod callback_costs_tests {
    use super::*;
    use crate::interception::jobs::Figures;
    use ros_launch_resolve::ros::callback_figures::Figure;
    use std::collections::HashMap;

    fn figure(ns: u64, exact: bool) -> Figure {
        Figure {
            ns,
            from: "path `p`".into(),
            exact,
        }
    }

    fn row(node: &str, callback: &str, over: u64, exact: bool) -> CallbackUse {
        CallbackUse {
            node: node.into(),
            callback: callback.into(),
            runs: 20,
            budget_us: Some(1000.0),
            budget_from: Some("path `p`".into()),
            budget_exact: exact,
            over_budget: over,
            ..Default::default()
        }
    }

    fn figures() -> HashMap<String, Figures> {
        let timed = Figures {
            timer: Some(figure(1_000_000, true)),
            ..Default::default()
        };
        HashMap::from([("/a".to_string(), timed.clone()), ("/b".to_string(), timed)])
    }

    fn status(p: &Premise, node: &str) -> Status {
        p.nodes.as_ref().unwrap()[node].status
    }

    /// #437: a node whose exact callback overran fails, and only it.
    #[test]
    fn an_exact_overrun_fails_its_node_only() {
        let p = callback_costs(
            &[row("/a", "timer", 3, true), row("/b", "timer", 0, true)],
            Some(&figures()),
        );
        assert_eq!(p.status, Status::Failed);
        assert_eq!(status(&p, "/a"), Status::Failed);
        assert_eq!(status(&p, "/b"), Status::Held);
        assert!(
            p.detail.contains("/a (timer: 3 of 20 runs over 1000 us"),
            "{}",
            p.detail
        );
    }

    /// The negative control: no overrun, every node held.
    #[test]
    fn no_overrun_holds() {
        let p = callback_costs(
            &[row("/a", "timer", 0, true), row("/b", "timer", 0, true)],
            Some(&figures()),
        );
        assert_eq!(p.status, Status::Held);
        assert_eq!(status(&p, "/a"), Status::Held);
        // #471: a run the clock cannot vouch for leaves it open, for its node.
        let mut unsure = row("/a", "timer", 0, true);
        unsure.may_be_over = 2;
        let p = callback_costs(&[unsure, row("/b", "timer", 0, true)], Some(&figures()));
        assert_eq!(
            (status(&p, "/a"), status(&p, "/b")),
            (Status::Unknown, Status::Held)
        );
        assert!(
            p.detail.contains("2 of 20 runs may have been over"),
            "{}",
            p.detail
        );
    }

    /// A callback judged against another figure, a callback the model names
    /// that did not run, and a node with no callback are not shown; with
    /// interception off nothing is.
    #[test]
    fn what_the_run_cannot_show_is_unknown() {
        let loose = callback_costs(
            &[
                row("/a", "timer", 0, false),
                row("/b", "message on /x", 0, true),
            ],
            Some(&figures()),
        );
        assert_eq!(loose.status, Status::Unknown);
        assert_eq!(status(&loose, "/a"), Status::Unknown);
        let b = &loose.nodes.as_ref().unwrap()["/b"].detail;
        assert!(b.contains("its timer did not run"), "{b}");
        let none = callback_costs(&[], Some(&figures()));
        assert!(
            none.nodes.as_ref().unwrap()["/a"]
                .detail
                .contains("no callback ran")
        );
        // A loose figure overrun is not a failure: the analysis's may be
        // smaller or larger.
        let over = callback_costs(&[row("/a", "timer", 5, false)], Some(&figures()));
        assert_eq!(status(&over, "/a"), Status::Unknown);
        let off = callback_costs(&[], None);
        assert_eq!((off.status, off.nodes), (Status::Unknown, None));
    }

    fn tally(
        member: &str,
        tid: u32,
        looks: u64,
        unyielded: u64,
        policy: i32,
    ) -> crate::interception::ties::Tally {
        crate::interception::ties::Tally {
            member: member.into(),
            tid,
            looks,
            unyielded,
            all_looks: looks,
            policy,
            running: true,
        }
    }

    fn ties(
        members: &[&str],
        intercepted: bool,
        tallies: Vec<crate::interception::ties::Tally>,
    ) -> TieInputs {
        TieInputs {
            expected: Some((members.iter().map(|m| m.to_string()).collect(), intercepted)),
            tallies,
        }
    }

    /// #661: whether each ranked executor yielded before each look, from the
    /// threads it announced: held, failed, and not shown where the run does
    /// not intercept or a container announced none. A run with no ranked
    /// executor has no such premise.
    #[test]
    fn the_ranked_ties_premise_is_judged_from_the_announced_threads() {
        let fifo = libc::SCHED_FIFO;
        let judged = |t: &TieInputs| ranked_ties(t).map(|p| p.status);
        assert_eq!(ranked_ties(&TieInputs::default()), None);
        assert_eq!(
            judged(&ties(&["/c"], true, vec![tally("/c", 7, 50, 0, fifo)])),
            Some(Status::Held)
        );
        let missed = ties(&["/c"], true, vec![tally("/c", 7, 50, 3, fifo)]);
        let p = ranked_ties(&missed).unwrap();
        assert_eq!(p.status, Status::Failed);
        assert!(
            p.detail.contains("/c thread 7 (3 of 50 looks"),
            "{}",
            p.detail
        );
        assert_eq!(judged(&ties(&["/c"], false, vec![])), Some(Status::Unknown));
        let silent = ties(&["/c", "/d"], true, vec![tally("/c", 7, 50, 0, fifo)]);
        let p = ranked_ties(&silent).unwrap();
        assert_eq!(p.status, Status::Unknown);
        assert!(p.detail.contains("/d"), "{}", p.detail);
        // Under SCHED_DEADLINE the executor rightly does not yield.
        assert_eq!(
            judged(&ties(
                &["/c"],
                true,
                vec![tally("/c", 7, 0, 0, libc::SCHED_DEADLINE)]
            )),
            Some(Status::Unknown)
        );
        assert_eq!(
            judged(&ties(&["/c"], true, vec![tally("/c", 7, 0, 0, fifo)])),
            Some(Status::Unknown)
        );
    }

    /// One warning per member whose ranked thread looked without a yield,
    /// and none for a thread under SCHED_DEADLINE or one that yielded.
    #[test]
    fn a_missed_yield_opens_one_warning_per_member() {
        let t = ties(
            &["/c", "/d"],
            true,
            vec![
                tally("/c", 7, 50, 2, libc::SCHED_FIFO),
                tally("/c", 8, 50, 1, libc::SCHED_RR),
                tally("/d", 9, 50, 0, libc::SCHED_FIFO),
                tally("/d", 10, 0, 0, libc::SCHED_DEADLINE),
            ],
        );
        let c = tie_conditions(&t);
        assert_eq!(c.len(), 1);
        assert_eq!(c[0].key, "rt_tie_unyielded:/c");
        assert!(c[0].detail.contains("thread 7") && c[0].detail.contains("thread 8"));
    }
}

#[cfg(test)]
mod pool_confined_premise {
    use super::*;
    use crate::execution::irq_confinement::{Line, Managed, PoolState};

    fn line(irq: u32, name: &str, cpus: &[u32]) -> Line {
        Line {
            irq,
            name: name.into(),
            cpus: cpus.to_vec(),
            allowed: Some(cpus.to_vec()),
            managed: Managed::Unknown,
        }
    }

    fn state(readings: u64) -> PoolState {
        PoolState {
            members: vec!["/box".into()],
            cpus: vec![2, 3],
            readings,
            per_cpu: vec!["LOC".into(), "RES".into()],
            irqbalance: true,
            ..Default::default()
        }
    }

    /// #694: held naming what is allowed on one CPU of the set and the
    /// per-CPU sources it does not cover; failed naming the line and its
    /// CPUs; unknown where a pool was never read or a mask was unreadable;
    /// absent without a pool.
    #[test]
    fn a_pools_premise_names_what_it_covers_and_what_it_does_not() {
        assert!(pool_confined(&[]).is_none());
        let mut held = state(3);
        held.pinned = vec![(line(40, "nvme0q1", &[2]), 2)];
        let p = pool_confined(&[held.clone()]).unwrap();
        assert_eq!(p.status, Status::Held, "{}", p.detail);
        assert!(
            p.detail
                .contains("no device interrupt may run on two or more"),
            "{}",
            p.detail
        );
        assert!(
            p.detail
                .contains("to be charged there: irq 40 nvme0q1 on CPU 2"),
            "{}",
            p.detail
        );
        assert!(
            p.detail.contains("The per-CPU sources (LOC, RES)"),
            "{}",
            p.detail
        );
        assert!(
            p.detail.contains("not covered by this premise"),
            "{}",
            p.detail
        );
        assert!(p.detail.contains("irqbalance runs"), "{}", p.detail);
        assert_eq!(p.pools.as_ref().unwrap().len(), 1);

        let mut failed = state(3);
        failed.spanning = vec![(line(9, "acpi", &[0, 1, 2, 3]), vec![2, 3])];
        failed.failed_readings = 1;
        let p = pool_confined(&[held.clone(), failed]).unwrap();
        assert_eq!(p.status, Status::Failed);
        assert!(
            p.detail.contains(
                "/box on CPUs 2,3: may run on two or more of its CPUs: irq 9 acpi on CPUs 2,3"
            ),
            "{}",
            p.detail
        );

        let p = pool_confined(&[held.clone(), state(0)]).unwrap();
        assert_eq!(p.status, Status::Unknown);
        assert!(p.detail.contains("not read"), "{}", p.detail);

        let mut unread = state(2);
        unread.unread = vec![41];
        let p = pool_confined(&[held, unread]).unwrap();
        assert_eq!(p.status, Status::Unknown);
        assert!(
            p.detail
                .contains("the allowed CPUs of irq 41 were unreadable"),
            "{}",
            p.detail
        );
    }
}
