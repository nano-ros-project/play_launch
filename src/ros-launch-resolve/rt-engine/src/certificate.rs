//! Each bounded verdict as a case rlm's Lean checker can test (#34).
//!
//! rlm proves, in `proofs/RlmProofs/Check/Response.lean`, that a
//! response-time claim passes `Check.answer` only if it holds
//! (`answer_sound`). The checker does not repeat the search: it is given the
//! busy period's length and each job's start and end, and tests the
//! inequalities once. This module writes, for one CPU, the case
//! `lake exe rta-check` reads: the format of record is rlm's
//! `proofs/docs/rta-check-format.md` (version 1, or version 4 where a
//! callback states a tail).
//!
//! **What comes from the analysis.** The claim `R` and the busy period's
//! length are the verdict's own number: for a thread with one callback the
//! window [`crate::analyse`] found is its response bound. The jobs' starts
//! and ends are not something the analysis computes, since its bound is one
//! window for every job, so they are found here as the least points that meet
//! the checker's inequalities. A rejected case therefore means the window the
//! engine claimed is not one the proof backs, or a job of it ends later than
//! the claim allows.
//!
//! **What the checker's model can state.** Separate preemptive threads on one
//! CPU, each callback released periodically with jitter: a callback is a
//! task, its level its thread's place by priority (0 the most urgent), a
//! threshold of its own level, a slot of its own. A thread's callbacks take
//! ranks where play_launch's executor runs them ([`Dispatch::Ranked`]), 0 the
//! most urgent. That executor looks at everything ready before each callback,
//! so none waits one more pass (`waits`), and it takes one message at a time
//! (`bursts`). One callback of a lower rank may be running when another is
//! released, which is the claim's `blocking`. A load is a task too, just
//! above the threads it delays. Every premise the checker reads is stated
//! false, which is what such a core is; a core that does not fit is refused
//! with the reason ([`Unfit`]), never written with a guess.
//!
//! **The executor's tail** (#234, rlm format 4). Where a callback states a
//! tail ([`crate::Callback::tail`]), each task's cost is its callback's, its
//! tail is `facts.tail_cost`, and `R` ends at the end of the callback
//! (`r_ends: "callback"`, `answerOwnTail`): every job that can delay the
//! claimed one is charged its cost and its tail, an earlier job of the
//! claimed task included, and the claimed job's finish asks only for its
//! callback's cost. The engine's bound reaches the end of the tail, so it
//! meets that claim. One executor thread per container shares no lock
//! between levels, so no `tail_lock` is stated, and each task holds its own
//! level, which `taskTailsHold` asks.
//!
//! **A system** (#234, rlm format 6, [`SystemCase`]). A callback a message
//! releases has no period anyone proved, so a case states its releases
//! `"unproved"` (format 5) and nothing at its level or below is proved. A
//! system holds several CPUs' cases and a stream from each such callback's
//! sender: where the sender's claim is accepted and the callback's jitter
//! covers the sender's jitter, its bound and the delivery, the stream holds
//! and the callback's releases are proved (`system_sound`). The checker names
//! what a stream that holds takes on trust: its `best`, `dmin` and `dmax`.

use crate::{Arrival, Core, Dispatch, Fact, Ns, Outcome, Release, Verdict};
#[cfg(any(test, feature = "old-writer"))]
use serde::Serialize;

/// The case format this writes (`format` in rlm's document) where no
/// callback states a tail.
pub const FORMAT: u32 = 1;

/// The case format where a callback states a tail (rlm #129).
pub const FORMAT_TAIL: u32 = 4;

/// The case format where a task's releases are not proved (#234): format 4
/// with `facts.tasks[m].releases`.
pub const FORMAT_RELEASES: u32 = 5;

/// The format of a system of cores (rlm #165): format 5 cases and the
/// streams between them.
pub const FORMAT_SYSTEM: u32 = 6;

/// Whether the certificate crate's `line` for `case` says what this crate's
/// own serde writer did, JSON-equal: the differential the move onto
/// ros-contract's certificate crate rests on (#31). `Err` shows both.
#[cfg(any(test, feature = "old-writer"))]
pub fn same_as_old_writer<T: Serialize>(case: &T, line: &str) -> Result<(), String> {
    let old = serde_json::to_value(case).map_err(|e| e.to_string())?;
    let new: serde_json::Value =
        serde_json::from_str(line).map_err(|e| format!("not JSON: {e}: {line}"))?;
    if old == new {
        Ok(())
    } else {
        Err(format!(
            "the certificate crate writes it differently:\n old: {old}\n new: {line}"
        ))
    }
}

/// The format of a system with routes (ros-contract #30, v0.3.81): format 6
/// and chains of tasks joined by its streams, each with a bound.
pub const FORMAT_ROUTES: u32 = 7;

/// The format of a cluster under global fixed priority with its dispatch lag
/// and interrupt sources (ros-contract #151, v0.3.83): format 9 plus
/// `facts.cluster.irq`.
pub const FORMAT_CLUSTER_IRQ: u32 = 12;

/// A cluster of `cpus` identical CPUs under global fixed priority, with its
/// dispatch lag and interrupt sources (format 12). Its claims hold jointly:
/// `rta-check` answers each `bounded` only when every one passes
/// `claimTestIrq` (`answer_irq_sound`), else names the claim at fault.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct ClusterCase {
    pub format: u32,
    pub id: String,
    pub producer: Producer,
    pub facts: ClusterFacts,
    pub claims: Vec<ClusterClaim>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct ClusterFacts {
    pub cluster: Cluster,
    pub tasks: Vec<crate::cluster::LevelTask>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct Cluster {
    pub cpus: u32,
    pub policy: &'static str,
    /// The dispatch lag Δ: a stated premise, measured on Linux.
    pub lag: Ns,
    pub irq: Vec<crate::cluster::IrqSource>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct ClusterClaim {
    pub task: usize,
    #[cfg_attr(any(test, feature = "old-writer"), serde(rename = "R"))]
    pub r: Ns,
}

/// The format of a system with chains (ros-contract #30, v0.3.82): format 7
/// and routes joined by external legs, each a stated bound through a node
/// with no case.
pub const FORMAT_CHAINS: u32 = 10;

/// The format of a pool of workers on a set of CPUs (ros-contract #172,
/// v0.3.83), bounded by its serialised core: a case of its own.
pub const FORMAT_POOL: u32 = 11;

/// A pool of an executor whose dispatch a test pins as work-conserving, as
/// ros-contract's checker reads it (format 11): one bound `R` for every job.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct PoolCase {
    pub format: u32,
    pub id: String,
    pub producer: Producer,
    pub facts: PoolFacts,
    pub claim: PoolClaim,
}

#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct PoolFacts {
    pub pool: PoolHead,
    pub jobs: Vec<PoolJob>,
    pub above: Vec<PoolAbove>,
}

/// The pool, its dispatch and what its run keeps.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct PoolHead {
    pub thread: String,
    pub set: Vec<u32>,
    pub wake: Ns,
    pub handoff: Ns,
    pub dispatch: String,
    pub pinned_by: PinnedBy,
    pub fifo: bool,
    pub set_fixed: bool,
    pub throttling: bool,
    pub confined: bool,
    pub suspends: bool,
}

/// The executor and the test that pin its dispatch.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct PinnedBy {
    pub executor: String,
    pub version: String,
    pub distro: String,
    pub test: String,
}

/// One callback of the pool. `releases` is `proved`, `stream` (with
/// `from`, stated) or `unproved`.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct PoolJob {
    pub task: String,
    pub cost: Ns,
    pub period: Ns,
    pub jitter: Ns,
    pub releases: String,
    #[cfg_attr(
        any(test, feature = "old-writer"),
        serde(skip_serializing_if = "Option::is_none")
    )]
    pub from: Option<String>,
}

/// Work of the set at the pool's priority (`equal`, with its own bound
/// `R`) or above (`above`).
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct PoolAbove {
    pub name: String,
    pub cpu: u32,
    pub cost: Ns,
    pub period: Ns,
    pub jitter: Ns,
    pub priority: String,
    #[cfg_attr(
        any(test, feature = "old-writer"),
        serde(rename = "R", skip_serializing_if = "Option::is_none")
    )]
    pub r: Option<Ns>,
    pub releases: String,
    #[cfg_attr(
        any(test, feature = "old-writer"),
        serde(skip_serializing_if = "Option::is_none")
    )]
    pub from: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct PoolClaim {
    #[cfg_attr(any(test, feature = "old-writer"), serde(rename = "R"))]
    pub r: Ns,
}

/// The format of a system judged jointly (ros-contract #206, v0.3.84): format
/// 6 with every stream assumed. The checker answers each case with every
/// stream's releases and checks each hop and that the stream graph is
/// acyclic: `{"joint": "holds"}`, sound by `joint_sound_rules`, or
/// `"not_shown"` and format 6's answers. It certifies a subscription fed by
/// a timer on its own level and core, which format 6 refuses. No routes or
/// chains: a format 13 line with either is a decode error.
pub const FORMAT_JOINT: u32 = 13;

/// The id of the format 7 or 10 copy of a system with routes or chains (see
/// [`SystemCase::routes_copy`]).
pub fn routes_id(system: &str) -> String {
    format!("{system}-routes")
}

/// The format of a core on one CPU of a pool's set, below the pool
/// (ros-contract #208, v0.3.85): a pool case and a format 5 case of the
/// threads below it.
pub const FORMAT_BELOW: u32 = 14;

/// A core below a pool (format 14). The pool is charged on `cpu` as one task
/// above the whole core: what of the pool's `above` and `equal` work is on
/// `cpu`, and the pool's demand over a window `R - 1` longer, `R` its
/// format 11 bound. The core's claims are answered only where the pool is.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct BelowCase {
    pub format: u32,
    pub id: String,
    pub producer: Producer,
    pub cpu: u32,
    pub pool: PoolCase,
    pub core: Case,
}

/// `core`'s case below `pool` on `cpu` (format 14). `core` holds the threads
/// below the pool on that CPU and their own loads, followed by `charged`
/// loads that state the pool's charge there, at no priority (above every
/// thread); its claims are `verdicts`, found with that charge. The charge's
/// loads are left out of the case, since the checker charges the pool
/// itself, at level 0 (`Unfit::Tail` where a level of the core would not be
/// below it). A core with tails keeps them (v0.3.86).
#[allow(clippy::too_many_arguments)] // the pool case and its CPU are the format's two halves
pub fn below_case(
    core: &Core,
    verdicts: &[Verdict],
    charged: usize,
    cpu: u32,
    pool: PoolCase,
    id: &str,
    producer: Producer,
    premises: Premises,
) -> Result<BelowCase, Unfit> {
    let mut case = case(
        core,
        verdicts,
        &format!("{id}-core"),
        producer.clone(),
        premises,
    )?;
    let kept = case.facts.tasks.len() - charged;
    case.facts.tasks.truncate(kept);
    case.facts.slot.truncate(kept);
    // The charge was the one most urgent level; what is left starts at 1.
    if case
        .facts
        .tasks
        .iter()
        .any(|t| t.level == 0 || t.threshold == 0)
    {
        return Err(Unfit::Tail);
    }
    for t in &mut case.facts.tasks {
        t.releases = Some("proved");
    }
    case.claims.retain(|c| c.task < kept);
    if let Some(tails) = &mut case.facts.tail_cost {
        tails.retain(|t| t.task < kept);
    }
    case.format = FORMAT_RELEASES;
    case.check = "answer";
    case.r_ends.get_or_insert("tail");
    Ok(BelowCase {
        format: FORMAT_BELOW,
        id: id.to_string(),
        producer,
        cpu,
        pool,
        core: case,
    })
}

impl ClusterCase {
    /// The case of `tasks` on `cpus` CPUs with lag `lag` and sources `irq`,
    /// claiming each bound [`crate::cluster::global_fp_lag_irq`] finds.
    pub fn new(
        id: &str,
        producer: Producer,
        cpus: u32,
        tasks: Vec<crate::cluster::LevelTask>,
        lag: Ns,
        irq: Vec<crate::cluster::IrqSource>,
    ) -> Self {
        let claims = crate::cluster::global_fp_lag_irq(cpus, &tasks, lag, &irq)
            .into_iter()
            .enumerate()
            .filter_map(|(task, r)| Some(ClusterClaim { task, r: r? }))
            .collect();
        ClusterCase {
            format: FORMAT_CLUSTER_IRQ,
            id: id.to_string(),
            producer,
            facts: ClusterFacts {
                cluster: Cluster {
                    cpus,
                    policy: "global_fixed_priority",
                    lag,
                    irq,
                },
                tasks,
            },
            claims,
        }
    }
}

/// A system: several cores' cases and the streams that release a callback on
/// one by the messages of a callback on another (format 6). A consumer's
/// releases are proved only through a stream that holds: its producer bounded,
/// one period, and the consumer's jitter at least the producer's plus the
/// spread of its response and the delivery. ros-contract proves what a stream
/// that holds gives every run that keeps it (`system_sound`).
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct SystemCase {
    pub format: u32,
    pub id: String,
    pub producer: Producer,
    pub cases: Vec<Case>,
    pub streams: Vec<Stream>,
    /// Format 7: each chain of tasks joined by `streams`, with its bound.
    /// Absent in a format 6 line, where it is a decode error.
    #[cfg_attr(
        any(test, feature = "old-writer"),
        serde(skip_serializing_if = "Vec::is_empty")
    )]
    pub routes: Vec<Route>,
    /// Format 10: routes joined by external legs, with a bound each.
    #[cfg_attr(
        any(test, feature = "old-writer"),
        serde(skip_serializing_if = "Vec::is_empty")
    )]
    pub chains: Vec<Chain>,
}

/// One chain of a system (format 10): routes and external legs, alternating,
/// starting and ending with a route. The checker sums each route's total and
/// each leg's stated bound. A leg is never checked: a chain certified
/// through one is certified on its statement (`assumed.legs`).
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct Chain {
    pub legs: Vec<Leg>,
    pub bound: Ns,
}

/// A leg of a [`Chain`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
#[cfg_attr(any(test, feature = "old-writer"), serde(rename_all = "snake_case"))]
pub enum Leg {
    Route(RouteLeg),
    /// From the route before publishing on its output to the route after
    /// taking that change from outside: transport in, the node with no case,
    /// transport out. `from_out` is for the reader.
    External {
        from_out: String,
        bound: Ns,
    },
}

/// A route within a chain: a first task and the streams it crosses.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct RouteLeg {
    pub start: End,
    pub streams: Vec<usize>,
}

/// One route of a system (format 7): its first task, the streams it crosses
/// in order (each one's consumer is the next task), and its bound. The
/// checker sums the first task's and each consumer's claimed `R` and each
/// stream's `dmax`: `certified` where that is at most `bound`, every task is
/// answered bounded and every stream holds (`route_check_sound`), assuming
/// no message on the route is lost.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct Route {
    pub start: End,
    pub streams: Vec<usize>,
    pub bound: Ns,
}

/// A task of a system: its case's place in `cases` and its task.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct End {
    pub case: usize,
    pub task: usize,
}

/// One stream of a system. `best`, `dmin` and `dmax` are stated and never
/// checked: the checker names them as assumed for a stream that holds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct Stream {
    pub consumer: End,
    pub producer: End,
    /// The producer's best case, 0 where none is stated.
    pub best: Ns,
    /// The least and the most time a message is on its way.
    pub dmin: Ns,
    pub dmax: Ns,
}

impl SystemCase {
    /// The system of `cases`, each made a format 5 case, with `streams`
    /// (`consumer.task` of each is stated `"stream"`).
    pub fn new(id: &str, producer: Producer, cases: Vec<Case>, streams: Vec<Stream>) -> Self {
        let mut cases: Vec<Case> = cases.into_iter().map(Case::as_format_5).collect();
        for s in &streams {
            cases[s.consumer.case].facts.tasks[s.consumer.task].releases = Some("stream");
        }
        SystemCase {
            format: FORMAT_SYSTEM,
            id: id.to_string(),
            producer,
            cases,
            streams,
            routes: Vec::new(),
            chains: Vec::new(),
        }
    }

    /// Add `chain`, which makes this a format 10 system; its index.
    pub fn add_chain(&mut self, chain: Chain) -> usize {
        self.format = FORMAT_CHAINS;
        self.chains.push(chain);
        self.chains.len() - 1
    }

    /// What the checker sums for `chain`: each route's total and each leg's
    /// bound. `None` where a route has none.
    pub fn chain_total(&self, chain: &Chain) -> Option<Ns> {
        let mut total: Ns = 0;
        for leg in &chain.legs {
            let n = match leg {
                Leg::Route(r) => self.route_total(&Route {
                    start: r.start,
                    streams: r.streams.clone(),
                    bound: 0,
                })?,
                Leg::External { bound, .. } => *bound,
            };
            total = total.checked_add(n)?;
        }
        Some(total)
    }

    /// The system as format 13, judged jointly, without its routes and
    /// chains, which format 13 does not take.
    pub fn joint(&self) -> SystemCase {
        SystemCase {
            format: FORMAT_JOINT,
            routes: Vec::new(),
            chains: Vec::new(),
            ..self.clone()
        }
    }

    /// Where the system has routes or chains, a copy for them alone, in its
    /// own format (7, or 10 with chains): its id and its cases' ids are
    /// suffixed, so its claims' answers never stand for the format 13
    /// line's. A route or chain is certified as format 7 or 10 certifies
    /// it, every stream on it holding as format 6 builds them.
    pub fn routes_copy(&self) -> Option<SystemCase> {
        if self.routes.is_empty() && self.chains.is_empty() {
            return None;
        }
        let mut copy = self.clone();
        copy.id = routes_id(&self.id);
        for c in &mut copy.cases {
            c.id = routes_id(&c.id);
        }
        Some(copy)
    }

    /// Add `route`, which makes this a format 7 system; its index.
    pub fn add_route(&mut self, route: Route) -> usize {
        self.format = self.format.max(FORMAT_ROUTES);
        self.routes.push(route);
        self.routes.len() - 1
    }

    /// The claimed `R` of `end`, if its case claims one.
    pub fn claimed(&self, end: End) -> Option<Ns> {
        self.cases
            .get(end.case)?
            .claims
            .iter()
            .find(|c| c.task == end.task)
            .map(|c| c.r)
    }

    /// What the checker sums for `route`: the claimed `R` of each task on it
    /// and each stream's `dmax`. `None` where a task has no claim or a stream
    /// does not exist, which the checker answers `unknown`.
    pub fn route_total(&self, route: &Route) -> Option<Ns> {
        let mut total = self.claimed(route.start)?;
        for &k in &route.streams {
            let s = self.streams.get(k)?;
            total = total
                .checked_add(s.dmax)?
                .checked_add(self.claimed(s.consumer)?)?;
        }
        Some(total)
    }
}

/// One case: one core and the claims to check on it.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct Case {
    pub format: u32,
    pub id: String,
    pub producer: Producer,
    pub facts: Facts,
    pub origin: &'static str,
    pub check: &'static str,
    /// Format 4: where `R` ends. Always `"callback"` here.
    #[cfg_attr(
        any(test, feature = "old-writer"),
        serde(skip_serializing_if = "Option::is_none")
    )]
    pub r_ends: Option<&'static str>,
    pub claims: Vec<Claim>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct Producer {
    pub name: String,
    pub version: String,
}

/// `CoreFacts`.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct Facts {
    pub tasks: Vec<Task>,
    pub locks: bool,
    pub tail: bool,
    pub slot: Vec<u32>,
    /// Format 4: each task's own tail, for the tasks that state one.
    #[cfg_attr(
        any(test, feature = "old-writer"),
        serde(skip_serializing_if = "Option::is_none")
    )]
    pub tail_cost: Option<Vec<TailCost>>,
    /// The locks the tasks share, where `locks` is stated true
    /// ([`Case::with_ceiling_lock`]).
    #[cfg_attr(
        any(test, feature = "old-writer"),
        serde(skip_serializing_if = "Option::is_none")
    )]
    pub lock_facts: Option<Vec<LockFacts>>,
    /// Whether a lock can be taken inside another; stated with `lock_facts`.
    #[cfg_attr(
        any(test, feature = "old-writer"),
        serde(skip_serializing_if = "Option::is_none")
    )]
    pub nested: Option<bool>,
}

/// One lock (`facts.lock_facts`), under an immediate priority ceiling, or a
/// plain mutex whose takers all have one level.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct LockFacts {
    /// `"ceiling"` or `"plain"`.
    pub protocol: &'static str,
    /// The level a holder runs at: its most urgent taker's, which for a
    /// plain lock is every taker's.
    pub ceiling: u32,
    pub takers: Vec<Taker>,
}

/// A task that takes a lock, and the longest it holds it.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct Taker {
    pub task: usize,
    pub section: Ns,
}

/// One task's tail (`facts.tail_cost`, format 4).
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct TailCost {
    pub task: usize,
    pub cost: Ns,
}

impl Facts {
    /// The tasks with each one's tail charged to its cost: what the checker
    /// judges every job but the claimed one's finish by.
    fn charged(&self) -> Vec<Task> {
        let mut tasks = self.tasks.clone();
        for t in self.tail_cost.iter().flatten() {
            tasks[t.task].cost = tasks[t.task].cost.saturating_add(t.cost);
        }
        tasks
    }
}

/// `Rta.Task`, with the per-task premises of `CoreFacts`.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct Task {
    pub level: u32,
    pub rank: u32,
    pub threshold: u32,
    pub cost: Ns,
    pub period: Ns,
    pub jitter: Ns,
    pub budgeted: bool,
    pub suspends: bool,
    pub waits: bool,
    pub bursts: bool,
    /// Format 5: `"unproved"` where nothing proves that the task's releases
    /// keep its `period` and `jitter` (a callback a message releases); absent
    /// is proved. Format 6: `"stream"` where a stream of the system may
    /// prove them.
    #[cfg_attr(
        any(test, feature = "old-writer"),
        serde(skip_serializing_if = "Option::is_none")
    )]
    pub releases: Option<&'static str>,
    /// Format 5 on (ros-contract #220): a timer its executor can set late,
    /// by the read-to-sleep section and the jitter it has besides. `jitter`
    /// already holds the lateness; the checker computes it again and refuses
    /// a jitter below `base_jitter` plus it.
    #[cfg_attr(
        any(test, feature = "old-writer"),
        serde(skip_serializing_if = "Option::is_none")
    )]
    pub set_late: Option<SetLate>,
}

/// `facts.tasks[m].set_late` (ros-contract #220).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct SetLate {
    pub section: Ns,
    pub base_jitter: Ns,
}

/// One claim: task `task` responds within `R` of its actual release.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct Claim {
    pub task: usize,
    #[cfg_attr(any(test, feature = "old-writer"), serde(rename = "R"))]
    pub r: Ns,
    pub found: Found,
}

/// `Found`.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(any(test, feature = "old-writer"), derive(Serialize))]
pub struct Found {
    pub blocking: Ns,
    pub length: Ns,
    pub starts: Vec<Ns>,
    pub ends: Vec<Ns>,
}

/// Why a core cannot be stated in the checker's model.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Unfit {
    /// A thread runs several callbacks in an order nothing states: rclcpp's
    /// own executor.
    SeveralCallbacks(String),
    /// A thread that runs its callbacks by rank shares its priority with
    /// another. The model orders a whole level by rank, and no rank relates
    /// the callbacks of two threads.
    RanksInTie(String),
    /// Released by several streams, or by another callback's message that
    /// [`crate::Analysis::stated`] did not turn into a period and a jitter.
    NotPeriodic(String),
    /// A fact is missing, so there is nothing to claim.
    Missing(String),
    /// A load stated by several pairs (#161) whose verdicts no one pair
    /// gives: the checker's task is one pair.
    SeveralPairs(String),
    /// A thread of several workers ([`crate::Dispatch::Pooled`], #35): no
    /// proof covers it, and its work delays every other task of the core, so
    /// the whole core is refused.
    Pooled(String),
    /// Below a pool (format 14), a level of the core the pool's charge does
    /// not stay above.
    Tail,
}

/// What the realizer states of the core that the engine's model does not
/// carry: every task gets these premises.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Premises {
    /// A budget can hold a thread back during a busy period. On Linux that is
    /// real-time throttling (`sched_rt_runtime_us` below its period, 950 ms of
    /// 1 s by default) or a fair-server reservation; `false` only where it is
    /// off or shown not to engage. `true` makes every claim unanalysable.
    pub budgeted: bool,
    /// A job can wait mid-run (I/O, a lock, a sleep), not only for its next
    /// release. `true` makes every claim unanalysable.
    pub suspends: bool,
}

/// The case for one core and its verdicts (in [`crate::analyse`]'s order).
/// Only [`Outcome::Bounded`] verdicts become claims.
///
/// The tasks are the threads' callbacks, in the order given, then the loads.
///
/// Threads at one priority share a level, each with a slot of its own and
/// rank 0: `SCHED_FIFO` runs a started thread until it blocks and passes the
/// CPU among equals in FIFO order, and rlm's proof holds for any order among
/// tasks of equal rank (`ahead`, `Rta/Levels.lean`) with no preemption inside
/// a level.
pub fn case(
    core: &Core,
    verdicts: &[Verdict],
    id: &str,
    producer: Producer,
    premises: Premises,
) -> Result<Case, Unfit> {
    // A load with several pairs (#161) is charged the least of them, which
    // one task cannot state. Where one pair of each such load gives the same
    // bounded verdicts alone, that pair is the task, and the claims are
    // the same numbers; otherwise the core is refused.
    if core.loads.iter().any(|l| !l.also.is_empty()) {
        return single_pair(core, verdicts)
            .ok_or_else(|| {
                Unfit::SeveralPairs(
                    core.loads
                        .iter()
                        .find(|l| !l.also.is_empty())
                        .map_or_else(String::new, |l| l.name.clone()),
                )
            })
            .and_then(|single| case(&single, verdicts, id, producer, premises));
    }
    // (urgency, rank, cost, arrival, name): a thread's urgency is
    // 2 * priority, a load's just above the threads it delays.
    let mut work: Vec<(i64, u32, Ns, Arrival, Option<String>)> = Vec::new();
    // Each task's tail, by task.
    let mut tails: Vec<Ns> = Vec::new();
    if let Some(t) = core.threads.iter().find(|t| t.dispatch == Dispatch::Pooled) {
        return Err(Unfit::Pooled(t.name.clone()));
    }
    for t in &core.threads {
        if let Some(m) = t.missing.first() {
            return Err(Unfit::Missing(m.clone()));
        }
        if t.dispatch != Dispatch::Ranked && t.callbacks.len() > 1 {
            return Err(Unfit::SeveralCallbacks(t.name.clone()));
        }
        let mut ranks: Vec<i64> = t.callbacks.iter().map(|c| c.rank).collect();
        ranks.sort_unstable_by(|a, b| b.cmp(a));
        ranks.dedup();
        let tied = |o: &&crate::Thread| o.name != t.name && o.priority == t.priority;
        let ties: Vec<&crate::Thread> = core.threads.iter().filter(tied).collect();
        // A thread that runs by rank beside threads of its priority (#234):
        // play_launch's executor yields to them before each look, so a ready
        // one of them runs before its next pick. Each of them runs one
        // callback, stated at rank 0, served with each other in any order
        // (ros-contract's equal ranks, #139), and the ranked thread's ranks
        // come after. Two threads that both run by rank take turns, which no
        // rank order states.
        let ranked_tie = ranks.len() > 1 && !ties.is_empty();
        if ranked_tie && ties.iter().any(|o| o.callbacks.len() > 1) {
            return Err(Unfit::RanksInTie(t.name.clone()));
        }
        // A one-callback thread tied with a thread that runs by rank.
        let beside_ranked = ties.iter().any(|o| {
            let mut r: Vec<i64> = o.callbacks.iter().map(|c| c.rank).collect();
            r.sort_unstable();
            r.dedup();
            r.len() > 1
        });
        for cb in &t.callbacks {
            let cost = match &cb.cost {
                Fact::Known(c) => *c,
                Fact::Missing(m) => return Err(Unfit::Missing(m.clone())),
            };
            let arrival = match cb.releases.as_slice() {
                [Release::Every(Fact::Known(a))] => *a,
                [Release::Every(Fact::Missing(m))] => return Err(Unfit::Missing(m.clone())),
                _ => return Err(Unfit::NotPeriodic(cb.name.clone())),
            };
            let rank = if beside_ranked {
                0
            } else {
                ranks.iter().position(|&r| r == cb.rank).unwrap() as u32 + u32::from(ranked_tie)
            };
            let urgency = 2 * t.priority as i64;
            work.push((urgency, rank, cost, arrival, Some(cb.name.clone())));
            tails.push(cb.tail);
        }
    }
    for l in &core.loads {
        let (cost, arrival) = match &l.work {
            Fact::Known(w) => *w,
            Fact::Missing(m) => return Err(Unfit::Missing(m.clone())),
        };
        let urgency = l.above.map_or(i64::MAX, |p| 2 * p as i64 + 1);
        work.push((urgency, 0, cost, arrival, None));
        tails.push(0);
    }
    let blocking = core
        .blocking
        .iter()
        .try_fold(0u64, |sum, b| match &b.longest {
            Fact::Known(n) => Ok(sum.saturating_add(*n)),
            Fact::Missing(m) => Err(Unfit::Missing(m.clone())),
        })?;
    // Level 0 is the most urgent; equal urgency is one level.
    let mut urgencies: Vec<i64> = work.iter().map(|w| w.0).collect();
    urgencies.sort_unstable_by(|a, b| b.cmp(a));
    urgencies.dedup();
    let level_of = |u: i64| urgencies.iter().position(|&x| x == u).unwrap() as u32;
    let tasks: Vec<Task> = work
        .iter()
        .map(|&(u, rank, cost, a, _)| Task {
            level: level_of(u),
            rank,
            threshold: level_of(u),
            cost,
            period: a.period,
            jitter: a.jitter,
            budgeted: premises.budgeted,
            suspends: premises.suspends,
            waits: false,
            bursts: false,
            set_late: None,
            releases: None,
        })
        .collect();
    let tail_cost: Option<Vec<TailCost>> = tails.iter().any(|&t| t > 0).then(|| {
        tails
            .iter()
            .enumerate()
            .filter(|&(_, &c)| c > 0)
            .map(|(task, &cost)| TailCost { task, cost })
            .collect()
    });
    let facts = Facts {
        slot: (0..tasks.len() as u32).collect(),
        tasks,
        locks: false,
        tail: tail_cost.is_some(),
        tail_cost,
        lock_facts: None,
        nested: None,
    };
    let charged = facts.charged();
    let mut claims = Vec::new();
    for (i, (.., name)) in work.iter().enumerate() {
        let Some(name) = name else { continue };
        let Some(v) = verdicts.iter().find(|v| &v.callback == name) else {
            continue;
        };
        let Outcome::Bounded(r) = v.outcome else {
            continue;
        };
        // The busy period the claim is judged over: the claim itself where it
        // is one, which a window is. Where the engine counted the callback run
        // by run (#492), the claim is below it, and the least one is found.
        let length = if is_busy(&charged, i, blocking, r) {
            r
        } else {
            busy(&charged, i, blocking).unwrap_or(r)
        };
        claims.push(Claim {
            task: i,
            r,
            found: found(&charged, i, blocking, length, facts.tasks[i].cost),
        });
    }
    let tailed = facts.tail;
    Ok(Case {
        format: if tailed { FORMAT_TAIL } else { FORMAT },
        id: id.to_string(),
        producer,
        facts,
        origin: "actual",
        check: "answer",
        r_ends: tailed.then_some("callback"),
        claims,
    })
}

impl Case {
    /// Split the case where the tasks `unproved` are released by something
    /// no proof covers, a message (#234, rlm format 5).
    ///
    /// The first case states them `releases: "unproved"` and keeps the claims
    /// that format 5 judges: those on a level more urgent than every
    /// unproved task. A task's level is cut when an unproved task is on it
    /// or on a more urgent one, since the proof takes the releases of every
    /// task that can delay a claim as given.
    ///
    /// The second case, `None` when nothing is cut, keeps the cut claims
    /// with the releases stated as given, in the format the case had, so
    /// that the checker still judges their arithmetic. Its answer is not a
    /// proof, and its id ends in `-given` to say so.
    pub fn split_releases(mut self, unproved: &[usize]) -> (Case, Option<Case>) {
        if unproved.is_empty() {
            return (self, None);
        }
        let cut = unproved
            .iter()
            .map(|&m| self.facts.tasks[m].level)
            .min()
            .expect("not empty");
        let (kept, given): (Vec<Claim>, Vec<Claim>) = std::mem::take(&mut self.claims)
            .into_iter()
            .partition(|c| self.facts.tasks[c.task].level < cut);
        let twin = (!given.is_empty()).then(|| Case {
            id: format!("{}-given", self.id),
            claims: given,
            ..self.clone()
        });
        for &m in unproved {
            self.facts.tasks[m].releases = Some("unproved");
        }
        self.format = FORMAT_RELEASES;
        self.r_ends.get_or_insert("callback");
        self.claims = kept;
        (self, twin)
    }

    /// State one lock under a priority ceiling, held at most `section`, never
    /// inside another lock, which each of the tasks `takers` can take, and so
    /// can work less urgent than every task of the case.
    ///
    /// The claims do not change: the core they came from has to charge
    /// `section` as blocking already, and the checker refuses a claim whose
    /// blocking is below it. That less urgent work is one more task, last,
    /// its releases unproved: it delays a claim only by the lock, and without
    /// it the least urgent claim would seem to have nobody to wait for.
    pub fn with_ceiling_lock(mut self, section: Ns, takers: &[usize]) -> Case {
        /// No claim reads it: the task is less urgent than each.
        const PERIOD: Ns = 1_000_000_000;
        let tasks = &mut self.facts.tasks;
        let ceiling = takers
            .iter()
            .map(|&t| tasks[t].level)
            .min()
            .expect("a lock that some task takes");
        let least = tasks.iter().map(|t| t.level).max().expect("not empty") + 1;
        let below = tasks.len();
        tasks.push(Task {
            level: least,
            rank: 0,
            threshold: least,
            cost: section,
            period: PERIOD.max(section),
            jitter: 0,
            budgeted: false,
            suspends: false,
            waits: false,
            bursts: false,
            releases: Some("unproved"),
            set_late: None,
        });
        self.facts.slot.push(below as u32);
        self.facts.locks = true;
        self.facts.nested = Some(false);
        self.facts.lock_facts = Some(vec![LockFacts {
            protocol: "ceiling",
            ceiling,
            takers: takers
                .iter()
                .copied()
                .chain([below])
                .map(|task| Taker { task, section })
                .collect(),
        }]);
        self.as_format_5()
    }

    /// The case with each lock its tasks take stated, and whether one can be
    /// taken inside another (`nested`): `locks` lists, for each, the tasks
    /// that take it and how long each holds it, with what it takes inside.
    /// Under a ceiling, the case's blocking must already cover
    /// a less urgent task's section; a plain lock whose takers have one level
    /// adds none. The checker judges both, and refuses a plain lock whose
    /// takers differ and a nested one under a ceiling.
    pub fn with_locks(mut self, plain: bool, nested: bool, locks: &[Vec<(usize, Ns)>]) -> Case {
        let tasks = &self.facts.tasks;
        let facts = locks
            .iter()
            .filter_map(|takers| {
                Some(LockFacts {
                    protocol: if plain { "plain" } else { "ceiling" },
                    ceiling: takers.iter().map(|&(t, _)| tasks[t].level).min()?,
                    takers: takers
                        .iter()
                        .map(|&(task, section)| Taker { task, section })
                        .collect(),
                })
            })
            .collect();
        self.facts.locks = true;
        self.facts.nested = Some(nested);
        self.facts.lock_facts = Some(facts);
        self.as_format_5()
    }

    /// The case as format 5, which every case of a system is: the releases
    /// field read, and `R` to the end of the callback, which is the whole job
    /// where no tail is stated.
    pub fn as_format_5(mut self) -> Case {
        self.format = FORMAT_RELEASES;
        self.r_ends.get_or_insert("callback");
        self
    }

    /// Drop each claim that the checker's inequalities do not give, and return
    /// the tasks of those dropped.
    ///
    /// For a core that [`crate::Analysis::stated`] changed. Where a callback
    /// and what sends its message run in one busy period, the analysis counts
    /// the message with its cause, and its window can be shorter than the one
    /// a period and a jitter give. The bound holds; the certificate cannot
    /// state why. On any other core a claim that fails is a defect of the
    /// engine and must reach the checker, so this is not called there.
    pub fn drop_unstated(&mut self) -> Vec<usize> {
        let charged = self.facts.charged();
        let own = |i: usize| self.facts.tasks[i].cost;
        let (kept, dropped) = std::mem::take(&mut self.claims)
            .into_iter()
            .partition::<Vec<_>, _>(|c| solves_up_to(&charged, c.task, &c.found, c.r, own(c.task)));
        self.claims = kept;
        dropped.into_iter().map(|c| c.task).collect()
    }
}

/// The core with each load of several pairs reduced to one, chosen so that
/// its bounded verdicts are the given ones; `None` when no choice is.
fn single_pair(core: &Core, verdicts: &[Verdict]) -> Option<Core> {
    let bounded = |v: &[Verdict]| -> Vec<(String, Ns)> {
        v.iter()
            .filter_map(|v| match v.outcome {
                Outcome::Bounded(r) => Some((v.callback.clone(), r)),
                _ => None,
            })
            .collect()
    };
    let want = bounded(verdicts);
    // Every choice of one pair per load, the first that matches. The loads
    // of a host are few, and each has a few pairs.
    let choices: Vec<Vec<(Ns, Arrival)>> = core
        .loads
        .iter()
        .map(|l| match &l.work {
            Fact::Known(w) => std::iter::once(*w).chain(l.also.iter().copied()).collect(),
            Fact::Missing(_) => Vec::new(),
        })
        .collect();
    let total: usize = choices.iter().map(|c| c.len().max(1)).product();
    for mut n in 0..total.min(4096) {
        let mut single = core.clone();
        for (l, c) in single.loads.iter_mut().zip(&choices) {
            if !c.is_empty() {
                l.work = Fact::Known(c[n % c.len()]);
                n /= c.len();
            }
            l.also.clear();
        }
        let found = crate::analyse(std::slice::from_ref(&single));
        if bounded(&found.verdicts[0]) == want {
            return Some(single);
        }
    }
    None
}

/// `eta` of rlm's `Arrivals.lean`: `(Δ + J + (T - 1)) / T`.
fn eta(t: &Task, window: Ns) -> Ns {
    if t.period == 0 {
        return 0;
    }
    window.saturating_add(t.jitter).saturating_add(t.period - 1) / t.period
}

fn demand(t: &Task, window: Ns) -> Ns {
    eta(t, window).saturating_mul(t.cost)
}

/// The busy period of length `length` (the engine's window) and the least
/// start and end of each of its jobs that meet `Rta.Solves`, or with a tail
/// `SolvesUpTo`. `section` is what the core states as blocking. `tasks` are
/// charged their tails ([`Facts::charged`]); `own` is task `i`'s callback
/// cost, all its job's finish asks for.
fn found(tasks: &[Task], i: usize, section: Ns, length: Ns, own: Ns) -> Found {
    let me = &tasks[i];
    // A callback of this level and a lower rank that has started runs on.
    let running = tasks
        .iter()
        .filter(|t| t.level == me.level && t.rank > me.rank)
        .map(|t| t.cost)
        .max()
        .unwrap_or(0);
    let blocking = section.saturating_add(running);
    // `before`: a more urgent task, or one of this level and at least this
    // rank, runs ahead of a job that has not started. `preempts`: only a more urgent one
    // runs once it has (threshold = level).
    let before: Vec<&Task> = tasks
        .iter()
        .enumerate()
        .filter(|&(m, t)| {
            m != i && (t.level < me.level || (t.level == me.level && t.rank <= me.rank))
        })
        .map(|(_, t)| t)
        .collect();
    let preempts: Vec<&Task> = tasks
        .iter()
        .enumerate()
        .filter(|&(m, t)| m != i && t.level < me.level)
        .map(|(_, t)| t)
        .collect();
    let least = |from: Ns, f: &dyn Fn(Ns) -> Ns| -> Ns {
        let mut x = from;
        for _ in 0..1_000_000 {
            let next = f(x);
            if next <= x {
                return x;
            }
            x = next;
            if x > crate::HORIZON {
                break;
            }
        }
        // No point within the horizon: written as 0, which the checker
        // reads as a job that has not started, and refuses.
        0
    };
    let jobs = eta(me, length);
    let mut starts = Vec::new();
    let mut ends = Vec::new();
    for q in 0..jobs {
        let base = blocking.saturating_add(q.saturating_mul(me.cost));
        let s = least(base, &|s| {
            base.saturating_add(before.iter().map(|t| demand(t, s + 1)).sum::<Ns>())
        });
        let f = least(s.saturating_add(own), &|f| {
            s.saturating_add(own).saturating_add(
                preempts
                    .iter()
                    .map(|t| demand(t, f).saturating_sub(demand(t, s + 1)))
                    .sum::<Ns>(),
            )
        });
        starts.push(s);
        ends.push(f);
    }
    Found {
        blocking,
        length,
        starts,
        ends,
    }
}

/// The least busy period of task `i`'s level and rank: `L` with `L >=
/// blocking + demand(L)` of every task that runs ahead of one of its jobs, its
/// own included. `None` where there is none within the horizon.
fn busy(tasks: &[Task], i: usize, section: Ns) -> Option<Ns> {
    let mut l: Ns = 1;
    for _ in 0..1_000_000 {
        let next = busy_demand(tasks, i, section, l);
        if next <= l {
            return Some(l);
        }
        l = next;
        if l > crate::HORIZON {
            break;
        }
    }
    None
}

/// Whether `l` is a busy period of task `i`'s level and rank.
fn is_busy(tasks: &[Task], i: usize, section: Ns, l: Ns) -> bool {
    l > 0 && busy_demand(tasks, i, section, l) <= l
}

/// What blocks task `i` once, and what every task that runs ahead of one of
/// its jobs, its own included, releases in `l`.
fn busy_demand(tasks: &[Task], i: usize, section: Ns, l: Ns) -> Ns {
    let me = &tasks[i];
    let running = tasks
        .iter()
        .filter(|t| t.level == me.level && t.rank > me.rank)
        .map(|t| t.cost)
        .max()
        .unwrap_or(0);
    tasks
        .iter()
        .filter(|t| t.level < me.level || (t.level == me.level && t.rank <= me.rank))
        .map(|t| demand(t, l))
        .fold(section.saturating_add(running), Ns::saturating_add)
        .max(1)
}

/// The Lean `Solves` inequalities with `X = 0`, and `covers` for the
/// actual release, on separate threads: a mirror of
/// `Check.solves`. It is not the oracle; `lake exe rta-check` is, and
/// `tests/lean_certificates.rs` compares the two.
#[cfg(test)]
fn solves(tasks: &[Task], i: usize, w: &Found, r: Ns) -> bool {
    solves_up_to(tasks, i, w, r, tasks[i].cost)
}

/// [`solves`] with `own` in place of task `i`'s cost in its job's finish only:
/// `Check.solvesUpTo` (`Check/OwnTail.lean`), `tasks` charged their tails.
fn solves_up_to(tasks: &[Task], i: usize, w: &Found, r: Ns, own: Ns) -> bool {
    let me = &tasks[i];
    let ahead = |t: &Task| (t.level, t.rank) <= (me.level, me.rank);
    let before = |m: usize| m != i && ahead(&tasks[m]);
    // `Blocking`: every task that can hold this one's level once started.
    if tasks
        .iter()
        .any(|t| t.threshold <= me.level && !ahead(t) && t.cost > w.blocking)
    {
        return false;
    }
    let preempts = |m: usize| m != i && tasks[m].level < me.level;
    let competes = |m: usize| m == i || before(m);
    let sum = |k: &dyn Fn(usize) -> bool, g: &dyn Fn(&Task) -> Ns| -> Ns {
        (0..tasks.len())
            .filter(|&m| k(m))
            .map(|m| g(&tasks[m]))
            .sum()
    };
    if w.length == 0 || w.blocking + sum(&competes, &|t| demand(t, w.length)) > w.length {
        return false;
    }
    (0..eta(me, w.length) as usize).all(|q| {
        let s = w.starts.get(q).copied().unwrap_or(0);
        let f = w.ends.get(q).copied().unwrap_or(0);
        w.blocking + q as Ns * me.cost + sum(&before, &|t| demand(t, s + 1)) <= s
            && s + own
                + sum(&preempts, &|t| {
                    demand(t, f).saturating_sub(demand(t, s + 1))
                })
                <= f
            && f <= r + (q as Ns * me.period).saturating_sub(me.jitter)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Blocking, Callback, Dispatch, Load, Thread, analyse};

    fn thread(name: &str, priority: i32, cost: Ns, period: Ns, jitter: Ns) -> Thread {
        Thread {
            name: name.into(),
            priority,
            dispatch: Dispatch::AnyOrder,
            callbacks: vec![Callback {
                tail: 0,
                name: format!("{name}.cb"),
                cost: Fact::Known(cost),
                best: None,
                releases: vec![Release::Every(Fact::Known(Arrival { period, jitter }))],
                rank: 0,
            }],
            missing: Vec::new(),
        }
    }

    /// The engine's own premises, for these synthetic cores.
    const NONE: Premises = Premises {
        budgeted: false,
        suspends: false,
    };

    fn producer() -> Producer {
        Producer {
            name: "ros-launch-rt-engine".into(),
            version: "test".into(),
        }
    }

    #[test]
    fn a_bounded_verdict_becomes_a_claim_the_inequalities_accept() {
        let core = Core {
            threads: vec![thread("hi", 20, 2, 10, 0), thread("lo", 10, 3, 20, 1)],
            loads: Vec::new(),
            blocking: vec![Blocking {
                name: "kernel".into(),
                longest: Fact::Known(1),
            }],
        };
        let verdicts = analyse(std::slice::from_ref(&core)).verdicts.remove(0);
        let case = case(&core, &verdicts, "two", producer(), NONE).expect("fits");
        assert_eq!(case.claims.len(), 2);
        assert_eq!(case.facts.tasks[0].level, 0, "the more urgent thread");
        assert_eq!(case.facts.tasks[1].level, 1);
        for c in &case.claims {
            assert!(solves(&case.facts.tasks, c.task, &c.found, c.r), "{c:?}");
        }
        // The claim of the less urgent thread is the engine's window: its
        // own cost, the more urgent one's, and the blocking.
        let lo = case.claims.iter().find(|c| c.task == 1).unwrap();
        assert_eq!((lo.r, lo.found.length), (6, 6));
    }

    /// A claim smaller than the window does not pass the mirror: what is
    /// checked is the engine's number, not one this module makes up.
    #[test]
    fn a_claim_below_the_window_is_refused() {
        let core = Core {
            threads: vec![thread("hi", 20, 2, 10, 0), thread("lo", 10, 3, 20, 0)],
            ..Default::default()
        };
        let verdicts = analyse(std::slice::from_ref(&core)).verdicts.remove(0);
        let case = case(&core, &verdicts, "two", producer(), NONE).unwrap();
        let lo = case.claims.iter().find(|c| c.task == 1).unwrap();
        assert!(solves(&case.facts.tasks, 1, &lo.found, lo.r));
        assert!(!solves(&case.facts.tasks, 1, &lo.found, lo.r - 1));
    }

    /// A claim below its busy period, as a callback counted run by run gives
    /// (#492), is judged over that period: the claim is not a busy period
    /// itself, and stated as one it was refused though it holds.
    #[test]
    fn a_claim_below_the_busy_period_is_judged_over_it() {
        let core = Core {
            threads: vec![thread("hi", 20, 2, 4, 0), thread("lo", 10, 2, 5, 4)],
            ..Default::default()
        };
        let mut verdicts = analyse(std::slice::from_ref(&core)).verdicts.remove(0);
        let window = case(&core, &verdicts, "w", producer(), NONE).unwrap();
        let lo = window.claims.iter().find(|c| c.task == 1).unwrap().clone();
        let t = &window.facts.tasks[1];
        let per_run = (lo.found.ends.iter().enumerate())
            .map(|(q, e)| e - (q as Ns * t.period).saturating_sub(t.jitter))
            .max()
            .unwrap();
        assert!(per_run < lo.r, "{per_run} is below the window {}", lo.r);
        verdicts[1].outcome = Outcome::Bounded(per_run);
        let below = case(&core, &verdicts, "r", producer(), NONE).unwrap();
        let claim = below.claims.iter().find(|c| c.task == 1).unwrap();
        assert_eq!((claim.r, claim.found.length), (per_run, lo.r));
        assert!(solves(&below.facts.tasks, 1, &claim.found, per_run));
        assert!(!solves(&below.facts.tasks, 1, &claim.found, per_run - 1));
    }

    /// The busy period of a level and rank, by hand: the task `me` (level 1,
    /// rank 1) waits for level 0, for its level's ranks 0 and 1, its tie
    /// included, and once for the longest of its level's lower ranks. Not for
    /// a lower level, nor a lower rank of another level.
    #[test]
    fn the_busy_period_is_the_levels_and_ranks() {
        let task = |level, rank, cost| Task {
            level,
            rank,
            threshold: level,
            cost,
            period: 20,
            jitter: 0,
            budgeted: false,
            suspends: false,
            waits: false,
            bursts: false,
            set_late: None,
            releases: None,
        };
        let tasks = [
            Task {
                period: 10,
                ..task(0, 5, 2)
            },
            task(1, 0, 1),
            task(1, 1, 3),
            task(1, 1, 2),
            task(1, 2, 4),
            task(2, 0, 5),
        ];
        // 4 once, then 2 per 10 and 1 + 3 + 2 per 20: 4 + 4 + 6 = 14.
        assert_eq!(busy(&tasks, 2, 0), Some(14));
        assert!(is_busy(&tasks, 2, 0, 14));
        assert!(!is_busy(&tasks, 2, 0, 13));
        assert_eq!(busy(&tasks, 2, 1), Some(15), "a section blocks once more");
    }

    /// Over a small domain of three threads at three priorities, every claim
    /// written meets the inequalities: what `lake exe rta-check` will test.
    #[test]
    fn every_claim_on_a_small_domain_meets_the_inequalities() {
        let mut checked = 0;
        for (c0, p0) in [(1, 4), (2, 6), (3, 9)] {
            for (c1, p1, j1) in [(1, 6, 0), (2, 9, 2), (3, 12, 1)] {
                for (c2, p2) in [(1, 20), (4, 30)] {
                    let core = Core {
                        threads: vec![
                            thread("a", 3, c0, p0, 0),
                            thread("b", 2, c1, p1, j1),
                            thread("c", 1, c2, p2, 0),
                        ],
                        ..Default::default()
                    };
                    let verdicts = analyse(std::slice::from_ref(&core)).verdicts.remove(0);
                    let case = case(&core, &verdicts, "d", producer(), NONE).unwrap();
                    for c in &case.claims {
                        assert!(
                            solves(&case.facts.tasks, c.task, &c.found, c.r),
                            "{core:?}\n{c:?}"
                        );
                        checked += 1;
                    }
                }
            }
        }
        assert!(checked > 30, "{checked}");
    }

    /// A system (format 6, #234): each case is format 5, each stream's
    /// consumer is stated `"stream"`, a task with no stream stays as it was,
    /// and every claim is kept.
    #[test]
    fn a_system_states_its_cases_as_format_5_and_marks_each_consumer() {
        let core = Core {
            threads: vec![thread("a", 5, 1, 9, 0), thread("b", 3, 1, 9, 0)],
            ..Default::default()
        };
        let verdicts = analyse(std::slice::from_ref(&core)).verdicts.remove(0);
        let one = case(&core, &verdicts, "cpu-0", producer(), NONE).unwrap();
        assert_eq!(one.format, FORMAT);
        // As the resolver gives a system its case: split, with every claim
        // back, since a stream that holds proves them.
        let (mut two, twin) = one.clone().split_releases(&[1]);
        assert!(twin.is_some(), "the claim below the message has a twin");
        two.claims = one.claims.clone();
        let system = SystemCase::new(
            "system",
            producer(),
            vec![
                one,
                Case {
                    id: "cpu-1".into(),
                    ..two
                },
            ],
            vec![Stream {
                consumer: End { case: 1, task: 1 },
                producer: End { case: 0, task: 0 },
                best: 0,
                dmin: 0,
                dmax: 4,
            }],
        );
        let json = serde_json::to_value(&system).unwrap();
        assert_eq!(json["format"], 6);
        for c in json["cases"].as_array().unwrap() {
            assert_eq!(c["format"], 5);
            assert_eq!(c["r_ends"], "callback");
        }
        assert!(
            json["cases"][0]["facts"]["tasks"][1]
                .get("releases")
                .is_none()
        );
        assert_eq!(json["cases"][1]["facts"]["tasks"][1]["releases"], "stream");
        assert_eq!(
            json["streams"],
            serde_json::json!([{
                "consumer": { "case": 1, "task": 1 },
                "producer": { "case": 0, "task": 0 },
                "best": 0, "dmin": 0, "dmax": 4
            }])
        );
    }

    #[test]
    fn a_tail_is_stated_in_format_4() {
        let mut core = Core {
            threads: vec![thread("a", 5, 1, 9, 0), thread("b", 3, 1, 9, 0)],
            ..Default::default()
        };
        core.threads[1].callbacks[0].tail = 2;
        let verdicts = analyse(std::slice::from_ref(&core)).verdicts.remove(0);
        let c = case(&core, &verdicts, "tail", producer(), NONE).unwrap();
        let json = serde_json::to_value(&c).unwrap();
        assert_eq!(json["format"], 4);
        assert_eq!(json["r_ends"], "callback");
        assert_eq!(json["facts"]["tail"], true);
        // Each task's cost is its callback's; the tail is listed apart, for
        // the tasks that have one.
        assert_eq!(json["facts"]["tasks"][1]["cost"], 1);
        assert_eq!(
            json["facts"]["tail_cost"],
            serde_json::json!([{ "task": 1, "cost": 2 }])
        );
        let charged = c.facts.charged();
        for claim in &c.claims {
            let own = c.facts.tasks[claim.task].cost;
            assert!(solves_up_to(
                &charged,
                claim.task,
                &claim.found,
                claim.r,
                own
            ));
        }
    }

    #[test]
    fn the_case_has_the_format_of_record() {
        let core = Core {
            threads: vec![thread("only", 5, 1, 4, 0)],
            ..Default::default()
        };
        let verdicts = analyse(std::slice::from_ref(&core)).verdicts.remove(0);
        let json =
            serde_json::to_value(case(&core, &verdicts, "one", producer(), NONE).unwrap()).unwrap();
        assert_eq!(json["format"], 1);
        assert!(json.get("r_ends").is_none() && json["facts"].get("tail_cost").is_none());
        assert_eq!(json["origin"], "actual");
        assert_eq!(json["check"], "answer");
        assert_eq!(json["facts"]["slot"], serde_json::json!([0]));
        assert_eq!(json["facts"]["locks"], false);
        let task = &json["facts"]["tasks"][0];
        for key in ["level", "rank", "threshold", "cost", "period", "jitter"] {
            assert!(task[key].is_u64(), "{key}: {task}");
        }
        for key in ["budgeted", "suspends", "waits", "bursts"] {
            assert_eq!(task[key], false, "{key}");
        }
        let claim = &json["claims"][0];
        assert!(claim["R"].is_u64(), "{claim}");
        for key in ["blocking", "length", "starts", "ends"] {
            assert!(!claim["found"][key].is_null(), "{key}: {claim}");
        }
    }

    #[test]
    fn a_core_the_model_cannot_state_is_refused_with_its_reason() {
        let mut two = thread("t", 5, 1, 4, 0);
        two.callbacks.push(two.callbacks[0].clone());
        let core = Core {
            threads: vec![two],
            ..Default::default()
        };
        assert!(matches!(
            case(&core, &[], "x", producer(), NONE),
            Err(Unfit::SeveralCallbacks(_))
        ));
    }

    /// #35: a thread of several workers is standard analysis, not proved, so
    /// no certificate states it, nor anything else on its CPU, which its work
    /// delays. One callback on one thread is what a certificate states best,
    /// so it is refused even then.
    #[test]
    fn a_certificate_never_carries_a_pooled_thread() {
        let mut pooled = thread("pool", 5, 1, 4, 0);
        pooled.dispatch = Dispatch::Pooled;
        let other = thread("other", 9, 1, 4, 0);
        for threads in [vec![pooled.clone()], vec![other.clone(), pooled]] {
            let core = Core {
                threads,
                ..Default::default()
            };
            let verdicts = &crate::analyse(std::slice::from_ref(&core)).verdicts[0];
            assert!(
                verdicts
                    .iter()
                    .all(|v| matches!(v.outcome, crate::Outcome::Bounded(_))),
                "bounded, so only the certificate refuses it"
            );
            assert!(matches!(
                case(&core, verdicts, "x", producer(), NONE),
                Err(Unfit::Pooled(name)) if name == "pool"
            ));
        }
        // The same core with a single-threaded executor is stated.
        let core = Core {
            threads: vec![thread("pool", 5, 1, 4, 0)],
            ..Default::default()
        };
        let verdicts = &crate::analyse(std::slice::from_ref(&core)).verdicts[0];
        assert!(case(&core, verdicts, "x", producer(), NONE).is_ok());
    }

    fn ranked(name: &str, priority: i32, callbacks: &[(i64, Ns, Ns)]) -> Thread {
        let mut t = thread(name, priority, 1, 1, 0);
        t.dispatch = Dispatch::Ranked;
        let one = t.callbacks.remove(0);
        t.callbacks = callbacks
            .iter()
            .enumerate()
            .map(|(n, &(rank, cost, period))| Callback {
                name: format!("{name}.{n}"),
                cost: Fact::Known(cost),
                releases: vec![Release::Every(Fact::Known(Arrival { period, jitter: 0 }))],
                rank,
                ..one.clone()
            })
            .collect();
        t
    }

    /// play_launch's executor: one level, a rank and a slot per callback. The
    /// most urgent one waits for the longest less urgent one that is running.
    #[test]
    fn a_ranked_thread_is_one_level_with_ranks() {
        let core = Core {
            threads: vec![
                ranked("box", 5, &[(7, 2, 40), (3, 6, 60), (3, 4, 80), (-1, 5, 90)]),
                thread("above", 9, 1, 10, 0),
            ],
            blocking: vec![Blocking {
                name: "kernel".into(),
                longest: Fact::Known(1),
            }],
            ..Default::default()
        };
        let verdicts = analyse(std::slice::from_ref(&core)).verdicts.remove(0);
        let case = case(&core, &verdicts, "ranked", producer(), NONE).unwrap();
        let place: Vec<(u32, u32)> = case.facts.tasks.iter().map(|t| (t.level, t.rank)).collect();
        assert_eq!(place, [(1, 0), (1, 1), (1, 1), (1, 2), (0, 0)]);
        assert_eq!(case.facts.slot, [0, 1, 2, 3, 4]);
        let blocking: Vec<Ns> = case.claims.iter().map(|c| c.found.blocking).collect();
        assert_eq!(blocking, [7, 6, 6, 1, 1]);
        for c in &case.claims {
            assert!(solves(&case.facts.tasks, c.task, &c.found, c.r), "{c:?}");
            assert!(!solves(
                &case.facts.tasks,
                c.task,
                &c.found,
                c.found.ends[0] - 1
            ));
        }
    }

    /// #234: beside a thread of one callback at its priority, a thread that
    /// runs by rank is stated with that callback at rank 0, ahead of its
    /// own, since its executor yields to it before each look. Beside one of
    /// several callbacks it is refused: two such take turns.
    #[test]
    fn ranks_beside_a_tied_thread_come_after_it() {
        let two = |ranks: [i64; 2], equal: Thread| Core {
            threads: vec![
                ranked("box", 5, &[(ranks[0], 2, 40), (ranks[1], 6, 60)]),
                equal,
            ],
            ..Default::default()
        };
        let ok = case(
            &two([1, 0], thread("equal", 5, 1, 10, 0)),
            &[],
            "x",
            producer(),
            NONE,
        )
        .unwrap();
        let ranks: Vec<u32> = ok.facts.tasks.iter().map(|t| t.rank).collect();
        assert_eq!(ranks, [1, 2, 0], "box's after equal's");
        // #31: a ranked tie, as ros-contract's certificate crate writes it.
        same_as_old_writer(&ok, &crate::cert_line::CertLine::line(&ok).unwrap()).unwrap();
        assert!(
            ok.facts
                .tasks
                .iter()
                .all(|t| t.level == ok.facts.tasks[0].level)
        );
        let several = ranked("equal", 5, &[(1, 1, 10), (0, 1, 20)]);
        assert!(matches!(
            case(&two([1, 0], several), &[], "x", producer(), NONE),
            Err(Unfit::RanksInTie(n)) if n == "box"
        ));
        // With one rank there is no order to state.
        let flat = case(
            &two([1, 1], thread("equal", 5, 1, 10, 0)),
            &[],
            "x",
            producer(),
            NONE,
        )
        .unwrap();
        assert!(flat.facts.tasks.iter().all(|t| t.rank == 0));
        same_as_old_writer(&flat, &crate::cert_line::CertLine::line(&flat).unwrap()).unwrap();
    }

    /// Two threads at one priority are one level, each its own slot: the
    /// claims meet the inequalities, with the other thread counted ahead of a
    /// job that has not started and never preempting one that has.
    #[test]
    fn threads_at_one_priority_share_a_level() {
        let core = Core {
            threads: vec![
                thread("a", 5, 1, 4, 0),
                thread("b", 5, 2, 6, 1),
                thread("c", 9, 1, 10, 0),
            ],
            ..Default::default()
        };
        let verdicts = analyse(std::slice::from_ref(&core)).verdicts.remove(0);
        let case = case(&core, &verdicts, "tie", producer(), NONE).unwrap();
        // #31: a ranked tie, as ros-contract's certificate crate writes it.
        same_as_old_writer(&case, &crate::cert_line::CertLine::line(&case).unwrap()).unwrap();
        let levels: Vec<u32> = case.facts.tasks.iter().map(|t| t.level).collect();
        assert_eq!(levels, [1, 1, 0]);
        assert_eq!(case.facts.slot, [0, 1, 2]);
        assert_eq!(case.claims.len(), 3);
        for c in &case.claims {
            assert!(solves(&case.facts.tasks, c.task, &c.found, c.r), "{c:?}");
        }
    }

    #[test]
    fn the_premises_are_stated_on_every_task() {
        let core = Core {
            threads: vec![thread("a", 5, 1, 4, 0), thread("b", 3, 1, 8, 0)],
            ..Default::default()
        };
        let p = Premises {
            budgeted: true,
            suspends: false,
        };
        let case = case(&core, &[], "p", producer(), p).unwrap();
        assert!(case.facts.tasks.iter().all(|t| t.budgeted && !t.suspends));
    }

    /// #161: a load of several windows. One thread's bound is always one
    /// window's own, so its case states that window and the checker's
    /// mirror accepts it; two threads whose bounds take different windows
    /// fit no one task, and the core is refused, never stated with a guess.
    #[test]
    fn a_load_of_several_windows_is_stated_by_one_where_one_gives_the_bounds() {
        let pair = |cost: Ns, period: Ns| {
            (
                cost,
                Arrival {
                    period,
                    jitter: period - cost,
                },
            )
        };
        let load = Load {
            name: "middleware".into(),
            above: None,
            work: Fact::Known(pair(1_666, 10_000)),
            also: vec![pair(3_882, 100_000)],
            after: None,
        };
        let one = Core {
            threads: vec![thread("long", 1, 30_000, 200_000, 0)],
            loads: vec![load.clone()],
            ..Default::default()
        };
        let verdicts = analyse(std::slice::from_ref(&one)).verdicts.remove(0);
        let c = case(&one, &verdicts, "one", producer(), NONE).expect("one window fits");
        let task = &c.facts.tasks[1];
        assert_eq!((task.cost, task.period), (3_882, 100_000));
        for claim in &c.claims {
            assert!(solves(&c.facts.tasks, claim.task, &claim.found, claim.r));
        }
        let two = Core {
            threads: vec![
                thread("short", 2, 1_000, 50_000, 0),
                thread("long", 1, 30_000, 200_000, 0),
            ],
            loads: vec![load],
            ..Default::default()
        };
        let verdicts = analyse(std::slice::from_ref(&two)).verdicts.remove(0);
        assert!(matches!(
            case(&two, &verdicts, "two", producer(), NONE),
            Err(Unfit::SeveralPairs(n)) if n == "middleware"
        ));
    }

    /// #372, #34: a route's total is the claimed `R` of its first task and of
    /// each stream's consumer, plus each stream's `dmax`; a task with no
    /// claim, or a stream that does not exist, gives none. Each route added
    /// makes the system format 7 and is numbered in order.
    #[test]
    fn a_route_sums_its_claims_and_deliveries() {
        let task = |cost| Task {
            level: 0,
            rank: 0,
            threshold: 0,
            cost,
            period: 100,
            jitter: 0,
            budgeted: false,
            suspends: false,
            waits: false,
            bursts: false,
            set_late: None,
            releases: None,
        };
        let case = |id: &str, claims: Vec<(usize, Ns)>| Case {
            format: FORMAT_RELEASES,
            id: id.into(),
            producer: Producer {
                name: "t".into(),
                version: "0".into(),
            },
            facts: Facts {
                tasks: vec![task(1), task(2)],
                locks: false,
                lock_facts: None,
                nested: None,
                tail: false,
                slot: vec![0, 1],
                tail_cost: None,
            },
            origin: "actual",
            check: "answer",
            r_ends: Some("callback"),
            claims: claims
                .into_iter()
                .map(|(task, r)| Claim {
                    task,
                    r,
                    found: Found {
                        blocking: 0,
                        length: r,
                        starts: vec![0],
                        ends: vec![r],
                    },
                })
                .collect(),
        };
        let end = |case, task| End { case, task };
        let stream = |p, c, dmax| Stream {
            consumer: c,
            producer: p,
            best: 0,
            dmin: 0,
            dmax,
        };
        let mut sys = SystemCase::new(
            "s",
            Producer {
                name: "t".into(),
                version: "0".into(),
            },
            vec![case("a", vec![(0, 3), (1, 5)]), case("b", vec![(1, 7)])],
            vec![
                stream(end(0, 1), end(1, 0), 4),
                stream(end(0, 0), end(1, 1), 11),
            ],
        );
        assert_eq!(sys.format, FORMAT_SYSTEM);
        assert_eq!(sys.claimed(end(0, 0)), Some(3));
        assert_eq!(sys.claimed(end(0, 1)), Some(5));
        assert_eq!(sys.claimed(end(1, 1)), Some(7));
        assert_eq!(sys.claimed(end(1, 0)), None, "no claim");
        let route = |start, streams| Route {
            start,
            streams,
            bound: 100,
        };
        // 3 + 11 + 7.
        assert_eq!(sys.route_total(&route(end(0, 0), vec![1])), Some(21));
        assert_eq!(sys.route_total(&route(end(0, 0), vec![])), Some(3));
        assert_eq!(
            sys.route_total(&route(end(0, 1), vec![0])),
            None,
            "consumer unclaimed"
        );
        assert_eq!(
            sys.route_total(&route(end(0, 0), vec![9])),
            None,
            "no such stream"
        );
        assert_eq!(sys.add_route(route(end(0, 0), vec![1])), 0);
        assert_eq!(sys.add_route(route(end(0, 1), vec![])), 1);
        assert_eq!(sys.format, FORMAT_ROUTES);
        assert_eq!(sys.routes.len(), 2);
        // ros-contract #206: written as format 13 without its routes, which
        // go in a format 7 copy whose ids are its own, so the copy's claim
        // answers never stand for the joint line's.
        let joint = serde_json::to_value(sys.joint()).unwrap();
        assert_eq!(joint["format"], FORMAT_JOINT);
        assert!(joint.get("routes").is_none(), "format 13 takes no routes");
        let copy = sys.routes_copy().unwrap();
        assert_eq!(copy.format, FORMAT_ROUTES);
        assert_eq!(copy.id, routes_id("s"));
        assert_eq!(copy.cases[0].id, "a-routes");
        assert_eq!(copy.routes, sys.routes);
        sys.routes.clear();
        assert!(sys.routes_copy().is_none(), "no routes, no copy");
    }
}
