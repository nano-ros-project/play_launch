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

// The case types are ros-contract's (`ros-launch-manifest-cert`, #31), under
// the names this crate has always used. Their integers are unit-free; here
// they are nanoseconds, and an index is a task's or a case's place.
pub use ros_launch_manifest_cert::format::{
    AboveLoad as PoolAbove, BelowCase, CacheStream, Chain, Check, Cluster, ClusterCase,
    ClusterClaim, ClusterFacts, CoreCase as Case, CoreClaim as Claim, CoreFacts as Facts,
    CoreTask as Task, CurveStream, ExternalLeg, Found, Hop, Leg, LockFacts, LockProtocol, Origin,
    PinnedBy, Policy, Pool as PoolHead, PoolCase, PoolClaim, PoolFacts, PoolJob, Priority,
    Producer, REnds, Releases, Route, RouteSeg as RouteLeg, SetLate, Silence, SilenceClock, Stream,
    SystemCase, TailCosts, Taker, TaskRef as End, TaskTailCost as TailCost, Timer, Tree,
};

/// The case format this writes (`format` in rlm's document) where no
/// callback states a tail.
pub const FORMAT: u64 = 1;

/// The case format where a callback states a tail (rlm #129).
pub const FORMAT_TAIL: u64 = 4;

/// The case format where a task's releases are not proved (#234): format 4
/// with `facts.tasks[m].releases`.
pub const FORMAT_RELEASES: u64 = 5;

/// The format of a system of cores (rlm #165): format 5 cases and the
/// streams between them.
pub const FORMAT_SYSTEM: u64 = 6;

/// The format of a system with routes (ros-contract #30, v0.3.81): format 6
/// and chains of tasks joined by its streams, each with a bound.
pub const FORMAT_ROUTES: u64 = 7;

/// The format of a system with chains (ros-contract #30, v0.3.82): format 7
/// and routes joined by external legs, each a stated bound through a node
/// with no case.
pub const FORMAT_CHAINS: u64 = 10;

/// The format of a pool of workers on a set of CPUs (ros-contract #172,
/// v0.3.83), bounded by its serialised core: a case of its own.
pub const FORMAT_POOL: u64 = 11;

/// The format of a cluster under global fixed priority with its dispatch lag
/// and interrupt sources (ros-contract #151, v0.3.83): format 9 plus
/// `facts.cluster.irq`.
pub const FORMAT_CLUSTER_IRQ: u64 = 12;

/// The format of a system judged jointly (ros-contract #206, v0.3.84): format
/// 6 with every stream assumed. The checker answers each case with every
/// stream's releases and checks each hop and that the stream graph is
/// acyclic: `{"joint": "holds"}`, sound by `joint_sound_rules`, or
/// `"not_shown"` and format 6's answers. It certifies a subscription fed by
/// a timer on its own level and core, which format 6 refuses. No routes or
/// chains: a format 13 line with either is a decode error.
pub const FORMAT_JOINT: u64 = 13;

/// What [`split_timers`] and [`crate::Analysis::split_streams`] append to a
/// callback's name for its second and later releases: `t/c#release1` is
/// `t/c`'s second release.
pub const SPLIT_MARK: &str = "#release";

/// The index among its callback's releases of the release the task `name`
/// stands for ([`SPLIT_MARK`]): 0 for a callback's own name.
pub fn split_index(name: &str) -> usize {
    name.split_once(SPLIT_MARK)
        .and_then(|(_, i)| i.parse().ok())
        .unwrap_or(0)
}

/// The callback a task written by [`split_timers`] stands for.
pub fn split_base(name: &str) -> &str {
    name.split(SPLIT_MARK).next().unwrap_or(name)
}

/// `core` with each callback that several timers release, and nothing else
/// releases, written as one callback per timer (#663, ros-contract #235):
/// the first keeps its name, the others take [`SPLIT_MARK`] and an index.
/// [`case`] states them as tasks sharing one queue slot, each claimed at
/// the callback's figure. Sound because the callback's jobs are exactly the
/// union of its timers' releases, served in arrival order from one queue:
/// each release is a job of its own costing at most the callback's cost
/// (each copy keeps that cost, and the engine never runs two releases as
/// one run costing more: a run it charges is one callback's cost and
/// tail), and each task states its own timer's period and jitter. The
/// order within a level is not what the checker's rules read, and two
/// pending releases served in one run only remove work. A callback any
/// message releases is left as it is, and its case refused.
pub fn split_timers(core: &Core) -> Core {
    let mut out = core.clone();
    for t in &mut out.threads {
        let mut callbacks = Vec::new();
        for cb in &t.callbacks {
            let timers = cb.releases.len() > 1
                && cb
                    .releases
                    .iter()
                    .all(|r| matches!(r, Release::Every(Fact::Known(_))));
            if !timers {
                callbacks.push(cb.clone());
                continue;
            }
            for (i, r) in cb.releases.iter().enumerate() {
                let mut one = cb.clone();
                if i > 0 {
                    one.name = format!("{}{SPLIT_MARK}{i}", cb.name);
                }
                one.releases = vec![r.clone()];
                debug_assert_eq!(one.cost, cb.cost, "a release costs the callback's cost");
                callbacks.push(one);
            }
        }
        t.callbacks = callbacks;
    }
    out
}

/// `core` with each load of several pairs (#161) made one load per pair,
/// each its own task: charged together they give at least the least of
/// them in any window. A case of it charges more than the engine did, so its
/// claims are not the engine's figures for every callback; it is used for a
/// stream tree's format 21 copy alone, whose members' claims the tree answers
/// (as ros-contract's golden over seed 2741 states such a load, #663).
pub fn split_pairs(core: &Core) -> Core {
    let mut out = core.clone();
    out.loads = core
        .loads
        .iter()
        .flat_map(|l| {
            let mut one = l.clone();
            one.also.clear();
            let rest = l.also.iter().enumerate().map(move |(k, &w)| crate::Load {
                name: format!("{}#{}", l.name, k + 1),
                above: l.above,
                work: crate::Fact::Known(w),
                also: vec![],
                after: l.after.clone(),
            });
            std::iter::once(one).chain(rest)
        })
        .collect();
    out
}

/// The format of a system with stream trees (ros-contract v0.3.100; a shared
/// queue is covered since v0.3.101, #235; #663):
/// format 13 with `trees`. Each tree is a root stated `"proved"` and the
/// streams of its case that connect members to it, one message per parent
/// job. `RlmProofs.Check.treeCheck_system_sound`: in every run keeping format
/// 13's run model with the streams well formed and the tree covered, every
/// job of a member answered at `R_m` ends within `R_m` of its own release.
/// A member's own claim is answered `bounded` where its `R` is at least
/// `R_m` (on a case of origin `"actual"`); the others keep format 13's
/// answers.
pub const FORMAT_TREES: u64 = 21;

/// The format of a system whose routes cross sampled hops (ros-contract
/// v0.3.96, #225; play_launch #616): format 18 with `cache_streams`, each a
/// stream into a cache that a timer task reads, a reader's `timer:
/// {max_gap}`, and a route's `hops` in place of `streams`. A cache hop is
/// charged `R + dmax + Tmax + J` of the reader (`walkS`,
/// `sampled_route_sound`), and the producer must emit in order into it
/// (`J + R + dmax <= T + best + dmin`).
pub const FORMAT_SAMPLED: u64 = 19;

/// The format of a system with a route that starts at a silence
/// (ros-contract v0.3.98, `silence_route_sound`; play_launch #616): format
/// 19 with a route's `silence`, whose first task is the watchdog that
/// notices it. [`silence_charge`] is what the checker adds before the walk.
pub const FORMAT_SILENCE: u64 = 20;

/// Routes with curve hops (ros-contract v0.3.102, #237; play_launch #679):
/// format 20 with `curve_streams`, each a hop into a callback whose
/// releases are stated by its own period and jitter (an arrival curve), not
/// carried by a stream. A curve hop is charged the producer's `R` and
/// `dmax`, then the consumer's `R`, with no wait (`walkS`). The consumer
/// must state its releases, and no cache hop may follow a curve hop.
pub const FORMAT_CURVE: u64 = 22;

/// The id of a system's format 21 copy ([`tree_system`]).
pub fn tree_id(id: &str) -> String {
    format!("{id}-tree")
}

/// The stream trees of `system` (#663): on each case, every task stated
/// `"proved"` that sends a stream to a task of the same case is a root, and
/// the streams that reach from it within the case, each consumer fed by one
/// stream, are its tree. A consumer fed by several streams shares its queue
/// and is left out with its subtree, since format 21 shows no tree over one.
pub fn trees_of(system: &SystemCase) -> Vec<Tree> {
    let fed = |e: End| system.streams.iter().filter(|s| s.consumer == e).count();
    let mut out = Vec::new();
    let mut taken: Vec<u64> = Vec::new();
    for (c, case) in system.cases.iter().enumerate() {
        for (t, task) in case.facts.tasks.iter().enumerate() {
            if task.releases.is_some_and(|r| r != Releases::Proved) {
                continue;
            }
            let root = End {
                case: at(c),
                task: at(t),
            };
            if fed(root) > 0 {
                continue;
            }
            let mut members = vec![root];
            let mut streams = Vec::new();
            let mut k = 0;
            while k < members.len() {
                let parent = members[k];
                for (i, st) in system.streams.iter().enumerate() {
                    let i = i as u64;
                    if st.producer == parent
                        && st.consumer.case == root.case
                        && fed(st.consumer) == 1
                        && !members.contains(&st.consumer)
                        && !taken.contains(&i)
                    {
                        members.push(st.consumer);
                        streams.push(i);
                    }
                }
                k += 1;
            }
            if !streams.is_empty() {
                taken.extend(&streams);
                out.push(Tree {
                    root,
                    streams,
                    one_message_per_job: true,
                });
            }
        }
    }
    // A timer task that shares a queue slot ([`split_timers`]) is a task in
    // no tree here, charged with its own answer; [`with_slot_roots`] writes
    // the other reading.
    out
}

/// `tree`, a format 21 copy, with each timer task that shares a queue slot
/// ([`split_timers`]) and is in no tree made the root of a tree of its own,
/// with no streams, as ros-contract's golden `tree-shared-slot-timers`
/// states two timers on one queue; `None` where there is none. Its id takes
/// `-roots`. Both readings are written, since neither shows what the other
/// does: as a task in no tree such a timer is charged with its own answer,
/// which the checker may not give beside the case's messages; as a root it
/// is answered over its whole tree window, far above its own figure, and a
/// claim below that keeps every tree of its case from being shown (both
/// measured, #663).
///
/// Taking a proved answer from either reading is sound (nros 241) on three
/// conditions, which this keeps: the two state the same facts, every task,
/// period, jitter, cost, slot, stream and claim alike, and differ only in
/// their trees and ids ([`same_facts`], asserted here); each answer is read
/// from the one line it came from, whose id it keeps; and neither is built
/// from the other's answers: both come from the engine's verdicts alone,
/// and nothing a checker answers is written into either.
pub fn with_slot_roots(tree: &SystemCase) -> Option<SystemCase> {
    let mut out = tree.clone();
    let trees = out.trees.get_or_insert_with(Vec::new);
    let mut added = false;
    for (c, case) in tree.cases.iter().enumerate() {
        let Some(slot) = &case.facts.slot else {
            continue;
        };
        for t in 0..case.facts.tasks.len() {
            let root = End {
                case: at(c),
                task: at(t),
            };
            let shared = slot
                .iter()
                .enumerate()
                .any(|(o, &s)| o != t && s == slot[t]);
            let fed = tree.streams.iter().any(|s| s.consumer == root);
            let placed = trees.iter().any(|tr| {
                tr.root == root
                    || tr
                        .streams
                        .iter()
                        .any(|&i| tree.streams[ix(i)].consumer == root)
            });
            if shared && !fed && !placed {
                trees.push(Tree {
                    root,
                    streams: Vec::new(),
                    one_message_per_job: true,
                });
                added = true;
            }
        }
    }
    if !added {
        return None;
    }
    out.id = format!("{}-roots", tree.id);
    for c in &mut out.cases {
        c.id = format!("{}-roots", c.id);
    }
    assert!(
        same_facts(tree, &out),
        "the two readings state the same facts"
    );
    Some(out)
}

/// Whether `a` and `b` state the same facts: their cases' tasks, slots,
/// locks, tails, claims and origins, and their streams, all alike; only
/// their ids and trees may differ ([`with_slot_roots`]).
pub fn same_facts(a: &SystemCase, b: &SystemCase) -> bool {
    let strip = |s: &SystemCase| {
        let mut s = s.clone();
        s.id = String::new();
        s.trees = None;
        for c in &mut s.cases {
            c.id = String::new();
        }
        s
    };
    strip(a) == strip(b)
}

/// `system`'s format 21 copy with `trees` (#663): its id and its cases'
/// suffixed ([`tree_id`]), so its answers never stand for another line's;
/// its streams' producers stated proved where they are roots. No routes or
/// chains. `sections` has each case's stated blocking: a tree charges every
/// task in no tree with that task's own answer, so a task the system claims
/// nothing for (a load) is claimed at the least bound the checker accepts
/// ([`crate::joint::least`]).
pub fn tree_system(system: &SystemCase, trees: Vec<Tree>, sections: &[Ns]) -> SystemCase {
    let mut out = SystemCase {
        format: FORMAT_TREES,
        id: tree_id(&system.id),
        routes: None,
        chains: None,
        trees: Some(trees),
        ..system.clone()
    };
    for c in &mut out.cases {
        c.id = tree_id(&c.id);
        // Format 21 shows no tree on a case that states a tail. The engine
        // charges each run its cost and its tail together, and its bound
        // ends at the end of the tail, so each task's tail is folded into its
        // cost and `R` ends at the tail, as the engine counts it.
        if let Some(TailCosts::PerTask(tails)) = c.facts.tail_cost.take() {
            for t in tails {
                let task = &mut c.facts.tasks[ix(t.task)];
                task.cost = task.cost.saturating_add(t.cost);
            }
        }
        c.facts.tail_cost = None;
        c.facts.tail = Some(false);
        c.r_ends = Some(REnds::Tail);
        for t in &mut c.facts.tasks {
            t.releases.get_or_insert(Releases::Proved);
        }
    }
    for (c, &section) in out.cases.iter_mut().zip(sections) {
        let claimed: Vec<u64> = c.claims.iter().map(|cl| cl.task).collect();
        let more: Vec<Claim> = (0..c.facts.tasks.len())
            .filter(|&i| !claimed.contains(&at(i)))
            .filter_map(|i| crate::joint::least(&c.facts, i, section))
            .collect();
        c.claims.extend(more);
        c.claims.sort_by_key(|cl| cl.task);
    }
    for t in out.trees.iter().flatten() {
        out.cases[ix(t.root.case)].facts.tasks[ix(t.root.task)].releases = Some(Releases::Proved);
    }
    out
}

/// The format of a core on one CPU of a pool's set, below the pool
/// (ros-contract #208, v0.3.85): a pool case and a format 5 case of the
/// threads below it.
pub const FORMAT_BELOW: u64 = 14;

/// The format a route or chain needs to enter through a stream from its
/// input's publisher, whose delivery the checker then adds to its total.
pub const FORMAT_ENTRY: u64 = 18;

/// The id of the format 7 or 10 copy of a system with routes or chains (see
/// [`SystemCaseExt::routes_copy`]).
pub fn routes_id(system: &str) -> String {
    format!("{system}-routes")
}

/// A case's or a task's place as the certificate states it.
pub fn at(i: usize) -> u64 {
    i as u64
}

/// A place the certificate states, as an index.
pub fn ix(i: u64) -> usize {
    usize::try_from(i).expect("a place in a case fits a usize")
}

/// The cluster of `tasks` on `cpus` CPUs with lag `lag` and sources `irq`
/// (format 12), claiming each bound [`crate::cluster::global_fp_lag_irq`]
/// finds. Its claims hold jointly: `rta-check` answers each `bounded` only
/// when every one passes `claimTestIrq` (`answer_irq_sound`), else names the
/// claim at fault.
pub fn cluster_case(
    id: &str,
    producer: Producer,
    cpus: u32,
    tasks: Vec<crate::cluster::LevelTask>,
    lag: Ns,
    irq: Vec<crate::cluster::IrqSource>,
) -> ClusterCase {
    let claims = crate::cluster::global_fp_lag_irq(cpus, &tasks, lag, &irq)
        .into_iter()
        .enumerate()
        .filter_map(|(task, r)| {
            Some(ClusterClaim {
                task: at(task),
                r: r?,
                migrations: None,
            })
        })
        .collect();
    ClusterCase::new(
        FORMAT_CLUSTER_IRQ,
        id,
        Some(producer),
        Cluster {
            cpus: u64::from(cpus),
            policy: Policy::GlobalFixedPriority,
            lag: Some(lag),
            irq: Some(
                irq.iter()
                    .map(|s| ros_launch_manifest_cert::format::IrqSource {
                        name: s.name.clone(),
                        cost: s.cost,
                        period: s.period,
                        jitter: s.jitter,
                        r: s.response,
                        cpus: None,
                    })
                    .collect(),
            ),
            no_midrun_migration: None,
            moves_on_events: None,
            locks: None,
            hold_resumes_on_event: None,
        },
        tasks
            .iter()
            .map(|t| {
                ros_launch_manifest_cert::format::LevelTask::new(
                    u64::from(t.level),
                    t.cost,
                    t.period,
                    t.jitter,
                )
            })
            .collect(),
        claims,
    )
}

/// The system of `cases`, each made a format 5 case, with `streams`
/// (`consumer.task` of each is stated `"stream"`): format 6. A consumer's
/// releases are proved only through a stream that holds: its producer
/// bounded, one period, and the consumer's jitter at least the producer's
/// plus the spread of its response and the delivery. ros-contract proves
/// what a stream that holds gives every run that keeps it (`system_sound`).
pub fn system_case(
    id: &str,
    producer: Producer,
    cases: Vec<Case>,
    streams: Vec<Stream>,
) -> SystemCase {
    let mut cases: Vec<Case> = cases.into_iter().map(CaseExt::into_format_5).collect();
    for s in &streams {
        cases[ix(s.consumer.case)].facts.tasks[ix(s.consumer.task)].releases =
            Some(Releases::Stream);
    }
    SystemCase {
        format: FORMAT_SYSTEM,
        id: id.to_string(),
        producer: Some(producer),
        cases,
        streams,
        routes: None,
        chains: None,
        // Format 19's cache streams (ros-contract v0.3.96): none yet (#616).
        cache_streams: None,
        // Format 21's stream trees (ros-contract v0.3.100): none yet (#663).
        trees: None,
        // Format 22's curve streams (ros-contract v0.3.102): none yet (#679).
        curve_streams: None,
    }
}

/// What play_launch adds to ros-contract's system case.
pub trait SystemCaseExt {
    /// Add `route`, which makes this a format 7 system, or a format 18 one
    /// where it enters through a stream; its index.
    fn push_route(&mut self, route: Route) -> usize;
    /// Add `chain`, which makes this a format 10 system, or a format 18 one
    /// where it enters through a stream; its index.
    fn push_chain(&mut self, chain: Chain) -> usize;
    /// Where the system has routes or chains, a copy for them alone, in its
    /// own format (7, 10 with chains, 18 with an entry stream): its id and its cases' ids are
    /// suffixed, so its claims' answers never stand for the format 13
    /// line's. A route or chain is certified as format 7 or 10 certifies
    /// it, every stream on it holding as format 6 builds them.
    fn routes_copy(&self) -> Option<SystemCase>;
    /// Its routes, none where it has none.
    fn route_list(&self) -> &[Route];
    /// Add a cache stream, once, and state its reader a timer with tick gap
    /// `max_gap`; the stream's index. Only the routes copy states them
    /// (format 19, [`FORMAT_SAMPLED`]).
    fn push_cache(&mut self, stream: CacheStream, max_gap: Ns) -> u64;
    /// Add a curve stream, once; its index. Only the routes copy states
    /// them (format 22, [`FORMAT_CURVE`]).
    fn push_curve(&mut self, stream: CurveStream) -> u64;
    /// [`SystemCase::joint`] without what only format 19 reads: its cache
    /// streams and its readers' tick gaps.
    fn plain_joint(&self) -> SystemCase;
    /// Its chains, none where it has none.
    fn chain_list(&self) -> &[Chain];
}

impl SystemCaseExt for SystemCase {
    fn push_route(&mut self, route: Route) -> usize {
        self.format = self.format.max(match route.entry {
            Some(_) => FORMAT_ENTRY,
            None => FORMAT_ROUTES,
        });
        self.add_route(route);
        self.route_list().len() - 1
    }

    fn push_chain(&mut self, chain: Chain) -> usize {
        self.format = self.format.max(match chain.entry {
            Some(_) => FORMAT_ENTRY,
            None => FORMAT_CHAINS,
        });
        self.add_chain(chain);
        self.chain_list().len() - 1
    }

    fn routes_copy(&self) -> Option<SystemCase> {
        if self.route_list().is_empty() && self.chain_list().is_empty() {
            return None;
        }
        let mut copy = self.clone();
        let silent = copy.route_list().iter().any(|r| r.silence.is_some());
        let hops = copy.route_list().iter().filter_map(|r| r.hops.as_deref());
        if hops.clone().flatten().any(|h| matches!(h, Hop::Curve(_))) {
            copy.format = FORMAT_CURVE;
        } else if silent {
            copy.format = FORMAT_SILENCE;
            copy.curve_streams = None;
        } else if hops.count() > 0 {
            copy.format = FORMAT_SAMPLED;
            copy.curve_streams = None;
        } else {
            strip_sampled(&mut copy);
        }
        copy.id = routes_id(&self.id);
        for c in &mut copy.cases {
            c.id = routes_id(&c.id);
        }
        Some(copy)
    }

    fn route_list(&self) -> &[Route] {
        self.routes.as_deref().unwrap_or_default()
    }

    fn push_cache(&mut self, stream: CacheStream, max_gap: Ns) -> u64 {
        let reader =
            &mut self.cases[ix(stream.consumer.case)].facts.tasks[ix(stream.consumer.task)];
        reader.timer = Some(Timer { max_gap });
        let list = self.cache_streams.get_or_insert_with(Vec::new);
        match list.iter().position(|c| c == &stream) {
            Some(k) => at(k),
            None => {
                list.push(stream);
                at(list.len() - 1)
            }
        }
    }

    fn push_curve(&mut self, stream: CurveStream) -> u64 {
        let list = self.curve_streams.get_or_insert_with(Vec::new);
        match list.iter().position(|c| c == &stream) {
            Some(k) => at(k),
            None => {
                list.push(stream);
                at(list.len() - 1)
            }
        }
    }

    fn plain_joint(&self) -> SystemCase {
        let mut j = self.joint();
        strip_sampled(&mut j);
        j
    }

    fn chain_list(&self) -> &[Chain] {
        self.chains.as_deref().unwrap_or_default()
    }
}

/// `s` without format 19's cache streams and tick gaps.
fn strip_sampled(s: &mut SystemCase) {
    s.cache_streams = None;
    s.curve_streams = None;
    for t in s.cases.iter_mut().flat_map(|c| &mut c.facts.tasks) {
        t.timer = None;
    }
}

/// The total ros-contract's checker finds for a format 19 or 22 route from
/// `start` over `hops` (`walkS`): each task's claimed `R`, each releasing
/// stream's `dmax`, for each cache stream its `dmax` and its reader's tick
/// gap and jitter, and for each curve stream its `dmax`. `Err` says why the
/// walk does not go through, where the checker answers `unknown`: a task
/// with no claim, a stream that is not from the task before it, a reader
/// with no tick gap, a producer that need not emit into the cache in order,
/// a curve consumer whose releases are not stated, or a cache hop after a
/// curve hop.
pub fn hops_total(s: &SystemCase, start: End, hops: &[Hop]) -> Result<Ns, String> {
    let task = |e: End| &s.cases[ix(e.case)].facts.tasks[ix(e.task)];
    let claimed = |e: End| {
        s.claimed(e)
            .ok_or_else(|| format!("task {} of case {} has no claim", e.task, e.case))
    };
    let mut at_ = start;
    let mut total = claimed(at_)?;
    for (i, hop) in hops.iter().enumerate() {
        match *hop {
            Hop::Stream(k) => {
                let st = s
                    .streams
                    .get(ix(k))
                    .ok_or_else(|| format!("no stream {k}"))?;
                if st.producer != at_ {
                    return Err(format!("stream {k} is not from the task before it"));
                }
                at_ = st.consumer;
                total = total.saturating_add(st.dmax).saturating_add(claimed(at_)?);
            }
            Hop::Cache(k) => {
                let st = s
                    .cache_streams
                    .as_deref()
                    .and_then(|c| c.get(ix(k)))
                    .ok_or_else(|| format!("no cache stream {k}"))?;
                if st.producer != at_ {
                    return Err(format!("cache stream {k} is not from the task before it"));
                }
                let r = claimed(at_)?;
                let p = task(at_);
                if p.period == 0
                    || p.jitter.saturating_add(r).saturating_add(st.dmax)
                        > p.period.saturating_add(st.best).saturating_add(st.dmin)
                {
                    return Err(format!(
                        "the writer of {} can emit out of order: its jitter, response and \
                         delivery ({} ns) pass its period ({} ns)",
                        st.endpoint,
                        p.jitter.saturating_add(r).saturating_add(st.dmax),
                        p.period
                    ));
                }
                let reader = task(st.consumer);
                let Some(Timer { max_gap }) = reader.timer else {
                    return Err(format!("the reader of {} states no tick gap", st.endpoint));
                };
                at_ = st.consumer;
                total = total
                    .saturating_add(st.dmax)
                    .saturating_add(max_gap)
                    .saturating_add(reader.jitter)
                    .saturating_add(claimed(at_)?);
            }
            // Format 22's curve hop (ros-contract v0.3.102, #679): the
            // producer's `R` is already counted, then `dmax`, then the
            // consumer's own `R`, with no wait: its stated releases are a
            // premise about its arrivals, not a shaper.
            Hop::Curve(k) => {
                let st = s
                    .curve_streams
                    .as_deref()
                    .and_then(|c| c.get(ix(k)))
                    .ok_or_else(|| format!("no curve stream {k}"))?;
                if st.producer != at_ {
                    return Err(format!("curve stream {k} is not from the task before it"));
                }
                // Absent is proved, as rta-check reads a core's task.
                if !matches!(task(st.consumer).releases, None | Some(Releases::Proved)) {
                    return Err(format!(
                        "the consumer of curve stream {k} states no releases of its own, so a \
                         curve hop cannot enter it"
                    ));
                }
                if hops[i + 1..].iter().any(|h| matches!(h, Hop::Cache(_))) {
                    return Err(format!(
                        "a cache hop after curve stream {k}: after a curve hop the walk follows \
                         one job of the consumer, so no cache read after it is carried"
                    ));
                }
                at_ = st.consumer;
                total = total.saturating_add(st.dmax).saturating_add(claimed(at_)?);
            }
        }
    }
    Ok(total)
}

/// What ros-contract's checker charges a route that starts at `silence`, up
/// to the release of the job of `watchdog` that reports it
/// (`silenceCharge`): the silent stream's `dmax`, its consumer's claimed `R`
/// (the credit lag), the timeout and allowance with the clock's error, and
/// the watchdog's tick gap and jitter. The route's walk, [`hops_total`], is
/// added to it. `Err` where the checker answers `unknown`.
pub fn silence_charge(s: &SystemCase, watchdog: End, silence: &Silence) -> Result<Ns, String> {
    let st = s
        .streams
        .get(ix(silence.stream))
        .ok_or_else(|| format!("no stream {}", silence.stream))?;
    let lag = s
        .claimed(st.consumer)
        .ok_or_else(|| "the callback that records the silent stream has no claim".to_string())?;
    let task = &s.cases[ix(watchdog.case)].facts.tasks[ix(watchdog.task)];
    let max_gap = match task.timer {
        Some(Timer { max_gap }) if task.period > 0 => max_gap,
        _ => return Err("the watchdog states no tick gap".into()),
    };
    let c = silence.clock;
    if c.drift >= c.per {
        return Err("the watchdog's clock drifts by its whole rate".into());
    }
    let wait = silence
        .timeout
        .saturating_add(silence.allowance.unwrap_or_default());
    let error = (u128::from(wait.saturating_add(c.granularity)) * u128::from(c.drift))
        .div_ceil(u128::from(c.per - c.drift));
    Ok([
        st.dmax,
        lag,
        wait,
        Ns::try_from(error).unwrap_or(Ns::MAX),
        c.granularity,
        max_gap,
        task.jitter,
    ]
    .into_iter()
    .fold(0, Ns::saturating_add))
}

/// The tasks with each one's tail charged to its cost: what the checker
/// judges every job but the claimed one's finish by.
pub(crate) fn charged(facts: &Facts) -> Vec<Task> {
    let mut tasks = facts.tasks.clone();
    if let Some(TailCosts::PerTask(tails)) = &facts.tail_cost {
        for t in tails {
            let k = ix(t.task);
            tasks[k].cost = tasks[k].cost.saturating_add(t.cost);
        }
    }
    tasks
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
    if let Some(slot) = &mut case.facts.slot {
        slot.truncate(kept);
    }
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
        t.releases = Some(Releases::Proved);
    }
    case.claims.retain(|c| ix(c.task) < kept);
    if let Some(TailCosts::PerTask(tails)) = &mut case.facts.tail_cost {
        tails.retain(|t| ix(t.task) < kept);
    }
    case.format = FORMAT_RELEASES;
    case.check = Check::Answer;
    case.r_ends.get_or_insert(REnds::Tail);
    Ok(BelowCase {
        format: FORMAT_BELOW,
        id: id.to_string(),
        producer: Some(producer),
        cpu: u64::from(cpu),
        pool,
        core: case,
    })
}

/// Why a core cannot be stated in the checker's model.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Unfit {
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
    // Each task's `waits`, by task.
    let mut waiting: Vec<bool> = Vec::new();
    if let Some(t) = core.threads.iter().find(|t| t.dispatch == Dispatch::Pooled) {
        return Err(Unfit::Pooled(t.name.clone()));
    }
    for t in &core.threads {
        if let Some(m) = t.missing.first() {
            return Err(Unfit::Missing(m.clone()));
        }
        // rclcpp's executor serves a snapshot of what was ready: a callback
        // made ready during a pass waits for the next one, so its runs do
        // not keep the level's in-order premise. Its callbacks are stated
        // `waits: true` and answered by passes (ros-contract #232,
        // `Rta/Passes.lean`).
        // A callback [`split_timers`] wrote once per timer is one callback.
        let callbacks = |o: &crate::Thread| {
            o.callbacks
                .iter()
                .filter(|c| !c.name.contains(SPLIT_MARK))
                .count()
        };
        let snapshot = |o: &crate::Thread| o.dispatch != Dispatch::Ranked && callbacks(o) > 1;
        // A level holding such a thread, or two threads of several callbacks
        // that take turns, is stated at one rank: any order among equal ranks
        // covers each executor's order and their interleaving (ros-contract
        // #232), and so claims no order across them.
        let level: Vec<&crate::Thread> = core
            .threads
            .iter()
            .filter(|o| o.priority == t.priority)
            .collect();
        let one_rank = level.iter().any(|o| snapshot(o))
            || level.iter().filter(|o| callbacks(o) > 1).count() >= 2;
        let waits = snapshot(t);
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
        let ranked_tie = ranks.len() > 1 && !ties.is_empty() && !one_rank;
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
            let rank = if beside_ranked || one_rank {
                0
            } else {
                ranks.iter().position(|&r| r == cb.rank).unwrap() as u32 + u32::from(ranked_tie)
            };
            let urgency = 2 * t.priority as i64;
            work.push((urgency, rank, cost, arrival, Some(cb.name.clone())));
            tails.push(cb.tail);
            waiting.push(waits);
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
        waiting.push(false);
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
    let level_of = |u: i64| urgencies.iter().position(|&x| x == u).unwrap() as u64;
    let tasks: Vec<Task> = work
        .iter()
        .zip(&waiting)
        .map(|(&(u, rank, cost, a, _), &waits)| Task {
            level: level_of(u),
            rank: u64::from(rank),
            threshold: level_of(u),
            cost,
            period: a.period,
            jitter: a.jitter,
            budgeted: Some(premises.budgeted),
            suspends: Some(premises.suspends),
            waits: Some(waits),
            bursts: Some(false),
            set_late: None,
            releases: None,
            timer: None,
        })
        .collect();
    let tail_cost: Option<TailCosts> = tails.iter().any(|&t| t > 0).then(|| {
        TailCosts::PerTask(
            tails
                .iter()
                .enumerate()
                .filter(|&(_, &c)| c > 0)
                .map(|(task, &cost)| TailCost {
                    task: at(task),
                    cost,
                })
                .collect(),
        )
    });
    let tailed = tail_cost.is_some();
    // Each task its own slot, but the tasks [`split_timers`] wrote for one
    // callback share the first one's.
    let slot: Vec<u64> = work
        .iter()
        .enumerate()
        .map(|(i, (.., name))| {
            name.as_deref()
                .filter(|n| n.contains(SPLIT_MARK))
                .and_then(|n| {
                    let base = split_base(n);
                    work.iter().position(|w| w.4.as_deref() == Some(base))
                })
                .unwrap_or(i) as u64
        })
        .collect();
    let facts = Facts {
        slot: Some(slot),
        tasks,
        locks: Some(false),
        tail: Some(tailed),
        tail_cost,
        lock_facts: None,
        nested: None,
        tail_lock: None,
        budget_enforced: None,
    };
    let charged = charged(&facts);
    let mut claims = Vec::new();
    for (i, (.., name)) in work.iter().enumerate() {
        let Some(name) = name else { continue };
        let Some(v) = verdicts.iter().find(|v| v.callback == split_base(name)) else {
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
            task: at(i),
            r,
            found: found(&charged, i, blocking, length, facts.tasks[i].cost),
        });
    }
    Ok(Case {
        format: if tailed { FORMAT_TAIL } else { FORMAT },
        id: id.to_string(),
        producer: Some(producer),
        facts,
        origin: Origin::Actual,
        check: Check::Answer,
        r_ends: tailed.then_some(REnds::Callback),
        claims,
    })
}

/// What play_launch does to ros-contract's core case.
pub trait CaseExt: Sized {
    /// See [`split_releases`](CaseExt::split_releases) on [`Case`].
    fn split_releases(self, unproved: &[usize]) -> (Case, Option<Case>);
    /// See [`into_format_5`](CaseExt::into_format_5) on [`Case`].
    fn into_format_5(self) -> Case;
    /// See [`drop_unstated`](CaseExt::drop_unstated) on [`Case`].
    fn drop_unstated(&mut self) -> Vec<usize>;
    /// See [`with_ceiling_lock`](CaseExt::with_ceiling_lock) on [`Case`].
    fn with_ceiling_lock(self, section: Ns, takers: &[usize]) -> Case;
    /// See [`with_locks`](CaseExt::with_locks) on [`Case`].
    fn with_locks(self, plain: bool, nested: bool, locks: &[Vec<(usize, Ns)>]) -> Case;
}

impl CaseExt for Case {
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
    fn split_releases(mut self, unproved: &[usize]) -> (Case, Option<Case>) {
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
            .partition(|c| self.facts.tasks[ix(c.task)].level < cut);
        let twin = (!given.is_empty()).then(|| Case {
            id: format!("{}-given", self.id),
            claims: given,
            ..self.clone()
        });
        for &m in unproved {
            self.facts.tasks[m].releases = Some(Releases::Unproved);
        }
        self.format = FORMAT_RELEASES;
        self.r_ends.get_or_insert(REnds::Callback);
        self.claims = kept;
        (self, twin)
    }

    /// The case as format 5, which every case of a system is: the releases
    /// field read, and `R` to the end of the callback, which is the whole job
    /// where no tail is stated.
    fn into_format_5(mut self) -> Case {
        self.format = FORMAT_RELEASES;
        self.r_ends.get_or_insert(REnds::Callback);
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
    fn drop_unstated(&mut self) -> Vec<usize> {
        let charged = charged(&self.facts);
        let own = |i: usize| self.facts.tasks[i].cost;
        let (kept, dropped) = std::mem::take(&mut self.claims)
            .into_iter()
            .partition::<Vec<_>, _>(|c| {
                solves_up_to(&charged, ix(c.task), &c.found, c.r, own(ix(c.task)))
            });
        self.claims = kept;
        dropped.into_iter().map(|c| ix(c.task)).collect()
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
    fn with_ceiling_lock(mut self, section: Ns, takers: &[usize]) -> Case {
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
            budgeted: Some(false),
            suspends: Some(false),
            waits: Some(false),
            bursts: Some(false),
            releases: Some(Releases::Unproved),
            set_late: None,
            timer: None,
        });
        self.facts.slot.get_or_insert_with(Vec::new).push(at(below));
        self.facts.locks = Some(true);
        self.facts.nested = Some(false);
        self.facts.lock_facts = Some(vec![LockFacts {
            protocol: LockProtocol::Ceiling,
            ceiling,
            takers: takers
                .iter()
                .copied()
                .chain([below])
                .map(|task| Taker {
                    task: at(task),
                    section: Some(section),
                })
                .collect(),
        }]);
        self.into_format_5()
    }

    /// The case with each lock its tasks take stated, and whether one can be
    /// taken inside another (`nested`): `locks` lists, for each, the tasks
    /// that take it and how long each holds it, with what it takes inside.
    /// Under a ceiling, the case's blocking must already cover
    /// a less urgent task's section; a plain lock whose takers have one level
    /// adds none. The checker judges both, and refuses a plain lock whose
    /// takers differ and a nested one under a ceiling.
    fn with_locks(mut self, plain: bool, nested: bool, locks: &[Vec<(usize, Ns)>]) -> Case {
        let tasks = &self.facts.tasks;
        let facts = locks
            .iter()
            .filter_map(|takers| {
                Some(LockFacts {
                    protocol: if plain {
                        LockProtocol::Plain
                    } else {
                        LockProtocol::Ceiling
                    },
                    ceiling: takers.iter().map(|&(t, _)| tasks[t].level).min()?,
                    takers: takers
                        .iter()
                        .map(|&(task, section)| Taker {
                            task: at(task),
                            section: Some(section),
                        })
                        .collect(),
                })
            })
            .collect();
        self.facts.locks = Some(true);
        self.facts.nested = Some(nested);
        self.facts.lock_facts = Some(facts);
        self.into_format_5()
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

pub(crate) fn demand(t: &Task, window: Ns) -> Ns {
    eta(t, window).saturating_mul(t.cost)
}

/// The busy period of length `length` (the engine's window) and the least
/// start and end of each of its jobs that meet `Rta.Solves`, or with a tail
/// `SolvesUpTo`. `section` is what the core states as blocking. `tasks` are
/// charged their tails ([`charged`]); `own` is task `i`'s callback
/// cost, all its job's finish asks for.
pub(crate) fn found(tasks: &[Task], i: usize, section: Ns, length: Ns, own: Ns) -> Found {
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
pub(crate) fn busy(tasks: &[Task], i: usize, section: Ns) -> Option<Ns> {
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
pub(crate) fn solves_up_to(tasks: &[Task], i: usize, w: &Found, r: Ns, own: Ns) -> bool {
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

    /// Two cores, one thread each: `p` the producer, `c` a callback whose
    /// releases are its own (an arrival curve), joined by curve stream 0.
    fn curve_system(dmax: Ns) -> SystemCase {
        let one = |name: &str, period: Ns| {
            let core = Core {
                threads: vec![thread(name, 20, 2, period, 0)],
                loads: Vec::new(),
                blocking: Vec::new(),
            };
            let v = analyse(std::slice::from_ref(&core)).verdicts.remove(0);
            case(&core, &v, name, producer(), NONE).expect("fits")
        };
        let mut s = system_case(
            "curve",
            producer(),
            vec![one("p", 10), one("c", 7)],
            Vec::new(),
        );
        let k = s.push_curve(CurveStream {
            producer: End { case: 0, task: 0 },
            consumer: End { case: 1, task: 0 },
            dmax,
        });
        assert_eq!(k, 0);
        s
    }

    #[test]
    fn a_curve_hop_is_charged_its_delivery_then_the_consumers_response() {
        let s = curve_system(3);
        let p = End { case: 0, task: 0 };
        let r = |e: End| s.claimed(e).expect("claimed");
        let total = hops_total(&s, p, &[Hop::Curve(0)]).expect("a stated consumer");
        assert_eq!(total, r(p) + 3 + r(End { case: 1, task: 0 }));
        // The same stream, once.
        let mut again = s.clone();
        assert_eq!(
            again.push_curve(s.curve_streams.as_ref().unwrap()[0].clone()),
            0
        );
        // A route with a curve hop is written as format 22.
        let mut w = s.clone();
        w.push_route(Route {
            start: p,
            streams: Vec::new(),
            bound: total,
            entry: None,
            hops: Some(vec![Hop::Curve(0)]),
            silence: None,
        });
        assert_eq!(w.routes_copy().unwrap().format, FORMAT_CURVE);
    }

    #[test]
    fn a_curve_hop_the_checker_refuses_is_refused_by_name() {
        let s = curve_system(3);
        let p = End { case: 0, task: 0 };
        let c = End { case: 1, task: 0 };
        let err = |s: &SystemCase, from: End, hops: &[Hop]| {
            hops_total(s, from, hops).expect_err("refused")
        };
        assert!(err(&s, p, &[Hop::Curve(1)]).contains("no curve stream 1"));
        assert!(err(&s, c, &[Hop::Curve(0)]).contains("not from the task before it"));
        // A consumer a stream releases states no releases of its own.
        let mut stream_released = s.clone();
        stream_released.cases[1].facts.tasks[0].releases = Some(Releases::Stream);
        assert!(err(&stream_released, p, &[Hop::Curve(0)]).contains("states no releases"));
        // After a curve hop, no cache hop.
        let e = err(&s, p, &[Hop::Curve(0), Hop::Cache(0)]);
        assert!(e.contains("cache hop after curve stream 0"), "{e}");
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
            assert!(
                solves(&case.facts.tasks, ix(c.task), &c.found, c.r),
                "{c:?}"
            );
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
            budgeted: Some(false),
            suspends: Some(false),
            waits: Some(false),
            bursts: Some(false),
            set_late: None,
            releases: None,
            timer: None,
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
                            solves(&case.facts.tasks, ix(c.task), &c.found, c.r),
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
    fn a_system_states_its_cases_into_format_5_and_marks_each_consumer() {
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
        let system = system_case(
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
        let charged = charged(&c.facts);
        for claim in &c.claims {
            let own = c.facts.tasks[ix(claim.task)].cost;
            assert!(solves_up_to(
                &charged,
                ix(claim.task),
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

    /// rclcpp's executor serves a snapshot of what was ready, so a thread of
    /// several callbacks run by it is stated at one rank with `waits: true`
    /// on each of its callbacks: their runs may wait a pass, and ros-contract
    /// answers such a level by passes (#232). It used to be refused.
    #[test]
    fn an_rclcpp_thread_of_several_callbacks_waits_a_pass() {
        let mut two = thread("t", 5, 1, 4, 0);
        let mut second = two.callbacks[0].clone();
        second.name = "t/2".into();
        second.rank = 3;
        two.callbacks.push(second);
        let core = Core {
            threads: vec![two, thread("u", 4, 1, 10, 0)],
            ..Default::default()
        };
        let case = case(&core, &[], "x", producer(), NONE).unwrap();
        let t: Vec<(u64, Option<bool>)> =
            case.facts.tasks.iter().map(|t| (t.rank, t.waits)).collect();
        assert_eq!(t, [(0, Some(true)), (0, Some(true)), (0, Some(false))]);
        crate::cert_line::round_trip(&case).unwrap();
    }

    /// #35: a thread of several workers is standard analysis, not proved, so
    /// no certificate states it. One callback on one thread is what a
    /// certificate states best, so it is refused even then. (The resolver
    /// leaves a pool below every other task out of its CPU's core before it
    /// asks for a case, `sched_rta::beside_pool`; this refusal is the engine's
    /// guard that a pool never reaches a case.)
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
        let place: Vec<(u64, u64)> = case.facts.tasks.iter().map(|t| (t.level, t.rank)).collect();
        assert_eq!(place, [(1, 0), (1, 1), (1, 1), (1, 2), (0, 0)]);
        assert_eq!(case.facts.slot.as_deref().unwrap(), [0, 1, 2, 3, 4]);
        let blocking: Vec<Ns> = case.claims.iter().map(|c| c.found.blocking).collect();
        assert_eq!(blocking, [7, 6, 6, 1, 1]);
        for c in &case.claims {
            assert!(
                solves(&case.facts.tasks, ix(c.task), &c.found, c.r),
                "{c:?}"
            );
            assert!(!solves(
                &case.facts.tasks,
                ix(c.task),
                &c.found,
                c.found.ends[0] - 1
            ));
        }
    }

    /// #234: beside a thread of one callback at its priority, a thread that
    /// runs by rank is stated with that callback at rank 0, ahead of its
    /// own, since its executor yields to it before each look. Beside one of
    /// several callbacks the two take turns, which no rank order states: every
    /// callback of the level is stated at one rank, in any order (#232), and
    /// an rclcpp thread's callbacks wait a pass.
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
        let ranks: Vec<u64> = ok.facts.tasks.iter().map(|t| t.rank).collect();
        assert_eq!(ranks, [1, 2, 0], "box's after equal's");
        // #31: a ranked tie, as ros-contract's certificate crate writes it.
        crate::cert_line::round_trip(&ok).unwrap();
        assert!(
            ok.facts
                .tasks
                .iter()
                .all(|t| t.level == ok.facts.tasks[0].level)
        );
        let several = ranked("equal", 5, &[(1, 1, 10), (0, 1, 20)]);
        let turns = case(&two([1, 0], several.clone()), &[], "x", producer(), NONE).unwrap();
        let t: Vec<(u64, Option<bool>)> = turns
            .facts
            .tasks
            .iter()
            .map(|t| (t.rank, t.waits))
            .collect();
        assert_eq!(
            t,
            [(0, Some(false)); 4],
            "two ranked executors: one rank, in order"
        );
        let mut rclcpp = several;
        rclcpp.dispatch = Dispatch::AnyOrder;
        let mixed = case(&two([1, 0], rclcpp), &[], "x", producer(), NONE).unwrap();
        let t: Vec<(u64, Option<bool>)> = mixed
            .facts
            .tasks
            .iter()
            .map(|t| (t.rank, t.waits))
            .collect();
        assert_eq!(
            t,
            [
                (0, Some(false)),
                (0, Some(false)),
                (0, Some(true)),
                (0, Some(true))
            ],
            "the rclcpp thread's callbacks wait a pass, the ranked one's do not"
        );
        crate::cert_line::round_trip(&mixed).unwrap();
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
        crate::cert_line::round_trip(&flat).unwrap();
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
        crate::cert_line::round_trip(&case).unwrap();
        let levels: Vec<u64> = case.facts.tasks.iter().map(|t| t.level).collect();
        assert_eq!(levels, [1, 1, 0]);
        assert_eq!(case.facts.slot.as_deref().unwrap(), [0, 1, 2]);
        assert_eq!(case.claims.len(), 3);
        for c in &case.claims {
            assert!(
                solves(&case.facts.tasks, ix(c.task), &c.found, c.r),
                "{c:?}"
            );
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
        assert!(
            case.facts
                .tasks
                .iter()
                .all(|t| t.budgeted == Some(true) && t.suspends == Some(false))
        );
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
            assert!(solves(
                &c.facts.tasks,
                ix(claim.task),
                &claim.found,
                claim.r
            ));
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
            budgeted: Some(false),
            suspends: Some(false),
            waits: Some(false),
            bursts: Some(false),
            set_late: None,
            releases: None,
            timer: None,
        };
        let case = |id: &str, claims: Vec<(usize, Ns)>| Case {
            format: FORMAT_RELEASES,
            id: id.into(),
            producer: Some(Producer {
                name: "t".into(),
                version: "0".into(),
            }),
            facts: Facts {
                tasks: vec![task(1), task(2)],
                locks: Some(false),
                tail: Some(false),
                slot: Some(vec![0, 1]),
                tail_cost: None,
                lock_facts: None,
                nested: None,
                tail_lock: None,
                budget_enforced: None,
            },
            origin: Origin::Actual,
            check: Check::Answer,
            r_ends: Some(REnds::Callback),
            claims: claims
                .into_iter()
                .map(|(task, r)| Claim {
                    task: at(task),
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
        let mut sys = system_case(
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
            entry: None,
            hops: None,
            silence: None,
        };
        // 3 + 11 + 7.
        assert_eq!(sys.route_total(end(0, 0), &[1]), Some(21));
        assert_eq!(sys.route_total(end(0, 0), &[]), Some(3));
        assert_eq!(sys.route_total(end(0, 1), &[0]), None, "consumer unclaimed");
        assert_eq!(sys.route_total(end(0, 0), &[9]), None, "no such stream");
        assert_eq!(sys.push_route(route(end(0, 0), vec![1])), 0);
        assert_eq!(sys.push_route(route(end(0, 1), vec![])), 1);
        assert_eq!(sys.format, FORMAT_ROUTES);
        assert_eq!(sys.route_list().len(), 2);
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
        sys.routes = None;
        assert!(sys.routes_copy().is_none(), "no routes, no copy");
    }
}
