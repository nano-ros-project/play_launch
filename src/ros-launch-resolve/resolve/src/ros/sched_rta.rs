//! Response times of the plan's real-time callbacks on Linux (issue #0130):
//! the threads and loads of each CPU, from the contract, the plan and the host,
//! analysed by `ros-launch-rt-engine`.
//!
//! **One thread per executor.** A node is a process with one executor thread;
//! composables share their container's unless each has a process of its own.
//! The node's other threads belong to the middleware and are a host term.
//!
//! **One callback per timer path and per subscription** a path is triggered by:
//! two paths triggered by one subscription are the same rclcpp callback. Its
//! cost is the node's `budget`, the CPU time none of the node's callbacks may
//! pass, which a run compares with each one (`rt_budget_exceeded`).
//!
//! **Composables run by rank** in play_launch's own container
//! (`callback_ranks`), so each of their callbacks has a response time of its
//! own. A node with its own `main()` has rclcpp's executor, and one for all.
//!
//! **A message arrives when its publisher ran**: the engine follows it back to
//! what released the publisher.

mod silence;

pub use silence::{SilenceRoute, SilenceStart};

use super::{
    callback_ranks::{self, CallbackRanks, UNRANKED},
    host_clock::HostClock,
    host_terms::{FAIR_SERVER_NAME, Host, MIDDLEWARE_NAME, OnCpu, StatedLocks, ThreadRow},
    manifest_graph::{
        GlobalDataflowGraph, build_global_graph, route_graph, subgraph_for_scope_path,
        subtree_scope_ids,
    },
    manifest_loader::{LevelBudget, LevelRole, ManifestIndex, ResolvedHazard},
    sched_loader::{Containers, Costs, DerivedSchedPlan},
};
use ros_launch_manifest_check::{Diagnostic, Severity};
use ros_launch_manifest_sched::{ResolvedTask, ResolvedTaskTable, posix::PosixAffinity};
use ros_launch_manifest_types::{CallMode, EffectiveTrigger};
use ros_launch_rt_engine::{
    Arrival, Callback, Core, Dispatch, Fact, Load, Ns, Outcome, Release, Share, Thread, Verdict,
    analyse_timers, cert_line,
    certificate::{
        self, BelowCase, Case, CaseExt, ClusterCase, PinnedBy, PoolAbove, PoolCase, PoolClaim,
        PoolFacts, PoolHead, PoolJob, Premises, Producer, Stream, SystemCase, SystemCaseExt, at,
        ix,
    },
    chains, cluster, joint, pool, route, search,
};
use std::{
    collections::{BTreeMap, BTreeSet},
    path::{Path, PathBuf},
};

const MS: f64 = 1e6;

/// A cluster's format 12 case with the thread of each task, or why none is
/// written.
/// The last part is what the case assumes, in words for `--explain`.
type ClusterResult = Result<(ClusterCase, Vec<String>, String), String>;

/// Each callback a cluster bounds: its cluster's CPUs, whether a message
/// releases it, and its task's index in the cluster's case (#648).
pub type ClusterCallbacks = BTreeMap<String, (Vec<u32>, bool, usize)>;

/// A cluster's CPUs and its [`ClusterResult`].
type ClusterEntry = (Vec<u32>, ClusterResult);

#[cfg(test)]
thread_local! {
    /// A dispatch lag for the tests, until the platform file states one.
    static DISPATCH_LAG: std::cell::Cell<Option<Ns>> = const { std::cell::Cell::new(None) };
}

/// What "proved" rests on beyond the plan, at the end of the table.
const PROVED_NOTE: &str = "  Proved: the row names ros-contract's theorem answer_sound (and \
    system_sound or joint_sound_rules where a message's releases are proved by a stream), and the plan meets its \
    premises. The premises of a run (no callback suspends or yields partway through, \
    priorities as planned, no throttling engaged, at most one message on a topic in a run) are checked while it runs (Health). That the \
    stated costs include the executor's own work, and that it wakes up only for a callback, is \
    not checked.\n";

/// What every bound assumes: an executor, rclcpp's or
/// play_launch's, works between two callbacks: it rebuilds its wait set, waits
/// and picks the next. A budget from `measure` holds this for the container it
/// was measured in; nothing checks a budget written by hand.
/// Nor does a cost hold a wake-up that runs no callback (#280).
const GIVEN: &str = "given that the stated costs include the executor's work between callbacks and \
                     that it wakes up only for a callback";

/// What a response time lacks that others keep raising ([`Outcome::Unsettled`]).
const UNSETTLED: &str = "a response time that settles";

/// How long ros-contract's checker may take on one certificate unless
/// `check --lean-timeout` says otherwise (#612): it answers in well under a
/// second, but its time can grow without practical end on a system it does
/// not accept.
pub const LEAN_TIMEOUT: std::time::Duration = std::time::Duration::from_secs(30);

/// Where `check` finds ros-contract's Lean checker, `rta-check`, or why it did not.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Checker {
    Found(PathBuf),
    Absent(String),
}

/// The checker inside an rlm `proofs/` directory, once `lake build rta-check`
/// has run there.
fn in_proofs(dir: &Path) -> PathBuf {
    dir.join(".lake/build/bin/rta-check")
}

/// ros-contract's checker: `explicit` (`--lean`: the `proofs/` directory or the
/// executable) when given, which must exist; else `$RTA_CHECK`, `$RLM_PROOFS`,
/// or the `proofs/` of the ros-contract checkout this checker was built from.
pub fn find_checker(explicit: Option<&Path>) -> eyre::Result<Checker> {
    if let Some(p) = explicit {
        let exe = if p.is_dir() {
            in_proofs(p)
        } else {
            p.to_path_buf()
        };
        if !exe.is_file() {
            eyre::bail!(
                "--lean {}: no rta-check executable at {} (run `lake build rta-check` in ros-contract's \
                 proofs/ directory)",
                p.display(),
                exe.display()
            );
        }
        return Ok(Checker::Found(exe));
    }
    let pinned = pinned_proofs();
    Ok(find_checker_in(
        std::env::var_os("RTA_CHECK").map(PathBuf::from),
        std::env::var_os("RLM_PROOFS").map(PathBuf::from),
        pinned,
    ))
}

/// [`find_checker`] without `--lean`, from what the environment gives.
fn find_checker_in(
    rta_check: Option<PathBuf>,
    rlm_proofs: Option<PathBuf>,
    pinned: Option<PathBuf>,
) -> Checker {
    let candidates = rta_check
        .into_iter()
        .chain(rlm_proofs.as_deref().map(in_proofs))
        .chain(pinned.as_deref().map(in_proofs));
    for exe in candidates {
        if exe.is_file() {
            return Checker::Found(exe);
        }
    }
    Checker::Absent(
        "no rta-check executable was found: pass --lean <ros-contract's proofs/ directory>, after \
         `lake build rta-check` there"
            .into(),
    )
}

/// The `proofs/` of the ros-contract checkout cargo keeps for the pinned
/// revision, when there is one.
fn pinned_proofs() -> Option<PathBuf> {
    let rev = crate::producer::RLM_REV;
    let short = rev.get(..7)?;
    let home = std::env::var_os("CARGO_HOME")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".cargo")))?;
    let checkouts = std::fs::read_dir(home.join("git/checkouts")).ok()?;
    checkouts
        .flatten()
        .filter(|e| e.file_name().to_string_lossy().starts_with("ros-contract-"))
        .map(|e| e.path().join(short).join("proofs"))
        .find(|p| p.is_dir())
}

/// Why a client's bound can look loose (GitHub #35).
pub const CLIENT_RESPONSE_PREMISE: &str = "a client's response callback is released once for \
    every run of each server of its service, though a server answers one client per run, so \
    with several clients of one server its bound counts responses meant for the others";

/// The premise of a bound whose release rests on a subscriber's
/// `arrival_curve` where the target states a `discovery.allowance`
/// (ros-contract v0.3.78, register K58, #168): the curve is judged from
/// creation + the allowance, provided the startup backlog has drained by
/// then, so the bound is a steady-state one.
pub fn arrival_allowance_premise(allowance_ms: f64) -> String {
    format!(
        "a release on a subscriber's arrival_curve is bounded for releases at or after creation \
         + the target's discovery.allowance ({allowance_ms:.0} ms), once the startup backlog \
         queued during discovery has been taken by then (ros-contract K58): these are \
         steady-state bounds, and a release in the startup window is not bounded by them"
    )
}

fn up(ms: f64) -> Ns {
    (ms * MS).ceil() as Ns
}

/// For a lower bound: rounded down.
fn down(ms: f64) -> Ns {
    (ms * MS).floor().max(0.0) as Ns
}

/// play_launch's own monitor thread runs above the nodes when they leave it no
/// CPU: 2 ms of CPU time each 10 ms, and what one batch and the check for
/// silence can add.
const MONITOR: (Ns, Ns) = (2_500_000, 10_000_000);

/// What backs a response time: the realization map's section 2
/// (`docs/design/linux-realization-map.md`). A row of its section 4 names the
/// configuration.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Kind {
    /// The configuration's row names a theorem, ros-contract's `answer_sound`, and the
    /// plan meets every premise it can show. Proved once Lean accepts the
    /// certificate and the run keeps the premises the plan cannot show: no
    /// callback suspends, priorities as planned, no throttling engaged.
    Proved { row: &'static str },
    /// Sound by standard response-time analysis, not proved, and why.
    Bounded { row: &'static str, why: String },
    /// No response time: a fact is missing, or the CPU is full.
    NotBounded,
}

impl Kind {
    /// How `check --explain` names it.
    pub fn describe(&self) -> String {
        match self {
            // Never the bare word: until Lean accepts the certificate
            // (`PathResponse::describe`) it is not yet a proof.
            Kind::Proved { row } => format!(
                "not yet proved ({row}): proved, {GIVEN}, once ros-contract's Lean checker accepts its \
                 certificate and the run keeps the premises"
            ),
            Kind::Bounded { row, why } => format!("bounded, not proved ({row}): {why}"),
            Kind::NotBounded => "NOT BOUNDED".into(),
        }
    }
}

/// Whether ros-contract's checker judged a plan's certificates.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CheckerRun {
    /// This executable answered.
    Ran(PathBuf),
    /// None ran, and why: not found, could not be run, or a certificate
    /// could not be written.
    NotRun(String),
    /// No bound of the plan has a certificate to check.
    NothingToCheck,
}

impl CheckerRun {
    /// The line `check` prints for it, `--explain` or not.
    pub fn line(&self) -> String {
        match self {
            CheckerRun::Ran(exe) => format!(
                "Checker: ros-contract's rta-check ({}, cases for ros-contract {}) judged the \
                 certificates",
                exe.display(),
                crate::producer::RLM_TAG
            ),
            CheckerRun::NotRun(why) => {
                format!("Checker: none ran ({why}), so no bound is Certified")
            }
            CheckerRun::NothingToCheck => {
                "Checker: no bound of this plan has a certificate to check, so none is Certified"
                    .into()
            }
        }
    }
}

/// The word a reported bound reads (nano-ros RFC-0154 D8a): one of three,
/// whatever backs it, and never a number of its own.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Word {
    /// ros-contract's checker accepted the bound's certificate, and every
    /// premise is stated or proved. `assuming` names each figure it rests on
    /// that a run measured or a person declared; empty only where none, and
    /// then it is guaranteed.
    Certified { assuming: Vec<String> },
    /// Computed, not certified, and why. A refusal reads `REFUSED: ...`.
    Analysed(String),
    /// No bound.
    Unbounded,
}

impl Word {
    /// The word and its qualifier, as a report leads with it.
    pub fn headline(&self) -> String {
        match self {
            Word::Certified { assuming } if assuming.is_empty() => "Certified, guaranteed".into(),
            Word::Certified { assuming } => format!("Certified, assuming {}", assuming.join("; ")),
            Word::Analysed(_) => "Analysed".into(),
            Word::Unbounded => "Unbounded".into(),
        }
    }

    pub fn is_certified(&self) -> bool {
        matches!(self, Word::Certified { .. })
    }
}

/// What every bound's costs are: a declared high-percentile observed cost,
/// never a proven worst case (`overrides.<node>.budget`, ros-contract's
/// platform file). A bound on them is certified assuming them.
pub(crate) const STATED_COSTS: &str = "the stated costs of its callbacks (`budget`, `budgets`: \
     declared observed costs, not a proven worst case)";

/// One path of a real-time node.
#[derive(Debug, Clone)]
pub struct PathResponse {
    pub node: String,
    pub path: String,
    pub cpu: Option<u32>,
    pub priority: i64,
    pub max_latency_ms: Option<f64>,
    /// The clock `outcome` is in, which its limits are converted to (#680).
    pub clock: HostClock,
    pub outcome: Outcome,
    pub shares: Vec<Share>,
    /// No run ends sooner than this after its release (#0128); 0 unless
    /// every callback that runs it has a stated best case.
    pub best: Ns,
    /// The path's `max_jitter`, if it states one.
    pub max_jitter_ms: Option<f64>,
    /// What backs `outcome`.
    pub kind: Kind,
    /// The engine's callbacks that make the path.
    pub callbacks: Vec<String>,
    /// ros-contract's Lean checker accepted every claim of this path's certificate.
    pub lean: bool,
    /// The one thing between a bounded path and a proof is a callback on its
    /// CPU that a message releases (#234).
    pub message: Option<Message>,
    /// The bound ros-contract's checker certified for this path in its
    /// system restated from its own claims ([`Responses::restated`], #206),
    /// its wake-up included. The path is proved by it where it is no more
    /// than `outcome`.
    pub restated: Option<Ns>,
    /// Proved through its system's stream trees (format 21, #663), not its
    /// own case: the id of the one format 21 line, as written to the
    /// certificates and checked, whose answers prove it, so the proof is
    /// reproduced from that line alone. Its bound rests on one message per
    /// parent job.
    pub by_tree: Option<String>,
    /// The clients, as `<node>/cli.<endpoint>`, that the bound takes not to
    /// wait for their answer, though no contract says so (#265).
    pub assumes: Vec<String>,
    /// The real-time nodes whose stated execution times the bound rests on
    /// (#437, `Builder::depends_on`): those that can run on its CPUs and,
    /// transitively, the producers whose responses are release jitters there.
    pub depends_on: BTreeSet<String>,
    /// The host's terms the bound rests on, each with the source its file
    /// states ([`Host::stated_terms`]): what it is Certified assuming (#372).
    pub terms: Vec<String>,
    /// Where a cluster's analysis bounds it (format 12): the cluster's CPUs,
    /// and what backs the bound there (#648).
    pub cluster: Vec<ClusterBacking>,
    /// Whether the bound rests on [`RANKED_TIE_PREMISE`] (#661): a node it
    /// depends on runs on a CPU where callbacks run by rank beside a thread
    /// of their priority. `check --against` lowers it, and only it, where the
    /// run did not show the premise.
    pub rests_on_ties: bool,
}

/// One callback of a path that a cluster's analysis bounds (#648): the
/// callback, its cluster's CPUs, its task's index in the cluster's case, and
/// what backs it there.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ClusterBacking {
    pub callback: String,
    pub set: Vec<u32>,
    pub task: usize,
    pub state: ClusterState,
    /// Why a run given to `check --against` refutes its cluster's stated
    /// dispatch lag or interrupt sources, or leaves them unknown (#653).
    pub refuted: Option<String>,
}

/// What backs a bound from a cluster's analysis (format 12, #648).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ClusterState {
    /// No case was written for the cluster, for this reason.
    Unwritten(String),
    /// A message releases it, whose jitter a case would state, not prove.
    ByMessage,
    /// Written, and not answered, for this reason.
    Unchecked(String),
    /// The checker's answers: the claims answered `bounded`, those claimed,
    /// the bound its task's claim states, and what the case assumes (its
    /// dispatch lag and interrupt sources).
    Answered {
        bounded: usize,
        claims: usize,
        claim: Ns,
        assumed: String,
    },
}

/// What the certificate says of a bound on a CPU where a message releases a
/// callback.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Message {
    /// It claims the bound, from a period and a jitter for that callback.
    Claimed,
    /// It cannot claim it: the analysis counts the message with what sends it,
    /// which a period and a jitter do not say.
    Unstated,
}

impl ClusterBacking {
    /// The premise of a certified cluster bound, or why this callback's
    /// cluster does not back `outcome`.
    fn word(&self, outcome: &Outcome) -> Result<String, String> {
        let set = &self.set;
        if let Some(why) = &self.refuted {
            return Err(format!("its cluster on CPUs {set:?} {why}"));
        }
        match &self.state {
            ClusterState::Answered {
                bounded,
                claims,
                claim,
                assumed,
            } if bounded == claims && *claims > 0 => match outcome {
                // The reported bound is no less than what was certified.
                Outcome::Bounded(x) if x >= claim => {
                    Ok(format!("its cluster's premises: {assumed}"))
                }
                _ => Err(format!(
                    "its cluster on CPUs {set:?} is certified, but the path's reported bound is \
                     under its claim of {:.3} ms",
                    *claim as f64 / MS
                )),
            },
            ClusterState::Answered {
                bounded, claims, ..
            } => Err(format!(
                "its cluster on CPUs {set:?} is not certified: ros-contract's checker bounded \
                 {bounded} of its {claims} claims"
            )),
            ClusterState::Unchecked(why) => Err(format!("its cluster on CPUs {set:?} was {why}")),
            ClusterState::Unwritten(why) => Err(format!(
                "its cluster on CPUs {set:?} is not written as ros-contract format 12: {why}"
            )),
            ClusterState::ByMessage => Err(format!(
                "a message releases it on the cluster on CPUs {set:?}, and its jitter would be \
                 stated, not proved"
            )),
        }
    }
}

impl PathResponse {
    /// `max_latency` on the clock the response is in.
    pub fn limit_ms(&self) -> Option<f64> {
        self.max_latency_ms.map(|ms| self.clock.limit_ms(ms))
    }

    /// The word this bound reads (RFC-0154 D8a). Certified only where the
    /// checker accepted its certificate as a proof; the arithmetic of a claim
    /// beside a message is not one.
    pub fn word(&self) -> Word {
        if !matches!(self.outcome, Outcome::Bounded(_)) {
            return Word::Unbounded;
        }
        // A bound from a cluster is backed by the cluster's case, all its
        // claims together (#648); every callback of the path must be backed,
        // each by its own cluster or by the path's own certificate.
        if !self.cluster.is_empty() {
            let mut assuming = self.assuming();
            for b in &self.cluster {
                match b.word(&self.outcome) {
                    Ok(premise) => {
                        if !assuming.contains(&premise) {
                            assuming.push(premise);
                        }
                    }
                    Err(why) => return Word::Analysed(format!("{}: {why}", b.callback)),
                }
            }
            if let Some(other) = self
                .callbacks
                .iter()
                .find(|c| !self.cluster.iter().any(|b| &b.callback == *c))
                && !(matches!(self.kind, Kind::Proved { .. }) && self.lean)
            {
                return Word::Analysed(format!(
                    "{other} is not bounded through a cluster, and the path's own certificate \
                     was not accepted"
                ));
            }
            return Word::Certified { assuming };
        }
        match (&self.kind, &self.outcome) {
            (Kind::NotBounded, _) => Word::Unbounded,
            (Kind::Proved { .. }, _) if self.lean => Word::Certified {
                assuming: self.assuming(),
            },
            (Kind::Proved { .. }, _) => {
                Word::Analysed("its certificate was not accepted by a checker".into())
            }
            (Kind::Bounded { why, .. }, _) => Word::Analysed(why.clone()),
        }
    }

    /// The measured or declared figures the bound rests on: the stated costs,
    /// and each charged term whose source is a run's measure.
    fn assuming(&self) -> Vec<String> {
        let mut out = vec![STATED_COSTS.to_string()];
        for t in &self.terms {
            if !out.contains(t) {
                out.push(t.clone());
            }
        }
        out
    }

    /// How `check --explain` names what backs it, led by its [`Word`].
    pub fn describe(&self) -> String {
        format!("{}: {}", self.word().headline(), self.backing())
    }

    /// What backs it, in the words `check --explain` used before the
    /// [`Word`]s.
    fn backing(&self) -> String {
        match &self.kind {
            Kind::Proved { row } if self.lean => format!(
                "proved ({row}), {GIVEN}: ros-contract's Lean checker accepted its certificate{}; \
                 the run must keep the premises",
                if self.restated.is_some() {
                    ", in its system restated from its own claims (format 13)"
                } else {
                    ""
                }
            ),
            k => {
                let mut said = match self.message {
                    Some(Message::Claimed) if self.lean => format!(
                        "{}. ros-contract's Lean checker accepted the arithmetic",
                        k.describe()
                    ),
                    Some(Message::Unstated) => format!(
                        "{}. The certificate leaves this bound out: it counts messages with \
                         what sends them",
                        k.describe()
                    ),
                    _ => k.describe(),
                };
                if let Some(at) = self.restated {
                    said.push_str(&format!(
                        ". ros-contract's Lean checker certified {:.3} ms for it, in its system \
                         restated from its own claims (format 13), which is more than this bound",
                        at as f64 / MS
                    ));
                }
                said
            }
        }
    }
}

/// One event chain, with each hop charged its response time.
#[derive(Debug, Clone)]
pub struct ChainResponse {
    pub scope_id: usize,
    pub name: String,
    pub max_latency_ms: f64,
    /// As [`PathResponse::clock`], for `total_ms`.
    pub clock: HostClock,
    pub route: Vec<String>,
    /// The paths on the route that are charged: not the stimulus.
    pub hops: Vec<(String, String)>,
    /// The sum, over the hops that have a response time and the declared
    /// latency of the others.
    pub total_ms: f64,
    /// Empty when the total is a bound.
    pub missing: Vec<String>,
    /// The least time the chain takes on its route (#0128): each hop's best
    /// case, and nothing for transport or a wait for a clock. `None` on an
    /// earliest route, where another branch may deliver sooner, so the best
    /// case is 0 there.
    pub best_ms: Option<f64>,
    /// The chain's `max_jitter`, if it states one.
    pub max_jitter_ms: Option<f64>,
    /// As [`PathResponse::assumes`].
    pub assumes: Vec<String>,
    /// Whether ros-contract's format 7 can answer the route (#372): `Err`
    /// names what it does not carry.
    pub shape: Result<(), String>,
    /// The route's vertices in order, as format 10 needs them (#372).
    pub walk: Vec<Step>,
    /// Where the first charged hop reads the chain's input from a cache.
    pub cache_start: Option<CacheStart>,
    /// What ros-contract's checker said of the route, once asked.
    pub lean: Option<RouteVerdict>,
}

/// One vertex of a chain's route: what a format 10 leg through it states.
#[derive(Debug, Clone, PartialEq)]
pub struct Step {
    pub node: String,
    pub path: Option<String>,
    pub stimulus: bool,
    /// The path's declared `max_latency`, ms.
    pub declared_ms: Option<f64>,
    /// The link's `max_transport` from the vertex before, ms.
    pub transport_in_ms: Option<f64>,
    /// The cache the vertex reads the one before it through (a sampled hop,
    /// format 19, #616): the subscription whose cache it is.
    pub cache: Option<String>,
}

/// A chain whose first charged hop reads the chain's input from a cache
/// (#616): the route starts at the input's one writer, a task, and crosses
/// the cache as its first hop (format 19).
#[derive(Debug, Clone, PartialEq)]
pub struct CacheStart {
    /// The reader's cache: its subscription to the chain's input.
    pub endpoint: String,
    /// The writer's node and path.
    pub node: String,
    pub path: String,
    /// The link's `max_transport` into the cache, ms.
    pub transport_ms: Option<f64>,
}

/// What became of a chain's route on its way to ros-contract's checker
/// (format 7, #372).
#[derive(Debug, Clone, PartialEq)]
pub enum RouteVerdict {
    /// Not written, and why.
    NotWritten(String),
    /// Nothing is sent on the chain until its input falls silent, so it is
    /// judged from that silence, under the hazard named
    /// ([`silence::SilenceRoute`]).
    AtSilence(String),
    /// Certified at `total` ns. `lossless` names each stream the checker
    /// lists as assumed to lose no message (`assumed.lossless`), `legs` each
    /// external leg it took as stated (`assumed.legs`, format 10). The chain
    /// is proved where every hop's bound is proved too and it has no leg: a
    /// leg is stated, never checked. `entry` is the link the chain's input
    /// takes to its first task where the checker did not count it
    /// ([`RouteCase::entry`]), in words; `total` counts it either way.
    /// `clocks` names each cache's reader whose tick gap is its nominal
    /// period (format 19, #616): that its clock neither drifts against the
    /// reference nor is slewed by NTP is assumed, not measured (#583, #707). `curves` names each curve
    /// hop's producer and consumer (format 22, #679): that the consumer's
    /// stated releases count the producer's messages with every other
    /// publisher's, and that the producer's first job reading the change
    /// sends, are assumed. `queues` says of each subscription on the route
    /// whether its queue holds what can wait in it (#674).
    Certified {
        total: Ns,
        proved: bool,
        entry: Option<String>,
        lossless: Vec<String>,
        legs: Vec<String>,
        clocks: Vec<String>,
        curves: Vec<(String, String)>,
        queues: Vec<(String, QueueDepth)>,
    },
    /// The sum of the claimed bounds and stated deliveries is over the
    /// chain's bound.
    Exceeds { total: Ns },
    /// Not answered: the first fault the checker met, in words.
    Unknown(String),
}

impl ChainResponse {
    /// `max_latency` on the clock the total is in.
    pub fn limit_ms(&self) -> f64 {
        self.clock.limit_ms(self.max_latency_ms)
    }

    /// The word this chain reads (RFC-0154 D8a): certified only where the
    /// checker certified its route and every hop's bound is certified; then
    /// assuming what each hop assumes, what the route takes on trust, and
    /// each stated leg.
    pub fn word(&self, paths: &[PathResponse]) -> Word {
        if !self.missing.is_empty() {
            return Word::Unbounded;
        }
        match &self.lean {
            None => Word::Analysed("its route was not checked".into()),
            Some(RouteVerdict::Certified {
                lossless,
                legs,
                clocks,
                curves,
                ..
            }) => {
                let hops: Vec<&PathResponse> = self
                    .hops
                    .iter()
                    .filter_map(|(n, h)| paths.iter().find(|p| &p.node == n && &p.path == h))
                    .collect();
                // A hop with no path of its own has no word: never
                // Certified by its absence.
                if hops.len() != self.hops.len() || hops.is_empty() {
                    let lost: Vec<String> = self
                        .hops
                        .iter()
                        .filter(|(n, h)| !paths.iter().any(|p| &p.node == n && &p.path == h))
                        .map(|(n, h)| format!("{n}/{h}"))
                        .collect();
                    return Word::Analysed(format!(
                        "its route is certified, but no bound is reported for {}",
                        if lost.is_empty() {
                            "any hop".to_string()
                        } else {
                            lost.join(", ")
                        }
                    ));
                }
                let mut assuming = Vec::new();
                for p in &hops {
                    match p.word() {
                        Word::Certified { assuming: a } => {
                            for x in a {
                                if !assuming.contains(&x) {
                                    assuming.push(x);
                                }
                            }
                        }
                        _ => {
                            return Word::Analysed(format!(
                                "its route is certified, but the bound of {}/{} is not",
                                p.node, p.path
                            ));
                        }
                    }
                }
                assuming.push(if lossless.is_empty() {
                    "no message on it is lost".to_string()
                } else {
                    format!("no message on it is lost ({})", lossless.join(", "))
                });
                if !legs.is_empty() {
                    assuming.push(format!("each stated leg holds ({})", legs.join(", ")));
                }
                for c in clocks {
                    assuming.push(format!("{c}'s clock does not drift and is not slewed"));
                }
                assuming.extend(curve_assumptions(curves));
                Word::Certified { assuming }
            }
            Some(v) => Word::Analysed(route_words(v)),
        }
    }
}

/// Whether a subscription's queue holds every message that can wait in it
/// (#674). A message waits from its arrival until its own run takes it, at
/// most the callback's response bound and the wake-up before it. So those
/// that wait at an instant arrived in one window of that length, and the
/// arrivals the certificate states, counted at the queue, after the link,
/// bound how many that is. play_launch's arithmetic on the certificate's
/// facts: ros-contract's checker does not see a depth.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum QueueDepth {
    /// At most `most` messages wait, and the queue keeps `depth`.
    Holds { most: u64, depth: u32 },
    /// Up to `most` can wait, more than the `depth` it keeps.
    Short { most: u64, depth: u32 },
    /// Not shown, and why; `most` where the arrivals give it.
    Unknown { most: Option<u64>, why: String },
}

impl QueueDepth {
    fn of(most: Result<u64, String>, depth: Result<u32, String>) -> Self {
        match (most, depth) {
            (Ok(most), Ok(depth)) if most <= u64::from(depth) => Self::Holds { most, depth },
            (Ok(most), Ok(depth)) => Self::Short { most, depth },
            (Ok(most), Err(why)) => Self::Unknown {
                most: Some(most),
                why,
            },
            (Err(why), _) => Self::Unknown { most: None, why },
        }
    }

    /// As `check --explain` prints it, after the queue's name.
    fn words(&self) -> String {
        match self {
            Self::Holds { most, depth } => format!(
                "holds every message that can wait in it: at most {most} at once, and its \
                 depth is {depth}"
            ),
            Self::Short { most, depth } => format!(
                "NOT shown to hold them: up to {most} messages can wait in it at once, and its \
                 depth is {depth}"
            ),
            Self::Unknown { most, why } => format!(
                "NOT shown to hold them: {why}{}",
                most.map_or(String::new(), |m| format!(
                    " (a `keep_last` depth of {m} would hold them)"
                ))
            ),
        }
    }
}

/// The most messages that can wait at once in a queue fed by `releases`, each
/// its arrivals at the queue and the longest one of its messages waits.
/// `None` where there is no such number.
fn most_waiting(releases: &[(Arrival, Ns)]) -> Option<u64> {
    releases
        .iter()
        .try_fold(0u64, |n, (a, wait)| n.checked_add(a.eta(*wait)?))
}

/// How many messages a subscription of this QoS keeps, or why that is not
/// known. A depth stated with no `history` is `keep_last`'s, the only history
/// that has one.
fn kept(qos: &ros_launch_manifest_types::QosDecl) -> Result<u32, String> {
    match qos.history.as_deref() {
        None | Some("keep_last") => match qos.depth {
            Some(0) => Err("its depth is 0, which leaves it to the middleware".into()),
            Some(d) => Ok(d),
            None => Err("its contract states no depth (`qos: { depth }`)".into()),
        },
        Some("keep_all") => Err(
            "its history is `keep_all`, which only the middleware's resource limits bound".into(),
        ),
        Some("system_default") => {
            Err("its history is `system_default`, the middleware's and not the contract's".into())
        }
        Some(h) => Err(format!("its history is `{h}`, which has no value here")),
    }
}

/// A chain's route as written: its system, its index there, and the total
/// the checker is to find (the claimed `R`s and stated `dmax`es).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RouteCase {
    pub chain: usize,
    /// The hazard's level whose silence starts it, in
    /// [`Responses::silences`]: the verdict is that level's, not the chain's.
    pub silence: Option<usize>,
    pub system: usize,
    /// Its index among the system's routes, or its chains where `legs`.
    pub route: usize,
    /// Written as a format 10 chain, through external legs.
    pub legs: bool,
    pub total: Ns,
    /// The longest delivery of the chain's input to the route's first task,
    /// where the checker does not count it: a node of the scope publishes
    /// the input and no stream of the system carries it. A chain counts from
    /// that publication and a route from its first task's take, so the bound
    /// written is the chain's less this, and the total reported is `total`
    /// and this. None where a stream carries it (the route's own entry,
    /// format 18, which `total` counts), and where the input comes from
    /// outside the scope: the chain counts from the take there.
    pub entry: Option<Ns>,
}

/// A system on its way to the joint check with jitters that follow from its
/// own claims (#206).
#[derive(Debug, Clone)]
pub struct RestatedSystem {
    /// The id of the system it restates.
    pub of: String,
    /// The callback of each task of each case.
    pub names: Vec<Vec<String>>,
    /// Or why there is none.
    pub system: Result<joint::Restated, String>,
}

#[derive(Debug, Clone, Default)]
pub struct Responses {
    pub paths: Vec<PathResponse>,
    pub chains: Vec<ChainResponse>,
    /// The hazards' levels that a silence starts (format 20, #616).
    pub silences: Vec<SilenceRoute>,
    /// The levels a shed set is stated for (#715). Empty until ros-contract
    /// #262 gives the set a spelling: nothing is shed today, and no
    /// `modes.<m>.overrides` target reaches a response-time input (they set
    /// requirements), so a level's tasks and costs are the steady ones.
    pub shed_levels: BTreeSet<String>,
    /// What the bounds rest on besides the facts given, beyond what every
    /// one does (the closing note of `render`).
    pub premises: BTreeSet<String>,
    /// Where the cost of the parameter services was stated, if it was.
    pub parameter_services: Option<String>,
    /// The run whose premises back the proved bounds, and its window, from
    /// [`Self::against_run`].
    pub backed_by: Option<String>,
    /// Each CPU's certificate and the callback of each task.
    pub cases: Vec<(Case, Vec<String>)>,
    /// The CPUs whose callbacks messages release, as one system with its
    /// streams (ros-contract format 6, #234), with the callback of each task
    /// of each case. Where no message joins two CPUs, at most one system with
    /// no stream, for its routes alone (#681): its cases are `cases` again,
    /// written and answered there ([`Self::joined_by_streams`]).
    pub systems: Vec<(SystemCase, Vec<Vec<String>>)>,
    /// Each of `systems` with its streams restated from its own claims
    /// (#206, [`joint::restate`]).
    pub restated: Vec<RestatedSystem>,
    /// Each of `systems` with stream trees, as format 21 (#663,
    /// [`certificate::tree_system`]), with the callback of each task of each
    /// case: a tree member is proved where its claim is answered there.
    pub trees: Vec<(SystemCase, Vec<Vec<String>>)>,
    /// Each callback's bound on its CPU before its thread's wake-up, which no
    /// certificate states.
    pub before_wake: BTreeMap<String, Ns>,
    /// That wake-up, where the host states it.
    pub wake: Ns,
    /// How many messages each subscription's queue keeps, by its callback, or
    /// why that is not known (#674), and the contract key that states it: the
    /// subscription's own, or its topic's.
    pub queue_depths: BTreeMap<String, (Result<u32, String>, String)>,
    /// The chains' routes written into `systems` (format 7, #372).
    pub routes: Vec<RouteCase>,
    /// What each stream that holds takes on trust, as the checker names it.
    pub streams_assumed: Vec<String>,
    /// Each system's joint verdict (format 13, ros-contract #206): `holds`,
    /// or `not_shown`, where the system is answered as format 6.
    pub joint: Vec<(String, String)>,
    /// Each multi-threaded executor's serialised core as a case (#35,
    /// ros-contract #172), with the callback of each task. Its claims are the
    /// executor's callbacks whose bound the core gives; the checker judges
    /// their arithmetic only. The reduction to that core is proved for an
    /// executor that is work-conserving (`pool_serialised_sound`). That is
    /// pinned by a test for play_launch's pinned container and assumed of
    /// rclcpp's, and proved of neither, so each stays bounded.
    pub pool_twins: Vec<(Case, Vec<String>)>,
    /// Each cluster under global fixed priority (#407, ros-contract format 12):
    /// its CPUs, and its case with the thread of each task, or why none is
    /// written.
    pub clusters: Vec<ClusterEntry>,
    /// Each cluster's answers once checked, by its CPUs: the claims answered
    /// `bounded`, and those claimed.
    pub cluster_answers: BTreeMap<Vec<u32>, (usize, usize)>,
    /// The callbacks a cluster's analysis bounds (format 12), each with its
    /// cluster's CPUs, whether a message releases it, and its task's index in
    /// the cluster's case.
    pub cluster_callbacks: ClusterCallbacks,
    /// Of the claims of [`Self::pool_twins`]: accepted, and claimed.
    pub pool_arithmetic: (usize, usize),
    /// Each node that states `concurrency:` in a container that runs its
    /// composables on one thread, with the container (#601): analysed
    /// serialised, as it runs.
    pub loose_concurrency: BTreeSet<(String, String)>,
    /// Each pinned pool of play_launch_container's executor as a format 11
    /// case (#572, ros-contract #172), with the callback of each job.
    pub pool_cases: Vec<(PoolCase, Vec<String>)>,
    /// A pinned pool whose case is not written, with why.
    pub pool_unwritten: Vec<(String, String)>,
    /// What the checker said of each pool case, by its thread.
    pub pool_verdicts: Vec<(String, PoolVerdict)>,
    /// Where each pool case's `confined` came from, by its thread (#694):
    /// probed by a run given with `--against`, and what it read. Absent
    /// for a case written with no run, whose `true` is stated.
    pub pool_confined: BTreeMap<String, String>,
    /// Each core below a pool case's pool, on one CPU of its set, as a
    /// below-pool case (format 14), with the callback of each task.
    pub below_cases: Vec<(BelowCase, Vec<String>)>,
    /// A core below a pool whose case is not written, with why.
    pub below_unwritten: Vec<(String, String)>,
    /// Callbacks a below-pool case certified, with the bound it certified.
    pub below_certified: BTreeMap<String, Ns>,
    /// What [`Self::check_with_lean`] found, for the closing note.
    pub lean: Option<String>,
    /// Which checker judged the certificates, or why none did: a line
    /// `check` always prints, so that a plan nothing certified never looks
    /// like one that was. `None` until [`Self::check_with_lean`] runs.
    pub checker: Option<CheckerRun>,
    /// Claims ros-contract's checker did not accept, and checker failures: errors.
    pub lean_rejected: Vec<(String, String)>,
    /// What real-time work leaves of each CPU for best-effort work (P13).
    pub shares: Vec<CpuShare>,
    /// The stated longest hold of a middleware lock, ns, when the bounds
    /// rest on one (`terms.middleware_locks`): a run backs them only where
    /// its `middleware_locks` premise held, judged against this value.
    pub lock_longest: Option<Ns>,
    /// The clock every bound is in.
    pub clock: HostClock,
    /// A certificate states the middleware's locks under a priority ceiling,
    /// as the terms do: a run backs the bounds only where it recorded
    /// [`LOCK_PROTOCOL_PREMISE`].
    pub ceiling_lock: bool,
    /// A bound rests on the middleware's plain locks being taken on one level
    /// of one CPU, as the terms list them: [`SINGLE_LEVEL_PREMISE`].
    pub plain_lock: bool,
    /// Some figure counts a callback's runs one by one, so those that are not
    /// proved rest on [`RUN_ORDER`]: what is released by it is later or sooner.
    pub in_order: bool,
    /// What the `--host` terms state that a run's [`SINGLE_LEVEL_PREMISE`]
    /// records without judging (#628 P3).
    pub run_facts: super::host_terms::RunFacts,
}

/// What the real-time work of one CPU leaves of a period for best-effort
/// threads (#257, P13), against the host's limit on real-time work.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CpuShare {
    /// `None`: the threads confined to no CPU of their own, analysed as one.
    pub cpu: Option<u32>,
    pub verdict: ShareVerdict,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ShareVerdict {
    /// Real-time work can take a whole period, or more, and nothing in the
    /// kernel keeps any of it for best-effort threads.
    Starves { most: Option<Ns>, period: Ns },
    /// The kernel's limit stops real-time work at its share of a period, and
    /// the work here can reach it: a real-time node is cut short (P20).
    Throttled { runtime: Ns, period: Ns },
    /// Not bounded: these facts are missing.
    Unbounded { missing: Vec<String> },
    /// Not judged: the host's limit on real-time work was not read, so
    /// whether anything keeps a share for best-effort threads is unknown.
    Unread,
}

/// The premises only a run can show, by their names in `premises.json`.
const RUN_PREMISES: [&str; 4] = ["priorities", "throttling", "suspension", "single_publish"];
/// The run's reading of [`RANKED_TIE_PREMISE`] (play_launch #661): judged
/// for the bounds that rest on it ([`PathResponse::rests_on_ties`]) only.
const TIES_PREMISE: &str = "ranked_ties";
/// A dispatch-lag measurement run's readings (play_launch #653): the
/// longest dispatch lag of a thread on a cluster, and the clusters'
/// interrupt time. Recorded `not_judged`; they bear on cluster bounds only,
/// and are judged there ([`Responses::judge_clusters`]), not with the
/// premises every bound rests on.
const DISPATCH_LAG_PREMISE: &str = "dispatch_lag";
const CLUSTER_INTERRUPTS_PREMISE: &str = "cluster_interrupts";
/// One that no proof needs: the figures that count a callback's runs one by one,
/// in the order their messages were sent (`Analysis::shorter`, #359).
const RUN_ORDER: &str = "message_order";
/// A CPU set as the kernel writes one: `0-1,4`.
fn cpu_list(cpus: &BTreeSet<u32>) -> String {
    let c: Vec<u32> = cpus.iter().copied().collect();
    let mut out = Vec::new();
    let mut i = 0;
    while i < c.len() {
        let mut j = i;
        while j + 1 < c.len() && c[j + 1] == c[j] + 1 {
            j += 1;
        }
        out.push(if j == i {
            c[i].to_string()
        } else {
            format!("{}-{}", c[i], c[j])
        });
        i = j + 1;
    }
    out.join(",")
}

/// A pinned pool's format 11 `confined`, read at run time (#694).
const POOL_CONFINED_PREMISE: &str = "pool_confined";
/// A bound rests on it where the terms list the middleware's plain locks
/// (`Responses::plain_lock`); evidence only elsewhere (play_launch #124 B).
const SINGLE_LEVEL_PREMISE: &str = "single_level_locks";

/// `premises.json` of a run (play_launch's `health::premises`, format 1).
#[derive(Debug, serde::Deserialize)]
struct RunPremises {
    format: u32,
    run: RunWindow,
    premises: Vec<RunPremise>,
}

#[derive(Debug, serde::Deserialize)]
struct RunWindow {
    start_unix_ms: i64,
    end_unix_ms: i64,
}

#[derive(Debug, serde::Deserialize)]
struct RunPremise {
    premise: String,
    status: String,
    detail: String,
    /// `middleware_locks` only: the longest counted hold in a real-time
    /// process, ns, so a check stating another longest judges it again.
    #[serde(default)]
    largest_ns: Option<u64>,
    /// `callback_costs` only: each real-time node's own status.
    #[serde(default)]
    nodes: Option<BTreeMap<String, RunNode>>,
    /// `single_level_locks` only (#628 P3): each process's parts, the
    /// run's own, and when each graph change was seen.
    #[serde(default)]
    processes: Option<BTreeMap<String, Vec<RunPart>>>,
    #[serde(default)]
    run_parts: Option<Vec<RunPart>>,
    #[serde(default)]
    graph_changes_unix_ms: Option<Vec<i64>>,
    /// The longest time between the run's readings, ms: a change's time is
    /// its reading's.
    #[serde(default)]
    reading_interval_ms: Option<i64>,
    /// `dispatch_lag` and `cluster_interrupts` only (#653): whether every
    /// wait or interrupt was counted. Absent or `false` is incomplete.
    #[serde(default)]
    complete: Option<bool>,
    /// `dispatch_lag` only: each timed thread.
    #[serde(default)]
    threads: Option<Vec<RunLagThread>>,
    /// `cluster_interrupts` only.
    #[serde(default)]
    interrupts: Option<RunInterrupts>,
    /// `pool_confined` only (#694): each pinned pool's readings.
    #[serde(default)]
    pools: Option<Vec<RunPool>>,
}

/// One pinned pool's `pool_confined` readings (#694).
#[derive(Debug, serde::Deserialize)]
struct RunPool {
    cpus: Vec<u32>,
    #[serde(default)]
    readings: u64,
    /// Lines that could run on two or more CPUs of the set, each with them.
    #[serde(default)]
    spanning: Vec<(RunIrqLine, Vec<u32>)>,
    /// Lines whose allowed CPUs could not be read.
    #[serde(default)]
    unread: Vec<u32>,
}

#[derive(Debug, serde::Deserialize)]
struct RunIrqLine {
    irq: u32,
    name: String,
}

/// One thread a dispatch-lag measurement run timed (#653).
#[derive(Debug, serde::Deserialize)]
struct RunLagThread {
    cpus: Vec<u32>,
    longest_ns: u64,
    complete: bool,
}

/// What a dispatch-lag measurement run read of the clusters' interrupt
/// time (#653): each source, and each CPU's busiest two adjacent bins.
#[derive(Debug, serde::Deserialize)]
struct RunInterrupts {
    bin_ns: u64,
    sources: Vec<RunIrqSource>,
    cpus: Vec<RunIrqCpu>,
}

#[derive(Debug, serde::Deserialize)]
struct RunIrqSource {
    kind: String,
    #[serde(default)]
    number: Option<u32>,
    longest_ns: u64,
}

#[derive(Debug, serde::Deserialize)]
struct RunIrqCpu {
    cpu: u32,
    busiest_pair_ns: u64,
}

#[derive(Debug, serde::Deserialize)]
struct RunPart {
    part: String,
    status: String,
    #[serde(default)]
    count: Option<u64>,
}

#[cfg(test)]
mod single_level_tests {
    use super::*;

    fn premise(json: &str) -> RunPremise {
        serde_json::from_str(json).unwrap()
    }

    const RECORDED: &str = r#"{"premise":"single_level_locks","status":"not_judged",
        "detail":"d","processes":{"/lidar":[{"part":"nesting","status":"not_judged",
        "detail":"d","count":NESTED}]},
        "run_parts":[{"part":"participants","status":"not_judged","detail":"d","count":11},
        {"part":"graph_changes","status":"not_judged","detail":"d","count":2}],
        "graph_changes_unix_ms":[1000,TIME],"reading_interval_ms":5000}"#;

    /// #628 P3: what the run records without judging is judged here against
    /// the `--host` terms, and an unstated fact never passes.
    #[test]
    fn the_stated_parts_of_a_runs_single_level_premise_are_judged_against_the_terms() {
        let run = |nested: u64, second: i64| {
            premise(
                &RECORDED
                    .replace("NESTED", &nested.to_string())
                    .replace("TIME", &second.to_string()),
            )
        };
        let stated = super::super::host_terms::RunFacts {
            nested: Some(false),
            participants: Some(12),
            graph_changes: Some((1, 10_000_000_000)),
        };
        // Two graph changes 20 s apart, one allowed in any 10 s, read 5 s
        // apart: held.
        assert_eq!(judge_single_level(&run(0, 21_000), &stated), None);
        let why = |q: &RunPremise, s: &super::super::host_terms::RunFacts| {
            judge_single_level(q, s).unwrap_or_default()
        };
        // Two inside 10 s.
        let w = why(&run(0, 6_000), &stated);
        assert!(w.contains("2 graph changes read 5.0 s apart"), "{w}");
        // Read just over 10 s apart: their readings may hide that they were
        // closer, so it fails; one reading interval further, it holds.
        let w = why(&run(0, 11_001), &stated);
        assert!(w.contains("read 10.0 s apart"), "{w}");
        assert_eq!(judge_single_level(&run(0, 16_000), &stated), None);
        // No interval recorded: not held.
        let mut bare = run(0, 21_000);
        bare.reading_interval_ms = None;
        assert!(why(&bare, &stated).contains("no reading interval"));
        // Nested takes where `nested: false` is stated, or nothing is.
        let w = why(&run(3, 21_000), &stated);
        assert!(
            w.contains("3 middleware lock take(s) inside another"),
            "{w}"
        );
        let free = super::super::host_terms::RunFacts {
            nested: Some(true),
            ..stated
        };
        assert_eq!(judge_single_level(&run(3, 21_000), &free), None);
        // More participants than stated.
        let few = super::super::host_terms::RunFacts {
            participants: Some(10),
            ..stated
        };
        assert!(
            why(&run(0, 21_000), &few)
                .contains("11 participants in the domain, past the stated 10")
        );
        // Nothing stated: not held, naming each key.
        let w = why(&run(0, 21_000), &Default::default());
        assert!(w.contains("participants is not stated"), "{w}");
        assert!(w.contains("graph_changes is not stated"), "{w}");
        // A part the run judged and that failed is reported as the run did.
        let failed = premise(
            r#"{"premise":"single_level_locks","status":"failed","detail":"not held by /lidar"}"#,
        );
        assert!(why(&failed, &stated).contains("failed (not held by /lidar)"));
    }
}

/// A part of [`SINGLE_LEVEL_PREMISE`] the run recorded without judging.
const NOT_JUDGED: &str = "not_judged";

/// Judge the parts of a run's [`SINGLE_LEVEL_PREMISE`] that rest on stated
/// facts (#628 P3): `None` where they hold, else why not.
fn judge_single_level(q: &RunPremise, stated: &super::host_terms::RunFacts) -> Option<String> {
    // The parts the run judged itself must have held.
    if q.status != "held" && q.status != NOT_JUDGED {
        return Some(format!(
            "{SINGLE_LEVEL_PREMISE} {} ({})",
            q.status, q.detail
        ));
    }
    let Some(run_parts) = &q.run_parts else {
        return Some(format!(
            "{SINGLE_LEVEL_PREMISE}: the run recorded no nesting, participants or graph \
             changes (it is older than #628 P3)"
        ));
    };
    let mut why = Vec::new();
    let nested: u64 = q
        .processes
        .iter()
        .flat_map(|ps| ps.values())
        .flatten()
        .filter(|p| p.part == "nesting")
        .filter_map(|p| p.count)
        .sum();
    match stated.nested {
        _ if nested == 0 => {}
        Some(true) => {}
        Some(false) => why.push(format!(
            "{nested} middleware lock take(s) inside another, where \
             terms.middleware_locks.nested is false"
        )),
        None => why.push(format!(
            "{nested} middleware lock take(s) inside another, and \
             terms.middleware_locks.nested is not stated"
        )),
    }
    let count = |name: &str| {
        run_parts
            .iter()
            .find(|p| p.part == name && p.status == NOT_JUDGED)
            .and_then(|p| p.count)
    };
    match (count("participants"), stated.participants) {
        (None, _) => why.push("the domain's participants were not read".into()),
        (Some(_), None) => why.push("terms.middleware_threads.participants is not stated".into()),
        (Some(n), Some(max)) if n > u64::from(max) => why.push(format!(
            "{n} participants in the domain, past the stated {max}"
        )),
        _ => {}
    }
    match stated.graph_changes {
        None => why.push("terms.middleware_threads.graph_changes is not stated".into()),
        Some((max, within)) => match q.reading_interval_ms {
            None => why.push("the run recorded no reading interval for its graph changes".into()),
            Some(interval) => {
                let times = q.graph_changes_unix_ms.clone().unwrap_or_default();
                // More than `max` changes inside any span of `within`. Each
                // time is its reading's, so changes up to one reading
                // interval apart may have been closer: the span is widened
                // by it, erring toward failing.
                let within_ms = (within / 1_000_000) as i64;
                let past = times
                    .windows(max as usize + 1)
                    .find(|w| w.last().unwrap() - w.first().unwrap() < within_ms + interval.max(0));
                if let Some(w) = past {
                    why.push(format!(
                        "{} graph changes read {:.1} s apart from unix ms {}, which may be \
                         within the stated {max} in {:.1} s (readings {:.1} s apart)",
                        w.len(),
                        (w.last().unwrap() - w.first().unwrap()) as f64 / 1e3,
                        w.first().unwrap(),
                        within as f64 / 1e9,
                        interval as f64 / 1e3
                    ));
                }
            }
        },
    }
    (!why.is_empty()).then(|| format!("{SINGLE_LEVEL_PREMISE} failed ({})", why.join("; ")))
}

#[derive(Debug, serde::Deserialize)]
struct RunNode {
    status: String,
    detail: String,
}

/// The premise a run records for the stated execution times (play_launch
/// #437): judged node by node, and a bound needs it held for every node it
/// rests on ([`PathResponse::depends_on`]).
const COSTS_PREMISE: &str = "callback_costs";

/// The premise a run records for the middleware's locks (play_launch #124).
const LOCK_PREMISE: &str = "middleware_locks";

/// The premise a run would record for the protocol of the middleware's locks:
/// each is taken under a priority ceiling, and none inside another. How long
/// one was held ([`LOCK_PREMISE`]) says nothing of either, and no run records
/// this yet (#628), so none backs a bound that rests on it.
const LOCK_PROTOCOL_PREMISE: &str = "middleware_lock_protocol";

/// What a bound proved with the middleware's locks stated rests on.
pub(crate) const CEILING_LOCK_PREMISE: &str = "ASSUMED: every lock of the middleware follows a \
     priority ceiling and is never taken inside another (`terms.middleware_locks`: `protocol: \
     ceiling`, `nested: false`), and its `longest` includes the kernel's work to raise and lower \
     the holder's priority. A bound proved here holds under that assumption only: play_launch \
     neither sets the protocol nor checks it, and no DDS is known to use one";

/// What a bound proved with each of the middleware's locks stated plain
/// rests on.
pub(crate) const PLAIN_LOCK_PREMISE: &str = "ASSUMED: `terms.middleware_locks.locks` lists every \
     lock of the middleware that a real-time thread takes, and every thread that takes it; each \
     `section` includes the locks taken inside it; none is shared by two processes; and a \
     holder neither sleeps nor yields. `terms.middleware_threads.threads` lists every thread of the middleware, \
     with its priority, CPU, cost and releases. A bound proved here holds under those figures \
     only, measured or assumed as their `source` says";

/// What a bound proved with each lock stated under a ceiling rests on,
/// besides [`CEILING_LOCK_PREMISE`].
pub(crate) const LISTED_CEILING_PREMISE: &str = "ASSUMED: `terms.middleware_locks.locks` lists \
     every lock of the middleware that a real-time thread takes, and every thread that takes it";

/// How [`CEILING_LOCK_PREMISE`] is met where no lock is listed.
pub(crate) const ASSUMED_FORM_PREMISE: &str = "ASSUMED: the middleware's locks are stated in the \
     assumed form, one lock on each CPU that every thread there takes for `longest`, because \
     `terms.middleware_locks.locks` lists none";

fn utc(ms: i64) -> String {
    chrono::DateTime::from_timestamp_millis(ms)
        .map(|t| t.format("%Y-%m-%d %H:%M:%S UTC").to_string())
        .unwrap_or_else(|| format!("{ms} ms"))
}

/// A reservation's runtime, deadline and period, in nanoseconds.
type Server = (Ns, Ns, Ns);

struct Placed<'a> {
    task: &'a ResolvedTask,
    /// The one CPU it is confined to.
    cpu: Option<u32>,
    /// The CPUs it is free on, when the plan gives several (#98): a cluster
    /// analysed by global fixed priority.
    cluster: Option<Vec<u32>>,
    reserved: bool,
}

/// The one CPU a task is confined to.
pub(super) fn cpu_of(task: &ResolvedTask) -> Option<u32> {
    task.core.or_else(|| match &task.posix.as_ref()?.affinity {
        PosixAffinity::Cpus { cpus } if cpus.len() == 1 => Some(cpus[0]),
        _ => None,
    })
}

fn real_time(plan: &ResolvedTaskTable) -> BTreeMap<&str, Placed<'_>> {
    let mut out = BTreeMap::new();
    for task in &plan.tasks {
        let class = task.sched_class.as_deref();
        if !matches!(class, Some("SCHED_FIFO" | "SCHED_RR" | "SCHED_DEADLINE")) {
            continue;
        }
        let cpu = cpu_of(task);
        let cluster = match (cpu, &task.posix.as_ref().map(|p| &p.affinity)) {
            (None, Some(PosixAffinity::Cpus { cpus })) if cpus.len() > 1 => {
                let mut c = cpus.clone();
                c.sort_unstable();
                c.dedup();
                Some(c)
            }
            _ => None,
        };
        for m in &task.members {
            let reserved = class == Some("SCHED_DEADLINE");
            out.insert(
                m.as_str(),
                Placed {
                    task,
                    cpu,
                    cluster: cluster.clone(),
                    reserved,
                },
            );
        }
    }
    out
}

/// A callback of `node`: what releases it, and the paths it runs.
struct Released {
    name: String,
    by: By,
    paths: Vec<String>,
}

enum By {
    Timer(Arrival),
    /// A subscription, by endpoint.
    Topic(String),
    Unknown(String),
}

struct Builder<'a> {
    graph: &'a GlobalDataflowGraph,
    index: &'a ManifestIndex,
    placed: BTreeMap<&'a str, Placed<'a>>,
    costs: &'a Costs,
    host: &'a Host,
    clock: HostClock,
    containers: &'a Containers,
    ranks: &'a CallbackRanks,
    /// Topic a subscription endpoint takes from.
    topic_of: BTreeMap<(&'a str, &'a str), &'a str>,
    callbacks: BTreeMap<&'a str, Vec<Released>>,
    /// The threads free on several CPUs, by their set, as [`Self::cores`]
    /// found them (#98).
    clustered: std::cell::RefCell<Vec<(Vec<u32>, Thread)>>,
    /// Multi-threaded executors free on several CPUs, by their set (#35,
    /// case 2): bounded serialised onto one CPU ([`pool::serialized`]).
    pools: std::cell::RefCell<Vec<(Vec<u32>, Thread)>>,
    /// Their timers' alarms (#344), each with its set of CPUs and its priority.
    cluster_alarms: std::cell::RefCell<Vec<(Vec<u32>, i32, Load)>>,
    /// Each callback's row of the realization map, and why it is not proved
    /// where it is not, as [`Self::solve`] found its CPU.
    rows: std::cell::RefCell<BTreeMap<String, (&'static str, Option<String>)>>,
    /// Callbacks bounded and not proved for a message alone.
    messages: std::cell::RefCell<BTreeMap<String, Message>>,
    /// Each CPU's certificate, with the callback each claim's task is.
    cases: std::cell::RefCell<Vec<(Case, Vec<String>)>>,
    /// As [`Responses::systems`].
    systems: std::cell::RefCell<Vec<(SystemCase, Vec<Vec<String>>)>>,
    /// Where no message joins two CPUs, every CPU's case as one system with
    /// no stream, for the routes alone (#681, [`attach_routes`]).
    joinable: std::cell::RefCell<Option<(SystemCase, Vec<Vec<String>>)>>,
    /// As [`Responses::restated`] and [`Responses::before_wake`].
    restated: std::cell::RefCell<Vec<RestatedSystem>>,
    /// As [`Responses::trees`].
    trees: std::cell::RefCell<Vec<(SystemCase, Vec<Vec<String>>)>>,
    before_wake: std::cell::RefCell<BTreeMap<String, Ns>>,
    /// As [`Responses::pool_twins`].
    pool_twins: std::cell::RefCell<Vec<(Case, Vec<String>)>>,
    /// As [`Responses::loose_concurrency`].
    loose_concurrency: std::cell::RefCell<BTreeSet<(String, String)>>,
    /// As [`Responses::clusters`].
    clusters: std::cell::RefCell<Vec<ClusterEntry>>,
    /// As [`Responses::cluster_callbacks`].
    cluster_callbacks: std::cell::RefCell<ClusterCallbacks>,
    /// A case states a thread that runs by rank beside threads of its
    /// priority (#234), which rests on [`RANKED_TIE_PREMISE`].
    ranked_ties: std::cell::Cell<bool>,
    /// The callbacks of every CPU of that shape (#661): a bound that rests on
    /// one of their nodes rests on the premise.
    tied: std::cell::RefCell<BTreeSet<String>>,
    /// Each late-set timer's release jitter besides its lateness (#220).
    base_jitter: std::cell::RefCell<BTreeMap<String, Ns>>,
    /// A case states a timer set late (#220), which rests on
    /// [`SET_LATE_PREMISE`].
    set_late: std::cell::Cell<bool>,
    /// A case states the middleware's locks under a priority ceiling, which
    /// rests on [`CEILING_LOCK_PREMISE`].
    ceiling_lock: std::cell::Cell<bool>,
    /// The locks the terms list, on each CPU where a wait for one has a bound.
    stated_locks: std::cell::RefCell<BTreeMap<u32, StatedLocks>>,
    /// Each CPU whose case leaves out a less urgent pool (#35), with what it
    /// left out.
    beside_pools: std::cell::RefCell<Vec<(Option<u32>, Vec<String>)>>,
    /// The premises of the cases that state a lock.
    lock_premises: std::cell::RefCell<BTreeSet<&'static str>>,
    /// As [`Responses::pool_cases`] and [`Responses::pool_unwritten`].
    pool_cases: std::cell::RefCell<Vec<(PoolCase, Vec<String>)>>,
    pool_unwritten: std::cell::RefCell<Vec<(String, String)>>,
    /// As [`Responses::below_cases`] and [`Responses::below_unwritten`].
    below_cases: std::cell::RefCell<Vec<(BelowCase, Vec<String>)>>,
    below_unwritten: std::cell::RefCell<Vec<(String, String)>>,
    shares: std::cell::RefCell<Vec<CpuShare>>,
    in_order: std::cell::Cell<bool>,
    /// The callbacks of a multi-threaded executor that it can starve (#572),
    /// with why: their own mutually exclusive group holds two or more.
    starvable: std::cell::RefCell<BTreeMap<String, String>>,
    /// Every callback of a multi-threaded executor.
    in_pool: std::cell::RefCell<BTreeSet<String>>,
    /// The callbacks of a pinned pool (#522), whose executor is
    /// play_launch_container's: its dispatch keeps a callback of a mutually
    /// exclusive group of two or more from starving (#572).
    fair_pool: std::cell::RefCell<BTreeSet<String>>,
    /// The callbacks whose messages release each callback.
    released_by: std::cell::RefCell<BTreeMap<String, Vec<String>>>,
}

/// One CPU's case on its way to the checker: the case with the claims format
/// 5 proves, every claim, the callback of each task, and each callback a
/// message releases (task, sender, longest delivery).
struct Part {
    case: Case,
    all: Vec<certificate::Claim>,
    /// The window claims of callbacks whose run-by-run bound is shorter,
    /// which `all` leaves out: one is a stream's producer's premise in a
    /// system judged jointly (format 13), never a bound reported.
    windows: Vec<certificate::Claim>,
    /// The claims of the callbacks a stream tree bounds (#663), kept out
    /// of `case` and `all`: only the tree's format 21 copy carries them.
    tree_claims: Vec<certificate::Claim>,
    names: Vec<String>,
    senders: Vec<(usize, String, Ns)>,
    /// What the core states as blocking, which [`joint::restate`] needs.
    section: Ns,
}

/// The callback `name` of `core`.
fn core_orig_callback<'c>(
    core: &'c Core,
    name: &str,
) -> Option<&'c ros_launch_rt_engine::Callback> {
    core.threads
        .iter()
        .flat_map(|t| &t.callbacks)
        .find(|c| c.name == name)
}

impl<'a> Builder<'a> {
    /// The CPUs' cases, as a system where a message's sender has a case of
    /// its own (#234, ros-contract format 6): a callback a message releases is
    /// proved through a stream that holds, and the claims it holds up with it.
    /// Where no callback's sender has a case, each case is written alone, as
    /// format 5 gives it.
    /// Notes `core`'s callbacks as resting on [`RANKED_TIE_PREMISE`] (#661).
    fn tie_callbacks(&self, core: &Core) {
        self.tied.borrow_mut().extend(
            core.threads
                .iter()
                .flat_map(|t| &t.callbacks)
                .map(|c| c.name.clone()),
        );
    }

    /// A CPU's stream trees alone, as format 21 (#663): `case`, the CPU as
    /// the certificate states it, keeps only the claims of `members`, and
    /// the streams are its callbacks' messages from each other.
    fn tree_only(&self, mut case: Case, names: &[String], members: &BTreeSet<String>, orig: &Core) {
        case.claims
            .retain(|cl| names.get(ix(cl.task)).is_some_and(|n| members.contains(n)));
        let streams: Vec<Stream> = names
            .iter()
            .enumerate()
            .filter_map(|(task, n)| {
                let cb = core_orig_callback(orig, n)?;
                let [
                    Release::After {
                        callback,
                        transit: Fact::Known(d),
                    },
                ] = cb.releases.as_slice()
                else {
                    return None;
                };
                let from = names.iter().position(|m| m == callback)?;
                Some(Stream {
                    consumer: certificate::End {
                        case: certificate::at(0),
                        task: certificate::at(task),
                    },
                    producer: certificate::End {
                        case: certificate::at(0),
                        task: certificate::at(from),
                    },
                    best: 0,
                    dmin: 0,
                    dmax: *d,
                })
            })
            .collect();
        let section = orig
            .blocking
            .iter()
            .filter_map(|b| match &b.longest {
                Fact::Known(l) => Some(*l),
                Fact::Missing(_) => None,
            })
            .sum();
        let producer = Producer {
            name: "play_launch check".into(),
            version: crate::producer::DEFAULT_VERSION.into(),
        };
        let id = format!("{}-alone", case.id);
        let system = certificate::system_case(&id, producer, vec![case], streams);
        let trees = certificate::trees_of(&system);
        if !trees.is_empty() {
            self.push_tree(
                certificate::tree_system(&system, trees, &[section]),
                vec![names.to_vec()],
            );
        }
    }

    /// A tree's format 21 copy, and its reading with each timer that shares
    /// a queue slot a root of its own ([`certificate::with_slot_roots`]).
    fn push_tree(&self, tree: SystemCase, names: Vec<Vec<String>>) {
        let mut trees = self.trees.borrow_mut();
        if let Some(roots) = certificate::with_slot_roots(&tree) {
            trees.push((roots, names.clone()));
        }
        trees.push((tree, names));
    }

    fn system_of(&self, parts: Vec<Part>) {
        let mut streams = Vec::new();
        for (p, part) in parts.iter().enumerate() {
            for (task, sender, transit) in &part.senders {
                let at = parts.iter().enumerate().find_map(|(q, other)| {
                    let j = other.names.iter().position(|n| n == sender)?;
                    Some((q, j))
                });
                if let Some((q, j)) = at {
                    // The engine's jitter for the message counts the sender's
                    // whole response and the delivery, so the best case and
                    // the least delivery are stated as 0: the only premise is
                    // the longest delivery.
                    streams.push(Stream {
                        consumer: certificate::End {
                            case: certificate::at(p),
                            task: certificate::at(*task),
                        },
                        producer: certificate::End {
                            case: certificate::at(q),
                            task: certificate::at(j),
                        },
                        best: 0,
                        dmin: 0,
                        dmax: *transit,
                    });
                }
            }
        }
        if streams.is_empty() {
            // A route's cache streams can still need the CPUs in one system
            // (#681): kept aside, and written only where a route is.
            // `case` and not `all`: with no stream, no claim beside a
            // message's releases is proved here.
            *self.joinable.borrow_mut() = Some((
                certificate::system_case(
                    "system",
                    Producer {
                        name: "play_launch check".into(),
                        version: crate::producer::DEFAULT_VERSION.into(),
                    },
                    parts.iter().map(|p| p.case.clone()).collect(),
                    Vec::new(),
                ),
                parts.iter().map(|p| p.names.clone()).collect(),
            ));
            let mut cases = self.cases.borrow_mut();
            for part in parts {
                if !part.case.claims.is_empty() {
                    cases.push((part.case, part.names));
                }
            }
            return;
        }
        let names: Vec<Vec<String>> = parts.iter().map(|p| p.names.clone()).collect();
        let tree_claims: Vec<Vec<certificate::Claim>> =
            parts.iter().map(|p| p.tree_claims.clone()).collect();
        let shapes: Vec<joint::Shape> = parts
            .iter()
            .map(|p| joint::Shape {
                section: p.section,
                callbacks: p.names.len(),
            })
            .collect();
        // Format 13 checks each hop with its producer's claimed `R`: a
        // producer whose bound is reported run by run is claimed at its
        // window here, a premise only (#206).
        let producers: BTreeSet<(usize, usize)> = streams
            .iter()
            .map(|s| {
                (
                    certificate::ix(s.producer.case),
                    certificate::ix(s.producer.task),
                )
            })
            .collect();
        let cases: Vec<Case> = parts
            .into_iter()
            .enumerate()
            .map(|(q, p)| {
                let mut claims = p.all;
                for w in p.windows {
                    if producers.contains(&(q, certificate::ix(w.task)))
                        && !claims.iter().any(|c| c.task == w.task)
                    {
                        claims.push(w);
                    }
                }
                claims.sort_by_key(|c| c.task);
                Case { claims, ..p.case }
            })
            .collect();
        let producer = Producer {
            name: "play_launch check".into(),
            version: crate::producer::DEFAULT_VERSION.into(),
        };
        let system = certificate::system_case("system", producer, cases, streams);
        self.restated.borrow_mut().push(RestatedSystem {
            of: system.id.clone(),
            system: joint::restate(&system, &shapes).map_err(|e| refusal_why(&e, &names)),
            names: names.clone(),
        });
        // Its stream trees, as format 21 (#663): the tree figures the
        // engine's claims carry are proved where the checker answers them.
        let trees = certificate::trees_of(&system);
        if !trees.is_empty() && tree_claims.iter().any(|c| !c.is_empty()) {
            let sections: Vec<Ns> = shapes.iter().map(|s| s.section).collect();
            let mut with = system.clone();
            for (case, more) in with.cases.iter_mut().zip(tree_claims) {
                case.claims
                    .retain(|c| !more.iter().any(|m| m.task == c.task));
                case.claims.extend(more);
                case.claims.sort_by_key(|c| c.task);
            }
            self.push_tree(
                certificate::tree_system(&with, trees, &sections),
                names.clone(),
            );
        }
        self.systems.borrow_mut().push((system, names));
    }

    /// The dispatch lag Δ of this target's clusters: `measured.<target>.
    /// dispatch_lag` from ros-contract v0.3.87, read once that is pinned.
    /// Until then none is stated, so no cluster's case is written.
    fn dispatch_lag(&self) -> Option<(Ns, String)> {
        #[cfg(test)]
        if let Some(lag) = DISPATCH_LAG.with(|l| l.get()) {
            return Some((
                lag,
                format!(
                    "a dispatch lag of {} ms (measured, a test's{})",
                    lag as f64 / MS,
                    stall_note(lag)
                ),
            ));
        }
        // A lag with no source is no premise: the path stays unbounded.
        self.host
            .dispatch_lag()
            .filter(|d| !d.source.trim().is_empty())
            .map(|d| {
                (
                    d.lag,
                    format!(
                        "a dispatch lag of {} ms ({}; {}{})",
                        d.lag as f64 / MS,
                        if d.measured {
                            "measured: a figure of a run, not a guarantee"
                        } else {
                            "ASSUMED: stated, not measured"
                        },
                        d.source,
                        stall_note(d.lag)
                    ),
                )
            })
    }

    /// The format 12 case of the cluster on `set` (ros-contract #151): the
    /// threads as tasks by level, the dispatch lag, and every interrupt
    /// source, each claimed at the bound `cluster::global_fp_lag_irq`
    /// finds, which is the test the checker runs. Or why none is written:
    /// - no dispatch lag stated; an isolated CPU in the cluster (the
    ///   balancer never reaches it); real-time throttling not shown off;
    /// - what format 12 does not carry: sections no thread preempts, a
    ///   lock, work above the threads other than interrupts, a thread
    ///   released by another's message, a timer set up late, a missing fact.
    ///
    /// Every interrupt source is counted against the cluster, since no
    /// affinity is stated, each with its response at its handler's cost:
    /// hard interrupts do not nest.
    fn cluster_case(
        &self,
        set: &[u32],
        shared: &[String],
        sections: Ns,
        tasks: &[cluster::Task],
        origins: &[cluster::Origin],
    ) -> ClusterResult {
        let mut why = Vec::new();
        let lag = self.dispatch_lag();
        if lag.is_none() {
            why.push(
                "no dispatch lag is stated (`measured.<target>.dispatch_lag`, ros-contract \
                 v0.3.87)"
                    .to_string(),
            );
        }
        match self.host.isolated_cpus() {
            None => why.push(
                "the host model does not say which CPUs the kernel isolates (`cpus_isolated`)"
                    .into(),
            ),
            Some(iso) => {
                if let Some(c) = set.iter().find(|c| iso.contains(c)) {
                    why.push(format!(
                        "CPU {c} is isolated (`isolcpus`): the balancer never pushes to or pulls \
                         from it, so no dispatch lag covers it"
                    ));
                }
            }
        }
        if self.host.rt_throttling_off() != Some(true) {
            why.push(
                "real-time throttling is not shown off (`sched_rt_runtime_us` = -1): it idles a \
                 CPU while ready real-time work waits, which no dispatch lag covers"
                    .into(),
            );
        }
        if sections > 0 {
            why.push("sections no thread preempts, which format 12 does not carry".into());
        }
        let irq_loads = self.host.interrupt_loads();
        let mut irq = Vec::new();
        // Each source counted on the cluster, by what its row states: its
        // CPUs (unstated: every CPU) and its response (unstated: its
        // handler's cost, where hard interrupts do not nest).
        let (mut affinity_unstated, mut nest_unstated, mut elsewhere) = (0, 0, 0);
        for l in &irq_loads {
            if let Fact::Known((c, a)) = l.work
                && c > 0
            {
                let row = self.host.irq_row(&l.name).cloned().unwrap_or_default();
                match &row.cpus {
                    None => affinity_unstated += 1,
                    Some(cpus) if cpus.is_empty() => {
                        why.push(format!("{} states no CPU (`cpus: []`)", l.name));
                        continue;
                    }
                    Some(cpus) if !cpus.iter().any(|c| set.contains(c)) => {
                        elsewhere += 1;
                        continue;
                    }
                    Some(_) => {}
                }
                if row.response.is_none() {
                    nest_unstated += 1;
                }
                irq.push(cluster::IrqSource {
                    name: l.name.clone(),
                    cost: c,
                    period: a.period,
                    jitter: a.jitter,
                    response: row.response.unwrap_or(c),
                });
            }
        }
        let mut sources = format!("{} interrupt source(s)", irq.len());
        let mut how = Vec::new();
        if affinity_unstated > 0 {
            how.push(format!(
                "{affinity_unstated} with affinity unstated, counted on every CPU"
            ));
        }
        if elsewhere > 0 {
            how.push(format!(
                "{elsewhere} more not counted, its CPUs outside the cluster"
            ));
        }
        if nest_unstated > 0 {
            how.push(format!(
                "{nest_unstated} with no response stated: hard interrupts do not nest"
            ));
        }
        if !how.is_empty() {
            sources += &format!(" ({})", how.join("; "));
        }
        // What the analysis named, but for the placement (format 12's lag
        // covers it) and the interrupts (its sources). Named once, with the
        // threads' bounds, not again here.
        if shared.iter().any(|s| {
            s != cluster::NOT_PLACED
                && !irq_loads
                    .iter()
                    .any(|l| s.starts_with(&format!("{} under global scheduling", l.name)))
        }) {
            why.push("what the cluster's bounds above name as missing".into());
        }
        let top = tasks.iter().map(|t| t.priority).max().unwrap_or(0);
        let mut levels = Vec::new();
        for (t, o) in tasks.iter().zip(origins) {
            let (Fact::Known(cost), Fact::Known(a)) = (&t.cost, &t.arrival) else {
                if matches!(o, cluster::Origin::Own) {
                    why.push(format!("a cost and an arrival for {}", t.name));
                }
                if !matches!(o, cluster::Origin::Own) {
                    why.push(format!(
                        "{} is released by another thread's messages: its jitter would be \
                         stated, not proved",
                        t.name
                    ));
                }
                continue;
            };
            if matches!(t.section, Some(Fact::Known(s)) if s > 0)
                || matches!(t.section, Some(Fact::Missing(_)))
            {
                why.push(format!(
                    "{}'s timer is set up after the clock is read (`sleep_setup`), which format \
                     12 does not carry",
                    t.name
                ));
                continue;
            }
            levels.push(cluster::LevelTask {
                level: (top - t.priority) as u32,
                cost: *cost,
                period: a.period,
                jitter: a.jitter,
            });
        }
        if !why.is_empty() {
            why.sort();
            why.dedup();
            return Err(why.join("; "));
        }
        let id = format!(
            "cluster-{}",
            set.iter().map(u32::to_string).collect::<Vec<_>>().join("-")
        );
        let producer = Producer {
            name: "play_launch check".into(),
            version: crate::producer::DEFAULT_VERSION.into(),
        };
        let names = tasks.iter().map(|t| t.name.clone()).collect();
        let case = certificate::cluster_case(
            &id,
            producer,
            set.len() as u32,
            levels,
            lag.as_ref().expect("checked").0,
            irq,
        );
        let assumed = format!("{}, {sources}", lag.expect("checked").1);
        Ok((case, names, assumed))
    }

    /// The real-time nodes whose stated execution times a bound of `node`
    /// rests on (#437): those that can run on a CPU `node` can, and,
    /// transitively, every node whose response feeds the release of one of
    /// them (a message's producer: its jitter and response time are a
    /// consumer's release jitter, #134), with those that share its CPUs.
    fn depends_on(&self, node: &str) -> BTreeSet<String> {
        // The CPUs a placement can run on; `None`: any.
        let cpus = |p: &Placed| -> Option<Vec<u32>> {
            if p.reserved {
                return None;
            }
            p.cpu.map(|c| vec![c]).or_else(|| p.cluster.clone())
        };
        let share = |a: &str, b: &str| -> bool {
            let (Some(pa), Some(pb)) = (self.placed.get(a), self.placed.get(b)) else {
                return false;
            };
            match (cpus(pa), cpus(pb)) {
                (Some(x), Some(y)) => x.iter().any(|c| y.contains(c)),
                _ => true,
            }
        };
        let mut out: BTreeSet<String> = BTreeSet::new();
        let mut todo = vec![node.to_string()];
        while let Some(n) = todo.pop() {
            if !out.insert(n.clone()) {
                continue;
            }
            for m in self.placed.keys() {
                if !out.contains(*m) && share(&n, m) {
                    todo.push(m.to_string());
                }
            }
            for e in self.graph.edges.iter().filter(|e| e.to == n) {
                if self.placed.contains_key(e.from.as_str()) && !out.contains(&e.from) {
                    todo.push(e.from.clone());
                }
            }
        }
        out.retain(|n| self.placed.contains_key(n.as_str()));
        out
    }

    fn new(
        graph: &'a GlobalDataflowGraph,
        index: &'a ManifestIndex,
        plan: &'a ResolvedTaskTable,
        costs: &'a Costs,
        host: &'a Host,
        containers: &'a Containers,
        ranks: &'a CallbackRanks,
    ) -> Self {
        let placed = real_time(plan);
        let topic_of = graph
            .topic_sub_endpoints
            .iter()
            .flat_map(|(t, subs)| {
                subs.iter()
                    .map(|(n, e, _)| ((n.as_str(), e.as_str()), t.as_str()))
            })
            .collect();
        // A container's thread runs every composable in it, whatever the plan
        // says of each.
        let real_time_container = |c: &String| {
            placed.contains_key(c.as_str())
                || index
                    .executor_of
                    .iter()
                    .any(|(n, d)| d == c && placed.contains_key(n.as_str()))
        };
        let shared = index
            .executor_of
            .iter()
            .filter(|(n, c)| !index.composable_processes.own_process(n) && real_time_container(c))
            .map(|(node, _)| node.as_str());
        let callbacks = placed
            .keys()
            .copied()
            .chain(shared)
            .map(|n| (n, released(graph, n)))
            .collect();
        Self {
            graph,
            index,
            placed,
            costs,
            host,
            clock: HostClock::of(index),
            containers,
            ranks,
            topic_of,
            callbacks,
            clustered: Default::default(),
            pools: Default::default(),
            cluster_alarms: Default::default(),
            rows: Default::default(),
            messages: Default::default(),
            cases: Default::default(),
            systems: Default::default(),
            joinable: Default::default(),
            restated: Default::default(),
            trees: Default::default(),
            before_wake: Default::default(),
            pool_twins: Default::default(),
            loose_concurrency: Default::default(),
            clusters: Default::default(),
            cluster_callbacks: Default::default(),
            ranked_ties: Default::default(),
            tied: Default::default(),
            base_jitter: Default::default(),
            set_late: Default::default(),
            ceiling_lock: Default::default(),
            stated_locks: Default::default(),
            beside_pools: Default::default(),
            lock_premises: Default::default(),
            pool_cases: Default::default(),
            pool_unwritten: Default::default(),
            below_cases: Default::default(),
            below_unwritten: Default::default(),
            shares: Default::default(),
            in_order: Default::default(),
            starvable: Default::default(),
            in_pool: Default::default(),
            fair_pool: Default::default(),
            released_by: Default::default(),
        }
    }

    /// The policy of the thread named `executor`.
    /// Whether `executor` is a pinned pool (#522): play_launch's container
    /// pins its workers one per CPU and dispatches by rclcpp#2702's rule,
    /// which keeps every mutually exclusive group in the pool from starving
    /// (#572). One on a single CPU, or not real-time, it does not pin: a
    /// pool like any other.
    fn pinned_pool(&self, executor: &str) -> bool {
        // play_launch pins only a real-time container on several CPUs
        // (`pinned_workers::cpus_for`).
        self.containers.pinned(executor, self.index)
            && matches!(self.class_of(executor), Some("SCHED_FIFO" | "SCHED_RR"))
            && self
                .place(executor)
                .is_some_and(|p| p.cluster.as_ref().is_some_and(|c| c.len() > 1))
    }

    fn class_of(&self, executor: &str) -> Option<&str> {
        self.placed
            .get(executor)
            .or_else(|| {
                self.index
                    .executor_of
                    .iter()
                    .filter(|(_, c)| c.as_str() == executor)
                    .find_map(|(n, _)| self.placed.get(n.as_str()))
            })
            .and_then(|p| p.task.sched_class.as_deref())
    }

    /// What each CPU's real-time work leaves for best-effort threads (#257).
    /// Judged only where the host's limit on real-time work was read: off
    /// (`sched_rt_runtime_us` -1) it may leave nothing; on, it reaches the
    /// CPUs in `limited`. A kernel with a server for ordinary work (6.12 and
    /// later) keeps a share for it whatever the real-time work does.
    fn shares_of(
        &self,
        cpus: &[Option<u32>],
        cores: &[Core],
        found: &ros_launch_rt_engine::Analysis,
        limited: &BTreeSet<usize>,
    ) -> Vec<CpuShare> {
        let mut out = Vec::new();
        if let Some((runtime, period)) = self.host.throttle() {
            for &c in limited {
                out.push(CpuShare {
                    cpu: cpus[c],
                    verdict: ShareVerdict::Throttled { runtime, period },
                });
            }
            return out;
        }
        match self.host.fact("rt_runtime_us").map(str::trim) {
            Some("-1") => {}
            // Unread: said once, unless the kernel keeps a share anyway.
            None if !cores.is_empty()
                && !cores
                    .iter()
                    .any(|c| c.loads.iter().any(|l| l.name == FAIR_SERVER_NAME)) =>
            {
                out.push(CpuShare {
                    cpu: None,
                    verdict: ShareVerdict::Unread,
                });
                return out;
            }
            _ => return out,
        }
        let period = self
            .host
            .fact("rt_period_us")
            .and_then(|p| p.trim().parse::<u64>().ok())
            .filter(|&p| p > 0)
            .map_or(1_000_000_000, |p| p * 1_000);
        for (c, core) in cores.iter().enumerate() {
            if core.loads.iter().any(|l| l.name == FAIR_SERVER_NAME) {
                continue;
            }
            let verdicts = &found.verdicts[c];
            let overloaded = verdicts
                .iter()
                .any(|v| matches!(v.outcome, Outcome::Overloaded));
            let missing: BTreeSet<String> = verdicts
                .iter()
                .flat_map(|v| match &v.outcome {
                    Outcome::Unbounded { missing, .. } => missing.clone(),
                    Outcome::Unsettled => vec![format!("{} for {}", UNSETTLED, v.callback)],
                    _ => Vec::new(),
                })
                .collect();
            let most = found.most_work(c, period);
            let verdict = if overloaded || most.is_some_and(|w| w >= period) {
                ShareVerdict::Starves { most, period }
            } else if !missing.is_empty() {
                ShareVerdict::Unbounded {
                    missing: missing.into_iter().collect(),
                }
            } else {
                continue;
            };
            out.push(CpuShare {
                cpu: cpus[c],
                verdict,
            });
        }
        out
    }

    /// Each callback's row on one CPU (realization map, section 4). The
    /// certificate states a CPU whole, so what one thread lacks keeps every
    /// thread there from being proved; `throttled` says the kernel's limit on
    /// real-time work was found to reach this CPU, and `message` the callback
    /// that a message releases and `core` states by a period and a jitter, and
    /// `late` one whose timer can be set late (#336).
    fn note_rows(
        &self,
        core: &Core,
        throttled: bool,
        messages: &[&str],
        late: Option<&str>,
        locks: Option<&StatedLocks>,
    ) {
        // The priority of each callback's thread.
        let priority_of = |name: &str| {
            core.threads
                .iter()
                .find(|t| t.callbacks.iter().any(|c| c.name == name))
                .map(|t| t.priority)
        };
        // What the certificate can state (`certificate::case`): callbacks
        // released periodically, of a known cost. A thread of several
        // callbacks in rclcpp's order waits a pass, and a priority with two
        // threads of several is stated at one rank (ros-contract #232).
        // A pool below every other task is left out of the case (#35); one
        // that is not keeps the CPU from it, named so.
        let pool_why = beside_pool(core).err();
        let unfit = core.threads.iter().find_map(|t| {
            if t.dispatch == Dispatch::Pooled {
                return Some(pool_why.clone().unwrap_or_else(|| {
                    format!(
                        "{} is a multi-threaded executor, which is analysed by standard \
                         analysis and not proved",
                        t.name
                    )
                }));
            }
            // What keeps a callback from the certificate, named as it is
            // (#486).
            t.callbacks
                .iter()
                .find_map(|c| match (&c.cost, c.releases.as_slice()) {
                    (Fact::Missing(_), _) => Some(format!(
                        "{} has no known execution time, and the certificate states one for \
                         each callback",
                        c.name
                    )),
                    (_, [Release::Every(Fact::Known(_))]) => None,
                    (_, [Release::Every(Fact::Missing(_))]) => Some(format!(
                        "how often {} is released is not known, and the certificate states a \
                         period and jitter for each callback",
                        c.name
                    )),
                    (_, [Release::After { callback, .. }]) => Some(format!(
                        "{} is released when {callback} ends, which gives it no period and \
                         jitter here, and the certificate states one for each callback",
                        c.name
                    )),
                    // Several timers, or several streams each of one known
                    // arrival: one task per release, in one queue slot
                    // (`split_timers`, `Analysis::split_streams`, ros-contract
                    // #235). The message's premise is noted with the others.
                    (_, rs)
                        if rs
                            .iter()
                            .all(|r| matches!(r, Release::Every(Fact::Known(_))))
                            || messages.contains(&c.name.as_str()) =>
                    {
                        None
                    }
                    _ => Some(format!(
                        "{} is released by several streams, not all of them with a period \
                         and jitter, and the certificate states one for each task",
                        c.name
                    )),
                })
        });
        // ros-contract's proof takes as given the releases of every task that
        // can delay a claim (format 5, #234): a callback a message releases
        // keeps those of its own priority and of a lower one from being
        // proved, and a more urgent one is proved over it.
        let by_message = |t: &Thread| {
            messages
                .iter()
                .find(|m| priority_of(m).is_some_and(|p| p >= t.priority))
                .map(|name| {
                    format!(
                        "{name} is released by a message, and no proof shows yet that a run \
                         keeps the period and jitter this gives it"
                    )
                })
        };
        let by_timer = late.map(|name| {
            format!(
                "the timer of {name} can be set late (`sleep_setup`) by its period or more, \
                 so a tick can be skipped, or by more than the certificate's arithmetic shows \
                 from the stated jitters, where the engine counts a message's load by its \
                 sender's runs; no proof covers either (ros-contract #220)"
            )
        });
        let server = core.loads.iter().any(|l| l.name == FAIR_SERVER_NAME);
        // A middleware lock the certificate states is judged with it (R10);
        // any other blocking keeps the CPU from a proof.
        let ceiling: Option<Result<(), &str>> = match locks {
            Some(l) => Some(l.unproved.map_or(Ok(()), Err)),
            None if self.host.locks_stated() => None,
            None => self.host.ceiling_lock().map(|r| r.map(|_| ())),
        };
        let lock_name = self.host.lock_blocking().name;
        let judged = matches!(ceiling, Some(Ok(_)));
        // A listed lock that is not stated keeps the proof back even where
        // it adds no wait.
        let unstated = locks.is_some_and(|l| l.unproved.is_some());
        let blocked = core.blocking.iter().find(|b| {
            let lock = b.name == lock_name;
            (lock && unstated) || matches!(b.longest, Fact::Known(x) if x > 0) && !(judged && lock)
        });
        let several = |t: &Thread| t.callbacks.len() > 1;
        for t in &core.threads {
            let equals: Vec<&Thread> = core
                .threads
                .iter()
                .filter(|o| o.name != t.name && o.priority == t.priority)
                .collect();
            let row = match (several(t), equals.is_empty()) {
                (true, _) => "R8",
                (false, true) => "R1",
                (false, false) => "R2",
            };
            let rr = |th: &Thread| self.class_of(&th.name) == Some("SCHED_RR");
            let (row, why) = if !equals.is_empty() && (rr(t) || equals.iter().any(|o| rr(o))) {
                (
                    "R3",
                    Some(
                        "SCHED_RR at an equal priority: a slice that expires requeues a running \
                         thread behind its equals, which the proof does not model"
                            .to_string(),
                    ),
                )
            } else if throttled {
                (
                    "R4",
                    Some(
                        "the kernel's limit on real-time work (sched_rt_runtime_us) can engage, \
                         and a budget is outside the proof"
                            .to_string(),
                    ),
                )
            } else if server {
                (
                    "R5",
                    Some(
                        "the kernel's server for ordinary work (6.12 and later) is a budget, \
                         outside the proof"
                            .to_string(),
                    ),
                )
            } else if let Some(b) = blocked {
                (
                    "R10",
                    Some(match ceiling {
                        Some(Err(why)) if b.name == lock_name => {
                            format!("{} is charged as blocking and not proved: {why}", b.name)
                        }
                        _ => format!(
                            "{} is charged as blocking, which the proof does not model",
                            b.name
                        ),
                    }),
                )
            } else {
                let row = if judged { "R10" } else { row };
                let by_message = by_message(t);
                if unfit.is_none() && by_timer.is_none() && by_message.is_some() {
                    let mut messages = self.messages.borrow_mut();
                    messages.extend(
                        t.callbacks
                            .iter()
                            .map(|c| (c.name.clone(), Message::Claimed)),
                    );
                }
                (row, unfit.clone().or(by_timer.clone()).or(by_message))
            };
            let mut rows = self.rows.borrow_mut();
            for c in &t.callbacks {
                rows.insert(c.name.clone(), (row, why.clone()));
            }
        }
    }

    /// The CPU set of the thread named `executor`, when the plan gives it
    /// several.
    fn cluster_of(&self, executor: &str) -> Option<Vec<u32>> {
        self.placed
            .get(executor)
            .or_else(|| {
                self.index
                    .executor_of
                    .iter()
                    .filter(|(_, c)| c.as_str() == executor)
                    .find_map(|(n, _)| self.placed.get(n.as_str()))
            })
            .and_then(|p| p.cluster.clone())
    }

    /// How a callback on a cluster is released by `producer` on one CPU,
    /// whose response time is known before the cluster's analysis (#134):
    /// as often as `producer`, later by its jitter, its whole response time
    /// and the message's way.
    fn released_from_a_cpu(
        &self,
        producer: &str,
        consumer: &str,
        transit: &Fact<Ns>,
        core_cb: &BTreeMap<&str, &Callback>,
        on_cpus: &BTreeMap<String, (Option<u32>, Verdict)>,
    ) -> Fact<Arrival> {
        let Some(cb) = core_cb.get(producer) else {
            // On a cluster, in a thread of several callbacks, which global
            // analysis does not take as one task.
            if let Some((_, t)) = self
                .clustered
                .borrow()
                .iter()
                .find(|(_, t)| t.callbacks.iter().any(|c| c.name == producer))
                && t.callbacks.len() > 1
            {
                return Fact::Missing(format!(
                    "a response time for {producer}, which releases {consumer}: its thread {} \
                     has several callbacks, and global analysis treats a thread as one task",
                    t.name
                ));
            }
            return Fact::Missing(format!(
                "{producer}, which releases {consumer}, on {consumer}'s cluster or one CPU: \
                 global analysis takes no producer from another cluster yet"
            ));
        };
        let a = match cb.releases.as_slice() {
            [Release::Every(Fact::Known(a))] => *a,
            [Release::Every(Fact::Missing(m))] => return Fact::Missing(m.clone()),
            _ => {
                return Fact::Missing(format!(
                    "how often {producer} is released, which releases {consumer}: on one CPU \
                     and released by a message, it gives global analysis no arrival yet"
                ));
            }
        };
        let way = match transit {
            Fact::Known(t) => *t,
            Fact::Missing(m) => return Fact::Missing(m.clone()),
        };
        // The whole response counts as spread: a best case here would rest
        // on `min_latency`, which may be a measured minimum and not a lower
        // bound (#415 review).
        match on_cpus.get(producer).map(|(_, v)| &v.outcome) {
            Some(Outcome::Bounded(worst)) => Fact::Known(Arrival {
                period: a.period,
                jitter: a.jitter.saturating_add(*worst).saturating_add(way),
            }),
            _ => Fact::Missing(format!(
                "a response time for {producer}, which releases {consumer}"
            )),
        }
    }

    /// Threads free on several CPUs, by global fixed priority (#98, ros-contract's
    /// timing note section 11.2): each cluster of threads that share one set
    /// of CPUs, with nothing pinned to a CPU of it and no other set
    /// overlapping it, through `cluster::global_fp_released`. Anything else, and any
    /// fact the analysis lacks, is named.
    ///
    /// None of these figures is a bound: Linux can leave a waiting thread behind a
    /// more urgent one beside a free CPU, and one was measured past its figure
    /// (#407). So `cluster::NOT_PLACED` is missing for every one.
    ///
    /// `cores` and `on_cpus` are the CPUs' own
    /// threads and their verdicts, before the wake-up latency is added (a
    /// message's `transit` already holds it): a producer there releases a
    /// consumer on a cluster with a jitter known before the cluster's
    /// analysis.
    fn solve_clusters(
        &self,
        pinned: &BTreeSet<u32>,
        cores: &[Core],
        on_cpus: &BTreeMap<String, (Option<u32>, Verdict)>,
    ) -> Vec<(String, Verdict)> {
        let core_cb: BTreeMap<&str, &Callback> = cores
            .iter()
            .flat_map(|c| &c.threads)
            .flat_map(|t| &t.callbacks)
            .map(|c| (c.name.as_str(), c))
            .collect();
        let clustered = self.clustered.borrow();
        let mut sets: Vec<&Vec<u32>> = clustered.iter().map(|(s, _)| s).collect();
        sets.sort();
        sets.dedup();
        let mut out = Vec::new();
        let timers = self.timers();
        for set in sets {
            let threads: Vec<&Thread> = clustered
                .iter()
                .filter(|(s, _)| s == set)
                .map(|(_, t)| t)
                .collect();
            let mut shared = vec![cluster::NOT_PLACED.to_string()];
            if let Some(c) = set.iter().find(|c| pinned.contains(c)) {
                shared.push(format!(
                    "the CPUs {set:?} to themselves: a thread is pinned to CPU {c}, and global \
                     analysis covers only threads whose set is the whole cluster"
                ));
            }
            if let Some(other) = clustered
                .iter()
                .map(|(s, _)| s)
                .find(|s| *s != set && s.iter().any(|c| set.contains(c)))
            {
                shared.push(format!(
                    "the CPUs {set:?} to themselves: the set {other:?} overlaps it"
                ));
            }
            // Sections no thread preempts are counted (#134). A lock is not
            // one: on several CPUs a thread can wait for one held on another,
            // which needs a multiprocessor locking protocol's analysis. The
            // release latency, where it is missing, is named as before.
            let lock = self.host.lock_blocking();
            let sections_list = self.host.sections();
            let mut sections: Ns = 0;
            for b in self.host.blocking() {
                let is_section = sections_list.iter().any(|s| s.name == b.name);
                match b.longest {
                    Fact::Known(0) => {}
                    Fact::Known(x) if is_section => sections = sections.saturating_add(x),
                    // `Host::blocking()` is the release latency (only where it
                    // is missing), the middleware lock and the platform's
                    // sections, so a known term that is not a section is the
                    // lock (#488). A new kind of term must be named here.
                    Fact::Known(_) => {
                        debug_assert_eq!(b.name, lock.name, "a blocking term not named here");
                        shared.push(format!(
                            "{} under global scheduling: a thread can wait for it while \
                             another CPU holds it, which needs a multiprocessor locking \
                             protocol's analysis, not a section's",
                            b.name
                        ))
                    }
                    Fact::Missing(m) => shared.push(m),
                }
            }
            let m = set.len() as u32;
            let mut tasks = Vec::new();
            // Work the host puts on the CPUs, above every thread: global
            // analysis has no term for it, so any that costs anything is
            // named.
            let mut keys: Vec<Option<u32>> = pinned.iter().map(|c| Some(*c)).collect();
            keys.extend(
                clustered
                    .iter()
                    .flat_map(|(s, _)| s.iter().map(|c| Some(*c))),
            );
            for l in self.host.loads().into_iter().chain(self.monitor(&keys)) {
                match l.work {
                    Fact::Known((0, _)) => {}
                    Fact::Known(_) => shared.push(format!(
                        "{} under global scheduling: work above the threads is not analysed \
                         on a cluster",
                        l.name
                    )),
                    Fact::Missing(what) => shared.push(what),
                }
            }
            let mut own: Vec<(usize, &Thread, Vec<String>)> = Vec::new();
            // A thread's task is at its place among the threads.
            let place: BTreeMap<&str, usize> = threads
                .iter()
                .enumerate()
                .filter_map(|(k, t)| match t.callbacks.as_slice() {
                    [cb] => Some((cb.name.as_str(), k)),
                    _ => None,
                })
                .collect();
            let mut origins = Vec::new();
            let mut best = Vec::new();
            for t in &threads {
                let mut origin = cluster::Origin::Own;
                let mut missing = t.missing.clone();
                let (cost, arrival) = match t.callbacks.as_slice() {
                    [cb] => (
                        cb.cost.clone(),
                        match cb.releases.as_slice() {
                            [Release::Every(a)] => a.clone(),
                            // Released by one message (#134).
                            [
                                Release::After {
                                    callback: p,
                                    transit,
                                },
                            ] => {
                                if let Some(&k) = place.get(p.as_str()) {
                                    origin = cluster::Origin::After {
                                        producer: k,
                                        transit: transit.clone(),
                                    };
                                    // Not read.
                                    Fact::Missing(String::new())
                                } else {
                                    self.released_from_a_cpu(
                                        p, &cb.name, transit, &core_cb, on_cpus,
                                    )
                                }
                            }
                            _ => Fact::Missing(format!(
                                "one way {} is released: one released by several topics \
                                 runs once for each message on each, and global analysis \
                                 takes one arrival for a thread",
                                cb.name
                            )),
                        },
                    ),
                    _ => {
                        missing.push(format!(
                            "one callback in {}: global analysis treats a thread as one task",
                            t.name
                        ));
                        (Fact::Missing(String::new()), Fact::Missing(String::new()))
                    }
                };
                own.push((tasks.len(), t, missing));
                origins.push(origin);
                // No best case for a release jitter: `min_latency` may be a
                // measured minimum, not a lower bound (#415 review).
                best.push(0);
                tasks.push(cluster::Task {
                    name: t.name.clone(),
                    priority: t.priority,
                    cost,
                    arrival,
                    section: match t.callbacks.as_slice() {
                        [cb] => timers.get(&cb.name).cloned(),
                        _ => None,
                    },
                });
            }
            for (_, priority, l) in self
                .cluster_alarms
                .borrow()
                .iter()
                .filter(|(s, ..)| s == set)
            {
                let (cost, arrival) = match &l.work {
                    Fact::Known((0, _)) => continue,
                    Fact::Known((c, a)) => (Fact::Known(*c), Fact::Known(*a)),
                    // Named with the timer's own cost.
                    Fact::Missing(_) => continue,
                };
                origins.push(cluster::Origin::Own);
                best.push(0);
                tasks.push(cluster::Task {
                    name: l.name.clone(),
                    priority: *priority,
                    cost,
                    arrival,
                    section: None,
                });
            }
            let verdicts = cluster::global_fp_released(m, &tasks, &origins, &best, sections);
            let case = self.cluster_case(set, &shared, sections, &tasks, &origins);
            // Where the case is written, each task's claim is its bound
            // (#653): the case states the dispatch lag that stands for the
            // placement and each interrupt source, so neither is missing.
            // The engine finds the claim, so the bound is the same with a
            // checker and without one; its word says which.
            let claims: BTreeMap<usize, Ns> = match &case {
                Ok((c, _, _)) => c.claims.iter().map(|k| (ix(k.task), k.r)).collect(),
                Err(_) => BTreeMap::new(),
            };
            self.clusters.borrow_mut().push((set.clone(), case));
            for (k, t, mut missing) in own {
                missing.retain(|m| !m.is_empty());
                if let Some(&r) = claims.get(&k)
                    && missing.is_empty()
                {
                    let mut rows = self.rows.borrow_mut();
                    for cb in &t.callbacks {
                        rows.insert(
                            cb.name.clone(),
                            (
                                "R12",
                                Some(format!(
                                    "its claim in the ros-contract format 12 case of the cluster \
                                     on CPUs {set:?}"
                                )),
                            ),
                        );
                    }
                    drop(rows);
                    for cb in &t.callbacks {
                        let by_message =
                            !cb.releases.iter().all(|r| matches!(r, Release::Every(_)));
                        self.cluster_callbacks
                            .borrow_mut()
                            .insert(cb.name.clone(), (set.clone(), by_message, k));
                        out.push((
                            cb.name.clone(),
                            Verdict {
                                callback: cb.name.clone(),
                                outcome: Outcome::Bounded(r),
                                best: cb.best.unwrap_or(0),
                                shares: vec![],
                            },
                        ));
                    }
                    continue;
                }
                missing.extend(shared.iter().cloned());
                missing.retain(|m| !m.is_empty());
                let outcome = match (verdicts[k].outcome.clone(), missing.is_empty()) {
                    (o, true) => o,
                    (Outcome::Unbounded { missing: m, known }, false) => {
                        // A cost or arrival the analysis does not read is
                        // `Missing("")`, its reason named above (#487).
                        missing.extend(m.into_iter().filter(|m| !m.is_empty()));
                        missing.sort();
                        missing.dedup();
                        Outcome::Unbounded { missing, known }
                    }
                    (o, false) => Outcome::Unbounded {
                        missing,
                        known: match o {
                            Outcome::Bounded(x) => Some(x),
                            _ => None,
                        },
                    },
                };
                for cb in &t.callbacks {
                    let by_message = !cb.releases.iter().all(|r| matches!(r, Release::Every(_)));
                    self.cluster_callbacks
                        .borrow_mut()
                        .insert(cb.name.clone(), (set.clone(), by_message, k));
                    out.push((
                        cb.name.clone(),
                        Verdict {
                            callback: cb.name.clone(),
                            outcome: outcome.clone(),
                            best: cb.best.unwrap_or(0),
                            shares: vec![],
                        },
                    ));
                }
            }
        }
        out
    }

    fn rank(&self, node: &str, callback: &Released) -> i64 {
        let at = match &callback.by {
            By::Timer(a) => {
                // As the file for the executor spells it.
                callback_ranks::Callback::Timer(a.period)
            }
            By::Topic(e) => match self.topic_of.get(&(node, e.as_str())) {
                Some(t) => callback_ranks::Callback::Subscription(t.to_string()),
                None => return UNRANKED,
            },
            By::Unknown(_) => return UNRANKED,
        };
        self.ranks.get(node, &at)
    }

    /// The services and actions whose answer a callback of `node` waits for
    /// (`call: blocking`), each as what is missing for a bound (#265). The wait
    /// is no execution time, so no budget holds it, and a thread that sleeps
    /// partway through a callback can delay the threads below it by more than
    /// its execution time says.
    fn waits(&self, node: &str) -> Vec<String> {
        let what = |ep: &str| wait_of(node, ep);
        let clients = self.graph.nodes.get(node).map(|n| &n.clients);
        let services = clients
            .into_iter()
            .flatten()
            .filter(|(_, p)| p.call == Some(CallMode::Blocking))
            .map(|(ep, _)| what(ep));
        let actions = self.index.actions.values().flat_map(|a| &a.client_calls);
        let actions = actions
            .filter(|(_, c)| **c == CallMode::Blocking)
            .filter_map(|(r, _)| r.rsplit_once('/'))
            .filter(|(n, _)| *n == node)
            .map(|(_, ep)| what(ep));
        services.chain(actions).collect()
    }

    /// The process whose executor runs `node`.
    fn executor(&self, node: &str) -> String {
        match self.index.executor_of.get(node) {
            Some(c) if !self.index.composable_processes.own_process(node) => c.clone(),
            _ => node.to_string(),
        }
    }

    /// The schedule of the thread that runs `node`: its container's, or where
    /// the plan gives that none, what the plan says of the composables.
    fn place(&self, node: &str) -> Option<&Placed<'a>> {
        let executor = self.executor(node);
        let in_container = || {
            self.index
                .executor_of
                .iter()
                .filter(|(_, c)| **c == executor)
                .find_map(|(n, _)| self.placed.get(n.as_str()))
        };
        self.placed
            .get(executor.as_str())
            .or_else(|| self.placed.get(node))
            .or_else(in_container)
    }

    /// What releases a subscription's callback.
    /// When responses reach client `node/endpoint`: at most once for each run
    /// of the callback of a server of its service, the client's link's
    /// `max_transport` after it ends. Each server run counts for every client,
    /// though it answers one: never fewer releases than there are, and exact
    /// with one client.
    fn responses(
        &self,
        node: &str,
        endpoint: &str,
        props: &ros_launch_manifest_types::EndpointProps,
    ) -> Vec<Release> {
        let missing = |what: String| Release::Every(Fact::Missing(what));
        let me = format!("{node}/{endpoint}");
        let servers: Vec<&String> = self
            .index
            .services
            .values()
            .filter(|s| s.clients.contains(&me))
            .flat_map(|s| &s.servers)
            .collect();
        if servers.is_empty() {
            return vec![missing(format!(
                "when a response comes back to {me}: no server of its service is in the launch \
                 tree"
            ))];
        }
        let transit = match props.max_transport.as_ref().and_then(|b| b.ms()) {
            Some(ms) => Fact::Known(up(ms)),
            None => Fact::Missing(format!(
                "how long a response takes to reach {me}: its link's `max_transport` \
                 (`cli.{endpoint}.link`)"
            )),
        };
        servers
            .into_iter()
            .map(|server| {
                let (snode, _) = server.rsplit_once('/').unwrap_or((server, ""));
                if self.callbacks.contains_key(snode) {
                    Release::After {
                        callback: server.clone(),
                        transit: transit.clone(),
                    }
                } else {
                    missing(format!(
                        "when {server} answers {me}: {snode} is not a real-time node, so its \
                         response time has no bound"
                    ))
                }
            })
            .collect()
    }

    fn releases(&self, node: &str, endpoint: &str) -> Vec<Release> {
        let missing = |what: String| Release::Every(Fact::Missing(what));
        let curve = self
            .graph
            .nodes
            .get(node)
            .and_then(|n| n.subscribers.get(endpoint))
            .and_then(|s| s.arrival_curve.as_ref());
        if let Some(c) = curve.filter(|c| c.rate_hz > 0.0) {
            let period = (1e9 / c.rate_hz) as Ns;
            return vec![Release::Every(Fact::Known(Arrival {
                period,
                jitter: period * u64::from(c.burst.max(1) - 1),
            }))];
        }
        let Some(&topic) = self.topic_of.get(&(node, endpoint)) else {
            return vec![missing(format!("the topic {node}/{endpoint} takes from"))];
        };
        let mut out = Vec::new();
        let publishers = self.graph.topic_pub_endpoints.get(topic);
        for (publisher, ep) in publishers.into_iter().flatten() {
            let Some(callbacks) = self.callbacks.get(publisher.as_str()) else {
                out.push(missing(format!(
                    "when {topic} is published: {publisher} is not a real-time node, so its \
                     response time has no bound (or state `arrival_curve` on {node}/{endpoint})"
                )));
                continue;
            };
            let transit = match transport(self.graph, publisher, node, Some(topic)) {
                (_, Some(unstated)) => Fact::Missing(unstated),
                (ms, None) => Fact::Known(up(ms)),
            };
            let paths = self
                .graph
                .nodes
                .get(publisher)
                .map(|n| n.paths_producing(ep))
                .unwrap_or_default();
            let before = out.len();
            out.extend(
                callbacks
                    .iter()
                    .filter(|c| c.paths.iter().any(|p| paths.contains(&p.as_str())))
                    .map(|c| Release::After {
                        callback: format!("{publisher}/{}", c.name),
                        transit: transit.clone(),
                    }),
            );
            if out.len() == before {
                out.push(missing(format!(
                    "when {publisher} publishes {topic}: no path of it does"
                )));
            }
        }
        if out.is_empty() {
            out.push(missing(format!(
                "how often {topic} is published: state `arrival_curve` on {node}/{endpoint}"
            )));
        }
        out
    }

    /// The callbacks of a pooled `node` whose own mutually exclusive group
    /// holds two or more callbacks, with why (#572, as ros-contract's owner
    /// ruled). With no `concurrency:`, rclcpp's default group holds every
    /// callback of the node and its parameter services, which every rclcpp
    /// node has: all of them. With one, `concurrency:` speaks for the node's
    /// paths, a server's handler and a client's response included: a path's
    /// callback whose `exclusive:` set covers two or more callbacks. The
    /// parameter services are in the default group, which holds several of
    /// them, and no path.
    fn starvable_of(
        &self,
        node: &str,
        callbacks: &[Released],
        mine: &[Callback],
    ) -> Vec<(String, String)> {
        let params = format!("{node}/parameter services");
        match self
            .graph
            .nodes
            .get(node)
            .and_then(|n| n.concurrency.as_ref())
        {
            None => {
                let why = format!(
                    "{node} states no `concurrency:`, so its callbacks and its parameter services \
                     share rclcpp's default mutually exclusive group"
                );
                mine.iter().map(|c| (c.name.clone(), why.clone())).collect()
            }
            Some(decl) => {
                let mut out: Vec<(String, String)> = Vec::new();
                for set in &decl.exclusive {
                    let in_set: Vec<String> = callbacks
                        .iter()
                        .filter(|c| c.paths.iter().any(|p| set.contains(p)))
                        .map(|c| format!("{node}/{}", c.name))
                        .collect();
                    if in_set.len() >= 2 {
                        let why =
                            format!("{} share a mutually exclusive group", in_set.join(" and "));
                        for n in in_set {
                            if !out.iter().any(|(m, _)| m == &n) {
                                out.push((n, why.clone()));
                            }
                        }
                    }
                }
                if mine.iter().any(|c| c.name == params) {
                    out.push((
                        params,
                        format!("{node}'s parameter services share rclcpp's default mutually exclusive group"),
                    ));
                }
                out
            }
        }
    }

    /// Every CPU's threads and loads. `None` holds the threads confined to no
    /// single CPU.
    fn cores(&self) -> BTreeMap<Option<u32>, Core> {
        let mut out: BTreeMap<Option<u32>, Core> = BTreeMap::new();
        let mut threads: BTreeMap<String, (Option<u32>, Thread)> = BTreeMap::new();

        for (&node, callbacks) in &self.callbacks {
            let executor = self.executor(node);
            let shared = executor != node;
            let is_container = self.index.executor_of.values().any(|c| c == node);
            let Some(place) = self.place(node) else {
                continue;
            };
            // A reserved node is analysed with its partition (`reserved`), and
            // delays the others by its reservation (below).
            if place.reserved && !shared {
                continue;
            }
            // Of one callback: its paths' own, else the node's (#291). One that no
            // path names, such as a service's, has the node's.
            // The executor's work after each callback (`overrides.<node>.tail`,
            // ros-contract #158): every run of the node's callbacks is charged it,
            // and the certificate states it apart (format 4, #234).
            let tail = self.clock.cpu(self.costs.tail(node).unwrap_or(0));
            let cost = |paths: &[String]| match self.costs.callback(node, paths) {
                Some(us) => Fact::Known(self.clock.cpu(us * 1_000)),
                None => Fact::Missing(format!(
                    "the execution time of {node}'s callbacks: `overrides.{node}.budget` in the \
                     platform file (`play_launch measure` prints one)"
                )),
            };
            let mut missing = BTreeSet::new();
            if shared && !self.placed.contains_key(executor.as_str()) {
                missing.insert(format!(
                    "a real-time schedule for {executor}: its composables run on its thread, so \
                     give the container one, or run them with `--container-mode isolated`"
                ));
            }
            // `shared` already means the node runs on its container's
            // thread; a container runs composables unless every one is a
            // process of its own.
            // A pool of threads (#35): a composable of a multi-threaded
            // container, or a node that states `concurrency:`, whose executor
            // can only be one with several threads. In a container known to
            // run its composables on one thread the claim is only loose: the
            // paths run serialised, and are analysed so (#601).
            let concurrent = self
                .graph
                .nodes
                .get(node)
                .is_some_and(|n| n.concurrency.is_some());
            let one_thread = shared && self.containers.single_threaded.contains(&executor);
            if concurrent && one_thread {
                self.loose_concurrency
                    .borrow_mut()
                    .insert((node.to_string(), executor.clone()));
            }
            let pooled = self.containers.pooled(node, self.index) || (concurrent && !one_thread);
            if (shared || (is_container && !self.index.composable_processes.all()))
                && !self.containers.single_threaded.contains(&executor)
                && !self.containers.multi_threaded.contains(&executor)
            {
                missing.insert(format!(
                    "a single thread or a pool for the composables of {executor}: \
                     `component_container` runs them on one thread and \
                     `component_container_mt` on a pool"
                ));
            }
            if place.reserved {
                missing.insert(format!(
                    "a response time for {node} under SCHED_DEADLINE in a shared container: \
                     only a reservation of its own process is analysed"
                ));
            }
            // Its workers' hand-off is each callback's tail: stated, or named.
            let handoff = if pooled {
                match self.host.executor_handoff().0 {
                    Fact::Known(ns) => ns,
                    Fact::Missing(why) => {
                        missing.insert(format!("{why}, for {executor}"));
                        0
                    }
                }
            } else {
                0
            };
            missing.extend(self.waits(node));
            if callbacks.is_empty() && !is_container {
                missing.insert(format!(
                    "the callbacks of {node}: no contract states a path of it"
                ));
            }
            let clients = self.graph.nodes.get(node).map(|n| &n.clients);
            let servers = self.graph.nodes.get(node).map(|n| &n.servers);
            let mut mine: Vec<Callback> = callbacks
                .iter()
                .map(|c| Callback {
                    tail,
                    name: format!("{node}/{}", c.name),
                    cost: cost(&c.paths),
                    best: self.best(node, c),
                    rank: self.rank(node, c),
                    releases: match &c.by {
                        By::Timer(a) => vec![Release::Every(Fact::Known(*a))],
                        By::Topic(e) => self.releases(node, e),
                        By::Unknown(why) => {
                            vec![Release::Every(Fact::Missing(why.clone()))]
                        }
                    },
                })
                .collect();
            // Every rclcpp node answers its parameter services on its own
            // executor; counted where a term states what that costs.
            if let Some((cost, arrival, _)) = self.host.parameter_services() {
                mine.push(Callback {
                    tail,
                    name: format!("{node}/parameter services"),
                    cost: Fact::Known(cost),
                    best: None,
                    rank: UNRANKED,
                    releases: vec![Release::Every(Fact::Known(arrival))],
                });
            }
            mine.extend(servers.into_iter().flatten().map(|(ep, s)| Callback {
                tail,
                name: format!("{node}/{ep}"),
                cost: cost(&[]),
                best: None,
                rank: UNRANKED,
                releases: vec![Release::Every(
                    match s.min_interarrival.filter(|d| d.as_nanos() > 0) {
                        Some(d) => Fact::Known(Arrival {
                            period: d.as_nanos() as Ns,
                            jitter: 0,
                        }),
                        None => Fact::Missing(format!(
                            "how often {node}/{ep} is called: `min_interarrival`"
                        )),
                    },
                )],
            }));
            // A response is taken on the client's own executor and runs its
            // callback (or completes its future) there (GitHub #35).
            mine.extend(clients.into_iter().flatten().map(|(ep, props)| Callback {
                tail,
                name: format!("{node}/{ep} response"),
                cost: cost(&[]),
                best: None,
                rank: UNRANKED,
                releases: self.responses(node, ep, props),
            }));
            let entry = threads.entry(executor.clone()).or_insert_with(|| {
                (
                    place.cpu,
                    Thread {
                        name: executor,
                        priority: place.task.priority.level().unwrap_or(0) as i32,
                        dispatch: if self.containers.run_by_rank(node, self.index) {
                            Dispatch::Ranked
                        } else {
                            Dispatch::AnyOrder
                        },
                        callbacks: vec![],
                        missing: vec![],
                    },
                )
            });
            for c in &mut mine {
                self.woken_late(&mut c.releases);
                c.tail += handoff;
            }
            // What releases each callback, for #572's walk.
            for c in &mine {
                let by: Vec<String> = c
                    .releases
                    .iter()
                    .filter_map(|r| match r {
                        Release::After { callback, .. } => Some(callback.clone()),
                        _ => None,
                    })
                    .collect();
                self.released_by.borrow_mut().insert(c.name.clone(), by);
            }
            if pooled {
                entry.1.dispatch = Dispatch::Pooled;
                // #572: rclcpp's MultiThreadedExecutor drops a ready callback
                // its group's busy member blocks, and can pass it over for
                // ever (Teper et al., TCAD 2024, section III-B).
                self.in_pool
                    .borrow_mut()
                    .extend(mine.iter().map(|c| c.name.clone()));
                if self.pinned_pool(&self.executor(node)) {
                    // Its dispatch passes over no callback of a free group
                    // (play_launch_container#13, pinned by its
                    // test_fair_dispatch).
                    self.fair_pool
                        .borrow_mut()
                        .extend(mine.iter().map(|c| c.name.clone()));
                } else {
                    let starvable = self.starvable_of(node, callbacks, &mine);
                    self.starvable.borrow_mut().extend(starvable);
                }
            }
            entry.1.callbacks.extend(mine);
            entry.1.missing.extend(missing);
        }
        let timers = self.timers();
        for (key, (cpu, mut t)) in threads {
            let alarms = self.alarms(&t, &timers);
            // A pool runs one callback at a time on one CPU because a started
            // worker keeps the CPU against its siblings, which have its
            // priority: true under SCHED_FIFO only. Under SCHED_RR a slice that
            // expires requeues it behind a sibling, which can start another
            // callback, and neither the analysis nor its simulator models that.
            if t.dispatch == Dispatch::Pooled && self.class_of(&t.name) == Some("SCHED_RR") {
                t.missing.push(format!(
                    "a response time for {} under SCHED_RR: its executor has several \
                     threads, and a slice that expires lets another of them start a \
                     callback, which is not analysed; give it SCHED_FIFO",
                    t.name
                ));
            }
            // On several CPUs a pool is serialised onto one that takes the
            // interference of all of them (#35, case 2), in `solve`.
            if t.dispatch == Dispatch::Pooled
                && let Some(set) = self.cluster_of(&key)
            {
                self.pools.borrow_mut().push((set, t));
                continue;
            }
            if let Some(set) = self.cluster_of(&key) {
                self.alarms_on_a_cluster(&mut t, alarms, &set);
                self.clustered.borrow_mut().push((set, t));
                continue;
            }
            if cpu.is_none() {
                t.missing.push(no_cpu(&t.name));
            }
            let core = out.entry(cpu).or_default();
            core.threads.push(t);
            core.loads.extend(alarms.into_iter().map(|(_, l)| l));
        }
        // Every CPU of a pool's set is analysed, with what the host puts on it,
        // whether or not a thread is pinned there.
        for (set, _) in self.pools.borrow().iter() {
            for c in set {
                out.entry(Some(*c)).or_default();
            }
        }
        // A thread confined to no CPU may run on every one.
        let roaming = out.get(&None).map(|c| c.threads.clone());
        let monitor = self.monitor(&out.keys().copied().collect::<Vec<_>>());
        let mut reservations = self.reservation_loads();
        reservations.extend(self.reserved_alarms());
        // Where the plan puts each executor.
        let planned: BTreeMap<String, (Option<u32>, i32)> = out
            .iter()
            .flat_map(|(cpu, core)| {
                core.threads
                    .iter()
                    .map(|t| (t.name.clone(), (*cpu, t.priority)))
            })
            .collect();
        for (cpu, core) in &mut out {
            core.blocking = self.host.blocking();
            // #124 C: on a CPU, the lock's reason names what each real-time
            // process there lacks.
            if let Some(c) = cpu {
                let lock = self.host.lock_blocking_on(*c);
                for b in &mut core.blocking {
                    if b.name == lock.name {
                        b.longest = lock.longest.clone();
                    }
                }
            }
            let mut host_loads = self.host.loads();
            if let (Some(c), Some(rows)) = (cpu, self.host.middleware_rows()) {
                host_loads.retain(|l| l.name != MIDDLEWARE_NAME);
                self.middleware_threads(*c, rows, &planned, core);
            } else if let (Some(c), Some((target, tasks))) = (cpu, self.host.middleware_tasks()) {
                host_loads.retain(|l| l.name != MIDDLEWARE_NAME);
                self.middleware_tasks(*c, target, tasks, core);
            }
            if let Some(c) = cpu {
                let here: Vec<OnCpu> = core
                    .threads
                    .iter()
                    .map(|t| OnCpu {
                        name: &t.name,
                        priority: t.priority,
                    })
                    .collect();
                if let Some(stated) = self.host.locks_on(*c, &here) {
                    let name = self.host.lock_blocking().name;
                    let longest = match &stated {
                        Ok(l) => Fact::Known(l.blocking),
                        Err(why) => Fact::Missing(why.clone()),
                    };
                    for b in core.blocking.iter_mut().filter(|b| b.name == name) {
                        b.longest = longest.clone();
                    }
                    if let Ok(l) = stated {
                        self.stated_locks.borrow_mut().insert(*c, l);
                    }
                }
            }
            core.loads.extend(host_loads);
            core.loads.extend(monitor.clone());
            core.loads.extend(reservations.iter().cloned());
            if let Some(c) = cpu {
                core.loads.extend(roaming.iter().flatten().map(|t| Load {
                    name: t.name.clone(),
                    above: Some(t.priority),
                    also: Vec::new(),
                    work: Fact::Missing(no_cpu(&t.name)),
                    after: None,
                }));
                // A thread free on a set holding this CPU can run here too;
                // global analysis does not tell how much (#98).
                core.loads.extend(
                    self.clustered
                        .borrow()
                        .iter()
                        .filter(|(set, _)| set.contains(c))
                        .map(|(set, t)| Load {
                            name: t.name.clone(),
                            above: Some(t.priority),
                            also: Vec::new(),
                            work: Fact::Missing(format!(
                                "how much of CPU {c} {} takes: it is free on CPUs {set:?}, \
                                 which global analysis bounds only where nothing is pinned",
                                t.name
                            )),
                            after: None,
                        }),
                );
            }
        }
        out
    }

    /// Put the middleware's threads the terms state on `cpu` beside its
    /// executors, each a thread of one callback. What the terms leave out, or
    /// state otherwise than the plan, is missing, never nothing.
    fn middleware_threads(
        &self,
        cpu: u32,
        rows: &[ThreadRow],
        planned: &BTreeMap<String, (Option<u32>, i32)>,
        core: &mut Core,
    ) {
        let mut missing = Vec::new();
        for t in &core.threads {
            if !rows.iter().any(|r| r.member() == t.name && r.cpu == cpu) {
                missing.push(format!(
                    "CPU time of the middleware's threads of {} on CPU {cpu}: \
                     `terms.middleware_threads.threads` lists none",
                    t.name
                ));
            }
        }
        let free = |list: &[(Vec<u32>, Thread)]| {
            list.iter()
                .find(|(set, _)| set.contains(&cpu))
                .map(|(set, t)| (set.clone(), t.name.clone()))
        };
        if let Some((set, name)) =
            free(&self.pools.borrow()).or_else(|| free(&self.clustered.borrow()))
        {
            missing.push(format!(
                "CPU time on CPU {cpu} of the middleware's threads of {name}, which is free on \
                 CPUs {set:?}: `terms.middleware_threads.threads` states a thread on one CPU"
            ));
        }
        for r in rows {
            let plan = planned.get(r.member());
            let at = plan.and_then(|(c, _)| *c);
            if r.cpu != cpu && at != Some(cpu) {
                continue;
            }
            if let Some((c, p)) = plan
                && (*c != Some(r.cpu) || *p != r.priority)
            {
                missing.push(format!(
                    "CPU time of {}: `terms.middleware_threads.threads` states it on CPU {} at \
                     priority {}, and the plan puts its process {} at priority {p}",
                    r.name,
                    r.cpu,
                    r.priority,
                    c.map_or("on no one CPU".into(), |c| format!("on CPU {c}")),
                ));
            }
            if r.cpu != cpu {
                continue;
            }
            let mut releases = vec![Release::Every(Fact::Known(r.arrival()))];
            self.woken_late(&mut releases);
            core.threads.push(Thread {
                name: r.name.clone(),
                priority: r.priority,
                dispatch: Dispatch::AnyOrder,
                callbacks: vec![Callback {
                    name: r.name.clone(),
                    cost: Fact::Known(r.cost()),
                    best: None,
                    releases,
                    rank: UNRANKED,
                    tail: 0,
                }],
                missing: vec![],
            });
        }
        core.loads.extend(missing.into_iter().map(|m| Load {
            name: MIDDLEWARE_NAME.into(),
            above: None,
            also: Vec::new(),
            work: Fact::Missing(m),
            after: None,
        }));
    }

    /// The middleware's threads of each real-time process on `cpu` as tasks,
    /// from the platform file's `measured.<target>.middleware_tasks` (#643,
    /// ros-contract #171): for the RMW the process runs, `count` threads of
    /// each role, at the process's priority, named `<process>#<role>` (the
    /// role names a lock's takers will use, ros-contract #250).
    ///
    /// A timed role is released by its period and jitter. A `per_message`
    /// role runs a job for every message the process takes: one callback for
    /// each subscription of each node it runs (a sampled one too), released
    /// as that subscription is (its sender's stream, or the arrival bound
    /// stated for its topic, never a nominal rate), and one for `extra`, the
    /// traffic no contract states. Without `extra` that traffic has no bound, and the
    /// thread says so. Every one of the `count` threads is charged every
    /// message, since which of them takes one is not known.
    ///
    /// What cannot be stated is a load named for it, never a CPU picked: a
    /// process whose RMW is not known, an RMW the target states no tasks
    /// for, and a process free on a set of CPUs.
    fn middleware_tasks(
        &self,
        cpu: u32,
        target: &str,
        tasks: &super::host_terms::MiddlewareTasks,
        core: &mut Core,
    ) {
        use ros_launch_manifest_types::host_facts::{self as hf, Role, TaskReleases};
        let key = format!("measured.{target}.middleware_tasks");
        let mut missing = Vec::new();
        let free = |list: &[(Vec<u32>, Thread)]| {
            list.iter()
                .filter(|(set, _)| set.contains(&cpu))
                .map(|(set, t)| (set.clone(), t.name.clone()))
                .collect::<Vec<_>>()
        };
        for (set, name) in free(&self.pools.borrow())
            .into_iter()
            .chain(free(&self.clustered.borrow()))
        {
            missing.push(format!(
                "CPU time on CPU {cpu} of the middleware's threads of {name}, which is free on \
                 CPUs {set:?}: `{key}` states a process's threads at its one CPU"
            ));
        }
        let term = |t: &hf::Term, role: Role, what: &str| match t.bound(role) {
            Some(d) => {
                let ns = d.as_nanos().max(0) as Ns;
                Fact::Known(match role {
                    Role::Spacing => self.clock.spacing(ns),
                    _ => self.clock.cpu(ns),
                })
            }
            None => Fact::Missing(format!("{what}: `{key}` states no bound")),
        };
        let processes: Vec<Thread> = core
            .threads
            .iter()
            .filter(|t| !t.name.contains('#'))
            .cloned()
            .collect();
        for t in &processes {
            let Some(rmw) = self.host.rmw_of(&t.name) else {
                missing.push(format!(
                    "CPU time of the middleware's threads of {}: which RMW it runs is not \
                     known, so `{key}` does not say which threads it has",
                    t.name
                ));
                continue;
            };
            let Some(roles) = tasks.get(rmw) else {
                missing.push(format!(
                    "CPU time of the middleware's threads of {}: `{key}` states none for {rmw}",
                    t.name
                ));
                continue;
            };
            for (role, task) in roles {
                let cost = term(
                    &task.cost,
                    Role::Cost,
                    &format!("the cost of {rmw}'s {role}"),
                );
                let mut releases: Vec<(String, Vec<Release>)> = Vec::new();
                match &task.releases {
                    TaskReleases::Timed { period, jitter } => {
                        let what = format!("the release of {rmw}'s {role}");
                        let arrival = match (
                            term(period, Role::Spacing, &what),
                            term(jitter, Role::Cost, &what),
                        ) {
                            (Fact::Known(period), Fact::Known(jitter)) => {
                                Fact::Known(Arrival { period, jitter })
                            }
                            (Fact::Missing(m), _) | (_, Fact::Missing(m)) => Fact::Missing(m),
                        };
                        releases.push((String::new(), vec![Release::Every(arrival)]));
                    }
                    TaskReleases::PerMessage { extra } => {
                        // Every subscription of every node the process runs,
                        // a sampled one too: each message is a job.
                        for (node, n) in &self.graph.nodes {
                            if self.executor(node) != t.name {
                                continue;
                            }
                            for e in n.subscribers.keys() {
                                releases.push((format!(":{node}/{e}"), self.releases(node, e)));
                            }
                        }
                        let what = format!("the traffic no contract states to {rmw}'s {role}");
                        let arrival = match extra {
                            Some(x) => match (
                                term(&x.period, Role::Spacing, &what),
                                term(&x.jitter, Role::Cost, &what),
                            ) {
                                (Fact::Known(period), Fact::Known(jitter)) => {
                                    Fact::Known(Arrival { period, jitter })
                                }
                                (Fact::Missing(m), _) | (_, Fact::Missing(m)) => Fact::Missing(m),
                            },
                            None => Fact::Missing(format!(
                                "{what}: `{key}.{rmw}.{role}.releases` states no `extra`, so \
                                 a job for each message no contract states has no bound"
                            )),
                        };
                        releases.push((":extra".to_string(), vec![Release::Every(arrival)]));
                    }
                }
                for i in 0..task.count.max(1) {
                    let name = if task.count > 1 {
                        format!("{}#{role}.{i}", t.name)
                    } else {
                        format!("{}#{role}", t.name)
                    };
                    let callbacks = releases
                        .iter()
                        .map(|(suffix, r)| {
                            let mut r = r.clone();
                            self.woken_late(&mut r);
                            Callback {
                                name: format!("{name}{suffix}"),
                                cost: cost.clone(),
                                best: None,
                                releases: r,
                                rank: UNRANKED,
                                tail: 0,
                            }
                        })
                        .collect();
                    core.threads.push(Thread {
                        name,
                        priority: t.priority,
                        dispatch: Dispatch::AnyOrder,
                        callbacks,
                        missing: vec![],
                    });
                }
            }
        }
        core.loads.extend(missing.into_iter().map(|m| Load {
            name: MIDDLEWARE_NAME.into(),
            above: None,
            also: Vec::new(),
            work: Fact::Missing(m),
            after: None,
        }));
    }

    /// The least time one run of `callback` takes (#0128): the smallest
    /// `min_latency` of the paths it runs, a measured best case folded in from
    /// the target's platform file or one the contract states. `None` when one
    /// of them states none, since that path may then end sooner.
    fn best(&self, node: &str, callback: &Released) -> Option<Ns> {
        let n = self.graph.nodes.get(node)?;
        callback
            .paths
            .iter()
            .map(|p| {
                let ms = n.paths.get(p)?.min_latency.as_ref()?.ms()?;
                Some(down(ms))
            })
            .try_fold(Ns::MAX, |least, b| Some(least.min(b?)))
            .filter(|&b| b != Ns::MAX)
    }

    /// The callbacks a timer releases, on threads with a fixed priority.
    /// With each, how long its executor takes from reading the clock to its sleep.
    /// play_launch's own sleeps until a point in time, so none, unless one is stated.
    fn timers(&self) -> BTreeMap<String, Fact<Ns>> {
        self.callbacks
            .iter()
            .flat_map(|(node, cs)| {
                cs.iter()
                    .filter(|c| matches!(c.by, By::Timer(_)))
                    .map(move |c| {
                        let setup = match self.stated_sleep(node) {
                            None if self.containers.run_by_rank(node, self.index) => Fact::Known(0),
                            _ => self.sleep_setup(node),
                        };
                        (format!("{node}/{}", c.name), setup)
                    })
            })
            .collect()
    }

    /// The `sleep_setup` of the executor that runs `node`, which every node on it
    /// has (#344); `None` where none of them states one.
    fn stated_sleep(&self, node: &str) -> Option<Fact<Ns>> {
        let own_process = |n: &str| self.index.composable_processes.own_process(n);
        let executor = (!own_process(node))
            .then(|| self.index.executor_of.get(node))
            .flatten();
        let on_it = self
            .index
            .executor_of
            .iter()
            .filter(|(n, e)| Some(*e) == executor && !own_process(n))
            .map(|(n, _)| n.as_str())
            .chain(executor.map(String::as_str))
            .chain([node]);
        let stated: BTreeMap<Ns, &str> = on_it
            .filter_map(|n| Some((self.costs.sleep_setup(n)?, n)))
            .collect();
        let mut each = stated.iter();
        Some(match (each.next()?, each.next_back()) {
            ((s, _), None) => Fact::Known(self.clock.cpu(*s)),
            ((least, a), Some((most, b))) => Fact::Missing(format!(
                "one `sleep_setup` for the executor of {}: it is one executor, and {a} states \
                 {least} ns, {b} {most} ns",
                executor.map_or(node, String::as_str)
            )),
        })
    }

    fn sleep_setup(&self, node: &str) -> Fact<Ns> {
        self.stated_sleep(node).unwrap_or_else(|| {
            Fact::Missing(format!(
                "how long {node}'s executor takes to go to sleep until its next timer: what runs \
                 in between makes the timer late. State `overrides.{node}.sleep_setup` in the \
                 platform file (`0us`: it sleeps until a point in time)"
            ))
        })
    }

    /// What wakes the executor of `thread` for each of its timers (#344), for one
    /// that runs by rank: a thread of the same priority on the same CPU, and a
    /// round of the executor that finds nothing. Each comes once a release. With
    /// each, the timer's callback.
    fn alarms(&self, thread: &Thread, timers: &BTreeMap<String, Fact<Ns>>) -> Vec<(String, Load)> {
        if thread.dispatch != Dispatch::Ranked {
            return vec![];
        }
        let (cost, name) = self.host.release_overhead();
        let of = thread
            .callbacks
            .iter()
            .filter(|c| timers.contains_key(&c.name));
        of.filter_map(|c| {
            let work = match (&cost, c.releases.first()?) {
                (Fact::Known(cost), Release::Every(Fact::Known(a))) => Fact::Known((*cost, *a)),
                (Fact::Missing(what), _) | (_, Release::Every(Fact::Missing(what))) => {
                    Fact::Missing(what.clone())
                }
                (_, Release::After { .. }) => return None,
            };
            let load = Load {
                name: format!("{name}, for {}", c.name),
                above: Some(thread.priority),
                also: Vec::new(),
                work,
                after: None,
            };
            Some((c.name.clone(), load))
        })
        .collect()
    }

    /// On several CPUs. The timer's own run comes after its alarm, so it is that
    /// much longer. And the alarm is a thread of its own, which can run on
    /// another CPU than the executor and at the same time.
    fn alarms_on_a_cluster(&self, t: &mut Thread, alarms: Vec<(String, Load)>, set: &[u32]) {
        for (timer, l) in alarms {
            add_to(&mut t.callbacks, &timer, &l.work);
            self.cluster_alarms
                .borrow_mut()
                .push((set.to_vec(), t.priority, l));
        }
    }

    /// What its alarm costs reserved `node` itself, in one run.
    fn reserved_round(&self, node: &str, callbacks: &[Released]) -> Fact<Ns> {
        let timer = callbacks.iter().any(|c| matches!(c.by, By::Timer(_)));
        if timer && self.containers.run_by_rank(node, self.index) {
            self.host.release_overhead().0
        } else {
            Fact::Known(0)
        }
    }

    /// The same for reserved nodes. Their first thread is reserved, and their
    /// alarm has the fixed priority of their other threads, so it does not wake
    /// them in time: they keep the delay, and the alarm takes CPU time from the
    /// threads at its priority and below.
    fn reserved_alarms(&self) -> Vec<Load> {
        let (cost, name) = self.host.release_overhead();
        let mut out = Vec::new();
        for (node, _) in self.reserved() {
            let priority = self
                .placed
                .get(node)
                .and_then(|p| p.task.priority.level())
                .unwrap_or(0) as i32;
            if priority < 1 || !self.containers.run_by_rank(node, self.index) {
                continue;
            }
            for c in &self.callbacks[node] {
                if let By::Timer(a) = &c.by {
                    out.push(Load {
                        name: format!("{name}, for {node}/{}", c.name),
                        above: Some(priority),
                        also: Vec::new(),
                        work: match &cost {
                            Fact::Known(c) => Fact::Known((*c, *a)),
                            Fact::Missing(m) => Fact::Missing(m.clone()),
                        },
                        after: None,
                    });
                }
            }
        }
        out
    }

    /// The kernel's release latency, where it is known.
    fn latency(&self) -> Option<Ns> {
        match self.host.release_latency() {
            Fact::Known(l) if l > 0 => Some(l),
            _ => None,
        }
    }

    /// A thread is woken up to the kernel's release latency after what
    /// releases it, so each release may be that much later (and so closer to
    /// the next): release jitter for a stream, more time on the way for a
    /// message.
    fn woken_late(&self, releases: &mut [Release]) {
        let Some(l) = self.latency() else {
            return;
        };
        for r in releases {
            match r {
                Release::Every(Fact::Known(a)) => a.jitter = a.jitter.saturating_add(l),
                Release::After {
                    transit: Fact::Known(t),
                    ..
                } => *t = t.saturating_add(l),
                _ => {}
            }
        }
    }

    /// Reserved nodes that own their process, with their reservation
    /// `(runtime, deadline, period)` in nanoseconds where the plan has one: as
    /// stated, and the kernel counts all three in CPU time's clock.
    fn reserved(&self) -> Vec<(&'a str, Option<Server>)> {
        self.callbacks
            .keys()
            .copied()
            .filter(|&n| self.executor(n) == n)
            .filter_map(|n| {
                let place = self.placed.get(n)?;
                place.reserved.then(|| {
                    let t = place.task;
                    let r = match (t.budget_us, t.period_us) {
                        (Some(q), Some(p)) if q > 0 && p > 0 => {
                            Some((q * 1_000, t.deadline_us.unwrap_or(p) * 1_000, p * 1_000))
                        }
                        _ => None,
                    };
                    (n, r)
                })
            })
            .collect()
    }

    /// What reserved nodes take from every thread below them: their runtime in
    /// each period, as late in one and as early in the next as the kernel
    /// allows, a budget that itself came late included. A reservation is above
    /// every fixed priority.
    fn reservation_loads(&self) -> Vec<Load> {
        let late = self.latency().unwrap_or(0);
        self.reserved()
            .into_iter()
            .map(|(node, r)| Load {
                name: format!("{node}'s reservation"),
                above: None,
                also: Vec::new(),
                work: match r {
                    Some((q, _, p)) => Fact::Known((
                        self.clock.cpu(q),
                        Arrival {
                            period: self.clock.spacing(p),
                            jitter: p - q.min(p) + late,
                        },
                    )),
                    None => {
                        Fact::Missing(format!("the runtime and period of {node}'s reservation"))
                    }
                },
                after: None,
            })
            .collect()
    }

    /// Response times of the reserved nodes, by earliest deadline in their
    /// partition (#0129): a node's one callback ends within its reservation's
    /// deadline, and what its release can be late or early by (#263), when
    /// every server of the partition keeps its deadlines and a run fits the
    /// runtime and comes once a period on average.
    fn solve_reserved(&self) -> Vec<(String, Verdict)> {
        let reserved = self.reserved();
        if reserved.is_empty() {
            return vec![];
        }
        let mut servers = Vec::new();
        // Per server: its callbacks, what keeps it from a bound beside the
        // partition's verdict, and how late it can set its timer.
        let mut of: Vec<(Vec<String>, Vec<String>, Ns)> = Vec::new();
        let mut host = Vec::new();
        // How late the kernel wakes a thread, or gives a reservation its
        // next budget: each is a timer or an interrupt it serves.
        let late = self.latency().unwrap_or(0);
        if let Fact::Missing(what) = self.host.release_latency() {
            host.push(what);
        }
        if self.host.has_fair_server() {
            host.push(format!(
                "what {} takes from the reservations: it is one more reservation on each CPU, \
                 on 6.12 and later, and the partition's test does not count it",
                FAIR_SERVER_NAME
            ));
        }
        // A reserved thread that waits for a lock is ready and not running,
        // which the test does not count.
        for b in self.host.blocking() {
            match b.longest {
                Fact::Known(0) => {}
                Fact::Known(_) => host.push(format!(
                    "how long a reserved thread waits for {}: the partition's test counts no \
                     such wait",
                    b.name
                )),
                Fact::Missing(what) => host.push(what),
            }
        }
        host.sort();
        host.dedup();
        for (node, r) in &reserved {
            let callbacks = &self.callbacks[node];
            let names: Vec<String> = callbacks
                .iter()
                .map(|c| format!("{node}/{}", c.name))
                .collect();
            let mut missing = self.waits(node);
            missing.extend(host.iter().cloned());
            if callbacks.len() != 1 {
                missing.push(format!(
                    "one callback per reservation: {node} runs {} under one, so their runs \
                     share its runtime",
                    callbacks.len()
                ));
            }
            if self
                .graph
                .nodes
                .get(*node)
                .is_some_and(|n| !n.servers.is_empty())
            {
                missing.push(format!(
                    "how often {node}'s services are called under its reservation"
                ));
            }
            let arrival = match callbacks.first().map(|c| &c.by) {
                Some(By::Timer(a)) => Fact::Known(*a),
                Some(By::Topic(e)) => match self.releases(node, e).as_mut_slice() {
                    [Release::Every(a)] => a.clone(),
                    _ => Fact::Missing(format!(
                        "how often {node}/{e} is released, as an `arrival_curve` on the \
                         subscription: a reservation is analysed for a stream it is told"
                    )),
                },
                Some(By::Unknown(why)) => Fact::Missing(why.clone()),
                None => Fact::Missing(format!("the callbacks of {node}")),
            };
            // Only the node's first thread is reserved. The thread that
            // receives its messages has a fixed priority, below every
            // reservation, so a message waits there first (#263).
            let release_delay = match callbacks.first().map(|c| &c.by) {
                Some(By::Topic(e)) => match self.hand_over(node) {
                    Ok(wait) => {
                        // The receiving thread has a fixed priority, free on
                        // the partition's CPUs: its wait takes the migration
                        // #407 measured failing.
                        if matches!(self.host.reservation_cpus(), Fact::Known((m, _)) if m > 1) {
                            missing.push(format!(
                                "{} (for the receiving thread of {node}, which hands over {e})",
                                cluster::NOT_PLACED
                            ));
                        }
                        wait.saturating_add(late)
                    }
                    Err(why) => {
                        missing.extend(why.into_iter().map(|w| {
                            format!(
                                "{w} (for the receiving thread of {node}, which hands over {e})"
                            )
                        }));
                        late
                    }
                },
                _ => late,
            };
            let (q, d, p) = r.unwrap_or((0, 0, 0));
            let [runtime, deadline, period] = [q, d, p].map(|ns| self.clock.cpu(ns));
            if r.is_none() {
                missing.push(format!("the runtime and period of {node}'s reservation"));
            }
            let mut server = cluster::Reservation {
                name: node.to_string(),
                runtime,
                deadline,
                period,
                cost: match self
                    .costs
                    .callback(node, callbacks.first().map_or(&[], |c| &c.paths))
                {
                    // Its alarm wakes the executor for one more round, which
                    // the reservation pays (#344).
                    Some(us) => match self.reserved_round(node, callbacks) {
                        Fact::Known(round) => {
                            Fact::Known(self.clock.cpu(us * 1_000).saturating_add(round))
                        }
                        missing => missing,
                    },
                    None => Fact::Missing(format!(
                        "the execution time of {node}'s callbacks: `overrides.{node}.budget`"
                    )),
                },
                arrival,
                release_delay,
            };
            let mut set_late = 0;
            // Its executor sets the next timer inside the reservation (#336).
            let section = match self.sleep_setup(node) {
                Fact::Known(s) => Some(s),
                // Part of a run, which has to fit the runtime.
                Fact::Missing(_) => None,
            };
            if matches!(callbacks.first().map(|c| &c.by), Some(By::Timer(_))) && section != Some(0)
            {
                if let Some(l) = server.set_late(section, late) {
                    server.release_delay = server.release_delay.saturating_add(l);
                    set_late = l;
                } else if let Some(s) = section.filter(|s| r.is_some() && *s > runtime) {
                    missing.push(format!(
                        "a runtime for {node} of at least its `sleep_setup`, {s} ns: going to \
                         sleep is part of a run, and one longer than its budget has no end"
                    ));
                }
            }
            servers.push(server);
            of.push((names, missing, set_late));
        }
        let verdicts = match self.host.reservation_cpus() {
            Fact::Known((m, _)) => {
                cluster::global_edf(m, &servers, &self.host.interrupt_loads(), late)
            }
            Fact::Missing(what) => servers
                .iter()
                .map(|s| cluster::Verdict {
                    name: s.name.clone(),
                    outcome: Outcome::Unbounded {
                        missing: vec![what.clone()],
                        known: None,
                    },
                    premises: vec![cluster::GLOBAL_EDF_PREMISE.into()],
                })
                .collect(),
        };
        // On several CPUs the bound takes migration the kernel was not shown to
        // make (#407).
        let several = matches!(self.host.reservation_cpus(), Fact::Known((m, _)) if m > 1);
        let mut out = Vec::new();
        for (v, (names, mut extra, set_late)) in verdicts.into_iter().zip(of) {
            if several {
                extra.push(cluster::NOT_PLACED_DL.to_string());
            }
            let outcome = match (v.outcome, extra.is_empty()) {
                (o, true) => o,
                (Outcome::Unbounded { mut missing, known }, false) => {
                    missing.extend(extra);
                    Outcome::Unbounded { missing, known }
                }
                (o, false) => Outcome::Unbounded {
                    missing: extra,
                    known: match o {
                        Outcome::Bounded(x) => Some(x),
                        _ => None,
                    },
                },
            };
            for (name, c) in names.iter().zip(&self.callbacks[v.name.as_str()]) {
                out.push((
                    name.clone(),
                    Verdict {
                        callback: name.clone(),
                        outcome: outcome.clone(),
                        best: self.best(&v.name, c).unwrap_or(0),
                        shares: self
                            .latency()
                            .map(|l| Share {
                                name: self.host.release_latency_name(),
                                times: 1,
                                total: l,
                            })
                            .into_iter()
                            .chain((set_late > 0).then(|| Share {
                                name: "a timer set late inside the reservation".into(),
                                times: 1,
                                total: set_late,
                            }))
                            .collect(),
                    },
                ));
            }
        }
        out
    }

    /// The longest from a message's arrival until the middleware's thread has
    /// handed it to reserved `node`, or what is missing for that.
    fn hand_over(&self, node: &str) -> Result<Ns, Vec<String>> {
        let Fact::Known((cpus, _)) = self.host.reservation_cpus() else {
            // Named with the partition's verdict.
            return Err(vec![]);
        };
        let level = |p: &Placed| p.task.priority.level().unwrap_or(0);
        let priority = self.placed.get(node).map_or(0, level);
        let mut missing = Vec::new();
        if priority < 1 {
            missing.push(format!(
                "a real-time priority for {node}'s other threads: they stay ordinary"
            ));
        }
        // What is not reserved and as urgent runs in the partition as well.
        missing.extend(
            self.placed
                .iter()
                .filter(|(_, p)| !p.reserved && level(p) >= priority)
                .map(|(other, _)| {
                    format!(
                        "how much CPU time {other} takes: it has a fixed priority at or above \
                         {node}'s other threads"
                    )
                }),
        );
        let mut above = self.reservation_loads();
        above.extend(self.reserved_alarms());
        above.extend(self.monitor(&[None]));
        let (interrupts, middleware) = (self.host.interrupt_loads(), [self.host.middleware_load()]);
        // Before 6.12 the kernel can stop fixed-priority threads that used
        // their share of a period, the reservations' time counted in.
        if let Some((runtime, period)) = self.host.throttle() {
            let most = |l: &Load, times: Ns| match &l.work {
                Fact::Known((cost, a)) => a
                    .eta(period)
                    .and_then(|n| n.checked_mul(*cost)?.checked_mul(times)),
                Fact::Missing(_) => Some(0),
            };
            let work = above
                .iter()
                .map(|l| most(l, 1))
                .chain(middleware.iter().map(|l| most(l, Ns::from(cpus))))
                .try_fold(0, |sum: Ns, w| sum.checked_add(w?));
            if work.is_none_or(|w| w >= runtime) {
                missing.push(
                    "room below the kernel's limit on real-time work (sched_rt_runtime_us): the \
                     reservations and the middleware can reach it, and it stops the receiving \
                     threads"
                        .into(),
                );
            }
        }
        match cluster::hand_over(
            cpus,
            &interrupts,
            &middleware,
            &above,
            self.latency().unwrap_or(0),
        ) {
            Ok(wait) if missing.is_empty() => Ok(wait),
            Ok(_) => Err(missing),
            Err(why) => {
                missing.extend(why);
                Err(missing)
            }
        }
    }

    /// play_launch's monitor thread, where the nodes leave it no CPU.
    fn monitor(&self, cpus: &[Option<u32>]) -> Option<Load> {
        // Without the host's CPUs, `Host::blocking` says the host is missing.
        let has = self.host.cpus()?;
        if !cpus.contains(&None) && has.iter().any(|c| !cpus.contains(&Some(*c))) {
            return None;
        }
        let (cost, period) = MONITOR;
        Some(Load {
            name: "play_launch's monitor (no CPU is left for it alone)".into(),
            above: None,
            also: Vec::new(),
            work: Fact::Known((
                self.clock.cpu(cost),
                Arrival {
                    period,
                    jitter: period - cost,
                },
            )),
            after: None,
        })
    }

    /// The verdict of every callback, by its name.
    ///
    /// Before 6.12 the kernel stops the real-time work that used its share of
    /// a period on a CPU. That is charged only where the work can reach it,
    /// which the response times without it tell.
    /// What one wake-up of a pool's worker can wait for besides more urgent
    /// work: the longest section of the host and the kernel's latency. A
    /// middleware lock held on another CPU is a multiprocessor lock, which is
    /// not analysed, so one that costs anything is named.
    fn pool_wake(&self, pool: &str, set: &[u32], missing: &mut Vec<String>) -> Fact<Ns> {
        let mut longest: Ns = 0;
        for b in self.host.sections() {
            match b.longest {
                Fact::Known(x) => longest = longest.max(x),
                Fact::Missing(m) => return Fact::Missing(m),
            }
        }
        match self.host.lock_blocking().longest {
            Fact::Known(0) => {}
            Fact::Known(_) => missing.push(format!(
                "a lock in the middleware for {pool} on CPUs {set:?}: a worker can wait for it \
                 while another CPU holds it, which needs a multiprocessor locking protocol's \
                 analysis"
            )),
            Fact::Missing(m) => missing.push(m),
        }
        match self.host.release_latency() {
            Fact::Known(l) => Fact::Known(longest.saturating_add(l)),
            Fact::Missing(m) => Fact::Missing(m),
        }
    }

    fn solve(&self) -> BTreeMap<String, (Option<u32>, Verdict)> {
        let (cpus, base): (Vec<_>, Vec<_>) = self.cores().into_iter().unzip();
        let timers = self.timers();
        // The pools free on several CPUs, analysed with the CPUs (#35, #525).
        let pools: Vec<pool::Pool> = self
            .pools
            .borrow()
            .iter()
            .map(|(set, t)| {
                let mut thread = t.clone();
                if let Some((other, _)) = self
                    .clustered
                    .borrow()
                    .iter()
                    .find(|(s, _)| s.iter().any(|c| set.contains(c)))
                {
                    thread.missing.push(format!(
                        "how much of CPUs {set:?} the threads free on CPUs {other:?} take: \
                         global analysis does not tell"
                    ));
                }
                let wake = self.pool_wake(&t.name, set, &mut thread.missing);
                // #522: a pinned container's workers run one per CPU. Each
                // composable's callbacks are one group: sound whatever its
                // own groups, since a group is counted in full.
                let pinned = self.pinned_pool(&t.name).then(|| {
                    let nodes: Vec<&str> = self
                        .index
                        .executor_of
                        .iter()
                        .filter(|(_, c)| **c == t.name)
                        .map(|(n, _)| n.as_str())
                        .collect();
                    thread
                        .callbacks
                        .iter()
                        .map(|c| {
                            nodes
                                .iter()
                                .enumerate()
                                .filter(|(_, n)| {
                                    c.name.strip_prefix(**n).is_some_and(|r| r.starts_with('/'))
                                })
                                .max_by_key(|(_, n)| n.len())
                                .map_or(nodes.len(), |(i, _)| i)
                        })
                        .collect()
                });
                pool::Pool {
                    pinned,
                    set: cpus
                        .iter()
                        .enumerate()
                        .filter(|(_, c)| c.is_some_and(|c| set.contains(&c)))
                        .map(|(i, _)| i)
                        .collect(),
                    label: format!("CPUs {set:?}"),
                    thread,
                    wake,
                }
            })
            .collect();
        let settled = pool::settle(
            &base,
            &pools,
            |given| self.analyse_cpus(given, &timers),
            |(timed, _)| (&timed.analysis, timed.cores.as_slice()),
            |(timed, _)| &mut timed.analysis,
        );
        let ((mut timed, limited), pool_verdicts) = (settled.cpus, settled.pools);
        // The stream trees (#663), once, after the timers' ends and the
        // pools' settling have returned, so that a tree figure feeds
        // neither. A pool's rounds read the CPUs' verdicts, which a tree's
        // copy does not state, so beside a pool no tree is used.
        ros_launch_rt_engine::with_trees(
            &timed.cores,
            &mut timed.analysis,
            (!pools.is_empty()).then_some(
                "a multi-threaded executor's rounds are settled on this system, which a stream \
                 tree's certificate does not state",
            ),
        );
        // Each late-set timer's jitter besides its lateness, from the cores
        // before the timers were timed (#220).
        {
            let mut base_jitter = self.base_jitter.borrow_mut();
            for cb in base
                .iter()
                .flat_map(|k| &k.threads)
                .flat_map(|t| &t.callbacks)
            {
                if timed.late.contains_key(&cb.name)
                    && let [Release::Every(Fact::Known(a))] = cb.releases.as_slice()
                {
                    base_jitter.insert(cb.name.clone(), a.jitter);
                }
            }
        }
        self.pool_twins(&pools, &pool_verdicts, &settled.serialised);
        self.pool_cases(
            &pools,
            &cpus,
            &pool_verdicts,
            &settled.serialised,
            &settled.above,
        );
        self.below_cases(&pools, &cpus, &timed);
        self.solve_on(&cpus, timed, limited, pool_verdicts, &settled.fed)
    }

    /// The CPUs' analysis, with each core that reaches the kernel's limit on
    /// real-time work limited, and the cores so limited.
    fn analyse_cpus(
        &self,
        given: &[Core],
        timers: &BTreeMap<String, Fact<Ns>>,
    ) -> (ros_launch_rt_engine::Timed, BTreeSet<usize>) {
        let mut cores = given.to_vec();
        let mut limited = BTreeSet::new();
        let timed = loop {
            let timed = analyse_timers(&cores, timers);
            let found = &timed.analysis;
            let Some((runtime, period)) = self.host.throttle() else {
                break timed;
            };
            let reaches: Vec<usize> = (0..cores.len())
                .filter(|c| !limited.contains(c))
                .filter(|&c| found.most_work(c, period).is_none_or(|w| w >= runtime))
                .collect();
            if reaches.is_empty() {
                break timed;
            }
            for c in reaches {
                limited.insert(c);
                cores[c].loads.push(Load {
                    name: "the kernel's limit on real-time work (sched_rt_runtime_us)".into(),
                    above: None,
                    also: Vec::new(),
                    work: Fact::Known((period - runtime, Arrival { period, jitter: 0 })),
                    after: None,
                });
            }
        };
        (timed, limited)
    }

    /// What follows the CPUs' analysis: the rows, the certificates, the
    /// clusters, the wake-up and the reservations.
    /// Each pool's serialised core as a case whose arithmetic the checker
    /// judges (#35, ros-contract #172): the pool's callbacks as one level of
    /// equal ranks, served in any order, as the serialised analysis takes
    /// them. A claim is kept only where the core, analysed so,
    /// gives exactly the pool's bound; a pinned pool's lower bound, or one
    /// that settled no bound, is not the core's.
    fn pool_twins(&self, pools: &[pool::Pool], verdicts: &[Vec<Verdict>], serialised: &[Core]) {
        for ((p, verdicts), core) in pools.iter().zip(verdicts).zip(serialised) {
            let Some(pool) = core.threads.first() else {
                continue;
            };
            // A pinned pool of play_launch_container's executor is stated as
            // a pool case of its own (format 11), which the checker answers
            // in full rather than as arithmetic.
            if self.pinned_pool(&p.thread.name) {
                continue;
            }
            // One thread per callback at the pool's priority: tasks of one
            // level in different slots, which the checker serves in any
            // order, charging each the others as ranked ahead of it.
            let mut twin = core.clone();
            let split: Vec<_> = pool
                .callbacks
                .iter()
                .map(|cb| {
                    let mut t = pool.clone();
                    t.name = cb.name.clone();
                    t.dispatch = Dispatch::AnyOrder;
                    t.callbacks = vec![cb.clone()];
                    t
                })
                .collect();
            twin.threads.splice(0..1, split);
            let found = ros_launch_rt_engine::analyse(std::slice::from_ref(&twin));
            let producer = Producer {
                name: "play_launch check".into(),
                version: crate::producer::DEFAULT_VERSION.into(),
            };
            let premises = Premises {
                budgeted: false,
                suspends: false,
            };
            let id = format!(
                "{}-serialised",
                pool.name.trim_start_matches('/').replace('/', "-")
            );
            let made = certificate::case(&twin, &found.verdicts[0], &id, producer, premises);
            let Ok(mut case) = made else {
                continue;
            };
            let names: Vec<String> = twin
                .threads
                .iter()
                .flat_map(|t| &t.callbacks)
                .map(|c| c.name.clone())
                .collect();
            case.claims.retain(|c| {
                matches!(
                    (
                        &verdicts.get(certificate::ix(c.task)).map(|v| &v.outcome),
                        &found.verdicts[0][certificate::ix(c.task)].outcome,
                    ),
                    (Some(Outcome::Bounded(a)), Outcome::Bounded(b)) if a == b
                )
            });
            if !case.claims.is_empty() {
                self.pool_twins.borrow_mut().push((case, names));
            }
        }
    }

    /// Each pinned pool of play_launch_container's executor as ros-contract's
    /// pool case (format 11, #572, ros-contract #172). Its dispatch is pinned
    /// as work-conserving by a test that replays the container's traces
    /// against the rule's model ([`PINNED_BY_TEST`]), so the case may state
    /// it. One bound for every job: the largest of the pool's callbacks'
    /// serialised bounds. A pool missing a fact the case needs is not written,
    /// and says what.
    fn pool_cases(
        &self,
        pools: &[pool::Pool],
        cpus: &[Option<u32>],
        verdicts: &[Vec<Verdict>],
        serialised: &[Core],
        above: &[Vec<pool::Above>],
    ) {
        for (k, p) in pools.iter().enumerate() {
            if !self.pinned_pool(&p.thread.name) {
                continue;
            }
            match self.pool_case(p, cpus, &verdicts[k], &serialised[k], &above[k]) {
                Ok(case) => self.pool_cases.borrow_mut().push(case),
                Err(why) => self
                    .pool_unwritten
                    .borrow_mut()
                    .push((p.thread.name.clone(), why)),
            }
        }
    }

    fn pool_case(
        &self,
        p: &pool::Pool,
        cpus: &[Option<u32>],
        verdicts: &[Verdict],
        serialised: &Core,
        above: &[pool::Above],
    ) -> Result<(PoolCase, Vec<String>), String> {
        let name = &p.thread.name;
        if let Some(m) = p.thread.missing.first() {
            return Err(m.clone());
        }
        let wake = match &p.wake {
            Fact::Known(w) => *w,
            Fact::Missing(m) => return Err(m.clone()),
        };
        for v in verdicts {
            if !matches!(v.outcome, Outcome::Bounded(_)) {
                return Err(format!("a bound for {}", v.callback));
            }
        }
        let set: Vec<u32> = p.set.iter().filter_map(|&i| cpus[i]).collect();
        let handoff = p.thread.callbacks.iter().map(|c| c.tail).max().unwrap_or(0);
        let mine = serialised
            .threads
            .first()
            .ok_or_else(|| "its serialised core".to_string())?;
        let mut jobs = Vec::new();
        let mut names = Vec::new();
        for (cb, given) in mine.callbacks.iter().zip(&p.thread.callbacks) {
            let Fact::Known(cost) = cb.cost else {
                return Err(format!("the cost of {}", cb.name));
            };
            let (a, releases, from) = match (cb.releases.as_slice(), given.releases.as_slice()) {
                ([Release::Every(Fact::Known(a))], [Release::Every(_)]) => {
                    (*a, certificate::Releases::Proved, None)
                }
                ([Release::Every(Fact::Known(a))], [Release::After { callback, .. }]) => {
                    (*a, certificate::Releases::Stream, Some(callback.clone()))
                }
                _ => {
                    return Err(format!(
                        "how often {} is released, as one period and jitter",
                        cb.name
                    ));
                }
            };
            jobs.push(PoolJob {
                task: cb.name.clone(),
                cost,
                period: a.period,
                jitter: a.jitter,
                releases: Some(releases),
                from,
                burst: None,
            });
            names.push(cb.name.clone());
        }
        let mut entries = Vec::new();
        for a in above {
            let Fact::Known((cost, arrival)) = &a.work else {
                return Err(format!("the cost and releases of {}", a.name));
            };
            if a.equal && a.bound.is_none() {
                return Err(format!(
                    "a bound for {}, at {name}'s priority, which the pool can delay",
                    a.name
                ));
            }
            entries.push(PoolAbove {
                name: a.name.clone(),
                cpu: u64::from(cpus[p.set[a.cpu]].unwrap_or_default()),
                cost: *cost,
                period: arrival.period,
                jitter: arrival.jitter,
                priority: if a.equal {
                    certificate::Priority::Equal
                } else {
                    certificate::Priority::Above
                },
                r: a.equal.then_some(a.bound).flatten(),
                // A load as the CPUs' cases state it: its stated work, by
                // its stated period (format 5's `releases` absent).
                releases: Some(if a.from.is_some() {
                    certificate::Releases::Stream
                } else {
                    certificate::Releases::Proved
                }),
                from: a.from.clone(),
                burst: None,
            });
        }
        let claim = pool_window(&jobs, &entries, handoff, wake).ok_or_else(|| {
            format!("a window of its serialised core that closes within {POOL_HORIZON_NS} ns")
        })?;
        let id = format!("{}-pool", name.trim_start_matches('/').replace('/', "-"));
        let case = PoolCase {
            format: certificate::FORMAT_POOL,
            id,
            producer: Some(Producer {
                name: "play_launch check".into(),
                version: crate::producer::DEFAULT_VERSION.into(),
            }),
            facts: PoolFacts {
                pool: PoolHead {
                    thread: name.clone(),
                    set: set.iter().map(|&c| u64::from(c)).collect(),
                    wake,
                    handoff,
                    dispatch: "work-conserving".into(),
                    pinned_by: PinnedBy {
                        executor: "play_launch PinnedExecutor".into(),
                        version: crate::producer::DEFAULT_VERSION.into(),
                        distro: std::env::var("ROS_DISTRO").unwrap_or_else(|_| "unknown".into()),
                        test: PINNED_BY_TEST.into(),
                    },
                    fifo: Some(self.class_of(name) == Some("SCHED_FIFO")),
                    // The plan's set, which play_launch applies and audits
                    // (`sched_changed`), and its pins (#522).
                    set_fixed: Some(true),
                    throttling: Some(self.host.throttle().is_some()),
                    confined: Some(true),
                    suspends: Some(false),
                },
                jobs,
                above: entries,
            },
            claim: PoolClaim { r: claim },
        };
        Ok((case, names))
    }

    /// Each core below a pool case's pool, on each CPU of its set, as
    /// ros-contract's below-pool case (format 14, ros-contract #208): the
    /// threads below the pool on that CPU, analysed again with the pool's
    /// charge the checker proves (v0.3.86): what of the pool's `above` and
    /// `equal` work is on the CPU, and each job of the pool carried into the
    /// window by the pool's bound `R` less its cost (within(C + handoff, T,
    /// R + J, L)), or, for a job longer than its period or `R`, every one
    /// released in a window `R - 1` longer. `R` is the pool case's claim,
    /// which can exceed the window the CPU's own analysis carried by, so the
    /// core's claims are the ones this charge gives, which are no lower. A
    /// core the case cannot state (a fact missing, several callbacks in
    /// rclcpp's order) is not written, and keeps the CPU's own analysis.
    fn below_cases(
        &self,
        pools: &[pool::Pool],
        cpus: &[Option<u32>],
        timed: &ros_launch_rt_engine::Timed,
    ) {
        let cases = self.pool_cases.borrow().clone();
        for (pool_case, _) in &cases {
            let Some(p) = pools
                .iter()
                .find(|p| p.thread.name == pool_case.facts.pool.thread)
            else {
                continue;
            };
            let prio = p.thread.priority;
            let r = pool_case.claim.r;
            let handoff = pool_case.facts.pool.handoff;
            for &c in &p.set {
                let Some(cpu) = cpus[c] else { continue };
                let given = timed.analysis.stated(&timed.cores[c]);
                let threads: Vec<Thread> = given
                    .threads
                    .iter()
                    .filter(|t| t.priority < prio && t.name != p.thread.name)
                    .cloned()
                    .collect();
                if threads.is_empty() {
                    continue;
                }
                // The case states no lock, so none may be claimed on it.
                if self.host.locks_stated() || self.host.ceiling_lock().is_some() {
                    self.below_unwritten.borrow_mut().push((
                        format!("CPU {cpu} below {}", p.thread.name),
                        "a lock of the middleware is charged there, which this certificate does \
                         not state"
                            .into(),
                    ));
                    continue;
                }
                let mut loads: Vec<Load> = given
                    .loads
                    .iter()
                    .filter(|l| l.above.is_some_and(|a| a < prio))
                    .cloned()
                    .collect();
                let charge = |name: String, cost: Ns, period: Ns, jitter: Ns| Load {
                    name,
                    above: None,
                    work: Fact::Known((cost, Arrival { period, jitter })),
                    also: Vec::new(),
                    after: None,
                };
                let mut charged = Vec::new();
                for a in pool_case
                    .facts
                    .above
                    .iter()
                    .filter(|a| a.cpu == u64::from(cpu))
                {
                    // An equal one runs within(C, T, R + J, L), at most what
                    // its jitter widened by its response less its cost gives.
                    let jitter = a.jitter + a.r.map_or(0, |r| r.saturating_sub(a.cost));
                    charged.push(charge(a.name.clone(), a.cost, a.period, jitter));
                }
                for j in &pool_case.facts.jobs {
                    // Carried into the window by its bound less its cost,
                    // as play_launch's own charge: within(C + handoff, T,
                    // R + J, L), which the checker takes where the run fits
                    // its period and the bound; else every job released in
                    // a window R - 1 longer.
                    let c = j.cost + handoff;
                    let carry = if c <= j.period && c <= r {
                        r - c
                    } else {
                        r.saturating_sub(1)
                    };
                    charged.push(charge(
                        format!("{} (in {}, carried in by its bound)", j.task, p.thread.name),
                        c,
                        j.period,
                        j.jitter + carry,
                    ));
                }
                let n = charged.len();
                loads.extend(charged);
                let core = Core {
                    threads,
                    loads,
                    blocking: given.blocking.clone(),
                };
                let found = ros_launch_rt_engine::analyse(std::slice::from_ref(&core));
                let producer = Producer {
                    name: "play_launch check".into(),
                    version: crate::producer::DEFAULT_VERSION.into(),
                };
                let premises = Premises {
                    budgeted: false,
                    suspends: false,
                };
                let id = format!("{}-below-cpu{cpu}", pool_case.id);
                match certificate::below_case(
                    &core,
                    &found.verdicts[0],
                    n,
                    cpu,
                    pool_case.clone(),
                    &id,
                    producer,
                    premises,
                ) {
                    Ok(case) if !case.core.claims.is_empty() => {
                        let names: Vec<String> = core
                            .threads
                            .iter()
                            .flat_map(|t| &t.callbacks)
                            .map(|c| c.name.clone())
                            .collect();
                        self.below_cases.borrow_mut().push((case, names));
                    }
                    Ok(_) => {}
                    Err(u) => self
                        .below_unwritten
                        .borrow_mut()
                        .push((format!("CPU {cpu} below {}", p.thread.name), unfit_why(&u))),
                }
            }
        }
    }

    fn solve_on(
        &self,
        cpus: &[Option<u32>],
        timed: ros_launch_rt_engine::Timed,
        limited: BTreeSet<usize>,
        pool_verdicts: Vec<Vec<Verdict>>,
        fed: &BTreeSet<String>,
    ) -> BTreeMap<String, (Option<u32>, Verdict)> {
        // From here on with each timer as late as its executor can set it.
        let (cores, found) = (&timed.cores, &timed.analysis);
        // Each CPU's case for a system (#234, format 6): the case with every
        // claim, the callback of each task, and each callback a message
        // releases with what sends it and how long the message takes.
        let mut parts: Vec<Part> = Vec::new();
        for (c, core) in cores.iter().enumerate() {
            // The threads more urgent than a pool on this CPU are stated
            // without it (#35, nros 241's ruling); the pool's own work is
            // never stated here.
            let beside;
            let mut beside_refused = None;
            let core = match beside_pool(core) {
                Ok(None) => core,
                Ok(Some((rest, pooled))) => {
                    let mut rows = self.rows.borrow_mut();
                    let mut messages = self.messages.borrow_mut();
                    for t in core
                        .threads
                        .iter()
                        .filter(|t| t.dispatch == Dispatch::Pooled)
                    {
                        for cb in &t.callbacks {
                            messages.remove(&cb.name);
                            if let Some((_, why)) = rows.get_mut(&cb.name)
                                && why.is_none()
                            {
                                *why = Some(format!(
                                    "{} is a multi-threaded executor, which is analysed by \
                                     standard analysis and not proved",
                                    t.name
                                ));
                            }
                        }
                    }
                    drop((rows, messages));
                    self.beside_pools.borrow_mut().push((cpus[c], pooled));
                    beside = rest;
                    &beside
                }
                // Refused once its rows are noted, below.
                Err(why) => {
                    beside_refused = Some(why);
                    core
                }
            };
            let stated = found.stated(core);
            // Each late-set timer the case can state (#220): its section and
            // the jitter it has besides, while its lateness stays below its
            // period. One that reaches it (a skipped tick) keeps the CPU from
            // a case, named.
            let sections = self.timers();
            let base_jitter = self.base_jitter.borrow().clone();
            let mut stateable: BTreeMap<String, certificate::SetLate> = BTreeMap::new();
            let late = core
                .threads
                .iter()
                .flat_map(|t| &t.callbacks)
                .filter(|cb| timed.late.contains_key(&cb.name))
                .find(|cb| {
                    let l = timed.late[&cb.name];
                    let fits = match (
                        sections.get(&cb.name),
                        base_jitter.get(&cb.name),
                        cb.releases.as_slice(),
                    ) {
                        // The checker computes the lateness again from the
                        // stated jitters of the more urgent work, where the
                        // engine may count a message's load by its sender's
                        // runs (P15) and find less: state it only where the
                        // checker's count fits too.
                        (Some(Fact::Known(s)), Some(&j0), [Release::Every(Fact::Known(a))]) => {
                            let checker = lateness_as_stated(&stated, &cb.name, *s, a.period);
                            (l < a.period
                                && checker.is_some_and(|c| a.jitter >= j0.saturating_add(c)))
                            .then_some(certificate::SetLate {
                                section: *s,
                                base_jitter: j0,
                            })
                        }
                        _ => None,
                    };
                    match fits {
                        Some(f) => {
                            stateable.insert(cb.name.clone(), f);
                            false
                        }
                        None => true,
                    }
                })
                .map(|cb| cb.name.as_str());
            // The callbacks a message releases, which `stated` gave a period
            // and a jitter.
            // And each callback several streams release, a message among them,
            // which the certificate states one task per stream in one queue
            // slot (`Analysis::split_streams`, ros-contract #235).
            let streamed = found.split_by_streams(&stated);
            let messages: Vec<&str> = stated
                .threads
                .iter()
                .zip(&core.threads)
                .flat_map(|(s, t)| s.callbacks.iter().zip(&t.callbacks))
                // A pool's message too, which the cores already state (#527).
                .filter(|(s, c)| {
                    s.releases != c.releases || fed.contains(&c.name) || streamed.contains(&c.name)
                })
                .map(|(_, c)| c.name.as_str())
                .collect();
            let changed = messages.first().copied();
            let stated_locks = cpus[c].and_then(|c| self.stated_locks.borrow().get(&c).cloned());
            self.note_rows(
                &stated,
                limited.contains(&c),
                &messages,
                late,
                stated_locks.as_ref(),
            );
            // A response counted run by run is below the window that a certificate
            // states. A window that is proved is kept.
            let shorter: BTreeSet<&str> = {
                let rows = self.rows.borrow();
                let proved = |name: &str| rows.get(name).is_some_and(|(_, why)| why.is_none());
                let v = found.verdicts[c].iter();
                v.filter(|v| found.shorter(v).is_some() && !proved(&v.callback))
                    .map(|v| v.callback.as_str())
                    .collect()
            };
            for name in &shorter {
                if let Some(m) = self.messages.borrow_mut().get_mut(*name) {
                    *m = Message::Unstated;
                }
            }
            // A pool that is not below every task keeps the CPU from a case,
            // charged there by standard analysis, which is not proved (#35).
            if let Some(why) = beside_refused {
                let mut rows = self.rows.borrow_mut();
                let mut messages = self.messages.borrow_mut();
                for cb in core.threads.iter().flat_map(|t| &t.callbacks) {
                    // Its message's releases are then not all that keeps it
                    // from a proof, and no case is written to claim it.
                    messages.remove(&cb.name);
                    if let Some((_, w)) = rows.get_mut(&cb.name)
                        && w.is_none()
                    {
                        *w = Some(why.clone());
                    }
                }
                continue;
            }
            let core = &stated;
            // The bounded verdicts as a case ros-contract's Lean checker reads: the
            // premises are the run's to keep, so stated false here.
            let producer = Producer {
                name: "play_launch check".into(),
                version: crate::producer::DEFAULT_VERSION.into(),
            };
            let premises = Premises {
                budgeted: false,
                suspends: false,
            };
            if late.is_some() {
                // Its releases are calculated, and no proof covers that yet.
                continue;
            }
            // The callbacks a stream tree bounds (#663): their claims are the
            // tree's, answered only in its format 21 copy, never in this
            // CPU's own lines, whose inequalities do not give them.
            // Those whose figure is the tree's leave this CPU's lines; every
            // member is claimed in the tree's copy at the tree's figure
            // (`tree_verdicts`), so a member whose own figure is lower does
            // not keep the tree from being shown.
            let lowered: BTreeSet<String> = found.verdicts[c]
                .iter()
                .filter(|v| {
                    v.shares
                        .iter()
                        .any(|s| s.name.starts_with(ros_launch_rt_engine::tree::TREE))
                })
                .map(|v| v.callback.clone())
                .collect();
            let tree_members: BTreeSet<String> = found.verdicts[c]
                .iter()
                .filter(|v| ros_launch_rt_engine::tree::is_member(v))
                .map(|v| v.callback.clone())
                .collect();
            let tree_verdicts = ros_launch_rt_engine::tree::tree_verdicts(&found.verdicts[c]);
            let mut made = certificate::case(
                core,
                &found.verdicts[c],
                &format!("cpu-{c}"),
                producer.clone(),
                premises,
            );
            // A callback that several timers release is stated one task per
            // timer, the tasks sharing one queue slot (`split_timers`), which
            // formats 5 and 13 accept (ros-contract #235). Its tasks are named
            // after the callback (`split_base`), and it is proved only where
            // every one of them is answered `bounded` (`Builder::answers`).
            let given = core;
            let split_core;
            let core = if let Err(certificate::Unfit::NotPeriodic(n)) = &made
                && (several_timers(core, n) || streamed.contains(n))
            {
                split_core = found.split_streams(core);
                made = certificate::case(
                    &split_core,
                    &found.verdicts[c],
                    &format!("cpu-{c}"),
                    producer.clone(),
                    premises,
                );
                &split_core
            } else {
                core
            };
            // A CPU the certificate refuses proves nothing on it, whatever
            // its rows said: an unknown load below a callback leaves that
            // callback's bound known, and no case to check it (#34). A host
            // term of several windows (#161) whose verdicts no one pair gives
            // is refused here too, since the proof's task is one pair.
            if let Err(unfit) = &made {
                let why = unfit_why(unfit);
                let mut rows = self.rows.borrow_mut();
                for cb in core.threads.iter().flat_map(|t| &t.callbacks) {
                    if let Some((_, w)) = rows.get_mut(&cb.name)
                        && w.is_none()
                    {
                        *w = Some(why.clone());
                    }
                }
            }
            if let Ok(mut case) = made {
                if !self.host.locks_stated()
                    && let Some(Ok(section)) = self.host.ceiling_lock()
                {
                    // Every thread is taken to need the lock; an interrupt
                    // handler and the kernel's server take none. `case` lists
                    // the callbacks, then the loads.
                    let callbacks = core.threads.iter().map(|t| t.callbacks.len()).sum();
                    let interrupts = self.host.interrupt_loads();
                    let takers: Vec<usize> = (0..callbacks)
                        .chain(
                            core.loads
                                .iter()
                                .enumerate()
                                .filter(|(_, l)| {
                                    l.name != FAIR_SERVER_NAME
                                        && !interrupts.iter().any(|i| i.name == l.name)
                                })
                                .map(|(i, _)| callbacks + i),
                        )
                        .collect();
                    case = case.with_ceiling_lock(section, &takers);
                    self.ceiling_lock.set(true);
                    self.lock_premises
                        .borrow_mut()
                        .extend([CEILING_LOCK_PREMISE, ASSUMED_FORM_PREMISE]);
                }
                if let Some(l) = stated_locks.as_ref().filter(|l| l.unproved.is_none()) {
                    // A thread takes a lock in any of its callbacks.
                    let of: Vec<&str> = core
                        .threads
                        .iter()
                        .flat_map(|t| t.callbacks.iter().map(|_| t.name.as_str()))
                        .collect();
                    let locks: Vec<Vec<(usize, Ns)>> = l
                        .locks
                        .iter()
                        .map(|lock| {
                            lock.takers
                                .iter()
                                .flat_map(|(name, section)| {
                                    of.iter()
                                        .enumerate()
                                        .filter(move |(_, t)| *t == name)
                                        .map(|(i, _)| (i, *section))
                                })
                                .collect()
                        })
                        .collect();
                    case = case.with_locks(l.plain, l.nested, &locks);
                    let mut premises = self.lock_premises.borrow_mut();
                    if l.plain {
                        premises.insert(PLAIN_LOCK_PREMISE);
                    } else {
                        self.ceiling_lock.set(true);
                        premises.extend([CEILING_LOCK_PREMISE, LISTED_CEILING_PREMISE]);
                    }
                }
                // Each late-set timer with its section (#220), format 5 on.
                if !stateable.is_empty() {
                    let names: Vec<&str> = core
                        .threads
                        .iter()
                        .flat_map(|t| &t.callbacks)
                        .map(|c| c.name.as_str())
                        .collect();
                    for (task, name) in case.facts.tasks.iter_mut().zip(&names) {
                        task.set_late = stateable.get(*name).cloned();
                    }
                    case.format = case.format.max(certificate::FORMAT_RELEASES);
                    case.r_ends.get_or_insert(certificate::REnds::Tail);
                    self.set_late.set(true);
                }
                if ranked_beside_equals(given) {
                    self.ranked_ties.set(true);
                    self.tie_callbacks(given);
                }
                // `case` lists the callbacks first, in order.
                let names: Vec<String> = core
                    .threads
                    .iter()
                    .flat_map(|t| &t.callbacks)
                    .map(|c| certificate::split_base(&c.name).to_string())
                    .collect();
                // The release each task stands for.
                let split_of: Vec<usize> = core
                    .threads
                    .iter()
                    .flat_map(|t| &t.callbacks)
                    .map(|c| certificate::split_index(&c.name))
                    .collect();
                let member = |cl: &certificate::Claim, set: &BTreeSet<String>| {
                    names.get(ix(cl.task)).is_some_and(|n| set.contains(n))
                };
                case.claims.retain(|cl| !member(cl, &lowered));
                let tree_claims: Vec<certificate::Claim> = if tree_members.is_empty() {
                    Vec::new()
                } else {
                    certificate::case(
                        core,
                        &tree_verdicts,
                        &format!("cpu-{c}"),
                        producer.clone(),
                        premises,
                    )
                    .map(|t| {
                        t.claims
                            .into_iter()
                            .filter(|cl| member(cl, &tree_members))
                            .collect()
                    })
                    .unwrap_or_default()
                };
                if changed.is_some() {
                    let mut messages = self.messages.borrow_mut();
                    for task in case.drop_unstated() {
                        if let Some(m) = names.get(task).and_then(|n| messages.get_mut(n)) {
                            *m = Message::Unstated;
                        }
                    }
                }
                let windows: Vec<certificate::Claim> = case
                    .claims
                    .iter()
                    .filter(|c| {
                        names
                            .get(ix(c.task))
                            .is_some_and(|n| shorter.contains(&**n))
                    })
                    .cloned()
                    .collect();
                case.claims.retain(|c| {
                    names
                        .get(ix(c.task))
                        .is_none_or(|n| !shorter.contains(&**n))
                });
                // #234, format 5: a callback a message releases is stated
                // with unproved releases. A claim above every such one is a
                // proof; the others go in a twin with the releases given, whose
                // answer checks their arithmetic only.
                let unproved: Vec<usize> = names
                    .iter()
                    .enumerate()
                    .filter(|(_, n)| messages.contains(&n.as_str()))
                    .map(|(i, _)| i)
                    .collect();
                // A callback released by one callback's messages, whose
                // delivery is known, may have its releases proved by a stream.
                let senders: Vec<(usize, String, Ns)> = unproved
                    .iter()
                    .filter_map(|&task| {
                        let cb = core_orig_callback(&cores[c], &names[task])?;
                        // A task per stream (`split_streams`) consumes its own
                        // release's stream, and only that one.
                        let one = match cb.releases.as_slice() {
                            [one] => Some(one),
                            several => several.get(split_of[task]),
                        };
                        match one {
                            Some(Release::After {
                                callback,
                                transit: Fact::Known(t),
                            }) => Some((task, callback.clone(), *t)),
                            _ => None,
                        }
                    })
                    .collect();
                let all = case.claims.clone();
                let (case, given) = case.split_releases(&unproved);
                if let Some(twin) = given {
                    self.cases.borrow_mut().push((twin, names.clone()));
                }
                parts.push(Part {
                    case,
                    all,
                    windows,
                    tree_claims,
                    names: names.clone(),
                    senders,
                    // A case is made only where each is known.
                    section: core
                        .blocking
                        .iter()
                        .filter_map(|b| match &b.longest {
                            Fact::Known(l) => Some(*l),
                            Fact::Missing(_) => None,
                        })
                        .sum(),
                });
            } else if let Err(
                certificate::Unfit::SeveralPairs(_) | certificate::Unfit::NotPeriodic(_),
            ) = &made
                && !tree_members.is_empty()
                && let split_core = certificate::split_timers(&certificate::split_pairs(core))
                && let Ok(split) = certificate::case(
                    &split_core,
                    &tree_verdicts,
                    &format!("cpu-{c}"),
                    producer.clone(),
                    premises,
                )
            {
                // A load of several windows that no one pair gives (#161),
                // or a callback several timers release: the CPU's own lines
                // are refused, but its stream tree is written with each
                // window a task of its own, which charges more than the
                // engine did, and each timer of such a callback a task of
                // its own in one queue slot (ros-contract #235); only the
                // members' claims are kept, and the tree answers them (#663).
                let names: Vec<String> = split_core
                    .threads
                    .iter()
                    .flat_map(|t| &t.callbacks)
                    .map(|c| c.name.clone())
                    .collect();
                self.tree_only(split, &names, &tree_members, &cores[c]);
            } else if changed.is_some() {
                // Several windows of a host term that no one task states.
                self.messages.borrow_mut().retain(|n, _| {
                    !core
                        .threads
                        .iter()
                        .any(|t| t.callbacks.iter().any(|c| &c.name == n))
                });
            }
        }
        // #658: a thread that runs by rank counts its less urgent callbacks
        // once, which beside another thread of its priority holds only because
        // its executor yields to that thread before each look. That is so
        // for every verdict of such a CPU, analysed as well as certified.
        for core in cores.iter().filter(|c| ranked_beside_equals(c)) {
            self.ranked_ties.set(true);
            self.tie_callbacks(core);
        }
        self.system_of(parts);
        *self.shares.borrow_mut() = self.shares_of(cpus, cores, found, &limited);
        let mut out: BTreeMap<String, (Option<u32>, Verdict)> = cpus
            .iter()
            .zip(&found.verdicts)
            .flat_map(|(cpu, v)| v.iter().map(|v| (v.callback.clone(), (*cpu, v.clone()))))
            .collect();
        // A timer's callback is timed from the timer's own time.
        for (name, (_, v)) in &mut out {
            let Some(late) = timed.late.get(name) else {
                let unproved = self
                    .rows
                    .borrow()
                    .get(name)
                    .is_none_or(|(_, why)| why.is_some());
                if let (true, Some(run)) = (unproved, found.shorter(v)) {
                    self.in_order.set(true);
                    v.shares = run.shares.clone();
                    match &mut v.outcome {
                        Outcome::Unbounded { known, .. } => *known = Some(run.end),
                        o => *o = Outcome::Bounded(run.end),
                    }
                }
                continue;
            };
            let known = match &v.outcome {
                Outcome::Bounded(x) => Some(*x),
                Outcome::Unbounded { known, .. } => *known,
                Outcome::Overloaded | Outcome::Unsettled => None,
            };
            let Some(x) = known else { continue };
            let ros_launch_rt_engine::End {
                end: x,
                shares,
                holds_late,
            } = timed.from_timer(v, x);
            v.shares = shares;
            match &mut v.outcome {
                Outcome::Bounded(b) => *b = x,
                Outcome::Unbounded { known, .. } => *known = Some(x),
                Outcome::Overloaded | Outcome::Unsettled => {}
            }
            if !holds_late {
                v.shares.push(Share {
                    name: "a timer set late by more urgent work".into(),
                    times: 1,
                    total: *late,
                });
            }
        }
        let pinned: BTreeSet<u32> = cpus.iter().flatten().copied().collect();
        // A pool on several CPUs is bounded serialised onto one CPU, by
        // standard analysis: never proved.
        for (pool, verdicts) in self
            .pools
            .borrow()
            .iter()
            .map(|(_, t)| t)
            .zip(&pool_verdicts)
        {
            let pinned = self.pinned_pool(&pool.name);
            let mut rows = self.rows.borrow_mut();
            for v in verdicts {
                let why = if pinned {
                    format!(
                        "{} is a multi-threaded executor whose workers are pinned one per CPU, \
                         bounded by standard analysis, which is not proved",
                        pool.name
                    )
                } else {
                    format!(
                        "{} is a multi-threaded executor on several CPUs, bounded serialised \
                         onto one by standard analysis, which is not proved",
                        pool.name
                    )
                };
                rows.insert(v.callback.clone(), ("R8", Some(why)));
            }
        }
        out.extend(
            pool_verdicts
                .into_iter()
                .flatten()
                .map(|v| (v.callback.clone(), (None, v))),
        );
        out.extend(
            self.solve_clusters(&pinned, cores, &out)
                .into_iter()
                .map(|(name, v)| (name, (None, v))),
        );
        *self.before_wake.borrow_mut() = out
            .iter()
            .filter_map(|(n, (_, v))| match v.outcome {
                Outcome::Bounded(x) => Some((n.clone(), x)),
                _ => None,
            })
            .collect();
        // Each job also waits for its own thread to be woken.
        if let Some(l) = self.latency() {
            for (_, v) in out.values_mut() {
                v.outcome = match std::mem::replace(&mut v.outcome, Outcome::Overloaded) {
                    Outcome::Bounded(x) => Outcome::Bounded(x.saturating_add(l)),
                    Outcome::Unbounded { missing, known } => Outcome::Unbounded {
                        missing,
                        known: known.map(|x| x.saturating_add(l)),
                    },
                    none @ (Outcome::Overloaded | Outcome::Unsettled) => none,
                };
                v.shares.push(Share {
                    name: self.host.release_latency_name(),
                    times: 1,
                    total: l,
                });
            }
        }
        // A reservation's response holds its own wake-up, which can also
        // make it wait for a budget.
        out.extend(
            self.solve_reserved()
                .into_iter()
                .map(|(name, v)| (name, (None, v))),
        );
        out
    }
}

/// The softirq vectors, by number, as `include/linux/interrupt.h` names
/// them (lower case, as a stated source's name may spell them).
const SOFTIRQ_NAMES: [&str; 10] = [
    "hi", "timer", "net_tx", "net_rx", "block", "irq_poll", "tasklet", "sched", "hrtimer", "rcu",
];

/// Whether a stated interrupt source's name names the source a run saw
/// (#653): `irq 42`, `eth0 (irq 42)` or `irq/42` names hard interrupt or
/// handler thread 42; a softirq vector's name (`net_rx`) names that softirq;
/// `ksoftirqd` and `ktimers` name those threads. Any other name names none.
fn names_source(name: &str, kind: &str, number: Option<u32>) -> bool {
    let lower = name.to_lowercase();
    let words: Vec<&str> = lower
        .split(|c: char| !(c.is_ascii_alphanumeric() || c == '_'))
        .filter(|w| !w.is_empty())
        .collect();
    match (kind, number) {
        ("hard" | "thread", Some(n)) => {
            let n = n.to_string();
            words.windows(2).any(|w| w[0] == "irq" && w[1] == n)
        }
        ("soft", Some(v)) => SOFTIRQ_NAMES
            .get(v as usize)
            .is_some_and(|s| words.contains(s)),
        ("ksoftirqd" | "ktimers", _) => words.contains(&kind),
        _ => false,
    }
}

/// How a run's interrupt time on cluster `set` refutes the sources its case
/// states, or why it is unknown (#653). Each source seen is held to the
/// cost of the stated source whose name names it, else to the largest
/// stated cost. Each CPU's busiest two adjacent bins are held to what the
/// stated sources charge over one bin: any one-bin window lies in two
/// adjacent bins, so this can read a run as past its sources when every
/// window kept them, never the reverse.
fn judge_interrupts(
    q: &RunPremise,
    facts: &certificate::ClusterFacts,
    set: &[u32],
    clock: HostClock,
) -> Vec<String> {
    let Some(i) = q.interrupts.as_ref().filter(|_| q.complete == Some(true)) else {
        return vec![format!(
            "{CLUSTER_INTERRUPTS_PREMISE} is incomplete, so unknown: {}",
            q.detail
        )];
    };
    let stated: &[ros_launch_manifest_cert::format::IrqSource] =
        facts.cluster.irq.as_deref().unwrap_or_default();
    // A run is judged by what is stated, not by what it can take on the clock.
    let cost = |s: &ros_launch_manifest_cert::format::IrqSource| clock.cpu_stated(s.cost);
    let largest = stated.iter().map(cost).max().unwrap_or(0);
    let mut why = Vec::new();
    for s in &i.sources {
        let seen = match s.number {
            Some(n) => format!("{} {n}", s.kind),
            None => s.kind.clone(),
        };
        let (limit, of) = match stated
            .iter()
            .find(|t| names_source(&t.name, &s.kind, s.number))
        {
            Some(t) => (
                cost(t),
                format!("the cost of its stated source '{}'", t.name),
            ),
            None => (largest, "the largest stated source's cost".to_string()),
        };
        if s.longest_ns > limit {
            why.push(format!(
                "{seen} ran {:.3} ms at once, past {of}, {:.3} ms",
                s.longest_ns as f64 / MS,
                limit as f64 / MS
            ));
        }
    }
    let w = i.bin_ns;
    let charge: Ns = stated
        .iter()
        .filter(|s| s.period > 0)
        .map(|s| {
            let n = (w + s.jitter).div_ceil(s.period);
            n.saturating_mul(cost(s))
        })
        .sum();
    for c in i.cpus.iter().filter(|c| set.contains(&c.cpu)) {
        if c.busiest_pair_ns > charge {
            why.push(format!(
                "CPU {} spent {:.3} ms in interrupts in its busiest two adjacent {} ms bins, \
                 past the {:.3} ms its stated sources charge over {} ms (two bins can hold more \
                 than one window, so this can be past where every window kept them, never the \
                 reverse)",
                c.cpu,
                c.busiest_pair_ns as f64 / MS,
                w / 1_000_000,
                charge as f64 / MS,
                w / 1_000_000
            ));
        }
    }
    why
}

/// The longest stall #407 measured: a ready thread on a cluster left behind
/// a more urgent one for up to about 1 ms, on a loaded PREEMPT_RT host.
const STALL_407: Ns = 1_000_000;

/// What a dispatch lag below #407's stall does not cover (#653): until a
/// run under that load shape measures it, or `check --against` reads a run
/// that shows no longer lag, a smaller Δ is an assumption that real
/// hardware has beaten.
fn stall_note(lag: Ns) -> String {
    if lag >= STALL_407 {
        return String::new();
    }
    "; #407 measured rare stalls of about 1 ms on a loaded PREEMPT_RT host, which a smaller \
     lag does not cover"
        .into()
}

/// Why a system has no restated one (#206), naming its callbacks.
fn refusal_why(e: &joint::Refusal, names: &[Vec<String>]) -> String {
    let name = |e: &certificate::End| names[ix(e.case)][ix(e.task)].clone();
    match e {
        joint::Refusal::Cycle(circle) => format!(
            "{} release each other in a circle, with no timer in it",
            circle.iter().map(name).collect::<Vec<_>>().join(", ")
        ),
        joint::Refusal::NoBound(e) => format!(
            "{}, whose messages release another callback, has no bound at the jitters its own \
             claims ask for",
            name(e)
        ),
        joint::Refusal::TimerSkips(e) => format!(
            "the timer of {} can be set late by a period or more at the jitters its own claims \
             ask for",
            name(e)
        ),
        joint::Refusal::NotSettled(n) => {
            format!("the jitters its own claims ask for still grow after {n} rounds")
        }
        joint::Refusal::NoStream => "every message's sender runs at or below a callback whose \
                                     releases nothing proves"
            .into(),
    }
}

/// Why the certificate refuses a CPU, for a row's reason.
fn unfit_why(u: &ros_launch_rt_engine::certificate::Unfit) -> String {
    use ros_launch_rt_engine::certificate::Unfit;
    match u {
        Unfit::Missing(m) => format!(
            "nothing on this CPU is certified while a fact of it is missing ({m}), since a \
             certificate states every task and load of the CPU"
        ),
        Unfit::NotPeriodic(c) => {
            format!("{c} is released with no period and jitter the certificate can state")
        }
        Unfit::SeveralPairs(l) => format!(
            "{l} is charged the least of several windows, and no one of them gives the same \
             bound, while the proof's task is one"
        ),
        Unfit::Pooled(t) => format!(
            "{t} is a multi-threaded executor, which is analysed by standard analysis and not \
             proved"
        ),
        Unfit::Tail => "below a pool, a level of this CPU would not be below the pool's \
                        charge (format 14)"
            .to_string(),
    }
}

/// #572, as ros-contract's owner ruled: rclcpp's MultiThreadedExecutor can
/// pass over, for ever, a callback whose own mutually exclusive group holds
/// two or more callbacks (Teper et al., TCAD 2024). Such a callback has no
/// bound, and neither has one its messages release, directly or through
/// others. Its work, when it runs, is still charged to the others as
/// interference, so they keep their bounds. Each such path is NOT BOUNDED,
/// naming the callbacks that can starve, with its figure kept as known. A
/// pool's callback that keeps a bound says what that assumes.
fn withhold_pool_bounds(builder: &Builder<'_>, out: &mut Responses) {
    let in_pool = builder.in_pool.borrow();
    if in_pool.is_empty() {
        return;
    }
    let starvable = builder.starvable.borrow();
    let fair = builder.fair_pool.borrow();
    let released_by = builder.released_by.borrow();
    // Each callback, with the starvable callbacks its release rests on.
    let mut roots: BTreeMap<String, BTreeSet<String>> = starvable
        .keys()
        .map(|c| (c.clone(), BTreeSet::from([c.clone()])))
        .collect();
    loop {
        let mut changed = false;
        for (c, by) in released_by.iter() {
            let from: BTreeSet<String> = by
                .iter()
                .filter_map(|p| roots.get(p))
                .flatten()
                .cloned()
                .collect();
            let mine = roots.entry(c.clone()).or_default();
            let before = mine.len();
            mine.extend(from);
            changed |= mine.len() != before;
        }
        if !changed {
            break;
        }
    }
    for p in &mut out.paths {
        let rests: BTreeSet<&String> = p
            .callbacks
            .iter()
            .filter_map(|c| roots.get(c))
            .flatten()
            .collect();
        if rests.is_empty() {
            if let Kind::Bounded { why, .. } = &mut p.kind {
                if p.callbacks.iter().any(|c| fair.contains(c)) {
                    why.push_str(&format!("; {FAIR_POOL}"));
                } else if p.callbacks.iter().any(|c| in_pool.contains(c)) {
                    why.push_str(&format!("; {POOL_ASSUMPTION}"));
                }
            }
            continue;
        }
        let why: Vec<String> = rests
            .iter()
            .map(|r| work_conserving(r, &starvable[*r]))
            .collect();
        p.outcome = match std::mem::replace(&mut p.outcome, Outcome::Overloaded) {
            Outcome::Bounded(x) => Outcome::Unbounded {
                missing: why,
                known: Some(x),
            },
            Outcome::Unbounded { mut missing, known } => {
                for w in why {
                    if !missing.contains(&w) {
                        missing.push(w);
                    }
                }
                Outcome::Unbounded { missing, known }
            }
            other => other,
        };
        p.kind = Kind::NotBounded;
        p.message = None;
    }
}

/// A CPU's core without the less urgent pools on it, for its case (#35),
/// with the names of what was left out: `Ok(None)` where no pool is on it.
///
/// nros 241's ruling on play_launch #35 (2027-01-02): a format 1 case may
/// leave out a less urgent pool, pinned or not, as it leaves out any less
/// urgent thread, where
/// 1. every worker is strictly less urgent than every task of the case, so
///    nothing raises a worker above them. A lock a worker shares with a task
///    is charged by its protocol, as for any thread: the core's lock
///    blocking was judged with the pool among the CPU's takers
///    (`Host::locks_on`), and a lock a pool free on several CPUs takes here
///    names it as a taker on no CPU, which leaves the blocking missing;
/// 2. the pool's ready-set lock and wake-up handshake, userspace sections
///    preemptible under `SCHED_FIFO`, are not charged: the core's blocking
///    is the host's and the lock protocol's, never a pool section (which
///    only the pool's own serialised core charges, `pool::serialized`);
/// 3. the reschedule interrupts its wake-ups send here are per-CPU
///    interrupt sources, the interrupts rule's, not folded into blocking.
///
/// `Err` names what keeps the CPU from a case: a task at or below a pool.
pub(crate) fn beside_pool(core: &Core) -> Result<Option<(Core, Vec<String>)>, String> {
    let pooled = |t: &Thread| t.dispatch == Dispatch::Pooled;
    let work = |l: &Load| l.name.contains(pool::WORK);
    // Each pool item with its priority.
    let pools: Vec<(&str, i32)> = core
        .threads
        .iter()
        .filter(|t| pooled(t))
        .map(|t| (t.name.as_str(), t.priority))
        .chain(
            core.loads
                .iter()
                .filter(|l| work(l))
                .map(|l| (l.name.as_str(), l.above.unwrap_or(i32::MAX))),
        )
        .collect();
    let Some(&(top, urgent)) = pools.iter().max_by_key(|(_, p)| *p) else {
        return Ok(None);
    };
    let rest: Vec<&Thread> = core.threads.iter().filter(|t| !pooled(t)).collect();
    if rest.is_empty() {
        return Err(format!(
            "{top} is a multi-threaded executor, which is analysed by standard analysis and \
             not proved, and nothing on this CPU is more urgent than it"
        ));
    }
    if let Some(t) = rest.iter().find(|t| t.priority <= urgent) {
        return Err(format!(
            "{top} is charged on this CPU by standard analysis, which is not proved: it runs at \
             priority {urgent}, and {} at priority {} is not more urgent than it",
            t.name, t.priority
        ));
    }
    let mut out = core.clone();
    out.threads.retain(|t| !pooled(t));
    out.loads.retain(|l| !work(l));
    Ok(Some((
        out,
        pools.iter().map(|(n, _)| n.to_string()).collect(),
    )))
}

/// What a pool's bound assumes where no callback of it can starve (#572).
pub(crate) const POOL_ASSUMPTION: &str = "assuming the stock MultiThreadedExecutor is \
     work-conserving where no mutually exclusive group holds two or more callbacks (Teper et al. \
     2024)";

/// How [`work_conserving`] begins.
pub(crate) const WORK_CONSERVING: &str = "that rclcpp's MultiThreadedExecutor does not starve ";

/// Why a callback that can be starved, or one it releases, has no bound
/// (#572).
pub(crate) fn work_conserving(callback: &str, why: &str) -> String {
    format!(
        "{WORK_CONSERVING}{callback}: {why}, and it can pass over a callback of such a group \
         indefinitely (Teper et al., IEEE TCAD 2024; #572)"
    )
}

/// The longest window a pool case's bound is looked for in: 10 s.
const POOL_HORIZON_NS: Ns = 10_000_000_000;

/// The least `R > 0` with `D(R) + I(R) + (3 N(R) + 1) wake <= R`, the
/// check a pool case asks of its claim (ros-contract's `Rta.Pool.poolCheck`):
/// `D` the jobs' releases in the window times their cost and hand-off, `N`
/// their count, `I` the `above` entries' charge. An `equal` entry is charged
/// `eta(T, J + R_e - C, L) C`, which bounds the checker's `within`; a burst
/// is one release more per unit. `None` past the horizon.
fn pool_window(jobs: &[PoolJob], above: &[PoolAbove], handoff: Ns, wake: Ns) -> Option<Ns> {
    let eta = |t: Ns, j: Ns, l: Ns| l.saturating_add(j).div_ceil(t.max(1));
    let at = |l: Ns| -> Ns {
        let n: Ns = jobs.iter().map(|j| eta(j.period, j.jitter, l)).sum();
        let d: Ns = jobs
            .iter()
            .map(|j| eta(j.period, j.jitter, l).saturating_mul(j.cost + handoff))
            .sum();
        let i: Ns = above
            .iter()
            .map(|a| {
                let j = match a.r {
                    Some(r) => a.jitter.saturating_add(r.saturating_sub(a.cost)),
                    None => a.jitter,
                };
                eta(a.period, j, l).saturating_mul(a.cost)
            })
            .sum();
        d.saturating_add(i)
            .saturating_add((3 * n + 1).saturating_mul(wake))
    };
    let mut r: Ns = jobs.iter().map(|j| j.cost + handoff).max()?.max(1);
    while r <= POOL_HORIZON_NS {
        let next = at(r);
        if next <= r {
            return Some(r);
        }
        r = next;
    }
    None
}

/// Records `answer` for callback `n` unless one of its other tasks
/// (`split_timers`, `Analysis::split_streams`) was answered otherwise than
/// `bounded`: a callback stated as several tasks is answered by the least
/// of them.
fn keep_least<'a>(answers: &mut BTreeMap<&'a str, String>, n: &'a str, answer: String) {
    if answers.get(n).is_none_or(|a| a == "bounded") {
        answers.insert(n, answer);
    }
}

/// Whether callback `name` of `core` is released by several timers and
/// nothing else: [`certificate::split_timers`] states it.
fn several_timers(core: &Core, name: &str) -> bool {
    core.threads
        .iter()
        .flat_map(|t| &t.callbacks)
        .find(|c| c.name == name)
        .is_some_and(|c| {
            c.releases.len() > 1
                && c.releases
                    .iter()
                    .all(|r| matches!(r, Release::Every(Fact::Known(_))))
        })
}

/// Whether `core` has a thread that runs by rank, with callbacks of more
/// than one rank, beside another thread of its priority: the shape whose
/// verdicts rest on [`RANKED_TIE_PREMISE`] (#234, #658).
fn ranked_beside_equals(core: &Core) -> bool {
    core.threads.iter().any(|t| {
        t.dispatch == Dispatch::Ranked
            && t.callbacks.iter().any(|c| c.rank != t.callbacks[0].rank)
            && core
                .threads
                .iter()
                .any(|o| o.name != t.name && o.priority == t.priority)
    })
}

/// What a thread that runs by rank beside threads of its priority rests on
/// (#234, #658): its executor yields before each look, so a ready thread of
/// its priority runs before its next callback. The analysis then counts the
/// thread's less urgent callbacks once, and a case states one-callback
/// threads of that priority ranked ahead of it.
pub(crate) const RANKED_TIE_PREMISE: &str = "a thread that runs its callbacks by rank beside \
     threads of its priority counts its less urgent callbacks once, and a case states a thread \
     of that priority that runs one callback ranked ahead of it, or, where one runs several, \
     every callback of that priority at one rank: play_launch_container's \
     RankedExecutor yields before each look under SCHED_FIFO, which a ready thread of that \
     priority on its CPU then runs before its next callback (pinned by play_launch_container \
     test_ranked_executor Ranked.it_yields_to_its_equals_before_each_look; a SCHED_RR tie is not \
     stated, and none under SCHED_DEADLINE, where it does not yield)";

/// How late `timer`'s executor can set it as ros-contract's checker computes
/// it (#220): its read-to-sleep `section`, plus every more urgent callback
/// and load on its CPU counted by its stated period and jitter, to a fixed
/// point. `None` where a fact is not known or it reaches `period`.
fn lateness_as_stated(core: &Core, timer: &str, section: Ns, period: Ns) -> Option<Ns> {
    let mine = core
        .threads
        .iter()
        .find(|t| t.callbacks.iter().any(|c| c.name == timer))?
        .priority;
    let mut urgent: Vec<(Ns, Ns, Ns)> = Vec::new();
    for t in core.threads.iter().filter(|t| t.priority > mine) {
        for cb in &t.callbacks {
            let Fact::Known(cost) = cb.cost else {
                return None;
            };
            for r in &cb.releases {
                let Release::Every(Fact::Known(a)) = r else {
                    return None;
                };
                urgent.push((cost.saturating_add(cb.tail), a.period, a.jitter));
            }
        }
    }
    for l in &core.loads {
        if l.above.is_some_and(|p| p < mine) {
            continue;
        }
        let Fact::Known((cost, a)) = &l.work else {
            return None;
        };
        urgent.push((*cost, a.period, a.jitter));
    }
    let mut x = section;
    loop {
        let next = urgent.iter().fold(section, |sum, &(c, t, j)| {
            sum.saturating_add(x.saturating_add(j).div_ceil(t.max(1)).saturating_mul(c))
        });
        if next >= period {
            return None;
        }
        if next == x {
            return Some(x);
        }
        x = next;
    }
}

/// What a timer set late rests on, where its case states it (ros-contract
/// #220, `set_late`): the checker computes the lateness again from the
/// section and the more urgent tasks, and refuses a jitter below it.
pub(crate) const SET_LATE_PREMISE: &str = "a timer its executor can set late is stated with its \
     read-to-sleep section (`sleep_setup`): the executor arms the next release after a section \
     of at most that, at the timer's priority, preempted only by more urgent work (ros-contract \
     #220)";

/// The test a pool case's `pinned_by` names (#572): CI replays the traces of
/// the pinned play_launch_container's `test_fair_dispatch` against the
/// rule's model, on each distribution it builds (`just test-cpp`).
pub(crate) const PINNED_BY_TEST: &str =
    "play_launch rt-engine dispatch_replay over play_launch_container test_fair_dispatch";

/// What ros-contract's checker said of a pool case (format 11).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PoolVerdict {
    /// Every job within `r` of its release, on the stated dispatch,
    /// premises and streams.
    Certified { r: Ns },
    /// The arithmetic does not show the bound.
    NotShown,
    /// Something the case states is not one the check analyses.
    Unknown(String),
}

/// What a certified pool case takes on trust (format 11's `assumed`).
pub(crate) const POOL_CASE_ASSUMES: &str = "ASSUMED: its dispatch as play_launch_container's \
     test_fair_dispatch pins it, the plan's SCHED_FIFO, fixed set and no throttling, which the \
     run's schedule audit reads back, its set confined (no device interrupt can run on two or \
     more of its CPUs), stated where no run was given with --against and probed where one was \
     (play_launch's pool_confined), and the releases its messages state";

/// What a pinned pool's bound rests on (#572): its executor's dispatch,
/// pinned as work-conserving by a test, which is no proof of the bound.
pub(crate) const FAIR_POOL: &str = "on play_launch_container's dispatch, which passes over no \
     callback of a free mutually exclusive group (rclcpp#2702's rule, pinned as work-conserving \
     by its test_fair_dispatch; ros-contract #172)";

fn no_cpu(executor: &str) -> String {
    format!(
        "one CPU for {executor}: `core` in the platform file. It may run on any, and so delay \
         every thread"
    )
}

/// What is missing where a callback of `node` waits for client `ep`'s answer.
fn wait_of(node: &str, ep: &str) -> String {
    format!(
        "how long {node} waits for the answer of `cli.{ep}`: its contract says `call: \
         blocking`, and a wait inside a callback is not analysed"
    )
}

/// `graph` with what a contract states in real time as `clock` can have it: a
/// link its longest, an arrival its closest spacing, a best case its least.
/// Limits stay as stated ([`PathResponse::limit_ms`]), and so does what a node
/// times itself: a timer's period and jitter, a subscription's `max_outage`.
fn on_clock(graph: &GlobalDataflowGraph, clock: HostClock) -> GlobalDataflowGraph {
    let mut g = graph.clone();
    if clock.drift.is_none() {
        return g;
    }
    let longest = |ns| clock.longest(ns);
    for e in &mut g.edges {
        e.max_transport_ms = e.max_transport_ms.map(|ms| clock.longest_ms(ms));
    }
    for n in g.nodes.values_mut() {
        for p in n.paths.values_mut() {
            HostClock::bound(&mut p.min_latency, |ns| clock.least(ns));
        }
        for e in n.clients.values_mut().chain(n.subscribers.values_mut()) {
            HostClock::bound(&mut e.max_transport, longest);
            if let Some(c) = &mut e.arrival_curve {
                c.rate_hz = clock.most_hz(c.rate_hz);
            }
        }
        for s in n.servers.values_mut() {
            if let Some(d) = &mut s.min_interarrival {
                HostClock::duration(d, |ns| clock.least(ns));
            }
        }
    }
    // Read only for how long a read waits for its reader's next release.
    for hz in g.topic_rate_hz.values_mut() {
        *hz = clock.least_hz(*hz);
    }
    g
}

/// The longest a message from `from` takes to `to`, and what is missing for
/// that to be a bound.
fn transport(
    graph: &GlobalDataflowGraph,
    from: &str,
    to: &str,
    topic: Option<&str>,
) -> (f64, Option<String>) {
    let mut longest = 0.0;
    let mut unstated = None;
    for e in &graph.edges {
        if e.from != from || e.to != to || topic.is_some_and(|t| t != e.topic) {
            continue;
        }
        match e.max_transport_ms {
            Some(ms) => longest = f64::max(longest, ms),
            None => {
                unstated = Some(format!(
                    "how long {} takes from {from} to {to}: a link's `max_transport`",
                    e.topic
                ));
            }
        }
    }
    (longest, unstated)
}

/// The callbacks the contract states for `node`: one per timer path, and one
/// per subscription whether or not a path is triggered by it.
fn released(graph: &GlobalDataflowGraph, node: &str) -> Vec<Released> {
    let mut out: Vec<Released> = Vec::new();
    let Some(n) = graph.nodes.get(node) else {
        return out;
    };
    for (name, decl) in &n.paths {
        let mut push = |callback: String, by: By| match out.iter_mut().find(|c| c.name == callback)
        {
            Some(c) => c.paths.push(name.clone()),
            None => out.push(Released {
                name: callback,
                by,
                paths: vec![name.clone()],
            }),
        };
        match decl.effective_trigger() {
            EffectiveTrigger::Timer { rate_hz } if rate_hz > 0.0 => {
                let jitter = decl.timer_jitter().and_then(|j| j.ms()).unwrap_or(0.0);
                push(
                    name.clone(),
                    By::Timer(Arrival {
                        period: callback_ranks::period_ns(rate_hz),
                        jitter: up(jitter),
                    }),
                );
            }
            EffectiveTrigger::Input(endpoints) => {
                for e in endpoints {
                    push(e.clone(), By::Topic(e));
                }
            }
            // At start-up, before the system is judged.
            EffectiveTrigger::Once => {}
            _ => push(
                name.clone(),
                By::Unknown(format!(
                    "how often {node}/{name} runs: its trigger states no rate"
                )),
            ),
        }
    }
    for e in n.subscribers.keys() {
        if !out.iter().any(|c| matches!(&c.by, By::Topic(t) if t == e)) {
            out.push(Released {
                name: e.clone(),
                by: By::Topic(e.clone()),
                paths: vec![],
            });
        }
    }
    out
}

/// The response times of every path that a real-time thread runs, and of the event
/// chains. Empty when the plan has none or is not for Linux. `ranks`
/// is the order in which play_launch's containers run their callbacks.
pub fn responses(
    index: &ManifestIndex,
    plan: &DerivedSchedPlan,
    costs: &Costs,
    host: &Host,
    containers: &Containers,
    ranks: &CallbackRanks,
) -> Responses {
    let graph = build_global_graph(index);
    let of = |index: &ManifestIndex, graph: &GlobalDataflowGraph| {
        let (plan, target) = (&plan.plan, &plan.target);
        responses_of(index, graph, plan, target, costs, host, containers, ranks)
    };
    let mut out = of(index, &graph);
    let (index, graph, unstated) = as_if_waiting(index, graph);
    if !unstated.is_empty() && !out.paths.is_empty() {
        out.name_unstated_calls(&of(&index, &graph), &unstated);
    }
    out
}

/// The same contracts with every client that states no `call` made to wait,
/// and what is then missing for each, with the client's name.
fn as_if_waiting(
    index: &ManifestIndex,
    mut graph: GlobalDataflowGraph,
) -> (ManifestIndex, GlobalDataflowGraph, BTreeMap<String, String>) {
    let mut index = index.clone();
    let mut unstated = BTreeMap::new();
    let mut note = |node: &str, ep: &str| {
        unstated.insert(wait_of(node, ep), format!("{node}/cli.{ep}"));
    };
    for (fqn, n) in &mut graph.nodes {
        for (ep, c) in n.clients.iter_mut().filter(|(_, c)| c.call.is_none()) {
            c.call = Some(CallMode::Blocking);
            note(fqn, ep);
        }
    }
    for action in index.actions.values_mut() {
        for client in &action.clients {
            if let Some((node, ep)) = client.rsplit_once('/')
                && !action.client_calls.contains_key(client)
            {
                action
                    .client_calls
                    .insert(client.clone(), CallMode::Blocking);
                note(node, ep);
            }
        }
    }
    (index, graph, unstated)
}

/// The same for a plan that is still a candidate (`sched_search`).
#[allow(clippy::too_many_arguments)]
pub(super) fn responses_of(
    index: &ManifestIndex,
    graph: &GlobalDataflowGraph,
    plan: &ResolvedTaskTable,
    target: &str,
    costs: &Costs,
    host: &Host,
    containers: &Containers,
    ranks: &CallbackRanks,
) -> Responses {
    if !matches!(target, "posix" | "native") || real_time(plan).is_empty() {
        return Responses::default();
    }
    // All below is in the host's clock (#680): what is stated in another time
    // is converted here. `host` stays as stated, for what a run is judged by.
    let clock = HostClock::of(index);
    let on_host = host.on_clock(clock);
    let graph = &on_clock(graph, clock);
    let builder = Builder::new(graph, index, plan, costs, &on_host, containers, ranks);
    let verdicts = builder.solve();
    let mut out = Responses {
        lock_longest: host.lock_longest().map(|(ns, _)| ns),
        clock,
        run_facts: host.run_facts(),
        ..Responses::default()
    };
    for (&node, callbacks) in &builder.callbacks {
        let Some(place) = builder.place(node) else {
            continue;
        };
        for (path, decl) in graph.nodes.get(node).iter().flat_map(|n| &n.paths) {
            // A path that several messages release takes as long as the slowest.
            let slowest = callbacks
                .iter()
                .filter(|c| c.paths.contains(path))
                .filter_map(|c| verdicts.get(&format!("{node}/{}", c.name)))
                .max_by_key(|(_, v)| match &v.outcome {
                    Outcome::Bounded(x) => (0, *x),
                    Outcome::Unbounded { known, .. } => (1, known.unwrap_or(Ns::MAX)),
                    Outcome::Overloaded | Outcome::Unsettled => (2, 0),
                });
            let Some((cpu, v)) = slowest else {
                continue;
            };
            // The soonest any of them can end.
            let best = callbacks
                .iter()
                .filter(|c| c.paths.contains(path))
                .filter_map(|c| verdicts.get(&format!("{node}/{}", c.name)))
                .map(|(_, v)| v.best)
                .min()
                .unwrap_or(0);
            let kind = match &v.outcome {
                Outcome::Bounded(_) if place.reserved => Kind::Bounded {
                    row: "R6",
                    why: "a reservation is a budget, outside the proof; its partition passes \
                          a density test"
                        .into(),
                },
                // No callback free on several CPUs is bounded: every cluster
                // verdict misses `cluster::NOT_PLACED` (#407), so R7 has no arm
                // here (#488). One that were bounded would find no row and read
                // "-", never proved.
                Outcome::Bounded(_) => {
                    let rows = builder.rows.borrow();
                    let mine: Vec<&(&'static str, Option<String>)> = callbacks
                        .iter()
                        .filter(|c| c.paths.contains(path))
                        .filter_map(|c| rows.get(&format!("{node}/{}", c.name)))
                        .collect();
                    match mine
                        .iter()
                        .find_map(|(row, why)| Some((*row, why.clone()?)))
                    {
                        Some((row, why)) => Kind::Bounded { row, why },
                        None => match mine.first() {
                            Some((row, None)) => Kind::Proved { row },
                            _ => Kind::Bounded {
                                row: "-",
                                why: "no row of the realization map names it".into(),
                            },
                        },
                    }
                }
                _ => Kind::NotBounded,
            };
            let names: Vec<String> = callbacks
                .iter()
                .filter(|c| c.paths.contains(path))
                .map(|c| format!("{node}/{}", c.name))
                .collect();
            let of_message = {
                let messages = builder.messages.borrow();
                let mine: Option<Vec<Message>> =
                    names.iter().map(|n| messages.get(n).copied()).collect();
                mine.filter(|m| !m.is_empty() && matches!(kind, Kind::Bounded { .. }))
                    .map(|m| {
                        if m.contains(&Message::Unstated) {
                            Message::Unstated
                        } else {
                            Message::Claimed
                        }
                    })
            };
            let depends_on = builder.depends_on(node);
            out.paths.push(PathResponse {
                terms: host.stated_terms(),
                cluster: Vec::new(),
                depends_on,
                callbacks: names,
                lean: false,
                rests_on_ties: false,
                message: of_message,
                restated: None,
                by_tree: None,
                assumes: Vec::new(),
                node: node.to_string(),
                path: path.clone(),
                cpu: *cpu,
                priority: place.task.priority.level().unwrap_or(0),
                max_latency_ms: decl.max_latency.as_ref().and_then(|b| b.ms()),
                clock,
                outcome: v.outcome.clone(),
                shares: v.shares.clone(),
                best,
                max_jitter_ms: decl.max_jitter.as_ref().and_then(|b| b.ms()),
                kind,
            });
        }
    }
    withhold_pool_bounds(&builder, &mut out);
    if builder
        .callbacks
        .keys()
        .any(|n| graph.nodes.get(*n).is_some_and(|g| !g.clients.is_empty()))
    {
        out.premises.insert(CLIENT_RESPONSE_PREMISE.to_string());
    }
    // K58: a release resting on an arrival curve holds from the allowance's
    // end on, where the target states one.
    if let Some(a) = index.discovery_allowance_ms
        && builder.callbacks.keys().any(|n| {
            graph.nodes.get(*n).is_some_and(|g| {
                g.subscribers
                    .values()
                    .any(|s| s.arrival_curve.as_ref().is_some_and(|c| c.rate_hz > 0.0))
            })
        })
    {
        out.premises.insert(arrival_allowance_premise(a));
    }
    out.chains = chains(index, graph, &out.paths, clock);
    out.queue_depths = builder
        .callbacks
        .keys()
        .filter_map(|&node| Some((node, graph.nodes.get(node)?)))
        .flat_map(|(node, n)| {
            n.subscribers.iter().map(move |(ep, props)| {
                let qos = graph.sub_qos(node, ep, props.qos.as_ref());
                let own = props.qos.as_ref().is_some_and(|q| q.depth.is_some());
                let topic = graph
                    .topic_sub_endpoints
                    .iter()
                    .find(|(_, subs)| !own && subs.iter().any(|(n, e, _)| n == node && e == ep));
                let at = match topic {
                    Some((t, _)) => format!("topics.{t}.qos.depth"),
                    None => format!("nodes.{node}.sub.{ep}.qos.depth"),
                };
                (format!("{node}/{ep}"), (kept(&qos), at))
            })
        })
        .collect();
    out.silences = silence::silences(index, graph, &out.chains);
    for (c, hazard) in silence::only_at_silence(index, graph, &out.chains, &out.silences) {
        out.chains[c].lean = Some(RouteVerdict::AtSilence(hazard));
    }
    out.cases = builder.cases.take();
    out.systems = builder.systems.take();
    out.restated = builder.restated.take();
    out.trees = builder.trees.take();
    out.before_wake = builder.before_wake.take();
    out.wake = builder.latency().unwrap_or_default();
    out.cluster_callbacks = builder.cluster_callbacks.take();
    attach_routes(&mut out, builder.joinable.take());
    out.pool_twins = builder.pool_twins.take();
    out.loose_concurrency = builder.loose_concurrency.take();
    out.clusters = builder.clusters.take();
    // What backs each callback a cluster bounds (#648), until a checker
    // answers.
    for p in &mut out.paths {
        p.cluster = p
            .callbacks
            .iter()
            .filter_map(|c| {
                let (set, by_message, task) = out.cluster_callbacks.get(c)?;
                let state = if *by_message {
                    ClusterState::ByMessage
                } else {
                    match out.clusters.iter().find(|(s, _)| s == set) {
                        Some((_, Err(why))) => ClusterState::Unwritten(why.clone()),
                        Some((_, Ok((case, _, _)))) => {
                            match case.claims.iter().find(|k| ix(k.task) == *task) {
                                Some(_) => ClusterState::Unchecked("not checked".into()),
                                None => ClusterState::Unwritten(
                                    "its case claims no bound for it".into(),
                                ),
                            }
                        }
                        None => ClusterState::Unwritten("no case was built for it".into()),
                    }
                };
                Some(ClusterBacking {
                    callback: c.clone(),
                    set: set.clone(),
                    task: *task,
                    state,
                    refuted: None,
                })
            })
            .collect();
    }
    if builder.ranked_ties.get() {
        out.premises.insert(RANKED_TIE_PREMISE.to_string());
        let tied = builder.tied.borrow();
        let nodes: BTreeSet<String> = out
            .paths
            .iter()
            .filter(|p| p.callbacks.iter().any(|c| tied.contains(c)))
            .map(|p| p.node.clone())
            .collect();
        for p in &mut out.paths {
            p.rests_on_ties = p.depends_on.iter().any(|n| nodes.contains(n));
        }
    }
    let lock_premises = builder.lock_premises.take();
    out.ceiling_lock = builder.ceiling_lock.get();
    out.plain_lock = lock_premises.contains(PLAIN_LOCK_PREMISE);
    out.premises
        .extend(lock_premises.iter().map(|p| p.to_string()));
    if builder.set_late.get() {
        out.premises.insert(SET_LATE_PREMISE.to_string());
    }
    out.pool_cases = builder.pool_cases.take();
    out.pool_unwritten = builder.pool_unwritten.take();
    out.below_cases = builder.below_cases.take();
    out.below_unwritten = builder.below_unwritten.take();
    out.shares = builder.shares.take();
    out.in_order = builder.in_order.get();
    out.parameter_services = host.parameter_services().map(|(_, _, from)| from);
    if builder.placed.values().any(|p| p.cluster.is_some()) {
        out.premises.insert(cluster::GLOBAL_FP_PREMISE.to_string());
    }
    if !builder.reserved().is_empty() {
        out.premises.insert(cluster::GLOBAL_EDF_PREMISE.to_string());
        if let Fact::Known((m, from)) = host.reservation_cpus() {
            out.premises
                .insert(format!("the reservation partition has {m} CPU(s) ({from})"));
        }
    }
    out
}

/// Each event chain on the route its budget is judged on, with every path's
/// declared `max_latency` replaced by its response time
/// (`rt_engine::chains::compose`, rule 1).
fn chains(
    index: &ManifestIndex,
    graph: &GlobalDataflowGraph,
    paths: &[PathResponse],
    clock: HostClock,
) -> Vec<ChainResponse> {
    let of: BTreeMap<(&str, &str), &PathResponse> = paths
        .iter()
        .map(|p| ((p.node.as_str(), p.path.as_str()), p))
        .collect();
    let mut out = Vec::new();
    for sp in &index.scope_paths {
        let Some(max_latency_ms) = sp.path.max_latency.as_ref().and_then(|b| b.ms()) else {
            continue;
        };
        let moded = graph.running_in(&sp.path.in_mode);
        let subgraph = subgraph_for_scope_path(
            &moded,
            subtree_scope_ids(index, sp.scope_id),
            &sp.input_topics,
            &sp.output_topics,
        );
        let Some(mut g) = route_graph(&subgraph, sp.path.chain_route()) else {
            continue;
        };
        // A hop's declared latency is in real time. A response time replaces
        // it below where there is one.
        for v in &mut g.vertices {
            v.exec_ms = v.exec_ms.map(|ms| clock.longest_ms(ms));
        }
        // What the analysis says of each vertex: rt_engine::chains judges
        // the route and every branch it was decided over.
        let hops: Vec<chains::Hop> = g
            .vertices
            .iter()
            .map(|v| {
                let analysed = v
                    .path
                    .as_deref()
                    .and_then(|p| of.get(&(v.node.as_str(), p)));
                let best = match (v.path.as_deref(), analysed) {
                    (None, _) => 0,
                    (Some(_), Some(p)) => p.best,
                    (Some(path), None) => graph
                        .nodes
                        .get(&v.node)
                        .and_then(|n| n.paths.get(path))
                        .and_then(|d| d.min_latency.as_ref()?.ms())
                        .map_or(0, down),
                };
                // A vertex no declared path accounts for: the longest of
                // all its node's paths, response times in place.
                let node_ms = v.path.is_none().then(|| {
                    moded.nodes.get(&v.node).and_then(|n| {
                        n.paths
                            .iter()
                            .filter_map(|(name, decl)| {
                                of.get(&(v.node.as_str(), name.as_str()))
                                    .and_then(|p| chains::window_ms(&p.outcome))
                                    .or_else(|| {
                                        ros_launch_manifest_types::OptBound::ms(&decl.max_latency)
                                            .map(|ms| clock.longest_ms(ms))
                                    })
                            })
                            .reduce(f64::max)
                            .map(|m| m.max(0.0))
                    })
                });
                chains::Hop {
                    outcome: analysed.map(|p| p.outcome.clone()),
                    best,
                    node_ms: node_ms.flatten(),
                }
            })
            .collect();
        let transport_missing = g
            .edges
            .iter()
            .filter_map(|e| {
                let (from, to) = (&g.vertices[e.from].node, &g.vertices[e.to].node);
                let m = transport(&moded, from, to, None).1?;
                Some(((from.clone(), to.clone()), m))
            })
            .collect();
        let composed = match chains::compose(&chains::Chain {
            graph: g.clone(),
            hops,
            transport_missing,
        }) {
            Ok(c) => c,
            // No route, or no hop was analysed: `chain-latency` says all
            // there is.
            Err(_) => continue,
        };
        let found = composed.found;
        let cache_start = cache_start(index, &g, &found, &moded, &sp.input_topics);
        let shape = match &cache_start {
            Err(why) => Err(why.clone()),
            Ok(cs) => mid_route_writers(index, &g, &found, &moded)
                .and_then(|()| route_shape(&g, &found, &composed.missing, cs.is_some())),
        };
        let cache_start = cache_start.ok().flatten();
        let walk: Vec<Step> = {
            let mut prev: Option<usize> = None;
            found
                .vertices
                .iter()
                .filter_map(|(node, path)| {
                    let v = g
                        .vertices
                        .iter()
                        .position(|x| &x.node == node && &x.path == path)?;
                    let edge = prev.and_then(|p| g.edges.iter().find(|e| e.from == p && e.to == v));
                    prev = Some(v);
                    Some(Step {
                        node: node.clone(),
                        path: path.clone(),
                        stimulus: g.vertices[v].stimulus,
                        declared_ms: g.vertices[v].exec_ms,
                        transport_in_ms: edge.and_then(|e| e.transport_ms),
                        cache: edge.and_then(|e| e.cache.clone()),
                    })
                })
                .collect()
        };
        let mut route: Vec<String> = Vec::new();
        for (node, _) in &found.vertices {
            if route.last() != Some(node) {
                route.push(node.clone());
            }
        }
        out.push(ChainResponse {
            scope_id: sp.scope_id,
            name: sp.path_name.clone(),
            max_latency_ms,
            clock,
            hops: found
                .vertices
                .iter()
                .filter(|v| !subgraph.stimulus_paths.contains(*v))
                .filter_map(|(node, path)| Some((node.clone(), path.clone()?)))
                .collect(),
            route,
            total_ms: found.total_ms,
            missing: composed.missing,
            best_ms: composed.best_ms,
            max_jitter_ms: sp.path.max_jitter.as_ref().and_then(|b| b.ms()),
            assumes: Vec::new(),
            shape,
            walk,
            cache_start,
            lean: None,
        });
    }
    out
}

/// Write each chain's route into the system that holds its hops (#372,
/// ros-contract format 7): its first charged hop's task, then the stream
/// from each hop to the next, with the chain's `max_latency` as the bound.
/// A chain that cannot be written records why in [`ChainResponse::lean`].
///
/// Where no message joins two CPUs there is no such system, and the routes
/// are written into `joinable`, every CPU's case with no stream between them
/// (#681): a cache stream needs its writer and its reader in one system and
/// releases neither. It is kept only where a route is written.
fn attach_routes(out: &mut Responses, joinable: Option<(SystemCase, Vec<Vec<String>>)>) {
    let joined = out.systems.is_empty();
    if joined {
        out.systems.extend(joinable);
    }
    for (c, chain) in out.chains.iter_mut().enumerate() {
        if matches!(chain.lean, Some(RouteVerdict::AtSilence(_))) {
            continue;
        }
        if let Err(why) = &chain.shape {
            chain.lean = Some(RouteVerdict::NotWritten(why.clone()));
            continue;
        }
        let written = route_of(
            chain,
            None,
            &out.paths,
            &out.cluster_callbacks,
            &mut out.systems,
        );
        match written {
            Ok((system, route, legs, total, entry)) => out.routes.push(RouteCase {
                chain: c,
                silence: None,
                system,
                route,
                legs,
                total,
                entry,
            }),
            Err(why) => chain.lean = Some(RouteVerdict::NotWritten(why)),
        }
    }
    for (i, s) in out.silences.iter_mut().enumerate() {
        let (Some(c), Ok(start)) = (s.chain, &s.start) else {
            continue;
        };
        let from = Some((start, &mut s.terms));
        let chain = &out.chains[c];
        match route_of(
            chain,
            from,
            &out.paths,
            &out.cluster_callbacks,
            &mut out.systems,
        ) {
            Ok((system, route, legs, total, entry)) => out.routes.push(RouteCase {
                chain: c,
                silence: Some(i),
                system,
                route,
                legs,
                total,
                entry,
            }),
            Err(why) => s.lean = Some(RouteVerdict::NotWritten(why)),
        }
    }
    if joined && out.routes.is_empty() {
        out.systems.clear();
    }
}

/// Why no CPU's certificate has a task for the callback `name`, so that no
/// route can cross it (#681).
fn no_task(name: &str, paths: &[PathResponse], clusters: &ClusterCallbacks) -> String {
    if let Some((set, ..)) = clusters.get(name) {
        let cpus: Vec<String> = set.iter().map(u32::to_string).collect();
        return format!(
            "{name} runs on the cluster of CPUs {}, which is certified alone (format 12), and no \
             format joins a cluster to another CPU's case",
            cpus.join(", ")
        );
    }
    let why = paths
        .iter()
        .find(|p| p.callbacks.iter().any(|c| c == name))
        .and_then(|p| match (&p.kind, &p.outcome) {
            (Kind::Bounded { why, .. }, _) => Some(why.clone()),
            (_, Outcome::Unbounded { missing, .. }) if !missing.is_empty() => {
                Some(format!("its response time needs {}", missing.join("; ")))
            }
            _ => None,
        });
    format!(
        "{name}'s CPU has no certificate for the route to cross{}",
        why.map_or(String::new(), |w| format!(": {w}"))
    )
}

/// `chain`'s route in one of `systems`: (system, its index, whether it is a
/// format 10 chain, the total the checker is to find, the delivery into its
/// first task, [`RouteCase::entry`]).
///
/// A hop the analysis bounds is a task. A run of hops it does not (a node that
/// is not real-time) between two such tasks is an external leg (format 10),
/// whose stated bound is the transport into it, each of its paths' declared
/// `max_latency`, the transports between them, and the transport out. A route
/// must start and end at a task.
///
/// With `silence`, the route starts at the watchdog instead, the chain's first
/// charged hop, and is bounded from the silence it notices (format 20); the
/// terms of its total are left beside it.
fn route_of(
    chain: &ChainResponse,
    silence: Option<(&SilenceStart, &mut Vec<(String, Ns)>)>,
    paths: &[PathResponse],
    clusters: &ClusterCallbacks,
    systems: &mut [(SystemCase, Vec<Vec<String>>)],
) -> Result<(usize, usize, bool, Ns, Option<Ns>), String> {
    /// The cache a task reads the task before it through, with the link's
    /// `max_transport` (ms).
    type CacheIn = Option<(String, Option<f64>)>;
    /// A task on the route: where it is, the cache it reads the task
    /// before it through, and the link into it's `max_transport` (ms), which
    /// a curve hop charges (format 22, #679).
    type Hop = (certificate::End, CacheIn, Option<f64>);
    /// A closed run of tasks: its first task, its streams, and its hops
    /// where it crosses a cache.
    type Closed = (certificate::End, Vec<Ns>, Option<Vec<certificate::Hop>>);
    enum Part {
        Task(String, CacheIn, Option<f64>),
        Leg { from_out: String, bound_ms: f64 },
    }
    let one_callback = |node: &str, path: &str| -> Result<String, String> {
        let p = paths
            .iter()
            .find(|p| p.node == node && p.path == path)
            .ok_or_else(|| {
                if paths.iter().any(|p| p.node == node) {
                    format!("{node}/{path} has no response time")
                } else {
                    format!("{node} is not a real-time node, and a cache's writer is a task")
                }
            })?;
        let [one] = p.callbacks.as_slice() else {
            return Err(format!(
                "{node}/{path} is not one callback, so not one task"
            ));
        };
        Ok(one.clone())
    };
    let mut parts: Vec<Part> = Vec::new();
    // A first hop that reads the chain's input from a cache: the route
    // starts at its one writer (format 19, #616).
    let cache_start = chain.cache_start.as_ref().filter(|_| silence.is_none());
    if let Some(cs) = cache_start {
        parts.push(Part::Task(
            one_callback(&cs.node, &cs.path)
                .map_err(|w| format!("the writer of the cache {}: {w}", cs.endpoint))?,
            None,
            None,
        ));
    }
    let mut first = true;
    for step in chain.walk.iter().filter(|s| !s.stimulus) {
        let path = step.path.as_deref().unwrap_or_default();
        let analysed = paths.iter().find(|p| p.node == step.node && p.path == path);
        match analysed {
            Some(p) => {
                let [one] = p.callbacks.as_slice() else {
                    return Err(format!(
                        "{}/{path} is not one callback, so not one task",
                        step.node
                    ));
                };
                if let Some(Part::Leg { bound_ms, .. }) = parts.last_mut() {
                    *bound_ms += step.transport_in_ms.ok_or_else(|| {
                        format!("the link into {} states no `max_transport`", step.node)
                    })?;
                }
                let cache = match (cache_start, first, &step.cache) {
                    (Some(cs), true, _) => Some((cs.endpoint.clone(), cs.transport_ms)),
                    (_, _, Some(c)) => Some((format!("{}/{c}", step.node), step.transport_in_ms)),
                    _ => None,
                };
                parts.push(Part::Task(one.clone(), cache, step.transport_in_ms));
            }
            None if step.cache.is_some()
                || (first && (cache_start.is_some() || silence.is_some())) =>
            {
                return Err(format!(
                    "{} reads a cache and is not real-time, and a cache's reader is a task",
                    step.node
                ));
            }
            None => {
                let own = step.declared_ms.ok_or_else(|| {
                    format!(
                        "{}/{path} has no response time and no `max_latency`",
                        step.node
                    )
                })?;
                let into = step.transport_in_ms.ok_or_else(|| {
                    format!("the link into {} states no `max_transport`", step.node)
                })?;
                match parts.last_mut() {
                    Some(Part::Leg { from_out, bound_ms }) => {
                        *from_out += &format!(" -> {}", step.node);
                        *bound_ms += into + own;
                    }
                    Some(Part::Task(..)) => parts.push(Part::Leg {
                        from_out: step.node.clone(),
                        bound_ms: into + own,
                    }),
                    None => {
                        return Err(format!(
                            "it starts at {}, which is not real-time, and a route starts at a task",
                            step.node
                        ));
                    }
                }
            }
        }
        first = false;
    }
    match parts.last() {
        None => return Err("it has no hop that is charged".into()),
        Some(Part::Leg { from_out, .. }) => {
            return Err(format!(
                "it ends at {from_out}, which is not real-time, and a route ends at a task"
            ));
        }
        Some(Part::Task(..)) => {}
    }
    let place = |names: &[Vec<String>], name: &str| {
        names.iter().enumerate().find_map(|(case, n)| {
            let task = n.iter().position(|x| x == name)?;
            Some(certificate::End {
                case: at(case),
                task: at(task),
            })
        })
    };
    let Some(Part::Task(first, ..)) = parts.first() else {
        unreachable!("parts starts with a task")
    };
    let Some(s) = systems
        .iter()
        .position(|(_, names)| place(names, first).is_some())
    else {
        return Err(no_task(first, paths, clusters));
    };
    let (system, names) = &mut systems[s];
    // Each run of tasks is a route leg; each leg between them is external.
    // A run's hops are its streams, or in format 19 its streams and cache
    // streams, where a task reads the one before it through a cache.
    let mut legs: Vec<certificate::Leg> = Vec::new();
    let mut run: Vec<Hop> = Vec::new();
    let close = |run: &mut Vec<Hop>,
                 system: &mut SystemCase,
                 names: &[Vec<String>]|
     -> Result<Closed, String> {
        let mut streams = Vec::new();
        let mut hops = Vec::new();
        let name = |e: certificate::End| names[ix(e.case)][ix(e.task)].as_str();
        // The task the route is at: a callback several streams release is
        // one task per release (#675), and the route enters it at the task
        // its stream releases.
        let mut from = run[0].0;
        let mut curved = false;
        for (to, cache, into_ms) in &run[1..] {
            let to = *to;
            match cache {
                Some((endpoint, transport_ms)) => {
                    if curved {
                        return Err(format!(
                            "{} reads the cache {endpoint} after a curve hop, and after a curve \
                             hop the walk follows one job, so no cache read is carried there \
                             (format 22)",
                            name(to)
                        ));
                    }
                    let dmax = up(transport_ms.ok_or_else(|| {
                        format!("the link into the cache {endpoint} states no `max_transport`")
                    })?);
                    let max_gap = system.cases[ix(to.case)].facts.tasks[ix(to.task)].period;
                    let k = system.push_cache(
                        certificate::CacheStream {
                            consumer: to,
                            producer: from,
                            best: 0,
                            dmin: 0,
                            dmax,
                            endpoint: endpoint.clone(),
                        },
                        max_gap,
                    );
                    hops.push(certificate::Hop::Cache(k));
                    from = to;
                }
                None => {
                    let released = system.cases[ix(to.case)].facts.tasks[ix(to.task)].releases;
                    let k = system.streams.iter().position(|st| {
                        st.producer == from
                            && certificate::split_base(name(st.consumer))
                                == certificate::split_base(name(to))
                    });
                    match k {
                        Some(k) => {
                            streams.push(at(k));
                            hops.push(certificate::Hop::Stream(at(k)));
                            from = system.streams[k].consumer;
                        }
                        // Released by a period and jitter of its own (an
                        // arrival curve): a curve hop (format 22, #679),
                        // charged the link's `max_transport` and no wait.
                        None if matches!(released, None | Some(certificate::Releases::Proved)) => {
                            let dmax = up(into_ms.ok_or_else(|| {
                                format!("the link into {} states no `max_transport`", name(to))
                            })?);
                            let k = system.push_curve(certificate::CurveStream {
                                producer: from,
                                consumer: to,
                                dmax,
                            });
                            hops.push(certificate::Hop::Curve(k));
                            from = to;
                            curved = true;
                        }
                        None => {
                            return Err(if released == Some(certificate::Releases::Stream) {
                                format!(
                                    "no stream carries {}'s messages to {}",
                                    name(from),
                                    name(to)
                                )
                            } else {
                                format!(
                                    "{} states no releases of its own and no stream carries \
                                     {}'s messages to it",
                                    name(to),
                                    name(from)
                                )
                            });
                        }
                    }
                }
            }
        }
        let sampled = run.iter().any(|(_, c, _)| c.is_some()) || curved;
        let start = run[0].0;
        run.clear();
        Ok((start, streams, sampled.then_some(hops)))
    };
    let leg_of = |(start, streams, hops): Closed| -> Result<certificate::RouteLeg, String> {
        if hops.is_some() {
            return Err(
                "a sampled or curve hop on a route through an external leg, which a chain of \
                 format 19 or 22 does not carry"
                    .into(),
            );
        }
        Ok(certificate::RouteLeg { start, streams })
    };
    // The chain counts from its input's publication. Where a stream of the
    // system carries the input to the first task, the route enters through
    // it (format 18) and the checker adds its delivery. A callback several
    // streams release is one task per release (#675): the route starts at the
    // one this stream releases.
    let entered = entry_task(chain, paths)
        .filter(|_| chain.cache_start.is_none() && silence.is_none())
        .and_then(|from| place(names, from))
        .and_then(|from| {
            system.streams.iter().position(|st| {
                st.producer == from
                    && certificate::split_base(&names[ix(st.consumer.case)][ix(st.consumer.task)])
                        == certificate::split_base(first)
            })
        })
        .map(at);
    for (i, part) in parts.iter().enumerate() {
        match part {
            Part::Task(name, cache, into_ms) => {
                let end = match entered {
                    Some(k) if i == 0 => Some(system.streams[ix(k)].consumer),
                    _ => place(names, name),
                }
                .ok_or_else(|| no_task(name, paths, clusters))?;
                if system.claimed(end).is_none() {
                    return Err(format!("{name} has no claim to check"));
                }
                run.push((end, cache.clone(), *into_ms));
            }
            Part::Leg { from_out, bound_ms } => {
                legs.push(certificate::Leg::Route(leg_of(close(
                    &mut run, system, names,
                )?)?));
                legs.push(certificate::Leg::External(certificate::ExternalLeg {
                    from_out: from_out.clone(),
                    bound: up(*bound_ms),
                }));
            }
        }
    }
    let (start, streams, hops) = close(&mut run, system, names)?;
    // Where no stream carries the input, its link is only stated, and is
    // taken off the bound here. A route from the cache's writer crosses the
    // link into the cache as a hop.
    let entry = match entry_link(chain) {
        Some((_, to, ms))
            if entered.is_none() && chain.cache_start.is_none() && silence.is_none() =>
        {
            Some(up(ms.ok_or_else(|| {
                format!("the link into {to} states no `max_transport`")
            })?))
        }
        _ => None,
    };
    // Rounded down, never past the bound stated. A link longer than the whole
    // bound leaves 0, which no route fits.
    let bound = ((chain.limit_ms() * MS).floor() as Ns).saturating_sub(entry.unwrap_or_default());
    if let Some((from, terms)) = silence {
        if !legs.is_empty() {
            return Err("it crosses an external leg, which a format 20 route does not".into());
        }
        let hops =
            hops.unwrap_or_else(|| streams.into_iter().map(certificate::Hop::Stream).collect());
        let (silence, said) = silence::write(from, system, names, start)?;
        let walked = certificate::hops_total(system, start, &hops)?;
        let total = certificate::silence_charge(system, start, &silence)?.saturating_add(walked);
        *terms = said;
        terms.push(("the route from the watchdog".to_string(), walked));
        let route = certificate::Route {
            start,
            streams: Vec::new(),
            bound: (chain.clock.limit_ms(from.bound_ms) * MS).floor().max(0.0) as Ns,
            entry: None,
            hops: Some(hops),
            silence: Some(silence),
        };
        return Ok((s, system.push_route(route), false, total, None));
    }
    if legs.is_empty() {
        let walked = match &hops {
            Some(h) => certificate::hops_total(system, start, h)?,
            None => system
                .route_total(start, &streams)
                .ok_or_else(|| "a task on it has no claim".to_string())?,
        };
        let total = walked.saturating_add(entered.map_or(0, |k| system.streams[ix(k)].dmax));
        let route = certificate::Route {
            start,
            streams: if hops.is_some() { Vec::new() } else { streams },
            bound,
            entry: entered,
            // Format 19's sampled hops (#616).
            hops,
            silence: None,
        };
        return Ok((s, system.push_route(route), false, total, entry));
    }
    legs.push(certificate::Leg::Route(leg_of((start, streams, hops))?));
    let c = certificate::Chain {
        legs,
        bound,
        entry: entered,
    };
    let total = system
        .chain_total(&c)
        .ok_or_else(|| "a task on it has no claim".to_string())?;
    Ok((s, system.push_chain(c), true, total, entry))
}

/// The first task of the route, or of the chain's first route, `rc` names.
fn route_start(system: &SystemCase, rc: &RouteCase) -> Option<certificate::End> {
    if !rc.legs {
        return Some(system.route_list().get(rc.route)?.start);
    }
    match system.chain_list().get(rc.route)?.legs.first()? {
        certificate::Leg::Route(r) => Some(r.start),
        certificate::Leg::External(_) => None,
    }
}

/// What a certified route with curve hops takes on trust, beside a lost
/// message (ros-contract format 22, `envelope` and `sends_on_change`).
fn curve_assumptions(curves: &[(String, String)]) -> Vec<String> {
    curves
        .iter()
        .flat_map(|(p, c)| {
            [
                format!("{c}'s stated releases count {p}'s messages with every other publisher's"),
                format!("{p}'s first job that reads the change sends to {c}"),
            ]
        })
        .collect()
}

/// The link the chain's input takes to its first charged hop: (the node that
/// publishes it in the scope, the hop's node, the link's `max_transport`).
/// None where no node of the scope publishes it.
fn entry_link(chain: &ChainResponse) -> Option<(&str, &str, Option<f64>)> {
    let first = chain.walk.iter().position(|s| !s.stimulus)?;
    let from = &chain.walk[first.checked_sub(1)?];
    let to = &chain.walk[first];
    Some((&from.node, &to.node, to.transport_in_ms))
}

/// The task that publishes the chain's input, where the analysis has one for
/// it: the callback of the step before the first charged hop. `None` where
/// that path has several callbacks, since which one publishes the input is
/// not stated: the chain's first link is then only stated, and `route_of`
/// takes it off the bound.
fn entry_task<'a>(chain: &ChainResponse, paths: &'a [PathResponse]) -> Option<&'a str> {
    let first = chain.walk.iter().position(|s| !s.stimulus)?;
    let from = &chain.walk[first.checked_sub(1)?];
    let path = from.path.as_deref()?;
    match paths
        .iter()
        .find(|p| p.node == from.node && p.path == path)?
        .callbacks
        .as_slice()
    {
        [one] => Some(one),
        _ => None,
    }
}

/// The one writer of the cache `endpoint`, a subscription to `topic`: the
/// declared path that publishes it (#616). `Err` names every writer where
/// there is not exactly one, counting each publishing endpoint of the topic
/// (the contracts' and the launch tree's, #76), an endpoint no declared path
/// lists as a writer of its own, and an external publisher: a cache stream
/// has one writer, in order, so no one of them is chosen (nros 241).
fn cache_writer(
    index: &ManifestIndex,
    graph: &GlobalDataflowGraph,
    topic: &str,
    endpoint: &str,
) -> Result<(String, String), String> {
    let mut endpoints: BTreeSet<(String, String)> = graph
        .topic_pub_endpoints
        .get(topic)
        .into_iter()
        .flatten()
        .cloned()
        .collect();
    for fqn in index
        .topics
        .get(topic)
        .into_iter()
        .flat_map(|t| &t.publishers)
    {
        if let Some((n, ep)) = fqn.rsplit_once('/') {
            endpoints.insert((n.to_string(), ep.to_string()));
        }
    }
    let mut writers: Vec<String> = Vec::new();
    let mut paths: Vec<(String, String)> = Vec::new();
    for (n, ep) in &endpoints {
        let by: Vec<&String> = graph
            .nodes
            .get(n)
            .into_iter()
            .flat_map(|node| &node.paths)
            .filter(|(_, d)| d.output.iter().any(|o| o == ep))
            .map(|(p, _)| p)
            .collect();
        if by.is_empty() {
            writers.push(format!("{n}/{ep}, which no declared path publishes"));
        }
        for p in by {
            writers.push(format!("{n}/{p}"));
            paths.push((n.clone(), p.clone()));
        }
    }
    if matches!(
        index.externals.get(topic),
        Some(
            ros_launch_manifest_types::ExternalSide::Pub
                | ros_launch_manifest_types::ExternalSide::Both
        )
    ) {
        writers.push("a publisher outside the launch (`external`)".to_string());
    }
    match (writers.len(), paths.as_slice()) {
        (1, [one]) => Ok(one.clone()),
        _ => Err(format!(
            "the cache {endpoint} is written by {} ({}), and a cache stream has one writer, so \
             no one of them is the route's",
            match writers.len() {
                0 => "nothing the launch states".to_string(),
                1 => "a writer that is not a declared path".to_string(),
                n => format!("{n} writers"),
            },
            writers.join(", ")
        )),
    }
}

/// Each cache `found`'s route reads after its first hop has one writer,
/// the path before it ([`cache_writer`]).
fn mid_route_writers(
    index: &ManifestIndex,
    g: &route::Graph,
    found: &search::Found,
    graph: &GlobalDataflowGraph,
) -> Result<(), String> {
    let at = |(node, path): &search::Vertex| {
        g.vertices
            .iter()
            .position(|v| &v.node == node && &v.path == path)
    };
    for pair in found.vertices.windows(2) {
        let (Some(p), Some(v)) = (at(&pair[0]), at(&pair[1])) else {
            continue;
        };
        let Some(sub) = g
            .edges
            .iter()
            .find(|e| e.from == p && e.to == v)
            .and_then(|e| e.cache.as_ref())
        else {
            continue;
        };
        let reader = &g.vertices[v].node;
        let endpoint = format!("{reader}/{sub}");
        let Some(topic) = graph
            .edges
            .iter()
            .find(|e| &e.to == reader && &e.sub_endpoint == sub)
            .map(|e| e.topic.clone())
        else {
            return Err(format!("the cache {endpoint} names no topic"));
        };
        let writer = cache_writer(index, graph, &topic, &endpoint)?;
        let before = &g.vertices[p];
        if Some(&writer.1) != before.path.as_ref() || writer.0 != before.node {
            return Err(format!(
                "the cache {endpoint}'s one writer is {}/{}, not the route's {}",
                writer.0, writer.1, before.node
            ));
        }
    }
    Ok(())
}

/// Where `found`'s first charged hop reads the chain's input from a cache
/// (#616): its one writer in the scope and the reader's subscription, for a
/// format 19 route that starts at the writer. `Ok(None)` where the first hop
/// reads no cache, or does not read it on a clock of its own (format 19's
/// readers are timer tasks; `route_shape` names that). `Err` where the
/// cache has several writers: a cache stream has one writer, in order, and
/// the route is refused rather than one of them chosen (nros 241).
fn cache_start(
    index: &ManifestIndex,
    g: &route::Graph,
    found: &search::Found,
    graph: &GlobalDataflowGraph,
    inputs: &[String],
) -> Result<Option<CacheStart>, String> {
    let Some(first) = found.vertices.iter().find_map(|(node, path)| {
        g.vertices
            .iter()
            .find(|v| &v.node == node && &v.path == path && !v.stimulus)
    }) else {
        return Ok(None);
    };
    let Some(start) = first
        .start
        .filter(|s| s.before_ms > 0.0 && s.wait.is_none())
    else {
        return Ok(None);
    };
    if first.sampling_ms <= 0.0 {
        return Ok(None);
    }
    let [topic] = inputs else {
        return Err(format!(
            "{} reads the chain's inputs from caches, {} of them, and a format 19 route starts \
             at one writer",
            first.node,
            inputs.len()
        ));
    };
    let sub = graph
        .edges
        .iter()
        .find(|e| e.to == first.node && &e.topic == topic)
        .map(|e| e.sub_endpoint.clone())
        .unwrap_or_else(|| topic.clone());
    let endpoint = format!("{}/{sub}", first.node);
    let (node, path) = cache_writer(index, graph, topic, &endpoint)?;
    Ok(Some(CacheStart {
        endpoint,
        node,
        path,
        transport_ms: Some(start.before_ms),
    }))
}

/// Whether ros-contract's format 7, or 19 with its sampled hops (#616),
/// answers `found`'s route (#372): a latest route whose total is a bound,
/// every hop a path released by its input's message or a timer path reading
/// the path before it through a cache (one writer), with no other clock, no
/// wait, no `sync:`. `cache_start`: the first hop's cached input has one
/// writer ([`cache_start`]).
fn route_shape(
    g: &route::Graph,
    found: &search::Found,
    missing: &[String],
    cache_start: bool,
) -> Result<(), String> {
    if g.route != route::Route::Latest {
        return Err("an earliest route, which format 7 does not answer".into());
    }
    // A node that is not real-time is a fact missing from the total, and
    // an external leg of format 10 where its path states a `max_latency`:
    // that is the leg's stated bound. Any other missing fact is not.
    let stated: BTreeSet<String> = found
        .vertices
        .iter()
        .filter(|(node, path)| {
            g.vertices
                .iter()
                .any(|v| &v.node == node && &v.path == path && !v.stimulus && v.exec_ms.is_some())
        })
        .map(|(node, _)| chains::not_real_time(node))
        .collect();
    if missing.iter().any(|m| !stated.contains(m)) {
        return Err("its total is not a bound".into());
    }
    if !found.assumed.is_empty() || !found.unknown_reads.is_empty() {
        return Err("a clock or a wait on its route, which format 7 does not carry".into());
    }
    let at = |(node, path): &search::Vertex| {
        g.vertices
            .iter()
            .position(|v| &v.node == node && &v.path == path)
    };
    let mut prev: Option<usize> = None;
    let mut first = true;
    for (k, vertex) in found.vertices.iter().enumerate() {
        let Some(v) = at(vertex) else {
            return Err(format!("{} is not in its graph", vertex.0));
        };
        let decl = &g.vertices[v];
        // What its clock charged: only a timer reading through a cache may.
        let clocked = found.vertex_sampling_ms.get(k).is_some_and(|&c| c > 0.0);
        let mut cached = false;
        if let Some(p) = prev {
            let into: Vec<&route::Edge> = g
                .edges
                .iter()
                .filter(|e| e.from == p && e.to == v)
                .collect();
            if into.iter().any(|e| e.wait.is_some()) {
                return Err(format!(
                    "{} reads a cache and waits for its next release, and a format 19 reader \
                     is a timer",
                    decl.node
                ));
            }
            if let Some(c) = into.iter().find_map(|e| e.cache.as_ref()) {
                if decl.sampling_ms <= 0.0 {
                    return Err(format!(
                        "{} reads a cache, which format 7 does not carry, and no clock of its \
                         own reads it",
                        decl.node
                    ));
                }
                let writers: BTreeSet<usize> = g
                    .edges
                    .iter()
                    .filter(|e| e.to == v && e.cache.as_ref() == Some(c))
                    .map(|e| e.from)
                    .collect();
                if writers.len() > 1 {
                    return Err(format!(
                        "the cache {c} is written by {} paths, and a cache stream has one \
                         writer, so no one of them is the route's",
                        writers.len()
                    ));
                }
                cached = true;
            }
        }
        prev = Some(v);
        if decl.stimulus {
            continue;
        }
        if decl.path.is_none() {
            return Err(format!(
                "{} is reached by a hop no declared path accounts for",
                decl.node
            ));
        }
        if decl.sync {
            return Err(format!(
                "{} waits for a matched set (sync:), which format 7 does not answer",
                decl.node
            ));
        }
        if first && let Some(st) = &decl.start {
            if st.wait.is_some() {
                return Err(format!(
                    "{} reads the chain's input from a cache and waits for its next release, \
                     and a format 19 reader is a timer",
                    decl.node
                ));
            }
            // The link of an input published inside the scope. Where the
            // input's message releases this hop (a subscription that stores
            // the message and triggers, #615), it is that link and no read of
            // a cache: with the publisher on the route, `route_of` counts it
            // as it does any chain's first link. Without the publisher,
            // nothing would, so the route is refused.
            let message_releases = decl.sampling_ms <= 0.0 && k > 0;
            if st.before_ms > 0.0 && !message_releases {
                if !cache_start {
                    return Err(format!(
                        "{} reads the chain's input from a cache, which format 7 does not carry",
                        decl.node
                    ));
                }
                cached = true;
            }
        }
        first = false;
        if clocked && !cached {
            return Err("a clock or a wait on its route, which format 7 does not carry".into());
        }
    }
    Ok(())
}

impl Responses {
    /// Judge the proved bounds against the premises a recorded run read
    /// (`premises.json`; realization map 5.3). Every premise must read held:
    /// one that failed or was not shown lowers each proved bound to bounded,
    /// naming it, and so does a run that recorded none. Where all held, the
    /// bounds stay proved for that run's window only.
    pub fn against_run(&mut self, run: &std::path::Path) {
        let file = run.join("premises.json");
        let read: Result<RunPremises, String> = std::fs::read_to_string(&file)
            .map_err(|e| format!("{} could not be read ({e})", file.display()))
            .and_then(|t| {
                serde_json::from_str(&t)
                    .map_err(|e| format!("{} is unreadable ({e})", file.display()))
            })
            .and_then(|p: RunPremises| {
                if p.format == 1 {
                    Ok(p)
                } else {
                    Err(format!("{} has format {}, not 1", file.display(), p.format))
                }
            });
        let why = match &read {
            Err(e) => Some(format!("the run's premises were not read: {e}")),
            Ok(p) => {
                let window = format!(
                    "the run at {} ({} to {})",
                    run.display(),
                    utc(p.run.start_unix_ms),
                    utc(p.run.end_unix_ms)
                );
                let mut not_held: Vec<String> = p
                    .premises
                    .iter()
                    .filter(|q| {
                        q.status != "held"
                            && q.premise != RUN_ORDER
                            && q.premise != LOCK_PREMISE
                            && q.premise != COSTS_PREMISE
                            && q.premise != SINGLE_LEVEL_PREMISE
                            && q.premise != TIES_PREMISE
                            && q.premise != DISPATCH_LAG_PREMISE
                            && q.premise != CLUSTER_INTERRUPTS_PREMISE
                            && q.premise != POOL_CONFINED_PREMISE
                            // #714: evidence only, until a resource is stated.
                            && q.premise != "accelerator_clocks"
                            && q.premise != "accelerator_exclusive"
                            && q.premise != "accelerator_contexts"
                    })
                    .map(|q| format!("{} {} ({})", q.premise, q.status, q.detail))
                    .collect();
                // The parts that rest on stated facts are judged here,
                // against what these terms state (#628 P3).
                if self.plain_lock
                    && let Some(q) = p
                        .premises
                        .iter()
                        .find(|q| q.premise == SINGLE_LEVEL_PREMISE)
                    && let Some(why) = judge_single_level(q, &self.run_facts)
                {
                    not_held.push(why);
                }
                let mut missing: Vec<&str> = RUN_PREMISES
                    .into_iter()
                    .filter(|n| !p.premises.iter().any(|q| q.premise == *n))
                    .collect();
                // Every bound rests on the stated execution times. Judged by
                // node below, where the run recorded them by node; else as a
                // whole.
                match p.premises.iter().find(|q| q.premise == COSTS_PREMISE) {
                    None => missing.push(COSTS_PREMISE),
                    Some(q) if q.nodes.is_none() && q.status != "held" => {
                        not_held.push(format!("{COSTS_PREMISE} {} ({})", q.status, q.detail))
                    }
                    Some(_) => {}
                }
                // The bounds rest on a stated longest hold only where one is
                // stated; then the run's holds must be within it. The run
                // judged them against what it was given; this check judges
                // its largest against what this check states.
                if let Some(stated) = self.lock_longest {
                    match p.premises.iter().find(|q| q.premise == LOCK_PREMISE) {
                        None => missing.push(LOCK_PREMISE),
                        // `largest_ns` is recorded only where the run
                        // measured every real-time process completely.
                        Some(q) => match q.largest_ns {
                            None => {
                                not_held.push(format!("{LOCK_PREMISE} {} ({})", q.status, q.detail))
                            }
                            Some(largest) if largest > stated => not_held.push(format!(
                                "{LOCK_PREMISE} failed (a lock was held {:.1} us, past the \
                                 stated {:.1} us: {})",
                                largest as f64 / 1e3,
                                stated as f64 / 1e3,
                                q.detail
                            )),
                            Some(_) => {}
                        },
                    }
                }
                for (rests, premise) in [
                    (self.ceiling_lock, LOCK_PROTOCOL_PREMISE),
                    (self.plain_lock, SINGLE_LEVEL_PREMISE),
                ] {
                    if rests && !p.premises.iter().any(|q| q.premise == premise) {
                        missing.push(premise);
                    }
                }
                if not_held.is_empty() && missing.is_empty() {
                    // The run counts no hold of startup or shutdown, nor the
                    // seconds before it stopped (#124).
                    let steady = if self.lock_longest.is_some() {
                        ", in its steady state: no lock hold of startup, shutdown or its last \
                         seconds was counted"
                    } else {
                        ""
                    };
                    self.backed_by = Some(format!(
                        "every premise of the proofs that a run can show held on {window}; the \
                         proved bounds are backed for that run only{steady}"
                    ));
                    None
                } else {
                    let mut parts = not_held;
                    parts.extend(missing.iter().map(|m| format!("{m} not recorded")));
                    Some(format!("on {window}: {}", parts.join("; ")))
                }
            }
        };
        if let Some(why) = read.as_ref().ok().filter(|_| self.in_order).and_then(|p| {
            let order = p.premises.iter().find(|q| q.premise == RUN_ORDER);
            match order {
                None => Some("not recorded".to_string()),
                Some(q) if q.status == "held" => None,
                Some(q) => Some(format!("{} ({})", q.status, q.detail)),
            }
        }) {
            if let Some(backed) = &mut self.backed_by {
                backed.push_str(&format!(
                    ". The times that are not proved are not backed: {RUN_ORDER} {why}"
                ));
            }
            for p in &mut self.paths {
                if let Kind::Bounded { why: of, .. } = &mut p.kind {
                    of.push_str(&format!(
                        "; and times here count runs in the order their messages were sent, which \
                         that run does not show: {RUN_ORDER} {why}"
                    ));
                }
            }
        }
        // A bound that rests on a ranked executor yielding to its equals
        // needs the run to have shown it; the others do not (#661).
        let ties = read
            .as_ref()
            .ok()
            .filter(|_| self.paths.iter().any(|p| p.rests_on_ties))
            .map(|p| {
                let window = format!(
                    "the run at {} ({} to {})",
                    run.display(),
                    utc(p.run.start_unix_ms),
                    utc(p.run.end_unix_ms)
                );
                let status = match p.premises.iter().find(|q| q.premise == TIES_PREMISE) {
                    None => Some("not recorded".to_string()),
                    Some(q) if q.status == "held" => None,
                    Some(q) => Some(format!("{} ({})", q.status, q.detail)),
                };
                (window, status)
            });
        if let Some((window, Some(status))) = ties {
            let mut lowered = 0;
            for p in self.paths.iter_mut().filter(|p| p.rests_on_ties) {
                if let Kind::Proved { row } = p.kind {
                    lowered += 1;
                    p.kind = Kind::Bounded {
                        row,
                        why: format!(
                            "a premise was not shown to hold on {window}: {TIES_PREMISE} {status}"
                        ),
                    };
                } else if let Kind::Bounded { why, .. } = &mut p.kind {
                    why.push_str(&format!(
                        "; and it counts a ranked thread's less urgent callbacks once, which \
                         that run does not show: {TIES_PREMISE} {status}"
                    ));
                }
            }
            if lowered > 0
                && let Some(backed) = &mut self.backed_by
            {
                backed.push_str(&format!(
                    ", except {lowered} bound{} that rest on a ranked executor yielding to its \
                     equals ({TIES_PREMISE})",
                    if lowered == 1 { "" } else { "s" }
                ));
            }
        }
        // #653: a cluster's stated lag and interrupt sources, against what a
        // dispatch-lag measurement run read.
        if let Ok(p) = &read {
            self.judge_clusters(p, run);
        }
        // #694: each pool case's `confined`, from the run's reading of its
        // own set; never the stated `true` over a run.
        self.judge_pools(read.as_ref().ok(), run);
        let Some(why) = why else {
            // Each bound needs the costs of the nodes it rests on.
            let Some((window, nodes)) = read.as_ref().ok().and_then(|p| {
                let q = p.premises.iter().find(|q| q.premise == COSTS_PREMISE)?;
                Some((
                    format!(
                        "the run at {} ({} to {})",
                        run.display(),
                        utc(p.run.start_unix_ms),
                        utc(p.run.end_unix_ms)
                    ),
                    q.nodes.as_ref()?,
                ))
            }) else {
                return;
            };
            let mut lowered = 0;
            for p in &mut self.paths {
                let Kind::Proved { row } = p.kind else {
                    continue;
                };
                let not: Vec<String> = p
                    .depends_on
                    .iter()
                    .filter_map(|n| match nodes.get(n) {
                        Some(r) if r.status == "held" => None,
                        Some(r) => Some(format!("{n} {} ({})", r.status, r.detail)),
                        None => Some(format!("{n} not recorded")),
                    })
                    .collect();
                if !not.is_empty() {
                    lowered += 1;
                    p.kind = Kind::Bounded {
                        row,
                        why: format!(
                            "a premise was not shown to hold on {window}: {COSTS_PREMISE} of {}",
                            not.join(", ")
                        ),
                    };
                }
            }
            if lowered > 0
                && let Some(backed) = &mut self.backed_by
            {
                backed.push_str(&format!(
                    ", except {lowered} bound{} whose nodes' execution times it did not show \
                     ({COSTS_PREMISE})",
                    if lowered == 1 { "" } else { "s" }
                ));
            }
            return;
        };
        for p in &mut self.paths {
            if let Kind::Proved { row } = p.kind {
                let mut said = format!("a premise was not shown to hold {why}");
                // A tree's bound counts its members once per root release,
                // which is format 21's one message per parent job (#663).
                if let Some(line) = &p.by_tree
                    && why.contains("single_publish")
                {
                    said.push_str(&format!(
                        "; its stream tree (certificate line `{line}`) counts one message from \
                         each job of a parent (single_publish)"
                    ));
                }
                p.kind = Kind::Bounded { row, why: said };
            }
        }
    }

    /// Set each pool case's `confined` from the run (#694; ros-contract #172,
    /// nros 241's ruling): `false` where the run's reading of the pool's own
    /// set failed, absent where it was not known or the run did not read that
    /// pool, `true` only where every reading held. A run always wins over
    /// the stated `true`; one pool's failure touches no other's case.
    fn judge_pools(&mut self, p: Option<&RunPremises>, run: &std::path::Path) {
        if self.pool_cases.is_empty() {
            return;
        }
        let premise = p.and_then(|p| {
            p.premises
                .iter()
                .find(|q| q.premise == POOL_CONFINED_PREMISE)
        });
        let pools: &[RunPool] = premise.and_then(|q| q.pools.as_deref()).unwrap_or(&[]);
        let at = format!("the run at {}", run.display());
        for (case, _) in &mut self.pool_cases {
            let set: BTreeSet<u32> = case.facts.pool.set.iter().map(|&c| c as u32).collect();
            let thread = case.facts.pool.thread.clone();
            let found = pools
                .iter()
                .find(|r| r.cpus.iter().copied().collect::<BTreeSet<_>>() == set);
            let (confined, note) = match found {
                None => (
                    None,
                    format!(
                        "confined: not known, {at} did not read CPUs {}",
                        cpu_list(&set)
                    ),
                ),
                Some(r) if !r.spanning.is_empty() => (
                    Some(false),
                    format!(
                        "confined: false, probed by {at}: {}",
                        r.spanning
                            .iter()
                            .map(|(l, c)| format!(
                                "irq {} {} may run on CPUs {}",
                                l.irq,
                                l.name,
                                cpu_list(&c.iter().copied().collect())
                            ))
                            .collect::<Vec<_>>()
                            .join(", ")
                    ),
                ),
                Some(r) if r.readings == 0 || !r.unread.is_empty() => (
                    None,
                    format!("confined: not known, {at} could not read every line's allowed CPUs"),
                ),
                Some(r) => (
                    Some(true),
                    format!(
                        "confined: probed by {at}, held over {} readings",
                        r.readings
                    ),
                ),
            };
            case.facts.pool.confined = confined;
            self.pool_confined.insert(thread, note);
        }
    }

    /// Judge each written cluster case against a dispatch-lag measurement
    /// run (#653). A run can refute a cluster's stated dispatch lag or
    /// interrupt sources, never confirm them, so a run that measured nothing
    /// changes nothing. Where it refutes them, or its figure is incomplete
    /// (unknown), every bound from that cluster loses its Certified word,
    /// naming why; where only the lag was past, the claim at the run's lag
    /// is given beside it as a figure of that run, not a bound.
    fn judge_clusters(&mut self, p: &RunPremises, run: &std::path::Path) {
        let lag = p
            .premises
            .iter()
            .find(|q| q.premise == DISPATCH_LAG_PREMISE);
        let irq = p
            .premises
            .iter()
            .find(|q| q.premise == CLUSTER_INTERRUPTS_PREMISE);
        if lag.is_none() && irq.is_none() {
            return;
        }
        let window = format!(
            "the run at {} ({} to {})",
            run.display(),
            utc(p.run.start_unix_ms),
            utc(p.run.end_unix_ms)
        );
        // Why, and each task's claim at the run's lag where only it was past.
        type Refuted = (String, Option<Vec<Option<Ns>>>);
        let mut refuted: BTreeMap<Vec<u32>, Refuted> = BTreeMap::new();
        for (set, c) in &self.clusters {
            let Ok((case, _, _)) = c else { continue };
            let facts = &case.facts;
            let stated = self.clock.cpu_stated(facts.cluster.lag.unwrap_or(0));
            let mut why = Vec::new();
            let mut observed = None;
            if let Some(q) = lag {
                let on_set: Vec<&RunLagThread> = q
                    .threads
                    .iter()
                    .flatten()
                    .filter(|t| &t.cpus == set)
                    .collect();
                if q.complete != Some(true) || on_set.iter().any(|t| !t.complete) {
                    why.push(format!(
                        "{DISPATCH_LAG_PREMISE} is incomplete, so unknown: {}",
                        q.detail
                    ));
                } else if let Some(m) = on_set.iter().map(|t| t.longest_ns).max()
                    && m > stated
                {
                    why.push(format!(
                        "a thread on it waited {:.3} ms while a CPU of its set ran less urgent \
                         work or nothing, past the stated dispatch lag of {:.3} ms",
                        m as f64 / MS,
                        stated as f64 / MS
                    ));
                    observed = Some(m);
                }
            }
            if let Some(q) = irq {
                why.extend(judge_interrupts(q, facts, set, self.clock));
            }
            if why.is_empty() {
                continue;
            }
            // The claims at the run's lag, where the lag alone was past.
            let figures = (observed.is_some() && why.len() == 1).then(|| {
                let tasks: Vec<cluster::LevelTask> = facts
                    .tasks
                    .iter()
                    .map(|t| cluster::LevelTask {
                        level: t.level as u32,
                        cost: t.cost,
                        period: t.period,
                        jitter: t.jitter,
                    })
                    .collect();
                let irq: Vec<cluster::IrqSource> = facts
                    .cluster
                    .irq
                    .iter()
                    .flatten()
                    .map(|s| cluster::IrqSource {
                        name: s.name.clone(),
                        cost: s.cost,
                        period: s.period,
                        jitter: s.jitter,
                        response: s.r,
                    })
                    .collect();
                cluster::global_fp_lag_irq(
                    facts.cluster.cpus as u32,
                    &tasks,
                    observed
                        .map_or(0, |m| self.clock.cpu(m))
                        .max(facts.cluster.lag.unwrap_or(0)),
                    &irq,
                )
            });
            refuted.insert(
                set.clone(),
                (
                    format!("is refuted on {window}: {}", why.join("; ")),
                    figures,
                ),
            );
        }
        for b in self.paths.iter_mut().flat_map(|p| p.cluster.iter_mut()) {
            let Some((why, figures)) = refuted.get(&b.set) else {
                continue;
            };
            let figure = match figures.as_ref().and_then(|f| f.get(b.task)) {
                Some(Some(r)) => format!(
                    "; at that lag its claim would be {:.3} ms, a figure of this run, not a \
                     bound",
                    *r as f64 / MS
                ),
                Some(None) => "; at that lag it has no claim at all".into(),
                None => String::new(),
            };
            b.refuted = Some(format!("{why}{figure}"));
        }
    }

    /// What the plan does not keep. A warning and never an error: a response
    /// time is an upper bound, so one past its limit shows that the limit is
    /// not proved, not that it will be missed.
    /// The certificates as JSON Lines, ros-contract's `rta-check` format,
    /// each written by ros-contract's certificate crate. `Err` names a case
    /// the crate refused to write: a mapping bug, since every case here is
    /// meant to be well formed, and no case of the plan is then checked.
    pub fn certificates(&self) -> Result<String, cert_line::Refused> {
        use cert_line::CertLine;
        let mut out = String::new();
        let mut put = |c: &dyn CertLine| -> Result<(), cert_line::Refused> {
            out += &c.line()?;
            // #31: each line reads back as the case that wrote it.
            #[cfg(test)]
            if let Err(e) = cert_line::round_trip(c) {
                panic!("{e}");
            }
            out.push('\n');
            Ok(())
        };
        for (c, _) in &self.cases {
            put(c)?;
        }
        // Each system judged jointly (format 13), and its routes in a format
        // 7 copy, since format 13 takes none.
        for (s, _) in &self.systems {
            if !s.streams.is_empty() {
                put(&s.plain_joint())?;
            }
            if let Some(copy) = s.routes_copy() {
                put(&copy)?;
            }
        }
        // Each system restated from its own claims (#206).
        for r in &self.restated {
            if let Ok(r) = &r.system {
                put(&r.system)?;
            }
        }
        // Each system's stream trees (format 21, #663).
        for (t, _) in &self.trees {
            put(t)?;
        }
        for (c, _) in &self.pool_twins {
            put(c)?;
        }
        for (c, _) in &self.pool_cases {
            put(c)?;
        }
        for (c, _) in &self.below_cases {
            put(c)?;
        }
        for (_, c) in &self.clusters {
            if let Ok((case, _, _)) = c
                && !case.claims.is_empty()
            {
                put(case)?;
            }
        }
        Ok(out)
    }

    /// The systems whose CPUs messages join. One with no stream is for its
    /// routes alone (#681), and its claims are answered in `cases`.
    fn joined_by_streams(&self) -> impl Iterator<Item = &(SystemCase, Vec<Vec<String>>)> {
        self.systems.iter().filter(|(s, _)| !s.streams.is_empty())
    }

    /// Every case, each with the callback of each task: those written alone,
    /// then those of each system.
    pub fn all_cases(&self) -> impl Iterator<Item = (&Case, &Vec<String>)> {
        let alone = self.cases.iter().map(|(c, n)| (c, n));
        let systems = self
            .joined_by_streams()
            .flat_map(|(s, names)| s.cases.iter().zip(names));
        alone.chain(systems)
    }

    /// Have ros-contract's Lean checker judge the certificate of every proved bound:
    /// a path is accepted only when every claim of its callbacks is answered
    /// `bounded`. A claim it does not accept makes the path bounded, not
    /// proved, and is an error; with no checker, the closing note says the
    /// plan was not checked.
    ///
    /// Each certificate has [`LEAN_TIMEOUT`]; see [`Self::check_with_lean_within`].
    pub fn check_with_lean(&mut self, checker: &Checker) {
        self.check_with_lean_within(checker, Some(LEAN_TIMEOUT));
    }

    /// [`Self::check_with_lean`] with `limit` for each certificate, or none.
    /// One that takes longer is not checked (#612): its bounds stay bounded,
    /// never proved, and it is no rejection.
    pub fn check_with_lean_within(
        &mut self,
        checker: &Checker,
        limit: Option<std::time::Duration>,
    ) {
        self.check_with_lean_by(checker, &|_| limit);
    }

    /// [`Self::check_with_lean`] with the limit `limit_of` gives each
    /// certificate's line.
    fn check_with_lean_by(&mut self, checker: &Checker, limit_of: &LimitOf) {
        if !self
            .paths
            .iter()
            .any(|p| matches!(p.kind, Kind::Proved { .. }) || p.message == Some(Message::Claimed))
            && !((self.restated.iter().any(|r| r.system.is_ok()) || !self.trees.is_empty())
                && self.paths.iter().any(|p| p.message.is_some()))
            && self.pool_twins.is_empty()
            && self.pool_cases.is_empty()
            && self.below_cases.is_empty()
            && self.routes.is_empty()
            && !self
                .clusters
                .iter()
                .any(|(_, c)| c.as_ref().is_ok_and(|(k, _, _)| !k.claims.is_empty()))
        {
            self.checker = Some(CheckerRun::NothingToCheck);
            return;
        }
        let exe = match checker {
            Checker::Absent(why) => {
                self.checker = Some(CheckerRun::NotRun(why.clone()));
                self.lean = Some(format!(
                    "Lean: the certificates of this plan were not checked ({why}), so no bound \
                     is reported as accepted"
                ));
                return;
            }
            Checker::Found(exe) => exe,
        };
        let input = match self.certificates() {
            Ok(input) => input,
            Err(e) => {
                self.checker = Some(CheckerRun::NotRun(e.to_string()));
                self.lean_rejected.push(("rta-check".into(), e.to_string()));
                self.lower_proved("a certificate could not be written");
                return;
            }
        };
        let Checked {
            answers,
            assumed,
            routes: route_answers,
            joint,
            unchecked,
            unreadable,
            refused,
        } = match run_checker_by(exe, &input, limit_of) {
            Ok(a) => a,
            Err(e) => {
                self.checker = Some(CheckerRun::NotRun(format!(
                    "{} could not be run: {e}",
                    exe.display()
                )));
                self.lean_rejected
                    .push(("rta-check".into(), format!("{}: {e}", exe.display())));
                self.lower_proved("ros-contract's Lean checker could not be run");
                return;
            }
        };
        self.checker = Some(CheckerRun::Ran(exe.clone()));
        // A case the checker refused gives its claims no answer, so they are
        // not accepted; the others are judged as usual (#609). A checker
        // built from another ros-contract revision may not know the format:
        // the message names the tag the cases are for.
        for (id, why) in refused {
            let id = id.unwrap_or_else(|| "rta-check".into());
            self.lean_rejected.push((
                id.clone(),
                format!(
                    "ros-contract's Lean checker refused case {id}: {why} (the cases are written \
                     for ros-contract {}; a checker of another tag may not read them)",
                    crate::producer::RLM_TAG
                ),
            ));
        }
        // A certificate whose answer does not read: one error, naming it
        // (#31). Its claims read as not checked, below.
        for (id, why) in unreadable {
            self.lean_rejected.push((
                id.clone(),
                format!(
                    "ros-contract's answer reader could not read the checker's answer to \
                     certificate {id}: {why} (the cases are written for ros-contract {})",
                    crate::producer::RLM_TAG
                ),
            ));
        }
        self.joint = joint;
        // What the checker said of a claim. One it had no time for is not
        // refused.
        let said = |id: &str, task: usize| -> String {
            match answers.get(&(id.to_string(), task)) {
                Some(a) => a.clone(),
                None => match unchecked.get(id) {
                    Some(words) => words.clone(),
                    None => "no answer".into(),
                },
            }
        };
        // Each cluster's claims (format 12): bounded only all together.
        for (set, c) in &self.clusters {
            let Ok((case, _, _)) = c else { continue };
            if unchecked.contains_key(&case.id) {
                continue;
            }
            let bounded = case
                .claims
                .iter()
                .filter(|k| {
                    answers
                        .get(&(case.id.clone(), ix(k.task)))
                        .is_some_and(|a| a == "bounded")
                })
                .count();
            self.cluster_answers
                .insert(set.clone(), (bounded, case.claims.len()));
        }
        for b in self.paths.iter_mut().flat_map(|p| p.cluster.iter_mut()) {
            if !matches!(b.state, ClusterState::Unchecked(_)) {
                continue;
            }
            let Some((_, Ok((case, _, assumed)))) = self.clusters.iter().find(|(s, _)| s == &b.set)
            else {
                continue;
            };
            if let Some(words) = unchecked.get(&case.id) {
                b.state = ClusterState::Unchecked(words.clone());
            } else if let (Some(&(bounded, claims)), Some(claim)) = (
                self.cluster_answers.get(&b.set),
                case.claims.iter().find(|k| ix(k.task) == b.task),
            ) {
                b.state = ClusterState::Answered {
                    bounded,
                    claims,
                    claim: claim.r,
                    assumed: assumed.clone(),
                };
            }
        }
        // (callback, answer)
        let mut by_callback: BTreeMap<&str, String> = BTreeMap::new();
        for (case, names) in &self.cases {
            for claim in &case.claims {
                let answer = said(&case.id, ix(claim.task));
                if let Some(n) = names.get(ix(claim.task)) {
                    // A callback stated as several tasks (`split_timers`) is
                    // answered by the least of them: `bounded` only where all are.
                    keep_least(&mut by_callback, n, answer);
                }
            }
        }
        // A system's answers (#234, format 6): a claim beside a message is
        // proved where the streams its releases need hold. A claim that only
        // a stream can prove keeps its arithmetic answer (its `-given` twin)
        // in `by_callback`.
        let mut by_stream: BTreeMap<&str, String> = BTreeMap::new();
        // The callbacks whose answer in `by_callback` came from a system.
        let mut from_systems: BTreeSet<&str> = BTreeSet::new();
        for (system, names) in self.systems.iter().filter(|(s, _)| !s.streams.is_empty()) {
            for (case, names) in system.cases.iter().zip(names) {
                for claim in &case.claims {
                    let answer = said(&case.id, ix(claim.task));
                    if let Some(n) = names.get(ix(claim.task)) {
                        // The least of a callback's tasks (`split_timers`).
                        keep_least(&mut by_stream, n, answer.clone());
                        // A case's answer stands; among a system's tasks
                        // for one callback, the least.
                        if !by_callback.contains_key(n.as_str()) {
                            from_systems.insert(n);
                        }
                        if from_systems.contains(n.as_str()) {
                            keep_least(&mut by_callback, n, answer);
                        }
                    }
                }
            }
            for (id, k, what) in &assumed {
                if id != &system.id {
                    continue;
                }
                let Some(st) = system.streams.get(*k) else {
                    continue;
                };
                let name = |e: &certificate::End| {
                    names
                        .get(ix(e.case))
                        .and_then(|n| n.get(ix(e.task)))
                        .cloned()
                        .unwrap_or_default()
                };
                self.streams_assumed.push(format!(
                    "the messages of {} reach {} {what}",
                    name(&st.producer),
                    name(&st.consumer)
                ));
            }
        }
        // A path bounded only because a message releases one of its
        // callbacks (`Message::Claimed`) is proved where the system proves
        // each of them.
        for p in &mut self.paths {
            let (Kind::Bounded { row, .. }, Some(Message::Claimed)) = (&p.kind, p.message) else {
                continue;
            };
            let row = *row;
            let proved = !p.callbacks.is_empty()
                && p.callbacks
                    .iter()
                    .all(|c| by_stream.get(c.as_str()).is_some_and(|a| a == "bounded"));
            if proved {
                p.kind = Kind::Proved { row };
                p.message = None;
            }
        }
        // What is left is asked of the system restated from its own claims
        // (#206): a path is proved where the streams hold jointly there and
        // each of its callbacks is bounded there within what is reported.
        for sys in &self.restated {
            let Ok(restated) = &sys.system else { continue };
            let id = &restated.system.id;
            if !self.joint.iter().any(|(i, j)| i == id && j == "holds") {
                continue;
            }
            let mut certified: BTreeMap<&str, Ns> = BTreeMap::new();
            // A callback stated as several tasks (`split_timers`) is
            // certified only where every one of them is.
            let mut refused: BTreeSet<&str> = BTreeSet::new();
            for (case, names) in restated.system.cases.iter().zip(&sys.names) {
                for claim in &case.claims {
                    if said(&case.id, ix(claim.task)) != "bounded" {
                        if let Some(n) = names.get(ix(claim.task)) {
                            refused.insert(n);
                        }
                        continue;
                    }
                    let Some(n) = names.get(ix(claim.task)) else {
                        continue;
                    };
                    // A timer's claim runs from when it was set, its reported
                    // bound from the timer's own time (#220).
                    let task = &case.facts.tasks[ix(claim.task)];
                    let late = task
                        .set_late
                        .as_ref()
                        .map_or(0, |l| task.jitter.saturating_sub(l.base_jitter));
                    certified.insert(n, claim.r.saturating_add(late));
                }
            }
            certified.retain(|n, _| !refused.contains(n));
            let mut proved_one = false;
            for p in &mut self.paths {
                let (Kind::Bounded { row, .. }, Some(_), Outcome::Bounded(_)) =
                    (&p.kind, p.message, &p.outcome)
                else {
                    continue;
                };
                let row = *row;
                let Some(bounds) = p
                    .callbacks
                    .iter()
                    .map(|c| {
                        Some((
                            *certified.get(c.as_str())?,
                            *self.before_wake.get(c.as_str())?,
                        ))
                    })
                    .collect::<Option<Vec<(Ns, Ns)>>>()
                    .filter(|b| !b.is_empty())
                else {
                    continue;
                };
                p.restated = bounds
                    .iter()
                    .map(|(c, _)| c.saturating_add(self.wake))
                    .max();
                if bounds.iter().any(|(c, reported)| c > reported) {
                    continue;
                }
                proved_one = true;
                // No other line claims a bound that counts messages with what
                // sends them, so none can have accepted or refused it.
                if p.message == Some(Message::Unstated) {
                    for c in &p.callbacks {
                        if let Some((n, _)) = certified.get_key_value(c.as_str()) {
                            by_callback.insert(n, "bounded".into());
                        }
                    }
                }
                p.kind = Kind::Proved { row };
                p.message = None;
            }
            if !proved_one {
                continue;
            }
            for (_, k, what) in assumed.iter().filter(|(i, ..)| i == id) {
                let Some(st) = restated.system.streams.get(*k) else {
                    continue;
                };
                let name = |e: &certificate::End| &sys.names[ix(e.case)][ix(e.task)];
                let said = format!(
                    "the messages of {} reach {} {what}",
                    name(&st.producer),
                    name(&st.consumer)
                );
                if !self.streams_assumed.contains(&said) {
                    self.streams_assumed.push(said);
                }
            }
        }
        // What is still left is asked of each system's stream trees (format
        // 21, #663): a path is proved where each of its callbacks' claims is
        // answered `bounded` there, within what is reported. A member's claim
        // is answered from its tree (its `R` at least the tree's `R_m`), the
        // others as format 13 answers them.
        for (tree, names) in &self.trees {
            let mut certified: BTreeMap<&str, Ns> = BTreeMap::new();
            let mut refused: BTreeSet<&str> = BTreeSet::new();
            for (case, names) in tree.cases.iter().zip(names) {
                for claim in &case.claims {
                    let Some(n) = names.get(ix(claim.task)) else {
                        continue;
                    };
                    if said(&case.id, ix(claim.task)) != "bounded" {
                        refused.insert(n);
                        continue;
                    }
                    certified.insert(n, claim.r);
                }
            }
            certified.retain(|n, _| !refused.contains(n));
            for p in &mut self.paths {
                let (Kind::Bounded { row, .. }, Some(_), Outcome::Bounded(_)) =
                    (&p.kind, p.message, &p.outcome)
                else {
                    continue;
                };
                let row = *row;
                let within = !p.callbacks.is_empty()
                    && p.callbacks.iter().all(|c| {
                        let (Some(r), Some(reported)) =
                            (certified.get(c.as_str()), self.before_wake.get(c.as_str()))
                        else {
                            return false;
                        };
                        r <= reported
                    });
                if !within {
                    continue;
                }
                if p.message == Some(Message::Unstated) {
                    for c in &p.callbacks {
                        if let Some((n, _)) = certified.get_key_value(c.as_str()) {
                            by_callback.insert(n, "bounded".into());
                        }
                    }
                }
                p.kind = Kind::Proved { row };
                p.message = None;
                p.by_tree = Some(tree.id.clone());
            }
        }
        // A pool's serialised core: arithmetic only, the pool stays bounded
        // (#35, ros-contract #172). A claim refused is the engine's error.
        let mut pool = (0, 0);
        for (case, names) in &self.pool_twins {
            for claim in &case.claims {
                let answer = said(&case.id, ix(claim.task));
                pool.1 += 1;
                if answer == "bounded" {
                    pool.0 += 1;
                    continue;
                }
                if is_not_checked(&answer) {
                    continue;
                }
                let name = names.get(ix(claim.task)).cloned().unwrap_or_default();
                self.lean_rejected.push((
                    case.id.clone(),
                    format!(
                        "{name}: ros-contract's Lean checker did not accept the arithmetic of its \
                         bound on its executor's serialised core ({answer})"
                    ),
                ));
            }
        }
        self.pool_arithmetic = pool;
        // Each pool case: every job answered alike (format 11).
        let mut certified = 0;
        for (case, names) in &self.pool_cases {
            let said: Vec<String> = (0..names.len()).map(|k| said(&case.id, k)).collect();
            let verdict = if said.iter().all(|a| a == "bounded") {
                certified += 1;
                PoolVerdict::Certified { r: case.claim.r }
            } else if said.iter().any(|a| a == "not_shown") {
                PoolVerdict::NotShown
            } else {
                PoolVerdict::Unknown(
                    said.into_iter()
                        .find(|a| a != "bounded")
                        .unwrap_or_default(),
                )
            };
            if let PoolVerdict::Certified { r } = verdict {
                for p in &mut self.paths {
                    if !p.callbacks.is_empty()
                        && p.callbacks.iter().all(|c| names.contains(c))
                        && let Kind::Bounded { why, .. } = &mut p.kind
                    {
                        why.push_str(&format!(
                            "; certified within {} ms by ros-contract's checker for its pool \
                             (format 11), never proved: {POOL_CASE_ASSUMES}",
                            r as f64 / MS
                        ));
                    }
                }
            }
            self.pool_verdicts
                .push((case.facts.pool.thread.clone(), verdict));
        }
        // #694: where each pool's `confined` came from, on its paths.
        for (case, names) in &self.pool_cases {
            let note = self
                .pool_confined
                .get(&case.facts.pool.thread)
                .cloned()
                .unwrap_or_else(|| "confined: stated, no run".to_string());
            for p in &mut self.paths {
                if !p.callbacks.is_empty()
                    && p.callbacks.iter().all(|c| names.contains(c))
                    && let Kind::Bounded { why, .. } = &mut p.kind
                    && why.contains("(format 11)")
                {
                    why.push_str(&format!(" ({note})"));
                }
            }
        }
        // Each core below a pool (format 14): its claims hold jointly, each
        // answered only where its pool is bounded.
        let mut below = (0, 0);
        let mut below_refused = Vec::new();
        for (case, names) in &self.below_cases {
            below.1 += 1;
            let said: Vec<(usize, String)> = case
                .core
                .claims
                .iter()
                .map(|c| {
                    let a = said(&case.id, ix(c.task));
                    (ix(c.task), a)
                })
                .collect();
            if said.iter().all(|(_, a)| a == "bounded") {
                below.0 += 1;
                for c in &case.core.claims {
                    if let Some(n) = names.get(ix(c.task)) {
                        self.below_certified.insert(n.clone(), c.r);
                    }
                }
                continue;
            }
            let refused: Vec<String> = said
                .iter()
                .filter(|(_, a)| a != "bounded")
                .map(|(k, a)| format!("{}: {a}", names.get(*k).cloned().unwrap_or_default()))
                .collect();
            below_refused.push(format!("{}'s case: {}", case.id, refused.join(", ")));
        }
        for p in &mut self.paths {
            let Some(r) = p
                .callbacks
                .iter()
                .map(|c| self.below_certified.get(c).copied())
                .collect::<Option<Vec<Ns>>>()
                .and_then(|rs| rs.into_iter().max())
            else {
                continue;
            };
            if p.callbacks.is_empty() {
                continue;
            }
            if let Kind::Bounded { why, .. } = &mut p.kind {
                // The certified bound is the one printed where it is the
                // looser: its charge is the checker's, not this analysis's.
                let own = match p.outcome {
                    Outcome::Bounded(x) => Some(x),
                    _ => None,
                };
                if own.is_some_and(|x| x < r) {
                    p.outcome = Outcome::Bounded(r);
                    why.push_str(&format!(
                        "; {} ms as certified by ros-contract's checker below its CPU's pool \
                         (format 14), never proved, where this analysis found {} ms: \
                         {POOL_CASE_ASSUMES}",
                        r as f64 / MS,
                        own.unwrap_or_default() as f64 / MS
                    ));
                } else {
                    why.push_str(&format!(
                        "; certified within {} ms by ros-contract's checker below its CPU's \
                         pool (format 14), never proved: {POOL_CASE_ASSUMES}",
                        r as f64 / MS
                    ));
                }
            }
        }
        // Of proved bounds, and of those with a message on their CPU.
        let (mut accepted, mut claimed) = ([0, 0], [0, 0]);
        for p in &mut self.paths {
            let (row, of) = match (&p.kind, p.message) {
                (Kind::Proved { row }, _) => (*row, 0),
                (Kind::Bounded { row, .. }, Some(Message::Claimed)) => (*row, 1),
                _ => continue,
            };
            let answered: Vec<(&String, Option<&String>)> = p
                .callbacks
                .iter()
                .map(|c| (c, by_callback.get(c.as_str())))
                .collect();
            claimed[of] += answered.len();
            let refused: Vec<String> = answered
                .iter()
                .filter(|(_, a)| a.is_some_and(|a| a != "bounded") || a.is_none())
                .map(|(c, a)| format!("{c}: {}", a.map_or("no claim", |a| a.as_str())))
                .collect();
            if refused.is_empty() {
                p.lean = true;
                accepted[of] += answered.len();
                continue;
            }
            // Not refused: the checker had no time for it (#612), or its
            // answer does not read (#31).
            if answered
                .iter()
                .all(|(_, a)| a.is_some_and(|a| *a == "bounded" || is_not_checked(a)))
            {
                let not_checked = answered
                    .iter()
                    .filter_map(|(_, a)| *a)
                    .find(|a| is_not_checked(a))
                    .cloned()
                    .unwrap_or_default();
                let why = match &p.kind {
                    Kind::Bounded { why, .. } => {
                        format!("{why}; its certificate was {not_checked}")
                    }
                    _ => format!("its certificate was {not_checked}"),
                };
                p.kind = Kind::Bounded { row, why };
                continue;
            }
            self.lean_rejected.push((
                format!("nodes.{}.paths.{}", p.node, p.path),
                format!(
                    "{}/{}: ros-contract's Lean checker did not accept its certificate ({})",
                    p.node,
                    p.path,
                    refused.join(", ")
                ),
            ));
            p.kind = Kind::Bounded {
                row,
                why: format!(
                    "REFUSED: ros-contract's Lean checker did not accept its certificate ({})",
                    refused.join(", ")
                ),
            };
        }
        let mut note = format!(
            "Lean: ros-contract's checker ({}) accepted {} of {} claims of the proved bounds",
            exe.display(),
            accepted[0],
            claimed[0]
        );
        if claimed[1] > 0 {
            note += &format!(
                ", and the arithmetic of {} of {} claims beside a message",
                accepted[1], claimed[1]
            );
        }
        if pool.1 > 0 {
            note += &format!(
                ", and the arithmetic of {} of {} claims of a multi-threaded executor serialised \
                 onto one CPU, an arithmetic check only: the reduction to that core is proved \
                 for a work-conserving executor (ros-contract's pool_serialised_sound), which \
                 is pinned, not proved, for play_launch's pinned container and assumed of \
                 rclcpp's, and no executor whose callbacks can be starved has a bound (#572)",
                pool.0, pool.1
            );
        }
        if !self.pool_cases.is_empty() || !self.pool_unwritten.is_empty() {
            note += &format!(
                ", and {certified} of {} pools of play_launch's pinned executor certified by its \
                 pool case (format 11), never proved: {POOL_CASE_ASSUMES}",
                self.pool_cases.len() + self.pool_unwritten.len()
            );
            for (thread, v) in &self.pool_verdicts {
                let source = self
                    .pool_confined
                    .get(thread)
                    .cloned()
                    .unwrap_or_else(|| "confined: stated, no run".to_string());
                note += &format!("; {thread}'s {source}");
                match v {
                    PoolVerdict::Certified { .. } => {}
                    PoolVerdict::NotShown => {
                        note +=
                            &format!("; {thread}'s case: its arithmetic does not show the bound")
                    }
                    PoolVerdict::Unknown(why) => note += &format!("; {thread}'s case: {why}"),
                }
            }
            for (thread, why) in &self.pool_unwritten {
                note += &format!("; {thread}'s case is not written: it needs {why}");
            }
        }
        if below.1 > 0 || !self.below_unwritten.is_empty() {
            note += &format!(
                ", and {} of {} cores below such a pool certified with its charge (format 14)",
                below.0,
                below.1 + self.below_unwritten.len()
            );
            for r in &below_refused {
                note += &format!("; {r}");
            }
            for (core, why) in &self.below_unwritten {
                note += &format!("; {core} is not written: {why}");
            }
        }
        let mut by_words: BTreeMap<&str, Vec<&str>> = BTreeMap::new();
        for (id, words) in &unchecked {
            by_words.entry(words).or_default().push(id);
        }
        for (words, ids) in by_words {
            note += &format!(", and these certificates were {words}: {}", ids.join(", "));
        }
        note += &self.judge_routes(&route_answers, &answers, &unchecked);
        self.lean = Some(note);
    }

    /// The most messages that can wait at once in the queue of `callback`'s
    /// subscription, from every publisher: its tasks' arrivals over their
    /// claimed bounds and the wake-up before each run, which a message waits
    /// through as well. `accepted` says whether a claim was; `None` asks for
    /// the analysis' own figure. `Err` says what it needs.
    fn waiting(&self, callback: &str, accepted: Option<Accepted<'_>>) -> Result<u64, String> {
        let cases = self
            .systems
            .iter()
            .flat_map(|(s, names)| s.cases.iter().zip(names))
            .chain(self.cases.iter().map(|(c, names)| (c, names)));
        // A callback is on one CPU, so in one case (which `systems` and
        // `cases` may both hold): a task per release.
        for (case, names) in cases {
            let tasks: Vec<usize> = (0..names.len())
                .filter(|&i| certificate::split_base(&names[i]) == callback)
                .collect();
            if tasks.is_empty() {
                continue;
            }
            let mut releases = Vec::new();
            for i in tasks {
                let task = &case.facts.tasks[i];
                if task.releases == Some(certificate::Releases::Unproved) {
                    return Err("how often a message reaches it is not known".into());
                }
                let claim = case
                    .claims
                    .iter()
                    .find(|c| ix(c.task) == i)
                    .filter(|c| accepted.is_none_or(|ok| ok(&case.id, c.task)))
                    .ok_or("a response bound of its callback is not certified")?;
                releases.push((
                    Arrival {
                        period: task.period,
                        jitter: task.jitter,
                    },
                    claim.r.saturating_add(self.wake),
                ));
            }
            return most_waiting(&releases)
                .ok_or_else(|| "how often a message reaches it is not known".into());
        }
        Err("its callback has no certificate".into())
    }

    /// Whether `callback`'s queue holds every message that can wait in it.
    fn queue_of(&self, callback: &str, accepted: Accepted<'_>) -> QueueDepth {
        let depth = self.queue_depths.get(callback).map_or_else(
            || Err("it is not a subscription's queue".into()),
            |(depth, _)| depth.clone(),
        );
        QueueDepth::of(self.waiting(callback, Some(accepted)), depth)
    }

    /// What the checker said of each chain's route (format 7, #372), and the
    /// closing note's words for it.
    ///
    /// Format 7's total is the sum of the `R` each task's claim states and the
    /// `dmax` each stream states: the checker adds what it is given and
    /// analyses nothing itself. So a total other than the one written
    /// ([`RouteCase::total`]) means the route is not the one written, and is an
    /// error, as is a route stated against its streams (`no_stream`,
    /// `not_from`). `exceeds` at the written total, where the engine's own
    /// total fits, is a warning: the claims round each bound up to a whole
    /// nanosecond and a stream's `dmax` is its sender's delivery, which can
    /// differ from the link's transport the engine charges. A task the checker
    /// did not bound, or a stream that does not hold, leaves the chain bounded
    /// and names it. A chain is proved only where its route is certified and
    /// every hop's bound is proved.
    ///
    /// A route in a certificate the checker did not check (`unchecked`: no
    /// time for it, or an answer that does not read) is not answered, and no
    /// error of its own.
    fn judge_routes(
        &mut self,
        answers: &RouteAnswers,
        claims: &Answers,
        unchecked: &BTreeMap<String, String>,
    ) -> String {
        let mut count = [0usize; 4]; // certified, exceeds, unknown, not written
        let mut silent = [0usize; 4]; // the same, of the hazards' silence starts
        let routes = std::mem::take(&mut self.routes);
        for rc in &routes {
            let (system, names) = &self.systems[rc.system];
            let chain = &self.chains[rc.chain];
            let name = |e: &certificate::End| names[ix(e.case)][ix(e.task)].clone();
            let (at, subject) = match rc.silence.map(|i| &self.silences[i].hazard) {
                Some(h) => (format!("hazards.{h}"), format!("hazard '{h}'")),
                None => (
                    format!("event_chains.{}", chain.name),
                    format!("event chain '{}'", chain.name),
                ),
            };
            let kind = if rc.legs { "chain" } else { "route" };
            let line = answers.get(&(certificate::routes_id(&system.id), kind, rc.route));
            let total = line.and_then(|v| v["total"].as_u64());
            let verdict = match line.map(|v| &v["answer"]) {
                None if unchecked.contains_key(&certificate::routes_id(&system.id)) => {
                    RouteVerdict::Unknown(unchecked[&certificate::routes_id(&system.id)].clone())
                }
                None => {
                    self.lean_rejected.push((
                        at,
                        format!("{subject}: ros-contract's Lean checker gave its route no answer"),
                    ));
                    RouteVerdict::Unknown("no answer".into())
                }
                Some(serde_json::Value::String(a)) if total.is_some_and(|t| t != rc.total) => {
                    self.lean_rejected.push((
                        at,
                        format!(
                            "{subject}: ros-contract's Lean checker summed its route to \
                             {:.3} ms ({a}), where the claims and deliveries written sum to \
                             {:.3} ms",
                            total.unwrap_or_default() as f64 / MS,
                            rc.total as f64 / MS
                        ),
                    ));
                    RouteVerdict::Unknown(format!("its total differs ({a})"))
                }
                Some(serde_json::Value::String(a)) if a == "certified" => {
                    let lossless = line
                        .and_then(|v| v["assumed"]["lossless"].as_array())
                        .into_iter()
                        .flatten()
                        .filter_map(|k| system.streams.get(k.as_u64()? as usize))
                        .map(|s| format!("{} to {}", name(&s.producer), name(&s.consumer)))
                        .chain(
                            line.and_then(|v| v["assumed"]["lossless_cache"].as_array())
                                .into_iter()
                                .flatten()
                                .filter_map(|k| {
                                    system.cache_streams.as_deref()?.get(k.as_u64()? as usize)
                                })
                                .map(|s| {
                                    format!(
                                        "{} to {} (its cache {})",
                                        name(&s.producer),
                                        name(&s.consumer),
                                        s.endpoint
                                    )
                                }),
                        )
                        .chain(
                            line.and_then(|v| v["assumed"]["lossless_curve"].as_array())
                                .into_iter()
                                .flatten()
                                .filter_map(|k| {
                                    system.curve_streams.as_deref()?.get(k.as_u64()? as usize)
                                })
                                .map(|s| {
                                    format!(
                                        "{} to {}, none coalesced either",
                                        name(&s.producer),
                                        name(&s.consumer)
                                    )
                                }),
                        )
                        .collect();
                    let legs = line
                        .and_then(|v| v["assumed"]["legs"].as_array())
                        .into_iter()
                        .flatten()
                        .map(|l| {
                            format!(
                                "{} within {:.3} ms",
                                l["from_out"].as_str().unwrap_or("?"),
                                l["bound"].as_u64().unwrap_or_default() as f64 / MS
                            )
                        })
                        .collect();
                    // Each cache's reader, whose tick gap is written as its
                    // nominal period: no drift of its clock is measured (#583).
                    let clocks = (!rc.legs)
                        .then(|| system.route_list().get(rc.route))
                        .flatten()
                        .and_then(|r| r.hops.as_deref())
                        .into_iter()
                        .flatten()
                        .filter_map(|h| match h {
                            certificate::Hop::Cache(k) => {
                                system.cache_streams.as_deref()?.get(ix(*k))
                            }
                            certificate::Hop::Stream(_) | certificate::Hop::Curve(_) => None,
                        })
                        .map(|c| name(&c.consumer))
                        .collect::<Vec<_>>();
                    // A silence's watchdog ticks on that clock too.
                    let clocks = rc
                        .silence
                        .and_then(|_| system.route_list().get(rc.route))
                        .map(|r| name(&r.start))
                        .into_iter()
                        .chain(clocks)
                        // The system is in that clock, and a stated drift is
                        // off its bound (#680).
                        .filter(|_| chain.clock.drift.is_none())
                        .collect();
                    // Each curve hop's ends (format 22, #679).
                    let curves = (!rc.legs)
                        .then(|| system.route_list().get(rc.route))
                        .flatten()
                        .and_then(|r| r.hops.as_deref())
                        .into_iter()
                        .flatten()
                        .filter_map(|h| match h {
                            certificate::Hop::Curve(k) => {
                                system.curve_streams.as_deref()?.get(ix(*k))
                            }
                            _ => None,
                        })
                        .map(|c| (name(&c.producer), name(&c.consumer)))
                        .collect();
                    // Each queue a message of the route waits in (#674). The
                    // route's own copy of a claim is the one that counts.
                    let accepted = |case: &str, task: u64| {
                        claims
                            .get(&(certificate::routes_id(case), ix(task)))
                            .is_some_and(|a| a == "bounded")
                    };
                    let on = |k: &str| {
                        line.and_then(|v| v["assumed"][k].as_array())
                            .into_iter()
                            .flatten()
                            .filter_map(|k| Some(k.as_u64()? as usize))
                            .collect::<Vec<_>>()
                    };
                    let first = rc
                        .entry
                        .and_then(|_| entry_link(chain))
                        .and_then(|_| route_start(system, rc))
                        .map(|e| name(&e));
                    let streams = on("lossless")
                        .into_iter()
                        .filter_map(|k| Some(name(&system.streams.get(k)?.consumer)));
                    let curved = on("lossless_curve").into_iter().filter_map(|k| {
                        Some(name(&system.curve_streams.as_deref()?.get(k)?.consumer))
                    });
                    let mut queues: Vec<(String, QueueDepth)> = Vec::new();
                    for c in first.into_iter().chain(streams).chain(curved) {
                        let c = certificate::split_base(&c).to_string();
                        if queues.iter().all(|(q, _)| *q != c) {
                            let q = self.queue_of(&c, &accepted);
                            queues.push((c, q));
                        }
                    }
                    for k in on("lossless_cache") {
                        let Some(c) = system.cache_streams.as_deref().and_then(|l| l.get(k)) else {
                            continue;
                        };
                        queues.push((
                            c.endpoint.clone(),
                            QueueDepth::Unknown {
                                most: None,
                                why: "it is read as a cache, and only a queue whose callback \
                                      runs once per message is counted"
                                    .into(),
                            },
                        ));
                    }
                    RouteVerdict::Certified {
                        total: rc.total + rc.entry.unwrap_or_default(),
                        proved: false,
                        entry: rc.entry.and_then(|ns| {
                            let (from, to, _) = entry_link(chain)?;
                            Some(format!("{from} to {to} within {:.3} ms", ns as f64 / MS))
                        }),
                        lossless,
                        legs,
                        clocks,
                        curves,
                        queues,
                    }
                }
                Some(serde_json::Value::String(a)) if a == "exceeds" => RouteVerdict::Exceeds {
                    total: rc.total + rc.entry.unwrap_or_default(),
                },
                Some(serde_json::Value::Object(o)) if o.contains_key("unknown") => {
                    // Format 10 names the route at fault: `{segment, why}`.
                    let segment = o["unknown"]["segment"].as_u64();
                    let why = match segment {
                        Some(_) => &o["unknown"]["why"],
                        None => &o["unknown"],
                    };
                    let in_segment = |w: String| match segment {
                        Some(i) => format!("{w} (in its route {i})"),
                        None => w,
                    };
                    let stream = |k: &serde_json::Value| {
                        k.as_u64()
                            .and_then(|k| system.streams.get(k as usize))
                            .map(|s| format!("{} to {}", name(&s.producer), name(&s.consumer)))
                            .unwrap_or_else(|| k.to_string())
                    };
                    let unbounded = why
                        .get("not_bounded")
                        .or_else(|| why.get("silence").and_then(|s| s.get("not_bounded")));
                    if let Some(e) = unbounded {
                        let end = certificate::End {
                            case: e["case"].as_u64().unwrap_or_default(),
                            task: e["task"].as_u64().unwrap_or_default(),
                        };
                        RouteVerdict::Unknown(in_segment(format!(
                            "the checker did not bound {}",
                            names
                                .get(ix(end.case))
                                .and_then(|n| n.get(ix(end.task)))
                                .cloned()
                                .unwrap_or_default()
                        )))
                    } else if let Some(k) = why.get("entry").and_then(|e| e.get("not_held")) {
                        RouteVerdict::Unknown(format!(
                            "the stream its input enters by, {}, does not hold",
                            stream(k)
                        ))
                    } else if let Some(k) = why.get("not_held") {
                        RouteVerdict::Unknown(in_segment(format!(
                            "the stream {} does not hold",
                            stream(k)
                        )))
                    } else {
                        self.lean_rejected.push((
                            at,
                            format!(
                                "{subject}: its route was written against its streams, and \
                                 ros-contract's Lean checker refused it ({why})"
                            ),
                        ));
                        RouteVerdict::Unknown(format!("refused ({why})"))
                    }
                }
                Some(other) => {
                    self.lean_rejected.push((
                        at,
                        format!(
                            "{subject}: ros-contract's Lean checker answered its route {other}"
                        ),
                    ));
                    RouteVerdict::Unknown(other.to_string())
                }
            };
            let verdict = match verdict {
                RouteVerdict::Certified {
                    total,
                    entry,
                    lossless,
                    legs,
                    clocks,
                    curves,
                    queues,
                    ..
                } => {
                    // A stated leg is never checked, so a chain through one
                    // is never proved.
                    let proved = legs.is_empty()
                        && !rc.legs
                        && chain.hops.iter().all(|(n, p)| {
                            self.paths.iter().any(|x| {
                                &x.node == n
                                    && &x.path == p
                                    && x.lean
                                    && matches!(x.kind, Kind::Proved { .. })
                            })
                        })
                        // The credit lag is a claim too: its callback's.
                        && rc.silence.is_none_or(|i| {
                            self.silences[i].start.as_ref().is_ok_and(|s| {
                                let mut of = self
                                    .paths
                                    .iter()
                                    .filter(|x| x.callbacks.contains(&s.recorder))
                                    .peekable();
                                of.peek().is_some()
                                    && of.all(|x| {
                                        x.lean && matches!(x.kind, Kind::Proved { .. })
                                    })
                            })
                        });
                    RouteVerdict::Certified {
                        total,
                        proved,
                        entry,
                        lossless,
                        legs,
                        clocks,
                        curves,
                        queues,
                    }
                }
                v => v,
            };
            let count = if rc.silence.is_some() {
                &mut silent
            } else {
                &mut count
            };
            count[match &verdict {
                RouteVerdict::Certified { .. } => 0,
                RouteVerdict::Exceeds { .. } => 1,
                _ => 2,
            }] += 1;
            match rc.silence {
                Some(i) => self.silences[i].lean = Some(verdict),
                None => self.chains[rc.chain].lean = Some(verdict),
            }
        }
        self.routes = routes;
        count[3] = self
            .chains
            .iter()
            .filter(|c| matches!(c.lean, Some(RouteVerdict::NotWritten(_))))
            .count();
        silent[3] = self
            .silences
            .iter()
            .filter(|s| s.start.is_err() || matches!(s.lean, Some(RouteVerdict::NotWritten(_))))
            .count();
        let silences = if silent.iter().all(|&n| n == 0) {
            String::new()
        } else {
            format!(
                "; of the hazards' reactions to a silence (format 20), {} certified, {} over \
                 their bound, {} not answered, and {} not written",
                silent[0], silent[1], silent[2], silent[3]
            )
        };
        if count.iter().all(|&n| n == 0) {
            return silences;
        }
        let mut note = format!(
            "; of the event chains' routes (formats 7, 10, 18, 19 and 22), {} certified, {} over their \
             bound, {} not answered, and {} not written",
            count[0], count[1], count[2], count[3]
        );
        // What the certified routes take on trust, together: no message lost
        // on a stream, and each stated leg (#372).
        let (mut lossless, mut legs) = (BTreeSet::new(), BTreeSet::new());
        let mut entries = BTreeSet::new();
        for c in &self.chains {
            if let Some(RouteVerdict::Certified {
                entry,
                lossless: l,
                legs: g,
                ..
            }) = &c.lean
            {
                lossless.extend(l.iter().cloned());
                legs.extend(g.iter().cloned());
                entries.extend(entry.iter().cloned());
            }
        }
        if !lossless.is_empty() || !legs.is_empty() {
            note += "; they assume";
            if !lossless.is_empty() {
                note += &format!(
                    " no message lost from {}",
                    lossless.into_iter().collect::<Vec<_>>().join(", ")
                );
            }
            if !legs.is_empty() {
                note += &format!(
                    "{} that each stated leg holds, which is never checked: {}",
                    if note.ends_with("assume") { "" } else { " and" },
                    legs.into_iter().collect::<Vec<_>>().join(", ")
                );
            }
        }
        if !entries.is_empty() {
            note += &format!(
                "; each chain's input is assumed to reach its first task, and not be lost, which \
                 the checker does not see: {}",
                entries.into_iter().collect::<Vec<_>>().join(", ")
            );
        }
        note + &silences
    }

    fn lower_proved(&mut self, why: &str) {
        for p in &mut self.paths {
            if let Kind::Proved { row } = p.kind {
                p.kind = Kind::Bounded {
                    row,
                    why: why.into(),
                };
            }
        }
    }

    /// The other callbacks whose response time does not settle, for `p`'s row.
    fn unsettled_with(&self, p: &PathResponse) -> String {
        let others: Vec<String> = self
            .paths
            .iter()
            .filter(|o| matches!(o.outcome, Outcome::Unsettled))
            .filter(|o| (&o.node, &o.path) != (&p.node, &p.path))
            .map(|o| format!("{}/{}", o.node, o.path))
            .collect();
        if others.is_empty() {
            String::new()
        } else {
            format!(", together with {}", others.join(", "))
        }
    }

    pub fn diagnostics(&self) -> Vec<Diagnostic> {
        let warning = |rule: &str, path: String, message: String| Diagnostic {
            rule_id: rule.into(),
            severity: Severity::Warning,
            message,
            path,
            span: None,
        };
        let mut out = Vec::new();
        for (node, container) in &self.loose_concurrency {
            out.push(Diagnostic {
                rule_id: "concurrency-exceeds-executor".into(),
                severity: Severity::Info,
                message: format!(
                    "{node} states `concurrency:`, but {container} runs its composables on one \
                     thread, so no two of its paths run at once: they are analysed serialised, \
                     as they run. The claim holds there, loosely; it matters only in a \
                     multi-threaded container"
                ),
                path: format!("nodes.{}.concurrency", node.trim_start_matches('/')),
                span: None,
            });
        }
        for share in &self.shares {
            let cpu = share.cpu.map_or_else(
                || "the CPUs of the real-time threads with no CPU of their own".to_string(),
                |c| format!("CPU {c}"),
            );
            let ms = |ns: Ns| ns as f64 / MS;
            out.push(match &share.verdict {
                ShareVerdict::Starves { most, period } => warning(
                    "best-effort-starved",
                    "overrides".into(),
                    format!(
                        "real-time work on {cpu} can take {} of every {:.0} ms, and the host's \
                         limit on real-time work is off (sched_rt_runtime_us -1), so a \
                         best-effort thread there can get no time at all. Move best-effort work \
                         off it (a CPU partition), or turn the limit on",
                        most.map_or("all".to_string(), |w| format!("{:.2} ms", ms(w))),
                        ms(*period)
                    ),
                ),
                ShareVerdict::Throttled { runtime, period } => warning(
                    "rt-throttle-engages",
                    "overrides".into(),
                    format!(
                        "real-time work on {cpu} can use more than the host's limit on it, \
                         {:.0} ms of every {:.0} ms (sched_rt_runtime_us), so the kernel can \
                         stop a real-time node partway and give the rest of the period to \
                         best-effort threads",
                        ms(*runtime),
                        ms(*period)
                    ),
                ),
                ShareVerdict::Unread => Diagnostic {
                    rule_id: "best-effort-share-unread".into(),
                    severity: Severity::Info,
                    path: "overrides".into(),
                    span: None,
                    message: "what real-time work leaves for best-effort threads is not judged: \
                              the host's limit on real-time work (sched_rt_runtime_us) was not \
                              read. Pass `--host` with the host_model.json of a run on the \
                              target"
                        .into(),
                },
                ShareVerdict::Unbounded { missing } => Diagnostic {
                    rule_id: "best-effort-share-unbounded".into(),
                    severity: Severity::Info,
                    path: "overrides".into(),
                    span: None,
                    message: format!(
                        "what real-time work on {cpu} leaves for best-effort threads is NOT \
                         BOUNDED, and the host's limit on real-time work is off: missing {}",
                        missing.join(", ")
                    ),
                },
            });
        }
        for (path, message) in &self.lean_rejected {
            out.push(Diagnostic {
                rule_id: "response-certificate-rejected".into(),
                severity: Severity::Error,
                message: message.clone(),
                path: path.clone(),
                span: None,
            });
        }
        for p in &self.paths {
            let at = format!("nodes.{}.paths.{}.max_latency", p.node, p.path);
            let reasons = || {
                let parts: Vec<String> = p.shares.iter().take(4).map(share).collect();
                parts.join(", ")
            };
            match &p.outcome {
                Outcome::Overloaded => out.push(warning(
                    "response-time",
                    at,
                    format!(
                        "{}/{} has no response time: the real-time work at its priority and \
                         above needs a whole CPU or more ({})",
                        p.node,
                        p.path,
                        reasons()
                    ),
                )),
                Outcome::Unsettled => out.push(warning(
                    "response-time",
                    at,
                    format!(
                        "{}/{} has no response time: the calculation does not settle{}. The CPU \
                         need not be full. The calculation counts the time a message is on its way \
                         as CPU time, and nodes that wait for each other's messages and also delay \
                         each other raise each other's figures ({})",
                        p.node,
                        p.path,
                        self.unsettled_with(p),
                        reasons()
                    ),
                )),
                // #572: the figure is what it would be, not a least time, so
                // it is never compared with max_latency.
                Outcome::Unbounded { missing, known }
                    if missing.iter().any(|m| m.starts_with(WORK_CONSERVING)) =>
                {
                    let names: Vec<&str> = missing
                        .iter()
                        .filter_map(|m| m.strip_prefix(WORK_CONSERVING))
                        .filter_map(|m| m.split(':').next())
                        .collect();
                    out.push(warning(
                        "response-time",
                        at,
                        format!(
                            "{}/{} has no response time: it rests on the callback{} {}, which rclcpp's \
                             MultiThreadedExecutor can pass over indefinitely, a busy member of \
                             its mutually exclusive group blocking it (Teper et al., IEEE TCAD \
                             2024; #572){}",
                            p.node,
                            p.path,
                            if names.len() > 1 { "s" } else { "" },
                            names.join(", "),
                            known.map_or(String::new(), |x| format!(
                                ". Were it work-conserving: {:.2} ms",
                                x as f64 / MS
                            ))
                        ),
                    ));
                }
                Outcome::Bounded(x) | Outcome::Unbounded { known: Some(x), .. } => {
                    if let (Some(max), Some(limit)) = (p.max_latency_ms, p.limit_ms())
                        && *x as f64 / MS > limit
                    {
                        out.push(warning(
                            "response-time",
                            at,
                            format!(
                                "{}/{} can take {:.2} ms from its release, past its max_latency \
                                 {max} ms{}{}{}",
                                p.node,
                                p.path,
                                *x as f64 / MS,
                                p.clock.said(max),
                                Some(reasons())
                                    .filter(|r| !r.is_empty())
                                    .map_or(String::new(), |r| format!(": {r}")),
                                if matches!(p.outcome, Outcome::Unbounded { .. }) {
                                    ". Facts are missing, so it can take longer still"
                                } else {
                                    ""
                                }
                            ),
                        ));
                    }
                }
                Outcome::Unbounded { known: None, .. } => {}
            }
        }
        // What backs each bound (realization map, section 2), so that
        // `--format json` carries the kind beside the table's.
        for p in &self.paths {
            if p.kind == Kind::NotBounded {
                continue;
            }
            out.push(Diagnostic {
                rule_id: "response-kind".into(),
                severity: Severity::Info,
                message: format!("{}/{}: {}", p.node, p.path, p.describe()),
                path: format!("nodes.{}.paths.{}", p.node, p.path),
                span: None,
            });
        }
        // #0128: a bounded response time and a best case bound how much it
        // varies. Past `max_jitter` that bound proves nothing, so a warning.
        for p in &self.paths {
            let (Outcome::Bounded(x), Some(max)) = (&p.outcome, p.max_jitter_ms) else {
                continue;
            };
            let spread = x.saturating_sub(p.best) as f64 / MS;
            if spread > p.clock.limit_ms(max) {
                out.push(warning(
                    "response-jitter",
                    format!("nodes.{}.paths.{}.max_jitter", p.node, p.path),
                    format!(
                        "{}/{}'s response time can vary by up to {spread:.2} ms (from {:.2} ms \
                         to {:.2} ms), past its max_jitter {max} ms{}{}",
                        p.node,
                        p.path,
                        p.best as f64 / MS,
                        *x as f64 / MS,
                        p.clock.said(max),
                        if p.best == 0 {
                            "; with no min_latency its best case is taken as 0"
                        } else {
                            ""
                        }
                    ),
                ));
            }
        }
        for c in &self.chains {
            let (true, Some(max)) = (c.missing.is_empty(), c.max_jitter_ms) else {
                continue;
            };
            let best = c.best_ms.unwrap_or(0.0);
            let spread = c.total_ms - best;
            if spread > c.clock.limit_ms(max) + 1e-9 {
                out.push(warning(
                    "chain-response-jitter",
                    format!("event_chains.{}.max_jitter", c.name),
                    format!(
                        "event chain '{}' (scope {}) can vary by up to {spread:.2} ms with each \
                         hop's response time (from {best:.2} ms to {:.2} ms), past its \
                         max_jitter {max} ms{}{}",
                        c.name,
                        c.scope_id,
                        c.total_ms,
                        c.clock.said(max),
                        match c.best_ms {
                            None => "; on an earliest route its best case is taken as 0",
                            Some(0.0) => {
                                "; with no min_latency on its hops its best case is taken as 0"
                            }
                            Some(_) => "",
                        }
                    ),
                ));
            }
        }
        // #674: more messages can wait in a subscription's queue than it
        // keeps. Only where a depth is stated, and for a subscription that
        // releases a path: one that only stores the newest loses nothing.
        for (callback, (depth, at)) in &self.queue_depths {
            if !self.paths.iter().any(|p| p.callbacks.contains(callback)) {
                continue;
            }
            if let QueueDepth::Short { most, depth } =
                QueueDepth::of(self.waiting(callback, None), depth.clone())
            {
                out.push(warning(
                    "queue-depth",
                    at.clone(),
                    format!(
                        "up to {most} messages can wait at once in the queue of {callback}, which \
                         keeps {depth}: one can be pushed out before its callback takes it. A \
                         depth of {most} holds them"
                    ),
                ));
            }
        }
        // Format 7 (#372): the checker's sum of the claims and deliveries is
        // over the bound where the engine's own total fits. Not a
        // contradiction (see `judge_routes`): the route is not certified.
        for c in &self.chains {
            if let (Some(RouteVerdict::Exceeds { total }), true) =
                (&c.lean, c.total_ms <= c.limit_ms())
            {
                out.push(warning(
                    "chain-response-time",
                    format!("event_chains.{}", c.name),
                    format!(
                        "event chain '{}' (scope {}): ros-contract's Lean checker sums its \
                         route's claimed bounds and stated deliveries to {:.3} ms, past its \
                         max_latency {} ms{}, though the analysis gives {:.2} ms; the route is not \
                         certified",
                        c.name,
                        c.scope_id,
                        *total as f64 / MS,
                        c.max_latency_ms,
                        c.clock.said(c.max_latency_ms),
                        c.total_ms
                    ),
                ));
            }
        }
        for s in &self.silences {
            if let (Some(RouteVerdict::Exceeds { total }), Ok(start)) = (&s.lean, &s.start) {
                out.push(warning(
                    "chain-response-time",
                    format!("hazards.{}", s.hazard),
                    format!(
                        "hazard '{}' (scope {}): from the last {} to its level '{}', ros-contract's \
                         Lean checker sums the claimed bounds and stated deliveries to {:.3} ms, \
                         past the {} ms{} the hazard leaves before the settle; the reaction is not \
                         certified",
                        s.hazard,
                        s.scope_id,
                        start.topic,
                        s.level,
                        *total as f64 / MS,
                        start.bound_ms,
                        self.clock.said(start.bound_ms)
                    ),
                ));
            }
        }
        for c in self.chains.iter().filter(|c| c.total_ms > c.limit_ms()) {
            out.push(warning(
                "chain-response-time",
                format!("event_chains.{}", c.name),
                format!(
                    "event chain '{}' (scope {}) can take {:.2} ms with each hop's response \
                     time, past its max_latency {} ms{}: {}",
                    c.name,
                    c.scope_id,
                    c.total_ms,
                    c.max_latency_ms,
                    c.clock.said(c.max_latency_ms),
                    c.route.join(" -> ")
                ),
            ));
        }
        out
    }

    /// Name, on each bound, the unstated calls it rests on: those without which
    /// `waiting`, where they all wait, has none.
    fn name_unstated_calls(&mut self, waiting: &Responses, unstated: &BTreeMap<String, String>) {
        let named = |missing: &[String]| -> Vec<String> {
            missing
                .iter()
                .filter_map(|m| unstated.get(m).cloned())
                .collect()
        };
        for (p, w) in self.paths.iter_mut().zip(&waiting.paths) {
            if let (Outcome::Bounded(_), Outcome::Unbounded { missing, .. }) =
                (&p.outcome, &w.outcome)
            {
                p.assumes = named(missing);
            }
        }
        for (c, w) in self.chains.iter_mut().zip(&waiting.chains) {
            if c.missing.is_empty() {
                c.assumes = named(&w.missing);
            }
        }
    }

    /// The table `check --explain` prints; empty without a real-time path.
    pub fn render(&self) -> String {
        if self.paths.is_empty() {
            return String::new();
        }
        let assumed = |clients: &[String]| match clients {
            [] => String::new(),
            c => format!(
                "             assumes that no callback waits for the answer of {}: state `call`\n",
                c.join(", ")
            ),
        };
        let mut notes: Vec<&String> = Vec::new();
        for m in self
            .paths
            .iter()
            .filter_map(|p| match &p.outcome {
                Outcome::Unbounded { missing, .. } => Some(missing),
                _ => None,
            })
            .chain(self.chains.iter().map(|c| &c.missing))
            .flatten()
        {
            if !notes.contains(&m) {
                notes.push(m);
            }
        }
        let cite = |missing: &[String]| {
            let mut n: Vec<usize> = missing
                .iter()
                .filter_map(|m| notes.iter().position(|n| *n == m))
                .map(|i| i + 1)
                .collect();
            n.sort_unstable();
            let n: Vec<String> = n.iter().map(ToString::to_string).collect();
            format!("NOT BOUNDED: missing {}", n.join(", "))
        };
        let limit = |x: f64, max: Option<f64>| match max {
            Some(m) if x > self.clock.limit_ms(m) => {
                format!("LATE, past {m} ms{}", self.clock.said(m))
            }
            Some(m) => format!("within {m} ms{}", self.clock.said(m)),
            None => "no max_latency to judge".into(),
        };
        let jitter = |spread: f64, max: f64| {
            let said = self.clock.said(max);
            if spread > self.clock.limit_ms(max) + 1e-9 {
                format!("; varies by up to {spread:.2} ms, past max_jitter {max} ms{said}")
            } else {
                format!("; varies by at most {spread:.2} ms, within max_jitter {max} ms{said}")
            }
        };
        let mut out =
            String::from("\n-- Response times of the real-time callbacks (--explain) --\n");
        for p in &self.paths {
            let place = match p.cpu {
                Some(c) => format!("CPU {c}, priority {}", p.priority),
                None => format!("any CPU, priority {}", p.priority),
            };
            let (time, verdict) = match &p.outcome {
                Outcome::Bounded(x) => {
                    let ms = *x as f64 / MS;
                    let mut verdict = limit(ms, p.max_latency_ms);
                    if let Some(j) = p.max_jitter_ms {
                        verdict.push_str(&jitter(x.saturating_sub(p.best) as f64 / MS, j));
                    }
                    (format!("{ms:.2} ms"), verdict)
                }
                Outcome::Unbounded { missing, known } => (
                    match known {
                        // The bound it would have, not a least time (#572).
                        Some(x) if missing.iter().any(|m| m.starts_with(WORK_CONSERVING)) => {
                            format!(
                                "{:.2} ms if the executor were work-conserving",
                                *x as f64 / MS
                            )
                        }
                        Some(x) => format!("over {:.2} ms", *x as f64 / MS),
                        None => "?".into(),
                    },
                    cite(missing),
                ),
                Outcome::Overloaded => ("?".into(), "OVERLOADED: the CPU is full".into()),
                Outcome::Unsettled => (
                    "?".into(),
                    format!(
                        "NOT BOUNDED: the calculation does not settle{}, though the CPU need not \
                         be full",
                        self.unsettled_with(p)
                    ),
                ),
            };
            out.push_str(&format!(
                "  {}/{}  [{place}]\n             {time}  {verdict}\n",
                p.node, p.path
            ));
            if p.kind != Kind::NotBounded {
                out.push_str(&format!("             {}\n", p.describe()));
            } else {
                out.push_str(&format!("             {}\n", p.word().headline()));
            }
            out.push_str(&assumed(&p.assumes));
            let shares: Vec<String> = p.shares.iter().map(share).collect();
            if !shares.is_empty() {
                out.push_str(&format!("             = {}\n", shares.join(" + ")));
            }
        }
        for c in &self.chains {
            let verdict = if c.missing.is_empty() {
                format!(
                    "{:.2} ms  {}{}",
                    c.total_ms,
                    limit(c.total_ms, Some(c.max_latency_ms)),
                    c.max_jitter_ms.map_or(String::new(), |j| jitter(
                        c.total_ms - c.best_ms.unwrap_or(0.0),
                        j
                    ))
                )
            } else {
                format!("over {:.2} ms  {}", c.total_ms, cite(&c.missing))
            };
            out.push_str(&format!(
                "  event chain {}\n             {verdict}\n{}",
                c.name,
                assumed(&c.assumes)
            ));
            if let Some(v) = &c.lean {
                out.push_str(&format!("             route: {}\n", route_words(v)));
                if let RouteVerdict::Certified { queues, .. } = v {
                    for (c, q) in queues {
                        out.push_str(&format!("             queue of {c}: {}\n", q.words()));
                    }
                }
            }
            let word = c.word(&self.paths);
            match &word {
                // Its route line has said so already.
                Word::Analysed(_) if matches!(c.lean, Some(RouteVerdict::AtSilence(_))) => {}
                Word::Analysed(why) => {
                    out.push_str(&format!("             {}: {why}\n", word.headline()))
                }
                _ => out.push_str(&format!("             {}\n", word.headline())),
            }
        }
        for s in &self.silences {
            out.push_str(&s.render(self.shed_levels.contains(&s.level)));
        }
        if !notes.is_empty() {
            out.push_str("  Missing:\n");
            for (i, n) in notes.iter().enumerate() {
                out.push_str(&format!("  {:>4}. {n}\n", i + 1));
            }
        }
        out.push_str(&format!(
            "  Taken as given: callbacks do not block, a node runs one executor thread and publishes \
             once per run, and it has no callback the contract does not state. Its executor wakes \
             up only for a callback. The stated costs \
             include the whole callback and the executor's own work until the next one. A budget \
             from `play_launch measure` holds that for the container it was measured in; one \
             written by hand, or measured before 0.47, has to. {} \
             `callbacks.json` of a run lists every callback and each one that blocked.\n",
            match &self.parameter_services {
                Some(from) => format!(
                    "Counted: each node's parameter services ({from}). Not counted: \
                     /parameter_events, where a node subscribes to it."
                ),
                None => "Not counted: the parameter services and /parameter_events, which \
                         every rclcpp node also answers (state `terms.parameter_services` to \
                         count them)."
                    .to_string(),
            }
        ));
        for p in &self.premises {
            out.push_str(&format!("  Taken as given too: {p}.\n"));
        }
        if self
            .paths
            .iter()
            .any(|p| matches!(p.kind, Kind::Proved { .. }))
        {
            out.push_str(PROVED_NOTE);
        }
        if self.chains.iter().any(
            |c| matches!(&c.lean, Some(RouteVerdict::Certified { queues, .. }) if !queues.is_empty()),
        ) {
            out.push_str(QUEUE_NOTE);
        }
        // Format 12 (#407, ros-contract #151): each cluster's case, or why
        // none is written. The bounds above stay as they are: a dispatch lag
        // is a measured premise, never a guarantee.
        for (set, c) in &self.clusters {
            match c {
                Err(why) => out.push_str(&format!(
                    "  Cluster {set:?}: not written as ros-contract format 12: {why}.\n"
                )),
                Ok((_, _, assumed)) => {
                    let premises = format!("ASSUMED: {assumed}");
                    let verdict = match self.cluster_answers.get(set) {
                        Some((b, n)) if b == n && *n > 0 => format!(
                            "certified by ros-contract's checker, {n} of {n} claims bounded"
                        ),
                        Some((b, n)) => format!("not certified: {b} of {n} claims bounded"),
                        None => "not checked".into(),
                    };
                    out.push_str(&format!(
                        "  Cluster {set:?}: ros-contract format 12, {verdict}; {premises}.\n"
                    ));
                }
            }
        }
        // What a proof of a message's releases takes on trust (#234, format
        // 6): nothing checks it, so it is named.
        for a in &self.streams_assumed {
            out.push_str(&format!("  ASSUMED: {a}.\n"));
        }
        // Format 13 (ros-contract #206): whether the streams were shown to
        // hold together, or each only as format 6 builds them.
        let restated = |id: &str| {
            self.restated
                .iter()
                .find(|r| r.system.as_ref().is_ok_and(|s| s.system.id == id))
        };
        for (id, j) in &self.joint {
            if let Some(r) = restated(id) {
                out.push_str(&match j.as_str() {
                    "holds" => format!(
                        "  The streams of {}, restated with the jitters its own claims ask for, \
                         hold jointly (ros-contract format 13): {} path(s) are proved by them.\n",
                        r.of,
                        self.paths
                            .iter()
                            .filter(
                                |p| p.restated.is_some() && matches!(p.kind, Kind::Proved { .. })
                            )
                            .count()
                    ),
                    _ => format!(
                        "  The streams of {}, restated with the jitters its own claims ask for, \
                         were not shown to hold jointly ({j}): no path is proved by them.\n",
                        r.of
                    ),
                });
                continue;
            }
            out.push_str(&match j.as_str() {
                "holds" => format!(
                    "  The streams of {id} hold jointly (ros-contract format 13): each claim \
                     answered bounded holds in every run that keeps the stated releases and every \
                     stream's link.\n"
                ),
                _ => format!(
                    "  The streams of {id} were not shown to hold jointly ({j}): its claims are \
                     answered as format 6 builds the streams, one by one.\n"
                ),
            });
        }
        for r in &self.restated {
            if let (Err(why), false) = (&r.system, self.joint.is_empty()) {
                out.push_str(&format!(
                    "  The streams of {} cannot be restated from its own claims: {why}.\n",
                    r.of
                ));
            }
        }
        if let Some(l) = &self.lean {
            out.push_str(&format!("  {l}.\n"));
        }
        if let Some(b) = &self.backed_by {
            out.push_str(&format!("  Against a run: {b}.\n"));
        }
        out
    }
}

/// What a stream that holds takes on trust: (system id, stream, the premise in
/// words).
type Assumed = Vec<(String, usize, String)>;

/// Whether the claim of a case's task, by the case's id, was accepted.
type Accepted<'a> = &'a dyn Fn(&str, u64) -> bool;

/// Each claim's answer by (case id, task).
type Answers = BTreeMap<(String, usize), String>;

/// Each route's or chain's answer line by (system id, `"route"` or
/// `"chain"`, its index): formats 7, 10, 18, 19 and 22.
type RouteAnswers = BTreeMap<(String, &'static str, usize), serde_json::Value>;

/// Each system's joint verdict by system id, format 13.
type Joint = Vec<(String, String)>;

/// Each case the checker refused to decode, by id (`None` where the line
/// was unreadable), with its reason. The checker answers every other line.
type Refused = Vec<(Option<String>, String)>;

/// What `rta-check` said of a set of certificates.
#[derive(Default)]
struct Checked {
    answers: Answers,
    assumed: Assumed,
    routes: RouteAnswers,
    joint: Joint,
    /// The ids of the certificates it did not check, and of their cases,
    /// each with the words for why: no time for it (#612), or an answer
    /// ros-contract's reader cannot read (#31).
    unchecked: BTreeMap<String, String>,
    /// One error per certificate whose answer could not be read: its id and
    /// what the reader said.
    unreadable: Vec<(String, String)>,
    refused: Refused,
}

/// Whether a claim's answer is that its certificate was not checked: no
/// time for it (#612), or an answer that does not read (#31).
fn is_not_checked(answer: &str) -> bool {
    answer.starts_with("not checked (")
}

/// The words for a certificate the checker had no time for (#612).
fn not_checked(limit: Option<std::time::Duration>) -> String {
    format!(
        "not checked (checker timed out after {} s)",
        limit.unwrap_or_default().as_secs_f64()
    )
}

/// The time limit of a certificate, by its line; `None` for none.
type LimitOf<'a> = dyn Fn(&str) -> Option<std::time::Duration> + Sync + 'a;

/// Run `rta-check` on `input`: each claim's answer by (case id, task), an
/// `unanalysable` reason as `unanalysable: <why>`.
///
/// Each line, one certificate, runs in a process of its own with a limit of
/// its own, `limit_of` the line (#612), as many at once as there are CPUs: one
/// the checker cannot finish takes nothing from the others. Every line it wrote is read, whatever
/// its exit status: it exits 1 when it refused a certificate, naming it in an
/// `error` line. Only a crash, a signal or an exit with no such line is "not
/// checked" for everything.
fn run_checker_by(exe: &Path, input: &str, limit_of: &LimitOf) -> eyre::Result<Checked> {
    let lines: Vec<&str> = input.lines().collect();
    let workers = std::thread::available_parallelism()
        .map_or(1, usize::from)
        .min(lines.len());
    let next = std::sync::atomic::AtomicUsize::new(0);
    let found = std::sync::Mutex::new(BTreeMap::new());
    std::thread::scope(|scope| {
        for _ in 0..workers {
            scope.spawn(|| {
                loop {
                    let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    let Some(line) = lines.get(i) else { break };
                    let got = check_line(exe, line, limit_of(line));
                    found.lock().expect("no worker panics").insert(i, got);
                }
            });
        }
    });
    let mut all = Checked::default();
    for (_, one) in found.into_inner().expect("no worker panics") {
        let one = one?;
        all.answers.extend(one.answers);
        all.assumed.extend(one.assumed);
        all.routes.extend(one.routes);
        all.joint.extend(one.joint);
        all.unchecked.extend(one.unchecked);
        all.unreadable.extend(one.unreadable);
        all.refused.extend(one.refused);
    }
    Ok(all)
}

/// [`run_checker_by`] with one limit for every certificate.
#[cfg(test)]
fn run_checker(
    exe: &Path,
    input: &str,
    limit: Option<std::time::Duration>,
) -> eyre::Result<Checked> {
    run_checker_by(exe, input, &|_| limit)
}

/// The id of a certificate and of each case in it.
fn ids_of(line: &str) -> eyre::Result<BTreeSet<String>> {
    let v: serde_json::Value = serde_json::from_str(line)?;
    let cases = v["cases"].as_array().into_iter().flatten();
    Ok(std::iter::once(&v)
        .chain(cases)
        .filter_map(|c| c["id"].as_str().map(str::to_string))
        .collect())
}

/// What one checker run said, line by line.
#[derive(Debug, Default, PartialEq)]
struct CheckerRead {
    answers: Answers,
    assumed: Assumed,
    routes: RouteAnswers,
    joint: Joint,
    refused: Refused,
}

/// A claim's or a job's verdict in the words the rest of this file reads:
/// a word as it is, `unanalysable: <why>` for an object.
fn verdict_words(v: &serde_json::Value) -> String {
    match v {
        serde_json::Value::String(s) => s.clone(),
        serde_json::Value::Object(o) => o
            .iter()
            .map(|(k, why)| format!("{k}: {}", why.as_str().unwrap_or_default()))
            .collect(),
        other => other.to_string(),
    }
}

/// A stream's `assumed` delays in words (format 6).
fn stream_words(dmin: u64, dmax: u64, best: Option<u64>) -> String {
    let ms = |ns: u64| format!("{} ms", ns as f64 / MS);
    let mut words = format!("within {} to {} of being sent", ms(dmin), ms(dmax));
    if let Some(b) = best {
        words += &format!(
            ", and its sender ends no sooner than {} after its release",
            ms(b)
        );
    }
    words
}

/// The checker's answer lines, each read by ros-contract's certificate crate
/// (#31). A line it cannot read is an error for the whole run, as a line
/// that was not JSON was before; a case the checker refused is its `error`
/// line, and sinks only that case (#609).
fn read_answers(text: &str) -> eyre::Result<CheckerRead> {
    use ros_launch_manifest_cert::Answer;
    let mut read = CheckerRead::default();
    for line in text.lines().filter(|l| !l.trim().is_empty()) {
        let answer = Answer::parse(line)
            .map_err(|e| eyre::eyre!("an answer line it wrote does not read ({e}): {line}"))?;
        match answer {
            // Format 13: a system's joint verdict, before its cases' answers.
            Answer::Joint(l) => {
                let word = verdict_words(&value(&l.joint));
                read.joint.push((l.id, word));
            }
            // Format 7: one line per route; format 10: one per chain.
            Answer::Route(l) => {
                let k = l.route as usize;
                read.routes.insert((l.id.clone(), "route", k), value(&l));
            }
            Answer::Chain(l) => {
                let k = l.chain as usize;
                read.routes.insert((l.id.clone(), "chain", k), value(&l));
            }
            // Format 6: what a stream that holds takes on trust.
            Answer::Stream(l) => {
                let a = &l.assumed;
                let words = stream_words(a.dmin, a.dmax, a.best);
                read.assumed.push((l.id, l.stream as usize, words));
            }
            // That case alone (#609): the next line is still answered.
            Answer::Error(l) => read.refused.push((l.id, l.error)),
            // Format 11: one line per job, keyed by the job's index.
            Answer::Job(l) => {
                let words = verdict_words(&value(&l.answer));
                read.answers.insert((l.id, l.job as usize), words);
            }
            Answer::Claim(l) => {
                let words = verdict_words(&value(&l.answer));
                read.answers.insert((l.id, l.task as usize), words);
            }
            Answer::Twca(l) => {
                eyre::bail!(
                    "a format 8 answer, which play_launch does not write: {}",
                    l.id
                )
            }
            // Format 21 (#663): a tree's line and its members'. A member's
            // own claim is answered on its case's line, which is what proves
            // its bound; these say whether the tree held and at what.
            Answer::Tree(_) | Answer::TreeMember(_) => {}
        }
    }
    Ok(read)
}

/// A typed answer as the JSON the rest of this file reads.
fn value<T: serde::Serialize>(x: &T) -> serde_json::Value {
    serde_json::to_value(x).expect("an answer serializes")
}

/// [`run_checker_by`] on one certificate.
fn check_line(exe: &Path, line: &str, limit: Option<std::time::Duration>) -> eyre::Result<Checked> {
    use std::io::{Read, Write};
    let mut child = std::process::Command::new(exe)
        .stdin(std::process::Stdio::piped())
        .stdout(std::process::Stdio::piped())
        .spawn()?;
    // Written and read from threads: the checker answers as it reads, and
    // this one keeps the time.
    let mut stdin = child.stdin.take().expect("piped");
    let owned = format!("{line}\n");
    let writer = std::thread::spawn(move || stdin.write_all(owned.as_bytes()));
    let mut stdout = child.stdout.take().expect("piped");
    let (send, receive) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let mut out = Vec::new();
        let read = stdout.read_to_end(&mut out).map(|_| out);
        // Nobody listens once the time is up.
        let _ = send.send(read);
    });
    let read = match limit {
        Some(limit) => receive.recv_timeout(limit),
        None => receive
            .recv()
            .map_err(|_| std::sync::mpsc::RecvTimeoutError::Disconnected),
    };
    let out = match read {
        Ok(out) => out?,
        Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {
            // Our own child, not yet waited for, so its pid is still its.
            child.kill()?;
            child.wait()?;
            let words = not_checked(limit);
            return Ok(Checked {
                unchecked: ids_of(line)?
                    .into_iter()
                    .map(|id| (id, words.clone()))
                    .collect(),
                ..Checked::default()
            });
        }
        Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => {
            eyre::bail!("reading from it panicked")
        }
    };
    let status = child.wait()?;
    writer
        .join()
        .map_err(|_| eyre::eyre!("writing to it panicked"))??;
    let text = String::from_utf8_lossy(&out);
    // An answer that does not read leaves this certificate alone not
    // checked, as one past the time limit is: a word a later checker adds
    // takes nothing from the others.
    let read = match read_answers(&text) {
        Ok(read) => read,
        Err(e) => {
            let ids = ids_of(line)?;
            let words = format!("not checked (unreadable answer: {e})");
            let first = ids.iter().next().cloned().unwrap_or_default();
            return Ok(Checked {
                unchecked: ids.into_iter().map(|id| (id, words.clone())).collect(),
                unreadable: vec![(first, e.to_string())],
                ..Checked::default()
            });
        }
    };
    let CheckerRead {
        answers,
        assumed,
        routes,
        joint,
        refused,
    } = read;
    // Exit 1 with refusals named is an answer; anything else is not.
    if !status.success() && (status.code() != Some(1) || refused.is_empty()) {
        eyre::bail!("it exited with {status}");
    }
    Ok(Checked {
        answers,
        assumed,
        routes,
        joint,
        refused,
        ..Checked::default()
    })
}

/// What the lines about a route's queues rest on (#674).
const QUEUE_NOTE: &str = "  A queue on a route: counted by play_launch from the certified bounds \
     and arrivals, not by ros-contract's checker. It takes each run of the callback to take one \
     message, and every publisher to be in the contract. That the middleware delivers each \
     message to the queue stays ASSUMED (a `best_effort` link, the publisher's own history).\n";

/// A chain's route verdict as `check --explain` prints it.
fn route_words(v: &RouteVerdict) -> String {
    let entered = |entry: &Option<String>| match entry {
        Some(e) => format!(
            "; that counts its input's way to its first task, which the checker does not see, \
             ASSUMED: {e}, and not lost"
        ),
        None => String::new(),
    };
    match v {
        RouteVerdict::NotWritten(why) => format!("not checked by format 7: {why}"),
        RouteVerdict::AtSilence(hazard) => {
            format!("starts at a silence: judged under hazard {hazard}")
        }
        RouteVerdict::Certified {
            total,
            proved: _,
            entry,
            lossless: _,
            legs,
            clocks: _,
            curves: _,
            queues: _,
        } if !legs.is_empty() => format!(
            "certified, with stated legs, by ros-contract's checker at {:.3} ms; never proved: \
             ASSUMED: each stated leg holds ({}) and no message on it is lost{}",
            *total as f64 / MS,
            legs.join(", "),
            entered(entry)
        ),
        RouteVerdict::Certified {
            total,
            proved,
            entry,
            lossless,
            legs: _,
            clocks,
            curves,
            queues: _,
        } => format!(
            "certified by ros-contract's checker at {:.3} ms, ASSUMED: no message on it is lost{}{}{}{}{}",
            *total as f64 / MS,
            if lossless.is_empty() {
                String::new()
            } else {
                format!(" ({})", lossless.join(", "))
            },
            clocks
                .iter()
                .map(|c| format!(", ASSUMED: {c}'s clock does not drift and is not slewed"))
                .collect::<String>(),
            curve_assumptions(curves)
                .iter()
                .map(|a| format!(", ASSUMED: {a}"))
                .collect::<String>(),
            entered(entry),
            if *proved {
                "; proved"
            } else {
                "; bounded, not proved, since a hop's bound is not proved"
            }
        ),
        RouteVerdict::Exceeds { total } => format!(
            "not certified: its claimed bounds and deliveries sum to {:.3} ms, past its bound",
            *total as f64 / MS
        ),
        RouteVerdict::Unknown(why) => format!("not certified: {why}"),
    }
}

fn share(s: &Share) -> String {
    let ms = s.total as f64 / MS;
    if s.times > 1 {
        format!("{} {ms:.2} ms in {} runs", s.name, s.times)
    } else {
        format!("{} {ms:.2} ms", s.name)
    }
}

/// Make each run of callback `name` as much longer as `work` costs.
fn add_to(callbacks: &mut [Callback], name: &str, work: &Fact<(Ns, Arrival)>) {
    for c in callbacks.iter_mut().filter(|c| c.name == name) {
        c.cost = match (&c.cost, work) {
            (Fact::Known(c), Fact::Known((l, _))) => Fact::Known(c + l),
            (Fact::Missing(m), _) | (_, Fact::Missing(m)) => Fact::Missing(m.clone()),
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ros::{host_terms::tests as hosts, launch_dump::LaunchDump, sched_loader};

    const LAUNCH: &str = r#"<launch>
  <node pkg="p" exec="lidar" name="lidar"/>
  <node pkg="p" exec="detect" name="detect"/>
  <node pkg="p" exec="brake" name="brake"/>
</launch>"#;

    /// lidar 2 ms each 20 ms, then detect 8 ms, then brake 3 ms.
    const CONTRACT: &str = r#"
nodes:
  lidar:
    pub: { scan: {} }
    paths:
      sample: { trigger: { timer: { rate: 50Hz } }, output: [scan], max_latency: 5ms }
  detect:
    sub: { scan: { link: local } }
    pub: { obstacles: {} }
    paths:
      detect: { trigger: { input: [scan] }, output: [obstacles], max_latency: 12ms }
  brake:
    sub: { obstacles: { link: local } }
    pub: { cmd: {} }
    paths:
      brake: { trigger: { input: [obstacles] }, output: [cmd], max_latency: 15ms }
event_chains:
  stop: { trigger: { input: [/scan] }, output: [/cmd], max_latency: 60ms }
links:
  local: { max_transport: 1ms }
topics:
  /scan: { type: std_msgs/msg/Header, pub: [lidar/scan], sub: [detect/scan] }
  /obstacles: { type: std_msgs/msg/Header, pub: [detect/obstacles], sub: [brake/obstacles] }
  /cmd: { type: std_msgs/msg/Header, pub: [brake/cmd] }
"#;

    const PLAN: &str = r#"
target: posix
priority_assignment: manual
resources: { rt_priority_band: { min: 10, max: 40 } }
overrides:
  lidar: { sched_class: SCHED_FIFO, priority: 30, core: 2, budget: 2ms }
  detect: { sched_class: SCHED_FIFO, priority: 20, core: 2, budget: 8ms }
  brake: { sched_class: SCHED_FIFO, priority: 25, core: 2, budget: 3ms }
"#;

    /// A PREEMPT_RT host with nothing else to charge.
    const QUIET: &str = "terms:\n  \
         kernel_blocking: { longest: 0us, source: test }\n  \
         interrupts: { cost: 0us, period: 10ms, source: test }\n  \
         middleware_threads: { cost: 0us, period: 10ms, source: test }\n  \
         middleware_locks: { longest: 0us, source: test, protocol: ceiling }\n  \
         release_overhead: { longest: 0us, source: test }\n";

    fn run(launch: &str, contract: &str, plan: &str, host: &[&str], isolated: bool) -> Responses {
        run_in(launch, contract, plan, host, isolated, false)
    }

    fn run_in(
        launch: &str,
        contract: &str,
        plan: &str,
        host: &[&str],
        isolated: bool,
        stock: bool,
    ) -> Responses {
        run_with(
            launch,
            contract,
            plan,
            host,
            crate::ros::composable_processes::ComposableProcesses::from_mode(isolated),
            stock,
        )
    }

    fn run_with(
        launch: &str,
        contract: &str,
        plan: &str,
        host: &[&str],
        processes: crate::ros::composable_processes::ComposableProcesses,
        stock: bool,
    ) -> Responses {
        run_on(
            launch,
            contract,
            plan,
            &hosts::host(host).unwrap(),
            processes,
            stock,
        )
    }

    fn run_on(
        launch: &str,
        contract: &str,
        plan: &str,
        host: &Host,
        processes: crate::ros::composable_processes::ComposableProcesses,
        stock: bool,
    ) -> Responses {
        run_for("posix", launch, contract, plan, host, processes, stock)
    }

    /// As `run_on`, for a plan whose target is `target`.
    fn run_for(
        target: &str,
        launch: &str,
        contract: &str,
        plan: &str,
        host: &Host,
        processes: crate::ros::composable_processes::ComposableProcesses,
        stock: bool,
    ) -> Responses {
        let dir = tempfile::tempdir().unwrap();
        let at = |name: &str, text: &str| {
            let p = dir.path().join(name);
            std::fs::write(&p, text).unwrap();
            p
        };
        let launch = at("bringup.launch.xml", launch);
        at("bringup.contract.yaml", contract);
        let platform = at("bringup.system.posix.yaml", plan);
        let record = crate::verbs::parse_launch_file(&launch, Default::default()).unwrap();
        let dump: LaunchDump =
            serde_json::from_str(&serde_json::to_string(&record).unwrap()).unwrap();
        let index = crate::ros::manifest_loader::load_manifests(
            &dump,
            &crate::ros::manifest_loader::ContractSources {
                observed: None,
                target: crate::ros::manifest_loader::TargetFacts {
                    discovery_allowance_ms: ALLOWANCE_MS.get(),
                    ..sched_loader::platform_target(&dump, Some(&platform), &[], false, "posix")
                },
                overlays: Vec::new(),
                provider: true,
                lock: Default::default(),
                composable_processes: processes,
                supervision: None,
                realization: sched_loader::platform_realization(
                    &dump,
                    Some(&platform),
                    &[],
                    false,
                    "posix",
                ),
            },
        )
        .unwrap();
        assert!(
            index.load_diagnostics.is_empty(),
            "{:?}",
            index.load_diagnostics
        );
        let mut derived =
            sched_loader::check_sched(&dump, Some(&index), &platform, "posix").unwrap();
        derived.target = target.into();
        let mut costs =
            Costs::of(&ros_launch_manifest_sched::parse_platform_file(&platform).unwrap());
        if !plan.contains("sleep_setup") {
            costs = costs.punctual(build_global_graph(&index).nodes.keys());
        }
        let r = responses(
            &index,
            &derived,
            &costs,
            host,
            &Containers::of(&dump, stock),
            &CallbackRanks::of_model(&super::super::sched_derive::pre_sched_model(
                &dump,
                Some(&index),
            )),
        );
        every_proof_has_its_claims(&r);
        r
    }

    /// Every path reported proved has a claim for each of its callbacks in a
    /// case, which is what the checker answers (#34: a mutant that dropped a
    /// proved callback's claim was invisible to every verdict). Checked for
    /// every test's run. The same for a path that waits only on a message's
    /// releases.
    fn every_proof_has_its_claims(r: &Responses) {
        let claimed: BTreeSet<&str> = r
            .all_cases()
            .flat_map(|(case, names)| case.claims.iter().filter_map(|c| names.get(ix(c.task))))
            .map(String::as_str)
            .collect();
        for p in &r.paths {
            if let Kind::Proved { .. } = p.kind {
                for cb in &p.callbacks {
                    assert!(
                        claimed.contains(cb.as_str()),
                        "{} is reported proved and no case claims {cb}",
                        p.node
                    );
                }
            }
            // A path whose only obstacle to a proof is a message's releases
            // has its claims in the case those releases are given in.
            if p.message == Some(Message::Claimed) {
                for cb in &p.callbacks {
                    assert!(
                        claimed.contains(cb.as_str()),
                        "{} waits only on a message's releases and no case claims {cb}",
                        p.node
                    );
                }
            }
        }
    }

    /// The analysis's own builder for a launch, contract, platform file and
    /// host, handed to `f`: for tests of what it assembles, below the
    /// verdicts (#429).
    fn with_builder<R>(
        launch: &str,
        contract: &str,
        plan: &str,
        host: &Host,
        isolated: bool,
        f: impl FnOnce(&Builder) -> R,
    ) -> R {
        let dir = tempfile::tempdir().unwrap();
        let at = |name: &str, text: &str| {
            let p = dir.path().join(name);
            std::fs::write(&p, text).unwrap();
            p
        };
        let launch = at("bringup.launch.xml", launch);
        at("bringup.contract.yaml", contract);
        let platform = at("bringup.system.posix.yaml", plan);
        let record = crate::verbs::parse_launch_file(&launch, Default::default()).unwrap();
        let dump: LaunchDump =
            serde_json::from_str(&serde_json::to_string(&record).unwrap()).unwrap();
        let index = crate::ros::manifest_loader::load_manifests(
            &dump,
            &crate::ros::manifest_loader::ContractSources {
                observed: None,
                target: sched_loader::platform_target(&dump, Some(&platform), &[], false, "posix"),
                overlays: Vec::new(),
                provider: true,
                lock: Default::default(),
                composable_processes:
                    crate::ros::composable_processes::ComposableProcesses::from_mode(isolated),
                supervision: None,
                realization: None,
            },
        )
        .unwrap();
        let derived = sched_loader::check_sched(&dump, Some(&index), &platform, "posix").unwrap();
        let costs = Costs::of(&ros_launch_manifest_sched::parse_platform_file(&platform).unwrap());
        let graph = build_global_graph(&index);
        let costs = costs.punctual(graph.nodes.keys());
        let containers = Containers::of(&dump, false);
        let ranks = CallbackRanks::of_model(&super::super::sched_derive::pre_sched_model(
            &dump,
            Some(&index),
        ));
        let builder = Builder::new(
            &graph,
            &index,
            &derived.plan,
            &costs,
            host,
            &containers,
            &ranks,
        );
        f(&builder)
    }

    /// #429: a reservation delays what is below it by its runtime in each
    /// period, as late in one as the kernel allows and early in the next:
    /// jitter `p - q`, and the release latency on top (a budget can come
    /// late too). lidar 2 ms of 20, detect 8 of 20, brake 3 of 20, with a
    /// latency of 34 us.
    #[test]
    fn a_reservations_load_has_its_latency_in_its_jitter() {
        const RESERVED: &str = "target: posix
priority_assignment: deadline_monotonic
reservations: required
resources: { rt_priority_band: { min: 10, max: 40 } }
overrides:
  lidar: { budget: 2ms }
  detect: { budget: 8ms }
  brake: { budget: 3ms }
";
        let stated = CONTRACT
            .replace(
                "sub: { scan: { link: local } }",
                "sub: { scan: { link: local, arrival_curve: { rate: 50Hz, burst: 1 } } }",
            )
            .replace(
                "sub: { obstacles: { link: local } }",
                "sub: { obstacles: { link: local, arrival_curve: { rate: 50Hz, burst: 1 } } }",
            );
        let wake = "kernel_blocking: { longest: 0us, source: test }";
        let partition = format!(
            "{}  reservation_partition: {{ cpus: 2, source: test }}\n",
            QUIET.replace(wake, &wake.replace("0us", "34us"))
        );
        let host = hosts::host(&[&hosts::model("6.8.0-rt", true, -1), &partition]).unwrap();
        let loads = with_builder(LAUNCH, &stated, RESERVED, &host, false, |b| {
            b.reservation_loads()
                .into_iter()
                .map(|l| (l.name, l.work))
                .collect::<Vec<_>>()
        });
        let ms = 1_000_000;
        let work = |q: Ns| {
            Fact::Known((
                q * ms,
                Arrival {
                    period: 20 * ms,
                    jitter: (20 - q) * ms + 34_000,
                },
            ))
        };
        assert_eq!(
            loads,
            [
                ("/brake's reservation".to_string(), work(3)),
                ("/detect's reservation".to_string(), work(8)),
                ("/lidar's reservation".to_string(), work(2)),
            ]
        );

        // #680: the kernel counts a reservation in CPU time's clock. Where
        // that runs 10% off the host's, its runtime takes 10% longer there,
        // and its periods can come 10% closer.
        let plan = RESERVED.replace("lidar: { ", "lidar: { sleep_setup: 1ms, ");
        let plan = clocked(&plan, SKEW);
        let (loads, setup) = with_builder(LAUNCH, &stated, &plan, &host, false, |b| {
            (b.reservation_loads(), b.sleep_setup("/lidar"))
        });
        assert_eq!(setup, Fact::Known(1_100_000));
        assert_eq!(
            loads[2].work,
            Fact::Known((
                2_200_000,
                Arrival {
                    period: 18 * ms,
                    jitter: 18 * ms + 34_000,
                },
            ))
        );
    }

    /// #429: a blocking action call is a wait of the node that makes it, and
    /// of no other; an `async` one is none.
    #[test]
    fn a_blocking_action_call_is_its_own_nodes_wait() {
        let with = |call: &str| {
            format!(
                "{CONTRACT}actions:\n  /go:\n    type: nav2_msgs/action/DockRobot\n    \
                 server: [lidar/go]\n    client: [detect/go]\n    call: {call}\n"
            )
        };
        let host = hosts::host(&quiet().iter().map(String::as_str).collect::<Vec<_>>()).unwrap();
        let waits = |call: &str| {
            with_builder(LAUNCH, &with(call), PLAN, &host, false, |b| {
                ["/lidar", "/detect", "/brake"].map(|n| b.waits(n).len())
            })
        };
        assert_eq!(waits("blocking"), [0, 1, 0]);
        assert_eq!(waits("async"), [0, 0, 0]);
    }

    /// #429: a message's transport is read from the edge between its two
    /// nodes on its topic, not from another edge of either: lidar sends
    /// /scan to detect on a 1 ms link, and /slow to brake on a 5 ms one.
    #[test]
    fn a_transport_is_read_from_its_own_edge() {
        let contract = CONTRACT
            .replace(
                "  local: { max_transport: 1ms }",
                "  local: { max_transport: 1ms }\n  far: { max_transport: 5ms }",
            )
            .replace(
                "  lidar:\n    pub: { scan: {} }",
                "  lidar:\n    pub: { scan: {}, slow: {} }",
            )
            .replace(
                "    sub: { obstacles: { link: local } }",
                "    sub: { obstacles: { link: local }, slow: { link: far } }",
            )
            + "  /slow: { type: std_msgs/msg/Header, pub: [lidar/slow], sub: [brake/slow] }\n";
        let host = hosts::host(&quiet().iter().map(String::as_str).collect::<Vec<_>>()).unwrap();
        let read = with_builder(LAUNCH, &contract, PLAN, &host, false, |b| {
            [
                transport(b.graph, "/lidar", "/detect", Some("/scan")).0,
                transport(b.graph, "/lidar", "/brake", Some("/slow")).0,
                transport(b.graph, "/detect", "/brake", Some("/obstacles")).0,
                transport(b.graph, "/detect", "/brake", None).0,
                transport(b.graph, "/lidar", "/detect", None).0,
            ]
        });
        assert_eq!(read, [1.0, 5.0, 1.0, 1.0, 1.0]);
    }

    /// #429: a path that publishes once at start-up releases no callback,
    /// and leaves its node's bound as it is.
    #[test]
    fn a_path_triggered_once_releases_nothing() {
        let contract = CONTRACT.replace(
            "      sample: { trigger: { timer: { rate: 50Hz } }, output: [scan], max_latency: 5ms }",
            "      sample: { trigger: { timer: { rate: 50Hz } }, output: [scan], max_latency: 5ms }\n      \
             hello: { trigger: once, output: [scan] }",
        );
        let host = hosts::host(&quiet().iter().map(String::as_str).collect::<Vec<_>>()).unwrap();
        let names = with_builder(LAUNCH, &contract, PLAN, &host, false, |b| {
            released(b.graph, "/lidar")
                .into_iter()
                .map(|c| c.name)
                .collect::<Vec<_>>()
        });
        assert_eq!(names, ["sample"]);
        assert_eq!(ms(&on_quiet(&contract, PLAN), "/lidar"), Some(2.0));
    }

    /// #429: a composable runs on its container's executor, so a container
    /// with no schedule of its own takes its class, CPU set and place from
    /// one of its own composables, never from another container's.
    #[test]
    fn a_container_takes_its_schedule_from_its_own_composables() {
        let launch = r#"<launch>
  <node_container pkg="rclcpp_components" exec="component_container" name="one" namespace="/">
    <composable_node pkg="p" plugin="L" name="lidar"/>
    <composable_node pkg="p" plugin="X" name="x"/>
  </node_container>
  <node_container pkg="rclcpp_components" exec="component_container" name="two" namespace="/">
    <composable_node pkg="p" plugin="D" name="detect"/>
  </node_container>
  <node pkg="p" exec="brake" name="brake"/>
</launch>"#;
        let plan = PLAN
            .replace("priority: 30, core: 2,", "priority: 30, cpus: [2, 3],")
            .replace(
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 2,",
                "detect: { sched_class: SCHED_RR, priority: 20, core: 4,",
            );
        let host = hosts::host(&quiet().iter().map(String::as_str).collect::<Vec<_>>()).unwrap();
        let (one, two) = with_builder(launch, CONTRACT, &plan, &host, false, |b| {
            let of = |c: &str| {
                (
                    b.class_of(c).map(str::to_string),
                    b.cluster_of(c),
                    b.place("/lidar").map(|p| p.task.core),
                    b.place("/detect").map(|p| p.task.core),
                    // x has no schedule of its own: its container's, which is
                    // lidar's.
                    b.place("/x").map(|p| p.cluster.clone()),
                )
            };
            (of("/one"), of("/two"))
        });
        assert_eq!(one.0.as_deref(), Some("SCHED_FIFO"));
        assert_eq!(one.1, Some(vec![2, 3]));
        assert_eq!(two.1, None);
        assert_eq!(one.2, Some(None), "lidar: free on [2, 3]");
        assert_eq!(one.3, Some(Some(4)), "detect: on its container's CPU 4");
        assert_eq!(two.0.as_deref(), Some("SCHED_RR"));
        assert_eq!(
            one.4,
            Some(Some(vec![2, 3])),
            "x: lidar's set, in its container"
        );
    }

    /// #486: a bound kept from a proof names what keeps it: a missing cost,
    /// a release with no period, or several streams.
    #[test]
    fn a_bound_kept_from_a_proof_names_its_own_cause() {
        let why = |r: &Responses, node: &str| match kind(r, node) {
            Kind::Bounded { why, .. } => why,
            k => panic!("{node}: {k:?}"),
        };
        // brake has no budget: lidar above it is bounded, for brake's cost.
        let r = on_quiet(CONTRACT, &PLAN.replace(", budget: 3ms", ""));
        assert_eq!(
            why(&r, "/lidar"),
            "/brake/obstacles has no known execution time, and the certificate states one for \
             each callback"
        );
        // brake overloads the CPU: detect has no response, so brake's release
        // after it has no period.
        let r = on_quiet(CONTRACT, &PLAN.replace("budget: 3ms", "budget: 10ms"));
        let w = why(&r, "/lidar");
        assert!(w.contains("is released when /detect/"), "{w}");
        assert!(!w.contains("several streams"), "{w}");
        // Fan-in: two topics release one callback.
        let fan_in = CONTRACT
            .replace(
                "    sub: { scan: { link: local } }",
                "    sub: { scan: { link: local }, also: { link: local } }",
            )
            .replace("input: [scan] }", "input: [scan, also] }")
            .replace(
                "  lidar:\n    pub: { scan: {} }",
                "  lidar:\n    pub: { scan: {}, also: {} }",
            )
            + "  /also: { type: std_msgs/msg/Header, pub: [lidar/also], sub: [detect/also] }\n";
        let r = on_quiet(&fan_in, PLAN);
        let w = why(&r, "/lidar");
        assert!(w.contains("released by several streams"), "{w}");
    }

    /// A callback two topics release from another CPU, `/brake/obstacles`
    /// fed by `/detect/scan` and `/detect/also`, is stated one task per
    /// stream in one queue slot (`Analysis::split_streams`, ros-contract
    /// #235): each task takes its own producer's period and jitter and
    /// consumes only that producer's stream. It used to refuse its CPU's
    /// case (no period for a callback of several streams), taking `/lidar`
    /// with it; now `/lidar` is proved as with one input, and with
    /// ros-contract's checker so are `/detect` and `/brake` through their
    /// streams.
    #[test]
    fn a_callback_two_topics_release_from_another_cpu_is_one_queue() {
        let fan_in = CONTRACT
            .replace(
                "    sub: { scan: { link: local } }",
                "    sub: { scan: { link: local }, also: { link: local } }",
            )
            .replace("input: [scan] }", "input: [scan, also] }")
            .replace(
                "  lidar:\n    pub: { scan: {} }",
                "  lidar:\n    pub: { scan: {}, also: {} }",
            )
            .replace(
                "output: [scan], max_latency: 5ms }",
                "output: [scan], max_latency: 5ms }\n      \
                 again: { trigger: { timer: { rate: 20Hz } }, output: [also], max_latency: 5ms }",
            )
            + "  /also: { type: std_msgs/msg/Header, pub: [lidar/also], sub: [detect/also] }\n";
        let plan = PLAN.replace(
            "detect: { sched_class: SCHED_FIFO, priority: 20, core: 2,",
            "detect: { sched_class: SCHED_FIFO, priority: 20, core: 3,",
        );
        let mut r = on_quiet(&fan_in, &plan);
        // One system, one slot for brake's two tasks, each consuming one of
        // detect's streams.
        let (system, names) = &r.systems[0];
        let case = system
            .cases
            .iter()
            .zip(names)
            .find(|(_, n)| n.iter().filter(|n| *n == "/brake/obstacles").count() == 2)
            .expect("brake's two tasks");
        let tasks: Vec<usize> = (0..case.1.len())
            .filter(|&i| case.1[i] == "/brake/obstacles")
            .collect();
        let slot = case.0.facts.slot.as_ref().unwrap();
        assert_eq!(slot[tasks[0]], slot[tasks[1]], "{slot:?}");
        let producers: Vec<String> = tasks
            .iter()
            .map(|&t| {
                let at = system.cases.iter().position(|c| c.id == case.0.id).unwrap();
                let s: Vec<_> = system
                    .streams
                    .iter()
                    .filter(|s| ix(s.consumer.case) == at && ix(s.consumer.task) == t)
                    .collect();
                assert_eq!(s.len(), 1, "one stream into each task");
                names[ix(s[0].producer.case)][ix(s[0].producer.task)].clone()
            })
            .collect();
        assert_eq!(producers, ["/detect/scan", "/detect/also"]);
        assert!(matches!(kind(&r, "/lidar"), Kind::Proved { .. }));
        let Some(exe) = real_checker("a_callback_two_topics_release_from_another_cpu_is_one_queue")
        else {
            return;
        };
        let mut tampered = on_quiet(&fan_in, &plan);
        r.check_with_lean(&Checker::Found(exe.clone()));
        for node in ["/lidar", "/detect", "/brake"] {
            assert!(
                matches!(kind(&r, node), Kind::Proved { .. }),
                "{node}: {:?}",
                kind(&r, node)
            );
        }
        // The control: brake's second task stated with no more jitter than
        // its producer's own fails the hop check against that stream, in
        // every line that states it, and brake is not proved.
        let tamper = |system: &mut SystemCase, names: &[Vec<String>]| {
            for (case, names) in system.cases.iter_mut().zip(names) {
                let brake: Vec<usize> = (0..names.len())
                    .filter(|&i| names[i] == "/brake/obstacles")
                    .collect();
                if let [_, second] = brake[..] {
                    case.facts.tasks[second].jitter = 0;
                }
            }
        };
        for (system, names) in &mut tampered.systems {
            tamper(system, names);
        }
        for r in &mut tampered.restated {
            if let Ok(x) = &mut r.system {
                tamper(&mut x.system, &r.names);
            }
        }
        tampered.check_with_lean(&Checker::Found(exe));
        assert!(
            !matches!(kind(&tampered, "/brake"), Kind::Proved { .. }),
            "{:?}",
            kind(&tampered, "/brake")
        );
    }
    /// Whichever of a callback's tasks is answered first, a refusal of any
    /// one of them is the callback's answer.
    #[test]
    fn a_callback_of_several_tasks_keeps_the_least_answer() {
        for order in [["bounded", "not_shown"], ["not_shown", "bounded"]] {
            let mut answers = BTreeMap::new();
            for a in order {
                keep_least(&mut answers, "/brake/obstacles", a.to_string());
            }
            assert_eq!(answers["/brake/obstacles"], "not_shown", "{order:?}");
        }
        let mut answers = BTreeMap::new();
        keep_least(&mut answers, "/x", "bounded".into());
        keep_least(&mut answers, "/x", "bounded".into());
        assert_eq!(answers["/x"], "bounded");
    }

    /// A callback stated as several tasks is answered by the least of them:
    /// where the checker refuses either of `/brake/obstacles`' two tasks and
    /// accepts the other, brake is neither proved nor `lean`.
    #[test]
    fn a_callback_of_several_tasks_is_refused_where_one_task_is() {
        let fan_in = CONTRACT
            .replace(
                "    sub: { scan: { link: local } }",
                "    sub: { scan: { link: local }, also: { link: local } }",
            )
            .replace("input: [scan] }", "input: [scan, also] }")
            .replace(
                "  lidar:\n    pub: { scan: {} }",
                "  lidar:\n    pub: { scan: {}, also: {} }",
            )
            .replace(
                "output: [scan], max_latency: 5ms }",
                "output: [scan], max_latency: 5ms }\n      \
                 again: { trigger: { timer: { rate: 20Hz } }, output: [also], max_latency: 5ms }",
            )
            + "  /also: { type: std_msgs/msg/Header, pub: [lidar/also], sub: [detect/also] }\n";
        let plan = PLAN.replace(
            "detect: { sched_class: SCHED_FIFO, priority: 20, core: 2,",
            "detect: { sched_class: SCHED_FIFO, priority: 20, core: 3,",
        );
        // Either task refused, whichever order the answers are read in.
        for which in [0, 1] {
            let mut r = on_quiet(&fan_in, &plan);
            let (system, names) = &r.systems[0];
            let (at, refused) = system
                .cases
                .iter()
                .zip(names)
                .enumerate()
                .find_map(|(k, (_, n))| {
                    let brake: Vec<usize> = (0..n.len())
                        .filter(|&i| n[i] == "/brake/obstacles")
                        .collect();
                    (brake.len() == 2).then(|| (k, brake[which]))
                })
                .unwrap();
            let id = system.cases[at].id.clone();
            // Every claim bounded but that one of brake's tasks, in each line that
            // states its CPU (the case and its `-given` twin).
            let dir = tempfile::tempdir().unwrap();
            let exe = dir.path().join(format!("rta-check-refuses-{which}"));
            {
                use std::os::unix::fs::PermissionsExt;
                std::fs::write(
                    &exe,
                    format!(
                        "#!/usr/bin/env python3\nimport json, sys\nfor line in sys.stdin:\n    s = \
                     json.loads(line)\n    for c in s.get('cases', [s]):\n        for k in \
                     c['claims']:\n            a = 'not_shown' if c['id'].startswith('{id}') \
                     and k['task'] == {refused} else 'bounded'\n            \
                     print(json.dumps({{'id': c['id'], 'task': k['task'], 'answer': a}}))\n"
                    ),
                )
                .unwrap();
                std::fs::set_permissions(&exe, std::fs::Permissions::from_mode(0o755)).unwrap();
                executable(&exe);
            }
            r.check_with_lean(&Checker::Found(exe));
            let brake = r.paths.iter().find(|p| p.node == "/brake").unwrap();
            assert!(
                !matches!(brake.kind, Kind::Proved { .. }),
                "{:?}",
                brake.kind
            );
            assert!(!brake.lean, "task {which}: {:?}", brake.kind);
        }
    }

    /// #429: a set of one CPU confines a thread to it, as `core` does.
    #[test]
    fn a_set_of_one_cpu_is_that_cpu() {
        let one = PLAN.replace("core: 2,", "cpus: [2],");
        let r = on_quiet(CONTRACT, &one);
        assert_eq!(
            ms(&r, "/lidar"),
            on_quiet(CONTRACT, PLAN)
                .paths
                .iter()
                .find(|p| p.node == "/lidar")
                .and_then(|p| match p.outcome {
                    Outcome::Bounded(x) => Some(x as f64 / MS),
                    _ => None,
                })
        );
        assert_eq!(ms(&r, "/lidar"), Some(2.0));
        assert_eq!(
            r.paths.iter().find(|p| p.node == "/lidar").unwrap().cpu,
            Some(2)
        );
        assert_eq!(row(&kind(&r, "/lidar")), "R1");
    }

    /// #429: an empty set of CPUs is no set: the thread may run anywhere.
    #[test]
    fn an_empty_set_of_cpus_confines_nothing() {
        let r = on_quiet(CONTRACT, &PLAN.replace("core: 2,", "cpus: [],"));
        let m = missing(&r, "/lidar");
        assert!(
            m.iter().any(|m| m.starts_with("one CPU for /lidar")),
            "{m:?}"
        );
    }

    /// A loop that never settles: `l`'s timer on CPU 2 releases `x` on
    /// CPU 3, which releases `h`, which preempts `l` on CPU 2. Each round
    /// raises the next (the engine's own case, `analyse`'s unsettled test).
    /// `host` is added to the quiet host's terms.
    fn unsettled(host: &[&str]) -> Responses {
        let launch = r#"<launch><node pkg="p" exec="h" name="h"/><node pkg="p" exec="l" name="l"/><node pkg="p" exec="x" name="x"/></launch>"#;
        let contract = r#"
nodes:
  l:
    pub: { lo: {} }
    paths:
      tick: { trigger: { timer: { rate: 100Hz } }, output: [lo], max_latency: 50ms }
      also: { trigger: { timer: { rate: 1Hz } }, output: [lo], max_latency: 50ms }
  x:
    sub: { lo: { link: zero } }
    pub: { xo: {} }
    paths:
      relay: { trigger: { input: [lo] }, output: [xo], max_latency: 50ms }
  h:
    sub: { xo: { link: zero } }
    pub: { ho: {} }
    paths:
      act: { trigger: { input: [xo] }, output: [ho], max_latency: 50ms }
links:
  zero: { max_transport: 0ms }
topics:
  /lo: { type: std_msgs/msg/Header, pub: [l/lo], sub: [x/lo] }
  /xo: { type: std_msgs/msg/Header, pub: [x/xo], sub: [h/xo] }
  /ho: { type: std_msgs/msg/Header, pub: [h/ho] }
"#;
        let plan = "target: posix\npriority_assignment: manual\n\
             resources: { rt_priority_band: { min: 10, max: 40 } }\noverrides:\n  \
             h: { sched_class: SCHED_FIFO, priority: 30, core: 2, budget: 4500us }\n  \
             l: { sched_class: SCHED_FIFO, priority: 20, core: 2, budgets: { tick: 1ms, also: 1us } }\n  \
             x: { sched_class: SCHED_FIFO, priority: 20, core: 3, budget: 101us }\n";
        let mut q = quiet();
        q.extend(host.iter().map(|h| h.to_string()));
        let q: Vec<&str> = q.iter().map(String::as_str).collect();
        run(launch, contract, plan, &q, false)
    }

    /// #429: a callback whose time does not settle names the others that keep
    /// raising it, never itself.
    #[test]
    fn an_unsettled_callback_names_the_others_that_raise_it() {
        let r = unsettled(&[]);
        let of = |node: &str| {
            r.paths
                .iter()
                .find(|p| p.node == node)
                .map(|p| p.outcome.clone())
        };
        assert_eq!(of("/h"), Some(Outcome::Unsettled));
        let said: Vec<String> = r
            .diagnostics()
            .into_iter()
            .map(|d| d.message)
            .filter(|m| m.starts_with("/h/act has no response time"))
            .collect();
        assert_eq!(said.len(), 1, "{said:?}");
        assert!(
            said[0].contains("does not settle, together with /l/also, /l/tick."),
            "{said:?}"
        );
    }

    /// #429: where the limit on real-time work is off, a CPU whose times do
    /// not settle, or are not bounded, leaves an unknown share to
    /// best-effort threads, named; a 6.12 kernel's server keeps one, whether
    /// the limit was read or not.
    #[test]
    fn what_a_cpu_leaves_best_effort_threads_names_what_is_missing() {
        let unbounded = |r: &Responses| -> Vec<String> {
            r.diagnostics()
                .into_iter()
                .filter(|d| d.rule_id.starts_with("best-effort"))
                .map(|d| d.message)
                .collect()
        };
        let off = hosts::model("6.8.0-rt", true, -1);
        let said = unbounded(&unsettled(&[&off]));
        assert!(
            said.iter().any(|m| m.contains("on CPU 2")
                && m.contains("NOT BOUNDED")
                && m.contains(&format!("{UNSETTLED} for /h/xo"))),
            "{said:?}"
        );
        // Not bounded for a missing cost.
        let h = [off.clone(), QUIET.to_string()];
        let h: Vec<&str> = h.iter().map(String::as_str).collect();
        let r = run(
            LAUNCH,
            CONTRACT,
            &PLAN.replace(", budget: 2ms", ""),
            &h,
            false,
        );
        let said = unbounded(&r);
        assert!(
            said.iter()
                .any(|m| m.contains("NOT BOUNDED") && m.contains("execution time of /lidar")),
            "{said:?}"
        );
        // #608: by its own rule, a warning-free info, and only where the
        // limit is off: with it on, the kernel keeps a share.
        let rule = |r: &Responses| -> Vec<Severity> {
            r.diagnostics()
                .into_iter()
                .filter(|d| d.rule_id == "best-effort-share-unbounded")
                .map(|d| d.severity)
                .collect()
        };
        assert_eq!(rule(&r), [Severity::Info]);
        let on = [hosts::model("6.8.0-rt", true, 950_000), QUIET.to_string()];
        let on: Vec<&str> = on.iter().map(String::as_str).collect();
        assert_eq!(
            rule(&run(
                LAUNCH,
                CONTRACT,
                &PLAN.replace(", budget: 2ms", ""),
                &on,
                false
            )),
            Vec::<Severity>::new()
        );
        // Unread on 6.12: the server keeps a share, so nothing is said.
        let unread = hosts::model("6.12.0-rt", true, -1)
            .replace("\"rt_runtime_us\":{\"value\":\"-1\"},", "");
        assert!(!unread.contains("rt_runtime_us"), "{unread}");
        let h = [unread, QUIET.to_string()];
        let h: Vec<&str> = h.iter().map(String::as_str).collect();
        assert_eq!(
            unbounded(&run(LAUNCH, CONTRACT, PLAN, &h, false)),
            Vec::<String>::new()
        );
    }

    /// #429: the window the starvation check looks at is the host's period of
    /// the limit (`sched_rt_period_us`), not a second. lidar: 300 ms twice a
    /// second, 60 %. In half a second it can take 600 ms, a run and one that
    /// ends in it; in a second 900 ms.
    #[test]
    fn the_starvation_window_is_the_hosts_period() {
        let bursty = CONTRACT.replace(
            "rate: 50Hz } }, output: [scan], max_latency: 5ms",
            "rate: 2Hz } }, output: [scan], max_latency: 500ms",
        );
        let plan = PLAN
            .replace("core: 2, budget: 2ms", "core: 2, budget: 300ms")
            .replace("priority: 20, core: 2,", "priority: 20, core: 3,")
            .replace("priority: 25, core: 2,", "priority: 25, core: 3,");
        let starved = |period_us: &str| {
            let host = hosts::model("6.8.0-rt", true, -1).replace(
                "\"rt_period_us\":{\"value\":\"1000000\"}",
                &format!("\"rt_period_us\":{{\"value\":\"{period_us}\"}}"),
            );
            let h = [host, QUIET.to_string()];
            let h: Vec<&str> = h.iter().map(String::as_str).collect();
            run(LAUNCH, &bursty, &plan, &h, false)
                .diagnostics()
                .into_iter()
                .filter(|d| d.rule_id == "best-effort-starved")
                .map(|d| d.message)
                .collect::<Vec<_>>()
        };
        assert_eq!(starved("1000000"), Vec::<String>::new());
        let half = starved("500000");
        assert_eq!(half.len(), 1, "{half:?}");
        assert!(
            half[0].contains("on CPU 2") && half[0].contains("of every 500 ms"),
            "{half:?}"
        );
        // A period of 0 is no period: a second.
        assert_eq!(starved("0"), Vec::<String>::new());
    }

    /// #429: a bound that a message keeps from a proof is marked so only where
    /// the message is all that keeps it. A CPU where a thread runs several
    /// callbacks in rclcpp's order used to be such a reason; since ros-contract
    /// #232 that thread is stated (its callbacks wait a pass), so the message
    /// is named there too, and nothing about the CPU is.
    #[test]
    fn a_message_is_named_only_where_it_alone_keeps_a_proof_away() {
        let two = CONTRACT.replace(
            "      brake: { trigger: { input: [obstacles] }, output: [cmd], max_latency: 15ms }",
            "      brake: { trigger: { input: [obstacles] }, output: [cmd], max_latency: 15ms }\n      \
             beat: { trigger: { timer: { rate: 10Hz } }, output: [cmd], max_latency: 15ms }",
        );
        let path =
            |r: &Responses, node: &str| r.paths.iter().find(|p| p.node == node).cloned().unwrap();
        // Alone, detect's message is what keeps its bound from a proof.
        let r = on_quiet(CONTRACT, PLAN);
        assert!(path(&r, "/detect").message.is_some());
        // With brake's two callbacks on the CPU, stated as waiting a pass,
        // the message is still what keeps it.
        let r = on_quiet(&two, PLAN);
        let d = path(&r, "/detect");
        assert!(d.message.is_some(), "{:?}", d.kind);
        match d.kind {
            Kind::Bounded { why, .. } => {
                assert!(
                    !why.contains("several callbacks in rclcpp's order"),
                    "{why}"
                )
            }
            k => panic!("{k:?}"),
        }
    }

    /// #429: the explanation names a callback's runs only where it ran more
    /// than once, and says when the certificate leaves a bound out.
    #[test]
    fn the_explanation_counts_runs_and_names_an_unstated_bound() {
        let once = on_quiet(CONTRACT, PLAN).render();
        assert!(once.contains("= /lidar/sample 2.00 ms\n"), "{once}");
        assert!(!once.contains("in 1 runs"), "{once}");
        assert!(
            once.contains(
                "The certificate leaves this bound out: it counts messages with what sends them"
            ),
            "{once}"
        );
        let more = on_quiet(CONTRACT, &PLAN.replace("budget: 3ms", "budget: 9ms")).render();
        assert!(
            more.contains(
                "= /brake/obstacles 27.00 ms in 3 runs + /lidar/sample 4.00 ms in 2 runs"
            ),
            "{more}"
        );
    }

    /// #429: a jitter past its bound is said so in the explanation, and a
    /// chain's jitter equal to its bound is within it.
    #[test]
    fn a_jitter_is_past_its_bound_only_above_it() {
        let contract = CONTRACT
            .replace(
                "output: [obstacles], max_latency: 12ms",
                "output: [obstacles], max_latency: 12ms, min_latency: 6ms, max_jitter: 4ms",
            )
            .replace(
                "output: [cmd], max_latency: 15ms",
                "output: [cmd], max_latency: 15ms, min_latency: 2ms",
            )
            .replace(
                "max_latency: 60ms }",
                "max_latency: 60ms, max_jitter: 10ms }",
            );
        let r = on_quiet(&contract, PLAN);
        assert!(
            r.render()
                .contains("varies by up to 5.00 ms, past max_jitter 4 ms"),
            "{}",
            r.render()
        );
        // The chain: 8 to 18 ms, 10 ms, at its bound.
        assert_eq!(r.chains[0].best_ms, Some(8.0));
        assert!(
            !r.diagnostics()
                .iter()
                .any(|d| d.rule_id == "chain-response-jitter"),
            "{:?}",
            r.diagnostics()
        );
    }

    /// #429: a bound rests on every node that shares its CPU, and on no
    /// producer that is not real-time: an ordinary thread's execution time
    /// is in no bound.
    #[test]
    fn a_bound_rests_on_its_cpus_nodes_and_no_ordinary_producer() {
        let of = |r: &Responses, node: &str| {
            let p = r.paths.iter().find(|p| p.node == node).unwrap();
            p.depends_on
                .iter()
                .map(String::as_str)
                .collect::<Vec<_>>()
                .join(" ")
        };
        let r = on_quiet(CONTRACT, PLAN);
        assert_eq!(of(&r, "/lidar"), "/brake /detect /lidar");
        let ordinary = PLAN.replace(
            "  lidar: { sched_class: SCHED_FIFO, priority: 30, core: 2, budget: 2ms }\n",
            "",
        );
        let r = on_quiet(CONTRACT, &ordinary);
        assert_eq!(of(&r, "/detect"), "/brake /detect");
        // Nor through one: lidar releases detect, ordinary, which releases
        // brake, alone on CPU 3.
        let between = PLAN
            .replace(
                "  detect: { sched_class: SCHED_FIFO, priority: 20, core: 2, budget: 8ms }\n",
                "",
            )
            .replace("priority: 25, core: 2,", "priority: 25, core: 3,");
        let r = on_quiet(CONTRACT, &between);
        assert_eq!(of(&r, "/brake"), "/brake");
    }

    /// Two timers on CPU 2 and no message: lidar above beat, whose budget is
    /// `beat` (`", budget: 3ms"`, or `""` for none).
    fn timers(beat: &str) -> Responses {
        let launch = r#"<launch><node pkg="p" exec="lidar" name="lidar"/><node pkg="p" exec="beat" name="beat"/></launch>"#;
        let contract = r#"
nodes:
  lidar:
    pub: { scan: {} }
    paths:
      sample: { trigger: { timer: { rate: 50Hz } }, output: [scan], max_latency: 5ms }
  beat:
    pub: { tick: {} }
    paths:
      tick: { trigger: { timer: { rate: 10Hz } }, output: [tick], max_latency: 50ms }
topics:
  /scan: { type: std_msgs/msg/Header, pub: [lidar/scan] }
  /tick: { type: std_msgs/msg/Header, pub: [beat/tick] }
"#;
        let plan = format!(
            "target: posix\npriority_assignment: manual\n\
             resources: {{ rt_priority_band: {{ min: 10, max: 40 }} }}\noverrides:\n  \
             lidar: {{ sched_class: SCHED_FIFO, priority: 30, core: 2, budget: 2ms }}\n  \
             beat: {{ sched_class: SCHED_FIFO, priority: 20, core: 2{beat} }}\n"
        );
        let q = quiet();
        let q: Vec<&str> = q.iter().map(String::as_str).collect();
        run(launch, contract, &plan, &q, false)
    }

    /// #429: a callback of no known cost on a CPU keeps the others there from
    /// a proof, even those above it, whose bound does not depend on it.
    #[test]
    fn a_callback_of_no_known_cost_keeps_its_cpu_from_a_proof() {
        assert_eq!(
            kind(&timers(", budget: 3ms"), "/lidar"),
            Kind::Proved { row: "R1" }
        );
        let r = timers("");
        assert!(
            matches!(kind(&r, "/lidar"), Kind::Bounded { .. }),
            "{:?}",
            kind(&r, "/lidar")
        );
    }

    #[test]
    fn each_unbounded_path_cites_what_it_misses() {
        let plan = PLAN
            .replace(
                "priority: 20, core: 2, budget: 8ms",
                "priority: 20, core: 3",
            )
            .replace(", budget: 3ms", "");
        let text = on_quiet(CONTRACT, &plan).render();
        let line = |head: &str| {
            let mut lines = text.lines().skip_while(|l| !l.contains(head));
            lines.nth(1).unwrap_or_default().trim().to_string()
        };
        assert_eq!(
            line("/brake/brake  ["),
            "over 2.00 ms  NOT BOUNDED: missing 1, 2",
            "{text}"
        );
        assert_eq!(
            line("/detect/detect  ["),
            "over 0.00 ms  NOT BOUNDED: missing 2",
            "{text}"
        );
        assert!(
            text.contains("     1. the execution time of /brake's"),
            "{text}"
        );
        assert!(
            text.contains("     2. the execution time of /detect's"),
            "{text}"
        );
        // No chain here: the path's own note.
        let text = unsettled(&[]).render();
        assert!(text.contains("NOT BOUNDED: missing 1\n"), "{text}");
        assert!(
            text.contains("     1. response times that settle"),
            "{text}"
        );
    }

    /// #429: a chain charges the paths on its route, not its stimulus.
    #[test]
    fn a_chain_charges_its_hops_not_its_stimulus() {
        let r = on_quiet(CONTRACT, PLAN);
        let hops: Vec<(&str, &str)> = r.chains[0]
            .hops
            .iter()
            .map(|(n, p)| (n.as_str(), p.as_str()))
            .collect();
        assert_eq!(hops, [("/detect", "detect"), ("/brake", "brake")]);
    }

    /// #429: a consumer on a cluster names why its producer gives it no
    /// arrival: a producer on another cluster, one whose thread runs several
    /// callbacks there, and one on a CPU whose own release is not known.
    #[test]
    fn a_cluster_names_why_its_producer_gives_no_arrival() {
        let beat = |node: &str, c: &str| {
            let path = format!("      {node}: {{ trigger: {{ input: [");
            let at = c.find(&path).unwrap();
            let end = at + c[at..].find('\n').unwrap() + 1;
            let mut c = c.to_string();
            c.insert_str(
                end,
                "      beat: { trigger: { timer: { rate: 10Hz } }, output: [cmd], max_latency: 50ms }\n",
            );
            c
        };
        let apart = PLAN
            .replace("priority: 30, core: 2,", "priority: 30, core: 0,")
            .replace("priority: 20, core: 2,", "priority: 20, cpus: [0, 1],")
            .replace("priority: 25, core: 2,", "priority: 25, cpus: [2, 3],");
        let says = |contract: &str, plan: &str, what: &str| {
            let r = on_quiet(contract, plan);
            let m = missing(&r, "/brake");
            assert!(m.iter().any(|m| m.contains(what)), "{what}: {m:?}");
        };
        says(
            CONTRACT,
            &apart,
            "global analysis takes no producer from another cluster yet",
        );
        says(
            &beat("detect", CONTRACT),
            &apart,
            "has several callbacks, and global analysis treats a thread as one task",
        );
        // detect on one CPU, released by lidar, which is not real-time.
        let ordinary = PLAN
            .replace(
                "  lidar: { sched_class: SCHED_FIFO, priority: 30, core: 2, budget: 2ms }\n",
                "",
            )
            .replace("priority: 20, core: 2,", "priority: 20, core: 1,")
            .replace("priority: 25, core: 2,", "priority: 25, cpus: [2, 3],");
        says(CONTRACT, &ordinary, "/lidar is not a real-time node");
    }

    /// #653: which stated interrupt source a run's source is held to.
    #[test]
    fn a_stated_source_names_the_interrupt_it_is() {
        for (name, kind, number, names) in [
            ("irq 42", "hard", Some(42), true),
            ("eth0 (irq 42)", "thread", Some(42), true),
            ("irq/42-eth0", "hard", Some(42), true),
            ("irq 420", "hard", Some(42), false),
            ("eth0", "hard", Some(42), false),
            ("NET_RX softirq", "soft", Some(3), true),
            ("timer", "soft", Some(3), false),
            ("ksoftirqd", "ksoftirqd", None, true),
            ("interrupts", "hard", Some(42), false),
        ] {
            assert_eq!(
                names_source(name, kind, number),
                names,
                "{name} {kind} {number:?}"
            );
        }
    }

    /// #407, ros-contract format 12: lidar alone on the cluster [2, 3]. Its
    /// case is written only with a dispatch lag stated, the kernel's
    /// isolated CPUs known and none in the cluster, and real-time throttling
    /// off; each missing premise is named. Written, it states every
    /// interrupt source, and ros-contract's checker certifies it, the lag
    /// printed as a measured assumption. The path reports its task's claim
    /// plus its own wake-up (#653), and `check --against` a dispatch-lag
    /// measurement run judges the stated lag and interrupt sources.
    #[test]
    fn a_cluster_is_written_as_format_12_only_on_its_premises() {
        let plan = PLAN
            .replace("priority: 30, core: 2,", "priority: 30, cpus: [2, 3],")
            .replace("priority: 20, core: 2,", "priority: 20, core: 4,")
            .replace("priority: 25, core: 2,", "priority: 25, core: 5,");
        let host = |iso: Option<&str>, runtime: i64| {
            let m = hosts::model("6.8.0-rt", true, runtime);
            let m = match iso {
                Some(cpus) => m.replace(
                    "\"cpus_online\"",
                    &format!("\"cpus_isolated\":{{\"value\":\"{cpus}\"}},\"cpus_online\""),
                ),
                None => m,
            };
            // The interrupts cost something: one source. And a thread's
            // wake-up does too, so the path's bound is checked as its claim
            // plus a wake-up that is not 0.
            let terms = QUIET
                .replace(
                    "interrupts: { cost: 0us, period: 10ms,",
                    "interrupts: { cost: 50us, period: 10ms,",
                )
                .replace(
                    "kernel_blocking: { longest: 0us,",
                    "kernel_blocking: { longest: 7us,",
                );
            assert_eq!(
                terms.matches("50us").count() + terms.matches("7us").count(),
                2
            );
            vec![m, terms]
        };
        let with = |lag: Option<Ns>, h: Vec<String>| {
            DISPATCH_LAG.with(|l| l.set(lag));
            let h: Vec<&str> = h.iter().map(String::as_str).collect();
            let r = run(LAUNCH, CONTRACT, &plan, &h, false);
            DISPATCH_LAG.with(|l| l.set(None));
            r
        };
        let why = |r: &Responses| match &r.clusters[..] {
            [(set, Err(w))] if set == &[2, 3] => w.clone(),
            c => panic!("{c:?}"),
        };
        let unstated = with(None, host(None, -1));
        let w = why(&unstated);
        assert!(w.contains("no dispatch lag is stated"), "{w}");
        assert!(w.contains("`cpus_isolated`"), "{w}");
        assert!(
            unstated
                .render()
                .contains("Cluster [2, 3]: not written as ros-contract format 12")
        );
        assert!(!unstated.certificates().unwrap().contains("\"format\":12"));
        let w = why(&with(Some(20_000), host(Some("3"), -1)));
        assert!(
            w.contains("CPU 3 is isolated (`isolcpus`)")
                && !w.contains("no dispatch lag is stated"),
            "{w}"
        );
        let w = why(&with(Some(20_000), host(Some(""), 950_000)));
        assert!(w.contains("real-time throttling is not shown off"), "{w}");

        let mut r = with(Some(20_000), host(Some(""), -1));
        let [(_, Ok((case, names, _)))] = &r.clusters[..] else {
            panic!("{:?}", r.clusters)
        };
        assert_eq!(case.facts.cluster.cpus, 2);
        assert_eq!(case.facts.cluster.lag, Some(20_000));
        assert!(
            !case
                .facts
                .cluster
                .irq
                .as_deref()
                .unwrap_or_default()
                .is_empty(),
            "the host's interrupts are sources"
        );
        assert_eq!(case.claims.len(), names.len(), "{case:?}");
        let n = case.claims.len();
        assert!(r.certificates().unwrap().contains("\"format\":12"));
        // #653: with its case written, lidar's bound is its claim (with its
        // own wake-up); with none, it has none.
        assert!(matches!(kind(&unstated, "/lidar"), Kind::NotBounded));
        assert!(
            matches!(kind(&r, "/lidar"), Kind::Bounded { row: "R12", .. }),
            "{:?}",
            kind(&r, "/lidar")
        );
        // #648: a bound from the cluster reads the cluster's word, and
        // `--require certified` holds it to that.
        let clustered = |r: &Responses| -> Vec<PathResponse> {
            r.paths
                .iter()
                .filter(|p| {
                    p.callbacks
                        .iter()
                        .any(|c| r.cluster_callbacks.contains_key(c))
                })
                .cloned()
                .collect()
        };
        let held = |r: &Responses| {
            crate::ros::require::require_certified(
                r,
                &crate::ros::manifest_loader::ManifestIndex::default(),
                &crate::ros::require::Selector::All,
            )
            .unwrap()
        };
        let failed = |r: &Responses, p: &PathResponse| {
            let at = format!("nodes.{}.paths.{}", p.node, p.path);
            held(r).into_iter().find(|d| d.path == at)
        };
        let outcomes =
            |r: &Responses| -> Vec<Outcome> { r.paths.iter().map(|p| p.outcome.clone()).collect() };
        let before = outcomes(&r);
        assert!(!clustered(&r).is_empty(), "the cluster bounds a path");
        // #653: each callback's bound before its wake-up is exactly its
        // task's claim in the written case, and a path of one callback
        // reports that claim plus its own thread's wake-up, no more.
        let claim = |k: usize| {
            case.claims
                .iter()
                .find(|c| ix(c.task) == k)
                .map(|c| c.r)
                .expect("every task is claimed")
        };
        for (cb, (_, _, k)) in &r.cluster_callbacks {
            assert_eq!(r.before_wake.get(cb), Some(&claim(*k)), "{cb}");
        }
        for p in clustered(&r) {
            let [cb] = p.callbacks.as_slice() else {
                continue;
            };
            let (_, _, k) = r.cluster_callbacks[cb];
            assert_eq!(p.outcome, Outcome::Bounded(claim(k) + r.wake), "{cb}");
            assert_eq!(r.wake, 7_000, "the wake-up is charged, not 0");
        }
        // The case's lag is the Δ the word names.
        let [(_, Ok((_, _, said)))] = &r.clusters[..] else {
            panic!("{:?}", r.clusters)
        };
        assert!(
            said.contains(&format!(
                "a dispatch lag of {} ms",
                case.facts.cluster.lag.unwrap() as f64 / MS
            )),
            "{said}"
        );
        // Each reports its task's claim, plus its thread's wake-up: not
        // checked yet, so Analysed, and --require fails it.
        for p in clustered(&r) {
            assert!(matches!(p.outcome, Outcome::Bounded(_)), "{:?}", p.outcome);
            match p.word() {
                Word::Analysed(why) => assert!(why.contains("was not checked"), "{why}"),
                w => panic!("{w:?}"),
            }
            assert_eq!(failed(&r, &p).expect("held").rule_id, "bound-not-certified");
        }
        // Each path's word once it reports a bound: here, at its claim.
        let bounded_at = |r: &Responses| -> Vec<PathResponse> {
            clustered(r)
                .into_iter()
                .map(|mut p| {
                    let k = p
                        .callbacks
                        .iter()
                        .find_map(|c| r.cluster_callbacks.get(c))
                        .unwrap()
                        .2;
                    let claim = r
                        .clusters
                        .iter()
                        .find_map(|(_, c)| c.as_ref().ok())
                        .and_then(|(case, _, _)| case.claims.iter().find(|c| ix(c.task) == k))
                        .unwrap()
                        .r;
                    p.outcome = Outcome::Bounded(claim);
                    p
                })
                .collect()
        };
        for p in bounded_at(&r) {
            match p.word() {
                Word::Analysed(why) => assert!(why.contains("was not checked"), "{why}"),
                w => panic!("{w:?}"),
            }
        }
        // Refused: Analysed, naming how many claims were bounded.
        let dir = tempfile::tempdir().unwrap();
        let mut refused = r.clone();
        refused.check_with_lean(&Checker::Found(stub_checker(dir.path(), "reject")));
        assert_eq!(outcomes(&refused), before);
        for p in bounded_at(&refused) {
            match p.word() {
                Word::Analysed(why) => {
                    assert!(
                        why.contains(&format!("bounded 0 of its {n} claims")),
                        "{why}"
                    )
                }
                w => panic!("{w:?}"),
            }
        }
        // #653: `check --against` a dispatch-lag measurement run. The cluster
        // states a lag of 0.02 ms and one source of 50 us every 10 ms.
        let mut accepted = r.clone();
        accepted.check_with_lean(&Checker::Found(stub_checker(dir.path(), "accept")));
        let words = |r: &Responses| -> Vec<Word> {
            let words: Vec<Word> = bounded_at(r).into_iter().map(|p| p.word()).collect();
            assert!(!words.is_empty());
            words
        };
        assert!(
            words(&accepted)
                .iter()
                .all(|w| matches!(w, Word::Certified { .. })),
            "{:?}",
            words(&accepted)
        );
        let lag_premise = |set: &str, longest: Ns, complete: bool| {
            format!(
                r#"{{"premise":"dispatch_lag","status":"not_judged","detail":"d","complete":{complete},
                "threads":[{{"cpus":{set},"longest_ns":{longest},"complete":true}}]}}"#
            )
        };
        let irq_premise = |handler: Ns, pair: Ns| {
            format!(
                r#"{{"premise":"cluster_interrupts","status":"not_judged","detail":"d","complete":true,
                "window":"binned","interrupts":{{"bin_ns":10000000,
                "sources":[{{"kind":"hard","number":42,"longest_ns":{handler}}}],
                "cpus":[{{"cpu":2,"busiest_pair_ns":{pair}}}]}}}}"#
            )
        };
        let against = |premises: &[String]| -> Responses {
            let run = tempfile::tempdir().unwrap();
            std::fs::write(
                run.path().join("premises.json"),
                format!(
                    r#"{{"format":1,"run":{{"start_unix_ms":1798000000000,"end_unix_ms":1798000600000}},
                    "premises":[{}]}}"#,
                    premises.join(",")
                ),
            )
            .unwrap();
            let mut b = accepted.clone();
            b.against_run(run.path());
            b
        };
        let analysed = |r: &Responses| -> Vec<String> {
            words(r)
                .into_iter()
                .map(|w| match w {
                    Word::Analysed(why) => why,
                    w => panic!("{w:?}"),
                })
                .collect()
        };
        // Within everything stated, or a run that measured nothing: unchanged.
        for kept in [
            against(&[
                lag_premise("[2, 3]", 15_000, true),
                irq_premise(40_000, 40_000),
            ]),
            against(&[]),
            // A lag on another set says nothing of this one.
            against(&[lag_premise("[4, 5]", 9_000_000, true)]),
        ] {
            assert!(
                words(&kept)
                    .iter()
                    .all(|w| matches!(w, Word::Certified { .. })),
                "{:?}",
                words(&kept)
            );
        }
        // A lag past the stated one: refuted, with the claim at that lag.
        for why in analysed(&against(&[lag_premise("[2, 3]", 30_000, true)])) {
            assert!(
                why.contains("waited 0.030 ms")
                    && why.contains("past the stated dispatch lag of 0.020 ms")
                    && why.contains("a figure of this run, not a bound"),
                "{why}"
            );
        }
        // An incomplete figure is unknown, and backs nothing.
        for why in analysed(&against(&[lag_premise("[2, 3]", 15_000, false)])) {
            assert!(
                why.contains("dispatch_lag is incomplete, so unknown"),
                "{why}"
            );
        }
        // A handler longer than any stated source, and a busier window.
        for why in analysed(&against(&[irq_premise(60_000, 40_000)])) {
            assert!(
                why.contains("hard 42 ran 0.060 ms at once, past the largest stated source's cost"),
                "{why}"
            );
        }
        for why in analysed(&against(&[irq_premise(40_000, 120_000)])) {
            assert!(
                why.contains("CPU 2 spent 0.120 ms in interrupts in its busiest two adjacent")
                    && why.contains("never the reverse"),
                "{why}"
            );
        }
        let Some(exe) = real_checker("a_cluster_is_written_as_format_12_only_on_its_premises")
        else {
            return;
        };
        // A claim one nanosecond under: the checker refuses it, and the
        // cluster's bounds read Analysed.
        let mut under = r.clone();
        if let Some((_, Ok((case, _, _)))) = under.clusters.first_mut() {
            case.claims[0].r -= 1;
        }
        under.check_with_lean(&Checker::Found(exe.clone()));
        assert_eq!(outcomes(&under), before);
        assert!(
            under.cluster_answers[&vec![2, 3]].0 < n,
            "{:?}",
            under.cluster_answers
        );
        for p in bounded_at(&under) {
            assert!(matches!(p.word(), Word::Analysed(_)), "{:?}", p.word());
        }
        r.check_with_lean(&Checker::Found(exe));
        assert_eq!(outcomes(&r), before, "the checker changes no number");
        // Certified: assuming the measured lag, never guaranteed; a reported
        // bound under the claim is not what was certified.
        for p in bounded_at(&r) {
            let Word::Certified { assuming } = p.word() else {
                panic!("{:?}", p.word())
            };
            assert!(
                assuming.iter().any(|a| a
                    .starts_with("its cluster's premises: a dispatch lag of 0.02 ms (measured")),
                "{assuming:?}"
            );
            assert!(!p.word().headline().contains("guaranteed"));
            let mut low = p.clone();
            let Outcome::Bounded(x) = p.outcome else {
                unreachable!()
            };
            low.outcome = Outcome::Bounded(x - 1);
            assert!(matches!(low.word(), Word::Analysed(_)), "{:?}", low.word());
        }
        // Every callback of a path must be backed: one certified callback
        // never certifies the path alone.
        let one = bounded_at(&r).remove(0);
        assert!(one.word().is_certified());
        let first = one.cluster[0].clone();
        // A second callback on another cluster, not checked.
        let mut split = one.clone();
        split.callbacks.push("/lidar/second".into());
        split.cluster.push(ClusterBacking {
            callback: "/lidar/second".into(),
            set: vec![6, 7],
            task: 0,
            state: ClusterState::Unchecked("not checked".into()),
            refuted: None,
        });
        match split.word() {
            Word::Analysed(why) => assert!(
                why.starts_with("/lidar/second: its cluster on CPUs [6, 7] was not checked"),
                "{why}"
            ),
            w => panic!("{w:?}"),
        }
        // Both certified: Certified.
        let mut both = split.clone();
        both.cluster[1].state = first.state.clone();
        assert!(both.word().is_certified(), "{:?}", both.word());
        // A second callback no cluster bounds, whose path certificate was
        // not accepted.
        let mut mixed = one.clone();
        mixed.callbacks.push("/lidar/own".into());
        mixed.lean = false;
        match mixed.word() {
            Word::Analysed(why) => assert!(why.starts_with("/lidar/own is not bounded"), "{why}"),
            w => panic!("{w:?}"),
        }
        mixed.kind = Kind::Proved { row: "R1" };
        mixed.lean = true;
        assert!(mixed.word().is_certified(), "{:?}", mixed.word());
        // The real paths: Certified, naming the assumed lag and the stall
        // it does not cover, and --require passes them.
        for p in clustered(&r) {
            let Word::Certified { assuming } = p.word() else {
                panic!("{:?}", p.word())
            };
            assert!(
                assuming
                    .iter()
                    .any(|a| a.contains("#407 measured rare stalls of about 1 ms")),
                "{assuming:?}"
            );
            assert!(failed(&r, &p).is_none(), "{:?}", failed(&r, &p));
        }
        // --require passes a certified cluster bound.
        let mut passing = r.clone();
        let certified = bounded_at(&r);
        for p in &mut passing.paths {
            if let Some(q) = certified
                .iter()
                .find(|q| q.node == p.node && q.path == p.path)
            {
                *p = q.clone();
            }
        }
        for p in &certified {
            assert!(failed(&passing, p).is_none(), "{:?}", failed(&passing, p));
        }
        assert!(r.lean_rejected.is_empty(), "{:?}", r.lean_rejected);
        assert_eq!(r.cluster_answers.get(&vec![2, 3]), Some(&(n, n)));
        let text = r.render();
        assert!(
            text.contains(&format!(
                "certified by ros-contract's checker, {n} of {n} claims bounded"
            )) && text.contains("ASSUMED: a dispatch lag of 0.02 ms (measured")
                && text.contains("1 with affinity unstated, counted on every CPU")
                && text.contains("hard interrupts do not nest"),
            "{text}"
        );
        assert!(matches!(
            kind(&r, "/lidar"),
            Kind::Bounded { row: "R12", .. }
        ));
    }

    /// ros-contract v0.3.87's keys: Δ from `measured.<target>.dispatch_lag`,
    /// and each interrupt row's `cpus` and `response`. A row whose CPUs miss
    /// the cluster is not counted; one with no CPUs stated is counted on
    /// every CPU; a stated response is the source's `R`, else its handler's
    /// cost under the stated premise that hard interrupts do not nest. A
    /// measured Δ is printed as a figure of a run, never a guarantee.
    #[test]
    fn a_cluster_reads_its_lag_and_interrupt_rows_from_the_platform_file() {
        let plan = PLAN
            .replace("priority: 30, core: 2,", "priority: 30, cpus: [2, 3],")
            .replace("priority: 20, core: 2,", "priority: 20, core: 4,")
            .replace("priority: 25, core: 2,", "priority: 25, core: 5,");
        let model = hosts::model("6.8.0-rt", true, -1).replace(
            "\"cpus_online\"",
            "\"cpus_isolated\":{\"value\":\"\"},\"cpus_online\"",
        );
        // The platform's rows, not `--host`'s single interrupts term.
        let terms: String = QUIET
            .lines()
            .filter(|l| !l.contains("interrupts:"))
            .map(|l| format!("{l}\n"))
            .collect();
        let platform = "dispatch_lag: { max: 30us, source: measured, n: 100, run: \"msi run 7\" }
interrupts:
  - { name: eth0, handler: { max: 20us, source: measured, n: 50, run: r1 },
      min_interarrival: { min: 1ms, source: stated, run: driver }, cpus: [2],
      response: { max: 40us, source: stated, run: \"irq nesting off\" } }
  - { name: nvme, handler: { max: 30us, source: measured, n: 50, run: r1 },
      min_interarrival: { min: 2ms, source: stated, run: driver }, cpus: [0, 1] }
  - { name: tick, handler: { max: 5us, source: measured, n: 50, run: r1 },
      min_interarrival: { min: 1ms, source: stated, run: HZ } }
";
        let host = hosts::with_platform(&[&model, &terms], platform);
        let lag = host.dispatch_lag().expect("read");
        assert_eq!((lag.lag, lag.measured), (30_000, true));
        let mut r = run_on(
            LAUNCH,
            CONTRACT,
            &plan,
            &host,
            crate::ros::composable_processes::ComposableProcesses::from_mode(false),
            false,
        );
        let [(_, Ok((case, _, assumed)))] = &r.clusters[..] else {
            panic!("{:?}", r.clusters)
        };
        let (case, assumed) = (case.clone(), assumed.clone());
        // #31: format 12 with a lag and a stated response, through
        // ros-contract's certificate crate (checked in `certificates`).
        let certs = r.certificates().unwrap();
        assert!(
            certs.contains("\"lag\":30000") && certs.contains("\"R\":40000"),
            "{certs}"
        );
        assert_eq!(case.facts.cluster.lag, Some(30_000));
        let irq: Vec<(Ns, Ns)> = case
            .facts
            .cluster
            .irq
            .iter()
            .flatten()
            .map(|s| (s.cost, s.r))
            .collect();
        // eth0 with its stated response; tick at its handler's cost; nvme,
        // on CPUs 0 and 1, not counted.
        assert_eq!(irq, [(20_000, 40_000), (5_000, 5_000)], "{case:?}");
        // #653: a lag below #407's stall names the stall it does not cover.
        assert!(
            assumed.contains("#407 measured rare stalls of about 1 ms"),
            "{assumed}"
        );
        // A stated lag reads ASSUMED; one of 1 ms or more carries no note.
        for (line, want, note) in [
            (
                "dispatch_lag: { max: 30us, source: stated, run: vendor }",
                "a dispatch lag of 0.03 ms (ASSUMED: stated, not measured;",
                true,
            ),
            (
                "dispatch_lag: { max: 1ms, source: measured, n: 100, run: \"msi run 7\" }",
                "a dispatch lag of 1 ms (measured: a figure of a run, not a guarantee;",
                false,
            ),
        ] {
            let platform = platform.replace(
                "dispatch_lag: { max: 30us, source: measured, n: 100, run: \"msi run 7\" }",
                line,
            );
            let host = hosts::with_platform(&[&model, &terms], &platform);
            let other = run_on(
                LAUNCH,
                CONTRACT,
                &plan,
                &host,
                crate::ros::composable_processes::ComposableProcesses::from_mode(false),
                false,
            );
            let [(_, Ok((_, _, said)))] = &other.clusters[..] else {
                panic!("{:?}", other.clusters)
            };
            assert!(said.contains(want), "{want}: {said}");
            assert_eq!(said.contains("#407 measured rare stalls"), note, "{said}");
        }
        // #680: on a skewed clock the case charges 10% more, and a run is
        // judged by what is stated: a lag of 31 us and a handler of 21 us are
        // past 30 and 20, and not past 33 and 22.
        {
            let r = run_on(
                LAUNCH,
                CONTRACT,
                &clocked(&plan, SKEW),
                &host,
                Default::default(),
                false,
            );
            let Ok((case, _, _)) = &r.clusters[0].1 else {
                panic!("{:?}", r.clusters)
            };
            assert_eq!(case.facts.cluster.lag, Some(33_000));
            let irq = case.facts.cluster.irq.as_ref().unwrap();
            assert_eq!((irq[0].cost, irq[0].r), (22_000, 44_000));
            let refuted = |lag: Ns, handler: Ns| {
                let run = format!(
                    r#"{{"format":1,"run":{{"start_unix_ms":0,"end_unix_ms":1}},"premises":[
                    {{"premise":"{DISPATCH_LAG_PREMISE}","status":"s","detail":"d",
                      "complete":true,"threads":[{{"cpus":[2,3],"longest_ns":{lag},
                      "complete":true}}]}},
                    {{"premise":"{CLUSTER_INTERRUPTS_PREMISE}","status":"s","detail":"d",
                      "complete":true,"interrupts":{{"bin_ns":1000000,"cpus":[],
                      "sources":[{{"kind":"eth0","longest_ns":{handler}}}]}}}}]}}"#
                );
                let mut r = r.clone();
                r.judge_clusters(
                    &serde_json::from_str(&run).unwrap(),
                    std::path::Path::new("run"),
                );
                let of = r.paths.iter().flat_map(|p| &p.cluster);
                of.filter_map(|b| b.refuted.clone()).collect::<String>()
            };
            assert_eq!(refuted(30_000, 20_000), "");
            let why = refuted(31_000, 20_000);
            assert!(
                why.contains("past the stated dispatch lag of 0.030"),
                "{why}"
            );
            let why = refuted(30_000, 21_000);
            assert!(why.contains("ran 0.021 ms at once"), "{why}");
        }
        for want in [
            "a dispatch lag of 0.03 ms (measured: a figure of a run, not a guarantee;",
            "2 interrupt source(s) (1 with affinity unstated, counted on every CPU; 1 more not \
             counted, its CPUs outside the cluster; 1 with no response stated: hard interrupts do \
             not nest)",
        ] {
            assert!(assumed.contains(want), "{want}: {assumed}");
        }
        let Some(exe) =
            real_checker("a_cluster_reads_its_lag_and_interrupt_rows_from_the_platform_file")
        else {
            return;
        };
        let n = case.claims.len();
        r.check_with_lean(&Checker::Found(exe));
        assert!(r.lean_rejected.is_empty(), "{:?}", r.lean_rejected);
        assert_eq!(r.cluster_answers.get(&vec![2, 3]), Some(&(n, n)));
    }

    /// #429: a reserved node's timer alarm costs its run and the threads below
    /// only where a ranked executor runs it; a plain node's alarm is its own
    /// reserved thread's. A reservation too short for its `sleep_setup` still
    /// has the bound the partition gives, named with what is missing. Other
    /// threads at the lowest priority of the band are real-time.
    #[test]
    fn a_reserved_nodes_alarm_is_charged_only_where_it_is_ranked() {
        const RESERVED: &str = "target: posix
priority_assignment: deadline_monotonic
reservations: required
resources: { rt_priority_band: { min: 10, max: 40 } }
overrides:
  lidar: { budget: 2ms }
  detect: { budget: 8ms }
  brake: { budget: 3ms }
";
        let stated = CONTRACT
            .replace(
                "sub: { scan: { link: local } }",
                "sub: { scan: { link: local, arrival_curve: { rate: 50Hz, burst: 1 } } }",
            )
            .replace(
                "sub: { obstacles: { link: local } }",
                "sub: { obstacles: { link: local, arrival_curve: { rate: 50Hz, burst: 1 } } }",
            );
        let at = |launch: &str, plan: &str, alarm: &str| {
            let quiet = QUIET.replace(
                "release_overhead: { longest: 0us",
                &format!("release_overhead: {{ longest: {alarm}"),
            );
            let partition =
                format!("{quiet}  reservation_partition: {{ cpus: 2, source: test }}\n");
            let host = [hosts::model("6.8.0-rt", true, -1), partition];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            run(launch, &stated, plan, &host, launch != LAUNCH)
        };
        let outcome = |r: &Responses, node: &str| {
            r.paths
                .iter()
                .find(|p| p.node == node)
                .unwrap()
                .outcome
                .clone()
        };
        let r = at(LAUNCH, RESERVED, "500us");
        assert_eq!(placed(&r, "/lidar"), Some(5.0));
        assert_eq!(placed(&r, "/detect"), Some(16.75 + 12.0));
        assert_eq!(placed(&r, "/brake"), Some(16.75 + 15.0));
        // The lowest priority of the band is 1.
        let low = RESERVED.replace("min: 10, max: 40", "min: 1, max: 1");
        let r = at(LAUNCH, &low, "0us");
        assert_eq!(placed(&r, "/detect"), Some(16.75 + 12.0));
        assert_eq!(placed(&r, "/brake"), Some(16.75 + 15.0));
        let boxed = r#"<launch>
  <node_container pkg="rclcpp_components" exec="component_container" name="box" namespace="/">
    <composable_node pkg="p" plugin="L" name="lidar"/>
  </node_container>
  <node pkg="p" exec="detect" name="detect"/>
  <node pkg="p" exec="brake" name="brake"/>
</launch>"#;
        let r = at(boxed, &low, "500us");
        assert_eq!(placed(&r, "/detect"), Some(17.0 + 12.0));
        // sleep_setup past the budget: 5 ms known, and not bounded.
        let long = RESERVED.replace(
            "lidar: { budget: 2ms }",
            "lidar: { sleep_setup: 3ms, budget: 2ms }",
        );
        let r = at(LAUNCH, &long, "0us");
        match outcome(&r, "/lidar") {
            Outcome::Unbounded { missing, known } => {
                assert_eq!(known, Some(5_000_000));
                assert!(
                    missing[0].contains("at least its `sleep_setup`"),
                    "{missing:?}"
                );
            }
            o => panic!("{o:?}"),
        }
        // Only a timer is set late, and a kernel that wakes a thread at once
        // adds nothing: no share of 0 ms.
        let r = at(
            LAUNCH,
            &RESERVED.replace(
                "lidar: { budget: 2ms }",
                "lidar: { sleep_setup: 20us, budget: 2ms }",
            ),
            "0us",
        );
        let text = r.render();
        assert!(
            text.contains("             = a timer set late inside the reservation 25.00 ms\n"),
            "{text}"
        );
        assert!(
            !text.contains("a timer set late inside the reservation 0.00 ms"),
            "{text}"
        );
    }

    /// #429: the analysis is of Linux's scheduler: a plan for another target
    /// has no response times here, however real-time its threads.
    #[test]
    fn a_plan_for_another_target_has_no_response_times() {
        let host = hosts::host(&quiet().iter().map(String::as_str).collect::<Vec<_>>()).unwrap();
        let of = |target: &str| {
            run_for(
                target,
                LAUNCH,
                CONTRACT,
                PLAN,
                &host,
                Default::default(),
                true,
            )
            .paths
            .len()
        };
        assert_eq!(of("posix"), 3);
        assert_eq!(of("native"), 3);
        assert_eq!(of("nuttx"), 0);
    }

    /// #429: an action call whose kind is not stated is assumed not to be
    /// waited for, and the assumption is named with the client.
    #[test]
    fn an_unstated_action_call_is_named_as_assumed() {
        let contract = format!(
            "{CONTRACT}actions:\n  /go:\n    type: nav2_msgs/action/DockRobot\n    \
             server: [lidar/go]\n    client: [detect/go]\n"
        );
        let r = on_quiet(&contract, PLAN);
        let detect = r.paths.iter().find(|p| p.node == "/detect").unwrap();
        assert_eq!(detect.assumes, ["/detect/cli.go"], "{}", r.render());
        let lidar = r.paths.iter().find(|p| p.node == "/lidar").unwrap();
        assert!(lidar.assumes.is_empty());
    }

    /// #429: a host term of several windows that no one task of the
    /// certificate states takes the claims beside a message off its CPU.
    #[test]
    fn several_windows_leave_no_claim_beside_a_message() {
        let threads = "  middleware_threads: { cost: 0us, period: 10ms, source: test }\n";
        assert!(QUIET.contains(threads));
        let windows = QUIET.replace(
            threads,
            "  middleware_threads: { windows: [{ cost: 100us, period: 10ms }, \
             { cost: 200us, period: 100ms }], source: test }\n",
        );
        let messages = |host: &str| {
            let q = [hosts::model("6.8.0-rt", true, -1), host.to_string()];
            let q: Vec<&str> = q.iter().map(String::as_str).collect();
            let r = run(LAUNCH, CONTRACT, PLAN, &q, false);
            ["/lidar", "/detect", "/brake"]
                .map(|n| r.paths.iter().find(|p| p.node == n).unwrap().message)
        };
        // lidar, above every callback a message releases, is proved
        // (format 5, #484), so no message is claimed beside it.
        assert_eq!(
            messages(QUIET),
            [None, Some(Message::Unstated), Some(Message::Claimed)]
        );
        assert_eq!(
            kind(&on_quiet(CONTRACT, PLAN), "/lidar"),
            Kind::Proved { row: "R1" }
        );
        assert_eq!(messages(&windows), [None, None, None]);
    }

    /// #429: `--lean` with ros-contract's `proofs/` directory finds the
    /// checker `lake build` leaves there, as `$RLM_PROOFS` does.
    #[test]
    fn the_checker_is_found_in_a_proofs_directory() {
        let dir = tempfile::tempdir().unwrap();
        let exe = dir.path().join(".lake/build/bin/rta-check");
        std::fs::create_dir_all(exe.parent().unwrap()).unwrap();
        std::fs::write(&exe, "").unwrap();
        assert_eq!(
            find_checker(Some(dir.path())).unwrap(),
            Checker::Found(exe.clone())
        );
        assert_eq!(
            find_checker_in(None, Some(dir.path().into()), None),
            Checker::Found(exe.clone())
        );
        assert_eq!(
            find_checker_in(None, None, Some(dir.path().into())),
            Checker::Found(exe)
        );
    }

    /// #429: cargo keeps the pinned ros-contract revision's checkout, and its
    /// `proofs/` is where the checker is looked for last.
    #[test]
    fn the_pinned_revisions_proofs_are_found() {
        let proofs = pinned_proofs().expect("cargo's checkout of the pinned ros-contract");
        assert!(
            proofs.ends_with("proofs") && proofs.is_dir(),
            "{}",
            proofs.display()
        );
        assert!(
            proofs
                .to_string_lossy()
                .contains(&crate::producer::RLM_REV[..7]),
            "{}",
            proofs.display()
        );
    }

    /// #487: a thread of several callbacks on a cluster is named, and no
    /// empty reason joins what its paths miss.
    #[test]
    fn a_cluster_thread_of_several_callbacks_leaves_no_empty_reason() {
        let contract = CONTRACT.replace(
            "      brake: { trigger: { input: [obstacles] }, output: [cmd], max_latency: 15ms }\n",
            "      brake: { trigger: { input: [obstacles] }, output: [cmd], max_latency: 15ms }\n      \
             beat: { trigger: { timer: { rate: 10Hz } }, output: [cmd], max_latency: 50ms }\n",
        );
        let plan = PLAN
            .replace("priority: 30, core: 2,", "priority: 30, core: 0,")
            .replace("priority: 20, core: 2,", "priority: 20, cpus: [0, 1],")
            .replace("priority: 25, core: 2,", "priority: 25, cpus: [2, 3],");
        let r = on_quiet(&contract, &plan);
        let m = missing(&r, "/brake");
        assert!(
            m.iter()
                .any(|m| m.starts_with("one callback in /brake: global analysis treats")),
            "{m:?}"
        );
        for p in &r.paths {
            if let Outcome::Unbounded { missing, .. } = &p.outcome {
                assert!(
                    missing.iter().all(|m| !m.is_empty()),
                    "{}: {missing:?}",
                    p.node
                );
            }
        }
        assert!(!r.render().contains(". \n"), "{}", r.render());
    }

    fn quiet() -> Vec<String> {
        vec![hosts::model("6.8.0-rt", true, -1), QUIET.into()]
    }
    thread_local! {
        /// The target's `discovery.allowance` for `run_for`, ms (K58).
        static ALLOWANCE_MS: std::cell::Cell<Option<f64>> = const { std::cell::Cell::new(None) };
    }

    /// K58 (#168): a bound whose release rests on a subscriber's
    /// arrival_curve names the target's discovery allowance as its premise,
    /// a steady-state bound from creation + the allowance on. With no
    /// allowance stated, the curve holds from creation and nothing is
    /// named (the negative control).
    #[test]
    fn a_curve_release_names_the_discovery_allowance() {
        let curved = CONTRACT.replace(
            "sub: { scan: { link: local } }",
            "sub: { scan: { link: local, arrival_curve: { rate: 50Hz, burst: 1 } } }",
        );
        assert_ne!(curved, CONTRACT, "the fixture releases on a curve");
        let with_allowance = |a: Option<f64>| {
            ALLOWANCE_MS.set(a);
            let r = on_quiet(&curved, PLAN);
            ALLOWANCE_MS.set(None);
            r
        };
        let r = with_allowance(Some(300.0));
        assert!(
            r.premises.contains(&arrival_allowance_premise(300.0)),
            "{:?}",
            r.premises
        );
        let r = with_allowance(None);
        assert!(
            !r.premises.iter().any(|p| p.contains("discovery.allowance")),
            "{:?}",
            r.premises
        );
    }

    fn on_quiet(contract: &str, plan: &str) -> Responses {
        let q = quiet();
        let q: Vec<&str> = q.iter().map(String::as_str).collect();
        run(LAUNCH, contract, plan, &q, false)
    }
    fn ms(r: &Responses, node: &str) -> Option<f64> {
        let p = r.paths.iter().find(|p| p.node == node).unwrap();
        match p.outcome {
            Outcome::Bounded(x) => Some(x as f64 / MS),
            _ => None,
        }
    }
    /// A node's bound, or the figure it would have were the multi-threaded
    /// executors work-conserving ([`pooled`]): for tests of a pool's
    /// arithmetic, whose verdicts #572's test judges.
    fn figure(r: &Responses, node: &str) -> Option<f64> {
        ms(r, node).or_else(|| pooled(r, node))
    }
    /// The figure a node would have if its multi-threaded executor, or one
    /// whose work it is charged, were work-conserving (#572): where that
    /// alone (or with a placement, as [`placed`]) is named as missing.
    fn pooled(r: &Responses, node: &str) -> Option<f64> {
        let p = r.paths.iter().find(|p| p.node == node).unwrap();
        match &p.outcome {
            Outcome::Unbounded {
                missing,
                known: Some(x),
            } if missing.iter().any(|m| m.contains(WORK_CONSERVING))
                && missing.iter().all(|m| {
                    m.contains(WORK_CONSERVING)
                        || m.starts_with(cluster::NOT_PLACED)
                        || m == cluster::NOT_PLACED_DL
                }) =>
            {
                Some(*x as f64 / MS)
            }
            _ => None,
        }
    }
    /// The figure of a node free on several CPUs, or reserved in a partition of
    /// several, which is a bound but for the kernel's placement (#407): only
    /// where that alone is named as missing.
    fn placed(r: &Responses, node: &str) -> Option<f64> {
        let p = r.paths.iter().find(|p| p.node == node).unwrap();
        match &p.outcome {
            Outcome::Unbounded {
                missing,
                known: Some(x),
            } if !missing.is_empty()
                && missing
                    .iter()
                    .all(|m| m.starts_with(cluster::NOT_PLACED) || m == cluster::NOT_PLACED_DL) =>
            {
                Some(*x as f64 / MS)
            }
            _ => None,
        }
    }
    fn missing<'a>(r: &'a Responses, node: &str) -> Vec<&'a str> {
        let p = r.paths.iter().find(|p| p.node == node).unwrap();
        match &p.outcome {
            Outcome::Unbounded { missing, .. } => missing.iter().map(String::as_str).collect(),
            o => panic!("{node}: {o:?}"),
        }
    }

    /// #0128: a stated best case and the response time bound how much a path
    /// and a chain vary. detect 6 to 11 ms varies by 5, past 4; brake 2 to 5
    /// varies by 3, within 3. The chain's best case is its hops' (the stimulus
    /// costs nothing): 6 + 2 = 8 against 18, so 10 within 12 and past 8.
    #[test]
    fn a_stated_best_case_bounds_the_jitter() {
        let with = |chain_jitter: &str| {
            CONTRACT
                .replace(
                    "output: [obstacles], max_latency: 12ms",
                    "output: [obstacles], max_latency: 12ms, min_latency: 6ms, max_jitter: 4ms",
                )
                .replace(
                    "output: [cmd], max_latency: 15ms",
                    "output: [cmd], max_latency: 15ms, min_latency: 2ms, max_jitter: 3ms",
                )
                .replace(
                    "max_latency: 60ms }",
                    &format!("max_latency: 60ms, max_jitter: {chain_jitter} }}"),
                )
        };
        let r = on_quiet(&with("12ms"), PLAN);
        let best = |node: &str| r.paths.iter().find(|p| p.node == node).unwrap().best;
        assert_eq!(
            (best("/detect"), best("/brake"), best("/lidar")),
            (6_000_000, 2_000_000, 0)
        );
        assert_eq!(r.chains[0].best_ms, Some(8.0));
        let rules = |r: &Responses| {
            r.diagnostics()
                .into_iter()
                .filter(|d| d.rule_id.contains("jitter"))
                .map(|d| (d.rule_id, d.path, d.message))
                .collect::<Vec<_>>()
        };
        let d = rules(&r);
        assert_eq!(d.len(), 1, "{d:?}");
        assert_eq!(d[0].0, "response-jitter");
        assert_eq!(d[0].1, "nodes./detect.paths.detect.max_jitter");
        assert!(
            d[0].2.contains(
                "vary by up to 5.00 ms (from 6.00 ms to 11.00 ms), past its max_jitter 4 ms"
            ),
            "{}",
            d[0].2
        );
        let r = on_quiet(&with("8ms"), PLAN);
        let d = rules(&r);
        assert!(
            d.iter().any(|(rule, _, m)| rule == "chain-response-jitter"
                && m.contains("vary by up to 10.00 ms")),
            "{d:?}"
        );
        assert!(
            r.render()
                .contains("varies by at most 3.00 ms, within max_jitter 3 ms")
        );
    }

    /// With no best case stated it is 0: the jitter bound is the response
    /// time itself, looser but still a bound, and the message says why.
    #[test]
    fn with_no_best_case_the_jitter_is_the_response_time() {
        let contract = CONTRACT.replace(
            "output: [cmd], max_latency: 15ms",
            "output: [cmd], max_latency: 15ms, max_jitter: 4ms",
        );
        let r = on_quiet(&contract, PLAN);
        let d: Vec<_> = r
            .diagnostics()
            .into_iter()
            .filter(|d| d.rule_id == "response-jitter")
            .collect();
        assert_eq!(d.len(), 1, "{d:?}");
        assert!(
            d[0].message.contains("from 0.00 ms to 5.00 ms")
                && d[0]
                    .message
                    .contains("with no min_latency its best case is taken as 0"),
            "{}",
            d[0].message
        );
    }

    /// #0129: reserved nodes, by earliest deadline in their partition. The
    /// densities are 2/5 + 8/12 + 3/15 = 1.27: on one CPU no bound, on two
    /// (below 2 - 0.67) each path ends within its reservation's deadline,
    /// which is its declared max_latency. A subscription's stream must be
    /// stated, since a reservation is analysed for what it is told. A message
    /// waits below every reservation first, for the thread that receives it
    /// is not reserved (#263).
    #[test]
    fn reserved_nodes_end_by_their_deadline_when_the_partition_serves_them() {
        const RESERVED: &str = "target: posix
priority_assignment: deadline_monotonic
reservations: required
resources: { rt_priority_band: { min: 10, max: 40 } }
overrides:
  lidar: { budget: 2ms }
  detect: { budget: 8ms }
  brake: { budget: 3ms }
";
        let stated = CONTRACT
            .replace(
                "sub: { scan: { link: local } }",
                "sub: { scan: { link: local, arrival_curve: { rate: 50Hz, burst: 1 } } }",
            )
            .replace(
                "sub: { obstacles: { link: local } }",
                "sub: { obstacles: { link: local, arrival_curve: { rate: 50Hz, burst: 1 } } }",
            );
        let on = |contract: &str, cpus: u32| {
            let partition =
                format!("{QUIET}  reservation_partition: {{ cpus: {cpus}, source: test }}\n");
            let host = [hosts::model("6.8.0-rt", true, -1), partition];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            run(LAUNCH, contract, RESERVED, &host, false)
        };
        let with = |release: &str, preempt: bool, quiet: String, contract: &str| {
            let partition =
                format!("{quiet}  reservation_partition: {{ cpus: 2, source: test }}\n");
            let host = [hosts::model(release, preempt, -1), partition];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            run(LAUNCH, contract, RESERVED, &host, false)
        };
        let r = on(&stated, 2);
        assert_eq!(placed(&r, "/lidar"), Some(5.0));
        // On two CPUs no reservation is bounded: the partition's migration is
        // not shown (#407). The figure stays, naming that alone.
        for node in ["/lidar", "/detect", "/brake"] {
            assert_eq!(row(&kind(&r, node)), "none", "{node}");
            assert!(
                missing(&r, node).contains(&cluster::NOT_PLACED_DL),
                "{node}"
            );
        }
        // #680: where the kernel's clock can run 10% slower than the host's,
        // a deadline comes 10% later, and so does all a message waits for. A
        // period of 20 ms can last 22 there, so runs 20 ms apart pile up;
        // with runs 25 ms apart they do not.
        let slower = stated.replace("rate: 50Hz, burst", "rate: 40Hz, burst");
        let skewed = |plan: &str| {
            let partition =
                format!("{QUIET}  reservation_partition: {{ cpus: 2, source: test }}\n");
            let host = [hosts::model("6.8.0-rt", true, -1), partition];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            run(LAUNCH, &slower, plan, &host, false)
        };
        let plain = placed(&skewed(RESERVED), "/detect").unwrap();
        let s = skewed(&clocked(RESERVED, SKEW));
        let longer = placed(&s, "/detect").unwrap();
        // 10% on each, and the wait is then past 18 ms, so the reservations of
        // lidar and brake come once more: (2.2 + 3.3) / 2.
        assert_eq!((plain, longer), (28.75, 28.75 * 1.1 + 2.75));
        let m = missing(&s, "/lidar");
        assert!(m.iter().any(|m| m.contains("its runs pile up")), "{m:?}");
        // A run that just fits its budget still does.
        assert!(!m.iter().any(|m| m.contains("a run is throttled")), "{m:?}");

        // On one CPU nothing migrates, and that is not named (here the
        // partition is too small for the three, which is).
        let one = on(&stated, 1);
        for node in ["/lidar", "/detect", "/brake"] {
            let m = missing(&one, node);
            assert!(
                !m.iter().any(|m| m.starts_with(cluster::NOT_PLACED)),
                "{node}: {m:?}"
            );
            assert!(!m.contains(&cluster::NOT_PLACED_DL), "{node}: {m:?}");
        }
        // A message waits 16.75 ms at most: every reservation twice, 26 ms,
        // and the monitor three times, 7.5 ms, on two CPUs.
        assert_eq!(placed(&r, "/detect"), Some(16.75 + 12.0));
        assert_eq!(placed(&r, "/brake"), Some(16.75 + 15.0));
        // What the receiving threads take is part of the wait: 0.1 ms three times
        // in 17.35 ms, on each of the two CPUs.
        let r = with(
            "6.8.0-rt",
            true,
            QUIET.replace(
                "middleware_threads: { cost: 0us",
                "middleware_threads: { cost: 100us",
            ),
            &stated,
        );
        assert_eq!(placed(&r, "/brake"), Some(17.35 + 15.0));
        let threads = "  middleware_threads: { cost: 0us, period: 10ms, source: test }\n";
        assert!(QUIET.contains(threads));
        let r = with("6.8.0-rt", true, QUIET.replace(threads, ""), &stated);
        let m = missing(&r, "/brake");
        assert!(
            m.iter()
                .any(|m| m.contains("CPU time of the middleware's own threads")),
            "{m:?}"
        );
        assert!(r.premises.iter().any(|p| p.contains("earliest deadline")));
        assert!(
            r.render()
                .contains("the reservation partition has 2 CPU(s) (test)")
        );

        let r = on(&stated, 1);
        assert!(
            missing(&r, "/detect")
                .iter()
                .any(|m| m.contains("densities add up to 1.267 on 1 CPU(s)")),
            "{:?}",
            missing(&r, "/detect")
        );
        // #314: what the test does not count, or was not told, is named.
        let line = "  interrupts: { cost: 0us, period: 10ms, source: test }\n";
        let busy = "  interrupts: { cost: 9ms, period: 10ms, source: test }\n";
        let locks = "middleware_locks: { longest: 0us, source: test, protocol: ceiling }";
        assert!(QUIET.contains(&format!("  {locks}\n")));
        let light = "  interrupts: { cost: 20us, period: 10ms, source: test }\n";
        assert!(QUIET.contains(line));
        let r = with("6.8.0-rt", true, QUIET.replace(line, light), CONTRACT);
        assert_eq!(placed(&r, "/lidar"), Some(5.0));
        // #263: a wake-up up to 34 us late, and a budget up to 34 us late
        // for a run released less than a period after the one before.
        let wake = "kernel_blocking: { longest: 0us, source: test }";
        assert!(QUIET.contains(wake));
        let r = with(
            "6.8.0-rt",
            true,
            QUIET.replace(wake, &wake.replace("0us", "34us")),
            CONTRACT,
        );
        assert_eq!(placed(&r, "/lidar"), Some(5.068));
        {
            let r = with(
                "6.8.0-rt",
                true,
                QUIET.replace(wake, &wake.replace("0us", "34us")),
                &stated,
            );
            // The message's wait grows too, from 16.75 to 16.852 ms, with
            // the receiving thread's wake-up (#34, mutants).
            assert_eq!(placed(&r, "/detect"), Some(16.852 + 12.0));
            assert_eq!(placed(&r, "/brake"), Some(16.852 + 15.0));
        }
        // Stated in the platform file, the plan leaves room for both, and
        // the response time is the node's max_latency.
        let plan = format!(
            "{RESERVED}measured:\n  posix:\n    kernel_release_latency: {{ max: 34us, source: \
             measured, n: 1000, run: test }}\n"
        );
        let partition = format!(
            "{}  reservation_partition: {{ cpus: 2, source: test }}\n",
            QUIET.replace(wake, &wake.replace("0us", "34us"))
        );
        let host = [hosts::model("6.8.0-rt", true, -1), partition];
        let host: Vec<&str> = host.iter().map(String::as_str).collect();
        let r = run(LAUNCH, CONTRACT, &plan, &host, false);
        assert_eq!(placed(&r, "/lidar"), Some(5.0));
        for (release, preempt, quiet, what) in [
            (
                "6.8.0-rt",
                true,
                QUIET.replace(line, busy),
                "interrupts take up to",
            ),
            (
                "6.8.0-rt",
                true,
                QUIET.replace(line, ""),
                "interrupt time on the CPU",
            ),
            ("6.8.0", false, QUIET.to_string(), "is not PREEMPT_RT"),
            ("6.12.0-rt", true, QUIET.to_string(), FAIR_SERVER_NAME),
            (
                "6.8.0-rt",
                true,
                QUIET.replace(
                    locks,
                    "middleware_locks: { longest: 5us, source: test, protocol: ceiling }",
                ),
                "waits for a lock in the middleware",
            ),
            (
                "6.8.0-rt",
                true,
                QUIET.replace("protocol: ceiling", "protocol: none"),
                "no locking protocol",
            ),
            (
                "6.8.0-rt",
                true,
                QUIET.replace(&format!("  {locks}\n"), ""),
                "how long the middleware holds a lock",
            ),
        ] {
            let r = with(release, preempt, quiet, CONTRACT);
            assert_eq!(placed(&r, "/lidar"), None, "{what}");
            let m = missing(&r, "/lidar");
            assert!(m.iter().any(|m| m.contains(what)), "{what}: {m:?}");
        }
        // #336: the executor sets lidar's timer inside the reservation, up to
        // its period and deadline too late, whatever that takes.
        let sleeps = |setup: &str| {
            // The comment: no default for the nodes that state none.
            let plan =
                RESERVED.replace("lidar: { ", &format!("lidar: {{ {setup}")) + "  # sleep_setup\n";
            let partition =
                format!("{QUIET}  reservation_partition: {{ cpus: 2, source: test }}\n");
            let host = [hosts::model("6.8.0-rt", true, -1), partition];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            run(LAUNCH, CONTRACT, &plan, &host, false)
        };
        for setup in ["sleep_setup: 20us, ", ""] {
            let r = sleeps(setup);
            assert_eq!(placed(&r, "/lidar"), Some(5.0 + 20.0 + 5.0));
            assert!(
                r.render()
                    .contains("a timer set late inside the reservation 25.00 ms")
            );
        }
        // Longer than the budget of 2 ms.
        let r = sleeps("sleep_setup: 3ms, ");
        let m = missing(&r, "/lidar");
        assert!(
            m.iter().any(|m| m.contains("at least its `sleep_setup`")),
            "{m:?}"
        );
        // Released by another node's message, with no stream stated.
        let r = on(CONTRACT, 2);
        assert_eq!(placed(&r, "/lidar"), Some(5.0));
        assert!(
            missing(&r, "/brake")
                .iter()
                .any(|m| m.contains("as an `arrival_curve` on the subscription")),
            "{:?}",
            missing(&r, "/brake")
        );
    }

    /// A system the generated-systems differential found (#34, seed 431): n0's
    /// timer is set late by a 2 ms section on a CPU where two callbacks a
    /// message releases are more urgent. The engine counts their load by their
    /// senders' runs (P15) and finds n0 4.411 ms late; ros-contract's checker
    /// counts the same work by its stated jitters and finds about 6.8 ms, and
    /// refused the case at decode, which failed the checker's whole input.
    /// The CPU writes no case now, and n0's bound names why.
    #[test]
    fn a_late_timer_is_stated_only_where_the_checker_s_count_fits() {
        let launch = r#"<launch>
  <node pkg="p" exec="n0" name="n0"/>
  <node pkg="p" exec="n1" name="n1"/>
  <node pkg="p" exec="n2" name="n2"/>
  <node pkg="p" exec="n3" name="n3"/>
</launch>"#;
        let contract = r#"
nodes:
  n0:
    pub: { t0: {} }
    paths:
      work: { trigger: { timer: { rate: 100Hz } }, output: [t0], max_latency: 10ms }
  n1:
    pub: { t1: {} }
    paths:
      work: { trigger: { timer: { rate: 50Hz } }, output: [t1], max_latency: 20ms }
  n2:
    sub: { t0: { link: local } }
    pub: { t2: {} }
    paths:
      work: { trigger: { input: [t0] }, output: [t2], max_latency: 100ms }
  n3:
    sub: { t2: { link: local } }
    pub: { t3: {} }
    paths:
      work: { trigger: { input: [t2] }, output: [t3], max_latency: 100ms }
links:
  local: { max_transport: 1ms }
topics:
  /t0: { type: std_msgs/msg/Header, sub: [n2/t0], pub: [n0/t0] }
  /t1: { type: std_msgs/msg/Header, pub: [n1/t1] }
  /t2: { type: std_msgs/msg/Header, sub: [n3/t2], pub: [n2/t2] }
  /t3: { type: std_msgs/msg/Header, pub: [n3/t3] }
"#;
        let plan = "target: posix
priority_assignment: manual
resources: { rt_priority_band: { min: 1, max: 40 } }
overrides:
  n0: { sched_class: SCHED_FIFO, priority: 18, core: 3, budget: 1156us, sleep_setup: 2000us }
  n1: { sched_class: SCHED_FIFO, priority: 23, core: 2, budget: 4445us, sleep_setup: 200us }
  n2: { sched_class: SCHED_FIFO, priority: 22, core: 3, budget: 972us, sleep_setup: 0us }
  n3: { sched_class: SCHED_FIFO, priority: 34, core: 3, budget: 1439us, sleep_setup: 0us }
";
        let q = quiet();
        let q: Vec<&str> = q.iter().map(String::as_str).collect();
        let r = run_in(launch, contract, plan, &q, false, false);
        let n0 = r.paths.iter().find(|p| p.node == "/n0").unwrap();
        assert!(
            matches!(&n0.kind, Kind::Bounded { why, .. } if why.contains("certificate's arithmetic")),
            "{:?}",
            n0.kind
        );
        let stated = |r: &Responses| {
            r.cases
                .iter()
                .chain(
                    r.systems
                        .iter()
                        .flat_map(|(s, n)| s.cases.iter().zip(n.iter()))
                        .map(|(c, n)| (c.clone(), n.clone()))
                        .collect::<Vec<_>>()
                        .iter(),
                )
                .any(|(case, names)| {
                    names
                        .iter()
                        .position(|n| n == "/n0/work")
                        .is_some_and(|i| case.facts.tasks[i].set_late.is_some())
                })
        };
        assert!(!stated(&r), "{}", r.certificates().unwrap());
        // n1, alone on its CPU, is still stated late and certified.
        assert!(
            r.certificates()
                .unwrap()
                .contains("\"set_late\":{\"section\":200000")
        );
        let Some(exe) = real_checker("a_late_timer_is_stated_only_where_the_checker_s_count_fits")
        else {
            return;
        };
        let Checked {
            answers, refused, ..
        } = run_checker(&exe, &r.certificates().unwrap(), None)
            .expect("the checker reads every case");
        assert!(refused.is_empty(), "{refused:?}");
        // A case the checker refuses sinks only itself: one with a section
        // far past what its jitter covers, before the rest.
        let bad = r
            .certificates()
            .unwrap()
            .lines()
            .find(|l| l.contains("\"set_late\":{\"section\":200000"))
            .expect("n1's case")
            .replacen("\"section\":200000", "\"section\":9000000", 1)
            .replacen("\"id\":\"", "\"id\":\"bad-", 1);
        let input = format!("{bad}\n{}", r.certificates().unwrap());
        let Checked {
            answers: again,
            refused,
            ..
        } = run_checker(&exe, &input, None).expect("the rest is answered");
        assert_eq!(refused.len(), 1, "{refused:?}");
        assert!(
            refused[0]
                .0
                .as_deref()
                .is_some_and(|id| id.starts_with("bad-"))
        );
        assert_eq!(again, answers);
    }

    /// #336: `brake` and `steer` as measured in #294, where `steer` can run
    /// while `brake`'s executor sets its timer.
    #[test]
    fn a_timer_can_be_set_late() {
        let launch = r#"<launch>
  <node pkg="p" exec="steer" name="steer"/>
  <node pkg="p" exec="brake" name="brake"/>
</launch>"#;
        let contract = r#"
nodes:
  steer:
    pub: { steer: {} }
    paths: { work: { trigger: { timer: { rate: 90Hz } }, output: [steer], max_latency: 11ms } }
  brake:
    pub: { brake: {} }
    paths: { work: { trigger: { timer: { rate: 77Hz } }, output: [brake], max_latency: 12ms } }
topics:
  steer: { type: std_msgs/msg/Header, pub: [steer/steer] }
  brake: { type: std_msgs/msg/Header, pub: [brake/brake] }
"#;
        let plan = |sleep: &str, place: &str| {
            format!(
                "target: posix\npriority_assignment: manual\n\
                 resources: {{ rt_priority_band: {{ min: 10, max: 40 }} }}\noverrides:\n  \
                 steer: {{ sched_class: SCHED_FIFO, priority: 40, {place}, budget: 4.8ms{sleep} }}\n  \
                 brake: {{ sched_class: SCHED_FIFO, priority: 39, {place}, budget: 4.8ms{sleep} }}\n  \
                 # sleep_setup\n"
            )
        };
        let host = [hosts::model("6.8.0-rt", true, -1), QUIET.into()];
        let host: Vec<&str> = host.iter().map(String::as_str).collect();
        let with =
            |sleep: &str, place: &str| run(launch, contract, &plan(sleep, place), &host, false);
        let zero = ", sleep_setup: 0us";
        let stated = ", sleep_setup: 20us";
        let near = |r: &Responses, n: &str, want: f64| {
            let got = ms(r, n).unwrap();
            assert!((got - want).abs() < 1e-6, "{n}: {got}, not {want}");
        };

        // Until 2026-12-26: 9.6 ms, which 36 measured runs passed.
        let before = with(zero, "core: 2");
        near(&before, "/brake", 9.6);
        let late = |r: &Responses| {
            let mut d = r.diagnostics().into_iter();
            d.any(|d| d.rule_id == "response-time" && d.path.contains("brake"))
        };
        assert!(!late(&before));
        assert!(!before.cases.is_empty());

        let r = with(stated, "core: 2");
        // #31: a timer set late (format 5 `set_late`), through ros-contract's
        // certificate crate (checked in `certificates`).
        assert!(
            r.certificates().unwrap().contains("\"set_late\""),
            "{}",
            r.certificates().unwrap()
        );
        near(&r, "/steer", 4.82);
        near(&r, "/brake", 14.42);
        let text = r.render();
        assert!(
            text.contains("a timer set late by more urgent work 4.82 ms"),
            "{text}"
        );
        // ros-contract #220: brake's lateness, 4.82 ms, is below its period,
        // so its case states the section and the jitter it has besides.
        assert!(
            !text.contains("the timer of /brake/work can be set late"),
            "{text}"
        );
        assert_eq!(r.cases.len(), 1, "{}", r.certificates().unwrap());
        let (case, names) = &r.cases[0];
        assert!(case.format >= certificate::FORMAT_RELEASES);
        let brake = names.iter().position(|n| n == "/brake/work").unwrap();
        let task = &case.facts.tasks[brake];
        let set = task
            .set_late
            .clone()
            .expect("brake's timer states its section");
        assert_eq!(set.section, 20_000);
        assert_eq!(task.jitter, set.base_jitter + 4_820_000);
        let steer = names.iter().position(|n| n == "/steer/work").unwrap();
        assert_eq!(
            case.facts.tasks[steer].set_late.as_ref().map(|s| s.section),
            Some(20_000)
        );
        assert!(r.premises.contains(SET_LATE_PREMISE));
        assert!(!before.premises.contains(SET_LATE_PREMISE));
        assert!(late(&r), "14.42 ms is past the limit of 12 ms");
        if let Some(exe) = real_checker("a_timer_can_be_set_late") {
            let mut checked = r.clone();
            checked.check_with_lean(&Checker::Found(exe.clone()));
            assert!(
                checked.lean_rejected.is_empty(),
                "{:?}",
                checked.lean_rejected
            );
            assert!(
                matches!(kind(&checked, "/brake"), Kind::Proved { .. }),
                "{:?}",
                kind(&checked, "/brake")
            );
            // The section one nanosecond longer: its lateness passes the
            // jitter stated, refused.
            let mut longer = r.clone();
            let t = &mut longer.cases[0].0.facts.tasks[brake];
            t.set_late = Some(certificate::SetLate {
                section: set.section + 1,
                base_jitter: set.base_jitter,
            });
            longer.check_with_lean(&Checker::Found(exe));
            assert!(
                !longer.lean_rejected.is_empty(),
                "one nanosecond over is refused"
            );
        }
        // As late as its period or more, a tick can be skipped: no case,
        // and the reason named.
        let fast = contract.replace("rate: 77Hz", "rate: 200Hz");
        let skipping = run(
            launch,
            &fast,
            &plan(stated, "core: 2")
                .replace(
                    "budget: 4.8ms, sleep_setup: 20us }\n  brake",
                    "budget: 6ms, sleep_setup: 20us }\n  brake",
                )
                .replace(
                    "priority: 39, core: 2, budget: 4.8ms",
                    "priority: 39, core: 2, budget: 1ms",
                ),
            &host,
            false,
        );
        assert!(
            skipping.cases.is_empty(),
            "{}",
            skipping.certificates().unwrap()
        );
        assert!(
            matches!(kind(&skipping, "/brake"), Kind::Bounded { why, .. } if why.contains("by its period or more")),
            "{:?}",
            kind(&skipping, "/brake")
        );

        // Not stated: named, for the node below it too, and left out of what
        // is known.
        let r = with("", "core: 2");
        for n in ["/steer", "/brake"] {
            let m = missing(&r, n);
            assert!(
                m.iter()
                    .any(|m| m.contains("State `overrides./steer.sleep_setup`")),
                "{m:?}"
            );
        }

        // On a set of CPUs of their own: `steer` alone never fills both.
        for (sleep, want) in [(zero, 4.8), (stated, 4.82)] {
            let got = placed(&with(sleep, "cpus: [1, 2]"), "/brake").unwrap();
            assert!((got - want).abs() < 1e-6, "{got}, not {want}");
        }
        let unstated = with("", "cpus: [1, 2]");
        let m = missing(&unstated, "/brake");
        assert!(m.iter().any(|m| m.contains("sleep_setup")), "{m:?}");
    }

    /// #291: a node's two callbacks, 2 ms and 8 ms, each wait for the other
    /// once. With one figure for the node, both have to be 8 ms.
    #[test]
    fn each_callback_has_the_cost_of_its_own_paths() {
        let launch = r#"<launch><node pkg="p" exec="n" name="n"/></launch>"#;
        let contract = r#"
nodes:
  n:
    pub: { x: {}, y: {} }
    paths:
      quick: { trigger: { timer: { rate: 20Hz } }, output: [x], max_latency: 20ms }
      slow: { trigger: { timer: { rate: 10Hz } }, output: [y], max_latency: 20ms }
topics:
  x: { type: std_msgs/msg/Header, pub: [n/x] }
  y: { type: std_msgs/msg/Header, pub: [n/y] }
"#;
        let with = |cost: &str| {
            let plan = format!(
                "target: posix\npriority_assignment: manual\n\
                 resources: {{ rt_priority_band: {{ min: 10, max: 40 }} }}\noverrides:\n  \
                 n: {{ sched_class: SCHED_FIFO, priority: 20, core: 2, {cost} }}\n"
            );
            let q = quiet();
            let q: Vec<&str> = q.iter().map(String::as_str).collect();
            let r = run(launch, contract, &plan, &q, false);
            let of = |path: &str| {
                let p = r.paths.iter().find(|p| p.path == path).unwrap();
                match &p.outcome {
                    Outcome::Bounded(x) => Ok(*x as f64 / MS),
                    o => Err(format!("{o:?}")),
                }
            };
            (of("quick"), of("slow"))
        };
        assert_eq!(with("budget: 8ms"), (Ok(16.0), Ok(16.0)));
        assert_eq!(
            with("budgets: { quick: 2ms, slow: 8ms }"),
            (Ok(10.0), Ok(10.0))
        );
        // A path without a figure of its own has the node's.
        assert_eq!(
            with("budget: 8ms, budgets: { quick: 2ms }"),
            (Ok(10.0), Ok(10.0))
        );
        let (quick, _) = with("budgets: { quick: 2ms }");
        assert!(quick.unwrap_err().contains("overrides./n.budget"));
    }

    /// #433: the plan, and so the model, carries each path's execution time
    /// (`execution.path_exec_ms`): its own `budgets` entry, else the node's
    /// `budget`. A path of a node with neither has none. ros-contract #158,
    /// #159: each node's own `budget` (`node_exec_ms`), never the longest of
    /// its `budgets`, and its `tail` (`node_tail_ms`).
    #[test]
    fn each_paths_execution_time_reaches_the_model() {
        let launch = r#"<launch><node pkg="p" exec="n" name="n"/><node pkg="p" exec="m" name="m"/></launch>"#;
        let contract = r#"
nodes:
  n:
    pub: { x: {}, y: {} }
    paths:
      quick: { trigger: { timer: { rate: 20Hz } }, output: [x], max_latency: 20ms }
      slow: { trigger: { timer: { rate: 10Hz } }, output: [y], max_latency: 20ms }
  m:
    pub: { z: {} }
    paths:
      tick: { trigger: { timer: { rate: 10Hz } }, output: [z], max_latency: 20ms }
topics:
  x: { type: std_msgs/msg/Header, pub: [n/x] }
  y: { type: std_msgs/msg/Header, pub: [n/y] }
  z: { type: std_msgs/msg/Header, pub: [m/z] }
"#;
        let plan = "target: posix\npriority_assignment: manual\n\
             resources: { rt_priority_band: { min: 10, max: 40 } }\noverrides:\n  \
             n: { sched_class: SCHED_FIFO, priority: 20, core: 2, budget: 8ms, budgets: { quick: 2ms } }\n  \
             m: { sched_class: SCHED_FIFO, priority: 10, core: 2, budgets: { tick: 3ms }, tail: 50us }\n";
        let dir = tempfile::tempdir().unwrap();
        let at = |name: &str, text: &str| {
            let p = dir.path().join(name);
            std::fs::write(&p, text).unwrap();
            p
        };
        let launch = at("bringup.launch.xml", launch);
        at("bringup.contract.yaml", contract);
        let platform = at("bringup.system.posix.yaml", plan);
        let record = crate::verbs::parse_launch_file(&launch, Default::default()).unwrap();
        let dump: LaunchDump =
            serde_json::from_str(&serde_json::to_string(&record).unwrap()).unwrap();
        let index = crate::ros::manifest_loader::load_manifests(
            &dump,
            &crate::ros::manifest_loader::ContractSources {
                observed: None,
                target: Default::default(),
                overlays: Vec::new(),
                provider: true,
                lock: Default::default(),
                composable_processes: Default::default(),
                supervision: None,
                realization: None,
            },
        )
        .unwrap();
        let derived = sched_loader::check_sched(&dump, Some(&index), &platform, "posix").unwrap();
        assert_eq!(
            derived.path_exec_ms,
            [
                ("/m/tick".to_string(), 3.0),
                ("/n/quick".to_string(), 2.0),
                ("/n/slow".to_string(), 8.0)
            ]
            .into()
        );
        assert_eq!(derived.node_exec_ms, [("/n".to_string(), 8.0)].into());
        assert_eq!(derived.node_tail_ms, [("/m".to_string(), 0.05)].into());
        let model = crate::ros::model_builder::build_system_model(
            &dump,
            &index,
            Some(&crate::ros::model_builder::SchedInputs { derived: &derived }),
            Default::default(),
            &Default::default(),
            None,
        );
        assert_eq!(model.execution.node_exec_ms, derived.node_exec_ms);
        assert_eq!(model.execution.node_tail_ms, derived.node_tail_ms);
    }

    /// #234: a node's `tail` is charged to every run of its callbacks, and the
    /// certificate states it apart (format 4: `tail_cost`, `R` to the end of
    /// the callback), which ros-contract's checker accepts.
    #[test]
    fn a_stated_tail_is_charged_and_certified() {
        let tailed = PLAN.replace(
            "lidar: { sched_class: SCHED_FIFO, priority: 30, core: 2, budget: 2ms }",
            "lidar: { sched_class: SCHED_FIFO, priority: 30, core: 2, budget: 2ms, tail: 50us }",
        );
        let apart = |p: &str| {
            p.replace(
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 2,",
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 3,",
            )
            .replace(
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 2,",
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 3,",
            )
        };
        let bound =
            |r: &Responses| match r.paths.iter().find(|p| p.node == "/lidar").unwrap().outcome {
                Outcome::Bounded(x) => x,
                ref o => panic!("{o:?}"),
            };
        let plain = on_quiet(CONTRACT, &apart(PLAN));
        let mut r = on_quiet(CONTRACT, &apart(&tailed));
        assert_eq!(
            bound(&r),
            bound(&plain) + 50_000,
            "the tail is charged once"
        );
        // lidar's messages release detect, so its case is in a system
        // (format 5, which states a tail as format 4 does).
        let (case, names) = r
            .all_cases()
            .find(|(_, n)| n.iter().any(|n| n == "/lidar/sample"))
            .unwrap();
        let lidar = names.iter().position(|n| n == "/lidar/sample").unwrap();
        assert!(
            [certificate::FORMAT_TAIL, certificate::FORMAT_RELEASES].contains(&case.format),
            "{}",
            case.format
        );
        assert_eq!(case.r_ends, Some(certificate::REnds::Callback));
        assert_eq!(case.facts.tasks[lidar].cost, 2_000_000);
        let tails: Vec<(usize, Ns)> = match &case.facts.tail_cost {
            Some(certificate::TailCosts::PerTask(t)) => {
                t.iter().map(|t| (ix(t.task), t.cost)).collect()
            }
            _ => Vec::new(),
        };
        assert_eq!(tails, [(lidar, 50_000)]);
        let Some(exe) = real_checker("a_stated_tail_is_charged_and_certified") else {
            return;
        };
        r.check_with_lean(&Checker::Found(exe));
        assert!(r.lean_rejected.is_empty(), "{:?}", r.lean_rejected);
        let p = r.paths.iter().find(|p| p.node == "/lidar").unwrap();
        assert!(p.lean && matches!(p.kind, Kind::Proved { .. }), "{p:?}");
    }

    /// A typing error in a path's name would leave its cost unused.
    #[test]
    #[should_panic(expected = "states `budgets.detct` for /detect")]
    fn a_cost_for_a_path_the_contract_has_not_is_refused() {
        on_quiet(
            CONTRACT,
            &PLAN.replace("budget: 8ms", "budgets: { detct: 8ms }"),
        );
    }

    /// #344: composables on one executor have one `sleep_setup`. One that states
    /// it states it for all, and two that differ are named.
    #[test]
    fn nodes_of_one_executor_have_one_sleep_setup() {
        let launch = r#"<launch>
  <node_container pkg="rclcpp_components" exec="component_container" name="box" namespace="/">
    <composable_node pkg="p" plugin="A" name="a"/>
    <composable_node pkg="p" plugin="B" name="b"/>
  </node_container>
</launch>"#;
        let contract = r#"
nodes:
  a:
    pub: { x: {} }
    paths: { tick: { trigger: { timer: { rate: 10Hz } }, output: [x], max_latency: 50ms } }
  b:
    pub: { y: {} }
    paths: { tick: { trigger: { timer: { rate: 20Hz } }, output: [y], max_latency: 50ms } }
topics:
  x: { type: std_msgs/msg/Header, pub: [a/x] }
  y: { type: std_msgs/msg/Header, pub: [b/y] }
"#;
        let with = |a: &str, b: &str| {
            let plan = format!(
                "target: posix\npriority_assignment: manual\n\
                 resources: {{ rt_priority_band: {{ min: 10, max: 40 }} }}\noverrides:\n  \
                 a: {{ sched_class: SCHED_FIFO, priority: 20, core: 2, budget: 2ms{a} }}\n  \
                 b: {{ sched_class: SCHED_FIFO, priority: 20, core: 2, budget: 3ms{b} }}\n  \
                 box: {{ sched_class: SCHED_FIFO, priority: 20, core: 2 }}\n  \
                 # sleep_setup\n"
            );
            let host = [hosts::model("6.8.0-rt", true, -1), QUIET.into()];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            run(launch, contract, &plan, &host, false)
        };
        let one = with(", sleep_setup: 40us", "");
        assert!(ms(&one, "/a").is_some(), "{:?}", missing(&one, "/a"));
        let same = with(", sleep_setup: 40us", ", sleep_setup: 40us");
        assert_eq!(ms(&one, "/a"), ms(&same, "/a"));
        let differ = with(", sleep_setup: 40us", ", sleep_setup: 50us");
        let m = missing(&differ, "/a");
        assert!(
            m.iter()
                .any(|m| m.contains("one `sleep_setup` for the executor of /box")),
            "{m:?}"
        );
    }

    /// #344: play_launch's executor sleeps until its next timer's time, so its
    /// timers are not set late. What wakes it costs CPU time for each release,
    /// at its priority: on one CPU, and as part of the run on several.
    #[test]
    fn an_alarm_is_added_to_the_timer_it_is_for() {
        let callback = |name: &str| Callback {
            tail: 0,
            name: name.into(),
            cost: Fact::Known(5),
            best: None,
            rank: 0,
            releases: vec![],
        };
        let mut of = [callback("sub"), callback("tick")];
        let work = Fact::Known((
            3,
            Arrival {
                period: 10,
                jitter: 0,
            },
        ));
        add_to(&mut of, "tick", &work);
        assert_eq!(
            [&of[0].cost, &of[1].cost],
            [&Fact::Known(5), &Fact::Known(8)]
        );
    }

    #[test]
    fn the_alarm_of_a_ranked_executor_is_charged_for_each_timer() {
        let launch = |b: &str| {
            format!(
                r#"<launch>
  <node pkg="p" exec="low" name="low"/>
  <node_container pkg="rclcpp_components" exec="component_container" name="box" namespace="/">
    <composable_node pkg="p" plugin="A" name="a"/>{b}
  </node_container>
</launch>"#
            )
        };
        let b = r#"<composable_node pkg="p" plugin="B" name="b"/>"#;
        let path = |n: &str, rate, max| {
            format!(
                "  {n}:\n    pub: {{ o: {{}} }}\n    paths: {{ tick: {{ trigger: {{ timer: \
                 {{ rate: {rate}Hz }} }}, output: [o], max_latency: {max}ms }} }}\n"
            )
        };
        let contract = |b: bool| {
            let b = |s: String| if b { s } else { String::new() };
            format!(
                "nodes:\n{}{}{}topics:\n  a: {{ type: std_msgs/msg/Header, pub: [a/o] }}\n{}  \
                 low: {{ type: std_msgs/msg/Header, pub: [low/o] }}\n",
                path("a", 50, 10),
                b(path("b", 10, 90)),
                path("low", 5, 190),
                b("  b: { type: std_msgs/msg/Header, pub: [b/o] }\n".into()),
            )
        };
        let plan = |place: &str, b: &str| {
            format!(
                "target: posix\npriority_assignment: manual\n\
                 resources: {{ rt_priority_band: {{ min: 10, max: 40 }} }}\noverrides:\n  \
                 a: {{ sched_class: SCHED_FIFO, priority: 20, {place}, budget: 2ms }}\n{b}  \
                 box: {{ sched_class: SCHED_FIFO, priority: 20, {place} }}\n  \
                 low: {{ sched_class: SCHED_FIFO, priority: 15, {place}, budget: 4ms, \
                 sleep_setup: 0us }}\n"
            )
        };
        let at = |launch: &str, contract: &str, plan: &str, alarm: &str| {
            let host = [
                hosts::model("6.8.0-rt", true, -1),
                QUIET.replace(
                    "release_overhead: { longest: 0us",
                    &format!("release_overhead: {alarm}"),
                ),
            ];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            run(launch, contract, plan, &host, false)
        };
        let two = plan(
            "core: 2",
            "  b: { sched_class: SCHED_FIFO, priority: 20, core: 2, budget: 9ms }\n",
        );
        let on_one = |alarm: &str| at(&launch(b), &contract(true), &two, alarm);
        let r = on_one("{ longest: 0us");
        // a: itself 2 and a running b, 9. b: itself and a. low: all three.
        assert_eq!(
            [ms(&r, "/a"), ms(&r, "/b"), ms(&r, "/low")],
            [Some(11.0), Some(11.0), Some(15.0)]
        );
        // One release of each timer falls into each window.
        let r = on_one("{ longest: 500us");
        assert_eq!(
            [ms(&r, "/a"), ms(&r, "/b"), ms(&r, "/low")],
            [Some(12.0), Some(12.0), Some(16.0)]
        );
        assert!(
            r.render().contains("the timer's alarm (test)"),
            "{}",
            r.render()
        );

        // Free on two CPUs, each thread runs at once.
        let free = plan("cpus: [2, 3]", "");
        let on_two = |alarm: &str| at(&launch(""), &contract(false), &free, alarm);
        assert_eq!(placed(&on_two("{ longest: 0us"), "/a"), Some(2.0));
        let r = on_two("{ longest: 500us");
        // low waits while a and an alarm have both CPUs: 0.5 of its own.
        assert_eq!(
            [placed(&r, "/a"), placed(&r, "/low")],
            [Some(2.5), Some(4.5)]
        );

        // A reserved node in a process of its own keeps the delay, and pays for its
        // alarm twice: a round in its reservation, a ring beside it.
        let reserved_with = |alarm: &str, setup: &str, clock: &str| {
            let plan = format!(
                "target: posix\npriority_assignment: deadline_monotonic\nreservations: required\n\
                 resources: {{ rt_priority_band: {{ min: 10, max: 40 }} }}\noverrides:\n  \
                 a: {{ budget: 2ms{setup} }}\n  low: {{ budget: 4ms }}\n"
            );
            let host = [
                hosts::model("6.8.0-rt", true, -1),
                QUIET.replace(
                    "release_overhead: { longest: 0us",
                    &format!("release_overhead: {alarm}"),
                ) + "  reservation_partition: { cpus: 2, source: test }\n",
            ];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            let plan = if clock.is_empty() {
                plan
            } else {
                clocked(&plan, clock)
            };
            run(&launch(""), &contract(false), &plan, &host, true)
        };
        let reserved = |alarm: &str, setup: &str| reserved_with(alarm, setup, "");
        let r = reserved("{ longest: 0us", ", sleep_setup: 0us");
        assert_eq!(placed(&r, "/a"), Some(10.0));
        let r = reserved("{ longest: 0us", ", sleep_setup: 100us");
        assert_eq!(placed(&r, "/a"), Some(10.0 + 30.0), "its timer can be late");
        let m = reserved("{ longest: 500us", ", sleep_setup: 0us");
        let m = missing(&m, "/a");
        assert!(m[0].contains("at least one run's 2500000 ns"), "{m:?}");
        // #680: a stated skew is on both parts of a run.
        let slack = reserved_with("{ longest: 500us", ", sleep_setup: 0us", SKEW);
        let m = missing(&slack, "/a");
        assert!(
            m.iter()
                .any(|m| m.contains("at least one run's 2750000 ns")),
            "{m:?}"
        );

        // rclcpp's executor sleeps for the time left: in a stock container, and in
        // one with several threads. Such a timer can be late, and has no alarm.
        let host = [hosts::model("6.8.0-rt", true, -1), QUIET.into()];
        let host: Vec<&str> = host.iter().map(String::as_str).collect();
        let several = launch(b).replace("component_container\"", "component_container_mt\"");
        for (launch, stock) in [(launch(b), true), (several, false)] {
            let r = run_in(&launch, &contract(true), &two, &host, false, stock);
            for node in ["/a", "/b", "/low"] {
                let m = missing(&r, node);
                let named = |what: &str| m.iter().any(|m| m.contains(what));
                assert!(named("sleep_setup"), "{node}, stock {stock}: {m:?}");
                assert!(!named("overheads.release"), "{node}, stock {stock}: {m:?}");
            }
        }

        // `component_container_isolated` gives each composable play_launch's
        // executor on a thread of its own, which is not analysed. Nothing about
        // its timers is missing.
        let with_alarm: Vec<String> = vec![
            hosts::model("6.8.0-rt", true, -1),
            QUIET.replace(
                "release_overhead: { longest: 0us",
                "release_overhead: { longest: 500us",
            ),
        ];
        let with_alarm: Vec<&str> = with_alarm.iter().map(String::as_str).collect();
        let apart = launch(b).replace("component_container\"", "component_container_isolated\"");
        let r = run_in(&apart, &contract(true), &two, &with_alarm, false, false);
        for node in ["/a", "/b"] {
            let m = missing(&r, node);
            assert!(
                m.iter().all(|m| m.contains("a single thread")),
                "{node}: {m:?}"
            );
        }
        for launch in [launch(b), apart] {
            let r = run_in(&launch, &contract(true), &two, &with_alarm, true, false);
            // Two threads at one priority: the same sum as on one.
            assert_eq!(
                [ms(&r, "/a"), ms(&r, "/b"), ms(&r, "/low")],
                [Some(12.0), Some(12.0), Some(16.0)]
            );
        }

        // #49: with b in a process of its own, the box forks, and its executor
        // does not run by rank: a's timer can be late, and b's cannot. b's
        // executor is another one, so what it states says nothing about a's.
        let b_node = b;
        let only_b = |a: &str, b: &str| {
            let stating = |plan: String, budget: &str, what: &str| {
                plan.replace(budget, &format!("{budget}{what}"))
            };
            let plan = stating(two.clone(), "budget: 2ms", a);
            let processes = crate::ros::composable_processes::ComposableProcesses::Only(
                std::sync::Arc::new(|n: &str| n == "/b"),
            );
            run_with(
                &launch(b_node),
                &contract(true),
                &stating(plan, "budget: 9ms", b),
                &host,
                processes,
                false,
            )
        };
        let r = only_b("", "");
        let m = missing(&r, "/a");
        assert!(
            m.iter().any(|m| m.contains("overrides./a.sleep_setup")),
            "{m:?}"
        );
        assert!(
            !m.iter().any(|m| m.contains("overrides./b.sleep_setup")),
            "{m:?}"
        );
        let r = only_b(", sleep_setup: 0us", ", sleep_setup: 100us");
        assert!(ms(&r, "/a").is_some(), "{:?}", missing(&r, "/a"));

        // Not stated, it is named, and nothing it delays has a bound.
        let host = [
            hosts::model("6.8.0-rt", true, -1),
            QUIET.replace("  release_overhead: { longest: 0us, source: test }\n", ""),
        ];
        let host: Vec<&str> = host.iter().map(String::as_str).collect();
        let r = run(&launch(b), &contract(true), &two, &host, false);
        for node in ["/a", "/b", "/low"] {
            let m = missing(&r, node);
            assert!(
                m.iter().any(|m| m.contains("`overheads.release`")),
                "{node}: {m:?}"
            );
        }
    }

    /// The kernel's release latency (timerlat) is release jitter, not blocking:
    /// each job waits for its own thread to be woken, and every thread above it
    /// may come that much closer together. Before, it was charged once as
    /// blocking, which missed the second part.
    #[test]
    fn the_kernel_release_latency_is_release_jitter() {
        let with = |name: &str, us: u32| {
            let terms = QUIET.replace(
                "kernel_blocking: { longest: 0us, source: test }",
                &format!("{name}: {{ longest: {us}us, source: test }}"),
            );
            let host = [hosts::model("6.8.0-rt", true, -1), terms];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            run(LAUNCH, CONTRACT, PLAN, &host, false)
        };
        // lidar: 2 + its own wake-up 1. detect: 11 + 1, and its message may come 1
        // later. brake: 5 + 1, and its messages are up to 19 ms late, so two can
        // be 1 ms apart: the second waits for the first, 2 more.
        let r = with("kernel_release_latency", 1000);
        let got = ["/lidar", "/brake", "/detect"].map(|n| ms(&r, n));
        assert_eq!(got, [Some(3.0), Some(8.0), Some(13.0)]);
        assert!(
            r.render()
                .contains("waking the thread (the kernel) (test) 1.00 ms")
        );
        // Files written before say `kernel_blocking`, and recorded timerlat.
        let old = with("kernel_blocking", 1000);
        assert_eq!(["/lidar", "/brake", "/detect"].map(|n| ms(&old, n)), got);
        // Nothing stated on a PREEMPT_RT host: named, never 0.
        let terms = QUIET.replace("  kernel_blocking: { longest: 0us, source: test }\n", "");
        let host = [hosts::model("6.8.0-rt", true, -1), terms];
        let host: Vec<&str> = host.iter().map(String::as_str).collect();
        let r = run(LAUNCH, CONTRACT, PLAN, &host, false);
        assert!(
            missing(&r, "/lidar")
                .iter()
                .any(|m| m.contains("how late the kernel wakes a real-time thread")),
            "{:?}",
            missing(&r, "/lidar")
        );
    }

    /// #0130: a stated cost of the parameter services is one more callback on
    /// each node's thread. Its cost can fall at the end of one period and the
    /// start of the next, so lidar takes 2 + 2 x 1 = 4, and the note says it is
    /// counted.
    #[test]
    fn stated_parameter_services_are_counted_on_each_node() {
        let terms = format!(
            "{QUIET}  parameter_services: {{ cost: 1ms, period: 100ms, source: measured }}\n"
        );
        let host = [hosts::model("6.8.0-rt", true, -1), terms];
        let host: Vec<&str> = host.iter().map(String::as_str).collect();
        let r = run(LAUNCH, CONTRACT, PLAN, &host, false);
        assert_eq!(ms(&r, "/lidar"), Some(4.0));
        assert!(
            r.render()
                .contains("Counted: each node's parameter services (measured)")
        );
        assert!(
            on_quiet(CONTRACT, PLAN)
                .render()
                .contains("state `terms.parameter_services`")
        );
    }

    /// `plan` on a target whose clock is stated as `clock`.
    fn clocked(plan: &str, clock: &str) -> String {
        format!("{plan}measured:\n  posix:\n    clock:\n{clock}")
    }

    /// 10% each way: 100 ms in each second.
    const SKEW: &str = "      cost_skew: { max: 100ms, source: measured, n: 1, run: t }\n";
    const DRIFT: &str = "      drift: { max: 100ms, source: stated, run: t }\n";

    /// #680: whatever takes CPU time takes a stated skew longer on the host's
    /// clock, one row per kind of cost. Each row's cost is first shown to be
    /// charged at all, so that a row proves something.
    #[test]
    fn every_cost_takes_the_stated_skew_longer() {
        type Edit<'a> = (&'a str, &'a str);
        let kernel = |release: &str| hosts::model(release, true, -1);
        let quiet = kernel("6.8.0-rt");
        let rows: &[(&str, &str, Edit, Edit)] = &[
            ("budget", &quiet, ("", ""), ("", "")),
            (
                "tail",
                &quiet,
                ("budget: 2ms", "budget: 2ms, tail: 500us"),
                ("", ""),
            ),
            (
                "a section",
                &quiet,
                ("", ""),
                (
                    "kernel_blocking: { longest: 0us",
                    "kernel_blocking: { longest: 500us",
                ),
            ),
            (
                "interrupts",
                &quiet,
                ("", ""),
                ("interrupts: { cost: 0us", "interrupts: { cost: 500us"),
            ),
            (
                "the middleware",
                &quiet,
                ("", ""),
                (
                    "middleware_threads: { cost: 0us",
                    "middleware_threads: { cost: 500us",
                ),
            ),
            (
                "a lock",
                &quiet,
                ("", ""),
                (
                    "middleware_locks: { longest: 0us",
                    "middleware_locks: { longest: 500us",
                ),
            ),
            (
                "parameter services",
                &quiet,
                ("", ""),
                (
                    "terms:\n",
                    "terms:\n  parameter_services: { cost: 500us, period: 100ms, source: t }\n",
                ),
            ),
            (
                "the latency",
                &quiet,
                ("", ""),
                (
                    "terms:\n  kernel_blocking",
                    "terms:\n  kernel_release_latency: { longest: 500us, source: t }\n  \
                     kernel_blocking",
                ),
            ),
            ("the fair server", &kernel("6.12.0-rt"), ("", ""), ("", "")),
            (
                "the monitor",
                &quiet.replace("0-2,5", "2"),
                ("", ""),
                ("", ""),
            ),
        ];
        for (what, model, plan, host) in rows {
            let plan = PLAN.replace(plan.0, plan.1);
            let terms = QUIET.replace(host.0, host.1);
            let at = |plan: &str| {
                let r = run(LAUNCH, CONTRACT, plan, &[model, &terms], false);
                ms(&r, "/lidar").unwrap_or_else(|| panic!("{what}: {}", r.render()))
            };
            let plain = at(&plan);
            assert_eq!(plain > 2.0, *what != "budget", "{what} is charged: {plain}");
            let slewed = at(&clocked(&plan, SKEW));
            assert!(
                (slewed - plain * 1.1).abs() < 1e-5,
                "{what}: {plain} ms of CPU time came to {slewed} ms"
            );
            // A drift against real time changes no cost.
            assert_eq!(at(&clocked(&plan, DRIFT)), plain, "{what}");
        }
    }

    /// #680: a link and a limit are in real time. lidar starts by the host's
    /// clock and 1 ms of link takes 1.1 ms there; detect has 12 - 10% for its
    /// 11.1 ms, and the chain 20 - 10% for its 18.3 ms. Neither is late where
    /// the drift is not stated, and the message gives both limits.
    #[test]
    fn a_stated_drift_is_off_every_limit() {
        let contract = CONTRACT.replace("max_latency: 60ms", "max_latency: 20ms");
        let late = |r: &Responses| -> Vec<(String, String)> {
            r.diagnostics()
                .into_iter()
                .filter(|d| d.rule_id.ends_with("response-time"))
                .map(|d| (d.rule_id, d.message))
                .collect()
        };
        let r = on_quiet(&contract, PLAN);
        assert_eq!((r.chains[0].total_ms, late(&r)), (18.0, vec![]));
        let r = on_quiet(&contract, &clocked(PLAN, DRIFT));
        assert_eq!(ms(&r, "/lidar"), Some(2.0));
        assert_eq!(ms(&r, "/detect"), Some(11.1));
        assert!((r.chains[0].total_ms - 18.3).abs() < 1e-6);
        let l = late(&r);
        assert_eq!(l.len(), 2, "{l:?}");
        assert!(
            l[0].1.contains("12 ms (10.80 ms on the host's clock)")
                && l[1].1.contains("20 ms (18.00 ms on the host's clock)"),
            "{l:?}"
        );
        assert!(
            r.render()
                .contains("LATE, past 12 ms (10.80 ms on the host's clock)")
        );
        // What the certificate has to keep is the smaller limit.
        assert_eq!(r.chains[0].limit_ms(), 18.0);
        // And a limit on how much a response varies.
        let varies = |plan: &str| {
            let c = CONTRACT.replace(
                "output: [cmd], max_latency: 15ms",
                "output: [cmd], max_latency: 15ms, max_jitter: 5200us",
            );
            let d = on_quiet(&c, plan).diagnostics();
            d.iter().filter(|d| d.rule_id == "response-jitter").count()
        };
        assert_eq!((varies(PLAN), varies(&clocked(PLAN, DRIFT))), (0, 1));
        let varies = |plan: &str| {
            let c = CONTRACT.replace("max_latency: 60ms", "max_latency: 60ms, max_jitter: 19ms");
            let d = on_quiet(&c, plan).diagnostics();
            d.iter()
                .filter(|d| d.rule_id == "chain-response-jitter")
                .count()
        };
        assert_eq!((varies(PLAN), varies(&clocked(PLAN, DRIFT))), (0, 1));
    }

    /// #680: a hop that is not analysed counts its declared latency, which is
    /// in real time: brake's 15 ms take 16.5 ms.
    #[test]
    fn a_declared_latency_takes_the_stated_drift_longer() {
        let plan = PLAN.replace(
            "  brake: { sched_class: SCHED_FIFO, priority: 25, core: 2, budget: 3ms }\n",
            "",
        );
        assert_ne!(plan, PLAN);
        let total = |plan: &str| {
            let r = on_quiet(CONTRACT, plan);
            let c = &r.chains[0];
            let detect = ms(&r, "/detect").unwrap();
            c.total_ms - detect
        };
        // Two links and brake.
        assert!((total(&plan) - 17.0).abs() < 1e-6, "{}", total(&plan));
        let drifted = total(&clocked(&plan, DRIFT));
        assert!((drifted - 18.7).abs() < 1e-6, "{drifted}");

        // No path of brake reads /obstacles or publishes /cmd: it is charged
        // the longest of its paths.
        let other = CONTRACT
            .replace("pub: { cmd: {} }", "pub: { cmd: {}, other: {} }")
            .replace(
                "{ trigger: { input: [obstacles] }, output: [cmd]",
                "{ trigger: { timer: { rate: 10Hz } }, output: [other]",
            )
            + "  /other: { type: std_msgs/msg/Header, pub: [brake/other] }\n";
        let total = |plan: &str| {
            let r = on_quiet(&other, plan);
            r.chains[0].total_ms - ms(&r, "/detect").unwrap()
        };
        assert!((total(&plan) - 17.0).abs() < 1e-6, "{}", total(&plan));
        let drifted = total(&clocked(&plan, DRIFT));
        assert!((drifted - 18.7).abs() < 1e-6, "{drifted}");
    }

    /// #680: what a contract states of arrivals is in real time. On a clock
    /// that runs 10% slow they come 10% closer; on one that runs fast, a link
    /// takes longer.
    #[test]
    fn the_graph_is_read_on_the_hosts_clock() {
        let contract = CONTRACT
            .replace(
                "sub: { scan: { link: local } }",
                "sub: { scan: { link: local, arrival_curve: { rate: 50Hz, burst: 1 } } }\n    \
                 srv: { ask: { arrival_curve: { min_interarrival: 100ms } } }",
            )
            .replace(
                "sub: { obstacles: { link: local } }",
                "sub: { obstacles: { link: local } }\n    cli: { ask: { link: local } }",
            )
            .replace(
                "output: [obstacles], max_latency: 12ms",
                "output: [obstacles], max_latency: 12ms, min_latency: 6ms",
            )
            + "services:\n  /ask: { type: std_srvs/srv/Trigger, server: [detect/ask], client: \
               [brake/ask] }\n";
        let host = hosts::host(&[&hosts::model("6.8.0-rt", true, -1), QUIET]).unwrap();
        let graph = with_builder(LAUNCH, &contract, PLAN, &host, false, |b| b.graph.clone());
        let clock = HostClock {
            drift: Some(100_000_000),
            cost_skew: None,
        };
        let g = on_clock(&graph, clock);
        let near = |a: f64, b: f64| assert!((a - b).abs() < 1e-6, "{a} {b}");
        for (e, was) in g.edges.iter().zip(&graph.edges) {
            near(e.max_transport_ms.unwrap(), 1.1);
            near(was.max_transport_ms.unwrap(), 1.0);
        }
        let (detect, brake) = (&g.nodes["/detect"], &g.nodes["/brake"]);
        let curve = detect.subscribers["scan"].arrival_curve.as_ref().unwrap();
        near(1e3 / curve.rate_hz, 18.0);
        let least = detect.paths["detect"].min_latency.as_ref().unwrap();
        near(least.ms().unwrap(), 5.4);
        let served = detect.servers["ask"].min_interarrival.unwrap();
        assert_eq!(served.as_nanos(), 90_000_000);
        let asked = brake.clients["ask"].max_transport.as_ref().unwrap();
        near(asked.ms().unwrap(), 1.1);
        near(g.topic_rate_hz["/scan"], graph.topic_rate_hz["/scan"] / 1.1);
        // A node times its own period by the host's clock.
        assert_eq!(
            format!("{:?}", g.nodes["/lidar"].paths),
            format!("{:?}", graph.nodes["/lidar"].paths)
        );
        // Nothing stated, nothing changed.
        assert_eq!(
            format!("{:?}", on_clock(&graph, HostClock::default()).edges),
            format!("{:?}", graph.edges)
        );
    }

    /// lidar: its own 2. detect: 8 + lidar 2, and 1 for its message on its way;
    /// brake runs only after it (#359). An obstacles message is up to
    /// 2 + 1 + 11 + 1 = 15 ms late, so two are at least 5 ms apart: brake takes
    /// 3 + lidar 2.
    #[test]
    fn a_chain_on_one_cpu() {
        let r = on_quiet(CONTRACT, PLAN);
        assert_eq!(ms(&r, "/lidar"), Some(2.0));
        assert_eq!(ms(&r, "/brake"), Some(5.0));
        assert_eq!(ms(&r, "/detect"), Some(11.0));
        let c = &r.chains[0];
        // The stimulus costs nothing: 1 + 11 + 1 + 5.
        assert_eq!((c.total_ms, c.missing.len()), (18.0, 0));
        let short = CONTRACT.replace("max_latency: 12ms", "max_latency: 10ms");
        let r = on_quiet(&short, PLAN);
        let d: Vec<Diagnostic> = r
            .diagnostics()
            .into_iter()
            .filter(|d| d.rule_id != "response-kind")
            .collect();
        assert_eq!(d.len(), 1, "{d:?}");
        assert!(d[0].message.starts_with("/detect/detect can take 11.00 ms"));
        assert!(matches!(d[0].severity, Severity::Warning));
        let t = r.render();
        assert!(
            t.contains("within 60 ms") && !t.contains("NOT BOUNDED"),
            "{t}"
        );
    }

    /// GitHub #35: brake calls lidar's `lookup` service. Its response
    /// callback runs on brake's thread, once for each run of lidar's server
    /// callback (at most every 100 ms), the client's link (1 ms) after it.
    #[test]
    fn a_clients_response_callback_is_released_by_its_server() {
        let with = |cli: &str, server: &str| {
            CONTRACT
                .replace(
                    "  lidar:\n    pub: { scan: {} }",
                    &format!(
                        "  lidar:\n    pub: {{ scan: {{}} }}\n    srv: {{ lookup: {server} }}"
                    ),
                )
                .replace(
                    "    sub: { obstacles: { link: local } }",
                    &format!(
                        "    sub: {{ obstacles: {{ link: local }} }}\n    cli: {{ lookup: {cli} }}"
                    ),
                )
                + "services:\n  /lookup: { type: std_srvs/srv/Trigger, server: [lidar/lookup], \
                   client: [brake/lookup] }\n"
        };
        let served = "{ arrival_curve: { min_interarrival: 100ms } }";
        let r = on_quiet(&with("{ link: local }", served), PLAN);
        // brake was 5 ms (an obstacles message, 3, and lidar's 2 ms sample). Its
        // thread now has two callbacks, so all in one window: a second obstacles
        // message, a response, 3 each, and lidar's 2 ms lookup above it: 13.
        assert_eq!(ms(&r, "/brake"), Some(13.0));
        let t = r.render();
        assert!(t.contains("responses meant for the others"), "{t}");
        assert!(
            t.contains("no callback waits for the answer of /brake/cli.lookup"),
            "{t}"
        );
        assert!(!t.contains("a client's callbacks are not analysed"), "{t}");

        // No link: the response leg is unstated.
        let r = on_quiet(&with("{}", served), PLAN);
        assert!(
            missing(&r, "/brake")
                .iter()
                .any(|m| m.contains("cli.lookup.link")),
            "{:?}",
            missing(&r, "/brake")
        );
        // A client with no server in the tree.
        let lone = CONTRACT.replace(
            "    sub: { obstacles: { link: local } }",
            "    sub: { obstacles: { link: local } }\n    cli: { lookup: { link: local } }",
        ) + "services:\n  /lookup: { type: std_srvs/srv/Trigger, client: [brake/lookup], \
             external: server }\n";
        let r = on_quiet(&lone, PLAN);
        assert!(
            missing(&r, "/brake")
                .iter()
                .any(|m| m.contains("no server of its service")),
            "{:?}",
            missing(&r, "/brake")
        );
    }

    /// #265: a callback that waits for a service holds its thread meanwhile, so
    /// neither its node, nor one its messages release, nor a less urgent one on
    /// the CPU has a bound. A more urgent one keeps its own, and so does every
    /// node where the call is `async` or not stated.
    #[test]
    fn a_blocking_call_leaves_its_node_and_those_below_without_a_bound() {
        let with = |call: &str| {
            CONTRACT.replace(
                "    sub: { scan: { link: local } }",
                &format!(
                    "    sub: {{ scan: {{ link: local }} }}\n    cli: {{ ask: {{ {call} link: local }} }}"
                ),
            ) + "services:\n  /ask: { type: std_srvs/srv/Trigger, server: [lidar/ask], \
                 client: [detect/ask] }\n"
        };
        let with = |call: &str| {
            with(call).replace(
                "  lidar:\n    pub: { scan: {} }",
                "  lidar:\n    pub: { scan: {} }\n    srv: { ask: { arrival_curve: { min_interarrival: 100ms } } }",
            )
        };
        let r = on_quiet(&with("call: blocking, timeout: 1ms,"), PLAN);
        assert!(ms(&r, "/lidar").is_some());
        for node in ["/detect", "/brake"] {
            assert!(
                missing(&r, node).iter().any(|m| m.contains("cli.ask")),
                "{node}: {:?}",
                r.paths
                    .iter()
                    .map(|p| (&p.node, &p.outcome))
                    .collect::<Vec<_>>()
            );
        }
        // /tick is only below detect: no message connects them.
        let tick = |call: &str| {
            let launch = LAUNCH.replace(
                "</launch>",
                r#"<node pkg="p" exec="tick" name="tick"/></launch>"#,
            );
            let contract = with(call).replace(
                "event_chains:",
                "  tick:\n    pub: { t: {} }\n    paths:\n      \
                 t: { trigger: { timer: { rate: 10Hz } }, output: [t] }\nevent_chains:",
            );
            let plan = format!(
                "{PLAN}  tick: {{ sched_class: SCHED_FIFO, priority: 15, core: 2, budget: 1ms }}\n"
            );
            let host = [hosts::model("6.8.0-rt", true, -1), QUIET.to_string()];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            ms(&run(&launch, &contract, &plan, &host, false), "/tick")
        };
        assert_eq!(tick("call: blocking,"), None);
        // An unstated call is named on the bounds that rest on it, and only
        // there: not on lidar, above detect.
        let assumes = |call: &str| -> Vec<(String, Vec<String>)> {
            let r = on_quiet(&with(call), PLAN);
            let paths = r.paths.iter().map(|p| (p.node.clone(), p.assumes.clone()));
            let chains = r.chains.iter().map(|c| (c.name.clone(), c.assumes.clone()));
            paths.chain(chains).filter(|(_, a)| !a.is_empty()).collect()
        };
        let ask = || vec!["/detect/cli.ask".to_string()];
        assert_eq!(
            assumes(""),
            ["/brake", "/detect", "stop"].map(|n| (n.to_string(), ask()))
        );
        assert_eq!(assumes("call: async,"), []);
        assert_eq!(assumes("call: blocking,"), []);
        // #34 (mutants): with a client, its response callback's premise is
        // printed; without one, not.
        let r = on_quiet(&with("call: async,"), PLAN);
        assert!(r.premises.contains(CLIENT_RESPONSE_PREMISE));
        assert!(
            !on_quiet(CONTRACT, PLAN)
                .premises
                .contains(CLIENT_RESPONSE_PREMISE)
        );
        for call in ["call: async,", ""] {
            assert!(
                ms(&on_quiet(&with(call), PLAN), "/brake").is_some(),
                "{call}"
            );
            assert!(tick(call).is_some(), "{call}");
        }
    }

    /// #98: nodes whose plan gives several CPUs are a cluster, analysed by
    /// global fixed priority, with its premise printed; one that shares a CPU
    /// of the set with a pinned thread, or a lock in the middleware, is named
    /// and gets no bound; a section the kernel keeps a CPU in is counted, and
    /// a callback a message releases is released as its producer is (#134).
    #[test]
    fn a_thread_free_on_several_cpus_has_a_figure_and_no_bound() {
        let cluster = PLAN.replace("core: 2,", "cpus: [2, 3],");
        let r = on_quiet(CONTRACT, &cluster);
        // lidar's timer: 2 ms, alone at the top of two CPUs.
        assert_eq!(
            placed(&r, "/lidar"),
            Some(2.0),
            "{:?}",
            missing(&r, "/lidar")
        );
        assert_eq!(
            r.paths.iter().find(|p| p.node == "/lidar").unwrap().cpu,
            None
        );
        assert_eq!(ms(&r, "/lidar"), None, "no bound on Linux (#407)");
        assert!(r.render().contains("#407"), "{}", r.render());
        // So a time past its limit is no late callback, and no kept limit.
        assert_eq!(row(&kind(&r, "/lidar")), "none");
        // detect and brake run on a message (#134): released as lidar is,
        // every 20 ms, later by the spread of their producer's response
        // times and the message's 1 ms. brake (priority 25) has only lidar
        // above it: `3 + floor(min(2, 1) / 2) = 3`. detect has lidar and
        // brake, whose jitter is `3 + 10 + 1 = 14` (detect's own jitter
        // `0 + 2 + 1`, its response 10, best unknown so 0, and the way):
        // `8 + floor((2 + 3) / 2) = 10`, where both are capped at
        // `10 - 8 + 1 = 3`. The rounds start with no spread and settle there.
        assert_eq!(
            placed(&r, "/brake"),
            Some(3.0),
            "{:?}",
            missing(&r, "/brake")
        );
        assert_eq!(
            placed(&r, "/detect"),
            Some(10.0),
            "{:?}",
            missing(&r, "/detect")
        );
        assert!(
            r.premises.contains(cluster::GLOBAL_FP_PREMISE),
            "{:?}",
            r.premises
        );
        assert!(r.render().contains("push and pull"), "{}", r.render());

        // brake pinned to CPU 2, inside the others' set: no bound for them,
        // and none for brake, which they may preempt on its CPU.
        let mixed = cluster.replace("priority: 25, cpus: [2, 3],", "priority: 25, core: 2,");
        let r = on_quiet(CONTRACT, &mixed);
        assert!(
            missing(&r, "/lidar")
                .iter()
                .any(|m| m.contains("pinned to CPU 2"))
        );
        assert!(
            missing(&r, "/brake")
                .iter()
                .any(|m| m.contains("free on CPUs [2, 3]"))
        );

        // A lock the middleware holds: a thread can wait for it while another
        // CPU holds it, which a section's term does not bound (#134).
        let q = [
            hosts::model("6.8.0-rt", true, -1),
            QUIET.replace(
                "middleware_locks: { longest: 0us",
                "middleware_locks: { longest: 50us",
            ),
        ];
        let q: Vec<&str> = q.iter().map(String::as_str).collect();
        let r = run(LAUNCH, CONTRACT, &cluster, &q, false);
        assert!(
            missing(&r, "/lidar")
                .iter()
                .any(|m| m.contains("multiprocessor locking protocol")),
            "{:?}",
            missing(&r, "/lidar")
        );

        // A section the kernel keeps a CPU in (#134): counted, not refused.
        // It comes from the platform file's measured terms, where
        // `kernel_blocking` is a section (in `--host` terms the same word is
        // the release latency's old name). lidar, alone at the top of two
        // CPUs, waits for up to two sections of 1 ms as it becomes ready,
        // `(2 * 1) / 2 = 1`: 2 ms becomes 3 ms. `interrupts_off_max` counts
        // the same way.
        let q = quiet();
        let q: Vec<&str> = q.iter().map(String::as_str).collect();
        for (term, want) in [
            ("kernel_blocking: { max: 1ms, source: stated }", 3.0),
            ("interrupts_off_max: { max: 2ms, source: stated }", 4.0),
            ("kernel_blocking: { max: 0us, source: stated }", 2.0),
        ] {
            let host = hosts::with_platform(&q, term);
            assert_eq!(host.sections().len(), 1, "{term}");
            let r = run_on(
                LAUNCH,
                CONTRACT,
                &cluster,
                &host,
                crate::ros::composable_processes::ComposableProcesses::from_mode(false),
                false,
            );
            assert_eq!(
                placed(&r, "/lidar"),
                Some(want),
                "{term}: {:?}",
                missing(&r, "/lidar")
            );
        }
    }

    /// #34 (mutants): a subscription's stated arrival curve releases it at
    /// its rate, with a burst as jitter of `burst - 1` periods. On CPU 2,
    /// brake at 100 Hz (3 ms every 10 ms) above detect (8 ms): detect
    /// `8 + 2 + 3 = 13`, then two runs of brake in 13: 16. A burst of 2 adds
    /// 10 ms of jitter, three runs in 13: 19, and brake's own two runs: 8. At
    /// 400 Hz brake's 3 ms every 2.5 ms fills the CPU: no bound.
    #[test]
    fn a_stated_arrival_curve_releases_a_subscription_at_its_rate_and_burst() {
        let curve = |c: &str| {
            CONTRACT.replace(
                "sub: { obstacles: { link: local } }",
                &format!("sub: {{ obstacles: {{ link: local, arrival_curve: {c} }} }}"),
            )
        };
        let r = on_quiet(&curve("{ rate: 100Hz, burst: 1 }"), PLAN);
        assert_eq!(ms(&r, "/detect"), Some(16.0));
        assert_eq!(ms(&r, "/brake"), Some(5.0));
        let r = on_quiet(&curve("{ rate: 100Hz, burst: 2 }"), PLAN);
        assert_eq!(ms(&r, "/detect"), Some(19.0));
        assert_eq!(ms(&r, "/brake"), Some(8.0));
        let r = on_quiet(&curve("{ rate: 400Hz, burst: 1 }"), PLAN);
        assert_eq!(ms(&r, "/detect"), None);
    }

    /// #34 (mutants): a reserved node run by play_launch's executor (here
    /// lidar, a composable in an isolated container) has an alarm at the
    /// fixed priority of its other threads. A message waits for it too: with
    /// a release overhead of 500 us, detect's and brake's wait grows by
    /// 0.25 ms on the partition's two CPUs. Its own budget no longer holds
    /// one run with the alarm in it, which is named.
    #[test]
    fn a_reserved_nodes_alarm_takes_cpu_time_from_a_messages_wait() {
        const RESERVED: &str = "target: posix
priority_assignment: deadline_monotonic
reservations: required
resources: { rt_priority_band: { min: 10, max: 40 } }
overrides:
  lidar: { budget: 2ms }
  detect: { budget: 8ms }
  brake: { budget: 3ms }
";
        let stated = CONTRACT
            .replace(
                "sub: { scan: { link: local } }",
                "sub: { scan: { link: local, arrival_curve: { rate: 50Hz, burst: 1 } } }",
            )
            .replace(
                "sub: { obstacles: { link: local } }",
                "sub: { obstacles: { link: local, arrival_curve: { rate: 50Hz, burst: 1 } } }",
            );
        let boxed = r#"<launch>
  <node_container pkg="rclcpp_components" exec="component_container" name="box" namespace="/">
    <composable_node pkg="p" plugin="L" name="lidar"/>
  </node_container>
  <node pkg="p" exec="detect" name="detect"/>
  <node pkg="p" exec="brake" name="brake"/>
</launch>"#;
        let at = |alarm: &str| {
            let quiet = QUIET.replace(
                "release_overhead: { longest: 0us",
                &format!("release_overhead: {{ longest: {alarm}"),
            );
            let partition =
                format!("{quiet}  reservation_partition: {{ cpus: 2, source: test }}\n");
            let host = [hosts::model("6.8.0-rt", true, -1), partition];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            run(boxed, &stated, RESERVED, &host, true)
        };
        let r = at("0us");
        assert_eq!(placed(&r, "/detect"), Some(16.75 + 12.0));
        let r = at("500us");
        assert_eq!(placed(&r, "/detect"), Some(17.0 + 12.0));
        assert_eq!(placed(&r, "/brake"), Some(17.0 + 15.0));
        assert!(
            missing(&r, "/lidar")
                .iter()
                .any(|m| m.contains("a runtime for /lidar of at least one run's")),
            "{:?}",
            missing(&r, "/lidar")
        );
    }

    /// #34 (mutants): what a message's hand-over to a reserved node cannot
    /// bound is named, and the node gets no bound for that message:
    /// - the kernel's limit on real-time work (50 % here) within reach of the
    ///   reservations;
    /// - a thread with a fixed priority at or above the reserved node's other
    ///   threads, which is not reserved (`watch`). At 40 it is above both
    ///   detect's and brake's; at 10 only at or above brake's, and detect is
    ///   bounded as before.
    #[test]
    fn a_hand_over_names_what_it_cannot_bound() {
        const RESERVED: &str = "target: posix
priority_assignment: deadline_monotonic
reservations: required
resources: { rt_priority_band: { min: 10, max: 40 } }
overrides:
  lidar: { budget: 2ms }
  detect: { budget: 8ms }
  brake: { budget: 3ms }
";
        let stated = CONTRACT
            .replace(
                "sub: { scan: { link: local } }",
                "sub: { scan: { link: local, arrival_curve: { rate: 50Hz, burst: 1 } } }",
            )
            .replace(
                "sub: { obstacles: { link: local } }",
                "sub: { obstacles: { link: local, arrival_curve: { rate: 50Hz, burst: 1 } } }",
            );
        let partition = format!("{QUIET}  reservation_partition: {{ cpus: 2, source: test }}\n");
        let at = |runtime: i64, plan: &str, launch: &str| {
            let host = [hosts::model("6.8.0-rt", true, runtime), partition.clone()];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            run(launch, &stated, plan, &host, false)
        };
        let named = |r: &Responses, node: &str, what: &str| {
            assert!(
                missing(r, node).iter().any(|m| m.contains(what)),
                "{node}: {:?}",
                missing(r, node)
            );
        };
        let r = at(500000, RESERVED, LAUNCH);
        for node in ["/detect", "/brake"] {
            named(&r, node, "room below the kernel's limit on real-time work");
        }
        let watch = LAUNCH.replace(
            "</launch>",
            "  <node pkg=\"p\" exec=\"watch\" name=\"watch\"/>\n</launch>",
        );
        let with_watch = |priority: u32| {
            format!(
                "{RESERVED}  watch: {{ sched_class: SCHED_FIFO, priority: {priority}, core: 3 }}\n"
            )
        };
        let r = at(-1, &with_watch(40), &watch);
        for node in ["/detect", "/brake"] {
            named(&r, node, "how much CPU time /watch takes");
        }
        let r = at(-1, &with_watch(10), &watch);
        named(&r, "/brake", "how much CPU time /watch takes");
        assert_eq!(placed(&r, "/detect"), Some(16.75 + 12.0));
    }

    /// #34 (mutants): a bound equal to its limit is within it; one unit of
    /// limit less and it is past. On CPU 2 lidar takes 2 ms, detect 11, brake
    /// 5; the chain from /scan to /cmd is read from the run below.
    #[test]
    fn a_bound_equal_to_its_limit_is_within_it() {
        let limits = |lidar: &str, detect: &str, brake: &str, chain: &str| {
            CONTRACT
                .replace("max_latency: 5ms }", &format!("max_latency: {lidar} }}"))
                .replace("max_latency: 12ms }", &format!("max_latency: {detect} }}"))
                .replace("max_latency: 15ms }", &format!("max_latency: {brake} }}"))
                .replace("max_latency: 60ms }", &format!("max_latency: {chain} }}"))
        };
        let late = |r: &Responses| -> Vec<String> {
            r.diagnostics()
                .into_iter()
                .filter(|d| d.rule_id == "response-time" || d.rule_id == "chain-response-time")
                .map(|d| d.path)
                .collect()
        };
        let r = on_quiet(CONTRACT, PLAN);
        let total = r.chains[0].total_ms;
        let exact = format!("{total}ms");
        let r = on_quiet(&limits("2ms", "11ms", "5ms", &exact), PLAN);
        assert_eq!(late(&r), Vec::<String>::new());
        let less = format!("{}ms", total - 0.001);
        let r = on_quiet(&limits("1.999ms", "10.999ms", "4.999ms", &less), PLAN);
        assert_eq!(late(&r).len(), 4, "{:?}", late(&r));
    }

    /// #34 (mutants): what `check` prints follows the verdicts. Late or
    /// within, at the limit too; each missing fact once among the notes, and
    /// cited by number; a kind for every bounded path and none for one with
    /// no bound.
    #[test]
    fn the_report_follows_the_verdicts() {
        // detect takes 11 ms on CPU 2.
        let at = |max: &str| {
            on_quiet(
                &CONTRACT.replace("max_latency: 12ms }", &format!("max_latency: {max} }}")),
                PLAN,
            )
            .render()
        };
        assert!(at("10ms").contains("LATE, past 10 ms"), "{}", at("10ms"));
        assert!(at("11ms").contains("within 11 ms"), "{}", at("11ms"));
        assert!(!at("11ms").contains("LATE"), "{}", at("11ms"));

        // On a cluster with a lock in the middleware, every node misses the
        // same fact: one note, cited as 1 by each.
        let cluster = PLAN.replace("core: 2,", "cpus: [2, 3],");
        let q = [
            hosts::model("6.8.0-rt", true, -1),
            QUIET.replace(
                "middleware_locks: { longest: 0us",
                "middleware_locks: { longest: 50us",
            ),
        ];
        let q: Vec<&str> = q.iter().map(String::as_str).collect();
        let r = run(LAUNCH, CONTRACT, &cluster, &q, false);
        let text = r.render();
        assert_eq!(
            text.matches("multiprocessor locking protocol").count(),
            1,
            "{text}"
        );
        assert!(
            text.matches("NOT BOUNDED: missing 1").count() >= 3,
            "{text}"
        );

        let kinds = |r: &Responses| -> Vec<String> {
            r.diagnostics()
                .into_iter()
                .filter(|d| d.rule_id == "response-kind")
                .map(|d| d.path)
                .collect()
        };
        assert!(kinds(&r).is_empty(), "{:?}", kinds(&r));
        let r = on_quiet(CONTRACT, PLAN);
        assert_eq!(kinds(&r).len(), 3, "{:?}", kinds(&r));
    }

    /// #437: a bound rests on the execution times of the nodes that can run
    /// on its CPUs and, transitively, of every producer whose response is a
    /// release jitter there. lidar alone on CPU 1 releases detect, free on
    /// CPUs 2 and 3, which releases brake alone on CPU 4. lidar's bound
    /// rests on nothing it does not release into; brake's on both producers.
    #[test]
    fn a_bound_rests_on_the_producers_that_release_into_it() {
        let plan = PLAN
            .replace("priority: 30, core: 2,", "priority: 30, core: 1,")
            .replace("priority: 20, core: 2,", "priority: 20, cpus: [2, 3],")
            .replace("priority: 25, core: 2,", "priority: 25, core: 4,");
        let r = on_quiet(CONTRACT, &plan);
        let of = |node: &str| {
            let p = r.paths.iter().find(|p| p.node == node).unwrap();
            p.depends_on.iter().map(String::as_str).collect::<Vec<_>>()
        };
        assert_eq!(of("/lidar"), ["/lidar"]);
        assert_eq!(
            of("/detect"),
            ["/detect", "/lidar"],
            "the cluster's producer on CPU 1"
        );
        assert_eq!(
            of("/brake"),
            ["/brake", "/detect", "/lidar"],
            "per CPU, transitively"
        );
        // One that releases nothing into the cluster: brake, a consumer of it.
        assert!(!of("/detect").contains(&"/brake"));
    }

    /// #134: a producer pinned to one CPU releases a consumer on a cluster
    /// with a jitter known before the cluster's analysis; a callback that
    /// several topics release is refused by name.
    #[test]
    fn a_cluster_takes_a_message_from_a_pinned_producer_and_refuses_fan_in() {
        // lidar alone on CPU 1: 2 ms, best unknown. detect and brake on
        // CPUs 2 and 3. detect is released every 20 ms with jitter
        // `0 + 2 + 1 = 3` and has brake above it, whose jitter is detect's
        // plus its spread and the way.
        let plan = PLAN
            .replace("priority: 30, core: 2,", "priority: 30, core: 1,")
            .replace("priority: 20, core: 2,", "priority: 20, cpus: [2, 3],")
            .replace("priority: 25, core: 2,", "priority: 25, cpus: [2, 3],");
        let r = on_quiet(CONTRACT, &plan);
        assert_eq!(ms(&r, "/lidar"), Some(2.0), "{:?}", missing(&r, "/lidar"));
        // brake alone above detect's thread on two CPUs: its own 3 ms.
        assert_eq!(
            placed(&r, "/brake"),
            Some(3.0),
            "{:?}",
            missing(&r, "/brake")
        );
        // detect: 8 + floor(min(W_brake, 1) / 2) = 8.
        assert_eq!(
            placed(&r, "/detect"),
            Some(8.0),
            "{:?}",
            missing(&r, "/detect")
        );

        // detect released by /scan, which lidar and brake both publish: once
        // for each message from each, no one arrival.
        let fan_in = CONTRACT
            .replace(
                "event_chains:\n  stop: { trigger: { input: [/scan] }, output: [/cmd], max_latency: 60ms }\n",
                "",
            )
            .replace(
                "pub: [lidar/scan], sub: [detect/scan] }",
                "pub: [lidar/scan, brake/cmd], sub: [detect/scan] }",
            )
            .replace(
                "  /cmd: { type: std_msgs/msg/Header, pub: [brake/cmd] }\n",
                "",
            );
        let cluster = PLAN.replace("core: 2,", "cpus: [2, 3],");
        let r = on_quiet(&fan_in, &cluster);
        assert!(
            missing(&r, "/detect")
                .iter()
                .any(|m| m.contains("released by several")),
            "{:?}",
            missing(&r, "/detect")
        );
    }

    /// #35: the CPU's case claims only callbacks of `above`, and no task of
    /// it is a callback of `pool`.
    fn above_a_pool(r: &Responses, above: &[&str], pool: &[&str]) {
        let of = |n: &str, nodes: &[&str]| nodes.iter().any(|p| n.starts_with(&format!("{p}/")));
        assert!(!r.cases.is_empty(), "no case");
        for (case, names) in &r.cases {
            assert!(
                !names.iter().any(|n| of(n, pool)),
                "a pool's callback is stated: {names:?}"
            );
            for c in &case.claims {
                let n = &names[c.task as usize];
                assert!(of(n, above), "{n} is claimed: {names:?}");
            }
        }
        assert!(
            r.cases
                .iter()
                .any(|(c, n)| c.claims.iter().any(|c| of(&n[c.task as usize], above))),
            "nothing above the pool is claimed"
        );
    }

    fn kind(r: &Responses, node: &str) -> Kind {
        r.paths
            .iter()
            .find(|p| p.node == node)
            .unwrap()
            .kind
            .clone()
    }
    fn row(k: &Kind) -> &'static str {
        match k {
            Kind::Proved { row } | Kind::Bounded { row, .. } => row,
            Kind::NotBounded => "none",
        }
    }

    /// lidar alone on CPU 2, proved (R1); detect and brake on CPU 3.
    fn proved_plan() -> Responses {
        let apart = PLAN
            .replace(
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 2,",
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 3,",
            )
            .replace(
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 2,",
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 3,",
            );
        on_quiet(CONTRACT, &apart)
    }

    /// A stand-in for `rta-check` that answers `answer` to every claim, so
    /// the mapping from answers to paths is tested where Lean is not built.
    /// Wait until a script just written can be run (#496). Another test's
    /// thread may fork while the write's descriptor is open; the child holds
    /// a copy until it execs, and an exec of the script meanwhile fails with
    /// ETXTBSY, which read as "the checker could not be run". Once one run
    /// starts, no copy is left: the descriptor was closed before it.
    fn executable(exe: &Path) {
        for _ in 0..1000 {
            match std::process::Command::new(exe)
                .stdin(std::process::Stdio::null())
                .stdout(std::process::Stdio::null())
                .stderr(std::process::Stdio::null())
                .status()
            {
                // ETXTBSY on Linux.
                Err(e) if e.raw_os_error() == Some(26) => {
                    std::thread::sleep(std::time::Duration::from_millis(1))
                }
                _ => return,
            }
        }
        panic!("{} stayed busy", exe.display());
    }

    fn fake_checker(dir: &Path, answer: &str) -> PathBuf {
        use std::os::unix::fs::PermissionsExt;
        let exe = dir.join(format!("rta-check-{answer}"));
        std::fs::write(
            &exe,
            format!(
                "#!/usr/bin/env python3\nimport json, sys\nfor line in sys.stdin:\n    s = \
                 json.loads(line)\n    for c in s.get('cases', [s]):\n        for k in \
                 c['claims']:\n            \
                 print(json.dumps({{'id': c['id'], 'task': k['task'], 'answer': '{answer}'}}))\n"
            ),
        )
        .unwrap();
        std::fs::set_permissions(&exe, std::fs::Permissions::from_mode(0o755)).unwrap();
        executable(&exe);
        exe
    }

    /// ros-contract's real checker, from `$RTA_CHECK` or `$RLM_PROOFS` (as `just
    /// test-lean-rta` finds it); `None` says why the test skips.
    fn real_checker(test: &str) -> Option<PathBuf> {
        match find_checker_in(
            std::env::var_os("RTA_CHECK").map(PathBuf::from),
            std::env::var_os("RLM_PROOFS").map(PathBuf::from),
            None,
        ) {
            Checker::Found(exe) => Some(exe),
            Checker::Absent(_) => {
                eprintln!(
                    "SKIP: lean-plan: {test}: neither $RTA_CHECK nor $RLM_PROOFS names a built \
                     rta-check"
                );
                None
            }
        }
    }

    /// The plan's bounded verdicts are its certificates, and no proved bound
    /// reads as accepted when no checker was found.
    #[test]
    fn with_no_checker_no_bound_is_reported_as_accepted() {
        let mut r = proved_plan();
        assert!(
            r.certificates().unwrap().contains("\"format\":1"),
            "{}",
            r.certificates().unwrap()
        );
        let absent = find_checker_in(None, Some("/nonexistent".into()), None);
        assert!(matches!(absent, Checker::Absent(_)), "{absent:?}");
        r.check_with_lean(&absent);
        assert_eq!(kind(&r, "/lidar"), Kind::Proved { row: "R1" });
        assert!(r.paths.iter().all(|p| !p.lean));
        let t = r.render();
        assert!(t.contains("were not checked"), "{t}");
        assert!(!t.contains("accepted its certificate"), "{t}");
        assert!(
            !r.diagnostics()
                .iter()
                .any(|d| d.severity == Severity::Error),
        );
        assert!(find_checker(Some(Path::new("/nonexistent/proofs"))).is_err());
    }

    /// Each answer reaches the path whose callback the claim is: `bounded`
    /// makes it accepted, anything else lowers it and is an error naming it.
    #[test]
    fn a_claims_answer_reaches_its_path() {
        let dir = tempfile::tempdir().unwrap();
        let mut r = proved_plan();
        r.check_with_lean(&Checker::Found(fake_checker(dir.path(), "bounded")));
        let lidar = r.paths.iter().find(|p| p.node == "/lidar").unwrap();
        assert!(lidar.lean, "{lidar:?}");
        assert!(r.render().contains("Lean checker accepted its certificate"));
        assert!(r.lean_rejected.is_empty(), "{:?}", r.lean_rejected);

        let mut r = proved_plan();
        r.check_with_lean(&Checker::Found(fake_checker(dir.path(), "not_shown")));
        assert!(matches!(
            kind(&r, "/lidar"),
            Kind::Bounded { row: "R1", .. }
        ));
        let d = r.diagnostics();
        let e = d
            .iter()
            .find(|d| d.rule_id == "response-certificate-rejected" && d.message.contains("/lidar"))
            .expect("an error");
        assert_eq!(e.severity, Severity::Error);
        assert!(
            e.message.contains("/lidar") && e.message.contains("not_shown"),
            "{}",
            e.message
        );
    }

    /// A stand-in for ros-contract's Lean checker (#34, mutants): it answers
    /// every claim `bounded` (accept), `unbounded` (reject), not at all
    /// (silent), or exits with an error (crash).
    fn stub_checker(dir: &std::path::Path, mode: &str) -> PathBuf {
        let exe = dir.join(format!("rta-check-{mode}"));
        let answer = match mode {
            "accept" => {
                "print(json.dumps({'id': c['id'], 'task': k['task'], 'answer': 'bounded'}))"
            }
            // What rta-check answers a claim it does not accept: no
            // `unbounded`, which ros-contract's answer reader refuses (#31).
            "reject" => {
                "print(json.dumps({'id': c['id'], 'task': k['task'], 'answer': 'not_shown'}))"
            }
            // As format 6 answers where no stream holds: a claim refused
            // `releases` at or below a task a stream releases.
            "no-stream" => {
                "t = c['facts']['tasks']; l = t[k['task']]['level']; a = \
                 {'unanalysable': 'releases'} if any(x.get('releases') == 'stream' and \
                 x['level'] <= l for x in t) else 'bounded'; print(json.dumps({'id': c['id'], \
                 'task': k['task'], 'answer': a}))"
            }
            _ => "pass",
        };
        let exit = if mode == "crash" { "sys.exit(1)" } else { "" };
        std::fs::write(
            &exe,
            format!(
                "#!/usr/bin/env python3\nimport json, sys\nfor line in sys.stdin:\n    s = \
                 json.loads(line)\n    for c in s.get('cases', [s]):\n        for k in \
                 c['claims']:\n            {answer}\n{exit}\n"
            ),
        )
        .unwrap();
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&exe, std::fs::Permissions::from_mode(0o755)).unwrap();
        executable(&exe);
        exe
    }

    /// A checker that answers `bounded`, but never ends on a line that holds
    /// `slow`, where it leaves its pid beside itself.
    fn slow_checker(dir: &std::path::Path, slow: &str) -> PathBuf {
        let exe = dir.join("rta-check-slow");
        std::fs::write(
            &exe,
            format!(
                "#!/usr/bin/env python3\nimport json, os, sys, time\nfor line in sys.stdin:\n    \
                 if {slow:?} in line:\n        open({:?}, 'w').write(str(os.getpid()))\n        \
                 time.sleep(600)\n    s = json.loads(line)\n    for c in s.get('cases', [s]):\n        \
                 for k in c['claims']:\n            print(json.dumps({{'id': c['id'], 'task': \
                 k['task'], 'answer': 'bounded'}}))\n",
                dir.join("pid"),
            ),
        )
        .unwrap();
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&exe, std::fs::Permissions::from_mode(0o755)).unwrap();
        executable(&exe);
        exe
    }

    /// #31: one certificate whose answer ros-contract's reader cannot read
    /// (a word no checker writes) beside one it answers `bounded`. Only the
    /// first is not checked, with one error naming it; the other is answered
    /// as usual.
    #[test]
    fn an_unreadable_answer_leaves_only_its_certificate_unchecked() {
        let dir = tempfile::tempdir().unwrap();
        let exe = dir.path().join("rta-check-odd");
        std::fs::write(
            &exe,
            "#!/usr/bin/env python3\nimport json, sys\nfor line in sys.stdin:\n    s = \
             json.loads(line)\n    for c in s.get('cases', [s]):\n        for k in \
             c['claims']:\n            a = 'maybe' if c['id'] == 'odd' else 'bounded'\n            \
             print(json.dumps({'id': c['id'], 'task': k['task'], 'answer': a}))\n",
        )
        .unwrap();
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&exe, std::fs::Permissions::from_mode(0o755)).unwrap();
        executable(&exe);
        let line = |id: &str| format!("{{\"id\":\"{id}\",\"claims\":[{{\"task\":0}}]}}\n");
        let got = run_checker(&exe, &(line("good") + &line("odd")), Some(AMPLE)).unwrap();
        assert_eq!(got.answers[&("good".into(), 0)], "bounded");
        assert!(!got.answers.contains_key(&("odd".into(), 0)));
        let words = &got.unchecked["odd"];
        assert!(is_not_checked(words), "{words}");
        assert!(words.contains("unreadable answer"), "{words}");
        assert!(!got.unchecked.contains_key("good"));
        assert_eq!(got.unreadable.len(), 1, "{:?}", got.unreadable);
        assert_eq!(got.unreadable[0].0, "odd");
    }

    /// The limit of a certificate that is to run out of it, long enough for a
    /// stub to start on a busy host.
    const SHORT: std::time::Duration = std::time::Duration::from_secs(5);

    /// The limit of a certificate that is to be answered (#627): it only ends
    /// a test that hangs, so an answer never depends on the host's speed.
    const AMPLE: std::time::Duration = std::time::Duration::from_secs(120);

    /// [`SHORT`] for the certificate `slow`, [`AMPLE`] for every other.
    fn short_only_for(slow: &str) -> impl Fn(&str) -> Option<std::time::Duration> + Sync {
        let slow = slow.to_string();
        move |line| {
            let v: serde_json::Value = serde_json::from_str(line).unwrap();
            Some(if v["id"] == slow.as_str() {
                SHORT
            } else {
                AMPLE
            })
        }
    }

    /// #612: a certificate the checker cannot finish ends at the limit. Its
    /// bounds read "not checked", never proved, and are no error; the
    /// checker's process is gone.
    #[test]
    fn a_checker_that_never_ends_is_stopped_and_proves_nothing() {
        let dir = tempfile::tempdir().unwrap();
        let began = std::time::Instant::now();
        let mut r = proved_plan();
        let before = r.paths.clone();
        assert!(before.iter().any(|p| matches!(p.kind, Kind::Proved { .. })));
        let exe = slow_checker(dir.path(), "claims");
        r.check_with_lean_within(&Checker::Found(exe), Some(SHORT));
        assert!(began.elapsed() < 12 * SHORT, "{:?}", began.elapsed());
        let words = "not checked (checker timed out after 5 s)";
        for (p, was) in r.paths.iter().zip(&before) {
            assert_eq!(p.outcome, was.outcome, "the bound itself stays");
            assert!(!p.lean && !matches!(p.kind, Kind::Proved { .. }), "{p:?}");
            if matches!(was.kind, Kind::Proved { .. }) || was.message == Some(Message::Claimed) {
                let said = p.describe();
                assert!(
                    said.starts_with("Analysed: bounded, not proved") && said.contains(words),
                    "{said}"
                );
            }
        }
        assert!(r.lean_rejected.is_empty(), "{:?}", r.lean_rejected);
        assert!(
            r.diagnostics()
                .iter()
                .all(|d| d.rule_id != "response-certificate-rejected")
        );
        assert!(r.render().contains(words), "{}", r.render());
        let pid = std::fs::read_to_string(dir.path().join("pid")).unwrap();
        assert!(
            !std::path::Path::new(&format!("/proc/{pid}")).exists(),
            "the checker {pid} still runs"
        );
    }

    /// #612: each certificate has its own time, so one that never ends takes
    /// no answer from another, before or after it.
    #[test]
    fn a_certificate_that_times_out_takes_nothing_from_the_others() {
        let dir = tempfile::tempdir().unwrap();
        let line = |id: &str| format!("{{\"id\":\"{id}\",\"claims\":[{{\"task\":0}}]}}\n");
        let slow = "{\"id\":\"slow\",\"cases\":[{\"id\":\"inner\",\"claims\":[{\"task\":0}]}]}\n";
        let input = line("first") + slow + &line("last");
        let exe = slow_checker(dir.path(), "slow");
        let got = run_checker_by(&exe, &input, &short_only_for("slow")).unwrap();
        let answered: Vec<&str> = got.answers.keys().map(|(id, _)| id.as_str()).collect();
        assert_eq!(answered, ["first", "last"]);
        assert_eq!(
            got.unchecked.keys().map(String::as_str).collect::<Vec<_>>(),
            ["inner", "slow"]
        );
    }

    /// #612, #614: a certificate the checker cannot finish, one it refuses and
    /// one it accepts, in one plan, each on a CPU of its own. The first is not
    /// checked and no error, the second alone is rejected, the third is proved.
    #[test]
    fn the_answer_reader_reads_each_kind_of_line() {
        // #31: one line of each kind the checker writes for play_launch's
        // formats, read by ros-contract's certificate crate, and what each
        // gives (as the hand reader did, which this replaced).
        let text = [
            r#"{"id":"c","task":0,"answer":"bounded"}"#,
            r#"{"id":"c","task":1,"answer":{"unanalysable":"releases"}}"#,
            r#"{"id":"k","task":0,"answer":"lag_exceeds","assumed":{"irq":[{"name":"eth","R":5}]}}"#,
            r#"{"id":"p","job":0,"task":"t","answer":"bounded","R":5}"#,
            r#"{"id":"s","joint":"not_shown"}"#,
            r#"{"id":"s","stream":0,"assumed":{"best":1000000,"dmin":0,"dmax":2000000}}"#,
            r#"{"id":"s-routes","route":0,"answer":"certified","total":9,"assumed":{"lossless":[0]}}"#,
            r#"{"id":"s-routes","chain":0,"answer":{"unknown":{"segment":0,"why":{"not_held":1}}}}"#,
            r#"{"error":"unknown format 99","id":"x"}"#,
            r#"{"error":"not JSON","id":null}"#,
        ]
        .join("\n");
        let read = read_answers(&text).unwrap();
        let lines: Vec<&str> = text.lines().collect();
        let json = |k: usize| serde_json::from_str::<serde_json::Value>(lines[k]).unwrap();
        let want = CheckerRead {
            answers: [
                (("c".into(), 0), "bounded".into()),
                (("c".into(), 1), "unanalysable: releases".into()),
                (("k".into(), 0), "lag_exceeds".into()),
                (("p".into(), 0), "bounded".into()),
            ]
            .into(),
            assumed: vec![(
                "s".into(),
                0,
                "within 0 ms to 2 ms of being sent, and its sender ends no sooner than 1 ms \
                 after its release"
                    .into(),
            )],
            routes: [
                (("s-routes".into(), "route", 0), json(6)),
                (("s-routes".into(), "chain", 0), json(7)),
            ]
            .into(),
            joint: vec![("s".into(), "not_shown".into())],
            refused: vec![
                (Some("x".into()), "unknown format 99".into()),
                (None, "not JSON".into()),
            ],
        };
        assert_eq!(read, want);
        // A key no answer has, and format 8, which play_launch does not
        // write, are errors, not guesses.
        let extra = r#"{"id":"c","task":0,"answer":"bounded","by":"hand"}"#;
        assert!(read_answers(extra).is_err());
        let twca = r#"{"id":"t","task":0,"twca":"certified"}"#;
        assert!(read_answers(twca).is_err());
    }

    #[test]
    fn a_timed_out_a_refused_and_a_good_certificate_each_get_their_own_outcome() {
        let launch = r#"<launch>
  <node pkg="p" exec="slow" name="slow"/>
  <node pkg="p" exec="bad" name="bad"/>
  <node pkg="p" exec="good" name="good"/>
</launch>"#;
        let mut contract = String::from("nodes:\n");
        let mut plan = String::from(
            "target: posix\npriority_assignment: manual\n\
             resources: { rt_priority_band: { min: 1, max: 40 } }\noverrides:\n",
        );
        for (core, n) in [(2, "slow"), (3, "bad"), (4, "good")] {
            contract += &format!(
                "  {n}:\n    paths:\n      work: {{ trigger: {{ timer: {{ rate: 100Hz }} }}, \
                 max_latency: 10ms }}\n"
            );
            plan += &format!(
                "  {n}: {{ sched_class: SCHED_FIFO, priority: 20, core: {core}, budget: 1ms, \
                 sleep_setup: 0us }}\n"
            );
        }
        let q = quiet();
        let q: Vec<&str> = q.iter().map(String::as_str).collect();
        let dir = tempfile::tempdir().unwrap();
        let real =
            real_checker("a_timed_out_a_refused_and_a_good_certificate_each_get_their_own_outcome");
        for real in std::iter::once(None).chain(real.map(Some)) {
            let mut r = run_in(launch, &contract, &plan, &q, false, false);
            let id = |node: &str| {
                let name = format!("{node}/work");
                let (case, _) = r.cases.iter().find(|(_, n)| n.contains(&name)).unwrap();
                case.id.clone()
            };
            let (slow, bad) = (id("/slow"), id("/bad"));
            assert_eq!(
                r.certificates().unwrap().lines().count(),
                3,
                "{}",
                r.certificates().unwrap()
            );
            let exe = mixed_checker(dir.path(), &slow, &bad, real.as_deref());
            r.check_with_lean_by(&Checker::Found(exe), &short_only_for(&slow));

            let path = |node: &str| r.paths.iter().find(|p| p.node == node).unwrap();
            let words = "not checked (checker timed out after 5 s)";
            let timed_out = path("/slow");
            assert!(!timed_out.lean && matches!(timed_out.kind, Kind::Bounded { .. }));
            assert!(timed_out.describe().contains(words), "{timed_out:?}");
            let refused = path("/bad");
            assert!(!refused.lean && matches!(refused.kind, Kind::Bounded { .. }));
            assert!(!refused.describe().contains("not checked"), "{refused:?}");
            let good = path("/good");
            assert!(
                good.lean && matches!(good.kind, Kind::Proved { .. }),
                "{good:?}"
            );

            // Every rejection is the refused certificate's, one with the
            // checker's reason.
            let said: Vec<String> = r
                .diagnostics()
                .iter()
                .filter(|d| d.rule_id == "response-certificate-rejected")
                .map(|d| format!("{}: {}", d.path, d.message))
                .collect();
            assert!(
                said.iter()
                    .any(|m| m.contains(&format!("refused case {bad}: "))),
                "{said:?}"
            );
            assert!(
                said.iter()
                    .all(|m| m.contains(&bad) || m.contains("nodes./bad.")),
                "{said:?}"
            );
        }
    }

    /// A checker that never ends on the certificate `slow` and refuses `bad`.
    /// It accepts the rest, or hands every other line to `real`, `bad`'s
    /// without its facts.
    fn mixed_checker(
        dir: &std::path::Path,
        slow: &str,
        bad: &str,
        real: Option<&std::path::Path>,
    ) -> PathBuf {
        let exe = dir.join(format!("rta-check-mixed-{}", real.is_some()));
        let real = real.map_or("None".into(), |p| format!("{:?}", p.display().to_string()));
        std::fs::write(
            &exe,
            format!(
                "#!/usr/bin/env python3\nimport json, subprocess, sys, time\nreal = {real}\n\
                 for line in sys.stdin:\n    s = json.loads(line)\n    if s['id'] == {slow:?}:\n        \
                 time.sleep(600)\n    if real:\n        if s['id'] == {bad:?}:\n            \
                 del s['facts']\n        sys.exit(subprocess.run([real], text=True, \
                 input=json.dumps(s) + '\\n').returncode)\n    if s['id'] == {bad:?}:\n        \
                 print(json.dumps({{'error': 'facts: missing', 'id': s['id']}}))\n        \
                 sys.exit(1)\n    for c in s.get('cases', [s]):\n        \
                 for k in c['claims']:\n            print(json.dumps({{'id': c['id'], 'task': \
                 k['task'], 'answer': 'bounded'}}))\n"
            ),
        )
        .unwrap();
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&exe, std::fs::Permissions::from_mode(0o755)).unwrap();
        executable(&exe);
        exe
    }

    /// #612 with ros-contract's own checker: five tasks on one CPU, each but
    /// the first released by the one before it, the first stream 1 ns short.
    /// v0.3.89 does not finish it in 15 s. A checker that does must answer
    /// every claim.
    #[test]
    fn a_line_the_real_checker_cannot_finish_ends_at_the_limit() {
        let Some(exe) = real_checker("a_line_the_real_checker_cannot_finish_ends_at_the_limit")
        else {
            return;
        };
        let (ms, producer) = (
            1_000_000u64,
            serde_json::json!({"name": "x", "version": "0"}),
        );
        let mut jitter = 0;
        let (mut tasks, mut claims, mut streams) = (vec![], vec![], vec![]);
        for i in 0..5u64 {
            let mut task = serde_json::json!({
                "level": i, "rank": 0, "threshold": i, "cost": ms, "period": 100 * ms,
                "jitter": jitter, "budgeted": false, "suspends": false, "waits": false,
                "bursts": false,
            });
            if i > 0 {
                task["releases"] = "stream".into();
                streams.push(serde_json::json!({
                    "consumer": {"case": 0, "task": i}, "producer": {"case": 0, "task": i - 1},
                    "best": 0, "dmin": 0, "dmax": 0,
                }));
            }
            tasks.push(task);
            let r = (i + 1) * ms;
            claims.push(serde_json::json!({
                "task": i, "R": r,
                "found": {"blocking": 0, "length": r, "starts": [i * ms], "ends": [r]},
            }));
            jitter += r - u64::from(i == 0);
        }
        let line = serde_json::json!({
            "format": 6, "id": "system", "producer": producer, "streams": streams,
            "cases": [{
                "format": 5, "id": "c", "producer": producer, "origin": "actual",
                "check": "answer", "r_ends": "callback", "claims": claims,
                "facts": {"tasks": tasks, "locks": false, "tail": false},
            }],
        });
        let began = std::time::Instant::now();
        let got = run_checker(&exe, &format!("{line}\n"), Some(SHORT)).unwrap();
        assert!(began.elapsed() < 6 * SHORT, "{:?}", began.elapsed());
        eprintln!("timed out: {:?}, answers: {:?}", got.unchecked, got.answers);
        if got.unchecked.is_empty() {
            assert_eq!(got.answers.len(), 5, "{:?}", got.answers);
        } else {
            assert!(got.unchecked.contains_key("c") && got.answers.is_empty());
        }
    }

    /// #372, RFC-0154 D8a: each bound reads Certified, Analysed or
    /// Unbounded, and the word changes no number. The same plan with an
    /// accepting checker, a refusing one and none: the same outcomes; lidar
    /// Certified only where the checker accepted it, assuming its stated
    /// costs; a refusal reads REFUSED; the checker line says which ran.
    #[test]
    fn each_bound_reads_one_word_and_the_word_changes_no_number() {
        let dir = tempfile::tempdir().unwrap();
        let lidar = |r: &Responses| r.paths.iter().find(|p| p.node == "/lidar").unwrap().clone();
        let outcomes =
            |r: &Responses| -> Vec<Outcome> { r.paths.iter().map(|p| p.outcome.clone()).collect() };
        let before = outcomes(&proved_plan());

        let mut ok = proved_plan();
        ok.check_with_lean(&Checker::Found(stub_checker(dir.path(), "accept")));
        assert_eq!(outcomes(&ok), before, "the checker changes no number");
        // Certified assuming the stated costs and every term the host states,
        // each with its file's source.
        let Word::Certified { assuming } = lidar(&ok).word() else {
            panic!("{:?}", lidar(&ok).word())
        };
        assert_eq!(assuming[0], STATED_COSTS);
        for t in [
            "how late the kernel wakes a real-time thread (test)",
            "interrupts (test)",
            "the middleware's own threads (test)",
            "the middleware's locks (test)",
            "the timer's alarm (test)",
        ] {
            assert!(assuming.iter().any(|a| a == t), "{t}: {assuming:?}");
        }
        assert!(
            lidar(&ok)
                .describe()
                .starts_with("Certified, assuming the stated costs")
        );
        assert!(matches!(ok.checker, Some(CheckerRun::Ran(_))));
        assert!(ok.render().contains("Certified, assuming"));

        let mut no = proved_plan();
        no.check_with_lean(&Checker::Absent("not built".into()));
        assert_eq!(outcomes(&no), before);
        assert!(matches!(lidar(&no).word(), Word::Analysed(_)));
        assert_eq!(
            no.checker.as_ref().unwrap().line(),
            "Checker: none ran (not built), so no bound is Certified"
        );

        let mut bad = proved_plan();
        bad.check_with_lean(&Checker::Found(stub_checker(dir.path(), "reject")));
        assert_eq!(outcomes(&bad), before);
        match lidar(&bad).word() {
            Word::Analysed(why) => assert!(why.starts_with("REFUSED: "), "{why}"),
            w => panic!("{w:?}"),
        }

        // A bound with no response time reads Unbounded, whatever backs it.
        let mut none = lidar(&ok);
        none.outcome = Outcome::Overloaded;
        assert_eq!(none.word(), Word::Unbounded);

        // A term is named by its source field, whatever its name or its
        // source says: an ASSUMED source with no "measured" in it is named,
        // and a share whose name says "measured" is not a term.
        let assumed = QUIET.replace(
            "interrupts: { cost: 0us, period: 10ms, source: test }",
            "interrupts: { cost: 0us, period: 10ms, source: \"ASSUMED: osnoise on another host\" }",
        );
        let host = [hosts::model("6.8.0-rt", true, -1), assumed];
        let host: Vec<&str> = host.iter().map(String::as_str).collect();
        let apart = PLAN
            .replace(
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 2,",
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 3,",
            )
            .replace(
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 2,",
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 3,",
            );
        let mut other = run(LAUNCH, CONTRACT, &apart, &host, false);
        other.check_with_lean(&Checker::Found(stub_checker(dir.path(), "accept")));
        let mut named = lidar(&other);
        named.shares.push(Share {
            name: "a measured share that no term states".into(),
            times: 1,
            total: 1,
        });
        let Word::Certified { assuming } = named.word() else {
            panic!("{:?}", named.word())
        };
        assert!(
            assuming
                .iter()
                .any(|a| a == "interrupts (ASSUMED: osnoise on another host)"),
            "{assuming:?}"
        );
        assert!(
            !assuming.iter().any(|a| a.contains("no term states")),
            "{assuming:?}"
        );
        assert!(!named.word().headline().contains("guaranteed"));

        // A chain whose route is certified is Certified only with a bound
        // for each hop: one with no path reported fails closed.
        let chain = |hops: &[(&str, &str)]| ChainResponse {
            scope_id: 0,
            name: "c".into(),
            max_latency_ms: 100.0,
            clock: HostClock::default(),
            route: vec![],
            hops: hops
                .iter()
                .map(|(n, h)| (n.to_string(), h.to_string()))
                .collect(),
            total_ms: 1.0,
            missing: vec![],
            best_ms: None,
            max_jitter_ms: None,
            assumes: vec![],
            shape: Ok(()),
            walk: vec![],
            cache_start: None,
            lean: Some(RouteVerdict::Certified {
                total: 0,
                proved: true,
                entry: None,
                lossless: vec![],
                legs: vec![],
                clocks: vec![],
                curves: vec![],
                queues: vec![],
            }),
        };
        assert!(
            chain(&[("/lidar", "sample")])
                .word(&ok.paths)
                .is_certified()
        );
        match chain(&[("/lidar", "sample"), ("/gone", "x")]).word(&ok.paths) {
            Word::Analysed(why) => assert!(why.contains("/gone/x"), "{why}"),
            w => panic!("{w:?}"),
        }
        assert!(!chain(&[]).word(&ok.paths).is_certified());
        assert_eq!(
            Word::Certified { assuming: vec![] }.headline(),
            "Certified, guaranteed"
        );
    }

    /// #372: `check --require certified`, with a checker that accepts every
    /// claim, one that refuses, and none; `--for` by hazard and criticality.
    #[test]
    fn require_certified_fails_each_bound_that_is_not_and_a_plan_no_checker_judged() {
        use crate::ros::require::{Selector, require_certified};
        let dir = tempfile::tempdir().unwrap();
        let rules =
            |r: &Responses, index: &crate::ros::manifest_loader::ManifestIndex, s: &Selector| {
                require_certified(r, index, s)
                    .unwrap()
                    .into_iter()
                    .map(|d| (d.rule_id, d.path))
                    .collect::<Vec<_>>()
            };
        let mut index = crate::ros::manifest_loader::ManifestIndex::default();
        index
            .hazard_reach
            .insert("collide".into(), ["/lidar".to_string()].into());

        let mut ok = proved_plan();
        ok.check_with_lean(&Checker::Found(stub_checker(dir.path(), "accept")));
        let lidar_ok = Selector::Hazard("collide".into());
        assert_eq!(rules(&ok, &index, &lidar_ok), []);
        // Every path: those the checker did not certify fail, each by name.
        let all = rules(&ok, &index, &Selector::All);
        let uncertified = ok.paths.iter().filter(|p| !p.word().is_certified()).count();
        assert_eq!(all.len(), uncertified);
        assert!(all.iter().all(|(r, _)| r == "bound-not-certified"));

        let mut bad = proved_plan();
        bad.check_with_lean(&Checker::Found(stub_checker(dir.path(), "reject")));
        assert_eq!(
            rules(&bad, &index, &lidar_ok),
            [(
                "bound-not-certified".to_string(),
                "nodes./lidar.paths.sample".to_string()
            )]
        );

        let mut no = proved_plan();
        no.check_with_lean(&Checker::Absent("not built".into()));
        let got = rules(&no, &index, &lidar_ok);
        assert!(
            got.iter().any(|(r, _)| r == "require-no-checker"),
            "{got:?}"
        );

        // A hazard nobody declared is a usage error, not a pass.
        assert!(require_certified(&ok, &index, &Selector::Hazard("nope".into())).is_err());
        // Criticality: a label where no hazard reaches.
        assert_eq!(
            Selector::parse(Some("criticality:high")),
            Ok(Selector::Criticality(
                ros_launch_manifest_sched::Criticality::High
            ))
        );
        assert!(Selector::parse(Some("severity:high")).is_err());
        assert_eq!(
            rules(
                &bad,
                &index,
                &Selector::Criticality(ros_launch_manifest_sched::Criticality::High)
            ),
            []
        );
    }

    /// #34 (mutants): what the checker answers decides what reads as proved,
    /// without Lean. Accepted, a proved bound stays proved and is marked so,
    /// and a bound beside a message is marked accepted too. Rejected,
    /// unanswered, or with no checker that runs, a proved bound is lowered
    /// to bounded, with the reason, and a rejection is listed.
    #[test]
    fn what_the_checker_answers_decides_what_reads_as_proved() {
        let dir = tempfile::tempdir().unwrap();
        let lidar = |r: &Responses| r.paths.iter().find(|p| p.node == "/lidar").unwrap().clone();
        let mut r = proved_plan();
        assert!(matches!(lidar(&r).kind, Kind::Proved { .. }));
        r.check_with_lean(&Checker::Found(stub_checker(dir.path(), "accept")));
        assert!(matches!(lidar(&r).kind, Kind::Proved { .. }));
        assert!(lidar(&r).lean);
        assert!(
            lidar(&r).describe().contains("accepted its certificate"),
            "{}",
            lidar(&r).describe()
        );
        assert!(r.lean_rejected.is_empty(), "{:?}", r.lean_rejected);
        let note = r.lean.clone().unwrap();
        // lidar's, and brake's: a stub that answers every claim of a system
        // `bounded` proves what a stream holds up (#234).
        assert!(note.contains("accepted 2 of 2 claims"), "{note}");
        assert!(matches!(kind(&r, "/brake"), Kind::Proved { .. }));
        // #429: with no claim beside a message, none is named.
        let mut r = timers(", budget: 3ms");
        r.check_with_lean(&Checker::Found(stub_checker(dir.path(), "accept")));
        let note = r.lean.clone().unwrap();
        assert!(note.contains("accepted 2 of 2 claims"), "{note}");
        assert!(!note.contains("beside a message"), "{note}");
        // Nothing proved and nothing claimed: nothing to check, nothing said.
        let mut r = on_quiet(CONTRACT, &PLAN.replace("budget: 3ms", "budget: 10ms"));
        assert!(
            r.paths
                .iter()
                .all(|p| !matches!(p.kind, Kind::Proved { .. }) && p.message.is_none())
        );
        r.check_with_lean(&Checker::Found(stub_checker(dir.path(), "accept")));
        assert_eq!(r.lean, None);
        for (mode, why) in [
            ("reject", "did not accept its certificate"),
            ("silent", "did not accept its certificate"),
            ("crash", "could not be run"),
        ] {
            let mut r = proved_plan();
            r.check_with_lean(&Checker::Found(stub_checker(dir.path(), mode)));
            match lidar(&r).kind {
                Kind::Bounded { why: w, .. } => assert!(w.contains(why), "{mode}: {w}"),
                k => panic!("{mode}: {k:?}"),
            }
            assert!(!lidar(&r).lean, "{mode}");
            assert!(!r.lean_rejected.is_empty(), "{mode}");
        }
        let mut r = proved_plan();
        r.check_with_lean(&Checker::Absent("not built".into()));
        assert!(!lidar(&r).lean);
        assert!(
            r.lean
                .as_deref()
                .unwrap()
                .contains("were not checked (not built)")
        );

        // Bounds beside a message on their CPU: their arithmetic is checked
        // too, and only an accepted claim is marked.
        let claimed = |r: &Responses| -> Vec<bool> {
            r.paths
                .iter()
                .filter(|p| p.message == Some(Message::Claimed))
                .map(|p| p.lean)
                .collect()
        };
        let mut r = on_quiet(CONTRACT, PLAN);
        r.check_with_lean(&Checker::Found(stub_checker(dir.path(), "no-stream")));
        // lidar, above both messages, is proved; one bound beside them is
        // claimed in the twin case, and no stream proves it.
        assert_eq!(claimed(&r), [true]);
        for p in r
            .paths
            .iter()
            .filter(|p| p.message == Some(Message::Claimed))
        {
            assert!(
                p.describe().contains("accepted the arithmetic"),
                "{}",
                p.describe()
            );
        }
        assert!(
            r.lean
                .as_deref()
                .unwrap()
                .contains("accepted 1 of 1 claims of the proved bounds, and the arithmetic of 1 of 1 claims beside a message"),
            "{:?}",
            r.lean
        );
        let mut r = on_quiet(CONTRACT, PLAN);
        r.check_with_lean(&Checker::Found(stub_checker(dir.path(), "reject")));
        assert_eq!(claimed(&r), [false]);
        // lidar's proof and the claim beside a message, each refused.
        assert_eq!(r.lean_rejected.len(), 2, "{:?}", r.lean_rejected);
    }

    /// ros-contract's Lean checker accepts the plan's own certificate.
    #[test]
    fn the_lean_checker_accepts_a_proved_plan() {
        let Some(exe) = real_checker("the_lean_checker_accepts_a_proved_plan") else {
            return;
        };
        let mut r = proved_plan();
        r.check_with_lean(&Checker::Found(exe));
        assert!(r.lean_rejected.is_empty(), "{:?}", r.lean_rejected);
        assert!(r.paths.iter().find(|p| p.node == "/lidar").unwrap().lean);
        eprintln!("lean-plan: {}", r.lean.as_deref().unwrap_or_default());
        // No pool: the note names none.
        let note = r.lean.as_deref().unwrap_or_default();
        assert!(!note.contains("multi-threaded executor"), "{note}");
    }

    /// Two timer composables in one container beside lidar.
    fn ranked_plan(plan: &str) -> Responses {
        ranked_plan_with(plan, Default::default())
    }

    fn ranked_plan_with(
        plan: &str,
        processes: crate::ros::composable_processes::ComposableProcesses,
    ) -> Responses {
        const TIMERS: &str = r#"
nodes:
  lidar:
    pub: { scan: {} }
    paths: { sample: { trigger: { timer: { rate: 50Hz } }, output: [scan], max_latency: 5ms } }
  detect:
    pub: { obstacles: {} }
    paths: { detect: { trigger: { timer: { rate: 10Hz } }, output: [obstacles], max_latency: 40ms } }
  brake:
    pub: { cmd: {} }
    paths: { brake: { trigger: { timer: { rate: 20Hz } }, output: [cmd], max_latency: 20ms } }
topics:
  /scan: { type: std_msgs/msg/Header, pub: [lidar/scan] }
  /obstacles: { type: std_msgs/msg/Header, pub: [detect/obstacles] }
  /cmd: { type: std_msgs/msg/Header, pub: [brake/cmd] }
"#;
        const BOX: &str = r#"<launch>
  <node pkg="p" exec="lidar" name="lidar"/>
  <node_container pkg="rclcpp_components" exec="component_container" name="box" namespace="/">
    <composable_node pkg="p" plugin="p::Detect" name="detect"/>
    <composable_node pkg="p" plugin="p::Brake" name="brake"/>
  </node_container>
</launch>"#;
        let q = quiet();
        let q: Vec<&str> = q.iter().map(String::as_str).collect();
        run_with(BOX, TIMERS, plan, &q, processes, false)
    }

    /// #601: `concurrency:` on a composable of a single-threaded container
    /// claims more than the executor gives. Its paths run serialised there,
    /// so they are analysed as without the key, and `check` says the claim
    /// exceeds the executor. The control: in `component_container_mt` the
    /// same claim is a pool, which wants the workers' hand-off.
    #[test]
    fn concurrency_in_a_single_threaded_container_is_serialised() {
        const CONCURRENT: &str = r#"
nodes:
  lidar:
    pub: { scan: {} }
    paths: { sample: { trigger: { timer: { rate: 50Hz } }, output: [scan], max_latency: 5ms } }
  detect:
    concurrency: { exclusive: [] }
    pub: { obstacles: {} }
    paths: { detect: { trigger: { timer: { rate: 10Hz } }, output: [obstacles], max_latency: 40ms } }
  brake:
    concurrency: { exclusive: [] }
    pub: { cmd: {} }
    paths: { brake: { trigger: { timer: { rate: 20Hz } }, output: [cmd], max_latency: 20ms } }
topics:
  /scan: { type: std_msgs/msg/Header, pub: [lidar/scan] }
  /obstacles: { type: std_msgs/msg/Header, pub: [detect/obstacles] }
  /cmd: { type: std_msgs/msg/Header, pub: [brake/cmd] }
"#;
        const BOX: &str = r#"<launch>
  <node pkg="p" exec="lidar" name="lidar"/>
  <node_container pkg="rclcpp_components" exec="component_container" name="box" namespace="/">
    <composable_node pkg="p" plugin="p::Detect" name="detect"/>
    <composable_node pkg="p" plugin="p::Brake" name="brake"/>
  </node_container>
</launch>"#;
        let plan = PLAN.to_string()
            + "  box: { sched_class: SCHED_FIFO, priority: 20, core: 2, budget: 8ms }\n";
        let q = quiet();
        let q: Vec<&str> = q.iter().map(String::as_str).collect();
        let without = ranked_plan(&plan);
        let with = run_in(BOX, CONCURRENT, &plan, &q, false, false);
        for node in ["/detect", "/brake"] {
            assert_eq!(kind(&with, node), kind(&without, node), "{node}");
            assert_eq!(ms(&with, node), ms(&without, node), "{node}");
        }
        let said: Vec<Diagnostic> = with
            .diagnostics()
            .into_iter()
            .filter(|d| d.rule_id == "concurrency-exceeds-executor")
            .collect();
        assert_eq!(said.len(), 2, "{said:?}");
        assert!(
            said.iter()
                .all(|d| d.severity == Severity::Info && d.message.contains("/box"))
        );
        assert!(
            without
                .diagnostics()
                .iter()
                .all(|d| d.rule_id != "concurrency-exceeds-executor")
        );
        // The control: a multi-threaded container is a pool.
        let mt = BOX.replace("\"component_container\"", "\"component_container_mt\"");
        let pool = run_in(&mt, CONCURRENT, &plan, &q, false, false);
        assert!(
            missing(&pool, "/brake")
                .iter()
                .any(|m| m.contains("executor_handoff") || m.contains("hand-off")),
            "{:?}",
            missing(&pool, "/brake")
        );
        assert!(pool.loose_concurrency.is_empty());
    }

    /// #234's survey, run by hand (`--ignored --nocapture`): random systems
    /// with a ranked container (play_launch's `RankedExecutor`) of two to
    /// four composables, each a timer or released by a message of a plain
    /// node or of an earlier composable, a peer node above, beside or below
    /// the container on its CPU, and timers that can be set late or not.
    /// Prints, for every composable's path, what keeps it from a proof,
    /// counted by reason.
    #[test]
    #[ignore]
    fn survey_what_keeps_a_ranked_callback_unproved() {
        let mut r = ros_launch_rt_engine::simulate::Random::new(234);
        let mut counts: BTreeMap<String, usize> = BTreeMap::new();
        let mut systems = 0;
        let exe = real_checker("survey_what_keeps_a_ranked_callback_unproved");
        let q = quiet();
        let host: Vec<&str> = q.iter().map(String::as_str).collect();
        for _ in 0..400 {
            let n = 2 + r.below(3) as usize;
            let mut launch = String::from(
                "<launch>\n  <node pkg=\"p\" exec=\"src\" name=\"src\"/>\n  <node pkg=\"p\" exec=\"peer\" name=\"peer\"/>\n  <node_container pkg=\"rclcpp_components\" exec=\"component_container\" name=\"box\" namespace=\"/\">\n",
            );
            let mut contract = String::from(
                "nodes:\n  src:\n    pub: { s: {} }\n    paths: { tick: { trigger: { timer: { rate: 50Hz } }, output: [s], max_latency: 20ms } }\n  peer:\n    pub: { p: {} }\n    paths: { tick: { trigger: { timer: { rate: 100Hz } }, output: [p], max_latency: 10ms } }\n",
            );
            let mut topics = vec![("s".to_string(), "src/s".to_string(), Vec::<String>::new())];
            topics.push(("p".into(), "peer/p".into(), vec![]));
            let late = r.below(3) == 0;
            let mut plan = String::from(
                "target: posix\npriority_assignment: manual\nresources: { rt_priority_band: { min: 1, max: 40 } }\noverrides:\n",
            );
            for i in 0..n {
                launch +=
                    &format!("    <composable_node pkg=\"p\" plugin=\"p::C{i}\" name=\"c{i}\"/>\n");
                // A timer, or a message of src, of peer or of an earlier one.
                let pick = r.below(4 + i as u64);
                let trigger = match pick {
                    0 | 1 => format!(
                        "{{ timer: {{ rate: {}Hz }} }}",
                        [10, 20, 50][r.below(3) as usize]
                    ),
                    2 => {
                        topics[0].2.push(format!("c{i}/s"));
                        "{ input: [s] }".to_string()
                    }
                    3 => {
                        topics[1].2.push(format!("c{i}/p"));
                        "{ input: [p] }".to_string()
                    }
                    k => {
                        let j = (k - 4) as usize;
                        topics[2 + j].2.push(format!("c{i}/o{j}"));
                        format!("{{ input: [o{j}] }}")
                    }
                };
                let input = match pick {
                    2 => "    sub: { s: { link: local } }\n".to_string(),
                    3 => "    sub: { p: { link: local } }\n".to_string(),
                    k if k >= 4 => format!("    sub: {{ o{}: {{ link: local }} }}\n", k - 4),
                    _ => String::new(),
                };
                contract += &format!(
                    "  c{i}:\n{input}    pub: {{ o{i}: {{}} }}\n    paths: {{ run: {{ trigger: {trigger}, output: [o{i}], max_latency: 100ms }} }}\n"
                );
                topics.push((format!("o{i}"), format!("c{i}/o{i}"), vec![]));
                plan += &format!(
                    "  c{i}: {{ budget: {}us, sleep_setup: {} }}\n",
                    500 + 500 * r.below(4),
                    if late { "100us" } else { "0us" }
                );
            }
            launch += "  </node_container>\n</launch>\n";
            contract += "links:\n  local: { max_transport: 100us }\ntopics:\n";
            for (t, p, subs) in &topics {
                let subs = if subs.is_empty() {
                    String::new()
                } else {
                    format!(", sub: [{}]", subs.join(", "))
                };
                contract += &format!("  /{t}: {{ type: std_msgs/msg/Header, pub: [{p}]{subs} }}\n");
            }
            let peer = [30, 20, 10][r.below(3) as usize];
            let src_cpu = [2, 3][r.below(2) as usize];
            plan += &format!(
                "  box: {{ sched_class: SCHED_FIFO, priority: 20, core: 2, sleep_setup: {} }}\n  peer: {{ sched_class: SCHED_FIFO, priority: {peer}, core: 2, budget: 500us, sleep_setup: 0us }}\n  src: {{ sched_class: SCHED_FIFO, priority: 35, core: {src_cpu}, budget: 1ms, sleep_setup: 0us }}\n",
                if late { "100us" } else { "0us" }
            );
            let mut out = run_in(&launch, &contract, &plan, &host, false, false);
            if let Some(exe) = &exe {
                out.check_with_lean(&Checker::Found(exe.clone()));
                assert!(out.lean_rejected.is_empty(), "{:?}", out.lean_rejected);
            }
            systems += 1;
            for i in 0..n {
                let node = format!("/c{i}");
                let Some(p) = out.paths.iter().find(|p| p.node == node) else {
                    *counts.entry("no path".into()).or_default() += 1;
                    continue;
                };
                let key = match &p.kind {
                    Kind::Proved { .. } if p.restated.is_some() => {
                        "proved by the restated system".to_string()
                    }
                    Kind::Proved { .. } => "proved".to_string(),
                    Kind::Bounded { .. } if p.restated.is_some() => {
                        "bounded: certified by the restated system at more".into()
                    }
                    Kind::NotBounded => format!("not bounded: {:?}", p.outcome)
                        .chars()
                        .take(120)
                        .collect(),
                    Kind::Bounded { why, .. } => {
                        let why = why.as_str();
                        if why.contains("set late") {
                            "bounded: a timer can be set late (sleep_setup)".into()
                        } else if why.contains("released by a message")
                            || why.contains("is released when")
                        {
                            match &out.restated[..] {
                                [r] => match &r.system {
                                    Err(e) => format!("bounded: not restated, {e}"),
                                    Ok(_) if out.joint.iter().any(|(_, j)| j == "holds") => {
                                        "bounded: not certified in the restated system".into()
                                    }
                                    Ok(_) => "bounded: the restated system is not shown".into(),
                                },
                                _ => "bounded: released by a message, in no system".to_string(),
                            }
                        } else if why.contains("standard analysis") {
                            "bounded: a pool's work".into()
                        } else {
                            format!("bounded: {}", why.chars().take(80).collect::<String>())
                        }
                    }
                };
                *counts.entry(key).or_default() += 1;
            }
        }
        let total: usize = counts.values().sum();
        eprintln!("survey: {systems} systems, {total} composable paths");
        let mut sorted: Vec<_> = counts.into_iter().collect();
        sorted.sort_by_key(|e| std::cmp::Reverse(e.1));
        for (k, v) in sorted {
            eprintln!("{v:>5}  {k}");
        }
    }

    /// Realization map R8: composables that play_launch's container runs by
    /// rank. brake comes first and waits for a detect that is running.
    #[test]
    fn composables_run_by_rank_are_proved() {
        let plan = PLAN.to_string()
            + "  box: { sched_class: SCHED_FIFO, priority: 20, core: 2, budget: 8ms }\n";
        // #49: with brake in a process of its own, the box forks and runs
        // play_launch's isolated manager, whose executor does not run by
        // rank: detect, a thread there, is not proved by rank.
        let forked = ranked_plan_with(
            &plan,
            crate::ros::composable_processes::ComposableProcesses::Only(std::sync::Arc::new(
                |n: &str| n == "/brake",
            )),
        );
        assert_ne!(kind(&forked, "/detect"), Kind::Proved { row: "R8" });

        let mut r = ranked_plan(&plan);
        for node in ["/detect", "/brake"] {
            assert_eq!(kind(&r, node), Kind::Proved { row: "R8" }, "{node}");
        }
        assert_eq!(kind(&r, "/lidar"), Kind::Proved { row: "R1" });
        assert_eq!(ms(&r, "/brake"), Some(13.0), "itself 3, lidar 2, detect 8");
        let names = &r.cases[0].1;
        assert_eq!(names.len(), 3, "{names:?}");

        // #234: at lidar's priority, lidar's one callback is stated ranked
        // ahead of the box's, since its executor yields before each look.
        let tie_plan = plan.replace(
            "box: { sched_class: SCHED_FIFO, priority: 20",
            "box: { sched_class: SCHED_FIFO, priority: 30",
        );
        let mut tied = ranked_plan(&tie_plan);
        for node in ["/lidar", "/detect", "/brake"] {
            assert!(
                matches!(kind(&tied, node), Kind::Proved { .. }),
                "{node}: {:?}",
                kind(&tied, node)
            );
        }
        assert!(tied.premises.contains(RANKED_TIE_PREMISE));
        assert!(
            !r.premises.contains(RANKED_TIE_PREMISE),
            "no tie, no premise"
        );
        // #661: each bound of the tied CPU rests on it; none without a tie.
        assert!(tied.paths.iter().all(|p| p.rests_on_ties));
        assert!(r.paths.iter().all(|p| !p.rests_on_ties));
        let tasks = &tied.cases[0].0.facts.tasks;
        let names = tied.cases[0].1.clone();
        let rank_of = |n: &str| tasks[names.iter().position(|x| x.starts_with(n)).unwrap()].rank;
        assert_eq!(rank_of("/lidar"), 0);
        assert!(rank_of("/detect") >= 1 && rank_of("/brake") >= 1);
        // Under SCHED_RR a slice can end mid-callback: not stated (R3).
        let rr = ranked_plan(
            &tie_plan
                .replace(
                    "box: { sched_class: SCHED_FIFO",
                    "box: { sched_class: SCHED_RR",
                )
                .replace(
                    "lidar: { sched_class: SCHED_FIFO",
                    "lidar: { sched_class: SCHED_RR",
                ),
        );
        assert!(
            matches!(kind(&rr, "/brake"), Kind::Bounded { row: "R3", .. }),
            "{:?}",
            kind(&rr, "/brake")
        );

        let Some(exe) = real_checker("composables_run_by_rank_are_proved") else {
            return;
        };
        r.check_with_lean(&Checker::Found(exe.clone()));
        assert!(r.lean_rejected.is_empty(), "{:?}", r.lean_rejected);
        assert!(r.paths.iter().all(|p| p.lean));
        // The tie: accepted, and refused one nanosecond lower.
        let short = tied.clone();
        tied.check_with_lean(&Checker::Found(exe.clone()));
        assert!(tied.lean_rejected.is_empty(), "{:?}", tied.lean_rejected);
        assert!(tied.paths.iter().all(|p| p.lean));
        let at = names.iter().position(|n| n.starts_with("/brake")).unwrap();
        let mut short = short;
        let claim = short.cases[0]
            .0
            .claims
            .iter_mut()
            .find(|c| ix(c.task) == at)
            .unwrap();
        claim.r -= 1;
        short.check_with_lean(&Checker::Found(exe));
        assert!(
            !short.lean_rejected.is_empty(),
            "one nanosecond lower is refused"
        );
        eprintln!(
            "lean-ranked-plan: {}",
            r.lean.as_deref().unwrap_or_default()
        );
    }

    /// Two threads that both run by rank at one priority take turns, which
    /// no rank order states. Since ros-contract #232 the case states every
    /// callback of that priority at one rank, which covers the turns, so each
    /// is proved; each still counts its less urgent callback once, which rests
    /// on the yield (#658), and the premise is named.
    #[test]
    fn two_ranked_threads_at_one_priority_are_proved_at_one_rank() {
        const TWO: &str = r#"<launch>
  <node_container pkg="rclcpp_components" exec="component_container" name="one" namespace="/">
    <composable_node pkg="p" plugin="p::A" name="a"/>
    <composable_node pkg="p" plugin="p::B" name="b"/>
  </node_container>
  <node_container pkg="rclcpp_components" exec="component_container" name="two" namespace="/">
    <composable_node pkg="p" plugin="p::C" name="c"/>
    <composable_node pkg="p" plugin="p::D" name="d"/>
  </node_container>
</launch>"#;
        let mut contract = String::from("nodes:\n");
        for (n, hz) in [("a", 50), ("b", 20), ("c", 50), ("d", 20)] {
            contract += &format!(
                "  {n}:\n    pub: {{ {n}o: {{}} }}\n    paths: {{ run: {{ trigger: {{ timer: {{ rate: {hz}Hz }} }}, output: [{n}o], max_latency: 50ms }} }}\n"
            );
        }
        contract += "topics:\n";
        for n in ["a", "b", "c", "d"] {
            contract += &format!("  /{n}o: {{ type: std_msgs/msg/Header, pub: [{n}/{n}o] }}\n");
        }
        let plan = "target: posix
priority_assignment: manual
resources: { rt_priority_band: { min: 10, max: 40 } }
overrides:
  one: { sched_class: SCHED_FIFO, priority: 20, core: 2 }
  two: { sched_class: SCHED_FIFO, priority: 20, core: 2 }
  a: { budget: 1ms }
  b: { budget: 2ms }
  c: { budget: 1ms }
  d: { budget: 2ms }
";
        let q = quiet();
        let q: Vec<&str> = q.iter().map(String::as_str).collect();
        let r = run_in(TWO, &contract, plan, &q, false, false);
        for n in ["/a", "/b", "/c", "/d"] {
            assert!(
                matches!(kind(&r, n), Kind::Proved { .. }),
                "{n}: {:?}",
                kind(&r, n)
            );
        }
        assert!(r.premises.contains(RANKED_TIE_PREMISE));
    }

    /// #658: a thread that runs by rank beside a thread of its priority that
    /// runs several callbacks in rclcpp's order. Since ros-contract #232 the
    /// case states the two at one rank, the rclcpp thread's callbacks waiting
    /// a pass, so the bound is proved; it still counts the ranked thread's
    /// less urgent callback once, which holds only because its executor
    /// yields: the premise is named. The same container under SCHED_DEADLINE
    /// gets no bound from the ranked window, and no premise.
    #[test]
    fn an_analysed_ranked_bound_beside_an_equal_names_the_yield() {
        const BESIDE: &str = r#"<launch>
  <node_container pkg="rclcpp_components" exec="component_container" name="one" namespace="/">
    <composable_node pkg="p" plugin="p::A" name="a"/>
    <composable_node pkg="p" plugin="p::B" name="b"/>
  </node_container>
  <node pkg="p" exec="c" name="c"/>
</launch>"#;
        let mut contract = String::from("nodes:\n");
        for (n, hz) in [("a", 50), ("b", 20)] {
            contract += &format!(
                "  {n}:\n    pub: {{ {n}o: {{}} }}\n    paths: {{ run: {{ trigger: {{ timer: {{ rate: {hz}Hz }} }}, output: [{n}o], max_latency: 50ms }} }}\n"
            );
        }
        contract += "  c:\n    pub: { co: {}, cp: {} }\n    paths:\n      fast: { trigger: { timer: { rate: 50Hz } }, output: [co], max_latency: 50ms }\n      slow: { trigger: { timer: { rate: 20Hz } }, output: [cp], max_latency: 50ms }\n";
        contract += "topics:\n";
        for (t, p) in [
            ("ao", "a/ao"),
            ("bo", "b/bo"),
            ("co", "c/co"),
            ("cp", "c/cp"),
        ] {
            contract += &format!("  /{t}: {{ type: std_msgs/msg/Header, pub: [{p}] }}\n");
        }
        let plan = |one: &str| {
            format!(
                "target: posix
priority_assignment: manual
resources: {{ rt_priority_band: {{ min: 10, max: 40 }} }}
overrides:
  one: {one}
  c: {{ sched_class: SCHED_FIFO, priority: 20, core: 2, budget: 1ms }}
  a: {{ budget: 1ms }}
  b: {{ budget: 2ms }}
"
            )
        };
        let q = quiet();
        let q: Vec<&str> = q.iter().map(String::as_str).collect();
        let fifo = run_in(
            BESIDE,
            &contract,
            &plan("{ sched_class: SCHED_FIFO, priority: 20, core: 2 }"),
            &q,
            false,
            false,
        );
        for n in ["/a", "/b"] {
            assert!(
                matches!(kind(&fifo, n), Kind::Proved { .. }),
                "{n}: {:?}",
                kind(&fifo, n)
            );
        }
        assert!(fifo.premises.contains(RANKED_TIE_PREMISE));

        let reserved = run_in(
            BESIDE,
            &contract,
            &plan("{ sched_class: SCHED_DEADLINE, budget: 3ms }"),
            &q,
            false,
            false,
        );
        for n in ["/a", "/b"] {
            assert!(
                !matches!(
                    kind(&reserved, n),
                    Kind::Proved { .. } | Kind::Bounded { .. }
                ),
                "{n}: {:?}",
                kind(&reserved, n)
            );
        }
        assert!(!reserved.premises.contains(RANKED_TIE_PREMISE));
    }

    /// #234: detect and brake are released by messages, on lidar's CPU.
    /// The certificate states all three, the two with unproved releases
    /// (format 5). lidar, a timer above both, is proved; detect and brake are
    /// bounded, and Lean judges their arithmetic in a twin case with the
    /// releases given.
    #[test]
    fn the_lean_checker_judges_a_cpu_with_messages() {
        let mut r = on_quiet(CONTRACT, PLAN);
        assert_eq!(kind(&r, "/lidar"), Kind::Proved { row: "R1" });
        for node in ["/detect", "/brake"] {
            match kind(&r, node) {
                Kind::Bounded { row: "R1", why } => {
                    assert!(why.contains("is released by a message"), "{node}: {why}")
                }
                k => panic!("{node}: {k:?}"),
            }
        }
        // One system (format 6, #234): the CPU's case states both messages'
        // releases as streams, from lidar and from detect, and claims all
        // three; the twin claims the two with the releases given.
        assert_eq!(r.systems.len(), 1, "{}", r.certificates().unwrap());
        let (system, names) = &r.systems[0];
        assert_eq!(system.format, 6);
        assert_eq!(names[0].len(), 3, "the callbacks; the host's loads follow");
        let proof = &system.cases[0];
        assert_eq!(proof.format, 5);
        assert_eq!(
            proof
                .facts
                .tasks
                .iter()
                .filter(|t| t.releases == Some(certificate::Releases::Stream))
                .count(),
            2
        );
        let claimed: Vec<&str> = proof
            .claims
            .iter()
            .map(|c| names[0][ix(c.task)].as_str())
            .collect();
        // detect's bound is shorter run by run than a window states, so it
        // has no claim (`Message::Unstated`).
        assert_eq!(claimed, ["/brake/obstacles", "/lidar/sample"]);
        let sender = |s: &certificate::Stream| names[0][ix(s.producer.task)].as_str();
        let senders: Vec<&str> = system.streams.iter().map(sender).collect();
        assert_eq!(senders, ["/detect/scan", "/lidar/sample"]);
        assert!(
            system
                .streams
                .iter()
                .all(|s| (s.best, s.dmin, s.dmax) == (0, 0, 1_000_000))
        );
        assert_eq!(r.cases.len(), 1, "{}", r.certificates().unwrap());
        assert!(r.cases[0].0.id.ends_with("-given"));
        assert!(
            r.cases[0]
                .0
                .facts
                .tasks
                .iter()
                .all(|t| t.releases.is_none())
        );
        assert!(!r.render().contains("accepted the arithmetic"));
        let Some(exe) = real_checker("the_lean_checker_judges_a_cpu_with_messages") else {
            return;
        };
        r.check_with_lean(&Checker::Found(exe.clone()));
        assert!(r.lean_rejected.is_empty(), "{:?}", r.lean_rejected);
        assert!(r.paths.iter().any(|p| p.lean));
        for p in &r.paths {
            if p.node == "/lidar" {
                assert!(p.lean && matches!(p.kind, Kind::Proved { .. }), "{p:?}");
                continue;
            }
            assert_eq!(p.lean, p.message == Some(Message::Claimed), "{p:?}");
            assert!(
                p.describe().starts_with("Analysed: bounded, not proved"),
                "{p:?}"
            );
        }
        assert!(r.render().contains("accepted the arithmetic"));
        // Restated (#206) the streams hold together, at more than the bounds
        // reported, which count each message with what sends it: neither is
        // proved, and the certified figure is named.
        for (node, at) in [("/detect", 16_000_000), ("/brake", 8_000_000)] {
            let p = r.paths.iter().find(|p| p.node == node).unwrap();
            assert_eq!(p.restated, Some(at), "{p:?}");
            assert!(
                p.describe()
                    .contains(&format!("certified {}.000 ms for it", at / 1_000_000)),
                "{}",
                p.describe()
            );
        }
        // brake is more urgent than detect, which sends its messages: that
        // stream never holds, and detect's claim reads brake's releases, so
        // neither is proved. lidar's stream to detect holds, and what it
        // takes on trust is named.
        assert_eq!(r.streams_assumed.len(), 1, "{:?}", r.streams_assumed);
        assert!(
            r.render().contains(
                "ASSUMED: the messages of /lidar/sample reach /detect/scan within 0 ms to 1 ms"
            ),
            "{}",
            r.render()
        );
        eprintln!("lean-plan: {}", r.lean.as_deref().unwrap_or_default());

        // A claim too low is refused here too, and is an error.
        let mut r = on_quiet(CONTRACT, PLAN);
        for claim in r
            .cases
            .iter_mut()
            .map(|c| &mut c.0)
            .chain(r.systems.iter_mut().flat_map(|s| &mut s.0.cases))
            .flat_map(|c| &mut c.claims)
        {
            claim.r = 1;
        }
        r.check_with_lean(&Checker::Found(exe));
        assert!(!r.lean_rejected.is_empty());
        assert!(r.paths.iter().all(|p| !p.lean));
    }

    /// ros-contract #206, format 13: lidar's timer feeds detect on its own
    /// level and core. The system is written as format 13, and lidar, the
    /// stream's producer, is claimed at its window there as the hop's
    /// premise, though its reported bound is the shorter run-by-run one. The
    /// joint check is not shown: detect's stated jitter rests on lidar's
    /// run-by-run response, below its window, so the hop fails. Restated from
    /// its own claims the system does hold jointly, and detect is proved there
    /// at the bound reported; lidar and brake are certified at more than
    /// theirs, so each stays bounded, naming the figure. No bound changes.
    #[test]
    fn a_timer_feeding_its_own_level_is_judged_jointly() {
        let one = PLAN
            .replace(
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 2,",
                "detect: { sched_class: SCHED_FIFO, priority: 30, core: 2,",
            )
            .replace(
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 2,",
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 4,",
            );
        let mut r = on_quiet(CONTRACT, &one);
        let before: Vec<Kind> = ["/lidar", "/detect", "/brake"]
            .iter()
            .map(|n| kind(&r, n))
            .collect();
        let bounds: Vec<Outcome> = r.paths.iter().map(|p| p.outcome.clone()).collect();
        let (system, names) = &r.systems[0];
        let lidar = names[0].iter().position(|n| n == "/lidar/sample").unwrap();
        assert!(
            system.streams.iter().any(|s| s.producer
                == certificate::End {
                    case: 0,
                    task: at(lidar)
                }),
            "lidar produces detect's stream"
        );
        assert!(
            system.cases[0].claims.iter().any(|c| ix(c.task) == lidar),
            "the producer's window is claimed in the system line"
        );
        let certs = r.certificates().unwrap();
        assert!(certs.contains("\"format\":13"), "{certs}");
        // The chain stop's route enters by lidar's stream, so its copy is
        // format 18.
        assert!(
            certs.contains("\"format\":18,\"id\":\"system-routes\""),
            "{certs}"
        );
        let Some(exe) = real_checker("a_timer_feeding_its_own_level_is_judged_jointly") else {
            return;
        };
        r.check_with_lean(&Checker::Found(exe.clone()));
        assert!(r.lean_rejected.is_empty(), "{:?}", r.lean_rejected);
        let verdict = |id: &str, j: &str| (id.to_string(), j.to_string());
        assert_eq!(
            r.joint,
            [
                verdict("system", "not_shown"),
                verdict("system-joint", "holds")
            ]
        );
        let text = r.render();
        assert!(
            text.contains("were not shown to hold jointly (not_shown)")
                && text.contains("hold jointly (ros-contract format 13): 1 path(s) are proved"),
            "{text}"
        );
        assert_eq!(kind(&r, "/lidar"), before[0]);
        assert_eq!(kind(&r, "/detect"), Kind::Proved { row: "R2" });
        assert_eq!(kind(&r, "/brake"), before[2]);
        let at = |n: &str| r.paths.iter().find(|p| p.node == n).unwrap();
        assert!(at("/detect").lean);
        assert_eq!(at("/detect").restated, Some(10_000_000));
        assert!(
            at("/detect")
                .describe()
                .contains("in its system restated from its own claims"),
            "{}",
            at("/detect").describe()
        );
        assert_eq!(at("/lidar").restated, Some(10_000_000));
        assert_eq!(at("/brake").restated, Some(6_000_000));
        for (p, was) in r.paths.iter().zip(&bounds) {
            assert_eq!(&p.outcome, was, "no bound changes");
        }

        // Controls, each of which leaves detect bounded: a reported bound one
        // nanosecond under the certified one, a restated system whose hop
        // fails by one nanosecond, and none at all, which says why.
        let twin = |change: &dyn Fn(&mut Responses)| {
            let mut r = on_quiet(CONTRACT, &one);
            change(&mut r);
            r.check_with_lean(&Checker::Found(exe.clone()));
            assert_eq!(kind(&r, "/detect"), before[1]);
            assert!(r.lean_rejected.is_empty(), "{:?}", r.lean_rejected);
            r
        };
        let short = twin(&|r| *r.before_wake.get_mut("/detect/scan").unwrap() -= 1);
        let p = short.paths.iter().find(|p| p.node == "/detect").unwrap();
        assert_eq!(p.restated, Some(10_000_000));
        let late = twin(&|r| {
            let s = r.restated[0].system.as_mut().unwrap();
            s.system.streams.iter_mut().for_each(|s| s.dmax += 1);
        });
        assert_eq!(late.joint[1], verdict("system-joint", "not_shown"));
        assert!(late.paths.iter().all(|p| p.restated.is_none()));
        assert!(
            late.render().contains("no path is proved by them"),
            "{}",
            late.render()
        );
        let none = twin(&|r| {
            let cycle = joint::Refusal::Cycle(vec![certificate::End {
                case: 0,
                task: certificate::at(lidar),
            }]);
            r.restated[0].system = Err(refusal_why(&cycle, &r.restated[0].names));
        });
        assert!(
            none.render().contains(
                "The streams of system cannot be restated from its own claims: /lidar/sample"
            ),
            "{}",
            none.render()
        );
    }

    /// #649: what enters a route beside what #675 and #616 added. The
    /// entry stream is that of the chain input, whatever else the route has:
    /// - Into a callback two publishers of /scan release, one task each, the
    ///   route starts at the task its own publisher releases, not always at
    ///   the first.
    /// - On a route that crosses a cache further on (format 19), the
    ///   delivery into its first task is counted beside the sampled hop.
    #[test]
    fn a_route_enters_a_fan_in_and_a_sampled_route_by_its_input_s_stream() {
        let apart = PLAN
            .replace("priority: 20, core: 2,", "priority: 20, core: 3,")
            .replace("priority: 25, core: 2,", "priority: 25, core: 4,");
        let name = |names: &[Vec<String>], e: certificate::End| {
            certificate::split_base(&names[ix(e.case)][ix(e.task)]).to_string()
        };
        let fan_in = CONTRACT
            .replace("pub: { scan: {} }", "pub: { scan: {}, twin: {} }")
            .replace(
                "output: [scan], max_latency: 5ms }",
                "output: [scan], max_latency: 5ms }\n      \
                 again: { trigger: { timer: { rate: 20Hz } }, output: [twin], max_latency: 5ms }",
            )
            .replace("pub: [lidar/scan]", "pub: [lidar/scan, lidar/twin]")
            .replace(
                "output: [/cmd], max_latency: 60ms",
                "output: [/obstacles], max_latency: 60ms",
            );
        let sampled = CONTRACT
            .replace(
                "trigger: { input: [obstacles] }, output: [cmd]",
                "trigger: { timer: { rate: 200Hz } }, reads: [obstacles], output: [cmd]",
            )
            .replace(
                "sub: { obstacles: { link: local } }",
                "sub: { obstacles: { link: local, sampled: true } }",
            );
        for (contract, hops) in [(&fan_in, false), (&sampled, true)] {
            let mut r = on_quiet(contract, &apart);
            let stop = r.chains.iter().find(|c| c.name == "stop").unwrap();
            assert_eq!(r.routes.len(), 1, "{:?} {:?}", stop.lean, stop.missing);
            assert_eq!(r.routes[0].entry, None);
            let (system, names) = &r.systems[r.routes[0].system];
            let route = system.route_list()[0].clone();
            let entry = &system.streams[ix(route.entry.expect("an entry stream"))];
            let by = format!("/lidar/{}", stop.walk[0].path.as_deref().unwrap());
            assert_eq!(name(names, entry.producer), by);
            assert_eq!(name(names, entry.consumer), "/detect/scan");
            assert_eq!(entry.consumer, route.start);
            assert_eq!(route.hops.is_some(), hops);
            assert_eq!(route.bound, 60_000_000);
            let walked = match &route.hops {
                Some(h) => certificate::hops_total(system, route.start, h).unwrap(),
                None => system.route_total(route.start, &route.streams).unwrap(),
            };
            assert_eq!(r.routes[0].total, walked + entry.dmax);
            if !hops {
                // Each publisher's own task, named on the walk in turn.
                let starts: Vec<certificate::End> = ["sample", "again"]
                    .iter()
                    .map(|path| {
                        let mut chain = stop.clone();
                        chain.walk[0].path = Some(path.to_string());
                        let mut systems = r.systems.clone();
                        for (s, _) in &mut systems {
                            s.routes = None;
                        }
                        let (s, ..) =
                            route_of(&chain, None, &r.paths, &r.cluster_callbacks, &mut systems)
                                .unwrap();
                        let (system, names) = &systems[s];
                        let route = &system.route_list()[0];
                        let entry = &system.streams[ix(route.entry.unwrap())];
                        assert_eq!(name(names, entry.producer), format!("/lidar/{path}"));
                        assert_eq!(entry.consumer, route.start);
                        route.start
                    })
                    .collect();
                assert_ne!(starts[0], starts[1]);
            }
            let Some(exe) =
                real_checker("a_route_enters_a_fan_in_and_a_sampled_route_by_its_input_s_stream")
            else {
                return;
            };
            r.check_with_lean(&Checker::Found(exe));
            let stop = r.chains.iter().find(|c| c.name == "stop").unwrap();
            assert!(
                matches!(&stop.lean, Some(RouteVerdict::Certified { total, entry: None, lossless, .. })
                    if *total == r.routes[0].total
                        && lossless[0] == format!("{by} to /detect/scan")),
                "{hops}: {:?} {:?}",
                stop.lean,
                r.lean_rejected
            );
        }
    }

    /// `CONTRACT` with this `qos:` on detect's subscription.
    fn scan_qos(contract: &str, qos: &str) -> String {
        let to = format!("sub: {{ scan: {{ link: local, qos: {qos} }} }}");
        let c = contract.replace("sub: { scan: { link: local } }", &to);
        assert_ne!(c, contract);
        c
    }

    /// `PLAN` with each node on a CPU of its own, so that each has a case.
    fn a_cpu_each() -> String {
        PLAN.replace("priority: 20, core: 2,", "priority: 20, core: 3,")
            .replace("priority: 25, core: 2,", "priority: 25, core: 4,")
    }

    /// The `queue-depth` warnings, as (path, message).
    fn queue_warnings(r: &Responses) -> Vec<(String, String)> {
        r.diagnostics()
            .into_iter()
            .filter(|d| d.rule_id == "queue-depth")
            .map(|d| (d.path, d.message))
            .collect()
    }

    /// #674: a queue holds what can wait in it at a depth of exactly the
    /// arrivals over the response window, and not at one less, which the
    /// warning says with both numbers. Counted with the jitter the
    /// certificate states at the queue: lidar's own, its response and the
    /// link. Without it one message would seem to be enough.
    #[test]
    fn a_queue_holds_exactly_the_arrivals_of_its_response_window() {
        let plan = a_cpu_each();
        let late = CONTRACT.replace(
            "timer: { rate: 50Hz }",
            "timer: { rate: 50Hz, jitter: 12ms }",
        );
        assert_ne!(late, CONTRACT);
        let all = |_: &str, _: u64| true;
        let at = |qos: &str| {
            let r = on_quiet(&scan_qos(&late, qos), &plan);
            (r.queue_of("/detect/scan", &all), queue_warnings(&r))
        };
        let (held, warned) = at("{ history: keep_last, depth: 2 }");
        assert_eq!(held, QueueDepth::Holds { most: 2, depth: 2 });
        assert_eq!(warned, []);
        let (short, warned) = at("{ depth: 1 }");
        assert_eq!(short, QueueDepth::Short { most: 2, depth: 1 });
        let [(path, message)] = &warned[..] else {
            panic!("{warned:?}")
        };
        assert_eq!(path, "nodes./detect.sub.scan.qos.depth");
        assert!(
            message.contains("up to 2 messages can wait at once in the queue of /detect/scan")
                && message.contains("keeps 1")
                && message.contains("A depth of 2 holds them"),
            "{message}"
        );
        // Without the jitter one place is enough, so the count above is the
        // jitter's.
        let r = on_quiet(&scan_qos(CONTRACT, "{ depth: 1 }"), &plan);
        assert_eq!(
            r.queue_of("/detect/scan", &all),
            QueueDepth::Holds { most: 1, depth: 1 }
        );
        assert_eq!(queue_warnings(&r), []);
    }

    /// #674: every publisher's messages share the queue, each counted over
    /// its own release; and a burst its arrival curve states is counted.
    #[test]
    fn a_queue_is_counted_over_every_publisher_and_burst() {
        let plan = a_cpu_each();
        let all = |_: &str, _: u64| true;
        let two = CONTRACT
            .replace("pub: { scan: {} }", "pub: { scan: {}, twin: {} }")
            .replace(
                "output: [scan], max_latency: 5ms }",
                "output: [scan], max_latency: 5ms }\n      \
                 again: { trigger: { timer: { rate: 20Hz } }, output: [twin], max_latency: 5ms }",
            )
            .replace("pub: [lidar/scan]", "pub: [lidar/scan, lidar/twin]");
        let r = on_quiet(&scan_qos(CONTRACT, "{ depth: 1 }"), &plan);
        assert_eq!(r.waiting("/detect/scan", None), Ok(1));
        // detect takes 16 ms with a message of each waiting. In that window
        // and 5 ms of jitter (lidar's two callbacks and the link), two of
        // the 50 Hz messages arrive and one of the 20 Hz.
        for (depth, warned) in [(3, 0), (2, 1)] {
            let r = on_quiet(&scan_qos(&two, &format!("{{ depth: {depth} }}")), &plan);
            assert_eq!(r.waiting("/detect/scan", None), Ok(3));
            assert_eq!(queue_warnings(&r).len(), warned);
        }
        // A burst into the chain's first queue. Its route is not written: the
        // burst makes brake's run-by-run bound shorter than the window a
        // certificate states (#359), so this is asked without the checker.
        let first = CONTRACT.replace(
            "sub: { scan: { link: local } }",
            "sub: { scan: { link: local, arrival_curve: { rate: 50Hz, burst: 2 }, qos: { depth: 1 } } }",
        );
        assert_eq!(
            on_quiet(&first, &plan).queue_of("/detect/scan", &all),
            QueueDepth::Short { most: 2, depth: 1 }
        );
        // The topic's depth, which the subscription takes over.
        let burst = CONTRACT
            .replace(
                "sub: { obstacles: { link: local } }",
                "sub: { obstacles: { link: local, arrival_curve: { rate: 50Hz, burst: 3 } } }",
            )
            .replace(
                "/obstacles: { type: std_msgs/msg/Header,",
                "/obstacles: { type: std_msgs/msg/Header, qos: { depth: 2 },",
            );
        let r = on_quiet(&burst, &plan);
        assert_eq!(
            r.queue_of("/brake/obstacles", &all),
            QueueDepth::Short { most: 3, depth: 2 }
        );
        // The warning names the key the depth was read from.
        let warned = queue_warnings(&r);
        assert_eq!(warned.len(), 1, "{warned:?}");
        assert_eq!(warned[0].0, "topics./obstacles.qos.depth");
    }

    /// #674: what is not known is never a depth. No depth stated names the
    /// one that would do; `keep_all` and `system_default` say why; a bound
    /// the checker did not accept counts nothing; and the wake-up before a
    /// run is time a message waits too.
    #[test]
    fn a_queue_with_an_unknown_fact_is_not_shown_to_hold() {
        let plan = a_cpu_each();
        let all = |_: &str, _: u64| true;
        let r = on_quiet(CONTRACT, &plan);
        let unstated = r.queue_of("/detect/scan", &all);
        assert!(
            matches!(&unstated, QueueDepth::Unknown { most: Some(1), why } if why.contains("no depth")),
            "{unstated:?}"
        );
        assert!(
            unstated
                .words()
                .contains("a `keep_last` depth of 1 would hold them")
        );
        for (qos, says) in [
            ("{ history: keep_all, depth: 10 }", "keep_all"),
            ("{ history: system_default, depth: 10 }", "system_default"),
        ] {
            let r = on_quiet(&scan_qos(CONTRACT, qos), &plan);
            let q = r.queue_of("/detect/scan", &all);
            assert!(
                matches!(&q, QueueDepth::Unknown { why, .. } if why.contains(says)),
                "{q:?}"
            );
            assert_eq!(queue_warnings(&r), []);
        }
        let mut r = on_quiet(&scan_qos(CONTRACT, "{ depth: 10 }"), &plan);
        let q = r.queue_of("/detect/scan", &|_, _| false);
        assert!(
            matches!(&q, QueueDepth::Unknown { most: None, why } if why.contains("not certified")),
            "{q:?}"
        );
        assert!(r.waiting("/detect/nothing", None).is_err());
        assert_eq!(r.waiting("/detect/scan", None), Ok(1));
        r.wake = 20_000_000;
        assert_eq!(r.waiting("/detect/scan", None), Ok(2));
    }

    /// #674: the count against a queue run message by message: releases
    /// anywhere their period and jitter allow, each taken no later than its
    /// bound. It is never passed, and reached where all are as late as allowed.
    #[test]
    fn no_queue_holds_more_than_is_counted() {
        let mut state = 7u64;
        let mut below = |n: u64| {
            state = state
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1);
            (state >> 33) % n
        };
        let mut reached = 0;
        for round in 0..3000 {
            let streams: Vec<(Arrival, Ns)> = (0..1 + below(3))
                .map(|_| {
                    let (period, jitter) = (1 + below(20), below(40));
                    (Arrival { period, jitter }, 1 + below(40))
                })
                .collect();
            let most = most_waiting(&streams).unwrap();
            let dense = round % 2 == 0;
            // Waiting over [arrived, taken).
            let mut waits = Vec::new();
            for (a, r) in &streams {
                for k in 0..40 {
                    // As late as allowed until the jitter is used up, then on
                    // time: the densest the stream can be.
                    let nominal = k * a.period;
                    let (from, stay) = if dense {
                        (nominal.max(a.jitter), *r)
                    } else {
                        (nominal + below(a.jitter + 1), 1 + below(*r))
                    };
                    // All streams' bursts at one instant.
                    let from = from + 100 - if dense { a.jitter } else { 0 };
                    waits.push((from, from + stay));
                }
            }
            let peak = waits
                .iter()
                .map(|(t, _)| waits.iter().filter(|(a, d)| a <= t && t < d).count())
                .max()
                .unwrap() as u64;
            assert!(peak <= most, "{peak} > {most}: {streams:?}");
            reached += u64::from(peak == most);
        }
        assert!(reached > 300, "{reached}");
        let none = Arrival {
            period: 0,
            jitter: 0,
        };
        assert_eq!(most_waiting(&[(none, 1)]), None);
    }

    /// #674: a certified route says of each queue on it whether it holds what
    /// can wait there, that this is not the checker's word, and what stays
    /// assumed. A cache is not counted.
    #[test]
    fn a_certified_route_says_whether_its_queues_hold() {
        let plan = a_cpu_each();
        let Some(exe) = real_checker("a_certified_route_says_whether_its_queues_hold") else {
            return;
        };
        let checked = |contract: &str| {
            let mut r = on_quiet(contract, &plan);
            r.check_with_lean(&Checker::Found(exe.clone()));
            let stop = r.chains.iter().find(|c| c.name == "stop").unwrap();
            let Some(RouteVerdict::Certified { queues, .. }) = &stop.lean else {
                panic!("{:?} {:?}", stop.lean, r.lean_rejected)
            };
            (queues.clone(), r.render())
        };
        let (queues, table) = checked(&scan_qos(CONTRACT, "{ depth: 5 }"));
        assert_eq!(
            queues[0],
            (
                "/detect/scan".to_string(),
                QueueDepth::Holds { most: 1, depth: 5 }
            )
        );
        assert!(
            matches!(&queues[1..], [(q, QueueDepth::Unknown { most: Some(1), .. })] if q == "/brake/obstacles"),
            "{queues:?}"
        );
        assert!(
            table.contains("queue of /detect/scan: holds every message that can wait in it")
                && table.contains("queue of /brake/obstacles: NOT shown to hold them")
                && table.contains("not by ros-contract's checker")
                && table.contains("no message on it is lost"),
            "{table}"
        );
        // A curve hop's, whose burst can wait at once.
        let burst = CONTRACT.replace(
            "sub: { obstacles: { link: local } }",
            "sub: { obstacles: { link: local, arrival_curve: { rate: 50Hz, burst: 2 } } }",
        );
        let (queues, _) = checked(&burst);
        assert!(
            matches!(&queues[1..], [(q, QueueDepth::Unknown { most: Some(2), .. })] if q == "/brake/obstacles"),
            "{queues:?}"
        );
        let sampled = CONTRACT
            .replace(
                "trigger: { input: [obstacles] }, output: [cmd]",
                "trigger: { timer: { rate: 200Hz } }, reads: [obstacles], output: [cmd]",
            )
            .replace(
                "sub: { obstacles: { link: local } }",
                "sub: { obstacles: { link: local, sampled: true, qos: { depth: 1 } } }",
            );
        let (queues, _) = checked(&sampled);
        assert!(
            queues.iter().any(|(q, d)| q == "/brake/obstacles"
                && matches!(d, QueueDepth::Unknown { most: None, why } if why.contains("cache"))),
            "{queues:?}"
        );
    }

    /// A hop into a callback released by its own arrival curve (a
    /// subscription several publishers may feed) is a format 22 curve hop
    /// (#679): charged the producer's `R` and the link, then the consumer's
    /// `R`, with no wait; certified with the curve's three assumptions.
    #[test]
    fn a_hop_into_an_arrival_curve_is_written_as_format_22() {
        let contract = CONTRACT.replace(
            "    sub: { obstacles: { link: local } }",
            "    sub: { obstacles: { link: local, arrival_curve: { rate: 50Hz, burst: 2 } } }",
        );
        assert_ne!(contract, CONTRACT);
        let fresh = || on_quiet(&contract, PLAN);
        let r = fresh();
        let stop = r.chains.iter().find(|c| c.name == "stop").unwrap();
        assert!(stop.shape.is_ok(), "{:?} {:?}", stop.shape, stop.missing);
        assert_eq!(r.routes.len(), 1, "{:?}", stop.lean);
        let (system, names) = &r.systems[0];
        let route = &system.route_list()[0];
        let name = |e: certificate::End| names[ix(e.case)][ix(e.task)].as_str();
        assert_eq!(name(route.start), "/detect/scan");
        let Some([certificate::Hop::Curve(k)]) = route.hops.as_deref() else {
            panic!("{route:?}")
        };
        let curve = &system.curve_streams.as_ref().unwrap()[ix(*k)];
        assert_eq!(name(curve.producer), "/detect/scan");
        assert_eq!(name(curve.consumer), "/brake/obstacles");
        assert_eq!(curve.dmax, 1_000_000);
        assert_eq!(
            certificate::hops_total(system, route.start, route.hops.as_deref().unwrap()),
            Ok(r.routes[0].total - 1_000_000)
        );
        // The chain's input enters by lidar's stream (format 18's entry,
        // which 22 carries), whose delivery the total above leaves out.
        let entry = &system.streams[ix(route.entry.expect("an entry stream"))];
        assert_eq!(name(entry.producer), "/lidar/sample");
        assert_eq!((entry.consumer, entry.dmax), (route.start, 1_000_000));
        assert_eq!((route.bound, r.routes[0].entry), (60_000_000, None));
        // Only the routes copy is format 22; the joint line states no curve.
        let lines = r.certificates().unwrap();
        assert!(
            lines
                .lines()
                .any(|l| l.contains("\"format\":22") && l.contains("curve_streams"))
        );
        assert!(
            !lines
                .lines()
                .any(|l| l.contains("\"format\":13") && l.contains("curve_streams"))
        );
        let Some(exe) = real_checker("a_hop_into_an_arrival_curve_is_written_as_format_22") else {
            return;
        };
        let mut r = fresh();
        r.check_with_lean(&Checker::Found(exe.clone()));
        let stop = r.chains.iter().find(|c| c.name == "stop").unwrap();
        assert!(
            matches!(&stop.lean, Some(RouteVerdict::Certified { total, entry: None, lossless, curves, .. })
                if *total == r.routes[0].total
                    && lossless[0] == "/lidar/sample to /detect/scan"
                    && lossless.iter().any(|l| l.contains("none coalesced"))
                    && curves == &[("/detect/scan".to_string(), "/brake/obstacles".to_string())]),
            "{:?} {:?}",
            stop.lean,
            r.lean_rejected
        );
        let table = r.render();
        assert!(
            table.contains(
                "ASSUMED: /brake/obstacles's stated releases count /detect/scan's messages with \
                 every other publisher's"
            ) && table.contains("ASSUMED: /detect/scan's first job that reads the change sends"),
            "{table}"
        );
        // Twin: the curve stream from a task that is not the one before it;
        // the engine's walk and the checker both refuse it.
        let mut twin = fresh();
        let (system, _) = &mut twin.systems[0];
        let curve = &mut system.curve_streams.as_mut().unwrap()[0];
        curve.producer = curve.consumer;
        let s = &twin.systems[0].0;
        let route = &s.route_list()[0];
        assert!(
            certificate::hops_total(s, route.start, route.hops.as_deref().unwrap())
                .is_err_and(|e| e.contains("not from the task before it"))
        );
        twin.check_with_lean(&Checker::Found(exe));
        let stop = twin.chains.iter().find(|c| c.name == "stop").unwrap();
        assert!(
            matches!(&stop.lean, Some(RouteVerdict::Unknown(w)) if w.contains("curve_not_from")),
            "{:?}",
            stop.lean
        );
    }

    /// #615: detect's scan is stored as well as triggering it, for a timer of
    /// the same node that is not on the chain. The chain's route is the one
    /// its twin with a plain subscription has: entered by lidar's stream,
    /// whose delivery is counted once.
    #[test]
    fn a_stored_input_that_triggers_is_a_triggered_hop() {
        let apart = PLAN
            .replace("priority: 20, core: 2,", "priority: 20, core: 3,")
            .replace(
                "core: 3, budget: 8ms",
                "core: 3, budgets: { detect: 3ms, lost: 1ms }",
            )
            .replace("priority: 25, core: 2,", "priority: 25, core: 4,");
        let with = |sampled: &str, reads: &str, deviation: &str| {
            CONTRACT
                .replace(
                    "sub: { scan: { link: local } }\n    pub: { obstacles: {} }",
                    &format!(
                        "sub: {{ scan: {{ link: local{sampled} }} }}\n    pub: {{ obstacles: {{}}, \
                         lost: {{}} }}"
                    ),
                )
                .replace(
                    "output: [obstacles], max_latency: 12ms }",
                    &format!(
                        "output: [obstacles], max_latency: 12ms }}\n      lost: {{ trigger: {{ \
                         timer: {{ rate: 50Hz }} }}{reads}, output: [lost], max_latency: 12ms }}"
                    ),
                )
                .replace("event_chains:\n", &format!("{deviation}event_chains:\n"))
                + "  /lost: { type: std_msgs/msg/Header, pub: [detect/lost] }\n"
        };
        let plain = with("", "", "");
        let stored = with(
            ", sampled: true",
            ", reads: [scan]",
            "deviations:\n  - { rule: sampled-triggering, at: nodes.detect.sub.scan.sampled, \
             reason: test }\n",
        );
        let routes: Vec<_> = [&plain, &stored]
            .map(|contract| {
                let mut r = on_quiet(contract, &apart);
                let stop = r.chains.iter().find(|c| c.name == "stop").unwrap();
                assert_eq!(r.routes.len(), 1, "{:?} {:?}", stop.lean, stop.missing);
                assert_eq!(r.routes[0].entry, None);
                let total_ms = stop.total_ms;
                let (system, _) = &r.systems[r.routes[0].system];
                let route = system.route_list()[0].clone();
                assert!(route.entry.is_some());
                let total = r.routes[0].total;
                if let Some(exe) = real_checker("a_stored_input_that_triggers_is_a_triggered_hop") {
                    r.check_with_lean(&Checker::Found(exe));
                    let stop = r.chains.iter().find(|c| c.name == "stop").unwrap();
                    assert!(
                        matches!(&stop.lean, Some(RouteVerdict::Certified { total: t, entry: None, .. })
                            if *t == total),
                        "{:?} {:?}",
                        stop.lean,
                        r.lean_rejected
                    );
                }
                (route, total, total_ms)
            })
            .into();
        assert_eq!(routes[0], routes[1]);
    }

    /// #616, format 20: lidar dies. detect records each scan and its 200 Hz
    /// timer, watch, notices 100 ms with none and tells brake, so the
    /// hazard's reaction starts at a silence. Written from watch, over the
    /// stream into brake, and bounded by the ftti less the settle.
    fn silent() -> (String, String) {
        let contract = CONTRACT
            .replace(
                "    sub: { scan: { link: local } }\n    pub: { obstacles: {} }\n    paths:\n      \
                 detect: { trigger: { input: [scan] }, output: [obstacles], max_latency: 12ms }",
                "    sub: { scan: { link: local, sampled: true, max_outage: 100ms, fault_reaction: \
                 { on: [omission], reaction: watch, within: 20ms } } }\n    \
                 pub: { obstacles: {} }\n    paths:\n      detect: { trigger: { input: [scan] }, \
                 output: [obstacles], max_latency: 12ms }\n      watch: { trigger: { timer: { \
                 rate: 200Hz } }, reads: [scan], output: [obstacles], max_latency: 12ms, \
                 in_mode: { scan: lost } }",
            )
            .replace(
                "output: [cmd], max_latency: 15ms }",
                "output: [cmd], max_latency: 15ms, safe_state: { emits: cmd, settle: 200ms } }",
            )
            .replace(
                "event_chains:\n",
                "deviations:\n  - { rule: sampled-triggering, at: nodes.detect.sub.scan.sampled, \
                 reason: test }\nhazards:\n  blind: { monitors: [/scan], on: omission, ftti: \
                 500ms, reaction: stop }\nevent_chains:\n",
            );
        assert_eq!(contract.matches("in_mode").count(), 1);
        assert_eq!(contract.matches("settle").count(), 1);
        let plan =
            PLAN.replace(
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 2, budget: 8ms }",
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 3, budgets: { detect: \
                 3ms, watch: 1ms } }",
            )
            .replace(
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 2,",
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 4,",
            ) + "realization:\n  nodes:\n    detect:\n      fault_reaction: { scan: { mechanism: \
               application } }\nmeasured:\n  posix:\n    clock:\n      granularity: { max: 7us, \
               source: measured, n: 1, run: test }\n";
        (contract, plan)
    }

    #[test]
    fn a_reaction_to_a_silence_is_written_as_format_20() {
        let (contract, plan) = silent();
        let fresh = || on_quiet(&contract, &plan);
        let r = fresh();
        let [s] = r.silences.as_slice() else {
            panic!("{:?}", r.silences)
        };
        let start = s.start.as_ref().unwrap();
        assert_eq!((start.topic.as_str(), start.bound_ms), ("/scan", 300.0));
        // The chain's own route, from a scan, is not written: watch sends
        // nothing while scans arrive.
        let chain = &r.chains[s.chain.unwrap()];
        assert_eq!(chain.lean, Some(RouteVerdict::AtSilence("blind".into())));
        assert!(
            route_words(chain.lean.as_ref().unwrap())
                .contains("starts at a silence: judged under hazard blind")
        );
        let [rc] = r.routes.as_slice() else {
            panic!("{:?} {:?}", r.routes, s.lean)
        };
        assert_eq!((rc.silence, rc.entry), (Some(0), None));
        let (system, names) = &r.systems[rc.system];
        let name = |e: certificate::End| names[ix(e.case)][ix(e.task)].as_str();
        let route = &system.route_list()[rc.route];
        assert_eq!(name(route.start), "/detect/watch");
        assert_eq!((route.bound, route.entry), (300_000_000, None));
        // #680: a stated drift is off the 300 ms, which are in real time.
        let drifted = on_quiet(&contract, &format!("{plan}{DRIFT}"));
        let to = &drifted.systems[drifted.routes[0].system].0.route_list()[drifted.routes[0].route];
        assert_eq!(to.bound, 270_000_000);
        let silence = route.silence.as_ref().unwrap();
        let into = &system.streams[ix(silence.stream)];
        assert_eq!(name(into.producer), "/lidar/sample");
        assert_eq!(certificate::split_base(name(into.consumer)), "/detect/scan");
        // Each term of the charge, by hand: the link, the recording
        // callback's response, the timeout, the clock's granularity, and the
        // watchdog's tick and jitter; then its own walk.
        let lag = system.claimed(into.consumer).unwrap();
        assert!(lag >= 3_000_000, "{lag}");
        let watch = &system.cases[ix(route.start.case)].facts.tasks[ix(route.start.task)];
        let hops = route.hops.as_deref().unwrap();
        let walked = certificate::hops_total(system, route.start, hops).unwrap();
        assert_eq!(
            rc.total,
            1_000_000 + lag + 100_000_000 + 7_000 + 5_000_000 + watch.jitter + walked
        );
        assert_eq!(s.terms.iter().map(|t| t.1).sum::<Ns>(), rc.total);
        // Only the routes copy is format 20.
        let lines = r.certificates().unwrap();
        assert_eq!(
            lines
                .lines()
                .filter(|l| l.contains("\"format\":20") && l.contains("\"silence\""))
                .count(),
            1,
            "{lines}"
        );
        assert_eq!(lines.matches("\"silence\"").count(), 1);
        let Some(exe) = real_checker("a_reaction_to_a_silence_is_written_as_format_20") else {
            return;
        };
        let total = rc.total;
        let checked = |edit: &dyn Fn(&mut Responses)| {
            let mut r = fresh();
            edit(&mut r);
            r.check_with_lean(&Checker::Found(exe.clone()));
            r
        };
        let route_in = |r: &mut Responses, f: &dyn Fn(&mut certificate::Route)| {
            f(&mut r.systems[0].0.routes.as_mut().unwrap()[0])
        };
        // Certified at the exact total, which the checker sums itself.
        let r = checked(&|r| route_in(r, &|x| x.bound = total));
        assert!(
            matches!(&r.silences[0].lean, Some(RouteVerdict::Certified { total: t, proved: true, clocks, .. })
                if *t == total && clocks == &["/detect/watch"]),
            "{:?} {:?}",
            r.silences[0].lean,
            r.lean_rejected
        );
        let table = r.render();
        for said in [
            "hazard blind, level stop, from the last /scan",
            "is published again in the run",
            "ASSUMED: /detect/watch's first report of the run is sent",
            "within 300 ms, the time the hazard leaves before the settle; every time is in the \
             host's clock",
            "route: starts at a silence: judged under hazard blind",
        ] {
            assert!(table.contains(said), "{said}\n{table}");
        }
        assert!(
            r.diagnostics()
                .iter()
                .all(|d| !d.path.starts_with("hazards."))
        );
        // And over its bound one nanosecond lower.
        let r = checked(&|r| route_in(r, &|x| x.bound = total - 1));
        assert_eq!(r.silences[0].lean, Some(RouteVerdict::Exceeds { total }));
        assert!(
            r.diagnostics()
                .iter()
                .any(|d| d.path == "hazards.blind" && d.message.contains("is not certified"))
        );
        // Each term reaches the checker: with any one of them left out of the
        // case, its sum is not the one written, which is an error.
        let silence_in = |r: &mut Responses, f: &dyn Fn(&mut certificate::Silence)| {
            route_in(r, &|x| f(x.silence.as_mut().unwrap()))
        };
        type Edit<'a> = (&'a str, Box<dyn Fn(&mut Responses) + 'a>);
        let dropped: [Edit; 5] = [
            ("link", Box::new(|r| r.systems[0].0.streams[0].dmax = 0)),
            ("timeout", Box::new(|r| silence_in(r, &|s| s.timeout = 0))),
            (
                "granularity",
                Box::new(|r| silence_in(r, &|s| s.clock.granularity = 0)),
            ),
            ("drift", Box::new(|r| silence_in(r, &|s| s.clock.drift = 1))),
            (
                "tick",
                Box::new(|r| {
                    let (c, t) = (ix(route.start.case), ix(route.start.task));
                    r.systems[0].0.cases[c].facts.tasks[t].timer =
                        Some(certificate::Timer { max_gap: 0 });
                }),
            ),
        ];
        for (what, edit) in &dropped {
            let r = checked(edit.as_ref());
            assert!(
                matches!(&r.silences[0].lean, Some(RouteVerdict::Unknown(w)) if w.contains("total differs")),
                "{what}: {:?}",
                r.silences[0].lean
            );
        }
        // The credit lag: refused where the recording callback is not
        // bounded at what is claimed for it.
        let r = checked(&|r| {
            let system = &mut r.systems[0].0;
            let to = system.streams[0].consumer;
            let case = &mut system.cases[ix(to.case)];
            case.claims
                .iter_mut()
                .find(|c| c.task == to.task)
                .unwrap()
                .r = 1;
        });
        assert!(
            matches!(&r.silences[0].lean, Some(RouteVerdict::Unknown(w)) if w.contains("did not bound /detect/scan")),
            "{:?}",
            r.silences[0].lean
        );
    }

    /// #715: a level's route says its bound through the switch is the steady
    /// one, since nothing is shed or changed there; once a shed set is stated
    /// for the level, it says the switch is not analysed instead.
    #[test]
    fn a_levels_route_says_nothing_changes_at_the_switch() {
        let (contract, plan) = silent();
        let mut r = on_quiet(&contract, &plan);
        let level = r.silences[0].level.clone();
        let steady = format!(
            "nothing is shed or changed at the switch into '{level}' in this run's plan, so its \
             bound is the steady one"
        );
        assert!(r.render().contains(&steady), "{}", r.render());
        r.shed_levels.insert(level.clone());
        let text = r.render();
        assert!(!text.contains(&steady), "{text}");
        assert!(
            text.contains(&format!("a shed set is stated for '{level}'")),
            "{text}"
        );
    }

    /// Each fact a silence start needs, missing or other than format 20
    /// carries: no route is written and the reason names it, never a number.
    #[test]
    fn a_silence_with_a_fact_missing_is_not_written() {
        let (contract, plan) = silent();
        let why = |c: &str, p: &str| {
            assert!(c != contract || p != plan, "the edit changed nothing");
            let r = on_quiet(c, p);
            let s = r.silences.first().expect("the hazard has a row").clone();
            // Nor is the chain's own route, which still never happens.
            assert!(r.routes.is_empty(), "{:?}", r.routes);
            match (s.start, s.lean) {
                (Err(w), _) | (_, Some(RouteVerdict::NotWritten(w))) => w,
                other => panic!("{other:?}"),
            }
        };
        let clock = plan.split("measured:").next().unwrap();
        assert!(why(&contract, clock).contains("clock.granularity"));
        let qos = plan.replace("mechanism: application", "mechanism: diagnostics");
        assert!(why(&contract, &qos).contains("not `application`"));
        let two = contract.replace("monitors: [/scan]", "monitors: [/scan, /obstacles]");
        assert!(why(&two, &plan).contains("monitors 2 topics"));
        let again = contract
            .replace("pub: [lidar/scan]", "pub: [lidar/scan, brake/scan]")
            .replace("pub: { cmd: {} }", "pub: { cmd: {}, scan: {} }");
        assert!(why(&again, &plan).contains("2 publishers"));
        // The lidar is not real-time, so nothing bounds when its last scan
        // was sent or recorded.
        let apart = plan.replace(
            "  lidar: { sched_class: SCHED_FIFO, priority: 30, core: 2, budget: 2ms }\n",
            "",
        );
        assert!(why(&contract, &apart).contains("its total is not a bound"));
        // A safe state that says nothing of how long the plant takes.
        let unsettled = contract.replace("emits: cmd, settle: 200ms", "emits: cmd");
        assert!(why(&unsettled, &plan).contains("states no settle time"));
        // A level entered only once the level above it has lasted its dwell:
        // its time starts there, not at the last scan.
        let dwelt = contract.replace(
            "hazards:\n  blind: { monitors: [/scan], on: omission, ftti: 500ms, reaction: stop }",
            "capabilities: { seen: [/scan] }\nmodes:\n  driving: { requires: [seen], \
                 fallback: [held, stopped] }\n  held: { requires: [], reaction: stop, dwell: { \
                 min: 50ms } }\n  stopped: { requires: [], reaction: stop }\nhazards:\n  blind: \
                 { monitors: [/scan], on: omission, ftti: 500ms, leaves: driving }",
        );
        assert!(why(&dwelt, &plan).contains("waits for the dwell of the level above it"));
        // A reaction to a fault that is no silence has no such row.
        let reported = contract.replace("on: omission", "on: loss");
        assert!(on_quiet(&reported, &plan).silences.is_empty());
    }

    /// #616, format 19: detect stores each scan and a 200 Hz timer of the
    /// same node, watch, reads it and tells brake. The chain stop's route is
    /// the scan's writer, lidar, then the cache into watch, then the stream
    /// from watch to brake; the checker charges the cache hop its delivery,
    /// watch's tick gap and jitter. Twin: lidar's period shortened below its
    /// jitter, response and delivery, so it need not write the cache in
    /// order, is refused by the checker (`out_of_order`), not by this file.
    #[test]
    fn a_sampled_hop_is_written_as_format_19() {
        let contract = CONTRACT
            .replace(
                "    sub: { scan: { link: local } }\n    pub: { obstacles: {} }\n    paths:\n      \
                 detect: { trigger: { input: [scan] }, output: [obstacles], max_latency: 12ms }",
                "    sub: { scan: { link: local, sampled: true } }\n    pub: { obstacles: {} }\n    \
                 paths:\n      detect: { trigger: { input: [scan] }, output: [obstacles], \
                 max_latency: 12ms }\n      watch: { trigger: { timer: { rate: 200Hz } }, reads: \
                 [scan], output: [obstacles], max_latency: 12ms }",
            )
            .replace(
                "event_chains:\n",
                "deviations:\n  - { rule: sampled-triggering, at: nodes.detect.sub.scan.sampled, \
                 reason: test }\nevent_chains:\n",
            );
        assert_ne!(contract, CONTRACT);
        let apart = PLAN
            .replace(
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 2,",
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 3,",
            )
            .replace(
                "core: 3, budget: 8ms",
                "core: 3, budgets: { detect: 3ms, watch: 1ms }",
            )
            .replace(
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 2,",
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 4,",
            );
        let fresh = || on_quiet(&contract, &apart);
        let r = fresh();
        let stop = r.chains.iter().find(|c| c.name == "stop").unwrap();
        assert!(stop.shape.is_ok(), "{:?} {:?}", stop.shape, stop.missing,);
        let cs = stop
            .cache_start
            .as_ref()
            .expect("the route reads /scan from a cache");
        assert_eq!((cs.node.as_str(), cs.path.as_str()), ("/lidar", "sample"));
        assert_eq!(r.routes.len(), 1, "{:?}", stop.lean);
        let (system, names) = &r.systems[0];
        let route = &system.route_list()[0];
        let name = |e: certificate::End| names[ix(e.case)][ix(e.task)].as_str();
        assert_eq!(name(route.start), "/lidar/sample");
        let Some([certificate::Hop::Cache(c), certificate::Hop::Stream(k)]) = route.hops.as_deref()
        else {
            panic!("{route:?}")
        };
        let cache = &system.cache_streams.as_ref().unwrap()[ix(*c)];
        assert_eq!(name(cache.producer), "/lidar/sample");
        assert_eq!(name(cache.consumer), "/detect/watch");
        assert_eq!(cache.dmax, 1_000_000);
        assert_eq!(
            certificate::split_base(name(system.streams[ix(*k)].consumer)),
            "/brake/obstacles"
        );
        let reader = &system.cases[ix(cache.consumer.case)].facts.tasks[ix(cache.consumer.task)];
        assert_eq!(reader.timer.map(|t| t.max_gap), Some(5_000_000));
        // The whole bound: the route starts at the writer's release.
        assert_eq!((route.bound, r.routes[0].entry), (60_000_000, None));
        assert_eq!(
            certificate::hops_total(system, route.start, route.hops.as_deref().unwrap()),
            Ok(r.routes[0].total)
        );
        // Only the routes copy is format 19; the joint line states no cache.
        let lines = r.certificates().unwrap();
        assert!(
            lines
                .lines()
                .any(|l| l.contains("\"format\":19") && l.contains("cache_streams"))
        );
        assert!(
            !lines
                .lines()
                .any(|l| l.contains("\"format\":13") && l.contains("cache_streams"))
        );
        let Some(exe) = real_checker("a_sampled_hop_is_written_as_format_19") else {
            return;
        };
        let mut r = fresh();
        r.check_with_lean(&Checker::Found(exe.clone()));
        let stop = r.chains.iter().find(|c| c.name == "stop").unwrap();
        assert!(
            matches!(&stop.lean, Some(RouteVerdict::Certified { total, lossless, clocks, .. })
                if *total == r.routes[0].total
                    && lossless.iter().any(|l| l.contains("its cache /detect/scan"))
                    && clocks == &["/detect/watch"]),
            "{:?} {:?}",
            stop.lean,
            r.lean_rejected
        );
        let table = r.render();
        assert!(
            table.contains("ASSUMED: /detect/watch's clock does not drift and is not slewed"),
            "{table}"
        );
        // #680: not once the target states its drift, which is charged.
        let mut stated = on_quiet(&contract, &clocked(&apart, DRIFT));
        stated.check_with_lean(&Checker::Found(exe.clone()));
        let table = stated.render();
        assert!(
            !table.contains("does not drift and is not slewed"),
            "{table}"
        );
        let limit = |r: &Responses| {
            let to = &r.routes[0];
            r.systems[to.system].0.route_list()[to.route].bound
        };
        assert_eq!((limit(&r), limit(&stated)), (60_000_000, 54_000_000));
        let chain = stated.chains.iter().find(|c| c.name == "stop").unwrap();
        assert!(
            matches!(&chain.lean, Some(RouteVerdict::Certified { .. })),
            "{:?}",
            chain.lean
        );
        // Twin: lidar's period below its jitter, response and delivery.
        let mut twin = fresh();
        let (system, _) = &mut twin.systems[0];
        let writer = system.cache_streams.as_ref().unwrap()[0].producer;
        let r_writer = system.cases[ix(writer.case)]
            .claims
            .iter()
            .find(|c| c.task == writer.task)
            .unwrap()
            .r;
        let t = &mut system.cases[ix(writer.case)].facts.tasks[ix(writer.task)];
        t.period = t.jitter + r_writer + 1_000_000 - 1;
        assert!(
            certificate::hops_total(
                &twin.systems[0].0,
                twin.systems[0].0.route_list()[0].start,
                twin.systems[0].0.route_list()[0].hops.as_deref().unwrap()
            )
            .is_err()
        );
        twin.check_with_lean(&Checker::Found(exe));
        let stop = twin.chains.iter().find(|c| c.name == "stop").unwrap();
        assert!(
            matches!(&stop.lean, Some(RouteVerdict::Unknown(w)) if w.contains("out_of_order")),
            "{:?}",
            stop.lean
        );
    }

    /// #681: lidar, detect and brake each on a CPU of its own, and both
    /// hops read through a cache. Each subscription states an arrival curve,
    /// so no message joins two CPUs and no system has a stream.
    fn caches_alone() -> (String, String) {
        let hop = |c: &str, from: &str, to: &str| {
            let out = c.replace(from, to);
            assert_ne!(out, c, "{from}");
            out
        };
        let c = hop(
            CONTRACT,
            "sub: { scan: { link: local } }",
            "sub: { scan: { link: local, sampled: true, arrival_curve: { rate: 200Hz, burst: 1 } } }",
        );
        let c = hop(
            &c,
            "detect: { trigger: { input: [scan] },",
            "detect: { trigger: { timer: { rate: 200Hz } }, reads: [scan],",
        );
        let c = hop(
            &c,
            "sub: { obstacles: { link: local } }",
            "sub: { obstacles: { link: local, sampled: true, arrival_curve: { rate: 200Hz, \
             burst: 1 } } }",
        );
        let c = hop(
            &c,
            "brake: { trigger: { input: [obstacles] },",
            "brake: { trigger: { timer: { rate: 200Hz } }, reads: [obstacles],",
        );
        let p = hop(
            PLAN,
            "priority: 20, core: 2, budget: 8ms",
            "priority: 20, core: 3, budget: 1ms",
        );
        let p = hop(
            &p,
            "priority: 25, core: 2, budget: 3ms",
            "priority: 25, core: 4, budget: 1ms",
        );
        (c, p)
    }

    /// #681: a route over caches alone is certified though no message joins
    /// its CPUs: their cases are one system with no stream, written for the
    /// route only, and each CPU keeps its own line and answer.
    #[test]
    fn a_route_over_caches_alone_joins_its_cpus() {
        let (c, p) = caches_alone();
        let fresh = || on_quiet(&c, &p);
        let r = fresh();
        let stop = r.chains.iter().find(|c| c.name == "stop").unwrap();
        assert!(stop.lean.is_none(), "{:?}", stop.lean);
        assert_eq!((r.cases.len(), r.systems.len(), r.routes.len()), (3, 1, 1));
        assert!(r.systems[0].0.streams.is_empty());
        // lidar 2 + 1, wait 5 + detect 2 + 1, wait 5 + brake 2.
        assert_eq!(r.routes[0].total, 18_000_000);
        // Three lone cases and the route's copy: no joint line of no stream,
        // and no case counted twice.
        let lines = r.certificates().unwrap();
        assert_eq!(lines.lines().count(), 4, "{lines}");
        assert!(!lines.contains("\"format\":13"), "{lines}");
        assert_eq!(r.all_cases().count(), 3);

        let Some(exe) = real_checker("a_route_over_caches_alone_joins_its_cpus") else {
            return;
        };
        let checked = |mut r: Responses| {
            r.check_with_lean(&Checker::Found(exe.clone()));
            r.chains
                .into_iter()
                .find(|c| c.name == "stop")
                .unwrap()
                .lean
                .unwrap()
        };
        let v = checked(fresh());
        assert!(
            matches!(&v, RouteVerdict::Certified { total: 18_000_000, proved: true, lossless, clocks, .. }
                if lossless.len() == 2 && clocks == &["/detect/detect", "/brake/brake"]),
            "{v:?}"
        );
        // A bound one nanosecond below the total is not certified.
        let mut tight = fresh();
        tight.systems[0].0.routes.as_mut().unwrap()[0].bound = 18_000_000 - 1;
        let v = checked(tight);
        assert!(matches!(v, RouteVerdict::Exceeds { .. }), "{v:?}");
        // Nor is the route where its writer's claim is below its response: the
        // joined case is the CPU's own, checked again there.
        let mut low = fresh();
        let writer = low.systems[0].0.cache_streams.as_ref().unwrap()[0].producer;
        for k in &mut low.systems[0].0.cases[ix(writer.case)].claims {
            k.r -= 1;
        }
        low.routes[0].total -= 1;
        let v = checked(low);
        assert!(
            matches!(&v, RouteVerdict::Unknown(w) if w.contains("did not bound /lidar/sample")),
            "{v:?}"
        );
    }

    /// #681: a plan with no stream writes every route, not only a cached
    /// one. With each subscription released by its own arrival curve, detect
    /// to brake is a curve hop (format 22), and a chain that ends at detect is
    /// a route of one callback (format 7).
    #[test]
    fn a_plan_with_no_stream_writes_curve_and_one_callback_routes() {
        let curve = |c: &str, sub: &str| {
            let from = format!("sub: {{ {sub}: {{ link: local }} }}");
            assert!(c.contains(&from), "{sub}");
            c.replace(
                &from,
                &format!(
                    "sub: {{ {sub}: {{ link: local, arrival_curve: {{ rate: 50Hz, burst: 1 }} }} }}"
                ),
            )
        };
        let curved = curve(&curve(CONTRACT, "scan"), "obstacles");
        let one = curved.replace(
            "input: [/scan] }, output: [/cmd]",
            "input: [/scan] }, output: [/obstacles]",
        );
        assert_ne!(one, curved);
        let (_, plan) = caches_alone();
        // The link into detect is off the bound, and counted beside it. Curve
        // hop: detect 1 + link 1 + brake 1. One callback: detect 1.
        for (what, c, format, hops, total) in [
            ("curve", &curved, 22, 1, 3_000_000),
            ("one callback", &one, 7, 0, 1_000_000),
        ] {
            let r = on_quiet(c, &plan);
            let stop = r.chains.iter().find(|c| c.name == "stop").unwrap();
            assert!(stop.lean.is_none(), "{what}: {:?}", stop.lean);
            let system = &r.systems[0].0;
            assert!(system.streams.is_empty(), "{what}");
            let route = &system.route_list()[0];
            let on = route.hops.as_deref().unwrap_or_default();
            assert!(
                on.len() == hops && on.iter().all(|h| matches!(h, certificate::Hop::Curve(_))),
                "{what}: {on:?}"
            );
            assert_eq!(r.routes[0].total, total, "{what}");
            assert_eq!(system.routes_copy().unwrap().format, format, "{what}");

            let Some(exe) =
                real_checker("a_plan_with_no_stream_writes_curve_and_one_callback_routes")
            else {
                return;
            };
            let at = |bound: Ns| {
                let mut r = r.clone();
                r.systems[0].0.routes.as_mut().unwrap()[0].bound = bound;
                r.check_with_lean(&Checker::Found(exe.clone()));
                assert!(
                    r.lean_rejected.is_empty() || bound < total,
                    "{what}: {:?}",
                    r.lean_rejected
                );
                let stop = r.chains.into_iter().find(|c| c.name == "stop").unwrap();
                stop.lean.unwrap()
            };
            // Exactly the total is certified, one nanosecond less is not.
            let v = at(total);
            assert!(
                matches!(&v, RouteVerdict::Certified { proved: true, curves, .. }
                    if curves.len() == hops),
                "{what}: {v:?}"
            );
            let v = at(total - 1);
            assert!(matches!(v, RouteVerdict::Exceeds { .. }), "{what}: {v:?}");
        }
    }

    /// #681: a cache whose writer has no case on one CPU is refused, and the
    /// refusal says why: the writer is not real-time, runs on a cluster, or
    /// its CPU has no certificate.
    #[test]
    fn a_cache_writer_with_no_case_to_join_is_refused_by_name() {
        let (c, p) = caches_alone();
        let why = |p: &str| {
            let r = on_quiet(&c, p);
            assert!(r.systems.is_empty() && r.routes.is_empty());
            let stop = r.chains.iter().find(|c| c.name == "stop").unwrap();
            match &stop.lean {
                Some(RouteVerdict::NotWritten(w)) => w.clone(),
                v => panic!("{v:?}"),
            }
        };
        let lidar = "  lidar: { sched_class: SCHED_FIFO, priority: 30, core: 2, budget: 2ms }\n";
        assert!(p.contains(lidar));
        assert_eq!(
            why(&p.replace(lidar, "")),
            "the writer of the cache /detect/scan: /lidar is not a real-time node, and a \
             cache's writer is a task"
        );
        assert_eq!(
            why(&p.replace("priority: 30, core: 2", "priority: 30, cpus: [6, 7]")),
            "/lidar/sample runs on the cluster of CPUs 6, 7, which is certified alone (format \
             12), and no format joins a cluster to another CPU's case"
        );
        let w = why(&p.replace("core: 2, budget: 2ms", "core: 2"));
        assert!(
            w.starts_with(
                "/lidar/sample's CPU has no certificate for the route to cross: its response \
                 time needs "
            ) && w.contains("budget"),
            "{w}"
        );
    }

    /// #616: a cache two paths write has no one writer, so the route that
    /// reads it is refused, naming the cache, rather than one writer chosen.
    #[test]
    fn a_cache_two_paths_write_is_refused_by_name() {
        let contract = CONTRACT
            .replace(
                "      sample: { trigger: { timer: { rate: 50Hz } }, output: [scan], max_latency: 5ms }",
                "      sample: { trigger: { timer: { rate: 50Hz } }, output: [scan], max_latency: 5ms }\n      \
                 again: { trigger: { timer: { rate: 20Hz } }, output: [scan], max_latency: 5ms }",
            )
            .replace(
                "    sub: { scan: { link: local } }\n    pub: { obstacles: {} }\n    paths:\n      \
                 detect: { trigger: { input: [scan] }, output: [obstacles], max_latency: 12ms }",
                "    sub: { scan: { link: local, sampled: true } }\n    pub: { obstacles: {} }\n    \
                 paths:\n      watch: { trigger: { timer: { rate: 200Hz } }, reads: [scan], output: \
                 [obstacles], max_latency: 12ms }",
            );
        assert_eq!(contract.matches("again:").count(), 1);
        assert_eq!(contract.matches("watch:").count(), 1);
        let apart = PLAN
            .replace(
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 2, budget: 8ms",
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 3, budget: 1ms",
            )
            .replace(
                "lidar: { sched_class: SCHED_FIFO, priority: 30, core: 2, budget: 2ms",
                "lidar: { sched_class: SCHED_FIFO, priority: 30, core: 2, budgets: { sample: 2ms, \
                 again: 1ms }",
            );
        let r = on_quiet(&contract, &apart);
        let stop = r.chains.iter().find(|c| c.name == "stop").unwrap();
        assert!(
            matches!(&stop.shape, Err(w) if w.contains("the cache /detect/scan is written by 2 writers")
                && w.contains("/lidar/again") && w.contains("/lidar/sample")),
            "{:?}",
            stop.shape
        );
        assert!(r.routes.is_empty());
    }

    /// #616: a second publisher of `/scan` that no declared path names
    /// still writes the cache: the route is refused, naming it, rather than
    /// lidar taken for the one writer; an external publisher likewise.
    #[test]
    fn a_cache_a_path_less_publisher_writes_is_refused_by_name() {
        let sampled = CONTRACT.replace(
            "    sub: { scan: { link: local } }\n    pub: { obstacles: {} }\n    paths:\n      \
             detect: { trigger: { input: [scan] }, output: [obstacles], max_latency: 12ms }",
            "    sub: { scan: { link: local, sampled: true } }\n    pub: { obstacles: {} }\n    \
             paths:\n      watch: { trigger: { timer: { rate: 200Hz } }, reads: [scan], output: \
             [obstacles], max_latency: 12ms }",
        );
        assert_ne!(sampled, CONTRACT);
        let apart = PLAN.replace(
            "detect: { sched_class: SCHED_FIFO, priority: 20, core: 2, budget: 8ms",
            "detect: { sched_class: SCHED_FIFO, priority: 20, core: 3, budget: 1ms",
        );
        // The control: lidar alone writes it, and the shape is accepted.
        let r = on_quiet(&sampled, &apart);
        let stop = r.chains.iter().find(|c| c.name == "stop").unwrap();
        assert!(stop.shape.is_ok(), "{:?}", stop.shape);
        let spare = sampled
            .replace("  brake:\n", "  spare:\n    pub: { scan: {} }\n  brake:\n")
            .replace(
                "pub: [lidar/scan], sub: [detect/scan]",
                "pub: [lidar/scan, spare/scan], sub: [detect/scan]",
            );
        assert_eq!(spare.matches("spare").count(), 2);
        let r = on_quiet(&spare, &apart);
        let stop = r.chains.iter().find(|c| c.name == "stop").unwrap();
        assert!(
            matches!(&stop.shape, Err(w) if w.contains("the cache /detect/scan is written by 2 writers")
                && w.contains("/spare/scan, which no declared path publishes")
                && w.contains("/lidar/sample")),
            "{:?}",
            stop.shape
        );
        assert!(r.routes.is_empty());
        let outside = sampled.replace(
            "  /scan: { type: std_msgs/msg/Header, pub: [lidar/scan], sub: [detect/scan] }",
            "  /scan: { type: std_msgs/msg/Header, pub: [lidar/scan], sub: [detect/scan], \
             external: { side: pub } }",
        );
        assert_ne!(outside, sampled);
        let r = on_quiet(&outside, &apart);
        let stop = r.chains.iter().find(|c| c.name == "stop").unwrap();
        assert!(
            matches!(&stop.shape, Err(w) if w.contains("a publisher outside the launch")),
            "{:?}",
            stop.shape
        );
    }

    /// #234, format 6: detect on a CPU of its own is released by lidar's
    /// messages, brake on a third by detect's. Each stream holds, so both are
    /// proved, and what each takes on trust is named. Each twin is refused:
    /// - a delivery longer than the jitter allows: that stream fails, and so
    ///   does every stream after it;
    /// - a sender the checker does not bound: the same.
    ///
    /// With no proof, nothing is named as assumed.
    #[test]
    fn a_stream_that_holds_proves_what_a_message_releases() {
        let apart = PLAN
            .replace(
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 2,",
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 3,",
            )
            .replace(
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 2,",
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 4,",
            );
        let fresh = || on_quiet(CONTRACT, &apart);
        let r = fresh();
        for node in ["/detect", "/brake"] {
            assert!(
                matches!(&kind(&r, node), Kind::Bounded { why, .. } if why.contains("released by a message")),
                "{node}: {:?}",
                kind(&r, node)
            );
        }
        assert_eq!(r.systems.len(), 1, "{}", r.certificates().unwrap());
        assert_eq!(r.systems[0].0.streams.len(), 2);
        // #372: the chain stop's route is detect, then the stream from detect
        // to brake, bounded by its max_latency. It enters by the stream from
        // lidar, which publishes the chain's input (format 18).
        assert_eq!(r.routes.len(), 1, "{:?}", r.chains);
        let (system, names) = &r.systems[0];
        assert_eq!(system.format, certificate::FORMAT_ENTRY);
        let route = &system.route_list()[0];
        assert_eq!(
            names[ix(route.start.case)][ix(route.start.task)],
            "/detect/scan"
        );
        let [k] = route.streams[..] else {
            panic!("{route:?}")
        };
        assert_eq!(
            names[ix(system.streams[ix(k)].consumer.case)][ix(system.streams[ix(k)].consumer.task)],
            "/brake/obstacles"
        );
        // The chain counts from the publication of /scan, which the checker
        // does too: the whole bound, and nothing of play_launch's to add.
        let entry = &system.streams[ix(route.entry.unwrap())];
        assert_eq!(
            names[ix(entry.producer.case)][ix(entry.producer.task)],
            "/lidar/sample"
        );
        assert_eq!(entry.consumer, route.start);
        assert_eq!(route.bound, 60_000_000);
        assert_eq!(r.routes[0].entry, None);
        assert_eq!(
            system.route_total(route.start, &route.streams),
            Some(r.routes[0].total - 1_000_000)
        );
        assert!(r.certificates().unwrap().contains("\"routes\""));
        let Some(exe) = real_checker("a_stream_that_holds_proves_what_a_message_releases") else {
            return;
        };
        let checked = |mut r: Responses| {
            r.check_with_lean(&Checker::Found(exe.clone()));
            assert!(r.lean_rejected.is_empty() || r.paths.iter().any(|p| !p.lean));
            r
        };
        let r = checked(fresh());
        for node in ["/lidar", "/detect", "/brake"] {
            let p = r.paths.iter().find(|p| p.node == node).unwrap();
            assert!(matches!(p.kind, Kind::Proved { .. }) && p.lean, "{p:?}");
        }
        // Every stream that holds is named, in what `check --explain` prints.
        assert_eq!(r.streams_assumed.len(), 2, "{:?}", r.streams_assumed);
        let table = r.render();
        for a in &r.streams_assumed {
            assert!(table.contains(&format!("ASSUMED: {a}.")), "{table}");
        }
        assert!(
            table.contains("the messages of /lidar/sample reach /detect/scan within 0 ms to 1 ms")
        );
        // The route is certified, and proved, since every hop is.
        let stop = r.chains.iter().find(|c| c.name == "stop").unwrap();
        assert!(
            matches!(&stop.lean, Some(RouteVerdict::Certified { proved: true, total, entry, lossless, legs, .. })
                if legs.is_empty() && *total == r.routes[0].total && entry.is_none()
                    && lossless == &["/lidar/sample to /detect/scan", "/detect/scan to /brake/obstacles"]),
            "{:?}",
            stop.lean
        );
        assert!(
            table.contains("route: certified by ros-contract's checker"),
            "{table}"
        );
        assert!(
            table.contains(
                "no message on it is lost (/lidar/sample to /detect/scan, /detect/scan to \
                 /brake/obstacles)"
            ),
            "{table}"
        );
        assert!(table.contains("1 certified, 0 over their bound"), "{table}");

        // Twin: the bound one nanosecond under the route's total. The checker
        // says it exceeds; the engine's own total still fits, so it is a
        // warning and the chain is not certified.
        let mut tight = fresh();
        let total = tight.routes[0].total;
        tight.systems[0].0.routes.as_mut().unwrap()[0].bound = total - 1;
        let tight = checked(tight);
        assert!(tight.lean_rejected.is_empty(), "{:?}", tight.lean_rejected);
        let stop = tight.chains.iter().find(|c| c.name == "stop").unwrap();
        assert_eq!(stop.lean, Some(RouteVerdict::Exceeds { total }));
        assert!(
            tight
                .diagnostics()
                .iter()
                .any(|d| d.rule_id == "chain-response-time"
                    && d.message.contains("the route is not certified")),
            "{:?}",
            tight.diagnostics()
        );

        // Twin: a route stated against its stream (it starts at brake, whose
        // messages the stream does not carry): an error.
        let mut wrong = fresh();
        let brake = wrong.systems[0].0.streams[ix(k)].consumer;
        wrong.systems[0].0.routes.as_mut().unwrap()[0].start = brake;
        wrong.check_with_lean(&Checker::Found(exe.clone()));
        assert!(
            wrong
                .lean_rejected
                .iter()
                .any(|(at, m)| at == "event_chains.stop" && m.contains("refused")),
            "{:?}",
            wrong.lean_rejected
        );

        // Twin: lidar's messages take longer than detect's jitter allows.
        let mut late = fresh();
        // Both lines state the longer delivery, neither the jitter for it.
        let restated = late.restated[0].system.as_mut().unwrap();
        late.systems[0]
            .0
            .streams
            .iter_mut()
            .chain(&mut restated.system.streams)
            .filter(|s| s.producer.task == 0)
            .for_each(|s| s.dmax += 1_000_000_000);
        let late = checked(late);
        for node in ["/detect", "/brake"] {
            assert!(
                matches!(kind(&late, node), Kind::Bounded { .. }),
                "{node}: {:?}",
                kind(&late, node)
            );
        }
        // detect's releases are not proved, so the checker does not bound it,
        // and the route is not certified; the chain stays bounded.
        let stop = late.chains.iter().find(|c| c.name == "stop").unwrap();
        assert!(
            matches!(&stop.lean, Some(RouteVerdict::Unknown(w)) if w.contains("did not bound") || w.contains("does not hold")),
            "{:?}",
            stop.lean
        );
        assert!(
            late.streams_assumed
                .iter()
                .all(|a| !a.contains("/detect/scan")),
            "{:?}",
            late.streams_assumed
        );

        // Twin: the checker does not bound lidar, the sender.
        let mut unbounded = fresh();
        let names = unbounded.systems[0].1.clone();
        let restated = unbounded.restated[0].system.as_mut().unwrap();
        for (case, names) in unbounded.systems[0]
            .0
            .cases
            .iter_mut()
            .zip(&names)
            .chain(restated.system.cases.iter_mut().zip(&names))
        {
            case.claims.retain(|c| names[ix(c.task)] != "/lidar/sample");
        }
        let unbounded = checked(unbounded);
        for node in ["/detect", "/brake"] {
            assert!(
                matches!(kind(&unbounded, node), Kind::Bounded { .. }),
                "{node}: {:?}",
                kind(&unbounded, node)
            );
        }
        assert!(
            unbounded.streams_assumed.is_empty(),
            "{:?}",
            unbounded.streams_assumed
        );
    }

    /// A chain counts from the publication of its input, and a route from its
    /// first task's take of it, unless it enters by a stream (format 18).
    ///
    /// - A bound under the engine's total (13 ms) and over the route's
    ///   (12 ms) was certified: it is exceeded.
    /// - A publisher with a task in the system has a stream to enter by: the
    ///   checker is given the whole bound and adds the link itself.
    /// - An input taken by its stated `arrival_curve` has none, only its
    ///   link, which is off the bound written, in the total reported, and
    ///   named.
    /// - An input nobody in the scope publishes has no such link: its route
    ///   keeps the chain's whole bound.
    #[test]
    fn a_chain_is_certified_from_its_inputs_publication() {
        let apart = PLAN
            .replace(
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 2,",
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 3,",
            )
            .replace(
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 2,",
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 4,",
            );
        let within = |contract: &str, bound: &str| {
            on_quiet(
                &contract.replace(
                    "output: [/cmd], max_latency: 60ms",
                    &format!("output: [/cmd], max_latency: {bound}"),
                ),
                &apart,
            )
        };
        // detect is released by its curve, so no stream brings it /scan.
        let curve = CONTRACT.replace(
            "sub: { scan: { link: local } }",
            "sub: { scan: { link: local, arrival_curve: { rate: 50Hz, burst: 1 } } }",
        );
        let curved = |bound: &str| within(&curve, bound);
        let outside = CONTRACT
            .replace(
                "    pub: { scan: {} }\n    paths:\n      sample: { trigger: { timer: { rate: 50Hz } }, output: [scan],",
                "    pub: { other: {} }\n    paths:\n      sample: { trigger: { timer: { rate: 50Hz } }, output: [other],",
            )
            .replace(
                "sub: { scan: { link: local } }",
                "sub: { scan: { link: local, arrival_curve: { rate: 50Hz, burst: 1 } } }",
            )
            .replace(
                "  /scan: { type: std_msgs/msg/Header, pub: [lidar/scan], sub: [detect/scan] }\n",
                "  /scan: { type: std_msgs/msg/Header, external: pub, sub: [detect/scan] }\n  \
                 /other: { type: std_msgs/msg/Header, pub: [lidar/other] }\n",
            );
        let stated = |r: &Responses| {
            let [rc] = r.routes[..] else {
                panic!("{:?}", r.chains)
            };
            let bound = r.systems[rc.system].0.route_list()[rc.route].bound;
            (bound, rc.total, rc.entry)
        };
        // The engine's total and the one reported are the same number.
        let r = within(CONTRACT, "12.5ms");
        let stop = r.chains.iter().find(|c| c.name == "stop").unwrap();
        assert_eq!(stated(&r), (12_500_000, 13_000_000, None));
        assert_eq!(up(stop.total_ms), 13_000_000);
        let free = within(&outside, "12.5ms");
        assert_eq!(stated(&free), (12_500_000, 12_000_000, None));
        let r = curved("12.5ms");
        assert_eq!(stated(&r), (11_500_000, 12_000_000, Some(1_000_000)));
        // A link longer than the whole bound leaves nothing, not a wrap.
        assert_eq!(stated(&curved("0.5ms")), (0, 12_000_000, Some(1_000_000)));

        let Some(exe) = real_checker("a_chain_is_certified_from_its_inputs_publication") else {
            return;
        };
        let verdict = |mut r: Responses| {
            r.check_with_lean(&Checker::Found(exe.clone()));
            let stop = r.chains.iter().find(|c| c.name == "stop").unwrap();
            (stop.lean.clone().unwrap(), r.render())
        };
        for bound in ["0.5ms", "12.5ms", "12.999ms"] {
            for r in [within(CONTRACT, bound), curved(bound)] {
                assert_eq!(
                    verdict(r).0,
                    RouteVerdict::Exceeds { total: 13_000_000 },
                    "{bound}"
                );
            }
        }
        // By a stream: the checker counted the link, and says what it takes
        // on trust about it, as of every stream.
        let (at, table) = verdict(within(CONTRACT, "13ms"));
        let RouteVerdict::Certified {
            total: 13_000_000,
            entry: None,
            lossless,
            ..
        } = &at
        else {
            panic!("{at:?}")
        };
        assert_eq!(
            lossless[..],
            [
                "/lidar/sample to /detect/scan",
                "/detect/scan to /brake/obstacles"
            ]
        );
        assert!(!table.contains("the checker does not see"), "{table}");
        let (at, table) = verdict(curved("13ms"));
        // The link play_launch counts ends at a queue too (#674).
        assert!(
            matches!(
                &at,
                RouteVerdict::Certified {
                    total: 13_000_000,
                    entry: Some(_),
                    queues,
                    ..
                } if queues.iter().any(|(q, _)| q == "/detect/scan")
            ),
            "{at:?}"
        );
        assert!(
            table.contains("ASSUMED: /lidar to /detect within 1.000 ms, and not lost"),
            "{table}"
        );
        let (at, table) = verdict(within(&outside, "12.5ms"));
        assert!(
            matches!(
                at,
                RouteVerdict::Certified {
                    total: 12_000_000,
                    entry: None,
                    ..
                }
            ),
            "{at:?}"
        );
        assert!(!table.contains("its input's way"), "{table}");
    }

    /// #372, format 10: the chain `stop` passes through `relay`, which is not
    /// real-time: detect, then a leg through relay stated as the link in,
    /// relay's `max_latency` and the link out (1 + 5 + 1 ms), then brake.
    #[test]
    fn a_chain_through_a_node_with_no_case_is_written_with_a_stated_leg() {
        let launch = LAUNCH.replace(
            "</launch>",
            "  <node pkg=\"p\" exec=\"relay\" name=\"relay\"/>\n</launch>",
        );
        let contract = CONTRACT
            .replace(
                "    sub: { obstacles: { link: local } }\n",
                "    sub: { relayed: { link: local, arrival_curve: { rate: 50Hz, burst: 1 } } }\n",
            )
            .replace(
                "      brake: { trigger: { input: [obstacles] }, output: [cmd], max_latency: 15ms }\n",
                "      brake: { trigger: { input: [relayed] }, output: [cmd], max_latency: 15ms }\n  \
                 relay:\n    sub: { obstacles: { link: local } }\n    pub: { relayed: {} }\n    paths:\n      \
                 relay: { trigger: { input: [obstacles] }, output: [relayed], max_latency: 5ms }\n",
            )
            .replace(
                "  /obstacles: { type: std_msgs/msg/Header, pub: [detect/obstacles], sub: [brake/obstacles] }\n",
                "  /obstacles: { type: std_msgs/msg/Header, pub: [detect/obstacles], sub: [relay/obstacles] }\n  \
                 /relayed: { type: std_msgs/msg/Header, pub: [relay/relayed], sub: [brake/relayed] }\n",
            );
        let apart = PLAN
            .replace(
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 2,",
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 3,",
            )
            .replace(
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 2,",
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 4,",
            );
        let q = quiet();
        let q: Vec<&str> = q.iter().map(String::as_str).collect();
        let fresh = || run(&launch, &contract, &apart, &q, false);
        let r = fresh();
        let stop = r.chains.iter().find(|c| c.name == "stop").unwrap();
        assert_eq!(stop.lean, None, "written: {:?}", stop.lean);
        let [rc] = r.routes[..] else {
            panic!("{:?}", r.routes)
        };
        assert!(rc.legs);
        let (system, names) = &r.systems[rc.system];
        assert_eq!(system.format, certificate::FORMAT_ENTRY);
        let chain = &system.chain_list()[rc.route];
        // #31: the format 13 line and its format 18 copy, through
        // ros-contract's certificate crate (checked in `certificates`).
        let certs = r.certificates().unwrap();
        assert!(
            certs.contains("\"format\":13") && certs.contains("\"format\":18"),
            "{certs}"
        );
        let [
            certificate::Leg::Route(a),
            certificate::Leg::External(certificate::ExternalLeg { from_out, bound }),
            certificate::Leg::Route(b),
        ] = &chain.legs[..]
        else {
            panic!("{chain:?}")
        };
        assert_eq!(names[ix(a.start.case)][ix(a.start.task)], "/detect/scan");
        assert_eq!(names[ix(b.start.case)][ix(b.start.task)], "/brake/relayed");
        assert_eq!((from_out.as_str(), *bound), ("/relay", 7_000_000));
        assert_eq!(chain.bound, 60_000_000);
        let claimed = |e| system.claimed(e).unwrap();
        let entry = system.streams[ix(chain.entry.unwrap())].dmax;
        assert_eq!(entry, 1_000_000);
        assert_eq!(
            rc.total,
            entry + claimed(a.start) + 7_000_000 + claimed(b.start)
        );
        // A chain that ends at relay has no route to end with.
        let to_relay = contract.replace(
            "output: [/cmd], max_latency: 60ms",
            "output: [/relayed], max_latency: 60ms",
        );
        let r2 = run(&launch, &to_relay, &apart, &q, false);
        let stop = r2.chains.iter().find(|c| c.name == "stop").unwrap();
        assert!(
            matches!(&stop.lean, Some(RouteVerdict::NotWritten(w)) if w.contains("ends at /relay")),
            "{:?}",
            stop.lean
        );
        let Some(exe) =
            real_checker("a_chain_through_a_node_with_no_case_is_written_with_a_stated_leg")
        else {
            return;
        };
        // Certified with its stated leg, and never proved.
        let mut r = fresh();
        r.check_with_lean(&Checker::Found(exe.clone()));
        assert!(r.lean_rejected.is_empty(), "{:?}", r.lean_rejected);
        let stop = r.chains.iter().find(|c| c.name == "stop").unwrap();
        assert_eq!(
            stop.lean,
            Some(RouteVerdict::Certified {
                total: rc.total,
                entry: None,
                proved: false,
                lossless: vec!["/lidar/sample to /detect/scan".into()],
                legs: vec!["/relay within 7.000 ms".into()],
                clocks: Vec::new(),
                curves: Vec::new(),
                // What waits behind the stated leg is the leg's own.
                queues: vec![(
                    "/detect/scan".into(),
                    QueueDepth::Unknown {
                        most: Some(1),
                        why: "its contract states no depth (`qos: { depth }`)".into(),
                    },
                )],
            })
        );
        let table = r.render();
        assert!(
            table.contains("route: certified, with stated legs"),
            "{table}"
        );
        let note = r.lean.as_deref().unwrap_or_default();
        assert!(
            note.contains("1 certified")
                && note.contains("each stated leg holds")
                && note.contains("/relay within 7.000 ms"),
            "{note}"
        );
        // Even with every hop proved, a stated leg keeps it unproved.
        let mut r = fresh();
        r.check_with_lean(&Checker::Found(exe.clone()));
        for p in &mut r.paths {
            p.lean = true;
            p.kind = Kind::Proved { row: "R1" };
        }
        let mut a = RouteAnswers::new();
        a.insert(
            (certificate::routes_id("system"), "chain", 0),
            serde_json::json!({"id": "system", "chain": 0, "answer": "certified",
                "total": rc.total, "assumed": {"lossless": [], "legs": [{"from_out": "/relay", "bound": 7_000_000}]}}),
        );
        r.routes = vec![rc];
        r.judge_routes(&a, &Answers::new(), &BTreeMap::new());
        let stop = r.chains.iter().find(|c| c.name == "stop").unwrap();
        assert!(
            matches!(
                stop.lean,
                Some(RouteVerdict::Certified { proved: false, .. })
            ),
            "{:?}",
            stop.lean
        );
        // Its bound one nanosecond under the total: over it.
        let mut r = fresh();
        let k = r.routes[0].route;
        r.systems[0].0.chains.as_mut().unwrap()[k].bound = rc.total - 1;
        r.check_with_lean(&Checker::Found(exe));
        let stop = r.chains.iter().find(|c| c.name == "stop").unwrap();
        assert_eq!(
            stop.lean,
            Some(RouteVerdict::Exceeds {
                total: rc.total + rc.entry.unwrap_or_default()
            })
        );
    }

    /// #572, #34: a callback whose release rests on a starvable one through
    /// two messages is withheld too: detect (starvable, with watch in its
    /// group) releases brake, which releases act. `act` is named before
    /// `brake`, so the closure needs a second pass. act states no budget,
    /// so it is already NOT BOUNDED for that; the starvation is added to
    /// what it lacks.
    #[test]
    fn starvation_reaches_through_two_messages_and_joins_what_is_missing() {
        let launch = LAUNCH.replace(
            "</launch>",
            "  <node pkg=\"p\" exec=\"act\" name=\"act\"/>\n</launch>",
        );
        let contract = CONTRACT
            .replace("  detect:\n", "  detect:\n    concurrency: { exclusive: [[detect, watch]] }\n")
            .replace(
                "      detect: { trigger: { input: [scan] }, output: [obstacles], max_latency: 12ms }\n",
                "      detect: { trigger: { input: [scan] }, output: [obstacles], max_latency: 12ms }\n      \
                 watch: { trigger: { timer: { rate: 200Hz } }, output: [obstacles], max_latency: 1ms }\n",
            )
            .replace(
                "  /cmd: { type: std_msgs/msg/Header, pub: [brake/cmd] }\n",
                "  /cmd: { type: std_msgs/msg/Header, pub: [brake/cmd], sub: [act/cmd] }\n",
            )
            .replace(
                "event_chains:",
                "  act:\n    sub: { cmd: { link: local } }\n    paths:\n      \
                 act: { trigger: { input: [cmd] }, max_latency: 5ms }\nevent_chains:",
            );
        let plan = PLAN
            .replace(
                "priority: 20, core: 2, budget: 8ms",
                "priority: 20, cpus: [2, 3], budgets: { detect: 8ms, watch: 500us }",
            )
            .replace("priority: 30, core: 2,", "priority: 30, core: 1,")
            .replace("priority: 25, core: 2,", "priority: 25, core: 5,")
            + "  act: { sched_class: SCHED_FIFO, priority: 15, core: 6 }\n";
        let q = quiet();
        let mut host: Vec<&str> = q.iter().map(String::as_str).collect();
        host.push("terms:\n  executor_handoff: { longest: 100us, source: test }\n");
        let r = run(&launch, &contract, &plan, &host, false);
        assert_eq!(kind(&r, "/act"), Kind::NotBounded);
        let m = missing(&r, "/act");
        assert!(
            m.iter().any(|w| w.contains("execution time")),
            "its own missing fact stays: {m:?}"
        );
        assert!(
            m.iter()
                .any(|w| w.contains("/detect/scan and /detect/watch share")),
            "the starvation two messages up is added: {m:?}"
        );
    }

    /// #372, #34: what the checker answers of a route, judged. The chain
    /// `stop` (detect, then the stream to brake) on CPUs of their own.
    #[test]
    fn a_route_s_answer_is_judged() {
        let apart = PLAN
            .replace(
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 2,",
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 3,",
            )
            .replace(
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 2,",
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 4,",
            );
        let fresh = || on_quiet(CONTRACT, &apart);
        let answer = |r: &mut Responses, line: serde_json::Value| {
            let mut a = RouteAnswers::new();
            a.insert((certificate::routes_id("system"), "route", 0), line);
            let note = r.judge_routes(&a, &Answers::new(), &BTreeMap::new());
            let stop = r.chains.iter().find(|c| c.name == "stop").unwrap();
            (note, stop.lean.clone())
        };
        let total = fresh().routes[0].total;
        let certified = serde_json::json!({"id": "system-routes", "route": 0, "answer": "certified",
            "total": total, "assumed": {"lossless": [1]}});
        // Certified, not proved: no hop's certificate was checked.
        let mut r = fresh();
        let (note, v) = answer(&mut r, certified.clone());
        assert!(
            matches!(v, Some(RouteVerdict::Certified { proved: false, .. })),
            "{v:?}"
        );
        assert!(note.contains("1 certified, 0 over"), "{note}");
        // Proved only where every hop is proved and accepted, by its own path.
        let hops = |r: &mut Responses, f: &dyn Fn(&mut PathResponse)| {
            for p in r.paths.iter_mut().filter(|p| p.node != "/lidar") {
                p.lean = true;
                p.kind = Kind::Proved { row: "R1" };
                f(p);
            }
        };
        let mut r = fresh();
        hops(&mut r, &|_| {});
        let (_, v) = answer(&mut r, certified.clone());
        assert!(
            matches!(v, Some(RouteVerdict::Certified { proved: true, .. })),
            "{v:?}"
        );
        for (what, f) in [
            (
                "not accepted",
                &(|p: &mut PathResponse| {
                    if p.node == "/detect" {
                        p.lean = false
                    }
                }) as &dyn Fn(&mut PathResponse),
            ),
            ("bounded", &|p: &mut PathResponse| {
                if p.node == "/detect" {
                    p.kind = Kind::Bounded {
                        row: "R1",
                        why: String::new(),
                    }
                }
            }),
        ] {
            let mut r = fresh();
            hops(&mut r, f);
            // Another path of the hop's node, and one of the hop's name on
            // another node, both proved: neither proves the hop.
            let mut other = r.paths.iter().find(|p| p.node == "/brake").unwrap().clone();
            other.path = "other".into();
            other.node = "/detect".into();
            r.paths.push(other.clone());
            other.node = "/zzz".into();
            other.path = "detect".into();
            r.paths.push(other);
            let (_, v) = answer(&mut r, certified.clone());
            assert!(
                matches!(v, Some(RouteVerdict::Certified { proved: false, .. })),
                "{what}: {v:?}"
            );
        }
        // Exceeds at the written total: counted, no error.
        let mut r = fresh();
        let (note, v) = answer(
            &mut r,
            serde_json::json!({"id": "system-routes", "route": 0,
            "answer": "exceeds", "total": total}),
        );
        // Its total counts the link of the chain's input already.
        assert_eq!(v, Some(RouteVerdict::Exceeds { total }));
        assert!(note.contains("0 certified, 1 over"), "{note}");
        assert!(r.lean_rejected.is_empty(), "{:?}", r.lean_rejected);
        // Exceeds where the engine's total is over too: the engine's own
        // warning says it; the checker's figure adds none.
        let mut r = fresh();
        r.chains
            .iter_mut()
            .find(|c| c.name == "stop")
            .unwrap()
            .total_ms = 70.0;
        answer(
            &mut r,
            serde_json::json!({"id": "system-routes", "route": 0,
            "answer": "exceeds", "total": total}),
        );
        let said: Vec<String> = r
            .diagnostics()
            .into_iter()
            .filter(|d| d.rule_id == "chain-response-time" && d.path == "event_chains.stop")
            .map(|d| d.message)
            .collect();
        assert_eq!(said.len(), 1, "{said:?}");
        assert!(!said[0].contains("not certified"), "{said:?}");
        // A total other than the one written: an error.
        let mut r = fresh();
        answer(
            &mut r,
            serde_json::json!({"id": "system-routes", "route": 0,
            "answer": "certified", "total": total + 1}),
        );
        assert!(
            r.lean_rejected
                .iter()
                .any(|(_, m)| m.contains("summed its route")),
            "{:?}",
            r.lean_rejected
        );
        // The stream it enters by does not hold (format 18): not answered,
        // naming that stream, and no error. Any other fault in the entry is
        // play_launch's own, so an error.
        let entry = |why: serde_json::Value| {
            let mut r = fresh();
            let (_, v) = answer(
                &mut r,
                serde_json::json!({"id": "system-routes", "route": 0,
                "answer": {"unknown": {"entry": why}}}),
            );
            let Some(RouteVerdict::Unknown(why)) = v else {
                panic!("{v:?}")
            };
            (why, r.lean_rejected.len())
        };
        let k = fresh().systems[0].0.route_list()[0].entry.unwrap();
        let (why, errors) = entry(serde_json::json!({"not_held": k}));
        assert!(
            why.contains("enters by, /lidar/sample to /detect/scan, does not hold"),
            "{why}"
        );
        assert_eq!(errors, 0);
        let (why, errors) = entry(serde_json::json!({"no_stream": k}));
        assert!(why.contains("refused"), "{why}");
        assert_eq!(errors, 1);
        // An answer format 7 does not give, as a word or an object: an error
        // naming it, not read as exceeds or a refusal.
        for odd in [serde_json::json!("maybe"), serde_json::json!({"odd": 1})] {
            let mut r = fresh();
            let (_, v) = answer(
                &mut r,
                serde_json::json!({"id": "system-routes", "route": 0,
                "answer": odd, "total": total}),
            );
            assert!(matches!(v, Some(RouteVerdict::Unknown(_))), "{v:?}");
            assert!(
                r.lean_rejected
                    .iter()
                    .any(|(_, m)| m.contains("answered its route")),
                "{:?}",
                r.lean_rejected
            );
        }
        // No route at all: nothing to say.
        let mut r = fresh();
        r.routes.clear();
        r.chains.clear();
        assert_eq!(
            r.judge_routes(&RouteAnswers::new(), &Answers::new(), &BTreeMap::new()),
            ""
        );
    }

    /// #372, #34: a hop's callback is found by its own node and path, and a
    /// route crosses the stream from that hop to the next, not another
    /// stream that only ends there.
    #[test]
    fn a_route_takes_its_hops_own_callbacks_and_streams() {
        let apart = PLAN
            .replace(
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 2,",
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 3,",
            )
            .replace(
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 2,",
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 4,",
            );
        let r = on_quiet(CONTRACT, &apart);
        let chain = r.chains.iter().find(|c| c.name == "stop").unwrap().clone();
        let mut systems = r.systems.clone();
        for (s, _) in &mut systems {
            s.routes = None;
        }
        let (_, _, _, total, _) =
            route_of(&chain, None, &r.paths, &r.cluster_callbacks, &mut systems).unwrap();
        assert_eq!(total, r.routes[0].total);
        let want = systems[0].0.route_list()[0].clone();
        // A path of the hop's node that is not the hop, listed first.
        let mut paths = r.paths.clone();
        let mut decoy = paths.iter().find(|p| p.node == "/detect").unwrap().clone();
        decoy.path = "decoy".into();
        decoy.callbacks = vec!["/nowhere".into()];
        paths.insert(0, decoy);
        // A stream into brake from another sender, listed first.
        let mut systems = r.systems.clone();
        let into_brake = systems[0].0.streams[ix(want.streams[0])].clone();
        let from_lidar = systems[0]
            .0
            .streams
            .iter()
            .find(|s| s.producer != into_brake.producer)
            .unwrap()
            .producer;
        systems[0].0.streams.insert(
            0,
            Stream {
                producer: from_lidar,
                ..into_brake
            },
        );
        for (s, _) in &mut systems {
            s.routes = None;
        }
        route_of(&chain, None, &paths, &ClusterCallbacks::new(), &mut systems).unwrap();
        let got = &systems[0].0.route_list()[0];
        assert_eq!(got.start, want.start);
        assert_eq!(got.streams, vec![want.streams[0] + 1]);
        // It enters by lidar's stream into detect, not the one into brake.
        assert_eq!(got.entry, want.entry.map(|e| e + 1));
    }

    /// #372: format 7 answers a latest route of message-released hops, and
    /// names what it does not carry: an earliest route, a clock on the
    /// route, a `sync:` path.
    #[test]
    fn a_route_format_7_does_not_carry_is_named() {
        use route::{Edge, Graph, Route, Vertex};
        let v = |node: &str, stimulus: bool, sampling_ms: f64, sync: bool| Vertex {
            node: node.into(),
            path: Some("p".into()),
            exec_ms: Some(1.0),
            sampling_ms,
            sync,
            stimulus,
            start: None,
        };
        let graph = |route, b: Vertex| Graph {
            route,
            vertices: vec![v("/a", true, 0.0, false), b, v("/c", false, 0.0, false)],
            edges: vec![
                Edge {
                    from: 0,
                    to: 1,
                    transport_ms: Some(1.0),
                    cache: None,
                    wait: None,
                },
                Edge {
                    from: 1,
                    to: 2,
                    transport_ms: Some(1.0),
                    cache: None,
                    wait: None,
                },
            ],
            ends: vec![2],
        };
        let shape = |g: Graph| {
            let found = search::longest_or_first(&g).expect("a route");
            route_shape(&g, &found, &[], false)
        };
        assert_eq!(
            shape(graph(Route::Latest, v("/b", false, 0.0, false))),
            Ok(())
        );
        let why = |r: Result<(), String>| r.expect_err("not a format 7 route");
        assert!(
            why(shape(graph(Route::Earliest, v("/b", false, 0.0, false)))).contains("earliest")
        );
        assert!(why(shape(graph(Route::Latest, v("/b", false, 10.0, false)))).contains("clock"));
        assert!(why(shape(graph(Route::Latest, v("/b", false, 0.0, true)))).contains("sync"));
        let g = graph(Route::Latest, v("/b", false, 0.0, false));
        let found = search::longest_or_first(&g).unwrap();
        assert!(why(route_shape(&g, &found, &["x".into()], false)).contains("not a bound"));
        // Each wait alone, as the search reports it (#34).
        let mut f = found.clone();
        f.assumed = vec!["a wait".into()];
        assert!(why(route_shape(&g, &f, &[], false)).contains("wait"));
        let mut f = found.clone();
        f.unknown_reads = vec!["/b".into()];
        assert!(why(route_shape(&g, &f, &[], false)).contains("wait"));
        // A cache, or a wait, on the route's own edge; a cache elsewhere is
        // not the route's.
        let edge = |g: &Graph, from: usize, cache: bool, wait: bool| {
            let mut g = g.clone();
            g.edges.push(Edge {
                from,
                to: 2,
                transport_ms: Some(1.0),
                cache: cache.then(|| "/b/in".to_string()),
                wait: wait.then_some(route::Wait::Known { ms: 1.0 }),
            });
            g
        };
        assert!(why(route_shape(&edge(&g, 1, true, false), &found, &[], false)).contains("cache"));
        assert!(why(route_shape(&edge(&g, 1, false, true), &found, &[], false)).contains("cache"));
        assert_eq!(
            route_shape(&edge(&g, 0, true, true), &found, &[], false),
            Ok(())
        );
        // The first charged hop reads the input from a cache: a link before
        // it, or a wait, alone.
        let start = |before_ms: f64, wait: bool| {
            let mut g = g.clone();
            g.vertices[1].start = Some(route::Start {
                before_ms,
                wait: wait.then_some(route::Wait::Known { ms: 1.0 }),
            });
            g
        };
        // The link alone is the message's own where that message releases the
        // hop and its publisher is on the route (#615); a clock's read, or a
        // route that leaves the publisher out, is refused.
        assert_eq!(route_shape(&start(2.0, false), &found, &[], false), Ok(()));
        let mut clocked = start(2.0, false);
        clocked.vertices[1].sampling_ms = 10.0;
        assert!(why(route_shape(&clocked, &found, &[], false)).contains("cache"));
        let mut alone = found.clone();
        alone.vertices.remove(0);
        assert!(why(route_shape(&start(2.0, false), &alone, &[], false)).contains("cache"));
        assert!(why(route_shape(&start(2.0, true), &found, &[], false)).contains("waits"));
        assert!(why(route_shape(&start(0.0, true), &found, &[], false)).contains("cache"));
        assert_eq!(route_shape(&start(0.0, false), &found, &[], false), Ok(()));
    }

    /// A certificate claiming less than the busy period is refused by ros-contract's
    /// Lean checker, and named.
    #[test]
    fn the_lean_checker_refuses_a_tampered_certificate() {
        let Some(exe) = real_checker("the_lean_checker_refuses_a_tampered_certificate") else {
            return;
        };
        let mut r = proved_plan();
        let mut tampered = 0;
        let alone = r.cases.iter_mut().map(|(c, n)| (c, &*n));
        let systems = r
            .systems
            .iter_mut()
            .flat_map(|(s, names)| s.cases.iter_mut().zip(names.iter()));
        for (case, names) in alone.chain(systems) {
            for claim in &mut case.claims {
                if names[ix(claim.task)].starts_with("/lidar/") {
                    claim.r = 1;
                    tampered += 1;
                }
            }
        }
        assert!(tampered > 0);
        r.check_with_lean(&Checker::Found(exe));
        assert!(matches!(kind(&r, "/lidar"), Kind::Bounded { .. }));
        assert!(
            r.lean_rejected.iter().any(|(_, m)| m.contains("/lidar")),
            "{:?}",
            r.lean_rejected
        );
    }

    /// The realization map's rows (docs/design/linux-realization-map.md): a
    /// CPU is proved only where every thread on it runs one periodic callback
    /// under SCHED_FIFO with nothing the proof leaves out, and each reason it
    /// is not is named.
    #[test]
    fn each_bound_says_whether_it_is_proved_and_by_which_row() {
        // lidar alone on CPU 2, the two message-driven nodes on CPU 3.
        let apart = PLAN.replace(
            "detect: { sched_class: SCHED_FIFO, priority: 20, core: 2,",
            "detect: { sched_class: SCHED_FIFO, priority: 20, core: 3,",
        );
        let apart = apart.replace(
            "brake: { sched_class: SCHED_FIFO, priority: 25, core: 2,",
            "brake: { sched_class: SCHED_FIFO, priority: 25, core: 3,",
        );
        let r = on_quiet(CONTRACT, &apart);
        assert_eq!(kind(&r, "/lidar"), Kind::Proved { row: "R1" });
        match kind(&r, "/detect") {
            Kind::Bounded { row: "R1", why } => {
                assert!(why.contains("released by a message"), "{why}")
            }
            k => panic!("{k:?}"),
        }
        let t = r.render();
        assert!(
            t.contains("not yet proved (R1): proved, given that the stated costs include"),
            "{t}"
        );
        // Not checked here: nothing reads as accepted.
        assert!(!t.contains("accepted its certificate"), "{t}");

        // All three on CPU 2: lidar is above both messages and proved over
        // them (format 5, #234).
        let r = on_quiet(CONTRACT, PLAN);
        assert_eq!(kind(&r, "/lidar"), Kind::Proved { row: "R1" });
        // brake above lidar: its message keeps lidar from being proved.
        let above = PLAN.replace(
            "brake: { sched_class: SCHED_FIFO, priority: 25,",
            "brake: { sched_class: SCHED_FIFO, priority: 35,",
        );
        let r = on_quiet(CONTRACT, &above);
        assert_eq!(row(&kind(&r, "/lidar")), "R1");
        match kind(&r, "/lidar") {
            Kind::Bounded { why, .. } => assert!(why.contains("/brake"), "{why}"),
            k => panic!("{k:?}"),
        }

        // A second timer at lidar's priority on its CPU: FIFO among equals.
        let timed = CONTRACT
            .replace(
                "detect: { trigger: { input: [scan] }, output: [obstacles], max_latency: 12ms }",
                "detect: { trigger: { timer: { rate: 20Hz } }, output: [obstacles], max_latency: \
                 30ms }",
            )
            .replace("  detect:\n    sub: { scan: { link: local } }\n", "  detect:\n")
            .replace(", sub: [detect/scan] }", " }")
            .replace("event_chains:\n  stop: { trigger: { input: [/scan] }, output: [/cmd], max_latency: 60ms }\n", "");
        let equal = apart.replace(
            "detect: { sched_class: SCHED_FIFO, priority: 20, core: 3,",
            "detect: { sched_class: SCHED_FIFO, priority: 30, core: 2,",
        );
        let r = on_quiet(&timed, &equal);
        assert_eq!(kind(&r, "/lidar"), Kind::Proved { row: "R2" });
        assert_eq!(kind(&r, "/detect"), Kind::Proved { row: "R2" });
        // The same under SCHED_RR: a slice expiry breaks the proof.
        let rr = equal.replace(
            "lidar: { sched_class: SCHED_FIFO,",
            "lidar: { sched_class: SCHED_RR,",
        );
        let r = on_quiet(&timed, &rr);
        assert_eq!(row(&kind(&r, "/detect")), "R3");
        // A lone SCHED_RR thread has no equal to yield to.
        let lone = apart.replace(
            "lidar: { sched_class: SCHED_FIFO,",
            "lidar: { sched_class: SCHED_RR,",
        );
        assert_eq!(
            kind(&on_quiet(CONTRACT, &lone), "/lidar"),
            Kind::Proved { row: "R1" }
        );

        let on = |host: Vec<String>| {
            let h: Vec<&str> = host.iter().map(String::as_str).collect();
            run(LAUNCH, CONTRACT, &apart, &h, false)
        };
        // 6.12 and later: the fair server is a budget.
        let r = on(vec![hosts::model("6.12.0-rt", true, -1), QUIET.into()]);
        assert_eq!(row(&kind(&r, "/lidar")), "R5");
        assert!(matches!(kind(&r, "/lidar"), Kind::Bounded { .. }));
        // Throttling on, but lidar's 2 ms in 20 ms never reaches it.
        let r = on(vec![hosts::model("6.8.0-rt", true, 950_000), QUIET.into()]);
        assert_eq!(kind(&r, "/lidar"), Kind::Proved { row: "R1" });
        // ... and reaching it: 19 ms in 20 ms passes the 95% limit, which is
        // then charged: once, 50 ms, and lidar catches up by 1 ms a period.
        let busy = apart.replace("core: 2, budget: 2ms", "core: 2, budget: 19ms");
        let h = [hosts::model("6.8.0-rt", true, 950_000), QUIET.to_string()];
        let h: Vec<&str> = h.iter().map(String::as_str).collect();
        let r = run(LAUNCH, CONTRACT, &busy, &h, false);
        assert_eq!(ms(&r, "/lidar"), Some(69.0));
        assert_eq!(row(&kind(&r, "/lidar")), "R4");
        assert!(matches!(kind(&r, "/lidar"), Kind::Bounded { .. }));
        // A middleware lock charged as blocking.
        let r = on(vec![
            hosts::model("6.8.0-rt", true, -1),
            QUIET.replace(
                "middleware_locks: { longest: 0us",
                "middleware_locks: { longest: 20us",
            ),
        ]);
        assert_eq!(row(&kind(&r, "/lidar")), "R10");
        assert!(matches!(kind(&r, "/lidar"), Kind::Bounded { .. }));
    }

    /// A middleware lock stated under a priority ceiling and never nested is
    /// part of the certificate, and the bounds are proved under that
    /// assumption. What the terms leave out, or a section longer than the
    /// blocking charged, is not.
    #[test]
    fn a_ceiling_lock_never_nested_is_proved_as_an_assumption() {
        let on = |lock: &str| {
            let host = [
                hosts::model("6.8.0-rt", true, -1),
                QUIET.replace(
                    "middleware_locks: { longest: 0us, source: test, protocol: ceiling }",
                    &format!("middleware_locks: {{ longest: 20us, source: test{lock} }}"),
                ),
            ];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            run(LAUNCH, CONTRACT, PLAN, &host, false)
        };
        let nodes = ["/lidar", "/detect", "/brake"];
        let r = on(", protocol: ceiling, nested: false");
        // Without what the certificate needs: bounded, naming it, no case
        // that states a lock, and the same numbers.
        for (lock, says) in [
            (
                ", protocol: ceiling",
                "`terms.middleware_locks.nested` is not stated",
            ),
            (", protocol: ceiling, nested: true", "nested` is true"),
            (", protocol: stack, nested: false", "not `stack`"),
        ] {
            let b = on(lock);
            for n in nodes {
                match kind(&b, n) {
                    Kind::Bounded { row: "R10", why } => assert!(why.contains(says), "{why}"),
                    k => panic!("{lock} {n}: {k:?}"),
                }
                assert_eq!(ms(&b, n), ms(&r, n), "{n}");
            }
            assert!(!b.premises.contains(CEILING_LOCK_PREMISE));
            assert!(!b.ceiling_lock);
        }
        // Plain, inherited and unstated locks have no bound at all.
        for lock in [
            ", protocol: none, nested: false",
            ", protocol: inherit, nested: false",
            ", nested: false",
        ] {
            let b = on(lock);
            for n in nodes {
                assert_eq!(ms(&b, n), None, "{lock} {n}");
            }
            assert!(b.cases.is_empty() && !b.ceiling_lock, "{lock}");
        }

        assert!(r.premises.contains(CEILING_LOCK_PREMISE));
        assert!(r.render().contains("ASSUMED: every lock of the middleware"));
        // Messages join the callbacks, so the CPU's case is in a system.
        let (system, names) = &r.systems[0];
        let (case, names) = (&system.cases[0], &names[0]);
        assert_eq!(case.format, certificate::FORMAT_RELEASES);
        let locks = case.facts.lock_facts.as_ref().expect("the lock is stated");
        assert!(case.facts.locks == Some(true) && case.facts.nested == Some(false));
        // Less urgent work holds it too: the last task, of no callback.
        let below = case.facts.tasks.len() - 1;
        assert!(below >= names.len());
        assert_eq!(
            case.facts.tasks[below].releases,
            Some(certificate::Releases::Unproved)
        );
        assert!(locks[0].takers.iter().any(|t| ix(t.task) == below));
        assert!((0..names.len()).all(|n| locks[0].takers.iter().any(|t| ix(t.task) == n)));

        // #437: a run shows how long a lock was held, not its protocol.
        let premises = r#"{"format":1,"run":{"start_unix_ms":1798000000000,"end_unix_ms":1798000600000},
            "premises":[PROTOCOL{"premise":"priorities","status":"held","detail":"d"},
            {"premise":"throttling","status":"held","detail":"d"},
            {"premise":"suspension","status":"held","detail":"d"},
            {"premise":"single_publish","status":"held","detail":"d"},
            {"premise":"middleware_locks","status":"held","detail":"d","largest_ns":1000},
            {"premise":"callback_costs","status":"held","detail":"d","nodes":{
            "/lidar":{"status":"held","detail":"d"},"/detect":{"status":"held","detail":"d"},
            "/brake":{"status":"held","detail":"d"}}}]}"#;
        let dir = tempfile::tempdir().unwrap();
        let against = |protocol: &str| {
            std::fs::write(
                dir.path().join("premises.json"),
                premises.replace("PROTOCOL", protocol),
            )
            .unwrap();
            let mut b = r.clone();
            b.against_run(dir.path());
            b
        };
        let b = against("");
        match kind(&b, "/lidar") {
            Kind::Bounded { why, .. } => assert!(
                why.contains("middleware_lock_protocol not recorded"),
                "{why}"
            ),
            k => panic!("{k:?}"),
        }
        assert!(b.backed_by.is_none());
        // Recorded and failed lowers it too.
        let b = against(
            r#"{"premise":"middleware_lock_protocol","status":"failed","detail":"plain"},"#,
        );
        assert!(matches!(kind(&b, "/lidar"), Kind::Bounded { .. }));

        let Some(exe) = real_checker("a_ceiling_lock_never_nested_is_proved") else {
            return;
        };
        let checked = |edit: &dyn Fn(&mut certificate::Case)| {
            let mut c = r.clone();
            c.cases.iter_mut().for_each(|(case, _)| edit(case));
            c.systems
                .iter_mut()
                .flat_map(|(s, _)| &mut s.cases)
                .for_each(edit);
            c.check_with_lean(&Checker::Found(exe.clone()));
            c
        };
        let ok = checked(&|_| {});
        assert!(ok.lean_rejected.is_empty(), "{:?}", ok.lean_rejected);
        // Proved exactly where the same plan is with no lock to wait for;
        // /detect waits on a message to a more urgent thread in both.
        let mut free = on_quiet(CONTRACT, PLAN);
        free.check_with_lean(&Checker::Found(exe.clone()));
        for n in nodes {
            assert_eq!(row(&kind(&ok, n)), "R10");
            assert_eq!(
                matches!(kind(&ok, n), Kind::Proved { .. }),
                matches!(kind(&free, n), Kind::Proved { .. }),
                "{n}: {:?} and {:?}",
                kind(&ok, n),
                kind(&free, n)
            );
        }
        assert_eq!(kind(&ok, "/lidar"), Kind::Proved { row: "R10" });
        // The blocking charged is the section: a nanosecond more is refused.
        let longer = checked(&|case| {
            for t in &mut case.facts.lock_facts.as_mut().unwrap()[0].takers {
                t.section = t.section.map(|s| s + 1);
            }
        });
        assert!(!longer.lean_rejected.is_empty());
        // So is a ceiling below a thread that takes the lock.
        let low = checked(&|case| case.facts.lock_facts.as_mut().unwrap()[0].ceiling += 1);
        assert!(!low.lean_rejected.is_empty());
        // And one that may be nested.
        let nested = checked(&|case| case.facts.nested = Some(true));
        assert!(!nested.lean_rejected.is_empty());
    }

    /// The middleware's threads beside each node of [`PLAN`], at `priority`,
    /// and one lock for each process, taken by its executor and that thread.
    fn listed_terms(protocol: &str, nested: &str, priority: [i32; 3]) -> String {
        let nodes = ["/lidar", "/detect", "/brake"];
        let threads: Vec<String> = nodes
            .iter()
            .zip(priority)
            .map(|(n, p)| {
                format!(
                    "{{ name: \"{n}#rx\", cpu: 2, priority: {p}, cost: 100us, period: 20ms, jitter: 0us }}"
                )
            })
            .collect();
        let locks: Vec<String> = nodes
            .iter()
            .map(|n| {
                format!(
                    "{{ key: \"{n} dds\", takers: [{{ thread: \"{n}\", section: 40us }}, \
                     {{ thread: \"{n}#rx\", section: 30us }}] }}"
                )
            })
            .collect();
        QUIET
            .replace(
                "middleware_threads: { cost: 0us, period: 10ms, source: test }",
                &format!(
                    "middleware_threads: {{ source: test, threads: [{}] }}",
                    threads.join(", ")
                ),
            )
            .replace(
                "middleware_locks: { longest: 0us, source: test, protocol: ceiling }",
                &format!(
                    "middleware_locks: {{ longest: 40us, source: test, protocol: {protocol}\
                     {nested}, locks: [{}] }}",
                    locks.join(", ")
                ),
            )
    }

    /// `measured.posix.middleware_tasks` for an RMW `rmw_test`, one role
    /// `rx` (threads named `<process>#rx`, as the `--host` rows of
    /// [`listed_terms`] are), released as `releases` says.
    fn tasks_yaml(releases: &str) -> String {
        format!(
            "middleware_tasks:\n  rmw_test:\n    rx:\n      match: {{ comm: rx }}\n      \
             count: 1\n      unit: timer\n      cost: {{ max: 100us, source: measured }}\n      \
             releases: {releases}\n"
        )
    }

    /// `measured.posix.middleware_lock_sites` for `rmw_test`: one lock, `dds`,
    /// taken by the executor for 40us and by the role `rx` for 30us, under
    /// `protocol`, nested as `nested` says.
    fn lock_sites_yaml(protocol: &str, nested: &str, rx_role: &str) -> String {
        format!(
            "middleware_lock_sites:\n  rmw_test:\n    protocol: {{ value: {protocol}, by: stock }}\n\
             {nested}    build: {{ version: \"1.0\", hash: \"abc\" }}\n    locks:\n      \
             dds:\n        takers:\n          executor: {{ section: {{ max: 40us, source: measured, run: r1, n: 100 }} }}\n          \
             {rx_role}: {{ section: {{ max: 30us, source: measured, run: r1, n: 100 }} }}\n"
        )
    }

    /// #643 (ros-contract #250): the middleware's locks stated by role in the
    /// platform file give the same bounds as the same locks listed thread by
    /// thread in a `--host` file, the roles expanded per process (a row per
    /// process and lock, taken by `<process>` and `<process>#rx`). Controls:
    /// a `--host` file that states the locks wins, with a `differs` line; a
    /// taker that is no role of the RMW's tasks leaves the table unread, so
    /// the bounds rest on no protocol and are missing; an RMW with no table
    /// states no locks one by one.
    #[test]
    fn middleware_lock_sites_from_the_platform_file_are_stated_locks() {
        let level = PLAN
            .replace("priority: 20", "priority: 30")
            .replace("priority: 25", "priority: 30");
        let nodes = ["/lidar", "/detect", "/brake"];
        let model = hosts::model("6.8.0-rt", true, -1);
        let listed = listed_terms("plain", ", nested: false", [30; 3]);
        let hosted = {
            let host = [model.clone(), listed.clone()];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            run(LAUNCH, CONTRACT, &level, &host, false)
        };
        // The `--host` file with neither the threads nor the locks.
        let bare = QUIET.replace(
            "  middleware_locks: { longest: 0us, source: test, protocol: ceiling }\n",
            "",
        );
        let rmw = |name: &str| -> BTreeMap<String, String> {
            nodes
                .iter()
                .map(|n| (n.to_string(), name.to_string()))
                .collect()
        };
        let tasks = tasks_yaml(
            "{ period: { min: 20ms, source: measured }, jitter: { max: 0us, source: measured } }",
        );
        let host_of = |host_file: &str, sites: &str, r: &str| {
            let mut host = hosts::with_platform(&[&model, host_file], &format!("{tasks}{sites}"));
            host.set_process_rmw(rmw(r));
            host
        };
        let on = |host: &crate::ros::host_terms::Host| {
            run_on(
                LAUNCH,
                CONTRACT,
                &level,
                host,
                crate::ros::composable_processes::ComposableProcesses::from_mode(false),
                false,
            )
        };
        let sites = lock_sites_yaml("plain", "    nested: false\n", "rx");
        let host = host_of(&bare, &sites, "rmw_test");
        assert!(host.locks_stated(), "{}", host.render_sources());
        let r = on(&host);
        for n in nodes {
            assert!(ms(&hosted, n).is_some(), "{n}: {}", hosted.render());
            assert_eq!(ms(&r, n), ms(&hosted, n), "{n}: {}", r.render());
        }
        assert!(r.plain_lock, "{}", r.render());

        // `--host` wins, and says so.
        let both = host_of(&listed, &sites, "rmw_test");
        assert!(
            both.differences()
                .iter()
                .any(|d| d.contains("middleware_lock_sites is not read")),
            "{:?}",
            both.differences()
        );

        // A taker that is no role of `rmw_test`'s tasks: the table is refused.
        let wrong = host_of(
            &bare,
            &lock_sites_yaml("plain", "    nested: false\n", "tx"),
            "rmw_test",
        );
        assert!(!wrong.locks_stated(), "{}", wrong.render_sources());
        assert!(
            wrong
                .render_sources()
                .contains("neither `executor` nor a role"),
            "{}",
            wrong.render_sources()
        );
        let r = on(&wrong);
        for n in nodes {
            assert!(ms(&r, n).is_none(), "{n}: {}", r.render());
        }

        // No table for the RMW the processes run.
        let other = host_of(&bare, &sites, "rmw_other");
        assert!(!other.locks_stated(), "{}", other.render_sources());

        // A mixed system: /brake runs an RMW with no table. No table is read,
        // named, and no bound rests on a protocol; with /brake on the table's
        // RMW too (the control), the bounds are back.
        let mixed = {
            let mut host = hosts::with_platform(&[&model, &bare], &format!("{tasks}{sites}"));
            let mut r = rmw("rmw_test");
            r.insert("/brake".into(), "rmw_other".into());
            host.set_process_rmw(r);
            host
        };
        assert!(!mixed.locks_stated(), "{}", mixed.render_sources());
        assert!(
            mixed
                .render_sources()
                .contains("states no table for rmw_other (/brake)"),
            "{}",
            mixed.render_sources()
        );
        let r = on(&mixed);
        for n in nodes {
            assert!(ms(&r, n).is_none(), "{n}: {}", r.render());
        }
        assert!(on(&host_of(&bare, &sites, "rmw_test")).plain_lock);

        // A ceiling no priority is: malformed, not clamped.
        let huge = lock_sites_yaml("ceiling", "    nested: false\n", "rx").replace(
            "      dds:\n        takers:",
            "      dds:\n        ceiling: 4294967295\n        takers:",
        );
        let h = host_of(&bare, &huge, "rmw_test");
        assert!(
            h.render_sources()
                .contains("ceiling is 4294967295, which no priority is"),
            "{}",
            h.render_sources()
        );
        assert!(!h.locks_stated());
    }

    /// #643: the middleware's threads stated as tasks in the platform file
    /// give the same bounds as the same threads listed in a `--host` file,
    /// with the same plain locks, taken by `<process>#<role>`. Controls: a
    /// `per_message` role without `extra`, a process whose RMW is not known,
    /// an RMW the platform file states nothing for, and a `per_message` role
    /// whose process takes a topic with no arrival bound each leave the
    /// bounds missing, named.
    #[test]
    fn middleware_tasks_from_the_platform_file_are_stated_threads() {
        let level = PLAN
            .replace("priority: 20", "priority: 30")
            .replace("priority: 25", "priority: 30");
        let nodes = ["/lidar", "/detect", "/brake"];
        let model = hosts::model("6.8.0-rt", true, -1);
        let listed = listed_terms("plain", ", nested: false", [30; 3]);
        let hosted = {
            let host = [model.clone(), listed.clone()];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            run(LAUNCH, CONTRACT, &level, &host, false)
        };
        // The same terms with the threads taken out of the `--host` file.
        let start = listed.find("middleware_threads:").unwrap();
        let end = start + listed[start..].find("\n").unwrap();
        let locks_only = format!(
            "{}middleware_threads: {{ cost: 0us, period: 10ms, source: test }}{}",
            &listed[..start],
            &listed[end..]
        );
        let rmw = |name: &str| -> BTreeMap<String, String> {
            nodes
                .iter()
                .map(|n| (n.to_string(), name.to_string()))
                .collect()
        };
        let on = |yaml: &str, rmw: Option<BTreeMap<String, String>>, contract: &str| {
            let mut host = hosts::with_platform(&[&model, &locks_only], yaml);
            if let Some(r) = rmw {
                host.set_process_rmw(r);
            }
            run_on(
                LAUNCH,
                contract,
                &level,
                &host,
                crate::ros::composable_processes::ComposableProcesses::from_mode(false),
                false,
            )
        };
        let timed = tasks_yaml(
            "{ period: { min: 20ms, source: measured }, jitter: { max: 0us, source: measured } }",
        );
        let r = on(&timed, Some(rmw("rmw_test")), CONTRACT);
        for n in nodes {
            assert!(ms(&hosted, n).is_some(), "{n}: {}", hosted.render());
            assert_eq!(ms(&r, n), ms(&hosted, n), "{n}: {}", r.render());
        }
        assert!(r.plain_lock, "{}", r.render());
        // #680: both take a stated skew longer, and come that much closer.
        {
            let skewed = clocked(&level, SKEW);
            let with = |host: &Host, plan: &str| {
                run_on(LAUNCH, CONTRACT, plan, host, Default::default(), false)
            };
            let rows = hosts::with_platform(&[&model, &listed], "");
            let mut tasks = hosts::with_platform(&[&model, &locks_only], &timed);
            tasks.set_process_rmw(rmw("rmw_test"));
            let (rows, tasks, plain) = (
                with(&rows, &skewed),
                with(&tasks, &skewed),
                with(&tasks, &level),
            );
            for n in nodes {
                let at = ms(&tasks, n).unwrap();
                assert_eq!(Some(at), ms(&rows, n), "{n}");
            }
            let threads = |r: &Responses| -> Vec<(Ns, Ns, Ns)> {
                let of = |c: &Case| {
                    let t = c.facts.tasks.iter();
                    t.filter(|t| t.cost > 0)
                        .map(|t| (t.cost, t.period, t.jitter))
                        .collect::<Vec<_>>()
                };
                r.cases.iter().flat_map(|(c, _)| of(c)).collect()
            };
            assert!(!threads(&tasks).is_empty());
            assert_eq!(threads(&tasks), threads(&rows));
            let at = ms(&tasks, "/lidar").unwrap();
            assert!(
                (at - ms(&plain, "/lidar").unwrap() * 1.1).abs() < 1e-5,
                "{at}"
            );
        }
        // The `--host` rows win where both are given.
        let both = {
            let mut host = hosts::with_platform(&[&model, &listed], &timed);
            host.set_process_rmw(rmw("rmw_test"));
            assert_eq!(host.middleware_tasks_ignored(), Some("posix"));
            assert!(host.middleware_tasks().is_none());
            host
        };
        let _ = both;

        let per_message = |extra: &str| tasks_yaml(&format!("{{ per_message: true{extra} }}"));
        let extra = ", extra: { period: { min: 20ms, source: measured }, \
                     jitter: { max: 0us, source: measured } }";
        let r = on(&per_message(extra), Some(rmw("rmw_test")), CONTRACT);
        for n in nodes {
            assert!(figure(&r, n).is_some(), "{n}: {}", r.render());
        }
        for (why, r) in [
            (
                "states no `extra`",
                on(&per_message(""), Some(rmw("rmw_test")), CONTRACT),
            ),
            ("which RMW it runs is not known", on(&timed, None, CONTRACT)),
            (
                "states none for rmw_other",
                on(&timed, Some(rmw("rmw_other")), CONTRACT),
            ),
        ] {
            for n in nodes {
                assert_eq!(ms(&r, n), None, "{why}: {n}");
            }
            assert!(r.render().contains(why), "{why}: {}", r.render());
        }
        // detect reads /scan as sampled input, from outside the launch, whose
        // rate is stated and whose arrivals are not: its own callback is its
        // timer's, and its receiving thread still runs a job for each /scan
        // message, which has no bound, never one read from the rate.
        let outside = CONTRACT
            .replace(
                "    sub: { scan: { link: local } }",
                "    sub: { scan: { link: local, min_rate: 50Hz, sampled: true } }",
            )
            .replace(
                "      detect: { trigger: { input: [scan] }, output: [obstacles], max_latency: 12ms }",
                "      detect: { trigger: { timer: { rate: 50Hz } }, reads: [scan], output: [obstacles], \
                 max_latency: 12ms }",
            )
            .replace(
                "  /scan: { type: std_msgs/msg/Header, pub: [lidar/scan], sub: [detect/scan] }",
                "  /scan: { type: std_msgs/msg/Header, sub: [detect/scan], external: { side: pub } }",
            )
            .replace("    pub: { scan: {} }\n", "")
            .replace(
                "      sample: { trigger: { timer: { rate: 50Hz } }, output: [scan], max_latency: 5ms }\n",
                "      sample: { trigger: { timer: { rate: 50Hz } }, max_latency: 5ms }\n",
            );
        assert_ne!(outside, CONTRACT);
        // Nominal rate only: no bound, named, whatever the role.
        let r = on(&per_message(extra), Some(rmw("rmw_test")), &outside);
        for n in nodes {
            assert_eq!(ms(&r, n), None, "{n}: {}", r.render());
        }
        assert!(
            r.render().contains("how often /scan is published"),
            "{}",
            r.render()
        );
        // With an arrival curve on it, each /scan message is a job of detect's
        // receiving thread: lidar, on its level, takes longer than with the
        // timed role, which charges one job per 20 ms whatever arrives.
        let curved = outside.replace(
            "min_rate: 50Hz, sampled: true",
            "min_rate: 10Hz, sampled: true, arrival_curve: { rate: 20Hz, burst: 1 }",
        );
        assert_ne!(curved, outside);
        let t = on(&timed, Some(rmw("rmw_test")), &curved);
        let m = on(&per_message(extra), Some(rmw("rmw_test")), &curved);
        let (timed_ms, per_ms) = (
            ms(&t, "/lidar").unwrap_or_else(|| panic!("{}", t.render())),
            ms(&m, "/lidar").unwrap_or_else(|| panic!("{}", m.render())),
        );
        assert!(per_ms > timed_ms, "{per_ms} against {timed_ms}");
        // A process free on a set of CPUs has no one CPU for its middleware's
        // threads: none is picked, and the CPU's bounds name it.
        let spread = level.replace(
            "priority: 30, core: 2, budget: 8ms",
            "priority: 30, cpus: [2, 3], budget: 8ms",
        );
        assert_ne!(spread, level);
        let mut host = hosts::with_platform(&[&model, &locks_only], &timed);
        host.set_process_rmw(rmw("rmw_test"));
        let r = run_on(
            LAUNCH,
            CONTRACT,
            &spread,
            &host,
            crate::ros::composable_processes::ComposableProcesses::from_mode(false),
            false,
        );
        assert_eq!(ms(&r, "/lidar"), None, "{}", r.render());
        assert!(
            r.render().contains("which is free on CPUs [2, 3]"),
            "{}",
            r.render()
        );
    }

    /// The middleware's plain locks, each taken on one level of one CPU only,
    /// are proved as listed, nested or not: they add no blocking. A taker
    /// elsewhere, `nested` left out and a thread the terms leave out have no
    /// bound, each named.
    #[test]
    fn plain_locks_taken_on_one_level_are_proved_as_an_assumption() {
        let level = PLAN
            .replace("priority: 20", "priority: 30")
            .replace("priority: 25", "priority: 30");
        let on = |plan: &str, terms: &str| {
            let host = [hosts::model("6.8.0-rt", true, -1), terms.to_string()];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            run(LAUNCH, CONTRACT, plan, &host, false)
        };
        let nodes = ["/lidar", "/detect", "/brake"];
        let good = listed_terms("plain", ", nested: false", [30; 3]);
        let r = on(&level, &good);
        for n in nodes {
            assert!(ms(&r, n).is_some(), "{n}: {}", r.render());
        }
        assert!(r.plain_lock && !r.ceiling_lock);
        assert!(r.premises.contains(PLAIN_LOCK_PREMISE));
        assert!(!r.premises.contains(CEILING_LOCK_PREMISE));

        for (terms, says) in [
            (
                listed_terms("plain", "", [30; 3]),
                "`terms.middleware_locks.nested` is not stated",
            ),
            // A taker the terms do not list as a thread.
            (
                good.replace("thread: \"/lidar#rx\"", "thread: \"/lidar#tx\""),
                "/lidar#tx takes it, and is not a real-time thread",
            ),
            // A thread of the middleware listed for no lock.
            (
                good.replace(", { thread: \"/lidar#rx\", section: 30us }", ""),
                "which of the middleware's locks /lidar#rx takes",
            ),
            // A process with no thread of the middleware listed.
            (
                good.replace(
                    "{ name: \"/lidar#rx\", cpu: 2, priority: 30, cost: 100us, period: 20ms, jitter: 0us }, ",
                    "",
                )
                .replace(", { thread: \"/lidar#rx\", section: 30us }", ""),
                "middleware's threads of /lidar on CPU 2",
            ),
        ] {
            assert_ne!(terms, good, "{says}");
            let b = on(&level, &terms);
            for n in nodes {
                assert_eq!(ms(&b, n), None, "{says}: {n}");
            }
            assert!(b.render().contains(says), "{says}: {}", b.render());
            assert!(!b.plain_lock, "{says}");
        }
        // One taken inside another changes no bound, and is stated so.
        let inside = on(&level, &listed_terms("plain", ", nested: true", [30; 3]));
        assert!(inside.plain_lock);
        for n in nodes {
            assert_eq!(ms(&inside, n), ms(&r, n), "{n}");
        }
        for (b, nested) in [(&r, false), (&inside, true)] {
            let facts = &b.systems[0].0.cases[0].facts;
            assert!(facts.locks == Some(true) && facts.nested == Some(nested));
        }
        // Three levels, each process and its lock on one of them: proved too.
        // A process's thread on another level than its executor is not.
        let apart = |p| on(PLAN, &listed_terms("plain", ", nested: false", p));
        assert!(apart([30, 20, 25]).plain_lock);
        let b = apart([30, 30, 25]);
        assert!(!b.plain_lock);
        assert_eq!(ms(&b, "/detect"), None);
        // One lock that two processes' threads take on two levels.
        let shared = listed_terms("plain", ", nested: false", [30, 20, 25]).replace(
            "key: \"/lidar dds\", takers: [",
            "key: \"/lidar dds\", takers: [{ thread: \"/brake\", section: 10us }, ",
        );
        let b = on(PLAN, &shared);
        assert!(!b.plain_lock);
        assert_eq!(ms(&b, "/lidar"), None);
        assert!(
            b.render()
                .contains("it is a plain lock, and /brake at priority 25"),
            "{}",
            b.render()
        );
        let b = on(PLAN, &shared.replace("nested: false", "nested: true"));
        assert!(!b.plain_lock);
        assert_eq!(ms(&b, "/lidar"), None);

        // On three levels /lidar waits for no message's release.
        let levels = apart([30, 20, 25]);
        let Some(exe) = real_checker("plain_locks_taken_on_one_level_are_proved") else {
            return;
        };
        let checked = |edit: &dyn Fn(&mut certificate::Case)| {
            let mut c = levels.clone();
            c.cases.iter_mut().for_each(|(case, _)| edit(case));
            c.systems
                .iter_mut()
                .flat_map(|(s, _)| &mut s.cases)
                .for_each(edit);
            c.check_with_lean(&Checker::Found(exe.clone()));
            c
        };
        let ok = checked(&|_| {});
        assert!(ok.lean_rejected.is_empty(), "{:?}", ok.lean_rejected);
        assert!(
            matches!(kind(&ok, "/lidar"), Kind::Proved { .. }),
            "{:?}",
            kind(&ok, "/lidar")
        );

        // A run backs it only where every hold was on one level.
        let premises = r#"{"format":1,"run":{"start_unix_ms":1798000000000,"end_unix_ms":1798000600000},
            "premises":[LEVEL{"premise":"priorities","status":"held","detail":"d"},
            {"premise":"throttling","status":"held","detail":"d"},
            {"premise":"suspension","status":"held","detail":"d"},
            {"premise":"single_publish","status":"held","detail":"d"},
            {"premise":"middleware_locks","status":"held","detail":"d","largest_ns":1000},
            {"premise":"callback_costs","status":"held","detail":"d","nodes":{
            "/lidar":{"status":"held","detail":"d"},"/detect":{"status":"held","detail":"d"},
            "/brake":{"status":"held","detail":"d"}}}]}"#;
        let dir = tempfile::tempdir().unwrap();
        let against = |level: &str| {
            let text = premises.replace("LEVEL", level);
            std::fs::write(dir.path().join("premises.json"), text).unwrap();
            let mut b = ok.clone();
            b.run_facts = super::super::host_terms::RunFacts {
                nested: Some(false),
                participants: Some(12),
                graph_changes: Some((1, 10_000_000_000)),
            };
            b.against_run(dir.path());
            b
        };
        let level_is =
            |s: &str| format!(r#"{{"premise":"single_level_locks","status":"{s}","detail":"d"}},"#);
        // #628 P3: the run judged its own parts, and recorded the stated
        // ones for this check to judge.
        let recorded = r#"{"premise":"single_level_locks","status":"not_judged","detail":"d",
            "processes":{"/lidar":[{"part":"nesting","status":"not_judged","detail":"d","count":0}]},
            "run_parts":[{"part":"participants","status":"not_judged","detail":"d","count":11},
            {"part":"graph_changes","status":"not_judged","detail":"d","count":1}],
            "graph_changes_unix_ms":[1798000100000],"reading_interval_ms":5000},"#;
        assert!(against(recorded).backed_by.is_some());
        for (text, says) in [
            (level_is("held"), "it is older than #628 P3"),
            (String::new(), "single_level_locks not recorded"),
            (level_is("failed"), "single_level_locks failed (d)"),
            (level_is("unknown"), "single_level_locks unknown (d)"),
        ] {
            let b = against(&text);
            assert!(b.backed_by.is_none(), "{says}");
            match kind(&b, "/lidar") {
                Kind::Bounded { why, .. } => assert!(why.contains(says), "{why}"),
                k => panic!("{says}: {k:?}"),
            }
        }

        // Nested, on one level each: the checker accepts it too.
        let nested = checked(&|case| case.facts.nested = Some(true));
        assert!(
            nested.lean_rejected.is_empty(),
            "{:?}",
            nested.lean_rejected
        );
        assert!(matches!(kind(&nested, "/lidar"), Kind::Proved { .. }));
        // It refuses, nested or not, a lock with a taker on another level, and
        // nested ones under a ceiling.
        for inside in [false, true] {
            let moved = checked(&|case| {
                case.facts.nested = Some(inside);
                let t = case.facts.lock_facts.as_ref().unwrap()[0].takers[0].task;
                case.facts.tasks[ix(t)].level += 1;
            });
            assert!(!moved.lean_rejected.is_empty(), "{inside}");
        }
        let ceiling = |nested| {
            checked(&|case| {
                case.facts.nested = Some(nested);
                for l in case.facts.lock_facts.as_mut().unwrap() {
                    l.protocol = certificate::LockProtocol::Ceiling;
                }
            })
        };
        assert!(ceiling(false).lean_rejected.is_empty());
        assert!(!ceiling(true).lean_rejected.is_empty());
    }

    /// The middleware's locks listed one by one under their own ceilings, one
    /// of them taken on two levels, are proved as listed, and charged only
    /// what a less urgent taker holds.
    #[test]
    fn listed_ceiling_locks_are_proved_as_an_assumption() {
        let with = |plan: &str, terms: &str| {
            let host = [hosts::model("6.8.0-rt", true, -1), terms.to_string()];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            run(LAUNCH, CONTRACT, plan, &host, false)
        };
        let on = |terms: &str| with(PLAN, terms);
        // /brake, at 25, takes /lidar's lock too.
        let listed = |protocol: &str, nested: &str| {
            listed_terms(protocol, nested, [30, 20, 25]).replace(
                "key: \"/lidar dds\", takers: [",
                "key: \"/lidar dds\", takers: [{ thread: \"/brake\", section: 25us }, ",
            )
        };
        let nodes = ["/lidar", "/detect", "/brake"];
        let good = listed("ceiling", ", nested: false");
        let r = on(&good);
        for n in nodes {
            assert!(ms(&r, n).is_some(), "{n}: {}", r.render());
        }
        assert!(r.ceiling_lock && !r.plain_lock);
        assert!(r.premises.contains(LISTED_CEILING_PREMISE));
        assert!(!r.premises.contains(PLAIN_LOCK_PREMISE));
        // /lidar waits for /brake's section, not for its own longer one.
        let longer = on(&good.replace("section: 25us", "section: 35us"));
        let more = ms(&longer, "/lidar").unwrap() - ms(&r, "/lidar").unwrap();
        assert!((more - 0.01).abs() < 1e-9, "{more}");
        let own = on(&good.replace("section: 40us", "section: 35us"));
        assert_eq!(ms(&own, "/lidar"), ms(&r, "/lidar"));
        // The same two levels under a plain lock have no bound.
        let plain = on(&listed("plain", ", nested: false"));
        assert_eq!(ms(&plain, "/lidar"), None);

        // Nested, or not known not to be: bounded, naming it, never proved.
        for (nested, says) in [
            ("", "`terms.middleware_locks.nested` is not stated"),
            (", nested: true", "nested` is true"),
        ] {
            let b = on(&listed("ceiling", nested));
            assert!(!b.ceiling_lock, "{says}");
            match kind(&b, "/lidar") {
                Kind::Bounded { why, .. } => assert!(why.contains(says), "{why}"),
                k => panic!("{says}: {k:?}"),
            }
        }
        // A ceiling that is not its most urgent taker's priority: no bound.
        let key = "key: \"/lidar dds\",";
        assert_eq!(
            ms(
                &on(&good.replace(key, &format!("{key} ceiling: 30,"))),
                "/lidar"
            ),
            ms(&r, "/lidar")
        );
        for (terms, says) in [
            (
                good.replace(key, &format!("{key} ceiling: 29,")),
                "its ceiling, 29, is below priority 30",
            ),
            (
                good.replace(key, &format!("{key} ceiling: 31,")),
                "its ceiling, 31, is above its most urgent taker's priority 30",
            ),
        ] {
            assert_ne!(terms, good, "{says}");
            let b = on(&terms);
            assert_eq!(ms(&b, "/lidar"), None, "{says}");
            assert!(b.render().contains(says), "{says}: {}", b.render());
            assert!(!b.ceiling_lock, "{says}");
        }
        // Nor one that a thread of another CPU takes.
        let plan = PLAN.replace("priority: 25, core: 2,", "priority: 25, core: 3,");
        assert_ne!(plan, PLAN);
        let b = with(
            &plan,
            &good.replace("name: \"/brake#rx\", cpu: 2", "name: \"/brake#rx\", cpu: 3"),
        );
        assert_eq!(ms(&b, "/lidar"), None);
        assert!(
            b.render()
                .contains("/brake takes it, and is not a real-time thread"),
            "{}",
            b.render()
        );

        {
            // #680: what a certificate states of each lock is as long as charged.
            let sections = |r: &Responses| -> Vec<Ns> {
                let locks = r.cases.iter().flat_map(|(c, _)| &c.facts.lock_facts);
                let takers = locks.flatten().flat_map(|l| &l.takers);
                takers.filter_map(|t| t.section).collect()
            };
            let was = sections(&r);
            assert!(was.iter().any(|s| *s > 0), "{was:?}");
            let longer: Vec<Ns> = was.iter().map(|s| s + s / 10).collect();
            assert_eq!(sections(&with(&clocked(PLAN, SKEW), &good)), longer);
        }
        let Some(exe) = real_checker("listed_ceiling_locks_are_proved") else {
            return;
        };
        let checked = |edit: &dyn Fn(&mut certificate::Case)| {
            let mut c = r.clone();
            c.cases.iter_mut().for_each(|(case, _)| edit(case));
            c.systems
                .iter_mut()
                .flat_map(|(s, _)| &mut s.cases)
                .for_each(edit);
            c.check_with_lean(&Checker::Found(exe.clone()));
            c
        };
        let ok = checked(&|_| {});
        assert!(ok.lean_rejected.is_empty(), "{:?}", ok.lean_rejected);
        assert!(
            matches!(kind(&ok, "/lidar"), Kind::Proved { .. }),
            "{:?}",
            kind(&ok, "/lidar")
        );
        // Every section one nanosecond longer is past the blocking charged.
        let longer = checked(&|case| {
            for l in case.facts.lock_facts.as_mut().unwrap() {
                l.takers
                    .iter_mut()
                    .for_each(|t| t.section = t.section.map(|s| s + 1));
            }
        });
        assert!(!longer.lean_rejected.is_empty());
        let nested = checked(&|case| case.facts.nested = Some(true));
        assert!(!nested.lean_rejected.is_empty());
    }

    /// #257 (P13): where real-time work can fill a CPU and the host's limit
    /// on it is off, best-effort threads there starve; with the limit on and
    /// reached, a real-time node is cut short; a 6.12 kernel's server keeps a
    /// share either way.
    #[test]
    fn best_effort_threads_starve_where_real_time_work_fills_a_cpu_with_no_limit() {
        // lidar alone on CPU 2.
        let apart = PLAN
            .replace(
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 2,",
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 3,",
            )
            .replace(
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 2,",
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 3,",
            );
        let share_rules = |r: &Responses| -> Vec<String> {
            r.diagnostics()
                .into_iter()
                .filter(|d| {
                    d.rule_id.starts_with("best-effort") || d.rule_id == "rt-throttle-engages"
                })
                .map(|d| format!("{}: {}", d.rule_id, d.message))
                .collect()
        };
        let with = |plan: &str, host: String| {
            let h = [host, QUIET.to_string()];
            let h: Vec<&str> = h.iter().map(String::as_str).collect();
            run(LAUNCH, CONTRACT, plan, &h, false)
        };
        // Negative control: 2 ms in 20 ms leaves the rest.
        assert!(share_rules(&on_quiet(CONTRACT, &apart)).is_empty());

        // 20 ms in 20 ms: the whole CPU.
        let full = apart.replace("core: 2, budget: 2ms", "core: 2, budget: 20ms");
        let found = share_rules(&with(&full, hosts::model("6.8.0-rt", true, -1)));
        assert_eq!(found.len(), 1, "{found:?}");
        assert!(
            found[0].starts_with("best-effort-starved: real-time work on CPU 2 can take"),
            "{found:?}"
        );
        // In ms, as the message says (#34, mutants): lidar's 20 ms every 20 ms
        // in a window of the throttle's 1 s period, and one more run that ends
        // in it.
        assert!(
            found[0].contains("can take 1020.00 ms of every 1000 ms"),
            "{found:?}"
        );
        // The same plan with the limit on: not starved, but cut short.
        let found = share_rules(&with(&full, hosts::model("6.8.0-rt", true, 950_000)));
        assert_eq!(found.len(), 1, "{found:?}");
        assert!(
            found[0].starts_with("rt-throttle-engages: real-time work on CPU 2"),
            "{found:?}"
        );
        // A 6.12 kernel's server keeps a share for best-effort work.
        assert!(share_rules(&with(&full, hosts::model("6.12.0-rt", true, -1))).is_empty());
        // The limit unread: nothing is claimed.
        let mut unread = hosts::model("6.8.0-rt", true, -1);
        unread = unread.replace("\"rt_runtime_us\":{\"value\":\"-1\"},", "");
        assert!(!unread.contains("rt_runtime_us"), "{unread}");
        let found = share_rules(&with(&full, unread));
        assert_eq!(found.len(), 1, "{found:?}");
        assert!(
            found[0].starts_with("best-effort-share-unread: "),
            "said, not claimed: {found:?}"
        );
    }

    /// #661: `ranked_ties` not held lowers only the bounds that rest on a
    /// ranked executor yielding to its equals, and a failed premise of the
    /// others still lowers every bound.
    #[test]
    fn a_bound_through_a_stream_tree_is_lowered_where_single_publish_is_not_held() {
        let plan = PLAN.to_string()
            + "  box: { sched_class: SCHED_FIFO, priority: 20, core: 2, budget: 8ms }\n";
        let proved = || {
            let mut r = ranked_plan(&plan);
            let mut proved: Vec<String> = r
                .paths
                .iter()
                .filter(|p| matches!(p.kind, Kind::Proved { .. }))
                .map(|p| p.node.clone())
                .collect();
            proved.dedup();
            assert!(!proved.is_empty());
            for p in &mut r.paths {
                p.by_tree = (p.node == proved[0]).then(|| "t-tree".to_string());
            }
            (r, proved)
        };
        let run = tempfile::tempdir().unwrap();
        let write = |single: &str| {
            std::fs::write(
                run.path().join("premises.json"),
                format!(
                    r#"{{"format":1,"run":{{"start_unix_ms":1798000000000,"end_unix_ms":1798000600000}},
                    "premises":[{{"premise":"priorities","status":"held","detail":"d"}},
                    {{"premise":"throttling","status":"held","detail":"d"}},
                    {{"premise":"suspension","status":"held","detail":"d"}},
                    {{"premise":"single_publish","status":"{single}","detail":"/a sent 2"}},
                    {{"premise":"middleware_locks","status":"held","detail":"d","largest_ns":0}},
                    {{"premise":"callback_costs","status":"held","detail":"d"}},
                    {{"premise":"ranked_ties","status":"held","detail":"d"}}]}}"#
                ),
            )
            .unwrap();
        };
        // Held: the tree's bound stays proved.
        write("held");
        let (mut r, nodes) = proved();
        r.against_run(run.path());
        assert!(matches!(kind(&r, &nodes[0]), Kind::Proved { .. }));
        // #653: a dispatch-lag measurement run's two readings are recorded
        // `not_judged` and bear on cluster bounds only, so they lower nothing
        // here, complete or not.
        for complete in [true, false] {
            let file = run.path().join("premises.json");
            let text = std::fs::read_to_string(&file).unwrap().replace(
                r#"{"premise":"ranked_ties","status":"held","detail":"d"}"#,
                &format!(
                    r#"{{"premise":"ranked_ties","status":"held","detail":"d"}},
                    {{"premise":"dispatch_lag","status":"not_judged","detail":"d","complete":{complete},"threads":[]}},
                    {{"premise":"cluster_interrupts","status":"not_judged","detail":"d","complete":{complete},"window":"binned"}}"#
                ),
            );
            assert!(text.contains("dispatch_lag"));
            std::fs::write(&file, text).unwrap();
            let (mut r, nodes) = proved();
            r.against_run(run.path());
            assert!(
                matches!(kind(&r, &nodes[0]), Kind::Proved { .. }),
                "{complete}"
            );
        }
        // Not held: the tree's bound is lowered and says what of the tree it
        // rested on; single_publish is a premise of every bound, so the
        // others are lowered too, without that note.
        write("failed");
        let (mut r, nodes) = proved();
        r.against_run(run.path());
        match kind(&r, &nodes[0]) {
            Kind::Bounded { why, .. } => {
                assert!(
                    why.contains("single_publish")
                        && why.contains("stream tree (certificate line `t-tree`)"),
                    "{why}"
                )
            }
            k => panic!("{k:?}"),
        }
        for n in &nodes[1..] {
            match kind(&r, n) {
                Kind::Bounded { why, .. } => assert!(!why.contains("stream tree"), "{why}"),
                k => panic!("{n}: {k:?}"),
            }
        }
    }

    #[test]
    fn a_run_without_ranked_ties_lowers_only_the_bounds_that_rest_on_them() {
        let plan = PLAN.to_string()
            + "  box: { sched_class: SCHED_FIFO, priority: 20, core: 2, budget: 8ms }\n";
        let proved = || {
            let mut r = ranked_plan(&plan);
            let mut proved: Vec<String> = r
                .paths
                .iter()
                .filter(|p| matches!(p.kind, Kind::Proved { .. }))
                .map(|p| p.node.clone())
                .collect();
            proved.dedup();
            assert!(proved.len() >= 2, "two proved bounds needed: {proved:?}");
            // The first rests on the tie, the others do not.
            for p in &mut r.paths {
                p.rests_on_ties = p.node == proved[0];
            }
            (r, proved)
        };
        let run = tempfile::tempdir().unwrap();
        let write = |priorities: &str, ties: Option<&str>| {
            let ties = ties
                .map(|s| format!(r#",{{"premise":"ranked_ties","status":"{s}","detail":"/box thread 7 (3 of 50 looks without a yield)"}}"#))
                .unwrap_or_default();
            std::fs::write(
                run.path().join("premises.json"),
                format!(
                    r#"{{"format":1,"run":{{"start_unix_ms":1798000000000,"end_unix_ms":1798000600000}},
                    "premises":[{{"premise":"priorities","status":"{priorities}","detail":"d"}},
                    {{"premise":"throttling","status":"held","detail":"d"}},
                    {{"premise":"suspension","status":"held","detail":"d"}},
                    {{"premise":"single_publish","status":"held","detail":"d"}},
                    {{"premise":"middleware_locks","status":"held","detail":"d","largest_ns":0}},
                    {{"premise":"callback_costs","status":"held","detail":"d"}}{ties}]}}"#
                ),
            )
            .unwrap();
        };

        // Held: every bound stays proved.
        write("held", Some("held"));
        let (mut r, proved_nodes) = proved();
        r.against_run(run.path());
        for n in &proved_nodes {
            assert!(matches!(kind(&r, n), Kind::Proved { .. }), "{n}");
        }

        // Failed, unknown or not recorded: the tied bound is lowered, naming
        // it; the others keep their proved figure.
        for ties in [Some("failed"), Some("unknown"), None] {
            write("held", ties);
            let (mut r, proved_nodes) = proved();
            r.against_run(run.path());
            match kind(&r, &proved_nodes[0]) {
                Kind::Bounded { why, .. } => assert!(why.contains("ranked_ties"), "{why}"),
                k => panic!("{ties:?}: {k:?}"),
            }
            for n in &proved_nodes[1..] {
                assert!(matches!(kind(&r, n), Kind::Proved { .. }), "{ties:?}: {n}");
            }
            assert!(r.render().contains("ranked executor yielding"), "{ties:?}");
        }

        // One of the others failed: every bound is lowered, as before.
        write("failed", Some("held"));
        let (mut r, proved_nodes) = proved();
        r.against_run(run.path());
        for n in &proved_nodes {
            match kind(&r, n) {
                Kind::Bounded { why, .. } => assert!(why.contains("priorities failed"), "{why}"),
                k => panic!("{n}: {k:?}"),
            }
        }
    }

    /// Realization map 5.3: a run's premises back a proved bound for that
    /// run only, and any premise not shown held lowers it, as does a run that
    /// recorded none.
    #[test]
    fn a_run_whose_premises_are_not_all_held_lowers_a_proved_bound() {
        let apart = PLAN
            .replace("priority: 20, core: 2,", "priority: 20, core: 3,")
            .replace("priority: 25, core: 2,", "priority: 25, core: 3,");
        let proved = || {
            let r = on_quiet(CONTRACT, &apart);
            assert_eq!(kind(&r, "/lidar"), Kind::Proved { row: "R1" });
            r
        };
        let run = tempfile::tempdir().unwrap();
        let write_with = |suspension: &str, last: &str, locks: &str| {
            std::fs::write(
                run.path().join("premises.json"),
                format!(
                    r#"{{"format":1,"run":{{"start_unix_ms":1798000000000,"end_unix_ms":1798000600000}},
                    "premises":[{{"premise":"priorities","status":"held","detail":"d"}},
                    {{"premise":"throttling","status":"held","detail":"d"}},
                    {{"premise":"suspension","status":"{suspension}","detail":"lidar timer blocked"}},
                    {{"premise":"{last}","status":"held","detail":"d"}}{locks}]}}"#
                ),
            )
            .unwrap();
        };
        // The quiet host states a longest hold of 0 us: a run that held no
        // lock past it.
        // #437: and whose callbacks ran within their execution times.
        let costs = |lidar: &str, detect: &str, brake: &str| {
            format!(
                r#",{{"premise":"callback_costs","status":"held","detail":"d","nodes":{{
                "/lidar":{{"status":"{lidar}","detail":"timer: 3 of 20 runs over"}},
                "/detect":{{"status":"{detect}","detail":"d"}},
                "/brake":{{"status":"{brake}","detail":"message on /obstacles: 2 of 20 runs over"}}}}}}"#
            )
        };
        let held_costs = costs("held", "held", "held");
        // No bound here rests on plain middleware locks, so a failed
        // `single_level_locks` lowers none of them (#124 B, #620).
        let held_locks = format!(
            r#",{{"premise":"middleware_locks","status":"held","detail":"d","largest_ns":0}}{held_costs},
            {{"premise":"single_level_locks","status":"failed","detail":"not held by /lidar","processes":{{"/lidar":[{{"part":"no_yield","status":"failed","detail":"2"}}]}}}}"#
        );
        let write = |suspension: &str, last: &str| write_with(suspension, last, &held_locks);

        // No premises.json: lowered.
        let mut r = proved();
        r.against_run(run.path());
        match kind(&r, "/lidar") {
            Kind::Bounded { row: "R1", why } => assert!(why.contains("were not read"), "{why}"),
            k => panic!("{k:?}"),
        }

        // Every premise held: proved, for that run's window.
        write("held", "single_publish");
        let mut r = proved();
        r.against_run(run.path());
        assert_eq!(kind(&r, "/lidar"), Kind::Proved { row: "R1" });
        let t = r.render();
        assert!(
            t.contains("backed for that run only, in its steady state"),
            "{t}"
        );
        assert!(t.contains("2026-12-"), "{t}");

        // Failed, and unknown, each lower it, naming the premise.
        for status in ["failed", "unknown"] {
            write(status, "single_publish");
            let mut r = proved();
            r.against_run(run.path());
            match kind(&r, "/lidar") {
                Kind::Bounded { row: "R1", why } => {
                    assert!(why.contains(&format!("suspension {status}")), "{why}")
                }
                k => panic!("{status}: {k:?}"),
            }
            assert!(r.backed_by.is_none());
        }

        // A run recorded before a premise was read does not back the bound.
        write("held", "another");
        let mut r = proved();
        r.against_run(run.path());
        match kind(&r, "/lidar") {
            Kind::Bounded { why, .. } => {
                assert!(why.contains("single_publish not recorded"), "{why}")
            }
            k => panic!("{k:?}"),
        }

        // play_launch #124: the bounds rest on the stated longest hold, so
        // the run's holds must be within it. A run without the premise, one
        // that could not show it, and one whose largest hold is past what
        // this check states (whatever the run judged) do not back them.
        let lowered = |locks: &str, says: &str| {
            write_with("held", "single_publish", locks);
            let mut r = proved();
            assert_eq!(r.lock_longest, Some(0));
            r.against_run(run.path());
            match kind(&r, "/lidar") {
                Kind::Bounded { why, .. } => assert!(why.contains(says), "{says}: {why}"),
                k => panic!("{says}: {k:?}"),
            }
        };
        lowered(&held_costs, "middleware_locks not recorded");
        lowered(
            &format!(
                r#",{{"premise":"middleware_locks","status":"unknown","detail":"interception.locks is off"}}{held_costs}"#
            ),
            "middleware_locks unknown (interception.locks is off)",
        );
        lowered(
            &format!(
                r#",{{"premise":"middleware_locks","status":"held","detail":"/lidar","largest_ns":2500}}{held_costs}"#
            ),
            "held 2.5 us, past the stated 0.0 us",
        );
        // Judged against this check's statement, not the run's: a hold the
        // run called failed is within a longer stated longest.
        let mut r = proved();
        r.lock_longest = Some(5_000);
        write_with(
            "held",
            "single_publish",
            &format!(
                r#",{{"premise":"middleware_locks","status":"failed","detail":"/lidar","largest_ns":2500}}{held_costs}"#
            ),
        );
        r.against_run(run.path());
        assert_eq!(kind(&r, "/lidar"), Kind::Proved { row: "R1" });

        // #437: every bound rests on the stated execution times. A run that
        // recorded none backs no bound.
        let locks0 =
            r#",{"premise":"middleware_locks","status":"held","detail":"d","largest_ns":0}"#;
        lowered(locks0, "callback_costs not recorded");
        // One by node: /brake's callback overran on CPU 3, and /lidar's
        // bound on CPU 2 does not rest on it: it stays proved.
        write_with(
            "held",
            "single_publish",
            &format!("{locks0}{}", costs("held", "held", "failed")),
        );
        let mut r = proved();
        r.against_run(run.path());
        assert_eq!(kind(&r, "/lidar"), Kind::Proved { row: "R1" });
        // #429: nothing lowered, nothing excepted.
        let backed = r.backed_by.as_deref().unwrap();
        assert!(!backed.contains("except"), "{backed}");
        // The run's summary of the premise is the worst node's; by node, it is
        // still each node's own.
        write_with(
            "held",
            "single_publish",
            &format!("{locks0}{}", costs("held", "held", "failed")).replacen(
                r#""premise":"callback_costs","status":"held""#,
                r#""premise":"callback_costs","status":"failed""#,
                1,
            ),
        );
        let mut r = proved();
        r.against_run(run.path());
        assert_eq!(kind(&r, "/lidar"), Kind::Proved { row: "R1" });
        // /lidar's own overran: its bound is lowered, naming it.
        write_with(
            "held",
            "single_publish",
            &format!("{locks0}{}", costs("failed", "held", "held")),
        );
        let mut r = proved();
        r.against_run(run.path());
        match kind(&r, "/lidar") {
            Kind::Bounded { why, .. } => assert!(
                why.contains("callback_costs of /lidar failed (timer: 3 of 20 runs over)"),
                "{why}"
            ),
            k => panic!("{k:?}"),
        }
        let backed = r.backed_by.as_deref().unwrap();
        assert!(
            backed.contains("except 1 bound whose nodes' execution times it did not show"),
            "{backed}"
        );
        // An unknown node lowers the same way; a held one does not.
        write_with(
            "held",
            "single_publish",
            &format!("{locks0}{}", costs("unknown", "held", "held")),
        );
        let mut r = proved();
        r.against_run(run.path());
        match kind(&r, "/lidar") {
            Kind::Bounded { why, .. } => assert!(why.contains("/lidar unknown"), "{why}"),
            k => panic!("{k:?}"),
        }
        // Interception off: the premise as a whole, unknown, lowers every one.
        write_with(
            "held",
            "single_publish",
            &format!(
                r#"{locks0},{{"premise":"callback_costs","status":"unknown","detail":"interception is off"}}"#
            ),
        );
        let mut r = proved();
        r.against_run(run.path());
        match kind(&r, "/lidar") {
            Kind::Bounded { why, .. } => {
                assert!(
                    why.contains("callback_costs unknown (interception is off)"),
                    "{why}"
                )
            }
            k => panic!("{k:?}"),
        }
    }

    /// #359: where a figure counts runs in the order their messages were sent, a
    /// run that lost events, or recorded nothing of it, does not back it. A
    /// proved bound does not rest on it.
    #[test]
    fn a_run_that_does_not_show_the_order_of_messages_backs_no_shorter_figure() {
        let run = tempfile::tempdir().unwrap();
        let write = |order: &str| {
            let held = |p: &str| format!(r#"{{"premise":"{p}","status":"held","detail":"d"}}"#);
            let mut all: Vec<String> = RUN_PREMISES.iter().map(|p| held(p)).collect();
            // The quiet host states a longest hold of 0 us (#124).
            all.push(
                r#"{"premise":"middleware_locks","status":"held","detail":"d","largest_ns":0}"#
                    .to_string(),
            );
            // #437: every node's callbacks within their execution times.
            all.push(
                r#"{"premise":"callback_costs","status":"held","detail":"d","nodes":{
                "/lidar":{"status":"held","detail":"d"},"/detect":{"status":"held","detail":"d"},
                "/brake":{"status":"held","detail":"d"}}}"#
                    .to_string(),
            );
            all.extend((!order.is_empty()).then(|| {
                format!(r#"{{"premise":"message_order","status":"{order}","detail":"lost"}}"#)
            }));
            let text = format!(
                r#"{{"format":1,"run":{{"start_unix_ms":1,"end_unix_ms":2}},"premises":[{}]}}"#,
                all.join(",")
            );
            std::fs::write(run.path().join("premises.json"), text).unwrap();
        };
        let named = |order: &str| {
            write(order);
            let mut r = on_quiet(CONTRACT, PLAN);
            assert!(r.in_order);
            r.against_run(run.path());
            let backed = r.backed_by.as_ref().unwrap();
            assert_eq!(
                backed.contains("not backed: message_order"),
                order != "held"
            );
            match kind(&r, "/detect") {
                Kind::Bounded { why, .. } => why.contains("message_order"),
                k => panic!("{k:?}"),
            }
        };
        assert!(!named("held"));
        for order in ["unknown", "failed", ""] {
            assert!(named(order), "{order}");
        }
        write("unknown");
        let mut r = proved_plan();
        let before: Vec<_> = r.paths.iter().map(|p| p.kind.clone()).collect();
        assert!(before.iter().any(|k| matches!(k, Kind::Proved { .. })));
        r.against_run(run.path());
        for (p, before) in r.paths.iter().zip(before) {
            if matches!(before, Kind::Proved { .. }) {
                assert_eq!(p.kind, before);
            }
        }
    }

    #[test]
    fn each_missing_fact_is_named_and_leaves_no_bound() {
        let has = |r: &Responses, node: &str, what: &str| {
            let m = missing(r, node);
            assert!(m.iter().any(|m| m.contains(what)), "{what}: {m:?}");
        };
        let r = on_quiet(CONTRACT, &PLAN.replace(", budget: 3ms", ""));
        has(&r, "/brake", "execution time of /brake");
        has(&r, "/detect", "execution time of /brake");
        assert_eq!(ms(&r, "/lidar"), Some(2.0), "above brake");
        assert!(!r.chains[0].missing.is_empty());

        let r = on_quiet(
            CONTRACT,
            &PLAN.replace("priority: 25, core: 2,", "priority: 25,"),
        );
        has(&r, "/brake", "one CPU for /brake");
        has(&r, "/detect", "one CPU for /brake");

        let r = on_quiet(&CONTRACT.replace("link: local", ""), PLAN);
        has(&r, "/detect", "how long /scan takes");

        let r = on_quiet(&CONTRACT.replace("pub: [lidar/scan], ", ""), PLAN);
        has(&r, "/detect", "how often /scan is published");
        let curve = CONTRACT.replace("pub: [lidar/scan], ", "").replace(
            "sub: { scan: { link: local } }",
            "sub: { scan: { link: local, arrival_curve: { rate: 50Hz, burst: 1 } } }",
        );
        assert!(ms(&on_quiet(&curve, PLAN), "/detect").is_some());

        let r = run(LAUNCH, CONTRACT, PLAN, &[], false);
        has(&r, "/lidar", "the target host");
        let old = hosts::model("5.15.0-176-generic", false, 950_000);
        let r = run(LAUNCH, CONTRACT, PLAN, &[&old, hosts::TERMS], false);
        has(&r, "/lidar", "not PREEMPT_RT");
        assert!(r.render().contains("NOT BOUNDED"));
    }

    /// A chain with two ends, /cmd through detect and brake, and /alarm on a
    /// CPU of its own over a link nobody states. As far as it is known the
    /// alarm comes first, so it is not the route, and the total is no bound.
    /// (Branches that join need no such look: the join's own response time
    /// already rests on how late each of its inputs is.)
    #[test]
    fn an_unstated_step_on_the_way_to_another_end_leaves_no_bound() {
        let launch = LAUNCH.replace(
            "</launch>",
            "  <node pkg=\"p\" exec=\"alarm\" name=\"alarm\"/>\n</launch>",
        );
        let plan = PLAN.to_string()
            + "  alarm: { sched_class: SCHED_FIFO, priority: 20, core: 1, budget: 1ms }\n";
        let q = quiet();
        let q: Vec<&str> = q.iter().map(String::as_str).collect();
        let chain = |link: &str, route: &str| {
            let contract = CONTRACT
                .replace(
                    "event_chains:",
                    &format!(
                        "  alarm:\n    sub: {{ scan: {{ {link} }} }}\n    pub: {{ alarm: {{}} }}\n    \
                         paths:\n      raise: {{ trigger: {{ input: [scan] }}, output: [alarm], \
                         max_latency: 5ms }}\nevent_chains:"
                    ),
                )
                .replace("sub: [detect/scan]", "sub: [detect/scan, alarm/scan]")
                .replace("output: [/cmd]", "output: [/cmd, /alarm]")
                .replace("max_latency: 60ms", &format!("max_latency: 60ms{route}"))
                + "  /alarm: { type: std_msgs/msg/Header, pub: [alarm/alarm] }\n";
            let r = run(&launch, &contract, &plan, &q, false);
            let c = &r.chains[0];
            (c.route.clone(), c.total_ms, c.missing.clone())
        };
        let long: Vec<String> = ["/lidar", "/detect", "/brake"].map(String::from).into();
        assert_eq!(chain("link: local", ""), (long.clone(), 18.0, vec![]));
        let (route, _, missing) = chain("", "");
        assert_eq!(route, long);
        assert!(
            missing
                .iter()
                .any(|m| m.contains("/scan takes from /lidar to /alarm")),
            "{missing:?}"
        );
    }

    #[test]
    fn a_cycle_of_messages_ends_without_a_bound() {
        let cycle = CONTRACT
            .replace(
                "sub: { obstacles: { link: local } }",
                "sub: { obstacles: { link: local }, back: { link: local } }",
            )
            .replace("input: [obstacles] }", "input: [obstacles, back] }")
            .replace(
                "pub: [brake/cmd] }",
                "pub: [brake/cmd], sub: [brake/back] }",
            );
        assert_eq!(ms(&on_quiet(&cycle, PLAN), "/brake"), None);
    }

    #[test]
    fn the_host_is_charged() {
        let model = hosts::model("6.8.0-rt", true, 950_000);
        let r = run(LAUNCH, CONTRACT, PLAN, &[&model, hosts::TERMS], false);
        // 2 + kernel 0.1 + lock 0.02 + interrupts 0.05 + middleware 0.1, the
        // last two twice.
        assert_eq!(ms(&r, "/lidar"), Some(2.42));
        // 65% busy never reaches a limit of 95%; at 30% it does.
        let low = hosts::model("6.8.0-rt", true, 300_000);
        let r = run(LAUNCH, CONTRACT, PLAN, &[&low, hosts::TERMS], false);
        assert!(ms(&r, "/lidar").unwrap() > 700.0);
        let new = hosts::model("6.12.0-rt", true, 950_000);
        let r = run(LAUNCH, CONTRACT, PLAN, &[&new, hosts::TERMS], false);
        assert!(ms(&r, "/lidar").unwrap() > 52.0);
        // No CPU is left for play_launch's monitor.
        let one = hosts::model("6.8.0-rt", true, -1).replace("0-2,5", "2");
        let r = run(LAUNCH, CONTRACT, PLAN, &[&one, hosts::TERMS], false);
        assert_eq!(ms(&r, "/lidar"), Some(7.42), "2.5 ms, twice");
        // #429: its 2.5 ms every 10 ms, released at most 7.5 ms late; brake
        // waits for three of its runs.
        assert_eq!(ms(&r, "/brake"), Some(19.07));
    }

    /// #35, nros 241's ruling: a CPU's case leaves out a less urgent pool
    /// and claims what is above it, which the real checker proves. Controls
    /// for each condition: a thread at the pool's priority, or below it,
    /// keeps the CPU from a case, naming the pool; a lock without a protocol
    /// is still charged (withheld), pool or not; and no pool section is
    /// charged as blocking on the case.
    #[test]
    fn a_case_leaves_out_a_pool_only_below_every_task() {
        let contract = CONTRACT.replace(
            "  detect:\n",
            "  detect:\n    concurrency: { exclusive: [] }\n",
        );
        let q = quiet();
        let mut host: Vec<&str> = q.iter().map(String::as_str).collect();
        host.push("terms:\n  executor_handoff: { longest: 100us, source: test }\n");
        let r = run(LAUNCH, &contract, PLAN, &host, false);
        above_a_pool(&r, &["/lidar"], &["/detect"]);
        // Condition 2: the case's blocking is the host's and the lock
        // protocol's, never the pool's hand-off or a worker's wake-up.
        for (case, _) in &r.cases {
            let json = serde_json::to_value(case).unwrap();
            for claim in json["claims"].as_array().unwrap() {
                assert_eq!(claim["found"]["blocking"], 0, "{json}");
            }
        }
        // Condition 1: detect at brake's priority (25) is not below every
        // task, and neither is brake below it: no case, the pool named.
        for (plan, why) in [
            (
                PLAN.replace("priority: 20,", "priority: 25,"),
                "at priority 25 is not more urgent",
            ),
            (
                PLAN.replace("priority: 20,", "priority: 27,"),
                "at priority 25 is not more urgent",
            ),
        ] {
            let x = run(LAUNCH, &contract, &plan, &host, false);
            assert!(x.cases.is_empty(), "{why}: {}", x.certificates().unwrap());
            assert!(
                matches!(kind(&x, "/lidar"), Kind::Bounded { why: w, .. } if w.contains(why) && w.contains("/detect")),
                "{:?}",
                kind(&x, "/lidar")
            );
        }
        // A lock without a protocol: nothing on the CPU has a bound to state.
        let none: Vec<String> = q
            .iter()
            .map(|t| t.replace("protocol: ceiling", "protocol: none"))
            .collect();
        assert_ne!(none, q);
        let mut without: Vec<&str> = none.iter().map(String::as_str).collect();
        without.push("terms:\n  executor_handoff: { longest: 100us, source: test }\n");
        let x = run(LAUNCH, &contract, PLAN, &without, false);
        assert!(x.cases.is_empty(), "{}", x.certificates().unwrap());
        assert_eq!(figure(&x, "/lidar"), None, "{}", x.render());
        // A ceiling lock stated as one (`longest`): every thread, the pool's
        // workers among them, is taken to hold it at most that long, so the
        // case charges it, pool or not.
        let ceiling: Vec<String> = q
            .iter()
            .map(|t| {
                t.replace(
                    "middleware_locks: { longest: 0us",
                    "middleware_locks: { longest: 40us",
                )
                .replace("protocol: ceiling }", "protocol: ceiling, nested: false }")
            })
            .collect();
        assert_ne!(ceiling, q);
        let mut with: Vec<&str> = ceiling.iter().map(String::as_str).collect();
        with.push("terms:\n  executor_handoff: { longest: 100us, source: test }\n");
        let l = run(LAUNCH, &contract, PLAN, &with, false);
        above_a_pool(&l, &["/lidar"], &["/detect"]);
        let blocking: Vec<u64> = l
            .cases
            .iter()
            .flat_map(|(c, _)| {
                serde_json::to_value(c).unwrap()["claims"]
                    .as_array()
                    .unwrap()
                    .clone()
            })
            .map(|c| c["found"]["blocking"].as_u64().unwrap())
            .collect();
        assert!(
            !blocking.is_empty() && blocking.iter().all(|&b| b == 40_000),
            "the lock's hold: {blocking:?}"
        );
        // Locks stated one by one, each process's taken by its executor and
        // its middleware thread (which runs at its process's priority). The
        // pool's own middleware thread is then a task at the pool's priority,
        // so on one CPU the case is refused by condition 1, naming the pool.
        let listed = |plan: &str| {
            let terms = listed_terms("ceiling", ", nested: false", [30, 20, 25]).replacen(
                "terms:\n",
                "terms:\n  executor_handoff: { longest: 100us, source: test }\n",
                1,
            );
            let host = [hosts::model("6.8.0-rt", true, -1), terms];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            run(LAUNCH, &contract, plan, &host, false)
        };
        let one = listed(PLAN);
        assert!(one.cases.is_empty(), "{}", one.certificates().unwrap());
        assert!(
            matches!(kind(&one, "/lidar"), Kind::Bounded { why, .. }
                if why.contains("/detect#rx at priority 20 is not more urgent")),
            "{:?}",
            kind(&one, "/lidar")
        );
        // A pool free on CPUs 2 and 3 is a thread of no one CPU, so a lock it
        // takes with a thread on CPU 2 has no bound there: the CPU's
        // blocking is missing and it has no case, never one with that lock
        // at 0.
        let spread = PLAN.replace("priority: 20, core: 2,", "priority: 20, cpus: [2, 3],");
        assert_ne!(spread, PLAN);
        let x = listed(&spread);
        assert!(x.cases.is_empty(), "{}", x.certificates().unwrap());
        assert!(
            x.render()
                .contains("/detect takes it, and is not a real-time thread"),
            "{}",
            x.render()
        );
        let Some(exe) = real_checker("a_case_leaves_out_a_pool_only_below_every_task") else {
            return;
        };
        // The checker accepts the charged hold, and lidar is proved with it.
        let mut checked_locks = l.clone();
        checked_locks.check_with_lean(&Checker::Found(exe.clone()));
        assert!(
            matches!(kind(&checked_locks, "/lidar"), Kind::Proved { .. }),
            "{:?} {:?}",
            kind(&checked_locks, "/lidar"),
            checked_locks.lean
        );
        let mut checked = r.clone();
        checked.check_with_lean(&Checker::Found(exe));
        assert!(
            matches!(kind(&checked, "/lidar"), Kind::Proved { .. }),
            "{:?} {:?}",
            kind(&checked, "/lidar"),
            checked.lean
        );
        assert!(
            !matches!(kind(&checked, "/detect"), Kind::Proved { .. }),
            "{:?}",
            kind(&checked, "/detect")
        );
    }

    /// #35: a node that states `concurrency:` can only run on an executor with
    /// several threads, so on its CPU it is a pool: bounded with the workers'
    /// hand-off stated, NOT BOUNDED naming the term without it, and never in
    /// a certificate, which states only what is above it. It used to be
    /// refused outright.
    #[test]
    fn a_node_that_states_concurrency_is_a_pool() {
        let contract = CONTRACT.replace(
            "  detect:\n",
            "  detect:\n    concurrency: { exclusive: [] }\n",
        );
        let q = quiet();
        let mut host: Vec<&str> = q.iter().map(String::as_str).collect();
        let r = run(LAUNCH, &contract, PLAN, &host, false);
        assert!(
            missing(&r, "/detect")
                .iter()
                .any(|m| m.contains("terms.executor_handoff") && m.contains("/detect")),
            "{:?}",
            missing(&r, "/detect")
        );
        let handoff = "terms:\n  executor_handoff: { longest: 100us, source: test }\n";
        host.push(handoff);
        let r = run(LAUNCH, &contract, PLAN, &host, false);
        let plain = run(LAUNCH, CONTRACT, PLAN, &host, false);
        let (pooled, single) = (
            figure(&r, "/detect").unwrap(),
            figure(&plain, "/detect").unwrap(),
        );
        assert!(
            pooled > single && pooled <= single + 0.5,
            "a hand-off on each run in the window: {pooled} against {single}"
        );
        // On CPU 2 only what is above the pool is claimed, without it (#35).
        above_a_pool(&r, &["/lidar"], &["/detect"]);
        assert!(
            !plain.cases.is_empty(),
            "the same plan without a pool is stated"
        );
        // Under SCHED_RR a worker's slice can expire mid-callback and a
        // sibling start another: NOT BOUNDED, naming that, with the hand-off
        // stated. One thread under SCHED_RR is still bounded.
        let rr = PLAN.replace(
            "detect: { sched_class: SCHED_FIFO,",
            "detect: { sched_class: SCHED_RR,",
        );
        assert_ne!(rr, PLAN);
        let r = run(LAUNCH, &contract, &rr, &host, false);
        assert!(
            missing(&r, "/detect")
                .iter()
                .any(|m| m.contains("SCHED_RR")),
            "{:?}",
            missing(&r, "/detect")
        );
        let plain = run(LAUNCH, CONTRACT, &rr, &host, false);
        assert!(
            figure(&plain, "/detect").is_some(),
            "one thread has no sibling"
        );
    }

    /// A proved window is kept, and so is its claim, even where counting
    /// run by run gives less (#34: a mutant that also took the run-by-run
    /// figure for a proved callback dropped its claim from the certificate,
    /// which only `every_proof_has_its_claims` sees). lidar alone on CPU 2
    /// under a host load of 15 ms in 20 ms: its window holds more than one
    /// of its runs.
    #[test]
    fn a_proved_window_keeps_its_claim_where_runs_count_less() {
        let q = QUIET.replace(
            "interrupts: { cost: 0us, period: 10ms, source: test }",
            "interrupts: { cost: 15ms, period: 20ms, source: test }",
        );
        assert_ne!(q, QUIET);
        let h = [hosts::model("6.8.0-rt", true, -1), q];
        let h: Vec<&str> = h.iter().map(String::as_str).collect();
        let plan = PLAN
            .replace("priority: 25, core: 2,", "priority: 25, core: 3,")
            .replace("priority: 20, core: 2,", "priority: 20, core: 3,");
        assert_ne!(plan, PLAN);
        let r = run(LAUNCH, CONTRACT, &plan, &h, false);
        assert_eq!(kind(&r, "/lidar"), Kind::Proved { row: "R1" });
        assert_eq!(ms(&r, "/lidar"), Some(34.0));
    }

    /// #161: a host term of several windows is charged the least of its
    /// pairs in each window. Where no one pair gives every verdict of a CPU,
    /// the proof's task (one pair) states none of them, so the CPU is
    /// bounded and not proved; where one pair gives them all, it is proved.
    #[test]
    fn several_windows_that_no_one_pair_gives_prove_nothing() {
        let host = |terms: &str| {
            let q = QUIET.replace(
                "middleware_threads: { cost: 0us, period: 10ms, source: test }",
                terms,
            );
            assert_ne!(q, QUIET);
            vec![hosts::model("6.8.0-rt", true, -1), q]
        };
        let kinds = |h: Vec<String>| {
            let h: Vec<&str> = h.iter().map(String::as_str).collect();
            let r = run(LAUNCH, CONTRACT, PLAN, &h, false);
            ["/lidar", "/brake", "/detect"].map(|n| (kind(&r, n), ms(&r, n)))
        };
        let one = kinds(host(
            "middleware_threads: { cost: 1666us, period: 10ms, source: test }",
        ));
        assert_eq!(one[0].0, Kind::Proved { row: "R1" });
        // The 100 ms window is the lesser in detect's window (15.0 ms, not
        // 15.998), the 10 ms one in lidar's: no one pair gives both.
        let several = kinds(host(
            "middleware_threads: { windows: [{ cost: 1666us, period: 10ms }, \
             { cost: 2000us, period: 100ms }], source: test }",
        ));
        assert_eq!((one[0].1, several[0].1), (Some(5.332), Some(5.332)));
        assert_eq!((one[2].1, several[2].1), (Some(15.998), Some(15.0)));
        assert!(
            matches!(&several[0].0, Kind::Bounded { why, .. } if why.contains("several windows")),
            "{:?}",
            several[0].0
        );
        // The same where every load of the CPU states several windows.
        let all = |h: Vec<String>| {
            h.into_iter()
                .map(|t| {
                    t.replace(
                        "interrupts: { cost: 0us, period: 10ms, source: test }",
                        "interrupts: { windows: [{ cost: 0us, period: 10ms }, \
                         { cost: 0us, period: 100ms }], source: test }",
                    )
                })
                .collect::<Vec<_>>()
        };
        let several = kinds(all(host(
            "middleware_threads: { windows: [{ cost: 1666us, period: 10ms }, \
             { cost: 2000us, period: 100ms }], source: test }",
        )));
        assert!(
            matches!(&several[0].0, Kind::Bounded { why, .. } if why.contains("several windows")),
            "{:?}",
            several[0].0
        );
    }

    /// #35, case 2: a pool free on CPUs 2 and 3 is serialised onto one CPU
    /// that takes the interference of both. lidar (30) and brake (25) are
    /// pinned to CPU 2, above the pool (20): each of detect's runs can wait
    /// for them, wherever its workers are.
    /// #572: rclcpp's MultiThreadedExecutor drops a ready callback that a
    /// busy member of its mutually exclusive group blocks, and can pass it
    /// over for ever (Teper et al., TCAD 2024). detect's two paths in one
    /// `exclusive:` set: detect is NOT BOUNDED, naming that, with the figure
    /// it would have; so is brake, which its message releases on CPU 5;
    /// lidar, on CPU 1 and released by nothing of it, keeps its bound. With
    /// `exclusive: []` no group can block a callback: the same figures are
    /// bounds. On one CPU as on several, and with no `concurrency:` at all
    /// (rclcpp's default group holds both callbacks).
    #[test]
    fn a_pool_s_bounds_are_withheld_where_its_executor_can_starve() {
        let contract = |concurrency: &str| {
            CONTRACT
                .replace("  detect:\n", &format!("  detect:\n{concurrency}"))
                .replace(
                    "      detect: { trigger: { input: [scan] }, output: [obstacles], max_latency: 12ms }\n",
                    "      detect: { trigger: { input: [scan] }, output: [obstacles], max_latency: 12ms }\n      \
                     watch: { trigger: { timer: { rate: 200Hz } }, output: [obstacles], max_latency: 1ms }\n",
                )
        };
        let shared = contract("    concurrency: { exclusive: [[detect, watch]] }\n");
        let free = contract("    concurrency: { exclusive: [] }\n");
        // A group of one callback cannot block it (#34).
        let alone = contract("    concurrency: { exclusive: [[detect]] }\n");
        let plan = PLAN
            .replace(
                "priority: 20, core: 2, budget: 8ms",
                "priority: 20, cpus: [2, 3], budgets: { detect: 8ms, watch: 500us }",
            )
            .replace("priority: 30, core: 2,", "priority: 30, core: 1,")
            .replace("priority: 25, core: 2,", "priority: 25, core: 5,");
        assert_ne!(plan, PLAN);
        let q = quiet();
        let mut host: Vec<&str> = q.iter().map(String::as_str).collect();
        host.push("terms:\n  executor_handoff: { longest: 100us, source: test }\n");
        let r = run(LAUNCH, &shared, &plan, &host, false);
        let bounds = run(LAUNCH, &free, &plan, &host, false);
        let one = run(LAUNCH, &alone, &plan, &host, false);
        assert_eq!(ms(&one, "/detect"), ms(&bounds, "/detect"));
        assert!(ms(&one, "/detect").is_some(), "{:?}", kind(&one, "/detect"));
        for node in ["/detect", "/brake"] {
            assert_eq!(kind(&r, node), Kind::NotBounded, "{node}");
            assert_eq!(ms(&r, node), None, "{node}");
            let figure = pooled(&r, node);
            assert!(figure.is_some(), "{node}: {:?}", missing(&r, node));
            assert_eq!(
                figure,
                ms(&bounds, node),
                "{node}: the figure is the bound it would be"
            );
            assert!(
                missing(&r, node)
                    .iter()
                    .any(|m| m.contains("/detect/scan and /detect/watch share")
                        && m.contains("Teper")),
                "{node}: {:?}",
                missing(&r, node)
            );
        }
        // Each callback of the set is named, not only the first (#34).
        let watch = r
            .paths
            .iter()
            .find(|p| p.node == "/detect" && p.path == "watch")
            .unwrap();
        assert_eq!(watch.kind, Kind::NotBounded, "{watch:?}");
        assert_eq!(ms(&r, "/lidar"), ms(&bounds, "/lidar"));
        assert!(
            ms(&r, "/lidar").is_some(),
            "above the pool, released by nothing of it"
        );
        let table = r.render();
        let detect = pooled(&r, "/detect").unwrap();
        assert!(
            table.contains(&format!(
                "{detect:.2} ms if the executor were work-conserving"
            )),
            "{table}"
        );
        assert!(!table.contains(&format!("over {detect:.2} ms")), "{table}");
        let said: Vec<String> = r
            .diagnostics()
            .into_iter()
            .filter(|d| d.rule_id == "response-time" && d.message.contains("#572"))
            .map(|d| d.message)
            .collect();
        assert!(said.iter().any(|m| m.starts_with("/brake/")), "{said:?}");
        assert!(said.iter().any(|m| m.starts_with("/detect/")), "{said:?}");
        assert!(!said.iter().any(|m| m.starts_with("/lidar/")), "{said:?}");
        // With no group that can block a callback, nothing names it, and
        // the pool's bound says what it assumes.
        assert!(
            !bounds
                .render()
                .contains("if the executor were work-conserving")
        );
        assert!(
            matches!(kind(&bounds, "/detect"), Kind::Bounded { why, .. } if why.contains(POOL_ASSUMPTION)),
            "{:?}",
            kind(&bounds, "/detect")
        );
        assert!(
            !bounds
                .diagnostics()
                .iter()
                .any(|d| d.message.contains("#572"))
        );
        // Composables of a multi-threaded container. `a` states no
        // `concurrency:`: rclcpp's default group holds its callback and its
        // parameter services, so even one path is withheld. `b` states
        // `exclusive: []`: its callback is alone in its group and keeps its
        // bound, which charges a's work as interference, and says what it
        // assumes.
        let launch = r#"<launch>
  <node_container pkg="rclcpp_components" exec="component_container_mt" name="box" namespace="/">
    <composable_node pkg="p" plugin="p::A" name="a"/>
    <composable_node pkg="p" plugin="p::B" name="b"/>
  </node_container>
</launch>"#;
        let boxed = "nodes:
  a:
    pub: { x: {} }
    paths:
      tick: { trigger: { timer: { rate: 50Hz } }, output: [x], max_latency: 20ms }
  b:
    concurrency: { exclusive: [] }
    pub: { y: {} }
    paths:
      tick: { trigger: { timer: { rate: 50Hz } }, output: [y], max_latency: 20ms }
topics:
  /x: { type: std_msgs/msg/Header, pub: [a/x] }
  /y: { type: std_msgs/msg/Header, pub: [b/y] }
";
        let box_plan = "target: posix
priority_assignment: manual
resources: { rt_priority_band: { min: 10, max: 40 } }
overrides:
  box: { sched_class: SCHED_FIFO, priority: 20, core: 2, sleep_setup: 0us }
  a: { budget: 4ms, sleep_setup: 0us }
  b: { budget: 4ms, sleep_setup: 0us }
";
        let r = run(launch, boxed, box_plan, &host, false);
        assert_eq!(kind(&r, "/a"), Kind::NotBounded);
        assert!(
            missing(&r, "/a")
                .iter()
                .any(|m| m.contains("/a states no `concurrency:`")),
            "{:?}",
            missing(&r, "/a")
        );
        assert!(pooled(&r, "/a").is_some(), "{:?}", missing(&r, "/a"));
        assert!(ms(&r, "/b").is_some(), "{:?}", kind(&r, "/b"));
        assert!(
            matches!(kind(&r, "/b"), Kind::Bounded { why, .. } if why.contains(POOL_ASSUMPTION)),
            "{:?}",
            kind(&r, "/b")
        );
        // On one CPU as on several.
        let one = PLAN
            .replace(
                "priority: 20, core: 2, budget: 8ms",
                "priority: 20, core: 2, budgets: { detect: 8ms, watch: 500us }",
            )
            .replace("priority: 30, core: 2,", "priority: 30, core: 1,")
            .replace("priority: 25, core: 2,", "priority: 25, core: 4,");
        let r1 = run(LAUNCH, &shared, &one, &host, false);
        assert_eq!(kind(&r1, "/detect"), Kind::NotBounded);
        assert!(
            pooled(&r1, "/detect").is_some(),
            "{:?}",
            missing(&r1, "/detect")
        );
    }

    #[test]
    fn a_pool_on_several_cpus_is_serialised() {
        let contract = CONTRACT.replace(
            "  detect:\n",
            "  detect:\n    concurrency: { exclusive: [] }\n",
        );
        let plan = PLAN.replace("priority: 20, core: 2,", "priority: 20, cpus: [2, 3],");
        assert_ne!(plan, PLAN);
        let q = quiet();
        let mut host: Vec<&str> = q.iter().map(String::as_str).collect();
        let r = run(LAUNCH, &contract, &plan, &host, false);
        assert!(
            missing(&r, "/detect")
                .iter()
                .any(|m| m.contains("terms.executor_handoff")),
            "{:?}",
            missing(&r, "/detect")
        );
        let handoff = "terms:\n  executor_handoff: { longest: 100us, source: test }\n";
        host.push(handoff);
        let r = run(LAUNCH, &contract, &plan, &host, false);
        // The pool and the threads it exchanges messages with settle
        // together (#525). detect, released by lidar's message: 8 ms and its
        // hand-off of 100 us, lidar's 2 ms, and brake's 3 ms once with the
        // 1 ms its message takes. brake is released by detect's own message,
        // so in detect's window it is counted by detect's runs there, not by
        // a jitter that holds detect's whole window, which counted it twice
        // (16.1 ms) (#528). Since #594 a run of brake released before
        // detect's window, by detect's run before it, can still be pending
        // as it starts, so each is late by brake's window less its cost:
        // 16.1 ms again, now for that.
        assert_eq!(figure(&r, "/detect"), Some(16.1));
        assert_eq!(figure(&r, "/lidar"), Some(2.0), "above the pool");
        // brake: released by detect's message, now with detect's jitter
        // (3 ms), its window (14.1 ms) and the 1 ms transit, less than a
        // period. Its window holds two of its runs and lidar's (8 ms), and
        // counted run by run it ends by 6.1 ms (8.0 ms before #528, when
        // detect's window was 16.1 and the jitter passed a period). With
        // detect's window at 16.1 again (#594), so is brake's: 8.0 ms.
        assert_eq!(figure(&r, "/brake"), Some(8.0));
        // On CPU 2, which carries the pool's work, the case leaves the pool
        // out (#35). brake, released by the pool's message, is claimed only in
        // the copy with its releases as given, whose arithmetic is all the
        // checker judges, so it is not proved.
        above_a_pool(&r, &["/lidar", "/brake"], &["/detect"]);
        assert!(
            !matches!(kind(&r, "/brake"), Kind::Proved { .. }),
            "{:?}",
            kind(&r, "/brake")
        );
        // brake on a CPU outside the pool's set: its release comes from the
        // pool's bound, which nothing proves, so brake is not proved either,
        // though the core states it a period and a jitter (#527).
        let apart = plan.replace("priority: 25, core: 2,", "priority: 25, core: 5,");
        assert_ne!(apart, plan);
        let r5 = run(LAUNCH, &contract, &apart, &host, false);
        assert!(figure(&r5, "/brake").is_some());
        assert!(
            matches!(kind(&r5, "/brake"), Kind::Bounded { .. }),
            "{:?}",
            kind(&r5, "/brake")
        );
        // Under SCHED_RR, not bounded, as on one CPU.
        let rr = plan.replace(
            "detect: { sched_class: SCHED_FIFO,",
            "detect: { sched_class: SCHED_RR,",
        );
        assert_ne!(rr, plan);
        let r = run(LAUNCH, &contract, &rr, &host, false);
        assert!(
            missing(&r, "/detect")
                .iter()
                .any(|m| m.contains("SCHED_RR"))
        );
        // brake below the pool on CPU 2: the pool's work, released by lidar's
        // message, is charged to it.
        let low = plan.replace("priority: 25, core: 2,", "priority: 15, core: 2,");
        assert_ne!(low, plan);
        let r = run(LAUNCH, &contract, &low, &host, false);
        assert_eq!(
            figure(&r, "/detect"),
            Some(10.1),
            "lidar's 2 ms and its own 8.1"
        );
        // Since #594 a run of detect released before brake's window can
        // wait while CPU 3 is busy and then run on CPU 2 inside it, so the
        // pool's work there is late by detect's window less its cost, and
        // two of its runs fit: 20.3 ms (13.1 before, by detect's releases).
        assert_eq!(
            figure(&r, "/brake"),
            Some(20.3),
            "its 3 ms, lidar's 2, detect's 8.1 twice"
        );
    }

    /// #522: play_launch's multi-threaded container on CPUs 2 and 3 pins
    /// its workers, one per CPU, and its composables are bounded with the
    /// CPUs credited; in rclcpp's own container (stock) they are free and
    /// bounded serialised. Two composables, each a 20 ms timer of 8 ms:
    /// serialised, each waits for the other (16 ms and its hand-offs);
    /// pinned, the other counts half (4 ms). A composable is a group of its
    /// own, so with one composable nothing is gained.
    #[test]
    fn a_pinned_containers_composables_are_bounded_with_its_cpus() {
        let launch = r#"<launch>
  <node_container pkg="rclcpp_components" exec="component_container_mt" name="box" namespace="/">
    <composable_node pkg="p" plugin="p::A" name="a"/>
    <composable_node pkg="p" plugin="p::B" name="b"/>
  </node_container>
</launch>"#;
        let contract = r#"
nodes:
  a:
    concurrency: { exclusive: [] }
    pub: { x: {} }
    paths:
      tick: { trigger: { timer: { rate: 50Hz } }, output: [x], max_latency: 20ms }
  b:
    concurrency: { exclusive: [] }
    pub: { y: {} }
    paths:
      tick: { trigger: { timer: { rate: 50Hz } }, output: [y], max_latency: 20ms }
topics:
  /x: { type: std_msgs/msg/Header, pub: [a/x] }
  /y: { type: std_msgs/msg/Header, pub: [b/y] }
"#;
        let plan = "target: posix
priority_assignment: manual
resources: { rt_priority_band: { min: 10, max: 40 } }
overrides:
  box: { sched_class: SCHED_FIFO, priority: 20, cpus: [2, 3], sleep_setup: 0us }
  a: { budget: 8ms, sleep_setup: 0us }
  b: { budget: 8ms, sleep_setup: 0us }
";
        let q = quiet();
        let mut host: Vec<&str> = q.iter().map(String::as_str).collect();
        host.push("terms:\n  executor_handoff: { longest: 100us, source: test }\n");
        let pinned = run_in(launch, contract, plan, &host, false, false);
        let stock = run_in(launch, contract, plan, &host, false, true);
        // The serialised core's certificate claims a bound it gives: the
        // stock container's, not the pinned one's lower bound (#35).
        assert!(
            pinned.pool_twins.is_empty(),
            "{}",
            pinned.certificates().unwrap()
        );
        let claims = |r: &Responses| {
            r.pool_twins
                .iter()
                .map(|(c, _)| c.claims.len())
                .sum::<usize>()
        };
        assert_eq!(claims(&stock), 2, "{}", stock.certificates().unwrap());
        for n in ["/a", "/b"] {
            assert_eq!(figure(&stock, n), Some(16.2), "{n}: serialised");
            assert_eq!(
                figure(&pinned, n),
                Some(12.2),
                "{n}: the other's 8 ms counts 4"
            );
            assert!(
                matches!(kind(&pinned, n), Kind::Bounded { row: "R8", why } if why.contains("pinned one per CPU")),
                "{:?}",
                kind(&pinned, n)
            );
        }
    }

    /// #572: play_launch's pinned container dispatches by rclcpp#2702's
    /// rule and keeps every group in its pool. `a` states no `concurrency:`,
    /// so its timer shares rclcpp's default group with its parameter
    /// services, and is bounded there all the same, resting on the dispatch;
    /// so is `b`, with `exclusive: []`. In rclcpp's own container `a` is
    /// withheld for starvation. A fixed priority of 1 pins too.
    #[test]
    fn a_pinned_pool_keeps_a_group_of_several_on_its_workers() {
        let launch = r#"<launch>
  <node_container pkg="rclcpp_components" exec="component_container_mt" name="box" namespace="/">
    <composable_node pkg="p" plugin="p::A" name="a"/>
    <composable_node pkg="p" plugin="p::B" name="b"/>
  </node_container>
</launch>"#;
        let contract = r#"
nodes:
  a:
    pub: { x: {} }
    paths:
      tick: { trigger: { timer: { rate: 50Hz } }, output: [x], max_latency: 20ms }
  b:
    concurrency: { exclusive: [] }
    pub: { y: {} }
    paths:
      tick: { trigger: { timer: { rate: 50Hz } }, output: [y], max_latency: 20ms }
topics:
  /x: { type: std_msgs/msg/Header, pub: [a/x] }
  /y: { type: std_msgs/msg/Header, pub: [b/y] }
"#;
        let plan = |priority: u32| {
            format!(
                "target: posix
priority_assignment: manual
resources: {{ rt_priority_band: {{ min: 1, max: 40 }} }}
overrides:
  box: {{ sched_class: SCHED_FIFO, priority: {priority}, cpus: [2, 3], sleep_setup: 0us }}
  a: {{ budget: 8ms, sleep_setup: 0us }}
  b: {{ budget: 8ms, sleep_setup: 0us }}
"
            )
        };
        let q = quiet();
        let mut host: Vec<&str> = q.iter().map(String::as_str).collect();
        host.push("terms:\n  executor_handoff: { longest: 100us, source: test }\n");
        let missing =
            |r: &Responses, n: &str| match &r.paths.iter().find(|p| p.node == n).unwrap().outcome {
                Outcome::Unbounded { missing, .. } => missing.join("; "),
                other => panic!("{n}: {other:?}"),
            };
        let pinned = run_in(launch, contract, &plan(20), &host, false, false);
        for n in ["/a", "/b"] {
            assert!(
                matches!(kind(&pinned, n), Kind::Bounded { why, .. }
                    if why.contains("pinned one per CPU") && why.contains(FAIR_POOL)
                        && !why.contains(POOL_ASSUMPTION)),
                "{n}: {:?}",
                kind(&pinned, n)
            );
        }
        let said = pinned.render();
        assert!(!said.contains("one priority below"), "{said}");
        // On one CPU no worker is pinned apart (#34): not the pinned pool's
        // dispatch, so a group of several stays starvable.
        let one = plan(20).replace("cpus: [2, 3]", "cpus: [2]");
        let single = run_in(launch, contract, &one, &host, false, false);
        let why = missing(&single, "/a");
        assert!(
            why.contains(WORK_CONSERVING) && !why.contains(FAIR_POOL),
            "{why}"
        );
        // rclcpp's own container: starvable, as #577.
        let stock = run_in(launch, contract, &plan(20), &host, false, true);
        assert!(missing(&stock, "/a").contains(WORK_CONSERVING));
        assert!(
            matches!(kind(&stock, "/b"), Kind::Bounded { why, .. }
                if why.contains(POOL_ASSUMPTION) && !why.contains(FAIR_POOL)),
            "{:?}",
            kind(&stock, "/b")
        );
        // Priority 1: pinned as well, no group runs below the workers now.
        let bottom = run_in(launch, contract, &plan(1), &host, false, false);
        assert!(
            matches!(kind(&bottom, "/a"), Kind::Bounded { why, .. }
                if why.contains("pinned one per CPU") && why.contains(FAIR_POOL)),
            "{:?}",
            kind(&bottom, "/a")
        );
    }

    /// #572, ros-contract #172: a pinned pool of play_launch's executor is
    /// written as a pool case (format 11): its dispatch stated
    /// work-conserving and pinned by the replay test, its two composables'
    /// timers as jobs, a more urgent thread on CPU 2 as `above`, and one
    /// bound for every job. The real checker certifies it, and it stays
    /// bounded, never proved. Controls: half the bound is not shown; rclcpp's
    /// own container writes no pool case (its dispatch can starve); with no
    /// hand-off stated, the case is not written and says what it needs.
    #[test]
    fn a_pinned_pool_is_written_as_a_pool_case_and_certified() {
        let launch = r#"<launch>
  <node pkg="p" exec="hi" name="hi"/>
  <node_container pkg="rclcpp_components" exec="component_container_mt" name="box" namespace="/">
    <composable_node pkg="p" plugin="p::A" name="a"/>
    <composable_node pkg="p" plugin="p::B" name="b"/>
  </node_container>
</launch>"#;
        let contract = r#"
nodes:
  hi:
    pub: { h: {} }
    paths:
      tick: { trigger: { timer: { rate: 100Hz } }, output: [h], max_latency: 5ms }
  a:
    pub: { x: {} }
    paths:
      tick: { trigger: { timer: { rate: 50Hz } }, output: [x], max_latency: 20ms }
  b:
    concurrency: { exclusive: [] }
    pub: { y: {} }
    paths:
      tick: { trigger: { timer: { rate: 50Hz } }, output: [y], max_latency: 20ms }
topics:
  /h: { type: std_msgs/msg/Header, pub: [hi/h] }
  /x: { type: std_msgs/msg/Header, pub: [a/x] }
  /y: { type: std_msgs/msg/Header, pub: [b/y] }
"#;
        let plan = "target: posix
priority_assignment: manual
resources: { rt_priority_band: { min: 1, max: 40 } }
overrides:
  hi: { sched_class: SCHED_FIFO, priority: 30, core: 2, budget: 1ms, sleep_setup: 0us }
  box: { sched_class: SCHED_FIFO, priority: 20, cpus: [2, 3], sleep_setup: 0us }
  a: { budget: 4ms, sleep_setup: 0us }
  b: { budget: 4ms, sleep_setup: 0us }
";
        let q = quiet();
        let mut host: Vec<&str> = q.iter().map(String::as_str).collect();
        let bare = run_in(launch, contract, plan, &host, false, false);
        assert!(bare.pool_cases.is_empty());
        assert!(
            bare.pool_unwritten
                .iter()
                .any(|(t, why)| t == "/box" && why.contains("executor_handoff")),
            "{:?}",
            bare.pool_unwritten
        );
        host.push("terms:\n  executor_handoff: { longest: 100us, source: test }\n");
        let r = run_in(launch, contract, plan, &host, false, false);
        assert_eq!(r.pool_cases.len(), 1, "{:?}", r.pool_unwritten);
        assert!(r.pool_twins.is_empty(), "no arithmetic twin beside it");
        // #31: through ros-contract's certificate crate (checked in
        // `certificates`), without a checker too.
        assert!(r.certificates().unwrap().contains("\"format\":11"));
        let (case, names) = &r.pool_cases[0];
        let json = serde_json::to_value(case).unwrap();
        assert_eq!(json["format"], 11);
        let pool = &json["facts"]["pool"];
        assert_eq!(pool["thread"], "/box");
        assert_eq!(pool["set"], serde_json::json!([2, 3]));
        assert_eq!(pool["dispatch"], "work-conserving");
        assert_eq!(pool["pinned_by"]["test"], PINNED_BY_TEST);
        assert_eq!(pool["handoff"], 100_000);
        for premise in ["fifo", "set_fixed", "confined"] {
            assert_eq!(pool[premise], true, "{premise}");
        }
        assert_eq!(pool["suspends"], false);
        assert_eq!(names.len(), 2, "{names:?}");
        let jobs = json["facts"]["jobs"].as_array().unwrap();
        assert!(
            jobs.iter()
                .all(|j| j["releases"] == "proved" && j["period"] == 20_000_000),
            "{jobs:?}"
        );
        let above = json["facts"]["above"].as_array().unwrap();
        assert!(
            above.iter().any(|a| a["name"] == "/hi/tick"
                && a["cpu"] == 2
                && a["priority"] == "above"
                && a.get("R").is_none()),
            "{above:?}"
        );
        let largest = ["/a", "/b"]
            .into_iter()
            .map(|n| figure(&r, n).unwrap())
            .fold(0.0, f64::max);
        // The serialised core's window, which the pinned figure is below.
        assert!(
            case.claim.r as f64 / MS >= largest,
            "{} {largest}",
            case.claim.r
        );
        // rclcpp's own container: its dispatch can starve, no pool case.
        let stock = run_in(launch, contract, plan, &host, false, true);
        assert!(stock.pool_cases.is_empty() && stock.pool_unwritten.is_empty());
        let Some(exe) = real_checker("a_pinned_pool_is_written_as_a_pool_case_and_certified")
        else {
            return;
        };
        let mut checked = r.clone();
        checked.check_with_lean(&Checker::Found(exe.clone()));
        assert_eq!(
            checked.pool_verdicts,
            vec![(
                "/box".to_string(),
                PoolVerdict::Certified { r: case.claim.r }
            )],
            "{:?}",
            checked.lean
        );
        for n in ["/a", "/b"] {
            assert!(
                matches!(kind(&checked, n), Kind::Bounded { why, .. }
                    if why.contains("format 11") && why.contains(POOL_CASE_ASSUMES)),
                "{n}: {:?}",
                kind(&checked, n)
            );
        }
        let note = checked.lean.clone().unwrap_or_default();
        assert!(note.contains("1 of 1 pools"), "{note}");
        let mut short = r.clone();
        short.pool_cases[0].0.claim.r /= 2;
        short.check_with_lean(&Checker::Found(exe.clone()));
        assert_eq!(
            short.pool_verdicts,
            vec![("/box".to_string(), PoolVerdict::NotShown)]
        );
        // #694: with no run, `confined` is stated, and says so.
        assert!(note.contains("/box's confined: stated, no run"), "{note}");
        assert!(
            matches!(kind(&checked, "/a"), Kind::Bounded { why, .. }
                if why.contains("(confined: stated, no run)")),
            "{:?}",
            kind(&checked, "/a")
        );
        // With a run, the run's reading of the pool's own set decides, and
        // another pool's failure does not.
        let pool = |cpus: &str, spanning: &str, unread: &str, readings: u32| {
            format!(
                r#"{{"cpus":{cpus},"readings":{readings},"spanning":{spanning},"unread":{unread}}}"#
            )
        };
        let against = |pools: &[String]| {
            let dir = tempfile::tempdir().unwrap();
            std::fs::write(
                dir.path().join("premises.json"),
                format!(
                    r#"{{"format":1,"run":{{"start_unix_ms":0,"end_unix_ms":1000}},"premises":[{{"premise":"pool_confined","status":"failed","detail":"d","pools":[{}]}}]}}"#,
                    pools.join(",")
                ),
            )
            .unwrap();
            let mut x = r.clone();
            x.against_run(dir.path());
            (
                x.pool_cases[0].0.facts.pool.confined,
                x.pool_confined["/box"].clone(),
                x,
            )
        };
        let acpi = r#"[[{"irq":9,"name":"acpi","cpus":[0]},[2,3]]]"#;
        let (c, why, failed) = against(&[pool("[2,3]", acpi, "[]", 3)]);
        assert_eq!(c, Some(false), "{why}");
        assert!(
            why.starts_with("confined: false, probed by the run at"),
            "{why}"
        );
        assert!(why.contains("irq 9 acpi may run on CPUs 2-3"), "{why}");
        let (c, why, held) = against(&[pool("[2,3]", "[]", "[]", 3), pool("[4,5]", acpi, "[]", 3)]);
        assert_eq!(c, Some(true), "another pool's failure: {why}");
        assert!(
            why.contains("probed by the run at") && why.contains("held over 3 readings"),
            "{why}"
        );
        let (c, why, unread) = against(&[pool("[2,3]", "[]", "[41]", 3)]);
        assert_eq!(c, None, "a mask not read: {why}");
        let (c, why, elsewhere) = against(&[pool("[4,5]", "[]", "[]", 3)]);
        assert_eq!(c, None, "the run did not read the set: {why}");
        assert!(why.contains("did not read CPUs 2-3"), "{why}");
        // No premises.json: not known, never the stated true.
        let mut none = r.clone();
        none.against_run(tempfile::tempdir().unwrap().path());
        assert_eq!(none.pool_cases[0].0.facts.pool.confined, None);
        // The checker: a probe that failed is no certified pool; one that
        // held is, and says it was probed.
        let mut failed = failed;
        failed.check_with_lean(&Checker::Found(exe.clone()));
        assert!(
            !matches!(failed.pool_verdicts[0].1, PoolVerdict::Certified { .. }),
            "{:?}",
            failed.pool_verdicts
        );
        // Not known is never read as held: the checker does not certify it.
        for (what, mut x) in [
            ("a mask not read", unread),
            ("a set not read", elsewhere),
            ("no premises.json", none),
        ] {
            x.check_with_lean(&Checker::Found(exe.clone()));
            assert!(
                !matches!(x.pool_verdicts[0].1, PoolVerdict::Certified { .. }),
                "{what}: {:?}",
                x.pool_verdicts
            );
        }
        let mut held = held;
        held.check_with_lean(&Checker::Found(exe));
        assert!(
            matches!(held.pool_verdicts[0].1, PoolVerdict::Certified { .. }),
            "{:?} {:?}",
            held.pool_verdicts,
            held.lean
        );
        let note = held.lean.clone().unwrap_or_default();
        assert!(
            note.contains("/box's confined: probed by the run at"),
            "{note}"
        );
    }

    /// ros-contract #208: a thread below a pinned pool, on a CPU of its set,
    /// is written as a below-pool case (format 14) with the pool's case and
    /// the charge the checker proves, and the real checker certifies it.
    /// Controls: a claim halved is refused; a thread below the pool on a
    /// CPU outside the set has no such case; with no pool case written, no
    /// below-pool case is either.
    #[test]
    fn a_thread_below_a_pinned_pool_is_certified_with_the_pool_s_charge() {
        let launch = r#"<launch>
  <node pkg="p" exec="hi" name="hi"/>
  <node pkg="p" exec="lo" name="lo"/>
  <node pkg="p" exec="far" name="far"/>
  <node_container pkg="rclcpp_components" exec="component_container_mt" name="box" namespace="/">
    <composable_node pkg="p" plugin="p::A" name="a"/>
    <composable_node pkg="p" plugin="p::B" name="b"/>
  </node_container>
</launch>"#;
        let contract = r#"
nodes:
  hi:
    pub: { h: {} }
    paths:
      tick: { trigger: { timer: { rate: 100Hz } }, output: [h], max_latency: 5ms }
  lo:
    pub: { l: {} }
    paths:
      tick: { trigger: { timer: { rate: 10Hz } }, output: [l], max_latency: 90ms }
  far:
    pub: { f: {} }
    paths:
      tick: { trigger: { timer: { rate: 10Hz } }, output: [f], max_latency: 90ms }
  a:
    pub: { x: {} }
    paths:
      tick: { trigger: { timer: { rate: 50Hz } }, output: [x], max_latency: 20ms }
  b:
    concurrency: { exclusive: [] }
    pub: { y: {} }
    paths:
      tick: { trigger: { timer: { rate: 50Hz } }, output: [y], max_latency: 20ms }
topics:
  /h: { type: std_msgs/msg/Header, pub: [hi/h] }
  /l: { type: std_msgs/msg/Header, pub: [lo/l] }
  /f: { type: std_msgs/msg/Header, pub: [far/f] }
  /x: { type: std_msgs/msg/Header, pub: [a/x] }
  /y: { type: std_msgs/msg/Header, pub: [b/y] }
"#;
        let plan = "target: posix
priority_assignment: manual
resources: { rt_priority_band: { min: 1, max: 40 } }
overrides:
  hi: { sched_class: SCHED_FIFO, priority: 30, core: 2, budget: 1ms, sleep_setup: 0us }
  lo: { sched_class: SCHED_FIFO, priority: 10, core: 3, budget: 2ms, sleep_setup: 0us }
  far: { sched_class: SCHED_FIFO, priority: 10, core: 5, budget: 2ms, sleep_setup: 0us }
  box: { sched_class: SCHED_FIFO, priority: 20, cpus: [2, 3], sleep_setup: 0us }
  a: { budget: 4ms, sleep_setup: 0us }
  b: { budget: 4ms, sleep_setup: 0us }
";
        let q = quiet();
        let mut host: Vec<&str> = q.iter().map(String::as_str).collect();
        let bare = run_in(launch, contract, plan, &host, false, false);
        assert!(bare.pool_cases.is_empty() && bare.below_cases.is_empty());
        host.push("terms:\n  executor_handoff: { longest: 100us, source: test }\n");
        let r = run_in(launch, contract, plan, &host, false, false);
        assert_eq!(r.pool_cases.len(), 1, "{:?}", r.pool_unwritten);
        assert_eq!(r.below_cases.len(), 1, "{:?}", r.below_unwritten);
        // #31: through ros-contract's certificate crate (checked in
        // `certificates`), without a checker too.
        assert!(r.certificates().unwrap().contains("\"format\":14"));
        let (case, names) = &r.below_cases[0];
        let json = serde_json::to_value(case).unwrap();
        assert_eq!(json["format"], 14);
        assert_eq!(json["cpu"], 3);
        assert_eq!(json["pool"]["format"], 11);
        assert_eq!(json["core"]["format"], 5);
        assert_eq!(json["core"]["check"], "answer");
        assert_eq!(json["core"]["r_ends"], "tail");
        assert!(json["core"]["facts"].get("tail_cost").is_none());
        let tasks = json["core"]["facts"]["tasks"].as_array().unwrap();
        assert!(
            tasks.iter().all(|t| t["level"].as_u64() >= Some(1)),
            "{tasks:?}"
        );
        assert_eq!(names, &vec!["/lo/tick".to_string()]);
        // Charged by the pool case's bound, no lower than the CPU's own.
        let own = figure(&r, "/lo").unwrap();
        assert!(case.core.claims[0].r as f64 / MS >= own);
        let Some(exe) =
            real_checker("a_thread_below_a_pinned_pool_is_certified_with_the_pool_s_charge")
        else {
            return;
        };
        let mut checked = r.clone();
        checked.check_with_lean(&Checker::Found(exe.clone()));
        assert_eq!(
            checked.below_certified.get("/lo/tick"),
            Some(&case.core.claims[0].r),
            "{:?}",
            checked.lean
        );
        assert!(
            matches!(kind(&checked, "/lo"), Kind::Bounded { why, .. } if why.contains("format 14")),
            "{:?}",
            kind(&checked, "/lo")
        );
        assert!(!checked.below_certified.contains_key("/far/tick"));
        // Tight both ways: half the claim, and one nanosecond under it, are
        // refused.
        for less in [case.core.claims[0].r / 2, 1] {
            let mut short = r.clone();
            short.below_cases[0].0.core.claims[0].r -= less;
            short.check_with_lean(&Checker::Found(exe.clone()));
            assert!(short.below_certified.is_empty(), "{less}: {:?}", short.lean);
        }
    }

    /// #236: a thread released by two of a pool's callbacks, as rt_av_demo's
    /// brake by the detector's `detect` and its watchdog timer path (#532),
    /// is released by each stream. It was named, NOT BOUNDED. detect is a
    /// pool on CPUs 2 and 3, brake alone on CPU 5.
    #[test]
    fn a_thread_two_of_a_pools_callbacks_release_is_bounded() {
        let contract = CONTRACT.replace(
            "  detect:\n",
            "  detect:\n    concurrency: { exclusive: [] }\n",
        );
        let watch = contract.replace(
            "      detect: { trigger: { input: [scan] }, output: [obstacles], max_latency: 12ms }\n",
            "      detect: { trigger: { input: [scan] }, output: [obstacles], max_latency: 12ms }\n      \
             watch: { trigger: { timer: { rate: 100Hz } }, output: [obstacles], max_latency: 1ms }\n",
        );
        assert_ne!(watch, contract);
        let place = |budgets: &str| {
            let p = PLAN
                .replace(
                    "priority: 20, core: 2, budget: 8ms",
                    &format!("priority: 20, cpus: [2, 3], budgets: {{ {budgets} }}"),
                )
                .replace("priority: 25, core: 2,", "priority: 25, core: 5,");
            assert_ne!(p, PLAN);
            p
        };
        let q = quiet();
        let mut host: Vec<&str> = q.iter().map(String::as_str).collect();
        host.push("terms:\n  executor_handoff: { longest: 100us, source: test }\n");
        let one = run(LAUNCH, &contract, &place("detect: 8ms"), &host, false);
        let two = run(
            LAUNCH,
            &watch,
            &place("detect: 8ms, watch: 100us"),
            &host,
            false,
        );
        assert_eq!(figure(&one, "/brake"), Some(3.0));
        // Five of its runs can be pending at once: the 100 Hz watch's and
        // detect's messages, each late by its producer's window and jitter.
        assert_eq!(figure(&two, "/brake"), Some(15.0));
        assert!(
            matches!(kind(&two, "/brake"), Kind::Bounded { .. }),
            "{:?}",
            kind(&two, "/brake")
        );
    }

    /// P15: lidar below the detector, a pool on CPUs 2 and 3, releases the
    /// pool's 8 ms `detect`; the pool's own 200 Hz `watch` costs 500 us. Its
    /// bound counted `detect` with a jitter that held its own window, so the
    /// two raised each other and lidar had none (the demo at a 500 us tick,
    /// #532). Counted by lidar's runs in its own window, it settles.
    /// #35, ros-contract #172: a multi-threaded executor's serialised core
    /// is written as a case whose arithmetic the pinned checker judges, with
    /// a claim for each of its callbacks whose bound the core gives. The
    /// executor stays bounded, naming the reduction, and so does lidar, which
    /// shares a CPU with its work.
    #[test]
    fn a_pool_s_serialised_core_has_its_arithmetic_checked() {
        let contract = CONTRACT
            .replace("  detect:\n", "  detect:\n    concurrency: { exclusive: [] }\n")
            .replace(
                "      detect: { trigger: { input: [scan] }, output: [obstacles], max_latency: 12ms }\n",
                "      detect: { trigger: { input: [scan] }, output: [obstacles], max_latency: 12ms }\n      \
                 watch: { trigger: { timer: { rate: 200Hz } }, output: [obstacles], max_latency: 1ms }\n",
            );
        let plan = PLAN
            .replace(
                "priority: 30, core: 2, budget: 2ms",
                "priority: 15, core: 2, budget: 2ms",
            )
            .replace(
                "priority: 20, core: 2, budget: 8ms",
                "priority: 20, cpus: [2, 3], budgets: { detect: 8ms, watch: 500us }",
            )
            .replace("priority: 25, core: 2,", "priority: 25, core: 5,");
        let q = quiet();
        let mut host: Vec<&str> = q.iter().map(String::as_str).collect();
        host.push("terms:\n  executor_handoff: { longest: 100us, source: test }\n");
        let mut r = run(LAUNCH, &contract, &plan, &host, false);
        assert_eq!(r.pool_twins.len(), 1, "{}", r.certificates().unwrap());
        let (case, names) = &r.pool_twins[0];
        assert!(case.id.ends_with("-serialised"), "{}", case.id);
        let claimed: Vec<String> = case
            .claims
            .iter()
            .map(|c| names[ix(c.task)].clone())
            .collect();
        assert!(
            !claimed.is_empty() && claimed.iter().all(|n| n.starts_with("/detect")),
            "{claimed:?}"
        );
        for node in ["/detect", "/lidar"] {
            assert!(
                matches!(kind(&r, node), Kind::Bounded { .. }),
                "{node}: {:?}",
                kind(&r, node)
            );
        }
        let Some(exe) = real_checker("a_pool_s_serialised_core_has_its_arithmetic_checked") else {
            return;
        };
        // Controls, each refused: a claim of half the bound, and the
        // window stated as it was with the pool's first cost raised.
        let mut short = r.clone();
        short.pool_twins[0].0.claims[0].r /= 2;
        short.check_with_lean(&Checker::Found(exe.clone()));
        assert_eq!(short.pool_arithmetic, (claimed.len() - 1, claimed.len()));
        assert_eq!(short.lean_rejected.len(), 1, "{:?}", short.lean_rejected);
        let mut costly = r.clone();
        costly.pool_twins[0].0.facts.tasks[0].cost += 3_000_000;
        costly.check_with_lean(&Checker::Found(exe.clone()));
        assert!(
            costly.pool_arithmetic.0 < claimed.len(),
            "{:?}",
            costly.pool_arithmetic
        );
        r.check_with_lean(&Checker::Found(exe));
        assert!(r.lean_rejected.is_empty(), "{:?}", r.lean_rejected);
        assert_eq!(r.pool_arithmetic, (claimed.len(), claimed.len()));
        assert!(
            r.lean
                .as_deref()
                .is_some_and(|l| l.contains("serialised onto one CPU")
                    && l.contains("an arithmetic check only")
                    && l.contains("pinned, not proved, for play_launch's pinned container")
                    && l.contains("assumed of rclcpp's")
                    && !l.contains("is not proved")),
            "{:?}",
            r.lean
        );
        // The arithmetic accepted proves nothing: the pool stays bounded.
        for node in ["/detect", "/lidar"] {
            assert!(
                matches!(kind(&r, node), Kind::Bounded { .. }),
                "{node}: {:?}",
                kind(&r, node)
            );
        }
    }

    #[test]
    fn a_thread_below_a_pool_it_releases_is_bounded() {
        let contract = CONTRACT
            .replace("  detect:\n", "  detect:\n    concurrency: { exclusive: [] }\n")
            .replace(
                "      detect: { trigger: { input: [scan] }, output: [obstacles], max_latency: 12ms }\n",
                "      detect: { trigger: { input: [scan] }, output: [obstacles], max_latency: 12ms }\n      \
                 watch: { trigger: { timer: { rate: 200Hz } }, output: [obstacles], max_latency: 1ms }\n",
            );
        let plan = PLAN
            .replace(
                "priority: 30, core: 2, budget: 2ms",
                "priority: 15, core: 2, budget: 2ms",
            )
            .replace(
                "priority: 20, core: 2, budget: 8ms",
                "priority: 20, cpus: [2, 3], budgets: { detect: 8ms, watch: 500us }",
            )
            .replace("priority: 25, core: 2,", "priority: 25, core: 5,");
        let q = quiet();
        let mut host: Vec<&str> = q.iter().map(String::as_str).collect();
        host.push("terms:\n  executor_handoff: { longest: 100us, source: test }\n");
        let found = run(LAUNCH, &contract, &plan, &host, false);
        // Counted by detect's jitter alone, with the rounds taking each
        // thread's least bound, it was 39.2 ms, and 29.9 by detect's runs.
        // Since #594 the pool's work on CPU 2 is late by its window less its
        // cost, and detect's window grows with lidar's, which releases it:
        // the two settle at 159.5 ms and 138.3 ms.
        assert_eq!(figure(&found, "/lidar"), Some(159.5));
        assert!(
            matches!(kind(&found, "/lidar"), Kind::Bounded { .. }),
            "{:?}",
            kind(&found, "/lidar")
        );
        assert_eq!(figure(&found, "/detect"), Some(138.3));
        // Where lidar's timer can be set late (50 us of setup), its lateness
        // counts `detect` by what was left over as it read the clock, and
        // `detect` is released by lidar's end from its timer's time, which
        // holds lidar's lateness and window together (#549). Counted by
        // lidar's lateness plus its window, the two parts each held lidar's
        // response, and at 50 Hz the rounds settled past the lateness cap,
        // with no bound. Slower, the bounds are as before, and lower than
        // counted by `detect`'s arrival alone (in brackets).
        let late = plan.replace(
            "priority: 15, core: 2, budget: 2ms",
            "priority: 15, core: 2, budget: 2ms, sleep_setup: 50us",
        );
        assert_ne!(late, plan);
        // Since #594 the pool's work on CPU 2 is late by its window less its
        // cost (a run of it can wait while CPU 3 is busy, then run on CPU 2):
        // at 50 Hz the rounds no longer settle, and the rest are higher
        // (before: 60.85, 25.45, 17.35, 18.55).
        for (hz, want) in [
            ("50Hz", None),
            ("33Hz", Some(27.85)), // (39.85)
            ("25Hz", Some(18.55)), // (21.25)
            ("20Hz", Some(19.75)), // (21.25)
        ] {
            let c = contract.replace(
                "sample: { trigger: { timer: { rate: 50Hz } }",
                &format!("sample: {{ trigger: {{ timer: {{ rate: {hz} }} }}"),
            );
            assert!(hz == "50Hz" || c != contract);
            let found = run(LAUNCH, &c, &late, &host, false);
            assert_eq!(
                figure(&found, "/lidar"),
                want,
                "{hz}: {:?}",
                kind(&found, "/lidar")
            );
        }
    }

    #[test]
    fn composables_of_a_container_share_its_thread() {
        let launch = |exec: &str| {
            format!(
                r#"<launch>
  <node pkg="p" exec="lidar" name="lidar"/>
  <node_container pkg="rclcpp_components" exec="{exec}" name="box" namespace="/">
    <composable_node pkg="p" plugin="p::Detect" name="detect"/>
    <composable_node pkg="p" plugin="p::Brake" name="brake"/>
  </node_container>
</launch>"#
            )
        };
        let plan = PLAN.to_string()
            + "  box: { sched_class: SCHED_FIFO, priority: 20, core: 2, budget: 8ms }\n";
        let q = quiet();
        let q: Vec<&str> = q.iter().map(String::as_str).collect();
        let of = |exec: &str, isolated, stock| {
            run_in(&launch(exec), CONTRACT, &plan, &q, isolated, stock)
        };
        let r = of("component_container", false, true);
        assert_eq!(figure(&r, "/detect"), figure(&r, "/brake"), "one thread");
        assert_eq!(figure(&r, "/brake"), Some(15.0));
        // #35: a multi-threaded container's executor is a pool of threads on
        // CPU 2, bounded as one thread once its hand-off is stated, and
        // never with a default for it.
        let r = of("component_container_mt", false, false);
        assert!(
            missing(&r, "/brake")
                .iter()
                .any(|m| m.contains("terms.executor_handoff") && m.contains("/box")),
            "{:?}",
            missing(&r, "/brake")
        );
        let handoff = "terms:\n  executor_handoff: { longest: 100us, source: test }\n";
        let mut with: Vec<&str> = q.clone();
        with.push(handoff);
        let mt = |isolated| {
            run_in(
                &launch("component_container_mt"),
                CONTRACT,
                &plan,
                &with,
                isolated,
                false,
            )
        };
        let r = mt(false);
        assert_eq!(figure(&r, "/detect"), figure(&r, "/brake"), "one pool");
        assert_eq!(
            figure(&r, "/brake"),
            Some(15.2),
            "15 ms, and 100 us for each of two runs"
        );
        // No certificate states the pool; lidar, above it, is (#35).
        above_a_pool(&r, &["/lidar"], &["/detect", "/brake"]);
        // In a process of its own, `component_node` runs a pool too.
        let r = of("component_container_mt", true, false);
        assert!(missing(&r, "/brake")[0].contains("terms.executor_handoff"));
        let r = mt(true);
        assert_eq!(figure(&r, "/brake"), Some(5.1), "a process of its own");
        // #49: brake alone in a process of its own; detect stays on the
        // container's executor. With a multi-threaded container and no
        // hand-off stated, detect is not bounded.
        let only_brake = || {
            crate::ros::composable_processes::ComposableProcesses::Only(std::sync::Arc::new(
                |n: &str| n == "/brake",
            ))
        };
        let r = run_with(
            &launch("component_container_mt"),
            CONTRACT,
            &plan,
            &q,
            only_brake(),
            false,
        );
        assert!(missing(&r, "/detect")[0].contains("terms.executor_handoff"));
        // With one thread, both are bounded, and no longer as one thread.
        let r = run_with(
            &launch("component_container"),
            CONTRACT,
            &plan,
            &q,
            only_brake(),
            true,
        );
        let (brake, detect) = (figure(&r, "/brake"), figure(&r, "/detect"));
        assert!(brake.is_some() && detect.is_some(), "{brake:?} {detect:?}");
        assert_ne!(brake, detect, "brake is not on detect's thread");
        // By rank, brake comes before detect: 3 twice, lidar 2, and detect's 8
        // when it is running, a window of 16. Counted run by run (#492), its
        // second run is released at least 1 later than the first.
        let r = of("component_container", false, false);
        assert_eq!(figure(&r, "/brake"), Some(15.0));
        assert_eq!(figure(&r, "/detect"), Some(15.0));

        // The container's schedule is theirs, with none of their own.
        let own = |node: &str, prio| {
            format!("{node}: {{ sched_class: SCHED_FIFO, priority: {prio}, core: 2, ")
        };
        let only_box = plan
            .replace(&own("detect", 20), "detect: { ")
            .replace(&own("brake", 25), "brake: { ");
        let r = run(
            &launch("component_container"),
            CONTRACT,
            &only_box,
            &q,
            false,
        );
        assert_eq!(figure(&r, "/brake"), Some(15.0));
    }

    mod lean_differential;
}
