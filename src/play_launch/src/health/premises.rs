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
//! --against` asks it of the nodes a bound rests on.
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
            Status::Unknown => 1,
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
) -> Vec<Premise> {
    vec![
        priorities(findings, planned),
        throttling(host),
        suspension(rows, expected),
        single_publish(rows, expected),
        message_order(rows, expected),
        middleware_locks(locks),
    ]
}

fn premise(premise: &'static str, status: Status, detail: String) -> Premise {
    Premise {
        premise,
        status,
        detail,
        largest_ns: None,
        stated_ns: None,
        nodes: None,
    }
}

/// The premises read from what the interceptor reported.
const FROM_EVENTS: &[&str] = &[
    "suspension",
    "single_publish",
    "message_order",
    "middleware_locks",
    CALLBACK_COSTS,
];

/// With `lost` events lost from the interceptor's rings (P22), a premise
/// read from them that held may have held only because what broke it was
/// lost: it is unknown, saying so. A failed one stays failed, since what
/// failed it was seen.
pub fn after_loss(premises: &mut [Premise], lost: u64) {
    if lost == 0 {
        return;
    }
    let why = format!(
        "; {lost} event(s) were lost from the interceptor, so this is not shown (unverified)"
    );
    for p in premises
        .iter_mut()
        .filter(|p| FROM_EVENTS.contains(&p.premise))
    {
        if p.status == Status::Held {
            p.status = Status::Unknown;
            p.detail.push_str(&why);
        }
        for n in p.nodes.iter_mut().flat_map(|n| n.values_mut()) {
            if n.status == Status::Held {
                n.status = Status::Unknown;
                n.detail.push_str(&why);
            }
        }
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
        .filter(|p| p.status != Status::Held)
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
        after_loss(&mut none, 0);
        assert_eq!(none, all());
        let mut lost = all();
        after_loss(&mut lost, 3);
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
        }
    }

    fn held_locks() -> LockInputs {
        locks_with(
            vec![hold("/lidar", Some(20_000))],
            Some(Ok(Some((30_000, "measured.posix.middleware_locks".into())))),
        )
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
            &held_locks(),
        );
        assert!(ok.iter().all(|p| p.status == Status::Held), "{ok:?}");
        assert!(conditions(&ok).is_empty());

        // Nothing read: every premise unknown, none held.
        let none = judge(&[], 0, None, &[], None, &LockInputs::default());
        assert!(none.iter().all(|p| p.status == Status::Unknown), "{none:?}");
        assert_eq!(conditions(&none).len(), 6);

        // Throttling: on, the fair server, and a runtime of the whole period.
        let on = |h: HostReads| {
            status(
                &judge(&[], 1, Some(&h), &[], None, &LockInputs::default()),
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
                &judge(&[], 1, None, rows, Some(&nodes), &LockInputs::default()),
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
        let p = judge(&[], 1, None, &[twice], Some(&nodes), &LockInputs::default());
        assert_eq!(status(&p, "single_publish"), Status::Failed);
        assert_eq!(status(&p, "suspension"), Status::Held);
        let p = judge(
            &[],
            1,
            None,
            &[row("/lidar", 0, Some(0))],
            Some(&nodes),
            &LockInputs::default(),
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
        let p = judge(&[lost], 1, None, &[], None, &LockInputs::default());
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
}
