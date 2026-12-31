//! A system's streams restated from the bounds its cases claim (#206, the
//! producer side of ros-contract's format 13).
//!
//! Format 13 judges a system's streams together: it assumes each one and
//! checks each hop, that the consumer's jitter covers the producer's jitter,
//! its claimed `R` and the delivery. The engine's own jitters need not pass.
//! It counts a message with what sends it, run by run, so the jitter it gives
//! a consumer can rest on a response shorter than any a claim states, and the
//! hop fails by the difference.
//!
//! [`restate`] finds jitters that do pass. From no jitter, each round claims
//! every producer's least bound at the jitters so far ([`least`]) and gives
//! each consumer what the hop asks for. A bound only grows with a jitter, so
//! the rounds rise, and where they stop every hop holds with nothing to spare.
//! Where they do not stop there is no such set of jitters, and it says so
//! ([`Refusal`]): a round that is not the last is never a bound.
//!
//! **The claim is the least the checker accepts**, not the busy period. The
//! checker times job `q` of a busy period from its own release, at least
//! `q * T - J` after the period starts, so a busy period of several jobs is
//! longer than any response in it. A claim of the whole period would hand the
//! next consumer that length as jitter.
//!
//! Nothing here is trusted: the checker judges the restated system, and what
//! it does not accept is not proved.

use crate::{
    HORIZON, Ns,
    certificate::{
        Claim, End, FORMAT_JOINT, Facts, Releases, SystemCase, Task, at, busy, charged, demand,
        found, ix, solves_up_to,
    },
};

/// Rounds of [`restate`] before it gives up.
pub const ROUNDS: usize = 1000;

/// What [`restate`] needs of a case that the case does not carry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Shape {
    /// What the core states as blocking: [`crate::Core::blocking`], summed.
    pub section: Ns,
    /// How many of its tasks are callbacks. They come first, then the loads,
    /// which claim nothing.
    pub callbacks: usize,
}

/// A system whose streams' jitters follow from its own claims.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Restated {
    /// As format 13, its id and its cases' ending in `-joint`.
    pub system: SystemCase,
    /// The rounds it took.
    pub rounds: usize,
    /// The consumers left without a stream, stated `"unproved"`: what sends to
    /// each is at or below a task whose own releases nothing proves, so the
    /// checker would bound no such sender and refuse the whole system for it.
    pub unproved: Vec<End>,
}

/// Why a system has no restated one.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Refusal {
    /// The tasks release each other in a circle, each one's messages the
    /// next's, with no timer in it: nothing bounds when any of them runs.
    Cycle(Vec<End>),
    /// This task, which sends to another, has no bound within the horizon at
    /// the jitters reached, which only grow.
    NoBound(End),
    /// This timer can be set late by its period or more at the jitters
    /// reached, so a tick can be skipped, which no proof covers.
    TimerSkips(End),
    /// The jitters were still growing after this many rounds.
    NotSettled(usize),
    /// No stream is left whose sender the checker could bound.
    NoStream,
}

/// The id of a restated system or of one of its cases.
pub fn joint_id(id: &str) -> String {
    format!("{id}-joint")
}

/// The least bound the checker accepts for task `i` of `facts`, with its busy
/// period and its jobs, on a core that states `section` as blocking. `None`
/// where its busy period does not end within the horizon.
pub fn least(facts: &Facts, i: usize, section: Ns) -> Option<Claim> {
    let charged = charged(facts);
    let own = facts.tasks[i].cost;
    let me = &charged[i];
    let length = busy(&charged, i, section)?;
    let jobs = found(&charged, i, section, length, own);
    // Job `q` is released at least `q * T - J` after the busy period starts.
    let r = jobs
        .ends
        .iter()
        .enumerate()
        .map(|(q, end)| end.saturating_sub((q as Ns * me.period).saturating_sub(me.jitter)))
        .max()?
        .max(1);
    // An end not found within the horizon is written 0, which no bound covers.
    solves_up_to(&charged, i, &jobs, r, own).then_some(Claim {
        task: at(i),
        r,
        found: jobs,
    })
}

/// How late the timer of task `i` can be set by the more urgent work: the
/// checker's `set_late` rule. `None` where it does not end in a period.
fn lateness(tasks: &[Task], i: usize, section: Ns) -> Option<Ns> {
    let me = &tasks[i];
    let mut late: Ns = 1;
    loop {
        if late >= me.period {
            return None;
        }
        let next = tasks
            .iter()
            .filter(|t| t.level < me.level)
            .map(|t| demand(t, late))
            .fold(section, Ns::saturating_add);
        if next <= late {
            return Some(late);
        }
        late = next;
    }
}

/// The most urgent level of `facts` with a task whose releases nothing
/// proves: no claim at it or below is one the checker bounds.
fn cut(facts: &Facts) -> u64 {
    facts
        .tasks
        .iter()
        .filter(|t| t.releases == Some(Releases::Unproved))
        .map(|t| t.level)
        .min()
        .unwrap_or(u64::MAX)
}

/// The tasks of a circle of messages, in the order they send, if there is one.
fn cycle(system: &SystemCase) -> Option<Vec<End>> {
    let sender = |e: End| {
        system
            .streams
            .iter()
            .find(|s| s.consumer == e)
            .map(|s| s.producer)
    };
    system.streams.iter().find_map(|s| {
        let mut seen = vec![s.consumer];
        while let Some(from) = sender(*seen.last()?) {
            if let Some(at) = seen.iter().position(|&e| e == from) {
                let mut circle = seen.split_off(at);
                circle.reverse();
                return Some(circle);
            }
            seen.push(from);
        }
        None
    })
}

/// `system` with each stream's consumer given the jitter its producer's claim
/// asks for, and every callback the checker can bound claimed at its least
/// ([`least`]). `shapes` has one entry per case. See the module's text.
pub fn restate(system: &SystemCase, shapes: &[Shape]) -> Result<Restated, Refusal> {
    restate_within(ROUNDS, system, shapes)
}

/// [`restate`], giving up after `rounds` rounds.
pub fn restate_within(
    rounds: usize,
    system: &SystemCase,
    shapes: &[Shape],
) -> Result<Restated, Refusal> {
    if let Some(circle) = cycle(system) {
        return Err(Refusal::Cycle(circle));
    }
    let mut out = SystemCase {
        format: FORMAT_JOINT,
        id: joint_id(&system.id),
        routes: None,
        chains: None,
        ..system.clone()
    };
    for c in &mut out.cases {
        c.id = joint_id(&c.id);
        c.claims.clear();
    }

    // One stream the checker cannot follow refuses the whole system, so each
    // such one is left out first, and its consumer, unproved, may cut others.
    let mut unproved = Vec::new();
    loop {
        let cases = &out.cases;
        let Some(k) = out.streams.iter().position(|s| {
            let facts = &cases[ix(s.producer.case)].facts;
            facts.tasks[ix(s.producer.task)].level >= cut(facts)
        }) else {
            break;
        };
        let consumer = out.streams.remove(k).consumer;
        out.cases[ix(consumer.case)].facts.tasks[ix(consumer.task)].releases =
            Some(Releases::Unproved);
        unproved.push(consumer);
    }
    if out.streams.is_empty() {
        return Err(Refusal::NoStream);
    }

    // From below: no lateness, and no jitter where a message releases.
    for s in &out.streams {
        out.cases[ix(s.consumer.case)].facts.tasks[ix(s.consumer.task)].jitter = 0;
    }
    for t in out.cases.iter_mut().flat_map(|c| &mut c.facts.tasks) {
        if let Some(l) = &t.set_late {
            t.jitter = l.base_jitter;
        }
    }
    let mut settled = None;
    for round in 1..=rounds {
        let mut next: Vec<(End, Ns)> = Vec::new();
        for (case, c) in out.cases.iter().enumerate() {
            let charged = charged(&c.facts);
            for (task, t) in charged.iter().enumerate() {
                if let Some(l) = &t.set_late {
                    let end = End {
                        case: at(case),
                        task: at(task),
                    };
                    let late =
                        lateness(&charged, task, l.section).ok_or(Refusal::TimerSkips(end))?;
                    next.push((end, l.base_jitter.saturating_add(late)));
                }
            }
        }
        for s in &out.streams {
            let p = s.producer;
            let facts = &out.cases[ix(p.case)].facts;
            let r = least(facts, ix(p.task), shapes[ix(p.case)].section)
                .ok_or(Refusal::NoBound(p))?
                .r;
            let jitter = facts.tasks[ix(p.task)]
                .jitter
                .saturating_add(r.saturating_sub(s.best))
                .saturating_add(s.dmax);
            if jitter > HORIZON {
                return Err(Refusal::NoBound(p));
            }
            next.push((s.consumer, jitter));
        }
        let mut moved = false;
        for (e, jitter) in next {
            let t = &mut out.cases[ix(e.case)].facts.tasks[ix(e.task)];
            moved |= t.jitter != jitter;
            t.jitter = jitter;
        }
        if !moved {
            settled = Some(round);
            break;
        }
    }
    let Some(rounds) = settled else {
        return Err(Refusal::NotSettled(rounds));
    };

    for (c, shape) in out.cases.iter_mut().zip(shapes) {
        let cut = cut(&c.facts);
        c.claims = (0..shape.callbacks)
            .filter(|&i| c.facts.tasks[i].level < cut)
            .filter_map(|i| least(&c.facts, i, shape.section))
            .collect();
    }
    Ok(Restated {
        system: out,
        rounds,
        unproved,
    })
}
