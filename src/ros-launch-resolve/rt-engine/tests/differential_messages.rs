//! Differential with messages, across partitioned CPUs (#34): the engine
//! against a bound composed only of what ros-contract proves.
//!
//! **The reference.** Two proved pieces, at the pinned tag:
//!
//! - **On each CPU**, the response-time bound of `Solves` in
//!   `proofs/RlmProofs/Rta/Response.lean`, ported in `common/proved.rs`
//!   (`bounds()` of `proofs/simulate_rta.py`).
//! - **Between callbacks**, `Streams.propagate` in
//!   `proofs/RlmProofs/Check/Arrivals.lean`: the stream a path emits has the
//!   period of the stream that triggers it, and its jitter is that stream's
//!   plus `worst - best`, `worst` being the path's response and the message's
//!   transit, `best` its least response. `RouteArrivals.lean` proves that a
//!   run's arrivals meet the propagated ones for streams that feed forward
//!   (ros-contract #140); for a cycle it does not, so the generator makes
//!   none. A ros-contract bump that changes either must change `reference`.
//!
//! `reference` iterates the propagation map from `Arrivals.bottom` (every
//! message stream strictly periodic), each worst case from the per-core bound
//! at the current jitters, until nothing moves: a proved holistic analysis.
//! A best case is the callback's stated one, else 0: a missing best case only
//! loosens a bound.
//!
//! **What is asserted.**
//!
//! - (a) The release a message gets in the engine's certificate
//!   ([`Analysis::stated`]) has the proved period. Its jitter can be below the
//!   proved one: the engine counts a message on the CPU of its cause with what
//!   releases it, so a producer's window need not hold what its own messages
//!   release. That premise is not proved, and format 5 states it so: no claim
//!   at the message's level or below on its CPU is proved. Each is counted.
//! - (b) Every claim the engine certifies as proved (the format-5 case
//!   `sched_rta` builds, see `proved_claims`) is at or above the reference.
//! - (c) An engine bound below the reference is allowed only where it is not
//!   proved: the engine counts a message with what releases it, which the
//!   certificate cannot state. Each such case is counted.
//! - Where the reference does not settle (a jitter passes a hundred periods),
//!   nothing the engine says about that system is proved.
//!
//! With `$RTA_CHECK` set, the proved cases go to ros-contract's checker, and
//! every claim must be answered `bounded`.

mod common;
use common::proved::{Task, formula, solve};

use ros_launch_rt_engine::{
    Analysis, Arrival, Callback, Core, Dispatch, Fact, Ns, Outcome, Release, Thread, analyse,
    certificate::{Case, Premises, Producer, case},
    simulate::Random,
};
use std::collections::BTreeSet;

/// The case's line as ros-contract's certificate crate writes it, `Err`
/// where the crate refuses it or where it differs from this crate's own
/// serde writer, JSON-equal (#31).
fn line<T: ros_launch_rt_engine::cert_line::CertLine + serde::Serialize>(
    c: &T,
) -> Result<String, String> {
    let l = c.line().map_err(|e| e.to_string())?;
    ros_launch_rt_engine::certificate::same_as_old_writer(c, &l)?;
    Ok(l)
}

/// One callback of a generated system.
#[derive(Debug, Clone)]
struct Cb {
    core: usize,
    /// The thread's place on its core, 0 the most urgent.
    level: u64,
    /// 0 the most urgent.
    rank: u64,
    cost: Ns,
    best: Option<Ns>,
    source: Source,
}

#[derive(Debug, Clone, Copy)]
enum Source {
    Timer {
        period: Ns,
        jitter: Ns,
    },
    /// A message from an earlier callback, at most `transit` on its way.
    After {
        producer: usize,
        transit: Ns,
    },
}

/// Feed-forward systems: callbacks in order, each released by a timer or by
/// one earlier callback's message, on two or three CPUs of one to three
/// ranked threads each.
fn draw(r: &mut Random) -> Vec<Cb> {
    let cores = 2 + r.below(2) as usize;
    let threads: Vec<u64> = (0..cores).map(|_| 1 + r.below(3)).collect();
    let n = 3 + r.below(6) as usize;
    let mut out: Vec<Cb> = Vec::new();
    for i in 0..n {
        let core = r.below(cores as u64) as usize;
        let level = r.below(threads[core]);
        let source = if i == 0 || r.below(5) < 2 {
            let period = 20 + r.below(61);
            Source::Timer {
                period,
                jitter: [0, 0, r.below(period / 2)][r.below(3) as usize],
            }
        } else {
            Source::After {
                producer: r.below(i as u64) as usize,
                transit: r.below(4),
            }
        };
        let period = root_period(&out, source);
        let cost = 1 + r.below(period / 8);
        let best = match r.below(3) {
            0 => None,
            1 => Some(cost),
            _ => Some(1 + r.below(cost)),
        };
        out.push(Cb {
            core,
            level,
            rank: r.below(2),
            cost,
            best,
            source,
        });
    }
    out
}

fn root_period(cbs: &[Cb], mut s: Source) -> Ns {
    loop {
        match s {
            Source::Timer { period, .. } => return period,
            Source::After { producer, .. } => s = cbs[producer].source,
        }
    }
}

fn cbs_producer(cbs: &[Cb], i: usize) -> usize {
    match cbs[i].source {
        Source::After { producer, .. } => producer,
        Source::Timer { .. } => i,
    }
}

fn name(i: usize) -> String {
    format!("c{i}")
}

/// The engine's cores: thread `level` at priority `10 - level`, ranked.
fn cores(cbs: &[Cb]) -> Vec<Core> {
    let n = cbs.iter().map(|c| c.core).max().unwrap() + 1;
    (0..n)
        .map(|core| {
            let levels: BTreeSet<u64> = cbs
                .iter()
                .filter(|c| c.core == core)
                .map(|c| c.level)
                .collect();
            Core {
                threads: levels
                    .into_iter()
                    .map(|level| Thread {
                        name: format!("p{core}t{level}"),
                        priority: 10 - level as i32,
                        dispatch: Dispatch::Ranked,
                        callbacks: cbs
                            .iter()
                            .enumerate()
                            .filter(|(_, c)| c.core == core && c.level == level)
                            .map(|(i, c)| Callback {
                                name: name(i),
                                cost: Fact::Known(c.cost),
                                best: c.best,
                                releases: vec![match c.source {
                                    Source::Timer { period, jitter } => {
                                        Release::Every(Fact::Known(Arrival { period, jitter }))
                                    }
                                    Source::After { producer, transit } => Release::After {
                                        callback: name(producer),
                                        transit: Fact::Known(transit),
                                    },
                                }],
                                rank: -(c.rank as i64),
                                tail: 0,
                            })
                            .collect(),
                        missing: vec![],
                    })
                    .collect(),
                ..Default::default()
            }
        })
        .collect()
}

/// The proved bound of every callback, `None` where it has none, and its
/// release's period and jitter, `None` where the propagation ran away.
struct Proved {
    response: Vec<Option<Ns>>,
    jitter: Vec<Option<Ns>>,
    period: Vec<Ns>,
}

/// The per-core bound of callback `i` at the jitters `j`: none where a task
/// on its CPU has run away.
fn worst(cbs: &[Cb], period: &[Ns], j: &[Option<Ns>], i: usize) -> Option<Ns> {
    let on: Vec<usize> = (0..cbs.len())
        .filter(|&k| cbs[k].core == cbs[i].core)
        .collect();
    let tasks: Option<Vec<Task>> = on
        .iter()
        .map(|&k| {
            Some(Task {
                level: cbs[k].level,
                rank: cbs[k].rank,
                threshold: cbs[k].level,
                cost: cbs[k].cost,
                period: period[k],
                jitter: j[k]?,
            })
        })
        .collect();
    formula(&tasks?, on.iter().position(|&k| k == i).unwrap())
}

/// The per-core bound of callback `i` at the jitters `j`, run to completion
/// taken away where `preemptible` (`common::proved::solve`): what the
/// pessimism record compares with.
fn worst_with(cbs: &[Cb], period: &[Ns], j: &[Ns], i: usize, preemptible: bool) -> Option<Ns> {
    let on: Vec<usize> = (0..cbs.len())
        .filter(|&k| cbs[k].core == cbs[i].core)
        .collect();
    let tasks: Vec<Task> = on
        .iter()
        .map(|&k| Task {
            level: cbs[k].level,
            rank: cbs[k].rank,
            threshold: cbs[k].level,
            cost: cbs[k].cost,
            period: period[k],
            jitter: j[k],
        })
        .collect();
    solve(
        &tasks,
        on.iter().position(|&k| k == i).unwrap(),
        preemptible,
    )
    .map(|s| s.response)
}

/// `Streams.propagate` iterated from `Arrivals.bottom` until it settles. A
/// jitter past a hundred of the longest period has run away (the worst cases
/// raise each other through the CPUs they share): it is set aside as
/// unbounded, and with it every stream whose path shares a CPU with it or
/// follows it. The others settle on their own.
fn reference(cbs: &[Cb]) -> Proved {
    let n = cbs.len();
    let period: Vec<Ns> = cbs.iter().map(|c| root_period(cbs, c.source)).collect();
    let away = 100 * period.iter().max().unwrap();
    let mut j: Vec<Option<Ns>> = vec![Some(0); n];
    for _ in 0..100_000 {
        let next: Vec<Option<Ns>> = (0..n)
            .map(|i| match cbs[i].source {
                Source::Timer { jitter, .. } => Some(jitter),
                Source::After { producer, transit } => {
                    let w = worst(cbs, &period, &j, producer)? + transit;
                    let best = cbs[producer].best.unwrap_or(0);
                    Some(j[producer]? + w.saturating_sub(best)).filter(|&x| x <= away)
                }
            })
            .collect();
        if next == j {
            let response = (0..n).map(|i| worst(cbs, &period, &j, i)).collect();
            return Proved {
                response,
                jitter: j,
                period,
            };
        }
        j = next;
    }
    panic!("the propagation neither settled nor ran away on {cbs:?}");
}

/// Whether no callback on `core` follows, by messages and through any CPU,
/// another callback on `core`. Then the engine has nothing on it to count
/// with its cause: not a local message, nor one that comes back from another
/// CPU, which `by_runs` counts by the runs of what sent it (#359).
fn no_local_messages(cbs: &[Cb], core: usize) -> bool {
    (0..cbs.len()).filter(|&i| cbs[i].core == core).all(|i| {
        let mut k = i;
        while let Source::After { producer, .. } = cbs[k].source {
            if cbs[producer].core == core {
                return false;
            }
            k = producer;
        }
        true
    })
}

/// The CPUs on which no bound counts a message with its cause, directly or
/// through a release it propagates: no local message on the CPU, and every
/// callback on it released by a timer or by a callback on such a CPU. The
/// largest such set: CPUs that feed each other qualify together, since there
/// the engine's propagation is the proof's map with longer worst cases and no
/// best case subtracted, so its fixed point is no smaller.
fn plain_cores(cbs: &[Cb]) -> BTreeSet<usize> {
    let mut plain: BTreeSet<usize> = (0..cores(cbs).len())
        .filter(|&c| no_local_messages(cbs, c))
        .collect();
    loop {
        let keep: BTreeSet<usize> = plain
            .iter()
            .copied()
            .filter(|&c| {
                cbs.iter().all(|cb| match cb.source {
                    Source::After { producer, .. } if cb.core == c => {
                        plain.contains(&cbs[producer].core)
                    }
                    _ => true,
                })
            })
            .collect();
        if keep == plain {
            return plain;
        }
        plain = keep;
    }
}

/// The engine's own figures for one generated system.
struct Engine {
    found: Analysis,
    cores: Vec<Core>,
    /// Each callback's bound, by its index.
    bound: Vec<Option<Ns>>,
    /// The claims certified as proved, by callback index, with the claim.
    proved: Vec<(usize, Ns)>,
    /// The cases those claims are in.
    cases: Vec<Case>,
    /// Each callback's release jitter as the certificate states it.
    jitter: Vec<Option<Ns>>,
}

/// What `sched_rta` certifies as proved for each core, in the order it does
/// it (`resolve/src/ros/sched_rta.rs`, the cases it builds): the core with
/// each message stated by a period and a jitter, the claims the inequalities
/// do not give dropped where a message is on the core, and of the rest those
/// on a level more urgent than every message, in the format-5 case. The
/// claims `sched_rta` sets aside as counted run by run are kept here, which
/// only makes the assertions stricter.
fn engine(cbs: &[Cb]) -> Engine {
    let cores = cores(cbs);
    let found = analyse(&cores);
    let index = |n: &str| n[1..].parse::<usize>().unwrap();
    let mut bound = vec![None; cbs.len()];
    for (c, core) in cores.iter().enumerate() {
        let names = core.threads.iter().flat_map(|t| &t.callbacks);
        for (cb, v) in names.zip(&found.verdicts[c]) {
            if let Outcome::Bounded(x) = v.outcome {
                bound[index(&cb.name)] = Some(x);
            }
        }
    }
    let (mut proved, mut cases) = (Vec::new(), Vec::new());
    let mut jitter = vec![None; cbs.len()];
    for (c, core) in cores.iter().enumerate() {
        let stated = found.stated(core);
        for cb in stated.threads.iter().flat_map(|t| &t.callbacks) {
            if let [Release::Every(Fact::Known(a))] = cb.releases[..] {
                jitter[index(&cb.name)] = Some(a.jitter);
            }
        }
        let names: Vec<String> = stated
            .threads
            .iter()
            .flat_map(|t| &t.callbacks)
            .map(|c| c.name.clone())
            .collect();
        let messages: Vec<usize> = stated
            .threads
            .iter()
            .flat_map(|t| &t.callbacks)
            .zip(core.threads.iter().flat_map(|t| &t.callbacks))
            .enumerate()
            .filter(|(_, (s, c))| s.releases != c.releases)
            .map(|(i, _)| i)
            .collect();
        let Ok(mut all) = case(
            &stated,
            &found.verdicts[c],
            &format!("cpu-{c}"),
            Producer {
                name: "differential".into(),
                version: "0".into(),
            },
            Premises {
                budgeted: false,
                suspends: false,
            },
        ) else {
            continue;
        };
        if !messages.is_empty() {
            all.drop_unstated();
        }
        let (proof, _given) = all.split_releases(&messages);
        for claim in &proof.claims {
            proved.push((index(&names[claim.task]), claim.r));
        }
        if !proof.claims.is_empty() {
            cases.push(proof);
        }
    }
    Engine {
        found,
        cores,
        bound,
        proved,
        cases,
        jitter,
    }
}

const SYSTEMS: u64 = 5_000;

#[derive(Default, Debug)]
struct Tally {
    systems: u64,
    /// Callbacks with no proved bound: the propagation ran away, or a CPU is
    /// full.
    unsettled: u64,
    compared: u64,
    messages: u64,
    across: u64,
    best: u64,
    equal: u64,
    above: u64,
    below_unproved: u64,
    /// Messages stated with a jitter below the proved one.
    tighter: u64,
    /// Messages whose route counts no message with its cause.
    plain_messages: u64,
    /// Compared callbacks on a CPU where no bound counts one so.
    plain: u64,
    proved: u64,
    causes: std::collections::BTreeMap<&'static str, u64>,
    shown: u64,
}

#[test]
fn a_bound_below_the_proved_one_is_never_proved() {
    let mut r = Random::new(140);
    let mut t = Tally::default();
    let mut lines = Vec::new();
    for _ in 0..SYSTEMS {
        let cbs = draw(&mut r);
        let e = engine(&cbs);
        t.systems += 1;
        let p = reference(&cbs);
        let plain = plain_cores(&cbs);
        // Where the propagation ran away, nothing that waits on it is proved.
        for i in 0..cbs.len() {
            if p.response[i].is_none() {
                t.unsettled += 1;
                assert!(
                    e.proved.iter().all(|&(k, _)| k != i),
                    "c{i} proved without a proved bound on {cbs:?}"
                );
            }
        }
        // (a) Each message's stated release.
        for (core, c) in e.cores.iter().enumerate() {
            let stated = e.found.stated(c);
            for (s, orig) in stated
                .threads
                .iter()
                .flat_map(|t| &t.callbacks)
                .zip(c.threads.iter().flat_map(|t| &t.callbacks))
            {
                if s.releases == orig.releases {
                    continue;
                }
                let i: usize = s.name[1..].parse().unwrap();
                let [Release::Every(Fact::Known(a))] = s.releases[..] else {
                    panic!("{} stated as {:?}", s.name, s.releases);
                };
                assert_eq!(a.period, p.period[i], "{} on cpu {core}", s.name);
                if plain.contains(&cbs[i].core) && plain.contains(&cbs[cbs_producer(&cbs, i)].core)
                {
                    // No message counted with its cause on the way: the
                    // engine's propagation is the proof's or looser.
                    t.plain_messages += 1;
                    // Where the propagation ran away, the engine's jitter
                    // is past the same bound.
                    let away = 100 * p.period.iter().max().unwrap();
                    let proved = p.jitter[i].unwrap_or(away + 1);
                    assert!(
                        a.jitter >= proved,
                        "{}: jitter {} < proved {proved} on a plain route, {cbs:?}",
                        s.name,
                        a.jitter
                    );
                }
                if p.jitter[i].is_none_or(|proved| a.jitter < proved) {
                    // Tighter than the proof: the engine counted the message
                    // with what releases it. Nothing that can wait for it is
                    // proved: no claim at its level or below on its CPU.
                    t.tighter += 1;
                    for &(k, _) in &e.proved {
                        assert!(
                            cbs[k].core != core || cbs[k].level < cbs[i].level,
                            "c{k} proved beside {}, stated with jitter {} < proved {:?} on {cbs:?}",
                            s.name,
                            a.jitter,
                            p.jitter[i]
                        );
                    }
                }
            }
        }
        // (b) Every proved claim is at or above the reference.
        for &(i, claim) in &e.proved {
            let reference = p.response[i].expect("checked above");
            assert!(
                claim >= reference,
                "c{i}: proved {claim} < reference {reference} on {cbs:?}"
            );
            t.proved += 1;
        }
        // (c) and the record.
        let proved: BTreeSet<usize> = e.proved.iter().map(|&(i, _)| i).collect();
        for (i, (eng, refr)) in e.bound.iter().zip(&p.response).enumerate() {
            let (Some(eng), Some(refr)) = (eng, refr) else {
                continue;
            };
            t.compared += 1;
            t.plain += u64::from(plain.contains(&cbs[i].core));
            if let Source::After { producer, .. } = cbs[i].source {
                t.messages += 1;
                t.across += u64::from(cbs[producer].core != cbs[i].core);
                t.best += u64::from(cbs[producer].best.is_some_and(|b| b > 0));
            }
            match eng.cmp(refr) {
                std::cmp::Ordering::Equal => t.equal += 1,
                std::cmp::Ordering::Greater => {
                    t.above += 1;
                    // The jitters the engine states, and the proved ones.
                    let stated: Vec<Ns> = (0..cbs.len())
                        .map(|k| e.jitter[k].or(p.jitter[k]).unwrap_or(0))
                        .collect();
                    let proved: Vec<Ns> = p.jitter.iter().map(|x| x.unwrap_or(0)).collect();
                    let at = |j: &[Ns], pre| worst_with(&cbs, &p.period, j, i, pre);
                    let cause = if Some(*eng) == at(&proved, true) {
                        "run to completion"
                    } else if Some(*eng) == at(&stated, false) {
                        "looser jitter"
                    } else if Some(*eng) == at(&stated, true) {
                        "both"
                    } else if at(&stated, true).is_some_and(|x| *eng < x) {
                        "looser jitter, less where counted with its cause"
                    } else {
                        "other"
                    };
                    *t.causes.entry(cause).or_default() += 1;
                    if cause == "other" && t.shown < 5 {
                        t.shown += 1;
                        println!(
                            "OTHER c{i}: engine {eng} reference {refr} stated {stated:?} proved {proved:?} {cbs:?}"
                        );
                    }
                }
                std::cmp::Ordering::Less => {
                    assert!(
                        !proved.contains(&i),
                        "c{i}: {eng} < reference {refr}, and proved, on {cbs:?}"
                    );
                    // Only counting a message with its cause goes below the
                    // proof; on a CPU where none is, a bound below is a defect,
                    // proved or not.
                    assert!(
                        !plain.contains(&cbs[i].core),
                        "c{i}: {eng} < reference {refr} on a plain CPU, {cbs:?}"
                    );
                    t.below_unproved += 1;
                }
            }
        }
        lines.extend(e.cases.iter().map(|c| line(c).unwrap()));
    }
    println!("{t:?}");
    assert!(
        t.compared > 10_000 && t.messages > 3_000 && t.across > 1_000 && t.best > 1_000,
        "too few compared: {t:?}"
    );
    assert!(
        t.plain_messages > 1_000 && t.plain > 3_000,
        "too few plain: {t:?}"
    );
    assert!(!t.causes.contains_key("other"), "{t:?}");
    assert!(t.proved > 1_000 && t.unsettled < t.compared / 10, "{t:?}");
    let Ok(exe) = std::env::var("RTA_CHECK") else {
        eprintln!("SKIP: lean-rta: $RTA_CHECK names no rta-check executable (differential)");
        return;
    };
    let answers = ask(&exe, lines.join("\n") + "\n");
    assert_eq!(
        answers.len() as u64,
        t.proved,
        "one answer per proved claim"
    );
    let refused: Vec<_> = answers
        .iter()
        .filter(|a| a["answer"] != "bounded")
        .collect();
    assert!(refused.is_empty(), "{refused:#?}");
    eprintln!("lean-rta: differential: {} proved claims bounded", t.proved);
}

/// rta-check's answers, one per claim.
fn ask(exe: &str, input: String) -> Vec<serde_json::Value> {
    use std::io::Write;
    let mut child = std::process::Command::new(exe)
        .stdin(std::process::Stdio::piped())
        .stdout(std::process::Stdio::piped())
        .spawn()
        .unwrap_or_else(|e| panic!("{exe}: {e}"));
    let mut stdin = child.stdin.take().unwrap();
    let writer = std::thread::spawn(move || stdin.write_all(input.as_bytes()));
    let out = child.wait_with_output().unwrap();
    writer.join().unwrap().unwrap();
    assert!(out.status.success(), "{exe} failed");
    String::from_utf8_lossy(&out.stdout)
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect()
}
