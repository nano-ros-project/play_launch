//! Restated systems (#206, [`ros_launch_rt_engine::joint`]) against three
//! things that do not share their arithmetic: a count of releases one by one,
//! ros-contract's Lean checker, and runs of the simulator.
//!
//! With `$RTA_CHECK` naming the checker (`just test-lean-rta`) each restated
//! system must hold jointly with every claim answered `bounded`, and each
//! claim one nanosecond lower must not be. Without it those tests say they
//! were not checked.

use ros_launch_rt_engine::{
    Arrival, Blocking, Callback, Core, Dispatch, Fact, Load, Ns, Outcome, Release, Thread, analyse,
    cert_line::{CertLine, round_trip},
    certificate::{
        Case, End, Premises, Producer, Releases, SetLate, Stream, SystemCase, at, case, ix,
        system_case,
    },
    joint::{Refusal, Restated, Shape, least, restate, restate_within},
    simulate::{Picks, Random, longest_from_arrival},
};
use std::io::Write;

const US: Ns = 1_000;
const MS: Ns = 1_000_000;

fn producer() -> Producer {
    Producer {
        name: "ros-launch-rt-engine".into(),
        version: "test".into(),
    }
}

fn callback(name: &str, cost: Ns, tail: Ns, rank: i64, release: Release) -> Callback {
    Callback {
        name: name.into(),
        cost: Fact::Known(cost),
        tail,
        best: None,
        releases: vec![release],
        rank,
    }
}

fn every(period: Ns, jitter: Ns) -> Release {
    Release::Every(Fact::Known(Arrival { period, jitter }))
}

fn after(callback: &str, transit: Ns) -> Release {
    Release::After {
        callback: callback.into(),
        transit: Fact::Known(transit),
    }
}

fn thread(name: &str, priority: i32, dispatch: Dispatch, callbacks: Vec<Callback>) -> Thread {
    Thread {
        name: name.into(),
        priority,
        dispatch,
        callbacks,
        missing: vec![],
    }
}

/// The system of `cores` as the resolver writes it: each core's case with the
/// jitters the engine gives its messages, and a stream for each message.
/// `None` where a core does not fit a case.
fn system(cores: &[Core]) -> Option<(SystemCase, Vec<Shape>)> {
    let found = analyse(cores);
    let mut cases: Vec<Case> = Vec::new();
    let mut shapes = Vec::new();
    for (c, core) in cores.iter().enumerate() {
        let premises = Premises {
            budgeted: false,
            suspends: false,
        };
        cases.push(
            case(
                &found.stated(core),
                &found.verdicts[c],
                &format!("cpu-{c}"),
                producer(),
                premises,
            )
            .ok()?,
        );
        shapes.push(Shape {
            section: core
                .blocking
                .iter()
                .map(|b| match b.longest {
                    Fact::Known(x) => x,
                    Fact::Missing(_) => unreachable!(),
                })
                .sum(),
            callbacks: core.threads.iter().map(|t| t.callbacks.len()).sum(),
        });
    }
    let all: Vec<(End, &Callback)> = cores
        .iter()
        .enumerate()
        .flat_map(|(case, k)| {
            let cbs = k.threads.iter().flat_map(|t| &t.callbacks);
            cbs.enumerate().map(move |(task, cb)| {
                (
                    End {
                        case: at(case),
                        task: at(task),
                    },
                    cb,
                )
            })
        })
        .collect();
    let streams = all
        .iter()
        .filter_map(|(consumer, cb)| match &cb.releases[..] {
            [
                Release::After {
                    callback,
                    transit: Fact::Known(dmax),
                },
            ] => Some(Stream {
                consumer: *consumer,
                producer: all.iter().find(|(_, p)| &p.name == callback)?.0,
                best: 0,
                dmin: 0,
                dmax: *dmax,
            }),
            _ => None,
        })
        .collect();
    Some((system_case("system", producer(), cases, streams), shapes))
}

/// One or two CPUs with threads of one callback and threads that run several
/// by rank, some at one priority, released by timers and by each other's
/// messages, with tails, interrupts and sections no thread preempts.
fn random_cores(r: &mut Random, cpus: usize, tails: bool) -> Vec<Core> {
    let mut names: Vec<String> = Vec::new();
    let mut cores = Vec::new();
    for c in 0..cpus {
        let mut threads = Vec::new();
        for t in 0..1 + r.below(3) {
            let several = r.below(2) == 0;
            let callbacks = (0..if several { 2 + r.below(2) } else { 1 })
                .map(|k| {
                    let name = format!("c{c}t{t}k{k}");
                    let release = if names.is_empty() || r.below(2) == 0 {
                        let period = [10, 20, 40, 50][r.below(4) as usize] * MS;
                        every(period, r.below(3) * 700 * US)
                    } else {
                        let from = &names[r.below(names.len() as u64) as usize];
                        after(from, r.below(3) * 150 * US)
                    };
                    names.push(name.clone());
                    let tail = if tails { r.below(3) * 90 * US } else { 0 };
                    callback(
                        &name,
                        200 * US + r.below(2500) * US,
                        tail,
                        // A thread of one callback has no order to state.
                        if several { r.below(3) as i64 } else { 0 },
                        release,
                    )
                })
                .collect();
            let dispatch = if several {
                Dispatch::Ranked
            } else {
                Dispatch::AnyOrder
            };
            // Of a few priorities, so that some threads tie.
            let priority = 10 + r.below(4) as i32;
            threads.push(thread(&format!("c{c}t{t}"), priority, dispatch, callbacks));
        }
        let load = Load {
            name: "irq".into(),
            above: None,
            work: Fact::Known((
                40 * US,
                Arrival {
                    period: 4 * MS,
                    jitter: 0,
                },
            )),
            also: vec![],
            after: None,
        };
        cores.push(Core {
            threads,
            loads: if r.below(2) == 0 { vec![load] } else { vec![] },
            blocking: match r.below(3) {
                0 => vec![Blocking {
                    name: "section".into(),
                    longest: Fact::Known(130 * US),
                }],
                _ => vec![],
            },
        });
    }
    cores
}

/// The threads of one callback at the priority of one that runs by rank. A case
/// puts each ahead of the ranked thread's callbacks, since play_launch's
/// executor yields to it before each look (#605).
fn beside_ranked(core: &Core) -> Vec<&Thread> {
    let ranked = |t: &Thread| t.callbacks.len() > 1;
    let mut out: Vec<&Thread> = core.threads.iter().collect();
    out.retain(|t| {
        let beside = |o: &Thread| ranked(o) && o.priority == t.priority;
        !ranked(t) && core.threads.iter().any(beside)
    });
    out
}

/// Random systems that have a restated one, with it.
fn restated(seeds: u64, tails: bool, late: bool) -> Vec<(SystemCase, Vec<Shape>, Restated)> {
    let mut out = Vec::new();
    for seed in 0..seeds {
        let mut r = Random::new(seed);
        let cpus = 1 + r.below(2) as usize;
        let cores = random_cores(&mut r, cpus, tails);
        let Some((mut s, shapes)) = system(&cores) else {
            continue;
        };
        if late {
            for (c, shape) in s.cases.iter_mut().zip(&shapes) {
                for t in c.facts.tasks.iter_mut().take(shape.callbacks) {
                    if t.releases.is_none() && r.below(3) == 0 {
                        t.set_late = Some(SetLate {
                            section: 20 * US,
                            base_jitter: t.jitter,
                        });
                    }
                }
            }
        }
        if let Ok(x) = restate(&s, &shapes) {
            out.push((s, shapes, x));
        }
    }
    out
}

/// The checker's answer lines for `systems`, or `None` with no checker.
fn ask<T: CertLine>(test: &str, systems: &[T]) -> Option<Vec<serde_json::Value>> {
    let Ok(exe) = std::env::var("RTA_CHECK") else {
        eprintln!("SKIP: lean-rta: {test}: RTA_CHECK is not set; nothing was checked");
        return None;
    };
    let input: String = systems
        .iter()
        .map(|s| round_trip(s).unwrap() + "\n")
        .collect();
    let mut child = std::process::Command::new(&exe)
        .stdin(std::process::Stdio::piped())
        .stdout(std::process::Stdio::piped())
        .spawn()
        .unwrap_or_else(|e| panic!("{exe}: {e}"));
    let mut stdin = child.stdin.take().unwrap();
    let writer = std::thread::spawn(move || stdin.write_all(input.as_bytes()));
    let out = child.wait_with_output().unwrap();
    writer.join().unwrap().unwrap();
    let text = String::from_utf8_lossy(&out.stdout);
    assert!(out.status.success(), "{exe} failed to decode: {text}");
    Some(
        text.lines()
            .map(|l| serde_json::from_str(l).unwrap())
            .collect(),
    )
}

/// `s` with ids of its own, so that many go in one input.
fn renamed(s: &SystemCase, to: &str) -> SystemCase {
    let mut s = s.clone();
    s.id = format!("{to}/system");
    for (c, case) in s.cases.iter_mut().enumerate() {
        case.id = format!("{to}/{c}");
    }
    s
}

fn joint<'a>(lines: &'a [serde_json::Value], system: &str) -> &'a str {
    let id = format!("{system}/system");
    lines
        .iter()
        .find(|l| l["id"] == id.as_str() && l["joint"].is_string())
        .and_then(|l| l["joint"].as_str())
        .unwrap_or_else(|| panic!("no joint verdict for {system}"))
}

/// Each claim's answer by (case id, task).
fn answers(lines: &[serde_json::Value]) -> std::collections::HashMap<(String, u64), bool> {
    lines
        .iter()
        .filter_map(|l| {
            let task = l["task"].as_u64()?;
            let id = l["id"].as_str()?.to_string();
            Some(((id, task), l["answer"] == "bounded"))
        })
        .collect()
}

/// At the jitters the engine states, the busy period [`least`] finds is the
/// engine's own window: the two computations read one system. The least bound
/// is never above it, and below it where a busy period has several jobs.
#[test]
fn at_the_engines_jitters_the_busy_period_is_the_engines_window() {
    let (mut same, mut below, mut ranked, mut blocked, mut tailed) = (0, 0, 0, 0, 0);
    for seed in 0..600 {
        let mut r = Random::new(seed);
        let cpus = 1 + r.below(2) as usize;
        let cores = random_cores(&mut r, cpus, seed % 2 == 0);
        let Some((s, shapes)) = system(&cores) else {
            continue;
        };
        let found = analyse(&cores);
        for (c, (case, shape)) in s.cases.iter().zip(&shapes).enumerate() {
            // The engine counts a tied thread as any other of its priority.
            if !beside_ranked(&cores[c]).is_empty() {
                continue;
            }
            for claim in &case.claims {
                let Outcome::Bounded(window) = found.verdicts[c][ix(claim.task)].outcome else {
                    panic!("a claim is bounded")
                };
                // Counted run by run or with its cause, a window can be
                // shorter than the one a period and a jitter give.
                if claim.found.length != window {
                    continue;
                }
                let l = least(&case.facts, ix(claim.task), shape.section).unwrap();
                assert_eq!(l.found.length, window, "seed {seed} cpu {c}: {claim:?}");
                assert!(l.r <= window, "seed {seed} cpu {c}: {l:?}");
                same += 1;
                below += usize::from(l.r < window);
                let t = &case.facts.tasks[ix(claim.task)];
                ranked += usize::from(
                    case.facts
                        .tasks
                        .iter()
                        .any(|o| o.level == t.level && o.rank != t.rank),
                );
                blocked += usize::from(shape.section > 0);
                tailed += usize::from(case.facts.tail == Some(true));
            }
        }
    }
    eprintln!(
        "joint: {same} windows reproduced ({ranked} ranked, {blocked} blocked, {tailed} with \
         tails), {below} with a lower least bound"
    );
    assert!(same > 500 && below > 50 && ranked > 100 && blocked > 100 && tailed > 100);
}

/// The jobs a claim's bound is taken over are all that can be released in its
/// busy period, counted here one release at a time.
#[test]
fn a_claim_counts_every_job_of_its_busy_period() {
    let mut several = 0;
    for (_, _, x) in restated(400, true, true) {
        for case in &x.system.cases {
            for claim in &case.claims {
                let t = &case.facts.tasks[ix(claim.task)];
                let mut jobs: u64 = 0;
                // Job q comes no sooner than its period allows, less the jitter.
                while (jobs * t.period).saturating_sub(t.jitter) < claim.found.length {
                    jobs += 1;
                }
                assert_eq!(claim.found.ends.len() as u64, jobs, "{claim:?} of {t:?}");
                several += usize::from(jobs > 1);
            }
        }
    }
    assert!(several > 50, "{several} claims of several jobs");
}

/// ros-contract's checker accepts every restated system whole, and no claim
/// one nanosecond lower; nor a bound taken over all jobs but the last, where
/// the last is the one that decides.
#[test]
fn the_lean_checker_accepts_each_least_claim_and_none_lower() {
    let systems = restated(400, true, true);
    let whole: Vec<SystemCase> = systems
        .iter()
        .enumerate()
        .map(|(n, (_, _, x))| renamed(&x.system, &format!("s{n}")))
        .collect();
    // A lowered claim is asked for on its CPU alone, its messages stated as
    // releases of that period and jitter: the arithmetic decides, not a hop.
    let mut alone: Vec<Case> = Vec::new();
    // (case, task) of each claim lowered.
    let (mut least, mut lower, mut last) = (Vec::new(), Vec::new(), Vec::new());
    for (n, (_, _, x)) in systems.iter().enumerate() {
        for (c, case) in x.system.cases.iter().enumerate() {
            for (k, claim) in case.claims.iter().enumerate() {
                let t = &case.facts.tasks[ix(claim.task)];
                let mut one = |r: Ns, kind: &str| {
                    let id = format!("s{n}c{c}k{k}{kind}");
                    let mut lone = case.clone();
                    lone.id = id.clone();
                    lone.claims = vec![claim.clone()];
                    lone.claims[0].r = r;
                    for t in &mut lone.facts.tasks {
                        t.releases = None;
                    }
                    alone.push(lone);
                    (id, claim.task)
                };
                least.push(one(claim.r, "least"));
                lower.push(one(claim.r - 1, "lower"));
                let ends = &claim.found.ends;
                let but_last = ends[..ends.len() - 1]
                    .iter()
                    .enumerate()
                    .map(|(q, e)| e.saturating_sub((q as Ns * t.period).saturating_sub(t.jitter)))
                    .max();
                if let Some(r) = but_last.filter(|&r| r < claim.r) {
                    last.push(one(r, "last"));
                }
            }
        }
    }
    let count = |f: &dyn Fn(&Restated) -> bool| systems.iter().filter(|s| f(&s.2)).count();
    let tasks = |x: &Restated| -> Vec<_> {
        x.system
            .cases
            .iter()
            .flat_map(|c| c.facts.tasks.clone())
            .collect()
    };
    let ranked = count(&|x| tasks(x).iter().any(|t| t.rank > 0));
    let late = count(&|x| tasks(x).iter().any(|t| t.set_late.is_some()));
    let tailed = count(&|x| x.system.cases.iter().any(|c| c.facts.tail == Some(true)));
    let blocked = systems
        .iter()
        .filter(|(_, shapes, _)| shapes.iter().any(|s| s.section > 0))
        .count();
    let cut = count(&|x| !x.unproved.is_empty());
    eprintln!(
        "joint: {} restated systems ({ranked} with ranks, {late} with a timer set late, {tailed} \
         with tails, {blocked} with sections, {cut} with a stream left out), {} claims, {} \
         decided by the last job",
        systems.len(),
        lower.len(),
        last.len()
    );
    assert!(ranked > 30 && late > 30 && tailed > 30 && blocked > 30);
    assert!(!last.is_empty());
    let test = "the_lean_checker_accepts_each_least_claim_and_none_lower";
    let (Some(said), Some(said_alone)) = (ask(test, &whole), ask(test, &alone)) else {
        return;
    };
    let by_claim = answers(&said);
    for (n, (_, _, x)) in systems.iter().enumerate() {
        assert_eq!(joint(&said, &format!("s{n}")), "holds", "s{n}");
        for (c, case) in x.system.cases.iter().enumerate() {
            for claim in &case.claims {
                assert!(by_claim[&(format!("s{n}/{c}"), claim.task)], "s{n}/{c}");
            }
        }
    }
    let by_claim = answers(&said_alone);
    for key in &least {
        assert!(by_claim[key], "{key:?} is refused");
    }
    for key in lower.iter().chain(&last) {
        assert!(!by_claim[key], "{key:?} is accepted");
    }
}

/// No run of a system passes a restated claim, though it is below the busy
/// period; and the attack is one that notices: it does pass a claim cut to
/// the response of a job alone.
#[test]
fn no_run_passes_a_least_claim() {
    let (mut claims, mut tight, mut noticed, mut tied) = (0, 0, 0, 0);
    for seed in 0..500 {
        let mut r = Random::new(seed);
        // The simulator runs one CPU, and times a run to the end of its tail.
        let cores = random_cores(&mut r, 1, false);
        let Some((s, shapes)) = system(&cores) else {
            continue;
        };
        let Ok(x) = restate(&s, &shapes) else {
            continue;
        };
        // The simulator yields to a thread it is told receives messages, and
        // times what follows one from the arrival: so only to one that sends
        // nothing.
        let yielded: Vec<String> = beside_ranked(&cores[0])
            .iter()
            .map(|t| t.callbacks[0].name.clone())
            .collect();
        let mut all = cores[0].threads.iter().flat_map(|t| &t.callbacks);
        if all.any(|c| matches!(&c.releases[0], Release::After { callback, .. } if yielded.contains(callback))) {
            continue;
        }
        tied += usize::from(!yielded.is_empty());
        let mut longest = vec![0; shapes[0].callbacks];
        for dense in [true, false, false] {
            let seen = longest_from_arrival(
                &cores[0],
                &yielded,
                Picks::AnyCallback,
                dense,
                400 * MS,
                &mut r,
            );
            for (l, s) in longest.iter_mut().zip(seen.longest) {
                *l = (*l).max(s);
            }
        }
        for claim in &x.system.cases[0].claims {
            let (seen, name) = (longest[ix(claim.task)], claim.task);
            assert!(
                seen <= claim.r,
                "seed {seed}: task {name} took {seen}, claimed {}",
                claim.r
            );
            assert!(claim.r <= claim.found.length);
            claims += 1;
            tight += usize::from(seen == claim.r);
            noticed += usize::from(seen > x.system.cases[0].facts.tasks[ix(claim.task)].cost);
        }
    }
    eprintln!(
        "joint: {claims} claims attacked, {tight} reached exactly, {noticed} past the cost; {tied} systems \
         with a thread beside a ranked one"
    );
    assert!(claims > 300 && tight > 20 && noticed > 100 && tied > 20);
}

/// lidar's timer feeds detect on its own level and CPU, detect feeds brake
/// below: the system format 6 refuses, and format 13 as the engine states it.
fn lidar_core() -> Core {
    Core {
        threads: vec![
            thread(
                "lidar",
                30,
                Dispatch::AnyOrder,
                vec![callback("lidar", 2 * MS, 0, 0, every(20 * MS, 0))],
            ),
            thread(
                "detect",
                30,
                Dispatch::AnyOrder,
                vec![callback("detect", 8 * MS, 0, 0, after("lidar", MS))],
            ),
            thread(
                "brake",
                20,
                Dispatch::AnyOrder,
                vec![callback("brake", 3 * MS, 0, 0, after("detect", MS))],
            ),
        ],
        ..Default::default()
    }
}

/// The three controls of the restated line: it holds where the engine's own
/// jitters do not; a consumer's jitter one nanosecond short is refused as
/// format 6 refuses it; and messages in a circle are refused by name.
#[test]
fn a_timer_feeding_its_own_level_holds_once_restated() {
    let (s, shapes) = system(&[lidar_core()]).unwrap();
    let x = restate(&s, &shapes).unwrap();
    assert!(x.unproved.is_empty());
    let tasks = &x.system.cases[0].facts.tasks;
    let claims = &x.system.cases[0].claims;
    for stream in &x.system.streams {
        let (p, c) = (ix(stream.producer.task), ix(stream.consumer.task));
        assert_eq!(
            tasks[c].jitter,
            tasks[p].jitter + claims[p].r + stream.dmax,
            "nothing to spare"
        );
    }
    let mut lines = vec![
        renamed(&s.joint(), "engine"),
        renamed(&x.system, "restated"),
    ];
    for (k, stream) in x.system.streams.iter().enumerate() {
        let mut short = renamed(&x.system, &format!("short{k}"));
        short.cases[0].facts.tasks[ix(stream.consumer.task)].jitter -= 1;
        let mut six = short.clone();
        six.id = format!("six{k}/system");
        six.cases[0].id = format!("six{k}/0");
        six.format = 6;
        lines.extend([short, six]);
    }
    if let Some(said) = ask("a_timer_feeding_its_own_level", &lines) {
        assert_eq!(joint(&said, "engine"), "not_shown");
        assert_eq!(joint(&said, "restated"), "holds");
        let by_claim = answers(&said);
        for claim in claims {
            assert!(by_claim[&("restated/0".to_string(), claim.task)]);
        }
        for k in 0..x.system.streams.len() {
            assert_eq!(joint(&said, &format!("short{k}")), "not_shown");
            for claim in claims {
                let of = |id: &str| by_claim[&(format!("{id}{k}/0"), claim.task)];
                assert_eq!(of("short"), of("six"), "as format 6");
            }
        }
    }
}

#[test]
fn messages_in_a_circle_are_refused_by_name() {
    let (mut s, shapes) = system(&[lidar_core()]).unwrap();
    let of = |task| End { case: 0, task };
    // brake's messages release lidar: no timer is left.
    s.cases[0].facts.tasks[0].releases = Some(Releases::Stream);
    s.streams.push(Stream {
        consumer: of(0),
        producer: of(2),
        best: 0,
        dmin: 0,
        dmax: MS,
    });
    let Err(Refusal::Cycle(circle)) = restate(&s, &shapes) else {
        panic!("a circle has no fixed point")
    };
    let mut sorted = circle.clone();
    sorted.sort_by_key(|e| e.task);
    assert_eq!(sorted, [of(0), of(1), of(2)]);
    for (from, to) in circle.iter().zip(circle.iter().cycle().skip(1)) {
        assert!(
            s.streams
                .iter()
                .any(|x| x.producer == *from && x.consumer == *to),
            "in the order they send: {circle:?}"
        );
    }
    // The checker refuses it too, at any jitters.
    if let Some(said) = ask("messages_in_a_circle", &[renamed(&s.joint(), "circle")]) {
        assert_eq!(joint(&said, "circle"), "not_shown");
    }
}

/// Rounds that are cut short give nothing, never the jitters they reached.
#[test]
fn rounds_cut_short_give_no_system() {
    let (s, shapes) = system(&[lidar_core()]).unwrap();
    let rounds = restate(&s, &shapes).unwrap().rounds;
    assert!(rounds > 1);
    assert_eq!(
        restate_within(rounds - 1, &s, &shapes),
        Err(Refusal::NotSettled(rounds - 1))
    );
    assert!(restate_within(rounds, &s, &shapes).is_ok());
}

/// A sender whose level never leaves the CPU free has no bound to hand on.
#[test]
fn a_sender_without_a_bound_is_named() {
    let (mut s, shapes) = system(&[lidar_core()]).unwrap();
    // With lidar's 2 ms more than the period, and lidar sends.
    s.cases[0].facts.tasks[1].cost = 19 * MS;
    let lidar = End { case: 0, task: 0 };
    assert_eq!(restate(&s, &shapes), Err(Refusal::NoBound(lidar)));
}

/// A callback whose releases nothing proves, with no stream to it, keeps what
/// is at its level and below from a claim; the streams above it still settle.
#[test]
fn a_stream_from_below_an_unproved_release_is_left_out() {
    let (mut s, shapes) = system(&[lidar_core()]).unwrap();
    // detect's messages come from elsewhere: only lidar is above.
    s.streams.retain(|x| x.consumer.task != 1);
    s.cases[0].facts.tasks[1].releases = Some(Releases::Unproved);
    assert_eq!(restate(&s, &shapes), Err(Refusal::NoStream));
}
