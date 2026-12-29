//! Messages between a pool on several CPUs and threads on one CPU (#525),
//! against [`pool::settle`]: no simulated response of the pool or of a thread
//! may pass its bound, and leaving out the producer's window or the transit
//! from a message's jitter is noticed.
//!
//! A thread on a CPU released by a timer can release a pool's callback, which
//! can release another thread on a CPU: both directions, with no cycle.

use ros_launch_rt_engine::{
    Analysis, Arrival, Blocking, Callback, Core, Dispatch, Fact, Ns, Outcome, Release, Thread,
    Timed, analyse, analyse_timers,
    pool::{Pool, settle, settle_within},
    simulate::{
        Random,
        cpus::{Other, Placement, System, Work, simulate},
    },
};

use std::collections::BTreeMap;

const POOL: i32 = 10;

fn arrival(r: &mut Random) -> Arrival {
    let period = [400, 700, 1000, 1500, 2000][r.below(5) as usize];
    Arrival {
        period,
        jitter: if r.below(2) == 0 {
            0
        } else {
            r.below(period / 2)
        },
    }
}

fn random_system(r: &mut Random) -> System {
    // A third are tight: the pool's callback short, and the thread its
    // message releases long and alone above everything on its CPU, so its
    // bound turns on the message's jitter.
    if r.below(3) == 0 {
        return tight(r);
    }
    let cpus = 2 + r.below(2) as usize;
    let workers = 1 + r.below(4) as usize;
    let transit = |r: &mut Random| r.below(60);
    // Threads released by timers, on their CPUs.
    let mut others: Vec<Other> = (0..1 + r.below(3))
        .map(|_| {
            let a = arrival(r);
            let priority = [5, 15, 20][r.below(3) as usize];
            Other {
                cpu: r.below(cpus as u64) as usize,
                priority,
                section: priority < POOL && r.below(2) == 0,
                cost: 1 + r.below(a.period / 8),
                arrival: a,
                after: None,
                also: Vec::new(),
                setup: 0,
            }
        })
        .collect();
    let timed = others.len() as u64;
    // The pool's callbacks: some released by a timer thread's message.
    let work: Vec<Work> = (0..1 + r.below(3))
        .map(|_| {
            let a = arrival(r);
            let after = (r.below(2) == 0).then(|| (r.below(timed) as usize, transit(r)));
            Work {
                group: r.below(3) as usize,
                cost: 1 + r.below(a.period / 10),
                arrival: a,
                after,
            }
        })
        .collect();
    // Threads released by a pool callback's message, above or below it.
    for _ in 0..1 + r.below(2) {
        let priority = [5, 15, 20][r.below(3) as usize];
        others.push(Other {
            cpu: r.below(cpus as u64) as usize,
            priority,
            section: false,
            cost: 1 + r.below(40),
            // Not used: a message releases it.
            arrival: Arrival {
                period: 1,
                jitter: 0,
            },
            after: Some((r.below(work.len() as u64) as usize, transit(r))),
            // A third are released by a second of the pool's callbacks
            // too: several streams (#236).
            also: if r.below(3) == 0 {
                vec![(r.below(work.len() as u64) as usize, transit(r))]
            } else {
                Vec::new()
            },
            setup: 0,
        });
    }
    // A timer thread that no pool callback reads may take a pool's message
    // too.
    for (i, o) in others.iter_mut().enumerate().take(timed as usize) {
        if r.below(3) == 0 && !work.iter().any(|w| w.after.is_some_and(|(o, _)| o == i)) {
            o.also = vec![(r.below(work.len() as u64) as usize, transit(r))];
        }
    }
    let placement = if r.below(2) == 0 {
        Placement::Pinned(
            (0..workers)
                .map(|_| r.below(cpus as u64) as usize)
                .collect(),
        )
    } else {
        Placement::Free {
            lag: [0, 100, 1000][r.below(3) as usize],
        }
    };
    let step = |r: &mut Random| 1 + r.below(20);
    System {
        cpus,
        others,
        priority: POOL,
        workers,
        placement,
        work,
        take: step(r),
        look: step(r),
        release: step(r),
        enter: step(r),
    }
}

fn tight(r: &mut Random) -> System {
    let period = [300, 400, 500][r.below(3) as usize];
    let workers = 1 + r.below(3) as usize;
    let step = |r: &mut Random| 1 + r.below(3);
    let mut others = vec![Other {
        cpu: 1,
        priority: 20,
        section: false,
        cost: period / 3 + r.below(period / 3),
        arrival: Arrival {
            period: 1,
            jitter: 0,
        },
        after: Some((0, period / 4 + r.below(period / 2))),
        also: Vec::new(),
        setup: 0,
    }];
    // Half the time a more urgent thread on the pool's CPU makes how late the
    // pool's callback ends vary, so that its window counts.
    let hog = r.below(2) == 0;
    if hog {
        others[0].after = Some((0, r.below(10)));
        others.push(Other {
            cpu: 0,
            priority: 20,
            section: false,
            cost: period / 4 + r.below(period / 4),
            arrival: Arrival {
                period,
                jitter: r.below(period),
            },
            after: None,
            also: Vec::new(),
            setup: 0,
        });
    }
    // Else, half the time the pool's callback is itself released by a
    // message, so that its producer's window counts.
    let after = (!hog && r.below(2) == 0).then(|| {
        others.push(Other {
            cpu: 0,
            priority: 5,
            section: false,
            cost: period / 4 + r.below(period / 4),
            arrival: Arrival { period, jitter: 0 },
            after: None,
            also: Vec::new(),
            setup: 0,
        });
        (1, r.below(period / 4))
    });
    System {
        cpus: 2,
        others,
        priority: POOL,
        workers,
        placement: Placement::Pinned(vec![0; workers]),
        work: vec![Work {
            group: 0,
            cost: 1 + r.below(10),
            arrival: Arrival { period, jitter: 0 },
            after,
        }],
        take: step(r),
        look: step(r),
        release: step(r),
        enter: step(r),
    }
}

/// A thread on one of the pool's CPUs, below it, releases a long callback of
/// the pool, which is counted by that thread's runs in its own window (P15);
/// the pool has short timers of its own, and sometimes a thread above it
/// takes one of its CPUs, so that its callbacks are left over as a window of
/// the producer starts.
fn feeding(r: &mut Random) -> System {
    let period = [400, 700, 1000, 1500, 2000][r.below(5) as usize];
    let cpus = 2 + r.below(2) as usize;
    let workers = 1 + r.below(3) as usize;
    let mut others = vec![Other {
        cpu: 0,
        priority: 5,
        section: r.below(2) == 0,
        cost: period / 10 + r.below(period / 6),
        arrival: Arrival {
            period,
            jitter: if r.below(2) == 0 {
                0
            } else {
                r.below(period / 2)
            },
        },
        after: None,
        also: Vec::new(),
        setup: 0,
    }];
    // Half the time its executor reads the clock and sets up its wait (#336),
    // so its timer can be set late, on top of its own release jitter (#549).
    if r.below(2) == 0 {
        others[0].setup = 1 + r.below(period / 20);
    }
    if r.below(2) == 0 {
        let a = arrival(r);
        others.push(Other {
            cpu: r.below(cpus as u64) as usize,
            priority: 20,
            section: false,
            cost: 1 + r.below(a.period / 6),
            arrival: a,
            after: None,
            also: Vec::new(),
            setup: 0,
        });
    }
    let mut work = vec![Work {
        group: 0,
        cost: period / 5 + r.below(period / 4),
        arrival: Arrival { period, jitter: 0 },
        after: Some((0, r.below(60))),
    }];
    for _ in 0..r.below(3) {
        let tick = period / [2, 4, 5][r.below(3) as usize];
        work.push(Work {
            group: r.below(2) as usize,
            cost: 1 + r.below(tick / 6),
            arrival: Arrival {
                period: tick,
                jitter: 0,
            },
            after: None,
        });
    }
    // Sometimes a thread the long callback's message releases.
    if r.below(2) == 0 {
        others.push(Other {
            cpu: r.below(cpus as u64) as usize,
            priority: [5, 15][r.below(2) as usize],
            section: false,
            cost: 1 + r.below(period / 10),
            arrival: Arrival {
                period: 1,
                jitter: 0,
            },
            after: Some((0, r.below(60))),
            also: Vec::new(),
            setup: 0,
        });
    }
    let placement = if r.below(2) == 0 {
        Placement::Pinned(
            (0..workers)
                .map(|_| r.below(cpus as u64) as usize)
                .collect(),
        )
    } else {
        Placement::Free {
            lag: [0, 100, 1000][r.below(3) as usize],
        }
    };
    let step = |r: &mut Random| 1 + r.below(20);
    System {
        cpus,
        others,
        priority: POOL,
        workers,
        placement,
        work,
        take: step(r),
        look: step(r),
        release: step(r),
        enter: step(r),
    }
}

/// What the attack is given to leave out of a message's jitter.
#[derive(Clone, Copy, PartialEq)]
enum Leave {
    Nothing,
    /// The pool's window, from its messages to threads on a CPU: each stated
    /// as the pool callback's own release and the transit.
    WindowOut,
    /// A CPU thread's window, from its messages to the pool.
    WindowIn,
    /// The same, only for a thread whose timer its executor sets late.
    WindowInLate,
    /// A late timer's end from its tick (`Analysis::from_tick`, #549), half
    /// as long as found.
    HalfTick,
    /// A late timer's own release jitter, out of its end from its tick.
    TickJitter,
    Transit,
    /// The pool's callbacks left over as a window of their producer starts:
    /// its runs alone count them (P15).
    Left,
    /// How late a timer's executor sets it (#336): analysed as if it waited
    /// until a point in time.
    Setup,
}

fn callback(name: String, cost: Ns, releases: Vec<Release>, tail: Ns) -> Callback {
    Callback {
        name,
        cost: Fact::Known(cost),
        best: None,
        releases,
        rank: 0,
        tail,
    }
}

/// The CPUs and the pool, as the analysis takes them.
fn model(s: &System, leave: Leave) -> (Vec<Core>, Pool) {
    let transit = |t: Ns| Fact::Known(if leave == Leave::Transit { 0 } else { t });
    // With the window left out a message is released as its producer is,
    // later by the transit only.
    let direct = |a: Arrival, t: Ns| {
        Release::Every(Fact::Known(Arrival {
            period: a.period,
            jitter: a.jitter + t,
        }))
    };
    let mut cores: Vec<Core> = vec![Core::default(); s.cpus];
    let mut longest = 0;
    for (i, o) in s.others.iter().enumerate() {
        // Only from a callback a timer releases, so that no other window is
        // left out with it.
        let message = |(w, t): (usize, Ns)| {
            if leave == Leave::WindowOut && s.work[w].after.is_none() {
                direct(s.work[w].arrival, t)
            } else {
                Release::After {
                    callback: format!("w{w}"),
                    transit: transit(t),
                }
            }
        };
        let mut releases = vec![match o.after {
            None => Release::Every(Fact::Known(o.arrival)),
            Some(m) => message(m),
        }];
        releases.extend(o.also.iter().map(|&m| message(m)));
        let name = format!("o{i}");
        cores[o.cpu].threads.push(Thread {
            name: name.clone(),
            priority: o.priority,
            dispatch: Dispatch::AnyOrder,
            callbacks: vec![callback(name.clone(), o.cost, releases, 0)],
            missing: vec![],
        });
        if o.section {
            longest = longest.max(o.cost);
            cores[o.cpu].blocking.push(Blocking {
                name,
                longest: Fact::Known(o.cost),
            });
        }
    }
    let handoff = s.take + s.look + s.release + s.enter;
    let callbacks = s
        .work
        .iter()
        .enumerate()
        .map(|(i, w)| {
            let release = match w.after {
                None => Release::Every(Fact::Known(w.arrival)),
                Some((o, t)) if leave == Leave::WindowIn => direct(s.others[o].arrival, t),
                Some((o, t)) if leave == Leave::WindowInLate && s.others[o].setup > 0 => {
                    direct(s.others[o].arrival, t)
                }
                Some((o, t)) => Release::After {
                    callback: format!("o{o}"),
                    transit: transit(t),
                },
            };
            callback(format!("w{i}"), w.cost, vec![release], handoff)
        })
        .collect();
    let pool = Pool {
        pinned: None,
        set: (0..s.cpus).collect(),
        label: "every CPU".into(),
        thread: Thread {
            name: "pool".into(),
            priority: s.priority,
            dispatch: Dispatch::Pooled,
            callbacks,
            missing: vec![],
        },
        wake: Fact::Known(longest),
    };
    (cores, pool)
}

/// What the attack found: bounds checked, the largest overshoot, and
/// responses within 25% of their bound; and of the messages a late timer
/// sends into the pool (#549), how many were checked against its end from its
/// tick plus the transit, and the latest one's share of that, per mille.
struct Found {
    checked: usize,
    over: Ns,
    close: usize,
    sends: usize,
    closest: u64,
}

fn attack(seeds: std::ops::Range<u64>, leave: Leave) -> Found {
    let (mut checked, mut over, mut close) = (0, 0, 0);
    let (mut sends, mut closest) = (0, 0);
    // Each seed's system, and one of the shape `feeding` makes (P15).
    let systems = seeds.flat_map(|seed| {
        let mut r = Random::new(seed);
        let s = random_system(&mut r);
        let mut f = Random::new(seed + 1_000_000);
        let fed = feeding(&mut f);
        [(s, r), (fed, f)]
    });
    for (s, mut r) in systems {
        let (cores, pool) = model(&s, leave);
        // Each timer an executor sets after reading the clock, and its setup.
        let timers: BTreeMap<String, Fact<Ns>> = s
            .others
            .iter()
            .enumerate()
            .filter(|(_, o)| o.setup > 0 && leave != Leave::Setup)
            .map(|(i, o)| (format!("o{i}"), Fact::Known(o.setup)))
            .collect();
        let found = settle(
            &cores,
            std::slice::from_ref(&pool),
            |c| {
                let mut c = c.to_vec();
                if leave == Leave::Left {
                    for l in c.iter_mut().flat_map(|c| &mut c.loads) {
                        if let Some((_, n)) = &mut l.after {
                            *n = 0;
                        }
                    }
                }
                let mut t = analyse_timers(&c, &timers);
                if leave == Leave::TickJitter {
                    for (i, o) in s.others.iter().enumerate() {
                        if let Some(e) = t.analysis.from_tick.get_mut(&format!("o{i}")) {
                            *e = e.saturating_sub(o.arrival.jitter);
                        }
                    }
                }
                if leave == Leave::HalfTick {
                    for e in t.analysis.from_tick.values_mut() {
                        *e /= 2;
                    }
                }
                t
            },
            |t: &Timed| (&t.analysis, t.cores.as_slice()),
            |t: &mut Timed| &mut t.analysis,
        );
        // A thread's least bound: its window, or its runs counted one by one,
        // timed from its timer's time where an executor can set it late.
        let timed = &found.cpus;
        let analysis = &timed.analysis;
        let least = |v: &ros_launch_rt_engine::Verdict| match v.outcome {
            Outcome::Bounded(b) => Some(analysis.shorter(v).map_or(b, |run| run.end)),
            _ => None,
        };
        let work: Vec<Option<Ns>> = found.pools[0].iter().map(least).collect();
        let others: Vec<Option<Ns>> = (0..s.others.len())
            .map(|i| {
                let name = format!("o{i}");
                let v = analysis
                    .verdicts
                    .iter()
                    .flatten()
                    .find(|v| v.callback == name)?;
                // A timer set late is timed from its nominal tick, so its own
                // jitter goes before its end from when it fired.
                let own = if s.others[i].setup > 0 {
                    s.others[i].arrival.jitter
                } else {
                    0
                };
                least(v).map(|x| own + timed.from_timer(v, x).end)
            })
            .collect();
        for dense in [true, false] {
            let seen = simulate(&s, dense, 15_000, &mut r);
            let pairs = seen
                .longest
                .iter()
                .zip(&work)
                .chain(seen.others.iter().zip(&others));
            for (&got, bound) in pairs {
                let Some(bound) = *bound else { continue };
                checked += 1;
                over = over.max(got.saturating_sub(bound));
                close += usize::from(got * 4 >= bound * 3);
            }
            // A late timer's message into the pool leaves by its end from its
            // tick plus the transit: what the pool's release of it rests on.
            for (i, &sent) in seen.sent.iter().enumerate() {
                // Only where the pool reads the end: the same predicate.
                let name = format!("o{i}");
                let Some(v) = analysis
                    .verdicts
                    .iter()
                    .flatten()
                    .find(|v| v.callback == name)
                else {
                    continue;
                };
                let Some(end) = analysis.bounded_from_tick(v) else {
                    continue;
                };
                let transits = s
                    .work
                    .iter()
                    .filter_map(|w| w.after)
                    .filter(|(o, _)| *o == i);
                let Some(t) = transits.map(|(_, t)| t).max() else {
                    continue;
                };
                if sent == 0 {
                    continue;
                }
                let bound = end + t;
                sends += 1;
                over = over.max(sent.saturating_sub(bound));
                closest = closest.max(sent * 1000 / bound.max(1));
            }
        }
    }
    Found {
        checked,
        over,
        close,
        sends,
        closest,
    }
}

#[test]
fn no_response_across_a_pool_s_messages_passes_its_bound() {
    let Found {
        checked,
        over,
        close,
        sends,
        closest,
    } = attack(1..1500, Leave::Nothing);
    eprintln!(
        "{sends} late timers' messages checked against their end from the tick plus the \
         transit; the latest reached {closest} per mille of it"
    );
    assert!(
        sends > 100,
        "only {sends} late timers' messages were checked"
    );
    assert_eq!(over, 0, "a response passed its bound by {over}");
    assert!(checked > 3000, "only {checked} bounds were checked");
    assert!(
        close * 25 > checked,
        "only {close} of {checked} came within 25%"
    );
}

#[test]
fn the_attack_notices_a_message_s_window_or_transit_left_out() {
    for (what, leave) in [
        ("the pool's window, in its messages out", Leave::WindowOut),
        (
            "a CPU thread's window, in its messages into the pool",
            Leave::WindowIn,
        ),
        ("the transit", Leave::Transit),
        (
            "the pool's callbacks left over as their producer's window starts",
            Leave::Left,
        ),
        ("how late a timer's executor sets it", Leave::Setup),
        (
            "a late timer's window, in its messages into the pool (#549)",
            Leave::WindowInLate,
        ),
        (
            "half a late timer's end from its tick (#549)",
            Leave::HalfTick,
        ),
        (
            "a late timer's own jitter, in its end from its tick (#549)",
            Leave::TickJitter,
        ),
    ] {
        let over = attack(1..1500, leave).over;
        assert!(over > 0, "leaving out {what} went unnoticed");
    }
}

/// A message from a pool carries the propagation's jitter (#499's
/// `Streams.propagate`), with the pool's bound as its producer's response:
/// the producer's own jitter, its bound and the transit. And the reverse:
/// a callback a CPU thread's message releases into the pool is released with
/// that thread's jitter, its window and the transit.
#[test]
fn a_message_across_a_pool_carries_the_propagated_jitter() {
    let (mut out, mut into, mut several) = (0, 0, 0);
    for seed in 1..300 {
        let mut r = Random::new(seed);
        let s = random_system(&mut r);
        let (cores, pool) = model(&s, Leave::Nothing);
        let found = settle(
            &cores,
            std::slice::from_ref(&pool),
            |c| (analyse(c), c.to_vec()),
            |(a, c): &(Analysis, Vec<Core>)| (a, c.as_slice()),
            |(a, _): &mut (Analysis, Vec<Core>)| a,
        );
        let (analysis, ran) = &found.cpus;
        let window = |name: &str| {
            let v = analysis
                .verdicts
                .iter()
                .flatten()
                .chain(found.pools[0].iter())
                .find(|v| v.callback == name)
                .unwrap();
            // The least it has, as the rounds take it (P15).
            match v.outcome {
                Outcome::Bounded(b) => Some(analysis.shorter(v).map_or(b, |run| run.end)),
                _ => None,
            }
        };
        let release = |name: &str| {
            ran.iter()
                .flat_map(|c| &c.threads)
                .flat_map(|t| &t.callbacks)
                .find(|c| c.name == name)
                .map(|c| c.releases.clone())
        };
        // A thread several streams release, one or more of them the pool's
        // messages, is bounded (#236).
        several += s
            .others
            .iter()
            .enumerate()
            .filter(|(i, o)| !o.also.is_empty() && window(&format!("o{i}")).is_some())
            .count();
        // Out of the pool, from a callback a timer releases.
        for (i, o) in s.others.iter().enumerate() {
            let Some((w, t)) = o.after else { continue };
            if s.work[w].after.is_some() {
                continue;
            }
            let Some(b) = window(&format!("w{w}")) else {
                continue;
            };
            let want = Arrival {
                period: s.work[w].arrival.period,
                jitter: s.work[w].arrival.jitter + b + t,
            };
            // Its first stream; with several (#236), one each, in order.
            let got = release(&format!("o{i}")).unwrap();
            assert_eq!(got.len(), 1 + o.also.len(), "seed {seed}");
            assert_eq!(got[0], Release::Every(Fact::Known(want)), "seed {seed}");
            out += 1;
        }
        // Into the pool: its work on a CPU carries the arrival.
        for (w, work) in s.work.iter().enumerate() {
            let Some((o, t)) = work.after else { continue };
            let Some(b) = window(&format!("o{o}")) else {
                continue;
            };
            let load = ran[0]
                .loads
                .iter()
                .find(|l| l.name.starts_with(&format!("w{w},")))
                .unwrap();
            // And a run of it can wait while the set is busy and run on
            // this CPU later: late by its window less its work (#594).
            let Some(Outcome::Bounded(own)) = found.pools[0]
                .iter()
                .find(|v| v.callback == format!("w{w}"))
                .map(|v| v.outcome.clone())
            else {
                continue;
            };
            if let Fact::Known((cost, a)) = load.work {
                let want = Arrival {
                    period: s.others[o].arrival.period,
                    jitter: s.others[o].arrival.jitter + b + t + own.saturating_sub(cost),
                };
                assert_eq!(a, want, "seed {seed}");
                into += 1;
            }
        }
    }
    assert!(
        out > 50 && into > 50 && several > 30,
        "only {out} out, {into} in and {several} of several streams"
    );
}

/// Rounds that run out before the releases repeat leave nothing bounded:
/// a callback a pool's message releases was analysed on a jitter below the
/// fixed point, so its figure is no bound (#527 review). Forced here with one
/// round, against the same system settled in full.
#[test]
fn rounds_that_run_out_leave_no_consumer_bounded() {
    let (mut cut, mut converged) = (0, 0);
    for seed in 1..400 {
        let mut r = Random::new(seed);
        let s = random_system(&mut r);
        let (cores, pool) = model(&s, Leave::Nothing);
        let run = |rounds| {
            settle_within(
                rounds,
                &cores,
                std::slice::from_ref(&pool),
                |c| (analyse(c), c.to_vec()),
                |(a, c): &(Analysis, Vec<Core>)| (a, c.as_slice()),
                |(a, _): &mut (Analysis, Vec<Core>)| a,
            )
        };
        let (full, one) = (run(64), run(1));
        let outcome = |f: &ros_launch_rt_engine::pool::Settled<(Analysis, Vec<Core>)>,
                       name: &str| {
            f.cpus
                .0
                .verdicts
                .iter()
                .flatten()
                .chain(f.pools.iter().flatten())
                .find(|v| v.callback == name)
                .map(|v| v.outcome.clone())
                .unwrap()
        };
        for (i, o) in s.others.iter().enumerate() {
            if o.after.is_none() {
                continue;
            }
            let name = format!("o{i}");
            match (outcome(&one, &name), outcome(&full, &name)) {
                // It settled within the one round: the same bound.
                (Outcome::Bounded(a), Outcome::Bounded(b)) => {
                    assert_eq!(a, b, "seed {seed}: a bound from rounds that ran out");
                    converged += 1;
                }
                (Outcome::Bounded(a), b) => {
                    panic!("seed {seed}: {name} bounded at {a} after one round, {b:?} settled")
                }
                (Outcome::Unsettled, _) => {
                    cut += 1;
                    // And nothing else on the CPUs keeps a bound.
                    assert!(
                        one.cpus
                            .0
                            .verdicts
                            .iter()
                            .flatten()
                            .chain(one.pools.iter().flatten())
                            .all(|v| !matches!(v.outcome, Outcome::Bounded(_))),
                        "seed {seed}"
                    );
                }
                _ => {}
            }
        }
    }
    assert!(cut > 50, "only {cut} cut short ({converged} converged)");
}

/// The demo's shape (#532 at a 500 us tick): a thread below the pool on one of
/// its CPUs releases the pool's long callback; the pool's own timer is short.
fn lidar_like(tick: Ns) -> System {
    System {
        cpus: 2,
        others: vec![Other {
            cpu: 0,
            priority: 5,
            section: false,
            cost: 2_000,
            arrival: Arrival {
                period: 20_000,
                jitter: 0,
            },
            after: None,
            also: vec![],
            setup: 0,
        }],
        priority: POOL,
        workers: 2,
        placement: Placement::Free { lag: 0 },
        work: vec![
            Work {
                group: 0,
                cost: 8_000,
                arrival: Arrival {
                    period: 20_000,
                    jitter: 0,
                },
                after: Some((0, 1_000)),
            },
            Work {
                group: 0,
                cost: tick,
                arrival: Arrival {
                    period: 5_000,
                    jitter: 0,
                },
                after: None,
            },
        ],
        take: 10,
        look: 10,
        release: 10,
        enter: 10,
    }
}

/// The demo's shape at a 500 us tick (#532) settles: the thread's bound
/// counts the pool's callback its messages release by its own runs. Before
/// (P15) the rounds ran away: its window raised the callback's jitter, which
/// raised its window. At 50 us both ways settle, and the bound is no higher.
#[test]
fn a_thread_below_a_pool_it_releases_settles() {
    let bound = |s: &System| {
        let (cores, pool) = model(s, Leave::Nothing);
        let found = settle(
            &cores,
            std::slice::from_ref(&pool),
            |c| (analyse(c), c.to_vec()),
            |(a, c): &(Analysis, Vec<Core>)| (a, c.as_slice()),
            |(a, _): &mut (Analysis, Vec<Core>)| a,
        );
        let a = &found.cpus.0;
        let v = a
            .verdicts
            .iter()
            .flatten()
            .find(|v| v.callback == "o0")
            .unwrap();
        match v.outcome {
            Outcome::Bounded(b) => Some(a.shorter(v).map_or(b, |run| run.end)),
            _ => None,
        }
    };
    for (tick, want) in [(50, 18_800), (500, 63_200)] {
        let s = lidar_like(tick);
        assert_eq!(bound(&s), Some(want), "tick {tick}");
        let mut r = Random::new(1);
        for dense in [true, false] {
            let seen = simulate(&s, dense, 15_000, &mut r);
            assert!(
                seen.others[0] <= want,
                "tick {tick}: {} over {want}",
                seen.others[0]
            );
        }
    }
}

/// Counting the load by the producer's runs gives a bound to more systems
/// of `feeding`'s shape and a lower one to some, and never loses one, since
/// the lesser of the two counts is kept.
#[test]
fn counting_by_the_producer_s_runs_only_lowers_a_bound() {
    let (mut with, mut without, mut lower, mut timed, mut late_lower) = (0, 0, 0, 0, 0);
    for seed in 1..1500 {
        let mut f = Random::new(seed + 1_000_000);
        let s = feeding(&mut f);
        let (cores, pool) = model(&s, Leave::Nothing);
        let timers: BTreeMap<String, Fact<Ns>> = s
            .others
            .iter()
            .enumerate()
            .filter(|(_, o)| o.setup > 0)
            .map(|(i, o)| (format!("o{i}"), Fact::Known(o.setup)))
            .collect();
        timed += usize::from(!timers.is_empty());
        let run = |off: bool| {
            let found = settle(
                &cores,
                std::slice::from_ref(&pool),
                |c| {
                    let mut c = c.to_vec();
                    if off {
                        for l in c.iter_mut().flat_map(|c| &mut c.loads) {
                            l.after = None;
                        }
                    }
                    analyse_timers(&c, &timers)
                },
                |t: &Timed| (&t.analysis, t.cores.as_slice()),
                |t: &mut Timed| &mut t.analysis,
            );
            let t = &found.cpus;
            let a = &t.analysis;
            let v = a
                .verdicts
                .iter()
                .flatten()
                .find(|v| v.callback == "o0")
                .unwrap();
            match v.outcome {
                Outcome::Bounded(b) => Some(t.from_timer(v, a.shorter(v).map_or(b, |r| r.end)).end),
                _ => None,
            }
        };
        let (a, b) = (run(false), run(true));
        assert!(
            b.is_none() || a.is_some(),
            "seed {seed}: bounded only without"
        );
        if let (Some(a), Some(b)) = (a, b) {
            assert!(a <= b, "seed {seed}: {a} over {b}");
            lower += usize::from(a < b);
            late_lower += usize::from(a < b && s.others[0].setup > 0);
        }
        with += usize::from(a.is_some());
        without += usize::from(b.is_some());
    }
    eprintln!(
        "bounded {with} with, {without} without; {lower} lower, {late_lower} of them \
         among the {timed} whose timer an executor sets late"
    );
    // A pool's work on a CPU carries its own window since #594, which
    // leaves fewer systems where the two counts differ (85 and 37 of 1499
    // when it came in, 100 and 50 before).
    assert!(
        with > without && lower > 60 && late_lower > 25,
        "{with} {without} {lower} {late_lower}"
    );
}
