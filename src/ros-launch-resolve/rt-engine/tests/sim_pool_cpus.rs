//! The simulator of a pool of executor workers on several CPUs (#35, case 2)
//! against scenarios whose answer is known by hand, before any analysis is
//! attacked with it.

use ros_launch_rt_engine::{
    Arrival, Ns,
    simulate::{
        Random,
        cpus::{Other, Placement, System, Work, simulate},
    },
};

fn every(period: Ns) -> Arrival {
    Arrival { period, jitter: 0 }
}

fn pool(cpus: usize, workers: usize, placement: Placement, work: Vec<Work>) -> System {
    System {
        cpus,
        others: vec![],
        priority: 10,
        workers,
        placement,
        work,
        take: 1,
        look: 1,
        release: 1,
        enter: 1,
    }
}

fn run(s: &System) -> ros_launch_rt_engine::simulate::cpus::Seen {
    simulate(s, true, 1_000, &mut Random::new(1))
}

/// Two groups on two pinned workers on two CPUs run at once; two callbacks
/// of one group never do, however many CPUs there are.
#[test]
fn groups_run_at_once_and_one_group_never_does() {
    let two = |group_b| {
        vec![
            Work {
                group: 0,
                cost: 50,
                arrival: every(200),
                after: None,
            },
            Work {
                group: group_b,
                cost: 50,
                arrival: every(200),
                after: None,
            },
        ]
    };
    let s = pool(2, 2, Placement::Pinned(vec![0, 1]), two(1));
    let seen = run(&s);
    assert_eq!(seen.most_at_once, 2);
    assert!(!seen.group_overlap);
    let s = pool(2, 2, Placement::Pinned(vec![0, 1]), two(0));
    let seen = run(&s);
    assert_eq!(seen.most_at_once, 1, "one group, one at a time");
    assert!(!seen.group_overlap);
    // On one CPU two workers never run callbacks at once.
    let s = pool(1, 3, Placement::Pinned(vec![0, 0, 0]), two(1));
    assert_eq!(run(&s).most_at_once, 1);
}

/// Dispatch goes through the lock (#35): the worker that holds it is on CPU
/// 0, which a more urgent thread keeps for 300, so a callback released then
/// waits for it although the other worker's CPU is idle. With the holder on
/// the idle CPU it does not.
#[test]
fn a_callback_waits_for_the_cpu_of_the_worker_that_holds_the_lock() {
    let work = vec![Work {
        group: 0,
        cost: 10,
        arrival: Arrival {
            period: 1_000,
            jitter: 5,
        },
        after: None,
    }];
    let hog = Other {
        cpu: 0,
        priority: 20,
        section: false,
        cost: 300,
        arrival: every(1_000),
        after: None,
        also: Vec::new(),
        setup: 0,
    };
    let mut s = pool(2, 2, Placement::Pinned(vec![0, 1]), work.clone());
    s.others = vec![hog.clone()];
    let seen = run(&s);
    // Released at 5, taken once the hog ends at 300: take 1 + run 10.
    assert_eq!(seen.longest[0], 300 - 5 + 1 + 10);
    // The holder on CPU 1: take 1 + run 10 from the release.
    let mut s = pool(2, 2, Placement::Pinned(vec![1, 0]), work);
    s.others = vec![hog];
    assert_eq!(run(&s).longest[0], 1 + 10);
}

/// #407: a free worker whose last CPU is taken moves to an idle one only
/// after waiting `lag`; with no lag at once.
#[test]
fn a_free_worker_moves_to_an_idle_cpu_only_after_the_lag() {
    // The callback runs every 100. Its first run, at 0, puts the worker on
    // CPU 0. At 100 a more urgent thread takes CPU 0 for 300 (released as late
    // as its jitter allows), as the second run is released.
    let work = vec![Work {
        group: 0,
        cost: 10,
        arrival: every(100),
        after: None,
    }];
    let hog = Other {
        cpu: 0,
        priority: 20,
        section: false,
        cost: 300,
        arrival: Arrival {
            period: 10_000,
            jitter: 100,
        },
        after: None,
        also: Vec::new(),
        setup: 0,
    };
    let response = |lag| {
        let mut s = pool(2, 1, Placement::Free { lag }, work.clone());
        s.others = vec![hog.clone()];
        simulate(&s, true, 300, &mut Random::new(1)).longest[0]
    };
    // Take 1 + run 10, then waiting 50 for CPU 1 first.
    assert_eq!(response(0), 1 + 10);
    assert_eq!(response(50), 50 + 1 + 10);
}

/// On one CPU this simulator meets case 1's analysis: every response within
/// the bound `analyse` gives a [`Dispatch::Pooled`] thread whose tail is the
/// three steps. A second simulator, written apart from the first, for the
/// same bound.
#[test]
fn on_one_cpu_every_response_is_within_case_one_s_bound() {
    use ros_launch_rt_engine::{Callback, Core, Dispatch, Fact, Outcome, Release, Thread, analyse};
    let mut checked = 0;
    for seed in 1..300 {
        let mut r = Random::new(seed);
        let arrival = |r: &mut Random| {
            let period = [200, 500, 700, 1000, 1300][r.below(5) as usize];
            Arrival {
                period,
                jitter: if r.below(2) == 0 { 0 } else { r.below(period) },
            }
        };
        let workers = 1 + r.below(4) as usize;
        let work: Vec<Work> = (0..1 + r.below(4))
            .map(|_| Work {
                group: r.below(3) as usize,
                cost: 1 + r.below(60),
                arrival: arrival(&mut r),
                after: None,
            })
            .collect();
        let others: Vec<Other> = (0..r.below(3))
            .map(|_| Other {
                cpu: 0,
                priority: 5 + 5 * r.below(3) as i32,
                section: false,
                cost: 1 + r.below(60),
                arrival: arrival(&mut r),
                after: None,
                also: Vec::new(),
                setup: 0,
            })
            .collect();
        let s = System {
            cpus: 1,
            others: others.clone(),
            priority: 10,
            workers,
            placement: Placement::Pinned(vec![0; workers]),
            work: work.clone(),
            take: 1 + r.below(8),
            look: 1 + r.below(8),
            release: 1 + r.below(8),
            enter: 1 + r.below(8),
        };
        let one = |name: String, priority, cost, a, tail, dispatch| Thread {
            name: name.clone(),
            priority,
            dispatch,
            callbacks: vec![Callback {
                name,
                cost: Fact::Known(cost),
                best: None,
                releases: vec![Release::Every(Fact::Known(a))],
                rank: 0,
                tail,
            }],
            missing: vec![],
        };
        let mut pool = one("pool".into(), 10, 0, every(1), 0, Dispatch::Pooled);
        pool.callbacks = work
            .iter()
            .enumerate()
            .map(|(i, w)| Callback {
                name: format!("w{i}"),
                cost: Fact::Known(w.cost),
                best: None,
                releases: vec![Release::Every(Fact::Known(w.arrival))],
                rank: 0,
                tail: s.take + s.look + s.release + s.enter,
            })
            .collect();
        let mut threads = vec![pool];
        threads.extend(others.iter().enumerate().map(|(i, o)| {
            one(
                format!("o{i}"),
                o.priority,
                o.cost,
                o.arrival,
                0,
                Dispatch::AnyOrder,
            )
        }));
        let analysis = analyse(&[Core {
            threads,
            ..Core::default()
        }]);
        let bounds: Vec<Ns> = analysis.verdicts[0][..work.len()]
            .iter()
            .filter_map(|v| match v.outcome {
                Outcome::Bounded(b) => Some(b),
                _ => None,
            })
            .collect();
        if bounds.len() < work.len() {
            continue;
        }
        for dense in [true, false] {
            let seen = simulate(&s, dense, 20_000, &mut r);
            for (i, (&got, &bound)) in seen.longest.iter().zip(&bounds).enumerate() {
                assert!(got <= bound, "seed {seed} w{i}: {got} past {bound}");
                checked += 1;
            }
        }
    }
    assert!(checked > 300, "only {checked} checked");
}

/// A section of a less urgent thread, started just before a worker wakes on
/// its CPU, holds the worker back until it ends; an ordinary less urgent
/// thread does not.
#[test]
fn a_started_section_holds_back_a_worker_that_wakes_beside_it() {
    let work = vec![Work {
        group: 0,
        cost: 10,
        arrival: Arrival {
            period: 1_000,
            jitter: 5,
        },
        after: None,
    }];
    let low = |section| Other {
        cpu: 0,
        priority: 1,
        section,
        cost: 40,
        arrival: every(1_000),
        after: None,
        also: Vec::new(),
        setup: 0,
    };
    let response = |section| {
        let mut s = pool(1, 1, Placement::Pinned(vec![0]), work.clone());
        s.others = vec![low(section)];
        run(&s).longest[0]
    };
    // Released at 5 while the section, started at 0, runs to 40.
    assert_eq!(response(true), 40 - 5 + 1 + 10);
    assert_eq!(response(false), 1 + 10);
}

/// A timer whose executor reads the clock and works `setup` before its wait
/// (#336) wakes late by what runs in between. `a` (10 every 100, setup 5)
/// ends its tick 0 at 10 and reads the clock; its setup runs 10 to 12, `b`
/// (40, once at 12, more urgent) runs 12 to 52, and the setup ends at 55. It
/// then waits for the 90 left when it read the clock, to 145, so its tick of
/// 100 runs 145 to 155: 55 from its time. Waiting until a point in time
/// (setup 0) it runs 100 to 110.
#[test]
fn an_executor_that_reads_the_clock_wakes_late_by_what_runs_before_its_wait() {
    let system = |setup: Ns| {
        let mut s = pool(1, 1, Placement::Pinned(vec![0]), vec![]);
        s.priority = 1;
        s.others = vec![
            Other {
                cpu: 0,
                priority: 5,
                cost: 10,
                arrival: every(100),
                section: false,
                after: None,
                also: vec![],
                setup,
            },
            Other {
                cpu: 0,
                priority: 20,
                cost: 40,
                arrival: Arrival {
                    period: 1_000,
                    jitter: 12,
                },
                section: false,
                after: None,
                also: vec![],
                setup: 0,
            },
        ];
        s
    };
    let seen = |setup| simulate(&system(setup), true, 1_000, &mut Random::new(1)).others;
    assert_eq!(seen(5)[0], 55);
    assert_eq!(seen(0)[0], 10);
    // `b` itself is not delayed by either.
    assert_eq!(seen(5)[1], 40);
    // Late by more than a period: tick 0 ends at 10, its setup runs 10 to 12
    // and, after `b` (12 to 242), to 245. It waits the 90 left, to 335, and
    // runs tick 100 there, to 345: 245 from its time. Ticks 200 and 300 are
    // skipped, as `rcl_timer_call` moves the next past now, so none of them
    // runs later still.
    let mut s = system(5);
    s.others[1].cost = 230;
    let got = simulate(&s, true, 1_000, &mut Random::new(1));
    assert_eq!(got.others[0], 245);
    // Ticks 0, 100, then 400 to 900: eight runs, where ten would be queued.
    assert_eq!(got.runs[0], 8);
    assert_eq!(
        simulate(&system(5), true, 1_000, &mut Random::new(1)).runs[0],
        10
    );
}
