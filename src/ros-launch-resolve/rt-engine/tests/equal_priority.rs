//! Threads of equal priority in the simulator (#658): SCHED_FIFO runs them in
//! runqueue order, and play_launch's executor yields to every ready equal
//! before each look. Two rules the simulator used to follow were harsher
//! than that, and made the attack find responses past bounds the engine
//! states rightly. Each system here was found by the attack: its bound holds
//! under the faithful rules and is exceeded under the replaced one.

use ros_launch_rt_engine::{
    Arrival, Blocking, Callback, Core, Dispatch, Fact, Load, Ns, Outcome, Release, Thread, analyse,
    simulate::{Picks, Random, Replaced, longest_responses_replaced},
};

const PICKS: [Picks; 5] = [
    Picks::Snapshot,
    Picks::AnyCallback,
    Picks::NewestCallback,
    Picks::Random,
    Picks::Newest,
];

fn every(period: Ns, jitter: Ns) -> Release {
    Release::Every(Fact::Known(Arrival { period, jitter }))
}

fn cb(name: &str, cost: Ns, rank: i64, tail: Ns, releases: Vec<Release>) -> Callback {
    Callback {
        name: name.into(),
        cost: Fact::Known(cost),
        best: Some(cost),
        rank,
        tail,
        releases,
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

/// The attack's seed 81: a thread that runs by rank beside an equal that
/// runs in any order, on a CPU overloaded by the ranked thread's less urgent
/// callbacks. The urgent callback, `t1/c0`, has a bound.
fn seed_81() -> Core {
    let after = |p: &str| Release::After {
        callback: p.into(),
        transit: Fact::Known(0),
    };
    Core {
        threads: vec![
            thread(
                "t0",
                2,
                Dispatch::Ranked,
                vec![cb("t0/c0", 231, 2, 0, vec![every(10_000, 0)])],
            ),
            thread(
                "t1",
                1,
                Dispatch::Ranked,
                vec![
                    cb(
                        "t1/c0",
                        912,
                        2,
                        0,
                        vec![every(2000, 321), every(10_000, 296)],
                    ),
                    cb(
                        "t1/c1",
                        537,
                        0,
                        0,
                        vec![every(10_000, 3140), every(7000, 0)],
                    ),
                    cb("t1/c2", 450, 1, 385, vec![after("t1/c0")]),
                ],
            ),
            thread(
                "t2",
                1,
                Dispatch::AnyOrder,
                vec![
                    cb("t2/c0", 1311, 0, 0, vec![every(10_000, 0)]),
                    cb("t2/c1", 233, 1, 0, vec![every(7000, 701)]),
                ],
            ),
        ],
        loads: vec![],
        blocking: vec![Blocking {
            name: "section0".into(),
            longest: Fact::Known(62),
        }],
    }
}

/// The attack's seed 532: one thread that runs by rank, overloaded by its
/// less urgent callbacks, and a host load at its priority.
fn seed_532() -> Core {
    Core {
        threads: vec![thread(
            "t0",
            2,
            Dispatch::Ranked,
            vec![
                cb("t0/c0", 1443, 2, 370, vec![every(2000, 398)]),
                cb(
                    "t0/c1",
                    269,
                    1,
                    248,
                    vec![Release::After {
                        callback: "t0/c0".into(),
                        transit: Fact::Known(2802),
                    }],
                ),
                cb("t0/c2", 640, 1, 0, vec![every(2000, 809), every(2000, 0)]),
            ],
        )],
        loads: vec![Load {
            name: "load0".into(),
            above: Some(2),
            work: Fact::Known((
                388,
                Arrival {
                    period: 10_000,
                    jitter: 2610,
                },
            )),
            also: vec![],
            after: None,
        }],
        blocking: vec![Blocking {
            name: "section0".into(),
            longest: Fact::Known(545),
        }],
    }
}

/// The longest response of callback `i` over simulator seeds and pick orders,
/// sparse releases and dense, under `replaced`.
fn longest(core: &Core, i: usize, seeds: std::ops::Range<u64>, replaced: Replaced) -> Ns {
    let mut most = 0;
    for seed in seeds {
        let mut r = Random::new(seed);
        for picks in PICKS {
            for dense in [true, false] {
                let seen =
                    longest_responses_replaced(core, picks, dense, 3_000_000, &mut r, replaced);
                most = most.max(seen.longest[i]);
            }
        }
    }
    most
}

fn bound(core: &Core, i: usize) -> Ns {
    match analyse(std::slice::from_ref(core)).verdicts[0][i].outcome {
        Outcome::Bounded(x) => x,
        ref o => panic!("callback {i} has no bound: {o:?}"),
    }
}

#[test]
fn a_ranked_threads_bound_beside_an_equal_holds_in_runqueue_order() {
    let core = seed_81();
    let bound = bound(&core, 1);
    let seen = longest(&core, 1, 0..40, Replaced::default());
    assert!(seen <= bound, "t1/c0 took {seen} ns, its bound is {bound}");
}

/// Harsher than SCHED_FIFO: the kernel never hands the CPU to the equal
/// holding the oldest job, so the ranked thread's old backlog does not keep
/// the CPU from the equal that runs in any order, whose queue then grew.
#[test]
fn the_oldest_job_first_rule_exceeds_that_bound() {
    let core = seed_81();
    let bound = bound(&core, 1);
    let replaced = Replaced {
        oldest_job_first: true,
        ..Replaced::default()
    };
    let seen = longest(&core, 1, 0..80, replaced);
    assert!(
        seen > bound,
        "t1/c0 took {seen} ns, within its bound {bound}"
    );
}

#[test]
fn a_bound_beside_a_load_of_its_priority_holds_with_the_load_in_order() {
    let core = seed_532();
    let bound = bound(&core, 0);
    let seen = longest(&core, 0, 0..40, Replaced::default());
    assert!(seen <= bound, "t0/c0 took {seen} ns, its bound is {bound}");
}

/// Harsher than the host, and only with the oldest-job rule: picking a
/// load's runs newest first leaves old ones queued, and their age then wins
/// the CPU from the thread that runs by rank at every boundary. A load has no
/// callbacks to pick among, and SCHED_FIFO does not look at a job's age:
/// either correction alone keeps the bound.
#[test]
fn picking_among_a_loads_runs_by_age_exceeds_that_bound() {
    let core = seed_532();
    let bound = bound(&core, 0);
    let both = Replaced {
        oldest_job_first: true,
        picks_in_loads: true,
    };
    let seen = longest(&core, 0, 0..40, both);
    assert!(
        seen > bound,
        "t0/c0 took {seen} ns, within its bound {bound}"
    );
    for one in [
        Replaced {
            oldest_job_first: true,
            ..Replaced::default()
        },
        Replaced {
            picks_in_loads: true,
            ..Replaced::default()
        },
    ] {
        let seen = longest(&core, 0, 0..20, one);
        assert!(
            seen <= bound,
            "{one:?}: t0/c0 took {seen} ns, its bound is {bound}"
        );
    }
}
