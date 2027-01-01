//! When response times do not settle (#659): which bounds survive, and why.
//!
//! A bound survives rounds that never settle only where its window read no
//! other callback's response: a callback a message releases is counted there
//! by what releases its producer inside the window, never by the producer's
//! response as seen from outside. Every other figure that depends on a
//! response that keeps moving is voided, naming the callbacks still moving.

use ros_launch_rt_engine::{
    Arrival, Blocking, Callback, Core, Dispatch, Fact, Load, Ns, Outcome, Release, Thread, analyse,
};

fn after(producer: &str, transit: Ns) -> Release {
    Release::After {
        callback: producer.into(),
        transit: Fact::Known(transit),
    }
}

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

/// The attack generator's seed 2741: a chain of messages between callbacks
/// of one priority on one CPU, at about 30% load. Counted by their
/// producers' responses the windows raise each other without end; counted
/// by source the time on the way is charged as work and fills the CPU (#663).
/// Only `t2/c1`'s window closes by source.
fn seed_2741() -> Core {
    Core {
        threads: vec![
            thread(
                "t2",
                2,
                Dispatch::Ranked,
                vec![
                    cb("t2/c0", 451, 0, 0, vec![after("t1/c0", 1212)]),
                    cb("t2/c1", 46, 2, 0, vec![after("t0/c0", 526)]),
                    cb("t2/c2", 1126, 0, 14, vec![after("t1/c0", 0)]),
                ],
            ),
            thread(
                "t1",
                2,
                Dispatch::AnyOrder,
                vec![cb("t1/c0", 68, 0, 0, vec![after("t0/c1", 202)])],
            ),
            thread(
                "t0",
                2,
                Dispatch::AnyOrder,
                vec![
                    cb("t0/c0", 255, 2, 0, vec![every(7000, 3922)]),
                    cb("t0/c1", 91, 0, 0, vec![after("t0/c0", 0)]),
                ],
            ),
        ],
        loads: vec![Load {
            name: "load0".into(),
            above: None,
            work: Fact::Known((
                41,
                Arrival {
                    period: 10_000,
                    jitter: 4368,
                },
            )),
            also: vec![(
                164,
                Arrival {
                    period: 30_000,
                    jitter: 29_836,
                },
            )],
            after: None,
        }],
        blocking: vec![Blocking {
            name: "section0".into(),
            longest: Fact::Known(608),
        }],
    }
}

fn outcome<'a>(verdicts: &'a [Vec<ros_launch_rt_engine::Verdict>], name: &str) -> &'a Outcome {
    &verdicts
        .iter()
        .flatten()
        .find(|v| v.callback == name)
        .unwrap_or_else(|| panic!("no verdict for {name}"))
        .outcome
}

/// `t2/c1`'s window reads no response, so its bound stands though the rest
/// never settle; the rest are Unsettled. Simulation peaks at 1226 ns for it.
/// Seed 2741's stream tree (#663) bounds them all, so the rounds are seen
/// here beside a callback released by two streams, which refuses the tree;
/// and with the tree, every one is bounded by it.
#[test]
fn a_window_that_reads_no_response_keeps_its_bound_when_others_do_not_settle() {
    let mut untreed = seed_2741();
    untreed.threads.push(thread(
        "t3",
        3,
        Dispatch::AnyOrder,
        vec![cb(
            "t3/z",
            10,
            0,
            0,
            vec![every(50_000, 0), every(70_000, 0)],
        )],
    ));
    let analysis = analyse(&[untreed]);
    let v = &analysis.verdicts;
    // 72828 alone, and 40 more for z's four runs in its window.
    assert_eq!(outcome(v, "t2/c1"), &Outcome::Bounded(72_868));
    for name in ["t2/c0", "t2/c2", "t1/c0", "t0/c0", "t0/c1"] {
        assert_eq!(outcome(v, name), &Outcome::Unsettled, "{name}");
    }
    let treed = analyse(&[seed_2741()]);
    for v in &treed.verdicts[0] {
        assert!(
            matches!(v.outcome, Outcome::Bounded(_))
                && v.shares
                    .iter()
                    .any(|s| s.name.starts_with(ros_launch_rt_engine::tree::TREE)),
            "{v:?}"
        );
    }
}

/// The negative: a window that reads a response is voided when the rounds
/// do not settle, even where that response itself stopped moving. Beside
/// seed 2741, `p` on a CPU of its own settles, and `x`, alone on a third CPU,
/// is released by `p`'s messages, so its release jitter is `p`'s response.
/// Its window is the same in every round, yet it read a response, so its
/// figure is voided, naming what keeps moving; `p`'s own bound, which read
/// none, stands.
#[test]
fn a_window_that_reads_a_response_is_voided_when_the_rounds_do_not_settle() {
    let p = Core {
        threads: vec![thread(
            "p",
            1,
            Dispatch::AnyOrder,
            vec![cb("p/c0", 100, 0, 0, vec![every(10_000, 0)])],
        )],
        ..Core::default()
    };
    let x = Core {
        threads: vec![thread(
            "x",
            1,
            Dispatch::AnyOrder,
            vec![cb("x/c0", 100, 0, 0, vec![after("p/c0", 0)])],
        )],
        ..Core::default()
    };
    // Alone, `x` has a bound.
    let settled = analyse(&[p.clone(), x.clone()]);
    assert_eq!(outcome(&settled.verdicts, "x/c0"), &Outcome::Bounded(100));

    let analysis = analyse(&[seed_2741(), p, x]);
    let v = &analysis.verdicts;
    // Its window read no response, so its 72828 stood after the rounds;
    // its stream tree from t0/c0 lowers it since #663.
    assert_eq!(outcome(v, "t2/c1"), &Outcome::Bounded(13_219));
    assert_eq!(outcome(v, "p/c0"), &Outcome::Bounded(100));
    match outcome(v, "x/c0") {
        Outcome::Unbounded { missing, known } => {
            let why = missing.join("; ");
            assert!(
                why.contains("t0/c0") && why.contains("keep raising each other"),
                "{why}"
            );
            assert_eq!(*known, Some(100));
        }
        o => panic!("x/c0 kept {o:?}"),
    }
}

/// The attack generator's seed 78: `t0/c0`'s own consumer `t1/c0`, more
/// urgent, is counted in its window with `t0/c0`'s response as its release
/// jitter, so the window feeds itself until it passes the horizon. Then it
/// stops moving and the rounds end as settled; that window is no bound, and
/// a window that reads its response lacks a fact instead of taking a figure
/// from it. `t1/c1`, released by a period of its own, keeps its bound.
#[test]
fn a_window_at_the_horizon_is_neither_settled_nor_a_bound() {
    let core = Core {
        threads: vec![
            thread(
                "t0",
                1,
                Dispatch::AnyOrder,
                vec![cb(
                    "t0/c0",
                    1394,
                    1,
                    336,
                    vec![every(5000, 1715), every(7000, 0)],
                )],
            ),
            thread(
                "t1",
                2,
                Dispatch::Ranked,
                vec![
                    cb("t1/c0", 422, 1, 0, vec![after("t0/c0", 2422)]),
                    cb("t1/c1", 846, 2, 0, vec![every(5000, 154)]),
                ],
            ),
        ],
        loads: vec![Load {
            name: "load0".into(),
            above: Some(2),
            work: Fact::Known((
                107,
                Arrival {
                    period: 7000,
                    jitter: 2195,
                },
            )),
            also: vec![],
            after: None,
        }],
        blocking: vec![],
    };
    let analysis = analyse(&[core]);
    let v = &analysis.verdicts;
    assert_eq!(outcome(v, "t0/c0"), &Outcome::Unsettled);
    match outcome(v, "t1/c0") {
        Outcome::Unbounded { missing, .. } => {
            assert!(missing.iter().any(|m| m.contains("t0/c0")), "{missing:?}")
        }
        o => panic!("t1/c0 took {o:?}"),
    }
    assert_eq!(outcome(v, "t1/c1"), &Outcome::Bounded(1375));
}
