//! Stream trees (#663) against the simulator: on random systems whose
//! callbacks a timer's messages release on one CPU, no simulated response
//! may exceed a bound the tree pass gave, and some must come close, or the
//! attack is too weak to mean anything.

use ros_launch_rt_engine::{
    Arrival, Callback, Core, Dispatch, Fact, Load, Ns, Outcome, Release, Thread, analyse,
    simulate::{Picks, Random, longest_responses},
    tree::{NO_TREE, TREE},
};

const PICKS: [Picks; 5] = [
    Picks::Snapshot,
    Picks::AnyCallback,
    Picks::NewestCallback,
    Picks::Random,
    Picks::Newest,
];

/// A timer and the callbacks its messages release, one by one, on threads
/// of one or two priorities; sometimes a timer in no tree, and a load.
fn tree_core(r: &mut Random) -> Core {
    let periods = [20, 50, 70, 100, 130][r.below(5) as usize] * 100;
    let mut threads: Vec<Thread> = (0..1 + r.below(3))
        .map(|t| Thread {
            name: format!("t{t}"),
            priority: 1 + r.below(2) as i32,
            dispatch: Dispatch::Ranked,
            callbacks: vec![],
            missing: vec![],
        })
        .collect();
    let mut names: Vec<String> = Vec::new();
    let members = 2 + r.below(5);
    for m in 0..members {
        let releases = if m == 0 {
            vec![Release::Every(Fact::Known(Arrival {
                period: periods,
                jitter: r.below(periods),
            }))]
        } else {
            vec![Release::After {
                callback: names[r.below(names.len() as u64) as usize].clone(),
                transit: Fact::Known(r.below(3) * r.below(1500)),
            }]
        };
        let t = r.below(threads.len() as u64) as usize;
        let name = format!("{}/c{}", threads[t].name, threads[t].callbacks.len());
        let cost = 1 + r.below(periods / (2 * members));
        threads[t].callbacks.push(Callback {
            name: name.clone(),
            cost: Fact::Known(cost),
            best: Some(cost),
            tail: 0,
            rank: r.below(3) as i64,
            releases,
        });
        names.push(name);
    }
    if r.below(2) == 0 {
        let period = [30, 100][r.below(2) as usize] * 100;
        let t = r.below(threads.len() as u64) as usize;
        let cost = 1 + r.below(period / 10);
        let name = format!("{}/c{}", threads[t].name, threads[t].callbacks.len());
        threads[t].callbacks.push(Callback {
            name,
            cost: Fact::Known(cost),
            best: Some(cost),
            tail: 0,
            rank: r.below(3) as i64,
            releases: vec![Release::Every(Fact::Known(Arrival {
                period,
                jitter: r.below(period),
            }))],
        });
    }
    threads.retain(|t| !t.callbacks.is_empty());
    for t in &mut threads {
        if t.callbacks.len() == 1 && r.below(2) == 0 {
            t.dispatch = Dispatch::AnyOrder;
        }
    }
    let loads = (0..r.below(2))
        .map(|i| {
            let period = [100, 300][r.below(2) as usize] * 100;
            Load {
                name: format!("load{i}"),
                above: None,
                work: Fact::Known((
                    1 + r.below(200),
                    Arrival {
                        period,
                        jitter: r.below(period),
                    },
                )),
                also: vec![],
                after: None,
            }
        })
        .collect();
    Core {
        threads,
        loads,
        blocking: vec![],
    }
}

fn is_tree(v: &ros_launch_rt_engine::Verdict) -> bool {
    v.shares.iter().any(|s| s.name.starts_with(TREE))
}

/// How many tree bounds were checked, the largest overshoot seen (0 when
/// sound), how many came within 5% of their bound, and the systems with a
/// tree bound.
fn attack(seeds: std::ops::Range<u64>) -> (usize, Ns, usize, usize) {
    let (mut checked, mut over, mut close, mut systems) = (0, 0, 0, 0);
    for seed in seeds {
        let mut r = Random::new(seed);
        let core = tree_core(&mut r);
        let analysis = analyse(std::slice::from_ref(&core));
        let verdicts = &analysis.verdicts[0];
        if !verdicts.iter().any(is_tree) {
            continue;
        }
        systems += 1;
        for picks in PICKS {
            for dense in [true, false] {
                let seen = longest_responses(&core, picks, dense, 150_000, &mut r);
                for (v, seen) in verdicts.iter().zip(seen.longest) {
                    let Outcome::Bounded(bound) = v.outcome else {
                        continue;
                    };
                    if !is_tree(v) {
                        continue;
                    }
                    checked += 1;
                    assert!(
                        seen <= bound,
                        "seed {seed}: {} took {seen}, past its tree bound {bound}: {core:?}",
                        v.callback
                    );
                    over = over.max(seen.saturating_sub(bound));
                    close += usize::from(seen * 100 >= bound * 95);
                }
            }
        }
    }
    (checked, over, close, systems)
}

#[test]
fn no_member_of_a_tree_ends_after_its_tree_bound() {
    let (checked, over, close, systems) = attack(0..3_000);
    eprintln!("{systems} systems with a tree bound; {checked} checked; over {over}; {close} close");
    assert_eq!(over, 0);
    assert!(systems > 100, "too few trees: {systems}");
    assert!(
        close > 0,
        "no response came near a tree bound, so the attack is too weak"
    );
}

/// A member's bound reads the arrivals of a task in no tree; one released
/// by a message whose producer's figure did not settle may still move, so
/// the tree gets no bound and its members say why (#663).
#[test]
fn a_tree_beside_an_unsettled_message_released_task_gets_no_bound() {
    let every = |period, jitter| Release::Every(Fact::Known(Arrival { period, jitter }));
    let after = |callback: &str| Release::After {
        callback: callback.into(),
        transit: Fact::Known(0),
    };
    let cb = |name: &str, cost, rank, releases| Callback {
        name: name.into(),
        cost: Fact::Known(cost),
        best: Some(cost),
        tail: 0,
        rank,
        releases: vec![releases],
    };
    let thread = |name: &str, priority, callbacks| Thread {
        name: name.into(),
        priority,
        dispatch: Dispatch::Ranked,
        callbacks,
        missing: vec![],
    };
    // The tree a -> b on one thread; on another CPU's worth of the same
    // priority a pair x <-> y that release each other, so the rounds never
    // settle, and a task z released by y's messages.
    let tree = Core {
        threads: vec![
            thread(
                "t0",
                2,
                vec![
                    cb("a", 100, 0, every(10_000, 0)),
                    cb("b", 100, 1, after("a")),
                ],
            ),
            thread("t1", 2, vec![cb("z", 50, 0, after("y"))]),
            thread(
                "t2",
                1,
                vec![cb("x", 3_000, 0, after("y")), cb("y", 3_000, 1, after("x"))],
            ),
        ],
        ..Default::default()
    };
    let analysis = analyse(std::slice::from_ref(&tree));
    let v = &analysis.verdicts[0];
    assert!(!v.iter().any(is_tree), "{v:#?}");
    let named = |name: &str| v.iter().find(|v| v.callback == name).unwrap();
    for member in ["a", "b"] {
        let m = named(member);
        if !matches!(m.outcome, Outcome::Bounded(_)) {
            assert!(
                m.shares.iter().any(|s| s.name.starts_with(NO_TREE)),
                "{member} names why it has no tree bound: {m:#?}"
            );
        }
    }
}
