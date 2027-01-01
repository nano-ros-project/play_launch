//! Stream trees (#663) against the simulator: on random systems whose
//! callbacks a timer's messages release on one CPU, no simulated response
//! may exceed a bound the tree pass gave, and some must come within a third
//! of one, or the attack is too weak to mean anything. Measured when it was
//! written: 117 systems with a tree bound, 0 of 2290 bounds exceeded, and
//! the closest response at 69% of its bound. A tree bound is loose by its
//! construction, since it charges every member the whole tree's cost.

use ros_launch_rt_engine::{
    Arrival, Callback, Core, Dispatch, Fact, Load, Ns, Outcome, Release, Thread, analyse,
    simulate::{Picks, Random, longest_responses},
    tree::TREE,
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
/// sound), the largest response seen as a share of its bound (per mille),
/// and the systems with a tree bound.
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
                    close = close.max((seen * 1000 / bound.max(1)) as usize);
                }
            }
        }
    }
    (checked, over, close, systems)
}

#[test]
fn no_member_of_a_tree_ends_after_its_tree_bound() {
    let (checked, over, close, systems) = attack(0..3_000);
    eprintln!(
        "{systems} systems with a tree bound; {checked} checked; over {over}; the closest \
         response reached {close} per mille of its bound"
    );
    assert_eq!(over, 0);
    assert!(systems > 100, "too few trees: {systems}");
    assert!(
        close > 300,
        "no response came within a third of a tree bound, so the attack is too weak: {close}"
    );
}
