//! A thread of several workers ([`Dispatch::Pooled`], #35) against the
//! simulator. The simulator runs the workers themselves (the executor's lock,
//! the worker that waits taking a run, the others waiting for the lock) and
//! not the callbacks' tails; the analysis charges each run its tail. The
//! attack shows that a tail of the four steps a run costs the workers is
//! enough, and that leaving out any one of them is noticed.

use ros_launch_rt_engine::{
    Arrival, Blocking, Callback, Core, Dispatch, Fact, Load, Ns, Outcome, Release, Thread, analyse,
    simulate::{Picks, Pool, Random, longest_pooled},
};
use std::collections::BTreeMap;

/// A placeholder second release that `random_core` replaces (#673).
const FAN_IN: Release = Release::Every(Fact::Missing(String::new()));

/// A core with one pooled thread among others, and its pool.
fn random_core(r: &mut Random) -> (Core, BTreeMap<usize, Pool>) {
    let arrival = |r: &mut Random| {
        let period = [20, 50, 70, 100, 130, 200][r.below(6) as usize] * 100;
        Arrival {
            period,
            jitter: if r.below(2) == 0 { 0 } else { r.below(period) },
        }
    };
    let count = 1 + r.below(4) as usize;
    let pooled = r.below(count as u64) as usize;
    let pool_callbacks = 1 + r.below(4) as usize;
    let mut pool = Pool {
        workers: 1 + r.below(4) as u32,
        // Several groups, and sometimes two callbacks in one.
        groups: (0..pool_callbacks)
            .map(|_| r.below(pool_callbacks as u64) as usize)
            .collect(),
        take: r.below(300),
        look: r.below(300),
        release: r.below(300),
        enter: r.below(300),
    };
    // Sometimes one step dominates, so that leaving it out shows.
    if r.below(2) == 0 {
        match r.below(4) {
            0 => pool.take += 400,
            1 => pool.look += 400,
            2 => pool.release += 400,
            _ => pool.enter += 400,
        }
    }
    let handoff = pool.take + pool.look + pool.release + pool.enter;
    let threads: Vec<Thread> = (0..count)
        .map(|t| {
            let here = t == pooled;
            Thread {
                name: format!("t{t}"),
                // Few levels, so that equal priorities are common.
                priority: 1 + r.below(3) as i32,
                dispatch: if here {
                    Dispatch::Pooled
                } else {
                    [Dispatch::AnyOrder, Dispatch::Ranked][r.below(2) as usize]
                },
                callbacks: (0..if here {
                    pool_callbacks
                } else {
                    1 + r.below(3) as usize
                })
                    .map(|c| {
                        let cost = 1 + r.below(1500);
                        Callback {
                            // The workers' steps, for a pooled thread.
                            tail: if here {
                                handoff
                            } else {
                                r.below(2) * r.below(400)
                            },
                            name: format!("t{t}/c{c}"),
                            cost: Fact::Known(cost),
                            best: Some(cost),
                            rank: r.below(3) as i64,
                            // One timer at most (#673); see `attack.rs`.
                            releases: (0..1 + r.below(2))
                                .map(|i| {
                                    let a = arrival(r);
                                    if i == 0 {
                                        Release::Every(Fact::Known(a))
                                    } else {
                                        FAN_IN.clone()
                                    }
                                })
                                .collect(),
                        }
                    })
                    .collect(),
                missing: vec![],
            }
        })
        .collect();
    let mut core = Core {
        threads,
        loads: (0..r.below(2))
            .map(|i| Load {
                name: format!("load{i}"),
                above: (r.below(2) == 0).then(|| 1 + r.below(3) as i32),
                also: vec![],
                work: Fact::Known((1 + r.below(400), arrival(r))),
                after: None,
            })
            .collect(),
        blocking: (0..r.below(2))
            .map(|i| Blocking {
                name: format!("section{i}"),
                longest: Fact::Known(1 + r.below(800)),
            })
            .collect(),
    };
    // Some callbacks follow an earlier one instead.
    // A callback marked `FAN_IN` that follows is fed by two earlier ones,
    // the one drawn and the one before it, with no draw of its own (#673);
    // one that does not follow keeps its one timer.
    let mut before: Vec<String> = Vec::new();
    for c in core.threads.iter_mut().flat_map(|t| &mut t.callbacks) {
        let fan_in = c.releases.len() > 1;
        c.releases.truncate(1);
        if !before.is_empty() && r.below(3) == 0 {
            let k = r.below(before.len() as u64) as usize;
            let transit = Fact::Known(r.below(3) * r.below(1500));
            c.releases = vec![Release::After {
                callback: before[k].clone(),
                transit: transit.clone(),
            }];
            if fan_in && before.len() > 1 {
                c.releases.push(Release::After {
                    callback: before[(k + before.len() - 1) % before.len()].clone(),
                    transit,
                });
            }
        }
        before.push(c.name.clone());
    }
    (core, BTreeMap::from([(pooled, pool)]))
}

/// How many bounds were checked, the largest overshoot (0 when sound), and
/// how many responses came within 2% of their bound.
fn attack(seeds: std::ops::Range<u64>, weaken: impl Fn(&mut Core, &Pool)) -> (usize, Ns, usize) {
    let (mut checked, mut over, mut close) = (0, 0, 0);
    for seed in seeds {
        let mut r = Random::new(seed);
        let (core, pools) = random_core(&mut r);
        let mut analysed = core.clone();
        for (&t, pool) in &pools {
            let mut one = Core {
                threads: vec![analysed.threads[t].clone()],
                ..Core::default()
            };
            weaken(&mut one, pool);
            analysed.threads[t] = one.threads.remove(0);
        }
        let analysis = analyse(&[analysed]);
        let bounds = &analysis.verdicts[0];
        // Every Bounded verdict is judged, beside Overloaded or Unsettled ones
        // too (#658): skipping those systems hid a simulator harsher than
        // SCHED_FIFO, and would hide an engine that undercharged them.
        if !bounds
            .iter()
            .any(|v| matches!(v.outcome, Outcome::Bounded(_)))
        {
            continue;
        }
        // Snapshot is no order of a pool's: its workers each wait anew.
        for picks in [
            Picks::AnyCallback,
            Picks::NewestCallback,
            Picks::Random,
            Picks::Newest,
        ] {
            for dense in [true, false] {
                let seen = longest_pooled(&core, &pools, picks, dense, 150_000, &mut r);
                for (v, seen) in bounds.iter().zip(seen.longest) {
                    let Outcome::Bounded(window) = v.outcome else {
                        continue;
                    };
                    let run = analysis.shorter(v).filter(|_| picks.keeps_order());
                    let bound = run.map_or(window, |run| run.end);
                    checked += 1;
                    over = over.max(seen.saturating_sub(bound));
                    // The bound reaches the end of the run's own tail, as for
                    // every thread (#234): for a pool's callback, the steps the
                    // worker takes after it.
                    let after = pools
                        .iter()
                        .find(|(t, _)| {
                            core.threads[**t]
                                .callbacks
                                .iter()
                                .any(|c| c.name == v.callback)
                        })
                        .map_or(0, |(_, p)| p.look + p.release + p.enter);
                    close += usize::from((seen + after) * 100 >= bound * 98);
                }
            }
        }
    }
    (checked, over, close)
}

#[test]
fn no_response_of_a_pool_exceeds_its_bound() {
    let (checked, over, close) = attack(1..600, |_, _| {});
    assert_eq!(over, 0, "a response exceeded its bound by {over} ns");
    assert!(checked > 1_500, "only {checked} bounds were checked");
    assert!(
        close * 25 > checked,
        "only {close} of {checked} responses came near their bound"
    );
}

/// The hand-off, or any one of its steps, left out of the tail must be
/// noticed: otherwise the attack above would pass without it.
#[test]
fn the_attack_notices_each_step_of_the_handoff_left_out() {
    let without = |what: &str, step: &dyn Fn(&Pool) -> Ns| {
        let (_, over, _) = attack(1..300, |c, pool| {
            for cb in c.threads.iter_mut().flat_map(|t| &mut t.callbacks) {
                cb.tail -= step(pool);
            }
        });
        assert!(over > 0, "leaving out {what} went unnoticed");
    };
    without("the whole hand-off", &|p| {
        p.take + p.look + p.release + p.enter
    });
    without("the take", &|p| p.take);
    without("the look after a callback's end", &|p| p.look);
    without("the release", &|p| p.release);
    without("the return to waiting", &|p| p.enter);
}

/// A pool of one worker is the same thread as a single-threaded executor, so
/// with no hand-off its responses are those of [`Dispatch::AnyOrder`]: the
/// simulator's pool adds nothing of its own. Compared where no tie is broken
/// by the order of a list (below).
#[test]
fn a_pool_of_one_worker_with_no_handoff_runs_as_one_thread() {
    use ros_launch_rt_engine::simulate::longest_responses;
    let mut compared = 0;
    for seed in 1..200 {
        let mut r = Random::new(seed);
        let (mut core, mut pools) = random_core(&mut r);
        for pool in pools.values_mut() {
            *pool = Pool {
                workers: 1,
                groups: vec![0],
                take: 0,
                look: 0,
                release: 0,
                enter: 0,
            };
        }
        // Every priority its own. Among equals the two simulators break ties
        // by the order of their lists, and a finishing worker goes on into
        // its wait and keeps the CPU, where the single-threaded model hands it
        // to the thread that waited longest.
        // And one callback each, released one way: two runs released at once
        // are then runs of one callback, which cost the same, so how each
        // simulator breaks that tie makes no difference either.
        for (i, t) in core.threads.iter_mut().enumerate() {
            t.priority = 10 * (i as i32 + 1);
            t.callbacks.truncate(1);
            t.callbacks[0].releases.truncate(1);
        }
        for l in &mut core.loads {
            l.above = None;
        }
        for &t in pools.keys() {
            core.threads[t].dispatch = Dispatch::AnyOrder;
            for cb in &mut core.threads[t].callbacks {
                cb.tail = 0;
            }
        }
        // Where the CPU is overloaded the smallest difference in order grows
        // without end, so only schedulable cores are compared.
        let verdicts = &analyse(&[core.clone()]).verdicts[0];
        if verdicts
            .iter()
            .any(|v| !matches!(v.outcome, Outcome::Bounded(_)))
        {
            continue;
        }
        compared += 1;
        let pooled = longest_pooled(
            &core,
            &pools,
            Picks::Newest,
            true,
            50_000,
            &mut Random::new(7),
        );
        let plain = longest_responses(&core, Picks::Newest, true, 50_000, &mut Random::new(7));
        assert_eq!(pooled.longest, plain.longest, "seed {seed}");
    }
    assert!(compared > 50, "only {compared} cores were compared");
}
