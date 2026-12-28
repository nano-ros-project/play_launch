//! A pool of executor workers on several CPUs (#35, case 2) against
//! [`pool::serialized`]: no simulated response may pass the bound, whatever
//! the number of workers and wherever they run, and leaving out any term is
//! noticed.
//!
//! The placements are chosen against the lemma on #35: workers pinned onto the
//! CPUs that more urgent threads keep busy, free workers that Linux leaves
//! waiting beside a free CPU for long (#407), and less urgent sections that
//! hold a CPU as a worker wakes there.

use ros_launch_rt_engine::{
    Arrival, Blocking, Callback, Core, Dispatch, Fact, Ns, Outcome, Release, Thread, analyse,
    pool::serialized,
    simulate::{
        Random,
        cpus::{Other, Placement, System, Work, simulate},
    },
};

const POOL: i32 = 10;

fn arrival(r: &mut Random) -> Arrival {
    let period = [300, 500, 700, 1000, 1300, 2000][r.below(6) as usize];
    Arrival {
        period,
        jitter: if r.below(2) == 0 { 0 } else { r.below(period) },
    }
}

fn random_system(r: &mut Random) -> System {
    // A third of the systems are ones where the bound is tight: every
    // worker on one CPU, nothing elsewhere that can delay the pool, and no
    // section. There the hand-off's parts decide, so leaving one out shows.
    if r.below(3) == 0 {
        return tight(r);
    }
    let cpus = 2 + r.below(3) as usize;
    let workers = 1 + r.below(6) as usize;
    let mut others = Vec::new();
    for cpu in 0..cpus {
        for _ in 0..r.below(3) {
            let priority = [5, 10, 15, 20][r.below(4) as usize];
            let a = arrival(r);
            others.push(Other {
                cpu,
                priority,
                // A less urgent thread is a section half the time.
                section: priority < POOL && r.below(2) == 0,
                cost: 1 + r.below(a.period / 8),
                arrival: a,
                after: None,
                also: Vec::new(),
                setup: 0,
            });
        }
    }
    // Often one CPU that a more urgent thread keeps busy for long.
    let hogged = r.below(cpus as u64) as usize;
    if r.below(2) == 0 {
        let period = [1000, 2000, 3000][r.below(3) as usize];
        others.push(Other {
            cpu: hogged,
            priority: 20,
            section: false,
            cost: period / 3 + r.below(period / 4),
            arrival: Arrival {
                period,
                jitter: r.below(period),
            },
            after: None,
            also: Vec::new(),
            setup: 0,
        });
    }
    let placement = match r.below(3) {
        // Every worker on the hogged CPU.
        0 => Placement::Pinned(vec![hogged; workers]),
        1 => Placement::Pinned(
            (0..workers)
                .map(|_| r.below(cpus as u64) as usize)
                .collect(),
        ),
        _ => Placement::Free {
            lag: [0, 50, 500, 5000][r.below(4) as usize],
        },
    };
    let work = (0..1 + r.below(5))
        .map(|_| {
            let a = arrival(r);
            Work {
                group: r.below(3) as usize,
                cost: 1 + r.below(a.period / 10),
                arrival: a,
                after: None,
            }
        })
        .collect();
    let step = |r: &mut Random| 1 + r.below(30);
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
    let cpus = 2 + r.below(3) as usize;
    let workers = 1 + r.below(4) as usize;
    let mut others = Vec::new();
    if r.below(2) == 0 {
        let a = arrival(r);
        others.push(Other {
            cpu: 0,
            priority: 20,
            section: false,
            cost: 1 + r.below(a.period / 5),
            arrival: a,
            after: None,
            also: Vec::new(),
            setup: 0,
        });
    }
    // A less urgent section on the workers' CPU, often enough to meet a
    // wake-up as it starts.
    if r.below(2) == 0 {
        let period = [100, 150, 250][r.below(3) as usize];
        others.push(Other {
            cpu: 0,
            priority: 5,
            section: true,
            cost: period / 3 + r.below(period / 3),
            arrival: Arrival { period, jitter: 0 },
            after: None,
            also: Vec::new(),
            setup: 0,
        });
    }
    let work = (0..1 + r.below(4))
        .map(|_| {
            let a = arrival(r);
            Work {
                group: r.below(4) as usize,
                cost: 1 + r.below(a.period / 4),
                arrival: a,
                after: None,
            }
        })
        .collect();
    // Small steps half the time, so that a section is not hidden behind the
    // steps a run's own window ends with; else one step that dominates.
    let mut steps = [0; 4].map(|_| 1 + r.below(60));
    if r.below(2) == 0 {
        steps = [0; 4].map(|_| 1 + r.below(5));
    } else {
        steps[r.below(4) as usize] += 150;
    }
    System {
        cpus,
        others,
        priority: POOL,
        workers,
        placement: Placement::Pinned(vec![0; workers]),
        work,
        take: steps[0],
        look: steps[1],
        release: steps[2],
        enter: steps[3],
    }
}

fn one(name: String, priority: i32, cost: Ns, a: Arrival) -> Thread {
    Thread {
        name: name.clone(),
        priority,
        dispatch: Dispatch::AnyOrder,
        callbacks: vec![Callback {
            name,
            cost: Fact::Known(cost),
            best: None,
            releases: vec![Release::Every(Fact::Known(a))],
            rank: 0,
            tail: 0,
        }],
        missing: vec![],
    }
}

/// Each CPU's threads, its sections as blocking, and the longest section of
/// the set.
fn cores(s: &System) -> (Vec<Core>, Ns) {
    let mut out: Vec<Core> = vec![Core::default(); s.cpus];
    let mut longest = 0;
    for (i, o) in s.others.iter().enumerate() {
        let core = &mut out[o.cpu];
        core.threads
            .push(one(format!("o{i}"), o.priority, o.cost, o.arrival));
        if o.section {
            longest = longest.max(o.cost);
            core.blocking.push(Blocking {
                name: format!("o{i}"),
                longest: Fact::Known(o.cost),
            });
        }
    }
    (out, longest)
}

fn pool_thread(s: &System, handoff: Ns) -> Thread {
    let mut t = one(
        "pool".into(),
        s.priority,
        0,
        Arrival {
            period: 1,
            jitter: 0,
        },
    );
    t.callbacks = s
        .work
        .iter()
        .enumerate()
        .map(|(i, w)| Callback {
            name: format!("w{i}"),
            cost: Fact::Known(w.cost),
            best: None,
            releases: vec![Release::Every(Fact::Known(w.arrival))],
            rank: 0,
            tail: handoff,
        })
        .collect();
    t
}

/// What the attack is given to leave out.
#[derive(Clone, Copy)]
enum Leave {
    Nothing,
    /// Every CPU's interference but the least busy one's.
    OtherCpus,
    /// The sections and the wake-ups they block.
    Wakes,
    Take,
    Look,
    Release,
    Enter,
}

/// Bounds checked, the largest overshoot, and responses within 25% of their
/// bound.
fn attack(seeds: std::ops::Range<u64>, leave: Leave) -> (usize, Ns, usize) {
    let (mut checked, mut over, mut close) = (0, 0, 0);
    for seed in seeds {
        let mut r = Random::new(seed);
        let s = random_system(&mut r);
        let (mut cpus, longest) = cores(&s);
        let mut handoff = s.take + s.look + s.release + s.enter;
        let mut wake = longest;
        match leave {
            Leave::Nothing => {}
            Leave::OtherCpus => {
                let busy = |c: &Core| -> Ns {
                    let mine = c.threads.iter().filter(|t| t.priority >= POOL);
                    mine.map(|t| match &t.callbacks[0].cost {
                        Fact::Known(c) => *c,
                        Fact::Missing(_) => 0,
                    })
                    .sum()
                };
                let least = (0..cpus.len()).min_by_key(|&i| busy(&cpus[i])).unwrap();
                cpus = vec![cpus.swap_remove(least)];
            }
            Leave::Wakes => {
                wake = 0;
                for c in &mut cpus {
                    c.blocking.clear();
                }
            }
            Leave::Take => handoff -= s.take,
            Leave::Look => handoff -= s.look,
            Leave::Release => handoff -= s.release,
            Leave::Enter => handoff -= s.enter,
        }
        let core = serialized(&pool_thread(&s, handoff), &cpus, Fact::Known(wake));
        let analysis = analyse(&[core]);
        let bounds: Vec<Ns> = analysis.verdicts[0][..s.work.len()]
            .iter()
            .filter_map(|v| match v.outcome {
                Outcome::Bounded(b) => Some(b),
                _ => None,
            })
            .collect();
        if bounds.len() < s.work.len() {
            continue;
        }
        for dense in [true, false] {
            let seen = simulate(&s, dense, 12_000, &mut r);
            for (&got, &bound) in seen.longest.iter().zip(&bounds) {
                checked += 1;
                over = over.max(got.saturating_sub(bound));
                close += usize::from(got * 4 >= bound * 3);
            }
        }
    }
    (checked, over, close)
}

#[test]
fn no_response_of_a_pool_on_several_cpus_passes_its_bound() {
    let (checked, over, close) = attack(1..1500, Leave::Nothing);
    assert_eq!(over, 0, "a response passed its bound by {over}");
    assert!(checked > 3000, "only {checked} bounds were checked");
    // The bound gives the pool no credit for its CPUs, so it is far from
    // most responses; some must still come near, or the attack is too weak
    // to mean anything.
    assert!(
        close * 50 > checked,
        "only {close} of {checked} came within 25%"
    );
}

/// Each term, left out, is noticed.
#[test]
fn the_attack_notices_each_term_left_out() {
    for (what, leave) in [
        ("the other CPUs' interference", Leave::OtherCpus),
        ("the sections at wake-ups", Leave::Wakes),
        ("the take", Leave::Take),
        ("the look", Leave::Look),
        ("the release", Leave::Release),
        ("the return to waiting", Leave::Enter),
    ] {
        let (_, over, _) = attack(1..1500, leave);
        assert!(over > 0, "leaving out {what} went unnoticed");
    }
}

/// How pessimistic the bound is on an Autoware-like pool (#35): 8 groups on 4
/// CPUs, each callback 5 ms every 100 ms, and on each CPU a more urgent
/// thread every 10 ms. One unit is 10 us. Prints, for the PR, the bound
/// against the worst response the simulator finds, for several costs of the
/// more urgent threads.
#[test]
#[ignore]
fn pessimism_on_an_autoware_like_pool() {
    let us = |x: Ns| x / 10;
    for hp in [2_000, 1_000, 500, 0] {
        let s = |placement, jitter| System {
            cpus: 4,
            others: (0..4)
                .filter(|_| hp > 0)
                .map(|cpu| Other {
                    cpu,
                    priority: 20,
                    section: false,
                    cost: us(hp),
                    arrival: Arrival {
                        period: us(10_000),
                        jitter: 0,
                    },
                    after: None,
                    also: Vec::new(),
                    setup: 0,
                })
                .collect(),
            priority: POOL,
            workers: 4,
            placement,
            work: (0..8)
                .map(|g| Work {
                    group: g,
                    cost: us(5_000),
                    arrival: Arrival {
                        period: us(100_000),
                        jitter,
                    },
                    after: None,
                })
                .collect(),
            take: us(40),
            look: us(40),
            release: us(20),
            enter: us(40),
        };
        let base = s(Placement::Pinned(vec![0, 1, 2, 3]), 0);
        let (cpus, longest) = cores(&base);
        let handoff = base.take + base.look + base.release + base.enter;
        let core = serialized(&pool_thread(&base, handoff), &cpus, Fact::Known(longest));
        let bound = match analyse(&[core]).verdicts[0][0].outcome {
            Outcome::Bounded(b) => format!("{} ms", b as f64 / 100.0),
            ref o => format!("{o:?}"),
        };
        let mut worst = 0;
        let mut by: Vec<String> = Vec::new();
        for placement in [
            Placement::Pinned(vec![0, 1, 2, 3]),
            Placement::Pinned(vec![0, 0, 0, 0]),
            Placement::Free { lag: 0 },
            Placement::Free { lag: us(5_000) },
        ] {
            let mut here = 0;
            for jitter in [0, us(50_000)] {
                for seed in 1..10 {
                    for dense in [true, false] {
                        let seen = simulate(
                            &s(placement.clone(), jitter),
                            dense,
                            us(1_000_000),
                            &mut Random::new(seed),
                        );
                        here = here.max(*seen.longest.iter().max().unwrap());
                    }
                }
            }
            worst = worst.max(here);
            by.push(format!("{placement:?} {} ms", here as f64 / 100.0));
        }
        eprintln!(
            "PESSIMISM more urgent {hp} us per 10 ms on each CPU: bound {bound}, worst seen {} ms ({})",
            worst as f64 / 100.0,
            by.join(", ")
        );
    }
}
