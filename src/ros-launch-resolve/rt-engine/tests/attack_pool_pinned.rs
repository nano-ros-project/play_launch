//! A pool whose workers are each pinned alone to a CPU of its set (#522)
//! against [`pool::pinned`]: no simulated response may pass the bound, the
//! bound credits the CPUs on some systems, and leaving out any of its terms
//! is noticed.

use ros_launch_rt_engine::{
    Arrival, Blocking, Callback, Core, Dispatch, Fact, Ns, Outcome, Release, Thread, analyse,
    pool::{pinned, pinned_all, serialized},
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

/// Worker `i` alone on CPU `i`. Half the systems carry little but the pool,
/// where the credit shows; the others put more urgent threads and sections
/// on the CPUs.
fn random_system(r: &mut Random) -> System {
    match r.below(4) {
        0 => return relay(r),
        1 => return carried(r),
        _ => {}
    }
    let cpus = 2 + r.below(3) as usize;
    let workers = if r.below(2) == 0 {
        cpus
    } else {
        1 + r.below(cpus as u64) as usize
    };
    let quiet = r.below(2) == 0;
    let mut others = Vec::new();
    for cpu in 0..cpus {
        for _ in 0..if quiet { r.below(2) } else { r.below(3) } {
            let priority = [5, 10, 15, 20][r.below(4) as usize];
            let a = arrival(r);
            others.push(Other {
                cpu,
                priority,
                section: priority < POOL && r.below(2) == 0,
                cost: 1 + r.below(a.period / if quiet { 20 } else { 8 }),
                arrival: a,
                after: None,
                also: Vec::new(),
                setup: 0,
            });
        }
    }
    // Often a CPU that a more urgent thread keeps busy for long: its worker
    // may hold the executor's lock while the others are free.
    for cpu in 0..cpus {
        if quiet || r.below(2) == 0 {
            continue;
        }
        let period = [1000, 2000, 3000][r.below(3) as usize];
        others.push(Other {
            cpu,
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
    let work = (0..2 + r.below(5))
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
    let step = |r: &mut Random| 1 + r.below(if quiet { 5 } else { 30 });
    System {
        cpus,
        others,
        priority: POOL,
        workers,
        placement: Placement::Pinned((0..workers).collect()),
        work,
        take: step(r),
        look: step(r),
        release: step(r),
        enter: step(r),
    }
}

/// Two CPUs, each kept busy for long by a more urgent thread, and short
/// callbacks of different groups: the executor's lock passes from a worker
/// held up on one CPU to a worker held up on the other, so a callback can wait
/// for both CPUs' work while it is ready.
fn relay(r: &mut Random) -> System {
    let hog = |cpu, r: &mut Random| {
        let period = [1500, 2000][r.below(2) as usize];
        Other {
            cpu,
            priority: 20,
            section: false,
            cost: period / 3 + r.below(period / 6),
            arrival: Arrival {
                period,
                jitter: r.below(period),
            },
            after: None,
            also: Vec::new(),
            setup: 0,
        }
    };
    let others = vec![hog(0, r), hog(1, r)];
    let work = (0..2 + r.below(3))
        .map(|g| {
            let period = [400, 600, 800][r.below(3) as usize];
            Work {
                group: g as usize,
                cost: 1 + r.below(30),
                arrival: Arrival {
                    period,
                    jitter: r.below(period),
                },
                after: None,
            }
        })
        .collect();
    let step = |r: &mut Random| 1 + r.below(3);
    System {
        cpus: 2,
        others,
        priority: POOL,
        workers: 2,
        placement: Placement::Pinned(vec![0, 1]),
        work,
        take: step(r),
        look: step(r),
        release: step(r),
        enter: step(r),
    }
}

/// Every worker kept busy by long callbacks of other groups, released
/// without jitter: a run started just before a callback's release still
/// holds a worker in its window, and the long callback's next run comes in
/// it too.
fn carried(r: &mut Random) -> System {
    let workers = 2 + r.below(2) as usize;
    let mut work: Vec<Work> = (0..workers + 1)
        .map(|g| {
            let period = [500, 700, 900][r.below(3) as usize];
            Work {
                group: g,
                cost: period / 3 + r.below(period / 4),
                arrival: Arrival { period, jitter: 0 },
                after: None,
            }
        })
        .collect();
    work.push(Work {
        group: workers + 1,
        cost: 1 + r.below(20),
        arrival: Arrival {
            period: [1100, 1700][r.below(2) as usize],
            jitter: 0,
        },
        after: None,
    });
    let step = |r: &mut Random| 1 + r.below(3);
    System {
        cpus: workers,
        others: Vec::new(),
        priority: POOL,
        workers,
        placement: Placement::Pinned((0..workers).collect()),
        work,
        take: step(r),
        look: step(r),
        release: step(r),
        enter: step(r),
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

fn bound_of(v: Vec<Option<ros_launch_rt_engine::Verdict>>) -> Vec<Option<Ns>> {
    v.into_iter()
        .map(|v| match v?.outcome {
            Outcome::Bounded(b) => Some(b),
            _ => None,
        })
        .collect()
}

/// What the attack is given to leave out of [`pinned`].
#[derive(Clone, Copy, PartialEq)]
enum Leave {
    Nothing,
    /// The other runs spread over twice the workers.
    Workers,
    /// Every CPU's interference but the busiest one's: the CPU `k` runs on,
    /// not the one the lock's holder waits on.
    OtherCpus,
    /// `k`'s group counted as if each callback were a group of its own.
    Group,
    /// The runs started before `k`'s window.
    Carry,
    /// The hand-off of each other run, which the lock serialises.
    Handoff,
}

/// Bounds checked, the largest overshoot, and bounds below the serialised
/// one.
fn attack(seeds: std::ops::Range<u64>, leave: Leave) -> (usize, Ns, usize) {
    let (mut checked, mut over, mut credited) = (0, 0, 0);
    for seed in seeds {
        let mut r = Random::new(seed);
        let s = random_system(&mut r);
        let (mut cpus, longest) = cores(&s);
        let handoff = s.take + s.look + s.release + s.enter;
        let pool = pool_thread(&s, handoff);
        let n = s.work.len();
        let ser = analyse(&[serialized(&pool, &cpus, Fact::Known(longest))]);
        let serial: Vec<Option<Ns>> = ser.verdicts[0][..n]
            .iter()
            .map(|v| match v.outcome {
                Outcome::Bounded(b) => Some(b),
                _ => None,
            })
            .collect();
        let mut groups: Vec<usize> = s.work.iter().map(|w| w.group).collect();
        let mut m = s.workers;
        match leave {
            Leave::Nothing | Leave::Handoff | Leave::Carry => {}
            Leave::Workers => m *= 2,
            Leave::OtherCpus => {
                let busy = |c: &Core| -> Ns {
                    c.threads
                        .iter()
                        .filter(|t| t.priority >= POOL)
                        .map(|t| match &t.callbacks[0].cost {
                            Fact::Known(c) => *c,
                            Fact::Missing(_) => 0,
                        })
                        .sum()
                };
                let most = (0..cpus.len()).max_by_key(|&i| busy(&cpus[i])).unwrap();
                cpus = vec![cpus.swap_remove(most)];
            }
            Leave::Group => groups = (0..n).collect(),
        }
        let bounds: Vec<Ns> = match leave {
            Leave::Carry | Leave::Handoff => {
                let carry = vec![Some(0); n];
                let carry = if leave == Leave::Carry {
                    carry
                } else {
                    bound_of(pinned_all(
                        &pool,
                        &groups,
                        m,
                        &cpus,
                        Fact::Known(longest),
                        50,
                    ))
                };
                if carry.iter().any(Option::is_none) {
                    continue;
                }
                (0..n)
                    .filter_map(|k| {
                        let mut core =
                            pinned(&pool, k, &groups, m, &cpus, Fact::Known(longest), &carry)?;
                        if leave == Leave::Handoff {
                            for l in core.loads.iter_mut().filter(|l| l.name.contains("workers")) {
                                if let Fact::Known((c, _)) = &mut l.work {
                                    *c -= handoff;
                                }
                            }
                        }
                        match analyse(&[core]).verdicts[0][0].outcome {
                            Outcome::Bounded(b) => Some(b),
                            _ => None,
                        }
                    })
                    .collect()
            }
            _ => bound_of(pinned_all(
                &pool,
                &groups,
                m,
                &cpus,
                Fact::Known(longest),
                50,
            ))
            .into_iter()
            .flatten()
            .collect(),
        };
        if bounds.len() < n {
            continue;
        }
        for (b, c) in bounds.iter().zip(&serial) {
            credited += usize::from(c.is_none_or(|c| *b < c));
        }
        for dense in [true, false] {
            let seen = simulate(&s, dense, 12_000, &mut r);
            for (&got, &bound) in seen.longest.iter().zip(&bounds) {
                checked += 1;
                over = over.max(got.saturating_sub(bound));
            }
        }
    }
    (checked, over, credited)
}

#[test]
fn no_response_of_a_pinned_pool_passes_its_bound() {
    let (checked, over, credited) = attack(1..1500, Leave::Nothing);
    eprintln!("checked {checked} credited {credited}");
    assert_eq!(over, 0, "a response passed its bound by {over}");
    assert!(checked > 3000, "only {checked} bounds were checked");
    assert!(credited > 300, "only {credited} bounds credit the CPUs");
}

/// Each term, left out, is noticed, but one: the runs carried into a
/// window. No system here shows a run released before a callback's window
/// still holding a worker past what the bound counts, so leaving the carry
/// out is not noticed (`Leave::Carry` stays, to say so). It is kept on the
/// argument of global analysis (Bertogna and Cirinei): a run released before
/// the window, delayed by others, can still run in it.
#[test]
fn the_carry_is_kept_though_no_system_here_needs_it() {
    let (checked, over, _) = attack(1..1500, Leave::Carry);
    assert!(checked > 3000);
    assert_eq!(
        over, 0,
        "a system needs the carry now: move it into the list below"
    );
}

#[test]
fn the_attack_notices_each_pinned_term_left_out() {
    for (what, leave) in [
        ("twice the workers", Leave::Workers),
        ("the other CPUs' interference", Leave::OtherCpus),
        ("the group's siblings in full", Leave::Group),
        ("each run's hand-off", Leave::Handoff),
    ] {
        let (_, over, _) = attack(1..1500, leave);
        eprintln!("{what}: over {over}");
        assert!(over > 0, "leaving out {what} was not noticed");
    }
}
