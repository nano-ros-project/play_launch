//! Attack the global fixed-priority analysis (#0129) with a simulation of
//! global scheduling: at each instant the most urgent threads with work run,
//! one per CPU. No response the simulation produces may pass its bound. The
//! same for reservations by earliest deadline, with interrupts (#314).

use ros_launch_rt_engine::{
    Arrival, Fact, Load, Ns, Outcome,
    cluster::{
        IrqSource, LevelTask, Reservation, Task, global_edf, global_fp, global_fp_lag_irq,
        hand_over,
    },
    simulate::Random,
};
use std::collections::VecDeque;

fn random_set(r: &mut Random) -> (u32, Vec<Task>) {
    let cpus = 2 + r.below(2) as u32;
    let tasks = (0..2 + r.below(5))
        .map(|i| {
            let period = 10 + r.below(90);
            Task {
                name: format!("t{i}"),
                // Few levels, so that equal priorities are common.
                priority: r.below(4) as i32,
                cost: Fact::Known(1 + r.below(period / 2)),
                arrival: Fact::Known(Arrival {
                    period,
                    jitter: if r.below(2) == 0 {
                        0
                    } else {
                        r.below(period / 3)
                    },
                }),
                section: None,
            }
        })
        .collect();
    (cpus, tasks)
}

/// The longest response of each thread over `length` time units. Releases are
/// as early as the arrivals allow (`dense`: the first as late as its jitter
/// lets it, the rest on time) or random within them. Ties at one priority go
/// to `prefer`'s order, so that each run tries another.
fn simulate(cpus: u32, tasks: &[Task], dense: bool, length: Ns, r: &mut Random) -> Vec<Ns> {
    let params: Vec<(Ns, Arrival)> = tasks
        .iter()
        .map(|t| match (&t.cost, &t.arrival) {
            (Fact::Known(c), Fact::Known(a)) => (*c, *a),
            _ => unreachable!(),
        })
        .collect();
    let mut releases: Vec<VecDeque<Ns>> = params
        .iter()
        .map(|(_, a)| {
            let mut out = VecDeque::new();
            let mut nominal = if dense { 0 } else { r.below(a.period) };
            let mut last = 0;
            while nominal < length {
                let late = match (dense, nominal) {
                    (true, 0) => a.jitter,
                    (true, _) if nominal >= a.jitter => 0,
                    (true, _) => a.jitter - nominal,
                    (false, _) => r.below(a.jitter + 1),
                };
                last = Ns::max(last, nominal + late);
                out.push_back(last);
                nominal += a.period;
                if !dense && r.below(4) == 0 {
                    nominal += r.below(a.period);
                }
            }
            out
        })
        .collect();
    let prefer: Vec<u64> = (0..tasks.len()).map(|_| r.below(1000)).collect();
    // Jobs released and not done: (release, left).
    let mut queue: Vec<VecDeque<(Ns, Ns)>> = vec![VecDeque::new(); tasks.len()];
    let mut longest = vec![0; tasks.len()];
    for now in 0..length * 2 {
        for (i, rel) in releases.iter_mut().enumerate() {
            while rel.front().is_some_and(|&at| at <= now) {
                let at = rel.pop_front().unwrap();
                queue[i].push_back((at, params[i].0));
            }
        }
        let mut ready: Vec<usize> = (0..tasks.len()).filter(|&i| !queue[i].is_empty()).collect();
        ready.sort_by_key(|&i| (std::cmp::Reverse(tasks[i].priority), prefer[i]));
        for &i in ready.iter().take(cpus as usize) {
            let job = queue[i].front_mut().unwrap();
            job.1 -= 1;
            if job.1 == 0 {
                let (at, _) = queue[i].pop_front().unwrap();
                longest[i] = longest[i].max(now + 1 - at);
            }
        }
        if now >= length && queue.iter().all(VecDeque::is_empty) {
            break;
        }
    }
    longest
}

/// #377: `c` is analysed as if its equals `d` and `e` end within their periods.
/// They cannot keep up, and `c` takes far longer than the 24 it had then. With
/// `d` and `e` gone it has a bound, and keeps it.
#[test]
fn an_equal_thread_without_a_bound_leaves_none_beside_it() {
    let task = |name: &str, priority, cost, period| Task {
        name: name.into(),
        priority,
        cost: Fact::Known(cost),
        arrival: Fact::Known(Arrival { period, jitter: 0 }),
        section: None,
    };
    let mut tasks = vec![
        task("a", 1, 13, 24),
        task("b", 1, 17, 23),
        task("c", 0, 1, 25),
        task("d", 0, 4, 7),
        task("e", 0, 8, 8),
    ];
    let of_c = |tasks: &[Task]| match global_fp(3, tasks)[2].outcome {
        Outcome::Bounded(r) => Some(r),
        _ => None,
    };
    let longest = |tasks: &[Task]| {
        let runs = (0..200).map(|s| simulate(3, tasks, s % 2 == 0, 2_000, &mut Random::new(s))[2]);
        runs.max().unwrap()
    };
    let seen = longest(&tasks);
    assert!(seen > 24, "{seen}: the case shows nothing");
    assert_eq!(of_c(&tasks), None);
    tasks.truncate(3);
    let (bound, seen) = (of_c(&tasks).unwrap(), longest(&tasks));
    assert!(seen <= bound, "{seen} past {bound}");
}

/// Bounds checked, and the largest overshoot.
fn attack(seeds: std::ops::Range<u64>, weaken: impl Fn(&[Task]) -> Vec<Task>) -> (usize, Ns) {
    let (mut checked, mut over) = (0, 0);
    for seed in seeds {
        let mut r = Random::new(seed);
        let (cpus, tasks) = random_set(&mut r);
        let verdicts = global_fp(cpus, &weaken(&tasks));
        let bounds: Vec<Option<Ns>> = verdicts
            .iter()
            .map(|v| match v.outcome {
                Outcome::Bounded(x) => Some(x),
                _ => None,
            })
            .collect();
        if bounds.iter().any(Option::is_none) {
            continue;
        }
        for dense in [true, false, false] {
            let seen = simulate(cpus, &tasks, dense, 4_000, &mut r);
            for (b, s) in bounds.iter().zip(seen) {
                checked += 1;
                over = over.max(s.saturating_sub(b.unwrap()));
            }
        }
    }
    (checked, over)
}

#[test]
fn no_simulated_global_response_exceeds_its_bound() {
    let (checked, over) = attack(1..400, |t| t.to_vec());
    assert_eq!(over, 0, "a response exceeded its bound by {over}");
    assert!(checked > 500, "only {checked} bounds were checked");
}

/// The attack must have power: analysing one CPU more than there is, or
/// leaving out the release jitter, must be noticed.
#[test]
fn the_global_attack_notices_a_term_left_out() {
    let (_, over) = attack(1..400, |t| {
        t.iter()
            .map(|t| Task {
                cost: match t.cost {
                    Fact::Known(c) => Fact::Known(c.div_ceil(2)),
                    ref m => m.clone(),
                },
                ..t.clone()
            })
            .collect()
    });
    assert!(over > 0, "halving every cost went unnoticed");
    let (_, over) = attack(1..400, |t| {
        t.iter()
            .map(|t| Task {
                arrival: match t.arrival {
                    Fact::Known(a) => Fact::Known(Arrival { jitter: 0, ..a }),
                    ref m => m.clone(),
                },
                ..t.clone()
            })
            .collect()
    });
    assert!(over > 0, "leaving out release jitter went unnoticed");
}

/// A partition of 1 to 3 CPUs, its reservations, the interrupts of each CPU,
/// and how late the kernel can start a run or give a budget.
#[derive(Clone)]
struct Partition {
    cpus: u32,
    set: Vec<Reservation>,
    interrupts: Load,
    late: Ns,
    /// What the middleware's thread spends on a message of each reservation
    /// that one releases, and that thread's priority.
    receive: Vec<Option<(Ns, u64)>>,
    /// Timers release the runs, and each executor ends a run with this much
    /// CPU time from reading the clock to its wait (#336). 0: none does.
    section: Ns,
}

fn random_partition(r: &mut Random) -> Partition {
    let cpus = 1 + r.below(3) as u32;
    let late = if r.below(2) == 0 { 0 } else { r.below(4) };
    let set: Vec<Reservation> = (0..1 + r.below(5))
        .map(|i| {
            let period = 20 + r.below(60);
            let deadline = if r.below(2) == 0 {
                period
            } else {
                period / 2 + r.below(period / 2)
            };
            let runtime = 1 + r.below(deadline * 3 / 4);
            // Half of them come exactly once a period, some use less than
            // their runtime, and some come early.
            let every = period + [0, 0, r.below(20)][r.below(3) as usize];
            Reservation {
                name: format!("r{i}"),
                runtime,
                deadline,
                period,
                cost: Fact::Known(if r.below(2) == 0 {
                    runtime
                } else {
                    1 + r.below(runtime)
                }),
                arrival: Fact::Known(Arrival {
                    period: every,
                    jitter: if r.below(2) == 0 {
                        0
                    } else {
                        r.below(every * 2)
                    },
                }),
                release_delay: late + [0, r.below(30)][r.below(2) as usize],
            }
        })
        .collect();
    let period = 15 + r.below(100);
    let cost = 1 + r.below(8);
    let interrupts = Load {
        name: "interrupts".into(),
        above: None,
        work: Fact::Known((
            cost,
            Arrival {
                period,
                jitter: if r.below(2) == 0 { 0 } else { period - cost },
            },
        )),
        also: vec![],
        after: None,
    };
    Partition {
        cpus,
        receive: vec![None; set.len()],
        section: 0,
        set,
        interrupts,
        late,
    }
}

/// A partition where messages release some of the reservations.
fn with_messages(r: &mut Random) -> Partition {
    let mut p = random_partition(r);
    for (s, receive) in p.set.iter_mut().zip(&mut p.receive) {
        s.release_delay = p.late;
        // Small enough that a hand-over below them ends.
        s.runtime = s.runtime.div_ceil(2);
        s.cost = Fact::Known(s.runtime);
        if r.below(3) > 0 {
            *receive = Some((1 + r.below(4), r.below(3)));
        }
    }
    p
}

/// `p` with each message's hand-over as its reservation's release delay, as
/// the analysis bounds it, or `None` where it does not. Messages that wait
/// are served closer together than they come, by up to that same wait, so
/// both are found together.
fn handed_over(p: &Partition) -> Option<Partition> {
    let reservations: Vec<Load> = p
        .set
        .iter()
        .map(|s| Load {
            name: s.name.clone(),
            above: None,
            work: Fact::Known((
                s.runtime,
                Arrival {
                    period: s.period,
                    jitter: s.period - s.runtime + p.late,
                },
            )),
            also: vec![],
            after: None,
        })
        .collect();
    let mut wait = 0;
    loop {
        let middleware: Vec<Load> = p
            .set
            .iter()
            .zip(&p.receive)
            .filter_map(|(s, receive)| {
                let Fact::Known(a) = s.arrival else {
                    unreachable!()
                };
                Some(Load {
                    name: s.name.clone(),
                    above: None,
                    work: Fact::Known((
                        (*receive)?.0,
                        Arrival {
                            jitter: a.jitter + wait,
                            ..a
                        },
                    )),
                    also: vec![],
                    after: None,
                })
            })
            .collect();
        let next = hand_over(
            p.cpus,
            std::slice::from_ref(&p.interrupts),
            &middleware,
            &reservations,
            p.late,
        )
        .ok()?;
        if next == wait {
            break;
        }
        if next > 1_000 {
            return None;
        }
        wait = next;
    }
    let mut out = p.clone();
    for (s, receive) in out.set.iter_mut().zip(&p.receive) {
        if receive.is_some() {
            s.release_delay += wait;
        }
    }
    Some(out)
}

/// When things of this arrival come, from `start` on. `dense`: the first as
/// late as its jitter allows, so that the next ones bunch up behind it.
fn arrivals(a: Arrival, start: Ns, dense: bool, length: Ns, r: &mut Random) -> VecDeque<Ns> {
    let mut nominal = if dense {
        start
    } else {
        start + r.below(a.period)
    };
    let mut out: Vec<Ns> = Vec::new();
    while nominal < length {
        out.push(if dense {
            nominal.max(start + a.jitter)
        } else {
            nominal + r.below(a.jitter + 1)
        });
        nominal += a.period;
        if !dense && r.below(4) == 0 {
            nominal += r.below(a.period);
        }
    }
    out.sort_unstable();
    out.into()
}

/// A reservation as the kernel keeps it (`kernel/sched/deadline.c`).
#[derive(Clone, Default)]
struct Kernel {
    /// Budget left, its deadline, and the start of its period.
    left: Ns,
    deadline: Ns,
    start: Ns,
    /// Started once, so that the fields above mean something.
    used: bool,
    /// The thread is runnable, or waits for its next budget.
    awake: bool,
    /// When the next budget comes.
    refill: Option<Ns>,
}

/// The longest response of each reservation over `length`, timed from what
/// releases it, by earliest deadline on the partition's CPUs with interrupts
/// above it on each.
///
/// A run keeps its CPU while it is among the chosen, so one that an interrupt
/// stops waits there though another CPU is idle; a run that starts takes an
/// interrupted CPU first.
fn simulate_reservations(p: &Partition, dense: bool, length: Ns, r: &mut Random) -> Vec<Ns> {
    let (cpus, set) = (p.cpus as usize, &p.set);
    let known = |s: &Reservation| match (&s.cost, &s.arrival) {
        (Fact::Known(c), Fact::Known(a)) => (*c, *a),
        _ => unreachable!(),
    };
    let Fact::Known((cost, a)) = p.interrupts.work else {
        unreachable!()
    };
    let start = 200;
    let mut comes: Vec<VecDeque<Ns>> = (0..cpus)
        .map(|_| arrivals(a, start - a.jitter, dense, length, r))
        .collect();
    // (arrival, release) of each reservation's runs to come, in order.
    let mut runs: Vec<VecDeque<(Ns, Ns)>> = set
        .iter()
        .map(|s| {
            let (_, a) = known(s);
            let mut last = 0;
            arrivals(a, start - a.jitter, dense, length, r)
                .into_iter()
                .enumerate()
                .map(|(n, at)| {
                    let delay = match (dense, n) {
                        (true, 0) => s.release_delay,
                        (true, _) => 0,
                        _ => r.below(s.release_delay + 1),
                    };
                    last = Ns::max(last, at + delay);
                    (at, last)
                })
                .collect()
        })
        .collect();
    // (start, handling left) of each message on its way through the
    // middleware's thread. Its run is released when that has ended.
    let mut messages: Vec<VecDeque<(Ns, Ns)>> = vec![VecDeque::new(); set.len()];
    for ((runs, messages), receive) in runs.iter_mut().zip(&mut messages).zip(&p.receive) {
        if let Some((cost, _)) = receive {
            for run in runs {
                let delay = if dense { p.late } else { r.below(p.late + 1) };
                messages.push_back((run.0 + delay, *cost));
                run.1 = Ns::MAX;
            }
        }
    }
    // When each thread read the clock for its next timer.
    let mut read: Vec<Option<Ns>> = vec![None; set.len()];
    let mut kernel = vec![Kernel::default(); set.len()];
    let mut todo: Vec<Ns> = vec![0; set.len()];
    // Of each CPU: interrupt time left, and which run it holds.
    let mut busy = vec![0; cpus];
    let mut holds: Vec<Option<usize>> = vec![None; cpus];
    let mut longest = vec![0; set.len()];
    for now in 0..length {
        for (c, comes) in comes.iter_mut().enumerate() {
            while comes.front().is_some_and(|&at| at <= now) {
                comes.pop_front();
                busy[c] += cost;
            }
        }
        for (i, s) in set.iter().enumerate() {
            let k = &mut kernel[i];
            let refill_late = if dense { p.late } else { r.below(p.late + 1) };
            // The timer of a spent budget. A thread that sleeps gets its new
            // budget when it wakes.
            if k.refill.is_some_and(|at| at <= now) {
                k.refill = None;
                if k.awake {
                    k.start += s.period;
                    k.deadline += s.period;
                    k.left = s.runtime;
                    if k.deadline <= now {
                        k.start = now;
                        k.deadline = now + s.deadline;
                    }
                }
            }
            // The thread wakes for its next run.
            if !k.awake && runs[i].front().is_some_and(|&(_, at)| at <= now) {
                k.awake = true;
                todo[i] = match r.below(3) {
                    0 if !dense => 1 + r.below(known(s).0),
                    _ => known(s).0,
                };
                let next = k.start + s.period;
                if k.refill.is_some() {
                    // Still waiting for the budget.
                } else if !k.used || now >= next {
                    *k = Kernel {
                        left: s.runtime,
                        deadline: now + s.deadline,
                        start: now,
                        used: true,
                        awake: true,
                        refill: None,
                    };
                } else if now >= k.deadline {
                    // Past a deadline shorter than the period: wait for the
                    // period to end.
                    k.left = 0;
                } else if k.left * s.deadline > s.runtime * (k.deadline - now) {
                    // What is left is too dense for the time left.
                    if s.deadline == s.period {
                        k.left = s.runtime;
                        k.deadline = now + s.deadline;
                        k.start = now;
                    } else {
                        k.left = s.runtime * (k.deadline - now) / s.deadline;
                    }
                }
            }
            if k.awake && k.left == 0 && k.refill.is_none() {
                let next = k.start + s.period;
                k.refill = Some(next.max(now) + refill_late);
                if k.refill == Some(now) {
                    k.refill = None;
                    k.start += s.period;
                    k.deadline += s.period;
                    k.left = s.runtime;
                }
            }
        }
        let mut chosen: Vec<usize> = (0..set.len())
            .filter(|&i| kernel[i].awake && kernel[i].left > 0 && kernel[i].refill.is_none())
            .collect();
        chosen.sort_by_key(|&i| kernel[i].deadline);
        chosen.truncate(cpus);
        for h in &mut holds {
            if h.is_some_and(|i| !chosen.contains(&i)) {
                *h = None;
            }
        }
        for i in chosen {
            if !holds.contains(&Some(i)) {
                let free = (0..cpus)
                    .filter(|&c| holds[c].is_none())
                    .max_by_key(|&c| busy[c])
                    .unwrap();
                holds[free] = Some(i);
            }
        }
        // The receiving threads take what the reservations leave, an
        // interrupted CPU first.
        let mut receiving: Vec<usize> = (0..set.len())
            .filter(|&i| messages[i].front().is_some_and(|&(at, _)| at <= now))
            .collect();
        receiving.sort_by_key(|&i| std::cmp::Reverse(p.receive[i].map(|(_, rank)| rank)));
        let mut free: Vec<usize> = (0..cpus).filter(|&c| holds[c].is_none()).collect();
        free.sort_by_key(|&c| std::cmp::Reverse(busy[c]));
        for (i, c) in receiving.into_iter().zip(free) {
            if busy[c] > 0 {
                continue;
            }
            let message = messages[i].front_mut().unwrap();
            message.1 -= 1;
            if message.1 == 0 {
                messages[i].pop_front();
                let delay = if dense { p.late } else { r.below(p.late + 1) };
                let run = runs[i].iter_mut().find(|run| run.1 == Ns::MAX).unwrap();
                run.1 = now + 1 + delay;
            }
        }
        for c in 0..cpus {
            if busy[c] > 0 {
                busy[c] -= 1;
            } else if let Some(i) = holds[c] {
                if p.section > 0 && todo[i] <= p.section && read[i].is_none() {
                    read[i] = Some(now);
                }
                kernel[i].left -= 1;
                todo[i] -= 1;
                if todo[i] == 0 {
                    let (at, _) = runs[i].pop_front().unwrap();
                    longest[i] = longest[i].max(now + 1 - at);
                    // A timer not due as the clock was read is waited for by
                    // the time left then.
                    if let (Some(read), Some(next)) = (read[i].take(), runs[i].front_mut())
                        && next.1 > read
                    {
                        next.1 += now + 1 - read;
                    }
                    // The next run may wait already: the thread goes on.
                    if runs[i].front().is_some_and(|&(_, at)| at <= now + 1) {
                        todo[i] = known(&set[i]).0;
                    } else {
                        kernel[i].awake = false;
                        holds[c] = None;
                    }
                }
            }
        }
    }
    // One that never ended counts for as long as it has waited.
    for (seen, runs) in longest.iter_mut().zip(&runs) {
        if let Some((at, _)) = runs.front() {
            *seen = (*seen).max(length.saturating_sub(*at));
        }
    }
    longest
}

/// Bounds checked for each number of CPUs, the largest overshoot, and how
/// many responses came within a tenth of their bound. `told` is what the
/// analysis is told of the partition.
fn attack_reservations(
    seeds: std::ops::Range<u64>,
    random: impl Fn(&mut Random) -> Partition,
    told: impl Fn(&Partition) -> Option<Partition>,
) -> ([usize; 4], Ns, usize) {
    let (mut checked, mut over, mut near) = ([0; 4], 0, 0);
    for seed in seeds {
        let mut r = Random::new(seed);
        let p = random(&mut r);
        let Some(t) = told(&p) else {
            continue;
        };
        let verdicts = global_edf(t.cpus, &t.set, &[t.interrupts], t.late);
        if !matches!(verdicts[0].outcome, Outcome::Bounded(_)) {
            continue;
        }
        for dense in [true, false, false] {
            let seen = simulate_reservations(&p, dense, 4_000, &mut r);
            for (v, s) in verdicts.iter().zip(seen) {
                let Outcome::Bounded(b) = v.outcome else {
                    panic!("{v:?}")
                };
                checked[p.cpus as usize] += 1;
                over = over.max(s.saturating_sub(b));
                near += usize::from(s * 10 >= b * 9);
            }
        }
    }
    (checked, over, near)
}

/// Reservations with interrupts above them on every CPU (#314), whose runs
/// come early, late and closer together than the period (#263).
#[test]
fn no_simulated_reservation_ends_after_its_bound() {
    let (checked, over, near) =
        attack_reservations(1..8_000, random_partition, |p| Some(p.clone()));
    assert_eq!(over, 0, "a response exceeded its bound by {over}");
    assert!(
        checked[1..].iter().all(|&n| n > 300),
        "bounds checked on 1, 2 and 3 CPUs: {:?}",
        &checked[1..]
    );
    assert!(near > 20, "only {near} responses came near their bound");
}

/// The attack must have power: each fact, left out, must be noticed.
#[test]
fn the_attack_on_reservations_notices_every_term_left_out() {
    type Weaken = fn(&mut Partition);
    let weaken: [(&str, Weaken); 5] = [
        ("the interrupts", |p| {
            if let Fact::Known((c, _)) = &mut p.interrupts.work {
                *c = 0;
            }
        }),
        ("the interrupts' jitter", |p| {
            if let Fact::Known((_, a)) = &mut p.interrupts.work {
                a.jitter = 0;
            }
        }),
        ("the runs' jitter", |p| {
            for s in &mut p.set {
                if let Fact::Known(a) = &mut s.arrival {
                    a.jitter = 0;
                }
            }
        }),
        ("the delay of a release", |p| {
            for s in &mut p.set {
                s.release_delay = 0;
            }
        }),
        ("a late budget", |p| p.late = 0),
    ];
    for (what, f) in weaken {
        // Some take many systems to show: stop at the first that does.
        let noticed = (0..8_000).step_by(500).any(|from| {
            let (_, over, _) = attack_reservations(from + 1..from + 501, random_partition, |p| {
                let mut p = p.clone();
                f(&mut p);
                Some(p)
            });
            over > 0
        });
        assert!(noticed, "leaving out {what} went unnoticed");
    }
}

/// #263: messages release some of the reservations, through a middleware
/// thread below all of them.
#[test]
fn no_message_for_a_reservation_ends_after_its_bound() {
    let (checked, over, _) = attack_reservations(1..8_000, with_messages, handed_over);
    assert_eq!(over, 0, "a response exceeded its bound by {over}");
    assert!(
        checked[1..].iter().all(|&n| n > 300),
        "bounds checked on 1, 2 and 3 CPUs: {:?}",
        &checked[1..]
    );
}

/// The receiving thread's wait, or a part of it, left out must be noticed.
#[test]
fn the_attack_on_messages_notices_every_part_of_the_wait_left_out() {
    type Weaken = fn(&mut Partition);
    let weaken: [(&str, Weaken); 3] = [
        ("the whole wait", |_| {}),
        ("the reservations above it", |p| {
            // As if they took nothing: only their own analysis keeps them.
            for s in &mut p.set {
                s.runtime = 1;
                s.cost = Fact::Known(1);
            }
        }),
        ("the handling of the messages", |p| {
            for m in p.receive.iter_mut().flatten() {
                m.0 = 0;
            }
        }),
    ];
    for (n, (what, f)) in weaken.into_iter().enumerate() {
        let noticed = (0..8_000).step_by(500).any(|from| {
            let (_, over, _) = attack_reservations(from + 1..from + 501, with_messages, |p| {
                if n == 0 {
                    return Some(p.clone());
                }
                let mut less = p.clone();
                f(&mut less);
                let waits = handed_over(&less)?;
                let mut out = p.clone();
                for (s, w) in out.set.iter_mut().zip(waits.set) {
                    s.release_delay = w.release_delay;
                }
                Some(out)
            });
            over > 0
        });
        assert!(noticed, "leaving out {what} went unnoticed");
    }
}

/// Timers release the runs (#336): the executor reads the clock near the end of
/// one and sets the next late by what stops it before it waits, a spent budget
/// included.
fn with_timers(r: &mut Random) -> Partition {
    let mut p = random_partition(r);
    p.section = 1 + r.below(3);
    for s in &mut p.set {
        s.release_delay = p.late;
        // Some timers leave more than a reservation's deadline between runs.
        if let (Fact::Known(a), 0) = (&mut s.arrival, r.below(2)) {
            a.period += s.deadline + 2 * p.late + a.jitter;
        }
        // The section is part of a run.
        s.runtime = s.runtime.max(p.section);
        s.cost = Fact::Known(s.runtime);
    }
    p
}

#[test]
fn no_reservation_that_sets_its_timer_late_ends_after_its_bound() {
    let told = |p: &Partition| {
        let mut p = p.clone();
        for s in &mut p.set {
            s.release_delay += s.set_late(Some(p.section), p.late).unwrap();
        }
        Some(p)
    };
    let (checked, over, near) = attack_reservations(1..8_000, with_timers, told);
    eprintln!("{checked:?} checked, over by {over}, {near} near");
    assert_eq!(over, 0, "a response exceeded its bound by {over}");
    assert!(checked[1..].iter().all(|&n| n > 300), "{checked:?}");
    // The timer taken as always set on time.
    let (_, over, _) = attack_reservations(1..8_000, with_timers, |p| Some(p.clone()));
    assert!(over > 0, "leaving it out went unnoticed");
    // A spent budget inside the section left out.
    let own = |p: &Partition| {
        let mut p = p.clone();
        for s in &mut p.set {
            s.release_delay += s.deadline + p.late;
        }
        Some(p)
    };
    let (_, over, _) = attack_reservations(1..8_000, with_timers, own);
    eprintln!("a deadline alone: over by {over}");
}

/// A cluster as ros-contract's format 12 states it (#653): levels, a
/// dispatch lag and interrupt sources.
struct Lagged {
    cpus: u32,
    tasks: Vec<LevelTask>,
    lag: Ns,
    irq: Vec<IrqSource>,
}

fn random_lagged(r: &mut Random) -> Lagged {
    let cpus = 2 + r.below(2) as u32;
    let tasks = (0..2 + r.below(4))
        .map(|_| {
            let period = 20 + r.below(80);
            LevelTask {
                level: r.below(4) as u32,
                cost: 1 + r.below(period / 4),
                period,
                jitter: if r.below(2) == 0 {
                    0
                } else {
                    r.below(period / 4)
                },
            }
        })
        .collect();
    let irq = (0..r.below(3))
        .map(|i| {
            let cost = 1 + r.below(2);
            IrqSource {
                name: format!("irq{i}"),
                cost,
                period: 15 + r.below(40),
                jitter: 0,
                response: cost,
            }
        })
        .collect();
    Lagged {
        cpus,
        tasks,
        lag: 1 + r.below(2),
        irq,
    }
}

/// How the simulated dispatcher lags (#653): it sees each release, and each
/// completion's free CPU, up to `per_event` late (`dense`: always that
/// late). A released job waits for the dispatcher to see it, and a CPU a job
/// left stays idle until then. `stall`: once, the first release of the most
/// urgent level is seen that late instead, #407's rare case.
#[derive(Clone, Copy)]
struct Dispatch {
    per_event: Ns,
    stall: Option<Ns>,
}

/// The longest response of each thread over `length`, under global fixed
/// priority with the dispatcher lagging as `d` says and each interrupt
/// taking one CPU, chosen at random, for its cost.
fn simulate_lagged(c: &Lagged, d: Dispatch, dense: bool, length: Ns, r: &mut Random) -> Vec<Ns> {
    let n = c.tasks.len();
    let m = c.cpus as usize;
    let mut releases: Vec<VecDeque<Ns>> = c
        .tasks
        .iter()
        .map(|t| {
            let a = Arrival {
                period: t.period,
                jitter: t.jitter,
            };
            arrivals(a, 0, dense, length, r)
        })
        .collect();
    let mut irq_next: Vec<Ns> = c.irq.iter().map(|s| r.below(s.period)).collect();
    let prefer: Vec<u64> = (0..n).map(|_| r.below(1000)).collect();
    let top = c.tasks.iter().map(|t| t.level).min().unwrap_or(0);
    let late = |r: &mut Random| {
        if dense {
            d.per_event
        } else {
            r.below(d.per_event + 1)
        }
    };
    // Jobs released and not done: (release, left, seen).
    let mut queue: Vec<VecDeque<(Ns, Ns, Ns)>> = vec![VecDeque::new(); n];
    let mut longest = vec![0; n];
    let mut on: Vec<Option<usize>> = vec![None; m];
    let mut idle_until: Vec<Ns> = vec![0; m];
    let mut irq_left: Vec<Ns> = vec![0; m];
    let mut stalled = false;
    for now in 0..length * 3 {
        for (i, rel) in releases.iter_mut().enumerate() {
            while rel.front().is_some_and(|&at| at <= now) {
                let at = rel.pop_front().unwrap();
                let mut seen = at + late(r);
                if let Some(s) = d.stall
                    && !stalled
                    && c.tasks[i].level == top
                    && at > 0
                {
                    stalled = true;
                    seen = at + s;
                }
                queue[i].push_back((at, c.tasks[i].cost, seen));
            }
        }
        for (s, next) in c.irq.iter().zip(irq_next.iter_mut()) {
            if *next <= now {
                irq_left[r.below(m as u64) as usize] += s.cost;
                *next = now + s.period;
            }
        }
        // The most urgent jobs the dispatcher has seen, on the CPUs it has
        // seen free; those chosen keep their CPU.
        let free = (0..m).filter(|&cpu| idle_until[cpu] <= now).count();
        let mut ready: Vec<usize> = (0..n)
            .filter(|&i| queue[i].front().is_some_and(|j| j.2 <= now))
            .collect();
        ready.sort_by_key(|&i| (c.tasks[i].level, prefer[i]));
        ready.truncate(free);
        for slot in on.iter_mut() {
            if slot.is_some_and(|i| !ready.contains(&i)) {
                *slot = None;
            }
        }
        for i in ready {
            if !on.contains(&Some(i))
                && let Some(cpu) = (0..m).find(|&cpu| on[cpu].is_none() && idle_until[cpu] <= now)
            {
                on[cpu] = Some(i);
            }
        }
        for cpu in 0..m {
            if irq_left[cpu] > 0 {
                irq_left[cpu] -= 1;
                continue;
            }
            let Some(i) = on[cpu] else { continue };
            let job = queue[i].front_mut().unwrap();
            job.1 -= 1;
            if job.1 == 0 {
                let (at, _, _) = queue[i].pop_front().unwrap();
                longest[i] = longest[i].max(now + 1 - at);
                on[cpu] = None;
                idle_until[cpu] = now + 1 + late(r);
            }
        }
        if now >= length && queue.iter().all(VecDeque::is_empty) {
            break;
        }
    }
    longest
}

/// The cluster bounds checked against the lagged simulation, and the largest
/// overshoot. `analyse` gives what the analysis is told; the simulation
/// runs the cluster as it is, its dispatcher as `d`.
fn attack_lagged(
    seeds: std::ops::Range<u64>,
    d: impl Fn(&Lagged) -> Dispatch,
    analyse: impl Fn(&Lagged) -> (Ns, Vec<IrqSource>),
) -> (usize, Ns) {
    let (mut checked, mut over) = (0, 0);
    for seed in seeds {
        let mut r = Random::new(seed);
        let c = random_lagged(&mut r);
        let (lag, irq) = analyse(&c);
        let bounds = global_fp_lag_irq(c.cpus, &c.tasks, lag, &irq);
        if bounds.iter().any(Option::is_none) {
            continue;
        }
        for dense in [true, false, false] {
            let seen = simulate_lagged(&c, d(&c), dense, 3_000, &mut r);
            for (b, s) in bounds.iter().zip(seen) {
                checked += 1;
                over = over.max(s.saturating_sub(b.unwrap()));
            }
        }
    }
    (checked, over)
}

/// #653: a cluster's claims, which a path reports as its bound, hold in a
/// simulation whose dispatcher lags up to the stated Δ after each event,
/// with the interrupts on any CPU.
#[test]
fn no_lagged_global_response_exceeds_its_claim() {
    let (checked, over) = attack_lagged(
        1..300,
        |c| Dispatch {
            per_event: c.lag,
            stall: None,
        },
        |c| (c.lag, c.irq.clone()),
    );
    assert_eq!(over, 0, "a response exceeded its claim by {over}");
    assert!(checked > 300, "only {checked} claims were checked");
}

/// The lagged attack must have power (#653): a dispatcher that lags twice
/// the stated Δ, one stall of #407's shape (about 1 ms against a Δ of
/// 65 us, here 15 times Δ), and an interrupt source the analysis is not
/// told of, must each be noticed. The stall is what `check --against`
/// lowers a certified cluster bound for (#653 PR 2).
#[test]
fn the_lagged_attack_notices_a_longer_lag_a_stall_and_a_hidden_interrupt() {
    let told = |c: &Lagged| (c.lag, c.irq.clone());
    let (_, over) = attack_lagged(
        1..300,
        |c| Dispatch {
            per_event: 2 * c.lag,
            stall: None,
        },
        told,
    );
    assert!(over > 0, "a lag of twice Δ went unnoticed");
    let (_, over) = attack_lagged(
        1..300,
        |c| Dispatch {
            per_event: c.lag,
            stall: Some(15 * c.lag),
        },
        told,
    );
    assert!(over > 0, "a stall of 15 times Δ went unnoticed");
    let (_, over) = attack_lagged(
        1..300,
        |c| Dispatch {
            per_event: c.lag,
            stall: None,
        },
        |c| (c.lag, vec![]),
    );
    assert!(over > 0, "an interrupt left out went unnoticed");
}

/// The first lagged simulator of #653, kept as a test of ros-contract's lag
/// premise (`ObeysLag`, ros-contract #228): here any release or completion,
/// less urgent ones included, may keep the CPUs as they were for up to Δ, as
/// Linux's push and pull run on every one. `lagEvents` counts only events at
/// least as urgent, so this is expected to pass a claim today: the gap stays
/// visible until the theorem counts every event or states why a less urgent
/// one cannot extend a lag.
fn simulate_any_event_lag(c: &Lagged, lag: Ns, dense: bool, length: Ns, r: &mut Random) -> Vec<Ns> {
    let n = c.tasks.len();
    let m = c.cpus as usize;
    let mut releases: Vec<VecDeque<Ns>> = c
        .tasks
        .iter()
        .map(|t| {
            let a = Arrival {
                period: t.period,
                jitter: t.jitter,
            };
            arrivals(a, 0, dense, length, r)
        })
        .collect();
    let mut irq_next: Vec<Ns> = c.irq.iter().map(|s| r.below(s.period)).collect();
    let prefer: Vec<u64> = (0..n).map(|_| r.below(1000)).collect();
    let mut queue: Vec<VecDeque<(Ns, Ns)>> = vec![VecDeque::new(); n];
    let mut longest = vec![0; n];
    let mut on: Vec<Option<usize>> = vec![None; m];
    let mut irq_left: Vec<Ns> = vec![0; m];
    let mut lag_until: Ns = 0;
    let mut event = false;
    for now in 0..length * 3 {
        for (i, rel) in releases.iter_mut().enumerate() {
            while rel.front().is_some_and(|&at| at <= now) {
                let at = rel.pop_front().unwrap();
                queue[i].push_back((at, c.tasks[i].cost));
                event = true;
            }
        }
        for (s, next) in c.irq.iter().zip(irq_next.iter_mut()) {
            if *next <= now {
                irq_left[r.below(m as u64) as usize] += s.cost;
                *next = now + s.period;
            }
        }
        if event {
            let d = if dense { lag } else { r.below(lag + 1) };
            lag_until = lag_until.max(now + d);
            event = false;
        }
        for slot in on.iter_mut() {
            if slot.is_some_and(|i| queue[i].is_empty()) {
                *slot = None;
            }
        }
        if now >= lag_until {
            let mut ready: Vec<usize> = (0..n).filter(|&i| !queue[i].is_empty()).collect();
            ready.sort_by_key(|&i| (c.tasks[i].level, prefer[i]));
            ready.truncate(m);
            for slot in on.iter_mut() {
                if slot.is_some_and(|i| !ready.contains(&i)) {
                    *slot = None;
                }
            }
            for i in ready {
                if !on.contains(&Some(i))
                    && let Some(slot) = on.iter_mut().find(|s| s.is_none())
                {
                    *slot = Some(i);
                }
            }
        }
        for cpu in 0..m {
            if irq_left[cpu] > 0 {
                irq_left[cpu] -= 1;
                continue;
            }
            let Some(i) = on[cpu] else { continue };
            let job = queue[i].front_mut().unwrap();
            job.1 -= 1;
            if job.1 == 0 {
                let (at, _) = queue[i].pop_front().unwrap();
                longest[i] = longest[i].max(now + 1 - at);
                event = true;
            }
        }
        if now >= length && queue.iter().all(VecDeque::is_empty) {
            break;
        }
    }
    longest
}

/// ros-contract #228: with a lag after any event, less urgent ones
/// included, a response passes its claim today. nros 241 ruled these runs
/// outside `ObeysLag`, the claim's premise, and v0.3.105 adds format 12's
/// `lag_events: any` (`ObeysLagAny`), which counts every event. Once
/// play_launch writes it, this simulator is to be pointed at that answer,
/// where it should stop exceeding.
#[test]
fn a_lag_after_a_less_urgent_event_passes_a_claim_today() {
    let mut over = 0;
    for seed in 1..300 {
        let mut r = Random::new(seed);
        let c = random_lagged(&mut r);
        let bounds = global_fp_lag_irq(c.cpus, &c.tasks, c.lag, &c.irq);
        if bounds.iter().any(Option::is_none) {
            continue;
        }
        for dense in [true, false, false] {
            let seen = simulate_any_event_lag(&c, c.lag, dense, 3_000, &mut r);
            for (b, s) in bounds.iter().zip(seen) {
                over = over.max(s.saturating_sub(b.unwrap()));
            }
        }
    }
    assert!(
        over > 0,
        "no claim passed: ros-contract #228's gap no longer shows, so look again"
    );
}
