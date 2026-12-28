//! Differential against the bound ros-contract proves (#34, "link 1" of
//! ros-contract's proof plan): the engine and an independent computation of the
//! same response time, on generated systems. A disagreement is a defect in one
//! of them until shown otherwise.
//!
//! **What is compared with.** The bound ros-contract proves for one core,
//! ported in `common/proved.rs` (`bounds()` of `simulate_rta.py`, `Solves`).
//!
//! **The shape both model.** A thread is a level, under
//! [`Dispatch::Ranked`]: its callbacks run one at a time, the most urgent ready
//! one first, so a started callback is preempted only by a more urgent thread.
//! That is the formula with each task's threshold at its own level. The engine
//! counts larger priorities and ranks as more urgent; the formula, smaller
//! ones. Nothing else is stated: no kernel blocking, no loads, no messages.
//!
//! **What is asserted.** The engine's bound is never below the formula's: one
//! below it is a bound the proof does not back, and fails with no allow-list.
//! One above it is pessimism, and `the_pessimism_is_accounted_for` sorts every
//! such case by its cause, so that a new kind of gap shows up.
//!
//! **How this differs from `bounded.rs`.** That file enumerates a fixed
//! domain of one callback per thread under [`Dispatch::AnyOrder`], with a
//! blocking section stated on the core, and compares with the textbook busy
//! period. Here every thread holds several ranked callbacks (ties included),
//! the blocking is the less urgent callback of the same thread that may be
//! running, the bound compared with is per job (each of the window's runs,
//! from its own release, as the proof states it), and the systems are drawn at
//! random over a wider range of sizes.

mod common;
use common::proved::{Task, eta, formula, solve};

use ros_launch_rt_engine::{
    Arrival, Callback, Core, Dispatch, Fact, Ns, Outcome, Release, Thread, analyse,
    simulate::Random,
};

/// A system: threads by level (0 most urgent), each a list of
/// `(rank, cost, period, jitter)` with rank 0 most urgent.
type System = Vec<Vec<(u64, u64, u64, u64)>>;

fn tasks(s: &System) -> Vec<Task> {
    s.iter()
        .enumerate()
        .flat_map(|(level, cbs)| {
            cbs.iter().map(move |&(rank, cost, period, jitter)| Task {
                level: level as u64,
                rank,
                threshold: level as u64,
                cost,
                period,
                jitter,
            })
        })
        .collect()
}

fn core(s: &System) -> Core {
    let n = s.len() as i32;
    Core {
        threads: s
            .iter()
            .enumerate()
            .map(|(level, cbs)| Thread {
                name: format!("t{level}"),
                priority: n - level as i32,
                dispatch: Dispatch::Ranked,
                callbacks: cbs
                    .iter()
                    .enumerate()
                    .map(|(k, &(rank, cost, period, jitter))| Callback {
                        name: format!("t{level}/c{k}"),
                        cost: Fact::Known(cost),
                        best: None,
                        releases: vec![Release::Every(Fact::Known(Arrival { period, jitter }))],
                        rank: -(rank as i64),
                        tail: 0,
                    })
                    .collect(),
                missing: vec![],
            })
            .collect(),
        ..Default::default()
    }
}

fn engine(s: &System) -> Vec<Option<Ns>> {
    analyse(&[core(s)]).verdicts[0]
        .iter()
        .map(|v| match v.outcome {
            Outcome::Bounded(x) => Some(x),
            _ => None,
        })
        .collect()
}

/// One to three threads of one to four callbacks, ranks drawn from fewer
/// values than callbacks so that ties come up, utilisation anywhere up to
/// past one.
fn draw(r: &mut Random) -> System {
    let threads = 1 + r.below(3) as usize;
    (0..threads)
        .map(|_| {
            let n = 1 + r.below(4);
            (0..n)
                .map(|_| {
                    let period = 4 + r.below(37);
                    let cost = 1 + r.below(period / 3);
                    let jitter = [0, 0, r.below(period)][r.below(3) as usize];
                    (r.below(n.max(2) - 1), cost, period, jitter)
                })
                .collect()
        })
        .collect()
}

const SYSTEMS: u64 = 20_000;

/// Each drawn system with the engine's and the formula's bound per callback.
/// A system, the engine's bounds and the formula's.
type Compared = (System, Vec<Option<Ns>>, Vec<Option<u64>>);

fn compared() -> Vec<Compared> {
    let mut r = Random::new(34);
    (0..SYSTEMS)
        .map(|_| {
            let s = draw(&mut r);
            let ts = tasks(&s);
            let proved = (0..ts.len()).map(|i| formula(&ts, i)).collect();
            let e = engine(&s);
            (s, e, proved)
        })
        .collect()
}

/// The formula on the textbook set (Burns and Wellings' three tasks): it is
/// the bound it is ported as before anything is compared with it.
#[test]
fn the_port_gives_the_textbook_answers() {
    let s: System = vec![vec![(0, 3, 7, 0)], vec![(0, 3, 12, 0)], vec![(0, 5, 20, 0)]];
    let ts = tasks(&s);
    assert_eq!(
        (0..3).map(|i| formula(&ts, i)).collect::<Vec<_>>(),
        [Some(3), Some(6), Some(20)]
    );
}

#[test]
fn the_engine_is_never_below_the_proved_bound() {
    let mut both = 0;
    for (s, e, proved) in compared() {
        for (k, (e, p)) in e.iter().zip(&proved).enumerate() {
            if let (Some(e), Some(p)) = (e, p) {
                both += 1;
                assert!(e >= p, "callback {k}: engine {e} < proved {p} on {s:?}");
            }
        }
    }
    assert!(both > 10_000, "only {both} callbacks bounded by both");
}

/// Where the formula bounds a callback the engine does too, and the other way
/// round: the engine's bound is backed (see above), and a refusal by the engine
/// where the proof gives a bound would be pessimism with no row below.
#[test]
fn both_bound_the_same_callbacks() {
    for (s, e, proved) in compared() {
        for (k, (e, p)) in e.iter().zip(&proved).enumerate() {
            assert_eq!(
                e.is_some(),
                p.is_some(),
                "callback {k}: engine {e:?}, proved {p:?} on {s:?}"
            );
        }
    }
}

/// Every callback whose engine bound is above the proved one, by cause. The
/// engine counts each callback run by run in the window of its rank (#492),
/// each run from its own release, as the proof does. Where it is above, the
/// cause is one of two, tried in this order:
///
/// - **Run to completion**: once started, a callback is preempted only by a
///   more urgent thread. The engine counts each run as preempted by
///   everything that runs ahead of it, the callback's own thread at its rank
///   or above included. Its bound is exactly the proof's with that taken
///   away (`solve(.., true)`).
/// - **Too many runs**: the window holds more than 2^17 runs of the callback
///   (the engine's `PER_RUN`), so it is not counted run by run and the bound is
///   the window `L`.
///
/// A case neither explains fails.
#[test]
fn the_pessimism_is_accounted_for() {
    let (mut equal, mut run, mut many) = (0u64, 0u64, 0u64);
    let mut worst = (0u64, 1u64);
    let mut spread = [[0u64; 4]; 2];
    for (s, e, _) in compared() {
        let ts = tasks(&s);
        for (k, e) in e.iter().enumerate() {
            let (Some(e), Some(p)) = (e, solve(&ts, k, false)) else {
                continue;
            };
            if *e == p.response {
                equal += 1;
                continue;
            }
            if (*e - p.response) * worst.1 > worst.0 * *e {
                worst = (*e - p.response, *e);
            }
            let preemptible = solve(&ts, k, true).expect("bounded when run to completion is");
            // How far above, in steps of the proof's bound: < 1.25, < 2, < 10, more.
            let ratio = [
                4 * e < 5 * p.response,
                *e < 2 * p.response,
                *e < 10 * p.response,
            ]
            .iter()
            .position(|&b| b)
            .unwrap_or(3);
            if *e == preemptible.response {
                run += 1;
                spread[0][ratio] += 1;
            } else {
                assert!(
                    *e == p.window && eta(&ts[k], p.window) > 1 << 17,
                    "callback {k}: neither cause explains {e} > {} on {s:?}",
                    p.response
                );
                many += 1;
                spread[1][ratio] += 1;
            }
        }
    }
    println!(
        "equal {equal}; above: run to completion {run}, too many runs {many}; \
         largest share of the engine's bound above the proof's {}/{}; \
         by engine/proof < 1.25, < 2, < 10, more: run {:?}, many {:?}",
        worst.0, worst.1, spread[0], spread[1]
    );
    assert!(equal > 50_000 && run > 1_000, "{equal} {run} {many}");
}
