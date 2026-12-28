//! Differential against the bound ros-contract proves (#34, "link 1" of
//! ros-contract's proof plan): the engine and an independent computation of the
//! same response time, on generated systems. A disagreement is a defect in one
//! of them until shown otherwise.
//!
//! **What is ported.** `bounds()` in ros-contract's `proofs/simulate_rta.py`
//! at the pinned tag (v0.3.72, rev 90b9e5193aa7c12bf8ad8320dc1f40af86a514e7).
//! It solves the inequalities of `Solves` in
//! `proofs/RlmProofs/Rta/Response.lean`, the response-time bound proved there
//! for one core: levels, ranks inside a level, preemption thresholds, release
//! jitter, and one blocking job. `formula` below mirrors it line by line and
//! shares no code with the crate. A ros-contract bump that changes that
//! function must change `formula` too: re-diff it against the new tag.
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

use ros_launch_rt_engine::{
    Arrival, Callback, Core, Dispatch, Fact, Ns, Outcome, Release, Thread, analyse,
    simulate::Random,
};

/// One task as `simulate_rta.py` writes it: `(level, rank, threshold, C, T,
/// J)`, smaller level and rank more urgent.
#[derive(Debug, Clone, Copy)]
struct Task {
    level: u64,
    rank: u64,
    threshold: u64,
    cost: u64,
    period: u64,
    jitter: u64,
}

/// `eta(T, J, D)`.
fn eta(t: &Task, d: u64) -> u64 {
    (d + t.jitter).div_ceil(t.period)
}

/// The search gives up past this, as `bounds()` does past 400 (there the
/// generator's range): the engine's horizon.
const LIMIT: u64 = ros_launch_rt_engine::HORIZON;

/// Whether the tasks' costs over their periods add up to a whole CPU or more,
/// exactly. Then the window need not end, and where it does at exactly one
/// the search can take a step per unit of time; the formula is not asked.
fn full(ts: &[&Task]) -> bool {
    let all: u128 = ts.iter().map(|t| t.period as u128).product();
    let used: u128 = ts
        .iter()
        .map(|t| t.cost as u128 * (all / t.period as u128))
        .sum();
    used >= all
}

/// `bounds(ts, i)`: the response bound of task `i` from its actual release,
/// or `None` where its busy window does not end by `LIMIT`. (The function
/// also returns the bound from the nominal release; the engine states the
/// actual one.)
fn formula(ts: &[Task], i: usize) -> Option<u64> {
    solve(ts, i, false).map(|s| s.response)
}

/// What `formula` found: the bound, and the busy window `L` it searched.
struct Solved {
    response: u64,
    window: u64,
}

/// `formula`, and with `preemptible` a variant that is not ported: a started
/// task is also preempted by every task that delays its start (`pre` is
/// `bef`), which takes away what running to completion inside a level gains.
/// Only `the_pessimism_is_accounted_for` asks for it, to name a cause.
fn solve(ts: &[Task], i: usize, preemptible: bool) -> Option<Solved> {
    let me = ts[i];
    let others = || {
        ts.iter()
            .enumerate()
            .filter(move |(m, _)| *m != i)
            .map(|(_, t)| t)
    };
    let bef: Vec<&Task> = others()
        .filter(|t| t.level < me.level || t.level == me.level && t.rank <= me.rank)
        .collect();
    let pre: Vec<&Task> = if preemptible {
        bef.clone()
    } else {
        others().filter(|t| t.level < me.threshold).collect()
    };
    let b = ts
        .iter()
        .filter(|t| {
            t.threshold <= me.level
                && (me.level < t.level || me.level == t.level && me.rank < t.rank)
        })
        .map(|t| t.cost)
        .max()
        .unwrap_or(0);
    let d = |t: &Task, w: u64| eta(t, w) * t.cost;
    if full(&bef.iter().copied().chain([&me]).collect::<Vec<_>>()) {
        return None;
    }
    let mut l = 1;
    loop {
        let x = 1.max(b + bef.iter().map(|t| d(t, l)).sum::<u64>() + d(&me, l));
        if x <= l {
            break;
        }
        l = x;
        if l > LIMIT {
            return None;
        }
    }
    let mut act = 0;
    for q in 0..eta(&me, l) {
        let mut s = 0;
        loop {
            let x = b + q * me.cost + bef.iter().map(|t| d(t, s + 1)).sum::<u64>();
            if x <= s {
                break;
            }
            s = x;
        }
        let mut f = s + me.cost;
        loop {
            let x = s + me.cost + pre.iter().map(|t| d(t, f) - d(t, s + 1)).sum::<u64>();
            if x <= f {
                break;
            }
            f = x;
        }
        act = act.max(f - (q * me.period).saturating_sub(me.jitter));
    }
    Some(Solved {
        response: act,
        window: l,
    })
}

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
/// engine states one window per rank of a thread (`analyse` in `lib.rs`): the
/// level's busy window, which every run released in it has ended by. The
/// proof bounds each run from its own release. So the engine's bound is
/// always the proof's window `L`, and the proof's is shorter for one of two
/// reasons, tried in this order:
///
/// - **Run to completion**: once started, a callback is preempted only by a
///   more urgent thread. The window still charges what the callback's own
///   thread releases at its rank or above while it runs. Taking that away
///   (`solve(.., true)`) gives the window back.
/// - **Later runs**: the window holds more than one run of the callback, and
///   each is counted from its own release, which comes up to a period after
///   the window starts.
///
/// A case neither explains fails, as does an engine bound other than `L`.
#[test]
fn the_pessimism_is_accounted_for() {
    let (mut equal, mut run, mut later) = (0u64, 0u64, 0u64);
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
            assert_eq!(
                *e, p.window,
                "callback {k}: engine {e}, proved {} on {s:?}",
                p.response
            );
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
            if preemptible.response == p.window {
                run += 1;
                spread[0][ratio] += 1;
            } else {
                assert!(
                    eta(&ts[k], p.window) > 1,
                    "callback {k}: neither cause explains {e} > {} on {s:?}",
                    p.response
                );
                later += 1;
                spread[1][ratio] += 1;
            }
        }
    }
    println!(
        "equal {equal}; above: run to completion {run}, later runs {later}; \
         largest share of the engine's bound above the proof's {}/{}; \
         by engine/proof < 1.25, < 2, < 10, more: run {:?}, later {:?}",
        worst.0, worst.1, spread[0], spread[1]
    );
    assert!(
        equal > 10_000 && run > 1_000 && later > 1_000,
        "{equal} {run} {later}"
    );
}
