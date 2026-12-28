//! The response-time bound ros-contract proves for one core, ported (#34):
//! `bounds()` in ros-contract's `proofs/simulate_rta.py` at the pinned tag
//! (v0.3.72, rev 90b9e5193aa7c12bf8ad8320dc1f40af86a514e7). It solves the
//! inequalities of `Solves` in `proofs/RlmProofs/Rta/Response.lean`: levels,
//! ranks inside a level, preemption thresholds, release jitter, and one
//! blocking job. `formula` mirrors it line by line and shares no code with the
//! crate. A ros-contract bump that changes that function must change `formula`
//! too: re-diff it against the new tag. Used by `differential_rta.rs` (one
//! core) and `differential_messages.rs` (messages across cores).

/// One task as `simulate_rta.py` writes it: `(level, rank, threshold, C, T,
/// J)`, smaller level and rank more urgent.
#[derive(Debug, Clone, Copy)]
pub struct Task {
    pub level: u64,
    pub rank: u64,
    pub threshold: u64,
    pub cost: u64,
    pub period: u64,
    pub jitter: u64,
}

/// `eta(T, J, D)`.
pub fn eta(t: &Task, d: u64) -> u64 {
    (d + t.jitter).div_ceil(t.period)
}

/// The search gives up past this, as `bounds()` does past 400 (there the
/// generator's range): the engine's horizon.
pub const LIMIT: u64 = ros_launch_rt_engine::HORIZON;

/// Whether the tasks' costs over their periods add up to a whole CPU or more,
/// exactly. Then the window need not end, and where it does at exactly one
/// the search can take a step per unit of time; the formula is not asked.
pub fn full(ts: &[&Task]) -> bool {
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
pub fn formula(ts: &[Task], i: usize) -> Option<u64> {
    solve(ts, i, false).map(|s| s.response)
}

/// What `formula` found: the bound, and the busy window `L` it searched.
pub struct Solved {
    pub response: u64,
    pub window: u64,
}

/// `formula`, and with `preemptible` a variant that is not ported: a started
/// task is also preempted by every task that delays its start (`pre` is
/// `bef`), which takes away what running to completion inside a level gains.
/// Only `the_pessimism_is_accounted_for` asks for it, to name a cause.
pub fn solve(ts: &[Task], i: usize, preemptible: bool) -> Option<Solved> {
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
