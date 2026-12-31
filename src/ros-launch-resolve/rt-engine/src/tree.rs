//! Stream trees on one CPU (#663): ros-contract's format 21 bound.
//!
//! A tree is a timer (its root) and the callbacks its messages release on
//! the same CPU, each released by one parent's messages, one message per
//! parent job. Counted one by one, each consumer would be released with its
//! producer's whole response as jitter, and on a chain of one priority those
//! jitters raise each other without end (#659). Counted by the root instead,
//! the chain's work in any window is the root's releases there times the
//! tree's total cost: once per root release, never once per member jitter.
//!
//! For member `m` of tree `T` (ros-contract #230, format 21):
//!
//! ```text
//! R_m = D_m + B_m + η_T(R_m + R_T)·C_T + Σ_{T'≠T} η_T'(R_m + R_T')·C_T'
//!       + Σ_τ η_τ(R_m + R_τ)·cost_τ
//! ```
//!
//! with `D_m` the longest delivery from the root to `m`, `B_m` the blocking
//! the claims of the members on that path state, the root's included,
//! `C_T` the tree's total cost, `R_T` its largest member bound,
//! `η(Δ) = ⌈(Δ + J)/P⌉` over the root's (or `τ`'s) arrival, and `τ` every
//! task of the CPU in no tree at or above the least urgent member's level,
//! charged with its own bound. The trees of a CPU are solved together, from
//! below, so each figure is the least that satisfies all of them.
//!
//! This module is the arithmetic only; ros-contract's checker is what
//! accepts a bound.

use crate::{Arrival, HORIZON, Ns, STEPS};

/// One member of a tree. The root comes first and has no parent.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Member {
    pub name: String,
    pub cost: Ns,
    /// The blocking its claim states.
    pub blocking: Ns,
    /// Its parent's index in the tree and the longest delivery from it.
    pub parent: Option<(usize, Ns)>,
}

/// A timer and the callbacks its messages release on its CPU.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Tree {
    /// The root's releases.
    pub arrival: Arrival,
    /// The root first, every parent before its children.
    pub members: Vec<Member>,
}

/// A task of the CPU in no tree, counted with its own bound.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Other {
    pub cost: Ns,
    pub arrival: Arrival,
    pub bound: Ns,
}

/// `⌈(Δ + J)/P⌉`.
fn eta(a: &Arrival, delta: Ns) -> Ns {
    delta.saturating_add(a.jitter).div_ceil(a.period.max(1))
}

/// Each member's delivery and blocking on its path from the root.
fn paths(tree: &Tree) -> Vec<(Ns, Ns)> {
    let mut out: Vec<(Ns, Ns)> = Vec::with_capacity(tree.members.len());
    for m in &tree.members {
        let (d, b) = match m.parent {
            None => (0, 0),
            Some((p, dmax)) => {
                let (d, b) = out[p];
                (d.saturating_add(dmax), b)
            }
        };
        out.push((d, b.saturating_add(m.blocking)));
    }
    out
}

/// Each member's bound, tree by tree, as the trees' least joint solution;
/// `None` where one passes `horizon` (the largest claim a case states, else
/// [`HORIZON`]).
pub fn bounds(trees: &[Tree], others: &[Other], horizon: Option<Ns>) -> Option<Vec<Vec<Ns>>> {
    let horizon = horizon.unwrap_or(HORIZON);
    let paths: Vec<Vec<(Ns, Ns)>> = trees.iter().map(paths).collect();
    let costs: Vec<Ns> = trees
        .iter()
        .map(|t| t.members.iter().map(|m| m.cost).sum())
        .collect();
    // A whole CPU's load or more has no window: refused at once rather than
    // stepped towards the horizon.
    let load: f64 = trees
        .iter()
        .zip(&costs)
        .map(|(t, &c)| c as f64 / t.arrival.period.max(1) as f64)
        .chain(
            others
                .iter()
                .map(|o| o.cost as f64 / o.arrival.period.max(1) as f64),
        )
        .sum();
    if load >= 1.0 {
        return None;
    }
    // A backstop, never a bound: no answer by then is no bound.
    let mut steps: u32 = 0;
    let mut r: Vec<Vec<Ns>> = trees.iter().map(|t| vec![0; t.members.len()]).collect();
    loop {
        let largest: Vec<Ns> = r
            .iter()
            .map(|t| t.iter().copied().max().unwrap_or(0))
            .collect();
        let mut next = r.clone();
        for t in 0..trees.len() {
            for (m, &(d, b)) in paths[t].iter().enumerate() {
                let demand = |x: Ns| -> Ns {
                    let mut w = d.saturating_add(b);
                    for (u, other) in trees.iter().enumerate() {
                        let n = eta(&other.arrival, x.saturating_add(largest[u]));
                        w = w.saturating_add(n.saturating_mul(costs[u]));
                    }
                    for o in others {
                        let n = eta(&o.arrival, x.saturating_add(o.bound));
                        w = w.saturating_add(n.saturating_mul(o.cost));
                    }
                    w
                };
                let mut x = r[t][m].max(d.saturating_add(b));
                loop {
                    steps += 1;
                    if steps > STEPS {
                        return None;
                    }
                    let y = demand(x);
                    if y > horizon {
                        return None;
                    }
                    if y <= x {
                        break;
                    }
                    x = y;
                }
                next[t][m] = x;
            }
        }
        if next == r {
            return Some(r);
        }
        r = next;
    }
}

/// The share a tree bound names: the root's releases in the window, times
/// the tree's total cost.
pub const TREE: &str = "the stream tree from ";
/// The share that says why a member was given no tree bound.
pub const NO_TREE: &str = "no stream-tree bound: ";

/// One tree found on a CPU: its root and members as (thread, callback).
struct Found {
    /// (thread, callback index on it, parent's index here, transit).
    members: Vec<(usize, usize, Option<(usize, Ns)>)>,
}

/// The trees of `core` (#663): a callback released only by a timer, and
/// the callbacks of the same CPU each released by one message of the root
/// or of another member. A callback with any other release is in none.
fn find(core: &crate::Core) -> Vec<Found> {
    use crate::{Fact, Release};
    let at: Vec<(usize, usize, &crate::Callback)> = core
        .threads
        .iter()
        .enumerate()
        .flat_map(|(t, th)| {
            th.callbacks
                .iter()
                .enumerate()
                .map(move |(c, cb)| (t, c, cb))
        })
        .collect();
    let mut out = Vec::new();
    for &(t, c, cb) in &at {
        if !matches!(cb.releases.as_slice(), [Release::Every(Fact::Known(_))]) {
            continue;
        }
        let mut members = vec![(t, c, None)];
        let mut names = vec![cb.name.as_str()];
        let mut k = 0;
        while k < names.len() {
            let parent = names[k];
            for &(t2, c2, child) in &at {
                if let [Release::After { callback, transit }] = child.releases.as_slice()
                    && callback == parent
                    && !names.contains(&child.name.as_str())
                {
                    let Fact::Known(d) = transit else { continue };
                    members.push((t2, c2, Some((k, *d))));
                    names.push(&child.name);
                }
            }
            k += 1;
        }
        if members.len() > 1 {
            out.push(Found { members });
        }
    }
    out
}

/// Why the trees of `core` are outside format 21's hypotheses, if they are.
///
/// A tree takes the format 5 case of its CPU as play_launch's writer states
/// it ([`crate::certificate::case`]), so a CPU that writer refuses has no
/// tree bound, with the writer's reason: a pool, an rclcpp executor running
/// several callbacks, a ranked thread beside threads of its priority that
/// run several, a missing fact. Members' message releases are stated as the
/// root's period for this test only: format 21 states them as streams.
fn refused(core: &crate::Core) -> Option<String> {
    use crate::{Arrival, Fact, Release};
    let mut stated = core.clone();
    for cb in stated
        .threads
        .iter_mut()
        .flat_map(|t| t.callbacks.iter_mut())
    {
        for r in &mut cb.releases {
            if matches!(r, Release::After { .. }) {
                *r = Release::Every(Fact::Known(Arrival {
                    period: 1,
                    jitter: 0,
                }));
            }
        }
    }
    let producer = crate::certificate::Producer {
        name: "ros-launch-rt-engine".into(),
        version: env!("CARGO_PKG_VERSION").into(),
    };
    let premises = crate::certificate::Premises {
        budgeted: false,
        suspends: false,
    };
    if let Some(cb) = core
        .threads
        .iter()
        .flat_map(|t| &t.callbacks)
        .find(|cb| cb.tail > 0)
    {
        // A stated tail makes the case end at the callback (`r_ends:
        // "callback"`) with a tail cost, which format 21 does not show.
        return Some(format!("{} states an executor tail", cb.name));
    }
    crate::certificate::case(&stated, &[], "tree", producer, premises)
        .err()
        .map(|u| format!("its CPU is not one format 5 can state ({u:?})"))
}

/// The tree bound of each member of each tree of each CPU (#663), taken
/// where it is less than the member's own verdict. One way only: nothing
/// here feeds the rounds, `outside` or another callback's window.
///
/// A task the bound charges besides the trees (`τ`) must be released by a
/// stated period, or else the rounds must have settled, since its arrival's
/// jitter then holds its producer's response; and it must be Bounded. Else
/// the tree gets no bound, and its members say why.
pub(crate) fn apply(
    cores: &[crate::Core],
    verdicts: &mut [Vec<crate::Verdict>],
    settled: bool,
    outside: &std::collections::HashMap<&str, super::Seen>,
    blocking: impl Fn(usize, usize, usize) -> Ns,
) {
    use crate::{Fact, Outcome, Release, Share};
    for (ci, core) in cores.iter().enumerate() {
        let index: Vec<(usize, usize)> = core
            .threads
            .iter()
            .enumerate()
            .flat_map(|(t, th)| (0..th.callbacks.len()).map(move |c| (t, c)))
            .collect();
        let flat = |t: usize, c: usize| index.iter().position(|&x| x == (t, c)).unwrap();
        let found = find(core);
        let in_tree: std::collections::BTreeSet<(usize, usize)> = found
            .iter()
            .flat_map(|f| f.members.iter().map(|&(t, c, _)| (t, c)))
            .collect();
        let mut trees = Vec::new();
        let mut refusal: Option<String> = None;
        if !found.is_empty() {
            refusal = refused(core);
        }
        for f in &found {
            if refusal.is_some() {
                break;
            }
            let (rt, rc, _) = f.members[0];
            let root = &core.threads[rt].callbacks[rc];
            let [Release::Every(Fact::Known(arrival))] = root.releases.as_slice() else {
                unreachable!("a root is released by a stated period")
            };
            let mut members = Vec::new();
            for &(t, c, parent) in &f.members {
                let cb = &core.threads[t].callbacks[c];
                let Fact::Known(cost) = cb.cost else {
                    refusal = Some(format!("{}'s cost is not known", cb.name));
                    break;
                };
                members.push(Member {
                    name: cb.name.clone(),
                    cost: cost.saturating_add(cb.tail),
                    blocking: blocking(ci, t, c),
                    parent,
                });
            }
            trees.push(Tree {
                arrival: *arrival,
                members,
            });
        }
        if trees.is_empty() && refusal.is_none() {
            continue;
        }
        // Every other task at or above the least urgent member's priority.
        let least = found
            .iter()
            .flat_map(|f| f.members.iter().map(|&(t, _, _)| core.threads[t].priority))
            .min()
            .unwrap_or(i32::MAX);
        let mut others = Vec::new();
        if refusal.is_none() {
            for (t, th) in core.threads.iter().enumerate() {
                if th.priority < least {
                    continue;
                }
                for (c, cb) in th.callbacks.iter().enumerate() {
                    if in_tree.contains(&(t, c)) {
                        continue;
                    }
                    let bound = match verdicts[ci][flat(t, c)].outcome {
                        Outcome::Bounded(x) => x,
                        _ => {
                            refusal = Some(format!("{} has no bound", cb.name));
                            break;
                        }
                    };
                    let Fact::Known(cost) = cb.cost else {
                        refusal = Some(format!("{}'s cost is not known", cb.name));
                        break;
                    };
                    let arrivals: Vec<crate::Arrival> = match cb.releases.as_slice() {
                        [Release::Every(Fact::Known(a))] => vec![*a],
                        _ if settled => {
                            let seen = outside.get(cb.name.as_str());
                            let known: Option<Vec<crate::Arrival>> = seen
                                .filter(|s| s.missing.is_empty() && !s.arrivals.is_empty())
                                .and_then(|s| {
                                    s.arrivals
                                        .iter()
                                        .map(|a| match a {
                                            Fact::Known(a) => Some(*a),
                                            Fact::Missing(_) => None,
                                        })
                                        .collect()
                                });
                            match known {
                                Some(k) => k,
                                None => {
                                    refusal = Some(format!(
                                        "how often {} is released is not known",
                                        cb.name
                                    ));
                                    break;
                                }
                            }
                        }
                        _ => {
                            refusal = Some(format!(
                                "{} is released by a message and the analysis did not settle, \
                                 so how often it is released may still move",
                                cb.name
                            ));
                            break;
                        }
                    };
                    for a in arrivals {
                        others.push(Other {
                            cost: cost.saturating_add(cb.tail),
                            arrival: a,
                            bound,
                        });
                    }
                }
                if refusal.is_some() {
                    break;
                }
            }
        }
        if refusal.is_none() {
            let loads: Vec<(Ns, crate::Arrival)> = core
                .loads
                .iter()
                .filter(|l| l.above.is_none_or(|p| p >= least))
                .filter_map(|l| match (&l.work, &l.after) {
                    (Fact::Known(w), None) => Some(Ok(*w)),
                    (_, Some((by, _))) => Some(Err(format!("load {} is released by {by}", l.name))),
                    (Fact::Missing(_), _) => {
                        Some(Err(format!("load {}'s work is not known", l.name)))
                    }
                })
                .collect::<Result<_, _>>()
                .unwrap_or_else(|why| {
                    refusal = Some(why);
                    Vec::new()
                });
            // The loads' own window: each is above every member.
            let window = {
                let mut x: Ns = loads.iter().map(|l| l.0).sum();
                let load: f64 = loads
                    .iter()
                    .map(|(c, a)| *c as f64 / a.period.max(1) as f64)
                    .sum();
                let mut steps = 0;
                loop {
                    steps += 1;
                    let y: Ns = loads
                        .iter()
                        .map(|(c, a)| eta(a, x).saturating_mul(*c))
                        .sum();
                    if load >= 1.0 || steps > STEPS || y > HORIZON {
                        break None;
                    }
                    if y <= x {
                        break Some(x);
                    }
                    x = y;
                }
            };
            match window {
                Some(w) => others.extend(loads.iter().map(|&(cost, arrival)| Other {
                    cost,
                    arrival,
                    bound: w,
                })),
                None => refusal = Some("the loads' own window passes the horizon".into()),
            }
        }
        let result = match &refusal {
            None => {
                bounds(&trees, &others, None).ok_or_else(|| "it passes the horizon".to_string())
            }
            Some(why) => Err(why.clone()),
        };
        for (f, ti) in found.iter().zip(0..) {
            let (rt, rc, _) = f.members[0];
            let root = core.threads[rt].callbacks[rc].name.clone();
            for (mi, &(t, c, _)) in f.members.iter().enumerate() {
                let v = &mut verdicts[ci][flat(t, c)];
                match &result {
                    Ok(r) if r[ti].contains(&0) => {
                        let _ = r;
                        if !matches!(v.outcome, Outcome::Bounded(_)) {
                            v.shares.push(Share {
                                name: format!("{NO_TREE}a member's bound settles at 0"),
                                times: 0,
                                total: 0,
                            });
                        }
                    }
                    Ok(r) => {
                        let mine = r[ti][mi];
                        if matches!(v.outcome, Outcome::Bounded(x) if x <= mine) {
                            continue;
                        }
                        let tree = &trees[ti];
                        let largest = r[ti].iter().copied().max().unwrap_or(0);
                        let times = eta(&tree.arrival, mine.saturating_add(largest));
                        let cost: Ns = tree.members.iter().map(|m| m.cost).sum();
                        v.outcome = Outcome::Bounded(mine);
                        v.shares = vec![Share {
                            name: format!("{TREE}{root}"),
                            times,
                            total: times.saturating_mul(cost),
                        }];
                    }
                    Err(why) => {
                        if !matches!(v.outcome, Outcome::Bounded(_)) {
                            v.shares.push(Share {
                                name: format!("{NO_TREE}{why}"),
                                times: 0,
                                total: 0,
                            });
                        }
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn member(name: &str, cost: Ns, parent: Option<(usize, Ns)>) -> Member {
        Member {
            name: name.into(),
            cost,
            blocking: 608,
            parent,
        }
    }

    /// Seed 2741 (#659, #663): ros-contract's golden case for format 21,
    /// whose checker answers these figures. Counted one by one, the same
    /// system has no bound at all.
    #[test]
    fn seed_2741_is_bounded_as_ros_contract_s_checker_answers() {
        let tree = Tree {
            arrival: Arrival {
                period: 7000,
                jitter: 3922,
            },
            members: vec![
                member("t0/c0", 255, None),
                member("t0/c1", 91, Some((0, 0))),
                member("t1/c0", 68, Some((1, 202))),
                member("t2/c0", 451, Some((2, 1212))),
                member("t2/c1", 46, Some((0, 526))),
                member("t2/c2", 1140, Some((2, 0))),
            ],
        };
        let loads = [
            Other {
                cost: 41,
                arrival: Arrival {
                    period: 10_000,
                    jitter: 4368,
                },
                bound: 2000,
            },
            Other {
                cost: 164,
                arrival: Arrival {
                    period: 30_000,
                    jitter: 29_836,
                },
                bound: 2000,
            },
        ];
        let r = bounds(&[tree], &loads, Some(40_000)).unwrap();
        assert_eq!(r, [vec![9222, 11881, 12691, 14552, 12407, 13299]]);
    }

    /// The search stops at the horizon: no figure past it is given.
    #[test]
    fn a_tree_past_the_horizon_has_no_bound() {
        let tree = Tree {
            arrival: Arrival {
                period: 1000,
                jitter: 0,
            },
            members: vec![member("a", 600, None), member("b", 500, Some((0, 0)))],
        };
        assert_eq!(bounds(&[tree], &[], Some(1_000_000)), None);
    }
}
