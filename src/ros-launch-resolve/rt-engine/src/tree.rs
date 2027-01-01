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
//! **What proves it.** ros-contract v0.3.101's
//! `RlmProofs.Check.treeCheck_system_sound` (`proofs/RlmProofs/Check/
//! StreamTreeCheck.lean`): in every run keeping format 13's run model
//! (`JointKeeps` with `RulesBy`), with the system's streams well formed
//! (`streamsOk`) and every tree covered (`treeCovered`), every job of a
//! member answered at `R_m` ends within `R_m` of its own release. It rests
//! on `trees_done_within`, `tree_work_le_overlap` (`Rta/StreamTree.lean`)
//! and `member_done_within` (`Rta/StreamTreeRun.lean`). The engine's figure
//! is only a claim: [`crate::certificate::tree_system`] writes the tree as
//! format 21, and a bound is proved only where the checker answers it
//! `bounded`. The checker computes each member's path blocking and the
//! loads itself, so a claim below its figure is refused and stays bounded.
//!
//! **The hypotheses a tree here meets**, refused otherwise with the reason
//! named on each member's verdict:
//!
//! - one CPU: every member on the root's CPU (a stream that leaves it ends
//!   the tree there);
//! - the root released by a stated period alone (`"proved"`), each member
//!   by exactly one parent's messages (`one_message_per_job`, which the run
//!   shows as the `single_publish` premise);
//! - no callback on the CPU released by several streams of which one is a
//!   message: nothing states such releases as a period. A callback that
//!   several timers release is written one task per timer in one queue
//!   slot ([`crate::certificate::split_timers`]), which `treeCovered` covers
//!   since v0.3.101 (ros-contract #235). That writing is sound on two
//!   conditions, both met: each timer release is a job of its own costing
//!   at most the callback's cost (each task keeps that cost, and the engine
//!   charges every run one callback's cost and tail, never two releases as
//!   one dearer run), and each task states its own timer's period and
//!   jitter. The callback's jobs are exactly the union of its timers'
//!   releases, served in arrival order from one queue; the order within a
//!   level is not what the checker's rules read, and two pending releases
//!   served in one run only remove work. Such a task is written two ways,
//!   on two format 21 lines: as a task in no tree, charged with its own
//!   answer, and as the root of a tree of its own with no streams, as the
//!   golden `tree-shared-slot-timers` states it
//!   ([`crate::certificate::with_slot_roots`]); each shows trees the other
//!   does not. A proved answer may be taken from either (nros 241) because
//!   the two state the same facts and differ only in their trees
//!   ([`crate::certificate::same_facts`], asserted), each answer is read
//!   from its own line and keeps its id, and the two are built
//!   independently from the engine's verdicts: no answer of either line,
//!   or of any checker, is written into the other as a fact;
//! - a CPU the format 5 writer states ([`crate::certificate::case`]): no
//!   pool, no missing fact. Since v0.3.100 a level that waits a pass (an
//!   rclcpp thread of several callbacks) or bursts carries a tree;
//! - a stated tail folded into each task's cost, with `R` ending at the tail
//!   (format 21 shows no tree on a case that states a tail);
//! - every task outside the trees at or above the least urgent member's
//!   level charged with its own bound, released by a stated period or, where
//!   the rounds settled, by arrivals that no longer move.
//!
//! **One way.** The pass runs after the rounds and lowers a member's own
//! verdict only: nothing here feeds the rounds, the releases seen from
//! outside a CPU, or another callback's window
//! (`the_tree_pass_changes_only_the_verdicts`).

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
/// The share on a member whose own figure is below its tree's: `total` is
/// the tree's figure, which its tree's certificate claims (#663).
pub const TREE_ALSO: &str = "also bounded, less tightly, by the stream tree from ";

/// Whether a stream tree bounds `v` (its figure or a looser one).
pub fn is_member(v: &crate::Verdict) -> bool {
    v.shares
        .iter()
        .any(|s| s.name.starts_with(TREE) || s.name.starts_with(TREE_ALSO))
}

/// `verdicts` with each tree member's outcome its tree's figure: what a
/// tree's certificate claims (#663). The checker answers a member at its
/// tree's figure or above, so a member whose own figure is lower is claimed
/// at the tree's, lest a claim below the tree keep the whole tree from
/// being shown; only a claim at or below a callback's own figure proves it.
pub fn tree_verdicts(verdicts: &[crate::Verdict]) -> Vec<crate::Verdict> {
    verdicts
        .iter()
        .map(|v| {
            let mut v = v.clone();
            if let Some(s) = v.shares.iter().find(|s| s.name.starts_with(TREE_ALSO)) {
                v.outcome = crate::Outcome::Bounded(s.total);
            }
            v
        })
        .collect()
}

/// A member where it runs: its thread, its callback index there, and its
/// parent's index in the tree with the longest delivery from it.
type Placed = (usize, usize, Option<(usize, Ns)>);

/// One tree found on a CPU: its root and members as (thread, callback).
struct Found {
    /// (thread, callback index on it, parent's index here, transit).
    members: Vec<Placed>,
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
/// tree bound, with the writer's reason: a pool, a missing fact. A load of
/// several windows is stated one task per window, as the tree's copy states
/// it. Format 21 also refuses a level where two tasks share a
/// queue (one callback released by several streams). A tail needs no
/// refusal: [`crate::analyse`] charges each run its tail, and the format 21
/// copy folds it into the cost ([`crate::certificate::tree_system`]).
/// Members' message releases are stated as the root's period for this test
/// only: format 21 states them as streams.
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
    // Since ros-contract v0.3.101 (#235) a level where tasks share a queue
    // is covered: a callback several timers release is written one task per
    // timer in one slot ([`crate::certificate::split_timers`]). One that a
    // message releases among others is still refused: nothing states its
    // releases as a period.
    if let Some(cb) = core.threads.iter().flat_map(|t| &t.callbacks).find(|cb| {
        cb.releases.len() > 1
            && !cb
                .releases
                .iter()
                .all(|r| matches!(r, Release::Every(Fact::Known(_))))
    }) {
        return Some(format!(
            "{} is released by {} streams, one or more of them messages, which share its queue",
            cb.name,
            cb.releases.len()
        ));
    }
    // A load of several windows is stated one task per window in a tree's
    // copy ([`crate::certificate::split_pairs`]), and a callback of several
    // timers one task per timer.
    let stated = crate::certificate::split_timers(&crate::certificate::split_pairs(&stated));
    crate::certificate::case(&stated, &[], "tree", producer, premises)
        .err()
        .map(|u| format!("its CPU is not one format 5 can state ({u:?})"))
}

/// No tree is used, for `why`: each member of a tree that is left with no
/// bound says so.
pub(crate) fn refuse(cores: &[crate::Core], verdicts: &mut [Vec<crate::Verdict>], why: &str) {
    for (ci, core) in cores.iter().enumerate() {
        let index: Vec<(usize, usize)> = core
            .threads
            .iter()
            .enumerate()
            .flat_map(|(t, th)| (0..th.callbacks.len()).map(move |c| (t, c)))
            .collect();
        for f in find(core) {
            for (t, c, _) in f.members {
                let k = index.iter().position(|&x| x == (t, c)).unwrap();
                let v = &mut verdicts[ci][k];
                if !matches!(v.outcome, crate::Outcome::Bounded(_)) {
                    v.shares.push(crate::Share {
                        name: format!("{NO_TREE}{why}"),
                        times: 0,
                        total: 0,
                    });
                }
            }
        }
    }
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
                    let timers: Option<Vec<crate::Arrival>> = cb
                        .releases
                        .iter()
                        .map(|r| match r {
                            Release::Every(Fact::Known(a)) => Some(*a),
                            _ => None,
                        })
                        .collect();
                    let arrivals: Vec<crate::Arrival> = match (timers, cb.releases.as_slice()) {
                        // Each timer a stream of its own (ros-contract #235):
                        // its jobs are charged by its own period and jitter.
                        (Some(t), _) if !t.is_empty() => t,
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
                    // Its own figure, checked after its arrivals, so that a
                    // release that may still move is named as such.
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
                .map(|l| match (&l.work, &l.after) {
                    (Fact::Known(w), None) => Ok(*w),
                    (_, Some((by, _))) => Err(format!("load {} is released by {by}", l.name)),
                    (Fact::Missing(_), _) => Err(format!("load {}'s work is not known", l.name)),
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
                            v.shares.push(Share {
                                name: format!("{TREE_ALSO}{root}"),
                                times: 0,
                                total: mine,
                            });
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

/// Seed 32 of the tree attack: a settled tree on two threads of one
/// priority, with a callback above it that another CPU's timer releases.
#[cfg(test)]
pub(crate) fn tests_seed_32() -> crate::Core {
    use crate::{Arrival, Callback, Core, Dispatch, Fact, Load, Release, Thread};
    let cb = |name: &str, cost, rank, release| Callback {
        name: name.into(),
        cost: Fact::Known(cost),
        best: Some(cost),
        tail: 0,
        rank,
        releases: vec![release],
    };
    let after = |c: &str, transit| Release::After {
        callback: c.into(),
        transit: Fact::Known(transit),
    };
    let thread = |name: &str, priority, dispatch, callbacks| Thread {
        name: name.into(),
        priority,
        dispatch,
        callbacks,
        missing: vec![],
    };
    let every = |period, jitter| Release::Every(Fact::Known(Arrival { period, jitter }));
    Core {
        threads: vec![
            thread(
                "t0",
                1,
                Dispatch::Ranked,
                vec![
                    cb("t0/c0", 81, 0, every(5000, 4663)),
                    cb("t0/c1", 363, 0, after("t0/c0", 0)),
                    cb("t0/c2", 147, 1, after("t0/c1", 168)),
                ],
            ),
            thread(
                "t1",
                1,
                Dispatch::Ranked,
                vec![
                    cb("t1/c0", 128, 2, after("t0/c0", 0)),
                    cb("t1/c1", 229, 0, after("t0/c2", 1086)),
                ],
            ),
            thread(
                "tz",
                2,
                Dispatch::AnyOrder,
                vec![cb("tz/z", 5, 0, after("w/c", 0))],
            ),
        ],
        loads: vec![Load {
            name: "load0".into(),
            above: None,
            work: Fact::Known((
                149,
                Arrival {
                    period: 10_000,
                    jitter: 7525,
                },
            )),
            also: vec![],
            after: None,
        }],
        blocking: vec![],
    }
}

/// Seed 2741 of the attack generator (#659): three threads at one priority,
/// a timer's messages releasing the other five callbacks in a tree. Also in
/// `tests/lean_certificates.rs`, where its tree is certified.
#[cfg(test)]
pub(crate) fn tests_seed_2741() -> crate::Core {
    use crate::{Arrival, Blocking, Callback, Core, Dispatch, Fact, Load, Release, Thread};
    let after = |callback: &str, transit| Release::After {
        callback: callback.into(),
        transit: Fact::Known(transit),
    };
    let cb = |name: &str, cost, rank, tail, releases| Callback {
        name: name.into(),
        cost: Fact::Known(cost),
        best: Some(cost),
        releases: vec![releases],
        rank,
        tail,
    };
    let thread = |name: &str, dispatch, callbacks| Thread {
        name: name.into(),
        priority: 2,
        dispatch,
        callbacks,
        missing: vec![],
    };
    let every = Release::Every(Fact::Known(Arrival {
        period: 7000,
        jitter: 3922,
    }));
    Core {
        threads: vec![
            thread(
                "t2",
                Dispatch::Ranked,
                vec![
                    cb("t2/c0", 451, 0, 0, after("t1/c0", 1212)),
                    cb("t2/c1", 46, 2, 0, after("t0/c0", 526)),
                    cb("t2/c2", 1126, 0, 14, after("t1/c0", 0)),
                ],
            ),
            thread(
                "t1",
                Dispatch::AnyOrder,
                vec![cb("t1/c0", 68, 0, 0, after("t0/c1", 202))],
            ),
            thread(
                "t0",
                Dispatch::AnyOrder,
                vec![
                    cb("t0/c0", 255, 2, 0, every),
                    cb("t0/c1", 91, 0, 0, after("t0/c0", 0)),
                ],
            ),
        ],
        loads: vec![Load {
            name: "load0".into(),
            above: None,
            work: Fact::Known((
                41,
                Arrival {
                    period: 10_000,
                    jitter: 4368,
                },
            )),
            also: vec![(
                164,
                Arrival {
                    period: 30_000,
                    jitter: 29_836,
                },
            )],
            after: None,
        }],
        blocking: vec![Blocking {
            name: "section0".into(),
            longest: Fact::Known(608),
        }],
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
        let r = bounds(std::slice::from_ref(&tree), &loads, Some(40_000)).unwrap();
        assert_eq!(r, [vec![9222, 11881, 12691, 14552, 12407, 13299]]);
        // A figure at the horizon is given; one past it is not.
        assert_eq!(
            bounds(std::slice::from_ref(&tree), &loads, Some(14_552)),
            Some(r)
        );
        assert_eq!(bounds(&[tree], &loads, Some(14_551)), None);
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

    /// Condition 1 (#663): a task outside the tree is charged by its
    /// arrivals, and one a message releases while the rounds did not settle
    /// carries a jitter that may still move. Seed 2741 (whose rounds never
    /// settle) with a callback above it: released by a timer, the tree
    /// stands; released by the messages of a callback on another CPU, the
    /// tree is refused and its members say why.
    #[test]
    fn a_task_released_by_a_message_while_unsettled_beside_a_tree_removes_it() {
        use crate::{Arrival, Callback, Core, Fact, Outcome, Release, analyse};
        let every = |period| Release::Every(Fact::Known(Arrival { period, jitter: 0 }));
        let with = |release: Release| {
            let mut core = tests_seed_2741();
            let mut above = core.threads[1].clone();
            above.name = "t3".into();
            above.priority = 3;
            above.callbacks = vec![Callback {
                name: "t3/z".into(),
                cost: Fact::Known(10),
                best: Some(10),
                tail: 0,
                rank: 0,
                releases: vec![release],
            }];
            core.threads.push(above);
            let mut other = core.threads[3].clone();
            other.name = "w".into();
            other.callbacks[0].name = "w/c".into();
            other.callbacks[0].releases = vec![every(50_000)];
            let elsewhere = Core {
                threads: vec![other],
                ..Default::default()
            };
            analyse(&[core, elsewhere]).verdicts.remove(0)
        };
        let member = |v: &&crate::Verdict| v.callback != "t3/z";
        let timer = with(every(50_000));
        assert!(
            timer
                .iter()
                .filter(member)
                .all(|v| v.shares.iter().any(|s| s.name.starts_with(TREE))),
            "control: the tree stands beside a timer: {timer:#?}"
        );
        let message = with(Release::After {
            callback: "w/c".into(),
            transit: Fact::Known(0),
        });
        let mut lost = 0;
        for v in message.iter().filter(member) {
            assert!(!v.shares.iter().any(|s| s.name.starts_with(TREE)), "{v:?}");
            if !matches!(v.outcome, Outcome::Bounded(_)) {
                lost += 1;
                assert!(
                    v.shares
                        .iter()
                        .any(|s| s.name.starts_with(NO_TREE) && s.name.contains("did not settle")),
                    "{v:?}"
                );
            }
        }
        assert!(lost >= 5, "members left with no bound: {lost}");
    }

    /// A callback above seed 2741's tree that several streams release.
    /// Two timers share its queue, which ros-contract v0.3.101 covers (#235):
    /// the tree stands, as with one timer. A timer and a message do not: no
    /// period states the message's releases, the tree is removed, and the
    /// members only it bounded name why.
    #[test]
    fn a_callback_of_two_streams_beside_a_tree_removes_it_only_where_one_is_a_message() {
        use crate::{Arrival, Callback, Fact, Outcome, Release, analyse};
        let timer = |k: u64| {
            Release::Every(Fact::Known(Arrival {
                period: 50_000 + 10_000 * k,
                jitter: 0,
            }))
        };
        let with = |releases: Vec<Release>| {
            let mut core = tests_seed_2741();
            let mut above = core.threads[1].clone();
            above.name = "t3".into();
            above.priority = 3;
            above.callbacks.clear();
            core.threads.push(above);
            core.threads[3].callbacks.push(Callback {
                name: "t3/z".into(),
                cost: Fact::Known(10),
                best: Some(10),
                tail: 0,
                rank: 0,
                releases,
            });
            analyse(std::slice::from_ref(&core)).verdicts.remove(0)
        };
        let member = |v: &crate::Verdict| v.callback != "t3/z";
        let stands = |vs: &[crate::Verdict]| {
            vs.iter().filter(|v| member(v)).all(|v| {
                matches!(v.outcome, Outcome::Bounded(_))
                    && v.shares.iter().any(|s| s.name.starts_with(TREE))
            })
        };
        let one = with(vec![timer(0)]);
        assert!(stands(&one), "the tree stands with one timer: {one:#?}");
        let two = with(vec![timer(0), timer(1)]);
        assert!(
            stands(&two),
            "the tree stands with two timers on one queue: {two:#?}"
        );
        let mixed = with(vec![
            timer(0),
            Release::After {
                callback: "t0/c0".into(),
                transit: Fact::Known(0),
            },
        ]);
        let mut lost = 0;
        for v in mixed.iter().filter(|v| member(v)) {
            assert!(!v.shares.iter().any(|s| s.name.starts_with(TREE)), "{v:?}");
            if !matches!(v.outcome, Outcome::Bounded(_)) {
                lost += 1;
                assert!(
                    v.shares.iter().any(|s| s.name.starts_with(NO_TREE)
                        && s.name.contains("one or more of them messages")),
                    "{v:?}"
                );
            }
        }
        assert!(lost >= 5, "members left with no bound: {lost}");
    }

    /// A timer that releases nothing on its CPU is no tree: its own verdict
    /// stands, with no tree share.
    #[test]
    fn a_timer_alone_is_no_tree() {
        use crate::analyse;
        let mut core = tests_seed_2741();
        core.threads.clear();
        let mut t = tests_seed_2741().threads[2].clone();
        t.callbacks.truncate(1);
        core.threads.push(t);
        let v = &analyse(std::slice::from_ref(&core)).verdicts[0];
        assert!(
            v.iter()
                .all(|v| !v.shares.iter().any(|s| s.name.starts_with(TREE))),
            "{v:?}"
        );
    }

    /// A load that delays only threads below the tree's is not charged to
    /// it: seed 2741's figures fall when its load sits below them.
    #[test]
    fn a_load_below_the_tree_is_not_charged() {
        use crate::{Outcome, analyse};
        let figure = |above: Option<i32>| {
            let mut core = tests_seed_2741();
            core.loads[0].above = above;
            let v = analyse(std::slice::from_ref(&core)).verdicts.remove(0);
            let t = v.iter().find(|v| v.callback == "t2/c0").unwrap();
            assert!(t.shares.iter().any(|s| s.name.starts_with(TREE)), "{t:?}");
            match t.outcome {
                Outcome::Bounded(x) => x,
                ref o => panic!("{o:?}"),
            }
        };
        assert!(figure(Some(1)) < figure(None));
        assert_eq!(
            figure(Some(2)),
            figure(None),
            "a load at the tree's priority is"
        );
    }

    /// Loads of the whole CPU or more have no window of their own: the tree
    /// is refused, naming it.
    #[test]
    fn loads_of_the_whole_cpu_refuse_the_tree() {
        use crate::{Arrival, Fact, analyse};
        let mut core = tests_seed_2741();
        core.loads[0].work = Fact::Known((
            10_000,
            Arrival {
                period: 10_000,
                jitter: 0,
            },
        ));
        core.loads[0].also.clear();
        let v = analyse(std::slice::from_ref(&core)).verdicts.remove(0);
        assert!(
            !v.iter()
                .any(|v| v.shares.iter().any(|s| s.name.starts_with(TREE)))
        );
        assert!(
            v.iter().any(|v| v
                .shares
                .iter()
                .any(|s| s.name.starts_with(NO_TREE) && s.name.contains("loads' own window"))),
            "{v:#?}"
        );
    }

    /// A tree of callbacks that cost nothing settles at 0, which is no
    /// bound: the tree is not used, and a verdict already bounded is left
    /// with no note.
    #[test]
    fn a_tree_that_settles_at_zero_is_not_used() {
        use crate::{Fact, Outcome, analyse};
        let mut core = tests_seed_2741();
        for cb in core.threads.iter_mut().flat_map(|t| &mut t.callbacks) {
            cb.cost = Fact::Known(0);
            cb.best = Some(0);
            cb.tail = 0;
        }
        core.loads.clear();
        core.blocking.clear();
        let v = analyse(std::slice::from_ref(&core)).verdicts.remove(0);
        for v in &v {
            assert!(!v.shares.iter().any(|s| s.name.starts_with(TREE)), "{v:?}");
            if matches!(v.outcome, Outcome::Bounded(_)) {
                assert!(
                    !v.shares.iter().any(|s| s.name.starts_with(NO_TREE)),
                    "{v:?}"
                );
            }
        }
    }

    /// Condition 1's other half: where the rounds settled, a task released
    /// by a message is charged by its arrivals as seen from outside, and the
    /// tree stands. Seed 32 of the tree attack, with a callback above it
    /// released by a timer's messages on another CPU.
    #[test]
    fn a_task_released_by_a_message_beside_a_tree_is_charged_where_the_rounds_settled() {
        use crate::{Arrival, Callback, Core, Dispatch, Fact, Outcome, Release, Thread, analyse};
        let cb = |name: &str, cost, rank, release| Callback {
            name: name.into(),
            cost: Fact::Known(cost),
            best: Some(cost),
            tail: 0,
            rank,
            releases: vec![release],
        };
        let thread = |name: &str, priority, dispatch, callbacks| Thread {
            name: name.into(),
            priority,
            dispatch,
            callbacks,
            missing: vec![],
        };
        let every = |period, jitter| Release::Every(Fact::Known(Arrival { period, jitter }));
        let tree = tests_seed_32();
        let other = Core {
            threads: vec![thread(
                "w",
                1,
                Dispatch::AnyOrder,
                vec![cb("w/c", 10, 0, every(20_000, 0))],
            )],
            ..Default::default()
        };
        let a = analyse(&[tree, other]);
        assert!(
            !a.verdicts
                .iter()
                .flatten()
                .any(|v| v.outcome == Outcome::Unsettled)
        );
        assert!(
            a.verdicts[0]
                .iter()
                .any(|v| v.shares.iter().any(|s| s.name.starts_with(TREE))),
            "{:#?}",
            a.verdicts[0]
        );
    }
}
