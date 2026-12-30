//! How a multi-threaded executor picks its next callback, as a model the
//! container's dispatch is pinned against (#572, ros-contract #172).
//!
//! [`Rule::Fair`] is rclcpp#2702's rule, which play_launch_container's
//! `PinnedExecutor` runs: a ready entity skipped because a busy member of its
//! own mutually exclusive group holds the group is remembered, in the order
//! of its skips, and runs before any other entity of its group once the group
//! is free. [`Rule::Stock`] is rclcpp's own before it: the first ready entity
//! of a free group, in wait-set order, every time, which can pass over one
//! for ever (Teper et al., IEEE TCAD 2024).
//!
//! Three things use it: [`Executor`], the rule, checked exhaustively over
//! small systems ([`check_small`]); and [`replay`], which reads a trace the
//! container's `test_fair_dispatch` writes and checks the run against the
//! rule: every take of a group with skipped entities is the oldest skip, no
//! worker waits while a released job of a free group waits past a tolerance,
//! and at most three wakes per run, plus one. ros-contract's pool case may
//! state `dispatch: "work-conserving"` only for a dispatch pinned this way,
//! and names the test (`pinned_by`).

use std::collections::{BTreeMap, BTreeSet, VecDeque};

/// The rule an executor picks by.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Rule {
    Fair,
    Stock,
}

/// An executor's state between picks: the wait result its workers share
/// (the ready entities of free groups when the last wait returned, in
/// wait-set order, each with its group, less those taken), and, under the
/// fair rule, each group's skipped entities, oldest first, in the order the
/// groups were first blocked (rclcpp#2702's `blocked_groups`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Executor {
    pub rule: Rule,
    result: Vec<(usize, usize)>,
    blocked: Vec<(usize, VecDeque<usize>)>,
}

impl Executor {
    pub fn new(rule: Rule) -> Self {
        Executor {
            rule,
            result: Vec::new(),
            blocked: Vec::new(),
        }
    }

    /// The entities of `group` waiting to run first.
    pub fn waiting(&self, group: usize) -> Vec<usize> {
        self.blocked
            .iter()
            .find(|(g, _)| *g == group)
            .map(|(_, q)| q.iter().copied().collect())
            .unwrap_or_default()
    }

    fn skip(&mut self, e: usize, g: usize) {
        match self.blocked.iter_mut().find(|(h, _)| *h == g) {
            Some((_, q)) if !q.contains(&e) => q.push_back(e),
            Some(_) => {}
            None => self.blocked.push((g, VecDeque::from([e]))),
        }
    }

    /// The oldest blocked entity of a group that is free again.
    fn blocked_first(&mut self, busy: &BTreeSet<usize>) -> Option<usize> {
        let at = self
            .blocked
            .iter()
            .position(|(g, q)| !busy.contains(g) && !q.is_empty())?;
        let e = self.blocked[at].1.pop_front();
        if self.blocked[at].1.is_empty() {
            self.blocked.remove(at);
        }
        e
    }

    /// From the wait result: the first entity of a free group, in its order.
    /// The fair rule takes a group's blocked entities first; an entity it
    /// passes over because its group is busy is skipped, and remembered.
    fn take_from_result(&mut self, busy: &BTreeSet<usize>) -> Option<usize> {
        if self.rule == Rule::Fair
            && let Some(e) = self.blocked_first(busy)
        {
            self.result.retain(|&(x, _)| x != e);
            return Some(e);
        }
        let at = self.result.iter().position(|(_, g)| !busy.contains(g))?;
        Some(self.result.remove(at).0)
    }

    /// What a worker takes. It takes from the wait result; finding nothing
    /// there, it waits, and the wait returns `ready()`: the ready entities of
    /// free groups, in wait-set order (a busy group is left out of the wait,
    /// rclcpp#3395). The stock rule drops what the old result held; the fair
    /// one remembers each entity left in it, whose group was busy, as
    /// skipped, and leaves the skipped out of the new result.
    pub fn take(
        &mut self,
        busy: &BTreeSet<usize>,
        ready: impl FnOnce() -> Vec<(usize, usize)>,
    ) -> Option<usize> {
        if let Some(e) = self.take_from_result(busy) {
            return Some(e);
        }
        let left = std::mem::take(&mut self.result);
        if self.rule == Rule::Fair {
            for (e, g) in left {
                self.skip(e, g);
            }
        }
        let skipped: BTreeSet<usize> = self
            .blocked
            .iter()
            .flat_map(|(_, q)| q.iter().copied())
            .collect();
        self.result = ready()
            .into_iter()
            .filter(|(e, g)| !busy.contains(g) && !skipped.contains(e))
            .collect();
        self.take_from_result(busy)
    }
}

/// What [`check_small`] found against the rule's two properties.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Small {
    /// Systems run.
    pub runs: usize,
    /// A step at which a worker took nothing while an entity of a free group
    /// was ready.
    pub idle: Option<String>,
    /// An always-ready entity that waited for more than `2 (n - 1)` runs of
    /// its group of `n`: once per other member in the wait result it missed,
    /// and once more in the next, where it may come last.
    pub starved: Option<String>,
    /// The most runs of its group an always-ready entity waited for between
    /// two of its own.
    pub overtaken: usize,
}

/// Every system of up to `entities` always-ready entities in up to that many
/// groups, every wait-set order of them (a permutation per step, from a
/// bounded set), on up to `workers` workers, each run lasting one or two
/// steps, for `steps` steps. An always-ready entity is the hardest case for
/// starvation: whenever its group frees, every member competes.
pub fn check_small(rule: Rule, entities: usize, workers: usize, steps: usize) -> Small {
    let mut out = Small::default();
    for n in 1..=entities {
        // Each entity's group, as a restricted growth string (no relabelling
        // of the same partition twice).
        for groups in partitions(n) {
            for w in 1..=workers {
                for lengths in 0..(1usize << n) {
                    let length = |e: usize| 1 + ((lengths >> e) & 1);
                    for order in 0..orders(n) {
                        run_small(rule, &groups, w, &length, order, steps, &mut out);
                    }
                }
            }
        }
    }
    out
}

fn partitions(n: usize) -> Vec<Vec<usize>> {
    let mut out = vec![vec![0]];
    for _ in 1..n {
        out = out
            .into_iter()
            .flat_map(|p| {
                let top = *p.iter().max().unwrap();
                (0..=top + 1).map(move |g| {
                    let mut q = p.clone();
                    q.push(g);
                    q
                })
            })
            .collect();
    }
    out
}

/// How many wait-set orders a run tries: registration order, its reverse,
/// and a rotation per step.
fn orders(n: usize) -> usize {
    if n > 1 { 3 } else { 1 }
}

fn wait_set(n: usize, order: usize, step: usize) -> Vec<usize> {
    let mut v: Vec<usize> = (0..n).collect();
    match order {
        1 => v.reverse(),
        2 => v.rotate_left(step % n),
        _ => {}
    }
    v
}

fn run_small(
    rule: Rule,
    groups: &[usize],
    workers: usize,
    length: &dyn Fn(usize) -> usize,
    order: usize,
    steps: usize,
    out: &mut Small,
) {
    out.runs += 1;
    let n = groups.len();
    let mut exec = Executor::new(rule);
    // (entity, steps left) per worker.
    let mut running: Vec<Option<(usize, usize)>> = vec![None; workers];
    let mut taken = vec![0usize; n];
    // Runs of its group since an entity's last own run.
    let mut since = vec![0usize; n];
    for step in 0..steps {
        for r in running.iter_mut() {
            if let Some((_, left)) = r {
                *left -= 1;
                if *left == 0 {
                    *r = None;
                }
            }
        }
        for w in 0..workers {
            if running[w].is_some() {
                continue;
            }
            let busy: BTreeSet<usize> = running.iter().flatten().map(|(e, _)| groups[*e]).collect();
            let on: BTreeSet<usize> = running.iter().flatten().map(|(e, _)| *e).collect();
            let ready: Vec<(usize, usize)> = wait_set(n, order, step)
                .into_iter()
                .filter(|e| !on.contains(e))
                .map(|e| (e, groups[e]))
                .collect();
            match exec.take(&busy, || ready.clone()) {
                Some(e) => {
                    for m in 0..n {
                        if m != e && groups[m] == groups[e] {
                            since[m] += 1;
                            out.overtaken = out.overtaken.max(since[m]);
                        }
                    }
                    since[e] = 0;
                    taken[e] += 1;
                    running[w] = Some((e, length(e)));
                }
                None => {
                    let startable = ready.iter().any(|(_, g)| !busy.contains(g));
                    if startable && out.idle.is_none() {
                        out.idle = Some(format!(
                            "groups {groups:?}, {workers} workers, order {order}: worker {w} \
                             idle at step {step} with a free group ready"
                        ));
                    }
                }
            }
        }
    }
    for e in 0..n {
        let members = groups.iter().filter(|&&g| g == groups[e]).count();
        if since[e] > 2 * (members - 1) && out.starved.is_none() {
            out.starved = Some(format!(
                "groups {groups:?}, {workers} workers, order {order}: entity {e} ran {} times, \
                 and waited for {} runs of its group of {members}",
                taken[e], since[e]
            ));
        }
    }
}

/// One line of a trace `test_fair_dispatch` writes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Event {
    pub ns: i64,
    pub worker: u32,
    pub kind: Kind,
    pub entity: String,
    pub group: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Wait,
    Woke,
    Take,
    Done,
    Skip,
    Release,
}

/// A trace's lines (`ns worker kind entity group`, tab-separated).
pub fn parse(text: &str) -> Result<Vec<Event>, String> {
    text.lines()
        .filter(|l| !l.trim().is_empty())
        .enumerate()
        .map(|(i, l)| {
            let f: Vec<&str> = l.split('\t').collect();
            let [ns, worker, kind, entity, group] = f[..] else {
                return Err(format!("line {}: {} fields, not 5", i + 1, f.len()));
            };
            Ok(Event {
                ns: ns.parse().map_err(|e| format!("line {}: {e}", i + 1))?,
                worker: worker.parse().map_err(|e| format!("line {}: {e}", i + 1))?,
                kind: match kind {
                    "wait" => Kind::Wait,
                    "woke" => Kind::Woke,
                    "take" => Kind::Take,
                    "done" => Kind::Done,
                    "skip" => Kind::Skip,
                    "release" => Kind::Release,
                    k => return Err(format!("line {}: kind {k}", i + 1)),
                },
                entity: entity.into(),
                group: group.into(),
            })
        })
        .collect()
}

/// What [`replay`] found in a trace.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Replayed {
    pub takes: usize,
    pub wakes: usize,
    /// A take of a group with skipped entities waiting that was not the
    /// oldest of them.
    pub out_of_order: Vec<String>,
    /// The longest stretch in which a worker waited while a released job of
    /// a free group waited (traces with releases only).
    pub stretch_ns: i64,
    /// Runs of each entity, by entity.
    pub runs: BTreeMap<String, usize>,
}

/// A trace checked against [`Rule::Fair`]: each take of a group whose
/// skipped entities wait is the oldest skip (a skip's group is the group of
/// the entity's takes); the wakes; and, where the trace records releases,
/// the longest stretch in which a worker waited while a job of a free group
/// waited. Jobs are matched to takes in order per entity.
pub fn replay(events: &[Event]) -> Replayed {
    let mut out = Replayed::default();
    let mut group_of: BTreeMap<&str, &str> = BTreeMap::new();
    for e in events {
        if matches!(e.kind, Kind::Take | Kind::Release) && e.group != "0" {
            group_of.insert(&e.entity, &e.group);
        }
    }
    let mut fifo: BTreeMap<&str, VecDeque<&str>> = BTreeMap::new();
    let mut released: BTreeMap<&str, Vec<i64>> = BTreeMap::new();
    let mut taken: BTreeMap<&str, usize> = BTreeMap::new();
    let mut busy: BTreeMap<&str, i32> = BTreeMap::new();
    let mut waiting: BTreeSet<u32> = BTreeSet::new();
    let mut since: Option<i64> = None;
    for e in events {
        match e.kind {
            Kind::Release => released.entry(&e.entity).or_default().push(e.ns),
            Kind::Wait => {
                waiting.insert(e.worker);
            }
            Kind::Woke => {
                waiting.remove(&e.worker);
                out.wakes += 1;
            }
            Kind::Skip => {
                // Jazzy's trace names the group; Humble's skips by handle,
                // and the group is that of the entity's takes.
                let named = (e.group != "0").then_some(e.group.as_str());
                if let Some(g) = named.or_else(|| group_of.get(e.entity.as_str()).copied()) {
                    let q = fifo.entry(g).or_default();
                    if !q.contains(&e.entity.as_str()) {
                        q.push_back(&e.entity);
                    }
                }
            }
            Kind::Take => {
                out.takes += 1;
                *out.runs.entry(e.entity.clone()).or_default() += 1;
                *busy.entry(&e.group).or_default() += 1;
                if released.contains_key(e.entity.as_str()) {
                    *taken.entry(&e.entity).or_default() += 1;
                }
                if let Some(q) = fifo.get_mut(e.group.as_str())
                    && let Some(&head) = q.front()
                {
                    if head == e.entity {
                        q.pop_front();
                    } else if !q.contains(&e.entity.as_str()) {
                        out.out_of_order.push(format!(
                            "at {} ns worker {} took {} of group {} while {} waited first",
                            e.ns, e.worker, e.entity, e.group, head
                        ));
                    } else {
                        out.out_of_order.push(format!(
                            "at {} ns worker {} took {} of group {} ahead of {}, skipped earlier",
                            e.ns, e.worker, e.entity, e.group, head
                        ));
                        q.retain(|x| *x != e.entity);
                    }
                }
            }
            Kind::Done => *busy.entry(&e.group).or_default() -= 1,
        }
        let startable = released.iter().any(|(ent, times)| {
            taken.get(ent).copied().unwrap_or(0) < times.len()
                && group_of
                    .get(ent)
                    .is_none_or(|g| busy.get(g).copied().unwrap_or(0) == 0)
        });
        let now = !waiting.is_empty() && startable;
        match (now, since) {
            (true, None) => since = Some(e.ns),
            (false, Some(s)) => {
                out.stretch_ns = out.stretch_ns.max(e.ns - s);
                since = None;
            }
            _ => {}
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The fair rule leaves no worker idle beside a ready entity of a free
    /// group, and an always-ready entity of a group of `n` waits for at most
    /// `2 (n - 1)` runs of its group (the stated count, two for a group of
    /// two), over every system of up to four entities on up to two workers.
    /// The stock rule starves one: the control, without which the check
    /// could not fail.
    #[test]
    fn the_fair_rule_is_work_conserving_and_starves_nothing() {
        let fair = check_small(Rule::Fair, 4, 2, 24);
        assert!(fair.runs > 1000, "{}", fair.runs);
        assert_eq!(fair.idle, None);
        assert_eq!(fair.starved, None);
        assert!(fair.overtaken <= 6, "{}", fair.overtaken);
        let stock = check_small(Rule::Stock, 4, 2, 24);
        assert_eq!(stock.idle, None, "the stock rule idles no worker either");
        assert!(stock.starved.is_some(), "the control starves one");
    }

    /// rclcpp#2702's own case: two always-ready timers of one group on two
    /// workers, each run outlasting the period. A worker takes one; the
    /// other, finding the group busy, waits; when the group frees both are
    /// ready, and the stock rule takes the first in the wait set every
    /// time. The fair rule alternates.
    #[test]
    fn two_timers_of_one_group_take_turns_under_the_fair_rule() {
        let both = || vec![(0, 7), (1, 7)];
        let mut taken = [[0; 2]; 2];
        for (r, rule) in [Rule::Fair, Rule::Stock].into_iter().enumerate() {
            let mut exec = Executor::new(rule);
            for _ in 0..20 {
                let e = exec.take(&BTreeSet::new(), both).unwrap();
                taken[r][e] += 1;
                // The other worker, while the group runs e.
                assert_eq!(exec.take(&BTreeSet::from([7]), both), None);
            }
        }
        assert_eq!(taken[0], [10, 10]);
        assert_eq!(taken[1], [20, 0]);
    }

    #[test]
    fn a_take_ahead_of_an_older_skip_is_out_of_order() {
        let line = |ns, kind: &str, e: &str| format!("{ns}\t0\t{kind}\t{e}\tg");
        let ok = [
            line(1, "take", "a"),
            line(2, "skip", "b"),
            line(3, "skip", "c"),
            line(4, "done", "a"),
            line(5, "take", "b"),
        ]
        .join("\n");
        assert!(replay(&parse(&ok).unwrap()).out_of_order.is_empty());
        let bad = ok.replace("5\t0\ttake\tb", "5\t0\ttake\tc");
        assert_eq!(replay(&parse(&bad).unwrap()).out_of_order.len(), 1);
        let fresh = ok.replace("5\t0\ttake\tb", "5\t0\ttake\ta");
        assert_eq!(replay(&parse(&fresh).unwrap()).out_of_order.len(), 1);
    }

    #[test]
    fn a_worker_waiting_beside_a_startable_job_is_a_stretch() {
        let t = "0\t0\twait\t0\t0\n10\t0\trelease\te\tg\n50\t0\twoke\t0\t0\n51\t0\ttake\te\tg\n";
        let r = replay(&parse(t).unwrap());
        assert_eq!(r.stretch_ns, 40);
        assert_eq!(r.wakes, 1);
        // Its group busy, it was not startable.
        let held = "0\t1\ttake\tx\tg\n1\t0\twait\t0\t0\n10\t0\trelease\te\tg\n50\t1\tdone\tx\tg\n\
                    50\t0\twoke\t0\t0\n51\t0\ttake\te\tg\n";
        assert_eq!(replay(&parse(held).unwrap()).stretch_ns, 0);
    }
}
