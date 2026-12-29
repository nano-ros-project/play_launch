//! A pool of executor workers on several CPUs (#35, case 2), simulated a
//! time unit at a time, to attack an analysis with.
//!
//! The pool is rclcpp's `MultiThreadedExecutor` as [`super::Pool`] describes
//! it, with each worker a thread of its own: one holds the executor's lock and
//! waits for work, the others wait for the lock in turn. Beside the pool each
//! CPU has threads of its own, scheduled by fixed priority under `SCHED_FIFO`:
//! the most urgent thread with work runs, and among equals the one that was
//! running goes on, then the one that has waited longest (a preempted thread
//! keeps its place at the head).
//!
//! A thread beside the pool can be a section ([`Other::section`]) that runs to
//! its end once started.
//!
//! A thread beside the pool released by a timer can sleep as an executor does
//! (#336, [`Other::setup`]): after each run it reads the clock, works for
//! `setup` at its own priority, and then waits for the time that was left
//! until its next timer when it read the clock. What runs in between makes it
//! wake that much past the timer's time. A missed tick is skipped, as
//! `rcl_timer_call` does. Its response is timed from its timer's time.
//!
//! Workers are [`Placement::Pinned`], one CPU each, or [`Placement::Free`] on
//! every CPU, with Linux's late placement (#407): a worker that waits goes to
//! a free CPU other than its last only once it has waited `lag`.

use super::Random;
use crate::{Arrival, Ns};
use std::collections::VecDeque;

/// A thread of one CPU beside the pool, released periodically.
#[derive(Debug, Clone)]
pub struct Other {
    pub cpu: usize,
    pub priority: i32,
    pub cost: Ns,
    pub arrival: Arrival,
    /// A section nothing preempts once it has started: a kernel section, or a
    /// lock that raises its holder. It blocks a more urgent thread that wakes
    /// on its CPU.
    pub section: bool,
    /// Released by each end of the pool's callback `.0`, at most `.1` after it
    /// (a message, #525), instead of by `arrival`.
    pub after: Option<(usize, Ns)>,
    /// Released too by each end of these pool callbacks, at most `.1` after
    /// it: several streams (#236), beside `after` or beside `arrival`.
    pub also: Vec<(usize, Ns)>,
    /// Released by a timer of period `arrival.period`, each wake-up late by
    /// up to `arrival.jitter` (#549), slept for as an executor does: from reading the clock to its wait it
    /// works this long. 0: it waits until a point in time and is never late.
    /// Only with neither `after` nor `also`.
    pub setup: Ns,
}

/// One callback the pool runs.
#[derive(Debug, Clone)]
pub struct Work {
    /// Its mutually exclusive group.
    pub group: usize,
    pub cost: Ns,
    pub arrival: Arrival,
    /// Released by each end of a job of other thread `.0`, at most `.1` after
    /// it (a message, #525), instead of by `arrival`.
    pub after: Option<(usize, Ns)>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Placement {
    /// Worker `i` runs only on CPU `cpus[i]`.
    Pinned(Vec<usize>),
    /// Every worker on every CPU; a waiting one moves to a free CPU other than
    /// its last only after waiting this long (#407). 0 is an ideal scheduler.
    Free { lag: Ns },
}

#[derive(Debug, Clone)]
pub struct System {
    pub cpus: usize,
    pub others: Vec<Other>,
    /// The workers' priority.
    pub priority: i32,
    pub workers: usize,
    pub placement: Placement,
    pub work: Vec<Work>,
    /// The steps of [`super::Pool`].
    pub take: Ns,
    /// When a callback ends, rclcpp triggers the executor's guard condition:
    /// the waiting worker wakes and rebuilds its wait set, and takes a run of a
    /// free group it finds then, else waits again. With no worker waiting the
    /// condition stays triggered, and the next to wait looks at once.
    pub look: Ns,
    pub release: Ns,
    pub enter: Ns,
}

/// What a run of [`simulate`] saw.
#[derive(Debug, Clone, Default)]
pub struct Seen {
    /// The longest response of each callback, from release to its end.
    pub longest: Vec<Ns>,
    /// The longest response of each other thread.
    pub others: Vec<Ns>,
    /// How many runs each other thread ended.
    pub runs: Vec<usize>,
    /// The latest a message each other thread sent into the pool was
    /// released, from the time its run counts from (for a timer, its tick)
    /// (#549).
    pub sent: Vec<Ns>,
    /// The most callbacks seen running at one instant.
    pub most_at_once: usize,
    /// Whether two runs of one group were ever seen running at once.
    pub group_overlap: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    /// Waiting for the lock.
    Blocked,
    /// Holding the lock, waiting for work.
    Waiter,
    Taking(Ns),
    /// Woken by the guard condition a callback's end triggered.
    Looking(Ns),
    /// Running a run of callback `.0`, released at `.1`, `.2` left.
    Running(usize, Ns, Ns),
    Releasing(Ns),
    Entering(Ns),
}

impl State {
    fn runnable(self) -> bool {
        !matches!(self, State::Blocked | State::Waiter)
    }
}

/// Release times over `length`: as early as the arrival allows (`dense`), or
/// random within it.
fn releases(a: Arrival, dense: bool, length: Ns, r: &mut Random) -> VecDeque<Ns> {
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
        last = last.max(nominal + late);
        out.push_back(last);
        nominal += a.period;
        if !dense && r.below(4) == 0 {
            nominal += r.below(a.period);
        }
    }
    out
}

/// How late a timer's wake-up is: its jitter at once (`dense`), else
/// anything up to it.
fn wake_late(jitter: Ns, dense: bool, r: &mut Random) -> Ns {
    if dense { jitter } else { r.below(jitter + 1) }
}

/// The executor of a thread released by a timer with a setup.
#[derive(Debug, Clone, Copy)]
struct Timer {
    /// Its next timer's time.
    due: Ns,
    at: Sleep,
    /// How late its next wake-up is past `Sleep::Until`'s time.
    extra: Ns,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Sleep {
    /// Asleep until then.
    Until(Ns),
    /// Running a job.
    Running,
    /// From reading the clock, at `read`, to its wait: `left` of work.
    Setup { read: Ns, left: Ns },
}

/// One schedulable thread at an instant: `(priority, was running, waiting
/// since, which)`.
type Candidate = (i32, bool, Ns, Thread);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Thread {
    Other(usize),
    Worker(usize),
}

pub fn simulate(s: &System, dense: bool, length: Ns, r: &mut Random) -> Seen {
    assert!(s.workers > 0 && s.cpus > 0);
    // Each step takes at least the unit it is run in.
    assert!(
        s.take > 0 && s.look > 0 && s.release > 0 && s.enter > 0,
        "steps of at least 1"
    );
    if let Placement::Pinned(cpus) = &s.placement {
        assert_eq!(cpus.len(), s.workers);
        assert!(cpus.iter().all(|&c| c < s.cpus));
    }
    let mut other_rel: Vec<VecDeque<Ns>> = s
        .others
        .iter()
        .map(|o| match o.after {
            Some(_) => VecDeque::new(),
            None if o.setup > 0 => VecDeque::new(),
            None => releases(o.arrival, dense, length, r),
        })
        .collect();
    for o in &s.others {
        assert!(
            o.setup == 0 || (o.after.is_none() && o.also.is_empty()),
            "a thread with a setup is released by its timer only"
        );
    }
    // A thread with a setup: its next timer's time, and where its executor is.
    let mut timer: Vec<Timer> = s
        .others
        .iter()
        .map(|o| {
            let due = if dense { 0 } else { r.below(o.arrival.period) };
            Timer {
                due,
                at: Sleep::Until(due),
                extra: wake_late(o.arrival.jitter, dense, r),
            }
        })
        .collect();
    let mut work_rel: Vec<VecDeque<Ns>> = s
        .work
        .iter()
        .map(|w| match w.after {
            Some(_) => VecDeque::new(),
            None => releases(w.arrival, dense, length, r),
        })
        .collect();
    // A message arrives within its transit of its sender's end: at once, at
    // the latest, or anywhere between.
    let transit = |most: Ns, r: &mut Random| match r.below(3) {
        0 => 0,
        1 => most,
        _ => r.below(most + 1),
    };
    let send = |rel: &mut VecDeque<Ns>, at: Ns| {
        let i = rel.partition_point(|&x| x <= at);
        rel.insert(i, at);
    };
    // The pool's callbacks that ended in the last unit.
    let mut ended: Vec<usize> = Vec::new();
    // Jobs of the other threads: (release, left).
    let mut other_jobs: Vec<VecDeque<(Ns, Ns)>> = vec![VecDeque::new(); s.others.len()];
    // Runs of the callbacks released and not taken: (release, callback).
    let mut waiting: Vec<(Ns, usize)> = Vec::new();
    let mut state = vec![State::Blocked; s.workers];
    state[0] = State::Waiter;
    let mut lock_queue: VecDeque<usize> = (1..s.workers).collect();
    let mut lock_held = true;
    let mut guard = false;
    let mut busy = vec![0usize; s.work.iter().map(|w| w.group + 1).max().unwrap_or(0)];
    // Where each worker last ran, and since when it has waited for a CPU.
    let mut last_cpu: Vec<Option<usize>> = match &s.placement {
        Placement::Pinned(c) => c.iter().map(|&c| Some(c)).collect(),
        Placement::Free { .. } => vec![None; s.workers],
    };
    let mut worker_since = vec![0; s.workers];
    // Since when each worker has had work and no CPU.
    let mut unplaced: Vec<Option<Ns>> = vec![None; s.workers];
    let mut other_since = vec![0; s.others.len()];
    let mut running: Vec<Option<Thread>> = vec![None; s.cpus];
    let mut seen = Seen {
        longest: vec![0; s.work.len()],
        others: vec![0; s.others.len()],
        runs: vec![0; s.others.len()],
        sent: vec![0; s.others.len()],
        ..Seen::default()
    };
    let prefer: Vec<u64> = (0..s.workers + s.others.len())
        .map(|_| r.below(1000))
        .collect();
    let mut now: Ns = 0;
    loop {
        // A timer's executor wakes: a tick that is due runs, timed from the
        // tick; a missed one is skipped.
        for (i, o) in s.others.iter().enumerate() {
            if o.setup == 0 {
                continue;
            }
            let t = &mut timer[i];
            if let Sleep::Until(at) = t.at
                && at + t.extra <= now
            {
                t.extra = wake_late(o.arrival.jitter, dense, r);
                if t.due <= now && t.due < length {
                    if other_jobs[i].is_empty() {
                        other_since[i] = now;
                    }
                    other_jobs[i].push_back((t.due, o.cost));
                    while t.due <= now {
                        t.due += o.arrival.period;
                    }
                    t.at = Sleep::Running;
                } else {
                    t.at = Sleep::Until(t.due);
                }
            }
        }
        // Releases.
        for (i, rel) in other_rel.iter_mut().enumerate() {
            while rel.front().is_some_and(|&at| at <= now) {
                let at = rel.pop_front().unwrap();
                if other_jobs[i].is_empty() {
                    other_since[i] = now;
                }
                other_jobs[i].push_back((at, s.others[i].cost));
            }
        }
        for (i, rel) in work_rel.iter_mut().enumerate() {
            while rel.front().is_some_and(|&at| at <= now) {
                waiting.push((rel.pop_front().unwrap(), i));
            }
        }
        // The waiter wakes for a run of a free group.
        for w in 0..s.workers {
            if state[w] == State::Waiter && waiting.iter().any(|&(_, c)| busy[s.work[c].group] == 0)
            {
                state[w] = State::Taking(s.take);
                worker_since[w] = now;
            }
        }
        let done = now >= length
            && other_jobs.iter().all(VecDeque::is_empty)
            && waiting.is_empty()
            && state.iter().all(|w| !matches!(w, State::Running(..)));
        if done || now > length * 4 {
            return seen;
        }
        // Who runs where.
        let mut cands: Vec<Candidate> = Vec::new();
        for (i, jobs) in other_jobs.iter().enumerate() {
            if !jobs.is_empty() || matches!(timer[i].at, Sleep::Setup { .. }) {
                let t = Thread::Other(i);
                let was = running[s.others[i].cpu] == Some(t);
                // A started section goes on, whatever wakes beside it. A job
                // not yet begun is not started: it is a new section, which a
                // more urgent thread waiting on the CPU goes before.
                let begun = jobs.front().is_some_and(|j| j.1 < s.others[i].cost)
                    || matches!(timer[i].at, Sleep::Setup { left, .. } if left < s.others[i].setup);
                let p = if was && begun && s.others[i].section {
                    i32::MAX
                } else {
                    s.others[i].priority
                };
                cands.push((p, was, other_since[i], t));
            }
        }
        for (w, st) in state.iter().enumerate() {
            if st.runnable() {
                let t = Thread::Worker(w);
                let was = running.contains(&Some(t));
                cands.push((s.priority, was, worker_since[w], t));
            }
        }
        cands.sort_by_key(|&(p, was, since, t)| {
            let k = match t {
                Thread::Other(i) => s.workers + i,
                Thread::Worker(w) => w,
            };
            (
                std::cmp::Reverse(p),
                std::cmp::Reverse(was),
                since,
                prefer[k],
            )
        });
        // In that order each takes its CPU, or a free worker a free one: its
        // last, or after waiting `lag` for a CPU any (#407).
        let mut on: Vec<Option<Thread>> = vec![None; s.cpus];
        for &(_, _, _, t) in &cands {
            let cpu = match t {
                Thread::Other(i) => Some(s.others[i].cpu).filter(|&c| on[c].is_none()),
                Thread::Worker(w) => match &s.placement {
                    Placement::Pinned(c) => Some(c[w]).filter(|&c| on[c].is_none()),
                    Placement::Free { lag } => {
                        let waited = now - unplaced[w].unwrap_or(now) >= *lag;
                        last_cpu[w].filter(|&c| on[c].is_none()).or_else(|| {
                            (0..s.cpus)
                                .find(|&c| on[c].is_none())
                                .filter(|_| last_cpu[w].is_none() || waited)
                        })
                    }
                },
            };
            if let Some(c) = cpu {
                on[c] = Some(t);
            }
        }
        for (w, st) in state.iter().enumerate() {
            let placed = on.contains(&Some(Thread::Worker(w)));
            unplaced[w] = match (st.runnable(), placed) {
                (true, false) => Some(unplaced[w].unwrap_or(now)),
                _ => None,
            };
        }
        // One time unit of each.
        let mut at_once = 0;
        let mut groups_now = vec![0usize; busy.len()];
        for (c, t) in on.iter().enumerate() {
            match *t {
                Some(Thread::Other(i)) if matches!(timer[i].at, Sleep::Setup { .. }) => {
                    let Sleep::Setup { read, left } = timer[i].at else {
                        unreachable!()
                    };
                    timer[i].at = if left > 1 {
                        Sleep::Setup {
                            read,
                            left: left - 1,
                        }
                    } else {
                        // It waits for what was left when it read the clock.
                        other_since[i] = now + 1;
                        Sleep::Until(now + 1 + timer[i].due.saturating_sub(read))
                    };
                }
                Some(Thread::Other(i)) => {
                    let job = other_jobs[i].front_mut().unwrap();
                    job.1 -= 1;
                    if job.1 == 0 {
                        let (at, _) = other_jobs[i].pop_front().unwrap();
                        let job_at = at;
                        seen.others[i] = seen.others[i].max(now + 1 - at);
                        seen.runs[i] += 1;
                        other_since[i] = now + 1;
                        // Its executor reads the clock and sets up its wait.
                        if s.others[i].setup > 0 {
                            timer[i].at = Sleep::Setup {
                                read: now + 1,
                                left: s.others[i].setup,
                            };
                        }
                        for (w, work) in s.work.iter().enumerate() {
                            if let Some((from, most)) = work.after
                                && from == i
                                && now < length
                            {
                                let at = now + 1 + transit(most, r);
                                seen.sent[i] = seen.sent[i].max(at - job_at);
                                send(&mut work_rel[w], at);
                            }
                        }
                    }
                }
                Some(Thread::Worker(w)) => {
                    last_cpu[w] = Some(c);
                    if let State::Running(cb, ..) = state[w] {
                        at_once += 1;
                        groups_now[s.work[cb].group] += 1;
                    }
                    step(
                        s,
                        w,
                        now,
                        &mut state,
                        &mut waiting,
                        &mut busy,
                        &mut lock_queue,
                        &mut lock_held,
                        &mut guard,
                        &mut worker_since,
                        &mut seen,
                        &mut ended,
                        r,
                    );
                }
                None => {}
            }
        }
        for cb in ended.drain(..) {
            for (i, o) in s.others.iter().enumerate() {
                for &(from, most) in o.after.iter().chain(&o.also) {
                    if from == cb && now < length {
                        let at = now + 1 + transit(most, r);
                        send(&mut other_rel[i], at);
                    }
                }
            }
        }
        seen.most_at_once = seen.most_at_once.max(at_once);
        seen.group_overlap |= groups_now.iter().any(|&g| g > 1);
        running = on;
        now += 1;
    }
}

/// One time unit of worker `w`'s step, and what follows when it ends.
#[allow(clippy::too_many_arguments)]
fn step(
    s: &System,
    w: usize,
    now: Ns,
    state: &mut [State],
    waiting: &mut Vec<(Ns, usize)>,
    busy: &mut [usize],
    lock_queue: &mut VecDeque<usize>,
    lock_held: &mut bool,
    guard: &mut bool,
    since: &mut [Ns],
    seen: &mut Seen,
    ended: &mut Vec<usize>,
    r: &mut Random,
) {
    let end = now + 1;
    let left = |n: Ns| n.saturating_sub(1);
    state[w] = match state[w] {
        State::Taking(n) => State::Taking(left(n)),
        State::Looking(n) => State::Looking(left(n)),
        State::Running(cb, at, n) => State::Running(cb, at, left(n)),
        State::Releasing(n) => State::Releasing(left(n)),
        State::Entering(n) => State::Entering(left(n)),
        other => other,
    };
    // A step that ended, and what it starts.
    loop {
        state[w] = match state[w] {
            State::Taking(0) | State::Looking(0) => {
                let free: Vec<usize> = (0..waiting.len())
                    .filter(|&i| busy[s.work[waiting[i].1].group] == 0)
                    .collect();
                if free.is_empty() {
                    State::Waiter
                } else {
                    let (at, cb) = waiting.swap_remove(free[r.below(free.len() as u64) as usize]);
                    busy[s.work[cb].group] += 1;
                    // The lock goes to the next worker waiting for it.
                    match lock_queue.pop_front() {
                        Some(next) => {
                            state[next] = State::Entering(s.enter);
                            since[next] = end;
                        }
                        None => *lock_held = false,
                    }
                    State::Running(cb, at, s.work[cb].cost)
                }
            }
            State::Running(cb, at, 0) => {
                seen.longest[cb] = seen.longest[cb].max(end - at);
                busy[s.work[cb].group] -= 1;
                ended.push(cb);
                // The guard condition wakes the waiting worker to look, or
                // stays triggered for the next to wait.
                match state.iter().position(|&x| x == State::Waiter) {
                    Some(v) => {
                        state[v] = State::Looking(s.look);
                        since[v] = end;
                    }
                    None => *guard = true,
                }
                State::Releasing(s.release)
            }
            State::Releasing(0) => {
                if *lock_held {
                    lock_queue.push_back(w);
                    State::Blocked
                } else {
                    *lock_held = true;
                    State::Entering(s.enter)
                }
            }
            State::Entering(0) if std::mem::take(guard) => State::Looking(s.look),
            State::Entering(0) => State::Waiter,
            other => {
                state[w] = other;
                return;
            }
        };
        if !state[w].runnable() {
            return;
        }
    }
}
