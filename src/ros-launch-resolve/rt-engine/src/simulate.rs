//! A discrete-event simulation of the model in the crate documentation, to
//! attack the analysis with: no response it produces may be longer than the
//! bound.

pub mod cpus;

use crate::{Core, Dispatch, Fact, Ns, Release};
use std::{cmp::Reverse, collections::BTreeMap};

/// Random numbers without a dependency (xorshift64*).
pub struct Random(u64);

impl Random {
    pub fn new(seed: u64) -> Self {
        Self(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    pub fn below(&mut self, n: u64) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) % n.max(1)
    }
}

/// One piece of released work.
#[derive(Clone)]
struct Job {
    released: Ns,
    /// What its response is timed from.
    since: Ns,
    left: Ns,
    thread: usize,
    callback: usize,
    started: bool,
    /// What the job is: a run of a callback, or a step of a [`Pool`]'s workers.
    step: Step,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Step {
    /// A callback's run; for a pooled thread `released` is set once its
    /// callback has ended and the worker goes on with [`Pool::release`].
    Run { releasing: bool },
    /// The worker that waits wakes, rebuilds its wait set and takes a run of a
    /// free group if there is one: woken by a run's release ([`Pool::take`]),
    /// or by a callback's end ([`Pool::look`]).
    Take,
    /// A worker gets the executor's lock and goes back to waiting.
    Enter,
}

/// A thread of [`crate::Dispatch::Pooled`] as rclcpp's `MultiThreadedExecutor`
/// runs it, for [`longest_pooled`]: `workers` threads of the thread's priority
/// on its CPU, one of which holds the executor's lock (`wait_mutex_`) and waits
/// for work while the others wait for the lock. Each run of a callback costs
/// the pool four steps besides the callback: the waiting worker takes it
/// (`take`, then lets the lock go); when it ends, rclcpp triggers the
/// executor's guard condition and the waiting worker wakes to look again
/// (`look`), taking a run it then finds; the worker that ran it signals the
/// executor and asks for the lock (`release`); and a worker that gets the lock
/// goes back to waiting (`enter`). A callback is taken only while no run of its
/// group is in flight.
///
/// The simulator charges these steps and not the callback's `tail`: the tail
/// is what the analysis charges for them, so the two are compared.
#[derive(Debug, Clone)]
pub struct Pool {
    pub workers: u32,
    /// Each callback's mutually exclusive group, in the thread's order.
    pub groups: Vec<usize>,
    pub take: Ns,
    pub look: Ns,
    pub release: Ns,
    pub enter: Ns,
}

/// A pool's state while it runs.
#[derive(Default)]
struct Workers {
    /// A worker holds the lock and waits for work.
    waiter: bool,
    /// A worker got the lock and is on its way back to waiting.
    entering: bool,
    /// Workers waiting for the lock.
    blocked: u32,
    /// Groups with a run taken and not ended.
    busy: std::collections::BTreeSet<usize>,
    /// Runs released and not taken.
    waiting: Vec<Job>,
    /// The waiting worker is awake and on its way to take a run.
    taking: bool,
    /// The guard condition a callback's end triggered with no worker waiting:
    /// the next to wait returns at once and looks.
    guard: bool,
}

/// How the executor inside a thread picks, where [`Dispatch::AnyOrder`] leaves
/// it open.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Picks {
    /// The callbacks ready at a polling point, in registration order, one run
    /// of each, then the next polling point: rclcpp.
    Snapshot,
    /// Any callback, its oldest run.
    AnyCallback,
    /// The callback released last, its oldest run.
    NewestCallback,
    /// Any run, a later one of a callback before an earlier one too.
    Random,
    /// The run released last, the least fair order.
    Newest,
}

impl Picks {
    /// Whether the runs of a callback start in the order they were released, and
    /// messages of one sender arrive in the order they were sent: what
    /// [`crate::Analysis::shorter`] needs. The others are for the window alone.
    pub fn keeps_order(self) -> bool {
        !matches!(self, Picks::Random | Picks::Newest)
    }
}

/// What [`longest_responses`] saw, with the time each piece of work ran.
pub struct Seen {
    pub longest: Vec<Ns>,
    /// The shortest response of each callback, `Ns::MAX` where none ended.
    pub shortest: Vec<Ns>,
    /// Start and length, in order.
    pub ran: Vec<(Ns, Ns)>,
}

impl Seen {
    /// The most work in any window of this length.
    pub fn most_work(&self, window: Ns) -> Ns {
        let mut most = 0;
        for (i, &(from, _)) in self.ran.iter().enumerate() {
            let end = from + window;
            let inside = self.ran[i..].iter().take_while(|(at, _)| *at < end);
            most = most.max(inside.map(|(at, len)| (*len).min(end - at)).sum());
        }
        most
    }
}

/// The longest response of each callback, thread by thread, over `length`, every fact
/// of `core` being known. Releases are as early as the arrivals allow
/// (`dense`), or later by a random time; a message takes its longest time on the
/// way, or a random one. Each blocking section starts just
/// before a random release and cannot be preempted.
pub fn longest_responses(
    core: &Core,
    picks: Picks,
    dense: bool,
    length: Ns,
    random: &mut Random,
) -> Seen {
    longest_from_arrival(core, &[], picks, dense, length, random)
}

/// The same, where the callbacks named in `receivers` are the middleware's
/// receiving threads: what follows one is timed from when the message reached
/// that thread, not from when the thread handed it on (#263). Of equal
/// priority a receiver, like any ready thread, goes before a
/// [`Dispatch::Ranked`] thread that has ended a callback: play_launch's
/// executor yields before it looks for the next (#658).
pub fn longest_from_arrival(
    core: &Core,
    receivers: &[String],
    picks: Picks,
    dense: bool,
    length: Ns,
    random: &mut Random,
) -> Seen {
    simulate(
        core,
        receivers,
        &BTreeMap::new(),
        picks,
        dense,
        length,
        random,
        Replaced::default(),
    )
}

/// The rules this simulator replaced because the kernel and the executor do
/// not behave so (#658). Each made it harsher than the system it models: a
/// test shows a bound exceeded under it and kept under the faithful rule.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Replaced {
    /// At each callback boundary, the thread of equal priority holding the
    /// oldest job goes first, a middleware receiver before a thread that
    /// runs by rank. SCHED_FIFO runs equals in runqueue order instead, and
    /// play_launch's executor yields to every ready equal before each look.
    pub oldest_job_first: bool,
    /// A host load's runs are taken in the pick order, as an executor's are.
    /// A load has no callbacks: its runs go in the order they came.
    pub picks_in_loads: bool,
}

/// [`longest_responses`] under rules the simulator replaced, for the tests
/// that show why (#658).
pub fn longest_responses_replaced(
    core: &Core,
    picks: Picks,
    dense: bool,
    length: Ns,
    random: &mut Random,
    replaced: Replaced,
) -> Seen {
    simulate(
        core,
        &[],
        &BTreeMap::new(),
        picks,
        dense,
        length,
        random,
        replaced,
    )
}

/// [`longest_responses`], where the threads named by index in `pools` are
/// pools of workers ([`Pool`]) and their callbacks' tails are not run.
pub fn longest_pooled(
    core: &Core,
    pools: &BTreeMap<usize, Pool>,
    picks: Picks,
    dense: bool,
    length: Ns,
    random: &mut Random,
) -> Seen {
    simulate(
        core,
        &[],
        pools,
        picks,
        dense,
        length,
        random,
        Replaced::default(),
    )
}

#[allow(clippy::too_many_arguments)]
fn simulate(
    core: &Core,
    receivers: &[String],
    pools: &BTreeMap<usize, Pool>,
    picks: Picks,
    dense: bool,
    length: Ns,
    random: &mut Random,
    replaced: Replaced,
) -> Seen {
    let known = |f: &Fact<Ns>| match f {
        Fact::Known(v) => *v,
        Fact::Missing(what) => panic!("the simulator needs {what}"),
    };
    let n = core.threads.len();
    // SCHED_FIFO's runqueue at each priority (#658): a thread joins its tail
    // when it becomes runnable, keeps its place while it runs or is
    // preempted, and leaves when it has nothing ready. A thread that runs by
    // rank calls `sched_yield()` before each look (play_launch's executor),
    // which puts it at the tail behind every ready thread of its priority, a
    // receiver or not. Reserved threads are not in a `Core`: their executor
    // does not yield. The kernel never picks the thread holding the oldest
    // job, which is what this replaced.
    let mut queued: Vec<Option<u64>> = Vec::new();
    let mut joined: u64 = 0;
    // For `Replaced::oldest_job_first`.
    let receives: Vec<bool> = core
        .threads
        .iter()
        .map(|t| t.callbacks.iter().any(|c| receivers.contains(&c.name)))
        .collect();
    let yields = core.threads.iter().any(|t| t.dispatch == Dispatch::Ranked);
    let mut pending: BTreeMap<(Ns, usize), Job> = BTreeMap::new();
    let mut follows: Vec<(&str, usize, usize, Ns)> = Vec::new();
    let mut stream = |thread, callback, cost: Ns, a: &crate::Arrival, r: &mut Random| {
        let mut nominal = if dense { 0 } else { r.below(a.period) };
        let mut last = 0;
        while nominal < length {
            // The first as late as it may be, the rest on time: the burst that
            // release jitter allows.
            let late = match (dense, nominal) {
                (true, 0) => a.jitter,
                (true, _) if nominal >= a.jitter => 0,
                (true, _) => a.jitter - nominal,
                (false, _) => r.below(a.jitter + 1),
            };
            last = last.max(nominal + late);
            let job = Job {
                released: last,
                since: last,
                left: cost,
                thread,
                callback,
                started: false,
                step: Step::Run { releasing: false },
            };
            pending.insert((last, pending.len()), job);
            nominal += a.period;
            if !dense && r.below(4) == 0 {
                nominal += r.below(a.period);
            }
        }
    };
    let mut priorities: Vec<i32> = core.threads.iter().map(|t| t.priority).collect();
    for (i, t) in core.threads.iter().enumerate() {
        for (j, c) in t.callbacks.iter().enumerate() {
            for r in &c.releases {
                match r {
                    Release::Every(Fact::Known(a)) => {
                        // A run is its callback and then its tail (#234).
                        let tail = if pools.contains_key(&i) { 0 } else { c.tail };
                        stream(i, j, known(&c.cost) + tail, a, random)
                    }
                    Release::Every(Fact::Missing(what)) => panic!("the simulator needs {what}"),
                    Release::After { callback, transit } => {
                        follows.push((callback, i, j, known(transit)));
                    }
                }
            }
        }
    }
    for (i, l) in core.loads.iter().enumerate() {
        let Fact::Known((cost, a)) = &l.work else {
            panic!("the simulator needs every load")
        };
        stream(n + i, 0, *cost, a, random);
        priorities.push(l.above.unwrap_or(i32::MAX));
    }
    let section: Ns = core.blocking.iter().map(|b| known(&b.longest)).sum();
    // Blocking sections, each starting 1 ns before a release while no thread
    // has work: only then can a less urgent activity hold the CPU.
    let mut longest: Vec<Vec<Ns>> = core
        .threads
        .iter()
        .map(|t| vec![0; t.callbacks.len()])
        .collect();
    let mut shortest: Vec<Vec<Ns>> = core
        .threads
        .iter()
        .map(|t| vec![Ns::MAX; t.callbacks.len()])
        .collect();
    let mut ran = Vec::new();
    let mut ready: Vec<Job> = Vec::new();
    let mut batch: Vec<Vec<usize>> = vec![Vec::new(); priorities.len()];
    let mut count = pending.len();
    // When each message stream's last one arrived.
    let mut arrived = vec![0; follows.len()];
    let mut now: Ns = 0;
    let mut workers: BTreeMap<usize, Workers> = pools
        .iter()
        .map(|(&t, p)| {
            assert!(p.workers > 0, "a pool has a worker");
            let w = Workers {
                waiter: true,
                blocked: p.workers - 1,
                ..Workers::default()
            };
            (t, w)
        })
        .collect();
    let arrive = |pending: &mut BTreeMap<(Ns, usize), Job>, ready: &mut Vec<Job>, now: Ns| {
        while let Some(e) = pending.first_entry()
            && e.key().0 <= now
        {
            ready.push(e.remove());
        }
        pending.first_key_value().map(|(k, _)| k.0)
    };
    loop {
        let mut coming = arrive(&mut pending, &mut ready, now);
        if ready.is_empty() {
            let Some(at) = coming else {
                return Seen {
                    longest: longest.concat(),
                    shortest: shortest.concat(),
                    ran,
                };
            };
            now = now.max(at);
            if section > 0 && (dense || random.below(2) == 0) {
                now = now.max((at + section).saturating_sub(1));
            }
            coming = arrive(&mut pending, &mut ready, now);
        }
        // A pooled thread's runs wait to be taken by a worker.
        if !pools.is_empty() {
            let mut i = 0;
            while i < ready.len() {
                let j = &ready[i];
                if pools.contains_key(&j.thread)
                    && j.step == (Step::Run { releasing: false })
                    && !j.started
                {
                    let j = ready.swap_remove(i);
                    workers.get_mut(&j.thread).unwrap().waiting.push(j);
                } else {
                    i += 1;
                }
            }
            for (&t, pool) in pools {
                take(
                    workers.get_mut(&t).unwrap(),
                    pool,
                    t,
                    &mut ready,
                    now,
                    picks,
                    random,
                );
            }
            if ready.is_empty() {
                continue;
            }
        }
        // The runqueue: who has work, and who just became runnable, joining in
        // the order of their oldest work.
        queued.resize(priorities.len(), None);
        let mut oldest: Vec<Option<Ns>> = vec![None; priorities.len()];
        for j in &ready {
            let o = &mut oldest[j.thread];
            *o = Some(o.map_or(j.released, |o| o.min(j.released)));
        }
        let mut joining: Vec<(Ns, usize)> = Vec::new();
        for (t, o) in oldest.iter().enumerate() {
            match (o, queued[t]) {
                (None, _) => queued[t] = None,
                (Some(o), None) => joining.push((*o, t)),
                (Some(_), Some(_)) => {}
            }
        }
        joining.sort_unstable();
        for (_, t) in joining {
            joined += 1;
            queued[t] = Some(joined);
        }
        // The most urgent thread with work; at equal priority the head of the
        // runqueue, which is the one running if it has not yielded.
        let thread = if replaced.oldest_job_first {
            ready
                .iter()
                .max_by_key(|j| {
                    let first = yields && j.thread < n && receives[j.thread];
                    (priorities[j.thread], j.started, first, Reverse(j.released))
                })
                .map(|j| j.thread)
                .expect("not empty")
        } else {
            ready
                .iter()
                .max_by_key(|j| (priorities[j.thread], Reverse(queued[j.thread])))
                .map(|j| j.thread)
                .expect("not empty")
        };
        let running = ready.iter().position(|j| j.thread == thread && j.started);
        let at = running.unwrap_or_else(|| {
            let mine: Vec<usize> = (0..ready.len())
                .filter(|&i| ready[i].thread == thread)
                .collect();
            // Workers of one priority: the one that waited longest. A host
            // load is no executor (#658): its runs have no callbacks to pick
            // among, and run in the order they came, so a pick order is not
            // applied to them.
            if pools.contains_key(&thread) || (thread >= n && !replaced.picks_in_loads) {
                return *mine.iter().min_by_key(|&&i| ready[i].released).unwrap();
            }
            if core
                .threads
                .get(thread)
                .is_some_and(|t| t.dispatch == Dispatch::Ranked)
            {
                let ranks = |i: usize| core.threads[thread].callbacks[ready[i].callback].rank;
                let first = |&&i: &&usize| (ranks(i), Reverse(ready[i].released));
                return *mine.iter().max_by_key(first).unwrap();
            }
            let oldest = |c: usize| {
                let of_it = mine.iter().copied().filter(|&i| ready[i].callback == c);
                of_it.min_by_key(|&i| ready[i].released).unwrap()
            };
            match picks {
                Picks::AnyCallback => {
                    let any = mine[random.below(mine.len() as u64) as usize];
                    oldest(ready[any].callback)
                }
                Picks::NewestCallback => {
                    let last = *mine.iter().max_by_key(|&&i| ready[i].released).unwrap();
                    oldest(ready[last].callback)
                }
                Picks::Random => mine[random.below(mine.len() as u64) as usize],
                Picks::Newest => *mine.iter().max_by_key(|&&i| ready[i].released).unwrap(),
                Picks::Snapshot => {
                    if batch[thread].is_empty() {
                        let mut all: Vec<usize> = mine.iter().map(|&i| ready[i].callback).collect();
                        all.sort_unstable_by(|a, b| b.cmp(a));
                        all.dedup();
                        batch[thread] = all;
                    }
                    oldest(batch[thread].pop().unwrap())
                }
            }
        });
        ready[at].started = true;
        let until = coming.map_or(ready[at].left, |c| ready[at].left.min(c - now));
        ran.push((now, until));
        now += until;
        ready[at].left -= until;
        if ready[at].left == 0 {
            let done = match (pools.get(&ready[at].thread), ready[at].step) {
                (None, _) => ready.swap_remove(at),
                (Some(pool), Step::Run { releasing: false }) => {
                    // The callback ended: its group is free, and the same
                    // worker goes on to signal the executor.
                    let t = ready[at].thread;
                    let group = pool.groups[ready[at].callback];
                    let w = workers.get_mut(&t).unwrap();
                    w.busy.remove(&group);
                    // The guard condition wakes the waiting worker to look
                    // again, whether or not a run waits; with none waiting it
                    // stays triggered for the next.
                    if w.waiter && !w.taking {
                        look(w, pool, t, &mut ready, now);
                    } else {
                        w.guard = true;
                    }
                    ready[at].step = Step::Run { releasing: true };
                    ready[at].left = pool.release;
                    ready[at].clone()
                }
                (Some(pool), step) => {
                    let job = ready.swap_remove(at);
                    let t = job.thread;
                    let w = workers.get_mut(&t).unwrap();
                    let step_job = |step, started| Job {
                        released: now,
                        since: now,
                        left: pool.enter,
                        thread: t,
                        callback: 0,
                        started,
                        step,
                    };
                    match step {
                        Step::Run { .. } => {
                            // It asks for the lock: it waits for it while
                            // another worker holds it, else it takes it.
                            if w.waiter || w.entering {
                                w.blocked += 1;
                            } else {
                                w.entering = true;
                                ready.push(step_job(Step::Enter, true));
                            }
                        }
                        Step::Take => {
                            w.taking = false;
                            // It picks now, from what it finds: a run of a
                            // free group, or nothing, and it waits again.
                            if let Some(mut run) = pick(w, pool, picks, random) {
                                w.busy.insert(pool.groups[run.callback]);
                                w.waiter = false;
                                run.started = true;
                                ready.push(run);
                                // The lock goes to a worker waiting for it.
                                if w.blocked > 0 {
                                    w.blocked -= 1;
                                    w.entering = true;
                                    ready.push(step_job(Step::Enter, false));
                                }
                            }
                        }
                        Step::Enter => {
                            w.entering = false;
                            w.waiter = true;
                            if std::mem::take(&mut w.guard) {
                                look(w, pool, t, &mut ready, now);
                            }
                        }
                    }
                    take(w, pool, t, &mut ready, now, picks, random);
                    continue;
                }
            };
            if done.thread >= n {
                continue;
            }
            if core.threads[done.thread].dispatch == Dispatch::Ranked {
                // `sched_yield()` before the next look: to the tail.
                joined += 1;
                queued[done.thread] = Some(joined);
            }
            let seen = &mut longest[done.thread][done.callback];
            *seen = (*seen).max(now - done.since);
            let least = &mut shortest[done.thread][done.callback];
            *least = (*least).min(now - done.since);
            let name = &core.threads[done.thread].callbacks[done.callback].name;
            for (f, &(_, thread, callback, transit)) in
                follows.iter().enumerate().filter(|(_, f)| f.0 == name)
            {
                // Mostly the extremes: one late and the next prompt is what
                // brings two together.
                let way = match random.below(4) {
                    0 => random.below(transit + 1),
                    1 if !dense => 0,
                    _ => transit,
                };
                let mut at = now + way;
                if picks.keeps_order() {
                    at = at.max(arrived[f]);
                    arrived[f] = at;
                }
                let job = Job {
                    released: at,
                    since: if receivers.contains(name) {
                        done.since
                    } else {
                        at
                    },
                    left: {
                        let c = &core.threads[thread].callbacks[callback];
                        let tail = if pools.contains_key(&thread) {
                            0
                        } else {
                            c.tail
                        };
                        known(&c.cost) + tail
                    },
                    thread,
                    callback,
                    started: false,
                    step: Step::Run { releasing: false },
                };
                count += 1;
                pending.insert((job.released, count), job);
            }
        }
    }
}

/// The waiting worker wakes for the guard condition and looks.
fn look(w: &mut Workers, pool: &Pool, thread: usize, ready: &mut Vec<Job>, now: Ns) {
    w.taking = true;
    w.guard = false;
    ready.push(Job {
        released: now,
        since: now,
        left: pool.look,
        thread,
        callback: 0,
        started: false,
        step: Step::Take,
    });
}

/// The waiting worker wakes to take a run, if one of a free group waits.
fn take(
    w: &mut Workers,
    pool: &Pool,
    thread: usize,
    ready: &mut Vec<Job>,
    now: Ns,
    _picks: Picks,
    _random: &mut Random,
) {
    let free = |j: &Job| !w.busy.contains(&pool.groups[j.callback]);
    if !w.waiter || w.taking || !w.waiting.iter().any(free) {
        return;
    }
    w.taking = true;
    // It was woken when the oldest of them came, and waits for the CPU from
    // then among the threads of its priority.
    let woken = w
        .waiting
        .iter()
        .filter(|j| free(j))
        .map(|j| j.released)
        .min();
    ready.push(Job {
        released: woken.unwrap_or(now).min(now),
        since: now,
        left: pool.take,
        thread,
        callback: 0,
        started: false,
        step: Step::Take,
    });
}

/// The run the waking worker takes: one of a free group, in `picks`' order.
fn pick(w: &mut Workers, pool: &Pool, picks: Picks, random: &mut Random) -> Option<Job> {
    let free: Vec<usize> = (0..w.waiting.len())
        .filter(|&i| !w.busy.contains(&pool.groups[w.waiting[i].callback]))
        .collect();
    if free.is_empty() {
        return None;
    }
    let oldest_of = |c: usize| {
        let of_it = free.iter().copied().filter(|&i| w.waiting[i].callback == c);
        of_it.min_by_key(|&i| w.waiting[i].released).unwrap()
    };
    let at = match picks {
        Picks::Random => free[random.below(free.len() as u64) as usize],
        Picks::Newest => *free.iter().max_by_key(|&&i| w.waiting[i].released).unwrap(),
        Picks::NewestCallback => {
            let last = *free.iter().max_by_key(|&&i| w.waiting[i].released).unwrap();
            oldest_of(w.waiting[last].callback)
        }
        Picks::AnyCallback | Picks::Snapshot => {
            let any = free[random.below(free.len() as u64) as usize];
            oldest_of(w.waiting[any].callback)
        }
    };
    Some(w.waiting.swap_remove(at))
}
