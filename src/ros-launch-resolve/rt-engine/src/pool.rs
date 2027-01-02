//! A pool of executor workers on several CPUs (#35, case 2), bounded by
//! serialising it onto one CPU that takes the interference of all of them.
//!
//! The argument is the lemma on play_launch #35. In a busy window of the
//! pool, at every instant one of these holds:
//!
//! - a worker of the pool runs;
//! - some CPU of the pool's set runs other work of the pool's priority or
//!   above;
//! - the CPU a runnable worker would run on runs a less urgent section that
//!   started before the worker last woke.
//!
//! The second case holds even where a worker waits on a busy CPU while
//! another CPU of the set is free (Linux's late placement, #407), and where
//! the worker that holds the executor's lock is on a busy CPU while another
//! worker's CPU is free. Each such instant is charged to the busy CPU's
//! interference. Summing every CPU's interference covers the union of these
//! instants, so the window is at most:
//!
//! ```text
//! the pool's demand (each run: its cost and the hand-off)
//!   + sum over the CPUs of the set of their work at the pool's priority or above
//!   + 3 wake-ups per run and one more, each blocked by a section and the kernel
//! ```
//!
//! That is [`crate::analyse`] on the core [`serialized`] builds. Each run wakes
//! at most three workers: the take, the look after it ends, and the return to
//! waiting of the worker that gets the lock.
//!
//! The bound gives the pool no credit for running on several CPUs at once, so
//! it is pessimistic, and it does not depend on how many workers there are, on
//! where they run, or on how quickly Linux places them.
//!
//! It rests on: `SCHED_FIFO` for the workers and every thread of the set
//! (`SCHED_RR` is refused by the realizer); a set that does not change; no
//! throttling; every other thread of the set confined to one CPU; no callback
//! waiting mid-run. It is standard analysis, not proved, and no certificate
//! states the pool as such ([`crate::certificate::Unfit::Pooled`]). The
//! serialised core is stated, its pool split into tasks of one level served
//! in any order, and ros-contract's checker judges its arithmetic: that the
//! core gives the pool's bound, not that the core bounds the pool. That is
//! proved for a pool that is work-conserving and whose blocked wake-ups are
//! bounded (ros-contract's `pool_serialised_sound`). Neither is proved of an
//! executor: play_launch's pinned container is work-conserving by a test, and
//! rclcpp's is assumed to be ([`Settled::serialised`]).

use crate::{
    Analysis, Arrival, Blocking, Callback, Core, Dispatch, Fact, Load, Ns, Outcome, Release,
    Thread, Verdict,
};
use std::collections::{BTreeMap, BTreeSet};

/// The core on which [`crate::analyse`] bounds `pool`: the pool, with each
/// callback's tail raised by three wake-ups, and every thread and load of
/// `cpus` (the cores of the pool's set, released as
/// [`crate::Analysis::stated`] states them) that can delay it: at the pool's
/// priority or above. Every section of those CPUs is charged, and one more
/// wake-up.
///
/// `wake` is what one wake-up of a worker can wait for besides more urgent
/// work: the longest less urgent section on a CPU of the set, and the kernel's
/// latency in waking a thread.
///
/// A thread that a message releases from a callback outside the core cannot
/// be counted there, so the pool's thread then names it as missing.
pub fn serialized(pool: &Thread, cpus: &[Core], wake: Fact<Ns>) -> Core {
    let mut pool = pool.clone();
    pool.dispatch = Dispatch::Pooled;
    match &wake {
        Fact::Known(w) => {
            for c in &mut pool.callbacks {
                c.tail += 3 * w;
            }
        }
        Fact::Missing(why) => pool.missing.push(why.clone()),
    }
    let mut core = Core::default();
    let delays = |p: i32| p >= pool.priority;
    for cpu in cpus {
        core.threads.extend(
            cpu.threads
                .iter()
                .filter(|t| t.name != pool.name && delays(t.priority))
                .cloned(),
        );
        core.loads.extend(
            cpu.loads
                .iter()
                .filter(|l| l.above.is_none_or(delays))
                .cloned(),
        );
        core.blocking.extend(cpu.blocking.iter().cloned());
    }
    core.blocking.push(Blocking {
        name: "a worker's first wake-up".into(),
        longest: wake,
    });
    let names: BTreeSet<&str> = core
        .threads
        .iter()
        .flat_map(|t| &t.callbacks)
        .chain(&pool.callbacks)
        .map(|c| c.name.as_str())
        .collect();
    let outside: Vec<(String, String)> = core
        .threads
        .iter()
        .flat_map(|t| &t.callbacks)
        .flat_map(|c| c.releases.iter().map(move |r| (c, r)))
        .filter_map(|(c, r)| match r {
            Release::After { callback, .. } if !names.contains(callback.as_str()) => {
                Some((c.name.clone(), callback.clone()))
            }
            _ => None,
        })
        .collect();
    for (consumer, producer) in outside {
        pool.missing.push(format!(
            "how often {consumer} runs, which can delay {}: a message from {producer}, which \
             is on no CPU of its set, releases it",
            pool.name
        ));
    }
    core.threads.insert(0, pool);
    core
}

/// The core on which [`crate::analyse`] bounds callback `k` of a pool whose
/// `m` workers are each pinned alone to a CPU of its set (#522). Its first
/// thread holds `k` and the callbacks of `k`'s mutually exclusive group
/// (`groups[i]` is callback `i`'s), each counted in full: none runs beside
/// `k`'s group. Every other callback `j` is a load of `ceil(C_j / m)` and its
/// whole tail per run: while `k` waits with every worker busy, the workers'
/// busy time is at most the other runs' cost and every CPU's interference,
/// spread over `m` CPUs, and the executor's lock hands each run out one at a
/// time. Its release is late by `carry[j] - C_j`, with `carry[j]` a bound
/// on `j`'s response, so that a run started before `k`'s window is counted
/// (Bertogna and Cirinei's carry-in: the last run before the window ends by
/// its bound, and started at least its cost before). Every CPU's work at
/// the pool's priority or above is charged in full, as [`serialized`]
/// charges it: an instant of it either finds every worker busy, or delays
/// the worker that holds the lock, or the worker that runs `k`.
///
/// Every term is at most [`serialized`]'s, so the bound is never above it.
/// It is `None` where a release of another callback is not one known period
/// and jitter, or no carry is known.
pub fn pinned(
    pool: &Thread,
    k: usize,
    groups: &[usize],
    m: usize,
    cpus: &[Core],
    wake: Fact<Ns>,
    carry: &[Option<Ns>],
) -> Option<Core> {
    assert!(m > 0 && groups.len() == pool.callbacks.len() && carry.len() == groups.len());
    let mut core = serialized(pool, cpus, wake);
    let mut loads = Vec::new();
    let mut mine = Vec::new();
    let mut all = std::mem::take(&mut core.threads[0].callbacks);
    // A message from another of the pool's callbacks releases as often as
    // its producer, late by the producer's jitter, its bound (its carry) and
    // the transit: the producer may run on any worker, so no run of it is
    // counted with this one.
    let index: std::collections::BTreeMap<&str, usize> = pool
        .callbacks
        .iter()
        .enumerate()
        .map(|(i, c)| (c.name.as_str(), i))
        .collect();
    let every: Vec<Option<Arrival>> = pool
        .callbacks
        .iter()
        .map(|c| match c.releases.as_slice() {
            [Release::Every(Fact::Known(a))] => Some(*a),
            _ => None,
        })
        .collect();
    for cb in &mut all {
        for r in &mut cb.releases {
            if let Release::After { callback, transit } = r
                && let Some(&p) = index.get(callback.as_str())
            {
                let (a, t) = (
                    every[p]?,
                    match transit {
                        Fact::Known(t) => *t,
                        Fact::Missing(_) => return None,
                    },
                );
                *r = Release::Every(Fact::Known(Arrival {
                    period: a.period,
                    jitter: a.jitter.saturating_add(carry[p]?).saturating_add(t),
                }));
            }
        }
    }
    for (j, cb) in all.into_iter().enumerate() {
        if j == k {
            mine.insert(0, cb);
        } else if groups[j] == groups[k] {
            mine.push(cb);
        } else {
            let cost = match cb.cost {
                Fact::Known(c) => c,
                Fact::Missing(_) => return None,
            };
            let a = match cb.releases.as_slice() {
                [Release::Every(Fact::Known(a))] => *a,
                _ => return None,
            };
            loads.push(Load {
                name: format!("{}, one of {m} workers", cb.name),
                above: None,
                work: Fact::Known((
                    cost.div_ceil(m as Ns) + cb.tail,
                    Arrival {
                        period: a.period,
                        jitter: a.jitter.saturating_add(carry[j]?.saturating_sub(cost)),
                    },
                )),
                also: Vec::new(),
                after: None,
            });
        }
    }
    core.threads[0].callbacks = mine;
    core.loads.extend(loads);
    Some(core)
}

/// Every callback's bound under [`pinned`], found together: each run carried
/// into another's window is late by the other's own bound, so the carries
/// start at each callback's cost and are raised to the last round's bounds
/// until they repeat. A callback with no bound, or rounds that run out
/// (`rounds`), leave none: a carry below the fixed point is no bound.
pub fn pinned_all(
    pool: &Thread,
    groups: &[usize],
    m: usize,
    cpus: &[Core],
    wake: Fact<Ns>,
    rounds: usize,
) -> Vec<Option<Verdict>> {
    let n = pool.callbacks.len();
    let mut carry: Vec<Option<Ns>> = pool
        .callbacks
        .iter()
        .map(|c| match c.cost {
            Fact::Known(c) => Some(c),
            Fact::Missing(_) => None,
        })
        .collect();
    for _ in 0..rounds {
        let found: Vec<Option<Verdict>> = (0..n)
            .map(|k| {
                let core = pinned(pool, k, groups, m, cpus, wake.clone(), &carry)?;
                let mut v = crate::analyse_rounds(&[core]).verdicts.swap_remove(0);
                Some(v.swap_remove(0)).filter(|v| matches!(v.outcome, Outcome::Bounded(_)))
            })
            .collect();
        let next: Vec<Option<Ns>> = found
            .iter()
            .map(|v| match v.as_ref()?.outcome {
                Outcome::Bounded(b) => Some(b),
                _ => None,
            })
            .collect();
        if next.iter().any(Option::is_none) {
            break;
        }
        if next == carry {
            return found;
        }
        carry = next;
    }
    vec![None; n]
}

/// Rounds [`pinned_all`] takes in [`settle`] before it gives up.
const PINNED_ROUNDS: usize = 50;

/// A multi-threaded executor free on several CPUs, for [`settle`].
#[derive(Debug, Clone)]
pub struct Pool {
    /// The indices, among the cores given to [`settle`], of the CPUs of its
    /// set.
    pub set: Vec<usize>,
    /// How its set is named to a reader, such as `CPUs [2, 3]`.
    pub label: String,
    /// Its callbacks, each with its hand-off as its tail.
    pub thread: Thread,
    /// What one wake-up of a worker can wait for, as [`serialized`] takes it.
    pub wake: Fact<Ns>,
    /// Where each worker is pinned alone to a CPU of the set, one per CPU,
    /// the mutually exclusive group of each callback (#522): its callbacks
    /// are bounded by the least of [`serialized`] and [`pinned_all`].
    /// `None`: free on the set, bounded serialised only.
    pub pinned: Option<Vec<usize>>,
}

/// What [`settle`] found.
#[derive(Debug, Clone)]
pub struct Settled<T> {
    /// The CPUs' analysis, on the cores as the last round gave them: each
    /// callback a pool's message releases released by a period and a jitter,
    /// and each pool's work charged on the CPUs of its set.
    pub cpus: T,
    /// Each pool's verdicts, in the order of its callbacks.
    pub pools: Vec<Vec<Verdict>>,
    /// The callbacks on the CPUs a pool's message releases. Their cores
    /// state them released by a period and a jitter, which nothing proves a
    /// run keeps: a proof has to take those as given, as for any message.
    pub fed: BTreeSet<String>,
    /// Each pool's serialised core, as its verdicts were found on it
    /// ([`serialized`]): what a certificate of the reduction states
    /// (ros-contract #172).
    pub serialised: Vec<Core>,
    /// Each pool's work that can delay it, as its serialised core charges
    /// it before the carry-in: what ros-contract's pool case (format 11)
    /// states of it.
    pub above: Vec<Vec<Above>>,
}

/// How many rounds [`settle`] takes before it says the windows do not settle.
const ROUNDS: usize = 64;

/// A jitter past this many periods has run away, as in the proved
/// propagation's reference (#499).
const RUNAWAY: Ns = 100;

/// The CPUs and the pools free on several of them, analysed together (#525).
///
/// A message between a pool and a thread on one CPU makes each analysis
/// depend on the other: the pool's bound takes the CPUs' interference, and
/// what a message releases takes its producer's bound. This is the holistic
/// fixed point the engine runs between CPUs (#499): a callback that one
/// message releases is released as often as its producer, and later by the
/// producer's jitter, its window and the transit. The windows start at 0 and
/// both analyses run again until the releases repeat.
///
/// `analyse_cpus` analyses the cores, and `view` gives the analysis and the
/// cores it ran on (which may hold more than it was given, such as a
/// kernel's limit). A callback released by several streams, of which one or
/// more are a pool's messages, is released by each, as on one CPU; what it
/// releases in turn, a jitter that runs away, and rounds that do not settle
/// are named.
/// Nothing here is proved.
pub fn settle<T>(
    cores: &[Core],
    pools: &[Pool],
    analyse_cpus: impl FnMut(&[Core]) -> T,
    view: impl Fn(&T) -> (&Analysis, &[Core]),
    view_mut: impl Fn(&mut T) -> &mut Analysis,
) -> Settled<T> {
    settle_within(ROUNDS, cores, pools, analyse_cpus, view, view_mut)
}

/// [`settle`], giving up after `rounds` rounds. Where the releases have not
/// repeated by then, nothing the rounds reach is bounded: each pool's
/// callback and each callback a pool's message releases is
/// [`Outcome::Unsettled`], since its last figure rests on a jitter below the
/// fixed point, and every other bound of the CPUs, which can be delayed by
/// those or released after them, is kept only as a figure with the reason.
pub fn settle_within<T>(
    rounds: usize,
    cores: &[Core],
    pools: &[Pool],
    mut analyse_cpus: impl FnMut(&[Core]) -> T,
    view: impl Fn(&T) -> (&Analysis, &[Core]),
    view_mut: impl Fn(&mut T) -> &mut Analysis,
) -> Settled<T> {
    if pools.is_empty() {
        return Settled {
            cpus: analyse_cpus(cores),
            pools: Vec::new(),
            fed: BTreeSet::new(),
            serialised: Vec::new(),
            above: Vec::new(),
        };
    }
    let in_pool: BTreeMap<&str, usize> = pools
        .iter()
        .enumerate()
        .flat_map(|(p, pool)| {
            pool.thread
                .callbacks
                .iter()
                .map(move |c| (c.name.as_str(), p))
        })
        .collect();
    let mut windows: BTreeMap<String, Fact<Ns>> = BTreeMap::new();
    // Each round's releases of the pools' callbacks and of what their messages
    // release, and the releases the CPUs' analysis states.
    // With the releases of the callbacks several streams release, which are
    // in no arrival of their own (#236).
    type Round = (
        BTreeMap<String, Fact<Arrival>>,
        BTreeMap<String, Vec<Release>>,
        BTreeMap<String, u64>,
        BTreeMap<String, Fact<Ns>>,
    );
    let mut last: Option<Round> = None;
    // The CPUs' own releases, before any pool's message is stated: what a
    // CPU thread's message into a pool starts from.
    let mut stated = stated_of(&analyse_cpus(cores), &view);
    let mut round = 0;
    loop {
        round += 1;
        // What each pool's callback is released by, from the last round.
        let mut arrivals: BTreeMap<String, Fact<Arrival>> = BTreeMap::new();
        let prior = &stated;
        for pool in pools {
            for cb in &pool.thread.callbacks {
                let a = pool_arrival(&cb.name, pools, &in_pool, &windows, prior, &mut Vec::new());
                arrivals.insert(cb.name.clone(), a);
            }
        }
        // The CPUs, with a pool's messages and work stated.
        let mut patched = cores.to_vec();
        // The callbacks a pool's message releases.
        let mut fed: BTreeSet<String> = BTreeSet::new();
        let mut several: BTreeMap<String, Vec<Release>> = BTreeMap::new();
        for core in &mut patched {
            for cb in core.threads.iter_mut().flat_map(|t| &mut t.callbacks) {
                let from_pool = cb.releases.iter().any(|r| {
                    matches!(r, Release::After { callback, .. } if in_pool.contains_key(callback.as_str()))
                });
                if !from_pool {
                    continue;
                }
                fed.insert(cb.name.clone());
                if let [Release::After { callback, transit }] = cb.releases.as_slice() {
                    let a = message(callback, transit, &arrivals, &windows);
                    arrivals.insert(cb.name.clone(), a.clone());
                    cb.releases = vec![Release::Every(a)];
                    continue;
                }
                // Several streams: each pool's message is a stream of its
                // own, counted as the CPU's analysis counts several streams
                // (#236). What the callback releases in turn is no one
                // stream's, so it is not stated, and is named where read.
                for r in &mut cb.releases {
                    if let Release::After { callback, transit } = r
                        && in_pool.contains_key(callback.as_str())
                    {
                        *r = Release::Every(message(callback, transit, &arrivals, &windows));
                    }
                }
                several.insert(cb.name.clone(), cb.releases.clone());
            }
        }
        // How many of a callback's releases are left over as a window of its
        // producer starts, which turns on the callback's window (P15).
        let mut left: BTreeMap<String, u64> = BTreeMap::new();
        for pool in pools {
            let work = work_of(pool, &arrivals, &windows, &in_pool);
            for l in &work {
                if let Some((_, n)) = &l.after {
                    left.insert(l.name.clone(), *n);
                }
            }
            for &c in &pool.set {
                patched[c].loads.extend(work.iter().cloned());
            }
        }
        // Settled once the releases repeat.
        // The pools' windows, which their work's carry-in turns on.
        let carried: BTreeMap<String, Fact<Ns>> = windows
            .iter()
            .filter(|(n, _)| in_pool.contains_key(n.as_str()))
            .map(|(n, w)| (n.clone(), w.clone()))
            .collect();
        let this = (arrivals, several, left, carried);
        let repeated = last.as_ref() == Some(&this);
        let (arrivals, several, left, carried) = this;
        if repeated || round > rounds {
            let unsettled = !repeated;
            let mut cpus = analyse_cpus(&patched);
            let (mut verdicts, serialised, above) =
                pool_verdicts(cores, pools, &arrivals, &cpus, &view);
            if unsettled {
                let why = "response times that settle: a multi-threaded executor on several \
                           CPUs and the threads it exchanges messages with keep raising each \
                           other";
                for v in verdicts.iter_mut().flatten() {
                    v.outcome = Outcome::Unsettled;
                }
                for v in view_mut(&mut cpus).verdicts.iter_mut().flatten() {
                    v.outcome = match std::mem::replace(&mut v.outcome, Outcome::Unsettled) {
                        _ if fed.contains(&v.callback) => Outcome::Unsettled,
                        Outcome::Bounded(x) => Outcome::Unbounded {
                            missing: vec![why.into()],
                            known: Some(x),
                        },
                        other => other,
                    };
                }
            }
            return Settled {
                cpus,
                pools: verdicts,
                fed,
                serialised,
                above,
            };
        }
        let cpus = analyse_cpus(&patched);
        let (verdicts, _, _) = pool_verdicts(cores, pools, &arrivals, &cpus, &view);
        let (analysis, _) = view(&cpus);
        let own = stated_of(&cpus, &view);
        // A CPU callback's window is the least it has: the busy window, or its
        // runs counted one by one, which is what counts a pool's work by its
        // own runs (P15).
        windows = analysis
            .verdicts
            .iter()
            .flatten()
            .map(|v| {
                let w = match &v.outcome {
                    Outcome::Bounded(x) => {
                        let w = analysis.shorter(v).map_or(*x, |run| run.end);
                        // A timer's message leaves no later than its end from
                        // the timer's time, which holds its lateness and its
                        // window together (#549): the jitter its release
                        // states plus this window is that end.
                        let from_tick = analysis.bounded_from_tick(v).and_then(|e| {
                            let Some(Fact::Known(a)) = own.get(&v.callback) else {
                                return None;
                            };
                            Some(e.saturating_sub(a.jitter))
                        });
                        Fact::Known(from_tick.map_or(w, |f| f.min(w)))
                    }
                    _ => Fact::Missing(format!("a response time for {}", v.callback)),
                };
                (v.callback.clone(), w)
            })
            .chain(verdicts.iter().flatten().map(|v| {
                let w = match &v.outcome {
                    Outcome::Bounded(x) => Fact::Known(*x),
                    _ => Fact::Missing(format!("a response time for {}", v.callback)),
                };
                (v.callback.clone(), w)
            }))
            .collect();
        stated = own;
        last = Some((arrivals, several, left, carried));
    }
}

/// Each CPU callback's own release, as the CPUs' analysis states it.
fn stated_of<T>(
    cpus: &T,
    view: &impl Fn(&T) -> (&Analysis, &[Core]),
) -> BTreeMap<String, Fact<Arrival>> {
    let (analysis, ran) = view(cpus);
    let mut seen = BTreeMap::new();
    for core in ran {
        let stated = analysis.stated(core);
        for cb in stated.threads.iter().flat_map(|t| &t.callbacks) {
            if let [Release::Every(a)] = cb.releases.as_slice() {
                seen.entry(cb.name.clone()).or_insert_with(|| a.clone());
            }
        }
    }
    seen
}

/// What releases `consumer` by a message from `producer`: the producer's
/// period, and as jitter its own, its window and the transit (#499).
fn message(
    producer: &str,
    transit: &Fact<Ns>,
    arrivals: &BTreeMap<String, Fact<Arrival>>,
    windows: &BTreeMap<String, Fact<Ns>>,
) -> Fact<Arrival> {
    let a = match arrivals.get(producer) {
        Some(Fact::Known(a)) => *a,
        Some(Fact::Missing(m)) => return Fact::Missing(m.clone()),
        None => return Fact::Missing(format!("how often {producer} is released")),
    };
    let window = match windows.get(producer) {
        // The first round counts the window as 0, as the propagation starts.
        None => 0,
        Some(Fact::Known(w)) => *w,
        Some(Fact::Missing(m)) => return Fact::Missing(m.clone()),
    };
    let transit = match transit {
        Fact::Known(t) => *t,
        Fact::Missing(m) => return Fact::Missing(m.clone()),
    };
    let jitter = a.jitter.saturating_add(window).saturating_add(transit);
    if a.period > 0 && jitter / a.period > RUNAWAY {
        return Fact::Missing(format!(
            "a jitter that settles for what {producer} releases: past {RUNAWAY} of its periods, \
             it has run away"
        ));
    }
    Fact::Known(Arrival {
        period: a.period,
        jitter,
    })
}

/// How a pool's callback is released: as stated, or by its producer's
/// message, whose release is the last round's (or for a pool's, this one's).
fn pool_arrival(
    name: &str,
    pools: &[Pool],
    in_pool: &BTreeMap<&str, usize>,
    windows: &BTreeMap<String, Fact<Ns>>,
    prior: &BTreeMap<String, Fact<Arrival>>,
    path: &mut Vec<String>,
) -> Fact<Arrival> {
    let cb = pools[in_pool[name]]
        .thread
        .callbacks
        .iter()
        .find(|c| c.name == name)
        .expect("a pool's callback");
    match cb.releases.as_slice() {
        [Release::Every(a)] => a.clone(),
        [Release::After { callback, transit }] => {
            if path.iter().any(|p| p == callback) || callback == name {
                return Fact::Missing(format!(
                    "how often {name} runs: it is on a cycle of messages through a \
                     multi-threaded executor, whose releases are not propagated"
                ));
            }
            let producer = if in_pool.contains_key(callback.as_str()) {
                path.push(name.to_string());
                let a = pool_arrival(callback, pools, in_pool, windows, prior, path);
                path.pop();
                a
            } else {
                match prior.get(callback) {
                    Some(a) => a.clone(),
                    None => Fact::Missing(format!(
                        "how often {callback} is released, which releases {name}"
                    )),
                }
            };
            let mut arrivals = BTreeMap::new();
            arrivals.insert(callback.clone(), producer);
            message(callback, transit, &arrivals, windows)
        }
        _ => Fact::Missing(format!(
            "how often {name} runs: several streams release it, which a multi-threaded \
             executor on several CPUs does not take yet"
        )),
    }
}

/// A pool's work on each CPU of its set: all of it can run there, at its
/// priority, each run with its hand-off. Where the pool lacks a fact, so does
/// its work, since a load without the hand-off would be too light.
///
/// A callback one CPU callback's message releases is also counted by that
/// callback's runs in its own windows ([`Load::after`], #236, P15): once for
/// each of its runs before the one counted, and for those left over as a
/// window of it starts. Those were released less than the callback's window
/// `R` before (else done), or are on their way from a run that ended less
/// than the transit `t` before: all released in an interval of `R + t`, at
/// most `eta(R + t + 1)` of them by its arrival. Without the run counting, its
/// jitter holds the producer's window and counts the producer's runs again,
/// and the two raise each other where their load is far below one CPU.
pub fn work_of(
    pool: &Pool,
    arrivals: &BTreeMap<String, Fact<Arrival>>,
    windows: &BTreeMap<String, Fact<Ns>>,
    in_pool: &BTreeMap<&str, usize>,
) -> Vec<Load> {
    let t = &pool.thread;
    let after = |cb: &Callback| -> Option<(String, u64)> {
        let [Release::After { callback, transit }] = cb.releases.as_slice() else {
            return None;
        };
        if in_pool.contains_key(callback.as_str()) {
            return None;
        }
        let (Fact::Known(t), Some(Fact::Known(r)), Some(Fact::Known(a))) =
            (transit, windows.get(&cb.name), arrivals.get(&cb.name))
        else {
            return None;
        };
        Some((callback.clone(), a.eta(r.checked_add(*t)?.checked_add(1)?)?))
    };
    t.callbacks
        .iter()
        .map(|cb| Load {
            name: format!("{}{}", cb.name, work_name(&pool.label)),
            above: Some(t.priority),
            also: Vec::new(),
            work: match (t.missing.first(), &cb.cost, arrivals.get(&cb.name)) {
                (Some(m), ..) => Fact::Missing(m.clone()),
                (None, Fact::Missing(m), _) => Fact::Missing(m.clone()),
                (None, _, Some(Fact::Missing(m))) => Fact::Missing(m.clone()),
                (None, Fact::Known(c), Some(Fact::Known(a))) => {
                    // A run released before a window of this CPU can wait
                    // while the other CPUs of the set are busy, then run
                    // here inside it: Bertogna and Cirinei's carry-in, the
                    // run's window less its work. The first round counts
                    // none, as the propagation starts (#594).
                    let work = c.saturating_add(cb.tail);
                    match windows.get(&cb.name) {
                        None => Fact::Known((work, *a)),
                        Some(Fact::Known(w)) => Fact::Known((
                            work,
                            Arrival {
                                period: a.period,
                                jitter: a.jitter.saturating_add(w.saturating_sub(work)),
                            },
                        )),
                        Some(Fact::Missing(m)) => Fact::Missing(m.clone()),
                    }
                }
                (None, Fact::Known(_), None) => {
                    Fact::Missing(format!("how often {} is released", cb.name))
                }
            },
            after: after(cb),
        })
        .collect()
}

/// What ends the name of a pool's work on a CPU of the set `label` names.
pub fn work_name(label: &str) -> String {
    format!("{WORK}{label}")
}

/// What every name of a pool's work on a CPU holds.
pub const WORK: &str = ", a multi-threaded executor free on ";

/// One piece of the work of a pool's set that can delay it, for its
/// format 11 case: a callback of a thread at the pool's priority or above,
/// or a load, on one CPU of the set.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Above {
    pub name: String,
    /// Its CPU, as an index into the pool's [`Pool::set`].
    pub cpu: usize,
    /// Cost and release, `Missing` where either is unknown.
    pub work: Fact<(Ns, Arrival)>,
    /// At exactly the pool's priority, which the pool can delay.
    pub equal: bool,
    /// Its bound on its CPU, from its release: for an equal one.
    pub bound: Option<Ns>,
    /// Released by the messages of this callback, where it is.
    pub from: Option<String>,
}

/// The work of `pool`'s set that can delay it, as [`Above`] states it:
/// each CPU's threads at the pool's priority or above and its loads that
/// delay it, before [`carry_in`], less the pool's own work there.
fn above_of(pool: &Pool, set: &[Core], analysis: &Analysis, t: &Thread) -> Vec<Above> {
    let mut out = Vec::new();
    for (i, (&c, k)) in pool.set.iter().zip(set).enumerate() {
        for th in k
            .threads
            .iter()
            .filter(|th| th.name != t.name && th.priority >= t.priority)
        {
            for cb in &th.callbacks {
                let (arrival, from) = match cb.releases.as_slice() {
                    [Release::Every(Fact::Known(a))] => (Some(*a), None),
                    [Release::After { callback, .. }] => {
                        (analysis.stated_release(&cb.name), Some(callback.clone()))
                    }
                    _ => (None, None),
                };
                let work = match (&cb.cost, arrival) {
                    (Fact::Known(c), Some(a)) => Fact::Known((*c + cb.tail, a)),
                    (Fact::Missing(m), _) => Fact::Missing(m.clone()),
                    (_, None) => Fact::Missing(format!("how often {} is released", cb.name)),
                };
                let bound = analysis.verdicts[c]
                    .iter()
                    .find(|v| v.callback == cb.name)
                    .and_then(|v| match v.outcome {
                        Outcome::Bounded(b) => Some(b),
                        _ => None,
                    });
                out.push(Above {
                    name: cb.name.clone(),
                    cpu: i,
                    work,
                    equal: th.priority == t.priority,
                    bound,
                    from,
                });
            }
        }
        for l in k
            .loads
            .iter()
            .filter(|l| l.above.is_none_or(|p| p >= t.priority))
        {
            out.push(Above {
                name: l.name.clone(),
                cpu: i,
                work: l.work.clone(),
                equal: l.above == Some(t.priority),
                bound: None,
                from: l.after.as_ref().map(|(c, _)| c.clone()),
            });
        }
    }
    out
}

/// Raises the releases of the work of `k`, a CPU of `pool`'s set, that can
/// delay the pool by what of it can run into the pool's window from before
/// it (#594). The window starts at a release of the pool's work, which need
/// not be a quiet instant of the CPU, so a run of the CPU's work released
/// earlier can still be pending: each is late by its response `R` less its
/// cost `C`, Bertogna and Cirinei's carry-in, as ros-contract's pool case
/// charges it. `R` is the callback's bound on its CPU (`verdicts`). A load,
/// and a callback with none, takes the longest busy period of the pool's
/// priority on the CPU (`whole`, the CPU's core as analysed, with a probe
/// of the least cost there), which every such run lies in. A pool's work on
/// the CPU carries its own ([`work_of`]). Returns what is missing.
fn carry_in(k: &mut Core, verdicts: &[Verdict], whole: &Core, pool: &Thread) -> Vec<String> {
    let delays = |p: i32| p >= pool.priority;
    let busy = busy_period(whole, pool.priority);
    let mut missing = Vec::new();
    let need = |what: &str, missing: &mut Vec<String>| -> Option<Ns> {
        match &busy {
            Fact::Known(b) => Some(*b),
            Fact::Missing(m) => {
                missing.push(format!(
                    "how long {what} can run into {}'s window from before it: {m}",
                    pool.name
                ));
                None
            }
        }
    };
    for t in k
        .threads
        .iter_mut()
        .filter(|t| t.name != pool.name && delays(t.priority))
    {
        for cb in &mut t.callbacks {
            let Fact::Known(cost) = cb.cost else {
                continue;
            };
            let bound = verdicts
                .iter()
                .find(|v| v.callback == cb.name)
                .and_then(|v| match v.outcome {
                    Outcome::Bounded(b) => Some(b),
                    _ => None,
                });
            let Some(r) = bound.or_else(|| need(&cb.name, &mut missing)) else {
                continue;
            };
            let carry = r.saturating_sub(cost);
            for rel in &mut cb.releases {
                match rel {
                    Release::Every(Fact::Known(a)) => a.jitter = a.jitter.saturating_add(carry),
                    Release::After {
                        transit: Fact::Known(w),
                        ..
                    } => *w = w.saturating_add(carry),
                    _ => {}
                }
            }
        }
    }
    for l in k
        .loads
        .iter_mut()
        .filter(|l| l.above.is_none_or(delays) && !l.name.contains(WORK))
    {
        let Fact::Known((cost, _)) = l.work else {
            continue;
        };
        let Some(r) = need(&l.name, &mut missing) else {
            continue;
        };
        if let Fact::Known((_, a)) = &mut l.work {
            a.jitter = a.jitter.saturating_add(r.saturating_sub(cost));
        }
        for (c, a) in &mut l.also {
            a.jitter = a.jitter.saturating_add(r.saturating_sub(*c));
        }
    }
    missing
}

/// The longest busy period of `priority` on `core`: the response of a run
/// of one nanosecond there, released with everything at that priority or
/// above. A run at that priority or above pending at an instant lies in one.
fn busy_period(core: &Core, priority: i32) -> Fact<Ns> {
    const PROBE: &str = "the busy period of a multi-threaded executor's priority";
    let mut probe = core.clone();
    probe.threads.push(Thread {
        name: PROBE.into(),
        priority,
        dispatch: Dispatch::AnyOrder,
        callbacks: vec![Callback {
            name: PROBE.into(),
            cost: Fact::Known(1),
            best: None,
            releases: vec![Release::Every(Fact::Known(Arrival {
                period: Ns::MAX / 4,
                jitter: 0,
            }))],
            rank: 0,
            tail: 0,
        }],
        missing: vec![],
    });
    let analysis = crate::analyse_rounds(std::slice::from_ref(&probe));
    match analysis.verdicts[0].last().map(|v| &v.outcome) {
        Some(Outcome::Bounded(b)) => Fact::Known(*b),
        Some(Outcome::Unbounded { missing, .. }) if !missing.is_empty() => {
            Fact::Missing(missing.join("; "))
        }
        _ => Fact::Missing("a busy period that ends: the CPU is overloaded there".into()),
    }
}

/// Each pool serialised onto one CPU, its releases stated, over the CPUs of
/// its set as the analysis states them less its own work.
fn pool_verdicts<T>(
    given: &[Core],
    pools: &[Pool],
    arrivals: &BTreeMap<String, Fact<Arrival>>,
    cpus: &T,
    view: &impl Fn(&T) -> (&Analysis, &[Core]),
) -> (Vec<Vec<Verdict>>, Vec<Core>, Vec<Vec<Above>>) {
    let (analysis, ran) = view(cpus);
    pools
        .iter()
        .map(|pool| {
            let mut t = pool.thread.clone();
            let mine: BTreeSet<&str> = pool
                .thread
                .callbacks
                .iter()
                .map(|c| c.name.as_str())
                .collect();
            for cb in &mut t.callbacks {
                let internal = matches!(cb.releases.as_slice(),
                    [Release::After { callback, .. }] if mine.contains(callback.as_str()));
                if !internal && let Some(a) = arrivals.get(&cb.name) {
                    cb.releases = vec![Release::Every(a.clone())];
                }
            }
            let own = work_name(&pool.label);
            let mut set: Vec<Core> = pool
                .set
                .iter()
                .map(|&c| {
                    let mut k = analysis.stated(&ran[c]);
                    k.loads
                        .retain(|l| !mine.iter().any(|n| l.name == format!("{n}{own}")));
                    // A thread this pool's own message releases is counted by
                    // the runs of the pool's callback in the serialised
                    // window, as the engine counts any message whose sender
                    // it analyses with it, not by a jitter that holds the
                    // pool's whole window (#528).
                    for cb in k.threads.iter_mut().flat_map(|t| &mut t.callbacks) {
                        let original = given
                            .iter()
                            .flat_map(|g| &g.threads)
                            .flat_map(|t| &t.callbacks)
                            .find(|o| o.name == cb.name);
                        if let Some(o) = original
                            && o.releases.len() == cb.releases.len()
                        {
                            for (r, o) in cb.releases.iter_mut().zip(&o.releases) {
                                if let Release::After { callback, .. } = o
                                    && mine.contains(callback.as_str())
                                {
                                    *r = o.clone();
                                }
                            }
                        }
                    }
                    k
                })
                .collect();
            let above = above_of(pool, &set, analysis, &t);
            for (&c, k) in pool.set.iter().zip(&mut set) {
                t.missing.extend(carry_in(
                    k,
                    &analysis.verdicts[c],
                    &analysis.stated(&ran[c]),
                    &t,
                ));
            }
            let n = t.callbacks.len();
            let core = serialized(&t, &set, pool.wake.clone());
            let mut v = crate::analyse_rounds(std::slice::from_ref(&core))
                .verdicts
                .swap_remove(0);
            v.truncate(n);
            if let Some(groups) = &pool.pinned {
                let found = pinned_all(
                    &t,
                    groups,
                    set.len(),
                    &set,
                    pool.wake.clone(),
                    PINNED_ROUNDS,
                );
                for (v, p) in v.iter_mut().zip(found) {
                    if let Some(p) = p
                        && let Outcome::Bounded(b) = p.outcome
                        && !matches!(v.outcome, Outcome::Bounded(s) if s <= b)
                    {
                        *v = p;
                    }
                }
            }
            (v, core, above)
        })
        .fold(
            (Vec::new(), Vec::new(), Vec::new()),
            |mut out, (v, c, a)| {
                out.0.push(v);
                out.1.push(c);
                out.2.push(a);
                out
            },
        )
}

#[cfg(test)]
mod tests {
    //! The edges the attacks do not reach (#34, mutation testing of this file).
    use super::*;

    fn every(period: Ns, jitter: Ns) -> Release {
        Release::Every(Fact::Known(Arrival { period, jitter }))
    }

    fn thread(name: &str, priority: i32, cost: Fact<Ns>, release: Release) -> Thread {
        Thread {
            name: name.into(),
            priority,
            dispatch: Dispatch::AnyOrder,
            callbacks: vec![Callback {
                name: name.into(),
                cost,
                best: None,
                releases: vec![release],
                rank: 0,
                tail: 0,
            }],
            missing: vec![],
        }
    }

    fn pool(set: Vec<usize>, callbacks: Vec<(&str, Ns, Release)>) -> Pool {
        Pool {
            pinned: None,
            set,
            label: "CPUs [0, 1]".into(),
            thread: Thread {
                name: "pool".into(),
                priority: 10,
                dispatch: Dispatch::Pooled,
                callbacks: callbacks
                    .into_iter()
                    .map(|(n, cost, r)| Callback {
                        name: n.into(),
                        cost: Fact::Known(cost),
                        best: None,
                        releases: vec![r],
                        rank: 0,
                        tail: 0,
                    })
                    .collect(),
                missing: vec![],
            },
            wake: Fact::Known(0),
        }
    }

    fn run(cores: &[Core], pools: &[Pool], rounds: usize) -> Settled<(Analysis, Vec<Core>)> {
        settle_within(
            rounds,
            cores,
            pools,
            |c| (crate::analyse(c), c.to_vec()),
            |(a, c): &(Analysis, Vec<Core>)| (a, c.as_slice()),
            |(a, _): &mut (Analysis, Vec<Core>)| a,
        )
    }

    fn bounded(v: &Verdict) -> Option<Ns> {
        match v.outcome {
            Outcome::Bounded(b) => Some(b),
            _ => None,
        }
    }

    fn missing(v: &Verdict) -> Vec<String> {
        match &v.outcome {
            Outcome::Unbounded { missing, .. } => missing.clone(),
            _ => vec![],
        }
    }

    /// Alone on its CPUs a pool takes its own cost, and its own work on
    /// those CPUs, which is there for the others, is not charged to it
    /// again. A less urgent thread there, even of no known cost, delays it
    /// by nothing.
    #[test]
    fn a_pool_is_not_charged_its_own_work_nor_a_less_urgent_thread() {
        let mut cpu1 = Core::default();
        cpu1.threads.push(thread(
            "below",
            5,
            Fact::Missing("its cost".into()),
            every(100, 0),
        ));
        let cores = vec![Core::default(), cpu1];
        let p = pool(
            vec![0, 1],
            vec![("a", 10, every(100, 0)), ("b", 7, every(100, 0))],
        );
        let s = run(&cores, std::slice::from_ref(&p), 64);
        assert_eq!(
            s.pools[0].iter().map(bounded).collect::<Vec<_>>(),
            [Some(17), Some(17)]
        );
        // Other work on a CPU of the set is charged; only its own is left out.
        let mut cores = cores;
        cores[0].loads.push(Load {
            name: "interrupts".into(),
            above: None,
            also: Vec::new(),
            work: Fact::Known((
                2,
                Arrival {
                    period: 100,
                    jitter: 0,
                },
            )),
            after: None,
        });
        let s = run(&cores, &[p], 64);
        assert_eq!(
            s.pools[0].iter().map(bounded).collect::<Vec<_>>(),
            [Some(19), Some(19)]
        );
    }

    /// A thread of the set more urgent than the pool, released from a
    /// callback the core does not hold, makes the pool's bound name it.
    #[test]
    fn a_producer_outside_the_set_is_named() {
        let mut cpu0 = Core::default();
        cpu0.threads.push(thread(
            "above",
            20,
            Fact::Known(1),
            Release::After {
                callback: "elsewhere".into(),
                transit: Fact::Known(0),
            },
        ));
        let p = pool(vec![0], vec![("a", 10, every(100, 0))]);
        let core = serialized(&p.thread, &[cpu0], Fact::Known(0));
        assert!(
            core.threads[0]
                .missing
                .iter()
                .any(|m| m.contains("elsewhere") && m.contains("above")),
            "{:?}",
            core.threads[0].missing
        );
        // A producer the core holds is not named.
        let mut cpu0 = Core::default();
        cpu0.threads
            .push(thread("src", 30, Fact::Known(1), every(100, 0)));
        cpu0.threads.push(thread(
            "above",
            20,
            Fact::Known(1),
            Release::After {
                callback: "src".into(),
                transit: Fact::Known(0),
            },
        ));
        let core = serialized(&p.thread, &[cpu0], Fact::Known(0));
        assert!(
            core.threads[0].missing.is_empty(),
            "{:?}",
            core.threads[0].missing
        );
    }

    /// A jitter of exactly a hundred periods is kept; past it, it has run
    /// away. A period of 0 is no division by 0.
    #[test]
    fn a_jitter_runs_away_past_a_hundred_periods() {
        let at = |jitter: Ns, period: Ns| {
            let arrivals =
                BTreeMap::from([("p".to_string(), Fact::Known(Arrival { period, jitter }))]);
            let windows = BTreeMap::from([("p".to_string(), Fact::Known(0))]);
            message("p", &Fact::Known(0), &arrivals, &windows)
        };
        assert_eq!(
            at(1000, 10),
            Fact::Known(Arrival {
                period: 10,
                jitter: 1000
            })
        );
        assert!(matches!(at(1009, 10), Fact::Known(_)), "1009 / 10 is 100");
        assert!(matches!(at(1010, 10), Fact::Missing(m) if m.contains("run away")));
        assert!(matches!(at(5, 0), Fact::Known(_)));
        // The window and the transit count toward it too.
        let arrivals = BTreeMap::from([(
            "p".to_string(),
            Fact::Known(Arrival {
                period: 10,
                jitter: 0,
            }),
        )]);
        let windows = BTreeMap::from([("p".to_string(), Fact::Known(1000))]);
        assert!(matches!(
            message("p", &Fact::Known(10), &arrivals, &windows),
            Fact::Missing(_)
        ));
        assert_eq!(
            message("p", &Fact::Known(9), &arrivals, &windows),
            Fact::Known(Arrival {
                period: 10,
                jitter: 1009
            })
        );
    }

    /// A pool callback on a cycle of messages, through itself or another of
    /// the pool's, is named, and one fed in a line is not.
    #[test]
    fn a_cycle_through_a_pool_is_named() {
        let after = |p: &str| Release::After {
            callback: p.into(),
            transit: Fact::Known(0),
        };
        let cyclic = |p: &Pool, name: &str| {
            let in_pool: BTreeMap<&str, usize> = p
                .thread
                .callbacks
                .iter()
                .map(|c| (c.name.as_str(), 0))
                .collect();
            pool_arrival(
                name,
                std::slice::from_ref(p),
                &in_pool,
                &BTreeMap::new(),
                &BTreeMap::new(),
                &mut Vec::new(),
            )
        };
        let own = pool(vec![0], vec![("a", 1, after("a"))]);
        assert!(matches!(cyclic(&own, "a"), Fact::Missing(m) if m.contains("cycle")));
        let two = pool(vec![0], vec![("a", 1, after("b")), ("b", 1, after("a"))]);
        assert!(matches!(cyclic(&two, "a"), Fact::Missing(m) if m.contains("cycle")));
        let line = pool(
            vec![0],
            vec![
                ("a", 1, every(100, 0)),
                ("b", 1, after("a")),
                ("c", 1, after("b")),
            ],
        );
        assert_eq!(
            cyclic(&line, "c"),
            Fact::Known(Arrival {
                period: 100,
                jitter: 0
            })
        );
    }

    /// The round limit is the number of rounds after the first: a system
    /// that settles in round `m` is settled with a limit of `m - 1`, and cut
    /// short with `m - 2`. Cut short, a consumer of the pool's message is
    /// unsettled, and another bound of the CPUs keeps its figure with the
    /// reason.
    #[test]
    fn the_round_limit_counts_rounds() {
        // a, released by a timer on CPU 1 above it, releases `c` on CPU 0
        // above it: each round moves c's jitter until it settles.
        let mut cpu0 = Core::default();
        cpu0.threads.push(thread(
            "c",
            20,
            Fact::Known(3),
            Release::After {
                callback: "a".into(),
                transit: Fact::Known(1),
            },
        ));
        let mut cpu1 = Core::default();
        cpu1.threads
            .push(thread("t", 30, Fact::Known(4), every(50, 0)));
        let p = pool(vec![0, 1], vec![("a", 10, every(50, 0))]);
        let cores = vec![cpu0, cpu1];
        let calls = std::cell::Cell::new(0);
        let full = settle_within(
            64,
            &cores,
            std::slice::from_ref(&p),
            |c| {
                calls.set(calls.get() + 1);
                (crate::analyse(c), c.to_vec())
            },
            |(a, c): &(Analysis, Vec<Core>)| (a, c.as_slice()),
            |(a, _): &mut (Analysis, Vec<Core>)| a,
        );
        // Round 0, a round per round until the releases repeat in round m,
        // and the last.
        let m = calls.get() - 1;
        assert!(m >= 3, "settles in round {m}: too soon to tell");
        let c = |s: &Settled<(Analysis, Vec<Core>)>| {
            s.cpus
                .0
                .verdicts
                .iter()
                .flatten()
                .find(|v| v.callback == "c")
                .unwrap()
                .clone()
        };
        let t = |s: &Settled<(Analysis, Vec<Core>)>| {
            s.cpus
                .0
                .verdicts
                .iter()
                .flatten()
                .find(|v| v.callback == "t")
                .unwrap()
                .clone()
        };
        assert!(bounded(&c(&full)).is_some());
        let just = run(&cores, std::slice::from_ref(&p), m - 1);
        assert_eq!(c(&just).outcome, c(&full).outcome);
        let cut = run(&cores, std::slice::from_ref(&p), m - 2);
        assert_eq!(c(&cut).outcome, Outcome::Unsettled);
        assert_eq!(cut.pools[0][0].outcome, Outcome::Unsettled);
        // t is no consumer: it keeps its figure, with the reason.
        assert!(matches!(
            &t(&cut).outcome,
            Outcome::Unbounded { known: Some(_), .. }
        ));
        assert!(missing(&t(&cut))[0].contains("settle"));
    }

    /// #522: a pool pinned one worker per CPU is bounded by the least of the
    /// serialised and the pinned bound, with the pinned verdict's terms.
    /// Two callbacks of different groups, 4 and 5 every 100 on two CPUs:
    /// serialised, a waits for b (5) and runs (4), 9; pinned, b counts
    /// ceil(5 / 2) = 3. In one group, b counts in full again.
    #[test]
    fn a_pinned_pool_takes_the_least_bound() {
        let cores = vec![Core::default(), Core::default()];
        let free = pool(
            vec![0, 1],
            vec![("a", 4, every(100, 0)), ("b", 5, every(100, 0))],
        );
        let mut apart = free.clone();
        apart.pinned = Some(vec![0, 1]);
        let mut together = free.clone();
        together.pinned = Some(vec![0, 0]);
        let a = |p: &Pool| bounded(&run(&cores, std::slice::from_ref(p), 30).pools[0][0]);
        assert_eq!(a(&free), Some(9));
        assert_eq!(a(&apart), Some(7));
        assert_eq!(a(&together), Some(9));
        let s = run(&cores, std::slice::from_ref(&apart), 30);
        assert!(
            s.pools[0][0]
                .shares
                .iter()
                .any(|x| x.name.contains("one of 2 workers")),
            "{:?}",
            s.pools[0][0].shares
        );
    }

    /// [`pinned_all`] returns its fixed point: each bound, given the others'
    /// as carries, gives itself again, and is above the bound the costs alone
    /// as carries give where a carried run reaches a window: c, 5 every 10
    /// beside a and b of 1, is 7 with their costs as carries and 9 at the
    /// fixed point.
    #[test]
    fn the_pinned_bounds_are_their_own_carries() {
        let p = pool(
            vec![0, 1],
            vec![
                ("a", 1, every(10, 0)),
                ("b", 1, every(10, 0)),
                ("c", 5, every(10, 0)),
            ],
        );
        let cpus = vec![Core::default(), Core::default()];
        let groups = [0, 1, 2];
        let found: Vec<Ns> = pinned_all(&p.thread, &groups, 2, &cpus, Fact::Known(0), 50)
            .into_iter()
            .map(|v| bounded(&v.unwrap()).unwrap())
            .collect();
        let again = |carry: &[Option<Ns>]| -> Vec<Ns> {
            (0..3)
                .map(|k| {
                    let core =
                        pinned(&p.thread, k, &groups, 2, &cpus, Fact::Known(0), carry).unwrap();
                    bounded(&crate::analyse(&[core]).verdicts[0][0]).unwrap()
                })
                .collect()
        };
        let carry: Vec<Option<Ns>> = found.iter().copied().map(Some).collect();
        assert_eq!(again(&carry), found);
        assert_eq!(found, [5, 5, 9]);
        assert_eq!(again(&[Some(1), Some(1), Some(5)]), [5, 5, 7]);
    }

    /// The serialised core charges the work of the set's CPUs that can delay
    /// the pool late by its response less its cost (#594): the pool's window
    /// starts at a release of its work, not at a quiet instant of the CPU,
    /// so a run of that work released earlier can still be pending. A thread
    /// at the pool's own priority, which the pool can delay, and one above
    /// it both are; one below is not charged at all. A load takes the CPU's
    /// busy period of the pool's priority.
    #[test]
    fn the_set_s_work_is_charged_late_by_its_response_less_its_cost() {
        let mut cpu1 = Core::default();
        cpu1.threads
            .push(thread("equal", 10, Fact::Known(3), every(100, 0)));
        cpu1.threads
            .push(thread("above", 20, Fact::Known(2), every(50, 1)));
        cpu1.threads
            .push(thread("below", 5, Fact::Known(4), every(100, 0)));
        cpu1.loads.push(Load {
            name: "an interrupt".into(),
            above: None,
            work: Fact::Known((
                1,
                Arrival {
                    period: 40,
                    jitter: 0,
                },
            )),
            also: vec![(
                2,
                Arrival {
                    period: 200,
                    jitter: 0,
                },
            )],
            after: None,
        });
        let p = pool(vec![0, 1], vec![("p", 4, every(100, 0))]);
        let found = run(&[Core::default(), cpu1], &[p], 64);
        let (a, _) = &found.cpus;
        let bound = |name: &str| {
            let v = a.verdicts[1].iter().find(|v| v.callback == name).unwrap();
            bounded(v).unwrap()
        };
        let core = &found.serialised[0];
        let jitter = |name: &str| {
            let t = core.threads.iter().find(|t| t.name == name).unwrap();
            match t.callbacks[0].releases[0] {
                Release::Every(Fact::Known(a)) => a.jitter,
                _ => panic!("{name} has no arrival"),
            }
        };
        assert_eq!(jitter("equal"), bound("equal") - 3);
        assert_eq!(jitter("above"), 1 + bound("above") - 2);
        assert!(
            bound("equal") > 3,
            "the equal thread waits for the pool's work"
        );
        assert!(core.threads.iter().all(|t| t.name != "below"));
        // The interrupt: the longest busy period of the pool's priority on
        // the CPU, each pair by its own cost.
        let load = core
            .loads
            .iter()
            .find(|l| l.name == "an interrupt")
            .unwrap();
        let Fact::Known((1, Arrival { jitter: j, .. })) = load.work else {
            panic!("{:?}", load.work)
        };
        assert!(j > 0);
        assert_eq!(load.also[0].1.jitter, j - 1);
        // And the pool's bound counts them: above what it was with no carry.
        assert!(bounded(&found.pools[0][0]).is_some());
    }

    /// Where the CPU's busy period at the pool's priority has no bound, a
    /// load there cannot be charged late by it, and the pool names that.
    #[test]
    fn a_load_with_no_busy_period_to_carry_in_is_named() {
        let mut cpu1 = Core::default();
        cpu1.threads.push(thread(
            "unknown",
            20,
            Fact::Missing("its cost".into()),
            every(100, 0),
        ));
        cpu1.loads.push(Load {
            name: "an interrupt".into(),
            above: None,
            work: Fact::Known((
                1,
                Arrival {
                    period: 40,
                    jitter: 0,
                },
            )),
            also: vec![],
            after: None,
        });
        let p = pool(vec![0, 1], vec![("p", 4, every(100, 0))]);
        let found = run(&[Core::default(), cpu1], &[p], 64);
        let named = missing(&found.pools[0][0]);
        assert!(
            named
                .iter()
                .any(|m| m.contains("how long an interrupt can run into pool's window")),
            "{named:?}"
        );
    }

    fn load(name: &str, above: Option<i32>, cost: Ns, period: Ns) -> Load {
        Load {
            name: name.into(),
            above,
            also: Vec::new(),
            work: Fact::Known((cost, Arrival { period, jitter: 0 })),
            after: None,
        }
    }

    fn jitter_of(r: &Release) -> Option<Ns> {
        match r {
            Release::Every(Fact::Known(a)) => Some(a.jitter),
            Release::After {
                transit: Fact::Known(w),
                ..
            } => Some(*w),
            _ => None,
        }
    }

    /// What a pool's certificate states of the work that can delay it
    /// (format 11's `above`): each thread of the set at the pool's priority
    /// or above, with its cost and tail, its release, whether it is at the
    /// pool's priority, its bound there, and the callback whose message
    /// releases it; each load that delays the pool. Nothing less urgent.
    #[test]
    fn above_states_the_work_that_can_delay_the_pool() {
        let mut cpu0 = Core::default();
        let mut hi = thread("hi", 20, Fact::Known(3), every(100, 0));
        hi.callbacks[0].tail = 1;
        cpu0.threads.push(hi);
        cpu0.threads
            .push(thread("eq", 10, Fact::Known(2), every(50, 0)));
        cpu0.threads
            .push(thread("lo", 5, Fact::Known(2), every(50, 0)));
        cpu0.threads.push(thread(
            "unknown",
            15,
            Fact::Missing("its cost".into()),
            every(100, 0),
        ));
        cpu0.loads.push(load("irq", None, 1, 1000));
        cpu0.loads.push(load("eqload", Some(10), 1, 1000));
        cpu0.loads.push(load("lowload", Some(5), 1, 1000));
        // Released by the pool's own message (#528): `above` names its
        // sender, and its release is the one the analysis states for it.
        cpu0.threads.push(thread(
            "fed",
            15,
            Fact::Known(1),
            Release::After {
                callback: "a".into(),
                transit: Fact::Known(0),
            },
        ));
        let p = pool(vec![0, 1], vec![("a", 10, every(200, 0))]);
        let s = run(&[cpu0, Core::default()], std::slice::from_ref(&p), 64);
        let above = &s.above[0];
        let names: BTreeSet<&str> = above.iter().map(|a| a.name.as_str()).collect();
        assert_eq!(
            names,
            ["hi", "eq", "unknown", "irq", "eqload", "fed"].into(),
            "{above:#?}"
        );
        let get = |n: &str| above.iter().find(|a| a.name == n).unwrap();
        let hi = get("hi");
        assert_eq!(
            hi.work,
            Fact::Known((
                4,
                Arrival {
                    period: 100,
                    jitter: 0
                }
            ))
        );
        assert_eq!((hi.cpu, hi.equal, hi.from.as_deref()), (0, false, None));
        let hi_bound = s.cpus.0.verdicts[0]
            .iter()
            .find(|v| v.callback == "hi")
            .and_then(bounded);
        assert!(hi_bound.is_some());
        assert_eq!(hi.bound, hi_bound);
        assert_ne!(get("eq").bound, hi_bound, "each its own bound");
        assert!(get("eq").equal && get("eqload").equal);
        assert!(!get("irq").equal);
        assert!(matches!(get("unknown").work, Fact::Missing(ref m) if m == "its cost"));
        let fed = get("fed");
        assert_eq!((fed.cpu, fed.from.as_deref()), (0, Some("a")));
        let stated = match s.cpus.0.stated_release("fed") {
            Some(a) => Fact::Known((1, a)),
            None => Fact::Missing("how often fed is released".into()),
        };
        assert_eq!(fed.work, stated);
    }

    /// The carry-in raises the releases of the work that delays the pool,
    /// timer and message alike, by its bound less its cost, and of the
    /// loads that delay it; nothing less urgent, and not the pool's own work.
    #[test]
    fn the_carry_in_raises_only_what_delays_the_pool() {
        let mut k = Core::default();
        k.threads
            .push(thread("hi", 20, Fact::Known(3), every(100, 0)));
        k.threads.push(thread(
            "msg",
            15,
            Fact::Known(2),
            Release::After {
                callback: "hi".into(),
                transit: Fact::Known(1),
            },
        ));
        k.threads
            .push(thread("lo", 5, Fact::Known(2), every(100, 0)));
        k.loads.push(load("irq", None, 1, 1000));
        k.loads.push(load("lowload", Some(5), 1, 1000));
        k.loads
            .push(load(&format!("a{}", work_name("x")), None, 1, 1000));
        let bound = |n: &str, b| Verdict {
            callback: n.into(),
            outcome: Outcome::Bounded(b),
            best: 0,
            shares: vec![],
        };
        let verdicts = vec![bound("hi", 7), bound("msg", 6), bound("lo", 9)];
        let whole = k.clone();
        let p = pool(vec![0], vec![("a", 10, every(200, 0))]).thread;
        let missing = carry_in(&mut k, &verdicts, &whole, &p);
        assert!(missing.is_empty(), "{missing:?}");
        let rel = |n: &str| {
            jitter_of(&k.threads.iter().find(|t| t.name == n).unwrap().callbacks[0].releases[0])
        };
        assert_eq!(rel("hi"), Some(4));
        assert_eq!(rel("msg"), Some(1 + 4));
        assert_eq!(rel("lo"), Some(0));
        let load_jitter = |n: &str| match &k.loads.iter().find(|l| l.name == n).unwrap().work {
            Fact::Known((_, a)) => a.jitter,
            _ => unreachable!(),
        };
        assert!(load_jitter("irq") > 0);
        assert_eq!(load_jitter("lowload"), 0);
        assert_eq!(load_jitter(&format!("a{}", work_name("x"))), 0);
    }

    /// A busy period that does not end says why: the fact missing where one
    /// is, else that the CPU is overloaded.
    #[test]
    fn a_busy_period_without_an_end_says_why() {
        let mut k = Core::default();
        k.threads.push(thread(
            "hi",
            20,
            Fact::Missing("hi's cost".into()),
            every(100, 0),
        ));
        assert!(matches!(busy_period(&k, 10), Fact::Missing(m) if m.contains("hi's cost")));
        let mut k = Core::default();
        k.threads
            .push(thread("hi", 20, Fact::Known(100), every(100, 0)));
        assert!(matches!(busy_period(&k, 10), Fact::Missing(m) if m.contains("overloaded")));
        let mut k = Core::default();
        k.threads
            .push(thread("hi", 20, Fact::Known(3), every(100, 0)));
        assert_eq!(busy_period(&k, 10), Fact::Known(4));
    }

    /// Pinned, a message from another of the pool's callbacks releases as
    /// often as its producer, late by the producer's jitter, its carry and
    /// the transit.
    #[test]
    fn pinned_releases_an_internal_message_as_often_as_its_producer() {
        let p = pool(
            vec![0, 1],
            vec![
                ("a", 10, every(100, 2)),
                (
                    "b",
                    5,
                    Release::After {
                        callback: "a".into(),
                        transit: Fact::Known(1),
                    },
                ),
            ],
        );
        let cpus = [Core::default(), Core::default()];
        let core = pinned(
            &p.thread,
            1,
            &[0, 1],
            2,
            &cpus,
            Fact::Known(0),
            &[Some(7), Some(7)],
        )
        .expect("every release known");
        let b = core
            .threads
            .iter()
            .flat_map(|t| &t.callbacks)
            .find(|c| c.name == "b")
            .unwrap();
        assert_eq!(
            b.releases,
            [Release::Every(Fact::Known(Arrival {
                period: 100,
                jitter: 2 + 7 + 1
            }))]
        );
    }

    /// A thread of the set that the pool's own message releases keeps that
    /// release in the pool's serialised core (#528), found by its own name
    /// among the cores given.
    #[test]
    fn a_thread_the_pool_releases_keeps_its_message_in_the_serialised_core() {
        let mut cpu0 = Core::default();
        cpu0.threads
            .push(thread("first", 30, Fact::Known(1), every(100, 0)));
        cpu0.threads.push(thread(
            "hi",
            20,
            Fact::Known(1),
            Release::After {
                callback: "a".into(),
                transit: Fact::Known(0),
            },
        ));
        let p = pool(vec![0], vec![("a", 10, every(200, 0))]);
        let s = run(&[cpu0], std::slice::from_ref(&p), 64);
        let hi = s.serialised[0]
            .threads
            .iter()
            .flat_map(|t| &t.callbacks)
            .find(|c| c.name == "hi")
            .unwrap();
        assert!(
            matches!(hi.releases.as_slice(), [Release::After { callback, .. }] if callback == "a"),
            "{:?}",
            hi.releases
        );
    }
}
