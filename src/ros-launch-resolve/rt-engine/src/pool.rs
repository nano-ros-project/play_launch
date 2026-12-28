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
//! states it ([`crate::certificate::Unfit::Pooled`]).

use crate::{
    Analysis, Arrival, Blocking, Core, Dispatch, Fact, Load, Ns, Outcome, Release, Thread, Verdict,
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
    let outside: Vec<String> = core
        .threads
        .iter()
        .flat_map(|t| &t.callbacks)
        .flat_map(|c| &c.releases)
        .filter_map(|r| match r {
            Release::After { callback, .. } if !names.contains(callback.as_str()) => {
                Some(callback.clone())
            }
            _ => None,
        })
        .collect();
    for producer in outside {
        pool.missing.push(format!(
            "how often a thread that can delay {} runs: a message from {producer}, which \
             is on no CPU of its set, releases it",
            pool.name
        ));
    }
    core.threads.insert(0, pool);
    core
}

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
/// kernel's limit). A callback released by several streams one of which is a
/// pool's, a jitter that runs away, and rounds that do not settle are named.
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
    let mut last: Option<BTreeMap<String, Fact<Arrival>>> = None;
    // The CPUs' own releases, before any pool's message is stated: what a
    // CPU thread's message into a pool starts from.
    let mut stated = Some(stated_of(&analyse_cpus(cores), &view));
    let mut round = 0;
    loop {
        round += 1;
        // What each pool's callback is released by, from the last round.
        let mut arrivals: BTreeMap<String, Fact<Arrival>> = BTreeMap::new();
        let prior = stated.as_ref();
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
        for core in &mut patched {
            for cb in core.threads.iter_mut().flat_map(|t| &mut t.callbacks) {
                let from_pool = cb.releases.iter().any(|r| {
                    matches!(r, Release::After { callback, .. } if in_pool.contains_key(callback.as_str()))
                });
                if !from_pool {
                    continue;
                }
                let a = match cb.releases.as_slice() {
                    [Release::After { callback, transit }] => {
                        message(callback, transit, &arrivals, &windows)
                    }
                    _ => Fact::Missing(format!(
                        "how often {} runs: several streams release it, one of them a message \
                         from a multi-threaded executor on several CPUs",
                        cb.name
                    )),
                };
                arrivals.insert(cb.name.clone(), a.clone());
                fed.insert(cb.name.clone());
                cb.releases = vec![Release::Every(a)];
            }
        }
        for pool in pools {
            for &c in &pool.set {
                patched[c].loads.extend(work_of(pool, &arrivals));
            }
        }
        // Settled once the releases repeat.
        if last.as_ref() == Some(&arrivals) || round > rounds {
            let unsettled = last.as_ref() != Some(&arrivals);
            let mut cpus = analyse_cpus(&patched);
            let mut verdicts = pool_verdicts(cores, pools, &arrivals, &cpus, &view);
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
            };
        }
        let cpus = analyse_cpus(&patched);
        let verdicts = pool_verdicts(cores, pools, &arrivals, &cpus, &view);
        let (analysis, _) = view(&cpus);
        windows = analysis
            .verdicts
            .iter()
            .flatten()
            .chain(verdicts.iter().flatten())
            .map(|v| {
                let w = match &v.outcome {
                    Outcome::Bounded(x) => Fact::Known(*x),
                    _ => Fact::Missing(format!("a response time for {}", v.callback)),
                };
                (v.callback.clone(), w)
            })
            .collect();
        stated = Some(stated_of(&cpus, &view));
        last = Some(arrivals);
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
    prior: Option<&BTreeMap<String, Fact<Arrival>>>,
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
                match prior.and_then(|p| p.get(callback)) {
                    Some(a) => a.clone(),
                    None if prior.is_none() => {
                        return Fact::Missing(format!("how often {callback} is released"));
                    }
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
pub fn work_of(pool: &Pool, arrivals: &BTreeMap<String, Fact<Arrival>>) -> Vec<Load> {
    let t = &pool.thread;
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
                    Fact::Known((c.saturating_add(cb.tail), *a))
                }
                (None, Fact::Known(_), None) => {
                    Fact::Missing(format!("how often {} is released", cb.name))
                }
            },
        })
        .collect()
}

/// What ends the name of a pool's work on a CPU of the set `label` names.
pub fn work_name(label: &str) -> String {
    format!("{WORK}{label}")
}

/// What every name of a pool's work on a CPU holds.
pub const WORK: &str = ", a multi-threaded executor free on ";

/// Each pool serialised onto one CPU, its releases stated, over the CPUs of
/// its set as the analysis states them less its own work.
fn pool_verdicts<T>(
    given: &[Core],
    pools: &[Pool],
    arrivals: &BTreeMap<String, Fact<Arrival>>,
    cpus: &T,
    view: &impl Fn(&T) -> (&Analysis, &[Core]),
) -> Vec<Vec<Verdict>> {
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
            let set: Vec<Core> = pool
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
                            && let [Release::After { callback, .. }] = o.releases.as_slice()
                            && mine.contains(callback.as_str())
                        {
                            cb.releases = o.releases.clone();
                        }
                    }
                    k
                })
                .collect();
            let n = t.callbacks.len();
            let core = serialized(&t, &set, pool.wake.clone());
            let mut v = crate::analyse(&[core]).verdicts.swap_remove(0);
            v.truncate(n);
            v
        })
        .collect()
}
