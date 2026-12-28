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

use crate::{Blocking, Core, Dispatch, Fact, Ns, Release, Thread};
use std::collections::BTreeSet;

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
