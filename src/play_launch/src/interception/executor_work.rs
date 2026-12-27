//! The executor's own work around each callback, as a run recorded it
//! (play_launch #280), for `measure`.
//!
//! The interceptor charges by position (`play_launch_interception/src/jobs.rs`):
//! a callback's job runs from its take to the thread's next boundary, so the
//! executor's work after it is in its job (the search for the next ready
//! callback when another follows in the same wake-up, or, after a wake-up's
//! last callback, the search that finds nothing and the rebuilding of the wait
//! set up to `rcl_wait`). The first callback of a wake-up also carries `w`,
//! the work from the entry of `rcl_wait` to its take. A cost measured for a
//! callback therefore holds only the positions the run saw it in.
//!
//! Per process this finds the largest `w` and the largest work after a
//! callback, whichever callback they came from, and where each callback was
//! seen. Everything here is the largest SEEN in one run, not a bound.

use super::measure::{
    Dir, JobRecord, MESSAGE_TRIGGER, PICK_CARRIED_MAX_NS, PICK_SATURATED, Run, RunEvent,
    TIMER_TRIGGER,
};
use std::collections::{BTreeMap, HashMap};

/// A callback: its process (ring), what starts it, its timer or subscription.
pub type CallbackKey = (String, u8, u64);

/// Where a callback was seen in the wake-ups of its thread.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Positions {
    /// The first callback after a wait: it carried `w`.
    pub first: usize,
    /// Another callback of the same wake-up came after it.
    pub followed: usize,
    /// The wake-up's last: its job ran to the next `rcl_wait`.
    pub last: usize,
}

/// The largest of one kind of executor work, and the callback it came with.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Largest {
    pub ns: u64,
    pub from: String,
}

/// One process's executor work.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ExecutorWork {
    /// The most CPU time from the entry of `rcl_wait` to a callback's take.
    pub wait: Option<Largest>,
    /// The most CPU time a callback's job ran past its last publish: the
    /// executor's search for the next callback, or its wait-set rebuild.
    /// From the callbacks of a subscription that published only, since a job
    /// with no publish cannot be split into the callback and what follows.
    pub after: Option<Largest>,
    /// Of `wait`, split at the return of the wait (#234), in a run that
    /// recorded it: the most CPU time before the return (going to sleep and
    /// waking, the tail of the job before), and the most after it (picking
    /// and taking, the callback's own). A pick too long for the event to
    /// carry counts as all of its `w` after the return, and as
    /// `w - PICK_CARRIED_MAX_NS` before it: each the largest it can be.
    pub before_return: Option<Largest>,
    pub pick: Option<Largest>,
    pub positions: HashMap<CallbackKey, Positions>,
}

fn key(j: &JobRecord) -> CallbackKey {
    (j.n.clone(), j.k, j.id)
}

/// How `measure` names a callback.
fn label(run: &Run, j: &JobRecord, take: Option<&RunEvent>) -> String {
    match j.k {
        TIMER_TRIGGER => "a timer".to_string(),
        MESSAGE_TRIGGER => match take.and_then(|t| run.topics.get(&t.h)) {
            Some(topic) => format!("the subscription to {topic}"),
            None => "a subscription".to_string(),
        },
        _ => "a service callback".to_string(),
    }
}

/// By process. A run recorded before #280 has no `w`, and gives nothing.
pub fn of_run(run: &Run) -> BTreeMap<String, ExecutorWork> {
    let mut by_thread: HashMap<(&str, u32), Vec<&JobRecord>> = HashMap::new();
    for j in run.jobs.iter().chain(&run.message_jobs) {
        if j.w.is_none() || j.tid == 0 {
            continue;
        }
        by_thread.entry((&j.n, j.tid)).or_default().push(j);
    }
    // Takes and publishes by thread, in time order.
    let mut events: HashMap<u32, Vec<&RunEvent>> = HashMap::new();
    for e in &run.events {
        if e.tid != 0 {
            events.entry(e.tid).or_default().push(e);
        }
    }
    for v in events.values_mut() {
        v.sort_by_key(|e| e.t);
    }
    let inside = |j: &JobRecord| -> &[&RunEvent] {
        let Some(v) = events.get(&j.tid) else {
            return &[];
        };
        let start = j.t.saturating_sub(j.e);
        &v[v.partition_point(|e| e.t < start)..v.partition_point(|e| e.t <= j.t)]
    };

    let mut out: BTreeMap<String, ExecutorWork> = BTreeMap::new();
    for ((ring, _), mut jobs) in by_thread {
        jobs.sort_by_key(|j| j.t);
        let work = out.entry(ring.to_string()).or_default();
        for (i, j) in jobs.iter().enumerate() {
            let during = inside(j);
            let take = (j.k == MESSAGE_TRIGGER)
                .then(|| during.iter().find(|e| e.d == Dir::Take))
                .flatten()
                .copied();
            let w = j.w.unwrap_or(0) as u64;
            let first = w > 0;
            let next_first = jobs.get(i + 1).is_none_or(|n| n.w.unwrap_or(0) > 0);
            let p = work.positions.entry(key(j)).or_default();
            p.first += first as usize;
            if next_first {
                p.last += 1;
            } else {
                p.followed += 1;
            }
            if first && let Some(p) = j.p {
                let (pick, before) = if p == PICK_SATURATED {
                    (w, w.saturating_sub(PICK_CARRIED_MAX_NS.into()))
                } else {
                    let p = u64::from(p).min(w);
                    (p, w - p)
                };
                let from = || label(run, j, take);
                if work.pick.as_ref().is_none_or(|l| pick > l.ns) {
                    work.pick = Some(Largest {
                        ns: pick,
                        from: from(),
                    });
                }
                if work.before_return.as_ref().is_none_or(|l| before > l.ns) {
                    work.before_return = Some(Largest {
                        ns: before,
                        from: from(),
                    });
                }
            }
            if first && work.wait.as_ref().is_none_or(|l| w > l.ns) {
                work.wait = Some(Largest {
                    ns: w,
                    from: label(run, j, take),
                });
            }
            // Past the last publish: the take's and the publish's thread CPU
            // readings bracket the callback's own work.
            let publish = during.iter().rev().find(|e| e.d == Dir::Publish);
            if let (Some(t), Some(p)) = (take, publish)
                && p.c >= t.c
                && p.c - t.c <= j.c
            {
                // No more than the time on the wall: where the clock missed time
                // before the publish, the job's own cost holds it (#471).
                let after = (j.c - (p.c - t.c)).min(j.t.saturating_sub(p.t));
                if work.after.as_ref().is_none_or(|l| after > l.ns) {
                    work.after = Some(Largest {
                        ns: after,
                        from: label(run, j, Some(t)),
                    });
                }
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn job(id: u64, k: u8, end: u64, elapsed: u64, cpu: u64, w: u32) -> JobRecord {
        let p = (w > 0).then_some(w / 4);
        JobRecord {
            n: "/box".into(),
            id,
            k,
            t: end,
            e: elapsed,
            c: cpu,
            tid: 7,
            l: None,
            w: Some(w),
            p,
            x: false,
        }
    }

    fn event(d: Dir, h: u64, t: u64, c: u64) -> RunEvent {
        RunEvent {
            n: "/box".into(),
            d,
            h,
            s: 1,
            ns: t as u32,
            t,
            c,
            tid: 7,
        }
    }

    /// Two wake-ups. In the first, /a then /b run back to back; in the
    /// second, /b alone. /a publishes and its job runs 30 past the publish.
    fn run() -> Run {
        let mut r = Run::default();
        r.topics.insert(1, "/a".into());
        r.topics.insert(2, "/b".into());
        r.topics.insert(9, "/out".into());
        r.message_jobs = vec![
            job(10, MESSAGE_TRIGGER, 1_100, 100, 100, 40),
            job(20, MESSAGE_TRIGGER, 1_200, 100, 50, 0),
            job(20, MESSAGE_TRIGGER, 2_100, 100, 60, 70),
        ];
        r.events = vec![
            event(Dir::Take, 1, 1_000, 5_000),
            event(Dir::Publish, 9, 1_070, 5_070),
            event(Dir::Take, 2, 1_100, 5_100),
            event(Dir::Take, 2, 2_000, 6_000),
        ];
        r
    }

    #[test]
    fn each_callbacks_positions_and_the_largest_work_are_found() {
        let w = &of_run(&run())["/box"];
        let pos = |id| w.positions[&("/box".to_string(), MESSAGE_TRIGGER, id)];
        assert_eq!(
            pos(10),
            Positions {
                first: 1,
                followed: 1,
                last: 0
            }
        );
        assert_eq!(
            pos(20),
            Positions {
                first: 1,
                followed: 0,
                last: 2
            }
        );
        assert_eq!(
            w.wait,
            Some(Largest {
                ns: 70,
                from: "the subscription to /b".into()
            })
        );
        // 100 of CPU in /a's job, 70 of it up to the publish.
        assert_eq!(
            w.after,
            Some(Largest {
                ns: 30,
                from: "the subscription to /a".into()
            })
        );
    }

    /// #234: `w` split at the wait's return; a saturated pick counts as the
    /// whole `w` on the callback's side and leaves the least before it.
    #[test]
    fn the_wait_is_split_at_its_return() {
        let w = &of_run(&run())["/box"];
        // `w` 40 and 70, each a quarter after the return.
        assert_eq!(w.pick.as_ref().unwrap().ns, 17);
        assert_eq!(w.before_return.as_ref().unwrap().ns, 53);
        let mut r = run();
        r.message_jobs[2].w = Some(9_000_000);
        r.message_jobs[2].p = Some(PICK_SATURATED);
        let w = &of_run(&r)["/box"];
        assert_eq!(w.pick.as_ref().unwrap().ns, 9_000_000);
        assert_eq!(
            w.before_return.as_ref().unwrap().ns,
            9_000_000 - u64::from(PICK_CARRIED_MAX_NS)
        );
    }

    #[test]
    fn a_run_without_w_gives_nothing() {
        let mut r = run();
        for j in &mut r.message_jobs {
            j.w = None;
        }
        assert!(of_run(&r).is_empty());
    }
}
