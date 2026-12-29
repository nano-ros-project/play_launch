//! A real-time multi-threaded container whose workers are pinned, one per
//! CPU of its set (#522).
//!
//! `play_launch_container`'s `PinnedExecutor` pins worker `i` alone to the
//! `i`-th CPU of `PLAY_LAUNCH_EXECUTOR_CPUS`. With each worker on a known CPU
//! the response-time analysis credits the CPUs the executor runs on, where a
//! worker free on the set is bounded as if every worker ran on one CPU. The
//! apply sweep keeps each worker's own pin and the audit accepts it
//! ([`crate::sched::AppliedTask::workers_pinned`]).

use super::callback_order::Executor;
use crate::{
    cli::options::ContainerMode,
    sched::{AppliedTask, CpuSet, SchedPolicy},
};

/// The variable `play_launch_container` reads.
pub const ENV: &str = "PLAY_LAUNCH_EXECUTOR_CPUS";

/// The flag that makes `play_launch_container` multi-threaded.
const MULTI_THREADED: &str = "--use_multi_threaded_executor";
/// The flag that gives each composable an executor of its own.
const DEDICATED: &str = "--dedicated-executors";

/// The CPUs a container's workers are pinned to, in order, or `None`. Only
/// where the composables share the container's own executor: play_launch's
/// container (`observable`), multi-threaded, forking none of them, with
/// `realtime.executor: auto`, and placed real-time on a set of several CPUs.
/// One CPU needs no pins: every worker is there already.
pub fn cpus_for(
    task: Option<&AppliedTask>,
    args: &[String],
    forks: bool,
    mode: ContainerMode,
    setting: Executor,
) -> Option<CpuSet> {
    if mode != ContainerMode::Observable || setting != Executor::Auto || forks {
        return None;
    }
    let has = |flag: &str| args.iter().any(|a| a == flag);
    if !has(MULTI_THREADED) || has(DEDICATED) {
        return None;
    }
    let task = task?;
    if !matches!(task.policy, SchedPolicy::Fifo | SchedPolicy::Rr) {
        return None;
    }
    // #572: the pinned executor runs a mutually exclusive group of two or
    // more callbacks one priority below its workers, and below 1 there is
    // none. The analysis bounds such a container as a pool like any other.
    if task.priority <= 1 {
        return None;
    }
    task.cpus.clone().filter(|c| c.cpus().len() > 1)
}

/// Whether [`cpus_for`] declines only for the container's priority: it would
/// pin, but at a fixed priority of 1 there is no priority below the workers
/// for the pinned executor's exclusive groups (#572).
pub fn refused_at_bottom(
    task: Option<&AppliedTask>,
    args: &[String],
    forks: bool,
    mode: ContainerMode,
    setting: Executor,
) -> bool {
    task.is_some_and(|t| {
        let raised = AppliedTask {
            priority: 2,
            ..t.clone()
        };
        t.priority <= 1 && cpus_for(Some(&raised), args, forks, mode, setting).is_some()
    })
}

/// `2,3`, as the container reads it.
pub fn value(cpus: &CpuSet) -> String {
    cpus.cpus()
        .iter()
        .map(u32::to_string)
        .collect::<Vec<_>>()
        .join(",")
}

/// #572: the pinned executor makes a `pl-excl-*` thread for each mutually
/// exclusive group of two or more callbacks when it adds a composable, which
/// is after the container's schedule was applied, and the new thread inherits
/// the container's priority. This applies the schedule again, which gives such
/// a thread the priority below ([`crate::sched::for_thread`]), whenever one
/// appears, every half second until the returned guard is dropped. A thread
/// it misses or cannot set is the audit's (`sched_changed`).
pub fn watch_exclusive_threads(
    helper: Option<super::rt_helper_client::SchedHelper>,
    member: String,
    pid: u32,
    task: AppliedTask,
) -> AbortOnDrop {
    AbortOnDrop(tokio::spawn(async move {
        let mut seen = std::collections::BTreeSet::new();
        let mut tick = tokio::time::interval(std::time::Duration::from_millis(500));
        loop {
            tick.tick().await;
            let tids = crate::sched::thread_ids(pid);
            if tids.is_empty() {
                return;
            }
            let new: Vec<u32> = tids
                .into_iter()
                .filter(|t| {
                    !seen.contains(t)
                        && crate::sched::thread_name(pid, *t)
                            .starts_with(crate::sched::EXCLUSIVE_THREAD_PREFIX)
                })
                .collect();
            if new.is_empty() {
                continue;
            }
            if let Err(e) =
                super::rt_helper_client::apply_sched(helper.as_ref(), &member, pid, &task).await
            {
                tracing::warn!(
                    "{member}: cannot put the threads of its mutually exclusive callback groups \
                     one priority below its workers (#572): {e}"
                );
            }
            seen.extend(new);
        }
    }))
}

/// Aborts its task when dropped.
pub struct AbortOnDrop(tokio::task::JoinHandle<()>);

impl Drop for AbortOnDrop {
    fn drop(&mut self) {
        self.0.abort();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn task(policy: SchedPolicy, cpus: &[u32]) -> AppliedTask {
        AppliedTask {
            policy,
            priority: 20,
            nice: 0,
            cpus: Some(CpuSet::new(cpus.iter().copied())),
            uclamp: None,
            reservation: None,
            task_name: "box".into(),
            workers_pinned: false,
        }
    }

    #[test]
    fn only_a_real_time_shared_multi_threaded_container_on_several_cpus() {
        let mt = vec![MULTI_THREADED.to_string()];
        let fifo = task(SchedPolicy::Fifo, &[2, 3]);
        let on = |t: &AppliedTask, args: &[String], forks, mode, setting| {
            cpus_for(Some(t), args, forks, mode, setting).map(|c| value(&c))
        };
        let (obs, auto) = (ContainerMode::Observable, Executor::Auto);
        assert_eq!(on(&fifo, &mt, false, obs, auto).as_deref(), Some("2,3"));
        assert_eq!(on(&fifo, &[], false, obs, auto), None, "one thread");
        let dedicated = vec![MULTI_THREADED.to_string(), DEDICATED.to_string()];
        assert_eq!(on(&fifo, &dedicated, false, obs, auto), None);
        assert_eq!(on(&fifo, &mt, true, obs, auto), None, "it forks");
        for mode in [ContainerMode::Isolated, ContainerMode::Stock] {
            assert_eq!(on(&fifo, &mt, false, mode, auto), None, "{mode:?}");
        }
        assert_eq!(on(&fifo, &mt, false, obs, Executor::Stock), None);
        assert_eq!(
            on(&task(SchedPolicy::Fifo, &[2]), &mt, false, obs, auto),
            None
        );
        assert_eq!(
            on(&task(SchedPolicy::Other, &[2, 3]), &mt, false, obs, auto),
            None
        );
        assert_eq!(cpus_for(None, &mt, false, obs, auto), None);
        // #572: at priority 1 there is none below for the exclusive groups.
        let bottom = AppliedTask {
            priority: 1,
            ..fifo.clone()
        };
        assert_eq!(on(&bottom, &mt, false, obs, auto), None);
        assert!(refused_at_bottom(Some(&bottom), &mt, false, obs, auto));
        assert!(!refused_at_bottom(Some(&fifo), &mt, false, obs, auto));
        assert!(!refused_at_bottom(Some(&bottom), &[], false, obs, auto));
    }
}
