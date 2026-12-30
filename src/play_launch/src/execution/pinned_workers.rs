//! A real-time multi-threaded container whose workers are pinned, one per
//! CPU of its set (#522).
//!
//! `play_launch_container`'s `PinnedExecutor` pins worker `i` alone to the
//! `i`-th CPU of `PLAY_LAUNCH_EXECUTOR_CPUS`. With each worker on a known CPU
//! the response-time analysis credits the CPUs the executor runs on, where a
//! worker free on the set is bounded as if every worker ran on one CPU. The
//! apply sweep keeps each worker's own pin and the audit accepts it
//! ([`crate::sched::AppliedTask::workers_pinned`]).
//!
//! The executor dispatches by rclcpp#2702's rule (play_launch_container#13),
//! which keeps a mutually exclusive group of two or more callbacks from
//! starving, so such a group stays in the pool ([`GROUPS_ENV`], #572).

use super::callback_order::Executor;
use crate::{
    cli::options::ContainerMode,
    sched::{AppliedTask, CpuSet, SchedPolicy},
};

/// The variable `play_launch_container` reads.
pub const ENV: &str = "PLAY_LAUNCH_EXECUTOR_CPUS";

/// Set to [`GROUPS_IN_POOL`], `play_launch_container` keeps a mutually
/// exclusive group of two or more callbacks in the pinned pool, where its
/// fair dispatch keeps it from starving; unset, the container gives such a
/// group a thread of its own, as before #572.
pub const GROUPS_ENV: &str = "PLAY_LAUNCH_EXECUTOR_GROUPS";

/// [`GROUPS_ENV`]'s value that keeps every group in the pool.
pub const GROUPS_IN_POOL: &str = "pool";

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
    task.cpus.clone().filter(|c| c.cpus().len() > 1)
}

/// `2,3`, as the container reads it.
pub fn value(cpus: &CpuSet) -> String {
    cpus.cpus()
        .iter()
        .map(u32::to_string)
        .collect::<Vec<_>>()
        .join(",")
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
        // A fixed priority of 1 pins too: no group runs below the workers
        // any more (#572).
        let bottom = AppliedTask {
            priority: 1,
            ..fifo.clone()
        };
        assert_eq!(on(&bottom, &mt, false, obs, auto).as_deref(), Some("2,3"));
    }
}
