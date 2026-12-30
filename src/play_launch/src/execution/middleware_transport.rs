//! The transport the platform file states for the real-time processes'
//! middleware (`realization.middleware.transport`, ros-contract v0.3.94;
//! #628 P2, `docs/design/middleware-locks.md` 2.1), applied to them.
//!
//! Under `udpv4` a real-time process's Fast DDS runs with UDP over IPv4 only
//! (`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`), so none of its middleware mutexes
//! lies in shared memory where another process, at another priority, takes
//! it. Its peers keep their own transports: Fast DDS matches the two by
//! locator. The run reads each real-time process's mappings back
//! (`health::transport`), so a transport set elsewhere, or not set at all,
//! is reported rather than assumed.

use std::collections::{BTreeSet, HashMap};

use ros_launch_manifest_types::realization::MiddlewareTransport as Stated;
use tracing::{info, warn};

use super::{
    context::{ComposableNodeContext, NodeContainerContext, NodeContext},
    sched_plan::SchedPlan,
};
use crate::health::transport::{self, MeasuredFor, Transport};

/// Fast DDS's switch for its built-in transports.
pub const ENV: &str = "FASTDDS_BUILTIN_TRANSPORTS";

/// What Health judges against, from the platform file's two keys.
pub fn stated(
    transport: Option<Stated>,
    range: Option<ros_launch_resolve::ros::host_terms::MiddlewareTransport>,
) -> transport::Stated {
    transport::Stated {
        transport: transport.map(|t| match t {
            Stated::Udpv4 => Transport::Udpv4,
            Stated::Shm => Transport::Shm,
            Stated::Default => Transport::Default,
        }),
        measured_for: range.map(|r| MeasuredFor {
            max_message_bytes: r.max_message_bytes,
            max_rate_hz: r.max_rate_hz,
            run: r.run,
        }),
    }
}

/// Whether the RMW a process runs is Fast DDS: named so, or unnamed (the
/// default RMW of every distribution play_launch ships for).
fn fast_dds(rmw: Option<&str>) -> bool {
    rmw.is_none_or(|r| r.is_empty() || r.contains("fastrtps") || r.contains("fastdds"))
}

/// Holds every real-time process to UDP when `stated` says so: each plain
/// node the plan schedules as real-time, and each container one of whose
/// members (itself or a composable) is. A process whose launch file sets the
/// switch itself keeps its value, and is named.
pub fn apply(
    stated: &transport::Stated,
    source: &str,
    plan: &SchedPlan,
    nodes: &mut [NodeContext],
    containers: &mut [NodeContainerContext],
    composables: &[ComposableNodeContext],
) {
    let real_time: BTreeSet<&str> = plan.real_time_nodes().map(|(fqn, _)| fqn).collect();
    let mut targets: Vec<(String, &mut HashMap<String, String>)> = Vec::new();
    for ctx in nodes {
        if let Some(fqn) = ctx.model_fqn.clone()
            && real_time.contains(fqn.as_str())
        {
            targets.push((fqn, &mut ctx.cmdline.env));
        }
    }
    for ctx in containers {
        let Some(fqn) = ctx.node_context.model_fqn.clone() else {
            continue;
        };
        let has_one = real_time.contains(fqn.as_str())
            || composables.iter().any(|l| {
                l.record.target_container_name == fqn
                    && l.model_fqn
                        .as_deref()
                        .is_some_and(|m| real_time.contains(m))
            });
        if has_one {
            targets.push((fqn, &mut ctx.node_context.cmdline.env));
        }
    }
    hold(stated, source, targets);
}

/// The real-time processes as `run` names them (it has no model): each
/// node whose name the plan schedules as real-time.
pub fn apply_named<'a>(
    stated: &transport::Stated,
    source: &str,
    plan: &SchedPlan,
    nodes: impl IntoIterator<Item = (String, &'a mut HashMap<String, String>)>,
) {
    let real_time: BTreeSet<&str> = plan.real_time_nodes().map(|(fqn, _)| fqn).collect();
    let targets = nodes
        .into_iter()
        .filter(|(fqn, _)| real_time.contains(fqn.as_str()))
        .collect();
    hold(stated, source, targets);
}

/// Sets the switch on each target under `udpv4`, and says what it did.
fn hold(
    stated: &transport::Stated,
    source: &str,
    targets: Vec<(String, &mut HashMap<String, String>)>,
) {
    if stated.transport != Some(Transport::Udpv4) {
        return;
    }
    let inherited = std::env::var("RMW_IMPLEMENTATION").ok();
    let mut held = Vec::new();
    let mut kept = Vec::new();
    let mut other_rmw = Vec::new();
    for (name, env) in targets {
        match hold_one(env, inherited.as_deref()) {
            Outcome::Held => held.push(name),
            Outcome::Kept => kept.push(name),
            Outcome::OtherRmw(rmw) => other_rmw.push(format!("{name} ({rmw})")),
        }
    }
    if !held.is_empty() {
        info!(
            "The real-time processes' middleware is held to UDP ({source}): {}",
            held.join(", ")
        );
    }
    if !kept.is_empty() {
        warn!(
            "The platform file states UDP only for the real-time processes ({source}), and {} \
             set {ENV} themselves: their own value is kept, and what they use is read back",
            kept.join(", ")
        );
    }
    if !other_rmw.is_empty() {
        warn!(
            "The platform file states UDP only for the real-time processes ({source}); {} run \
             another RMW, which play_launch does not configure: what they use is read back",
            other_rmw.join(", ")
        );
    }
}

#[derive(Debug, PartialEq)]
enum Outcome {
    Held,
    Kept,
    OtherRmw(String),
}

fn hold_one(env: &mut HashMap<String, String>, inherited: Option<&str>) -> Outcome {
    let rmw = env
        .get("RMW_IMPLEMENTATION")
        .cloned()
        .or(inherited.map(str::to_string));
    if !fast_dds(rmw.as_deref()) {
        Outcome::OtherRmw(rmw.unwrap_or_default())
    } else if env.contains_key(ENV) {
        Outcome::Kept
    } else {
        env.insert(ENV.into(), "UDPv4".into());
        Outcome::Held
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_process_is_held_unless_it_sets_the_switch_or_runs_another_rmw() {
        let mut env = HashMap::new();
        assert_eq!(hold_one(&mut env, None), Outcome::Held);
        assert_eq!(env.get(ENV).map(String::as_str), Some("UDPv4"));
        let mut own = HashMap::from([(ENV.to_string(), "DEFAULT".to_string())]);
        assert_eq!(hold_one(&mut own, None), Outcome::Kept);
        assert_eq!(own.get(ENV).map(String::as_str), Some("DEFAULT"));
        let mut cyclone = HashMap::new();
        assert_eq!(
            hold_one(&mut cyclone, Some("rmw_cyclonedds_cpp")),
            Outcome::OtherRmw("rmw_cyclonedds_cpp".into())
        );
        assert!(cyclone.is_empty());
    }

    #[test]
    fn only_fast_dds_is_configured() {
        assert!(fast_dds(None));
        assert!(fast_dds(Some("")));
        assert!(fast_dds(Some("rmw_fastrtps_cpp")));
        assert!(fast_dds(Some("rmw_fastrtps_dynamic_cpp")));
        assert!(!fast_dds(Some("rmw_cyclonedds_cpp")));
        assert!(!fast_dds(Some("rmw_zenoh_cpp")));
    }

    #[test]
    fn the_platform_files_keys_become_what_health_judges() {
        let s = stated(
            Some(Stated::Udpv4),
            Some(ros_launch_resolve::ros::host_terms::MiddlewareTransport {
                max_message_bytes: 38,
                max_rate_hz: 50.0,
                run: "r".into(),
            }),
        );
        assert_eq!(s.transport, Some(Transport::Udpv4));
        assert_eq!(s.measured_for.map(|m| m.max_message_bytes), Some(38));
        assert_eq!(stated(None, None), transport::Stated::default());
    }
}
