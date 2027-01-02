//! Why the middleware's locks leave a CPU's bounds withheld, process by
//! process (play_launch #124, step C).
//!
//! A middleware's mutexes are plain: no priority inheritance, no ceiling. A
//! plain lock is analysable only as ros-contract #138 states it (format 3,
//! `answer_sound_plain`): every taker a stated task on one level, on one CPU,
//! with no critical section that suspends, no yield while holding, and no
//! mutex shared with another process. This module says, for each real-time
//! process on a CPU, which of those the plan and its environment do not
//! give. It changes no verdict: the bound stays withheld, and the reason now
//! names the way out.
//!
//! What is checked, per process:
//! - its middleware's threads are load, not stated tasks: always, since no
//!   platform key states them as tasks yet (ros-contract #171), and nros
//!   241's ruling on #124 counts only stated takers;
//! - its threads at more than one priority, or not confined to one CPU;
//! - Fast DDS with shared memory possible: its port mutexes are shared
//!   between processes;
//! - Fast DDS on any transport: play_launch #244 saw its holders sleep in
//!   steady state, with a CPU per node and with shared memory off;
//! - a DDS configuration file, which may set its threads' scheduling (or,
//!   for Cyclone, turn on iceoryx's shared memory) and is not read;
//! - an RMW whose locks nobody measured.

use super::{
    dds_env,
    middleware_env::declared,
    sched_rta::cpu_of,
    shm_inversion::{PROFILE_FILES, may_share_memory, process_of},
};
use ros_launch_manifest_model::SystemModel;
use ros_launch_manifest_sched::ResolvedTaskTable;
use std::collections::{BTreeMap, BTreeSet};

/// The middleware's threads are not stated tasks: ros-contract #138 counts
/// only stated takers.
pub const NOT_TASKS: &str = "its middleware's threads are load, not tasks stated with a level, a \
                             cost per job and a release bound (ros-contract #138 counts only \
                             stated takers; state them as `measured.<target>.middleware_tasks`, \
                             which `play_launch measure` writes)";

#[derive(Default)]
struct Process {
    priorities: BTreeSet<i64>,
    cpus: BTreeSet<u32>,
    /// A task of it is not confined to one CPU.
    roams: bool,
}

/// The RMW each process of the model runs (#643), by process (the
/// executor's name): what its launch sets, else what the launch starts
/// from, else the distribution's default. `inherited` reads the
/// environment the launch starts from.
pub fn rmw_per_process(
    model: &SystemModel,
    processes: &crate::ros::composable_processes::ComposableProcesses,
    inherited: impl Fn(&str) -> Option<String>,
) -> BTreeMap<String, String> {
    let nodes = &model.structure.nodes;
    let mut out = BTreeMap::new();
    for name in nodes.keys() {
        let process = process_of(model, name, processes);
        let Some(node) = nodes.get(process) else {
            continue;
        };
        let rmw = match declared(node, "RMW_IMPLEMENTATION") {
            Some(own) => own,
            None => inherited("RMW_IMPLEMENTATION"),
        }
        .filter(|v| !v.is_empty())
        .or_else(|| dds_env::default_of("RMW_IMPLEMENTATION").map(str::to_string));
        if let Some(rmw) = rmw {
            out.insert(process.to_string(), rmw);
        }
    }
    out
}

/// For each CPU a real-time process is confined to, one line per such
/// process naming why its middleware's locks are not analysable there.
/// `inherited` reads the environment the launch starts from.
pub fn per_cpu(
    model: &SystemModel,
    plan: &ResolvedTaskTable,
    processes: &crate::ros::composable_processes::ComposableProcesses,
    inherited: impl Fn(&str) -> Option<String>,
) -> BTreeMap<u32, Vec<String>> {
    let mut by_process: BTreeMap<&str, Process> = BTreeMap::new();
    for task in &plan.tasks {
        if !matches!(task.sched_class.as_deref(), Some("SCHED_FIFO" | "SCHED_RR")) {
            continue;
        }
        let cpu = cpu_of(task);
        for node in &task.members {
            let p = by_process
                .entry(process_of(model, node, processes))
                .or_default();
            if let Some(level) = task.priority.level() {
                p.priorities.insert(level);
            }
            match cpu {
                Some(c) => {
                    p.cpus.insert(c);
                }
                None => p.roams = true,
            }
        }
    }
    let nodes = &model.structure.nodes;
    let mut out: BTreeMap<u32, Vec<String>> = BTreeMap::new();
    for (name, p) in &by_process {
        let Some(node) = nodes.get(*name) else {
            continue;
        };
        let env = |var: &str| match declared(node, var) {
            Some(own) => own,
            None => inherited(var),
        };
        let set = |var: &str| env(var).filter(|v| !v.is_empty());
        let mut why = vec![NOT_TASKS.to_string()];
        if p.priorities.len() > 1 {
            let levels: Vec<String> = p.priorities.iter().map(|l| l.to_string()).collect();
            why.push(format!(
                "its threads run at more than one priority ({})",
                levels.join(", ")
            ));
        }
        if p.roams || p.cpus.len() > 1 {
            why.push("its threads are not confined to one CPU".to_string());
        }
        let rmw = set("RMW_IMPLEMENTATION")
            .or_else(|| dds_env::default_of("RMW_IMPLEMENTATION").map(str::to_string))
            .unwrap_or_default();
        if rmw.contains("fastrtps") || rmw.contains("fastdds") {
            if may_share_memory(&env) {
                why.push(
                    "Fast DDS may use shared memory, whose port mutexes are shared between \
                     processes (set `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`)"
                        .to_string(),
                );
            }
            why.push(
                "Fast DDS's lock holders were seen to sleep in steady state, with a CPU per \
                 node and with shared memory off (play_launch #244)"
                    .to_string(),
            );
            if let Some(var) = PROFILE_FILES.iter().find(|v| set(v).is_some()) {
                why.push(format!(
                    "`{var}` names a Fast DDS profile, which may set its threads' scheduling \
                     and is not read"
                ));
            }
        } else if rmw.contains("cyclonedds") {
            if set("CYCLONEDDS_URI").is_some() {
                why.push(
                    "`CYCLONEDDS_URI` names a Cyclone DDS configuration, which may set its \
                     threads' scheduling or turn on shared memory (iceoryx, whose mutexes are \
                     shared between processes), and is not read"
                        .to_string(),
                );
            }
        } else {
            why.push(format!(
                "nobody measured the locks of its middleware (`{}`)",
                if rmw.is_empty() { "unknown" } else { &rmw }
            ));
        }
        let line = format!("{name}: {}", why.join("; "));
        for c in &p.cpus {
            out.entry(*c).or_default().push(line.clone());
        }
    }
    out
}

/// The reason the lock's term gives on `cpu`, with the processes' lines.
pub fn explain(missing: &str, lines: &[String]) -> String {
    format!(
        "{missing}. A plain lock is analysable only when every taker is a stated task on one \
         level and one CPU, with no critical section that suspends and no mutex shared with \
         another process (ros-contract #138). Here: {}",
        lines.join(". ")
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use ros_launch_manifest_sched::{
        PosixAffinity, PosixPlacement, PosixSched, ResolvedTask, ResolvedTaskTable, types::Priority,
    };

    fn model(nodes: &str) -> SystemModel {
        let mut m = SystemModel::default();
        m.structure.nodes = serde_yaml_ng::from_str(nodes).unwrap();
        m
    }

    fn task(node: &str, level: i64, cpus: &[u32]) -> ResolvedTask {
        ResolvedTask {
            name: node.into(),
            sched_class: Some("SCHED_FIFO".into()),
            members: vec![node.into()],
            priority: Priority::Level(level),
            posix: Some(PosixPlacement {
                sched: PosixSched::Fifo {
                    priority: level as i32,
                },
                affinity: PosixAffinity::Cpus {
                    cpus: cpus.to_vec(),
                },
                uclamp: None,
            }),
            ..Default::default()
        }
    }

    fn reasons(nodes: &str, tasks: Vec<ResolvedTask>) -> BTreeMap<u32, Vec<String>> {
        per_cpu(
            &model(nodes),
            &ResolvedTaskTable { tasks },
            &crate::ros::composable_processes::ComposableProcesses::None,
            |_| None,
        )
    }

    const CYCLONE: &str = "env: [{ name: RMW_IMPLEMENTATION, value: rmw_cyclonedds_cpp }]";

    /// A Cyclone process on one CPU at one priority with no configuration
    /// lacks one thing only: its middleware's threads are not stated tasks.
    #[test]
    fn a_process_meeting_every_condition_but_stated_tasks_names_that_alone() {
        let got = reasons(
            &format!("/a: {{ scope: s, {CYCLONE} }}\n"),
            vec![task("/a", 20, &[4])],
        );
        assert_eq!(got.len(), 1);
        assert_eq!(got[&4], [format!("/a: {NOT_TASKS}")]);
    }

    /// The negative controls (#124 C): each breaks one condition, and the
    /// line names it beside the stated-task reason.
    #[test]
    fn each_broken_condition_is_named() {
        // Two priorities in one process (a node and its container's other
        // member, here two tasks of one node).
        let got = reasons(
            &format!("/a: {{ scope: s, {CYCLONE} }}\n"),
            vec![task("/a", 20, &[4]), task("/a", 22, &[4])],
        );
        assert!(
            got[&4][0].contains("more than one priority (20, 22)"),
            "{got:?}"
        );
        // Two CPUs.
        let got = reasons(
            &format!("/a: {{ scope: s, {CYCLONE} }}\n"),
            vec![task("/a", 20, &[4]), task("/a", 20, &[6])],
        );
        assert!(got[&4][0].contains("not confined to one CPU"), "{got:?}");
        assert!(got[&6][0].contains("not confined to one CPU"), "{got:?}");
        // Fast DDS with shared memory on: process-shared port mutexes, and
        // #244's sleeping holders.
        let got = reasons(
            "/a: { scope: s, env: [{ name: RMW_IMPLEMENTATION, value: rmw_fastrtps_cpp }] }\n",
            vec![task("/a", 20, &[4])],
        );
        assert!(got[&4][0].contains("shared between processes"), "{got:?}");
        assert!(got[&4][0].contains("play_launch #244"), "{got:?}");
        // Fast DDS on UDPv4: no shared mutex, still #244.
        let got = reasons(
            "/a: { scope: s, env: [{ name: RMW_IMPLEMENTATION, value: rmw_fastrtps_cpp }, \
             { name: FASTDDS_BUILTIN_TRANSPORTS, value: UDPv4 }] }\n",
            vec![task("/a", 20, &[4])],
        );
        assert!(!got[&4][0].contains("shared between processes"), "{got:?}");
        assert!(got[&4][0].contains("play_launch #244"), "{got:?}");
        // A process-shared mutex the plan cannot rule out: Cyclone with a
        // configuration that may turn on iceoryx.
        let got = reasons(
            "/a: { scope: s, env: [{ name: RMW_IMPLEMENTATION, value: rmw_cyclonedds_cpp }, \
             { name: CYCLONEDDS_URI, value: file:///c.xml }] }\n",
            vec![task("/a", 20, &[4])],
        );
        assert!(got[&4][0].contains("`CYCLONEDDS_URI`"), "{got:?}");
        assert!(got[&4][0].contains("shared between processes"), "{got:?}");
        // An RMW nobody measured.
        let got = reasons(
            "/a: { scope: s, env: [{ name: RMW_IMPLEMENTATION, value: rmw_zenoh_cpp }] }\n",
            vec![task("/a", 20, &[4])],
        );
        assert!(got[&4][0].contains("nobody measured the locks"), "{got:?}");
    }

    #[test]
    fn the_reason_names_the_rule_and_each_process() {
        let text = explain("the lock is plain", &["/a: x".into(), "/b: y".into()]);
        assert!(text.starts_with("the lock is plain. A plain lock is analysable only"));
        assert!(
            text.contains("(ros-contract #138). Here: /a: x. /b: y"),
            "{text}"
        );
    }
}
