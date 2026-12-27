//! `composable_node_loading.intra_process_off` (#375): composables loaded
//! with rclcpp's intra-process comms off, so their messages go through
//! `rcl_publish`/`rcl_take`, where the interceptor reads each one's stamp.
//!
//! Applied once, to the model the run is spawned from, by setting the
//! composable's `use_intra_process_comms` extra argument to `false`: the
//! LoadNode request, the run-time monitor's list of intra-process
//! composables (`ros_launch_resolve::ros::intra_process::composables`) and
//! everything else that reads the model then agree on what the run did.
//!
//! This changes the system under test. Each subscriber gets a copy through
//! the middleware where intra-process comms handed over a pointer, which
//! costs CPU, memory bandwidth and latency. So the run records which
//! composables it applied to (`run_info.json`'s `intra_process_off`), and
//! `measure` and `check --against` say that figures from such a run are not
//! the production figures for them.

use glob::Pattern;
use ros_launch_manifest_model::SystemModel;
use ros_launch_resolve::ros::composable_processes::ComposableProcesses;

/// The extra argument launch_ros reads into a composable's node options.
const ARG: &str = "use_intra_process_comms";

/// What the setting did.
#[derive(Debug, Default, PartialEq)]
pub struct Applied {
    /// Composables loaded with intra-process comms off, which their launch
    /// file turns on.
    pub off: Vec<String>,
    /// Matched composables with a process of their own, where the setting
    /// changes nothing.
    pub own_process: Vec<String>,
    /// Globs that matched no composable whose launch file turns the comms on.
    pub unmatched: Vec<String>,
}

/// Apply `globs` to `model`: the model to spawn from (`None` when nothing
/// changed) and what was done. A glob that does not parse is an error.
pub fn apply(
    model: &SystemModel,
    globs: &[String],
    processes: &ComposableProcesses,
) -> eyre::Result<(Option<SystemModel>, Applied)> {
    let mut applied = Applied::default();
    if globs.is_empty() {
        return Ok((None, applied));
    }
    let patterns = globs
        .iter()
        .map(|g| {
            Pattern::new(g)
                .map_err(|e| eyre::eyre!("composable_node_loading.intra_process_off: '{g}': {e}"))
        })
        .collect::<eyre::Result<Vec<_>>>()?;
    let mut used = vec![false; patterns.len()];
    let mut out = model.clone();
    for (fqn, node) in out.structure.nodes.iter_mut() {
        let on = node.container.is_some()
            && node
                .extra_args
                .get(ARG)
                .is_some_and(|v| v.eq_ignore_ascii_case("true"));
        if !on {
            continue;
        }
        let mut hit = false;
        for (p, u) in patterns.iter().zip(used.iter_mut()) {
            if p.matches(fqn) {
                *u = true;
                hit = true;
            }
        }
        if !hit {
            continue;
        }
        if processes.own_process(fqn) {
            applied.own_process.push(fqn.clone());
        } else {
            node.extra_args.insert(ARG.to_string(), "false".to_string());
            applied.off.push(fqn.clone());
        }
    }
    applied.unmatched = globs
        .iter()
        .zip(used)
        .filter(|(_, u)| !u)
        .map(|(g, _)| g.clone())
        .collect();
    applied.off.sort();
    applied.own_process.sort();
    Ok(((!applied.off.is_empty()).then_some(out), applied))
}

/// The sentence a figure from such a run carries, for `composable`.
pub fn caveat(composable: &str) -> String {
    format!(
        "{composable} ran with rclcpp's intra-process comms off \
         (composable_node_loading.intra_process_off), which its launch file turns on: its \
         messages were copied through the middleware, so costs and latencies taken from this \
         run are not its production figures"
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use ros_launch_manifest_model::NodeInstance;

    fn model() -> SystemModel {
        let mut m = SystemModel::default();
        let node = |intra: Option<&str>| {
            let mut n = NodeInstance {
                container: Some("/ipc/ipc_container".into()),
                ..Default::default()
            };
            if let Some(v) = intra {
                n.extra_args.insert(ARG.into(), v.into());
            }
            n
        };
        m.structure
            .nodes
            .insert("/ipc/talker".into(), node(Some("true")));
        m.structure
            .nodes
            .insert("/ipc/listener".into(), node(Some("True")));
        m.structure.nodes.insert("/ipc/plain".into(), node(None));
        m
    }

    #[test]
    fn nothing_changes_without_a_glob() {
        let (m, a) = apply(&model(), &[], &ComposableProcesses::default()).unwrap();
        assert!(m.is_none());
        assert_eq!(a, Applied::default());
    }

    /// A matched composable whose launch file turns the comms on is loaded
    /// with them off; one that does not, and a glob matching nothing, are
    /// left alone and reported.
    #[test]
    fn a_matched_composable_is_loaded_with_the_comms_off() {
        let globs = vec!["/ipc/listener".to_string(), "/nowhere/*".to_string()];
        let (m, a) = apply(&model(), &globs, &ComposableProcesses::default()).unwrap();
        let m = m.unwrap();
        assert_eq!(m.structure.nodes["/ipc/listener"].extra_args[ARG], "false");
        assert_eq!(m.structure.nodes["/ipc/talker"].extra_args[ARG], "true");
        assert!(!m.structure.nodes["/ipc/plain"].extra_args.contains_key(ARG));
        assert_eq!(a.off, vec!["/ipc/listener".to_string()]);
        assert_eq!(a.unmatched, vec!["/nowhere/*".to_string()]);
    }

    #[test]
    fn a_bad_glob_is_refused() {
        assert!(
            apply(
                &model(),
                &["[".to_string()],
                &ComposableProcesses::default()
            )
            .is_err()
        );
    }
}
