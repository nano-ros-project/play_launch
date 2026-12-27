//! What a recorded run's transport backs (#375).
//!
//! A run made with `composable_node_loading.intra_process_off` loaded the
//! composables it names with rclcpp's intra-process comms off, which their
//! launch file turns on: their messages were copied through the middleware
//! instead of handed over by pointer. Figures from that run describe that
//! transport, not the one the launch file runs in production, and `check
//! --against` says so.

use ros_launch_manifest_check::{Diagnostic, Severity};
use std::path::Path;

/// One `against-transport-differs` (info) per composable the run loaded with
/// intra-process comms off (`run_info.json`'s `intra_process_off`). `run`
/// is the run directory, or a file in it or its `interception/`.
pub fn transport_differs(run: &Path) -> Vec<Diagnostic> {
    let Some(info) = run
        .ancestors()
        .take(3)
        .map(|d| d.join("run_info.json"))
        .find(|p| p.is_file())
        .and_then(|p| std::fs::read_to_string(p).ok())
        .and_then(|t| serde_json::from_str::<serde_json::Value>(&t).ok())
    else {
        return Vec::new();
    };
    info["intra_process_off"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|v| v.as_str())
        .map(|fqn| Diagnostic {
            rule_id: "against-transport-differs".into(),
            severity: Severity::Info,
            message: format!(
                "{fqn}: {} loaded it with rclcpp's intra-process comms off \
                 (composable_node_loading.intra_process_off), which its launch file turns on. Its \
                 messages were copied through the middleware, so a bound or budget this run \
                 backs for it holds for that transport, not for the intra-process one it has \
                 when launched as written",
                run.display()
            ),
            path: format!("structure.nodes.{fqn}"),
            span: None,
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Each composable the run loaded with intra-process comms off is named;
    /// a run without the field names none.
    #[test]
    fn a_run_with_intra_process_off_says_its_transport_differed() {
        let dir = tempfile::tempdir().unwrap();
        assert!(transport_differs(dir.path()).is_empty());
        std::fs::write(
            dir.path().join("run_info.json"),
            r#"{"intra_process_off": ["/ipc/listener"]}"#,
        )
        .unwrap();
        let d = transport_differs(dir.path());
        assert_eq!(d.len(), 1);
        assert_eq!(d[0].rule_id, "against-transport-differs");
        assert!(
            d[0].message.starts_with("/ipc/listener: "),
            "{}",
            d[0].message
        );
    }
}
