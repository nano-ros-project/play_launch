//! Command handlers

pub mod cap_status;
pub mod capabilities;
pub mod check;
pub(crate) mod common;
pub mod context;
pub mod contract;
pub mod dump;
pub mod export;
pub mod launch;
pub mod log;
pub mod measure;
pub mod migrate;
pub mod migrated;
pub mod plot;
pub mod resolve;
pub mod run;
pub mod run_control;
pub(crate) mod signal_handler;
pub mod startup_reconcile;
pub mod up;

// Re-export command handlers
pub use capabilities::{handle_setcap, handle_verify};
pub use check::handle_check;
pub use context::handle_context;
pub use contract::{handle_contract_capture, handle_contract_eject};
pub use dump::handle_dump;
pub use export::handle_export;
pub use launch::handle_launch;
pub use measure::handle_measure;
pub use migrate::handle_migrate;
pub use plot::handle_plot;
pub use resolve::handle_resolve;
pub use run::handle_run;
pub use up::handle_up;

// `parse_launch_arguments` was a byte-identical copy of the library's. One
// implementation, in the library, re-exported here so call sites read
// unchanged (CLAUDE.md: shared logic goes in the library, never in a CLI).
pub(crate) use ros_launch_resolve::verbs::parse_launch_arguments;

/// A partial model on disk (#406), as `resolve --missing-packages collect`
/// writes one: one node that was resolved, and one missing package with an
/// XML reference.
#[cfg(test)]
pub(crate) fn partial_model_file() -> (tempfile::TempDir, std::path::PathBuf) {
    use ros_launch_manifest_model::{
        NodeInstance, PackageReference, SCHEMA_VERSION, Skipped, SourceOrigin, SystemModel,
        UnresolvedPackage,
    };
    let mut model = SystemModel::default();
    model.meta.version = SCHEMA_VERSION;
    model.meta.partial = true;
    model.meta.unresolved_packages = vec![UnresolvedPackage {
        package: "planning_launch".to_string(),
        referenced_by: vec![PackageReference {
            origin: SourceOrigin {
                file: "launch/bringup.launch.xml".to_string(),
                line: Some(4),
                key: None,
            },
            scope: Some("bringup/bringup.launch.xml".to_string()),
            skipped: Skipped::Include,
        }],
    }];
    model.structure.nodes.insert(
        "/talker".to_string(),
        NodeInstance {
            pkg: Some("demo_nodes_cpp".to_string()),
            exec: Some("talker".to_string()),
            ..Default::default()
        },
    );
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("system_model.yaml");
    std::fs::write(&path, model.to_yaml_string().unwrap()).unwrap();
    (dir, path)
}
