//! `--missing-packages collect`: the partial model (play_launch #386, #406).
//!
//! In collect mode a resolve records every package the launch tree locates
//! and that is not installed (`play_launch_parser::missing_packages`). When
//! it recorded any, the tree is PARTIAL: what depended on those packages was
//! skipped or holds a placeholder. The model is still written, at the output
//! path, but it says so (ros-contract v0.3.72, rlm #154):
//!
//! ```yaml
//! meta:
//!   version: 8
//!   ...
//!   partial: true
//!   unresolved_packages:
//!   - package: planning_launch
//!     referenced_by:
//!     - origin: {file: launch/bringup.launch.xml, line: 4}
//!       scope: bringup/bringup.launch.xml
//!       skipped: include
//! ```
//!
//! A partial model is written at schema 8 and a complete one at 7
//! (`SystemModel::to_yaml_string`), so a reader older than 8 refuses a
//! partial model by its version, and a complete model is byte-identical to
//! what a resolve without the flag writes. Every consumer that would spawn
//! or derive from a model refuses a partial one ([`refuse_partial`], through
//! `SystemModel::ensure_complete`).
//!
//! Packages are in the order they were first asked for, each reference in
//! resolve order. `origin` is the file relative to the bringup root as
//! `meta.inputs` records it, and the line where the frontend has one (XML
//! yes, YAML and `.launch.py` no). `scope` is the model's scope key
//! (`structure.scopes`) of the file the reference was evaluated in.
//! `skipped` is `include` (a subtree was not evaluated) or `value` (a
//! placeholder was left in a value).
//!
//! A package a `$(command …)` failed on (xacro's `PackageNotFoundError`,
//! #434) is a `value` reference on the element that ran the command. What
//! the command said about where it looked the package up (xacro's macro,
//! file and include chain) has no field in the contract's reference, so it
//! goes to `meta.diagnostics` ([`detail_diagnostics`]):
//! `missing-package: <pkg> not found by a command substitution at
//! <file>:<line> (<xacro's lines>)`.
//!
//! Until #406 the list went to a sidecar, `<stem>.unresolved.yaml`, and no
//! model was written; the sidecar is retired.

use std::path::Path;

use ros_launch_manifest_model::{
    PackageReference, Skipped as ModelSkipped, SourceOrigin, SystemModel, UnresolvedPackage,
};

pub use play_launch_parser::missing_packages::{MissingPackages, Skipped, UnresolvedPackageRef};

use crate::ros::launch_dump::LaunchDump;

/// The model's `meta.unresolved_packages` from the parser's references.
/// `input_base` is what the model records `meta.inputs` relative to;
/// `fallback_file` names a reference whose file the parser did not know
/// (the root launch file).
pub fn unresolved_packages(
    refs: &[UnresolvedPackageRef],
    dump: &LaunchDump,
    input_base: Option<&Path>,
    fallback_file: &Path,
) -> Vec<UnresolvedPackage> {
    let mut packages: Vec<UnresolvedPackage> = Vec::new();
    for r in refs {
        let file = r.file.as_deref().map(Path::new).unwrap_or(fallback_file);
        let reference = PackageReference {
            origin: SourceOrigin {
                file: ros_launch_manifest_model::input_path_string(file, input_base),
                line: r.line,
                key: None,
            },
            scope: r
                .scope
                .and_then(|id| crate::ros::model_builder::file_scope_key(dump, id)),
            skipped: match r.skipped {
                Skipped::Include => ModelSkipped::Include,
                Skipped::Value => ModelSkipped::Value,
            },
        };
        match packages.iter_mut().find(|p| p.package == r.package) {
            Some(p) => {
                if !p.referenced_by.contains(&reference) {
                    p.referenced_by.push(reference);
                }
            }
            None => packages.push(UnresolvedPackage {
                package: r.package.clone(),
                referenced_by: vec![reference],
            }),
        }
    }
    packages
}

/// The `meta.diagnostics` lines for references that say more than their
/// file and line (#434): a `$(command …)` that failed on a package it looked
/// up, with where the command placed the lookup (xacro's macro, file and
/// include chain). The contract's [`PackageReference`] has no field for it,
/// so it rides in a diagnostic, one per distinct reference, in resolve order.
pub fn detail_diagnostics(
    refs: &[UnresolvedPackageRef],
    input_base: Option<&Path>,
    fallback_file: &Path,
) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    for r in refs {
        let Some(detail) = &r.detail else {
            continue;
        };
        let file = r.file.as_deref().map(Path::new).unwrap_or(fallback_file);
        let mut at = ros_launch_manifest_model::input_path_string(file, input_base);
        if let Some(line) = r.line {
            at.push_str(&format!(":{line}"));
        }
        let line = format!(
            "missing-package: {} not found by a command substitution at {at} ({detail})",
            r.package
        );
        if !out.contains(&line) {
            out.push(line);
        }
    }
    out
}

/// One line per package: its name, where it was first asked for, and how
/// many more times.
fn package_lines(packages: &[UnresolvedPackage]) -> String {
    let mut s = String::new();
    for p in packages {
        let at = match p.referenced_by.first() {
            Some(first) => match first.origin.line {
                Some(line) => format!(" ({}:{line}", first.origin.file),
                None => format!(" ({}", first.origin.file),
            },
            None => String::new(),
        };
        let close = match (at.is_empty(), p.referenced_by.len().saturating_sub(1)) {
            (true, _) => String::new(),
            (false, 0) => ")".to_string(),
            (false, n) => format!(", and {n} more)"),
        };
        s.push_str(&format!("  {}{at}{close}\n", p.package));
    }
    s
}

/// The few lines for stderr: what is missing, and how often it is asked for.
pub fn summary(packages: &[UnresolvedPackage]) -> String {
    format!(
        "{} package(s) the launch tree needs are not installed:\n{}",
        packages.len(),
        package_lines(packages)
    )
}

/// Refuse a partial model (#406): `verb` spawns, exports or derives from the
/// model read from `path`, and a partial one left parts of the launch tree
/// out. The error names every missing package, where it was first asked
/// for, and what to do.
pub fn refuse_partial(model: &SystemModel, path: &Path, verb: &str) -> eyre::Result<()> {
    let Err(e) = model.ensure_complete() else {
        return Ok(());
    };
    eyre::bail!(
        "`{verb}` refuses {}: {e}.\n{}\
         It was written by `resolve --missing-packages collect`, which leaves out what \
         those packages would have added. Install them (build them in the workspace, or \
         `rosdep install` the released ones), then resolve again. `context {} --tree` \
         shows what this partial model did resolve.",
        path.display(),
        package_lines(&model.meta.unresolved_packages),
        path.display(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::verbs::{ParserBackend, ResolveInputs, resolve};

    /// The parser's fixtures (see its README): `prefix/` registers only
    /// `mp_present`.
    fn fixtures() -> std::path::PathBuf {
        std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../parser/crates/play_launch_parser/tests/fixtures/missing_packages")
    }

    fn inputs(launch: &str, out: &Path, missing: MissingPackages) -> ResolveInputs {
        ResolveInputs {
            observed: None,
            package_or_path: fixtures().join(launch).display().to_string(),
            launch_file: None,
            launch_arguments: Vec::new(),
            bringup_root: Some(fixtures()),
            contracts: Vec::new(),
            no_provider_contracts: true,
            sched: None,
            system: None,
            target: "posix".to_string(),
            parser: ParserBackend::Rust,
            out: out.display().to_string(),
            explain: false,
            composable_processes: Default::default(),
            accept_errors: Vec::new(),
            selection: None,
            missing_packages: missing,
        }
    }

    /// Resolve `parent.launch.xml` in collect mode into `dir`: the partial
    /// model's path and text.
    fn partial_model(dir: &Path) -> (std::path::PathBuf, String) {
        let out = dir.join("system_model.yaml");
        let _ =
            resolve::run(inputs("parent.launch.xml", &out, MissingPackages::Collect)).unwrap_err();
        let text = std::fs::read_to_string(&out).unwrap();
        (out, text)
    }

    fn reference(file: &str, line: u32, scope: &str, skipped: ModelSkipped) -> PackageReference {
        PackageReference {
            origin: SourceOrigin {
                file: file.to_string(),
                line: Some(line),
                key: None,
            },
            scope: Some(scope.to_string()),
            skipped,
        }
    }

    fn package(name: &str, r: PackageReference) -> UnresolvedPackage {
        UnresolvedPackage {
            package: name.to_string(),
            referenced_by: vec![r],
        }
    }

    /// What `parent.launch.xml` leaves out, in the order it is asked for.
    /// Every reference is XML, so every one keeps its line.
    fn expected() -> Vec<UnresolvedPackage> {
        vec![
            package(
                "mp_missing_nested",
                reference(
                    "prefix/share/mp_present/launch/present.launch.xml",
                    5,
                    "mp_present/present.launch.xml",
                    ModelSkipped::Value,
                ),
            ),
            package(
                "mp_missing_launch",
                reference(
                    "parent.launch.xml",
                    4,
                    "parent.launch.xml",
                    ModelSkipped::Include,
                ),
            ),
            package(
                "mp_missing_arg",
                reference(
                    "parent.launch.xml",
                    5,
                    "parent.launch.xml",
                    ModelSkipped::Value,
                ),
            ),
            package(
                "mp_missing_params",
                reference(
                    "parent.launch.xml",
                    7,
                    "parent.launch.xml",
                    ModelSkipped::Value,
                ),
            ),
        ]
    }

    #[test]
    fn a_partial_tree_writes_a_partial_model_at_schema_8_and_fails() {
        let _g = crate::verbs::tests::AmentGuard::set(&fixtures().join("prefix"));
        let dir = tempfile::tempdir().unwrap();
        let out = dir.path().join("system_model.yaml");
        let err = resolve::run(inputs("parent.launch.xml", &out, MissingPackages::Collect))
            .unwrap_err()
            .to_string();
        assert!(
            err.contains("partial") && err.contains(&out.display().to_string()),
            "{err}"
        );
        let text = std::fs::read_to_string(&out).unwrap();
        assert!(text.contains("\n  version: 8\n"), "{text}");
        assert!(text.contains("\n  partial: true\n"), "{text}");
        let model = SystemModel::from_yaml_str(&text).unwrap();
        assert!(model.meta.partial);
        assert_eq!(model.meta.unresolved_packages, expected(), "{text}");
        // What was evaluated is in it: the talker, whose parameter file was
        // the missing package's, and the included `mp_present` file.
        assert!(model.structure.nodes.contains_key("/talker"), "{text}");
        assert!(
            model
                .structure
                .scopes
                .contains_key("mp_present/present.launch.xml"),
            "{text}"
        );
        // The sidecar is retired: the model is the only file written.
        let names: Vec<_> = std::fs::read_dir(dir.path())
            .unwrap()
            .map(|e| e.unwrap().file_name().into_string().unwrap())
            .collect();
        assert_eq!(names, vec!["system_model.yaml".to_string()]);
    }

    /// A partial model reads back with its fields, and writes back the
    /// same bytes.
    #[test]
    fn a_partial_model_round_trips_with_its_fields() {
        let _g = crate::verbs::tests::AmentGuard::set(&fixtures().join("prefix"));
        let dir = tempfile::tempdir().unwrap();
        let (_, text) = partial_model(dir.path());
        let model = SystemModel::from_yaml_str(&text).unwrap();
        assert_eq!(model.to_yaml_string().unwrap(), text);
        let again = SystemModel::from_yaml_str(&model.to_yaml_string().unwrap()).unwrap();
        assert_eq!(again, model);
        assert!(again.meta.partial);
        assert_eq!(again.meta.unresolved_packages, expected());
        // The shape a consumer (rosup) reads: an XML reference has its line.
        assert!(
            text.contains(
                "  - package: mp_missing_launch\n    referenced_by:\n    - origin:\n        \
                 file: parent.launch.xml\n        line: 4\n      scope: parent.launch.xml\n      \
                 skipped: include\n"
            ),
            "{text}"
        );
    }

    #[test]
    fn a_complete_tree_writes_the_same_bytes_as_the_default_mode() {
        let _g = crate::verbs::tests::AmentGuard::set(&fixtures().join("prefix"));
        let dir = tempfile::tempdir().unwrap();
        let out = dir.path().join("system_model.yaml");
        resolve::run(inputs(
            "all_present.launch.xml",
            &out,
            MissingPackages::Collect,
        ))
        .unwrap();
        let model = std::fs::read_to_string(&out).unwrap();
        assert!(model.contains("\n  version: 7\n"), "{model}");
        assert!(!model.contains("partial"), "{model}");
        assert!(!model.contains("unresolved"), "{model}");
        assert!(!model.contains(play_launch_parser::missing_packages::PLACEHOLDER_ROOT));
        // Byte-for-byte what the default mode writes.
        let default_out = dir.path().join("default.yaml");
        resolve::run(inputs(
            "all_present.launch.xml",
            &default_out,
            MissingPackages::Error,
        ))
        .unwrap();
        assert_eq!(model, std::fs::read_to_string(&default_out).unwrap());
        assert!(
            SystemModel::from_yaml_str(&model)
                .unwrap()
                .ensure_complete()
                .is_ok()
        );
    }

    #[test]
    fn the_default_mode_fails_at_the_first_missing_package_and_writes_nothing() {
        let _g = crate::verbs::tests::AmentGuard::set(&fixtures().join("prefix"));
        let dir = tempfile::tempdir().unwrap();
        let out = dir.path().join("system_model.yaml");
        let err = resolve::run(inputs("parent.launch.xml", &out, MissingPackages::Error))
            .unwrap_err()
            .to_string();
        assert!(
            err.contains("Package 'mp_missing_nested' not found"),
            "{err}"
        );
        assert_eq!(std::fs::read_dir(dir.path()).unwrap().count(), 0);
    }

    /// #434: a `$(command …)` that fails as xacro does on a package it cannot
    /// find. Collect mode records the package, with the command's location
    /// of it in a diagnostic, and goes on to the include after it.
    #[test]
    fn a_package_a_command_cannot_find_is_in_the_partial_model() {
        let _g = crate::verbs::tests::AmentGuard::set(&fixtures().join("prefix"));
        let dir = tempfile::tempdir().unwrap();
        let out = dir.path().join("system_model.yaml");
        let err = resolve::run(inputs("command.launch.xml", &out, MissingPackages::Collect))
            .unwrap_err()
            .to_string();
        assert!(err.contains("partial"), "{err}");
        let text = std::fs::read_to_string(&out).unwrap();
        let model = SystemModel::from_yaml_str(&text).unwrap();
        assert!(model.meta.partial, "{text}");
        assert_eq!(
            model.meta.unresolved_packages,
            vec![
                package(
                    "mp_missing_urdf",
                    reference(
                        "command.launch.xml",
                        2,
                        "command.launch.xml",
                        ModelSkipped::Value
                    ),
                ),
                package(
                    "mp_missing_after_command",
                    reference(
                        "command.launch.xml",
                        5,
                        "command.launch.xml",
                        ModelSkipped::Include
                    ),
                ),
            ],
            "{text}"
        );
        let diag = "missing-package: mp_missing_urdf not found by a command substitution at \
                    command.launch.xml:2 (when instantiating macro: sensor_kit_macro \
                    (/ws/share/kit_description/urdf/sensor_kit.xacro); in file: \
                    /ws/share/kit_description/urdf/sensors.xacro; included from: \
                    /ws/share/vehicle_description/urdf/vehicle.xacro)";
        assert!(
            model.meta.diagnostics.iter().any(|d| d == diag),
            "{:#?}",
            model.meta.diagnostics
        );
        // The node is in the model, its description a placeholder.
        assert!(
            model.structure.nodes.contains_key("/robot_state_publisher"),
            "{text}"
        );

        // The default mode fails at the command, as `ros2 launch` would,
        // and writes nothing.
        let dir = tempfile::tempdir().unwrap();
        let out = dir.path().join("system_model.yaml");
        let err = resolve::run(inputs("command.launch.xml", &out, MissingPackages::Error))
            .unwrap_err()
            .to_string();
        assert!(
            err.contains("executed command failed")
                && err.contains("package 'mp_missing_urdf' not found"),
            "{err}"
        );
        assert_eq!(std::fs::read_dir(dir.path()).unwrap().count(), 0);
    }

    /// The stale-model rule: the partial model replaces an earlier model at
    /// its own output path, so nothing there describes another tree, and no
    /// other file is touched.
    #[test]
    fn a_partial_run_replaces_the_model_at_its_own_output_path_and_nothing_else() {
        let _g = crate::verbs::tests::AmentGuard::set(&fixtures().join("prefix"));
        let dir = tempfile::tempdir().unwrap();
        let out = dir.path().join("system_model.yaml");
        let other = dir.path().join("other_model.yaml");
        std::fs::write(&out, "an earlier, complete model\n").unwrap();
        std::fs::write(&other, "someone else's model\n").unwrap();
        let _ =
            resolve::run(inputs("parent.launch.xml", &out, MissingPackages::Collect)).unwrap_err();
        let text = std::fs::read_to_string(&out).unwrap();
        assert!(SystemModel::from_yaml_str(&text).unwrap().meta.partial);
        assert_eq!(
            std::fs::read_to_string(&other).unwrap(),
            "someone else's model\n"
        );
    }

    #[test]
    fn with_dash_o_dash_the_partial_model_goes_to_stdout_and_nothing_is_written() {
        let _g = crate::verbs::tests::AmentGuard::set(&fixtures().join("prefix"));
        let dir = tempfile::tempdir().unwrap();
        let mut i = inputs(
            "parent.launch.xml",
            Path::new("-"),
            MissingPackages::Collect,
        );
        i.out = "-".to_string();
        let mut stdout = Vec::new();
        let err = resolve::run_to(i, &mut stdout).unwrap_err().to_string();
        assert!(
            err.contains("partial") && err.contains("on stdout"),
            "{err}"
        );
        let model = SystemModel::from_yaml_str(std::str::from_utf8(&stdout).unwrap()).unwrap();
        assert!(model.meta.partial);
        assert_eq!(model.meta.unresolved_packages, expected());
        assert!(!Path::new("-").exists());
        assert_eq!(std::fs::read_dir(dir.path()).unwrap().count(), 0);
    }

    /// What was evaluated does not build into a model (here, a platform
    /// file that does not exist): the missing packages still reach the
    /// partial model, which then carries only its `meta`, with the error.
    #[test]
    fn a_partial_tree_that_does_not_build_still_names_its_missing_packages() {
        let _g = crate::verbs::tests::AmentGuard::set(&fixtures().join("prefix"));
        let dir = tempfile::tempdir().unwrap();
        let out = dir.path().join("system_model.yaml");
        let mut i = inputs("parent.launch.xml", &out, MissingPackages::Collect);
        i.sched = Some(dir.path().join("no_such_platform.yaml"));
        let err = resolve::run(i).unwrap_err().to_string();
        assert!(err.contains("partial"), "{err}");
        let text = std::fs::read_to_string(&out).unwrap();
        let model = SystemModel::from_yaml_str(&text).unwrap();
        assert!(model.meta.partial);
        assert_eq!(model.meta.unresolved_packages, expected());
        assert!(model.structure.nodes.is_empty(), "{text}");
        assert!(
            model.meta.diagnostics.iter().any(|d| d
                .contains("the partial launch tree does not build into a model")
                && d.contains("no_such_platform.yaml")),
            "{text}"
        );
        // The same inputs with nothing missing fail as before, writing nothing.
        let complete = dir.path().join("complete.yaml");
        let mut i = inputs(
            "all_present.launch.xml",
            &complete,
            MissingPackages::Collect,
        );
        i.sched = Some(dir.path().join("no_such_platform.yaml"));
        let _ = resolve::run(i).unwrap_err();
        assert!(!complete.exists());
    }

    /// The backstop: a placeholder in the tree that no reference accounts
    /// for refuses the model. A real one cannot arise (every lookup that
    /// makes one records it); a launch argument that spells one stands in.
    #[test]
    fn a_placeholder_no_reference_accounts_for_refuses_the_model() {
        let _g = crate::verbs::tests::AmentGuard::set(&fixtures().join("prefix"));
        let dir = tempfile::tempdir().unwrap();
        let out = dir.path().join("system_model.yaml");
        let mut i = inputs("all_present.launch.xml", &out, MissingPackages::Collect);
        i.launch_arguments = vec![format!(
            "stray:={}/config/x.yaml",
            play_launch_parser::missing_packages::placeholder_share("ghost")
        )];
        let err = resolve::run(i).unwrap_err().to_string();
        assert!(err.contains("refusing to write a model"), "{err}");
        assert!(!out.exists());
    }

    #[test]
    fn the_python_parser_refuses_collect_mode_naming_the_rust_parser() {
        let dir = tempfile::tempdir().unwrap();
        let out = dir.path().join("system_model.yaml");
        let mut i = inputs("parent.launch.xml", &out, MissingPackages::Collect);
        i.parser = ParserBackend::Python;
        let err = resolve::run(i).unwrap_err().to_string();
        assert!(
            err.contains("--missing-packages collect needs the Rust parser")
                && err.contains("--parser rust"),
            "{err}"
        );
        assert!(!out.exists());
    }

    #[test]
    fn refusing_a_partial_model_names_each_package_where_and_what_to_do() {
        let mut model = SystemModel::default();
        model.meta.version = ros_launch_manifest_model::SCHEMA_VERSION;
        assert!(refuse_partial(&model, Path::new("m.yaml"), "up").is_ok());
        model.meta.partial = true;
        model.meta.unresolved_packages = expected();
        let err = refuse_partial(&model, Path::new("m.yaml"), "up")
            .unwrap_err()
            .to_string();
        assert!(err.starts_with("`up` refuses m.yaml: SystemModel is partial: 4 package(s)"));
        assert!(
            err.contains("  mp_missing_launch (parent.launch.xml:4)\n"),
            "{err}"
        );
        assert!(
            err.contains(
                "  mp_missing_nested (prefix/share/mp_present/launch/present.launch.xml:5)\n"
            ),
            "{err}"
        );
        assert!(err.contains("resolve again"), "{err}");
        assert!(err.contains("context m.yaml --tree"), "{err}");
    }

    /// `export --model` refuses a partial model: the launch file it wrote
    /// would run without what the missing packages add.
    #[test]
    fn export_refuses_a_partial_model() {
        let _g = crate::verbs::tests::AmentGuard::set(&fixtures().join("prefix"));
        let dir = tempfile::tempdir().unwrap();
        let (path, _) = partial_model(dir.path());
        let out_dir = dir.path().join("export");
        let err = crate::verbs::build_tokio_runtime()
            .unwrap()
            .block_on(crate::verbs::export::export(
                crate::verbs::export::ExportInputs {
                    package_or_path: None,
                    launch_file: None,
                    launch_arguments: Vec::new(),
                    parser: ParserBackend::Rust,
                    contracts: Vec::new(),
                    no_provider_contracts: true,
                    sched: None,
                    target: "posix".to_string(),
                    composable_processes: Default::default(),
                    model: Some(path.clone()),
                    selection: Default::default(),
                    form: crate::verbs::export::Form::SelfContained,
                    out_dir: out_dir.clone(),
                    name: None,
                    source_command: Vec::new(),
                },
            ))
            .unwrap_err()
            .to_string();
        assert!(
            err.contains("`export --model` refuses") && err.contains("mp_missing_launch"),
            "{err}"
        );
        assert!(!out_dir.exists());
    }

    /// `contract capture` refuses a partial model: the run's nodes that the
    /// model left out would read as foreign to it.
    #[test]
    fn contract_capture_refuses_a_partial_model() {
        let _g = crate::verbs::tests::AmentGuard::set(&fixtures().join("prefix"));
        let dir = tempfile::tempdir().unwrap();
        let (path, _) = partial_model(dir.path());
        let run = dir.path().join("run");
        std::fs::create_dir_all(run.join("interception")).unwrap();
        std::fs::write(
            run.join("interception/endpoints.tsv"),
            "/talker\t1\t/talker\tpub\t/chatter\tstd_msgs/msg/String\n",
        )
        .unwrap();
        let err = crate::verbs::capture::capture(crate::verbs::CaptureInputs {
            run_dir: run,
            model: path,
            include_infra: false,
        })
        .unwrap_err()
        .to_string();
        assert!(
            err.contains("`contract capture` refuses") && err.contains("mp_missing_params"),
            "{err}"
        );
    }
}
