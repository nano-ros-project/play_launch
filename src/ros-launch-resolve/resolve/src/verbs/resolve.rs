//! `resolve` — emit a SystemModel (RFC-0050 /
//! docs/design/system-model.md): parse the launch tree, bind args, filter
//! conditions, merge scopes, run the contract checker, derive the
//! scheduling plan, and serialize the fully-resolved artifact.
//!
//! Refuses to emit when the checker reports Error severity — a SystemModel
//! in hand is always a checked one. Warnings embed in `meta.diagnostics`.

use std::{collections::BTreeMap, path::PathBuf};

use eyre::{Context, Result};

use crate::{
    model::{ModelBuildInputs, build_checked_model_accepting},
    verbs::ParserBackend,
};

/// Everything `resolve` reads. Owned plain values — see [`crate::verbs`].
pub struct ResolveInputs {
    /// Package name, or a path to a launch file.
    pub package_or_path: String,
    /// Launch file name, when `package_or_path` is a package name.
    pub launch_file: Option<String>,
    /// `KEY:=VALUE` launch arguments.
    pub launch_arguments: Vec<String>,
    /// Bringup package root that `meta.inputs[].path` are recorded relative to.
    pub bringup_root: Option<PathBuf>,
    /// Overlay root for user-supplied contracts.
    pub contracts: Vec<PathBuf>,
    /// Disable the provider-sidecar channel.
    pub no_provider_contracts: bool,
    /// Scheduling platform file (v2 `.yaml` or legacy `.toml`).
    pub sched: Option<PathBuf>,
    /// The integrator `system.toml`.
    pub system: Option<PathBuf>,
    /// Scheduling target the platform file must declare.
    pub target: String,
    /// Which launch frontend to parse with.
    pub parser: ParserBackend,
    /// Output path for the SystemModel YAML. `-` writes to stdout.
    pub out: String,
    /// Print the merged scheduling plan with per-node provenance.
    pub explain: bool,
    /// Every composable runs in its own process (`--container-mode
    /// isolated`).
    pub composable_processes: crate::ros::composable_processes::ComposableProcesses,
    /// play_launch #104: the rules whose contract errors are accepted
    /// (`ModelBuildInputs::accept_errors`).
    pub accept_errors: Vec<String>,
    /// Phase 106: `--only`/`--exclude`. With a selection, `resolve` prints
    /// what it would keep (`--explain` is required) and writes no model,
    /// since a model cannot yet record that it is partial.
    pub selection: Option<crate::selection::SelectionSpec>,
    /// play_launch #386: fail at the first package that is not installed
    /// (the default), or collect every one. A collect-mode resolve that finds
    /// any writes a PARTIAL model (`meta.partial`, schema 8,
    /// [`super::missing_packages`]) and fails (#406).
    pub missing_packages: super::MissingPackages,
    /// `--observed <run-dir>` (#576): wire what no contract declares from a
    /// recorded run.
    pub observed: Option<std::path::PathBuf>,
}

pub fn run(inputs: ResolveInputs) -> Result<()> {
    run_to(inputs, &mut std::io::stdout())
}

/// [`run`], with the model for `-o -` written to `stdout`.
pub(crate) fn run_to(inputs: ResolveInputs, stdout: &mut dyn std::io::Write) -> Result<()> {
    if let Some(spec) = &inputs.selection
        && !spec.is_whole()
        && !inputs.explain
    {
        eyre::bail!(
            "resolve with --only/--exclude/--start prints the selection and writes no model; \
             add --explain to see it, or use `play_launch export` to keep the selection as a \
             launch file"
        );
    }
    // Positional quirk: with a direct launch-file PATH, the second
    // positional (`launch_file`) can swallow the first `KEY:=VALUE` arg.
    // See [`super::reclassify_launch_file_arg`].
    let (launch_file, launch_arguments) =
        super::reclassify_launch_file_arg(inputs.launch_file.as_deref(), &inputs.launch_arguments);

    let runtime = super::build_tokio_runtime()?;
    let super::ParsedLaunch {
        dump,
        launch_path,
        unresolved_packages,
    } = runtime.block_on(super::parse_to_launch_dump_with(
        &inputs.package_or_path,
        launch_file.as_deref(),
        &launch_arguments,
        inputs.parser,
        inputs.missing_packages,
    ))?;

    // Collect mode found packages that are not installed (#386, #406): the
    // model is still built and written, and says it is partial. Only collect
    // mode ever has any (the default fails at the first).
    let partial = (!unresolved_packages.is_empty()).then(|| {
        // `meta.inputs` and node origins are recorded relative to this, so
        // the references are too (see `model::build_checked_model_accepting`).
        let input_base = inputs
            .bringup_root
            .as_deref()
            .or_else(|| launch_path.parent().and_then(|p| p.parent()));
        let packages = super::missing_packages::unresolved_packages(
            &unresolved_packages,
            &dump,
            input_base,
            &launch_path,
        );
        // Where a failed `$(command …)` placed its lookup (#434).
        let details = super::missing_packages::detail_diagnostics(
            &unresolved_packages,
            input_base,
            &launch_path,
        );
        (packages, details)
    });
    if let Some((packages, details)) = &partial {
        eprint!("{}", super::missing_packages::summary(packages));
        for d in details {
            eprintln!("  {d}");
        }
    }

    let arg_binding: BTreeMap<String, String> = super::parse_launch_arguments(&launch_arguments)
        .into_iter()
        .collect();

    let built = build_checked_model_accepting(ModelBuildInputs {
        dump: &dump,
        launch_path: Some(&launch_path),
        bringup_root: inputs.bringup_root.as_deref(),
        arg_binding,
        contracts: &inputs.contracts,
        no_provider_contracts: inputs.no_provider_contracts,
        sched: inputs.sched.as_deref(),
        system: inputs.system.as_deref(),
        target: inputs.target.as_str(),
        // With a selection, --explain is the selection's report, not the
        // scheduling plan's.
        explain: inputs.explain && inputs.selection.as_ref().is_none_or(|s| s.is_whole()),
        composable_processes: inputs.composable_processes,
        sched_apply: crate::config::SchedApplyMode::Warn,
        accept_errors: &inputs.accept_errors,
        observed: inputs.observed.as_deref(),
    });
    let (mut model, accepted) = match (built, &partial) {
        (Ok(built), _) => built,
        (Err(e), None) => return Err(e),
        // What WAS evaluated does not build into a model (a contract error
        // in it, say). The missing packages are what a collect-mode run is
        // for, so they are not lost to it: the partial model then carries
        // only its `meta`, with the error.
        (Err(e), Some(_)) => {
            eprintln!("error: the partial launch tree does not build into a model: {e}");
            (meta_only_model(&e), Vec::new())
        }
    };
    if let Some((packages, details)) = partial {
        model.meta.partial = true;
        model.meta.unresolved_packages = packages;
        model.meta.diagnostics.extend(details);
    }
    for a in &accepted {
        eprintln!(
            "warning: model emitted under an accepted contract error: {}",
            a.text
        );
    }

    if let Some(spec) = &inputs.selection
        && !spec.is_whole()
    {
        let selection = crate::selection::evaluate(&model, spec)?;
        print!("{}", crate::selection::render_explain(&model, &selection));
        if model.meta.partial {
            eyre::bail!(
                "the launch tree is partial: {} package(s) not installed; the selection above \
                 is of what was evaluated (--missing-packages collect)",
                model.meta.unresolved_packages.len()
            );
        }
        return Ok(());
    }

    let yaml = model
        .to_yaml_string()
        .wrap_err("serializing SystemModel to YAML")?;

    if inputs.out == "-" {
        stdout
            .write_all(yaml.as_bytes())
            .wrap_err("writing SystemModel to stdout")?;
    } else {
        std::fs::write(&inputs.out, &yaml)
            .wrap_err_with(|| format!("writing SystemModel to {}", inputs.out))?;
        // What a contract acknowledges is counted apart, as `check` counts
        // it (phase 85 D8), and so are a checker's infos; everything else in
        // `meta.diagnostics` is a warning, the lenient notes included.
        let count = |tag: &str| {
            model
                .meta
                .diagnostics
                .iter()
                .filter(|d| d.contains(tag))
                .count()
        };
        let acknowledged = count("] deviated:");
        eprintln!(
            "SystemModel: {} ({} nodes, {} topics, {} contracts-carrying endpoints, \
             {} task(s), {} warning(s){})",
            inputs.out,
            model.structure.nodes.len(),
            model.structure.topics.len(),
            model.contracts.pub_endpoints.len()
                + model.contracts.sub_endpoints.len()
                + model.contracts.srv_endpoints.len(),
            model.execution.tasks.len(),
            model.meta.diagnostics.len() - acknowledged - count("] info:"),
            if acknowledged > 0 {
                format!(", {acknowledged} deviated")
            } else {
                String::new()
            },
        );
    }
    let written = if inputs.out == "-" {
        "on stdout".to_string()
    } else {
        format!("written to {}", inputs.out)
    };
    partial_status(&model, &written)
}

/// A partial model is written, and the run still fails (exit status 1): the
/// tree was not fully evaluated, and a script that checks only the status
/// must not take the model for one it can run. `written` says where the
/// model went.
fn partial_status(model: &ros_launch_manifest_model::SystemModel, written: &str) -> Result<()> {
    if !model.meta.partial {
        return Ok(());
    }
    eyre::bail!(
        "the launch tree is partial: {} package(s) not installed; the SystemModel {written} \
         says so (`meta.partial`, schema {}), and `up` refuses it (--missing-packages collect)",
        model.meta.unresolved_packages.len(),
        ros_launch_manifest_model::SCHEMA_VERSION,
    )
}

/// The partial model when what was evaluated does not build into one: its
/// `meta` alone, with the error in `meta.diagnostics`.
fn meta_only_model(error: &eyre::Report) -> ros_launch_manifest_model::SystemModel {
    let mut model = ros_launch_manifest_model::SystemModel::default();
    model.meta.version = ros_launch_manifest_model::SCHEMA_VERSION;
    let (tool, version) = crate::producer::get();
    model.meta.resolver = Some(ros_launch_manifest_model::ResolverInfo { tool, version });
    model.meta.diagnostics.push(format!(
        "error: the partial launch tree does not build into a model: {error}"
    ));
    model
}
