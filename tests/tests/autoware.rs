use std::process::Stdio;

use play_launch_tests::{fixtures, health::HealthReport, process::ManagedProcess};

/// Whether Autoware can be resolved here: `activate_autoware.sh` is present
/// and `autoware_launch` is found once it is sourced. Where not, the test
/// prints a SKIP line naming why and returns, as `just test-all`'s parity
/// gate does for the same precondition (#145).
fn autoware_present(test: &str) -> bool {
    static WHY: std::sync::OnceLock<Option<String>> = std::sync::OnceLock::new();
    let why = WHY.get_or_init(|| {
        let script = fixtures::test_workspace_path("autoware").join("activate_autoware.sh");
        if !script.is_file() {
            return Some(format!("{} not present", script.display()));
        }
        let found = std::process::Command::new("ros2")
            .envs(fixtures::autoware_env())
            .args(["pkg", "prefix", "autoware_launch"])
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status()
            .is_ok_and(|s| s.success());
        (!found).then(|| {
            format!(
                "autoware_launch is not found after sourcing {} (edit it to source your \
                 Autoware install)",
                script.display()
            )
        })
    });
    if let Some(why) = why {
        eprintln!("SKIP: {test}: {why}");
    }
    why.is_none()
}

fn require_autoware() {
    let script = fixtures::test_workspace_path("autoware").join("activate_autoware.sh");
    assert!(
        script.is_file(),
        "activate_autoware.sh not found: {}. \
         Edit it to source your Autoware install's setup.bash",
        script.display()
    );
}

fn autoware_launch_args() -> Vec<String> {
    vec![
        "autoware_launch".to_string(),
        "planning_simulator.launch.xml".to_string(),
        format!("map_path:={}", fixtures::autoware_map_path()),
    ]
}

/// Resolve Autoware with the given parser, returning (parsed SystemModel
/// YAML as JSON, temp dir backing the model file). Phase 47.B6 — the
/// model-shaped sibling of the retired record.json-based `dump_autoware`.
fn resolve_autoware(parser: &str) -> (serde_json::Value, tempfile::TempDir) {
    require_autoware();
    let env = fixtures::autoware_env();
    let map_path_arg = format!("map_path:={}", fixtures::autoware_map_path());
    fixtures::resolve_model_with_args(
        &env,
        "autoware_launch",
        Some("planning_simulator.launch.xml"),
        &[&map_path_arg],
        parser,
    )
}

/// Assert that a resolved model matches the expected counts from
/// `activate_autoware.sh`. When an `EXPECTED_*` variable is set, the count
/// must match exactly; otherwise we just check > 0.
fn assert_entity_counts(model: &serde_json::Value, parser: &str) {
    let env = fixtures::autoware_env();
    let (exp_nodes, exp_containers, exp_load_nodes) = fixtures::autoware_expected_counts(&env);
    let (nodes, containers, load_nodes) = fixtures::model_entity_counts(model);

    let checks: &[(&str, usize, Option<usize>)] = &[
        ("node", nodes, exp_nodes),
        ("container", containers, exp_containers),
        ("load_node", load_nodes, exp_load_nodes),
    ];

    for &(key, actual, expected) in checks {
        if let Some(n) = expected {
            assert_eq!(
                actual,
                n,
                "{parser} parser: {key} count {actual} != expected {n} \
                 (from EXPECTED_{} in activate_autoware.sh)",
                key.to_uppercase()
            );
        } else {
            assert!(
                actual > 0,
                "{parser} parser: expected at least 1 {key}, got 0"
            );
        }
    }
}

// ---- Resolve tests ----

#[test]
fn test_autoware_resolve_rust() {
    if !autoware_present("test_autoware_resolve_rust") {
        return;
    }
    let (model, _tmp) = resolve_autoware("rust");
    assert_entity_counts(&model, "rust");
}

#[test]
fn test_autoware_resolve_python() {
    if !autoware_present("test_autoware_resolve_python") {
        return;
    }
    let (model, _tmp) = resolve_autoware("python");
    assert_entity_counts(&model, "python");
}

#[test]
fn test_autoware_resolve_counts_match() {
    if !autoware_present("test_autoware_resolve_counts_match") {
        return;
    }
    let (rust_model, _r_tmp) = resolve_autoware("rust");
    let (python_model, _p_tmp) = resolve_autoware("python");

    assert_eq!(
        fixtures::model_entity_counts(&rust_model),
        fixtures::model_entity_counts(&python_model),
        "entity counts mismatch (plain, containers, composables)"
    );
}

// ---- Parser parity ----

#[test]
fn test_autoware_parser_parity() {
    if !autoware_present("test_autoware_parser_parity") {
        return;
    }
    let (_, rust_tmp) = resolve_autoware("rust");
    let (_, python_tmp) = resolve_autoware("python");

    let rust_model = rust_tmp.path().join("system_model.yaml");
    let python_model = python_tmp.path().join("system_model.yaml");

    let (success, output) = fixtures::compare_models(&rust_model, &python_model);
    assert!(
        success,
        "Rust vs Python parser comparison failed:\n{output}"
    );
}

// ---- Process count tests ----

/// Wait for startup to complete, then fail on any composable that did not
/// load. Counting processes alone cannot see this: a container is one process
/// however many of its composables refuse to construct, which is how #0068
/// (`component_state_monitor` refusing its `launch.map`) passed both
/// process-count tests.
///
/// Reads the bundle's own `play_launch.log` (debug level, written on every
/// run, #0023), so no stdout capture is needed. Two failures are expected:
/// rclcpp's shutdown race (ros2/rclcpp#812), and, when the sample map is
/// absent, the loaders that read it.
fn assert_composables_loaded(play_log: &std::path::Path, expected: usize) {
    let log = play_log.join("play_launch.log");
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(120);
    loop {
        let text = std::fs::read_to_string(&log).unwrap_or_default();
        // A startup with failures logs its STARTUP_SUMMARY a few lines after
        // "Startup complete with failures", and the summary is what names a
        // missing composable below: read before it, the check passed on
        // nothing (#480).
        let failed = text.contains("Startup complete with failures");
        if text.contains("Startup complete") && (!failed || text.contains("STARTUP_SUMMARY")) {
            break;
        }
        assert!(
            std::time::Instant::now() < deadline,
            "startup did not complete within 120 s; see {}",
            log.display()
        );
        std::thread::sleep(std::time::Duration::from_secs(2));
    }

    let report = HealthReport::analyze(play_log, &log, expected);
    let map_path = fixtures::autoware_map_path();
    let map_present = std::path::Path::new(&map_path).exists();
    let allowed = |error: &str| {
        error.contains("context is not valid")
            || error.contains("context is invalid")
            || (!map_present && error.contains(&map_path))
    };
    // A composable the run reports missing at startup-complete must be one
    // whose failure is allowed. This also catches a load that was lost
    // without any LOAD_FAILED line, which the failure scan cannot see.
    let explained: std::collections::HashSet<&str> = report
        .load_node_failures
        .iter()
        .filter(|f| allowed(&f.error))
        .map(|f| f.component.trim_start_matches("composable:"))
        .collect();
    let text = std::fs::read_to_string(&log).unwrap_or_default();
    let missing: Vec<String> = text
        .lines()
        .filter_map(|l| l.split_once("STARTUP_SUMMARY ").map(|(_, json)| json))
        .filter_map(|json| serde_json::from_str::<serde_json::Value>(json.trim()).ok())
        .flat_map(|summary| {
            summary["composable_shortfall"]
                .as_array()
                .cloned()
                .unwrap_or_default()
        })
        .flat_map(|c| c["missing"].as_array().cloned().unwrap_or_default())
        .filter_map(|m| m.as_str().map(str::to_string))
        .filter(|fqn| !explained.contains(fqn.as_str()))
        .map(|fqn| format!("{fqn}: missing at startup-complete"))
        .collect();
    let unexpected: Vec<String> = report
        .load_node_failures
        .iter()
        .filter(|f| !allowed(&f.error))
        .map(|f| format!("{}/{}: {}", f.container, f.component, f.error))
        .chain(missing)
        .chain(
            report
                .composable_crashes
                .iter()
                .map(|c| format!("{}/{}: crashed: {}", c.container, c.component, c.detail)),
        )
        .collect();
    assert!(
        unexpected.is_empty(),
        "{} composable(s) failed to load:\n  {}\n(log: {})",
        unexpected.len(),
        unexpected.join("\n  "),
        log.display()
    );
}

#[test]
fn test_autoware_process_count_rust() {
    if !autoware_present("test_autoware_process_count_rust") {
        return;
    }
    require_autoware();
    let env = fixtures::autoware_env();
    let work_dir = fixtures::test_workspace_path("autoware");

    // Resolve to get expected count (Phase 47.B6: model, not record.json).
    let (model, _tmp) = resolve_autoware("rust");
    let expected = fixtures::count_expected_processes_from_model(&model);
    assert!(expected > 0, "expected at least 1 process from dump");

    // Launch
    let mut launch_args = vec![
        "launch".to_string(),
        "--disable-web-ui".to_string(),
        "--parser".to_string(),
        "rust".to_string(),
    ];
    launch_args.extend(autoware_launch_args());

    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(&work_dir);
    cmd.args(&launch_args);

    let _proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");

    let play_log = work_dir.join("play_log/latest");
    fixtures::wait_for_processes(&play_log, expected, std::time::Duration::from_secs(60));

    let actual = fixtures::count_cmdline_files(&play_log);
    assert_eq!(actual, expected, "process count: {actual}/{expected}");
    assert_composables_loaded(&play_log, expected);

    // _proc dropped here — ManagedProcess::drop kills the process group
}

// ---- Smoke test ----

#[test]
fn test_autoware_smoke_test() {
    if !autoware_present("test_autoware_smoke_test") {
        return;
    }
    // This one actually LAUNCHES Autoware, so it needs the sample map on disk:
    // `map_projection_loader` throws `No map projector info files found` and
    // exits, and the health report counts that as a node exit. Without the
    // guard the test reports FAIL for a missing prerequisite, which reads as a
    // code defect and is not one — the same class as the `shape_estimation`
    // (TensorRT) and `rviz2` (X display) exits already ignored below, except
    // those nodes at least start.
    //
    // Skipping rather than adding it to `ignored_exits`: ignoring it there
    // would also swallow a genuine map-loading regression on a machine that
    // HAS the map. `test-all`'s skip reporter surfaces this line, so an
    // always-skipping guard stays visible instead of passing quietly.
    let map_path = fixtures::autoware_map_path();
    if !std::path::Path::new(&map_path).exists() {
        eprintln!(
            "SKIP: test_autoware_smoke_test: map not found at {map_path} \
             (set MAP_PATH, or fetch the Autoware sample map)"
        );
        return;
    }

    // 1. Resolve to get expected process count (Phase 47.B6: model, not
    // record.json).
    let (model, _resolve_tmp) = resolve_autoware("rust");
    let expected = fixtures::count_expected_processes_from_model(&model);
    assert!(expected > 0, "expected at least 1 process from dump");

    // 2. Set up stdout capture (play_launch writes tracing output to stdout)
    let output_tmp = tempfile::TempDir::new().expect("failed to create tempdir");
    let output_path = output_tmp.path().join("play_launch_output.log");

    // 3. Launch play_launch
    let env = fixtures::autoware_env();
    let work_dir = fixtures::test_workspace_path("autoware");

    let mut launch_args = vec![
        "launch".to_string(),
        "--disable-web-ui".to_string(),
        "--parser".to_string(),
        "rust".to_string(),
    ];
    launch_args.extend(autoware_launch_args());

    let output_file = std::fs::File::create(&output_path).expect("failed to create output file");

    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(&work_dir);
    cmd.args(&launch_args);
    cmd.stdout(Stdio::from(output_file));

    let _proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");

    // 4. Wait for processes to stabilize, then settle for LoadNode operations
    let play_log = work_dir.join("play_log/latest");
    fixtures::wait_for_processes(&play_log, expected, std::time::Duration::from_secs(60));
    std::thread::sleep(std::time::Duration::from_secs(15));

    // 5. Analyze health
    let report = HealthReport::analyze(&play_log, &output_path, expected);

    // 6. Print report (visible with --no-capture or on failure)
    eprintln!("\n{report}");

    // 7. Assert healthy (ignore environment-specific node exits and known upstream races)
    // shape_estimation: requires TensorRT (libnvinfer.so.8) which is GPU-specific
    // rviz2: requires X display server (not available in headless/CI environments)
    let ignored_exits = &["shape_estimation", "rviz2"];
    // rcl context shutdown race (ros2/rclcpp#812): SIGTERM signal handler
    // asynchronously invalidates the context while LoadNode is in progress
    let ignored_load_errors = &["context is not valid", "context is invalid"];
    assert!(
        report.is_healthy(ignored_exits, ignored_load_errors),
        "Smoke test failed:\n{report}"
    );

    // _proc dropped here — ManagedProcess::drop kills the process group
}

#[test]
fn test_autoware_process_count_python() {
    if !autoware_present("test_autoware_process_count_python") {
        return;
    }
    require_autoware();
    let env = fixtures::autoware_env();
    let work_dir = fixtures::test_workspace_path("autoware");

    // Resolve to get expected count (Phase 47.B6: model, not record.json).
    let (model, _tmp) = resolve_autoware("python");
    let expected = fixtures::count_expected_processes_from_model(&model);
    assert!(expected > 0, "expected at least 1 process from dump");

    // Launch
    let mut launch_args = vec![
        "launch".to_string(),
        "--disable-web-ui".to_string(),
        "--parser".to_string(),
        "python".to_string(),
    ];
    launch_args.extend(autoware_launch_args());

    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(&work_dir);
    cmd.args(&launch_args);

    let _proc = ManagedProcess::spawn(&mut cmd).expect("failed to spawn play_launch");

    let play_log = work_dir.join("play_log/latest");
    fixtures::wait_for_processes(&play_log, expected, std::time::Duration::from_secs(60));

    let actual = fixtures::count_cmdline_files(&play_log);
    assert_eq!(actual, expected, "process count: {actual}/{expected}");
    assert_composables_loaded(&play_log, expected);

    // _proc dropped here — ManagedProcess::drop kills the process group
}

/// Phase 71 W4: Autoware's MRM chain as a contract, with its own parameter-
/// file numbers: detection 500ms (the availability timeout) + reaction
/// 110 + 34 + 100 ms + settle 1200 = 1944ms, which fit a 2 s interval with
/// 56ms of slack and failed a 1.5 s one.
///
/// ros-contract v0.3.79 (K59): the detection of that silence is charged
/// what its monitor adds, the clock's drift and granularity among them, and
/// this target states none of it. So both hazards are `fdti-unverified`,
/// naming the missing facts, and neither interval is judged. That is a gap
/// in the target's facts, not in Autoware; the arithmetic returns once a
/// platform file states `measured.posix.clock`.
#[test]
fn test_autoware_mrm_chain_fault_reaction_budget() {
    if !autoware_present("test_autoware_mrm_chain_fault_reaction_budget") {
        return;
    }
    require_autoware();
    let env = fixtures::autoware_env();
    let contracts = fixtures::repo_root().join("tests/fixtures/autoware/contracts");
    let map_path_arg = format!("map_path:={}", fixtures::autoware_map_path());
    let out = std::process::Command::new(fixtures::play_launch_bin())
        .envs(&env)
        .arg("check")
        .arg("--contracts")
        .arg(&contracts)
        .arg("autoware_launch")
        .arg("planning_simulator.launch.xml")
        .arg(&map_path_arg)
        .output()
        .expect("play_launch check runs");
    let text = format!(
        "{}{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    let plain = strip_ansi(&text);
    for hazard in ["mode_unavailable", "mode_unavailable_tight"] {
        let needle = format!(
            "warning[fdti-unverified]: hazard '{hazard}': the detection of omission on \
             '/system/operation_mode/availability' by \
             /system/mrm_handler/operation_mode_availability (measured.monitor.credit_lag, \
             measured.clock.drift, measured.clock.granularity) is not charged"
        );
        assert!(plain.contains(&needle), "expected `{needle}`:\n{plain}");
    }
    assert!(
        !plain.contains("1944.00ms"),
        "no interval is judged:\n{plain}"
    );
    // Phase 75 made `comfortable_stop` a rung checked in its own right, and
    // on this fixture it failed the 2 s interval. Phase 83 (#0057) corrects
    // that: the rung requires `operation_mode_availability`, which the
    // `mode_unavailable` omission itself removes, so the hazard can never
    // land there -- and Autoware agrees, since an availability timeout forces
    // EMERGENCY_STOP in `mrm_handler`. The rung is skipped, not failed;
    // `emergency_stop`, the floor, is what the budget above measures.
    assert!(
        !plain.contains("rung 'comfortable_stop' cannot make"),
        "a rung the fault removes must not be checked:\n{plain}"
    );
}

fn strip_ansi(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    let mut chars = s.chars().peekable();
    while let Some(c) = chars.next() {
        if c == '\x1b' {
            for c2 in chars.by_ref() {
                if c2.is_ascii_alphabetic() {
                    break;
                }
            }
        } else {
            out.push(c);
        }
    }
    out
}

/// #575: a remap is a rename, not a fact about kind or direction, so the
/// launch tree alone puts no topic in the model. Phase 76 read the
/// `~/input/`-`~/output/` convention as one and wired 110 topics on
/// Autoware, among them the MRM `operate` services as topics. With no
/// contract and no run, Autoware's model has no topic, and says how many
/// remapped names it cannot describe.
#[test]
fn test_autoware_topic_graph_is_not_guessed_from_remaps() {
    if !autoware_present("test_autoware_topic_graph_is_not_guessed_from_remaps") {
        return;
    }
    let (model, _tmp) = resolve_autoware("rust");
    let topics = model["structure"]["topics"]
        .as_object()
        .map_or(0, |t| t.len());
    assert_eq!(topics, 0, "no topic without a contract or a run");
    let notes: Vec<&str> = model["meta"]["diagnostics"]
        .as_array()
        .expect("meta.diagnostics")
        .iter()
        .filter_map(|d| d.as_str())
        .filter(|d| d.contains("graph-unknown"))
        .collect();
    assert_eq!(notes.len(), 1, "{notes:?}");
    let count: usize = notes[0]
        .split("remapped name(s)")
        .next()
        .and_then(|h| h.split_whitespace().last())
        .and_then(|n| n.parse().ok())
        .expect("a count");
    assert!(count > 80, "{}", notes[0]);
}
