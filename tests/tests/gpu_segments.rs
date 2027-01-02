//! GPU segments and contexts end to end (#714), with no GPU: two talkers each
//! carry a stand-in for CUDA work (`fixtures/gpu/workload.c`, preloaded
//! through a launch prefix), which reaches the stub libcuda of
//! `src/play_launch_gpu` as the CUDA runtime does. One creates its context at
//! once, the other 8 s later, after startup completes. play_launch preloads
//! `libplay_launch_gpu.so` (`interception.gpu: on`), the interceptor reads
//! it, and the run writes `interception/gpu.json` and a `gpu_context_late`
//! issue for the late one only.

use play_launch_tests::{fixtures, process::ManagedProcess};
use std::{
    path::Path,
    process::{Command, Stdio},
    time::Duration,
};

fn cc(args: &[&str]) {
    let ok = Command::new("cc")
        .args(args)
        .status()
        .expect("a C compiler");
    assert!(ok.success(), "cc {args:?}");
}

fn wait_for(cond: impl Fn() -> bool, timeout: Duration) -> bool {
    let start = std::time::Instant::now();
    while start.elapsed() < timeout {
        if cond() {
            return true;
        }
        std::thread::sleep(Duration::from_millis(500));
    }
    cond()
}

fn needs(path: &Path, recipe: &str) -> bool {
    if path.is_file() {
        return true;
    }
    eprintln!("SKIP: {} not built (`{recipe}`)", path.display());
    false
}

#[test]
fn gpu_segments_and_a_late_context_are_reported() {
    let root = fixtures::repo_root();
    let gpu_so = root.join("src/play_launch_gpu/target/release/libplay_launch_gpu.so");
    let icpt =
        root.join("src/play_launch_interception/target/release/libplay_launch_interception.so");
    if !needs(&gpu_so, "just build-gpu") || !needs(&icpt, "just build-interception") {
        return;
    }
    let work = tempfile::TempDir::new().unwrap();
    let w = work.path();
    let p = |f: &str| w.join(f).to_string_lossy().into_owned();
    cc(&[
        "-O2",
        "-fPIC",
        "-shared",
        "-Wl,-soname,libcuda.so.1",
        "-o",
        &p("libcuda.so.1"),
        root.join("src/play_launch_gpu/tests/c/stub_cuda.c")
            .to_str()
            .unwrap(),
    ]);
    cc(&[
        "-O2",
        "-fPIC",
        "-shared",
        "-o",
        &p("libworkload.so"),
        root.join("tests/fixtures/gpu/workload.c").to_str().unwrap(),
        "-ldl",
        "-lpthread",
    ]);
    let dir = w.display();
    std::fs::write(
        w.join("wrap.sh"),
        format!(
            "#!/bin/bash\nexport LD_PRELOAD=\"$LD_PRELOAD:{dir}/libworkload.so\"\n\
             export LD_LIBRARY_PATH=\"{dir}:$LD_LIBRARY_PATH\"\nexport PL_WL_ON=1\nexec \"$@\"\n"
        ),
    )
    .unwrap();
    std::fs::set_permissions(
        w.join("wrap.sh"),
        std::os::unix::fs::PermissionsExt::from_mode(0o755),
    )
    .unwrap();
    std::fs::write(
        w.join("gpu.launch.xml"),
        format!(
            "<launch>\n  <node pkg=\"demo_nodes_cpp\" exec=\"talker\" name=\"early\" \
             launch-prefix=\"{dir}/wrap.sh\">\n    <env name=\"PL_WL_DELAY\" value=\"0\"/>\n  \
             </node>\n  <node pkg=\"demo_nodes_cpp\" exec=\"talker\" name=\"late\" \
             launch-prefix=\"{dir}/wrap.sh\">\n    <env name=\"PL_WL_DELAY\" value=\"8\"/>\n  \
             </node>\n</launch>\n"
        ),
    )
    .unwrap();
    std::fs::write(
        w.join("config.yaml"),
        "interception:\n  enabled: true\n  gpu: on\n",
    )
    .unwrap();

    let env = fixtures::install_env();
    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(w);
    cmd.args([
        "launch",
        "--disable-web-ui",
        "--disable-monitoring",
        "--disable-diagnostics",
        "--config",
        &p("config.yaml"),
        &p("gpu.launch.xml"),
    ]);
    cmd.env("PLAY_LAUNCH_INTERCEPTION_SO", &icpt);
    cmd.env("PLAY_LAUNCH_GPU_SO", &gpu_so);
    cmd.stdout(Stdio::null());
    cmd.stderr(Stdio::null());
    let mut proc = ManagedProcess::spawn(&mut cmd).expect("play_launch");
    let log = w.join("play_log/latest");
    // The late context is 8 s after its process starts; wait for Health to
    // have journalled it, then stop.
    let late_seen = wait_for(
        || {
            std::fs::read_to_string(log.join("health.jsonl"))
                .is_ok_and(|t| t.contains("gpu_context_late"))
        },
        Duration::from_secs(90),
    );
    assert!(
        proc.terminate(Duration::from_secs(30)).is_some(),
        "play_launch did not exit"
    );
    let health = std::fs::read_to_string(log.join("health.jsonl")).unwrap_or_default();
    assert!(late_seen, "no gpu_context_late issue:\n{health}");
    let late_lines: Vec<&str> = health
        .lines()
        .filter(|l| l.contains("gpu_context_late"))
        .collect();
    assert!(
        late_lines.iter().all(|l| l.contains("/late")),
        "{late_lines:?}"
    );

    let text = std::fs::read_to_string(log.join("interception/gpu.json")).expect("gpu.json");
    let j: serde_json::Value = serde_json::from_str(&text).unwrap();
    for name in ["/early", "/late"] {
        let p = &j["processes"][name];
        assert_eq!(p["segments"], 20, "{name}: {text}");
        assert!(
            p["longest_ns"].as_u64().unwrap() >= 2_000_000,
            "{name}: {text}"
        );
        assert_eq!(p["contexts"].as_array().unwrap().len(), 1, "{name}: {text}");
    }
    assert!(
        j["processes"]["/early"]["contexts"][0]
            .get("after_startup_ms")
            .is_none(),
        "{text}"
    );
    assert!(
        j["processes"]["/late"]["contexts"][0]["after_startup_ms"]
            .as_u64()
            .is_some(),
        "{text}"
    );
}
