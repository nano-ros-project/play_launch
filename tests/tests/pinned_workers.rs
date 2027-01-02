//! #522: a real-time multi-threaded container on several CPUs runs one
//! executor worker on each, pinned, and the audit accepts the pins.
//!
//! play_launch sets `PLAY_LAUNCH_EXECUTOR_CPUS` for the container, the
//! container's `PinnedExecutor` pins worker `i` alone to the `i`-th CPU, the
//! apply sweep leaves those pins, and the audit takes a worker on one CPU of
//! the set as planned. A worker moved to a CPU outside the set is still a
//! deviation: the negative control. Every callback group stays in the pool,
//! the default groups included: the executor's dispatch starves none (#572).
//!
//! Needs `just setcap` (the real-time helper) and three usable CPUs, or it
//! skips with a reason.

use std::{
    collections::BTreeSet,
    process::Stdio,
    time::{Duration, Instant},
};

use play_launch_tests::{fixtures, process::ManagedProcess};

const STARTUP_DEADLINE: Duration = Duration::from_secs(60);

fn launch_file(dir: &std::path::Path) -> std::path::PathBuf {
    let xml = "<launch>\n  \
         <node_container pkg=\"rclcpp_components\" exec=\"component_container_mt\" \
         name=\"pinned_box\" namespace=\"/\">\n    \
         <composable_node pkg=\"demo_nodes_cpp\" plugin=\"demo_nodes_cpp::Talker\" name=\"talker_a\"/>\n    \
         <composable_node pkg=\"demo_nodes_cpp\" plugin=\"demo_nodes_cpp::Talker\" name=\"talker_b\"/>\n  \
         </node_container>\n</launch>\n";
    let path = dir.join("pinned.launch.xml");
    std::fs::write(&path, xml).unwrap();
    path
}

fn plan_file(dir: &std::path::Path, cpus: &[usize]) -> std::path::PathBuf {
    let set = cpus
        .iter()
        .map(usize::to_string)
        .collect::<Vec<_>>()
        .join(", ");
    let text = format!(
        "target: posix\npriority_assignment: manual\n\
         resources: {{ rt_priority_band: {{ min: 10, max: 40 }} }}\n\
         overrides:\n  pinned_box: {{ sched_class: SCHED_FIFO, priority: 20, cpus: [{set}] }}\n"
    );
    let path = dir.join("pinned.system.posix.yaml");
    std::fs::write(&path, text).unwrap();
    path
}

/// The descendant of `root` whose command line names the container node.
fn container_pid(root: u32) -> Option<u32> {
    let parent = |pid: u32| -> Option<u32> {
        let stat = std::fs::read_to_string(format!("/proc/{pid}/stat")).ok()?;
        let after = &stat[stat.rfind(')')? + 2..];
        after.split_whitespace().nth(1)?.parse().ok()
    };
    for entry in std::fs::read_dir("/proc").ok()? {
        let Some(pid) = entry
            .ok()
            .and_then(|e| e.file_name().to_str().and_then(|n| n.parse::<u32>().ok()))
        else {
            continue;
        };
        let cmdline = std::fs::read(format!("/proc/{pid}/cmdline")).unwrap_or_default();
        if !String::from_utf8_lossy(&cmdline).contains("__node:=pinned_box") {
            continue;
        }
        let mut p = pid;
        while let Some(pp) = parent(p) {
            if pp == root {
                return Some(pid);
            }
            if pp <= 1 {
                break;
            }
            p = pp;
        }
    }
    None
}

/// Each thread's CPUs, from `Cpus_allowed_list`.
fn thread_cpus(pid: u32) -> Vec<(u32, BTreeSet<usize>)> {
    let mut out = Vec::new();
    for e in std::fs::read_dir(format!("/proc/{pid}/task"))
        .unwrap()
        .flatten()
    {
        let tid: u32 = e.file_name().to_str().unwrap().parse().unwrap();
        let status = std::fs::read_to_string(e.path().join("status")).unwrap_or_default();
        let Some(list) = status
            .lines()
            .find_map(|l| l.strip_prefix("Cpus_allowed_list:"))
        else {
            continue;
        };
        let mut set = BTreeSet::new();
        for part in list.trim().split(',') {
            match part.split_once('-') {
                Some((a, b)) => set.extend(a.parse::<usize>().unwrap()..=b.parse().unwrap()),
                None => {
                    set.insert(part.parse().unwrap());
                }
            }
        }
        out.push((tid, set));
    }
    out
}

/// Every `sched_changed` line the run's Health journal has.
fn changed(run: &std::path::Path) -> Vec<String> {
    std::fs::read_to_string(run.join("health.jsonl"))
        .unwrap_or_default()
        .lines()
        .filter(|l| l.contains("sched_changed"))
        .map(String::from)
        .collect()
}

#[test]
fn a_real_time_multi_threaded_container_runs_one_pinned_worker_per_cpu() {
    if !fixtures::host_can_apply_rt_sched() {
        eprintln!("SKIP: pinned_workers: needs `just setcap`");
        return;
    }
    let usable = fixtures::usable_cpus();
    if usable.len() < 3 {
        eprintln!(
            "SKIP: pinned_workers: needs three usable CPUs, has {}",
            usable.len()
        );
        return;
    }
    let set = [usable[0], usable[1]];
    let outside = usable[2];
    let env = fixtures::install_env();
    let tmp = tempfile::TempDir::new().expect("tempdir");
    let dir = tmp.path();
    let launch = launch_file(dir);
    let plan = plan_file(dir, &set);
    let stdout = dir.join("stdout.log");
    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(dir);
    cmd.args([
        "launch",
        "--disable-web-ui",
        "--disable-monitoring",
        "--container-mode",
        "observable",
        "--sched",
        plan.to_str().unwrap(),
        "--sched-apply",
        "strict",
        launch.to_str().unwrap(),
    ]);
    cmd.stdout(Stdio::from(std::fs::File::create(&stdout).unwrap()));
    cmd.stderr(Stdio::from(
        std::fs::File::create(dir.join("stderr.log")).unwrap(),
    ));
    let proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");

    let start = Instant::now();
    loop {
        let text = std::fs::read_to_string(&stdout).unwrap_or_default()
            + &std::fs::read_to_string(dir.join("stderr.log")).unwrap_or_default();
        if text.contains("Startup complete: all nodes ready") {
            assert!(
                text.contains("runs one executor worker on each of CPUs"),
                "play_launch did not pin the workers:\n{text}"
            );
            break;
        }
        assert!(
            start.elapsed() < STARTUP_DEADLINE,
            "startup did not complete in {:.1}s:\n{text}",
            start.elapsed().as_secs_f64()
        );
        std::thread::sleep(Duration::from_millis(200));
    }
    // Two audit sweeps.
    std::thread::sleep(Duration::from_secs(11));
    let pid = container_pid(proc.id()).expect("the container");
    let threads = thread_cpus(pid);
    let planned: BTreeSet<usize> = set.into_iter().collect();
    let singles: Vec<usize> = threads
        .iter()
        .filter(|(_, c)| c.len() == 1)
        .map(|(_, c)| *c.iter().next().unwrap())
        .collect();
    let mut sorted = singles.clone();
    sorted.sort_unstable();
    assert_eq!(
        sorted,
        set.to_vec(),
        "one worker alone on each CPU of the set: {threads:?}"
    );
    for (tid, c) in &threads {
        assert!(c.len() == 1 || *c == planned, "thread {tid} on {c:?}");
    }
    let run = dir.join("play_log/latest");
    assert!(changed(&run).is_empty(), "{:?}", changed(&run));

    // #694: the pool's `confined` premise is read at launch and by each
    // audit sweep, keyed by the set the certificate writes.
    let premises: serde_json::Value = serde_json::from_str(
        &std::fs::read_to_string(run.join("premises.json")).expect("premises.json"),
    )
    .expect("premises.json parses");
    let confined = premises["premises"]
        .as_array()
        .and_then(|a| a.iter().find(|p| p["premise"] == "pool_confined"))
        .unwrap_or_else(|| panic!("no pool_confined premise: {premises}"));
    let pool = &confined["pools"][0];
    assert_eq!(
        pool["cpus"],
        serde_json::json!(set),
        "keyed by the pool's set: {confined}"
    );
    assert!(pool["readings"].as_u64().unwrap() >= 2, "{confined}");
    assert_ne!(confined["status"], "unknown", "{confined}");
    // Where it failed (on a host whose lines are allowed on every CPU, as
    // most are), the Health sweep opens the pool's issue, keyed by its set.
    if confined["status"] == "failed" {
        let journal = std::fs::read_to_string(run.join("health.jsonl")).unwrap_or_default();
        assert!(
            journal.contains("pool_irq:"),
            "a failed pool_confined opened no pool_irq issue: {confined}"
        );
    }
    assert!(
        confined["detail"]
            .as_str()
            .unwrap()
            .contains("not covered by this premise"),
        "{confined}"
    );

    // #572: every group stays in the pool. play_launch tells the container
    // so, and the container starts no thread of its own for a group.
    let environ = std::fs::read(format!("/proc/{pid}/environ")).expect("environ");
    assert!(
        environ
            .split(|b| *b == 0)
            .any(|v| v == b"PLAY_LAUNCH_EXECUTOR_GROUPS=pool"),
        "the container is told to keep every group in the pool"
    );
    let moved_out: Vec<String> = threads
        .iter()
        .filter_map(|(tid, _)| std::fs::read_to_string(format!("/proc/{pid}/task/{tid}/comm")).ok())
        .filter(|comm| comm.starts_with("pl-excl-"))
        .collect();
    assert!(moved_out.is_empty(), "a group left the pool: {moved_out:?}");

    // Negative control: a worker moved outside the set is a deviation.
    let (tid, _) = threads.iter().find(|(_, c)| c.len() == 1).unwrap();
    let ok = std::process::Command::new("taskset")
        .args(["-p", "-c", &outside.to_string(), &tid.to_string()])
        .stdout(Stdio::null())
        .status()
        .expect("taskset");
    assert!(ok.success(), "taskset");
    let moved = Instant::now();
    while changed(&run).is_empty() && moved.elapsed() < Duration::from_secs(15) {
        std::thread::sleep(Duration::from_millis(500));
    }
    let lines = changed(&run);
    assert!(
        lines
            .iter()
            .any(|l| l.contains("pinned_box") && l.contains(&format!("cpus {outside}"))),
        "a worker on CPU {outside}, outside {set:?}, was not reported: {lines:?}"
    );
}
