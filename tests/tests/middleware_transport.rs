//! #628 P2: the platform file holds the real-time processes to UDP
//! (`realization.middleware.transport: udpv4`) while their peers keep Fast
//! DDS's default transports (shared memory and UDP). Fast DDS matches the
//! two by locator, so messages must flow both ways; the read-back of each
//! real-time process's mappings must tell the ones held to UDP from one
//! that kept its own setting (`dds_report.txt`), which Health reports
//! (`rt_transport_shm`); and a topic past the measured range is reported
//! (`rt_transport_unmeasured`).

use std::{process::Stdio, time::Duration};

use play_launch_tests::{fixtures, process::ManagedProcess};

/// The lines of a log file that report a received message.
fn heard(path: &std::path::Path) -> usize {
    std::fs::read_to_string(path)
        .unwrap_or_default()
        .lines()
        .filter(|l| l.contains("I heard"))
        .count()
}

#[test]
fn real_time_nodes_on_udp_exchange_messages_with_peers_on_shared_memory() {
    if !fixtures::host_can_apply_rt_sched() {
        eprintln!("SKIP: middleware_transport: needs `just setcap`");
        return;
    }
    let env = fixtures::install_env();
    let work = tempfile::TempDir::new().unwrap();
    // `rt_*` are real-time and held to UDP by the platform file;
    // `rt_default` sets Fast DDS's switch itself, which play_launch keeps
    // (the control).
    let own = "<env name=\"FASTDDS_BUILTIN_TRANSPORTS\" value=\"DEFAULT\"/>";
    let launch = work.path().join("mixed.launch.xml");
    std::fs::write(
        &launch,
        format!(
            "<launch>\
             <node pkg=\"demo_nodes_cpp\" exec=\"talker\" name=\"rt_talker\">\
               <remap from=\"chatter\" to=\"to_best_effort\"/></node>\
             <node pkg=\"demo_nodes_cpp\" exec=\"listener\" name=\"be_listener\">\
               <remap from=\"chatter\" to=\"to_best_effort\"/></node>\
             <node pkg=\"demo_nodes_cpp\" exec=\"talker\" name=\"be_talker\">\
               <remap from=\"chatter\" to=\"to_real_time\"/></node>\
             <node pkg=\"demo_nodes_cpp\" exec=\"listener\" name=\"rt_listener\">\
               <remap from=\"chatter\" to=\"to_real_time\"/></node>\
             <node pkg=\"demo_nodes_cpp\" exec=\"listener\" name=\"rt_default\">{own}\
               <remap from=\"chatter\" to=\"to_real_time\"/></node>\
             </launch>"
        ),
    )
    .unwrap();
    let cpu = fixtures::usable_cpus()[0];
    let sched = work.path().join("mixed.system.posix.yaml");
    std::fs::write(
        &sched,
        format!(
            "target: posix\npriority_assignment: manual\noverrides:\n  \
             rt_talker: {{ sched_class: SCHED_FIFO, priority: 20, core: {cpu} }}\n  \
             rt_listener: {{ sched_class: SCHED_FIFO, priority: 20, core: {cpu} }}\n  \
             rt_default: {{ sched_class: SCHED_FIFO, priority: 20, core: {cpu} }}\n\
             realization:\n  middleware:\n    transport: udpv4\n\
             measured:\n  posix:\n    middleware_transport: {{ max_message: 8B, \
             max_rate: 50Hz, run: test, source: stated }}\n"
        ),
    )
    .unwrap();
    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(work.path())
        .args([
            "launch",
            "--disable-web-ui",
            "--sched-apply",
            "warn",
            "--sched",
        ])
        .arg(&sched)
        // The rows a topic's size and rate are read from.
        .args(["--interception", "on"])
        .env(
            "PLAY_LAUNCH_INTERCEPTION_SO",
            fixtures::repo_root()
                .join("src/play_launch_interception/target/release/libplay_launch_interception.so"),
        )
        .arg(&launch)
        // Every process on Fast DDS's default transports, as a user has them;
        // the test environment's profile turns shared memory off.
        .env_remove("FASTRTPS_DEFAULT_PROFILES_FILE")
        .env("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    let mut proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
    let node = |name: &str| work.path().join("play_log/latest/node").join(name);
    let report = work.path().join("play_log/latest/dds_report.txt");
    let both_heard = || {
        ["be_listener", "rt_listener"]
            .iter()
            .all(|n| heard(&node(n).join("err")) + heard(&node(n).join("out")) >= 3)
    };
    let start = std::time::Instant::now();
    while !both_heard() && start.elapsed() < Duration::from_secs(40) {
        std::thread::sleep(Duration::from_millis(250));
    }
    // Long enough for the transports to be read back (every 10 s).
    std::thread::sleep(Duration::from_secs(12));
    // SAFETY: signals the play_launch this test started.
    unsafe { libc::kill(proc.id() as i32, libc::SIGINT) };
    let _ = proc.wait_with_timeout(Duration::from_secs(30));
    for n in ["be_listener", "rt_listener"] {
        let got = heard(&node(n).join("err")) + heard(&node(n).join("out"));
        assert!(
            got >= 3,
            "{n} heard {got} messages: a UDP-only process and a default one did not \
             exchange messages"
        );
    }
    let text = std::fs::read_to_string(&report).expect("dds_report.txt");
    let line = |name: &str| {
        text.lines()
            .find(|l| l.contains(&format!("{name} (pid")))
            .unwrap_or_else(|| panic!("no transport line for {name}:\n{text}"))
            .to_string()
    };
    for n in ["rt_talker", "rt_listener"] {
        assert!(line(n).contains("UDP only"), "{}", line(n));
    }
    assert!(
        line("rt_default").contains("shared memory"),
        "the control maps Fast DDS's shared memory: {}",
        line("rt_default")
    );
    assert!(
        !text.contains("be_talker (pid"),
        "only real-time processes are read back:\n{text}"
    );
    assert!(text.contains("stated: udpv4"), "{text}");
    let health = std::fs::read_to_string(work.path().join("play_log/latest/health.jsonl"))
        .unwrap_or_default();
    let opened = |kind: &str, subject: &str| {
        health
            .lines()
            .any(|l| l.contains(&format!("\"{kind}\"")) && l.contains(subject))
    };
    assert!(
        opened("rt_transport_shm", "rt_default"),
        "the control's shared memory is reported:\n{health}"
    );
    assert!(
        !opened("rt_transport_shm", "rt_talker") && !opened("rt_transport_shm", "rt_listener"),
        "the held processes are not:\n{health}"
    );
    assert!(
        opened("rt_transport_unmeasured", "/to_best_effort"),
        "a message longer than the 8 B measured is reported:\n{health}"
    );
}

/// `run` (one node, no model) applies the platform file's transport too.
/// It has no Health and no DDS report, so the test reads the node's
/// mappings itself: held to UDP, it maps no Fast DDS shared memory; the same
/// run without the key maps it (the control, so the check can fail).
#[test]
fn run_holds_a_real_time_node_to_udp_as_launch_does() {
    if !fixtures::host_can_apply_rt_sched() {
        eprintln!("SKIP: middleware_transport (run): needs `just setcap`");
        return;
    }
    let shm_files = |stated: bool| {
        let env = fixtures::install_env();
        let work = tempfile::TempDir::new().unwrap();
        let cpu = fixtures::usable_cpus()[0];
        let sched = work.path().join("one.system.posix.yaml");
        let mut text = format!(
            "target: posix\npriority_assignment: manual\noverrides:\n  \
             talker: {{ sched_class: SCHED_FIFO, priority: 20, core: {cpu} }}\n"
        );
        if stated {
            text.push_str("realization:\n  middleware:\n    transport: udpv4\n");
        }
        std::fs::write(&sched, text).unwrap();
        let mut cmd = fixtures::play_launch_cmd(&env);
        cmd.current_dir(work.path())
            .args(["run", "--disable-all", "--sched-apply", "warn", "--sched"])
            .arg(&sched)
            .args(["demo_nodes_cpp", "talker"])
            .env_remove("FASTRTPS_DEFAULT_PROFILES_FILE")
            .env("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")
            .stdout(Stdio::null())
            .stderr(Stdio::null());
        let mut proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch run");
        let pid_file = work.path().join("play_log/latest/node/talker/pid");
        let start = std::time::Instant::now();
        let maps = loop {
            let maps = std::fs::read_to_string(&pid_file)
                .ok()
                .and_then(|p| std::fs::read_to_string(format!("/proc/{}/maps", p.trim())).ok())
                .filter(|m| m.contains("libfastrtps"));
            if let Some(m) = maps {
                // Fast DDS maps its shared memory as it starts its participant.
                std::thread::sleep(Duration::from_secs(2));
                let p = std::fs::read_to_string(&pid_file).unwrap();
                break std::fs::read_to_string(format!("/proc/{}/maps", p.trim())).unwrap_or(m);
            }
            assert!(
                start.elapsed() < Duration::from_secs(30),
                "the talker did not start"
            );
            std::thread::sleep(Duration::from_millis(250));
        };
        // SAFETY: signals the play_launch this test started.
        unsafe { libc::kill(proc.id() as i32, libc::SIGINT) };
        let _ = proc.wait_with_timeout(Duration::from_secs(30));
        maps.lines()
            .filter(|l| l.contains("/dev/shm/fastrtps_"))
            .count()
    };
    assert_eq!(
        shm_files(true),
        0,
        "held to UDP, the talker maps no shared memory"
    );
    assert!(
        shm_files(false) > 0,
        "the control maps Fast DDS's shared memory"
    );
}
