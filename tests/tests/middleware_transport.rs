//! #628 P2: real-time processes held to UDP while their peers keep Fast DDS's
//! default transports (shared memory and UDP). Fast DDS matches the two by
//! locator, so messages must flow both ways; and the read-back of each
//! real-time process's mappings must tell the one held to UDP from the one
//! that was not (`dds_report.txt`, "Real-time processes' transport").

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
    // `rt_*` are real-time; `rt_talker` and `rt_listener` are held to UDP,
    // `rt_default` is real-time on the default transports (the control).
    let udp = "<env name=\"FASTDDS_BUILTIN_TRANSPORTS\" value=\"UDPv4\"/>";
    let launch = work.path().join("mixed.launch.xml");
    std::fs::write(
        &launch,
        format!(
            "<launch>\
             <node pkg=\"demo_nodes_cpp\" exec=\"talker\" name=\"rt_talker\">{udp}\
               <remap from=\"chatter\" to=\"to_best_effort\"/></node>\
             <node pkg=\"demo_nodes_cpp\" exec=\"listener\" name=\"be_listener\">\
               <remap from=\"chatter\" to=\"to_best_effort\"/></node>\
             <node pkg=\"demo_nodes_cpp\" exec=\"talker\" name=\"be_talker\">\
               <remap from=\"chatter\" to=\"to_real_time\"/></node>\
             <node pkg=\"demo_nodes_cpp\" exec=\"listener\" name=\"rt_listener\">{udp}\
               <remap from=\"chatter\" to=\"to_real_time\"/></node>\
             <node pkg=\"demo_nodes_cpp\" exec=\"listener\" name=\"rt_default\">\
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
             rt_default: {{ sched_class: SCHED_FIFO, priority: 20, core: {cpu} }}\n"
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
}
