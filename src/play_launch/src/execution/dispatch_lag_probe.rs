//! A synthetic run of the dispatch-lag programs (#653), on this host's
//! kernel, with the installed helpers' capabilities: `play_launch_rt_helper`
//! gives this test's own threads `SCHED_FIFO`, and `play_launch_bpf_helper`
//! times their waits. Ignored by default, since it needs both capabilities
//! and two CPUs for a few seconds:
//!
//! ```text
//! just build-bpf-helper && just setcap
//! PLAY_LAUNCH_LAG_CPUS=4,5 cargo test -p play_launch --lib dispatch_lag_probe -- --ignored --nocapture
//! ```
//!
//! Three threads share a set of two CPUs, each released every 5 ms:
//! - `hi` (FIFO 20) runs 2 ms from the start of each period;
//! - a competitor runs 2 ms too: an ordinary thread busy all the time in
//!   scenario A, a FIFO 10 thread in step with `hi` in scenario B;
//! - `k` (FIFO 10) is released 0.5 ms into the period and runs 0.2 ms.
//!
//! In A, `k` wakes while the other CPU runs ordinary work: it is starved at
//! once, and its lag is how long it takes to run there. In B, the other CPU
//! runs a thread of `k`'s own priority: equal is not less urgent, so `k`
//! waits without being starved. A rule that read equal as less urgent would
//! starve it at every wake.

use crate::execution::{cpu_watch::protocol, rt_helper_client::SchedHelper};
use play_launch::sched::{AppliedTask, CpuSet, SchedPolicy};
use std::{
    io::{BufRead, BufReader, Write},
    path::PathBuf,
    process::{Child, Command, Stdio},
    sync::{Arc, Barrier, mpsc},
    time::Duration,
};

const PERIOD_NS: u64 = 5_000_000;
const RUN_NS: u64 = 3_000_000_000;

fn install_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../install/play_launch/lib/play_launch")
}

fn mono_ns() -> u64 {
    let mut t = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: fills the struct it is given.
    unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut t) };
    t.tv_sec as u64 * 1_000_000_000 + t.tv_nsec as u64
}

fn sleep_until(ns: u64) {
    let t = libc::timespec {
        tv_sec: (ns / 1_000_000_000) as i64,
        tv_nsec: (ns % 1_000_000_000) as i64,
    };
    // SAFETY: an absolute sleep on a valid timespec.
    unsafe {
        libc::clock_nanosleep(
            libc::CLOCK_MONOTONIC,
            libc::TIMER_ABSTIME,
            &t,
            std::ptr::null_mut(),
        )
    };
}

fn busy(ns: u64) {
    let end = mono_ns() + ns;
    while mono_ns() < end {
        std::hint::spin_loop();
    }
}

fn pin(cpus: &[u32]) {
    // SAFETY: a zeroed set, filled with CPUs in range, for this thread.
    unsafe {
        let mut set: libc::cpu_set_t = std::mem::zeroed();
        for &c in cpus {
            libc::CPU_SET(c as usize, &mut set);
        }
        libc::sched_setaffinity(0, size_of::<libc::cpu_set_t>(), &set);
    }
}

/// What a thread does: a periodic job (offset, cost) or a busy loop.
#[derive(Clone, Copy)]
enum Work {
    Periodic { offset: u64, cost: u64 },
    Busy,
}

struct Bpf {
    child: Child,
    reply: BufReader<std::process::ChildStdout>,
}

impl Bpf {
    fn ask(&mut self, r: &protocol::Request) -> protocol::Reply {
        let stdin = self.child.stdin.as_mut().unwrap();
        writeln!(stdin, "{}", serde_json::to_string(r).unwrap()).unwrap();
        stdin.flush().unwrap();
        let mut line = String::new();
        self.reply.read_line(&mut line).unwrap();
        serde_json::from_str(&line).unwrap_or_else(|e| panic!("{e}: {line}"))
    }
}

/// Run one scenario: `competitor` beside `hi` and `k`; `k`'s figure.
async fn scenario(
    rt: &SchedHelper,
    bpf: &mut Bpf,
    cpus: &[u32],
    competitor: (Work, Option<i32>),
) -> protocol::LagThread {
    let threads = [
        (
            "hi",
            Work::Periodic {
                offset: 0,
                cost: 2_000_000,
            },
            Some(20),
        ),
        ("competitor", competitor.0, competitor.1),
        (
            "k",
            Work::Periodic {
                offset: 500_000,
                cost: 200_000,
            },
            Some(10),
        ),
    ];
    let go = Arc::new(Barrier::new(threads.len() + 1));
    let (tx, rx) = mpsc::channel();
    let start = mono_ns() + 200_000_000;
    let mut handles = Vec::new();
    for (name, work, _) in threads {
        let (go, tx, cpus) = (go.clone(), tx.clone(), cpus.to_vec());
        handles.push(std::thread::spawn(move || {
            pin(&cpus);
            // SAFETY: gettid has no arguments.
            tx.send((name, unsafe { libc::gettid() } as u32)).unwrap();
            go.wait();
            let end = start + RUN_NS;
            match work {
                Work::Busy => {
                    sleep_until(start);
                    while mono_ns() < end {
                        busy(1_000_000);
                    }
                }
                Work::Periodic { offset, cost } => {
                    let mut at = start + offset;
                    while at < end {
                        sleep_until(at);
                        busy(cost);
                        at += PERIOD_NS;
                    }
                }
            }
        }));
    }
    let mut k = 0;
    for _ in threads {
        let (name, tid) = rx.recv().unwrap();
        let prio = threads.iter().find(|t| t.0 == name).unwrap().2;
        if let Some(priority) = prio {
            let task = AppliedTask {
                policy: SchedPolicy::Fifo,
                priority,
                nice: 0,
                cpus: Some(CpuSet::new(cpus.iter().copied())),
                uclamp: None,
                reservation: None,
                task_name: name.into(),
                workers_pinned: false,
            };
            rt.apply_own_thread(tid, &task)
                .await
                .unwrap_or_else(|e| panic!("{name}: {e}"));
        }
        if name == "k" {
            k = tid;
        }
    }
    go.wait();
    for h in handles {
        h.join().unwrap();
    }
    let protocol::Reply::Lag(lag) = bpf.ask(&protocol::Request::ReadLag) else {
        panic!("no lag")
    };
    println!(
        "overflows {} thread_overflows {} high_cpu {}",
        lag.overflows, lag.thread_overflows, lag.high_cpu
    );
    lag.threads
        .into_iter()
        .find(|t| t.tid == k)
        .expect("k was timed")
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "needs the helpers' capabilities and two CPUs"]
async fn dispatch_lag_probe() {
    let cpus: Vec<u32> = std::env::var("PLAY_LAUNCH_LAG_CPUS")
        .unwrap_or_else(|_| "4,5".into())
        .split(',')
        .map(|c| c.trim().parse().unwrap())
        .collect();
    assert_eq!(cpus.len(), 2, "two CPUs");
    if std::env::var_os("PLAY_LAUNCH_RT_HELPER").is_none() {
        // SAFETY: set before any other thread reads the environment.
        unsafe {
            std::env::set_var(
                "PLAY_LAUNCH_RT_HELPER",
                install_dir().join("play_launch_rt_helper"),
            )
        };
    }
    let (rt, _owner) = SchedHelper::spawn().await.expect("the RT helper starts");
    let mut child = Command::new(install_dir().join("play_launch_bpf_helper"))
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .expect("the BPF helper starts");
    let reply = BufReader::new(child.stdout.take().unwrap());
    let mut bpf = Bpf { child, reply };
    let started = bpf.ask(&protocol::Request::Start {
        cpus: cpus.clone(),
        syscalls: false,
        syscalls_skip: 0,
        dispatch: Some(cpus.clone()),
    });
    assert_eq!(started, protocol::Reply::Ready, "{started:?}");
    bpf.ask(&protocol::Request::Read {
        planned: vec![std::process::id()],
    });
    tokio::time::sleep(Duration::from_millis(50)).await;

    let a = scenario(&rt, &mut bpf, &cpus, (Work::Busy, None)).await;
    println!("A (ordinary competitor): {a:?}");
    let b = scenario(
        &rt,
        &mut bpf,
        &cpus,
        (
            Work::Periodic {
                offset: 0,
                cost: 2_000_000,
            },
            Some(10),
        ),
    )
    .await;
    println!("B (same priority competitor): {b:?}");

    let jobs = RUN_NS / PERIOD_NS;
    for (name, t) in [("A", &a), ("B", &b)] {
        assert!(t.waits >= jobs / 2, "{name}: {} waits of {jobs}", t.waits);
        assert_eq!(t.overflows, 0, "{name}");
        assert_eq!(t.cpus, cpus, "{name}: its affinity is the set");
    }
    // A: starved at almost every wakeup, for a positive time.
    assert!(a.starved_at_wake * 10 >= a.waits * 9, "A: {a:?}");
    assert!(a.max_ns > 0, "A: {a:?}");
    // B: equal priority is not less urgent, so a wakeup beside `hi` and a
    // thread of `k`'s priority is not starved. A wait may still be starved
    // later, for real: the CPU `hi` frees can idle for a few microseconds
    // before the kernel pushes `k` there, which is dispatch lag.
    assert!(b.starved_at_wake * 50 < b.waits, "B: {b:?}");
    let _ = bpf.child.kill();
}
