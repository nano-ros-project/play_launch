//! A synthetic run of the futex-waker program (#684), on this host's kernel,
//! with the installed BPF helper's capabilities. Ignored by default:
//!
//! ```text
//! just build-bpf-helper && just setcap
//! cargo test -p play_launch --lib futex_waker_probe -- --ignored --nocapture
//! ```
//!
//! Five cases, each on raw private futexes of this process:
//! - one waker wakes one waiter: every return of 0 is charged to it;
//! - one `FUTEX_WAKE` of 2 releases two waiters: each is charged to it;
//! - a waiter is requeued from one address to another by one thread and
//!   woken there by another: it is charged to the thread that woke it, never
//!   to the one that requeued it;
//! - a wait that times out has no waker;
//! - a wait on a changed value fails at once (`EAGAIN`) and has no waker.

use crate::execution::cpu_watch::protocol;
use std::{
    io::{BufRead, BufReader, Write},
    path::PathBuf,
    process::{Child, Command, Stdio},
    sync::{
        Arc,
        atomic::{AtomicU32, Ordering::SeqCst},
    },
    time::Duration,
};

const ROUNDS: u32 = 100;
const PRIVATE: i32 = libc::FUTEX_PRIVATE_FLAG;

fn install_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../install/play_launch/lib/play_launch")
}

fn gettid() -> u32 {
    // SAFETY: gettid has no arguments.
    unsafe { libc::gettid() as u32 }
}

/// `FUTEX_WAIT` on `a` while it holds `val`; its return, or `-errno`.
fn wait(a: &AtomicU32, val: u32, timeout: Option<Duration>) -> i64 {
    let ts = timeout.map(|t| libc::timespec {
        tv_sec: t.as_secs() as i64,
        tv_nsec: t.subsec_nanos() as i64,
    });
    let tsp = ts.as_ref().map_or(std::ptr::null(), |t| t as *const _);
    // SAFETY: a futex wait on a live u32, with a valid or null timespec.
    let r = unsafe {
        libc::syscall(
            libc::SYS_futex,
            a.as_ptr(),
            libc::FUTEX_WAIT | PRIVATE,
            val,
            tsp,
        )
    };
    if r < 0 {
        -(std::io::Error::last_os_error().raw_os_error().unwrap_or(0) as i64)
    } else {
        r
    }
}

fn wake(a: &AtomicU32, n: i32) -> i64 {
    // SAFETY: a futex wake on a live u32.
    unsafe { libc::syscall(libc::SYS_futex, a.as_ptr(), libc::FUTEX_WAKE | PRIVATE, n) }
}

/// Move up to one waiter of `from` (holding `val`) to `to`, waking none.
fn requeue(from: &AtomicU32, to: &AtomicU32, val: u32) -> i64 {
    // SAFETY: a futex requeue between two live u32s; `nr_requeue` travels
    // in the timeout argument, as the kernel reads it.
    unsafe {
        libc::syscall(
            libc::SYS_futex,
            from.as_ptr(),
            libc::FUTEX_CMP_REQUEUE | PRIVATE,
            0,
            1usize,
            to.as_ptr(),
            val,
        )
    }
}

/// Whether `tid` of this process is asleep (state `S`).
fn asleep(tid: u32) -> bool {
    std::fs::read_to_string(format!("/proc/self/task/{tid}/stat"))
        .ok()
        .and_then(|s| s.rsplit_once(") ").map(|(_, r)| r.starts_with('S')))
        .unwrap_or(false)
}

fn until_asleep(tid: &AtomicU32) {
    while tid.load(SeqCst) == 0 || !asleep(tid.load(SeqCst)) {
        std::thread::sleep(Duration::from_micros(200));
    }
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

/// Waits on `a` for `rounds` wakes, each awaited as `val == 0 -> 1`; its tid.
fn waiter(a: Arc<AtomicU32>, tid: Arc<AtomicU32>, rounds: u32) -> std::thread::JoinHandle<()> {
    std::thread::spawn(move || {
        tid.store(gettid(), SeqCst);
        for _ in 0..rounds {
            while a.load(SeqCst) == 0 {
                wait(&a, 0, None);
            }
            a.store(0, SeqCst);
        }
    })
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "needs the BPF helper's capabilities"]
async fn futex_waker_probe() {
    let mut child = Command::new(install_dir().join("play_launch_bpf_helper"))
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .expect("the BPF helper starts");
    let reply = BufReader::new(child.stdout.take().unwrap());
    let mut bpf = Bpf { child, reply };
    let started = bpf.ask(&protocol::Request::Start {
        cpus: vec![0],
        syscalls: true,
        syscalls_skip: 0,
        dispatch: None,
    });
    assert_eq!(started, protocol::Reply::Ready, "{started:?}");
    bpf.ask(&protocol::Request::Read {
        planned: vec![std::process::id()],
    });
    tokio::time::sleep(Duration::from_millis(50)).await;

    // 1. One waker, one waiter.
    let (a, w1) = (Arc::new(AtomicU32::new(0)), Arc::new(AtomicU32::new(0)));
    let h = waiter(a.clone(), w1.clone(), ROUNDS);
    let x = {
        let (a, w1) = (a.clone(), w1.clone());
        std::thread::spawn(move || {
            for _ in 0..ROUNDS {
                until_asleep(&w1);
                a.store(1, SeqCst);
                wake(&a, 1);
                while a.load(SeqCst) == 1 {
                    std::thread::yield_now();
                }
            }
            gettid()
        })
    };
    h.join().unwrap();
    let x = x.join().unwrap();

    // 2. One FUTEX_WAKE of 2 releases two waiters.
    let b = Arc::new(AtomicU32::new(0));
    let (w2, w3) = (Arc::new(AtomicU32::new(0)), Arc::new(AtomicU32::new(0)));
    let mut hs = Vec::new();
    for w in [&w2, &w3] {
        let (b, w) = (b.clone(), w.clone());
        hs.push(std::thread::spawn(move || {
            w.store(gettid(), SeqCst);
            for round in 1..=ROUNDS {
                while b.load(SeqCst) < round {
                    wait(&b, round - 1, None);
                }
            }
        }));
    }
    let y = {
        let (b, w2, w3) = (b.clone(), w2.clone(), w3.clone());
        std::thread::spawn(move || {
            for round in 1..=ROUNDS {
                until_asleep(&w2);
                until_asleep(&w3);
                b.store(round, SeqCst);
                wake(&b, 2);
            }
            gettid()
        })
    };
    for h in hs {
        h.join().unwrap();
    }
    let y = y.join().unwrap();

    // 3. Requeued by Z from c to d, woken on d by Q.
    const REQUEUES: u32 = 20;
    let (c, d) = (Arc::new(AtomicU32::new(0)), Arc::new(AtomicU32::new(0)));
    let w4 = Arc::new(AtomicU32::new(0));
    let done = Arc::new(AtomicU32::new(0));
    let h = {
        let (c, w4, done) = (c.clone(), w4.clone(), done.clone());
        std::thread::spawn(move || {
            w4.store(gettid(), SeqCst);
            for round in 1..=REQUEUES {
                while done.load(SeqCst) < round {
                    wait(&c, 0, None);
                }
            }
        })
    };
    let (z, q) = (Arc::new(AtomicU32::new(0)), Arc::new(AtomicU32::new(0)));
    {
        let (c, d, w4, done, z, q) = (
            c.clone(),
            d.clone(),
            w4.clone(),
            done.clone(),
            z.clone(),
            q.clone(),
        );
        // Z requeues and Q wakes, each in a thread of its own, in turn.
        let turn = Arc::new(AtomicU32::new(0));
        let zt = {
            let (c, d, w4, turn, z) = (c.clone(), d.clone(), w4.clone(), turn.clone(), z.clone());
            std::thread::spawn(move || {
                z.store(gettid(), SeqCst);
                for round in 1..=REQUEUES {
                    until_asleep(&w4);
                    while requeue(&c, &d, 0) < 1 {
                        std::thread::sleep(Duration::from_micros(200));
                    }
                    turn.store(round, SeqCst);
                }
            })
        };
        let qt = {
            let (d, turn, q) = (d.clone(), turn.clone(), q.clone());
            std::thread::spawn(move || {
                q.store(gettid(), SeqCst);
                for round in 1..=REQUEUES {
                    while turn.load(SeqCst) < round {
                        std::thread::yield_now();
                    }
                    std::thread::sleep(Duration::from_millis(1));
                    done.store(round, SeqCst);
                    while wake(&d, 1) < 1 {
                        std::thread::sleep(Duration::from_micros(200));
                    }
                }
            })
        };
        zt.join().unwrap();
        qt.join().unwrap();
    }
    h.join().unwrap();

    // 4. A wait that times out, and 5. one that fails at once.
    let e = Arc::new(AtomicU32::new(0));
    let (w5, w6) = (Arc::new(AtomicU32::new(0)), Arc::new(AtomicU32::new(0)));
    let h5 = {
        let (e, w5) = (e.clone(), w5.clone());
        std::thread::spawn(move || {
            w5.store(gettid(), SeqCst);
            for _ in 0..20 {
                assert_eq!(
                    wait(&e, 0, Some(Duration::from_millis(2))),
                    -(libc::ETIMEDOUT as i64)
                );
            }
        })
    };
    let h6 = {
        let (e, w6) = (e.clone(), w6.clone());
        std::thread::spawn(move || {
            w6.store(gettid(), SeqCst);
            for _ in 0..20 {
                assert_eq!(wait(&e, 7, None), -(libc::EAGAIN as i64));
            }
        })
    };
    h5.join().unwrap();
    h6.join().unwrap();

    let protocol::Reply::Jobs(jobs) = bpf.ask(&protocol::Request::ReadJobs) else {
        panic!("no jobs")
    };
    println!(
        "clashes {} waker_source {}",
        jobs.clashes, jobs.waker_source
    );
    assert_eq!(jobs.waker_source, "futex_wake_mark", "this kernel has it");
    let of = |tid: u32| {
        let t = jobs
            .threads
            .iter()
            .find(|t| t.tid == tid)
            .unwrap_or_else(|| panic!("{tid} was not measured"));
        let f = t
            .cuts
            .iter()
            .find(|c| c.call == "futex_wait")
            .cloned()
            .unwrap_or_default();
        println!(
            "tid {tid}: returned_zero {} timed_out {} failed {} wakers {:?} elsewhere {} unseen {}",
            f.returned_zero, f.timed_out, f.failed, t.wakers, t.wakers_elsewhere, t.woken_unseen
        );
        (t.clone(), f)
    };
    let only = |tid: u32, waker: u32| {
        let (t, f) = of(tid);
        assert!(f.returned_zero > 0, "{tid} was never woken");
        assert_eq!(t.woken_unseen, 0, "{tid}: a wake not seen");
        assert_eq!(t.wakers_elsewhere, 0);
        assert_eq!(t.wakers.len(), 1, "{tid}: {:?}", t.wakers);
        assert_eq!(t.wakers[0].tid, waker, "{tid}: {:?}", t.wakers);
        assert_eq!(t.wakers[0].process, std::process::id());
        assert_eq!(
            t.wakers[0].wakes, f.returned_zero,
            "{tid}: every return of 0 charged"
        );
    };
    only(w1.load(SeqCst), x);
    only(w2.load(SeqCst), y);
    only(w3.load(SeqCst), y);
    let (zt, qt) = (z.load(SeqCst), q.load(SeqCst));
    only(w4.load(SeqCst), qt);
    assert!(
        of(w4.load(SeqCst)).0.wakers.iter().all(|w| w.tid != zt),
        "the requeuer woke nothing"
    );
    for (tid, timed_out, failed) in [(w5.load(SeqCst), 20, 0), (w6.load(SeqCst), 0, 20)] {
        let (t, f) = of(tid);
        assert_eq!(
            (f.returned_zero, f.timed_out, f.failed),
            (0, timed_out, failed)
        );
        assert!(
            t.wakers.is_empty(),
            "{tid}: a wait that was not woken has no waker: {:?}",
            t.wakers
        );
        assert_eq!(t.woken_unseen, 0);
    }
    let _ = bpf.child.kill();
}
