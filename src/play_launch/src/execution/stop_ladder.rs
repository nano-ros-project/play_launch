//! The stop that real-time overload cannot hold up (#482).
//!
//! A shutdown is driven from the tokio runtime: actors wait out each
//! process's `sigterm_timeout` and `sigkill_timeout` on tokio timers. Those
//! are ordinary threads. When the planned real-time work needs more than the
//! CPU play_launch runs on, they get only what RT throttling leaves (50 ms of
//! each second by default), and under PREEMPT_RT their timers do not fire at
//! all: the kernel runs ordinary timers in `ktimers`, a `SCHED_FIFO` 1 thread
//! that the overload starves. A shutdown measured 7 minutes there, and 18 s
//! on a generic kernel, with every step one throttle period apart. A
//! real-time node starved by a more urgent one cannot run its own SIGINT or
//! SIGTERM handler either, so only SIGKILL stops it.
//!
//! So one thread does nothing else: it holds a pidfd for each planned
//! real-time process, runs `SCHED_FIFO` above every one of them (placed as
//! the monitor thread is, `interception::monitor::placement`), and is woken
//! when the shutdown begins, by a futex rather than a timer. If a real-time
//! process is still alive when the ordinary ladder would already have
//! SIGKILLed it, this thread SIGKILLs it. That frees the CPU, and everything
//! else then stops in the ordinary way. A real-time thread's sleep is a hard
//! hrtimer under PREEMPT_RT (`__hrtimer_init_sleeper`), so its own deadline
//! fires there.
//!
//! The thread logs nothing and takes no lock an ordinary thread holds: it
//! reads its pids from a channel, and what it did is read afterwards
//! (`killed`).

use std::{
    os::fd::{AsRawFd, FromRawFd, OwnedFd},
    sync::{
        OnceLock,
        atomic::{AtomicU64, AtomicUsize, Ordering},
        mpsc::{Receiver, Sender, channel},
    },
    time::{Duration, Instant},
};

/// What the ladder is told.
enum Msg {
    /// A real-time process, as a pidfd opened while it was play_launch's
    /// unreaped child, so it cannot name another process later.
    Planned { pid: u32, fd: OwnedFd },
    /// The shutdown began.
    Begin,
}

static TX: OnceLock<Sender<Msg>> = OnceLock::new();
static KILLED: AtomicUsize = AtomicUsize::new(0);
/// `CLOCK_MONOTONIC` when `begin` was called and when the thread woke for it,
/// in ns: how promptly the ladder takes over is what it exists for.
static BEGUN_NS: AtomicU64 = AtomicU64::new(0);
static WOKE_NS: AtomicU64 = AtomicU64::new(0);

/// A margin past the ordinary ladder's last SIGKILL, so that on a host that
/// is not overloaded the ordinary ladder always acts first.
const MARGIN: Duration = Duration::from_secs(1);

/// How long after the shutdown begins the ordinary ladder has SIGKILLed every
/// process: the wait for the group's SIGINT, then the longest
/// `sigterm_timeout` + `sigkill_timeout` of the model, plus `MARGIN`.
pub fn deadline_after(model: &ros_launch_manifest_model::SystemModel) -> Duration {
    let longest = model
        .structure
        .nodes
        .values()
        .map(|n| {
            let s = crate::process::stop::StopSchedule::new(n.sigterm_timeout, n.sigkill_timeout);
            s.sigterm + s.sigkill
        })
        .max()
        .unwrap_or_else(|| {
            let s = crate::process::stop::StopSchedule::default();
            s.sigterm + s.sigkill
        });
    crate::process::stop::GROUP_SIGNAL_WAIT + longest + MARGIN
}

/// Start the ladder's thread; it waits for `begin`. Returns its thread id, for
/// the caller to give it its schedule. `None` if it was already started.
pub fn start(after: Duration) -> Option<u32> {
    let (tx, rx) = channel();
    TX.set(tx).ok()?;
    let (tid_tx, tid_rx) = std::sync::mpsc::sync_channel(1);
    std::thread::Builder::new()
        .name("pl-stop".into())
        .spawn(move || {
            let _ = tid_tx.send(unsafe { libc::gettid() } as u32);
            run(rx, after);
        })
        .ok()?;
    tid_rx.recv().ok()
}

/// Enter a planned real-time process. A no-op where the ladder was not
/// started, or the process is already gone.
pub fn register(pid: u32) {
    let Some(tx) = TX.get() else { return };
    if let Some(fd) = pidfd_open(pid) {
        let _ = tx.send(Msg::Planned { pid, fd });
    }
}

/// The shutdown began. Called from `initiate_shutdown`; idempotent.
pub fn begin() {
    if let Some(tx) = TX.get() {
        let _ = BEGUN_NS.compare_exchange(0, now_ns(), Ordering::AcqRel, Ordering::Acquire);
        let _ = tx.send(Msg::Begin);
    }
}

/// How many real-time processes the ladder SIGKILLed.
pub fn killed() -> usize {
    KILLED.load(Ordering::Acquire)
}

/// How long after `begin` the ladder's thread woke, where it has.
pub fn woke_after() -> Option<Duration> {
    let (b, w) = (
        BEGUN_NS.load(Ordering::Acquire),
        WOKE_NS.load(Ordering::Acquire),
    );
    (b > 0 && w > 0).then(|| Duration::from_nanos(w.saturating_sub(b)))
}

fn now_ns() -> u64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts) };
    ts.tv_sec as u64 * 1_000_000_000 + ts.tv_nsec as u64
}

fn run(rx: Receiver<Msg>, after: Duration) {
    let mut planned = Vec::new();
    loop {
        match rx.recv() {
            Ok(Msg::Planned { pid, fd }) => enter(&mut planned, pid, fd),
            Ok(Msg::Begin) => {
                WOKE_NS.store(now_ns(), Ordering::Release);
                break;
            }
            Err(_) => return,
        }
    }
    let deadline = Instant::now() + after;
    // Entered after the shutdown began: a spawn that was under way.
    planned.extend(rx.try_iter().filter_map(|m| match m {
        Msg::Planned { pid, fd } => Some((pid, fd)),
        Msg::Begin => None,
    }));
    let n = stop_by(planned, deadline);
    KILLED.fetch_add(n, Ordering::AcqRel);
}

/// Add a process, first dropping those that have exited: a real-time node
/// that crash-loops all run long would otherwise leave play_launch one open
/// pidfd per incarnation until the shutdown.
fn enter(planned: &mut Vec<(u32, OwnedFd)>, pid: u32, fd: OwnedFd) {
    let mut fds = pollfds(planned);
    // A zero timeout: this only reads which pidfds are readable now.
    if unsafe { libc::poll(fds.as_mut_ptr(), fds.len() as libc::nfds_t, 0) } > 0 {
        retain_alive(planned, &fds);
    }
    planned.push((pid, fd));
}

fn pollfds(planned: &[(u32, OwnedFd)]) -> Vec<libc::pollfd> {
    planned
        .iter()
        .map(|(_, fd)| libc::pollfd {
            fd: fd.as_raw_fd(),
            events: libc::POLLIN,
            revents: 0,
        })
        .collect()
}

/// Keep the entries whose pidfd `poll` did not report: a pidfd is readable
/// once its process has exited.
fn retain_alive(planned: &mut Vec<(u32, OwnedFd)>, fds: &[libc::pollfd]) {
    let mut i = 0;
    planned.retain(|_| {
        let gone = fds[i].revents != 0;
        i += 1;
        !gone
    });
}

/// Wait until every process in `planned` has exited or `deadline` passes,
/// then SIGKILL those still alive. Returns how many it SIGKILLed.
fn stop_by(mut planned: Vec<(u32, OwnedFd)>, deadline: Instant) -> usize {
    loop {
        if planned.is_empty() {
            return 0;
        }
        let left = deadline.saturating_duration_since(Instant::now());
        if left.is_zero() {
            break;
        }
        let mut fds = pollfds(&planned);
        let ms = left.as_millis().clamp(1, i32::MAX as u128) as i32;
        if unsafe { libc::poll(fds.as_mut_ptr(), fds.len() as libc::nfds_t, ms) } > 0 {
            retain_alive(&mut planned, &fds);
        }
    }
    planned.iter().filter(|(_, fd)| pidfd_kill(fd)).count()
}

fn pidfd_open(pid: u32) -> Option<OwnedFd> {
    let fd = unsafe { libc::syscall(libc::SYS_pidfd_open, pid as libc::pid_t, 0) };
    (fd >= 0).then(|| unsafe { OwnedFd::from_raw_fd(fd as i32) })
}

/// SIGKILL the process; false where it had already exited.
fn pidfd_kill(fd: &OwnedFd) -> bool {
    let r = unsafe {
        libc::syscall(
            libc::SYS_pidfd_send_signal,
            fd.as_raw_fd(),
            libc::SIGKILL,
            std::ptr::null::<libc::siginfo_t>(),
            0,
        )
    };
    r == 0
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A child that ignores SIGINT and SIGTERM, as a starved real-time node
    /// does in effect. `exec`, so no grandchild outlives the kill (an ignored
    /// signal stays ignored across it).
    fn stubborn() -> std::process::Child {
        std::process::Command::new("sh")
            .args(["-c", "trap '' INT TERM; exec sleep 30"])
            .spawn()
            .unwrap()
    }

    #[test]
    fn a_process_alive_at_the_deadline_is_killed() {
        let mut child = stubborn();
        let fd = pidfd_open(child.id()).unwrap();
        let began = Instant::now();
        let killed = stop_by(vec![(child.id(), fd)], began + Duration::from_millis(200));
        assert_eq!(killed, 1);
        let status = child.wait().unwrap();
        use std::os::unix::process::ExitStatusExt;
        assert_eq!(status.signal(), Some(libc::SIGKILL));
        assert!(began.elapsed() >= Duration::from_millis(200));
    }

    #[test]
    fn a_process_that_exits_in_time_is_not_killed_and_the_wait_ends_with_it() {
        let mut child = std::process::Command::new("sleep")
            .arg("0.1")
            .spawn()
            .unwrap();
        let fd = pidfd_open(child.id()).unwrap();
        let began = Instant::now();
        let killed = stop_by(vec![(child.id(), fd)], began + Duration::from_secs(10));
        assert_eq!(killed, 0);
        assert!(began.elapsed() < Duration::from_secs(5));
        assert!(child.wait().unwrap().success());
    }

    #[test]
    fn an_exited_process_is_dropped_when_another_is_entered() {
        let mut gone = std::process::Command::new("true").spawn().unwrap();
        let gone_fd = pidfd_open(gone.id()).unwrap();
        // Exited, not reaped: its pidfd is readable.
        let mut fds = [libc::pollfd {
            fd: gone_fd.as_raw_fd(),
            events: libc::POLLIN,
            revents: 0,
        }];
        assert_eq!(unsafe { libc::poll(fds.as_mut_ptr(), 1, 5_000) }, 1);
        let mut planned = Vec::new();
        enter(&mut planned, gone.id(), gone_fd);
        let mut live = stubborn();
        enter(&mut planned, live.id(), pidfd_open(live.id()).unwrap());
        let pids: Vec<u32> = planned.iter().map(|(p, _)| *p).collect();
        assert_eq!(pids, vec![live.id()]);
        gone.wait().unwrap();
        live.kill().unwrap();
        live.wait().unwrap();
    }

    #[test]
    fn the_deadline_is_the_ordinary_ladders_plus_a_margin() {
        let mut model = ros_launch_manifest_model::SystemModel::default();
        let n = ros_launch_manifest_model::NodeInstance {
            sigterm_timeout: Some(20.0),
            sigkill_timeout: Some(0.5),
            ..Default::default()
        };
        model.structure.nodes.insert("/a".into(), n);
        model.structure.nodes.insert(
            "/b".into(),
            ros_launch_manifest_model::NodeInstance::default(),
        );
        assert_eq!(
            deadline_after(&model),
            crate::process::stop::GROUP_SIGNAL_WAIT + Duration::from_millis(20_500) + MARGIN
        );
    }
}
