//! Shedding a level's work at run time (#715 E1b): the mechanism, with no
//! contract key yet.
//!
//! When a fallback level is entered, the nodes it sheds must stop competing
//! with the level's reaction. Two mechanisms:
//!
//! - **Demote**: every thread of the process goes to `SCHED_OTHER`, nice 0,
//!   and is read back. Threads the process starts afterwards are found by a
//!   settle sweep and demoted too. The jobs keep running, below every
//!   real-time level.
//! - **Freeze**: the process stops running code, through `cgroup.freeze`
//!   where the member has a group of its own, else `SIGSTOP` to the process
//!   and its descendants. Reversible (`thaw`), and confirmed by the kernel's
//!   own report (`cgroup.events`, or each thread's state).
//!
//! The work runs on a thread of its own, [`Shedder`]. It is started early,
//! and the caller gives it a `SCHED_FIFO` priority above every real-time node
//! (as the monitor and the stop ladder get), since a shed is needed under
//! exactly the load that would starve an ordinary thread. The thread makes
//! the demotion itself, with no helper: lowering its own children to
//! `SCHED_OTHER` needs no privilege, and the helper's client runs on the
//! runtime's ordinary threads. It takes no lock. Each outcome goes to an
//! ordinary thread as a [`Row`] over a channel: the [`Book`] tells the audit
//! the new expected policy and writes `shed.json`.
//!
//! What a level sheds is not yet stated anywhere: ros-contract #262 is to
//! give it a spelling. Until then an [`Order`] is built only by tests, and
//! nothing in a run sends one.

use std::{
    collections::VecDeque,
    path::{Path, PathBuf},
    sync::mpsc::{Receiver, RecvTimeoutError, Sender, channel},
    time::{Duration, Instant},
};

use play_launch::sched::{self, AppliedTask, SchedPolicy};
use serde::Serialize;

use super::cgroup::CgroupTree;

/// How a level's shed takes effect.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Mechanism {
    Demote,
    Freeze,
}

/// One process a level sheds.
#[derive(Debug, Clone)]
pub struct Target {
    pub member: String,
    pub pid: u32,
    /// The member's own cgroup, where it has one; freezing uses it.
    pub group: Option<PathBuf>,
}

/// Shed `targets` for `level`, entered at `at_ns` (`CLOCK_MONOTONIC`).
#[derive(Debug, Clone)]
pub struct Order {
    pub level: String,
    pub at_ns: u64,
    pub mechanism: Mechanism,
    pub targets: Vec<Target>,
}

/// What shedding one process came to.
#[derive(Debug, Clone, PartialEq, Serialize)]
#[serde(tag = "result", rename_all = "snake_case")]
pub enum Outcome {
    /// Confirmed by the kernel `latency_ns` after the level was entered.
    Done { latency_ns: u64, threads: usize },
    /// Not confirmed; why.
    Failed { why: String },
}

/// One row of `shed.json`.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Row {
    pub level: String,
    pub member: String,
    pub pid: u32,
    pub mechanism: Mechanism,
    #[serde(flatten)]
    pub outcome: Outcome,
    /// Threads started after the shed that the settle sweep demoted.
    pub later_threads: usize,
    /// Whether this row reports the settle sweep rather than the shed.
    pub settle: bool,
}

/// A demoted thread's schedule.
pub fn demoted() -> AppliedTask {
    AppliedTask {
        policy: SchedPolicy::Other,
        priority: 0,
        nice: 0,
        cpus: None,
        uclamp: None,
        reservation: None,
        task_name: "shed".into(),
        workers_pinned: false,
    }
}

/// Why a freeze is refused, where it is: a process that maps Fast DDS's
/// shared memory may hold a lock there that its peers take, and a frozen
/// holder blocks them for as long as it is frozen. `accepted` says the
/// platform states it knows. Fast DDS on Humble turns its shared-memory
/// transport on by default, so a freeze is refused on most Fast DDS
/// launches unless the nodes run over UDP (`realization.middleware.transport:
/// udpv4`) or it is accepted.
pub fn refuse_freeze(order: &Order, accepted: bool) -> Result<(), String> {
    if order.mechanism != Mechanism::Freeze || accepted {
        return Ok(());
    }
    let processes: Vec<(String, u32)> = order
        .targets
        .iter()
        .map(|t| (t.member.clone(), t.pid))
        .collect();
    let shared: Vec<String> = crate::health::transport::read_back(&processes)
        .into_iter()
        .filter(|p| p.shm_files > 0)
        .map(|p| p.member)
        .collect();
    if shared.is_empty() {
        Ok(())
    } else {
        Err(format!(
            "level '{}': freezing {} is refused, since it maps Fast DDS's shared memory and a \
             frozen lock holder there blocks its peers (Fast DDS uses shared memory by default); \
             run it over UDP, or state that this is accepted",
            order.level,
            shared.join(", ")
        ))
    }
}

/// When the settle sweep looks again at a demoted process, after its shed.
const SETTLE: [Duration; 5] = [
    Duration::from_millis(20),
    Duration::from_millis(100),
    Duration::from_millis(500),
    Duration::from_secs(2),
    Duration::from_secs(5),
];

/// How long a shed waits for the kernel to confirm it.
const CONFIRM: Duration = Duration::from_secs(1);

enum Msg {
    Shed(Order),
    Thaw(Vec<Target>),
}

/// The shed thread.
pub struct Shedder {
    tx: Sender<Msg>,
    tid: u32,
}

impl Shedder {
    /// Start the thread; rows go to `report`. The caller schedules it
    /// ([`Self::tid`]).
    pub fn start(report: Sender<Row>) -> std::io::Result<Self> {
        let (tx, rx) = channel();
        let (tid_tx, tid_rx) = std::sync::mpsc::sync_channel(1);
        std::thread::Builder::new()
            .name("pl-shed".into())
            .spawn(move || {
                let _ = tid_tx.send(unsafe { libc::gettid() } as u32);
                run(rx, report);
            })?;
        let tid = tid_rx
            .recv()
            .map_err(|_| std::io::Error::other("the shed thread did not start"))?;
        Ok(Self { tx, tid })
    }

    pub fn tid(&self) -> u32 {
        self.tid
    }

    pub fn shed(&self, order: Order) {
        let _ = self.tx.send(Msg::Shed(order));
    }

    /// Undo a freeze. A demotion is undone by applying the plan again,
    /// which needs the helper's privilege, so not here.
    pub fn thaw(&self, targets: Vec<Target>) {
        let _ = self.tx.send(Msg::Thaw(targets));
    }
}

/// A demoted process the settle sweep still looks at.
struct Settling {
    level: String,
    target: Target,
    shed_at: Instant,
    next: usize,
    found: usize,
}

fn run(rx: Receiver<Msg>, report: Sender<Row>) {
    let mut settling: VecDeque<Settling> = VecDeque::new();
    loop {
        let due = settling
            .iter()
            .map(|s| s.shed_at + SETTLE[s.next])
            .min()
            .map(|d| d.saturating_duration_since(Instant::now()));
        let msg = match due {
            Some(wait) => rx.recv_timeout(wait),
            None => rx.recv().map_err(|_| RecvTimeoutError::Disconnected),
        };
        match msg {
            Ok(Msg::Shed(order)) => {
                for t in &order.targets {
                    let outcome = match order.mechanism {
                        Mechanism::Demote => demote(t.pid, order.at_ns),
                        Mechanism::Freeze => freeze(t, order.at_ns),
                    };
                    if order.mechanism == Mechanism::Demote
                        && matches!(outcome, Outcome::Done { .. })
                    {
                        settling.push_back(Settling {
                            level: order.level.clone(),
                            target: t.clone(),
                            shed_at: Instant::now(),
                            next: 0,
                            found: 0,
                        });
                    }
                    let _ = report.send(Row {
                        level: order.level.clone(),
                        member: t.member.clone(),
                        pid: t.pid,
                        mechanism: order.mechanism,
                        outcome,
                        later_threads: 0,
                        settle: false,
                    });
                }
            }
            Ok(Msg::Thaw(targets)) => {
                for t in &targets {
                    thaw(t);
                }
            }
            Err(RecvTimeoutError::Timeout) => {}
            Err(RecvTimeoutError::Disconnected) => return,
        }
        let now = Instant::now();
        let mut keep = VecDeque::new();
        while let Some(mut s) = settling.pop_front() {
            if now < s.shed_at + SETTLE[s.next] {
                keep.push_back(s);
                continue;
            }
            let later = settle(s.target.pid);
            s.found += later.unwrap_or(0);
            s.next += 1;
            if later.is_none() || s.next == SETTLE.len() {
                // The process ended, or the last look: say what the sweep
                // found.
                let _ = report.send(Row {
                    level: s.level.clone(),
                    member: s.target.member.clone(),
                    pid: s.target.pid,
                    mechanism: Mechanism::Demote,
                    outcome: match still_real_time(s.target.pid).as_slice() {
                        [] => Outcome::Done {
                            latency_ns: 0,
                            threads: sched::thread_ids(s.target.pid).len(),
                        },
                        left => Outcome::Failed {
                            why: format!("thread(s) {left:?} still run at a real-time policy"),
                        },
                    },
                    later_threads: s.found,
                    settle: true,
                });
            } else {
                keep.push_back(s);
            }
        }
        settling = keep;
    }
}

fn now_ns() -> u64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts) };
    ts.tv_sec as u64 * 1_000_000_000 + ts.tv_nsec as u64
}

/// Whether thread `tid` runs at a real-time policy (`SCHED_FIFO`, `SCHED_RR`
/// or `SCHED_DEADLINE`). `None` once it is gone. The demotion is read back
/// with this, not [`sched::deviations`], which compares nothing for a plain
/// `SCHED_OTHER` nice 0 schedule.
fn real_time(tid: u32) -> Option<bool> {
    let p = unsafe { libc::sched_getscheduler(tid as i32) };
    if p < 0 {
        return None;
    }
    let p = p & !libc::SCHED_RESET_ON_FORK;
    Some(
        p == libc::SCHED_FIFO || p == libc::SCHED_RR || p == 6, /* SCHED_DEADLINE */
    )
}

/// The threads of `pid` still at a real-time policy.
fn still_real_time(pid: u32) -> Vec<u32> {
    sched::thread_ids(pid)
        .into_iter()
        .filter(|&tid| real_time(tid) == Some(true))
        .collect()
}

/// Put thread `tid` at `SCHED_OTHER`. `sched::apply_thread` would not:
/// it treats a plain `SCHED_OTHER` nice 0 schedule as nothing to do, since
/// every thread it plans starts there. Lowering a child of this process to a
/// policy that is not real-time needs no privilege.
fn demote_thread(tid: u32) -> std::io::Result<()> {
    let param = libc::sched_param { sched_priority: 0 };
    if unsafe { libc::sched_setscheduler(tid as i32, libc::SCHED_OTHER, &param) } == 0 {
        Ok(())
    } else {
        Err(std::io::Error::last_os_error())
    }
}

/// Demote every thread of `pid`, then read each back.
fn demote(pid: u32, at_ns: u64) -> Outcome {
    let tids = sched::thread_ids(pid);
    if tids.is_empty() {
        return Outcome::Failed {
            why: "the process is gone".into(),
        };
    }
    // A thread that ended meanwhile is nothing to demote; the read-back
    // decides, and names the first refusal.
    let refused = tids
        .iter()
        .filter_map(|tid| demote_thread(*tid).err())
        .next();
    match still_real_time(pid).as_slice() {
        [] => Outcome::Done {
            latency_ns: now_ns().saturating_sub(at_ns),
            threads: tids.len(),
        },
        left => Outcome::Failed {
            why: format!(
                "read back, thread(s) {left:?} still run at a real-time policy{}",
                refused.map(|e| format!(" ({e})")).unwrap_or_default()
            ),
        },
    }
}

/// Demote the threads of `pid` that differ; how many, or `None` once the
/// process is gone.
fn settle(pid: u32) -> Option<usize> {
    if sched::thread_ids(pid).is_empty() {
        return None;
    }
    let differ = still_real_time(pid);
    for tid in &differ {
        let _ = demote_thread(*tid);
    }
    Some(differ.len())
}

/// Freeze `t`'s process, and wait for the kernel to say it is stopped.
fn freeze(t: &Target, at_ns: u64) -> Outcome {
    let started = Instant::now();
    let confirmed = match &t.group {
        Some(group) => {
            if !CgroupTree::set_frozen(group, true) {
                return Outcome::Failed {
                    why: format!("cannot write {}/cgroup.freeze", group.display()),
                };
            }
            wait_until(started, || CgroupTree::is_frozen(group) == Some(true))
        }
        None => {
            let pids = with_descendants(t.pid);
            if pids.is_empty() {
                return Outcome::Failed {
                    why: "the process is gone".into(),
                };
            }
            for p in &pids {
                unsafe { libc::kill(*p as i32, libc::SIGSTOP) };
            }
            wait_until(started, || pids.iter().all(|p| stopped(*p)))
        }
    };
    if confirmed {
        Outcome::Done {
            latency_ns: now_ns().saturating_sub(at_ns),
            threads: sched::thread_ids(t.pid).len(),
        }
    } else {
        Outcome::Failed {
            why: format!("not confirmed stopped within {} ms", CONFIRM.as_millis()),
        }
    }
}

fn thaw(t: &Target) {
    match &t.group {
        Some(group) => {
            CgroupTree::set_frozen(group, false);
        }
        None => {
            for p in with_descendants(t.pid) {
                unsafe { libc::kill(p as i32, libc::SIGCONT) };
            }
        }
    }
}

fn wait_until(started: Instant, mut done: impl FnMut() -> bool) -> bool {
    loop {
        if done() {
            return true;
        }
        if started.elapsed() >= CONFIRM {
            return false;
        }
        std::thread::sleep(Duration::from_micros(200));
    }
}

/// `pid` and every process below it (an `isolated` container's children).
fn with_descendants(pid: u32) -> Vec<u32> {
    let mut out = Vec::new();
    let mut todo = vec![pid];
    while let Some(p) = todo.pop() {
        if !Path::new(&format!("/proc/{p}")).exists() {
            continue;
        }
        out.push(p);
        for tid in sched::thread_ids(p) {
            if let Ok(text) = std::fs::read_to_string(format!("/proc/{p}/task/{tid}/children")) {
                todo.extend(
                    text.split_whitespace()
                        .filter_map(|c| c.parse::<u32>().ok()),
                );
            }
        }
    }
    out
}

/// Whether every thread of `pid` is stopped (`T`), or it is gone.
fn stopped(pid: u32) -> bool {
    sched::thread_ids(pid).iter().all(|tid| {
        std::fs::read_to_string(format!("/proc/{pid}/task/{tid}/stat"))
            .ok()
            .and_then(|s| {
                let after = s.rsplit_once(')')?.1;
                after
                    .split_whitespace()
                    .next()
                    .map(|st| st == "T" || st == "t")
            })
            .unwrap_or(true)
    })
}

/// The rows of a run's sheds, written to `shed.json`. Each demotion is also
/// entered in the audit with its new schedule, so the audit judges the
/// demoted policy rather than report it as a change.
#[derive(Debug, Default)]
pub struct Book {
    pub rows: Vec<Row>,
}

impl Book {
    pub fn note(&mut self, row: Row) {
        if row.mechanism == Mechanism::Demote
            && !row.settle
            && matches!(row.outcome, Outcome::Done { .. })
        {
            super::sched_audit::register(&row.member, row.pid, &demoted(), false);
        }
        self.rows.push(row);
    }

    pub fn write(&self, dir: &Path) -> std::io::Result<()> {
        if self.rows.is_empty() {
            return Ok(());
        }
        let text =
            serde_json::to_string_pretty(&serde_json::json!({ "version": 1, "sheds": self.rows }))?;
        std::fs::write(dir.join("shed.json"), text)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::process::{Child, Command};

    struct Kid(Child);
    impl Drop for Kid {
        fn drop(&mut self) {
            unsafe { libc::kill(self.0.id() as i32, libc::SIGCONT) };
            let _ = self.0.kill();
            let _ = self.0.wait();
        }
    }

    fn sleeper() -> Kid {
        Kid(Command::new("sleep").arg("30").spawn().unwrap())
    }

    fn order(mechanism: Mechanism, pid: u32, group: Option<PathBuf>) -> Order {
        Order {
            level: "stopped".into(),
            at_ns: now_ns(),
            mechanism,
            targets: vec![Target {
                member: "/shed_me".into(),
                pid,
                group,
            }],
        }
    }

    fn rows(shedder: &Shedder, rx: &Receiver<Row>, o: Order, n: usize) -> Vec<Row> {
        shedder.shed(o);
        (0..n)
            .map(|i| {
                rx.recv_timeout(Duration::from_secs(10))
                    .unwrap_or_else(|e| panic!("row {i}: {e:?}"))
            })
            .collect()
    }

    /// A process at `SCHED_FIFO` is demoted and read back at no real-time
    /// policy; the settle sweep then reports it whole. The latency is
    /// measured from the level's entry. Skipped where this test may not give
    /// its child a real-time policy (no `CAP_SYS_NICE`, no `RLIMIT_RTPRIO`).
    #[test]
    fn a_demoted_process_reads_back_no_real_time_policy() {
        let kid = sleeper();
        let pid = kid.0.id();
        let fifo = AppliedTask {
            policy: SchedPolicy::Fifo,
            priority: 1,
            ..demoted()
        };
        // Directly where this process may, else through the rt helper
        // (`PLAY_LAUNCH_RT_HELPER`, after `just setcap`), which acts for the
        // caller's own children.
        let given = sched::apply_task(pid, &fifo).is_ok() || {
            let rt = tokio::runtime::Builder::new_current_thread()
                .enable_all()
                .build()
                .unwrap();
            rt.block_on(async {
                match super::super::rt_helper_client::SchedHelper::spawn().await {
                    Ok((h, _)) => h.apply(pid, &fifo).await.is_ok(),
                    Err(_) => false,
                }
            })
        };
        if !given {
            eprintln!("SKIP: cannot give the child SCHED_FIFO here");
            return;
        }
        assert_eq!(still_real_time(pid), vec![pid]);
        let (tx, rx) = channel();
        let shedder = Shedder::start(tx).unwrap();
        let got = rows(&shedder, &rx, order(Mechanism::Demote, pid, None), 2);
        assert!(
            matches!(got[0].outcome, Outcome::Done { latency_ns, threads: 1 } if latency_ns > 0),
            "{got:?}"
        );
        assert!(still_real_time(pid).is_empty());
        assert!(
            got[1].settle && matches!(got[1].outcome, Outcome::Done { .. }),
            "{got:?}"
        );
    }

    /// The read-back sees a thread at a real-time policy, and does not see
    /// one at a plain one: this process's own thread, at `SCHED_OTHER`.
    #[test]
    fn the_read_back_tells_real_time_from_plain() {
        let me = std::process::id();
        assert_eq!(real_time(me), Some(false));
        assert!(still_real_time(me).is_empty());
        assert_eq!(real_time(u32::MAX - 1), None);
    }

    /// Under load: one busy thread per CPU at an ordinary priority, and the
    /// shed thread given `SCHED_FIFO` above them through the rt helper, as a
    /// run gives it. A freeze is confirmed within 50 ms of the level's entry
    /// (measured here: a few hundred microseconds). Skipped without the
    /// helper (`PLAY_LAUNCH_RT_HELPER`, after `just setcap`).
    #[test]
    fn a_shed_under_load_is_quick_from_a_fifo_thread() {
        let (tx, rx) = channel();
        let shedder = Shedder::start(tx).unwrap();
        let fifo = AppliedTask {
            policy: SchedPolicy::Fifo,
            priority: 50,
            ..demoted()
        };
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        let scheduled = rt.block_on(async {
            match super::super::rt_helper_client::SchedHelper::spawn().await {
                Ok((h, _)) => h.apply_own_thread(shedder.tid(), &fifo).await.is_ok(),
                Err(_) => false,
            }
        });
        if !scheduled {
            eprintln!("SKIP: the shed thread cannot be given SCHED_FIFO here");
            return;
        }
        let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let load: Vec<_> = (0..std::thread::available_parallelism().map_or(4, |n| n.get()))
            .map(|_| {
                let stop = stop.clone();
                std::thread::spawn(move || {
                    while !stop.load(std::sync::atomic::Ordering::Relaxed) {
                        std::hint::spin_loop();
                    }
                })
            })
            .collect();
        std::thread::sleep(Duration::from_millis(100));
        let kid = sleeper();
        let got = rows(&shedder, &rx, order(Mechanism::Freeze, kid.0.id(), None), 1);
        stop.store(true, std::sync::atomic::Ordering::Relaxed);
        for t in load {
            let _ = t.join();
        }
        let Outcome::Done { latency_ns, .. } = got[0].outcome else {
            panic!("{got:?}");
        };
        eprintln!("shed latency under load: {} us", latency_ns / 1000);
        assert!(latency_ns < 50_000_000, "{latency_ns} ns");
    }

    /// A process that is gone is reported failed, never done.
    #[test]
    fn a_gone_process_is_failed() {
        let (tx, rx) = channel();
        let shedder = Shedder::start(tx).unwrap();
        let got = rows(
            &shedder,
            &rx,
            order(Mechanism::Demote, u32::MAX - 1, None),
            1,
        );
        assert!(matches!(&got[0].outcome, Outcome::Failed { .. }), "{got:?}");
    }

    /// Without a cgroup, a freeze stops the process (and its children) and
    /// waits for the kernel to say so; thawing lets it run again.
    #[test]
    fn a_frozen_process_is_stopped_and_thaws() {
        let kid = sleeper();
        let pid = kid.0.id();
        let (tx, rx) = channel();
        let shedder = Shedder::start(tx).unwrap();
        let got = rows(&shedder, &rx, order(Mechanism::Freeze, pid, None), 1);
        assert!(matches!(got[0].outcome, Outcome::Done { .. }), "{got:?}");
        assert!(stopped(pid));
        shedder.thaw(order(Mechanism::Freeze, pid, None).targets);
        let start = Instant::now();
        while stopped(pid) && start.elapsed() < Duration::from_secs(2) {
            std::thread::sleep(Duration::from_millis(5));
        }
        assert!(!stopped(pid));
    }

    /// With a delegated cgroup, the group is frozen and confirmed through
    /// `cgroup.events`. Skipped where play_launch cannot make one.
    #[test]
    fn a_frozen_group_is_confirmed_by_the_kernel() {
        let Some(tree) = CgroupTree::probe() else {
            eprintln!("SKIP: no delegated cgroup here");
            return;
        };
        let Some(group) = tree.group_for(super::super::cgroup::GroupKind::Node, "shed_probe")
        else {
            eprintln!("SKIP: no group for the probe");
            return;
        };
        let kid = sleeper();
        let pid = kid.0.id();
        if std::fs::write(group.join("cgroup.procs"), pid.to_string()).is_err() {
            eprintln!("SKIP: cannot move the child into the probe group");
            return;
        }
        let (tx, rx) = channel();
        let shedder = Shedder::start(tx).unwrap();
        let got = rows(
            &shedder,
            &rx,
            order(Mechanism::Freeze, pid, Some(group.clone())),
            1,
        );
        assert!(matches!(got[0].outcome, Outcome::Done { .. }), "{got:?}");
        assert_eq!(CgroupTree::is_frozen(&group), Some(true));
        shedder.thaw(order(Mechanism::Freeze, pid, Some(group.clone())).targets);
        std::thread::sleep(Duration::from_millis(50));
        assert_eq!(CgroupTree::is_frozen(&group), Some(false));
    }

    /// A freeze of a process that maps Fast DDS's shared memory is refused
    /// unless accepted; a process that maps none is not.
    #[test]
    fn a_freeze_under_fast_dds_shared_memory_is_refused() {
        let kid = sleeper();
        let pid = kid.0.id();
        let o = order(Mechanism::Freeze, pid, None);
        assert!(refuse_freeze(&o, false).is_ok());
        // This test process maps a file named as Fast DDS names its ports.
        let path = "/dev/shm/fastrtps_port_shed_test";
        let file = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(true)
            .open(path)
            .unwrap();
        file.set_len(4096).unwrap();
        let map = unsafe {
            libc::mmap(
                std::ptr::null_mut(),
                4096,
                libc::PROT_READ,
                libc::MAP_SHARED,
                std::os::fd::AsRawFd::as_raw_fd(&file),
                0,
            )
        };
        assert_ne!(map, libc::MAP_FAILED);
        let me = order(Mechanism::Freeze, std::process::id(), None);
        let refused = refuse_freeze(&me, false);
        unsafe { libc::munmap(map, 4096) };
        let _ = std::fs::remove_file(path);
        assert!(refused.unwrap_err().contains("Fast DDS"));
        assert!(refuse_freeze(&me, true).is_ok());
        let demote = Order {
            mechanism: Mechanism::Demote,
            ..me
        };
        assert!(refuse_freeze(&demote, false).is_ok());
    }

    /// The book writes every row, and a run with none writes no file.
    #[test]
    fn the_book_writes_shed_json() {
        let dir = tempfile::tempdir().unwrap();
        let mut b = Book::default();
        b.write(dir.path()).unwrap();
        assert!(!dir.path().join("shed.json").exists());
        b.note(Row {
            level: "stopped".into(),
            member: "/gone".into(),
            pid: u32::MAX - 1,
            mechanism: Mechanism::Freeze,
            outcome: Outcome::Done {
                latency_ns: 1_500_000,
                threads: 3,
            },
            later_threads: 0,
            settle: false,
        });
        b.write(dir.path()).unwrap();
        let text = std::fs::read_to_string(dir.path().join("shed.json")).unwrap();
        assert!(text.contains("\"latency_ns\": 1500000"), "{text}");
        assert!(text.contains("\"mechanism\": \"freeze\""), "{text}");
        assert!(text.contains("\"result\": \"done\""), "{text}");
    }
}
