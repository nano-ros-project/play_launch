//! Whether a ranked executor yields to its equals before each look
//! (play_launch #661).
//!
//! `check` states `RANKED_TIE_PREMISE`: a thread that runs its callbacks by
//! rank beside threads of its own priority counts its less urgent callbacks
//! once, because play_launch_container's `RankedExecutor` calls
//! `sched_yield()` before each `rcl_wait` under SCHED_FIFO and SCHED_RR. Here
//! that is watched: on each thread the executor announced, a look (an
//! `rcl_wait`) is counted, and so is a look with no `sched_yield` on that
//! thread since the one before. play_launch judges the counts against the
//! thread's policy.
//!
//! Only announced threads count. A ranked process has other threads that
//! wait without a yield (the component manager's executor, an executor a
//! composable spins), and they are SCHED_FIFO too under the plan's sweep, so
//! the thread says so itself: `RankedExecutor::spin()` calls
//! [`play_launch_interception_ranked_thread`], found by `dlsym`, as it starts
//! and as it stops.
//!
//! Once a second, and once more at exit, each announced thread whose counts
//! moved becomes one `YieldTally` event with its running totals, so a lost
//! event loses nothing. Costs a thread-local read per yield and per look.

use crate::event::{EventKind, InterceptionEvent, monotonic_ns, tid};
use parking_lot::Mutex;
use spsc_shm::Producer;
use std::{
    cell::Cell,
    sync::{
        Arc, OnceLock,
        atomic::{AtomicBool, AtomicU64, Ordering::Relaxed},
    },
};

type Sink = Arc<Mutex<Producer<InterceptionEvent>>>;

/// One announced thread's running totals.
#[derive(Default)]
struct Counts {
    tid: u32,
    looks: AtomicU64,
    unyielded: AtomicU64,
    /// Whether its ranked loop still runs.
    running: AtomicBool,
}

/// What a tally last sent, per thread: (looks, unyielded, running).
type Sent = (u64, u64, bool);

static THREADS: Mutex<Vec<(Arc<Counts>, Option<Sent>)>> = Mutex::new(Vec::new());
static SINK: OnceLock<Sink> = OnceLock::new();
static FLUSHER: OnceLock<()> = OnceLock::new();

thread_local! {
    /// This thread's counts while its ranked loop runs.
    static MINE: std::cell::RefCell<Option<Arc<Counts>>> = const { std::cell::RefCell::new(None) };
    /// A `sched_yield` since this thread's last look.
    static YIELDED: Cell<bool> = const { Cell::new(false) };
}

/// Called by `RankedExecutor::spin()` (found by `dlsym`): 1 as its ranked
/// loop starts on this thread, 0 as it stops.
#[unsafe(no_mangle)]
pub extern "C" fn play_launch_interception_ranked_thread(on: libc::c_int) {
    MINE.with(|m| {
        let mut m = m.borrow_mut();
        if on != 0 {
            let counts = Arc::new(Counts {
                tid: tid(),
                running: AtomicBool::new(true),
                ..Default::default()
            });
            THREADS.lock().push((counts.clone(), None));
            *m = Some(counts);
            // The loop yields before its first look.
            YIELDED.with(|y| y.set(false));
        } else if let Some(counts) = m.take() {
            counts.running.store(false, Relaxed);
        }
    });
    if on != 0 {
        start_flusher();
    }
}

/// Notes a yield on an announced thread. Called from the `sched_yield` hook.
pub(crate) fn on_yield() {
    YIELDED.with(|y| y.set(true));
}

/// Counts a look on an announced thread. Called before `rcl_wait`.
pub(crate) fn before_wait() {
    MINE.with(|m| {
        if let Some(counts) = m.borrow().as_ref() {
            counts.looks.fetch_add(1, Relaxed);
            if !YIELDED.with(|y| y.replace(false)) {
                counts.unyielded.fetch_add(1, Relaxed);
            }
        }
    });
}

/// Called once, when the process's ring opens.
pub(crate) fn enable(sink: &Sink) {
    let _ = SINK.set(sink.clone());
    // SAFETY: registers a plain function.
    unsafe { libc::atexit(flush_at_exit) };
}

fn start_flusher() {
    FLUSHER.get_or_init(|| {
        let _ = std::thread::Builder::new()
            .name("pl-ties".into())
            .spawn(|| {
                loop {
                    std::thread::sleep(std::time::Duration::from_secs(1));
                    flush();
                }
            });
    });
}

extern "C" fn flush_at_exit() {
    flush();
}

/// One `YieldTally` per announced thread whose counts moved.
fn flush() {
    let Some(sink) = SINK.get() else {
        return;
    };
    let now = monotonic_ns();
    let mut events = Vec::new();
    for (counts, sent) in THREADS.lock().iter_mut() {
        let at = (
            counts.looks.load(Relaxed),
            counts.unyielded.load(Relaxed),
            counts.running.load(Relaxed),
        );
        if *sent == Some(at) {
            continue;
        }
        *sent = Some(at);
        events.push(tally(counts.tid, at, policy_of(counts.tid), now));
    }
    let mut sink = sink.lock();
    for e in &events {
        crate::drop_counter::push_or_count(&mut sink, e);
    }
}

/// The thread's policy as the kernel has it, without the reset-on-fork
/// flag; -1 where it cannot be read.
fn policy_of(tid: u32) -> i32 {
    // SAFETY: a plain system call on a thread id.
    let p = unsafe { libc::sched_getscheduler(tid as libc::pid_t) };
    if p < 0 { -1 } else { p & !libc::SCHED_RESET_ON_FORK }
}

/// `handle` carries the looks, `topic_hash` the looks with no yield before
/// them, `stamp_sec` the policy and `stamp_nanosec` 1 while the loop runs.
fn tally(tid: u32, (looks, unyielded, running): Sent, policy: i32, now: u64) -> InterceptionEvent {
    InterceptionEvent {
        kind: EventKind::YieldTally,
        _pad: [0; 3],
        handle: looks,
        topic_hash: unyielded,
        stamp_sec: policy,
        stamp_nanosec: running as u32,
        monotonic_ns: now,
        cpu_ns: 0,
        tid,
        payload_bytes: 0,
        recv_ns: 0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn counts_of_this_thread() -> (u64, u64) {
        MINE.with(|m| {
            let m = m.borrow();
            let c = m.as_ref().unwrap();
            (c.looks.load(Relaxed), c.unyielded.load(Relaxed))
        })
    }

    #[test]
    fn a_look_without_a_yield_is_counted_on_an_announced_thread_only() {
        std::thread::spawn(|| {
            // Not announced: nothing is counted, and nothing is kept.
            before_wait();
            assert!(MINE.with(|m| m.borrow().is_none()));
            play_launch_interception_ranked_thread(1);
            for _ in 0..3 {
                on_yield();
                before_wait();
            }
            before_wait();
            on_yield();
            on_yield();
            before_wait();
            before_wait();
            assert_eq!(counts_of_this_thread(), (6, 2));
            play_launch_interception_ranked_thread(0);
            // Stopped: no longer counted.
            before_wait();
            assert!(MINE.with(|m| m.borrow().is_none()));
        })
        .join()
        .unwrap();
    }

    #[test]
    fn a_tally_carries_its_running_totals_and_the_policy() {
        let e = tally(42, (10, 3, true), libc::SCHED_FIFO, 7);
        assert_eq!(e.kind, EventKind::YieldTally);
        assert_eq!((e.tid, e.handle, e.topic_hash), (42, 10, 3));
        assert_eq!((e.stamp_sec, e.stamp_nanosec), (libc::SCHED_FIFO, 1));
    }
}
