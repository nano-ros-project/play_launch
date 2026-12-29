//! What each callback used: CPU time, elapsed time, and how often its thread
//! gave up the CPU by itself, which is what blocking looks like.
//!
//! A callback has no hook of its own in rcl. Its executor calls `rcl_take`,
//! `rcl_timer_call` or a request or response take right before it, and one of
//! those or `rcl_wait` after it, so a job runs from one such call to the next
//! on the same thread. It includes the take and the executor's own few
//! microseconds.
//!
//! On only in processes play_launch asks (`PLAY_LAUNCH_INTERCEPTION_JOBS`),
//! the real-time ones: a boundary costs about 0.5 us, most of it two system
//! calls.
//!
//! A take is a boundary only when an executor took it: its handle is in a
//! wait set the process waited on. A node may also take a subscription
//! itself, inside a callback (a polling subscriber: Autoware's
//! `take_data()`, `take_and_update()`, `sub->take()`), from a callback group
//! no executor waits on. That take is part of the callback that makes it, so
//! the job it is in stays open; before, it ended a timer's job at its first
//! poll, and the job's cost and every publish after the poll were lost to it.
//!
//! **The thread's CPU clock can miss time the thread ran** (play_launch #471):
//! under PREEMPT_RT up to a tick for each stretch it spends on the CPU. A
//! callback whose thread never left the CPU is charged the time on the wall when
//! that is more ([`spent`]): it holds the interrupts too, and is never too low.
//! For any other nothing can tell, and the event says in how many stretches it
//! ran; play_launch makes of it what may be missing (`interception::cpu_gap`).
//!
//! When several threads wait on one wait set (a multi-threaded executor), a
//! thread that finished its callback blocks on the executor's lock before the
//! next boundary. That is not the callback's, so such a process is marked.

use crate::event::{EventKind, InterceptionEvent, monotonic_ns, thread_cpu_ns, tid};
use parking_lot::{Mutex, RwLock};
use spsc_shm::Producer;
use std::{
    cell::{Cell, RefCell},
    collections::{HashMap, HashSet},
    ffi::c_void,
    sync::{
        Arc, OnceLock,
        atomic::{AtomicBool, Ordering::Relaxed},
    },
};

const ENV: &str = "PLAY_LAUNCH_INTERCEPTION_JOBS";

/// What started the job. Read by play_launch's `interception::jobs::Trigger`.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Trigger {
    Message = 1,
    Timer = 2,
    Request = 3,
    Response = 4,
}

/// The most stretches on the CPU an event can say; it reads as "this many or
/// more". Read by play_launch's `interception::cpu_gap`.
const MANY: u8 = 7;

/// The thread's counters at a boundary.
#[derive(Clone, Copy)]
struct Reading {
    mono_ns: u64,
    cpu_ns: u64,
    /// Times the thread left the CPU by itself.
    gave_up: i64,
    /// Times it was preempted.
    preempted: i64,
}

/// The CPU time from one reading of this thread to a later one, and 0, or in
/// how many stretches it ran when it left the CPU in between ([`MANY`] at
/// most): then the time may be too low (#471). `now` reads the counters again,
/// only when the clocks differ: a reading takes them before its clocks, so a
/// switch between the two is in the time on the wall and not in its counters.
fn spent(from: &Reading, to: &Reading, now: impl FnOnce() -> (i64, i64)) -> (u64, u8) {
    let cpu = to.cpu_ns.saturating_sub(from.cpu_ns);
    let wall = to.mono_ns.saturating_sub(from.mono_ns);
    let since = |(own, preempted): (i64, i64)| (own - from.gave_up) + (preempted - from.preempted);
    let mut left = since((to.gave_up, to.preempted));
    if left == 0 && wall > cpu {
        left = since(now());
    }
    if left == 0 {
        (cpu.max(wall), 0)
    } else {
        (cpu, (left + 1).clamp(2, MANY.into()) as u8)
    }
}

/// Times this thread left the CPU: by itself, and preempted.
fn switches() -> (i64, i64) {
    // SAFETY: getrusage fills the struct it is given.
    let used = unsafe {
        let mut u: libc::rusage = std::mem::zeroed();
        libc::getrusage(libc::RUSAGE_THREAD, &mut u);
        u
    };
    (used.ru_nvcsw as i64, used.ru_nivcsw as i64)
}

impl Reading {
    fn now() -> Self {
        let (gave_up, preempted) = switches();
        Self {
            mono_ns: monotonic_ns(),
            cpu_ns: thread_cpu_ns(),
            gave_up,
            preempted,
        }
    }
}

/// A callback that has started.
#[derive(Clone, Copy)]
struct Open {
    trigger: Trigger,
    id: u64,
    start: Reading,
    /// A timer's: how long after its nominal instant it started.
    late_ns: Option<u64>,
    /// The thread's CPU time from the start of the wait before it to its own
    /// start: the executor's work that no callback's own time holds (#280). 0
    /// when it followed another callback without a wait.
    between_ns: u64,
    /// In how many stretches `between_ns` was spent, as [`spent`] says.
    between_stretches: u8,
    /// Of `between_ns`, the part after the wait returned: picking the
    /// callback and taking (play_launch #234). The rest, from the entry of
    /// `rcl_wait` to its return, is the tail of the job before the wait.
    pick_ns: u64,
}

type Sink = Arc<Mutex<Producer<InterceptionEvent>>>;

static SINK: OnceLock<Sink> = OnceLock::new();
/// Several threads waited on one wait set.
static SHARED: AtomicBool = AtomicBool::new(false);
/// Which thread waits on which wait set.
static WAITERS: Mutex<Option<HashMap<usize, u32>>> = Mutex::new(None);
/// The subscriptions, clients and services some wait set has held: the
/// handles an executor takes. A take on any other handle is a poll. Takes
/// only read it, and readers do not block one another; a wait writes it
/// only when its wait set holds something new (`LAST_WAITED`).
static WAITED: RwLock<Option<HashSet<usize>>> = RwLock::new(None);

thread_local! {
    static OPEN: RefCell<Option<Open>> = const { RefCell::new(None) };
    /// rcl implements one take by calling another through the hooked symbol.
    static INSIDE: Cell<bool> = const { Cell::new(false) };
    static LAST_WAIT_SET: Cell<usize> = const { Cell::new(0) };
    /// The thread's counters when it last went to wait, until a callback starts.
    static WAITED_FROM: Cell<Option<Reading>> = const { Cell::new(None) };
    /// The thread's counters when its last wait returned (#234).
    static WAIT_RETURNED: Cell<Option<Reading>> = const { Cell::new(None) };
    /// A fingerprint of the handles this thread's last wait set held, so a
    /// wait whose set is unchanged takes no lock.
    static LAST_WAITED: Cell<(usize, u64)> = const { Cell::new((0, 0)) };
}

/// Called once, when the process's ring opens.
pub(crate) fn enable(sink: &Sink) {
    if std::env::var_os(ENV).is_some() {
        let _ = SINK.set(sink.clone());
    }
}

/// Run `call`, the rcl call that comes right before a callback. The job it
/// opens is dropped when the call fails: no callback follows.
pub(crate) fn before_callback(trigger: Trigger, id: usize, call: impl FnOnce() -> i32) -> i32 {
    before(trigger, id, || None, call)
}

/// [`before_callback`] for a timer; `late` reads how late its tick is
/// (play_launch #185), and is asked only when callbacks are recorded.
pub(crate) fn before_timer(
    id: usize,
    late: impl FnOnce() -> Option<u64>,
    call: impl FnOnce() -> i32,
) -> i32 {
    before(Trigger::Timer, id, late, call)
}

fn before(
    trigger: Trigger,
    id: usize,
    late: impl FnOnce() -> Option<u64>,
    call: impl FnOnce() -> i32,
) -> i32 {
    let Some(sink) = SINK.get() else {
        return call();
    };
    if trigger != Trigger::Timer && !waited_on(id) {
        // A poll inside whatever runs: not a callback of its own.
        return call();
    }
    if INSIDE.with(|i| i.replace(true)) {
        return call();
    }
    let now = Reading::now();
    close(sink, &now);
    let waited_from = WAITED_FROM.with(|w| w.take());
    let returned = WAIT_RETURNED.with(|w| w.take());
    let pick_ns = waited_from
        .and(returned)
        .map_or(0, |r| spent(&r, &now, switches).0);
    let (between_ns, between_stretches) = waited_from.map_or((0, 0), |w| {
        let (cpu, stretches) = spent(&w, &now, switches);
        match returned {
            // It slept, so up to the wait's return it is as the clock says.
            Some(r) if stretches > 0 => (r.cpu_ns.saturating_sub(w.cpu_ns) + pick_ns, stretches),
            _ => (cpu, stretches),
        }
    });
    let open = Open {
        between_ns,
        between_stretches,
        pick_ns,
        trigger,
        id: id as u64,
        start: now,
        late_ns: late(),
    };
    OPEN.with(|o| *o.borrow_mut() = Some(open));
    let ret = call();
    if ret != 0 {
        OPEN.with(|o| *o.borrow_mut() = None);
        WAITED_FROM.with(|w| w.set(waited_from));
        WAIT_RETURNED.with(|w| w.set(returned));
    }
    INSIDE.with(|i| i.set(false));
    ret
}

fn waited_on(id: usize) -> bool {
    WAITED.read().as_ref().is_some_and(|w| w.contains(&id))
}

/// The executor is about to wait on `wait_set`: whatever ran has ended.
///
/// # Safety
///
/// `wait_set` is null or the `rcl_wait_set_t *` rcl_wait was called with.
pub(crate) unsafe fn before_wait(wait_set: *const c_void) {
    let Some(sink) = SINK.get() else {
        return;
    };
    record_waited(wait_set);
    let wait_set = wait_set as usize;
    if LAST_WAIT_SET.with(|l| l.replace(wait_set)) != wait_set {
        let me = tid();
        let other = WAITERS
            .lock()
            .get_or_insert_default()
            .insert(wait_set, me)
            .is_some_and(|t| t != me);
        if other {
            SHARED.store(true, Relaxed);
        }
    }
    let ran = OPEN.with(|o| o.borrow().is_some());
    let now = Reading::now();
    if ran {
        close(sink, &now);
    }
    // A callback's start takes the last wait's; one still here ended with none.
    if let Some(from) = WAITED_FROM.with(|w| w.replace(Some(now)))
        && !ran
    {
        let event = empty_wake(now.cpu_ns.saturating_sub(from.cpu_ns));
        crate::drop_counter::push_or_count(&mut sink.lock(), &event);
    }
}

/// The executor's wait returned: what follows until the callback starts is
/// the callback's (#234).
pub(crate) fn after_wait() {
    if SINK.get().is_some() {
        WAIT_RETURNED.with(|w| w.set(Some(Reading::now())));
    }
}

/// Adds the handles `wait_set` holds to [`WAITED`], unless this thread's
/// last wait set held the same ones. rclcpp refills its wait set before every
/// wait, nearly always with the same handles, so the write lock is taken
/// when an entity is added, not once per wait.
///
/// # Safety
///
/// `wait_set` is null or an `rcl_wait_set_t *`.
unsafe fn record_waited(wait_set: *const c_void) {
    let (mut count, mut print) = (0usize, 0u64);
    // SAFETY: as the caller promises.
    unsafe {
        crate::spin::waited_handles(wait_set, |id| {
            count += 1;
            print = print.rotate_left(7) ^ id as u64;
        })
    };
    if LAST_WAITED.with(|l| l.replace((count, print))) == (count, print) {
        return;
    }
    let mut guard = WAITED.write();
    let waited = guard.get_or_insert_default();
    // SAFETY: as the caller promises.
    unsafe { crate::spin::waited_handles(wait_set, |id| _ = waited.insert(id)) };
}

fn close(sink: &Sink, now: &Reading) {
    let Some(open) = OPEN.with(|o| o.borrow_mut().take()) else {
        return;
    };
    let event = job_event(&open, now, SHARED.load(Relaxed));
    crate::drop_counter::push_or_count(&mut sink.lock(), &event);
}

fn empty_wake(cpu_ns: u64) -> InterceptionEvent {
    InterceptionEvent {
        kind: EventKind::EmptyWake,
        _pad: [0; 3],
        topic_hash: 0,
        stamp_sec: 0,
        stamp_nanosec: 0,
        handle: 0,
        monotonic_ns: monotonic_ns(),
        cpu_ns,
        tid: tid(),
        payload_bytes: 0,
        recv_ns: 0,
    }
}

fn job_event(open: &Open, end: &Reading, shared: bool) -> InterceptionEvent {
    let start = &open.start;
    let (cpu_ns, stretches) = spent(start, end, switches);
    let count = |a: i64, b: i64| (b - a).clamp(0, i32::MAX as i64);
    InterceptionEvent {
        kind: EventKind::JobEnd,
        _pad: [
            open.trigger as u8,
            shared as u8 | stretches << 1 | open.between_stretches << 4,
            open.late_ns.is_some() as u8,
        ],
        topic_hash: end.mono_ns.saturating_sub(start.mono_ns),
        // Low 16 bits: times the thread gave up the CPU; high 16 bits: the
        // pick, in units of 100 ns (#234). Both saturate.
        stamp_sec: (count(start.gave_up, end.gave_up).min(0xFFFF) as u32
            | (open.pick_ns.div_ceil(100).min(0xFFFF) as u32) << 16) as i32,
        stamp_nanosec: u32::try_from(open.between_ns).unwrap_or(u32::MAX),
        handle: open.id,
        monotonic_ns: end.mono_ns,
        cpu_ns,
        tid: tid(),
        // Microseconds, rounded up: 32 bits of nanoseconds end at 4.3 s.
        payload_bytes: u32::try_from(open.late_ns.unwrap_or(0).div_ceil(1000)).unwrap_or(u32::MAX),
        recv_ns: 0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::spin::WaitSet;
    use std::time::Duration;

    /// A handle as rcl lays it out: `struct { impl *; }`.
    #[repr(C)]
    struct Handle(usize);

    fn wait_set(subscriptions: &[*const c_void]) -> WaitSet {
        WaitSet {
            subscriptions: subscriptions.as_ptr(),
            size_of_subscriptions: subscriptions.len(),
            guard_conditions: std::ptr::null(),
            size_of_guard_conditions: 0,
            timers: std::ptr::null(),
            size_of_timers: 0,
            clients: std::ptr::null(),
            size_of_clients: 0,
            services: std::ptr::null(),
            size_of_services: 0,
        }
    }

    /// Autoware's timers poll their inputs (`take_data()`) and then
    /// publish. The poll's take is on a subscription no executor waits on,
    /// so it is not a boundary: the timer's job spans the work after it.
    /// A take the executor makes, on a subscription it waited on, still is.
    #[test]
    fn a_poll_inside_a_timer_callback_keeps_the_timer_job_open() {
        let (fd, _event_fd) = spsc_shm::create::<InterceptionEvent>(64).unwrap();
        // SAFETY: one producer and one consumer of a ring just made.
        let (mut ring, producer) = unsafe {
            (
                spsc_shm::Consumer::<InterceptionEvent>::from_raw_fd(fd).unwrap(),
                Producer::<InterceptionEvent>::from_raw_fd(fd).unwrap(),
            )
        };
        assert!(SINK.set(Arc::new(Mutex::new(producer))).is_ok());
        let executor_sub = Handle(0xA1);
        let polled_sub = Handle(0xB2);
        let subscriptions = [&executor_sub as *const Handle as *const c_void];
        let ws = wait_set(&subscriptions);
        let ws = &ws as *const WaitSet as *const c_void;
        let timer = 0xC3;

        let burn = |ns| {
            let before = thread_cpu_ns();
            while thread_cpu_ns() < before + ns {}
        };
        // SAFETY: `ws` is laid out as rcl's wait set.
        unsafe { before_wait(ws) };
        // #234: 1 ms inside the wait, then 0.5 ms picking after it returns.
        burn(1_000_000);
        after_wait();
        burn(500_000);
        before_callback(Trigger::Timer, timer, || 0);
        std::thread::sleep(Duration::from_millis(2));
        // The poll, which finds no message: the old hook also dropped the
        // job here, so nothing after it was anyone's.
        before_callback(Trigger::Message, polled_sub.0, || 1);
        before_callback(Trigger::Message, polled_sub.0, || 0);
        std::thread::sleep(Duration::from_millis(20));
        // The publish, then the executor's next take without waiting again:
        // a callback of its own.
        before_callback(Trigger::Message, executor_sub.0, || 0);
        // SAFETY: as above.
        unsafe { before_wait(ws) };
        // It wakes up for nothing, then for a message whose take fails, and
        // waits again after each; the wait it is in at the end is not over.
        let before = thread_cpu_ns();
        while thread_cpu_ns() < before + 1_000_000 {}
        // SAFETY: as above.
        unsafe { before_wait(ws) };
        before_callback(Trigger::Message, executor_sub.0, || 1);
        // SAFETY: as above.
        unsafe { before_wait(ws) };

        let all: Vec<_> = std::iter::from_fn(|| ring.pop()).collect();
        let empty: Vec<_> = all
            .iter()
            .filter(|e| e.kind == EventKind::EmptyWake)
            .collect();
        assert_eq!(empty.len(), 2, "{empty:?}");
        assert!(empty[0].cpu_ns >= 1_000_000, "{empty:?}");
        let jobs: Vec<_> = all.iter().filter(|e| e.kind == EventKind::JobEnd).collect();
        assert_eq!(jobs.len(), 2, "{jobs:?}");
        let (timer_job, message_job) = (&jobs[0], &jobs[1]);
        assert_eq!(timer_job._pad[0], Trigger::Timer as u8);
        assert_eq!(timer_job.handle, timer as u64);
        assert!(
            timer_job.topic_hash >= 22_000_000,
            "the timer's job ends at its first poll: {timer_job:?}"
        );
        assert_eq!(message_job._pad[0], Trigger::Message as u8);
        // #280: the timer's callback came after a wait, so the CPU time since
        // that wait started is with it. The message's followed it without one.
        assert!(timer_job.stamp_nanosec >= 1_500_000, "{timer_job:?}");
        // #234: of that, the part after the wait returned, in 100 ns units.
        let pick_ns = (timer_job.stamp_sec as u32 >> 16) as u64 * 100;
        assert!(
            (500_000..1_000_000).contains(&pick_ns),
            "the pick is what followed the return: {pick_ns}"
        );
        assert_eq!(message_job.stamp_sec as u32 >> 16, 0, "{message_job:?}");
        assert_eq!(message_job.stamp_nanosec, 0, "{message_job:?}");
        assert_eq!(message_job.handle, executor_sub.0 as u64);
    }

    fn timer(start: Reading, late_ns: Option<u64>) -> Open {
        Open {
            between_ns: 0,
            between_stretches: 0,
            pick_ns: 0,
            trigger: Trigger::Timer,
            id: 7,
            start,
            late_ns,
        }
    }

    /// What a callback's three boundaries cost: `cargo test --release job_hook_cost --
    /// --ignored --nocapture`.
    #[test]
    #[ignore]
    fn job_hook_cost() {
        const N: u32 = 200_000;
        let per = |f: &dyn Fn()| {
            let t = std::time::Instant::now();
            (0..N).for_each(|_| f());
            t.elapsed().as_nanos() as f64 / f64::from(N)
        };
        println!(
            "counters {:.0} ns, a reading {:.0} ns, the thread's clock {:.0} ns",
            per(&|| _ = std::hint::black_box(switches())),
            per(&|| _ = std::hint::black_box(Reading::now().mono_ns)),
            per(&|| _ = std::hint::black_box(thread_cpu_ns()))
        );
    }

    /// #234: a pick longer than 16 bits of 100 ns saturates; it never wraps
    /// to a small number, and the count of times the thread gave up the CPU
    /// keeps its own bits.
    #[test]
    fn a_long_pick_saturates() {
        let now = Reading::now();
        let mut open = timer(now, None);
        open.pick_ns = 1_000_000_000;
        let e = job_event(&open, &now, false);
        assert_eq!(e.stamp_sec as u32 >> 16, 0xFFFF);
        assert_eq!(e.stamp_sec as u32 & 0xFFFF, 0);
        open.pick_ns = 6_553_400;
        assert_eq!(job_event(&open, &now, false).stamp_sec as u32 >> 16, 0xFFFE);
    }

    /// #471: the clock of a thread that never left the CPU showed 200 us for
    /// 409 us of work. A stretch with a switch in it cannot be corrected and
    /// says so.
    #[test]
    fn a_stretch_on_the_cpu_costs_no_less_than_the_time_on_the_wall() {
        let start = Reading {
            mono_ns: 1_000_000,
            cpu_ns: 5_000,
            gave_up: 3,
            preempted: 1,
        };
        let end = |gave_up, preempted| Reading {
            mono_ns: 1_409_000,
            cpu_ns: 205_000,
            gave_up,
            preempted,
        };
        let same = || (3, 1);
        assert_eq!(spent(&start, &end(3, 1), same), (409_000, 0));
        assert_eq!(spent(&start, &end(3, 2), same), (200_000, 2));
        assert_eq!(spent(&start, &end(5, 2), same), (200_000, 4));
        assert_eq!(spent(&start, &end(90, 1), same), (200_000, MANY));
        // Preempted after the counters were read and before the clocks were.
        assert_eq!(spent(&start, &end(3, 1), || (3, 2)), (200_000, 2));
        let mut open = timer(start, None);
        open.between_stretches = 3;
        let e = job_event(&open, &end(3, 2), true);
        assert_eq!((e.cpu_ns, e._pad[1]), (200_000, 0b011_010_1));
    }

    #[test]
    fn a_ticks_lateness_is_told_from_an_unknown_one() {
        let now = Reading::now();
        let sent = |late| {
            let e = job_event(&timer(now, late), &now, false);
            (e._pad[2], e.payload_bytes)
        };
        assert_eq!(sent(Some(30_000_001)), (1, 30_001));
        assert_eq!(sent(Some(0)), (1, 0));
        assert_eq!(sent(None), (0, 0));
        assert_eq!(sent(Some(u64::MAX)), (1, u32::MAX));
    }

    #[test]
    fn a_sleep_is_the_threads_own_and_costs_no_cpu_time() {
        let start = Reading::now();
        std::thread::sleep(std::time::Duration::from_millis(20));
        let slept = job_event(&timer(start, None), &Reading::now(), false);
        assert!(slept.stamp_sec >= 1, "{slept:?}");
        assert!(slept.topic_hash >= 20_000_000 && slept.cpu_ns < 5_000_000);

        let start = Reading::now();
        while Reading::now().cpu_ns < start.cpu_ns + 20_000_000 {}
        let burnt = job_event(&timer(start, None), &Reading::now(), false);
        assert_eq!(burnt.stamp_sec, 0, "{burnt:?}");
        assert!((20_000_000..25_000_000).contains(&burnt.cpu_ns));
    }
}
