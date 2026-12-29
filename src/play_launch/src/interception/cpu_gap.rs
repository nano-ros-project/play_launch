//! How much more CPU time a callback may have taken than its thread's clock
//! says (play_launch #471).
//!
//! Under PREEMPT_RT a soft interrupt can be preempted: one that `ktimers` runs,
//! or one that any thread runs itself when it enables them again, as it does
//! when it sends a UDP message. The kernel then books the preempting thread's
//! time as interrupt time and takes it off the clock of whoever runs next. It
//! books no more than the time since the last interrupt, and the clock stands
//! still until that is used up, so the time still owed is never more than a tick.
//! Hence each stretch a thread spends on the CPU can lose up to a tick, the
//! first one too: the debt may be from before it.

use super::InterceptionEvent;
use std::sync::OnceLock;

/// As the interceptor counts them (`play_launch_interception::jobs::MANY`):
/// this many stretches or more.
const MANY: u8 = 7;

/// What a stretch on the CPU can lose on this host.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CpuGap {
    /// The kernel's tick; `None` when it can stop on a CPU, so that nothing
    /// but the time on the wall limits the loss.
    pub tick_ns: Option<u64>,
}

/// `None` when this host's clock misses nothing: not PREEMPT_RT, or the
/// accounting is switched off (`tsc=noirqtime`).
pub fn of_host() -> Option<CpuGap> {
    static GAP: OnceLock<Option<CpuGap>> = OnceLock::new();
    *GAP.get_or_init(|| {
        let host = crate::execution::host_model::read(std::path::Path::new("/"));
        host.cpu_clock_misses_time().then(|| CpuGap {
            tick_ns: (!host.tick_can_stop()).then(tick_ns).flatten(),
        })
    })
}

/// The kernel's coarse clock moves once a tick.
fn tick_ns() -> Option<u64> {
    let mut t = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: clock_getres fills the struct it is given.
    let ok = unsafe { libc::clock_getres(libc::CLOCK_MONOTONIC_COARSE, &mut t) } == 0;
    (ok && t.tv_sec == 0 && t.tv_nsec > 0).then_some(t.tv_nsec as u64)
}

impl CpuGap {
    /// What the callback of a `JobEnd` event may have taken beyond its CPU time
    /// and the executor's work before it. `u64::MAX`: no limit is known.
    pub fn shortfall(&self, e: &InterceptionEvent) -> u64 {
        let (callback, before) = (e._pad[1] >> 1 & MANY, e._pad[1] >> 4 & MANY);
        let ticks = |n: u8| match (n, self.tick_ns) {
            (0, _) => 0,
            (MANY, _) | (_, None) => u64::MAX,
            (n, Some(t)) => u64::from(n) * t,
        };
        // A callback took no more than its time on the wall. In the work before
        // it the thread also slept, so there the wall says nothing.
        let wall = e.topic_hash.saturating_sub(e.cpu_ns);
        ticks(callback).min(wall).saturating_add(ticks(before))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::interception::EventKind;

    fn event(callback: u8, before: u8) -> InterceptionEvent {
        InterceptionEvent {
            kind: EventKind::JobEnd,
            _pad: [2, 1 | callback << 1 | before << 4, 0],
            topic_hash: 9_000_000,
            stamp_sec: 0,
            stamp_nanosec: 0,
            handle: 1,
            monotonic_ns: 0,
            cpu_ns: 4_000_000,
            tid: 1,
            payload_bytes: 0,
            recv_ns: 0,
        }
    }

    #[test]
    fn each_stretch_on_the_cpu_can_lose_a_tick() {
        let gap = CpuGap {
            tick_ns: Some(1_000_000),
        };
        let of = |c, b| gap.shortfall(&event(c, b));
        assert_eq!(of(0, 0), 0);
        assert_eq!(of(2, 0), 2_000_000);
        // Never past the wall: 9 ms, of which 4 are on the clock.
        assert_eq!((of(6, 0), of(MANY, 0)), (5_000_000, 5_000_000));
        // The thread slept before the callback: only the ticks limit that.
        assert_eq!((of(2, 3), of(0, MANY)), (5_000_000, u64::MAX));
        let stops = CpuGap { tick_ns: None };
        assert_eq!(stops.shortfall(&event(2, 0)), 5_000_000);
        assert_eq!(stops.shortfall(&event(0, 2)), u64::MAX);
    }

    #[test]
    fn the_tick_is_read() {
        let t = tick_ns().unwrap();
        assert!((500_000..=10_000_000).contains(&t), "{t}");
    }
}
