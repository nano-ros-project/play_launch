//! How the host's clock runs against the two times beside it (#680, #707).
//!
//! A response time is worked out in the host's clock, `CLOCK_MONOTONIC`: its
//! timers and the watchdogs of its nodes run by it. Two kinds of figure are in
//! another time, and are converted where they enter:
//!
//! - what a thread executes is in CPU time, and may take longer on the host's
//!   clock, by `measured.<target>.clock.cost_skew`;
//! - a contract's limits, links and arrival rates are in real time, which the
//!   host's clock can gain on or lose by `measured.<target>.clock.drift`.
//!
//! The host's own terms (latencies, interrupts, locks) are taken as CPU time:
//! what measures them reads the same counter, which nothing slews.
//!
//! A rate that is not stated is not charged, and `premises.rs` names it as
//! assumed.

use super::manifest_loader::ManifestIndex;
use ros_launch_manifest_types::{
    bound::{Bound, Quantity},
    duration::Duration,
    host_facts::{ClockError, Role, Term},
};
use ros_launch_rt_engine::Ns;

/// Nanoseconds in the second both rates are stated per.
const PER: u128 = 1_000_000_000;

/// The target's clock, as its platform file states it.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HostClock {
    /// The most it gains or loses in a second of real time, ns.
    pub drift: Option<Ns>,
    /// The most it gains or loses in a second of CPU time, ns.
    pub cost_skew: Option<Ns>,
}

fn scale(ns: Ns, by: u128, per: u128, round_up: bool) -> Ns {
    let n = u128::from(ns) * by;
    let q = if round_up { n.div_ceil(per) } else { n / per };
    Ns::try_from(q).unwrap_or(Ns::MAX)
}

impl HostClock {
    pub fn of(index: &ManifestIndex) -> Self {
        index
            .measured
            .as_ref()
            .zip(index.measured_target.as_ref())
            .and_then(|(m, t)| m.targets.get(t))
            .and_then(|t| t.clock.as_ref())
            .map_or(Self::default(), Self::stated)
    }

    fn stated(c: &ClockError) -> Self {
        // A rate of a whole second or more is refused where it is read.
        let rate = |t: &Option<Term>| {
            let ns = t.as_ref()?.bound(Role::Cost)?.as_nanos().max(0) as Ns;
            Some(ns.min(PER as Ns - 1))
        };
        Self {
            drift: rate(&c.drift),
            cost_skew: rate(&c.cost_skew),
        }
    }

    fn drift(&self) -> u128 {
        self.drift.unwrap_or(0).into()
    }

    fn skew(&self) -> u128 {
        self.cost_skew.unwrap_or(0).into()
    }

    /// The longest `ns` of CPU time takes on this clock.
    pub fn cpu(&self, ns: Ns) -> Ns {
        scale(ns, PER + self.skew(), PER, true)
    }

    /// The CPU time [`Self::cpu`] gave `ns` for.
    pub fn cpu_stated(&self, ns: Ns) -> Ns {
        scale(ns, PER, PER + self.skew(), false)
    }

    /// The longest `ns` of real time takes on this clock.
    pub fn longest(&self, ns: Ns) -> Ns {
        scale(ns, PER + self.drift(), PER, true)
    }

    /// The least `ns` of real time takes on this clock: what is left of a
    /// limit, and how close two events a contract spaces can come.
    pub fn least(&self, ns: Ns) -> Ns {
        scale(ns, PER - self.drift(), PER, false)
    }

    /// The least spacing of a host term's events: real time for a device's
    /// interrupts, CPU time for a measured window, so the faster of the two.
    pub fn spacing(&self, ns: Ns) -> Ns {
        scale(ns, PER - self.drift().max(self.skew()), PER, false)
    }

    /// A limit in real time, ms, on this clock.
    pub fn limit_ms(&self, ms: f64) -> f64 {
        ms * (1.0 - self.drift() as f64 / PER as f64)
    }

    /// [`Self::longest`] of a figure in ms.
    pub fn longest_ms(&self, ms: f64) -> f64 {
        ms * (1.0 + self.drift() as f64 / PER as f64)
    }

    /// The most often something at `hz` in real time comes on this clock.
    pub fn most_hz(&self, hz: f64) -> f64 {
        hz / (1.0 - self.drift() as f64 / PER as f64)
    }

    /// The least often.
    pub fn least_hz(&self, hz: f64) -> f64 {
        hz / (1.0 + self.drift() as f64 / PER as f64)
    }

    /// A stated duration, as `by` converts it.
    pub(crate) fn duration(d: &mut Duration, by: impl Fn(Ns) -> Ns) {
        *d = Duration::from_nanos(i64::try_from(by(d.as_nanos().max(0) as Ns)).unwrap_or(i64::MAX));
    }

    pub(crate) fn bound(b: &mut Option<Bound>, by: impl Fn(Ns) -> Ns) {
        if let Some(Bound {
            value: Quantity::Duration(d),
            ..
        }) = b
        {
            Self::duration(d, by);
        }
    }

    /// `ms` of real time as this clock has it, in words; empty where no drift
    /// is stated.
    pub fn said(&self, ms: f64) -> String {
        match self.drift {
            Some(d) if d > 0 => {
                format!(" ({:.2} ms on the host's clock)", self.limit_ms(ms))
            }
            _ => String::new(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Each conversion errs on the long side for a time taken and on the
    /// short side for a limit, and an unstated rate changes nothing.
    #[test]
    fn each_conversion_rounds_to_the_safe_side() {
        let c = HostClock {
            drift: Some(50_000),
            cost_skew: Some(100_000_000),
        };
        assert_eq!(c.cpu(1_000_000), 1_100_000);
        assert_eq!(c.cpu(1), 2);
        assert_eq!(c.longest(1_000_000), 1_000_050);
        assert_eq!(c.least(1_000_001), 999_950);
        assert_eq!(c.spacing(1_000_000), 900_000);
        for ns in [0, 1, 7, 999_999_937, u64::MAX / 4] {
            assert_eq!(c.cpu_stated(c.cpu(ns)), ns);
            let none = HostClock::default();
            assert_eq!(
                [
                    none.cpu(ns),
                    none.longest(ns),
                    none.least(ns),
                    none.spacing(ns)
                ],
                [ns; 4]
            );
        }
    }
}
