//! A subscriber's arrival curve at run time (ros-contract v0.3.78, register
//! K58, #168; contract-semantics 4.3 and dynamic.md as ruled in bfa7ca4).
//!
//! An arrival is `recv`: the sample's delivery at the endpoint, after
//! transport and before the subscription's queue. A subscriber draining its
//! own queue in a burst is latency, never a breach, so takes are never the
//! arrivals. Where the middleware reports it, the take's
//! `rmw_message_info_t.received_timestamp` is the arrival ([`recv_mono_ns`]).
//! Where it does not, [`Fallback`] bounds the arrivals from the publishes and
//! the link's delivery range.
//!
//! [`Judge`] is K58's verdict, online, for one subscription: with the
//! target's `discovery.allowance`, the curve is judged on the arrivals at or
//! after `A` = creation + allowance, provided every arrival before `A` was
//! taken before `A`; otherwise (and with no allowance) from creation, a
//! breach before `A` decided at `A`. It agrees with ros-contract's
//! `check::conformance::arrival_curve_verdict` on every k58 case
//! (`rlm_trace_conformance`), which plays each through the engine.

use super::timing::{ArrivalCurve, ArrivalMonitor, ArrivalViolation};

/// A take's `received_timestamp` on this process's monotonic clock, ns.
/// Fast DDS stamps reception with the realtime clock, others may use the
/// monotonic one: the reading is taken as whichever clock puts it nearer
/// the take, which it precedes by a transport-and-queue time either way.
/// `None` for 0 (not reported) or a reading after the take.
pub fn recv_mono_ns(recv_ns: i64, take_mono_ns: u64, realtime_offset_ns: i128) -> Option<u64> {
    if recv_ns <= 0 {
        return None;
    }
    let recv = i128::from(recv_ns);
    let take = i128::from(take_mono_ns);
    let as_realtime = recv - realtime_offset_ns;
    let mono = if (take - as_realtime).abs() < (take - recv).abs() {
        as_realtime
    } else {
        recv
    };
    (mono >= 0 && mono <= take).then_some(mono as u64)
}

/// K58 for one subscription, online.
#[derive(Debug, Clone)]
pub struct Judge {
    curve: ArrivalCurve,
    /// `A`, ns: creation + the allowance. `None`: judged from creation.
    allowance_end_ns: Option<u64>,
    from_creation: ArrivalMonitor,
    after: ArrivalMonitor,
    /// The first breach from creation while the allowance is undecided.
    pending: Option<(ArrivalViolation, u64)>,
    /// An arrival before `A` was taken at or after `A`: the startup backlog
    /// was not drained, so the curve is judged from creation.
    not_drained: bool,
}

impl Judge {
    pub fn new(curve: ArrivalCurve, allowance_end_ns: Option<u64>) -> Self {
        Self {
            curve,
            allowance_end_ns,
            from_creation: ArrivalMonitor::default(),
            after: ArrivalMonitor::default(),
            pending: None,
            not_drained: false,
        }
    }

    /// One arrival at `arrival_ns`, taken at `taken_ns`: the violations it
    /// decides, each with its breach instant.
    pub fn arrive(&mut self, arrival_ns: u64, taken_ns: u64) -> Vec<(ArrivalViolation, u64)> {
        let found = self.from_creation.arrive(arrival_ns, &self.curve);
        let Some(a) = self.allowance_end_ns else {
            return found.into_iter().map(|v| (v, arrival_ns)).collect();
        };
        if self.not_drained {
            return found.into_iter().map(|v| (v, arrival_ns)).collect();
        }
        if self.pending.is_none()
            && let Some(v) = found.into_iter().next()
        {
            self.pending = Some((v, arrival_ns));
        }
        if arrival_ns < a && taken_ns >= a {
            // The backlog was carried past `A`: from creation, the first
            // breach decided no sooner than `A`.
            self.not_drained = true;
            return self
                .pending
                .take()
                .map(|(v, at)| (v, at.max(a)))
                .into_iter()
                .collect();
        }
        if arrival_ns >= a {
            return self
                .after
                .arrive(arrival_ns, &self.curve)
                .into_iter()
                .map(|v| (v, arrival_ns))
                .collect();
        }
        Vec::new()
    }

    /// The run ended at `end_ns` before `A` with the curve from creation
    /// broken: whether the allowance applies is not known (unverified).
    pub fn undecided_at(&self, end_ns: u64) -> bool {
        self.allowance_end_ns.is_some_and(|a| end_ns < a) && self.pending.is_some()
    }
}

/// Where the middleware reports no `received_timestamp`: the arrivals are
/// bounded by the publishes and the link's delivery range `[dmin, dmax]`,
/// `J = dmax − dmin` (dmin 0 where unstated, which only widens `J`).
/// - violated only if the publishes this subscriber took breach the curve
///   loosened by `J` (`burst + rate·J`, `min_interarrival − J`): a publish
///   lost in transport has no arrival, so it never counts toward a breach;
/// - otherwise unverified, never holds: holding needs the curve tightened by
///   `J` over every publish since creation, which a subscription that
///   reports no reception does not give this monitor.
#[derive(Debug, Clone)]
pub struct Fallback {
    loose: Judge,
}

impl Fallback {
    pub fn new(curve: ArrivalCurve, j_ns: u64, allowance_end_ns: Option<u64>) -> Self {
        let j_s = j_ns as f64 / 1e9;
        let loose = ArrivalCurve {
            burst: curve
                .burst
                .map(|b| (f64::from(b) + curve.rate_hz.map_or(0.0, |r| r * j_s)).floor() as u32),
            min_interarrival_ns: curve.min_interarrival_ns.map(|m| m.saturating_sub(j_ns)),
            ..curve
        };
        Self {
            loose: Judge::new(loose, allowance_end_ns),
        }
    }

    /// A take of the sample published at `pub_ns`: the loosened curve over
    /// the publishes this subscriber took.
    pub fn taken(&mut self, pub_ns: u64, taken_ns: u64) -> Vec<(ArrivalViolation, u64)> {
        self.loose.arrive(pub_ns, taken_ns)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: u64 = 1_000_000;

    fn curve() -> ArrivalCurve {
        ArrivalCurve {
            rate_hz: Some(50.0),
            burst: Some(2),
            min_interarrival_ns: None,
        }
    }

    /// A take's reception in the realtime clock is moved onto the
    /// monotonic one; one already monotonic stays; 0 is no reading.
    #[test]
    fn a_reception_is_read_in_whichever_clock_puts_it_before_the_take() {
        let offset: i128 = 1_700_000_000 * 1_000_000_000;
        let take = 5_000 * MS;
        let rt = (take - 3 * MS) as i64 + offset as i64;
        assert_eq!(recv_mono_ns(rt, take, offset), Some(take - 3 * MS));
        assert_eq!(
            recv_mono_ns((take - MS) as i64, take, offset),
            Some(take - MS)
        );
        assert_eq!(recv_mono_ns(0, take, offset), None);
        assert_eq!(recv_mono_ns((take + MS) as i64, take, offset), None);
    }

    /// The fallback never calls a breach on publishes the subscriber did
    /// not take: six publishes 1 ms apart breach a curve of burst 2, but
    /// only the first and last were delivered and taken, so nothing is
    /// violated. The control: every one taken breaches the curve even
    /// loosened by J = 5 ms (burst 2 + 50 Hz · 5 ms = 2).
    #[test]
    fn a_burst_of_publishes_never_taken_is_not_a_breach() {
        let mut f = Fallback::new(curve(), 5 * MS, None);
        let mut found = f.taken(100 * MS, 101 * MS);
        found.extend(f.taken(105 * MS, 106 * MS));
        assert!(found.is_empty(), "{found:?}");
        let mut f = Fallback::new(curve(), 5 * MS, None);
        let found: Vec<_> = (0..6)
            .flat_map(|i| f.taken(100 * MS + i * MS, 110 * MS))
            .collect();
        assert!(!found.is_empty());
    }
}
