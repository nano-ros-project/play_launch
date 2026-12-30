//! Which part of the run a span of time fell in (#174): startup, steady
//! state, a change of the ROS graph, or shutdown. The middleware holds its
//! locks for milliseconds while nodes appear and leave and for microseconds
//! between, so one maximum over a run is a startup figure and says nothing
//! of the steady state.
//!
//! - **Startup** ends when every member is up (`HealthSummary::
//!   startup_complete`) and the ROS graph has not changed for [`QUIET`]. A
//!   plain node is "up" when its process runs, before it has a ROS node and
//!   before the others have found it, so the first alone would end startup
//!   while the nodes are still being made.
//! - **A graph change** is within [`MARGIN`] of an event of rmw's graph guard
//!   condition: matching runs on both sides of it. It fires for an ENDPOINT
//!   too, not only for a node. That matters: play_launch itself asks the
//!   nodes once whether the contract's QoS took effect (`up.rs`,
//!   `qos-override`), and the service clients it makes for that had Fast DDS
//!   hold a lock for 1.2 ms with no node joining, which a poll of the node
//!   names filed as steady. A participant with no endpoint is not seen. One that
//!   dies without leaving is seen when its lease runs out, which is when the
//!   nodes drop it too.
//!
//!   The event is play_launch's own; a node can discover the same change more
//!   than a second later. `locks.rs` counts a hold where the rmw records such
//!   a change as a graph change whenever it falls (#473), and flags one it
//!   could not name in time (`steady_suspects`).
//! - **Shutdown** begins when play_launch starts stopping its nodes. It
//!   stops reading them then, so this holds the last reading at most; it is
//!   there to keep that reading out of the steady state.
//!
//! A span touching two phases is given to the disturbed one, never to the
//! steady state: a short hold filed under a graph change only loosens that
//! figure, while a teardown hold filed under steady state would falsify it.

use crate::member_actor::MemberHandle;
use serde::Serialize;
use std::{
    sync::{Arc, Mutex},
    time::Duration,
};

pub(super) const POLL: Duration = Duration::from_millis(250);
const MARGIN: Duration = Duration::from_secs(1);
pub(super) const QUIET: Duration = Duration::from_secs(5);
const NEVER: Duration = Duration::from_secs(10 * 365 * 86_400);
/// A span is judged this long after it ended, when any graph change near it
/// has been heard of.
pub const SETTLED_AFTER: Duration = Duration::from_secs(3);

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Phase {
    Startup,
    Steady,
    GraphChange,
    Shutdown,
}

impl Phase {
    pub const ALL: [Phase; 4] = [
        Phase::Startup,
        Phase::Steady,
        Phase::GraphChange,
        Phase::Shutdown,
    ];
}

/// Times are `CLOCK_MONOTONIC` ns, the clock the children's events carry.
#[derive(Debug, Default)]
struct Marks {
    startup_done: Option<u64>,
    shutdown: Option<u64>,
    /// Spans of graph change, in order and apart.
    changes: Vec<(u64, u64)>,
}

#[derive(Debug, Default)]
pub struct Phases(Mutex<Marks>);

impl Phases {
    pub fn new() -> Arc<Self> {
        Arc::new(Self::default())
    }

    fn marks(&self) -> std::sync::MutexGuard<'_, Marks> {
        self.0.lock().unwrap_or_else(|e| e.into_inner())
    }

    pub fn startup_completed(&self, at_ns: u64) {
        let mut m = self.marks();
        if m.startup_done.is_none() {
            m.startup_done = Some(at_ns);
            tracing::debug!("lock holds: startup ended, steady state from {at_ns} ns");
        }
    }

    pub fn shutdown_began(&self, at_ns: u64) {
        self.marks().shutdown.get_or_insert(at_ns);
    }

    pub fn graph_changed(&self, at_ns: u64) {
        let margin = MARGIN.as_nanos() as u64;
        let (from, to) = (at_ns.saturating_sub(margin), at_ns + margin);
        let mut m = self.marks();
        match m.changes.last_mut() {
            Some(last) if from <= last.1 => last.1 = last.1.max(to),
            _ => m.changes.push((from, to)),
        }
    }

    /// The phase of a span of time.
    pub fn of(&self, from_ns: u64, to_ns: u64) -> Phase {
        let m = self.marks();
        if m.shutdown.is_some_and(|s| to_ns > s) {
            return Phase::Shutdown;
        }
        if m.startup_done.is_none_or(|s| from_ns < s) {
            return Phase::Startup;
        }
        let near = m
            .changes
            .iter()
            .rev()
            .take_while(|c| c.1 >= from_ns)
            .any(|c| c.0 <= to_ns);
        if near {
            Phase::GraphChange
        } else {
            Phase::Steady
        }
    }

    pub fn startup_is_done(&self) -> bool {
        self.marks().startup_done.is_some()
    }

    /// End startup once the members have been up, and the graph unchanged,
    /// for [`QUIET`]. `up_since`: when the members were first all up.
    fn end_startup_if_quiet(&self, up_since: u64, now_ns: u64) {
        let margin = MARGIN.as_nanos() as u64;
        let last_change = self.marks().changes.last().map_or(0, |c| c.1 - margin);
        // Dated to when the quiet began, not when it was found: what ran in
        // between was steady.
        let quiet_since = up_since.max(last_change);
        if now_ns.saturating_sub(quiet_since) >= QUIET.as_nanos() as u64 {
            self.startup_completed(quiet_since);
        }
    }

    /// Graph changes after startup, near ones counted as one. The change
    /// startup ended on is startup's and not counted, though a span within
    /// [`MARGIN`] after it is [`Phase::GraphChange`] (the disturbed phase):
    /// so holds can be filed under a graph change with this at 0 (#627).
    pub fn graph_changes(&self) -> usize {
        let m = self.marks();
        let Some(done) = m.startup_done else { return 0 };
        let margin = MARGIN.as_nanos() as u64;
        // A change at or before the end of startup is startup's own: that
        // end is dated to the last one.
        m.changes
            .iter()
            .filter(|c| c.1 - margin > done && m.shutdown.is_none_or(|s| c.0 < s))
            .count()
    }
}

/// Hears of the graph's changes and polls the members until startup ends.
/// With no ROS node to hear them, startup never ends and nothing is called
/// steady. It keeps no reference to the node (`util::teardown`).
pub async fn watch(
    phases: Arc<Phases>,
    members: Arc<MemberHandle>,
    mut shutdown: tokio::sync::watch::Receiver<bool>,
) {
    let now = crate::runtime_enforcement::monotonic_now_ns;
    let Some(node) = members.ros_node() else {
        tracing::warn!(
            "interception.locks: play_launch has no ROS node, so it cannot tell steady state \
             from a graph change; every lock hold is reported as startup"
        );
        return;
    };
    let heard = phases.clone();
    // Called on each event. The period is only a fallback of rclrs's that
    // calls it with no event, so it is made longer than a run. The listener
    // ends when this promise is dropped, so it is held until shutdown.
    let listening = node.notify_on_graph_change_with_period(NEVER, move || {
        let at = now();
        heard.graph_changed(at);
        if heard.startup_is_done() {
            tracing::debug!("lock holds: a graph change after startup at {at} ns");
        }
        crate::util::teardown::shutting_down()
    });
    drop(node);
    let mut up_since = None;
    while !*shutdown.borrow() {
        if !phases.startup_is_done() {
            if members.get_health_summary().await.startup_complete() {
                phases.end_startup_if_quiet(*up_since.get_or_insert_with(now), now());
            } else {
                up_since = None;
            }
        }
        tokio::select! {
            _ = tokio::time::sleep(POLL), if !phases.startup_is_done() => {}
            changed = shutdown.changed() => {
                if changed.is_err() {
                    break;
                }
            }
        }
    }
    drop(listening);
}

#[cfg(test)]
mod tests {
    use super::*;

    const S: u64 = 1_000_000_000;

    #[test]
    fn a_span_across_a_boundary_is_never_steady() {
        let p = Phases::default();
        assert_eq!(p.of(0, S), Phase::Startup, "startup not complete yet");
        p.startup_completed(10 * S);
        assert_eq!(p.of(9 * S, 10 * S), Phase::Startup);
        assert_eq!(p.of(10 * S - 1, 11 * S), Phase::Startup, "began before");
        assert_eq!(p.of(10 * S, 11 * S), Phase::Steady, "began at the boundary");

        // A change at 20 s covers 19 s to 21 s.
        p.graph_changed(20 * S);
        assert_eq!(p.of(18 * S - 1, 19 * S - 1), Phase::Steady);
        assert_eq!(p.of(18 * S, 19 * S), Phase::GraphChange);
        assert_eq!(p.of(21 * S, 22 * S), Phase::GraphChange);
        assert_eq!(p.of(21 * S + 1, 22 * S), Phase::Steady);
        // One soon after is the same change; a later one is another, and an
        // earlier span still finds the first.
        p.graph_changed(21 * S);
        assert_eq!(p.graph_changes(), 1);
        p.graph_changed(40 * S);
        assert_eq!(p.graph_changes(), 2);
        assert_eq!(p.of(20 * S, 21 * S), Phase::GraphChange);
        assert_eq!(p.of(30 * S, 31 * S), Phase::Steady);

        p.shutdown_began(60 * S);
        assert_eq!(p.of(59 * S, 60 * S), Phase::Steady);
        assert_eq!(p.of(59 * S, 60 * S + 1), Phase::Shutdown);
    }

    /// Every member up is not enough: nodes appear after their processes.
    #[test]
    fn startup_ends_when_the_graph_has_been_quiet() {
        let p = Phases::default();
        p.end_startup_if_quiet(S, 5 * S);
        assert!(!p.startup_is_done(), "up for 4 s");
        p.graph_changed(5 * S);
        p.end_startup_if_quiet(S, 9 * S);
        assert!(!p.startup_is_done(), "the graph changed 4 s ago");
        p.end_startup_if_quiet(S, 10 * S);
        assert!(p.startup_is_done());
        // Dated to when the quiet began, the last change at 5 s: what ran
        // after it is not startup, and near it is the change's.
        assert_eq!(p.of(4 * S, 5 * S - 1), Phase::Startup);
        assert_eq!(p.of(5 * S + S / 2, 5 * S + S / 2), Phase::GraphChange);
        assert_eq!(p.of(9 * S, 10 * S), Phase::Steady);
        assert_eq!(p.of(10 * S, 11 * S), Phase::Steady);
        assert_eq!(p.graph_changes(), 0, "the change startup ended on");
        p.graph_changed(20 * S);
        assert_eq!(p.graph_changes(), 1);
    }
}
