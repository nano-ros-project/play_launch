//! Samples a subscription's queue may have overwritten, at run time (#700).
//!
//! The run-time half of a route's queue premise: that no sample delivered
//! into a subscription's KEEP_LAST queue is overwritten before a job takes it
//! (#674 counts the backlog statically, ros-contract #260 is to certify it).
//!
//! The interceptor sees each publish and each take, not a sample arriving in
//! the queue, so occupancy is bounded rather than read:
//!
//! - A sample `p` from writer `w` is **missed** by subscription `S` when `S`
//!   takes a later sample from `w` without having taken `p`. One writer's
//!   samples reach a subscription in order.
//! - At that later take, `n` counts the samples published on the topic by
//!   EVERY writer after `p`, up to the take. A topic is keyless, so a
//!   subscription's history is one instance all its writers fill. Arrivals
//!   can't precede publishes, so at most `n` samples newer than `p` could have
//!   been queued:
//!   - `n < granted depth`: the queue was never full, so `p` was lost in
//!     **transit**. That is certain.
//!   - `n ≥ granted depth`: the queue was at depth, and `p` was overwritten
//!     or lost in transit, which a run can't tell apart (**at depth**).
//!     Counting publishes rather than arrivals overcounts, which moves a case
//!     only towards "at depth", the side that refutes the premise.
//!
//! A take is judged only once every ring has been read past it
//! ([`QueueBook::settle`]); otherwise a publish from another process, not yet
//! read, would be left out of `n` and a miss called transit wrongly.
//!
//! Samples are identified by `header.stamp`. A take whose stamp is not unique
//! among the topic's recent publishes (two writers, or a relay re-sending the
//! stamp it took), or that matches no publish, counts as **unidentified**,
//! which leaves the premise unknown rather than settled. Identity by writer
//! GID and sequence number is a follow-up. What can't be judged is
//! **unclassified** and leaves it unknown too: a miss with a sample that has
//! no stamp published in its gap (that sample fills the queue and may be what
//! an unmatched take took), a gap that reaches past the window of publishes
//! kept, and a take whose sample fell out of that window.
//!
//! The granted depth is what the RMW reports it serves
//! (`rcl_subscription_get_actual_qos`), beside the depth the node requested
//! (`rcl_subscription_get_options`). rmw_zenoh clamps a request to its
//! ring, so the two may differ. A subscription whose granted depth is not
//! known (no report, or keep-all) has its misses counted but not classified.

use std::collections::{BTreeSet, HashMap, VecDeque};

use serde::Serialize;

/// `(ring, rcl endpoint id)`, as the stats key an endpoint.
pub(crate) type Key = (usize, u64);

/// Publishes remembered per topic.
const RECENT: usize = 4096;
/// A take is judged once every ring has been read this long past it.
const SETTLED_AFTER_NS: u64 = 50_000_000;
/// A take whose publish has not been read by then is unidentified.
const UNMATCHED_AFTER_NS: u64 = 1_000_000_000;

#[derive(Debug, Clone, Copy)]
struct Pub {
    ns: u64,
    /// `None` for a sample with no `header.stamp`: it still fills the queue.
    stamp: Option<u64>,
    writer: Key,
}

#[derive(Debug, Default)]
struct Topic {
    /// In publish-time order.
    recent: VecDeque<Pub>,
    /// The first publish recorded: a sample published before it can't be
    /// found, and is not judged.
    first_ns: Option<u64>,
}

impl Topic {
    fn insert(&mut self, p: Pub) {
        self.first_ns = Some(self.first_ns.map_or(p.ns, |f| f.min(p.ns)));
        let at = self.recent.partition_point(|q| q.ns <= p.ns);
        self.recent.insert(at, p);
        if self.recent.len() > RECENT {
            self.recent.pop_front();
        }
    }

    /// The publishes carrying `stamp`.
    fn with_stamp(&self, stamp: u64) -> Vec<Pub> {
        self.recent
            .iter()
            .filter(|p| p.stamp == Some(stamp))
            .copied()
            .collect()
    }

    /// Whether a sample with no stamp was published with `after < ns <= upto`.
    fn stampless_between(&self, after: u64, upto: u64) -> bool {
        let from = self.recent.partition_point(|q| q.ns <= after);
        self.recent
            .range(from..)
            .take_while(|q| q.ns <= upto)
            .any(|q| q.stamp.is_none())
    }

    /// Publishes with `after < ns <= upto`, from every writer.
    fn published_between(&self, after: u64, upto: u64) -> usize {
        let from = self.recent.partition_point(|q| q.ns <= after);
        let to = self.recent.partition_point(|q| q.ns <= upto);
        to.saturating_sub(from)
    }
}

#[derive(Debug, Clone, Copy)]
struct Take {
    stamp: u64,
    ns: u64,
}

/// One subscription's counts.
#[derive(Debug, Default, Clone)]
struct Sub {
    topic: u64,
    member: String,
    requested: Option<u32>,
    granted: Option<u32>,
    /// writer -> publish time of the latest sample taken from it.
    last_from: HashMap<Key, u64>,
    waiting: VecDeque<Take>,
    takes: u64,
    transit: u64,
    at_depth: u64,
    /// Misses while the granted depth was not known.
    unclassified: u64,
    unidentified: u64,
    /// The largest `n` at a take after a miss: the deepest the queue could
    /// have been.
    deepest: usize,
    /// When each at-depth miss was judged, for the Health window.
    at_depth_ns: Vec<u64>,
}

/// Every tracked subscription's queue, and the publishes on their topics.
#[derive(Debug, Default)]
pub(crate) struct QueueBook {
    topics: HashMap<u64, Topic>,
    subs: HashMap<Key, Sub>,
}

/// One subscription's row in `queues.json`.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub(crate) struct QueueRow {
    pub member: String,
    pub topic: String,
    pub requested_depth: Option<u32>,
    pub granted_depth: Option<u32>,
    pub takes: u64,
    /// Missed with the queue never full: lost before the queue.
    pub transit: u64,
    /// Missed with the queue at depth: overwritten, or lost before it.
    pub at_depth: u64,
    pub unclassified: u64,
    pub unidentified: u64,
    /// Takes not judged yet: every ring has not been read past them.
    pub waiting: u64,
    pub deepest: usize,
}

impl QueueRow {
    /// `queue_holds` for this subscription: `Some(true)` held, `Some(false)`
    /// failed, `None` unknown, with why.
    pub(crate) fn holds(&self) -> (Option<bool>, String) {
        if self.at_depth > 0 {
            return (
                Some(false),
                format!(
                    "{} sample(s) missed with the queue at its granted depth of {}",
                    self.at_depth,
                    self.granted_depth.unwrap_or_default()
                ),
            );
        }
        let Some(depth) = self.granted_depth else {
            return (None, "its granted depth was not observed".into());
        };
        if self.unidentified > 0 || self.unclassified > 0 {
            return (
                None,
                format!(
                    "{} take(s) or miss(es) could not be judged (no unique stamp, a sample \
                     with no stamp nearby, or a gap past the window)",
                    self.unidentified + self.unclassified
                ),
            );
        }
        if self.takes == 0 {
            return (None, "it took nothing".into());
        }
        (
            Some(true),
            format!(
                "no sample missed at depth {depth} in {} take(s); at most {} could have waited",
                self.takes, self.deepest
            ),
        )
    }
}

impl QueueBook {
    /// Track subscription `key` of `member` on `topic`.
    pub(crate) fn track(&mut self, key: Key, member: &str, topic: u64) {
        let s = self.subs.entry(key).or_default();
        s.topic = topic;
        s.member = member.to_string();
        self.topics.entry(topic).or_default();
    }

    pub(crate) fn tracks(&self, key: &Key) -> bool {
        self.subs.contains_key(key)
    }

    /// The depths a tracked subscription asked for and was granted.
    pub(crate) fn depths(&mut self, key: Key, requested: Option<u32>, granted: Option<u32>) {
        if let Some(s) = self.subs.get_mut(&key) {
            s.requested = requested;
            s.granted = granted;
        }
    }

    /// A publish on a topic some tracked subscription takes.
    pub(crate) fn publish(&mut self, writer: Key, topic: u64, stamp: Option<u64>, ns: u64) {
        let Some(t) = self.topics.get_mut(&topic) else {
            return;
        };
        t.insert(Pub { ns, stamp, writer });
    }

    /// A take by a tracked subscription; judged at [`Self::settle`].
    pub(crate) fn take(&mut self, key: Key, stamp: Option<u64>, ns: u64) {
        let Some(s) = self.subs.get_mut(&key) else {
            return;
        };
        s.takes += 1;
        match stamp {
            Some(stamp) => s.waiting.push_back(Take { stamp, ns }),
            None => s.unidentified += 1,
        }
    }

    /// Judge the takes every ring has been read past; `read_ns` is the start
    /// of the drain pass that just ended.
    pub(crate) fn settle(&mut self, read_ns: u64) {
        for s in self.subs.values_mut() {
            let Some(t) = self.topics.get(&s.topic) else {
                continue;
            };
            while let Some(take) = s.waiting.front().copied() {
                if take.ns + SETTLED_AFTER_NS > read_ns {
                    break;
                }
                let found = t.with_stamp(take.stamp);
                // Tracking starts at a subscription's first take, so a sample
                // published before the topic's first recorded publish can't
                // be found: that take is neither judged nor counted.
                let before_tracking = t.first_ns.is_none_or(|f| take.ns < f + UNMATCHED_AFTER_NS);
                // One published after it, but out of the window since: the
                // take is counted and could not be judged.
                let evicted = t
                    .recent
                    .front()
                    .is_some_and(|f| take.ns < f.ns + UNMATCHED_AFTER_NS);
                match found.as_slice() {
                    [] if take.ns + UNMATCHED_AFTER_NS > read_ns => break,
                    [] if before_tracking => s.takes -= 1,
                    [] if evicted => s.unclassified += 1,
                    [p] if p.ns <= take.ns => judge(s, t, *p, take.ns, read_ns),
                    _ => s.unidentified += 1,
                }
                s.waiting.pop_front();
            }
        }
    }

    /// At-depth misses judged since `since_ns`, per subscription.
    pub(crate) fn recent_at_depth(&self, since_ns: u64) -> Vec<(String, u64, u64, Option<u32>)> {
        self.subs
            .values()
            .filter_map(|s| {
                let n = s.at_depth_ns.iter().filter(|&&t| t >= since_ns).count() as u64;
                (n > 0).then(|| (s.member.clone(), s.topic, n, s.granted))
            })
            .collect()
    }

    /// Subscriptions whose granted depth is below the one they requested.
    pub(crate) fn clamped(&self) -> BTreeSet<(String, u64, u32, u32)> {
        self.subs
            .values()
            .filter_map(|s| match (s.requested, s.granted) {
                (Some(r), Some(g)) if g < r => Some((s.member.clone(), s.topic, r, g)),
                _ => None,
            })
            .collect()
    }

    pub(crate) fn rows(&self, topic_names: &HashMap<u64, String>) -> Vec<QueueRow> {
        let mut rows: Vec<QueueRow> = self
            .subs
            .values()
            .map(|s| QueueRow {
                member: s.member.clone(),
                topic: topic_names
                    .get(&s.topic)
                    .cloned()
                    .unwrap_or_else(|| format!("{:#x}", s.topic)),
                requested_depth: s.requested,
                granted_depth: s.granted,
                takes: s.takes,
                transit: s.transit,
                at_depth: s.at_depth,
                unclassified: s.unclassified,
                unidentified: s.unidentified,
                waiting: s.waiting.len() as u64,
                deepest: s.deepest,
            })
            .collect();
        rows.sort_by(|a, b| (&a.member, &a.topic).cmp(&(&b.member, &b.topic)));
        rows
    }
}

/// What the Health task reads each second (`publish_snapshot`, `snapshot`).
#[derive(Debug, Clone, Default)]
pub(crate) struct Snapshot {
    pub rows: Vec<QueueRow>,
    /// (member, topic, at-depth misses in the last [`WINDOW_NS`], granted depth).
    pub at_depth: Vec<(String, String, u64, Option<u32>)>,
    /// (member, topic, requested, granted), where granted is below requested.
    pub clamped: Vec<(String, String, u32, u32)>,
}

/// The window an at-depth miss keeps `queue_overwrite` open.
pub(crate) const WINDOW_NS: u64 = 30_000_000_000;

static SNAPSHOT: std::sync::Mutex<Option<Snapshot>> = std::sync::Mutex::new(None);

impl QueueBook {
    /// Publish a snapshot for the Health task. Nothing where nothing is
    /// tracked.
    pub(crate) fn publish_snapshot(&self, now_ns: u64, topic_names: &HashMap<u64, String>) {
        if self.subs.is_empty() {
            return;
        }
        let name = |t: u64| {
            topic_names
                .get(&t)
                .cloned()
                .unwrap_or_else(|| format!("{t:#x}"))
        };
        let snap = Snapshot {
            rows: self.rows(topic_names),
            at_depth: self
                .recent_at_depth(now_ns.saturating_sub(WINDOW_NS))
                .into_iter()
                .map(|(m, t, n, d)| (m, name(t), n, d))
                .collect(),
            clamped: self
                .clamped()
                .into_iter()
                .map(|(m, t, r, g)| (m, name(t), r, g))
                .collect(),
        };
        *SNAPSHOT.lock().unwrap() = Some(snap);
    }

    /// Write `queues.json`, once every ring has been read to the end, so
    /// every take is judged; nothing where nothing is tracked.
    pub(crate) fn write(
        &mut self,
        dir: &std::path::Path,
        topic_names: &HashMap<u64, String>,
    ) -> std::io::Result<()> {
        if self.subs.is_empty() {
            return Ok(());
        }
        self.settle(u64::MAX / 2);
        let text = serde_json::to_string_pretty(&serde_json::json!({
            "version": 1,
            "queues": self.rows(topic_names),
        }))?;
        std::fs::write(dir.join("queues.json"), text)
    }
}

/// The latest snapshot; `None` where no subscription is tracked.
pub(crate) fn snapshot() -> Option<Snapshot> {
    SNAPSHOT.lock().unwrap().clone()
}

/// `s` took `p` at `take_ns`: the samples of `p`'s writer published since the
/// last one `s` took from it, and before `p`, were missed.
fn judge(s: &mut Sub, t: &Topic, p: Pub, take_ns: u64, read_ns: u64) {
    let Some(&last) = s.last_from.get(&p.writer) else {
        // The first sample from this writer: nothing before it is judged.
        s.last_from.insert(p.writer, p.ns);
        return;
    };
    s.last_from.insert(p.writer, p.ns.max(last));
    if p.ns <= last {
        return;
    }
    // Part of the gap fell out of the window: how many were missed, and how
    // full the queue was, can't be told.
    if t.recent.front().is_none_or(|f| f.ns > last) {
        s.unclassified += 1;
        return;
    }
    let missed: Vec<u64> = t
        .recent
        .iter()
        .filter(|q| q.writer == p.writer && q.ns > last && q.ns < p.ns)
        .map(|q| q.ns)
        .collect();
    // A sample with no stamp in the gap may have been taken by a take that
    // could not be matched: each miss there is unclassified.
    if !missed.is_empty() && t.stampless_between(last, take_ns) {
        s.unclassified += missed.len() as u64;
        return;
    }
    for m in missed {
        let n = t.published_between(m, take_ns);
        s.deepest = s.deepest.max(n);
        match s.granted {
            None => s.unclassified += 1,
            Some(d) if n < d as usize => s.transit += 1,
            Some(_) => {
                s.at_depth += 1;
                s.at_depth_ns.push(read_ns);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: u64 = 1_000_000;
    const SUB: Key = (9, 1);
    const A: Key = (1, 10);
    const B: Key = (2, 20);

    fn book(depth: u32) -> QueueBook {
        let mut b = QueueBook::default();
        b.track(SUB, "/slow", 7);
        b.depths(SUB, Some(depth), Some(depth));
        b
    }

    fn row(b: &mut QueueBook) -> QueueRow {
        b.settle(u64::MAX / 2);
        b.rows(&HashMap::new()).remove(0)
    }

    /// A burst of six into a depth-2 queue, the subscriber taking the first
    /// and then only the last. Of the four missed, 1 to 3 each had at least
    /// two newer samples published before the take, so at depth. 4 had only
    /// one (5): a depth-2 queue holding 4 and 5 was never over full, so 4 was
    /// lost before it, in transit.
    #[test]
    fn a_burst_past_the_depth_is_at_depth() {
        let mut b = book(2);
        for i in 0..6 {
            b.publish(A, 7, Some(i), i * MS);
        }
        b.take(SUB, Some(0), MS / 2);
        b.take(SUB, Some(5), 10 * MS);
        let r = row(&mut b);
        assert_eq!((r.at_depth, r.transit), (3, 1), "{r:?}");
        assert_eq!(r.holds().0, Some(false));
    }

    /// The same gaps spread out: each missed sample has only one newer one
    /// published before the subscriber's next take, so the depth-2 queue was
    /// never full, and the loss is transit.
    #[test]
    fn a_miss_with_the_queue_never_full_is_transit() {
        let mut b = book(2);
        for i in 0..6 {
            b.publish(A, 7, Some(i), i * 100 * MS);
            if i % 2 == 0 {
                b.take(SUB, Some(i), i * 100 * MS + 1);
            }
        }
        b.publish(A, 7, Some(6), 600 * MS);
        b.take(SUB, Some(6), 600 * MS + 1);
        let r = row(&mut b);
        assert_eq!((r.at_depth, r.transit), (0, 3), "{r:?}");
        assert_eq!(r.holds().0, Some(true));
    }

    /// Two writers, each alone under the depth and together over it: a topic
    /// is one instance, so the miss is at depth, not transit.
    #[test]
    fn every_writer_fills_one_queue() {
        let mut b = book(3);
        // A sends 0, 2, 4; B sends 1, 3 between them. The subscriber takes
        // A's 0, then A's 4: A's 2 was missed. B's samples are judged only at
        // a later take of B's, which does not come here.
        for (i, w) in [(0, A), (1, B), (2, A), (3, B), (4, A)] {
            b.publish(w, 7, Some(i), i * MS);
        }
        b.take(SUB, Some(0), MS / 2);
        b.take(SUB, Some(4), 10 * MS);
        let r = row(&mut b);
        // After A's 2, two samples were published (B's 3, A's 4): under a
        // depth of 3, transit.
        assert_eq!((r.at_depth, r.transit), (0, 1), "{r:?}");
        // Under a depth of 2 the same two fill the queue: at depth. Counting
        // A's samples alone would have said one, and transit.
        let mut b = book(2);
        for (i, w) in [(0, A), (1, B), (2, A), (3, B), (4, A)] {
            b.publish(w, 7, Some(i), i * MS);
        }
        b.take(SUB, Some(0), MS / 2);
        b.take(SUB, Some(4), 10 * MS);
        let r = row(&mut b);
        assert_eq!((r.at_depth, r.transit), (1, 0), "{r:?}");
    }

    /// A subscription whose granted depth was not observed is never held:
    /// its misses are counted but not classified.
    #[test]
    fn an_unobserved_depth_is_unknown() {
        let mut b = QueueBook::default();
        b.track(SUB, "/slow", 7);
        for i in 0..3 {
            b.publish(A, 7, Some(i), i * MS);
        }
        b.take(SUB, Some(0), MS / 2);
        b.take(SUB, Some(2), 5 * MS);
        let r = row(&mut b);
        assert_eq!(r.unclassified, 1);
        assert_eq!(r.holds().0, None);
        let mut b = QueueBook::default();
        b.track(SUB, "/slow", 7);
        b.publish(A, 7, Some(0), 0);
        b.take(SUB, Some(0), 1);
        assert_eq!(row(&mut b).holds().0, None);
    }

    /// A stamp two writers both publish can't be matched to one publish, nor
    /// can a take with no stamp: unidentified, and the premise is unknown.
    #[test]
    fn a_stamp_not_unique_is_unidentified() {
        let mut b = book(4);
        b.publish(A, 7, Some(1), MS);
        b.publish(B, 7, Some(1), 2 * MS);
        b.take(SUB, Some(1), 3 * MS);
        b.take(SUB, None, 4 * MS);
        let r = row(&mut b);
        assert_eq!(r.unidentified, 2, "{r:?}");
        assert_eq!(r.holds().0, None);
    }

    /// A take is not judged until every ring has been read past it: a
    /// publish from another process, read later, still counts in `n`.
    #[test]
    fn a_take_waits_for_the_rings() {
        let mut b = book(2);
        b.publish(A, 7, Some(0), 0);
        b.take(SUB, Some(0), 1);
        b.publish(A, 7, Some(1), MS);
        b.publish(A, 7, Some(2), 2 * MS);
        b.take(SUB, Some(2), 3 * MS);
        b.settle(3 * MS + 1);
        assert_eq!(b.rows(&HashMap::new())[0].at_depth, 0);
        // B's publish at 2.5 ms is read only now.
        b.publish(B, 7, Some(9), 2 * MS + MS / 2);
        let r = row(&mut b);
        assert_eq!((r.at_depth, r.transit), (1, 0), "{r:?}");
    }

    /// A sample with no stamp fills the queue as any other does, and may be
    /// what an unmatched take took, so a miss beside one is not judged.
    #[test]
    fn a_sample_with_no_stamp_leaves_a_miss_unclassified() {
        // In the writer's own gap.
        let mut b = book(4);
        b.publish(A, 7, Some(0), 0);
        b.publish(A, 7, None, MS);
        b.publish(A, 7, Some(2), 2 * MS);
        b.publish(A, 7, Some(3), 3 * MS);
        b.take(SUB, Some(0), MS / 2);
        b.take(SUB, Some(3), 4 * MS);
        let r = row(&mut b);
        assert_eq!((r.unclassified, r.transit, r.at_depth), (2, 0, 0), "{r:?}");
        assert_eq!(r.holds().0, None);
        // From another writer, inside the window the count runs over.
        let mut b = book(4);
        b.publish(A, 7, Some(0), 0);
        b.publish(A, 7, Some(1), MS);
        b.publish(B, 7, None, 2 * MS);
        b.publish(A, 7, Some(3), 3 * MS);
        b.take(SUB, Some(0), MS / 2);
        b.take(SUB, Some(3), 4 * MS);
        let r = row(&mut b);
        assert_eq!((r.unclassified, r.transit), (1, 0), "{r:?}");
        assert_eq!(r.holds().0, None);
    }

    /// A gap that reaches past the publishes kept can't be counted.
    #[test]
    fn a_gap_past_the_window_is_unclassified() {
        let mut b = book(2);
        b.publish(A, 7, Some(0), 0);
        b.take(SUB, Some(0), 1);
        b.settle(SETTLED_AFTER_NS + 2);
        let last = RECENT as u64 + 100;
        for i in 1..=last {
            b.publish(A, 7, Some(i), i * MS);
        }
        b.take(SUB, Some(last), last * MS + 1);
        let r = row(&mut b);
        assert_eq!((r.unclassified, r.at_depth, r.transit), (1, 0, 0), "{r:?}");
        assert_eq!(r.holds().0, None);
    }

    /// A take whose sample fell out of the window is counted, and not
    /// judged: the premise is unknown, never held on it.
    #[test]
    fn a_take_of_a_sample_out_of_the_window_is_unclassified() {
        let mut b = book(2);
        let n = RECENT as u64 + 2000;
        for i in 0..n {
            b.publish(A, 7, Some(i), i * MS);
        }
        b.take(SUB, Some(1500), 1500 * MS + 1);
        let r = row(&mut b);
        assert_eq!((r.takes, r.unclassified), (1, 1), "{r:?}");
        assert_eq!(r.holds().0, None);
    }

    /// A take of a sample published before tracking began is neither
    /// judged nor counted.
    #[test]
    fn a_take_before_tracking_is_not_counted() {
        let mut b = book(2);
        b.publish(A, 7, Some(5), 10 * MS);
        b.take(SUB, Some(1), 5 * MS);
        let r = row(&mut b);
        assert_eq!(
            (r.takes, r.unclassified, r.unidentified),
            (0, 0, 0),
            "{r:?}"
        );
    }

    /// A requested depth above the granted one is reported.
    #[test]
    fn a_clamped_depth_is_reported() {
        let mut b = QueueBook::default();
        b.track(SUB, "/fast", 7);
        b.depths(SUB, Some(10), Some(4));
        assert_eq!(
            b.clamped().into_iter().collect::<Vec<_>>(),
            vec![("/fast".to_string(), 7, 10, 4)]
        );
    }
}
