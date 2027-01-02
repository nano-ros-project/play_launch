//! The queues of the real-time nodes' subscriptions on the Health page, and
//! the `queue_holds` premise (#700). What is read is in
//! `interception::queues`.

use std::collections::BTreeMap;

use super::{
    Condition, Severity, Subject,
    premises::{NodePremise, Premise, QUEUE_HOLDS, Status},
};
use crate::interception::queues::{QueueRow, Snapshot};

/// `queue_overwrite`: a subscription missed samples with its queue at depth
/// in the last window. `queue_depth_clamped`: its granted depth is below the
/// one it requested.
pub(crate) fn conditions(s: &Snapshot) -> Vec<Condition> {
    let mut out = Vec::new();
    for (member, topic, n, depth) in &s.at_depth {
        out.push(Condition {
            key: format!("queue_overwrite:{member}:{topic}"),
            kind: "queue_overwrite",
            severity: Severity::Warning,
            subject: Subject {
                kind: "member",
                name: member.clone(),
            },
            title: format!(
                "missed {n} sample(s) on {topic} with its queue at its depth of {} in the last {} s",
                depth.unwrap_or_default(),
                crate::interception::queues::WINDOW_NS / 1_000_000_000
            ),
            detail: format!(
                "Each missed sample had at least as many newer ones published on {topic}, by \
                 every writer, before the subscription's next take as its queue keeps. So the \
                 queue was full: the sample was overwritten before it was taken, or lost before \
                 the queue. A certified route through this subscription assumes neither, and \
                 this run does not back that (`queue_holds`). A deeper queue, or a callback that \
                 keeps up, avoids it."
            ),
            link: None,
        });
    }
    for (member, topic, requested, granted) in &s.clamped {
        out.push(Condition {
            key: format!("queue_depth_clamped:{member}:{topic}"),
            kind: "queue_depth_clamped",
            severity: Severity::Warning,
            subject: Subject {
                kind: "member",
                name: member.clone(),
            },
            title: format!("asked for a queue of {requested} on {topic} and was given {granted}"),
            detail: format!(
                "The middleware reports a depth of {granted} for this subscription, below the \
                 {requested} the node requested (rmw_zenoh, for one, holds a request to its \
                 ring). The depth that counts is the smaller one, so a contract or analysis that \
                 reads {requested} overstates what the queue holds."
            ),
            link: None,
        });
    }
    out
}

/// `queue_holds`, one entry per tracked subscription (`<member> <topic>`):
/// no sample missed with its queue at depth. Unknown where the depth was
/// not observed or a take could not be matched to one publish.
pub(crate) fn premise(rows: &[QueueRow]) -> Premise {
    let mut subs = BTreeMap::new();
    for r in rows {
        let (held, detail) = r.holds();
        let status = match held {
            Some(true) => Status::Held,
            Some(false) => Status::Failed,
            None => Status::Unknown,
        };
        subs.insert(
            format!("{} {}", r.member, r.topic),
            NodePremise { status, detail },
        );
    }
    let failed = subs.values().filter(|n| n.status == Status::Failed).count();
    let unknown = subs
        .values()
        .filter(|n| n.status == Status::Unknown)
        .count();
    let status = if failed > 0 {
        Status::Failed
    } else if unknown > 0 || subs.is_empty() {
        Status::Unknown
    } else {
        Status::Held
    };
    let detail = format!(
        "{} real-time subscription(s): {} held, {failed} missed a sample at depth, {unknown} not \
         shown",
        subs.len(),
        subs.len() - failed - unknown
    );
    let mut p = super::premises::evidence(QUEUE_HOLDS, status, detail);
    p.nodes = Some(subs);
    p
}

#[cfg(test)]
mod tests {
    use super::*;

    fn row(at_depth: u64, granted: Option<u32>, unidentified: u64) -> QueueRow {
        QueueRow {
            member: "/detect".into(),
            topic: "/scan".into(),
            requested_depth: granted,
            granted_depth: granted,
            takes: 10,
            transit: 0,
            at_depth,
            unclassified: 0,
            unidentified,
            waiting: 0,
            deepest: 1,
        }
    }

    #[test]
    fn the_premise_follows_each_subscription() {
        assert_eq!(premise(&[row(0, Some(5), 0)]).status, Status::Held);
        assert_eq!(premise(&[row(2, Some(5), 0)]).status, Status::Failed);
        assert_eq!(premise(&[row(0, None, 0)]).status, Status::Unknown);
        assert_eq!(premise(&[row(0, Some(5), 1)]).status, Status::Unknown);
        let p = premise(&[row(0, Some(5), 0), row(1, Some(5), 0)]);
        assert_eq!(p.status, Status::Failed);
        assert!(p.nodes.unwrap().contains_key("/detect /scan"));
    }

    #[test]
    fn overwrites_and_clamps_are_conditions() {
        let s = Snapshot {
            rows: vec![],
            at_depth: vec![("/detect".into(), "/scan".into(), 3, Some(1))],
            clamped: vec![("/detect".into(), "/scan".into(), 10, 4)],
        };
        let c = conditions(&s);
        assert_eq!(c.len(), 2);
        assert_eq!(c[0].kind, "queue_overwrite");
        assert!(
            c[1].title.contains("asked for a queue of 10"),
            "{}",
            c[1].title
        );
    }
}
