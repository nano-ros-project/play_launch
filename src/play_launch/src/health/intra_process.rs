//! `composable_node_loading.intra_process_off` on the Health page (#375):
//! which composables the run loaded with rclcpp's intra-process comms off,
//! and which of them still delivered a message that way.

use super::{Condition, Severity, Subject};
use crate::interception::live::LiveRow;

/// One info issue per composable the setting applied to, for the whole
/// run: the system under test is not the launch file's there.
pub fn off_conditions(off: &[String]) -> Vec<Condition> {
    off.iter()
        .map(|fqn| Condition {
            key: format!("intra_process_off:{fqn}"),
            kind: "intra_process_off",
            severity: Severity::Info,
            subject: Subject {
                kind: "node",
                name: fqn.clone(),
            },
            title: "loaded with intra-process comms off, which the launch file turns on"
                .to_string(),
            detail: crate::execution::intra_process_off::caveat(fqn),
            link: None,
        })
        .collect()
}

/// A subscription of such a composable that still takes messages over
/// rclcpp's intra-process transport: its node turns the comms on in its own
/// code (`SubscriptionOptions`/`PublisherOptions`), which a load option does
/// not reach. The setting did less than it says there.
pub(crate) fn still_on_conditions(off: &[String], rows: &[LiveRow]) -> Vec<Condition> {
    rows.iter()
        .filter(|r| r.intra_process)
        .filter_map(|r| {
            let node = r.node.as_ref().filter(|n| off.contains(n))?;
            let topic = r.topic.as_deref().unwrap_or("?");
            Some(Condition {
                key: format!("intra_process_still_on:{node}:{topic}"),
                kind: "intra_process_still_on",
                severity: Severity::Warning,
                subject: Subject {
                    kind: "node",
                    name: node.clone(),
                },
                title: "still takes messages over intra-process comms".to_string(),
                detail: format!(
                    "{node} was loaded with intra-process comms off \
                     (composable_node_loading.intra_process_off), and its subscription to {topic} \
                     still takes messages over rclcpp's intra-process transport. The node turns \
                     them on in its own code, which a load option does not reach, so their stamps \
                     are still not read"
                ),
                link: None,
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::interception::endpoint_stats::Direction;

    fn row(node: &str, intra_process: bool) -> LiveRow {
        LiveRow {
            id: "0:1".into(),
            node: Some(node.into()),
            member: "/ipc/ipc_container".into(),
            direction: Direction::Sub,
            topic: Some("/ipc/chatter".into()),
            msg_type: None,
            messages: 3,
            rate_1s: 1.0,
            rate_10s: 1.0,
            bytes_per_s: None,
            mean_message_bytes: None,
            since_last_message_s: None,
            lifetime_s: 3.0,
            qos: None,
            latency: None,
            flags: Vec::new(),
            intra_process,
        }
    }

    /// A subscription of a composable the setting named that still takes
    /// over the intra-process transport is a warning; one of another
    /// composable, or one that takes over rcl, is not.
    #[test]
    fn a_named_composable_still_taking_intra_process_is_warned() {
        let off = vec!["/ipc/listener".to_string()];
        let c = still_on_conditions(&off, &[row("/ipc/listener", true)]);
        assert_eq!(c.len(), 1);
        assert_eq!(c[0].kind, "intra_process_still_on");
        assert!(still_on_conditions(&off, &[row("/ipc/listener", false)]).is_empty());
        assert!(still_on_conditions(&off, &[row("/ipc/other", true)]).is_empty());
        assert_eq!(off_conditions(&off)[0].kind, "intra_process_off");
    }
}
