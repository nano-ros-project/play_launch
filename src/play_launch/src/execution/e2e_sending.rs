//! Whether the E2E companion frames kept coming (#711).
//!
//! A safety island that stops seeing valid frames brings the vehicle to its
//! safe state. Its reaction time needs nothing of Linux, but the claim that
//! it does not react while Linux is healthy does: two consecutive frames
//! must leave at most the stated gap apart. That gap is the contract's own,
//! the fastest publishing timer's period, release jitter and response spread
//! ([`model_send_gap_ms`]); where one is not stated the longest gap is
//! reported and judged by nothing.
//!
//! The library measures each companion publisher ([`table`]); this module
//! makes the table, adds the silence still open and the time a respawn took,
//! and writes `e2e_sending.json`. Not `premises.json`: `check --against`
//! lowers every proved bound for a premise there that fails, and no response
//! time rests on this one.

use crate::{
    health::{Condition, Severity, Subject},
    runtime_enforcement::{monotonic_now_ns, view::model_send_gap_ms},
};
use serde::Serialize;
use std::{collections::BTreeMap, fs::File, os::fd::AsRawFd, path::Path, sync::OnceLock};

/// The table's layout, one file with the library.
#[path = "../../../play_launch_e2e/src/sending.rs"]
#[allow(dead_code)]
pub mod table;

use table::{Sent, Table};

pub const FILE_NAME: &str = "e2e_sending.json";
const FORMAT: u32 = 1;

struct Run {
    /// Held open: children open the table through its descriptor.
    file: File,
    table: Table,
    /// Each protected topic and its stated longest gap, ns.
    topics: BTreeMap<String, Option<u64>>,
}

static RUN: OnceLock<Run> = OnceLock::new();

/// Make this run's table. Without one the nodes run as before and nothing is
/// recorded.
pub fn start(model: &ros_launch_manifest_model::SystemModel, topics: Vec<String>) {
    match Table::create() {
        Ok((file, table)) => {
            let topics = topics
                .into_iter()
                .map(|t| {
                    let gap = model_send_gap_ms(model, &t).map(|ms| (ms * 1e6).ceil() as u64);
                    (t, gap)
                })
                .collect();
            let _ = RUN.set(Run {
                file,
                table,
                topics,
            });
        }
        Err(e) => {
            tracing::warn!("E2E: the sending of companion frames is not recorded on this run: {e}")
        }
    }
}

/// The variable that names the table to a child.
pub fn env() -> Option<(&'static str, String)> {
    let run = RUN.get()?;
    Some((
        table::ENV,
        format!("/proc/{}/fd/{}", std::process::id(), run.file.as_raw_fd()),
    ))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Status {
    Held,
    Failed,
    /// Not held: nothing states the gap, or it could not be measured.
    Unknown,
}

/// One protected topic's sending, over the run so far.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Sending {
    pub status: Status,
    pub detail: String,
    /// Companion publishers created, respawns included.
    pub publishers: usize,
    pub sends: u64,
    /// Messages whose frame was not sent.
    pub failures: u64,
    /// The longest time between two consecutive frames, or since the last.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub longest_gap_ns: Option<u64>,
    /// How long before this reading that gap ended; 0 when it is still open.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub longest_gap_ended_ns_ago: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub stated_gap_ns: Option<u64>,
}

/// Judge one topic from its publishers' records, read at `now`. `lost`
/// counts the publishers that found no slot in the table.
fn judge(sent: &[Sent], lost: usize, stated: Option<u64>, now: u64) -> Sending {
    let ms = |ns: u64| format!("{:.3} ms", ns as f64 / 1e6);
    let mut out = Sending {
        status: Status::Unknown,
        detail: String::new(),
        publishers: sent.len(),
        sends: sent.iter().map(|s| s.sends).sum(),
        failures: sent.iter().map(|s| s.failures).sum(),
        longest_gap_ns: None,
        longest_gap_ended_ns_ago: None,
        stated_gap_ns: stated,
    };
    let mut sending: Vec<&Sent> = sent.iter().filter(|s| s.sends > 0).collect();
    sending.sort_by_key(|s| s.first_ns);
    if sending.is_empty() {
        out.detail = if sent.is_empty() {
            "no process of this run reported a companion publisher".into()
        } else {
            "no frame was sent".into()
        };
        return out;
    }
    if sending.windows(2).any(|w| w[1].first_ns <= w[0].last_ns) {
        out.detail = "two publishers sent at the same time, each with its own frame counter, so \
                      no single sequence can be judged"
            .into();
        return out;
    }
    // Each publisher's own gaps, the time from one's last frame to the next
    // one's first (a respawn), and the silence since the last frame.
    let own = sending.iter().map(|s| (s.longest_ns, s.longest_end_ns));
    let between = sending
        .windows(2)
        .map(|w| (w[1].first_ns - w[0].last_ns, w[1].first_ns));
    let last = sending[sending.len() - 1].last_ns;
    let open = (now.saturating_sub(last), now);
    let (gap, end) = own
        .chain(between)
        .chain([open])
        .max_by_key(|(gap, _)| *gap)
        .unwrap_or(open);
    out.longest_gap_ns = Some(gap);
    out.longest_gap_ended_ns_ago = Some(now.saturating_sub(end));
    let Some(stated) = stated else {
        out.detail = format!(
            "the longest gap between frames was {}; nothing states how long it may be (the \
             publishing timer's rate, its jitter and its path's max_latency)",
            ms(gap)
        );
        return out;
    };
    if gap > stated {
        out.status = Status::Failed;
        out.detail = format!(
            "{} passed between two frames{}; the contract's timer gives at most {}",
            ms(gap),
            if end == now {
                " (none has come since)"
            } else {
                ""
            },
            ms(stated)
        );
    } else if lost > 0 {
        out.detail = format!(
            "{lost} companion publisher(s) of this run were not recorded (only {} can be)",
            table::SLOTS
        );
    } else {
        out.status = Status::Held;
        out.detail = format!(
            "the longest gap between frames was {}, of at most {}",
            ms(gap),
            ms(stated)
        );
    }
    out
}

/// Every protected topic's sending now; empty when this run records none.
pub fn read() -> BTreeMap<String, Sending> {
    let Some(run) = RUN.get() else {
        return BTreeMap::new();
    };
    let (sent, lost) = run.table.read();
    // After the records: no frame read is later than it.
    let now = monotonic_now_ns();
    run.topics
        .iter()
        .map(|(topic, stated)| {
            let of: Vec<Sent> = sent.iter().filter(|s| s.topic == *topic).cloned().collect();
            (topic.clone(), judge(&of, lost, *stated, now))
        })
        .collect()
}

/// A Health issue for each topic whose frames came later than stated.
pub fn conditions(read: &BTreeMap<String, Sending>) -> Vec<Condition> {
    read.iter()
        .filter(|(_, s)| s.status == Status::Failed)
        .map(|(topic, s)| Condition {
            key: format!("e2e_sending_late:{topic}"),
            kind: "e2e_sending_late",
            severity: Severity::Warning,
            subject: Subject {
                kind: "topic",
                name: topic.clone(),
            },
            title: format!("the protected frames of {topic} came later than stated"),
            detail: format!(
                "{}. A receiver may take this for a silence and react although this host was \
                 running; how fast it reacts to a real one does not depend on it",
                s.detail
            ),
            link: None,
        })
        .collect()
}

/// Write `e2e_sending.json`: best effort, as the other files of a run.
pub fn write(
    log_dir: &Path,
    start_unix_ms: u64,
    end_unix_ms: u64,
    topics: &BTreeMap<String, Sending>,
) {
    let doc = serde_json::json!({
        "format": FORMAT,
        "run": { "start_unix_ms": start_unix_ms, "end_unix_ms": end_unix_ms },
        "topics": topics,
    });
    let path = log_dir.join(FILE_NAME);
    let tmp = log_dir.join(format!("{FILE_NAME}.tmp"));
    if let Ok(text) = serde_json::to_string_pretty(&doc)
        && std::fs::write(&tmp, text).is_ok()
    {
        let _ = std::fs::rename(&tmp, &path);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: u64 = 1_000_000;

    /// A publisher that sent from `first` to `last` (ms) with a longest gap
    /// of `gap` ending at `end`.
    fn sent(first: u64, last: u64, gap: u64, end: u64) -> Sent {
        Sent {
            topic: "/a".into(),
            sends: 5,
            failures: 0,
            first_ns: first * MS,
            last_ns: last * MS,
            longest_ns: gap * MS,
            longest_end_ns: end * MS,
        }
    }

    fn status(sent: &[Sent], now: u64) -> (Status, Option<u64>) {
        let s = judge(sent, 0, Some(30 * MS), now * MS);
        (s.status, s.longest_gap_ns.map(|g| g / MS))
    }

    #[test]
    fn a_gap_is_late_only_past_the_stated_one() {
        assert_eq!(
            status(&[sent(100, 500, 30, 300)], 510),
            (Status::Held, Some(30))
        );
        assert_eq!(
            status(&[sent(100, 500, 31, 300)], 510),
            (Status::Failed, Some(31))
        );
    }

    #[test]
    fn a_publisher_that_stopped_is_late() {
        let s = [sent(100, 500, 20, 300)];
        assert_eq!(status(&s, 530), (Status::Held, Some(30)));
        assert_eq!(status(&s, 531), (Status::Failed, Some(31)));
        let j = judge(&s, 0, Some(30 * MS), 531 * MS);
        assert!(j.detail.contains("none has come since"), "{}", j.detail);
        assert_eq!(j.longest_gap_ended_ns_ago, Some(0));
    }

    #[test]
    fn the_time_a_respawn_took_is_a_gap() {
        let s = |first| [sent(first, 900, 20, 800), sent(100, 500, 20, 300)];
        assert_eq!(status(&s(530), 910), (Status::Held, Some(30)));
        assert_eq!(status(&s(531), 910), (Status::Failed, Some(31)));
    }

    #[test]
    fn two_publishers_at_once_are_not_judged() {
        let s = [sent(100, 500, 20, 300), sent(400, 900, 90, 800)];
        assert_eq!(status(&s, 910), (Status::Unknown, None));
        // One that never sent changes nothing.
        let idle = Sent {
            sends: 0,
            ..Default::default()
        };
        assert_eq!(
            status(&[sent(100, 500, 20, 300), idle], 510),
            (Status::Held, Some(20))
        );
    }

    #[test]
    fn what_is_not_known_is_not_held() {
        // No stated gap: reported, not judged.
        let j = judge(&[sent(100, 500, 20, 300)], 0, None, 510 * MS);
        assert_eq!(
            (j.status, j.longest_gap_ns),
            (Status::Unknown, Some(20 * MS))
        );
        // No publisher, no frame, or a publisher nothing recorded.
        assert_eq!(status(&[], 510).0, Status::Unknown);
        assert_eq!(status(&[Sent::default()], 510).0, Status::Unknown);
        let j = judge(&[sent(100, 500, 20, 300)], 1, Some(30 * MS), 510 * MS);
        assert_eq!(j.status, Status::Unknown);
        // But a late gap is late whatever else was not recorded.
        let j = judge(&[sent(100, 500, 40, 300)], 1, Some(30 * MS), 510 * MS);
        assert_eq!(j.status, Status::Failed);
    }

    #[test]
    fn only_a_late_topic_opens_an_issue() {
        let of = |gap, stated| judge(&[sent(100, 500, gap, 300)], 0, stated, 510 * MS);
        let read = BTreeMap::from([
            ("/held".to_string(), of(20, Some(30 * MS))),
            ("/late".to_string(), of(40, Some(30 * MS))),
            ("/unstated".to_string(), of(40, None)),
        ]);
        let keys: Vec<String> = conditions(&read).into_iter().map(|c| c.key).collect();
        assert_eq!(keys, ["e2e_sending_late:/late"]);
    }
}
