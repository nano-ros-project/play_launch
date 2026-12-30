//! The middleware transport of the real-time processes (#628 P2,
//! `docs/design/middleware-locks.md` 2.1).
//!
//! The platform file states the transport the real-time processes use
//! (`realization.middleware.transport`) and the message size and rate its
//! cost was measured for (`measured.<target>.middleware_transport`). Under
//! UDP only, no middleware mutex lies in shared memory, which `plain` lock
//! facts need. This module reads back what each real-time process really
//! has open, from `/proc/<pid>/maps`: a Fast DDS shared-memory port or
//! segment mapped means the shared-memory transport is in use, whatever was
//! set. And it judges the real-time topics against the measured range.

use std::{collections::BTreeMap, sync::Mutex};

use serde::Serialize;

use super::{Condition, Link, Severity, Subject};
use crate::interception::{endpoint_stats::Direction, live::LiveRow};

/// What the platform file states (#628 P2).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Stated {
    /// `realization.middleware.transport`.
    pub transport: Option<Transport>,
    /// `measured.<target>.middleware_transport`.
    pub measured_for: Option<MeasuredFor>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Transport {
    Udpv4,
    Shm,
    Default,
}

/// The largest message and the highest per-topic rate the transport's cost
/// was measured for, and the run that measured it.
#[derive(Debug, Clone, PartialEq)]
pub struct MeasuredFor {
    pub max_message_bytes: u64,
    pub max_rate_hz: f64,
    pub run: String,
}

static STATED: Mutex<Option<Stated>> = Mutex::new(None);

/// Set once, before the run starts, from the platform file.
pub fn set_stated(stated: Stated) {
    *STATED.lock().unwrap() = Some(stated);
}

pub fn stated() -> Option<Stated> {
    STATED.lock().unwrap().clone()
}

/// What one real-time process has open, as read back.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct ProcessTransport {
    pub member: String,
    pub pid: u32,
    /// Fast DDS shared-memory files it maps: ports and segments. Any means
    /// the shared-memory transport is in use.
    pub shm_files: usize,
}

/// Whether a mapped path is one of Fast DDS's shared-memory files: a port
/// (`fastrtps_port<N>`), a segment (`fastrtps_<id>`) or a data-sharing pool
/// (`fast_datasharing_*`).
fn fast_dds_shm(path: &str) -> bool {
    path.strip_prefix("/dev/shm/")
        .is_some_and(|f| f.starts_with("fastrtps_") || f.starts_with("fast_datasharing"))
}

/// The distinct Fast DDS shared-memory files in a `/proc/<pid>/maps` text.
fn shm_files(maps: &str) -> usize {
    let mut files: Vec<&str> = maps
        .lines()
        .filter_map(|l| l.split_whitespace().nth(5))
        .filter(|p| fast_dds_shm(p))
        .collect();
    files.sort_unstable();
    files.dedup();
    files.len()
}

/// Reads back each process's transport. A process that ended is left out.
pub fn read_back(processes: &[(String, u32)]) -> Vec<ProcessTransport> {
    processes
        .iter()
        .filter_map(|(member, pid)| {
            let maps = std::fs::read_to_string(format!("/proc/{pid}/maps")).ok()?;
            Some(ProcessTransport {
                member: member_name(member).to_string(),
                pid: *pid,
                shm_files: shm_files(&maps),
            })
        })
        .collect()
}

/// A member id without its kind (`container:/a/b` is `/a/b`), as the
/// interception rows name it.
fn member_name(id: &str) -> &str {
    id.split_once(':').map_or(id, |(_, n)| n)
}

/// `rt_transport_shm`: UDP was stated and a real-time process maps Fast
/// DDS's shared memory. `rt_transport_unmeasured`: a topic a real-time
/// process publishes or takes is past the size or rate the transport was
/// measured for.
pub(crate) fn conditions(
    stated: &Stated,
    read_back: &[ProcessTransport],
    rows: &[LiveRow],
) -> Vec<Condition> {
    let mut out = shm_conditions(stated, read_back);
    out.extend(unmeasured_conditions(stated, read_back, rows));
    out
}

/// `rt_transport_shm`, from the read-back alone.
pub(crate) fn shm_conditions(stated: &Stated, read_back: &[ProcessTransport]) -> Vec<Condition> {
    let mut out = Vec::new();
    if stated.transport == Some(Transport::Udpv4) {
        for p in read_back.iter().filter(|p| p.shm_files > 0) {
            out.push(Condition {
                key: format!("rt_transport_shm:{}", p.member),
                kind: "rt_transport_shm",
                severity: Severity::Warning,
                subject: Subject {
                    kind: "member",
                    name: p.member.clone(),
                },
                title: format!(
                    "uses shared memory, though the platform file states UDP only ({} Fast DDS \
                     file{})",
                    p.shm_files,
                    if p.shm_files == 1 { "" } else { "s" }
                ),
                detail: format!(
                    "`realization.middleware.transport: udpv4` holds this real-time process to \
                     UDP, so that none of its middleware locks lies in shared memory (a lock \
                     there is taken by other processes, at other priorities). /proc/{}/maps \
                     shows Fast DDS shared-memory ports or segments mapped: the transport was \
                     not applied, or something set it back.",
                    p.pid
                ),
                link: None,
            });
        }
    }
    out
}

/// `rt_transport_unmeasured`, from the interceptor's rows.
pub(crate) fn unmeasured_conditions(
    stated: &Stated,
    read_back: &[ProcessTransport],
    rows: &[LiveRow],
) -> Vec<Condition> {
    let mut out = Vec::new();
    let Some(m) = &stated.measured_for else {
        return out;
    };
    let real_time: Vec<&str> = read_back.iter().map(|p| p.member.as_str()).collect();
    // topic -> (largest mean message, highest rate) over the endpoints a
    // real-time process has on it.
    let mut topics: BTreeMap<&str, (f64, f64)> = BTreeMap::new();
    for r in rows {
        let Some(topic) = r.topic.as_deref() else {
            continue;
        };
        if !real_time.contains(&r.member.as_str()) {
            continue;
        }
        let t = topics.entry(topic).or_default();
        if matches!(r.direction, Direction::Pub)
            && let Some(b) = r.mean_message_bytes
        {
            t.0 = t.0.max(b);
        }
        t.1 = t.1.max(r.rate_10s);
    }
    for (topic, (bytes, rate)) in topics {
        let big = bytes > m.max_message_bytes as f64;
        let fast = rate > m.max_rate_hz;
        if !big && !fast {
            continue;
        }
        let past = match (big, fast) {
            (true, true) => format!(
                "{bytes:.0} B at {rate:.1} Hz, past both {} B and {} Hz",
                m.max_message_bytes, m.max_rate_hz
            ),
            (true, false) => format!("{bytes:.0} B, past {} B", m.max_message_bytes),
            _ => format!("{rate:.1} Hz, past {} Hz", m.max_rate_hz),
        };
        out.push(Condition {
            key: format!("rt_transport_unmeasured:{topic}"),
            kind: "rt_transport_unmeasured",
            severity: Severity::Warning,
            subject: Subject {
                kind: "topic",
                name: topic.to_string(),
            },
            title: format!("a real-time topic outside what its transport was measured for: {past}"),
            detail: format!(
                "The cost and latency the plan assumes for the real-time processes' transport \
                 were measured for messages up to {} B at up to {} Hz ({}). This topic is past \
                 that, so what it costs over that transport is not known: measure it again \
                 at this size and rate and state the new range \
                 (`measured.<target>.middleware_transport`).",
                m.max_message_bytes, m.max_rate_hz, m.run
            ),
            link: Some(Link {
                view: "entities",
                target: Some(topic.to_string()),
            }),
        });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    const MAPS: &str = "\
7f0000000000-7f0000001000 rw-s 00000000 00:1a 865321608 /dev/shm/fastrtps_port53167
7f0000002000-7f0000003000 rw-s 00000000 00:1a 865321608 /dev/shm/fastrtps_port53167
7f0000004000-7f0000005000 rw-s 00000000 00:1a 865321610 /dev/shm/fastrtps_3edf36b7efad67f7
7f0000006000-7f0000007000 r--s 00000000 00:1a 865321612 /dev/shm/sem.other
7f0000008000-7f0000009000 r-xp 00000000 08:02 1234 /opt/ros/humble/lib/libfastrtps.so.2.6
7f000000a000-7f000000b000 rw-p 00000000 00:00 0
";

    #[test]
    fn a_process_mapping_fast_dds_shared_memory_is_read_back() {
        assert_eq!(shm_files(MAPS), 2, "one port twice and one segment");
        assert_eq!(
            shm_files("7f-80 r-xp 0 08:02 1 /opt/lib/libfastrtps.so\n"),
            0
        );
        assert_eq!(
            member_name("container:/safety/brake_box"),
            "/safety/brake_box"
        );
        assert_eq!(member_name("/plain"), "/plain");
    }

    fn row(member: &str, topic: &str, direction: Direction, bytes: f64, rate: f64) -> LiveRow {
        LiveRow {
            id: format!("{member}{topic}"),
            node: None,
            member: member.into(),
            direction,
            topic: Some(topic.into()),
            msg_type: None,
            messages: 1,
            rate_1s: rate,
            rate_10s: rate,
            bytes_per_s: None,
            mean_message_bytes: Some(bytes),
            since_last_message_s: None,
            lifetime_s: 10.0,
            qos: None,
            latency: None,
            flags: Vec::new(),
            intra_process: false,
        }
    }

    #[test]
    fn shared_memory_under_a_stated_udp_and_a_topic_past_its_range_are_reported() {
        let rt = vec![
            ProcessTransport {
                member: "/safety/a".into(),
                pid: 1,
                shm_files: 0,
            },
            ProcessTransport {
                member: "/safety/b".into(),
                pid: 2,
                shm_files: 3,
            },
        ];
        let rows = vec![
            row("/safety/a", "/scan", Direction::Pub, 38.0, 50.0),
            row("/safety/a", "/cloud", Direction::Pub, 600_000.0, 10.0),
            row("/safety/b", "/fast", Direction::Sub, 0.0, 200.0),
            row("/tools/x", "/huge", Direction::Pub, 9e6, 1000.0),
        ];
        let stated = Stated {
            transport: Some(Transport::Udpv4),
            measured_for: Some(MeasuredFor {
                max_message_bytes: 38,
                max_rate_hz: 50.0,
                run: "r".into(),
            }),
        };
        let c = conditions(&stated, &rt, &rows);
        let keys: Vec<&str> = c.iter().map(|c| c.key.as_str()).collect();
        assert_eq!(
            keys,
            [
                "rt_transport_shm:/safety/b",
                "rt_transport_unmeasured:/cloud",
                "rt_transport_unmeasured:/fast",
            ],
            "/scan is inside the range, /huge is no real-time process's"
        );
        // Nothing stated: nothing judged.
        assert!(conditions(&Stated::default(), &rt, &rows).is_empty());
        // Shared memory stated: mapping it is no finding.
        let shm = Stated {
            transport: Some(Transport::Shm),
            measured_for: None,
        };
        assert!(conditions(&shm, &rt, &rows).is_empty());
    }
}
