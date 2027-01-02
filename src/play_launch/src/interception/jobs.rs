//! What the callbacks of real-time nodes used, from the interceptor's
//! `JobEnd` events: premises N1 (a stated execution time holds) and N2 (no
//! callback blocks) of `docs/design/linux-guarantee-chain.md`.

use super::{
    InterceptionEvent,
    cpu_gap::{self, CpuGap},
};
use serde::Serialize;
use std::{
    collections::{BTreeMap, HashMap, HashSet, VecDeque},
    path::Path,
    sync::{Mutex, OnceLock},
};

/// Turns the events on in a child (`play_launch_interception::jobs`).
pub const ENV: &str = "PLAY_LAUNCH_INTERCEPTION_JOBS";
pub const FILE_NAME: &str = "callbacks.json";

/// The run's real-time nodes, each with the figures its callbacks are judged
/// against (#433).
static EXPECTED: OnceLock<HashMap<String, Figures>> = OnceLock::new();

/// What a node's callbacks are judged against: the figure the response-time
/// analysis charges each, where the model can say (`ros::callback_figures`).
pub type Figures = ros_launch_resolve::ros::callback_figures::NodeFigures;
/// The topics that release a callback of one of them (#393).
static RELEASING: OnceLock<HashSet<String>> = OnceLock::new();
/// The last second's totals, for the Health page.
static ROWS: Mutex<Vec<CallbackUse>> = Mutex::new(Vec::new());

pub fn expect(nodes: HashMap<String, Figures>, releasing: HashSet<String>) {
    let _ = EXPECTED.set(nodes);
    let _ = RELEASING.set(releasing);
}

/// The real-time nodes whose callbacks are reported; `None` when none are
/// (interception off, or no real-time node).
pub fn expected_nodes() -> Option<Vec<String>> {
    let mut nodes: Vec<String> = EXPECTED.get()?.keys().cloned().collect();
    nodes.sort();
    Some(nodes)
}

/// The real-time nodes and the figures their callbacks are judged against;
/// `None` when none are (interception off, or no real-time node).
pub fn expected_figures() -> Option<&'static HashMap<String, Figures>> {
    EXPECTED.get()
}

pub fn latest() -> Vec<CallbackUse> {
    ROWS.lock().unwrap().clone()
}

/// How many messages of one thread are kept for its next callback end, and so
/// the most that are counted in a run.
const SENT_KEPT: usize = 256;

/// The row of an executor's wake-ups that ran no callback (#280).
pub const NOTHING: &str = "no callback (the executor woke up and waited again)";

/// What started a callback (`play_launch_interception::jobs::Trigger`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Trigger {
    Message,
    Timer,
    Request,
    Response,
}

impl Trigger {
    fn from_byte(b: u8) -> Option<Self> {
        Some(match b {
            1 => Self::Message,
            2 => Self::Timer,
            3 => Self::Request,
            4 => Self::Response,
            _ => return None,
        })
    }
}

/// One callback over the run.
#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct CallbackUse {
    pub node: String,
    /// `message on /topic`, `timer`, `request on /service`, or
    /// [`NOTHING`]: the executor's wake-ups that ran no callback (#280). Those
    /// are in no callback's cost, and `cost_max_us` is what one took.
    pub callback: String,
    pub runs: u64,
    pub cpu_mean_us: f64,
    pub cpu_max_us: f64,
    /// The longest run, wall time to the thread's next callback boundary;
    /// `None` when the node's executor has several threads: a thread whose
    /// callback returned waits there on the executor's lock until its next
    /// `rcl_wait`, so the figure is not the callback's (play_launch #202).
    pub elapsed_max_us: Option<f64>,
    /// The most CPU time of a run and the executor's work before it, from the
    /// start of its wait: what `budget_us` is to hold (#280).
    pub cost_max_us: f64,
    pub budget_us: Option<f64>,
    /// Where `budget_us` comes from: a path's execution time, the most of
    /// several, or the node's (#433).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub budget_from: Option<String>,
    /// Whether `budget_us` is what the response-time analysis charges this
    /// callback. Where not, a run over the analysis's figure but under this
    /// one is not seen.
    pub budget_exact: bool,
    /// Runs whose cost was more than `budget_us`: CPU time, so a wait on the
    /// executor's lock is no part of it.
    pub over_budget: u64,
    /// Runs not in `over_budget` that may belong there (#471): with what the
    /// thread's CPU clock may have missed (`cpu_gap`), their cost was more than
    /// `budget_us`. Every other run was within it.
    #[serde(skip_serializing_if = "is_zero")]
    pub may_be_over: u64,
    /// Runs in which the thread gave up the CPU by itself; `None` when the
    /// node's executor has several threads, where that cannot be told.
    pub blocked: Option<u64>,
    /// Topics that release a real-time callback and got more than one message in
    /// a run: the response-time analysis takes one (#393). Not seen: messages
    /// that another thread published, and rclcpp's intra-process ones.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub sent_several: Vec<SentSeveral>,
    /// Topics that release a real-time callback: the least time from a run's
    /// start to a message it sent there, and the messages sent outside any
    /// run (#718). A run's start is its end less its elapsed wall time.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub publish_offsets: Vec<PublishOffset>,
    /// Runs for a message whose place in its sender's order is known, and
    /// those of them that came after a later message's (`order.rs`).
    #[serde(skip_serializing_if = "is_zero")]
    pub order_judged: u64,
    #[serde(skip_serializing_if = "is_zero")]
    pub out_of_order: u64,
    /// Runs for a stamped message whose place was not known: its stamp was
    /// published twice or by nobody play_launch sees, or the run ended first.
    #[serde(skip_serializing_if = "is_zero")]
    pub order_unjudged: u64,
    /// Of those, from a sender that may be one play_launch no longer remembers.
    #[serde(skip_serializing_if = "is_zero")]
    pub order_forgotten: u64,
    /// Events of the run were lost, so its takes and publishes are not all known.
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub order_lost: bool,
    /// The longest of those: elapsed and CPU time; `None` with `blocked`.
    pub blocked_longest_us: Option<f64>,
    pub blocked_longest_cpu_us: Option<f64>,
}

fn is_zero(n: &u64) -> bool {
    *n == 0
}

/// A topic that releases a real-time callback, as a callback published on
/// it (#718).
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize)]
pub struct PublishOffset {
    pub topic: String,
    /// The least, over the runs that sent there; `None` where every message
    /// was outside a run.
    pub least_ns: Option<u64>,
    /// Messages the thread sent after its last callback ended and before the
    /// next run started: in no run of a callback.
    pub outside: u64,
}

/// A topic a callback published more than one message on in a run.
#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct SentSeveral {
    pub topic: String,
    /// Runs in which it did.
    pub runs: u64,
    /// The most messages in one run.
    pub most: u32,
}

#[derive(Debug, Default)]
struct Totals {
    runs: u64,
    cpu_ns: u64,
    cpu_max: u64,
    cost_max: u64,
    elapsed_max: u64,
    /// Runs whose cost was more than each of the node's figures, by figure
    /// (ns): which one is this callback's is decided when it is named.
    over: BTreeMap<u64, u64>,
    /// As `over`: runs that may have been over the figure ([`CallbackUse::may_be_over`]).
    unsure: BTreeMap<u64, u64>,
    blocked: u64,
    blocked_longest: (u64, u64),
    /// By topic hash: runs that sent several messages, and the most in one.
    several: BTreeMap<u64, (u64, u32)>,
    /// By topic hash: the least time from a run's start to a message it
    /// sent (#718).
    least_offset: BTreeMap<u64, u64>,
    /// By topic hash: messages the thread sent since its last callback ended
    /// and before this run started, so in no run of a callback (#718).
    outside: BTreeMap<u64, u64>,
}

#[derive(Debug, Default)]
pub(super) struct JobBook {
    by_callback: HashMap<(usize, u64, u8), Totals>,
    /// Wake-ups of each ring's process that ran no callback.
    empty: HashMap<usize, Totals>,
    /// Rings whose process has an executor with several threads.
    shared: HashSet<usize>,
    /// The last messages of each thread since a callback of it ended: topic
    /// hash and time.
    sent: HashMap<(usize, u32), VecDeque<(u64, u64)>>,
}

/// What an rcl id in an event stands for.
#[derive(Debug, Clone, Default)]
pub(super) struct Entity {
    /// The process's model key.
    pub member: String,
    /// The node that created it.
    pub node: Option<String>,
    /// Its topic or service.
    pub name: Option<String>,
    /// Of a subscription: whether it took messages in the order sent.
    pub order: super::order::Order,
}

/// The real-time node a callback belongs to. A process with one node is known
/// by its model key, whatever the node calls itself; in a container the node
/// that created the entity decides, and a timer's is not known.
fn node_of<'a>(
    expected: &'a HashMap<String, Figures>,
    member: &str,
    owner: Option<&String>,
) -> Option<(String, &'a Figures)> {
    if let Some(o) = owner
        && let Some(b) = expected.get(o)
    {
        return Some((o.clone(), b));
    }
    expected.get(member).map(|b| (member.to_string(), b))
}

/// The name of a topic that releases a real-time callback.
fn releasing(topics: &HashMap<u64, String>, hash: u64) -> Option<String> {
    let name = topics.get(&hash)?;
    RELEASING.get()?.contains(name).then(|| name.clone())
}

impl JobBook {
    /// `node` created the entity that started the callback, when known.
    pub(super) fn observe(
        &mut self,
        ring: usize,
        member: &str,
        node: Option<&String>,
        e: &InterceptionEvent,
    ) {
        let figures: Vec<u64> = EXPECTED
            .get()
            .and_then(|x| node_of(x, member, node))
            .map(|n| n.1.all_ns().into_iter().collect())
            .unwrap_or_default();
        self.add(ring, e, &figures, cpu_gap::of_host());
    }

    /// A thread of `ring` published a message.
    pub(super) fn published(&mut self, ring: usize, e: &InterceptionEvent) {
        let sent = self.sent.entry((ring, e.tid)).or_default();
        // A thread that runs no callback never clears them.
        if sent.len() == SENT_KEPT {
            sent.pop_front();
        }
        sent.push_back((e.topic_hash, e.monotonic_ns));
    }

    /// An executor of `ring` woke up and waits again, with no callback (#280).
    pub(super) fn woken_for_nothing(&mut self, ring: usize, e: &InterceptionEvent) {
        let t = self.empty.entry(ring).or_default();
        t.runs += 1;
        t.cpu_ns += e.cpu_ns;
        t.cpu_max = t.cpu_max.max(e.cpu_ns);
    }

    fn add(&mut self, ring: usize, e: &InterceptionEvent, figures: &[u64], gap: Option<CpuGap>) {
        let elapsed = e.topic_hash;
        let start = e.monotonic_ns.saturating_sub(elapsed);
        let mut each: BTreeMap<u64, u32> = BTreeMap::new();
        let mut offsets: Vec<(u64, u64)> = Vec::new();
        let mut outside: Vec<u64> = Vec::new();
        for (topic, at) in self.sent.entry((ring, e.tid)).or_default().drain(..) {
            if at >= start {
                *each.entry(topic).or_default() += 1;
                offsets.push((topic, at - start));
            } else {
                outside.push(topic);
            }
        }
        let t = self
            .by_callback
            .entry((ring, e.handle, e._pad[0]))
            .or_default();
        for (topic, offset) in offsets {
            let least = t.least_offset.entry(topic).or_insert(offset);
            *least = (*least).min(offset);
        }
        for topic in outside {
            *t.outside.entry(topic).or_default() += 1;
        }
        t.runs += 1;
        t.cpu_ns += e.cpu_ns;
        t.cpu_max = t.cpu_max.max(e.cpu_ns);
        t.elapsed_max = t.elapsed_max.max(elapsed);
        let cost = e.cpu_ns + u64::from(e.stamp_nanosec);
        t.cost_max = t.cost_max.max(cost);
        let shortfall = gap.map_or(0, |g| g.shortfall(e));
        for &f in figures {
            *t.over.entry(f).or_default() += u64::from(cost > f);
            let unsure = cost.saturating_add(shortfall) > f;
            *t.unsure.entry(f).or_default() += u64::from(cost <= f && unsure);
        }
        for (topic, n) in each.into_iter().filter(|(_, n)| *n > 1) {
            let (runs, most) = t.several.entry(topic).or_default();
            *runs += 1;
            *most = n.max(*most);
        }
        // The low 16 bits: times the thread gave up the CPU (the high 16 are
        // the pick, #234).
        if e.stamp_sec as u32 & 0xFFFF > 0 {
            t.blocked += 1;
            t.blocked_longest = t.blocked_longest.max((elapsed, e.cpu_ns));
        }
        if e._pad[1] & 1 != 0 {
            self.shared.insert(ring);
        }
    }

    fn rows(
        &self,
        expected: &HashMap<String, Figures>,
        entity: &dyn Fn(usize, u64) -> Entity,
        releasing: &dyn Fn(u64) -> Option<String>,
    ) -> Vec<CallbackUse> {
        let us = |ns: u64| ns as f64 / 1e3;
        // A topic also releases a real-time callback where this run saw a
        // message on it start one (#575: the model no longer guesses a
        // subscriber from a launch remap, and the run shows it as a fact).
        let observed: HashMap<u64, String> = self
            .by_callback
            .keys()
            .filter_map(|&(ring, id, trigger)| {
                if Trigger::from_byte(trigger)? != Trigger::Message {
                    return None;
                }
                let e = entity(ring, id);
                node_of(expected, &e.member, e.node.as_ref())?;
                let name = e.name?;
                Some((crate::runtime_enforcement::fnv1a(name.as_bytes()), name))
            })
            .collect();
        let mut out: Vec<CallbackUse> = self
            .by_callback
            .iter()
            .filter_map(|(&(ring, id, trigger), t)| {
                let e = entity(ring, id);
                let (node, figures) = node_of(expected, &e.member, e.node.as_ref())?;
                let name = e.name.as_deref().unwrap_or("(unknown)");
                let callback = match Trigger::from_byte(trigger)? {
                    Trigger::Message => format!("message on {name}"),
                    Trigger::Timer => "timer".into(),
                    Trigger::Request => format!("request on {name}"),
                    Trigger::Response => format!("response from {name}"),
                };
                // A message or call whose name is not known is judged as one
                // no path names; a timer has no name.
                let figure = if e.name.is_some() || callback == "timer" {
                    figures.of_callback(&callback)
                } else {
                    figures.other.clone()
                };
                // Wall time in a process with several executor threads holds
                // the wait on the executor's lock (play_launch #202).
                let own = !self.shared.contains(&ring);
                Some(CallbackUse {
                    node,
                    callback,
                    runs: t.runs,
                    cpu_mean_us: us(t.cpu_ns) / t.runs as f64,
                    cpu_max_us: us(t.cpu_max),
                    elapsed_max_us: own.then(|| us(t.elapsed_max)),
                    cost_max_us: us(t.cost_max),
                    budget_us: figure.as_ref().map(|f| us(f.ns)),
                    budget_exact: figure.as_ref().is_some_and(|f| f.exact),
                    over_budget: figure
                        .as_ref()
                        .and_then(|f| t.over.get(&f.ns))
                        .copied()
                        .unwrap_or(0),
                    sent_several: t
                        .several
                        .iter()
                        .filter_map(|(&topic, &(runs, most))| {
                            let topic =
                                releasing(topic).or_else(|| observed.get(&topic).cloned())?;
                            Some(SentSeveral { topic, runs, most })
                        })
                        .collect(),
                    publish_offsets: t
                        .least_offset
                        .keys()
                        .chain(t.outside.keys())
                        .collect::<std::collections::BTreeSet<_>>()
                        .into_iter()
                        .filter_map(|&hash| {
                            let topic = releasing(hash).or_else(|| observed.get(&hash).cloned())?;
                            Some(PublishOffset {
                                topic,
                                least_ns: t.least_offset.get(&hash).copied(),
                                outside: t.outside.get(&hash).copied().unwrap_or(0),
                            })
                        })
                        .collect(),
                    order_judged: e.order.judged,
                    out_of_order: e.order.out,
                    order_unjudged: e.order.unjudged,
                    order_forgotten: e.order.forgotten,
                    order_lost: e.order.lost,
                    may_be_over: figure
                        .as_ref()
                        .and_then(|f| t.unsure.get(&f.ns))
                        .copied()
                        .unwrap_or(0),
                    budget_from: figure.map(|f| f.from),
                    blocked: own.then_some(t.blocked),
                    blocked_longest_us: own.then(|| us(t.blocked_longest.0)),
                    blocked_longest_cpu_us: own.then(|| us(t.blocked_longest.1)),
                })
            })
            .collect();
        // By process: in a container no node of it is to blame.
        out.extend(self.empty.iter().filter_map(|(&ring, t)| {
            let member = entity(ring, 0).member;
            let own = expected.contains_key(&member);
            let holds = || {
                self.by_callback.keys().any(|&(r, id, _)| {
                    let e = entity(r, id);
                    r == ring && node_of(expected, &e.member, e.node.as_ref()).is_some()
                })
            };
            (own || holds()).then(|| CallbackUse {
                node: member,
                callback: NOTHING.into(),
                runs: t.runs,
                cpu_mean_us: us(t.cpu_ns) / t.runs as f64,
                cpu_max_us: us(t.cpu_max),
                cost_max_us: us(t.cpu_max),
                ..Default::default()
            })
        }));
        out.sort_by(|a, b| {
            (&a.node, &a.callback)
                .cmp(&(&b.node, &b.callback))
                .then(b.runs.cmp(&a.runs))
        });
        out
    }

    /// Once a second, for the Health page. `topics`: names by hash.
    pub(super) fn publish(
        &self,
        entity: &dyn Fn(usize, u64) -> Entity,
        topics: &HashMap<u64, String>,
    ) {
        if let Some(expected) = EXPECTED.get()
            && !self.by_callback.is_empty()
        {
            *ROWS.lock().unwrap() = self.rows(expected, entity, &|t| releasing(topics, t));
        }
    }

    pub(super) fn write(
        &self,
        dir: &Path,
        entity: &dyn Fn(usize, u64) -> Entity,
        topics: &HashMap<u64, String>,
    ) -> eyre::Result<()> {
        if let Some(expected) = EXPECTED.get()
            && !self.by_callback.is_empty()
        {
            let rows = self.rows(expected, entity, &|t| releasing(topics, t));
            std::fs::write(dir.join(FILE_NAME), serde_json::to_vec_pretty(&rows)?)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::interception::EventKind;
    use ros_launch_resolve::ros::callback_figures::Figure;

    /// A node with one figure, `ns`, for every callback.
    fn one(ns: u64) -> Figures {
        Figures {
            other: Some(Figure {
                ns,
                from: "the node's `budget`".into(),
                exact: true,
            }),
            ..Default::default()
        }
    }

    fn job(
        id: u64,
        trigger: u8,
        cpu: u64,
        elapsed: u64,
        gave_up: i32,
        shared: u8,
    ) -> InterceptionEvent {
        InterceptionEvent {
            kind: EventKind::JobEnd,
            _pad: [trigger, shared, 0],
            topic_hash: elapsed,
            stamp_sec: gave_up,
            stamp_nanosec: 0,
            handle: id,
            monotonic_ns: 1,
            cpu_ns: cpu,
            tid: 1,
            payload_bytes: 0,
            recv_ns: 0,
        }
    }

    /// #471: a run may have been over its budget when what its clock may have
    /// missed takes it there, and only on a host whose clock misses time.
    #[test]
    fn a_run_that_may_have_been_over_its_budget_is_counted() {
        let entity = |_: usize, _: u64| Entity {
            member: "/n".into(),
            ..Default::default()
        };
        let row = |gap| {
            let mut book = JobBook::default();
            // No switch; two stretches past the budget by the ticks, but not
            // by the wall; past it by both; over it by the CPU time itself.
            for (cpu, elapsed, flags) in
                [(200, 300, 0), (200, 249, 4), (200, 300, 4), (260, 300, 4)]
            {
                book.add(0, &job(7, 2, cpu, elapsed, 0, flags), &[250], gap);
            }
            let r = book.rows(
                &HashMap::from([("/n".to_string(), one(250))]),
                &entity,
                &|_| None,
            );
            assert!(r[0].blocked.is_some(), "not a multi-threaded process");
            (r[0].runs, r[0].over_budget, r[0].may_be_over)
        };
        let tick_ns = Some(40);
        assert_eq!(row(Some(CpuGap { tick_ns })), (4, 1, 1));
        assert_eq!(row(None), (4, 1, 0));
    }

    /// #575: a topic on which this run saw a message start a real-time
    /// callback releases one, though the model names no reader (it no
    /// longer guesses one from a launch remap). Without that callback, the
    /// same two messages are counted against nothing.
    #[test]
    fn a_topic_the_run_saw_release_a_callback_counts() {
        let expected = HashMap::from([("/n".to_string(), Figures::default())]);
        let entity = |_: usize, id: u64| Entity {
            member: "/n".into(),
            name: (id == 8).then(|| "/obs".to_string()),
            ..Default::default()
        };
        let obs = crate::runtime_enforcement::fnv1a(b"/obs");
        let run = |read: bool| {
            let mut b = JobBook::default();
            for at in [110, 120] {
                b.published(
                    0,
                    &InterceptionEvent {
                        kind: EventKind::Publish,
                        topic_hash: obs,
                        tid: 1,
                        monotonic_ns: at,
                        ..job(0, 0, 0, 0, 0, 0)
                    },
                );
            }
            // The timer's run, 100 to 200, sent both.
            b.add(
                0,
                &InterceptionEvent {
                    monotonic_ns: 200,
                    ..job(7, 2, 1, 100, 0, 0)
                },
                &[],
                None,
            );
            if read {
                // A message on /obs starts the node's other callback.
                b.add(
                    1,
                    &InterceptionEvent {
                        monotonic_ns: 300,
                        tid: 2,
                        ..job(8, 1, 1, 10, 0, 0)
                    },
                    &[],
                    None,
                );
            }
            let rows = b.rows(&expected, &entity, &|_| None);
            rows.into_iter()
                .find(|r| r.callback == "timer")
                .unwrap()
                .sent_several
        };
        assert_eq!(
            run(true),
            [SentSeveral {
                topic: "/obs".into(),
                runs: 1,
                most: 2
            }]
        );
        assert_eq!(run(false), []);
    }

    /// #393: messages count for the run they were published in, by thread and
    /// by topic, and only on topics that release a real-time callback.
    #[test]
    fn several_messages_in_one_run_are_counted() {
        let expected = HashMap::from([("/n".to_string(), Figures::default())]);
        let entity = |_: usize, _: u64| Entity {
            member: "/n".into(),
            ..Default::default()
        };
        let topics = |h: u64| (h != 99).then(|| format!("/t{h}"));
        let sent = |tid, topic_hash, at| InterceptionEvent {
            kind: EventKind::Publish,
            topic_hash,
            tid,
            monotonic_ns: at,
            ..job(0, 0, 0, 0, 0, 0)
        };
        let ends = |at, elapsed| InterceptionEvent {
            monotonic_ns: at,
            ..job(7, 2, 1, elapsed, 0, 0)
        };
        let mut b = JobBook::default();
        // Before the thread's first callback, as a node starts.
        b.published(0, &sent(1, 5, 10));
        b.published(0, &sent(1, 5, 20));
        b.add(0, &ends(100, 50), &[], None);
        // Between callbacks, then one message on each of two topics.
        b.published(0, &sent(1, 5, 110));
        b.published(0, &sent(1, 5, 160));
        b.published(0, &sent(1, 6, 170));
        b.add(0, &ends(200, 50), &[], None);
        assert_eq!(b.rows(&expected, &entity, &topics)[0].sent_several, []);
        // Another thread's message is not this callback's.
        b.published(0, &sent(1, 5, 260));
        b.published(0, &sent(2, 5, 265));
        b.add(0, &ends(300, 50), &[], None);
        assert_eq!(b.rows(&expected, &entity, &topics)[0].sent_several, []);
        // Three, then two, and a topic nothing real-time reads.
        for at in [360, 370, 380] {
            b.published(0, &sent(1, 5, at));
            b.published(0, &sent(1, 99, at));
        }
        b.add(0, &ends(400, 50), &[], None);
        b.published(0, &sent(1, 5, 460));
        b.published(0, &sent(1, 5, 470));
        b.add(0, &ends(500, 50), &[], None);
        let rows = b.rows(&expected, &entity, &topics);
        assert_eq!(rows[0].runs, 5);
        assert_eq!(
            rows[0].sent_several,
            [SentSeveral {
                topic: "/t5".into(),
                runs: 2,
                most: 3
            }]
        );
    }

    /// #718: the least time from a run's start to a message it sent, by
    /// topic, and the messages sent outside any run (before the thread's
    /// first callback, or between two). A run's start is its end less its
    /// elapsed time; another thread's message and a topic nothing real-time
    /// reads are not counted.
    #[test]
    fn publish_offsets_are_counted_from_the_runs_start() {
        let expected = HashMap::from([("/n".to_string(), Figures::default())]);
        let entity = |_: usize, _: u64| Entity {
            member: "/n".into(),
            ..Default::default()
        };
        let topics = |h: u64| (h != 99).then(|| format!("/t{h}"));
        let sent = |tid, topic_hash, at| InterceptionEvent {
            kind: EventKind::Publish,
            topic_hash,
            tid,
            monotonic_ns: at,
            ..job(0, 0, 0, 0, 0, 0)
        };
        let ends = |at, elapsed| InterceptionEvent {
            monotonic_ns: at,
            ..job(7, 2, 1, elapsed, 0, 0)
        };
        let mut b = JobBook::default();
        // Before the first run: outside. The run [50, 100]: at 80, so 30.
        b.published(0, &sent(1, 5, 10));
        b.published(0, &sent(1, 5, 80));
        b.add(0, &ends(100, 50), &[], None);
        // The run [150, 200]: at its start (0) on /t6, at 190 (40) on /t5;
        // another thread's and a topic nothing real-time reads are not
        // counted.
        b.published(0, &sent(1, 6, 150));
        b.published(0, &sent(1, 5, 190));
        b.published(0, &sent(2, 5, 160));
        b.published(0, &sent(1, 99, 151));
        b.add(0, &ends(200, 50), &[], None);
        let rows = b.rows(&expected, &entity, &topics);
        assert_eq!(
            rows[0].publish_offsets,
            [
                PublishOffset {
                    topic: "/t5".into(),
                    least_ns: Some(30),
                    outside: 1
                },
                PublishOffset {
                    topic: "/t6".into(),
                    least_ns: Some(0),
                    outside: 0
                }
            ]
        );
    }

    /// #433: each callback is judged against its own figure. The watchdog's
    /// timer (0.137 ms) overruns at 0.5 ms; the same 0.5 ms is within the
    /// brake's message callback (3.256 ms). Judged against the node's
    /// longest, as before, neither would be reported.
    #[test]
    fn each_callback_is_judged_against_its_own_figure() {
        let figure = |ns, from: &str, exact| Figure {
            ns,
            from: from.into(),
            exact,
        };
        let brake = Figures {
            timer: Some(figure(137_000, "path `emergency_stop`", true)),
            topics: [("/cmd".to_string(), figure(3_256_000, "path `brake`", true))].into(),
            other: Some(figure(3_256_000, "the node's longest of 2 figures", false)),
            has_other: false,
        };
        let figures: Vec<u64> = brake.all_ns().into_iter().collect();
        let expected = HashMap::from([("/brake".to_string(), brake)]);
        let entity = |_: usize, id: u64| Entity {
            member: "/brake".into(),
            name: match id {
                1 => Some("/cmd".into()),
                3 => Some("/reset".into()),
                _ => None,
            },
            ..Default::default()
        };
        let mut b = JobBook::default();
        for id_trigger in [(1, 1), (2, 2), (3, 3)] {
            b.add(
                0,
                &job(id_trigger.0, id_trigger.1, 500_000, 500_000, 0, 0),
                &figures,
                None,
            );
        }
        let rows = b.rows(&expected, &entity, &|_| None);
        let of = |c: &str| rows.iter().find(|r| r.callback == c).unwrap();
        let timer = of("timer");
        assert_eq!((timer.budget_us, timer.over_budget), (Some(137.0), 1));
        assert_eq!(timer.budget_from.as_deref(), Some("path `emergency_stop`"));
        assert!(timer.budget_exact);
        let cmd = of("message on /cmd");
        assert_eq!(
            (cmd.budget_us, cmd.over_budget, cmd.budget_exact),
            (Some(3256.0), 0, true)
        );
        // A request no path names: the node's longest, which is named as
        // not what the analysis charges.
        let reset = of("request on /reset");
        assert_eq!(
            (reset.budget_us, reset.over_budget, reset.budget_exact),
            (Some(3256.0), 0, false)
        );
    }

    #[test]
    fn only_a_real_time_nodes_callbacks_are_listed_under_its_name() {
        let expected = HashMap::from([
            ("/c/a".to_string(), one(5_000)),
            ("/n".into(), Figures::default()),
        ]);
        let entity = |ring: usize, id: u64| Entity {
            member: ["/c", "/n"][ring].into(),
            node: match id {
                7 => Some("/c/a".into()),
                8 => Some("/c/b".into()),
                _ => None,
            },
            name: Some("/scan".into()),
            order: Default::default(),
        };
        let mut b = JobBook::default();
        b.add(0, &job(7, 1, 4_000, 4_000, 0, 0), &[5_000], None);
        b.add(0, &job(7, 1, 6_000, 90_000, 2, 0), &[5_000], None);
        // #234: a pick in the high 16 bits is no giving up of the CPU.
        b.add(0, &job(7, 1, 1_000, 1_000, 5 << 16, 0), &[5_000], None);
        // Not real-time, and a timer whose node is unknown.
        b.add(0, &job(8, 1, 1, 1, 0, 0), &[], None);
        b.add(0, &job(9, 2, 1, 1, 0, 0), &[], None);
        // A plain node: its timer is its own; several threads.
        b.add(1, &job(9, 2, 1_000, 2_000, 1, 1), &[], None);
        // #280: a wake-up with no callback is listed under its process, and
        // is no run of any callback.
        for cpu in [3_000, 9_000] {
            b.woken_for_nothing(0, &job(0, 0, cpu, 0, 0, 0));
        }
        let mut rows = b.rows(&expected, &entity, &|_| None);
        assert_eq!(rows.len(), 3, "{rows:?}");
        let empty = rows.remove(0);
        assert_eq!((&empty.node[..], &empty.callback[..]), ("/c", NOTHING));
        assert_eq!((empty.runs, empty.cost_max_us), (2, 9.0));
        assert_eq!(
            (&rows[0].node[..], &rows[0].callback[..]),
            ("/c/a", "message on /scan")
        );
        assert_eq!(
            (rows[0].runs, rows[0].over_budget, rows[0].blocked),
            (3, 1, Some(1))
        );
        assert_eq!(
            (rows[0].cpu_max_us, rows[0].blocked_longest_us),
            (6.0, Some(90.0))
        );
        assert_eq!(rows[0].elapsed_max_us, Some(90.0));
        // Several threads: no wall-time figure, which holds the wait on the
        // executor's lock; the CPU time stays.
        assert_eq!(
            (
                &rows[1].callback[..],
                rows[1].blocked,
                rows[1].elapsed_max_us,
                rows[1].blocked_longest_us,
                rows[1].cpu_max_us
            ),
            ("timer", None, None, None, 1.0)
        );
    }
}
