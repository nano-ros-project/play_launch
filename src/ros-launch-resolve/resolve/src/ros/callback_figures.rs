//! What each callback of a real-time node is judged against at run time
//! (#433): the execution time the response-time analysis charges it, where
//! the model can say which that is.
//!
//! The analysis (`sched_loader::Costs::callback`) charges a callback the
//! most of the figures of the paths it runs, and a callback that runs no
//! path the node's own `budget`. A run sees a callback by what started it: a
//! timer, a message on a topic, a request or a response. So:
//!
//! - a message callback runs the paths whose input is its subscription, and
//!   is judged against the most of their `execution.path_exec_ms`: what the
//!   analysis charges it;
//! - a timer callback: a run does not tell a node's timers apart, so it is
//!   judged against the most of the node's timer paths. That is what the
//!   analysis charges only where they are one figure;
//! - any other callback is judged against the node's longest figure, which is
//!   its own `budget` only where the node has one figure: the model does not
//!   carry `budget` apart from the paths' figures.
//!
//! A judgement that is not what the analysis charges is named, never
//! counted as monitoring the premise.

use ros_launch_manifest_model::SystemModel;
use ros_launch_manifest_sched::EffectiveTrigger;
use std::collections::{BTreeMap, BTreeSet};

/// The figure a callback is judged against.
#[derive(Debug, Clone, PartialEq)]
pub struct Figure {
    /// ns.
    pub ns: u64,
    /// Where it comes from, for a reader: "path `brake`", "the most of
    /// paths `a`, `b`", "the node's longest of 3 figures".
    pub from: String,
    /// Whether it is what the response-time analysis charges the callback.
    pub exact: bool,
}

/// The figures of one node's callbacks.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct NodeFigures {
    /// A timer callback.
    pub timer: Option<Figure>,
    /// A message callback, by topic.
    pub topics: BTreeMap<String, Figure>,
    /// Any other callback: a request, a response, or a message no path takes.
    pub other: Option<Figure>,
    /// Whether the model names a callback of the node that runs no path: a
    /// service or action of its, or a subscription no path takes.
    pub has_other: bool,
}

impl NodeFigures {
    /// Whether every callback the model names is judged against exactly what
    /// the analysis charges it.
    pub fn exact(&self) -> bool {
        self.timer.as_ref().is_none_or(|f| f.exact)
            && self.topics.values().all(|f| f.exact)
            && (!self.has_other || self.other.as_ref().is_none_or(|f| f.exact))
    }

    /// The figure for a timer callback.
    pub fn of_timer(&self) -> Option<&Figure> {
        self.timer.as_ref().or(self.other.as_ref())
    }

    pub fn of_message(&self, topic: &str) -> Option<&Figure> {
        self.topics.get(topic).or(self.other.as_ref())
    }

    /// The figure for a callback as `callbacks.json` names it: `timer`,
    /// `message on <topic>`, `request on <service>`, `response from
    /// <service>`.
    pub fn of_callback(&self, callback: &str) -> Option<&Figure> {
        if callback == "timer" {
            self.of_timer()
        } else if let Some(topic) = callback.strip_prefix("message on ") {
            self.of_message(topic)
        } else {
            self.other.as_ref()
        }
    }

    /// Every figure, each once, in ns.
    pub fn all_ns(&self) -> BTreeSet<u64> {
        self.timer
            .iter()
            .chain(self.topics.values())
            .chain(self.other.iter())
            .map(|f| f.ns)
            .collect()
    }
}

fn node_of(key: &str) -> Option<&str> {
    key.rsplit_once('/').map(|(n, _)| n)
}

fn ns(ms: f64) -> u64 {
    (ms * 1e6).round() as u64
}

fn names(paths: &[&str]) -> String {
    paths
        .iter()
        .map(|p| format!("`{p}`"))
        .collect::<Vec<_>>()
        .join(", ")
}

/// The figures of `node`'s callbacks. `path_exec_ms` is the model's
/// `execution.path_exec_ms` (or the plan's, before the model is built);
/// `longest` the node's task `budget`, ns; `reserved` whether it runs under
/// `SCHED_DEADLINE`, which keeps the task's `budget` for every callback.
pub fn of_node(
    model: &SystemModel,
    path_exec_ms: &BTreeMap<String, f64>,
    node: &str,
    longest: Option<u64>,
    reserved: bool,
) -> NodeFigures {
    let paths: Vec<(&str, &ros_launch_manifest_model::PathContract)> = model
        .contracts
        .node_paths
        .iter()
        .filter(|(k, _)| node_of(k) == Some(node))
        .map(|(k, p)| (k.rsplit_once('/').unwrap().1, p))
        .collect();
    let figure_of = |path: &str| path_exec_ms.get(&format!("{node}/{path}")).copied();
    let own_figures: BTreeSet<u64> = paths
        .iter()
        .filter_map(|(p, _)| figure_of(p).map(ns))
        .collect();
    // A model from before v0.3.72, or one resolved without a platform file,
    // has no figure for a path: then nothing tells the node's figures apart.
    let unstated = !paths.is_empty() && own_figures.is_empty();
    let figures: BTreeSet<u64> = own_figures.iter().copied().chain(longest).collect();
    let subscribed: BTreeSet<&str> = model
        .structure
        .topics
        .values()
        .flat_map(|t| &t.subscribers)
        .filter(|e| node_of(e) == Some(node))
        .map(String::as_str)
        .collect();
    let taken: BTreeSet<&str> = paths
        .iter()
        .flat_map(|(_, p)| &p.input)
        .map(String::as_str)
        .collect();
    let served = model
        .structure
        .services
        .values()
        .chain(model.structure.actions.values())
        .flat_map(|s| s.server.iter().chain(&s.client))
        .any(|e| node_of(e) == Some(node));
    let has_other = served || subscribed.iter().any(|e| !taken.contains(e));
    let other = longest.map(|ns| Figure {
        ns,
        from: if reserved {
            "the node's reservation".to_string()
        } else if unstated {
            "the node's longest figure; the model states none for a path".to_string()
        } else if figures.len() > 1 {
            format!("the node's longest of {} figures", figures.len())
        } else {
            "the node's `budget`".to_string()
        },
        exact: reserved || (!unstated && figures.len() <= 1),
    });
    if reserved || unstated {
        return NodeFigures {
            timer: None,
            topics: BTreeMap::new(),
            other,
            has_other: has_other || !paths.is_empty(),
        };
    }
    // The most of `of`'s figures; `None` when one has none.
    let most = |of: &[&str], exact_if_one: bool| -> Option<Figure> {
        let each: Vec<u64> = of
            .iter()
            .map(|p| figure_of(p).map(ns))
            .collect::<Option<_>>()?;
        let distinct: BTreeSet<u64> = each.iter().copied().collect();
        Some(Figure {
            ns: *distinct.last()?,
            from: if of.len() == 1 {
                format!("path {}", names(of))
            } else {
                format!("the most of paths {}", names(of))
            },
            exact: !exact_if_one || distinct.len() == 1,
        })
    };
    let timed: Vec<&str> = paths
        .iter()
        .filter(|(_, p)| matches!(p.trigger, Some(EffectiveTrigger::Timer { .. })))
        .map(|(n, _)| *n)
        .collect();
    let timer = if timed.is_empty() {
        None
    } else {
        most(&timed, true).map(|mut f| {
            if !f.exact {
                f.from = format!(
                    "the most of timer paths {}: a run does not tell the node's timers apart",
                    names(&timed)
                );
            }
            f
        })
    };
    let mut topics = BTreeMap::new();
    for (topic, wiring) in &model.structure.topics {
        let eps: BTreeSet<&str> = wiring
            .subscribers
            .iter()
            .filter(|e| node_of(e) == Some(node))
            .map(String::as_str)
            .collect();
        if eps.is_empty() {
            continue;
        }
        let of: Vec<&str> = paths
            .iter()
            .filter(|(_, p)| p.input.iter().any(|i| eps.contains(i.as_str())))
            .map(|(n, _)| *n)
            .collect();
        if let Some(f) = (!of.is_empty()).then(|| most(&of, false)).flatten() {
            topics.insert(topic.clone(), f);
        }
    }
    NodeFigures {
        timer,
        topics,
        other,
        has_other,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// /n takes /cmd in two paths (brake 3.256 ms, stop 0.137 ms), has a
    /// timer path (watch 0.137 ms) and serves /reset.
    const MODEL: &str = "meta:
  version: 7
structure:
  topics:
    /cmd: { type: t, sub: [/n/cmd] }
    /log: { type: t, sub: [/n/log] }
  services:
    /reset: { type: s, server: [/n/reset] }
contracts:
  node_paths:
    /n/brake: { input: [/n/cmd], output: [] }
    /n/stop: { input: [/n/cmd], output: [] }
    /n/watch: { output: [], trigger: { kind: timer, value: { rate_hz: 100.0 } } }
execution:
  path_exec_ms: { /n/brake: 3.256, /n/stop: 0.137, /n/watch: 0.137 }
";

    fn model(text: &str) -> SystemModel {
        SystemModel::from_yaml_str(text).unwrap()
    }

    fn of(m: &SystemModel, reserved: bool) -> NodeFigures {
        of_node(
            m,
            &m.execution.path_exec_ms,
            "/n",
            Some(3_256_000),
            reserved,
        )
    }

    /// A message callback is judged against the most of the paths it runs,
    /// which is what the analysis charges it; a timer against its path.
    #[test]
    fn a_callback_is_judged_against_what_the_analysis_charges_it() {
        let f = of(&model(MODEL), false);
        let cmd = f.of_callback("message on /cmd").unwrap();
        assert_eq!((cmd.ns, cmd.exact), (3_256_000, true));
        assert_eq!(cmd.from, "the most of paths `brake`, `stop`");
        let timer = f.of_callback("timer").unwrap();
        assert_eq!((timer.ns, timer.exact), (137_000, true));
        assert_eq!(timer.from, "path `watch`");
    }

    /// A request, and a message no path takes, have the node's longest; with
    /// two figures that is not the node's own `budget`, so it is named and
    /// the node is not judged exactly.
    #[test]
    fn a_callback_no_path_names_has_the_longest_and_is_not_exact() {
        let f = of(&model(MODEL), false);
        for callback in ["request on /reset", "message on /log", "response from /x"] {
            let o = f.of_callback(callback).unwrap();
            assert_eq!((o.ns, o.exact), (3_256_000, false), "{callback}");
            assert_eq!(o.from, "the node's longest of 2 figures");
        }
        assert!(f.has_other);
        assert!(!f.exact());
        // Without /reset and /log, every callback the model names is exact.
        let alone = MODEL
            .replace("    /log: { type: t, sub: [/n/log] }\n", "")
            .replace(
                "  services:\n    /reset: { type: s, server: [/n/reset] }\n",
                "",
            );
        let f = of(&model(&alone), false);
        assert!(!f.has_other);
        assert!(f.exact());
    }

    /// Timers a run cannot tell apart, with different figures, are judged
    /// against the most of them, which is not exact.
    #[test]
    fn timers_with_different_figures_are_not_exact() {
        let two = MODEL
            .replace(
                "    /n/watch:",
                "    /n/beat: { output: [], trigger: { kind: timer, value: { rate_hz: 10.0 } } }\n    /n/watch:",
            )
            .replace("/n/watch: 0.137 }", "/n/watch: 0.137, /n/beat: 2.0 }");
        let f = of(&model(&two), false);
        let timer = f.of_callback("timer").unwrap();
        assert_eq!((timer.ns, timer.exact), (2_000_000, false));
        assert!(
            timer.from.contains("does not tell the node's timers apart"),
            "{}",
            timer.from
        );
    }

    /// A reservation keeps the task's `budget` for every callback; a model
    /// with no figure for a path (before ros-contract v0.3.72) judges every
    /// callback against the node's longest, and says so.
    #[test]
    fn a_reservation_and_an_older_model_judge_by_the_node() {
        let f = of(&model(MODEL), true);
        assert!(f.topics.is_empty() && f.timer.is_none());
        let o = f.of_callback("message on /cmd").unwrap();
        assert_eq!(
            (o.ns, o.exact, &o.from[..]),
            (3_256_000, true, "the node's reservation")
        );
        let old = model(MODEL);
        let f = of_node(&old, &BTreeMap::new(), "/n", Some(3_256_000), false);
        let o = f.of_callback("timer").unwrap();
        assert_eq!((o.ns, o.exact), (3_256_000, false));
        assert!(o.from.contains("the model states none"), "{}", o.from);
        assert!(!f.exact());
    }
}
