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
//!   is judged against the most of their `execution.path_exec_ms`. That is
//!   what the analysis charges it where the node has one subscription to
//!   the topic, or its subscriptions' figures are equal;
//! - a timer callback: a run does not tell a node's timers apart, so it is
//!   judged against the most of the node's timer paths. That is what the
//!   analysis charges only where they are one figure and every timer path
//!   states one;
//! - any other callback is judged against the node's longest figure. The
//!   analysis charges it the node's own `budget`, which the model does not
//!   carry apart from the paths' figures, so this is exact only for a node
//!   with no path;
//! - a node under `SCHED_DEADLINE` is judged against its reservation's
//!   runtime, which the analysis does not charge a callback as such.
//!
//! A judgement that is not what the analysis charges says so (`exact`), and
//! never counts as monitoring the premise.

use ros_launch_manifest_model::SystemModel;
use ros_launch_manifest_sched::EffectiveTrigger;
use std::collections::{BTreeMap, BTreeSet};

/// The figure a callback is judged against.
#[derive(Debug, Clone, PartialEq)]
pub struct Figure {
    /// ns.
    pub ns: u64,
    /// Where it comes from, for a reader: "path `brake`", "the most of
    /// paths `a`, `b`", "the node's longest figure".
    pub from: String,
    /// Whether it is what the response-time analysis charges the callback.
    pub exact: bool,
}

impl Figure {
    fn loose(mut self, why: &str) -> Self {
        if self.exact {
            self.from = format!("{}: {why}", self.from);
        }
        self.exact = false;
        self
    }
}

/// The figures of one node's callbacks.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct NodeFigures {
    /// A timer callback, where the node has a timer path.
    pub timer: Option<Figure>,
    /// A message callback, by topic.
    pub topics: BTreeMap<String, Figure>,
    /// Any other callback: a request, a response, a message no path takes,
    /// a timer of a node with no timer path.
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

    /// The figure for a callback as `callbacks.json` names it: `timer`,
    /// `message on <topic>`, `request on <service>`, `response from
    /// <service>`.
    pub fn of_callback(&self, callback: &str) -> Option<Figure> {
        if callback == "timer" {
            // A timer in no path: the analysis charges it nothing.
            self.timer.clone().or_else(|| {
                self.other
                    .clone()
                    .map(|f| f.loose("a timer no path names, which no bound charges"))
            })
        } else if let Some(topic) = callback.strip_prefix("message on ") {
            self.topics.get(topic).or(self.other.as_ref()).cloned()
        } else {
            self.other.clone()
        }
    }

    /// The same figures, none exact, each saying `why`: for a callback whose
    /// node the run does not know, judged by its process's.
    pub fn unattributed(&self, why: &str) -> Self {
        NodeFigures {
            timer: self.timer.clone().map(|f| f.loose(why)),
            topics: self
                .topics
                .iter()
                .map(|(t, f)| (t.clone(), f.clone().loose(why)))
                .collect(),
            other: self.other.clone().map(|f| f.loose(why)),
            has_other: self.has_other,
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

/// A subscription's paths, and the most of their figures with whether they
/// are one.
type Subscription<'a> = (Vec<&'a str>, Option<(u64, bool)>);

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
/// `longest` the node's task `budget`, ns; `reserved` whether its task's
/// class is `SCHED_DEADLINE`.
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
    // A model from before v0.3.72, or one resolved without a platform file,
    // has no figure for a path: then nothing tells the node's figures apart.
    let unstated = !paths.is_empty() && paths.iter().all(|(p, _)| figure_of(p).is_none());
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
    let other = longest.map(|ns| {
        if reserved {
            Figure {
                ns,
                from: "the reservation's runtime, which the analysis does not charge a callback"
                    .to_string(),
                exact: false,
            }
        } else if unstated {
            Figure {
                ns,
                from: "the node's longest figure; the model states none for a path".to_string(),
                exact: false,
            }
        } else if paths.is_empty() {
            Figure {
                ns,
                from: "the node's `budget`".to_string(),
                exact: true,
            }
        } else {
            Figure {
                ns,
                from: "the node's longest figure; the analysis charges its own `budget`, which \
                       the model does not carry"
                    .to_string(),
                exact: false,
            }
        }
    });
    if reserved || unstated {
        return NodeFigures {
            timer: None,
            topics: BTreeMap::new(),
            other,
            has_other: has_other || !paths.is_empty(),
        };
    }
    // The most of `of`'s figures, and whether they are one; `None` when one
    // has none.
    let most = |of: &[&str]| -> Option<(u64, bool)> {
        let each: BTreeSet<u64> = of
            .iter()
            .map(|p| figure_of(p).map(ns))
            .collect::<Option<_>>()?;
        Some((*each.last()?, each.len() == 1))
    };
    let timed: Vec<&str> = paths
        .iter()
        .filter(|(_, p)| matches!(p.trigger, Some(EffectiveTrigger::Timer { .. })))
        .map(|(n, _)| *n)
        .collect();
    let timer = if timed.is_empty() {
        None
    } else {
        match most(&timed) {
            Some((ns, true)) => Some(Figure {
                ns,
                from: if timed.len() == 1 {
                    format!("path {}", names(&timed))
                } else {
                    format!("timer paths {}", names(&timed))
                },
                exact: true,
            }),
            Some((ns, false)) => Some(Figure {
                ns,
                from: format!(
                    "the most of timer paths {}: a run does not tell the node's timers apart",
                    names(&timed)
                ),
                exact: false,
            }),
            // A timer path with no figure: the analysis charges it none.
            None => other
                .clone()
                .map(|f| f.loose("a timer path states no figure")),
        }
    };
    let mut topics = BTreeMap::new();
    for (topic, wiring) in &model.structure.topics {
        let eps: Vec<&str> = wiring
            .subscribers
            .iter()
            .filter(|e| node_of(e) == Some(node))
            .map(String::as_str)
            .collect();
        // Each subscription's callback: the most of the paths it runs, or
        // the node's own `budget` where it runs none.
        let mut each: Vec<Subscription> = Vec::new();
        for ep in &eps {
            let of: Vec<&str> = paths
                .iter()
                .filter(|(_, p)| p.input.iter().any(|i| i == ep))
                .map(|(n, _)| *n)
                .collect();
            let m = if of.is_empty() { None } else { most(&of) };
            each.push((of, m));
        }
        if each.is_empty() || each.iter().any(|(of, m)| of.is_empty() || m.is_none()) {
            // One runs no path, or a path of it states no figure: `other`.
            continue;
        }
        let all: Vec<&str> = each.iter().flat_map(|(of, _)| of.iter().copied()).collect();
        let distinct: BTreeSet<u64> = each.iter().filter_map(|(_, m)| m.map(|m| m.0)).collect();
        let ns = *distinct.last().unwrap();
        topics.insert(
            topic.clone(),
            if distinct.len() == 1 {
                Figure {
                    ns,
                    from: if all.len() == 1 {
                        format!("path {}", names(&all))
                    } else {
                        format!("the most of paths {}", names(&all))
                    },
                    exact: true,
                }
            } else {
                Figure {
                    ns,
                    from: format!(
                        "the most of paths {}: the node subscribes to {topic} {} times, which a \
                         run does not tell apart",
                        names(&all),
                        eps.len()
                    ),
                    exact: false,
                }
            },
        );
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

    /// A request, and a message no path takes, have the node's longest. The
    /// analysis charges them the node's own `budget`, which the model does
    /// not carry apart from the paths' figures, so neither is exact on a node
    /// with a path.
    #[test]
    fn a_callback_no_path_names_has_the_longest_and_is_not_exact() {
        let f = of(&model(MODEL), false);
        for callback in ["request on /reset", "message on /log", "response from /x"] {
            let o = f.of_callback(callback).unwrap();
            assert_eq!((o.ns, o.exact), (3_256_000, false), "{callback}");
            assert!(o.from.contains("does not carry"), "{}", o.from);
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

    /// A reservation is judged against its runtime, which the analysis does
    /// not charge a callback as such; a model
    /// with no figure for a path (before ros-contract v0.3.72) judges every
    /// callback against the node's longest, and says so.
    #[test]
    fn a_reservation_and_an_older_model_judge_by_the_node() {
        let f = of(&model(MODEL), true);
        assert!(f.topics.is_empty() && f.timer.is_none());
        let o = f.of_callback("message on /cmd").unwrap();
        assert_eq!((o.ns, o.exact), (3_256_000, false));
        assert!(
            o.from.starts_with("the reservation's runtime"),
            "{}",
            o.from
        );
        assert!(!f.exact());
        let old = model(MODEL);
        let f = of_node(&old, &BTreeMap::new(), "/n", Some(3_256_000), false);
        let o = f.of_callback("timer").unwrap();
        assert_eq!((o.ns, o.exact), (3_256_000, false));
        assert!(o.from.contains("the model states none"), "{}", o.from);
        assert!(!f.exact());
    }

    /// The review's case: one path, `budgets: { watch: 3ms }` over `budget:
    /// 1ms`, so the model's only figure is 3 ms. A subscription no path
    /// takes is charged 1 ms by the analysis and judged against 3 ms here:
    /// not exact, and the node not judged exactly.
    #[test]
    fn a_pathless_callback_on_a_node_with_a_path_is_not_exact() {
        let m = model(
            "meta:\n  version: 7\nstructure:\n  topics:\n    /log: { type: t, sub: [/n/log] }\n\
             contracts:\n  node_paths:\n    /n/watch: { output: [], trigger: { kind: timer, value: { rate_hz: 10.0 } } }\n\
             execution:\n  path_exec_ms: { /n/watch: 3.0 }\n",
        );
        let f = of_node(&m, &m.execution.path_exec_ms, "/n", Some(3_000_000), false);
        let log = f.of_callback("message on /log").unwrap();
        assert_eq!((log.ns, log.exact), (3_000_000, false));
        assert!(f.has_other);
        assert!(!f.exact());
        // A node with no path: its one figure is its `budget`.
        let bare = of_node(&m, &m.execution.path_exec_ms, "/q", Some(1_000_000), false);
        let o = bare.of_callback("request on /x").unwrap();
        assert_eq!((o.ns, o.exact), (1_000_000, true));
    }

    /// Two subscriptions of one node to one topic are two callbacks a run
    /// does not tell apart: exact only where their figures are equal.
    #[test]
    fn two_subscriptions_to_one_topic_are_exact_only_with_one_figure() {
        let two = |a: f64, b: f64| {
            model(&format!(
                "meta:\n  version: 7\nstructure:\n  topics:\n    /cmd: {{ type: t, sub: [/n/a, /n/b] }}\n\
                 contracts:\n  node_paths:\n    /n/pa: {{ input: [/n/a], output: [] }}\n    \
                 /n/pb: {{ input: [/n/b], output: [] }}\n\
                 execution:\n  path_exec_ms: {{ /n/pa: {a}, /n/pb: {b} }}\n"
            ))
        };
        let at = |m: &SystemModel| {
            of_node(m, &m.execution.path_exec_ms, "/n", Some(3_000_000), false)
                .of_callback("message on /cmd")
                .unwrap()
        };
        let f = at(&two(1.0, 3.0));
        assert_eq!((f.ns, f.exact), (3_000_000, false));
        assert!(f.from.contains("subscribes to /cmd 2 times"), "{}", f.from);
        let f = at(&two(3.0, 3.0));
        assert_eq!((f.ns, f.exact), (3_000_000, true));
    }

    /// A timer path with no figure is charged none by the analysis, and a
    /// timer no path names is in no bound: neither is exact.
    #[test]
    fn a_timer_without_a_figure_is_not_exact() {
        let m = model(MODEL);
        let mut figures = m.execution.path_exec_ms.clone();
        figures.remove("/n/watch");
        let f = of_node(&m, &figures, "/n", Some(3_256_000), false);
        let t = f.of_callback("timer").unwrap();
        assert_eq!((t.ns, t.exact), (3_256_000, false));
        let no_timer = MODEL.replace(
            "    /n/watch: { output: [], trigger: { kind: timer, value: { rate_hz: 100.0 } } }\n",
            "",
        );
        let f = of(&model(&no_timer), false);
        assert!(f.timer.is_none());
        assert!(!f.of_callback("timer").unwrap().exact);
    }

    /// A callback whose node the run does not know (a timer in a shared
    /// container) is judged by its process's figures, none of them exact.
    #[test]
    fn an_unattributed_callback_is_never_exact() {
        let f = of(&model(MODEL), false).unattributed("its node is not known");
        let t = f.of_callback("timer").unwrap();
        assert_eq!((t.ns, t.exact), (137_000, false));
        assert!(t.from.ends_with("its node is not known"), "{}", t.from);
        assert!(!f.of_callback("message on /cmd").unwrap().exact);
    }
}
