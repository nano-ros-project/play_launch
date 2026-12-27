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
