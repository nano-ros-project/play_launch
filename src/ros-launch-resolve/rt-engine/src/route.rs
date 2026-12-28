//! The input of a chain's route search: a contract's paths and the hops
//! between them, as data (play_launch #31).
//!
//! Plain data with no logic, so that it moves to ros-contract as it is
//! (nros 241, 2026-12-28): there `derive`'s `longest_or_first` takes it,
//! as the one route search, and this module becomes a re-export. Two rules
//! hold throughout:
//!
//! - **A value that may be unknown is never a number.** It is an `Option`
//!   or a [`Wait::Unknown`], never 0 or infinity. A search that reads an
//!   unknown step as 0 to rank routes does so itself, and says so in what it
//!   returns.
//! - **A premise is never defaulted.** Where a hop or a path rests on one, it
//!   is named.

use serde::{Deserialize, Serialize};

/// Which route a chain's bound speaks for (ros-contract `ChainRoute`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Route {
    /// The last route to deliver: every route from the input has reached the
    /// output (the longest route, the maximum at every join).
    Latest,
    /// The first output that reflects the input (the shortest route where
    /// routes are alternatives, the maximum at a `sync:` join).
    Earliest,
}

/// How long a sampled read waits for the next release of the path that
/// reads it.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum Wait {
    Known {
        ms: f64,
    },
    /// No `max_outage` on its trigger and no rate for its topic: the wait is
    /// not known, and is named, since absent is not zero.
    Unknown,
}

/// Where a route may begin at a path.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Start {
    /// What the route spent before the path, other than a wait: a cached
    /// input's link. 0 when there is none.
    pub before_ms: f64,
    /// The path reads the chain's input from a cache and waits for its own
    /// next release.
    pub wait: Option<Wait>,
}

/// One path of one node: a vertex of the search.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Vertex {
    pub node: String,
    /// `None`: the node, reached by a hop no declared path accounts for. It
    /// is charged as the node's longest stated path.
    pub path: Option<String>,
    /// The path's `max_latency` (for a node with no path, its longest stated
    /// one), or `None` where none is stated.
    pub exec_ms: Option<f64>,
    /// What the path's clock adds: a timer path's period and release jitter.
    /// 0 for a path no clock releases.
    pub sampling_ms: f64,
    /// A `sync:` path, which waits for its matched set.
    pub sync: bool,
    /// The chain's stimulus: the chain starts at its publication, and nothing
    /// before it is the chain's.
    pub stimulus: bool,
    /// Where a route may start here, if it may.
    pub start: Option<Start>,
}

/// A hop from one path to another.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Edge {
    pub from: usize,
    pub to: usize,
    /// The link's `max_transport`, or `None` where the link states none.
    pub transport_ms: Option<f64>,
    /// The subscription whose cache the hop reads, for a sampled read.
    pub cache: Option<String>,
    /// For a sampled read by an input-triggered path, its wait for its next
    /// release.
    pub wait: Option<Wait>,
}

/// A chain's search input: every path a start reaches that reaches an end.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Graph {
    pub route: Route,
    pub vertices: Vec<Vertex>,
    pub edges: Vec<Edge>,
    /// The vertices a route may end at.
    pub ends: Vec<usize>,
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The route data round-trips through JSON as it is, and an unknown is
    /// spelled as one, never as a number.
    #[test]
    fn a_route_graph_round_trips_and_spells_its_unknowns() {
        let g = Graph {
            route: Route::Latest,
            vertices: vec![
                Vertex {
                    node: "/lidar".into(),
                    path: Some("sample".into()),
                    exec_ms: Some(2.0),
                    sampling_ms: 20.0,
                    sync: false,
                    stimulus: true,
                    start: Some(Start {
                        before_ms: 0.0,
                        wait: None,
                    }),
                },
                Vertex {
                    node: "/detect".into(),
                    path: None,
                    exec_ms: None,
                    sampling_ms: 0.0,
                    sync: false,
                    stimulus: false,
                    start: None,
                },
            ],
            edges: vec![Edge {
                from: 0,
                to: 1,
                transport_ms: None,
                cache: Some("/detect/scan".into()),
                wait: Some(Wait::Unknown),
            }],
            ends: vec![1],
        };
        let text = serde_json::to_string(&g).unwrap();
        assert_eq!(serde_json::from_str::<Graph>(&text).unwrap(), g);
        let v: serde_json::Value = serde_json::from_str(&text).unwrap();
        assert_eq!(v["vertices"][1]["exec_ms"], serde_json::Value::Null);
        assert_eq!(v["edges"][0]["transport_ms"], serde_json::Value::Null);
        assert_eq!(v["edges"][0]["wait"], "Unknown");
    }
}
