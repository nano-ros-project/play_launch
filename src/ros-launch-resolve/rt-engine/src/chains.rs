//! Chain composition (#31): an event chain's route, with each path charged
//! its response time, and whether the total is a bound.
//!
//! The realizer lowers its graph into a [`route::Graph`] (the declared
//! latencies) and states, per vertex, the analysis of that path
//! ([`Hop`]). [`compose`] puts each response time in place of the declared
//! latency, runs the one route search ([`search::longest_or_first`]) and
//! judges the total over everything it was decided over:
//!
//! 1. **A response time replaces the declared latency** where the analysis
//!    gives one: a bound, or the window without the missing facts. A vertex
//!    no declared path accounts for is charged what the realizer states for
//!    its node: the longest of all the node's paths, response times in
//!    place ([`Hop::node_ms`]).
//! 2. **The total is a bound only if every branch it was decided over is
//!    bounded**, not only the route: the search reads an unstated step as
//!    0, so its branch can lose to a stated one and still be the longer.
//!    An unbounded, overloaded or unsettled path, a path that is not
//!    analysed, a hop whose transport is not stated and a reader whose wait
//!    is unknown each name what is missing.
//! 3. **No analysed path, no composition**: the declared chain latency says
//!    all there is.
//! 4. **The best case** is the sum of each path's best case on the route,
//!    nothing for the stimulus (the chain starts at its publication), a
//!    link or a clock. Only on a latest route: on an earliest one another
//!    branch may deliver sooner.

use std::collections::{BTreeMap, BTreeSet};

use crate::{Ns, Outcome, route, search};

const MS: f64 = 1e6;

/// What the analysis says of one vertex of the graph.
#[derive(Clone, Debug, PartialEq)]
pub struct Hop {
    /// The path's response time, or `None` where the path is not analysed
    /// (not a real-time node, or a vertex no declared path accounts for).
    pub outcome: Option<Outcome>,
    /// The least time the path takes: its analysed best case, else its
    /// declared `min_latency`, else 0.
    pub best: Ns,
    /// On a vertex no declared path accounts for, what it is charged: the
    /// longest of ALL its node's paths, each with its response time where
    /// one is analysed and its declared latency otherwise. The realizer
    /// states it, since the graph need not hold every path of the node.
    /// `None` keeps the vertex's lowered latency. Ignored on a path.
    pub node_ms: Option<f64>,
}

/// One chain to compose.
#[derive(Clone, Debug)]
pub struct Chain {
    /// The route graph with the declared latencies.
    pub graph: route::Graph,
    /// Per vertex of `graph`, same order.
    pub hops: Vec<Hop>,
    /// What a hop between two nodes is missing, by `(from, to)` node: its
    /// transport, where none is stated. A pair not here is missing nothing.
    pub transport_missing: BTreeMap<(String, String), String>,
}

/// A composed chain.
#[derive(Clone, Debug, PartialEq)]
pub struct Composed {
    /// The route found with the response times.
    pub found: search::Found,
    /// What the total is missing to be a bound; empty when it is one.
    /// Sorted, each named once.
    pub missing: Vec<String>,
    /// The least time the chain takes on its route; `None` on an earliest
    /// route.
    pub best_ms: Option<f64>,
}

/// Why a chain was not composed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NotComposed {
    /// The search found no route.
    Route(search::RouteError),
    /// No path the route was decided over is analysed.
    NothingAnalysed,
}

/// The missing fact of a path that is not analysed.
pub fn not_real_time(node: &str) -> String {
    format!("a response time for {node}: it is not a real-time node")
}

/// The missing facts of one analysed path's outcome.
fn missing_of(node: &str, outcome: &Outcome, into: &mut BTreeSet<String>) {
    match outcome {
        Outcome::Bounded(_) => {}
        Outcome::Unbounded { missing, .. } => into.extend(missing.iter().cloned()),
        Outcome::Overloaded => {
            into.insert(format!("a free CPU for {node}: it is overloaded"));
        }
        Outcome::Unsettled => {
            into.insert(format!("a response time that settles for {node}"));
        }
    }
}

/// The window an outcome puts in place of the declared latency, ms.
pub fn window_ms(outcome: &Outcome) -> Option<f64> {
    match outcome {
        Outcome::Bounded(x) => Some(*x as f64 / MS),
        Outcome::Unbounded { known, .. } => known.map(|x| x as f64 / MS),
        Outcome::Overloaded | Outcome::Unsettled => None,
    }
}

/// Compose one chain: rules 1 to 4 of the module.
pub fn compose(chain: &Chain) -> Result<Composed, NotComposed> {
    let mut g = chain.graph.clone();
    let hop = |v: usize| chain.hops.get(v);
    // Rule 1.
    for (v, vertex) in g.vertices.iter_mut().enumerate() {
        if let Some(ms) = hop(v).and_then(|h| h.outcome.as_ref()).and_then(window_ms) {
            vertex.exec_ms = Some(ms);
        }
    }
    // Rule 1, on a vertex no declared path accounts for: it is charged what
    // the realizer states for its node (`Hop::node_ms`).
    for (v, vertex) in g.vertices.iter_mut().enumerate() {
        if vertex.path.is_none()
            && let Some(ms) = hop(v).and_then(|h| h.node_ms)
        {
            vertex.exec_ms = Some(ms);
        }
    }
    let found = search::longest_or_first(&g).map_err(NotComposed::Route)?;
    let index: BTreeMap<(&str, Option<&str>), usize> = g
        .vertices
        .iter()
        .enumerate()
        .map(|(i, v)| ((v.node.as_str(), v.path.as_deref()), i))
        .collect();

    // Rule 2, and rule 3.
    let mut missing = BTreeSet::new();
    let mut any = false;
    for (node, path) in &found.decided.vertices {
        let outcome = index
            .get(&(node.as_str(), path.as_deref()))
            .and_then(|&v| hop(v))
            .and_then(|h| h.outcome.as_ref());
        match outcome {
            Some(o) => {
                any = true;
                missing_of(node, o, &mut missing);
            }
            None => {
                missing.insert(not_real_time(node));
            }
        }
    }
    for pair in &found.decided.hops {
        if let Some(m) = chain.transport_missing.get(pair) {
            missing.insert(m.clone());
        }
    }
    if !any {
        return Err(NotComposed::NothingAnalysed);
    }
    missing.extend(
        found
            .decided
            .unknown_reads
            .iter()
            .map(|r| format!("how long {r} waits for its trigger")),
    );

    // Rule 4.
    let best_ms = (g.route == route::Route::Latest).then(|| {
        let ns: Ns = found
            .vertices
            .iter()
            .filter_map(|(node, path)| index.get(&(node.as_str(), path.as_deref())))
            .filter(|&&v| !g.vertices[v].stimulus)
            .map(|&v| match g.vertices[v].path {
                Some(_) => hop(v).map_or(0, |h| h.best),
                None => 0,
            })
            .sum();
        ns as f64 / MS
    });

    Ok(Composed {
        found,
        missing: missing.into_iter().collect(),
        best_ms,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::route::{Edge, Graph, Route, Start, Vertex};

    fn vertex(node: &str, exec_ms: Option<f64>) -> Vertex {
        Vertex {
            node: node.into(),
            path: Some("p".into()),
            exec_ms,
            sampling_ms: 0.0,
            sync: false,
            stimulus: false,
            start: None,
        }
    }

    fn edge(from: usize, to: usize) -> Edge {
        Edge {
            from,
            to,
            transport_ms: Some(1.0),
            cache: None,
            wait: None,
        }
    }

    fn bounded(ms: u64, best_ms: u64) -> Hop {
        Hop {
            outcome: Some(Outcome::Bounded(ms * 1_000_000)),
            best: best_ms * 1_000_000,
            node_ms: None,
        }
    }

    /// A stimulus `/s` and two paths in series, `/a` then `/b`, each
    /// declared at 10 ms. The stimulus is bounded and charged nothing.
    fn series(hops: [Hop; 2]) -> Chain {
        let [a, b] = hops;
        Chain {
            graph: Graph {
                route: Route::Latest,
                vertices: vec![
                    Vertex {
                        stimulus: true,
                        start: Some(Start {
                            before_ms: 0.0,
                            wait: None,
                        }),
                        ..vertex("/s", None)
                    },
                    vertex("/a", Some(10.0)),
                    vertex("/b", Some(10.0)),
                ],
                edges: vec![edge(0, 1), edge(1, 2)],
                ends: vec![2],
            },
            // The stimulus is analysed too: its path is judged like any
            // other the total was decided over. Its best case is not
            // charged.
            hops: vec![bounded(7, 99), a, b],
            transport_missing: BTreeMap::new(),
        }
    }

    /// Rule 1: a response time replaces the declared latency, and the
    /// window without the missing facts does too.
    #[test]
    fn a_response_time_replaces_the_declared_latency() {
        let c = compose(&series([bounded(3, 1), bounded(4, 2)])).unwrap();
        assert_eq!(c.found.total_ms, 1.0 + 3.0 + 1.0 + 4.0);
        assert!(c.missing.is_empty());
        let known = Hop {
            outcome: Some(Outcome::Unbounded {
                missing: vec!["the period of /a".into()],
                known: Some(2_000_000),
            }),
            best: 0,
            node_ms: None,
        };
        let c = compose(&series([known, bounded(4, 2)])).unwrap();
        assert_eq!(c.found.total_ms, 1.0 + 2.0 + 1.0 + 4.0);
        assert_eq!(c.missing, ["the period of /a"]);
        // Overloaded: no window, the declared latency stays.
        let over = Hop {
            outcome: Some(Outcome::Overloaded),
            best: 0,
            node_ms: None,
        };
        let c = compose(&series([over, bounded(4, 2)])).unwrap();
        assert_eq!(c.found.total_ms, 1.0 + 10.0 + 1.0 + 4.0);
    }

    /// Rule 2: each kind of unbounded path, an unstated transport and an
    /// unknown wait name what is missing.
    #[test]
    fn every_unbounded_step_names_what_is_missing() {
        let over = Hop {
            outcome: Some(Outcome::Overloaded),
            best: 0,
            node_ms: None,
        };
        let unsettled = Hop {
            outcome: Some(Outcome::Unsettled),
            best: 0,
            node_ms: None,
        };
        let c = compose(&series([over, unsettled])).unwrap();
        assert_eq!(
            c.missing,
            [
                "a free CPU for /a: it is overloaded",
                "a response time that settles for /b",
            ]
        );
        let not_rt = Hop {
            outcome: None,
            best: 0,
            node_ms: None,
        };
        let mut chain = series([bounded(3, 1), not_rt]);
        chain
            .transport_missing
            .insert(("/a".into(), "/b".into()), "the transport /a -> /b".into());
        chain.graph.edges[1].wait = Some(route::Wait::Unknown);
        let c = compose(&chain).unwrap();
        assert_eq!(
            c.missing,
            [
                "a response time for /b: it is not a real-time node",
                "how long /b/p waits for its trigger",
                "the transport /a -> /b",
            ]
        );
    }

    /// Rule 2: a losing branch counts. `/slow` is not analysed and is
    /// declared at nothing, so it loses to `/a`, but its response time is
    /// missing all the same.
    #[test]
    fn a_losing_branch_is_judged_too() {
        let mut chain = series([bounded(3, 1), bounded(4, 2)]);
        chain.graph.vertices.push(vertex("/slow", None));
        chain.graph.edges.push(edge(0, 3));
        chain.graph.edges.push(edge(3, 2));
        chain.hops.push(Hop {
            outcome: None,
            best: 0,
            node_ms: None,
        });
        let c = compose(&chain).unwrap();
        assert!(!c.found.vertices.iter().any(|(n, _)| n == "/slow"));
        assert_eq!(
            c.missing,
            ["a response time for /slow: it is not a real-time node"]
        );
    }

    /// Rule 3: nothing analysed, nothing composed.
    #[test]
    fn a_chain_with_no_analysed_path_is_not_composed() {
        let none = || Hop {
            outcome: None,
            best: 0,
            node_ms: None,
        };
        let mut chain = series([none(), none()]);
        chain.hops[0] = none();
        assert_eq!(compose(&chain), Err(NotComposed::NothingAnalysed));
        // One analysed path, the stimulus's, is enough to compose.
        assert!(compose(&series([none(), none()])).is_ok());
        chain.graph.ends = vec![];
        assert_eq!(
            compose(&chain),
            Err(NotComposed::Route(search::RouteError::NoRoute))
        );
    }

    /// Rule 4: the best case sums the paths' best cases on the route, not
    /// the stimulus, a link or a clock; on an earliest route there is none.
    #[test]
    fn the_best_case_is_the_paths_best_cases_on_a_latest_route() {
        let mut chain = series([bounded(3, 1), bounded(4, 2)]);
        chain.graph.vertices[1].sampling_ms = 5.0;
        let c = compose(&chain).unwrap();
        assert_eq!(c.best_ms, Some(3.0));
        chain.graph.route = Route::Earliest;
        assert_eq!(compose(&chain).unwrap().best_ms, None);
    }

    /// Rule 1 on a vertex no declared path accounts for: it is charged what
    /// the realizer states for its node, here 6 ms (a path of /b analysed at
    /// 6 ms that this graph does not hold), not the 10 ms lowered, and not
    /// the longest of the node's paths in the graph (4 ms).
    #[test]
    fn a_vertex_without_a_path_takes_what_the_realizer_states_for_its_node() {
        let mut chain = series([bounded(3, 1), bounded(4, 2)]);
        chain.graph.vertices.push(Vertex {
            path: None,
            ..vertex("/b", Some(10.0))
        });
        chain.hops.push(Hop {
            outcome: None,
            best: 0,
            node_ms: Some(6.0),
        });
        chain.graph.edges = vec![edge(0, 1), edge(1, 3)];
        chain.graph.ends = vec![3];
        let c = compose(&chain).unwrap();
        assert_eq!(c.found.total_ms, 1.0 + 3.0 + 1.0 + 6.0);
    }

    /// The same where the graph holds no path of the node at all: the
    /// stated window, not the declared maximum lowered into the vertex.
    #[test]
    fn a_node_with_no_path_in_the_graph_takes_its_stated_window() {
        let mut chain = series([bounded(3, 1), bounded(4, 2)]);
        chain.graph.vertices.push(Vertex {
            path: None,
            ..vertex("/c", Some(10.0))
        });
        chain.hops.push(Hop {
            outcome: None,
            best: 0,
            node_ms: Some(7.0),
        });
        chain.graph.edges = vec![edge(0, 1), edge(1, 3)];
        chain.graph.ends = vec![3];
        let c = compose(&chain).unwrap();
        assert_eq!(c.found.total_ms, 1.0 + 3.0 + 1.0 + 7.0);
        // Nothing stated: the lowered latency stays.
        chain.hops[3].node_ms = None;
        assert_eq!(
            compose(&chain).unwrap().found.total_ms,
            1.0 + 3.0 + 1.0 + 10.0
        );
    }
}
