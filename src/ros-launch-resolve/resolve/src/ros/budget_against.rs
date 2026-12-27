//! A stated CPU budget against what a recorded run measured (#280).
//!
//! A run with interception writes `interception/callbacks.json`: per
//! real-time callback, the most CPU time one run took together with the
//! executor's work before it (`cost_max_us`), which is what a `budget` is to
//! hold (ros-contract #141). `rt_budget_exceeded` judges that during the run,
//! against the budgets the run was given. This judges it before the next
//! one, against the budgets the platform file states now:
//! `budget-below-measured` where a callback took more than the figure it is
//! charged.
//!
//! The platform file's `measured.paths` is no source for this: it is a
//! path's response time (take to publish, preemption included), and a
//! budget is CPU time.
//!
//! Each callback is matched to its figure by [`super::callback_figures`], the
//! one mapping the run-time check uses too (#433). A callback that runs no
//! path is charged the node's own `budget`, which `Costs` has. Where the match
//! is not exact (a node's timers, which a run does not tell apart), the
//! warning says so: the run then exceeded the largest figure that could be
//! the callback's.

use super::{
    callback_figures::{Figure, NodeFigures},
    sched_loader::Costs,
};
use ros_launch_manifest_check::{Diagnostic, Severity};
use serde::Deserialize;
use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
};

/// One row of `callbacks.json` (play_launch's `interception::jobs`).
#[derive(Debug, Deserialize)]
struct Row {
    node: String,
    callback: String,
    runs: u64,
    cost_max_us: f64,
}

fn file_of(run: &Path) -> Option<PathBuf> {
    [
        run.to_path_buf(),
        run.join("callbacks.json"),
        run.join("interception/callbacks.json"),
    ]
    .into_iter()
    .find(|c| c.is_file() && c.extension().is_some_and(|e| e == "json"))
}

/// The figure a callback is charged: [`NodeFigures::of_callback`], except
/// that a callback that runs no path is charged the node's own `budget`
/// where one is stated, as the analysis does (`Costs::callback`).
fn figure(figures: &NodeFigures, costs: &Costs, node: &str, callback: &str) -> Option<Figure> {
    let pathless = match callback.strip_prefix("message on ") {
        Some(topic) => !figures.topics.contains_key(topic),
        None => callback != "timer",
    };
    if pathless && let Some(us) = costs.budget(node) {
        return Some(Figure {
            ns: us * 1000,
            from: "the node's `budget`".into(),
            exact: true,
        });
    }
    figures.of_callback(callback)
}

/// The diagnostics, and one summary line when the run recorded callbacks.
/// `figures` gives a node's callback figures.
pub fn check_against(
    figures: &dyn Fn(&str) -> NodeFigures,
    costs: &Costs,
    run: &Path,
) -> (Vec<Diagnostic>, Option<String>) {
    let Some(path) = file_of(run) else {
        return (Vec::new(), None);
    };
    let Some(rows) = std::fs::read_to_string(&path)
        .ok()
        .and_then(|t| serde_json::from_str::<Vec<Row>>(&t).ok())
    else {
        return (
            Vec::new(),
            Some(format!("{} could not be read", path.display())),
        );
    };
    let mut judged = 0;
    let mut unbudgeted = 0;
    // By node, then callback: the order the report reads in.
    let mut over: BTreeMap<(&str, &str), (Figure, &Row)> = BTreeMap::new();
    let mut by_node: BTreeMap<&str, NodeFigures> = BTreeMap::new();
    for r in rows.iter().filter(|r| r.runs > 0) {
        // The wake-ups that ran no callback are in no callback's cost.
        if !(r.callback.starts_with("message on ")
            || r.callback == "timer"
            || r.callback.starts_with("request on ")
            || r.callback.starts_with("response from "))
        {
            continue;
        }
        let node_figures = by_node.entry(&r.node).or_insert_with(|| figures(&r.node));
        let Some(f) = figure(node_figures, costs, &r.node, &r.callback) else {
            unbudgeted += 1;
            continue;
        };
        judged += 1;
        if r.cost_max_us * 1000.0 > f.ns as f64 {
            over.insert((&r.node, &r.callback), (f, r));
        }
    }
    let out: Vec<Diagnostic> = over
        .into_iter()
        .map(|((node, callback), (f, r))| {
            let charged = if f.exact {
                format!(
                    "is charged {} us of CPU time ({})",
                    f.ns.div_ceil(1000),
                    f.from
                )
            } else {
                format!(
                    "may be charged at most {} us of CPU time, the largest budget that could be \
                     its own ({}; the run does not tell which)",
                    f.ns.div_ceil(1000),
                    f.from
                )
            };
            Diagnostic {
                rule_id: "budget-below-measured".into(),
                severity: Severity::Warning,
                message: format!(
                    "{node}: the {callback} callback {charged}, and in {} a run of it took up to \
                     {:.0} us with the executor's work before it, over {} run(s). A reservation \
                     or analysis that charges the budget charges less than the callback took: \
                     raise `budget` (or its path's `budgets`) to at least that, or measure again \
                     on the target",
                    run.display(),
                    r.cost_max_us,
                    r.runs
                ),
                path: format!("overrides.{node}.budget"),
                span: None,
            }
        })
        .collect();
    let summary = format!(
        "{judged} callback(s) judged against a stated budget, {} over it, {unbudgeted} with no \
         budget stated",
        out.len()
    );
    (out, Some(summary))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fig(us: u64, exact: bool) -> Figure {
        Figure {
            ns: us * 1000,
            from: "path `p`".into(),
            exact,
        }
    }

    /// `/n` has a path on `/scan` (1000 us) and timer paths whose figures
    /// differ (largest 1500 us, so not exact).
    fn figures(_: &str) -> NodeFigures {
        NodeFigures {
            timer: Some(fig(1_500, false)),
            topics: BTreeMap::from([("/scan".to_string(), fig(1_000, true))]),
            other: Some(fig(1_500, false)),
            has_other: true,
        }
    }

    fn run(rows: &str) -> tempfile::TempDir {
        let dir = tempfile::tempdir().unwrap();
        std::fs::create_dir(dir.path().join("interception")).unwrap();
        std::fs::write(dir.path().join("interception/callbacks.json"), rows).unwrap();
        dir
    }

    fn row(callback: &str, cost: f64) -> String {
        format!(
            r#"{{"node": "/n", "callback": "{callback}", "runs": 100, "cpu_mean_us": 1.0,
               "cpu_max_us": {cost}, "cost_max_us": {cost}, "budget_us": null,
               "over_budget": 0}}"#
        )
    }

    #[test]
    fn a_callback_past_its_figure_is_named() {
        let dir = run(&format!(
            "[{}, {}, {}]",
            row("message on /scan", 1_200.0),
            row("timer", 1_400.0),
            row(
                "no callback (the executor woke up and waited again)",
                9_000.0
            )
        ));
        let (d, summary) = check_against(&figures, &Costs::default(), dir.path());
        assert_eq!(d.len(), 1, "{d:#?}");
        assert_eq!(d[0].rule_id, "budget-below-measured");
        let m = &d[0].message;
        assert!(
            m.contains("message on /scan callback is charged 1000 us"),
            "{m}"
        );
        assert!(m.contains("1200 us"), "{m}");
        // The empty wake-ups are judged against nothing.
        assert!(summary.unwrap().starts_with("2 callback(s) judged"));
    }

    #[test]
    fn a_loose_match_says_so() {
        let dir = run(&format!("[{}]", row("timer", 1_600.0)));
        let (d, _) = check_against(&figures, &Costs::default(), dir.path());
        assert_eq!(d.len(), 1, "{d:#?}");
        assert!(
            d[0].message.contains("may be charged at most 1500 us")
                && d[0].message.contains("the run does not tell which"),
            "{}",
            d[0].message
        );
    }

    #[test]
    fn a_pathless_callback_is_charged_the_nodes_budget() {
        let dir = run(&format!("[{}]", row("request on /srv", 1_600.0)));
        let costs = Costs::from(BTreeMap::from([("/n".to_string(), 2_000)]));
        let (d, _) = check_against(&figures, &costs, dir.path());
        assert!(d.is_empty(), "{d:#?}");
        let costs = Costs::from(BTreeMap::from([("/n".to_string(), 1_000)]));
        let (d, _) = check_against(&figures, &costs, dir.path());
        assert!(
            d[0].message
                .contains("charged 1000 us of CPU time (the node's `budget`)")
        );
    }

    #[test]
    fn no_figure_is_no_finding() {
        let dir = run(&format!("[{}]", row("message on /scan", 1_200.0)));
        let (d, summary) =
            check_against(&|_| NodeFigures::default(), &Costs::default(), dir.path());
        assert!(d.is_empty());
        assert!(summary.unwrap().contains("1 with no budget"));
    }

    #[test]
    fn a_run_without_callbacks_says_nothing() {
        let dir = tempfile::tempdir().unwrap();
        let (d, summary) = check_against(&figures, &Costs::default(), dir.path());
        assert!(d.is_empty() && summary.is_none());
    }
}
