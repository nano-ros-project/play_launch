//! A stated CPU budget against what a recorded run measured (#280).
//!
//! A run with interception writes `interception/callbacks.json`: per
//! real-time callback, the most CPU time one run took together with the
//! executor's work before it (`cost_max_us`), which is what a `budget` is to
//! hold (ros-contract #141). `rt_budget_exceeded` judges that during the run,
//! against the budgets the run was given. This judges it before the next
//! one, against the budgets the platform file states now:
//! `budget-below-measured` where a callback took more than every budget that
//! could be its own.
//!
//! The platform file's `measured.paths` is no source for this: it is a
//! path's response time (take to publish, preemption included), and a
//! budget is CPU time.
//!
//! A callback is matched to its paths as the ranked executor matches them
//! ([`super::callback_ranks`]): a subscription by its topic. The file names
//! a timer without its period, so a timer callback is judged against the
//! largest budget of the node's timer paths, and a service callback against
//! the largest of the node's: where the match is not exact, the warning is
//! given only when no candidate's budget covers the run.

use super::sched_loader::Costs;
use ros_launch_manifest_check::{Diagnostic, Severity};
use ros_launch_manifest_model::SystemModel;
use ros_launch_manifest_sched::EffectiveTrigger;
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

/// The paths of `node` that the callback `callback` may run, and whether
/// the match is exact.
fn paths_of(model: &SystemModel, node: &str, callback: &str) -> (Vec<String>, bool) {
    let prefix = format!("{node}/");
    let paths = model
        .contracts
        .node_paths
        .iter()
        .filter_map(|(k, p)| Some((k.strip_prefix(&prefix)?, p)))
        .filter(|(name, _)| !name.contains('/'));
    if let Some(topic) = callback.strip_prefix("message on ") {
        let subs: Vec<&String> = model
            .structure
            .topics
            .get(topic)
            .map(|t| t.subscribers.iter().collect())
            .unwrap_or_default();
        let found = paths
            .filter(|(_, p)| match &p.trigger {
                Some(EffectiveTrigger::Input(endpoints)) => {
                    endpoints.iter().any(|e| subs.contains(&e))
                }
                _ => false,
            })
            .map(|(name, _)| name.to_string())
            .collect();
        (found, true)
    } else if callback == "timer" {
        let found = paths
            .filter(|(_, p)| matches!(p.trigger, Some(EffectiveTrigger::Timer { .. })))
            .map(|(name, _)| name.to_string())
            .collect();
        (found, false)
    } else {
        (Vec::new(), false)
    }
}

/// The diagnostics, and one summary line when the run recorded callbacks.
pub fn check_against(
    model: &SystemModel,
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
    let mut out = Vec::new();
    // By node, then callback: the order the report reads in.
    let mut over: BTreeMap<(&str, &str), (u64, &Row)> = BTreeMap::new();
    for r in rows.iter().filter(|r| r.runs > 0) {
        // The wake-ups that ran no callback are in no callback's cost.
        if !(r.callback.starts_with("message on ")
            || r.callback == "timer"
            || r.callback.starts_with("request on ")
            || r.callback.starts_with("response from "))
        {
            continue;
        }
        let (paths, exact) = paths_of(model, &r.node, &r.callback);
        let budget = if exact || !paths.is_empty() {
            // `callback` is the largest over the paths, else the node's.
            costs.callback(&r.node, &paths)
        } else {
            costs.longest(&r.node)
        };
        let Some(budget_us) = budget else {
            unbudgeted += 1;
            continue;
        };
        judged += 1;
        if r.cost_max_us > budget_us as f64 {
            over.insert((&r.node, &r.callback), (budget_us, r));
        }
    }
    for ((node, callback), (budget_us, r)) in over {
        out.push(Diagnostic {
            rule_id: "budget-below-measured".into(),
            severity: Severity::Warning,
            message: format!(
                "{node}: the {callback} callback is budgeted {budget_us} us of CPU time, and in \
                 {} a run of it took up to {:.0} us with the executor's work before it, over {} \
                 run(s). A reservation or analysis that charges the budget charges less than \
                 the callback took: raise `budget` (or its path's `budgets`) to at least that, \
                 or measure again on the target",
                run.display(),
                r.cost_max_us,
                r.runs
            ),
            path: format!("overrides.{node}.budget"),
            span: None,
        });
    }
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
    use ros_launch_manifest_model::{PathContract, TopicWiring};

    fn model() -> SystemModel {
        let mut m = SystemModel::default();
        let path = |trigger| PathContract {
            trigger: Some(trigger),
            ..Default::default()
        };
        let paths = &mut m.contracts.node_paths;
        paths.insert(
            "/n/on_scan".into(),
            path(EffectiveTrigger::Input(vec!["/n/scan".into()])),
        );
        paths.insert(
            "/n/tick".into(),
            path(EffectiveTrigger::Timer { rate_hz: 10.0 }),
        );
        m.structure.topics.insert(
            "/scan".into(),
            TopicWiring {
                subscribers: vec!["/n/scan".into()],
                ..Default::default()
            },
        );
        m
    }

    fn costs(node: u64, scan: Option<u64>) -> Costs {
        let mut c = Costs::from(BTreeMap::from([("/n".to_string(), node)]));
        if let Some(s) = scan {
            c = c.with_path("/n", "on_scan", s);
        }
        c
    }

    fn run(rows: &str) -> tempfile::TempDir {
        let dir = tempfile::tempdir().unwrap();
        std::fs::create_dir(dir.path().join("interception")).unwrap();
        std::fs::write(dir.path().join("interception/callbacks.json"), rows).unwrap();
        dir
    }

    const ROWS: &str = r#"[
      {"node": "/n", "callback": "message on /scan", "runs": 100, "cpu_mean_us": 1.0,
       "cpu_max_us": 900.0, "cost_max_us": 1200.0, "budget_us": null, "over_budget": 0},
      {"node": "/n", "callback": "timer", "runs": 50, "cpu_mean_us": 1.0,
       "cpu_max_us": 400.0, "cost_max_us": 450.0, "budget_us": null, "over_budget": 0},
      {"node": "/n", "callback": "no callback (the executor woke up and waited again)",
       "runs": 9, "cpu_mean_us": 1.0, "cpu_max_us": 9000.0, "cost_max_us": 9000.0,
       "budget_us": null, "over_budget": 0}
    ]"#;

    #[test]
    fn a_callback_past_its_paths_budget_is_named() {
        let dir = run(ROWS);
        let (d, summary) = check_against(&model(), &costs(5000, Some(1000)), dir.path());
        assert_eq!(d.len(), 1, "{d:#?}");
        assert_eq!(d[0].rule_id, "budget-below-measured");
        assert!(
            d[0].message.contains("message on /scan"),
            "{}",
            d[0].message
        );
        assert!(d[0].message.contains("1000 us"), "{}", d[0].message);
        assert!(d[0].message.contains("1200 us"), "{}", d[0].message);
        // The empty wake-ups are judged against nothing.
        assert!(summary.unwrap().starts_with("2 callback(s) judged"));
    }

    #[test]
    fn a_budget_that_covers_the_run_is_quiet() {
        let dir = run(ROWS);
        let (d, _) = check_against(&model(), &costs(5000, Some(1500)), dir.path());
        assert!(d.is_empty(), "{d:#?}");
        // The node's budget stands for a path with none of its own.
        let (d, _) = check_against(&model(), &costs(1300, None), dir.path());
        assert!(d.is_empty(), "{d:#?}");
        let (d, _) = check_against(&model(), &costs(1100, None), dir.path());
        assert_eq!(d.len(), 1, "{d:#?}");
    }

    #[test]
    fn no_budget_stated_is_no_finding() {
        let dir = run(ROWS);
        let (d, summary) = check_against(&model(), &Costs::default(), dir.path());
        assert!(d.is_empty());
        assert!(summary.unwrap().contains("2 with no budget"));
    }

    #[test]
    fn a_run_without_callbacks_says_nothing() {
        let dir = tempfile::tempdir().unwrap();
        let (d, summary) = check_against(&model(), &costs(1, None), dir.path());
        assert!(d.is_empty() && summary.is_none());
    }
}
