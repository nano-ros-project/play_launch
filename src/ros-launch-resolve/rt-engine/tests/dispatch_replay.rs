//! play_launch_container's dispatch, replayed against [`Rule::Fair`] (#572,
//! ros-contract #172): the traces its `test_fair_dispatch` writes to
//! `PLAY_LAUNCH_DISPATCH_TRACE_DIR`, which `just test-cpp` sets, on every
//! distribution CI builds. This is the test a pool case's `pinned_by` names.
//! Without the variable it skips, saying so; with it, a missing trace fails.

use ros_launch_rt_engine::dispatch::{Replayed, parse, replay};
use std::{collections::BTreeMap, path::PathBuf};

fn traces() -> Option<PathBuf> {
    let dir = std::env::var_os("PLAY_LAUNCH_DISPATCH_TRACE_DIR")?;
    Some(PathBuf::from(dir))
}

fn load(
    dir: &std::path::Path,
    name: &str,
) -> (Vec<ros_launch_rt_engine::dispatch::Event>, Replayed) {
    let path = dir.join(format!("{name}.tsv"));
    let text = std::fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("{}: {e} (did test_fair_dispatch run?)", path.display()));
    let events = parse(&text).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let r = replay(&events);
    (events, r)
}

/// The runs of each entity of the group that ran most, the group a test's
/// workload is in (the node's own entities, such as its parameter services,
/// run apart).
fn busiest_group(events: &[ros_launch_rt_engine::dispatch::Event]) -> Vec<usize> {
    use ros_launch_rt_engine::dispatch::Kind;
    let mut by_group: BTreeMap<&str, BTreeMap<&str, usize>> = BTreeMap::new();
    for e in events.iter().filter(|e| e.kind == Kind::Take) {
        *by_group
            .entry(&e.group)
            .or_default()
            .entry(&e.entity)
            .or_default() += 1;
    }
    let (_, members) = by_group
        .into_iter()
        .max_by_key(|(_, m)| m.values().sum::<usize>())
        .expect("no takes");
    members.into_values().collect()
}

/// The longest a worker may wait beside a startable job in CI: the
/// middleware's delivery on an unprivileged, unpinned host, measured up to
/// about 3.3 ms (play_launch_container#14). A case's `take` is the host's
/// figure, never this.
const TOLERANCE_NS: i64 = 5_000_000;

#[test]
fn the_container_s_dispatch_replays_as_the_fair_rule() {
    let Some(dir) = traces() else {
        eprintln!(
            "SKIP: dispatch replay: PLAY_LAUNCH_DISPATCH_TRACE_DIR is not set (just test-cpp sets it)"
        );
        return;
    };
    let present = std::fs::read_dir(&dir)
        .map(|d| d.count())
        .unwrap_or_else(|e| panic!("{}: {e}", dir.display()));
    assert!(
        present > 0,
        "{} holds no trace: test_fair_dispatch did not write one",
        dir.display()
    );
    for name in ["teper_fair", "victim", "contention", "replay_jobs"] {
        let (_, r) = load(&dir, name);
        assert!(r.takes > 20, "{name}: {} takes", r.takes);
        assert!(r.out_of_order.is_empty(), "{name}: {:?}", r.out_of_order);
        assert!(
            r.wakes <= 3 * r.takes + 1,
            "{name}: {} wakes for {} runs",
            r.wakes,
            r.takes
        );
    }
    let (events, _) = load(&dir, "teper_fair");
    let runs = busiest_group(&events);
    assert_eq!(runs.len(), 2, "{runs:?}");
    assert!(runs.iter().all(|&n| n >= 5), "{runs:?}");
    let (_, jobs) = load(&dir, "replay_jobs");
    assert!(
        jobs.stretch_ns < TOLERANCE_NS,
        "a worker waited {} ns beside a startable job",
        jobs.stretch_ns
    );
    // The line a pool case's `pinned_by` points at in CI's log.
    eprintln!(
        "dispatch replay: {present} traces from {} replayed as the fair rule; teper runs \
         {runs:?}, longest wait beside a startable job {} ns",
        dir.display(),
        jobs.stretch_ns
    );
}

/// The control: the same workload under rclcpp's own rule starves one of
/// the two timers, which the replay sees.
#[test]
fn the_stock_rule_s_trace_starves_one_timer() {
    let Some(dir) = traces() else {
        eprintln!("SKIP: dispatch replay: PLAY_LAUNCH_DISPATCH_TRACE_DIR is not set");
        return;
    };
    let (events, _) = load(&dir, "teper_stock");
    let runs = busiest_group(&events);
    assert!(
        runs.len() < 2 || runs.iter().any(|&n| n < 5),
        "the stock rule ran both: {runs:?}"
    );
}
