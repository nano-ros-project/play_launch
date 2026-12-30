//! A cluster under global fixed priority with a dispatch lag and interrupt
//! sources, written as ros-contract's format 12 (#151, v0.3.83) and judged by
//! its checker.
//!
//! Over seeded clusters, each bound `cluster::global_fp_lag_irq` finds passes
//! `cluster::claim_test_irq`, the checker's `claimTestIrq` in Rust, and one
//! nanosecond less does not. With `$RTA_CHECK` naming ros-contract's
//! `rta-check` (v0.3.83 or later), each case also goes to the checker:
//! - every case as found is answered `bounded`, claim by claim;
//! - a twin with one claim one nanosecond lower is refused at that claim
//!   (`not_shown`, `lag_exceeds` or `irq_exceeds`);
//! - the same case with its claims found with the interrupt load left out,
//!   or the lag, is refused wherever the Rust test refuses it, and bounded
//!   only where it passes: the checker and the Rust test agree on every
//!   case.
//!
//! Without `$RTA_CHECK` the checker's part skips, saying so.

use ros_launch_rt_engine::{
    Ns,
    certificate::{ClusterCase, ClusterClaim, Producer},
    cluster::{IrqSource, LevelTask, claim_test_irq, global_fp_lag_irq},
};

/// The case's line as ros-contract's certificate crate writes it, `Err`
/// where the crate refuses it or where it differs from this crate's own
/// serde writer, JSON-equal (#31).
fn line<T: ros_launch_rt_engine::cert_line::CertLine + serde::Serialize>(
    c: &T,
) -> Result<String, String> {
    let l = c.line().map_err(|e| e.to_string())?;
    ros_launch_rt_engine::certificate::same_as_old_writer(c, &l)?;
    Ok(l)
}

const US: Ns = 1_000;

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        self.0 >> 33
    }
    fn pick<T: Copy>(&mut self, xs: &[T]) -> T {
        xs[(self.next() % xs.len() as u64) as usize]
    }
}

fn producer() -> Producer {
    Producer {
        name: "play_launch rt-engine (lean_cluster_irq)".into(),
        version: env!("CARGO_PKG_VERSION").into(),
    }
}

/// A seeded cluster: CPUs, tasks, lag and sources.
fn cluster(seed: u64) -> (u32, Vec<LevelTask>, Ns, Vec<IrqSource>) {
    let mut g = Rng(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1);
    let cpus = g.pick(&[1u32, 2, 2, 3, 4]);
    let n = 2 + (g.next() % 6) as usize;
    let tasks = (0..n)
        .map(|_| {
            let period = g.pick(&[1_000, 2_000, 5_000, 10_000, 20_000]) * US;
            let cost = (period / 50).max(US) * (1 + g.next() % 8);
            LevelTask {
                level: (g.next() % 4) as u32,
                cost,
                period,
                jitter: g.pick(&[0, 0, 50 * US, 200 * US]),
            }
        })
        .collect();
    let lag = g.pick(&[0, 0, 10 * US, 50 * US]);
    let sources = (g.next() % 3) as usize;
    let irq = (0..sources)
        .map(|i| {
            let cost = g.pick(&[2, 5, 20, 50]) * US;
            IrqSource {
                name: format!("irq{i}"),
                cost,
                period: g.pick(&[250, 1_000, 4_000]) * US,
                jitter: 0,
                response: cost,
            }
        })
        .collect();
    (cpus, tasks, lag, irq)
}

/// A case of `tasks` with claims `claims` as stated, not as found.
fn stated(
    id: String,
    cpus: u32,
    tasks: &[LevelTask],
    lag: Ns,
    irq: &[IrqSource],
    claims: &[Option<Ns>],
) -> ClusterCase {
    let mut case = ClusterCase::new(&id, producer(), cpus, tasks.to_vec(), lag, irq.to_vec());
    case.claims = claims
        .iter()
        .enumerate()
        .filter_map(|(task, r)| Some(ClusterClaim { task, r: (*r)? }))
        .collect();
    case
}

/// Whether every claim of `claims` passes the Rust test, as the checker's
/// claims hold jointly. A claim with a task at or above it unclaimed fails.
fn rust_bounded(
    cpus: u32,
    tasks: &[LevelTask],
    lag: Ns,
    irq: &[IrqSource],
    claims: &[Option<Ns>],
) -> bool {
    let r: Vec<Ns> = claims.iter().map(|c| c.unwrap_or(0)).collect();
    claims.iter().enumerate().all(|(k, c)| {
        c.is_none()
            || (tasks
                .iter()
                .enumerate()
                .all(|(i, t)| t.level > tasks[k].level || claims[i].is_some())
                && claim_test_irq(cpus, tasks, lag, irq, &r, k))
    })
}

/// Only the fields format 12 defines: ros-contract v0.3.88 refuses `np` or
/// `requests` (formats 15 and 16) in a format 9 or 12 case, so the writer
/// must never emit them, nor anything else the format lacks.
fn only_format_12_fields(line: &str) {
    let v: serde_json::Value = serde_json::from_str(line).unwrap();
    let keys =
        |o: &serde_json::Value| -> Vec<String> { o.as_object().unwrap().keys().cloned().collect() };
    let within = |o: &serde_json::Value, allowed: &[&str]| {
        for k in keys(o) {
            assert!(allowed.contains(&k.as_str()), "{k} in {line}");
        }
    };
    within(&v, &["format", "id", "producer", "facts", "claims"]);
    within(&v["facts"], &["cluster", "tasks"]);
    within(&v["facts"]["cluster"], &["cpus", "policy", "lag", "irq"]);
    for t in v["facts"]["tasks"].as_array().unwrap() {
        within(t, &["level", "cost", "period", "jitter"]);
    }
    for s in v["facts"]["cluster"]["irq"].as_array().unwrap() {
        within(s, &["name", "cost", "period", "jitter", "R"]);
    }
    for c in v["claims"].as_array().unwrap() {
        within(c, &["task", "R"]);
    }
    assert!(
        !line.contains("\"np\"") && !line.contains("\"requests\""),
        "{line}"
    );
}

#[test]
fn a_cluster_with_lag_and_interrupts_is_certified_as_format_12() {
    let mut lines: Vec<(String, String)> = Vec::new(); // (expect, line)
    let (mut claimed, mut tight, mut irq_out, mut lag_out) = (0, 0, 0, 0);
    for seed in 0..400u64 {
        let (cpus, tasks, lag, irq) = cluster(seed);
        let found = global_fp_lag_irq(cpus, &tasks, lag, &irq);
        let r: Vec<Ns> = found.iter().map(|c| c.unwrap_or(0)).collect();
        for (k, c) in found.iter().enumerate() {
            let Some(rk) = *c else { continue };
            claimed += 1;
            assert!(
                claim_test_irq(cpus, &tasks, lag, &irq, &r, k),
                "{seed}: {k}"
            );
            if rk > tasks[k].cost {
                let mut less = r.clone();
                less[k] = rk - 1;
                assert!(
                    !claim_test_irq(cpus, &tasks, lag, &irq, &less, k),
                    "{seed}: {k}: one less passes"
                );
            }
        }
        if found.iter().all(Option::is_none) {
            continue;
        }
        let case = ClusterCase::new(
            &format!("c{seed}"),
            producer(),
            cpus,
            tasks.clone(),
            lag,
            irq.clone(),
        );
        lines.push(("bounded".into(), line(&case).unwrap()));
        // One nanosecond under, at the least urgent claim with room.
        if let Some(k) = (0..tasks.len())
            .filter(|&k| found[k].is_some_and(|rk| rk > tasks[k].cost))
            .max_by_key(|&k| tasks[k].level)
        {
            let mut less = found.clone();
            less[k] = less[k].map(|x| x - 1);
            tight += 1;
            lines.push((
                format!("refused:{k}"),
                line(&stated(
                    format!("c{seed}-less"),
                    cpus,
                    &tasks,
                    lag,
                    &irq,
                    &less,
                ))
                .unwrap(),
            ));
        }
        // The interrupt load left out of the analysis, stated in the case.
        if !irq.is_empty() {
            let without = global_fp_lag_irq(cpus, &tasks, lag, &[]);
            let expect = if rust_bounded(cpus, &tasks, lag, &irq, &without) {
                "bounded".to_string()
            } else {
                irq_out += 1;
                "refused".to_string()
            };
            if without.iter().all(Option::is_none) {
                // No claim, no answer: nothing to judge.
                continue;
            }
            lines.push((
                expect,
                line(&stated(
                    format!("c{seed}-noirq"),
                    cpus,
                    &tasks,
                    lag,
                    &irq,
                    &without,
                ))
                .unwrap(),
            ));
        }
        // The lag left out likewise.
        if lag > 0 {
            let without = global_fp_lag_irq(cpus, &tasks, 0, &irq);
            let expect = if rust_bounded(cpus, &tasks, lag, &irq, &without) {
                "bounded".to_string()
            } else {
                lag_out += 1;
                "refused".to_string()
            };
            if without.iter().all(Option::is_none) {
                // No claim, no answer: nothing to judge.
                continue;
            }
            lines.push((
                expect,
                line(&stated(
                    format!("c{seed}-nolag"),
                    cpus,
                    &tasks,
                    lag,
                    &irq,
                    &without,
                ))
                .unwrap(),
            ));
        }
    }
    eprintln!(
        "format 12: {claimed} claims in {} lines; {tight} one under, {irq_out} refused without the \
         interrupts, {lag_out} without the lag",
        lines.len()
    );
    for (_, line) in &lines {
        only_format_12_fields(line);
    }
    assert!(claimed > 500 && tight > 100 && irq_out > 20 && lag_out > 20);
    let Ok(exe) = std::env::var("RTA_CHECK") else {
        eprintln!("SKIP: lean-rta: $RTA_CHECK names no rta-check executable (format 12)");
        return;
    };
    let input: String = lines.iter().map(|(_, l)| format!("{l}\n")).collect();
    let answers = ask(&exe, input);
    let mut by_id: std::collections::BTreeMap<String, Vec<serde_json::Value>> = Default::default();
    for a in answers {
        let id = a["id"].as_str().expect("an id").to_string();
        by_id.entry(id).or_default().push(a);
    }
    for (expect, line) in &lines {
        let v: serde_json::Value = serde_json::from_str(line).unwrap();
        let id = v["id"].as_str().unwrap();
        let got = by_id.get(id).unwrap_or_else(|| panic!("{id}: no answer"));
        assert_eq!(
            got.len(),
            v["claims"].as_array().unwrap().len(),
            "{id}: one answer a claim"
        );
        let all_bounded = got.iter().all(|a| a["answer"] == "bounded");
        match expect.as_str() {
            "bounded" => assert!(all_bounded, "{id}: {got:?}"),
            e => {
                assert!(!all_bounded, "{id}: bounded: {line}");
                if let Some(k) = e.strip_prefix("refused:") {
                    let k: u64 = k.parse().unwrap();
                    let at = got.iter().find(|a| a["task"] == k).unwrap();
                    assert!(
                        ["not_shown", "lag_exceeds", "irq_exceeds"]
                            .contains(&at["answer"].as_str().unwrap_or("")),
                        "{id}: {at}"
                    );
                }
            }
        }
        if all_bounded && !v["facts"]["cluster"]["irq"].as_array().unwrap().is_empty() {
            assert!(
                got.iter().all(|a| a["assumed"]["irq"].is_array()),
                "{id}: {got:?}"
            );
        }
    }
    eprintln!(
        "lean-rta: format 12: {} lines answered as expected",
        lines.len()
    );
}

/// rta-check's answers, one line each.
fn ask(exe: &str, input: String) -> Vec<serde_json::Value> {
    use std::io::Write;
    let mut child = std::process::Command::new(exe)
        .stdin(std::process::Stdio::piped())
        .stdout(std::process::Stdio::piped())
        .spawn()
        .unwrap_or_else(|e| panic!("{exe}: {e}"));
    let mut stdin = child.stdin.take().unwrap();
    let writer = std::thread::spawn(move || stdin.write_all(input.as_bytes()));
    let out = child.wait_with_output().unwrap();
    writer.join().unwrap().unwrap();
    assert!(out.status.success(), "{exe} failed");
    String::from_utf8_lossy(&out.stdout)
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect()
}
