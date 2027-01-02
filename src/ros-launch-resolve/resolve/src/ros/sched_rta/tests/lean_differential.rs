//! #34 (a): the engine against ros-contract's Lean checker, on generated
//! systems, for every certificate format `check` writes.
//!
//! Each system is a launch file, a contract and a plan drawn from a seed:
//! timer nodes and the nodes their messages release, on one CPU or two, at
//! random priorities (ties included), and sometimes play_launch's pinned
//! pool with threads below it, or a set of two CPUs served by global fixed
//! priority, timers their executor sets late. `check`'s own path writes the
//! certificates (formats 1, 4, 5,
//! 6, 7, 9, 10, 11, 12, 13, 14, whichever the system needs), and the real
//! checker reads them. Two ways to disagree, both a failure naming the seed:
//!
//! * a claim the engine wrote that the checker does not answer `bounded`;
//! * a callback the engine left NOT BOUNDED that a certificate claims.
//!
//! How tight the claims are is counted, not asserted: each formats-1-to-5
//! claim one nanosecond lower is asked again and the refusals are printed.
//!
//! A small fixed set of seeds runs on every PR (`just test-lean-rta`); set
//! `LEAN_DIFF_SYSTEMS` (and `LEAN_DIFF_SEED`) for the larger sweep of
//! `just lean-differential`.

use super::*;

/// A small deterministic generator (SplitMix64), so a seed names a system.
struct Seeded(u64);

impl Seeded {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }
    fn pick<'a, T>(&mut self, of: &'a [T]) -> &'a T {
        &of[self.below(of.len() as u64) as usize]
    }
    fn chance(&mut self, in_100: u64) -> bool {
        self.below(100) < in_100
    }
}

/// One generated system, as the three files `run_in` reads.
struct System {
    launch: String,
    contract: String,
    plan: String,
    host: Vec<String>,
    shape: String,
}

fn system(seed: u64) -> System {
    let mut r = Seeded(seed);
    let mut launch = String::from("<launch>\n");
    let mut nodes = String::from("nodes:\n");
    let mut topics = String::from("topics:\n");
    let mut plan = String::from(
        "target: posix\npriority_assignment: manual\n\
         resources: { rt_priority_band: { min: 1, max: 40 } }\noverrides:\n",
    );
    let mut host = quiet();
    let mut shape = Vec::new();
    // Timer nodes, then nodes each released by one earlier node's topic.
    let sources = 1 + r.below(3);
    let consumers = r.below(3);
    let cluster = r.chance(20);
    let late = r.chance(30);
    let mut published: Vec<String> = Vec::new();
    let mut trigger_of: Vec<String> = Vec::new();
    for i in 0..sources + consumers {
        let name = format!("n{i}");
        let topic = format!("t{i}");
        launch += &format!("  <node pkg=\"p\" exec=\"{name}\" name=\"{name}\"/>\n");
        let budget_us = 200 + r.below(4800);
        let prio = 10 + r.below(30);
        let place = if cluster && r.chance(50) {
            shape.push("cluster");
            "cpus: [4, 5]".to_string()
        } else {
            format!("core: {}", r.pick(&[2, 3]))
        };
        let (sub, trigger, latency_ms) = if i < sources {
            trigger_of.push(String::new());
            let hz = *r.pick(&[20u64, 50, 100, 200]);
            (
                String::new(),
                format!("{{ timer: {{ rate: {hz}Hz }} }}"),
                1000 / hz,
            )
        } else {
            let from = r.pick(&published).clone();
            trigger_of.push(from.clone());
            topics = topics.replace(
                &format!(
                    "/{from}: {{ type: std_msgs/msg/Header, pub: [{}]",
                    producer(&from)
                ),
                &format!(
                    "/{from}: {{ type: std_msgs/msg/Header, sub: [{name}/{from}], pub: [{}]",
                    producer(&from)
                ),
            );
            (
                format!("    sub: {{ {from}: {{ link: local }} }}\n"),
                format!("{{ input: [{from}] }}"),
                100,
            )
        };
        nodes += &format!(
            "  {name}:\n{sub}    pub: {{ {topic}: {{}} }}\n    paths:\n      \
             work: {{ trigger: {trigger}, output: [{topic}], max_latency: {latency_ms}ms }}\n"
        );
        topics += &format!("  /{topic}: {{ type: std_msgs/msg/Header, pub: [{name}/{topic}] }}\n");
        // Sometimes a timer its executor can set late (ros-contract #220).
        let sleep = if late && i < sources {
            shape.push("late");
            *r.pick(&[20u64, 200, 2000])
        } else {
            0
        };
        plan += &format!(
            "  {name}: {{ sched_class: SCHED_FIFO, priority: {prio}, {place}, \
             budget: {budget_us}us, sleep_setup: {sleep}us }}\n"
        );
        published.push(topic);
    }
    if consumers > 0 {
        shape.push("messages");
    }
    // play_launch's pinned pool on CPUs 2 and 3, sometimes.
    if r.chance(35) {
        shape.push("pool");
        launch += "  <node_container pkg=\"rclcpp_components\" exec=\"component_container_mt\" \
                   name=\"box\" namespace=\"/\">\n";
        let prio = 10 + r.below(30);
        plan += &format!(
            "  box: {{ sched_class: SCHED_FIFO, priority: {prio}, cpus: [2, 3], sleep_setup: 0us }}\n"
        );
        for k in 0..1 + r.below(3) {
            let name = format!("c{k}");
            let topic = format!("u{k}");
            launch +=
                &format!("    <composable_node pkg=\"p\" plugin=\"p::C{k}\" name=\"{name}\"/>\n");
            let hz = *r.pick(&[20u64, 50, 100]);
            let group = if r.chance(50) {
                "    concurrency: { exclusive: [] }\n"
            } else {
                ""
            };
            nodes += &format!(
                "  {name}:\n{group}    pub: {{ {topic}: {{}} }}\n    paths:\n      \
                 work: {{ trigger: {{ timer: {{ rate: {hz}Hz }} }}, output: [{topic}], \
                 max_latency: {}ms }}\n",
                1000 / hz
            );
            topics +=
                &format!("  /{topic}: {{ type: std_msgs/msg/Header, pub: [{name}/{topic}] }}\n");
            plan += &format!(
                "  {name}: {{ budget: {}us, sleep_setup: 0us }}\n",
                200 + r.below(3000)
            );
        }
        launch += "  </node_container>\n";
        host.push("terms:\n  executor_handoff: { longest: 100us, source: test }\n".into());
    }
    launch += "</launch>";
    // An event chain over the last hop, so routes (formats 7, 10, 18) are
    // written too.
    let mut chains = String::new();
    if consumers > 0 {
        let last = (sources + consumers - 1) as usize;
        let from = trigger_of[last].clone();
        chains = format!(
            "event_chains:\n  hop: {{ trigger: {{ input: [/{from}] }}, output: [/t{last}], \
             max_latency: {}ms }}\n",
            20 + r.below(200)
        );
    }
    let contract = format!("{nodes}{chains}links:\n  local: {{ max_transport: 1ms }}\n{topics}");
    shape.sort();
    shape.dedup();
    System {
        launch,
        contract,
        plan,
        host,
        shape: if shape.is_empty() {
            "one-cpu".into()
        } else {
            shape.join("+")
        },
    }
}

fn producer(topic: &str) -> String {
    format!("n{}/{topic}", &topic[1..])
}

/// Every claim of every certificate, by (case id, task), with its callback
/// and whether it sits in a system (format 6 or 13).
fn claimed(r: &Responses) -> Vec<(String, usize, String, bool)> {
    let mut out = Vec::new();
    // A below-pool core (format 14) is answered under its outer case's id.
    let mut add = |id: &str, case: &Case, names: &[String], system: bool| {
        for k in &case.claims {
            out.push((
                id.to_string(),
                ix(k.task),
                names.get(ix(k.task)).cloned().unwrap_or_default(),
                system,
            ));
        }
    };
    for (case, names) in &r.cases {
        add(&case.id, case, names, false);
    }
    for (system, names) in r.joined_by_streams() {
        for (case, names) in system.cases.iter().zip(names) {
            add(&case.id, case, names, true);
        }
    }
    for (below, names) in &r.below_cases {
        add(&below.id, &below.core, names, false);
    }
    out
}

#[test]
fn the_engine_and_the_lean_checker_agree_on_generated_systems() {
    let Some(exe) = real_checker("the_engine_and_the_lean_checker_agree_on_generated_systems")
    else {
        return;
    };
    let count: u64 = std::env::var("LEAN_DIFF_SYSTEMS")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(24);
    let first: u64 = std::env::var("LEAN_DIFF_SEED")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(1);
    let mut disagree = Vec::new();
    let mut by_shape: BTreeMap<String, (usize, usize, usize, usize, usize)> = BTreeMap::new();
    let (mut asked, mut lower_refused, mut lower_asked) = (0, 0, 0);
    let mut joints: BTreeMap<String, usize> = BTreeMap::new();
    for seed in first..first + count {
        let s = system(seed);
        let host: Vec<&str> = s.host.iter().map(String::as_str).collect();
        let r = run_in(&s.launch, &s.contract, &s.plan, &host, false, false);
        let entry = by_shape.entry(s.shape.clone()).or_default();
        entry.0 += 1;
        let claims = claimed(&r);
        // Pool cases and clusters are answered as a whole; their claims count.
        let pools: usize = r.pool_cases.iter().map(|(_, names)| names.len()).sum();
        let clusters: usize = r
            .clusters
            .iter()
            .filter_map(|(_, c)| c.as_ref().ok())
            .map(|(k, ..)| k.claims.len())
            .sum();
        entry.1 += claims.len() + pools + clusters;
        if claims.is_empty() && pools == 0 && clusters == 0 {
            continue;
        }
        let Checked {
            answers,
            routes: route_answers,
            joint,
            refused,
            ..
        } = run_checker(&exe, &r.certificates().unwrap(), None)
            .unwrap_or_else(|e| panic!("seed {seed}: the checker failed: {e}"));
        asked += answers.len();
        // A case the engine wrote that the checker refused to decode.
        for (id, why) in &refused {
            disagree.push(format!(
                "seed {seed} ({}): case {id:?} refused: {why}",
                s.shape
            ));
        }
        for (id, j) in &joint {
            *joints
                .entry(format!("{id}: {j}").split(": ").nth(1).unwrap().to_string())
                .or_default() += 1;
        }
        // A claim the engine wrote that the checker does not back. In a
        // system, a claim whose releases rest on a stream that does not hold
        // is refused as `unanalysable: releases` by design: it must then have
        // its arithmetic accepted in the single-CPU twin (`-given`), and must
        // not read as proved.
        let given: BTreeMap<&str, Option<&str>> = claims
            .iter()
            .filter(|(id, _, _, system)| !system && id.ends_with("-given"))
            .map(|(id, task, name, _)| {
                (
                    name.as_str(),
                    answers.get(&(id.clone(), *task)).map(String::as_str),
                )
            })
            .collect();
        for (id, task, name, system) in &claims {
            let a = answers.get(&(id.clone(), *task)).map(String::as_str);
            if *system && a == Some("unanalysable: releases") {
                let proved = r
                    .paths
                    .iter()
                    .any(|p| p.callbacks.contains(name) && matches!(p.kind, Kind::Proved { .. }));
                // Format 13: a system whose streams were not shown to hold
                // jointly has its claims refused as a whole, with no twin.
                let not_shown = joint.iter().any(|(_, j)| j != "holds");
                if (given.get(name.as_str()).copied().flatten() != Some("bounded") && !not_shown)
                    || proved
                {
                    disagree.push(format!(
                        "seed {seed} ({}): {name} in {id} rests on a stream that does not hold, \
                         and its twin answered {:?} (proved: {proved})",
                        s.shape,
                        given.get(name.as_str())
                    ));
                }
                continue;
            }
            if a != Some("bounded") {
                disagree.push(format!(
                    "seed {seed} ({}): {name} in {id} answered {a:?}",
                    s.shape
                ));
            }
        }
        // A pool case: every job is answered alike (format 11).
        for (case, names) in &r.pool_cases {
            for (k, name) in names.iter().enumerate() {
                let a = answers.get(&(case.id.clone(), k)).map(String::as_str);
                if a != Some("bounded") {
                    disagree.push(format!(
                        "seed {seed} ({}): pool job {name} in {} answered {a:?}",
                        s.shape, case.id
                    ));
                }
            }
        }
        // A cluster (formats 9, 12): every claim bounded.
        for (_, c) in &r.clusters {
            let Ok((case, names, _)) = c else { continue };
            for k in &case.claims {
                let a = answers
                    .get(&(case.id.clone(), ix(k.task)))
                    .map(String::as_str);
                if a != Some("bounded") {
                    disagree.push(format!(
                        "seed {seed} ({}): cluster claim {} in {} answered {a:?}",
                        s.shape,
                        names.get(ix(k.task)).cloned().unwrap_or_default(),
                        case.id
                    ));
                }
            }
        }
        // A route (formats 7, 10, 18): the checker sums it to the engine's total,
        // and certifies it or says it exceeds its bound.
        for rc in &r.routes {
            entry.4 += 1;
            let id = certificate::routes_id(&r.systems[rc.system].0.id);
            let kind = if rc.legs { "chain" } else { "route" };
            let line = route_answers.get(&(id.clone(), kind, rc.route));
            let total = line.and_then(|v| v["total"].as_u64());
            let answer = line.and_then(|v| v["answer"].as_str());
            // A route over a hop the checker did not bound is unknown, naming
            // the hop: agreement only where that claim really was refused.
            if let Some(hop) = line.map(|v| &v["answer"]["unknown"]["not_bounded"])
                && let (Some(c), Some(t)) = (hop["case"].as_u64(), hop["task"].as_u64())
            {
                let case = &certificate::routes_id(&r.systems[rc.system].0.cases[c as usize].id);
                let said = answers.get(&(case.clone(), t as usize)).map(String::as_str);
                if said == Some("bounded") {
                    disagree.push(format!(
                        "seed {seed} ({}): {kind} {} of {id} is unknown over {case} task {t}, \
                         which the checker bounded",
                        s.shape, rc.route
                    ));
                }
                continue;
            }
            // One that enters by a stream that does not hold (format 18) says
            // so: agreement only where the stream's consumer, the route's
            // first task, was refused too.
            let entry = line.and_then(|v| v["answer"]["unknown"]["entry"]["not_held"].as_u64());
            if let Some(k) = entry {
                let system = &r.systems[rc.system].0;
                let to = system.streams[k as usize].consumer;
                let case = certificate::routes_id(&system.cases[to.case as usize].id);
                let said = answers.get(&(case.clone(), to.task as usize));
                if said.map(String::as_str) == Some("bounded") {
                    disagree.push(format!(
                        "seed {seed} ({}): {kind} {} of {id} enters by stream {k}, which does \
                         not hold, and the checker bounded its consumer, {case} task {}",
                        s.shape, rc.route, to.task
                    ));
                }
                continue;
            }
            if total != Some(rc.total) || !matches!(answer, Some("certified" | "exceeds")) {
                disagree.push(format!(
                    "seed {seed} ({}): {kind} {} of {id} totals {} where the engine wrote {}, \
                     answered {answer:?}",
                    s.shape,
                    rc.route,
                    total.unwrap_or_default(),
                    rc.total
                ));
            }
        }
        // A callback the engine gave no bound that a certificate claims.
        let unbounded: BTreeSet<&str> = r
            .paths
            .iter()
            .filter(|p| matches!(p.kind, Kind::NotBounded))
            .flat_map(|p| p.callbacks.iter().map(String::as_str))
            .collect();
        for (id, _, name, _) in &claims {
            if unbounded.contains(name.as_str()) {
                disagree.push(format!(
                    "seed {seed} ({}): {name} is NOT BOUNDED and {id} claims it",
                    s.shape
                ));
            }
        }
        entry.2 += r
            .paths
            .iter()
            .filter(|p| matches!(p.kind, Kind::Proved { .. }))
            .count();
        entry.3 += unbounded.len();
        // How tight: each single-CPU claim one nanosecond lower.
        if !r.cases.is_empty() {
            let mut lower = r.clone();
            for (case, _) in &mut lower.cases {
                for k in &mut case.claims {
                    k.r = k.r.saturating_sub(1);
                }
            }
            lower.systems.clear();
            lower.pool_cases.clear();
            lower.below_cases.clear();
            lower.clusters.clear();
            lower.routes.clear();
            if let Ok(Checked { answers: a, .. }) =
                run_checker(&exe, &lower.certificates().unwrap(), None)
            {
                for (case, _) in &lower.cases {
                    for k in &case.claims {
                        lower_asked += 1;
                        if a.get(&(case.id.clone(), ix(k.task))).map(String::as_str)
                            != Some("bounded")
                        {
                            lower_refused += 1;
                        }
                    }
                }
            }
        }
    }
    for (shape, (n, claims, proved, unbounded, routes)) in &by_shape {
        eprintln!(
            "lean-diff: {shape}: {n} systems, {claims} claims, {routes} routes, {proved} paths proved, \
             {unbounded} callbacks not bounded"
        );
    }
    eprintln!(
        "lean-diff: {count} systems from seed {first}: {asked} answers; one nanosecond lower, \
         {lower_refused} of {lower_asked} single-CPU claims refused"
    );
    eprintln!("lean-diff: format 13 joint verdicts: {joints:?}");
    assert!(
        asked > 0,
        "no system was certified: the generator is not testing anything"
    );
    assert!(
        lower_asked > 0 && lower_refused * 2 > lower_asked,
        "one nanosecond lower, only {lower_refused} of {lower_asked} claims were refused: the \
         checker is not reading the claims this test writes"
    );
    assert!(
        disagree.is_empty(),
        "{} disagreement(s):\n{}",
        disagree.len(),
        disagree.join("\n")
    );
}

/// One seed's certificates and the checker's raw answer, for a disagreement.
#[test]
#[ignore]
fn dump_seed() {
    let seed: u64 = std::env::var("LEAN_DIFF_SEED").unwrap().parse().unwrap();
    let s = system(seed);
    let host: Vec<&str> = s.host.iter().map(String::as_str).collect();
    let mut r = run_in(&s.launch, &s.contract, &s.plan, &host, false, false);
    eprintln!("{}\n{}\n{}", s.launch, s.contract, s.plan);
    let certs = r.certificates().unwrap();
    eprintln!("CERTS:\n{certs}");
    let exe = real_checker("dump_seed").unwrap();
    let out = std::process::Command::new(&exe)
        .stdin(std::process::Stdio::piped())
        .stdout(std::process::Stdio::piped())
        .spawn()
        .and_then(|mut c| {
            use std::io::Write;
            c.stdin.take().unwrap().write_all(certs.as_bytes())?;
            c.wait_with_output()
        })
        .unwrap();
    eprintln!("ANSWERS:\n{}", String::from_utf8_lossy(&out.stdout));
    r.check_with_lean(&Checker::Found(exe));
    eprintln!("REJECTED: {:?}\nLEAN: {:?}", r.lean_rejected, r.lean);
}
