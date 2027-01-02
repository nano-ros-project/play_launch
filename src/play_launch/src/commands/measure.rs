//! `play_launch measure` — turn a recorded run into declared costs (phase 58 W2).
//!
//! Reads `play_log/<ts>/interception/events.jsonl` plus the SystemModel that
//! run came from, and prints a platform-file fragment on stdout. It never
//! writes anything back: what a node is allowed to consume is the integrator's
//! decision, and a tool that edited the platform file would be making it.
//!
//! What comes out is what THIS machine did on THIS run. It is not a WCET, and
//! the header says so — the difference matters, because `budget_us` is used
//! downstream as an upper bound.

use eyre::{Context, bail};
use std::{
    collections::{BTreeMap, BTreeSet, HashMap},
    path::{Path, PathBuf},
};

use crate::interception::measure::{
    self, HazardObservation, HazardSpec, NotMeasured, Outcome, PathResult, PathSpec, Run,
};
use ros_launch_manifest_model::SystemModel;

/// Arguments for `play_launch measure`.
#[derive(clap::Args)]
pub struct MeasureArgs {
    /// Run directory (`play_log/<timestamp>`), or the `interception/` dir
    /// inside one, or the `events.jsonl` file itself.
    pub run_dir: PathBuf,

    /// SystemModel the run was launched from — supplies the declared paths
    /// the measurements are attributed to.
    #[arg(long, value_name = "PATH")]
    pub model: PathBuf,
}

pub fn handle_measure(args: &MeasureArgs) -> eyre::Result<()> {
    // #375: figures from a run that turned a composable's intra-process
    // comms off are not that composable's production figures.
    print!("{}", render_intra_process_off(&args.run_dir));
    // #628: the middleware threads as tasks, from a measurement run's
    // `middleware_jobs.json` (`--measure-middleware`).
    let middleware = render_middleware(&args.run_dir);
    if let Some(m) = &middleware {
        print!("{}", m.comments);
    }
    // Phase 95: the service calls the run made, from `calls.json`, which is
    // written whenever interception ran (no `--record-events` needed).
    let calls = find_calls(&args.run_dir);
    let events_path = match resolve_events_path(&args.run_dir) {
        Ok(p) => p,
        Err(e) => {
            let Some((calls_path, snap)) = calls else {
                // A middleware measurement run needs no events.
                if let Some(m) = &middleware {
                    let target = read_model(&args.model)
                        .ok()
                        .and_then(|m| m.meta.target.clone())
                        .unwrap_or_else(|| "posix".into());
                    print!("{}", with_lines(String::new(), &m.lines, &target));
                    return Ok(());
                }
                return Err(e);
            };
            let model = read_model(&args.model)?;
            print!(
                "# play_launch measure\n#   run:   {}\n#   model: {}\n#   no events.jsonl: \
                 only the service calls are measured\n",
                calls_path.display(),
                args.model.display()
            );
            print!("{}", render_calls(&snap, &model));
            // Discovery needs no events either (#264).
            let discovery = render_discovery(&args.run_dir, &model);
            print!("{discovery}");
            if let Some(m) = &middleware {
                let target = model.meta.target.as_deref().unwrap_or("posix");
                print!("{}", after_measured(&discovery, &m.lines, target));
            }
            return Ok(());
        }
    };
    let body = std::fs::read_to_string(&events_path)
        .wrap_err_with(|| format!("reading {}", events_path.display()))?;
    let run = measure::parse_run(&body);

    let model = read_model(&args.model)?;

    // Phase 97 P3: each declared link's bound, proposed from this run.
    let links = render_links(&body, &model, &events_path);
    print!("{links}");
    // rlm v0.3.37 (register K12): each timer path's tolerance on this target,
    // under the same `measured:` key when the links opened it.
    let timers = render_timers(&run, &model, &events_path);
    let mut opened = links.contains("\nmeasured:\n");
    print!("{}", under_measured(&timers, "timers", &mut opened));
    // Register K33: the data age each subscriber with a `max_latency` saw, for
    // the platform file's `measured.ages`.
    let ages = render_ages(&run, &model, &events_path);
    print!("{}", under_measured(&ages, "ages", &mut opened));
    // ros-contract v0.3.70 (#264): each subscriber's time to match, an
    // upper bound from the run's `discovery.json`.
    print!(
        "{}",
        under_measured(
            &render_discovery(&args.run_dir, &model),
            "discovery",
            &mut opened
        )
    );
    // play_launch #185: how late an input that arrives once per cycle of a
    // source timer was taken. A comment, never a key: it is the source
    // timer's `jitter` plus the route's response spread, both keys already.
    print!("{}", render_arrivals(&run, &model));

    let specs = path_specs(&model);
    if specs.is_empty()
        && let Some((_, snap)) = &calls
    {
        print!("{}", header(&run, &events_path, &args.model));
        print!("{}", render_calls(snap, &model));
        return Ok(());
    }
    if specs.is_empty() {
        bail!(
            "{} declares no node paths, so there is nothing to attribute measurements to.\n\
             Costs are measured per declared path (`paths:` on a node in the contract); \
             a model resolved without contracts carries none.",
            args.model.display()
        );
    }

    let results = measure::measure(&run, &specs);
    // Registers K19, K33: each path's response, worst and best case, for the
    // platform file's `measured.paths` (the best case is what `jitter-range`
    // reads as the path's `min_latency` on this target).
    let paths = render_measured_paths(&results, &events_path);
    print!("{}", under_measured(&paths, "paths", &mut opened));
    // #344: what waking play_launch's own executor for a timer costs.
    let target = model.meta.target.as_deref().unwrap_or("posix");
    let alarm = render_timer_alarm(&events_path, target);
    // #583 (ros-contract K59): the silence monitor's and the clock's facts,
    // under the same `measured.<target>` block as the alarm.
    let alarm = with_k59(alarm, &args.run_dir, target);
    // #628: the middleware threads as tasks, under the same target.
    let alarm = match &middleware {
        Some(m) => with_lines(alarm, &m.lines, target),
        None => alarm,
    };
    print!("{}", under_measured(&alarm, target, &mut opened));
    print!(
        "{}",
        render(&results, &run, &events_path, &args.model, &model)
    );
    if let Some((_, snap)) = &calls {
        print!("{}", render_calls(snap, &model));
    }

    // Phase 71: hazards. Observed fault → reaction, against the declared
    // fault-tolerant time interval. Only printed when the model declares any.
    let hazard_specs = hazard_specs(&model);
    if !hazard_specs.is_empty() {
        let observed = measure::observe_hazards(&run, &hazard_specs);
        print!("{}", render_hazards(&hazard_specs, &observed));
    }
    Ok(())
}

/// Everything `observe_hazards` needs, read off the model: this is the
/// consumer of `contracts.hazards`, `on_violation.within_ms`/`mechanism` (model fields) and
/// `safe_state.settle_ms` on the model side.
fn hazard_specs(model: &SystemModel) -> Vec<HazardSpec> {
    use ros_launch_manifest_model::DetectMechanism;
    let c = &model.contracts;
    c.hazards
        .iter()
        .map(|(key, h)| {
            let guards: Vec<String> = h.monitors.iter().flat_map(|g| g.members.clone()).collect();
            // Phase 75: the reaction may name a MODE, and the sinks are then
            // its fallback sequence's (phase 103 D4: every level, not only
            // the last, as the checker charges them).
            // rlm v0.3.18: only the levels the hazard runs (a level that
            // requires a loss this fault does not cause is not one).
            let sinks: Vec<String> = crate::runtime_enforcement::view::hazard_sinks(c, h);
            // The sink's settle: any node path whose safe_state emits onto a
            // sink topic.
            let settle_ms = c
                .node_paths
                .values()
                .filter_map(|p| {
                    let ss = p.safe_state.as_ref()?;
                    sinks
                        .iter()
                        .any(|t| {
                            model
                                .structure
                                .topics
                                .get(t)
                                .is_some_and(|w| w.publishers.contains(&ss.emits))
                        })
                        .then_some(ss.settle_ms)
                        .flatten()
                })
                .fold(None, |acc: Option<f64>, v| {
                    Some(acc.map_or(v, |a| a.max(v)))
                });
            // Reaction edges on the guards: per-hop promises and how they
            // are observed.
            let mut within = Vec::new();
            let mut via_diagnostics = false;
            for guard in &guards {
                let Some(w) = model.structure.topics.get(guard) else {
                    continue;
                };
                for sub in &w.subscribers {
                    if let Some(ov) = c
                        .sub_endpoints
                        .get(sub)
                        .and_then(|s| s.on_violation.as_ref())
                    {
                        if let Some(ms) = ov.within_ms {
                            within.push((sub.clone(), ms));
                        }
                        via_diagnostics |= ov.mechanism == DetectMechanism::Diagnostics;
                    }
                }
            }
            HazardSpec {
                key: key.clone(),
                guards,
                sinks,
                ftti_ms: h.ftti_ms,
                settle_ms,
                within,
                via_diagnostics,
                levels: crate::runtime_enforcement::view::level_deadlines(model, h),
            }
        })
        .collect()
}

fn render_hazards(specs: &[HazardSpec], observed: &[HazardObservation]) -> String {
    let mut out = String::new();
    out.push_str(
        "\n# Hazards — observed fault → reaction. The fault is the guard's last publish;\n\
         # the reaction is the first publish on the reaction's sink after it. The plant's\n\
         # settle is not observable from messages, so it is added from the contract.\n",
    );
    for spec in specs {
        let obs: Vec<&HazardObservation> = observed.iter().filter(|o| o.key == spec.key).collect();
        if obs.is_empty() {
            out.push_str(&format!(
                "#   {}: no guard went silent during this run — nothing to observe\n",
                spec.key
            ));
            continue;
        }
        for o in obs {
            let Some(react) = o.reaction_ms() else {
                out.push_str(&format!(
                    "#   {}: '{}' went silent at +{:.1}s and NOTHING reacted on {} before the run ended\n",
                    spec.key,
                    o.guard,
                    o.alive_ms / 1000.0,
                    spec.sinks.join(", ")
                ));
                continue;
            };
            let settle = spec.settle_ms.unwrap_or(0.0);
            let total = react + settle;
            let verdict = match spec.ftti_ms {
                Some(ftti) if total <= ftti => {
                    format!("fits ftti {ftti:.2}ms with {:.2}ms of slack", ftti - total)
                }
                Some(ftti) => format!("EXCEEDS ftti {ftti:.2}ms by {:.2}ms", total - ftti),
                None => "no ftti declared".to_string(),
            };
            out.push_str(&format!(
                "#   {}: '{}' went silent after {:.1}s; reaction on the sink {react:.2}ms later",
                spec.key,
                o.guard,
                o.alive_ms / 1000.0
            ));
            if o.observed_at_take {
                out.push_str(
                    " (observed_at: take -- the sink is published off-host, so this is its \
                     first host take and includes the link hop)",
                );
            }
            if let Some(d) = o.detection_ms() {
                out.push_str(&format!(" (reported on /diagnostics at {d:.2}ms)"));
            }
            out.push_str(&format!(
                "\n#     observed {react:.2}ms + settle {settle:.2}ms = {total:.2}ms — {verdict}\n"
            ));
            for (sub, w) in &spec.within {
                out.push_str(&format!("#     {sub} promised to react within {w:.2}ms\n"));
            }
            // rlm v0.3.18 (#6): each level's own deadline, from the fault to
            // the first publish on the level's output, plus its settle.
            for (l, at) in spec.levels.iter().zip(&o.levels_ns) {
                match at {
                    Some(t) => {
                        let seen = t.saturating_sub(o.fault_ns) as f64 / 1e6;
                        let settle = l.settle_ms.unwrap_or(0.0);
                        let total = seen + settle;
                        out.push_str(&format!(
                            "#     level '{}': entered {seen:.2}ms + settle {settle:.2}ms = \
                             {total:.2}ms -- {} its within {:.2}ms\n",
                            l.level,
                            if total <= l.within_ms {
                                "fits"
                            } else {
                                "EXCEEDS"
                            },
                            l.within_ms
                        ));
                    }
                    None => out.push_str(&format!(
                        "#     level '{}': nothing published on {} after the fault (within \
                         {:.2}ms not observed)\n",
                        l.level,
                        l.outputs.join(", "),
                        l.within_ms
                    )),
                }
            }
        }
    }
    out
}

fn read_model(path: &Path) -> eyre::Result<SystemModel> {
    let text =
        std::fs::read_to_string(path).wrap_err_with(|| format!("reading {}", path.display()))?;
    let model = SystemModel::from_yaml_str(&text)
        .wrap_err_with(|| format!("parsing {}", path.display()))?;
    // No run is made from a partial model (`up` refuses it, #406), and the
    // bounds `measure` proposes are for the declared paths of a complete
    // one: a partial model's would be missing what it left out.
    ros_launch_resolve::verbs::missing_packages::refuse_partial(&model, path, "measure")?;
    Ok(model)
}

/// `calls.json` beside `events.jsonl` (phase 95): under the run directory,
/// its `interception/` subdirectory, or beside a file argument. `None` when
/// absent or unreadable.
fn find_calls(arg: &Path) -> Option<(PathBuf, crate::interception::CallSnapshot)> {
    let mut candidates = vec![arg.join("calls.json"), arg.join("interception/calls.json")];
    if let Some(dir) = arg.parent() {
        candidates.push(dir.join("calls.json"));
    }
    candidates.into_iter().find_map(|c| {
        let text = std::fs::read_to_string(&c).ok()?;
        let snap = serde_json::from_str(&text).ok()?;
        Some((c, snap))
    })
}

/// The contract key of the client `node` -> `service` (`nodes.<node>.cli.
/// <endpoint>`), from the service's wiring in the model; `None` when the
/// model does not list such a client.
fn client_key(model: &SystemModel, node: &str, service: &str) -> Option<String> {
    let wiring = model.structure.services.get(service)?;
    let prefix = format!("{}/", node.trim_end_matches('/'));
    wiring.client.iter().find_map(|r| {
        let ep = r.strip_prefix(&prefix)?;
        (!ep.contains('/')).then(|| format!("nodes.{}.cli.{ep}", node.trim_start_matches('/')))
    })
}

/// Phase 95: the request legs the run timed, as contract `max_transport`
/// comments, maximum first as for `budget_us`; and whether the middleware
/// filled each request's source timestamp (what `stale_after` needs).
fn render_calls(snap: &crate::interception::CallSnapshot, model: &SystemModel) -> String {
    let mut out = String::new();
    if snap.clients.is_empty() && snap.servers.is_empty() {
        return out;
    }
    out.push_str(
        "\n# Measured request legs -- observations of the target this run was on, so they\n\
         # belong in its platform file as `measured.links.<l>.max` for the link the client\n\
         # names (`cli.<e>.link: <l>`; rlm v0.3.37), beside the contract's designed\n\
         # `links.<l>.max_transport`, which a reaction route's success branch is charged. The\n\
         # leg is the client's send to the server's take, on one host's monotonic clock, for\n\
         # every request a server of this run was seen to take. The value is the observed\n\
         # MAXIMUM; p50/p99 are for judgement. Like budget_us, this is what this machine did\n\
         # on this run, not a bound:\n",
    );
    for c in &snap.clients {
        let label = format!("{} -> {}", c.node, c.service);
        let Some(leg) = &c.request_leg else {
            out.push_str(&format!(
                "#   {label}: not measured: {} sent, {} answered, and no server of this run \
                 was seen to take one\n",
                c.sent, c.answered,
            ));
            continue;
        };
        out.push_str(&format!(
            "#   {label}: request leg min {:.3} p50 {:.3} p99 {:.3} max {:.3} ms  n={}\n",
            leg.min_ms, leg.p50_ms, leg.p99_ms, leg.max_ms, leg.n
        ));
        match client_key(model, &c.node, &c.service) {
            Some(key) => out.push_str(&format!(
                "#   {key}.link -> measured.links.<l>.max: {:.3}ms\n",
                leg.max_ms
            )),
            None => out.push_str(
                "#     (the model lists no such client, so there is no contract key to name)\n",
            ),
        }
    }
    let taken: Vec<_> = snap.servers.iter().filter(|s| s.taken > 0).collect();
    if !taken.is_empty() {
        out.push_str(
            "#\n# Requests' source timestamps, as the middleware filled them (`srv.<e>.stale_after`\n\
             # refuses a request by it, so it must be there):\n",
        );
        for s in taken {
            out.push_str(&format!(
                "#   {} ({}): {} taken, source timestamp on {}, absent on {}\n",
                s.service, s.node, s.taken, s.source_timestamp_filled, s.source_timestamp_zero
            ));
        }
    }
    out
}

/// Accept a run directory, its `interception/` subdirectory, or the file.
fn resolve_events_path(arg: &Path) -> eyre::Result<PathBuf> {
    let candidates = [
        arg.to_path_buf(),
        arg.join("events.jsonl"),
        arg.join("interception/events.jsonl"),
    ];
    for c in candidates {
        if c.is_file() {
            return Ok(c);
        }
    }
    bail!(
        "no events.jsonl under {}.\n\
         `measure` reads the per-message record the interception layer writes, \
         which is off unless asked for: pass `--record-events` (or set \
         `interception.events: true` in the `--config` file), or switch it on \
         while the run goes with the web UI's \"Record events\" toggle. It also needs \
         interception itself, which a system with no contract does not run by \
         default: `--interception on`, or `interception.enabled: true` (with \
         `stats: true`, which produces the publish/take events).",
        arg.display()
    )
}

/// The edges the model routes over a declared link: each subscriber endpoint
/// that names one, on the topic `structure.topics` wires it to.
fn link_edges(model: &SystemModel) -> Vec<ros_launch_resolve::ros::link_samples::LinkEdge> {
    let mut out = Vec::new();
    for (topic, wiring) in &model.structure.topics {
        for ep in &wiring.subscribers {
            let Some(sub) = model.contracts.sub_endpoints.get(ep) else {
                continue;
            };
            let Some(link) = &sub.link else { continue };
            let Some((node, _)) = ep.rsplit_once('/') else {
                continue;
            };
            out.push(ros_launch_resolve::ros::link_samples::LinkEdge {
                link: link.clone(),
                topic: topic.clone(),
                sub_node: node.to_string(),
                bound_ms: sub.max_transport_ms.unwrap_or(0.0),
            });
        }
    }
    out
}

/// Phase 97 P3, amended by rlm v0.3.37 (contract-semantics.md section 7
/// decision 4): each declared link's observed transport, as a
/// `measured: { links: ... }` fragment for THIS target's platform file. The
/// observation is raw, with no margin (a margin is a design choice, in the
/// contract's `max_transport`), and the run is named. A link the run did not
/// cross is said to be unmeasured. Empty when the model declares no link.
fn render_links(events: &str, model: &SystemModel, events_path: &Path) -> String {
    use ros_launch_resolve::ros::link_samples::observe;
    if model.contracts.links.is_empty() {
        return String::new();
    }
    let edges = link_edges(model);
    let obs = observe(events, &edges);
    let run = events_path
        .parent()
        .and_then(|p| {
            if p.ends_with("interception") {
                p.parent()
            } else {
                Some(p)
            }
        })
        .unwrap_or(events_path)
        .display()
        .to_string();
    let mut out = String::from(
        "\n# links: what this run observed, publish -> take, for the platform file of the \
         target it ran on.\n# Only processes this run intercepted are seen, on one clock; a \
         subscriber on another host takes nothing here, and its link is reported \
         unmeasured.\nmeasured:\n  links:\n",
    );
    for (name, l) in &model.contracts.links {
        let o = obs.get(name);
        match o.and_then(|o| o.max_ms().map(|m| (m, o.samples_ms.len()))) {
            Some((max, n)) => out.push_str(&format!(
                "    {name}: {{ max: {max:.2}ms, n: {n}, run: \"{run}\" }}   # designed bound \
                 {:.2}ms{}\n",
                l.max_transport_ms,
                if max > l.max_transport_ms {
                    "; this run is OVER it (`check` reports link-measured-exceeds on this target)"
                } else {
                    ""
                }
            )),
            None => out.push_str(&format!(
                "    # {name}: unmeasured -- no message across it in this run (designed \
                 {:.2}ms). {}\n",
                l.max_transport_ms,
                if l.synced {
                    "Its clocks are synced: measure it at the receiver (the stamp's age)."
                } else {
                    "Its clocks are not synced: across hosts only the inter-arrival gap can be \
                     timed, and the transport cannot be measured from this record."
                }
            )),
        }
    }
    out
}

/// Each timer path's release jitter on this target, as
/// `measured.timers.<node>/<path>.jitter` for the platform file (rlm v0.3.37,
/// registers K9 and K12; play_launch #185): the take jitter J, how late a
/// callback started after its nominal instant.
///
/// The largest gap between two of the path's publishes, minus the period, is
/// printed under it as a comment and never written as the key: it holds the
/// spread of the callback's own work, which a `min_rate` bound adds itself,
/// from `measured.paths` (rlm v0.3.68, register K53). Nor may it stand in for
/// a J the run did not record, since it may be below J. Empty when no timer
/// path has either figure.
fn render_timers(recorded: &Run, model: &SystemModel, events_path: &Path) -> String {
    use crate::interception::measure::Dir;
    use ros_launch_manifest_sched::EffectiveTrigger;
    // (node FQN, topic FQN) -> publish times, ns.
    let mut pubs: HashMap<(&str, &str), Vec<u64>> = HashMap::new();
    for e in recorded.events.iter().filter(|e| e.d == Dir::Publish) {
        if let Some(topic) = recorded.topics.get(&e.h) {
            pubs.entry((&e.n, topic)).or_default().push(e.t);
        }
    }
    let specs = path_specs(model);
    let run = events_path
        .parent()
        .and_then(|p| {
            if p.ends_with("interception") {
                p.parent()
            } else {
                Some(p)
            }
        })
        .unwrap_or(events_path)
        .display()
        .to_string();
    let mut rows: Vec<String> = Vec::new();
    let mut unrecorded: Vec<String> = Vec::new();
    for (key, path) in &model.contracts.node_paths {
        let Some(EffectiveTrigger::Timer { rate_hz }) = path.trigger else {
            continue;
        };
        if rate_hz <= 0.0 {
            continue;
        }
        let Some((node, _)) = key.rsplit_once('/') else {
            continue;
        };
        let period_ns = 1e9 / rate_hz;
        let mut worst: Option<(f64, usize)> = None;
        for ep in &path.output {
            let Some(topic) = model
                .structure
                .topics
                .iter()
                .find(|(_, w)| w.publishers.contains(ep))
                .map(|(t, _)| t.as_str())
            else {
                continue;
            };
            let Some(times) = pubs.get_mut(&(node, topic)) else {
                continue;
            };
            times.sort_unstable();
            if times.len() < 2 {
                continue;
            }
            let max_gap = times.windows(2).map(|w| w[1] - w[0]).max().unwrap_or(0) as f64;
            let jitter_ms = ((max_gap - period_ns) / 1e6).max(0.0);
            let n = times.len();
            worst = Some(match worst {
                Some((j, m)) if j >= jitter_ms => (j, m),
                _ => (jitter_ms, n),
            });
        }
        let late = specs.iter().find(|s| s.key == *key).and_then(|s| {
            // A timer path's inputs are read, not what starts it.
            let spec = PathSpec {
                inputs: Vec::new(),
                ..s.clone()
            };
            measure::take_jitter(recorded, &spec)
        });
        match (late, worst) {
            (Some(l), gap) => {
                rows.push(format!(
                    "    {key}: {{ jitter: {:.2}ms, n: {}, run: \"{run}\" }}\n    \
                     #   p99 {:.2}ms; the latest start was {:.1}s after the first\n",
                    f64::from(l.max_us) / 1e3,
                    l.n,
                    f64::from(l.p99_us) / 1e3,
                    l.at_s
                ));
                if let Some((gap_ms, _)) = gap {
                    rows.push(format!(
                        "    #   publish gap: {gap_ms:.2}ms over the period\n"
                    ));
                }
            }
            (None, Some((gap_ms, n))) => unrecorded.push(format!(
                "#   {key}: publish gap {gap_ms:.2}ms over the period, n={n}; take jitter J \
                 was not recorded\n"
            )),
            (None, None) => {}
        }
    }
    let mut out = String::new();
    if !unrecorded.is_empty() {
        out = format!(
            "\n# timers without a `jitter`: the run did not record how late these timers' \
             callbacks started, and\n# the publish gap alone may be below that. Run again with \
             this version, recording events from the\n# start (`--record-events`), to measure \
             it:\n{}",
            unrecorded.concat()
        );
    }
    if rows.is_empty() {
        return out;
    }
    out + &format!(
        "\n# timers: each timer path's release jitter J on the target this run was on: how late a \
         callback started\n# after its nominal instant, without its own run time. A polled \
         input's outage bound is period + J. The\n# publish gap (the longest between two \
         publishes, less the period) also holds the spread of the\n# callback's work, which a \
         min_rate bound takes from `paths:`, so merge both under the platform\n# file's \
         `measured:`.\nmeasured:\n  timers:\n{}",
        rows.concat()
    )
}

/// The period of the source timer an endpoint's topic arrives once per
/// cycle of, ns (play_launch #185): the topic has one publishing path, and
/// that path is a timer's, or is released by exactly one input whose topic
/// arrives once per cycle in turn. `None` where any step has several
/// publishers or inputs, or no timer is reached.
fn cycle_period_ns(model: &SystemModel, topic: &str) -> Option<f64> {
    use ros_launch_manifest_sched::EffectiveTrigger;
    let topic_of = |ep: &str| {
        model
            .structure
            .topics
            .iter()
            .find(|(_, w)| w.publishers.iter().chain(&w.subscribers).any(|e| e == ep))
            .map(|(t, _)| t.as_str())
    };
    let mut topic = topic;
    // A walk of more steps than there are paths has gone round a loop.
    for _ in 0..=model.contracts.node_paths.len() {
        let wiring = model.structure.topics.get(topic)?;
        let mut publishing = model
            .contracts
            .node_paths
            .values()
            .filter(|p| p.output.iter().any(|ep| wiring.publishers.contains(ep)));
        let path = publishing.next()?;
        if publishing.next().is_some() {
            return None;
        }
        match &path.trigger {
            Some(EffectiveTrigger::Timer { rate_hz }) if *rate_hz > 0.0 => {
                return Some(1e9 / rate_hz);
            }
            Some(EffectiveTrigger::Input(eps)) if eps.len() == 1 => topic = topic_of(&eps[0])?,
            _ => return None,
        }
    }
    None
}

/// The arrival jitter of each input-triggered path's one input, where that
/// input arrives once per cycle of a source timer ([`cycle_period_ns`],
/// [`measure::arrival_jitter`]): on the source timer's grid, how late each
/// take came, raw. Printed as comments and never as a key: it is the source
/// timer's take jitter plus the upstream route's response spread, which
/// `measured.timers` and `measured.paths` already state, and a third
/// spelling of their sum could disagree with them (ros-contract's ruling on
/// #185). It falsifies them: a lateness above their sum means one is wrong.
fn render_arrivals(recorded: &Run, model: &SystemModel) -> String {
    use crate::interception::measure::{ArrivalUnmeasured, Dir};
    use ros_launch_manifest_sched::EffectiveTrigger;
    let mut rows: Vec<String> = Vec::new();
    for spec in path_specs(model) {
        let Some(path) = model.contracts.node_paths.get(&spec.key) else {
            continue;
        };
        let (Some(EffectiveTrigger::Input(eps)), [topic]) = (&path.trigger, &spec.inputs[..])
        else {
            continue;
        };
        if eps.len() != 1 {
            continue;
        }
        let Some(period_ns) = cycle_period_ns(model, topic) else {
            continue;
        };
        let takes: Vec<u64> = recorded
            .events
            .iter()
            .filter(|e| {
                e.d == Dir::Take
                    && e.n == spec.node
                    && recorded.topics.get(&e.h).is_some_and(|t| t == topic)
            })
            .map(|e| e.t)
            .collect();
        let period_ms = period_ns / 1e6;
        rows.push(match measure::arrival_jitter(&takes, period_ns) {
            Ok(j) => format!(
                "#   {}: {topic} taken up to {:.2}ms late on a {period_ms:.2}ms grid, \
                 p99 {:.2}ms, n={}; the latest {:.1}s after the first\n",
                spec.key,
                f64::from(j.max_us) / 1e3,
                f64::from(j.p99_us) / 1e3,
                j.n,
                j.at_s
            ),
            Err(ArrivalUnmeasured::TooFewTakes) => format!(
                "#   {}: {topic} taken {} time(s), too few to measure\n",
                spec.key,
                takes.len()
            ),
            Err(ArrivalUnmeasured::SeveralPerCycle) => format!(
                "#   {}: {topic} was taken more than once in a {period_ms:.2}ms cycle, so it \
                 does not arrive once per cycle\n",
                spec.key
            ),
        });
    }
    if rows.is_empty() {
        return String::new();
    }
    format!(
        "\n# arrivals: each input-triggered path whose one input arrives once per cycle of a \
         source timer, and\n# how late it took that input after the tick's nominal instant, \
         raw, the way a timer path's\n# `jitter` is measured. Not a key: it is the source timer's \
         `jitter` plus the route's\n# response spread (`measured.paths`, max less min per hop), \
         and a lateness above that sum\n# means one of them is wrong.\n{}",
        rows.concat()
    )
}

/// `block` (a `measured:` fragment opening `measured:\n  <section>:`)
/// printed under one `measured:` key: the first section opens it, the rest
/// continue it, so stdout holds a single mapping a platform file can take.
fn under_measured(block: &str, section: &str, opened: &mut bool) -> String {
    let head = format!("\nmeasured:\n  {section}:");
    if !block.contains(&head) {
        // Nothing measured: empty, or comments only.
        block.to_string()
    } else if *opened {
        block.replacen(&head, &format!("\n  {section}:"), 1)
    } else {
        *opened = true;
        block.to_string()
    }
}

/// The run directory a fragment's `run:` names.
fn run_label(events_path: &Path) -> String {
    events_path
        .parent()
        .and_then(|p| {
            if p.ends_with("interception") {
                p.parent()
            } else {
                Some(p)
            }
        })
        .unwrap_or(events_path)
        .display()
        .to_string()
}

/// `measured.paths.<node>/<path>: { max, min, n, run }` for every path this
/// run measured: the response, take to publish, raw and without a margin
/// (registers K19, K33). `min` is the best case, which replaces a
/// contract's deprecated `min_latency`.
fn render_measured_paths(results: &[PathResult], events_path: &Path) -> String {
    let run = run_label(events_path);
    let rows: Vec<String> = results
        .iter()
        .filter_map(|r| match &r.outcome {
            Outcome::Measured(s) => Some(format!(
                "    {}: {{ max: {}ms, min: {}ms, n: {}, run: \"{run}\" }}\n",
                r.key,
                ms(s.response.max),
                ms(s.response.min),
                s.responses
            )),
            Outcome::NotMeasured(_) => None,
        })
        .collect();
    if rows.is_empty() {
        return String::new();
    }
    format!(
        "\n# paths: each path's response, take to publish, on the target this run was on: \
         `max` is judged against\n# its `max_latency` (`path-measured-exceeds`), `min` is \
         its best case (`jitter-range`). Merge under the\n# platform file's \
         `measured:`.\nmeasured:\n  paths:\n{}",
        rows.concat()
    )
}

/// `measured.ages.<node>/<subscriber>: { max, n, run }` for every subscriber
/// with a `max_latency` (register K33; `max_age` before rlm v0.3.48). A take's age is timed from the first
/// publish of its stamp in this run, on the one monotonic clock every event
/// carries, so it covers stamps carried along a route; a stamp whose first
/// publish the run did not see (an external source) gives no sample, and a
/// subscriber with none is listed rather than written.
fn render_ages(run: &Run, model: &SystemModel, events_path: &Path) -> String {
    use crate::interception::measure::Dir;
    let mut origin: HashMap<(i32, u32), u64> = HashMap::new();
    for e in &run.events {
        if e.d == Dir::Publish && (e.s != 0 || e.ns != 0) {
            origin
                .entry((e.s, e.ns))
                .and_modify(|t| *t = (*t).min(e.t))
                .or_insert(e.t);
        }
    }
    let label = run_label(events_path);
    let mut rows: Vec<String> = Vec::new();
    let mut none: Vec<String> = Vec::new();
    for (sub_ref, c) in &model.contracts.sub_endpoints {
        // rlm v0.3.48: `age-measured-exceeds` judges an age against the
        // subscriber's `max_latency` (`max_age` before).
        if c.max_latency_ms.is_none() {
            continue;
        }
        let Some((node, _)) = sub_ref.rsplit_once('/') else {
            continue;
        };
        let Some(topic) = model
            .structure
            .topics
            .iter()
            .find(|(_, w)| w.subscribers.contains(sub_ref))
            .map(|(t, _)| t.as_str())
        else {
            continue;
        };
        let h = crate::runtime_enforcement::fnv1a(topic.as_bytes());
        let ages: Vec<u64> = run
            .events
            .iter()
            .filter(|e| e.d == Dir::Take && e.h == h && e.n == node)
            .filter_map(|e| origin.get(&(e.s, e.ns)).map(|&o| e.t.saturating_sub(o)))
            .collect();
        match ages.iter().max() {
            Some(&max) => rows.push(format!(
                "    {sub_ref}: {{ max: {}ms, n: {}, run: \"{label}\" }}\n",
                ms(max),
                ages.len()
            )),
            None => none.push(format!(
                "#   {sub_ref}: no take whose stamp this run saw published\n"
            )),
        }
    }
    let mut out = String::new();
    if !rows.is_empty() {
        out.push_str(&format!(
            "\n# ages: each subscriber's data age at the take, timed from its stamp's first \
             publish in this run;\n# judged against its `max_latency` (`age-measured-exceeds`). \
             Merge under the platform file's `measured:`.\nmeasured:\n  ages:\n{}",
            rows.concat()
        ));
    }
    if !none.is_empty() {
        out.push_str("\n# ages not measured:\n");
        out.push_str(&none.concat());
    }
    out
}

/// One row of the run's `interception/discovery.json` (#264).
#[derive(serde::Deserialize)]
struct DiscoveryRow {
    node: Option<String>,
    topic: String,
    bound_ms: Option<f64>,
    #[serde(default)]
    unverified: Option<String>,
}

#[derive(serde::Deserialize)]
struct DiscoveryFile {
    format: u32,
    subscriptions: Vec<DiscoveryRow>,
}

/// `measured.discovery.<node>/<subscriber>: { max, n, run }` (ros-contract
/// v0.3.70, #264): each subscriber's time to match its publishers, from the
/// run's `discovery.json`, the upper bound the run recorded (from when both
/// ends existed to the publish of the first sample taken, or the first take
/// less the publish period). Raw, with no margin, the largest over the
/// subscriber's instances; `discovery-measured-exceeds` judges it against
/// the target's `discovery.allowance`. A subscriber the model does not wire
/// is left out; one the run could not bound is listed, never written.
fn render_discovery(run_arg: &Path, model: &SystemModel) -> String {
    let dir = if run_arg.is_file() {
        run_arg.parent().unwrap_or(run_arg)
    } else {
        run_arg
    };
    let path = [
        dir.join("discovery.json"),
        dir.join("interception/discovery.json"),
    ]
    .into_iter()
    .find(|p| p.is_file());
    let Some(path) = path else {
        return String::new();
    };
    let file = match std::fs::read_to_string(&path)
        .ok()
        .and_then(|t| serde_json::from_str::<DiscoveryFile>(&t).ok())
    {
        Some(f) if f.format == 1 => f,
        _ => return format!("\n# discovery: {} could not be read\n", path.display()),
    };
    let label = run_label(&path);
    let mut bounds: BTreeMap<String, (f64, u64)> = BTreeMap::new();
    let mut none: BTreeMap<String, String> = BTreeMap::new();
    for row in &file.subscriptions {
        let Some(node) = row.node.as_deref() else {
            continue;
        };
        let Some(wiring) = model.structure.topics.get(&row.topic) else {
            continue;
        };
        for sub_ref in wiring
            .subscribers
            .iter()
            .filter(|r| r.rsplit_once('/').is_some_and(|(n, _)| n == node))
        {
            match row.bound_ms {
                Some(ms) => {
                    let e = bounds.entry(sub_ref.clone()).or_insert((0.0, 0));
                    e.0 = e.0.max(ms);
                    e.1 += 1;
                }
                None => {
                    none.entry(sub_ref.clone()).or_insert_with(|| {
                        row.unverified
                            .clone()
                            .unwrap_or_else(|| "no bound".to_string())
                    });
                }
            }
        }
    }
    let mut out = String::new();
    if !bounds.is_empty() {
        let rows: String = bounds
            .iter()
            .map(|(r, (max, n))| {
                format!("    {r}: {{ max: {max:.3}ms, n: {n}, run: \"{label}\" }}\n")
            })
            .collect();
        out.push_str(&format!(
            "\n# discovery: each subscriber's time to match its publishers, an UPPER bound \
             (from when both ends existed\n# to the publish of the first sample it took), raw; \
             judged against `discovery.allowance` (`discovery-measured-exceeds`).\n# Merge \
             under the platform file's `measured:`.\nmeasured:\n  discovery:\n{rows}"
        ));
    }
    let unbounded: Vec<_> = none
        .iter()
        .filter(|(r, _)| !bounds.contains_key(*r))
        .collect();
    if !unbounded.is_empty() {
        out.push_str("\n# discovery not measured:\n");
        for (r, why) in unbounded {
            out.push_str(&format!("#   {r}: {why}\n"));
        }
    }
    out
}

/// Lower the model's node paths into measurable specs: endpoint refs resolved
/// to the topic FQNs the interception layer actually sees.
fn path_specs(model: &SystemModel) -> Vec<PathSpec> {
    // Endpoint ref (`/node/endpoint`) → topic FQN. The contract names
    // endpoints; the wire carries topics; remapping sits between them, and
    // `structure.topics` is where the resolver recorded the outcome.
    let mut endpoint_topic: HashMap<&str, &str> = HashMap::new();
    for (topic, wiring) in &model.structure.topics {
        for ep in wiring.publishers.iter().chain(wiring.subscribers.iter()) {
            endpoint_topic.insert(ep.as_str(), topic.as_str());
        }
    }

    let topics_of = |endpoints: &[String]| -> Vec<String> {
        endpoints
            .iter()
            .filter_map(|e| endpoint_topic.get(e.as_str()).map(|t| t.to_string()))
            .collect()
    };

    model
        .contracts
        .node_paths
        .iter()
        .map(|(key, path)| {
            let (node, name) = split_path_key(key);
            PathSpec {
                key: key.clone(),
                node: node.to_string(),
                name: name.to_string(),
                inputs: topics_of(&path.input),
                outputs: topics_of(&path.output),
            }
        })
        .collect()
}

/// `/safety/detector/detect` → (`/safety/detector`, `detect`).
fn split_path_key(key: &str) -> (&str, &str) {
    match key.rsplit_once('/') {
        Some((node, name)) => (node, name),
        None => ("", key),
    }
}

// ---------------------------------------------------------------------------
// Rendering
// ---------------------------------------------------------------------------

fn ms(ns: u64) -> String {
    format!("{:.2}", ns as f64 / 1_000_000.0)
}

fn woken_rows(events_path: &Path) -> Vec<serde_json::Value> {
    use crate::interception::jobs::{FILE_NAME, NOTHING};
    let mut rows = std::fs::read(events_path.with_file_name(FILE_NAME))
        .ok()
        .and_then(|b| serde_json::from_slice::<Vec<serde_json::Value>>(&b).ok())
        .unwrap_or_default();
    rows.retain(|r| r["callback"] == NOTHING);
    rows
}

/// The wake-ups of each executor that ran no callback, from the run's
/// `callbacks.json` (#280). Their CPU time is in no budget.
fn woken_for_nothing(events_path: &Path, run: &Run) -> String {
    // The run's span, from what it recorded.
    let times = run
        .events
        .iter()
        .map(|e| e.t)
        .chain(run.jobs.iter().chain(&run.message_jobs).map(|j| j.t));
    let (first, last) = times.fold((u64::MAX, 0), |(a, b), t| (a.min(t), b.max(t)));
    let seconds = (last > first).then(|| (last - first) as f64 / 1e9);
    woken_rows(events_path)
        .iter()
        .map(|r| {
            let node = r["node"].as_str().unwrap_or("?");
            let runs = r["runs"].as_u64().unwrap_or(0);
            format!(
                "# {node}: its executor woke up {runs} times with no callback to run{}, for at \
                 most {:.0} us\n#   of CPU time each, {:.1} us on average, with {} callbacks seen \
                 in it. No budget below\n#   holds that.\n",
                seconds.map_or(String::new(), |s| format!(
                    " ({:.1} a second)",
                    runs as f64 / s
                )),
                r["cost_max_us"].as_f64().unwrap_or(0.0).ceil(),
                r["cpu_mean_us"].as_f64().unwrap_or(0.0),
                measure::callbacks_of(run, node)
            )
        })
        .collect()
}

/// The nodes that play_launch's executor ran in this run, from the order it was
/// given.
fn run_by_rank(events_path: &Path) -> BTreeSet<String> {
    let order = events_path
        .ancestors()
        .nth(2)
        .and_then(|run| {
            std::fs::read_to_string(run.join(crate::execution::callback_order::FILE_NAME)).ok()
        })
        .unwrap_or_default();
    order
        .lines()
        .filter_map(|l| Some(l.split('\t').next()?.to_string()))
        .collect()
}

/// What one timer costs play_launch's executor beside its callback (#344), for
/// `overheads.release`: the most a ring took, which each such executor logs as it
/// ends, and the most a round with nothing to run took. Empty where the run had
/// no such executor.
fn render_timer_alarm(events_path: &Path, target: &str) -> String {
    if run_by_rank(events_path).is_empty() {
        return String::new();
    }
    let logs = events_path
        .ancestors()
        .nth(2)
        .into_iter()
        // A composable with a process of its own logs in `load_node`.
        .flat_map(|run| ["node", "load_node"].map(|d| std::fs::read_dir(run.join(d))))
        .flatten()
        .flatten()
        .flatten()
        .flat_map(|d| [d.path().join("err"), d.path().join("out")]);
    let ring = logs
        .filter_map(|p| std::fs::read(p).ok())
        .filter_map(|text| {
            let text = String::from_utf8_lossy(&text).into_owned();
            let after = text.rsplit_once("the timer alarm rang ")?.1;
            let times = after.split_whitespace().next()?.parse::<u64>().ok()?;
            let us = after.split_once("at most ")?.1.split_whitespace().next()?;
            Some((times, us.parse::<f64>().ok()?))
        })
        .filter(|(times, _)| *times > 0)
        .reduce(|(n, longest), (times, us)| (n + times, longest.max(us)));
    let Some((rings, ring)) = ring else {
        return "\n# overheads.release: no alarm measured: nodes ran on play_launch's own executor, \
                and none logged that\n# its timer alarm rang. It does so when it ends by \
                itself, not when it is killed.\n"
            .into();
    };
    let round = woken_rows(events_path)
        .iter()
        .filter_map(|r| r["cost_max_us"].as_f64())
        .max_by(f64::total_cmp)
        .unwrap_or(0.0);
    format!(
        "\n# overheads.release: what waking play_launch's own executor for a timer takes: at most \
         {ring:.0} us for a ring, and\n# {round:.0} us for a round with nothing to run. That is \
         the longest of any executor in the run, so it can be\n# more than this one needs. Merge \
         under the platform file's `measured:`.\nmeasured:\n  {target}:\n    overheads:\n      \
         release: {{ max: {:.0}us, source: measured, n: {rings}, run: \"{}\" }}\n",
        (ring + round).ceil(),
        run_label(events_path)
    )
}

/// The directory holding a run's interception files.
fn interception_dir(run_arg: &Path) -> PathBuf {
    let dir = if run_arg.is_file() {
        run_arg.parent().unwrap_or(run_arg)
    } else {
        run_arg
    };
    if dir.ends_with("interception") {
        dir.to_path_buf()
    } else {
        dir.join("interception")
    }
}

/// `lines` under `measured.<target>`, printed after `before`: under the
/// `measured:` key `before` opened, or under one of their own.
fn after_measured(before: &str, lines: &str, target: &str) -> String {
    if lines.is_empty() {
        String::new()
    } else if before.contains("\nmeasured:\n") || before.starts_with("measured:\n") {
        format!("  {target}:\n{lines}")
    } else {
        format!("\nmeasured:\n  {target}:\n{lines}")
    }
}

/// `lines` under `measured.<target>`: appended to `alarm`'s block for the
/// target where it has one, else under a block of their own.
fn with_lines(alarm: String, lines: &str, target: &str) -> String {
    if lines.is_empty() {
        return alarm;
    }
    let head = format!("\nmeasured:\n  {target}:\n");
    if alarm.contains(&head) {
        format!("{alarm}{lines}")
    } else {
        format!("{alarm}{head}{lines}")
    }
}

/// `alarm` (a `measured.<target>` block, or comments only) with the K59
/// facts this run gives (#583) added under the same target.
fn with_k59(alarm: String, run_arg: &Path, target: &str) -> String {
    let (notes, lines) = render_k59(run_arg);
    if lines.is_empty() {
        return format!("{alarm}{notes}");
    }
    let head = format!("\nmeasured:\n  {target}:\n");
    if alarm.contains(&head) {
        format!("{notes}{alarm}{lines}")
    } else {
        format!("{alarm}{notes}{head}{lines}")
    }
}

/// The K59 facts of a run (ros-contract v0.3.79, #583), as comments and
/// the lines under `measured.<target>`:
/// - `monitor.credit_lag`: 0, by construction of play_launch's monitor,
///   which credits a take at its own timestamp, never when it read it.
/// - `monitor.check_latency`: `monitor.json`'s `delay_max_ms`, measured:
///   each sweep's delay runs from the previous sweep's start to this one's
///   end, the longest anything, a take or a window closing, waited to be
///   judged. An observation, not a bound, and refused where a sweep was
///   late or cut short.
/// - `clock.granularity`: `clock_getres(CLOCK_MONOTONIC)`, measured.
/// - `clock.drift`: only from chrony's tracking against its reference,
///   where it was synchronised; never from this host alone. Its slew limit
///   is in it (#707): the frequency error alone holds only while chrony
///   corrects no offset.
/// - `clock.cost_skew`: the same with the whole frequency correction, which
///   CPU time does not get.
///
/// These are play_launch's own monitor's facts. A hazard whose detector is
/// a node's own watchdog is charged that node's, which this run does not
/// show.
fn render_k59(run_arg: &Path) -> (String, String) {
    #[derive(serde::Deserialize)]
    struct MonitorReport {
        judges: bool,
        scheduling: Option<String>,
        delay_max_ms: Option<f64>,
        /// Absent in a run before #583: then no λ is measured.
        outage_hold_max_ms: Option<f64>,
        sweeps: u64,
        sweeps_late: u64,
        sweeps_cut_short: u64,
    }
    let dir = interception_dir(run_arg);
    let label = dir.parent().unwrap_or(&dir).display().to_string();
    let mut notes = String::from(
        "\n# K59 (ros-contract v0.3.79): what a silence's detection is charged besides its \
         max_outage, from this run.\n# These are play_launch's runtime monitor's facts. A \
         hazard whose detector is a node's own watchdog is\n# charged that node's credit lag and \
         check latency, which this run does not show: state those from the node.\n# A verdict \
         resting on a measured figure holds assuming that figure, which is what this run did, not \
         a bound.\n",
    );
    let mut monitor = Vec::new();
    let mut clock = Vec::new();
    let report = std::fs::read_to_string(dir.join(crate::interception::monitor::FILE_NAME))
        .ok()
        .and_then(|t| serde_json::from_str::<MonitorReport>(&t).ok());
    match report {
        None => notes.push_str("# monitor: no monitor.json in this run\n"),
        Some(m) if !m.judges => notes
            .push_str("# monitor: the run judged no contract, so its monitor checked nothing\n"),
        Some(m) => {
            monitor.push(
                "      credit_lag: { max: 0ms, source: stated, run: \"by construction of \
                 play_launch's monitor (credits at the take's timestamp)\" }"
                    .to_string(),
            );
            match m.delay_max_ms {
                Some(_) if m.sweeps_late > 0 || m.sweeps_cut_short > 0 => notes.push_str(&format!(
                    "# monitor.check_latency: not measured: {} of {} sweeps were late and {} cut \
                     short, so the longest wait seen is not this target's\n",
                    m.sweeps_late, m.sweeps, m.sweeps_cut_short
                )),
                Some(_) if m.outage_hold_max_ms.is_none() => notes.push_str(
                    "# monitor.check_latency: not measured: this run's monitor.json predates \
                     the record of silences held behind an unsettled take (#583)\n",
                ),
                Some(ms) if m.sweeps > 0 => {
                    let hold = m.outage_hold_max_ms.unwrap_or_default();
                    notes.push_str(&format!(
                        "# monitor.check_latency: the longest sweep delay, {ms:.3} ms, plus the \
                         longest a silence was held behind a take whose publish was not yet \
                         read, {hold:.3} ms\n"
                    ));
                    let ms = ms + hold;
                    if m.scheduling.is_none() {
                        notes.push_str(
                            "# monitor.check_latency: the monitor ran as an ordinary thread, so \
                             its waits are this run's load, not a real-time bound\n",
                        );
                    }
                    monitor.push(format!(
                        "      check_latency: {{ max: {:.0}us, source: measured, n: {}, run: \"{label}\" }}",
                        (ms * 1e3).ceil(),
                        m.sweeps
                    ));
                }
                _ => notes.push_str("# monitor.check_latency: not measured: no sweep was timed\n"),
            }
        }
    }
    let facts = std::fs::read_to_string(dir.join(crate::interception::clock::FILE_NAME))
        .ok()
        .and_then(|t| serde_json::from_str::<crate::interception::clock::ClockFacts>(&t).ok());
    match facts {
        None => notes.push_str("# clock: no clock.json in this run\n"),
        Some(f) => {
            if let Some(ns) = f.monotonic_res_ns {
                clock.push(format!(
                    "      granularity: {{ max: {ns}ns, source: measured, n: 1, run: \"{label}: \
                     clock_getres(CLOCK_MONOTONIC)\" }}"
                ));
            }
            if let Some(r) = &f.rate {
                notes.push_str(&format!(
                    "# clock: in this run CLOCK_MONOTONIC's rate was at most {:.3} ppm from \
                     CLOCK_MONOTONIC_RAW's, which nothing adjusts ({} windows, the longest \
                     {:.1} s).\n# That is what the run showed, not a bound\n",
                    r.max_ppm, r.windows, r.longest_s
                ));
            }
            match (f.tracking, f.tracking_unread) {
                (Some(t), _) => match &f.slew {
                    None => notes.push_str(&format!(
                        "# clock.drift, clock.cost_skew: not stated. chrony's frequency error was \
                         {:.3} ppm, but while it corrects an\n# offset it slews the clock by up to \
                         its maxslewrate, which is not known here ({})\n",
                        t.frequency_error_ppm(),
                        f.slew_unread
                            .as_deref()
                            .unwrap_or("this run recorded none: run it again")
                    )),
                    // The limit is no bound on a clock that went past it.
                    Some(slew)
                        if f.rate
                            .as_ref()
                            .is_some_and(|r| r.max_ppm > t.cost_skew_ppm(slew) + 1.0) =>
                    {
                        notes.push_str(&format!(
                            "# clock.drift, clock.cost_skew: not stated. The clock went past what \
                             chrony may do here ({:.3} ppm: {}),\n# so something else adjusts it \
                             too\n",
                            t.cost_skew_ppm(slew),
                            slew.by
                        ));
                    }
                    Some(slew) => {
                        if slew.max_ppm > 1000.0 {
                            notes.push_str(&format!(
                                "# clock.drift: nearly all of it is chrony's slew limit, {:.1} ms \
                                 in each second. `maxslewrate 500` in chrony's\n# configuration \
                                 (then restart chronyd) makes it 0.5 ms\n",
                                slew.max_ppm / 1000.0
                            ));
                        }
                        let at = format!(
                            "{label}: chrony tracking against {}, stratum {}",
                            t.reference, t.stratum
                        );
                        let by = slew.by.replace(['"', '\\'], "'");
                        clock.push(format!(
                            "      drift: {{ max: {}us, source: measured, n: 1, run: \"{at}: \
                             residual {} ppm + skew {} ppm, and {by}\" }}",
                            up_to_ns(t.drift_ppm(slew)),
                            t.residual_ppm,
                            t.skew_ppm
                        ));
                        clock.push(format!(
                            "      cost_skew: {{ max: {}us, source: measured, n: 1, run: \"{at}: \
                             frequency {} ppm + skew {} ppm, and {by}\" }}",
                            up_to_ns(t.cost_skew_ppm(slew)),
                            t.frequency_ppm,
                            t.skew_ppm
                        ));
                    }
                },
                (None, why) => notes.push_str(&format!(
                    "# clock.drift: not measured ({}). A clock's rate error shows only against a \
                     reference,\n# so this host cannot measure its own: state its oscillator's \
                     specification (e.g. `drift: {{ max: 50us, source: stated, run: \"<board> \
                     datasheet\" }}`, 50 ppm),\n# or run under chrony or PTP.\n",
                    why.unwrap_or_else(|| "no tracking recorded".into())
                )),
            }
        }
    }
    let mut lines = String::new();
    if !monitor.is_empty() {
        lines.push_str("    monitor:\n");
        lines.push_str(&monitor.join("\n"));
        lines.push('\n');
    }
    if !clock.is_empty() {
        lines.push_str("    clock:\n");
        lines.push_str(&clock.join("\n"));
        lines.push('\n');
    }
    (notes, lines)
}

/// Microseconds to three places, rounded up: a bound is never printed low.
fn up_to_ns(us: f64) -> String {
    format!("{:.3}", (us * 1000.0).ceil() / 1000.0)
}

/// The container whose executor ran `node` in this run; `None` when the node had
/// a process of its own.
fn container_of<'a>(run: &Run, model: &'a SystemModel, node: &str) -> Option<&'a str> {
    // A composable with a process of its own has a ring of its own.
    let own = run.events.iter().any(|e| e.n == node);
    let of = model.structure.nodes.get(node)?;
    of.container.as_deref().filter(|_| !own)
}

/// The executor that ran `node` in this run: how the fragment names it, and
/// what it held (#280). Its work between callbacks grows with that.
fn executor_of(run: &Run, model: &SystemModel, node: &str) -> String {
    let nodes = &model.structure.nodes;
    match container_of(run, model, node) {
        Some(c) => format!(
            "container {c} as it was (nodes: {}, callbacks seen: {})",
            nodes
                .values()
                .filter(|n| n.container.as_deref() == Some(c))
                .count(),
            measure::callbacks_of(run, c)
        ),
        None => format!(
            "its own process as it was (callbacks seen: {})",
            measure::callbacks_of(run, node)
        ),
    }
}

/// Where in its executor's wake-ups the path's callback was seen (#280): a
/// cost holds the executor's work of those positions only.
fn positions(
    s: &measure::PathStats,
    work: Option<&crate::interception::executor_work::ExecutorWork>,
) -> String {
    let Some(p) = s.callback.as_deref().and_then(|c| work?.positions.get(c)) else {
        return String::new();
    };
    let mut out = format!(
        "    #   seen first in a wake-up {} times, followed by another callback {}, last {}\n",
        p.first, p.followed, p.last
    );
    if p.first == 0 {
        out.push_str(
            "    #   never seen first: the cost above holds no executor work from a wait\n",
        );
    }
    if p.last == 0 {
        out.push_str(
            "    #   never seen last: the cost above holds no rebuilding of the wait set\n",
        );
    }
    out
}

/// The tail each callback of the process leaves (#234), at the boundary
/// ros-contract's format 4 states: from the callback's end to the next return
/// of its executor's wait, where it is not a return for the executor's own
/// guard alone. Printed apart from the budget, which holds it, since a
/// platform file cannot state it yet (ros-contract #158).
fn tail_of(
    work: Option<&crate::interception::executor_work::ExecutorWork>,
    empty_us: Option<f64>,
) -> String {
    let Some(w) = work else {
        return String::new();
    };
    let (Some(after), Some(before)) = (&w.after, &w.before_return) else {
        return String::new();
    };
    let empty_ns = empty_us.map_or(0, |us| (us * 1e3).ceil() as u64);
    let tail = after.ns + before.ns + empty_ns;
    let mut out = format!(
        "    # Of each callback's share, the tail, from its end to the next return of the wait\n\
         \x20   # (#234): {} us, the largest work after a callback ({} us) plus the largest before\n\
         \x20   # a wait returned ({} us, before {})",
        tail.div_ceil(1000),
        after.ns.div_ceil(1000),
        before.ns.div_ceil(1000),
        before.from
    );
    if empty_ns > 0 {
        out.push_str(&format!(
            "\n    # plus the largest wake-up with no callback ({} us): this executor wakes up once\n\
             \x20   # more after its callbacks (rclcpp's on Humble does)",
            empty_ns.div_ceil(1000)
        ));
    }
    out.push_str(". The budget below holds it.\n");
    out
}

/// How the budget below was built (#280).
fn from_parts(
    paths: &[&PathResult],
    work: Option<&crate::interception::executor_work::ExecutorWork>,
) -> String {
    let Some(w) = work else {
        return String::new();
    };
    let measured: Vec<&measure::PathStats> = paths
        .iter()
        .filter_map(|r| match &r.outcome {
            Outcome::Measured(s) => Some(s),
            _ => None,
        })
        .collect();
    match (&w.wait, &w.after) {
        (Some(wait), Some(after)) => {
            let mut out = format!(
                "    # budget is built from the parts, so it holds wherever in a wake-up a callback \
                 ran:\n    # its own work up to its publish, plus the largest work its executor \
                 had from the\n    # start of a wait ({} us, before {}), plus the largest it had \
                 after a callback's\n    # publish ({} us, after {}). Each is the largest seen in \
                 this run, not a bound.\n",
                wait.ns.div_ceil(1000),
                wait.from,
                after.ns.div_ceil(1000),
                after.from
            );
            if measured.iter().any(|s| s.until_publish.is_none()) {
                out.push_str(
                    "    # A timer's own work is its whole job, which already holds the work after \
                     it: that\n    # part is counted twice for a timer.\n",
                );
            }
            out
        }
        (Some(_), None) => "    # budget is as the run measured it: no callback of its process \
             published, so the work\n    # after a callback could not be told from the \
             callback's own.\n"
            .to_string(),
        _ => String::new(),
    }
}

/// The composables the run loaded with intra-process comms off (#375), from
/// the `run_info.json` of the run `run_arg` names (the run directory, or a
/// file in it or its `interception/`).
pub(crate) fn intra_process_off_of(run_arg: &Path) -> Vec<String> {
    run_arg
        .ancestors()
        .take(3)
        .map(|d| d.join(crate::util::run_log::RUN_INFO_FILE_NAME))
        .find(|p| p.is_file())
        .and_then(|p| std::fs::read_to_string(p).ok())
        .and_then(|t| serde_json::from_str::<serde_json::Value>(&t).ok())
        .and_then(|v| {
            v["intra_process_off"].as_array().map(|a| {
                a.iter()
                    .filter_map(|s| s.as_str().map(str::to_string))
                    .collect()
            })
        })
        .unwrap_or_default()
}

/// One comment per composable the run loaded with intra-process comms off.
fn render_intra_process_off(run_arg: &Path) -> String {
    intra_process_off_of(run_arg)
        .iter()
        .map(|fqn| {
            format!(
                "# NOTE: {}.
",
                crate::execution::intra_process_off::caveat(fqn)
            )
        })
        .collect()
}

fn render(
    results: &[PathResult],
    run: &Run,
    events_path: &Path,
    model_path: &Path,
    model: &SystemModel,
) -> String {
    let mut out = String::new();
    out.push_str(&header(run, events_path, model_path));
    out.push_str(&woken_for_nothing(events_path, run));
    let ranked = run_by_rank(events_path);
    let work = crate::interception::executor_work::of_run(run);
    // #234: the largest wake-up with no callback, by process, in us.
    let empty: BTreeMap<String, f64> = woken_rows(events_path)
        .iter()
        .filter_map(|r| Some((r["node"].as_str()?.to_string(), r["cost_max_us"].as_f64()?)))
        .collect();

    // Group by node: `overrides` is node-keyed, costs are per path.
    let mut by_node: BTreeMap<&str, Vec<&PathResult>> = BTreeMap::new();
    for r in results {
        by_node.entry(r.node.as_str()).or_default().push(r);
    }

    let mut measured_any = false;
    let mut body = String::new();
    for (node, paths) in &by_node {
        let ring = container_of(run, model, node).unwrap_or(node);
        let work = work.get(ring);
        let Some(budget_us) = measure::node_budget_us(paths, work) else {
            continue;
        };
        let as_run_us = measure::node_as_run_us(paths, work).unwrap_or(budget_us);
        measured_any = true;
        body.push_str(&format!("  {}:\n", node_key(node)));
        for r in paths {
            if let Outcome::Measured(s) = &r.outcome {
                body.push_str(&format!(
                    "    # {}: cost p50 {} p99 {} max {} ms   n={}{}\n",
                    r.name,
                    ms(s.cost.p50),
                    ms(s.cost.p99),
                    ms(s.cost.max),
                    s.samples,
                    // A timer path counts every callback of its timer; say how
                    // many of them published, so a conditional publisher's
                    // quiet ticks are seen to be in the cost.
                    match (s.timer_published, &s.until_publish) {
                        (Some(k), _) =>
                            format!(" timer callbacks, {k} published one of its outputs"),
                        (_, Some(_)) => " callbacks".to_string(),
                        _ => String::new(),
                    },
                ));
                match (s.timer_published, &s.until_publish) {
                    (_, Some(p)) => body.push_str(&format!(
                        "    #   of which up to the publish: p50 {} p99 {} max {} ms; the rest is \
                         what the callback and\n    #   its executor do after it\n",
                        ms(p.p50),
                        ms(p.p99),
                        ms(p.max)
                    )),
                    (None, None) => body.push_str(
                        "    #   only up to the publish: this run recorded no message callbacks, so \
                         what the callback\n    #   does after it is missing. Record a new run\n",
                    ),
                    _ => {}
                }
                body.push_str(&match &s.between {
                    Some(b) => format!(
                        "    #   plus its executor's work before it: p50 {} p99 {} max {} us, in \
                         {}\n",
                        b.p50.div_ceil(1000),
                        b.p99.div_ceil(1000),
                        b.max.div_ceil(1000),
                        executor_of(run, model, node)
                    ),
                    None => {
                        "    #   without its executor's work before it: this run did not record \
                             that. Record a new run\n"
                            .to_string()
                    }
                });
                body.push_str(&positions(s, work));
                body.push_str(&may_be_low(s));
                body.push_str(&format!(
                    "    #   response min {} p50 {} p99 {} max {} ms (cost + preemption + wakeup)\n",
                    ms(s.response.min),
                    ms(s.response.p50),
                    ms(s.response.p99),
                    ms(s.response.max),
                ));
                if s.impossible_rejected > 0 {
                    // Same thread, but more CPU than wall clock — the two
                    // readings did not bracket one invocation. Usually a take
                    // whose message waited before the publish that answered it.
                    body.push_str(&format!(
                        "    #   {} pair(s) ignored: CPU time exceeded elapsed time, so the take \
                         and publish did not bracket a single invocation\n",
                        s.impossible_rejected
                    ));
                }
                if s.cross_thread_rejected > 0 {
                    body.push_str(&format!(
                        "    #   {} pair(s) ignored: take and publish ran on different threads, \
                         so their CPU counters do not subtract\n",
                        s.cross_thread_rejected
                    ));
                }
            }
        }
        let callbacks = measure::by_callback(paths);
        for group in callbacks.iter().filter(|g| g.len() > 1) {
            let names: Vec<&str> = group.iter().map(|(r, _)| r.name.as_str()).collect();
            body.push_str(&format!(
                "    # {} are one callback, so budget counts it once\n",
                names.join(" and ")
            ));
        }
        if callbacks.len() > 1 {
            body.push_str(
                "    # budget is the SUM over this node's callbacks: a reservation needs it, since a\n\
                 \x20   # trace cannot say whether they run in the same period. It is also what a\n\
                 \x20   # callback counts that no path below names, such as a service's.\n",
            );
        }
        // Phase 59: emit the canonical spelling. `measure` writes a fragment
        // an integrator pastes into a platform file, so emitting the
        // deprecated name would keep seeding new files with the form the
        // deprecation lint then flags.
        body.push_str(&from_parts(paths, work));
        body.push_str(&tail_of(work, empty.get(ring).copied()));
        if budget_us == as_run_us {
            body.push_str(&format!("    budget: {budget_us}us\n"));
        } else {
            body.push_str(&format!(
                "    budget: {budget_us}us   # measured as run: {as_run_us}us\n"
            ));
        }
        let each = measure::path_budgets_us(paths, work);
        if !each.is_empty() {
            body.push_str(
                "    # The longest of the callback that each path runs in.\n    budgets:\n",
            );
            for (path, us) in each {
                body.push_str(&format!("      {path}: {us}us\n"));
            }
        }
        let on_ring = |n: &String| container_of(run, model, n) == Some(ring);
        if ranked.contains(*node) || ranked.iter().any(on_ring) {
            body.push_str(
                "    # No `sleep_setup`: play_launch's executor ran it, and sleeps until a point in \
                 time.\n",
            );
        } else if let Some(ns) = measure::longest_wait_work(run, ring).filter(|ns| *ns > 0) {
            body.push_str(&format!(
                "    # The most its executor used from the start of a wait to the next callback: \
                 going to\n    # sleep is part of that. Every node of one executor has the same.\n    \
                 sleep_setup: {}us\n",
                ns.div_ceil(1000)
            ));
        }
    }

    if measured_any {
        out.push_str("\noverrides:\n");
        out.push_str(&body);
    }

    let unmeasured: Vec<&PathResult> = results
        .iter()
        .filter(|r| matches!(r.outcome, Outcome::NotMeasured(_)))
        .collect();
    if !unmeasured.is_empty() {
        // Listed rather than omitted: an absent path reads as a path that
        // costs nothing, which is the one reading that must not happen.
        out.push_str("\n# Not measured — these carry real cost, it just wasn't observable:\n");
        for r in &unmeasured {
            let Outcome::NotMeasured(why) = &r.outcome else {
                continue;
            };
            out.push_str(&format!("#   {}: {}\n", r.key, explain(why)));
        }
    }

    if !measured_any {
        out.push_str("\n# Nothing was measurable in this run, so there is no fragment to paste.\n");
    }
    out
}

/// What the figure of a path may be short of (#471).
fn may_be_low(s: &measure::PathStats) -> String {
    let Some((callbacks, most)) = s.may_be_low else {
        return String::new();
    };
    let most = if most == u64::MAX {
        "nothing in the run limits how much".to_string()
    } else {
        format!(
            "one may have taken up to {} ms with its executor's work",
            ms(most)
        )
    };
    format!(
        "    #   MAY BE TOO LOW: this kernel's CPU clock can miss up to a tick for each stretch a \
         thread runs.\n    #   {callbacks} of them ran in more than one, and {most}. No margin is \
         added (rt-scheduling.md, 2.8)\n"
    )
}

fn explain(why: &NotMeasured) -> String {
    match why {
        NotMeasured::NoInputTrigger => "timer-triggered, and the run recorded no timer callbacks \
             in its process. Record events from the start of the run (`--record-events`) to cost \
             it from its timer's callbacks."
            .to_string(),
        NotMeasured::NoTimerPublished { jobs } => format!(
            "timer-triggered: {jobs} timer callback(s) were recorded in its process, but none \
             published one of its outputs, so none can be told to be its timer"
        ),
        NotMeasured::Unstamped { messages } => format!(
            "{messages} message(s) carried no header.stamp, so publishes cannot be tied to the \
             takes that caused them"
        ),
        NotMeasured::NotObserved => {
            "declared, but no matching traffic in this run — not exercised".to_string()
        }
        NotMeasured::NoPairs { publishes, takes } => format!(
            "{publishes} publish(es) and {takes} take(s) seen, but none shared a stamp — the \
             declared cause-and-effect did not happen this way"
        ),
    }
}

/// Quote a node key when YAML would otherwise read it as something else.
/// Node FQNs start with `/`, which is plain-scalar-safe, but a name with a
/// colon is not.
fn node_key(node: &str) -> String {
    if node.contains(':') || node.is_empty() {
        format!("\"{node}\"")
    } else {
        node.to_string()
    }
}

fn header(run: &Run, events_path: &Path, model_path: &Path) -> String {
    let span_ns = {
        let times: Vec<u64> = run.events.iter().map(|e| e.t).collect();
        match (times.iter().min(), times.iter().max()) {
            (Some(lo), Some(hi)) => hi - lo,
            _ => 0,
        }
    };
    let mut h = format!(
        "# play_launch measure\n\
         #   run:   {}\n\
         #   model: {}\n\
         #   {} message events over {:.1} s\n",
        events_path.display(),
        model_path.display(),
        run.events.len(),
        span_ns as f64 / 1e9,
    );
    if run.malformed_lines > 0 {
        // One is normal — the file is written streaming, so a run that was
        // killed leaves a half-written final line.
        h.push_str(&format!(
            "#   {} unparseable line(s) skipped (a truncated last line is expected)\n",
            run.malformed_lines
        ));
    }
    h.push_str(
        "#\n\
         # budget is the observed MAXIMUM thread-CPU time of a callback, built from parts so it\n\
         # holds wherever in a wake-up the callback runs: its own work up to its publish, plus\n\
         # the largest work its executor was seen doing from the start of a wait and after a\n\
         # callback. That work grows with the callbacks in the process, so measure again when\n\
         # those change.\n\
         # Every cost was measured with the interceptor loaded, so it includes the interceptor's\n\
         # own work: about 5 us per callback on the host it was measured on, 7 with events\n\
         # recorded (`just interceptor-overhead` in tests/fixtures/rt_workspace measures yours).\n\
         # Run with interception on, that is the cost; without, the budget is larger than it\n\
         # needs to be by about that. Both are the safe side.\n\
         # A SCHED_DEADLINE runtime is CPU time, not elapsed time. p50/p99 are\n\
         # shown for judgement, not for pasting: under CBS an invocation that exceeds its runtime\n\
         # is throttled to the next replenishment, so a p99 budget turns the slowest 1% of\n\
         # invocations into a full-period stall.\n\
         #\n\
         # This is what this machine did on this run, under this load. It is NOT a WCET.\n\
         # Thread-CPU time also misses work a node hands to another thread. It includes interrupts\n\
         # on a kernel started with `tsc=noirqtime` (x86) or `irqtime=0` (arm64), and leaves most\n\
         # of them out on others: do not compare figures across the two.\n",
    );
    h
}

/// The `middleware_tasks` comment block from `middleware_jobs.json` (#628),
/// with `single_level_locks`' parts from `premises.json`; empty for a run
/// that did not measure the middleware.
fn render_middleware(run_dir: &Path) -> Option<crate::execution::middleware_jobs::Fragment> {
    use crate::execution::middleware_jobs as mj;
    let dir = run_dir
        .ancestors()
        .take(3)
        .find(|d| d.join(mj::FILE_NAME).is_file())?;
    let text = std::fs::read_to_string(dir.join(mj::FILE_NAME)).ok()?;
    let snap: mj::Snapshot = match serde_json::from_str(&text) {
        Ok(s) => s,
        Err(e) => {
            return Some(mj::Fragment {
                comments: format!("# middleware_tasks: {} is unreadable: {e}\n", mj::FILE_NAME),
                lines: String::new(),
            });
        }
    };
    let premises = std::fs::read_to_string(dir.join(crate::health::premises::FILE_NAME))
        .ok()
        .and_then(|t| serde_json::from_str::<serde_json::Value>(&t).ok())
        .map(|v| mj::premise_parts(&v));
    Some(mj::render(&snap, premises.as_ref()))
}

#[cfg(test)]
mod tests {
    /// The middleware lines (#628) join a `measured:` block another
    /// fragment opened, or open one of their own, and in each case the
    /// output parses as one YAML document with no key twice.
    mod joining {
        use super::super::{after_measured, with_lines};

        const LINES: &str = "    middleware_tasks:\n      rmw_cyclonedds_cpp:\n        \
                             receive_recv: { count: 1 }\n";

        fn parse(text: &str) -> serde_yaml_ng::Value {
            serde_yaml_ng::from_str(text).unwrap_or_else(|e| panic!("{e}:\n{text}"))
        }

        fn tasks(v: &serde_yaml_ng::Value, target: &str) -> serde_yaml_ng::Value {
            v["measured"][target]["middleware_tasks"]["rmw_cyclonedds_cpp"]["receive_recv"]["count"]
                .clone()
        }

        #[test]
        fn with_lines_joins_the_alarms_block_for_its_target() {
            let alarm = "\n# overheads.release: ...\nmeasured:\n  posix:\n    overheads:\n      \
                         release: { max: 9us }\n"
                .to_string();
            let out = with_lines(alarm.clone(), LINES, "posix");
            assert_eq!(out.matches("measured:").count(), 1, "{out}");
            let v = parse(&out);
            assert_eq!(tasks(&v, "posix"), serde_yaml_ng::Value::from(1));
            assert!(v["measured"]["posix"]["overheads"]["release"].is_mapping());
            // Nothing to add: the alarm as it was.
            assert_eq!(with_lines(alarm.clone(), "", "posix"), alarm);
        }

        #[test]
        fn with_lines_opens_a_block_where_the_alarm_has_none() {
            // Comments only (no alarm measured), and nothing at all (a run
            // with no events).
            for alarm in ["\n# overheads.release: no alarm measured\n", ""] {
                let out = with_lines(alarm.to_string(), LINES, "posix");
                assert_eq!(tasks(&parse(&out), "posix"), serde_yaml_ng::Value::from(1));
            }
            // A block for another target is not joined: a block of its own
            // follows, which `under_measured` then merges as it does any
            // target's.
            let other = "\nmeasured:\n  orin:\n    overheads: {}\n".to_string();
            let out = with_lines(other, LINES, "posix");
            assert!(
                out.ends_with(&format!("\nmeasured:\n  posix:\n{LINES}")),
                "{out}"
            );
        }

        #[test]
        fn after_measured_goes_under_the_key_discovery_opened() {
            let discovery = "# discovery: ...\nmeasured:\n  discovery:\n    /a/sub: { max: 3ms }\n";
            let out = format!("{discovery}{}", after_measured(discovery, LINES, "posix"));
            assert_eq!(out.matches("measured:").count(), 1, "{out}");
            let v = parse(&out);
            assert_eq!(tasks(&v, "posix"), serde_yaml_ng::Value::from(1));
            assert!(v["measured"]["discovery"]["/a/sub"].is_mapping());
            // At the very start of the text too.
            let bare = "measured:\n  discovery:\n    /a/sub: { max: 3ms }\n";
            let out = format!("{bare}{}", after_measured(bare, LINES, "posix"));
            assert_eq!(out.matches("measured:").count(), 1, "{out}");
        }

        #[test]
        fn after_measured_opens_a_key_where_discovery_did_not() {
            let discovery = "\n# discovery not measured:\n#   no discovery.json\n";
            let out = format!("{discovery}{}", after_measured(discovery, LINES, "posix"));
            assert_eq!(tasks(&parse(&out), "posix"), serde_yaml_ng::Value::from(1));
            assert_eq!(after_measured(discovery, "", "posix"), "");
        }
    }

    use super::*;

    /// #583: the K59 fragment `measure` prints parses as ros-contract's
    /// `measured.<target>` terms, and gives K59's silence facts: κ 0
    /// stated, λ the longest sweep delay, the granularity, and the drift
    /// from chrony's residual + skew. With no tracking, no drift and a note
    /// asking for the oscillator's specification; with a late sweep, no λ.
    #[test]
    fn the_k59_facts_parse_as_the_targets_terms() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path().join("interception");
        std::fs::create_dir_all(&dir).unwrap();
        let monitor = |late: u64| {
            serde_json::json!({
                "judges": true, "scheduling": "SCHED_FIFO 80", "period_ms": 10.0,
                "delay_bound_ms": 12.0, "delay_p50_ms": 10.1, "delay_p99_ms": 10.9,
                "delay_max_ms": 11.2, "outage_hold_max_ms": 0.8, "sweeps": 3000, "sweeps_late": late,
                "sweeps_cut_short": 0, "cpu_ms": 1.0, "cpu_max_per_period_ms": 0.1,
                "events": 10, "events_not_counted": 0
            })
            .to_string()
        };
        std::fs::write(dir.join("monitor.json"), monitor(0)).unwrap();
        let clock = crate::interception::clock::ClockFacts {
            format: 2,
            monotonic_res_ns: Some(1),
            tracking: crate::interception::clock::parse_chrony(
                "3A,ref.example,2,1.0,0,0,0,-6.448,-0.038,0.493,0,0,1027.0,Normal",
            )
            .ok(),
            tracking_unread: None,
            slew: Some(crate::interception::clock::SlewLimit {
                max_ppm: 500.0,
                by: "maxslewrate 500, /etc/chrony/conf.d/rt.conf:1".into(),
            }),
            slew_unread: None,
            rate: Some(crate::interception::clock::RateSeen {
                windows: 60,
                max_ppm: 12.5,
                longest_s: 1.1,
            }),
        };
        std::fs::write(
            dir.join("clock.json"),
            serde_json::to_string(&clock).unwrap(),
        )
        .unwrap();
        let fragment = with_k59(String::new(), tmp.path(), "posix");
        let yaml = &fragment[fragment.find("measured:").expect(&fragment)..];
        let measured: ros_launch_manifest_types::measured::Measured =
            serde_yaml_ng::from_str(yaml.trim_start_matches("measured:\n").trim_end())
                .unwrap_or_else(|e| panic!("{e}:\n{yaml}"));
        let f = measured.targets["posix"].silence_facts();
        assert_eq!(f.credit_lag_ms, Some(0.0));
        assert!((f.check_latency_ms.unwrap() - 12.0).abs() < 1e-9, "{f:?}");
        assert_eq!(f.granularity_ms, Some(1e-6));
        // #707: 0.531 ppm of frequency error, and chrony's slew limit.
        assert!((f.drift_ms_per_s.unwrap() - 0.500532).abs() < 1e-9, "{f:?}");
        assert!(
            fragment.contains("cost_skew: { max: 506.945us"),
            "{fragment}"
        );
        assert!(fragment.contains("at most 12.500 ppm"), "{fragment}");
        assert!(!fragment.contains("`maxslewrate 500`"), "{fragment}");

        // No figure where the limit is unknown, as in a run before #707, or
        // where the clock went past it; the default is charged in full.
        let with = |edit: &dyn Fn(&mut crate::interception::clock::ClockFacts)| {
            let mut c = clock.clone();
            edit(&mut c);
            std::fs::write(dir.join("clock.json"), serde_json::to_string(&c).unwrap()).unwrap();
            with_k59(String::new(), tmp.path(), "posix")
        };
        for (fragment, why) in [
            (with(&|c| c.slew = None), "run it again"),
            (
                with(&|c| c.rate.as_mut().unwrap().max_ppm = 600.0),
                "something else adjusts it",
            ),
        ] {
            assert!(fragment.contains(why), "{fragment}");
            assert!(!fragment.contains("\n      drift: {"), "{fragment}");
            assert!(!fragment.contains("\n      cost_skew: {"), "{fragment}");
        }
        let default = with(&|c| c.slew.as_mut().unwrap().max_ppm = 83333.334);
        assert!(default.contains("drift: { max: 83333."), "{default}");
        assert!(default.contains("`maxslewrate 500`"), "{default}");
        assert!(
            fragment.contains("play_launch's runtime monitor's facts"),
            "{fragment}"
        );

        // No tracking: no drift, and the oscillator's specification asked for.
        let clock = crate::interception::clock::ClockFacts {
            tracking: None,
            tracking_unread: Some("chrony is not synchronised".into()),
            ..clock
        };
        std::fs::write(
            dir.join("clock.json"),
            serde_json::to_string(&clock).unwrap(),
        )
        .unwrap();
        std::fs::write(dir.join("monitor.json"), monitor(2)).unwrap();
        let fragment = with_k59(String::new(), tmp.path(), "posix");
        assert!(!fragment.contains("\n      drift: {"), "{fragment}");
        assert!(fragment.contains("cannot measure its own"), "{fragment}");
        assert!(
            !fragment.contains("\n      check_latency: {"),
            "a late sweep: {fragment}"
        );
        assert!(
            fragment.contains("2 of 3000 sweeps were late"),
            "{fragment}"
        );
    }

    /// #375: a run that loaded a composable with intra-process comms off
    /// says so for each, found from the run directory or a file in it.
    #[test]
    fn a_run_with_intra_process_off_says_its_figures_are_not_production() {
        let run = tempfile::TempDir::new().unwrap();
        std::fs::create_dir(run.path().join("interception")).unwrap();
        assert_eq!(render_intra_process_off(run.path()), "");
        std::fs::write(
            run.path().join("run_info.json"),
            r#"{"version": "x", "intra_process_off": ["/ipc/listener"]}"#,
        )
        .unwrap();
        for arg in [
            run.path().to_path_buf(),
            run.path().join("interception/events.jsonl"),
        ] {
            let out = render_intra_process_off(&arg);
            assert!(
                out.starts_with("# NOTE: /ipc/listener ran with rclcpp's intra-process comms off")
                    && out.contains("not its production figures"),
                "{out}"
            );
        }
    }

    /// #234: the tail is the work after a callback, plus the work before the
    /// wait returned, plus, where the executor wakes up once more after its
    /// callbacks, the largest such wake-up.
    #[test]
    fn the_tail_is_printed_from_its_parts() {
        use crate::interception::executor_work::{ExecutorWork, Largest};
        let largest = |ns| Largest {
            ns,
            from: "the subscription to /a".into(),
        };
        let work = ExecutorWork {
            after: Some(largest(30_000)),
            before_return: Some(largest(20_000)),
            ..Default::default()
        };
        let ranked = tail_of(Some(&work), None);
        assert!(ranked.contains("(#234): 50 us"), "{ranked}");
        assert!(!ranked.contains("no callback"), "{ranked}");
        let humble = tail_of(Some(&work), Some(14.2));
        assert!(humble.contains("(#234): 65 us"), "{humble}");
        assert!(
            humble.contains("wake-up with no callback (15 us)"),
            "{humble}"
        );
        let old = ExecutorWork {
            before_return: None,
            ..work
        };
        assert_eq!(tail_of(Some(&old), None), "");
    }
    use crate::interception::measure::{Dist, PathStats};

    /// #406: no run is made from a partial model, and the bounds `measure`
    /// proposes would miss what it left out.
    #[test]
    fn measure_refuses_a_partial_model() {
        let (_dir, path) = crate::commands::partial_model_file();
        let err = format!("{:#}", read_model(&path).unwrap_err());
        assert!(
            err.contains("`measure` refuses") && err.contains("planning_launch"),
            "{err}"
        );
    }

    /// Register K33: a subscriber's age is timed from its stamp's first
    /// publish in the run, on the monotonic clock: the stamp born at 1.000 s
    /// on `/src` and taken at 1.030 s on `/t` (carried by `/p`) is 30 ms old.
    /// A subscriber whose stamps the run never saw published is listed.
    #[test]
    fn ages_are_timed_from_the_stamps_first_publish() {
        use ros_launch_manifest_model::{SubContract, TopicWiring};
        let mut m = SystemModel::default();
        let h = crate::runtime_enforcement::fnv1a(b"/t");
        m.structure.topics.insert(
            "/t".into(),
            TopicWiring {
                msg_type: "std_msgs/msg/Header".into(),
                publishers: vec!["/p/out".into()],
                subscribers: vec!["/c/in".into(), "/d/in".into()],
                ..Default::default()
            },
        );
        for ep in ["/c/in", "/d/in"] {
            m.contracts.sub_endpoints.insert(
                ep.into(),
                SubContract {
                    max_latency_ms: Some(20.0),
                    ..SubContract::default()
                },
            );
        }
        let body = format!(
            "{{\"r\":\"e\",\"n\":\"/src\",\"d\":\"pub\",\"h\":1,\"s\":5,\"ns\":0,\"t\":1000000000,\"c\":0,\"tid\":1}}\n\
             {{\"r\":\"e\",\"n\":\"/p\",\"d\":\"pub\",\"h\":{h},\"s\":5,\"ns\":0,\"t\":1020000000,\"c\":0,\"tid\":1}}\n\
             {{\"r\":\"e\",\"n\":\"/c\",\"d\":\"take\",\"h\":{h},\"s\":5,\"ns\":0,\"t\":1030000000,\"c\":0,\"tid\":2}}\n\
             {{\"r\":\"e\",\"n\":\"/d\",\"d\":\"take\",\"h\":{h},\"s\":9,\"ns\":0,\"t\":1030000000,\"c\":0,\"tid\":3}}\n"
        );
        let run = measure::parse_run(&body);
        let out = render_ages(&run, &m, Path::new("r/interception/events.jsonl"));
        assert!(out.contains("/c/in: { max: 30"), "{out}");
        assert!(out.contains("#   /d/in: no take"), "{out}");
    }

    /// #264 (ros-contract v0.3.70): `measure` writes each subscriber's
    /// time to match, the largest bound over its instances, as
    /// `measured.discovery`, and a platform file loads it back with the
    /// number intact. A subscriber the run could not bound is listed; one
    /// the model does not wire is left out.
    #[test]
    fn discovery_bounds_become_measured_discovery() {
        use ros_launch_manifest_model::TopicWiring;
        let dir = tempfile::tempdir().unwrap();
        std::fs::create_dir_all(dir.path().join("interception")).unwrap();
        std::fs::write(
            dir.path().join("interception/discovery.json"),
            r#"{"format": 1, "subscriptions": [
  {"member": "c", "node": "/c", "topic": "/t", "bound_ms": 120.5, "how": "first_sample_publish"},
  {"member": "c2", "node": "/c", "topic": "/t", "bound_ms": 80.0, "how": "first_sample_publish"},
  {"member": "d", "node": "/d", "topic": "/t", "bound_ms": null, "unverified": "no sample taken"},
  {"member": "x", "node": "/x", "topic": "/other", "bound_ms": 9.0}
]}"#,
        )
        .unwrap();
        let mut m = SystemModel::default();
        m.structure.topics.insert(
            "/t".into(),
            TopicWiring {
                msg_type: "std_msgs/msg/String".into(),
                publishers: vec!["/p/out".into()],
                subscribers: vec!["/c/in".into(), "/d/in".into()],
                ..Default::default()
            },
        );
        let out = render_discovery(dir.path(), &m);
        assert!(out.contains("/c/in: { max: 120.500ms, n: 2"), "{out}");
        assert!(out.contains("#   /d/in: no sample taken"), "{out}");
        assert!(!out.contains("/x/"), "{out}");
        let fragment: String = out
            .lines()
            .filter(|l| !l.trim_start().starts_with('#'))
            .collect::<Vec<_>>()
            .join("\n");
        let platform = format!("target: posix\npriority_assignment: chain_aware\n{fragment}\n");
        let file = ros_launch_manifest_sched::parse_platform_file_yaml(&platform)
            .unwrap_or_else(|e| panic!("measure's own output must load:\n{e}\n---\n{platform}"));
        let measured = file.measured;
        let obs = &measured.discovery["/c/in"];
        assert!((obs.max.as_millis_f64() - 120.5).abs() < 1e-9, "{obs:?}");
        assert_eq!(obs.n, Some(2));
        // No file: nothing printed.
        assert_eq!(render_discovery(&dir.path().join("nope"), &m), "");
    }

    /// Phase 97 P3: a model with two links, one crossed by an intercepted
    /// subscriber and one not; the run names its own directory.
    #[test]
    fn measure_proposes_each_link_from_the_run_or_says_unmeasured() {
        use ros_launch_manifest_model::{LinkContract, SubContract, TopicWiring};
        let mut m = SystemModel::default();
        m.structure.topics.insert(
            "/t".into(),
            TopicWiring {
                msg_type: "std_msgs/msg/Header".into(),
                publishers: vec!["/p/out".into()],
                subscribers: vec!["/far/in".into(), "/board/in".into()],
                ..Default::default()
            },
        );
        for (ep, link) in [("/far/in", "wire"), ("/board/in", "serial")] {
            m.contracts.sub_endpoints.insert(
                ep.into(),
                SubContract {
                    link: Some(link.into()),
                    max_transport_ms: Some(40.0),
                    ..Default::default()
                },
            );
            m.contracts.links.insert(
                link.into(),
                LinkContract {
                    max_transport_ms: 40.0,
                    ..Default::default()
                },
            );
        }
        let events = r#"{"r":"t","h":7,"n":"/t"}
{"r":"e","n":"/p","d":"pub","h":7,"s":1,"ns":0,"t":1000000000,"c":0,"tid":1}
{"r":"e","n":"/far","d":"take","h":7,"s":1,"ns":0,"t":1046420000,"c":0,"tid":2}
"#;
        let out = render_links(
            events,
            &m,
            Path::new("play_log/2026-11-03/interception/events.jsonl"),
        );
        assert!(out.contains("measured:\n  links:\n"), "{out}");
        assert!(
            out.contains("    wire: { max: 46.42ms, n: 1, run: \"play_log/2026-11-03\" }"),
            "{out}"
        );
        assert!(
            !out.contains("margin"),
            "a margin is design, not observation: {out}"
        );
        assert!(out.contains("this run is OVER it"), "{out}");
        assert!(out.contains("# serial: unmeasured"), "{out}");
        assert!(out.contains("transport cannot be measured"), "{out}");
    }

    /// `render_timers` for a 10 Hz timer path whose callbacks each start at
    /// `.0`, work for `.1` and then publish, `.2` late (`None`: a run from
    /// before #185), all in us.
    fn timers_of(callbacks: &[(u64, u64, Option<u32>)]) -> String {
        use ros_launch_manifest_model::{PathContract, TopicWiring};
        let mut m = SystemModel::default();
        m.structure.topics.insert(
            "/t".into(),
            TopicWiring {
                msg_type: "std_msgs/msg/Header".into(),
                publishers: vec!["/p/out".into()],
                subscribers: vec![],
                ..Default::default()
            },
        );
        m.contracts.node_paths.insert(
            "/p/tick".into(),
            PathContract {
                trigger: Some(ros_launch_manifest_sched::EffectiveTrigger::Timer { rate_hz: 10.0 }),
                output: vec!["/p/out".into()],
                ..Default::default()
            },
        );
        let mut events = String::from("{\"r\":\"t\",\"h\":7,\"n\":\"/t\"}\n");
        for (start, work, late) in callbacks {
            let (end, work) = ((start + work) * 1000, work * 1000);
            let late = late.map_or(String::new(), |l| format!(",\"l\":{l}"));
            events.push_str(&format!(
                "{{\"r\":\"e\",\"n\":\"/p\",\"d\":\"pub\",\"h\":7,\"s\":0,\"ns\":0,\"t\":{end},\"c\":0,\"tid\":1}}\n\
                 {{\"r\":\"j\",\"n\":\"/p\",\"id\":3,\"t\":{end},\"e\":{work},\"c\":0,\"tid\":1{late}}}\n"
            ));
        }
        let path = Path::new("play_log/r/interception/events.jsonl");
        render_timers(&measure::parse_run(&events), &m, path)
    }

    /// play_launch #185: a 10 Hz timer at `/p` publishes `/a`, which `/q`'s
    /// path takes and republishes on `/b` for `/r`'s path. Both inputs
    /// arrive once per 100 ms cycle; `/r` took one sample 12 ms late. A
    /// second publisher on `/b` makes `/b` no longer once per cycle.
    #[test]
    fn an_input_arriving_once_per_cycle_reports_its_arrival_jitter() {
        use ros_launch_manifest_model::{PathContract, TopicWiring};
        use ros_launch_manifest_sched::EffectiveTrigger;
        let mut m = SystemModel::default();
        for (t, p, s) in [("/a", "/p/out", "/q/in"), ("/b", "/q/out", "/r/in")] {
            m.structure.topics.insert(
                t.into(),
                TopicWiring {
                    msg_type: "std_msgs/msg/Header".into(),
                    publishers: vec![p.into()],
                    subscribers: vec![s.into()],
                    ..Default::default()
                },
            );
        }
        let path = |trigger, output: &str| PathContract {
            trigger: Some(trigger),
            output: vec![output.into()],
            ..Default::default()
        };
        m.contracts.node_paths.insert(
            "/p/tick".into(),
            path(EffectiveTrigger::Timer { rate_hz: 10.0 }, "/p/out"),
        );
        for (key, input, out) in [("/q/relay", "/q/in", "/q/out"), ("/r/use", "/r/in", "/r/x")] {
            let mut p = path(EffectiveTrigger::Input(vec![input.into()]), out);
            p.input = vec![input.into()];
            m.contracts.node_paths.insert(key.into(), p);
        }
        let mut events = String::from(
            "{\"r\":\"t\",\"h\":1,\"n\":\"/a\"}\n{\"r\":\"t\",\"h\":2,\"n\":\"/b\"}\n",
        );
        let take = |n: &str, h: u32, ms: u64| {
            format!(
                "{{\"r\":\"e\",\"n\":\"{n}\",\"d\":\"take\",\"h\":{h},\"s\":0,\"ns\":0,\"t\":{},\"c\":0,\"tid\":1}}\n",
                ms * 1_000_000
            )
        };
        for k in 0..4u64 {
            events.push_str(&take("/q", 1, 100 * k + 3));
            let late = if k == 2 { 12 } else { 0 };
            events.push_str(&take("/r", 2, 100 * k + 5 + late));
        }
        let out = render_arrivals(&measure::parse_run(&events), &m);
        assert!(
            out.contains("#   /q/relay: /a taken up to 0.00ms late on a 100.00ms grid"),
            "{out}"
        );
        assert!(
            out.contains("#   /r/use: /b taken up to 12.00ms late on a 100.00ms grid"),
            "{out}"
        );
        assert!(!out.contains("\nmeasured:"), "never a key: {out}");

        m.structure
            .topics
            .get_mut("/b")
            .unwrap()
            .publishers
            .push("/z/out".into());
        m.contracts.node_paths.insert(
            "/z/tick".into(),
            path(EffectiveTrigger::Timer { rate_hz: 10.0 }, "/z/out"),
        );
        let out = render_arrivals(&measure::parse_run(&events), &m);
        assert!(!out.contains("/r/use"), "{out}");
    }

    /// A 10 Hz timer whose publishes are 100, 104 and 98 ms apart: the late one
    /// started 1 ms late and worked 3 ms. The key is the 1 ms, since a rate
    /// bound adds the work's spread itself (play_launch #185, rlm K53).
    #[test]
    fn a_timer_paths_jitter_leaves_the_callbacks_work_out() {
        let out = timers_of(&[
            (0, 0, Some(0)),
            (100_000, 0, Some(0)),
            (201_000, 3_000, Some(1_000)),
            (302_000, 0, Some(0)),
        ]);
        assert!(out.contains("measured:\n  timers:\n"), "{out}");
        for line in [
            "    /p/tick: { jitter: 1.00ms, n: 4, run: \"play_log/r\" }\n",
            "    #   p99 1.00ms; the latest start was 0.2s after the first\n",
            "    #   publish gap: 4.00ms over the period\n",
        ] {
            assert!(out.contains(line), "{line}: {out}");
        }
    }

    /// Ticks all 20 ms late publish evenly, so their gap shows nothing: the
    /// key must read J, or its release-jitter readers are charged too little.
    #[test]
    fn equally_late_ticks_have_no_gap_and_the_key_reads_their_jitter() {
        let out = timers_of(&[
            (20_000, 0, Some(20_000)),
            (120_000, 0, Some(20_000)),
            (220_000, 0, Some(20_000)),
        ]);
        for line in [
            "    /p/tick: { jitter: 20.00ms, n: 3, ",
            "    #   publish gap: 0.00ms over the period\n",
        ] {
            assert!(out.contains(line), "{line}: {out}");
        }
    }

    /// J needs one callback and the gap two publishes: a timer that fired once
    /// has its jitter written, with no gap under it.
    #[test]
    fn a_timer_that_fired_once_has_a_jitter_and_no_gap() {
        let out = timers_of(&[(7_000, 0, Some(7_000))]);
        assert!(
            out.contains("    /p/tick: { jitter: 7.00ms, n: 1, "),
            "{out}"
        );
        assert!(!out.contains("#   publish gap:"), "{out}");
    }

    /// A run that recorded no lateness writes no `jitter`: the publish gap may
    /// be below J, so it is a comment, and the `measured:` key is left to the
    /// next section to open.
    #[test]
    fn a_run_without_lateness_writes_no_timer_jitter() {
        let out = timers_of(&[(0, 0, None), (100_000, 0, None), (204_000, 0, None)]);
        assert!(
            out.contains("#   /p/tick: publish gap 4.00ms over the period, n=3; take jitter J was not recorded"),
            "{out}"
        );
        assert!(
            out.lines().all(|l| l.is_empty() || l.starts_with('#')),
            "{out}"
        );
        let mut opened = false;
        assert_eq!(under_measured(&out, "timers", &mut opened), out);
        assert!(!opened);
    }

    fn measured(node: &str, name: &str, max_ns: u64) -> PathResult {
        PathResult {
            key: format!("{node}/{name}"),
            node: node.into(),
            name: name.into(),
            outcome: Outcome::Measured(PathStats {
                samples: 10,
                responses: 10,
                cost: Dist {
                    min: 0,
                    p50: max_ns / 2,
                    p99: max_ns,
                    max: max_ns,
                },
                response: Dist {
                    min: 0,
                    p50: max_ns,
                    p99: max_ns * 2,
                    max: max_ns * 2,
                },
                cross_thread_rejected: 0,
                impossible_rejected: 0,
                timer_published: None,
                until_publish: None,
                may_be_low: None,
                between: None,
                callback: None,
            }),
        }
    }

    /// #471: the most a callback may have taken stands beside its figure.
    #[test]
    fn a_figure_that_may_be_too_low_says_by_how_much() {
        let mut r = measured("/n", "p", 1_000_000);
        assert!(!render_of(std::slice::from_ref(&r)).contains("MAY BE TOO LOW"));
        let mut with = |low| {
            if let Outcome::Measured(s) = &mut r.outcome {
                s.may_be_low = Some(low);
            }
            render_of(std::slice::from_ref(&r))
        };
        let text = with((4, 3_000_000));
        assert!(text.contains("4 of them ran in more than one"), "{text}");
        assert!(text.contains("up to 3.00 ms"), "{text}");
        assert!(with((1, u64::MAX)).contains("nothing in the run limits"));
    }

    fn render_of(results: &[PathResult]) -> String {
        render(
            results,
            &Run::default(),
            Path::new("play_log/x/interception/events.jsonl"),
            Path::new("m.yaml"),
            &SystemModel::default(),
        )
    }

    /// #344: play_launch's executor sleeps until a point in time, so its nodes
    /// get no `sleep_setup`; what its alarm took is printed for
    /// the platform file.
    #[test]
    fn what_play_launchs_executor_ran_gets_an_alarm_and_no_sleep_setup() {
        let run_dir = tempfile::TempDir::new().unwrap();
        let write = |name: &str, text: &str| {
            let path = run_dir.path().join(name);
            std::fs::create_dir_all(path.parent().unwrap()).unwrap();
            std::fs::write(path, text).unwrap();
        };
        write(
            "interception/callbacks.json",
            &serde_json::json!([
                { "node": "/detector", "callback": crate::interception::jobs::NOTHING,
                  "runs": 3, "cost_max_us": 32.4 },
            ])
            .to_string(),
        );
        write(
            "node/detector/err",
            "[INFO] [1.2] [ranked_executor]: the timer alarm rang 654 times, for at most 13.4 us \
             of CPU time\n",
        );
        let run = Run {
            jobs: vec![measure::JobRecord {
                n: "/detector".into(),
                id: 1,
                k: 2,
                t: 10,
                e: 5,
                c: 5,
                tid: 1,
                l: None,
                w: Some(20_000),
                p: None,
                s: None,
            }],
            ..Run::default()
        };
        let text = |run_dir: &Path| {
            render(
                &[measured("/detector", "detect", 9_100_000)],
                &run,
                &run_dir.join("interception/events.jsonl"),
                Path::new("m.yaml"),
                &SystemModel::default(),
            )
        };
        let out = text(run_dir.path());
        assert!(out.contains("\n    sleep_setup: 20us\n"), "{out}");
        let alarm =
            || render_timer_alarm(&run_dir.path().join("interception/events.jsonl"), "posix");
        assert_eq!(alarm(), "", "no executor of play_launch's");
        write("callback_ranks.tsv", "/detector\ttimer\t100000000\t3\n");
        // It loads as a platform file, after another `measured:` section.
        let mut opened = true;
        let platform = format!(
            "target: posix\npriority_assignment: chain_aware\nmeasured:\n  paths: {{}}\n{}",
            under_measured(&alarm(), "posix", &mut opened)
        );
        let file = ros_launch_manifest_sched::parse_platform_file_yaml(&platform)
            .unwrap_or_else(|e| panic!("measure's own output must load:\n{e}\n---\n{platform}"));
        let overheads = file.measured.targets["posix"].overheads.as_ref().unwrap();
        let Some(ros_launch_manifest_types::host_facts::Overhead::Term(t)) = &overheads.release
        else {
            panic!("{overheads:?}")
        };
        assert_eq!(t.max.unwrap().as_nanos(), 46_000);
        let out = text(run_dir.path());
        assert!(!out.contains("sleep_setup: "), "{out}");
        assert!(
            out.contains("No `sleep_setup`: play_launch's executor"),
            "{out}"
        );
        // With a process of its own.
        write("node/detector/err", "");
        write(
            "load_node/detector/err",
            "[INFO] [1.2] [ranked_executor]: the timer alarm rang 7 times, for at most 9.0 us \
             of CPU time\n",
        );
        assert!(
            alarm().contains("max: 42us, source: measured, n: 7,"),
            "{}",
            alarm()
        );
        write("load_node/detector/err", "");
        // Killed: it logged nothing.
        assert!(alarm().contains("no alarm measured"), "{}", alarm());
        assert!(!alarm().contains("measured:\n"), "{}", alarm());
    }

    /// The fragment must parse as a PLATFORM FILE, not merely as YAML.
    ///
    /// This is the assertion whose absence shipped a broken verb.
    /// `fragment_is_pasteable_yaml_under_overrides` below checks the output is
    /// well-formed YAML, which it always was — and `deny_unknown_fields` on
    /// `PosixOverride` rejected it anyway, because the struct spelled the
    /// field `budget_us` while this renders the Phase 59 `budget: <n>us`:
    ///
    /// ```text
    /// overrides.lidar_driver: unknown field `budget`, expected one of
    /// `priority`, `core`, `sched_class`, `cpus`, `nice`, `uclamp_min`,
    /// `uclamp_max`, `budget_us`
    /// ```
    ///
    /// "Pasteable" is a claim about the consumer, so only the consumer can
    /// check it. Every other test here asserts on the string this module
    /// itself produces, which is self-consistent by construction and was
    /// wrong for exactly that reason.
    #[test]
    fn the_fragment_is_accepted_by_the_platform_file_loader() {
        let out = render_of(&[
            measured("/detector", "detect", 9_100_000),
            measured("/brake", "stop", 3_000_000),
        ]);
        let fragment: String = out
            .lines()
            .filter(|l| !l.trim_start().starts_with('#'))
            .collect::<Vec<_>>()
            .join("\n");

        // Exactly what an integrator does: paste it under a platform file's
        // head.
        let platform = format!("target: posix\npriority_assignment: chain_aware\n{fragment}\n");
        let file = ros_launch_manifest_sched::parse_platform_file_yaml(&platform)
            .unwrap_or_else(|e| panic!("measure's own output must load:\n{e}\n---\n{platform}"));

        let budget = |node: &str| {
            let ros_launch_manifest_sched::PlatformOverrideEntry::Posix(ov) =
                file.overrides.get(node).expect("override present")
            else {
                panic!("posix override");
            };
            ov.budget.map(|d| d.as_micros())
        };
        // And the value survives the round trip — a fragment that parses but
        // loses the number would be a subtler version of the same bug.
        assert_eq!(budget("/detector"), Some(9100));
        assert_eq!(budget("/brake"), Some(3000));
    }

    #[test]
    fn fragment_is_pasteable_yaml_under_overrides() {
        let out = render_of(&[measured("/detector", "detect", 9_100_000)]);
        assert!(out.contains("overrides:\n  /detector:\n"), "{out}");
        assert!(out.contains("budget: 9100us"), "{out}");
        // The pasteable part must parse as YAML on its own.
        let yaml_only: String = out
            .lines()
            .filter(|l| !l.trim_start().starts_with('#'))
            .collect::<Vec<_>>()
            .join("\n");
        let v: serde_yaml_ng::Value = serde_yaml_ng::from_str(&yaml_only).unwrap();
        // Canonical spelling: the value is a duration string now, not a bare
        // number, which is the phase-59 point — a reader cannot mistake its
        // unit.
        assert_eq!(
            v["overrides"]["/detector"]["budget"].as_str(),
            Some("9100us")
        );
    }

    /// #291: a node with two callbacks gets a figure for each path too, and the
    /// file reads them back.
    #[test]
    fn a_node_with_two_callbacks_gets_a_figure_for_each_path() {
        let out = render_of(&[
            measured("/detector", "detect", 9_100_000),
            measured("/detector", "report", 400_000),
        ]);
        let text = format!("target: posix\npriority_assignment: manual\n{out}");
        let file = ros_launch_manifest_sched::parse_platform_file_yaml(&text).unwrap();
        let ros_launch_manifest_sched::PlatformOverrideEntry::Posix(ov) =
            &file.overrides["/detector"]
        else {
            panic!("posix override");
        };
        assert_eq!(ov.budget.map(|d| d.as_micros()), Some(9500), "{out}");
        let each: Vec<_> = ov
            .budgets
            .iter()
            .map(|(p, d)| (p.as_str(), d.as_micros()))
            .collect();
        assert_eq!(each, [("detect", 9100), ("report", 400)], "{out}");
        let one = render_of(&[measured("/detector", "detect", 9_100_000)]);
        assert!(!one.contains("budgets:"), "{one}");
    }

    #[test]
    fn header_says_it_is_not_a_wcet() {
        let out = render_of(&[measured("/n", "p", 1_000_000)]);
        assert!(out.contains("NOT a WCET"), "{out}");
        assert!(out.contains("MAXIMUM"), "{out}");
    }

    /// Registers K19, K33: the response's worst and best case go to the
    /// platform file's `measured.paths`, which rlm's `Measured` reads, and
    /// nothing lands in `overrides:`.
    #[test]
    fn the_response_is_offered_to_the_platform_file_as_measured_paths() {
        let out = render_measured_paths(
            &[measured("/detector", "detect", 8_000_000)],
            Path::new("play_log/x/interception/events.jsonl"),
        );
        let v: serde_yaml_ng::Value = serde_yaml_ng::from_str(&out).unwrap();
        let facts: ros_launch_manifest_types::measured::Measured =
            serde_yaml_ng::from_value(v["measured"].clone()).unwrap();
        let p = &facts.paths["/detector/detect"];
        assert!(p.min.is_some(), "{out}");
        assert!(p.max >= p.min.unwrap(), "{out}");
        let all = render_of(&[measured("/detector", "detect", 8_000_000)]);
        assert!(!all.contains("min_latency"), "{all}");
    }

    #[test]
    fn response_is_reported_but_never_pasted() {
        let out = render_of(&[measured("/n", "p", 1_000_000)]);
        let response_line = out
            .lines()
            .find(|l| l.contains("response"))
            .expect("response reported");
        assert!(
            response_line.trim_start().starts_with('#'),
            "response must stay a comment — no field takes it: {response_line}"
        );
    }

    #[test]
    fn unmeasurable_paths_are_listed_with_reasons() {
        let out = render_of(&[
            measured("/n", "p", 1_000_000),
            PathResult {
                key: "/timer_node/tick".into(),
                node: "/timer_node".into(),
                name: "tick".into(),
                outcome: Outcome::NotMeasured(NotMeasured::NoInputTrigger),
            },
            PathResult {
                key: "/quiet/idle".into(),
                node: "/quiet".into(),
                name: "idle".into(),
                outcome: Outcome::NotMeasured(NotMeasured::NotObserved),
            },
        ]);
        assert!(out.contains("/timer_node/tick: timer-triggered"), "{out}");
        assert!(
            out.contains("/quiet/idle: declared, but no matching traffic"),
            "{out}"
        );
        // ...and they must NOT appear as an override with no budget.
        assert!(!out.contains("/timer_node:\n"), "{out}");
    }

    #[test]
    fn multi_path_node_sums_and_says_so() {
        let out = render_of(&[
            measured("/n", "a", 3_000_000),
            measured("/n", "b", 4_500_000),
        ]);
        assert!(out.contains("budget: 7500us"), "{out}");
        assert!(out.contains("SUM over this node's callbacks"), "{out}");
    }

    #[test]
    fn a_run_with_nothing_measurable_says_so_instead_of_printing_empty() {
        let out = render_of(&[PathResult {
            key: "/n/p".into(),
            node: "/n".into(),
            name: "p".into(),
            outcome: Outcome::NotMeasured(NotMeasured::Unstamped { messages: 42 }),
        }]);
        assert!(!out.contains("overrides:"), "{out}");
        assert!(out.contains("Nothing was measurable"), "{out}");
        assert!(
            out.contains("42 message(s) carried no header.stamp"),
            "{out}"
        );
    }

    #[test]
    fn path_key_splits_into_node_and_name() {
        assert_eq!(
            split_path_key("/safety/detector/detect"),
            ("/safety/detector", "detect")
        );
    }

    /// Phase 95: a timed request leg is printed as the client's contract
    /// key with the maximum; a client nothing answered says so; a server
    /// says whether the middleware filled the source timestamp.
    #[test]
    fn request_legs_are_offered_to_the_contract_as_a_link() {
        use crate::interception::{CallSnapshot, ClientRow, ServerRow, calls::Dist};
        let mut model = SystemModel::default();
        model.structure.services.insert(
            "/comfort/operate".into(),
            ros_launch_manifest_model::ServiceWiring {
                srv_type: "std_srvs/srv/Trigger".into(),
                server: vec!["/sys/comfort_op/operate".into()],
                client: vec!["/sys/handler/operate".into()],
                ..Default::default()
            },
        );
        let client = |node: &str, leg: Option<Dist>| ClientRow {
            node: node.into(),
            node_known: true,
            member: "m".into(),
            service: "/comfort/operate".into(),
            sent: 4,
            answered: u64::from(leg.is_some()) * 4,
            open: 0,
            oldest_open_ms: None,
            expired: 0,
            request_leg: leg,
            round_trip: None,
        };
        let snap = CallSnapshot {
            clients: vec![
                client(
                    "/sys/handler",
                    Some(Dist {
                        n: 4,
                        min_ms: 0.2,
                        p50_ms: 0.3,
                        p99_ms: 0.9,
                        max_ms: 1.25,
                    }),
                ),
                client("/sys/other", None),
            ],
            servers: vec![ServerRow {
                node: "/sys/comfort_op".into(),
                member: "m".into(),
                service: "/comfort/operate".into(),
                taken: 4,
                responded: 4,
                source_timestamp_filled: 4,
                source_timestamp_zero: 0,
            }],
        };
        let out = render_calls(&snap, &model);
        assert!(
            out.contains(
                "#   nodes.sys/handler.cli.operate.link -> measured.links.<l>.max: 1.250ms"
            ),
            "{out}"
        );
        assert!(
            out.contains("p50 0.300 p99 0.900 max 1.250 ms  n=4"),
            "{out}"
        );
        assert!(
            out.contains("/sys/other -> /comfort/operate: not measured: 4 sent, 0 answered"),
            "{out}"
        );
        assert!(out.contains("source timestamp on 4, absent on 0"), "{out}");
        // Every line is a comment: stdout stays pasteable under `overrides:`.
        assert!(
            out.lines().all(|l| l.is_empty() || l.starts_with('#')),
            "{out}"
        );
    }

    #[test]
    fn missing_events_file_names_the_config_that_produces_it() {
        let dir = tempfile::tempdir().unwrap();
        let err = resolve_events_path(dir.path()).unwrap_err().to_string();
        assert!(err.contains("interception.enabled: true"), "{err}");
    }

    /// #280: a budget is a fact about the executor it was measured in, so the
    /// fragment names the container and what it held.
    #[test]
    fn the_fragment_names_the_executor_and_what_it_held() {
        let model = SystemModel::from_yaml_str(
            "meta: { version: 1, generator: test }\nstructure:\n  scopes: {}\n  nodes:\n    \
             /box: { scope: a, package: p, executable: e }\n    \
             /a: { scope: a, package: p, executable: e, container: /box }\n    \
             /b: { scope: a, package: p, executable: e, container: /box }\n",
        )
        .unwrap();
        let job = |n: &str, id: u32| {
            format!(r#"{{"r":"j","n":"{n}","id":{id},"t":9,"e":4,"c":2,"tid":1,"w":3}}"#)
        };
        let run = measure::parse_run(&[job("/box", 1), job("/box", 2), job("/box", 2)].join("\n"));
        assert_eq!(
            executor_of(&run, &model, "/a"),
            "container /box as it was (nodes: 2, callbacks seen: 2)"
        );
        // With a process of its own it has events of its own.
        let own = format!(
            "{}\n{}",
            job("/a", 1),
            r#"{"r":"e","n":"/a","d":"pub","h":2,"s":5,"ns":0,"t":2,"c":0,"tid":1}"#
        );
        assert_eq!(
            executor_of(&measure::parse_run(&own), &model, "/a"),
            "its own process as it was (callbacks seen: 1)"
        );
    }
}
