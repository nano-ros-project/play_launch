//! The wiring a recorded run created (#576).
//!
//! A remap says nothing about what it renames, so since #575 the launch tree
//! alone puts no topic, service or action in the model. A run shows them as
//! facts: the interceptor records every publisher, subscription, service
//! server and client a process creates, with its node, its name as rcl
//! resolved it and its type, in `interception/endpoints.tsv`. `--observed
//! <run-dir>` reads that file and wires the model from it.
//!
//! Four rules hold everything here:
//! - **A contract wins.** A name any contract declares, even by type only,
//!   takes nothing from the run: a run confirms a stated fact and adds none
//!   (ros-contract v0.3.80's `Provenance`). An endpoint the run shows on
//!   such a name that the contract does not state is reported
//!   (`observed-beyond-contract`), not dropped in silence.
//! - **Every observed entity has a type.** A name whose endpoints carry none
//!   is reported (`observed-untyped`), never wired: nano-ros drops an untyped
//!   topic, which is how a guessed one looked (nano-ros #8081). One whose
//!   endpoints disagree is reported too, since DDS matches none of them.
//! - **Only the model's nodes.** An endpoint of a process the launch tree did
//!   not start (play_launch's own, a tool) is left out and counted.
//! - **No middleware plumbing.** `/rosout`, `/parameter_events`, a
//!   container's component events, the parameter and type description
//!   services, and an action's own topics and services other than its goal
//!   service. `/tf`, `/tf_static` and `/clock` are data, kept: localization
//!   reaches control through tf, and under `use_sim_time` every node reads
//!   `/clock`. A rule that finds their fan-out a problem deals with it
//!   itself.
//!
//! An action is wired from its goal service, `<action>/_action/send_goal`,
//! whose type `pkg/action/Name_SendGoal` names the action `pkg/action/Name`.

use std::{
    collections::{BTreeMap, BTreeSet},
    path::Path,
};

use ros_launch_manifest_check::{Diagnostic, Severity};

use super::{
    launch_dump::LaunchDump,
    manifest_loader::{ManifestIndex, ResolvedService, ResolvedTopic},
};

/// What a row of `endpoints.tsv` is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Kind {
    Pub,
    Sub,
    Server,
    Client,
}

impl Kind {
    fn parse(s: &str) -> Option<Self> {
        Some(match s {
            "pub" => Self::Pub,
            "sub" => Self::Sub,
            "srv" => Self::Server,
            "cli" => Self::Client,
            _ => return None,
        })
    }
}

/// One endpoint the run created.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
struct Row {
    member: String,
    node: String,
    kind: Kind,
    name: String,
    ty: String,
}

fn parse(body: &str) -> Vec<Row> {
    body.lines()
        .filter_map(|line| {
            let p: Vec<&str> = line.split('\t').collect();
            if p.len() < 5 {
                return None;
            }
            Some(Row {
                member: p[0].to_string(),
                node: p[2].to_string(),
                kind: Kind::parse(p[3])?,
                name: p[4].to_string(),
                ty: p.get(5).copied().unwrap_or_default().to_string(),
            })
        })
        .collect()
}

/// `endpoints.tsv` of a run directory, its `interception/` directory, or
/// the file itself.
fn endpoints_file(run: &Path) -> std::path::PathBuf {
    if run.is_file() {
        return run.to_path_buf();
    }
    if run.join("endpoints.tsv").is_file() {
        return run.join("endpoints.tsv");
    }
    run.join("interception").join("endpoints.tsv")
}

/// Topics only the middleware uses.
fn is_plumbing_topic(name: &str) -> bool {
    matches!(name, "/rosout" | "/parameter_events")
        || name.ends_with("/_container/component_events")
        || name.contains("/_action/")
}

/// Services every rclcpp or rclpy node serves, by type.
fn is_plumbing_service(ty: &str) -> bool {
    ty.starts_with("rcl_interfaces/srv/") || ty.starts_with("type_description_interfaces/srv/")
}

/// The model's node for a row: its ROS name where the launch tree names the
/// node so, else the process's model key, whose ordinal (`-1`, #0017) an
/// executable-derived key carries and the launch dump does not.
fn node_of(row: &Row, nodes: &BTreeSet<String>) -> Option<String> {
    if nodes.contains(&row.node) {
        return Some(row.node.clone());
    }
    if nodes.contains(&row.member) {
        return Some(row.member.clone());
    }
    let bare = row
        .member
        .rsplit_once('-')
        .filter(|(_, n)| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()))
        .map(|(head, _)| head)?;
    nodes.contains(bare).then(|| bare.to_string())
}

/// An endpoint name for `name` in `node`, unique among `taken`: the last
/// segment of the name where that is free, else the whole name flattened,
/// else with a number. A ref is `<node>/<endpoint>`, so it has no `/`.
fn endpoint_name(name: &str, taken: &mut BTreeSet<String>) -> String {
    let flat = |s: &str| -> String {
        s.chars()
            .map(|c| {
                if c.is_ascii_alphanumeric() || c == '_' {
                    c
                } else {
                    '_'
                }
            })
            .collect()
    };
    let trimmed = name.trim_start_matches('/');
    let mut base = flat(trimmed.rsplit('/').next().unwrap_or(""));
    if base.is_empty() || taken.contains(&base) {
        base = flat(trimmed);
    }
    let mut candidate = base.clone();
    let mut n = 2;
    while candidate.is_empty() || taken.contains(&candidate) {
        candidate = format!("{base}_{n}");
        n += 1;
    }
    taken.insert(candidate.clone());
    candidate
}

/// The endpoints of one name, by kind, and the types they reported.
#[derive(Default)]
struct Entity {
    ends: BTreeMap<Kind, BTreeSet<String>>,
    types: BTreeSet<String>,
    untyped: usize,
}

/// Wire `index` from the run at `run`, where no contract declares the name.
/// Runs after every contract is merged.
pub fn apply(dump: &LaunchDump, index: &mut ManifestIndex, run: &Path) {
    let file = endpoints_file(run);
    let body = match std::fs::read_to_string(&file) {
        Ok(b) => b,
        Err(e) => {
            index.load_diagnostics.push(Diagnostic {
                rule_id: "observed-unreadable".to_string(),
                severity: Severity::Error,
                message: format!(
                    "--observed: cannot read {}: {e}. A run records its endpoints only with \
                     interception on (`--interception on`)",
                    file.display()
                ),
                path: "observed".to_string(),
                span: None,
            });
            index.total_errors += 1;
            return;
        }
    };
    let records = super::sched_loader::scheduled_records_from_dump(dump);
    let scope_of: BTreeMap<String, Option<usize>> = records
        .iter()
        .map(|r| (r.fqn.clone(), r.scope_id))
        .collect();
    let nodes: BTreeSet<String> = scope_of.keys().cloned().collect();

    // Endpoint names a contract already uses, per node.
    let mut taken: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    let refs = index
        .topics
        .values()
        .flat_map(|t| t.publishers.iter().chain(&t.subscribers))
        .chain(
            index
                .services
                .values()
                .chain(index.actions.values())
                .flat_map(|s| s.servers.iter().chain(&s.clients)),
        );
    for r in refs {
        if let Some((n, e)) = r.rsplit_once('/') {
            taken
                .entry(n.to_string())
                .or_default()
                .insert(e.to_string());
        }
    }

    let rows = parse(&body);
    let calls_recorded = rows
        .iter()
        .any(|r| matches!(r.kind, Kind::Server | Kind::Client));
    let mut topics: BTreeMap<String, Entity> = BTreeMap::new();
    let mut services: BTreeMap<String, Entity> = BTreeMap::new();
    let mut actions: BTreeMap<String, Entity> = BTreeMap::new();
    let mut foreign: BTreeSet<String> = BTreeSet::new();
    let mut beyond: BTreeSet<String> = BTreeSet::new();
    for row in &rows {
        let (map, name, ty) = match row.kind {
            Kind::Pub | Kind::Sub => {
                if is_plumbing_topic(&row.name) {
                    continue;
                }
                (&mut topics, row.name.clone(), row.ty.clone())
            }
            Kind::Server | Kind::Client => {
                if is_plumbing_service(&row.ty) {
                    continue;
                }
                match row.name.split_once("/_action/") {
                    Some((action, "send_goal")) => {
                        let ty = row
                            .ty
                            .strip_suffix("_SendGoal")
                            .unwrap_or_default()
                            .to_string();
                        (&mut actions, action.to_string(), ty)
                    }
                    Some(_) => continue,
                    None => (&mut services, row.name.clone(), row.ty.clone()),
                }
            }
        };
        let Some(node) = node_of(row, &nodes) else {
            foreign.insert(row.node.clone());
            continue;
        };
        // A contract's name: the run adds nothing, and an endpoint the
        // contract does not state is reported.
        let stated = match row.kind {
            Kind::Pub => index.topics.get(&name).map(|t| &t.publishers),
            Kind::Sub => index.topics.get(&name).map(|t| &t.subscribers),
            Kind::Server => index
                .services
                .get(&name)
                .or_else(|| index.actions.get(&name))
                .map(|s| &s.servers),
            Kind::Client => index
                .services
                .get(&name)
                .or_else(|| index.actions.get(&name))
                .map(|s| &s.clients),
        };
        let declared = index.topics.contains_key(&name)
            || index.services.contains_key(&name)
            || index.actions.contains_key(&name);
        if declared {
            let known = stated.is_some_and(|refs| {
                refs.iter()
                    .any(|r| r.rsplit_once('/').is_some_and(|(n, _)| n == node))
            });
            if !known {
                let side = match row.kind {
                    Kind::Pub => "publisher",
                    Kind::Sub => "subscriber",
                    Kind::Server => "server",
                    Kind::Client => "client",
                };
                beyond.insert(format!("{name}: {side} {node}"));
            }
            continue;
        }
        let entity = map.entry(name).or_default();
        // An action's ends are its goal service's.
        entity.ends.entry(row.kind).or_default().insert(node);
        if ty.is_empty() {
            entity.untyped += 1;
        } else {
            entity.types.insert(ty);
        }
    }

    let mut untyped: Vec<String> = Vec::new();
    let mut disagree: Vec<String> = Vec::new();
    let mut counts = [0usize; 3];
    let ends = |name: &str,
                nodes: Option<&BTreeSet<String>>,
                taken: &mut BTreeMap<String, BTreeSet<String>>|
     -> (Vec<String>, Vec<usize>) {
        let mut refs = Vec::new();
        let mut scopes = Vec::new();
        for node in nodes.into_iter().flatten() {
            let ep = endpoint_name(name, taken.entry(node.clone()).or_default());
            refs.push(format!("{node}/{ep}"));
            if let Some(Some(s)) = scope_of.get(node) {
                scopes.push(*s);
            }
        }
        (refs, scopes)
    };
    let typed =
        |name: &str, e: &Entity, untyped: &mut Vec<String>, disagree: &mut Vec<String>| match e
            .types
            .len()
        {
            0 => {
                untyped.push(name.to_string());
                None
            }
            1 => e.types.iter().next().cloned(),
            _ => {
                let all: Vec<&str> = e.types.iter().map(String::as_str).collect();
                disagree.push(format!("{name} ({})", all.join(", ")));
                None
            }
        };
    for (name, e) in &topics {
        let Some(msg_type) = typed(name, e, &mut untyped, &mut disagree) else {
            continue;
        };
        let (publishers, mut scope_ids) = ends(name, e.ends.get(&Kind::Pub), &mut taken);
        let (subscribers, more) = ends(name, e.ends.get(&Kind::Sub), &mut taken);
        scope_ids.extend(more);
        scope_ids.sort_unstable();
        scope_ids.dedup();
        index.topics.insert(
            name.clone(),
            ResolvedTopic {
                fqn: name.clone(),
                observed: true,
                msg_type,
                qos: None,
                publishers,
                subscribers,
                rate_hz: None,
                derived_rate_hz: None,
                lossless: false,
                e2e: None,
                depends_on: None,
                scope_ids,
                on_silence_after_ms: None,
            },
        );
        counts[0] += 1;
    }
    for (is_action, map) in [(false, &services), (true, &actions)] {
        for (name, e) in map {
            let Some(srv_type) = typed(name, e, &mut untyped, &mut disagree) else {
                continue;
            };
            let (servers, mut scope_ids) = ends(name, e.ends.get(&Kind::Server), &mut taken);
            let (clients, more) = ends(name, e.ends.get(&Kind::Client), &mut taken);
            scope_ids.extend(more);
            scope_ids.sort_unstable();
            scope_ids.dedup();
            let s = ResolvedService {
                fqn: name.clone(),
                observed: true,
                srv_type,
                servers,
                clients,
                scope_ids,
                client_calls: BTreeMap::new(),
            };
            if is_action {
                index.actions.insert(name.clone(), s);
                counts[2] += 1;
            } else {
                index.services.insert(name.clone(), s);
                counts[1] += 1;
            }
        }
    }

    let mut message = format!(
        "{} topic(s), {} service(s) and {} action(s) wired from the run {} that no contract \
         declares (provenance `observed`); a name a contract declares takes nothing from the run",
        counts[0],
        counts[1],
        counts[2],
        file.display()
    );
    if !foreign.is_empty() {
        message.push_str(&format!(
            "; endpoints of {} node(s) the launch tree does not start were left out",
            foreign.len()
        ));
    }
    if !calls_recorded {
        message.push_str(
            "; the run recorded no service server or client (an interceptor older than #576), \
             so no service or action is observed",
        );
    }
    index.merge_diagnostics.push(Diagnostic {
        rule_id: "graph-observed".to_string(),
        severity: Severity::Info,
        message,
        path: "observed".to_string(),
        span: None,
    });
    if !beyond.is_empty() {
        let all: Vec<&str> = beyond.iter().map(String::as_str).collect();
        index.merge_diagnostics.push(Diagnostic {
            rule_id: "observed-beyond-contract".to_string(),
            severity: Severity::Info,
            message: format!(
                "the run {} shows {} endpoint(s) on names a contract declares that the contract \
                 does not state; the contract's wiring is kept: {}",
                file.display(),
                beyond.len(),
                all.join(", ")
            ),
            path: "observed".to_string(),
            span: None,
        });
    }
    if !untyped.is_empty() || !disagree.is_empty() {
        let mut message =
            String::from("--observed: not wired, since a model entity needs one type");
        if !untyped.is_empty() {
            message.push_str(&format!(
                "; {} name(s) whose endpoints reported no type (introspection could not \
                 answer): {}",
                untyped.len(),
                untyped.join(", ")
            ));
        }
        if !disagree.is_empty() {
            message.push_str(&format!(
                "; {} name(s) whose endpoints reported different types, which DDS does not \
                 match: {}",
                disagree.len(),
                disagree.join(", ")
            ));
        }
        message.push_str(". A contract can state them");
        index.merge_diagnostics.push(Diagnostic {
            rule_id: "observed-untyped".to_string(),
            severity: Severity::Warning,
            message,
            path: "observed".to_string(),
            span: None,
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Nodes `/n`, `/m` (named) and `/x` (unnamed: its key is its
    /// executable, and its process's model key `/x-1`).
    fn dump() -> LaunchDump {
        let node = |name: Option<&str>, exec: &str| {
            serde_json::json!({
                "executable": exec, "name": name, "exec_name": exec,
                "params_files": [], "cmd": [], "scope": 0, "remaps": [],
            })
        };
        serde_json::from_value(serde_json::json!({
            "node": [node(Some("n"), "n"), node(Some("m"), "m"), node(None, "x")],
            "load_node": [], "container": [], "lifecycle_node": [], "file_data": {},
            "scopes": [{
                "id": 0, "ns": "/", "parent": null,
                "origin": {"file": "a.launch.xml", "path": "/nowhere/a.launch.xml"}
            }]
        }))
        .expect("valid LaunchDump")
    }

    fn run(rows: &[(&str, &str, &str, &str, &str)], index: &mut ManifestIndex) {
        let dir = tempfile::tempdir().unwrap();
        let body: String = rows
            .iter()
            .map(|(member, node, kind, name, ty)| {
                format!("{member}\t1\t{node}\t{kind}\t{name}\t{ty}\n")
            })
            .collect();
        std::fs::create_dir(dir.path().join("interception")).unwrap();
        std::fs::write(dir.path().join("interception/endpoints.tsv"), body).unwrap();
        apply(&dump(), index, dir.path());
    }

    fn note(index: &ManifestIndex, rule: &str) -> String {
        index
            .merge_diagnostics
            .iter()
            .find(|d| d.rule_id == rule)
            .map(|d| d.message.clone())
            .unwrap_or_default()
    }

    /// #576: what a run created is wired, typed and marked observed; the
    /// plumbing, an untyped name and another process's endpoints are not.
    #[test]
    fn a_run_wires_what_no_contract_declares() {
        let mut index = ManifestIndex::default();
        let declared = ResolvedTopic {
            fqn: "/declared".into(),
            observed: false,
            msg_type: "std_msgs/msg/Header".into(),
            qos: None,
            publishers: vec!["/m/out".into()],
            subscribers: vec![],
            rate_hz: None,
            derived_rate_hz: None,
            lossless: false,
            e2e: None,
            depends_on: None,
            scope_ids: vec![0],
            on_silence_after_ms: None,
        };
        index.topics.insert("/declared".into(), declared);
        let s = "std_msgs/msg/String";
        run(
            &[
                ("/n", "/n", "pub", "/a", s),
                ("/m", "/m", "sub", "/a", ""),
                // The unnamed node: its real name, and the process's key.
                ("/x-1", "/real_x", "sub", "/a", s),
                ("/n", "/n", "pub", "/untyped", ""),
                ("/m", "/m", "pub", "/declared", s),
                ("/m", "/m", "sub", "/declared", s),
                ("/n", "/n", "pub", "/rosout", "rcl_interfaces/msg/Log"),
                ("/n", "/n", "pub", "/tf", "tf2_msgs/msg/TFMessage"),
                (
                    "/n",
                    "/n",
                    "srv",
                    "/n/get_parameters",
                    "rcl_interfaces/srv/GetParameters",
                ),
                ("/m", "/m", "srv", "/op", "pkg/srv/Op"),
                ("/n", "/n", "cli", "/op", "pkg/srv/Op"),
                (
                    "/m",
                    "/m",
                    "srv",
                    "/go/_action/send_goal",
                    "pkg/action/Move_SendGoal",
                ),
                (
                    "/m",
                    "/m",
                    "srv",
                    "/go/_action/cancel_goal",
                    "action_msgs/srv/CancelGoal",
                ),
                (
                    "/m",
                    "/m",
                    "pub",
                    "/go/_action/feedback",
                    "pkg/action/Move_FeedbackMessage",
                ),
                (
                    "/n",
                    "/n",
                    "cli",
                    "/go/_action/send_goal",
                    "pkg/action/Move_SendGoal",
                ),
                ("/tool", "/tool", "sub", "/a", s),
            ],
            &mut index,
        );
        assert_eq!(
            index.topics.keys().map(String::as_str).collect::<Vec<_>>(),
            ["/a", "/declared", "/tf"],
            "/tf is data, /rosout is not"
        );
        let a = &index.topics["/a"];
        assert!(a.observed);
        assert_eq!(a.msg_type, s, "one untyped end does not lose the type");
        assert_eq!(a.publishers, ["/n/a"]);
        assert_eq!(a.subscribers, ["/m/a", "/x/a"]);
        let declared = &index.topics["/declared"];
        assert!(!declared.observed);
        assert_eq!(
            (declared.publishers.as_slice(), declared.subscribers.len()),
            (["/m/out".to_string()].as_slice(), 0),
            "a contract takes nothing from the run"
        );
        let op = &index.services["/op"];
        assert!(op.observed);
        assert_eq!(
            (
                op.srv_type.as_str(),
                op.servers.as_slice(),
                op.clients.as_slice()
            ),
            (
                "pkg/srv/Op",
                ["/m/op".to_string()].as_slice(),
                ["/n/op".to_string()].as_slice()
            )
        );
        assert_eq!(index.services.len(), 1, "no parameter or action service");
        let go = &index.actions["/go"];
        assert!(go.observed);
        assert_eq!(go.srv_type, "pkg/action/Move");
        assert_eq!((go.servers.len(), go.clients.len()), (1, 1));
        let beyond = note(&index, "observed-beyond-contract");
        assert!(
            beyond.contains("shows 1 endpoint(s)") && beyond.contains("/declared: subscriber /m"),
            "{beyond}"
        );
        let wired = note(&index, "graph-observed");
        assert!(
            wired.starts_with("2 topic(s), 1 service(s) and 1 action(s)"),
            "{wired}"
        );
        assert!(wired.contains("endpoints of 1 node(s)"), "{wired}");
        let untyped = note(&index, "observed-untyped");
        assert!(
            untyped.contains("1 name(s) whose endpoints reported no type")
                && untyped.contains("/untyped"),
            "{untyped}"
        );
    }

    /// An endpoint name a contract uses in a node is not reused, and
    /// endpoints that disagree on a type are reported, not wired.
    #[test]
    fn names_stay_unique_and_disagreement_is_reported() {
        let mut index = ManifestIndex::default();
        index.services.insert(
            "/other".into(),
            ResolvedService {
                observed: false,
                fqn: "/other".into(),
                srv_type: "pkg/srv/Other".into(),
                servers: vec!["/n/a".into()],
                clients: vec![],
                scope_ids: vec![0],
                client_calls: BTreeMap::new(),
            },
        );
        run(
            &[
                ("/n", "/n", "pub", "/a", "std_msgs/msg/String"),
                ("/n", "/n", "pub", "/b", "std_msgs/msg/String"),
                ("/m", "/m", "sub", "/b", "std_msgs/msg/Int32"),
            ],
            &mut index,
        );
        assert_eq!(index.topics["/a"].publishers, ["/n/a_2"]);
        assert!(!index.topics.contains_key("/b"));
        let untyped = note(&index, "observed-untyped");
        assert!(
            untyped.contains("/b (std_msgs/msg/Int32, std_msgs/msg/String)"),
            "{untyped}"
        );
    }

    /// A run with no endpoints file refuses, naming what makes one.
    #[test]
    fn a_run_without_endpoints_is_an_error() {
        let mut index = ManifestIndex::default();
        let dir = tempfile::tempdir().unwrap();
        apply(&dump(), &mut index, dir.path());
        assert_eq!(index.total_errors, 1);
        assert!(
            index.load_diagnostics[0]
                .message
                .contains("--interception on")
        );
    }
}
