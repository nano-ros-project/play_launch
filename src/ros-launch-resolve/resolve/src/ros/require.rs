//! `check --require certified [--for <selector>]` (#372): a bound that must
//! read Certified (nano-ros RFC-0154 D8a) and does not is an error, and so is
//! a plan no checker judged.

use std::collections::{BTreeMap, BTreeSet};

use ros_launch_manifest_check::{Diagnostic, Severity};
use ros_launch_manifest_sched::Criticality;

use super::{
    manifest_loader::{ManifestIndex, resolve_node_fqn},
    sched_rta::{CheckerRun, Responses, Word},
};

/// Which bounds `--require` holds.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Selector {
    /// Every real-time path.
    All,
    /// The nodes a hazard reaches.
    Hazard(String),
    /// The nodes of this criticality or above.
    Criticality(Criticality),
}

impl Selector {
    /// `--for`'s value: `hazard:<name>` or `criticality:<low|medium|high>`.
    pub fn parse(raw: Option<&str>) -> Result<Selector, String> {
        let Some(raw) = raw else {
            return Ok(Selector::All);
        };
        match raw.split_once(':') {
            Some(("hazard", h)) if !h.is_empty() => Ok(Selector::Hazard(h.to_string())),
            Some(("criticality", c)) => match c.to_ascii_lowercase().as_str() {
                "low" => Ok(Selector::Criticality(Criticality::Low)),
                "medium" => Ok(Selector::Criticality(Criticality::Medium)),
                "high" => Ok(Selector::Criticality(Criticality::High)),
                _ => Err(format!("--for {raw}: a criticality is low, medium or high")),
            },
            _ => Err(format!(
                "--for {raw}: name `hazard:<name>` or `criticality:<low|medium|high>`"
            )),
        }
    }

    fn words(&self) -> String {
        match self {
            Selector::All => "every real-time path".into(),
            Selector::Hazard(h) => format!("the nodes hazard '{h}' reaches"),
            Selector::Criticality(c) => {
                format!("the nodes of criticality {} or above", lower(*c))
            }
        }
    }
}

fn lower(c: Criticality) -> String {
    format!("{c:?}").to_lowercase()
}

/// Each node's effective criticality and where it comes from: the hazards'
/// derivation first, the authored label only where no hazard reaches the
/// node (the rule `Contracts.node_criticality` follows).
pub fn criticality(index: &ManifestIndex) -> BTreeMap<String, (Criticality, String)> {
    let mut out = BTreeMap::new();
    for m in index.manifests.values() {
        for (name, node) in &m.manifest.nodes {
            let Some(label) = node.criticality.as_deref() else {
                continue;
            };
            let Some(c) = super::sched_derive::parse_criticality_label(label) else {
                continue;
            };
            let fqn = resolve_node_fqn(index, m.scope_id, &m.ns, name);
            out.insert(fqn, (c, "its label".to_string()));
        }
    }
    for (node, d) in &index.derived_criticality {
        match d.bucket() {
            Some(c) => {
                out.insert(
                    node.clone(),
                    (
                        c,
                        format!("derived from hazard '{}' ({})", d.hazard, d.level),
                    ),
                );
            }
            None => {
                out.remove(node);
            }
        }
    }
    out
}

/// The errors `--require certified --for <selector>` finds in `responses`:
/// each selected bound that does not read Certified, and a plan no checker
/// judged. `Err` where the selector names a hazard that reaches no node.
pub fn require_certified(
    responses: &Responses,
    index: &ManifestIndex,
    selector: &Selector,
) -> Result<Vec<Diagnostic>, String> {
    let crit = criticality(index);
    let selected: Option<BTreeSet<String>> = match selector {
        Selector::All => None,
        Selector::Hazard(h) => Some(index.hazard_reach.get(h).cloned().ok_or_else(|| {
            let known: Vec<&str> = index.hazard_reach.keys().map(String::as_str).collect();
            format!(
                "--for hazard:{h}: no hazard of that name reaches a node (hazards with an \
                 integrity level: {})",
                if known.is_empty() {
                    "none".to_string()
                } else {
                    known.join(", ")
                }
            )
        })?),
        Selector::Criticality(level) => Some(
            crit.iter()
                .filter(|(_, (c, _))| c >= level)
                .map(|(n, _)| n.clone())
                .collect(),
        ),
    };
    let why_selected = |node: &str| -> String {
        match (selector, crit.get(node)) {
            (Selector::Criticality(_), Some((c, from))) => {
                format!("; criticality {} ({from})", lower(*c))
            }
            (Selector::Hazard(h), _) => format!("; hazard '{h}' reaches it"),
            _ => String::new(),
        }
    };
    let mut out = Vec::new();
    match &responses.checker {
        Some(CheckerRun::Ran(_)) => {}
        other => out.push(Diagnostic {
            rule_id: "require-no-checker".into(),
            severity: Severity::Error,
            message: format!(
                "--require certified: {}",
                other
                    .as_ref()
                    .map_or("no checker was asked".to_string(), CheckerRun::line)
            ),
            path: "sched".into(),
            span: None,
        }),
    }
    for p in &responses.paths {
        if selected.as_ref().is_some_and(|s| !s.contains(&p.node)) {
            continue;
        }
        // A bound from a cluster carries no word of its own yet: never
        // passed by its absence (#648).
        if p.callbacks
            .iter()
            .any(|c| responses.cluster_callbacks.contains(c))
        {
            out.push(Diagnostic {
                rule_id: "bound-not-certified".into(),
                severity: Severity::Error,
                message: format!(
                    "{}/{} is bounded through a format 12 cluster, and cluster verdicts carry no \
                     word yet (#648), so --require certified holds {} to Certified and it is not{}",
                    p.node,
                    p.path,
                    selector.words(),
                    why_selected(&p.node)
                ),
                path: format!("nodes.{}.paths.{}", p.node, p.path),
                span: None,
            });
            continue;
        }
        let word = p.word();
        if word.is_certified() {
            continue;
        }
        let because = match &word {
            Word::Analysed(why) => format!(": {why}"),
            _ => String::new(),
        };
        out.push(Diagnostic {
            rule_id: "bound-not-certified".into(),
            severity: Severity::Error,
            message: format!(
                "{}/{} reads {}{because}, and --require certified holds {} to Certified{}",
                p.node,
                p.path,
                word.headline(),
                selector.words(),
                why_selected(&p.node)
            ),
            path: format!("nodes.{}.paths.{}", p.node, p.path),
            span: None,
        });
    }
    Ok(out)
}
