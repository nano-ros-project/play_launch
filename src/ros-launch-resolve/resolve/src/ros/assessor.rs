//! `check --explain`'s times under the names a safety assessor asks for
//! (play_launch #717): each hazard's fault detection time interval (FDTI) and
//! fault reaction time interval (FRTI) against its fault-tolerant time
//! interval (FTTI, ISO 26262), each event chain's reaction constraint, and
//! the separation distance an extension checked.
//!
//! Presentation only. Every number is one the budget table, the response-time
//! analysis or an extension's check already holds; nothing is judged here.
//! What it adds is how each number is known ([`Basis`]), and that a number
//! that rests on a missing fact is not printed at all ([`LevelGap`]).

use std::fmt::Write as _;

use serde_json::json;

use super::{
    budget_book,
    extensions::DistanceCheck,
    manifest_loader::{GapPart, LevelBudget, LevelGap, LevelRole, ManifestIndex, TermKey},
    sched_rta::{Responses, RouteVerdict, SilenceRoute, Word},
};

const NS_PER_MS: f64 = 1e6;

/// How a time is known. A sum is known as its weakest term is, so the order
/// is from the strongest to the weakest.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Basis {
    /// ros-contract's checker accepted a certificate for it.
    Certified,
    /// play_launch's own analysis.
    Computed,
    /// Stated, and taken as stated. A monitor that watches it at run time
    /// reports the day it is wrong; it does not make it known before.
    Assumed,
    /// A fact it needs is missing, so there is no number.
    NotBounded,
}

impl Basis {
    pub fn word(self) -> &'static str {
        match self {
            Basis::Certified => "certified",
            Basis::Computed => "computed, no certificate",
            Basis::Assumed => "assumed",
            Basis::NotBounded => "not bounded",
        }
    }
}

/// A time and how it is known. `ms` is `None` exactly where it is not
/// bounded; `why` then names what is missing.
#[derive(Debug, Clone, PartialEq)]
pub struct Figure {
    pub ms: Option<f64>,
    pub basis: Basis,
    pub why: Vec<String>,
}

impl Figure {
    fn known(ms: f64, basis: Basis, why: Vec<String>) -> Self {
        Figure {
            ms: Some(ms),
            basis,
            why,
        }
    }

    fn unbounded(why: Vec<String>) -> Self {
        Figure {
            ms: None,
            basis: Basis::NotBounded,
            why,
        }
    }

    fn json(&self) -> serde_json::Value {
        json!({ "ms": self.ms, "basis": self.basis.word(), "why": self.why })
    }
}

/// One addend of an FRTI.
#[derive(Debug, Clone, PartialEq)]
pub struct Term {
    pub what: String,
    /// `None` where the contract states it in a form with no one value here.
    pub ms: Option<f64>,
    pub basis: Basis,
    pub note: String,
}

/// One level a hazard may fall to.
#[derive(Debug, Clone)]
pub struct LevelTimes {
    pub level: String,
    /// Another level follows it, so it is not where the hazard must end.
    pub transitional: bool,
    pub within_ms: Option<f64>,
    pub fdti: Figure,
    pub frti: Figure,
    pub terms: Vec<Term>,
    pub total: Figure,
    /// What the sum takes as no time, since the contract does not state it.
    pub not_in_sum: Vec<String>,
    /// The one line that covers detection and reaction together, never split.
    pub route: Option<Figure>,
}

#[derive(Debug, Clone)]
pub struct HazardTimes {
    pub scope_id: usize,
    pub hazard: String,
    pub requirement: Option<String>,
    pub integrity: Option<String>,
    pub ftti_ms: Option<f64>,
    /// The extension's check that is the requirement (`deadline_by`).
    pub deadline_by: Option<String>,
    /// Why it has no level at all.
    pub gaps: Vec<String>,
    pub levels: Vec<LevelTimes>,
    /// Each distance, and whether the reaction time it used is a bound.
    pub distances: Vec<(DistanceCheck, bool)>,
}

/// One event chain's `max_latency`: a reaction constraint, from a change of
/// the input to the output that reflects it.
#[derive(Debug, Clone)]
pub struct ChainTimes {
    pub scope_id: usize,
    pub chain: String,
    pub from: Vec<String>,
    pub to: Vec<String>,
    pub max_latency_ms: f64,
    /// `None` where no scheduling platform file says how the nodes run.
    pub reaction: Option<Figure>,
}

/// What the response-time analysis found, kept past its own branch of
/// `check`.
#[derive(Debug, Clone, Default)]
pub struct Analysis {
    pub silences: Vec<SilenceRoute>,
    pub chains: Vec<(usize, String, Figure)>,
}

impl Analysis {
    pub fn of(responses: &Responses) -> Self {
        Analysis {
            silences: responses.silences.clone(),
            chains: responses
                .chains
                .iter()
                .map(|c| {
                    let f = match c.word(&responses.paths) {
                        Word::Certified { assuming } => {
                            let ms = match &c.lean {
                                Some(RouteVerdict::Certified { total, .. }) => {
                                    *total as f64 / NS_PER_MS
                                }
                                _ => c.total_ms,
                            };
                            let why = assuming.iter().map(|a| format!("assuming {a}"));
                            Figure::known(ms, Basis::Certified, why.collect())
                        }
                        Word::Analysed(why) => {
                            Figure::known(c.total_ms, Basis::Computed, vec![why])
                        }
                        Word::Unbounded => Figure::unbounded(c.missing.clone()),
                    };
                    (c.scope_id, c.name.clone(), f)
                })
                .collect(),
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct Times {
    pub hazards: Vec<HazardTimes>,
    pub chains: Vec<ChainTimes>,
}

impl Times {
    pub fn of(index: &ManifestIndex, analysis: Option<&Analysis>) -> Self {
        Times {
            hazards: index
                .hazards
                .iter()
                .map(|h| hazard_times(index, h.scope_id, &h.name, &h.decl, analysis))
                .collect(),
            chains: chain_times(index, analysis),
        }
    }

    pub fn is_empty(&self) -> bool {
        self.hazards.is_empty() && self.chains.is_empty()
    }
}

fn hazard_times(
    index: &ManifestIndex,
    scope_id: usize,
    hazard: &str,
    decl: &ros_launch_manifest_types::HazardDecl,
    analysis: Option<&Analysis>,
) -> HazardTimes {
    use ros_launch_manifest_types::OptBound as _;
    let gaps: Vec<&LevelGap> = index
        .level_gaps
        .iter()
        .filter(|g| g.scope_id == scope_id && g.hazard == hazard)
        .collect();
    let levels: Vec<LevelTimes> = index
        .hazard_levels
        .iter()
        .filter(|(s, h, _)| *s == scope_id && h == hazard)
        .map(|(_, _, level)| {
            let row = index.budgets.iter().find(|b| {
                b.scope_id == scope_id
                    && b.hazard == hazard
                    && &b.rung == level
                    && matches!(b.role, LevelRole::Level | LevelRole::Dwell | LevelRole::Mrc)
            });
            let gaps: Vec<&LevelGap> = gaps
                .iter()
                .copied()
                .filter(|g| g.rung.as_ref().is_none_or(|r| r == level))
                .collect();
            let silence = analysis.and_then(|a| {
                a.silences
                    .iter()
                    .find(|s| s.scope_id == scope_id && s.hazard == hazard && &s.level == level)
            });
            level_times(index, level, row, &gaps, silence)
        })
        .collect();
    // The reaction time a check reads is the last level's.
    let sound = levels
        .last()
        .is_some_and(|l| l.total.basis != Basis::NotBounded);
    HazardTimes {
        scope_id,
        hazard: hazard.to_string(),
        requirement: decl.requirement.as_ref().map(|r| r.id.clone()),
        integrity: decl.integrity.clone(),
        ftti_ms: decl.ftti.ms(),
        deadline_by: decl
            .deadline_by
            .as_ref()
            .map(|c| format!("{}/{}", c.extension, c.check)),
        gaps: if levels.is_empty() {
            gaps.iter()
                .filter(|g| !g.assumed)
                .map(|g| g.why.clone())
                .collect()
        } else {
            Vec::new()
        },
        levels,
        distances: index
            .distance_checks
            .iter()
            .filter(|d| d.scope_id == scope_id && d.hazard == hazard)
            .map(|d| (d.clone(), d.reaction_ms.is_none() || sound))
            .collect(),
    }
}

fn level_times(
    index: &ManifestIndex,
    level: &str,
    row: Option<&LevelBudget>,
    gaps: &[&LevelGap],
    silence: Option<&SilenceRoute>,
) -> LevelTimes {
    let missing = |parts: &[GapPart]| -> Vec<String> {
        gaps.iter()
            .filter(|g| !g.assumed && parts.contains(&g.part))
            .map(|g| g.why.clone())
            .collect()
    };
    let (no_fdti, no_frti) = (
        missing(&[GapPart::Detection]),
        missing(&[GapPart::Reaction, GapPart::Settle]),
    );
    let fdti = match row.and_then(|r| r.fdti_ms) {
        // Every detection rests on a stated figure: the timeout of the
        // subscriber that notices, or what the reporting path may take.
        Some(ms) if no_fdti.is_empty() => {
            let r = row.expect("it has a detection");
            let mut why = vec![r.fdti_why.clone()];
            why.extend(
                r.terms[..r.fdti_terms]
                    .iter()
                    .map(|k| stated_term(index, k))
                    .map(|t| format!("{}: {}", t.what, t.note)),
            );
            Figure::known(ms, Basis::Assumed, why)
        }
        _ if no_fdti.is_empty() => Figure::unbounded(vec!["nothing states its detection".into()]),
        _ => Figure::unbounded(no_fdti),
    };
    let terms = row.map(|r| reaction_terms(index, r)).unwrap_or_default();
    let frti = match row.and_then(|r| Some((r, r.route_ms?))) {
        Some((r, route)) if no_frti.is_empty() => Figure::known(
            r.windows_ms + route + r.settle_ms.unwrap_or(0.0),
            weakest(&terms),
            Vec::new(),
        ),
        // A level with no row lacks its detection or its limit, which has
        // been said already.
        _ if no_frti.is_empty() => {
            Figure::unbounded(vec!["its time is not computed without a detection".into()])
        }
        _ => Figure::unbounded(no_frti),
    };
    let total = match (fdti.ms, frti.ms) {
        (Some(d), Some(r)) => Figure::known(d + r, fdti.basis.max(frti.basis), Vec::new()),
        _ => Figure::unbounded(
            [&fdti, &frti]
                .iter()
                .filter(|f| f.ms.is_none())
                .flat_map(|f| f.why.iter().cloned())
                .collect(),
        ),
    };
    LevelTimes {
        level: level.to_string(),
        transitional: row.is_some_and(|r| r.role == LevelRole::Dwell),
        within_ms: row.and_then(|r| r.within_ms),
        terms: if frti.ms.is_some() { terms } else { Vec::new() },
        fdti,
        frti,
        total,
        not_in_sum: gaps
            .iter()
            .filter(|g| g.assumed)
            .map(|g| g.why.clone())
            .collect(),
        route: silence.map(route_figure),
    }
}

fn weakest(terms: &[Term]) -> Basis {
    terms
        .iter()
        .map(|t| t.basis)
        .max()
        .unwrap_or(Basis::Computed)
}

/// A budget a contract states, its value, and what watches it.
fn stated_term(index: &ManifestIndex, key: &TermKey) -> Term {
    let stated = index
        .stated
        .iter()
        .find(|s| s.scope_id == key.0 && s.key == key.1);
    let watched: Vec<&str> = stated
        .iter()
        .flat_map(|s| &s.checked_by)
        .filter(|c| c.starts_with("runtime monitor") || c.starts_with("the node itself"))
        .map(String::as_str)
        .collect();
    let source = budget_book::source_label(
        stated
            .and_then(|s| s.source.as_ref())
            .or_else(|| budget_book::source_of(index, key)),
    );
    Term {
        what: key.1.clone(),
        ms: stated.map(|s| s.ms),
        basis: Basis::Assumed,
        note: format!(
            "source {source}; {}",
            if watched.is_empty() {
                "nothing watches it at run time".to_string()
            } else {
                format!("watched by {}", watched.join(", "))
            }
        ),
    }
}

/// The addends of dwells + route + settle, which the row holds as three
/// numbers and the keys inside them.
fn reaction_terms(index: &ManifestIndex, row: &LevelBudget) -> Vec<Term> {
    let is_settle = |k: &&TermKey| k.1.contains(".safe_state.settle");
    let keys = &row.terms[row.fdti_terms..];
    let mut out: Vec<Term> = keys
        .iter()
        .filter(|k| !is_settle(k))
        .map(|k| stated_term(index, k))
        .collect();
    // A dwelling level's own dwell is charged to the levels below it only.
    if row.role == LevelRole::Dwell {
        let own = format!("modes.{}.dwell", row.rung);
        out.retain(|t| t.what != own);
    }
    out.extend(row.route_waits.iter().map(|(path, ms)| Term {
        what: format!("the wait for the next release of {path}"),
        ms: Some(*ms),
        basis: Basis::Computed,
        note: "one period at its rate".into(),
    }));
    let listed: f64 = out.iter().filter_map(|t| t.ms).sum();
    let rest = row.windows_ms + row.route_ms.unwrap_or(0.0) - listed;
    if rest.abs() > 0.005 {
        out.push(Term {
            what: "the rest: waiting for an answer to a call, and waits on the levels passed"
                .into(),
            ms: Some(rest),
            // A call's timeout is stated.
            basis: Basis::Assumed,
            note: "in DWELLS and ROUTE of the table above".into(),
        });
    }
    if let Some(ms) = row.settle_ms {
        let notes: Vec<String> = keys
            .iter()
            .rev()
            .take_while(is_settle)
            .map(|k| stated_term(index, k).note)
            .collect();
        let (basis, how) = match &row.settle_derivation {
            Some(d) => (Basis::Computed, budget_book::derived_label(d)),
            None if row.settle_how == "derived" => (Basis::Computed, "derived".to_string()),
            None => (Basis::Assumed, notes.join("; ")),
        };
        out.push(Term {
            what: "the settle: from the command to the safe state".into(),
            ms: Some(ms),
            basis,
            note: how,
        });
    }
    out
}

fn route_figure(s: &SilenceRoute) -> Figure {
    let none = |why: String| Figure {
        ms: None,
        basis: Basis::Computed,
        why: vec![why],
    };
    if let Err(why) = &s.start {
        return none(why.clone());
    }
    match &s.lean {
        Some(RouteVerdict::Certified {
            total,
            proved: true,
            ..
        }) => Figure::known(
            *total as f64 / NS_PER_MS,
            Basis::Certified,
            vec!["under the assumptions printed with its route above".into()],
        ),
        Some(RouteVerdict::Certified { .. }) => none(
            "the checker accepted the route, but not every response time on it is proved".into(),
        ),
        Some(RouteVerdict::Exceeds { total }) => none(format!(
            "its route takes {:.2} ms, more than the hazard leaves it",
            *total as f64 / NS_PER_MS
        )),
        Some(
            RouteVerdict::NotWritten(why)
            | RouteVerdict::AtSilence(why)
            | RouteVerdict::Unknown(why),
        ) => none(why.clone()),
        None => none("its route was not checked".into()),
    }
}

fn chain_times(index: &ManifestIndex, analysis: Option<&Analysis>) -> Vec<ChainTimes> {
    use ros_launch_manifest_types::OptBound as _;
    index
        .scope_paths
        .iter()
        .filter_map(|p| {
            let max_latency_ms = p.path.max_latency.ms()?;
            let key = (p.scope_id, p.path_name.clone());
            let found = analysis.and_then(|a| {
                a.chains
                    .iter()
                    .find(|(s, n, _)| *s == p.scope_id && n == &p.path_name)
                    .map(|(_, _, f)| f.clone())
            });
            let reaction = match found {
                Some(f) => Some(f),
                None if index.unrouted_chains.contains(&key) => Some(Figure::unbounded(vec![
                    "the contracts give no route from its input to its output".into(),
                ])),
                None if analysis.is_some() => Some(Figure::unbounded(vec![
                    "the response-time analysis has no route for it".into(),
                ])),
                None => None,
            };
            Some(ChainTimes {
                scope_id: p.scope_id,
                chain: p.path_name.clone(),
                from: p.input_topics.clone(),
                to: p.output_topics.clone(),
                max_latency_ms,
                reaction,
            })
        })
        .collect()
}

fn against(ms: f64, limit: f64, name: &str) -> String {
    if ms > limit {
        format!("over {name} by {:.2} ms", ms - limit)
    } else {
        format!("inside {name} by {:.2} ms", limit - ms)
    }
}

fn length(m: f64) -> String {
    if m.abs() < 10.0 {
        format!("{:.2} mm", m * 1000.0)
    } else {
        format!("{m:.2} m")
    }
}

impl Times {
    /// The block `check --explain` prints; empty where nothing is stated.
    pub fn render(&self) -> String {
        if self.is_empty() {
            return String::new();
        }
        let mut out = String::from("\n-- Times by the standards' names (--explain) --\n");
        out.push_str(
            "  Each time says how it is known. Certified: ros-contract's checker accepted a\n  \
             certificate. Computed, no certificate: play_launch's own analysis. Assumed: stated,\n  \
             and taken as stated; a monitor reports the day it is wrong. Not bounded: a fact is\n  \
             missing, so there is no number. A sum is known as its weakest term is.\n",
        );
        for h in &self.hazards {
            render_hazard(&mut out, h);
        }
        for c in &self.chains {
            render_chain(&mut out, c);
        }
        out
    }

    /// The `times` list of `--format json`; an array of its own in version 1.
    pub fn json(&self) -> Vec<serde_json::Value> {
        let mut out = Vec::new();
        for h in &self.hazards {
            let levels: Vec<serde_json::Value> = h
                .levels
                .iter()
                .map(|l| {
                    json!({
                        "level": l.level,
                        "transitional": l.transitional,
                        "within_ms": l.within_ms,
                        "fdti": l.fdti.json(),
                        "frti": l.frti.json(),
                        "frti_terms": l.terms.iter().map(|t| json!({
                            "what": t.what,
                            "ms": t.ms,
                            "basis": t.basis.word(),
                            "note": t.note,
                        })).collect::<Vec<_>>(),
                        "fdti_plus_frti": l.total.json(),
                        "taken_as_no_time": l.not_in_sum,
                        "silence_to_command": l.route.as_ref().map(|r| match r.basis {
                            Basis::Certified => r.json(),
                            _ => json!({ "ms": null, "basis": "no certificate", "why": r.why }),
                        }),
                    })
                })
                .collect();
            let distances: Vec<serde_json::Value> = h
                .distances
                .iter()
                .map(|(d, sound)| {
                    json!({
                        "check": format!("{}/{}", d.extension, d.check),
                        "left_m": d.lhs_m,
                        "op": d.op,
                        "right_m": d.rhs_m,
                        "holds": d.pass,
                        "reaction_ms": d.reaction_ms.filter(|_| *sound),
                        "reaction_bounded": sound,
                    })
                })
                .collect();
            out.push(json!({
                "file": "<times>",
                "kind": "hazard",
                "scope": h.scope_id,
                "hazard": h.hazard,
                "requirement": h.requirement,
                "integrity": h.integrity,
                "ftti_ms": h.ftti_ms,
                "deadline_by": h.deadline_by,
                "not_bounded": h.gaps,
                "levels": levels,
                "distances": distances,
            }));
        }
        for c in &self.chains {
            out.push(json!({
                "file": "<times>",
                "kind": "reaction",
                "scope": c.scope_id,
                "chain": c.chain,
                "from": c.from,
                "to": c.to,
                "max_latency_ms": c.max_latency_ms,
                "reaction": c.reaction.as_ref().map(Figure::json),
            }));
        }
        out
    }
}

fn line(out: &mut String, name: &str, f: &Figure, more: &str) {
    match f.ms {
        Some(ms) => writeln!(
            out,
            "      {name:<12} {ms:>9.2} ms  {}{more}",
            f.basis.word()
        ),
        None if f.why.is_empty() => writeln!(out, "      {name:<12} {:>12}", f.basis.word()),
        None => writeln!(
            out,
            "      {name:<12} {:>12}: {}",
            f.basis.word(),
            f.why.join("; ")
        ),
    }
    .expect("a String takes any write");
}

fn render_hazard(out: &mut String, h: &HazardTimes) {
    let mut put = |s: String| {
        out.push_str(&s);
        out.push('\n');
    };
    let about: Vec<String> = h
        .requirement
        .iter()
        .map(|r| format!("requirement {r}"))
        .chain(h.integrity.clone())
        .collect();
    put(format!(
        "  hazard '{}'{}",
        h.hazard,
        if about.is_empty() {
            String::new()
        } else {
            format!(" ({})", about.join(", "))
        }
    ));
    put(match (h.ftti_ms, &h.deadline_by) {
        (Some(ms), None) => format!("    FTTI {ms:.2} ms, required"),
        (Some(ms), Some(c)) => format!("    FTTI {ms:.2} ms, required; and the check {c}"),
        (None, Some(c)) => format!("    FTTI not stated; the check {c} is its requirement"),
        (None, None) => "    FTTI not stated".into(),
    });
    if h.levels.is_empty() {
        put(format!(
            "    FDTI + FRTI not bounded: {}",
            if h.gaps.is_empty() {
                "it reaches no level".to_string()
            } else {
                h.gaps.join("; ")
            }
        ));
    }
    for l in &h.levels {
        out.push_str(&format!(
            "    level '{}'{}\n",
            l.level,
            if l.transitional {
                " (passed on the way to the next)"
            } else {
                ""
            }
        ));
        line(
            out,
            "FDTI",
            &l.fdti,
            &format!(": {}", l.fdti.why.join("; ")),
        );
        line(out, "FRTI", &l.frti, ", the sum of:");
        for t in &l.terms {
            let ms =
                t.ms.map_or("stated".to_string(), |ms| format!("{ms:.2} ms"));
            out.push_str(&format!(
                "        {ms:>12}  {}: {} ({})\n",
                t.what,
                t.basis.word(),
                t.note
            ));
        }
        let mut more = Vec::new();
        if let Some(ms) = l.total.ms {
            if let Some(ftti) = h.ftti_ms.filter(|_| !l.transitional) {
                more.push(against(ms, ftti, "the FTTI"));
            }
            if let Some(w) = l.within_ms {
                more.push(against(ms, w, "the level's own limit"));
            }
        }
        let more = match more.as_slice() {
            [] => String::new(),
            m => format!("; {}", m.join("; ")),
        };
        // What is missing was named on the lines above.
        let total = Figure {
            why: Vec::new(),
            ..l.total.clone()
        };
        line(out, "FDTI + FRTI", &total, &more);
        if !l.not_in_sum.is_empty() && l.total.ms.is_some() {
            out.push_str(&format!(
                "      taken as no time, since no contract states it: {}\n",
                l.not_in_sum.join("; ")
            ));
        }
        match &l.route {
            Some(r) if r.basis == Basis::Certified => out.push_str(&format!(
                "      last message to command, detection and reaction together: {:.2} ms, \
                 certified {}; the settle comes after it\n",
                r.ms.unwrap_or_default(),
                r.why.join("; ")
            )),
            Some(r) => out.push_str(&format!(
                "      last message to command: no certificate ({})\n",
                r.why.join("; ")
            )),
            None => {}
        }
    }
    for (d, sound) in &h.distances {
        let time = match d.reaction_ms {
            Some(ms) if *sound => format!(", with a reaction time of {ms:.2} ms"),
            Some(_) => ", but the reaction time it used is not bounded, so neither is this".into(),
            None => String::new(),
        };
        out.push_str(&format!(
            "    separation distance ({}/{}): {} {} {} {}{time}\n",
            d.extension,
            d.check,
            length(d.lhs_m),
            d.op,
            length(d.rhs_m),
            if d.pass { "holds" } else { "does NOT hold" },
        ));
    }
}

fn render_chain(out: &mut String, c: &ChainTimes) {
    out.push_str(&format!(
        "  event chain '{}': Reaction, from a change on {} to the output on {} that reflects it\n",
        c.chain,
        c.from.join(", "),
        c.to.join(", ")
    ));
    out.push_str(&format!(
        "      {:<12} {:>9.2} ms  required (max_latency)\n",
        "limit", c.max_latency_ms
    ));
    match &c.reaction {
        Some(f) => {
            let more = f.ms.map_or(String::new(), |ms| {
                let why = if f.why.is_empty() {
                    String::new()
                } else {
                    format!(" ({})", f.why.join("; "))
                };
                format!("; {}{why}", against(ms, c.max_latency_ms, "the limit"))
            });
            line(out, "Reaction", f, &more);
        }
        None => out.push_str(
            "      Reaction     not computed: no scheduling platform file says how the nodes run\n",
        ),
    }
}

#[cfg(test)]
mod tests {
    use ros_launch_manifest_check::Severity;

    use super::*;
    use crate::ros::{
        launch_dump::LaunchDump, manifest_loader, sched_loader, sched_rta::SilenceStart,
    };

    /// `name`'s fixture, each `(from, to)` applied once to its contract.
    fn index(name: &str, edits: &[(&str, &str)]) -> ManifestIndex {
        let at = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .ancestors()
            .nth(3)
            .expect("the repository root")
            .join("tests/fixtures")
            .join(name)
            .join("launch");
        let dir = tempfile::tempdir().unwrap();
        let to = dir.path();
        for file in ["bringup.launch.xml", "bringup.system.posix.yaml"] {
            if at.join(file).exists() {
                std::fs::copy(at.join(file), to.join(file)).unwrap();
            }
        }
        if let Ok(files) = std::fs::read_dir(at.join("rlm")) {
            std::fs::create_dir(to.join("rlm")).unwrap();
            for f in files.map(Result::unwrap) {
                std::fs::copy(f.path(), to.join("rlm").join(f.file_name())).unwrap();
            }
        }
        let mut contract = std::fs::read_to_string(at.join("bringup.contract.yaml")).unwrap();
        for (from, to) in edits {
            assert_eq!(contract.matches(from).count(), 1, "{from}");
            contract = contract.replace(from, to);
        }
        std::fs::write(to.join("bringup.contract.yaml"), contract).unwrap();
        let record =
            crate::verbs::parse_launch_file(&to.join("bringup.launch.xml"), Default::default())
                .unwrap();
        let dump: LaunchDump =
            serde_json::from_str(&serde_json::to_string(&record).unwrap()).unwrap();
        let plan = Some(to.join("bringup.system.posix.yaml")).filter(|p| p.exists());
        let plan = plan.as_deref();
        let index = manifest_loader::load_manifests(
            &dump,
            &manifest_loader::ContractSources {
                target: sched_loader::platform_target(&dump, plan, &[], false, "posix"),
                provider: true,
                realization: sched_loader::platform_realization(&dump, plan, &[], false, "posix"),
                supervision: sched_loader::platform_supervision(&dump, plan, &[], false, "posix"),
                ..Default::default()
            },
        )
        .unwrap();
        let refused = &index.load_diagnostics;
        assert!(refused.is_empty(), "{refused:?}");
        index
    }

    fn level<'a>(times: &'a Times, level: &str) -> &'a LevelTimes {
        let mut levels = times.hazards.iter().flat_map(|h| &h.levels);
        levels.find(|l| l.level == level).expect(level)
    }

    #[test]
    fn a_hazards_times_are_the_budget_rows() {
        let index = index("contract_fault", &[]);
        let times = Times::of(&index, None);
        let l = level(&times, "safety.stop");
        let [row] = index.budgets.as_slice() else {
            panic!("{:?}", index.budgets)
        };
        assert_eq!((l.fdti.ms, l.frti.ms), (Some(100.0), Some(207.0)));
        assert_eq!(l.total.ms, row.total_ms);
        assert_eq!(l.terms.iter().filter_map(|t| t.ms).sum::<f64>(), 207.0);
        assert_eq!(l.total.basis, Basis::Assumed);
        let said = times.render();
        for s in [
            "FTTI 500.00 ms, required",
            "FDTI + FRTI     307.00 ms  assumed; inside the FTTI by 193.00 ms",
            "taken as no time, since no contract states it: the delivery from \
             /safety/obstacle_detector to /safety/brake_controller",
        ] {
            assert!(said.contains(s), "{s}\n{said}");
        }
    }

    /// A fact the contract does not state gives no number, and is named: here,
    /// in the budget row, and by the rule, which never passes such a level
    /// (#731). With every fact stated, the rule passes as before.
    #[test]
    fn a_missing_fact_gives_no_number_and_is_named() {
        let latency = (
            "        max_latency: 5ms\n        safe_state",
            "        safe_state",
        );
        let settle = (", settle: 200ms }", " }");
        let detector = (
            "        fault_reaction:\n          on: [omission]\n          reaction: declare_lost\n          \
             within: 10ms\n",
            "",
        );
        let verdicts = |index: &ManifestIndex| -> Vec<(Severity, String)> {
            index
                .merge_diagnostics
                .iter()
                .filter(|d| d.rule_id == "fault-reaction-time")
                .map(|d| (d.severity, d.message.clone()))
                .collect()
        };
        let full = index("contract_fault", &[]);
        assert!(full.budgets.iter().all(|b| b.total_ms == b.least_ms));
        let said = verdicts(&full);
        assert_eq!(said.len(), 1, "{said:?}");
        assert!(
            said[0].0 == Severity::Info && said[0].1.contains("fits"),
            "{said:?}"
        );
        for (edit, named, stated_ms) in [
            (
                latency,
                "/safety/brake_controller/emergency_stop states no max_latency",
                Some(302.0),
            ),
            (
                settle,
                "no path that reaches /safety/brake_cmd states a settle time",
                Some(107.0),
            ),
            (detector, "/safety/scan", None),
        ] {
            let index = index("contract_fault", &[edit]);
            let [row] = &index.budgets[..] else {
                panic!("{:?}", index.budgets)
            };
            assert_eq!((row.total_ms, row.least_ms), (None, stated_ms), "{named}");
            assert!(row.unstated.iter().any(|w| w.contains(named)), "{row:?}");
            let said = verdicts(&index);
            assert!(said.iter().all(|(s, _)| *s != Severity::Info), "{said:?}");
            // A missing detection is `hazard-unguarded`'s to report.
            assert_eq!(said.len(), usize::from(stated_ms.is_some()), "{said:?}");
            assert!(said.iter().all(|(_, m)| m.contains(named)), "{said:?}");
            let times = Times::of(&index, None);
            let l = level(&times, "safety.stop");
            assert_eq!(
                (l.total.ms, l.total.basis),
                (None, Basis::NotBounded),
                "{named}"
            );
            assert!(l.total.why.iter().any(|w| w.contains(named)), "{l:?}");
            let said = times.render();
            assert!(said.contains(named), "{said}");
            assert!(!said.contains("inside the FTTI"), "{said}");
        }
    }

    /// The same for an extension's check that reads the reaction time and for
    /// a level's own deadline (#731): each passes with the fact stated, and
    /// without it is a warning that names it.
    #[test]
    fn a_missing_fact_reaches_every_verdict_on_the_total() {
        let of = |index: &ManifestIndex, rule: &str| -> Vec<(Severity, String)> {
            index
                .merge_diagnostics
                .iter()
                .filter(|d| d.rule_id == rule)
                .map(|d| (d.severity, d.message.clone()))
                .collect()
        };
        for (fixture, rule, edit, passes, named) in [
            (
                "contract_ext_machinery",
                "extension-check",
                (
                    "        max_latency: 5ms\n        safe_state",
                    "        safe_state",
                ),
                Some("safety_distance PASS"),
                "/safety/brake_controller/emergency_stop states no max_latency",
            ),
            (
                "contract_ladder",
                "level-within",
                (
                    "estop_operate]\n        max_latency: 110ms",
                    "estop_operate]",
                ),
                None,
                "/handler/call_mrm states no max_latency",
            ),
        ] {
            let said = of(&index(fixture, &[]), rule);
            match passes {
                Some(pass) => assert!(
                    said.len() == 1 && said[0].0 == Severity::Info && said[0].1.contains(pass),
                    "{said:?}"
                ),
                None => assert!(said.is_empty(), "{said:?}"),
            }
            let said = of(&index(fixture, &[edit]), rule);
            assert!(
                said.len() == 1
                    && said[0].0 == Severity::Warning
                    && said[0].1.contains(named)
                    && said[0].1.to_lowercase().contains("not verified"),
                "{said:?}"
            );
        }
    }

    /// A budget's overrun case lacks what comes before the overrun and what its
    /// own reaction lacks, and not what the level would have done after it
    /// (#731). It fits once those are stated.
    #[test]
    fn an_overrun_lacks_only_what_it_goes_through() {
        let said = |edits: &[(&str, &str)], term: &str| -> Vec<(Severity, String)> {
            index("contract_supervised", edits)
                .merge_diagnostics
                .iter()
                .filter(|d| {
                    d.rule_id == "supervised-fit"
                        && d.message.contains("'comfortable'")
                        && d.message.contains(term)
                })
                .map(|d| (d.severity, d.message.clone()))
                .collect()
        };
        let operate = "/comfort_op/operate states no max_latency";
        // `call_mrm` overruns before the operator is asked, and its reaction
        // goes through the emergency stop's operator instead.
        let first = said(&[], "`nodes.handler.paths.call_mrm.max_latency`");
        assert_eq!(first.len(), 1, "{first:?}");
        assert_eq!(first[0].0, Severity::Warning);
        for named in [
            "/estop_op/on_timer states no max_latency",
            "the call /handler/estop_operate -> /estop/operate has no `timeout:`",
        ] {
            assert!(first[0].1.contains(named), "{first:?}");
        }
        assert!(!first[0].1.contains(operate), "{first:?}");
        // `follow` runs after it.
        let follow = "`nodes.planner.paths.follow.max_latency`";
        let after = said(&[], follow);
        assert!(
            after.len() == 1 && after[0].0 == Severity::Warning && after[0].1.contains(operate),
            "{after:?}"
        );
        let stated = [
            (
                "        output: [velocity_limit]\n        safe_state:",
                "        output: [velocity_limit]\n        max_latency: 10ms\n        safe_state:",
            ),
            (
                "{ max: 4ms, n: 20 } } } } }\n",
                "{ max: 4ms, n: 20 } } } } }\n        safe_state: { emits: cmd, settle: 200ms }\n",
            ),
        ];
        let fits = said(&stated, follow);
        assert!(
            fits.len() == 1 && fits[0].0 == Severity::Info && fits[0].1.contains(" fits "),
            "{fits:?}"
        );
    }

    /// The stated terms alone past the interval are a miss whatever the
    /// missing one is, so that stays an error (#731).
    #[test]
    fn a_missing_fact_does_not_hide_a_miss() {
        let index = index(
            "contract_fault",
            &[
                (
                    "        max_latency: 5ms\n        safe_state",
                    "        safe_state",
                ),
                ("ftti: 500ms", "ftti: 300ms"),
            ],
        );
        assert!(
            index.merge_diagnostics.iter().any(|d| {
                d.rule_id == "fault-reaction-time"
                    && d.severity == Severity::Error
                    && d.message.contains("302.00ms exceeds")
            }),
            "{:?}",
            index.merge_diagnostics
        );
    }

    /// A certified route covers detection and reaction together and ends at
    /// the command: the sum, which adds a stated settle, stays assumed.
    #[test]
    fn a_certified_route_does_not_certify_the_sum() {
        let index = index("contract_fault", &[]);
        let with = |lean| {
            Times::of(
                &index,
                Some(&Analysis {
                    silences: vec![SilenceRoute {
                        scope_id: index.hazards[0].scope_id,
                        hazard: "drive_blind".into(),
                        level: "safety.stop".into(),
                        chain: None,
                        start: Ok(SilenceStart {
                            topic: "/safety/scan".into(),
                            recorder: "/safety/obstacle_detector/scan".into(),
                            watchdog: Default::default(),
                            timeout_ms: 100.0,
                            granularity_ms: 0.0,
                            bound_ms: 300.0,
                        }),
                        terms: Vec::new(),
                        lean: Some(lean),
                    }],
                    chains: Vec::new(),
                }),
            )
        };
        let certified = |proved| RouteVerdict::Certified {
            total: 107_250_000,
            proved,
            entry: None,
            lossless: Vec::new(),
            legs: Vec::new(),
            clocks: Vec::new(),
            curves: Vec::new(),
            queues: Vec::new(),
        };
        let times = with(certified(true));
        let l = level(&times, "safety.stop");
        assert_eq!(l.total.basis, Basis::Assumed);
        assert_eq!(
            (l.fdti.basis, l.frti.basis),
            (Basis::Assumed, Basis::Assumed)
        );
        let said = times.render();
        assert!(said.contains("together: 107.25 ms, certified"), "{said}");
        assert!(
            said.contains("FDTI + FRTI     307.00 ms  assumed"),
            "{said}"
        );
        // Not proved, or over: no number and not the word.
        for lean in [
            certified(false),
            RouteVerdict::Exceeds { total: 400_000_000 },
            RouteVerdict::Unknown("no answer".into()),
        ] {
            let said = with(lean).render();
            assert!(
                said.contains("last message to command: no certificate"),
                "{said}"
            );
            assert!(!said.contains(" ms, certified"), "{said}");
        }
    }

    /// A distance is printed where an extension checked one, and where the
    /// reaction time it used is no bound, neither is it.
    #[test]
    fn a_distance_needs_its_reaction_time() {
        let said = |name, edits: &[(&str, &str)]| Times::of(&index(name, edits), None).render();
        assert!(!said("contract_fault", &[]).contains("separation distance"));
        let sized = said("contract_protective_stop_sized", &[]);
        assert!(
            sized.contains("840.33 mm <= 900.00 mm holds, with a reaction time of 407.00 ms"),
            "{sized}"
        );
        let unstated = said(
            "contract_protective_stop_sized",
            &[(
                "        max_latency: 2ms\n        safe_state",
                "        safe_state",
            )],
        );
        assert!(
            unstated.contains("is not bounded, so neither is this"),
            "{unstated}"
        );
        assert!(!unstated.contains("with a reaction time of"), "{unstated}");
    }

    /// With no platform file nothing says how the nodes run, which is not
    /// "no bound".
    #[test]
    fn a_chain_without_a_plan_is_not_computed() {
        let index = index("contract_fault", &[]);
        let said = Times::of(&index, None).render();
        assert!(
            said.contains("Reaction     not computed: no scheduling"),
            "{said}"
        );
        let said = Times::of(&index, Some(&Analysis::default())).render();
        assert!(said.contains("Reaction      not bounded"), "{said}");
    }

    #[test]
    fn a_sum_is_known_as_its_weakest_term_is() {
        let term = |basis| Term {
            what: String::new(),
            ms: Some(1.0),
            basis,
            note: String::new(),
        };
        assert_eq!(
            weakest(&[term(Basis::Assumed), term(Basis::Computed)]),
            Basis::Assumed
        );
        assert_eq!(
            weakest(&[term(Basis::Computed), term(Basis::Certified)]),
            Basis::Computed
        );
    }
}
