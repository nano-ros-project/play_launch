//! A hazard's reaction to a silence, as a ros-contract format 20 route (#616):
//! the route starts at the watchdog that notices that a topic stopped, and
//! its bound counts from the topic's last publication.
//!
//! Everything in the certificate is in one host's clock: the costs, the
//! periods, the links and the watchdog's own timeout. So the watchdog's clock
//! is written with no drift against the case's and with its granularity as the
//! target states it. How fast the host's clock runs against real time is a
//! premise of its own (`premises.rs`, #680, #707).

use super::*;
use ros_launch_manifest_types::{DetectMechanism, FaultKind};

/// Where a silence's route starts.
#[derive(Debug, Clone, PartialEq)]
pub struct SilenceStart {
    /// The topic that falls silent.
    pub topic: String,
    /// The callback that records each arrival; its claimed response is the
    /// credit lag.
    pub recorder: String,
    /// The timer path that notices: the route's first task.
    pub watchdog: (String, String),
    /// The subscription's `max_outage`, ms.
    pub timeout_ms: f64,
    /// The host clock's granularity, ms.
    pub granularity_ms: f64,
    /// What the reaction may take: the hazard's `ftti` (or the level's
    /// `within`, where that is shorter) less the settle, ms.
    pub bound_ms: f64,
}

/// One level of a hazard that a silence starts, and its route's verdict.
#[derive(Debug, Clone, PartialEq)]
pub struct SilenceRoute {
    pub scope_id: usize,
    pub hazard: String,
    pub level: String,
    /// The reaction's event chain, in [`Responses::chains`].
    pub chain: Option<usize>,
    /// Or why no route is written.
    pub start: Result<SilenceStart, String>,
    /// The terms of the total as written, in order.
    pub terms: Vec<(String, Ns)>,
    pub lean: Option<RouteVerdict>,
}

/// Every level of `index`'s hazards that the silence of a topic starts.
pub(super) fn silences(
    index: &ManifestIndex,
    graph: &GlobalDataflowGraph,
    chains: &[ChainResponse],
) -> Vec<SilenceRoute> {
    index
        .budgets
        .iter()
        .filter(|b| matches!(b.role, LevelRole::Level | LevelRole::Mrc))
        .filter_map(|b| {
            let h = index
                .hazards
                .iter()
                .find(|h| h.scope_id == b.scope_id && h.name == b.hazard)?;
            if !h.decl.classes().contains(&FaultKind::Omission) {
                return None;
            }
            let (scope, name) = b.reaction.as_ref()?;
            let chain = chains
                .iter()
                .position(|c| c.scope_id == *scope && &c.name == name);
            let start = match chain {
                Some(c) => start_of(index, graph, h, b, &chains[c]),
                None => Err(format!("its reaction {name} has no route that is analysed")),
            };
            Some(SilenceRoute {
                scope_id: b.scope_id,
                hazard: b.hazard.clone(),
                level: b.rung.clone(),
                chain,
                start,
                terms: Vec::new(),
                lean: None,
            })
        })
        .collect()
}

fn start_of(
    index: &ManifestIndex,
    graph: &GlobalDataflowGraph,
    h: &ResolvedHazard,
    b: &LevelBudget,
    chain: &ChainResponse,
) -> Result<SilenceStart, String> {
    let topics: BTreeSet<&String> = h.guards.iter().flat_map(|g| &g.members).collect();
    let topic = match topics.iter().collect::<Vec<_>>().as_slice() {
        [one] => (**one).clone(),
        _ => {
            return Err(format!(
                "it monitors {} topics, and a format 20 route starts at the silence of one",
                topics.len()
            ));
        }
    };
    let writers = index.topics.get(&topic).map_or(0, |t| t.publishers.len());
    if writers != 1 {
        return Err(format!(
            "{topic} has {writers} publishers, and a format 20 route starts at the silence of one \
             stream"
        ));
    }
    let Some((node, path)) = chain
        .walk
        .iter()
        .find(|s| !s.stimulus)
        .and_then(|s| Some((s.node.clone(), s.path.clone()?)))
    else {
        return Err("its reaction starts at no declared path".into());
    };
    let props = graph.nodes.get(&node).map(|n| &n.subscribers);
    let Some((ep, sub)) = index
        .topics
        .get(&topic)
        .into_iter()
        .flat_map(|t| &t.subscribers)
        .filter_map(|r| r.rsplit_once('/'))
        .filter(|(n, _)| *n == node)
        .filter_map(|(_, ep)| Some((ep, props?.get(ep)?)))
        .find(|(_, p)| p.on_violation.as_ref().is_some_and(|v| v.reaction == path))
    else {
        return Err(format!(
            "its reaction's route starts at {node}/{path}, which is no reaction of a subscription \
             to {topic}"
        ));
    };
    let reacts = sub.on_violation.as_ref().expect("found by its reaction");
    if !(reacts.on.is_empty() || reacts.on.contains(&FaultKind::Omission)) {
        return Err(format!("{node}/{ep} does not react to an omission"));
    }
    if reacts.mechanism != DetectMechanism::Application {
        return Err(format!(
            "{node}/{ep} does not notice the silence on the node's own clock (its mechanism is \
             not `application`), and a format 20 route starts at a watchdog"
        ));
    }
    let timed = graph.nodes.get(&node).and_then(|n| n.paths.get(&path));
    if !timed.is_some_and(
        |p| matches!(p.effective_trigger(), EffectiveTrigger::Timer { rate_hz } if rate_hz > 0.0),
    ) {
        return Err(format!("{node}/{path} is not a timer path"));
    }
    let timeout_ms = ros_launch_manifest_types::OptBound::ms(&sub.max_outage)
        .ok_or_else(|| format!("{node}/{ep} states no `max_outage`"))?;
    let granularity_ms = index
        .measured
        .as_ref()
        .zip(index.measured_target.as_ref())
        .and_then(|(m, t)| m.targets.get(t))
        .and_then(|t| t.silence_facts().granularity_ms)
        .ok_or_else(|| {
            "the target states no `measured.<target>.clock.granularity`, the watchdog's own clock"
                .to_string()
        })?;
    if b.windows_ms > 0.0 {
        return Err("it waits for the dwell of the level above it first".into());
    }
    let limit = [b.ftti_ms, b.within_ms]
        .into_iter()
        .flatten()
        .reduce(f64::min)
        .ok_or_else(|| "the hazard states no `ftti`".to_string())?;
    let settle = b
        .settle_ms
        .ok_or_else(|| "its safe state states no settle time".to_string())?;
    chain.shape.clone()?;
    Ok(SilenceStart {
        topic,
        recorder: format!("{node}/{ep}"),
        watchdog: (node, path),
        timeout_ms,
        granularity_ms,
        bound_ms: limit - settle,
    })
}

/// The chains that carry nothing until a monitored topic stops, with the
/// hazard each is judged under: the first path is a subscription's reaction to
/// that silence and runs only in a mode of its node (`in_mode`), so a bound
/// counted from a message of the chain's input describes nothing that happens.
/// So whether or not the silence's own route can be written.
pub(super) fn only_at_silence(
    index: &ManifestIndex,
    graph: &GlobalDataflowGraph,
    chains: &[ChainResponse],
    silences: &[SilenceRoute],
) -> Vec<(usize, String)> {
    silences
        .iter()
        .filter_map(|s| {
            let c = s.chain?;
            let h = index
                .hazards
                .iter()
                .find(|h| h.scope_id == s.scope_id && h.name == s.hazard)?;
            let first = chains[c].walk.iter().find(|w| !w.stimulus)?;
            let (node, path) = (graph.nodes.get(&first.node)?, first.path.as_ref()?);
            let reacts = h
                .guards
                .iter()
                .flat_map(|g| &g.members)
                .filter_map(|t| index.topics.get(t))
                .flat_map(|t| &t.subscribers)
                .filter_map(|r| r.rsplit_once('/'))
                .filter(|(n, _)| *n == first.node)
                .filter_map(|(_, ep)| node.subscribers.get(ep)?.on_violation.as_ref())
                .any(|v| &v.reaction == path);
            (reacts && !node.paths.get(path)?.in_mode.is_empty()).then(|| (c, s.hazard.clone()))
        })
        .collect()
}

/// State `start` in `system` for a route from `watchdog`: its silence and the
/// charge up to the watchdog's release, in terms.
pub(super) fn write(
    start: &SilenceStart,
    system: &mut SystemCase,
    names: &[Vec<String>],
    watchdog: certificate::End,
) -> Result<(certificate::Silence, Vec<(String, Ns)>), String> {
    let name = |e: certificate::End| names[ix(e.case)][ix(e.task)].as_str();
    let into: Vec<usize> = (0..system.streams.len())
        .filter(|&k| certificate::split_base(name(system.streams[k].consumer)) == start.recorder)
        .collect();
    let [k] = into.as_slice() else {
        return Err(format!(
            "{} streams release {}, which records each arrival of {}, and a format 20 route \
             starts at the silence of one",
            into.len(),
            start.recorder,
            start.topic
        ));
    };
    let (dmax, recorder) = (system.streams[*k].dmax, system.streams[*k].consumer);
    let lag = system
        .claimed(recorder)
        .ok_or_else(|| format!("{} has no claim to check", start.recorder))?;
    let task = &mut system.cases[ix(watchdog.case)].facts.tasks[ix(watchdog.task)];
    let max_gap = task.period;
    task.timer = Some(certificate::Timer { max_gap });
    let jitter = task.jitter;
    let silence = certificate::Silence {
        stream: at(*k),
        timeout: up(start.timeout_ms),
        allowance: None,
        clock: certificate::SilenceClock {
            drift: 0,
            per: 1_000_000,
            granularity: up(start.granularity_ms),
        },
    };
    let terms = vec![
        (format!("{}'s last message on its way", start.topic), dmax),
        (format!("{} recording it", start.recorder), lag),
        ("the timeout".to_string(), silence.timeout),
        (
            "the clock's granularity".to_string(),
            silence.clock.granularity,
        ),
        ("the watchdog's tick".to_string(), max_gap),
        ("its jitter".to_string(), jitter),
    ];
    Ok((silence, terms))
}

/// What a route's line starts with.
const ROUTE: &str = "             route: ";

impl SilenceRoute {
    /// Its lines in `check --explain`, `shed` saying whether a shed set is
    /// stated for the level (#715).
    pub(super) fn render(&self, shed: bool) -> String {
        let mut out = format!("  hazard {}, level {}, ", self.hazard, self.level);
        let start = match &self.start {
            Ok(s) => s,
            Err(why) => {
                return format!("{out}from a silence\n{ROUTE}not written: {why}\n");
            }
        };
        out += &format!("from the last {}\n", start.topic);
        let Some(v) = &self.lean else {
            return format!("{out}{ROUTE}not checked\n{}", self.switch(shed, false));
        };
        if let RouteVerdict::NotWritten(why) = v {
            return format!(
                "{out}{ROUTE}not written: {why}\n{}",
                self.switch(shed, false)
            );
        }
        out += &format!("{ROUTE}{}", route_words(v));
        if matches!(v, RouteVerdict::Certified { .. }) {
            out += &format!(
                ", ASSUMED: no {} is published again in the run or arrives later than its link \
                 states, and the watchdog runs by then, ASSUMED: {}/{}'s first report of the run \
                 is sent",
                start.topic, start.watchdog.0, start.watchdog.1
            );
        }
        out += &format!(
            "\n             within {} ms, the time the hazard leaves before the settle; every \
             time is in the host's clock\n",
            start.bound_ms
        );
        let terms: Vec<String> = self
            .terms
            .iter()
            .map(|(what, ns)| format!("{what} {:.3} ms", *ns as f64 / MS))
            .collect();
        out + &format!("             = {}\n", terms.join(" + ")) + &self.switch(shed, true)
    }

    /// #715: what the switch into the level changes. With nothing shed and no
    /// response-time input changed (a mode's overrides set requirements
    /// only), the modes' union (ros-contract #245) is the steady case.
    /// `bounded`: the route has a verdict, so a bound to call steady.
    fn switch(&self, shed: bool, bounded: bool) -> String {
        if shed {
            format!(
                "             a shed set is stated for '{}': its bound through the switch is \
                 not analysed\n",
                self.level
            )
        } else {
            format!(
                "             nothing is shed or changed at the switch into '{}' in this run's \
                 plan{}\n",
                self.level,
                if bounded {
                    ", so its bound is the steady one"
                } else {
                    ""
                }
            )
        }
    }
}
