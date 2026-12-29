//! A hazard's FTTI re-totalled with realized terms (play_launch #31).
//!
//! A realizer fills each term of a hazard's budget from what it realizes (its
//! response-time analysis, its transport, its clocks); this module only adds
//! them up and says which are missing. It is nano-ros's
//! `nros-orchestration-ir::ftti_realized` arithmetic, moved here so that every
//! realizer totals the same way:
//!
//! ```text
//! detection = L + R_take + κ + W + λ + ε_clk + ε    (g, the wake granularity, is inside λ)
//! level     = detection + waited + release + R_κ + settle
//! ```
//!
//! | term      | field                       | |
//! |-----------|-----------------------------|-|
//! | L         | [`Detection::transport`]    | the last sample's flight from its publisher |
//! | R_take    | [`Detection::take`]         | the end of the pass that takes it |
//! | κ         | [`Detection::credit_lag`]   | from the take to the monitor crediting it |
//! | W         | [`Detection::window`]       | the detector's window |
//! | λ         | [`Detection::check`]        | from the window's close to the check running (R_mon) |
//! | ε_clk     | [`Detection::clock`]        | the monitor's own clock: drift and granularity over W |
//! | ε         | [`Detection::offset`]       | the stamp's clock against the monitor's |
//! | g         | [`Detection::granularity`]  | reported only, inside λ |
//! | waited    | [`RealizedLevel::waited`]   | every dwelling level run above |
//! | release   | [`RealizedLevel::release`]  | how long the reaction may wait to be released |
//! | R_κ       | [`RealizedLevel::response`] | the reaction callback's response time |
//! | settle    | [`RealizedLevel::settle`]   | the safe state's settle |
//!
//! **One silence charge (ros-contract v0.3.79, #177, register K59).** For a
//! silence, `κ + W + λ + ε_clk` is ros-contract's
//! `consequence::detection_charge`, `max_outage + κ + λ + ε`, under the
//! names above: W is the `max_outage`, κ the target's
//! `measured.monitor.credit_lag`, λ its `check_latency` (0 for a timer path
//! that polls the input, whose wait the reaction hop charges), and ε_clk
//! `consequence::clock_error_ms(W, ..)` of its `measured.clock`. A realizer
//! may fill κ and λ from its own analysis (nano-ros: the subscriber core's
//! longest pass, and the wake jitter plus one pass). A test pins the sum to
//! `detection_charge`. L and R_take come before it: the charge runs from the
//! last on-time take, and they bring the last sample from its publish to
//! that take. For a QoS event, W is the deadline or lease and κ and λ do not
//! apply.
//!
//! **No term is guessed.** A fact nobody stated is [`Fact::Unstated`], a
//! verdict with no bound is [`Fact::Unbounded`], and neither is ever read as
//! 0 or as infinity. A total is a number only when every term in it is
//! [`Fact::Known`] or [`Fact::NotApplicable`]; otherwise it is the state of
//! its terms, Unbounded over Unstated ([`total`]), and [`RealizedFtti::missing`]
//! still names every Unstated and Unbounded term, so a reader sees both.
//!
//! **Judging is not here.** The realizer hands each level's total
//! ([`RealizedFtti::totals_ms`]) to ros-contract's `derive::levels`, the one
//! rule that picks the binding row, as it does for the declared budget.

use serde::Serialize;

/// One realized term, with where it comes from.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Fact {
    /// A bound, µs, and what states it.
    Known { us: u64, source: String },
    /// The term does not apply here (a rate row has no take).
    NotApplicable { why: String },
    /// A fact nobody stated: a premise of the analysis. `dim` names where it
    /// is stated, in the realizer's own terms.
    Unstated { dim: &'static str, reason: String },
    /// A verdict with no bound (a miss, a tolerated miss pattern, an
    /// unanalysable release), or nothing to take one from.
    Unbounded { subject: String, why: String },
}

impl Fact {
    /// The bound, µs: 0 for a term that does not apply, `None` when the term
    /// has none.
    #[must_use]
    pub fn us(&self) -> Option<u64> {
        match self {
            Self::Known { us, .. } => Some(*us),
            Self::NotApplicable { .. } => Some(0),
            Self::Unstated { .. } | Self::Unbounded { .. } => None,
        }
    }

    /// A known bound.
    #[must_use]
    pub fn known(us: u64, source: impl Into<String>) -> Self {
        Self::Known {
            us,
            source: source.into(),
        }
    }
}

/// The sum of named terms: [`Fact::Known`] when each is Known or
/// NotApplicable, else the first Unbounded term, else the first Unstated one.
/// A sum with a term that has no bound is never a number.
#[must_use]
pub fn total(terms: &[(&'static str, &Fact)], source: &str) -> Fact {
    let mut us = 0u64;
    let mut unstated: Option<&Fact> = None;
    for (_, f) in terms {
        match f {
            Fact::Known { us: t, .. } => us = us.saturating_add(*t),
            Fact::NotApplicable { .. } => {}
            Fact::Unbounded { .. } => return (*f).clone(),
            Fact::Unstated { .. } => {
                unstated.get_or_insert(f);
            }
        }
    }
    unstated.cloned().unwrap_or_else(|| Fact::known(us, source))
}

/// The realized detection of a hazard's detector.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Detection {
    /// The detector it realizes.
    pub rule: &'static str,
    pub topic: String,
    /// W: the window.
    pub window: Fact,
    /// L: the last sample's flight from the publisher.
    pub transport: Fact,
    /// R_take: the end of the pass that takes that sample.
    pub take: Fact,
    /// κ (K59): from the take to the monitor crediting it, the target's
    /// `measured.monitor.credit_lag` or the realizer's own bound.
    /// NotApplicable for a QoS event.
    pub credit_lag: Fact,
    /// g: the wake granularity. Reported for the breakdown only: a
    /// tick-released check has it inside [`Self::check`].
    pub granularity: Fact,
    /// λ (K59; R_mon): from the window's close to the check running, the
    /// target's `measured.monitor.check_latency` or the realizer's own
    /// bound; 0 for a timer path that polls the input.
    pub check: Fact,
    /// ε_clk (K59): what the monitor's own clock, drifting and truncating,
    /// adds before it shows W, `consequence::clock_error_ms(W, ..)` of the
    /// target's `measured.clock`.
    pub clock: Fact,
    /// ε: how far the clock that wrote the stamp may be from the monitor's,
    /// for a rule that reads a stamp; NotApplicable for the others.
    pub offset: Fact,
}

impl Detection {
    /// The terms in breakdown order, each with its name.
    #[must_use]
    pub fn terms(&self) -> [(&'static str, &Fact); 8] {
        [
            ("window", &self.window),
            ("transport", &self.transport),
            ("take", &self.take),
            ("credit lag", &self.credit_lag),
            ("clock offset", &self.offset),
            ("granularity", &self.granularity),
            ("check", &self.check),
            ("clock error", &self.clock),
        ]
    }

    /// L + R_take + κ + W + λ + ε_clk + ε (g is inside λ).
    #[must_use]
    pub fn total(&self) -> Fact {
        total(
            &[
                ("transport", &self.transport),
                ("take", &self.take),
                ("credit lag", &self.credit_lag),
                ("window", &self.window),
                ("check", &self.check),
                ("clock error", &self.clock),
                ("clock offset", &self.offset),
            ],
            "L + R_take + κ + W + λ + ε_clk + ε",
        )
    }

    /// κ + W + λ + ε_clk: the part ros-contract's `detection_charge` is,
    /// for a silence (K59).
    #[must_use]
    pub fn charge(&self) -> Fact {
        total(
            &[
                ("credit lag", &self.credit_lag),
                ("window", &self.window),
                ("check", &self.check),
                ("clock error", &self.clock),
            ],
            "κ + W + λ + ε_clk",
        )
    }

    /// [`Self::total`], µs; `None` when any term has no bound.
    #[must_use]
    pub fn total_us(&self) -> Option<u64> {
        self.total().us()
    }

    /// The detector that detects first: `first`, when its total is bounded,
    /// else the fastest bounded of `also` (the other detectors of its topic,
    /// which all fire), else `first` with its missing terms.
    #[must_use]
    pub fn first_to_fire(first: Self, also: impl IntoIterator<Item = Self>) -> Self {
        if first.total_us().is_some() {
            return first;
        }
        also.into_iter()
            .filter_map(|x| x.total_us().map(|us| (us, x)))
            .min_by_key(|(us, _)| *us)
            .map_or(first, |(_, x)| x)
    }
}

/// A level's role in the hazard's ladder (ros-contract's `LevelRole`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Role {
    Level,
    /// Entered and left: a level below waits for its route and its dwell.
    Dwell,
    Mrc,
}

/// One level of the hazard, realized.
#[derive(Clone, Debug, PartialEq)]
pub struct RealizedLevel {
    pub level: String,
    pub role: Role,
    /// How long the reaction may wait to be released.
    pub release: Fact,
    /// R_κ: the reaction callback's response time.
    pub response: Fact,
    /// Every dwelling level run above this one: its realized route plus its
    /// dwell ([`waited`]).
    pub waited: Fact,
    /// The safe state's settle, µs.
    pub settle_us: u64,
    /// The level's own deadline (`within`), ms.
    pub within_ms: Option<f64>,
    /// Fault to level entered, µs; `None` when any term has no bound.
    pub total_us: Option<u64>,
}

impl RealizedLevel {
    /// The level with its total: `detection` + waited + release + R_κ +
    /// settle.
    #[must_use]
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        level: String,
        role: Role,
        release: Fact,
        response: Fact,
        waited: Fact,
        settle_us: u64,
        within_ms: Option<f64>,
        detection: &Fact,
    ) -> Self {
        let mut l = Self {
            level,
            role,
            release,
            response,
            waited,
            settle_us,
            within_ms,
            total_us: None,
        };
        l.total_us = l.total(detection).us();
        l
    }

    /// The settle as a term: always stated.
    #[must_use]
    pub fn settle(&self) -> Fact {
        Fact::known(self.settle_us, "the safe state's settle")
    }

    /// `detection` + waited + release + R_κ + settle.
    #[must_use]
    pub fn total(&self, detection: &Fact) -> Fact {
        let settle = self.settle();
        total(
            &[
                ("detection", detection),
                ("waited", &self.waited),
                ("release", &self.release),
                ("response", &self.response),
                ("settle", &settle),
            ],
            "detection + waited + release + R_κ + settle",
        )
    }

    /// This level's realized route: release + R_κ, µs.
    #[must_use]
    pub fn route_us(&self) -> Option<u64> {
        Some(self.release.us()?.saturating_add(self.response.us()?))
    }
}

/// What a level waits for the dwelling levels run above it: each one's
/// realized route plus its dwell (`dwell_ms`, by level). Unbounded, naming
/// the level, when one of them has no realized route; else Unstated when one
/// of them states no dwell (a level dwells because it has a minimum dwell,
/// so a missing one is never read as 0, an under-bound).
#[must_use]
pub fn waited(above: &[RealizedLevel], dwell_ms: impl Fn(&str) -> Option<f64>) -> Fact {
    let mut us = 0u64;
    let mut unstated: Option<Fact> = None;
    for a in above.iter().filter(|a| a.role == Role::Dwell) {
        let Some(r) = a.route_us() else {
            return Fact::Unbounded {
                subject: a.level.clone(),
                why: "a dwelling level above has no realized route".to_string(),
            };
        };
        match dwell_ms(&a.level) {
            Some(d) => us = us.saturating_add(r).saturating_add(ms_to_us(d)),
            None => {
                unstated.get_or_insert_with(|| Fact::Unstated {
                    dim: "dwell",
                    reason: format!("`{}` dwells but states no minimum dwell", a.level),
                });
            }
        }
    }
    unstated.unwrap_or_else(|| Fact::known(us, "the dwelling levels run above"))
}

/// ms to µs, rounded up, so a bound is never shortened; NaN or a negative
/// value (which a cast would make 0, an under-bound) is the largest bound.
#[must_use]
pub fn ms_to_us(ms: f64) -> u64 {
    let x = ms * 1_000.0;
    // NaN compares false, so the test is what a bound must be.
    if x >= 0.0 { x.ceil() as u64 } else { u64::MAX }
}

/// One hazard's budget, realized.
#[derive(Clone, Debug, PartialEq)]
pub struct RealizedFtti {
    pub hazard: String,
    pub ftti_ms: Option<f64>,
    /// `None` when the realizer has no detector for the hazard. The levels
    /// may still be listed then (nano-ros lists the declared ladder), each
    /// with no total; [`Self::missing`] names no detection term for it, so
    /// the realizer reports the absent detector itself (nano-ros: the
    /// budget's unobserved guards and its detector remedy).
    pub detection: Option<Detection>,
    pub levels: Vec<RealizedLevel>,
}

impl RealizedFtti {
    /// Each level with a total, as (index into [`Self::levels`], total ms):
    /// the rows a realizer hands to ros-contract's `derive::levels`. A level
    /// with a term that has no bound has no row.
    #[must_use]
    pub fn totals_ms(&self) -> Vec<(usize, f64)> {
        self.levels
            .iter()
            .enumerate()
            .filter_map(|(i, l)| Some((i, l.total_us? as f64 / 1_000.0)))
            .collect()
    }

    /// Every term of the hazard with no bound, with the level it belongs to
    /// (`None` for a detection term), in breakdown order. An Unbounded
    /// `waited` repeats an upper level's missing route, so that is named
    /// once, at its own level; an Unstated `waited` (a dwell nobody states)
    /// is named at the level that waits.
    #[must_use]
    pub fn missing(&self) -> Vec<(Option<&str>, &'static str, &Fact)> {
        let mut out: Vec<(Option<&str>, &'static str, &Fact)> = Vec::new();
        if let Some(d) = &self.detection {
            for (name, f) in d.terms() {
                if f.us().is_none() {
                    out.push((None, name, f));
                }
            }
        }
        for l in &self.levels {
            for (name, f) in [("release", &l.release), ("response", &l.response)] {
                if f.us().is_none() {
                    out.push((Some(l.level.as_str()), name, f));
                }
            }
            if matches!(l.waited, Fact::Unstated { .. }) {
                out.push((Some(l.level.as_str()), "waited", &l.waited));
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn unstated(dim: &'static str) -> Fact {
        Fact::Unstated {
            dim,
            reason: format!("{dim} is not stated"),
        }
    }

    fn unbounded(subject: &str) -> Fact {
        Fact::Unbounded {
            subject: subject.into(),
            why: "a miss".into(),
        }
    }

    fn na() -> Fact {
        Fact::NotApplicable { why: "n/a".into() }
    }

    fn detection(
        window: Fact,
        transport: Fact,
        take: Fact,
        offset: Fact,
        check: Fact,
    ) -> Detection {
        Detection {
            rule: "rate-hierarchy-runtime",
            topic: "/t".into(),
            window,
            transport,
            take,
            credit_lag: Fact::NotApplicable { why: "test".into() },
            granularity: Fact::known(1_000, "g"),
            offset,
            check,
            clock: Fact::NotApplicable { why: "test".into() },
        }
    }

    fn level(name: &str, role: Role, release: Fact, response: Fact, det: &Fact) -> RealizedLevel {
        RealizedLevel::new(
            name.into(),
            role,
            release,
            response,
            Fact::known(0, "none"),
            500,
            None,
            det,
        )
    }

    #[test]
    fn a_total_is_a_number_only_when_every_term_is_known_or_not_applicable() {
        let (a, b) = (Fact::known(3, "a"), na());
        assert_eq!(total(&[("a", &a), ("b", &b)], "s"), Fact::known(3, "s"));
        let u = unstated("rmw");
        assert_eq!(
            total(&[("a", &a), ("u", &u)], "s"),
            u,
            "Unstated is never 0"
        );
        let x = unbounded("cb");
        assert_eq!(
            total(&[("u", &u), ("a", &a), ("x", &x)], "s"),
            x,
            "Unbounded wins over Unstated"
        );
        assert_eq!(total(&[], "s"), Fact::known(0, "s"));
    }

    #[test]
    fn detection_totals_its_terms_and_leaves_granularity_inside_the_check() {
        let d = detection(
            Fact::known(100, "W"),
            Fact::known(20, "L"),
            Fact::known(30, "R_take"),
            na(),
            Fact::known(5, "R_mon"),
        );
        assert_eq!(d.total_us(), Some(155), "g (1000) is not added");
        let d = detection(
            Fact::known(100, "W"),
            unstated("transport"),
            na(),
            na(),
            unbounded("mon"),
        );
        assert_eq!(d.total(), unbounded("mon"));
        assert_eq!(d.total_us(), None);
    }

    #[test]
    fn the_first_bounded_detector_of_the_topic_stands_in() {
        let slow_unbounded = detection(unbounded("w"), na(), na(), na(), na());
        let a = detection(Fact::known(300, "W"), na(), na(), na(), na());
        let b = detection(Fact::known(200, "W"), na(), na(), na(), na());
        let picked = Detection::first_to_fire(slow_unbounded.clone(), [a, b.clone()]);
        assert_eq!(picked, b);
        let none = detection(unbounded("w2"), na(), na(), na(), na());
        assert_eq!(
            Detection::first_to_fire(slow_unbounded.clone(), [none]),
            slow_unbounded
        );
        let bounded = detection(Fact::known(900, "W"), na(), na(), na(), na());
        assert_eq!(
            Detection::first_to_fire(bounded.clone(), [b]),
            bounded,
            "first, when bounded"
        );
    }

    #[test]
    fn a_level_totals_detection_waited_release_response_and_settle() {
        let det = Fact::known(1_000, "detection");
        let l = level(
            "stop",
            Role::Mrc,
            Fact::known(200, "T"),
            Fact::known(300, "R"),
            &det,
        );
        assert_eq!(l.total_us, Some(1_000 + 200 + 300 + 500));
        assert_eq!(l.route_us(), Some(500));
        let l = level(
            "stop",
            Role::Mrc,
            unstated("period"),
            Fact::known(300, "R"),
            &det,
        );
        assert_eq!(l.total_us, None);
        assert_eq!(l.total(&det), unstated("period"));
        let l = level("stop", Role::Mrc, na(), na(), &unbounded("det"));
        assert_eq!(l.total(&unbounded("det")), unbounded("det"));
        assert_eq!(
            l.total_us, None,
            "a level is never totalled past its detection"
        );
    }

    #[test]
    fn a_level_waits_for_every_dwelling_level_above_its_route_and_dwell() {
        let det = Fact::known(0, "d");
        let warn = level(
            "warn",
            Role::Dwell,
            Fact::known(100, "T"),
            Fact::known(50, "R"),
            &det,
        );
        let slow = level(
            "slow",
            Role::Level,
            Fact::known(7, "T"),
            Fact::known(7, "R"),
            &det,
        );
        let dwell = |l: &str| (l == "warn").then_some(2.0);
        assert_eq!(
            waited(&[warn.clone(), slow], dwell),
            Fact::known(100 + 50 + 2_000, "the dwelling levels run above"),
            "only dwelling levels, each with its dwell"
        );
        let lost = level(
            "warn",
            Role::Dwell,
            unstated("period"),
            Fact::known(50, "R"),
            &det,
        );
        assert_eq!(
            waited(&[lost], dwell),
            Fact::Unbounded {
                subject: "warn".into(),
                why: "a dwelling level above has no realized route".into()
            }
        );
        assert_eq!(
            waited(&[], dwell),
            Fact::known(0, "the dwelling levels run above")
        );
    }

    /// K59: κ + W + λ + ε_clk, filled from a target's facts the way the
    /// module doc says, is ros-contract's `detection_charge` for a silence,
    /// over several facts; and L and R_take add on top of it.
    #[test]
    fn the_silence_part_is_ros_contracts_detection_charge() {
        use ros_launch_manifest_types::{
            DetectMechanism, FaultKind,
            consequence::{
                DetectionCharge, Detectors, SilenceFacts, clock_error_ms, detection_charge,
            },
        };
        let us = |ms: f64| (ms * 1000.0).round() as u64;
        for (w, k, l, r, g) in [
            (200.0, 2.0, 3.0, 0.05, 1.0),
            (100.0, 0.0, 0.0, 0.0, 0.0),
            (1000.0, 5.0, 0.0, 0.1, 0.5),
        ] {
            let f = SilenceFacts {
                credit_lag_ms: Some(k),
                check_latency_ms: Some(l),
                drift_ms_per_s: Some(r),
                granularity_ms: Some(g),
            };
            let DetectionCharge::Ms(want) = detection_charge(
                FaultKind::Omission,
                &Detectors {
                    max_outage_ms: Some(w),
                    mechanism: DetectMechanism::Application,
                    ..Default::default()
                },
                &f,
            ) else {
                panic!("a charge");
            };
            let d = Detection {
                rule: "outage-runtime",
                topic: "/t".into(),
                window: Fact::known(us(w), "max_outage"),
                transport: Fact::known(700, "L"),
                take: Fact::known(300, "R_take"),
                credit_lag: Fact::known(us(k), "credit_lag"),
                granularity: Fact::known(us(g), "g"),
                check: Fact::known(us(l), "check_latency"),
                clock: Fact::known(us(clock_error_ms(w, &f).unwrap()), "clock_error_ms"),
                offset: Fact::NotApplicable {
                    why: "no stamp".into(),
                },
            };
            let got = d.charge().us().unwrap();
            assert!(got.abs_diff(us(want)) <= 1, "{got} µs against {want} ms");
            assert_eq!(d.total_us().unwrap(), got + 1_000);
        }
    }

    #[test]
    fn missing_names_every_term_with_no_bound_once() {
        let d = detection(
            Fact::known(1, "W"),
            unstated("transport"),
            unbounded("take"),
            na(),
            na(),
        );
        let det = d.total();
        let warn = level(
            "warn",
            Role::Dwell,
            unstated("period"),
            Fact::known(1, "R"),
            &det,
        );
        let w = waited(std::slice::from_ref(&warn), |_| None);
        let stop = RealizedLevel::new(
            "stop".into(),
            Role::Mrc,
            na(),
            unbounded("cb"),
            w,
            0,
            None,
            &det,
        );
        let r = RealizedFtti {
            hazard: "h".into(),
            ftti_ms: Some(10.0),
            detection: Some(d),
            levels: vec![warn, stop],
        };
        let names: Vec<(Option<&str>, &str)> =
            r.missing().iter().map(|(l, n, _)| (*l, *n)).collect();
        assert_eq!(
            names,
            [
                (None, "transport"),
                (None, "take"),
                (Some("warn"), "release"),
                (Some("stop"), "response"),
            ],
            "waited repeats warn's release: named once, at warn"
        );
        assert!(r.totals_ms().is_empty());
    }

    /// nros 241's review of #557: a dwelling level with no dwell is never a
    /// dwell of 0.
    #[test]
    fn a_dwelling_level_with_no_dwell_leaves_the_level_below_unstated() {
        let det = Fact::known(1_000, "d");
        let warn = level(
            "warn",
            Role::Dwell,
            Fact::known(100, "T"),
            Fact::known(50, "R"),
            &det,
        );
        let w = waited(std::slice::from_ref(&warn), |_| None);
        assert_eq!(
            w,
            Fact::Unstated {
                dim: "dwell",
                reason: "`warn` dwells but states no minimum dwell".into()
            }
        );
        let stop = RealizedLevel::new("stop".into(), Role::Mrc, na(), na(), w, 0, None, &det);
        assert_eq!(stop.total_us, None);
        let r = RealizedFtti {
            hazard: "h".into(),
            ftti_ms: Some(10.0),
            detection: None,
            levels: vec![warn, stop],
        };
        let names: Vec<(Option<&str>, &str)> =
            r.missing().iter().map(|(l, n, _)| (*l, *n)).collect();
        assert_eq!(names, [(Some("stop"), "waited")]);
        assert_eq!(r.totals_ms(), [(0, 1.65)], "no row for `stop`");
        // A missing route above still wins, and is named at its own level.
        let lost = level(
            "warn",
            Role::Dwell,
            unstated("period"),
            Fact::known(50, "R"),
            &det,
        );
        assert!(matches!(
            waited(std::slice::from_ref(&lost), |_| None),
            Fact::Unbounded { .. }
        ));
    }

    #[test]
    fn totals_index_the_levels_that_have_one() {
        let det = Fact::known(1_000, "d");
        let r = RealizedFtti {
            hazard: "h".into(),
            ftti_ms: Some(10.0),
            detection: None,
            levels: vec![
                level("a", Role::Level, unstated("p"), na(), &det),
                level("b", Role::Mrc, Fact::known(500, "T"), na(), &det),
            ],
        };
        assert_eq!(r.totals_ms(), [(1, 2.0)]);
    }

    #[test]
    fn ms_round_up_to_us() {
        assert_eq!(ms_to_us(1.0), 1_000);
        assert_eq!(ms_to_us(0.0015), 2);
        assert_eq!(ms_to_us(f64::NAN), u64::MAX);
        assert_eq!(ms_to_us(-1.0), u64::MAX);
    }
}
