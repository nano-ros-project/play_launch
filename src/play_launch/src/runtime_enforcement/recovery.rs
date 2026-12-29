//! Leaving a degradation level at run time (ros-contract v0.3.78, register
//! K57, #167; play_launch #55 E2).
//!
//! While a level M is active and the level M' above it becomes available
//! again (its `requires` hold), M is held for what remains of its
//! `dwell.min`, and the `mode` event entering M' is then due within M''s
//! `recovery.within` (`recovery-late`). A `latched` M owes nothing. The
//! verdict is ros-contract's own `recovery_verdict`, over what this book
//! keeps: when M was entered, M''s availability, and the `mode` events
//! entering M'.
//!
//! play_launch infers which level the system should be in from its guards.
//! Which mode the system is in, it sees in two ways:
//! - a `mode` event fed by something that reports it ([`Book::moved`]; the
//!   conformance traces do);
//! - for a pair of levels that both state `commands`, and whose predicates
//!   can never hold together, the upper level's commands holding while the
//!   lower's do not ([`Book::moved_between`], `super::levels`): each level's
//!   own statement of what being in it looks like (#55 E2).
//!
//! A move between a pair observed neither way is never called late: the
//! obligation is `recovery-unverified`, never a violation. Commands that
//! both levels' predicates can satisfy at once (a stop level's `velocity ==
//! 0` is also a red light in nominal driving) tell nothing, so such a pair is
//! not observed.

use std::collections::BTreeMap;

/// What the book knows of one level.
#[derive(Debug, Default, Clone)]
struct Level {
    /// When it was last entered, ns.
    entered_ns: Option<u64>,
    /// When it was available, `[from, to)` ns; `None` while it still is.
    available: Vec<(u64, Option<u64>)>,
    /// The `mode` events entering it, ns.
    moves: Vec<u64>,
}

/// (level above, level below).
type Pair = (String, String);

#[derive(Debug, Default)]
pub struct Book {
    levels: BTreeMap<String, Level>,
    /// A `mode` event was ever fed, so a move not fed did not happen.
    observed: bool,
    /// Pairs whose moves are seen in their levels' `commands`, so a move
    /// between one not seen did not happen.
    observable: std::collections::BTreeSet<Pair>,
    /// The moves seen that way, per pair, ns.
    between: BTreeMap<Pair, Vec<u64>>,
    /// The (level, below, entry of below) obligations already judged.
    judged: std::collections::BTreeSet<(String, String, u64)>,
}

/// One judgment of recovery into `level` from `below`.
#[derive(Debug, Clone, PartialEq)]
pub enum Finding {
    /// Due at `due_ns` and not come.
    Late {
        level: String,
        below: String,
        due_ns: u64,
        within_ms: f64,
    },
    /// Due, but whether it came is not observable here.
    Unobserved { level: String, below: String },
    /// The level states no `recovery.within`.
    Unstated { level: String, below: String },
}

/// The pairs (level above, level below) of every fallback sequence: the mode
/// that lists it, then its `fallback:` in order, as
/// `types::recovery_unstated` walks them.
pub fn pairs(modes: &[super::view::ModeWatch]) -> Vec<(String, String)> {
    let mut out = Vec::new();
    for m in modes {
        let seq: Vec<&String> = std::iter::once(&m.key).chain(m.fallback.iter()).collect();
        for w in seq.windows(2) {
            let pair = (w[0].clone(), w[1].clone());
            if !out.contains(&pair) {
                out.push(pair);
            }
        }
    }
    out
}

impl Book {
    /// `level` was entered at `ns`.
    pub fn entered(&mut self, level: &str, ns: u64) {
        self.levels.entry(level.to_string()).or_default().entered_ns = Some(ns);
    }

    /// `level` is (or is no longer) available from `ns`.
    pub fn available(&mut self, level: &str, available: bool, ns: u64) {
        let l = self.levels.entry(level.to_string()).or_default();
        let open = l.available.last().is_some_and(|(_, to)| to.is_none());
        match (available, open) {
            (true, false) => l.available.push((ns, None)),
            (false, true) => {
                if let Some(last) = l.available.last_mut() {
                    last.1 = Some(ns);
                }
            }
            _ => {}
        }
    }

    /// Which mode the system is in is observed from now on, so a move not
    /// fed did not happen (a conformance trace states every move).
    #[cfg(test)]
    pub fn observing(&mut self) {
        self.observed = true;
    }

    /// Is an obligation still open at `now_ns`: due later than now, or with
    /// no `recovery.within` to make it due?
    #[cfg(test)]
    pub fn open(&self, modes: &[super::view::ModeWatch], now_ns: u64) -> bool {
        self.verdicts(modes, now_ns).iter().any(|(k, v, _)| {
            *v == ros_launch_manifest_check::conformance::Verdict::Unverified
                && !self.judged.contains(k)
        })
    }

    #[allow(clippy::type_complexity)]
    fn verdicts(
        &self,
        modes: &[super::view::ModeWatch],
        now_ns: u64,
    ) -> Vec<(
        (String, String, u64),
        ros_launch_manifest_check::conformance::Verdict,
        Option<f64>,
    )> {
        use ros_launch_manifest_check::conformance::recovery_verdict;
        let ms = |ns: u64| ns / 1_000_000;
        let mut out = Vec::new();
        for (level, below) in pairs(modes) {
            let (Some(up), Some(down)) = (
                modes.iter().find(|m| m.key == level),
                modes.iter().find(|m| m.key == below),
            ) else {
                continue;
            };
            let Some(entered) = self.levels.get(&below).and_then(|l| l.entered_ns) else {
                continue;
            };
            let above = self.levels.get(&level).cloned().unwrap_or_default();
            let available: Vec<(u64, u64)> = above
                .available
                .iter()
                .map(|&(from, to)| (ms(from), ms(to.unwrap_or(now_ns))))
                .collect();
            if available.is_empty() {
                continue;
            }
            let pair = (level.clone(), below.clone());
            let mut moves: Vec<u64> = above
                .moves
                .iter()
                .chain(self.between.get(&pair).into_iter().flatten())
                .map(|&m| ms(m))
                .collect();
            moves.sort_unstable();
            let (verdict, due) = recovery_verdict(
                up.recovery_within_ms,
                down.dwell_min_ms,
                down.latched,
                ms(entered),
                &available,
                &moves,
                ms(now_ns),
            );
            out.push(((level, below, entered), verdict, due));
        }
        out
    }

    /// A book for `modes`, each pair whose levels' `commands` can never
    /// hold together observable (#55 E2).
    pub fn for_modes(modes: &[super::view::ModeWatch]) -> Self {
        let mut book = Self::default();
        for (up, down) in pairs(modes) {
            let find = |k: &str| modes.iter().find(|m| m.key == k);
            if let (Some(a), Some(b)) = (find(&up), find(&down))
                && super::levels::commands_disjoint(a, b)
            {
                book.observable(&up, &down);
            }
        }
        book
    }

    /// A move from `below` into `level` is seen in their `commands`.
    pub fn observable(&mut self, level: &str, below: &str) {
        self.observable
            .insert((level.to_string(), below.to_string()));
    }

    /// Whether a move from `below` into `level` is seen in their `commands`.
    pub fn is_observable(&self, level: &str, below: &str) -> bool {
        self.observable
            .contains(&(level.to_string(), below.to_string()))
    }

    /// The system moved from `below` into `level` at `ns`, as their
    /// `commands` show: `level`'s began to hold while `below`'s did not.
    pub fn moved_between(&mut self, level: &str, below: &str, ns: u64) {
        self.between
            .entry((level.to_string(), below.to_string()))
            .or_default()
            .push(ns);
    }

    /// A `mode` event entering `level` at `ns`.
    pub fn moved(&mut self, level: &str, ns: u64) {
        self.observed = true;
        self.levels
            .entry(level.to_string())
            .or_default()
            .moves
            .push(ns);
    }

    /// Judge every pair whose level below has been entered, as of `now_ns`.
    /// Each obligation is judged once.
    pub fn judge(&mut self, modes: &[super::view::ModeWatch], now_ns: u64) -> Vec<Finding> {
        use ros_launch_manifest_check::conformance::Verdict;
        let mut out = Vec::new();
        for (key, verdict, due) in self.verdicts(modes, now_ns) {
            if self.judged.contains(&key) {
                continue;
            }
            let (level, below, _) = key.clone();
            let Some(up) = modes.iter().find(|m| m.key == level) else {
                continue;
            };
            let latched = modes.iter().any(|m| m.key == below && m.latched);
            let finding = match (verdict, up.recovery_within_ms, due) {
                (Verdict::Violated, Some(within_ms), Some(due)) => {
                    let due_ns = (due * 1e6) as u64;
                    if self.observed || self.observable.contains(&(level.clone(), below.clone())) {
                        Finding::Late {
                            level: level.clone(),
                            below: below.clone(),
                            due_ns,
                            within_ms,
                        }
                    } else {
                        Finding::Unobserved {
                            level: level.clone(),
                            below: below.clone(),
                        }
                    }
                }
                (Verdict::Unverified, None, _) if !latched => Finding::Unstated {
                    level: level.clone(),
                    below: below.clone(),
                },
                // Holds so far, or not yet due: judged again later.
                _ => continue,
            };
            self.judged.insert(key);
            out.push(finding);
        }
        out
    }
}
