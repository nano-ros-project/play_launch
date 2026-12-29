//! Values and levels at run time (phase 102 M2; rlm v0.3.13).
//!
//! The interceptor sends each declared field of each published message as a
//! `FieldValue` event (`interception::fields`). Here those values do two
//! things:
//!
//! - a value function (`of:` + `when:`) is LOST while its predicate holds on
//!   its latest sample, and found again when it no longer does, so a mode
//!   is lost by value as well as by silence;
//! - a level the system fell to is ACTIVE from the moment it was entered
//!   until the mode above it is available again, and from the level's
//!   derived bound on, every message on a topic it commands must satisfy
//!   its predicates (`safe-state-violated`) and the topic must not go
//!   silent unless its consumer states what it does on silence
//!   (`final-element-silent`).

use std::collections::{HashMap, HashSet, VecDeque};

use ros_launch_manifest_model as model;

/// The FNV-1a hash the interceptor sends for a string field.
fn fnv1a(bytes: &[u8]) -> u64 {
    let mut h: u64 = 0xcbf29ce484222325;
    for b in bytes {
        h ^= *b as u64;
        h = h.wrapping_mul(0x100000001b3);
    }
    h
}

/// Does `pred` hold on a field value the interceptor encoded as (`kind`,
/// `bits`)? `None` when it cannot be judged: a message constant whose value
/// the model does not carry (its definition was not found when the model was
/// built), or a value of the wrong kind.
pub(super) fn eval(pred: &model::PredicateContract, kind: u8, bits: u64) -> Option<bool> {
    use model::{CompareOp as Op, PredicateValueContract as V};
    let number = || -> Option<f64> {
        match kind {
            1 => Some(f64::from_bits(bits)),
            2 => Some(bits as i64 as f64),
            3 => Some(bits as f64),
            4 => Some(if bits != 0 { 1.0 } else { 0.0 }),
            _ => None,
        }
    };
    let cmp = |a: f64, b: f64| match pred.op {
        Op::Equals => a == b,
        Op::NotEquals => a != b,
        Op::Lt => a < b,
        Op::Le => a <= b,
        Op::Gt => a > b,
        Op::Ge => a >= b,
    };
    match &pred.value {
        V::Bool(b) => {
            let v = (kind == 4).then_some(bits != 0)?;
            match pred.op {
                Op::Equals => Some(v == *b),
                Op::NotEquals => Some(v != *b),
                _ => None,
            }
        }
        V::Int(i) => Some(cmp(number()?, *i as f64)),
        V::Float(f) => Some(cmp(number()?, *f)),
        V::Str(s) => {
            let same = (kind == 5).then(|| bits == fnv1a(s.as_bytes()))?;
            match pred.op {
                Op::Equals => Some(same),
                Op::NotEquals => Some(!same),
                _ => None,
            }
        }
        // rlm v0.3.15 (play_launch phase 103 D1): the model carries the
        // constant's value, read from the `.msg` by the resolver, and the
        // field is compared with it exactly as with a written literal. A
        // constant the resolver could not resolve is `None` here: unjudged,
        // and `ContractView` reports it once at startup, never read as held.
        V::Constant { value, .. } => {
            use ros_launch_manifest_model::ConstantValue as C;
            let literal = match value.as_ref()? {
                C::Bool(b) => V::Bool(*b),
                C::Int(i) => V::Int(*i),
                C::Float(f) => V::Float(*f),
                C::Str(s) => V::Str(s.clone()),
            };
            eval(
                &ros_launch_manifest_model::PredicateContract {
                    field: pred.field.clone(),
                    op: pred.op,
                    value: literal,
                },
                kind,
                bits,
            )
        }
        // rlm v0.3.18: a value read from the launch tree that the resolver
        // could not evaluate is unjudged, like an unresolved constant.
        V::Read { .. } => None,
    }
}

/// Whether `a`'s and `b`'s `commands` can never hold together (#55 E2): on
/// some field both command, a predicate of each excludes the other's. Only
/// then does `a`'s holding show the system left `b`. Conservative: where
/// that cannot be shown (no shared field, a constant the model could not
/// resolve, a value read from the launch tree), the two may hold together.
pub(super) fn commands_disjoint(a: &super::view::ModeWatch, b: &super::view::ModeWatch) -> bool {
    if a.commands.is_empty() || b.commands.is_empty() {
        return false;
    }
    a.commands.iter().any(|(topic, pa)| {
        b.commands.get(topic).is_some_and(|pb| {
            pa.iter()
                .any(|p| pb.iter().any(|q| p.field == q.field && excludes(p, q)))
        })
    })
}

/// A predicate's constant as something to compare: a number, or a bool or
/// string, which only `==` and `!=` compare.
#[derive(Debug, Clone, PartialEq)]
enum Lit {
    Num(f64),
    Other(String),
}

fn literal(v: &model::PredicateValueContract) -> Option<Lit> {
    use model::{ConstantValue as C, PredicateValueContract as V};
    Some(match v {
        V::Int(i) => Lit::Num(*i as f64),
        V::Float(f) => Lit::Num(*f),
        V::Bool(b) => Lit::Other(format!("bool {b}")),
        V::Str(s) => Lit::Other(format!("str {s}")),
        V::Constant { value, .. } => match value.as_ref()? {
            C::Int(i) => Lit::Num(*i as f64),
            C::Float(f) => Lit::Num(*f),
            C::Bool(b) => Lit::Other(format!("bool {b}")),
            C::Str(s) => Lit::Other(format!("str {s}")),
        },
        V::Read { .. } => return None,
    })
}

/// Whether no value satisfies both `p` and `q` (one field).
fn excludes(p: &model::PredicateContract, q: &model::PredicateContract) -> bool {
    use model::CompareOp as Op;
    let (Some(a), Some(b)) = (literal(&p.value), literal(&q.value)) else {
        return false;
    };
    // Does value `x` satisfy `op c`?
    let sat = |op: Op, x: &Lit, c: &Lit| -> Option<bool> {
        match (x, c) {
            (Lit::Num(x), Lit::Num(c)) => Some(match op {
                Op::Equals => x == c,
                Op::NotEquals => x != c,
                Op::Lt => x < c,
                Op::Le => x <= c,
                Op::Gt => x > c,
                Op::Ge => x >= c,
            }),
            (x, c) if !matches!(x, Lit::Num(_)) && !matches!(c, Lit::Num(_)) => match op {
                Op::Equals => Some(x == c),
                Op::NotEquals => Some(x != c),
                _ => None,
            },
            _ => None,
        }
    };
    match (p.op, q.op) {
        // A point excludes what it does not satisfy.
        (Op::Equals, _) => sat(q.op, &a, &b) == Some(false),
        (_, Op::Equals) => sat(p.op, &b, &a) == Some(false),
        // Two half-lines of numbers that do not meet.
        (lo @ (Op::Gt | Op::Ge), hi @ (Op::Lt | Op::Le))
        | (hi @ (Op::Lt | Op::Le), lo @ (Op::Gt | Op::Ge)) => {
            let (l, h) = if matches!(p.op, Op::Gt | Op::Ge) {
                (&a, &b)
            } else {
                (&b, &a)
            };
            match (l, h) {
                (Lit::Num(l), Lit::Num(h)) => l > h || (l == h && (lo == Op::Gt || hi == Op::Lt)),
                _ => false,
            }
        }
        _ => false,
    }
}

/// The value as a reader would write it, for a message.
pub(super) fn show(kind: u8, bits: u64) -> String {
    match kind {
        1 => format!("{}", f64::from_bits(bits)),
        2 => format!("{}", bits as i64),
        3 => format!("{bits}"),
        4 => format!("{}", bits != 0),
        5 => format!("a string (fnv1a {bits:016x})"),
        _ => "an unknown value".to_string(),
    }
}

/// The observer's state for values and levels.
#[derive(Debug, Default)]
pub(super) struct Levels {
    /// Value functions currently lost by value.
    pub value_lost: HashSet<String>,
    /// Active levels: mode key to the time it was entered.
    pub active: HashMap<String, u64>,
    /// Findings already reported for the current entry of a level, by
    /// `(level, what)`, so a 50 Hz command stream reports once per entry.
    pub reported: HashSet<(String, String)>,
    /// Commanded topics' last publish, and their recent gaps.
    pub last_pub: HashMap<String, u64>,
    pub gaps: HashMap<String, VecDeque<u64>>,
    /// The latest value of each commanded `(topic, field)`, as `(kind, bits)`.
    pub latest: HashMap<(String, String), (u8, u64)>,
    /// Levels whose `commands` all hold on the latest values.
    pub holding: HashSet<String>,
    /// Pairs (above, below) whose upper level holds and lower does not.
    pub moved: HashSet<(String, String)>,
}

impl Levels {
    /// Note a publish on a topic some level commands.
    pub fn note_publish(&mut self, topic: &str, now: u64) {
        if let Some(prev) = self.last_pub.get(topic) {
            let g = self.gaps.entry(topic.to_string()).or_default();
            g.push_back(now.saturating_sub(*prev));
            if g.len() > 32 {
                g.pop_front();
            }
        }
        self.last_pub.insert(topic.to_string(), now);
    }

    /// How long `topic` may stay silent before a level judges it silent:
    /// ten of its median gaps, at least 50 ms; 1 s before four gaps are
    /// known. The rule the hazard observer uses for a guard.
    pub fn silence_ns(&self, topic: &str) -> u64 {
        match self.gaps.get(topic) {
            Some(g) if g.len() >= 4 => {
                let mut v: Vec<u64> = g.iter().copied().collect();
                v.sort_unstable();
                (v[v.len() / 2] * 10).max(50_000_000)
            }
            _ => 1_000_000_000,
        }
    }

    /// Note a commanded field's value, and return the observable pairs
    /// (above, below) that moved with it: the upper level's `commands` now
    /// hold and the lower's do not, where before that was not so (#55 E2,
    /// K57). A level holds when every predicate it states, on every topic it
    /// commands, holds on the latest value of its field; a field not yet seen
    /// does not hold.
    pub fn moves(
        &mut self,
        modes: &[super::view::ModeWatch],
        pairs: &[(String, String)],
        topic: &str,
        path: &str,
        kind: u8,
        bits: u64,
    ) -> Vec<(String, String)> {
        if !modes.iter().any(|m| m.commands.contains_key(topic)) {
            return Vec::new();
        }
        self.latest
            .insert((topic.to_string(), path.to_string()), (kind, bits));
        for m in modes.iter().filter(|m| !m.commands.is_empty()) {
            let holds = m.commands.iter().all(|(t, preds)| {
                preds.iter().all(|p| {
                    self.latest
                        .get(&(t.clone(), p.field.clone()))
                        .is_some_and(|&(k, b)| eval(p, k, b) == Some(true))
                })
            });
            if holds {
                self.holding.insert(m.key.clone());
            } else {
                self.holding.remove(&m.key);
            }
        }
        let mut out = Vec::new();
        for pair in pairs {
            let now = self.holding.contains(&pair.0) && !self.holding.contains(&pair.1);
            if now {
                if self.moved.insert(pair.clone()) {
                    out.push(pair.clone());
                }
            } else {
                self.moved.remove(pair);
            }
        }
        out
    }

    /// A level was entered at `now` (once; a second entry keeps the first).
    pub fn enter(&mut self, level: &str, now: u64) {
        self.active.entry(level.to_string()).or_insert(now);
    }

    /// A level was left: forget its entry and what it reported.
    pub fn leave(&mut self, level: &str) {
        self.active.remove(level);
        self.reported.retain(|(l, _)| l != level);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use model::{CompareOp, PredicateContract, PredicateValueContract as V};

    fn p(op: CompareOp, value: V) -> PredicateContract {
        PredicateContract {
            field: "x".into(),
            op,
            value,
        }
    }

    #[test]
    fn predicates_judge_each_encoding() {
        let zero = p(CompareOp::Equals, V::Int(0));
        assert_eq!(eval(&zero, 1, 0.0f64.to_bits()), Some(true));
        assert_eq!(eval(&zero, 1, 0.3f64.to_bits()), Some(false));
        let le = p(CompareOp::Le, V::Float(0.3));
        assert_eq!(eval(&le, 1, 0.3f64.to_bits()), Some(true));
        assert_eq!(eval(&le, 2, (-4i64) as u64), Some(true));
        let flag = p(CompareOp::Equals, V::Bool(true));
        assert_eq!(eval(&flag, 4, 1), Some(true));
        assert_eq!(eval(&flag, 1, 1), None, "a bool predicate on a number");
        let s = p(CompareOp::NotEquals, V::Str("MANUAL".into()));
        assert_eq!(eval(&s, 5, fnv1a(b"MANUAL")), Some(false));
        assert_eq!(eval(&s, 5, fnv1a(b"AUTO")), Some(true));
        // A constant the resolver could not resolve is unjudged...
        let c = p(
            CompareOp::Equals,
            V::Constant {
                constant: "MANUAL".into(),
                value: None,
            },
        );
        assert_eq!(eval(&c, 3, 1), None, "an unresolved constant is unjudged");
        // ...and one it resolved is compared by value (phase 103 D1: before
        // rlm v0.3.15 every constant was unjudged, so `not_equals: MANUAL`
        // read as held whatever the field said).
        let manual = p(
            CompareOp::NotEquals,
            V::Constant {
                constant: "MANUAL".into(),
                value: Some(ros_launch_manifest_model::ConstantValue::Int(4)),
            },
        );
        assert_eq!(eval(&manual, 3, 4), Some(false), "the field is MANUAL");
        assert_eq!(eval(&manual, 3, 1), Some(true), "the field is not MANUAL");
    }

    #[test]
    fn a_level_reports_once_per_entry() {
        let mut l = Levels::default();
        l.enter("stopped", 10);
        l.enter("stopped", 20);
        assert_eq!(l.active["stopped"], 10);
        assert!(l.reported.insert(("stopped".into(), "/cmd".into())));
        assert!(!l.reported.insert(("stopped".into(), "/cmd".into())));
        l.leave("stopped");
        assert!(l.reported.insert(("stopped".into(), "/cmd".into())));
        for t in [0, 100, 200, 300, 400] {
            l.note_publish("/cmd", t * 1_000_000);
        }
        assert_eq!(l.silence_ns("/cmd"), 1_000_000_000);
    }

    /// #55 E2: two predicates on one field exclude each other only where no
    /// value meets both.
    #[test]
    fn predicates_exclude_only_where_no_value_meets_both() {
        use model::{CompareOp as Op, PredicateValueContract as V};
        let ex = |a: (Op, V), b: (Op, V)| {
            let p = |(op, value): (Op, V)| model::PredicateContract {
                field: "f".into(),
                op,
                value,
            };
            (
                excludes(&p(a.clone()), &p(b.clone())),
                excludes(&p(b), &p(a)),
            )
        };
        let both = |x: bool| (x, x);
        assert_eq!(ex((Op::Equals, V::Int(0)), (Op::Gt, V::Int(0))), both(true));
        assert_eq!(
            ex((Op::Equals, V::Int(0)), (Op::Le, V::Float(1.0))),
            both(false)
        );
        assert_eq!(
            ex((Op::Equals, V::Int(0)), (Op::Equals, V::Int(1))),
            both(true)
        );
        assert_eq!(
            ex((Op::Equals, V::Int(0)), (Op::NotEquals, V::Int(0))),
            both(true)
        );
        assert_eq!(ex((Op::Gt, V::Int(5)), (Op::Lt, V::Int(5))), both(true));
        assert_eq!(ex((Op::Ge, V::Int(5)), (Op::Le, V::Int(5))), both(false));
        assert_eq!(ex((Op::Gt, V::Int(5)), (Op::Gt, V::Int(9))), both(false));
        assert_eq!(
            ex((Op::NotEquals, V::Int(5)), (Op::Lt, V::Int(9))),
            both(false)
        );
        assert_eq!(
            ex((Op::Equals, V::Bool(true)), (Op::Equals, V::Bool(false))),
            both(true)
        );
        assert_eq!(
            ex(
                (Op::Equals, V::Str("A".into())),
                (Op::NotEquals, V::Str("A".into()))
            ),
            both(true)
        );
        // Kinds that do not compare (a number against a string, an order on
        // a string): unknown, so never excludes.
        assert_eq!(
            ex((Op::Equals, V::Int(0)), (Op::Lt, V::Str("A".into()))),
            both(false)
        );
        assert_eq!(
            ex((Op::Equals, V::Int(0)), (Op::Equals, V::Str("A".into()))),
            both(false)
        );
        // A value read from the launch tree is unknown: never excludes.
        let read = V::Read {
            read: "$(param x)".into(),
        };
        assert_eq!(ex((Op::Equals, V::Int(0)), (Op::Equals, read)), both(false));
    }

    /// #55 E2: two levels' commands can never hold together where, on one
    /// topic and one field both command, a predicate of each excludes the
    /// other's. Another topic or field each commands alone does not matter;
    /// predicates on different fields never exclude each other.
    #[test]
    fn commands_are_disjoint_on_one_shared_field() {
        use model::{CompareOp as Op, PredicateValueContract as V};
        let p = |field: &str, op: Op, v: i64| model::PredicateContract {
            field: field.into(),
            op,
            value: V::Int(v),
        };
        let level = |c: Vec<(&str, model::PredicateContract)>| {
            let mut w = super::super::view::ModeWatch::default();
            for (t, p) in c {
                w.commands.entry(t.to_string()).or_default().push(p);
            }
            w
        };
        // A topic only the upper level commands.
        let up = level(vec![
            ("/cmd", p("v", Op::Equals, 1)),
            ("/other", p("x", Op::Equals, 0)),
        ]);
        let down = level(vec![("/cmd", p("v", Op::Equals, 0))]);
        assert!(commands_disjoint(&up, &down));
        assert!(commands_disjoint(&down, &up));
        // A field both state the same predicate on, beside one that excludes.
        let up = level(vec![
            ("/cmd", p("v", Op::Equals, 1)),
            ("/cmd", p("gear", Op::Equals, 1)),
        ]);
        let down = level(vec![
            ("/cmd", p("v", Op::Equals, 0)),
            ("/cmd", p("gear", Op::Equals, 1)),
        ]);
        assert!(commands_disjoint(&up, &down));
        // Values that would exclude, on different fields: no shared field.
        let up = level(vec![("/cmd", p("v", Op::Equals, 1))]);
        let down = level(vec![("/cmd", p("gear", Op::Equals, 0))]);
        assert!(!commands_disjoint(&up, &down));
    }
}
