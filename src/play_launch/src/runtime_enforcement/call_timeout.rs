//! `on-timeout-runtime` (rlm register K52, since v0.3.67; play_launch #139):
//! what a client does once its timeout passes, judged by rlm's one
//! definition, `ros_launch_manifest_check::conformance::call_timeout_verdict`.
//!
//! Attempt k's timeout is at `send_k + timeout` on the client's monotonic
//! clock (rlm 4.3), so it is computed here, never a separate event. A send
//! made after an attempt's timeout, while attempts remain, is that call's
//! next attempt; a send made before it is another call, since a request
//! carries no mark of being a retry. So a retry sent before its attempt
//! timed out is not seen as one, and one sent after the timeout but before
//! the backoff is a violation.
//!
//! A `{ reaction: <chain> }` is judged against R, the route the walk
//! charged it, which the model carries (`OnTimeoutContract::route_ms`, rlm
//! v0.3.68, #187): no publish on the chain's outputs within
//! `[T_last, T_last + R]` is a violation. One within it does not make the
//! reaction hold, since nothing links a client's give-up to a later
//! publish.
//!
//! An output is linked back to the timeout (`traced`) when it carries the
//! `header.stamp` of a publish on the chain's input made by the client's
//! node at or after the last attempt's timeout, the pairing the engine
//! already judges an event chain's latency on (#187). That link is sound
//! only where every path of the client's node that publishes the chain's
//! input is released by the call, or an ordinary publish after the timeout
//! would read as the reaction ([`link_of`]). The model has no trigger that
//! says a path is released by the call's timeout (ros-contract #160), so
//! until it does no link is taken and the note names the path.
//!
//! What a run cannot show is left unverified, never passed: a late retry
//! without the client path's release jitter, a chain reaction with no R or
//! whose outputs did follow with no link to the timeout, and
//! `{ enters: <mode> }` (no topic carries the mode).

use ros_launch_manifest_check::conformance::{CallReaction, Verdict, call_timeout_verdict};

/// One client's `timeout` and `on_timeout`.
#[derive(Debug, Clone, PartialEq)]
pub struct OnTimeoutWatch {
    pub timeout_ms: f64,
    /// The tries in all, the first included.
    pub attempts: u32,
    pub backoff_ms: f64,
    pub reaction: CallReaction,
    /// R, ms: the route the walk charged a chain reaction. `None`: unknown.
    pub route_ms: Option<f64>,
    /// The chain reaction's output topics, whose publishes are its outputs.
    pub outputs: Vec<String>,
    /// The chain reaction's input topics, a publish on which by the
    /// client's node after the timeout starts the reaction (#187).
    pub inputs: Vec<String>,
    /// Why an output cannot be linked back to the timeout ([`link_of`]);
    /// `None` where it can.
    pub unlinked: Option<String>,
    /// ε, ms: the client path's stated release jitter (contract-semantics
    /// K52): a retry is due within `[T_k + backoff, T_k + backoff + ε]`.
    /// `None` where it is not stated, and a late retry is then unverified.
    /// Resolved by [`client_release_jitter_ms`].
    pub epsilon_ms: Option<f64>,
}

/// The client path's stated release jitter (K52, #346): the paths that send
/// on the client are those whose `output` names it. Each must be a timer
/// path that states its jitter; the largest is ε, the reading under which
/// no retry is judged late that some sending path could have released on
/// time. Any sending path with no stated jitter (another trigger, or a
/// timer that states none) leaves ε unstated, and none at all does too.
pub fn client_release_jitter_ms(
    sending_paths: impl IntoIterator<Item = Option<f64>>,
) -> Option<f64> {
    let mut eps: Option<f64> = None;
    for j in sending_paths {
        let j = j?;
        eps = Some(eps.map_or(j, |e| e.max(j)));
    }
    eps
}

/// One call: its attempts' sends and the responses taken to them, as
/// `CLOCK_MONOTONIC` ns.
#[derive(Debug, Clone, Default)]
pub struct Track {
    pub sends: Vec<u64>,
    /// The sequence numbers of `sends`, to pair a response with its call.
    pub seqs: Vec<i64>,
    pub responses: Vec<u64>,
}

/// What the run around a call supplies beyond its sends and responses.
/// A real run supplies none of these; rlm's traces do.
#[derive(Debug, Clone, Default)]
pub struct Evidence {
    /// The reaction chain's outputs, and those linked back to the timeout.
    pub outputs: Vec<u64>,
    pub traced: Vec<u64>,
    /// The route the walk charged the reaction, ms.
    pub route_ms: Option<f64>,
    /// The client path's release jitter, ms.
    pub epsilon_ms: Option<f64>,
}

/// A path of the client's node, for [`link_of`]: its name, the topics it
/// publishes, and whether the call releases it.
pub struct NodePath<'a> {
    pub name: &'a str,
    pub output: &'a [String],
    pub released_by_call: bool,
}

/// Why no output of a reaction chain can be linked back to the client's
/// timeout, or `None` when it can (#187): the client's node publishes one
/// of the chain's `inputs` on some path, and every path of it that does is
/// released by the call.
///
/// No trigger in the model says a path is released by a call's timeout
/// (ros-contract #160): a path triggered by the client endpoint runs on its
/// response, which a call that timed out did not get. So today every
/// caller passes `released_by_call: false`, and this names the path.
pub fn link_of<'a>(
    node: &str,
    inputs: &[String],
    paths: impl IntoIterator<Item = NodePath<'a>>,
) -> Option<String> {
    if inputs.is_empty() {
        return Some("the reaction chain's input is not in the model".into());
    }
    let mut publishing = 0;
    for p in paths {
        let Some(topic) = p.output.iter().find(|o| inputs.contains(o)) else {
            continue;
        };
        if !p.released_by_call {
            return Some(format!(
                "path '{}' of {node} publishes the chain's input {topic} without being released \
                 by the call, so a publish after the timeout is not known to be the reaction \
                 (no trigger states a call's timeout yet, ros-contract #160)",
                p.name
            ));
        }
        publishing += 1;
    }
    (publishing == 0).then(|| {
        format!(
            "no path of {node} publishes the chain's input ({})",
            inputs.join(", ")
        )
    })
}

/// A publish on a topic the reaction link reads: when, the stamp it carried
/// (packed), and its owning node's hash where known.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Stamped {
    pub ns: u64,
    pub stamp: Option<u64>,
    pub owner: Option<u64>,
}

/// The outputs linked back to the call's last timeout (#187): those at or
/// after it carrying the stamp of an input publish by the client's node
/// (`client`, its hash) at or after it. Nothing where the link is not
/// sound (`w.unlinked`) or no attempt was sent.
pub fn traced(
    w: &OnTimeoutWatch,
    t: &Track,
    client: u64,
    inputs: &[Stamped],
    outputs: &[Stamped],
) -> Vec<u64> {
    let (None, Some(k)) = (&w.unlinked, t.sends.len().checked_sub(1)) else {
        return Vec::new();
    };
    let t_last = t.timeout_ns(w, k);
    let started: std::collections::HashSet<u64> = inputs
        .iter()
        .filter(|i| i.ns >= t_last && i.owner == Some(client))
        .filter_map(|i| i.stamp)
        .collect();
    outputs
        .iter()
        .filter(|o| o.ns >= t_last && o.stamp.is_some_and(|s| started.contains(&s)))
        .map(|o| o.ns)
        .collect()
}

impl Track {
    /// Attempt k's timeout instant, ns.
    fn timeout_ns(&self, w: &OnTimeoutWatch, k: usize) -> u64 {
        self.sends[k] + (w.timeout_ms * 1e6) as u64
    }

    /// Whether a send at `at_ns` is this call's next attempt: attempts
    /// remain, and the last one timed out unanswered before it.
    pub fn takes_retry(&self, w: &OnTimeoutWatch, at_ns: u64) -> bool {
        let k = self.sends.len() - 1;
        self.sends.len() < w.attempts as usize
            && at_ns > self.timeout_ns(w, k)
            && !self.responses.iter().any(|&r| r > self.sends[k])
    }

    /// The latest instant after which nothing more can change the verdict:
    /// the last attempt's timeout, plus the backoff and jitter when attempts
    /// remain, plus the reaction's route.
    /// How long after the last attempt's timeout the first of `outputs`
    /// came, ms; `None` when none came after it. What a reader of an
    /// `on-timeout-runtime` needs to tell a reaction that came late from
    /// one whose outputs were never seen.
    pub fn next_output_after_timeout_ms(&self, w: &OnTimeoutWatch, outputs: &[u64]) -> Option<f64> {
        let t = self.timeout_ns(w, self.sends.len().checked_sub(1)?);
        outputs
            .iter()
            .filter(|&&o| o >= t)
            .min()
            .map(|&o| (o - t) as f64 / 1e6)
    }

    pub fn horizon_ns(&self, w: &OnTimeoutWatch, e: &Evidence) -> u64 {
        let k = self.sends.len() - 1;
        let mut ms = 0.0;
        if self.sends.len() < w.attempts as usize {
            ms += w.backoff_ms + e.epsilon_ms.unwrap_or(0.0);
        }
        ms += e.route_ms.unwrap_or(0.0);
        self.timeout_ns(w, k) + (ms * 1e6) as u64
    }

    /// rlm's verdict on the call as of `end_ns`, with the breach instant
    /// (ns) when violated. Instants are passed in ms from the first send.
    pub fn judge(&self, w: &OnTimeoutWatch, e: &Evidence, end_ns: u64) -> (Verdict, Option<u64>) {
        let first = self.sends[0];
        let ms = |ns: &u64| ns.saturating_sub(first) / 1_000_000;
        let rel = |v: &[u64]| v.iter().map(ms).collect::<Vec<_>>();
        let timeouts: Vec<u64> = (0..self.sends.len())
            .map(|k| ms(&self.timeout_ns(w, k)))
            .collect();
        let (verdict, breach_ms) = call_timeout_verdict(
            w.timeout_ms,
            w.attempts,
            w.backoff_ms,
            &w.reaction,
            &rel(&self.sends),
            &rel(&self.responses),
            &timeouts,
            &rel(&e.outputs),
            &rel(&e.traced),
            e.route_ms,
            e.epsilon_ms,
            ms(&end_ns),
        );
        (verdict, breach_ms.map(|b| first + (b * 1e6) as u64))
    }
}

/// Why a call ended unverified, for the note.
pub fn why_unverified(w: &OnTimeoutWatch, t: &Track) -> String {
    let answered = !t.responses.is_empty();
    match (&w.reaction, answered) {
        (_, true) => "a late retry cannot be told without the client path's release jitter".into(),
        (CallReaction::Mode(_), _) => "the mode it enters is carried by no topic".into(),
        (CallReaction::Chain(_), _) if t.sends.len() >= w.attempts as usize => {
            if w.route_ms.is_none() || w.outputs.is_empty() {
                "its reaction's route, or the chain's outputs, are not in the model".into()
            } else if let Some(why) = &w.unlinked {
                format!(
                    "its reaction chain published in time, but no output can be linked back to \
                     the timeout: {why}"
                )
            } else {
                "its reaction chain published in time, but no output carried the stamp of an \
                 input its client's node published after the timeout"
                    .into()
            }
        }
        _ => "a retry's timing cannot be told without the client path's release jitter".into(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_client_release_jitter_is_the_largest_stated_and_none_if_any_is_unstated() {
        assert_eq!(client_release_jitter_ms([]), None);
        assert_eq!(client_release_jitter_ms([Some(2.0), Some(3.0)]), Some(3.0));
        assert_eq!(client_release_jitter_ms([Some(2.0), None]), None);
    }

    const MS: u64 = 1_000_000;

    /// #187: the link is taken only where every path of the client's node
    /// that publishes the chain's input is released by the call.
    #[test]
    fn a_link_needs_every_input_publishing_path_released_by_the_call() {
        let go = vec!["/go".to_string()];
        let other = vec!["/other".to_string()];
        let path = |name, output, released_by_call| NodePath {
            name,
            output,
            released_by_call,
        };
        assert_eq!(
            link_of(
                "/c",
                &go,
                [path("give_up", &go, true), path("x", &other, false)]
            ),
            None
        );
        let why = link_of(
            "/c",
            &go,
            [path("give_up", &go, true), path("tick", &go, false)],
        )
        .unwrap();
        assert!(
            why.contains("path 'tick' of /c") && why.contains("#160"),
            "{why}"
        );
        assert!(
            link_of("/c", &go, [path("x", &other, false)])
                .unwrap()
                .contains("no path of /c publishes")
        );
        assert!(link_of("/c", &[], []).unwrap().contains("not in the model"));
    }

    /// #187: the outputs linked back to the last timeout, and only those.
    #[test]
    fn traced_outputs_carry_an_input_stamp_from_after_the_timeout() {
        let mut w = watch(1, CallReaction::Chain("stop".into()));
        let t = Track {
            sends: vec![100 * MS],
            seqs: vec![0],
            responses: Vec::new(),
        };
        let at = |ms: u64, stamp: u64, owner: u64| Stamped {
            ns: ms * MS,
            stamp: Some(stamp),
            owner: Some(owner),
        };
        // The timeout is at 110 ms; the client's node is 1.
        let inputs = [at(105, 1, 1), at(112, 2, 1), at(113, 3, 2)];
        let outputs = [at(115, 1, 0), at(116, 2, 0), at(117, 3, 0), at(118, 9, 0)];
        assert_eq!(traced(&w, &t, 1, &inputs, &outputs), vec![116 * MS]);
        w.unlinked = Some("no".into());
        assert!(traced(&w, &t, 1, &inputs, &outputs).is_empty());
    }

    fn watch(attempts: u32, reaction: CallReaction) -> OnTimeoutWatch {
        OnTimeoutWatch {
            epsilon_ms: None,
            timeout_ms: 10.0,
            attempts,
            backoff_ms: 5.0,
            reaction,
            route_ms: None,
            outputs: Vec::new(),
            inputs: Vec::new(),
            unlinked: None,
        }
    }

    /// #368: the first output at or after the last attempt's timeout, ms
    /// after it; outputs before it don't count, and none after is `None`.
    #[test]
    fn the_next_output_is_timed_from_the_last_attempts_timeout() {
        let w = watch(1, CallReaction::None);
        let t = Track {
            sends: vec![100 * MS],
            seqs: vec![1],
            responses: Vec::new(),
        };
        // Timeout at 110 ms.
        assert_eq!(
            t.next_output_after_timeout_ms(&w, &[105 * MS, 133 * MS, 125 * MS]),
            Some(15.0)
        );
        assert_eq!(t.next_output_after_timeout_ms(&w, &[105 * MS]), None);
        assert_eq!(t.next_output_after_timeout_ms(&w, &[]), None);
    }

    #[test]
    fn a_retry_is_a_send_after_the_timeout_and_one_before_it_is_another_call() {
        let w = watch(2, CallReaction::None);
        let t = Track {
            sends: vec![100 * MS],
            seqs: vec![1],
            responses: vec![],
        };
        assert!(
            !t.takes_retry(&w, 105 * MS),
            "before the timeout: another call"
        );
        assert!(t.takes_retry(&w, 112 * MS));
        let answered = Track {
            responses: vec![104 * MS],
            ..t.clone()
        };
        assert!(
            !answered.takes_retry(&w, 112 * MS),
            "an answered call takes no retry"
        );
    }

    #[test]
    fn an_early_retry_is_violated_at_its_send() {
        let w = watch(2, CallReaction::None);
        let t = Track {
            sends: vec![100 * MS, 112 * MS],
            seqs: vec![1, 2],
            responses: vec![],
        };
        let (v, breach) = t.judge(&w, &Evidence::default(), 130 * MS);
        assert_eq!(v, Verdict::Violated);
        assert_eq!(breach, Some(112 * MS));
    }

    #[test]
    fn a_reaction_chain_on_a_real_run_is_unverified_never_passed() {
        let w = watch(1, CallReaction::Chain("stop".into()));
        let t = Track {
            sends: vec![100 * MS],
            seqs: vec![1],
            responses: vec![],
        };
        let (v, _) = t.judge(&w, &Evidence::default(), 500 * MS);
        assert_eq!(v, Verdict::Unverified);
        assert!(why_unverified(&w, &t).contains("route"));
        let answered = Track {
            responses: vec![105 * MS],
            ..t
        };
        assert_eq!(
            answered.judge(&w, &Evidence::default(), 500 * MS).0,
            Verdict::Holds
        );
    }
}
