//! Every bounded verdict on the bounded-check domain, as a case for rlm's
//! Lean checker (#34): `answer_sound` then ties the engine's numbers to the
//! proof.
//!
//! The cases are written as JSON Lines, rlm's `rta-check` format (version 1),
//! to `$RTA_CHECK_CASES` when set. With `$RTA_CHECK` naming the executable
//! (`lake exe rta-check`, built in rlm's `proofs/`), each case is checked and
//! every claim must be answered `bounded`. Without it the test says it was
//! not checked: `just test-lean-rta` runs it with the executable.

mod common;

use common::domain;
use ros_launch_rt_engine::{
    analyse,
    certificate::{CaseExt, Premises, Producer, REnds, case, ix},
};
use std::io::Write;

/// The case's line as ros-contract's certificate crate writes it, `Err`
/// where the crate refuses it or reads it back as another case (#31).
fn line<T: ros_launch_rt_engine::cert_line::CertLine>(c: &T) -> Result<String, String> {
    ros_launch_rt_engine::cert_line::round_trip(c)
}

/// rlm's checker's answers, one per claim, in order.
fn ask(exe: &str, input: String) -> Vec<serde_json::Value> {
    let mut child = std::process::Command::new(exe)
        .stdin(std::process::Stdio::piped())
        .stdout(std::process::Stdio::piped())
        .spawn()
        .unwrap_or_else(|e| panic!("{exe}: {e}"));
    // Written from a thread: the checker answers as it reads, and a pipe
    // left unread would stop both sides.
    let mut stdin = child.stdin.take().unwrap();
    let writer = std::thread::spawn(move || stdin.write_all(input.as_bytes()));
    let out = child.wait_with_output().unwrap();
    writer.join().unwrap().unwrap();
    let text = String::from_utf8_lossy(&out.stdout);
    // Which checkout and tag the checker was built from, so that a format
    // it does not know names the checker, not the case.
    let from = std::env::var("RTA_CHECK_FROM").unwrap_or_else(|_| "unstated".into());
    assert!(
        out.status.success(),
        "{exe} (from {from}) failed to decode a case: {text}"
    );
    text.lines()
        .map(|l| serde_json::from_str(l).unwrap_or_else(|e| panic!("{l}: {e}")))
        .collect()
}

#[test]
fn every_bounded_verdict_is_a_case_the_lean_checker_accepts() {
    let mut lines = Vec::new();
    let (mut claims, mut other) = (0, 0);
    for (n, core) in domain().iter().enumerate() {
        let verdicts = analyse(std::slice::from_ref(core)).verdicts.remove(0);
        let producer = Producer {
            name: "ros-launch-rt-engine".into(),
            version: env!("CARGO_PKG_VERSION").into(),
        };
        // The domain is synthetic: nothing throttles it, and its callbacks
        // wait for nothing but their next release.
        let premises = Premises {
            budgeted: false,
            suspends: false,
        };
        match case(
            core,
            &verdicts,
            &format!("bounded-{n:04}"),
            producer,
            premises,
        ) {
            Ok(c) => {
                claims += c.claims.len();
                lines.push(line(&c).unwrap());
            }
            Err(e) => {
                other += 1;
                eprintln!("bounded-{n:04}: {e:?}");
            }
        }
    }
    eprintln!("{} cases, {claims} claims", lines.len());
    assert_eq!(other, 0, "every other system of the domain fits the model");
    assert!(claims > 0);
    let input = lines.join("\n") + "\n";
    if let Ok(path) = std::env::var("RTA_CHECK_CASES") {
        std::fs::write(&path, &input).unwrap();
    }
    let Ok(exe) = std::env::var("RTA_CHECK") else {
        eprintln!(
            "SKIP: lean-rta: $RTA_CHECK names no rta-check executable, so the {claims} \
             claims were written and not checked"
        );
        return;
    };
    let answers = ask(&exe, input);
    let rejected: Vec<&serde_json::Value> = answers
        .iter()
        .filter(|a| a["answer"] != "bounded")
        .collect();
    eprintln!(
        "lean-rta: {} of {} claims bounded",
        answers.len() - rejected.len(),
        answers.len()
    );
    assert_eq!(answers.len(), claims, "one answer per claim");
    assert!(
        rejected.is_empty(),
        "claims the proof does not back: {rejected:#?}"
    );
}

/// A lock under a priority ceiling, held as long as the section the core
/// charges as blocking, leaves every claim accepted. Control: held one
/// nanosecond longer, each claim whose blocking is that section alone is
/// refused.
#[test]
fn a_ceiling_lock_charged_as_blocking_is_a_case_the_lean_checker_accepts() {
    use ros_launch_rt_engine::Fact;
    let mut cases = Vec::new();
    for (n, core) in domain().iter().enumerate() {
        let Some(&Fact::Known(section)) = core.blocking.first().map(|b| &b.longest) else {
            continue;
        };
        let verdicts = analyse(std::slice::from_ref(core)).verdicts.remove(0);
        let producer = Producer {
            name: "ros-launch-rt-engine".into(),
            version: env!("CARGO_PKG_VERSION").into(),
        };
        let premises = Premises {
            budgeted: false,
            suspends: false,
        };
        let c = case(core, &verdicts, &format!("lock-{n:04}"), producer, premises).unwrap();
        let takers: Vec<usize> = (0..c.facts.tasks.len()).collect();
        cases.push((
            section,
            c.clone().with_ceiling_lock(section, &takers),
            c.with_ceiling_lock(section + 1, &takers),
        ));
    }
    let claims: usize = cases.iter().map(|(_, c, _)| c.claims.len()).sum();
    assert!(claims > 0);
    let input = |longer: bool| {
        cases
            .iter()
            .map(|(_, c, l)| line(if longer { l } else { c }).unwrap() + "\n")
            .collect::<String>()
    };
    let (exact, longer) = (input(false), input(true));
    let Ok(exe) = std::env::var("RTA_CHECK") else {
        eprintln!("SKIP: lean-rta: $RTA_CHECK names no rta-check executable (ceiling lock)");
        return;
    };
    let answers = ask(&exe, exact);
    assert_eq!(answers.len(), claims, "one answer per claim");
    let rejected: Vec<_> = answers
        .iter()
        .filter(|a| a["answer"] != "bounded")
        .collect();
    assert!(rejected.is_empty(), "{rejected:#?}");

    let answers = ask(&exe, longer);
    assert_eq!(answers.len(), claims, "one answer per claim");
    let mut refused = 0;
    let of = cases
        .iter()
        .flat_map(|(s, c, _)| c.claims.iter().map(move |k| (s, k)));
    for ((section, claim), answer) in of.zip(&answers) {
        if claim.found.blocking == *section {
            assert_ne!(answer["answer"], "bounded", "{claim:?}: {answer}");
            refused += 1;
        }
    }
    assert!(refused > 0);
    eprintln!("lean-rta: ceiling lock: {claims} claims bounded; {refused} refused 1 ns longer");
}

/// #161: a load of several windows, stated by the one window that gives the
/// same bound, is a case rlm's Lean checker accepts.
#[test]
fn a_load_of_several_windows_is_a_case_the_lean_checker_accepts() {
    use ros_launch_rt_engine::{Arrival, Callback, Core, Dispatch, Fact, Load, Release, Thread};
    let pair = |cost: u64, period: u64| {
        (
            cost,
            Arrival {
                period,
                jitter: period - cost,
            },
        )
    };
    let core = Core {
        threads: vec![Thread {
            name: "long".into(),
            priority: 1,
            dispatch: Dispatch::AnyOrder,
            callbacks: vec![Callback {
                tail: 0,
                name: "long.cb".into(),
                cost: Fact::Known(30_000),
                best: None,
                releases: vec![Release::Every(Fact::Known(Arrival {
                    period: 200_000,
                    jitter: 0,
                }))],
                rank: 0,
            }],
            missing: Vec::new(),
        }],
        loads: vec![Load {
            name: "middleware".into(),
            above: None,
            work: Fact::Known(pair(1_666, 10_000)),
            also: vec![pair(3_882, 100_000)],
            after: None,
        }],
        ..Default::default()
    };
    let verdicts = analyse(std::slice::from_ref(&core)).verdicts.remove(0);
    let producer = Producer {
        name: "ros-launch-rt-engine".into(),
        version: env!("CARGO_PKG_VERSION").into(),
    };
    let premises = Premises {
        budgeted: false,
        suspends: false,
    };
    let c = case(&core, &verdicts, "windows", producer, premises).expect("one window fits");
    let Ok(exe) = std::env::var("RTA_CHECK") else {
        eprintln!("SKIP: lean-rta: $RTA_CHECK names no rta-check executable (several windows)");
        return;
    };
    let mut child = std::process::Command::new(&exe)
        .stdin(std::process::Stdio::piped())
        .stdout(std::process::Stdio::piped())
        .spawn()
        .unwrap();
    child
        .stdin
        .take()
        .unwrap()
        .write_all((line(&c).unwrap() + "\n").as_bytes())
        .unwrap();
    let out = child.wait_with_output().unwrap();
    let text = String::from_utf8_lossy(&out.stdout);
    assert!(out.status.success(), "{text}");
    assert_eq!(text.lines().count(), c.claims.len(), "{text}");
    assert!(text.lines().all(|l| l.contains("\"bounded\"")), "{text}");
    eprintln!(
        "lean-rta: several windows: {} claim(s) bounded",
        c.claims.len()
    );
}

/// Threads that run their callbacks by rank, alone or beside another thread:
/// every bounded verdict is a claim the checker accepts (realization map R8).
///
/// Two controls: each claim one nanosecond lower, of which the checker must
/// refuse some; and each case without the callback that may already be
/// running in a claim's `blocking`, all of which it must refuse.
#[test]
fn ranked_callbacks_are_cases_the_lean_checker_accepts() {
    use ros_launch_rt_engine::{Dispatch, Fact};
    let mut cores = Vec::new();
    let one: Vec<(u64, u64, u64)> = [1, 2, 3]
        .iter()
        .flat_map(|&c| [(c, 8, 0), (c, 12, 2), (c, 20, 1)])
        .collect();
    for &a in &one {
        for &b in &one {
            for ranks in [[2, 1, 0], [1, 1, 0], [2, 1, 1], [0, 0, 0]] {
                for third in [None, Some((2, 30, 0))] {
                    for beside in [None, Some(9), Some(1)] {
                        let mut box_ = common::thread("box", 5, 1, 1, 0);
                        box_.dispatch = Dispatch::Ranked;
                        box_.callbacks = [Some(a), Some(b), third]
                            .into_iter()
                            .flatten()
                            .zip(ranks)
                            .enumerate()
                            .map(|(n, ((c, p, j), rank))| {
                                let mut cb = common::thread("box", 5, c, p, j).callbacks.remove(0);
                                cb.name = format!("box/{n}");
                                cb.rank = rank;
                                cb
                            })
                            .collect();
                        let mut core = ros_launch_rt_engine::Core {
                            threads: vec![box_],
                            ..Default::default()
                        };
                        if let Some(priority) = beside {
                            core.threads
                                .push(common::thread("other", priority, 1, 10, 0));
                        }
                        cores.push(core);
                    }
                }
            }
        }
    }
    let (mut right, mut lower, mut unblocked) = (vec![], vec![], vec![]);
    for (n, core) in cores.iter().enumerate() {
        let verdicts = analyse(std::slice::from_ref(core)).verdicts.remove(0);
        let c = case(
            core,
            &verdicts,
            &format!("ranked-{n:04}"),
            Producer {
                name: "ros-launch-rt-engine".into(),
                version: env!("CARGO_PKG_VERSION").into(),
            },
            Premises {
                budgeted: false,
                suspends: false,
            },
        )
        .unwrap_or_else(|e| panic!("{core:?}: {e:?}"));
        let mut less = c.clone();
        less.claims.iter_mut().for_each(|c| c.r -= 1);
        let mut bare = c.clone();
        bare.claims.retain(|c| c.found.blocking > 0);
        bare.claims.iter_mut().for_each(|c| c.found.blocking = 0);
        for (case, to) in [(c, &mut right), (less, &mut lower), (bare, &mut unblocked)] {
            if !case.claims.is_empty() {
                to.push(case);
            }
        }
        assert!(
            core.threads[0]
                .callbacks
                .iter()
                .all(|c| matches!(c.cost, Fact::Known(_)))
        );
    }
    let claims = |cases: &[ros_launch_rt_engine::certificate::Case]| -> usize {
        cases.iter().map(|c| c.claims.len()).sum()
    };
    let total = claims(&right);
    assert!(total > 1000 && claims(&unblocked) > 100, "{total}");
    let Ok(exe) = std::env::var("RTA_CHECK") else {
        eprintln!("SKIP: lean-rta: $RTA_CHECK names no rta-check executable; {total} not checked");
        return;
    };
    let bounded = |cases: &[ros_launch_rt_engine::certificate::Case]| {
        let lines: Vec<String> = cases.iter().map(|c| line(c).unwrap()).collect();
        let answers = ask(&exe, lines.join("\n") + "\n");
        assert_eq!(answers.len(), claims(cases));
        answers.iter().filter(|a| a["answer"] == "bounded").count()
    };
    let (all, less, bare) = (bounded(&right), bounded(&lower), bounded(&unblocked));
    eprintln!(
        "lean-rta: ranked: {all} of {total} claims bounded; one nanosecond lower {less}; \
         without the callback that is running {bare} of {}",
        claims(&unblocked)
    );
    assert_eq!(all, total);
    assert!(less < total);
    assert_eq!(bare, 0);
}

/// #234: callbacks that messages release, stated by a period and a jitter.
/// rlm's Lean checker accepts each claim the writer keeps and refuses each it
/// drops, so none is dropped that could be stated.
#[test]
fn claims_beside_messages_are_kept_exactly_where_the_lean_checker_accepts_them() {
    use ros_launch_rt_engine::{Arrival, Callback, Core, Dispatch, Fact, Release, Thread};
    let mut x: u64 = 88_172_645_463_325_252;
    let mut below = |n: u64| {
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        x % n
    };
    let (mut lines, mut kept) = (Vec::new(), Vec::new());
    let mut dropped = 0;
    for n in 0..3_000 {
        let thread = |name: &str, priority: u64, cost: u64, release: Release| Thread {
            name: name.into(),
            priority: priority as i32,
            dispatch: Dispatch::AnyOrder,
            callbacks: vec![Callback {
                tail: 0,
                name: name.into(),
                cost: Fact::Known(cost),
                best: None,
                releases: vec![release],
                rank: 0,
            }],
            missing: Vec::new(),
        };
        let every = |period, jitter| Release::Every(Fact::Known(Arrival { period, jitter }));
        let after = |by: &str, transit| Release::After {
            callback: by.into(),
            transit: Fact::Known(transit),
        };
        let (p, q) = (20 + below(80), 10 + below(100));
        let threads = [
            thread("a", below(5), 1 + below(p / 4), every(p, below(p))),
            thread("b", below(5), 1 + below(p / 3), after("a", below(6))),
            thread("c", below(5), 1 + below(p / 3), after("b", below(6))),
            thread("d", below(5), 1 + below(q / 3), every(q, below(q))),
        ];
        let mut cores = vec![Core::default(), Core::default()];
        for t in threads {
            cores[usize::from(below(4) == 0)].threads.push(t);
        }
        let found = analyse(&cores);
        for (k, core) in cores.iter().enumerate() {
            let producer = Producer {
                name: "ros-launch-rt-engine".into(),
                version: env!("CARGO_PKG_VERSION").into(),
            };
            let premises = Premises {
                budgeted: false,
                suspends: false,
            };
            let id = format!("message-{n}-{k}");
            // Refused where a sender is overloaded: its message has no jitter.
            let Ok(all) = case(
                &found.stated(core),
                &found.verdicts[k],
                &id,
                producer,
                premises,
            ) else {
                continue;
            };
            let out = all.clone().drop_unstated();
            dropped += out.len();
            kept.extend(all.claims.iter().map(|c| !out.contains(&ix(c.task))));
            lines.push(line(&all).unwrap());
        }
    }
    eprintln!("{} claims beside messages, {dropped} dropped", kept.len());
    // Since claims are judged over the least busy period where they are not
    // one themselves (#492), fewer are dropped: 858 of 11891 here.
    assert!(dropped > 500 && kept.len() > 5_000, "neither is rare");
    let Ok(exe) = std::env::var("RTA_CHECK") else {
        eprintln!("SKIP: lean-rta: $RTA_CHECK names no rta-check executable (messages)");
        return;
    };
    let answers = ask(&exe, lines.join("\n") + "\n");
    assert_eq!(answers.len(), kept.len(), "one answer per claim");
    for (a, kept) in answers.iter().zip(&kept) {
        assert_eq!(a["answer"] == "bounded", *kept, "{a}");
    }
    eprintln!("lean-rta: {} claims beside messages agree", kept.len());
}

/// #234: the executor's tail (rlm format 4, `r_ends: "callback"`). Each
/// system of the domain with a tail of 1 on its first thread's callback:
/// every bounded verdict is a claim the checker answers `bounded`. As a
/// control, the claims of the same systems analysed without the tail, stated
/// with it, are refused where the tail moves the bound past what the proof
/// gives: the checker charges the tail, so a bound that left it out is not
/// backed. Not all of them: judged over the busy period with the tail (#492),
/// a window found without it often still holds the claimed job's end (1305
/// of 4216 refused).
#[test]
fn a_tail_is_a_case_the_lean_checker_accepts_and_a_bound_without_it_is_refused() {
    let producer = || Producer {
        name: "ros-launch-rt-engine".into(),
        version: env!("CARGO_PKG_VERSION").into(),
    };
    let premises = Premises {
        budgeted: false,
        suspends: false,
    };
    let (mut lines, mut control) = (Vec::new(), Vec::new());
    let (mut claims, mut moved) = (0, 0);
    for (n, core) in domain().iter().enumerate() {
        let mut tailed = core.clone();
        tailed.threads[0].callbacks[0].tail = 1;
        let with = analyse(std::slice::from_ref(&tailed)).verdicts.remove(0);
        let without = analyse(std::slice::from_ref(core)).verdicts.remove(0);
        let Ok(c) = case(
            &tailed,
            &with,
            &format!("tail-{n:04}"),
            producer(),
            premises,
        ) else {
            continue;
        };
        assert_eq!(c.format, 4);
        assert_eq!(c.r_ends, Some(REnds::Callback));
        claims += c.claims.len();
        lines.push(line(&c).unwrap());
        // The same facts, the bounds found without the tail.
        if let Ok(mut c) = case(
            &tailed,
            &without,
            &format!("untailed-{n:04}"),
            producer(),
            premises,
        ) {
            let tighter = |claim: &ros_launch_rt_engine::certificate::Claim| {
                with.iter().any(|v| {
                    matches!((&v.outcome, without.iter().find(|w| w.callback == v.callback)),
                        (ros_launch_rt_engine::Outcome::Bounded(a), Some(w))
                            if matches!(w.outcome, ros_launch_rt_engine::Outcome::Bounded(b) if b < *a)
                            && claim.r == match w.outcome { ros_launch_rt_engine::Outcome::Bounded(b) => b, _ => 0 })
                })
            };
            c.claims.retain(tighter);
            moved += c.claims.len();
            if !c.claims.is_empty() {
                control.push(line(&c).unwrap());
            }
        }
    }
    eprintln!(
        "{} tail cases, {claims} claims; {moved} claims the tail moves",
        lines.len()
    );
    assert!(claims > 0 && moved > 0);
    let Ok(exe) = std::env::var("RTA_CHECK") else {
        eprintln!("SKIP: lean-rta: $RTA_CHECK names no rta-check executable");
        return;
    };
    let answers = ask(&exe, lines.join("\n") + "\n");
    assert_eq!(answers.len(), claims, "one answer per claim");
    let rejected: Vec<_> = answers
        .iter()
        .filter(|a| a["answer"] != "bounded")
        .collect();
    assert!(
        rejected.is_empty(),
        "tail claims the proof does not back: {rejected:#?}"
    );
    let answers = ask(&exe, control.join("\n") + "\n");
    let accepted = answers.iter().filter(|a| a["answer"] == "bounded").count();
    eprintln!(
        "lean-rta: {} of {} bounds found without the tail refused",
        answers.len() - accepted,
        answers.len()
    );
    assert!(
        accepted < answers.len(),
        "a bound that leaves the tail out was never refused"
    );
}

/// #234, format 5: on the message domain above, each callback a message
/// releases is stated `releases: "unproved"`. The claims on a level more
/// urgent than all of them must be answered `bounded` where the format-1
/// case's were; as a control, the same case with every claim kept must
/// answer each cut claim `unanalysable` (releases). The cut claims, in the
/// `-given` twin, keep the format-1 answers.
#[test]
fn a_claim_above_every_message_is_judged_and_one_beside_a_message_is_not() {
    use ros_launch_rt_engine::{Arrival, Callback, Core, Dispatch, Fact, Release, Thread};
    let mut x: u64 = 0x9e37_79b9_7f4a_7c15;
    let mut below = |n: u64| {
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        x % n
    };
    let (mut split, mut control) = (Vec::new(), Vec::new());
    let (mut above, mut cut) = (0usize, 0usize);
    for n in 0..1_000 {
        let thread = |name: &str, priority: u64, cost: u64, release: Release| Thread {
            name: name.into(),
            priority: priority as i32,
            dispatch: Dispatch::AnyOrder,
            callbacks: vec![Callback {
                tail: 0,
                name: name.into(),
                cost: Fact::Known(cost),
                best: None,
                releases: vec![release],
                rank: 0,
            }],
            missing: Vec::new(),
        };
        let every = |period, jitter| Release::Every(Fact::Known(Arrival { period, jitter }));
        let after = |by: &str, transit| Release::After {
            callback: by.into(),
            transit: Fact::Known(transit),
        };
        let p = 20 + below(80);
        let core = Core {
            threads: vec![
                thread("t", below(5), 1 + below(p / 4), every(p, below(p / 4))),
                thread("m", below(5), 1 + below(p / 4), after("t", below(6))),
                thread("u", below(5), 1 + below(p / 4), every(2 * p, 0)),
            ],
            ..Default::default()
        };
        let found = analyse(std::slice::from_ref(&core));
        let stated = found.stated(&core);
        let producer = || Producer {
            name: "ros-launch-rt-engine".into(),
            version: env!("CARGO_PKG_VERSION").into(),
        };
        let premises = Premises {
            budgeted: false,
            suspends: false,
        };
        let Ok(mut all) = case(
            &stated,
            &found.verdicts[0],
            &format!("rel-{n}"),
            producer(),
            premises,
        ) else {
            continue;
        };
        // Only what format 1 accepts arithmetically: the rest is another test's.
        all.drop_unstated();
        if all.claims.is_empty() {
            continue;
        }
        // Task 1 is `m`, the one a message releases.
        let (proof, given) = all.clone().split_releases(&[1]);
        assert_eq!(proof.format, 5);
        above += proof.claims.len();
        cut += given.as_ref().map_or(0, |g| g.claims.len());
        split.push(line(&proof).unwrap());
        if let Some(g) = given {
            assert_eq!(g.id, format!("rel-{n}-given"), "the twin says it is given");
            split.push(line(&g).unwrap());
        }
        // The control: every claim in the format-5 case.
        let mut full = proof.clone();
        full.id = format!("rel-{n}-full");
        full.claims = all.claims.clone();
        control.push((line(&full).unwrap(), full));
    }
    eprintln!("{above} claims above every message, {cut} cut");
    assert!(above > 100 && cut > 100, "neither is rare");
    let Ok(exe) = std::env::var("RTA_CHECK") else {
        eprintln!("SKIP: lean-rta: $RTA_CHECK names no rta-check executable (releases)");
        return;
    };
    let answers = ask(&exe, split.join("\n") + "\n");
    assert_eq!(answers.len(), above + cut, "one answer per claim");
    let refused: Vec<_> = answers
        .iter()
        .filter(|a| a["answer"] != "bounded")
        .collect();
    assert!(refused.is_empty(), "{refused:#?}");
    let lines: Vec<String> = control.iter().map(|(l, _)| l.clone()).collect();
    let answers = ask(&exe, lines.join("\n") + "\n");
    let (mut judged, mut refused) = (0, 0);
    let mut i = 0;
    for (_, full) in &control {
        let level = |t: usize| full.facts.tasks[t].level;
        for c in &full.claims {
            let a = &answers[i];
            i += 1;
            if level(ix(c.task)) < level(1) {
                assert_eq!(a["answer"], "bounded", "{a}");
                judged += 1;
            } else {
                assert!(a["answer"].to_string().contains("releases"), "{a}");
                refused += 1;
            }
        }
    }
    eprintln!(
        "lean-rta: releases: {judged} judged above every message, {refused} refused beside one"
    );
}

/// ros-contract #232: a level holding rclcpp's executor running several
/// callbacks, or two threads of several callbacks that take turns, is stated
/// at one rank, with `waits: true` on the rclcpp thread's callbacks. Such a
/// level was refused (`SeveralCallbacks`, `RanksInTie`). The engine's figure
/// is proved only where the checker answers it `bounded`; where the
/// pass-counting bound is looser, it is refused, and the bound play_launch
/// reports stays bounded. Prints how many are proved and, for the refused,
/// how much more than the engine's figure the checker accepts.
#[test]
fn levels_that_were_refused_are_stated_and_proved_where_the_checker_answers() {
    use ros_launch_rt_engine::{
        Arrival, Callback, Core, Dispatch, Fact, Outcome, Release, Thread, simulate::Random,
    };
    let mut cases = Vec::new();
    for seed in 0..3_000u64 {
        let mut r = Random::new(seed);
        let threads: Vec<Thread> = (0..1 + r.below(3))
            .map(|t| Thread {
                name: format!("t{t}"),
                priority: 1 + r.below(2) as i32,
                dispatch: [Dispatch::AnyOrder, Dispatch::Ranked][r.below(2) as usize],
                callbacks: (0..1 + r.below(3))
                    .map(|c| {
                        let period = [20, 50, 100, 200][r.below(4) as usize] * 100;
                        let cost = 1 + r.below(period / 8);
                        Callback {
                            name: format!("t{t}/c{c}"),
                            cost: Fact::Known(cost),
                            best: Some(cost),
                            tail: 0,
                            rank: r.below(3) as i64,
                            releases: vec![Release::Every(Fact::Known(Arrival {
                                period,
                                jitter: r.below(2) * r.below(period),
                            }))],
                        }
                    })
                    .collect(),
                missing: vec![],
            })
            .collect();
        // Only the levels that used to be refused.
        let was_refused = threads.iter().any(|t| {
            let level: Vec<&Thread> = threads
                .iter()
                .filter(|o| o.priority == t.priority)
                .collect();
            (t.dispatch != Dispatch::Ranked && t.callbacks.len() > 1)
                || level.iter().filter(|o| o.callbacks.len() > 1).count() >= 2
        });
        if !was_refused {
            continue;
        }
        let core = Core {
            threads,
            ..Default::default()
        };
        let verdicts = analyse(std::slice::from_ref(&core)).verdicts.remove(0);
        if !verdicts
            .iter()
            .any(|v| matches!(v.outcome, Outcome::Bounded(_)))
        {
            continue;
        }
        let c = case(
            &core,
            &verdicts,
            &format!("level-{seed:04}"),
            Producer {
                name: "ros-launch-rt-engine".into(),
                version: env!("CARGO_PKG_VERSION").into(),
            },
            Premises {
                budgeted: false,
                suspends: false,
            },
        )
        .unwrap_or_else(|e| panic!("seed {seed}: {e:?}"));
        line(&c).unwrap();
        cases.push(c);
    }
    let claims: usize = cases.iter().map(|c| c.claims.len()).sum();
    assert!(
        cases.len() > 500 && claims > 1000,
        "{} cases, {claims} claims",
        cases.len()
    );
    let Ok(exe) = std::env::var("RTA_CHECK") else {
        eprintln!("SKIP: lean-rta: $RTA_CHECK names no rta-check executable; {claims} not checked");
        return;
    };
    let answer = |cases: &[ros_launch_rt_engine::certificate::Case]| -> Vec<bool> {
        let lines: Vec<String> = cases.iter().map(|c| line(c).unwrap()).collect();
        let answers = ask(&exe, lines.join("\n") + "\n");
        assert_eq!(
            answers.len(),
            cases.iter().map(|c| c.claims.len()).sum::<usize>()
        );
        answers.iter().map(|a| a["answer"] == "bounded").collect()
    };
    let first = answer(&cases);
    let proved = first.iter().filter(|&&b| b).count();
    // For each refused claim, the least multiple of the engine's figure the
    // checker accepts, on a doubling then halving search.
    let mut refused: Vec<(usize, usize)> = Vec::new();
    let mut k = 0;
    for (ci, c) in cases.iter().enumerate() {
        for cl in 0..c.claims.len() {
            if !first[k] {
                refused.push((ci, cl));
            }
            k += 1;
        }
    }
    let mut factors: Vec<f64> = Vec::new();
    for factor in [1.1, 1.25, 1.5, 2.0, 3.0, 5.0, 10.0] {
        if refused.is_empty() {
            break;
        }
        let asked: Vec<_> = refused
            .iter()
            .map(|&(ci, cl)| {
                let mut one = cases[ci].clone();
                let mut claim = one.claims[cl].clone();
                claim.r = (claim.r as f64 * factor).ceil() as u64;
                one.claims = vec![claim];
                one
            })
            .collect();
        let got = answer(&asked);
        let mut still = Vec::new();
        for (i, ok) in got.into_iter().enumerate() {
            if ok {
                factors.push(factor);
            } else {
                still.push(refused[i]);
            }
        }
        refused = still;
    }
    factors.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let median = factors.get(factors.len() / 2).copied().unwrap_or(1.0);
    let waits: usize = cases
        .iter()
        .map(|c| {
            c.claims
                .iter()
                .filter(|cl| c.facts.tasks[ix(cl.task)].waits == Some(true))
                .count()
        })
        .sum();
    eprintln!(
        "lean-rta: levels that were refused: {} cases, {claims} claims ({waits} on a task that waits); \
         {proved} proved at the engine's figure; of the rest, {} accepted within 10x (median {median}x), \
         {} not within 10x",
        cases.len(),
        factors.len(),
        refused.len()
    );
    assert!(proved > 0, "no claim on such a level was proved");
}

/// Seed 2741 of the attack generator (#659, #663): three threads at one
/// priority on one CPU, a timer's messages releasing the other five
/// callbacks in a tree, and the rclcpp threads' callbacks waiting a pass.
/// Counted one by one, its bounds raise each other without end.
fn seed_2741() -> ros_launch_rt_engine::Core {
    use ros_launch_rt_engine::{
        Arrival, Blocking, Callback, Core, Dispatch, Fact, Load, Release, Thread,
    };
    let after = |callback: &str, transit| Release::After {
        callback: callback.into(),
        transit: Fact::Known(transit),
    };
    let cb = |name: &str, cost, rank, tail, releases| Callback {
        name: name.into(),
        cost: Fact::Known(cost),
        best: Some(cost),
        releases: vec![releases],
        rank,
        tail,
    };
    let thread = |name: &str, dispatch, callbacks| Thread {
        name: name.into(),
        priority: 2,
        dispatch,
        callbacks,
        missing: vec![],
    };
    Core {
        threads: vec![
            thread(
                "t2",
                Dispatch::Ranked,
                vec![
                    cb("t2/c0", 451, 0, 0, after("t1/c0", 1212)),
                    cb("t2/c1", 46, 2, 0, after("t0/c0", 526)),
                    cb("t2/c2", 1126, 0, 14, after("t1/c0", 0)),
                ],
            ),
            thread(
                "t1",
                Dispatch::AnyOrder,
                vec![cb("t1/c0", 68, 0, 0, after("t0/c1", 202))],
            ),
            thread(
                "t0",
                Dispatch::AnyOrder,
                vec![
                    cb(
                        "t0/c0",
                        255,
                        2,
                        0,
                        Release::Every(Fact::Known(Arrival {
                            period: 7000,
                            jitter: 3922,
                        })),
                    ),
                    cb("t0/c1", 91, 0, 0, after("t0/c0", 0)),
                ],
            ),
        ],
        loads: vec![Load {
            name: "load0".into(),
            above: None,
            work: Fact::Known((
                41,
                Arrival {
                    period: 10_000,
                    jitter: 4368,
                },
            )),
            also: vec![(
                164,
                Arrival {
                    period: 30_000,
                    jitter: 29_836,
                },
            )],
            after: None,
        }],
        blocking: vec![Blocking {
            name: "section0".into(),
            longest: Fact::Known(608),
        }],
    }
}

/// #663: seed 2741's tree bounds, written as ros-contract's format 21 and
/// judged by its checker. Every member is claimed at the engine's figure
/// and answered `bounded` from the tree, and the tree holds. Control: each
/// member claimed at a figure below what the tree gives is refused.
#[test]
fn seed_2741_is_proved_through_its_stream_tree() {
    use ros_launch_rt_engine::{
        Fact, Outcome, Release,
        certificate::{End, Stream, at, system_case, tree_system, trees_of},
        tree::TREE,
    };
    let core = seed_2741();
    let analysis = analyse(std::slice::from_ref(&core));
    let verdicts = &analysis.verdicts[0];
    for v in verdicts {
        assert!(
            matches!(v.outcome, Outcome::Bounded(_))
                && v.shares.iter().any(|s| s.name.starts_with(TREE)),
            "{v:?}"
        );
    }
    let stated = analysis.stated(&core);
    let producer = || Producer {
        name: "ros-launch-rt-engine".into(),
        version: env!("CARGO_PKG_VERSION").into(),
    };
    let premises = Premises {
        budgeted: false,
        suspends: false,
    };
    // Its load states two windows, which no one task gives: each is a task
    // of its own for the tree's copy (`split_pairs`).
    let c = case(
        &ros_launch_rt_engine::certificate::split_pairs(&stated),
        verdicts,
        "seed-2741",
        producer(),
        premises,
    )
    .unwrap();
    let names: Vec<&str> = core
        .threads
        .iter()
        .flat_map(|t| t.callbacks.iter().map(|c| c.name.as_str()))
        .collect();
    let streams: Vec<Stream> = core
        .threads
        .iter()
        .flat_map(|t| &t.callbacks)
        .enumerate()
        .filter_map(|(i, c)| match c.releases.as_slice() {
            [
                Release::After {
                    callback,
                    transit: Fact::Known(d),
                },
            ] => Some(Stream {
                consumer: End {
                    case: at(0),
                    task: at(i),
                },
                producer: End {
                    case: at(0),
                    task: at(names.iter().position(|n| n == callback).unwrap()),
                },
                best: 0,
                dmin: 0,
                dmax: *d,
            }),
            _ => None,
        })
        .collect();
    let system = system_case("seed-2741", producer(), vec![c], streams);
    let trees = trees_of(&system);
    assert_eq!(trees.len(), 1, "{trees:?}");
    assert_eq!(trees[0].streams.len(), 5);
    let tree = tree_system(&system, trees, &[608]);
    let members: Vec<u64> = (0..names.len() as u64).collect();
    for m in &members {
        let claim = tree.cases[0].claims.iter().find(|c| c.task == *m).unwrap();
        assert_eq!(
            Outcome::Bounded(claim.r),
            verdicts[*m as usize].outcome,
            "the engine's figure is claimed"
        );
    }
    let mut below = tree.clone();
    for cl in &mut below.cases[0].claims {
        if members.contains(&cl.task) {
            cl.r = 1000;
        }
    }
    line(&tree).unwrap();
    line(&below).unwrap();
    let Ok(exe) = std::env::var("RTA_CHECK") else {
        eprintln!("SKIP: lean-rta: $RTA_CHECK names no rta-check executable (seed 2741's tree)");
        return;
    };
    let answers = ask(&exe, line(&tree).unwrap() + "\n");
    let bounded: Vec<u64> = answers
        .iter()
        .filter(|a| a["answer"] == "bounded")
        .filter_map(|a| a["task"].as_u64())
        .filter(|t| members.contains(t))
        .collect();
    let held = answers
        .iter()
        .any(|a| a.get("tree").is_some() && a["holds"] == true && a.get("member").is_none());
    eprintln!(
        "lean-rta: seed 2741: {} of {} members proved through the tree; tree holds: {held}",
        bounded.len(),
        members.len()
    );
    assert!(held, "{answers:#?}");
    assert_eq!(bounded.len(), members.len(), "{answers:#?}");
    let low = ask(&exe, line(&below).unwrap() + "\n");
    let low_bounded = low
        .iter()
        .filter(|a| a["answer"] == "bounded")
        .filter_map(|a| a["task"].as_u64())
        .filter(|t| members.contains(t))
        .count();
    assert_eq!(
        low_bounded, 0,
        "a claim below the tree's figure is refused: {low:#?}"
    );
}

/// Seed 2741 beside a callback two timers release, above it (#663,
/// ros-contract #235): the tree's copy writes that callback one task per
/// timer in one queue slot (`split_timers`), each a task in no tree, and
/// v0.3.101's checker proves seed 2741's six members through their
/// tree. The control claims them at the engine's figures with the callback
/// released by its first timer alone, which the checker refuses: both
/// timers' releases are charged. Writing the two tasks each in a slot of
/// its own is no control: a shared slot only makes its sharers wait behind
/// each other, so a claim that holds with it holds without it, and the
/// members are proved either way (printed, not asserted).
#[test]
fn seed_2741_beside_two_timers_on_one_queue_is_proved_through_its_tree() {
    use ros_launch_rt_engine::{
        Arrival, Callback, Fact, Outcome, Release,
        certificate::{
            End, Stream, at, split_pairs, split_timers, system_case, tree_system, trees_of,
        },
        tree::TREE,
    };
    let with = |periods: &[u64]| {
        let mut core = seed_2741();
        let mut above = core.threads[1].clone();
        above.name = "t3".into();
        above.priority = 3;
        above.callbacks = vec![Callback {
            name: "t3/z".into(),
            cost: Fact::Known(300),
            best: Some(300),
            tail: 0,
            rank: 0,
            releases: periods
                .iter()
                .map(|&period| Release::Every(Fact::Known(Arrival { period, jitter: 0 })))
                .collect(),
        }];
        core.threads.push(above);
        core
    };
    let core = with(&[20_000, 30_000]);
    let analysis = analyse(std::slice::from_ref(&core));
    let first_alone = analyse(&[with(&[20_000])]).verdicts.remove(0);
    let verdicts = &analysis.verdicts[0];
    for v in verdicts.iter().filter(|v| v.callback != "t3/z") {
        assert!(
            matches!(v.outcome, Outcome::Bounded(_))
                && v.shares.iter().any(|s| s.name.starts_with(TREE)),
            "{v:?}"
        );
    }
    let producer = || Producer {
        name: "ros-launch-rt-engine".into(),
        version: env!("CARGO_PKG_VERSION").into(),
    };
    let premises = Premises {
        budgeted: false,
        suspends: false,
    };
    let split = split_timers(&split_pairs(&analysis.stated(&core)));
    let c = case(&split, verdicts, "seed-2741-z", producer(), premises).unwrap();
    let names: Vec<&str> = split
        .threads
        .iter()
        .flat_map(|t| t.callbacks.iter().map(|c| c.name.as_str()))
        .collect();
    let z: Vec<usize> = (0..names.len())
        .filter(|&i| names[i].starts_with("t3/z"))
        .collect();
    assert_eq!(z.len(), 2);
    let slot = c.facts.slot.clone().unwrap();
    assert_eq!(slot[z[0]], slot[z[1]], "one queue: {slot:?}");
    // The messages as the core states them: the stated core restates each
    // as a period.
    let original = |n: &str| {
        core.threads
            .iter()
            .flat_map(|t| &t.callbacks)
            .find(|c| c.name == n)
            .map(|c| c.releases.clone())
            .unwrap_or_default()
    };
    let streams: Vec<Stream> = names
        .iter()
        .enumerate()
        .filter_map(|(i, n)| match original(n).as_slice() {
            [
                Release::After {
                    callback,
                    transit: Fact::Known(d),
                },
            ] => Some(Stream {
                consumer: End {
                    case: at(0),
                    task: at(i),
                },
                producer: End {
                    case: at(0),
                    task: at(names.iter().position(|n| n == callback).unwrap()),
                },
                best: 0,
                dmin: 0,
                dmax: *d,
            }),
            _ => None,
        })
        .collect();
    let system = system_case("seed-2741-z", producer(), vec![c], streams);
    let trees = trees_of(&system);
    assert_eq!(trees.len(), 1, "seed 2741's alone: {trees:?}");
    let tree = tree_system(&system, trees, &[608]);
    let members: Vec<u64> = (0..names.len() as u64)
        .filter(|&i| !names[i as usize].starts_with("t3/z"))
        .collect();
    // The members claimed at their figures with the first timer alone.
    let mut one_timer = tree.clone();
    let mut lower = 0;
    for cl in &mut one_timer.cases[0].claims {
        if members.contains(&cl.task)
            && let Outcome::Bounded(b) = first_alone[cl.task as usize].outcome
            && b < cl.r
        {
            cl.r = b;
            lower += 1;
        }
    }
    assert!(lower > 0, "the second timer raises some member's figure");
    // Both readings state the same facts, and only their trees differ; a
    // reading that changed a fact would not be the other one's.
    let both = ros_launch_rt_engine::certificate::with_slot_roots(&tree).unwrap();
    assert!(ros_launch_rt_engine::certificate::same_facts(&tree, &both));
    assert_ne!(tree.trees, both.trees);
    let mut moved = both.clone();
    moved.cases[0].facts.tasks[z[1]].period += 1;
    assert!(!ros_launch_rt_engine::certificate::same_facts(
        &tree, &moved
    ));
    line(&tree).unwrap();
    let Ok(exe) = std::env::var("RTA_CHECK") else {
        eprintln!(
            "SKIP: lean-rta: $RTA_CHECK names no rta-check executable (two timers, one queue)"
        );
        return;
    };
    let proved = |answers: &[serde_json::Value]| {
        answers
            .iter()
            .filter(|a| a["answer"] == "bounded")
            .filter_map(|a| a["task"].as_u64())
            .filter(|t| members.contains(t))
            .count()
    };
    // Both readings of the timers that share a slot: tasks in no tree, and
    // roots of trees of their own (`with_slot_roots`); each is answered.
    let roots = ros_launch_rt_engine::certificate::with_slot_roots(&tree).unwrap();
    let as_tasks = ask(&exe, line(&tree).unwrap() + "\n");
    let as_roots = ask(&exe, line(&roots).unwrap() + "\n");
    eprintln!(
        "lean-rta: two timers on one queue: {} proved with them as tasks in no tree, {} as roots",
        proved(&as_tasks),
        proved(&as_roots)
    );
    let answers = if proved(&as_roots) > proved(&as_tasks) {
        as_roots
    } else {
        as_tasks
    };
    let one_timer = ros_launch_rt_engine::certificate::with_slot_roots(&one_timer).unwrap();
    // The same roots, each timer in a queue of its own.
    let mut apart = roots.clone();
    let n = apart.cases[0].facts.tasks.len() as u64;
    apart.cases[0].facts.slot = Some((0..n).collect());

    let apart_answers = ask(&exe, line(&apart).unwrap() + "\n");
    eprintln!(
        "lean-rta: seed 2741 beside two timers on one queue: {} of {} members proved; \
         written as two queues: {} proved",
        proved(&answers),
        members.len(),
        proved(&apart_answers)
    );
    assert_eq!(proved(&answers), members.len(), "{answers:#?}");
    let one = ask(&exe, line(&one_timer).unwrap() + "\n");
    eprintln!(
        "lean-rta: claimed as if the first timer alone released it ({lower} lower): {} of {} proved",
        proved(&one),
        members.len()
    );
    assert!(proved(&one) < members.len(), "{one:#?}");
}
