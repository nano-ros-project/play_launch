#!/usr/bin/env python3
"""The engine's single-CPU bounds against MAST (#34 (b)).

MAST (Universidad de Cantabria, GPL-2.0-or-later) is an independent
schedulability analyser. This tool never links, vendors or ships it: it is
a developer check that runs a MAST binary the developer installed (by
default `external/mast/x/mast-bin-linux-1-7-0-0/mast_analysis`, or
`$MAST_ANALYSIS`), and nothing gates on it.

It reads the engine's format-1 cases (`just test-lean-rta` writes them to
`tmp/rta_check_cases.jsonl`), keeps those MAST's `classic_rm` analyses the
same way the engine does (one CPU, every task fully preemptive and at a
priority of its own, no lock, tail, budget, suspension or bursts), writes
each as a MAST model of periodic transactions with their release jitter,
and compares the worst response from the nominal release. The engine's
claim R is timed from the actual release, so its bound from the nominal
one is R + J. Classic response-time analysis is exact for this model, so
where MAST's bound is above R + J the engine's claim is lower than a
sound bound that is reached: a failure. Where it is below, the engine
charges something this MAST model leaves out, and each such claim is
counted by what: the core's stated blocking section, several jobs of the
callback in one window (the engine serves them in any order, MAST in
order), or the jitter (R + J from the actual release is looser than a
bound from the nominal one). A claim above MAST's with none of those is a
failure too: a term charged with no fact behind it.

usage: mast_oracle.py [--cases FILE] [--limit N] [--self-test]
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
DEFAULT = REPO / "external/mast/x/mast-bin-linux-1-7-0-0/mast_analysis"

PROCESSOR = """Processing_Resource (
   Type                   => Regular_Processor,
   Name                   => cpu,
   Max_Interrupt_Priority => 300,
   Min_Interrupt_Priority => 300,
   Worst_ISR_Switch       => 0.0,
   Avg_ISR_Switch         => 0.0,
   Best_ISR_Switch        => 0.0,
   Speed_Factor           => 1.0);

Scheduler (
   Type            => Primary_Scheduler,
   Name            => sched,
   Host            => cpu,
   Policy          =>
      ( Type                 => Fixed_Priority,
        Worst_Context_Switch => 0.0,
        Avg_Context_Switch   => 0.0,
        Best_Context_Switch  => 0.0,
        Max_Priority         => 200,
        Min_Priority         => 1));
"""


def comparable(case: dict) -> str | None:
    """None when MAST's classic_rm analyses the case as the engine does."""
    facts = case["facts"]
    if case.get("format") != 1:
        return "format"
    if facts.get("locks") or facts.get("tail"):
        return "lock or tail"
    tasks = [t for t in facts["tasks"] if t["cost"] > 0]
    if any(any(t.get(k) for k in ("budgeted", "suspends", "waits", "bursts")) for t in tasks):
        return "budget, suspension, wait or bursts"
    if any(t["threshold"] != t["level"] for t in tasks):
        return "preemption threshold"
    levels = [t["level"] for t in tasks]
    if len(set(levels)) != len(levels):
        return "two tasks at one priority"
    return None


def model(case: dict) -> tuple[str, dict[int, str]]:
    """The case as a MAST model, and each claimed task's transaction name."""
    tasks = case["facts"]["tasks"]
    g = 0
    for t in tasks:
        if t["cost"] > 0:
            for k in ("cost", "period", "jitter"):
                g = math.gcd(g, t[k])
    out, names = [PROCESSOR], {}
    for i, t in enumerate(tasks):
        if t["cost"] == 0:
            continue
        n = f"t{i}"
        names[i] = n
        prio = 200 - t["level"]
        out.append(
            f"""Scheduling_Server (
   Type                    => Regular,
   Name                    => s{i},
   Server_Sched_Parameters =>
      ( Type => Fixed_Priority_Policy, The_Priority => {prio}, Preassigned => YES),
   Scheduler               => sched);

Operation (
   Type                      => Simple,
   Name                      => o{i},
   Worst_Case_Execution_Time => {t["cost"] / g},
   Avg_Case_Execution_Time   => 0.0,
   Best_Case_Execution_Time  => 0.0);

Transaction (
   Type            => regular,
   Name            => {n},
   External_Events =>
      ( ( Type       => Periodic,
          Name       => e{i},
          Period     => {t["period"] / g},
          Max_Jitter => {t["jitter"] / g},
          Phase      => 0.0)),
   Internal_Events =>
      ( ( Type => Regular, Name => d{i})),
   Event_Handlers  =>
      ( (Type               => Activity,
         Input_Event        => e{i},
         Output_Event       => d{i},
         Activity_Operation => o{i},
         Activity_Server    => s{i})));
"""
        )
    return "\n".join(out), names, g


RESULT = re.compile(
    r"Name\s*=>\s*(t\d+).*?Worst_Global_Response_Times\s*=>\s*\(\(Referenced_Event\s*=>\s*e\d+,\s*"
    r"Time_Value\s*=>\s*([0-9.E+-]+)",
    re.S,
)


def analyse(exe: str, text: str) -> dict[str, float] | None:
    with tempfile.TemporaryDirectory() as d:
        src, out = Path(d) / "m.txt", Path(d) / "r.txt"
        src.write_text(text)
        p = subprocess.run(
            [exe, "classic_rm", str(src), str(out)], capture_output=True, text=True, cwd=d
        )
        if p.returncode != 0 or not out.is_file():
            return None
        return {m.group(1): float(m.group(2)) for m in RESULT.finditer(out.read_text())}


def compare(exe: str, cases: list[dict], limit: int) -> tuple[list[str], dict]:
    low, stats = [], {"cases": 0, "claims": 0, "equal": 0, "above": 0, "skipped": {}}
    for case in cases:
        if stats["cases"] >= limit:
            break
        if (why := comparable(case)) is not None:
            stats["skipped"][why] = stats["skipped"].get(why, 0) + 1
            continue
        text, names, g = model(case)
        got = analyse(exe, text)
        if got is None:
            stats["skipped"]["MAST gave no result (unschedulable)"] = (
                stats["skipped"].get("MAST gave no result (unschedulable)", 0) + 1
            )
            continue
        stats["cases"] += 1
        tasks = case["facts"]["tasks"]
        for c in case["claims"]:
            n = names.get(c["task"])
            if n is None or n not in got:
                continue
            stats["claims"] += 1
            ours = (c["R"] + tasks[c["task"]]["jitter"]) / g
            theirs = got[n]
            # MAST writes 1e100 for no bound (it refuses a CPU at full load,
            # which exact analysis can still bound): nothing to compare.
            if theirs >= 1e99:
                stats["unbounded by MAST"] = stats.get("unbounded by MAST", 0) + 1
                continue
            # Where the engine charges what MAST's model here leaves out, a
            # claim above MAST's is expected: the core's stated blocking
            # section, several jobs of the callback in one window (served in
            # any order), and R + J from the actual release.
            found = c.get("found", {})
            why = (
                "blocking section"
                if found.get("blocking", 0) > 0
                else "several jobs in its window"
                if len(found.get("starts", [])) > 1
                else "jitter"
                if tasks[c["task"]]["jitter"] > 0
                else None
            )
            if theirs > ours + 1e-6:
                low.append(
                    f"{case['id']}: {n} engine {ours} (R + J, in units of {g} ns), MAST {theirs}"
                )
            elif abs(theirs - ours) <= 1e-6:
                stats["equal"] += 1
            elif why is None:
                low.append(
                    f"{case['id']}: {n} engine {ours} above MAST {theirs} with nothing MAST "
                    f"leaves out to explain it (one job, no jitter, no blocking)"
                )
            else:
                stats["above"] += 1
                stats.setdefault("above, by", {})[why] = (
                    stats.setdefault("above, by", {}).get(why, 0) + 1
                )
    return low, stats


def self_test(exe: str) -> None:
    """Two tasks whose bound is the textbook 3: a claim of 2 must be caught."""
    case = {
        "format": 1,
        "id": "self",
        "facts": {
            "tasks": [
                {"level": 0, "rank": 0, "threshold": 0, "cost": 2, "period": 5, "jitter": 0},
                {"level": 1, "rank": 0, "threshold": 1, "cost": 1, "period": 5, "jitter": 0},
            ],
            "locks": False,
            "tail": False,
        },
        "claims": [{"task": 0, "R": 2}, {"task": 1, "R": 3}],
    }
    low, stats = compare(exe, [case], 1)
    assert low == [] and stats["equal"] == 2, (low, stats)
    case["claims"][1]["R"] = 2
    low, _ = compare(exe, [case], 1)
    assert low, "a claim below MAST's bound was not caught"
    # Above it with nothing MAST leaves out: a term with no fact behind it.
    case["claims"][1]["R"] = 4
    low, _ = compare(exe, [case], 1)
    assert low, "a claim above MAST's with nothing to explain it was not caught"
    case["claims"][1]["found"] = {"blocking": 1, "starts": [0]}
    low, stats = compare(exe, [case], 1)
    assert low == [] and stats["above"] == 1, (low, stats)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--cases", default=str(REPO / "tmp/rta_check_cases.jsonl"))
    ap.add_argument("--limit", type=int, default=10**9)
    ap.add_argument("--self-test", action="store_true")
    args = ap.parse_args()
    exe = os.environ.get("MAST_ANALYSIS", str(DEFAULT))
    if not Path(exe).is_file():
        print(f"mast_oracle: no MAST at {exe} (set $MAST_ANALYSIS); nothing compared")
        return 0
    self_test(exe)
    if args.self_test:
        print(f"mast_oracle: self-test OK ({exe})")
        return 0
    cases = [json.loads(line) for line in Path(args.cases).read_text().splitlines() if line]
    low, stats = compare(exe, cases, args.limit)
    skipped = ", ".join(f"{n} {why}" for why, n in sorted(stats["skipped"].items())) or "none"
    by = ", ".join(f"{n} {why}" for why, n in sorted(stats.get("above, by", {}).items())) or "none"
    print(
        f"mast_oracle: {stats['cases']} cases, {stats['claims']} claims: {stats['equal']} equal to "
        f"MAST's, {stats['above']} above it ({by}), {len(low)} failing, "
        f"{stats.get('unbounded by MAST', 0)} MAST gives no bound; skipped: {skipped}"
    )
    for line in low:
        print(f"  {line}")
    return 1 if low else 0


if __name__ == "__main__":
    sys.exit(main())
