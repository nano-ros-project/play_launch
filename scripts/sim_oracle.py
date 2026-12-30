#!/usr/bin/env python3
"""A third oracle for the response-time engine (#34 (a)): ros-contract's
simulator.

`proofs/simulate_rta.py` in ros-contract runs a core tick by tick under the
scheduling rules of the Lean model (`RlmProofs/Rta/Levels.lean`): releases
anywhere in their jitter, costs one tick short or exact, equal ranks served
as registered, as released or in any order. It shares no code with the
engine. This reads the engine's format-1 cases (the JSON Lines
`just test-lean-rta` writes to `tmp/rta_check_cases.jsonl`), scales each
case's numbers down by their common divisor to ticks, simulates it, and
fails when a simulated response passes the engine's claim. A simulation
cannot show a bound sound; it can show one unsound, cheaply.

Skipped, and counted: cases with a lock, a tail, a budget, a suspension, a
wait or bursts (the simulator models none), and cases too large to
simulate in ticks. Tasks of no cost (a host term stated as 0) are dropped.

The simulator is read from cargo's checkout of the PINNED ros-contract
(through `cargo metadata` in tests/), so it moves only with a bump.

usage: sim_oracle.py [--cases FILE] [--runs N] [--seed S] [--self-test]
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import random
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
LARGEST_TICKS = 400  # past this a tick-by-tick simulation is too slow to sweep


def simulator():
    out = subprocess.run(
        ["cargo", "metadata", "--format-version", "1"],
        cwd=REPO / "tests",
        capture_output=True,
        text=True,
        check=True,
    ).stdout
    for pkg in json.loads(out)["packages"]:
        if pkg["name"] == "ros-launch-manifest-types":
            path = Path(pkg["manifest_path"]).parent.parent / "proofs/simulate_rta.py"
            spec = importlib.util.spec_from_file_location("simulate_rta", path)
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
            return mod, path
    raise SystemExit("sim_oracle: ros-launch-manifest-types is not in tests/'s dependency graph")


def simulable(case: dict) -> str | None:
    """None when the simulator models everything the case states."""
    facts = case["facts"]
    if case.get("format") != 1:
        return "format"
    if facts.get("locks") or facts.get("tail"):
        return "lock or tail"
    for t in facts["tasks"]:
        if any(t.get(k) for k in ("budgeted", "suspends", "waits", "bursts")):
            return "budget, suspension, wait or bursts"
    return None


def ticks(case: dict) -> tuple[list[tuple], dict[int, int], dict[int, int]] | None:
    """The tasks as the simulator's tuples, each claim's R and where each
    task went, all divided by the case's common divisor; None if too large."""
    tasks = case["facts"]["tasks"]
    keep = [i for i, t in enumerate(tasks) if t["cost"] > 0]
    nums = [tasks[i][k] for i in keep for k in ("cost", "period", "jitter")]
    nums += [c["R"] for c in case["claims"]]
    g = 0
    for n in nums:
        g = math.gcd(g, n)
    if g == 0:
        return None
    ts = [
        (
            tasks[i]["level"],
            tasks[i]["rank"],
            tasks[i]["threshold"],
            tasks[i]["cost"] // g,
            tasks[i]["period"] // g,
            tasks[i]["jitter"] // g,
        )
        for i in keep
    ]
    if max(max(t[4], t[5], t[3]) for t in ts) > LARGEST_TICKS:
        return None
    where = {old: new for new, old in enumerate(keep)}
    claims = {where[c["task"]]: c["R"] // g for c in case["claims"] if c["task"] in where}
    return ts, claims, where


def check(sim, cases: list[dict], runs: int, seed: int) -> tuple[list[str], dict]:
    rng = random.Random(seed)
    over, stats = [], {"cases": 0, "jobs": 0, "skipped": {}, "reached": 0, "claims": 0}
    for case in cases:
        if (why := simulable(case)) is not None:
            stats["skipped"][why] = stats["skipped"].get(why, 0) + 1
            continue
        got = ticks(case)
        if got is None:
            stats["skipped"]["too large"] = stats["skipped"].get("too large", 0) + 1
            continue
        ts, claims, _ = got
        stats["cases"] += 1
        horizon = 4 * max(t[4] + t[5] for t in ts)
        worst = dict.fromkeys(claims, 0)
        for _ in range(runs):
            for i, _, _nominal, release, _, _, end in sim.simulate(ts, horizon, rng):
                if i not in claims:
                    continue
                stats["jobs"] += 1
                worst[i] = max(worst[i], end - release)
                if end - release > claims[i]:
                    over.append(
                        f"{case['id']}: task {i} took {end - release} ticks, claim {claims[i]}"
                    )
        stats["claims"] += len(claims)
        stats["reached"] += sum(worst[i] == claims[i] for i in claims)
    return over, stats


def self_test(sim) -> None:
    """A claim one tick short of what the simulator reaches must be caught."""
    case = {
        "format": 1,
        "id": "self",
        "facts": {
            "tasks": [
                {"level": 0, "rank": 0, "threshold": 0, "cost": 2, "period": 4, "jitter": 0},
                {"level": 1, "rank": 0, "threshold": 1, "cost": 1, "period": 4, "jitter": 0},
            ],
            "locks": False,
            "tail": False,
        },
        "claims": [{"task": 0, "R": 2}, {"task": 1, "R": 3}],
    }
    over, _ = check(sim, [case], 8, 1)
    assert over == [], over
    case["claims"][1]["R"] = 2
    over, _ = check(sim, [case], 8, 1)
    assert over, "a claim the simulator passes was not caught"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--cases", default=str(REPO / "tmp/rta_check_cases.jsonl"))
    ap.add_argument("--runs", type=int, default=4)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--self-test", action="store_true")
    args = ap.parse_args()
    sim, path = simulator()
    self_test(sim)
    if args.self_test:
        print(f"sim_oracle: self-test OK ({path})")
        return 0
    cases = [json.loads(line) for line in Path(args.cases).read_text().splitlines() if line]
    over, stats = check(sim, cases, args.runs, args.seed)
    skipped = ", ".join(f"{n} {why}" for why, n in sorted(stats["skipped"].items())) or "none"
    print(
        f"sim_oracle: {stats['cases']} cases simulated ({stats['jobs']} jobs, {args.runs} runs "
        f"each); {stats['reached']} of {stats['claims']} claims reached by a simulated job; "
        f"skipped: {skipped}"
    )
    for o in over:
        print(f"  over the claim: {o}")
    return 1 if over else 0


if __name__ == "__main__":
    sys.exit(main())
