#!/usr/bin/env python3
"""How the executor's work per callback grows with a wait set (play_launch #280).

Runs tests/fixtures/rt_workspace/launch/fanout.launch.xml once per container
size, each time recording events, and reads every callback the container ran
from interception/events.jsonl. In the fixture one message on /fan/burst
makes n subscriptions ready at once, and their callbacks do nearly nothing,
so the CPU time of a callback is almost all the executor's own work.

What the interceptor charges (src/play_launch_interception/src/jobs.rs):
- a callback's job runs from its take to the thread's next boundary: the
  next callback's take, or the entry of the next rcl_wait. So the executor's
  work AFTER a callback (finding the next ready entity, or, after the last
  one, rebuilding the wait set up to rcl_wait) is in that callback's job;
- `w`, on the first callback after a wait only, is the CPU time from the
  entry of rcl_wait to its take: going to sleep, waking, and finding it.

Usage, from the repository root, with ROS and the rt_workspace sourced:
    python3 docs/reports/rt-laptop/data/executor-fanout.py [--seconds 30] [--ns 1 10 50]
"""

import argparse
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
LAUNCH = ROOT / "tests/fixtures/rt_workspace/launch/fanout.launch.xml"
BIN = ROOT / "install/play_launch/lib/play_launch/play_launch"


def run(n: int, seconds: float, out: Path, extra: list[str]) -> Path:
    out.mkdir(parents=True, exist_ok=True)
    log = open(out / "play_launch.out", "w")
    cmd = [
        str(BIN), "launch", str(LAUNCH), f"n:={n}",
        "--record-events", "--interception", "on", "--disable-web-ui",
        "--log-dir", str(out / "play_log"), *extra,
    ]
    p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        time.sleep(seconds)
    finally:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(timeout=30)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            p.wait()
    runs = sorted((out / "play_log").iterdir())
    return runs[-1]


def pct(xs: list[int], q: float) -> float:
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(q * len(xs)))] / 1e3


def analyse(run_dir: Path, n: int, skip: float) -> dict:
    jobs = []
    for line in open(run_dir / "interception/events.jsonl"):
        if '"r":"j"' not in line:
            continue
        j = json.loads(line)
        # Message callbacks of the container's (or the component's) ring.
        if j.get("k") == 1 and "fanout" in j["n"]:
            jobs.append(j)
    jobs.sort(key=lambda j: (j["tid"], j["t"]))
    if not jobs:
        return {"n": n, "callbacks": 0}
    t0, t1 = jobs[0]["t"], jobs[-1]["t"]
    cut = t0 + (t1 - t0) * skip
    # A wake-up starts at a callback that carries `w` > 0.
    wakes, cur = [], []
    for j in jobs:
        if j.get("w", 0) > 0 and cur:
            wakes.append(cur)
            cur = []
        cur.append(j)
    if cur:
        wakes.append(cur)
    wakes = [w for w in wakes if w[0]["t"] >= cut]
    first_w = [w[0]["w"] for w in wakes]
    per_wake = [len(w) for w in wakes]
    # A callback followed by another in the same wake-up: its job ends at
    # the next take. The last one's ends at the next rcl_wait.
    inner = [j["c"] for w in wakes for j in w[:-1]]
    last = [w[-1]["c"] for w in wakes]
    whole = [w[0]["w"] + sum(j["c"] for j in w) for w in wakes]
    # Where in a wake-up each subscription's callback was seen: a cost taken
    # from a run holds the executor's work of the positions it saw only.
    seen: dict[int, set[str]] = {}
    for w in wakes:
        for i, j in enumerate(w):
            pos = seen.setdefault(j["id"], set())
            if i == 0:
                pos.add("first")
            if i == len(w) - 1:
                pos.add("last")
            if 0 < i < len(w) - 1 or (len(w) == 1):
                pos.add("middle" if len(w) > 1 else "alone")
    never_first = sum(1 for p in seen.values() if "first" not in p)
    never_last = sum(1 for p in seen.values() if "last" not in p)
    # Wake-ups that ran no callback: callbacks.json's row for them.
    empty = None
    for row in json.load(open(run_dir / "interception/callbacks.json")):
        if "fanout" in row["node"] and row["callback"].startswith("no callback"):
            empty = (row["runs"], row["cpu_mean_us"], row["cost_max_us"])
    return {
        "n": n,
        "callbacks": sum(per_wake),
        "wakes": len(wakes),
        "per_wake": (sorted(per_wake)[len(per_wake) // 2], max(per_wake)),
        "w": (pct(first_w, 0.5), pct(first_w, 0.99), max(first_w) / 1e3),
        "inner": (pct(inner, 0.5), pct(inner, 0.99), max(inner) / 1e3) if inner else None,
        "last": (pct(last, 0.5), pct(last, 0.99), max(last) / 1e3),
        "per_callback": (pct([x // max(1, len(w)) for x, w in zip(whole, wakes)], 0.5),),
        "subscriptions": len(seen),
        "never_first": never_first,
        "never_last": never_last,
        "empty": empty,
    }


def main() -> int:
    a = argparse.ArgumentParser()
    a.add_argument("--seconds", type=float, default=30)
    a.add_argument("--ns", type=int, nargs="+", default=[1, 10, 50])
    a.add_argument("--out", type=Path, default=ROOT / "tmp/executor-fanout")
    a.add_argument("--skip", type=float, default=0.2, help="share of each run left out at the start")
    a.add_argument("--analyse-only", action="store_true", help="read the runs already in --out")
    a.add_argument("extra", nargs="*", help="more arguments for play_launch launch")
    args = a.parse_args()
    rows = []
    for n in args.ns:
        if args.analyse_only:
            d = sorted((args.out / f"n{n}" / "play_log").iterdir())[-1]
        else:
            d = run(n, args.seconds, args.out / f"n{n}", args.extra)
        rows.append(analyse(d, n, args.skip))
    us = lambda t: " ".join(f"{x:.1f}" for x in t) if t else "-"
    print("n | callbacks | wake-ups | callbacks per wake-up p50 max | wait to first take (w) p50 p99 max us"
          " | callback followed by another: p50 p99 max us | last callback (to next rcl_wait): p50 p99 max us"
          " | whole wake-up per callback p50 us | subscriptions never seen first, never last"
          " | wake-ups with no callback: count, mean, max us")
    for r in rows:
        if not r["callbacks"]:
            print(f"{r['n']} | 0 | - | - | - | - | - | -")
            continue
        print(f"{r['n']} | {r['callbacks']} | {r['wakes']} | {r['per_wake'][0]:.0f} {r['per_wake'][1]} | "
              f"{us(r['w'])} | {us(r['inner'])} | {us(r['last'])} | {r['per_callback'][0]:.1f} | "
              f"{r['never_first']}/{r['subscriptions']}, {r['never_last']}/{r['subscriptions']} | "
              + (f"{r['empty'][0]}, {r['empty'][1]:.1f}, {r['empty'][2]:.1f}" if r["empty"] else "none"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
