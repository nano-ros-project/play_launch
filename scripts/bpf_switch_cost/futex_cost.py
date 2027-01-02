#!/usr/bin/env python3
"""Per-futex-wake cost of play_launch_bpf_helper's futex-waker program (#684).

Two threads of futex.c pinned to one CPU hand a turn back and forth through a
private futex; each hand-off is one FUTEX_WAKE that takes the other thread off
its queue, a switch, and the futex waits around it. The cost of a helper is
its time per hand-off minus with no helper, median of alternating rounds.

Each helper runs with its system-call programs (#628) attached, as on a
measurement run, in two arms: the bench planned (its threads are measured, and
the waker program names every wake) and not planned (what every other process
on the host pays). Naming two helpers (say main's build and a branch's)
alternates them in every round, so drift falls on both.

usage: futex_cost.py <name=helper[,name=helper...]> <futex-binary> <cpu> <reps> <out.json>
Each helper must hold cap_bpf,cap_perfmon.
"""
import json, statistics, subprocess, sys, time

if len(sys.argv) != 6:
    sys.exit(__doc__)
helpers, binary, cpu, reps, out = sys.argv[1:6]
helpers = dict(h.split("=", 1) for h in helpers.split(","))
cpu, reps = int(cpu), int(reps)
N = 200_000
SETTLE_S = 1

bench = subprocess.Popen([binary, str(cpu), str(N)], stdin=subprocess.PIPE,
                         stdout=subprocess.PIPE, text=True)

def once():
    bench.stdin.write("go\n")
    bench.stdin.flush()
    return float(bench.stdout.readline())

def arm(name):
    if name == "none":
        time.sleep(SETTLE_S)
        return once()
    helper, planned = name.rsplit("-", 1)
    h = subprocess.Popen([helpers[helper]], stdin=subprocess.PIPE,
                         stdout=subprocess.PIPE, text=True)
    try:
        h.stdin.write(json.dumps({"Start": {"cpus": [cpu], "syscalls": True}}) + "\n")
        h.stdin.flush()
        line = h.stdout.readline()
        if "Ready" not in line:
            sys.exit(f"helper: {line!r}")
        who = [bench.pid] if planned == "planned" else []
        h.stdin.write(json.dumps({"Read": {"planned": who}}) + "\n")
        h.stdin.flush()
        h.stdout.readline()
        time.sleep(SETTLE_S)
        return once()
    finally:
        h.stdin.close()
        h.wait(timeout=10)

arms = ["none"] + [f"{h}-{p}" for h in helpers for p in ("unplanned", "planned")]
samples = {a: [] for a in arms}
once()  # warm up
for r in range(reps):
    k = r % len(arms)
    for a in arms[k:] + arms[:k]:
        v = arm(a)
        samples[a].append(v)
        print(f"rep {r} {a}: {v:.2f} ns/hand-off", flush=True)
bench.stdin.close()
bench.kill()
med = {a: statistics.median(v) for a, v in samples.items()}
added = {a: med[a] - med["none"] for a in arms if a != "none"}
iqr = {a: statistics.quantiles(v, n=4)[2] - statistics.quantiles(v, n=4)[0]
       for a, v in samples.items()}
json.dump({"median_ns": med, "added_ns": added, "iqr_ns": iqr, "samples": samples},
          open(out, "w"), indent=1)
print(json.dumps({"added_ns": added, "iqr_ns": iqr}))
