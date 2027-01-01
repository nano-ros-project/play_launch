#!/usr/bin/env python3
"""Per-system-call cost of play_launch_bpf_helper's system-call programs (#628).

One process pinned to a CPU makes getppid calls in a loop; the cost of the
programs is its time per call with them attached minus without, median of
alternating rounds. Arms:
- none: no helper;
- switch: the helper with only its sched_switch program (every --watch-cpus run);
- syscalls-unplanned: with the system-call programs, the caller not planned
  (what every other thread on the host pays);
- syscalls-planned: the same, the caller planned (what a middleware thread
  pays while it is measured).

usage: syscall_cost.py <helper> <syscall-binary> <cpu> <reps> <out.json>
The helper must hold cap_bpf,cap_perfmon.
"""
import json, statistics, subprocess, sys, time

if len(sys.argv) != 6:
    sys.exit(__doc__)
helper, binary, cpu, reps, out = sys.argv[1:6]
cpu, reps = int(cpu), int(reps)
N = 2_000_000
SETTLE_S = 1

calls = subprocess.Popen([binary, str(cpu), str(N)], stdin=subprocess.PIPE,
                         stdout=subprocess.PIPE, text=True)

def once():
    calls.stdin.write("go\n")
    calls.stdin.flush()
    return float(calls.stdout.readline())

def arm(name):
    if name == "none":
        time.sleep(SETTLE_S)
        return once()
    h = subprocess.Popen([helper], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    try:
        start = {"Start": {"cpus": [cpu], "syscalls": name != "switch"}}
        h.stdin.write(json.dumps(start) + "\n")
        h.stdin.flush()
        line = h.stdout.readline()
        if "Ready" not in line:
            sys.exit(f"helper: {line!r}")
        planned = [calls.pid] if name == "syscalls-planned" else []
        h.stdin.write(json.dumps({"Read": {"planned": planned}}) + "\n")
        h.stdin.flush()
        h.stdout.readline()
        time.sleep(SETTLE_S)
        return once()
    finally:
        h.stdin.close()
        h.wait(timeout=10)

arms = ["none", "switch", "syscalls-unplanned", "syscalls-planned"]
samples = {a: [] for a in arms}
once()  # warm up
for r in range(reps):
    k = r % len(arms)
    for a in arms[k:] + arms[:k]:
        v = arm(a)
        samples[a].append(v)
        print(f"rep {r} {a}: {v:.2f} ns/call", flush=True)
calls.stdin.close()
calls.wait(timeout=10)
med = {a: statistics.median(v) for a, v in samples.items()}
added = {a: med[a] - med["none"] for a in arms if a != "none"}
iqr = {a: statistics.quantiles(v, n=4)[2] - statistics.quantiles(v, n=4)[0]
       for a, v in samples.items()}
json.dump({"median_ns": med, "added_ns": added, "iqr_ns": iqr, "samples": samples},
          open(out, "w"), indent=1)
print(json.dumps({"added_ns": added, "iqr_ns": iqr}))
