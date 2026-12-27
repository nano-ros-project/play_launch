#!/usr/bin/env python3
"""Phase 65 W3 (#49): what mixed isolation granularity costs, against the
two pure container modes, on one launch.

Each run starts play_launch on the launch with one arm's settings, samples
the host with memwatch.sh (100 ms), waits for "Startup complete" in the
run's play_launch.log, keeps the run 60 s more, stops it by its process
group, and writes one JSON line of results to <out>/results.jsonl:

- processes in play_launch's tree, and DDS participants from dds_report.txt;
- seconds from spawn to "Startup complete", and composables loaded/declared;
- CPU seconds of play_launch's tree until startup complete, and over the
  60 s after;
- peak load1 and procs_running, and the fall in MemAvailable (memwatch).

A run starts only when the host's 1-minute load is under --max-load, and
records the load it started at. The host is shared, so system-wide figures
(load, procs_running, MemAvailable) carry other sessions' work; the tree's
CPU seconds and process count do not.

Usage (in the Autoware environment, from the repository root):
    scripts/edge-storm/isolation_arms.py --out tmp/w3 --runs 3 \\
        --isolate '/control/**' --isolate '/planning/scenario_planning/**' \\
        -- autoware_launch planning_simulator.launch.xml map_path:=...
"""

import argparse
import csv
import json
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
PLAY_LAUNCH = REPO / "install/play_launch/lib/play_launch/play_launch"
TICK = os.sysconf("SC_CLK_TCK")
STEADY_S = 60
STARTUP_LIMIT_S = 240


def load1():
    return float(Path("/proc/loadavg").read_text().split()[0])


def tree(root):
    """Every live pid under `root`, `root` included."""
    out, todo = [], [root]
    while todo:
        pid = todo.pop()
        out.append(pid)
        for task in Path(f"/proc/{pid}/task").glob("*"):
            try:
                todo += [int(c) for c in (task / "children").read_text().split()]
            except OSError:
                pass
    return out


def cpu_s(pids):
    """utime + stime of `pids`, seconds, over those still alive."""
    total = 0
    for pid in pids:
        try:
            fields = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
            total += int(fields[11]) + int(fields[12])
        except (OSError, IndexError, ValueError):
            pass
    return total / TICK


def config_for(arm, isolate):
    if arm == "mixed":
        globs = "".join(f"      - '{g}'\n" for g in isolate)
        return f"container:\n  isolation:\n    default: thread\n    isolate:\n{globs}"
    return ""


def mode_for(arm):
    return "observable" if arm == "threads" else "isolated"


def participants(log_dir):
    text = (log_dir / "dds_report.txt").read_text(errors="replace") if (
        log_dir / "dds_report.txt"
    ).exists() else ""
    m = re.search(r"Participants held by this run: (\d+)", text)
    return int(m.group(1)) if m else None


def memwatch_summary(path):
    rows = list(csv.DictReader(open(path)))
    if not rows:
        return {}
    num = lambda r, k: float(r[k]) if r.get(k) not in (None, "") else 0.0
    avail = [num(r, "mem_available_kb") for r in rows]
    return {
        "peak_load1": max(num(r, "loadavg1") for r in rows),
        "peak_procs_running": max(num(r, "procs_running") for r in rows),
        "mem_available_fall_mb": round((avail[0] - min(avail)) / 1024),
    }


def one_run(args, arm, cpus, index):
    label = f"{arm}-{'all' if not cpus else 'cpus' + cpus.replace(',', '_')}-{index}"
    out = (Path(args.out) / label).resolve()
    out.mkdir(parents=True, exist_ok=True)
    while load1() >= args.max_load:
        print(f"{label}: waiting, load1 {load1():.1f}", flush=True)
        time.sleep(30)
    started_load = load1()
    cfg = out / "config.yaml"
    cfg.write_text(config_for(arm, args.isolate))
    cmd = [
        str(PLAY_LAUNCH),
        "launch",
        "--disable-web-ui",
        "--container-mode",
        mode_for(arm),
        "--config",
        str(cfg),
        *args.launch,
    ]
    if cpus:
        cmd = ["taskset", "-c", cpus, *cmd]
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain))
    memwatch = subprocess.Popen(
        [str(REPO / "scripts/edge-storm/memwatch.sh"), str(out / "memwatch.csv"), "0.1"],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
    )
    try:
        return measure(args, arm, cpus, label, out, cmd, env, started_load)
    finally:
        os.killpg(memwatch.pid, signal.SIGTERM)
        memwatch.wait()


def stop(proc):
    """SIGINT the run's process group, SIGKILL it after 40 s."""
    try:
        os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=40)
    except ProcessLookupError:
        pass
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()


def measure(args, arm, cpus, label, out, cmd, env, started_load):
    t0 = time.time()
    proc = subprocess.Popen(
        cmd,
        cwd=out,
        env=env,
        stdout=open(out / "launch.stdout", "w"),
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    log = out / "play_log/latest/play_launch.log"
    startup_s, line = None, ""
    while time.time() - t0 < STARTUP_LIMIT_S and proc.poll() is None:
        text = log.read_text(errors="replace") if log.exists() else ""
        m = re.search(r"Startup complete[^\n]*", text)
        if m:
            startup_s, line = time.time() - t0, m.group(0)
            break
        time.sleep(0.5)
    try:
        if proc.poll() is not None:
            raise RuntimeError(f"{label}: play_launch exited ({proc.returncode}); see launch.stdout")
        pids = tree(proc.pid)
        cpu_startup = cpu_s(pids)
        processes = len(pids)
        time.sleep(STEADY_S)
        pids = tree(proc.pid)
        cpu_steady = cpu_s(pids) - cpu_startup
        processes_steady = len(pids)
    finally:
        stop(proc)
    loaded = re.search(r"composable (\d+)/(\d+)", line)
    result = {
        "label": label,
        "arm": arm,
        "cpus": cpus or "all",
        "started_load1": started_load,
        "startup_s": round(startup_s, 1) if startup_s else None,
        "startup_line": line,
        "composables_loaded": int(loaded.group(1)) if loaded else None,
        "composables_declared": int(loaded.group(2)) if loaded else None,
        "processes": processes,
        "processes_steady": processes_steady,
        "participants": participants(out / "play_log/latest"),
        "cpu_s_to_startup": round(cpu_startup, 1),
        "cpu_s_steady_60s": round(cpu_steady, 1),
        **memwatch_summary(out / "memwatch.csv"),
    }
    with open(Path(args.out) / "results.jsonl", "a") as f:
        f.write(json.dumps(result) + "\n")
    print(json.dumps(result), flush=True)


SUMMARY = [
    ("startup_s", "startup (s)"),
    ("processes", "processes"),
    ("participants", "DDS participants"),
    ("cpu_s_to_startup", "CPU s to startup"),
    ("cpu_s_steady_60s", "CPU s, steady 60 s"),
    ("peak_load1", "peak load1"),
    ("peak_procs_running", "peak runnable"),
    ("mem_available_fall_mb", "MemAvailable fall (MB)"),
]


def summary(path):
    """A Markdown table of results.jsonl: median [min-max] per arm."""
    import statistics

    rows = [json.loads(line) for line in open(path)]
    arms = [a for a in ("threads", "mixed", "processes") if any(r["arm"] == a for r in rows)]
    out = []
    for cpus in sorted({r["cpus"] for r in rows}, key=lambda c: c != "all"):
        out.append(f"\nCPUs: {cpus}\n")
        out.append("| | " + " | ".join(arms) + " |")
        out.append("|---|" + "---|" * len(arms))
        loaded = []
        for a in arms:
            rs = [r for r in rows if r["arm"] == a and r["cpus"] == cpus]
            loaded.append(", ".join(f"{r['composables_loaded']}/{r['composables_declared']}" for r in rs))
        out.append("| composables loaded | " + " | ".join(loaded) + " |")
        for key, name in SUMMARY:
            cells = []
            for a in arms:
                v = [r[key] for r in rows if r["arm"] == a and r["cpus"] == cpus and r.get(key) is not None]
                cells.append(
                    f"{statistics.median(v):g} [{min(v):g}-{max(v):g}]" if v else "-"
                )
            out.append(f"| {name} | " + " | ".join(cells) + " |")
    return "\n".join(out) + "\n"


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", required=True)
    p.add_argument("--runs", type=int, default=3)
    p.add_argument("--isolate", action="append", default=[])
    p.add_argument("--max-load", type=float, default=10.0)
    p.add_argument("--domain", type=int, default=77)
    p.add_argument("--cpus", action="append", default=None,
                   help="taskset lists to run under; '' for all CPUs (default: '' and 0-11)")
    p.add_argument("--arms", default="threads,processes,mixed")
    p.add_argument("--summary", action="store_true",
                   help="print a table of <out>/results.jsonl and exit")
    p.add_argument("launch", nargs="*")
    args = p.parse_args()
    if args.summary:
        print(summary(Path(args.out) / "results.jsonl"), end="")
        return 0
    cpus_sets = args.cpus if args.cpus is not None else ["", "0-11"]
    # Interleave the arms so slow drift in the host's load spreads over all.
    for index in range(1, args.runs + 1):
        for cpus in cpus_sets:
            for arm in args.arms.split(","):
                one_run(args, arm, cpus, index)


if __name__ == "__main__":
    sys.exit(main())
