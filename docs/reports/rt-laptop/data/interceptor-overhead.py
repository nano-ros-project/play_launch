#!/usr/bin/env python3
"""What the interceptor adds per callback (play_launch #280, item 2).

Runs tests/fixtures/rt_workspace/launch/fanout.launch.xml (one container, n
subscriptions to one topic fed at 100 Hz) in three arms and reads the
container's process CPU time (its threads' /proc/<pid>/task/*/schedstat) over a window
after start-up:

- off:    --interception off
- on:     --interception on (stats, and callbacks timed: the container is
          real-time, so its callbacks are recorded)
- events: --interception on --record-events (every publish and take written)

Each message makes n callbacks run, so the CPU time per callback is the
window's CPU time over 100 * window * n. The difference between an arm with
interception and `off` is what the interceptor cost per callback.

Usage, from the repository root, with ROS and the rt_workspace sourced:
    python3 docs/reports/rt-laptop/data/interceptor-overhead.py [--ns 1 10 50] [--window 20] [--repeat 2]
"""

import argparse
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
LAUNCH = ROOT / "tests/fixtures/rt_workspace/launch/fanout.launch.xml"
BIN = ROOT / "install/play_launch/lib/play_launch/play_launch"
RATE_HZ = 100.0

ARMS = {
    "off": ["--interception", "off"],
    "on": ["--interception", "on"],
    "events": ["--interception", "on", "--record-events"],
}


def parent(pid: int) -> int:
    return int(Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[1])


def container_pid(root: int) -> int | None:
    """The container process among `root`'s descendants."""
    for d in Path("/proc").iterdir():
        if not d.name.isdigit():
            continue
        try:
            cmd = (d / "cmdline").read_bytes()
            if b"__node:=fanout_container" not in cmd:
                continue
            pid = int(d.name)
            while pid > 1 and pid != root:
                pid = parent(pid)
        except (OSError, ValueError):
            continue
        if pid == root:
            return int(d.name)
    return None


def cpu_ns(pid: int) -> int:
    """The process's CPU time, ns: the sum over its live threads' schedstat.

    A thread that exits inside the window takes its time with it, so the
    window starts after start-up, when the container's threads are steady.
    """
    total = 0
    for t in Path(f"/proc/{pid}/task").iterdir():
        try:
            total += int((t / "schedstat").read_text().split()[0])
        except OSError:
            pass
    return total


def run(n: int, arm: str, warmup: float, window: float, out: Path, extra: list[str]) -> float:
    out.mkdir(parents=True, exist_ok=True)
    log = open(out / "play_launch.out", "w")
    cmd = [
        str(BIN), "launch", str(LAUNCH), f"n:={n}", "--disable-web-ui",
        "--log-dir", str(out / "play_log"), *ARMS[arm], *extra,
    ]
    p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        time.sleep(warmup)
        pid = container_pid(p.pid)
        if pid is None:
            raise RuntimeError(f"no container process for n={n} {arm}")
        before = cpu_ns(pid)
        time.sleep(window)
        after = cpu_ns(pid)
    finally:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(timeout=30)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            p.wait()
    callbacks = RATE_HZ * window * n
    return (after - before) / 1e3 / callbacks


def main() -> int:
    a = argparse.ArgumentParser()
    a.add_argument("--ns", type=int, nargs="+", default=[1, 10, 50])
    a.add_argument("--warmup", type=float, default=8)
    a.add_argument("--window", type=float, default=20)
    a.add_argument("--repeat", type=int, default=2)
    a.add_argument("--out", type=Path, default=ROOT / "tmp/interceptor-overhead")
    a.add_argument("extra", nargs="*", help="more arguments for play_launch launch, after --")
    args = a.parse_args()
    print(f"process CPU time per callback, us (schedstat, window {args.window:.0f} s);"
          " each arm alternated, repeats shown apart")
    print("n | " + " | ".join(ARMS) + " | on - off: mean [least .. most of a round]"
          " | events - off: mean [least .. most]")
    for n in args.ns:
        got = {arm: [] for arm in ARMS}
        for r in range(args.repeat):
            for arm in ARMS:
                got[arm].append(run(n, arm, args.warmup, args.window, args.out / f"n{n}-{arm}-{r}", args.extra))
        mean = {arm: sum(v) / len(v) for arm, v in got.items()}
        cells = [" ".join(f"{x:.2f}" for x in got[arm]) for arm in ARMS]

        def delta(arm: str) -> str:
            # The repeats paired in the order they ran: the spread of one
            # arm against `off` within a round.
            pairs = [a - b for a, b in zip(got[arm], got["off"])]
            return f"{mean[arm] - mean['off']:.2f} [{min(pairs):.2f} .. {max(pairs):.2f}]"

        print(f"{n} | " + " | ".join(cells) + f" | {delta('on')} | {delta('events')}")
        sys.stdout.flush()
    return 0


if __name__ == "__main__":
    sys.exit(main())
