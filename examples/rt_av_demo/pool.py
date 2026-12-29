#!/usr/bin/env python3
"""The safety chain with the detector as a multi-threaded executor on two CPUs.

`play_launch check --explain` bounds a multi-threaded executor free on several
CPUs by serialising it onto one that every CPU of its set can stall (#524),
and counts the messages between it and the threads on one CPU in both
directions (#525). That bound assumes a work-conserving executor, and
rclcpp's MultiThreadedExecutor can starve a callback (Teper et al., IEEE TCAD
2024; #572), so `check` withholds it: the detector, and lidar, which the
detector's work delays on CPU 2, are NOT BOUNDED, each with the figure it
would have were the executor work-conserving. The brake, released by the
`arrival_curve` stated below rather than by the detector's response, keeps
its bound; the chain through the detector has none.

It copies the launch directory and changes only what the analysis needs:
- the detector states `concurrency: { exclusive: [] }`, so it is a pool;
- the two subscriptions name a link with a `max_transport`;
- the brake states how often `obstacles` arrives: at 50 Hz, two at once at
  most, in steady state. At startup the detector works off its queued scans
  and the run reports a breach of this curve (#537 review), so it is this
  analysis's premise and not in the demo's contract. The detector's messages follow the scans, and its watchdog sends one
  "lost" after they stop. The contract's `declare_lost` is a 200 Hz timer
  path that outputs `obstacles` (#532), so without the curve the brake would
  be charged 200 runs a second;
- the platform file places the detector free on CPUs 2 and 3, lidar on CPU 2
  and brake on CPU 4, with budgets: the detector's per path, 8 ms for
  `detect` (what it burns) and 50 us for `declare_lost`, a tick that
  compares two times. That budget is stated, not measured, and the bound
  rests on it: `play_launch measure` on a run prints what each path took,
  and while a run goes Health reports `rt_budget_exceeded` for a callback
  past its budget.

The host is a quiet PREEMPT_RT one, stated, not measured. No node runs.

The detector's `detect` runs in its `scan` callback and `declare_lost` in
its 200 Hz timer callback. At 500 us a tick lidar is bounded at 39.25 ms
and the chain at 55.15 ms: lidar's window counts the `detect` runs its own
scans release by its runs, not by a jitter that holds its own window, which
raised each other without end before (P15). The brake is off the detector's CPUs: on
CPU 3 it and its 100 Hz watchdog would be charged to the detector as well,
since the detector is bounded as if on one CPU that each CPU of its set can
stall, and the chain would be bounded far past its 60 ms (#522 would credit
the two CPUs).

usage: pool.py <play_launch> <out-dir>
"""

import re, shutil, subprocess, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
LAUNCH = HERE / "src/rt_av_demo/launch"

HOST_MODEL = (
    '{"host":{"facts":{"kernel_release":{"value":"6.8.0-rt","from":"example"},'
    '"kernel_version":{"value":"#1 SMP PREEMPT_RT"},"rt_runtime_us":{"value":"-1"},'
    '"rt_period_us":{"value":"1000000"},"cpus_online":{"value":"0-4"}}},"weaknesses":[]}'
)

TERMS = """terms:
  kernel_blocking: { longest: 0us, source: example }
  interrupts: { cost: 0us, period: 10ms, source: example }
  middleware_threads: { cost: 0us, period: 10ms, source: example }
  middleware_locks: { longest: 0us, source: example, protocol: ceiling }
  release_overhead: { longest: 0us, source: example }
  kernel_release_latency: { longest: 50us, source: example }
  executor_handoff: { longest: 100us, source: example }
"""


def replace(text: str, old: str, new: str, what: str) -> str:
    if text.count(old) != 1:
        sys.exit(f"pool.py: {what} not found once in the demo's files; update pool.py")
    return text.replace(old, new)


def write(out: Path) -> None:
    if out.exists():
        shutil.rmtree(out)
    shutil.copytree(LAUNCH, out)
    c = out / "bringup.contract.yaml"
    text = c.read_text()
    text = replace(text, "\nnodes:\n", "\nlinks:\n  local: { max_transport: 1ms }\n\nnodes:\n", "nodes:")
    text = replace(
        text,
        "  obstacle_detector:\n    sub:\n      scan:\n",
        "  obstacle_detector:\n    concurrency: { exclusive: [] }\n    sub:\n      scan:\n        link: local\n",
        "the detector's scan subscription",
    )
    text = replace(
        text,
        "    sub:\n      obstacles:\n",
        "    sub:\n      obstacles:\n        link: local\n"
        "        arrival_curve: { rate: 50Hz, burst: 2 }\n",
        "the brake's obstacles subscription",
    )
    c.write_text(text)
    p = out / "bringup.system.posix.yaml"
    text = p.read_text()
    text = replace(
        text,
        "  telemetry_logger: { sched_class: SCHED_OTHER }\n",
        "  telemetry_logger: { sched_class: SCHED_OTHER }\n"
        "  lidar_driver: { core: 2, sleep_setup: 0us, budget: 2ms }\n"
        "  brake_controller: { core: 4, sleep_setup: 0us, budget: 3ms }\n"
        "  obstacle_detector: { cpus: [2, 3], budgets: { detect: 8ms, declare_lost: 50us } }\n",
        "the platform file's overrides",
    )
    p.write_text(text)
    (out / "host_model.json").write_text(HOST_MODEL)
    (out / "terms.yaml").write_text(TERMS)


def figure(text: str, what: str) -> str:
    m = re.search(rf"  {re.escape(what)}  \[[^\]]*\]\n\s+(\S+ ms if the executor were work-conserving|\S+ ms|NOT BOUNDED[^\n]*|over [^\n]*)", text)
    if not m:
        sys.exit(f"pool.py: `check` printed no figure for {what}")
    return m.group(1)


def main() -> None:
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    play, out = sys.argv[1], Path(sys.argv[2])
    write(out)
    r = subprocess.run(
        [play, "check", str(out / "bringup.launch.xml"), "--explain",
         "--host", str(out / "host_model.json"), "--host", str(out / "terms.yaml"), "--ascii"],
        capture_output=True, text=True,
    )
    text = r.stdout + r.stderr
    (out / "check.txt").write_text(text)
    rows = {
        "brake": figure(text, "/safety/brake_controller/brake"),
        "lidar": figure(text, "/safety/lidar_driver/sample"),
        "detect": figure(text, "/safety/obstacle_detector/detect"),
    }
    m = re.search(r"  event chain lidar_to_brake\n\s+([^\n]+)", text)
    chain = m.group(1).strip() if m else "missing"
    for k, v in rows.items():
        print(f"{k:8} {v}")
    print(f"lidar_to_brake  {chain}")
    wc = " ms if the executor were work-conserving"
    if not rows["brake"].endswith(" ms") or wc in rows["brake"]:
        sys.exit(f"FAIL: the brake, released by its arrival curve, is not bounded; see {out / 'check.txt'}")
    if not (rows["detect"].endswith(wc) and rows["lidar"].endswith(wc)):
        sys.exit(f"FAIL: a bound resting on the pool is not withheld (#572); see {out / 'check.txt'}")
    if "NOT BOUNDED" not in chain:
        sys.exit(f"FAIL: the chain through the pool reads as bounded; see {out / 'check.txt'}")
    print(f"OK: the pool's bounds are withheld (#572), the brake is bounded by its curve ({out / 'check.txt'})")


if __name__ == "__main__":
    main()
