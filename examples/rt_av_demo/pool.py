#!/usr/bin/env python3
"""The safety chain with the detector as a multi-threaded executor on two CPUs.

`play_launch check --explain` bounds a multi-threaded executor free on several
CPUs by serialising it onto one that every CPU of its set can stall (#524),
and counts the messages between it and the threads on one CPU in both
directions (#525). This shows the brake, which the detector's message
releases, bounded, on this demo's own contract.

It copies the launch directory and changes only what the analysis needs:
- the detector states `concurrency: { exclusive: [] }`, so it is a pool;
- the two subscriptions name a link with a `max_transport`;
- the platform file places lidar on CPU 2, brake on CPU 3, and the detector
  free on CPUs 2 and 3, with budgets.

The host is a quiet PREEMPT_RT one, stated, not measured. No node runs.

The detector's budget is 4 ms, not the 8 ms it burns. A node's budget is
charged to each of its callbacks, and both of the detector's (`detect`,
`declare_lost`) are released by every scan: 81% of one CPU at 8 ms, which
serialised does not fit beside the brake. A budget per path is #528.

usage: pool.py <play_launch> <out-dir>
"""

import re, shutil, subprocess, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
LAUNCH = HERE / "src/rt_av_demo/launch"

HOST_MODEL = (
    '{"host":{"facts":{"kernel_release":{"value":"6.8.0-rt","from":"example"},'
    '"kernel_version":{"value":"#1 SMP PREEMPT_RT"},"rt_runtime_us":{"value":"-1"},'
    '"rt_period_us":{"value":"1000000"},"cpus_online":{"value":"0-3"}}},"weaknesses":[]}'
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
        "    sub:\n      obstacles:\n        link: local\n",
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
        "  brake_controller: { core: 3, sleep_setup: 0us, budget: 3ms }\n"
        "  obstacle_detector: { cpus: [2, 3], budget: 4ms }\n",
        "the platform file's overrides",
    )
    p.write_text(text)
    (out / "host_model.json").write_text(HOST_MODEL)
    (out / "terms.yaml").write_text(TERMS)


def figure(text: str, what: str) -> str:
    m = re.search(rf"  {re.escape(what)}  \[[^\]]*\]\n\s+(\S+ ms|NOT BOUNDED[^\n]*|over [^\n]*)", text)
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
    if not rows["brake"].endswith(" ms") or "within 60 ms" not in chain:
        sys.exit(f"FAIL: the brake or the chain is not bounded; see {out / 'check.txt'}")
    print(f"OK: the brake is bounded with the detector a pool on CPUs 2-3 ({out / 'check.txt'})")


if __name__ == "__main__":
    main()
