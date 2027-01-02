"""Step the nodes' ROS clock under both watchdogs (`just clock-step`).

A watchdog that times its window on `now()` follows the system clock, and a
step of that clock raises the alarm while messages still arrive, or holds it
back while they do not. Stepping the system clock needs root, so this runs the
two nodes with `use_sim_time`, where `now()` is what `/clock` says, and steps
that. A watchdog on the steady clock does not notice.

  forward   +10 s while messages keep coming: no alarm.
  backward  -10 s as the messages stop: the alarm within its window, one tick
            and wake-ups.
"""
import os
import subprocess
import sys
import time

import rclpy
from rosgraph_msgs.msg import Clock
from rt_av_demo.msg import Stamped

PERIOD = 0.02
NOISE_MS = 30.0
# node: its input, its window (ms), its tick (ms), what it prints
WATCHDOGS = {
    "obstacle_detector": ("step_scan", 100.0, 5.0, "SCAN_LOST"),
    "brake_controller": ("step_obstacles", 60.0, 10.0, "OBSTACLES_SILENT"),
}


def main():
    bindir, out = sys.argv[1], sys.argv[2]
    rclpy.init()
    node = rclpy.create_node("clock_step")
    clock = node.create_publisher(Clock, "/clock", 10)
    inputs = [node.create_publisher(Stamped, w[0], 10) for w in WATCHDOGS.values()]
    failed = []
    for case, step in (("forward", 10.0), ("backward", -10.0)):
        procs, logs = [], {}
        for name, (topic, window, _, _) in WATCHDOGS.items():
            logs[name] = os.path.join(out, f"{case}-{name}.out")
            args = ["--ros-args", "-p", "use_sim_time:=true", "-p", "burn_ms:=1.0"]
            if name == "obstacle_detector":
                args += ["-r", f"scan:={topic}", "-p", f"watchdog_ms:={window}"]
            else:
                args += ["-r", f"obstacles:={topic}", "-p", f"max_outage_ms:={window}"]
            procs.append(subprocess.Popen(
                [os.path.join(bindir, name), *args], stdout=open(logs[name], "w")))
        try:
            waited = time.monotonic() + 15.0
            while any(p.get_subscription_count() < 1 for p in inputs) \
                    or clock.get_subscription_count() < len(WATCHDOGS):
                if time.monotonic() > waited:
                    sys.exit("FAIL: the nodes' subscriptions never matched")
                time.sleep(0.05)
            start, offset = time.monotonic(), 1000.0

            def beat(send):
                t = time.monotonic() - start + offset
                msg = Clock()
                msg.clock.sec, msg.clock.nanosec = int(t), int(t % 1.0 * 1e9)
                clock.publish(msg)
                if send:
                    for p in inputs:
                        p.publish(Stamped(payload="obstacles"))

            def run(seconds, send):
                end = time.monotonic() + seconds
                while time.monotonic() < end:
                    beat(send)
                    time.sleep(PERIOD)

            run(1.5, True)
            early = {n: open(logs[n]).read() for n in WATCHDOGS}
            stopped = time.monotonic()
            offset += step
            # The step comes between two messages, and a tick of each
            # watchdog with it: a message sent with it would hide it.
            beat(False)
            time.sleep(PERIOD)
            seen = {}
            while time.monotonic() - stopped < 1.5:
                beat(case == "forward")
                for name, (_, _, _, says) in WATCHDOGS.items():
                    if name not in seen and says in open(logs[name]).read():
                        seen[name] = (time.monotonic() - stopped) * 1e3
                time.sleep(0.002 if case == "backward" else PERIOD)
        finally:
            for p in procs:
                p.terminate()
            for p in procs:
                p.wait()
        for name, (_, window, tick, says) in WATCHDOGS.items():
            at = seen.get(name)
            what = "no alarm" if at is None else f"alarm {at:.0f} ms after the step"
            if says in early[name]:
                ok, what = False, "alarm before the step"
            elif case == "forward":
                ok = at is None
            else:
                # The last message went out up to one period before the stop.
                ok = at is not None and \
                    window - PERIOD * 1e3 - 5.0 <= at <= window + tick + NOISE_MS
            print(f"{case:8} {name:18} {what}: {'ok' if ok else 'FAIL'}")
            if not ok:
                failed.append(f"{case} {name}")
    rclpy.shutdown()
    if failed:
        sys.exit("FAIL: " + ", ".join(failed))


main()
