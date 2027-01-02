# Real-Time Scheduling Guide

`play_launch` can apply Linux real-time scheduling — `SCHED_FIFO`/`SCHED_RR`
policy, RT priority, CPU affinity, utilization clamps, and (since phase 60)
`SCHED_DEADLINE` reservations — to every process it launches, driven by a
portable scheduling spec. It works **without root**: the privileged syscalls
(`sched_setattr(2)`, `sched_setaffinity(2)`) are delegated to a small
capability-holding helper, granted by `play_launch setcap`.

Since Phase 41, the recommended model is **derive + override**: a named
mapper derives priorities from your launch file + contract's declared rates
and deadlines; a small platform file supplies platform facts (the priority
band, isolated CPUs) and explicit per-node pins. You stop hand-writing every
priority number — you write the mapper and the exceptions.

Since Phase 78 the mapper's input - each node's timer rate, deadline,
effective criticality, paths and the routes of the event chains - is derived
from the resolved model by ros-launch-manifest's `derive` crate
(`ros_launch_manifest_derive::mapper_input_from_model`), the same function
nano-ros hands its RTOS realizer. `play_launch` adds only what the model does
not carry: the platform file's per-node budgets. One derivation, two
consumers: the same launch tree and contract rank the same way on both.

```
you write                          play_launch resolves          the kernel sees
─────────                          ────────────────────          ───────────────
launch file + contract   ──┐
  (rates, deadlines)        ├──►  mapper derives  ──┐
platform file: resources ──┘                        ├──► SchedPlan ──► per-THREAD
platform file: overrides ───────────beats derived────┘   FQN → task      SCHED_FIFO/RR
                                                                        + priority + affinity
```

This guide explains the configuration structure and, precisely, how each
piece of configuration maps onto the processes and threads the kernel
actually schedules.

**One artifact (Phase 46, hard-removed the alternative in Phase 47):**
`play_launch resolve`/`dump` merge the launch file, contract, and
platform file into one `system_model.yaml` — structure, contracts, and the
**applied schedule** (`execution.tasks` + `execution.bindings`; the model is
input-plus-applied-outcome — it does not embed the mapper's full resolved
plan, a direction that landed and was deliberately reverted, see §1.3).
`play_launch up --model system_model.yaml` spawns and applies scheduling straight
from those tasks/bindings; nothing is re-derived at runtime. `record.json`
is no longer produced by anything (Phase 47.B2) and plays no role in the
scheduling apply-layer this guide describes.

A **task** is one named set of scheduling parameters (policy, priority,
core, budget) and the nodes bound to it; on Linux play_launch applies a
node's task to every thread of its process. Before 0.27 (ros-contract v0.3.10) it
was called a *tier*. Since 0.28 (ros-contract v0.3.11) the model stores the tasks <!-- terms: allow -->
under `execution.tasks` (schema 5; an older model's `execution.tiers` is <!-- terms: allow -->
read for good), and a nano-ros `system.toml` that writes `[tiers.*]` or <!-- terms: allow -->
`group_tiers` is refused, naming the new key;
`play_launch migrate <system.toml> --write` rewrites it.

## Quick start

A runnable copy of this example lives at `tests/fixtures/rt_workspace/` — a
real colcon workspace (`rt_demo`: a 100 Hz sensor publisher, a pinned control
node, and one composable filter) with the launch file, contract, and
platform files committed:

```bash
just build                       # dev loop: reapplies helper capabilities itself when it can
play_launch setcap               # ...otherwise grant them: re-run after EVERY build
cd tests/fixtures/rt_workspace
just build                       # colcon build of the rt_demo package
just check                       # validate contracts + scheduling, several ways
just run-derived                 # launch — NO --sched flag: channel resolution finds it
```

`just run-derived` runs `play_launch launch rt_demo bringup.launch.xml
--sched-apply warn` with no `--sched` at all. Channel resolution (below)
discovers `launch/bringup.system.posix.yaml`, the provider platform file
shipped next to the launch file, and applies the plan it derives.

While it runs, prove every thread of the control node got the policy:

```bash
ps -eLo tid,cls,rtprio,psr,comm | grep control_node
```

(`just verify-sched-rt` at the repo root demonstrates the same check
end-to-end against a generated spec.)

The provider platform file (`launch/bringup.system.posix.yaml`) that drove
this — a mapper plus platform facts plus one explicit pin, no hand-assigned
priority table:

```yaml
target: posix
priority_assignment: chain_aware        # the committed file; rate_monotonic is the simplest alternative

resources:
  rt_priority_band: { min: 10, max: 40 }
  isolated_cpus: [0]

overrides:
  control_node: { priority: 20, core: 0 }
```

`sensor_node` and `filter_component` get their priorities **derived** —
under `rate_monotonic`, from the 100 Hz timer the contract declares (and the
rates the graph propagates from it); under the committed `chain_aware`, from
their position on the derived `points_to_cmd` route (§1.7). `control_node`
is **overridden** to an explicit pin (overrides always beat derived values).
A node with no rate/deadline facts and no override — `perception_container`,
the empty container shell — lands in the non-RT default task automatically.

No `sudo` anywhere. Nothing runs as root.

---

## 1. Configuration structure

Three files, three roles, one file each:

| file | portable? | contains |
|---|---|---|
| **Launch file** (XML) | — | the graph SSoT: nodes, containers, composables, namespaces |
| **Contract** (`<stem>.contract.yaml`) | yes | platform-agnostic constraints: rates, deadlines, `criticality` |
| **Platform file** (`<stem>.system.<target>.yaml`) | per-target | platform facts (priority band, isolated CPUs) + explicit overrides, for ONE target |

The scatter across three files/formats is deliberate (ROS compatibility for
the launch file; separation of platform concerns for the other two) — see
[design §1](../superpowers/specs/2026-07-16-rt-config-v2-design.md#1-principles-revised).
`check --explain` (§1.3 below) answers the "information is scattered"
complaint by presenting the merged view without merging the storage.

### 1.1 The mapper — deriving instead of hand-writing

The platform file names a **mapper** — a named algorithm that turns your
launch+contract's declared rates/deadlines/criticality into priorities,
within the platform facts you give it:

```yaml
target: posix
priority_assignment: rate_monotonic     # or: deadline_monotonic, chain_aware, response_time, manual
resources:
  rt_priority_band: { min: 10, max: 40 }   # the mapper's working range
  isolated_cpus: [0]
```

Built-in mappers:

| mapper | derives from | ordering |
|---|---|---|
| `rate_monotonic` | the node's fastest timer trigger (`trigger: { timer: { rate } }` on one of its paths); a topic's `rate` or a publisher's `min_rate` is a promise the runtime monitors read, never a rate the mapper ranks by (Phase 78) | higher rate → higher priority |
| `deadline_monotonic` | the node's tightest declared path `max_latency` | tighter deadline → higher priority |
| `chain_aware` (Phase 44, routes derived since Phase 68) | the routes **derived** for each `event_chains:` entry (§1.7) plus the same rate/deadline facts as a fallback for everything not on a route | route members ranked by criticality + drain-toward-sink; everything else falls back to criticality-bucketed RM/DM |
| `response_time` | `chain_aware`'s order, each node's `budget` and the limits in the contract | `chain_aware`'s order where the response-time analysis meets every limit with it; otherwise the best order a search finds |
| `manual` | nothing: every node starts in the default task | `overrides:` alone place nodes (§4) |

**Which one to choose:**

- **Every real-time node has a `budget`: `response_time`.** It keeps `chain_aware`'s plan
  whenever that meets the limits, and looks for another only when it does not.
  [`play_launch measure`](#121-budget--and-where-the-number-comes-from) gives you the
  budgets.
- **Budgets are missing: `chain_aware`.** Without them `response_time` has nothing to
  analyse. With some of them missing it counts too little work and moves only the nodes
  that have one.

Behind this are two systems of four real nodes, each on one CPU of one laptop, 20 minutes
a run: `chain_aware` missed 47,540 limits in one, `deadline_monotonic` 4,753 in the other,
and `response_time` none in either
([study](../research/linux-rt-study.md#which-order)). On two and three CPUs, `response_time`
with CPUs of its own choice missed none in two more systems, where `chain_aware` with one
set of CPUs or with CPUs chosen by hand missed 29,727 and 3,564. A search for 30 nodes on
three CPUs took 2.5 s. **Not tested with real nodes:** larger systems, and any other
computer, a Jetson Orin included. State each node's `sleep_setup` (§2.10): without it the
search does not count how late a timer can be set, and can choose a plan that `check
--explain` then finds too slow.

`rate_monotonic`/`deadline_monotonic` rank each node from **its own**
declared facts in isolation — a good fit when nodes don't need end-to-end
budget reasoning across a pipeline. `chain_aware` is for a
multi-node causal pipeline with a budget that matters end-to-end (a
sensor→filter→control path, a perception→planning→control corridor). It
ranks the members of a derived route by their position in the pipeline
(drain-toward-sink) instead of their local rate/deadline alone, and the
end-to-end budget you state gets `chain-latency` /
`chain-sampling-feasibility` checking for free. With no `event_chains:`
declared, `chain_aware` degrades to exactly the criticality-RM/DM fallback
(§1.7), so it needs no chain either.

**`response_time` acts on the analysis** where the others are only judged by it.
`chain_aware` puts every feasible chain above all other work, so a 100 Hz controller
beside a slow chain can miss its limit although another order serves both. With
`response_time`, play_launch analyses `chain_aware`'s order first and keeps it if every
`max_latency` is met. If not, it searches for an order that meets them, CPU by CPU:

- It chooses a CPU from `resources.isolated_cpus` for each real-time node or container
  that has none in `overrides:`, always one and never several. Each goes where the
  analysis leaves the most room, and if a limit is missed it tries moving them. Without
  `isolated_cpus` it chooses no CPU and says so.
- It never puts two nodes on one CPU that may exchange messages through Fast DDS's shared
  memory ([2.10](#210-response-times-before-a-run)). With too few CPUs for that, the rest
  get none, with a warning; `--sched-apply strict` refuses to start. With
  `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` or Cyclone DDS there is no such limit. So `check` in
  the same environment as `launch`, or the two can choose different CPUs. A model records both
  variables (`meta.middleware_env`), and `play_launch up` warns with
  `middleware-env-differs` where one means something else than it did when the model was
  made.
- It moves only nodes with a `budget`, one CPU and no priority or policy in `overrides:`
  to another priority. It never changes an override.
- Composables that share a container's thread are not moved. The container has one priority.
- `check` prints each CPU it chose, each node that moved, from which priority to which, the limits that forced
  it, and each node it could not move and why. A warning lists the limits still missed when
  it finds no order. With six units or fewer on the only shared CPU it has tried every
  order, and says that there is none; otherwise there may be one that it did not find.
- The search counts the host terms that the platform file states under `measured.<target>`
  (the kernel's release latency, interrupts, the middleware's threads), so state them there
  once you have measured them. It does not use `--host`, which `launch` does not take: the
  two must choose the same plan. What is not stated is not counted, and the search leaves
  each node as much room as it can. `check --explain --host` then says whether the plan
  holds on that host, and it is not a guarantee until that says so.

All derived mappers spread the ranking linearly across
`resources.rt_priority_band`; a node with no matching fact (no timer path
for `rate_monotonic`, no declared path for `deadline_monotonic`, not on a
chain and fact-less for `chain_aware`) falls into the **default task** —
`SCHED_OTHER`, unscheduled, reported as such by `--explain`.

**The band is spread over distinct FACTS, not over nodes** (the tie-collapse
rule; since manifest `v0.1.38` this is how the simple mappers behave too).
Nodes whose ranking fact is *exactly* equal — two 100 Hz timers, two 20 ms
deadlines — collapse into **one task at one priority**, named after the fact
they share (`rate_hz=100`) rather than after one member. Four nodes at two
rates therefore take two levels of the band, not four. Equality is exact and on
the value as declared: 30 Hz and 30.000001 Hz do not tie, and nothing is
rounded into one — the collapse states a fact the contract already carries, and
a tolerance would invent one it does not. The earlier behaviour spread equal
periods to *unequal* priorities broken by node name, which is an ordering
rate-monotonic theory does not license and the contract never stated.

A task holding more than one node then needs an answer to what a tie *means*
under Linux. Tied nodes run under `SCHED_FIFO` and take turns first-come: a
callback runs until it finishes or blocks, then the next tied node that is
ready runs. `check` reports each tie as information, naming the nodes. The
response-time bound `check --explain` prints covers this, provided no callback
suspends or yields partway through its run.

No mapper gives a tie `SCHED_RR`. Round-robin's slice can expire partway
through a callback and hand the CPU to an equal, which the response-time
analysis does not model, so a bound for such a tie would prove nothing about
the run. An explicit `sched_class: SCHED_RR` override is still honoured, and
`resources.rr_timeslice` still records the host's slice, a global sysctl
(`/proc/sys/kernel/sched_rr_timeslice_ms`). Break a tie you care about with an
`overrides:` pin (§1.2), which always wins.

Add a per-node `criticality: high | medium | low` hint to the **contract**
(not the platform file) if you want to record which nodes matter most — it's
a mapper hint with no numbers attached. `chain_aware` uses it (derived routes
are ordered by criticality, and nodes on no route bucket by it before their
rate/deadline budget); `rate_monotonic`/`deadline_monotonic` ignore it.
Since Phase 72 the label is itself a consequence where a `hazards:` block
reaches the node, and since phase 90 writing it there is an error: `check`
reports `derivable-criticality` when the label agrees with the
hazard-derived value and `criticality-mismatch` when it does not, and the
fix for both is to delete the label. On a node no hazard reaches the label
stands, and it is what the mapper reads there.

### 1.2 The platform file — facts + overrides

```yaml
target: posix                     # required; must match --target
priority_assignment: rate_monotonic

resources:                        # platform facts the mapper works within
  rt_priority_band: { min: 10, max: 40 }   # POSIX RT range: 1..=99
  isolated_cpus: [0]

overrides:                        # explicit pins — always beat derived values
  control_node: { priority: 20, core: 0, sched_class: SCHED_FIFO }   # sched_class optional; FIFO if omitted
```

- **One file per target.** `posix` is the only target `play_launch` itself
  applies; RTOS targets (`zephyr`, `freertos`, ...) are separate files
  consumed by nano-ros through the identical shipping channels (§1.4) — no
  shared file, no section-level merging, so a Linux integrator and a board
  integrator never fight over one file.
- **Overrides selector**: full FQN or bare node name. An override naming a node with no
  timing facts **promotes** it into RT scheduling (a pin is an explicit
  statement — `SCHED_FIFO` unless the override itself says otherwise). An
  override matching nothing warns, never errors.
- **Band clamp / contradiction checks** (design §6): a derived-or-overridden
  priority outside `rt_priority_band` warns and clamps under
  `--sched-apply warn`, errors under `strict`. A final priority order that
  contradicts the contract's own rate/deadline order (e.g. a slower node
  pinned above a faster one) is always a warning, citing both the contract
  and the platform file.

### 1.2.1 `budget` — and where the number comes from

An override may declare `budget`, the node's execution cost per invocation,
written with a unit (`8081us`, `8ms`).
It is what a `SCHED_DEADLINE` reservation's runtime is built from, so it is CPU
time, not elapsed time — and it is the one field you should never guess:

```yaml
overrides:
  obstacle_detector: { budget: 8081us }
```

Alone, a budget schedules nothing. A composable that has only this keeps its
container's schedule.

`play_launch measure` produces it from a run:

```bash
# 1. record a run with interception on (config: `interception: { enabled: true }`)
play_launch launch my_pkg bringup.launch.xml --config cfg.yaml

# 2. turn that run into a pasteable fragment
play_launch measure play_log/latest --model system_model.yaml
```

```yaml
overrides:
  /safety/brake_controller:
    # brake: cost p50 3.03 p99 3.07 max 3.15 ms   n=1977 callbacks
    #   of which up to the publish: p50 3.00 p99 3.02 max 3.04 ms; the rest is what the callback and
    #   its executor do after it
    #   plus its executor's work before it: p50 48 p99 71 max 91 us, in its own process as it was (callbacks seen: 3)
    #   seen first in a wake-up 1977 times, followed by another callback 0, last 1977
    #   response min 3.01 p50 3.02 p99 3.04 max 6.13 ms (cost + preemption + wakeup)
    # budget is built from the parts, so it holds wherever in a wake-up a callback ran:
    # its own work up to its publish, plus the largest work its executor had from the
    # start of a wait (91 us, before the subscription to /perception/objects), plus the largest it had after a callback's
    # publish (112 us, after the subscription to /perception/objects). Each is the largest seen in this run, not a bound.
    # Of each callback's share, the tail, from its end to the next return of the wait
    # (#234): 135 us, the largest work after a callback (112 us) plus the largest before
    # a wait returned (23 us, before the subscription to /perception/objects). The budget below holds it.
    budget: 3243us   # measured as run: 3237us

# Not measured — these carry real cost, it just wasn't observable:
#   /planning/planner/replan: declared, but no matching traffic in this run
```

A `budget` written this way holds the executor's work after the callback too
(its *tail*). To charge that work apart, state it as `tail` (ros-contract
v0.3.77) and leave it out of `budget`: `budget` then runs from the return of
the executor's wait to the end of the callback, and `tail` from there to the
return of its next wait.

```yaml
overrides:
  /safety/brake_controller: { budget: 3108us, tail: 135us }
```

`check` charges the tail to every run of the node's callbacks, and the
certificate states it apart (`tail_cost`, `R` to the end of the callback), so
Lean judges a bound that ends with the callback rather than with its tail.
`0us` is refused: leave `tail` out instead.

It prints to stdout and never edits your platform file. Four things to know
before pasting:

- **It reports two numbers.** `cost` is CPU time: the whole callback, up to the
  executor's next wait. `budget` is built from parts (#280): the callback's own work up
  to its publish, plus the largest work its executor had from the start of a wait to a
  callback, plus the largest it had after a callback's publish, each from whichever
  callback of the process it came with. So it holds wherever in a wake-up the callback
  runs, which a run need not have shown: one message can make several callbacks ready,
  and only the first carries the wait and only the last rebuilds the wait set. The
  figure as the run had it is printed beside it, and the line under `cost` says where
  the callback was seen. A timer's own work is its whole job, so for a timer the work
  after it is counted twice; a process none of whose callbacks published gets the
  figure as run. The comment above `budget` also says how much of it is the tail each
  callback leaves: from the callback's end to the next return of the executor's wait,
  plus, where the executor wakes up once more after its callbacks (rclcpp's on Humble),
  the largest such wake-up. A platform file cannot state the tail apart yet. `response` is wall clock from the take to the
  publish, so it holds preemption and DDS wakeup, and nothing after the publish. Seeing 3 ms of cost against 40 ms of response is
  normal on a loaded machine, and declaring the 40 would waste eight times the
  bandwidth the node actually needs.
- **`budget` is per node, `budgets` per path.** Paths that run in one callback, such as
  two outcomes of one subscription, count once, and the comment says so. For a node with
  several callbacks `budget` is their sum, since a run cannot show whether they fall in one
  period, and `budgets` has each path's own:

  ```yaml
  overrides:
    /perception/detector:
      budget: 9500us                             # the reservation, and what no path names
      budgets: { detect: 9100us, report: 400us } # the longest of the callback each runs in
  ```

  The response-time analysis and `response_time` count each callback with its own figure.
  A path without one has `budget`, and so has a service's callback. Paths of one callback
  state the same number; where they do not, the largest counts. A path that the contract
  does not have is an error. A `SCHED_DEADLINE` runtime is always `budget`. A run compares
  each callback with the longest figure of its node only, and `check --explain` says so.
- **`budget` is the observed MAXIMUM**, not p99. Under CBS an invocation
  that overruns its runtime is throttled until the next replenishment, so a p99
  budget turns the slowest 1% of invocations into a full-period stall.
- **Measure quiet, apply busy.** This is what your machine did on that run — it
  is not a WCET, and nothing downstream treats it as proof.

Paths that could not be measured are listed with the reason rather than left
out, because a missing path reads as a path that costs nothing.

### 1.2.2 `reservations:` — `SCHED_DEADLINE`, and why you probably don't want it

Phase 60 made the reservation policy real: with `reservations: required` beside
`priority_assignment:` in the platform file, the resolver turns the real-time band's tasks
into `SCHED_DEADLINE` reservations instead of fixed priorities.

```yaml
target: posix
priority_assignment: chain_aware
reservations: required          # default: off
resources:
  rt_priority_band: { min: 10, max: 40 }
overrides:
  obstacle_detector: { budget: 8081us }     # the runtime — measured, §1.2.1
```

The three parameters are derived, not written:

| parameter | derived from |
|---|---|
| `runtime` | the node's declared `budget` — the **only** legitimate source. A deadline is not a cost |
| `period` | `1/rate`, propagated along the node's chain from that chain's source |
| `deadline` | the declared deadline, else the period |

`reservations:` sits beside `priority_assignment:` rather than in `resources:` because it is
**policy, not a platform fact**, and it is opt-in because reservations are
all-or-nothing within a band: a reserved thread preempts every fixed-priority
thread regardless of priority, so a band holding both loses the ordering the
mapper just computed. A node in the RT band that carries a timing fact but no
`budget` is therefore an error under `required`, naming the nodes — not a
silent fallback.

Two exemptions and one refusal, all deliberate:

- **Containers are exempt** and keep `SCHED_FIFO`. Every launch with
  composable nodes has container processes, in any `--container-mode`, so
  without this nearly every real system would hard-error on a container that
  has no timing facts of its own.
- **A reservation is per-thread.** `play_launch` reserves the thread-group
  leader and leaves siblings on `SCHED_FIFO`; sweeping an 8 ms/100 ms budget
  across a ROS node's ~11 threads would ask admission control for 88 % of a
  CPU. This is unsound for a node whose paths genuinely run concurrently, and
  it is refused where that is detectable (`concurrency:` in the contract).
- **A CPU pin and a reservation are mutually exclusive.** `SCHED_DEADLINE`
  refuses an affinity mask narrower than its root domain, so a derived
  reservation drops any `core:`/`cpus:` pin, with a warning.

**The cpuset precondition — for a reservation, `play_launch` creates nothing.** Because of that
same affinity rule, confining reserved nodes to a CPU subset requires a
restricted *root domain*: an exclusive cgroup v2 cpuset **partition**, which
validates only as a **top-level** cgroup, and which nothing can migrate into
(cgroup v2's common-ancestor rule) — a process must be *started* inside one.
`src/play_launch/src/execution/cpuset.rs` is read-only: it walks this process's
cgroup ancestors, checks the partition **by reading `cpuset.cpus.partition`
back** (writing `root` can succeed and read back `root invalid`, leaving a task
on the full root domain with no isolation at all), and refuses with a message
naming the reason when there is none. `play_launch verify` reports the state.
Provisioning is an operator job, done out of band — and because nothing can
migrate *into* a partition, the script is a **launcher**: it creates the
top-level partition and starts your command inside it.

```bash
sudo scripts/provision_rt_cpuset.sh --cpus 2,3 --user "$SUDO_USER" -- \
    play_launch up system_model.yaml
```

An exclusive partition removes those CPUs from every other cgroup on the
machine for as long as it exists — on a shared host, pick CPUs nobody else
depends on, or test inside a container.

> **Measured, and the opposite of what you would expect: reservations LOSE.**
> Phase 60 W8 ran three arms of `examples/rt_av_demo/` on one CPU against a
> 60 ms deadline — RT off **217/1013** frames missed, `SCHED_FIFO` **9/1030**,
> `SCHED_DEADLINE` **42/1038** — while costing best-effort throughput −16 %
> (FIFO) versus −5 % (DEADLINE). Reservations return most of the throughput and
> give up most of the determinism. "The budgets are too small" was tested and
> rejected: larger budgets were *worse*. The cause is a model mismatch — CBS
> assumes a sporadic release, and an `rclcpp::spin()` event loop is not one. So
> `reservations: off` (the default) with `SCHED_FIFO` is the recommended
> configuration on vanilla `rclcpp`; reserve only when you have measured your
> own workload and it says otherwise. Full result:
> [`docs/reports/rt-mixed-criticality/reservations-result.md`](../reports/rt-mixed-criticality/reservations-result.md).
> Reproduce with `sudo -E just ab3` in `examples/rt_av_demo/`.

### 1.3 `--explain` — the merged view

```bash
play_launch check --sched launch/bringup.system.posix.yaml --explain \
    rt_demo bringup.launch.xml
```

Shape of the output (this one under `priority_assignment: rate_monotonic`; §1.7 step 4 shows
the committed `chain_aware` run):

```
FQN                               CLASS        PRIO  CORE  PROVENANCE
/perception/sensor_node           SCHED_FIFO     40     -  derived(rate_monotonic: 100 Hz → prio 40)
/control/control_node             SCHED_FIFO     20     0  override(control_node)
/perception/filter_component      SCHED_OTHER     0     -  default (no timing facts)
/perception/perception_container  SCHED_OTHER     0     -  default (no timing facts)
system file: explicit(launch/bringup.system.posix.yaml)
contract[scope 0, rt_demo/bringup.launch.xml]: provider(.../launch/bringup.contract.yaml)
```

Two things this shows that surprise people. `filter_component` is *not* ranked
by `rate_monotonic`: its path is `trigger: { input: [...] }` with no timer of
its own, and since Phase 78 a topic's `rate` or a publisher's `min_rate`
is a promise the runtime monitors read, never a rate this mapper ranks by —
that is what `chain_aware` is for (§1.7). And had a second node declared a
100 Hz timer, it would appear on the **same** priority as `sensor_node`, not one
step below it (§1.1's tie-collapse rule).

Every row's `PROVENANCE` column is one of:

| provenance | meaning |
|---|---|
| `override(<key>)` | an explicit `overrides:` entry pinned this node |
| `derived(<mapper>: <fact> → prio N)` | the mapper computed this from a declared rate/deadline |
| `derived(chain_aware: <event chain> segment drain N/M) -> prio N` | `chain_aware` (§1.7) ranked this node as position N of M in an event segment of the route derived for that event chain, drain-toward-sink |
| `derived(chain_aware: <event chain> boundary RM period=Xms) -> prio N` | `chain_aware` ranked this node as a clock boundary on that route, by its own period (RM among boundaries) |
| `default (no timing facts)` | no override, no fact — `SCHED_OTHER`, unscheduled |

The footer lines show exactly which channel (§1.4) supplied the platform
file and each scope's contract — the answer to "where did this number come
from" in one command. Without a resolved platform file, `--explain` prints a
no-op note and exits 0 (it's a decoration on an already-optional feature,
not something that should fail `check`).

`--explain` is not `check`-only, but the two other surfaces differ:

- `play_launch resolve --explain` renders from the **fresh derive**
  that invocation just performed — byte-identical to `check --sched
  --explain` on the same inputs.
- `up --model <model.yaml> --explain` is **degraded by design**: the
  model carries only the applied tasks/bindings, not the mapper's
  diagnostics, so every row reads `derived((applied): task '<name>' → prio
  <p>)` (or `default (no timing facts)`) with a generic footer. Run
  `play_launch check --sched --explain` when you need full mapper
  provenance.

This is a consequence of the model being **input + applied outcome, not the
resolved plan**: the `execution.sched` embedding landed and was reverted
(2026-07-20 decision; `docs/design/system-model-sched-ssot.md` describes the
reverted direction and is superseded). An off-host consumer (nano-ros) reads
the model's *input* layers (`structure`, `contracts`), derives the same
mapper input from them through ros-launch-manifest's `derive` crate (Phase
78: one derivation, two consumers) and runs its own RTOS realizer over the
shared ranking core — the PiCAS priority numbers are the
Linux realization, ignored off-host.

### 1.4 Shipping channels — auto-apply, no flags needed

Both the contract and the platform file resolve through the same three
channels, first-hit-wins, **no merging across channels**:

1. **Explicit path** (`--sched <path>` for the platform file, `--contracts
   <dir>` for the contract overlay root) — always wins.
2. **User overlay**: `<overlay-root>/<pkg>/launch/<stem>.system.<target>.yaml`
   (and `<stem>.contract.yaml`). Overlay-root discovery, first existing of:
   `--contracts <dir>` → `$PLAY_LAUNCH_CONTRACTS` → `$XDG_CONFIG_HOME/play_launch/contracts`
   (default `~/.config/play_launch/contracts`) → `/etc/play_launch/contracts`.
   `--contracts` may be given more than once (autoware-contract #36): the
   roots are searched in the order given and the first that has the file
   supplies it, so a deployment overrides single files of a shared contract
   set (`--contracts my-vehicle --contracts autoware-contract`) without
   copying the rest. Files are never merged; each is taken whole from one
   root.
3. **Provider sidecar**: installed next to the launch file
   (`share/<pkg>/launch/...`, read-only) — the package's shipped default.

**Auto-apply at launch**: when `--sched` is absent, `play_launch launch`
(and `run`) resolve the platform file through these channels and **apply
it** — the provider sidecar is the vendor's trusted default, so RT works
out of the box on an installed system with zero flags. (`up
<model.yaml>` does *not* consult the channels — it applies the tasks
already baked into the model at resolve time.) The overlay
exists to fill gaps (no vendor config, or none for your target) or tweak
numbers that don't fit. `--sched-apply off` disables all applying;
`--sched <path>` bypasses discovery entirely; `check` always validates,
never applies, regardless of channel. `--no-provider-contracts` disables the
provider channel for BOTH contracts and platform files.

`--target <t>` selects which target's file to resolve (default `posix`) —
overlay only ever shadows the provider for the *same* target, so a
board-specific Zephyr overlay can never shadow a Linux provider file.

### 1.5 Adjusting the vendor's numbers — `contract eject`

Editing should never mean patching `/opt`. `contract eject` copies the
resolved provider contract *and* platform file into the overlay tree, ready
to edit:

```bash
play_launch contract eject rt_demo bringup.launch.xml --into /tmp/my-overlay
# Ejected contract: .../rt_demo/launch/bringup.contract.yaml -> /tmp/my-overlay/rt_demo/launch/bringup.contract.yaml
# Ejected platform file: .../rt_demo/launch/bringup.system.posix.yaml -> /tmp/my-overlay/rt_demo/launch/bringup.system.posix.yaml
```

Without `--into`, it writes to the discovered overlay root (same discovery
as above) and errors if none exists. `--force` overwrites an existing
ejected copy; without it, `eject` refuses to touch a destination that
already exists. Once ejected, `play_launch check --contracts <root>` (or
just running normally, if `<root>` is on the discovery chain) picks up your
copy over the vendor's.

### 1.6 CLI summary

```bash
play_launch launch <pkg> <file>                                 # auto-apply via channels
play_launch launch <pkg> <file> --sched <path> [--sched-apply off|warn|strict]
play_launch launch <pkg> <file> --check                                        # pass/fail gate
play_launch check <pkg> <file> [--sched <path>] [--target <t>] [--explain]
play_launch contract eject <pkg> <file> [--target <t>] [--into <dir>] [--force]
play_launch measure <run-dir> --model <model.yaml>              # observed cost -> budget
```

| `--sched-apply` | behavior |
|---|---|
| `off` | resolve + report the task table; **no syscalls** |
| `warn` *(default)* | apply; on failure log a warning, node keeps default scheduling |
| `strict` | any privilege or apply failure **aborts the run** — all-or-nothing RT |

### 1.7 End-to-end budgets — an event chain, with the route derived

A single node's declared rate or deadline (§1.1) only tells the mapper
about that node in isolation. An **end-to-end requirement** is stated as a
**event chain**: a top-level `event_chains:` entry (`paths:` before ros-contract v0.3.20) (root contract or overlay)
naming where the requirement starts, where it ends, and a budget. The
route between those two ends — which nodes, in which order, through which
topics — is **derived** from the `trigger:`/`output:` facts the nodes
already declare, joined through the topic graph. You never write it. Since
Phase 78 the route the mapper consumes comes from ros-launch-manifest's
`derive` crate (`resolve_chains`), so nano-ros derives the identical one; the
`chain-latency` check keeps its own walk in `manifest_graph`. The
`chain_aware` mapper (§1.1) consumes the derived route: it ranks the
route's member nodes by their position in the pipeline instead of their
local facts alone.

> **The rule (Phases 67/68):** a contract states what the code *does*
> (facts: a path's trigger and outputs) and what it must *achieve*
> (requirements: a budget). Anything computable from those two — a route, a
> total, a downstream rate — is derived, never written, because a second
> copy can disagree with the first. The authored-route vocabulary this
> replaced (`chains:` with `segments:`/`via:` hops) is gone: a contract
> still carrying `chains:` or `segments:` is a **parse error** naming this
> replacement. Design of record:
> [`docs/design/contract-primitives.md`](../design/contract-primitives.md).

**The clock-segmented model.** A real pipeline is rarely one unbroken
run of message-driven callbacks — somewhere along it, a node reads its
input from a `timer`-triggered callback instead of reacting to it
directly (a periodic control loop polling the latest state, an EKF
draining a queue on its own clock). That node's timer is a **clock
boundary**: crossing it costs up to one timer period of **sampling
cost**, and no priority assignment can shrink that cost — only the
boundary meeting its own period matters. Between boundaries, a route
decomposes into **event segments** — maximal runs of `trigger: input`
paths — where scheduling *does* control latency: the `chain_aware`
mapper ranks a segment drain-toward-sink (downstream nodes outrank
upstream ones, so in-flight data flushes to the segment's sink instead of
being preempted by fresh arrivals at the head), exactly as PiCAS (Choi et
al., RTAS 2021) prescribes for pure event chains.

> **The same decomposition, drawn.** `ros-launch-manifest` carries three
> figures for this model, added from the Autoware reference-design deck:
> `docs/img/chain-anatomy` (a route's segments and boundaries, and the
> edges a route does not cover), `docs/img/chain-feasibility` (sampling
> cost against two budgets, the infeasible case, and the resulting
> sink-to-source order) and `docs/img/mapper-pipeline` (the agnostic core
> and the two realizers). They are in that repository because the model
> is the crate's, not this runtime's; the pinned tag in `Cargo.toml` says
> which revision you have.

So a derived route decomposes into an alternating `Segment` / `Boundary`
/ `Segment` / ... sequence purely from each node path's own `trigger:`
(no node-kind guessing) — feasibility and priority both fall out of that
same decomposition. The route itself is the critical path of the subgraph
between the two ends, so a fork-join topology contributes `max` over its
branches rather than their sum. Full model + algorithm: [chain-aware
mapper design](../superpowers/specs/2026-07-17-chain-aware-mapper-design.md).

**Authoring workflow:**

1. **Declare node paths with explicit triggers.** Every node path the
   route will run through needs a `trigger:` — `timer`, `input`, `once`,
   or `aperiodic` (§[Path triggers](https://github.com/nano-ros-project/ros-contract/blob/v0.3.6/docs/launch-manifest.md#path-triggers-trigger)
   in the manifest format reference) — and an `output:`. A path with a
   budget of its own declares `max_latency:` (units on the value: `5ms`,
   never a `_ms` suffix in the name). This is `rt_workspace`'s contract,
   minus the endpoint declarations:

   ```yaml
   nodes:
     sensor_node:
       paths:
         tick:
           trigger: { timer: { rate: 100Hz } }   # clock boundary — the one rate fact
           output: [points_raw]
     filter_component:
       paths:
         filter:
           trigger: { input: [points_raw] }        # event segment
           output: [points_filtered]
           max_latency: 5ms
     control_node:
       paths:
         control:
           trigger: { input: [points_filtered] }   # event segment
           output: [cmd]
           max_latency: 10ms
   ```

   The legacy `input:` list is refused (since ros-contract v0.3.15); write
   `trigger: { input: [...] }`, which `play_launch migrate <contract>
   --write` does for you.

2. **State the requirement — the two ends and the budget.** A top-level
   `event_chains:` entry in the root contract (or your overlay) names the topic
   where the requirement starts, the topic where it ends, and the budget.
   Topic names are absolute, because the nodes usually sit in different
   namespaces (§[Cross-scope end-to-end budgets](https://github.com/nano-ros-project/ros-contract/blob/v0.3.6/docs/launch-manifest.md#cross-scope-event-chains)):

   ```yaml
   paths:
     points_to_cmd:
       trigger: { input: [/perception/points_raw] }   # where the requirement starts
       output: [/control/cmd]                         # where it ends
       max_latency: 30ms                              # end-to-end budget
   ```

   Nothing here says which nodes are on the route. Optional requirements
   on the same entry: `max_jitter:` (permitted variation in the end-to-end
   latency — the place jitter belongs, since one publisher's spread does
   not determine it) and `miss:` (what a missed deadline costs and what to
   do about it). The best case `max_jitter` is checked against is measured,
   not written: `play_launch measure` prints it as `measured.paths.<p>.min`
   for the target's platform file. The full key list is the manifest crate's generated
   [format reference](https://github.com/nano-ros-project/ros-contract/blob/v0.3.6/docs/format-reference.md).

3. **`check`.** The same command validates the event chain alongside
   everything else — no path-specific flag:

   ```bash
   play_launch check --sched launch/bringup.system.posix.yaml rt_demo bringup.launch.xml
   ```

   For `points_to_cmd` the derived route is `sensor_node →
   filter_component → control_node`, starting where `sensor_node`
   publishes, and its total is:

   ```
   event segment  = filter's 5 ms + control's 10 ms      = 15 ms
   total          = 15 ms   (inside the 30 ms budget, 15 ms of slack)
   ```

   The chain starts at the publication of `/perception/points_raw`, so
   `sensor_node`'s `tick`, which publishes it, is charged nothing: its
   period and its execution both come before the requirement starts. A
   clock AFTER the stimulus is charged: a timer path that reads the
   chain's data as cached state (`sampled: true`) is a boundary, and
   crossing it costs its *period* plus its own cost, since a message
   arriving just after a tick waits a whole period. A timer that states a
   release jitter (`trigger: { timer: { rate: 100, jitter: 2ms } }`)
   contributes period + jitter: a tick released late is a longer wait on
   the same clock. Those periods are the route's sampling cost.

   The scheduling mapper (`chain_aware`) keeps `tick` in the chain, as its
   stimulus: it ranks it at the chain's head, and charges it nothing toward
   the chain's feasibility. A clock the chain crosses after the stimulus
   that declares no cost of its own is counted at zero, and `check` says
   so rather than treating absent as zero:

   ```
   warning[sched:other]: scheduling: chain '<chain>' is feasible ON INCOMPLETE EVIDENCE —
     boundary <node>/<path> carries no measured WCET, so the sampling cost counted
     it as ZERO execution time. The reported slack is an upper bound on what the chain can afford,
     not a statement about what it costs; supply a WCET to make the verdict mean what it says.
   ```

   The WCET it asks for is `budget` (§1.2.1) — measured, never guessed.

   The rules that grade an event chain, all cross-scope, all reported under
   `── Cross-scope diagnostics ──` (severities in the [manifest format
   reference](https://github.com/nano-ros-project/ros-contract/blob/v0.3.6/docs/launch-manifest.md#static-validation)):

   | rule | severity | fires when |
   |---|---|---|
   | `chain-sampling-feasibility` | warning | sampling cost **alone** meets or exceeds the budget — structurally infeasible; no priority assignment can fix it, only a period or architecture change can. Emitted first, so the structural verdict reads before the budget one |
   | `chain-latency` | warning | the derived route's total (event segments + sampling cost) exceeds `max_latency` |
   | `chain-unrouted` | warning | no route from the chain's inputs to its outputs can be found among the contract nodes (usually a scope with no contract on the way); the warning names the end nothing reads or publishes, and nothing judges the budget until the route is described |
   | `latency-bound-overflow` | error | a child scope's path over the same two ends declares a larger budget than its parent's |
   | `jitter-feasibility` | warning | a declared `max_jitter` is below the sampling jitter the route's boundaries already carry |
   | `jitter-range` | error / info | `max_latency − min_latency` exceeds `max_jitter` when both bounds are declared (error); with no `min_latency` the requirement is reported unverifiable (info) — an absent floor is unknown, not zero |

   The route is searched between the chain's ends only, so a cycle
   elsewhere in the scope does not stop it. When the data crosses a node
   that reads its input as cached state (`sampled: true`) or a service
   call, the route taken is the one with the fewest such reads: every
   feedback loop in a system offers a longer route through more of them,
   and the longest of those is not the chain.

   A cached input is read by the paths that name it in `reads:`, else by
   the node's timer paths:

   ```yaml
   gate:
     sub:
       cmd: {}
       kin: { sampled: true }
     paths:
       fwd:
         trigger: { input: [cmd] }
         reads: [kin]
         output: [out]
   ```

   The read waits for the reader's next release: a timer's period plus its
   jitter, or, for a path released by an input like `fwd`, that input's
   worst gap (its subscriber's `max_outage`, else its topic's period). The
   wait is part of the sampling cost. Where nothing states the gap,
   `read-wait-unknown` names the read rather than charging it nothing in
   silence. It is a warning when the chain's total fits its `max_latency`,
   since that total is then only a lower bound and the chain is not shown
   to fit, and an info when `chain-latency` already reports the total as
   too long. `sampled-unread` warns about a cached input that no
   path reads on a node with no timer, and `reads-unknown` refuses a
   `reads:` that names no cached input of the node.

   Shrink the budget to `10ms` (an overlay is the right place, §1.5) and
   the real warning names the route:

   ```
   warning[chain-latency]: event chain 'points_to_cmd' (scope 0) max_latency_ms (10) is less than
     critical path: /perception/sensor_node -> /perception/filter_component ->
     /control/control_node = 15.00ms
   ```

   A route that crosses a clock after the stimulus also names the split,
   as `= 106.00ms (6.00ms event-segment + 100.00ms sampling_cost)`.

   The same derivation also tells you which of your *other* numbers are
   consequences: a topic's `rate` propagated from the timer that drives
   it, or a publisher's `min_rate` one hop downstream of it, is reported
   as `derivable-rate` / `derivable-min-rate` (info) when it agrees with the
   graph and `rate-mismatch` / `min-rate-mismatch` (warning) when it does
   not. `rt_workspace` deleted every such copy — the 100 Hz timer is its one
   rate fact — and its derived schedule was byte-identical.

4. **`--explain`.** Shows the route's provenance per node — its position
   in the `Segment` → `Boundary` → `Segment` (S·B·S) decomposition, not
   just a bare priority number:

   ```bash
   play_launch check --sched launch/bringup.system.posix.yaml --explain rt_demo bringup.launch.xml
   ```

   ```
   Scheduling (posix, priority_assignment=chain_aware): 4 task(s)
   ...
   FQN                               CLASS        PRIO  CORE  PROVENANCE
   /perception/filter_component      SCHED_FIFO     39     -  derived(chain_aware: points_to_cmd segment drain 2/2) -> prio 39
   /perception/sensor_node           SCHED_FIFO     38     -  derived(chain_aware: points_to_cmd boundary RM period=10ms) -> prio 38
   /control/control_node             SCHED_FIFO     20     0  override(control_node)
   /perception/perception_container  SCHED_OTHER     0     -  default (no timing facts)
   system file: explicit(launch/bringup.system.posix.yaml)
   contract[scope 0, rt_demo/bringup.launch.xml]: provider(.../launch/bringup.contract.yaml)
   ```

   `filter_component` and `sensor_node` show `derived(chain_aware: ...)`
   provenance — a segment drain position or a boundary's period, named
   after the event chain (`points_to_cmd`) whose derived route placed them
   there. `control_node` is overridden (next step). **Read the provenance,
   not just the priorities**: on this three-node fixture, plain budget
   ranking with no route at all happens to produce the same 39/38, and
   the provenance column is the only place the difference shows
   (`segment drain 2/2` versus `non-chain ... budget`). That is how Phase
   68 caught its own first false pass.

5. **Pin overrides — notice the drain-order warning.** An `overrides:`
   entry always beats the route-derived rank, even for a route member —
   but pinning a route's sink *below* its derived rank breaks the
   drain-toward-sink guarantee for the rest of that route, and
   `check`/`launch` say so out loud:

   ```
   warning[sched:override-inversion]: override pins chain member `/control/control_node` to
     priority 20 (derived 40) — below its chain-derived rank; drain-toward-sink ordering within
     its chain is no longer guaranteed
   ```

   This is `rt_workspace`'s own real output — `control_node` is pinned to
   20 by the platform file's `overrides:` (the same placement the fixture's
   `manual.system.posix.yaml` states, see §4), which sits below its
   route-derived 40.
   The warning is informational (the override still wins, deliberately —
   "overrides win" is the same rule as everywhere else in this guide);
   it exists so an override that quietly inverts a route's ordering isn't
   silently invisible.

**Migrating a contract that still says `chains:`.** It no longer parses;
the error names the replacement. Rewrite it as one `event_chains:` entry per
chain: the first `via:` topic becomes `trigger: { input: [...] }`, the last
segment's output topic becomes `output:`, `max_latency:` stays. Drop
`segments:` entirely (the graph knows the route) and drop `semantics:` with
it — nothing ever branched on `reaction` versus `age`; a subscriber's
`max_latency:` and `max_outage:` state staleness (one `max_age:` before ros-contract
v0.3.48). A per-publisher `jitter:` is gone for
the same reason: put `max_jitter:` on the path whose end-to-end variation
you actually care about.

**Runnable example**: [`tests/fixtures/rt_workspace/`](../../tests/fixtures/rt_workspace/)'s
`points_to_cmd` event chain (three nodes, one boundary, one two-node
segment) is exactly the example above — its
[`launch/bringup.contract.yaml`](../../tests/fixtures/rt_workspace/launch/bringup.contract.yaml)
carries the by-hand derivation in its comments, and `just check` in that
directory runs every command shown here. `examples/rt_av_demo/` is the
same shape at a real drain order — `lidar_to_brake`: a 50 Hz lidar
boundary, then a detector→brake segment, under a 60 ms budget — with a
measured result behind it (`just ab`, Phase 57).

---

## 2. How configuration maps to the RT execution model

### 2.1 Launch entities → OS processes

Everything `play_launch` launches is an OS process, and the process is the
unit a platform-file `overrides` selector targets:

| launch entity | OS process | scheduled? |
|---|---|---|
| `<node>` | one process per node | ✅ |
| `<node_container>` | one container process | ✅ (its own task) |
| composable node (`isolated` mode) | one `component_node` process, fork+exec'd by the container | ✅ (its own task) |
| composable node (`observable` mode, the default, or `stock`) | a *thread group inside* the container — no process of its own | ❌ only the container is schedulable |

A task aimed at a composable node is therefore applied only under
`--container-mode isolated`. The default is `observable` (one process per
container, as `ros2 launch` runs it), so pass `--container-mode isolated` when
a platform file schedules composables individually.

### 2.2 Resolution: contract + platform file + launch → plan

At startup, before any process spawns:

1. The launch file is parsed into the shared launch representation (nodes,
   containers, composables, and the namespace **scope table**) that feeds
   the SystemModel (`system_model.yaml` — the one artifact `resolve`/`dump`
   emit and `up <model.yaml>`/`up --model` reads; Phase 47 removed
   `record.json` as a dump/replay artifact entirely).
2. Every entity is flattened to a fully-qualified name — its own namespace,
   falling back to the launch scope's namespace: `/perception/lidar/voxel_grid`.
3. Contract facts (rates, deadlines, criticality) are extracted per node into
   `MapperInput`; the named mapper derives a plan within the platform file's
   `resources`; `overrides` are applied on top (override beats derived,
   always).
4. Validation happens here (priority range, core bounds, band clamp,
   rate/deadline contradictions) — bad specs fail before anything runs, in
   every mode except `warn`'s clamp-and-continue.

Each spawned member is handed its own resolved entry; nothing is re-resolved
at runtime.

### 2.3 Apply timing — and why it's per-thread

Linux scheduling attributes belong to **threads**, not processes. A ROS node
starts as one thread and grows to ~11 (DDS/rmw spawn ~10) within half a second
of exec. `play_launch` therefore applies the task to **every thread**
(`/proc/<pid>/task/*`), and threads created afterwards inherit the policy from
their creator (glibc `PTHREAD_INHERIT_SCHED`):

| entity | applied when | threads at that moment |
|---|---|---|
| node / container | immediately after spawn (~1 ms) | 1 — later threads inherit |
| composable | on its `LOADED` event (after init) | ~11 — the per-thread sweep covers them all |
| respawned process | re-applied automatically on each respawn | — |

Two safety details on the composable path:
- The `ComponentEvent` carries the child's `pid` **and its start time** (the
  PID's kernel birth tick). The apply is skipped with a warning if the live
  process no longer matches — a recycled PID can never be scheduled by
  mistake.
- A composable whose event carries `pid = 0` (non-isolated modes) is skipped.

> Verification caveat: `chrt -p <pid>` reads **only the main thread**. To see
> what actually happened, check every TID — `just verify-sched-rt` does.

### 2.4 Privilege: the RT helper

An unprivileged process cannot request RT scheduling (`RLIMIT_RTPRIO` is 0 for
normal users). `play_launch` solves this without running anything as root:

```
play_launch  (uncapped, links ROS, runs as you)
    │  ApplySched{pid, task}   — pipe IPC, once per process at spawn/load
    ▼
play_launch_rt_helper  (ROS-free, holds CAP_SYS_NICE only)
    → sched_setattr(2) / sched_setaffinity(2) on every thread of that pid
```

- **The policy syscall is `sched_setattr(2)`** (`src/play_launch/src/sched.rs`),
  not `sched_setscheduler(2)`. The older call cannot express `SCHED_DEADLINE`,
  cannot carry a utilization clamp, and has no `sched_flags` field at all — so
  it could not set `SCHED_FLAG_RESET_ON_FORK`, which a `SCHED_DEADLINE` thread
  must have before the kernel will let it `fork(2)`. `libc` exposes neither the
  function nor `SYS_sched_setattr` on x86_64-gnu, so both — and the 56-byte
  `sched_attr` (`SCHED_ATTR_SIZE_VER1`) layout — are declared in that module,
  with a unit test pinning every field offset.

- `play_launch setcap` grants `cap_sys_nice+ep` to the helper (and
  `cap_sys_ptrace+ep` to the I/O-monitoring helper). This is the supported
  path, and the only one available from a `pip install` — the `just` recipe
  below needs a source checkout. File capabilities do not change the user —
  the helper runs as *you*, with exactly one extra permission.
- **The helper acts only for the user who started it.** It refuses a process
  that runs as another user, or that the calling play_launch did not start,
  so a node started through `sudo` in a launch prefix is not scheduled unless
  play_launch itself runs as root. The I/O helper refuses other users'
  processes too.
- **Choose who may run it.** Anyone who can execute the helper can still give
  their own processes real-time priority, and one busy loop at any real-time
  priority can starve the rest of the machine. On a shared machine, limit both
  helpers to one group before granting the capability (changing the owner
  or group drops it):

      sudo chgrp realtime play_launch_rt_helper play_launch_io_helper
      chmod 750 play_launch_rt_helper play_launch_io_helper
      play_launch setcap

- **Re-run it after every rebuild or upgrade.** A file capability is bound to
  the exact CONTENTS of a binary, so replacing the binary drops it. That is the
  kernel being correct rather than a limitation to work around: carrying a
  capability across a content change would grant privilege to code nobody
  vetted. colcon *copies* the helpers into `install/` rather than hardlinking
  them, so every build produces a fresh inode with an empty capability set —
  there is no build that preserves them, and none should.
- **play_launch tells you which case you are in** (issue #0015). `setcap`
  records the path and content hash it granted, so a later run distinguishes
  "never granted" from "granted, and the binary has been replaced since":

      scheduling: no privilege to apply.
        …/play_launch_rt_helper lacks cap_sys_nice — real-time scheduling cannot be applied.
        It WAS granted (2026-08-18 09:00:00), but the binary has been replaced since — a
        rebuild, upgrade or reinstall. A file capability is bound to the exact file contents
        and cannot survive that, by design: …
        This is expected after every rebuild; run `play_launch setcap` to grant …

  Before this both cases printed the same sentence, which told a user who had
  just run `setcap` that they had not.
- **Developer shortcut — not for deployments.** `just setcap` requires a source
  checkout and is a convenience for the edit-build-test loop, not a supported
  install step; use `play_launch setcap` anywhere else. When rootful Docker is
  available, `just setcap` uses
  a throwaway container instead of `sudo`, so the edit-build-test loop needs no
  password. This works because Docker's default capability bounding set already
  contains `CAP_SETFCAP`, granting a file capability requires only
  `CAP_SETFCAP` (not the capability being granted), and the bind-mounted
  directory means the `security.capability` xattr is written to the same inode
  the host sees. It falls back to `sudo` when Docker is absent, and
  *deliberately refuses* rootless Docker: inside a user namespace the
  capability xattr is namespaced (revision 3, carrying a rootid) and honored
  only within that namespace, so `getcap` would look correct while host
  processes still got `EPERM`. Note that this is convenience via privilege you
  already hold — membership of the `docker` group is root-equivalent — so it is
  a developer convenience, not the install procedure.
- The main `play_launch` binary must **never** be capability-granted: a file
  capability triggers secure-execution mode (`AT_SECURE`), the loader ignores
  `LD_LIBRARY_PATH`, and the binary can no longer find its ROS libraries.
  `setcap` strips a stray capability from it automatically; `verify` flags one
  as a fault. This is precisely why the helpers exist.
- The helper's lifetime is managed: it dies with the parent (`PDEATHSIG`), is
  killed on drop, shuts down gracefully on normal exit, and every request has
  a 5 s timeout — a wedged helper degrades per `--sched-apply`, never hangs
  the launch.
- Running as **root** still works (`sudo -E`, with `LD_LIBRARY_PATH`
  re-injected): the syscalls are then made directly, no helper needed. This is
  the fallback, not the recommended path.
- IPC cost is control-plane only: one round-trip per process at
  spawn/respawn/load. Steady-state cost is zero — the kernel does the
  scheduling from then on.

### 2.5 What the kernel ends up with

For a node overridden to `{ priority: 20, sched_class: "SCHED_FIFO", core: 0
}` (or derived to an equivalent plan entry):

- every thread: policy `SCHED_FIFO`, `rt_priority 20` — preempts all
  `SCHED_OTHER` work on its CPU; among RT threads, higher priority wins;
  `SCHED_RR` additionally time-slices equal priorities
- every thread: affinity mask `{0}` — the whole process is pinned to CPU 0
- unassigned (default-task) nodes: untouched — normal `SCHED_OTHER`

Kernel-level notes:
- **RT throttling**: by default Linux caps RT execution at 95% of each second
  (`sched_rt_runtime_us`), so a runaway FIFO loop cannot wedge the machine.
- On kernels with `CONFIG_RT_GROUP_SCHED`, a cgroup with `rt_runtime = 0` can
  still refuse RT even with the capability — you'll see `EPERM` despite a
  correct setup.
- **`SCHED_DEADLINE` is applied** (phase 60), under `reservations: required` —
  see §1.2.2 for how `runtime`/`deadline`/`period` are derived, the cgroup v2
  cpuset partition it requires (and refuses clearly without), and the measured
  result, which says fixed priority is the better trade on vanilla `rclcpp`.
  For a reserved node the kernel ends up with: policy `SCHED_DEADLINE`,
  `sched_runtime`/`sched_deadline`/`sched_period` in nanoseconds,
  `SCHED_FLAG_RESET_ON_FORK` set (the kernel refuses to `fork(2)` from a
  deadline thread without it), no affinity mask, and its sibling threads on
  `SCHED_FIFO`.
- `SCHED_FLAG_RESET_ON_FORK` is set **only** for `SCHED_DEADLINE`, never for
  `SCHED_FIFO`/`SCHED_RR`: the kernel resets scheduling in `sched_fork()`,
  which runs for *thread* creation too, so setting it on a FIFO node would undo
  the per-thread sweep that §2.3 exists to perform. Measured, and locked by a
  test.
- A `uclamp_min` on an RT policy is a **no-op** — `SCHED_FIFO`/`SCHED_RR`
  already default to 1024/1024. `check` warns rather than silently doing
  nothing.

---

### 2.6 The host, and locked memory

A schedule alone does not bound a delay. At launch play_launch reads what else
real-time work depends on and names each weakness: a kernel that is not
PREEMPT_RT, a CPU frequency that changes with load, a deep idle state, a second
online CPU on a real-time core, CPUs of different types where a node may run on
any, device interrupts on the real-time CPUs, transparent huge pages, and memory
that is not locked. The same list is in `play_launch verify` (for all
CPUs), on the Health page (`rt_host`) and, with every value read, in
`play_log/<run>/host_model.json`. It does not stop a launch, `strict` included.

The host is read again every minute while the run goes. A premise weaker than
it was at launch (a real-time CPU's governor set back to `powersave`, real-time
throttling turned on, an interrupt that starts on a real-time CPU, swap turned
on while memory is not locked) is a `rt_host_changed` warning on the Health page, open while
the change lasts and kept in `health.jsonl`. A throttle that engaged at any
point of the run fails the `throttling` premise in `premises.json`, even if it
was turned off again. A CPU partition that stops holding is `rt_partition_lost`.

**Best-effort work starved.** With the limit off, real-time work can take a
CPU whole, and every other thread there waits until it stops. With
`--host play_log/<run>/host_model.json` naming the limit, `check --explain`
reports each CPU whose real-time work can fill a period
(`best-effort-starved`), says when that is not known because a cost is missing
(`best-effort-share-unbounded`), and, with the limit on, each CPU whose
real-time work reaches it, where the kernel would stop a real-time node partway
(`rt-throttle-engages`). Without the limit read, it says the share was not
judged (`best-effort-share-unread`, info). On a 6.12 or later kernel the fair server guarantees
ordinary threads a share of each CPU, so `best-effort-starved` is not judged
there. While a run goes, the Health page reports a best-effort node whose
thread waited to run for most of 5 s and barely ran (`be_starved`), for nodes
that may run on a real-time CPU; on a kernel that does not keep a thread's wait
time it says the check is not running (`be_starvation_unwatched`).

Two of these are judged for each real-time node before a run, when you pass
`check --host play_log/<run>/host_model.json`:

- `core-types-mixed`: its CPUs are of different types (P-cores and E-cores), so
  one `budget` does not hold on all of them. Give it CPUs of one type and measure
  its budget there.
- `core-shared`: its core has two CPUs online (hyperthreading), and a thread on
  the other one slows it. Take one of them offline.

`check --explain` prints what the guarantees assume for your plan, and whether
each assumption is enforced, monitored or only assumed.

**Locked memory.** A page that is not in RAM makes a thread wait for the disk.
play_launch can lock a real-time node's memory before its `main()` runs:

```yaml
# --config file
realtime:
  lock_memory: auto      # auto (default) | on | off
```

- `auto` locks only when the user's locked-memory limit is unlimited. To allow
  it, put `<user> - memlock unlimited` in a file in `/etc/security/limits.d/`
  and log in again.
- `on` locks under any limit. **A node that reaches the limit aborts**: with a
  hard limit of 100 MB the demo talker does.
- Only nodes with a real-time policy are locked. Each costs memory, mostly
  thread stacks: the demo talker goes from about 10 MB to about 95 MB.
- This happens on `launch` and `up`, not on `run`.

The Health page reports `rt_memory_not_locked` when a lock was asked for and the
kernel holds none, and `rt_disk_fault` when a real-time node waited for the disk
more than a minute after it started.

**Parameters are not compared.** In other runs play_launch asks each node for its
parameters, 15 s after startup completes and every 10 minutes after that, and
the Health page reports one that differs from the launch. Asking takes CPU time
from real-time nodes at their own priority, even when it is another node that is
asked, so a run with real-time nodes does not do it. The Health page says so
(`param_unchecked`), and a mix of sim time and wall time then goes unreported
too. To compare them anyway:

```yaml
realtime:
  check_parameters: on   # auto (default) | on | off
```

**Delays from the machine's own devices.** Isolating CPUs does not stop all of
them. Two found on a laptop
([study](../research/linux-rt-study.md#3-what-delays-a-real-time-thread)), neither fixed by `isolcpus`:

- An Intel graphics chip that wakes from power saving held one CPU at a time for
  about 1 ms, every 20 to 39 s. Keep it awake: write `on` to
  `/sys/bus/pci/devices/0000:00:02.0/power/control` as root, from a udev rule if
  it is to last. play_launch does not detect this one.
- Wi-Fi interrupts stayed on the reserved CPUs despite `irqaffinity`. The host
  check above reports them. Move each with
  `/proc/irq/<n>/smp_affinity_list`, after every boot.

Look for such delays with `cyclictest` or `rtla timerlat` for an hour under load
before you trust a real-time plan.

### 2.7 Unplanned threads on the real-time CPUs

A pinned node still shares its CPU with anything else that runs there. A
real-time thread the plan does not have can delay it, and nothing in the node's
own output shows that. play_launch can watch those CPUs:

```bash
play_launch setcap --watch-cpus
```

This grants `CAP_BPF` and `CAP_PERFMON` to a third helper,
`play_launch_bpf_helper`. **These are stronger than the other two
capabilities**, so plain `setcap` does not grant them. The helper loads one
program that is compiled into it, attaches it, and gives both capabilities up
before it answers anything else. Limit who may run it as in §2.4.

Once granted, `launch` and `up` watch by themselves when every real-time node
has a CPU list. The Health page then reports:

- `rt_foreign_thread`: a real-time process the plan does not have ran on such a
  CPU, for 100 us at a stretch or for 1% of 5 seconds;
- `rt_foreign_unnamed`: the same, by real-time threads the watch had no room
  to name. It keeps 64 per CPU and gives a place back once its process joins
  the plan or its thread has not run for 10 s, so this is rare; it can also be
  a node that ran before its schedule was set;
- `rt_cpus_not_watched`: the watch was granted (`--watch-cpus`) but does not
  run, because the kernel refused the program or the helper stopped. No other
  issue in this list can be raised then, so their absence says nothing;
- `rt_displaced`: a planned node was ready and the kernel ran ordinary work
  instead, because real-time threads had used up the share of a CPU that
  `kernel.sched_rt_runtime_us` allows (95% by default).

`play_log/<run>/rt_cpus.json` has everything counted, below those limits too,
with the time of ordinary threads. Interrupts are not counted. The program adds
20 to 170 ns to every context switch on the machine while the launch runs, and
about 320 ns on a watched CPU that has more than 64 unplanned real-time threads;
`realtime: { watch_cpus: off }` in the `--config` file turns it off. It needs a
kernel with type information (`/sys/kernel/btf/vmlinux`), which some vendor
kernels lack, and does not work inside a container.

**Keeping other programs off (experimental).** A launch can also give the
real-time nodes CPUs that no other program can use. On one laptop, such a
partition and `isolcpus` showed no difference in the worst case in two runs per
method: at most 34 us for a `cyclictest` wake-up, and 11.95 ms for the data age
of a three-node chain
([study](../research/linux-rt-study.md#4-keeping-other-programs-off-a-cpu-partition-or-isolcpus)).

```bash
play_launch setcap --partition-cpus
```

This grants `CAP_DAC_OVERRIDE` to a fourth helper,
`play_launch_partition_helper`. **That capability ignores file permissions, so
treat it as close to root**, and limit who may run the helper as in §2.4:
whoever can run it can take CPUs from the other users of the machine, all but
one, and leave the memory and task limits of their own login session. `setcap`
does not change who may run it, so on a shared machine do that first:

    sudo chgrp realtime play_launch_partition_helper
    chmod 750 play_launch_partition_helper

The helper takes only CPU numbers. A planned node is started through it: the
helper moves itself into the partition, gives up its capability and becomes the
node.

Once granted, `launch` and `up` make the partition by themselves, and it goes
when play_launch ends, also after a crash. `realtime: { partition_cpus: off }`
in the `--config` file turns it off. play_launch warns and goes on without one
when:

- a real-time node has no CPU list, or another node is planned on some of the
  real-time CPUs and on others too;
- under `--container-mode isolated`, a composable and its container are not both
  planned on the real-time CPUs, or both off them;
- `cgroups.limits` is set, since a node cannot be in both groups;
- the machine was booted with `isolcpus`: turning partitions on would let every
  program onto those CPUs until the next reboot;
- play_launch itself was limited, with `taskset` for example, to real-time CPUs
  only;
- no CPU would be left for other programs, or one of the CPUs is offline or in
  another partition;
- it runs in a container.

`check` names the first and the sixth of these before a run:
`partition-unplaced` (info) for real-time nodes with no CPU list,
`partition-straddles` for a node planned on real-time CPUs and others, and,
with `--host play_log/<run>/host_model.json`, `partition-cpu-offline` and
`partition-no-room` against that host's online CPUs.

The Health page reports `rt_partition_lost` when the kernel gives the partition
up during the run. The kernel's own threads and interrupts can still run on
these CPUs. Reservations (`SCHED_DEADLINE`) do not use this partition yet.

### 2.8 Callbacks that overrun or block

With interception on, play_launch reads what each callback of a real-time node
used. A contract turns interception on; `--interception on` does it without
one. No privilege is needed. The Health page reports:

- `rt_budget_exceeded`: a callback used more CPU time than the node's `budget`
  in the platform file. A budget on a `SCHED_FIFO` node schedules nothing; it is
  only compared. On a PREEMPT_RT kernel see "The CPU clock can miss time" below.
- `rt_callback_blocked`: a callback gave up the CPU, for a sleep, a lock, a file
  or a device. This is information: the middleware's own locks count too.
- `rt_tie_unyielded`: play_launch's executor, which runs a container's real-time
  composables by rank, looked for work without first letting the threads of its
  own priority run (#661). The response times count its less urgent callbacks
  once only because it does, so `premises.json` then records `ranked_ties`
  failed and `check --explain --against` lowers the bounds that rest on it.
- `rt_sent_several`: a callback published more than one message in a run on a topic
  that a real-time node subscribes to (#393). `check --explain` releases a
  subscriber once for each run, so its response times can be too short then. Not
  seen: messages that another thread published, and those rclcpp hands over inside
  one process.
- `rt_out_of_order`: a callback took a message after one that the same sender
  published later. `check --explain` counts a callback's runs in the order their
  messages were sent, so a response time below its busy window can be too short then.
  `callbacks.json` has how many messages were judged (`order_judged`) and how many were
  not (`order_unjudged`): a stamp that was published twice or by a program play_launch does
  not see, the last ones of a run, and every stamped message once play_launch lost events
  (`order_lost`; `interception.ring_capacity` makes room). A
  message without a stamp is not judged on Cyclone DDS, which gives no sequence number, nor is
  one that rclcpp hands over inside a process.

`play_log/<run>/interception/callbacks.json` lists every such callback with its
runs, CPU time, elapsed time and longest wait. The CPU time includes the take
and the executor's few microseconds. Blocking is not judged for a node with a
multi-threaded executor, and its elapsed time and longest wait are left out
(`null`): a thread whose callback returned waits on the executor's lock until
its next wait, and that wait is not the callback's. The budget is judged on CPU
time, so it holds there too. A timer inside a container shared by several nodes
is left out. One more row for each process counts the times its executor woke up and waited
again with no callback to run, and the most CPU time one of them took (`no callback (the
executor woke up and waited again)`, #280). That time is in no callback's cost and in no
budget. The cost is about 0.5 us before and after each callback, in
real-time processes only.

**The CPU clock can miss time** (#471). A PREEMPT_RT kernel can take time that a
thread ran off its CPU clock: up to one tick (1 ms at `CONFIG_HZ=1000`) for each
stretch it runs. It happens when a more urgent thread preempts a soft interrupt, for
example while an ordinary thread sends a UDP message. In a test made to provoke it,
one callback-like job in four lost all of its 0.2 ms.

- A callback that kept the CPU is charged the time on the wall, interrupts
  included, so its figure is never too low.
- For any other, the possible loss is counted. `interception/callbacks.json` counts
  the runs that may have been over their budget (`may_be_over`). The
  `callback_costs` premise then reads as unknown for that node, so it backs no
  proved bound. `measure` prints `MAY BE TOO LOW` and the most such a callback may
  have taken; it adds no margin to the budget.
- A boot option switches the accounting off: `tsc=noirqtime` on x86, `irqtime=0` on
  arm64. A kernel built without `CONFIG_IRQ_TIME_ACCOUNTING` does not have it. This
  is by the kernel's source; we have not tested it. The Health page and `play_launch
  verify` name the option for your host.
- With the accounting off, a thread's clock includes the interrupts that came while
  it ran, so measured budgets are higher. That is the safe side. Do not compare
  figures measured with it on and off.

### 2.9 The contract is judged above your nodes

Real-time nodes can take all the CPU time ordinary programs would get,
play_launch included. So when the plan has real-time nodes and a contract is
enforced, play_launch judges the contract on a thread of its own:

- `SCHED_FIFO`, one priority above your highest real-time node (at most 98), set
  through the same helper as your nodes' scheduling;
- on the CPUs your real-time nodes do not use. If they use all of them, or one
  has no CPU list, the thread can run on any CPU, and then **it can delay your
  nodes**;
- for at most 2 ms of CPU time in each 10 ms, plus one batch of 64 events and
  the check for silent topics. Charge this to your nodes when they share a CPU
  with it. More events than fit wait for the next 10 ms.

The Health page reports `monitor_late` when an event or a silence could have
waited longer than a bound to be judged, and `monitor_not_scheduled` when the
thread lost its priority. `monitor_late` gives the latest wait, the longest
over the run and the share of sweeps that were late; it is a warning when the
thread is real-time, or when 5% or more of the sweeps were late, and then stays
open for the rest of the run. Without a real-time plan the thread is an
ordinary one, so on a loaded machine detection time is not bounded: at the end
of such a run play_launch logs `detection not bounded: ...` and writes the same
figures to `run_info.json` under `detection` (`bounded`, `late_sweeps`,
`sweeps`, `late_share`, `max_ms`). A violation's reported time can lag the
event by up to that `max_ms`. Both settings are in the `--config` file:

```yaml
realtime:
  monitor: auto           # auto (default) | off
  monitor_delay_ms: 50    # the bound for monitor_late
```

If your real-time nodes use all the time the kernel allows real-time work
(`kernel.sched_rt_runtime_us`, 95%) on every CPU, the kernel stops this thread
with them, 50 ms in each second. Leave play_launch a CPU without real-time nodes
to avoid that.

`play_log/<run>/interception/monitor.json` has the median, 99th percentile and
longest delay, and the thread's CPU time (about 0.5 us an event on a
Neoverse-N1, for topics without a contract; more for judged ones). It is written for every run with
interception, also when the thread is an ordinary one.

#### The detection facts `measure` prints (K59)

ros-contract charges a silence's detection with what its monitor and clock
add to `max_outage`: the credit lag, the check latency and the clock error,
read from `measured.<target>.monitor` and `.clock` in the platform file.
`play_launch measure` prints those it can take from a run, under the same
`measured.<target>` block as the timer alarm:

| Term | What `measure` prints | From |
|---|---|---|
| `monitor.credit_lag` | 0, by construction (`source: stated`) | the monitor credits a take at the take's own timestamp |
| `monitor.check_latency` | measured | `monitor.json`'s longest sweep delay plus `outage_hold_max_ms`, the longest a silence was held behind a take whose publish was not yet read |
| `clock.granularity` | measured | `clock_getres(CLOCK_MONOTONIC)`, in `interception/clock.json` |
| `clock.drift` | measured only under chrony | chrony's tracking, residual plus skew, against the reference it names, and its slew limit |
| `clock.cost_skew` | measured only under chrony | chrony's frequency correction plus skew, and its slew limit |

These are play_launch's own runtime monitor's facts. A hazard whose detector
is a node's own watchdog is charged that node's credit lag and check latency,
which a run does not show: state those from the node.

The check latency is what the run did, not a bound. It is not printed when a
sweep was late or cut short, or when `monitor.json` predates the hold record.
A verdict that rests on it holds assuming that figure.

A clock's rate error shows only against a reference, so a free-running host
cannot measure its own drift. Without a synchronised chrony, `measure` prints
no drift. State the oscillator's specification instead, for example
`drift: { max: 50us, source: stated, run: "<board> datasheet" }` for 50 ppm.
PTP (`ptp4l`) tracking is not read yet.

While chrony corrects an offset, `CLOCK_MONOTONIC` runs faster or slower by up
to `maxslewrate`, so that limit is part of both figures (#707). `measure` takes
it from the configuration of the running `chronyd`. Where the configuration
states none, chrony's own default applies, 83333 ppm
([chrony.conf](https://chrony-project.org/doc/4.5/chrony.conf.html)): 83 ms in
each second, and about 9 ms on a silence of 100 ms. On a real-time host set
`maxslewrate 500`, which makes it 0.5 ms in each second, and restart `chronyd`.
The cost is that an offset of 1 ms then takes at least 2 s to correct.

Neither figure is printed when the limit cannot be read, when the configuration
changed after `chronyd` started, or when the clock moved further in the run than
chrony's limit allows. `interception/clock.json` has the largest difference
between the rates of `CLOCK_MONOTONIC` and `CLOCK_MONOTONIC_RAW` over about one
second. That is what the run showed, not a bound.

`clock.cost_skew` is how far the clock's rate can be from the one CPU time is
counted at.

A response time is in the host's `CLOCK_MONOTONIC`, and both rates are charged
where the platform file states them (#680):

- `cost_skew` makes everything that takes CPU time take that much longer: a
  `budget`, an interrupt, a lock, the kernel's own sections. A reservation's
  runtime, deadline and period are counted by the kernel in CPU time's clock,
  so all three stretch with it. Runs released exactly a period apart can then
  come faster than the reservation serves them, and such a node has no bound.
  Make the reservation's period shorter than the release period by the skew:
  for releases 20 ms apart and a skew of 0.5 ms in each second, at most
  19.99 ms.
- `drift` is taken off every limit a contract states, which is in real time,
  and added to every `max_transport`; messages can arrive that much closer
  together. `check --explain` prints both figures: `12 ms (10.80 ms on the
  host's clock)`.

Where one is not stated, no response time changes, and `check --explain` lists
it as an ASSUMED premise. At chrony's default slew limit both are about 10%;
with `maxslewrate 500` they are about 0.05%.

What stays at ordinary priority: writing the log and `runtime_violations.jsonl`,
the statistics, the web UI and the Health page. A violation is *judged* on time;
you can read about it later than that. `--enforce-rules strict` also ends the
run from an ordinary thread. A timely reaction belongs in a node with a
real-time priority: `check --explain` names the nodes on a hazard's reaction
route that have none.

### 2.10 Response times, before a run

`play_launch check --explain` computes how long each real-time callback can take
from its release to its end, with everything that can delay it: the other
callbacks of its thread, threads at its priority or above on its CPU, and the
host's own terms. A callback that can pass its `max_latency` is
`warning[response-time]`, and an event chain that can pass its own with these
times is `warning[chain-response-time]`. They are warnings, since the times are
upper bounds: one past its limit is a limit not shown to hold, not one that will
be missed.

A path's or a chain's `max_jitter` is judged the same way: the response time
less the best case can be at most that much (`warning[response-jitter]`,
`warning[chain-response-jitter]`). The best case is the path's `min_latency`,
which `play_launch measure` writes into the platform file as a measured best
case. Without one it is 0, so the response time itself must fit `max_jitter`:
a looser verdict, never a wrong one. On a chain's `route: earliest` the best
case is 0, since another branch may deliver sooner.

It never fills in a number. A callback whose facts are not all known is printed
as `NOT BOUNDED`, with the facts to state and the time the known ones alone give:

| Fact | Where |
|---|---|
| Execution time of the node's callbacks | `overrides.<node>.budget`, or `budgets` for each path; [`measure`](#121-budget--and-where-the-number-comes-from) prints one, and a run reports a callback that passes it ([2.8](#28-callbacks-that-overrun-or-block)) |
| One CPU for the node | `overrides.<node>.core` |
| Transport of each message | the link's `max_transport` |
| How often a message from outside, or from an ordinary node, arrives | `arrival_curve` on the subscription |
| How often a service is called | `min_interarrival` on the server |
| The host | `--host`, below |

```sh
play_launch check my_robot bringup.launch.xml --explain \
    --host play_log/latest/host_model.json --host terms.yaml
```

The first file is what a run on the target recorded ([2.6](#26-the-host-and-locked-memory)).
It says which kernel this is, and so whether real-time work is stopped at a share
of each second (before 6.12) or shares each second with a server for ordinary
work (6.12 and later). The second holds what has to be measured there:

```yaml
terms:
  kernel_release_latency: { longest: 80us, source: "rtla timerlat, 24 h" }
  interrupts:         { cost: 60us, period: 10ms, source: "rtla osnoise" }
  middleware_threads: { cost: 200us, period: 10ms, source: "measured on the target" }
  # Charged once per job only under `protocol: ceiling` or `stack`:
  # `nested: false` says no lock is taken while another is held.
  middleware_locks:   { longest: 30us, source: "measured on the target", protocol: ceiling, nested: false }
  # Each node's parameter services, on its own executor thread:
  parameter_services: { cost: 100us, period: 100ms, source: "measured on the target" }
  # What waking play_launch's own executor for a timer costs; `measure` prints it:
  release_overhead:   { longest: 46us, source: "play_launch measure" }
  # What one callback run costs a multi-threaded executor's workers besides it
  # (the take, the look after it ends, the release and the return to waiting):
  executor_handoff:   { longest: 40us, source: "measured on the target" }
  # Only where the host model does not say (a run started outside the partition):
  reservation_partition: { cpus: 2, source: "provision_rt_cpuset.sh" }
```

The same terms can live with the plan, in the platform file's
`measured.posix` section, where `check` reads them without `--host`. The
spelling there is the one the RTOS side shares: each term says whether it was
`measured` (with `n` and the `run`) or `stated`, a cost states `max` and a gap
`min`:

```yaml
measured:
  posix:
    kernel_release_latency: { max: 80us, source: measured, n: 86400000, run: "rtla timerlat 24h" }
    interrupts:                 # one row per source, each its own load
      - name: nic
        handler:          { max: 12us, source: measured, n: 10000, run: osnoise }
        min_interarrival: { min: 1ms,  source: measured, n: 10000, run: osnoise }
    middleware_threads:         # sporadic; ros-contract's rate-limited form is a cost per window
      cost:             { max: 200us, source: measured, n: 900, run: "trace-cmd 15 min" }
      min_interarrival: { min: 10ms,  source: measured, n: 900, run: "trace-cmd 15 min" }
      jitter:           { max: 9800us, source: measured, n: 900, run: "trace-cmd 15 min" }
      above: all
```

A term given with `--host` is charged in place of the platform file's, term by
term, as `--sched` wins over a platform file found beside the launch file. A
term both state with different values is printed with both values
(`warning[host-term-differs]`), so a platform file that no longer describes the
host is seen. `check --explain` lists where each term was read and what the
platform file states that the analysis does not charge yet (`supply`, and `overheads`
other than `release`). A sporadic term with no `jitter` is missing, not a jitter of 0.
`middleware_locks` there carries no protocol, so it bounds no wait until
`--host` names one.

The platform file can also state what the host must be for the bound to
hold, under `requires.posix`. These are premises: checked, never charged.

```yaml
requires:
  posix:
    rt_cores: [2, 3]
    tick_us: none               # nohz_full on the real-time cores
    linux:
      preempt_rt: true
      kernel: ">= 6.1"
      rt_throttle: off          # sched_rt_runtime_us = -1
      interrupts_off_rt_cores: true
      governor: performance
      memlock: unlimited
      swap: off
```

With a run's `host_model.json` given (`--host`), `check` compares each one
with what the run recorded and reports one the host does not meet as
`warning[host-premise-unmet]`, naming the fact and where it was read; the
real-time throttle comes first, since it is the one most often left on.
`check --explain` lists every premise as met, NOT MET or unknown. A premise
the host model cannot answer (the fair server on 6.12 and later is readable
only as root; the preemption mode of a kernel that is not PREEMPT_RT; the
tick period) is listed as unknown and reported in one
`host-premise-unchecked` note, never taken as met. Without `--host` every
premise is unchecked.

A `cost` is the most CPU time in any window of `period`, on one CPU.
`interrupts` and `middleware_threads` may instead list several such pairs
measured on the same work, `windows: [{ cost, period }, ...]`, with one
`source`; in each window the least of what they give is charged (step 5
below).

`kernel_release_latency` is what `rtla timerlat` measures: how late the kernel
wakes a thread after what released it. It is charged as release jitter: each
callback waits that long for its own thread, and every callback above it may
come that much closer together. Files that state it as `kernel_blocking`, its
name before, are read the same way. (Charged once as blocking, as it was until
2026-12-23, it missed the second part, so a bound could come out too low.)

`overrides.<node>.sleep_setup` in the platform file is about how a node waits for its next
timer (#336, #344):

```yaml
overrides:
  /control/brake: { budget: 4.8ms, sleep_setup: 88us }
```

The node's executor reads the
clock, works out how much time is left, and then sleeps for that long. When a more urgent
node runs between the reading and the sleep, the timer fires late by as long as that took.
This holds for rclcpp's and rclpy's executors, which wait through `rcl_wait`. It does not
hold for play_launch's own executor, which runs real-time composables: it sleeps until the
timer's time, so leave `sleep_setup` out for them. (Until 2026-12-26 it did hold there.) State the most CPU time the executor needs from the reading to the
sleep. The delay itself is calculated from that and from the more urgent work on the CPU.
It is added to the response time of the timer's callback, and counts for the less urgent
nodes as release jitter.

- On a laptop, a timer of 77 Hz below one of 90 Hz, both with 4.8 ms of work, has 14.42 ms
  where it had 9.60 ms before. Real runs had passed the old number.
- The executor's whole work between two callbacks is a safe value, since it holds the
  reading and the sleep. The [study](../research/linux-rt-study.md#what-an-executor-costs-between-two-callbacks)
  has figures for one laptop: 88 us with one node in the process, more with more nodes.
- `play_launch measure` prints such a value for each node it measured.
- It is stated for each node, because it grows with what the executor holds. Nodes in one
  container share an executor, so they have the same value: state it for one of them or
  for all. Two that differ leave their callbacks NOT BOUNDED.
- `0us` says that the executor sleeps until a point in time and not for a length of time.
  Then there is no such delay.
- A node that its own message can interrupt is late the same way: in a chain on one CPU, the
  node that the message releases often is the more urgent one, and it runs before the first
  one sleeps.
- A timer that could be set more than four of its periods late has no bound.
- Not stated, no timer's callback has a bound, and nor does any callback below it.
- `priority_assignment: response_time` counts it when it chooses a plan.
- A bound that holds this delay is *bounded, not proved*.

`overheads.release` in the platform file, or `terms.release_overhead` with `--host`, is what
that sleep costs play_launch's own executor (#344):

```yaml
measured:
  posix:
    overheads:
      release: { max: 46us, source: measured, n: 654, run: "play_log/<run>" }
```

A thread of the container, `timer_alarm` in `threads.json`, wakes the executor at the timer's
time. It has the container's priority and CPUs. The figure holds the CPU time of one such wake-up and of the
round that the executor can make after it with nothing to run. It is charged for each
release of each timer. `play_launch measure` prints it for a run with real-time
composables that has ended. Not stated, a composable's callback has no bound where its
container has a timer, and nor does any callback below it. `priority_assignment:
response_time` counts it where the platform file states it. No other callback is charged
it: their stated execution time holds the executor's work. It can be `included_in`
`middleware_threads` or `interrupts`, if the platform file states that term.

This executor runs the composables of a real-time `component_container` or
`component_container_isolated`, and each real-time composable with a process of its
own. Not so in a `component_container_mt`, with `--container-mode stock`, or for the
composables that stay in a container that gives others a process: they need
`sleep_setup`.

A reserved node (`SCHED_DEADLINE`) keeps its delay: that thread has a fixed priority, so it
waits for the reservations. The round is part of the node's run, so its runtime must hold
both.

`middleware_threads` is the CPU time of the nodes' own middleware threads (DDS
receiving, events, logging) on a real-time CPU. They run at their node's
priority, and no callback budget covers them.

These threads run at their own node's priority and on its CPUs, so a message waits for
the more urgent nodes there before its receiving thread runs. That wait is not in a link's
`max_transport`, and it need not be: a response time starts when the message reaches the
CPU, and holds the wait as long as `middleware_threads` holds what these threads cost
(checked against a simulator, #263). A `max_transport` measured under load holds the wait
as well, and then it is counted twice, which is safe.

To measure `middleware_threads` on the target:

1. Run the system under its worst load, with `--interception on
   --record-events`. After startup, list the threads of every planned node on
   the CPU (`/proc/<pid>/task/*`).
2. Trace that CPU for 15 minutes or more, as root (`-M` is a CPU mask, 10 is
   CPU 4):
   `trace-cmd record -M 10 -b 20000 -e sched:sched_switch sleep 900`.
   `trace-cmd report --stat` must show no overrun.
3. Leave out the executor threads: they are the `tid` values in
   `interception/events.jsonl`. Every other thread of those nodes is middleware.
4. The cost is the largest sum of their CPU time in any window of `period`,
   sliding, not in fixed steps: a burst that crosses a step is cut in two.
5. Do step 4 for several periods, 10 ms to 200 ms, and state them all as
   `windows:`. Each is safe alone: the analysis charges the whole cost at
   once, in a window however short, and again for each period begun, so a
   burst inside a short window is covered. Stated together, each window of
   the analysis is charged the least of them, so a short period keeps a rare
   burst small in short windows and a long one keeps the rate low in long
   ones. Alone, a short period turns a rare burst into a permanent load: on
   `examples/rt_av_demo` one burst made it 1666 us in 10 ms, 17% of the CPU,
   which left two nodes `OVERLOADED`, while the same trace's 3882 us in
   100 ms, 4%, did not; both together give each node the better of the two.
   A bound stays *proved* where one window alone gives the same numbers
   (that window is the certificate's task); where the bounds of a CPU take
   different windows it is *bounded, not proved*, since the proof's task is
   one pair.
6. Name the trace, its length and the load in `source`. It is the largest value
   seen, not a proven bound.

Trace the system as it will run. That burst came when play_launch asked the
nodes for their parameters, which it no longer does beside real-time nodes
([2.6](#26-the-host-and-locked-memory)). Without it the largest was 375 us in
10 ms and 889 us in 100 ms. Another program that starts, stops or asks nodes on
the same DDS domain while the system runs can cause such a burst too, so trace
with everything that will run beside it.

`middleware_locks` is charged once per job, its `longest` hold, only when
its `protocol` is `ceiling` or `stack`: those protocols let a job wait for at
most one critical section. Under `inherit` (priority inheritance) a job can
wait once per lock and per lower-priority thread, and under `none` (a plain
mutex, which is what most middleware uses) a thread holding the lock can be
preempted by any other, so its wait has no bound. Both, and a lock with no
`protocol`, leave the response time NOT BOUNDED, naming why. Under `ceiling`,
`nested: false` (no lock is taken while another is held) puts the lock in the
certificate ros-contract's checker judges, so the bound can be proved. That is
a proof under an assumption, which `check --explain` prints as ASSUMED:
play_launch neither sets the protocol nor checks it, no DDS is known to use a
ceiling, and `check --against <run>` lowers such a bound to bounded, since no
run records the protocol. Without `nested`, with `nested: true` or under
`stack`, the bound is given and not proved. `longest` has to include the
kernel's work to raise and lower the holder's priority.

A plain mutex can be proved in one case: every thread that takes it has one
priority on one CPU. No thread between them can then preempt the holder, and
waiting for it is waiting for an equal thread, which is counted already.
play_launch gives every thread of a real-time process one priority and one
CPU, so this holds for each lock that stays inside a process. It does not for
one that two processes share, such as Fast DDS's shared-memory transport
(`FASTDDS_BUILTIN_TRANSPORTS=UDPv4` turns that off). State each of the
middleware's threads and each lock, with `protocol: plain`:

```yaml
terms:
  middleware_threads:
    source: "measured on the target"
    threads:          # <node or container>#<any name>, instead of cost/period
      - { name: "/safety/brake_box#dds", cpu: 8, priority: 40,
          cost: 441us, period: 20ms, jitter: 0us }
  middleware_locks:
    longest: 384us
    source: "locks.json of a run on the target"
    protocol: plain   # or ceiling, where a lock has takers at two priorities
    nested: true      # one lock taken inside another; absent: NOT BOUNDED
    locks:
      - key: "Fast DDS"
        takers:       # the executor's thread is the node or container itself
          - { thread: /safety/brake_box, section: 384us }
          - { thread: "/safety/brake_box#dds", section: 384us }
```

The threads can come from the target's platform file instead, as
`measured.<target>.middleware_tasks`, which `play_launch measure` writes from a
run with `--measure-middleware`. There they are stated once per RMW and role,
not per process. Each real-time process gets `count` threads of each role, at
its own CPU and priority, named `<process>#<role>`, so a lock's takers use
that name. A `per_message` role runs a job for each message the process takes:
every subscription of its nodes, sampled ones too, released by what
`check` knows of that topic's arrivals (its publisher's stream, or an
`arrival_curve`; a rate alone gives no bound). Add `extra` for the traffic no
contract states (discovery, the builtin topics); without it that traffic has
no bound and the response time says so. A process free on a set of CPUs, a
process whose RMW is not known, and an RMW the file states no tasks for are
named, never placed. A `--host` file's `threads:` list wins where both are
given.

The locks can come from the platform file too, as
`measured.<target>.middleware_lock_sites.<rmw>`, stated once per RMW by role:

```yaml
measured:
  posix:
    middleware_lock_sites:
      rmw_fastrtps_cpp:
        protocol: { value: plain, by: stock }   # `by`: stock, or the interposer
        nested: true
        build: { version: "2.6.9", hash: "…" }  # the libraries the keys were read on
        locks:
          "libfastrtps.so.2.6+0x3a2f10":
            takers:
              executor: { section: { max: 384us, source: measured, run: r1, n: 5000 } }
              dds: { section: { max: 384us, source: measured, run: r1, n: 5000 } }
```

A taker is `executor` (the process's executor) or a role of the same RMW's
`middleware_tasks`. Each process running that RMW has its own copy of every
lock, so `check` reads a row per process and lock, taken by `<process>` and
`<process>#<role>`. A lock in shared memory, taken by several processes, can't
be stated this way. A table that breaks these rules is named and not read, and
so is every table where some process runs an RMW the file states no table
for: those processes' locks are not known, and the others' rows alone would
leave them out.
A `--host` file's `middleware_locks` wins where both are given, with a
`host-term-differs` warning. Where the table is stated, the bare
`measured.<target>.middleware_locks` term is not read.

`nested: true` says a thread can take one of these locks while it holds
another, which Fast DDS does. On one priority nothing waits for either, so the
bound is the same; each `section` has to include the sections taken inside it,
which a hold timed from lock to unlock does. Under `ceiling` only
`nested: false` is proved.

Every real-time process needs its threads listed, and every listed thread
its locks (`section: 0us` for one that takes none): what is left out is a
missing fact, and the response time is NOT BOUNDED naming it. The proof
assumes these figures, and `check --explain` prints that as ASSUMED. `check
--against <run>` keeps it only where the run's `single_level_locks` premise
held. Under `ceiling` a lock's `ceiling` is its most urgent taker's priority
unless stated, and any other value is refused.

(Until 2026-12-23
`longest` was charged once whatever the lock, which is sound only for the
first two.)

**Do not let a real-time node wait for a less urgent one.** While a callback waits for
a service, everything that runs before the server delays the client too, and the
client's own priority does not help. `check` and `launch` warn
(`server-below-client`) where a real-time client with `call: blocking` has a server
that is less urgent, is not real-time, or is in no contract. Give the server a priority
above its client's, or send the request and take the answer in another callback
(`call: async`). A client whose contract does not state `call` gets an info that asks
for it. It stays a warning under `--sched-apply strict`. A client that no contract
names is not found.

**With Fast DDS, turn its shared memory off for a real-time system.** Fast DDS
passes messages between nodes on one machine through shared memory. The locks in
it are shared between the nodes, with no priority inheritance: a node that is
preempted while it holds one stops every other node that needs it. `check` and
`launch` warn about two cases before the run (`shm-priority-inversion`) and name
the nodes:

- **A best-effort node exchanges messages with a real-time one, or with a node
  that a real-time one also exchanges messages with.** On a test machine a
  real-time node, alone on its CPU, was stopped for up to 27 ms this way. A CPU
  of its own does not help.
- **Real-time nodes of different priorities share a CPU.** The more urgent
  receiver waits for the less urgent sender about once per message, and any node
  with a priority between the two makes that wait longer.

Under `--sched-apply strict`, `launch` and `up` refuse to start in the second case,
since the priorities would not hold, also where `overrides:` put the nodes on one CPU.
The first case is always a warning. `up` judges a saved model in the environment it
runs in: a model resolved with `UDPv4` can be refused where shared memory is on.

Two ways out of both:

- `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` in the environment of **all** the nodes, so
  that none uses shared memory. With one sender and one receiver it cost about
  5 us for a 1 KB message, and about a fifth more latency and CPU time for a 1 MB
  one. Several receivers of one large message are not measured; try it on your
  system if you have those.
- Cyclone DDS (`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`), which had no such lock
  when measured, without its own shared-memory option.

The warning reads the environment that `check` or `launch` runs in, what the
launch file sets for a node, and the topics in the contracts. For nodes without
a stated topic it says that it cannot tell. For priorities on one CPU it
covers nodes whose plan gives them that one CPU. It does not read a Fast DDS
profile file, and says so when one is set.

To see how long the middleware holds its locks on the target, set
`interception.locks: wall` (or `cpu`) in the `--config` file and run with
`--interception on` and a plan with real-time nodes. Each real-time process
then reports, per lock, how many times it was held and the longest hold,
attributed to the library that took it (Fast DDS, Cyclone DDS, an rmw, rcl),
in `interception/locks.json`. It is the largest hold seen, not a bound, and
it is never read into `middleware_locks`: a stated `longest` is judged
against it. Long holds come from rare paths (discovery, a peer joining,
history growth), so run with nodes starting and stopping.

The file splits each lock's and each library's longest hold by phase of the
run:

- `startup`: until every node is up and the ROS graph has not changed for 5 s.
- `steady`: between changes of the graph.
- `graph_change`: within about a second of a node, publisher, subscription,
  client or server appearing or leaving. On Fast DDS these holds were
  milliseconds where the steady ones were 0.2 ms.
- `shutdown`: the last reading, if the run stopped within it.

The holds are read once a second. A second that touches two phases is never
counted as steady. With `startup_completed: false` the whole run is startup.

**A `longest` taken from `steady` is valid only while no node, endpoint or
participant appears or leaves.** Otherwise take the larger of `steady` and
`graph_change`. play_launch itself makes such changes: it creates service
clients once, some seconds after startup, to ask the nodes of a contract
whether its QoS took effect; every 10 minutes with
`realtime.check_parameters: on` (off by default beside real-time nodes); and
when someone opens a node's parameters in the web UI. So does any `ros2`
command on the same domain.

A node can discover a change later than play_launch does, under load more
than a second later. A second whose longest hold was taken by the code that
records such a change (`rmw_dds_common::GraphCache`'s `add_`, `remove_`,
`update_`, `associate_` and `dissociate_` calls) is therefore counted as
`graph_change` by its site, whenever it falls. Only the second's longest
hold carries a site, so its other holds go with it; that second had a graph
change, which a `steady` figure excludes. Fast DDS's discovery code is not
on that list: it also runs for the participants' periodic announcements,
which are no change. If a hold is counted before its site's name has
arrived, it stays `steady`; the lock then carries `suspect: true`,
`steady_suspects` counts it, and play_launch warns. The steady figures of
that run may then include a graph change.

`site` is where the longest hold's lock was taken: library, offset, and the
nearest exported symbol, so a function the library does not export carries its
neighbour's name. Cyclone DDS takes every lock through its own wrappers, so its
sites read `site_hidden_by: ddsrt_mutex_lock` instead.

**Which threads share a lock, and who waited.** The file's `sharing`
section is about where priority inheritance could act: a real-time thread
waiting for a lock that a thread of lower priority holds. It measures two
things toward that, and neither is that wait itself:

- **Co-use.** The middleware locks a real-time thread held that a thread of
  lower priority also held, somewhere in the run. Such a lock is one where
  the wait can happen, not one where it did.
- **Waits.** For each thread and lock, how often the thread found the lock
  held, and its longest wait, timed only when the lock was taken (an
  uncontended lock costs what it did). Who held the lock at that moment is
  not recorded, so a real-time thread's wait for a shared lock bounds from
  above what inheritance could shorten there. It does not show that it
  would.

The section's fields:

| Field | Meaning |
|---|---|
| `real_time_threads` | threads under `fifo`, `rr` or `deadline` seen holding a lock |
| `locks_taken_by_real_time` | middleware locks a real-time thread held |
| `shared_with_lower` | of them, those a lower thread held too |
| `in_shared_memory` | of those, the ones in a shared mapping |
| `waited_for_by_real_time` | of those, the ones a real-time thread waited for in the steady state or a graph change |
| `shared_memory_locks` | locks in a shared mapping, whoever held them |
| `longest_lower_hold_us`, `longest_lower_hold_run_us` | the longest hold of a shared lock by a lower thread, in the steady state and graph changes, and over the run |
| `longest_real_time_wait_us` | the longest wait of a real-time thread for a lock it shares with lower threads, in the steady state and graph changes |
| `holds_of_unknown_threads` | holds and waits by threads that ended before their policy was read |
| `holds_not_counted` | holds and waits the table had no room for; above 0, a sharing may be missing |
| `lock_generations` | inits and destroys of a lock that had been held |
| `real_time_waits` | each wait of a real-time thread for a middleware lock, by who held the lock: `on_lower`, `on_equal_or_higher` and `holder_unknown` (with `holder_unknown_why`, and `waiter_policy_unknown` for waits of a thread not ranked), each with its waits and longest wait in the steady state and graph changes and over the run, and `longest_on_lower`, the waits on a lower holder with both threads named |
| `locks` | the shared locks, the most waited-for first (50 at most), each with its `highest` threads, its `lower` ones and the `unknown` ones, and for each thread its process, id, name, policy, priority or nice value, holds, longest hold, waits and longest wait |

**Who held a lock a real-time thread waited for.** When a thread's try to
take a lock fails, the measuring library reads the holder's thread id from
the lock before it waits: glibc keeps it there (`__owner` for a mutex,
`__cur_writer` for a read-write lock's writer). That is a read of glibc's
layout, so when measuring starts the library checks it on a thread of its
own (whose id is not the process id): it locks a mutex of every kind the
middleware uses, and a read-write lock, and looks for that thread's id. If
it is not found, no holder is read in that process, and its waits count as
`holder_unknown` (`holder_unreadable_in` names it).

The holder is the thread found holding the lock when the wait began. It
can let go, and another thread take the lock, before the waiter gets it, so
`on_lower` says a lower thread held the lock when a real-time thread
started to wait, not that the whole wait was for it.

A thread id means one living thread only within one pid namespace. So a
holder is taken for a measured thread only when every process that took the
lock is in the waiter's namespace, and exactly one thread there that took
the lock had that id and was seen alive from before the wait to after it
(otherwise the id could have been reused). Anything else is unknown, with
the reason in `holder_unknown_why`. One case cannot be seen: a process that
is not measured, in another namespace, mapping the same shared memory (a
container sharing `/dev/shm`). Its holders could be taken for a local
thread with the same id. Measure every process (`locks_processes: all`) and
keep such processes off the host, or read `on_lower` as an upper bound
there.

Both threads are ranked by the policy read in the phase of the wait (the
startup, the steady state, a graph change), as it was at the end of a
round of about a second. A thread whose policy was not read in that phase
is not ranked: a waiter is counted in `waiter_policy_unknown`, a holder as
unknown.

How a lock and a thread are told apart:

- A lock is its address and a generation. Each `pthread_mutex_init` or
  `destroy` at an address starts a new one, so another lock at a reused
  address is not merged with the first. A lock with neither (a static
  initializer, or a `std::mutex`, whose destructor is trivial) keeps one
  generation for its address.
- A thread is a serial the library gives it, never reused, so a reused
  thread id is another thread. Its policy and priority are read once a
  second while it lives. One that ended before the first reading is
  `unknown` and counted, never taken for a lower thread.
- A lock in a shared mapping (Fast DDS's shared-memory transport,
  `/dev/shm/fastrtps_*`) is one lock in every process that maps it. It is
  named by the mapped object's device, inode and offset, with the path for
  reading, so its holders in several processes are listed together and a
  file made again under the same name is another lock.

Every thread of a real-time process gets that process's priority, so a lock
inside one process is shared with lower threads only where that process's
threads differ: none inside a process follows from how play_launch
schedules, not from the measurement. The other holders of a shared lock are
often in processes that are not real-time, and they are measured only with
`interception.locks_processes: all`. That is opt-in: it preloads the
measuring library into every node and container, at the same cost per lock
as in a real-time one (below). The default, `real_time`, measures the
real-time processes only, so the other holders of a shared lock are not
seen.

`wall` costs about
40 ns per lock and unlock pair and counts time the holder was preempted;
`cpu` also reads the holder's CPU time, about 750 ns per pair, and counts the
holds that spent more than 20 us off the CPU. On a talker and listener under
`SCHED_FIFO` the longest Fast DDS hold was about 1 ms and the longest rmw
hold about 1.6 ms, at startup. A lock taken by code of another library
(inside `libstdc++.so`) is attributed to that one, or not seen. The
measuring is a library of its own (`libplay_launch_locks.so`), preloaded only
into those processes and only when asked, so nothing else has pthread's
calls interposed. It is built for x86_64 and aarch64, the two architectures
play_launch ships; elsewhere `interception.locks` is refused, never dropped
in silence.

**Reservations** (`reservations: required`) are analysed together, by earliest
deadline across their partition: a node's callback ends by its
reservation's deadline, later by what its release can vary (below), when the
partition's reservations pass a density test
(their densities, runtime over the shorter of deadline and period, add up to at
most `m - (m - 1) x` the largest, on `m` CPUs), a run fits the runtime, and
the callback comes once a period or less often, on average.

The kernel can wake the thread late, by up to `kernel_release_latency`, and a stream with
jitter can bring two runs closer together than the reservation's period. The second then
may have to wait for the next period's budget, which can come late as well. So the
response time is

```text
deadline + release latency
         + the jitter that the reservation's period leaves no room for
         + release latency again, where two runs can come less than a period apart
```

A reservation whose period equals its timer's has no room, so with a release latency of
34 us its callback ends within its deadline and 68 us. So where the platform file states
`measured.posix.kernel_release_latency`, a reservation derived from the node's
`max_latency` gets a deadline shorter by twice that, and the response time is within the
limit. A latency given only with `--host` is not known when the plan is made, so then
`check` reports the response time as past the limit by that much. This is for a callback
that a stated stream releases; a timer's is later, as follows. The same holds where the
runtime would not fit the shorter deadline. (Until 2026-12-26 such a node had no bound at
all, #263.)

A timer's callback can start later still, since its executor sets the next timer inside
the reservation (`sleep_setup` above). An earlier deadline can take the CPU in between, or
the budget can run out. The timer is then late by at most

```text
deadline + release latency                   where two runs never come within a period
period + deadline + 2 x release latency      otherwise
```

and that is a release delay in the sum above. The first line needs a timer whose period
is longer than the reservation's by the deadline, twice the release latency and the
timer's jitter. A reservation derived from the timer has the timer's own period, so it gets
the second, and its response time is past the node's `max_latency` in nearly every plan.
This needs no measured value and applies unless the node's `sleep_setup` is `0us`. One
stated longer than the reservation's runtime leaves no bound. A timer's
node that needs a tight bound is better off with `SCHED_FIFO`.

Interrupts run above every reservation, so
the test takes `m x m` times their largest share of one CPU, in windows from the shortest
deadline on, out of what the partition serves: on one CPU that is their share, on several
it is a safe charge and a large one (four times the share on two CPUs). So the analysis
needs the partition's CPUs (the host model of a run started inside it, or the term above),
`interrupts` and `kernel_release_latency` for them, a PREEMPT_RT kernel, and a
subscription's stream as an `arrival_curve`; one that is not stated is named, and there is
no bound. There is none on 6.12 and later either: the kernel's server for ordinary work is
one more reservation on each CPU, and the test does not count it yet. Nor is there one
where `middleware_locks` is above 0, has no bounding `protocol` or is not stated: the test
counts no wait for a lock (#320). (Until 2026-12-26
the interrupts were left out, so a bound could come out too low, #314.) A node with several callbacks under
one reservation has no bound, since their runs share its runtime. Each
reservation delays the fixed-priority threads by its runtime in every period.

Only a node's first thread is reserved. The thread that receives its messages has a fixed
priority, below every reservation, so a message waits there first, and that wait is a
release delay in the sum above. It is the longest time in which the interrupts, the
middleware's threads and, on all CPUs at once, the reservations and play_launch's monitor
can keep that thread from handing the message over. It can be longer than the deadline
itself: in a partition of two CPUs with three nodes of 2, 8 and 3 ms every 20 ms, a message
can wait 16.75 ms. A node that must react to a message quickly is better off with
`SCHED_FIFO`. The wait has no bound where a node with a fixed priority at or above the
receiving thread's is in the plan, or where the work can reach the kernel's limit on
real-time work (`sched_rt_runtime_us`).

**A callback that waits for a service has no bound.** Where a contract says `call:
blocking` on a client, its node, the nodes its messages release and the less urgent
nodes on its CPU are NOT BOUNDED: the wait is no execution time, so no `budget` holds
it. (Until 2026-12-25 the wait was left out and a bound was given, which was too low.)
Where a contract does not state `call`, the client is taken not to wait, and each bound
that rests on this says so: `assumes that no callback waits for the answer of
/node/cli.ask`. State `call: async` to remove the line, if that is what the code does.

**Without a PREEMPT_RT kernel nothing is bounded**, whatever you measured: such a
kernel can hold a CPU for as long as it likes. The time the known facts give is
still worth reading there.

**Several CPUs.** A node whose plan gives it several CPUs (`cpus: [2, 3]`) is
NOT BOUNDED. The analysis for such nodes, global fixed priority, assumes that a
waiting thread moves to another CPU of its set as soon as one is free. Linux does
not always do that. On a PREEMPT_RT 6.8.1 kernel a thread was seen to wait behind a
more urgent one beside a free CPU, for as long as that one ran, and to end after the
time the analysis gave (#407). The table still prints that time as `over ... ms`.
**Give each real-time node one CPU of its own set (`core: 2`)** to get a bound, or let
`priority_assignment: response_time` choose the CPUs: it places every node on one.
(Until 2026-12-28 `check` gave a bound here, which was not safe.)

**A callback group of two or more callbacks: no bound (#572).** rclcpp's
`MultiThreadedExecutor` does not run a callback that a busy member of its own
mutually exclusive callback group blocks: it drops it at the next wait, and
can then pass it over for ever in favour of the group's other callbacks, even
at low load (Teper et al., "Thread Carefully", IEEE TCAD 2024, which refutes
two published analyses of that executor on this ground). So `check --explain`
gives no bound to a callback of such an executor whose own group holds two or
more callbacks, nor to any callback its messages release, directly or through
others. It prints each as NOT BOUNDED, naming the group, with the figure it
would have *if the executor were work-conserving*; that figure is not a bound
and is never compared with a `max_latency`. A starved callback's work, when it
runs, still counts against the others, so they keep their bounds.

Which groups hold two or more: a node that states no `concurrency:` has its
callbacks and its parameter services (every rclcpp node has them) in rclcpp's
default group, so none of its callbacks has a bound, however few paths it has.
That is most composables of a `component_container_mt` today: state
`concurrency:` for a node to give its callbacks a bound. With `concurrency:`,
its `exclusive:` sets decide, a server's handler and a client's response
included; the parameter services stay in the default group, which holds
several of them, and so have no bound of their own. A bound kept for a
callback of such an executor says what it assumes: that the stock executor is
work-conserving where no mutually exclusive group holds two or more callbacks.
That is an argument from the paper, not a proof, so such a bound is never
proved. (Until 2026-12-29 `check` printed every such figure as a bound.)

**In play_launch's pinned container, no such group is starved.** A
real-time multi-threaded container on several CPUs pins its workers, one per
CPU (#522), and dispatches by rclcpp#2702's rule: a callback passed over
because a busy member of its group held the group is remembered, and runs
before any other member of its group once the group is free. This is the
rule rclcpp itself adopted on Rolling; play_launch_container carries it on
Humble and Jazzy. Every callback stays in the pool, the default group
included, and `check --explain` bounds it there.

The bound rests on that rule, which a test pins rather than a proof: a model
of it is checked over every small system, and CI replays the container's own
dispatch traces against the model on each distribution it builds. `check`
writes such a pool as one case for ros-contract's checker, which certifies one
bound for all its callbacks, and prints each as bounded, never proved,
naming what the case assumes.

A thread below such a pool, on one of its CPUs, is certified the same way:
`check` writes its CPU as a second case that names the pool's, and the checker
charges the pool there by its certified bound: each run of the pool carried
into a window by that bound less its cost, as `check` charges it itself. The
pool's certified bound can exceed the window `check` carried by, so the
certified figure can be the higher one, and then it is the one printed, with
`check`'s own named beside it. A thread released by a message the case cannot
state keeps `check`'s figure alone, and says why.

**Interrupts on a pool's CPUs.** The pool case assumes its set is
*confined*: no device interrupt can run on two or more of its CPUs
(ros-contract #172's ruling). play_launch reads each device interrupt line's
allowed CPUs (`/proc/irq/<n>/smp_affinity_list`, the set the kernel may pick
from) and where it is delivered (`effective_affinity_list`), before the first
node starts and every 5 s after. A line allowed on two or more CPUs of the set
in any reading, or delivered to two or more over the run (irqbalance moving
it), breaks the premise. The default on most hosts, a line allowed on every
CPU, breaks it, so expect a warning until the lines are moved: it gives the
commands, to run as root, that set each line's `smp_affinity_list` off the
set and keep irqbalance off it (`IRQBALANCE_BANNED_CPULIST`). A line allowed
on exactly one CPU of the set does not break it, but is listed: it
interrupts that CPU, and so do the local timer and the inter-processor
interrupts every CPU has, which the premise does not cover. An allowed mask
that cannot be read leaves the premise unknown. The reading is recorded in
`premises.json` as `pool_confined` and raised on the Health page.

**This is a warning under every `--sched-apply` mode, strict included.** Strict
refuses a launch whose plan play_launch cannot apply, a reservation without
its CPU partition for one. IRQ routing is not part of the plan: play_launch
neither sets it nor can set it without root, and it is a premise of the
proof. So a run with a failed `pool_confined` runs, and its pool's bound is
not backed by that run. Nothing here needs root; whether a line is one the
kernel will not move at all (a per-queue interrupt) is only readable as root,
and is reported as unknown otherwise.

**In the certificate.** `check --explain` writes the pool case with
`confined: true` as a stated assumption where no run is given, and says
`confined: stated, no run`. With `--against <run>`, the run's reading of that
pool's own CPUs decides, and the stated value is never used:
- `false` where the run read a line on two or more of them, so the checker
  does not certify the pool;
- left out, "not known", where the run did not read that pool or could not
  read a line's allowed CPUs;
- `true` only where every reading held, said as `probed`.

One pool's failure does not touch another pool's case.

rclcpp's own `component_container_mt`, and any container play_launch does not
pin, keeps the stock rule, and what follows applies to it.

rclcpp's `MultiThreadedExecutor` runs a
`component_container_mt` (or a container given `--use_multi_threaded_executor`),
each of its composables that has a process of its own under
`--container-mode isolated`, and, as `check` takes it, any node that states
`concurrency:`, except a composable of a `component_container`: that container
runs its composables on one thread, so their paths run serialised whatever the
contract claims, and are analysed so, with an info
(`concurrency-exceeds-executor`) saying the claim exceeds the executor. Such an executor is analysed on one CPU and under `SCHED_FIFO` only. There a
worker that has started a callback keeps the CPU against the other workers, which
share its priority, until the callback ends, so the executor still runs one callback at
a time, whatever its callback groups. What the workers do between callbacks is
charged on every run, all four parts of it: the waiting worker takes the run and
lets the executor's lock go; when the callback ends, rclcpp triggers the executor's
guard condition and the waiting worker wakes and rebuilds its wait set to look
again, whether or not anything is ready; the worker that ran it signals the
executor and asks for the lock; and a worker that gets the lock goes back to
waiting. A figure that leaves out the look is too low. State that as
`terms.executor_handoff` in a `--host` file. Without it, such a node is NOT
BOUNDED, naming the term. Its bounds are never proved, since no certificate
states such an executor. What else is on its CPU can be proved only where all of
it is more urgent than the executor: the CPU's certificate then leaves the
executor out, as it leaves out any less urgent thread. A thread at or below the
executor's priority keeps the CPU from a certificate, naming the executor.

On one CPU a `component_container_mt` gains nothing but concurrency for a
callback that waits on another callback of its own executor (a
`SyncParametersClient`, `rclcpp::wait_for_message`, an action client's
`spin_until_future_complete`, any future another callback completes). No
contract can state that none of its callbacks waits so, so play_launch does not
change its executor. If its composables have no such wait, use
`component_container`, whose real-time callbacks run by rank and can be proved.
Otherwise give the container several CPUs, so play_launch pins it (below).
Under
`SCHED_RR` it is NOT BOUNDED: a slice that expires puts the running worker behind
another, which can start a callback. Until 2026-12-28, an isolated composable of a
multi-threaded container was analysed as one thread with nothing charged for
the hand-off, and could read as proved (#520).

**On several CPUs** (`cpus: [2, 3]`) such an executor is bounded as if its work
ran on one CPU that every CPU of its set could stall. Each of its runs can wait
for whatever runs at its priority or above on any of those CPUs, and for a less
urgent section of the host at each of three wake-ups. That holds however many
workers it has and wherever Linux puts them, including the late placement that
leaves a thread free on several CPUs without a bound (#407). Its work is charged
to the threads at its priority and below on each CPU of the set, and nothing on
those CPUs is proved. The bound gives the executor no credit for running on
several CPUs at once, and it costs a lot. On 8 callback groups of 5 ms each
100 ms on 4 CPUs, with a more urgent thread every 10 ms on each CPU:

| More urgent per CPU | Bound   | Worst seen, a worker per CPU | Worst seen, all on one CPU |
| ------------------- | ------- | ---------------------------- | -------------------------- |
| none                | 41.1 ms | 10.4 ms                      | 40.7 ms                    |
| 0.5 ms (5%)         | 53.1 ms | 11.4 ms                      | 43.2 ms                    |
| 1 ms (10%)          | 69.1 ms | 12.4 ms                      | 45.7 ms                    |
| 2 ms (20%)          | none    | 14.4 ms                      | 53.5 ms                    |

The bound has to allow every worker on one CPU, since nothing tells it where they
run, and it gives none once the work of the whole set, summed, and the executor's
own reach a CPU's worth. Pinning the workers is what would credit the spread
(#522). Also named, not counted: a middleware lock that costs anything (a worker
can wait for one held on another CPU), and threads free on a set that overlaps the
executor's.

A message between such an executor and a thread on one CPU is counted in both
directions (#525). The two analyses depend on each other: the executor is
delayed by the threads on its CPUs, and a thread its message releases is late by
the executor's response time. So `check` runs them together, as it does for
messages between CPUs. Each message is released as often as its sender, and
late by the sender's own jitter, its response time and the link's
`max_transport`. Every response time starts at 0, and both analyses run again
until the releases stop changing. Releases that keep growing past a hundred
periods, or that do not settle, leave the callbacks NOT BOUNDED. A callback
that several streams release, one or more of them such an executor's messages,
is released by each, as on one CPU, and the rounds settle only when those
releases repeat too. Two things are still named and not counted: what such a
callback's own message releases in turn, and a cycle of messages through the
executor.
A thread that such an executor's own message releases, on a CPU of its set, is
counted in the executor's window by the executor's runs there, as any message
whose sender is analysed with it, and not by a jitter that holds the executor's
whole window. That jitter counted it once too often.

In `examples/rt_av_demo`, with `obstacle_detector` free on CPUs 2 and 3,
`lidar_driver` on CPU 2, `brake_controller` on CPU 4 and the detector's
`budgets: { detect: 8ms, declare_lost: 50us }`, `brake` is bounded at 9.05 ms
and the `lidar_to_brake` chain at 33.85 ms, against 60 ms. `just pool` states
`concurrency: { exclusive: [] }` for the detector, so no group can starve one of
its callbacks (#572). `just pool` in
`examples/rt_av_demo` reproduces it. `detect` runs in the detector's `scan`
callback and `declare_lost` in its 200 Hz watchdog timer. `just pool` states
an `arrival_curve` of 50 Hz with a burst of 2 on the brake's `obstacles`,
since the contract's timer path outputs `obstacles` on every tick while the
code sends "lost" once. That curve is the analysis's premise, not the demo's
contract: at startup the detector works off the scans queued while it was
being discovered, up to its depth of 10, and a run judging the curve
(`arrival-curve-runtime`) reports a breach about 265 ms in. The curve that
holds then, a burst of 11, puts the chain at 81.85 ms. The 50 us is a stated
budget, not a measured one, and the bound rests on it: at 500 us a tick,
lidar is bounded at 39.25 ms and the chain at 55.15 ms. `play_launch measure` on a run of the demo prints what each path
took, and while a run goes Health reports `rt_budget_exceeded` for a callback
past its budget.

Lidar's messages release the executor's `detect`, which is charged on
lidar's CPU above it. Counted by its arrival, `detect`'s jitter holds lidar's
own window, so each round lidar's window raised the jitter and the jitter
raised the window: at 500 us a tick nothing was bounded (P15). In lidar's own
window `detect` is now counted by lidar's runs instead: once for each run
before the one counted, and for those left over as the window starts, which
were released less than `detect`'s own bound and the transit before. Each
way of counting is a bound alone, and the lesser is kept. The rounds also
take each thread's least bound, counted run by run where that is lower. Where the
thread's timer can be set late (its `sleep_setup` above 0), the time from
its clock reading to its wait counts that callback only for what was left
over then, since the thread ends no run of its own in between. And the
callback is released no later than lidar's end counted from its timer's time,
which holds lidar's lateness and its run together (#549): counted as the
lateness plus lidar's window, each held lidar's response, and at 50 Hz with
50 us of setup the rounds settled past the lateness cap of four periods,
with no bound. Now lidar there is bounded at 60.85 ms from its timer's time,
three of its periods: it is late often enough to fall behind, which a bound
that size says. With `brake_controller` on
CPU 3, brake and its 100 Hz watchdog are charged to the detector too, as if all
three shared one CPU: the bound holds, but the chain's is 188 ms. That
detector is a plain node, whose executor play_launch does not start, so its
workers stay free.

A real-time `component_container_mt` that the plan places on a set of several
CPUs runs one executor worker on each, pinned, under `--container-mode
observable` (the default) with `realtime.executor: auto` (#522). play_launch
sets `PLAY_LAUNCH_EXECUTOR_CPUS` for it, and `check` then credits the CPUs:
while a callback waits with every worker busy, the other composables' runs
count spread over the workers, and each composable's own callbacks in full.
Two composables each running 8 ms every 20 ms on two CPUs are bounded at
12.2 ms, where free workers are bounded at 16.2 ms. A worker's run started
before a callback's window is counted from its own bound (carry-in, as in
global analysis). The least of that and the serialised bound is reported, so
pinning never makes a bound worse. The audit accepts a worker alone on one
CPU of the set and reports one on any other CPU. A container that forks some
of its composables, `component_container_isolated`, stock containers and
`realtime.executor: stock` keep their workers free.

What is not analysed, and says so: the composables of a container that runs each on a thread of its own
(`component_container_isolated`) when they share its CPU. A service
client's response callback runs on its node's thread, released by each run of
a server of its service and the client's link's `max_transport` after it, so
a server outside the launch tree or a client with no link leaves it without a
bound. With several clients of one server each client counts every answer,
which makes its bound loose but never wrong. A callback that waits for the
response (`call: blocking`) has no bound. A composable is analysed on its container's
thread, or on one of its own with `--container-mode isolated`. In play_launch's
container each of its callbacks has a time of its own
([2.11](#211-the-most-urgent-callback-first)); a node with its own `main()` has
one for all of them, since rclcpp may pick any first.

**A budget must hold the executor's own work.** After a callback an executor, rclcpp's
or play_launch's, rebuilds its wait set, waits, and picks the next one. A bound, a proved
one too, holds only if the `budget` covers that work. One from `play_launch measure` does,
as far as the run showed it: the callback's own longest work, plus the longest work its
executor was seen doing before a callback and after one, in any position of a wake-up.

- **That work depends on the container.** Measured on one laptop with nodes of four timers
  each, it was at most 0.07 ms with one node in the container, 0.11 ms with four and
  0.15 ms with ten. The comment above a budget names the container and what it held.
  **Measure again when you add nodes to a container or remove them.**
- **It includes the interceptor's own work,** since `measure` reads a run made with
  interception on. On one host that was about 5 us per callback, and 7 us with events
  recorded (a Threadripper, not PREEMPT_RT; one container, 50 subscriptions). Run with
  interception on, that is part of the cost; without it, the budget is larger than it
  needs to be by about that much. Both are the safe side. `just interceptor-overhead` in
  `tests/fixtures/rt_workspace` measures it on your host.
- **A bound counts the last callback's share too,** though the callback has ended by
  then. So it is longer than it must be, by up to those 0.07 to 0.15 ms, until the
  certificates state that work apart (#234).
- **A budget you write by hand** has to hold the work as well. So does one measured
  before version 0.47: measure it again. `measure` says so when a recording is too old
  to have it.

With interception on, a run compares each callback, with the executor's work before it,
against the budget it was given (`rt_budget_exceeded`). Before the next run, `check`
compares the budgets the platform file states now with what a recorded run's callbacks
took:

```console
$ play_launch check bringup.launch.xml --sched bringup.system.posix.yaml \
    --against play_log/latest
Callback budgets in play_log/latest: 2 callback(s) judged against a stated budget, 1 over it, 0 with no budget stated
  warning[budget-below-measured]: /w/guard: the message on /w/a callback is budgeted 4000 us of CPU time, and in play_log/latest a run of it took up to 5200 us ...
```

Each callback is judged against the figure the analysis charges it, as the run-time
check (`rt_budget_exceeded`) judges it: a subscription's, the most of the paths its topic
starts; a service's, or one no path takes, the node's `budget`. The run does not record a
timer's period, so a timer callback is judged against the largest budget of the node's
timer paths, and where those differ the warning says the match is not exact: the run then
took more than any budget that could be the callback's. The figures are the run's, on the
host and in the container it ran in.

Taken as given, and printed below the table: callbacks do not block, a node has
one executor thread, publishes once per run, and has no callback the contract
does not state. The last is never quite true: every rclcpp node also answers its
parameter services and `/parameter_events` (about 0.1 ms each on a Neoverse-N1).
State `terms.parameter_services` and they are counted as one more callback on
each node's thread, and the note says so. A node's executor is also taken to wake up only
for a callback. A wake-up with none takes CPU time that no cost holds; `callbacks.json` and
`play_launch measure` say how many a run had (#280).
`interception/callbacks.json` of a run lists every callback, and each one that
blocked. Writing a line to a file can block: in one run of the demo a `printf`
held a callback for 692 ms.

**Proved or bounded.** Under each bound the table says what backs it:

- *proved*: the configuration is one ros-contract's response-time theorem covers
  (`SCHED_FIFO`, one CPU per node, one periodic callback per node, or
  several periodic ones that play_launch's container runs by rank, and nothing
  on the CPU the theorem leaves out), with tied priorities run first-come. A
  container that runs by rank may share its priority with threads that each
  run one callback: its executor yields to them before each look under
  `SCHED_FIFO`, so they are stated ranked ahead of its callbacks, and the
  bound names that premise. Beside another thread that runs several callbacks,
  or under `SCHED_RR`, it is bounded, not proved. It is
  proved once the theorem's checker accepts the bound's certificate and a
  run keeps the premises the plan cannot show. `check` writes each CPU's
  certificate (`--certificates <file>`, ros-contract's `rta-check` format) and has
  ros-contract's Lean checker judge it: give it with `--lean <ros-contract's proofs/
  directory>` after `lake build rta-check` there, or `check` uses the one
  built in the pinned ros-contract checkout. A bound it accepts reads `proved (R1), given
  that the stated costs include the executor's work between callbacks and that it wakes up
  only for a callback: ros-contract's Lean checker accepted its certificate`. With no checker, the table
  says the plan's certificates were not checked, and the bound reads `not
  yet proved (R1)`: the word "proved" never stands alone for a bound Lean
  did not judge. A claim the checker does not accept is an error,
  `response-certificate-rejected`, naming the path, and the bound is
  bounded, not proved. A certificate the checker cannot finish in 30 s
  (`--lean-timeout <seconds>`, 0 for no limit) reads `not checked (checker
  timed out after 30 s)`: its bounds are bounded, not proved, and it is no
  error. The claim is the busy window; the wake-up of the
  job's own thread, added after, is outside the certificate.
- *bounded, not proved*: sound by standard response-time analysis, with the
  reason it is not proved: `SCHED_RR` among equals, real-time throttling that
  can engage, the fair server of 6.12 and later, a reservation, several CPUs,
  a lock charged as blocking, a node with its own `main()` and several
  callbacks, a timer that can be set late by its period or more (a tick can
  then be skipped), or a callback released by a message whose releases are
  not proved. A timer set late by less than its period is proved: its case
  states its executor's `sleep_setup` and the jitter it has besides, and
  ros-contract's checker computes the lateness again and refuses a jitter
  below it (ros-contract #220). The checker counts the more urgent work by
  its stated jitters; where a message releases some of it, `check` may count
  that load by its sender's runs and find the timer less late. Such a timer's
  CPU writes no case, and its bounds say so, since the checker would not
  accept the lateness stated. The proof takes as given the releases of everything that can delay a
  bound, so a message's callback keeps the bounds at its own priority and below
  on its CPU from being proved until something proves its period and jitter.
  `check` writes the CPUs as one system with a stream from each such
  callback's sender (ros-contract's format 6). A stream holds where Lean
  accepts the sender's bound and the callback's jitter covers the sender's
  jitter, that bound and the link's `max_transport`; the callback, and the
  bounds it held up, are then proved. What a stream that holds takes on trust,
  that a message is delivered within `max_transport`, is printed under the
  table as `ASSUMED: the messages of <sender> reach <callback> within 0 ms to
  <max_transport>`. A stream does not hold where its sender has no accepted
  bound, where its sender is less urgent than the callback on one CPU (the
  sender's bound would rest on the callback's releases), or where the
  delivery is longer than the jitter allows. Those callbacks still have a
  certificate with the releases given, and where Lean accepts it the line
  ends `ros-contract's Lean checker accepted the arithmetic`: the bound
  follows from that period and jitter. A callback at a higher priority than
  every message-released one is proved over them either way. A bound that
  counts a message together with what sends it is left out of the
  certificate, and the line says so.
- From ros-contract v0.3.84 the system is written as format 13, which
  judges its streams jointly: every stream is assumed, each CPU is answered
  with those releases, and the checker checks every hop and that the streams
  form no loop without a timer. Where that holds, a stream whose sender's
  bound rests on its own callback's releases holds too, such as a timer and
  the subscription it feeds on one level of one CPU, which format 6 refuses.
  A sender whose own reported bound is shorter run by run is claimed there
  at its window, as the hop's premise only. Under the table, `--explain`
  says whether the streams of the system hold jointly or were answered as
  format 6, one by one. The system as the analysis states it is often not
  shown to: a callback's jitter there can rest on its sender's run-by-run
  response, below the window the checker certifies, so that hop fails.
- So the system is asked a second time, *restated from its own claims*: from
  no jitter, each round claims every sender's least bound and gives the
  callback it releases the jitter that bound asks for, until nothing
  changes. A callback is proved by this system where its streams hold jointly
  and the bound certified there is no more than the one reported; its line
  says `in its system restated from its own claims (format 13)`. Where the
  certified bound is more, the reported one stays, not proved, and the line
  names the certified figure: `ros-contract's Lean checker certified 16.000
  ms for it, ..., which is more than this bound`. No reported bound changes. Where no round
  is the last, or callbacks release each other in a circle with no timer in
  it, the system cannot be restated, and the line under the table says why.
  Event chains' routes are not taken from the restated system, and a callback
  whose sender is on a CPU with no case has no stream in either.
- An *event chain* whose route runs through such a system is written as a
  route of it too (ros-contract's format 7): its first charged callback,
  then the stream to each next one, with `max_latency` as the bound. A
  chain counts from the publication of its input, and a route from its first
  callback's take of it. Where a stream of the system carries the input
  from its publisher, the route enters by that stream (ros-contract's format
  18): the checker counts its delivery, and names it with the other streams
  below. Where a node of the scope publishes the input and no stream carries
  it (the first callback is released by its stated `arrival_curve`), the
  checker does not see the link: its `max_transport` is off the bound the
  checker is given and in the total printed, and the line names it:
  `ASSUMED: <publisher> to <node> within <time> ms, and not lost`. The
  checker sums the hops' accepted bounds and each stream's `max_transport`;
  format 13 takes no routes or chains, so they go in a copy of the system
  in format 7 (10 with chains, 18 with an entry, 19 with a cache and 22 with
  a callback released by its own arrival curve on the
  route), whose claims' answers are not read;
  the chain's line then reads `route: certified by ros-contract's checker at
  <total> ms, ASSUMED: no message on it is lost (<sender> to <callback>,
  ...)`, naming each stream the checker takes as lossless, and `proved` where every
  hop's bound is proved. A sum past `max_latency` is a
  `chain-response-time` warning naming it, even where the analysis' own
  total fits: the certificate claims each bound rounded up to a whole
  nanosecond and the stream's delivery, which the route must fit as
  written. A route format 7 does not carry reads `route: not checked by
  format 7: <why>`: an earliest route, a clock or a wait on it (a timer
  hop, a sampled read), a cache, a `sync:` path, or a callback whose
  CPU has no certificate.
  A subscription that stores the chain's input (`sampled: true`) and also
  triggers the path on the route is an ordinary triggered hop there: the
  path runs once per message, and only the other paths, which read the
  stored message, wait for a release of their own.
- A hazard whose monitored topic falls silent has a line of its own,
  `hazard <h>, level <l>, from the last <topic>` (ros-contract's format 20).
  Its route starts at the watchdog, the timer path the subscription's
  `fault_reaction` names, and its time counts from the last message
  published: that message's delivery, the response of the callback that
  records it, `max_outage`, the clock's granularity, the watchdog's tick and
  jitter, then the route from the watchdog to the safe state's command. The
  terms are printed. It has to fit the `ftti` (or the level's `within`) less
  the settle, and a sum past that is a `chain-response-time` warning. Every
  time is in the host's own clock, with a stated `clock.drift` off the `ftti`.
  The proof covers the run's first silence,
  and one that lasts: a run in which the topic comes back later is outside
  what ros-contract has proved so far (ros-contract #252). It is written for one monitored topic
  with one publisher, a subscription that reacts by `mechanism:
  application`, and a target that states `measured.<target>.clock.granularity`;
  otherwise the line says what is missing.
  Under it, the line says `nothing is shed or changed at the switch into
  '<level>' in this run's plan, so its bound is the steady one`. That is a
  fact about the plan, not a separate proof. play_launch stops or demotes no
  node when a level is entered, and a mode's `overrides:` set requirements,
  never a rate, a budget or a priority. So the work that runs through the
  switch is the work that ran before it.
- A chain whose first path runs only once its input is silent (that
  watchdog, with `in_mode`) reads `route: starts at a silence: judged under
  hazard <h>`. No message of its input travels it, so no time counted from
  one is reported as certified.
- Where no message joins two CPUs (each subscription's releases are its own
  `arrival_curve`), a route over caches still needs its writers and readers
  in one system: the CPUs' cases are written once more as one, with no
  stream, for the route alone. A cache's writer needs a case on one CPU to
  be in it. A writer that is not real-time, one on a cluster (certified
  alone, in format 12), and one whose CPU has no certificate are each
  refused, and the line says which.
- A certified route assumes that no message on it is lost. One way to lose
  one is a full queue, and under each such chain `check` says, queue by
  queue, whether that can happen: `queue of <callback>: holds every message
  that can wait in it: at most 2 at once, and its depth is 5`. A message
  waits from its arrival until its callback's run takes it, at most the
  callback's certified bound and the wake-up before it, so the messages
  that wait together arrived within one such window. `check` counts them
  over every publisher, with the jitter the certificate states where the
  message reaches the queue, after the link. The depth is the
  subscription's `qos: { depth }`, or its topic's; with no `history` it is
  read as `keep_last`'s. A queue whose depth is not stated, or whose history
  is `keep_all` or `system_default`, is `NOT shown to hold them`, with the
  depth that would do. So is a cache's, which is not counted.
  This is `check`'s own arithmetic, not ros-contract's checker's. It takes
  each run of the callback to take one message, as rclcpp's executors do,
  and it says nothing of the way to the queue: a `best_effort` link, or a
  publisher whose own history is too short, can still lose a message, so
  the route's assumption stays.
  A stated depth too small for a subscription that releases a path is
  `warning[queue-depth]`, on a chain or not, with or without the checker.
- A chain that passes through a node with no real-time schedule (a node
  `check` gives no response time) is written as a chain of routes
  (ros-contract's format 10): the run of hops before it, an *external leg*
  through it, and the run after. The leg's bound is stated, not analysed:
  the link's `max_transport` into the node, each of its paths'
  `max_latency`, and the link out. Such a chain reads `route: certified,
  with stated legs, ... never proved`, since nothing checks the leg, and
  the closing note lists every stated leg beside every stream assumed
  lossless. A chain that starts or ends at such a node, or whose node
  states no `max_latency`, is not written. The release of the hop after the
  leg still needs its own fact (an `arrival_curve` on its subscription), or
  that hop has no bound.
- `NOT BOUNDED`: a fact is missing, as above.
- A *cluster*, threads free on a set of several CPUs under global fixed
  priority, is written as ros-contract's format 12 (#407, ros-contract
  #151). The engine finds each thread's bound by the test the checker runs:
  Bertogna and Cirinei's, plus the dispatch lag Δ charged per scheduling
  event, plus every interrupt source charged to each job. Under the table,
  `--explain` prints either `Cluster [cpus]: ros-contract format 12,
  certified ...; ASSUMED: a dispatch lag of <Δ> ms (measured), <n>
  interrupt source(s) (affinity unstated, every source counted; hard
  interrupts do not nest)` or `not written as ros-contract format 12:
  <why>`. No case is written:
  - without a stated Δ;
  - where the host model does not say which CPUs the kernel isolates, or
    one of the cluster's is isolated (`isolcpus`: the balancer never
    reaches it);
  - where real-time throttling is not shown off;
  - with sections no thread preempts, a lock, work above the threads other
    than interrupts, a thread released by another's message, or a timer set
    up after the clock is read.

  Δ is `measured.<target>.dispatch_lag` (ros-contract v0.3.87). Measured
  on Linux, it is printed as "measured: a figure of a run, not a
  guarantee", and a certified cluster holds assuming that figure. Each
  `measured.<target>.interrupts` row is a source:
  - its `cpus`, where stated, decide whether it is counted: a row whose
    CPUs miss the cluster is not, and one with none stated is counted on
    every CPU;
  - its `response`, where stated, is its `R`; otherwise `R` is its
    handler's cost, under the premise that hard interrupts do not nest,
    which the line names.

  A run can refute a stated Δ and the stated interrupt sources, never
  confirm them. `play_launch launch ... --measure-dispatch` (or
  `realtime.measure_dispatch: true`) records, for each real-time thread that
  may run on more than one CPU, how long it waited while a CPU of its set ran
  less urgent work or nothing. It also records the interrupt time on those
  CPUs. The results go to `dispatch_lag.json` and the run's `premises.json`.
  It needs the CPU watch (`play_launch setcap --watch-cpus`). It slows every
  wakeup and context switch on the host, so the run's timings are not a
  normal run's.

  The cluster's bounds in the table do not change.

With `--format json` each kind is an info finding, `response-kind`.

A run with a real-time plan reads the premises only a run can show and writes
them to `play_log/<run>/premises.json`, with the time window they were read
over: the kernel holds the planned priorities, no budget limits real-time work
(`sched_rt_runtime_us = -1` before 6.12), no real-time callback gave up the
CPU partway through, and none published several messages in a run on a topic that
releases a real-time node. A fifth, `message_order`, backs no proof: the times that count
a callback's runs one by one need it. Each is held, failed or unknown, and the Health page opens
`premise_failed` or `premise_unknown` for each one that is not held. Unknown is
not held: a run without interception cannot show that no callback suspended.

```sh
play_launch check my_robot bringup.launch.xml --explain \
    --host play_log/latest/host_model.json --host terms.yaml \
    --against play_log/latest
```

`--against` keeps a bound proved only where every premise of that run reads
held, and then says it is backed for that run's window only. Otherwise it
lowers the bound to bounded, naming the premise. The design is in
[`docs/design/linux-realization-map.md`](../design/linux-realization-map.md).

### 2.10.1 One word per bound, and `--require certified`

Every bound `check --explain` reports leads with one of three words (nano-ros
RFC-0154 D8a, #372). The words change no number.

- **Certified**: ros-contract's checker accepted its certificate, and every
  premise is stated or proved. The word names what the bound assumes, each
  figure a run measured or a person declared: always the stated costs (a
  `budget` is a declared observed cost, never a proven worst case), and each
  term the host states (`--host` terms, the platform file's interrupt and
  blocking rows), named with the `source` its file gives it, whether that
  says measured, stated or ASSUMED: for example `interrupts (rtla osnoise,
  ...)`. The source field is read, never the term's name.
  `Certified, guaranteed` appears only where a bound assumes no such figure.
- **Analysed**: computed, not certified, with the reason. A bound the checker
  refused reads `Analysed: REFUSED: ...`, with the checker's answers.
- **Unbounded**: no response time.

A bound from a format 12 cluster (global fixed priority over several CPUs)
reads its cluster's word (#648): Certified only where the checker bounded
every claim of the cluster's case and the path reports no less than its
task's claim, assuming the case's premises as well (its dispatch lag, measured
or stated, and each interrupt source); Analysed where the case was not
written, not checked or not certified, or where a message releases it (its
jitter would be stated, not proved).

Where the cluster's case is written, each path on it reports its task's
claim, plus its own thread's wake-up, as its bound (#653): the case states
the dispatch lag Δ that stands for Linux's placement, and each interrupt
source, so neither is missing. The engine finds the claim, so the bound is
the same with a checker and without one. Where no case is written, the path
has no bound, as before.

The word names Δ by its source: `measured: a figure of a run, not a
guarantee`, or `ASSUMED: stated, not measured`. A Δ below 1 ms also says
that #407 measured rare stalls of about 1 ms on a loaded PREEMPT_RT host,
which a smaller lag does not cover. A Δ with no source is no premise: the
case is not written. A Certified cluster bound is backed by that named
assumption.

A run can refute it. `check --explain --against <run>` with a run made with
`--measure-dispatch` judges each cluster against what the run recorded, and
only those clusters. A bound from a cluster loses its Certified word, naming
why, where the run shows any of these:

- a thread on the cluster's CPUs that waited longer than the stated Δ while
  a CPU of its set ran less urgent work or nothing;
- an interrupt that ran longer than its stated source's cost. An interrupt
  is matched to a source whose name holds `irq <N>`, a softirq's name such as
  `net_rx`, `ksoftirqd` or `ktimers`, and otherwise held to the largest
  stated cost;
- a CPU whose busiest two adjacent 10 ms bins held more interrupt time than
  the stated sources charge over 10 ms;
- a figure the run could not count completely, which is unknown.

Where only the lag was past, the note also gives the claim at the run's lag,
as a figure of that run, not a bound. A run that measured nothing changes
nothing. A run never confirms Δ or the sources: one that shows no more than
they state leaves the bound Certified on the same assumption.

A chain is Certified only where the checker certified its route and every hop
is Certified; a hop with no bound reported reads Analysed, never Certified by
its absence. It then assumes what its hops assume, that no message on it is
lost, and each stated leg.

`check` always prints which checker judged the bounds, with `--explain` or
without it: `Checker: ros-contract's rta-check (<path>, cases for ros-contract
<tag>) judged the certificates`, or `Checker: none ran (<why>), so no bound is
Certified`.

`check --require certified` fails the check:
- for each bound it holds that does not read Certified (`bound-not-certified`,
  naming the path, its word and why);
- once where no checker judged the plan (`require-no-checker`), and where no
  scheduling plan was resolved.

`--for` narrows which bounds it holds:
- `--for hazard:<name>`: the nodes the hazard reaches, by the criticality
  derivation's roles;
- `--for criticality:<low|medium|high>`: the nodes of that criticality or
  above, derived from the hazards first, and from the node's label only where
  no hazard reaches it. Each error says which it was.

### 2.11 The most urgent callback first

rclcpp's executor collects the callbacks that are ready and runs them all, in an
order the contract has no say in, before it looks again. An urgent message can
wait for every one of them. For real-time composables play_launch's container
looks again after each callback and runs the most urgent ready one. An urgent
callback then waits for at most one less urgent callback, the one already
running.

The order comes from the contract, as the `chain_aware` priorities do: event
chains by criticality and by how little time they leave, then the paths outside
any chain. A callback takes the rank of the most urgent path it triggers. What no
path names, the parameter services for example, comes last.

| Runs by rank | Does not |
|---|---|
| Composables of a real-time container (`observable`, the default) | A node with its own `main()`: it brings its own executor |
| Real-time composables with a process each (`isolated`) | `component_container_mt`, or `--use_multi_threaded_executor` |
| | `--container-mode stock` |

Nothing has to be turned on. A run writes the order to
`play_log/<run>/callback_ranks.tsv`, and the container logs how many callbacks of
each node it found:

```
/worker: 4 callbacks run by rank
```

A callback the contract states and the node does not have is a warning there.
Timers are told apart by their period, so two timers of one node with the same
period share the more urgent rank.

**On Humble, rclcpp's executor wakes up twice for each callback.** At the end of
every callback it triggers its own interrupt guard condition, so its next wait
returns at once with nothing to run, rebuilds its wait set and waits again. A node
fed at 100 Hz waited 1303 times in 8 s for 658 callbacks (ltrace: 672 triggers of the
executor's guard), under Fast DDS and Cyclone DDS alike, and in rclcpp's own
`component_container` too. Each such wake-up costs CPU time on the node's thread
right after its callback, 12 to 22 us on one host. Jazzy's executor no longer
triggers it. play_launch's container never does, which is one more reason to run
real-time composables in it on Humble. `callbacks.json` counts these wake-ups
(`no callback`), and `play_launch measure` gives their rate.

`realtime: { executor: stock }` in the `--config` file gives rclcpp's executor
back. Give `check` and `resolve` the same `--config`, so that they calculate for the
executor that runs.

## 3. Verifying

```bash
just verify               # capability state of the binaries
just verify-sched-rt      # launches a fixture UNPRIVILEGED and checks EVERY thread
```

Expected `verify-sched-rt` output:

```
  talker    pid=12345  threads=11  fifo=11/11  prio=20  cpu=0
  listener  pid=12346  threads=11  fifo=11/11  prio=20  cpu=0
```

`fifo=11/11` is the number that matters: all threads, not just the main one.

play_launch checks this itself. After applying a schedule it reads every
thread back from the kernel, and a difference counts as a failed apply. While
a launch runs it compares every planned process again each 5 s, and the Health
page reports `sched_changed` (a node had its schedule and lost it) or
`sched_not_applied` (it never had it).

That covers the middleware's own threads (DDS receiving, events). They take their
node's priority and CPUs. When one leaves the plan, the issue names it and says what
follows: a raised one interrupts its node's callbacks and can delay the nodes it now
runs above, and a lowered one makes the node's messages wait for less urgent work.

`play_log/<run>/threads.json` lists every thread of every planned process: name,
policy, priority, nice value and CPUs as the kernel has them, beside what is planned.
It is rewritten when a check finds a change, and a process that ended stays as it was
last seen. `kind` is `main`, `middleware` or `unknown`. It comes from the thread's name,
so it is a hint: Fast DDS 2.14 and Cyclone DDS name their threads, and another
middleware or version may not.

`nice`, a `cpus` list and `uclamp_*` in a platform file's `overrides:` are applied to
every thread as well. `uclamp_min` does nothing on a real-time policy, and `check`
says so.

Manual, for a live system:

```bash
pid=$(cat play_log/latest/node/<name>/pid)
for t in /proc/$pid/task/*; do chrt -p ${t##*/}; done   # per-thread policy
taskset -cp $pid                                        # affinity
```

## 4. Hand-placed schedules: `priority_assignment: manual`

`manual` derives nothing: every node starts in the default (non-RT) task,
and the platform file's `overrides:` place the nodes you name. It is the
form for a schedule you want to state by hand:

```yaml
target: posix
priority_assignment: manual
overrides:
  control_node: { priority: 20, sched_class: SCHED_FIFO, core: 0 }
  sensor_node:  { priority: 10, sched_class: SCHED_FIFO }
```

```bash
play_launch launch rt_demo bringup.launch.xml --sched manual.system.posix.yaml --sched-apply warn
```

**The legacy `system.toml` scheduling schema is gone** (0.22, phase 41.6).
Hand-written tasks with `[[assign]]` bindings used to reach the `manual`
mapper through a `.toml` bridge; a `.toml` platform file is now refused with
a message naming this form. To migrate one, write an override per node with
the priority, `sched_class` and core its task gave it. An `[[assign]] scope =
"/ns"` rule becomes one override per node in that namespace (resolve the
model to list them: `play_launch resolve <pkg> <file> -o model.yaml`, then
`structure.nodes`). Every duration is written with a unit: `budget: 8ms`,
never `budget_us: 8000`.

## 5. Troubleshooting

| symptom | cause | fix |
|---|---|---|
| warn: `no privilege to apply ... cap_sys_nice` | helper not capability-granted | `play_launch setcap` — the message names which case you are in |
| `It WAS granted (...), but the binary has been replaced since` | rebuild/upgrade replaced the binary; a capability is bound to file CONTENTS | `play_launch setcap` again — expected after every rebuild |
| `the binary is UNCHANGED, so something removed it` | `setcap -r`, a filesystem without xattr support, or a copy over the same path | `play_launch setcap`; if it keeps happening, check the mount options |
| `error while loading shared libraries: lib...rosidl...` | someone ran `setcap` on the **main** binary (`AT_SECURE` drops `LD_LIBRARY_PATH`) | `play_launch setcap` (it strips it) |
| `priority_assignment: X` requires `resources.rt_priority_band` | platform file's `resources` doesn't declare a band, or `target` isn't `posix` | add `rt_priority_band` to `resources`; non-`posix` targets aren't derivable by play_launch's built-in mappers today (nano-ros's job) |
| ``platform file ... targets `zephyr`, but --target requested `posix` `` | wrong file resolved for the target, or wrong `--target` passed | check `--target`, or that the right per-target file is on disk |
| warning: `priority N outside band [min, max], clamping to ...` | derived or overridden priority exceeds the platform file's band | widen `rt_priority_band`, or fix the override |
| warning citing both a contract and a platform file | a pinned priority order contradicts the contract's declared rate/deadline order | re-check the override, or accept the warning if intentional |
| `--explain` prints a no-op note | no platform file resolved (no `--sched`, nothing on the overlay/provider channels) | pass `--sched <path>`, or ship one via the overlay/provider channels |
| `the legacy system.toml scheduling schema ... was removed` | a `.toml` platform file | rewrite it as `priority_assignment: manual` with `overrides:` (§4) |
| composable skipped: `pid no longer matches its start_time` | the composable died right after loading; its PID may have been recycled | benign — nothing to schedule |
| `chrt -p <pid>` shows `SCHED_OTHER` but the node "should" be RT | `chrt -p` reads only the main thread — or the node is in the default task (no fact, no override) | check all TIDs; check contract facts / overrides coverage |
| EPERM with caps correct, inside a container/slice | cgroup `rt_runtime = 0` gate (`CONFIG_RT_GROUP_SCHED`) | provision RT bandwidth for the cgroup |
| strict run aborts at startup | that's strict working: no privilege or bad spec = no launch | `play_launch setcap`, or use `warn` |

## 6. Related documents

- Design of record (v2, derived scheduling): [`docs/superpowers/specs/2026-07-16-rt-config-v2-design.md`](../superpowers/specs/2026-07-16-rt-config-v2-design.md)
- Spec schema in depth (v1 + v2): [`ros-launch-manifest/docs/scheduling.md`](https://github.com/nano-ros-project/ros-contract/blob/v0.3.6/docs/scheduling.md)
- Design of record (apply layer, current — the full Linux policy surface:
  `sched_setattr(2)`, `SCHED_DEADLINE`, uclamp, typed placement):
  [`docs/superpowers/specs/2026-08-10-linux-sched-feature-surface-design.md`](../superpowers/specs/2026-08-10-linux-sched-feature-surface-design.md) ·
  Roadmap: [phase 60](../roadmap/phase-60-linux-sched-surface.md) ·
  Measured result: [reservations vs fixed priority](../reports/rt-mixed-criticality/reservations-result.md)
- Design of record (apply layer, **superseded** — phase 38's pre-`sched_setattr`
  design, kept as a record of what was decided then; its status line says what
  reversed it): [`docs/superpowers/specs/2026-07-06-linux-sched-apply-layer-design.md`](../superpowers/specs/2026-07-06-linux-sched-apply-layer-design.md)
- Design of record (RT helper, per-TID, capabilities): [`docs/superpowers/specs/2026-07-14-rt-helper-design.md`](../superpowers/specs/2026-07-14-rt-helper-design.md)
- Design of record (event chains and derived routes, §1.7): [contract primitives — facts and requirements, never consequences](../design/contract-primitives.md) · [chain-aware mapper](../superpowers/specs/2026-07-17-chain-aware-mapper-design.md) (the clock-segmented ranking; its authored-`chains:` input was superseded by the derived route) · Roadmap: [phase 67](../roadmap/phase-67-contract-primitives.md), [phase 68 §W4](../roadmap/phase-68-contract-consequences.md)
- Manifest format reference (triggers, event chains, rule severities): [`ros-launch-manifest/docs/launch-manifest.md`](https://github.com/nano-ros-project/ros-contract/blob/v0.3.6/docs/launch-manifest.md#cross-scope-event-chains) · every accepted key, generated from the parser's own table: [`docs/format-reference.md`](https://github.com/nano-ros-project/ros-contract/blob/v0.3.6/docs/format-reference.md)
- Roadmap and implementation history: [`docs/roadmap/phase-38-linux_rt_scheduling.md`](../roadmap/phase-38-linux_rt_scheduling.md), [`docs/roadmap/phase-41-rt_config_v2.md`](../roadmap/phase-41-rt_config_v2.md), [`docs/roadmap/phase-44-vocab_v2_chain_mapper.md`](../roadmap/phase-44-vocab_v2_chain_mapper.md)
