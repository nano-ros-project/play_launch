# The middleware's locks in real-time processes

Status: **design, for review** (#628). No product code yet.

Owner of this document: what a run must make true. The certificate writer
that states it (format 5 `lock_facts`, R10) is play 133's, after #613;
section 4 is the interface the two of us agreed.

## 0. The problem in one paragraph

`just check-certified` (#620) bounds nothing in `examples/rt_av_demo` with
the host terms as measured. The reason given for every callback is the
same: the middleware's locks are plain mutexes with no stated protocol
(`terms.middleware_locks.protocol: none`), so a thread that wants one can
wait for a holder that any other thread preempts, without limit (#124).
With the middleware's locks taken away (the counterfactual), all five
callbacks are proved and ros-contract's checker accepts 5 of 5. So the
middleware's locks are the one fact between the demo and a proved chain on
the host as measured.

This document says which locks a real-time thread really takes, what makes
each provable, what the checker needs stated, how a run checks that it
held, and how to get there. **Scope: Fast DDS 2.6 (Humble's default
RMW).** Cyclone DDS comes later.

## 1. Which locks a real-time thread takes: the census

Measured, not inferred from names. `rt_av_demo` with `composed:=true`, the
three safety containers on CPUs 4, 6 and 8 at SCHED_FIFO 38, 39 and 40
(`bringup.system.composed.posix.yaml`), `--container-mode observable`,
`--sched-apply warn`, `interception: { locks: cpu, locks_processes: all }`,
90 s, on host118 (not PREEMPT_RT; see section 6). Two runs, identical but for
the transport: Fast DDS's default (shared memory and UDP) and
`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`. Source: `interception/locks.json` and
`threads.json` of each run.

### 1.1 Every thread of a real-time process is on one level and one CPU

`threads.json`, both runs: each safety container has 12 threads (10 named
`component_conta`, the executor and Fast DDS's own threads, which the
kernel names after the process; `pl-locks`, the measuring thread; and
`timer_alarm`), and **every one** is SCHED_FIFO at its container's priority
on its container's CPU. The scheduling sweep (phase 38) applies the plan to
every TID. This is the fact everything below rests on.

### 1.2 Two kinds of lock, and only one is shared across levels

| run | locks a real-time thread took | shared with a lower-priority thread | in shared memory | longest wait by a real-time thread on a shared lock |
|---|---|---|---|---|
| default transports | 898 | **44** | 44 | 312 us (`/safety/brake_box`, a lock in `/dev/shm/fastrtps_port*`) |
| UDPv4 only | 818 | **0** | 0 | none |

Every lock a real-time thread shared with a less urgent one was a Fast DDS
shared-memory port mutex: one lock in a mapping several processes use,
taken by the safety containers (on other CPUs, at other priorities) and by
the best-effort `load_node` processes at SCHED_OTHER (the telemetry
logger, 1387 holds, longest 36.8 us). No protocol on one CPU can describe
that lock: its takers are on several CPUs and several levels, in several
processes. With UDPv4 those locks are not taken at all.

Every other lock is **process-private**: a mutex in one container's memory,
taken only by that container's threads, which by 1.1 are all on one level
and one CPU.

### 1.3 How long the private locks are held

Longest hold per phase (`locks.json` `phases`), wall time, with the number
of holds that spent more than 20 us off the CPU after the slash:

| container | library | locks | steady | graph change | startup |
|---|---|---|---|---|---|
| lidar_box, default | Fast DDS | 313 | 302.2 us / 0 | 373.8 us | 6374.8 us / 63 |
| lidar_box, UDPv4 | Fast DDS | 257 | 352.0 us / 0 | 448.1 us | 1366.6 us / 0 |
| detector_box, default | Fast DDS | 320 | 249.1 us / 0 | 339.6 us | 10510.0 us / 71 |
| detector_box, UDPv4 | Fast DDS | 264 | 223.6 us / 0 | 337.1 us | 1532.7 us / 0 |
| brake_box, default | Fast DDS | 301 | 349.0 us / 0 | 354.2 us | 10796.3 us / 98 |
| brake_box, UDPv4 | Fast DDS | 245 | 383.3 us / 0 | 338.5 us | 1512.5 us / 0 |
| each, either | rcl | 22 | 13 to 30 us / 0 | 11 to 20 us | 12.4 to 16.3 ms (node creation) |
| each, either | rmw | 14 to 20 | none held | 3.4 to 22.3 us | 11.0 to 14.7 ms (node creation) |

The steady-state Fast DDS sites are `StatelessWriter::unsent_changes_reset`
and `ReceiverResource::OnDataReceived`. In steady state no hold went off
the CPU in either run. At startup the default transports had 63 to 98 holds
off the CPU per container, and UDPv4 had none. Startup and graph changes
are a different phase (a phase's term holds only while no node, endpoint or
participant appears or leaves, `locks.json`'s note), so a bound proved on
the steady figures is stated as such (section 4).

### 1.4 Nesting, condition waits and the middleware's threads (P1)

Measured with the census extension (#628 P1): composed rt_av_demo, UDPv4,
90 s, host118 quiet, run `play_log/2026-12-30_20-50-18`.

| container | locks taken nested, steady / graph change / startup | nested takes in steady state | condition waits inside a section, any phase |
|---|---|---|---|
| lidar_box | 79 / 148 / 217 | 286552 | 0 |
| detector_box | 86 / 153 / 223 | 813891 | 0 |
| brake_box | 83 / 118 / 217 | 596728 | 0 |

- **Fast DDS nests**, every second, as expected: a `DataWriterImpl` lock
  around the writer's history and liveliness locks, `StatusCondition`
  inside the entity's status lock, `MessageReceiver` inside
  `ReceiverResource::OnDataReceived`, and a `StatefulReader` lock taken
  under another of its own. So the facts state `nested: true`, which
  ros-contract's checker admits for single-level `plain` from v0.3.93
  (5aae070), each section stated to include the sections inside it.
- **No condition wait was made while another middleware lock was held**,
  in any phase. That is the suspension the census could not see before; it
  stays a premise checked every run (`locks.json` `nesting`,
  `cond_waits_holding`).
- **`single_level_locks` held in every part** for all three containers:
  one level, one CPU, not shared, no hold off the CPU, no `sched_yield`
  while holding (the RankedExecutor yields before each look, never inside a
  section), every wait on the waiter's level. A first run with a build
  beside it saw six holds off the CPU per container; on a quiet host none.
  A loaded host is part of what the premise judges.
- **Under load the holders do leave the CPU, and not by preemption.** The
  same census beside a build loop in another worktree (memory locked with
  `realtime.lock_memory: on`, so no fault reads from disk), with the census
  telling a hold the thread gave up the CPU in (`off_cpu_blocked`, a
  voluntary context switch) from one it was preempted in
  (`off_cpu_preempted`): each container had **one** hold off the CPU in
  the steady state in 90 s, **blocked**, never preempted, on Fast DDS's
  `WaitSetImpl::wait` lock taken under `ConditionNotifier`, 15 to 72 us off
  the CPU. The kernel's `migration/N` threads (priority 99, above every
  real-time thread) ran 1000 to 1500 times on each real-time CPU, because
  the build's ordinary threads were balanced onto CPUs 4, 6 and 8 while the
  nodes idled, but they preempted no holder; every wait for a lock was on
  the waiter's own level. What is left is a sleep in the kernel inside the
  section.

  **What the holder slept for (#636).** The CPU watch's `sched_switch`
  program now classifies each switch a planned thread makes itself into an
  uninterruptible sleep: `reclaim` (the task carries `PF_MEMALLOC`, which
  direct reclaim and memory-cgroup reclaim set for their whole duration,
  checked against kernel 5.15's source), `mmap_lock` (its process's
  `mmap_lock` had a writer and waiters, read once as the switch happens: an
  observation, not a proof), or `uninterruptible` (any other). An
  interruptible sleep is not recorded. play_launch matches each blocked
  hold's window against the records (`locks.json` `blocked_holds`, and
  `blocked_by` per lock and phase). A hold with no record in a window the
  watch fully covered reads `interruptible`. Any doubt reads `unknown`: a
  reading that lost records, a window outside the readings, or a thread not
  known to be planned (counted apart as `not_planned`, since the watch
  records only planned threads).

  Three loaded runs (composed rt_av_demo, build loop beside it, memory
  locked; host118):
  - **Every blocked hold of the safety containers was covered**: 4 of 4
    (`uncovered` 0, no record overwritten).
  - **The three in steady state were `uninterruptible`.** None was reclaim,
    none `mmap_lock`. Two were at the receive thread's
    `ReceiverResource::OnDataReceived` and one at `WaitSetImpl::wait`. The
    fourth, at startup (`rmw_create_service`), was interruptible.
  - The best-effort nodes' 1,800 to 2,250 blocked holds a run are
    `not_planned`, as they must be.

  So the build's memory pressure is not the cause. The holder sleeps
  uninterruptibly in the kernel for something else: an I/O wait, or a
  kernel lock such as a socket's (`lock_sock`, which a send from inside
  the receive path can wait on). Telling those apart needs one more field
  (`in_iowait`), or the kernel stack, which this design keeps from the
  user (`kptr_restrict`). Either way the section suspends, so a hold like
  this breaks `no_suspension` for its window. The premise has to report
  it, and a bound holds only for windows without one.
  #637 is the follow-up that tells the two apart.

  This verdict is host118's (not PREEMPT_RT). On PREEMPT_RT, spinlocks
  and most kernel locks become sleeping rt-mutexes, so an uninterruptible
  sleep inside a section may be more common there, not less. The host
  where it counts is #618's, and the classification has to be repeated
  there.

  Where the classification can be wrong:
  - **`reclaim` too often:** `PF_MEMALLOC` is also set by a few other
    paths, such as a socket marked `SOCK_MEMALLOC` (swap over the network)
    and kswapd itself. A ROS node runs none of them.
  - **`mmap_lock` either way:** the lock word is read once, on one CPU,
    while another may change it. A writer that just let go reads as no
    `mmap_lock` (the wait then counts as `uninterruptible`). A writer that
    just took it while this task slept for something else reads as
    `mmap_lock`. On PREEMPT_RT the lock has no `count`, so the read is left
    out and such a wait counts as `uninterruptible`.
  - **`interruptible`:** this is an absence, so it is only claimed where
    the window lies inside contiguous readings that lost nothing and the
    thread was listed as planned. A thread that began and ended between two
    readings is `not_planned`, not interruptible.
  - **Not exercised by these runs:** the `reclaim` and `mmap_lock` classes
    were not seen in a live run here; only the unit tests and the
    uninterruptible records above exercise the path.

  **Cost:** the program grew from 3062 to 3103 instruction slots (limit
  4096). The common path gains one test of the switch's state. The
  classification runs only for a planned thread entering an uninterruptible
  sleep. With `scripts/bpf_switch_cost/` (ordinary threads, warm cache,
  main's helper and this one alternated over 15 rounds, host118) the medians
  were 115 ns (main) and 150 ns (this) on the watched CPU, and 67 and 46 ns
  on another. The spread between rounds was 100 to 280 ns, so no difference
  was resolved. The classifying path itself was not timed: the bench's
  pipe sleeps are interruptible.

  The split costs one `getrusage(RUSAGE_THREAD)` per hold when the lock is
  taken, and one more at unlock only for a hold that was off the CPU:
  267 ns a call on host118, beside the two `CLOCK_THREAD_CPUTIME_ID` reads
  (343 ns each) that `locks: cpu` already makes. It runs only under
  `interception.locks: cpu`; the default `locks` measurement (wall time
  only) makes no system call per hold.

  So `no_suspension` does not hold on a loaded host, and the design does
  not pretend it does: the premise reports each such hold as broken for
  its window, with the lock, the site and the kind (blocked or
  preempted), and a bound proved under it holds only for windows the
  premise held. Two things narrow it, neither yet measured: real-time
  CPUs the general scheduler does not use (a cpuset partition, which
  `play_launch setcap --partition-cpus` provisions; it also keeps
  `migration/N` off them), and no allocation inside a section (Fast DDS's
  `WaitSetImpl` reuses its vectors after warm-up; one that grows is a
  section that can block).

- **The middleware's threads have names now**, after the function that
  created them (`threads.json`, and `locks.json` `threads_started` with the
  full creating site). Per container: `ResourceEven` (Fast DDS's event
  thread, `ResourceEvent::init_thread`), `UDPChannelRe`, `-2` and `-3`
  (receive threads, one per locator), `fastrtps` (an unexported Fast DDS
  function), `rmw_fastrtps` (the rmw listener), with the container's
  own threads (`ControlChann`, `timer_alarm`, `SignalHandle`) and the
  executor (`component_conta`). The terms name a thread
  `<member>#<name>`, unique within a process.

Still not seen: locks interposition cannot reach (section 2.3), and a
PREEMPT_RT host. On PREEMPT_RT a plain `pthread_mutex` is the same futex,
but the kernel's own locks become sleeping rt_mutexes, and the study saw
Fast DDS's holders sleep in steady state (#244) where this host shows
none. Every hold length here is host118's, not the target's.

## 2. Per lock: remove it from the path, or prove it

### 2.1 The shared-memory locks: remove them (option B)

Take the shared-memory transport off the real-time processes:
`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`. Measured on this demo, with the same
two runs:

| | chain p50 | chain p99 | chain max | CPU lidar / detector / brake box |
|---|---|---|---|---|
| default transports | 13.77 ms | 14.39 ms | 15.16 ms | 11.8 / 48.4 / 20.9 % |
| UDPv4 | 13.61 ms | 13.98 ms | 15.43 ms | 11.7 / 48.4 / 20.4 % |

(4217 and 4218 chains after the first 250, from the brake's `CHAIN`
lines; CPU from each container's `metrics.csv`, the last two thirds of the
run.) **The range measured is 33 to 38 bytes a message at 50 Hz** (the
three safety topics' `mean_message_bytes` in `endpoint_stats.json`), and
for that range the cost is within run-to-run noise. It does not carry to
large messages: a point cloud over UDP is copied through the kernel and,
past one datagram, fragmented and reassembled, where shared memory hands
over a buffer.

So the fact is stated **with the range it was measured for**, and the run
judges every real-time topic against it:

```yaml
realization:
  middleware:
    transport: udpv4
    measured_for: { max_message: 38B, max_rate: 50Hz, run: "host118 play_log/<run>" }
```

A real-time topic whose messages exceed `max_message` (from
`endpoint_stats.json`, as Health reads it now) is a Health issue,
`rt_transport_unmeasured`: the latency and CPU the plan assumed for the
transport were not measured at that size. Past one UDP datagram it joins
the existing D2 rule, `large_udp_message` (`health/host.rs`), which today
warns only where UDP is certain (Cyclone DDS) because Fast DDS takes shared
memory on one host; with the transport stated as `udpv4` it is certain for
Fast DDS too, so the rule warns there as well. Measuring a larger size is a
new run and a new `measured_for`, never an extrapolation.

It is a configuration, so it is **stated**, not hidden in an environment
variable: the platform file's `realization:` gains the transport the
real-time nodes use (`realization.middleware: { transport: udpv4 }`, the
exact key to settle with play 133), play_launch sets the environment for
those processes from it, and the run checks it in `dds_report.txt` (the
transports each participant opened) and in a premise (section 5). The
existing `shm-priority-inversion` warning already names the fix; with the
fact stated it becomes a check.

What B gives up: shared memory's throughput for large messages on the real-time
nodes only. Best-effort nodes keep their transport, so a mixed topic
between a real-time and a best-effort node goes over UDP. Fast DDS matches
transports by locator, so that works without configuration on the
best-effort side.

### 2.2 The private locks: one level, one CPU, so the existing `plain` (option A0)

nros 241's answer (2026-12-30): formats 3 to 5 already judge
`facts.lock_facts` with protocol `plain` **when every taker is on one
level**, with `ceiling` and `inherit` for the other cases, proved sound
(ros-contract #138). By 1.1, every taker of a private lock in a safety
container is on one level and one CPU. So the private locks need **no
interposer at all**: the protocol that runs is the one stated, a plain
futex mutex among threads of equal SCHED_FIFO priority on one CPU, where a
holder is never preempted by another taker (equal priorities do not preempt
each other under SCHED_FIFO), only by more urgent work, which the analysis
already charges.

What must be true for that, and what checks each (section 5):

1. Every taker is a thread of the container, at the container's priority,
   on its CPU (`threads.json`, the sweep).
2. No taker is in another process: no lock in a shared mapping (`locks.json`
   `sharing.in_shared_memory` = 0; true under 2.1).
3. **No section suspends**: no hold off the CPU (`holds_off_cpu` = 0 in the
   phase the bound is for), no condition wait with another lock held (1.4:
   none measured), no `sched_yield` while holding (1.4: none).
4. **Nesting is stated**: Fast DDS nests (1.4), so the facts say
   `nested: true` with each section including the sections inside it.
   ros-contract's checker admits that for single-level `plain` from v0.3.93
   (5aae070: under single-level `plain` no taker ever waits for a lock,
   whatever it already holds); with any ceiling, inherit or two-level lock
   in the case it stays `unanalysable lock`. Equal-level takers add nothing
   to `blocking` (nros 241): a same-level task behind a claim already
   blocks by its whole cost.

### 2.3 Where `plain` does not hold: a ceiling (option A), and what interposition cannot reach

`plain` stops holding the moment a process mixes levels: a container whose
composables run at different priorities (a ranked container is one thread
today, but a pinned pool or `--container-mode isolated` with differing
priorities is not), or a middleware thread deliberately given a priority of
its own. For those, the protocol to realize is **`ceiling`, exactly as
formats 3 to 5 state it**: immediate priority ceiling, the mutex set to
`PTHREAD_PRIO_PROTECT` with `prioceiling` equal to the most urgent taker's
SCHED_FIFO priority (`pthread_mutexattr_setprotocol`,
`pthread_mutexattr_setprioceiling`, or `pthread_mutex_setprioceiling` on an
existing mutex), one CPU, no suspension inside a section. That is what the
checker proves; format 16's `fifo_suspend` (a ticket FIFO with the holder
boosted above the cluster) is a different protocol and is **not** what an
interposer setting `PTHREAD_PRIO_PROTECT` realizes, so it is never stated
for it.

The interposer would set the protocol when a mutex is first taken by a
thread of a real-time process (glibc allows changing a mutex's ceiling
while unlocked, and its protocol only at initialization, so the wrapper has
to wrap `pthread_mutex_init` as well, and a statically initialized mutex,
`PTHREAD_MUTEX_INITIALIZER`, has no init call to wrap: that is a gap).
What interposition cannot reach, or must handle:

- **Condition variables.** `pthread_cond_wait` releases and retakes its
  mutex inside libc. With `PTHREAD_PRIO_PROTECT` glibc's condvar works,
  but the wrapper must see both edges to measure, and a wait with another
  mutex held is a suspension inside a section (refused).
- **trylock and timedlock** paths: a `pthread_mutex_timedlock` that times out
  is a waiter that gave up; it changes nothing for the holder, but it must
  be counted as a wait, not a hold.
- **Robust and process-shared mutexes** (Fast DDS's shared memory): several
  processes, several CPUs. Not single-CPU; removed by 2.1 instead.
- **glibc's internal `lll` locks** (malloc arenas, stdio, the dynamic
  linker, `pthread_once`): they never pass through `pthread_mutex_*`, so no
  interposer sees them, and no protocol can be set on them. Within one
  single-level process they are still `plain` among equals, but they are
  **not measured**: the design states them as unverified, and reduces them
  (no `printf` on a real-time path, memory locked and preallocated, the
  dynamic linker done before the first callback: `LD_BIND_NOW`).
- **Futex-based locks of the middleware's own** (Fast DDS's
  `TimedConditionVariable`, `std::atomic` spin loops): not mutexes. The
  census (`locks.json`'s note: semaphores and futex waits are not measured)
  does not see them; whether Fast DDS 2.6 has any on a real-time path is
  read from its source before a ceiling is claimed there.

Cost and risk of A, for when it is needed: glibc raises and restores the
holder's priority with a system call on a `PTHREAD_PRIO_PROTECT` lock and
unlock, where a plain futex makes none uncontended, so on the 2.4 to 4.0
million holds per 90 s per container measured here, that is tens of
microseconds of CPU per second per container, to be measured. Changing a
library's internal mutexes' protocol can deadlock code that relies on
recursive or error-checking types; the interposer keeps the type and changes
only the protocol and ceiling.

### 2.4 Holders that sleep (#244)

A holder that leaves the CPU inside a section breaks `plain` and `ceiling`
alike. What sends a holder off the CPU, and what removes it:

| cause | removed by | left |
|---|---|---|
| a page fault (first touch, or memory paged out) | `realtime.lock_memory` (mlockall, `play_launch_memlock`) and touching memory at startup | faults on memory mapped after startup (a new endpoint) |
| allocation (`malloc` taking an arena lock, `mmap`) | preallocation; a real-time allocator is out of scope | Fast DDS allocates on graph changes, so bounds are for the steady phase |
| logging I/O (`printf` to a full pipe, `RCLCPP_*` to a file) | no logging on a real-time path; play_launch's console drain never blocks a writer (#0112) | the brake's `CHAIN` line is a `printf` on the real-time path; `just bound` already turns it off (`for_bound()`), since its first run was late by a `printf` that waited 692 ms for the disk |
| a nested blocking call (a synchronous send, a full history with `KEEP_ALL`) | `KEEP_LAST`, asynchronous publishing where the middleware offers it | measured by 1.4's condition-wait record |

Where a cause cannot be removed, the lock it is held under stays NOT
BOUNDED, named with the cause. Host118 shows no hold off the CPU in steady
state under either transport; the study's PREEMPT_RT laptop showed them
(#244), so the PREEMPT_RT run (section 6) decides this.

### 2.5 The middleware's threads are interference, and what bounds their work

At the container's priority on its CPU (1.1), Fast DDS's receive, event and
announcer threads delay every callback there: they are tasks of the CPU's
case, not background. Two consequences.

**A measured cost is an assumption.** Their cost and period come from a
run. A bound that rests on them is "certified, assuming the measured
budget" in the verdict's words, the same standing as a callback's measured
budget (#620's MEASURED label), never "guaranteed". The certificate names
the run they came from, and the premise of section 4 judges every later run
against them.

**Their work is not periodic, so it needs a stated bound.** What the
middleware threads do in steady state:

| work | driven by | what bounds it |
|---|---|---|
| receiving user data | the subscribed topics' publishers | the topics' rates, already in the contract (the receive thread runs once per sample delivered, plus the heartbeats below) |
| heartbeats and acknowledgements (reliable QoS) | the number of matched reliable endpoints and the heartbeat period | matched endpoints × (1 / heartbeat period), from the endpoints this process created (`endpoints.tsv`) and Fast DDS's heartbeat period (default 3 s; stated where changed) |
| participant announcements | the number of participants in the domain | participants × (1 / announcement period); Fast DDS announces every 3 s by default |
| discovery of a new participant or endpoint | a node joining or leaving | **not periodic**: bounded only by a stated arrival curve of graph changes |

So the terms state, per middleware thread, `cost` per job and an arrival
curve, not a bare period:

```yaml
terms:
  middleware_threads:
    threads:
      - name: "/safety/detector_box#<receive>"
        cpu: 6
        priority: 39
        cost: <us>                                   # measured, run named
        arrival: { rate: <Hz>, burst: <n> }          # from the rows above
    participants: { max: 12 }                        # stated: the domain's ceiling
    graph_changes: { max: 1, in: 10s }               # stated: discovery's arrival curve
```

The participant ceiling and the graph-change curve are **stated
requirements of the deployment**, not measurements: a run cannot show how
many participants a domain will ever hold. The census run had 11
participants (ten processes and play_launch) and one graph change in
steady state (`locks.json` `graph_changes`).

**A participant joining mid-run is a covered phase, not an exclusion.**
`locks.json` already splits holds into startup, steady state and graph
change. A bound used while the system runs has to hold through graph
changes, since a monitoring tool or a respawn can join at any time. So the
blocking term for a lock is max(steady, graph_change), as `locks.json`'s
note already says, and the middleware threads' cost includes their
graph-change jobs at the stated arrival curve. Only **startup**, before
the plan's first release, is outside the bound, and the premise says so.
The premise of section 4 checks the stated curve: more participants than
`participants.max`, or graph changes faster than stated, is a broken
premise for that window, named, not a silent widening.

## 3. What the checker needs stated

Per CPU case (format 5), as agreed with play 133 (who writes it) and
checked with nros 241:

```yaml
terms:
  middleware_threads:
    source: "<run>"
    threads:                     # new: each middleware thread as a task (ros-contract #171)
      - { name: "/safety/detector_box#<thread>", cpu: 6, priority: 39, cost: <us>, period: <ms>, jitter: <ms> }
  middleware_locks:
    source: "<run>"
    protocol: plain              # or ceiling where a process mixes levels (2.3)
    nested: false                # stated, never defaulted; only where true (2.2, item 4)
    longest: 383us               # the premise monitor judges against it
    locks:                       # new
      - key: "<library>+<site>"  # stable per process: the call site locks.json groups by (#174)
        takers:
          - { thread: "/safety/detector_box", section: <us> }
          - { thread: "/safety/detector_box#<thread>", section: <us> }
        # ceiling: <priority>    only with protocol: ceiling
```

`terms:` is the `--host` file play_launch parses itself (`host_terms.rs`),
so no ros-contract release is needed; it can move under `measured.<target>`
later without changing the writer.

Still open, each blocking a proof until answered:

1. **Nested sections under `plain`** (nros 241): is `plain` with nesting
   among one level's takers on one CPU admissible, as a longer section, or
   must it be `nested: false`?
2. **Naming the middleware's threads.** Fast DDS 2.6 does not name its
   threads; the kernel shows them as the process (`component_conta`). A task
   needs a stable name and a cost and period of its own. The interposer can
   name a thread by the start routine `pthread_create` was given
   (interposing `pthread_create` as `locks.c` interposes the mutex calls),
   which gives Fast DDS's receive, event and announcer threads distinct
   names; their costs and periods come from `callbacks.json`-style
   per-thread accounting, which today covers only the executor (#171).
3. **SCHED_OTHER takers.** Under 1.1 there are none in a real-time process;
   if a process ever has one, the lock is refused, not certified.

## 4. How a run checks that it held

Each fact stated in section 3 is a premise the run judges, as the existing
`middleware_locks` premise judges `longest` today:

- **`premises.json`**, premise `middleware-locks-protocol`: over the window,
  every real-time process's threads on one level and one CPU
  (`threads.json`, read each second as now), no lock in shared memory taken
  by a real-time thread (`locks.json` `sharing`), no hold off the CPU, no
  nesting where `nested: false` was stated, and every section within its
  stated length. Each reports held, broken or not observed, with the
  phase.
- **Health issues**: `rt_lock_shared` (a real-time thread took a lock in
  shared memory: the transport fact did not hold), `rt_lock_off_cpu` (a
  holder slept), `rt_lock_nested`, and the existing hold-exceeded check,
  each naming the lock key and the thread.
- **The transport** (2.1): `dds_report.txt` lists the transports each
  participant opened; a real-time participant with shared memory open
  under a stated `udpv4` is a broken premise.
- The middleware threads' stated arrival (2.5): participants counted in
  the domain (`discovery.json`, Health's `discovery_pressure` source) against
  `participants.max`, and graph changes against their curve. A window that
  breaks either is named.
- The phases: a bound covers steady state **and** graph changes (2.5);
  only startup is excluded, and the premise reports which phases each
  window held through.
- The transport's measured range (2.1): `rt_transport_unmeasured` and
  `large_udp_message` for a real-time topic outside `measured_for`.

### 4.1 What is built (#628 P3)

The premise is the existing `single_level_locks`, extended rather than a
second one beside it. Its parts split by **who can judge them**.

**The run judges these itself.** Each is held, failed or unknown:

- `complete`, `one_level`, `one_cpu`, `not_shared`, `no_yield`,
  `waits_on_level`, as before.
- `no_suspension`: a hold in which the holder **blocked** fails it (#635
  tells blocked from preempted; `locks.json` names what it slept for,
  #639). A hold that was only **preempted** on its own CPU keeps it held,
  with the count: the analysis charges that time as interference.
- `no_cond_wait`: a condition wait made while holding another middleware
  lock fails it, since that section suspended.
- `transport`: the process maps a Fast DDS shared-memory file (the
  read-back of 2.1) fails it.

**These rest on a stated fact the run does not read.** Each is
`not_judged`, never held, with what was seen:

- `nesting` (per process): the nested takes, against
  `terms.middleware_locks.nested`.
- `participants` (the run's): the most participants in the domain, as
  Health's discovery source counts them, against
  `terms.middleware_threads.participants.max`.
- `graph_changes` (the run's): when each graph change after startup was
  seen, to the 5 s reading, against
  `terms.middleware_threads.graph_changes: { max, in }`.

The premise is `not_judged` where every part the run judges held: it is
never written `held` on facts it did not compare.

**`check --explain --against <run> --host <terms>` judges the rest.** It
backs a bound proved with plain locks only where:

- the run's own parts held;
- nesting is absent or `nested: true` is stated;
- the participants are within the stated `max`;
- no `max + 1` graph changes fall within `in` widened by the run's
  reading interval (`reading_interval_ms`, the longest gap between two
  readings). A change's time is its reading's, so changes read just over
  `in` apart may have been within it: the check errs toward failing.

An unstated fact fails the premise and is named. A run older than this
change, which recorded none of the three, backs nothing.

**Window by window.** The premise carries `windows`: consecutive Health
readings (every 5 s) with the same phase, live status and broken parts
form one window, from `start_unix_ms` to `end_unix_ms`.
- The phase is `startup` (the window's live status is `excluded`: no
  bound covers it), `steady` or `graph_change`.
- A count that grew within a reading (a blocked hold, a condition wait, a
  yield) breaks only that window, named under `broken`. A part that reads
  failed as it stands breaks every window it is failed in.
- Each window also records its nested takes, graph changes and most
  participants, with `stated: "not judged: needs --host"`.
- Past 1000 windows the oldest are merged, and the merged window says so.

Where these facts should live in the end is #643: under ros-contract's
`measured.<target>`, so that the run judges every part live.

### 4.2 The middleware's threads as tasks, measured (#628, ros-contract #171)

A single-level `plain` lock is analysable only where every taker is a
stated task (ros-contract #138). ros-contract #171 gives a platform file the
key for that, `measured.<target>.middleware_tasks.<rmw>.<role>: { match,
count, unit, cost, releases }` (ros-contract v0.3.102; a role covers every
process of the RMW, and `count` is the most threads it matches in one
process, bf1d5a7). A measurement run fills it in.

The locks followed in ros-contract v0.3.103 (#250):
`measured.<target>.middleware_lock_sites.<rmw>` states each
`<library>+<site>` lock with its takers by role (`executor` or a
`middleware_tasks` role), with the protocol, `nested` and the build the keys
were read on. play_launch reads it as a row per process and lock
(`host_terms::lock_from_sites`), since each process has its own copy; the
`--host` rows win where both are given.

**How.** `--measure-middleware` (`realtime.measure_middleware`) has the CPU
watch's helper attach two more programs, on `sys_enter` and `sys_exit`.
For each thread of a planned real-time process (play_launch's own left
out) they keep its system calls and, for each call that can end a job
(`recvmsg`, `recvfrom`, `recvmmsg`, `epoll_wait`, `epoll_pwait`, `poll`,
`ppoll`, `select`, `pselect6`, `clock_nanosleep`, `nanosleep`, a futex
WAIT; numbered per architecture, x86_64 and aarch64, picked when the helper is built and pinned by its tests, and any other architecture is refused at build), the jobs that call would cut. A job runs from a return of the call
to the next entry into it, and its cost is the thread's CPU time in
between, from the switch program. Each call's returns are counted by
value, so a futex wait that timed out is told from one another thread
woke. The sockets a receive returned messages on are named by their port
through the RTPS port mapping (d0/d1 metatraffic, d2/d3 user data). The
helper writes nothing it decided: `middleware_jobs.json` holds every
candidate call's figures.

`play_launch measure` then classifies each thread from its calls alone,
never from its name (`execution::middleware_jobs::classify`):

- It takes the call the thread blocked in longest. If another call took a
  tenth as long, the thread is not a task, since no one call ends its jobs.
- A receive, or a wait for descriptors in a thread that also received, is
  `unit: receive`.
- A sleep, or a futex wait that always timed out, is `unit: timer`.
- A futex wait another thread woke is not a task: a condition variable or
  a shared-memory transport's signal, whose signaler is not stated (nros
  241 on ros-contract #171).

It prints the key under `measured.<target>`, with every figure a term
`{ max|min, source: measured, n, run, conditions }`, and `check` reads it
(#643): each real-time process gets `count` threads of each role of its
RMW, at its CPU and priority, named `<process>#<role>` (the names a lock's
takers will use, ros-contract #250), a `per_message` role released by
every subscription of the process's nodes plus `extra`. Under it come, per process, the threads that are not
tasks and why, and the premises a task's lock rests on:
- `takers_complete`: every taker of a middleware lock is a task; the main
  thread is taken to be the executor, whose callbacks are stated elsewhere.
- `one_level`, `one_cpu`, `no_suspension`, `no_cond_wait` and `no_yield`,
  echoed from `premises.json`.

**What the probe costs.** Measured 2027-01-01 on host 118 (AMD Threadripper
7960X, 6.8.0-138-generic, not PREEMPT_RT, shared: a load average of 19 to
22 on 48 CPUs), CPU 47, 15 alternating rounds, medians
(`scripts/bpf_switch_cost/syscall_cost.py`, `drive.py`):

| per system call (`getppid`, about 199 ns with no program) | added | IQR |
|---|---|---|
| the helper with its switch program only (every `--watch-cpus` run) | -1 ns | 2.5 ns |
| with the system-call programs, the caller not planned (every other thread on the host) | +86 ns | 1.2 ns |
| with the system-call programs, the caller planned (a measured thread) | +146 ns | 3.3 ns |

| per switch, warm (about 2.55 us with no program) | this CPU watched | another CPU watched |
|---|---|---|
| switch program only | +131 ns | +69 ns |
| with the system-call programs, the bench not planned | +387 ns | +332 ns |
| with the system-call programs, the bench planned | +556 ns | +520 ns |

The bench's threads each write and read a pipe around every switch, so
the last two rows include two system calls per switch: a measured thread's
switch costs about 556 - 2 x 146 = 264 ns more than with no program. At
+86 ns on every system call of every process, the programs are attached
only for a measurement run, which says so in the terminal, in
`run_info.json` (`measure_middleware: true`) and on the Health page
(`middleware_measuring`). A cost measured under them is inflated by the
probe; `measure` prints each role's most system calls in one job, times
146 ns, as the probe's share on this host. A way to attach only to the
calls that end jobs is #683.

The switch program changed too: the measuring flag sits in the per-CPU
entry it already reads. Against main's helper, same method and rounds:
+115 ns (main +103) on a watched CPU and +73 ns (main +70) on another,
inside the rounds' spread (IQR 41 to 60 ns). The switch program is 3642 of the
4096 instruction slots `just check-bpf-loops` allows, on both architectures.

**Results, rt_av_demo composed** (`--container-mode observable`, the
composed platform file, `--sched-apply warn`, `interception: { locks: cpu,
locks_processes: all }`, 60 s, host 118 as above, real contracts). Two runs:
Cyclone DDS (run `2027-01-01_20-54-03`) and Fast DDS with
`FASTDDS_BUILTIN_TRANSPORTS=UDPv4` (run `2027-01-01_20-55-14`).

| | tasks (cost, observed max over the three containers) | not tasks (a futex wait other threads woke) |
|---|---|---|
| Cyclone | `recvUC` receive 106.6 us, `recv` receive (ends at `pselect6`) 77.2 us, `recvMC` receive 35.8 us | `tev`, `dq.builtins`, `dq.user`, `gc`, `rmw_create_n` |
| Fast DDS | `UDPChannelRe` receive 62.0 us, `UDPChannelRe-2` 623.5 us, `UDPChannelRe-3` 411.1 us | `ResourceEven`, `rmw_fastrtps` |

- **`takers_complete` fails in every container, under both middlewares.**
  Each middleware's event thread (Cyclone's `tev`, Fast DDS's
  `ResourceEven`) takes the middleware's locks and waits on a condition
  variable other threads signal, as do Cyclone's delivery queues. So the
  lock stays unanalysable until ros-contract states a signaler's link;
  measuring these threads does not close #628 by itself.
- The threads that are tasks are exactly the receive threads: each blocks
  in its receive, or in the wait before it, and in nothing else.
- Cyclone's unicast receive port is ephemeral, outside the RTPS mapping, and
  carries metatraffic and user data alike, so its messages cannot be split
  by port. Fast DDS's ports follow the mapping. No receive's messages were
  split into contracted and uncontracted user data: the port cannot tell
  them apart, and `extra` is left unsized because the run counts the
  messages, not the gaps between them.
- play_launch's own threads in each node process appear as tasks:
  `pl-locks` (the census, about 2 ms a second) and `pl-ties`. That is the
  measurement's own load. It is present only when `interception.locks` runs.
- `no_suspension` failed once, in one Fast DDS container (8 holds the holder
  blocked in), and held in every other container.

**Who wakes a futex wait (#684).** ros-contract #239 proposes `unit: wait`
with `signaled_by`, which needs the signalers observed rather than
assumed. A measurement run now also names, for each futex wait of a planned
thread that returned 0, the thread that woke it (`middleware_jobs.json`:
each thread's `wakers`, `wakers_elsewhere`, `woken_unseen`, and the
snapshot's `waker_source`).

- **How.** A kprobe on `futex_wake_mark` (`mark_wake_futex` before 5.16,
  where not inlined) runs in the waker's context, under the futex's lock,
  when it takes a waiter off its queue. That covers `FUTEX_WAKE`,
  `FUTEX_WAKE_BITSET`, `FUTEX_WAKE_OP` and the wake part of a requeue. The
  waiter's slot records the current thread. The return is charged only
  where it is 0; a timeout, `EAGAIN` or `EINTR` had no waker and is counted
  with the returns as before (#692).
- **No address pairing.** The waiter is found through the queue entry's
  task, not the futex's address. So a `FUTEX_WAKE` of n releases n waiters,
  each charged to the waker, and a waiter requeued to another address is
  charged to whoever wakes it there, never to the thread that requeued it.
  Two processes sharing a virtual address cannot be confused.
- **Why not the wakeup tracepoint.** A first version read the waker at
  `sched_wakeup`. The kernel traces that on the woken thread's CPU when it
  was asleep on another one (`ttwu_queue_wakelist`), where the current
  thread is not the waker. `sched_waking` runs in the waker's context, but a
  waker takes the waiter off its futex before it wakes it, so a waiter that
  notices before it sleeps returns 0 with no wakeup of its own. On
  rt_av_demo under Cyclone, that left 11044 of 19259 returns of the
  containers' executor threads unseen, and named threads of other users'
  processes, which happened to run where the wakeup was traced. The probe has neither
  gap. The helper falls back to `sched_waking`, and says so in
  `waker_source`, where the kernel refuses to load the probe (its type
  information lacks `struct futex_q`, or lays it out otherwise) and where
  neither function attaches (absent, or inlined). Only a failure of the
  system-call programs themselves stops a measurement. Under the fallback,
  the returns it cannot see count as `woken_unseen`, never guessed.

Kernel probe (`execution::futex_waker_probe`, ignored by default), host 118:
one waker and one waiter, 100 wakes: all 100 charged to the waker. One
`FUTEX_WAKE` of 2, 100 rounds: both waiters charged to it, 100 each. A
waiter requeued by one thread and woken by another, 20 rounds: all 20 to
the second. 20 timeouts and 20 `EAGAIN` returns: no waker. Negative
control: charging every futex return, not only 0, fails the timeout case.

**Cost.** Same host and method as above, CPU 47, 15 alternating rounds,
paired medians against main's helper (`scripts/bpf_switch_cost/futex.c`,
`futex_cost.py`). A hand-off (a `FUTEX_WAKE` that unqueues the other thread,
its switch, and the waits around it) takes about 1.86 us with no program.
The probe adds 141 ns (IQR 64) where the bench is not planned, which every
process on the host pays, and 116 ns (IQR 54) where it is. It runs only
where a futex wake unqueues a waiter, and only on a measurement run. The
`sched_waking` fallback adds about 40 ns to every wakeup of the host
instead (`drive.py`, IQR 23 to 39).

**Results, rt_av_demo composed** (as above; runs `2027-01-02_08-21-43`,
Cyclone DDS, and `2027-01-02_08-22-49`, Fast DDS over UDPv4; every return
of 0 named, none unseen, no waker outside its process), summed over the
three containers:

| thread | woken | by |
|---|---|---|
| Cyclone `tev` | 211 | `recv` 190, `recvUC` 9, `gc` 6, `recvMC` 4, `dq.builtins` 2 |
| Cyclone `dq.builtins` | 424 | `recv` 424 |
| Cyclone `dq.user` | 17 | `gc` 17 |
| Cyclone `gc` | 50 | `dq.builtins` 32, `dq.user` 18 |
| Cyclone `rmw_create_n` | 59 | `dq.builtins` 47, `recvMC` 12 |
| Cyclone executor threads | 19260 | `timer_alarm` 13751, `recvUC` 5505, `gc` 4 |
| Fast DDS `ResourceEven` | 5795 | `UDPChannelRe-3` 3029, the executor 2755, `UDPChannelRe-2` 11 |
| Fast DDS `rmw_fastrtps` | 24 | `UDPChannelRe-3` 24 |
| Fast DDS executor threads | 19250 | `timer_alarm` 13745, `UDPChannelRe-3` 5505 |

- The signalers are the receive threads (tasks already), the middleware's
  own waiting threads (`dq.builtins`, `dq.user`, `gc`), and, for Fast DDS's
  event thread, the container's executor thread (which of its calls signals
  is not seen). The graph has
  cycles (`gc` and `dq.user` wake each other), which ros-contract #239's
  rule refuses, so those roles stay unstated unless the cycle is broken by a
  timeout arm.
- `play_launch measure` prints, under each thread another thread woke, a
  line naming its wakers with their roles where they are tasks (or `not a
  task`, `not measured`, another process), and then each cycle among a
  process's signalers by thread name. They are comments: #239's key is not
  in the pinned ros-contract.
- **Not covered.**
  - Coalescing: a condition variable signaled while its waiter is busy
    makes no system call, so the number of signals one wake served is not
    seen, and neither is a per-signal cost.
  - A wake that races the probe's attach, before the run starts.
  - The PI futex operations (`FUTEX_LOCK_PI`, `FUTEX_UNLOCK_PI`, the
    requeue-PI pair): their waits are not candidate waits.
  - `EINTR` is not in the probe, but takes the same branch as `EAGAIN`.

## 5. Prototype plan

On host118 (no PREEMPT_RT), in this order, each its own PR:

1. **Census extension**: `locks.json` reports, per lock, the locks held
   when it was taken (nesting) and condition waits with another lock held;
   `pthread_create` interposed to name threads by start routine. Re-run the
   census; this answers 2.2's item 4 and section 3's question 2 with data.
2. **The transport as a stated fact** (2.1): the platform key, play_launch
   setting it for real-time processes, the `dds_report` check and the
   premise. rt_av_demo's composed platform file states it.
3. **The writer** (play 133, R10): `lock_facts` from the grown terms.
4. **The premise and Health checks** (section 4).
5. `just check-certified` with the measured terms, the transport stated and
   the locks as `plain`: from NOT BOUNDED to proved, or to the exact
   remaining reason.

Option A's interposer (2.3) is built only if a process that mixes levels
needs it; rt_av_demo does not.

## 6. What needs the PREEMPT_RT host (#618)

- Every hold length in 1.3, and whether any holder sleeps in steady state
  (#244 saw them on the laptop). Host118's zeros are not the target's.
- The `lll` locks and futex waits (2.3), which only a kernel trace there can
  show (`sched_switch` with the holder's stack, as the study did).
- The cost of UDPv4 on the target's network stack, for the demo's messages
  and for a larger one.
- The run comparison: each certified bound against the observed response,
  the chain's included.

Until then the design's figures are host118's, named as such, and a bound
proved from them is proved for host118's terms, not the laptop's.
