# What the proof covers on Linux: the realization map

Status: draft, 2026-12-23. Owner: play 142 manager. Rows R2 to R6 follow nros
241's reading of `answer_sound` (2026-12-23). The model's premises are collected
in ros-contract's `proofs/docs/premises.md` (main 31c2b06); the Lean docstrings
stay the authority.

## 1. Why this exists

A bound can be sound without being proved. On 2026-12-23 play_launch nearly
shipped certificates for threads of equal priority in an encoding where each
thread counts the other as more urgent. That arithmetic is the textbook,
pessimistic way to handle ties, so the numbers were safe. But ros-contract's
`answer_sound` proves bounds for a model of the scheduler, and no Linux run
behaves like that encoding. Lean would have accepted each certificate, and none
of them would have said anything about the run. play 118 caught it by reading
the theorem's hypotheses. The certificates now use the encoding nros 241
confirmed: one level, distinct slots, rank 0 (`ahead`/`hold`).

The general rule this note fixes in place: **a verdict is proved only when the
run satisfies the model's premises.** Being pessimistic does not make an
encoding proved. Neither does Lean accepting a certificate: Lean checks the
certificate against the model, and only the premises connect the model to the
run.

## 2. Three kinds of verdict

`check --explain` will say which kind each response time is:

| Kind | Meaning | What backs it |
|---|---|---|
| **proved** | a certificate Lean checked, for a configuration whose row in section 4 names a theorem, with every premise of that row shown to hold | `answer_sound` (or the row's theorem) and the premise checks of section 5 |
| **bounded** | sound by standard response-time analysis, not proved | `ros-launch-rt-engine`'s arithmetic, tested against simulators and the textbook busy period (`tests/attack*.rs`, `tests/bounded.rs`) |
| **NOT BOUNDED** | a fact is missing, or the configuration is not analysed | the missing fact or the unanalysed row, named |

Today every bound prints the same way, so a reader cannot tell the first two
kinds apart. A premise that fails at run time moves a verdict from proved to
bounded and names the premise. It never moves anything to "proved".

## 3. Where premises are checked

| Premise | Checked by | Today |
|---|---|---|
| Policy and priority as planned | the read-back after apply (`sched::deviations`) and `sched_audit` every 5 s | yes |
| Priorities as planned on each CPU, distinct or tied as the row has them | the read-back, over all planned threads (`premises.json`: `priorities`) | yes, since 5.3 |
| No CPU budget (`budgeted = false`): RT throttling off, or shown not to engage | `host_model.json`: `rt_runtime_us = -1` (`premises.json`: `throttling`); statically, the busy windows found stay below the throttle's slack | yes, since 5.3; a run cannot show that throttling never engaged, so it fails where throttling is on |
| No suspension in a callback (`suspends = false`) | `interception/callbacks.json`: callbacks that blocked (`premises.json`: `suspension`) | yes, since 5.3; unknown without interception |
| A run of a callback releases a subscriber once | `interception/callbacks.json`: runs that published several messages (`premises.json`: `single_publish`) | yes (#393); unknown without interception; not seen from another thread or inside one process |
| A run of a callback publishes a message that releases a subscriber no sooner than its stream's best case after the run's release | `interception/callbacks.json`: each callback's least time from a run's start to such a message, and messages outside any run (`premises.json`: `publish_not_before_best`, by node, `not_judged`); `check --against` judges it against each stream's best case | yes (#718); unknown without interception or after lost events; a run's start is its end less its elapsed wall time, no earlier than its release; not seen from another thread or inside one process |
| No middleware lock held past the stated longest (`terms.middleware_locks`) | `interception.locks` in the real-time processes: the longest hold of a Fast DDS, Cyclone DDS, rmw or iceoryx lock in the steady state, and in graph changes once the run has one (`premises.json`: `middleware_locks`, with `largest_ns`). The run judges it against the longest the platform file it was resolved with states; `check --against` judges `largest_ns` against the longest it states | yes (#124), for bounds that rest on a stated longest, **in the steady state only**: holds of startup and shutdown are not counted, nor those of the last seconds before a run stops (they are judged 3 s after they end, and `premises.json` is written every 5 s), so `check --against` backs such a bound for the run's steady state. Unknown with `interception.locks` off (the default; `wall` costs about 40 ns per lock and unlock pair), before startup completes, where a real-time process never reported, or where a process lost holds (a stack too deep, a wrapper entered from another, an unlock with no lock taken since measuring began). The middleware's libraries, by file name: Fast DDS (`libfastrtps`, `libfastdds`, `libfastcdr`, `libfoonathan_memory`), Cyclone DDS (`libddsc`), every rmw (`librmw*`), zenoh-c (`libzenohc`), iceoryx (`libiceoryx*`); a lock taken from any other library is not the middleware's. Semaphores and futex waits are not measured |
| The single-level plain lock's monitored premise (ros-contract #138, `SingleLevelPlain`), per real-time process | `interception.locks` (`premises.json`: `single_level_locks`, with `processes`: each process's parts). `one_level`: every thread that held a middleware lock ran at one level (the policy read per thread and phase). `one_cpu`: the plan pins the process to one CPU and the audit found none of its threads off it (sampled every 5 s; the process is found by its threads). `not_shared`: no lock it held lies in a shared mapping. `no_suspension`: no hold spent more than 20 us off the CPU, measured only with `interception.locks: cpu`; one that did was preempted or suspended, which are not told apart, so it is unknown, never failed. `no_yield`: no `sched_yield` while holding one (`locks.c`'s wrapper, about 2 ns a call, 7 ns while holding). `waits_on_level`: every wait was on a holder of the process at the waiter's level (#420). `complete`: no hold lost | **evidence only** (#124 B): no bound rests on it until a platform file can state the middleware's threads as tasks (ros-contract #171), so `check --against` does not ask for it and the run raises no condition for it. Each part is held, failed or unknown; a process holds it only where every part does, unknown never counts as held. Steady state and graph changes only |
| No callback runs longer than the execution time the analysis charges it | `interception/callbacks.json`: each callback's cost against its own figure (`ros::callback_figures`, #433), node by node (`premises.json`: `callback_costs`, with `nodes`). `check --against` lowers a proved bound when a node it rests on is not held (`PathResponse::depends_on`: the nodes that can run on its CPUs and, transitively, every producer whose response is a release jitter there, with the nodes sharing that producer's CPUs) | yes (#437); unknown without interception, for a callback judged against another figure than the analysis charges (`budget_exact` false), for a node's timer or path subscription that did not run, and once events were lost. A run recorded before #437 backs no bound. Under PREEMPT_RT the kernel can take up to a tick off a thread's CPU clock for each stretch it runs, when a soft interrupt was preempted: one of `ktimers`, or one that any thread runs itself, as when it sends a UDP message (#471). A callback whose thread never left the CPU is charged the time on the wall. For the others the possible loss is counted (`interception::cpu_gap`: stretches x tick, at most the time on the wall for the callback itself), and a node with a run that may have been over reads as unknown. Where the accounting is known to be off, nothing is lost and nothing is added: `tsc=noirqtime` on x86, `irqtime=0` on arm64, or a kernel built without `CONFIG_IRQ_TIME_ACCOUNTING` (by the kernel's source, not tested) |
| A sender's messages are taken in the order sent (for `Analysis::shorter` only, no proof) | `interception/callbacks.json` (`premises.json`: `message_order`) | yes (#359); unknown without interception, or once events were lost |
| PREEMPT_RT, kernel release | `host_model.json` | yes (the analysis refuses otherwise) |
| One CPU per thread | the read-back of the affinity mask | yes |
| The executor dispatches as the model says | the ranked executor's design (W6), tests on each distribution | by test, not monitored |

## 4. The map

One row for each configuration a plan can produce. "Theorem" names what covers
it, with its premises. "Standard" means sound by standard analysis only.

| # | Configuration | Covered by | Kind today |
|---|---|---|---|
| R1 | `SCHED_FIFO`, distinct priorities, one CPU per thread, single-threaded executor, throttling off | `answer_sound`, encoding with one task per level | proved, once #102's certificates run |
| R2 | `SCHED_FIFO`, equal priorities on one CPU (FIFO among equals) | `answer_sound`, encoding (a): one level, distinct slots, rank 0. `Obeys.hold` with `threshold ≤ level`: inside a level a started job runs to completion, which Linux gives a FIFO thread (one preempted by a higher priority stays at the head of its list). Premise: no job suspends or calls `sched_yield` mid-job (either sends it to the tail) | proved, once #102's certificates run |
| R3 | `SCHED_RR`, equal priorities (the mapper's `rr_policy_for_ties`) | standard only. A slice expiry requeues a running thread behind its equals, which breaks `hold`. The textbook fix (count equals as interference) is sound for any work-conserving tie-break, but the run then does not obey the modified core's `start`/`preempt`, so `answer_sound` still does not apply. A theorem with `hold` relaxed for equal levels would cover it; nros 241 offered to write one if needed | bounded |
| R4 | any of R1 to R3 with RT throttling on (kernels before 6.12, as `sched_rt_runtime_us` = 950000) | not `answer_sound`: throttling is a budget (`budgeted`) | bounded (the throttle is charged) |
| R5 | 6.12+ with the fair server, not ruled out by the host reads | the server is a budget (`budgeted`), so not `answer_sound` | bounded (charged as a load above all threads) |
| R6 | `SCHED_DEADLINE` reservations in a partition | `cluster::global_edf` (GFB density test, less the interrupts); a reservation is a budget, so not `answer_sound`. On a partition of several CPUs it takes, as R7 does, that a waiting reservation moves to a free CPU at once (`SCHED_DEADLINE`'s push and pull, not yet measured), and a message's hand-over to it takes the same of its fixed-priority receiving thread (#407): `cluster::NOT_PLACED_DL` and `NOT_PLACED` are named. The kernel charges a reservation by the clock that can miss up to a tick (`rq_clock_task`, #471; read in 6.8.1, not measured), so a reserved thread can run past its runtime by that much, which the test does not count | bounded on a partition of one CPU; NOT BOUNDED on several, until `SCHED_DEADLINE`'s migration is measured |
| R6b | `SCHED_OTHER` (`Priority::Default`, nice-only) | nothing | not analysed (no response time) |
| R7 | several CPUs per thread (from #39, #98) | `cluster::global_fp` (Bertogna-Cirinei) gives a figure. Its premise, that a waiting thread moves to a free CPU at once, does not hold on Linux (#407) | NOT BOUNDED |
| R8 | the ranked executor (W6), composables on one container thread | `answer_sound` with callback ranks inside a level: one level, a rank and a slot per callback. The executor looks at everything ready before each callback, so none waits one more pass (`waits` false), and it takes one message at a time (`bursts` false). A less urgent callback that is running is the claim's blocking | proved where every callback is periodic and no other thread has the container's priority; otherwise bounded |
| R9 | multi-threaded executors | nothing | NOT BOUNDED |
| R10 | a callback that blocks (a lock, a synchronous call) | nothing (`suspends`); for a lock of the middleware, under a priority ceiling and never taken inside another, or plain with every taker on one level, `lock_facts` (format 5) | NOT BOUNDED, unless a stated bounding protocol (`middleware_locks`). Under `protocol: ceiling` with `nested: false` stated, proved as an assumption: nothing sets the protocol or checks it (#628). Without `nested`, or under `stack`, bounded. Under `protocol: plain` each thread and lock has to be listed (`middleware_threads.threads`, `middleware_locks.locks`): proved, assuming what is listed, where every taker of each lock is at one priority on one CPU, nested or not, which a run judges (`single_level_locks`); NOT BOUNDED where one is not, or `nested` is absent |
| R10b | a timer, set by an executor that sleeps for the time left (`rcl_wait`, #336) | `analyse_timers`: what more urgent work can do between the clock's reading and the sleep is release jitter. `answer_sound` takes every release on the CPU as given, and nothing in it shows a run keeps that jitter | bounded, on every callback of the CPU; proved again where every node's `sleep_setup` is 0 (a sleep until a point in time). play_launch's own executor has none (#344): its `timer_alarm` thread is a load at its priority instead |
| R11 | hybrid CPUs (P-cores and E-cores) | the analysis assumes one speed per thread; sound only if a thread's CPU set is all one core type and its costs were measured there | depends on the plan; `check --host` warns where a node's CPUs differ (`core-types-mixed`), not where the costs were measured |
| R12 | SMT siblings both running | interference from the sibling is not modelled | not covered; take siblings offline or keep them idle. `check --host` warns where one is online (`core-shared`) |

## 5. What changes

1. **Verdict kinds.** `sched_rta` gives each verdict its kind from its row and
   from the premise checks; `check --explain` prints it, and `--format json`
   carries it. The ledger's P1 note names rows, not "one core".
2. **Plans that land in proved rows.** The mapper never derives `SCHED_RR`:
   every tie runs under `SCHED_FIFO` (R2, proved with encoding (a)) and is
   reported as an unmitigated priority tie (ros-contract draft PR #114, for the
   tag after the cut). Ties are NOT broken into distinct priorities: that would
   reverse ros-contract design issue #53, since an exact tie has no order but the node
   name, which would make renaming a node change who preempts whom. A tie is
   not unsound under FIFO, so nothing needs breaking. Breaking ties by a real
   ordering fact (criticality, deadline, chain position) would be a new design
   issue in ros-contract. An explicit `SCHED_RR` override is still honoured, and shown
   as bounded.
3. **Premise checks.** The three "no" or "partly" rows of section 3 become
   comparisons: distinct priorities in the read-back, throttling from the host
   model, suspension from `callbacks.json`. A failed premise is a Health issue
   and lowers the verdict in the run's report.
4. **Hardware rows** (#113, done). R11 and R12 are `check` warnings when the host model
   shows a hybrid CPU or online SMT siblings on a real-time CPU.
5. **A review rule.** Every new encoding or analysis term names the theorem
   that covers it, or says "standard analysis, unproved". The question at
   review is: which theorem, under which premises, and does the run meet them?

## 6. Order

1. nros 241's answer on R3: given, standard only. The mapper change (5.2) is ros-contract PR #114.
2. Verdict kinds and the ledger rows (play 142 manager).
3. Premise checks, then the mapper's tie-breaking if R3 is standard only
   (play 118, after #98).
4. Hardware rows, with play msi's hybrid laptop as the first host that needs
   them.
