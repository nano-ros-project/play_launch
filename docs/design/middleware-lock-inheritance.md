# Priority inheritance for the middleware's mutexes (#124, part B)

Status: **on hold; the process-private shim is not to be built.** Merged
as the design of record (PR #413). Step 1's measurement (PR #416) then found
that on Autoware every middleware lock a real-time thread shares with a
lower-priority thread is in Fast DDS's shared memory: process-shared, which
section 2 deliberately never shadows. So the shim as designed would remove
none of them. Section 0 lays out the options for those locks; none is
decided or implemented.

## 0. The shared-memory locks (after step 1)

What step 1 measured (Autoware planning simulator, 150 s, all 48 processes,
four nodes at `SCHED_FIFO` 40 to 60, a loaded host without PREEMPT_RT;
PR #416):

- **Shared locks.** 196 middleware locks were held both by a real-time thread
  and by a lower one: co-use, not contention. All 196 are Fast DDS port
  mutexes in `/dev/shm/fastrtps_port*`, and none is inside one process. The
  latter follows from the apply sweep, which gives a real-time process's
  threads one priority.
- **Waits.** A real-time thread waited for 31 of them in the steady state,
  for at most 1.72 ms (`mrm_handler`). Lower threads held them for at most
  2.84 ms.
- **What the waits do not show.** Who held a lock during a wait is not
  recorded, so these waits bound what inheritance could shorten; they do not
  show that it would.

The mechanism was measured before (`docs/research/linux-rt-study.md`,
section 6):

- **One CPU.** A sender wakes a more urgent receiver while it holds the
  port's inner lock, so the receiver waits for it about once per message.
- **A CPU of its own does not protect.** A best-effort sender, preempted on
  its busy CPU while it held the receiver's port lock, held off a real-time
  node that had a CPU of its own for up to 27 ms.

The options:

1. **Inheritance at initialization.** Fast DDS takes these mutexes from its
   bundled Boost.Interprocess (`interprocess_mutex`), whose attributes
   (`mutexattr_wrapper` in `pthread_helpers.hpp`) set only
   `PTHREAD_PROCESS_SHARED` and, for a recursive mutex, the type. Neither
   Fast DDS nor Boost has a setting for the protocol. A preloaded
   `pthread_mutex_init` wrapper, the hook step 1 already has, can add
   `PTHREAD_PRIO_INHERIT` to a copy of the attributes whenever they are
   process-shared.
   - **Why it reaches every process.** glibc keeps the protocol in the
     mutex itself (`__kind`), so every process that maps the segment then
     locks it with priority inheritance, whether it loads the wrapper or
     not.
   - **No shadow.** Unlike section 2's shim, nothing is shadowed: there is
     no table, and no address can disagree between processes. Mutual
     exclusion is the kernel's.
   - **The catch.** The protocol is fixed by whichever process initializes
     a segment. Each participant creates its own port, so every process
     that receives must load the wrapper. Under play_launch that is
     possible for every node and container. A process started elsewhere
     (`ros2` commands, an rviz launched by hand) keeps plain mutexes on its
     own port.
   - **Coverage is countable.** Each wait can read the mutex's kind and
     count the waits on a mutex without inheritance.
   - **Cost.** Uncontended, a priority-inheriting mutex is one atomic
     operation, as now. Contended, it goes through the kernel's
     `rt_mutex`, a few microseconds more.
   - **Risks.**
     - A wrapper in every process.
     - A mutex whose owner died, with no robust attribute, still blocks
       until Fast DDS's own timeouts, exactly as today.
     - Mixing this with section 2's private shim is not needed.
   - **What it gives the analysis.** A real-time waiter is then blocked at
     most once per lower holder. That bound depends on the holders'
     critical sections, which step 1 measures and the analysis would state
     (section 4, `protocol: inherit`).
2. **No shared memory for real-time processes**
   (`FASTDDS_BUILTIN_TRANSPORTS=UDPv4` in every node's environment; data
   sharing is not used: none of the 196 is a `fast_datasharing` lock).
   - **What it removes.** All the shared locks, as measured.
   - **Cost, measured** with one sender and one receiver: about 5 us of
     latency for a 1 KB message, and about a fifth more latency and CPU
     time for a 1 MB one.
   - **Not measured:** several receivers of one large message, where shared
     memory helps most, and the cost on Autoware as a whole.
   - **Already in place.** It needs no code: `check` and `launch` already
     warn (`shm-priority-inversion`) and the guide already advises it.
3. **Placement.** #245's search keeps real-time nodes of different
   priorities that exchange messages off one CPU. That bounds the
   one-CPU case: the more urgent receiver no longer preempts its sender.
   It bounds nothing for a lower holder on a CPU with other work, which is
   the 27 ms case and the Autoware one: the holder is preempted by threads
   play_launch does not place. No placement of the real-time nodes alone
   gives a bound.
4. **The holder at each wait.** At a contended lock, the measuring library
   can read the owner's thread id from the mutex (`__data.__owner`, set by
   glibc for every kind; one read per wait, none for an uncontended lock),
   and report each wait with its holder's process, thread, policy and
   priority.
   - **What it adds.** It turns step 1's co-use into contention seen:
     whether real-time threads wait for lower ones, and for how long.
   - **A caveat.** The owner can change between the read and the wakeup; it
     is the holder that made the thread wait.
   - **Needed for any go/no-go**, and for option 1's acceptance (after it,
     a real-time wait on a lower holder should be bounded by that holder's
     hold).

**Recommendation: 4, then 1 as an opt-in, with 2 kept as the default
advice.**
- **4 first.** It is small (one read on the contended path, a field in the
  existing events), and it tells whether real-time threads wait for lower
  ones at all on a given system.
- **Then 1.** It is the only option that bounds the shared-memory wait
  while keeping shared memory. It is small next to section 2's shim (one
  wrapper, no shadow table, no self-test of layouts beyond reading the
  attributes), and its acceptance is measurable with 4.
- **2 stays the answer** for a system that can afford UDP, and costs
  nothing to keep.
- **3 is not a fix.** It is already in place for the one case it covers.

This is step 2 of the design study in #124. Step 1 measures how long the
middleware holds its locks (`interception.locks`, `locks.json`). Part A
checks those holds against a stated longest at run time
(`premises.json`: `middleware_locks`, PR #412). Neither changes the
verdict for a stock RMW. Every real-time response time still reads
`NOT BOUNDED`, because a mutex with no protocol lets a medium-priority
thread preempt the holder for as long as it likes, however short the
hold. This part proposes making the RMW's own mutexes inherit priority,
so that the wait is bounded, and states what the analysis may then charge.

## 1. What the libraries call (this host: Humble, glibc 2.35, x86_64)

From `nm -D --undefined-only`:

| Library | Mutexes | Other primitives |
|---|---|---|
| Fast DDS (`libfastrtps.so`) | `pthread_mutex_{init,lock,trylock,timedlock,clocklock,unlock,destroy}`, `mutexattr_settype` (recursive), `mutexattr_setpshared` (the shared-memory transport) | `pthread_cond_*` with `condattr_setpshared` and `condattr_setclock`, `cond_clockwait`; POSIX semaphores `sem_*`; libstdc++'s futex waits |
| Cyclone DDS (`libddsc.so`) | `pthread_mutex_{init,lock,trylock,unlock,destroy}`, no `mutexattr_*` at all | `pthread_rwlock_*`, `pthread_cond_{wait,timedwait}` |
| rmw layers | `pthread_mutex_{lock,unlock}` | |
| iceoryx | already `pthread_mutexattr_setprotocol` | |

Two facts shape the design:

- Most of Fast DDS's mutexes are `std::mutex` or `std::recursive_mutex`.
  They are initialized statically (`PTHREAD_MUTEX_INITIALIZER`), so they
  never pass through `pthread_mutex_init`. The lock calls are inlined from
  libstdc++'s headers into `libfastrtps.so`, so each one is an import of
  that library, and one `LD_PRELOAD` sees all of them. Condition waits
  (`std::condition_variable::wait`) are compiled into `libstdc++.so` and
  call `pthread_cond_wait` / `pthread_cond_clockwait` through the PLT.
  They can be interposed the same way.
- A mutex's protocol is fixed when it is initialized. Changing a live
  mutex's kind in place would race a thread already in the old kind's fast
  path, and depends on glibc internals. Both the study and this design
  rule that out.

## 2. The shim: a shadow mutex per original

The shim is a preload library of its own, preloaded only into the
processes `PLAY_LAUNCH_INTERCEPTION_JOBS` names (the real-time ones), as
`libplay_launch_locks.so` is today. It may be the same library under a
second mode, `interception.locks_protocol: inherit`.

**The mapping.**
- Each original mutex address that a real-time process locks gets one
  shadow, a `pthread_mutex_t` initialized with
  `PTHREAD_PRIO_INHERIT` and the original's type.
- `lock`, `trylock`, `timedlock`, `clocklock` and `unlock` on the original
  act on its shadow, and the original is never touched.
- `cond_wait`, `cond_timedwait` and `cond_clockwait` are called with the
  shadow in place of the original. glibc's condition variable (the 2.25
  rewrite) keeps no pointer to a mutex, so one condition variable may be
  waited on with the shadow.

**The table.**
- An open-addressed hash table in memory `mmap`ped at load, keyed by the
  original's address.
- The first lock inserts with a compare-and-swap. Two threads racing on
  a first lock both read the one winner's shadow.
- The table neither allocates nor takes a lock, so it is safe in a signal
  handler, and malloc's own locks (glibc's internal `lll_lock`, not
  `pthread_mutex_lock`) never recurse into it.
- When the table is full, the shim stops shadowing new mutexes and
  counts them as unconverted (section 5); it never fails a lock.

**Types.**
- Dynamically initialized: the type is taken from the attribute at
  `pthread_mutex_init`. The shim records it, and creates no shadow until
  the first lock.
- Statically initialized: the type is read from the original's
  `__data.__kind` before its first lock, which is its static initializer's
  value (`PTHREAD_RECURSIVE_MUTEX_INITIALIZER_NP` gives
  `PTHREAD_MUTEX_RECURSIVE_NP`). That field is part of glibc's public
  `pthread_mutex_t` layout, `bits/struct_mutex.h`, and fixed by its ABI.
  It is read once and never written. To confirm on aarch64 glibc 2.35 and
  2.39 before relying on it.
- Error-checking and adaptive types map to their own type with
  inheritance. glibc accepts every type with `PTHREAD_PRIO_INHERIT`.
- Each kind's semantics must carry over to the shadow: a recursive
  mutex's count, an error-checking mutex's results (`EDEADLK`, `EPERM`),
  `timedlock` and `clocklock` deadlines. A mutex whose kind or attributes
  cannot be carried over (a robust mutex, a priority ceiling already set,
  any kind the self-test did not pass) is left unshadowed and counted
  (section 5).

**The load-time self-test.**
- At load, the shim initializes one mutex of each kind it handles (normal,
  recursive, error-checking, adaptive), both statically and with
  `pthread_mutex_init`, reads each `__data.__kind`, and checks it against
  the value it expects for that kind. It then locks, relocks and unlocks
  each through a shadow, and checks the results each kind defines.
- Any mismatch disables the shim for the process: every mutex is used as
  the original, unshadowed, and the premise reads unknown, naming the
  check that failed. It never guesses a kind.
- The glibc version the self-test ran against
  (`gnu_get_libc_version()`) and its result go in the run record
  (`locks.json`).

**Process-shared mutexes are never shadowed.**
- A shadow is private to one process, so shadowing a shared mutex would
  break mutual exclusion between processes.
- The shim sees `mutexattr_setpshared` at init, and marks that address
  never to be shadowed.
- A bound then needs Fast DDS's shared-memory transport off
  (`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`), or no real-time thread taking
  those locks. `shm-priority-inversion` (#245) already reports the
  placement that makes them harmful.

**Destroy and reuse.**
- `pthread_mutex_destroy` destroys the shadow and frees its slot.
- `std::mutex` has a trivial destructor, so most originals are never
  destroyed. Their slots stay, bounded by the number of distinct
  addresses, which must be measured.
- A freed original is unlocked, so its shadow is unlocked too. When the
  address is reused, the shadow is correct, unless the new mutex has
  another type. The shim stores the type with the shadow, re-reads it
  when it finds the shadow unlocked, and rebuilds the shadow if it
  differs.

**fork.**
- A `pthread_atfork` child handler marks every shadow unlocked. This is
  what glibc does for its own state after `fork`, and only the forking
  thread survives in the child.
- Only `play_launch_container`'s isolated manager forks among our
  real-time processes, and its child execs at once.

**Read-write locks, semaphores and futex waits.**
- They have no protocol on Linux, so the shim leaves them alone, and
  counts each use from a real-time thread (section 5).
- Cyclone DDS uses read-write locks, so under Cyclone a bound stays NOT
  BOUNDED.
- Mapping each read-write lock to an inheriting mutex is possible, but
  it gives up concurrent readers, which is a behaviour change to measure
  first. Not proposed here.

## 3. Failing safe

The shim may cost a process its inheritance, never its mutual exclusion or
its progress:

- **A shadow that cannot be created** (the table is full, `pthread_mutex_init`
  fails, the kind cannot be carried over) leaves the original mutex in use
  for every operation on it, from then on and on every thread, and counts
  it. The choice is made once per original address, under the table's
  compare-and-swap, so two threads cannot use different mutexes for one
  original.
- **A mutex locked before the shim was enabled** (in another library's
  constructor, say) is unlocked through the original: each thread keeps
  which of the two it locked, as the measurement's stack does, and an
  original with a holder is not given a shadow until it is free.
- **The self-test failing** disables the shim for the whole process at
  load, before any lock is shadowed.
- **No lock of the shim's own** is taken on any path, so it adds no
  deadlock. It allocates nothing after load, so it cannot fail for memory
  partway through.
- Every fall-back is a premise failure or unknown (section 5), never a
  silent loss of the bound's premise.

## 4. What the analysis may charge

Under priority inheritance a job is blocked at most once per lower-priority
thread that shares a lock with it, and at most once per lock (Sha,
Rajkumar, Lehoczky 1990). So, for a thread at priority `p`:

```
B(p) = min( sum over threads l below p that share a lock with a thread at p or above,
              of the longest hold by l of such a lock,
            sum over locks k that a thread at p or above and a thread below p both take,
              of the longest hold of k by a thread below p )
```

**What it needs that we do not have yet.** (The facts' form, and whether
ros-contract's `answer_sound` covers this, are asked in ros-contract#156. A
new ros-contract tag is that project's to cut: it is a dependency of this
design, not a step in it.)
- **Which threads take which locks, and the longest hold of each lock
  per thread.** The measurement wrappers can record this. Today they
  keep a maximum per lock only. The run writes the relation to
  `locks.json`, and the platform file states it under `measured:` as a
  new term, `middleware_locks: { protocol: inherit, users: … }`. That
  needs an ros-contract change and a new tag, which needs approval.
- **An engine change in `ros-launch-rt-engine`.** `Blocking` is charged
  once, the same for every thread on a CPU (`known_blocking`). `B(p)`
  depends on the priority. `Blocking` gains an `above: Option<i32>`, as
  `Load` has, or a per-thread value. `blocking()` then sums only the terms
  that reach the thread's level. The busy-window arithmetic is unchanged.
- **Suspension inside a hold.** Holds that suspend inside (a nested
  contended lock, I/O, a page fault on memory that is not locked) break
  the bound's premise. Part A counts holds whose wall time exceeds their
  CPU time with `interception.locks: cpu`. A second premise,
  `middleware_locks_suspend`, fails on any such hold in a real-time
  process.

**Verdict.**
- The row is R10b in the study's split: bounded, not proved.
- ros-contract's `answer_sound` has no blocking term for inheritance.
  Whether it should define one is the open question for nros 241, since
  nano-ros has the same question about RTOS mutexes.
- A ceiling (R10a) stays step 3. It costs two `sched_setscheduler`
  calls per lock and unlock pair, which needs part B's lock rates before
  anyone judges it. (2026-12-30: ros-contract's checker takes a ceiling's
  facts already, so a lock STATED under one, with `nested: false`, is in the
  certificate and the bound is proved under that assumption. Realizing the
  ceiling is #628. Most locks need none: play_launch puts every thread of a
  real-time process on one level, and a plain lock all of whose takers are
  on one level is proved as it is, listed with `protocol: plain`.)

## 5. Premises a run checks

1. Every RMW mutex a real-time thread locked was shadowed. The shim
   counts per process, per kind: process-shared mutexes, read-write
   locks, semaphore waits, futex waits, and table-full refusals. Any of
   these used from a real-time thread fails `middleware_locks_protocol`,
   with the call site.
2. No hold suspended (above).
3. No hold past the stated longest: part A, per lock now.

## 6. Cost (estimates, to measure)

- An uncontended lock with inheritance is a user-space compare-and-swap,
  like a plain mutex. The kernel enters only on contention
  (`FUTEX_LOCK_PI`).
- The shim adds one hash lookup per operation, about 10–30 ns.
- A contended inheriting lock costs more than a plain one, because the
  kernel boosts the holder. That cost is the protocol's purpose.
- `timedlock` and `clocklock` with `CLOCK_MONOTONIC` on an inheriting
  mutex need `FUTEX_LOCK_PI2`, which is kernel 5.14 or later. glibc 2.35
  uses it when present. The Orin's 5.15 should have it: to confirm.

## 7. Validation before it can be on by default

**Correctness.**
- `just test-all` with the shim in every real-time process of the
  `sched_apply` and `rt_workspace` tests.
- A stress test: many threads, recursive and timed locks, condition
  waits, and a fork, run against a shadowed and an unshadowed build. Both
  must finish with the same counts and no deadlock.

**Effect, on the PREEMPT_RT laptop (rt_av_demo).**
- A contention probe: a low-priority thread holds a Fast DDS mutex while
  a medium-priority thread spins and a high-priority thread waits on the
  mutex.
- Without the shim, the high thread's wait grows with the spin. With it,
  the wait is bounded by the hold.
- This is the measurement that justifies the protocol at all.

**Both DDSes.** Under Cyclone the result stays NOT BOUNDED, naming its
read-write locks.

## 8. Order of work

1. **Measurement first:** which threads take which locks, at which
   priorities, with the longest hold per lock and thread (`locks.json`).
   It is useful without the shim, and it tells, on real Autoware nodes,
   whether the shim is worth its risk.
2. **The engine:** the per-priority `Blocking` in `ros-launch-rt-engine`,
   with tests in the shared attack suite (`tests/attack.rs`: leaving the
   term out must be noticed). It waits on ros-contract#156's answer for
   where the term is defined.
3. **The shim:** off by default, behind an explicit option
   (`interception.locks_protocol: inherit`), with the self-test, the
   fail-safe paths, the premise counters and the stress test. Its
   acceptance test is the contention probe on the PREEMPT_RT laptop
   (section 7).

Read-write locks are not mapped to mutexes: that serializes readers and
changes behaviour. A real-time thread's read-write lock, semaphore or
futex wait is counted as a premise failure.

## 9. Risks

- **glibc internals:** reading `__data.__kind` is the one read of
  `pthread_mutex_t`'s layout, done before first use. A glibc that changes
  the layout fails the load-time self-test (section 2), and the shim
  disables itself for the process.
- **Code that inspects a mutex** (`pthread_mutex_consistent`,
  `pthread_mutex_getprioceiling`, or reading `std::mutex::native_handle()`)
  would see the original, never the shadow. Neither DDS imports these.
- **Locks taken without the PLT:** static linking, or a library's
  hand-written spinlock. These are invisible to the shim, and also to the
  measurement, so the premise cannot see them either. This has to be
  checked per library, with `nm` as above.
- **Deadlocks the shim could introduce:** none by construction, since
  the shim takes no lock of its own. A table-full refusal falls back to
  the original mutex, which is no worse than today.

This design was written with Claude Code (AI), for play 118.
