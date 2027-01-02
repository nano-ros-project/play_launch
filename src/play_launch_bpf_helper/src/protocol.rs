//! What play_launch and `play_launch_bpf_helper` say to each other: one JSON
//! value per line, on the helper's stdin and stdout. play_launch compiles this
//! same file (`execution::cpu_watch`).

use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum Request {
    /// First, and once: watch these CPUs. Answered by `Ready`. `syscalls`:
    /// also attach the system-call programs that time the planned
    /// processes' middleware threads' jobs (#628); they run on every system
    /// call of the host, so only a measurement run asks for them.
    Start {
        cpus: Vec<u32>,
        #[serde(default)]
        syscalls: bool,
        /// A planned process whose threads the system-call programs leave
        /// out: play_launch's own, planned for its monitor thread, whose
        /// short-lived threads would take the places nodes need.
        #[serde(default)]
        syscalls_skip: u32,
        /// Also attach the programs that time the planned threads' dispatch
        /// lag on CPU sets of more than one CPU, and the interrupt time on
        /// these CPUs, the planned clusters' (#653). They run on every
        /// wakeup and switch of the host, so only a measurement run asks.
        #[serde(default)]
        dispatch: Option<Vec<u32>>,
    },
    /// These processes are in the plan, and no others. Answered by `Usage`.
    Read { planned: Vec<u32> },
    /// The system calls and jobs of the planned processes' threads, where
    /// `Start` asked for `syscalls` (#628). Answered by `Jobs`.
    ReadJobs,
    /// The dispatch lag and the clusters' interrupt time, where `Start`
    /// asked for `dispatch` (#653). Answered by `Lag`.
    ReadLag,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum Reply {
    Ready,
    Usage(Vec<CpuUsage>),
    Jobs(Jobs),
    Lag(Lag),
    Failed(String),
}

/// What a measurement run saw of the planned processes' threads (#628),
/// since it started. Every figure was taken with the system-call programs
/// attached, which slow each call they see.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Jobs {
    pub threads: Vec<ThreadJobs>,
    /// Events (system calls, switches) of threads that found no free
    /// place and were not measured: above 0, the list is not every thread.
    pub clashes: u64,
    /// Where `ThreadJobs::wakers` come from (#684): the kernel function that
    /// takes a waiter off its futex (`futex_wake_mark`, `mark_wake_futex`),
    /// or `sched_waking`, which misses a waiter that noticed its wake before
    /// it slept (those count as `woken_unseen`).
    #[serde(default)]
    pub waker_source: String,
}

/// One thread of a planned process.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct ThreadJobs {
    pub tid: u32,
    pub process: u32,
    /// System calls it entered, and of them those that are no candidate.
    pub calls: u64,
    pub other_calls: u64,
    /// Its CPU time while measured.
    pub cpu_ns: u64,
    /// The descriptors its receives returned messages on, and how many on
    /// each (at most four; the rest in `received_elsewhere`).
    #[serde(default)]
    pub received_on: Vec<(u32, u64)>,
    #[serde(default)]
    pub received_elsewhere: u64,
    /// Who woke its futex waits that returned 0 (#684): each waker thread
    /// and how many of its waits it woke, at most eight (the rest in
    /// `wakers_elsewhere`). A wait that timed out, or failed, had no waker
    /// and is not here.
    #[serde(default)]
    pub wakers: Vec<Waker>,
    #[serde(default)]
    pub wakers_elsewhere: u64,
    /// Returns of 0 for which no wakeup was seen (the wake came before the
    /// measurement attached, or none was traced).
    #[serde(default)]
    pub woken_unseen: u64,
    /// For each candidate call it made: the jobs that call would cut.
    pub cuts: Vec<Cut>,
}

/// One thread that woke another's futex waits (#684).
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Waker {
    pub tid: u32,
    /// Its process: another process can wake a shared futex.
    pub process: u32,
    /// The waits of the woken thread it ended.
    pub wakes: u64,
}

/// The jobs one candidate call cuts a thread's time into: each from a return
/// of the call to the next entry into it.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Cut {
    /// Its name (`recvmsg`, `clock_nanosleep`, ...).
    pub call: String,
    pub entered: u64,
    /// Time spent inside it.
    pub blocked_ns: u64,
    pub jobs: u64,
    pub cost_sum_ns: u64,
    pub cost_max_ns: u64,
    /// The most system calls one job made, the ending call included.
    pub calls_per_job_max: u64,
    /// The longest and shortest time between two of its returns.
    pub gap_max_ns: u64,
    pub gap_min_ns: u64,
    /// For `recvmsg`/`recvfrom`/`recvmmsg`: the messages its returns gave.
    pub received: u64,
    /// Its returns by value: above 0 (a receive's bytes, a poll's ready
    /// descriptors), 0 (a wait woken, a poll timed out), `-ETIMEDOUT` (a
    /// timed wait that timed out), and another error.
    #[serde(default)]
    pub returned_positive: u64,
    #[serde(default)]
    pub returned_zero: u64,
    #[serde(default)]
    pub timed_out: u64,
    #[serde(default)]
    pub failed: u64,
}

/// Totals since the watch started.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct CpuUsage {
    pub cpu: u32,
    /// Time of ordinary threads the plan does not have. They run only when no
    /// real-time thread is ready.
    pub ordinary_ns: u64,
    /// How often, and for how long, a planned real-time thread was ready and
    /// an ordinary thread or nothing ran instead.
    pub displaced: u64,
    pub displaced_ns: u64,
    /// Real-time time of threads there was no room to name, and the longest
    /// such run.
    pub unnamed_ns: u64,
    #[serde(default)]
    pub unnamed_longest_ns: u64,
    pub real_time: Vec<ThreadUsage>,
    /// The uncommon sleeps of planned threads since the last reading (#636):
    /// those in direct reclaim, on a written `mmap_lock`, or otherwise
    /// uninterruptible. An interruptible sleep is not listed.
    #[serde(default)]
    pub sleeps: Vec<Sleep>,
    /// Sleeps written over before this reading took them: above 0, an
    /// absent record in `[since_ns, read_ns]` proves nothing.
    #[serde(default)]
    pub sleeps_overwritten: u64,
    /// The window this reading's `sleeps` cover, `CLOCK_MONOTONIC`: from the
    /// last reading (or the start) to this one.
    #[serde(default)]
    pub since_ns: u64,
    #[serde(default)]
    pub read_ns: u64,
}

/// A planned thread gave up the CPU for an uncommon reason (#636).
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Sleep {
    pub tid: u32,
    /// 1 direct reclaim, 2 waiting for a written `mmap_lock`, 3 another
    /// uninterruptible sleep (`watch.bpf.c`).
    pub why: u32,
    /// When, `CLOCK_MONOTONIC`.
    pub ns: u64,
}

/// A real-time thread the plan does not have.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct ThreadUsage {
    pub tid: u32,
    pub process: u32,
    /// The kernel's internal priority: -1 deadline, 0 to 98 for real-time
    /// priority 99 to 1.
    pub kernel_priority: i32,
    pub runs: u32,
    pub ns: u64,
    pub longest_ns: u64,
}

/// What a measurement run saw of the dispatch lag of planned real-time
/// threads that may run on several CPUs, and of the interrupt time on the
/// planned clusters' CPUs (#653), since it started. A run can refute a
/// stated lag or interrupt source; it never confirms one.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Lag {
    pub threads: Vec<LagThread>,
    /// Waits that found the table of waiting threads full: each is counted
    /// against its thread too, whose figure is then incomplete.
    pub overflows: u64,
    /// Threads that found no place of their own: not in `threads` at all.
    pub thread_overflows: u64,
    /// Switches on a CPU numbered 64 or above, which is not watched.
    pub high_cpu: u64,
    /// Each interrupt source seen on a cluster CPU.
    pub interrupts: Vec<IrqSource>,
    /// Each cluster CPU's interrupt time.
    pub cpus: Vec<IrqCpu>,
    /// The bins the time is added in.
    pub bin_ns: u64,
}

/// One planned real-time thread whose affinity held more than one CPU.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct LagThread {
    pub tid: u32,
    pub process: u32,
    /// Its affinity at its last wakeup (CPUs 0 to 63), and how often it
    /// changed between wakeups.
    pub cpus: Vec<u32>,
    pub affinity_changes: u64,
    pub waits: u64,
    /// Waits in which a CPU of its set ran less urgent work or nothing, and
    /// the longest and total time from then until it ran.
    pub starved: u64,
    /// Of them, waits already starved at the wakeup itself; the rest were
    /// starved later, by a CPU of the set that freed and ran nothing or
    /// less urgent work first.
    #[serde(default)]
    pub starved_at_wake: u64,
    pub max_ns: u64,
    pub sum_ns: u64,
    /// Its waits that found the table full, and were not timed.
    pub overflows: u64,
}

/// One source of interrupt time on the clusters' CPUs.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct IrqSource {
    /// `hard` (a handler's primary part), `soft` (a softirq), `thread` (an
    /// irq/N thread, PREEMPT_RT's threaded handler), `ksoftirqd`, `ktimers`.
    pub kind: String,
    /// The irq (hard, thread) or softirq vector (soft).
    pub number: Option<u32>,
    pub count: u64,
    pub max_ns: u64,
    pub sum_ns: u64,
}

/// One cluster CPU's interrupt time, every kind together.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct IrqCpu {
    pub cpu: u32,
    pub total_ns: u64,
    /// The busiest bin, and the busiest two adjacent bins: any window one
    /// bin long lies in two adjacent bins, so this is never less than the
    /// busiest sliding window.
    pub busiest_bin_ns: u64,
    pub busiest_pair_ns: u64,
}
