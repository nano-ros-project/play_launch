//! Loads `watch.bpf.c`, gives up the capabilities, and reads the totals.

use crate::protocol::{
    CpuUsage, Cut, IrqCpu, IrqSource, Jobs, Lag, LagThread, Sleep, ThreadJobs, ThreadUsage, Waker,
};
use aya::{
    Btf, Ebpf, include_bytes_aligned,
    maps::Map,
    programs::{BtfTracePoint, KProbe},
};
use std::{
    collections::BTreeSet,
    mem::size_of,
    os::fd::{AsFd, AsRawFd},
    sync::atomic::{AtomicU64, Ordering::Relaxed},
};

const SLOTS: usize = 64;
/// `max_entries` of the two maps.
const CPUS: usize = 1024;
const PLANNED_WORDS: usize = 1 << 16;
/// A real-time priority is below this inside the kernel.
const FIRST_ORDINARY_PRIO: i32 = 100;
/// The inode of the first pid namespace (`PROC_PID_INIT_INO`).
const INIT_PID_NS: &str = "pid:[4026531836]";

/// `struct slot` in watch.bpf.c.
#[repr(C)]
#[derive(Clone, Copy)]
struct Slot {
    tid: u32,
    tgid: u32,
    prio: i32,
    runs: u32,
    ns: u64,
    max_ns: u64,
    last: u64,
}

/// `struct cpu` in watch.bpf.c.
#[repr(C)]
#[derive(Clone, Copy)]
struct Cpu {
    watched: u32,
    tid: u32,
    tgid: u32,
    prio: i32,
    since: u64,
    ordinary_ns: u64,
    lost_ns: u64,
    lost_max_ns: u64,
    displaced_since: u64,
    displaced_ns: u64,
    displaced: u64,
    slots: [Slot; SLOTS],
}

/// `SLEEPS` in watch.bpf.c.
const SLEEPS: usize = 256;

/// `struct sleep` in watch.bpf.c.
#[repr(C)]
#[derive(Clone, Copy)]
struct SleepRecord {
    tid: u32,
    why: u32,
    ns: u64,
}

/// `struct sleeps` in watch.bpf.c.
#[repr(C)]
#[derive(Clone, Copy)]
struct Sleeps {
    head: u64,
    ring: [SleepRecord; SLEEPS],
}

// watch.bpf.c asserts the same numbers.
const _: () = assert!(size_of::<Slot>() == 40 && size_of::<Cpu>() == 72 + 40 * SLOTS);
const _: () = assert!(size_of::<Sleeps>() == 8 + 16 * SLEEPS);

/// `CALL_SLOTS` in watch.bpf.c, and its candidates' names in the order of
/// `candidate()` there, whose numbers are the target's (x86_64 or aarch64,
/// picked by build.rs; `syscall_table_tests` pins each).
const CALL_SLOTS: usize = 4096;
const CANDIDATES: [&str; 12] = [
    "recvmsg",
    "recvfrom",
    "recvmmsg",
    "epoll_wait",
    "epoll_pwait",
    "poll",
    "ppoll",
    "select",
    "pselect6",
    "clock_nanosleep",
    "nanosleep",
    "futex_wait",
];

/// `struct cut` in watch.bpf.c.
#[repr(C)]
#[derive(Clone, Copy)]
struct CutRecord {
    entered: u64,
    blocked_ns: u64,
    jobs: u64,
    cost_sum: u64,
    cost_max: u64,
    calls_max: u64,
    gap_max: u64,
    gap_min: u64,
    ret_at: u64,
    ret_cpu: u64,
    ret_calls: u64,
    received: u64,
    ret_positive: u64,
    ret_zero: u64,
    ret_timed_out: u64,
    ret_error: u64,
}

/// `struct call` in watch.bpf.c.
#[repr(C)]
#[derive(Clone, Copy)]
struct CallRecord {
    tid: u32,
    tgid: u32,
    nr: u32,
    cand: u32,
    enter: u64,
    calls: u64,
    other: u64,
    cpu_ns: u64,
    on_since: u64,
    fd: i32,
    fd_pad: u32,
    fds: [u32; 4],
    fd_received: [u64; 4],
    fd_overflow: u64,
    cut: [CutRecord; 12],
    woken_by: u32,
    woken_by_tgid: u32,
    waker_tid: [u32; WAKERS],
    waker_tgid: [u32; WAKERS],
    waker_count: [u64; WAKERS],
    waker_overflow: u64,
    waker_unknown: u64,
}

/// `WAKERS` in watch.bpf.c: the futex wakers named per thread (#684).
const WAKERS: usize = 8;

const _: () = assert!(
    size_of::<CutRecord>() == 128
        && size_of::<CallRecord>() == 120 + 128 * 12 + 8 + 16 * WAKERS + 16
);

const LAG_WAITING: usize = 16;
const LAG_THREADS: usize = 128;
const LAG_CPUS: usize = 64;
const IRQS: usize = 1024;
const SOFTIRQS: usize = 16;
const IRQ_BIN_NS: u64 = 10_000_000;
/// What a CPU running nothing is to the comparison (watch.bpf.c's
/// `LAG_IDLE_PRIO`): less urgent than any priority.
const LAG_IDLE_PRIO: i32 = 1000;
// Less urgent than any priority a thread can have (139, the weakest nice).
const _: () = assert!(LAG_IDLE_PRIO > 139);

#[repr(C)]
#[derive(Clone, Copy)]
struct Waiting {
    tid: u32,
    tgid: u32,
    prio: i32,
    pad: u32,
    mask: u64,
    ready_at: u64,
    starved_since: u64,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct LagThreadRecord {
    tid: u32,
    tgid: u32,
    mask: u64,
    mask_changes: u64,
    waits: u64,
    starved: u64,
    max_ns: u64,
    sum_ns: u64,
    overflows: u64,
    starved_at_wake: u64,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct IrqSrc {
    count: u64,
    max_ns: u64,
    sum_ns: u64,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct IrqCpuRecord {
    hard_since: u64,
    soft_since: u64,
    hard_irq: u32,
    soft_vec: u32,
    thread_since: u64,
    thread_kind: u32,
    thread_irq: u32,
    bin: u64,
    bin_ns: u64,
    prev_ns: u64,
    busiest_bin_ns: u64,
    busiest_pair_ns: u64,
    total_ns: u64,
}

#[repr(C)]
struct LagRecord {
    on: u32,
    pad: u32,
    cluster_mask: u64,
    overflows: u64,
    thread_overflows: u64,
    high_cpu: u64,
    cpu_prio: [i32; LAG_CPUS],
    waiting: [Waiting; LAG_WAITING],
    threads: [LagThreadRecord; LAG_THREADS],
    irq_cpu: [IrqCpuRecord; LAG_CPUS],
    hard: [IrqSrc; IRQS],
    threaded: [IrqSrc; IRQS],
    soft: [IrqSrc; SOFTIRQS],
    deferred: [IrqSrc; 2],
}

// watch.bpf.c asserts the same numbers.
const _: () = assert!(
    size_of::<Waiting>() == 40
        && size_of::<LagThreadRecord>() == 72
        && size_of::<IrqSrc>() == 24
        && size_of::<IrqCpuRecord>() == 88
        && size_of::<LagRecord>()
            == 40
                + 4 * LAG_CPUS
                + 40 * LAG_WAITING
                + 72 * LAG_THREADS
                + 88 * LAG_CPUS
                + 24 * (2 * IRQS + SOFTIRQS + 2)
);

/// The programs of a dispatch-lag measurement (#653), each with its
/// tracepoint.
const LAG_PROGRAMS: [(&str, &str); 7] = [
    ("lag_wakeup", "sched_wakeup"),
    ("lag_wakeup_new", "sched_wakeup_new"),
    ("lag_switch", "sched_switch"),
    ("lag_irq_entry", "irq_handler_entry"),
    ("lag_irq_exit", "irq_handler_exit"),
    ("lag_softirq_entry", "softirq_entry"),
    ("lag_softirq_exit", "softirq_exit"),
];

pub struct Watch {
    cpus: Vec<u32>,
    table: *const Cpu,
    planned: &'static [AtomicU64],
    now_planned: BTreeSet<u32>,
    sleeps: *const Sleeps,
    /// Per watched CPU, the sleeps taken so far; and when the last reading
    /// was.
    taken: Vec<u64>,
    last_read: u64,
    /// The threads' system calls, where a measurement run asked (#628).
    calls: Option<(*const CallRecord, *const AtomicU64)>,
    /// Where the futex wakers come from (#684): the kernel function the
    /// probe attached to, or `sched_waking` where none could be.
    waker_source: String,
    /// The dispatch lag and interrupt time, where a measurement run asked
    /// (#653).
    lag: Option<*const LagRecord>,
    /// Holds the program attached.
    _bpf: Ebpf,
}

impl Watch {
    /// `syscalls`: attach the system-call programs, leaving out the process
    /// it names (0 for none).
    /// `dispatch`: attach the dispatch-lag programs, counting interrupt time
    /// on these CPUs.
    pub fn start(
        cpus: &[u32],
        syscalls: Option<u32>,
        dispatch: Option<&[u32]>,
    ) -> Result<Self, String> {
        if let Some(cpu) = cpus.iter().find(|&&c| c as usize >= CPUS) {
            return Err(format!("CPU {cpu} is out of range"));
        }
        // The program sees the ids of the first namespace; in another one the
        // caller's ids name other processes.
        match std::fs::read_link("/proc/self/ns/pid") {
            Ok(ns) if ns.as_os_str() == INIT_PID_NS => {}
            _ => return Err("it runs in a container with its own process ids".into()),
        }
        let text = |what: &str, e: &dyn std::fmt::Display| format!("{what}: {e}");
        let btf = Btf::from_sys_fs().map_err(|e| {
            text(
                "this kernel has no type information (/sys/kernel/btf/vmlinux)",
                &e,
            )
        })?;
        let mut bpf = Ebpf::load(include_bytes_aligned!(concat!(
            env!("OUT_DIR"),
            "/watch.bpf.o"
        )))
        .map_err(|e| {
            text(
                "cannot load (are cap_bpf and cap_perfmon set?)",
                &with_causes(&e),
            )
        })?;
        let table = map(&mut bpf, "cpus", CPUS * size_of::<Cpu>())? as *mut Cpu;
        let planned = map(&mut bpf, "planned", PLANNED_WORDS * 8)? as *const AtomicU64;
        let sleeps = map(&mut bpf, "sleeps", CPUS * size_of::<Sleeps>())? as *const Sleeps;
        for &cpu in cpus {
            // SAFETY: `cpu` is within the map, and nothing is attached yet.
            unsafe { (&raw mut (*table.add(cpu as usize)).watched).write_volatile(1) };
        }
        let program: &mut BtfTracePoint = bpf
            .program_mut("watch")
            .ok_or("the program is missing from this build")?
            .try_into()
            .map_err(|e| text("wrong program type", &e))?;
        program
            .load("sched_switch", &btf)
            .map_err(|e| text("the kernel refused the program", &with_causes(&e)))?;
        program
            .attach()
            .map_err(|e| text("cannot attach", &with_causes(&e)))?;
        let mut waker_source = String::new();
        let calls = if let Some(skip) = syscalls {
            let records =
                map(&mut bpf, "calls", CALL_SLOTS * size_of::<CallRecord>())? as *const CallRecord;
            let measuring = map(&mut bpf, "measuring", 3 * 8)? as *const AtomicU64;
            // SAFETY: within the mapping, before anything is attached.
            unsafe { (*measuring.add(2)).store(u64::from(skip), Relaxed) };
            for (name, event) in [("jobs_enter", "sys_enter"), ("jobs_exit", "sys_exit")] {
                let p: &mut BtfTracePoint = bpf
                    .program_mut(name)
                    .ok_or("the system-call program is missing from this build")?
                    .try_into()
                    .map_err(|e| text("wrong program type", &e))?;
                p.load(event, &btf)
                    .map_err(|e| text("the kernel refused the program", &with_causes(&e)))?;
                p.attach()
                    .map_err(|e| text("cannot attach", &with_causes(&e)))?;
            }
            waker_source = attach_waker_program(&mut bpf, &btf)?;
            // The switch program keeps the threads' CPU time from now on.
            for cpu in 0..CPUS {
                // SAFETY: within the map; the program reads the field only.
                unsafe {
                    let w = &raw mut (*table.add(cpu)).watched;
                    w.write_volatile(w.read_volatile() | 2);
                }
            }
            Some((records, measuring))
        } else {
            None
        };
        let lag = match dispatch {
            Some(cluster) => {
                let record = map(&mut bpf, "lags", size_of::<LagRecord>())? as *mut LagRecord;
                let mask = cluster
                    .iter()
                    .filter(|&&c| (c as usize) < LAG_CPUS)
                    .fold(0u64, |m, &c| m | 1 << c);
                // SAFETY: within the mapping, before anything is attached.
                unsafe { init_lag(record, mask) };
                for (name, event) in LAG_PROGRAMS {
                    let p: &mut BtfTracePoint = bpf
                        .program_mut(name)
                        .ok_or("a dispatch-lag program is missing from this build")?
                        .try_into()
                        .map_err(|e| text("wrong program type", &e))?;
                    p.load(event, &btf)
                        .map_err(|e| text("the kernel refused the program", &with_causes(&e)))?;
                    p.attach()
                        .map_err(|e| text("cannot attach", &with_causes(&e)))?;
                }
                // Every program is attached: from now on they count.
                // SAFETY: within the mapping; the programs only read `on`.
                unsafe { (&raw mut (*record).on).write_volatile(1) };
                Some(record as *const LagRecord)
            }
            None => None,
        };
        drop_capabilities()?;
        let started = now();
        Ok(Self {
            sleeps,
            taken: vec![0; cpus.len()],
            last_read: started,
            cpus: cpus.to_vec(),
            table,
            // SAFETY: the mapping lives until the process ends.
            planned: unsafe { std::slice::from_raw_parts(planned, PLANNED_WORDS) },
            now_planned: BTreeSet::new(),
            calls,
            waker_source,
            lag,
            _bpf: bpf,
        })
    }

    pub fn set_planned(&mut self, processes: &[u32]) {
        let next: BTreeSet<u32> = processes
            .iter()
            .copied()
            .filter(|&p| (p as usize) < PLANNED_WORDS * 64)
            .collect();
        for &p in next.difference(&self.now_planned) {
            self.planned[p as usize / 64].fetch_or(1 << (p % 64), Relaxed);
        }
        for &p in self.now_planned.difference(&next) {
            self.planned[p as usize / 64].fetch_and(!(1 << (p % 64)), Relaxed);
        }
        self.now_planned = next;
    }

    /// The threads' system calls and jobs, where `start` asked for them.
    pub fn read_jobs(&self) -> Option<Jobs> {
        let (records, measuring) = self.calls?;
        let mut threads = Vec::new();
        for k in 0..CALL_SLOTS {
            // SAFETY: within the map; the programs write plain integers, and
            // a torn copy is corrected by the next reading.
            let c = unsafe { records.add(k).read_volatile() };
            if c.tid == 0 || !self.now_planned.contains(&c.tgid) {
                continue;
            }
            threads.push(ThreadJobs {
                tid: c.tid,
                process: c.tgid,
                calls: c.calls,
                other_calls: c.other,
                cpu_ns: c.cpu_ns,
                received_on: c
                    .fds
                    .iter()
                    .zip(c.fd_received)
                    .filter(|(fd, _)| **fd != 0)
                    .map(|(fd, n)| (fd - 1, n))
                    .collect(),
                received_elsewhere: c.fd_overflow,
                wakers: (0..WAKERS)
                    .filter(|&i| c.waker_tid[i] != 0)
                    .map(|i| Waker {
                        tid: c.waker_tid[i],
                        process: c.waker_tgid[i],
                        wakes: c.waker_count[i],
                    })
                    .collect(),
                wakers_elsewhere: c.waker_overflow,
                woken_unseen: c.waker_unknown,
                cuts: c
                    .cut
                    .iter()
                    .zip(CANDIDATES)
                    .filter(|(u, _)| u.entered > 0)
                    .map(|(u, name)| Cut {
                        call: name.to_string(),
                        entered: u.entered,
                        blocked_ns: u.blocked_ns,
                        jobs: u.jobs,
                        cost_sum_ns: u.cost_sum,
                        cost_max_ns: u.cost_max,
                        calls_per_job_max: u.calls_max,
                        gap_max_ns: u.gap_max,
                        gap_min_ns: u.gap_min,
                        received: u.received,
                        returned_positive: u.ret_positive,
                        returned_zero: u.ret_zero,
                        timed_out: u.ret_timed_out,
                        failed: u.ret_error,
                    })
                    .collect(),
            });
        }
        threads.sort_by_key(|t| (t.process, t.tid));
        // SAFETY: as above.
        let clashes = unsafe { (*measuring.add(1)).load(Relaxed) };
        Some(Jobs {
            threads,
            clashes,
            waker_source: self.waker_source.clone(),
        })
    }

    /// The dispatch lag and interrupt time, where `start` asked for them.
    pub fn read_lag(&self) -> Option<Lag> {
        let record = self.lag?;
        // SAFETY: within the map, for reads only; the programs write plain
        // integers, and a torn copy is corrected by the next reading.
        let field = |f: *const u64| unsafe { f.read_volatile() };
        let mut threads = Vec::new();
        for k in 0..LAG_THREADS {
            // SAFETY: as above.
            let t = unsafe { (&raw const (*record).threads[k]).read_volatile() };
            if t.tid == 0 || !self.now_planned.contains(&t.tgid) {
                continue;
            }
            threads.push(LagThread {
                tid: t.tid,
                process: t.tgid,
                cpus: (0..LAG_CPUS as u32)
                    .filter(|c| (t.mask >> c) & 1 == 1)
                    .collect(),
                affinity_changes: t.mask_changes,
                waits: t.waits,
                starved: t.starved,
                starved_at_wake: t.starved_at_wake,
                max_ns: t.max_ns,
                sum_ns: t.sum_ns,
                overflows: t.overflows,
            });
        }
        threads.sort_by_key(|t| (t.process, t.tid));
        let mut interrupts = Vec::new();
        let mut push = |kind: &str, number: Option<u32>, s: IrqSrc| {
            if s.count > 0 {
                interrupts.push(IrqSource {
                    kind: kind.into(),
                    number,
                    count: s.count,
                    max_ns: s.max_ns,
                    sum_ns: s.sum_ns,
                });
            }
        };
        // SAFETY: as above, for each array read whole.
        let (hard, threaded, soft, deferred) = unsafe {
            (
                (&raw const (*record).hard).read_volatile(),
                (&raw const (*record).threaded).read_volatile(),
                (&raw const (*record).soft).read_volatile(),
                (&raw const (*record).deferred).read_volatile(),
            )
        };
        for (n, s) in hard.into_iter().enumerate() {
            push("hard", Some(n as u32), s);
        }
        for (n, s) in threaded.into_iter().enumerate() {
            push("thread", Some(n as u32), s);
        }
        for (n, s) in soft.into_iter().enumerate() {
            push("soft", Some(n as u32), s);
        }
        push("ksoftirqd", None, deferred[0]);
        push("ktimers", None, deferred[1]);
        // SAFETY: as above.
        let mask = field(unsafe { &raw const (*record).cluster_mask });
        let cpus = (0..LAG_CPUS)
            .filter(|c| (mask >> c) & 1 == 1)
            .map(|c| {
                // SAFETY: as above.
                let r = unsafe { (&raw const (*record).irq_cpu[c]).read_volatile() };
                IrqCpu {
                    cpu: c as u32,
                    total_ns: r.total_ns,
                    busiest_bin_ns: r.busiest_bin_ns,
                    busiest_pair_ns: r.busiest_pair_ns,
                }
            })
            .collect();
        // SAFETY: as above.
        let (overflows, thread_overflows, high_cpu) = unsafe {
            (
                field(&raw const (*record).overflows),
                field(&raw const (*record).thread_overflows),
                field(&raw const (*record).high_cpu),
            )
        };
        Some(Lag {
            threads,
            overflows,
            thread_overflows,
            high_cpu,
            interrupts,
            cpus,
            bin_ns: IRQ_BIN_NS,
        })
    }

    pub fn read(&mut self) -> Vec<CpuUsage> {
        let since = self.last_read;
        let at = now();
        self.last_read = at;
        (0..self.cpus.len())
            .map(|i| {
                let c = self.cpus[i];
                let mut u = usage(c, &self.stable(c), at);
                (u.sleeps, u.sleeps_overwritten) = self.new_sleeps(i);
                (u.since_ns, u.read_ns) = (since, at);
                u
            })
            .collect()
    }

    /// The sleeps written on watched CPU `i` since the last call, and how
    /// many of them were written over first (#636).
    fn new_sleeps(&mut self, i: usize) -> (Vec<Sleep>, u64) {
        // SAFETY: the CPU was checked in `start`; the mapping lives as long
        // as `self`.
        let at = unsafe { self.sleeps.add(self.cpus[i] as usize) };
        let (out, overwritten, head) = unsafe { take_sleeps(at, self.taken[i]) };
        self.taken[i] = head;
        (out, overwritten)
    }

    /// A copy no switch fell into, so a run is not counted both as ended and
    /// as going on. After a few tries the copy is taken as it is: the next
    /// reading corrects it.
    fn stable(&self, cpu: u32) -> Cpu {
        // SAFETY: `cpu` was checked in `start`; the program writes plain
        // integers, so any copy is a valid value.
        unsafe {
            let at = self.table.add(cpu as usize);
            for _ in 0..16 {
                let copy = at.read_volatile();
                if (&raw const (*at).since).read_volatile() == copy.since {
                    return copy;
                }
            }
            at.read_volatile()
        }
    }
}

/// The records of `at` from the `from`th on, the number written over before
/// they were copied, and the count to start from next time. The program
/// writes record `head` and then advances `head`, so the slot of record
/// `head - SLEEPS` may be mid-write: a record is taken only if `head` was
/// still less than a whole ring past it once it was copied.
///
/// # Safety
/// `at` points to a `Sleeps` the program may be writing to.
unsafe fn take_sleeps(at: *const Sleeps, from: u64) -> (Vec<Sleep>, u64, u64) {
    // SAFETY: the caller's; every field is a plain integer.
    let head = unsafe { (&raw const (*at).head).read_volatile() };
    // Record `head` may be being written over the slot of `head - SLEEPS`.
    let first = from.max((head + 1).saturating_sub(SLEEPS as u64));
    let mut out: Vec<(u64, Sleep)> = (first..head)
        .map(|n| {
            // SAFETY: as above.
            let e = unsafe { (&raw const (*at).ring[n as usize % SLEEPS]).read_volatile() };
            (
                n,
                Sleep {
                    tid: e.tid,
                    why: e.why,
                    ns: e.ns,
                },
            )
        })
        .collect();
    // SAFETY: as above.
    let after = unsafe { (&raw const (*at).head).read_volatile() };
    out.retain(|(n, _)| n + SLEEPS as u64 > after);
    let overwritten = head.saturating_sub(from) - out.len() as u64;
    (out.into_iter().map(|(_, s)| s).collect(), overwritten, head)
}

/// `c` with the run that is still going on added: a thread that never leaves
/// the CPU makes no switch to be counted at.
fn usage(cpu: u32, c: &Cpu, now: u64) -> CpuUsage {
    let mut out = CpuUsage {
        cpu,
        ordinary_ns: c.ordinary_ns,
        displaced: c.displaced,
        displaced_ns: c.displaced_ns,
        unnamed_ns: c.lost_ns,
        unnamed_longest_ns: c.lost_max_ns,
        real_time: c
            .slots
            .iter()
            .filter(|s| s.tid != 0)
            .map(|s| ThreadUsage {
                tid: s.tid,
                process: s.tgid,
                kernel_priority: s.prio,
                runs: s.runs,
                ns: s.ns,
                longest_ns: s.max_ns,
            })
            .collect(),
        ..Default::default()
    };
    if c.displaced_since != 0 {
        out.displaced_ns += now.saturating_sub(c.displaced_since);
    }
    if c.tid == 0 || c.since == 0 {
        return out;
    }
    let run = now.saturating_sub(c.since);
    if c.prio >= FIRST_ORDINARY_PRIO {
        out.ordinary_ns += run;
        return out;
    }
    let at = out
        .real_time
        .iter()
        .position(|t| t.tid == c.tid && t.process == c.tgid)
        .unwrap_or_else(|| {
            out.real_time.push(ThreadUsage {
                tid: c.tid,
                process: c.tgid,
                kernel_priority: c.prio,
                ..Default::default()
            });
            out.real_time.len() - 1
        });
    let t = &mut out.real_time[at];
    t.runs += 1;
    t.ns += run;
    t.longest_ns = t.longest_ns.max(run);
    out
}

/// Set the clusters' CPUs, and make every CPU read as idle until its first
/// switch after the programs
/// attach (#691 review): the map starts zeroed, and a zero is the most
/// urgent priority, so a CPU idle at attach, which does not switch until
/// something lands on it, would never starve a thread waiting on its set,
/// and the lag would come out short. Read as idle it over-counts until that
/// switch, which is the safe side.
///
/// # Safety
/// `record` points to a `LagRecord` no program is attached to yet.
unsafe fn init_lag(record: *mut LagRecord, cluster_mask: u64) {
    // SAFETY: within the record, as the caller promises.
    unsafe { (&raw mut (*record).cluster_mask).write_volatile(cluster_mask) };
    for k in 0..LAG_CPUS {
        // SAFETY: within the record, as the caller promises.
        unsafe { (&raw mut (*record).cpu_prio[k]).write_volatile(LAG_IDLE_PRIO) };
    }
}

/// The kernel functions that take a futex waiter off its queue in the
/// waker's context (#684): `futex_wake_mark` from 5.16, `mark_wake_futex`
/// before, where it was not inlined.
const WAKE_MARK_FUNCTIONS: [&str; 2] = ["futex_wake_mark", "mark_wake_futex"];

/// Attach the program that names a futex wait's waker: a probe on the
/// function that unqueues the waiter where one attaches, else the
/// `sched_waking` program, which misses a waiter that noticed its wake
/// before it slept. The probe falls back both where the kernel refuses to
/// load it and where neither function attaches. Returns which.
fn attach_waker_program(bpf: &mut Ebpf, btf: &Btf) -> Result<String, String> {
    let text = |what: &str, e: &dyn std::fmt::Display| format!("{what}: {e}");
    let probe: &mut KProbe = bpf
        .program_mut("jobs_wake_mark")
        .ok_or("the futex-waker program is missing from this build")?
        .try_into()
        .map_err(|e| text("wrong program type", &e))?;
    let mut refused = Vec::new();
    // Loading relocates the kernel's private `struct futex_q`: a kernel
    // whose type information lacks it, or lays it out otherwise, refuses the
    // probe here, and that falls back like a failed attach rather than
    // taking the whole measurement down (#695 review).
    match probe.load() {
        Ok(()) => {
            for f in WAKE_MARK_FUNCTIONS {
                match probe.attach(f, 0) {
                    Ok(_) => return Ok(f.to_string()),
                    Err(e) => refused.push(format!("{f}: {}", with_causes(&e))),
                }
            }
        }
        Err(e) => refused.push(format!("the probe: {}", with_causes(&e))),
    }
    let p: &mut BtfTracePoint = bpf
        .program_mut("jobs_wakeup")
        .ok_or("the futex-waker program is missing from this build")?
        .try_into()
        .map_err(|e| text("wrong program type", &e))?;
    p.load("sched_waking", btf)
        .map_err(|e| text("the kernel refused the program", &with_causes(&e)))?;
    p.attach()
        .map_err(|e| text("cannot attach", &with_causes(&e)))?;
    eprintln!(
        "play_launch_bpf_helper: futex wakers from sched_waking ({})",
        refused.join("; ")
    );
    Ok("sched_waking".into())
}

/// Map the whole of an array map. Reading a mapping needs no capability, while
/// before Linux 6.4 every `bpf(2)` call does on a host that disables
/// unprivileged BPF.
fn map(bpf: &mut Ebpf, name: &str, bytes: usize) -> Result<*mut libc::c_void, String> {
    let Some(Map::Array(data)) = bpf.map_mut(name) else {
        return Err(format!("map `{name}` is missing from this build"));
    };
    // SAFETY: a new shared mapping of a map this process owns; the kernel
    // checks the length against the map.
    let at = unsafe {
        libc::mmap(
            std::ptr::null_mut(),
            bytes,
            libc::PROT_READ | libc::PROT_WRITE,
            libc::MAP_SHARED,
            data.fd().as_fd().as_raw_fd(),
            0,
        )
    };
    if at == libc::MAP_FAILED {
        return Err(format!(
            "cannot share map `{name}`: {}",
            std::io::Error::last_os_error()
        ));
    }
    Ok(at)
}

/// Give up every capability for good, and check that they are gone.
fn drop_capabilities() -> Result<(), String> {
    /// `_LINUX_CAPABILITY_VERSION_3`.
    #[repr(C)]
    struct Header {
        version: u32,
        pid: i32,
    }
    let mut header = Header {
        version: 0x2008_0522,
        pid: 0,
    };
    // Two of (effective, permitted, inheritable).
    let mut sets = [0u32; 6];
    // SAFETY: both structs have the layout capset(2) and capget(2) document.
    let ok = unsafe {
        libc::prctl(libc::PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0) == 0
            && libc::syscall(libc::SYS_capset, &mut header, sets.as_ptr()) == 0
            && libc::syscall(libc::SYS_capget, &mut header, sets.as_mut_ptr()) == 0
    };
    if ok && sets == [0; 6] {
        Ok(())
    } else {
        Err("could not give up its capabilities".into())
    }
}

/// `CLOCK_MONOTONIC`, which is what `bpf_ktime_get_ns` reads.
fn now() -> u64 {
    let mut t = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: fills the struct it is given.
    unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut t) };
    t.tv_sec as u64 * 1_000_000_000 + t.tv_nsec as u64
}

/// The error and what caused it, on one line and without a verifier log.
fn with_causes(e: &dyn std::error::Error) -> String {
    let mut text = String::new();
    let mut at = Some(e);
    while let Some(e) = at {
        let line = e.to_string();
        if !text.is_empty() {
            text.push_str(": ");
        }
        text.push_str(line.lines().next().unwrap_or(""));
        at = e.source();
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cpu() -> Cpu {
        // SAFETY: all fields are integers.
        unsafe { std::mem::zeroed() }
    }

    /// #636: every record written since the last reading is taken, and the
    /// ones the ring had already written over are counted, never dropped in
    /// silence.
    #[test]
    fn sleeps_are_taken_once_and_an_overwrite_is_counted() {
        // SAFETY: all fields are integers.
        let mut r: Box<Sleeps> = Box::new(unsafe { std::mem::zeroed() });
        let write = |r: &mut Sleeps, n: u64| {
            r.ring[n as usize % SLEEPS] = SleepRecord {
                tid: n as u32,
                why: 3,
                ns: n,
            };
            r.head = n + 1;
        };
        for n in 0..10 {
            write(&mut r, n);
        }
        let (got, lost, next) = unsafe { take_sleeps(&*r, 0) };
        assert_eq!((got.len(), lost, next), (10, 0, 10));
        assert_eq!(got[9].tid, 9);
        let (got, lost, _) = unsafe { take_sleeps(&*r, next) };
        assert_eq!((got.len(), lost), (0, 0), "nothing new");
        for n in 10..(10 + SLEEPS as u64 + 40) {
            write(&mut r, n);
        }
        let (got, lost, next) = unsafe { take_sleeps(&*r, 10) };
        // The oldest slot may be being written: 255 taken, 41 counted.
        assert_eq!((got.len() as u64, lost), (SLEEPS as u64 - 1, 41));
        assert_eq!(got[0].tid, 51, "the oldest safely in the ring");
        assert_eq!(next, 10 + SLEEPS as u64 + 40);
    }

    #[test]
    fn a_thread_that_never_leaves_the_cpu_is_counted() {
        let mut c = cpu();
        (c.tid, c.tgid, c.prio, c.since) = (7, 7, 0, 1_000);
        let u = usage(3, &c, 5_000);
        assert_eq!(u.real_time.len(), 1);
        assert_eq!(
            (u.real_time[0].ns, u.real_time[0].longest_ns),
            (4_000, 4_000)
        );

        c.slots[7] = Slot {
            tid: 7,
            tgid: 7,
            prio: 0,
            runs: 2,
            ns: 100,
            max_ns: 90,
            last: 900,
        };
        let u = usage(3, &c, 5_000);
        assert_eq!((u.real_time.len(), u.real_time[0].ns), (1, 4_100));
        assert_eq!(u.real_time[0].runs, 3);

        c.prio = 120;
        let u = usage(3, &c, 5_000);
        assert_eq!((u.ordinary_ns, u.real_time[0].ns), (4_000, 100));
    }
}

#[cfg(test)]
mod syscall_table_tests {
    //! The system-call numbers in watch.bpf.c's `candidate()` are the
    //! architecture's: on another, 47 is not `recvmsg` (aarch64's is
    //! `fallocate`), and a measurement run would cut jobs at the wrong calls
    //! with nothing to say so.

    use super::CANDIDATES;

    const SOURCE: &str = include_str!("watch.bpf.c");

    /// `(number, candidate index + 1, name)` of one architecture's block.
    fn block(arch: &str) -> Vec<(u32, u32, String)> {
        let begin = format!("/* BEGIN {arch}");
        let start = SOURCE.find(&begin).unwrap_or_else(|| panic!("no {begin}"));
        let end = SOURCE[start..]
            .find(&format!("/* END {arch} */"))
            .unwrap_or_else(|| panic!("no END {arch}"));
        SOURCE[start..start + end]
            .lines()
            .filter_map(|l| {
                let l = l.trim().strip_prefix("case ")?;
                let (nr, rest) = l.split_once(':')?;
                let rest = rest.trim().strip_prefix("return ")?;
                let (ix, rest) = rest.split_once(';')?;
                let name = rest.trim().strip_prefix("/*")?.strip_suffix("*/")?.trim();
                Some((
                    nr.trim().parse().ok()?,
                    ix.trim().parse().ok()?,
                    name.to_string(),
                ))
            })
            .collect()
    }

    /// Each row names the candidate its index is, and no number or index
    /// appears twice.
    fn consistent(rows: &[(u32, u32, String)]) {
        for (nr, ix, name) in rows {
            let expected = CANDIDATES[(*ix - 1) as usize];
            let expected = expected
                .strip_suffix("_wait")
                .filter(|_| *ix == 12)
                .unwrap_or(expected);
            assert_eq!(
                name, expected,
                "case {nr} returns {ix}, which is {expected}"
            );
        }
        let mut nrs: Vec<_> = rows.iter().map(|r| r.0).collect();
        nrs.sort();
        nrs.dedup();
        assert_eq!(nrs.len(), rows.len(), "a number appears twice");
    }

    /// x86_64 (arch/x86/entry/syscalls/syscall_64.tbl).
    const X86_64: [(&str, u32); 12] = [
        ("recvmsg", 47),
        ("recvfrom", 45),
        ("recvmmsg", 299),
        ("epoll_wait", 232),
        ("epoll_pwait", 281),
        ("poll", 7),
        ("ppoll", 271),
        ("select", 23),
        ("pselect6", 270),
        ("clock_nanosleep", 230),
        ("nanosleep", 35),
        ("futex", 202),
    ];

    /// aarch64 (include/uapi/asm-generic/unistd.h): no epoll_wait, poll or
    /// select.
    const AARCH64: [(&str, u32); 9] = [
        ("recvmsg", 212),
        ("recvfrom", 207),
        ("recvmmsg", 243),
        ("epoll_pwait", 22),
        ("ppoll", 73),
        ("pselect6", 72),
        ("clock_nanosleep", 115),
        ("nanosleep", 101),
        ("futex", 98),
    ];

    fn matches(rows: &[(u32, u32, String)], table: &[(&str, u32)]) {
        let got: Vec<(String, u32)> = rows.iter().map(|r| (r.2.clone(), r.0)).collect();
        let want: Vec<(String, u32)> = table.iter().map(|(n, nr)| (n.to_string(), *nr)).collect();
        assert_eq!(got, want);
    }

    #[test]
    fn each_block_is_its_architectures_table() {
        let x86 = block("x86_64");
        let arm = block("aarch64");
        consistent(&x86);
        consistent(&arm);
        matches(&x86, &X86_64);
        matches(&arm, &AARCH64);
    }

    /// The block for the architecture this is built for agrees with the C
    /// library's own numbers, so the tables above are checked against
    /// something other than themselves on each target we build.
    #[test]
    fn the_targets_block_agrees_with_libc() {
        #[cfg(target_arch = "x86_64")]
        let (rows, libc_nrs) = (
            block("x86_64"),
            vec![
                libc::SYS_recvmsg,
                libc::SYS_recvfrom,
                libc::SYS_recvmmsg,
                libc::SYS_epoll_wait,
                libc::SYS_epoll_pwait,
                libc::SYS_poll,
                libc::SYS_ppoll,
                libc::SYS_select,
                libc::SYS_pselect6,
                libc::SYS_clock_nanosleep,
                libc::SYS_nanosleep,
                libc::SYS_futex,
            ],
        );
        #[cfg(target_arch = "aarch64")]
        let (rows, libc_nrs) = (
            block("aarch64"),
            vec![
                libc::SYS_recvmsg,
                libc::SYS_recvfrom,
                libc::SYS_recvmmsg,
                libc::SYS_epoll_pwait,
                libc::SYS_ppoll,
                libc::SYS_pselect6,
                libc::SYS_clock_nanosleep,
                libc::SYS_nanosleep,
                libc::SYS_futex,
            ],
        );
        let got: Vec<i64> = rows.iter().map(|r| i64::from(r.0)).collect();
        let want: Vec<i64> = libc_nrs;
        assert_eq!(got, want);
    }
}

#[cfg(test)]
mod lag_tests {
    use super::*;

    /// #691 review: on a zeroed map every CPU would read as running the most
    /// urgent priority until it switched, so a CPU idle at attach would hide
    /// a thread's lag. `start` sets the record up through `init_lag`, after
    /// which each reads as idle.
    #[test]
    fn every_cpu_reads_as_idle_before_its_first_switch() {
        let mut record: Box<std::mem::MaybeUninit<LagRecord>> = Box::new_zeroed();
        let at = record.as_mut_ptr();
        // SAFETY: a zeroed LagRecord is valid (integers only), and nothing
        // else sees it.
        unsafe {
            assert!(
                (*at).cpu_prio.iter().all(|&p| p == 0),
                "the map starts zeroed"
            );
            init_lag(at, 0b1100);
            assert_eq!((*at).cluster_mask, 0b1100);
            assert!(
                (*at).cpu_prio.iter().all(|&p| p == LAG_IDLE_PRIO),
                "every CPU reads as idle"
            );
        }
    }

    /// The idle priority here is the program's.
    #[test]
    fn the_idle_priority_is_the_programs() {
        let source = include_str!("watch.bpf.c");
        assert!(
            source.contains(&format!("#define LAG_IDLE_PRIO {LAG_IDLE_PRIO}\n")),
            "watch.bpf.c's LAG_IDLE_PRIO differs"
        );
    }
}
