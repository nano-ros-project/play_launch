//! How long the middleware holds its locks (play_launch #124, part (a)): the
//! Rust half of `locks.c`.
//!
//! `libplay_launch_locks.so` (`src/play_launch_locks`) wraps the pthread
//! mutex, read-write lock and condition-wait entry points and keeps, per
//! lock, the holds and the longest in wall and CPU time. play_launch preloads
//! it only into the processes `interception.locks` names, with
//! `PLAY_LAUNCH_INTERCEPTION_LOCKS` set; this crate interposes nothing. Here
//! the library is found by name in the process, switched on, and read: once a
//! second, and once more at exit, each lock held since the last reading
//! becomes one `LockHolds` event. One event per lock and second, never one
//! per hold, which would be the lock rate. An event's longest hold is the
//! longest of its second, with its call site, so play_launch can tell which
//! phase of the run it ended in (#174); a site's name is sent once.
//!
//! It measures and never changes a lock. What it reports is the largest
//! hold seen, never a bound.

use crate::event::{EventKind, InterceptionEvent, TOPIC_NAME_CHUNK_BYTES, monotonic_ns};
use parking_lot::Mutex;
use spsc_shm::Producer;
use std::{
    collections::{HashMap, HashSet},
    ffi::CStr,
    sync::{Arc, OnceLock},
};

const ENV: &str = "PLAY_LAUNCH_INTERCEPTION_LOCKS";

#[repr(C)]
#[derive(Default, Clone, Copy)]
struct Row {
    lock: u64,
    holds: u64,
    off_cpu: u64,
    max_wall: u64,
    max_cpu: u64,
    site: u32,
    lib: u8,
    kind: u8,
}

/// The library's entry points, found by name (`dlsym`): it is loaded only
/// where play_launch preloaded it.
#[derive(Clone, Copy)]
struct Library {
    enable: unsafe extern "C" fn(libc::c_int),
    row: unsafe extern "C" fn(usize, *mut Row) -> libc::c_int,
    site: unsafe extern "C" fn(u32) -> *const libc::c_void,
    lost: unsafe extern "C" fn() -> u64,
    /// Absent from a library older than the (lock, thread) table.
    user: Option<Users>,
    /// `sched_yield` calls made while holding a middleware lock (#124 B);
    /// absent from a library older than its wrapper.
    yields: Option<unsafe extern "C" fn() -> u64>,
    /// Nesting and condition waits per lock (#628); absent from an older
    /// library.
    nest: Option<unsafe extern "C" fn(usize, *mut NestRow) -> libc::c_int>,
    /// The threads named at their creation (#628).
    starts: Option<unsafe extern "C" fn(usize, *mut i32, *mut u32) -> libc::c_int>,
    /// The holds a holder blocked in, with their times (#636).
    blocked: Option<BlockedFn>,
}

type BlockedFn =
    unsafe extern "C" fn(u64, *mut u64, *mut u32, *mut i32, *mut u64, *mut u64) -> libc::c_int;

#[repr(C)]
#[derive(Default, Clone, Copy)]
struct NestRow {
    lock: u64,
    nested: u64,
    outer: u64,
    cond_inside: u64,
    off_blocked: u64,
    off_preempted: u64,
}

/// The (lock, thread) table's entry points (#124 B).
#[derive(Clone, Copy)]
struct Users {
    row: unsafe extern "C" fn(usize, *mut UserRow) -> libc::c_int,
    thread: unsafe extern "C" fn(u32, *mut i32, *mut libc::c_int) -> libc::c_int,
    lost: unsafe extern "C" fn() -> u64,
    generations: unsafe extern "C" fn() -> u64,
    /// Absent from a library older than the holder table.
    holders: Option<Holders>,
}

/// Who held a lock each wait was for (#124 B, option 4).
#[derive(Clone, Copy)]
struct Holders {
    row: unsafe extern "C" fn(usize, *mut HolderRow) -> libc::c_int,
    readable: unsafe extern "C" fn() -> libc::c_int,
}

#[repr(C)]
#[derive(Default, Clone, Copy)]
struct HolderRow {
    lock: u64,
    waits: u64,
    max_wait: u64,
    generation: u32,
    serial: u32,
    holder: i32,
}

#[repr(C)]
#[derive(Default, Clone, Copy)]
struct UserRow {
    lock: u64,
    holds: u64,
    max_wall: u64,
    waits: u64,
    max_wait: u64,
    generation: u32,
    serial: u32,
}

static LIBRARY: OnceLock<Library> = OnceLock::new();

fn find() -> Option<Library> {
    // SAFETY: looks up symbols by NUL-terminated name; each, when present,
    // is the C function of the stated type in `locks.c`.
    unsafe {
        let sym = |name: &[u8]| libc::dlsym(libc::RTLD_DEFAULT, name.as_ptr().cast());
        let (enable, row, site, lost) = (
            sym(b"pl_locks_enable\0"),
            sym(b"pl_locks_take\0"),
            sym(b"pl_locks_site\0"),
            sym(b"pl_locks_lost\0"),
        );
        if enable.is_null() || row.is_null() || site.is_null() || lost.is_null() {
            return None;
        }
        Some(Library {
            enable: std::mem::transmute::<*mut libc::c_void, unsafe extern "C" fn(libc::c_int)>(
                enable,
            ),
            row: std::mem::transmute::<
                *mut libc::c_void,
                unsafe extern "C" fn(usize, *mut Row) -> libc::c_int,
            >(row),
            site: std::mem::transmute::<
                *mut libc::c_void,
                unsafe extern "C" fn(u32) -> *const libc::c_void,
            >(site),
            lost: std::mem::transmute::<*mut libc::c_void, unsafe extern "C" fn() -> u64>(lost),
            nest: {
                let f = sym(b"pl_locks_nest_take\0");
                (!f.is_null()).then(|| {
                    std::mem::transmute::<
                        *mut libc::c_void,
                        unsafe extern "C" fn(usize, *mut NestRow) -> libc::c_int,
                    >(f)
                })
            },
            blocked: {
                let f = sym(b"pl_locks_blocked_take\0");
                (!f.is_null()).then(|| std::mem::transmute::<*mut libc::c_void, BlockedFn>(f))
            },
            starts: {
                let f = sym(b"pl_locks_start_take\0");
                (!f.is_null()).then(|| {
                    std::mem::transmute::<
                        *mut libc::c_void,
                        unsafe extern "C" fn(usize, *mut i32, *mut u32) -> libc::c_int,
                    >(f)
                })
            },
            yields: {
                let f = sym(b"pl_locks_yields_holding\0");
                (!f.is_null()).then(|| {
                    std::mem::transmute::<*mut libc::c_void, unsafe extern "C" fn() -> u64>(f)
                })
            },
            user: {
                let (row, thread, lost, generations) = (
                    sym(b"pl_locks_user_take\0"),
                    sym(b"pl_locks_thread\0"),
                    sym(b"pl_locks_users_lost\0"),
                    sym(b"pl_locks_generations\0"),
                );
                (!row.is_null() && !thread.is_null() && !lost.is_null() && !generations.is_null())
                    .then(|| Users {
                        row: std::mem::transmute::<
                            *mut libc::c_void,
                            unsafe extern "C" fn(usize, *mut UserRow) -> libc::c_int,
                        >(row),
                        thread: std::mem::transmute::<
                            *mut libc::c_void,
                            unsafe extern "C" fn(u32, *mut i32, *mut libc::c_int) -> libc::c_int,
                        >(thread),
                        lost: std::mem::transmute::<*mut libc::c_void, unsafe extern "C" fn() -> u64>(
                            lost,
                        ),
                        generations: std::mem::transmute::<
                            *mut libc::c_void,
                            unsafe extern "C" fn() -> u64,
                        >(generations),
                        holders: {
                            let (row, readable) = (
                                sym(b"pl_locks_holder_take\0"),
                                sym(b"pl_locks_owner_readable\0"),
                            );
                            (!row.is_null() && !readable.is_null()).then(|| Holders {
                                row: std::mem::transmute::<
                                    *mut libc::c_void,
                                    unsafe extern "C" fn(usize, *mut HolderRow) -> libc::c_int,
                                >(row),
                                readable: std::mem::transmute::<
                                    *mut libc::c_void,
                                    unsafe extern "C" fn() -> libc::c_int,
                                >(readable),
                            })
                        },
                    })
            },
        })
    }
}

type Sink = Arc<Mutex<Producer<InterceptionEvent>>>;

static SINK: OnceLock<Sink> = OnceLock::new();
static REPORTED: Mutex<Option<Reported>> = Mutex::new(None);

struct Reported {
    /// Holds already reported, and of them those off the CPU, per lock.
    holds: HashMap<u64, (u64, u64)>,
    /// Call sites whose name was sent.
    sites: HashSet<u32>,
    /// When the table was last read.
    at_ns: u64,
    /// Holds and waits already reported per (lock, generation, thread).
    user_holds: HashMap<(u64, u32, u32), (u64, u64)>,
    /// Threads (by serial) whose name was sent: their id, when they were last
    /// seen alive, and whether their end was sent.
    named: HashMap<u32, (i32, u64, bool)>,
    /// Each thread's policy as last read while it lived.
    sched: HashMap<u32, (u8, u8, i8)>,
    /// Locks (with their generation) whose mapping was looked up.
    mapped: HashSet<(u64, u32)>,
    /// `users_lost` and `generations` as last sent; `None` before the first.
    users_lost: Option<(u64, u64)>,
    /// Waits already reported per (lock, generation, waiter, holder).
    holder_waits: HashMap<(u64, u32, u32, i32), u64>,
    /// Nested takes and condition waits already reported per lock (#628).
    nest: HashMap<u64, [u64; 4]>,
    /// Threads named at creation already reported, by their place.
    starts: usize,
    /// Blocked holds already reported, by their place (#636).
    blocked: u64,
}

/// Called once, when the process's ring opens.
pub(crate) fn enable(sink: &Sink) {
    // `cpu`: the holder's CPU time too, at about 20 times the cost.
    let mode = match std::env::var(ENV).as_deref() {
        // 8: and why a hold was off the CPU (#628).
        Ok("cpu") => 1 | 4 | 8,
        Ok(_) => 1,
        Err(_) => return,
    };
    let Some(library) = find() else {
        eprintln!(
            "play_launch_interception: {ENV} is set but libplay_launch_locks.so is not loaded; \
             no lock holds are measured"
        );
        return;
    };
    if SINK.set(sink.clone()).is_err() || LIBRARY.set(library).is_err() {
        return;
    }
    *REPORTED.lock() = Some(Reported {
        holds: HashMap::new(),
        sites: HashSet::new(),
        at_ns: monotonic_ns(),
        user_holds: HashMap::new(),
        named: HashMap::new(),
        sched: HashMap::new(),
        mapped: HashSet::new(),
        users_lost: None,
        holder_waits: HashMap::new(),
        nest: HashMap::new(),
        starts: 0,
        blocked: 0,
    });
    // SAFETY: stores a flag the wrappers read.
    unsafe { (library.enable)(mode) };
    let _ = std::thread::Builder::new()
        .name("pl-locks".into())
        .spawn(|| {
            loop {
                std::thread::sleep(std::time::Duration::from_secs(1));
                flush();
            }
        });
    // SAFETY: registers a plain function.
    unsafe { libc::atexit(flush_at_exit) };
}

extern "C" fn flush_at_exit() {
    flush();
}

/// One event per lock held since the last call.
fn flush() {
    let (Some(sink), Some(library)) = (SINK.get(), LIBRARY.get()) else {
        return;
    };
    let mut events = Vec::new();
    let now;
    {
        let mut reported = REPORTED.lock();
        let Some(reported) = reported.as_mut() else {
            return;
        };
        let since = reported.at_ns;
        let mut i = 0;
        let mut row = Row::default();
        let mut by_lib = HashMap::new();
        // SAFETY: `row` is a valid `Row` for the C side to fill.
        while unsafe { (library.row)(i, &mut row) } != 0 {
            i += 1;
            if row.lock == 0 || row.holds == 0 {
                continue;
            }
            by_lib.insert(row.lock, row.lib);
            let last = reported.holds.entry(row.lock).or_insert((0, 0));
            if last.0 == row.holds {
                continue;
            }
            let (holds, off) = (row.holds - last.0, row.off_cpu.saturating_sub(last.1));
            *last = (row.holds, row.off_cpu);
            if row.site != 0 && reported.sites.insert(row.site) {
                // SAFETY: reads an address from the library's table.
                let name = site_name(unsafe { (library.site)(row.site) });
                site_events(row.site, &name, &mut events);
            }
            events.push(hold_event(&row, holds, off));
        }
        if let Some(user) = library.user {
            users(user, reported, &mut events);
        }
        if let Some(nest) = library.nest {
            nesting(nest, &by_lib, reported, &mut events);
        }
        if let Some(starts) = library.starts {
            thread_starts(starts, library, reported, &mut events);
        }
        if let Some(take) = library.blocked {
            blocked_holds(take, library, reported, &mut events);
        }
        // Read after the table, so no hold in it ended later.
        now = monotonic_ns();
        stamp(&mut events, now, since);
        reported.at_ns = now;
    }
    // SAFETY: reads a counter.
    let lost = unsafe { (library.lost)() };
    // SAFETY: reads a counter.
    let yields = library.yields.map(|f| unsafe { f() });
    let mut sink = sink.lock();
    for e in &events {
        crate::drop_counter::push_or_count(&mut sink, e);
    }
    // Every reading, so the reader knows it was measured: the count since
    // the start, `_pad[2]` 3 (#124 B).
    if let Some(yields) = yields {
        let e = InterceptionEvent {
            kind: EventKind::LockHolds,
            _pad: [0, 0, 3],
            topic_hash: yields,
            stamp_sec: 0,
            stamp_nanosec: 0,
            handle: 0,
            monotonic_ns: now,
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
            recv_ns: 0,
        };
        crate::drop_counter::push_or_count(&mut sink, &e);
    }
    if lost > 0 {
        let e = InterceptionEvent {
            kind: EventKind::LockHolds,
            _pad: [0, 0, 1],
            topic_hash: lost,
            stamp_sec: 0,
            stamp_nanosec: 0,
            handle: 0,
            monotonic_ns: now,
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
            recv_ns: 0,
        };
        crate::drop_counter::push_or_count(&mut sink, &e);
    }
}

/// Longer names are cut: a C++ symbol's template arguments can run to
/// kilobytes.
const SITE_NAME_BYTES: usize = 240;

/// "library+0xoffset symbol" of a return address. The symbol is the nearest
/// EXPORTED one before it, so a function the library does not export carries
/// its neighbour's name; the offset is exact.
fn site_name(address: *const libc::c_void) -> String {
    // SAFETY: `info` is plain data for `dladdr` to fill; its strings live as
    // long as the library, which holds the code that took a lock.
    unsafe {
        let mut info: libc::Dl_info = std::mem::zeroed();
        if address.is_null() || libc::dladdr(address, &mut info) == 0 || info.dli_fname.is_null() {
            return String::new();
        }
        let path = CStr::from_ptr(info.dli_fname).to_string_lossy();
        let library = path.rsplit('/').next().unwrap_or(&path);
        let mut name = format!(
            "{library}+{:#x}",
            address as usize - info.dli_fbase as usize
        );
        if !info.dli_sname.is_null() {
            name.push(' ');
            name.push_str(&demangled(CStr::from_ptr(info.dli_sname)));
        }
        while name.len() > SITE_NAME_BYTES {
            name.pop();
        }
        name
    }
}

/// A C++ symbol through the process's own `__cxa_demangle`, else as it is.
fn demangled(symbol: &CStr) -> String {
    type Demangle = unsafe extern "C" fn(
        *const libc::c_char,
        *mut libc::c_char,
        *mut libc::size_t,
        *mut libc::c_int,
    ) -> *mut libc::c_char;
    // SAFETY: the C++ ABI's function under its own name; with no buffer it
    // returns a malloc'ed string or null.
    unsafe {
        let f = libc::dlsym(libc::RTLD_DEFAULT, c"__cxa_demangle".as_ptr());
        if !f.is_null() {
            let f = std::mem::transmute::<*mut libc::c_void, Demangle>(f);
            let mut status = 0;
            let s = f(
                symbol.as_ptr(),
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                &mut status,
            );
            if !s.is_null() {
                let out = CStr::from_ptr(s).to_string_lossy().into_owned();
                libc::free(s.cast());
                return out;
            }
        }
    }
    symbol.to_string_lossy().into_owned()
}

/// Dates the holds and waits read in a round: when the round ended, and in
/// `payload_bytes` how long it spanned (in ms). A `LockHolds` with
/// `_pad[2] == 2` is a counter, not dated; a `LockUser`'s or `LockWait`'s
/// `_pad[2]` is its thread's nice value, so the test is on the kind too.
fn stamp(events: &mut [InterceptionEvent], now: u64, since: u64) {
    let ms = (now - since).div_ceil(1_000_000).min(u32::MAX as u64) as u32;
    for e in events.iter_mut().filter(|e| {
        matches!(
            e.kind,
            EventKind::LockHolds
                | EventKind::LockUser
                | EventKind::LockWait
                | EventKind::LockHolder
                | EventKind::LockNest
        ) && (e.kind != EventKind::LockHolds || e._pad[2] != 2)
    }) {
        e.monotonic_ns = now;
        // A `LockHolder` carries the waiter's id there instead.
        if e.kind != EventKind::LockHolder {
            e.payload_bytes = ms;
        }
    }
}

/// One event per (lock, generation, thread) held, and one per such waited
/// for, since the last call; a thread's name the first time; the mapping of a
/// lock in shared memory; and the holds the table had no room for.
fn users(t: Users, reported: &mut Reported, events: &mut Vec<InterceptionEvent>) {
    // A living thread's policy is read once a call; one that has ended keeps
    // what was last read while it lived, or none.
    let mut read_now: HashSet<u32> = HashSet::new();
    let mut maps: Option<Vec<Mapping>> = None;
    let mut i = 0;
    let mut row = UserRow::default();
    // SAFETY: `row` is a valid `UserRow` for the C side to fill.
    while unsafe { (t.row)(i, &mut row) } != 0 {
        i += 1;
        if row.lock == 0 || row.serial == 0 {
            continue;
        }
        let key = (row.lock, row.generation, row.serial);
        let last = reported.user_holds.entry(key).or_insert((0, 0));
        if *last == (row.holds, row.waits) {
            continue;
        }
        let (holds, waits) = (row.holds - last.0, row.waits - last.1);
        *last = (row.holds, row.waits);
        let (mut tid, mut alive) = (0, 0);
        // SAFETY: plain out-parameters.
        if unsafe { (t.thread)(row.serial, &mut tid, &mut alive) } == 0 {
            continue;
        }
        if alive != 0 && read_now.insert(row.serial) {
            if let Some(p) = policy_of(tid) {
                reported.sched.insert(row.serial, p);
            }
            if let std::collections::hash_map::Entry::Vacant(v) = reported.named.entry(row.serial) {
                let at = monotonic_ns();
                v.insert((tid, at, false));
                events.push(name_event(row.serial, tid, at));
            }
        }
        let (policy, priority, nice) = reported
            .sched
            .get(&row.serial)
            .copied()
            .unwrap_or((0xff, 0, 0));
        if reported.mapped.insert((row.lock, row.generation)) {
            let maps = maps.get_or_insert_with(read_maps);
            if let Some(name) = shared_name(maps, row.lock) {
                let chunks = name.as_bytes().chunks(TOPIC_NAME_CHUNK_BYTES);
                let total = chunks.len() as u8;
                events.extend(chunks.enumerate().map(|(i, chunk)| {
                    let mut e = InterceptionEvent::name_chunk(
                        EventKind::LockMapping,
                        row.lock,
                        i as u8,
                        total,
                        chunk,
                    );
                    e.cpu_ns = row.generation.into();
                    e
                }));
            }
        }
        let event = |kind, n: u64, longest| InterceptionEvent {
            kind,
            _pad: [policy, priority, nice as u8],
            handle: row.lock,
            topic_hash: longest,
            cpu_ns: row.generation.into(),
            stamp_sec: n.min(i32::MAX as u64) as i32,
            stamp_nanosec: row.serial,
            monotonic_ns: 0,
            tid: tid as u32,
            payload_bytes: 0,
            recv_ns: 0,
        };
        if holds > 0 {
            events.push(event(EventKind::LockUser, holds, row.max_wall));
        }
        if waits > 0 {
            events.push(event(EventKind::LockWait, waits, row.max_wait));
        }
    }
    if let Some(h) = t.holders {
        holders(h, &t, reported, events);
        lifetimes(&t, reported, events);
    }
    // SAFETY: reads two counters.
    let now = unsafe { ((t.lost)(), (t.generations)()) };
    // SAFETY: reads a flag.
    let readable = t.holders.is_some_and(|h| unsafe { (h.readable)() } != 0);
    if reported.users_lost != Some(now) {
        reported.users_lost = Some(now);
        events.push(InterceptionEvent {
            kind: EventKind::LockHolds,
            _pad: [0, 0, 2],
            topic_hash: now.0,
            cpu_ns: now.1,
            stamp_sec: readable.into(),
            stamp_nanosec: 0,
            handle: 0,
            monotonic_ns: monotonic_ns(),
            tid: 0,
            payload_bytes: 0,
            recv_ns: 0,
        });
    }
}

/// One event per (lock, generation, waiter, holder) waited for since the last
/// call, with the waiter's policy (the holder's is its own process's to
/// report, by its thread id).
fn holders(h: Holders, t: &Users, reported: &mut Reported, events: &mut Vec<InterceptionEvent>) {
    let mut i = 0;
    let mut row = HolderRow::default();
    // SAFETY: `row` is a valid `HolderRow` for the C side to fill.
    while unsafe { (h.row)(i, &mut row) } != 0 {
        i += 1;
        if row.lock == 0 || row.serial == 0 || row.waits == 0 {
            continue;
        }
        let key = (row.lock, row.generation, row.serial, row.holder);
        let last = reported.holder_waits.entry(key).or_insert(0);
        if *last == row.waits {
            continue;
        }
        let waits = row.waits - *last;
        *last = row.waits;
        let (mut tid, mut alive) = (0, 0);
        // SAFETY: plain out-parameters.
        unsafe { (t.thread)(row.serial, &mut tid, &mut alive) };
        let (policy, priority, nice) = reported
            .sched
            .get(&row.serial)
            .copied()
            .unwrap_or((0xff, 0, 0));
        events.push(InterceptionEvent {
            kind: EventKind::LockHolder,
            _pad: [policy, priority, nice as u8],
            handle: row.lock,
            topic_hash: row.max_wait,
            cpu_ns: row.generation.into(),
            stamp_sec: waits.min(i32::MAX as u64) as i32,
            stamp_nanosec: row.serial,
            monotonic_ns: 0,
            tid: row.holder as u32,
            payload_bytes: tid as u32,
            recv_ns: 0,
        });
    }
}

/// This process's pid namespace, the inode `/proc/self/ns/pid` names; 0 when
/// unreadable. A thread id means one thread only within it.
fn pid_namespace() -> u64 {
    std::fs::read_link("/proc/self/ns/pid")
        .ok()
        .and_then(|p| {
            let p = p.to_string_lossy().into_owned();
            p.strip_prefix("pid:[")?.strip_suffix(']')?.parse().ok()
        })
        .unwrap_or(0)
}

/// A thread's policy, real-time priority and nice value, as the kernel has
/// them; `None` when it cannot be read.
fn policy_of(tid: i32) -> Option<(u8, u8, i8)> {
    // SAFETY: plain system calls on a thread id; `param` is plain data.
    unsafe {
        let policy = libc::sched_getscheduler(tid);
        if policy < 0 {
            return None;
        }
        let mut param: libc::sched_param = std::mem::zeroed();
        libc::sched_getparam(tid, &mut param);
        let nice = libc::getpriority(libc::PRIO_PROCESS, tid as libc::id_t);
        Some((
            (policy & !libc::SCHED_RESET_ON_FORK) as u8,
            param.sched_priority.clamp(0, 255) as u8,
            nice.clamp(-20, 19) as i8,
        ))
    }
}

/// For each named thread, whether it still lives; a thread's end is sent
/// once, dated when it was last seen alive. With the time its name was sent,
/// it bounds when a thread id meant this thread: a holder read by id is taken
/// for a thread only while it was known to live (#124 B).
fn lifetimes(t: &Users, reported: &mut Reported, events: &mut Vec<InterceptionEvent>) {
    for (serial, (tid, alive_at, ended)) in reported.named.iter_mut() {
        if *ended {
            continue;
        }
        let (mut id, mut alive) = (0, 0);
        // SAFETY: plain out-parameters.
        if unsafe { (t.thread)(*serial, &mut id, &mut alive) } == 0 {
            continue;
        }
        if alive != 0 && id == *tid {
            *alive_at = monotonic_ns();
            continue;
        }
        *ended = true;
        events.push(InterceptionEvent {
            kind: EventKind::ThreadName,
            _pad: [1, 0, 0],
            topic_hash: 0,
            handle: 0,
            cpu_ns: 0,
            stamp_sec: 0,
            stamp_nanosec: *serial,
            monotonic_ns: *alive_at,
            tid: *tid as u32,
            payload_bytes: 0,
            recv_ns: 0,
        });
    }
}

fn name_event(serial: u32, tid: i32, at: u64) -> InterceptionEvent {
    let name = std::fs::read(format!("/proc/self/task/{tid}/comm")).unwrap_or_default();
    let mut buf = [0u8; 16];
    let name = name.strip_suffix(b"\n").unwrap_or(&name);
    let n = name.len().min(16);
    buf[..n].copy_from_slice(&name[..n]);
    InterceptionEvent {
        kind: EventKind::ThreadName,
        _pad: [0; 3],
        topic_hash: u64::from_ne_bytes(buf[..8].try_into().unwrap()),
        handle: u64::from_ne_bytes(buf[8..].try_into().unwrap()),
        cpu_ns: pid_namespace(),
        stamp_sec: 0,
        stamp_nanosec: serial,
        monotonic_ns: at,
        tid: tid as u32,
        payload_bytes: 0,
        recv_ns: 0,
    }
}

struct Mapping {
    start: u64,
    end: u64,
    offset: u64,
    shared: bool,
    dev: String,
    inode: u64,
    path: String,
}

fn read_maps() -> Vec<Mapping> {
    let text = std::fs::read_to_string("/proc/self/maps").unwrap_or_default();
    text.lines().filter_map(parse_mapping).collect()
}

/// One line of `/proc/<pid>/maps`.
fn parse_mapping(line: &str) -> Option<Mapping> {
    let mut f = line.split_ascii_whitespace();
    let (start, end) = f.next()?.split_once('-')?;
    let perms = f.next()?;
    let offset = u64::from_str_radix(f.next()?, 16).ok()?;
    let dev = f.next()?.to_string();
    let inode = f.next()?.parse().ok()?;
    let path = f.collect::<Vec<_>>().join(" ");
    Some(Mapping {
        start: u64::from_str_radix(start, 16).ok()?,
        end: u64::from_str_radix(end, 16).ok()?,
        offset,
        shared: perms.as_bytes().get(3) == Some(&b's'),
        dev,
        inode,
        path,
    })
}

/// "dev:inode+0xoffset path" of an address in a shared mapping. The device
/// and inode name the object every process that maps it shares, whatever its
/// path (a file deleted or created again under the same name is another
/// inode); a shared anonymous mapping and a memfd have an inode of their own
/// too, shared by the processes it was handed to. Only the part before the
/// space joins; the path is for the reader.
fn shared_name(maps: &[Mapping], address: u64) -> Option<String> {
    let m = maps.iter().find(|m| (m.start..m.end).contains(&address))?;
    (m.shared && m.inode != 0).then(|| {
        format!(
            "{}:{}+{:#x} {}",
            m.dev,
            m.inode,
            address - m.start + m.offset,
            m.path
        )
    })
}

fn site_events(site: u32, name: &str, events: &mut Vec<InterceptionEvent>) {
    let chunks = name.as_bytes().chunks(TOPIC_NAME_CHUNK_BYTES);
    let total = chunks.len() as u8;
    events.extend(chunks.enumerate().map(|(i, chunk)| {
        InterceptionEvent::name_chunk(EventKind::LockSite, site.into(), i as u8, total, chunk)
    }));
}

/// One `LockNest` per lock whose nested takes or condition waits grew since
/// the last call (#628).
fn nesting(
    take: unsafe extern "C" fn(usize, *mut NestRow) -> libc::c_int,
    by_lib: &HashMap<u64, u8>,
    reported: &mut Reported,
    events: &mut Vec<InterceptionEvent>,
) {
    let sat = |n: u64| n.min(i32::MAX as u64) as u32;
    let (mut i, mut row) = (0, NestRow::default());
    // SAFETY: `row` is a valid `NestRow` for the C side to fill.
    while unsafe { take(i, &mut row) } != 0 {
        i += 1;
        let now = [
            row.nested,
            row.cond_inside,
            row.off_blocked,
            row.off_preempted,
        ];
        if row.lock == 0 || now == [0; 4] {
            continue;
        }
        let last = reported.nest.entry(row.lock).or_insert([0; 4]);
        if *last == now {
            continue;
        }
        let d: Vec<u64> = now
            .iter()
            .zip(last.iter())
            .map(|(n, l)| n.saturating_sub(*l))
            .collect();
        let (nested, cond) = (d[0], d[1]);
        *last = now;
        events.push(InterceptionEvent {
            kind: EventKind::LockNest,
            _pad: [by_lib.get(&row.lock).copied().unwrap_or(0), 0, 0],
            handle: row.lock,
            topic_hash: row.outer,
            cpu_ns: d[3],
            stamp_sec: sat(nested) as i32,
            stamp_nanosec: sat(cond),
            monotonic_ns: 0,
            tid: sat(d[2]),
            payload_bytes: 0,
            recv_ns: 0,
        });
    }
}

/// One `ThreadStart` per thread named at its creation since the last call,
/// its creator's site named first (#628).
fn thread_starts(
    take: unsafe extern "C" fn(usize, *mut i32, *mut u32) -> libc::c_int,
    library: &Library,
    reported: &mut Reported,
    events: &mut Vec<InterceptionEvent>,
) {
    let (mut tid, mut site) = (0, 0);
    // SAFETY: plain out-parameters for the C side to fill.
    while unsafe { take(reported.starts, &mut tid, &mut site) } != 0 {
        if tid == 0 {
            // Created, not started yet: read again next time.
            break;
        }
        reported.starts += 1;
        if site != 0 && reported.sites.insert(site) {
            // SAFETY: reads an address from the library's table.
            let name = site_name(unsafe { (library.site)(site) });
            site_events(site, &name, events);
        }
        events.push(InterceptionEvent {
            kind: EventKind::ThreadStart,
            _pad: [0; 3],
            handle: tid as u64,
            topic_hash: 0,
            cpu_ns: 0,
            stamp_sec: 0,
            stamp_nanosec: 0,
            monotonic_ns: monotonic_ns(),
            tid: site,
            payload_bytes: 0,
            recv_ns: 0,
        });
    }
}

/// One `LockBlocked` per blocked hold written since the last call, and one
/// counting those overwritten before they were read (#636).
fn blocked_holds(
    take: BlockedFn,
    library: &Library,
    reported: &mut Reported,
    events: &mut Vec<InterceptionEvent>,
) {
    let mut overwritten = 0u64;
    loop {
        let (mut lock, mut site, mut tid, mut from, mut to) = (0, 0, 0, 0, 0);
        // SAFETY: plain out-parameters for the C side to fill.
        match unsafe {
            take(
                reported.blocked,
                &mut lock,
                &mut site,
                &mut tid,
                &mut from,
                &mut to,
            )
        } {
            1 => {}
            -2 => {
                overwritten += 1;
                reported.blocked += 1;
                continue;
            }
            // None left, or one being written: read it next time.
            _ => break,
        }
        reported.blocked += 1;
        if site != 0 && reported.sites.insert(site) {
            // SAFETY: reads an address from the library's table.
            let name = site_name(unsafe { (library.site)(site) });
            site_events(site, &name, events);
        }
        events.push(InterceptionEvent {
            kind: EventKind::LockBlocked,
            _pad: [0; 3],
            handle: lock,
            topic_hash: from,
            cpu_ns: 0,
            stamp_sec: tid,
            stamp_nanosec: site,
            monotonic_ns: to,
            tid: 0,
            payload_bytes: 0,
            recv_ns: 0,
        });
    }
    if overwritten > 0 {
        events.push(InterceptionEvent {
            kind: EventKind::LockBlocked,
            _pad: [0, 0, 1],
            handle: 0,
            topic_hash: overwritten,
            cpu_ns: 0,
            stamp_sec: 0,
            stamp_nanosec: 0,
            monotonic_ns: 0,
            tid: 0,
            payload_bytes: 0,
            recv_ns: 0,
        });
    }
}

/// `flush` fills in when, once the table is read.
fn hold_event(row: &Row, holds: u64, off: u64) -> InterceptionEvent {
    let sat = |n: u64| n.min(u32::MAX as u64) as u32;
    InterceptionEvent {
        kind: EventKind::LockHolds,
        _pad: [row.lib, row.kind, 0],
        handle: row.lock,
        topic_hash: row.max_wall,
        cpu_ns: row.max_cpu,
        stamp_sec: sat(holds).min(i32::MAX as u32) as i32,
        stamp_nanosec: sat(off),
        monotonic_ns: 0,
        tid: row.site,
        payload_bytes: 0,
        recv_ns: 0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A thread at nice 2 has `_pad[2] == 2` on its holds and waits, which a
    /// counter event also has: its holds are dated all the same.
    #[test]
    fn a_hold_at_nice_two_is_dated() {
        let ev = |kind, pad2| InterceptionEvent {
            kind,
            _pad: [0, 0, pad2],
            topic_hash: 0,
            handle: 0,
            cpu_ns: 0,
            stamp_sec: 0,
            stamp_nanosec: 0,
            monotonic_ns: 0,
            tid: 7,
            payload_bytes: 0,
            recv_ns: 0,
        };
        let mut events = vec![
            ev(EventKind::LockUser, 2),
            ev(EventKind::LockWait, 2),
            ev(EventKind::LockHolder, 2),
            ev(EventKind::LockHolds, 2),
            ev(EventKind::LockHolds, 0),
        ];
        stamp(&mut events, 3_000_000_000, 1_000_000_000);
        let dated: Vec<_> = events
            .iter()
            .map(|e| (e.monotonic_ns, e.payload_bytes))
            .collect();
        assert_eq!(
            dated,
            [
                (3_000_000_000, 2000),
                (3_000_000_000, 2000),
                (3_000_000_000, 0),
                (0, 0),
                (3_000_000_000, 2000)
            ]
        );
    }

    #[test]
    fn a_lock_in_a_shared_mapping_is_named_by_its_object_and_offset() {
        let maps: Vec<Mapping> = [
            "7f0000000000-7f0000010000 rw-s 00002000 00:1a 1234 /dev/shm/fastrtps_port7411",
            "7f0000010000-7f0000020000 rw-p 00000000 00:00 0",
            "7f0000020000-7f0000030000 rw-s 00000000 00:01 77 /dev/zero (deleted)",
            "7f0000030000-7f0000040000 rw-s 00000000 00:1a 1299 /dev/shm/fastrtps_port7411 (deleted)",
        ]
        .iter()
        .filter_map(|l| parse_mapping(l))
        .collect();
        assert_eq!(maps.len(), 4);
        assert_eq!(
            shared_name(&maps, 0x7f0000000040).as_deref(),
            Some("00:1a:1234+0x2040 /dev/shm/fastrtps_port7411")
        );
        assert_eq!(shared_name(&maps, 0x7f0000010040), None, "private");
        // Shared anonymous memory has an object of its own.
        assert_eq!(
            shared_name(&maps, 0x7f0000020008).as_deref(),
            Some("00:01:77+0x8 /dev/zero (deleted)")
        );
        // A file deleted and made again under one name is two objects.
        let again = shared_name(&maps, 0x7f0000030040).unwrap();
        assert!(again.starts_with("00:1a:1299+0x40 "), "{again}");
        assert_eq!(shared_name(&maps, 0x10), None, "unmapped");
    }
}
