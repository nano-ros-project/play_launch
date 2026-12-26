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
    user: Option<unsafe extern "C" fn(usize, *mut UserRow) -> libc::c_int>,
}

#[repr(C)]
#[derive(Default, Clone, Copy)]
struct UserRow {
    lock: u64,
    holds: u64,
    max_wall: u64,
    tid: i32,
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
            user: {
                let user = sym(b"pl_locks_user_take\0");
                (!user.is_null()).then(|| {
                    std::mem::transmute::<
                        *mut libc::c_void,
                        unsafe extern "C" fn(usize, *mut UserRow) -> libc::c_int,
                    >(user)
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
    /// Holds already reported per (lock, thread).
    user_holds: HashMap<(u64, i32), u64>,
    /// Threads whose name was sent.
    named: HashSet<i32>,
    /// Locks whose mapping was looked up.
    mapped: HashSet<u64>,
}

/// Called once, when the process's ring opens.
pub(crate) fn enable(sink: &Sink) {
    // `cpu`: the holder's CPU time too, at about 20 times the cost.
    let mode = match std::env::var(ENV).as_deref() {
        Ok("cpu") => 1 | 4,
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
        named: HashSet::new(),
        mapped: HashSet::new(),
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
        // SAFETY: `row` is a valid `Row` for the C side to fill.
        while unsafe { (library.row)(i, &mut row) } != 0 {
            i += 1;
            if row.lock == 0 || row.holds == 0 {
                continue;
            }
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
        // Read after the table, so no hold in it ended later.
        now = monotonic_ns();
        let ms = (now - since).div_ceil(1_000_000).min(u32::MAX as u64) as u32;
        for e in events
            .iter_mut()
            .filter(|e| matches!(e.kind, EventKind::LockHolds | EventKind::LockUser))
        {
            e.monotonic_ns = now;
            e.payload_bytes = ms;
        }
        reported.at_ns = now;
    }
    // SAFETY: reads a counter.
    let lost = unsafe { (library.lost)() };
    let mut sink = sink.lock();
    for e in &events {
        crate::drop_counter::push_or_count(&mut sink, e);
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

/// One event per (lock, thread) held since the last call, the thread's name
/// the first time, and the mapping of a lock in shared memory.
fn users(
    user: unsafe extern "C" fn(usize, *mut UserRow) -> libc::c_int,
    reported: &mut Reported,
    events: &mut Vec<InterceptionEvent>,
) {
    let mut sched: HashMap<i32, (u8, u8, i64)> = HashMap::new();
    let mut maps: Option<Vec<Mapping>> = None;
    let mut i = 0;
    let mut row = UserRow::default();
    // SAFETY: `row` is a valid `UserRow` for the C side to fill.
    while unsafe { user(i, &mut row) } != 0 {
        i += 1;
        if row.lock == 0 || row.tid == 0 || row.holds == 0 {
            continue;
        }
        let last = reported.user_holds.entry((row.lock, row.tid)).or_insert(0);
        if *last == row.holds {
            continue;
        }
        let holds = row.holds - *last;
        *last = row.holds;
        let (policy, priority, nice) = *sched.entry(row.tid).or_insert_with(|| policy_of(row.tid));
        if reported.named.insert(row.tid) {
            events.push(name_event(row.tid));
        }
        if reported.mapped.insert(row.lock) {
            let maps = maps.get_or_insert_with(read_maps);
            if let Some(name) = shared_name(maps, row.lock) {
                let chunks = name.as_bytes().chunks(TOPIC_NAME_CHUNK_BYTES);
                let total = chunks.len() as u8;
                events.extend(chunks.enumerate().map(|(i, chunk)| {
                    InterceptionEvent::name_chunk(
                        EventKind::LockMapping,
                        row.lock,
                        i as u8,
                        total,
                        chunk,
                    )
                }));
            }
        }
        events.push(InterceptionEvent {
            kind: EventKind::LockUser,
            _pad: [policy, priority, 0],
            handle: row.lock,
            topic_hash: row.max_wall,
            cpu_ns: nice as u64,
            stamp_sec: holds.min(i32::MAX as u64) as i32,
            stamp_nanosec: 0,
            monotonic_ns: 0,
            tid: row.tid as u32,
            payload_bytes: 0,
        });
    }
}

/// A thread's policy, real-time priority and nice value, as the kernel has
/// them; policy 0xff when the thread has ended.
fn policy_of(tid: i32) -> (u8, u8, i64) {
    // SAFETY: plain system calls on a thread id; `param` is plain data.
    unsafe {
        let policy = libc::sched_getscheduler(tid);
        if policy < 0 {
            return (0xff, 0, 0);
        }
        let mut param: libc::sched_param = std::mem::zeroed();
        libc::sched_getparam(tid, &mut param);
        let nice = libc::getpriority(libc::PRIO_PROCESS, tid as libc::id_t);
        (
            (policy & !libc::SCHED_RESET_ON_FORK) as u8,
            param.sched_priority.clamp(0, 255) as u8,
            nice as i64,
        )
    }
}

fn name_event(tid: i32) -> InterceptionEvent {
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
        cpu_ns: 0,
        stamp_sec: 0,
        stamp_nanosec: 0,
        monotonic_ns: 0,
        tid: tid as u32,
        payload_bytes: 0,
    }
}

struct Mapping {
    start: u64,
    end: u64,
    offset: u64,
    shared: bool,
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
    let _dev = f.next()?;
    let _inode = f.next()?;
    let path = f.collect::<Vec<_>>().join(" ");
    Some(Mapping {
        start: u64::from_str_radix(start, 16).ok()?,
        end: u64::from_str_radix(end, 16).ok()?,
        offset,
        shared: perms.as_bytes().get(3) == Some(&b's'),
        path,
    })
}

/// "path+0xoffset" of an address in a shared file mapping; the same lock in
/// another process that maps the file has the same name.
fn shared_name(maps: &[Mapping], address: u64) -> Option<String> {
    let m = maps.iter().find(|m| (m.start..m.end).contains(&address))?;
    // A shared anonymous mapping (`/dev/zero`) or a memfd is shared only
    // with a child or through a descriptor, and its name is no file's.
    let anonymous = m.path.starts_with("/dev/zero") || m.path.starts_with("/memfd:");
    (m.shared && m.path.starts_with('/') && !anonymous)
        .then(|| format!("{}+{:#x}", m.path, address - m.start + m.offset))
}

fn site_events(site: u32, name: &str, events: &mut Vec<InterceptionEvent>) {
    let chunks = name.as_bytes().chunks(TOPIC_NAME_CHUNK_BYTES);
    let total = chunks.len() as u8;
    events.extend(chunks.enumerate().map(|(i, chunk)| {
        InterceptionEvent::name_chunk(EventKind::LockSite, site.into(), i as u8, total, chunk)
    }));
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
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_lock_in_a_shared_file_mapping_is_named_by_file_and_offset() {
        let maps: Vec<Mapping> = [
            "7f0000000000-7f0000010000 rw-s 00002000 00:1a 1234 /dev/shm/fastrtps_port7411",
            "7f0000010000-7f0000020000 rw-p 00000000 00:00 0",
            "7f0000020000-7f0000030000 rw-s 00000000 00:01 77 /dev/zero (deleted)",
            "7f0000030000-7f0000040000 rw-s 00000000 00:01 78",
        ]
        .iter()
        .filter_map(|l| parse_mapping(l))
        .collect();
        assert_eq!(maps.len(), 4);
        assert_eq!(
            shared_name(&maps, 0x7f0000000040).as_deref(),
            Some("/dev/shm/fastrtps_port7411+0x2040")
        );
        assert_eq!(shared_name(&maps, 0x7f0000010040), None, "private");
        assert_eq!(shared_name(&maps, 0x7f0000020008), None, "anonymous, shared");
        assert_eq!(shared_name(&maps, 0x7f0000030000), None, "anonymous");
        assert_eq!(shared_name(&maps, 0x10), None, "unmapped");
    }
}
