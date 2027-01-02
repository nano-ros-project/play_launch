//! GPU segments and contexts (play_launch #714): the Rust half of
//! `libplay_launch_gpu.so` (`src/play_launch_gpu`). play_launch preloads that
//! library where the host has an accelerator, with
//! `PLAY_LAUNCH_INTERCEPTION_GPU` set; this crate interposes nothing of the
//! driver. Here the library is found by name in the process and read once a
//! second, and once more at exit: one `GpuSegments` event when segments ended
//! since the last reading (the count, the longest of the second, its thread,
//! and enqueues the library could not track), and one `GpuContext` event per
//! context created, once.
//!
//! It measures and never changes what the driver does. A segment's length is
//! the largest seen, never a bound.

use crate::event::{EventKind, InterceptionEvent, monotonic_ns};
use parking_lot::Mutex;
use spsc_shm::Producer;
use std::sync::{Arc, OnceLock};

const ENV: &str = "PLAY_LAUNCH_INTERCEPTION_GPU";

#[repr(C)]
#[derive(Default, Clone, Copy)]
struct Reading {
    segments: u64,
    longest_ns: u64,
    longest_tid: u64,
    longest_ever_ns: u64,
    contexts: u32,
    hooked: u32,
    unmeasured: u64,
}

#[repr(C)]
#[derive(Default, Clone, Copy)]
struct Context {
    mono_ns: u64,
    tid: u64,
    device: i32,
    kind: u32,
}

#[derive(Clone, Copy)]
struct Library {
    read: unsafe extern "C" fn(*mut Reading),
    context: unsafe extern "C" fn(u32, *mut Context) -> libc::c_int,
}

type Sink = Arc<Mutex<Producer<InterceptionEvent>>>;

static SINK: OnceLock<Sink> = OnceLock::new();
static LIBRARY: OnceLock<Library> = OnceLock::new();
/// Segments and unmeasured enqueues already reported, and contexts sent.
static REPORTED: Mutex<(u64, u64, u32)> = Mutex::new((0, 0, 0));

fn find() -> Option<Library> {
    // SAFETY: looks up symbols by NUL-terminated name; each, when present,
    // is the C function of the stated type in `gpu.c`.
    unsafe {
        let sym = |name: &[u8]| libc::dlsym(libc::RTLD_DEFAULT, name.as_ptr().cast());
        let (read, context) = (sym(b"pl_gpu_read\0"), sym(b"pl_gpu_context\0"));
        if read.is_null() || context.is_null() {
            return None;
        }
        Some(Library {
            read: std::mem::transmute::<*mut libc::c_void, unsafe extern "C" fn(*mut Reading)>(
                read,
            ),
            context: std::mem::transmute::<
                *mut libc::c_void,
                unsafe extern "C" fn(u32, *mut Context) -> libc::c_int,
            >(context),
        })
    }
}

/// Called once, when the process's ring opens.
pub(crate) fn enable(sink: &Sink) {
    if std::env::var_os(ENV).is_none() {
        return;
    }
    let Some(library) = find() else {
        eprintln!(
            "play_launch_interception: {ENV} is set but libplay_launch_gpu.so is not loaded; \
             no GPU segment is measured"
        );
        return;
    };
    if SINK.set(sink.clone()).is_err() || LIBRARY.set(library).is_err() {
        return;
    }
    // SAFETY: registers a plain function to run at exit.
    unsafe { libc::atexit(flush_at_exit) };
    let _ = std::thread::Builder::new()
        .name("pl-gpu".into())
        .spawn(|| {
            loop {
                std::thread::sleep(std::time::Duration::from_secs(1));
                flush();
            }
        });
}

extern "C" fn flush_at_exit() {
    flush();
}

fn flush() {
    let (Some(sink), Some(library)) = (SINK.get(), LIBRARY.get()) else {
        return;
    };
    let mut events = Vec::new();
    {
        let mut reported = REPORTED.lock();
        let mut r = Reading::default();
        // SAFETY: `r` is a valid `Reading` for the C side to fill.
        unsafe { (library.read)(&mut r) };
        if r.segments != reported.0 || r.unmeasured != reported.1 {
            events.push(segments_event(
                r.segments - reported.0,
                r.longest_ns,
                r.longest_tid,
                r.unmeasured - reported.1,
                r.hooked,
            ));
            reported.0 = r.segments;
            reported.1 = r.unmeasured;
        }
        while reported.2 < r.contexts {
            let mut c = Context::default();
            // SAFETY: `c` is a valid `Context` for the C side to fill.
            if unsafe { (library.context)(reported.2, &mut c) } == 0 {
                break; // its record is not complete yet
            }
            events.push(context_event(reported.2, &c));
            reported.2 += 1;
        }
    }
    let mut sink = sink.lock();
    for e in &events {
        crate::drop_counter::push_or_count(&mut sink, e);
    }
}

fn segments_event(
    segments: u64,
    longest_ns: u64,
    tid: u64,
    unmeasured: u64,
    hooked: u32,
) -> InterceptionEvent {
    InterceptionEvent {
        kind: EventKind::GpuSegments,
        _pad: [hooked.min(255) as u8, 0, 0],
        topic_hash: unmeasured,
        stamp_sec: 0,
        stamp_nanosec: 0,
        handle: segments,
        monotonic_ns: monotonic_ns(),
        cpu_ns: longest_ns,
        tid: tid.min(u32::MAX as u64) as u32,
        payload_bytes: 0,
        recv_ns: 0,
    }
}

fn context_event(index: u32, c: &Context) -> InterceptionEvent {
    InterceptionEvent {
        kind: EventKind::GpuContext,
        _pad: [c.kind.min(255) as u8, 0, 0],
        topic_hash: 0,
        stamp_sec: c.device,
        stamp_nanosec: 0,
        handle: index as u64,
        monotonic_ns: c.mono_ns,
        cpu_ns: 0,
        tid: c.tid.min(u32::MAX as u64) as u32,
        payload_bytes: 0,
        recv_ns: 0,
    }
}
