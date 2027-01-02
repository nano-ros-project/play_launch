//! GPU segments and contexts per process (#714), from the interceptor's
//! `GpuSegments` and `GpuContext` events (`libplay_launch_gpu.so`, read once
//! a second in each process play_launch preloaded it into). Written to
//! `interception/gpu.json` at the end of the run, and read by the Health task
//! for `gpu_context_late` and the `accelerator_contexts` premise.
//!
//! A segment's length is the largest seen, never a bound.

use super::{EventKind, InterceptionEvent};
use serde::Serialize;
use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
    sync::Mutex,
};

/// Set by play_launch in each process the library is preloaded into.
pub const ENV: &str = "PLAY_LAUNCH_INTERCEPTION_GPU";
const SO_ENV: &str = "PLAY_LAUNCH_GPU_SO";
const SO_NAME: &str = "libplay_launch_gpu.so";
pub const FILE_NAME: &str = "gpu.json";

/// The library, where it can be found.
pub fn preload_library() -> Option<PathBuf> {
    crate::util::preload_library::find(SO_ENV, SO_NAME, "play_launch_gpu")
}

/// What to say when the library is not found.
pub fn not_found() -> String {
    format!(
        "{SO_NAME} was not found ({})",
        crate::util::preload_library::not_found(SO_ENV, "just build-gpu")
    )
}

/// The library to preload under `setting`, or none. `auto` preloads it only
/// where the host has an accelerator; a setting that asks for it where it
/// cannot be found is warned about, never dropped in silence.
pub fn decide(setting: crate::cli::config::GpuSegments) -> Option<PathBuf> {
    use crate::cli::config::GpuSegments as G;
    let wanted = match setting {
        G::Off => return None,
        G::On => true,
        G::Auto => crate::health::accelerator::present(Path::new("/")),
    };
    if !wanted {
        return None;
    }
    match preload_library() {
        Some(lib) => {
            tracing::info!("GPU segments measured ({})", lib.display());
            Some(lib)
        }
        None => {
            tracing::warn!("GPU segments are not measured: {}", not_found());
            None
        }
    }
}

/// Put the library in `env`'s LD_PRELOAD, after what is there (the
/// interceptor), and mark the process.
pub fn inject(env: &mut std::collections::HashMap<String, String>, lib: &Path) {
    let lib = lib.display().to_string();
    let preload = match env.get("LD_PRELOAD") {
        Some(existing) if !existing.is_empty() => format!("{existing}:{lib}"),
        _ => lib,
    };
    env.insert("LD_PRELOAD".into(), preload);
    env.insert(ENV.into(), "1".into());
}

/// One context a process created.
#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
pub struct GpuContext {
    /// CLOCK_MONOTONIC, ns.
    #[serde(skip)]
    pub mono_ns: u64,
    pub device: i32,
    /// `primary` (the CUDA runtime's, retained) or `created`.
    pub kind: &'static str,
    pub tid: u32,
    /// Milliseconds after startup completed, where it was created after.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub after_startup_ms: Option<u64>,
}

/// What one process's GPU did.
#[derive(Debug, Clone, Default, Serialize, PartialEq, Eq)]
pub struct GpuProcess {
    pub segments: u64,
    /// The longest segment, ns, and the thread that saw it end.
    pub longest_ns: u64,
    pub longest_tid: u32,
    /// Enqueues the library could not track (no room in its stream table).
    pub unmeasured: u64,
    /// How the driver was reached: `direct`, `dlsym`, `cuGetProcAddress`.
    pub reached: Vec<&'static str>,
    pub contexts: Vec<GpuContext>,
}

#[derive(Debug, Default)]
struct Book {
    processes: BTreeMap<String, GpuProcess>,
}

static STARTUP_NS: std::sync::OnceLock<u64> = std::sync::OnceLock::new();

/// The run completed startup at `ns` (CLOCK_MONOTONIC), first time only.
pub fn startup_complete(ns: u64) {
    let _ = STARTUP_NS.set(ns);
}

pub fn startup_ns() -> Option<u64> {
    STARTUP_NS.get().copied()
}

static BOOK: Mutex<Book> = Mutex::new(Book {
    processes: BTreeMap::new(),
});

/// One event of either kind from `member`'s ring.
pub fn observe(member: &str, event: &InterceptionEvent) {
    let mut book = BOOK.lock().unwrap();
    let p = book.processes.entry(member.to_string()).or_default();
    match event.kind {
        EventKind::GpuSegments => {
            p.segments += event.handle;
            p.unmeasured += event.topic_hash;
            if event.cpu_ns > p.longest_ns {
                p.longest_ns = event.cpu_ns;
                p.longest_tid = event.tid;
            }
            for (bit, name) in [(1, "direct"), (2, "dlsym"), (4, "cuGetProcAddress")] {
                if event._pad[0] & bit != 0 && !p.reached.contains(&name) {
                    p.reached.push(name);
                }
            }
        }
        EventKind::GpuContext => p.contexts.push(GpuContext {
            mono_ns: event.monotonic_ns,
            device: event.stamp_sec,
            kind: if event._pad[0] == 1 {
                "primary"
            } else {
                "created"
            },
            tid: event.tid,
            after_startup_ms: None,
        }),
        _ => {}
    }
}

/// Every process's GPU as of now, contexts dated against `startup_ns` (the
/// run's startup complete, CLOCK_MONOTONIC) where given.
pub fn snapshot(startup_ns: Option<u64>) -> BTreeMap<String, GpuProcess> {
    let mut out = BOOK.lock().unwrap().processes.clone();
    if let Some(s) = startup_ns {
        for p in out.values_mut() {
            for c in &mut p.contexts {
                c.after_startup_ms = (c.mono_ns > s).then(|| (c.mono_ns - s) / 1_000_000);
            }
        }
    }
    out
}

/// `interception/gpu.json`, where any process reported.
pub fn write(dir: &Path, startup_ns: Option<u64>) -> eyre::Result<()> {
    let processes = snapshot(startup_ns);
    if processes.is_empty() {
        return Ok(());
    }
    #[derive(Serialize)]
    struct Out {
        /// Segment lengths are the largest seen, never a bound.
        note: &'static str,
        processes: BTreeMap<String, GpuProcess>,
    }
    let out = Out {
        note: "a segment runs from a stream's first enqueue to its completion seen by the \
               process; lengths are the largest seen, never a bound",
        processes,
    };
    std::fs::write(dir.join(FILE_NAME), serde_json::to_string_pretty(&out)?)?;
    Ok(())
}

#[cfg(test)]
pub(crate) fn reset() {
    BOOK.lock().unwrap().processes.clear();
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ev(
        kind: EventKind,
        handle: u64,
        cpu: u64,
        tid: u32,
        pad: u8,
        mono: u64,
        dev: i32,
    ) -> InterceptionEvent {
        InterceptionEvent {
            kind,
            _pad: [pad, 0, 0],
            topic_hash: 0,
            stamp_sec: dev,
            stamp_nanosec: 0,
            handle,
            monotonic_ns: mono,
            cpu_ns: cpu,
            tid,
            payload_bytes: 0,
            recv_ns: 0,
        }
    }

    /// Segments add up and keep the longest with its thread; contexts are
    /// dated against startup complete, only where after it.
    #[test]
    fn segments_and_contexts_are_kept_per_process() {
        reset();
        observe("/det", &ev(EventKind::GpuContext, 0, 0, 7, 1, 1_000, 0));
        observe(
            "/det",
            &ev(EventKind::GpuSegments, 3, 12_000_000, 7, 4, 2_000, 0),
        );
        observe(
            "/det",
            &ev(EventKind::GpuSegments, 2, 9_000_000, 8, 6, 3_000, 0),
        );
        observe(
            "/det",
            &ev(EventKind::GpuContext, 1, 0, 9, 2, 5_000_000_000, 1),
        );
        let s = snapshot(Some(2_000_000_000));
        let p = &s["/det"];
        assert_eq!(p.segments, 5);
        assert_eq!((p.longest_ns, p.longest_tid), (12_000_000, 7));
        assert_eq!(p.reached, ["cuGetProcAddress", "dlsym"]);
        assert_eq!(p.contexts[0].kind, "primary");
        assert_eq!(p.contexts[0].after_startup_ms, None);
        assert_eq!(p.contexts[1].kind, "created");
        assert_eq!(p.contexts[1].device, 1);
        assert_eq!(p.contexts[1].after_startup_ms, Some(3000));
        reset();
    }
}
