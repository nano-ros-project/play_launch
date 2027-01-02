//! `libplay_launch_gpu.so` (`src/gpu.c`): times a process's GPU segments and
//! notes its GPU contexts (play_launch #714). This crate holds the library's
//! tests: `build.rs` compiles it as shipped, with a stub libcuda and programs
//! that reach the stub the three ways a real process does, and the tests run
//! them with the library preloaded.

#[cfg(test)]
mod tests {
    use std::{collections::HashMap, path::PathBuf, process::Command};

    fn out() -> PathBuf {
        PathBuf::from(env!("PL_GPU_OUT"))
    }

    /// Runs `program` with `preload` (paths under `OUT_DIR`) and returns its
    /// standard output.
    fn run(program: &str, args: &[&str], preload: &[&str]) -> String {
        let o = out();
        let list: Vec<String> = preload
            .iter()
            .map(|p| o.join(p).to_string_lossy().into_owned())
            .collect();
        let r = Command::new(o.join(program))
            .args(args)
            .env("LD_PRELOAD", list.join(":"))
            .env("LD_LIBRARY_PATH", &o)
            .output()
            .unwrap();
        assert!(
            r.status.success(),
            "{program}: {}",
            String::from_utf8_lossy(&r.stderr)
        );
        String::from_utf8(r.stdout).unwrap()
    }

    fn fields(line: &str) -> HashMap<String, String> {
        line.split_whitespace()
            .filter_map(|kv| kv.split_once('='))
            .map(|(k, v)| (k.to_string(), v.to_string()))
            .collect()
    }

    const GPU: &str = "libplay_launch_gpu.so";

    /// The CUDA runtime's path: dlopen, dlsym of cuGetProcAddress_v2 on the
    /// handle, every entry point through it. Each thread's enqueues on its
    /// per-thread default stream up to its synchronisation are one segment
    /// (2 threads x 3), the 2 ms stub sync is
    /// in it, a second retain of one device's primary context is not a second
    /// context, an unsynchronised enqueue is no segment, and a reading starts
    /// the longest anew.
    #[test]
    fn the_runtime_s_path_is_timed_through_cu_get_proc_address() {
        for flags in ["2", "1", "0"] {
            let text = run("runtime", &[flags], &[GPU]);
            let mut lines = text.lines();
            let f = fields(lines.next().unwrap());
            // Per-thread default streams (flags 2) keep each thread's six
            // segments apart; on the legacy stream both threads share one,
            // so a sync by either ends what both enqueued.
            let n: u64 = f["segments"].parse().unwrap();
            if flags == "2" {
                assert_eq!(n, 6, "flags {flags}: {text}");
            } else {
                assert!((3..=6).contains(&n), "flags {flags}: {text}");
            }
            assert!(f["longest_ms"].parse::<u64>().unwrap() >= 2, "{text}");
            assert!(f["ever_ms"].parse::<u64>().unwrap() >= 2, "{text}");
            assert_eq!(f["contexts"], "1", "{text}");
            assert_eq!(f["ctx0"], "1");
            assert_eq!(f["device"], "0");
            assert_eq!(f["kind"], "1", "a primary context");
            // dlsym (of cuGetProcAddress_v2) and cuGetProcAddress.
            assert_eq!(f["hooked"], "6", "{text}");
            assert_eq!(lines.next().unwrap(), "again longest_ms=0");
        }
    }

    /// Segments are kept per stream. Enqueued on one thread and waited for
    /// on another is one segment, and closes the stream, so 50 ms of idle
    /// time is not charged to the next one (per thread, it was). A successful
    /// query ends a segment; so does an event recorded on the stream, waited
    /// for or polled; a sync of another stream ends nothing; a destroyed
    /// stream's open segment is dropped, not ended, so a new stream with its
    /// handle does not inherit 50 ms.
    #[test]
    fn segments_are_kept_per_stream_and_end_when_completion_is_seen() {
        let text = run("streams", &[], &[GPU]);
        let lines: HashMap<&str, HashMap<String, String>> = text
            .lines()
            .map(|l| (l.split_whitespace().next().unwrap(), fields(l)))
            .collect();
        let get = |k: &str, f: &str| -> u64 { lines[k][f].parse().unwrap() };
        assert_eq!(get("cross_thread", "segments"), 1, "{text}");
        assert_eq!(get("after_idle", "segments"), 1, "{text}");
        assert!(
            get("after_idle", "longest_ms") < 20,
            "idle time charged: {text}"
        );
        assert_eq!(get("query", "segments"), 1, "{text}");
        assert!(get("query", "longest_ms") >= 5, "{text}");
        assert_eq!(get("event", "segments"), 2, "{text}");
        assert_eq!(get("other_stream", "segments"), 0, "{text}");
        assert_eq!(get("destroyed", "segments"), 1, "{text}");
        assert!(
            get("destroyed", "longest_ms") < 20,
            "a destroyed segment was kept: {text}"
        );
        // 1000 streams (the table has 512 slots), each destroyed: the slots are freed, none unmeasured.
        assert_eq!(get("many", "unmeasured"), 0, "{text}");
        assert_eq!(get("many_segments", "segments"), 1000, "{text}");
    }

    /// What the `dlsym` interposition is for: without it the runtime's path
    /// is not seen at all (nothing wrapped, no segment, no context), since
    /// its `dlsym` on the libcuda handle never reaches a preloaded library.
    #[test]
    fn without_the_dlsym_interposition_the_runtime_s_path_is_unread() {
        let text = run("runtime", &["2"], &["libplay_launch_gpu_no_dlsym.so"]);
        let f = fields(text.lines().next().unwrap());
        assert_eq!(f["segments"], "0", "{text}");
        assert_eq!(f["contexts"], "0", "{text}");
        assert_eq!(f["hooked"], "0", "{text}");
    }

    /// The control: without the library the program reads nothing, so the
    /// counts above come from the wrappers, not the stub.
    #[test]
    fn without_the_library_nothing_is_read() {
        assert_eq!(run("runtime", &[], &[]).trim(), "not preloaded");
    }

    /// A program linked against libcuda: the exported names are wrapped, a
    /// created context is kept with its device, and a synchronisation with
    /// nothing enqueued is no segment.
    #[test]
    fn a_program_linked_against_the_driver_is_timed() {
        let text = run("driver", &[], &[GPU]);
        let f = fields(text.trim());
        assert_eq!(f["segments"], "2", "{text}");
        assert_eq!(f["contexts"], "1");
        assert_eq!(f["device"], "1");
        assert_eq!(f["kind"], "2", "a created context");
        assert_eq!(f["hooked"], "1", "direct calls only: {text}");
    }

    /// `dlsym` is interposed in every process the library is preloaded
    /// into. Another preloaded library's `dlsym(RTLD_NEXT, ...)` must still
    /// find the definition after ITS OWN, in either order: glibc finds the
    /// caller by return address, so this holds only while the fast path is
    /// a tail call. Without the library the answer is the same (the control).
    #[test]
    fn rtld_next_from_another_library_is_resolved_for_its_caller() {
        assert_eq!(run("next", &[], &["libpl_hook.so"]).trim(), "107");
        assert_eq!(run("next", &[], &[GPU, "libpl_hook.so"]).trim(), "107");
        assert_eq!(run("next", &[], &["libpl_hook.so", GPU]).trim(), "107");
    }
}
