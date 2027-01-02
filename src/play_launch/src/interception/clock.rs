//! The run's clock facts for ros-contract K59 (#583), written to
//! `interception/clock.json` at the end of a run.
//!
//! - The granularity of `CLOCK_MONOTONIC`, which the runtime monitor times
//!   windows with: `clock_getres`, a fact of this host.
//! - The clock's drift, which this host cannot observe of itself: a rate
//!   error shows only against a reference. Where chrony disciplines the
//!   clock and is synchronised, its tracking estimates the error left after
//!   correction (`Residual freq` plus `Skew`, ppm) against its reference,
//!   and that is recorded with the reference named. That is not the whole
//!   drift: while chrony corrects an offset it slews the clock, by up to
//!   its `maxslewrate`, which is read from the daemon's configuration
//!   (#707). Where chrony does not discipline the clock, no drift is
//!   recorded, and `play_launch measure` asks for the oscillator's stated
//!   specification instead. PTP (`ptp4l`) is not read yet.
//! - How far the clock's rate was from `CLOCK_MONOTONIC_RAW`'s, which
//!   nothing adjusts, once a second through the run ([`RateWatch`]): what
//!   this run did, which one chrony reading at its end cannot show.

use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

pub const FILE_NAME: &str = "clock.json";

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ClockFacts {
    pub format: u32,
    /// `clock_getres(CLOCK_MONOTONIC)`, ns.
    pub monotonic_res_ns: Option<u64>,
    /// chrony's tracking at the end of the run, where it was synchronised.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tracking: Option<Tracking>,
    /// Why no tracking was recorded.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tracking_unread: Option<String>,
    /// The most chrony may slew the clock, ppm, and where that is stated.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub slew: Option<SlewLimit>,
    /// Why no slew limit is known.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub slew_unread: Option<String>,
    /// The clock's rate through the run.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rate: Option<RateSeen>,
}

/// chrony's `maxslewrate` where no configuration states one, ppm
/// (chrony.conf(5)).
const DEFAULT_MAX_SLEW_PPM: f64 = 83333.334;

/// The most chronyd may slew the clock.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SlewLimit {
    pub max_ppm: f64,
    /// What states it: a file and line, or chrony's default.
    pub by: String,
}

/// The largest difference between `CLOCK_MONOTONIC`'s rate and
/// `CLOCK_MONOTONIC_RAW`'s over one window of the run. What the run showed,
/// not a bound, and a change shorter than a window is averaged over it.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct RateSeen {
    pub windows: u64,
    /// The largest |rate - 1|, ppm, the reading error included.
    pub max_ppm: f64,
    /// The longest window, s.
    pub longest_s: f64,
}

/// `chronyc -c tracking`, the fields K59's drift reads.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Tracking {
    pub source: String,
    /// The reference the clock is disciplined against.
    pub reference: String,
    pub stratum: u32,
    /// The oscillator's own rate error chrony corrects, ppm.
    pub frequency_ppm: f64,
    /// The rate error left after correction, ppm.
    pub residual_ppm: f64,
    /// chrony's bound on the error of that estimate, ppm.
    pub skew_ppm: f64,
    pub leap: String,
}

impl Tracking {
    /// The error of chrony's frequency correction, ppm: what is left after
    /// it, and the error of that estimate. Slewing is not in it.
    pub fn frequency_error_ppm(&self) -> f64 {
        self.residual_ppm.abs() + self.skew_ppm
    }

    /// The most the clock gains or loses against real time, ppm, while
    /// chrony slews at its limit.
    pub fn drift_ppm(&self, slew: &SlewLimit) -> f64 {
        both_ppm(self.frequency_error_ppm(), slew.max_ppm)
    }

    /// The most the clock's rate differs from one nothing adjusts (a
    /// thread's CPU time), ppm: the frequency correction, and the slew.
    pub fn cost_skew_ppm(&self, slew: &SlewLimit) -> f64 {
        both_ppm(self.frequency_ppm.abs() + self.skew_ppm, slew.max_ppm)
    }
}

/// Two rate errors at once, ppm: (1 + a)(1 + b) - 1.
fn both_ppm(a: f64, b: f64) -> f64 {
    a + b + a * b / 1e6
}

/// Watches `CLOCK_MONOTONIC` against `CLOCK_MONOTONIC_RAW`.
#[derive(Debug, Default)]
pub struct RateWatch {
    last: Option<Pair>,
    seen: RateSeen,
}

/// The two clocks read together, ns: the monotonic one before and after.
#[derive(Debug, Clone, Copy)]
struct Pair {
    before: u64,
    raw: u64,
    after: u64,
}

impl RateWatch {
    /// A window shorter than this is not closed: the reading error would
    /// weigh too much in it. Just under the caller's second, whose ticks
    /// are not exactly a second apart.
    const WINDOW_NS: u64 = 900_000_000;

    /// Read the clocks; call about once a second.
    pub fn sample(&mut self) {
        // The tightest of a few, since the thread may be preempted between
        // two reads.
        let pair = (0..5)
            .filter_map(|_| {
                Some(Pair {
                    before: clock_ns(libc::CLOCK_MONOTONIC)?,
                    raw: clock_ns(libc::CLOCK_MONOTONIC_RAW)?,
                    after: clock_ns(libc::CLOCK_MONOTONIC)?,
                })
            })
            .min_by_key(|p| p.after - p.before);
        if let Some(p) = pair {
            self.observe(p);
        }
    }

    fn observe(&mut self, now: Pair) {
        let Some(last) = self.last else {
            self.last = Some(now);
            return;
        };
        let raw = now.raw.saturating_sub(last.raw);
        if raw < Self::WINDOW_NS {
            return;
        }
        // The monotonic clock moved by at least `least` and at most `most`.
        let most = (now.after - last.before) as f64;
        let least = now.before.saturating_sub(last.after) as f64;
        let raw = raw as f64;
        let ppm = ((most - raw).max(raw - least) / raw * 1e6).max(0.0);
        self.seen.windows += 1;
        self.seen.max_ppm = self.seen.max_ppm.max(ppm);
        self.seen.longest_s = self.seen.longest_s.max(raw / 1e9);
        self.last = Some(now);
    }

    /// What the run showed; `None` where no window closed.
    pub fn seen(&self) -> Option<RateSeen> {
        (self.seen.windows > 0).then(|| self.seen.clone())
    }
}

fn clock_ns(clock: libc::clockid_t) -> Option<u64> {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: a valid out-pointer.
    (unsafe { libc::clock_gettime(clock, &mut ts) } == 0)
        .then(|| ts.tv_sec as u64 * 1_000_000_000 + ts.tv_nsec as u64)
}

/// The running chronyd's slew limit: its command line names its
/// configuration, and the configuration its `maxslewrate`.
fn slew_limit() -> Result<SlewLimit, String> {
    let (pid, args) = glob::glob("/proc/[0-9]*/cmdline")
        .map_err(|e| e.to_string())?
        .flatten()
        .filter_map(|p| {
            let args: Vec<String> = String::from_utf8_lossy(&std::fs::read(&p).ok()?)
                .split_terminator('\0')
                .map(str::to_string)
                .collect();
            let pid: u32 = p.parent()?.file_name()?.to_str()?.parse().ok()?;
            (Path::new(args.first()?).file_name()? == "chronyd").then_some((pid, args))
        })
        .min_by_key(|(pid, _)| *pid)
        .ok_or("no chronyd process is visible here, so its configuration is unknown")?;
    let started = std::fs::read_to_string("/proc/stat")
        .ok()
        .and_then(|s| {
            let boot: u64 = s
                .lines()
                .find_map(|l| l.strip_prefix("btime "))?
                .trim()
                .parse()
                .ok()?;
            // SAFETY: no pointer is passed.
            let hz = u64::try_from(unsafe { libc::sysconf(libc::_SC_CLK_TCK) }).ok()?;
            Some(boot + crate::sched::proc_start_time(pid)? / hz)
        })
        .ok_or("chronyd's start time is not readable")?;
    limit_of(&args[1..], started)
}

/// The slew limit of a chronyd run with `args` since `started` (s since the
/// epoch).
fn limit_of(args: &[String], started: u64) -> Result<SlewLimit, String> {
    let mut file = None;
    let mut directives = Vec::new();
    let mut it = args.iter();
    while let Some(a) = it.next() {
        match a.as_str() {
            "-f" => file = it.next().map(PathBuf::from),
            "-x" => return Err("chronyd runs with -x: it does not control this clock".into()),
            // Options that take a value (chronyd(8)).
            "-F" | "-L" | "-l" | "-P" | "-t" | "-u" => {
                it.next();
            }
            _ if a.starts_with("-f") => file = Some(PathBuf::from(&a[2..])),
            _ if a.starts_with('-') => {}
            _ => directives.push(a.as_str()),
        }
    }
    let mut stated = Vec::new();
    // Directives on the command line replace the file.
    if !directives.is_empty() {
        read_directives(
            &directives.join("\n"),
            "chronyd's command line",
            started,
            &mut stated,
            0,
        )?;
    } else {
        let files: Vec<PathBuf> = match file {
            Some(f) => vec![f],
            // The compiled-in default differs by distribution.
            None => ["/etc/chrony/chrony.conf", "/etc/chrony.conf"]
                .iter()
                .map(PathBuf::from)
                .filter(|p| p.exists())
                .collect(),
        };
        if files.is_empty() {
            return Err("chronyd's configuration file was not found".into());
        }
        for f in files {
            read_config(&f, started, &mut stated, 0)?;
        }
    }
    // The last directive is the one chronyd keeps. Which file it reads last
    // is its own affair, so the largest stated is taken.
    Ok(stated
        .into_iter()
        .max_by(|a: &SlewLimit, b| a.max_ppm.total_cmp(&b.max_ppm))
        .unwrap_or_else(|| SlewLimit {
            max_ppm: DEFAULT_MAX_SLEW_PPM,
            by: "chrony's default maxslewrate (its configuration states none)".into(),
        }))
}

fn read_config(
    path: &Path,
    started: u64,
    stated: &mut Vec<SlewLimit>,
    depth: u32,
) -> Result<(), String> {
    let unread = |e: std::io::Error| format!("{}: {e}", path.display());
    let text = std::fs::read_to_string(path).map_err(unread)?;
    let changed = std::fs::metadata(path)
        .and_then(|m| m.modified())
        .map_err(unread)?
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_secs());
    if changed > started {
        return Err(format!(
            "{} changed after chronyd started, so chronyd may run with another limit: restart it",
            path.display()
        ));
    }
    read_directives(&text, &path.display().to_string(), started, stated, depth)
}

/// The `maxslewrate` lines of a configuration, the files it includes read
/// too.
fn read_directives(
    text: &str,
    name: &str,
    started: u64,
    stated: &mut Vec<SlewLimit>,
    depth: u32,
) -> Result<(), String> {
    if depth > 10 {
        return Err(format!("{name}: its includes nest too deep"));
    }
    for (i, line) in text.lines().enumerate() {
        let line = line.trim();
        if line.starts_with(['!', ';', '#', '%']) {
            continue;
        }
        let mut words = line.split_whitespace();
        let Some(key) = words.next() else { continue };
        match key.to_ascii_lowercase().as_str() {
            "maxslewrate" => {
                let max_ppm = words
                    .next()
                    .and_then(|v| v.parse::<f64>().ok())
                    .filter(|v| v.is_finite() && *v >= 0.0)
                    .ok_or_else(|| format!("{name}:{}: `{line}` is not a rate", i + 1))?;
                stated.push(SlewLimit {
                    max_ppm,
                    by: format!("maxslewrate {max_ppm}, {name}:{}", i + 1),
                });
            }
            "include" => {
                for w in words {
                    for f in files_of(w)? {
                        read_config(&f, started, stated, depth + 1)?;
                    }
                }
            }
            "confdir" => {
                for w in words {
                    for f in files_of(&format!("{w}/*.conf"))? {
                        read_config(&f, started, stated, depth + 1)?;
                    }
                }
            }
            _ => {}
        }
    }
    Ok(())
}

/// The files a pattern names. A directory that cannot be listed is an
/// error: a limit in it would go unseen.
fn files_of(pattern: &str) -> Result<Vec<PathBuf>, String> {
    glob::glob(pattern)
        .map_err(|e| format!("{pattern}: {e}"))?
        .map(|f| f.map_err(|e| e.to_string()))
        .collect()
}

/// Parse one line of `chronyc -c tracking`. `None` unless synchronised
/// (leap status `Normal`, a stratum above 0).
pub fn parse_chrony(csv: &str) -> Result<Tracking, String> {
    let f: Vec<&str> = csv.trim().split(',').collect();
    if f.len() < 14 {
        return Err(format!(
            "chronyc tracking printed {} fields, not 14",
            f.len()
        ));
    }
    let num = |i: usize| {
        f[i].trim()
            .parse::<f64>()
            .map_err(|_| format!("chronyc tracking field {i} is not a number: {}", f[i]))
    };
    let t = Tracking {
        source: "chrony".into(),
        reference: f[1].trim().to_string(),
        stratum: f[2].trim().parse().unwrap_or(0),
        frequency_ppm: num(7)?,
        residual_ppm: num(8)?,
        skew_ppm: num(9)?,
        leap: f[13].trim().to_string(),
    };
    if t.leap != "Normal" || t.stratum == 0 {
        return Err(format!(
            "chrony is not synchronised (leap status {}, stratum {})",
            t.leap, t.stratum
        ));
    }
    Ok(t)
}

/// The clock facts of this host, now, with the rate the run showed.
pub fn read(rate: Option<RateSeen>) -> ClockFacts {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: a valid out-pointer.
    let res = (unsafe { libc::clock_getres(libc::CLOCK_MONOTONIC, &mut ts) } == 0)
        .then(|| ts.tv_sec as u64 * 1_000_000_000 + ts.tv_nsec as u64);
    let chrony = std::process::Command::new("timeout")
        .args(["2", "chronyc", "-c", "tracking"])
        .output();
    let (tracking, tracking_unread) = match chrony {
        Ok(out) if out.status.success() => {
            match parse_chrony(&String::from_utf8_lossy(&out.stdout)) {
                Ok(t) => (Some(t), None),
                Err(why) => (None, Some(why)),
            }
        }
        Ok(_) => (
            None,
            Some("chronyc tracking failed: no chrony daemon to ask".into()),
        ),
        Err(e) => (None, Some(format!("chronyc not run: {e}"))),
    };
    let (slew, slew_unread) = match tracking.is_some().then(slew_limit) {
        Some(Ok(l)) => (Some(l), None),
        Some(Err(why)) => (None, Some(why)),
        None => (None, None),
    };
    ClockFacts {
        format: 2,
        monotonic_res_ns: res,
        tracking,
        tracking_unread,
        slew,
        slew_unread,
        rate,
    }
}

/// Write [`read`] to `dir/clock.json`.
pub fn write(dir: &Path, rate: Option<RateSeen>) -> std::io::Result<()> {
    std::fs::create_dir_all(dir)?;
    std::fs::write(dir.join(FILE_NAME), serde_json::to_vec_pretty(&read(rate))?)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A synchronised chrony's line gives the residual and skew; an
    /// unsynchronised one gives no drift, saying why.
    #[test]
    fn chrony_tracking_gives_a_drift_only_when_synchronised() {
        let line = "3A736D03,58.115.109.3,2,1798571822.993090218,-0.000140580,0.000126386,\
                    0.000809220,-6.448,-0.038,0.493,0.005395255,0.001478747,1027.0,Normal";
        let t = parse_chrony(line).unwrap();
        assert_eq!(t.reference, "58.115.109.3");
        assert!((t.frequency_error_ppm() - 0.531).abs() < 1e-9);
        // #707: slewing is in the drift, and the correction itself in the
        // difference from a clock nothing adjusts.
        let slew = SlewLimit {
            max_ppm: 500.0,
            by: "x".into(),
        };
        assert!((t.drift_ppm(&slew) - 500.5312655).abs() < 1e-7);
        assert!((t.cost_skew_ppm(&slew) - 506.9444705).abs() < 1e-7);
        let unsynced = line.replace("Normal", "Not synchronised");
        assert!(
            parse_chrony(&unsynced)
                .unwrap_err()
                .contains("not synchronised")
        );
        assert!(parse_chrony("1,2,3").is_err());
    }

    /// The granularity is read on any Linux host.
    #[test]
    fn the_monotonic_clock_has_a_granularity() {
        let f = read(None);
        assert!(f.monotonic_res_ns.is_some_and(|ns| ns > 0));
        assert!(f.tracking.is_some() != f.tracking_unread.is_some());
    }

    /// The limit chronyd runs with, from the configuration its command line
    /// names; never a number where that configuration is not known.
    #[test]
    fn the_slew_limit_is_the_daemons() {
        let dir = tempfile::TempDir::new().unwrap();
        let write = |name: &str, text: &str| {
            let p = dir.path().join(name);
            std::fs::create_dir_all(p.parent().unwrap()).unwrap();
            std::fs::write(&p, text).unwrap();
            p.display().to_string()
        };
        let later = u64::MAX;
        let args = |a: &[&str]| a.iter().map(|s| s.to_string()).collect::<Vec<_>>();

        let plain = write("plain.conf", "# maxslewrate 1\npool x iburst\n");
        let l = limit_of(&args(&["-F", "1", "-f", &plain]), later).unwrap();
        assert!(l.max_ppm > 83333.333, "{l:?}");
        assert!(l.by.contains("default"), "{l:?}");

        write("conf.d/rt.conf", "  MaxSlewRate 500\n");
        write("conf.d/ignored.txt", "maxslewrate 9000\n");
        let d = dir.path().display();
        let conf = write("chrony.conf", &format!("confdir {d}/conf.d\n"));
        let l = limit_of(&args(&["-f", &conf]), later).unwrap();
        assert_eq!(l.max_ppm, 500.0);
        assert!(l.by.ends_with("conf.d/rt.conf:1"), "{l:?}");
        let inc = write(
            "inc.conf",
            &format!("maxslewrate 100\ninclude {d}/conf.d/*.conf\n"),
        );
        assert_eq!(
            limit_of(&args(&["-f", &inc]), later).unwrap().max_ppm,
            500.0
        );
        // On the command line, directives replace the file.
        let l = limit_of(&args(&["server x", "maxslewrate 700"]), later).unwrap();
        assert_eq!(l.max_ppm, 700.0);

        for (a, started, why) in [
            (args(&["-x", "-f", &conf]), later, "does not control"),
            (args(&["-f", &conf]), 1, "changed after chronyd started"),
            (args(&["-f", "/nonexistent/c"]), later, "/nonexistent/c"),
            (args(&["maxslewrate fast"]), later, "not a rate"),
        ] {
            let e = limit_of(&a, started).unwrap_err();
            assert!(e.contains(why), "{e}");
        }
    }

    /// A slewed second shows in the largest rate, the reading error with it;
    /// a window under a second is not closed.
    #[test]
    fn the_rate_watch_keeps_the_largest_window() {
        let at = |mono: u64, raw: u64| Pair {
            before: mono,
            raw,
            after: mono + 100,
        };
        let s = 1_000_000_000;
        let mut w = RateWatch::default();
        w.observe(at(0, 0));
        assert_eq!(w.seen(), None);
        w.observe(at(s / 2, s / 2));
        assert_eq!(w.seen(), None, "half a second is no window");
        w.observe(at(s, s));
        w.observe(at(2 * s - 500_000, 2 * s)); // 500 ppm slow
        w.observe(at(3 * s - 500_000, 3 * s));
        let seen = w.seen().unwrap();
        assert_eq!(seen.windows, 3);
        assert!((seen.max_ppm - 500.1).abs() < 1e-6, "{seen:?}");

        // The host's own clocks.
        let mut w = RateWatch::default();
        w.sample();
        std::thread::sleep(std::time::Duration::from_millis(1020));
        w.sample();
        assert!(w.seen().unwrap().max_ppm < 110_000.0);
    }
}
