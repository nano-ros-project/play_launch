//! The run's clock facts for ros-contract K59 (#583), written to
//! `interception/clock.json` at the end of a run.
//!
//! - The granularity of `CLOCK_MONOTONIC`, which the runtime monitor times
//!   windows with: `clock_getres`, a fact of this host.
//! - The clock's drift, which this host cannot observe of itself: a rate
//!   error shows only against a reference. Where chrony disciplines the
//!   clock and is synchronised, its tracking estimates the error left after
//!   correction (`Residual freq` plus `Skew`, ppm) against its reference,
//!   and that is recorded with the reference named. Where it does not, no
//!   drift is recorded, and `play_launch measure` asks for the oscillator's
//!   stated specification instead. PTP (`ptp4l`) is not read yet.

use serde::{Deserialize, Serialize};
use std::path::Path;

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
    /// The disciplined clock's drift bound, ppm: what is left after
    /// correction, and the error of that estimate.
    pub fn drift_ppm(&self) -> f64 {
        self.residual_ppm.abs() + self.skew_ppm
    }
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

/// The clock facts of this host, now.
pub fn read() -> ClockFacts {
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
    ClockFacts {
        format: 1,
        monotonic_res_ns: res,
        tracking,
        tracking_unread,
    }
}

/// Write [`read`] to `dir/clock.json`.
pub fn write(dir: &Path) -> std::io::Result<()> {
    std::fs::create_dir_all(dir)?;
    std::fs::write(dir.join(FILE_NAME), serde_json::to_vec_pretty(&read())?)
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
        assert!((t.drift_ppm() - 0.531).abs() < 1e-9);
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
        let f = read();
        assert!(f.monotonic_res_ns.is_some_and(|ns| ns > 0));
        assert!(f.tracking.is_some() != f.tracking_unread.is_some());
    }
}
