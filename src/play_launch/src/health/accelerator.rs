//! What the host's accelerators (GPU, DLA) do beside a real-time plan
//! (#714): the premises a certificate for an accelerator segment will rest
//! on, read from sysfs and procfs, unprivileged. Nothing here is hooked into
//! the driver; a segment's own timing and the contexts it creates are the
//! preload library's (a later change).
//!
//! - **Clocks locked.** An accelerator whose devfreq minimum and maximum
//!   differ can change speed under a segment, and one whose current frequency
//!   drops below its maximum (a power cap, a thermal limit) ran slower than it
//!   was measured at. Each device's frequencies are read every audit; the
//!   lowest current frequency seen is kept for the run.
//! - **No foreign clients.** A process outside the launch that holds an
//!   accelerator's device file open (a display server, rviz, another
//!   workload) shares the device with the plan. Every process's open files
//!   are read; one whose files cannot be read (another user's, without
//!   privilege) makes the reading not known, never clean.
//!
//! Both are evidence only until ros-contract states a resource (ros-contract
//! #253): no bound rests on them yet.

use super::{
    Condition, Severity, Subject,
    premises::{Premise, Status},
};
use serde::Serialize;
use std::{
    collections::{BTreeMap, BTreeSet},
    path::Path,
};

/// One accelerator's frequency controls, from `/sys/class/devfreq/<name>`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Device {
    pub name: String,
    pub min_hz: Option<u64>,
    pub max_hz: Option<u64>,
    pub cur_hz: Option<u64>,
    pub governor: Option<String>,
}

impl Device {
    /// Locked: its minimum and maximum are one frequency.
    pub fn locked(&self) -> Option<bool> {
        Some(self.min_hz? == self.max_hz?)
    }
}

/// A process holding an accelerator's device file open.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Serialize)]
pub struct Holder {
    pub pid: u32,
    pub comm: String,
    pub file: String,
}

/// One reading of the host.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Reading {
    pub devices: Vec<Device>,
    pub holders: Vec<Holder>,
    /// Processes whose open files could not be read.
    pub unreadable: u32,
}

/// A devfreq device that is an accelerator: NVIDIA's integrated GPUs and
/// DLAs by their device names (Orin `17000000.ga10b`, Xavier
/// `17000000.gv11b`, TX2 `17000000.gp10b`), or any name holding `gpu`.
fn is_accelerator(name: &str) -> bool {
    let n = name.to_ascii_lowercase();
    ["gpu", "ga10b", "gv11b", "gp10b", "gm20b", "nvdla", "dla"]
        .iter()
        .any(|k| n.contains(k))
}

/// A device file of an accelerator: Tegra's nvgpu and nvhost nodes, and the
/// desktop NVIDIA driver's.
pub fn is_device_file(path: &str) -> bool {
    path.starts_with("/dev/nvgpu/")
        || path.starts_with("/dev/nvhost-gpu")
        || path.starts_with("/dev/nvhost-ctrl-gpu")
        || path.starts_with("/dev/nvhost-as-gpu")
        || path.starts_with("/dev/nvhost-nvdla")
        || path.starts_with("/dev/nvidia")
}

/// The accelerators' frequency controls under `root` (`/` but in tests).
pub fn devices(root: &Path) -> Vec<Device> {
    let base = root.join("sys/class/devfreq");
    let Ok(dir) = std::fs::read_dir(&base) else {
        return Vec::new();
    };
    let mut names: Vec<String> = dir
        .flatten()
        .filter_map(|e| e.file_name().into_string().ok())
        .filter(|n| is_accelerator(n))
        .collect();
    names.sort();
    names
        .into_iter()
        .map(|name| {
            let get = |f: &str| std::fs::read_to_string(base.join(&name).join(f)).ok();
            let hz = |f: &str| get(f).and_then(|s| s.trim().parse().ok());
            Device {
                min_hz: hz("min_freq"),
                max_hz: hz("max_freq"),
                cur_hz: hz("cur_freq"),
                governor: get("governor").map(|s| s.trim().to_string()),
                name,
            }
        })
        .collect()
}

/// Every process holding an accelerator's device file, and how many
/// processes' files could not be read.
fn holders(root: &Path) -> (Vec<Holder>, u32) {
    let mut out = Vec::new();
    let mut unreadable = 0;
    let Ok(proc_dir) = std::fs::read_dir(root.join("proc")) else {
        return (out, 0);
    };
    for e in proc_dir.flatten() {
        let Some(pid) = e.file_name().to_str().and_then(|s| s.parse::<u32>().ok()) else {
            continue;
        };
        let fds = match std::fs::read_dir(e.path().join("fd")) {
            Ok(d) => d,
            // It exited: nothing to say of it.
            Err(err) if err.kind() == std::io::ErrorKind::NotFound => continue,
            Err(_) => {
                unreadable += 1;
                continue;
            }
        };
        let mut files = BTreeSet::new();
        for fd in fds.flatten() {
            if let Ok(target) = std::fs::read_link(fd.path()) {
                let t = target.to_string_lossy();
                // A test root's links point into it.
                let t = t
                    .strip_prefix(root.to_string_lossy().trim_end_matches('/'))
                    .unwrap_or(&t)
                    .to_string();
                if is_device_file(&t) {
                    files.insert(t);
                }
            }
        }
        if files.is_empty() {
            continue;
        }
        let comm = std::fs::read_to_string(e.path().join("comm"))
            .map(|s| s.trim().to_string())
            .unwrap_or_default();
        for file in files {
            out.push(Holder {
                pid,
                comm: comm.clone(),
                file,
            });
        }
    }
    out.sort();
    (out, unreadable)
}

/// Whether the host under `root` has an accelerator: an accelerator's
/// devfreq node, or a device node of one.
pub fn present(root: &Path) -> bool {
    !devices(root).is_empty() || has_device_node(root)
}

fn has_device_node(root: &Path) -> bool {
    [
        "dev/nvgpu",
        "dev/nvhost-gpu",
        "dev/nvidia0",
        "dev/nvidiactl",
    ]
    .iter()
    .any(|p| root.join(p).exists())
}

/// Read the host under `root`. Empty where it has no accelerator.
pub fn read(root: &Path) -> Reading {
    let devices = devices(root);
    if devices.is_empty() && !has_device_node(root) {
        return Reading::default();
    }
    let (holders, unreadable) = holders(root);
    Reading {
        devices,
        holders,
        unreadable,
    }
}

/// The parent of `pid` under `root`, from its `stat`.
pub fn parent(root: &Path, pid: u32) -> Option<u32> {
    let stat = std::fs::read_to_string(root.join(format!("proc/{pid}/stat"))).ok()?;
    // pid (comm) state ppid ...: the comm may hold spaces and parentheses.
    let rest = &stat[stat.rfind(')')? + 1..];
    rest.split_whitespace().nth(1)?.parse().ok()
}

/// The holders that are not the launch's: neither a member process nor one
/// of its descendants. `parent` gives a process's parent.
pub fn foreign<'a>(
    reading: &'a Reading,
    members: &BTreeSet<u32>,
    parent: impl Fn(u32) -> Option<u32>,
) -> Vec<&'a Holder> {
    let ours = |mut pid: u32| {
        for _ in 0..64 {
            if members.contains(&pid) {
                return true;
            }
            match parent(pid) {
                Some(p) if p > 1 && p != pid => pid = p,
                _ => return false,
            }
        }
        false
    };
    reading.holders.iter().filter(|h| !ours(h.pid)).collect()
}

/// What the run has seen, over its audits.
#[derive(Debug, Clone, Default)]
pub struct Watch {
    pub readings: u64,
    /// Per device: the reading of it last seen (the first unlocked one, once
    /// one was), and the lowest current frequency seen.
    pub devices: BTreeMap<String, (Device, Option<u64>)>,
    /// Every foreign holder seen, by (pid, command), with its files.
    pub foreign: BTreeMap<(u32, String), BTreeSet<String>>,
    /// Audits in which some process's files could not be read.
    pub unreadable_readings: u64,
}

impl Watch {
    pub fn observe(&mut self, r: &Reading, foreign: &[&Holder]) {
        if r.devices.is_empty() && r.holders.is_empty() && r.unreadable == 0 {
            return;
        }
        self.readings += 1;
        for d in &r.devices {
            let e = self
                .devices
                .entry(d.name.clone())
                .or_insert_with(|| (d.clone(), d.cur_hz));
            e.1 = match (e.1, d.cur_hz) {
                (Some(a), Some(b)) => Some(a.min(b)),
                (a, b) => a.or(b),
            };
            // An unlocked reading is kept for the run: the premise is judged
            // over the whole window, not on the last look.
            if e.0.locked() != Some(false) {
                e.0 = d.clone();
            }
        }
        for h in foreign {
            self.foreign
                .entry((h.pid, h.comm.clone()))
                .or_default()
                .insert(h.file.clone());
        }
        if r.unreadable > 0 {
            self.unreadable_readings += 1;
        }
    }

    /// A device's clocks: held where locked and never below its maximum,
    /// failed where unlocked or seen below it, not known where unreadable.
    fn clock_state(d: &Device, lowest: Option<u64>) -> (Status, String) {
        let mhz = |hz: u64| format!("{} MHz", hz / 1_000_000);
        match (d.locked(), d.max_hz, lowest) {
            (None, _, _) | (_, None, _) => (
                Status::Unknown,
                format!(
                    "{}: its minimum and maximum frequency could not be read",
                    d.name
                ),
            ),
            (Some(false), Some(max), _) => (
                Status::Failed,
                format!(
                    "{}: not locked, from {} to {} (governor {})",
                    d.name,
                    d.min_hz.map_or("?".into(), mhz),
                    mhz(max),
                    d.governor.as_deref().unwrap_or("?")
                ),
            ),
            (Some(true), Some(max), Some(low)) if low < max => (
                Status::Failed,
                format!(
                    "{}: locked at {}, and seen at {} (a power or thermal cap)",
                    d.name,
                    mhz(max),
                    mhz(low)
                ),
            ),
            (Some(true), Some(max), Some(_)) => {
                (Status::Held, format!("{}: locked at {}", d.name, mhz(max)))
            }
            (Some(true), Some(max), None) => (
                Status::Unknown,
                format!(
                    "{}: locked at {}, and its current frequency could not be read",
                    d.name,
                    mhz(max)
                ),
            ),
        }
    }

    /// The two premises, once the host was seen to have an accelerator.
    pub fn premises(&self) -> Vec<Premise> {
        if self.readings == 0 {
            return Vec::new();
        }
        let mut out = Vec::new();
        if !self.devices.is_empty() {
            let states: Vec<(Status, String)> = self
                .devices
                .values()
                .map(|(d, low)| Self::clock_state(d, *low))
                .collect();
            let status = worst(states.iter().map(|(s, _)| *s));
            let detail = states
                .iter()
                .map(|(_, t)| t.as_str())
                .collect::<Vec<_>>()
                .join("; ");
            out.push(super::premises::evidence(
                ACCELERATOR_CLOCKS,
                status,
                detail,
            ));
        }
        let (status, detail) = if !self.foreign.is_empty() {
            (
                Status::Failed,
                format!(
                    "held open by processes outside the launch: {}",
                    self.foreign_text()
                ),
            )
        } else if self.unreadable_readings > 0 {
            (
                Status::Unknown,
                "some processes' open files could not be read (another user's, without \
                 privilege), so whether any of them holds an accelerator is not known"
                    .to_string(),
            )
        } else {
            (
                Status::Held,
                format!(
                    "no process outside the launch held an accelerator's device file over \
                     {} readings",
                    self.readings
                ),
            )
        };
        out.push(super::premises::evidence(
            ACCELERATOR_EXCLUSIVE,
            status,
            detail,
        ));
        out
    }

    fn foreign_text(&self) -> String {
        self.foreign
            .iter()
            .map(|((pid, comm), files)| {
                format!(
                    "{comm} (pid {pid}: {})",
                    files.iter().cloned().collect::<Vec<_>>().join(", ")
                )
            })
            .collect::<Vec<_>>()
            .join(", ")
    }

    /// Health issues: a device not locked or slowed, and a foreign holder.
    /// Warnings where the plan has real-time work, else information.
    pub fn conditions(&self, real_time: bool) -> Vec<Condition> {
        let severity = if real_time {
            Severity::Warning
        } else {
            Severity::Info
        };
        let mut out = Vec::new();
        for (d, low) in self.devices.values() {
            let (status, text) = Self::clock_state(d, *low);
            if status == Status::Failed {
                out.push(Condition {
                    key: format!("gpu_clocks:{}", d.name),
                    kind: "gpu_clocks",
                    severity,
                    subject: Subject {
                        kind: "host",
                        name: d.name.clone(),
                    },
                    title: format!("accelerator {} does not run at one fixed speed", d.name),
                    detail: format!(
                        "{text}. A segment measured at one speed can run longer at another. \
                         Lock it (on Jetson, `sudo jetson_clocks`) and keep it under its \
                         power and thermal limits"
                    ),
                    link: None,
                });
            }
        }
        for ((pid, comm), files) in &self.foreign {
            out.push(Condition {
                key: format!("gpu_foreign_client:{pid}"),
                kind: "gpu_foreign_client",
                severity,
                subject: Subject {
                    kind: "host",
                    name: format!("{comm} (pid {pid})"),
                },
                title: format!("{comm} shares an accelerator with the launch"),
                detail: format!(
                    "{comm} (pid {pid}) is not part of the launch and holds {} open: it can \
                     run work on the device between the launch's segments",
                    files.iter().cloned().collect::<Vec<_>>().join(", ")
                ),
                link: None,
            });
        }
        out
    }
}

/// A GPU context created after startup completed: it disturbed running GPU
/// work (about 100 ms on Orin, Bakita and Anderson, RTAS 2024). One issue per
/// process and device, a warning.
pub fn context_conditions(
    gpu: &BTreeMap<String, crate::interception::gpu::GpuProcess>,
) -> Vec<Condition> {
    let mut out = Vec::new();
    for (process, p) in gpu {
        for c in &p.contexts {
            let Some(ms) = c.after_startup_ms else {
                continue;
            };
            out.push(Condition {
                key: format!("gpu_context_late:{process}:{}", c.device),
                kind: "gpu_context_late",
                severity: Severity::Warning,
                subject: Subject {
                    kind: "member",
                    name: process.clone(),
                },
                title: format!("{process} created a GPU context after startup"),
                detail: format!(
                    "{process} created a {} GPU context on device {} {ms} ms after startup \
                     completed (thread {}). Creating a context disturbs work already running \
                     on the device, by about 100 ms on Orin. Create every context during \
                     startup, for example by initialising CUDA in the node's constructor",
                    c.kind, c.device, c.tid
                ),
                link: None,
            });
        }
    }
    out
}

/// `accelerator_contexts`: every GPU context created before startup
/// completed. Nothing where no process reported (the library was not
/// preloaded, or nothing used the GPU); not known before startup completes.
pub fn context_premise(
    gpu: &BTreeMap<String, crate::interception::gpu::GpuProcess>,
    startup_complete: bool,
) -> Option<Premise> {
    let contexts: Vec<(&String, &crate::interception::gpu::GpuContext)> = gpu
        .iter()
        .flat_map(|(n, p)| p.contexts.iter().map(move |c| (n, c)))
        .collect();
    if contexts.is_empty() {
        return None;
    }
    let late: Vec<String> = contexts
        .iter()
        .filter_map(|(n, c)| {
            c.after_startup_ms
                .map(|ms| format!("{n} (device {}, {ms} ms after)", c.device))
        })
        .collect();
    let (status, detail) = if !late.is_empty() {
        (
            Status::Failed,
            format!(
                "GPU contexts created after startup completed: {}",
                late.join(", ")
            ),
        )
    } else if !startup_complete {
        (
            Status::Unknown,
            "startup has not completed, so a context may still be created after it".into(),
        )
    } else {
        (
            Status::Held,
            format!(
                "all {} GPU contexts were created before startup completed",
                contexts.len()
            ),
        )
    };
    Some(super::premises::evidence(
        ACCELERATOR_CONTEXTS,
        status,
        detail,
    ))
}

/// `premises.json`'s names.
pub const ACCELERATOR_CLOCKS: &str = "accelerator_clocks";
pub const ACCELERATOR_EXCLUSIVE: &str = "accelerator_exclusive";
pub const ACCELERATOR_CONTEXTS: &str = "accelerator_contexts";

fn worst(s: impl Iterator<Item = Status>) -> Status {
    let mut out = Status::Held;
    for x in s {
        out = match (out, x) {
            (Status::Failed, _) | (_, Status::Failed) => Status::Failed,
            (Status::Unknown, _) | (_, Status::Unknown) => Status::Unknown,
            _ => Status::Held,
        };
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn root() -> tempfile::TempDir {
        tempfile::tempdir().unwrap()
    }

    fn write(root: &Path, path: &str, text: &str) {
        let p = root.join(path);
        std::fs::create_dir_all(p.parent().unwrap()).unwrap();
        std::fs::write(p, text).unwrap();
    }

    fn gpu(root: &Path, min: u64, max: u64, cur: u64) {
        let d = "sys/class/devfreq/17000000.ga10b";
        write(root, &format!("{d}/min_freq"), &format!("{min}\n"));
        write(root, &format!("{d}/max_freq"), &format!("{max}\n"));
        write(root, &format!("{d}/cur_freq"), &format!("{cur}\n"));
        write(root, &format!("{d}/governor"), "nvhost_podgov\n");
        // A CPU's devfreq is no accelerator.
        write(root, "sys/class/devfreq/cpufreq-dmc/max_freq", "1\n");
    }

    /// A process with `comm` whose fd 3 points at `file` under the root.
    fn process(root: &Path, pid: u32, ppid: u32, comm: &str, file: &str) {
        write(root, &format!("proc/{pid}/comm"), &format!("{comm}\n"));
        write(
            root,
            &format!("proc/{pid}/stat"),
            &format!("{pid} ({comm}) S {ppid} 0 0"),
        );
        let fd = root.join(format!("proc/{pid}/fd"));
        std::fs::create_dir_all(&fd).unwrap();
        let target = root.join(file.trim_start_matches('/'));
        std::fs::create_dir_all(target.parent().unwrap()).unwrap();
        std::fs::write(&target, "").unwrap();
        std::os::unix::fs::symlink(&target, fd.join("3")).unwrap();
    }

    /// #714: clocks locked and never slowed hold; unlocked fails; locked but
    /// seen below its maximum fails; unreadable is not known. Only the
    /// accelerator's devfreq is read, never a CPU's.
    #[test]
    fn an_accelerator_s_clocks_hold_only_locked_and_at_speed() {
        let r = root();
        gpu(r.path(), 1_300_000_000, 1_300_000_000, 1_300_000_000);
        let read1 = read(r.path());
        assert_eq!(read1.devices.len(), 1, "{:?}", read1.devices);
        assert_eq!(read1.devices[0].name, "17000000.ga10b");
        let mut w = Watch::default();
        w.observe(&read1, &[]);
        let p = w.premises();
        assert_eq!(p[0].premise, ACCELERATOR_CLOCKS);
        assert_eq!(p[0].status, Status::Held, "{}", p[0].detail);
        assert!(w.conditions(true).is_empty());

        // Slowed once by a cap: failed for the run, even once back.
        gpu(r.path(), 1_300_000_000, 1_300_000_000, 624_750_000);
        w.observe(&read(r.path()), &[]);
        gpu(r.path(), 1_300_000_000, 1_300_000_000, 1_300_000_000);
        w.observe(&read(r.path()), &[]);
        let p = w.premises();
        assert_eq!(p[0].status, Status::Failed);
        assert!(p[0].detail.contains("seen at 624 MHz"), "{}", p[0].detail);
        let c = w.conditions(true);
        assert_eq!(c.len(), 1);
        assert_eq!(c[0].kind, "gpu_clocks");
        assert!(matches!(c[0].severity, Severity::Warning));
        assert!(matches!(w.conditions(false)[0].severity, Severity::Info));

        let r = root();
        gpu(r.path(), 306_000_000, 1_300_000_000, 1_300_000_000);
        let mut w = Watch::default();
        w.observe(&read(r.path()), &[]);
        let p = w.premises();
        assert_eq!(p[0].status, Status::Failed);
        assert!(
            p[0].detail.contains("not locked, from 306 MHz to 1300 MHz"),
            "{}",
            p[0].detail
        );
        // Locked later: still failed for the run, naming the unlocked range.
        gpu(r.path(), 1_300_000_000, 1_300_000_000, 1_300_000_000);
        w.observe(&read(r.path()), &[]);
        let p = w.premises();
        assert_eq!(p[0].status, Status::Failed);
        assert!(p[0].detail.contains("from 306 MHz"), "{}", p[0].detail);

        let r = root();
        write(r.path(), "sys/class/devfreq/17000000.gv11b/cur_freq", "1\n");
        let mut w = Watch::default();
        w.observe(&read(r.path()), &[]);
        assert_eq!(w.premises()[0].status, Status::Unknown);
    }

    /// #714: a process outside the launch holding a device file fails
    /// `accelerator_exclusive` and opens an issue; a member and its
    /// descendant (an isolated container's child) do not; a host with no
    /// accelerator reads nothing. Negative control: with the member set
    /// empty, the member's own process reads as foreign.
    #[test]
    fn a_process_outside_the_launch_holding_the_device_is_foreign() {
        let r = root();
        gpu(r.path(), 1, 1, 1);
        process(r.path(), 100, 1, "component_conta", "/dev/nvgpu/igpu0/ctrl");
        process(r.path(), 101, 100, "component_node", "/dev/nvhost-gpu");
        process(r.path(), 200, 1, "rviz2", "/dev/nvhost-ctrl-gpu");
        process(r.path(), 300, 1, "bash", "/dev/null");
        let reading = read(r.path());
        assert_eq!(reading.holders.len(), 3, "{:?}", reading.holders);
        let members = BTreeSet::from([100]);
        let parent_of = |pid| parent(r.path(), pid);
        let f = foreign(&reading, &members, parent_of);
        assert_eq!(f.iter().map(|h| h.pid).collect::<Vec<_>>(), [200]);
        let mut w = Watch::default();
        w.observe(&reading, &f);
        let p = w.premises();
        let ex = p
            .iter()
            .find(|p| p.premise == ACCELERATOR_EXCLUSIVE)
            .unwrap();
        assert_eq!(ex.status, Status::Failed);
        assert!(
            ex.detail.contains("rviz2 (pid 200: /dev/nvhost-ctrl-gpu)"),
            "{}",
            ex.detail
        );
        let c = w.conditions(true);
        assert!(
            c.iter()
                .any(|c| c.kind == "gpu_foreign_client" && c.key == "gpu_foreign_client:200")
        );

        // The control: no member, and the launch's own processes are foreign.
        let none = foreign(&reading, &BTreeSet::new(), |pid| parent(r.path(), pid));
        assert_eq!(none.len(), 3);

        // Nothing foreign: held.
        let mut w = Watch::default();
        let only = foreign(&reading, &BTreeSet::from([100, 200]), |pid| {
            parent(r.path(), pid)
        });
        w.observe(&reading, &only);
        let ex = w
            .premises()
            .into_iter()
            .find(|p| p.premise == ACCELERATOR_EXCLUSIVE)
            .unwrap();
        assert_eq!(ex.status, Status::Held, "{}", ex.detail);

        // No accelerator at all: nothing read, nothing said.
        let bare = root();
        process(bare.path(), 5, 1, "x", "/dev/null");
        let reading = read(bare.path());
        assert_eq!(reading, Reading::default());
        let mut w = Watch::default();
        w.observe(&reading, &[]);
        assert!(w.premises().is_empty());
    }

    /// An unreadable process makes `accelerator_exclusive` not known, never
    /// held.
    #[test]
    fn an_unreadable_process_leaves_exclusivity_not_known() {
        let reading = Reading {
            devices: vec![],
            holders: vec![],
            unreadable: 2,
        };
        let mut w = Watch::default();
        w.observe(&reading, &[]);
        let ex = w
            .premises()
            .into_iter()
            .find(|p| p.premise == ACCELERATOR_EXCLUSIVE)
            .unwrap();
        assert_eq!(ex.status, Status::Unknown);
    }

    /// #714: a context created after startup completed opens an issue and
    /// fails `accelerator_contexts`; one before holds it; before startup
    /// completes it is not known; with no context at all nothing is said.
    #[test]
    fn a_gpu_context_after_startup_is_reported() {
        use crate::interception::gpu::{GpuContext, GpuProcess};
        let ctx = |after: Option<u64>| GpuContext {
            mono_ns: 0,
            device: 0,
            kind: "primary",
            tid: 9,
            after_startup_ms: after,
        };
        let one = |c: GpuContext| {
            BTreeMap::from([(
                "/det".to_string(),
                GpuProcess {
                    contexts: vec![c],
                    ..Default::default()
                },
            )])
        };
        let early = one(ctx(None));
        assert!(context_conditions(&early).is_empty());
        let p = context_premise(&early, true).unwrap();
        assert_eq!((p.premise, p.status), (ACCELERATOR_CONTEXTS, Status::Held));
        assert_eq!(
            context_premise(&early, false).unwrap().status,
            Status::Unknown
        );

        let late = one(ctx(Some(4200)));
        let c = context_conditions(&late);
        assert_eq!(c.len(), 1);
        assert_eq!(c[0].kind, "gpu_context_late");
        assert!(
            c[0].detail.contains("4200 ms after startup"),
            "{}",
            c[0].detail
        );
        let p = context_premise(&late, true).unwrap();
        assert_eq!(p.status, Status::Failed);
        assert!(
            p.detail.contains("/det (device 0, 4200 ms after)"),
            "{}",
            p.detail
        );

        assert!(context_premise(&BTreeMap::new(), true).is_none());
    }

    /// The parent of a process whose command holds a parenthesis and a space.
    #[test]
    fn a_parent_is_read_past_an_odd_command() {
        let r = root();
        write(r.path(), "proc/7/stat", "7 (a (b) c) S 42 7 7");
        assert_eq!(parent(r.path(), 7), Some(42));
    }
}
