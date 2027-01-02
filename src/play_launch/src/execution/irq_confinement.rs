//! A pool's `confined` premise (#694): ros-contract's format 11 pool case
//! states that no interrupt is delivered on the pool's CPUs. This reads, for
//! every device interrupt line the kernel has, the CPUs it can run on, and
//! judges each pool play_launch pins against them, at launch and again with
//! the Health task's schedule audit, since irqbalance can move a line back
//! after a clean start.
//!
//! A pool here is what the certificate calls one: a real-time multi-threaded
//! container whose workers play_launch pins, one to each CPU of its set
//! (`pinned_workers::cpus_for`, which the resolver's `pinned_pool` mirrors).
//! Its set is the one written into the format 11 case, so `check --against`
//! finds the premise by it.
//!
//! **What counts**, as ros-contract rules it (#172, comment 8297886192;
//! main ca3f56d, and nros 241's follow-up): `confined` is about where a line
//! CAN run. The numbered lines of `/proc/interrupts` are read, every one,
//! including lines that never fired (a handler exists, so it can). Two tests,
//! either of which fails the premise:
//! - at any reading, a line's allowed mask (`smp_affinity_list`, the set the
//!   kernel may choose from; fixed for a managed line) meets two or more
//!   CPUs of the pool's set. Its effective CPU is only the current choice,
//!   and irqbalance, hotplug or a vector reassignment can move it at any
//!   time, with no charge for that in the proof;
//! - over the run, the CPUs a line was delivered to (`effective_affinity_
//!   list`) meet two or more CPUs of the set, which catches a mask rewritten
//!   between two readings.
//!
//! A line passes, and is listed for an `above` entry on CPU c, only where
//! every reading of its allowed mask meets the set in exactly {c}; one that
//! misses the set passes unlisted. An unreadable allowed mask is not known,
//! never held. The test does not depend on whether the interrupt controller
//! delivers to one CPU (x86's APIC) or several.
//!
//! The per-CPU sources (the local timer `LOC`, the IPIs `RES`, `CAL`, `TLB`,
//! ...) never fail it, each being on one CPU by nature, and are NOT covered
//! by it either: format 11 charges them nowhere else, so the certificate
//! must state each as an `above` entry on each CPU of the set. They are
//! listed here for that, never presented as covered.
//!
//! Everything read here is readable by any user. Whether a line is managed
//! (a per-queue interrupt the kernel will not move) is only in debugfs,
//! which a user usually cannot read or has not mounted: either way it is
//! unknown, never guessed from a name.

use serde::Serialize;
use std::{
    collections::{BTreeMap, BTreeSet},
    sync::Mutex,
};

/// One pool: the nodes in it (its container, for now one) and its CPUs.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Pool {
    pub members: Vec<String>,
    pub cpus: Vec<u32>,
}

/// Whether the kernel will move a line's affinity.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Managed {
    /// debugfs says `IRQD_AFFINITY_MANAGED`: it cannot be moved.
    Yes,
    No,
    /// debugfs is not mounted, or not readable: as a user, usually.
    Unknown,
}

/// A device interrupt line and the CPUs it can run on.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Line {
    pub irq: u32,
    pub name: String,
    /// Where it is delivered: `effective_affinity_list`, else
    /// `smp_affinity_list`. On x86 the APIC delivers to one CPU, so a line
    /// moves only when its affinity is rewritten (irqbalance), which only
    /// successive readings show.
    pub cpus: Vec<u32>,
    /// Where it is allowed to go: `smp_affinity_list`, the set the kernel
    /// may choose from. `None` where unreadable.
    pub allowed: Option<Vec<u32>>,
    pub managed: Managed,
}

/// One reading of the host's interrupt routing.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Reading {
    pub lines: Vec<Line>,
    /// The per-CPU sources' names (`LOC`, `RES`, ...), listed, not judged.
    pub per_cpu: Vec<String>,
    /// Whether an irqbalance process runs.
    pub irqbalance: bool,
    /// The online CPUs (`/sys/devices/system/cpu/online`).
    pub online: Vec<u32>,
}

/// How many CPUs of `set` a list meets.
fn meets(list: &[u32], set: &[u32]) -> usize {
    list.iter().filter(|c| set.contains(c)).count()
}

impl Reading {
    /// The lines that can run on two or more CPUs of `cpus`, by their
    /// allowed mask or where they are delivered: each fails `confined`.
    pub fn spanning(&self, cpus: &[u32]) -> Vec<&Line> {
        self.lines
            .iter()
            .filter(|l| {
                l.allowed.as_ref().is_some_and(|a| meets(a, cpus) >= 2) || meets(&l.cpus, cpus) >= 2
            })
            .collect()
    }

    /// The lines allowed on exactly one CPU of `cpus`: they keep `confined`,
    /// and the certificate charges each as an `above` entry on that CPU.
    pub fn pinned_in(&self, cpus: &[u32]) -> Vec<&Line> {
        self.lines
            .iter()
            .filter(|l| {
                l.allowed.as_ref().is_some_and(|a| meets(a, cpus) == 1) && meets(&l.cpus, cpus) <= 1
            })
            .collect()
    }

    /// The lines whose allowed mask could not be read: not known.
    pub fn unread(&self) -> Vec<&Line> {
        self.lines.iter().filter(|l| l.allowed.is_none()).collect()
    }
}

/// Read the host through `get`, a path relative to `/` to its text (or an
/// error), and `comms`, every process's name.
pub fn read(
    get: &dyn Fn(&str) -> std::io::Result<String>,
    comms: &dyn Fn() -> Vec<String>,
) -> Reading {
    let mut r = Reading::default();
    let Ok(table) = get("proc/interrupts") else {
        return r;
    };
    // One count per CPU column of the header.
    let columns = table
        .lines()
        .next()
        .map_or(0, |h| h.split_whitespace().count());
    for l in table.lines().skip(1) {
        let Some((head, rest)) = l.split_once(':') else {
            continue;
        };
        let head = head.trim();
        let Ok(irq) = head.parse::<u32>() else {
            if !head.is_empty() {
                r.per_cpu.push(head.to_string());
            }
            continue;
        };
        // After the per-CPU counts come the chip, the hardware number (with
        // its trigger on x86, `2-edge`; apart on Arm's GIC, `30 Level`), and
        // the handlers' names, several on a shared line.
        let words: Vec<&str> = rest.split_whitespace().collect();
        let tail = words.get(columns..).unwrap_or(&[]);
        let mut at = 2.min(tail.len());
        if tail.get(at).is_some_and(|w| matches!(*w, "Level" | "Edge")) {
            at += 1;
        }
        let name = if tail.len() > at {
            tail[at..].join(" ")
        } else {
            tail.last().copied().unwrap_or("").to_string()
        };
        let list = |f: &str| {
            let s = get(&format!("proc/irq/{irq}/{f}")).ok()?;
            super::cpuset::parse_cpu_list(s.trim()).filter(|c| !c.is_empty())
        };
        let allowed = list("smp_affinity_list");
        // The CPUs the hardware uses, else those it is allowed.
        let cpus = list("effective_affinity_list")
            .or_else(|| allowed.clone())
            .unwrap_or_default();
        let managed = match get(&format!("sys/kernel/debug/irq/irqs/{irq}")) {
            Ok(text) if text.contains("IRQD_AFFINITY_MANAGED") => Managed::Yes,
            Ok(_) => Managed::No,
            // Not mounted, or not readable: as a user, both usual.
            Err(_) => Managed::Unknown,
        };
        r.lines.push(Line {
            irq,
            name,
            cpus,
            allowed,
            managed,
        });
    }
    r.irqbalance = comms().iter().any(|c| c == "irqbalance");
    r.online = get("sys/devices/system/cpu/online")
        .ok()
        .and_then(|s| super::cpuset::parse_cpu_list(s.trim()))
        .unwrap_or_default();
    r
}

/// The running host.
pub fn read_host() -> Reading {
    read(&|p| std::fs::read_to_string(format!("/{p}")), &|| {
        std::fs::read_dir("/proc")
            .into_iter()
            .flatten()
            .flatten()
            .filter(|e| {
                e.file_name()
                    .to_string_lossy()
                    .bytes()
                    .all(|b| b.is_ascii_digit())
            })
            .filter_map(|e| std::fs::read_to_string(e.path().join("comm")).ok())
            .map(|c| c.trim_end().to_string())
            .collect()
    })
}

/// What a pool's readings showed over the run.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize)]
pub struct PoolState {
    pub members: Vec<String>,
    pub cpus: Vec<u32>,
    /// The first and last reading, ms since the epoch.
    pub since_unix_ms: u64,
    pub to_unix_ms: u64,
    pub readings: u64,
    /// Readings after which some line had been delivered to two or more
    /// CPUs of the set, in that reading or over the ones before.
    pub failed_readings: u64,
    /// Every line that could run on two or more CPUs of the set in some
    /// reading (its allowed mask), or was delivered to two or more over the
    /// window, with the CPUs of the set it was allowed on or delivered to.
    pub spanning: Vec<(Line, Vec<u32>)>,
    /// The lines allowed on exactly one CPU of the set in every reading,
    /// with that CPU: they keep the premise, and the certificate charges
    /// each as an `above` entry there.
    pub pinned: Vec<(Line, u32)>,
    /// Lines whose allowed mask could not be read in some reading.
    pub unread: Vec<u32>,
    pub irqbalance: bool,
    pub per_cpu: Vec<String>,
    /// Each line's CPUs of the set over the window, allowed or delivered,
    /// by number.
    #[serde(skip)]
    pub(crate) seen_on: BTreeMap<u32, BTreeSet<u32>>,
}

impl PoolState {
    /// Whether the premise held over the window: every line was known, and
    /// none could run on, or was delivered to, two or more CPUs of the set.
    pub fn held(&self) -> bool {
        self.readings > 0 && self.spanning.is_empty() && self.unread.is_empty()
    }

    /// Whether it is known not to have held.
    pub fn failed(&self) -> bool {
        !self.spanning.is_empty()
    }
}

#[derive(Default)]
struct State {
    pools: Vec<Pool>,
    seen: Vec<PoolState>,
}

static STATE: Mutex<Option<State>> = Mutex::new(None);

/// The run's pools, before the first reading. An empty list reads nothing.
pub fn set_pools(pools: Vec<Pool>) {
    let seen = pools
        .iter()
        .map(|p| PoolState {
            members: p.members.clone(),
            cpus: p.cpus.clone(),
            ..Default::default()
        })
        .collect();
    *STATE.lock().unwrap() = Some(State { pools, seen });
}

/// Whether the run has a pool to watch.
pub fn has_pools() -> bool {
    STATE
        .lock()
        .unwrap()
        .as_ref()
        .is_some_and(|s| !s.pools.is_empty())
}

/// Fold one reading into every pool's state.
pub fn observe(reading: &Reading, now_unix_ms: u64) {
    let mut guard = STATE.lock().unwrap();
    let Some(state) = guard.as_mut() else {
        return;
    };
    for (pool, seen) in state.pools.iter().zip(&mut state.seen) {
        fold(seen, pool, reading, now_unix_ms);
    }
}

fn fold(seen: &mut PoolState, pool: &Pool, reading: &Reading, now_unix_ms: u64) {
    if seen.readings == 0 {
        seen.since_unix_ms = now_unix_ms;
    }
    seen.to_unix_ms = now_unix_ms;
    seen.readings += 1;
    let mut by: BTreeMap<u32, (Line, Vec<u32>)> = seen
        .spanning
        .drain(..)
        .map(|(l, c)| (l.irq, (l, c)))
        .collect();
    let mut unread: BTreeSet<u32> = seen.unread.iter().copied().collect();
    for l in &reading.lines {
        let on = seen.seen_on.entry(l.irq).or_default();
        on.extend(l.cpus.iter().filter(|c| pool.cpus.contains(c)));
        match &l.allowed {
            Some(a) => on.extend(a.iter().filter(|c| pool.cpus.contains(c))),
            None => {
                unread.insert(l.irq);
            }
        }
        if on.len() >= 2 {
            by.insert(l.irq, (l.clone(), on.iter().copied().collect()));
        }
    }
    seen.spanning = by.into_values().collect();
    seen.unread = unread.into_iter().collect();
    if !seen.spanning.is_empty() {
        seen.failed_readings += 1;
    }
    // Allowed on exactly one CPU of the set in every reading so far.
    let spanning: BTreeSet<u32> = seen.spanning.iter().map(|(l, _)| l.irq).collect();
    seen.pinned = reading
        .lines
        .iter()
        .filter(|l| {
            !spanning.contains(&l.irq) && l.allowed.is_some() && !seen.unread.contains(&l.irq)
        })
        .filter_map(|l| {
            let on = seen.seen_on.get(&l.irq)?;
            (on.len() == 1).then(|| (l.clone(), *on.iter().next().unwrap()))
        })
        .collect();
    seen.irqbalance |= reading.irqbalance;
    seen.per_cpu = reading.per_cpu.clone();
}

/// A CPU list as the kernel writes one: `0-1,4,6-47`.
pub fn ranges(cpus: &[u32]) -> String {
    let mut c: Vec<u32> = cpus.to_vec();
    c.sort_unstable();
    c.dedup();
    let mut out: Vec<String> = Vec::new();
    let mut i = 0;
    while i < c.len() {
        let mut j = i;
        while j + 1 < c.len() && c[j + 1] == c[j] + 1 {
            j += 1;
        }
        out.push(if j == i {
            c[i].to_string()
        } else {
            format!("{}-{}", c[i], c[j])
        });
        i = j + 1;
    }
    out.join(",")
}

/// Now, in ms since the epoch, as `premises.json` counts.
pub fn unix_ms_now() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_millis() as u64)
}

/// Every pool's state so far.
pub fn states() -> Vec<PoolState> {
    STATE
        .lock()
        .unwrap()
        .as_ref()
        .map(|s| s.seen.clone())
        .unwrap_or_default()
}

/// The lines that can run on `pool`'s CPUs, as a sentence's list: each
/// with its number, name and CPUs, and whether it can be moved.
pub fn lines_text(lines: &[&Line]) -> String {
    lines
        .iter()
        .map(|l| {
            let cpus = |c: &[u32]| ranges(c);
            format!(
                "irq {} {} allowed on CPUs {}{}",
                l.irq,
                l.name,
                l.allowed
                    .as_deref()
                    .map_or("(unreadable)".to_string(), cpus),
                match l.managed {
                    Managed::Yes => " (managed: the kernel will not move it)",
                    Managed::No => "",
                    Managed::Unknown => " (managed or not: unknown without root)",
                }
            )
        })
        .collect::<Vec<_>>()
        .join(", ")
}

/// One warning per pool a device interrupt may run on two or more CPUs of
/// in `reading`, with the commands, run as root, that would keep each line
/// off the set and irqbalance off it; empty where none may. play_launch runs
/// none of them: IRQ routing is a premise of the proof, not part of the plan.
pub fn warnings(pools: &[Pool], reading: &Reading) -> Vec<String> {
    let list = |c: &[u32]| ranges(c);
    // Off every pool's set at once: moving a line off one pool onto another
    // would only break the other.
    let all: BTreeSet<u32> = pools.iter().flat_map(|p| p.cpus.iter().copied()).collect();
    let all: Vec<u32> = all.into_iter().collect();
    let off: Vec<u32> = reading
        .online
        .iter()
        .copied()
        .filter(|c| !all.contains(c))
        .collect();
    pools
        .iter()
        .filter_map(|p| {
            let m = reading.spanning(&p.cpus);
            if m.is_empty() {
                return None;
            }
            let mut fix: Vec<String> = m
                .iter()
                .map(|l| {
                    if l.managed == Managed::Yes {
                        format!(
                            "# irq {} {} is managed: the kernel will not move it",
                            l.irq, l.name
                        )
                    } else if off.is_empty() {
                        format!(
                            "# irq {}: no placement exists, every online CPU is in a pool's set",
                            l.irq
                        )
                    } else {
                        format!(
                            "echo {} > /proc/irq/{}/smp_affinity_list",
                            list(&off),
                            l.irq
                        )
                    }
                })
                .collect();
            if reading.irqbalance {
                fix.push(format!(
                    "# and keep irqbalance off the pools' CPUs: IRQBALANCE_BANNED_CPULIST={} in \
                     /etc/default/irqbalance, then restart irqbalance",
                    list(&all)
                ));
            }
            Some(format!(
                "pool {} on CPUs {}: {} device interrupt(s) may run on two or more of its CPUs, \
                 so its `confined` premise does not hold and its certified bound is not backed \
                 by this run: {}. To keep them off the set, as root:\n    {}",
                p.members.join(", "),
                list(&p.cpus),
                m.len(),
                lines_text(&m),
                fix.join("\n    ")
            ))
        })
        .collect()
}

/// The CPUs no device line is allowed on or delivered to in `reading`, of
/// `cpus`.
pub fn untouched(reading: &Reading, cpus: impl IntoIterator<Item = u32>) -> BTreeSet<u32> {
    let reached: BTreeSet<u32> = reading
        .lines
        .iter()
        .flat_map(|l| l.cpus.iter().chain(l.allowed.iter().flatten()).copied())
        .collect();
    cpus.into_iter().filter(|c| !reached.contains(c)).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{Error, ErrorKind};

    const TABLE: &str = "           CPU0       CPU1       CPU2       CPU3\n\
          0:         35          0          0          0  IR-IO-APIC    2-edge      timer\n\
          9:          0          0          0          0  IR-IO-APIC    9-fasteoi   acpi\n\
         40:        100          0          0          0  IR-PCI-MSI 2097152-edge      nvme0q1\n\
         41:          0          0          0          0  IR-PCI-MSI 2097153-edge      nvme0q2\n\
        NMI:          0          0          0          0   Non-maskable interrupts\n\
        LOC:       1000       1000       1000       1000   Local timer interrupts\n\
        RES:          1          2          3          4   Rescheduling interrupts\n\
         16:          3          0          0          0  IR-IO-APIC   16-fasteoi   ahci[0000:00:17.0], snd_hda_intel:card0\n";

    /// A fake host: `files`, and debugfs as the files it holds or the error
    /// reading it gives.
    fn host(files: &[(&str, &str)], debugfs: Result<&[(&str, &str)], ErrorKind>) -> Reading {
        let files: BTreeMap<String, String> = files
            .iter()
            .map(|(k, v)| (k.to_string(), v.to_string()))
            .collect();
        let debug: Result<BTreeMap<String, String>, ErrorKind> = debugfs.map(|d| {
            d.iter()
                .map(|(k, v)| (k.to_string(), v.to_string()))
                .collect()
        });
        read(
            &move |p| {
                if let Some(rest) = p.strip_prefix("sys/kernel/debug/irq/irqs/") {
                    return match &debug {
                        Ok(d) => d.get(rest).cloned().ok_or(Error::from(ErrorKind::NotFound)),
                        Err(k) => Err(Error::from(*k)),
                    };
                }
                files
                    .get(p)
                    .cloned()
                    .ok_or(Error::from(ErrorKind::NotFound))
            },
            &|| vec!["bash".into(), "irqbalance".into()],
        )
    }

    /// CPUs 0-3: timer on 0; acpi allowed and delivered anywhere; nvme0q1
    /// delivered to 2 but allowed anywhere; nvme0q2 allowed only on 1, with
    /// an empty effective list.
    fn files() -> Vec<(&'static str, &'static str)> {
        vec![
            ("proc/interrupts", TABLE),
            ("sys/devices/system/cpu/online", "0-3\n"),
            ("proc/irq/0/effective_affinity_list", "0\n"),
            ("proc/irq/0/smp_affinity_list", "0\n"),
            ("proc/irq/9/smp_affinity_list", "0-3\n"),
            ("proc/irq/40/effective_affinity_list", "2\n"),
            ("proc/irq/40/smp_affinity_list", "0-3\n"),
            ("proc/irq/41/effective_affinity_list", "\n"),
            ("proc/irq/41/smp_affinity_list", "1\n"),
            ("proc/irq/16/smp_affinity_list", "0\n"),
        ]
    }

    fn irqs(lines: &[&Line]) -> Vec<u32> {
        lines.iter().map(|l| l.irq).collect()
    }

    /// Arm's GIC writes the hardware number and its trigger apart; a
    /// handler's name is not the trigger.
    #[test]
    fn an_arm_gic_line_is_named_by_its_handler() {
        let table = "           CPU0       CPU1\n\
         11:       1000       2000     GICv3  30 Level     arch_timer\n\
         14:          0          0     GICv3  23 Level     arm-pmu\n\
         56:          7          0     GICv3 448 Edge      3160000.i2c, spi\n\
        IPI0:        10         11       Rescheduling interrupts\n";
        let r = read(
            &|p| match p {
                "proc/interrupts" => Ok(table.to_string()),
                _ if p.ends_with("smp_affinity_list") => Ok("0-1\n".into()),
                _ => Err(Error::from(ErrorKind::NotFound)),
            },
            &Vec::new,
        );
        let names: Vec<(u32, &str)> = r.lines.iter().map(|l| (l.irq, l.name.as_str())).collect();
        assert_eq!(
            names,
            [
                (11, "arch_timer"),
                (14, "arm-pmu"),
                (56, "3160000.i2c, spi")
            ]
        );
        assert_eq!(r.per_cpu, ["IPI0"]);
    }

    #[test]
    fn every_numbered_line_is_read_and_the_per_cpu_sources_listed_apart() {
        let r = host(&files(), Err(ErrorKind::NotFound));
        type Row<'a> = (u32, &'a str, Vec<u32>, Option<Vec<u32>>);
        let got: Vec<Row> = r
            .lines
            .iter()
            .map(|l| (l.irq, l.name.as_str(), l.cpus.clone(), l.allowed.clone()))
            .collect();
        // 9 and 41 never fired, and are read all the same; effective wins
        // over smp for delivery, and an empty effective list falls back.
        assert_eq!(
            got,
            [
                (0, "timer", vec![0], Some(vec![0])),
                (9, "acpi", vec![0, 1, 2, 3], Some(vec![0, 1, 2, 3])),
                (40, "nvme0q1", vec![2], Some(vec![0, 1, 2, 3])),
                (41, "nvme0q2", vec![1], Some(vec![1])),
                // A shared line names every handler.
                (
                    16,
                    "ahci[0000:00:17.0], snd_hda_intel:card0",
                    vec![0],
                    Some(vec![0])
                ),
            ]
        );
        assert_eq!(r.per_cpu, ["NMI", "LOC", "RES"]);
        assert!(r.irqbalance);
        assert_eq!(r.online, [0, 1, 2, 3]);
    }

    /// nros 241's ruling: the allowed mask decides. A line delivered to one
    /// CPU of the set but allowed on two fails; one allowed on exactly one
    /// is pinned; one allowed off the set passes unlisted.
    #[test]
    fn the_allowed_mask_decides_not_where_a_line_is_delivered() {
        let r = host(&files(), Err(ErrorKind::NotFound));
        assert_eq!(
            irqs(&r.spanning(&[2, 3])),
            [9, 40],
            "40 is delivered to 2 only"
        );
        assert_eq!(irqs(&r.pinned_in(&[1, 2])), [41]);
        assert_eq!(irqs(&r.spanning(&[1, 2])), [9, 40]);
        // The timer is allowed on 0 only: off {2, 3}, and listed for {0, 2}.
        assert!(!irqs(&r.spanning(&[2, 3])).contains(&0));
        assert_eq!(irqs(&r.pinned_in(&[0, 3])), [0, 16]);
    }

    #[test]
    fn a_warning_names_each_line_and_the_commands_that_keep_it_off_the_set() {
        let r = host(&files(), Err(ErrorKind::NotFound));
        let pools = [Pool {
            members: vec!["/box".into()],
            cpus: vec![2, 3],
        }];
        let w = warnings(&pools, &r);
        assert_eq!(w.len(), 1, "{w:?}");
        assert!(
            w[0].starts_with("pool /box on CPUs 2-3: 2 device interrupt(s) may run"),
            "{w:?}"
        );
        assert!(w[0].contains("irq 40 nvme0q1 allowed on CPUs 0-3"), "{w:?}");
        assert!(
            w[0].contains("echo 0-1 > /proc/irq/9/smp_affinity_list"),
            "{w:?}"
        );
        assert!(
            w[0].contains("echo 0-1 > /proc/irq/40/smp_affinity_list"),
            "{w:?}"
        );
        assert!(w[0].contains("IRQBALANCE_BANNED_CPULIST=2-3"), "{w:?}");
        assert_eq!(ranges(&[6, 0, 1, 4, 7, 8]), "0-1,4,6-8");
    }

    /// With two pools, a line is moved off both sets, and irqbalance is kept
    /// off both; where the pools cover every online CPU no placement exists
    /// and no command is given.
    #[test]
    fn the_commands_keep_a_line_off_every_pools_set() {
        let r = host(&files(), Err(ErrorKind::NotFound));
        let pool = |n: &str, cpus: &[u32]| Pool {
            members: vec![n.into()],
            cpus: cpus.to_vec(),
        };
        let w = warnings(&[pool("/a", &[2, 3]), pool("/b", &[0])], &r);
        assert!(
            w[0].contains("echo 1 > /proc/irq/9/smp_affinity_list"),
            "{w:?}"
        );
        assert!(!w.iter().any(|w| w.contains("echo 0-1 ")), "{w:?}");
        assert!(w[0].contains("IRQBALANCE_BANNED_CPULIST=0,2-3"), "{w:?}");
        let w = warnings(&[pool("/a", &[2, 3]), pool("/b", &[0, 1])], &r);
        assert!(
            w.iter()
                .all(|w| !w.contains("smp_affinity_list\n") && !w.contains("echo ")),
            "{w:?}"
        );
        assert!(
            w[0].contains("# irq 9: no placement exists, every online CPU is in a pool's set"),
            "{w:?}"
        );
    }

    #[test]
    fn managed_is_read_where_debugfs_is_and_unknown_where_it_is_missing_or_refused() {
        let managed =
            |r: &Reading, irq: u32| r.lines.iter().find(|l| l.irq == irq).unwrap().managed;
        let debug: &[(&str, &str)] = &[
            (
                "40",
                "handler:  handle_edge_irq\ndstate:   0x3400\n  IRQD_AFFINITY_MANAGED\n",
            ),
            ("41", "handler:  handle_edge_irq\ndstate:   0x0400\n"),
        ];
        let r = host(&files(), Ok(debug));
        assert_eq!(managed(&r, 40), Managed::Yes);
        assert_eq!(managed(&r, 41), Managed::No);
        // A managed line gets no command: it cannot be moved.
        let pools = [Pool {
            members: vec!["/box".into()],
            cpus: vec![2, 3],
        }];
        let w = warnings(&pools, &r);
        assert!(
            w[0].contains("# irq 40 nvme0q1 is managed: the kernel will not move it"),
            "{w:?}"
        );
        assert!(!w[0].contains("/proc/irq/40/"), "{w:?}");
        // Not mounted, and not readable: both unknown.
        for kind in [ErrorKind::NotFound, ErrorKind::PermissionDenied] {
            let r = host(&files(), Err(kind));
            assert_eq!(managed(&r, 40), Managed::Unknown, "{kind:?}");
            assert!(
                lines_text(&r.spanning(&[2, 3])).contains("managed or not: unknown without root")
            );
        }
    }

    /// An allowed mask that cannot be read is not known, never held.
    #[test]
    fn an_unreadable_allowed_mask_is_not_known() {
        let mut files = files();
        files.retain(|(k, _)| *k != "proc/irq/41/smp_affinity_list");
        files.push(("proc/irq/41/effective_affinity_list", "1\n"));
        files.retain(|(k, v)| !(*k == "proc/irq/41/effective_affinity_list" && *v == "\n"));
        let r = host(&files, Err(ErrorKind::NotFound));
        assert_eq!(irqs(&r.unread()), [41]);
        let pool = Pool {
            members: vec!["/a".into()],
            cpus: vec![1],
        };
        let mut seen = PoolState::default();
        fold(&mut seen, &pool, &r, 1_000);
        assert!(!seen.held() && !seen.failed(), "{seen:?}");
        assert_eq!(seen.unread, [41]);
    }

    /// One reading in the window on which a line could run on two CPUs of
    /// the set fails the premise for the run, though later ones are clean;
    /// a line that moved within the set between readings fails it too,
    /// though each reading allowed it one CPU only.
    #[test]
    fn a_failed_reading_or_a_move_between_readings_fails_the_window() {
        let pool = Pool {
            members: vec!["/box".into()],
            cpus: vec![2, 3],
        };
        let on = |allowed: &'static str| {
            host(
                &[
                    ("proc/interrupts", TABLE),
                    // The other lines are allowed off the set.
                    ("proc/irq/0/smp_affinity_list", "0\n"),
                    ("proc/irq/9/smp_affinity_list", "0-1\n"),
                    ("proc/irq/41/smp_affinity_list", "1\n"),
                    ("proc/irq/16/smp_affinity_list", "0\n"),
                    ("proc/irq/40/effective_affinity_list", "0\n"),
                    ("proc/irq/40/smp_affinity_list", allowed),
                ],
                Err(ErrorKind::NotFound),
            )
        };
        let mut seen = PoolState::default();
        fold(&mut seen, &pool, &on("2\n"), 1_000);
        assert!(seen.held(), "allowed on one CPU of the set");
        assert_eq!(
            seen.pinned
                .iter()
                .map(|(l, c)| (l.irq, *c))
                .collect::<Vec<_>>(),
            [(40, 2)]
        );
        fold(&mut seen, &pool, &on("0\n"), 6_000);
        fold(&mut seen, &pool, &on("2\n"), 11_000);
        assert!(seen.held(), "off the set and back to the same CPU");
        fold(&mut seen, &pool, &on("3\n"), 16_000);
        assert!(seen.failed());
        assert!(
            seen.pinned.is_empty(),
            "no longer on one CPU over the window"
        );
        assert_eq!(
            seen.spanning
                .iter()
                .map(|(l, c)| (l.irq, c.clone()))
                .collect::<Vec<_>>(),
            [(40, vec![2, 3])]
        );
        fold(&mut seen, &pool, &on("0\n"), 21_000);
        assert!(seen.failed(), "a clean reading later does not undo it");
        assert_eq!((seen.readings, seen.failed_readings), (5, 2));
        assert_eq!((seen.since_unix_ms, seen.to_unix_ms), (1_000, 21_000));

        let mut seen = PoolState::default();
        fold(&mut seen, &pool, &on("0-3\n"), 1_000);
        assert!(seen.failed(), "allowed on the whole set in one reading");
    }

    /// The real host (ignored by default). A line allowed on two CPUs
    /// fails a pool on them; a line allowed on one is pinned for a pool
    /// holding it. A pool on two CPUs no line is allowed on (the negative
    /// control) holds, where this host has such a pair.
    #[test]
    #[ignore = "reads this host's /proc"]
    fn this_host() {
        let r = read_host();
        println!(
            "{} lines, per-CPU {:?}, irqbalance {}, {} online",
            r.lines.len(),
            r.per_cpu,
            r.irqbalance,
            r.online.len()
        );
        if let Some(wide) = r
            .lines
            .iter()
            .find(|l| l.allowed.as_ref().is_some_and(|a| a.len() >= 2))
        {
            let a = wide.allowed.as_ref().unwrap();
            let pools = [Pool {
                members: vec!["/under".into()],
                cpus: a[..2].to_vec(),
            }];
            let w = warnings(&pools, &r);
            assert_eq!(w.len(), 1);
            println!("{}", w[0]);
        }
        if let Some(one) = r
            .lines
            .iter()
            .find(|l| l.allowed.as_ref().is_some_and(|a| a.len() == 1))
        {
            let c = one.allowed.as_ref().unwrap()[0];
            let other = r.online.iter().copied().find(|&o| o != c).unwrap();
            assert!(
                irqs(&r.pinned_in(&[c, other])).contains(&one.irq)
                    || irqs(&r.spanning(&[c, other])).contains(&one.irq)
            );
        }
        let free: Vec<u32> = untouched(&r, r.online.clone()).into_iter().collect();
        println!("CPUs no device line is allowed on: {free:?}");
        if free.len() >= 2 {
            let quiet = [Pool {
                members: vec!["/quiet".into()],
                cpus: free[..2].to_vec(),
            }];
            assert!(warnings(&quiet, &r).is_empty());
        }
    }
}
