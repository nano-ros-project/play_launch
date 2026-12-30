//! Each case this crate builds, as ros-contract's certificate crate states it
//! (`ros-launch-manifest-cert`, #31), and its line, written by that crate.
//!
//! [`crate::certificate`] maps an executor to a case: which tasks a core has,
//! at which levels, with which costs and claims. That mapping is
//! play_launch's own. What a case looks like on the wire is ros-contract's:
//! each `to_cert` here states the case in the crate's types, and each `line`
//! has the crate write it with [`Line::to_line`], which refuses a key the
//! format does not define or a required one left out, so no line reaches
//! `rta-check` that its decoder would refuse.
//!
//! The crate's integers are unit-free; this crate's are nanoseconds, as
//! before.

use crate::certificate::{
    BelowCase, Case, ClusterCase, Leg, PoolAbove, PoolCase, PoolJob, SystemCase, Task,
};
use ros_launch_manifest_cert::{Line, format as f};

/// A line the certificate crate refused to write, and why: a bug in the
/// mapping, since every case this crate builds is meant to be well formed.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Refused {
    pub id: String,
    pub why: String,
}

impl std::fmt::Display for Refused {
    fn fmt(&self, out: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            out,
            "ros-contract's certificate crate refused to write case {}: {}",
            self.id, self.why
        )
    }
}

/// A case this crate builds, written as one `rta-check` line.
pub trait CertLine {
    /// The case's `id`.
    fn id(&self) -> &str;
    /// The case in the certificate crate's types.
    fn cert(&self) -> Line;
    /// The case's line, as the certificate crate writes it.
    fn line(&self) -> Result<String, Refused> {
        write(self.id(), self.cert())
    }
}

macro_rules! cert_line {
    ($t:ty, $variant:ident) => {
        impl CertLine for $t {
            fn id(&self) -> &str {
                &self.id
            }
            fn cert(&self) -> Line {
                Line::$variant(self.to_cert())
            }
        }
    };
}
cert_line!(Case, Core);
cert_line!(SystemCase, System);
cert_line!(ClusterCase, Cluster);
cert_line!(PoolCase, Pool);
cert_line!(BelowCase, Below);

fn u(x: usize) -> u64 {
    x as u64
}

fn write(id: &str, line: Line) -> Result<String, Refused> {
    line.to_line().map_err(|e| Refused {
        id: id.to_string(),
        why: e.to_string(),
    })
}

fn producer(p: &crate::certificate::Producer) -> Option<f::Producer> {
    Some(f::Producer {
        name: p.name.clone(),
        version: p.version.clone(),
    })
}

fn releases(r: &str) -> f::Releases {
    match r {
        "proved" => f::Releases::Proved,
        "unproved" => f::Releases::Unproved,
        "stream" => f::Releases::Stream,
        other => unreachable!("a releases value the mapping never writes: {other}"),
    }
}

fn task(t: &Task) -> f::CoreTask {
    f::CoreTask {
        level: u64::from(t.level),
        rank: u64::from(t.rank),
        threshold: u64::from(t.threshold),
        cost: t.cost,
        period: t.period,
        jitter: t.jitter,
        budgeted: Some(t.budgeted),
        suspends: Some(t.suspends),
        waits: Some(t.waits),
        bursts: Some(t.bursts),
        releases: t.releases.map(releases),
        set_late: t.set_late.map(|s| f::SetLate {
            section: s.section,
            base_jitter: s.base_jitter,
        }),
    }
}

impl Case {
    /// The case in the certificate crate's types (formats 1 to 5).
    pub fn to_cert(&self) -> f::CoreCase {
        f::CoreCase {
            format: u64::from(self.format),
            id: self.id.clone(),
            producer: producer(&self.producer),
            facts: f::CoreFacts {
                tasks: self.facts.tasks.iter().map(task).collect(),
                locks: Some(self.facts.locks),
                tail: Some(self.facts.tail),
                slot: Some(self.facts.slot.iter().map(|&s| u64::from(s)).collect()),
                tail_cost: self.facts.tail_cost.as_ref().map(|v| {
                    f::TailCosts::PerTask(
                        v.iter()
                            .map(|t| f::TaskTailCost {
                                task: u(t.task),
                                cost: t.cost,
                            })
                            .collect(),
                    )
                }),
                lock_facts: self.facts.lock_facts.as_ref().map(|v| {
                    v.iter()
                        .map(|l| f::LockFacts {
                            protocol: match l.protocol {
                                "ceiling" => f::LockProtocol::Ceiling,
                                "plain" => f::LockProtocol::Plain,
                                other => {
                                    unreachable!("a protocol the mapping never writes: {other}")
                                }
                            },
                            ceiling: u64::from(l.ceiling),
                            takers: l
                                .takers
                                .iter()
                                .map(|t| f::Taker {
                                    task: u(t.task),
                                    section: Some(t.section),
                                })
                                .collect(),
                        })
                        .collect()
                }),
                nested: self.facts.nested,
                tail_lock: None,
            },
            origin: match self.origin {
                "actual" => f::Origin::Actual,
                "nominal" => f::Origin::Nominal,
                other => unreachable!("an origin the mapping never writes: {other}"),
            },
            check: match self.check {
                "answer" => f::Check::Answer,
                "answerAll" => f::Check::AnswerAll,
                other => unreachable!("a check the mapping never writes: {other}"),
            },
            r_ends: self.r_ends.map(|r| match r {
                "tail" => f::REnds::Tail,
                "callback" => f::REnds::Callback,
                other => unreachable!("an r_ends the mapping never writes: {other}"),
            }),
            claims: self
                .claims
                .iter()
                .map(|c| f::CoreClaim {
                    task: u(c.task),
                    r: c.r,
                    found: f::Found {
                        blocking: c.found.blocking,
                        length: c.found.length,
                        starts: c.found.starts.clone(),
                        ends: c.found.ends.clone(),
                    },
                })
                .collect(),
        }
    }
}

fn task_ref(e: crate::certificate::End) -> f::TaskRef {
    f::TaskRef {
        case: u(e.case),
        task: u(e.task),
    }
}

impl SystemCase {
    /// The system in the certificate crate's types (formats 6, 7, 10, 13).
    pub fn to_cert(&self) -> f::SystemCase {
        f::SystemCase {
            format: u64::from(self.format),
            id: self.id.clone(),
            producer: producer(&self.producer),
            cases: self.cases.iter().map(Case::to_cert).collect(),
            streams: self
                .streams
                .iter()
                .map(|s| f::Stream {
                    consumer: task_ref(s.consumer),
                    producer: task_ref(s.producer),
                    best: s.best,
                    dmin: s.dmin,
                    dmax: s.dmax,
                })
                .collect(),
            routes: (!self.routes.is_empty()).then(|| {
                self.routes
                    .iter()
                    .map(|r| f::Route {
                        start: task_ref(r.start),
                        streams: r.streams.iter().map(|&k| u(k)).collect(),
                        bound: r.bound,
                    })
                    .collect()
            }),
            chains: (!self.chains.is_empty()).then(|| {
                self.chains
                    .iter()
                    .map(|c| f::Chain {
                        legs: c
                            .legs
                            .iter()
                            .map(|l| match l {
                                Leg::Route(r) => f::Leg::Route(f::RouteSeg {
                                    start: task_ref(r.start),
                                    streams: r.streams.iter().map(|&k| u(k)).collect(),
                                }),
                                Leg::External { from_out, bound } => {
                                    f::Leg::External(f::ExternalLeg {
                                        from_out: from_out.clone(),
                                        bound: *bound,
                                    })
                                }
                            })
                            .collect(),
                        bound: c.bound,
                    })
                    .collect()
            }),
        }
    }
}

impl ClusterCase {
    /// The cluster in the certificate crate's types (format 12).
    pub fn to_cert(&self) -> f::ClusterCase {
        let cl = &self.facts.cluster;
        f::ClusterCase::new(
            u64::from(self.format),
            self.id.clone(),
            producer(&self.producer),
            f::Cluster {
                cpus: u64::from(cl.cpus),
                policy: match cl.policy {
                    "global_fixed_priority" => f::Policy::GlobalFixedPriority,
                    other => unreachable!("a policy the mapping never writes: {other}"),
                },
                lag: Some(cl.lag),
                irq: Some(
                    cl.irq
                        .iter()
                        .map(|s| f::IrqSource {
                            name: s.name.clone(),
                            cost: s.cost,
                            period: s.period,
                            jitter: s.jitter,
                            r: s.response,
                            cpus: None,
                        })
                        .collect(),
                ),
                no_midrun_migration: None,
                moves_on_events: None,
                locks: None,
                hold_resumes_on_event: None,
            },
            self.facts
                .tasks
                .iter()
                .map(|t| f::LevelTask::new(u64::from(t.level), t.cost, t.period, t.jitter))
                .collect(),
            self.claims
                .iter()
                .map(|c| f::ClusterClaim {
                    task: u(c.task),
                    r: c.r,
                    migrations: None,
                })
                .collect(),
        )
    }
}

fn job(j: &PoolJob) -> f::PoolJob {
    f::PoolJob {
        task: j.task.clone(),
        cost: j.cost,
        period: j.period,
        jitter: j.jitter,
        releases: Some(releases(&j.releases)),
        from: j.from.clone(),
        burst: None,
    }
}

fn above(a: &PoolAbove) -> f::AboveLoad {
    f::AboveLoad {
        name: a.name.clone(),
        cpu: u64::from(a.cpu),
        cost: a.cost,
        period: a.period,
        jitter: a.jitter,
        priority: match a.priority.as_str() {
            "above" => f::Priority::Above,
            "equal" => f::Priority::Equal,
            other => unreachable!("a priority the mapping never writes: {other}"),
        },
        r: a.r,
        releases: Some(releases(&a.releases)),
        from: a.from.clone(),
        burst: None,
    }
}

impl PoolCase {
    /// The pool in the certificate crate's types (format 11).
    pub fn to_cert(&self) -> f::PoolCase {
        let p = &self.facts.pool;
        f::PoolCase {
            format: u64::from(self.format),
            id: self.id.clone(),
            producer: producer(&self.producer),
            facts: f::PoolFacts {
                pool: f::Pool {
                    thread: p.thread.clone(),
                    set: p.set.iter().map(|&c| u64::from(c)).collect(),
                    wake: p.wake,
                    handoff: p.handoff,
                    dispatch: p.dispatch.clone(),
                    pinned_by: f::PinnedBy {
                        executor: p.pinned_by.executor.clone(),
                        version: p.pinned_by.version.clone(),
                        distro: p.pinned_by.distro.clone(),
                        test: p.pinned_by.test.clone(),
                    },
                    fifo: Some(p.fifo),
                    set_fixed: Some(p.set_fixed),
                    throttling: Some(p.throttling),
                    confined: Some(p.confined),
                    suspends: Some(p.suspends),
                },
                jobs: self.facts.jobs.iter().map(job).collect(),
                above: self.facts.above.iter().map(above).collect(),
            },
            claim: f::PoolClaim { r: self.claim.r },
        }
    }
}

impl BelowCase {
    /// The core below a pool in the certificate crate's types (format 14).
    pub fn to_cert(&self) -> f::BelowCase {
        f::BelowCase {
            format: u64::from(self.format),
            id: self.id.clone(),
            producer: producer(&self.producer),
            cpu: u64::from(self.cpu),
            pool: self.pool.to_cert(),
            core: self.core.to_cert(),
        }
    }
}
