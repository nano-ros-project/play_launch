//! Response times on one CPU (issue #0124).
//!
//! Pure arithmetic: it knows threads, callbacks, loads and blocking, and
//! nothing about ROS, Linux or launch files. A realizer builds the [`Core`] and
//! states every fact in it, or says that it is missing. nano-ros's analysis
//! joins this crate later (nano-ros#7164); what is here is the part play_launch
//! needs and nano-ros has no counterpart for.
//!
//! **Model.** Threads are scheduled by fixed priority with preemption, on one
//! CPU. Inside a thread an executor runs callbacks to completion, one at a time.
//! How it picks the next one is an input ([`Dispatch`]), never assumed here.
//!
//! **The bound for [`Dispatch::AnyOrder`].** Take the CPU's busy window at the
//! priority of a thread: the longest time during which it, or a thread at the
//! same or a higher priority, always has released work left. Its length is at
//! most the least `L` with
//!
//! ```text
//! L = blocking + sum over callbacks and loads at this priority or above of eta(L) * C
//! eta(L) = ceil((L + J) / T)        the most releases in a half-open window of length L
//! ```
//!
//! A callback released inside the window has finished when it ends, whatever
//! order the executor picked, so its response time is at most `L`. The one thing
//! asked of the executor is that it never waits while a callback is ready. The
//! price is that all callbacks of a thread share one bound.
//!
//! **For [`Dispatch::Ranked`]** the executor runs the ready callback of the
//! highest rank and looks again after each one. The window is then that of a
//! callback's rank: it lasts while the CPU has work of a more urgent thread, or
//! of this one at this rank or above. Less urgent callbacks of the thread are not
//! in it, except the one that may already be running, which blocks once.
//!
//! Each callback is then also counted run by run in that window (#492): run `q`
//! waits for the `q` runs of it before and none after, since the executor
//! takes a callback's runs in the order they were released, and is released
//! no earlier than `q * T - J` after the first. Its response is at most `w_q -
//! max(0, q * T - J)`, with `w_q` the least window holding `q + 1` of its runs
//! and everything else as often as it can come. The verdict is the longest of
//! those where it is below the window. ros-contract's proof bounds each run
//! this way (`Solves` in `RlmProofs/Rta/Response.lean`), so the certificate
//! states it as is, over the window it was found in.
//!
//! **A callback released by another's message** ([`Release::After`]) is released
//! as often as that one, and later: by its response time and the message's
//! transit. Seen that way two callbacks that delay each other on one CPU raise
//! each other's response time without end. So where the producer is itself part
//! of the window (same CPU, same priority or above), the window is taken to go on
//! while such a message is on its way. Then nothing released before the window
//! can release anything in it, and the consumer is counted by what releases its
//! producer, with no lateness. The time on the way is charged as if the CPU were
//! busy, and one more round of blocking with it, since the CPU may go idle.
//! Both ways of counting are right, and each verdict takes the shorter window.
//!
//! **Run by run** (#359). Charging a message's way for each of its releases in the
//! window makes it far too long on a busy CPU. For a callback `X` alone on its
//! thread the runs are counted one by one instead, and a verdict's window stays
//! what a certificate states ([`Analysis::shorter`] is the lesser response).
//!
//! This asks two things that the window does not. **The runs of one callback start
//! in the order they were released**, and **one sender's messages arrive in the
//! order they were sent**. rclcpp and play_launch's executor do the first: a timer
//! has at most one run waiting, and a subscription takes its oldest message. DDS
//! does the second for each writer. Without them a later run and what follows it
//! can go before the run that waits, and the figure is too short.
//!
//! So `X`'s run `q` waits for the `q` runs before it and for no later one, and what
//! follows `X` by its messages runs only for those: `q` times, and once for each
//! message that was on its way as the window began. With `J` the jitter of what follows, those were
//! released in the `J` before, so they are at most `eta(1)`:
//!
//! ```text
//! w_q = (q + 1) * C + blocking + sum over what follows X of (eta(1) + q) * C'
//!       + sum over the rest at this priority or above of eta(w_q) * C'
//! response = the largest w_q - max(0, q * T - J_X), until a window ends before the next run
//! ```
//!
//! That `J` holds `X`'s own response, so what built up a backlog is counted for the
//! messages on their way and again in the window. So the window is also counted
//! from the last instant with no work left at this level *and* no message on its
//! way inside it. Then none is on its way as it starts, and `X`'s followers run
//! `q` times. The CPU can be idle in it only while a message is on its way, and
//! that is one of `X`'s first `q + 1`, one of what `q` runs sent, or one of
//! another chain: each is charged its way and one more blocking. The window then
//! goes on until the messages of run `q` have been served as well. One that follows
//! `X` through a callback outside the window can still come from before it, and is
//! counted as above. Each verdict takes the least.
//!
//! **A timer set late** ([`analyse_timers`], #336). An executor sleeps until its
//! next timer by reading the clock, taking the time that is left, and waiting for
//! that long. More urgent work between the reading and the wait makes the thread
//! wait that much past the timer's time. The thread is running as it reads the
//! clock, so no more urgent work is left then, and with `s` the CPU time from the
//! reading to the wait, the two are apart by at most the least `w` with
//!
//! ```text
//! w = s + blocking + sum over the other threads' callbacks and loads
//!                    at this priority or above of eta(w) * C
//! ```
//!
//! A more urgent callback that the thread's own messages release is counted
//! apart. The thread sends nothing on its way to the wait, so what comes then was
//! sent before the clock was read and still on its way: with `J` its release
//! jitter, which holds the sender's response and the way, at most `eta(1)`
//! releases, however long `w` is.
//!
//! That is release jitter of the thread's timers: it delays their own callbacks
//! and brings two of their releases closer together for every thread below. For
//! those it counts at most as one period. An executor skips the ticks it missed
//! (`rcl_timer_call` moves the next one past now), so one run comes late and the
//! next no sooner than its own tick, however late the first was. A
//! section of 0 is an executor that waits until a point in time, which is never
//! late this way.
//!
//! With that much jitter a thread's next timer can fall into the window of the
//! last, and the window is then far longer than any one response. So where a
//! thread has one callback, its runs are counted one by one: with `w_q` the
//! window that holds `q + 1` of its own runs, `J` its other jitter and `l` how
//! late it sets its timer, run `q` ends within
//!
//! ```text
//! w_q + l - max(0, q * T - J)
//! ```
//!
//! of its timer's time, for every `q` until a window ends before the next run.
//!
//! That counts a more urgent run twice where it can come only once: as what
//! makes the timer late, and as what delays the run after it. So the two are also
//! counted together, from the reading of the clock, `L` before the timer's time.
//! `L` is at most the period `T` and `J`. Until the end of run `q` the CPU is idle
//! only while the thread sleeps, which is `L` in all. So a time `x` after the
//! timer's time at which that run has not ended is less than what there was
//! to do, with `b` what blocks the thread (once before the sleep, once after):
//!
//! ```text
//! s + (q + 1) * C + 2 * b + sum over the more urgent of eta(T + J + x) * C
//! ```
//!
//! and the run ends within the least `x` that equals it. A thread's own messages
//! release at most `eta(1) + q` runs of what follows them. The bound is the lesser
//! of the two. A thread of the same priority can have waited since before
//! the reading, so with one there the first is used alone.
//!
//! **Missing is not zero.** A result that lacks a fact is [`Outcome::Unbounded`]
//! and names every one. The window that the known facts alone give is carried
//! beside it for a reader; it bounds nothing.
//!
//! **The best case** (#0128). No run ends sooner after its release than the
//! least time it takes when nothing delays it, which the realizer states
//! ([`Callback::best`]) or leaves out, and then it is 0. That is the best-case
//! response time [`Verdict::best`]. With a bounded worst case the two bound how
//! much the response time can vary; a best case left out makes that bound
//! looser and never wrong.
//!
//! **A window can be checked without repeating the search**: any `x` with
//! `f(x) <= x` is at least the least fixed point.

use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet, HashMap};

pub mod cert_line;
pub mod certificate;
pub mod chains;
pub mod cluster;
pub mod dispatch;
pub mod ftti;
pub mod joint;
pub mod pool;
pub mod simulate;
pub mod tree;

/// The one route search and its input, from ros-contract (v0.3.74, #31).
pub use ros_launch_manifest_route::{route, search};

/// Nanoseconds.
pub type Ns = u64;

/// A window longer than this counts as one that never closes.
pub const HORIZON: Ns = 60_000_000_000;

/// Streams that may release one callback.
pub const STREAMS: usize = 64;

/// Steps of one window search before it is taken as one that never closes.
pub(crate) const STEPS: u32 = 1_000_000;

/// Runs of one callback counted one by one before only the window is used.
const RUNS: u64 = 256;

/// Runs of one callback that [`System::per_run`] counts in a window (#492):
/// every run of a window as long as the horizon at a period of half a
/// millisecond. Each is one more search from where the last ended. Near a
/// full CPU a window holds many runs, and the window is where the bound is
/// furthest above each run's own.
const PER_RUN: u64 = 1 << 17;

/// Periods a timer can be set late before that is taken as never settling.
const LATEST: Ns = 4;

/// How the time a message is on its way is named among what makes a window. It
/// is counted there as if it took the CPU.
const WAY: &str = "waiting for the message to ";

/// Whether the work in `sources` alone, over a long time, needs a whole CPU.
fn full(sources: &[Source]) -> bool {
    let shares = sources.iter().filter(|s| !s.name.starts_with(WAY));
    let share: f64 = shares
        .filter_map(|s| {
            let of = |(cost, a): &(Ns, Arrival)| *cost as f64 / a.period.max(1) as f64;
            let also = s.also.iter().map(of);
            Some(also.fold(of(&(s.cost, s.arrival?)), f64::min))
        })
        .sum();
    share >= 1.0
}

/// Rounds in which response times may still raise each other.
const ROUNDS: usize = 200;

/// Releases at most `ceil((window + jitter) / period)` times in any window.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub struct Arrival {
    pub period: Ns,
    pub jitter: Ns,
}

impl Arrival {
    /// The most releases in a half-open window of this length. A period of 0
    /// has no such number.
    pub fn eta(&self, window: Ns) -> Option<u64> {
        (self.period > 0).then(|| window.saturating_add(self.jitter).div_ceil(self.period))
    }
}

/// A value, or what has to be stated to have one.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Fact<T> {
    Known(T),
    Missing(String),
}

/// How an executor picks among ready callbacks. nano-ros's rule (the most
/// urgent one, chosen again after each callback) will be another value.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Dispatch {
    /// Any order, as long as it never waits while a callback is ready: rclcpp's
    /// single-threaded executor. [`Analysis::shorter`] also needs the runs of
    /// one callback in the order of their releases, which holds there.
    AnyOrder,
    /// The ready callback of the highest rank, chosen again after each one:
    /// play_launch's own executor. The runs of one callback start in the
    /// order they were released (a timer has one run waiting, a subscription
    /// takes its oldest message), which the verdict counts on (#492).
    Ranked,
    /// Several worker threads of this priority, on this one CPU, taking
    /// callbacks in any order, each callback in a mutually exclusive group:
    /// rclcpp's `MultiThreadedExecutor` (#35). Analysed as
    /// [`Dispatch::AnyOrder`]. On one CPU a worker that has started a
    /// callback keeps the CPU against the others, which have its priority, until
    /// the callback ends (`SCHED_FIFO`, a preempted thread staying at the head of
    /// its priority's list), so the thread still runs one callback at a time,
    /// and the runs of one callback still start in the order they were
    /// released. What the workers do between callbacks (the executor's lock,
    /// one waking another) is each callback's [`Callback::tail`], which the
    /// realizer states or names as missing.
    ///
    /// Standard analysis, not proved: no certificate states such a thread
    /// ([`certificate::Unfit::Pooled`]). Several CPUs are outside it. A
    /// reentrant group is inside: on one CPU two runs of a callback overlap
    /// only if one waits mid-run, which no bound here allows.
    Pooled,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Callback {
    pub name: String,
    /// The most CPU time one run takes.
    pub cost: Fact<Ns>,
    /// The least time one run takes from its release to its end (#0128).
    /// `None` when nothing states it: then the best case is 0, which is
    /// always a lower bound and only makes a jitter verdict weaker.
    pub best: Option<Ns>,
    /// Every one releases it.
    pub releases: Vec<Release>,
    /// Its place under [`Dispatch::Ranked`]; larger is more urgent, and equal
    /// ones delay each other.
    pub rank: i64,
    /// The executor's work its run causes after it ends, until the executor's
    /// wait next returns (#234): yielding, rebuilding the wait set and
    /// waiting again. 0 where nothing states it, and then `cost` includes it.
    ///
    /// [`analyse`] charges every run `cost + tail`, its own included, so a
    /// bound reaches the end of the tail and so also the end of the callback.
    /// [`certificate::case`] states the two apart (rlm format 4), and the
    /// checker judges the claim to the end of the callback
    /// (`answerOwnTail`), which such a bound always meets.
    pub tail: Ns,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Release {
    Every(Fact<Arrival>),
    /// Once for each run of the named callback, on any CPU, at most `transit`
    /// after it ends.
    After {
        callback: String,
        transit: Fact<Ns>,
    },
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Thread {
    pub name: String,
    /// Larger is more urgent. Equal ones delay each other.
    pub priority: i32,
    pub dispatch: Dispatch,
    pub callbacks: Vec<Callback>,
    /// What keeps this thread's own load unknown, besides its callbacks' facts.
    pub missing: Vec<String>,
}

/// Work outside the threads above every thread up to `above`: an interrupt, a
/// server, a middleware thread.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Load {
    pub name: String,
    /// It delays threads of this priority and lower; `None`: every thread.
    pub above: Option<i32>,
    /// Cost and arrival.
    pub work: Fact<(Ns, Arrival)>,
    /// More pairs, each also a bound on the same work (#161): in a window,
    /// the least of what `work` and these give is charged. Each is safe alone,
    /// so their minimum is too; a short window's pair keeps a rare burst
    /// counted while a long window's keeps the long-term rate low.
    pub also: Vec<(Ns, Arrival)>,
    /// Released by the messages of the callback named, one per run of it,
    /// with at most that many of its releases left over from before a window
    /// of that callback starts: those released before and not done, and those
    /// on their way. In that callback's windows counted run by run, so its
    /// runs are counted for what they release, and not again in a jitter that
    /// holds its own window (#236, P15). Elsewhere `work` counts it.
    pub after: Option<(String, u64)>,
}

/// Pairs `(cost, arrival)` that each bound the same work (#161).
type Pairs = Vec<(Ns, Arrival)>;

/// The most the pairs `(cost, arrival)` release in a window: the least of
/// what each gives, since each bounds the same work. `None` past `Ns`.
fn least_demand(pairs: &[(Ns, Arrival)], window: Ns) -> Option<Ns> {
    pairs
        .iter()
        .map(|(cost, a)| a.eta(window)?.checked_mul(*cost))
        .try_fold(None::<Ns>, |least, d| {
            let d = d?;
            Some(Some(least.map_or(d, |l| l.min(d))))
        })
        .map(|l| l.unwrap_or(0))
}

/// The longest one less urgent activity can keep the CPU: a section of the
/// kernel that cannot be preempted, a lock. Charged once, each.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Blocking {
    pub name: String,
    pub longest: Fact<Ns>,
}

/// One CPU.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize)]
pub struct Core {
    pub threads: Vec<Thread>,
    pub loads: Vec<Load>,
    pub blocking: Vec<Blocking>,
}

/// What one source contributes to a window.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Share {
    pub name: String,
    pub times: u64,
    pub total: Ns,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Outcome {
    /// The callback never takes longer than this from its release.
    Bounded(Ns),
    /// Facts are missing. `known` is the window without them: not a bound.
    Unbounded {
        missing: Vec<String>,
        known: Option<Ns>,
    },
    /// The known work alone needs a whole CPU or more.
    Overloaded,
    /// The calculation does not settle, though the work leaves the CPU free: the
    /// time a message is on its way counts as work in a window, and response
    /// times raise each other where each is part of how late the other's releases
    /// can be.
    Unsettled,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Verdict {
    pub callback: String,
    pub outcome: Outcome,
    /// No run ends sooner than this after its release: the stated best case
    /// ([`Callback::best`]), else 0. With [`Outcome::Bounded`] the two bound
    /// how much the response time varies (`max_jitter`).
    pub best: Ns,
    /// What makes the window, largest first.
    pub shares: Vec<Share>,
}

/// One known source: `once`, or `cost` per release (or the least of that
/// and what each pair of `also` gives).
struct Source {
    name: String,
    once: Ns,
    cost: Ns,
    arrival: Option<Arrival>,
    also: Vec<(Ns, Arrival)>,
}

impl Source {
    /// What it releases in a window, and the releases counted.
    fn released(&self, window: Ns) -> Option<(Ns, u64)> {
        let Some(a) = self.arrival else {
            return Some((0, 0));
        };
        let n = a.eta(window)?;
        let mut best = (n.checked_mul(self.cost)?, n);
        for (cost, b) in &self.also {
            let m = b.eta(window)?;
            let d = m.checked_mul(*cost)?;
            if d < best.0 {
                best = (d, m);
            }
        }
        Some(best)
    }

    /// The share of the CPU it takes in the long run: the least rate.
    fn rate(&self) -> Option<f64> {
        let a = self.arrival?;
        let rate = |c: Ns, a: Arrival| c as f64 / a.period.max(1) as f64;
        Some(
            self.also
                .iter()
                .map(|(c, b)| rate(*c, *b))
                .fold(rate(self.cost, a), f64::min),
        )
    }
}

/// The sources of a window that holds a given number of a callback's runs, and of
/// what its messages release.
struct Counted {
    sources: Vec<Source>,
    /// Those that come a fixed number of times: which, the cost of one, whether
    /// it is the callback's own or follows it, and how many more there are.
    fixed: Vec<(usize, Ns, bool, u64)>,
}

impl Counted {
    fn push(&mut self, name: String, cost: Ns, own: bool, more: u64) {
        self.fixed.push((self.sources.len(), cost, own, more));
        self.sources.push(Source {
            name,
            once: 0,
            cost,
            arrival: Some(Arrival {
                period: Ns::MAX,
                jitter: 0,
            }),
            also: Vec::new(),
        });
    }

    /// The least window with `own` runs and the messages of `sent` of them, no
    /// less than `from`.
    fn window(&mut self, own: u64, sent: u64, from: Ns) -> Option<Ns> {
        for &(i, cost, mine, more) in &self.fixed {
            let times = if mine { own } else { sent }.checked_add(more)?;
            self.sources[i].cost = cost.checked_mul(times)?;
        }
        window_from(&self.sources, from)
    }

    /// What makes such a window of length `w`.
    fn shares(mut self, own: u64, sent: u64, w: Ns) -> Option<Vec<Share>> {
        self.window(own, sent, w)?;
        let mut times: BTreeMap<String, u64> = BTreeMap::new();
        for &(i, _, mine, more) in &self.fixed {
            let n = if mine { own } else { sent } + more;
            let of = times.entry(self.sources[i].name.clone()).or_default();
            *of = n.max(*of);
        }
        let mut shares = shares_in(self.sources, w);
        for s in &mut shares {
            s.times = times.get(&s.name).copied().unwrap_or(s.times);
        }
        Some(shares)
    }
}

fn demand(sources: &[Source], window: Ns) -> Option<Ns> {
    sources.iter().try_fold(0u64, |sum, s| {
        sum.checked_add(s.once)?.checked_add(s.released(window)?.0)
    })
}

/// The least window its sources fit in, `None` past [`HORIZON`].
fn window(sources: &[Source]) -> Option<Ns> {
    window_from(sources, 1)
}

/// The same, where it is known to be at least `from`, a window of less work.
fn window_from(sources: &[Source], from: Ns) -> Option<Ns> {
    // A load of the whole CPU or more never leaves it free once anything comes
    // early or holds it once: then the demand is always above the window. The
    // search would only find that out at the horizon, by steps as small as a
    // nanosecond (#0127). The comparison errs towards no bound.
    let load: f64 = sources.iter().filter_map(Source::rate).sum();
    let extra = sources
        .iter()
        .any(|s| s.once > 0 || s.arrival.is_some_and(|a| a.jitter > 0 && s.cost > 0));
    if load > 1.0 + 1e-12 || (extra && load >= 1.0 - 1e-12) {
        return None;
    }
    // One release of everything: below any window with work in it.
    let mut x = demand(sources, from.max(1))?;
    let mut steps = 0u32;
    while x <= HORIZON {
        let next = demand(sources, x)?;
        if next <= x {
            return Some(x);
        }
        x = next;
        // A backstop, and never a bound: a window not found by then is taken
        // as one that does not close.
        steps += 1;
        if steps > STEPS {
            return None;
        }
    }
    None
}

/// What each source adds to a window of this length, largest first.
fn shares_in(sources: Vec<Source>, window: Ns) -> Vec<Share> {
    let mut shares: BTreeMap<String, Share> = BTreeMap::new();
    for s in sources {
        let (work, times) = match s.arrival {
            Some(_) => s.released(window).unwrap_or((s.cost, 1)),
            None => (0, 1),
        };
        let share = shares.entry(s.name.clone()).or_insert(Share {
            name: s.name,
            times: 0,
            total: 0,
        });
        share.times += times;
        share.total += s.once + work;
    }
    let mut shares: Vec<Share> = shares.into_values().filter(|s| s.total > 0).collect();
    shares.sort_by_key(|s| std::cmp::Reverse(s.total));
    shares
}

/// Whose window it is: a callback of a ranked thread, or a whole thread.
#[derive(Clone, Copy)]
struct Level {
    core: usize,
    thread: usize,
    rank: Option<i64>,
}

impl Level {
    /// Whether the work of callback `at` is part of the window.
    fn holds(&self, cores: &[Core], at: (usize, usize, usize)) -> bool {
        let (core, thread, callback) = at;
        if core != self.core {
            return false;
        }
        let threads = &cores[core].threads;
        if thread == self.thread {
            return self
                .rank
                .is_none_or(|r| threads[thread].callbacks[callback].rank >= r);
        }
        threads[thread].priority >= threads[self.thread].priority
    }

    /// The less urgent callbacks of the same thread. One may be running.
    fn below<'a>(&self, cores: &'a [Core]) -> impl Iterator<Item = &'a Callback> {
        let rank = self.rank;
        let own = &cores[self.core].threads[self.thread].callbacks;
        own.iter().filter(move |c| rank.is_some_and(|r| c.rank < r))
    }

    /// What may hold the CPU once without being part of the window, as far as
    /// it is known.
    fn blocking(&self, cores: &[Core]) -> Ns {
        let below = self.below(cores).filter_map(|c| match c.cost {
            Fact::Known(x) => Some(x),
            Fact::Missing(_) => None,
        });
        known_blocking(&cores[self.core]) + below.max().unwrap_or(0)
    }
}

/// What one round found for a callback.
#[derive(Clone, PartialEq, Default)]
struct Known {
    window: Ns,
    missing: BTreeSet<String>,
    overloaded: bool,
}

/// How a callback's releases look from outside its CPU's busy window, and the
/// facts its producers lack.
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize)]
struct Seen {
    arrivals: Vec<Fact<Arrival>>,
    missing: BTreeSet<String>,
    /// Each release's one known arrival, or `None` where it gave none or
    /// several: what a task per release states ([`Analysis::split_streams`]).
    per_release: Vec<Option<Arrival>>,
}

struct System<'a> {
    cores: &'a [Core],
    /// Core, thread and callback of a name.
    at: HashMap<&'a str, (usize, usize, usize)>,
    /// The latest a late timer's run ends from its nominal tick, where a
    /// settled analysis found one (#549): a bound on when its messages leave.
    ticks: BTreeMap<String, Ns>,
}

/// Core, thread and callback of each name.
fn places(cores: &[Core]) -> HashMap<&str, (usize, usize, usize)> {
    let mut at = HashMap::new();
    for (c, core) in cores.iter().enumerate() {
        for (t, thread) in core.threads.iter().enumerate() {
            for (i, cb) in thread.callbacks.iter().enumerate() {
                at.insert(cb.name.as_str(), (c, t, i));
            }
        }
    }
    at
}

fn known_blocking(core: &Core) -> Ns {
    let known = core.blocking.iter().filter_map(|b| match b.longest {
        Fact::Known(x) => Some(x),
        Fact::Missing(_) => None,
    });
    known.sum()
}

/// Whether a message releases `c`: then its releases as seen from outside its
/// CPU's window hold its producer's response.
fn by_message(c: &Callback) -> bool {
    c.releases
        .iter()
        .any(|r| matches!(r, Release::After { .. }))
}

/// A callback's releases as seen from outside, with nothing else to charge.
fn late(outside: &HashMap<&str, Seen>, name: &str) -> Inside {
    let seen = outside.get(name).cloned().unwrap_or_default();
    seen.arrivals.into_iter().map(|a| (a, 0)).collect()
}

/// Releases inside a window, each with the time its message is on the way.
type Inside = Vec<(Fact<Arrival>, Ns)>;

impl<'a> System<'a> {
    fn callback(&self, name: &str) -> Option<&'a Callback> {
        let &(c, t, i) = self.at.get(name)?;
        Some(&self.cores[c].threads[t].callbacks[i])
    }

    /// Every callback's releases, from the round before. `settled`: a callback
    /// that still has none is released only by a cycle of messages.
    fn outside(
        &self,
        before: &HashMap<&'a str, Seen>,
        known: &HashMap<&'a str, Known>,
        settled: bool,
    ) -> HashMap<&'a str, Seen> {
        let mut out = HashMap::new();
        for c in self
            .cores
            .iter()
            .flat_map(|c| &c.threads)
            .flat_map(|t| &t.callbacks)
        {
            let mut seen = Seen::default();
            for r in &c.releases {
                let from = seen.arrivals.len();
                seen.per_release.push(None);
                let (producer, transit) = match r {
                    Release::Every(a) => {
                        seen.arrivals.push(a.clone());
                        if let Fact::Known(a) = a {
                            *seen.per_release.last_mut().unwrap() = Some(*a);
                        }
                        continue;
                    }
                    Release::After { callback, transit } => (callback, transit),
                };
                if !self.at.contains_key(producer.as_str()) {
                    seen.arrivals.push(Fact::Missing(format!(
                        "what {producer} is, which releases {}",
                        c.name
                    )));
                    continue;
                };
                let k = known.get(producer.as_str()).cloned().unwrap_or_default();
                if k.overloaded {
                    seen.arrivals.push(Fact::Missing(format!(
                        "when {producer} ends: it has no response time"
                    )));
                    continue;
                }
                seen.missing.extend(k.missing.iter().cloned());
                let transit = match transit {
                    Fact::Known(t) => *t,
                    Fact::Missing(what) => {
                        seen.missing.insert(what.clone());
                        0
                    }
                };
                let Some(p) = before.get(producer.as_str()) else {
                    continue;
                };
                seen.missing.extend(p.missing.iter().cloned());
                // A late timer's message leaves by its end from its nominal
                // tick, which holds its lateness and its window together
                // (#549): the lesser of the two bounds.
                let tick = self.ticks.get(producer.as_str()).copied();
                seen.arrivals.extend(p.arrivals.iter().map(|a| match a {
                    Fact::Known(a) => {
                        let apart = a.jitter.saturating_add(k.window);
                        Fact::Known(Arrival {
                            period: a.period,
                            jitter: tick.map_or(apart, |t| apart.min(t)).saturating_add(transit),
                        })
                    }
                    m => m.clone(),
                }));
                if let [Fact::Known(a)] = &seen.arrivals[from..] {
                    *seen.per_release.last_mut().unwrap() = Some(*a);
                }
            }
            if seen.arrivals.len() > STREAMS || (settled && seen.arrivals.is_empty()) {
                seen.arrivals = vec![Fact::Missing(format!(
                    "how often {} is released: its messages come round a cycle, or by more than \
                     {STREAMS} ways",
                    c.name
                ))];
            }
            out.insert(c.name.as_str(), seen);
        }
        out
    }

    /// `callback`'s releases inside the busy window of `level`.
    /// `reads` is set where a release is taken as seen from outside the
    /// window for a callback a message releases: that reads its producer's
    /// response (#659).
    fn inside(
        &self,
        callback: &'a Callback,
        level: Level,
        outside: &HashMap<&'a str, Seen>,
        done: &mut HashMap<&'a str, Option<Inside>>,
        reads: &mut bool,
    ) -> Inside {
        match done.get(callback.name.as_str()) {
            Some(Some(found)) => return found.clone(),
            // A cycle of messages.
            Some(None) => {
                *reads = true;
                return late(outside, &callback.name);
            }
            None => {}
        }
        done.insert(&callback.name, None);
        let blocking = level.blocking(self.cores);
        let mut out = Inside::new();
        for r in &callback.releases {
            match r {
                Release::Every(a) => out.push((a.clone(), 0)),
                Release::After {
                    callback: p,
                    transit,
                } => {
                    let here = self
                        .at
                        .get(p.as_str())
                        .is_some_and(|&at| level.holds(self.cores, at));
                    let (Some(producer), true) = (self.callback(p), here) else {
                        // One producer outside the window: as seen from outside.
                        *reads = true;
                        out = late(outside, &callback.name);
                        break;
                    };
                    let way = match transit {
                        Fact::Known(t) => t.saturating_add(blocking),
                        Fact::Missing(_) => blocking,
                    };
                    let before = self.inside(producer, level, outside, done, reads);
                    out.extend(before.into_iter().map(|(a, _)| (a, way)));
                }
            }
        }
        if out.len() > STREAMS {
            *reads |= by_message(callback);
            out = late(outside, &callback.name);
        }
        done.insert(&callback.name, Some(out.clone()));
        out
    }

    /// Everything that can delay the work of `level`, and the facts it lacks.
    fn sources(
        &self,
        level: Level,
        outside: &HashMap<&'a str, Seen>,
        by_source: bool,
    ) -> (Vec<Source>, BTreeSet<String>) {
        let (sources, missing, _) = self.sources_reading(level, outside, by_source);
        (sources, missing)
    }

    /// [`Self::sources`], and whether any source read another callback's
    /// response: a release of a callback a message releases, taken as seen
    /// from outside the window (#659). Every other source of a window is a
    /// stated fact: a stated release, a load's work, a section, a cost, or a
    /// message counted by what releases its producer inside the window.
    fn sources_reading(
        &self,
        level: Level,
        outside: &HashMap<&'a str, Seen>,
        by_source: bool,
    ) -> (Vec<Source>, BTreeSet<String>, bool) {
        let mut reads = false;
        let core = level.core;
        let here = &self.cores[core];
        let me = &here.threads[level.thread];
        let mut known = Vec::new();
        let mut missing = BTreeSet::new();
        for b in &here.blocking {
            match &b.longest {
                Fact::Known(once) => known.push(Source {
                    name: b.name.clone(),
                    once: *once,
                    cost: 0,
                    arrival: None,
                    also: Vec::new(),
                }),
                Fact::Missing(what) => {
                    missing.insert(what.clone());
                }
            }
        }
        let mut longest: Option<(&str, Ns)> = None;
        for c in level.below(self.cores) {
            match &c.cost {
                Fact::Known(x) if longest.is_none_or(|(_, l)| *x > l) => {
                    longest = Some((&c.name, *x));
                }
                Fact::Known(_) => {}
                Fact::Missing(what) => {
                    missing.insert(what.clone());
                }
            }
        }
        if let Some((name, once)) = longest {
            known.push(Source {
                name: format!("{name}, already running"),
                once,
                cost: 0,
                arrival: None,
                also: Vec::new(),
            });
        }
        let mut repeated = |name: String, cost, arrival: Arrival, also: Vec<(Ns, Arrival)>| {
            known.push(Source {
                name,
                once: 0,
                cost,
                arrival: Some(arrival),
                also,
            });
        };
        for l in &here.loads {
            if l.above.is_some_and(|p| p < me.priority) {
                continue;
            }
            match &l.work {
                Fact::Known((cost, arrival)) => {
                    repeated(l.name.clone(), *cost, *arrival, l.also.clone())
                }
                Fact::Missing(what) => {
                    missing.insert(what.clone());
                }
            }
        }
        let mut done = HashMap::new();
        for (ti, t) in here.threads.iter().enumerate() {
            if t.priority < me.priority {
                continue;
            }
            missing.extend(t.missing.iter().cloned());
            for (ci, c) in t.callbacks.iter().enumerate() {
                if !level.holds(self.cores, (core, ti, ci)) {
                    continue;
                }
                if let Some(seen) = outside.get(c.name.as_str()) {
                    missing.extend(seen.missing.iter().cloned());
                }
                let cost = match &c.cost {
                    Fact::Known(x) => Some(*x),
                    Fact::Missing(what) => {
                        missing.insert(what.clone());
                        None
                    }
                };
                let releases = if by_source {
                    self.inside(c, level, outside, &mut done, &mut reads)
                } else {
                    reads |= by_message(c);
                    late(outside, &c.name)
                };
                for (a, way) in releases {
                    match a {
                        Fact::Known(a) => {
                            if let Some(cost) = cost {
                                repeated(c.name.clone(), cost, a, Vec::new());
                            }
                            if way > 0 {
                                repeated(format!("{WAY}{}", c.name), way, a, Vec::new());
                            }
                        }
                        Fact::Missing(what) => {
                            missing.insert(what);
                        }
                    }
                }
            }
        }
        (known, missing, reads)
    }

    /// What a thread's runs of `cost` CPU time each have to wait for when nothing
    /// at its priority or above is left as the first starts, as far as the facts are
    /// known. What follows the thread comes for those runs that sent it, and for the
    /// messages on their way as they start. `before`: work released up to that long
    /// before counts too, and what blocks a thread once can do so before as well.
    fn runs(
        &self,
        core: usize,
        thread: usize,
        (name, cost): (&str, Ns),
        before: Ns,
        outside: &HashMap<&'a str, Seen>,
        by_runs: bool,
    ) -> Option<Counted> {
        let here = &self.cores[core];
        let me = &here.threads[thread];
        let since = |a: Arrival| Arrival {
            jitter: a.jitter.saturating_add(before),
            ..a
        };
        let source = |name: &str, once, cost, arrival: Option<Arrival>, also: Pairs| Source {
            name: name.to_string(),
            once,
            cost,
            arrival: arrival.map(since),
            also: also.into_iter().map(|(c, a)| (c, since(a))).collect(),
        };
        let mut out = Counted {
            sources: vec![],
            fixed: vec![],
        };
        // Its own runs are no arrival: that many, whatever the window.
        out.push(name.to_string(), cost, true, 0);
        for b in &here.blocking {
            if let Fact::Known(once) = b.longest {
                let times = if before > 0 { 2 } else { 1 };
                out.sources
                    .push(source(&b.name, once.checked_mul(times)?, 0, None, vec![]));
            }
        }
        for l in &here.loads {
            if let (true, Fact::Known((cost, a))) =
                (l.above.is_none_or(|p| p >= me.priority), &l.work)
            {
                match &l.after {
                    // Released by this callback's runs: once for each before
                    // the one counted, and what was left over as it began.
                    // Its messages are this thread's: in a window of it that holds
                    // `sent` of its runs, those and what was left over.
                    Some((by, left)) if by_runs && me.callbacks.iter().any(|c| c.name == *by) => {
                        out.push(l.name.clone(), *cost, false, *left)
                    }
                    _ => out
                        .sources
                        .push(source(&l.name, 0, *cost, Some(*a), l.also.clone())),
                }
            }
        }
        for (_, t) in here
            .threads
            .iter()
            .enumerate()
            .filter(|(i, t)| *i != thread && t.priority >= me.priority)
        {
            for c in &t.callbacks {
                let Fact::Known(cost) = c.cost else { continue };
                for (a, _) in late(outside, &c.name) {
                    let Fact::Known(a) = a else { continue };
                    if self.follows(c, (core, thread)).is_some() {
                        out.push(c.name.clone(), cost, false, a.eta(1)?);
                    } else {
                        out.sources.push(source(&c.name, 0, cost, Some(a), vec![]));
                    }
                }
            }
        }
        Some(out)
    }

    /// Whether every release of `c` comes from a run of `thread`, by one message
    /// or through other callbacks. `Some(true)`: all of those are in the window
    /// of `thread` as well.
    fn follows(&self, c: &'a Callback, thread: (usize, usize)) -> Option<bool> {
        let level = Level {
            core: thread.0,
            thread: thread.1,
            rank: None,
        };
        let mut within = true;
        let mut c = c;
        // No longer than there are callbacks, or it is a cycle.
        for _ in 0..self.at.len() {
            let [Release::After { callback, .. }] = c.releases.as_slice() else {
                return None;
            };
            let &at = self.at.get(callback.as_str())?;
            if (at.0, at.1) == thread {
                return Some(within);
            }
            within &= level.holds(self.cores, at);
            c = self.callback(callback)?;
        }
        None
    }

    /// The longest from its release to the end of a run of the thread's one
    /// callback, run by run: run `q` is released no earlier than `q` periods less
    /// the jitter after the first, which is released as the window starts. With a
    /// timer that the thread can set `late` too late, from the timer's time: the
    /// first was due at most `late` before the window, and `other` is the rest of
    /// the jitter. The textbook form counts from the nominal release and takes
    /// `q * T - J` off with no floor. `None` where the thread has more callbacks,
    /// its runs never leave the CPU free, or one ends after `limit`.
    fn run_by_run(
        &self,
        core: usize,
        thread: usize,
        late: Ns,
        other: Option<Ns>,
        limit: Ns,
        outside: &HashMap<&'a str, Seen>,
    ) -> Option<End> {
        // A load its messages release is counted by its runs, or by its own
        // arrival: each is a bound alone, so the lesser is kept. Its runs count
        // what is left over by that load's own window, which can be the longer.
        let by =
            |by_runs| self.run_by_run_counted(core, thread, late, other, limit, outside, by_runs);
        least(by(true), by(false))
    }

    #[allow(clippy::too_many_arguments)]
    fn run_by_run_counted(
        &self,
        core: usize,
        thread: usize,
        late: Ns,
        other: Option<Ns>,
        limit: Ns,
        outside: &HashMap<&'a str, Seen>,
        by_runs: bool,
    ) -> Option<End> {
        let [c] = self.cores[core].threads[thread].callbacks.as_slice() else {
            return None;
        };
        let seen = outside.get(c.name.as_str())?;
        let (Fact::Known(cost), [Fact::Known(a)]) = (&c.cost, &seen.arrivals[..]) else {
            return None;
        };
        let other = other.unwrap_or(a.jitter);
        let mut runs = self.runs(core, thread, (&c.name, *cost), 0, outside, by_runs)?;
        let mut longest = (0, 0, 0);
        let mut from = 1;
        for q in 0..RUNS {
            // The messages of the runs before this one, and none of its own.
            let w = runs.window(q + 1, q, from)?;
            let after = q.checked_mul(a.period)?;
            let end = w
                .saturating_add(late)
                .saturating_sub(after.saturating_sub(other));
            if end > limit {
                return None;
            }
            if end > longest.0 {
                longest = (end, w, q);
            }
            // The next run comes after all that, its own message included: one
            // of a thread of equal priority would still be before it.
            from = runs.window(q + 1, q + 1, w)?;
            if from <= after.checked_add(a.period)?.saturating_sub(a.jitter) {
                let (end, w, q) = longest;
                return Some(End {
                    end,
                    shares: runs.shares(q + 1, q, w)?,
                    holds_late: false,
                });
            }
        }
        None
    }

    /// The same, counted from the last instant with nothing left to do and no
    /// message on its way between the callbacks of this window. So none is on its
    /// way as it starts, and what is on its way later is charged as work.
    fn run_by_run_from_the_source(
        &self,
        core: usize,
        thread: usize,
        limit: Ns,
        outside: &HashMap<&'a str, Seen>,
    ) -> Option<End> {
        let [c] = self.cores[core].threads[thread].callbacks.as_slice() else {
            return None;
        };
        let level = Level {
            core,
            thread,
            rank: None,
        };
        let releases = self.inside(c, level, outside, &mut HashMap::new(), &mut false);
        let [(Fact::Known(a), _)] = releases[..] else {
            return None;
        };
        // One that follows through a callback outside this window can be released
        // by a run from before it, as `runs` counts.
        let after: BTreeMap<&str, bool> = self.cores[core]
            .threads
            .iter()
            .flat_map(|t| &t.callbacks)
            .filter_map(|f| Some((f.name.as_str(), self.follows(f, (core, thread))?)))
            .collect();
        if after.is_empty() && matches!(c.releases[..], [Release::Every(_)]) {
            // No message has to do with it.
            return None;
        }
        let mut runs = Counted {
            sources: vec![],
            fixed: vec![],
        };
        for s in self.sources(level, outside, true).0 {
            let of = s.name.strip_prefix(WAY).unwrap_or(&s.name);
            match after.get(of) {
                _ if of == c.name => runs.push(s.name, s.cost, true, 0),
                Some(true) => runs.push(s.name, s.cost, false, 0),
                Some(false) => runs.push(s.name, s.cost, false, s.arrival?.eta(1)?),
                None => runs.sources.push(s),
            }
        }
        let mut longest = (0, 0, 0);
        let mut from = 1;
        for q in 0..RUNS {
            let w = runs.window(q + 1, q, from)?;
            let since = q.checked_mul(a.period)?.saturating_sub(a.jitter);
            let end = w.saturating_sub(since);
            if end > limit {
                return None;
            }
            if end > longest.0 {
                longest = (end, w, q);
            }
            // The next run comes after all that, its own message included.
            let next = (q + 1).checked_mul(a.period)?.saturating_sub(a.jitter);
            from = runs.window(q + 1, q + 1, w)?;
            if from <= next {
                let (end, w, q) = longest;
                return Some(End {
                    end,
                    shares: runs.shares(q + 1, q, w)?,
                    holds_late: false,
                });
            }
        }
        None
    }

    /// The longest response of `own`, a callback of a [`Dispatch::Ranked`]
    /// thread, counted run by run in the window of its rank (#492), where that
    /// is below `limit`, the window.
    ///
    /// Run `q` of the window has at most `q` runs of `own` before it, since
    /// one callback's runs start in the order they were released, and it is
    /// released no earlier than `q * T - J` after the first. So it has ended
    /// by the least `w_q` that holds `q + 1` runs of `own`, what blocks once,
    /// and everything else of the window as often as it can be released in
    /// `w_q`; its response is at most `w_q - max(0, q * T - J)`. The runs are
    /// counted until one window ends before the next run can be released,
    /// which is the busy window's end. Releases are taken as seen from outside
    /// the window (`late`), never through a message counted with its cause.
    fn per_run(
        &self,
        level: Level,
        own: &'a Callback,
        limit: Ns,
        outside: &HashMap<&'a str, Seen>,
    ) -> Option<End> {
        let seen = outside.get(own.name.as_str())?;
        let (Fact::Known(cost), [Fact::Known(a)]) = (&own.cost, &seen.arrivals[..]) else {
            return None;
        };
        // The window holds no more runs than this, nor are more counted.
        if a.eta(limit)? > PER_RUN {
            return None;
        }
        let (sources, missing) = self.sources(level, outside, false);
        if !missing.is_empty() {
            return None;
        }
        let mut runs = Counted {
            sources: vec![],
            fixed: vec![],
        };
        let mut mine = false;
        for s in sources {
            if s.name == own.name && s.arrival.is_some() && !mine {
                mine = true;
                runs.push(s.name, *cost, true, 0);
            } else {
                runs.sources.push(s);
            }
        }
        if !mine {
            return None;
        }
        let mut longest = (0, 0, 0);
        let mut from = 1;
        for q in 0..PER_RUN {
            let w = runs.window(q + 1, 0, from)?;
            let end = w.saturating_sub(q.checked_mul(a.period)?.saturating_sub(a.jitter));
            if end > longest.0 {
                longest = (end, w, q);
            }
            // The next run is released no earlier than this after the first.
            let next = (q + 1).checked_mul(a.period)?.saturating_sub(a.jitter);
            if w <= next {
                let (end, w, q) = longest;
                return (end < limit).then_some(End {
                    end,
                    shares: runs.shares(q + 1, 0, w)?,
                    holds_late: false,
                });
            }
            from = w;
        }
        None
    }

    /// The least of what the runs of a callback alone on its thread give, where
    /// that is below `limit`.
    fn by_runs(
        &self,
        core: usize,
        thread: usize,
        limit: Ns,
        outside: &HashMap<&'a str, Seen>,
    ) -> Option<End> {
        let first = self.run_by_run(core, thread, 0, None, limit, outside);
        let limit = first.as_ref().map_or(limit, |f| f.end);
        let other = self.run_by_run_from_the_source(core, thread, limit, outside);
        other.or(first)
    }

    /// The same, counted from the instant the executor read the clock for the
    /// first of the runs. `section`: from there to its sleep. What makes the timer
    /// late and what delays the run after it are then counted together.
    fn since_the_reading(
        &self,
        core: usize,
        thread: usize,
        section: Ns,
        other: Ns,
        outside: &HashMap<&'a str, Seen>,
    ) -> Option<(Ns, Vec<Share>)> {
        // Each way of counting a load its messages release, the lesser kept.
        let by = |by_runs| {
            self.since_the_reading_counted(core, thread, section, other, outside, by_runs)
        };
        match (by(true), by(false)) {
            (Some(a), Some(b)) => Some(if b.0 < a.0 { b } else { a }),
            (a, b) => a.or(b),
        }
    }

    fn since_the_reading_counted(
        &self,
        core: usize,
        thread: usize,
        section: Ns,
        other: Ns,
        outside: &HashMap<&'a str, Seen>,
        by_runs: bool,
    ) -> Option<(Ns, Vec<Share>)> {
        let [c] = self.cores[core].threads[thread].callbacks.as_slice() else {
            return None;
        };
        let (Fact::Known(cost), [Release::Every(Fact::Known(a))]) = (&c.cost, &c.releases[..])
        else {
            return None;
        };
        // A thread of its own priority can wait since before the reading.
        let mut others = self.cores[core].threads.iter().enumerate();
        if others
            .any(|(i, t)| i != thread && t.priority == self.cores[core].threads[thread].priority)
        {
            return None;
        }
        // The timer it sleeps for is at most a period away as it reads the clock.
        let before = a.period.checked_add(other)?;
        let mut runs = self.runs(core, thread, (&c.name, *cost), before, outside, by_runs)?;
        runs.sources.push(Source {
            name: c.name.clone(),
            once: section,
            cost: 0,
            arrival: None,
            also: Vec::new(),
        });
        let mut longest = (0, 0, 0);
        let mut from = 1;
        for q in 0..RUNS {
            let w = runs.window(q + 1, q, from)?;
            from = w;
            let after = q.checked_mul(a.period)?;
            let end = w.saturating_sub(after.saturating_sub(other));
            if end > longest.0 {
                longest = (end, w, q);
            }
            if w <= after.checked_add(a.period)?.saturating_sub(other) {
                let (end, w, q) = longest;
                return Some((end, runs.shares(q + 1, q, w)?));
            }
        }
        None
    }

    /// The verdict of `level`, its shares, and whether its window read no
    /// other callback's response ([`Self::sources_reading`]): such a bound
    /// holds whatever the others' rounds come to (#659).
    fn verdict(
        &self,
        level: Level,
        outside: &HashMap<&'a str, Seen>,
    ) -> (Outcome, Vec<Share>, bool) {
        let (found, (sources, missing, reads)) = [true, false]
            .map(|by_source| self.sources_reading(level, outside, by_source))
            .map(|s| (window(&s.0), s))
            .into_iter()
            .min_by_key(|(found, (_, missing, _))| (!missing.is_empty(), found.is_none(), *found))
            .expect("two");
        let full = full(&sources);
        let shares = shares_in(sources, found.unwrap_or(1));
        (
            match (found, missing.is_empty()) {
                (None, _) if full => Outcome::Overloaded,
                (None, _) => Outcome::Unsettled,
                (Some(x), true) => Outcome::Bounded(x),
                (known, false) => Outcome::Unbounded {
                    missing: missing.into_iter().collect(),
                    known,
                },
            },
            shares,
            !reads,
        )
    }
}

/// The lesser of two ends, either of which may be missing.
fn least(a: Option<End>, b: Option<End>) -> Option<End> {
    match (a, b) {
        (Some(a), Some(b)) => Some(if b.end < a.end { b } else { a }),
        (a, b) => a.or(b),
    }
}

/// What [`analyse`] found.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Analysis {
    /// The verdict of every callback, by core, in the order given.
    pub verdicts: Vec<Vec<Verdict>>,
    /// Each verdict's outcome before stream trees lowered it (#663): what
    /// [`Analysis::most_work`] reads, so a tree figure feeds nothing.
    rounds: Vec<Vec<Outcome>>,
    /// Whether the rounds settled, which [`with_trees`] reads.
    settled: bool,
    /// Each core's known work, as [`Analysis::most_work`] counts it.
    work: Vec<(Vec<Pairs>, Ns)>,
    /// The period and jitter of each callback that one stream releases by a
    /// message, where nothing about it is missing.
    messages: HashMap<String, Arrival>,
    /// The period and jitter of each release of each callback that several
    /// streams release, where each gives one known arrival and nothing about
    /// the callback is missing ([`Analysis::split_streams`]).
    streams: HashMap<String, Vec<Arrival>>,
    /// Every callback's releases as seen from outside its CPU's window.
    outside: HashMap<String, Seen>,
    /// The longest response of a callback alone on its thread, run by run.
    runs: HashMap<String, End>,
    /// The longest from a late timer's nominal tick to the end of its run, by
    /// callback: its own release jitter plus its end from when it fired
    /// ([`Timed::from_timer`]). A message it sends leaves by then, plus the
    /// transit (#549).
    pub from_tick: BTreeMap<String, Ns>,
}

/// What [`analyse_timers`] found.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Timed {
    /// The cores with how late each timer can be set in its release jitter:
    /// what the verdicts are about.
    pub cores: Vec<Core>,
    /// Each response is timed from when the thread is released: see
    /// [`Timed::from_timer`].
    pub analysis: Analysis,
    /// How late each timer's thread can set it, by callback, where it can.
    pub late: BTreeMap<String, Ns>,
    /// The longest from a timer's time to the end of its run, by callback,
    /// where its runs were counted one by one.
    ends: BTreeMap<String, End>,
}

/// A response from the timer's time.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct End {
    pub end: Ns,
    pub shares: Vec<Share>,
    /// Whether what makes the timer late is in the shares.
    pub holds_late: bool,
}

impl Timed {
    /// `verdict`'s response `x` and what makes it, timed from the callback's
    /// timer instead of its release. The same for a callback that no timer set
    /// late releases.
    pub fn from_timer(&self, verdict: &Verdict, x: Ns) -> End {
        let late = self.late.get(&verdict.callback).copied();
        let whole = End {
            end: x.saturating_add(late.unwrap_or(0)),
            shares: verdict.shares.clone(),
            holds_late: late.is_none(),
        };
        match self.ends.get(&verdict.callback) {
            Some(e) if late.is_some() && e.end < whole.end => e.clone(),
            _ => whole,
        }
    }
}

/// [`analyse`], where the callbacks named in `timers` are released by a timer
/// their executor sleeps for (#336). With each: the most CPU time its executor
/// takes from reading the clock to the start of its wait, or 0 where it waits
/// until a point in time. Without it no thread at or below that one has a bound.
pub fn analyse_timers(cores: &[Core], timers: &BTreeMap<String, Fact<Ns>>) -> Timed {
    analyse_timers_within(ROUNDS, cores, timers)
}

/// The release jitter `name` states in `cores`, the most of its releases:
/// none where it is not there or any release is not a known period and
/// jitter (missing, or by a message). Unknown is never 0 (#549).
fn own_jitter(cores: &[Core], name: &str) -> Option<Ns> {
    let &(c, t, i) = places(cores).get(name)?;
    cores[c].threads[t].callbacks[i]
        .releases
        .iter()
        .map(|r| match r {
            Release::Every(Fact::Known(a)) => Some(a.jitter),
            _ => None,
        })
        .collect::<Option<Vec<Ns>>>()?
        .into_iter()
        .max()
}

/// How many times [`analyse_timers`] takes the timers' ends from their
/// nominal tick again (#549). Each time is safe to stop at.
const TICK_ROUNDS: usize = 8;

/// [`analyse_timers`], giving a timer up after `rounds` rounds in which how
/// late it is set still moves: its thread has no bound then, and what it
/// delays is told so. Rounds start again from 0 for the rest each time one is
/// given up.
pub fn analyse_timers_within(
    rounds: usize,
    cores: &[Core],
    timers: &BTreeMap<String, Fact<Ns>>,
) -> Timed {
    analyse_timers_taking(rounds, cores, timers, |e| e)
}

/// [`analyse_timers_within`], each end from the nominal tick passed through
/// `take` before the analysis takes it: for an attack's control only.
#[doc(hidden)]
pub fn analyse_timers_taking(
    rounds: usize,
    cores: &[Core],
    timers: &BTreeMap<String, Fact<Ns>>,
    take: impl Fn(Ns) -> Ns,
) -> Timed {
    let mut stated = cores.to_vec();
    let mut threads = Vec::new();
    // The longest section of each: one executor serves all of a thread's timers.
    let mut sections: Vec<Ns> = Vec::new();
    for (c, core) in stated.iter_mut().enumerate() {
        for (t, thread) in core.threads.iter_mut().enumerate() {
            let mine: Vec<&Fact<Ns>> = thread
                .callbacks
                .iter()
                .filter_map(|cb| timers.get(&cb.name))
                .collect();
            if mine.is_empty() {
                continue;
            }
            threads.push((c, t));
            // What is missing is left out of what is known.
            let known = mine.iter().filter_map(|s| match s {
                Fact::Known(s) => Some(*s),
                Fact::Missing(_) => None,
            });
            sections.push(known.max().unwrap_or(0));
            let missing: BTreeSet<&String> = mine
                .iter()
                .filter_map(|s| match s {
                    Fact::Missing(what) => Some(what),
                    Fact::Known(_) => None,
                })
                .collect();
            thread.missing.extend(missing.into_iter().cloned());
        }
    }
    // The shortest period of each thread's timers.
    let shortest: Vec<Ns> = threads
        .iter()
        .map(|&(c, t)| {
            let mine = stated[c].threads[t].callbacks.iter();
            mine.filter(|cb| timers.contains_key(&cb.name))
                .flat_map(|cb| &cb.releases)
                .filter_map(|r| match r {
                    Release::Every(Fact::Known(a)) => Some(a.period),
                    _ => None,
                })
                .min()
                .unwrap_or(Ns::MAX)
        })
        .collect();
    let mut late = vec![0; threads.len()];
    let mut settling = vec![true; threads.len()];
    let mut round = 0;
    // The ends from the nominal tick the analysis takes, and how many times
    // they were taken again (#549). Each set comes from an analysis whose
    // lateness had settled, itself on the set before: from none, as before
    // #549, each is a bound, by induction, so the analysis on it is sound,
    // and so are the ends it gives. Each end only falls (the lesser of the
    // old and the new is kept), and to stop after `TICK_ROUNDS` sets is
    // safe at any of them.
    let mut ticks: BTreeMap<String, Ns> = BTreeMap::new();
    let mut tick_rounds = 0;
    loop {
        let mut timed = stated.clone();
        for (&(c, t), late) in threads.iter().zip(&late) {
            for cb in &mut timed[c].threads[t].callbacks {
                if !timers.contains_key(&cb.name) {
                    continue;
                }
                for r in &mut cb.releases {
                    if let Release::Every(Fact::Known(a)) = r {
                        // A tick that is missed is skipped and does not wait in a
                        // queue, so however late one is, only the next can follow
                        // it sooner than a period.
                        let most = a.jitter.max(a.period);
                        a.jitter = a.jitter.saturating_add(*late).min(most);
                    }
                }
            }
        }
        let analysis = analyse_ticked(&timed, &ticks);
        let system = System {
            cores: &timed,
            at: places(&timed),
            ticks: ticks.clone(),
        };
        let outside: HashMap<&str, Seen> = analysis
            .outside
            .iter()
            .map(|(n, s)| (n.as_str(), s.clone()))
            .collect();
        // Never less than the round before, so the search ends. A thread below
        // work that never leaves the CPU free has no bound anyway.
        let next: Vec<Ns> = threads
            .iter()
            .zip(&late)
            .enumerate()
            .map(|(i, (&(c, t), before))| {
                let s = sections[i];
                if s == 0 || !settling[i] {
                    return 0;
                }
                // The thread ends no run of its own from the reading to its
                // sleep: a load its messages release is counted for what was
                // left over then, or by its arrival, the lesser kept (P15).
                let w = [true, false]
                    .into_iter()
                    .filter_map(|by_runs| {
                        system
                            .runs(c, t, ("", s), 0, &outside, by_runs)
                            .and_then(|mut r| r.window(1, 0, 1))
                    })
                    .min();
                w.map_or(*before, |w| w.max(*before))
            })
            .collect();
        if next == late {
            let ends: BTreeMap<String, End> = threads
                .iter()
                .zip(&late)
                .zip(&sections)
                .filter_map(|((&(c, t), late), section)| {
                    let name = &timed[c].threads[t].callbacks[0].name;
                    let other = match &stated[c].threads[t].callbacks[0].releases[..] {
                        [Release::Every(Fact::Known(a))] => Some(a.jitter),
                        _ => None,
                    };
                    let apart = system.run_by_run(c, t, *late, other, Ns::MAX, &outside);
                    let whole = other
                        .filter(|_| *late > 0)
                        .and_then(|o| system.since_the_reading(c, t, *section, o, &outside));
                    let end = apart
                        .into_iter()
                        .chain(whole.map(|(end, shares)| End {
                            end,
                            shares,
                            holds_late: true,
                        }))
                        .min_by_key(|e| e.end)?;
                    Some((name.clone(), end))
                })
                .collect();
            let late_by: BTreeMap<String, Ns> = threads
                .iter()
                .zip(&late)
                .filter(|(_, late)| **late > 0)
                .flat_map(|(&(c, t), late)| {
                    let mine = timed[c].threads[t].callbacks.iter();
                    mine.filter(|cb| timers.contains_key(&cb.name))
                        .map(|cb| (cb.name.clone(), *late))
                })
                .collect();
            // Only for a timer set late: for any other the end is its
            // window, which the pool has already. Counted from the nominal
            // tick: the timer's own release jitter, then its end from when it
            // fired (#549).
            // Where the jitter is not known (no such callback, a release
            // missing or by a message) no end is given, and the pool keeps
            // its window.
            let own_jitter = |name: &str| own_jitter(&stated, name);
            let bounded: BTreeSet<&str> = analysis
                .verdicts
                .iter()
                .flatten()
                .filter(|v| matches!(v.outcome, Outcome::Bounded(_)))
                .map(|v| v.callback.as_str())
                .collect();
            let found: BTreeMap<String, Ns> = ends
                .iter()
                .filter(|(n, _)| late_by.contains_key(n.as_str()) && bounded.contains(n.as_str()))
                .filter_map(|(n, e): (&String, &End)| {
                    Some((n.clone(), take(own_jitter(n)?.saturating_add(e.end))))
                })
                .map(|(n, e)| {
                    let e = ticks.get(&n).map_or(e, |&t| t.min(e));
                    (n, e)
                })
                .collect();
            if found != ticks && tick_rounds < TICK_ROUNDS {
                // Again, with these ends, the lateness from 0.
                ticks = found;
                tick_rounds += 1;
                late.fill(0);
                round = 0;
                continue;
            }
            let mut analysis = analysis;
            analysis.from_tick = found;
            return Timed {
                cores: timed,
                analysis,
                late: late_by,
                ends,
            };
        }
        // A timer set periods late never settles, or not at a bound worth
        // having. Its thread has none then, and what it delays is told so.
        let lost: Vec<usize> = (0..threads.len())
            .filter(|&i| {
                next[i] > shortest[i].saturating_mul(LATEST)
                    || (round > rounds && next[i] != late[i])
            })
            .collect();
        round += 1;
        late = next;
        if !lost.is_empty() {
            for i in lost {
                let (c, t) = threads[i];
                let thread = &mut stated[c].threads[t];
                thread.missing.push(format!(
                    "how late {}'s timer can be set: by more than {LATEST} of its periods, or never \
                     settled",
                    thread.name
                ));
                settling[i] = false;
            }
            late.fill(0);
            round = 0;
        }
    }
}

impl Analysis {
    /// The longest from `verdict`'s timer's time to the end of its run, where
    /// the verdict is bounded and [`analyse_timers`] found one (#549). A
    /// message the timer sends leaves by then. Where the verdict is not
    /// bounded the figure is what the rounds left, not a bound, and none is
    /// given: the pool reads only this, and the attack checks only this.
    pub fn bounded_from_tick(&self, verdict: &Verdict) -> Option<Ns> {
        match verdict.outcome {
            Outcome::Bounded(_) => self.from_tick.get(&verdict.callback).copied(),
            _ => None,
        }
    }

    /// A shorter response than `verdict`'s window, found by counting the runs of
    /// a callback one by one. The
    /// window stays the verdict, since a certificate states that.
    pub fn shorter(&self, verdict: &Verdict) -> Option<&End> {
        let window = match &verdict.outcome {
            Outcome::Bounded(x) => *x,
            Outcome::Unbounded { known, .. } => (*known)?,
            Outcome::Overloaded | Outcome::Unsettled => return None,
        };
        let run = self.runs.get(&verdict.callback)?;
        (run.end < window).then_some(run)
    }

    /// The period and jitter a message releases `callback` with, as
    /// [`Self::stated`] states it, where nothing about it is missing.
    pub fn stated_release(&self, callback: &str) -> Option<Arrival> {
        self.messages.get(callback).copied()
    }

    /// `core` with each callback that several streams release written one
    /// callback per release (ros-contract #235), the first keeping its name
    /// and the others [`certificate::SPLIT_MARK`] and the release's index,
    /// each released by that release's period and jitter as seen from
    /// outside. A callback whose releases are all known timers is written
    /// so too ([`certificate::split_timers`]); one whose releases give no
    /// single known arrival each is left as it is, and its case refused.
    /// Each copy keeps the callback's cost: every release is a job of its
    /// own, never two run as one dearer run. Each task consumes only its own
    /// release's stream (formats 6, 13; ros-contract v0.3.101).
    ///
    /// A message a full queue drops (`KEEP_LAST`) is outside the response
    /// bound: the formats need only at most one job per message, each after
    /// its message (`Link.mono` in ros-contract's `Check/SystemRuns.lean`:
    /// a link's index map is strictly increasing but not onto, so a drop is
    /// a skipped index; `Releases.apart`: releases are sporadic, bounded
    /// below in spacing only). Loss is owned by `lossless` and
    /// `max_outage`. A route, which does need each message delivered, says
    /// so in the checker's `assumed.lossless`.
    pub fn split_streams(&self, core: &Core) -> Core {
        let mut out = certificate::split_timers(core);
        for t in &mut out.threads {
            let mut callbacks = Vec::new();
            for cb in &t.callbacks {
                let each = self.streams.get(&cb.name).filter(|e| {
                    cb.releases.len() > 1
                        && e.len() == cb.releases.len()
                        && cb
                            .releases
                            .iter()
                            .any(|r| matches!(r, Release::After { .. }))
                });
                let Some(each) = each else {
                    callbacks.push(cb.clone());
                    continue;
                };
                for (i, a) in each.iter().enumerate() {
                    let mut one = cb.clone();
                    if i > 0 {
                        one.name = format!("{}{}{i}", cb.name, certificate::SPLIT_MARK);
                    }
                    one.releases = vec![Release::Every(Fact::Known(*a))];
                    callbacks.push(one);
                }
            }
            t.callbacks = callbacks;
        }
        out
    }

    /// The names of the callbacks [`Analysis::split_streams`] writes one per
    /// release for being released by several streams, a message among them.
    pub fn split_by_streams(&self, core: &Core) -> Vec<String> {
        core.threads
            .iter()
            .flat_map(|t| &t.callbacks)
            .filter(|cb| {
                cb.releases.len() > 1
                    && cb
                        .releases
                        .iter()
                        .any(|r| matches!(r, Release::After { .. }))
                    && self
                        .streams
                        .get(&cb.name)
                        .is_some_and(|e| e.len() == cb.releases.len())
            })
            .map(|cb| cb.name.clone())
            .collect()
    }

    /// `core` with each callback that a message releases released by a
    /// period and a jitter instead, as [`certificate::case`] states it. The
    /// jitter holds how late what sends the message can end and how long the
    /// message is on its way. That a run keeps it is not proved. A callback
    /// released by several streams, or with a fact missing, stays as it is.
    pub fn stated(&self, core: &Core) -> Core {
        let mut core = core.clone();
        for c in core.threads.iter_mut().flat_map(|t| &mut t.callbacks) {
            if let ([Release::After { .. }], Some(a)) =
                (c.releases.as_slice(), self.messages.get(&c.name))
            {
                c.releases = vec![Release::Every(Fact::Known(*a))];
            }
        }
        core
    }

    /// The most CPU time the known work of `core` takes in any window of this
    /// length; `None` when it is overloaded.
    ///
    /// Let the CPU have been busy for `d` when the window starts, at most the
    /// longest response time. Work in the window was released since then, and
    /// `d` of it, less one round of blocking, is already done.
    pub fn most_work(&self, core: usize, window: Ns) -> Option<Ns> {
        let longest = self.rounds[core]
            .iter()
            .map(|o| match o {
                Outcome::Bounded(x) => Some(*x),
                Outcome::Unbounded { known, .. } => *known,
                Outcome::Overloaded | Outcome::Unsettled => None,
            })
            .try_fold(0, |a, x| Some(a.max(x?)))?;
        let (work, blocking) = &self.work[core];
        let end = window.checked_add(longest)?;
        // The sum only grows where one more release fits in.
        let steps = work.iter().flatten().flat_map(|(_, a)| {
            let first = a.eta(window).unwrap_or(0);
            let last = a.eta(end).unwrap_or(0);
            (first..last).map(|n| (n * a.period).saturating_sub(a.jitter) + 1)
        });
        let mut most = 0;
        for x in std::iter::once(window).chain(steps) {
            let released = work
                .iter()
                .try_fold(0u64, |sum, pairs| sum.checked_add(least_demand(pairs, x)?))?;
            most = most.max(released.saturating_sub(x.saturating_sub(window)));
        }
        most.checked_add(*blocking)
    }
}

/// Analyse the CPUs of one system together, since a message released on one
/// can release a callback on another.
///
/// How late the message of a callback alone on its thread is comes from its runs
/// one by one, where that is less than its window.
pub fn analyse(cores: &[Core]) -> Analysis {
    let mut analysis = analyse_rounds(cores);
    with_trees(cores, &mut analysis, None);
    analysis
}

/// [`analyse`] without the stream-tree pass (#663): the rounds alone. What
/// runs the analysis again on its own verdicts (the timers' ends, a pool's
/// settling) reads this, so a tree figure feeds none of it; the outermost
/// caller applies [`with_trees`] once, after.
pub fn analyse_rounds(cores: &[Core]) -> Analysis {
    analyse_ticked(cores, &BTreeMap::new())
}

/// `cores` with each run charged its tail (#234): what the rounds analyse.
fn tail_charged(cores: &[Core]) -> Option<Vec<Core>> {
    let tailed = |c: &Callback| c.tail > 0;
    if !cores
        .iter()
        .flat_map(|c| &c.threads)
        .flat_map(|t| &t.callbacks)
        .any(tailed)
    {
        return None;
    }
    let mut charged = cores.to_vec();
    for cb in charged
        .iter_mut()
        .flat_map(|c| &mut c.threads)
        .flat_map(|t| &mut t.callbacks)
    {
        if let Fact::Known(cost) = &mut cb.cost {
            *cost = cost.saturating_add(cb.tail);
        }
        cb.tail = 0;
    }
    Some(charged)
}

/// The stream-tree pass (#663, [`tree`]) on what the rounds found for
/// `cores`: each member's verdict takes its tree's figure where that is
/// less. Applied once, by the outermost caller, after everything that runs
/// the analysis again has returned; it changes the verdicts and nothing
/// else (`rounds`, which [`Analysis::most_work`] reads, keeps the rounds'
/// outcomes). `refused` names why no tree is to be used, which each member
/// left with no bound then says.
pub fn with_trees(cores: &[Core], analysis: &mut Analysis, refused: Option<&str>) {
    #[cfg(test)]
    if NO_TREES.with(|n| n.get()) {
        return;
    }
    let charged = tail_charged(cores);
    let cores = charged.as_deref().unwrap_or(cores);
    if let Some(why) = refused {
        tree::refuse(cores, &mut analysis.verdicts, why);
        return;
    }
    let outside: HashMap<&str, Seen> = analysis
        .outside
        .iter()
        .map(|(n, s)| (n.as_str(), s.clone()))
        .collect();
    tree::apply(
        cores,
        &mut analysis.verdicts,
        analysis.settled,
        &outside,
        |core, thread, callback| {
            let t = &cores[core].threads[thread];
            Level {
                core,
                thread,
                rank: (t.dispatch == Dispatch::Ranked).then(|| t.callbacks[callback].rank),
            }
            .blocking(cores)
        },
    );
}

/// [`analyse`], with the latest each late timer's run ends from its nominal
/// tick (#549), which bounds when its messages leave.
fn analyse_ticked(cores: &[Core], ticks: &BTreeMap<String, Ns>) -> Analysis {
    // #234: every run is charged its tail; see `Callback::tail`.
    if let Some(charged) = tail_charged(cores) {
        return analyse_ticked(&charged, ticks);
    }
    let at = places(cores);
    let system = System {
        cores,
        at,
        ticks: ticks.clone(),
    };
    let senders: BTreeSet<&str> = cores
        .iter()
        .flat_map(|c| &c.threads)
        .flat_map(|t| &t.callbacks)
        .flat_map(|c| &c.releases)
        .filter_map(|r| match r {
            Release::After { callback, .. } => Some(callback.as_str()),
            Release::Every(_) => None,
        })
        .collect();
    let mut known: HashMap<&str, Known> = HashMap::new();
    let mut outside: HashMap<&str, Seen> = HashMap::new();
    let mut settled = false;
    let mut round = 0;
    let verdicts = loop {
        let next_outside = system.outside(&outside, &known, settled);
        // The callbacks whose window read no other callback's response.
        let mut independent: BTreeSet<String> = BTreeSet::new();
        let mut verdicts: Vec<Vec<Verdict>> = cores
            .iter()
            .enumerate()
            .map(|(core, c)| {
                let mut out = Vec::new();
                for (thread, t) in c.threads.iter().enumerate() {
                    // One window for each rank, or one for the thread.
                    let mut done: BTreeMap<Option<i64>, (Outcome, Vec<Share>, bool)> =
                        BTreeMap::new();
                    for cb in &t.callbacks {
                        let rank = match t.dispatch {
                            Dispatch::AnyOrder | Dispatch::Pooled => None,
                            Dispatch::Ranked => Some(cb.rank),
                        };
                        let level = Level { core, thread, rank };
                        let (outcome, shares, alone) = done
                            .entry(rank)
                            .or_insert_with(|| system.verdict(level, &next_outside));
                        if *alone {
                            independent.insert(cb.name.clone());
                        }
                        out.push(Verdict {
                            callback: cb.name.clone(),
                            best: cb.best.unwrap_or(0),
                            outcome: outcome.clone(),
                            shares: shares.clone(),
                        });
                    }
                }
                out
            })
            .collect();
        let names = cores
            .iter()
            .map(|c| c.threads.iter().flat_map(|t| &t.callbacks));
        let next: HashMap<&str, Known> = names
            .flatten()
            .zip(verdicts.iter().flatten())
            .map(|(c, v)| {
                let mut known = Known::of(&v.outcome);
                let &(core, thread, _) = &system.at[c.name.as_str()];
                // How late a callback's message is; asked at the end for the rest.
                if !known.overloaded
                    && senders.contains(c.name.as_str())
                    && let Some(run) = system.by_runs(core, thread, known.window, &next_outside)
                {
                    known.window = known.window.min(run.end);
                }
                (c.name.as_str(), known)
            })
            .collect();
        if next == known && next_outside == outside {
            if settled || outside.values().all(|s| !s.arrivals.is_empty()) {
                break (verdicts, true);
            }
            settled = true;
            continue;
        }
        round += 1;
        if round > ROUNDS + at_most(cores) {
            // Response times that keep raising each other have no bound.
            for v in verdicts.iter_mut().flatten() {
                if next.get(v.callback.as_str()) != known.get(v.callback.as_str()) {
                    // Also where this round's window never closed: the next starts
                    // again without it. A full CPU is one in every round.
                    v.outcome = Outcome::Unsettled;
                }
            }
            // Nor has anything whose window read a response that may still
            // move: one taken as seen from outside for a callback a message
            // releases. A window of stated releases, loads, sections and
            // costs, and of messages counted by what releases their producer
            // inside it, holds whatever the others' rounds come to (#659).
            let named = |o: fn(&Outcome) -> bool| -> Vec<&str> {
                verdicts
                    .iter()
                    .flatten()
                    .filter(|v| o(&v.outcome))
                    .map(|v| v.callback.as_str())
                    .collect()
            };
            let moving = named(|o| matches!(o, Outcome::Unsettled));
            let full = named(|o| matches!(o, Outcome::Overloaded));
            if !moving.is_empty() || !full.is_empty() {
                let why = if moving.is_empty() {
                    format!(
                        "response times that settle: {} have none, on a full CPU",
                        full.join(", ")
                    )
                } else {
                    format!(
                        "response times that settle: {} keep raising each other",
                        moving.join(", ")
                    )
                };
                for v in verdicts.iter_mut().flatten() {
                    if let Outcome::Bounded(x) = v.outcome
                        && !independent.contains(&v.callback)
                    {
                        v.outcome = Outcome::Unbounded {
                            missing: vec![why.clone()],
                            known: Some(x),
                        };
                    }
                }
            }
            break (verdicts, false);
        }
        known = next;
        outside = next_outside;
    };
    let (mut verdicts, settled) = verdicts;
    // Under `Ranked` each callback is also counted run by run, below its
    // rank's window (#492). Once, on what the rounds settled on: how late a
    // message is stays its sender's window.
    if settled {
        for (core, out) in verdicts.iter_mut().enumerate() {
            let callbacks = cores[core]
                .threads
                .iter()
                .enumerate()
                .flat_map(|(thread, t)| t.callbacks.iter().map(move |cb| (thread, t, cb)));
            for ((thread, t, cb), v) in callbacks.zip(out.iter_mut()) {
                let Outcome::Bounded(window) = v.outcome else {
                    continue;
                };
                if t.dispatch != Dispatch::Ranked {
                    continue;
                }
                let level = Level {
                    core,
                    thread,
                    rank: Some(cb.rank),
                };
                if let Some(run) = system.per_run(level, cb, window, &outside) {
                    v.outcome = Outcome::Bounded(run.end);
                    v.shares = run.shares;
                }
            }
        }
    }
    // The stream trees (#663) are applied by the outermost caller
    // ([`with_trees`]); `rounds` keeps what the rounds found.
    let rounds: Vec<Vec<Outcome>> = verdicts
        .iter()
        .map(|c| c.iter().map(|v| v.outcome.clone()).collect())
        .collect();
    let work = cores
        .iter()
        .map(|core| {
            let loads = core.loads.iter().filter_map(|l| match &l.work {
                Fact::Known(w) => Some(std::iter::once(*w).chain(l.also.iter().copied()).collect()),
                Fact::Missing(_) => None,
            });
            let callbacks = core
                .threads
                .iter()
                .flat_map(|t| &t.callbacks)
                .flat_map(|c| {
                    let seen = outside.get(c.name.as_str()).cloned().unwrap_or_default();
                    let Fact::Known(cost) = c.cost else {
                        return vec![];
                    };
                    let known = seen.arrivals.into_iter().filter_map(|a| match a {
                        Fact::Known(a) => Some(vec![(cost, a)]),
                        Fact::Missing(_) => None,
                    });
                    known.collect()
                });
            (loads.chain(callbacks).collect(), known_blocking(core))
        })
        .collect();
    let runs = system
        .at
        .iter()
        .filter_map(|(&name, &(core, thread, _))| {
            let limit = known.get(name).filter(|k| !k.overloaded)?.window;
            let run = system.by_runs(core, thread, limit, &outside)?;
            Some((name.to_string(), run))
        })
        .collect();
    let messages = outside
        .iter()
        .filter_map(|(name, seen)| match seen.arrivals.as_slice() {
            [Fact::Known(a)] if seen.missing.is_empty() => Some((name.to_string(), *a)),
            _ => None,
        })
        .collect();
    let streams = outside
        .iter()
        .filter(|(_, seen)| seen.per_release.len() > 1 && seen.missing.is_empty())
        .filter_map(|(name, seen)| {
            let each: Option<Vec<Arrival>> = seen.per_release.iter().copied().collect();
            Some((name.to_string(), each?))
        })
        .collect();
    let outside = outside
        .into_iter()
        .map(|(name, seen)| (name.to_string(), seen))
        .collect();
    Analysis {
        verdicts,
        rounds,
        settled,
        work,
        messages,
        streams,
        outside,
        runs,
        from_tick: BTreeMap::new(),
    }
}

/// Callbacks in all: a fact travels at most this many rounds.
fn at_most(cores: &[Core]) -> usize {
    let threads = cores.iter().flat_map(|c| &c.threads);
    threads.map(|t| t.callbacks.len()).sum()
}

impl Known {
    fn of(outcome: &Outcome) -> Self {
        match outcome {
            Outcome::Bounded(x) => Self {
                window: *x,
                ..Default::default()
            },
            Outcome::Unbounded { missing, known } => Self {
                window: known.unwrap_or(0),
                missing: missing.iter().cloned().collect(),
                overloaded: false,
            },
            Outcome::Overloaded | Outcome::Unsettled => Self {
                overloaded: true,
                ..Default::default()
            },
        }
    }
}

#[cfg(test)]
thread_local! {
    /// Leave out the stream-tree pass (#663), for the test that it feeds
    /// nothing back.
    static NO_TREES: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: Ns = 1_000_000;

    fn cb(name: &str, cost: Ns, period: Ns, jitter: Ns) -> Callback {
        Callback {
            name: name.into(),
            cost: Fact::Known(cost * MS),
            best: None,
            rank: 0,
            tail: 0,
            releases: vec![Release::Every(Fact::Known(Arrival {
                period: period * MS,
                jitter: jitter * MS,
            }))],
        }
    }
    fn thread(name: &str, priority: i32, callbacks: Vec<Callback>) -> Thread {
        Thread {
            name: name.into(),
            priority,
            dispatch: Dispatch::AnyOrder,
            callbacks,
            missing: vec![],
        }
    }
    fn one(core: &Core) -> Vec<Verdict> {
        analyse(std::slice::from_ref(core)).verdicts.remove(0)
    }
    fn bounds(core: &Core) -> Vec<Option<u64>> {
        one(core)
            .iter()
            .map(|v| match v.outcome {
                Outcome::Bounded(x) => Some(x / MS),
                _ => None,
            })
            .collect()
    }

    /// A late timer's end from its tick is given only for a bounded verdict
    /// (#549): the pool reads nothing else, so an unbounded timer's figure
    /// never reaches a message's release. The attack cannot see this rule:
    /// where an unbounded figure was taken, the release it was missing became
    /// known in the next round and the figures held.
    #[test]
    fn a_timer_s_end_from_its_tick_is_given_only_where_it_is_bounded() {
        let core = Core {
            threads: vec![thread("t", 2, vec![cb("t", 2, 10, 0)])],
            ..Default::default()
        };
        let timers = BTreeMap::from([("t".to_string(), Fact::Known(50_000))]);
        let found = analyse_timers(&[core], &timers);
        let v = &found.analysis.verdicts[0][0];
        assert!(matches!(v.outcome, Outcome::Bounded(_)), "{v:?}");
        let end = found
            .analysis
            .bounded_from_tick(v)
            .expect("a late timer's end");
        assert_eq!(found.analysis.from_tick.get("t"), Some(&end));
        for outcome in [
            Outcome::Unbounded {
                missing: vec!["x".into()],
                known: Some(end),
            },
            Outcome::Overloaded,
            Outcome::Unsettled,
        ] {
            let mut v = v.clone();
            v.outcome = outcome;
            assert_eq!(
                found.analysis.bounded_from_tick(&v),
                None,
                "{:?}",
                v.outcome
            );
        }
    }

    /// A timer's own jitter is the most its releases state, and none
    /// where any release is not a known period and jitter, or the callback
    /// is not there: an unknown jitter is never read as 0 (#549).
    #[test]
    fn a_timer_s_own_jitter_is_none_where_any_release_is_unknown() {
        let core = |releases: Vec<Release>| {
            let mut t = cb("t", 2, 10, 0);
            t.releases = releases;
            vec![Core {
                threads: vec![thread("t", 2, vec![t])],
                ..Default::default()
            }]
        };
        let every = |jitter: Ns| {
            Release::Every(Fact::Known(Arrival {
                period: 10 * MS,
                jitter,
            }))
        };
        assert_eq!(own_jitter(&core(vec![every(3)]), "t"), Some(3));
        assert_eq!(own_jitter(&core(vec![every(3), every(5)]), "t"), Some(5));
        assert_eq!(own_jitter(&core(vec![every(0)]), "t"), Some(0));
        assert_eq!(own_jitter(&core(vec![every(3)]), "u"), None);
        assert_eq!(own_jitter(&core(vec![]), "t"), None);
        let missing = Release::Every(Fact::Missing("its period".into()));
        assert_eq!(
            own_jitter(&core(vec![every(3), missing.clone()]), "t"),
            None
        );
        assert_eq!(own_jitter(&core(vec![missing]), "t"), None);
        let message = Release::After {
            callback: "p".into(),
            transit: Fact::Known(0),
        };
        assert_eq!(own_jitter(&core(vec![every(3), message]), "t"), None);
    }

    /// The guard the rule rests on: a timer whose release is missing (one a
    /// pool's callback releases while that callback's own release waits on
    /// the timer, #549's first run) is not bounded, so its end from its tick,
    /// a figure against a release nobody knows, is never given.
    #[test]
    fn a_timer_whose_release_is_missing_gives_no_end_from_its_tick() {
        let mut t = cb("t", 2, 10, 0);
        t.releases = vec![Release::Every(Fact::Missing(
            "a response time for t".into(),
        ))];
        let core = Core {
            threads: vec![thread("t", 2, vec![t])],
            ..Default::default()
        };
        let timers = BTreeMap::from([("t".to_string(), Fact::Known(50_000))]);
        let found = analyse_timers(&[core], &timers);
        let v = &found.analysis.verdicts[0][0];
        assert!(!matches!(v.outcome, Outcome::Bounded(_)), "{v:?}");
        assert_eq!(found.analysis.bounded_from_tick(v), None);
    }

    /// Burns and Wellings, Real-Time Systems and Programming Languages, the
    /// fixed-priority example with C = 3, 3, 5 and T = 7, 12, 20: responses 3,
    /// 6 and 20. Where a thread's busy window holds one job of its own, the
    /// bound is the exact response time.
    #[test]
    fn a_textbook_task_set() {
        let core = Core {
            threads: vec![
                thread("a", 3, vec![cb("a", 3, 7, 0)]),
                thread("b", 2, vec![cb("b", 3, 12, 0)]),
                thread("c", 1, vec![cb("c", 5, 20, 0)]),
            ],
            ..Default::default()
        };
        assert_eq!(bounds(&core), [Some(3), Some(6), Some(20)]);
    }

    #[test]
    fn a_window_that_ends_at_a_release_does_not_count_it() {
        let a = Arrival {
            period: 10,
            jitter: 0,
        };
        assert_eq!(
            [1, 9, 10, 11, 20, 21].map(|w| a.eta(w).unwrap()),
            [1, 1, 1, 2, 2, 3]
        );
        let late = Arrival {
            period: 10,
            jitter: 1,
        };
        assert_eq!([9, 10].map(|w| late.eta(w).unwrap()), [1, 2]);
    }

    #[test]
    fn equal_priorities_blocking_and_jitter_all_delay() {
        let two = |jitter| Core {
            threads: vec![
                thread("a", 1, vec![cb("a", 3, 10, jitter)]),
                thread("b", 1, vec![cb("b", 4, 20, 0)]),
            ],
            blocking: vec![Blocking {
                name: "kernel".into(),
                longest: Fact::Known(2 * MS),
            }],
            ..Default::default()
        };
        assert_eq!(bounds(&two(0)), [Some(9), Some(9)]);
        assert_eq!(bounds(&two(2)), [Some(12), Some(12)], "a second release");
    }

    #[test]
    fn a_missing_fact_is_named_only_where_it_can_delay() {
        let mut low = thread("low", 1, vec![cb("low", 1, 10, 0)]);
        low.callbacks[0].cost = Fact::Missing("the cost of low".into());
        let core = Core {
            threads: vec![thread("high", 2, vec![cb("high", 1, 10, 0)]), low],
            ..Default::default()
        };
        let v = one(&core);
        assert_eq!(v[0].outcome, Outcome::Bounded(MS));
        assert_eq!(
            v[1].outcome,
            Outcome::Unbounded {
                missing: vec!["the cost of low".into()],
                known: Some(MS)
            }
        );
    }

    #[test]
    fn a_full_cpu_and_a_zero_period_are_no_bound() {
        let full = Core {
            threads: vec![thread("a", 1, vec![cb("a", 6, 10, 0), cb("b", 6, 10, 0)])],
            ..Default::default()
        };
        assert_eq!(one(&full)[0].outcome, Outcome::Overloaded);
        let zero = Core {
            threads: vec![thread("a", 1, vec![cb("a", 1, 0, 0)])],
            ..Default::default()
        };
        assert_eq!(one(&zero)[0].outcome, Outcome::Overloaded);
    }

    #[test]
    fn a_load_delays_only_the_threads_it_is_above() {
        let core = Core {
            threads: vec![
                thread("a", 5, vec![cb("a", 1, 10, 0)]),
                thread("b", 3, vec![cb("b", 1, 10, 0)]),
            ],
            loads: vec![Load {
                name: "server".into(),
                above: Some(4),
                also: Vec::new(),
                work: Fact::Known((
                    2 * MS,
                    Arrival {
                        period: 100 * MS,
                        jitter: 0,
                    },
                )),
                after: None,
            }],
            ..Default::default()
        };
        assert_eq!(bounds(&core), [Some(1), Some(4)]);
    }

    fn after(name: &str, cost: Ns, producer: &str, transit: Ns) -> Callback {
        Callback {
            name: name.into(),
            cost: Fact::Known(cost * MS),
            best: None,
            rank: 0,
            tail: 0,
            releases: vec![Release::After {
                callback: producer.into(),
                transit: Fact::Known(transit * MS),
            }],
        }
    }

    /// A callback that messages from `STREAMS` producers on another CPU
    /// release is bounded; one stream more is refused, naming why (#34).
    #[test]
    fn a_callback_released_by_more_than_streams_producers_has_no_bound() {
        let system = |producers: usize| {
            let senders = Core {
                threads: (0..producers)
                    .map(|i| {
                        let name = format!("p{i}");
                        thread(&name, 2, vec![cb(&name, 0, 1000, 0)])
                    })
                    .collect(),
                ..Default::default()
            };
            let mut c = after("c", 1, "p0", 0);
            c.releases = (0..producers)
                .map(|i| Release::After {
                    callback: format!("p{i}"),
                    transit: Fact::Known(0),
                })
                .collect();
            let receiver = Core {
                threads: vec![thread("c", 2, vec![c])],
                ..Default::default()
            };
            analyse(&[senders, receiver]).verdicts[1][0].outcome.clone()
        };
        assert!(
            matches!(system(STREAMS), Outcome::Bounded(_)),
            "{:?}",
            system(STREAMS)
        );
        match system(STREAMS + 1) {
            Outcome::Unbounded { missing, .. } => {
                assert!(missing.iter().any(|m| m.contains("ways")), "{missing:?}")
            }
            other => panic!("{other:?}"),
        }
    }

    /// A message whose transit is not stated is not stated as a period and a
    /// jitter: the certificate keeps the callback released by the message
    /// (#34).
    #[test]
    fn a_message_with_a_fact_missing_is_not_stated() {
        let core = |transit: Fact<Ns>| Core {
            threads: vec![
                thread("p", 3, vec![cb("p", 1, 10, 0)]),
                thread(
                    "c",
                    2,
                    vec![Callback {
                        releases: vec![Release::After {
                            callback: "p".into(),
                            transit,
                        }],
                        ..after("c", 1, "p", 0)
                    }],
                ),
            ],
            ..Default::default()
        };
        let released = |core: &Core| {
            let stated = analyse(std::slice::from_ref(core)).stated(core);
            matches!(
                stated.threads[1].callbacks[0].releases.as_slice(),
                [Release::Every(_)]
            )
        };
        assert!(released(&core(Fact::Known(MS))));
        assert!(!released(&core(Fact::Missing("its transit".into()))));
    }

    /// `last` follows `mid` and is more urgent, so each delays the other. By
    /// lateness alone the two would raise each other without end at this load.
    #[test]
    fn a_consumer_in_its_producers_window_is_counted_by_the_source() {
        let core = Core {
            threads: vec![
                thread("first", 3, vec![cb("first", 3, 20, 0)]),
                thread("mid", 1, vec![after("mid", 8, "first", 1)]),
                thread("last", 2, vec![after("last", 4, "mid", 1)]),
            ],
            ..Default::default()
        };
        // mid: 3 + 8 + 4, and 1 + 1 on the way. last: up to 22 late, so two of
        // it, and first.
        assert_eq!(bounds(&core), [Some(3), Some(17), Some(11)]);
    }

    /// The same with a kernel section of 1: charged once, and once more for
    /// each message on its way, since the CPU may go idle while it is (#0127,
    /// a mutant that dropped the second charge survived). mid: 17 + 1 + 2.
    #[test]
    fn blocking_is_charged_again_for_each_message_on_its_way() {
        let core = Core {
            threads: vec![
                thread("first", 3, vec![cb("first", 3, 20, 0)]),
                thread("mid", 1, vec![after("mid", 8, "first", 1)]),
                thread("last", 2, vec![after("last", 4, "mid", 1)]),
            ],
            blocking: vec![Blocking {
                name: "kernel".into(),
                longest: Fact::Known(MS),
            }],
            ..Default::default()
        };
        assert_eq!(bounds(&core)[1], Some(20));
    }

    /// Response times that keep raising each other through messages, across
    /// CPUs, never settle: the analysis stops after its round limit and gives
    /// no bound (#0127; no test reached that branch, and ten mutants survived
    /// in it). `x` on CPU 1 follows `l`, and `h` follows `x` above `l` on CPU 0.
    /// `h` is late by `x`'s response, and `x` by `l`'s, so each round `l`'s
    /// window lets in more of `h`, which makes `h` later still: at a cost of
    /// 4.5 ms in 10 ms the window grows by about one release of `h` a round,
    /// slowly enough that it is still far from the horizon at the limit.
    #[test]
    fn response_times_that_never_settle_give_no_bound() {
        let every = |period| Release::Every(Fact::Known(Arrival { period, jitter: 0 }));
        let follows = |producer: &str| Release::After {
            callback: producer.into(),
            transit: Fact::Known(0),
        };
        let callback = |name: &str, cost, release| Callback {
            name: name.into(),
            cost: Fact::Known(cost),
            best: None,
            rank: 0,
            tail: 0,
            releases: vec![release],
        };
        let cores = [
            Core {
                threads: vec![
                    thread("h", 2, vec![callback("h", 4_500_000, follows("x"))]),
                    // Two on its thread, so its runs are not counted one by one.
                    thread(
                        "l",
                        1,
                        vec![
                            callback("l", MS, every(10 * MS)),
                            callback("also", 1, every(HORIZON)),
                        ],
                    ),
                ],
                ..Default::default()
            },
            Core {
                threads: vec![thread("x", 1, vec![callback("x", 100_001, follows("l"))])],
                ..Default::default()
            },
        ];
        let verdicts = analyse(&cores).verdicts;
        let outcome = |c: usize, i: usize| verdicts[c][i].outcome.clone();
        // What still moved in the last round never settled, on a CPU that is
        // far from full ...
        for i in 0..3 {
            assert_eq!(outcome(0, i), Outcome::Unsettled);
        }
        // ... and what waits for it has no bound, naming why and what still
        // moves (#659): `x` read `l`'s response.
        let Outcome::Unbounded { missing, .. } = outcome(1, 0) else {
            panic!("{:?}", outcome(1, 0));
        };
        assert_eq!(
            missing,
            ["response times that settle: h, l, also keep raising each other"]
        );
    }

    /// Under `Ranked` a callback is counted run by run (#492). `lo`'s window
    /// is 16 ms, and holds four of its runs: run `q` is released no earlier
    /// than `5q - 4` ms after the first, and ends by 4, 8, 12 and 16 ms. So
    /// none responds in more than 7 ms (run 1, released at 1 ms, ends by 8).
    /// Any order keeps the window: it does not keep one callback's runs in
    /// order.
    #[test]
    fn a_ranked_callback_is_counted_run_by_run() {
        let mut core = Core {
            threads: vec![
                thread("hi", 2, vec![cb("hi", 2, 4, 0)]),
                thread("lo", 1, vec![cb("lo", 2, 5, 4)]),
            ],
            ..Default::default()
        };
        assert_eq!(bounds(&core), [Some(2), Some(16)], "the window");
        core.threads[1].dispatch = Dispatch::Ranked;
        assert_eq!(bounds(&core), [Some(2), Some(7)]);
        // What makes it: two of its runs and two of `hi`'s in 8 ms.
        let shares = &one(&core)[1].shares;
        let times = |n: &str| shares.iter().find(|s| s.name == n).map(|s| s.times);
        assert_eq!((times("lo"), times("hi")), (Some(2), Some(2)), "{shares:?}");
        let mut r = simulate::Random::new(7);
        for picks in [simulate::Picks::Snapshot, simulate::Picks::Random] {
            for dense in [true, false] {
                let seen = simulate::longest_responses(&core, picks, dense, 4_000 * MS, &mut r);
                assert!(seen.longest[1] <= 7 * MS, "{:?}", seen.longest);
            }
        }
    }

    /// What makes a window, for a reader: the textbook set's lowest thread is
    /// a three times, b twice and itself once.
    #[test]
    fn a_window_names_what_makes_it() {
        let core = Core {
            threads: vec![
                thread("a", 3, vec![cb("a", 3, 7, 0)]),
                thread("b", 2, vec![cb("b", 3, 12, 0)]),
                thread("c", 1, vec![cb("c", 5, 20, 0)]),
            ],
            ..Default::default()
        };
        let shares: Vec<(String, u64, Ns)> = one(&core)[2]
            .shares
            .iter()
            .map(|s| (s.name.clone(), s.times, s.total / MS))
            .collect();
        assert_eq!(
            shares,
            [("a".into(), 3, 9), ("b".into(), 2, 6), ("c".into(), 1, 5)]
        );
    }

    /// The most work in a window: two 4 ms callbacks every 10 ms, the CPU busy
    /// for up to 8 ms before the window. A window of 10 ms that starts 1 ns
    /// after a release meets both runs of the next one: 16 ms, less the 1 ns
    /// already done.
    const US: Ns = 1_000;

    /// A host term as `ros_launch_resolve` builds it: each pair's cost may
    /// fall at the end of one period and the start of the next.
    fn windows(pairs: &[(Ns, Ns)]) -> Load {
        let pair = |&(cost, period): &(Ns, Ns)| {
            (
                cost,
                Arrival {
                    period,
                    jitter: period - cost,
                },
            )
        };
        Load {
            name: "middleware".into(),
            above: None,
            work: Fact::Known(pair(&pairs[0])),
            also: pairs[1..].iter().map(pair).collect(),
            after: None,
        }
    }

    fn bound_with(callback: Callback, load: Load) -> Ns {
        let core = Core {
            threads: vec![thread("t", 10, vec![callback])],
            loads: vec![load],
            ..Default::default()
        };
        match analyse(&[core]).verdicts[0][0].outcome {
            Outcome::Bounded(x) => x,
            ref o => panic!("{o:?}"),
        }
    }

    /// #161, with the rt_av_demo trace's rows: a short window charges the
    /// 10 ms row (twice, 3.33 ms) where the 100 ms row would charge 3.88 ms,
    /// and a long one keeps the 100 ms row's rate where the 10 ms row would
    /// charge five bursts. Either way the least, never above either alone.
    #[test]
    fn several_windows_charge_the_least() {
        let rows = [(1666 * US, 10 * MS), (3882 * US, 100 * MS)];
        for (cost, period, want) in [(5, 50, 8332 * US), (30, 200, 37764 * US)] {
            let both = bound_with(cb("t", cost, period, 0), windows(&rows));
            let short = bound_with(cb("t", cost, period, 0), windows(&rows[..1]));
            let long = bound_with(cb("t", cost, period, 0), windows(&rows[1..]));
            assert_eq!(both, want, "{cost} {period}: {short} {long}");
            assert!(both <= short && both <= long, "{both} {short} {long}");
            assert!(both < short.max(long));
        }
    }

    /// A burst is charged in full in a window shorter than the term's
    /// period, never a share of it (16.7% of 1 ms would be 0.17 ms): with a
    /// 1 ms callback the window holds two bursts of 1.666 ms, one at the end
    /// of a period and one at the start of the next, so 4.332 ms.
    #[test]
    fn a_burst_inside_a_short_window_is_charged_in_full() {
        let rows = [(1666 * US, 10 * MS), (3882 * US, 100 * MS)];
        assert_eq!(bound_with(cb("t", 1, 50, 0), windows(&rows)), 4332 * US);
    }

    /// More work in any one pair never shortens a bound.
    #[test]
    fn a_larger_window_cost_never_shortens_a_bound() {
        let mut last = [0; 2];
        for extra in (0..2000).step_by(100) {
            for (i, last) in last.iter_mut().enumerate() {
                let mut rows = [(1666 * US, 10 * MS), (3882 * US, 100 * MS)];
                rows[i].0 += extra * US;
                let b = bound_with(cb("t", 30, 200, 0), windows(&rows));
                assert!(b >= *last, "pair {i} +{extra} us: {b} < {last}");
                *last = b;
            }
        }
    }

    #[test]
    fn the_most_work_in_a_window() {
        let core = Core {
            threads: vec![
                thread("a", 2, vec![cb("a", 4, 10, 0)]),
                thread("b", 1, vec![cb("b", 4, 10, 0)]),
            ],
            ..Default::default()
        };
        let found = analyse(std::slice::from_ref(&core));
        assert_eq!(found.most_work(0, 10 * MS), Some(16 * MS - 1));
        assert_eq!(found.most_work(0, 12 * MS), Some(16 * MS));
    }

    /// A message almost a period on its way meets the next, prompt one.
    #[test]
    fn a_late_message_and_the_next_are_both_counted() {
        let core = |transit| Core {
            threads: vec![
                thread("p", 3, vec![cb("p", 10, 100, 0)]),
                thread("c", 2, vec![after("c", 10, "p", transit)]),
                thread("v", 1, vec![cb("v", 5, 97, 0)]),
            ],
            ..Default::default()
        };
        assert_eq!(bounds(&core(90))[2], Some(35));
        assert_eq!(bounds(&core(0))[2], Some(25));
        let mut r = simulate::Random::new(1);
        let picks = simulate::Picks::Snapshot;
        let seen =
            simulate::longest_responses(&core(90), picks, false, 400_000 * MS, &mut r).longest;
        assert!((26..=35).contains(&(seen[2] / MS)), "{seen:?}");
    }

    #[test]
    fn a_message_crosses_to_another_cpu() {
        let a = Core {
            threads: vec![thread("a", 1, vec![cb("a", 5, 20, 0)])],
            ..Default::default()
        };
        let b = Core {
            threads: vec![thread("b", 1, vec![after("b", 5, "a", 1)])],
            ..Default::default()
        };
        let found = analyse(&[a.clone(), b.clone()]);
        assert_eq!(found.verdicts[1][0].outcome, Outcome::Bounded(5 * MS));
        // Releases up to 6 late: two in 25 ms.
        assert_eq!(found.most_work(1, 25 * MS), Some(10 * MS));
        let mut lost = a;
        lost.threads[0].callbacks[0].cost = Fact::Missing("the cost of a".into());
        let v = &analyse(&[lost, b]).verdicts[1][0];
        assert!(matches!(&v.outcome, Outcome::Unbounded { missing, .. }
            if missing == &["the cost of a".to_string()]));
    }

    #[test]
    fn a_cycle_of_messages_has_no_bound() {
        let core = Core {
            threads: vec![
                thread("a", 1, vec![after("a", 1, "b", 0)]),
                thread("b", 2, vec![after("b", 1, "a", 0)]),
            ],
            ..Default::default()
        };
        for v in one(&core) {
            assert!(!matches!(v.outcome, Outcome::Bounded(_)), "{v:?}");
        }
        let mut fed = core;
        let every = cb("x", 1, 20, 0).releases;
        fed.threads[0].callbacks[0].releases.extend(every);
        for v in one(&fed) {
            assert!(!matches!(v.outcome, Outcome::Bounded(_)), "{v:?}");
        }
    }

    /// Three callbacks of one ranked thread under a more urgent one. The middle:
    /// itself, the urgent one, and whichever less urgent one is running.
    #[test]
    fn a_rank_waits_for_one_less_urgent_callback() {
        let ranked = |rank, c: Callback| Callback { rank, ..c };
        let mut core = Core {
            threads: vec![
                thread(
                    "t",
                    1,
                    vec![
                        ranked(3, cb("urgent", 1, 50, 0)),
                        ranked(2, cb("middle", 2, 50, 0)),
                        ranked(1, cb("slow", 9, 50, 0)),
                        ranked(1, cb("other", 4, 50, 0)),
                    ],
                ),
                thread("above", 2, vec![cb("above", 1, 20, 0)]),
            ],
            ..Default::default()
        };
        assert_eq!(bounds(&core)[0], Some(17), "any order: everything once");
        core.threads[0].dispatch = Dispatch::Ranked;
        assert_eq!(
            bounds(&core),
            [Some(11), Some(13), Some(17), Some(17), Some(1)]
        );
    }

    /// #34: what may hold the CPU once ahead of a rank's window is the core's
    /// known critical sections together with the longest less urgent callback
    /// of its thread: the two add. A missing section or cost adds nothing.
    #[test]
    fn a_ranks_blocking_is_the_cores_sections_and_the_longest_less_urgent_callback() {
        let ranked = |rank, c: Callback| Callback { rank, ..c };
        let missing = Callback {
            cost: Fact::Missing("cost".into()),
            ..ranked(0, cb("unknown", 1, 100, 0))
        };
        let cores = [Core {
            threads: vec![Thread {
                dispatch: Dispatch::Ranked,
                ..thread(
                    "t",
                    1,
                    vec![
                        ranked(3, cb("urgent", 1, 100, 0)),
                        ranked(2, cb("middle", 7, 100, 0)),
                        ranked(1, cb("slow", 4, 100, 0)),
                        missing,
                    ],
                )
            }],
            blocking: vec![
                Blocking {
                    name: "lock".into(),
                    longest: Fact::Known(10 * MS),
                },
                Blocking {
                    name: "other".into(),
                    longest: Fact::Known(3 * MS),
                },
                Blocking {
                    name: "unstated".into(),
                    longest: Fact::Missing("its longest hold".into()),
                },
            ],
            ..Default::default()
        }];
        let at = |rank| Level {
            core: 0,
            thread: 0,
            rank,
        };
        // 10 + 3 of sections, and the middle one (7), the longest below rank 3.
        assert_eq!(at(Some(3)).blocking(&cores), 20 * MS);
        // Below rank 2 only the slow one (4).
        assert_eq!(at(Some(2)).blocking(&cores), 17 * MS);
        // Nothing below the least urgent; a thread with no rank has none.
        assert_eq!(at(Some(0)).blocking(&cores), 13 * MS);
        assert_eq!(at(None).blocking(&cores), 13 * MS);
    }

    /// #34: `shorter` is a response strictly below the window. Where counting
    /// the runs one by one gives the window itself, there is nothing shorter.
    #[test]
    fn a_run_by_run_end_equal_to_the_window_is_not_shorter() {
        for dispatch in [Dispatch::AnyOrder, Dispatch::Ranked] {
            let core = Core {
                threads: vec![Thread {
                    dispatch,
                    ..thread("t", 1, vec![cb("alone", 3, 10, 0)])
                }],
                ..Default::default()
            };
            let analysis = analyse(std::slice::from_ref(&core));
            let v = &analysis.verdicts[0][0];
            assert_eq!(v.outcome, Outcome::Bounded(3 * MS));
            assert_eq!(analysis.shorter(v), None, "{dispatch:?}");
        }
    }

    #[test]
    fn the_callback_already_running_is_met() {
        let core = Core {
            threads: vec![Thread {
                dispatch: Dispatch::Ranked,
                ..thread(
                    "t",
                    1,
                    vec![
                        Callback {
                            rank: 2,
                            tail: 0,
                            ..cb("urgent", 1, 50, 0)
                        },
                        Callback {
                            rank: 1,
                            tail: 0,
                            ..cb("slow", 9, 47, 0)
                        },
                        Callback {
                            rank: 1,
                            tail: 0,
                            ..cb("other", 9, 53, 0)
                        },
                    ],
                )
            }],
            ..Default::default()
        };
        assert_eq!(bounds(&core)[0], Some(10));
        let mut r = simulate::Random::new(1);
        let picks = simulate::Picks::Snapshot;
        let seen = simulate::longest_responses(&core, picks, false, 400_000 * MS, &mut r);
        // One of the two, never both.
        assert!(
            (9..=10).contains(&(seen.longest[0] / MS)),
            "{:?}",
            seen.longest
        );
    }

    /// #663: the stream-tree pass feeds nothing back. With and without it,
    /// on seed 2741 (whose bounds only the trees give), everything the
    /// analysis carries besides its verdicts is the same: the rounds, the
    /// releases seen from outside each CPU, the stated messages, the runs and
    /// the most work, and only verdicts differ.
    #[test]
    fn the_tree_pass_changes_only_the_verdicts() {
        let core = crate::tree::tests_seed_2741();
        let with = analyse(std::slice::from_ref(&core));
        NO_TREES.with(|n| n.set(true));
        let without = analyse(std::slice::from_ref(&core));
        NO_TREES.with(|n| n.set(false));
        assert_ne!(with.verdicts, without.verdicts, "the trees lower seed 2741");
        assert_eq!(with.rounds, without.rounds);
        assert_eq!(with.work, without.work);
        assert_eq!(with.messages, without.messages);
        assert_eq!(with.outside, without.outside);
        assert_eq!(with.runs, without.runs);
        assert_eq!(with.from_tick, without.from_tick);
        for w in [3_000, 20_000] {
            assert_eq!(with.most_work(0, w), without.most_work(0, w));
        }
    }

    /// #663: the trees feed neither loop that runs the analysis again. A
    /// timer set late that only its tree bounds (seed 3206 of the tree
    /// attack, with a section of 50 before its sleep): its end, which the
    /// next round's ticks are built from, comes from the rounds alone, so
    /// the timers' ends, lateness and the analysis they return are the same
    /// with and without the pass, and the timer has no bound from them.
    /// Only [`with_trees`], applied after, bounds it.
    #[test]
    fn a_late_timer_bounded_only_by_its_tree_gives_no_end() {
        let every = |period, jitter| Release::Every(Fact::Known(Arrival { period, jitter }));
        let after = |c: &str, transit| Release::After {
            callback: c.into(),
            transit: Fact::Known(transit),
        };
        let cb = |name: &str, cost, rank, release| Callback {
            name: name.into(),
            cost: Fact::Known(cost),
            best: Some(cost),
            tail: 0,
            rank,
            releases: vec![release],
        };
        let thread = |name: &str, callbacks| Thread {
            name: name.into(),
            priority: 2,
            dispatch: Dispatch::Ranked,
            callbacks,
            missing: vec![],
        };
        let core = Core {
            threads: vec![
                thread(
                    "t0",
                    vec![
                        cb("t0/c0", 226, 2, every(2000, 1709)),
                        cb("t0/c1", 214, 2, after("t0/c0", 0)),
                    ],
                ),
                thread("t1", vec![cb("t1/c0", 230, 1, after("t0/c1", 1484))]),
                thread("t2", vec![cb("t2/c0", 229, 1, after("t1/c0", 0))]),
            ],
            loads: vec![Load {
                name: "load0".into(),
                above: None,
                work: Fact::Known((
                    193,
                    Arrival {
                        period: 30_000,
                        jitter: 18_115,
                    },
                )),
                also: vec![],
                after: None,
            }],
            blocking: vec![],
        };
        let timers: BTreeMap<String, Fact<Ns>> = [("t0/c0".to_string(), Fact::Known(50))].into();
        let with = analyse_timers(std::slice::from_ref(&core), &timers);
        NO_TREES.with(|n| n.set(true));
        let without = analyse_timers(std::slice::from_ref(&core), &timers);
        NO_TREES.with(|n| n.set(false));
        assert_eq!(with, without, "the timers' loop reads no tree");
        assert!(
            with.late.contains_key("t0/c0"),
            "the timer is set late: {:?}",
            with.late
        );
        let of = |a: &Analysis| {
            a.verdicts[0]
                .iter()
                .find(|v| v.callback == "t0/c0")
                .map(|v| v.outcome.clone())
                .unwrap()
        };
        assert!(
            !matches!(of(&with.analysis), Outcome::Bounded(_)),
            "{:?}",
            of(&with.analysis)
        );
        assert!(
            with.analysis.from_tick.is_empty(),
            "no end from a tree: {:?}",
            with.analysis.from_tick
        );
        let mut treed = with.clone();
        with_trees(&treed.cores.clone(), &mut treed.analysis, None);
        assert!(
            matches!(of(&treed.analysis), Outcome::Bounded(_)),
            "{:?}",
            of(&treed.analysis)
        );
        assert_eq!(treed.late, with.late);
        assert_eq!(treed.ends, with.ends);
        assert_eq!(treed.analysis.from_tick, with.analysis.from_tick);
        assert_eq!(treed.analysis.rounds, with.analysis.rounds);
        assert_eq!(treed.analysis.outside, with.analysis.outside);
    }

    /// #663: a pool beside a tree settles on the rounds alone. Its verdicts,
    /// its serialised core, what is above it and the CPUs' analysis are the
    /// same with and without the pass; the trees are applied after, by the
    /// caller.
    #[test]
    fn a_pool_beside_a_tree_settles_on_the_rounds() {
        use crate::pool::{Pool, settle};
        let core = crate::tree::tests_seed_2741();
        let pool = Pool {
            set: vec![0],
            label: "CPUs [0]".into(),
            thread: Thread {
                name: "pool".into(),
                priority: 1,
                dispatch: Dispatch::Pooled,
                callbacks: vec![Callback {
                    name: "pool/c".into(),
                    cost: Fact::Known(50),
                    best: Some(50),
                    releases: vec![Release::Every(Fact::Known(Arrival {
                        period: 20_000,
                        jitter: 0,
                    }))],
                    rank: 0,
                    tail: 10,
                }],
                missing: vec![],
            },
            wake: Fact::Known(0),
            pinned: None,
        };
        let run = || {
            settle(
                std::slice::from_ref(&core),
                std::slice::from_ref(&pool),
                |c| analyse_timers(c, &BTreeMap::new()),
                |t: &Timed| (&t.analysis, t.cores.as_slice()),
                |t: &mut Timed| &mut t.analysis,
            )
        };
        let with = run();
        NO_TREES.with(|n| n.set(true));
        let without = run();
        NO_TREES.with(|n| n.set(false));
        assert_eq!(with.pools, without.pools);
        assert_eq!(with.serialised, without.serialised);
        assert_eq!(with.above, without.above);
        assert_eq!(with.fed, without.fed);
        assert_eq!(with.cpus, without.cpus);
        assert!(
            !with.cpus.analysis.verdicts[0].iter().any(|v| v
                .shares
                .iter()
                .any(|s| s.name.starts_with(crate::tree::TREE))),
            "no tree inside the pool's settling"
        );
    }
}
