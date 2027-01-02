//! How long a process holds its pthread locks (play_launch #124, part (a)).
//!
//! The library is `src/locks.c`, preloaded only into the processes
//! `interception.locks` names; play_launch's interceptor reads its table
//! (`pl_locks_take`) and reports it. This crate links the same file so that
//! its test measures the shipped code: what it keeps and what it costs.

/// One lock's row, as `pl_locks_take` fills it.
#[repr(C)]
#[derive(Default, Clone, Copy, Debug)]
pub struct Row {
    pub lock: u64,
    pub holds: u64,
    pub off_cpu: u64,
    pub max_wall: u64,
    pub max_cpu: u64,
    pub site: u32,
    pub lib: u8,
    pub kind: u8,
}

/// One (lock, thread) row, as `pl_locks_user_take` fills it.
#[repr(C)]
#[derive(Default, Clone, Copy, Debug)]
pub struct UserRow {
    pub lock: u64,
    pub holds: u64,
    pub max_wall: u64,
    pub waits: u64,
    pub max_wait: u64,
    pub generation: u32,
    pub serial: u32,
}

/// One (lock, waiter, holder) row, as `pl_locks_holder_take` fills it.
#[repr(C)]
#[derive(Default, Clone, Copy, Debug)]
pub struct HolderRow {
    pub lock: u64,
    pub waits: u64,
    pub max_wait: u64,
    pub generation: u32,
    pub serial: u32,
    pub holder: i32,
}

unsafe extern "C" {
    pub fn pl_locks_enable(mode: libc::c_int);
    pub fn pl_locks_take(i: usize, out: *mut Row) -> libc::c_int;
    pub fn pl_locks_site(site: u32) -> *const libc::c_void;
    pub fn pl_locks_lost() -> u64;
    pub fn pl_locks_user_take(i: usize, out: *mut UserRow) -> libc::c_int;
    pub fn pl_locks_users_lost() -> u64;
    pub fn pl_locks_thread(serial: u32, tid: *mut i32, alive: *mut libc::c_int) -> libc::c_int;
    pub fn pl_locks_generations() -> u64;
    pub fn pl_locks_owner_readable() -> libc::c_int;
    pub fn pl_locks_set_owner_readable(ok: libc::c_int);
    pub fn pl_locks_holder_take(i: usize, out: *mut HolderRow) -> libc::c_int;
    pub fn pl_real_mutex_lock(m: *mut libc::pthread_mutex_t) -> libc::c_int;
    pub fn pl_real_mutex_unlock(m: *mut libc::pthread_mutex_t) -> libc::c_int;
    pub fn pl_locks_yields_holding() -> u64;
    pub fn pl_real_sched_yield() -> libc::c_int;
    pub fn pl_locks_nest_take(i: usize, out: *mut NestRow) -> libc::c_int;
    pub fn pl_locks_blocked_take(
        n: u64,
        lock: *mut u64,
        site: *mut u32,
        tid: *mut i32,
        from: *mut u64,
        to: *mut u64,
    ) -> libc::c_int;
    pub fn pl_locks_start_take(i: usize, tid: *mut i32, site: *mut u32) -> libc::c_int;
    pub fn pl_real_pthread_create(
        t: *mut libc::pthread_t,
        a: *const libc::pthread_attr_t,
        f: extern "C" fn(*mut libc::c_void) -> *mut libc::c_void,
        arg: *mut libc::c_void,
    ) -> libc::c_int;
}

/// One lock's nesting, as `pl_locks_nest_take` fills it (#628).
#[repr(C)]
#[derive(Default, Clone, Copy, Debug)]
pub struct NestRow {
    pub lock: u64,
    pub nested: u64,
    pub outer: u64,
    pub cond_inside: u64,
    pub off_blocked: u64,
    pub off_preempted: u64,
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rows() -> Vec<Row> {
        let mut out = Vec::new();
        let (mut i, mut row) = (0, Row::default());
        while unsafe { pl_locks_take(i, &mut row) } != 0 {
            i += 1;
            if row.lock != 0 {
                out.push(row);
            }
        }
        out
    }

    /// This thread's CPU time, ns.
    fn thread_cpu_ns() -> u64 {
        let mut t: libc::timespec = unsafe { std::mem::zeroed() };
        unsafe { libc::clock_gettime(libc::CLOCK_THREAD_CPUTIME_ID, &mut t) };
        t.tv_sec as u64 * 1_000_000_000 + t.tv_nsec as u64
    }

    /// One test, since the switch is process-wide. The wrappers keep each
    /// hold (the 2 ms one is the longest, in wall and CPU time), a condition
    /// wait is not a hold, and the cost of a lock and unlock pair through
    /// the wrappers is printed and stays small.
    ///
    /// Every bound on a hold comes from what this thread did, never from how
    /// long the host let it run (#303): the long hold spins 2 ms of its own
    /// CPU time, so a preempted spin is longer in wall time but never shorter
    /// in CPU time, and each hold is bounded above by the wall time measured
    /// around it.
    #[test]
    fn holds_are_kept_per_lock_and_a_wait_is_not_one() {
        unsafe { pl_locks_enable(1 | 2 | 4) };
        let mut m: libc::pthread_mutex_t = libc::PTHREAD_MUTEX_INITIALIZER;
        let mut c: libc::pthread_cond_t = libc::PTHREAD_COND_INITIALIZER;
        let around = |f: &mut dyn FnMut()| {
            let s = std::time::Instant::now();
            f();
            s.elapsed().as_nanos() as u64
        };
        let spin_ns = 2_000_000;
        // The long hold: 2 ms of this thread's CPU time under the mutex.
        let outer_spin = around(&mut || unsafe {
            libc::pthread_mutex_lock(&mut m);
            let start = thread_cpu_ns();
            while thread_cpu_ns() - start < spin_ns {}
            libc::pthread_mutex_unlock(&mut m);
        });
        // A 20 ms wait under the mutex, which a hold must not include: the
        // two holds around it are each bounded by the time around them.
        let before_wait = around(&mut || unsafe {
            libc::pthread_mutex_lock(&mut m);
        });
        unsafe {
            let mut t: libc::timespec = std::mem::zeroed();
            libc::clock_gettime(libc::CLOCK_REALTIME, &mut t);
            t.tv_nsec += 20_000_000;
            if t.tv_nsec >= 1_000_000_000 {
                t.tv_sec += 1;
                t.tv_nsec -= 1_000_000_000;
            }
            libc::pthread_cond_timedwait(&mut c, &mut m, &t);
        }
        let after_wait = around(&mut || unsafe {
            libc::pthread_mutex_unlock(&mut m);
        });
        let addr = &m as *const _ as u64;
        let row = rows()
            .into_iter()
            .find(|r| r.lock == addr)
            .expect("the mutex");
        assert_eq!(row.holds, 3, "two holds around the wait, one before");
        // The longest is the spin: at least its CPU time, and no longer than
        // the time around it. A hold that took the wait in would be 20 ms
        // longer than the time around it, and fail here unless the spin
        // itself was held off the CPU for longer than the wait.
        let ceiling = outer_spin.max(before_wait).max(after_wait);
        assert!(
            (spin_ns..=ceiling).contains(&row.max_wall),
            "max_wall {} outside {spin_ns}..={ceiling}",
            row.max_wall
        );
        assert!(row.max_cpu >= spin_ns, "max_cpu {}", row.max_cpu);
        assert!(!unsafe { pl_locks_site(row.site) }.is_null(), "its site");

        // A reading takes the longest: the next one has only the holds since.
        let outer_pair = around(&mut || unsafe {
            libc::pthread_mutex_lock(&mut m);
            libc::pthread_mutex_unlock(&mut m);
        });
        let again = rows()
            .into_iter()
            .find(|r| r.lock == addr)
            .expect("the mutex");
        assert_eq!(again.holds, 4, "holds count from the start");
        assert!(
            (1..=outer_pair).contains(&again.max_wall),
            "the 2 ms hold was read before: {} outside 1..={outer_pair}",
            again.max_wall
        );

        // #124: a hold that is not counted is counted as lost, never
        // dropped in silence. Ordinary holds lose nothing.
        let lost = || unsafe { pl_locks_lost() };
        let before = lost();
        assert_eq!(
            before, 0,
            "nothing lost by the holds above, first calls from new sites included"
        );
        unsafe {
            libc::pthread_mutex_lock(&mut m);
            libc::pthread_mutex_unlock(&mut m);
        }
        assert_eq!(lost(), before, "an ordinary hold");
        // An unlock with no lock taken on this thread since measuring began.
        let mut early: libc::pthread_mutex_t = libc::PTHREAD_MUTEX_INITIALIZER;
        unsafe {
            pl_locks_enable(0);
            libc::pthread_mutex_lock(&mut early);
            pl_locks_enable(1 | 2 | 4);
            libc::pthread_mutex_unlock(&mut early);
        }
        assert_eq!(lost(), before + 1, "taken before measuring began");
        // A stack too deep: 40 nested locks, the stack keeps 32; each lock
        // past it, and each unlock that then finds none, is counted.
        let mut deep: Vec<libc::pthread_mutex_t> =
            (0..40).map(|_| libc::PTHREAD_MUTEX_INITIALIZER).collect();
        for l in deep.iter_mut() {
            unsafe { libc::pthread_mutex_lock(l) };
        }
        for l in deep.iter_mut().rev() {
            unsafe { libc::pthread_mutex_unlock(l) };
        }
        assert_eq!(
            lost(),
            before + 1 + 8 + 8,
            "8 locks past the depth, 8 unlocks"
        );

        // #124 B: each thread's holds of a lock are kept apart, by a serial
        // that names the thread. This thread and another each hold `shared`;
        // the rows name both, and the other is not alive once it has ended.
        let users_of = |at: u64| {
            let mut out = Vec::new();
            let (mut i, mut row) = (0, UserRow::default());
            while unsafe { pl_locks_user_take(i, &mut row) } != 0 {
                i += 1;
                if row.lock == at {
                    out.push(row);
                }
            }
            out.sort_by_key(|r| (r.generation, r.serial));
            out
        };
        let thread = |serial: u32| {
            let (mut tid, mut alive) = (0, 0);
            assert_eq!(unsafe { pl_locks_thread(serial, &mut tid, &mut alive) }, 1);
            (tid, alive != 0)
        };
        let mut shared: libc::pthread_mutex_t = libc::PTHREAD_MUTEX_INITIALIZER;
        let at = &mut shared as *mut libc::pthread_mutex_t as usize;
        unsafe {
            libc::pthread_mutex_lock(&mut shared);
            libc::pthread_mutex_unlock(&mut shared);
        }
        let run_other = move || {
            std::thread::spawn(move || {
                let m = at as *mut libc::pthread_mutex_t;
                for _ in 0..3 {
                    unsafe {
                        libc::pthread_mutex_lock(m);
                        libc::pthread_mutex_unlock(m);
                    }
                }
                unsafe { libc::syscall(libc::SYS_gettid) as i32 }
            })
            .join()
            .unwrap()
        };
        let other = run_other();
        let me = unsafe { libc::syscall(libc::SYS_gettid) as i32 };
        let users = users_of(at as u64);
        assert_eq!(users.len(), 2, "{users:?}");
        let by_tid = |t: i32| users.iter().find(|u| thread(u.serial).0 == t).copied();
        let (mine, theirs) = (by_tid(me).unwrap(), by_tid(other).unwrap());
        assert_eq!((mine.holds, theirs.holds), (1, 3));
        assert!(users.iter().all(|u| u.max_wall > 0), "{users:?}");
        assert!(thread(mine.serial).1, "this thread is alive");
        assert!(!thread(theirs.serial).1, "the other has ended");
        // A second thread is a second serial, whatever its thread id.
        run_other();
        let users = users_of(at as u64);
        assert_eq!(users.len(), 3, "{users:?}");
        assert_eq!(unsafe { pl_locks_users_lost() }, 0);

        // A wait: this thread holds `shared` while another blocks on it.
        {
            unsafe { libc::pthread_mutex_lock(&mut shared) };
            let w = std::thread::spawn(move || unsafe {
                libc::pthread_mutex_lock(at as *mut libc::pthread_mutex_t);
                libc::pthread_mutex_unlock(at as *mut libc::pthread_mutex_t);
            });
            std::thread::sleep(std::time::Duration::from_millis(20));
            unsafe { libc::pthread_mutex_unlock(&mut shared) };
            w.join().unwrap();
        };
        let waited: Vec<UserRow> = users_of(at as u64)
            .into_iter()
            .filter(|u| u.waits > 0)
            .collect();
        assert_eq!(waited.len(), 1, "{waited:?}");
        assert!(waited[0].max_wait >= 15_000_000, "{waited:?}");
        assert_ne!(thread(waited[0].serial).0, me);
        // Who it waited for: this thread, read from the lock by glibc's
        // layout, which the load-time self-test vouched for.
        assert_eq!(unsafe { pl_locks_owner_readable() }, 1);
        let mut held_by = Vec::new();
        let (mut i, mut row) = (0, HolderRow::default());
        while unsafe { pl_locks_holder_take(i, &mut row) } != 0 {
            i += 1;
            if row.lock == at as u64 {
                held_by.push(row);
            }
        }
        assert_eq!(held_by.len(), 1, "{held_by:?}");
        assert_eq!(held_by[0].holder, me, "{held_by:?}");
        assert_eq!(held_by[0].serial, waited[0].serial);
        assert_eq!(held_by[0].waits, 1);
        assert!(held_by[0].max_wait >= 15_000_000, "{held_by:?}");
        // Were glibc's layout not what the self-test expects, no holder is
        // read: the same wait is kept with holder 0, unknown.
        unsafe { pl_locks_set_owner_readable(0) };
        {
            unsafe { libc::pthread_mutex_lock(&mut shared) };
            let w = std::thread::spawn(move || unsafe {
                libc::pthread_mutex_lock(at as *mut libc::pthread_mutex_t);
                libc::pthread_mutex_unlock(at as *mut libc::pthread_mutex_t);
            });
            std::thread::sleep(std::time::Duration::from_millis(20));
            unsafe { libc::pthread_mutex_unlock(&mut shared) };
            w.join().unwrap();
        }
        unsafe { pl_locks_set_owner_readable(1) };
        let mut unknown = Vec::new();
        let (mut i, mut row) = (0, HolderRow::default());
        while unsafe { pl_locks_holder_take(i, &mut row) } != 0 {
            i += 1;
            if row.lock == at as u64 && row.holder == 0 {
                unknown.push(row);
            }
        }
        assert_eq!(unknown.len(), 1, "{unknown:?}");
        assert_eq!(unknown[0].waits, 1);

        // A lock destroyed and initialized again at its address is another
        // lock: a new generation, not merged with the first.
        let before = unsafe { pl_locks_generations() };
        unsafe {
            libc::pthread_mutex_destroy(&mut shared);
            libc::pthread_mutex_init(&mut shared, std::ptr::null());
            libc::pthread_mutex_lock(&mut shared);
            libc::pthread_mutex_unlock(&mut shared);
        }
        assert_eq!(unsafe { pl_locks_generations() }, before + 2);
        let gens: Vec<u32> = users_of(at as u64).iter().map(|u| u.generation).collect();
        assert_eq!(gens.first(), Some(&0), "{gens:?}");
        assert_eq!(gens.last(), Some(&2), "{gens:?}");

        // The cost: a lock and unlock pair through the wrappers, measuring,
        // against the same pair forwarded directly.
        let n = 200_000;
        let mut m2: libc::pthread_mutex_t = libc::PTHREAD_MUTEX_INITIALIZER;
        let time = |f: &mut dyn FnMut()| {
            let s = std::time::Instant::now();
            for _ in 0..n {
                f();
            }
            s.elapsed().as_nanos() as f64 / n as f64
        };
        let direct = time(&mut || unsafe {
            pl_real_mutex_lock(&mut m2);
            pl_real_mutex_unlock(&mut m2);
        });
        let with_cpu = time(&mut || unsafe {
            libc::pthread_mutex_lock(&mut m2);
            libc::pthread_mutex_unlock(&mut m2);
        });
        unsafe { pl_locks_enable(1 | 2) };
        let wrapped = time(&mut || unsafe {
            libc::pthread_mutex_lock(&mut m2);
            libc::pthread_mutex_unlock(&mut m2);
        });
        unsafe { pl_locks_enable(0) };
        let off = time(&mut || unsafe {
            libc::pthread_mutex_lock(&mut m2);
            libc::pthread_mutex_unlock(&mut m2);
        });
        eprintln!(
            "locks: a lock and unlock pair costs {direct:.0} ns forwarded, {wrapped:.0} ns \
             measured in wall time ({:.0} ns more), {with_cpu:.0} ns with CPU time ({:.0} ns \
             more), {off:.0} ns with measuring off",
            wrapped - direct,
            with_cpu - direct
        );
        assert!(wrapped - direct < 500.0, "{wrapped} vs {direct}");
        assert!(off - direct < 100.0, "{off} vs {direct}");

        // Holds with no free (lock, thread) slot are counted, never dropped:
        // more (lock, thread) pairs than the table has room for, on fewer
        // locks than the lock table has. Few locks and many threads: every
        // lock here keeps a slot of the lock table for good, and 12,000 of
        // its 16,384 left runs of 64 full slots that a later lock hashing
        // into one could not enter, so its holds went unrecorded (#751).
        unsafe { pl_locks_enable(1 | 2) };
        let many: Vec<usize> = (0..4_000)
            .map(|_| Box::into_raw(Box::new(libc::PTHREAD_MUTEX_INITIALIZER)) as usize)
            .collect();
        let many = std::sync::Arc::new(many);
        let workers: Vec<_> = (0..36)
            .map(|_| {
                let many = many.clone();
                std::thread::spawn(move || {
                    for &l in many.iter() {
                        unsafe {
                            libc::pthread_mutex_lock(l as *mut libc::pthread_mutex_t);
                            libc::pthread_mutex_unlock(l as *mut libc::pthread_mutex_t);
                        }
                    }
                })
            })
            .collect();
        workers.into_iter().for_each(|w| w.join().unwrap());
        assert!(unsafe { pl_locks_users_lost() } > 0);
        unsafe { pl_locks_enable(0) };

        // `sched_yield` (#124 B): counted only while this thread holds a
        // middleware lock (with mode 2 every lock counts as one), never with
        // measuring off, and not after the hold ended. A condition wait lets
        // the lock go, so a yield made by its waker is not counted.
        let yields = || unsafe { pl_locks_yields_holding() };
        let mut y: libc::pthread_mutex_t = libc::PTHREAD_MUTEX_INITIALIZER;
        let before = yields();
        unsafe {
            libc::sched_yield();
            libc::pthread_mutex_lock(&mut y);
            libc::sched_yield();
            libc::pthread_mutex_unlock(&mut y);
        }
        assert_eq!(yields(), before, "measuring off");
        unsafe { pl_locks_enable(1 | 2) };
        unsafe {
            libc::sched_yield();
            libc::pthread_mutex_lock(&mut y);
            libc::sched_yield();
            libc::sched_yield();
            libc::pthread_mutex_unlock(&mut y);
            libc::sched_yield();
        }
        assert_eq!(yields(), before + 2, "two yields while holding");
        // Taken while measuring was off, so never on this thread's stack:
        // not a hold the wrapper knows of.
        unsafe { pl_locks_enable(0) };
        unsafe { libc::pthread_mutex_lock(&mut y) };
        unsafe { pl_locks_enable(1 | 2) };
        unsafe {
            libc::sched_yield();
            libc::pthread_mutex_unlock(&mut y);
        }
        assert_eq!(yields(), before + 2, "a hold taken before measuring");
        // Only the middleware's locks count: without mode 2, a lock this
        // test's own code takes is not one.
        unsafe { pl_locks_enable(1) };
        unsafe {
            libc::pthread_mutex_lock(&mut y);
            libc::sched_yield();
            libc::pthread_mutex_unlock(&mut y);
        }
        assert_eq!(yields(), before + 2, "not a middleware lock");

        // Its cost, per call: forwarded directly, through the wrapper with
        // measuring off, measuring and holding nothing, and measuring while
        // holding (the counted path). `sched_yield` is a system call whose
        // own time varies more than the wrapper adds, so the four alternate
        // over rounds and each keeps its least.
        let n = 200_000;
        let rounds = 7;
        let (mut direct, mut off, mut idle, mut holding) = (f64::MAX, f64::MAX, f64::MAX, f64::MAX);
        for _ in 0..rounds {
            direct = direct.min(time(&mut || unsafe {
                pl_real_sched_yield();
            }));
            unsafe { pl_locks_enable(0) };
            off = off.min(time(&mut || unsafe {
                libc::sched_yield();
            }));
            unsafe { pl_locks_enable(1 | 2) };
            idle = idle.min(time(&mut || unsafe {
                libc::sched_yield();
            }));
            unsafe { libc::pthread_mutex_lock(&mut y) };
            holding = holding.min(time(&mut || unsafe {
                libc::sched_yield();
            }));
            unsafe { libc::pthread_mutex_unlock(&mut y) };
        }
        unsafe { pl_locks_enable(0) };
        assert_eq!(
            yields(),
            before + 2 + rounds * n as u64,
            "every yield while holding"
        );
        eprintln!(
            "locks: sched_yield costs {direct:.0} ns forwarded, {off:.0} ns with measuring off \
             ({:+.1} ns), {idle:.0} ns measuring and holding nothing ({:+.1} ns), {holding:.0} ns \
             while holding a middleware lock ({:+.1} ns)",
            off - direct,
            idle - direct,
            holding - direct
        );
        assert!(off - direct < 50.0, "{off} vs {direct}");
        assert!(holding - direct < 100.0, "{holding} vs {direct}");

        // #628: a middleware lock taken while another is held is nested,
        // with the outer one named; a condition wait made while another lock
        // is held is counted on that lock, and a wait on the only lock held
        // is not.
        unsafe { pl_locks_enable(1 | 2) };
        let lost_before_nest = lost();
        let nest = |at: u64| {
            let (mut i, mut row) = (0, NestRow::default());
            while unsafe { pl_locks_nest_take(i, &mut row) } != 0 {
                i += 1;
                if row.lock == at {
                    return row;
                }
            }
            NestRow::default()
        };
        let wait_1ms = |c: *mut libc::pthread_cond_t, m: *mut libc::pthread_mutex_t| unsafe {
            let mut t: libc::timespec = std::mem::zeroed();
            libc::clock_gettime(libc::CLOCK_REALTIME, &mut t);
            t.tv_nsec += 1_000_000;
            if t.tv_nsec >= 1_000_000_000 {
                t.tv_sec += 1;
                t.tv_nsec -= 1_000_000_000;
            }
            libc::pthread_cond_timedwait(c, m, &t);
        };
        let mut outer: libc::pthread_mutex_t = libc::PTHREAD_MUTEX_INITIALIZER;
        let mut inner: libc::pthread_mutex_t = libc::PTHREAD_MUTEX_INITIALIZER;
        let mut alone: libc::pthread_mutex_t = libc::PTHREAD_MUTEX_INITIALIZER;
        let mut waited: libc::pthread_mutex_t = libc::PTHREAD_MUTEX_INITIALIZER;
        let mut cv: libc::pthread_cond_t = libc::PTHREAD_COND_INITIALIZER;
        let addr = |m: &libc::pthread_mutex_t| m as *const _ as u64;
        unsafe {
            libc::pthread_mutex_lock(&mut alone);
            libc::pthread_mutex_unlock(&mut alone);
            libc::pthread_mutex_lock(&mut outer);
            libc::pthread_mutex_lock(&mut inner);
            libc::pthread_mutex_unlock(&mut inner);
            libc::pthread_mutex_lock(&mut waited);
        }
        wait_1ms(&mut cv, &mut waited);
        unsafe {
            libc::pthread_mutex_unlock(&mut waited);
            libc::pthread_mutex_unlock(&mut outer);
            // The only lock held: a wait on it suspends no other section.
            libc::pthread_mutex_lock(&mut waited);
        }
        wait_1ms(&mut cv, &mut waited);
        unsafe { libc::pthread_mutex_unlock(&mut waited) };
        let (o, i, a, w) = (
            nest(addr(&outer)),
            nest(addr(&inner)),
            nest(addr(&alone)),
            nest(addr(&waited)),
        );
        // Each lock here found a slot: nothing was counted as lost.
        assert_eq!(
            lost(),
            lost_before_nest,
            "a lock found no slot in the table"
        );
        assert_eq!((i.nested, i.outer), (1, addr(&outer)), "{i:?}");
        assert_eq!(a.nested, 0, "{a:?}");
        assert_eq!(o.nested, 0, "{o:?}");
        assert_eq!(o.cond_inside, 1, "the wait under `outer`: {o:?}");
        assert_eq!(
            w.nested, 2,
            "taken under `outer`, and again on its return: {w:?}"
        );
        assert_eq!(w.cond_inside, 0, "a wait on a lock is not inside it: {w:?}");
        // A hold that sleeps is off the CPU because it blocked.
        unsafe { pl_locks_enable(1 | 2 | 4 | 8) };
        let mut sleeper: libc::pthread_mutex_t = libc::PTHREAD_MUTEX_INITIALIZER;
        unsafe {
            libc::pthread_mutex_lock(&mut sleeper);
            libc::usleep(2_000);
            libc::pthread_mutex_unlock(&mut sleeper);
        }
        let z = nest(addr(&sleeper));
        assert_eq!((z.off_blocked, z.off_preempted), (1, 0), "{z:?}");
        // #636: and it is listed with its thread and times.
        let me = unsafe { libc::syscall(libc::SYS_gettid) as i32 };
        let (mut n, mut found) = (0, None);
        loop {
            let (mut lock, mut site, mut tid, mut from, mut to) = (0, 0, 0, 0, 0);
            match unsafe {
                pl_locks_blocked_take(n, &mut lock, &mut site, &mut tid, &mut from, &mut to)
            } {
                0 => break,
                1 if lock == addr(&sleeper) => found = Some((tid, from, to)),
                _ => {}
            }
            n += 1;
        }
        let (tid, from, to) = found.expect("the blocked hold is listed");
        assert_eq!(tid, me);
        assert!(to - from >= 2_000_000, "it slept 2 ms: {from}..{to}");
        unsafe { pl_locks_enable(0) };

        // #628: a thread is named after the function that created it, and
        // only when it has no name of its own; the call returns what
        // pthread's does.
        let comm = || {
            std::fs::read_to_string("/proc/thread-self/comm")
                .unwrap()
                .trim()
                .to_string()
        };
        let mine = comm();
        let (unnamed, unnamed_tid) =
            std::thread::spawn(move || (comm(), unsafe { libc::syscall(libc::SYS_gettid) as i32 }))
                .join()
                .unwrap();
        assert!(
            !unnamed.is_empty() && unnamed != mine,
            "named after its creator: {unnamed:?}"
        );
        assert!(unnamed.len() <= 15, "{unnamed:?}");
        let named = std::thread::Builder::new()
            .name("keepme".into())
            .spawn(comm)
            .unwrap()
            .join()
            .unwrap();
        assert_eq!(named, "keepme", "a name its creator gave wins");
        let started = {
            let (mut i, mut tid, mut site) = (0, 0, 0);
            let mut out = Vec::new();
            while unsafe { pl_locks_start_take(i, &mut tid, &mut site) } != 0 {
                i += 1;
                out.push((tid, site));
            }
            out
        };
        let (_, site) = started
            .iter()
            .find(|(t, _)| *t == unnamed_tid)
            .copied()
            .expect("the unnamed thread is listed");
        assert!(
            !unsafe { pl_locks_site(site) }.is_null(),
            "with its creator's site"
        );
        extern "C" fn back(arg: *mut libc::c_void) -> *mut libc::c_void {
            arg
        }
        unsafe {
            let mut t: libc::pthread_t = std::mem::zeroed();
            let mut ret: *mut libc::c_void = std::ptr::null_mut();
            assert_eq!(
                libc::pthread_create(&mut t, std::ptr::null(), back, 7 as _),
                0
            );
            assert_eq!(libc::pthread_join(t, &mut ret), 0);
            assert_eq!(ret as usize, 7, "the start routine's value");
            // An attribute pthread refuses: the same error as pthread's own.
            // An empty CPU set: the kernel refuses an affinity naming no CPU
            // with EINVAL on every host, so the thread is never started. (A
            // huge stack is not refused everywhere: an aarch64 host with a
            // larger address space created it, and a guard larger than the
            // stack is added to it by glibc, not refused.) A thread created
            // all the same is joined, so the assertion fails rather than
            // leaks it.
            let mut a: libc::pthread_attr_t = std::mem::zeroed();
            libc::pthread_attr_init(&mut a);
            let none: libc::cpu_set_t = std::mem::zeroed();
            libc::pthread_attr_setaffinity_np(&mut a, std::mem::size_of_val(&none), &none);
            let join = |rc: i32, t: libc::pthread_t| {
                if rc == 0 {
                    libc::pthread_join(t, std::ptr::null_mut());
                }
                rc
            };
            let ours = join(
                libc::pthread_create(&mut t, &a, back, std::ptr::null_mut()),
                t,
            );
            let theirs = join(
                pl_real_pthread_create(&mut t, &a, back, std::ptr::null_mut()),
                t,
            );
            libc::pthread_attr_destroy(&mut a);
            assert_eq!(ours, theirs, "the same answer as pthread's own");
            assert_eq!(
                ours,
                libc::EINVAL,
                "a guard larger than the stack is refused"
            );
        }
    }
}
