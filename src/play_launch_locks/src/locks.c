// How long the middleware holds its locks (play_launch #124, part (a)).
//
// Wrappers for the pthread mutex, read-write lock and condition-wait entry
// points. They measure only; they never change how a lock behaves, which
// protocol it has, or who gets it. Each hold is attributed to the library
// that took the lock, by the caller's return address: `std::mutex::lock` is
// inlined into its user, so a Fast DDS lock is called from libfastrtps
// itself. A hold that a library takes through code of another (a lock inside
// libstdc++.so, say) is attributed to that one or not seen.
//
// Off until the interceptor calls `pl_locks_enable`, which it finds by
// name in the process: then each wrapper costs one relaxed load beyond the
// call it forwards. Measuring costs about 40 ns per lock and unlock pair in
// wall time alone, about 750 ns with the holder's CPU time (two system
// calls), measured by this crate's test.
//
// What is kept: per lock, the number of holds, how many spent more than
// `PL_OFF_CPU_NS` off the CPU (preempted or suspended; the two cannot be told
// apart without a system call per hold), and, since the table was last read,
// the longest in wall time with the call site that took it and the longest in
// the holder's CPU time. A reading takes the longest and starts it anew, so
// the reader can tell in which part of the run a hold ended (play_launch
// #174). Nothing is a bound: the consumer reports the largest seen.
//
// And per lock and thread (#124 B): the holds and the longest, so the reader
// can tell which threads, at which priority, share a lock.
//
// And `sched_yield` (#124 B, the `single_level_locks` premise): how often a
// thread yielded while it held a middleware lock. A plain lock is analysable
// on one level only if no holder yields to a peer of its level. The wrapper
// costs one thread-local load beyond the call it forwards, and a relaxed
// increment where the thread holds such a lock; `sched_yield` is called in a
// loop by executors, so it takes no lock and calls nothing else.
//
// And what the `plain` protocol's premises need (#628): per middleware lock,
// how often it was taken while the thread already held another middleware
// lock (nesting) and the outer lock last seen, and per lock how often a
// condition wait was made while it was held (the wait's own mutex aside): a
// section that suspends. Both are counted only where a middleware lock is
// held, so they cost nothing elsewhere.
//
// And `pthread_create`: each new thread whose creator gave it no name of its
// own is named after the function that created it, the first caller outside
// libc, libstdc++ and this library (Fast DDS starts its threads through
// `std::thread`, whose start routine is libstdc++'s for every thread), so the
// middleware's threads can be told apart in `threads.json` and `locks.json`.
// The call is passed through with the same attributes and the same result;
// only the start routine is wrapped, to set the name before the creator's
// runs (which may still name it, and then wins).

#define _GNU_SOURCE
#include <dlfcn.h>
#include <errno.h>
#include <execinfo.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/prctl.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#define PL_SLOTS 16384
#define PL_CALLERS 4096
#define PL_DEPTH 32
#define PL_OFF_CPU_NS 20000
// `longest` holds wall ns << PL_SITE_BITS | site, so that one atomic maximum
// keeps a hold and the site that took it together. Site 0 is unknown, else
// 1 + the caller's index.
#define PL_SITE_BITS 13
_Static_assert(PL_CALLERS < (1 << PL_SITE_BITS), "a site fits its bits");

enum { LIB_OTHER = 0, LIB_FASTDDS = 1, LIB_CYCLONE = 2, LIB_RMW = 3, LIB_ICEORYX = 4, LIB_RCL = 5 };
enum { KIND_MUTEX = 1, KIND_RWLOCK = 2 };

struct pl_lock_slot {
    _Atomic uintptr_t key;
    _Atomic uint8_t lib;
    _Atomic uint8_t kind;
    _Atomic uint64_t holds;
    _Atomic uint64_t off_cpu;
    _Atomic uint64_t longest;
    _Atomic uint64_t max_cpu;
    // Bumped by each init and destroy of the lock at this address, so that
    // another lock at a reused address is not taken for this one.
    _Atomic uint32_t gen;
    // Taken while this thread held another middleware lock, and the last
    // such outer lock (#628).
    _Atomic uint64_t nested;
    _Atomic uintptr_t outer;
    // Condition waits made while this lock was held (not on it).
    _Atomic uint64_t cond_inside;
    // Of the holds off the CPU, those in which the thread gave up the CPU
    // itself (it blocked: a sleep, a wait, a page fault read from disk) and
    // those in which it was only preempted, by the thread's context-switch
    // counts (with `on & 8`; #628).
    _Atomic uint64_t off_blocked;
    _Atomic uint64_t off_preempted;
};

static struct pl_lock_slot slots[PL_SLOTS];

// The holds the holder blocked in, with their times (#636), so the reader can
// find what the kernel recorded the thread sleeping for between them. A ring:
// blocked holds are rare, and an overwritten one is counted.
#define PL_BLOCKED 1024
struct pl_blocked {
    _Atomic uint64_t seq; // 1 + its place in the order written, 0 while being written
    uintptr_t lock;
    uint64_t from, to;    // CLOCK_MONOTONIC, what bpf_ktime_get_ns reads
    int32_t tid;
    uint16_t site;
};
static struct pl_blocked blocked[PL_BLOCKED];
static _Atomic uint64_t blocked_next;

// Who holds and who waits for each middleware lock (#124 B, step 1): per
// (lock, its generation, thread), the holds and the waits, and since the
// table was last read the longest of each in wall time. The reader asks the
// kernel each living thread's policy.
#define PL_USERS 131072
struct pl_user_slot {
    _Atomic uint64_t key; // lock address, 0 while free
    _Atomic uint64_t who; // gen << 32 | thread serial, 0 while unclaimed
    _Atomic uint64_t holds;
    _Atomic uint64_t longest;
    _Atomic uint64_t waits;
    _Atomic uint64_t longest_wait;
};
static struct pl_user_slot users[PL_USERS];
static _Atomic uint64_t users_lost; // holds and waits with no free slot

// Each thread that holds a lock gets a serial, never reused, so that a reused
// thread id is another thread. Its exit is marked through a thread-specific
// key's destructor, so the reader asks the kernel only about living threads.
#define PL_THREADS 16384
struct pl_thread {
    _Atomic int32_t tid;
    _Atomic uint8_t alive;
};
static struct pl_thread threads[PL_THREADS];
static _Atomic uint32_t next_serial = 1;
static pthread_key_t exit_key;
static _Atomic int exit_key_ok;
static __thread uint32_t my_serial __attribute__((tls_model("initial-exec")));

// Who held each lock a thread waited for (#124 B, option 4): per (lock, its
// generation, the waiter, the holder's thread id as glibc keeps it in the
// lock), the waits and, since last read, the longest. The id is read from
// the lock just before the wait, once the lock was found held, and only
// when the load-time self-test showed that glibc keeps it where it is read;
// 0 otherwise. A holder can let go and another take it before the waiter
// wakes: this is the one that made it wait.
#define PL_HOLDERS 65536
struct pl_holder_slot {
    _Atomic uint64_t key;  // lock address, 0 while free
    _Atomic uint64_t who;  // (gen & 0xffff) << 48 | waiter serial << 32 | holder id
    _Atomic uint64_t waits;
    _Atomic uint64_t longest;
};
static struct pl_holder_slot holders[PL_HOLDERS];
static _Atomic int owner_readable; // the self-test passed
// Holds that were not counted: no free slot, a stack too deep, a wrapper
// entered from inside another (a signal handler), or an unlock with no lock
// taken on this thread since measuring began. A reading that is not complete
// says so, through this, rather than reading short.
static _Atomic uint64_t lost;
// Bits: 1 on, 2 every caller (tests), 4 also the holder's CPU time, 8 also
// why a hold was off the CPU (a `getrusage` per hold, 267 ns on host118;
// the interceptor sets it only with `interception.locks: cpu`). Reading
// the thread's CPU clock is a system call (about 350 ns each, measured), so
// it is asked for, never the default.
static _Atomic int on;

struct caller_slot {
    _Atomic uintptr_t addr;
    _Atomic uint8_t lib; // lib + 1, 0 while unknown
};
static struct caller_slot callers[PL_CALLERS];

struct held {
    const void *lock;
    uint64_t wall;
    uint64_t cpu;
    uint16_t site;
    uint8_t lib;
    uint8_t kind;
    uint8_t mw; // counted in `mw_held`
    uint32_t vcsw, ivcsw; // the thread's context switches when taken (`on & 8`)
};
static __thread struct held stack[PL_DEPTH] __attribute__((tls_model("initial-exec")));
static __thread int depth __attribute__((tls_model("initial-exec")));
static __thread int inside __attribute__((tls_model("initial-exec")));
// The middleware locks on this thread's stack: pushed and popped with them,
// so 0 whenever measuring is off.
static __thread int mw_held __attribute__((tls_model("initial-exec")));
// Calls of `sched_yield` made while holding a middleware lock, from the start.
static _Atomic uint64_t yields_holding;
typedef int (*yield_fn)(void);
static _Atomic(yield_fn) r_yield;

typedef int (*mutex_fn)(pthread_mutex_t *);
typedef int (*mutex_timed_fn)(pthread_mutex_t *, const struct timespec *);
typedef int (*mutex_clock_fn)(pthread_mutex_t *, clockid_t, const struct timespec *);
typedef int (*rw_fn)(pthread_rwlock_t *);
typedef int (*cond_fn)(pthread_cond_t *, pthread_mutex_t *);
typedef int (*cond_timed_fn)(pthread_cond_t *, pthread_mutex_t *, const struct timespec *);
typedef int (*cond_clock_fn)(pthread_cond_t *, pthread_mutex_t *, clockid_t, const struct timespec *);

static _Atomic(mutex_fn) r_lock, r_trylock, r_unlock;
static _Atomic(mutex_timed_fn) r_timedlock;
static _Atomic(mutex_clock_fn) r_clocklock;
static _Atomic(rw_fn) r_rdlock, r_wrlock, r_tryrdlock, r_trywrlock, r_rwunlock;
static _Atomic(cond_fn) r_wait;
static _Atomic(cond_timed_fn) r_timedwait;
static _Atomic(cond_clock_fn) r_clockwait;

// The condition-wait calls exist in two ABI versions on x86_64 (2.2.5, the
// LinuxThreads one, and 2.3.2), and `dlsym` can return the old one, which
// deadlocks on a condition variable the new one initialized. They are taken
// by version; aarch64 has only its base version.
#if defined(__x86_64__)
#define COND_VERSION "GLIBC_2.3.2"
#elif defined(__aarch64__)
#define COND_VERSION "GLIBC_2.17"
#else
#error "locks.c: no condition-wait symbol version for this architecture"
#endif

#define REAL_COND(var, name)                                                     \
    ({                                                                           \
        __typeof__(atomic_load_explicit(&var, memory_order_relaxed)) f =         \
            atomic_load_explicit(&var, memory_order_relaxed);                    \
        if (!f) {                                                                \
            f = (__typeof__(f))dlvsym(RTLD_NEXT, name, COND_VERSION);            \
            if (!f) f = (__typeof__(f))dlsym(RTLD_NEXT, name);                   \
            atomic_store_explicit(&var, f, memory_order_relaxed);                \
        }                                                                        \
        f;                                                                       \
    })

#define REAL(var, name)                                                          \
    ({                                                                           \
        __typeof__(atomic_load_explicit(&var, memory_order_relaxed)) f =         \
            atomic_load_explicit(&var, memory_order_relaxed);                    \
        if (!f) {                                                                \
            f = (__typeof__(f))dlsym(RTLD_NEXT, name);                           \
            atomic_store_explicit(&var, f, memory_order_relaxed);                \
        }                                                                        \
        f;                                                                       \
    })

static inline uint64_t ns(clockid_t c) {
    struct timespec t;
    clock_gettime(c, &t);
    return (uint64_t)t.tv_sec * 1000000000u + (uint64_t)t.tv_nsec;
}

// The middleware's libraries, by file name (the list the guarantees ledger
// names): Fast DDS with its CDR and memory libraries, Cyclone DDS, every
// rmw (`librmw*`, rmw_zenoh's `librmw_zenoh_cpp` too) and zenoh-c, iceoryx.
static uint8_t classify(const char *path) {
    if (!path) return LIB_OTHER;
    if (strstr(path, "libfastrtps") || strstr(path, "libfastdds") || strstr(path, "libfastcdr") ||
        strstr(path, "libfoonathan_memory"))
        return LIB_FASTDDS;
    if (strstr(path, "libddsc")) return LIB_CYCLONE;
    if (strstr(path, "librmw") || strstr(path, "libzenohc")) return LIB_RMW;
    if (strstr(path, "libiceoryx")) return LIB_ICEORYX;
    if (strstr(path, "librcl")) return LIB_RCL; // rcl, rclcpp, rcl_* libraries
    return LIB_OTHER;
}

// The library a caller address is in, cached by address, and its site.
static uint8_t lib_of(const void *caller, uint16_t *site) {
    uintptr_t a = (uintptr_t)caller;
    size_t i = (a >> 4) % PL_CALLERS;
    *site = 0;
    for (size_t n = 0; n < 16; n++, i = (i + 1) % PL_CALLERS) {
        uintptr_t k = atomic_load_explicit(&callers[i].addr, memory_order_acquire);
        if (k == a) {
            uint8_t l = atomic_load_explicit(&callers[i].lib, memory_order_acquire);
            *site = (uint16_t)(i + 1);
            if (l) return l - 1;
            break;
        }
        if (k == 0) {
            uintptr_t z = 0;
            if (!atomic_compare_exchange_strong(&callers[i].addr, &z, a) && z != a) continue;
            *site = (uint16_t)(i + 1);
            break;
        }
    }
    Dl_info info;
    uint8_t lib = dladdr(caller, &info) ? classify(info.dli_fname) : LIB_OTHER;
    if (*site)
        atomic_store_explicit(&callers[i].lib, lib + 1, memory_order_release);
    return lib;
}

static struct pl_lock_slot *slot_of(const void *lock) {
    uintptr_t a = (uintptr_t)lock;
    size_t i = (a >> 3) % PL_SLOTS;
    for (size_t n = 0; n < 64; n++, i = (i + 1) % PL_SLOTS) {
        uintptr_t k = atomic_load_explicit(&slots[i].key, memory_order_acquire);
        if (k == a) return &slots[i];
        if (k == 0) {
            uintptr_t z = 0;
            if (atomic_compare_exchange_strong(&slots[i].key, &z, a) || z == a) return &slots[i];
        }
    }
    return 0;
}

static inline void fetch_max(_Atomic uint64_t *v, uint64_t x) {
    uint64_t cur = atomic_load_explicit(v, memory_order_relaxed);
    while (x > cur && !atomic_compare_exchange_weak_explicit(v, &cur, x, memory_order_relaxed,
                                                             memory_order_relaxed)) {
    }
}

static void thread_ended(void *serial) {
    uint32_t s = (uint32_t)(uintptr_t)serial;
    if (s < PL_THREADS) atomic_store_explicit(&threads[s].alive, 0, memory_order_release);
}

// A child of fork(2) is a new thread with its parent's thread-locals.
static void forget_serial(void) { my_serial = 0; }

__attribute__((constructor)) static void pl_locks_init(void) {
    pthread_atfork(0, 0, forget_serial);
    if (pthread_key_create(&exit_key, thread_ended) == 0) atomic_store(&exit_key_ok, 1);
}

// This thread's serial, given at its first hold; 0 when the table is full.
static uint32_t serial(void) {
    if (my_serial) return my_serial;
    uint32_t s = atomic_fetch_add_explicit(&next_serial, 1, memory_order_relaxed);
    if (s >= PL_THREADS) {
        my_serial = PL_THREADS; // full: counted as lost, asked once
        return 0;
    }
    atomic_store_explicit(&threads[s].tid, (int32_t)syscall(SYS_gettid), memory_order_relaxed);
    atomic_store_explicit(&threads[s].alive, 1, memory_order_release);
    if (atomic_load(&exit_key_ok)) pthread_setspecific(exit_key, (void *)(uintptr_t)s);
    my_serial = s;
    return s;
}

// The slot of this thread's holds of `lock` in generation `gen`. A slot is
// claimed by its lock first and its holder second; a claimer that loses the
// holder's race moves on.
static struct pl_user_slot *user_of(const void *lock, uint32_t gen) {
    uint32_t me = serial();
    if (me == 0 || me >= PL_THREADS) return 0;
    uint64_t a = (uintptr_t)lock;
    uint64_t w = (uint64_t)gen << 32 | me;
    // Mixed (splitmix64's finalizer): locks are laid out at regular strides,
    // which a plain sum would cluster into long probe runs.
    uint64_t h = a ^ (w * 0x9e3779b97f4a7c15u);
    h = (h ^ (h >> 30)) * 0xbf58476d1ce4e5b9u;
    h = (h ^ (h >> 27)) * 0x94d049bb133111ebu;
    h ^= h >> 31;
    size_t i = h % PL_USERS;
    for (size_t n = 0; n < 256; n++, i = (i + 1) % PL_USERS) {
        uint64_t k = atomic_load_explicit(&users[i].key, memory_order_acquire);
        uint64_t t = atomic_load_explicit(&users[i].who, memory_order_acquire);
        if (k == a && t == w) return &users[i];
        if (k == 0) {
            uint64_t z = 0;
            if (!atomic_compare_exchange_strong(&users[i].key, &z, a) && z != a) continue;
            k = a;
        }
        if (k == a && atomic_load_explicit(&users[i].who, memory_order_acquire) == 0) {
            uint64_t zt = 0;
            if (atomic_compare_exchange_strong(&users[i].who, &zt, w) || zt == w) return &users[i];
        }
    }
    return 0;
}

static int middleware(uint8_t lib, int mode) {
    return (lib >= LIB_FASTDDS && lib <= LIB_ICEORYX) || (mode & 2);
}

// A wait of `wait` ns for `lock` before this thread took it.
static struct pl_holder_slot *holder_of(const void *lock, uint32_t gen, uint32_t me,
                                        int32_t holder) {
    uint64_t a = (uintptr_t)lock;
    uint64_t w = (uint64_t)(gen & 0xffff) << 48 | (uint64_t)me << 32 | (uint32_t)holder;
    uint64_t h = a ^ (w * 0x9e3779b97f4a7c15u);
    h = (h ^ (h >> 30)) * 0xbf58476d1ce4e5b9u;
    h = (h ^ (h >> 27)) * 0x94d049bb133111ebu;
    h ^= h >> 31;
    size_t i = h % PL_HOLDERS;
    for (size_t n = 0; n < 256; n++, i = (i + 1) % PL_HOLDERS) {
        uint64_t k = atomic_load_explicit(&holders[i].key, memory_order_acquire);
        if (k == a && atomic_load_explicit(&holders[i].who, memory_order_acquire) == w)
            return &holders[i];
        if (k == 0) {
            uint64_t z = 0;
            if (!atomic_compare_exchange_strong(&holders[i].key, &z, a) && z != a) continue;
            k = a;
        }
        if (k == a && atomic_load_explicit(&holders[i].who, memory_order_acquire) == 0) {
            uint64_t zt = 0;
            if (atomic_compare_exchange_strong(&holders[i].who, &zt, w) || zt == w)
                return &holders[i];
        }
    }
    return 0;
}

// A wait of `wait` ns for `lock`, held by thread `holder` (0: unknown),
// before this thread took it.
static void waited(const void *lock, uint8_t lib, int mode, uint64_t wait, int32_t holder) {
    if (!middleware(lib, mode)) return;
    struct pl_lock_slot *s = slot_of(lock);
    uint32_t gen = s ? atomic_load_explicit(&s->gen, memory_order_relaxed) : 0;
    struct pl_user_slot *u = s ? user_of(lock, gen) : 0;
    if (!u) {
        atomic_fetch_add_explicit(&users_lost, 1, memory_order_relaxed);
        return;
    }
    atomic_fetch_add_explicit(&u->waits, 1, memory_order_relaxed);
    fetch_max(&u->longest_wait, wait);
    struct pl_holder_slot *hs = holder_of(lock, gen, my_serial, holder);
    if (!hs) {
        atomic_fetch_add_explicit(&users_lost, 1, memory_order_relaxed);
        return;
    }
    atomic_fetch_add_explicit(&hs->waits, 1, memory_order_relaxed);
    fetch_max(&hs->longest, wait);
}

// The innermost middleware lock this thread holds below stack entry `below`,
// or 0.
static const void *held_mw_below(int below) {
    for (int i = below - 1; i >= 0; i--)
        if (stack[i].mw) return stack[i].lock;
    return 0;
}

// `lock` was taken with another middleware lock held (#628).
static void nested_under(const void *lock, int at) {
    const void *outer = held_mw_below(at);
    if (!outer) return;
    struct pl_lock_slot *s = slot_of(lock);
    if (!s) {
        // No slot for it: counted, never dropped in silence (#751).
        atomic_fetch_add_explicit(&lost, 1, memory_order_relaxed);
        return;
    }
    atomic_fetch_add_explicit(&s->nested, 1, memory_order_relaxed);
    atomic_store_explicit(&s->outer, (uintptr_t)outer, memory_order_relaxed);
}

// A condition wait begins while this thread still holds a middleware lock
// (the wait's own mutex already given up): that section suspends (#628).
static void cond_wait_holding(void) {
    if (!mw_held || inside) return;
    inside = 1;
    const void *outer = held_mw_below(depth);
    struct pl_lock_slot *s = outer ? slot_of(outer) : 0;
    if (s)
        atomic_fetch_add_explicit(&s->cond_inside, 1, memory_order_relaxed);
    else if (outer)
        atomic_fetch_add_explicit(&lost, 1, memory_order_relaxed);
    inside = 0;
}

// An entry for a lock this thread took that is not the middleware's: kept so
// that its unlock finds it, never timed or counted.
#define LIB_UNTIMED 0xff

static void push(const void *lock, uint64_t wall, uint64_t cpu, uint16_t site, uint8_t lib,
                 uint8_t kind) {
    stack[depth++] = (struct held){lock, wall, cpu, site, lib, kind, 0, 0, 0};
}

// `lib`, `site`: the library and site to take it as, else 0xff to find them
// from the caller.
static void taken_as(const void *lock, const void *caller, uint8_t kind, uint8_t lib,
                     uint16_t site, uint64_t wait, int32_t holder) {
    int mode = atomic_load_explicit(&on, memory_order_relaxed);
    if (!mode) return;
    if (inside || depth >= PL_DEPTH) {
        atomic_fetch_add_explicit(&lost, 1, memory_order_relaxed);
        return;
    }
    inside = 1;
    if (lib == 0xff) lib = lib_of(caller, &site);
    if (wait) waited(lock, lib, mode, wait, holder);
    if (lib != LIB_OTHER || (mode & 2)) {
        uint64_t cpu = (mode & 4) ? ns(CLOCK_THREAD_CPUTIME_ID) : 0;
        push(lock, ns(CLOCK_MONOTONIC), cpu, site, lib, kind);
        if (mode & 8) {
            struct rusage u;
            if (getrusage(RUSAGE_THREAD, &u) == 0) {
                stack[depth - 1].vcsw = (uint32_t)u.ru_nvcsw;
                stack[depth - 1].ivcsw = (uint32_t)u.ru_nivcsw;
            }
        }
        if (middleware(lib, mode)) {
            stack[depth - 1].mw = 1;
            if (mw_held > 0) nested_under(lock, depth - 1);
            mw_held++;
        }
    } else {
        push(lock, 0, 0, 0, LIB_UNTIMED, kind);
    }
    inside = 0;
}

static void taken(const void *lock, const void *caller, uint8_t kind, uint64_t wait,
                  int32_t holder) {
    taken_as(lock, caller, kind, 0xff, 0, wait, holder);
}

// Ends this thread's hold of `lock`; `*lib`, `*site`: what it was taken as,
// 0xff when no hold was found.
static void given_as(const void *lock, uint8_t *lib_out, uint16_t *site_out) {
    *lib_out = 0xff;
    *site_out = 0;
    if (!atomic_load_explicit(&on, memory_order_relaxed)) return;
    if (inside) {
        atomic_fetch_add_explicit(&lost, 1, memory_order_relaxed);
        return;
    }
    int i = depth - 1;
    while (i >= 0 && stack[i].lock != lock) i--;
    if (i < 0) {
        // Taken before measuring began, past the stack's depth, or from
        // inside another wrapper: not counted, and said so.
        atomic_fetch_add_explicit(&lost, 1, memory_order_relaxed);
        return;
    }
    inside = 1;
    struct held h = stack[i];
    memmove(&stack[i], &stack[i + 1], (size_t)(depth - i - 1) * sizeof stack[0]);
    depth--;
    *lib_out = h.lib;
    *site_out = h.site;
    if (h.lib == LIB_UNTIMED) {
        inside = 0;
        return;
    }
    if (h.mw) mw_held--;
    uint64_t wall = ns(CLOCK_MONOTONIC) - h.wall;
    int with_cpu = atomic_load_explicit(&on, memory_order_relaxed) & 4;
    uint64_t cpu = with_cpu ? ns(CLOCK_THREAD_CPUTIME_ID) - h.cpu : 0;
    struct pl_lock_slot *s = slot_of(lock);
    if (s) {
        atomic_store_explicit(&s->lib, h.lib, memory_order_relaxed);
        atomic_store_explicit(&s->kind, h.kind, memory_order_relaxed);
        atomic_fetch_add_explicit(&s->holds, 1, memory_order_relaxed);
        if (with_cpu && wall > cpu + PL_OFF_CPU_NS) {
            atomic_fetch_add_explicit(&s->off_cpu, 1, memory_order_relaxed);
            struct rusage u;
            if ((atomic_load_explicit(&on, memory_order_relaxed) & 8) &&
                getrusage(RUSAGE_THREAD, &u) == 0) {
                if ((uint32_t)u.ru_nvcsw != h.vcsw) {
                    atomic_fetch_add_explicit(&s->off_blocked, 1, memory_order_relaxed);
                    uint64_t n = atomic_fetch_add_explicit(&blocked_next, 1, memory_order_relaxed);
                    struct pl_blocked *b = &blocked[n % PL_BLOCKED];
                    atomic_store_explicit(&b->seq, 0, memory_order_relaxed);
                    atomic_thread_fence(memory_order_release);
                    b->lock = (uintptr_t)lock;
                    b->from = h.wall;
                    b->to = h.wall + wall;
                    b->tid = (int32_t)syscall(SYS_gettid);
                    b->site = h.site;
                    atomic_store_explicit(&b->seq, n + 1, memory_order_release);
                }
                else if ((uint32_t)u.ru_nivcsw != h.ivcsw)
                    atomic_fetch_add_explicit(&s->off_preempted, 1, memory_order_relaxed);
            }
        }
        fetch_max(&s->longest, wall << PL_SITE_BITS | h.site);
        if (with_cpu) fetch_max(&s->max_cpu, cpu);
        if (middleware(h.lib, atomic_load_explicit(&on, memory_order_relaxed))) {
            struct pl_user_slot *u =
                user_of(lock, atomic_load_explicit(&s->gen, memory_order_relaxed));
            if (u) {
                atomic_fetch_add_explicit(&u->holds, 1, memory_order_relaxed);
                fetch_max(&u->longest, wall);
            } else {
                atomic_fetch_add_explicit(&users_lost, 1, memory_order_relaxed);
            }
        }
    } else {
        atomic_fetch_add_explicit(&lost, 1, memory_order_relaxed);
    }
    inside = 0;
}

static void given(const void *lock) {
    uint8_t lib;
    uint16_t site;
    given_as(lock, &lib, &site);
}

// ---- wrappers ----
//
// This library is preloaded only into the processes `interception.locks`
// names (play_launch sets PLAY_LAUNCH_INTERCEPTION_LOCKS and puts it in
// LD_PRELOAD together), so no other process has these calls interposed.

// A blocking lock tries first, and only a lock that is held is waited for
// and timed: an uncontended lock costs what it did. The try and the lock it
// stands for return the same results (`EBUSY` only for a lock another
// thread, or for an error-checking or normal mutex this thread, holds).
// `owner`: the holder's thread id as glibc keeps it in the lock, read once it
// was found held; 0 when the self-test did not pass.
#define WAITED(try_call, block_call, owner, wait_out, holder_out)                \
    ({                                                                           \
        int r_ = atomic_load_explicit(&on, memory_order_relaxed) ? (try_call) : EBUSY; \
        *(wait_out) = 0;                                                         \
        *(holder_out) = 0;                                                       \
        if (r_ == EBUSY) {                                                       \
            uint64_t t0_ = atomic_load_explicit(&on, memory_order_relaxed) ? ns(CLOCK_MONOTONIC) : 0; \
            if (t0_ && atomic_load_explicit(&owner_readable, memory_order_relaxed)) \
                *(holder_out) = (int32_t)atomic_load_explicit(                   \
                    (_Atomic int *)&(owner), memory_order_relaxed) & 0x3fffffff; \
            r_ = (block_call);                                                   \
            if (t0_) *(wait_out) = ns(CLOCK_MONOTONIC) - t0_ + 1;                \
        }                                                                        \
        r_;                                                                      \
    })

int pthread_mutex_lock(pthread_mutex_t *m) {
    uint64_t wait;
    int32_t holder;
    int r = WAITED(REAL(r_trylock, "pthread_mutex_trylock")(m),
                   REAL(r_lock, "pthread_mutex_lock")(m), m->__data.__owner, &wait, &holder);
    if (r == 0) taken(m, __builtin_return_address(0), KIND_MUTEX, wait, holder);
    return r;
}

int pthread_mutex_trylock(pthread_mutex_t *m) {
    int r = REAL(r_trylock, "pthread_mutex_trylock")(m);
    if (r == 0) taken(m, __builtin_return_address(0), KIND_MUTEX, 0, 0);
    return r;
}

int pthread_mutex_timedlock(pthread_mutex_t *m, const struct timespec *t) {
    uint64_t wait;
    int32_t holder;
    int r = WAITED(REAL(r_trylock, "pthread_mutex_trylock")(m),
                   REAL(r_timedlock, "pthread_mutex_timedlock")(m, t), m->__data.__owner, &wait, &holder);
    if (r == 0) taken(m, __builtin_return_address(0), KIND_MUTEX, wait, holder);
    return r;
}

int pthread_mutex_clocklock(pthread_mutex_t *m, clockid_t c, const struct timespec *t) {
    uint64_t wait;
    int32_t holder;
    int r = WAITED(REAL(r_trylock, "pthread_mutex_trylock")(m),
                   REAL(r_clocklock, "pthread_mutex_clocklock")(m, c, t), m->__data.__owner, &wait, &holder);
    if (r == 0) taken(m, __builtin_return_address(0), KIND_MUTEX, wait, holder);
    return r;
}

int pthread_mutex_unlock(pthread_mutex_t *m) {
    given(m);
    return REAL(r_unlock, "pthread_mutex_unlock")(m);
}

int pthread_rwlock_rdlock(pthread_rwlock_t *l) {
    uint64_t wait;
    int32_t holder;
    int r = WAITED(REAL(r_tryrdlock, "pthread_rwlock_tryrdlock")(l),
                   REAL(r_rdlock, "pthread_rwlock_rdlock")(l), l->__data.__cur_writer, &wait, &holder);
    if (r == 0) taken(l, __builtin_return_address(0), KIND_RWLOCK, wait, holder);
    return r;
}

int pthread_rwlock_wrlock(pthread_rwlock_t *l) {
    uint64_t wait;
    int32_t holder;
    int r = WAITED(REAL(r_trywrlock, "pthread_rwlock_trywrlock")(l),
                   REAL(r_wrlock, "pthread_rwlock_wrlock")(l), l->__data.__cur_writer, &wait, &holder);
    if (r == 0) taken(l, __builtin_return_address(0), KIND_RWLOCK, wait, holder);
    return r;
}

int pthread_rwlock_tryrdlock(pthread_rwlock_t *l) {
    int r = REAL(r_tryrdlock, "pthread_rwlock_tryrdlock")(l);
    if (r == 0) taken(l, __builtin_return_address(0), KIND_RWLOCK, 0, 0);
    return r;
}

int pthread_rwlock_trywrlock(pthread_rwlock_t *l) {
    int r = REAL(r_trywrlock, "pthread_rwlock_trywrlock")(l);
    if (r == 0) taken(l, __builtin_return_address(0), KIND_RWLOCK, 0, 0);
    return r;
}

int pthread_rwlock_unlock(pthread_rwlock_t *l) {
    given(l);
    return REAL(r_rwunlock, "pthread_rwlock_unlock")(l);
}

// A condition wait gives its mutex up while it waits: the hold ends at the
// wait and a new one begins when it returns, so a wait is never a hold.
int pthread_cond_wait(pthread_cond_t *c, pthread_mutex_t *m) {
    // The hold that resumes is the one the wait ended: a Fast DDS lock waited
    // on through libstdc++'s out-of-line `condition_variable::wait` is still
    // Fast DDS's.
    uint8_t lib;
    uint16_t site;
    given_as(m, &lib, &site);
    cond_wait_holding();
    int r = REAL_COND(r_wait, "pthread_cond_wait")(c, m);
    taken_as(m, __builtin_return_address(0), KIND_MUTEX, lib, site, 0, 0);
    return r;
}

int pthread_cond_timedwait(pthread_cond_t *c, pthread_mutex_t *m, const struct timespec *t) {
    // The hold that resumes is the one the wait ended: a Fast DDS lock waited
    // on through libstdc++'s out-of-line `condition_variable::wait` is still
    // Fast DDS's.
    uint8_t lib;
    uint16_t site;
    given_as(m, &lib, &site);
    cond_wait_holding();
    int r = REAL_COND(r_timedwait, "pthread_cond_timedwait")(c, m, t);
    taken_as(m, __builtin_return_address(0), KIND_MUTEX, lib, site, 0, 0);
    return r;
}

int pthread_cond_clockwait(pthread_cond_t *c, pthread_mutex_t *m, clockid_t k,
                           const struct timespec *t) {
    uint8_t lib;
    uint16_t site;
    given_as(m, &lib, &site);
    cond_wait_holding();
    int r = REAL(r_clockwait, "pthread_cond_clockwait")(c, m, k, t);
    taken_as(m, __builtin_return_address(0), KIND_MUTEX, lib, site, 0, 0);
    return r;
}

// A lock initialized or destroyed at an address starts a new generation there,
// so a lock at a reused address is not merged with the one before it. A lock
// that is never initialized or destroyed through pthread (a static
// initializer; `std::mutex`, whose destructor is trivial) keeps one.
typedef int (*mutex_init_fn)(pthread_mutex_t *, const pthread_mutexattr_t *);
typedef int (*rw_init_fn)(pthread_rwlock_t *, const pthread_rwlockattr_t *);
static _Atomic(mutex_init_fn) r_mutex_init;
static _Atomic(mutex_fn) r_mutex_destroy;
static _Atomic(rw_init_fn) r_rw_init;
static _Atomic(rw_fn) r_rw_destroy;
static _Atomic uint64_t generations; // inits and destroys of a lock seen held

static void new_generation(const void *lock) {
    if (!atomic_load_explicit(&on, memory_order_relaxed) || inside) return;
    uintptr_t a = (uintptr_t)lock;
    size_t i = (a >> 3) % PL_SLOTS;
    // Only a lock already in the table: a new one starts at generation 0.
    for (size_t n = 0; n < 64; n++, i = (i + 1) % PL_SLOTS) {
        uintptr_t k = atomic_load_explicit(&slots[i].key, memory_order_acquire);
        if (k == a) {
            atomic_fetch_add_explicit(&slots[i].gen, 1, memory_order_relaxed);
            atomic_fetch_add_explicit(&generations, 1, memory_order_relaxed);
            return;
        }
        if (k == 0) return;
    }
}

int pthread_mutex_init(pthread_mutex_t *m, const pthread_mutexattr_t *a) {
    new_generation(m);
    return REAL(r_mutex_init, "pthread_mutex_init")(m, a);
}

int pthread_mutex_destroy(pthread_mutex_t *m) {
    new_generation(m);
    return REAL(r_mutex_destroy, "pthread_mutex_destroy")(m);
}

int pthread_rwlock_init(pthread_rwlock_t *l, const pthread_rwlockattr_t *a) {
    new_generation(l);
    return REAL(r_rw_init, "pthread_rwlock_init")(l, a);
}

int pthread_rwlock_destroy(pthread_rwlock_t *l) {
    new_generation(l);
    return REAL(r_rw_destroy, "pthread_rwlock_destroy")(l);
}

// Whether glibc keeps a lock's holder where `WAITED` reads it, on this glibc:
// a mutex of every kind the middleware uses (normal, recursive,
// error-checking, adaptive; private and process-shared; robust or not; with
// priority inheritance or not) holds the locking thread's id in `__owner`
// while it is locked and 0 once it is not, and a read-write lock its
// writer's in `__cur_writer`. Run on a thread of its own, whose id is not the
// process id, so a layout that kept the process id would fail. Any
// difference and no holder is read: a holder reads unknown, never a guess
// (#124 B, option 4).
static int owner_layout_ok(void) {
    mutex_fn lock = REAL(r_lock, "pthread_mutex_lock");
    mutex_fn unlock = REAL(r_unlock, "pthread_mutex_unlock");
    mutex_init_fn init = REAL(r_mutex_init, "pthread_mutex_init");
    mutex_fn destroy = REAL(r_mutex_destroy, "pthread_mutex_destroy");
    rw_init_fn rw_init = REAL(r_rw_init, "pthread_rwlock_init");
    rw_fn wrlock = REAL(r_wrlock, "pthread_rwlock_wrlock");
    rw_fn rw_unlock = REAL(r_rwunlock, "pthread_rwlock_unlock");
    rw_fn rw_destroy = REAL(r_rw_destroy, "pthread_rwlock_destroy");
    if (!lock || !unlock || !init || !destroy || !rw_init || !wrlock || !rw_unlock || !rw_destroy)
        return 0;
    const int me = (int)syscall(SYS_gettid);
    if (me == getpid()) return 0;
    const int types[] = {PTHREAD_MUTEX_NORMAL, PTHREAD_MUTEX_RECURSIVE, PTHREAD_MUTEX_ERRORCHECK,
                         PTHREAD_MUTEX_ADAPTIVE_NP};
    int ok = 1;
    for (int t = 0; t < 4 && ok; t++)
        for (int v = 0; v < 8 && ok; v++) {
            const int shared = v & 1, inherit = v & 2, robust = v & 4;
            pthread_mutexattr_t a;
            pthread_mutex_t m;
            if (pthread_mutexattr_init(&a) != 0) return 0;
            pthread_mutexattr_settype(&a, types[t]);
            if (shared) pthread_mutexattr_setpshared(&a, PTHREAD_PROCESS_SHARED);
            if (inherit) pthread_mutexattr_setprotocol(&a, PTHREAD_PRIO_INHERIT);
            if (robust) pthread_mutexattr_setrobust(&a, PTHREAD_MUTEX_ROBUST);
            if (init(&m, &a) != 0) {
                pthread_mutexattr_destroy(&a);
                return 0;
            }
            pthread_mutexattr_destroy(&a);
            ok = m.__data.__owner == 0 && lock(&m) == 0 && m.__data.__owner == me &&
                 unlock(&m) == 0 && m.__data.__owner == 0;
            destroy(&m);
        }
    {
        pthread_mutex_t m = PTHREAD_MUTEX_INITIALIZER;
        ok = ok && lock(&m) == 0 && m.__data.__owner == me && unlock(&m) == 0 &&
             m.__data.__owner == 0;
    }
    pthread_rwlock_t l;
    if (ok && rw_init(&l, 0) == 0) {
        ok = l.__data.__cur_writer == 0 && wrlock(&l) == 0 && l.__data.__cur_writer == me &&
             rw_unlock(&l) == 0 && l.__data.__cur_writer == 0;
        rw_destroy(&l);
    } else {
        ok = 0;
    }
    return ok;
}

static void *owner_layout_thread(void *out) {
    *(int *)out = owner_layout_ok();
    return 0;
}

// Runs the self-test on a thread of its own, once, when measuring is first
// switched on (not in a constructor: a thread started there can wait on the
// loader's lock).
static void owner_self_test(void) {
    static _Atomic int done;
    int z = 0;
    if (!atomic_compare_exchange_strong(&done, &z, 1)) return;
    // Resolved here, so the test's thread calls no `dlsym`, which takes the
    // loader's lock this thread may hold.
    int ok = REAL(r_lock, "pthread_mutex_lock") && REAL(r_unlock, "pthread_mutex_unlock") &&
             REAL(r_mutex_init, "pthread_mutex_init") &&
             REAL(r_mutex_destroy, "pthread_mutex_destroy") &&
             REAL(r_rw_init, "pthread_rwlock_init") && REAL(r_wrlock, "pthread_rwlock_wrlock") &&
             REAL(r_rwunlock, "pthread_rwlock_unlock") &&
             REAL(r_rw_destroy, "pthread_rwlock_destroy");
    pthread_t t;
    if (ok && pthread_create(&t, 0, owner_layout_thread, &ok) == 0)
        pthread_join(t, 0);
    else
        ok = 0;
    atomic_store(&owner_readable, ok);
}

// ---- thread names (#628) ----

typedef int (*create_fn)(pthread_t *, const pthread_attr_t *, void *(*)(void *), void *);
static _Atomic(create_fn) r_create;
typedef char *(*demangle_fn)(const char *, char *, size_t *, int *);

struct pl_start {
    void *(*fn)(void *);
    void *arg;
    char inherited[16]; // the creating thread's name, which the new one inherits
    char name[16];      // the name to give it, "" for none
    uint16_t site;      // the creating function's site, 0 unknown
};

// The threads named here, for the reader: their id and the creating site.
#define PL_STARTS 4096
struct pl_start_slot {
    _Atomic int32_t tid;
    _Atomic uint16_t site;
};
static struct pl_start_slot starts[PL_STARTS];
static _Atomic uint32_t next_start;

// How many threads each name was given, so that the second is "<name>-2".
#define PL_NAMES 64
static struct {
    char name[13];
    uint32_t count;
} names[PL_NAMES];
static atomic_flag names_lock = ATOMIC_FLAG_INIT;

static int skipped_library(const char *path) {
    return !path || strstr(path, "libc.so") || strstr(path, "libpthread") ||
           strstr(path, "libstdc++") || strstr(path, "libplay_launch_locks");
}

// The base of a name from a demangled symbol: the class of a member function,
// else the function, without its namespace, template arguments or parameters;
// at most 12 bytes, so that "-NN" fits the kernel's 15.
static void base_name(const char *sym, char out[13]) {
    char buf[256];
    size_t n = 0;
    int angle = 0;
    // Drop template arguments and the parameter list.
    for (const char *c = sym; *c && n + 1 < sizeof buf; c++) {
        if (*c == '<') angle++;
        else if (*c == '>') angle--;
        else if (*c == '(' && angle == 0) break;
        else if (angle == 0) buf[n++] = *c;
    }
    buf[n] = 0;
    // The last two `::` components: class and function.
    char *last = 0, *prev = 0;
    for (char *c = buf; (c = strstr(c, "::")); c += 2) {
        prev = last;
        last = c;
    }
    const char *pick;
    if (last && prev) {
        *last = 0;
        pick = prev + 2; // the class
    } else if (last) {
        *last = 0;
        pick = buf; // the class, at the top level
    } else {
        pick = buf; // a plain function
    }
    while (*pick == ' ') pick++;
    size_t k = 0;
    for (; pick[k] && k < 12; k++) out[k] = pick[k];
    out[k] = 0;
}

// The name for a thread created from `site_addr`, numbered after the first.
static void unique_name(const char base[13], char out[16]) {
    uint32_t count = 1;
    while (atomic_flag_test_and_set_explicit(&names_lock, memory_order_acquire)) {
    }
    int i = 0;
    for (; i < PL_NAMES && names[i].name[0]; i++)
        if (strcmp(names[i].name, base) == 0) break;
    if (i < PL_NAMES) {
        if (!names[i].name[0]) memcpy(names[i].name, base, 13);
        count = ++names[i].count;
    }
    atomic_flag_clear_explicit(&names_lock, memory_order_release);
    if (count <= 1) {
        memcpy(out, base, 13);
        out[13] = 0;
    } else {
        // `base` is at most 12 bytes; "-N" up to "-99" fits in 15.
        char num[8];
        int len = 0;
        uint32_t c = count > 99 ? 99 : count;
        if (c >= 10) num[len++] = (char)('0' + c / 10);
        num[len++] = (char)('0' + c % 10);
        size_t b = strlen(base);
        memcpy(out, base, b);
        out[b] = '-';
        memcpy(out + b + 1, num, (size_t)len);
        out[b + 1 + len] = 0;
    }
}

// Names the thread `start` will run, from the creating function.
static void choose_name(struct pl_start *start) {
    start->name[0] = 0;
    start->site = 0;
    if (prctl(PR_GET_NAME, start->inherited, 0, 0, 0) != 0) return;
    void *frames[12];
    int n = backtrace(frames, 12);
    for (int i = 1; i < n; i++) {
        Dl_info info;
        if (!dladdr(frames[i], &info) || skipped_library(info.dli_fname)) continue;
        (void)lib_of(frames[i], &start->site);
        char base[13] = {0};
        if (info.dli_sname) {
            demangle_fn demangle = (demangle_fn)dlsym(RTLD_DEFAULT, "__cxa_demangle");
            int status = -1;
            char *d = demangle ? demangle(info.dli_sname, 0, 0, &status) : 0;
            base_name(d && status == 0 ? d : info.dli_sname, base);
            free(d);
        } else {
            // No symbol: the library's stem ("libfastrtps.so.2.6" -> "fastrtps").
            const char *f = strrchr(info.dli_fname, '/');
            f = f ? f + 1 : info.dli_fname;
            if (strncmp(f, "lib", 3) == 0) f += 3;
            size_t k = 0;
            for (; f[k] && f[k] != '.' && k < 12; k++) base[k] = f[k];
            base[k] = 0;
        }
        if (base[0]) unique_name(base, start->name);
        return;
    }
}

static void *pl_start_thread(void *p) {
    struct pl_start s = *(struct pl_start *)p;
    free(p);
    if (s.name[0]) {
        // Only a thread with no name of its own: still the creator's.
        char now[16] = {0};
        if (prctl(PR_GET_NAME, now, 0, 0, 0) == 0 && strcmp(now, s.inherited) == 0)
            prctl(PR_SET_NAME, s.name, 0, 0, 0);
        uint32_t i = atomic_fetch_add_explicit(&next_start, 1, memory_order_relaxed);
        if (i < PL_STARTS) {
            atomic_store_explicit(&starts[i].site, s.site, memory_order_relaxed);
            atomic_store_explicit(&starts[i].tid, (int32_t)syscall(SYS_gettid), memory_order_release);
        }
    }
    return s.fn(s.arg);
}

int pthread_create(pthread_t *t, const pthread_attr_t *a, void *(*fn)(void *), void *arg) {
    create_fn real = REAL(r_create, "pthread_create");
    // Inside another wrapper (the self-test's thread, a lock's bookkeeping):
    // as it is.
    if (inside) return real(t, a, fn, arg);
    int saved = errno;
    struct pl_start *s = malloc(sizeof *s);
    if (!s) {
        errno = saved;
        return real(t, a, fn, arg);
    }
    inside = 1;
    s->fn = fn;
    s->arg = arg;
    choose_name(s);
    inside = 0;
    errno = saved;
    int r = real(t, a, pl_start_thread, s);
    if (r != 0) {
        saved = errno;
        free(s);
        errno = saved;
    }
    return r;
}

// ---- for the Rust side ----

void pl_locks_enable(int mode) {
    if (mode) owner_self_test();
    atomic_store(&on, mode);
}

// For tests: what the self-test would have found.
void pl_locks_set_owner_readable(int ok) { atomic_store(&owner_readable, ok); }

struct pl_lock_row {
    uint64_t lock;
    uint64_t holds;
    uint64_t off_cpu;
    uint64_t max_wall;
    uint64_t max_cpu;
    uint32_t site;
    uint8_t lib;
    uint8_t kind;
};

// Reads slot `i`, when it holds a lock that was held; returns 0 past the end.
// `holds` and `off_cpu` count from the start; `max_wall`, its `site` and
// `max_cpu` are those of the holds since this slot was last read, 0 if none.
int pl_locks_take(size_t i, struct pl_lock_row *out) {
    if (i >= PL_SLOTS) return 0;
    struct pl_lock_slot *s = &slots[i];
    out->lock = atomic_load_explicit(&s->key, memory_order_acquire);
    out->holds = atomic_load_explicit(&s->holds, memory_order_relaxed);
    out->off_cpu = atomic_load_explicit(&s->off_cpu, memory_order_relaxed);
    uint64_t longest = atomic_exchange_explicit(&s->longest, 0, memory_order_relaxed);
    out->max_wall = longest >> PL_SITE_BITS;
    out->site = (uint32_t)(longest & ((1u << PL_SITE_BITS) - 1));
    out->max_cpu = atomic_exchange_explicit(&s->max_cpu, 0, memory_order_relaxed);
    out->lib = atomic_load_explicit(&s->lib, memory_order_relaxed);
    out->kind = atomic_load_explicit(&s->kind, memory_order_relaxed);
    return 1;
}

// The return address a site stands for, 0 when unknown.
const void *pl_locks_site(uint32_t site) {
    if (site == 0 || site > PL_CALLERS) return 0;
    return (const void *)atomic_load_explicit(&callers[site - 1].addr, memory_order_acquire);
}

uint64_t pl_locks_lost(void) { return atomic_load(&lost); }

struct pl_user_row {
    uint64_t lock;
    uint64_t holds;
    uint64_t max_wall;
    uint64_t waits;
    uint64_t max_wait;
    uint32_t gen;
    uint32_t serial;
};

// Reads (lock, generation, thread) slot `i`; returns 0 past the end. `holds`
// and `waits` count from the start, `max_wall` and `max_wait` are the longest
// since this slot was last read.
int pl_locks_user_take(size_t i, struct pl_user_row *out) {
    if (i >= PL_USERS) return 0;
    struct pl_user_slot *u = &users[i];
    out->lock = atomic_load_explicit(&u->key, memory_order_acquire);
    uint64_t w = atomic_load_explicit(&u->who, memory_order_acquire);
    out->gen = (uint32_t)(w >> 32);
    out->serial = (uint32_t)w;
    out->holds = atomic_load_explicit(&u->holds, memory_order_relaxed);
    out->max_wall = atomic_exchange_explicit(&u->longest, 0, memory_order_relaxed);
    out->waits = atomic_load_explicit(&u->waits, memory_order_relaxed);
    out->max_wait = atomic_exchange_explicit(&u->longest_wait, 0, memory_order_relaxed);
    return 1;
}

// Thread `serial`'s id, and whether it is alive; 0 when there is none.
int pl_locks_thread(uint32_t serial, int32_t *tid, int *alive) {
    if (serial == 0 || serial >= PL_THREADS) return 0;
    *tid = atomic_load_explicit(&threads[serial].tid, memory_order_relaxed);
    *alive = atomic_load_explicit(&threads[serial].alive, memory_order_acquire);
    return *tid != 0;
}

uint64_t pl_locks_users_lost(void) { return atomic_load(&users_lost); }
uint64_t pl_locks_generations(void) { return atomic_load(&generations); }

int pl_locks_owner_readable(void) { return atomic_load(&owner_readable); }

struct pl_holder_row {
    uint64_t lock;
    uint64_t waits;
    uint64_t max_wait;
    uint32_t gen; // its low 16 bits
    uint32_t serial;
    int32_t holder;
};

// Reads (lock, generation, waiter, holder) slot `i`; returns 0 past the end.
// `waits` counts from the start, `max_wait` is the longest since last read.
int pl_locks_holder_take(size_t i, struct pl_holder_row *out) {
    if (i >= PL_HOLDERS) return 0;
    struct pl_holder_slot *h = &holders[i];
    out->lock = atomic_load_explicit(&h->key, memory_order_acquire);
    uint64_t w = atomic_load_explicit(&h->who, memory_order_acquire);
    out->gen = (uint32_t)(w >> 48);
    out->serial = (uint32_t)(w >> 32) & 0xffff;
    out->holder = (int32_t)(uint32_t)w;
    out->waits = atomic_load_explicit(&h->waits, memory_order_relaxed);
    out->max_wait = atomic_exchange_explicit(&h->longest, 0, memory_order_relaxed);
    return 1;
}

// The forwarded calls, for measuring the wrappers' own cost.
int sched_yield(void) {
    if (mw_held > 0) atomic_fetch_add_explicit(&yields_holding, 1, memory_order_relaxed);
    return REAL(r_yield, "sched_yield")();
}

uint64_t pl_locks_yields_holding(void) { return atomic_load(&yields_holding); }
int pl_real_sched_yield(void) { return REAL(r_yield, "sched_yield")(); }

int pl_real_mutex_lock(pthread_mutex_t *m) { return REAL(r_lock, "pthread_mutex_lock")(m); }
int pl_real_mutex_unlock(pthread_mutex_t *m) { return REAL(r_unlock, "pthread_mutex_unlock")(m); }

// Per lock, as `pl_locks_take`'s slot `i`: taken while another middleware
// lock was held, the last such outer lock, and condition waits made while it
// was held; counted from the start (#628).
struct pl_nest_row {
    uint64_t lock;
    uint64_t nested;
    uint64_t outer;
    uint64_t cond_inside;
    uint64_t off_blocked;
    uint64_t off_preempted;
};

int pl_locks_nest_take(size_t i, struct pl_nest_row *out) {
    if (i >= PL_SLOTS) return 0;
    struct pl_lock_slot *s = &slots[i];
    out->lock = atomic_load_explicit(&s->key, memory_order_acquire);
    out->nested = atomic_load_explicit(&s->nested, memory_order_relaxed);
    out->outer = atomic_load_explicit(&s->outer, memory_order_relaxed);
    out->cond_inside = atomic_load_explicit(&s->cond_inside, memory_order_relaxed);
    out->off_blocked = atomic_load_explicit(&s->off_blocked, memory_order_relaxed);
    out->off_preempted = atomic_load_explicit(&s->off_preempted, memory_order_relaxed);
    return 1;
}

// The `i`th thread named at its creation: its id and its creator's site (as
// `pl_locks_site` names it); returns 0 past the last, and `*tid` 0 for one
// not started yet.
int pl_locks_start_take(size_t i, int32_t *tid, uint32_t *site) {
    uint32_t n = atomic_load_explicit(&next_start, memory_order_relaxed);
    if (i >= n || i >= PL_STARTS) return 0;
    *tid = atomic_load_explicit(&starts[i].tid, memory_order_acquire);
    *site = atomic_load_explicit(&starts[i].site, memory_order_relaxed);
    return 1;
}

int pl_real_pthread_create(pthread_t *t, const pthread_attr_t *a, void *(*fn)(void *), void *arg) {
    return REAL(r_create, "pthread_create")(t, a, fn, arg);
}

// The `n`th blocked hold (from 0), when still in the ring: its lock, site,
// thread and times. Returns 1 with it, 0 past the last written, -1 while it
// is being written (read it again later), -2 when it was overwritten.
int pl_locks_blocked_take(uint64_t n, uint64_t *lock, uint32_t *site, int32_t *tid,
                          uint64_t *from, uint64_t *to) {
    uint64_t next = atomic_load_explicit(&blocked_next, memory_order_acquire);
    if (n >= next) return 0;
    if (next - n > PL_BLOCKED) return -2;
    struct pl_blocked *b = &blocked[n % PL_BLOCKED];
    if (atomic_load_explicit(&b->seq, memory_order_acquire) != n + 1) return -1;
    *lock = b->lock;
    *site = b->site;
    *tid = b->tid;
    *from = b->from;
    *to = b->to;
    atomic_thread_fence(memory_order_acquire);
    if (atomic_load_explicit(&b->seq, memory_order_relaxed) == n + 1) return 1;
    return atomic_load_explicit(&blocked_next, memory_order_relaxed) - n > PL_BLOCKED ? -2 : -1;
}
