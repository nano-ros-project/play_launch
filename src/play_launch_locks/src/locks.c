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

#define _GNU_SOURCE
#include <dlfcn.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdint.h>
#include <string.h>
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
};

static struct pl_lock_slot slots[PL_SLOTS];

// Who holds each lock (#124 B, step 1): per lock and thread, the holds and,
// since the table was last read, the longest in wall time. Which threads
// take a lock, at which priority, is what priority inheritance would act
// on; the reader asks the kernel each thread's policy.
#define PL_USERS 32768
struct pl_user_slot {
    _Atomic uintptr_t lock;
    _Atomic int32_t tid;
    _Atomic uint64_t holds;
    _Atomic uint64_t longest;
};
static struct pl_user_slot users[PL_USERS];
static _Atomic uint64_t users_lost; // holds with no free (lock, thread) slot
static __thread int32_t my_tid __attribute__((tls_model("initial-exec")));
// Holds that were not counted: no free slot, a stack too deep, a wrapper
// entered from inside another (a signal handler), or an unlock with no lock
// taken on this thread since measuring began. A reading that is not complete
// says so, through this, rather than reading short.
static _Atomic uint64_t lost;
// Bits: 1 on, 2 every caller (tests), 4 also the holder's CPU time. Reading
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
};
static __thread struct held stack[PL_DEPTH] __attribute__((tls_model("initial-exec")));
static __thread int depth __attribute__((tls_model("initial-exec")));
static __thread int inside __attribute__((tls_model("initial-exec")));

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

// A child of fork(2) is a new thread with its parent's thread-locals.
static void forget_tid(void) { my_tid = 0; }
__attribute__((constructor)) static void pl_locks_init(void) { pthread_atfork(0, 0, forget_tid); }

// The (lock, thread) slot of this thread's holds of `lock`. A slot is
// claimed by its lock first and its thread second; a claimer that loses the
// thread's race moves on.
static struct pl_user_slot *user_of(const void *lock) {
    if (!my_tid) my_tid = (int32_t)syscall(SYS_gettid);
    uintptr_t a = (uintptr_t)lock;
    size_t i = ((a >> 3) * 31u + (size_t)my_tid) % PL_USERS;
    for (size_t n = 0; n < 64; n++, i = (i + 1) % PL_USERS) {
        uintptr_t k = atomic_load_explicit(&users[i].lock, memory_order_acquire);
        int32_t t = atomic_load_explicit(&users[i].tid, memory_order_acquire);
        if (k == a && t == my_tid) return &users[i];
        if (k == 0) {
            uintptr_t z = 0;
            if (!atomic_compare_exchange_strong(&users[i].lock, &z, a)) {
                if (z != a) continue;
            }
            int32_t zt = 0;
            if (atomic_compare_exchange_strong(&users[i].tid, &zt, my_tid) || zt == my_tid)
                return &users[i];
            continue;
        }
        if (k == a && t == 0) {
            int32_t zt = 0;
            if (atomic_compare_exchange_strong(&users[i].tid, &zt, my_tid) || zt == my_tid)
                return &users[i];
        }
    }
    return 0;
}

// An entry for a lock this thread took that is not the middleware's: kept so
// that its unlock finds it, never timed or counted.
#define LIB_UNTIMED 0xff

static void push(const void *lock, uint64_t wall, uint64_t cpu, uint16_t site, uint8_t lib,
                 uint8_t kind) {
    stack[depth++] = (struct held){lock, wall, cpu, site, lib, kind};
}

// `lib`, `site`: the library and site to take it as, else 0xff to find them
// from the caller.
static void taken_as(const void *lock, const void *caller, uint8_t kind, uint8_t lib,
                     uint16_t site) {
    int mode = atomic_load_explicit(&on, memory_order_relaxed);
    if (!mode) return;
    if (inside || depth >= PL_DEPTH) {
        atomic_fetch_add_explicit(&lost, 1, memory_order_relaxed);
        return;
    }
    inside = 1;
    if (lib == 0xff) lib = lib_of(caller, &site);
    if (lib != LIB_OTHER || (mode & 2)) {
        uint64_t cpu = (mode & 4) ? ns(CLOCK_THREAD_CPUTIME_ID) : 0;
        push(lock, ns(CLOCK_MONOTONIC), cpu, site, lib, kind);
    } else {
        push(lock, 0, 0, 0, LIB_UNTIMED, kind);
    }
    inside = 0;
}

static void taken(const void *lock, const void *caller, uint8_t kind) {
    taken_as(lock, caller, kind, 0xff, 0);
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
    uint64_t wall = ns(CLOCK_MONOTONIC) - h.wall;
    int with_cpu = atomic_load_explicit(&on, memory_order_relaxed) & 4;
    uint64_t cpu = with_cpu ? ns(CLOCK_THREAD_CPUTIME_ID) - h.cpu : 0;
    struct pl_lock_slot *s = slot_of(lock);
    if (s) {
        atomic_store_explicit(&s->lib, h.lib, memory_order_relaxed);
        atomic_store_explicit(&s->kind, h.kind, memory_order_relaxed);
        atomic_fetch_add_explicit(&s->holds, 1, memory_order_relaxed);
        if (with_cpu && wall > cpu + PL_OFF_CPU_NS)
            atomic_fetch_add_explicit(&s->off_cpu, 1, memory_order_relaxed);
        fetch_max(&s->longest, wall << PL_SITE_BITS | h.site);
        if (with_cpu) fetch_max(&s->max_cpu, cpu);
        struct pl_user_slot *u = user_of(lock);
        if (u) {
            atomic_fetch_add_explicit(&u->holds, 1, memory_order_relaxed);
            fetch_max(&u->longest, wall);
        } else {
            atomic_fetch_add_explicit(&users_lost, 1, memory_order_relaxed);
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

int pthread_mutex_lock(pthread_mutex_t *m) {
    int r = REAL(r_lock, "pthread_mutex_lock")(m);
    if (r == 0) taken(m, __builtin_return_address(0), KIND_MUTEX);
    return r;
}

int pthread_mutex_trylock(pthread_mutex_t *m) {
    int r = REAL(r_trylock, "pthread_mutex_trylock")(m);
    if (r == 0) taken(m, __builtin_return_address(0), KIND_MUTEX);
    return r;
}

int pthread_mutex_timedlock(pthread_mutex_t *m, const struct timespec *t) {
    int r = REAL(r_timedlock, "pthread_mutex_timedlock")(m, t);
    if (r == 0) taken(m, __builtin_return_address(0), KIND_MUTEX);
    return r;
}

int pthread_mutex_clocklock(pthread_mutex_t *m, clockid_t c, const struct timespec *t) {
    int r = REAL(r_clocklock, "pthread_mutex_clocklock")(m, c, t);
    if (r == 0) taken(m, __builtin_return_address(0), KIND_MUTEX);
    return r;
}

int pthread_mutex_unlock(pthread_mutex_t *m) {
    given(m);
    return REAL(r_unlock, "pthread_mutex_unlock")(m);
}

int pthread_rwlock_rdlock(pthread_rwlock_t *l) {
    int r = REAL(r_rdlock, "pthread_rwlock_rdlock")(l);
    if (r == 0) taken(l, __builtin_return_address(0), KIND_RWLOCK);
    return r;
}

int pthread_rwlock_wrlock(pthread_rwlock_t *l) {
    int r = REAL(r_wrlock, "pthread_rwlock_wrlock")(l);
    if (r == 0) taken(l, __builtin_return_address(0), KIND_RWLOCK);
    return r;
}

int pthread_rwlock_tryrdlock(pthread_rwlock_t *l) {
    int r = REAL(r_tryrdlock, "pthread_rwlock_tryrdlock")(l);
    if (r == 0) taken(l, __builtin_return_address(0), KIND_RWLOCK);
    return r;
}

int pthread_rwlock_trywrlock(pthread_rwlock_t *l) {
    int r = REAL(r_trywrlock, "pthread_rwlock_trywrlock")(l);
    if (r == 0) taken(l, __builtin_return_address(0), KIND_RWLOCK);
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
    int r = REAL_COND(r_wait, "pthread_cond_wait")(c, m);
    taken_as(m, __builtin_return_address(0), KIND_MUTEX, lib, site);
    return r;
}

int pthread_cond_timedwait(pthread_cond_t *c, pthread_mutex_t *m, const struct timespec *t) {
    // The hold that resumes is the one the wait ended: a Fast DDS lock waited
    // on through libstdc++'s out-of-line `condition_variable::wait` is still
    // Fast DDS's.
    uint8_t lib;
    uint16_t site;
    given_as(m, &lib, &site);
    int r = REAL_COND(r_timedwait, "pthread_cond_timedwait")(c, m, t);
    taken_as(m, __builtin_return_address(0), KIND_MUTEX, lib, site);
    return r;
}

int pthread_cond_clockwait(pthread_cond_t *c, pthread_mutex_t *m, clockid_t k,
                           const struct timespec *t) {
    uint8_t lib;
    uint16_t site;
    given_as(m, &lib, &site);
    int r = REAL(r_clockwait, "pthread_cond_clockwait")(c, m, k, t);
    taken_as(m, __builtin_return_address(0), KIND_MUTEX, lib, site);
    return r;
}

// ---- for the Rust side ----

void pl_locks_enable(int mode) { atomic_store(&on, mode); }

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
    int32_t tid;
};

// Reads (lock, thread) slot `i`; returns 0 past the end. `holds` counts from
// the start, `max_wall` is the longest since this slot was last read.
int pl_locks_user_take(size_t i, struct pl_user_row *out) {
    if (i >= PL_USERS) return 0;
    struct pl_user_slot *u = &users[i];
    out->lock = atomic_load_explicit(&u->lock, memory_order_acquire);
    out->tid = atomic_load_explicit(&u->tid, memory_order_acquire);
    out->holds = atomic_load_explicit(&u->holds, memory_order_relaxed);
    out->max_wall = atomic_exchange_explicit(&u->longest, 0, memory_order_relaxed);
    return 1;
}

uint64_t pl_locks_users_lost(void) { return atomic_load(&users_lost); }

// The forwarded calls, for measuring the wrappers' own cost.
int pl_real_mutex_lock(pthread_mutex_t *m) { return REAL(r_lock, "pthread_mutex_lock")(m); }
int pl_real_mutex_unlock(pthread_mutex_t *m) { return REAL(r_unlock, "pthread_mutex_unlock")(m); }
