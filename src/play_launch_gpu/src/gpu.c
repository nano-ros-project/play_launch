// How long a process's GPU segments take, and when it creates a GPU context
// (play_launch #714).
//
// A segment is what a thread hands the device between two of its
// synchronisations: it begins at the thread's first enqueue after its last
// synchronisation (a kernel launch, a graph launch, an asynchronous copy)
// and ends when a synchronising call returns (a stream, context or event
// synchronisation). Its length is wall time on the thread, so it includes
// any time the device spent on other work: that is the quantity a blocking
// analysis charges, and the one a run must show stays under its bound.
//
// A context's creation is kept with its time: a context created while other
// work runs disturbed that work by about 100 ms on Orin (Bakita and
// Anderson, RTAS 2024), so play_launch reports one created after startup.
//
// Three ways reach the driver, and each is wrapped:
// - a direct call of an exported `cu*` symbol (a program linked against
//   libcuda): this library exports the same names and forwards each to the
//   next definition;
// - `dlsym` of such a name on a handle (a program that dlopens libcuda):
//   this library interposes `dlsym`, and for a wrapped name returns the
//   wrapper, having looked the real one up on the caller's handle;
// - `cuGetProcAddress` (the CUDA runtime since 11.3, linked statically or
//   not, takes every driver entry point through it): the wrapper asks the
//   real one, and for a wrapped name stores what it returned and gives back
//   the wrapper. The same name can mean different functions by the flags
//   (legacy or per-thread default stream) and by the version asked for, so
//   each wrapped name has a slot per stream flag, and a name whose signature
//   changed across versions is wrapped only in the range of versions where
//   it has the signature written here.
//
// `dlsym` is on every process's path, so its fast path, any name that does
// not begin with `cu`, is a tail call into glibc's: glibc finds the caller of
// `dlsym(RTLD_NEXT, ...)` by its return address, and a call that returned
// here first would make this library the caller. The crate's test checks a
// library preloaded after this one still finds its own next definition.
//
// It measures and never changes what the driver does.

#define _GNU_SOURCE
#include <dlfcn.h>
#include <stdatomic.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

typedef int CUresult;
typedef int CUdevice;
typedef void *CUfunction;
typedef void *CUstream;
typedef void *CUcontext;
typedef void *CUevent;
typedef void *CUgraphExec;
typedef unsigned long long CUdeviceptr;
typedef unsigned long long cuuint64_t;

#define CUDA_SUCCESS 0
// CUDA_ERROR_NOT_FOUND: what a wrapper answers when no real function exists.
#define PL_NOT_FOUND 500
#define PL_CONTEXTS 64

enum { HOOK_DIRECT = 1, HOOK_DLSYM = 2, HOOK_GETPROC = 4 };
enum { CTX_PRIMARY = 1, CTX_CREATED = 2 };

typedef void *(*dlsym_fn)(void *, const char *);
static dlsym_fn real_dlsym;

static dlsym_fn the_dlsym(void) {
    dlsym_fn f = __atomic_load_n(&real_dlsym, __ATOMIC_ACQUIRE);
    if (f) return f;
    static const char *versions[] = {"GLIBC_2.34", "GLIBC_2.17", "GLIBC_2.2.5"};
    for (size_t i = 0; i < sizeof versions / sizeof *versions && !f; i++)
        f = (dlsym_fn)dlvsym(RTLD_NEXT, "dlsym", versions[i]);
    __atomic_store_n(&real_dlsym, f, __ATOMIC_RELEASE);
    return f;
}

// ---- what is kept ----

static _Atomic uint64_t segments;
static _Atomic uint64_t longest_ns;
static _Atomic uint64_t longest_tid;
static _Atomic uint64_t longest_ever_ns;
static _Atomic uint32_t hooked;

struct pl_gpu_context {
    uint64_t mono_ns;
    uint64_t tid;
    int32_t device;
    uint32_t kind;
};
static struct pl_gpu_context contexts[PL_CONTEXTS];
static _Atomic uint32_t context_count;
static _Atomic uint64_t primary_seen; // devices 0..63 whose primary context was retained

static __thread uint64_t seg_start;
static __thread uint64_t my_tid;

static uint64_t now_ns(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000000ull + (uint64_t)t.tv_nsec;
}

static uint64_t tid(void) {
    if (!my_tid) my_tid = (uint64_t)syscall(SYS_gettid);
    return my_tid;
}

static void note_hook(uint32_t how) {
    atomic_fetch_or_explicit(&hooked, how, memory_order_relaxed);
}

static void seg_begin(void) {
    if (!seg_start) seg_start = now_ns();
}

static void seg_end(void) {
    if (!seg_start) return;
    uint64_t d = now_ns() - seg_start;
    seg_start = 0;
    atomic_fetch_add_explicit(&segments, 1, memory_order_relaxed);
    uint64_t cur = atomic_load_explicit(&longest_ns, memory_order_relaxed);
    while (d > cur) {
        if (atomic_compare_exchange_weak(&longest_ns, &cur, d)) {
            atomic_store_explicit(&longest_tid, tid(), memory_order_relaxed);
            break;
        }
    }
    cur = atomic_load_explicit(&longest_ever_ns, memory_order_relaxed);
    while (d > cur && !atomic_compare_exchange_weak(&longest_ever_ns, &cur, d)) {
    }
}

static void note_context(int32_t device, uint32_t kind) {
    if (kind == CTX_PRIMARY && device >= 0 && device < 64) {
        uint64_t bit = 1ull << device;
        if (atomic_fetch_or(&primary_seen, bit) & bit) return; // retained again
    }
    uint32_t i = atomic_fetch_add(&context_count, 1);
    if (i >= PL_CONTEXTS) return;
    contexts[i].mono_ns = now_ns();
    contexts[i].tid = tid();
    contexts[i].device = device;
    __atomic_store_n(&contexts[i].kind, kind, __ATOMIC_RELEASE);
}

// ---- the wrapped entry points ----
//
// X(export, getproc, min_version, max_version, has_ptsz, kind, ret params, args)
// `export` is the exported symbol (slot 0) and `export_ptsz` its per-thread
// twin (slot 1, where `has_ptsz`); slot 2 is the one `cuGetProcAddress`
// gives for the default stream flag. `getproc` is the name the runtime asks
// `cuGetProcAddress` for, wrapped for versions in [min, max) (max 0: no end).
// kind: 1 enqueue, 2 synchronise.

#define PL_ENTRIES(X)                                                                          \
    X(cuLaunchKernel, "cuLaunchKernel", 4000, 0, 1, 1,                                         \
      (CUfunction f, unsigned gx, unsigned gy, unsigned gz, unsigned bx, unsigned by,          \
       unsigned bz, unsigned sh, CUstream s, void **p, void **e),                              \
      (f, gx, gy, gz, bx, by, bz, sh, s, p, e))                                                \
    X(cuLaunchKernelEx, "cuLaunchKernelEx", 11060, 0, 1, 1,                                    \
      (const void *config, CUfunction f, void **p, void **e), (config, f, p, e))               \
    X(cuGraphLaunch, "cuGraphLaunch", 10000, 0, 1, 1, (CUgraphExec g, CUstream s), (g, s))     \
    X(cuMemcpyHtoDAsync_v2, "cuMemcpyHtoDAsync", 3020, 0, 1, 1,                                \
      (CUdeviceptr dst, const void *src, size_t n, CUstream s), (dst, src, n, s))              \
    X(cuMemcpyDtoHAsync_v2, "cuMemcpyDtoHAsync", 3020, 0, 1, 1,                                \
      (void *dst, CUdeviceptr src, size_t n, CUstream s), (dst, src, n, s))                    \
    X(cuMemcpyDtoDAsync_v2, "cuMemcpyDtoDAsync", 3020, 0, 1, 1,                                \
      (CUdeviceptr dst, CUdeviceptr src, size_t n, CUstream s), (dst, src, n, s))              \
    X(cuStreamSynchronize, "cuStreamSynchronize", 2000, 0, 1, 2, (CUstream s), (s))            \
    X(cuEventSynchronize, "cuEventSynchronize", 2000, 0, 0, 2, (CUevent e), (e))               \
    /* cuCtxSynchronize_v2 (12.8) takes a context: wrapped only before it. */                  \
    X(cuCtxSynchronize, "cuCtxSynchronize", 2000, 12080, 0, 2, (void), ())

typedef struct {
    const char *exports[2];
    const char *getproc;
    int min_version, max_version, has_ptsz;
    _Atomic(void *) *real; // 3 slots
    void *wrap[3];
} entry_t;

static void *resolve(_Atomic(void *) *slot, const char *name) {
    void *r = atomic_load_explicit(slot, memory_order_acquire);
    if (r) return r;
    dlsym_fn d = the_dlsym();
    r = d ? d(RTLD_NEXT, name) : NULL;
    if (r) {
        // Nothing handed this slot a function: the caller reached the
        // exported name directly.
        atomic_store_explicit(slot, r, memory_order_release);
        note_hook(HOOK_DIRECT);
    }
    return r;
}

#define PL_BEFORE_1 seg_begin();
#define PL_BEFORE_2
#define PL_AFTER_1
#define PL_AFTER_2 seg_end();

#define PL_WRAPPER(name, fname, slot, lazy, kind, params, args)                              \
    CUresult fname params {                                                                    \
        typedef CUresult(*fn_t) params;                                                        \
        fn_t r = (fn_t)(lazy ? resolve(&real_##name[slot], lazy)                               \
                             : atomic_load_explicit(&real_##name[slot], memory_order_acquire)); \
        if (!r) return PL_NOT_FOUND;                                                           \
        PL_BEFORE_##kind CUresult res = r args;                                                \
        PL_AFTER_##kind return res;                                                            \
    }

#define PL_DEFINE(name, getproc, mn, mx, ptsz, kind, params, args)                             \
    static _Atomic(void *) real_##name[3];                                                     \
    __attribute__((visibility("default"))) PL_WRAPPER(name, name, 0, #name, kind, params, args) \
    __attribute__((visibility("default")))                                                     \
    PL_WRAPPER(name, name##_ptsz, 1, (ptsz ? #name "_ptsz" : NULL), kind, params, args)        \
    static PL_WRAPPER(name, pl_default_##name, 2, (const char *)NULL, kind, params, args)

PL_ENTRIES(PL_DEFINE)

#define PL_ROW(name, getproc, mn, mx, ptsz, kind, params, args)                                \
    {{#name, ptsz ? #name "_ptsz" : NULL}, getproc, mn, mx, ptsz, real_##name,                 \
     {(void *)name, (void *)name##_ptsz, (void *)pl_default_##name}},

static const entry_t entries[] = {PL_ENTRIES(PL_ROW)};
#define PL_NENTRIES (sizeof entries / sizeof *entries)

// ---- contexts ----

static _Atomic(void *) real_retain[3];

static CUresult retain_with(int slot, CUcontext *c, CUdevice d) {
    typedef CUresult (*fn_t)(CUcontext *, CUdevice);
    fn_t r = (fn_t)(slot == 0 ? resolve(&real_retain[0], "cuDevicePrimaryCtxRetain")
                              : atomic_load_explicit(&real_retain[slot], memory_order_acquire));
    if (!r) return PL_NOT_FOUND;
    CUresult res = r(c, d);
    if (res == CUDA_SUCCESS) note_context(d, CTX_PRIMARY);
    return res;
}

__attribute__((visibility("default"))) CUresult cuDevicePrimaryCtxRetain(CUcontext *c, CUdevice d) {
    return retain_with(0, c, d);
}
static CUresult pl_default_retain(CUcontext *c, CUdevice d) { return retain_with(2, c, d); }

static _Atomic(void *) real_create_v2, real_create_v3, real_create_v4;

__attribute__((visibility("default"))) CUresult cuCtxCreate_v2(CUcontext *c, unsigned flags, CUdevice d) {
    typedef CUresult (*fn_t)(CUcontext *, unsigned, CUdevice);
    fn_t r = (fn_t)resolve(&real_create_v2, "cuCtxCreate_v2");
    if (!r) return PL_NOT_FOUND;
    CUresult res = r(c, flags, d);
    if (res == CUDA_SUCCESS) note_context(d, CTX_CREATED);
    return res;
}

__attribute__((visibility("default"))) CUresult cuCtxCreate_v3(CUcontext *c, void *params, int n,
                                                               unsigned flags, CUdevice d) {
    typedef CUresult (*fn_t)(CUcontext *, void *, int, unsigned, CUdevice);
    fn_t r = (fn_t)resolve(&real_create_v3, "cuCtxCreate_v3");
    if (!r) return PL_NOT_FOUND;
    CUresult res = r(c, params, n, flags, d);
    if (res == CUDA_SUCCESS) note_context(d, CTX_CREATED);
    return res;
}

__attribute__((visibility("default"))) CUresult cuCtxCreate_v4(CUcontext *c, void *params,
                                                               unsigned flags, CUdevice d) {
    typedef CUresult (*fn_t)(CUcontext *, void *, unsigned, CUdevice);
    fn_t r = (fn_t)resolve(&real_create_v4, "cuCtxCreate_v4");
    if (!r) return PL_NOT_FOUND;
    CUresult res = r(c, params, flags, d);
    if (res == CUDA_SUCCESS) note_context(d, CTX_CREATED);
    return res;
}

// ---- cuGetProcAddress ----

#define PL_FLAG_LEGACY 1
#define PL_FLAG_PER_THREAD 2

static void *getproc_wrapper_v1(void);
static void *getproc_wrapper_v2(void);

// What to hand back for `symbol`, given what the real function returned.
static void *wrap_proc(const char *symbol, void *pfn, int version, cuuint64_t flags) {
    if (!pfn || !symbol) return pfn;
    for (size_t i = 0; i < PL_NENTRIES; i++) {
        const entry_t *e = &entries[i];
        if (strcmp(symbol, e->getproc) != 0) continue;
        if (version < e->min_version || (e->max_version && version >= e->max_version)) return pfn;
        int slot = 2;
        if (flags == PL_FLAG_LEGACY) slot = 0;
        else if (flags == PL_FLAG_PER_THREAD && e->has_ptsz) slot = 1;
        atomic_store_explicit(&e->real[slot], pfn, memory_order_release);
        note_hook(HOOK_GETPROC);
        return e->wrap[slot];
    }
    if (strcmp(symbol, "cuDevicePrimaryCtxRetain") == 0) {
        atomic_store_explicit(&real_retain[2], pfn, memory_order_release);
        note_hook(HOOK_GETPROC);
        return (void *)pl_default_retain;
    }
    // The runtime can ask for the entry point itself: keep wrapping. From
    // 12.0 the name is answered with the five-argument form.
    if (strcmp(symbol, "cuGetProcAddress") == 0) return version >= 12000 ? getproc_wrapper_v2() : getproc_wrapper_v1();
    return pfn;
}

static _Atomic(void *) real_getproc_v1, real_getproc_v2;

__attribute__((visibility("default"))) CUresult cuGetProcAddress(const char *symbol, void **pfn,
                                                                 int version, cuuint64_t flags) {
    typedef CUresult (*fn_t)(const char *, void **, int, cuuint64_t);
    fn_t r = (fn_t)resolve(&real_getproc_v1, "cuGetProcAddress");
    if (!r) return PL_NOT_FOUND;
    CUresult res = r(symbol, pfn, version, flags);
    if (res == CUDA_SUCCESS && pfn) *pfn = wrap_proc(symbol, *pfn, version, flags);
    return res;
}

__attribute__((visibility("default"))) CUresult cuGetProcAddress_v2(const char *symbol, void **pfn,
                                                                    int version, cuuint64_t flags,
                                                                    int *status) {
    typedef CUresult (*fn_t)(const char *, void **, int, cuuint64_t, int *);
    fn_t r = (fn_t)resolve(&real_getproc_v2, "cuGetProcAddress_v2");
    if (!r) return PL_NOT_FOUND;
    CUresult res = r(symbol, pfn, version, flags, status);
    if (res == CUDA_SUCCESS && pfn) *pfn = wrap_proc(symbol, *pfn, version, flags);
    return res;
}

static void *getproc_wrapper_v1(void) { return (void *)cuGetProcAddress; }
static void *getproc_wrapper_v2(void) { return (void *)cuGetProcAddress_v2; }

// ---- dlsym ----

// A `cu*` name looked up on a handle: the wrapper for a wrapped one.
__attribute__((noinline)) static void *cu_dlsym(void *handle, const char *name) {
    dlsym_fn d = the_dlsym();
    if (!d) return NULL;
    void *p = d(handle, name);
    if (!p) return p;
    for (size_t i = 0; i < PL_NENTRIES; i++) {
        const entry_t *e = &entries[i];
        for (int s = 0; s < 2; s++) {
            if (e->exports[s] && strcmp(name, e->exports[s]) == 0) {
                atomic_store_explicit(&e->real[s], p, memory_order_release);
                note_hook(HOOK_DLSYM);
                return e->wrap[s];
            }
        }
    }
    struct {
        const char *name;
        _Atomic(void *) *slot;
        void *wrap;
    } more[] = {
        {"cuDevicePrimaryCtxRetain", &real_retain[0], (void *)cuDevicePrimaryCtxRetain},
        {"cuCtxCreate_v2", &real_create_v2, (void *)cuCtxCreate_v2},
        {"cuCtxCreate_v3", &real_create_v3, (void *)cuCtxCreate_v3},
        {"cuCtxCreate_v4", &real_create_v4, (void *)cuCtxCreate_v4},
        {"cuGetProcAddress", &real_getproc_v1, (void *)cuGetProcAddress},
        {"cuGetProcAddress_v2", &real_getproc_v2, (void *)cuGetProcAddress_v2},
    };
    for (size_t i = 0; i < sizeof more / sizeof *more; i++) {
        if (strcmp(name, more[i].name) == 0) {
            atomic_store_explicit(more[i].slot, p, memory_order_release);
            note_hook(HOOK_DLSYM);
            return more[i].wrap;
        }
    }
    return p;
}

// Interposed for every process this library is preloaded into. Anything not
// `cu*` must reach glibc as a tail call (see the header).
__attribute__((visibility("default"))) void *dlsym(void *handle, const char *name) {
    // glibc declares `name` non-null; a caller may still pass NULL, which
    // glibc itself answers. Hide the declaration from the check.
    const char *n = name;
    __asm__("" : "+r"(n));
    if (n && n[0] == 'c' && n[1] == 'u') return cu_dlsym(handle, name);
    return the_dlsym()(handle, name);
}

// ---- what play_launch reads ----

struct pl_gpu_reading {
    uint64_t segments;
    uint64_t longest_ns; // since the last reading
    uint64_t longest_tid;
    uint64_t longest_ever_ns;
    uint32_t contexts;
    uint32_t hooked;
};

// The totals, and the longest segment since the last reading, which starts
// anew.
__attribute__((visibility("default"))) void pl_gpu_read(struct pl_gpu_reading *out) {
    out->segments = atomic_load(&segments);
    out->longest_tid = atomic_load(&longest_tid);
    out->longest_ns = atomic_exchange(&longest_ns, 0);
    out->longest_ever_ns = atomic_load(&longest_ever_ns);
    uint32_t n = atomic_load(&context_count);
    out->contexts = n < PL_CONTEXTS ? n : PL_CONTEXTS;
    out->hooked = atomic_load(&hooked);
}

// The i-th context created, once its record is complete: 1, else 0.
__attribute__((visibility("default"))) int pl_gpu_context(uint32_t i, struct pl_gpu_context *out) {
    if (i >= PL_CONTEXTS || i >= atomic_load(&context_count)) return 0;
    uint32_t kind = __atomic_load_n(&contexts[i].kind, __ATOMIC_ACQUIRE);
    if (!kind) return 0;
    *out = contexts[i];
    out->kind = kind;
    return 1;
}
