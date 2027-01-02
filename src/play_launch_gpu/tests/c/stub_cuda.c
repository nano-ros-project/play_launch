// A stand-in for libcuda: each call succeeds, and a synchronisation takes
// PL_STUB_SYNC_MS (default 2 ms). `cuGetProcAddress` answers with functions
// this library does not export, as the real driver does, so a wrapper can
// only have come from the name it was asked for.
#define _GNU_SOURCE
#include <stdlib.h>
#include <string.h>
#include <time.h>

typedef int CUresult;
typedef unsigned long long cuuint64_t;

static void sleep_ms(void) {
    const char *e = getenv("PL_STUB_SYNC_MS");
    long ms = e ? atol(e) : 2;
    struct timespec t = {ms / 1000, (ms % 1000) * 1000000L};
    nanosleep(&t, NULL);
}

static CUresult launch(void *f, unsigned a, unsigned b, unsigned c, unsigned d, unsigned e, unsigned g,
                       unsigned sh, void *s, void **p, void **x) {
    return 0;
}
static CUresult sync_stream(void *s) { sleep_ms(); return 0; }
static CUresult retain(void **c, int d) { *c = (void *)0x1; return 0; }

CUresult cuLaunchKernel(void *f, unsigned a, unsigned b, unsigned c, unsigned d, unsigned e, unsigned g,
                        unsigned sh, void *s, void **p, void **x) {
    return launch(f, a, b, c, d, e, g, sh, s, p, x);
}
CUresult cuLaunchKernel_ptsz(void *f, unsigned a, unsigned b, unsigned c, unsigned d, unsigned e, unsigned g,
                             unsigned sh, void *s, void **p, void **x) {
    return launch(f, a, b, c, d, e, g, sh, s, p, x);
}
CUresult cuStreamSynchronize(void *s) { return sync_stream(s); }
CUresult cuStreamSynchronize_ptsz(void *s) { return sync_stream(s); }
CUresult cuCtxSynchronize(void) { sleep_ms(); return 0; }
CUresult cuDevicePrimaryCtxRetain(void **c, int d) { return retain(c, d); }
CUresult cuCtxCreate_v2(void **c, unsigned f, int d) { *c = (void *)0x2; return 0; }

static CUresult query(void *s) { return 0; }
static CUresult record(void *e, void *s) { return 0; }
static CUresult event_sync(void *e) { sleep_ms(); return 0; }
static CUresult event_query(void *e) { return 0; }
static CUresult destroy(void *s) { return 0; }
CUresult cuStreamQuery(void *s) { return query(s); }

CUresult cuGetProcAddress_v2(const char *sym, void **pfn, int version, cuuint64_t flags, int *status) {
    if (status) *status = 0;
    if (!strcmp(sym, "cuLaunchKernel")) *pfn = (void *)launch;
    else if (!strcmp(sym, "cuStreamSynchronize")) *pfn = (void *)sync_stream;
    else if (!strcmp(sym, "cuDevicePrimaryCtxRetain")) *pfn = (void *)retain;
    else if (!strcmp(sym, "cuStreamQuery")) *pfn = (void *)query;
    else if (!strcmp(sym, "cuEventRecord")) *pfn = (void *)record;
    else if (!strcmp(sym, "cuEventSynchronize")) *pfn = (void *)event_sync;
    else if (!strcmp(sym, "cuEventQuery")) *pfn = (void *)event_query;
    else if (!strcmp(sym, "cuStreamDestroy")) *pfn = (void *)destroy;
    else if (!strcmp(sym, "cuGetProcAddress")) *pfn = (void *)cuGetProcAddress_v2;
    else { *pfn = NULL; if (status) *status = 1; return 500; }
    return 0;
}
