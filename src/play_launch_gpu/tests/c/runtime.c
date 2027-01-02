// Reaches the driver as the CUDA runtime does: dlopen libcuda, take
// cuGetProcAddress_v2 with dlsym on that handle, and every entry point
// through it. Two threads each run segments; then prints the reading.
#define _GNU_SOURCE
#include <dlfcn.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

typedef int CUresult;
typedef CUresult (*getproc_t)(const char *, void **, int, unsigned long long, int *);
typedef CUresult (*launch_t)(void *, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, void *,
                             void **, void **);
typedef CUresult (*sync_t)(void *);
typedef CUresult (*retain_t)(void **, int);

struct reading { uint64_t segments, longest_ns, longest_tid, longest_ever_ns; uint32_t contexts, hooked; uint64_t unmeasured; };
struct context { uint64_t mono_ns, tid; int32_t device; uint32_t kind; };

static launch_t launch;
static sync_t sync_stream;

static void *work(void *arg) {
    for (int i = 0; i < 3; i++) {
        launch(0, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0);
        launch(0, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0);
        sync_stream(0);
    }
    return 0;
}

int main(int argc, char **argv) {
    void *h = dlopen("libcuda.so.1", RTLD_NOW | RTLD_LOCAL);
    if (!h) { fprintf(stderr, "dlopen: %s\n", dlerror()); return 2; }
    getproc_t gp = (getproc_t)dlsym(h, "cuGetProcAddress_v2");
    // Flags: 2, the per-thread default stream, as a `--default-stream
    // per-thread` build asks.
    unsigned long long flags = argc > 1 ? strtoull(argv[1], 0, 10) : 2;
    retain_t retain = 0;
    if (gp(("cuLaunchKernel"), (void **)&launch, 12000, flags, 0) ||
        gp("cuStreamSynchronize", (void **)&sync_stream, 12000, flags, 0) ||
        gp("cuDevicePrimaryCtxRetain", (void **)&retain, 12000, 0, 0)) {
        fprintf(stderr, "getproc failed\n");
        return 2;
    }
    void *c;
    retain(&c, 0);
    retain(&c, 0); // retained again: not a second context
    pthread_t t[2];
    for (int i = 0; i < 2; i++) pthread_create(&t[i], 0, work, 0);
    for (int i = 0; i < 2; i++) pthread_join(t[i], 0);
    // An enqueue never synchronised: not a segment.
    launch(0, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0);
    void (*read)(struct reading *) = (void (*)(struct reading *))dlsym(RTLD_DEFAULT, "pl_gpu_read");
    int (*ctx)(uint32_t, struct context *) = (int (*)(uint32_t, struct context *))dlsym(RTLD_DEFAULT, "pl_gpu_context");
    if (!read) { printf("not preloaded\n"); return 0; }
    struct reading r;
    read(&r);
    struct context k = {0};
    int have = ctx(0, &k);
    printf("segments=%llu longest_ms=%llu ever_ms=%llu contexts=%u hooked=%u ctx0=%d device=%d kind=%u\n",
           (unsigned long long)r.segments, (unsigned long long)(r.longest_ns / 1000000),
           (unsigned long long)(r.longest_ever_ns / 1000000), r.contexts, r.hooked, have, k.device, k.kind);
    read(&r);
    printf("again longest_ms=%llu\n", (unsigned long long)(r.longest_ns / 1000000));
    return 0;
}
