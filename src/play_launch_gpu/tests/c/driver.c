// A program linked against libcuda, calling the exported names.
#define _GNU_SOURCE
#include <dlfcn.h>
#include <stdint.h>
#include <stdio.h>

typedef int CUresult;
CUresult cuLaunchKernel(void *, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, void *, void **,
                        void **);
CUresult cuCtxSynchronize(void);
CUresult cuCtxCreate_v2(void **, unsigned, int);

struct reading { uint64_t segments, longest_ns, longest_tid, longest_ever_ns; uint32_t contexts, hooked; uint64_t unmeasured; };
struct context { uint64_t mono_ns, tid; int32_t device; uint32_t kind; };

int main(void) {
    void *c;
    cuCtxCreate_v2(&c, 0, 1);
    for (int i = 0; i < 2; i++) {
        cuLaunchKernel(0, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0);
        cuCtxSynchronize();
    }
    // A synchronisation with nothing enqueued: not a segment.
    cuCtxSynchronize();
    void (*read)(struct reading *) = (void (*)(struct reading *))dlsym(RTLD_DEFAULT, "pl_gpu_read");
    int (*ctx)(uint32_t, struct context *) = (int (*)(uint32_t, struct context *))dlsym(RTLD_DEFAULT, "pl_gpu_context");
    if (!read) { printf("not preloaded\n"); return 0; }
    struct reading r;
    read(&r);
    struct context k = {0};
    int have = ctx(0, &k);
    printf("segments=%llu contexts=%u hooked=%u ctx0=%d device=%d kind=%u\n", (unsigned long long)r.segments,
           r.contexts, r.hooked, have, k.device, k.kind);
    return 0;
}
