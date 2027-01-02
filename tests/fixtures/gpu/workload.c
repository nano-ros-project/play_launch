// A stand-in for a node's CUDA work: after PL_WL_DELAY seconds, reaches the
// stub libcuda as the runtime does and runs 20 segments.
#define _GNU_SOURCE
#include <dlfcn.h>
#include <pthread.h>
#include <stdlib.h>
#include <unistd.h>
typedef int (*gp_t)(const char *, void **, int, unsigned long long, int *);
typedef int (*launch_t)(void *, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, void *, void **, void **);
typedef int (*sync_t)(void *);
typedef int (*retain_t)(void **, int);
static void *run(void *a) {
    const char *d = getenv("PL_WL_DELAY");
    sleep(d ? atoi(d) : 0);
    void *h = dlopen("libcuda.so.1", RTLD_NOW | RTLD_LOCAL);
    if (!h) return 0;
    gp_t gp = (gp_t)dlsym(h, "cuGetProcAddress_v2");
    launch_t l; sync_t s; retain_t r; void *c;
    gp("cuLaunchKernel", (void **)&l, 12000, 2, 0);
    gp("cuStreamSynchronize", (void **)&s, 12000, 2, 0);
    gp("cuDevicePrimaryCtxRetain", (void **)&r, 12000, 0, 0);
    r(&c, 0);
    for (int i = 0; i < 20; i++) { l(0,1,1,1,1,1,1,0,0,0,0); s(0); }
    return 0;
}
__attribute__((constructor)) static void start(void) {
    if (!getenv("PL_WL_ON")) return;
    pthread_t t; pthread_create(&t, 0, run, 0); pthread_detach(t);
}
