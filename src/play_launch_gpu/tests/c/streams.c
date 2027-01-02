// Segments are kept per stream, through the runtime's path
// (cuGetProcAddress_v2, flags 1: legacy). Each scenario prints the segments
// counted and the longest since the previous line, in milliseconds.
#define _GNU_SOURCE
#include <dlfcn.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <time.h>

typedef int CUresult;
typedef CUresult (*getproc_t)(const char *, void **, int, unsigned long long, int *);
typedef CUresult (*launch_t)(void *, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, void *,
                             void **, void **);
typedef CUresult (*one_t)(void *);
typedef CUresult (*two_t)(void *, void *);

struct reading { uint64_t segments, longest_ns, longest_tid, longest_ever_ns; uint32_t contexts, hooked; uint64_t unmeasured; };

static launch_t launch;
static one_t sync_stream, query, event_sync, event_query, destroy;
static two_t record;
static void (*read_)(struct reading *);
static void *const S1 = (void *)0x1000, *const S2 = (void *)0x2000, *const E1 = (void *)0x3000;

static void idle(int ms) { struct timespec t = {0, ms * 1000000L}; nanosleep(&t, 0); }
static void enq(void *s) { launch(0, 1, 1, 1, 1, 1, 1, 0, s, 0, 0); }
static void show(const char *what) {
    static uint64_t before;
    struct reading r;
    read_(&r);
    printf("%s segments=%llu longest_ms=%llu\n", what, (unsigned long long)(r.segments - before),
           (unsigned long long)(r.longest_ns / 1000000));
    before = r.segments;
}
static void *sync_s1(void *arg) { sync_stream(S1); return 0; }

int main(void) {
    void *h = dlopen("libcuda.so.1", RTLD_NOW | RTLD_LOCAL);
    getproc_t gp = (getproc_t)dlsym(h, "cuGetProcAddress_v2");
    read_ = (void (*)(struct reading *))dlsym(RTLD_DEFAULT, "pl_gpu_read");
    if (!read_) { printf("not preloaded\n"); return 0; }
    gp("cuLaunchKernel", (void **)&launch, 12000, 1, 0);
    gp("cuStreamSynchronize", (void **)&sync_stream, 12000, 1, 0);
    gp("cuStreamQuery", (void **)&query, 12000, 1, 0);
    gp("cuEventRecord", (void **)&record, 12000, 1, 0);
    gp("cuEventSynchronize", (void **)&event_sync, 12000, 1, 0);
    gp("cuEventQuery", (void **)&event_query, 12000, 1, 0);
    gp("cuStreamDestroy", (void **)&destroy, 12000, 1, 0);
    show("start");
    // Enqueued here, waited for on another thread: one segment, and the
    // stream is closed, so idle time is not charged to the next one.
    enq(S1);
    pthread_t t;
    pthread_create(&t, 0, sync_s1, 0);
    pthread_join(t, 0);
    show("cross_thread");
    idle(50);
    enq(S1);
    sync_stream(S1);
    show("after_idle");
    // Completion seen by polling.
    enq(S2);
    idle(5);
    query(S2);
    show("query");
    // An event recorded on a stream, waited for and polled.
    enq(S1);
    record(E1, S1);
    event_sync(E1);
    enq(S1);
    record(E1, S1);
    event_query(E1);
    show("event");
    // A sync of another stream ends nothing; a destroyed stream drops its
    // segment, so a later stream with its handle starts anew.
    enq(S2);
    sync_stream(S1);
    show("other_stream");
    destroy(S2);
    idle(50);
    enq(S2);
    sync_stream(S2);
    show("destroyed");
    // More streams than the table has slots, each destroyed in turn: a
    // destroyed stream's slot is freed, so none goes unmeasured.
    for (uintptr_t i = 0; i < 1000; i++) {
        void *h = (void *)(0x100000 + i * 0x100);
        enq(h);
        sync_stream(h);
        destroy(h);
    }
    struct reading r;
    read_(&r);
    printf("many unmeasured=%llu\n", (unsigned long long)r.unmeasured);
    show("many_segments");
    return 0;
}
