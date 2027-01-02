// Another preloaded library wrapping a function through dlsym(RTLD_NEXT):
// it must get the target's definition, never its own.
#define _GNU_SOURCE
#include <dlfcn.h>

static int depth;
int pl_target(void) {
    if (depth++ > 3) return -1; // found itself: stop the recursion
    int (*next)(void) = (int (*)(void))dlsym(RTLD_NEXT, "pl_target");
    int r = next ? 100 + next() : -2;
    depth--;
    return r;
}
