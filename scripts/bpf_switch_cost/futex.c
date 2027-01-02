// The time of one futex wake that takes a sleeping waiter off its queue, for
// play_launch_bpf_helper's futex-waker program (#684). Two threads pinned to
// argv[1]'s CPU hand a turn back and forth through two private futexes; for
// each line read on stdin, they make argv[2] hand-offs and it prints the mean
// time of one (a FUTEX_WAKE that unqueues the other thread, its switch, and
// the futex waits around it), in ns. Build with
// `gcc -O2 -pthread -o futex futex.c`.
#define _GNU_SOURCE
#include <linux/futex.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

static _Atomic unsigned turn;  /* whose turn: 0 main, 1 the other */
static long n;
static int cpu;

static void pin(void) {
  cpu_set_t set;
  CPU_ZERO(&set);
  CPU_SET(cpu, &set);
  sched_setaffinity(0, sizeof set, &set);
}

static void wait_for(unsigned me) {
  unsigned t;
  while ((t = atomic_load(&turn)) != me)
    syscall(SYS_futex, &turn, FUTEX_WAIT_PRIVATE, t, NULL);
}

static void give(unsigned to) {
  atomic_store(&turn, to);
  syscall(SYS_futex, &turn, FUTEX_WAKE_PRIVATE, 1);
}

static void *other(void *arg) {
  (void)arg;
  pin();
  for (;;) {
    wait_for(1);
    give(0);
  }
  return NULL;
}

int main(int argc, char **argv) {
  if (argc < 3) return 2;
  cpu = atoi(argv[1]);
  n = atol(argv[2]);
  pin();
  pthread_t t;
  pthread_create(&t, NULL, other, NULL);
  char line[64];
  while (fgets(line, sizeof line, stdin)) {
    struct timespec a, b;
    clock_gettime(CLOCK_MONOTONIC, &a);
    for (long i = 0; i < n; i++) {
      give(1);
      wait_for(0);
    }
    clock_gettime(CLOCK_MONOTONIC, &b);
    double ns = (b.tv_sec - a.tv_sec) * 1e9 + (b.tv_nsec - a.tv_nsec);
    printf("%.2f\n", ns / (2.0 * n));
    fflush(stdout);
  }
  return 0;
}
