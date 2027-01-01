// The time of one system call, for play_launch_bpf_helper's system-call
// programs (#628, docs/design/middleware-locks.md). Pinned to argv[1]'s CPU;
// for each line read on stdin, makes argv[2] getppid calls and prints the
// mean time of one, in ns. Build with `gcc -O2 -o syscall syscall.c`.
#define _GNU_SOURCE
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

int main(int argc, char **argv) {
  if (argc < 3) return 2;
  cpu_set_t set;
  CPU_ZERO(&set);
  CPU_SET(atoi(argv[1]), &set);
  if (sched_setaffinity(0, sizeof set, &set)) return 3;
  long n = atol(argv[2]);
  char line[64];
  while (fgets(line, sizeof line, stdin)) {
    struct timespec a, b;
    clock_gettime(CLOCK_MONOTONIC, &a);
    for (long i = 0; i < n; i++) syscall(SYS_getppid);
    clock_gettime(CLOCK_MONOTONIC, &b);
    double ns = (b.tv_sec - a.tv_sec) * 1e9 + (b.tv_nsec - a.tv_nsec);
    printf("%.2f\n", ns / n);
    fflush(stdout);
  }
  return 0;
}
