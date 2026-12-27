- **Changed:** A `SCHED_DEADLINE` node in a reservation partition of several
  CPUs (`reservation_partition: { cpus: 2 }`) gets no response-time bound
  either: NOT BOUNDED, with the reason named (#407). Its bound, and that of
  the wait for its receiving thread, took the kernel to move a waiting
  thread to a free CPU at once, which failed for fixed priority on a
  PREEMPT_RT kernel; `SCHED_DEADLINE` migrates the same way and has not
  been measured. A partition of one CPU is bounded as before.
