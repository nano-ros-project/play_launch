- **Added:** a container that runs its callbacks by rank, sharing its
  `SCHED_FIFO` priority with threads that each run one callback, is now
  certified: those threads are stated ranked ahead of its callbacks, since its
  executor yields to them before each look (pinned by play_launch_container's
  `Ranked.it_yields_to_its_equals_before_each_look`), and the bound names that
  premise. Beside a thread of several callbacks, or under `SCHED_RR`, it stays
  bounded, not proved (#234).
