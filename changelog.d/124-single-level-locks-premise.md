- **Added:** `premises.json` records `single_level_locks` (#124 B): for
  each real-time process, whether the run kept ros-contract #138's
  monitored premise of a single-level plain lock, part by part (one level,
  one CPU, no lock in shared memory, no hold off the CPU, no `sched_yield`
  while holding, every wait on a holder of its level, no hold lost). Each
  part is held, failed or unknown. It is evidence only: no bound rests on it
  yet, `check --against` does not ask for it, and no condition is raised.
  The lock library wraps `sched_yield` to count yields while holding a
  middleware lock (about 2 ns a call, 7 ns while holding).
