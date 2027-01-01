- **Changed:** `single_level_locks` in `premises.json` now reads whether a
  holder blocked (failed) or was only preempted (held, charged as
  interference), and gains three parts the run judges: `no_cond_wait`,
  `transport` (Fast DDS shared memory mapped) and, recorded for
  `check --against`, `nesting`. The run's participants and graph changes
  are recorded as `run_parts`, and the premise is written window by
  window (`windows`). Parts that rest on a stated fact are `not_judged`,
  never `held`; `check --explain --against <run> --host <terms>` judges
  them against `terms.middleware_locks.nested` and the new
  `terms.middleware_threads.participants` and `.graph_changes` (#628).
