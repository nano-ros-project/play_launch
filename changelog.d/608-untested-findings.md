- **Changed:** the run-time finding for the middleware's own message-lost
  status is `dds-message-lost-runtime`, no longer `drop-rate-runtime`. The
  old id named the contract key `drop`, which ros-contract removed in
  v0.3.48 (now `max_outage`, `availability` and `lossless`); this finding
  judges no contract key. A tool that reads `runtime_violations.jsonl` or
  `play_launch.log` for the old id needs the new one. No `deviations:`
  entry is affected: those apply to `check`'s findings only (#608).
