- **Fixed:** `check` and `resolve` read `realtime.executor` from `--config` (#402), and `launch`
  makes its plan for it. With `executor: stock` they calculated for play_launch's own executor,
  so a response time could be too short. `--container-mode stock` was the way to see the right
  ones.
