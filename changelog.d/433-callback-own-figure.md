- **Changed:** A real-time callback is judged against its own path's
  execution time (ros-contract v0.3.72's `execution.path_exec_ms`, which
  the resolver now writes), not its node's longest. A message callback is
  judged against the most of the paths it runs, which is what the
  response-time analysis charges it. A timer is judged against its timer
  path. `callbacks.json` names each callback's figure and where it comes
  from (`budget_from`), and says whether it is the one the analysis
  charges (`budget_exact`). Where a run cannot tell, Health says so: several
  timers with different figures, or a callback no path names on a node with
  several figures. `check --explain` calls the premise monitored for such a
  node only where every callback is judged exactly (#433).
