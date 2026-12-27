- **Changed:** A real-time callback is judged against its own figure from
  ros-contract v0.3.72's `execution.path_exec_ms` (which the resolver now
  writes), not its node's longest. A message callback is judged against
  the most of the paths it runs, a timer against the most of the node's
  timer paths. `callbacks.json` names each callback's figure and its
  source (`budget_from`), and says whether it is the one the response-time
  analysis charges (`budget_exact`). Where it is not, Health says a smaller
  overrun goes unseen: timer paths or subscriptions to one topic with
  different figures, a timer path with no figure, a callback no path names
  on a node with a path, a composable's callback known only by its
  container, and a reservation. `check --explain` calls the premise
  monitored for a node with several figures only where every callback is
  judged exactly (#433).
