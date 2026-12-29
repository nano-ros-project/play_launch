- **Changed:** in `premises.json`, a loss now unverifies only the per-node
  and per-process parts that read the ring that lost:
  - a node's `callback_costs` and a process's `single_level_locks` parts
    turn unknown only when that process's own ring lost events, or when the
    loss cannot be given a ring;
  - a node in a container, whose ring is the container's, is touched by any
    loss.

  Premises that read several processes, and every premise as a whole,
  still turn unknown after any loss (#236, P22).
