- **Added:** `check --lean` writes each cluster under global fixed priority
  as ros-contract's format 12 (v0.3.83): the dispatch lag Δ and every
  interrupt source, with each thread claimed at the bound the checker's own
  test gives (`cluster::global_fp_lag_irq`). `--explain` prints whether the
  checker certified it, with Δ as a measured assumption and "affinity
  unstated, every source counted".
- No case is written, and the reason is printed, when:
  - Δ is unstated;
  - the kernel's isolated CPUs are unknown, or the cluster holds one;
  - real-time throttling is not shown off;
  - the cluster has a premise format 12 does not carry.

  Until ros-contract v0.3.87's `dispatch_lag` is read, every cluster says
  so. No reported bound changes (#407).
