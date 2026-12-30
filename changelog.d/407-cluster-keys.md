- **Changed:** a cluster's format 12 case reads ros-contract v0.3.87's
  keys:
  - the dispatch lag from `measured.<target>.dispatch_lag`;
  - each `measured.<target>.interrupts` row's `cpus`: a row whose CPUs miss
    the cluster is not counted, and one with none stated is counted on every
    CPU;
  - each row's `response` as the source's response bound. Where none is
    stated, the handler's cost is used under the named premise that hard
    interrupts do not nest.

  `--explain` prints a measured Δ as a figure of a run, not a guarantee
  (#407).
