- **Fixed:** a composable of a single-threaded `component_container` whose
  contract states `concurrency:` was analysed as running on a pool of threads,
  so every path of it was NOT BOUNDED for want of the pool's hand-off term.
  Its paths run serialised there, and are now analysed so; `check` reports
  `concurrency-exceeds-executor` (info), saying the claim exceeds what the
  executor gives (#601).
