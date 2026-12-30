- **Added:** a response time that waits for the middleware's locks can be
  proved, assuming the lock facts the host terms state (#620).
  `terms.middleware_locks` takes `nested`, `protocol: plain` and `locks:`, and
  `terms.middleware_threads` takes `threads:`, which list each lock, its
  takers and each thread. A plain lock is proved where every thread that takes
  it has one priority on one CPU, taken inside another or not, and is NOT
  BOUNDED elsewhere or where `nested` is absent. A lock under a stated
  priority ceiling with `nested: false` is proved; without it the bound is
  given and not proved, as before.
  `check --explain` prints what was assumed, and `check --against <run>`
  lowers a bound whose assumption the run did not show. In
  `examples/rt_av_demo`, `just check-certified` has a new arm, `one-level`.
