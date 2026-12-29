- **Changed:** a hazard's FDTI charges what each detector's monitor adds
  (ros-contract v0.3.79, register K59). This is `consequence::detection_charge`:
  - a silence timed by `max_outage` is `max_outage + κ + λ + ε`;
  - a QoS deadline or lease is its time `+ ε`;
  - `late` is its `max_latency`.

  κ and λ are the target's `measured.<target>.monitor: { credit_lag,
  check_latency }`, and ε comes from its `measured.<target>.clock: { drift,
  granularity }`. λ is 0 for a timer path that polls its input.
- **Added:** where those facts are unstated, `fdti-unverified` (warning)
  names what is missing. The hazard's fault-reaction time is then not judged,
  not charged as 0. Fixtures that state no monitor or clock facts move from a
  verdict to `fdti-unverified`.
- **Changed:** `rt_engine::ftti::Detection` gains `credit_lag` (κ) and
  `clock` (ε_clk) beside `check` (λ). Its silence part, `κ + W + λ + ε_clk`
  (`Detection::charge`), is `detection_charge`'s sum, and a test pins the two
  together.
