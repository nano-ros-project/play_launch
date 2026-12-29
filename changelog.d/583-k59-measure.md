- **Added:** `play_launch measure` prints ros-contract K59's detection facts
  for `measured.<target>`, under the same block as the timer alarm:
  - `monitor.credit_lag`: 0, by construction of play_launch's monitor,
    which credits a take at the take's own timestamp.
  - `monitor.check_latency`: measured, as the longest sweep delay plus the
    longest a silence was held behind a take whose publish was not yet read.
    Not printed when a sweep was late or cut short.
  - `clock.granularity`: measured, from `clock_getres(CLOCK_MONOTONIC)`.
  - `clock.drift`: measured only from a synchronised chrony's tracking
    against the reference it names. Otherwise `measure` asks for the
    oscillator's stated specification.

  These are play_launch's own monitor's facts, not a node watchdog's, and
  the output says so (#583).
- **Added:** `interception/clock.json` (granularity and chrony tracking) and
  `outage_hold_max_ms` in `interception/monitor.json`.
