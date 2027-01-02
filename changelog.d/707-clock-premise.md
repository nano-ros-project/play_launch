- **Changed:** `check --explain` lists one more assumed premise of every
  response time: that the host's clocks run at the rate of real time.
  Periods are in `CLOCK_MONOTONIC`, which NTP adjusts, and costs in CPU
  time, which it does not. `measure` says that its `clock.drift` leaves out
  chrony's slewing (#707). No figure changes.
