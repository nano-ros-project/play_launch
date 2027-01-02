- **Fixed:** `play_launch measure` printed a `clock.drift` that left out
  chrony's slewing, so it was too small whenever chrony corrects an offset
  (#707). The figure now includes the slew limit `chronyd` runs with: 83 ms in
  each second at chrony's default, 0.5 ms with `maxslewrate 500`. Where the
  limit is not known, no drift is printed. `measure` also prints
  `clock.cost_skew`, and how far the clock's rate moved in the run. A platform
  file with a drift measured before this needs a new one.
