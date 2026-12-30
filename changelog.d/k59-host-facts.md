- **Added:** `examples/rt_av_demo/.../bringup.system.host118.posix.yaml`,
  the demo's platform file with ros-contract K59's clock facts as measured
  on one development host (granularity from `clock_getres`, drift from
  chrony's tracking), and a `check_platform` variable for the fault
  recipes. With it `check` charges the hazard's detection again (the scan's
  lease, 100 ms plus the clock's error) and `just fault` compares the run
  with the derivation. The real-time laptop's facts are still unstated.
