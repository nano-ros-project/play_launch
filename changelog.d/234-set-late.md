- **Added:** a timer its executor can set late (`sleep_setup` above 0) is
  now certified where the lateness stays below its period: its CPU's case
  states the section and the jitter it has besides (ros-contract v0.3.89,
  `set_late`), and ros-contract's checker computes the lateness again. A
  timer late by its period or more, which can skip a tick, keeps its CPU
  bounded, not proved, naming that (#234).
