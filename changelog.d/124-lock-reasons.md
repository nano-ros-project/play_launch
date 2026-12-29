- **Changed:** where the middleware's locks (plain, or their protocol
  unstated) withhold a CPU's bounds, `check --explain` names what would make
  them analysable (ros-contract #138: every taker a stated task on one level
  and one CPU, no suspending section, no process-shared mutex) and, for each
  real-time process on that CPU, what it lacks: its middleware's threads
  are load, not stated tasks (ros-contract #171); more than one priority or
  CPU; Fast DDS shared memory; Fast DDS's sleeping holders (#244); a DDS
  configuration file not read; an RMW nobody measured. No verdict changes
  (#124).
