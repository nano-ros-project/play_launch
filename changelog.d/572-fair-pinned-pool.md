- **Changed:** play_launch's pinned multi-threaded container no longer moves a
  mutually exclusive group of several callbacks to a lower thread
  (`pl-excl-<n>`). Its executor dispatches by rclcpp#2702's rule, so no
  callback is starved, and every group stays in the pool. `check --explain`
  bounds such callbacks where it used to print NOT BOUNDED, and writes the
  pool as ros-contract's pool case (format 11), which the checker certifies;
  each bound stays "bounded, never proved". The rule is pinned by a model
  checked over small systems and a replay of the container's dispatch traces,
  which CI runs on Humble and Jazzy (#572). ros-contract v0.3.84.
