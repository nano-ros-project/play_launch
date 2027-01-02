- **Fixed:** `check --explain` and the guarantees page said that reducing a
  multi-threaded executor to one serialised core is not proved. ros-contract
  has proved it (`pool_serialised_sound`), for an executor that is
  work-conserving. That is pinned by tests for play_launch's pinned
  container and assumed of rclcpp's `MultiThreadedExecutor` where it cannot
  starve a callback, so both stay bounded and no verdict changes (#35).
