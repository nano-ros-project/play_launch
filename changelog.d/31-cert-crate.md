- **Changed:** every `rta-check` line is now written by ros-contract's
  certificate crate, `ros-launch-manifest-cert`, pinned at v0.3.91. Its
  strict writer refuses a key that the case's format does not define, and a
  required key that is left out. So no line reaches the checker that its
  decoder would refuse. A case the crate refuses is a mapping bug: the
  plan's bounds are then reported as not checked, naming the case. The
  checker in v0.3.91 also answers systems in polynomial time, with the same
  answers (#31).
