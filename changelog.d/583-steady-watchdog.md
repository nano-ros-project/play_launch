- **Fixed:** the two watchdogs of `examples/rt_av_demo` time their window on
  the steady clock. They used the system clock, so a step of it raised the
  alarm while messages arrived, or held it back while they did not. New
  recipe `just clock-step` steps the nodes' clock both ways. The platform
  file for host118 also states the watchdogs' credit lag (#583).
