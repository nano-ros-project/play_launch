- **Added:** `examples/rt_av_demo` runs its safety chain as composables with
  `composed:=true`, under play_launch's ranked executor, and `just
  check-certified` shows what ros-contract's checker certifies of it on the
  PREEMPT_RT laptop of the real-time study: nothing with the middleware's
  locks as measured; every callback once those locks are settled. The
  default processes, and every other recipe, are unchanged.
