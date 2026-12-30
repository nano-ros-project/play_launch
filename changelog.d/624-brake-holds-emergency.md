- **Fixed:** `examples/rt_av_demo`'s brake controller sent its emergency
  command once and went silent, so 200 ms later the brake's own silence
  rule (`on_silence.after`) took it as a fault and `final-element-silent`
  fired: the level did not hold what it commands. The controller now
  commands the emergency on every tick of its watchdog while it holds, and
  `just fault-recovery` passes.
