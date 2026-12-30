- **Fixed:** `examples/rt_av_demo`'s `just fault` failed before comparing
  anything, because since ros-contract K59 `check` prints no
  `fault-reaction-time` verdict until the platform file states the
  detector's monitor and clock facts. The recipe now reads `fdti-unverified`
  as "the derived side is not judged" (#583) and still checks the run
  against its oracle, the live observer, DDS and the mode transition.
  `just fault-recovery` skips its three comparisons with the derivation in
  the same case; its remaining failure is #621.
