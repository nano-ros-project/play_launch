- **Added:** `check --explain --lean` certifies a hazard's reaction to a topic
  that stops, from the last message published to the safe state's command
  (ros-contract's format 20, #616). The line names each term of the sum, and
  the sum has to fit the `ftti` less the settle.
- **Fixed:** the certificate of an event chain that starts at a silence. A
  chain such as `rt_av_demo`'s `safety.stop`, whose first path runs only once
  the scans stop, was certified as if a scan travelled it (30.983 ms). No scan
  does: that number bounded nothing that happens. Such a chain now reads
  `starts at a silence: judged under hazard <h>`.
- **Fixed:** the brake of `examples/rt_av_demo` did not do what its contract
  said. The callback that took the detector's "lost" message only stored it,
  and the next 10 ms tick commanded the emergency stop, so the certificate was
  true of the contract and not of the node. The callback now commands it.
