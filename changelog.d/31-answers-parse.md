- **Changed:** `rta-check`'s answers are read by ros-contract's certificate
  crate (`Answer::parse`), one line at a time. A case the checker refused
  still sinks only itself (#609), and a certificate past the time limit is
  still "not checked" alone (#612). An answer line the crate cannot read, a
  word the checker never writes or a key no answer has, now fails the run
  as a line that was not JSON did, instead of being read as best it could
  (#31).
