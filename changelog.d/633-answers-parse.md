- **Changed:** `rta-check`'s answers are read by ros-contract's certificate
  crate (`Answer::parse`), one line at a time. A case the checker refused
  still sinks only itself (#609), and a certificate past the time limit is
  still "not checked" alone (#612). A certificate whose answer the crate
  cannot read (a word the checker never writes, or a key no answer has)
  is "not checked (unreadable answer: ...)" alone, with one error naming
  it, as a certificate past the time limit is; the others are judged as
  usual (#31).
