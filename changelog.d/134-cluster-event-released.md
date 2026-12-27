- **Added:** `check` bounds a callback that a message releases on a cluster
  under global fixed priority, instead of leaving it unbounded (#134). It is
  released as often as its producer, later by the producer's own jitter, the
  spread of its response times and the message's way. The jitters and bounds
  are found together, round by round from none, never lowering a jitter
  (holistic analysis). The producer may be on the same cluster or pinned to
  one CPU. A callback released by several messages, messages round a cycle
  that do not settle, and a producer on another cluster are still named and
  unbounded.
