- **Added:** `check --explain` says whether each queue on a certified route
  holds every message that can wait in it (#674). A certified route assumes
  that no message on it is lost, and nothing looked at the depth of a
  subscription's queue. `check` now counts the messages that can wait
  together, from every publisher, over the callback's certified bound, and
  compares them with the contract's `qos: { depth }`. Where no depth is
  stated it names one that would do. A stated depth that is too small is
  `warning[queue-depth]`. The count is play_launch's, not ros-contract's
  checker's, and the delivery of each message to the queue stays assumed.
