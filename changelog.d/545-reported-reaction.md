- **Added:** at run time, the reaction to a `reported` fault (a guard
  message satisfying the hazard's `when`) is judged against the FTTI. The
  reaction is the first sink message carrying the reported message's
  `header.stamp`; faults that recur while one is owed share it
  (contract-semantics 4.3). No reaction is an error only when the sink
  published nothing after the fault, or only answers to older guard
  messages; a reaction that a node on the way stamps fresh is
  `reaction-unverified`, logged once, never a violation. The end of a run of
  satisfying messages is `hazard-recovered` (#545).
