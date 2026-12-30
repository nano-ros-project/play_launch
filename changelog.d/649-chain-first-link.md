- **Fixed: a chain's certified total counts the link into its first task**
  (#649). An event chain counts from the publication of its input, and
  ros-contract's route from its first task's take of it. Where a node of the
  scope publishes that input, `check --explain --lean` left the link between
  the two out of the certified total, so a chain could read `certified` within
  a bound it did not meet, by up to that link's `max_transport`. The link is
  now off the bound the checker is given, in the total printed, and named among
  what the certificate assumes. `chain-response-time` always counted it.
  A chain's bound is also written rounded down to a whole nanosecond and a
  stated leg's rounded up; both went to the nearest.
