- **Added:** at run time, a hazard's `when` on its guard is a `reported`
  fault: a guard message satisfying it is `hazard-detected`, once per run
  of such messages. Before, the interceptor read the field and nothing
  judged it. The reaction and FTTI of such a fault are not judged at run
  time yet, and the finding says so (#545). A `when` with `reported` left
  out of `on:` is noted at startup (#55).
