- **Added:** the run time follows ros-contract v0.3.77's K26 definition of
  a reported fault: with `reported` and no `when`, every guard message is
  the fault; a fault inside the window of an earlier one is covered by it;
  a guard value the `when` cannot judge, or a hazard with no `ftti`, is
  unverified; a missing reaction's violation carries its breach instant.
  rlm's `k26-hazard-when-*` trace cases run through the engine
  (`TraceCheck::HazardWhen`), replacing the placeholder that skipped them.
- **Added:** `predicate-quoted-constant-name` (warning): a quoted
  `equals`/`not_equals` value that names a constant of the field's message
  type is the name's text since v0.3.77; unquote it to mean the constant
  (ros-contract #170).
