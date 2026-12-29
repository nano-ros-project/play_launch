- **Changed:** at run time, a hazard with `reported` among its classes and
  no `when` treats every guard message as the fault (ros-contract v0.3.77,
  K26: "any message where it states none"), each owing a reaction linked
  back to it within the `ftti`. The classes are ros-contract's
  `classes()`: at v0.3.77 an omitted `on:` includes `reported`, so a
  contract that omits `on:` and states no `when` gets reaction findings
  (`hazard-reaction`, `reaction-unverified`) on every guard message
  window. That breadth is not intended for the default; ros-contract fixes
  `classes()` in its next tag (an omitted `on:` includes `reported` only
  with a `when`), and play_launch follows with the pin. An explicit
  `on: reported` with no `when` keeps this meaning.
- **Added:** the rest of K26's reported fault: a fault inside the window of
  an earlier one is covered by it; a guard value the `when` cannot judge,
  or a hazard with no `ftti`, is unverified; a missing reaction's violation
  carries its breach instant. rlm's `k26-hazard-when-*` trace cases run
  through the engine (`TraceCheck::HazardWhen`), replacing the placeholder
  that skipped them.
- **Added:** `predicate-quoted-constant-name` (warning): a quoted
  `equals`/`not_equals` value that names a constant of the field's message
  type is the name's text since v0.3.77; unquote it to mean the constant
  (ros-contract #170).
