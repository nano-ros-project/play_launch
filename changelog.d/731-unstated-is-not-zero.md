- **Fixed:** a hazard's reaction time no longer counts an unstated fact as 0
  (#731). A path on the reaction's route with no `max_latency`, a safe state
  with no settle time, or a service call the client may wait on forever was
  added as nothing, so `fault-reaction-time` could pass on a sum that left it
  out. Such a level is now not verified: `fault-reaction-time`,
  `degradation-level-time`, `level-within`, `supervised-fit` and an
  extension's check that reads `reaction_total` are a warning that names the
  missing fact, and the `--explain` table prints "not bounded". They stay
  errors where the stated terms alone pass the deadline. The model no longer
  carries a `route_ms` for such a level, so a run says that the level's
  commands are not judged (`safe-state-unjudged`) where it used a bound that
  was too short. The model now also lists a level whose detection or route is
  unknown, which a run used to judge the hazard without.
