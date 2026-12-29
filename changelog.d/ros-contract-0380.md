- **Changed:** ros-contract is pinned at v0.3.80. A hazard that omits `on:`
  now claims `reported` only when it states a `when`
  (`FaultKind::defaults`). A fault-reaction interval that counted `reported`
  on a plain data topic no longer does.
- **Added:** leaving a degradation level (K57, #55 E2).
  - `modes.<m'>.recovery: { within }` and `modes.<m>.latched` reach the
    model.
  - The `recovery-unstated` warning names each level with neither.
  - At run time, `recovery-late` judges the move up with ros-contract's
    `recovery_verdict`. It is `recovery-unverified` where no `mode` event is
    observed or no `within` is stated.
  - The k57 traces join the conformance test. The k58 arrival-curve cases
    are listed as not realized until #168.
