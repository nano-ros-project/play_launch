- **Added:** every bound `check --explain` reports leads with one word (nano-ros RFC-0154 D8a, #372):
  - **Certified**, assuming the measured or declared figures it rests on (the stated costs, and each term the host states, named with its `source`, measured, stated or ASSUMED). `Certified, guaranteed` appears only where there are none.
  - **Analysed**, with the reason; a refusal reads `REFUSED: ...`.
  - **Unbounded**.

  Chains read the same words. `check` always prints which checker judged the bounds, or that none did. `check --require certified [--for hazard:<name>|criticality:<level>]` fails on each selected bound that is not Certified (`bound-not-certified`), and on a plan no checker judged (`require-no-checker`). No number changes. A bound from a format 12 cluster carries no word yet (#648); `--require certified` fails closed on it.
