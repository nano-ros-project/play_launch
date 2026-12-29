- **Added:** `rt_engine::ftti`, the realized-FTTI arithmetic (terms, their
  totals, the dwelling levels a level waits for, and the terms with no
  bound), moved from nano-ros so both realizers total the same way. A total
  is a number only when every term is known or not applicable; otherwise it
  is the state of its terms, Unbounded over Unstated (#31).
