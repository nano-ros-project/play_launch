- **Changed:** after events are lost from a full ring, `rate-hierarchy-runtime`
  and `sub-rate-runtime` (a gap under `min_rate`), `lossless-runtime` and
  `max-jitter-runtime` are unverified only where the loss falls in the window
  their verdict rests on (the gap; the sample, from its publish; the two
  instances that set the spread), not for the rest of the run (#236, P22).
