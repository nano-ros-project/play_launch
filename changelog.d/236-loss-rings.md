- **Changed:** events lost from one process's ring no longer make unverified
  the verdicts drawn only from another endpoint's own events: a
  subscription's or a publisher's `min_rate` gap, `lossless` for a
  subscriber, and a subscriber's `max_outage`, `outages` and `availability`
  where it times no take (#236, P22). Verdicts drawn from several endpoints'
  events still count a loss in any ring.
