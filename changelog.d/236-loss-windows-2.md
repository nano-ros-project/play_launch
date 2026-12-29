- **Changed:** after events are lost from a full ring, eight more rules are
  unverified only where the loss falls in the window their verdict rests on:
  a chain's `max_latency`, `max_response`, `max_transport`, a chain's outage,
  `on_timeout`, `fault_reaction.within`, a path's `max_latency` and
  `publish_age`. A type mismatch (`consistency-runtime`) and a creation over
  its count or after the first spin (`endpoint-count-runtime`) rest only on
  events that arrived, so no loss makes them unverified (#236, P22).
