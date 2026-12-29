- **Changed:** `arrival-curve-runtime` judges each sample's arrival at the
  subscriber, the reception time its take reports
  (`rmw_message_info_t.received_timestamp`), not the take. A subscriber
  draining its queue in a burst is no longer a breach (#168, ros-contract
  K58).
- **Added:** the target's `discovery.allowance` applies to the curve. It is
  judged from creation + the allowance when the startup backlog was taken
  by then, and otherwise from creation, with the breach decided at the
  allowance's end. Where the middleware reports no reception, only the
  taken publishes are judged, against the curve loosened by the link's
  `max_transport`; the subscription is otherwise `arrival-curve-unverified`.
- **Added:** response-time analysis whose release rests on an arrival curve
  names the allowance as a premise (steady-state bounds).
- **Changed:** `InterceptionEvent` is 64 bytes (new `recv_ns`). A child
  whose interception library was built for another size refuses the ring
  with an error on its stderr, never writing at the wrong stride.
