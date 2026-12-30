- **Fixed:** `examples/rt_av_demo`'s contract gave four paths a
  `max_latency` no schedule can meet: the lidar's 2 ms for 2 ms of work,
  and two watchdog ticks held to 2 ms and 5 ms though each shares its
  node's one executor thread with an 8 ms or 3 ms callback. They now leave
  room for that (5, 12, 10 and 10 ms), each one within its proved bound in
  `just check-certified`, and the hazard's reaction route grows from 22 to
  38 ms, still inside its 500 ms FTTI.
