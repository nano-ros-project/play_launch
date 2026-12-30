- **Added:** the lock census (`interception.locks`) reports, per process,
  the middleware locks taken while the thread already held another one,
  the condition waits made inside a held section, and whether each hold
  off the CPU was blocked or preempted (`locks.json` `sections`). A thread
  its creator leaves unnamed is now named after the function that created
  it, so Fast DDS's event and receive threads show as `ResourceEven`,
  `UDPChannelRe-2` and so on in `threads.json`; `locks.json`
  `threads_started` gives each one's full creating site (#628).
