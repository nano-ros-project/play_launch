- **Changed:** `check` gives no response-time bound for a real-time node whose
  plan gives it several CPUs (`cpus: [2, 3]`) under fixed priority: it is NOT
  BOUNDED, with the reason named (#407). The bound assumed that Linux moves a
  waiting thread to a free CPU of its set at once. On a PREEMPT_RT 6.8.1 kernel
  it did not always, and a thread ended after its calculated time (2.13 ms
  against 1.85 ms). The time is still printed as `over ... ms`. Give each node
  one CPU (`core: 2`), or let `priority_assignment: response_time` place them;
  bounds for nodes on one CPU do not change.
