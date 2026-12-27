- **Fixed:** a callback's CPU time could be too low on a PREEMPT_RT kernel, by up
  to a tick for each stretch it ran, and so could the budget `measure` derives
  from it: the kernel can take time a thread ran off its CPU clock when a soft
  interrupt is preempted, for example while another thread sends a UDP message.
  A callback whose thread kept the CPU is now charged the time on the wall. For
  others the possible loss is counted: `callbacks.json` has the runs that may
  have been over their budget (`may_be_over`), the `callback_costs` premise is
  unknown where there are any, and `measure` prints the most a callback may have
  taken. The host's weaknesses name the boot option that stops the loss:
  `tsc=noirqtime` on x86, `irqtime=0` on arm64 (#471).
