- **Fixed:** a callback's CPU time could be too low, by up to a kernel tick, on a
  PREEMPT_RT kernel, and so could the budget `measure` derives from it: the
  kernel can book the time of a thread that preempted `ktimers` as interrupt
  time, and takes it off the clock of the thread that runs next. A callback
  whose thread kept the CPU is now charged the time on the wall when that is
  more. For one whose thread left the CPU nothing can tell, so `measure` says
  how many there were, and `callbacks.json` counts those that may have been over
  their budget (`may_be_over`) (#471).
