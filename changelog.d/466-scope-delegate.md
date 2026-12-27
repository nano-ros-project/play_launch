- **Fixed:** the command that lets play_launch create cgroups is now
  `systemd-run --user --scope -p Delegate=yes play_launch ...`, in the guide
  and in play_launch's own messages (#466). Without `Delegate=yes`, systemd 253
  and later (Ubuntu 24.04) stops the whole launch when one node reaches its
  `memory_max_mb`. If you start play_launch in a scope with memory limits, add
  it.
