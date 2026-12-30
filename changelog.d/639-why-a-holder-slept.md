- **Added:** `locks.json` says what a middleware lock's holder slept for
  when it blocked inside its section (#636). The CPU watch classifies each
  uninterruptible sleep of a planned real-time thread as direct reclaim,
  a wait on its process's `mmap_lock`, or another uninterruptible sleep,
  and play_launch matches the blocked holds against those records
  (`blocked_holds`, and `blocked_by` per lock). A hold with nothing
  recorded in a window the watch fully covered is an interruptible sleep;
  any doubt reads `unknown`. No kernel address leaves the helper.
