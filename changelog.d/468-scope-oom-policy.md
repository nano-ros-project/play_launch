- **Added:** play_launch warns at the start where a `memory_max_mb` is
  configured and systemd would stop the whole launch at the first process
  killed for lack of memory (#468). It names the scope or service, and the
  command that avoids it (`systemd-run --user --scope -p Delegate=yes`).
