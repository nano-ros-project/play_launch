- **Fixed:** `check --against` credited a restart from the node's first
  startup only, so a respawn that started slower in the same run was not
  counted, and a restart near the FTTI could be credited when it does not
  fit. The run now times each respawn (`startup_timeline.json`, a row's
  `respawns`), and the credit takes the slowest startup the run saw and says
  how many it saw. A run file without `respawns` credits as before (#55).
