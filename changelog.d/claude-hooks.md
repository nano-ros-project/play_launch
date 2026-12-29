- **Added:** Claude Code hooks for the CLAUDE.md rules a script can decide
  (`scripts/hooks/`, one file per rule, registered in
  `.claude/settings.json`). They refuse `colcon build`, the `timeout`
  command, SIGKILL to a single process, `play_launch` from `PATH`, writes to
  `/tmp`, files written with a heredoc, edits to `CHANGELOG.md` and new files
  in `docs/issues/`, naming what to do instead, and ask before
  `git submodule update`. They read their input with `jq`, or with `python3`
  where there is none; `just check` runs their tests.
