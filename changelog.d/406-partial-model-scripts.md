- **Changed:** a partial model (#406) in the scripts and `context`:
  `scripts/count_processes.py` refuses one (its expected count would be
  short), naming each missing package and where it was first asked for;
  `scripts/verify_graph.py` grades one with that warning, and `--json`
  carries `partial` and `unresolved_packages`. `context`'s note says a value
  that needed a missing package holds a placeholder path under
  `/play_launch-unresolved-package/<package>/`.
