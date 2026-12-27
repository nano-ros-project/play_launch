- **Added:** `composable_node_loading.intra_process_off`, a list of globs over composable FQNs. Each matched composable whose launch file turns on rclcpp's intra-process comms is loaded with them off, so its messages go through `rcl_publish`/`rcl_take`, where their stamps are read and a chain over them can be judged. It is off by default and never implied by a contract. It changes the system under test, and the run says so:
  - `play_launch.log` names each composable, and `run_info.json` records them under `intra_process_off`.
  - Health opens an info issue `intra_process_off` for each, and a warning `intra_process_still_on` where a node still takes messages intra-process because its own code turns the comms on.
  - `measure` notes that its figures for those composables are not their production figures.
  - `check --against` reports `against-transport-differs` for each of them.

  Under `isolated` the setting changes nothing (#375).
