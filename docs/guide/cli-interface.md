# play_launch CLI Interface Specification

## Overview

`play_launch` provides a unified command-line interface that mimics ROS 2 standard commands while enabling launch inspection, recording, and replay capabilities. The tool automatically dumps (parses) the launch execution into a SystemModel and then replays it using the optimized Rust runtime.

## Command Syntax

### Launch Files

```bash
# Launch from a ROS package
play_launch launch <package_name> <launch_file> [key:=value...] [options...]

# Launch from a file path
play_launch launch <launch_file_path> [key:=value...] [options...]
```

Flags may be placed before or after the `KEY:=VALUE` launch arguments — clap
parses flags in any position (47.A1). Use `--` to force any remaining token
to be treated as a positional launch argument instead.

**Examples:**
```bash
# Launch Autoware planning simulator
play_launch launch autoware_launch planning_simulator.launch.xml \
    map_path:=$HOME/autoware_map/sample-map-planning

# Launch from absolute path
play_launch launch /path/to/my_launch.py use_sim_time:=true

# Launch with a custom monitoring interval (monitoring is on by default;
# see --disable-monitoring to turn it off). The flag works just as well
# after the launch arguments as before them.
play_launch launch demo_nodes_cpp topics/talker_listener.launch.py \
    --monitor-interval-ms 500
```

### Running Nodes

```bash
# Run a single node from a package
play_launch run <package_name> <executable> [args...] [options...]
```

**Examples:**
```bash
# Run a talker node
play_launch run demo_nodes_cpp talker

# Run with arguments
play_launch run demo_nodes_cpp talker --ros-args -p topic:=chatter
```

### Dump Only (No Replay)

```bash
# `dump`'s own flags (--output/-o, --debug) may be given anywhere on the
# command line — before `launch`, or after, or interleaved with the
# KEY:=VALUE launch arguments (47.A1: they're declared `global`, so clap
# recognizes them at any position in the nested subcommand).
play_launch dump [dump_options...] launch <package_name> <launch_file> [key:=value...] [dump_options...]
play_launch dump [dump_options...] launch <launch_file_path> [key:=value...] [dump_options...]
```

**Dump-Specific Options:**
- `--output <file>` or `-o <file>`: Output file (default: `system_model.yaml`)
- `--debug`: Enable debug output during dump

`dump` always emits the SystemModel — the one dump artifact (Phase 47.B2
removed `--format`/`DumpFormat` and `dump run`; `record.json` is no longer
produced anywhere). `dump run` had no SystemModel form (a single executable
has no launch scope tree to build one from) — use `play_launch run` for the
single-node dump+replay-in-one case instead.

**Examples:**
```bash
# Dump to a custom SystemModel file — flags before the KEY:=VALUE launch arguments
play_launch dump --output autoware.yaml launch autoware_launch planning_simulator.launch.xml \
    map_path:=$HOME/autoware_map/sample-map-planning

# Equivalently, flags after the launch arguments — both orders work
play_launch dump launch autoware_launch planning_simulator.launch.xml \
    vehicle_model:=sample_vehicle sensor_model:=sample_sensor_kit \
    map_path:=$HOME/autoware_map/sample-map-planning \
    --output autoware.yaml

# Dump with debug output
play_launch dump --debug launch demo_nodes_cpp topics/talker_listener.launch.py
```

### Up Only

```bash
# Bring a system up from a SystemModel — the sole spawn source (Phase 47.B3
# hard-cut the legacy record.json/--input-file path). Positional or --model,
# not both. Renamed from `replay` in 0.9.0 (it replayed nothing).
play_launch up <system_model.yaml> [options...]
play_launch up --model <system_model.yaml> [options...]
```

**Examples:**
```bash
# Up with monitoring config (monitoring is enabled by default; see --disable-monitoring)
play_launch up --model autoware.yaml --config myconfig.yaml --monitor-interval-ms 500

# Up with a custom model + log dir
play_launch up --model autoware.yaml --log-dir logs/autoware_run1
```

## Common Options

These options apply to `launch`, `run`, and `up` subcommands:

### Output Configuration
- `--log-dir <path>`: Log directory for execution outputs (default: `play_log`)

**`up` only** — `launch` and `run` build their model from a launch file and
take no model argument:
- `<system_model.yaml>` (positional) or `--model <path>`: SystemModel to
  spawn from — required (`up` errors clearly if neither is given);
  spawns from `structure.nodes`, no companion record file. Giving both is
  an error.

### Monitoring & Performance
- `--config <path>` or `-c <path>`: Runtime configuration YAML file
- Monitoring, diagnostics, and the web UI are all **on by default** — there
  is no `--enable-monitoring` flag. Turn features off individually
  (`--disable-monitoring`, `--disable-diagnostics`, `--disable-web-ui`,
  `--disable-all`), or flip to an allow-list with `--enable <FEATURE>`
  (repeatable; values: `monitoring`, `diagnostics`, `web-ui` — when `--enable`
  is used at all, only the listed features are on).
- `--monitor-interval-ms <ms>`: Sampling interval in milliseconds

### Composable Node Loading
These are **not CLI flags** — they're fields of the `composable_node_loading`
section in the `--config`/`-c` YAML file (`ComposableNodeLoadingSettings` in
`src/play_launch/src/cli/config.rs`):
- `delay_load_node_millis` (default: 2000): Delay before loading composable nodes
- `load_node_timeout_millis` (default: 30000): Timeout for loading each composable node
- `load_node_attempts` (default: 3): Max retry attempts for loading
- `max_concurrent_load_node_spawn` (default: 10): Concurrent loading limit

The following two ARE CLI flags (shared with the config file's semantics):
- `--standalone-composable-nodes`: Run composable nodes in standalone mode
- `--load-orphan-composable-nodes`: Load composable nodes without matching containers

### Container Readiness
Also **not CLI flags** — fields of the `container_readiness` section in the
`--config` YAML (`ContainerReadinessSettings`), enabled by default:
- `wait_for_service_ready` (default: true): Wait for container services via ROS service discovery
- `service_ready_timeout_secs` (default: 120, 0=unlimited): Max wait time for container services
- `service_poll_interval_ms` (default: 500): Polling interval for service discovery

### Health
The `health` section of the `--config` YAML (`HealthSettings`):
- `known_nodes` (default: empty): glob patterns over node FQNs (`*` also
  matches `/`) for nodes a launched process creates itself that the run
  cannot otherwise attribute without `--interception on`, such as Nav2's
  `'*/global_costmap/global_costmap'` or `'/vehicle/*_controller'`. A match
  excuses the Health page's `foreign_node` only; `duplicate_node` still
  reports a second launch. On Fast DDS and Cyclone DDS a node in the same
  process as one of the run's needs no entry: the Health page groups nodes
  by DDS participant.
- `ignore` (default: empty): conditions not to report, each
  `{kind: <condition kind>, subject: <glob>}`. `subject` is a glob over the
  condition's subject as the Health page shows it (`*` also matches `/`);
  without it every subject of the kind is hidden. For a finding the
  deployment has judged and accepts:

  ```yaml
  health:
    ignore:
      - kind: qos_incompatible
        subject: '/sensing/lidar/*'
      - kind: param_ignored
  ```

  A kind the Health page does not report is refused at load, so a typo
  hides nothing silently. Each hidden condition is logged once in
  play_launch.log ("not reporting ... as health.ignore asks").

A top-level key that is no setting is named in a warning when the file is
loaded, and ignored.

See `tests/fixtures/autoware/autoware_config.yaml` for a full config YAML example.

## Workflow Explanation

### Automatic Parse-Resolve-Replay (`launch` and `run`)

When you use `play_launch launch` (Phase 47.B4 — fully in-memory, no
record.json anywhere):

1. **Parse phase**: parses the launch file into an in-memory `LaunchDump`
   (nodes, composable nodes, containers, parameters, remappings). The Rust
   parser path never touches disk; the Python parser path round-trips
   through a private OS-temp scratch file that's deleted before this step
   returns — neither is a `record.json` left for you to keep or hand-edit.

2. **Resolve phase**: builds the SystemModel from that in-memory dump +
   contract manifests + scheduling platform file (the same pipeline as
   `play_launch resolve`, called in-process)
   - Contract **errors refuse the launch** — the model is checked by
     construction; warnings embed in the model

3. **Replay phase**: executes the launch **from the SystemModel**, calling
   the same replay engine `play_launch up` uses, directly (no second
   CLI invocation)
   - Spawns nodes and containers from `structure.nodes`; loads composable
     nodes via RCL services
   - The rule engine, blocking allowlist, and lifecycle wiring read the
     model's contracts; the scheduling plan reads the model's execution
     layer (no re-derivation at spawn time)
   - Monitors resources if enabled; saves all outputs to the log directory

`play_launch run` (single node) skips the resolve phase — it has no
contracts to check.

### The three-verb split

| Verb | Role |
|---|---|
| `check` | diagnostic front-end — full source excerpts, `--explain`, rule filters |
| `resolve` / `dump` | the build step — both emit the same checked `system_model.yaml` (the one user-facing artifact) |
| `up <model>` / `up --model <model>` | the runtime (renamed from `replay` in 0.9.0) — spawns and applies contracts/scheduling from the model; it's the ONLY spawn source (Phase 47.B3 removed the record.json fallback) |

### Manual Workflow

For more control, you can separate the dump and replay steps:

`dump`'s own flags (`--output`) may be given before or after its `launch`
subcommand; `resolve` takes the launch file directly and has no subcommand,
so its flags (`-o`, `--sched`, `--contracts`, ...) go before or after the
`KEY:=VALUE` launch arguments. Either way clap parses flags in any position
(47.A1), so putting them first, as below, is just a style choice:

```bash
# Step 1: Dump the SystemModel
play_launch dump --output autoware.yaml launch autoware_launch planning_simulator.launch.xml \
    map_path:=$HOME/autoware_map/sample-map-planning

# Step 2: Bring the system up from the model (monitoring is on by default;
# container readiness settings like wait_for_service_ready live in --config,
# not CLI flags)
play_launch up \
    --model autoware.yaml \
    --log-dir logs/run1
```

Equivalently, `play_launch resolve` builds the same model straight
from the launch file (skipping a separate dump step) and can add a
scheduling platform file:

```bash
play_launch resolve -o autoware.yaml --sched system.posix.yaml \
    autoware_launch planning_simulator.launch.xml \
    map_path:=$HOME/autoware_map/sample-map-planning
play_launch up --model autoware.yaml
```

### The wiring a run created (`--observed`)

A launch file's remaps rename topics, services and actions without saying
which a name is or who publishes or calls it, so the model wires only what a
contract states. `--observed <run-dir>` (on `resolve`, `dump` and `check`)
adds what a recorded run created, from its `interception/endpoints.tsv`:

```sh
play_launch launch --interception on autoware_launch planning_simulator.launch.xml
play_launch resolve --observed play_log/latest -o autoware.yaml \
    autoware_launch planning_simulator.launch.xml
```

- Each topic, service and action it adds carries the type the run recorded
  and `provenance: observed` in the model.
- A name a contract declares takes nothing from the run. An endpoint the
  run shows on it that the contract does not state is reported
  (`observed-beyond-contract`).
- A name whose endpoints recorded no type, or different types, is reported
  (`observed-untyped`) and not wired.
- Endpoints of a process the launch tree does not start, `/rosout`,
  `/parameter_events` and the parameter services are left out. `/tf`,
  `/tf_static` and `/clock` are data and are kept.
- `graph-unknown` counts the remapped names that neither a contract nor the
  run describes.

### Every missing package in one run (`--missing-packages collect`)

By default `resolve` and `dump` stop at the first package the launch tree
locates and that is not installed (`Package 'planning_launch' not found`).
`--missing-packages collect` records every one instead, with where it is
referenced, and keeps going:

```bash
play_launch resolve --missing-packages collect -o autoware.yaml \
    autoware_launch planning_simulator.launch.xml
```

- Package lookups covered: `$(find-pkg-share x)`, `$(find-pkg-prefix x)`,
  `$(exec-in-pkg e x)`, and in a `.launch.py` `FindPackageShare('x')`,
  `FindPackagePrefix`/`FindPackage`, `ExecutableInPackage`,
  `get_package_share_directory('x')` and `get_package_prefix('x')`.
- Conditions and launch arguments are evaluated as usual: a lookup inside an
  `if=` that is false is never made and never reported.
- An include whose path needs a missing package is skipped (`skipped:
  include`); a value that needs one (a parameter file path, an argument)
  holds a placeholder under `/play_launch-unresolved-package/`, never a
  guessed path (`skipped: value`).
- A node whose own `pkg` is not installed is not a lookup and is not
  reported; the model lists it with its `pkg` as always.
- A `$(command …)` (or a `.launch.py` `Command`) that fails because a
  package it looks up is not installed, as xacro does on a `$(find x)` in a
  URDF (`PackageNotFoundError: "package 'x' not found"` on its stderr), is
  recorded too: `x` is a `skipped: value` reference on the element that ran
  the command, and the substitution's value is the placeholder
  `/play_launch-unresolved-package/x`. Where xacro says it looked the
  package up (`when instantiating macro: …`, `in file: …`, `included
  from: …`) goes to `meta.diagnostics` as `missing-package: x not found by a
  command substitution at <file>:<line> (…)`. xacro stops at its first
  missing package, so a URDF that needs several reports one per run. A
  command that fails for any other reason fails the resolve as it does
  without the flag.

When anything is missing, the tree is partial, and the model says so:

- The model is still written to the output path (`-o`, or stdout with
  `-o -`), as a **partial model**: `meta.partial: true` and
  `meta.unresolved_packages`, at schema version 8. It holds what was
  evaluated; what the missing packages would have added is not in it.
  Writing it replaces a model an earlier run left at that path, so nothing
  there describes another tree; no other file is touched.
- A summary goes to stderr, and the exit status is 1.
- If what was evaluated does not build into a model (a contract error in
  it, say), the partial model carries only its `meta`, with the error in
  `meta.diagnostics`: the missing packages are never lost to it.
- `up`, `export --model`, `measure` and `contract capture` refuse a partial
  model, naming each missing package and where it was asked for.
  `context` reads it, and notes on stderr that it is partial and that a
  value under `/play_launch-unresolved-package/` is a placeholder.
  `scripts/count_processes.py` refuses it; `scripts/verify_graph.py` grades
  it with a warning naming the missing packages.
- A reader that predates schema 8 refuses a partial model by its version.

When nothing is missing, the model is written exactly as without the flag,
byte for byte (schema version 7, no new keys).

```yaml
meta:
  version: 8
  # inputs, resolver, ... as in any model
  partial: true
  unresolved_packages:
  - package: planning_launch
    referenced_by:
    - origin:                        # SourceOrigin
        file: launch/bringup.launch.xml
        line: 4
      scope: bringup/bringup.launch.xml   # model scope key
      skipped: include                    # or: value
structure:
  # the nodes and scopes that were evaluated
```

`origin.line` is known for XML only. The flag needs the Rust parser:
`--parser python` runs stock `launch_ros`, which raises at the first missing
package, and refuses it.

## Environment Requirements

`play_launch` must be available in PATH (there is no separate `dump_launch`
binary — Python-parser dumping is embedded in `play_launch` itself via PyO3,
selected with `--parser python`; see `docs/guide/parser-migration.md`):

```bash
# Build the workspace
cd /path/to/play_launch
just build

# Source the workspace
source install/setup.bash

# Verify the binary is available
which play_launch  # Should show path in install/
```

## Exit Codes

- `0`: Success
- `1`: General error (dump failed, up failed, etc.)
- `2`: Invalid arguments
- `130`: Interrupted by user (Ctrl-C)

## Comparison with ros2 Commands

| ros2 command | play_launch equivalent |
|--------------|------------------------|
| `ros2 launch pkg file.py` | `play_launch launch pkg file.py` |
| `ros2 launch file.py` | `play_launch launch file.py` |
| `ros2 run pkg exec` | `play_launch run pkg exec` |

**Key Differences:**
- `play_launch` records the launch execution before replaying
- Provides resource monitoring, process control, and detailed logging
- Uses optimized Rust runtime for replay
- Supports offline replay and analysis

## Advanced Usage

### Resource Monitoring with Process Control

```bash
# Create config.yaml
cat > config.yaml <<EOF
monitoring:
  enabled: true
  sample_interval_ms: 1000

processes:
  - node_pattern: "NODE 'rclcpp_components/component_container*"
    monitor: true
    cpu_affinity: [0, 1]
    nice: 5
EOF

# Launch with config
play_launch launch demo_nodes_cpp topics/talker_listener.launch.py \
    --config config.yaml
```

### Container Service Readiness

For large launches like Autoware, container-readiness and composable-node-loading
timing are config-file settings, not CLI flags — service readiness checking is
already enabled by default. Tune it via `--config`:

```bash
# tuned_config.yaml
container_readiness:
  wait_for_service_ready: true
  service_ready_timeout_secs: 300
composable_node_loading:
  load_node_timeout_millis: 60000
```

```bash
play_launch launch autoware_launch planning_simulator.launch.xml \
    map_path:=$HOME/autoware_map/sample-map-planning \
    --config tuned_config.yaml
```

## Troubleshooting

### play_launch not found

Ensure the workspace is sourced:
```bash
source install/setup.bash
which play_launch
```

### Composable nodes fail to load

1. Service readiness checking is on by default; if it's been disabled in a
   `--config` file, re-enable `container_readiness.wait_for_service_ready`
2. Increase `composable_node_loading.load_node_timeout_millis` in `--config`
   (default: 30000)
3. Check container logs in `play_log/node/` directories

### Orphan composable nodes warning

If you see warnings about orphan composable nodes:
- Use `--load-orphan-composable-nodes` to attempt loading them anyway
- Check that container names in launch files match actual container node names
- Review namespace resolution (relative vs absolute names)

