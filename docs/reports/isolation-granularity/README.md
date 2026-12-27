# Mixed isolation granularity, measured (phase 65 W3, #49)

What `container.isolation` costs on one launch, between its two pure modes:
every composable a thread of its container (`--container-mode observable`),
every composable a process of its own (`--container-mode isolated`), and a
mix (`isolated` with `default: thread`, isolating `/control/**` and
`/planning/scenario_planning/**`: 24 of the 70 composables).

## Setup

- Autoware 1.5.0 `planning_simulator.launch.xml` with the sample planning
  map: 34 nodes, 15 containers, 70 composables. Humble, Fast DDS.
- Host 118: x86_64, 48 CPUs, 125 GB, shared with other sessions' work. A
  run started only below a 1-minute load of 10 (each run records its own).
- Each arm 3 times on all 48 CPUs and 3 times under `taskset -c 0-11` (12
  CPUs, the AGX Orin's count, which play_launch's children inherit), the
  arms interleaved. 18 runs, 2026-12-27.
- Each run: launch, wait for "Startup complete", 60 s more, stop by the
  process group. `scripts/edge-storm/isolation_arms.py` drives it; the host
  is sampled by `memwatch.sh` at 100 ms.

The issue asked for the AutoSDV stack on a 12-core Orin; neither is on this
host. The absolute times are this host's. The ratios between arms are what
should carry over.

## Results

Median [min-max] of 3 runs. Every run loaded 70 of 70 composables.
"CPU s" is the CPU time of play_launch's process tree; peak load1, peak
runnable and the fall in `MemAvailable` are the host's, so they carry other
sessions' work too.

CPUs: all

| | threads | mixed | processes |
|---|---|---|---|
| composables loaded | 70/70, 70/70, 70/70 | 70/70, 70/70, 70/70 | 70/70, 70/70, 70/70 |
| startup (s) | 11.1 [11-15] | 10.5 [10.5-11.5] | 6 [6-8.5] |
| processes | 52 [52-52] | 76 [76-76] | 122 [122-122] |
| DDS participants | 49 [49-49] | 73 [73-73] | 119 [119-119] |
| CPU s to startup | 243.5 [172-286.1] | 286.5 [272.5-288.1] | 251 [248.4-345.8] |
| CPU s, steady 60 s | 40.7 [32.5-1323.5] | 33.9 [33.5-34.7] | 167.1 [134.5-218.9] |
| peak load1 | 18.54 [17.02-26.48] | 15.17 [12.68-17.03] | 32.06 [26.77-35.87] |
| peak runnable | 122 [112-141] | 184 [178-190] | 266 [220-293] |
| MemAvailable fall (MB) | 2743 [1645-6257] | 2310 [2205-2377] | 3792 [3420-3991] |

CPUs: 0-11

| | threads | mixed | processes |
|---|---|---|---|
| composables loaded | 70/70, 70/70, 70/70 | 70/70, 70/70, 70/70 | 70/70, 70/70, 70/70 |
| startup (s) | 6.5 [6.5-7] | 11.5 [10.5-11.5] | 16 [15.5-18] |
| processes | 52 [52-52] | 76 [76-76] | 122 [122-122] |
| DDS participants | 49 [49-49] | 73 [73-73] | 119 [119-119] |
| CPU s to startup | 35 [33.4-44.8] | 90.4 [80.3-94.5] | 180.9 [174.9-198.4] |
| CPU s, steady 60 s | 30.7 [28-48.4] | 32.7 [31.3-33.9] | 130 [129.1-136.4] |
| peak load1 | 8.03 [7.73-11.17] | 19.75 [9.55-21.04] | 40.33 [35.02-42.93] |
| peak runnable | 96 [94-102] | 149 [143-212] | 249 [241-286] |
| MemAvailable fall (MB) | 1790 [1699-1910] | 2510 [2350-2654] | 3662 [3565-4373] |

## Reading

- **The mix costs what its processes cost.** Processes and DDS participants
  rise by one per isolated composable (52, 76, 122; 49, 73, 119).
- **In steady state the mix runs like threads.** 31 to 34 CPU-seconds a
  minute against 130 to 167 for every composable a process, on both CPU
  sets: the isolated composables' own executors and DDS participants cost
  little once up, and it is the other 46 that the pure `isolated` mode
  multiplies.
- **On 12 CPUs, startup scales with the processes started.** CPU to startup
  35, 90 and 181 s; time to startup 6.5, 11.5 and 16 s; peak load1 8, 20 and
  40; `MemAvailable` fell 1.8, 2.5 and 3.7 GB. The mix pays about half of
  `isolated`'s startup cost for a third of its composables isolated.
- **On 48 CPUs startup does not separate the arms.** CPU to startup is 240 to
  290 s in all three, and `isolated` reaches startup first (6 s): with that
  many CPUs the extra processes start in parallel. Why the threads arm takes
  more CPU and longer to start on 48 CPUs than on 12 was not investigated.

One run is an outlier: `threads-all-2` used 1323 CPU-seconds in its steady
60 s, about 22 CPUs, against 33 to 41 in the other two. Something in its
tree spun; what was not recorded. The medians leave it out.

## Files

- `results.jsonl`: one line per run, as the driver writes it.
- `runs/<arm>-<cpus>-<n>/`: each run's `config.yaml` and `memwatch.csv`.

Regenerate the table with
`scripts/edge-storm/isolation_arms.py --out docs/reports/isolation-granularity --summary`.
