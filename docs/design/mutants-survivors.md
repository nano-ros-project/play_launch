# Surviving mutants of the response-time engine

Issue #34's mutation part: each mutant of `rt-engine` that no test kills,
what it does to a bound, and what was done about it. The counts per file are
in `mutants-summary.toml`; this page is the reason for each survivor.

## How a survivor is judged

A survivor matters most where it can make a bound SMALLER: that is the
direction in which a wrong engine claims a response time it cannot
guarantee. Each survivor is applied in turn and the engine run on the same
3000 random single-CPU systems (the attack's generator, `tests/attack.rs`),
comparing every callback's effective bound (the lesser of its window and its
run-by-run end) with the unmutated engine's:

- **smaller**: some bound fell, or a callback with no bound gained one;
- **larger**: some bound rose, or a bound was lost, and none fell;
- **none seen**: no bound changed on those systems.

A smaller one is first attacked by the simulator, verdict by verdict, on the
same seeds (3 ms horizon, every pick order), skipping a system with an
`Overloaded` or `Unsettled` verdict as `tests/attack.rs` does. Judged without
that skip, the unmutated engine itself is exceeded on one system: #658.
Then it gets a test that kills it, or the reason it is left. "None seen" is
not "equivalent": the random systems call `analyse` only, so a mutant in
`analyse_timers_*` is never reached by them.

Disposition:

- **killed**: a test in this branch kills it (named);
- **equivalent**: no input changes a verdict (the reason is given);
- **open**: changes some output, not killed yet (the reason is given).

## `rt-engine/src/lib.rs`

Before: 254 caught, 74 missed, 3 timeouts, 31 unviable (362), with and
without ros-contract's checker (`rta-check` v0.3.95): the checker kills no
extra mutant of this file.

After: 254 caught, 72 missed, 5 timeouts, 31 unviable. The two missed fewer
are the two killed below. Two mutants caught before timed out instead
(`1587:17` and `1878:17`, `==` to `!=` in the loops' settle test, which
never settle); the run shared the machine with others.

### Smaller

| Mutant | Bounds smaller / larger | Disposition |
|---|---|---|
| `612:43` `+` to `-` in `Level::blocking` | 13 / 57 | killed: `a_ranks_blocking_is_the_cores_sections_and_the_longest_less_urgent_callback` |
| `1716:18` `<` to `<=` in `Analysis::shorter` | 19 / 564 | killed: `a_run_by_run_end_equal_to_the_window_is_not_shorter` |
| `1084:41` `+` to `*` in `run_by_run_counted` (the window that decides whether the next run waits counts one message too few) | 2 / 0 | open. Both changes are on one system (seed 1938: two threads of one priority, a message between them, a section, load 99.75%), which the engine leaves `Unsettled`; the mutant gives 8886 and 2987 ns where simulation peaks at 1995 and 2274. No nearby system that settles tells them apart (144 tried). A test would pin `Unsettled`, a conservative answer, not a sound one. |
| `1886:27` `+` to `*` in `analyse_ticked` (the round cap `ROUNDS + n` becomes `ROUNDS * n`) | 6 / 0 | open, sound in direction: a fixed point reached after more rounds is still a fixed point. Only the cap moves. The six are on systems that settle after more than `ROUNDS + n` rounds, e.g. seed 2741, a chain without a message cycle at about 30% load: #659. |

### Larger

Each makes some bound larger or lost, and none smaller: the engine stays
sound, the tests do not notice the loss of precision. Open.

| Mutant | Bounds larger |
|---|---|
| `952:39` `>` to `==` and `>=` in `System::runs` | 95 each |
| `1107:9` `run_by_run_from_the_source` returns `None` | 253 |
| `1127:29` `&&` to `\|\|` in `run_by_run_from_the_source` | 221 |
| `1138:22` match guard to `false` in `run_by_run_from_the_source` | 58 |
| `1147:35`, `1157:27`, `1158:34` `+` to `-` in `run_by_run_from_the_source` | 253 each |
| `1150:20` `>` to `==`, `<`, `>=` in `run_by_run_from_the_source` | 143, 260, 115 |
| `1158:41` `+` to `-` in `run_by_run_from_the_source` | 234 |
| `1163:43` `+` to `-` in `run_by_run_from_the_source` | 165 |
| `1334:50` delete `!` in `System::verdict` | 233 |
| `1886:27` `+` to `-` in `analyse_ticked` | 7 |
| `2006:5` `at_most` returns 0 | 7 |

### None seen

Fifty-four mutants changed no bound on the 3000 systems. Open, grouped:

- `window_from` (`530`, `531`, `545`, `546`), `full` (`205`, `208`) and
  `Source::rate` (`448`): the early exit for a full CPU and its step
  backstop. Candidates for equivalence: without the exit, `full` already
  makes such a CPU `Overloaded`, and the search returns `None` at the
  horizon or the backstop; only the time spent differs. Not shown yet.
- `analyse_timers_taking` (`1600`, `1649`, `1652`), `Timed::from_timer`
  (`1419`), `stated_release` (`1727`), `since_the_reading*` (`1273`,
  `1318`): timer and stated-release paths the random systems never call.
- the rest, in `released`, `shares`, `shares_in`, `inside`, `sources`,
  `runs`, `run_by_run_*`, `per_run`, `least`, `verdict` and
  `analyse_ticked`: boundary comparisons (`>` to `>=`) and arithmetic not
  reached by the random systems.
