# Data

Licence: CC BY 4.0. Methods: `pibt`, `evr-pibt`, `lacam` (Lifelong LaCAM, horizon 10), `lacam-full-horizon` (search
until every agent is at its goal), `rhcr`, and `evr-pibt-several` (not in the paper).

**graphs/small_graphs.json**: 236 small graphs and 653 trees. `n` vertices, `adj` neighbours, `L` = L(G), `passage` a
hardest passage, `goalU`/`goalZ` goal sets of the adversarial goals on its two sides, `side` of every vertex, `cells`
(row, column) if the graph can be laid out on a grid, else null. The five hand-built graphs are in `evr/graphs.py`.

**results/small_graphs.csv.gz**: one row per run of 5,000 steps (family `hand-built`: hand-built graphs).
`c` = empty vertices minus L(G); `goals` = random or adversarial; `goals_per_step`; `agents_without_goal` = agents that
reached no goal; `longest_wait` = most steps an agent waited for one goal, finished or not; `fewest_goals` of an agent.

**results/small_graphs_baselines.csv**: the same for the baselines, with `time_limit_s` per planning call, `run_cap_s`,
`stopped_by_cap` (1 = stopped), `steps_reached` (empty: the run gave no result), `wall_s`, `faults` found by the check
of the log (none).

**results/benchmark_grids.jsonl.gz**: one run per line on the seven grids. `arrivals` = goals reached, `windows` = goals
per 250 steps, `agent_goals` = goals per agent, `steps_reached` (10,000 unless stopped by the 4 h cap; null: no result),
`ms_per_step` = planning time per step, or run time per step if the planner was stopped before it reported its time;
`check_failures` of the simulator's internal checks (0).

**results/large_maps.jsonl.gz**: the same with 10,000 agents; `standing` = agents that had not moved for 100 steps, at
the end of each window of 250 steps.

**results/lacam_without_swap.csv**: nine LaCAM runs without the swap of LaCAM* on settings where LaCAM stalled.

**results/lacam_swap_trace.csv**: the traced LaCAM run on warehouse-10-20-10-2-1 with 1,000 agents, with and without the
swap. Per window of 250 steps: goals reached, steps in which the agent of highest priority moved closer to its goal,
changes of that agent.

**results/law_benchmark.csv**: the reachability law on the 33 MovingAI maps, largest connected region of each, and the
checksum of the map file. The maps are not included; `scripts/fetch_maps.sh` downloads and checks them.
