# EVR-PIBT

Code and data for the paper *Lifelong Reachability in Multi-Agent Path Finding for All Maps through Empty Vertex
Routing* (Manit Agarwal, 2026).

**Paper:** [paper.pdf](paper.pdf)

EVR-PIBT is a one-step planner for lifelong multi-agent path finding. It extends the reachability guarantee of PIBT to
every connected graph with at least L(G) empty vertices, where L(G) is computed from the graph alone.

## Quick start

Linux or WSL with a C++20 compiler, CMake and Python 3.9 or newer. Only the figures need packages (`requirements.txt`).

```bash
cmake -B build && cmake --build build           # builds build/sim
python3 -m unittest discover -s tests           # about ten seconds
python3 scripts/tables.py                       # all tables of the paper from the stored results
```

Run both methods on a sample of the small graphs and on one benchmark map:

```bash
python3 scripts/run_small_graphs.py out.csv --sample 200
scripts/fetch_maps.sh                           # MovingAI maps, not included here
python3 -m evr.graphs data/maps/maze-32-32-2.map
python3 scripts/run_grids.py out.jsonl --map maze-32-32-2 --seeds 1
```

The simulator can be used directly; `src/sim.cpp` lists its options:

```bash
ulimit -s unlimited                             # PIBT calls itself once per pushed agent
printf '....\n.@@.\n....\n.@@@\n' > map.txt
build/sim --map map.txt --method evr-pibt --agents 6 --seed 1 --steps 1000
```

## Files

| Path | Content |
|---|---|
| `paper.pdf` | the paper |
| `src/sim.cpp` | the simulator with PIBT and EVR-PIBT, used for all results |
| `evr/algorithm1.py` | Algorithm 1 in plain Python, recommended starting point; a test compares its moves with the simulator |
| `evr/graphs.py` | passages and L(G) |
| `evr/instances.py` | starts and goals of all experiments |
| `evr/audit.py` | independent check of the baselines' logs |
| `scripts/` | experiments, tables and figures |
| `baselines/` | fetches Lifelong LaCAM and RHCR and applies our patches |
| `data/` | graphs and results, columns explained in `data/README.md` |

## From the paper to the code

| Paper | From stored results | New runs |
|---|---|---|
| Table 1, Section 6.1 | `scripts/tables.py` | `scripts/run_small_graphs.py`, `scripts/run_baselines.py small`, `... hand-built` |
| Table 2, Sections 6.2 and 6.3 | `scripts/tables.py` | `scripts/run_grids.py`, `scripts/run_baselines.py grids` |
| Table 3 (L(G) of the benchmark maps) | `scripts/tables.py` | `scripts/law_table.py` |
| Throughput and standing-agents figures | `scripts/figures.py` | `scripts/run_grids.py --large` |
| Method figure, hand-built graphs | `scripts/figures.py` | |
| Drawings | `figures/fig_law.tex`, `figures/fig_cases.tex` | |

Starts and goals are not stored as files. They follow from the seed, and `evr/instances.py` (small graphs, baselines) or
the simulator itself (PIBT and EVR-PIBT on the benchmark maps) creates them again exactly. A test guards this.

## Reproducibility

- **PIBT and EVR-PIBT** are deterministic: a given seed produces identical moves on every machine. Run times vary.
- **LaCAM and RHCR** operate under a time limit, so repeated runs produce similar but not identical results.
- **Hardware.** PIBT and EVR-PIBT were run on an Intel Core i7-12650H laptop. LaCAM, RHCR and all runs with 10,000 agents
  were run on Kaggle notebooks (Intel Xeon, 2.20 GHz). Run times from the two machines are only approximately comparable.
- **Stopped runs.** Baseline runs that reached the time cap are marked in the data and evaluated over the completed steps.
- **Additional method.** `--method evr-pibt-several` runs rounds for several agents at once. It is not evaluated in the paper.
- **Map size.** The simulator supports graphs with up to 65,534 vertices.

## Licence and credit

- **Code:** MIT (`LICENSE`).
- **Data, figures and documentation:** CC BY 4.0. The graphs and results may be reused, changed and shared for any purpose
  if the paper is cited (`CITATION.cff`).
- **Paper (`paper.pdf`):** © 2026 Manit Agarwal, not covered by the licences above.
- **RHCR patch:** licence of RHCR, which permits only educational, research and non-profit use.

All third-party work is listed in `THIRD_PARTY.md`.

An AI assistant (Claude, Anthropic) was used extensively to write and test this code and to run and analyse the
experiments. The author directed the work and takes full responsibility for it.
