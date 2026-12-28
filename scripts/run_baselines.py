"""Lifelong LaCAM and RHCR on the paper's instances (build them first: baselines/build.sh). Every run is checked by
evr/audit.py. The original runs took hundreds of hours of computing in total, so choose parts.

    python scripts/run_baselines.py small OUT.jsonl --method lacam|lacam-full-horizon|rhcr [--c C] [--limit N]
    python scripts/run_baselines.py hand-built OUT.jsonl --method lacam|rhcr [--limit N]
    python scripts/run_baselines.py grids OUT.jsonl --method lacam|lacam-no-swap|rhcr [--map NAME] [--limit N]

Settings of the paper: LaCAM horizon 10, 10 s per step; RHCR with PBS, window 10, replanning every 5 steps, 10 s per
call; 600 s instead of 10 s on the hand-built graphs. Caps per run: 30 min, 1.5 h (hand-built), 4 h (grids).
--cap and --time-limit change them for short tests.
"""
import argparse
import json
import os
import subprocess
import sys
import tempfile
import time
from multiprocessing import Pool

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from evr import graphs, instances  # noqa: E402
from evr.audit import audit  # noqa: E402
from tables import GRIDS, rows as stored  # noqa: E402

BUILD = os.path.join(graphs.DATA, "..", "baselines", "build")
OPTIONS = {"lacam": ["--lacam_horizon", "10"], "lacam-full-horizon": ["--lacam_horizon", "-1"],
           "lacam-no-swap": ["--lacam_horizon", "10", "--no_pibt_swap"]}
# goals per agent in the grid runs, long enough that no list was used up (the starts and goals depend on the length)
N_GOALS = {("maze-32-32-4", 100): 295, ("maze-32-32-4", 400): 92, ("maze-32-32-2", 100): 429, ("maze-32-32-2", 400): 126,
           ("random-32-32-20", 100): 1130, ("random-32-32-20", 400): 478, ("room-64-64-8", 375): 172,
           ("room-64-64-8", 1500): 88, ("den312d", 300): 288, ("den312d", 1200): 110, ("maze-128-128-1", 1500): 58,
           ("maze-128-128-1", 6000): 50, ("warehouse-10-20-10-2-1", 1000): 214, ("warehouse-10-20-10-2-1", 4000): 71}


def solve(method, rows, map_text, scenario, starts, goals, seed, steps, limit, cap):
    with tempfile.TemporaryDirectory() as d:
        for name, text in (("map.map", map_text), ("s.scen", scenario)):
            with open(f"{d}/{name}", "w") as f:
                f.write(text)
        if method == "rhcr":
            cmd = [f"{BUILD}/rhcr/grid_main", f"{d}/map.map", f"{d}/s.scen", len(starts), seed, steps, d, 5, 10, limit, "PBS"]
        else:
            cmd = [f"{BUILD}/lacam/main", "-m", f"{d}/map.map", "-i", f"{d}/s.scen", "-N", len(starts), "-s", seed,
                   "--lifelong", "-S", steps, "-v", 0, "-t", limit, "-o", f"{d}/out.txt"] + OPTIONS[method]
        t0, capped, code = time.time(), False, None
        with open(f"{d}/log.txt", "w") as log:
            try:
                code = subprocess.run(list(map(str, cmd)), stdout=log, stderr=log, timeout=cap).returncode
            except subprocess.TimeoutExpired:
                capped = True
        out = {"wall_s": round(time.time() - t0, 1), "stopped_by_cap": capped, "exit_code": code}
        log = f"{d}/out.txt" if os.path.exists(f"{d}/out.txt") else f"{d}/out.txt.progress"
        if os.path.exists(log):
            out.update(audit(log, rows, starts, goals, steps))
        return out


def small(x):
    r, a = x
    g = GRAPHS[r["graph"]]
    n, starts, goals = instances.small_instance(g, r["c"], r["goals"], r["seed"])
    rows, m, s, st, go = instances.small_instance_as_grid(g, starts, goals)
    key = {k: r[k] for k in ("method", "graph", "c", "goals", "seed", "agents")}
    return dict(key, **solve(r["method"], rows, m, s, st, go, r["seed"], a.steps or 5000, a.time_limit or r["time_limit_s"],
                             a.cap or r["run_cap_s"]))


def grid(x):
    (m, k, seed), a = x
    rows = graphs.read_map(os.path.join(graphs.DATA, "maps", m + ".map"))
    mt, s, st, go = instances.grid_instance(rows, k, seed, N_GOALS[m, k])
    return dict(map=m, agents=k, seed=seed, method=a.method,
                **solve(a.method, rows, mt, s, st, go, seed, a.steps or 10000, a.time_limit or 10, a.cap or 14400))


GRAPHS = {g["name"]: g for g in graphs.small_graphs() + graphs.hand_built()}


def main():
    p = argparse.ArgumentParser()
    p.add_argument("part", choices=("small", "hand-built", "grids"))
    p.add_argument("out")
    p.add_argument("--method", required=True, choices=(*OPTIONS, "rhcr"))
    p.add_argument("--c", type=int)
    p.add_argument("--map")
    p.add_argument("--limit", type=int)
    p.add_argument("--steps", type=int)
    p.add_argument("--time-limit", type=int)
    p.add_argument("--cap", type=int)
    p.add_argument("--workers", type=int, default=1)
    a = p.parse_args()
    if a.part == "grids":
        f, jobs = grid, [((m, k, s), a) for m, ks in GRIDS.items() if a.map in (None, m) for k in ks for s in (1000, 1001, 1002)]
    else:
        f, jobs = small, [(r, a) for r in stored("small_graphs_baselines.csv") if r["method"] == a.method
                          and (r["family"] == "hand-built") == (a.part == "hand-built") and a.c in (None, r["c"])]
    with Pool(a.workers) as pool, open(a.out, "w") as out:
        for r in pool.imap(f, jobs[:a.limit]):
            out.write(json.dumps(r) + "\n")
            out.flush()
            print({k: v for k, v in r.items() if k not in ("agent_goals", "windows")}, flush=True)


if __name__ == "__main__":
    main()
