"""PIBT and EVR-PIBT on the MovingAI maps: the seven grids of Table 2 (20 seeds) or the six large maps with 10,000
agents (5 seeds), 10,000 steps. Needs data/maps (scripts/fetch_maps.sh).

    python scripts/run_grids.py OUT.jsonl [--large] [--map NAME] [--seeds N] [--steps T] [--workers W] [--several]

One run takes from one second (100 agents) to about 11 minutes (10,000 agents, up to 1.7 GB of memory).
"""
import argparse
import json
import os
import sys
import tempfile
from multiprocessing import Pool

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from evr import graphs, simulator  # noqa: E402
from tables import GRIDS, LARGE  # noqa: E402


def job(x):
    m, k, method, seed, steps = x
    with tempfile.TemporaryDirectory() as d:
        graphs.write_rows(f"{d}/rows.txt", graphs.read_map(os.path.join(graphs.DATA, "maps", m + ".map")))
        r = simulator.run(method, k, seed, steps, grid=f"{d}/rows.txt", dist_mb=1500 if k == 10000 else None)
    return dict(map=m, agents=k, method=method, seed=seed, steps_reached=steps, stopped_by_cap=False,
                ms_per_step=r["sim_sec"] * 1000 / steps,
                **{x: r[x] for x in ("arrivals", "windows", "standing", "agent_goals", "longest_wait", "check_failures")})


def main():
    p = argparse.ArgumentParser()
    p.add_argument("out")
    p.add_argument("--large", action="store_true")
    p.add_argument("--map")
    p.add_argument("--seeds", type=int)
    p.add_argument("--steps", type=int, default=10000)
    p.add_argument("--workers", type=int, default=2)
    p.add_argument("--several", action="store_true")
    a = p.parse_args()
    cells = [(m, 10000) for m in LARGE] if a.large else [(m, k) for m, ks in GRIDS.items() for k in ks]
    methods = simulator.METHODS if a.several else simulator.METHODS[:2]
    jobs = [(m, k, x, 1000 + s, a.steps) for m, k in cells if a.map in (None, m) for x in methods
            for s in range(a.seeds or (5 if a.large else 20))]
    with Pool(a.workers) as pool, open(a.out, "w") as f:
        for r in pool.imap_unordered(job, jobs):
            f.write(json.dumps(r) + "\n")
            f.flush()
            print(f"{r['map']} {r['agents']} {r['method']} seed {r['seed']}: {r['arrivals'] / a.steps:.3f} goals per step, "
                  f"{r['agent_goals'].count(0)} agents without a goal, {r['ms_per_step']:.2f} ms per step", flush=True)


if __name__ == "__main__":
    main()
