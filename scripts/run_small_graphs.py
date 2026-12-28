"""PIBT and EVR-PIBT on the small and hand-built graphs (Table 1): 5,000 steps, 10 seeds, two goal types, c = -1 to 2.
The full set is 141,960 runs, about 20 minutes on 12 threads.

    python scripts/run_small_graphs.py OUT.csv [--sample N] [--workers W] [--several]

--sample N  only N randomly chosen instances
--several   also run evr-pibt-several (not in the paper)
"""
import argparse
import csv
import os
import random
import sys
import tempfile
from multiprocessing import Pool

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from evr import graphs, instances, simulator  # noqa: E402

COLUMNS = ("method graph family vertices L c goals seed agents steps goals_per_step agents_without_goal longest_wait "
           "fewest_goals check_failures").split()
STEPS = 5000


def job(x):
    g, c, stream, seed, methods = x
    inst = instances.small_instance(g, c, stream, seed)
    if inst is None:
        return []
    n, starts, goals = inst
    out = []
    with tempfile.TemporaryDirectory() as d:
        graphs.write_adj(f"{d}/g.adj", g["adj"])
        instances.write_instance(f"{d}/i.txt", starts, goals)
        for m in methods:
            r = simulator.run(m, n, seed, STEPS, graph=f"{d}/g.adj", instance=f"{d}/i.txt")
            out.append(dict(method=m, graph=g["name"], family=g["family"], vertices=g["n"], L=g["L"], c=c, goals=stream,
                            seed=seed, agents=n, steps=STEPS, goals_per_step=r["per_step"],
                            agents_without_goal=r["never_served"], longest_wait=r["longest_wait"],
                            fewest_goals=min(r["agent_goals"]), check_failures=r["check_failures"]))
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument("out")
    p.add_argument("--sample", type=int)
    p.add_argument("--workers", type=int, default=os.cpu_count())
    p.add_argument("--several", action="store_true")
    a = p.parse_args()
    methods = simulator.METHODS if a.several else simulator.METHODS[:2]
    jobs = [(g, c, s, sd, methods) for g in graphs.small_graphs() + graphs.hand_built() for c in (-1, 0, 1, 2)
            for s in instances.STREAMS for sd in range(10)]
    if a.sample:
        jobs = random.Random(0).sample(jobs, a.sample)
    stuck = runs = 0
    with Pool(a.workers) as pool, open(a.out, "w", newline="") as f:
        w = csv.DictWriter(f, COLUMNS, lineterminator="\n")
        w.writeheader()
        for i, rows in enumerate(pool.imap_unordered(job, jobs, chunksize=8), 1):
            w.writerows(rows)
            runs += len(rows)
            stuck += sum(r["method"] != "pibt" and r["c"] >= 0 and r["agents_without_goal"] > 0 for r in rows)
            if i % 2000 == 0:
                print(f"{i} of {len(jobs)} instances", flush=True)
    print(f"{runs} runs; EVR-PIBT runs with c >= 0 that left an agent without a goal: {stuck}")


if __name__ == "__main__":
    main()
