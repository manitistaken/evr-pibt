"""All tables and all numbers in the text of the paper, from the stored results in data/ (no runs, a few seconds).

    python scripts/tables.py
"""
import csv
import gzip
import io
import json
import os
from collections import defaultdict
from statistics import mean, median

DATA = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "data")
GRIDS = {"warehouse-10-20-10-2-1": (1000, 4000), "maze-32-32-4": (100, 400), "room-64-64-8": (375, 1500),
         "maze-32-32-2": (100, 400), "den312d": (300, 1200), "random-32-32-20": (100, 400),
         "maze-128-128-1": (1500, 6000)}                        # agents at the middle and the highest density
LARGE = ("den520d", "brc202d", "Berlin_1_256", "Paris_1_256", "Boston_0_256", "warehouse-20-40-10-2-1")
METHODS = ("pibt", "lacam", "rhcr", "evr-pibt")


def rows(name):
    with open(os.path.join(DATA, "results", name), "rb") as f:
        raw = f.read()
    text = (gzip.decompress(raw) if name.endswith(".gz") else raw).decode()
    if ".jsonl" in name:
        return [json.loads(x) for x in text.splitlines()]
    text_columns = {"method", "graph", "family", "goals", "faults", "map", "map_sha256"}

    def value(k, v):
        return v if k in text_columns else None if v == "" else float(v) if "." in v or "e" in v else int(v)
    return [{k: value(k, v) for k, v in r.items()} for r in csv.DictReader(io.StringIO(text))]


def num(x):
    """Whole percent, except that a value between 99 and 100 keeps one digit if rounding would show 100."""
    return f"{x:.1f}" if 99.45 < x < 99.95 else f"{x:.0f}"


def reachability():
    """Table 1 as {part: {method: [cells]}} and the numbers of Section 6.1."""
    ours, base = rows("small_graphs.csv.gz"), rows("small_graphs_baselines.csv")
    result = [r for r in base if r["steps_reached"]]
    out = {"a": {}, "b": {}}

    def cell(rs, part):
        v = []
        for g in ("random", "adversarial"):
            x = [r for r in rs if r["goals"] == g]
            v.append(mean(100 * r["agents_without_goal"] / r["agents"] for r in x) if part == "a"
                     else 100 * sum(r["agents_without_goal"] > 0 for r in x) / len(x))
        return " / ".join(map(num, v))
    for part in "ab":
        for m in ("evr-pibt", "pibt", "lacam", "rhcr", "lacam-full-horizon", "evr-pibt-several"):
            src = [r for r in (ours if "pibt" in m else result) if r["method"] == m]
            # for PIBT and EVR-PIBT the columns by c include the hand-built graphs
            col = [[r for r in src if r["c"] == c and ("pibt" in m or r["family"] != "hand-built")] for c in (-1, 0, 1, 2)]
            col.append([r for r in src if r["c"] == 0 and r["family"] == "hand-built"])
            out[part][m] = [cell(x, part) if x else "-" for x in col]
    e = [r for r in ours if r["method"] == "evr-pibt"]
    ok = [r for r in e if r["c"] >= 0]
    neg = [r for r in e if r["c"] == -1 and r["goals"] == "random"]
    served = [r for r in neg if r["agents_without_goal"] == 0]
    small = [r for r in base if r["family"] != "hand-built"]
    full = [r for r in small if r["method"] == "lacam-full-horizon"]
    hand = [r for r in base if r["family"] == "hand-built"]
    text = {
        "runs per method": len(e), "runs with c >= 0": len(ok),
        "of these with an agent without a goal": sum(r["agents_without_goal"] > 0 for r in ok),
        "of these with one agent": sum(r["agents"] == 1 for r in ok),
        "longest wait, c >= 0": max(r["longest_wait"] for r in ok),
        "longest wait, c >= 0, without hand-built": max(r["longest_wait"] for r in ok if r["family"] != "hand-built"),
        "c = -1, random goals: % of runs with every agent served": round(100 * len(served) / len(neg)),
        "shortest longest wait in these runs": min(r["longest_wait"] for r in served),
        "LaCAM runs stopped by the 30 min cap": sum(r["stopped_by_cap"] for r in small if r["method"] == "lacam"),
        "RHCR runs stopped by the 30 min cap": sum(r["stopped_by_cap"] for r in small if r["method"] == "rhcr"),
        "LaCAM runs on hand-built graphs with a result": sum(bool(r["steps_reached"]) for r in hand if r["method"] == "lacam"),
        "RHCR runs on hand-built graphs stopped by the cap": sum(r["stopped_by_cap"] for r in hand if r["method"] == "rhcr"),
        "LaCAM, full horizon: median steps of the stopped runs":
            median(r["steps_reached"] for r in full if r["stopped_by_cap"] and r["steps_reached"]),
    }
    return out, text


def goals_per_step(r):
    return r["arrivals"] / r["steps_reached"] if r["steps_reached"] else None


def stalled(r):
    """No goal in the last 1,000 steps reached (whole windows of 250 steps)."""
    n = (r["steps_reached"] or 0) // 250
    return n >= 4 and sum(r["windows"][n - 4:n]) == 0


def throughput():
    """Cells of the throughput table and the numbers of Sections 6.2 and 6.3."""
    law = {r["map"]: r for r in rows("law_benchmark.csv")}
    cells = defaultdict(list)
    for r in rows("benchmark_grids.jsonl.gz"):
        cells[r["map"], r["agents"], r["method"]].append(r)
    table, thr, stall, cost = {}, {}, {}, defaultdict(list)
    for m, ks in GRIDS.items():
        line = [f"{1000 * law[m]['dead_ends'] / law[m]['vertices']:.1f}"]
        for k in ks:
            line.append(f"{100 * k / law[m]['vertices']:.0f}%")
            ms = {}
            for a in METHODS:
                rs = cells[m, k, a]
                ok = [r for r in rs if r["steps_reached"]]
                if not ok:
                    line.append("--")
                    continue
                t = thr[m, k, a] = mean(map(goals_per_step, ok))
                stall[m, k, a] = sum(map(stalled, ok)) >= 0.8 * len(rs)
                ms[a] = median(r["ms_per_step"] for r in ok)
                line.append(("<0.01" if t < 0.005 else f"{t:.2f}") + ("*" if any(r["stopped_by_cap"] for r in rs) else "")
                            + ("+" if stall[m, k, a] else ""))
            for a in ms:
                cost[a].append(ms[a] / ms["pibt"])
        table[m] = line

    def served(m, k, a):
        return mean(r["agent_goals"].count(0) for r in cells[m, k, a])

    def quarter(m, k, a, first):
        w = [r["windows"] for r in cells[m, k, a]]
        return mean(sum(x[:4] if first else x[-4:]) for x in w) / 1000
    e = {x[:2]: v for x, v in thr.items() if x[2] == "evr-pibt"}
    p = {x[:2]: v for x, v in thr.items() if x[2] == "pibt"}
    la = {x[:2]: v for x, v in thr.items() if x[2] == "lacam"}
    alive = [x for x in e if not stall[(*x, "pibt")]]
    high = {(m, ks[1]) for m, ks in GRIDS.items()}
    falling = []                                    # last 1,000 steps at least 10% below steps 4,000 to 5,000
    for x in la:
        if not stall[(*x, "lacam")]:
            w = [mean(c) for c in zip(*(r["windows"] for r in cells[(*x, "lacam")]))]
            falling.append(sum(w[-4:]) < 0.9 * sum(w[16:20]))
    text = {
        "maps with bridges": sum(r["longest_passage"] > 0 for r in law.values()),
        "largest L(G)": max(r["L"] for r in law.values()),
        "lowest density limit": f"{min(100 * (1 - r['L'] / r['vertices']) for r in law.values()):.2f}%",
        "fewest empty vertices beyond L(G)": min(law[m]["vertices"] - k - law[m]["L"] for m, ks in GRIDS.items() for k in ks),
        "settings stalled": {a: f"{sum(v for x, v in stall.items() if x[2] == a)} of {sum(x[2] == a for x in stall)}" for a in METHODS},
        "EVR-PIBT / PIBT where PIBT did not stall": f"{min(e[x] / p[x] for x in alive):.2f} to {max(e[x] / p[x] for x in alive):.2f}",
        "EVR-PIBT / PIBT where PIBT stalled": f"{min(e[x] / p[x] for x in e if x not in alive):.2f} to {max(e[x] / p[x] for x in e if x not in alive):.1f}",
        "EVR-PIBT / LaCAM, lowest": f"{min(e[x] / la[x] for x in la):.2f}",
        "LaCAM / EVR-PIBT at the highest density": f"{min(la[x] / e[x] for x in la if x in high):.2f} to {max(la[x] / e[x] for x in la if x in high):.2f}",
        "LaCAM falling at the end": f"{sum(falling)} of {len(falling)} settings without a stall",
        "tree, highest density, agents without a goal": {a: round(served("maze-128-128-1", 6000, a)) for a in ("evr-pibt", "pibt")},
        "other settings, agents without a goal (EVR-PIBT)": max(served(m, k, "evr-pibt") for m, ks in GRIDS.items() for k in ks if (m, k) != ("maze-128-128-1", 6000)),
        "room-64-64-8, 1,500 agents, first and last 1,000 steps": f"{quarter('room-64-64-8', 1500, 'evr-pibt', 1):.1f} to {quarter('room-64-64-8', 1500, 'evr-pibt', 0):.1f}",
        "time per step / PIBT, median of 14 settings": {a: round(median(cost[a]), 2) for a in METHODS},
        "LaCAM without the swap, runs stalled": f"{sum(r['stalled'] for r in rows('lacam_without_swap.csv'))} of 9",
    }
    # the six large maps with 10,000 agents
    big = defaultdict(list)
    for r in rows("large_maps.jsonl.gz"):
        big[r["map"], r["method"]].append(r)
    paris = {a: [mean(sum(r["windows"][s]) / 2500 for r in big["Paris_1_256", a]) for s in (slice(0, 10), slice(-10, None))]
             for a in ("pibt", "evr-pibt")}
    ms = {a: [median(r["ms_per_step"] for r in big[m, a]) for m in LARGE] for a in ("pibt", "evr-pibt")}
    text.update({
        "Paris, first and last 2,500 steps": {a: [round(x, 1) for x in v] for a, v in paris.items()},
        "Paris, PIBT, goals in the last 250 steps": sorted(r["windows"][-1] for r in big["Paris_1_256", "pibt"])[:3],
        "Paris, PIBT, same runs, median per 250 steps in the first 1,000":
            [median(r["windows"][:4]) for r in sorted(big["Paris_1_256", "pibt"], key=lambda r: r["windows"][-1])[:3]],
        "agents not moved for 100 steps at the end": {m: [round(mean(r["standing"][-1] for r in big[m, a])) for a in ("pibt", "evr-pibt")] for m in LARGE},
        "large maps, agents without a goal (EVR-PIBT)": max(r["agent_goals"].count(0) for m in LARGE for r in big[m, "evr-pibt"]),
        "large maps, ms per step": {a: f"{min(v):.0f} to {max(v):.0f}" for a, v in ms.items()},
        "time per step / PIBT, median of all 20 settings": round(median(cost["evr-pibt"] + [x / y for x, y in zip(ms["evr-pibt"], ms["pibt"])]), 2),
    })
    return table, text


def show(text):
    for k, v in text.items():
        print(f"  {k}: {v}")


def main():
    t, text = reachability()
    head = ["c = -1", "c = 0", "c = 1", "c = 2", "hand-built, c = 0"]
    for part, title in (("a", "Table 1a: % of agents that reached no goal (random / adversarial goals)"),
                        ("b", "Table 1b: % of runs in which an agent reached no goal")):
        print("\n" + title + "\n" + " " * 20 + "".join(f"{h:>20s}" for h in head))
        for m, c in t[part].items():
            print(f"{m:20s}" + "".join(f"{x:>20s}" for x in c) + ("   (not in the paper)" if m.endswith("several") else ""))
    print("\nNumbers in Section 6.1 and Appendix A")
    show(text)
    t, text = throughput()
    print("\nTable 2: goals per step (* stopped by the 4 h cap, + at least 80% of the runs stalled)")
    print(f"{'':24s}{'dead ends':>10s}" + 2 * "".join(f"{h:>10s}" for h in ("density", "PIBT", "LaCAM", "RHCR", "EVR-PIBT")))
    for m, c in t.items():
        print(f"{m:24s}" + "".join(f"{x:>10s}" for x in c))
    print("\nNumbers in Sections 6.2 and 6.3")
    show(text)
    print("\nTable 3: the reachability law on the MovingAI maps")
    for r in rows("law_benchmark.csv"):
        print(f"{r['map']:24s}{r['vertices']:8,d}{r['dead_ends']:6d}{r['longest_passage']:4d}{r['L']:4d}"
              f"{100 * (1 - r['L'] / r['vertices']):9.2f}%")


if __name__ == "__main__":
    main()
