"""The reachability law on all 33 MovingAI maps (Table 3), computed from the maps and compared with the stored table.
Needs data/maps (scripts/fetch_maps.sh); about 15 seconds.

    python scripts/law_table.py
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from evr import graphs  # noqa: E402
from tables import rows  # noqa: E402

bad = 0
for r in rows("law_benchmark.csv"):
    cells = graphs.grid_graph(graphs.read_map(os.path.join(graphs.DATA, "maps", r["map"] + ".map")))[0]
    adj = graphs.largest_region(cells)
    chains, _ = graphs.passages(adj)
    new = (len(adj), len(cells) - len(adj), sum(1 in (len(adj[s[0]]), len(adj[s[-1]])) for s in chains),
           max((len(s) - 1 for s in chains), default=0), graphs.law(adj))
    same = new == tuple(r[k] for k in ("vertices", "free_cells_outside", "dead_ends", "longest_passage", "L"))
    bad += not same
    print(f"{r['map']:24s} |V| {new[0]:6d}  dead ends {new[2]:4d}  longest passage {new[3]:3d}  L(G) {new[4]:3d}  "
          + ("same" if same else "DIFFERENT"), flush=True)
sys.exit(f"{bad} maps differ" if bad else None)
