"""Starts and goals of every experiment. They depend only on the arguments, so the same call gives the same instance.
The seed strings are those of the original runs and must not be changed."""
import random

GOALS = 200                                    # goals per agent on small graphs, repeated from the start when used up
STREAMS = ("random", "adversarial")


def small_instance(g, c, stream, seed):
    """(agents, starts, goal lists) on a small or hand-built graph with E = L(G) + c empty vertices, or None if that
    leaves no agent. random: every goal uniform over the vertices. adversarial: goals alternate between the two sides
    of the hardest passage."""
    empty = g["L"] + c
    n = g["n"] - empty
    if empty < 0 or n < 1:
        return None
    rng = random.Random(f"e197-{g['name']}-{c}-{stream}-{seed}")
    starts = rng.sample(range(g["n"]), n)
    sets = {"U": g["goalU"], "Z": g["goalZ"]}
    goals = []
    for v in starts:
        seq, prev = [], v
        if stream == "random":
            for i in range(GOALS):
                x = prev                       # differs from the previous goal, and the last one from the first
                while x == prev or (i == GOALS - 1 and x == seq[0]):
                    x = rng.randrange(g["n"])
                seq.append(x)
                prev = x
        else:
            here = g["side"][v] if g["side"][v] in sets else "U"
            for _ in range(GOALS):
                here = "Z" if here == "U" else "U"
                seq.append(rng.choice(sets[here]))
        goals.append(seq)
    return n, starts, goals


def write_instance(path, starts, goals):
    """Instance file of the simulator: one line per agent, start then goals."""
    with open(path, "w", newline="\n") as f:
        f.write("".join(f"{v} " + " ".join(map(str, q)) + "\n" for v, q in zip(starts, goals)))


def _scenario(rows, starts, goals):
    """MovingAI map text and scenario text; a scenario line holds the start and all goals as x y pairs."""
    h, w = len(rows), len(rows[0])
    lines = ["version 1"]
    for s, seq in zip(starts, goals):
        cols = [0, "map.map", w, h, s[1], s[0]]
        for g in seq:
            cols += [g[1], g[0]]
        lines.append("\t".join(map(str, cols)))
    return f"type octile\nheight {h}\nwidth {w}\nmap\n" + "".join(r + "\n" for r in rows), "\n".join(lines) + "\n"


def small_instance_as_grid(g, starts, goals):
    """The same instance for LaCAM and RHCR, which read only grids (graphs with an entry "cells")."""
    cells = [tuple(c) for c in g["cells"]]
    grid = [["@"] * (max(c for _, c in cells) + 1) for _ in range(max(r for r, _ in cells) + 1)]
    for r, c in cells:
        grid[r][c] = "."
    rows = ["".join(x) for x in grid]
    st, go = [cells[v] for v in starts], [[cells[x] for x in q] for q in goals]
    return (rows, *_scenario(rows, st, go), st, go)


def grid_instance(rows, agents, seed, n_goals):
    """Benchmark grids for LaCAM and RHCR: starts and goals uniform over the free cells (the simulator draws its own
    from the seed in the same way, so results are compared as means over seeds)."""
    free = [(r, c) for r, row in enumerate(rows) for c, ch in enumerate(row) if ch == "."]
    cell, comp = set(free), {}
    for label, s in enumerate(free):
        if s in comp:
            continue
        comp[s], stack = label, [s]
        while stack:
            r, c = stack.pop()
            for q in ((r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)):
                if q in cell and q not in comp:
                    comp[q] = label
                    stack.append(q)
    region = {}
    for s in free:
        region.setdefault(comp[s], []).append(s)
    rng = random.Random(f"e195-{agents}-{seed}-{len(free)}")
    starts, goals = rng.sample(free, agents), []
    for s in starts:
        pool, prev, seq = region[comp[s]], s, []
        for _ in range(n_goals):
            g = prev
            while g == prev:
                g = pool[rng.randrange(len(pool))]
            seq.append(g)
            prev = g
        goals.append(seq)
    return (*_scenario(rows, starts, goals), starts, goals)
