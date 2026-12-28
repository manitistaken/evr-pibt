"""Graphs, passages and the reachability law L(G).

L(G) is the largest value of |s| + j(s) over the passages s of the graph (0 if there is none). A passage is a maximal
path of bridges whose inner vertices have degree two; |s| is its number of edges; j(s) counts the ends of s that are
junctions (degree at least three) and lie on no cycle. Every agent can reach every goal if at least L(G) vertices are
empty, and not otherwise.

    python -m evr.graphs MAP.map        print the law for one benchmark map
"""
import json
import os
import sys

DATA = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "data")

# the five hand-built graphs of the paper (Figure "hand-built graphs"), "." is a vertex
HAND_BUILT = {
    "room_deadend_corridor": ["....@@@@@@@@@@",
                              "....@@@@@@@@@@",
                              "..............",
                              "....@@@@@@@@@@"],
    "two_rooms_corridor": ["...@@@@@@@@...",
                           "..............",
                           "...@@@@@@@@..."],
    "junction_chain": ["...@@@.@@@.@@@.@@@...",
                       ".....................",
                       "...@@@.@@@.@@@.@@@..."],
    "comb": ["...@@@@@@@@@",
             "............",
             "...@@.@@.@@.",
             "@@@@@.@@.@@.",
             "@@@@@.@@.@@."],
    "corridor_T": ["...@@@@@@@@@@",
                   "...@@@@@@@@@.",
                   "...@@@@@@@@@.",
                   ".............",
                   "...@@@@@@@@@.",
                   "...@@@@@@@@@."],
}


def read_map(path):
    """Rows of a MovingAI .map file with "." for free cells and "@" for all others."""
    with open(path, encoding="utf-8") as f:
        lines = f.read().splitlines()
    first = next(i for i, x in enumerate(lines) if x.strip() == "map") + 1
    return ["".join("." if ch in ".GS" else "@" for ch in row) for row in lines[first:] if row]


def grid_graph(rows):
    """(adjacency lists, cells) of a 4-connected grid; cells are (row, column) in reading order."""
    cells = [(r, c) for r, row in enumerate(rows) for c, ch in enumerate(row) if ch == "."]
    ix = {rc: i for i, rc in enumerate(cells)}
    adj = [[ix[q] for q in ((r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)) if q in ix] for r, c in cells]
    return adj, cells


def largest_region(adj):
    """Adjacency lists of the largest connected part (agents are placed only there)."""
    seen, best = set(), []
    for s in range(len(adj)):
        if s in seen:
            continue
        part, stack = [s], [s]
        seen.add(s)
        while stack:
            for y in adj[stack.pop()]:
                if y not in seen:
                    seen.add(y)
                    part.append(y)
                    stack.append(y)
        if len(part) > len(best):
            best = part
    new = {v: i for i, v in enumerate(sorted(best))}
    return [[new[y] for y in adj[v]] for v in sorted(best)]


def bridges(adj):
    """Edges whose removal disconnects their ends, as a set of frozensets (depth-first search, low links)."""
    tin, low, out, timer = [-1] * len(adj), [0] * len(adj), set(), 0
    for root in range(len(adj)):
        if tin[root] >= 0:
            continue
        tin[root] = low[root] = timer
        timer += 1
        stack = [(root, -1, iter(adj[root]))]
        while stack:
            v, parent, it = stack[-1]
            w = next(it, None)
            if w is None:
                stack.pop()
                if parent >= 0:
                    low[parent] = min(low[parent], low[v])
                    if low[v] > tin[parent]:
                        out.add(frozenset((v, parent)))
            elif w != parent:
                if tin[w] >= 0:
                    low[v] = min(low[v], tin[w])
                else:
                    tin[w] = low[w] = timer
                    timer += 1
                    stack.append((w, v, iter(adj[w])))
    return out


def passages(adj):
    """(list of passages, each as its vertices in order; set of vertices on a cycle)."""
    B = bridges(adj)
    on_cycle = {u for u in range(len(adj)) for v in adj[u] if frozenset((u, v)) not in B}
    out, used = [], set()
    for u in range(len(adj)):
        for v in adj[u]:
            if frozenset((u, v)) not in B or frozenset((u, v)) in used:
                continue
            chain = [u, v]
            used.add(frozenset((u, v)))
            for side in (0, 1):                      # extend both ends while the end has degree two
                while True:
                    end, prev = (chain[-1], chain[-2]) if side == 0 else (chain[0], chain[1])
                    if len(adj[end]) != 2 or end in on_cycle:
                        break
                    nxt = next(y for y in adj[end] if y != prev)
                    used.add(frozenset((end, nxt)))
                    chain.insert(len(chain) if side == 0 else 0, nxt)
            out.append(chain)
    return out, on_cycle


def end_cost(adj, on_cycle, v):
    """1 if v is a junction that lies on no cycle, else 0 (v is an end of a passage)."""
    return 0 if len(adj[v]) == 1 or v in on_cycle else 1


def law(adj):
    """L(G)."""
    chains, on_cycle = passages(adj)
    return max((len(s) - 1 + end_cost(adj, on_cycle, s[0]) + end_cost(adj, on_cycle, s[-1]) for s in chains), default=0)


def hardest_passage(adj):
    """A passage with |s| + j(s) = L(G), and the goal sets of the adversarial goals: goals alternate between the two
    sides of the passage as in the proof of the lower bound."""
    chains, on_cycle = passages(adj)
    s = max(chains, key=lambda c: len(c) - 1 + end_cost(adj, on_cycle, c[0]) + end_cost(adj, on_cycle, c[-1]))

    def side(root, cut):
        seen, stack = {root}, [root]
        while stack:
            x = stack.pop()
            for y in adj[x]:
                if {x, y} != cut and y not in seen:
                    seen.add(y)
                    stack.append(y)
        return seen
    U, Z = side(s[0], {s[0], s[1]}), side(s[-1], {s[-2], s[-1]})
    return {"passage": s, "side": ["U" if v in U else "Z" if v in Z else "P" for v in range(len(adj))],
            "goalU": sorted(U - {s[0]}) if end_cost(adj, on_cycle, s[0]) else [s[0]],
            "goalZ": sorted(Z - {s[-1]}) if end_cost(adj, on_cycle, s[-1]) else [s[-1]]}


def hand_built():
    out = []
    for name, rows in HAND_BUILT.items():
        adj, cells = grid_graph(rows)
        out.append({"name": name, "family": "hand-built", "n": len(adj), "adj": adj, "L": law(adj),
                    **hardest_passage(adj), "cells": [list(c) for c in cells]})
    return out


def small_graphs():
    """The 889 small graphs (236 graphs and 653 trees) with their law, hardest passage and goal sets."""
    with open(os.path.join(DATA, "graphs", "small_graphs.json"), encoding="utf-8") as f:
        return json.load(f)


def write_adj(path, adj):
    """Graph file of the simulator: number of vertices, then one line of neighbours per vertex."""
    with open(path, "w", newline="\n") as f:
        f.write(f"{len(adj)}\n" + "".join(" ".join(map(str, a)) + "\n" for a in adj))


def write_rows(path, rows):
    with open(path, "w", newline="\n") as f:
        f.write("\n".join(rows) + "\n")


if __name__ == "__main__":
    A = largest_region(grid_graph(read_map(sys.argv[1]))[0])
    print(f"|V| = {len(A)}, L(G) = {law(A)}: every agent can reach every goal with up to {len(A) - law(A)} agents")
