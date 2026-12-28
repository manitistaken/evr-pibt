"""python3 -m unittest discover -s tests          (about ten seconds; needs build/sim)"""
import hashlib
import json
import os
import random
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, "scripts")]
import tables  # noqa: E402
from evr import graphs, instances, simulator  # noqa: E402
from evr.algorithm1 import Sim, TopAgent  # noqa: E402

G = graphs.small_graphs() + graphs.hand_built()


def simulate(g, c, stream, seed, method, steps, trace=False):
    n, starts, goals = instances.small_instance(g, c, stream, seed)
    with tempfile.TemporaryDirectory() as d:
        graphs.write_adj(f"{d}/g.adj", g["adj"])
        instances.write_instance(f"{d}/i.txt", starts, goals)
        r = simulator.run(method, n, seed, steps, graph=f"{d}/g.adj", instance=f"{d}/i.txt", trace=f"{d}/t" if trace else None)
        steps = None
        if trace:                                       # per step: top agent, positions, goals
            with open(f"{d}/t") as f:
                steps = [list(map(int, x.split())) for x in f]
        return n, r, steps


class Law(unittest.TestCase):
    def test_law_and_goal_sets(self):
        for g in G:
            self.assertEqual(graphs.law(g["adj"]), g["L"], g["name"])
            h = graphs.hardest_passage(g["adj"])
            self.assertEqual(h, {k: g[k] for k in h}, g["name"])

    def test_known_values(self):
        cycle = [[1, 3], [0, 2], [1, 3], [2, 0]]
        path = [[1], [0, 2], [1]]
        star = [[1, 2, 3], [0], [0], [0]]
        self.assertEqual([graphs.law(a) for a in (cycle, path, star)], [0, 2, 2])

    def test_instances_unchanged(self):
        h = hashlib.sha256()
        for g in G[::50]:
            for s in instances.STREAMS:
                h.update(json.dumps(instances.small_instance(g, 0, s, 3)).encode())
        self.assertEqual(h.hexdigest(), "c887bec8ee6e42b805fada89a574f146ee032eb7b86000c32fc7a08ae8ee29f9")


class Simulator(unittest.TestCase):
    def test_every_agent_reaches_goals(self):
        """No agent is left without a goal, and no internal check fails, with E >= L(G)."""
        for i in range(150):
            r = random.Random(i)
            g, c, s = r.choice(G), r.choice((0, 0, 1, 2)), r.choice(instances.STREAMS)
            if instances.small_instance(g, c, s, i):
                _, x, _ = simulate(g, c, s, i, "evr-pibt", 5000)
                self.assertEqual((x["never_served"], x["check_failures"]), (0, 0), (g["name"], c, s, i))

    def test_stored_results(self):
        """New runs give the stored rows of data/results/small_graphs.csv.gz exactly."""
        by_name = {g["name"]: g for g in G}
        for r in random.Random(1).sample(tables.rows("small_graphs.csv.gz"), 300):
            n, x, _ = simulate(by_name[r["graph"]], r["c"], r["goals"], r["seed"], r["method"], 5000)
            self.assertEqual((n, x["per_step"], x["never_served"], x["longest_wait"], min(x["agent_goals"])),
                             (r["agents"], r["goals_per_step"], r["agents_without_goal"], r["longest_wait"], r["fewest_goals"]), r)


class AlgorithmOne(unittest.TestCase):
    def test_same_moves_as_simulator(self):
        """At every step the plain Python version gets the simulator's positions and must plan the moves it then makes.
        One difference is known: while the way to J is cleared next to a cycle, two pushes can be equally short, and the
        two programs may take different ones. Both are legal; anything else fails this test."""
        in_round = different = 0
        for i in range(120):
            r = random.Random(f"moves-{i}")
            g, c, s = r.choice(G), r.choice((0, 0, 1, 2)), r.choice(instances.STREAMS)
            if not instances.small_instance(g, c, s, i):
                continue
            n, _, t = simulate(g, c, s, i, "evr-pibt", 400, trace=True)
            top, last = TopAgent(g["adj"]), None
            for now, then in zip(t, t[1:]):
                a, pos, goal, new = now[0], now[1:n + 1], now[n + 1:], then[1:n + 1]
                if a != last:
                    top.stage, last = None, a
                top.pos, top.agent_on = pos, {v: b for b, v in enumerate(pos)}
                moves = top.plan(a, goal[a])
                if moves is None:
                    continue
                in_round += 1
                if any(new[b] != v for b, v in moves.items()):
                    self.assertEqual((top.stage, top.round.loop), ("go", True), (g["name"], c, s, i))
                    different += 1
                    break                               # the round may go on differently from here
        self.assertGreater(in_round, 20000)
        self.assertLess(different / in_round, 0.001)

    def test_python_simulation(self):
        """The Python simulation serves every agent; Sim itself checks collisions and swaps at every step."""
        for i in range(25):
            r = random.Random(f"sim-{i}")
            g = r.choice([x for x in G if x["n"] <= 16])
            inst = instances.small_instance(g, 0, "random", i)
            if inst:
                s = Sim(g["adj"], inst[1], lambda a, v: r.choice([x for x in range(g["n"]) if x != v]), seed=i)
                for _ in range(1500):
                    s.step()
                self.assertGreater(min(s.reached), 0, g["name"])


class Paper(unittest.TestCase):
    def test_table_1(self):
        t, _ = tables.reachability()
        self.assertEqual(t["a"]["evr-pibt"], ["69 / 97", "0 / 0", "0 / 0", "0 / 0", "0 / 0"])
        self.assertEqual(t["a"]["pibt"], ["83 / 98", "73 / 95", "65 / 91", "56 / 85", "64 / 96"])
        self.assertEqual(t["a"]["lacam"], ["56 / 97", "15 / 64", "9 / 56", "5 / 43", "65 / 96"])
        self.assertEqual(t["a"]["rhcr"], ["93 / 99.5", "82 / 96", "73 / 82", "62 / 82", "70 / 97"])
        self.assertEqual(t["b"]["evr-pibt"], ["94 / 100", "0 / 0", "0 / 0", "0 / 0", "0 / 0"])
        self.assertEqual(t["b"]["pibt"], ["99 / 100", "94 / 99", "90 / 98", "84 / 96", "98 / 100"])
        self.assertEqual(t["b"]["lacam"], ["100 / 100", "44 / 80", "24 / 80", "20 / 60", "100 / 100"])
        self.assertEqual(t["b"]["rhcr"], ["100 / 100", "96 / 100", "96 / 88", "80 / 100", "100 / 100"])

    def test_table_2(self):
        t, _ = tables.throughput()
        self.assertEqual({m: " ".join(c) for m, c in t.items()}, {
            "warehouse-10-20-10-2-1": "0.0 18% 5.45 1.30+ 0.03*+ 5.45 70% 2.81 -- <0.01*+ 2.81",
            "maze-32-32-4": "3.8 13% 0.23+ 0.79 0.04+ 0.76 51% 0.17+ 0.18 0.01*+ 0.42",
            "room-64-64-8": "4.3 12% 1.44 1.62 0.03*+ 1.49 46% 0.76+ 1.02 <0.01*+ 1.33",
            "maze-32-32-2": "6.0 15% 0.28+ 0.47+ 0.08+ 1.25 60% 0.07+ 0.12+ <0.01* 0.86",
            "den312d": "9.0 12% 1.79 2.73 0.05*+ 2.35 49% 0.66+ 1.38 <0.01*+ 2.40",
            "random-32-32-20": "24.4 12% 0.14+ 1.09 4.22 3.57 49% 0.15+ 0.42+ 0.06*+ 5.49",
            "maze-128-128-1": "92.2 18% 0.08+ 0.17+ <0.01*+ 0.36 73% 0.02+ -- <0.01* 0.07"})


if __name__ == "__main__":
    unittest.main()
