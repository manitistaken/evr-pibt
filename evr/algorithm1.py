"""Algorithm 1 of the paper in plain Python, for reading and for checking the C++ simulator.

TopAgent.plan() is the part of the top agent; Sim is a small lifelong simulator around it with PIBT for the others. It
is slow and meant for small graphs. tests/test_evr.py feeds TopAgent the positions of C++ runs and compares the moves.
The moves are the same except that, next to a cycle, the two may choose different pushes of equal length (about 1 in
7,000 steps of a round).

Reading order: Round, then TopAgent.plan() with go(), wait() and back(), then the functions they call. Empty vertex
routing is TopAgent.route(). Sim at the end adds PIBT and the guard for all other agents.
"""
import random
from collections import deque
from dataclasses import dataclass


def search(adj, start, ban=()):
    """Breadth-first search that avoids ban: every vertex it reaches, nearest first, with the vertex before it."""
    before, queue = {start: None}, deque([start])
    while queue:
        x = queue.popleft()
        for y in adj[x]:
            if y not in before and y not in ban:
                before[y] = x
                queue.append(y)
    return before


def distances(adj, start, ban=()):
    """{vertex: distance from start}, nearest first; its keys are the part of the graph that start can reach."""
    d = {}
    for v, u in search(adj, start, ban).items():
        d[v] = 0 if u is None else d[u] + 1
    return d


def path(adj, start, targets, ban=()):
    """The vertices of a shortest path from start to the nearest target, or None."""
    before = search(adj, start, ban)
    v = next((x for x in before if x in targets), None)
    out = []
    while v is not None:
        out.append(v)
        v = before[v]
    return out[::-1] or None


@dataclass
class Round:
    """The values fixed when a round starts, named as in the paper."""
    b: int         # vertex of the top agent when the round starts
    n0: int        # next vertex from b on the way to the goal
    J: int         # junction
    y: int         # parking vertex, a neighbour of J
    W: list        # way from b to J
    A: set         # the part of the graph behind n0, where the blocking agents stand
    P: set         # the part behind y
    O: set         # the other parts at J
    k: int         # blocking agents at the start
    p: int         # agents this round lets pass
    loop: bool     # P contains a second neighbour of J, so J and y lie on a cycle


class TopAgent:
    """The top agent and its round. Before each call of plan(), set pos and agent_on.

    pos         agent -> vertex
    agent_on    vertex -> agent, occupied vertices only, so "v in agent_on" means "an agent stands on v"
    dist[g][v]  distance from v to g
    tie_break   one fixed random number per vertex, used only to choose between equally good junctions
    stage       None (no round), "go", "wait" or "back"
    round       the current Round
    move        agent -> its vertex in the next step
    rotations   how often a full cycle had to rotate
    """

    def __init__(self, adj):
        self.adj, self.vertices = adj, set(range(len(adj)))
        self.dist = [distances(adj, v) for v in range(len(adj))]
        numbers = random.Random(188)                    # the same numbers as in the C++ code
        self.tie_break = [numbers.random() for _ in adj]
        self.stage, self.round, self.rotations = None, None, 0

    def empty(self, X):
        """E(X): the number of empty vertices in X."""
        return sum(v not in self.agent_on for v in X)

    def on_cycle(self, x):
        """True if two neighbours of x stay connected without x."""
        a = self.adj[x]
        return any(z in distances(self.adj, y, (x,)) for i, y in enumerate(a) for z in a[i + 1:])

    # ---- starting a round

    def blocking(self, b, goal):
        """n0, A and k = |R| - E(A) (Eq. 2). R holds the vertices from n0 to the goal or, if that comes first, to the end
        of the passage. The top agent can pass only when A has an empty vertex for each of them."""
        n0 = min(v for v in self.adj[b] if self.dist[goal][v] < self.dist[goal][b])
        A = set(distances(self.adj, n0, (b,)))
        if any(v in A for v in self.adj[b] if v != n0):
            return n0, A, 0                             # b and n0 lie on a cycle: no passage, nothing blocks
        R, behind = [n0], b
        while R[-1] != goal and len(self.adj[R[-1]]) == 2 and not self.on_cycle(R[-1]):
            left, right = self.adj[R[-1]]               # inside a passage: go on, away from the vertex behind
            ahead = right if left == behind else left
            behind = R[-1]
            R.append(ahead)
        return n0, A, max(0, len(R) - self.empty(A))

    def candidate(self, b, n0, A, k, J, y):
        """The round with junction J and parking vertex y, or None if it lets no agent pass (Eqs. 3 to 5)."""
        P = set(distances(self.adj, y, (J,)))
        if n0 in P or b in P:
            return None
        W = path(self.adj, b, {J}, A)
        O = self.vertices - P - {J} - set(distances(self.adj, n0 if J == b else b, (J,)))
        agents_on_W = sum(v in self.agent_on for v in W[1:])
        loop = sum(v in P for v in self.adj[J]) >= 2
        if loop:
            p = min(k, self.empty(P) + self.empty(O) - agents_on_W)
        elif J == b:
            p = min(k, self.empty(O)) if self.empty(P) else 0
        else:
            p = min(k, len(O), self.empty(P) + self.empty(O) - 1 - agents_on_W)
        return Round(b, n0, J, y, W, A, P, O, k, p, loop) if p >= 1 else None

    def pick(self, b, n0, A, k):
        """The round at the nearest junction with p >= 1, there with the largest p. None if there is none."""
        distance = distances(self.adj, b, A)
        rounds = [r for J in distance if len(self.adj[J]) >= 3 for y in self.adj[J] if y not in A
                  for r in [self.candidate(b, n0, A, k, J, y)] if r]
        return min(rounds, default=None,
                   key=lambda r: (distance[r.J], -r.p, self.tie_break[r.J], self.tie_break[r.y]))

    # ---- moving agents

    def route(self, u, top, *targets):
        """Empty vertex routing (Route in the paper): brings an empty vertex to u, so that u becomes free.

        It takes a shortest path from u to an empty vertex, looked for in the first set of targets, then in the next.
        The agents on this path, up to its first empty vertex, move one step along it. The empty vertex thereby
        travels the other way, to u. If no path exists, the full cycle through u and the top agent rotates."""
        x = self.pos[top]
        distance = distances(self.adj, u, (x,))
        for X in targets:
            reachable = [v for v in X if v in distance and v not in self.agent_on]
            if reachable:
                nearest = min(reachable, key=lambda v: (distance[v], v))
                way = path(self.adj, u, {nearest}, (x,))
                for v, ahead in zip(way, way[1:]):
                    if v not in self.agent_on:
                        break
                    self.move[self.agent_on[v]] = ahead
                return
        way = path(self.adj, u, {v for v in self.adj[x] if v != u}, (x,))
        assert way and all(v in self.agent_on for v in way), "Route: no path and no full cycle"
        for v, ahead in zip(way, way[1:] + [x]):
            self.move[self.agent_on[v]] = ahead
        self.move[top] = u
        self.rotations += 1

    def follow(self, v, top):
        """The agents standing directly behind v on W move one vertex toward J. True if they reach back to b."""
        W = self.round.W
        for j in range(W.index(v) - 1, -1, -1):
            if W[j] not in self.agent_on or W[j] == self.pos[top]:
                return False
            self.move[self.agent_on[W[j]]] = W[j + 1]
        return True

    # ---- the round

    def plan(self, top, goal):
        """The moves {agent: next vertex} of the top agent's round in this step, or None if no round runs. Then the
        top agent moves by PIBT like all others."""
        self.move = {}
        x = self.pos[top]
        if self.stage is None:
            n0, A, k = self.blocking(x, goal)
            self.round = self.pick(x, n0, A, k) if n0 in self.agent_on and k >= 1 else None
            if self.round is None:
                return None
            self.stage = "go"
        r = self.round
        k_now = self.blocking(r.b, goal)[2] if r.b != goal else 0
        passed = r.k - k_now
        if self.stage == "go" and x == r.y:
            self.stage = "wait"
        if self.stage == "wait" and self.empty(r.W) == len(r.W) and (k_now == 0 or passed >= r.p):
            self.stage = "back"
        self.move[top] = x
        {"go": self.go, "wait": self.wait, "back": self.back}[self.stage](top, x, passed)
        if self.stage == "back" and self.move[top] == r.b:
            self.stage = None
        return self.move

    def go(self, top, x, passed):
        """The top agent walks along W to J and parks on y. Agents in its way are pushed into P or O."""
        r, agent_on = self.round, self.agent_on
        ahead = ([] if x == r.J else r.W[r.W.index(x) + 1:]) + [r.y]
        O_needs_space = not r.loop and r.J != r.b and self.empty(r.O) < r.p     # p agents must fit into O later
        in_the_way = [v for v in ahead if v in agent_on]
        if in_the_way:
            self.route(r.y if r.y in agent_on else in_the_way[0], top, r.P - {r.y}, r.O)
        elif not (O_needs_space and ahead[0] == r.J):
            self.move[top] = ahead[0]
            if self.follow(x, top) and r.n0 in agent_on and passed < r.p:
                self.move[agent_on[r.n0]] = r.b
        if O_needs_space and r.J in ahead and r.J not in agent_on and self.empty(r.P - {r.y}):
            # J is free: the agent of O nearest to J moves toward J, which leaves an empty vertex in O
            way = path(self.adj, r.J, {v for v in r.O if v in agent_on}, self.vertices - r.O - {r.J})
            start, end = way[-1], way[-2]
            used = {v for a, new in self.move.items() if new != self.pos[a] for v in (self.pos[a], new)}
            if not used & {start, end}:
                self.move[agent_on[start]] = end

    def wait(self, top, x, passed):
        """The top agent stands on y while agents of A pass over J into O or P."""
        r, agent_on = self.round, self.agent_on
        on_W = [v for v in r.W if v in agent_on]
        if r.J in agent_on:                             # the agent on J makes room, the ones behind it move up
            before = self.rotations
            self.route(r.J, top, r.P | r.O)
            if self.rotations > before:
                self.stage = "back"                     # the rotation has put the top agent on J
            else:
                self.follow(r.J, top)
        elif on_W:                                      # the agents on W move toward J
            first = on_W[-1]
            self.move[agent_on[first]] = r.W[r.W.index(first) + 1]
            self.follow(first, top)
        else:                                           # the nearest agent of A moves toward b
            way = path(self.adj, r.b, {v for v in r.A if v in agent_on}, self.vertices - r.A - {r.b})
            self.move[agent_on[way[-1]]] = way[-2]

    def back(self, top, x, passed):
        """The top agent walks back to b and pushes agents in its way ahead of it."""
        r = self.round
        ahead = r.J if x == r.y else r.W[r.W.index(x) - 1]
        if ahead in self.agent_on:
            self.route(ahead, top, self.vertices)
        self.move[top] = ahead


class Sim:
    """Lifelong simulation: the agent with the highest priority is the top agent, all others move by PIBT.

    priority    steps since the agent's last goal, plus a random fraction that breaks ties
    move        agent -> its vertex in the next step, None while not planned
    """

    def __init__(self, adj, starts, new_goal, seed=0):
        """new_goal(agent, vertex) gives the agent's next goal (different from vertex)."""
        self.adj, self.n, self.random, self.new_goal = adj, len(starts), random.Random(seed), new_goal
        self.pos, self.top = list(starts), TopAgent(adj)
        self.goal = [new_goal(a, v) for a, v in enumerate(starts)]
        self.priority = [self.random.random() for _ in starts]
        self.reached = [0] * self.n

    def closed(self, m, v):
        """During a round the other agents may not enter W, J or y, and an agent on J waits."""
        if self.top.stage is None or v == self.pos[m]:
            return False
        r = self.top.round
        return v in r.W or v == r.y or self.pos[m] == r.J

    def pibt(self, a, pusher=None):
        """Moves agent a, first pushing away an agent in its way. False if a has to stay."""
        C = [*self.adj[self.pos[a]], self.pos[a]]
        self.random.shuffle(C)
        C.sort(key=lambda v: self.top.dist[self.goal[a]][v])
        for v in C:
            if v in self.move or (pusher is not None and v == self.pos[pusher]) or self.closed(a, v):
                continue
            m = self.agent_on.get(v)
            if m is not None and m != a and self.move[m] == self.pos[a]:
                continue                                # would be a swap
            self.move[a] = v
            if m is not None and m != a and self.move[m] is None and not self.pibt(m, a):
                continue
            return True
        self.move[a] = self.pos[a]
        return False

    def step(self):
        """One step for all agents: the top agent plans first, the others follow in order of priority."""
        self.agent_on = {v: a for a, v in enumerate(self.pos)}
        self.move = [None] * self.n
        order = sorted(range(self.n), key=lambda a: -self.priority[a])
        self.top.pos, self.top.agent_on = self.pos, self.agent_on
        for a, v in (self.top.plan(order[0], self.goal[order[0]]) or {}).items():
            self.move[a] = v
        for a in order:
            if self.move[a] is None:
                self.pibt(a)
        assert len(set(self.move)) == self.n, "two agents on a vertex"
        for a, v in enumerate(self.move):
            assert v == self.pos[a] or v in self.adj[self.pos[a]], "move without an edge"
            m = self.agent_on.get(v)
            assert m in (None, a) or self.move[m] != self.pos[a], "swap"
        self.pos = self.move
        for a in range(self.n):
            self.priority[a] += 1
            if self.pos[a] == self.goal[a]:
                self.reached[a] += 1
                self.goal[a], self.priority[a] = self.new_goal(a, self.pos[a]), self.priority[a] % 1
