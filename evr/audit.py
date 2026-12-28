"""Independent check of a baseline's log: every step is checked for legal moves, shared cells and swaps, and goals are
recounted from the goal lists, so no number in the paper relies on a planner's own count."""
import re

PAIR = re.compile(r"\((-?\d+),(-?\d+)\)")


def audit(log, rows, starts, goals, steps):
    """log: a file with lines "t:(x,y),(x,y),..." after a line "solution=". Goal lists repeat when used up."""
    free = {(r, c) for r, row in enumerate(rows) for c, ch in enumerate(row) if ch == "."}
    n = len(starts)
    fields, faults, prev, t_seen, inside = {}, {}, None, -1, False
    done, last, wait, windows = [0] * n, [0] * n, [0] * n, [0] * (steps // 250 + 1)

    def fault(k):
        faults[k] = faults.get(k, 0) + 1
    with open(log) as f:
        for line in f:
            line = line.strip()
            if line in ("goals=", "solution="):
                inside = line == "solution="
                continue
            m = re.match(r"(\d+):\(", line)
            if m is None:
                if "=" in line:
                    k, v = line.split("=", 1)
                    fields[k], inside = v, False
                continue
            if not inside:
                continue
            t, cur = int(m.group(1)), [(int(y), int(x)) for x, y in PAIR.findall(line)]
            if len(cur) != n:
                fault("wrong number of agents in a step")
                continue
            if t == 0:
                if cur != [tuple(s) for s in starts]:
                    fault("start differs from the scenario")
            else:
                if t != t_seen + 1:
                    fault("missing step")
                if len(set(cur)) != n:
                    fault("two agents on a cell")
                at = {p: a for a, p in enumerate(prev)}
                for a, (u, v) in enumerate(zip(prev, cur)):
                    if v not in free:
                        fault("agent on a wall")
                    if abs(u[0] - v[0]) + abs(u[1] - v[1]) > 1:
                        fault("jump")
                    b = at.get(v)
                    if u != v and b is not None and b != a and cur[b] == u:
                        fault("swap across an edge")
                    if v == tuple(goals[a][done[a] % len(goals[a])]):
                        done[a] += 1
                        wait[a] = max(wait[a], t - last[a])
                        last[a] = t
                        windows[(t - 1) // 250] += 1
            prev, t_seen = cur, t
    wait = [max(w, t_seen - x) for w, x in zip(wait, last)]
    return {"steps_seen": t_seen, "arrivals": sum(done), "per_step": sum(done) / max(1, t_seen), "faults": faults,
            "agent_goals": done, "windows": windows[:steps // 250], "never_served": done.count(0),
            "longest_wait": max(wait), "comp_time_ms": float(fields.get("comp_time", fields.get("comp_time_ms", -1)))}
