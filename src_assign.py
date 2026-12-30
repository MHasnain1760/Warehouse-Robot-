from src.grid import FULL

class Task:
    def __init__(self, cell, urgent):
        self.cell, self.urgent = cell, urgent

class Robot:
    def __init__(self, i, home):
        self.id, self.home, self.pos = i, home, home
        self.battery, self.task, self.waited = FULL, None, 0

def csp_assign(robots, tasks, dist):
    """Constraints: one task goes to only one robot; battery must cover the task and the return."""
    options = []
    for r in robots:
        ok = [t for t in tasks if dist(r.pos, t.cell) + dist(t.cell, r.home) + 10 <= r.battery]
        ok.sort(key=lambda t: (not t.urgent, dist(r.pos, t.cell)))
        options.append(ok[:5])
    best = [(-1, 0), []]
    def backtrack(i, used, chosen, score, cost):
        if i == len(robots):
            if (score, -cost) > best[0]:
                best[0], best[1] = (score, -cost), list(chosen)
            return
        for t in options[i]:
            if t not in used:
                backtrack(i + 1, used | {t}, chosen + [(robots[i], t)],
                          score + (100 if t.urgent else 50), cost + dist(robots[i].pos, t.cell))
        backtrack(i + 1, used, chosen, score, cost)
    backtrack(0, set(), [], 0, 0)
    return best[1]

def greedy_assign(robots, tasks, dist):
    """Baseline: each robot takes the nearest task and ignores battery."""
    left, chosen = list(tasks), []
    for r in robots:
        if left:
            t = min(left, key=lambda t: dist(r.pos, t.cell))
            chosen.append((r, t))
            left.remove(t)
    return chosen
