 
#  1. Warehouse (environment)


import heapq, random, time
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle

# . path   # shelf   X new obstacle   digits = charging stations
LAYOUT = ["..............",
          ".##.##..##.##.",
          ".##.##..##.##.",
          "..............",
          ".##.##..##.##.",
          ".##.##..##.##.",
          "..............",
          ".##.##..##.##.",
          "..............",
          "1...2....3...4"]
H, W = len(LAYOUT), len(LAYOUT[0])
MOVES = [(-1, 0), (1, 0), (0, -1), (0, 1)]
FULL, SLIP = 120, 0.1

def free(grid, c):
    return 0 <= c[0] < H and 0 <= c[1] < W and grid[c[0]][c[1]] not in "#X"

def move(grid, c, d):
    n = (c[0] + d[0], c[1] + d[1])
    return n if free(grid, n) else c

def sides(d):
    return [(d[1], d[0]), (-d[1], -d[0])]

 
#  2. A* search (informed search)


def astar(grid, start, goal, blocked=()):
    h = lambda c: abs(c[0] - goal[0]) + abs(c[1] - goal[1])
    frontier, parent, cost = [(h(start), 0, start)], {start: None}, {start: 0}
    while frontier:
        _, g, cell = heapq.heappop(frontier)
        if cell == goal:
            path = []
            while cell is not None:
                path.append(cell)
                cell = parent[cell]
            return path[::-1]
        for d in MOVES:
            n = move(grid, cell, d)
            if n != cell and n not in blocked and g + 1 < cost.get(n, 10**9):
                cost[n], parent[n] = g + 1, cell
                heapq.heappush(frontier, (g + 1 + h(n), g + 1, n))
    return None

 
#  3. MDP: value iteration (the robot sometimes slips)


def value_iteration(grid, goal):
    cells = [(r, c) for r in range(H) for c in range(W) if free(grid, (r, c))]
    V = {s: 0.0 if s == goal else -100.0 for s in cells}
    def q(s, d):
        a, b = sides(d)
        return -1 + ((1 - SLIP) * V[move(grid, s, d)]
                     + SLIP / 2 * V[move(grid, s, a)] + SLIP / 2 * V[move(grid, s, b)])
    for _ in range(300):
        delta = 0
        for s in cells:
            if s != goal:
                best = max(q(s, d) for d in MOVES)
                delta = max(delta, abs(best - V[s]))
                V[s] = best
        if delta < 0.01:
            break
    return {s: move(grid, s, max(MOVES, key=lambda d: q(s, d))) for s in cells if s != goal}

 
#  4. Robot, Task and CSP task assignment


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

 
#  5. Simulator


class Warehouse:
    def __init__(self, smart=True, seed=1, n_tasks=24, n_robots=4, use_mdp=True):
        self.use_mdp, self.auto_block, self.blocks = use_mdp, False, 0
        self.smart, self.rng = smart, random.Random(seed)
        self.grid = list(LAYOUT)
        homes = {ch: (r, c) for r, row in enumerate(LAYOUT) for c, ch in enumerate(row) if ch.isdigit()}
        self.robots = [Robot(int(k), homes[k]) for k in sorted(homes)[:n_robots]]
        spots = [(r, c) for r in range(H - 1) for c in range(W) if LAYOUT[r][c] == "."]
        self.tasks = [Task(c, self.rng.random() < 0.2) for c in self.rng.sample(spots, n_tasks)]
        self.total, self.done, self.collisions, self.ticks = n_tasks, 0, 0, 0
        self.policies, self.distances, self.log = {}, {}, []
        self.visits, self.history, self.start = {}, [(0, 0, 0)], None

    def dist(self, a, b):
        if (a, b) not in self.distances:
            p = astar(self.grid, a, b)
            self.distances[a, b] = len(p) - 1 if p else 10**6
        return self.distances[a, b]

    def goal(self, r):
        return r.task.cell if r.task else r.home

    def policy(self, goal):
        if goal not in self.policies:
            self.policies[goal] = value_iteration(self.grid, goal)
        return self.policies[goal]

    def path(self, r):
        """The robot's planned path, for display."""
        cell, goal, path = r.pos, self.goal(r), [r.pos]
        while cell != goal and len(path) < H * W:
            cell = self.policy(goal)[cell]
            path.append(cell)
        return path

    def add_obstacle(self, cell):
        used = [r.pos for r in self.robots] + [r.home for r in self.robots]
        used += [t.cell for t in self.tasks] + [r.task.cell for r in self.robots if r.task]
        if not free(self.grid, cell) or cell in used:
            return False
        old = self.grid[cell[0]]
        self.grid[cell[0]] = old[:cell[1]] + "X" + old[cell[1] + 1:]
        if any(astar(self.grid, self.robots[0].home, c) is None for c in used):
            self.grid[cell[0]] = old  # this would block the path completely
            return False
        self.policies.clear()
        self.distances.clear()
        self.log.append(f"Obstacle added at {cell}, paths recalculated")
        return True

    def remove_obstacle(self, cell):
        r, c = cell
        if not (0 <= r < H and 0 <= c < W) or self.grid[r][c] != "X":
            return False
        self.grid[r] = self.grid[r][:c] + "." + self.grid[r][c + 1:]
        self.policies.clear()
        self.distances.clear()
        self.log.append(f"Obstacle removed from {cell}")
        return True

    def add_task(self, cell, urgent):
        """Your own order."""
        taken = [t.cell for t in self.tasks] + [r.task.cell for r in self.robots if r.task]
        if not free(self.grid, cell) or cell in taken or LAYOUT[cell[0]][cell[1]] != ".":
            return False
        self.tasks.append(Task(cell, urgent))
        self.total += 1
        self.log.append(f"New order {cell}" + (" URGENT" if urgent else ""))
        return True

    def block_a_path(self):
        """Put an obstacle in the middle of a robot's path."""
        for r in self.robots:
            path = self.path(r)
            for cell in path[len(path) // 2:-1] + path[1:len(path) // 2]:
                if self.add_obstacle(cell):
                    return True
        return False

    def assign(self):
        idle = [r for r in self.robots if not r.task and r.battery > 0]
        if idle and self.tasks:
            fn = csp_assign if self.smart else greedy_assign
            for r, t in fn(idle, self.tasks, self.dist):
                r.task = t
                self.tasks.remove(t)
                why = f"distance {self.dist(r.pos, t.cell)}, battery {100 * r.battery // FULL}%"
                self.log.append(f"R{r.id}: {'URGENT ' if t.urgent else ''}{t.cell} ({why})")

    def next_cell(self, r):
        goal = self.goal(r)
        if not self.smart:
            return astar(self.grid, r.pos, goal)[1]
        if r.waited >= 2:  # stuck: find a new path around other robots
            others = {o.pos for o in self.robots if o is not r}
            path = astar(self.grid, r.pos, goal, others)
            if path and r.waited < 5:
                return path[1]
            near = [move(self.grid, r.pos, d) for d in MOVES]
            return self.rng.choice([n for n in near if n not in others] or [r.pos])
        if not self.use_mdp:
            return astar(self.grid, r.pos, goal)[1]
        return self.policy(goal)[r.pos]

    def step(self):
        self.start = self.start or time.time()
        self.ticks += 1
        if self.auto_block and self.ticks % 6 == 0 and self.blocks < 6:
            self.blocks += bool(self.block_a_path())
        self.assign()
        for r in self.robots:
            if r.battery > 0 and r.pos != self.goal(r):
                self.move_robot(r)
            if r.task and r.pos == r.task.cell:
                self.done += 1
                self.log.append(f"R{r.id} completed task {r.task.cell}")
                r.task = None
            elif r.pos == r.home and not r.task:
                r.battery = FULL
            self.visits[r.pos] = self.visits.get(r.pos, 0) + 1
        self.history.append((self.ticks, self.done, self.collisions))

    def move_robot(self, r):
        target = self.next_cell(r)
        others = {o.pos for o in self.robots if o is not r}
        if self.smart and target in others:  # stop before a collision
            r.waited += 1
            return
        d = (target[0] - r.pos[0], target[1] - r.pos[1])
        if d in MOVES and self.rng.random() < SLIP:
            target = move(self.grid, r.pos, self.rng.choice(sides(d)))
        if target in others:
            self.collisions += 1
            r.waited += 1
        elif target != r.pos:
            r.pos, r.waited = target, 0
            r.battery -= 1
        else:
            r.waited += 1

    def finished(self):
        return self.done == self.total or self.ticks >= 600 or all(r.battery <= 0 for r in self.robots)

 
#  6. Visualization


COLORS = ["#e63946", "#1d70b8", "#2a9d55", "#8e44ad"]

def draw(sim):
    fig, (ax, side) = plt.subplots(1, 2, figsize=(10, 5.2), gridspec_kw={"width_ratios": [2.4, 1]})
    for r in range(H):
        for c in range(W):
            color = {"#": "#8d6e63", "X": "#d00000"}.get(sim.grid[r][c], "#f1f1f1")
            if LAYOUT[r][c].isdigit():
                color = "#ffe066"
            ax.add_patch(Rectangle((c, r), 0.95, 0.95, color=color))
    for t in sim.tasks + [r.task for r in sim.robots if r.task]:
        ax.add_patch(Rectangle((t.cell[1] + .28, t.cell[0] + .28), .4, .4,
                               color="#ff8c00" if t.urgent else "#b08968"))
    for i, r in enumerate(sim.robots):
        path, shift = sim.path(r), (i - 1.5) * 0.08
        ax.plot([p[1] + .47 + shift for p in path], [p[0] + .47 + shift for p in path],
                "--", color=COLORS[i], lw=2.5)
        center = (r.pos[1] + .47, r.pos[0] + .47)
        ax.add_patch(Circle(center, .38, color=COLORS[i], zorder=3))
        ax.text(*center, str(r.id), color="white", ha="center", va="center", weight="bold", zorder=4)
    ax.set_xlim(0, W); ax.set_ylim(H, 0); ax.set_aspect("equal")
    ax.set_xticks([c + .47 for c in range(W)], range(W))
    ax.set_yticks([r + .47 for r in range(H)], range(H))
    ax.set_title(f"{'SMART' if sim.smart else 'GREEDY'}  |  Tasks {sim.done}/{sim.total}"
                 f"  |  Collisions {sim.collisions}  |  Time {sim.ticks}", weight="bold")
    side.axis("off")
    for i, r in enumerate(sim.robots):
        y = 0.95 - i * 0.12
        job = f"task {r.task.cell}" if r.task else "free"
        side.text(0, y, f"Robot {r.id}: {job}", color=COLORS[i], weight="bold")
        side.add_patch(Rectangle((0, y - .055), .8 * max(r.battery, 0) / FULL, .03, color=COLORS[i]))
        side.text(.83, y - .05, f"{100 * r.battery // FULL}%")
    side.text(0, .42, "Events", weight="bold")
    side.text(0, .39, "\n".join(sim.log[-8:]), va="top", fontsize=9)
    secs = time.time() - sim.start if sim.start else 0
    side.text(0, .48, f"Clock time: {secs:.0f} sec", fontsize=9)
    plt.tight_layout()
    plt.show()
    live_graph(sim)

RECORD = {}  # Last round of Smart and Greedy

def live_graph(sim):
    RECORD["Smart" if sim.smart else "Greedy"] = sim.history
    fig, axes = plt.subplots(1, 2, figsize=(10, 2.6))
    for k, (ax, title) in enumerate(zip(axes, ["Tasks completed", "Collisions"]), 1):
        for name, color in (("Greedy", "gray"), ("Smart", "#2a9d55")):
            if name in RECORD:
                ax.plot([h[0] for h in RECORD[name]], [h[k] for h in RECORD[name]],
                        color=color, lw=2, label=name)
        ax.set_title(title)
        ax.set_xlabel("steps")
        ax.legend()
    plt.tight_layout()
    plt.show()

 
#  7. Controls (run the project from here)


import ipywidgets as widgets
from IPython.display import display, clear_output

sim, screen = Warehouse(), widgets.Output()

def refresh():
    with screen:
        clear_output(wait=True)
        draw(sim)

def on_tick(change):
    if not sim.finished():
        sim.step()
        refresh()

play = widgets.Play(min=0, max=100000, interval=900)
play.observe(on_tick, names="value")
mode = widgets.ToggleButtons(options=["Smart", "Greedy"])
count = widgets.Dropdown(options=[2, 3, 4], value=4, description="Robots", layout={"width": "160px"})
row = widgets.BoundedIntText(description="Row", max=H - 1, layout={"width": "150px"})
col = widgets.BoundedIntText(description="Column", max=W - 1, layout={"width": "150px"})
urgent = widgets.Checkbox(description="Urgent", indent=False, layout={"width": "90px"})

slip = widgets.FloatSlider(value=0.1, min=0, max=0.4, step=0.05, description="Slip chance")
auto = widgets.Checkbox(description="Random obstacles", indent=False)

def set_slip(change):
    global SLIP
    SLIP = change["new"]
    sim.policies.clear()

slip.observe(set_slip, names="value")
auto.observe(lambda c: setattr(sim, "auto_block", c["new"]), names="value")

def button(text, action):
    b = widgets.Button(description=text, layout={"width": "170px"})
    def click(_):
        action()
        refresh()
    b.on_click(click)
    return b

def steps(n):
    for _ in range(n):
        if sim.finished():
            break
        sim.step()
        refresh()
        time.sleep(0.3)

def reset():
    global sim
    sim = Warehouse(mode.value == "Smart", n_robots=count.value)
    sim.auto_block = auto.value

def check(ok):
    if not ok:
        sim.log.append("This cannot be done at this cell")

here = lambda: (row.value, col.value)
display(widgets.VBox([
    widgets.HBox([button("One step", lambda: steps(1)), button("Run 10 steps", lambda: steps(10)),
                  button("Run all steps", lambda: steps(600))]),
    widgets.HBox([mode, count, button("Restart", reset)]),
    widgets.HBox([row, col, urgent]),
    widgets.HBox([button("Add obstacle", lambda: check(sim.add_obstacle(here()))),
                  button("Remove obstacle", lambda: check(sim.remove_obstacle(here()))),
                  button("New order", lambda: check(sim.add_task(here(), urgent.value))),
                  button("Block a path", lambda: sim.block_a_path())]),
    widgets.HBox([slip, auto]),
    screen]))
refresh()

 
#  8. Greedy vs Smart (30 different task sets)


def evaluate(n=30):
    results = {}
    for name, smart in (("Greedy", False), ("Smart", True)):
        runs = []
        for seed in range(n):
            s = Warehouse(smart, seed)
            while not s.finished():
                s.step()
            runs.append(s)
        results[name] = [sum(getattr(s, k) for s in runs) / n for k in ("done", "collisions", "ticks")]
    fig, axes = plt.subplots(1, 3, figsize=(12, 3.5))
    for i, (ax, title) in enumerate(zip(axes, ["Tasks completed", "Collision attempts", "Time (ticks)"])):
        bars = ax.bar(results.keys(), [v[i] for v in results.values()], color=["#999999", "#2a9d55"])
        ax.bar_label(bars, fmt="%.1f")
        ax.set_title(title)
    plt.tight_layout()
    plt.show()
    print(results)

evaluate()

 
#  9. Comparison of 2, 3 and 4 robots


def robots_comparison(n=15):
    times = []
    for k in (2, 3, 4):
        total = 0
        for seed in range(n):
            s = Warehouse(True, seed, n_robots=k)
            while not s.finished():
                s.step()
            total += s.ticks
        times.append(total / n)
    plt.figure(figsize=(5, 3))
    bars = plt.bar(["2 robots", "3 robots", "4 robots"], times, color="#1d70b8")
    plt.bar_label(bars, fmt="%.1f")
    plt.title("Steps to finish all work (Smart)")
    plt.show()
    print(times)

robots_comparison()

 
#  10. Heatmap: where robots travelled the most


def heatmap(n=15):
    heat = [[0] * W for _ in range(H)]
    for seed in range(n):
        s = Warehouse(True, seed)
        while not s.finished():
            s.step()
        for (r, c), v in s.visits.items():
            heat[r][c] += v
    plt.figure(figsize=(7, 4.5))
    plt.imshow(heat, cmap="YlOrRd")
    plt.colorbar(label="visits")
    plt.title("Robot traffic")
    plt.show()

heatmap()

 
#  11. Ablation: with MDP and without MDP (A* only)


def ablation(n=10):
    global SLIP
    old = SLIP
    print("Slip | Planner | Steps | Collisions")
    for p in (0.1, 0.3):
        SLIP = p
        for name, use in (("A*", False), ("MDP", True)):
            runs = []
            for seed in range(n):
                w = Warehouse(True, seed, use_mdp=use)
                while not w.finished():
                    w.step()
                runs.append(w)
            print(f"{p:>8} | {name:>7} | {sum(w.ticks for w in runs)/n:5.1f} | {sum(w.collisions for w in runs)/n:.1f}")
    SLIP = old

ablation()

 
#  12. Tests


def run_tests():
    w = Warehouse(seed=3)
    assert astar(w.grid, (0, 0), (0, 5)) is not None
    assert not w.add_obstacle((1, 1)), "an obstacle must not be placed on a shelf"
    low = Robot(9, (9, 0)); low.battery = 3
    assert csp_assign([low], [Task((0, 13), False)], w.dist) == []
    while not w.finished():
        w.step()
        assert len({r.pos for r in w.robots}) == len(w.robots), "two robots in one cell"
    print("All tests passed")

run_tests()

 
#  13. Save results to a CSV file


import csv

def save_csv(n=30):
    with open("results.csv", "w", newline="") as f:
        out = csv.writer(f)
        out.writerow(["seed", "mode", "tasks", "collisions", "steps"])
        for seed in range(n):
            for name, smart in (("Greedy", False), ("Smart", True)):
                w = Warehouse(smart, seed)
                while not w.finished():
                    w.step()
                out.writerow([seed, name, w.done, w.collisions, w.ticks])
    print("results.csv created (see the folder icon on the left)")

save_csv()


import time
if "old_draw" not in globals():
    old_draw = draw

def draw(sim):
    if not hasattr(sim, "record"):
        sim.start, sim.record = None, []
    if sim.ticks > 0 and sim.start is None:
        sim.start = time.time()
    if sim.start is not None:
        while len(sim.record) < sim.done:
            sim.record.append((sim.ticks, time.time() - sim.start))
        print(f"Tasks: {sim.done}   Time: {time.time() - sim.start:.1f} sec")
        for i, (step, sec) in list(enumerate(sim.record, 1))[-5:]:
            print(f"  Task {i}: step {step}, {sec:.1f} sec")
    old_draw(sim)

refresh()


if "time_draw" not in globals():
    time_draw = draw
hist = {}

def draw(sim):
    time_draw(sim)
    data = hist.setdefault(sim.smart, {})
    if sim.ticks == 0:
        data.clear()
    data[sim.ticks] = (sim.done, sim.collisions)
    fig, axes = plt.subplots(1, 2, figsize=(9, 3))
    for k, (ax, title) in enumerate(zip(axes, ["Tasks", "Collisions"])):
        for smart, name, color in [(False, "Greedy", "gray"), (True, "Smart", "green")]:
            d = hist.get(smart, {})
            ax.plot(list(d), [v[k] for v in d.values()], ".-", color=color, label=name)
        ax.set_title(title)
        ax.set_xlabel("steps")
        ax.legend()
    plt.tight_layout()
    plt.show()

refresh()


import time
import matplotlib.pyplot as plt
from IPython.display import clear_output

OBSTACLE = (3, 2)   # any cell you choose (Row, Column)
sims = {"Smart": Warehouse(True, 1), "Greedy": Warehouse(False, 1)}
data = {name: [(0, 0)] for name in sims}
ticks = 0

while not all(s.finished() for s in sims.values()):
    ticks += 1
    for name, s in sims.items():
        if not s.finished():
            if ticks == 5:
                s.add_obstacle(OBSTACLE)
            s.step()
            data[name].append((s.ticks, s.done))
    clear_output(wait=True)
    plt.figure(figsize=(9, 4))
    for name, color in [("Smart", "green"), ("Greedy", "gray")]:
        x, y = zip(*data[name])
        plt.plot(x, y, ".-", color=color, label=f"{name}: {y[-1]} tasks")
    plt.xlabel("steps")
    plt.ylabel("tasks completed")
    plt.legend()
    plt.show()
    plt.close()
    time.sleep(0.2)


