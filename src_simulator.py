import random
import time

from src.assign import Robot, Task, csp_assign, greedy_assign
from src.astar import astar
from src.grid import H, W, LAYOUT, MOVES, FULL, SLIP, free, move, sides
from src.mdp import value_iteration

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
