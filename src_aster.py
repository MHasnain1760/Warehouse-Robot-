import heapq

from src.grid import MOVES, move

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
