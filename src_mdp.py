from src.grid import H, W, MOVES, SLIP, free, move, sides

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
