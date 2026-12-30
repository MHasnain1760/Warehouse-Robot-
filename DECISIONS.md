# Design Decisions

| Decision | Reason | Alternative | Trade-off |
|---|---|---|---|
| Grid simulation | Easy to test and explain | Real robot | Less realistic |
| A* with Manhattan distance | Shortest path on a 4-way grid | BFS | Needs a heuristic |
| Backtracking for tasks | Simple CSP with clear rules | OR-Tools | Slower with many robots |
| MDP value iteration | Models slipping | A* replanning only | Slower, not better in our test |
| Notebook UI | Visual demo in Colab | Pygame | Works only in a notebook |
