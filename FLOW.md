# System Flow

1. Warehouse map and tasks are created from a seed.
2. Free robots get tasks: CSP with backtracking (Smart) or nearest task (Greedy).
3. Each robot picks its next cell: MDP policy (Smart) or A* (Greedy).
4. A Smart robot waits if the next cell is occupied, and uses A* around others if stuck.
5. A robot may slip sideways; battery drops by 1 per move.
6. Reaching the item completes the task; reaching the home station recharges.
7. An added obstacle clears saved paths and policies, so routes are recalculated.
8. Results are shown on the grid, in graphs and in results.csv.
