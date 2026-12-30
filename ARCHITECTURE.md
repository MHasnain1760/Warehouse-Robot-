# Architecture

```mermaid
flowchart TD
  A[Map and tasks] --> B[Task assignment: CSP]
  B --> C[Movement: MDP and A*]
  C --> D[Collision and battery checks]
  D --> E[Grid, graphs, CSV]
  D --> B
```

| Course concept | Code |
|---|---|
| Agents / PEAS | Robot, Warehouse |
| Informed search | astar |
| CSP | csp_assign |
| MDP | value_iteration |
