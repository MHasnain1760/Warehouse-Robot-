import time

import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle

from src.grid import H, W, LAYOUT, FULL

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
