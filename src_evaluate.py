from src.simulator import Warehouse


def run(seed, **options):
    w = Warehouse(seed=seed, **options)
    while not w.finished():
        w.step()
    return w


def evaluate(n=30):
    for name, options in (("Greedy", {"smart": False}), ("Smart", {"smart": True})):
        runs = [run(seed, **options) for seed in range(n)]
        print(f"{name:14} tasks {sum(r.done for r in runs) / n:.1f}  "
              f"collisions {sum(r.collisions for r in runs) / n:.1f}  "
              f"steps {sum(r.ticks for r in runs) / n:.1f}")


if __name__ == "__main__":
    evaluate()
