from src.simulator import Warehouse


def test_robots_never_share_a_cell():
    w = Warehouse(seed=3)
    while not w.finished():
        w.step()
        assert len({r.pos for r in w.robots}) == len(w.robots)
