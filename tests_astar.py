from src.astar import astar
from src.grid import LAYOUT


def test_path_found():
    path = astar(list(LAYOUT), (0, 0), (0, 5))
    assert path[0] == (0, 0) and path[-1] == (0, 5) and len(path) == 6


def test_blocked_goal():
    assert astar(list(LAYOUT), (0, 0), (0, 5), blocked={(0, 5)}) is None
