from src.assign import Robot, Task, csp_assign


def dist(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def test_low_battery_gets_no_task():
    robot = Robot(1, (9, 0))
    robot.battery = 3
    assert csp_assign([robot], [Task((0, 13), False)], dist) == []


def test_urgent_task_preferred():
    robot = Robot(1, (9, 0))
    chosen = csp_assign([robot], [Task((8, 0), False), Task((0, 0), True)], dist)
    assert chosen[0][1].urgent
