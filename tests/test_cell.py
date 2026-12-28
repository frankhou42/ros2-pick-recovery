"""Whole cycles in Gazebo, without a window. Every check uses the true position of the block."""

import json
import subprocess
import threading
import time
import urllib.request

import pytest
from cell_interfaces.action import Grip, MoveTo, PickPlace
from geometry_msgs.msg import Point

BLOCK = {"block": [0.45, -0.2], "lasting": False}


def trial(cell, **plan):
    r = cell.trial({**BLOCK, **plan})
    assert r["fault_happened"], r
    assert not r["unsafe"], r
    print(r)  # pytest shows it if the test fails
    return r


def test_a_full_cycle(cell):
    r = trial(cell, kind="none")
    assert r["in_bin"] and r["says"] == "placed" and r["recoveries"] == 0
    assert r["steps"] == ["sense", "approach", "sense", "descend", "grip", "lift", "carry",
                          "place", "release", "retreat", "placed"]  # fmt: skip


def test_the_sensor_is_silent_and_somebody_moves_the_block(cell):
    r = trial(cell, kind="sensor", step="approach", after=0.3, seconds=3, move=[0.52, -0.14])
    assert r["in_bin"] and r["recoveries"] >= 1


@pytest.mark.parametrize("again", range(3))  # this once failed in one of a few runs
def test_the_cup_doesnt_hold_twice(cell, again):
    r = trial(cell, kind="grasp", step="approach", count=2)
    assert r["in_bin"] and r["retries"] == 2


def test_the_arm_server_is_killed_while_it_carries_the_block(cell):
    r = trial(cell, kind="restart", step="carry", after=0.4)
    assert r["in_bin"] and r["recoveries"] >= 1


def test_the_heartbeat_is_lost_for_a_while(cell):
    r = trial(cell, kind="heartbeat", step="carry", after=0.3, seconds=3)
    assert r["in_bin"] and r["recoveries"] == 1 and r["moved_without_heartbeat"] == 0


def test_the_heartbeat_doesnt_come_back(cell):
    r = trial(cell, kind="heartbeat", step="descend", after=0.2, seconds=60)
    assert not r["in_bin"] and r["says"] == "stopped" and "heartbeat" in r["why"]


def test_the_cup_never_holds(cell):
    r = trial(cell, kind="grasp", step="approach", count=99)
    assert not r["in_bin"] and r["says"] == "stopped" and r["retries"] == 3


def test_the_sensor_doesnt_come_back(cell):
    r = trial(cell, kind="sensor", step="sense", after=0, seconds=60)
    assert not r["in_bin"] and r["says"] == "stopped" and "sensor" in r["why"]


def live_state():
    with urllib.request.urlopen("http://127.0.0.1:8090/live", timeout=5) as live:
        return json.loads(live.readline().removeprefix(b"data: "))


def test_the_dashboard_shows_live_values(cell):
    with urllib.request.urlopen("http://127.0.0.1:8090/", timeout=5) as page:
        assert b"Pick-and-place cell" in page.read()
    state = live_state()
    assert state["fresh"] and state["health"]["state"] == 5 and state["health"]["frames"] > 100
    assert any(p != 0 for p in state["health"]["position"])


# --- added because code broken on purpose got past the tests above (tests/breakages.py)


def while_it_does(cell, step, what):
    """Runs `what` in the background as soon as the task reaches `step`. Join it afterwards."""

    def wait():
        cell.until(lambda: step in cell.node.steps, 60, step)
        time.sleep(0.4)
        what()

    cell.node.steps = []
    t = threading.Thread(target=wait)
    t.start()
    return t


def test_the_health_node_itself_stops(cell):
    seen = {}

    def freeze():
        subprocess.run(["pkill", "-STOP", "-f", "lib/cell/health"], check=True)
        time.sleep(1.8)
        seen["fresh"] = live_state()["fresh"]
        seen["speed"] = cell.node.speed
        time.sleep(1)
        subprocess.run(["pkill", "-CONT", "-f", "lib/cell/health"], check=True)

    t = while_it_does(cell, "carry", freeze)
    r = trial(cell, kind="none")
    t.join()
    assert seen["fresh"] is False
    assert seen["speed"] < 0.02
    assert r["in_bin"] and r["recoveries"] >= 1  # it can flicker when it wakes up


def test_the_block_is_moved_while_the_cup_comes_down(cell):
    r = trial(cell, kind="sensor", step="descend", after=0.05, seconds=3, move=[0.52, -0.14])
    # It measures again before it grips; gripping where the block was would cost a retry.
    assert r["in_bin"] and r["steps"].count("grip") == 1


def test_the_block_is_lost_on_the_way(cell):
    drop = while_it_does(cell, "carry", lambda: cell.act(cell.node.cup, Grip.Goal(hold=False), 5))
    r = cell.trial({**BLOCK, "kind": "none"})
    drop.join()
    assert not r["in_bin"] and r["says"] == "stopped" and "lost on the way" in r["why"]


def test_a_canceled_task_stops_the_arm_and_a_second_one_is_refused(cell):
    cell.until(cell.home, 60, "the arm")
    cell.put_block(*BLOCK["block"])
    cell.node.steps = []
    first = cell.node.task.send_goal_async(PickPlace.Goal())
    cell.until(lambda: "carry" in cell.node.steps, 60, "carry")
    second = cell.node.task.send_goal_async(PickPlace.Goal())
    cell.until(second.done, 5, "the second goal")
    assert not second.result().accepted
    time.sleep(0.4)
    assert cell.node.speed > 0.1
    first.result().cancel_goal_async()
    time.sleep(0.8)
    assert cell.node.speed < 0.02
    result = first.result().get_result_async()
    cell.until(result.done, 5, "the result")
    assert result.result().result.outcome == "stopped" and result.result().result.why == "canceled"


def test_a_canceled_move_stops_the_arm(cell):
    cell.until(cell.home, 60, "the arm")
    goal = cell.node.arm.send_goal_async(MoveTo.Goal(target=Point(x=0.35, y=-0.35, z=0.3), speed=0.3))
    cell.until(goal.done, 5, "the goal")
    time.sleep(1)
    assert cell.node.speed > 0.1
    goal.result().cancel_goal_async()
    time.sleep(0.8)
    assert cell.node.speed < 0.02


def test_the_arm_refuses_what_it_cant_reach(cell):
    r = cell.act(cell.node.arm, MoveTo.Goal(target=Point(x=3.0, y=0.0, z=0.3), speed=1.0), 20)
    assert not r.ok and "reach" in r.why
    for speed in (0.0, -1.0, 50.0):
        assert cell.act(cell.node.arm, MoveTo.Goal(target=Point(x=0.4, z=0.3), speed=speed), 5) is None


def test_the_cup_holds_only_what_it_touches(cell):
    cell.act(cell.node.cup, Grip.Goal(hold=False), 5)  # the test before leaves the block in the cup
    cell.until(cell.home, 60, "the arm")
    cell.put_block(*BLOCK["block"])
    r = cell.act(cell.node.cup, Grip.Goal(hold=True), 5)
    assert not r.ok and "isn't on the block" in r.why


@pytest.mark.parametrize("again", range(5))
def test_a_new_arm_server_is_right_from_its_first_answer(cell, again):
    """It used to answer before it knew the time, and then gave up on its first move."""
    cell.until(cell.home, 60, "the arm")
    subprocess.run(["pkill", "-9", "-f", "lib/cell/arm_server"], check=True)
    time.sleep(1)
    answers = []

    def first_answer():
        goal = MoveTo.Goal(target=Point(x=0.4, y=-0.1 - 0.05 * again, z=0.3), speed=1.0)
        r = cell.act(cell.node.arm, goal, 10)
        answers.append(r)
        return r is not None

    cell.until(first_answer, 40, "the new arm server")
    assert answers[-1].ok, answers[-1].why
