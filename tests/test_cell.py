"""Whole cycles in Gazebo, without a window. Every check uses the true position of the block."""

import json
import urllib.request

import pytest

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


def test_the_dashboard_shows_live_values(cell):
    with urllib.request.urlopen("http://127.0.0.1:8090/", timeout=5) as page:
        assert b"Pick-and-place cell" in page.read()
    with urllib.request.urlopen("http://127.0.0.1:8090/live", timeout=5) as live:
        state = json.loads(live.readline().removeprefix(b"data: "))
    assert state["fresh"] and state["health"]["state"] == 5 and state["health"]["frames"] > 100
    assert any(p != 0 for p in state["health"]["position"])
