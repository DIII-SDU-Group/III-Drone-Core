"""III's bench interlock rule for the charger/gripper driver (no ROS graph)."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

pytest.importorskip("magnetic_charger_gripper")

from iii_drone_core.payload.bench_interlock import (  # noqa: E402
    CABLE_MISSION_MODES,
    IIIBenchInterlock,
    bench_context_problem,
    expected_latch_reason,
)
from magnetic_charger_gripper.bench_interlock import BenchInterlock  # noqa: E402


def test_bench_context_problems():
    assert bench_context_problem(awareness_location=None, awareness_age_s=None, active_mission_modes=[])
    assert "old" in bench_context_problem(awareness_location=1, awareness_age_s=3.0, active_mission_modes=[])
    assert "on the cable" in bench_context_problem(awareness_location=3, awareness_age_s=0.1, active_mission_modes=[])
    assert "mission executor" in bench_context_problem(awareness_location=1, awareness_age_s=0.1, active_mission_modes=None)
    for mode in ("reach_cable", "cable_charging", "leave_cable"):
        assert mode in bench_context_problem(awareness_location=1, awareness_age_s=0.1, active_mission_modes=["x", mode])
    assert bench_context_problem(awareness_location=1, awareness_age_s=0.1, active_mission_modes=["field_hover"]) is None
    assert bench_context_problem(awareness_location=2, awareness_age_s=0.1, active_mission_modes=[]) is None


def test_the_cable_modes_are_the_mission_executors():
    assert CABLE_MISSION_MODES == {"reach_cable", "cable_charging", "leave_cable"}


class FakeNode:
    def __init__(self):
        self.subscriptions = []

    def create_subscription(self, message_type, topic, callback, qos):
        self.subscriptions.append((message_type.__name__, topic, callback))
        return topic

    def destroy_subscription(self, subscription):
        self.subscriptions = [entry for entry in self.subscriptions if entry[1] != subscription]


class Msg:
    def __init__(self, **fields):
        self.__dict__.update(fields)


def test_the_interlock_follows_awareness_and_mission_status():
    pytest.importorskip("iii_drone_interfaces")
    node = FakeNode()
    interlock = IIIBenchInterlock(node)
    assert isinstance(interlock, BenchInterlock)
    topics = {topic: callback for _, topic, callback in node.subscriptions}
    assert set(topics) == {"/control/maneuver_controller/combined_drone_awareness", "/mission/status"}
    assert "has not been received" in interlock.problem(0.0)

    topics["/control/maneuver_controller/combined_drone_awareness"](Msg(drone_location=1))
    now = interlock.awareness_time
    assert "mission executor" in interlock.problem(now)
    topics["/mission/status"](Msg(modes=[Msg(mode_key="cable_charging", active=False, tree_running=True)]))
    assert "cable_charging" in interlock.problem(now)
    topics["/mission/status"](Msg(modes=[Msg(mode_key="field_hover", active=True, tree_running=True)]))
    assert interlock.problem(now) is None
    assert "old" in interlock.problem(now + 3.0)
    topics["/control/maneuver_controller/combined_drone_awareness"](Msg(drone_location=3))
    assert interlock.problem(interlock.awareness_time) == "Core reports the aircraft on the cable"

    interlock.destroy()
    assert node.subscriptions == []


def test_a_latch_while_armed_is_expected_only_during_a_cable_operation():
    """Soak 2026-12-10: the driver warned about the latch of every normal
    cable landing. The interlock's evidence says when it is expected."""
    reason = expected_latch_reason(awareness_location=2, awareness_age_s=0.1,
                                   active_mission_modes=["reach_cable"])
    assert reason == "the cable mission mode reach_cable is active"
    assert expected_latch_reason(awareness_location=3, awareness_age_s=0.5,
                                 active_mission_modes=[]) == "Core reports the aircraft on the cable"
    # Nothing expected without the evidence: in flight, no cable mode; stale
    # or missing awareness; no mission status.
    assert expected_latch_reason(awareness_location=2, awareness_age_s=0.1, active_mission_modes=["field_hover"]) is None
    assert expected_latch_reason(awareness_location=3, awareness_age_s=9.0, active_mission_modes=[]) is None
    assert expected_latch_reason(awareness_location=None, awareness_age_s=None, active_mission_modes=None) is None


def test_the_interlock_expects_a_latch_in_a_cable_mode():
    pytest.importorskip("iii_drone_interfaces")
    node = FakeNode()
    interlock = IIIBenchInterlock(node)
    topics = {topic: callback for _, topic, callback in node.subscriptions}
    assert interlock.expected_latch(0.0) is None
    topics["/mission/status"](Msg(modes=[Msg(mode_key="reach_cable", active=True, tree_running=True)]))
    assert "reach_cable" in interlock.expected_latch(0.0)
    interlock.destroy()

