"""III's bench interlock for the charger/gripper driver (no III-specific code
lives in the public driver, magnetic_charger_gripper).

The driver's bench override (``bench_open``, only ``iii payload gripper open
--bench`` calls it) opens a latched gripper on a disarmed, landed aircraft.
The driver itself checks PX4 and its own latch history; this interlock adds
III's state (docs/charger-gripper-safety.md, section 3): the bench OPEN is
refused while Core's drone awareness is missing or older than 2.5 s, while
Core reports the aircraft on the cable, while the mission executor's status
has not been received, or while a cable mission mode is active.

Supervision starts the driver with
``bench_interlock:=iii_drone_core.payload.bench_interlock:IIIBenchInterlock``
(system_spec.py).
"""

from __future__ import annotations

from typing import Optional

from magnetic_charger_gripper.bench_interlock import BenchInterlock

DRONE_LOCATION_ON_CABLE = 3  # CombinedDroneAwareness.DRONE_LOCATION_ON_CABLE
CABLE_MISSION_MODES = frozenset({"reach_cable", "cable_charging", "leave_cable"})
AWARENESS_MAX_AGE_S = 2.5
AWARENESS_TOPIC = "/control/maneuver_controller/combined_drone_awareness"
MISSION_STATUS_TOPIC = "/mission/status"


def bench_context_problem(
    *,
    awareness_location: Optional[int],
    awareness_age_s: Optional[float],
    active_mission_modes: Optional[list[str]],
) -> Optional[str]:
    """Why Core's awareness or the mission state forbid a bench OPEN, or None."""
    if awareness_location is None or awareness_age_s is None:
        return "Core's drone awareness has not been received, so the aircraft may be on the cable"
    if awareness_age_s > AWARENESS_MAX_AGE_S:
        return f"Core's drone awareness is {awareness_age_s:.1f} s old, so the aircraft may be on the cable"
    if awareness_location == DRONE_LOCATION_ON_CABLE:
        return "Core reports the aircraft on the cable"
    if active_mission_modes is None:
        return "the mission executor's status has not been received"
    cable_modes = sorted(set(active_mission_modes) & CABLE_MISSION_MODES)
    if cable_modes:
        return f"the cable mission mode {', '.join(cable_modes)} is active"
    return None


def expected_latch_reason(
    *,
    awareness_location: Optional[int],
    awareness_age_s: Optional[float],
    active_mission_modes: Optional[list[str]],
) -> Optional[str]:
    """Why a gripper latch while PX4 reports the aircraft armed is expected (a
    cable landing in progress), from the interlock's own evidence, or None:
    a cable mission mode is active, or Core's fresh awareness puts the
    aircraft on the cable. Missing or stale evidence expects nothing."""
    cable_modes = sorted(set(active_mission_modes or []) & CABLE_MISSION_MODES)
    if cable_modes:
        return f"the cable mission mode {', '.join(cable_modes)} is active"
    if (awareness_location == DRONE_LOCATION_ON_CABLE and awareness_age_s is not None
            and awareness_age_s <= AWARENESS_MAX_AGE_S):
        return "Core reports the aircraft on the cable"
    return None


class IIIBenchInterlock(BenchInterlock):
    """Core's awareness (on the cable?) and the mission executor's latched
    status (a cable mode active?), subscribed on the driver's node."""

    def __init__(self, node) -> None:
        super().__init__(node)
        from time import monotonic

        from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy

        from iii_drone_interfaces.msg import CombinedDroneAwareness, MissionModeStatus

        self._monotonic = monotonic
        self.awareness_location: Optional[int] = None
        self.awareness_time: Optional[float] = None
        self.active_mission_modes: Optional[list[str]] = None
        self.subscriptions = [
            node.create_subscription(CombinedDroneAwareness, AWARENESS_TOPIC, self._on_awareness, 10),
            node.create_subscription(
                MissionModeStatus, MISSION_STATUS_TOPIC, self._on_mission_status,
                QoSProfile(
                    reliability=QoSReliabilityPolicy.RELIABLE,
                    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                    history=QoSHistoryPolicy.KEEP_LAST,
                    depth=1)),
        ]

    def _on_awareness(self, msg) -> None:
        self.awareness_location = int(msg.drone_location)
        self.awareness_time = self._monotonic()

    def _on_mission_status(self, msg) -> None:
        self.active_mission_modes = [
            str(mode.mode_key) for mode in msg.modes if mode.active or mode.tree_running
        ]

    def expected_latch(self, now: float) -> Optional[str]:
        age = None if self.awareness_time is None else now - self.awareness_time
        return expected_latch_reason(
            awareness_location=self.awareness_location,
            awareness_age_s=age,
            active_mission_modes=self.active_mission_modes,
        )

    def problem(self, now: float) -> Optional[str]:
        age = None if self.awareness_time is None else now - self.awareness_time
        return bench_context_problem(
            awareness_location=self.awareness_location,
            awareness_age_s=age,
            active_mission_modes=self.active_mission_modes,
        )
