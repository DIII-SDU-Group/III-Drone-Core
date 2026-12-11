"""The charger/gripper driver (magnetic_charger_gripper) with III's bench
interlock, against a fake board on a pseudo-terminal.

Runs the installed driver as Supervision does (bench_interlock set to
iii_drone_core.payload.bench_interlock:IIIBenchInterlock), fakes PX4's
uXRCE-DDS topics, Core's awareness and the mission status, and asserts that
the bench override is refused while Core reports the aircraft on the cable or
a cable mission mode is active, and opens once otherwise.
"""

from __future__ import annotations

import os
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("magnetic_charger_gripper")

from ament_index_python.packages import get_package_prefix  # noqa: E402
from lifecycle_msgs.srv import ChangeState, GetState  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.qos import (  # noqa: E402
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
    qos_profile_sensor_data,
)

from iii_drone_interfaces.msg import (  # noqa: E402
    CombinedDroneAwareness,
    MissionModeRegistryEntry,
    MissionModeStatus,
)
from magnetic_charger_gripper.testing import FakeBoard, kill_test_process, spawn_test_process  # noqa: E402
from magnetic_charger_gripper_interfaces.msg import GripperCommandState  # noqa: E402
from magnetic_charger_gripper_interfaces.srv import GripperBenchOpen  # noqa: E402
from px4_msgs.msg import VehicleLandDetected, VehicleStatus  # noqa: E402

CORE = Path(__file__).resolve().parents[2]
NODE = "/payload/charger_gripper/charger_gripper"
INTERLOCK = "iii_drone_core.payload.bench_interlock:IIIBenchInterlock"
OPEN_BYTE = 0x00
CONFIGURE, ACTIVATE = 1, 3
GRIPPER_CLOSED = 1
ON_GROUND, ON_CABLE = 1, 3
LATCHED = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                     history=QoSHistoryPolicy.KEEP_LAST, depth=1)


def _select_domain():
    """A coordinated ROS domain of this test's own (ros_domain_isolated_runner.py
    already isolates under ctest)."""
    if os.environ.get("III_ROS_TEST_DOMAIN_ISOLATED") == "1":
        return None
    import domain_coordinator
    reserved = {42, 74}
    for name in ("ROS_DOMAIN_ID", "III_HIL_ROS_DOMAIN_ID", "III_DATASET_ROS_DOMAIN_ID"):
        value = os.environ.get(name, "").strip()
        if value.isdigit():
            reserved.add(int(value))
    candidates = iter([domain for domain in range(1, 101) if domain not in reserved])
    context = domain_coordinator.domain_id(lambda: next(candidates))
    os.environ["ROS_DOMAIN_ID"] = str(context.__enter__())
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    return context


@pytest.fixture
def harness():
    domain = _select_domain()
    rclpy.init()
    tmp = tempfile.TemporaryDirectory()
    board = FakeBoard()
    link = Path(tmp.name) / "charger-gripper"
    link.symlink_to(board.slave_path)
    node = rclpy.create_node("charger_gripper_bench_interlock_test")
    # Single-threaded: rclpy's MultiThreadedExecutor (a thread per CPU) held
    # this process's GIL for seconds, freezing the fake board and fake PX4 (N63).
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    state = {"location": ON_GROUND}
    status_pub = node.create_publisher(VehicleStatus, "/fmu/out/vehicle_status_v1", qos_profile_sensor_data)
    land_pub = node.create_publisher(VehicleLandDetected, "/fmu/out/vehicle_land_detected", qos_profile_sensor_data)
    awareness_pub = node.create_publisher(
        CombinedDroneAwareness, "/control/maneuver_controller/combined_drone_awareness", 10)
    mission_pub = node.create_publisher(MissionModeStatus, "/mission/status", LATCHED)
    commanded: list[GripperCommandState] = []
    node.create_subscription(GripperCommandState, "/payload/charger_gripper/gripper_commanded",
                             commanded.append, LATCHED)

    def publish_px4():  # disarmed and landed
        status, land = VehicleStatus(), VehicleLandDetected()
        status.arming_state = 1
        land.landed = land.maybe_landed = land.ground_contact = True
        status_pub.publish(status)
        land_pub.publish(land)

    def publish_awareness():
        msg = CombinedDroneAwareness()
        msg.drone_location = state["location"]
        awareness_pub.publish(msg)

    node.create_timer(0.05, publish_px4)
    node.create_timer(0.5, publish_awareness)

    def set_mission_modes(active):
        msg = MissionModeStatus()
        for key in active:
            entry = MissionModeRegistryEntry()
            entry.mode_key = key
            entry.active = True
            msg.modes.append(entry)
        msg.mission_active = bool(active)
        mission_pub.publish(msg)

    set_mission_modes([])
    log = Path(tmp.name) / "node.log"
    executable = Path(get_package_prefix("magnetic_charger_gripper")) / "lib" / "magnetic_charger_gripper" / \
        "charger_gripper_node.py"
    env = dict(os.environ, SIMULATION="false", PYTHONUNBUFFERED="1")
    env["PYTHONPATH"] = os.pathsep.join([str(CORE), env.get("PYTHONPATH", "")])
    args = [sys.executable, str(executable), "--ros-args",
            "-p", f"/payload/charger_gripper/serial_port:={link}",
            "-p", "/payload/charger_gripper/status_timer_period_ms:=10",
            "-p", f"bench_interlock:={INTERLOCK}"]
    # Its own process group, killed with the test process (testing.spawn_test_process):
    # a leftover driver stays in the ROS graph and breaks later tests.
    process = spawn_test_process(args, env=env, stdout=log.open("w"), stderr=subprocess.STDOUT)
    try:

        def log_text():
            return log.read_text(errors="replace")[-6000:] if log.exists() else ""

        def call(client, request, timeout=10.0):
            assert client.wait_for_service(timeout_sec=20.0), log_text()
            future = client.call_async(request)
            deadline = time.monotonic() + timeout
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.02)
            assert future.done(), log_text()
            return future.result()

        get_state = node.create_client(GetState, f"{NODE}/get_state")
        assert get_state.wait_for_service(timeout_sec=30.0), log_text()
        change_state = node.create_client(ChangeState, f"{NODE}/change_state")
        for transition in (CONFIGURE, ACTIVATE):
            request = ChangeState.Request()
            request.transition.id = transition
            assert call(change_state, request).success, log_text()
        bench = node.create_client(GripperBenchOpen, "/payload/charger_gripper/bench_open")

        def bench_open():
            request = GripperBenchOpen.Request()
            request.confirmation = GripperBenchOpen.Request.CONFIRMATION
            request.requested_by = "test@integration"
            return call(bench, request)

        harness = type("Harness", (), {})()
        harness.board, harness.state, harness.commanded = board, state, commanded
        harness.set_mission_modes, harness.bench_open, harness.log_text = set_mission_modes, bench_open, log_text
    except BaseException:
        kill_test_process(process)
        raise
    try:
        yield harness
    finally:
        kill_test_process(process)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        board.close()
        tmp.cleanup()
        if domain is not None:
            domain.__exit__(None, None, None)


def test_iii_bench_interlock_refuses_on_the_cable_and_in_cable_modes(harness):
    h = harness
    assert "Bench interlock: " + INTERLOCK in h.log_text()
    h.board.gripper_status = GRIPPER_CLOSED  # a test conductor latched by hand
    deadline = time.monotonic() + 6.0
    while not (h.commanded and h.commanded[-1].board_status == GRIPPER_CLOSED) and time.monotonic() < deadline:
        time.sleep(0.05)
    assert h.commanded and h.commanded[-1].command == GripperCommandState.COMMAND_CLOSE, h.log_text()
    time.sleep(1.0)

    h.set_mission_modes(["cable_charging"])
    time.sleep(0.5)
    refused = h.bench_open()
    assert refused.response == GripperBenchOpen.Response.RESPONSE_REFUSED
    assert refused.message == "bench OPEN refused: the cable mission mode cable_charging is active"

    h.set_mission_modes([])
    h.state["location"] = ON_CABLE
    time.sleep(1.2)
    refused = h.bench_open()
    assert refused.response == GripperBenchOpen.Response.RESPONSE_REFUSED
    assert refused.message == "bench OPEN refused: Core reports the aircraft on the cable"
    assert OPEN_BYTE not in h.board.bytes_since()

    h.state["location"] = ON_GROUND
    time.sleep(1.2)
    mark = time.monotonic()
    accepted = h.bench_open()
    assert accepted.response == GripperBenchOpen.Response.RESPONSE_SUCCESS, accepted.message
    time.sleep(0.3)
    assert h.board.bytes_since(mark)[:1] == [OPEN_BYTE]
    assert "BENCH OVERRIDE by test@integration" in h.log_text()
