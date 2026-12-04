"""The real charger/gripper node against a fake board on a pseudo-terminal.

Launches scripts/payload/charger_gripper_node/charger_gripper_node.py as a
process (SIMULATION=false, serial interface with status feedback), drives it
through ROS lifecycle transitions, process kills and respawns (as
Supervision's respawn recovery configures and activates a respawned node),
fakes PX4's uXRCE-DDS topics, Core's awareness and the mission status, and
asserts on every byte the node writes to the board.

Board protocol (parameter_sets real): status frame of 9 bytes
FA | battery(2) | power(2) | charger status | operating mode | gripper | FC
at 1 Hz; command bytes 0x00 OPEN and 0x01 CLOSE.
"""

from __future__ import annotations

import os
import pty
import select
import signal
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")

from lifecycle_msgs.srv import ChangeState, GetState  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.qos import (  # noqa: E402
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
    qos_profile_sensor_data,
)

from iii_drone_interfaces.msg import (  # noqa: E402
    CombinedDroneAwareness,
    GripperCommandState,
    MissionModeRegistryEntry,
    MissionModeStatus,
)
from iii_drone_interfaces.srv import GripperBenchOpen, GripperCommand  # noqa: E402
from px4_msgs.msg import VehicleLandDetected, VehicleLocalPositionSetpoint, VehicleStatus  # noqa: E402

CORE = Path(__file__).resolve().parents[2]
NODE_SCRIPT = CORE / "scripts/payload/charger_gripper_node/charger_gripper_node.py"
NODE = "/payload/charger_gripper/charger_gripper"
OPEN_BYTE, CLOSE_BYTE = 0x00, 0x01
CONFIGURE, CLEANUP, ACTIVATE, DEACTIVATE, ACTIVE_SHUTDOWN = 1, 2, 3, 4, 7
GRIPPER_OPEN, GRIPPER_CLOSED = 0, 1


def _select_domain():
    if os.environ.get("III_ROS_TEST_DOMAIN_ISOLATED") == "1":
        return None
    try:
        import domain_coordinator
    except ImportError:
        os.environ["ROS_DOMAIN_ID"] = str(60 + os.getpid() % 30)
        return None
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


class FakeBoard:
    """The board side of a pseudo-terminal: records bytes, sends status frames."""

    def __init__(self):
        self.master, slave = pty.openpty()
        self.slave_path = os.ttyname(slave)
        os.close(slave)  # the node opens it by path
        os.set_blocking(self.master, False)
        self.received: list[tuple[float, int]] = []
        self.gripper_status: int | None = None  # None: silent
        self.period_s = 1.0
        self.closed = False
        self._lock = threading.Lock()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def frame(self, gripper: int) -> bytes:
        return bytes([0xFA, 0x09, 0x00, 0x00, 0x00, 0x00, 0x00, gripper, 0xFC])

    def _run(self):
        next_frame = time.monotonic()
        while not self.closed:
            try:
                ready, _, _ = select.select([self.master], [], [], 0.02)
                if ready:
                    data = os.read(self.master, 1024)
                    now = time.monotonic()
                    with self._lock:
                        self.received.extend((now, byte) for byte in data)
            except OSError:
                pass  # the node has not opened the slave yet (EIO)
            if self.gripper_status is not None and time.monotonic() >= next_frame:
                try:
                    os.write(self.master, self.frame(self.gripper_status))
                except OSError:
                    pass
                next_frame = time.monotonic() + self.period_s

    def send_now(self, gripper: int):
        os.write(self.master, self.frame(gripper))

    def bytes_since(self, since: float = 0.0) -> list[int]:
        with self._lock:
            return [byte for when, byte in self.received if when >= since]

    def close(self):
        self.closed = True
        self._thread.join(timeout=2.0)
        try:
            os.close(self.master)
        except OSError:
            pass


class Harness:
    def __init__(self, tmp: Path):
        self.tmp = tmp
        self.link = tmp / "charger-gripper"
        self.board = FakeBoard()
        self.link.symlink_to(self.board.slave_path)
        self.boards = [self.board]
        self.process: subprocess.Popen | None = None
        self.logs: list[Path] = []
        self.node = rclpy.create_node("charger_gripper_integration_test")
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.node)
        self.spinner = threading.Thread(target=self.executor.spin, daemon=True)
        self.spinner.start()
        self.change_state = self.node.create_client(ChangeState, f"{NODE}/change_state")
        self.gripper = self.node.create_client(GripperCommand, "/payload/charger_gripper/gripper_command")
        self.bench = self.node.create_client(GripperBenchOpen, "/payload/charger_gripper/bench_open")
        latched = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                             history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        self.commanded: list[GripperCommandState] = []
        self.node.create_subscription(GripperCommandState, "/payload/charger_gripper/gripper_commanded",
                                      self.commanded.append, latched)
        self.status_pub = self.node.create_publisher(VehicleStatus, "/fmu/out/vehicle_status_v1", qos_profile_sensor_data)
        self.land_pub = self.node.create_publisher(VehicleLandDetected, "/fmu/out/vehicle_land_detected", qos_profile_sensor_data)
        self.setpoint_pub = self.node.create_publisher(
            VehicleLocalPositionSetpoint, "/fmu/out/vehicle_local_position_setpoint", qos_profile_sensor_data)
        self.awareness_pub = self.node.create_publisher(
            CombinedDroneAwareness, "/control/maneuver_controller/combined_drone_awareness", 10)
        self.mission_pub = self.node.create_publisher(MissionModeStatus, "/mission/status", latched)
        self.px4 = "ground"
        self.location = 1  # ON_GROUND
        self.node.create_timer(0.05, self._publish_px4)
        self.node.create_timer(0.5, self._publish_awareness)
        self.set_mission_modes([])

    # ------------------------------------------------------------ fakes
    def _publish_px4(self):
        status = VehicleStatus()
        land = VehicleLandDetected()
        setpoint = VehicleLocalPositionSetpoint()
        if self.px4 == "flying":
            status.arming_state = 2
            setpoint.thrust = [0.0, 0.0, -0.8]
            setpoint.acceleration = [0.0, 0.0, -0.5]  # a push: 0.5 m/s^2 up
        else:  # disarmed, landed (on the ground or hanging on the cable)
            status.arming_state = 1
            land.landed = land.maybe_landed = land.ground_contact = True
            setpoint.thrust = [0.0, 0.0, -0.12]
            setpoint.acceleration = [0.0, 0.0, 100.0]
        self.status_pub.publish(status)
        self.land_pub.publish(land)
        self.setpoint_pub.publish(setpoint)

    def _publish_awareness(self):
        msg = CombinedDroneAwareness()
        msg.drone_location = self.location
        self.awareness_pub.publish(msg)

    def set_mission_modes(self, active: list[str]):
        msg = MissionModeStatus()
        for key in active:
            entry = MissionModeRegistryEntry()
            entry.mode_key = key
            entry.active = True
            msg.modes.append(entry)
        msg.mission_active = bool(active)
        self.mission_pub.publish(msg)

    # ---------------------------------------------------------- process
    def start_node(self):
        env = dict(os.environ)
        env["SIMULATION"] = "false"
        env["PYTHONPATH"] = f"{CORE}{os.pathsep}{env.get('PYTHONPATH', '')}"
        env["PYTHONUNBUFFERED"] = "1"
        params = {
            "gripper_command_only": "false",
            "gripper_command_interface": "serial",
            "gripper_open_command": "0",
            "gripper_close_command": "1",
            "charger_gripper_serial_port": str(self.link),
            "charger_gripper_serial_baudrate": "115200",
            "charger_gripper_serial_timeout": "0.1",
            "gripper_command_serial_period_ms": "500",
            "status_timer_period_ms": "10",
            "status_message_first_byte": "250",
            "status_message_last_byte": "252",
            "status_message_length": "9",
            "status_message_battery_voltage_start_index": "1",
            "status_message_battery_voltage_length": "2",
            "status_message_charging_power_start_index": "3",
            "status_message_charging_power_length": "2",
            "status_message_charger_status_index": "5",
            "status_message_charger_operating_mode_index": "6",
            "status_message_gripper_status_index": "7",
            "battery_voltage_avg_filter_size": "10",
            "charging_power_avg_filter_size": "10",
        }
        args = [sys.executable, str(NODE_SCRIPT), "--ros-args"]
        for name, value in params.items():
            args += ["-p", f"/payload/charger_gripper/{name}:={value}"]
        log = self.tmp / f"node_{len(self.logs)}.log"
        self.logs.append(log)
        self.process = subprocess.Popen(args, env=env, stdout=log.open("w"), stderr=subprocess.STDOUT)
        # Fresh clients: a client may still be matched with a killed process.
        for client in (self.change_state, self.gripper, self.bench):
            self.node.destroy_client(client)
        self.change_state = self.node.create_client(ChangeState, f"{NODE}/change_state")
        self.gripper = self.node.create_client(GripperCommand, "/payload/charger_gripper/gripper_command")
        self.bench = self.node.create_client(GripperBenchOpen, "/payload/charger_gripper/bench_open")
        get_state = self.node.create_client(GetState, f"{NODE}/get_state")
        deadline = time.monotonic() + 30.0
        answered = False
        while not answered and time.monotonic() < deadline:
            if get_state.wait_for_service(timeout_sec=1.0):
                future = get_state.call_async(GetState.Request())
                until = time.monotonic() + 1.0
                while not future.done() and time.monotonic() < until:
                    time.sleep(0.02)
                answered = future.done() and future.result().current_state.label == "unconfigured"
        self.node.destroy_client(get_state)
        assert answered, self.log_text()
        assert self.change_state.wait_for_service(timeout_sec=20.0), self.log_text()

    def transition(self, transition_id: int, *, expect: bool = True):
        request = ChangeState.Request()
        request.transition.id = transition_id
        future = self.change_state.call_async(request)
        deadline = time.monotonic() + 15.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert future.done(), f"transition {transition_id} timed out\n{self.log_text()}"
        assert future.result().success is expect, f"transition {transition_id}\n{self.log_text()}"

    def kill_node(self, sig=signal.SIGKILL):
        self.process.send_signal(sig)
        self.process.wait(timeout=10.0)
        # Let the old service go away before the respawn.
        time.sleep(0.5)

    def log_text(self) -> str:
        return "\n".join(path.read_text(errors="replace")[-4000:] for path in self.logs if path.exists())

    def call(self, client, request, timeout=10.0):
        assert client.wait_for_service(timeout_sec=10.0)
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert future.done()
        return future.result()

    def gripper_command(self, command: int, *, operator_override: bool = False):
        request = GripperCommand.Request()
        request.gripper_command = command
        if operator_override:  # the GUI's Open and Close (through the Runtime API)
            request.operator_override = True
        return self.call(self.gripper, request)

    def bench_open(self, confirmation=GripperBenchOpen.Request.CONFIRMATION):
        request = GripperBenchOpen.Request()
        request.confirmation = confirmation
        request.requested_by = "test@integration"
        return self.call(self.bench, request)

    def wait_commanded(self, predicate, timeout=6.0) -> GripperCommandState:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.commanded and predicate(self.commanded[-1]):
                return self.commanded[-1]
            time.sleep(0.05)
        last = self.commanded[-1] if self.commanded else None
        raise AssertionError(f"commanded state not reached; last {last}\n{self.log_text()}")

    def all_bytes(self) -> list[int]:
        return [byte for board in self.boards for byte in board.bytes_since(0.0)]

    def close(self):
        if self.process is not None and self.process.poll() is None:
            self.process.kill()
            self.process.wait(timeout=10.0)
        self.executor.shutdown()
        self.node.destroy_node()
        for board in self.boards:
            board.close()


@pytest.fixture(scope="module")
def ros():
    domain = _select_domain()
    rclpy.init()
    yield
    rclpy.shutdown()
    if domain is not None:
        domain.__exit__(None, None, None)


@pytest.fixture
def harness(ros):
    with tempfile.TemporaryDirectory() as tmp:
        h = Harness(Path(tmp))
        try:
            yield h
        finally:
            h.close()


def activate(h: Harness):
    h.transition(CONFIGURE)
    h.transition(ACTIVATE)


def test_restarts_and_lifecycle_cycles_while_latched_never_write_open(harness):
    h = harness
    h.px4 = "ground"  # disarmed and landed: hanging on the cable
    h.location = 3  # Core: on the cable
    h.start_node()
    activate(h)
    time.sleep(1.5)
    assert h.board.bytes_since() == [], "wrote before the board's first frame"

    h.board.gripper_status = GRIPPER_CLOSED
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_CLOSE and s.board_status == GRIPPER_CLOSED)
    time.sleep(2.0)
    assert h.board.bytes_since() and set(h.board.bytes_since()) == {CLOSE_BYTE}
    assert "adopted the board's state as the commanded state: close" in h.log_text()

    # deactivate: nothing more is written
    h.transition(DEACTIVATE)
    mark = time.monotonic()
    time.sleep(1.5)
    assert h.board.bytes_since(mark) == []
    # activate again: only CLOSE, after a fresh frame
    h.transition(ACTIVATE)
    time.sleep(2.5)
    assert set(h.board.bytes_since(mark)) == {CLOSE_BYTE}

    # deactivate, cleanup, configure, activate (a parameter cold restart)
    h.transition(DEACTIVATE)
    h.transition(CLEANUP)
    mark = time.monotonic()
    time.sleep(1.0)
    assert h.board.bytes_since(mark) == []
    activate(h)
    time.sleep(2.5)
    assert set(h.board.bytes_since(mark)) == {CLOSE_BYTE}

    # a crash (SIGKILL) and a respawn configured and activated as Supervision does
    for sig in (signal.SIGKILL, signal.SIGTERM, signal.SIGINT):
        h.kill_node(sig)
        mark = time.monotonic()
        h.start_node()
        activate(h)
        h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_CLOSE)
        time.sleep(1.5)
        assert set(h.board.bytes_since(mark)) <= {CLOSE_BYTE}

    # an OPEN request while hanging disarmed is refused
    response = h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_OPEN)
    assert response.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_REFUSED
    assert "CLOSED" in response.message and "disarmed" in response.message
    state = h.wait_commanded(lambda s: "OPEN refused" in s.last_refusal_reason)
    assert state.command == GripperCommandState.COMMAND_CLOSE

    # the bench override is refused while Core reports the aircraft on the cable
    response = h.bench_open()
    assert response.response == GripperBenchOpen.Response.RESPONSE_REFUSED
    assert "on the cable" in response.message

    # the shutdown transition writes nothing either
    mark = time.monotonic()
    h.transition(ACTIVE_SHUTDOWN)
    h.process.wait(timeout=10.0)
    time.sleep(1.0)
    assert h.board.bytes_since(mark) == [] or set(h.board.bytes_since(mark)) == {CLOSE_BYTE}
    assert OPEN_BYTE not in h.all_bytes(), h.log_text()


def test_open_gate_through_the_service(harness):
    h = harness
    h.px4 = "ground"
    h.start_node()
    activate(h)
    h.board.gripper_status = GRIPPER_CLOSED
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_CLOSE and s.board_status == GRIPPER_CLOSED)

    # PX4's 50-100 Hz thrust setpoint is not subscribed while nothing needs it.
    setpoint_topic = "/fmu/out/vehicle_local_position_setpoint"
    assert h.node.count_subscribers(setpoint_topic) == 0

    refused = h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_OPEN)
    assert refused.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_REFUSED
    time.sleep(1.0)
    assert OPEN_BYTE not in h.all_bytes()

    # Leave Cable: armed, pushing, PX4 airborne: OPEN accepted and written.
    h.px4 = "flying"
    time.sleep(0.5)
    mark = time.monotonic()
    accepted = h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_OPEN)
    assert accepted.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_SUCCESS, accepted.message
    time.sleep(0.3)
    assert h.board.bytes_since(mark)[:1] == [OPEN_BYTE]
    # While the board has not confirmed OPEN, the node follows PX4's thrust.
    assert h.node.count_subscribers(setpoint_topic) >= 1
    h.board.gripper_status = GRIPPER_OPEN
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_OPEN and s.board_status == GRIPPER_OPEN)
    # Confirmed: the subscription goes away after its linger time.
    deadline = time.monotonic() + 10.0
    while h.node.count_subscribers(setpoint_topic) and time.monotonic() < deadline:
        time.sleep(0.2)
    assert h.node.count_subscribers(setpoint_topic) == 0

    # CLOSE (arm) is always accepted.
    mark = time.monotonic()
    closed = h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_CLOSE)
    assert closed.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_SUCCESS
    time.sleep(1.2)
    assert set(h.board.bytes_since(mark)) == {CLOSE_BYTE}
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_CLOSE and s.board_status == GRIPPER_OPEN)

    # On the ground with the board reporting OPEN, OPEN (disarm the magnet) is allowed.
    h.px4 = "ground"
    time.sleep(0.5)
    again = h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_OPEN)
    assert again.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_SUCCESS


def test_open_withdrawn_when_px4_lands_before_the_board_releases(harness):
    h = harness
    h.px4 = "ground"
    h.start_node()
    activate(h)
    h.board.gripper_status = GRIPPER_CLOSED
    h.wait_commanded(lambda s: s.board_status == GRIPPER_CLOSED)
    h.px4 = "flying"
    time.sleep(0.5)
    assert h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_OPEN).gripper_command_response == 0
    h.px4 = "ground"  # the push failed: disarmed, the board still CLOSED
    state = h.wait_commanded(lambda s: "withdrawn" in s.last_refusal_reason)
    assert state.command == GripperCommandState.COMMAND_CLOSE
    mark = time.monotonic()
    time.sleep(2.0)
    assert set(h.board.bytes_since(mark)) == {CLOSE_BYTE}
    assert h.all_bytes().count(OPEN_BYTE) <= 2  # the accepted write (and at most one resend in flight)


def test_bench_override(harness):
    h = harness
    h.px4 = "ground"
    h.location = 1
    h.start_node()
    activate(h)
    h.board.gripper_status = GRIPPER_CLOSED  # a test conductor latched by hand
    h.wait_commanded(lambda s: s.board_status == GRIPPER_CLOSED)
    time.sleep(1.0)

    assert h.bench_open("yes").response == GripperBenchOpen.Response.RESPONSE_REFUSED
    h.set_mission_modes(["cable_charging"])
    time.sleep(0.5)
    refused = h.bench_open()
    assert refused.response == GripperBenchOpen.Response.RESPONSE_REFUSED and "cable_charging" in refused.message
    h.set_mission_modes([])
    h.location = 3
    time.sleep(1.2)
    refused = h.bench_open()
    assert refused.response == GripperBenchOpen.Response.RESPONSE_REFUSED and "on the cable" in refused.message
    assert OPEN_BYTE not in h.all_bytes()

    h.location = 1
    time.sleep(1.2)
    mark = time.monotonic()
    accepted = h.bench_open()
    assert accepted.response == GripperBenchOpen.Response.RESPONSE_SUCCESS, accepted.message
    time.sleep(0.3)
    assert h.board.bytes_since(mark)[:1] == [OPEN_BYTE]
    h.board.gripper_status = GRIPPER_OPEN
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_OPEN and s.board_status == GRIPPER_OPEN)
    assert "BENCH OVERRIDE" in h.log_text()


def test_serial_loss_and_reconnect(harness):
    h = harness
    h.px4 = "ground"
    h.start_node()
    activate(h)
    h.board.gripper_status = GRIPPER_CLOSED
    h.wait_commanded(lambda s: s.board_status == GRIPPER_CLOSED)
    time.sleep(1.0)
    assert set(h.board.bytes_since()) == {CLOSE_BYTE}

    # The adapter disappears and comes back as a new device behind the same link.
    h.board.close()
    replacement = FakeBoard()
    h.boards.append(replacement)
    h.link.unlink()
    h.link.symlink_to(replacement.slave_path)
    time.sleep(8.0)  # write error or silence -> reopen; no frame yet
    assert replacement.bytes_since() == [], "wrote to the reopened port before a frame"
    assert h.process.poll() is None, h.log_text()
    replacement.gripper_status = GRIPPER_CLOSED
    time.sleep(2.5)
    assert replacement.bytes_since() and set(replacement.bytes_since()) == {CLOSE_BYTE}
    assert OPEN_BYTE not in h.all_bytes()
    log = h.log_text()
    assert "link lost" in log and "serial port reopened" in log, log


def test_the_guis_operator_override_opens_on_the_cable_and_is_not_withdrawn(harness):
    h = harness
    h.px4 = "ground"  # disarmed and landed: hanging on the cable
    h.location = 3  # Core: on the cable
    h.set_mission_modes(["cable_charging"])
    h.start_node()
    activate(h)
    h.board.gripper_status = GRIPPER_CLOSED
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_CLOSE and s.board_status == GRIPPER_CLOSED)
    time.sleep(1.0)

    # Without the override (mission trees, the MCP, the CLI): refused.
    refused = h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_OPEN)
    assert refused.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_REFUSED
    assert OPEN_BYTE not in h.all_bytes()

    # The GUI's Open: accepted and written, with a WARN naming what it overrode.
    mark = time.monotonic()
    accepted = h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_OPEN, operator_override=True)
    after = time.monotonic()
    assert accepted.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_SUCCESS, accepted.message
    assert "operator override" in accepted.message and "CLOSED (latched)" in accepted.message
    assert "disarmed" in accepted.message
    time.sleep(0.3)
    assert OPEN_BYTE in h.board.bytes_since(mark)
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_OPEN)
    log = h.log_text()
    assert "OPERATOR OVERRIDE" in log and "the board reports the gripper CLOSED (latched)" in log, log
    # The board keeps reporting CLOSED and PX4 disarmed: the OPEN is resent, never withdrawn.
    time.sleep(4.0)
    assert set(h.board.bytes_since(after)) == {OPEN_BYTE}
    assert h.commanded[-1].command == GripperCommandState.COMMAND_OPEN
    assert "withdrawn" not in h.commanded[-1].last_refusal_reason
    assert "withdrawn" not in h.log_text()
    # Nothing follows PX4's thrust for it: the setpoint subscription the
    # refused (gated) OPEN took goes away after its linger time.
    deadline = time.monotonic() + 10.0
    while h.node.count_subscribers("/fmu/out/vehicle_local_position_setpoint") and time.monotonic() < deadline:
        time.sleep(0.2)
    assert h.node.count_subscribers("/fmu/out/vehicle_local_position_setpoint") == 0
    assert h.commanded[-1].command == GripperCommandState.COMMAND_OPEN

    # A mission's (or the operator's) CLOSE ends it.
    closed = h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_CLOSE)
    after = time.monotonic()
    assert closed.gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_SUCCESS
    time.sleep(1.2)
    assert set(h.board.bytes_since(after)) == {CLOSE_BYTE}
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_CLOSE)
    assert h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_OPEN).gripper_command_response == \
        GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_REFUSED


def test_a_restart_after_an_operator_open_adopts_the_board_and_never_writes_open(harness):
    h = harness
    h.px4 = "ground"
    h.location = 3
    h.start_node()
    activate(h)
    h.board.gripper_status = GRIPPER_CLOSED
    h.wait_commanded(lambda s: s.board_status == GRIPPER_CLOSED)
    assert h.gripper_command(GripperCommand.Request.GRIPPER_COMMAND_OPEN, operator_override=True) \
        .gripper_command_response == GripperCommand.Response.GRIPPER_COMMAND_RESPONSE_SUCCESS
    # The board did not release (still CLOSED); the node is restarted.
    h.kill_node(signal.SIGKILL)
    mark = time.monotonic()
    h.start_node()
    activate(h)
    h.wait_commanded(lambda s: s.command == GripperCommandState.COMMAND_CLOSE and s.board_status == GRIPPER_CLOSED)
    time.sleep(2.0)
    assert h.board.bytes_since(mark) and set(h.board.bytes_since(mark)) == {CLOSE_BYTE}
    assert "adopted the board's state as the commanded state: close" in h.log_text()
