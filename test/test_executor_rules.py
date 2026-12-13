"""Which executors III processes may spin (docs/runtime-launch-and-node-graph.md section 5).

III code creates and destroys timers, subscriptions, services and clients
from threads other than the one waiting in the node's executor (behavior-tree
threads, ingress threads, lifecycle transitions on another executor thread).
The wait-set executors (III's MultiThreadedExecutor, rclcpp's and rclpy's
single- and multi-threaded executors) service such entities in every
interleaving (test/utils/executor_entity_wakeup_test.cpp, N96).

rclcpp 28.1.x's EventsExecutor does not: it never services an entity created
at the handle address of one destroyed since its last refresh (a stop timer
replaced, a subscription re-made), and nothing reports it. Only the flight
recorder may use it: rosbag2's recorder adds subscriptions while it spins and
destroys none until it stops. A new use needs the same argument, written next
to it, and an entry here.

Scans this package and, inside the workspace, the other III packages whose
processes run on the aircraft (Mission, Configuration, Supervision, the
charger/gripper driver).
"""

from pathlib import Path
import re

PACKAGE = Path(__file__).resolve().parents[1]
SIBLINGS = (
    "III-Drone-Mission",
    "III-Drone-Configuration",
    "III-Drone-Supervision",
    "magnetic-charger-gripper-ros2",
)
SUFFIXES = {".cpp", ".hpp", ".h", ".py"}
SKIPPED_DIRS = {"test", "tests", "build", "install", "log", ".git"}

# rclcpp's experimental::executors::EventsExecutor and rclpy's
# rclpy.experimental.EventsExecutor.
EVENTS_EXECUTOR = re.compile(r"\bEventsExecutor\b|events_executor")

# (repository directory, path inside it) of every allowed use.
ALLOWED = {
    ("III-Drone-Core", "src/utils/flight_recorder/flight_recorder_main.cpp"),
}


def _roots() -> dict[str, Path]:
    """Repository name -> directory (this package under its repository name)."""
    roots = {"III-Drone-Core": PACKAGE}
    for sibling in SIBLINGS:
        if (PACKAGE.parent / sibling).is_dir():
            roots[sibling] = PACKAGE.parent / sibling
    return roots


def _sources(root: Path):
    for path in sorted(root.rglob("*")):
        if path.suffix not in SUFFIXES or not path.is_file():
            continue
        if SKIPPED_DIRS.intersection(path.relative_to(root).parts[:-1]):
            continue
        yield path


def _uses() -> set[tuple[str, str]]:
    uses = set()
    for name, root in _roots().items():
        for path in _sources(root):
            for line in path.read_text(errors="replace").splitlines():
                stripped = line.strip()
                if stripped.startswith(("//", "*", "/*", "#")) and not stripped.startswith("#include"):
                    continue
                if EVENTS_EXECUTOR.search(line):
                    uses.add((name, path.relative_to(root).as_posix()))
                    break
    return uses


def test_only_the_flight_recorder_spins_the_events_executor():
    unexpected = sorted(_uses() - ALLOWED)
    assert not unexpected, (
        "rclcpp 28.1.x's EventsExecutor never services an entity created at the address of one "
        "destroyed since its last refresh (docs/runtime-launch-and-node-graph.md section 5). "
        "Spin these on III's MultiThreadedExecutor or an rclcpp/rclpy single- or multi-threaded "
        f"executor, or justify and allow them in {Path(__file__).name}: {unexpected}"
    )


def test_the_allowed_uses_still_exist():
    # A stale entry would let a new use slip in under an old name.
    present = _roots()
    stale = sorted(entry for entry in ALLOWED if entry[0] in present and entry not in _uses())
    assert not stale, f"allowed EventsExecutor uses that no longer exist: {stale}"
