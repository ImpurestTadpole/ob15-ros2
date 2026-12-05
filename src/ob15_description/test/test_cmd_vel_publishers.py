"""Nothing publishes /cmd_vel_raw (the limiter's input) except the arbiter chain: every driver publishes to a twist_mux input /cmd_vel/*.
A static scan of the sibling packages' sources (skipped when the test runs outside the source tree)."""
import re
from pathlib import Path

import pytest

SRC = Path(__file__).resolve().parents[2]
SKIP_DIRS = {"archive", "bob_1", "build", "install", "log", "test", "tests", "realsense-ros", "node_modules"}
PKGS = ("ob15_description", "ob15_foxglove", "ob15_mission", "robot_web_ui", "robot_lerobot_bridge", "skill_executor", "robot_zones", "self_collision_monitor")

# a skipif mark, NOT a module-level pytest.skip: with the pytest 6 here a module-level skip silently drops the whole directory's other tests
pytestmark = pytest.mark.skipif(not (SRC / "ob15_foxglove").is_dir(), reason="not run from the source tree")

PUB = re.compile(r"create_publisher\(\s*[\w.]+\s*,\s*[\"']/?(cmd_vel_raw|cmd_vel_mux|cmd_vel)[\"']")
CFG = re.compile(r"""["'](cmd_vel_topic|cmd_vel_out_topic)["']\s*,\s*["']/?cmd_vel_raw["']""")


def _py_files():
    for pkg in PKGS:
        for p in (SRC / pkg).rglob("*.py"):
            if not SKIP_DIRS & set(p.relative_to(SRC / pkg).parts):
                yield p


def test_no_node_publishes_the_limiter_input_or_the_final_cmd_vel():
    bad = [str(p.relative_to(SRC)) for p in _py_files() if PUB.search(p.read_text())]
    assert bad == [], f"publishes /cmd_vel_raw, /cmd_vel_mux or /cmd_vel directly: {bad}"


def test_only_the_gate_publishes_the_limiter_input():
    pubs = sorted(p.name for p in (SRC / "robot_safety" / "robot_safety").glob("*.py") if 'create_publisher(Twist, pre + "/cmd_vel_raw"' in p.read_text())
    assert pubs == ["cmd_vel_gate.py"], pubs


def test_no_default_parameter_points_a_driver_at_the_limiter_input():
    bad = [str(p.relative_to(SRC)) for p in _py_files() if CFG.search(p.read_text())]
    assert bad == [], bad


def test_the_nav2_smoother_output_is_the_nav_mux_input():
    text = (SRC / "ob15_description" / "launch" / "navigation.launch.py").read_text()
    assert '("cmd_vel_smoothed", "/cmd_vel/nav")' in text and '"/cmd_vel_raw"' not in text.replace("/cmd_vel_raw ->", "")
