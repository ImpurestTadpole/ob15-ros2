"""config/twist_mux.yaml is the plan's priority table: unique priorities, the e-stop lock, and the launch wiring (no ROS needed for the YAML)."""
import importlib.util
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
CFG = yaml.safe_load((ROOT / "config" / "twist_mux.yaml").read_text())["twist_mux"]["ros__parameters"]

PLAN = {  # topic -> (priority, timeout)
    "/cmd_vel/teleop_joy": (100, 0.3), "/cmd_vel/teleop_foxglove": (90, 0.3), "/cmd_vel/dock": (60, 0.3),
    "/cmd_vel/policy": (50, 0.3), "/cmd_vel/nav": (10, 0.5),
}


def test_the_table_is_the_plans():
    got = {v["topic"]: (v["priority"], v["timeout"]) for v in CFG["topics"].values()}
    assert got == PLAN


def test_priorities_are_unique_and_below_the_lock():
    prios = [v["priority"] for v in CFG["topics"].values()]
    assert len(set(prios)) == len(prios)
    assert all(0 <= p < 255 for p in prios)


def test_the_estop_lock_is_present_and_beats_everything():
    locks = CFG["locks"]
    assert len(locks) == 1
    lock = next(iter(locks.values()))
    assert lock["topic"] == "/e_stop" and lock["priority"] == 255
    assert lock["priority"] > max(v["priority"] for v in CFG["topics"].values())


def test_no_input_is_the_limiter_or_output_topic():
    for v in CFG["topics"].values():
        assert v["topic"].startswith("/cmd_vel/") and v["topic"] not in ("/cmd_vel", "/cmd_vel_raw", "/cmd_vel_mux")


def test_a_timeout_is_set_for_every_input():
    assert all(0 < v["timeout"] <= 1.0 for v in CFG["topics"].values())


# ── launch wiring (needs the ROS launch packages) ───────────────────────────────────────────────────
launch_ros = pytest.importorskip("launch_ros")
pytest.importorskip("ament_index_python")


@pytest.fixture(scope="module")
def nb():
    spec = importlib.util.spec_from_file_location("nav_bringup_mux", ROOT / "launch" / "nav_bringup.launch.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_the_mux_node_is_started_and_remapped_to_cmd_vel_raw(nb):
    acts = nb.twist_mux_actions(True, str(ROOT / "config" / "twist_mux.yaml"), True)
    assert [type(a).__name__ for a in acts] == ["Node", "Node"]                  # twist_mux + cmd_vel_source
    assert [type(a).__name__ for a in nb.twist_mux_actions(True, "x.yaml", True, False)] == ["Node", "LogInfo"]
    text = (ROOT / "launch" / "nav_bringup.launch.py").read_text()
    assert '("cmd_vel_out", "/cmd_vel_raw")' in text and '"use_twist_mux"' in text and "twist_mux_actions(" in text


def test_disabled_or_missing_package_is_reported_not_fatal(nb):
    assert nb.twist_mux_actions(False, "x.yaml", True) == []
    acts = nb.twist_mux_actions(True, "x.yaml", False)
    assert len(acts) == 1 and type(acts[0]).__name__ == "LogInfo"
