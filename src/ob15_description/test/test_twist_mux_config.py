"""config/twist_mux.yaml is the plan's priority table: unique priorities, the e-stop lock, and the launch wiring (no ROS needed for the YAML)."""
import importlib.util
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
CFG = yaml.safe_load((ROOT / "config" / "twist_mux.yaml").read_text())["twist_mux"]["ros__parameters"]

PLAN = {  # topic -> (priority, timeout)
    "/cmd_vel/teleop_joy": (100, 0.3), "/cmd_vel/teleop_foxglove": (90, 0.3), "/cmd_vel/dock": (60, 0.3), "/cmd_vel/hold": (55, 0.3),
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
    assert '("cmd_vel_out", output)' in text and 'output="/cmd_vel_raw"' in text and '"use_twist_mux"' in text and "twist_mux_actions(" in text


def test_disabled_or_missing_package_is_reported_not_fatal(nb):
    assert nb.twist_mux_actions(False, "x.yaml", True) == []
    acts = nb.twist_mux_actions(True, "x.yaml", False)
    assert len(acts) == 1 and type(acts[0]).__name__ == "LogInfo"


def test_collision_monitor_actions_and_refusal(nb):
    cfg = str(ROOT / "config" / "collision_monitor.yaml")
    acts = nb.collision_monitor_actions(True, cfg, "mux.yaml", True, True, True)
    assert [type(a).__name__ for a in acts] == ["Node"] * 5
    assert nb.collision_monitor_actions(False, cfg, "mux.yaml", True, True, True) == []
    for kw in ((False, True), (True, False), (False, False)):
        with pytest.raises(RuntimeError) as e:
            nb.collision_monitor_actions(True, cfg, "mux.yaml", True, *kw)
        assert "use_collision_monitor:=false" in str(e.value)


def test_the_mux_output_follows_the_monitor_switch(nb):
    text = (ROOT / "launch" / "nav_bringup.launch.py").read_text()
    assert 'output="/cmd_vel_mux" if use_monitor else "/cmd_vel_raw"' in text and '"use_collision_monitor"' in text
    acts = nb.twist_mux_actions(True, "x.yaml", True, True, output="/cmd_vel_mux")
    assert type(acts[0]).__name__ == "Node"


def test_the_monitor_config_wires_the_gate_topics_and_sources():
    import yaml as _y
    c = _y.safe_load((ROOT / "config" / "collision_monitor.yaml").read_text())["collision_monitor"]["ros__parameters"]
    assert c["cmd_vel_in_topic"] == "/cmd_vel_mux" and c["cmd_vel_out_topic"] == "/cmd_vel_safe"
    assert c["base_frame_id"] == "base_link" and c["observation_sources"] == ["scan", "depth_cloud"]
    assert c["scan"]["topic"] == "/scan_filtered" and c["depth_cloud"]["topic"].endswith("points_self_filtered")
    assert c["source_timeout"] <= 1.0                    # Humble IGNORES a silent source (measured); the gate watchdog (1 s) is what stops the base


def test_footprint_pub_is_respawned_and_the_source_node_watches_it_only_with_the_monitor(nb):
    text = (ROOT / "launch" / "nav_bringup.launch.py").read_text()
    i = text.index('executable="footprint_pub"')
    assert "respawn=True, respawn_delay=2.0" in text[i:i + 400]
    assert "watch_footprint=use_monitor" in text and '"watch_footprint": bool(watch_footprint)' in text
    assert [type(a).__name__ for a in nb.twist_mux_actions(True, "x.yaml", True, True, watch_footprint=True)] == ["Node", "Node"]


def test_the_scan_self_filter_is_launched_respawned_and_feeds_the_monitor_not_the_costmaps():
    text = (ROOT / "launch" / "nav_bringup.launch.py").read_text()
    i = text.index('executable="scan_self_filter"')
    assert "respawn=True, respawn_delay=2.0" in text[i:i + 300]
    for f in ("nav2_params.yaml", "slam_toolbox.yaml", "slam_toolbox_mapping.yaml"):                  # nothing but the monitor reads /scan_filtered
        assert "scan_filtered" not in (ROOT / "config" / f).read_text(), f
