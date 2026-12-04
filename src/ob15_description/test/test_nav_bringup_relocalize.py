"""nav_bringup starts the relocalize node with the stack (localize mode only). Needs the ROS launch packages; skipped without them."""
import importlib.util
from pathlib import Path

import pytest

pytest.importorskip("launch_ros")
pytest.importorskip("ament_index_python")

LAUNCH = Path(__file__).resolve().parents[1] / "launch" / "nav_bringup.launch.py"


@pytest.fixture(scope="module")
def nb():
    spec = importlib.util.spec_from_file_location("nav_bringup_under_test", LAUNCH)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_localize_mode_starts_relocalize_on_the_same_map(nb):
    acts = nb.relocalize_actions("localize", "/maps/room.yaml", True, True)
    assert len(acts) == 1 and type(acts[0]).__name__ == "Node"


def test_not_started_in_slam_mode_without_a_map_or_when_disabled(nb):
    assert nb.relocalize_actions("slam", "", True, True) == []
    assert nb.relocalize_actions("slam", "/maps/room.yaml", True, True) == []
    assert nb.relocalize_actions("localize", "", True, True) == []
    assert nb.relocalize_actions("localize", "/maps/room.yaml", False, True) == []


def test_a_missing_ob15_mission_package_is_reported_not_fatal(nb):
    acts = nb.relocalize_actions("localize", "/maps/room.yaml", True, False)
    assert len(acts) == 1 and type(acts[0]).__name__ == "LogInfo"


def test_the_launch_argument_and_the_wiring_exist(nb):
    text = LAUNCH.read_text()
    assert '"use_relocalize"' in text and "relocalize_actions(" in text and 'executable="relocalize"' in text
