"""The mapping parameter file differs from the default in exactly the intended values, and slam_params:= is wired through both launch files."""
import importlib.util
import pathlib

import pytest
import yaml

PKG = pathlib.Path(__file__).parent.parent
EXPECTED_DIFF = {"minimum_travel_distance": 0.06, "minimum_time_interval": 0.30, "occupancy_threshold": 0.30}


def params(name):
    return yaml.safe_load((PKG / "config" / name).read_text())["slam_toolbox"]["ros__parameters"]


def load_launch(name):
    pytest.importorskip("launch_ros")
    spec = importlib.util.spec_from_file_location(name.replace(".", "_"), PKG / "launch" / name)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_mapping_file_changes_only_the_intended_values():
    base, mapping = params("slam_toolbox.yaml"), params("slam_toolbox_mapping.yaml")
    assert set(base) == set(mapping)                                   # no typo'd or missing key
    assert {k: mapping[k] for k in mapping if mapping[k] != base[k]} == EXPECTED_DIFF


def test_mapping_file_respects_the_karto_limits():
    m = params("slam_toolbox_mapping.yaml")
    assert 0.005 <= m["correlation_search_space_smear_deviation"] <= 0.1      # Karto aborts outside this
    assert m["minimum_travel_distance"] >= 0.05 and m["minimum_time_interval"] >= 0.22    # the #642 guard rails in the file's header
    assert m["mode"] == "mapping" and m["do_loop_closing"] is True


def test_resolve_slam_params(tmp_path):
    nav = load_launch("navigation.launch.py")
    share = tmp_path
    (share / "config").mkdir()
    (share / "config" / "slam_toolbox.yaml").write_text("x: 1")
    (share / "config" / "slam_toolbox_mapping.yaml").write_text("x: 2")
    other = tmp_path / "mine.yaml"
    other.write_text("x: 3")
    assert nav.resolve_slam_params("", str(share)).endswith("config/slam_toolbox.yaml")
    assert nav.resolve_slam_params("slam_toolbox_mapping.yaml", str(share)).endswith("config/slam_toolbox_mapping.yaml")
    assert nav.resolve_slam_params(str(other), str(share)) == str(other)
    with pytest.raises(RuntimeError):
        nav.resolve_slam_params("typo.yaml", str(share))
    with pytest.raises(RuntimeError):
        nav.resolve_slam_params(str(tmp_path / "none.yaml"), str(share))


@pytest.mark.parametrize("name", ["navigation.launch.py", "nav_bringup.launch.py"])
def test_slam_params_is_a_launch_argument_in_both_files(name):
    from launch.actions import DeclareLaunchArgument
    ld = load_launch(name).generate_launch_description()
    args = {e.name: e for e in ld.entities if isinstance(e, DeclareLaunchArgument)}
    assert "slam_params" in args and args["slam_params"].default_value[0].text == ""


def test_nav_bringup_forwards_slam_params():
    src = (PKG / "launch" / "nav_bringup.launch.py").read_text()
    assert '"slam_params": LaunchConfiguration("slam_params")' in src
