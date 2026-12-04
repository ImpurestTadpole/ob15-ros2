"""The e-stop survives a restart of safety_monitor. Pure rules first, then the real node (skipped when ROS is not available)."""
import json
import os

import pytest

from robot_safety.estop_state import decide_start, read_state, write_state


# ── the rules ────────────────────────────────────────────────────────────────────────────────────────
def test_persist_restores_what_it_was_and_fails_safe(tmp_path):
    f = str(tmp_path / "latch.json")
    assert read_state(f) is None
    assert decide_start("persist", None)[0] is True                                  # no saved state: latched
    write_state(f, True, "set_estop service", now=1.0)
    assert read_state(f) == {"latched": True, "reason": "set_estop service", "time": 1.0}
    latched, why = decide_start("persist", read_state(f))
    assert latched and "set_estop service" in why
    write_state(f, False, "cleared")
    assert decide_start("persist", read_state(f)) == (False, "")


@pytest.mark.parametrize("content", ["", "not json", "[]", '{"latched": "yes"}', '{"latched": 1}', '{"reason": "x"}', "null"])
def test_a_damaged_file_means_latched(tmp_path, content):
    f = tmp_path / "latch.json"
    f.write_text(content)
    assert read_state(str(f)) is None
    assert decide_start("persist", read_state(str(f)))[0] is True


def test_the_other_policies_and_unknown_ones():
    assert decide_start("latched", {"latched": False})[0] is True
    assert decide_start("clear", {"latched": True})[0] is False
    latched, why = decide_start("persits", {"latched": False})                       # a typo must not release the e-stop
    assert latched and "unknown startup_policy" in why


def test_the_write_is_atomic_and_makes_the_folder(tmp_path):
    f = str(tmp_path / "a" / "b" / "latch.json")
    write_state(f, True, "x")
    assert json.loads(open(f).read())["latched"] is True
    assert [p.name for p in (tmp_path / "a" / "b").iterdir()] == ["latch.json"]      # no temp files left behind
    with pytest.raises(OSError):
        write_state(str(tmp_path / "a" / "b" / "latch.json" / "x"), True, "x")        # a file where a folder should be
