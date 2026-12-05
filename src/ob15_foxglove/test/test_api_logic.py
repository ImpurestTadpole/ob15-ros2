

def test_stop_summary_says_the_estop_is_latched_or_that_it_is_not():
    from ob15_foxglove.api_logic import stop_summary
    ok, msg = stop_summary({"mission": "sent", "nav2": "ok"}, "ok")
    assert ok and msg.startswith("stopped and e-stop latched: clear it to move again")
    for why in ("not running", "no answer", "refused: x"):
        ok, msg = stop_summary({"mission": "sent"}, why)
        assert not ok and "NOT latched" in msg and why in msg and "hardware e-stop" in msg


def test_source_line_warns_when_the_collision_monitor_footprint_is_missing():
    from ob15_foxglove.api_logic import merge_status, source_line
    assert source_line({"source": "none", "passes": False, "footprint_ok": True}) == ""
    assert source_line({"source": "none", "passes": False, "footprint_ok": None}) == ""                       # not watched (monitor disabled)
    assert source_line({"source": "none", "passes": False, "footprint_ok": False}).startswith("collision monitor: no footprint")
    both = source_line({"source": "nav", "passes": True, "moving": True, "footprint_ok": False})
    assert both.startswith("driving: nav | collision monitor: no footprint")
    assert "no footprint" in merge_status(False, None, None, None, None, cmd_source={"source": "none", "passes": False, "footprint_ok": False})["detail"]


def test_gate_events_show_in_the_status_detail():
    from ob15_foxglove.api_logic import gate_event_line, merge_status
    assert gate_event_line(None) == "" and gate_event_line({"kind": "x"}) == ""
    assert gate_event_line({"kind": "closed", "why": "footprint stale", "count": 2}) == "MONITOR PATH CLOSED (2 in 5 min): footprint stale"
    assert gate_event_line({"kind": "reopened", "why": "back"}) == "monitor path reopened: back"
    assert gate_event_line({"kind": "estop_latch", "why": "4 closures"}).startswith("E-STOP LATCHED by the gate")
    d = merge_status(False, None, None, None, None, gate_event={"kind": "closed", "why": "footprint stale", "count": 1})["detail"]
    assert "MONITOR PATH CLOSED" in d
