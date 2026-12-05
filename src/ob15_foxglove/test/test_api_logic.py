

def test_stop_summary_says_the_estop_is_latched_or_that_it_is_not():
    from ob15_foxglove.api_logic import stop_summary
    ok, msg = stop_summary({"mission": "sent", "nav2": "ok"}, "ok")
    assert ok and msg.startswith("stopped and e-stop latched: clear it to move again")
    for why in ("not running", "no answer", "refused: x"):
        ok, msg = stop_summary({"mission": "sent"}, why)
        assert not ok and "NOT latched" in msg and why in msg and "hardware e-stop" in msg
