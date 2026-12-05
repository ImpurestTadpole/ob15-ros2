from robot_safety.footprint_watch import FootprintWatch


def test_nothing_heard_is_fine_during_the_grace_then_missing():
    w = FootprintWatch(started=100.0)
    assert w.ok(100.0) and w.ok(103.0) and not w.ok(103.1)


def test_a_steady_publisher_is_ok_and_a_silent_one_is_missing_after_the_stale_time():
    w = FootprintWatch(started=0.0)
    for t in (1.0, 1.2, 1.4):
        w.on_msg(t)
    assert w.ok(2.3) and not w.ok(2.5)


def test_edges_are_reported_once_and_recovery_too():
    w = FootprintWatch(started=0.0)
    assert w.edge(0.5) == ""                    # first look: no edge
    assert w.edge(2.0) == "" and w.edge(3.5) == "missing" and w.edge(4.0) == ""
    w.on_msg(4.1)
    assert w.edge(4.2) == "recovered" and w.edge(4.3) == ""
