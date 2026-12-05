"""STOP latches the e-stop: static checks on the node source (no ROS) and that Foxglove still cannot clear it."""
from pathlib import Path

SRC = (Path(__file__).resolve().parents[1] / "ob15_foxglove" / "ob15_api.py").read_text()


def test_stop_latches_after_the_base_is_zeroed_and_never_clears():
    body = SRC[SRC.index("    def _stop"):SRC.index("def main")]
    assert body.index("self.vel_pub.publish(zero)") < body.index("self._latch_estop()")       # task stopped and base zeroed first
    assert "trigger_estop" in SRC and "set_estop" not in SRC and "reset_estop" not in SRC       # assert-only: this node can never clear it
