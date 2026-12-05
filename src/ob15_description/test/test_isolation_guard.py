"""conftest.py refuses rclpy.init on an un-isolated environment (the live robot's domain)."""
import subprocess
import sys
from pathlib import Path

import pytest

pytest.importorskip("rclpy")
CONF = Path(__file__).with_name("conftest.py")
CODE = ("import runpy, rclpy; runpy.run_path(%r); " % str(CONF)) + "\ntry:\n    rclpy.init(); print('INIT')\nexcept RuntimeError as e:\n    print('REFUSED', e)\n"


def _run(env_extra):
    import os
    env = {k: v for k, v in os.environ.items() if k not in ("ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY")}
    env.update(env_extra)
    return subprocess.run([sys.executable, "-c", CODE], env=env, capture_output=True, text=True, timeout=60).stdout


@pytest.mark.parametrize("env", [{}, {"ROS_LOCALHOST_ONLY": "1"}, {"ROS_LOCALHOST_ONLY": "1", "ROS_DOMAIN_ID": "0"}, {"ROS_DOMAIN_ID": "77"}])
def test_refuses_without_localhost_and_a_private_domain(env):
    assert "REFUSED" in _run(env)


def test_allows_an_isolated_environment():
    assert "INIT" in _run({"ROS_LOCALHOST_ONLY": "1", "ROS_DOMAIN_ID": "77"})
