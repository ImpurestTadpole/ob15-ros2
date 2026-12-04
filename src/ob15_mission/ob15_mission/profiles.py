"""Policy profiles: turn a ``policy`` subtask into the command line that runs it (no ROS imports).

policies.yaml:

  defaults:
    conda_sh: ~/miniforge3/etc/profile.d/conda.sh
    conda_env: lerobot
    workdir: ~/lerobot
    rollout_args: [...]          # appended to every lerobot-rollout profile
  profiles:
    blockpass_pi05:
      task: "picking block up with the right arm ..."
      duration_s: 60
      fps: 30
      rollout_args: [...]        # profile-specific flags (rename map, inference mode, ...)
    handoff_check:
      command: ["python", "~/ros2_ws/src/ob15_mission/scripts/handoff_check.py"]   # any command instead of a rollout

A subtask may override ``task``, ``duration_s`` and ``fps`` in its params, and add ``extra_args``.
"""

from __future__ import annotations

import os
import re
import shlex
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping

import yaml


class ProfileError(ValueError):
    pass


@dataclass(frozen=True)
class PolicyRun:
    profile: str
    argv: list[str]          # full command, ready for subprocess (bash -c wrapper)
    timeout_s: float         # hard limit for the whole subprocess
    task: str
    duration_s: float


def load_profiles(path: str | Path) -> dict[str, Any]:
    p = Path(path).expanduser()
    data = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
    if not isinstance(data.get("profiles"), Mapping) or not data["profiles"]:
        raise ProfileError(f"{p}: no 'profiles' section")
    return data


def _exp(s: str) -> str:
    return os.path.expanduser(str(s))


_ENV_REF = re.compile(r"\$\{([A-Za-z_][A-Za-z0-9_]*)\}")


def expand_env(s: str, env: Mapping[str, str] | None = None) -> str:
    """Replace ${NAME} with the environment variable, so addresses stay out of the repository. An unset variable is an error, never an empty string."""
    env = os.environ if env is None else env

    def sub(m: "re.Match[str]") -> str:
        v = env.get(m.group(1), "")
        if not v:
            raise ProfileError(f"environment variable {m.group(1)} is not set (policies.yaml uses ${{{m.group(1)}}}); set it where the mission node runs")
        return v
    return _ENV_REF.sub(sub, str(s))


def build_run(data: Mapping[str, Any], params: Mapping[str, Any], *, startup_grace_s: float = 120.0) -> PolicyRun:
    name = params.get("profile")
    profiles = data.get("profiles", {})
    if not isinstance(name, str) or name not in profiles:
        raise ProfileError(f"unknown policy profile {name!r}; known: {', '.join(sorted(profiles))}")
    prof: Mapping[str, Any] = profiles[name]
    d: Mapping[str, Any] = data.get("defaults", {}) or {}
    task = str(params.get("task") or prof.get("task") or "")
    duration = float(params.get("duration_s", prof.get("duration_s", d.get("duration_s", 60))))
    if not duration > 0:
        raise ProfileError("duration_s must be > 0 (an unbounded rollout would never hand the robot back)")
    fps = int(params.get("fps", prof.get("fps", d.get("fps", 30))))
    extra = [str(a) for a in params.get("extra_args", [])]

    if "command" in prof:
        inner = [_exp(a) if a.startswith("~") else str(a) for a in prof["command"]] + extra
    else:
        if not task:
            raise ProfileError(f"profile {name!r} needs a task (profile or subtask params)")
        inner = ["lerobot-rollout", "--strategy.type=base", "--interactive=false",
                 f"--fps={fps}", f"--duration={duration:g}", f"--task={task}"]
        inner += [expand_env(a) for a in d.get("rollout_args", [])]
        inner += [expand_env(a) for a in prof.get("rollout_args", [])]
        inner += extra
    pre = [str(c) for c in prof.get("preflight", d.get("preflight", []))]
    conda_sh = _exp(d.get("conda_sh", "~/miniforge3/etc/profile.d/conda.sh"))
    env = str(prof.get("conda_env", d.get("conda_env", "lerobot")))
    workdir = _exp(prof.get("workdir", d.get("workdir", "~")))
    # ROS's PYTHONPATH/AMENT vars break pydantic in the lerobot env: start from a clean slate.
    script = (f"unset PYTHONPATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH; "
              f"source {shlex.quote(conda_sh)} && conda activate {shlex.quote(env)} && "
              f"cd {shlex.quote(workdir)} && ")
    for c in pre:
        script += f"{c} && "
    script += "exec " + " ".join(shlex.quote(a) for a in inner)
    timeout = float(prof.get("timeout_s", duration + startup_grace_s))
    return PolicyRun(name, ["bash", "-c", script], timeout, task, duration)
