"""Run a mission graph against backend executors and always run the restore step (no ROS).

Mirrors ohho-omnibot's sim_mission_runner semantics:
  * every subtask is announced ``queued`` first, then ``running`` and a terminal status;
  * a failure publishes ONE replan request and every later subtask is ``skipped``;
  * the restore callback (hand buses/camera back to ROS, stop the base) runs on every exit,
    including exceptions and an operator stop, and is retried until it confirms.
"""

from __future__ import annotations

import time
import traceback
from dataclasses import asdict, dataclass, field
from typing import Any, Callable, Mapping

from ob15_mission.graph import BACKENDS, load_graph, order_subtasks

UNAVAILABLE = "backend unavailable"


@dataclass
class Outcome:
    ok: bool
    reason: str               # short: succeeded, aborted, timeout, rejected, exit_code, stopped, ...
    message: str = ""
    data: dict[str, Any] = field(default_factory=dict)


@dataclass
class SubtaskRecord:
    id: str
    backend: str
    status: str = "queued"     # queued | running | done | failed | skipped
    reason: str = ""
    message: str = ""
    started: float | None = None
    ended: float | None = None
    data: dict[str, Any] = field(default_factory=dict)


@dataclass
class MissionRecord:
    mission: str
    ok: bool = False
    subtasks: list[SubtaskRecord] = field(default_factory=list)
    failed_subtask: str = ""
    restore_confirmed: bool = False
    restore_attempts: int = 0
    restore_message: str = ""
    started: float = 0.0
    ended: float = 0.0

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


class StopRequested(Exception):
    """Operator stop (topic or signal) -- ends the mission, restore still runs."""


Executor = Callable[[Mapping[str, Any], Callable[[float], None]], Outcome]


def _event(mission: str, rec: SubtaskRecord, **extra: Any) -> dict[str, Any]:
    ev = {"mission": mission, "subtask": rec.id, "backend": rec.backend, "status": rec.status,
          "reason": rec.reason, "message": rec.message, "t": time.time()}
    ev.update(extra)
    return ev


def execute_graph(
    graph: Mapping[str, Any] | str,
    executors: Mapping[str, Executor],
    *,
    on_event: Callable[[dict[str, Any]], None] | None = None,
    on_replan: Callable[[dict[str, Any]], None] | None = None,
    should_stop: Callable[[], bool] = lambda: False,
) -> MissionRecord:
    g = load_graph(graph)
    name = str(g.get("name") or g.get("mission") or "mission")
    emit = on_event or (lambda _e: None)
    record = MissionRecord(mission=name, started=time.time())
    ordered = order_subtasks(g["subtasks"])
    recs = {t["id"]: SubtaskRecord(t["id"], t["backend"]) for t in ordered}
    record.subtasks = [recs[t["id"]] for t in ordered]
    for t in ordered:
        emit(_event(name, recs[t["id"]]))

    failed: str = ""
    for task in ordered:
        rec = recs[task["id"]]
        if failed or should_stop():
            rec.status, rec.reason = "skipped", ("stopped" if should_stop() and not failed else f"after {failed}")
            emit(_event(name, rec))
            continue
        bad_dep = next((d for d in task.get("depends_on", []) if recs[d].status != "done"), None)
        if bad_dep:
            rec.status, rec.reason = "skipped", f"dependency {bad_dep} not done"
            emit(_event(name, rec))
            continue
        rec.status, rec.started = "running", time.time()
        emit(_event(name, rec))
        executor = executors.get(task["backend"]) if task["backend"] in BACKENDS else None
        try:
            if executor is None:
                out = Outcome(False, "unavailable", UNAVAILABLE)
            else:
                out = executor(task, lambda p, _r=rec: emit(_event(name, _r, progress=round(float(p), 3))))
        except StopRequested as exc:
            out = Outcome(False, "stopped", str(exc) or "operator stop")
        except Exception as exc:  # an executor bug must still end in a terminal status + restore
            out = Outcome(False, "error", f"{type(exc).__name__}: {exc}",
                          {"traceback": traceback.format_exc(limit=6)})
        rec.ended = time.time()
        rec.reason, rec.message, rec.data = out.reason, out.message, dict(out.data)
        rec.status = "done" if out.ok else "failed"
        emit(_event(name, rec))
        if not out.ok:
            failed = rec.id
            record.failed_subtask = rec.id
            if on_replan is not None and out.reason != "stopped":
                on_replan({"mission": name, "failed_subtask": rec.id, "reason": out.reason,
                           "message": out.message,
                           "remaining": [t["id"] for t in ordered[ordered.index(task) + 1:]],
                           "t": time.time()})
    record.ok = not failed and all(r.status == "done" for r in record.subtasks)
    record.ended = time.time()
    return record


def run_and_restore(
    graph: Mapping[str, Any] | str,
    executors: Mapping[str, Executor],
    restore: Callable[[], tuple[bool, str]],
    *,
    attempts: int = 10,
    retry_delay_s: float = 1.0,
    on_event: Callable[[dict[str, Any]], None] | None = None,
    on_replan: Callable[[dict[str, Any]], None] | None = None,
    should_stop: Callable[[], bool] = lambda: False,
) -> MissionRecord:
    """Run the graph; then call ``restore`` until it reports success (or attempts run out)."""
    record: MissionRecord | None = None
    error: BaseException | None = None
    try:
        record = execute_graph(graph, executors, on_event=on_event, on_replan=on_replan,
                               should_stop=should_stop)
    except BaseException as exc:  # includes KeyboardInterrupt: restore must still run
        error = exc
    finally:
        ok, msg, used = False, "", 0
        for used in range(1, attempts + 1):
            try:
                ok, msg = restore()
            except Exception as exc:
                ok, msg = False, f"{type(exc).__name__}: {exc}"
            if ok:
                break
            time.sleep(retry_delay_s)
        if record is None:
            record = MissionRecord(mission="mission", ok=False, started=time.time(), ended=time.time())
            record.failed_subtask = f"(not started: {type(error).__name__}: {error})" if error else ""
        record.restore_confirmed, record.restore_message, record.restore_attempts = ok, msg, used
    if error is not None and not isinstance(error, Exception):
        raise error  # KeyboardInterrupt / SystemExit after restoring
    if error is not None:
        record.ok = False
    return record
