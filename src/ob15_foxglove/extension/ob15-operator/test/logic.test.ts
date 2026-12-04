import { describe, expect, it, vi } from "vitest";

import { OperatorApi } from "../src/api";
import {
  confirmState,
  CONFIRM_MS,
  doTaskOutcome,
  estopBadge,
  formatRemaining,
  goBlock,
  goRequest,
  keepChoice,
  modeBadge,
  movementBlock,
  saveMapRequest,
  savePositionRequest,
  statusLine,
  taskBlock,
  taskRequest,
  validName,
} from "../src/logic";
import type { Position, Status, TaskInfo } from "../src/types";

const idle: Status = { mode: "idle", phase: "", zone: "", task: "", last_error: "", detail: "", estop: false, estop_known: true, remaining_m: NaN };
const pos = (o: Partial<Position> = {}): Position => ({ name: "a", x: 1, y: 2, yaw_deg: 0, map_id: "m@1", usable: true, reason: "", note: "", ...o });
const task = (o: Partial<TaskInfo> = {}): TaskInfo => ({ name: "blockpass", station: "s", zone: "z", policy: "p", task: "t", duration_s: 60, runnable: true, reason: "", ...o });

describe("movement is only offered when the robot would accept it", () => {
  it("needs a status, a known and clear e-stop, and an idle robot", () => {
    expect(movementBlock(undefined)).toMatch(/no \/ob15\/status/);
    expect(movementBlock({ ...idle, estop_known: false })).toMatch(/unknown/);
    expect(movementBlock({ ...idle, estop: true })).toMatch(/latched/);
    expect(movementBlock({ ...idle, mode: "navigating" })).toMatch(/busy \(navigating\)/);
    expect(movementBlock({ ...idle, mode: "going_to_zone" })).toMatch(/going to zone/);
    expect(movementBlock(idle)).toBe("");
  });
  it("GO needs a usable position, and says why not", () => {
    expect(goBlock(idle, undefined)).toMatch(/choose/);
    expect(goBlock(idle, pos({ usable: false, reason: "recorded on map x" }))).toBe("recorded on map x");
    expect(goBlock({ ...idle, estop: true }, pos())).toMatch(/latched/);
    expect(goBlock(idle, pos())).toBe("");
  });
  it("a task plan needs only a runnable task; a start needs the robot ready", () => {
    expect(taskBlock({ ...idle, estop: true }, task(), true)).toBe("");
    expect(taskBlock({ ...idle, estop: true }, task(), false)).toMatch(/latched/);
    expect(taskBlock(idle, task({ runnable: false, reason: "wrong map" }), true)).toBe("wrong map");
    expect(taskBlock(idle, undefined, false)).toMatch(/choose/);
    expect(taskBlock(idle, task(), false)).toBe("");
  });
});

describe("choices and labels", () => {
  it("keeps the current choice, else the first usable one, else the first", () => {
    const ps = [pos({ name: "a", usable: false }), pos({ name: "b" }), pos({ name: "c" })];
    expect(keepChoice(ps, "c", (p) => p.usable)).toBe("c");
    expect(keepChoice(ps, "gone", (p) => p.usable)).toBe("b");
    expect(keepChoice([pos({ usable: false })], "", (p) => p.usable)).toBe("a");
    expect(keepChoice([], "x", () => true)).toBe("");
  });
  it("names", () => {
    for (const ok of ["a", "my_spot-2", "A1"]) expect(validName(ok)).toBe(true);
    for (const bad of ["", "a b", "../x", "-a", "_a", "x".repeat(41), "a.b"]) expect(validName(bad)).toBe(false);
  });
  it("status text", () => {
    expect(statusLine(undefined)).toMatch(/waiting/);
    expect(statusLine(idle)).toBe("Ready");
    expect(statusLine({ ...idle, mode: "navigating", detail: "saved position a", remaining_m: 1.25 })).toBe("Driving: saved position a (1.3 m left)");
    expect(statusLine({ ...idle, mode: "task", task: "blockpass", phase: "dock" })).toBe("Task blockpass: dock");
    expect(statusLine({ ...idle, mode: "going_to_zone", zone: "kitchen" })).toBe("Driving to zone kitchen");
    expect(formatRemaining(NaN)).toBe("");
    expect(formatRemaining(0)).toBe("");
  });
  it("badges never show a latched or unknown e-stop as fine", () => {
    expect(estopBadge(undefined).tone).toBe("warn");
    expect(estopBadge({ ...idle, estop_known: false }).tone).toBe("warn");
    expect(estopBadge({ ...idle, estop: true })).toEqual({ text: "E-STOP LATCHED", tone: "bad" });
    expect(estopBadge(idle).tone).toBe("ok");
    expect(modeBadge(idle).tone).toBe("ok");
    expect(modeBadge({ ...idle, mode: "task" }).tone).toBe("busy");
    expect(modeBadge(undefined).tone).toBe("warn");
  });
  it("START has to be confirmed within a few seconds", () => {
    expect(confirmState(undefined, 1000)).toBe("idle");
    expect(confirmState(1000, 1000 + CONFIRM_MS)).toBe("armed");
    expect(confirmState(1000, 1001 + CONFIRM_MS)).toBe("idle");
  });
});

describe("requests carry every field of the service and never move by accident", () => {
  it("do_task", () => {
    expect(goRequest("a", false)).toEqual({ waypoint: "a", zone: "", task: "", skip_policy: false, dry_run: false });
    expect(goRequest("a", true).dry_run).toBe(true);
    expect(taskRequest("blockpass", true)).toEqual({ task: "blockpass", zone: "", waypoint: "", skip_policy: false, dry_run: true });
  });
  it("saves trim the name and pass overwrite exactly", () => {
    expect(savePositionRequest(" spot ", false)).toEqual({ name: "spot", overwrite: false });
    expect(saveMapRequest("map1", true)).toEqual({ name: "map1", overwrite: true });
  });
});

describe("replies", () => {
  it("do_task: accepted only when true", () => {
    expect(doTaskOutcome({ accepted: true, message: "ok", steps: ["a", "b"] }, 1)).toEqual({ ok: true, message: "ok", steps: ["a", "b"], at: 1 });
    expect(doTaskOutcome({ accepted: false, message: "busy" }, 1).ok).toBe(false);
    expect(doTaskOutcome(undefined, 1)).toEqual({ ok: false, message: "no reply", steps: [], at: 1 });
    expect(doTaskOutcome({ message: "x" }, 1).ok).toBe(false);
  });
});

describe("OperatorApi", () => {
  it("sends the requests to the right services", async () => {
    const calls: [string, unknown][] = [];
    const api = new OperatorApi((s, r) => {
      calls.push([s, r]);
      return Promise.resolve({ accepted: true, ok: true, success: true, message: "m", steps: [] });
    });
    expect((await api.goToPosition("a", false)).ok).toBe(true);
    await api.task("blockpass", true);
    await api.savePosition("p", false);
    await api.saveMap("m", false);
    await api.stop();
    expect(calls.map((c) => c[0])).toEqual(["/ob15/do_task", "/ob15/do_task", "/ob15/save_position", "/ob15/save_map", "/ob15/stop"]);
    expect(calls[0]?.[1]).toEqual(goRequest("a", false));
    expect(calls[4]?.[1]).toEqual({});
  });
  it("never throws: a rejected call, a missing service API and a silent robot become messages", async () => {
    expect((await new OperatorApi(() => Promise.reject(new Error("service /x not found"))).stop()).message).toMatch(/not found/);
    expect((await new OperatorApi(undefined).stop()).message).toMatch(/not available/);
    vi.useFakeTimers();
    const p = new OperatorApi(() => new Promise(() => undefined)).stop();
    await vi.advanceTimersByTimeAsync(21_000);
    const out = await p;
    vi.useRealTimers();
    expect(out.ok).toBe(false);
    expect(out.message).toMatch(/no reply from \/ob15\/stop after 20 s/);
  });
  it("a failed reply is not ok", async () => {
    const out = await new OperatorApi(() => Promise.resolve({ ok: false, message: "a map called 'm' already exists" })).saveMap("m", false);
    expect(out).toMatchObject({ ok: false, message: "a map called 'm' already exists" });
  });
});
