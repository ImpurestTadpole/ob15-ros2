// The panel talks to ob15_interfaces: the field names it uses must exist in the .msg / .srv files (the robot side is the source of truth).
import { existsSync, readFileSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { describe, expect, it } from "vitest";

import { goRequest, saveMapRequest, savePositionRequest, taskRequest } from "../src/logic";
import { SERVICES, TOPICS } from "../src/types";

function interfacesDir(): string | undefined {
  if (process.env.OB15_INTERFACES) {
    return process.env.OB15_INTERFACES;
  }
  let dir = resolve(__dirname);
  for (let i = 0; i < 8; i++) {
    const c = join(dir, "ob15_interfaces");
    if (existsSync(join(c, "srv", "DoTask.srv"))) {
      return c;
    }
    dir = dirname(dir);
  }
  return undefined;
}

/** Field names of a .msg / .srv section: "string name  # comment" -> name. */
function fields(text: string): { req: string[]; res: string[] } {
  const sections = text.split(/^---\s*$/m);
  const names = (s: string): string[] =>
    s
      .split("\n")
      .map((l) => l.replace(/#.*/, "").trim())
      .filter((l) => l.length > 0 && !l.includes("="))
      .map((l) => l.split(/\s+/)[1] ?? "");
  return { req: names(sections[0] ?? ""), res: names(sections[1] ?? "") };
}

const dir = interfacesDir();
const read = (rel: string): string => readFileSync(join(dir ?? "", rel), "utf8");

describe.skipIf(dir == null)("ob15_interfaces contract", () => {
  it("requests use exactly the fields of the .srv files", () => {
    expect(Object.keys(goRequest("a", false)).sort()).toEqual(fields(read("srv/DoTask.srv")).req.sort());
    expect(Object.keys(taskRequest("a", false)).sort()).toEqual(fields(read("srv/DoTask.srv")).req.sort());
    expect(Object.keys(savePositionRequest("a", false)).sort()).toEqual(fields(read("srv/SavePosition.srv")).req.sort());
    expect(Object.keys(saveMapRequest("a", false)).sort()).toEqual(fields(read("srv/SaveMap.srv")).req.sort());
  });
  it("replies the panel reads exist", () => {
    expect(fields(read("srv/DoTask.srv")).res).toEqual(expect.arrayContaining(["accepted", "message", "steps"]));
    expect(fields(read("srv/SavePosition.srv")).res).toEqual(expect.arrayContaining(["ok", "message"]));
    expect(fields(read("srv/SaveMap.srv")).res).toEqual(expect.arrayContaining(["ok", "message"]));
  });
  it("status, positions and tasks fields the panel reads exist", () => {
    expect(fields(read("msg/Status.msg")).req).toEqual(
      expect.arrayContaining(["mode", "phase", "zone", "task", "last_error", "detail", "estop", "estop_known", "remaining_m"]),
    );
    expect(fields(read("msg/Position.msg")).req).toEqual(expect.arrayContaining(["name", "x", "y", "yaw_deg", "map_id", "usable", "reason", "note"]));
    expect(fields(read("msg/Positions.msg")).req).toEqual(expect.arrayContaining(["positions", "current_map"]));
    expect(fields(read("msg/TaskInfo.msg")).req).toEqual(expect.arrayContaining(["name", "station", "zone", "policy", "task", "duration_s", "runnable", "reason"]));
    expect(fields(read("msg/Tasks.msg")).req).toEqual(expect.arrayContaining(["tasks", "current_map", "problems"]));
  });
});

describe("names", () => {
  it("topics and services are the ones the bridge allows", () => {
    expect(Object.values(TOPICS)).toEqual(["/ob15/status", "/ob15/positions", "/ob15/tasks"]);
    expect(Object.values(SERVICES).sort()).toEqual(["/ob15/do_task", "/ob15/save_map", "/ob15/save_position", "/ob15/stop"]);
  });
});
