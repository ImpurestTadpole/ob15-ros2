// @vitest-environment jsdom
// Renders the real panel against a fake Foxglove context: messages in, buttons enabled / disabled, service calls out.
import type { PanelExtensionContext } from "@foxglove/extension";
import { act } from "react";
import { describe, expect, it, vi } from "vitest";

import { initOperatorPanel } from "../src/Panel";

(globalThis as unknown as { IS_REACT_ACT_ENVIRONMENT: boolean }).IS_REACT_ACT_ENVIRONMENT = true;

const status = (o: object = {}) => ({ mode: "idle", phase: "", zone: "", task: "", last_error: "", detail: "", estop: false, estop_known: true, remaining_m: NaN, ...o });
const positions = {
  current_map: "wr@1",
  positions: [
    { name: "far", x: 0, y: 0, yaw_deg: 0, map_id: "o@2", usable: false, reason: "recorded on map o@2", note: "" },
    { name: "spot", x: 1, y: 2, yaw_deg: 90, map_id: "wr@1", usable: true, reason: "", note: "" },
  ],
};
const tasks = { current_map: "wr@1", problems: [], tasks: [{ name: "blockpass", station: "s", zone: "workroom", policy: "p", task: "t", duration_s: 60, runnable: true, reason: "" }] };

async function mount(callService?: PanelExtensionContext["callService"]) {
  const el = document.createElement("div");
  document.body.appendChild(el);
  const ctx = { panelElement: el, initialState: undefined, watch: vi.fn(), subscribe: vi.fn(), saveState: vi.fn(), callService, onRender: undefined } as unknown as PanelExtensionContext;
  let cleanup: () => void = () => undefined;
  await act(async () => {
    cleanup = initOperatorPanel(ctx);
  });
  const feed = async (topic: string, message: unknown) => {
    await act(async () => {
      (ctx.onRender as (rs: unknown, done: () => void) => void)({ currentFrame: [{ topic, message, schemaName: "x", receiveTime: { sec: 0, nsec: 0 }, sizeInBytes: 0 }] }, () => undefined);
    });
  };
  const btn = (text: string) => Array.from(el.querySelectorAll("button")).find((b) => b.textContent?.includes(text)) as HTMLButtonElement;
  return { el, ctx, feed, btn, cleanup };
}

describe("the panel", () => {
  it("subscribes to the three typed topics", async () => {
    const m = await mount();
    expect(m.ctx.subscribe).toHaveBeenCalledWith([{ topic: "/ob15/status" }, { topic: "/ob15/positions" }, { topic: "/ob15/tasks" }]);
    m.cleanup();
  });

  it("shows the robot state, offers only usable choices and enables GO only when idle and clear", async () => {
    const call = vi.fn().mockResolvedValue({ accepted: true, message: "driving to saved position 'spot'", steps: ["nav2: ..."] });
    const m = await mount(call);
    await m.feed("/ob15/positions", positions);
    await m.feed("/ob15/tasks", tasks);
    expect(m.el.textContent).toContain("waiting for /ob15/status");
    expect(m.btn("GO TO POSITION").disabled).toBe(true);
    await m.feed("/ob15/status", status({ estop: true }));
    expect(m.el.textContent).toContain("E-STOP LATCHED");
    expect(m.btn("GO TO POSITION").disabled).toBe(true);
    await m.feed("/ob15/status", status());
    expect(m.el.textContent).toContain("Ready");
    const select = m.el.querySelector("select") as HTMLSelectElement;
    expect(select.value).toBe("spot"); // the unusable first entry is not chosen
    expect(Array.from(select.options).find((o) => o.value === "far")?.disabled).toBe(true);
    expect(m.btn("GO TO POSITION").disabled).toBe(false);
    await act(async () => m.btn("GO TO POSITION").click());
    expect(call).toHaveBeenCalledWith("/ob15/do_task", { waypoint: "spot", zone: "", task: "", skip_policy: false, dry_run: false });
    expect(m.el.textContent).toContain("driving to saved position 'spot'");
    m.cleanup();
  });

  it("disables moving buttons while the robot is busy but STOP stays available and calls /ob15/stop", async () => {
    const call = vi.fn().mockResolvedValue({ success: true, message: "stop sent" });
    const m = await mount(call);
    await m.feed("/ob15/positions", positions);
    await m.feed("/ob15/status", status({ mode: "navigating", detail: "saved position spot", remaining_m: 1.5 }));
    expect(m.el.textContent).toContain("Driving: saved position spot (1.5 m left)");
    expect(m.btn("GO TO POSITION").disabled).toBe(true);
    expect(m.btn("STOP").disabled).toBe(false);
    await act(async () => m.btn("STOP").click());
    expect(call).toHaveBeenCalledWith("/ob15/stop", {});
    m.cleanup();
  });

  it("START TASK needs a second press and PLAN moves nothing", async () => {
    const call = vi.fn().mockResolvedValue({ accepted: true, message: "ok", steps: ["preflight (preflight)", "dock (station)"] });
    const m = await mount(call);
    await m.feed("/ob15/tasks", tasks);
    await m.feed("/ob15/status", status());
    await act(async () => m.btn("PLAN").click());
    expect(call).toHaveBeenLastCalledWith("/ob15/do_task", { task: "blockpass", zone: "", waypoint: "", skip_policy: false, dry_run: true });
    expect(m.el.textContent).toContain("dock (station)");
    call.mockClear();
    await act(async () => m.btn("START TASK").click());
    expect(call).not.toHaveBeenCalled();
    expect(m.btn("CONFIRM START").textContent).toContain("robot moves");
    await act(async () => m.btn("CONFIRM START").click());
    expect(call).toHaveBeenCalledWith("/ob15/do_task", { task: "blockpass", zone: "", waypoint: "", skip_policy: false, dry_run: false });
    m.cleanup();
  });

  it("saving: a bad name or an existing one is blocked until overwrite is ticked", async () => {
    const call = vi.fn().mockResolvedValue({ ok: true, message: "saved", map_id: "wr@1" });
    const m = await mount(call);
    await m.feed("/ob15/positions", positions);
    await m.feed("/ob15/status", status());
    const name = m.el.querySelector("input[placeholder=name]") as HTMLInputElement;
    const setValue = async (v: string) => {
      await act(async () => {
        Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, "value")?.set?.call(name, v);
        name.dispatchEvent(new Event("input", { bubbles: true }));
      });
    };
    await setValue("bad name");
    expect(m.btn("SAVE POSITION HERE").disabled).toBe(true);
    await setValue("spot");
    expect(m.btn("SAVE POSITION HERE").disabled).toBe(true);
    expect(m.el.textContent).toContain("exists: tick overwrite");
    await setValue("fresh");
    expect(m.btn("SAVE POSITION HERE").disabled).toBe(false);
    await act(async () => m.btn("SAVE POSITION HERE").click());
    expect(call).toHaveBeenCalledWith("/ob15/save_position", { name: "fresh", overwrite: false });
    m.cleanup();
  });

  it("shows a refusal and the last error, and works without service support", async () => {
    const m = await mount(undefined);
    await m.feed("/ob15/status", status({ last_error: "task: refused (unknown zone 'x')" }));
    expect(m.el.textContent).toContain("task: refused (unknown zone 'x')");
    await act(async () => m.btn("STOP").click());
    expect(m.el.textContent).toContain("service calls are not available");
    m.cleanup();
  });
});
