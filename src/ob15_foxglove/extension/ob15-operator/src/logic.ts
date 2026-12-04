// The panel's decisions, with no React and no Foxglove in them (so they are unit-tested).
import type {
  DoTaskRequest,
  DoTaskResponse,
  Outcome,
  Position,
  SaveMapRequest,
  SavePositionRequest,
  SaveResponse,
  Status,
  TaskInfo,
  TriggerResponse,
} from "./types";

export const NAME_RE = /^[A-Za-z0-9][A-Za-z0-9_-]{0,39}$/;
export const CONFIRM_MS = 4000; // a START must be confirmed within this long

export function validName(name: string): boolean {
  return NAME_RE.test(name);
}

/** Why a command that moves the robot must not be sent now ("" = fine). The robot repeats these checks; this only saves a round trip and says it early. */
export function movementBlock(s: Status | undefined): string {
  if (!s) {
    return "no /ob15/status yet: is the bridge connected?";
  }
  if (!s.estop_known) {
    return "e-stop state unknown";
  }
  if (s.estop) {
    return "e-stop is latched";
  }
  if (s.mode !== "idle") {
    return `busy (${s.mode.replace(/_/g, " ")}): stop first`;
  }
  return "";
}

export function goBlock(s: Status | undefined, p: Position | undefined): string {
  if (!p) {
    return "choose a saved position";
  }
  if (!p.usable) {
    return p.reason || "not usable on the loaded map";
  }
  return movementBlock(s);
}

export function taskBlock(s: Status | undefined, t: TaskInfo | undefined, dryRun: boolean): string {
  if (!t) {
    return "choose a task";
  }
  if (!t.runnable) {
    return t.reason || "this task cannot run now";
  }
  return dryRun ? "" : movementBlock(s);
}

/** The first usable item if the current choice is gone. */
export function keepChoice<T extends { name: string }>(items: readonly T[], current: string, ok: (t: T) => boolean): string {
  if (items.some((i) => i.name === current)) {
    return current;
  }
  return (items.find(ok) ?? items[0])?.name ?? "";
}

export function formatRemaining(m: number | undefined): string {
  return typeof m === "number" && Number.isFinite(m) && m > 0 ? `${m.toFixed(1)} m left` : "";
}

export type Badge = { text: string; tone: "ok" | "busy" | "bad" | "warn" };

export function modeBadge(s: Status | undefined): Badge {
  if (!s) {
    return { text: "NO STATUS", tone: "warn" };
  }
  switch (s.mode) {
    case "idle":
      return { text: "IDLE", tone: "ok" };
    case "going_to_zone":
    case "navigating":
      return { text: "DRIVING", tone: "busy" };
    case "task":
      return { text: "TASK", tone: "busy" };
    case "stopping":
      return { text: "STOPPING", tone: "warn" };
    default:
      return { text: s.mode.toUpperCase(), tone: "warn" };
  }
}

export function estopBadge(s: Status | undefined): Badge {
  if (!s || !s.estop_known) {
    return { text: "E-STOP ?", tone: "warn" };
  }
  return s.estop ? { text: "E-STOP LATCHED", tone: "bad" } : { text: "E-stop clear", tone: "ok" };
}

/** One line for the operator: what the robot is doing now. */
export function statusLine(s: Status | undefined): string {
  if (!s) {
    return "waiting for /ob15/status";
  }
  const left = formatRemaining(s.remaining_m);
  const tail = left ? ` (${left})` : "";
  switch (s.mode) {
    case "idle":
      return "Ready";
    case "going_to_zone":
      return `Driving to zone ${s.zone}${tail}`;
    case "navigating":
      return `Driving: ${s.detail || "goal"}${tail}`;
    case "task":
      return `Task ${s.task || s.zone}: ${s.phase || "starting"}`;
    case "stopping":
      return "Stopping...";
    default:
      return s.mode;
  }
}

// ── requests: field names are those of the .srv files ────────────────────────────────────────────────
export function goRequest(waypoint: string, dryRun: boolean): DoTaskRequest {
  return { waypoint, zone: "", task: "", skip_policy: false, dry_run: dryRun };
}
export function taskRequest(task: string, dryRun: boolean): DoTaskRequest {
  return { task, zone: "", waypoint: "", skip_policy: false, dry_run: dryRun };
}
export function savePositionRequest(name: string, overwrite: boolean): SavePositionRequest {
  return { name: name.trim(), overwrite };
}
export function saveMapRequest(name: string, overwrite: boolean): SaveMapRequest {
  return { name: name.trim(), overwrite };
}

// ── replies ──────────────────────────────────────────────────────────────────────────────────────────
function isRecord(v: unknown): v is Record<string, unknown> {
  return typeof v === "object" && v != null;
}

export function doTaskOutcome(raw: unknown, now: number): Outcome {
  if (!isRecord(raw)) {
    return { ok: false, message: "no reply", steps: [], at: now };
  }
  const r = raw as Partial<DoTaskResponse>;
  return { ok: r.accepted === true, message: String(r.message ?? ""), steps: Array.isArray(r.steps) ? r.steps.map(String) : [], at: now };
}
export function saveOutcome(raw: unknown, now: number): Outcome {
  if (!isRecord(raw)) {
    return { ok: false, message: "no reply", steps: [], at: now };
  }
  const r = raw as Partial<SaveResponse>;
  return { ok: r.ok === true, message: String(r.message ?? ""), steps: [], at: now };
}
export function triggerOutcome(raw: unknown, now: number): Outcome {
  if (!isRecord(raw)) {
    return { ok: false, message: "no reply", steps: [], at: now };
  }
  const r = raw as Partial<TriggerResponse>;
  return { ok: r.success === true, message: String(r.message ?? ""), steps: [], at: now };
}
export function errorOutcome(e: unknown, now: number): Outcome {
  return { ok: false, message: e instanceof Error ? e.message : String(e), steps: [], at: now };
}

/** The two-step START: the first press arms, a second press within CONFIRM_MS sends. */
export function confirmState(armedAt: number | undefined, now: number): "idle" | "armed" {
  return armedAt != null && now - armedAt <= CONFIRM_MS ? "armed" : "idle";
}
