import type { Immutable, MessageEvent, PanelExtensionContext, RenderState } from "@foxglove/extension";
import { useEffect, useLayoutEffect, useMemo, useState, type CSSProperties, type ReactElement } from "react";
import { createRoot } from "react-dom/client";

import { OperatorApi } from "./api";
import {
  confirmState,
  estopBadge,
  formatRemaining,
  goBlock,
  keepChoice,
  modeBadge,
  statusLine,
  taskBlock,
  validName,
  type Badge,
} from "./logic";
import { TOPICS, type Outcome, type Positions, type Status, type Tasks } from "./types";

type Latest = { status?: Status; positions?: Positions; tasks?: Tasks };

const TONE: Record<Badge["tone"], string> = { ok: "#2f9e44", busy: "#1c7ed6", warn: "#f08c00", bad: "#d9534f" };
const box: CSSProperties = { border: "1px solid #3a3a42", borderRadius: 6, padding: 8, marginBottom: 8 };
const row: CSSProperties = { display: "flex", gap: 6, alignItems: "center", flexWrap: "wrap" };
const input: CSSProperties = { background: "#25252b", color: "#eee", border: "1px solid #4a4a54", borderRadius: 4, padding: "4px 6px", fontSize: 13 };

function button(color: string, enabled: boolean, big = false): CSSProperties {
  return {
    background: enabled ? color : "#3a3a42",
    color: enabled ? "#fff" : "#888",
    border: "none",
    borderRadius: 4,
    padding: big ? "10px 18px" : "6px 10px",
    fontWeight: 700,
    fontSize: big ? 15 : 13,
    cursor: enabled ? "pointer" : "not-allowed",
  };
}

function BadgeView({ b }: { b: Badge }): ReactElement {
  return <span style={{ background: TONE[b.tone], color: "#fff", borderRadius: 10, padding: "2px 9px", fontSize: 12, fontWeight: 700 }}>{b.text}</span>;
}

function OperatorPanel({ context }: { context: PanelExtensionContext }): ReactElement {
  const [latest, setLatest] = useState<Latest>({});
  const [result, setResult] = useState<Outcome | undefined>();
  const [busy, setBusy] = useState(false);
  const [positionName, setPositionName] = useState("");
  const [taskName, setTaskName] = useState("");
  const [saveName, setSaveName] = useState("spot1");
  const [overwritePos, setOverwritePos] = useState(false);
  const [mapName, setMapName] = useState("map1");
  const [overwriteMap, setOverwriteMap] = useState(false);
  const [armedAt, setArmedAt] = useState<number | undefined>();
  const [now, setNow] = useState(Date.now());
  const api = useMemo(() => new OperatorApi(context.callService?.bind(context)), [context]);

  useLayoutEffect(() => {
    context.watch("currentFrame");
    context.subscribe([{ topic: TOPICS.status }, { topic: TOPICS.positions }, { topic: TOPICS.tasks }]);
    context.onRender = (rs: Immutable<RenderState>, done) => {
      const frame = rs.currentFrame as readonly Immutable<MessageEvent>[] | undefined;
      if (frame && frame.length > 0) {
        setLatest((prev) => {
          const next = { ...prev };
          for (const ev of frame) {
            if (ev.topic === TOPICS.status) {
              next.status = ev.message as Status;
            } else if (ev.topic === TOPICS.positions) {
              next.positions = ev.message as Positions;
            } else if (ev.topic === TOPICS.tasks) {
              next.tasks = ev.message as Tasks;
            }
          }
          return next;
        });
      }
      done();
    };
    return () => {
      context.onRender = undefined;
    };
  }, [context]);

  useEffect(() => {
    if (armedAt == null) {
      return;
    }
    const t = setInterval(() => setNow(Date.now()), 500);
    return () => clearInterval(t);
  }, [armedAt]);

  const { status } = latest;
  const positions = useMemo(() => latest.positions?.positions ?? [], [latest.positions]);
  const tasks = useMemo(() => latest.tasks?.tasks ?? [], [latest.tasks]);
  const posChoice = keepChoice(positions, positionName, (p) => p.usable);
  const taskChoice = keepChoice(tasks, taskName, (t) => t.runnable);
  const position = positions.find((p) => p.name === posChoice);
  const task = tasks.find((t) => t.name === taskChoice);
  const armed = confirmState(armedAt, now) === "armed";

  const act = async (p: Promise<Outcome>): Promise<void> => {
    setBusy(true);
    setArmedAt(undefined);
    setResult(await p);
    setBusy(false);
  };

  const goWhy = goBlock(status, position);
  const planWhy = taskBlock(status, task, true);
  const startWhy = taskBlock(status, task, false);
  const posExists = positions.some((p) => p.name === saveName.trim());
  const saveWhy = !validName(saveName.trim()) ? "name: letters, digits, _ or -" : posExists && !overwritePos ? "exists: tick overwrite" : "";
  const mapWhy = !validName(mapName.trim()) ? "name: letters, digits, _ or -" : "";
  const enabled = (why: string): boolean => why === "" && !busy;
  const remaining = formatRemaining(status?.remaining_m);

  return (
    <div style={{ fontFamily: "system-ui, sans-serif", fontSize: 13, color: "#e6e6ea", background: "#1b1b1f", height: "100%", overflow: "auto", padding: 10, boxSizing: "border-box" }}>
      <div style={{ ...box, ...row, justifyContent: "space-between" }}>
        <div>
          <div style={row}>
            <BadgeView b={modeBadge(status)} />
            <BadgeView b={estopBadge(status)} />
            {status?.phase ? <span style={{ opacity: 0.8 }}>{status.phase}</span> : null}
          </div>
          <div style={{ marginTop: 6, fontSize: 15 }}>{statusLine(status)}</div>
          {remaining && status?.mode === "idle" ? <div style={{ opacity: 0.7 }}>{remaining}</div> : null}
          {latest.positions?.current_map ? <div style={{ opacity: 0.55, fontSize: 11, marginTop: 2 }}>map {latest.positions.current_map}</div> : null}
        </div>
        <button style={button("#d9534f", true, true)} onClick={() => void act(api.stop())} title="Cancels Nav2 goals, the dock and the policy, zeroes the base and LATCHES THE E-STOP (clear it on the web panel or the hardware). Always enabled.">
          STOP
        </button>
      </div>

      {status?.last_error ? (
        <div style={{ ...box, borderColor: "#d9534f", color: "#ffb4b0" }}>
          <b>Last error:</b> {status.last_error}
        </div>
      ) : null}

      <div style={box}>
        <b>Saved positions</b>
        <div style={{ ...row, marginTop: 6 }}>
          <select style={{ ...input, minWidth: 160 }} value={posChoice} onChange={(e) => setPositionName(e.target.value)}>
            {positions.length === 0 ? <option value="">(none saved)</option> : null}
            {positions.map((p) => (
              <option key={p.name} value={p.name} disabled={!p.usable}>
                {p.name}
                {p.usable ? "" : " (other map)"}
              </option>
            ))}
          </select>
          <button style={button("#2f9e44", enabled(goWhy))} disabled={!enabled(goWhy)} title={goWhy || "Nav2 drives there"} onClick={() => void act(api.goToPosition(posChoice, false))}>
            GO TO POSITION
          </button>
          <button style={button("#1c7ed6", !busy && position != null && position.usable)} disabled={busy || !position?.usable} onClick={() => void act(api.goToPosition(posChoice, true))}>
            check only
          </button>
        </div>
        {goWhy && position ? <div style={{ opacity: 0.65, marginTop: 4 }}>{goWhy}</div> : null}
        <div style={{ ...row, marginTop: 8 }}>
          <input style={input} value={saveName} onChange={(e) => setSaveName(e.target.value)} placeholder="name" />
          <label>
            <input type="checkbox" checked={overwritePos} onChange={(e) => setOverwritePos(e.target.checked)} /> overwrite
          </label>
          <button style={button("#1c7ed6", enabled(saveWhy))} disabled={!enabled(saveWhy)} title={saveWhy || "Saves where the robot is now"} onClick={() => void act(api.savePosition(saveName, overwritePos))}>
            SAVE POSITION HERE
          </button>
        </div>
        {saveWhy ? <div style={{ opacity: 0.65, marginTop: 4 }}>{saveWhy}</div> : null}
      </div>

      <div style={box}>
        <b>Tasks</b>
        <div style={{ ...row, marginTop: 6 }}>
          <select style={{ ...input, minWidth: 160 }} value={taskChoice} onChange={(e) => { setTaskName(e.target.value); setArmedAt(undefined); }}>
            {tasks.length === 0 ? <option value="">(no tasks)</option> : null}
            {tasks.map((t) => (
              <option key={t.name} value={t.name} disabled={!t.runnable}>
                {t.name}
                {t.runnable ? "" : " (cannot run)"}
              </option>
            ))}
          </select>
          <button style={button("#1c7ed6", enabled(planWhy))} disabled={!enabled(planWhy)} onClick={() => void act(api.task(taskChoice, true))}>
            PLAN (moves nothing)
          </button>
          <button
            style={button(armed ? "#d9534f" : "#2f9e44", enabled(startWhy))}
            disabled={!enabled(startWhy)}
            title={startWhy || "Drives to the task's location, docks, runs the policy, undocks. Hand on the physical e-stop."}
            onClick={() => {
              if (armed) {
                void act(api.task(taskChoice, false));
              } else {
                setNow(Date.now());
                setArmedAt(Date.now());
              }
            }}
          >
            {armed ? "CONFIRM START (robot moves)" : "START TASK"}
          </button>
        </div>
        {task ? (
          <div style={{ opacity: 0.7, marginTop: 4 }}>
            {task.station ? `station ${task.station}` : ""}
            {task.zone ? ` in ${task.zone}` : ""}
            {task.policy ? ` · policy ${task.policy}` : ""}
            {task.duration_s > 0 ? ` · ${task.duration_s} s` : ""}
            {!task.runnable && task.reason ? <div style={{ color: "#ffb4b0" }}>{task.reason}</div> : null}
          </div>
        ) : null}
        {latest.tasks?.problems?.length ? <div style={{ color: "#f0b060", marginTop: 4 }}>tasks.yaml: {latest.tasks.problems.join("; ")}</div> : null}
      </div>

      <div style={box}>
        <b>Map</b>
        <div style={{ ...row, marginTop: 6 }}>
          <input style={input} value={mapName} onChange={(e) => setMapName(e.target.value)} placeholder="map name" />
          <label>
            <input type="checkbox" checked={overwriteMap} onChange={(e) => setOverwriteMap(e.target.checked)} /> overwrite
          </label>
          <button style={button("#7048e8", enabled(mapWhy))} disabled={!enabled(mapWhy)} title="Saves the map being built (mapping mode only)" onClick={() => void act(api.saveMap(mapName, overwriteMap))}>
            SAVE MAP
          </button>
        </div>
        {mapWhy ? <div style={{ opacity: 0.65, marginTop: 4 }}>{mapWhy}</div> : null}
      </div>

      {busy ? <div style={{ opacity: 0.7 }}>waiting for the robot...</div> : null}
      {result ? (
        <div style={{ ...box, borderColor: result.ok ? "#2f9e44" : "#d9534f" }}>
          <b style={{ color: result.ok ? "#8ce99a" : "#ffb4b0" }}>{result.ok ? "OK" : "Refused / failed"}</b> {result.message}
          {result.steps.length ? (
            <ol style={{ margin: "6px 0 0 18px", padding: 0 }}>
              {result.steps.map((s, i) => (
                <li key={i}>{s}</li>
              ))}
            </ol>
          ) : null}
        </div>
      ) : null}
    </div>
  );
}

export function initOperatorPanel(context: PanelExtensionContext): () => void {
  const root = createRoot(context.panelElement);
  root.render(<OperatorPanel context={context} />);
  return () => root.unmount();
}
