// app.js — renders mode cards from GET /api/modes, polls GET /api/status,
// wires start/stop/estop buttons. No build step, no framework: this talks
// straight to robot_web_ui.server's stdlib HTTP API.
//
// Fields marked "scope": "global" in a mode's field list (currently
// lidar_port, zones_file) are NOT rendered on that mode's card — they're
// hardware/config values that don't change per run, so they live once in
// the SETUP tab, saved to localStorage, and merged into every /api/start
// call automatically. Cards only show what's actually specific to that run
// (map choice, real-hardware toggles, etc).

const STATUS_POLL_MS = 1500;
const LOG_POLL_MS = 2000;
const SETTINGS_KEY = "ob15_web_ui_settings";

let MODES = [];
let MODES_BY_ID = {};
let openLogs = new Set(); // mode ids whose log panel is expanded
let pendingStarts = new Set(); // mode ids clicked but not yet confirmed running/failed
let estopTripped = false;

const $ = (sel, root = document) => root.querySelector(sel);
const $$ = (sel, root = document) => [...root.querySelectorAll(sel)];

function toast(msg, isError = false) {
  const el = document.createElement("div");
  el.className = "toast" + (isError ? " error" : "");
  el.textContent = msg;
  document.body.appendChild(el);
  setTimeout(() => el.remove(), 3500);
}

const TOKEN_KEY = "ob15_web_ui_token";
(function () {   // open http://host:8080/?token=XXXX once and the token is remembered (and removed from the address bar)
  const t = new URLSearchParams(location.search).get("token");
  if (t) { localStorage.setItem(TOKEN_KEY, t); history.replaceState(null, "", location.pathname); }
})();

async function api(path, opts) {
  opts = opts || {};
  const tok = localStorage.getItem(TOKEN_KEY);
  if (tok) opts.headers = { ...(opts.headers || {}), "X-Token": tok };
  const res = await fetch(path, opts);
  let body = {};
  try { body = await res.json(); } catch (_) { /* no body */ }
  if (res.status === 401) { if (window.askToken) window.askToken(); else toast("token needed: enter it in SETUP > ACCESS TOKEN", true); }
  if (!res.ok) {
    const err = new Error(body.error || res.statusText);
    err.status = res.status;
    err.body = body;
    throw err;
  }
  return body;
}

// ── confirm modal (replaces native confirm(), matches the panel's look) ──

function confirmModal(message, confirmLabel = "CONFIRM") {
  return new Promise((resolve) => {
    const overlay = $("#modal-overlay");
    $("#modal-message").textContent = message;
    const confirmBtn = $("#modal-confirm");
    confirmBtn.textContent = confirmLabel;
    overlay.classList.remove("hidden");

    const cleanup = (result) => {
      overlay.classList.add("hidden");
      confirmBtn.removeEventListener("click", onConfirm);
      $("#modal-cancel").removeEventListener("click", onCancel);
      overlay.removeEventListener("click", onOverlay);
      resolve(result);
    };
    const onConfirm = () => cleanup(true);
    const onCancel = () => cleanup(false);
    const onOverlay = (e) => { if (e.target === overlay) cleanup(false); };

    confirmBtn.addEventListener("click", onConfirm);
    $("#modal-cancel").addEventListener("click", onCancel);
    overlay.addEventListener("click", onOverlay);
  });
}

// ── global settings (SETUP tab) ────────────────────────────────────────

function loadSettings() {
  try { return JSON.parse(localStorage.getItem(SETTINGS_KEY)) || {}; }
  catch (_) { return {}; }
}

function saveSettings(values) {
  localStorage.setItem(SETTINGS_KEY, JSON.stringify(values));
}

function globalFields() {
  const seen = new Map();
  for (const mode of MODES) {
    for (const field of mode.fields) {
      if (field.scope === "global" && !seen.has(field.name)) seen.set(field.name, field);
    }
  }
  return [...seen.values()];
}

// ── field rendering (shared by mode cards + the setup panel) ──────────

function fieldHtml(namespace, field) {
  const id = `${namespace}__${field.name}`;
  if (field.type === "bool") {
    return `
      <div class="field" data-field="${field.name}" data-type="bool">
        <label for="${id}">${field.label || field.name}</label>
        <label class="toggle">
          <input type="checkbox" id="${id}" ${field.default ? "checked" : ""}>
          <span class="track"></span><span class="knob"></span>
        </label>
      </div>`;
  }
  if (field.type === "select") {
    const opts = field.options.map(o =>
      `<option value="${o}" ${o === field.default ? "selected" : ""}>${o}</option>`
    ).join("");
    return `
      <div class="field" data-field="${field.name}" data-type="select">
        <label for="${id}">${field.label || field.name}</label>
        <select id="${id}">${opts}</select>
      </div>`;
  }
  if (field.type === "map_select") {
    return `
      <div class="field" data-field="${field.name}" data-type="map_select">
        <label for="${id}">map${field.required ? " (required)" : ""}</label>
        <select id="${id}"><option value="">— select a map —</option></select>
      </div>`;
  }
  // text
  return `
    <div class="field" data-field="${field.name}" data-type="text">
      <label for="${id}">${field.label || field.name}</label>
      <input type="text" id="${id}" value="${field.default ?? ""}">
    </div>`;
}

function collectFieldValues(card, mode) {
  const values = {};
  const settings = loadSettings();
  for (const field of mode.fields) {
    if (field.scope === "global") {
      // not rendered on the card -- pulled from the SETUP tab instead
      values[field.name] = settings[field.name] ?? field.default;
      continue;
    }
    const el = $(`#${mode.id}__${field.name}`, card);
    if (!el) continue;
    values[field.name] = field.type === "bool" ? el.checked : el.value;
  }
  return values;
}

// ── mode card rendering ────────────────────────────────────────────────

function cardTagText(mode) {
  if (mode.group === "stack") {
    return { text: "Uses wheels/LiDAR/arms — starting this stops any other RUN or SCAN mode", cls: "exclusive" };
  }
  if (mode.group === "aux") {
    return { text: "Runs alongside a RUN mode that's already active", cls: "aux" };
  }
  return null;
}

function renderModeCard(mode, container) {
  const tpl = $("#mode-card-tpl");
  const node = tpl.content.cloneNode(true);
  const card = $(".card", node);
  card.dataset.mode = mode.id;
  $(".card-num", node).textContent = mode.number;
  $(".card-label", node).textContent = mode.label;
  $(".card-desc", node).textContent = mode.description;

  const tag = cardTagText(mode);
  const tagEl = $(".card-tag", node);
  if (tag) { tagEl.textContent = tag.text; tagEl.classList.add(tag.cls); }

  const cardOnlyFields = mode.fields.filter(f => f.scope !== "global");
  $(".card-fields", node).innerHTML = cardOnlyFields.map(f => fieldHtml(mode.id, f)).join("");

  $(".btn-start", node).addEventListener("click", () => onStart(mode));
  $(".btn-stop", node).addEventListener("click", () => onStop(mode));
  $(".log-toggle", node).addEventListener("click", (e) => {
    const panel = $(".log-panel", card);
    const isHidden = panel.classList.toggle("hidden");
    e.target.textContent = isHidden ? "LOG ▾" : "LOG ▴";
    e.target.setAttribute("aria-expanded", String(!isHidden));
    if (isHidden) openLogs.delete(mode.id);
    else { openLogs.add(mode.id); pollLog(mode.id); }
  });

  container.appendChild(node);
}

function renderCards() {
  const runPanel = $("#panel-run");
  const scanGrid = $("#panel-scan .grid");
  runPanel.innerHTML = "";
  scanGrid.innerHTML = "";
  for (const mode of MODES) {
    renderModeCard(mode, mode.view === "scan" ? scanGrid : runPanel);
  }
  populateMapSelects();
}

function renderSetupPanel() {
  const container = $("#setup-fields");
  const fields = globalFields();
  container.innerHTML = fields.map(f => fieldHtml("global", f)).join("");
  const settings = loadSettings();
  for (const field of fields) {
    const el = $(`#global__${field.name}`);
    if (!el) continue;
    const stored = settings[field.name];
    if (stored === undefined) continue;
    if (field.type === "bool") el.checked = stored;
    else el.value = stored;
  }

  $("#setup-save").addEventListener("click", () => {
    const values = {};
    for (const field of fields) {
      const el = $(`#global__${field.name}`);
      if (!el) continue;
      values[field.name] = field.type === "bool" ? el.checked : el.value;
    }
    saveSettings(values);
    const status = $("#setup-status");
    status.textContent = "SAVED — applied to every run automatically.";
    setTimeout(() => { status.textContent = ""; }, 3000);
  });
}

async function populateMapSelects() {
  let maps = [];
  try {
    ({ maps } = await api("/api/maps"));
  } catch (_) { /* leave selects empty, hint below still fires */ }

  for (const fieldDiv of $$('.field[data-type="map_select"]')) {
    const sel = $("select", fieldDiv);
    const current = sel.value;
    sel.innerHTML = '<option value="">— select a map —</option>' +
      maps.map(m => `<option value="${m}">${m.split("/").pop()}</option>`).join("");
    if (maps.includes(current)) sel.value = current;

    const card = fieldDiv.closest(".card");
    const hint = $(".card-hint", card);
    if (maps.length === 0) {
      hint.innerHTML = 'No saved maps found — <button type="button" class="link">build one in SCAN</button> first.';
      hint.classList.remove("hidden");
      $("button.link", hint).addEventListener("click", () => switchTab("scan"));
    } else {
      hint.classList.add("hidden");
      hint.innerHTML = "";
    }
  }
}

// ── start/stop ──────────────────────────────────────────────────────────

function setCardBusy(mode, busy) {
  const card = $(`.card[data-mode="${mode.id}"]`);
  if (!card) return;
  $(".btn-start", card).disabled = busy;
  $(".btn-start", card).textContent = busy ? "STARTING…" : "START";
}

async function onStart(mode, force = false) {
  const card = $(`.card[data-mode="${mode.id}"]`);
  const fields = collectFieldValues(card, mode);
  pendingStarts.add(mode.id);
  setCardBusy(mode, true);
  try {
    await api("/api/start", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ mode: mode.id, fields, force }),
    });
    toast(`${mode.label} starting…`);
  } catch (err) {
    if (err.status === 409 && !force) {
      const names = (err.body.conflicts || []).map(id => MODES_BY_ID[id]?.label || id).join(", ");
      pendingStarts.delete(mode.id);
      setCardBusy(mode, false);
      const ok = await confirmModal(
        `${names} is running and uses the same hardware.\nStop it and start ${mode.label} instead?`,
        "STOP & START"
      );
      if (ok) return onStart(mode, true);
      return;
    }
    pendingStarts.delete(mode.id);
    setCardBusy(mode, false);
    if (err.status === 400 && /missing required field/.test(err.message)) {
      toast(`${mode.label} needs a value first — check its fields (and SETUP).`, true);
      return;
    }
    toast(`${mode.label}: ${err.message}`, true);
  }
}

async function onStop(mode) {
  try {
    await api("/api/stop", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ mode: mode.id }),
    });
    toast(`${mode.label} stopping…`);
  } catch (err) {
    toast(`${mode.label}: ${err.message}`, true);
  }
}

function fmtUptime(s) {
  if (s == null) return "--";
  const m = Math.floor(s / 60), sec = Math.floor(s % 60);
  return `${m}:${String(sec).padStart(2, "0")}`;
}

async function pollStatus() {
  let processes;
  try {
    ({ processes } = await api("/api/status"));
    setConn(true);
  } catch (_) {
    setConn(false);
    return;
  }

  const running = [];
  for (const [modeId, st] of Object.entries(processes)) {
    if (st.running) running.push(modeId);
    pendingStarts.delete(modeId); // any status reply resolves an optimistic "starting" state

    const card = $(`.card[data-mode="${modeId}"]`);
    if (!card) continue;
    $(".led", card).classList.toggle("on", st.running);
    if (!pendingStarts.has(modeId)) {
      $(".btn-start", card).disabled = st.running;
      $(".btn-start", card).textContent = "START";
    }
    $(".btn-stop", card).disabled = !st.running;
    $(".uptime", card).textContent = st.running ? `RUNNING · ${fmtUptime(st.uptime_s)}` : "IDLE";
  }

  updateStatusStrip(running);
}

function updateStatusStrip(runningIds) {
  const led = $("#status-led");
  const text = $("#status-text");
  const stopBtn = $("#status-stop-btn");

  if (runningIds.length === 0) {
    led.classList.remove("on");
    text.textContent = "IDLE — nothing running";
    stopBtn.classList.add("hidden");
    return;
  }

  led.classList.add("on");
  const labels = runningIds.map(id => MODES_BY_ID[id]?.label || id);
  text.textContent = `RUNNING: ${labels.join(" + ")}`;
  stopBtn.classList.remove("hidden");
  stopBtn.onclick = async () => {
    for (const id of runningIds) {
      const mode = MODES_BY_ID[id];
      if (mode) await onStop(mode);
    }
  };
}

async function pollLog(modeId) {
  if (!openLogs.has(modeId)) return;
  const card = $(`.card[data-mode="${modeId}"]`);
  if (!card) return;
  try {
    const { lines } = await api(`/api/logs/${modeId}?tail=200`);
    const panel = $(".log-panel", card);
    const wasAtBottom = panel.scrollTop + panel.clientHeight >= panel.scrollHeight - 4;
    panel.textContent = lines.join("\n");
    if (wasAtBottom) panel.scrollTop = panel.scrollHeight;
  } catch (_) { /* ignore transient errors */ }
  setTimeout(() => pollLog(modeId), LOG_POLL_MS);
}

function setConn(up) {
  $("#conn-dot").classList.toggle("up", up);
  $("#conn-dot").classList.toggle("down", !up);
  $("#conn-text").textContent = up ? "ONLINE" : "OFFLINE";
}

function wireEstop() {
  const btn = $("#estop-btn");
  btn.addEventListener("click", async () => {
    if (estopTripped && !(await confirmModal("Clear the E-STOP? Make sure the robot and its surroundings are safe.", "CLEAR E-STOP"))) return;
    estopTripped = !estopTripped;
    btn.classList.toggle("tripped", estopTripped);
    btn.innerHTML = estopTripped
      ? '<span class="estop-icon">&#9632;</span> CLEAR E-STOP'
      : '<span class="estop-icon">&#9632;</span> E-STOP';
    try {
      const { ok } = await api("/api/estop", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ state: estopTripped }),
      });
      if (!ok) toast("e-stop publish failed — is ROS up?", true);
    } catch (err) {
      toast(`e-stop: ${err.message}`, true);
    }
  });

  $("#stopall-btn").addEventListener("click", async () => {
    const ok = await confirmModal("Stop every running mode process?", "STOP ALL");
    if (!ok) return;
    await api("/api/stop_all", { method: "POST" });
    toast("stopping all processes…");
  });

  const infoBtn = $("#estop-info-btn");
  infoBtn.addEventListener("click", () => {
    const detail = $("#safety-detail");
    const nowHidden = detail.classList.toggle("hidden");
    infoBtn.setAttribute("aria-pressed", String(!nowHidden));
  });
}

function switchTab(name) {
  $$(".tab").forEach(t => t.classList.toggle("active", t.dataset.tab === name));
  $$(".panel").forEach(p => p.classList.toggle("active", p.id === `panel-${name}`));
}

function wireTabs() {
  $$(".tab").forEach(tab => {
    tab.addEventListener("click", () => switchTab(tab.dataset.tab));
  });
}

// ── GO TO card (go_to_zone node via /api/nav/*) ───────────────────────

const GOTO_STATUS_POLL_MS = 1000;
const GOTO_ZONES_POLL_MS = 5000;
let gotoZonesKey = "";
let gotoState = "idle";

function prettyZone(name) { return name.replace(/_/g, " "); }

async function refreshGotoZones() {
  const sel = $("#goto-zone");
  let data;
  try { data = await api("/api/nav/zones"); }
  catch (err) { return setGotoStatus(`web UI error: ${err.message}`, "err"); }
  if (!data.available || !data.connected) {
    sel.disabled = true;
    $("#goto-go").disabled = true;
    sel.innerHTML = "<option>unavailable</option>";
    gotoZonesKey = "";
    return setGotoStatus(data.error || "go_to_zone not reachable", "err");
  }
  const key = JSON.stringify(data.zones.map(z => [z.name, z.unmeasured]));
  if (key === gotoZonesKey) return;  // unchanged: keep the user's selection
  gotoZonesKey = key;
  const previous = sel.value;
  const rooms = data.zones.filter(z => z.type === "navigation_only" || z.type === "passage");
  const spots = data.zones.filter(z => !rooms.includes(z));
  const opt = (z) => {
    const label = prettyZone(z.name) + (z.room ? ` (${prettyZone(z.room)})` : "")
      + (z.unmeasured ? " — not measured yet" : "");
    return `<option value="${z.name}"${z.unmeasured ? " disabled" : ""}>${label}</option>`;
  };
  sel.innerHTML =
    (rooms.length ? `<optgroup label="ROOMS">${rooms.map(opt).join("")}</optgroup>` : "") +
    (spots.length ? `<optgroup label="WORK SURFACES">${spots.map(opt).join("")}</optgroup>` : "");
  if ([...sel.options].some(o => o.value === previous && !o.disabled)) sel.value = previous;
  sel.disabled = false;
  $("#goto-go").disabled = false;
}

function setGotoStatus(text, kind = "") {
  const el = $("#goto-status");
  el.textContent = text;
  el.className = "goto-status" + (kind ? ` ${kind}` : "");
}

async function pollGoto() {
  let data;
  try { data = await api("/api/nav/status"); }
  catch (_) { return; }
  const led = $("#goto-led");
  led.className = "led";
  if (!data.available || !data.connected || !data.status) {
    $("#goto-cancel").disabled = true;
    return;
  }
  const s = data.status;
  gotoState = s.state;
  const navigating = s.state === "navigating";
  $("#goto-cancel").disabled = !navigating;
  if (navigating) {
    led.classList.add("on");
    let txt = `Driving to ${prettyZone(s.zone)}`;
    if (s.distance_remaining != null) txt += ` — ${s.distance_remaining.toFixed(1)} m left`;
    if (s.eta_s) txt += `, ~${Math.round(s.eta_s)} s`;
    setGotoStatus(txt);
  } else if (s.state === "succeeded") {
    led.classList.add("ok");
    setGotoStatus(`Arrived at ${prettyZone(s.zone)}`, "ok");
  } else if (s.state === "idle") {
    setGotoStatus(s.map_ok ? "Ready — pick a place" : (s.message || "Waiting for the map"),
                  s.map_ok ? "" : "err");
  } else {
    led.classList.add("err");
    setGotoStatus(`${s.state.toUpperCase()}: ${s.message}`, "err");
  }
}

function wireGoto() {
  $("#goto-go").addEventListener("click", async () => {
    const zone = $("#goto-zone").value;
    if (!zone) return;
    if (gotoState === "navigating" &&
        !(await confirmModal(`Already driving. Go to ${prettyZone(zone)} instead?`, "GO THERE"))) return;
    try {
      await api("/api/nav/go", {
        method: "POST", headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ zone }),
      });
      setGotoStatus(`Sending robot to ${prettyZone(zone)}…`);
    } catch (err) {
      toast(`Go to failed: ${err.message}`, true);
    }
  });
  $("#goto-cancel").addEventListener("click", async () => {
    try {
      const r = await api("/api/nav/cancel", { method: "POST" });
      if (!r.ok) toast(r.detail, true);
    } catch (err) {
      toast(`Cancel failed: ${err.message}`, true);
    }
  });
  refreshGotoZones();
  pollGoto();
  setInterval(refreshGotoZones, GOTO_ZONES_POLL_MS);
  setInterval(pollGoto, GOTO_STATUS_POLL_MS);
}

async function init() {
  $("#footer-host").textContent = location.host;
  wireEstop();
  wireTabs();
  wireGoto();  // before the modes fetch, so Go to works even if mode loading fails
  try {
    ({ modes: MODES } = await api("/api/modes"));
    MODES_BY_ID = Object.fromEntries(MODES.map(m => [m.id, m]));
  } catch (err) {
    toast(`failed to load modes: ${err.message}`, true);
    return;
  }
  renderCards();
  renderSetupPanel();
  pollStatus();
  setInterval(pollStatus, STATUS_POLL_MS);
  setInterval(populateMapSelects, 10000);
}

init();
