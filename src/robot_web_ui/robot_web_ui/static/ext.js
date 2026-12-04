// DRIVE / MISSIONS / BODY / SYSTEM tabs. Relies on app.js globals: $, $$, api, toast, confirmModal, switchTab.
(function () {
  const H = { "Content-Type": "application/json" };
  const post = (p, body) => api(p, { method: "POST", headers: H, body: JSON.stringify(body || {}) });
  const el = (html) => { const d = document.createElement("div"); d.innerHTML = html.trim(); return d.firstChild; };
  const esc = (s) => String(s ?? "").replace(/[&<>"]/g, c => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
  const f = (v, n = 2) => (v == null || isNaN(v) ? "-" : Number(v).toFixed(n));
  const ST = { state: null, mapImg: null, mapUrlT: 0, wps: [], lockBody: true, dragging: null, pending: null };
  const active = (t) => { const p = $(`#panel-${t}`); return p && p.classList.contains("active"); };

  // ── DRIVE ───────────────────────────────────────────────────────────
  const drv = { vx: 0, vy: 0, wz: 0, timer: null, strafe: false, speed: 0.10, turn: 0.30 };
  function sendDrive() { post("/api/drive", { vx: drv.vx, vy: drv.vy, wz: drv.wz, strafe: drv.strafe }).catch(e => { stopDrive(); toast(e.message, true); }); }
  function startDrive(vx, vy, wz, btn) {
    drv.vx = vx; drv.vy = vy; drv.wz = wz; if (btn) btn.classList.add("on");
    if (!drv.timer) { sendDrive(); drv.timer = setInterval(sendDrive, 100); }
  }
  function stopDrive() {
    if (drv.timer) { clearInterval(drv.timer); drv.timer = null; }
    drv.vx = drv.vy = drv.wz = 0; $$(".pad button.on").forEach(b => b.classList.remove("on"));
    post("/api/drive", { vx: 0, vy: 0, wz: 0 }).catch(() => {});
  }
  window.addEventListener("blur", stopDrive);
  document.addEventListener("visibilitychange", () => { if (document.hidden) stopDrive(); });

  function buildDrive() {
    const p = $("#panel-drive");
    p.innerHTML = `<div class="xgrid">
     <div class="xcard"><h3>CAMERA</h3><img id="cam" class="xcam" alt="camera (off)"><div class="xrow"><button class="xbtn" id="cam-toggle">START CAMERA</button><span class="muted">5 fps, only while open</span></div></div>
     <div class="xcard"><h3>MANUAL DRIVE <span class="muted">hold to move; stops when you let go</span></h3>
       <div class="pad" id="pad">
         <button data-k="strafeL" disabled>&#8630;</button><button data-k="fwd">&#9650;</button><button data-k="strafeR" disabled>&#8631;</button>
         <button data-k="left">&#10226;</button><button data-k="stop">&#9632;</button><button data-k="right">&#10227;</button>
         <span></span><button data-k="back">&#9660;</button><span></span></div>
       <div class="xrow"><label>speed <input type="range" id="spd" min="0.03" max="0.15" step="0.01" value="0.10"> <span id="spdv">0.10 m/s</span></label></div>
       <div class="xrow"><label>turn <input type="range" id="trn" min="0.1" max="0.4" step="0.05" value="0.30"> <span id="trnv">0.30 rad/s</span></label></div>
       <div class="xrow"><label><input type="checkbox" id="strafe"> allow sideways (sides/rear are poorly sensed)</label></div>
       <div class="muted">Keys: W/S forward/back, A/D turn (while this tab is open and no field is focused). Publishes /cmd_vel_raw only; caps 0.15 m/s, 0.4 rad/s; reverse 0.08.</div></div>
     <div class="xcard" style="grid-column: 1 / -1"><h3>MAP &amp; NAVIGATE <span class="muted">click = goal position, drag = heading</span></h3>
       <div class="xrow" id="mapchip"><span class="badge">map: …</span></div>
       <div class="xmap"><canvas id="map" width="900" height="600"></canvas></div>
       <div class="xrow"><span id="navinfo" class="muted">-</span></div>
       <div class="xrow"><button class="xbtn go" id="goBtn" disabled>GO</button><button class="xbtn" id="cancelBtn">CANCEL GOAL</button>
         <button class="xbtn" id="initBtn" disabled>SET AS INITIAL POSE</button>
         <button class="xbtn go" id="relocBtn">AUTO-LOCALIZE (match scan to map)</button>
         <input type="text" id="wpName" placeholder="waypoint name"><button class="xbtn" id="saveWp">SAVE HERE AS WAYPOINT</button></div>
       <div class="xrow"><select id="wpSel"></select><button class="xbtn go" id="gotoWp">GO TO WAYPOINT</button><button class="xbtn" id="delWp">DELETE</button></div>
       <div class="xrow" id="zoneRow"><label><input type="checkbox" id="zEdit"> EDIT ZONE (map clicks add corners)</label><input type="text" id="zName" placeholder="zone name">
         <select id="zType"><option>manipulation</option><option>navigation_only</option><option>passage</option><option>charging</option></select>
         <button class="xbtn" id="zUndo">UNDO CORNER</button><button class="xbtn" id="zClear">CLEAR</button><button class="xbtn go" id="zSave">SAVE ZONE</button>
         <select id="zSel"></select><button class="xbtn" id="zLoad">EDIT SELECTED</button><button class="xbtn" id="zDel">DELETE SELECTED</button></div>
       <div class="muted" id="zInfo">zones are saved on the loaded map (an overlay file; apartment_zones.yaml is never rewritten)</div></div></div>`;
    const keyMap = { fwd: () => [drv.speed, 0, 0], back: () => [-Math.min(drv.speed, 0.08), 0, 0], left: () => [0, 0, drv.turn], right: () => [0, 0, -drv.turn],
                     strafeL: () => [0, drv.speed, 0], strafeR: () => [0, -drv.speed, 0] };
    $$("#pad button").forEach(b => {
      const k = b.dataset.k;
      const down = (e) => { e.preventDefault(); if (k === "stop") return stopDrive(); const v = keyMap[k](); startDrive(v[0], v[1], v[2], b); };
      b.addEventListener("pointerdown", down); ["pointerup", "pointerleave", "pointercancel"].forEach(ev => b.addEventListener(ev, () => { if (k !== "stop") stopDrive(); }));
    });
    const down = new Set();
    const kmap = { w: "fwd", s: "back", a: "left", d: "right" };
    document.addEventListener("keydown", e => { if (!active("drive") || e.repeat || /INPUT|SELECT|TEXTAREA/.test(document.activeElement.tagName)) return;
      const k = kmap[e.key.toLowerCase()]; if (!k) return; down.add(k); const v = keyMap[k](); startDrive(v[0], v[1], v[2], $(`#pad [data-k=${k}]`)); });
    document.addEventListener("keyup", e => { const k = kmap[e.key.toLowerCase()]; if (k && down.delete(k) && !down.size) stopDrive(); });
    $("#spd").oninput = e => { drv.speed = +e.target.value; $("#spdv").textContent = f(drv.speed) + " m/s"; };
    $("#trn").oninput = e => { drv.turn = +e.target.value; $("#trnv").textContent = f(drv.turn) + " rad/s"; };
    $("#strafe").onchange = e => { drv.strafe = e.target.checked; $$("#pad [data-k^=strafe]").forEach(b => b.disabled = !drv.strafe); };
    let camOn = false;
    $("#cam-toggle").onclick = () => { camOn = !camOn; $("#cam").src = camOn ? "/api/camera.mjpg?t=" + Date.now() : ""; $("#cam-toggle").textContent = camOn ? "STOP CAMERA" : "START CAMERA"; };
    $("#cam").onerror = () => { if (camOn) { toast("no camera frames (stream off, or mode doesn't run the camera)", true); camOn = false; $("#cam-toggle").textContent = "START CAMERA"; } };
    wireMap();
  }

  // ── map canvas ──────────────────────────────────────────────────────
  function worldToPx(m, x, y) { return [(x - m.origin_x) / m.resolution, m.height - (y - m.origin_y) / m.resolution]; }
  function pxToWorld(m, px, py) { return [m.origin_x + px * m.resolution, m.origin_y + (m.height - py) * m.resolution]; }
  function wireMap() {
    const cv = $("#map");
    const pos = (e) => { const r = cv.getBoundingClientRect(); return [(e.clientX - r.left) * cv.width / r.width, (e.clientY - r.top) * cv.height / r.height]; };
    const scale = () => { const m = ST.state && ST.state.map; if (!m) return null; return Math.min(cv.width / m.width, cv.height / m.height); };
    cv.onpointerdown = e => { const s = scale(); if (!s) return;
      if ($("#zEdit").checked) { const m = ST.state.map, p = pos(e); ST.zdraft = (ST.zdraft || []).concat([pxToWorld(m, p[0] / s, p[1] / s).map(v => Math.round(v * 1000) / 1000)]); $("#zInfo").textContent = `${ST.zdraft.length} corner(s)`; return; }
      ST.dragging = { a: pos(e), b: pos(e) }; cv.setPointerCapture(e.pointerId); };
    cv.onpointermove = e => { if (ST.dragging) ST.dragging.b = pos(e); };
    cv.onpointerup = e => {
      const d = ST.dragging; ST.dragging = null; const s = scale(); if (!d || !s) return; const m = ST.state.map;
      const [wx, wy] = pxToWorld(m, d.a[0] / s, d.a[1] / s);
      let yaw = ST.pending ? ST.pending.yaw : 0;
      if (Math.hypot(d.b[0] - d.a[0], d.b[1] - d.a[1]) > 8) yaw = Math.atan2(-(d.b[1] - d.a[1]), d.b[0] - d.a[0]);
      ST.pending = { x: wx, y: wy, yaw }; $("#goBtn").disabled = false; $("#initBtn").disabled = false;
      $("#navinfo").textContent = `target x ${f(wx)} y ${f(wy)} yaw ${f(yaw * 180 / Math.PI, 0)}°`;
    };
    $("#goBtn").onclick = async () => { const t = ST.pending; if (!t) return;
      if (!(await confirmModal(`Navigate to x ${f(t.x)} y ${f(t.y)}? Nav2 plans and drives the base.`, "GO"))) return;
      try { await post("/api/goto", t); toast("goal sent"); } catch (e) { toast(e.message, true); } };
    $("#cancelBtn").onclick = async () => { try { await post("/api/goto/cancel"); stopDrive(); toast("goal cancelled"); } catch (e) { toast(e.message, true); } };
    $("#initBtn").onclick = async () => { const t = ST.pending; if (!t || !(await confirmModal("Tell localization the robot is at the target pose?", "SET POSE"))) return;
      try { await post("/api/initialpose", t); toast("initial pose sent"); } catch (e) { toast(e.message, true); } };
    $("#relocBtn").onclick = async () => {
      if (!(await confirmModal("Match the live scan against the loaded map and set the robot's pose if it is unambiguous? The robot must stand still (about 3 s).", "AUTO-LOCALIZE"))) return;
      $("#relocBtn").disabled = true; $("#navinfo").textContent = "matching the scan to the map…";
      try {
        const r = await post("/api/relocalize"), p = r.pose;
        $("#navinfo").innerHTML = r.trusted ? `<b>localized</b> at x ${f(p.x)} y ${f(p.y)} yaw ${f(p.yaw_deg, 0)}° (score ${f(p.score)}, margin ${f(r.margin)}); pose published` : `<b>NOT sure, nothing published:</b> ${(r.reasons || []).map(esc).join("; ")}${(r.candidates || []).length ? "<br>candidates: " + r.candidates.map(c => `(${f(c.x)}, ${f(c.y)}, ${f(c.yaw_deg, 0)}°, ${f(c.score)})`).join(" · ") : ""}`;
        toast(r.trusted ? "localized" : "ambiguous: not published", !r.trusted);
      } catch (e) { $("#navinfo").textContent = e.message; toast(e.message, true); } finally { $("#relocBtn").disabled = false; }
    };
    $("#zUndo").onclick = () => { ST.zdraft = (ST.zdraft || []).slice(0, -1); };
    $("#zClear").onclick = () => { ST.zdraft = []; };
    $("#zSave").onclick = async () => { const n = $("#zName").value.trim(); if (!n) return toast("name the zone", true);
      if (!(await confirmModal(`Save zone ${n} (${(ST.zdraft || []).length} corners) on the loaded map?`, "SAVE ZONE"))) return;
      try { const r = await post("/api/zones/save", { name: n, polygon: ST.zdraft || [], type: $("#zType").value }); $("#zInfo").textContent = r.detail; ST.zdraft = []; loadZones(); }
      catch (e) { toast(e.message, true); $("#zInfo").textContent = e.message; } };
    $("#zLoad").onclick = () => { const z = (ST.zones || []).find(q => q.name === $("#zSel").value); if (!z) return; ST.zdraft = z.polygon.map(p => p.slice()); $("#zName").value = z.name; $("#zType").value = z.type || "manipulation"; $("#zEdit").checked = true; };
    $("#zDel").onclick = async () => { const n = $("#zSel").value; if (!n || !(await confirmModal(`Delete zone ${n}?`, "DELETE"))) return;
      try { await post("/api/zones/delete", { name: n }); loadZones(); } catch (e) { toast(e.message, true); } };
    $("#saveWp").onclick = async () => { try { await post("/api/waypoints/save", { name: $("#wpName").value.trim() }); toast("waypoint saved"); loadWps(); } catch (e) { toast(e.message, true); } };
    $("#gotoWp").onclick = async () => { const n = $("#wpSel").value; if (!n || !(await confirmModal(`Navigate to waypoint ${n}?`, "GO"))) return;
      try { await post("/api/goto", { waypoint: n }); toast("goal sent"); } catch (e) { toast(e.message, true); } };
    $("#delWp").onclick = async () => { const n = $("#wpSel").value; if (!n || !(await confirmModal(`Delete waypoint ${n}?`, "DELETE"))) return;
      try { await post("/api/waypoints/delete", { name: n }); loadWps(); } catch (e) { toast(e.message, true); } };
  }
  async function loadZones() {
    try { const r = await api("/api/zones"); ST.zones = r.zones; } catch (e) { return; }
    const sel = $("#zSel"); if (sel) sel.innerHTML = ST.zones.map(z => `<option value="${esc(z.name)}">${esc(z.name)}${z.source === "base" ? " (file)" : z.map_status === "mismatch" ? " (other map)" : ""}</option>`).join("");
  }
  async function loadWps() {
    try { ST.wps = (await api("/api/waypoints")).waypoints; } catch (e) { return; }
    const sel = $("#wpSel"); if (sel) sel.innerHTML = ST.wps.map(w => { const bad = w.map_status === "mismatch" || w.map_status === "unknown";
      return `<option value="${esc(w.name)}" ${bad ? "disabled" : ""}>${esc(w.name)}${bad ? " (other map)" : w.map_status === "untagged" ? " (untagged)" : ""}</option>`; }).join("");
  }
  function drawMap() {
    const cv = $("#map"); if (!cv) return; const ctx = cv.getContext("2d"); const s = ST.state;
    ctx.fillStyle = "#cfcbbd"; ctx.fillRect(0, 0, cv.width, cv.height);
    if (!s || !s.available || !s.map) { ctx.fillStyle = "#131313"; ctx.font = "16px monospace"; ctx.fillText(!s ? "connecting…" : (s.error || "no /map yet"), 20, 30); const c = $("#mapchip"); if (c) c.innerHTML = '<span class="badge bad">no /map: start SCAN (slam) or a nav mode with a saved map</span>'; return; }
    const m = s.map, k = Math.min(cv.width / m.width, cv.height / m.height);
    if (!ST.mapImg || ST.mapStamp !== m.stamp) { ST.mapStamp = m.stamp; const im = new Image(); im.onload = () => ST.mapImg = im; im.src = "/api/map.png?t=" + m.stamp; }
    if (ST.mapImg) ctx.drawImage(ST.mapImg, 0, 0, m.width * k, m.height * k);
    const P = (x, y) => { const [a, b] = worldToPx(m, x, y); return [a * k, b * k]; };
    if (s.scan) { ctx.fillStyle = "rgba(232,52,26,.8)"; s.scan.forEach(([x, y]) => { const [a, b] = P(x, y); ctx.fillRect(a - 1, b - 1, 3, 3); }); }
    if (s.plan && s.plan.length) { ctx.strokeStyle = "#ff5b17"; ctx.lineWidth = 2; ctx.beginPath(); s.plan.forEach(([x, y], i) => { const [a, b] = P(x, y); i ? ctx.lineTo(a, b) : ctx.moveTo(a, b); }); ctx.stroke(); }
    ST.wps.filter(w => w.map_status !== "mismatch").forEach(w => { const [a, b] = P(w.x, w.y); ctx.fillStyle = "#2fae53"; ctx.beginPath(); ctx.arc(a, b, 4, 0, 7); ctx.fill(); ctx.fillStyle = "#131313"; ctx.font = "11px monospace"; ctx.fillText(w.name, a + 6, b - 4); });
    const arrow = (x, y, yaw, col, r) => { const [a, b] = P(x, y); ctx.strokeStyle = col; ctx.fillStyle = col; ctx.lineWidth = 3; ctx.beginPath(); ctx.arc(a, b, r, 0, 7); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(a, b); ctx.lineTo(a + Math.cos(yaw) * r * 2, b - Math.sin(yaw) * r * 2); ctx.stroke(); };
    if (s.pose) arrow(s.pose.x, s.pose.y, s.pose.yaw, "#131313", 7);
    (ST.zones || []).filter(z => z.map_status !== "mismatch" && z.polygon.length > 2).forEach(z => { ctx.beginPath(); z.polygon.forEach(([x, y], i) => { const [a, b] = P(x, y); i ? ctx.lineTo(a, b) : ctx.moveTo(a, b); }); ctx.closePath();
      ctx.fillStyle = z.type === "manipulation" ? "rgba(255,91,23,.14)" : "rgba(60,90,200,.10)"; ctx.fill(); ctx.strokeStyle = z.type === "manipulation" ? "#ff5b17" : "#3c5ac8"; ctx.lineWidth = 1.5; ctx.stroke();
      const [a, b] = P(z.polygon[0][0], z.polygon[0][1]); ctx.fillStyle = "#131313"; ctx.font = "11px monospace"; ctx.fillText(z.name, a + 4, b - 4); });
    if (ST.zdraft && ST.zdraft.length) { ctx.strokeStyle = "#e8341a"; ctx.fillStyle = "#e8341a"; ctx.lineWidth = 2; ctx.beginPath(); ST.zdraft.forEach(([x, y], i) => { const [a, b] = P(x, y); i ? ctx.lineTo(a, b) : ctx.moveTo(a, b); });
      if (ST.zdraft.length > 2) ctx.closePath(); ctx.stroke(); ST.zdraft.forEach(([x, y]) => { const [a, b] = P(x, y); ctx.fillRect(a - 3, b - 3, 6, 6); }); }
    if (ST.pending) arrow(ST.pending.x, ST.pending.y, ST.pending.yaw, "#ff5b17", 6);
    if (s.goal) arrow(s.goal.x, s.goal.y, s.goal.yaw, "#2fae53", 6);
    if (ST.dragging) { ctx.strokeStyle = "#ff5b17"; ctx.beginPath(); ctx.moveTo(...ST.dragging.a); ctx.lineTo(...ST.dragging.b); ctx.stroke(); }
    const mi = s.map_info || {};
    const label = mi.source === "slam" ? `<span class="badge ok">BUILDING (SLAM)</span> live map, not saved yet`
      : mi.source === "saved" ? `<span class="badge ok">SAVED MAP</span> <b>${esc(mi.name || "loading name…")}</b> <span class="muted">${esc(mi.yaml || "")}</span>`
      : mi.source ? `<span class="badge">${esc(mi.source)}</span>` : `<span class="badge bad">no map publisher</span>`;
    $("#mapchip").innerHTML = `${label} <span class="muted">${m.width}×${m.height} @ ${f(m.resolution, 3)} m/px</span>`;
    const g = s.goal; $("#cancelBtn").disabled = !(g && ["sending", "navigating"].includes(g.state));
    if (!ST.pending) $("#navinfo").textContent = (g ? `goal ${g.state}${g.distance_remaining != null ? ` · ${f(g.distance_remaining)} m left` : ""}` : "click the map to pick a goal") + (s.nav_server ? "" : " · Nav2 not up");
  }

  // ── MISSIONS ────────────────────────────────────────────────────────
  function buildMissions() {
    $("#panel-missions").innerHTML = `<div class="xgrid">
     <div class="xcard"><h3>MISSIONS</h3><div id="mlist" class="muted">loading…</div>
       <div class="xrow"><button class="xbtn warn" id="mstop">STOP MISSION</button><button class="xbtn" id="mkill">FORCE KILL RUNNER</button></div>
       <div class="xlog" id="mlog"></div></div>
     <div class="xcard"><h3>STATIONS <span class="muted">tagless table docking</span></h3><div id="slist" class="muted">loading…</div>
       <div class="xrow"><select id="sSel"></select><select id="sWp"><option value="">(no nav: already at the predock)</option></select></div>
       <div class="xrow"><label><input type="checkbox" id="sMeasure" checked> measure only (no motion)</label><label><input type="checkbox" id="sUndock" checked> undock on failure</label></div>
       <div class="xrow"><input type="text" id="sProfile" placeholder="policy profile (optional)"><button class="xbtn go" id="sRun">RUN STATION</button></div></div>
     <div class="xcard"><h3>DO TASK <span class="muted">go to a zone, dock at its station, run its policy, undock</span></h3>
       <div class="xrow"><label>zone <select id="dZone"></select></label><label>station <select id="dStation"></select></label><label>policy <select id="dPolicy"></select></label></div>
       <div class="xrow"><input type="text" id="dText" placeholder="task text (default: the station's)"><label>sec <input type="number" id="dDur" min="5" max="1800" style="width:70px"></label></div>
       <div class="xrow"><label>then <select id="dBack"><option value="">stay</option><option value="start">drive back to start</option></select></label><label><input type="checkbox" id="dUndock" checked> undock</label><label><input type="checkbox" id="dReloc" checked> relocalize if unsure</label></div>
       <div class="xrow"><button class="xbtn" id="dPlan">PLAN (no motion)</button><button class="xbtn go" id="dRun">RUN TASK</button></div>
       <div class="xlog" id="dOut"></div></div>
     <div class="xcard"><h3>MAPPING <span class="muted">stack must be in SLAM mode</span></h3>
       <div class="muted">Guided: drive on the DRIVE tab (slowly) while the map builds, then SAVE MAP NOW. Or EXPLORE &amp; MAP and let it fill in the rest; stop it any time and carry on by hand.</div>
       <div class="xrow"><input type="text" id="xName" placeholder="new map name"><label>fence <input type="number" id="xFence" value="2.5" min="1" max="6" step="0.5" style="width:70px"> m</label><label>max <input type="number" id="xMax" value="15" min="1" max="30" style="width:60px"> min</label></div>
       <div class="xrow"><label><input type="checkbox" id="xDry"> dry run (show the goal, no motion)</label><label><input type="checkbox" id="xOver"> overwrite</label></div>
       <div class="xrow"><button class="xbtn go" id="xStart">EXPLORE &amp; MAP</button><button class="xbtn warn" id="xStop">STOP EXPLORING</button></div>
       <div class="xrow"><button class="xbtn" id="xSave">SAVE MAP NOW (as the name above)</button><label><input type="checkbox" id="xRetag" checked> bind SLAM-session waypoints to it</label></div>
       <div class="muted" id="xMaps"></div><div class="xlog" id="xlog"></div></div>
     <div class="xcard"><h3>TEACH STATION <span class="muted">robot must already be at the table</span></h3>
       <div class="xrow"><input type="text" id="tName" placeholder="station name"><select id="tMode"><option value="">station pose</option><option value="predock">predock (backed off)</option></select><input type="number" id="tBack" value="0.70" step="0.05" min="0.3" max="1.5" style="width:80px"></div>
       <div class="xrow"><button class="xbtn go" id="tRun">TEACH</button></div><div class="xlog" id="tlog"></div></div></div>`;
    $("#mstop").onclick = async () => { try { const r = await post("/api/mission/stop"); toast(r.detail); } catch (e) { toast(e.message, true); } };
    $("#mkill").onclick = async () => { if (await confirmModal("Kill the mission runner process?", "KILL")) try { await post("/api/mission/kill"); } catch (e) { toast(e.message, true); } };
    $("#sRun").onclick = async () => { const st = $("#sSel").value; if (!st) return toast("no station selected", true);
      const measure = $("#sMeasure").checked;
      if (!(await confirmModal(measure ? `Measure ${st} (no motion)?` : `DOCK at ${st}? The robot will drive; stay at the e-stop.`, measure ? "MEASURE" : "DOCK"))) return;
      try { await post("/api/stations/run", { station: st, go_predock: $("#sWp").value, measure_only: measure, undock_on_fail: $("#sUndock").checked, policy_profile: $("#sProfile").value.trim() }); toast("started"); } catch (e) { toast(e.message, true); } };
    const dBody = () => ({ zone: $("#dZone").value, station: $("#dStation").value, policy: $("#dPolicy").value, task: $("#dText").value.trim(),
      duration_s: $("#dDur").value, return_to: $("#dBack").value, undock: $("#dUndock").checked, relocalize: $("#dReloc").checked });
    const showPlan = (r) => { $("#dOut").textContent = (r.reasons || []).map(x => "REFUSED: " + x).concat((r.notes || []).map(x => "note: " + x),
      (r.steps || []).map(t => `${t.id.padEnd(12)} ${t.backend.padEnd(10)} ${JSON.stringify(t.params)}`)).join("\n"); };
    const fillStations = () => { const T = ST.tasks; if (!T) return; const z = T.zones.find(q => q.name === $("#dZone").value);
      $("#dStation").innerHTML = ['<option value="">(auto)</option>'].concat((z ? z.stations : []).map(n => `<option>${esc(n)}</option>`)).join(""); };
    $("#dZone").onchange = fillStations;
    $("#dPlan").onclick = async () => { try { showPlan(await post("/api/task/plan", dBody())); } catch (e) { $("#dOut").textContent = e.message; } };
    $("#dRun").onclick = async () => { const b = dBody(); if (!b.zone) return toast("pick a zone", true);
      if (!(await confirmModal(`Run the task at zone ${b.zone}? The robot drives to the station, docks, runs the policy with the arms, then undocks. Stay at the e-stop.`, "RUN TASK"))) return;
      try { const r = await post("/api/task/run", b); showPlan(r.plan); toast("task started"); } catch (e) { toast(e.message, true); } };
    $("#xStart").onclick = async () => { const n = $("#xName").value.trim(); if (!n) return toast("give the map a name", true);
      if (!(await confirmModal(`${$("#xDry").checked ? "Dry run of " : ""}Explore and build map "${n}" within ${$("#xFence").value} m of here? The robot drives by itself (forward only); stay at the e-stop.`, "EXPLORE"))) return;
      try { await post("/api/explore/start", { name: n, fence_radius_m: +$("#xFence").value, max_duration_s: +$("#xMax").value * 60, dry_run: $("#xDry").checked, overwrite: $("#xOver").checked }); toast("exploring…"); } catch (e) { toast(e.message, true); } };
    $("#xStop").onclick = async () => { try { const r = await post("/api/explore/stop"); toast(r.running ? "stopping…" : "stopped"); } catch (e) { toast(e.message, true); } };
    $("#xSave").onclick = async () => { const n = $("#xName").value.trim(); if (!n) return toast("give the map a name", true);
      if (!(await confirmModal(`Save the current SLAM map as "${n}" (map + pose graph)?`, "SAVE"))) return;
      $("#xSave").disabled = true;
      try { const r = await post("/api/map/save", { name: n, overwrite: $("#xOver").checked, retag_live: $("#xRetag").checked }); toast(`saved ${n}${r.retagged.length ? `; ${r.retagged.length} landmark(s) bound to it` : ""}`); }
      catch (e) { toast(e.message, true); } finally { $("#xSave").disabled = false; } };
    $("#tRun").onclick = async () => { const predock = $("#tMode").value === "predock";
      if (!(await confirmModal(`Teach ${$("#tName").value} now (${predock ? "predock" : "station pose"})? The robot must not move meanwhile.`, "TEACH"))) return;
      try { await post("/api/stations/teach", { name: $("#tName").value.trim(), predock, back: +$("#tBack").value }); toast("teaching…"); } catch (e) { toast(e.message, true); } };
  }
  async function refreshMissions() {
    try {
      const [m, s] = await Promise.all([api("/api/missions"), api("/api/stations")]);
      $("#mlist").innerHTML = m.missions.length ? m.missions.map((x, i) => `<div class="xrow"><b>${esc(x.name)}</b><span class="muted">${x.subtasks.map(t => esc(t.id)).join(" → ")}</span><button class="xbtn go" data-run="${i}">RUN</button></div>`).join("") : "no mission graphs in ~/ob15_missions";
      $$("#mlist [data-run]").forEach(b => b.onclick = async () => { const mm = m.missions[+b.dataset.run];
        if (!(await confirmModal(`Run mission "${mm.name}"? The robot will move on its own; stay at the e-stop.`, "RUN"))) return;
        try { await post("/api/mission/run", { file: mm.file }); toast("mission started"); } catch (e) { toast(e.message, true); } });
      $("#mlog").textContent = (m.job.running ? `[running] ${m.job.cmd}\n` : (m.job.exit_code != null ? `[exited ${m.job.exit_code}]\n` : "")) + m.job.log.slice(-40).join("\n");
      $("#slist").innerHTML = s.stations.length ? `<table class="xtable"><tr><th>name</th><th>signature</th><th>predock</th><th>predock pose</th><th>profile</th><th></th></tr>${s.stations.map(x => `<tr><td>${esc(x.name)}</td><td>${x.has_signature ? '<span class="badge ok">taught</span>' : '<span class="badge bad">missing</span>'}</td><td>${x.has_predock_signature ? '<span class="badge ok">taught</span>' : '-'}</td><td>${{ok: '<span class="badge ok">this map</span>', mismatch: '<span class="badge bad">other map</span>', unknown: '<span class="badge">?</span>', untagged: '<span class="badge">untagged</span>', none: '-'}[x.predock_map_status] || '-'}</td><td>${esc(x.policy_profile)}</td><td><button class="xbtn go" data-setst="${esc(x.name)}" title="the robot stands ON the working spot">SET STATION FROM HERE</button> <button class="xbtn" data-setpre="${esc(x.name)}" title="only within 0.30 m of the spot">RE-MEASURE PREDOCK</button></td></tr>`).join("")}</table>` : "no stations taught yet";
      $$("[data-setst]").forEach(b => b.onclick = async () => { const n = b.dataset.setst;
        if (!(await confirmModal(`Is the robot standing EXACTLY on the working spot of station ${n} (the pose the policy was recorded at, arms stowed)? It will relocalize on the map, then write the station's target and predock from that pose. The robot does not move.`, "SET STATION"))) return;
        try { await post("/api/stations/set_station", { station: n }); toast("relocalizing, then writing the station… see the mission log"); } catch (e) { toast(e.message, true); } });
      $$("[data-setpre]").forEach(b => b.onclick = async () => { const n = b.dataset.setpre;
        if (!(await confirmModal(`Measure station ${n} and re-derive its predock pose? ONLY if the robot is within 0.30 m of the working spot (farther out the sideways reading is wrong and the write is refused). The robot does not move; arms stowed, table in view, AMCL sure of its pose.`, "RE-MEASURE"))) return;
        try { await post("/api/stations/set_predock", { station: n }); toast("measuring… see the mission log"); } catch (e) { toast(e.message, true); } });
      const sel = $("#sSel"), cur = sel.value; sel.innerHTML = s.stations.map(x => `<option>${esc(x.name)}</option>`).join(""); if (cur) sel.value = cur;
      const wsel = $("#sWp"), wc = wsel.value; wsel.innerHTML = `<option value="">(no nav: already at the predock)</option>` + s.waypoints.map(n => `<option>${esc(n)}</option>`).join(""); wsel.value = wc;
      if (!ST.tasks || !ST.tasksT || Date.now() - ST.tasksT > 15000) { try { ST.tasks = await api("/api/tasks"); ST.tasksT = Date.now();
        const T = ST.tasks, zsel = $("#dZone"), keep = zsel.value;
        if (T.zones) { zsel.innerHTML = T.zones.map(z => `<option ${z.stations.length ? "" : "disabled"}>${esc(z.name)}</option>`).join(""); if (keep) zsel.value = keep; fillStations();
          $("#dPolicy").innerHTML = ['<option value="">(station default)</option>'].concat(T.policies.map(n => `<option>${esc(n)}</option>`)).join(""); } } catch (e) { ST.tasks = null; } }
      const ex = await api("/api/explore"); $("#xlog").textContent = (ex.job.running ? `[running] ${ex.job.cmd}\n` : (ex.job.exit_code != null ? `[exited ${ex.job.exit_code}]\n` : "")) + ex.job.log.slice(-25).join("\n");
      $("#xMaps").textContent = `saved maps: ${ex.maps.join(", ") || "none"}${ex.slam ? "" : "  (stack is not in SLAM mode)"}`;
      $("#tlog").textContent = (s.teach_job.running ? "[running]\n" : "") + s.teach_job.log.slice(-30).join("\n");
    } catch (e) { /* offline */ }
  }

  // ── BODY ────────────────────────────────────────────────────────────
  function buildBody() {
    $("#panel-body").innerHTML = `<div class="xgrid">
     <div class="xcard"><h3>JOINTS <span class="muted">read-only</span></h3><div id="jtab" class="muted">waiting for /joint_states…</div></div>
     <div class="xcard locked" id="bodyctl"><h3>MOVE <span class="muted">needs the robot in front of you; small steps only</span></h3>
       <div class="xrow"><label><input type="checkbox" id="unlock"> unlock body controls (also needs the token if set)</label></div>
       <div class="xrow"><b>Head</b> pan <input type="number" id="hp" step="0.1" value="0" style="width:70px"> tilt <input type="number" id="ht" step="0.1" value="0" style="width:70px"><button class="xbtn" id="hGo">MOVE HEAD</button></div>
       <div class="xrow"><b>Lift</b><button class="xbtn" data-lift="-0.02">▼ 2 cm</button><button class="xbtn" data-lift="0.02">▲ 2 cm</button></div>
       <div class="xrow"><b>Arm jog</b><select id="aSide"><option>left</option><option>right</option></select><select id="aJ">${[1, 2, 3, 4, 5].map(i => `<option>${i}</option>`).join("")}</select>
         <button class="xbtn" data-jog="-0.1">− 0.1 rad</button><button class="xbtn" data-jog="0.1">+ 0.1 rad</button></div>
       <div class="xrow"><b>Stow</b><button class="xbtn" data-stow="left">LEFT ARM</button><button class="xbtn" data-stow="right">RIGHT ARM</button></div>
       <div class="muted">Works only in arm modes (ros2_control controllers running). Refused while the e-stop is latched.</div></div></div>`;
    const setLock = () => { const on = $("#unlock").checked; $("#bodyctl").classList.toggle("locked", !on); };
    $("#unlock").onchange = setLock;
    const send = async (kind, params, text) => {
      if (!$("#unlock").checked) return toast("unlock body controls first", true);
      if (!(await confirmModal(text, "MOVE"))) return;
      try { const r = await post("/api/body", { kind, params, unlock: true }); toast(r.detail); } catch (e) { toast(e.message, true); } };
    $("#hGo").onclick = () => send("head", { pan: +$("#hp").value, tilt: +$("#ht").value }, "Move the head?");
    $$("[data-lift]").forEach(b => b.onclick = () => send("lift", { delta: +b.dataset.lift }, `Move the lift ${b.dataset.lift} m?`));
    $$("[data-jog]").forEach(b => b.onclick = () => send("arm_jog", { side: $("#aSide").value, joint: +$("#aJ").value, delta: +b.dataset.jog }, `Jog ${$("#aSide").value} arm joint ${$("#aJ").value} by ${b.dataset.jog} rad? Check clearance.`));
    $$("[data-stow]").forEach(b => b.onclick = () => send("stow", { side: b.dataset.stow }, `Move the ${b.dataset.stow} arm to its stowed pose? Check clearance.`));
  }
  function drawBody() {
    const s = ST.state; if (!s || !s.available) { $("#jtab").textContent = s ? s.error : "-"; return; }
    const j = s.joints || {}, names = Object.keys(j).sort();
    $("#jtab").innerHTML = (s.stowed ? `<div class="xrow">stowed: ${Object.entries(s.stowed).map(([k, v]) => `${k} <span class="badge ${v ? "ok" : ""}">${v ? "yes" : "no"}</span>`).join(" ")}</div>` : "")
      + (names.length ? `<table class="xtable">${names.map(n => `<tr><td>${esc(n)}</td><td>${f(j[n], 3)}</td></tr>`).join("")}</table>` : "no joint states");
  }

  // ── SYSTEM ──────────────────────────────────────────────────────────
  function buildSystem() { $("#panel-system").innerHTML = `<div class="xgrid"><div class="xcard"><h3>HOST</h3><div id="sysinfo" class="muted">…</div></div>
     <div class="xcard"><h3>NAV STACK <span class="muted">sensors, base, Nav2, safety</span></h3><div id="stackinfo" class="muted">…</div>
       <div class="xrow"><select id="stMode"><option value="localize">LOCALIZE on a saved map (Go to, named places)</option><option value="slam">MAP: build a new map (SLAM)</option></select><select id="stMap"></select></div>
       <div class="xrow" id="stTuneRow"><label><input type="checkbox" id="stTune" checked> mapping tuning (more scans from a slow drive, keeps thin walls)</label></div>
       <div class="xrow"><label>IMU <select id="stImu"><option value="bno055" selected>bno055 + EKF (default, calibrated)</option><option value="none">none: wheel odometry only, no EKF</option><option value="icm20948">icm20948 + EKF</option></select></label></div>
       <div class="xrow"><button class="xbtn go" id="stStart">START STACK</button><button class="xbtn warn" id="stStop">STOP STACK</button></div><div class="xlog" id="stlog"></div></div>
     <div class="xcard" style="grid-column:1/-1"><h3>SELF-TEST <span class="muted">pass/fail with numbers</span></h3><div id="stSummary" class="muted">…</div>
       <div class="xrow"><button class="xbtn go" id="stRun">RUN CHECKS <span class="muted">(read-only, ~15 s)</span></button><label><input type="checkbox" id="stRound"> also latch + clear the e-stop once</label><button class="xbtn warn" id="stAbort">STOP</button></div>
       <details><summary>Guided motion tests (the robot moves)</summary><div id="stMotion"></div>
         <div class="xrow"><label><input type="checkbox" id="stAtEstop"> I am next to the e-stop and the way is clear</label><button class="xbtn warn" id="stRunMotion">RUN SELECTED MOTION TESTS</button></div></details>
       <div id="stTable"></div><div class="xlog" id="stLog" style="max-height:120px"></div></div>
     <div class="xcard"><h3>SAFETY &amp; NAV</h3><div id="sysnav" class="muted">…</div></div>
     <div class="xcard"><h3>MISSION EVENTS</h3><div class="xlog" id="events"></div></div>
     <div class="xcard"><h3>ROS NODES</h3><div class="xlog" id="nodes"></div></div></div>`; }
  async function refreshStack() {
    try { const k = await api("/api/stack"), mi = k.map_info || {};
      const cur = mi.source === "slam" ? "building a map (SLAM)" : mi.source === "saved" ? `localizing on <b>${esc(mi.name || "saved map")}</b>` : "no map yet";
      $("#stackinfo").innerHTML = `now: ${cur}${k.external.length ? `<br>running from a terminal: ${esc(k.external.join(", "))}` : ""}${k.job.running ? "<br>started by this panel" : ""}${(() => { const u = k.startup || {}; if (u.state === "starting") return `<br><span class="badge">STARTING ${f(u.elapsed, 0)} s</span> waiting for: ${u.waiting.map(esc).join("; ")}`; if (u.state === "timeout") return `<br><span class="badge bad">NOT READY after ${f(u.elapsed, 0)} s</span> ${u.waiting.map(esc).join("; ")}`; if (u.state === "ready") return '<br><span class="badge ok">STACK READY</span>'; return ""; })()}${(() => { const st = ST.state || {}; const ok = st.available && st.nav_server && st.pose; return `<br>ready for Go to: ${ok ? '<span class="badge ok">yes</span>' : '<span class="badge bad">not yet</span> <span class="muted">needs Nav2 up and a map pose (set the initial pose on DRIVE)</span>'}`; })()}`;
      const sel = $("#stMap"), keep = sel.value; sel.innerHTML = k.maps.map(m => `<option value="${esc(m.path)}">${esc(m.name)}</option>`).join(""); if (keep) sel.value = keep;
      $("#stMap").style.display = $("#stMode").value === "localize" ? "" : "none"; $("#stTuneRow").style.display = $("#stMode").value === "slam" ? "" : "none";
      $("#stlog").textContent = k.job.log.slice(-25).join("\n");
      $("#stStart").onclick = async () => { const mode = $("#stMode").value;
        if (!(await confirmModal(mode === "slam" ? "Start the nav stack and build a new map?" : `Start the nav stack localized on ${$("#stMap").selectedOptions[0]?.text}? Sensors and base will come up.`, "START"))) return;
        try { await post("/api/stack/start", { mode, map: $("#stMap").value, imu: $("#stImu").value, mapping_tuned: $("#stTune").checked }); toast("starting…"); } catch (e) { toast(e.message, true); } };
      $("#stStop").onclick = async () => { if (!(await confirmModal("Stop the nav stack that this panel started?", "STOP"))) return;
        try { await post("/api/stack/stop"); toast("stopped"); } catch (e) { toast(e.message, true); } };
    } catch (e) { /* offline */ }
  }
  let STMOTION = null;
  async function refreshSelftest() {
    try { const r = await api("/api/selftest"), rep = r.report;
      if (!STMOTION) { STMOTION = r.motion;
        $("#stMotion").innerHTML = Object.entries(r.motion).map(([k, v]) => `<div class="xrow"><label><input type="checkbox" class="stm" value="${esc(k)}"> <b>${esc(k)}</b> ${esc(v.what)}</label><span class="muted">moves: ${esc(v.moves)} · needs: ${esc(v.needs)}</span></div>`).join("");
        $("#stRun").onclick = async () => { try { await post("/api/selftest/run", { estop_roundtrip: $("#stRound").checked }); toast("self-test running"); refreshSelftest(); } catch (e) { toast(e.message, true); } };
        $("#stAbort").onclick = async () => { try { await post("/api/selftest/stop"); toast("stopping"); } catch (e) { toast(e.message, true); } };
        $("#stRunMotion").onclick = async () => { const motion = [...document.querySelectorAll(".stm:checked")].map(x => x.value);
          if (!motion.length) return toast("tick at least one test", true);
          if (!(await confirmModal(`Run ${motion.join(", ")}? The robot WILL MOVE${motion.includes("estop_stop") ? " and the e-stop will be left LATCHED" : ""}. Stay at the e-stop.`, "MOVE THE ROBOT"))) return;
          try { await post("/api/selftest/run", { motion, confirm: $("#stAtEstop").checked, estop_roundtrip: $("#stRound").checked }); toast("motion tests starting in a moment"); refreshSelftest(); } catch (e) { toast(e.message, true); } };
      }
      const run = r.job.running;
      $("#stRun").disabled = run; $("#stRunMotion").disabled = run;
      const cls = { PASS: "ok", WARN: "", FAIL: "bad", SKIP: "" };
      $("#stSummary").innerHTML = run ? '<span class="badge">RUNNING…</span>' : rep ? `<span class="badge ${rep.summary.ok ? "ok" : "bad"}">${rep.summary.ok ? "NO FAILURES" : rep.summary.FAIL + " FAILED"}</span> ${rep.summary.PASS} pass · ${rep.summary.WARN} warn · ${rep.summary.SKIP} skipped · ${f(rep.age_s / 60, 0)} min ago${rep.meta && rep.meta.motion && rep.meta.motion.length ? " · with motion" : ""}` : "no report yet: run the checks";
      $("#stTable").innerHTML = rep && !run ? `<table class="xtable">${rep.results.map(x => `<tr><td><span class="badge ${cls[x.status] || ""}">${esc(x.status)}</span></td><td>${esc(x.title)}${x.group === "motion" ? ' <span class="muted">(motion)</span>' : ""}</td><td>${x.value == null ? "" : esc(typeof x.value === "number" ? +x.value.toPrecision(3) : x.value)}</td><td class="muted">${esc(x.limit)}</td><td class="muted">${esc(x.detail)}</td></tr>`).join("")}</table>` : "";
      $("#stLog").textContent = run || (rep == null) ? r.job.log.slice(-12).join("\n") : "";
    } catch (e) { /* offline */ }
  }
  async function refreshSystem() {
    refreshStack(); refreshSelftest();
    try { const s = await api("/api/system");
      $("#sysinfo").innerHTML = `load ${(s.load || []).join(" / ")} (${s.cpus} cpus)<br>memory ${f(s.mem_used_pct, 0)} %<br>${(s.temps || []).map(t => `${esc(t.zone)} ${t.c} °C`).join("<br>")}<br>up ${f((s.uptime_s || 0) / 3600, 1)} h · panel ${f((s.panel_uptime_s || 0) / 60, 0)} min`;
      $("#nodes").textContent = (s.nodes || []).join("\n") || (s.ros ? "none" : "ROS bridge not available"); } catch (e) { /* offline */ }
    const st = ST.state; if (st && st.available) {
      const b = (v, good) => `<span class="badge ${v == null ? "" : (v === good ? "ok" : "bad")}">${v == null ? "unknown" : v}</span>`;
      $("#sysnav").innerHTML = `map ${(st.map_info && st.map_info.source) ? (st.map_info.source === "slam" ? "building (SLAM)" : esc((st.map_info.name || "saved"))) : "none"}<br>e-stop ${b(st.estop, false)}<br>self-collision ${b(st.self_collision, false)}<br>Nav2 server ${b(st.nav_server, true)}<br>map pose ${st.pose ? `${f(st.pose.x)}, ${f(st.pose.y)}` : "none"}<br>joint feedback age ${st.joints_age_s == null ? "-" : f(st.joints_age_s, 1) + " s"}`;
      $("#events").textContent = (st.events || []).map(e => JSON.stringify(e)).join("\n");
    }
  }

  // ── token setting + polling ─────────────────────────────────────────
  function addTokenCard() {
    const card = el(`<div class="xcard" style="margin:14px 20px"><h3>ACCESS TOKEN</h3><div class="xrow"><input type="text" id="tok" placeholder="token printed at panel start / ~/.config/robot_web_ui/token"><button class="xbtn" id="tokSave">SAVE</button><span id="tokState" class="muted"></span></div>
      <div class="muted">Needed to drive, run missions/modes or move the body. The E-STOP button never needs it.</div></div>`);
    $("#panel-setup").appendChild(card);
    $("#tok").value = localStorage.getItem(TOKEN_KEY) || "";
    $("#tokSave").onclick = async () => { localStorage.setItem(TOKEN_KEY, $("#tok").value.trim());
      try { await post("/api/auth/check"); $("#tokState").textContent = "ok"; }
      catch (e) { $("#tokState").textContent = "rejected"; } };
  }
  // READY / NOT READY banner on every tab (advisory here; the server enforces it on every motion endpoint)
  function ensureReadyBar() {
    if ($("#readybar")) return $("#readybar");
    const bar = el('<div id="readybar" class="xcard" style="margin:8px 20px;padding:8px 14px"></div>');
    const tabs = document.querySelector(".tabs"); tabs.parentNode.insertBefore(bar, tabs); return bar;
  }
  function renderReady() {
    const bar = ensureReadyBar(), s = ST.state, r = s && s.ready;
    if (!s || !s.available || !r) { bar.innerHTML = `<span class="badge">ROBOT: ${s ? "ROS not available" : "no connection"}</span>`; return; }
    const part = (name, x) => x.ready ? `<span class="badge ok">${name} READY</span>` : `<span class="badge bad">${name} NOT READY</span>`;
    const miss = [...new Set([...r.drive.missing, ...r.nav.missing])];
    bar.innerHTML = `${part("DRIVE", r.drive)} ${part("NAV", r.nav)}` + (miss.length ? `<ul class="muted" style="margin:6px 0 0;padding-left:18px">${miss.map(m => `<li>${esc(m)}</li>`).join("")}</ul>` : "");
  }
  // banner shown on any 401: the panel needs its token
  window.askToken = function () {
    if ($("#tokbar")) return;
    const bar = el(`<div id="tokbar" class="xcard" style="position:fixed;top:8px;left:50%;transform:translateX(-50%);z-index:50;max-width:92vw">
      <b>TOKEN NEEDED</b> <span class="muted">(printed when the panel starts; ~/.config/robot_web_ui/token on the robot)</span>
      <div class="xrow"><input type="text" id="tokbarIn" placeholder="token" autocomplete="off"><button class="xbtn go" id="tokbarOk">SAVE</button><button class="xbtn" id="tokbarX">LATER</button></div></div>`);
    document.body.appendChild(bar);
    $("#tokbarOk").onclick = () => { localStorage.setItem(TOKEN_KEY, $("#tokbarIn").value.trim()); bar.remove(); toast("token saved: try again"); const t = $("#tok"); if (t) t.value = localStorage.getItem(TOKEN_KEY); };
    $("#tokbarX").onclick = () => bar.remove();
  };
  let busy = false;
  async function poll() {
    if (busy || document.hidden) return; busy = true;
    try {
      ST.state = await api("/api/robot/state" + (active("body") ? "?joints=1" : "")); renderReady();
      if (active("drive")) drawMap();
      if (active("body")) drawBody();
      if (active("system")) refreshSystem();
      if (active("missions")) refreshMissions();
    } catch (e) { ST.state = null; renderReady(); if (active("drive")) drawMap(); }
    busy = false;
  }
  document.addEventListener("click", e => { if (e.target.closest(".tab") && !active("drive")) stopDrive(); });
  buildDrive(); buildMissions(); buildBody(); buildSystem(); addTokenCard(); loadWps(); loadZones();
  setInterval(poll, 700);
})();
