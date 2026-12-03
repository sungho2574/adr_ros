/* Flight Analyzer — uPlot 차트, 커서/줌 연동, 기록 목록 사이드바. */
"use strict";

const T = "/pl/control/status";
const D = "/pl/detection/status";
const M = "/adr/monitor/status";
const FC = "/adr/telemetry/fc_status";
const RC = "/adr/telemetry/rc";
const IMU = "/adr/telemetry/imu";
const BATTERY = "/adr/telemetry/battery";
const CONTROL = "/adr/control/status";
const ACTION = "/adr/control/action";
const OUTPUT_RATES = "viewer/output_rates";
const LEGACY_TOPICS = new Map([
  ["/camera/camera_info", "/adr/camera/camera_info"],
  ["/pl/camera/camera_info", "/adr/camera/camera_info"],
  ["/pl/monitor/status", M],
  ["/target_pose", "/pl/target_pose"],
  ["/target_pose_world", "/pl/target_pose_world"],
]);

function panel(title, topic, fields, note) {
  return { title, note, series: fields.map((field) => {
    const [f, label] = Array.isArray(field) ? field : [field, field];
    return { t: topic, f, label };
  }) };
}

const PALETTE = ["#60a5fa", "#f87171", "#4ade80", "#fbbf24", "#c084fc", "#22d3ee", "#f472b6", "#a3e635"];

function standardPanels() {
  const hasColumn = (topic, field) => fieldCol(topic, field)?.some(Number.isFinite);
  const attitude = hasColumn(IMU, "roll_deg") ? IMU : M;
  const anglePrefix = attitude === IMU ? "" : "flight_attitude_";
  const voltage = hasColumn(BATTERY, "voltage") ? BATTERY : M;
  const remaining = hasColumn(BATTERY, "remaining_pct") ? BATTERY : M;
  return [
    panel("Output rates", OUTPUT_RATES,
      [["camera", "Camera"], ["perception", "GateNet"], ["detection", "ArUco"],
        ["imu", "IMU"], ["policy", "Policy"], ["control", "Control"], ["viz", "Viz"]], "Hz in 1 s bins"),
    panel("GateNet latency", "/adr/perception/latency_ms", [["data", "Camera to inference"]], "[ms]"),
    {
      title: "FC status",
      flags: true,
      series: [["connected", "Connected"], ["armed", "ARM"], ["msp_override", "MSP Override"]]
        .map(([f, label], i) => ({ t: FC, f, label, add: i, step: true })),
    },
    panel("Attitude", attitude, [["roll_deg", "Roll"], ["pitch_deg", "Pitch"], ["yaw_deg", "Yaw"]]
      .map(([field, label]) => [anglePrefix + field, label]), "[deg] · Betaflight heading"),
    panel("Angular velocity", IMU,
      [["angular_velocity_x", "X"], ["angular_velocity_y", "Y"], ["angular_velocity_z", "Z"]], "Body FLU [rad/s]"),
    panel("Acceleration", IMU,
      [["linear_acceleration_x", "X"], ["linear_acceleration_y", "Y"], ["linear_acceleration_z", "Z"]], "Body FLU [m/s²]"),
    panel("Battery voltage", voltage,
      [[voltage === BATTERY ? "voltage" : "battery_value_voltage_v", "Voltage"]], "[V]"),
    panel("Battery remaining", remaining,
      [[remaining === BATTERY ? "remaining_pct" : "battery_value_remaining_pct", "Remaining"]], "[%]"),
    panel("Battery current", BATTERY, [["current", "Current"]], "[A] · negative while discharging"),
    panel("RC sticks", RC,
      [["throttle_us", "Throttle"], ["roll_us", "Roll"], ["pitch_us", "Pitch"], ["yaw_us", "Yaw"]],
      "FC-reported channels [µs]"),
    panel("RC AUX", RC,
      Object.keys(rec.topics[RC]?.fields ?? {})
        .filter((field) => /^aux_us_[0-9]+$/.test(field))
        .map((field) => [field, Number(field.slice("aux_us_".length)) + 1])
        .sort((a, b) => a[1] - b[1])
        .map(([field, channel]) => [field, `AUX${channel}`]),
      "FC-reported channels [µs]"),
    panel("Policy action", ACTION,
      [["data_0", "Throttle"], ["data_1", "Roll"], ["data_2", "Pitch"], ["data_3", "Yaw rate"]], "Normalized"),
    panel("Policy rate", CONTROL, [["step_hz", "Measured"]], "[Hz]"),
    panel("Policy timing", CONTROL,
      [["step_ms", "Inference"], ["mask_age_ms", "Mask age"], ["imu_age_ms", "IMU age"]], "[ms]"),
    panel("Policy gate index", CONTROL, [["gate_index", "Current gate"], ["next_gate_index", "Next gate"]], "Zero-based"),
    {
      ...panel("Policy gate position", CONTROL,
        [["gate_position_m_0", "X"], ["gate_position_m_1", "Y"], ["gate_position_m_2", "Z"]], "Gate frame [m]"),
      showPoints: true,
    },
    panel("Landing state", T, [["active", "Mode active"], ["target_lost", "Target lost"]], "0 / 1"),
    panel("ArUco detection", D, [["detected", "Marker detected"], ["pose_valid", "Pose valid"]], "0 / 1"),
    {
      title: "Marker relative to drone",
      note: "Body FRD [m] · dashed = KF sample logged by the controller",
      spanGaps: false,
      series: ["Forward", "Right", "Down"].flatMap((axis, i) => [
        { t: M, f: `detection_value_body_position_m_${i}`, label: `ArUco ${axis}`, color: PALETTE[i] },
        { t: T, f: `kf_target_frd_m_${i}`, label: `KF ${axis}`, color: PALETTE[i], dash: [5, 4] },
      ]),
    },
    panel("Estimated target position", "/pl/target_pose_world",
      [["pose_position_x", "North"], ["pose_position_y", "East"], ["pose_position_z", "Down"]], "Local NED [m]"),
    panel("Ground and vertical speed", M,
      [["velocity_value_horizontal_m_s", "Horizontal"], ["velocity_value_vertical_m_s", "Down"]], "[m/s]"),
    panel("GPS", M, [["gps_value_fix_type", "Fix type"], ["gps_value_satellites", "Satellites"]]),
  ];
}

const STATE_COLORS = {
  DISARMED: "rgba(160,160,160,0.14)",
  ARMED: "rgba(255,165,0,0.18)",
  AUTO: "rgba(0,220,0,0.18)",
  "NO STATUS": "rgba(255,0,0,0.18)",
  IDLE: "rgba(148,163,184,0.14)",
  SEARCH: "rgba(148,163,184,0.10)",
  ALIGN: "rgba(255,165,0,0.18)",
  APPROACH: "rgba(255,235,0,0.16)",
  FINAL_APPROACH: "rgba(59,130,246,0.20)",
  FINISHED: "rgba(0,220,0,0.18)",
  ABORTED: "rgba(255,0,0,0.18)",
  INACTIVE: "rgba(148,163,184,0.07)",
};
const stateLabel = (state) => ({ ARMED: "ARM", DISARMED: "DISARM" })[state] ?? state;
const CHART_H = 210;

// ---------------------------------------------------------------- 상태
let rec = null;            // 현재 기록 데이터
let charts = [];           // uPlot 인스턴스
let stateSegs = [];        // [{t0, t1, state}]
let syncing = false;       // 줌 전파 재진입 방지
let records = [];
let currentId = null;
let customPanels = loadLS("pl_analyzer.custom", []).map((p) => ({
  ...p,
  series: p.series.map((s) => ({ ...s, t: LEGACY_TOPICS.get(s.t) ?? s.t })),
}));
let layout = loadLS("pl_analyzer.layout", "split") === "graphs" ? "graphs" : "split";
let sceneCenter = loadLS("pl_analyzer.scene_center", "origin");
let scene, sceneRecord, scenePromise;
let sceneReady = false;
let displayTime = 0;
let vmode = loadLS("pl_analyzer.vmode", "play");      // "play"(영상 재생) | "follow"(그래프 커서 따라감)
let sidebarCollapsed = loadLS("pl_analyzer.sidebar_collapsed", false);
// 영상과 3D가 공유하는 재생 상태
const V = { t: 0, playing: false, speed: 1, shown: -1, want: -1, loading: false, lastTs: 0, lastCursor: 0, request: null, raf: 0 };

const $ = (id) => document.getElementById(id);

function setContentLoading(show) {
  const overlay = $("content-loading");
  if (!show) {
    overlay.hidden = true;
    return;
  }
  const content = $("content").getBoundingClientRect();
  const topbar = $("topbar").getBoundingClientRect();
  overlay.style.left = `${Math.max(0, content.left)}px`;
  overlay.style.right = `${Math.max(0, window.innerWidth - content.right)}px`;
  overlay.style.top = `${Math.max(0, topbar.bottom)}px`;
  overlay.style.bottom = "0";
  overlay.hidden = false;
}

function loadLS(k, d) { try { return JSON.parse(localStorage.getItem(k)) ?? d; } catch { return d; } }
function saveLS(k, v) { try { localStorage.setItem(k, JSON.stringify(v)); } catch { /* 무시 */ } }

async function api(path, opts) {
  const r = await fetch(path, opts);
  const j = await r.json().catch(() => ({}));
  if (!r.ok) throw new Error(j.error || `${r.status} ${r.statusText}`);
  return j;
}

function fmtDur(s) {
  if (!isFinite(s)) return "—";
  const m = Math.floor(s / 60);
  return m ? `${m}분 ${(s % 60).toFixed(0)}초` : `${s.toFixed(1)}초`;
}
function fmtSize(b) {
  if (b > 1e9) return (b / 1e9).toFixed(1) + " GB";
  if (b > 1e6) return (b / 1e6).toFixed(1) + " MB";
  return (b / 1e3).toFixed(0) + " KB";
}
function fmtVal(v) {
  if (v == null || !isFinite(v)) return "—";
  const a = Math.abs(v);
  if (a !== 0 && (a < 1e-3 || a >= 1e5)) return v.toExponential(2);
  return a >= 100 ? v.toFixed(1) : a >= 10 ? v.toFixed(2) : v.toFixed(4);
}
function cssVar(n) { return getComputedStyle(document.documentElement).getPropertyValue(n).trim(); }

// ---------------------------------------------------------------- 기록 목록
async function loadRecords(latest = false) {
  const j = await api("/api/records");
  records = j.records;
  renderRecords();
  const want = decodeURIComponent(location.hash.slice(1));
  const preferred = (latest ? null : records.find((r) => r.id === want)) || records[0];
  if (preferred) await openRecord(preferred.id);
}
function renderRecords() {
  const ul = $("rec-list");
  ul.innerHTML = "";
  if (!records.length) {
    ul.innerHTML = `<li class="empty">이 폴더에 기록(.db3)이 없음</li>`;
    return;
  }
  let previousDate = null;
  for (const r of records) {
    const date = r.start ? r.start.slice(0, 10) : "날짜 알 수 없음";
    if (date !== previousDate) {
      const heading = document.createElement("li");
      heading.className = "rec-date";
      heading.textContent = date;
      ul.appendChild(heading);
      previousDate = date;
    }
    const li = document.createElement("li");
    li.className = r.id === currentId ? "active" : "";
    li.innerHTML = `<div class="rec-name"></div><div class="rec-sub"></div>`;
    const name = li.children[0];
    name.append(document.createTextNode(r.name));
    const sub = li.children[1];
    if (r.profile === "real" || r.profile === "smoke") {
      const tag = document.createElement("span");
      tag.className = "record-tag";
      tag.dataset.profile = r.profile;
      tag.textContent = r.profile.toUpperCase();
      sub.appendChild(tag);
    }
    const parts = [
      r.start ? r.start.replace("T", " ").slice(5, 16) : null,
      r.duration != null ? fmtDur(r.duration) : null,
      fmtSize(r.size),
    ].filter(Boolean);
    for (const p of parts) { const s = document.createElement("span"); s.textContent = p; sub.appendChild(s); }
    li.onclick = () => openRecord(r.id);
    ul.appendChild(li);
  }
}

// ---------------------------------------------------------------- 기록 열기
async function openRecord(id) {
  setPlaying(false);
  $("v-export").disabled = true;
  const config = $("record-config");
  config.open = false;
  config.hidden = true;
  $("record-config-yaml").textContent = "";
  currentId = id;
  history.replaceState(null, "", "#" + encodeURIComponent(id));
  renderRecords();
  $("rec-title").textContent = records.find((r) => r.id === id)?.name ?? id;
  $("rec-meta").textContent = "불러오는 중…";
  $("errors").innerHTML = "";
  setContentLoading(true);
  let selected;
  try {
    selected = await api("/api/record?id=" + encodeURIComponent(id));
  } catch (e) {
    if (currentId !== id) return;
    setContentLoading(false);
    $("rec-meta").textContent = "";
    $("errors").innerHTML = `<div></div>`;
    $("errors").firstChild.textContent = "불러오기 실패: " + e.message;
    return;
  }
  if (currentId !== id) return;
  rec = selected;
  if (typeof rec.real_yaml === "string") {
    $("record-config-yaml").textContent = rec.real_yaml;
    config.hidden = false;
  }
  setContentLoading(false);
  const topics = Object.keys(rec.topics);
  const samples = (rec.topics[ACTION] ?? rec.topics[CONTROL] ?? rec.topics[T])?.t.length;
  $("rec-meta").textContent =
    [fmtDur(rec.duration), `토픽 ${topics.length}개`, samples == null ? null : `제어 샘플 ${samples}개`]
    .filter(Boolean).join(" · ");
  $("errors").innerHTML = "";
  for (const e of rec.errors || []) {
    const d = document.createElement("div");
    d.textContent = "역직렬화 실패(건너뜀): " + e;
    $("errors").appendChild(d);
  }
  if (rec.output_rates) rec.topics[OUTPUT_RATES] = rec.output_rates;
  stateSegs = buildStateSegs();
  renderStateLegend();
  fillFieldList();
  renderPanels();
  resetTimeline();
  updateScene();
}

function buildStateSegs() {
  const hud = rec.topics[M];
  const flight = hud?.strings?.flight_mode ? hud : rec.topics[FC];
  const src = flight ?? rec.topics[T];
  const st = flight ? (flight.strings.flight_mode ?? flight.strings.mode) : src?.strings?.state;
  if (!st) return [];
  const segs = [];
  let cur = null;
  for (let i = 0; i < st.length; i++) {
    const state = flight ? (st[i] || "NO STATUS") : (src.fields.active?.[i] ? st[i] : "INACTIVE");
    if (!cur || cur.state !== state) {
      if (cur) cur.t1 = src.t[i];
      cur = { state, t0: src.t[i], t1: src.t[i] };
      segs.push(cur);
    }
  }
  if (cur) cur.t1 = src.t[src.t.length - 1];
  return segs;
}
function stateAt(t) {
  let lo = 0, hi = stateSegs.length - 1, ans = null;
  while (lo <= hi) {
    const m = (lo + hi) >> 1;
    if (stateSegs[m].t0 <= t) { ans = stateSegs[m]; lo = m + 1; } else hi = m - 1;
  }
  return ans && t <= ans.t1 ? ans.state : "";
}

function renderStateLegend() {
  const el = $("state-legend");
  el.innerHTML = "";
  if (!stateSegs.length) return;
  const present = new Set(stateSegs.map((s) => s.state));
  for (const [k, c] of Object.entries(STATE_COLORS)) {
    if (!present.has(k)) continue;
    const s = document.createElement("span");
    s.innerHTML = `<i style="background:${c.replace(/[\d.]+\)$/, "0.55)")}"></i>${stateLabel(k)}`;
    el.appendChild(s);
  }
}

function fillFieldList() {
  const dl = $("field-list");
  dl.innerHTML = "";
  for (const [tp, d] of Object.entries(rec.topics)) {
    for (const f of Object.keys(d.fields)) {
      const o = document.createElement("option");
      o.value = `${tp} ${f}`;
      dl.appendChild(o);
    }
  }
  $("custom-add").hidden = false;
}

// ---------------------------------------------------------------- 차트
function destroyCharts() {
  charts.forEach((c) => c.destroy());
  charts = [];
}

function renderPanels() {
  destroyCharts();
  $("empty").hidden = true;
  const container = $("control-panels");
  container.replaceChildren();
  for (const p of [...standardPanels(), ...customPanels.map((p, i) => ({ ...p, custom: i }))]) {
    if (p.series.some((s) => fieldCol(s.t || T, s.f))) container.appendChild(makePanel(p));
  }
}

function makePanel(p) {
  const det = document.createElement("section");
  det.className = "panel";
  const head = document.createElement("div");
  head.className = "panel-head";
  const title = document.createElement("div");
  title.className = "panel-title";
  title.textContent = p.title;
  const note = document.createElement("div");
  note.className = "note";
  note.textContent = p.note || "";
  head.append(title, note);
  if (p.custom != null) {
    const x = document.createElement("button");
    x.className = "btn small panel-delete";
    x.textContent = "삭제";
    x.onclick = () => {
      customPanels.splice(p.custom, 1);
      saveLS("pl_analyzer.custom", customPanels);
      renderPanels();
    };
    head.appendChild(x);
  }
  det.appendChild(head);
  const body = document.createElement("div");
  det.appendChild(body);

  const built = buildData(p);
  if (!built) {
    body.innerHTML = '<div class="missing">이 기록에 해당 필드가 없음</div>';
    return det;
  }
  const help = makeHelp(p, built);
  body.appendChild(help);
  const chartEl = document.createElement("div");
  body.appendChild(chartEl);
  const chart = makeChart(p, built, chartEl);
  bindToggles(p, built.specs, help, chart);
  return det;
}

function seriesName(s, multiTopic) {
  if (s.label) return s.label;
  return multiTopic && s.t !== T ? `${s.t.split("/").pop()}.${s.f}` : s.f;
}
function fieldCol(tp, f) {
  return rec.topics[tp]?.fields[f] ?? null;
}
function seriesColor(s, i) { return s.color || PALETTE[i % PALETTE.length]; }

/* 패널 위 필터 칩: [체크박스][필드명][수식] 을 작은 버튼으로 나열. 칩 클릭 = 선 켜기/끄기. */
function makeHelp(p, { specs, multiTopic }) {
  const box = document.createElement("div");
  box.className = "help";
  specs.forEach((s, i) => {
    const chip = document.createElement("label");
    chip.className = "chip";
    chip.innerHTML = `<input type="checkbox" class="cb"><span class="nm mono"></span>`;
    chip.querySelector(".cb").checked = seriesShown(p, s);
    chip.querySelector(".nm").textContent = seriesName(s, multiTopic) + (s.scale === "y2" ? " (R)" : "");
    chip.title = s.f;
    chip.style.setProperty("--series", seriesColor(s, i));
    box.appendChild(chip);
  });
  return box;
}

/* 선 표시 여부 — 패널·필드별로 브라우저에 기억. 기본은 패널 정의의 show(없으면 켬). */
const showKey = (p, s) => `pl_analyzer.show.${p.title}.${s.t || T}.${s.f}`;
function seriesShown(p, s) { return loadLS(showKey(p, s), s.show ?? true); }

/* 수식표 체크박스 ↔ 차트 선 표시 연동 (범례 클릭으로 바꿔도 체크박스가 따라간다). */
function bindToggles(p, specs, box, u) {
  const cbs = box.querySelectorAll(".cb");
  cbs.forEach((cb, i) => {
    cb.onchange = () => u.setSeries(i + 1, { show: cb.checked });
  });
  u.hooks.setSeries = u.hooks.setSeries || [];
  u.hooks.setSeries.push((u, idx, opts) => {
    if (idx == null || opts.show == null || !cbs[idx - 1]) return;
    cbs[idx - 1].checked = opts.show;
    saveLS(showKey(p, specs[idx - 1]), opts.show);
  });
}

/* 패널의 시리즈들을 하나의 x축으로 정렬. 토픽이 여러 개면 uPlot.join 으로 합친다. */
function buildData(p) {
  const groups = new Map();   // topic → [spec]
  for (const s of p.series) {
    const tp = s.t || T;
    if (!fieldCol(tp, s.f)) continue;
    if (!groups.has(tp)) groups.set(tp, []);
    groups.get(tp).push(s);
  }
  if (!groups.size) return null;
  const tables = [], specs = [];
  for (const [tp, ss] of groups) {
    const d = rec.topics[tp];
    const cols = ss.map((s) => {
      const src = fieldCol(tp, s.f);
      if (s.mul == null && s.add == null) return src;
      const mul = s.mul ?? 1, add = s.add ?? 0;
      return src.map((v) => (v == null ? null : v * mul + add));
    });
    tables.push([d.t, ...cols]);
    specs.push(...ss.map((s) => ({ ...s, t: tp })));
  }
  const data = tables.length === 1
    ? tables[0]
    : uPlot.join(tables, tables.map((t) => t.slice(1).map(() => 1)));   // 1 = 원래 null(끊김)은 유지
  return { data, specs, multiTopic: groups.size > 1 };
}

function chartWidth() {
  return Math.max(300, $("graphs").clientWidth - 22);
}

function makeChart(p, { data, specs, multiTopic }, el) {
  const axisStroke = cssVar("--axis"), grid = cssVar("--grid");
  const hasY2 = specs.some((s) => s.scale === "y2");
  const series = [{ label: "t[s]", value: (u, v) => (v == null ? "—" : v.toFixed(3)) }];
  specs.forEach((s, i) => {
    const mul = s.mul ?? 1, add = s.add ?? 0;
    series.push({
      label: seriesName(s, multiTopic),
      scale: s.scale || "y",
      stroke: seriesColor(s, i),
      width: s.width ?? 1.5,
      dash: s.dash,
      show: seriesShown(p, s),
      spanGaps: p.spanGaps ?? multiTopic,
      paths: s.step ? uPlot.paths.stepped({ align: 1 }) : undefined,
      points: { show: p.showPoints ?? false },
      value: (u, v) => (v == null ? "—" : p.flags ? String(Math.round((v - add) / mul)) : fmtVal((v - add) / mul)),
    });
  });
  const dur = rec.duration || 1;
  const axes = [
    { stroke: axisStroke, grid: { stroke: grid }, ticks: { stroke: grid } },
    p.flags
      ? { stroke: axisStroke, grid: { show: false }, ticks: { show: false }, size: 110,
          splits: () => specs.map((s) => (s.add ?? 0) + 0.4),   // 각 플래그 줄 가운데에 이름
          values: () => specs.map((s) => seriesName(s, false)) }
      : { stroke: axisStroke, grid: { stroke: grid }, ticks: { stroke: grid }, size: 60 },
  ];
  if (hasY2) axes.push({ scale: "y2", side: 1, stroke: axisStroke, grid: { show: false }, size: 50 });

  const opts = {
    width: chartWidth(),
    height: CHART_H,
    series,
    axes,
    scales: {
      x: { time: false, auto: false, range: (u, mn, mx) => [mn ?? 0, mx ?? dur] },
      ...(p.flags ? { y: { auto: false, range: [-0.2, p.series.length] } } : {}),
    },
    legend: { live: true },
    cursor: {
      sync: { key: "precision-landing", setSeries: false },
      drag: { x: true, y: false, setScale: true },
      bind: { dblclick: () => () => { resetZoom(); return null; } },
      points: { size: 6 },
    },
    plugins: [statePlugin()],
    hooks: {
      setScale: [(u, key) => {
        if (key !== "x" || syncing) return;
        syncing = true;
        const { min, max } = u.scales.x;
        for (const c of charts) if (c !== u) c.setScale("x", { min, max });
        syncing = false;
      }],
      setCursor: [(u) => {
        const { left, idx } = u.cursor;
        if (left == null || left < 0 || idx == null) return;
        const t = u.posToVal(left, "x");
        if (vmode === "follow") {
          if (timelineOn()) showAt(t);
        }
      }],
    },
  };
  const u = new uPlot(opts, data, el);
  // 범례 이름에 마우스를 올리면 설명이 뜨게 한다
  u.root.querySelectorAll(".u-legend tr.u-series").forEach((tr, i) => {
    const s = specs[i - 1];
    if (s) tr.title = s.f;
  });
  // Play 모드에서 그래프를 클릭하면 영상이 그 시각으로 이동한다(드래그 확대와는 별개).
  let downX = null;
  u.over.addEventListener("mousedown", (e) => { downX = e.clientX; });
  u.over.addEventListener("mouseup", (e) => {
    if (downX == null || Math.abs(e.clientX - downX) > 3) return;
    if (timelineOn() && vmode === "play" && u.cursor.left >= 0) seekTimeline(u.posToVal(u.cursor.left, "x"));
  });
  u.setScale("x", { min: 0, max: dur });
  // 방금 만든 차트를 다른 차트들의 현재 줌에 맞춘다
  if (charts.length) {
    const { min, max } = charts[0].scales.x;
    u.setScale("x", { min, max });
  }
  charts.push(u);
  return u;
}

/* Use the landing phase to shade the chart background. */
function statePlugin() {
  return {
    hooks: {
      drawClear: [(u) => {
        if (!stateSegs.length) return;
        const { ctx } = u;
        const { left, top, width, height } = u.bbox;
        ctx.save();
        for (const s of stateSegs) {
          const c = STATE_COLORS[s.state];
          if (!c) continue;
          const x0 = Math.max(u.valToPos(s.t0, "x", true), left);
          const x1 = Math.min(u.valToPos(s.t1, "x", true), left + width);
          if (x1 <= x0) continue;
          ctx.fillStyle = c;
          ctx.fillRect(x0, top, x1 - x0, height);
        }
        ctx.restore();
      }],
    },
  };
}

function resetZoom() {
  if (!rec) return;
  syncing = true;
  for (const c of charts) c.setScale("x", { min: 0, max: rec.duration || 1 });
  syncing = false;
}

function addCustom() {
  const raw = $("custom-input").value.trim();
  if (!raw || !rec) return;
  const series = [];
  for (const part of raw.split(",")) {
    const bits = part.trim().split(/\s+/);
    if (!bits[0]) continue;
    const [tp, f] = bits.length >= 2 ? bits : [rec.topics[CONTROL] ? CONTROL : T, bits[0]];
    if (!fieldCol(tp, f)) {
      alert(`필드 없음: ${tp} ${f}`);
      return;
    }
    series.push({ t: tp, f });
  }
  if (!series.length) return;
  customPanels.push({ title: "Custom: " + series.map((s) => s.f).join(", "), series });
  saveLS("pl_analyzer.custom", customPanels);
  $("custom-input").value = "";
  renderPanels();
  $("control-panels").lastElementChild?.scrollIntoView({ behavior: "smooth", block: "center" });
}

// ---------------------------------------------------------------- 화면 영상
const videoData = () => rec?.video;
const hasVideo = () => !!(videoData() && videoData().t.length);
const timelineStart = () => videoData()?.t[0] ?? 0;
const videoOn = () => layout === "split" && hasVideo();
const timelineOn = () => layout === "split" && (hasVideo() || sceneReady);

async function updateScene(frame) {
  const record = rec;
  const status = $("scene-status");
  if (layout !== "split") return;
  if (!record) {
    status.textContent = "기록을 선택하세요.";
    return;
  }
  const hasLocal = Object.keys(record.topics).some((topic) =>
    /^\/fmu\/out\/vehicle_local_position(?:_v\d+)?$/.test(topic) ||
    topic === "/pl/target_pose_world" || topic === "/pl/sim/marker_pose");
  const hasPosition = hasLocal || !!record.policy_track
    || record.topics[CONTROL]?.fields.gate_position_m_0?.some(Number.isFinite);
  $("scene-pane").hidden = !hasPosition;
  if (!hasPosition) return;
  if (!scene) status.textContent = "3D 화면을 여는 중…";
  try {
    scenePromise ??= import("./scene.mjs").then(({ LandingScene }) =>
      new LandingScene($("scene-host")));
    scene = await scenePromise;
  } catch (error) {
    status.textContent = "3D 화면을 열 수 없습니다. 브라우저의 WebGL 지원을 확인하세요.";
    console.warn(error);
    return;
  }
  if (record !== rec || layout !== "split") return;
  if (sceneRecord !== record || frame) {
    const data = scene.load(record.topics, frame, record.policy_track);
    sceneRecord = record;
    const gate = data.frame === "gate";
    const hasDrone = gate ? data.hasPosition : data.drone.some((row) => row.length > 1);
    const hasEstimate = !gate && data.estimate.some((row) => row.length > 1);
    $("scene-frame-select").hidden = !(hasLocal && data.hasGate);
    $("scene-frame").value = data.frame;
    $("scene-frame").options[0].textContent = data.hasMap ? "레이싱 트랙" : "게이트 기준";
    $("scene-legend").hidden = gate;
    $("scene-gate-legend").hidden = !gate;
    $("scene-map-note").hidden = !data.hasMap;
    $("scene-gate-local-note").hidden = data.hasMap;
    $("scene-center").options[0].textContent = gate && data.hasMap ? "트랙 중심" : "원점";
    $("scene-center").options[1].disabled = !hasDrone;
    $("scene-truth").hidden = gate || !data.truth.some((row) => row.length > 1);
    sceneReady = hasDrone || hasEstimate || !$("scene-truth").hidden;
    const originNotes = {
      nearArm: "원점은 ARM 전환에 가장 가까운 유효 드론 위치입니다.",
      first: "ARM 전환이 기록되지 않아 첫 유효 드론 위치를 원점으로 표시합니다.",
      local: "드론 위치가 없어 PX4 로컬 원점을 사용합니다.",
    };
    status.textContent = gate ? (hasDrone ? "" : "이 기록에는 정책 위치 샘플이 없습니다.")
      : !sceneReady ? "이 기록에는 표시할 위치 데이터가 없습니다."
      : [originNotes[data.originSource], data.hasTruth && $("scene-truth").hidden
        ? "실제 마커를 표시하려면 PX4와 Gazebo의 공통 위치 샘플이 필요합니다."
        : ""].filter(Boolean).join(" ");
  }
  $("v-play").disabled = $("v-seek").disabled = !timelineOn();
  updateSceneTime();
}

function showAt(t) {
  displayTime = t;
  if (videoOn()) showFrameAt(t);
  updateSceneTime();
}

function updateSceneTime() {
  if (layout !== "split" || !scene || sceneRecord !== rec) return;
  const gate = scene.setTime(displayTime, sceneCenter);
  if (gate) {
    const { segment, row } = gate;
    const first = segment.rows[0][0];
    const position = row ? `게이트 기준 X ${row[1].toFixed(2)} · Y ${row[2].toFixed(2)} · Z ${row[3].toFixed(2)} m · ${row[0].toFixed(2)} s`
      : displayTime < first ? `첫 샘플 ${first.toFixed(2)} s` : "이 시각에 표시할 위치 샘플 없음";
    const status = $("scene-status");
    const label = `게이트 ${segment.gate + 1} · ${segment.rows.length}개 샘플 · ${position}`;
    if (status.textContent !== label) status.textContent = label;
  }
  if (!hasVideo()) $("v-info").textContent = `t = ${displayTime.toFixed(2)} s`;
}

function frameIndexAt(t) {          // t 이하인 마지막 프레임
  const ts = videoData().t;
  let lo = 0, hi = ts.length - 1, ans = -1;
  while (lo <= hi) {
    const m = (lo + hi) >> 1;
    if (ts[m] <= t) { ans = m; lo = m + 1; } else hi = m - 1;
  }
  return ans;
}

/* 프레임을 한 장씩 받아 바꾼다. 받는 중에 다른 요청이 오면 마지막 것만 남긴다(밀림 방지). */
function showFrameAt(t) {
  if (!hasVideo()) return;
  V.want = frameIndexAt(t);
  updateVideoInfo(t);
  if (V.want < 0) {
    V.request = null;
    V.loading = false;
    V.shown = -1;
    clearFrame();
    $("v-empty").textContent = "Waiting for first HUD frame";
    return;
  }
  $("v-empty").textContent = "";
  pumpFrame();
}
function clearFrame() {
  const frame = $("v-frame");
  frame.getContext("2d").clearRect(0, 0, frame.width, frame.height);
}

async function pumpFrame() {
  if (V.loading || V.want === V.shown || V.want < 0) return;
  const i = V.want, id = currentId;
  const token = V.request = Symbol();
  V.loading = true;
  const img = new Image();
  img.src = `/api/frame?id=${encodeURIComponent(id)}&i=${i}`;
  try {
    await img.decode();
    if (token !== V.request || id !== currentId) return;
    const frame = $("v-frame");
    if (frame.width !== img.naturalWidth || frame.height !== img.naturalHeight) {
      frame.width = img.naturalWidth;
      frame.height = img.naturalHeight;
    }
    frame.getContext("2d").drawImage(img, 0, 0);
  } catch {
    // Keep the previous frame if the next one cannot be decoded.
  }
  if (token !== V.request || id !== currentId) return;
  V.loading = false;
  V.shown = i;
  pumpFrame();
}
function updateVideoInfo(t) {
  if (!hasVideo()) return;
  const st = stateAt(t);
  $("v-info").textContent =
    `t = ${t.toFixed(2)} s · frame ${V.want < 0 ? "—" : V.want + 1}/${videoData().t.length}${st ? " · " + stateLabel(st) : ""}`;
}

/* 재생 위치를 모든 그래프의 커서로 표시한다.
 * uPlot의 cursor sync는 포인터 이벤트는 전파하지만, setCursor()로 넣은 재생 위치는
 * 다른 차트로 전파하지 않는다. 따라서 각 차트의 동일한 시간 좌표에 직접 둔다. */
function cursorToTime(t) {
  const first = charts[0];
  if (!first) return;
  const { min, max } = first.scales.x;
  if (t < min || t > max) return;
  for (const u of charts) {
    u.setCursor({
      left: u.valToPos(t, "x"),
      top: u.bbox.height / devicePixelRatio / 2,
    });
  }
}

function seekTimeline(t) {
  if (!timelineOn()) return;
  V.t = Math.min(Math.max(t, 0), rec.duration);
  $("v-seek").value = V.t;
  showAt(V.t);
  cursorToTime(V.t);
}
function setPlaying(on) {
  cancelAnimationFrame(V.raf);
  V.playing = on && timelineOn();
  $("v-play").textContent = V.playing ? "❚❚" : "▶";
  if (V.playing) {
    if (V.t >= rec.duration - 1e-3) V.t = timelineStart();
    V.lastTs = performance.now();
    V.raf = requestAnimationFrame(tick);
  }
}
function tick(now) {
  if (!V.playing || !timelineOn() || vmode !== "play") { setPlaying(false); return; }
  V.t += (now - V.lastTs) / 1000 * V.speed;
  V.lastTs = now;
  if (V.t >= rec.duration) { V.t = rec.duration; setPlaying(false); }
  $("v-seek").value = V.t;
  showAt(V.t);
  if (now - V.lastCursor > 50) { cursorToTime(V.t); V.lastCursor = now; }   // 그래프 커서는 20Hz
  if (V.playing) V.raf = requestAnimationFrame(tick);
}

function resetTimeline() {
  setPlaying(false);
  const start = timelineStart();
  displayTime = start;
  sceneReady = false;
  $("scene-truth").hidden = true;
  V.t = start; V.shown = -1; V.want = -1;
  V.loading = false; V.request = null;
  clearFrame();
  $("v-info").textContent = "";
  const ok = hasVideo();
  $("v-export").disabled = !ok;
  $("v-export-id").value = ok ? currentId : "";
  $("v-seek").max = rec ? (rec.duration || 1) : 1;
  $("v-seek").value = start;
  $("v-empty").textContent = !rec ? "기록을 선택하세요"
    : ok ? "" : "이 기록에는 HUD 영상 프레임이 없습니다";
  $("v-play").disabled = $("v-seek").disabled = !videoOn();
  if (ok && layout === "split") showFrameAt(start);
}

function applyLayout() {
  const split = layout === "split";
  document.body.classList.toggle("split", split);
  document.body.classList.toggle("follow", vmode === "follow");
  $("video-pane").hidden = !split;
  $("v-play").disabled = $("v-seek").disabled = !timelineOn();
  document.querySelectorAll("#layout button").forEach((b) => b.classList.toggle("on", b.dataset.l === layout));
  document.querySelectorAll("#vmode button").forEach((b) => b.classList.toggle("on", b.dataset.m === vmode));
  if (!timelineOn() || vmode !== "play") setPlaying(false);
  if (vmode === "play") displayTime = V.t;
  if (split) {
    showAt(displayTime);
    updateScene();
  }
}

function applySidebar() {
  document.body.classList.toggle("sidebar-collapsed", sidebarCollapsed);
  $("btn-sidebar").setAttribute("aria-expanded", String(!sidebarCollapsed));
}

// ---------------------------------------------------------------- 시작
function bind() {
  $("btn-latest").onclick = async () => {
    const button = $("btn-latest");
    button.disabled = true;
    try {
      await loadRecords(true);
    } catch (error) {
      $("rec-meta").textContent = error.message;
    } finally {
      button.disabled = false;
    }
  };
  $("btn-sidebar").onclick = () => {
    sidebarCollapsed = !sidebarCollapsed;
    saveLS("pl_analyzer.sidebar_collapsed", sidebarCollapsed);
    applySidebar();
  };
  document.querySelectorAll("#layout button").forEach((b) => b.onclick = () => {
    layout = b.dataset.l; saveLS("pl_analyzer.layout", layout); applyLayout();
  });
  document.querySelectorAll("#vmode button").forEach((b) => b.onclick = () => {
    vmode = b.dataset.m; saveLS("pl_analyzer.vmode", vmode); applyLayout();
  });
  $("scene-center").value = sceneCenter;
  $("scene-frame").onchange = (event) => updateScene(event.target.value);
  $("scene-center").onchange = () => {
    sceneCenter = $("scene-center").value;
    saveLS("pl_analyzer.scene_center", sceneCenter);
    updateSceneTime();
  };
  $("v-play").onclick = () => setPlaying(!V.playing);
  $("v-seek").oninput = () => { setPlaying(false); seekTimeline(parseFloat($("v-seek").value)); };
  $("v-speed").onchange = () => { V.speed = parseFloat($("v-speed").value); };
  document.addEventListener("keydown", (e) => {   // Space = 재생/일시정지 (입력창 밖에서만)
    if (e.code !== "Space" || !timelineOn() || vmode !== "play") return;
    if (/^(INPUT|SELECT|TEXTAREA|BUTTON)$/.test(document.activeElement?.tagName)) return;
    e.preventDefault();
    setPlaying(!V.playing);
  });
  applyLayout();
  resetTimeline();
  applySidebar();
  $("btn-custom").onclick = addCustom;
  $("custom-input").onkeydown = (e) => { if (e.key === "Enter") addCustom(); };
  window.addEventListener("hashchange", () => {
    const id = decodeURIComponent(location.hash.slice(1));
    if (id && id !== currentId && records.some((r) => r.id === id)) openRecord(id);
  });
  let raf = 0;
  new ResizeObserver(() => {
    cancelAnimationFrame(raf);
    raf = requestAnimationFrame(() => {
      const w = chartWidth();
      for (const c of charts) if (c.width !== w) c.setSize({ width: w, height: CHART_H });
    });
  }).observe($("graphs"));
}

(async function init() {
  bind();
  try {
    await loadRecords();
  } catch (error) {
    $("rec-meta").textContent = error.message;
  }
})();
