#!/usr/bin/env python3
"""Local HTML/CSS/JS web dashboard for synchronized 4-up drone video playback and mission analytics report.

Serves recorded runs produced by record_flight_visualization.py with:
  - Up to 4 synchronized videos on one screen (1-up, 2-up, 3-up, 2x2 4-up)
  - Clear per-slot selector & badge showing which camera/room/drone video is displayed
  - Quick view presets (Smart Director, 3x FPV + Overview, 3x Room Follow, Large Room & Corridors)
  - HTTP 206 byte-range streaming for smooth timeline scrubbing & click-to-seek from report events
  - Full mission report (flight time, tasks, doors, 1/2/3-drone room/corridor co-occupancy,
    inter-drone & obstacle near-hits, per-drone telemetry, and SVG floorplan map)

Usage:
    python3 visualize_flight_dashboard.py
    python3 visualize_flight_dashboard.py --run viz_runs/flight_viz_20261129_143000 --port 8088
"""
import argparse
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import mimetypes
import os
from pathlib import Path
import re
from urllib.parse import unquote, urlparse
import webbrowser

ROOT = Path(__file__).resolve().parent
DEFAULT_RUNS_DIR = ROOT / "viz_runs"

HTML_PAGE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>Collaborative UAV Flight Visualizer &amp; Mission Report</title>
<style>
  :root {
    --bg: #0b1120;
    --panel: #111827;
    --panel-2: #162033;
    --border: #24324a;
    --text: #e2e8f0;
    --muted: #94a3b8;
    --accent: #38bdf8;
    --d1: #38bdf8;
    --d2: #fbbf24;
    --d3: #e879f9;
    --ok: #34d399;
    --warn: #f59e0b;
    --bad: #f87171;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0;
    background: var(--bg);
    color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Inter, sans-serif;
    line-height: 1.45;
  }
  a { color: var(--accent); text-decoration: none; }
  a:hover { text-decoration: underline; }

  /* Top Bar */
  header {
    position: sticky;
    top: 0;
    z-index: 30;
    background: rgba(11, 17, 32, 0.94);
    backdrop-filter: blur(8px);
    border-bottom: 1px solid var(--border);
    padding: 12px 20px;
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    justify-content: space-between;
    gap: 12px;
  }
  .brand {
    display: flex;
    align-items: center;
    gap: 12px;
  }
  .brand h1 {
    margin: 0;
    font-size: 1.08rem;
    font-weight: 700;
    letter-spacing: 0.01em;
  }
  .pill {
    display: inline-flex;
    align-items: center;
    gap: 6px;
    padding: 3px 10px;
    border-radius: 999px;
    font-size: 0.75rem;
    font-weight: 600;
    border: 1px solid var(--border);
    background: var(--panel-2);
    color: var(--muted);
  }
  .pill.ok { color: var(--ok); border-color: rgba(52, 211, 153, 0.35); background: rgba(52, 211, 153, 0.1); }
  .pill.warn { color: var(--warn); border-color: rgba(245, 158, 11, 0.35); background: rgba(245, 158, 11, 0.1); }
  .pill.bad { color: var(--bad); border-color: rgba(248, 113, 113, 0.35); background: rgba(248, 113, 113, 0.1); }

  .top-actions {
    display: flex;
    align-items: center;
    gap: 10px;
    flex-wrap: wrap;
  }
  select, button {
    background: var(--panel-2);
    color: var(--text);
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 6px 10px;
    font-size: 0.84rem;
    cursor: pointer;
  }
  select:hover, button:hover { border-color: #3b5277; }
  button.active {
    background: rgba(56, 189, 248, 0.18);
    border-color: var(--accent);
    color: #fff;
  }
  button.primary {
    background: #0284c7;
    border-color: #38bdf8;
    color: #fff;
    font-weight: 600;
  }
  button.primary:hover { background: #0369a1; }

  main {
    max-width: 1580px;
    margin: 0 auto;
    padding: 18px 20px 60px;
  }

  /* Video Wall Controls */
  .controls-bar {
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 12px;
    padding: 12px 14px;
    display: flex;
    flex-direction: column;
    gap: 10px;
    margin-bottom: 14px;
  }
  .controls-row {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    justify-content: space-between;
    gap: 10px;
  }
  .btn-group {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    gap: 6px;
  }
  .ctrl-label {
    font-size: 0.78rem;
    text-transform: uppercase;
    letter-spacing: 0.06em;
    color: var(--muted);
    margin-right: 4px;
    font-weight: 600;
  }
  .scrubber-row {
    display: flex;
    align-items: center;
    gap: 10px;
  }
  #masterScrubber {
    flex: 1;
    accent-color: var(--accent);
    cursor: pointer;
  }
  .time-readout {
    font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
    font-size: 0.85rem;
    color: var(--accent);
    min-width: 130px;
    text-align: right;
  }

  /* Video Grid (1 to 4 screens) */
  .video-grid {
    display: grid;
    gap: 14px;
    margin-bottom: 26px;
  }
  .video-grid.cols-1 { grid-template-columns: 1fr; }
  .video-grid.cols-2 { grid-template-columns: repeat(2, minmax(0, 1fr)); }
  .video-grid.cols-3 { grid-template-columns: repeat(3, minmax(0, 1fr)); }
  .video-grid.cols-4 { grid-template-columns: repeat(2, minmax(0, 1fr)); }
  @media (max-width: 980px) {
    .video-grid.cols-2, .video-grid.cols-3, .video-grid.cols-4 {
      grid-template-columns: 1fr;
    }
  }

  .video-card {
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 12px;
    overflow: hidden;
    display: flex;
    flex-direction: column;
  }
  .video-header {
    padding: 8px 12px;
    background: var(--panel-2);
    border-bottom: 1px solid var(--border);
    display: flex;
    align-items: center;
    gap: 8px;
    flex-wrap: wrap;
  }
  .slot-badge {
    font-size: 0.72rem;
    font-weight: 700;
    padding: 2px 8px;
    border-radius: 6px;
    color: #0b1120;
    white-space: nowrap;
  }
  .slot-0 { background: var(--d1); }
  .slot-1 { background: var(--d2); }
  .slot-2 { background: var(--d3); }
  .slot-3 { background: var(--ok); }

  .video-select {
    flex: 1;
    min-width: 200px;
    font-weight: 600;
    background: #0f172a;
  }
  .video-wrap {
    position: relative;
    background: #050811;
    aspect-ratio: 16 / 9;
    display: flex;
    align-items: center;
    justify-content: center;
  }
  .video-grid.cols-1 .video-wrap { max-height: 70vh; }
  .video-wrap video {
    width: 100%;
    height: 100%;
    object-fit: contain;
    background: #000;
  }
  .video-meta {
    padding: 7px 12px;
    font-size: 0.79rem;
    color: var(--muted);
    display: flex;
    justify-content: space-between;
    align-items: center;
    gap: 8px;
    border-top: 1px solid #1b273b;
  }
  .video-meta strong { color: var(--text); font-weight: 600; }

  /* Section Headings & Cards */
  .section-title {
    margin: 26px 0 12px;
    font-size: 1.05rem;
    font-weight: 700;
    display: flex;
    align-items: center;
    gap: 8px;
    border-bottom: 1px solid var(--border);
    padding-bottom: 6px;
  }
  .kpi-grid {
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(225px, 1fr));
    gap: 12px;
    margin-bottom: 18px;
  }
  .kpi-card {
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 12px;
    padding: 13px 15px;
  }
  .kpi-label {
    font-size: 0.74rem;
    text-transform: uppercase;
    letter-spacing: 0.05em;
    color: var(--muted);
    font-weight: 600;
  }
  .kpi-value {
    font-size: 1.48rem;
    font-weight: 700;
    margin: 4px 0 2px;
    color: #f8fafc;
  }
  .kpi-sub {
    font-size: 0.8rem;
    color: var(--muted);
  }

  .two-col {
    display: grid;
    grid-template-columns: 1.2fr 1fr;
    gap: 14px;
    margin-bottom: 16px;
  }
  @media (max-width: 1024px) {
    .two-col { grid-template-columns: 1fr; }
  }
  .card {
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 12px;
    padding: 14px 16px;
    margin-bottom: 14px;
  }
  .card h3 {
    margin: 0 0 10px;
    font-size: 0.94rem;
    color: #f1f5f9;
  }

  /* Co-occupancy horizontal bars */
  .bar-row {
    margin-bottom: 10px;
  }
  .bar-label {
    display: flex;
    justify-content: space-between;
    font-size: 0.82rem;
    margin-bottom: 4px;
  }
  .bar-track {
    height: 9px;
    background: #1e293b;
    border-radius: 999px;
    overflow: hidden;
  }
  .bar-fill {
    height: 100%;
    border-radius: 999px;
  }

  /* Tables */
  .table-wrap { overflow-x: auto; }
  table {
    width: 100%;
    border-collapse: collapse;
    font-size: 0.83rem;
  }
  th, td {
    text-align: left;
    padding: 8px 10px;
    border-bottom: 1px solid #1d293e;
    white-space: nowrap;
  }
  th {
    color: var(--muted);
    font-size: 0.74rem;
    text-transform: uppercase;
    letter-spacing: 0.04em;
    background: #0f172a;
  }
  tr:hover td { background: rgba(56, 189, 248, 0.04); }
  .mono { font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; }
  .seek-btn {
    padding: 3px 8px;
    font-size: 0.75rem;
    border-radius: 6px;
    background: rgba(56, 189, 248, 0.14);
    border-color: rgba(56, 189, 248, 0.4);
    color: var(--accent);
  }
  .seek-btn:hover { background: rgba(56, 189, 248, 0.28); color: #fff; }

  .legend {
    display: flex;
    flex-wrap: wrap;
    gap: 12px;
    font-size: 0.78rem;
    color: var(--muted);
    margin-top: 8px;
  }
  .dot {
    display: inline-block;
    width: 10px;
    height: 10px;
    border-radius: 50%;
    margin-right: 5px;
    vertical-align: middle;
  }
  .empty-state {
    background: var(--panel);
    border: 1px dashed var(--border);
    border-radius: 12px;
    padding: 34px 24px;
    text-align: center;
    color: var(--muted);
    margin-top: 24px;
  }
  .empty-state code {
    display: inline-block;
    margin-top: 10px;
    padding: 8px 14px;
    background: #050811;
    border: 1px solid var(--border);
    border-radius: 8px;
    color: var(--accent);
    font-size: 0.88rem;
  }
</style>
</head>
<body>
<header>
  <div class="brand">
    <h1>Collaborative UAV Flight Visualizer</h1>
    <span id="statusPill" class="pill">Loading...</span>
  </div>
  <div class="top-actions">
    <label for="runSelect" class="ctrl-label">Run:</label>
    <select id="runSelect"></select>
    <a id="downloadMdLink" href="#" download style="display:none; font-size:0.84rem; padding:6px 10px; border:1px solid var(--border); border-radius:8px; background:var(--panel-2);">Download report.md</a>
  </div>
</header>

<main id="appMain">
  <div id="emptyState" class="empty-state" style="display:none;">
    <h2 style="margin-top:0; color:#f1f5f9;">No Visualization Runs Found Yet</h2>
    <p>Record a 3-drone Speed Test 2 flight visualization first (inside WSL Ubuntu with ROS 2 sourced):</p>
    <code>python3 record_flight_visualization.py --serve</code>
  </div>

  <div id="dashboardContent" style="display:none;">
    <!-- Video Wall Controls -->
    <section class="controls-bar" id="videoWallAnchor">
      <div class="controls-row">
        <div class="btn-group">
          <span class="ctrl-label">Screens:</span>
          <button data-layout="1">1 Video</button>
          <button data-layout="2">2 Videos</button>
          <button data-layout="3">3 Videos</button>
          <button data-layout="4" class="active">4 Videos (2&times;2)</button>
        </div>
        <div class="btn-group">
          <span class="ctrl-label">Presets:</span>
          <button data-preset="smart_overview">Smart Director + Overview + R2</button>
          <button data-preset="fpv_quad">Overview + 3&times; Drone FPV</button>
          <button data-preset="follow_quad">Overview + 3&times; Room Follow</button>
          <button data-preset="large_corridors">Large Room R2 (2 Angles) + Corridors</button>
          <button data-preset="overhead_rooms">4&times; Room Overhead Views</button>
        </div>
      </div>
      <div class="scrubber-row">
        <button id="btnPlayPause" class="primary">Play All</button>
        <button id="btnSync">Re-Sync</button>
        <input id="masterScrubber" type="range" min="0" max="100" step="0.1" value="0" />
        <span id="timeReadout" class="time-readout">00:00.0 / 00:00.0</span>
        <select id="speedSelect" title="Playback speed">
          <option value="0.5">0.5&times;</option>
          <option value="1" selected>1.0&times;</option>
          <option value="1.5">1.5&times;</option>
          <option value="2">2.0&times;</option>
        </select>
      </div>
    </section>

    <!-- Up to 4 Videos Grid -->
    <section id="videoGrid" class="video-grid cols-4"></section>

    <!-- Mission Analytics Report -->
    <h2 class="section-title">Mission Analytics Report</h2>
    <section id="kpiGrid" class="kpi-grid"></section>

    <section class="two-col">
      <div class="card">
        <h3>3-Drone Floorplan Trajectories &amp; Near-Hit Map</h3>
        <div id="svgMapContainer"></div>
        <div class="legend">
          <span><span class="dot" style="background:var(--d1);"></span>Drone 1</span>
          <span><span class="dot" style="background:var(--d2);"></span>Drone 2</span>
          <span><span class="dot" style="background:var(--d3);"></span>Drone 3</span>
          <span><span class="dot" style="background:#f59e0b;"></span>Ceiling Lamp</span>
          <span><span class="dot" style="background:transparent; border:2px dashed #ef4444;"></span>Inter-Drone Near-Hit (&lt;1.25m)</span>
        </div>
      </div>

      <div class="card">
        <h3>Multi-Drone Co-Occupancy &amp; Closest Separation</h3>
        <div id="coOccupancyBars"></div>
        <h3 style="margin-top:16px;">Minimum Pairwise Separation (3D / XY)</h3>
        <div id="pairSepContainer" class="table-wrap"></div>
        <h3 style="margin-top:16px;">Controller Parameters (Speed Test 2 Winner)</h3>
        <div id="paramsBox" class="mono" style="font-size:0.8rem; color:var(--muted); background:#0b1120; padding:10px; border-radius:8px; border:1px solid #1e293b;"></div>
      </div>
    </section>

    <section class="card">
      <h3>Per-Drone Telemetry &amp; Task Summary</h3>
      <div id="droneTableWrap" class="table-wrap"></div>
    </section>

    <section class="two-col">
      <div class="card">
        <h3>Inter-Drone Near-Hits (Almost Hit Drones, Zero Collision)</h3>
        <div id="nearDroneWrap" class="table-wrap"></div>
      </div>
      <div class="card">
        <h3>Obstacle Near-Hits (&lt; 0.45 m Surface Distance, No Crash)</h3>
        <div id="nearObsWrap" class="table-wrap"></div>
      </div>
    </section>

    <section class="two-col">
      <div class="card">
        <h3>Room &amp; Corridor Co-Occupancy Breakdown (1 / 2 / 3 Drones)</h3>
        <div id="roomTableWrap" class="table-wrap"></div>
      </div>
      <div class="card">
        <h3>Doorway Crossings &amp; Single-Drone Mutex Verification</h3>
        <div id="doorTableWrap" class="table-wrap"></div>
      </div>
    </section>

    <section class="card">
      <h3>Multi-Drone Shared Room &amp; Corridor Episodes (Click to Jump Video)</h3>
      <div id="episodesWrap" class="table-wrap"></div>
    </section>
  </div>
</main>

<script>
const CATEGORY_LABELS = {
  director: "Smart Director & Room-Follow",
  overhead: "Full Map Bird's-Eye Overhead",
  fpv: "Onboard Drone FPV Cameras",
  large_corridor: "Large Room R2 & Shared Corridors",
  room_perspective: "Individual Room Perspective",
  room_overhead: "Individual Room Overhead (Upward)",
};
const CATEGORY_ORDER = ["director", "overhead", "fpv", "large_corridor", "room_perspective", "room_overhead"];

let state = {
  runs: [],
  currentRun: null,
  manifest: null,
  report: null,
  layoutCount: 4,
  slotVideoIds: [null, null, null, null],
  isPlaying: false,
  isScrubbing: false,
};

function esc(s) {
  return String(s ?? "").replace(/[&<>"']/g, c => ({ "&":"&amp;", "<":"&lt;", ">":"&gt;", '"':"&quot;", "'":"&#39;" }[c]));
}

function fmtTime(sec) {
  if (!isFinite(sec) || sec < 0) sec = 0;
  const m = Math.floor(sec / 60);
  const s = sec - m * 60;
  return `${String(m).padStart(2, "0")}:${s < 10 ? "0" : ""}${s.toFixed(1)}`;
}

function getVisibleVideos() {
  return Array.from(document.querySelectorAll("#videoGrid video"));
}

function pickVideoById(id) {
  const vids = state.manifest?.videos || [];
  return vids.find(v => v.id === id) || null;
}

function defaultIdsForPreset(preset) {
  const vids = state.manifest?.videos || [];
  const has = id => vids.some(v => v.id === id);
  const pick = list => list.filter(has);
  let chosen = [];
  if (preset === "fpv_quad") {
    chosen = pick(["overview_topdown_annotated", "drone1_fpv", "drone2_fpv", "drone3_fpv"]);
  } else if (preset === "follow_quad") {
    chosen = pick(["overview_topdown_annotated", "follow_drone1", "follow_drone2", "follow_drone3"]);
  } else if (preset === "large_corridors") {
    chosen = pick(["room_R2_angle1", "room_R2_angle2", "room_R3_corridor", "room_R8_corridor"]);
  } else if (preset === "overhead_rooms") {
    chosen = pick(["room_R2_overhead", "room_R3_overhead", "room_R7_overhead", "room_R8_overhead"]);
  } else {
    // smart_overview
    chosen = pick(["director_shared_focus", "overview_topdown_annotated", "room_R2_angle1", "room_R2_angle2"]);
  }
  for (const v of vids) {
    if (chosen.length >= 4) break;
    if (!chosen.includes(v.id)) chosen.push(v.id);
  }
  while (chosen.length < 4) chosen.push(vids[0]?.id || null);
  return chosen.slice(0, 4);
}

function buildOptionsHtml(selectedId) {
  const vids = state.manifest?.videos || [];
  const byCat = {};
  for (const v of vids) {
    const c = v.category || "other";
    (byCat[c] = byCat[c] || []).push(v);
  }
  let html = "";
  for (const cat of CATEGORY_ORDER) {
    const items = byCat[cat];
    if (!items || !items.length) continue;
    html += `<optgroup label="${esc(CATEGORY_LABELS[cat] || cat)}">`;
    for (const v of items) {
      html += `<option value="${esc(v.id)}" ${v.id === selectedId ? "selected" : ""}>${esc(v.title)}</option>`;
    }
    html += `</optgroup>`;
  }
  for (const [cat, items] of Object.entries(byCat)) {
    if (CATEGORY_ORDER.includes(cat)) continue;
    html += `<optgroup label="${esc(cat)}">`;
    for (const v of items) {
      html += `<option value="${esc(v.id)}" ${v.id === selectedId ? "selected" : ""}>${esc(v.title)}</option>`;
    }
    html += `</optgroup>`;
  }
  return html;
}

function renderVideoGrid() {
  const grid = document.getElementById("videoGrid");
  const prevTime = getVisibleVideos()[0]?.currentTime || 0;
  const wasPlaying = state.isPlaying;
  const rate = parseFloat(document.getElementById("speedSelect").value) || 1.0;

  grid.className = `video-grid cols-${state.layoutCount}`;
  let html = "";
  for (let i = 0; i < state.layoutCount; i++) {
    const vid = pickVideoById(state.slotVideoIds[i]) || (state.manifest?.videos || [])[i] || null;
    state.slotVideoIds[i] = vid ? vid.id : null;
    const src = vid ? `/media/${encodeURIComponent(state.currentRun)}/${vid.file}` : "";
    const catLabel = vid ? (CATEGORY_LABELS[vid.category] || vid.category) : "";
    html += `
      <div class="video-card">
        <div class="video-header">
          <span class="slot-badge slot-${i}">SCREEN ${i + 1}</span>
          <select class="video-select" data-slot="${i}">${buildOptionsHtml(vid?.id)}</select>
        </div>
        <div class="video-wrap">
          ${vid ? `<video data-slot="${i}" src="${src}" controls playsinline preload="metadata"></video>` : `<span style="color:var(--muted)">No video available</span>`}
        </div>
        <div class="video-meta">
          <span><strong>${esc(vid ? vid.title : "—")}</strong></span>
          <span>${esc(catLabel)}</span>
        </div>
      </div>`;
  }
  grid.innerHTML = html;

  grid.querySelectorAll("select.video-select").forEach(sel => {
    sel.addEventListener("change", e => {
      const slot = Number(e.target.dataset.slot);
      const tNow = getVisibleVideos()[0]?.currentTime || 0;
      state.slotVideoIds[slot] = e.target.value;
      renderVideoGrid();
      seekAll(tNow);
    });
  });

  const vids = getVisibleVideos();
  vids.forEach((v, idx) => {
    v.playbackRate = rate;
    v.addEventListener("loadedmetadata", () => {
      if (idx === 0) updateDurationRange();
      if (prevTime > 0 && isFinite(v.duration)) {
        v.currentTime = Math.min(prevTime, Math.max(0, v.duration - 0.05));
      }
      if (wasPlaying) v.play().catch(() => {});
    });
    if (idx === 0) {
      v.addEventListener("timeupdate", () => {
        if (!state.isScrubbing) {
          const sc = document.getElementById("masterScrubber");
          if (isFinite(v.duration) && v.duration > 0) {
            sc.max = v.duration.toFixed(2);
            sc.value = v.currentTime.toFixed(2);
          }
          document.getElementById("timeReadout").textContent = `${fmtTime(v.currentTime)} / ${fmtTime(v.duration || 0)}`;
        }
      });
      v.addEventListener("play", () => { state.isPlaying = true; updatePlayBtn(); });
      v.addEventListener("pause", () => { state.isPlaying = false; updatePlayBtn(); });
    }
  });
}

function updateDurationRange() {
  const v0 = getVisibleVideos()[0];
  if (v0 && isFinite(v0.duration) && v0.duration > 0) {
    document.getElementById("masterScrubber").max = v0.duration.toFixed(2);
    document.getElementById("timeReadout").textContent = `${fmtTime(v0.currentTime)} / ${fmtTime(v0.duration)}`;
  }
}

function updatePlayBtn() {
  document.getElementById("btnPlayPause").textContent = state.isPlaying ? "Pause All" : "Play All";
}

function togglePlayAll() {
  const vids = getVisibleVideos();
  if (!vids.length) return;
  if (state.isPlaying) {
    vids.forEach(v => v.pause());
    state.isPlaying = false;
  } else {
    const t0 = vids[0].currentTime || 0;
    vids.forEach(v => {
      if (Math.abs((v.currentTime || 0) - t0) > 0.25 && isFinite(v.duration)) {
        v.currentTime = Math.min(t0, Math.max(0, v.duration - 0.05));
      }
      v.play().catch(() => {});
    });
    state.isPlaying = true;
  }
  updatePlayBtn();
}

function seekAll(tSec, scrollToWall = false) {
  const vids = getVisibleVideos();
  const target = Math.max(0, Number(tSec) || 0);
  vids.forEach(v => {
    if (isFinite(v.duration) && v.duration > 0) {
      v.currentTime = Math.min(target, Math.max(0, v.duration - 0.05));
    } else {
      v.currentTime = target;
    }
  });
  document.getElementById("masterScrubber").value = target.toFixed(2);
  if (vids[0]) {
    document.getElementById("timeReadout").textContent = `${fmtTime(target)} / ${fmtTime(vids[0].duration || 0)}`;
  }
  if (scrollToWall) {
    document.getElementById("videoWallAnchor").scrollIntoView({ behavior: "smooth", block: "start" });
  }
}

function renderReport(r) {
  const ft = r.flight_time || {};
  const tk = r.tasks || {};
  const dr = r.doors || {};
  const mi = r.multi_drone_interactions || {};
  const nh = r.near_hits || {};
  const dur = mi.durations_s || {};
  const epc = mi.episode_counts || {};

  // Header status pill
  const pill = document.getElementById("statusPill");
  if (tk.all_drones_succeeded) {
    pill.className = "pill ok";
    pill.textContent = `PASS · 3 Drones Zero-Crash · Penalty ${tk.total_stage_penalty}`;
  } else {
    pill.className = "pill warn";
    pill.textContent = `PARTIAL · Penalty ${tk.total_stage_penalty}`;
  }

  // KPI Cards
  const kpis = [
    {
      label: "Flight Time (Sim / Wall)",
      value: `${ft.sim_duration_s ?? 0} s`,
      sub: `Wall: ${ft.wall_duration_s ?? 0}s (${ft.avg_rtf ?? 0}× RTF) · Fleet sum: ${ft.fleet_total_flight_time_s ?? 0}s`,
    },
    {
      label: "Tasks Carried",
      value: `${tk.total_waypoints_completed ?? 0} / ${tk.total_waypoints_planned ?? 0}`,
      sub: `${tk.inspection_goals_with_yaw ?? 0} yaw-scan goals · ${tk.rooms_covered ?? 0}/${tk.rooms_total ?? 11} rooms (${tk.area_covered_pct ?? 0}% area)`,
    },
    {
      label: "Door Crossings & Mutex",
      value: `${dr.total_crossings ?? 0} crossings`,
      sub: `${dr.unique_doors_used ?? 0} doors · ${dr.total_mutex_waits ?? 0} waits (${dr.total_wait_time_s ?? 0}s) · ≤1/door: ${dr.single_drone_door_rule_passed ? "PASS" : "FAIL"}`,
    },
    {
      label: "3 Drones Same Room / Corridor",
      value: `${((dur["3_same_room"] || 0) + (dur["3_same_corridor"] || 0)).toFixed(1)} s`,
      sub: `Room: ${dur["3_same_room"] || 0}s (${epc["3_drones_same_room"] || 0} ep) · Corridor: ${dur["3_same_corridor"] || 0}s (${epc["3_drones_same_corridor"] || 0} ep)`,
    },
    {
      label: "2 Drones Same Room / Corridor",
      value: `${((dur["2_same_room"] || 0) + (dur["2_same_corridor"] || 0)).toFixed(1)} s`,
      sub: `Room: ${dur["2_same_room"] || 0}s (${epc["2_drones_same_room"] || 0} ep) · Corridor: ${dur["2_same_corridor"] || 0}s (${epc["2_drones_same_corridor"] || 0} ep)`,
    },
    {
      label: "Inter-Drone Near-Hits",
      value: `${nh.inter_drone_close_count ?? 0} close / ${nh.inter_drone_critical_count ?? 0} crit`,
      sub: `Min 3D gap: ${nh.inter_drone_overall_min_m ?? "—"} m · Obstacle near-hits (<0.45m): ${nh.obstacle_near_hit_count ?? 0}`,
    },
  ];
  document.getElementById("kpiGrid").innerHTML = kpis.map(k => `
    <div class="kpi-card">
      <div class="kpi-label">${esc(k.label)}</div>
      <div class="kpi-value">${esc(k.value)}</div>
      <div class="kpi-sub">${esc(k.sub)}</div>
    </div>`).join("");

  // SVG Map
  document.getElementById("svgMapContainer").innerHTML = r.svg_map || "<p style='color:var(--muted)'>No floorplan map recorded.</p>";

  // Co-occupancy bars
  const totalT = Math.max(0.1,
    (dur["3_same_room"] || 0) + (dur["3_same_corridor"] || 0) +
    (dur["2_same_room"] || 0) + (dur["2_same_corridor"] || 0) +
    (dur["all_split_1_each"] || 0)
  );
  const bars = [
    { lbl: `3 Drones — Same Room (${epc["3_drones_same_room"] || 0} ep)`, val: dur["3_same_room"] || 0, col: "#e879f9" },
    { lbl: `3 Drones — Same Corridor (${epc["3_drones_same_corridor"] || 0} ep)`, val: dur["3_same_corridor"] || 0, col: "#f472b6" },
    { lbl: `2 Drones — Same Room (${epc["2_drones_same_room"] || 0} ep)`, val: dur["2_same_room"] || 0, col: "#fbbf24" },
    { lbl: `2 Drones — Same Corridor (${epc["2_drones_same_corridor"] || 0} ep)`, val: dur["2_same_corridor"] || 0, col: "#fb923c" },
    { lbl: "All 3 Split (1 Drone Per Room)", val: dur["all_split_1_each"] || 0, col: "#38bdf8" },
  ];
  document.getElementById("coOccupancyBars").innerHTML = bars.map(b => {
    const pct = Math.min(100, (100 * b.val / totalT)).toFixed(1);
    return `
      <div class="bar-row">
        <div class="bar-label"><span>${esc(b.lbl)}</span><span class="mono">${b.val.toFixed(1)}s (${pct}%)</span></div>
        <div class="bar-track"><div class="bar-fill" style="width:${pct}%; background:${b.col};"></div></div>
      </div>`;
  }).join("");

  // Pairwise separation
  const p3 = nh.inter_drone_min_3d_m || {};
  const pxy = nh.inter_drone_min_xy_m || {};
  document.getElementById("pairSepContainer").innerHTML = `
    <table>
      <thead><tr><th>Pair</th><th>Min 3D Distance</th><th>Min Horizontal (XY)</th><th>Est. Rotor Tip Gap</th></tr></thead>
      <tbody>
        ${["D1-D2", "D1-D3", "D2-D3"].map(p => {
          const v3 = p3[p];
          const vxy = pxy[p];
          const gap = v3 != null ? Math.max(0, v3 - 0.66).toFixed(3) + " m" : "—";
          return `<tr><td class="mono"><strong>${p}</strong></td><td class="mono">${v3 != null ? v3 + " m" : "—"}</td><td class="mono">${vxy != null ? vxy + " m" : "—"}</td><td class="mono">${gap}</td></tr>`;
        }).join("")}
      </tbody>
    </table>`;

  // Params box
  const prm = r.params || {};
  document.getElementById("paramsBox").textContent =
    Object.entries(prm).map(([k, v]) => `${k}=${v}`).join("  |  ") + `  |  seed=${r.world_seed ?? 602}`;

  // Per-Drone Table
  const drones = r.drones || [];
  document.getElementById("droneTableWrap").innerHTML = `
    <table>
      <thead>
        <tr>
          <th>Drone</th><th>Status</th><th>Waypoints</th><th>Yaw Scans</th><th>Time</th>
          <th>Distance</th><th>Avg / Peak Speed</th><th>Alt Range</th><th>Max Tilt</th>
          <th>Doors (Waits)</th><th>SLAM RMSE (Max)</th><th>Closest Obs</th><th>Rooms</th>
        </tr>
      </thead>
      <tbody>
        ${drones.map(d => `
          <tr>
            <td><span class="dot" style="background:var(--d${d.drone_id});"></span><strong>drone${d.drone_id}</strong></td>
            <td><span class="pill ${d.status === "success" ? "ok" : "bad"}">${esc(d.status)}</span></td>
            <td class="mono">${d.wps_completed}/${d.wps_total}</td>
            <td class="mono">${d.yaw_goals_completed ?? 0}</td>
            <td class="mono">${d.elapsed_s}s</td>
            <td class="mono">${d.distance_m}m</td>
            <td class="mono">${d.avg_speed_mps} / ${d.peak_speed_mps} m/s</td>
            <td class="mono">${d.min_alt_m}–${d.max_alt_m}m</td>
            <td class="mono">${d.max_tilt_deg}&deg;</td>
            <td class="mono">${d.doors_crossed} (${d.door_waits}, ${d.door_wait_total_s}s)</td>
            <td class="mono">${d.slam_ate_rmse_m}m (${d.slam_max_err_m}m)</td>
            <td class="mono">${d.min_obstacle_dist_m != null ? d.min_obstacle_dist_m + "m" : "—"} <span style="color:var(--muted)">${esc(d.closest_obstacle || "")}</span></td>
            <td style="white-space:normal; min-width:170px; color:var(--muted);">${esc((d.rooms_visited || []).join(", "))}</td>
          </tr>`).join("")}
      </tbody>
    </table>`;

  // Inter-drone near-hits table
  const nd = nh.inter_drone_events || [];
  document.getElementById("nearDroneWrap").innerHTML = nd.length ? `
    <table>
      <thead><tr><th>Pair</th><th>Severity</th><th>Min 3D</th><th>Rotor Gap</th><th>Room</th><th>Sim Time</th><th></th></tr></thead>
      <tbody>
        ${nd.map(e => `
          <tr>
            <td class="mono"><strong>${esc(e.pair)}</strong></td>
            <td><span class="pill ${e.min_dist_3d_m < 0.85 ? "bad" : "warn"}">${esc(e.severity)}</span></td>
            <td class="mono">${e.min_dist_3d_m} m</td>
            <td class="mono">${e.rotor_gap_m} m</td>
            <td>${esc(e.room)}</td>
            <td class="mono">${e.t_min}s</td>
            <td><button class="seek-btn" onclick="seekAll(${Math.max(0, (e.t_min || 0) - 2)}, true)">Watch</button></td>
          </tr>`).join("")}
      </tbody>
    </table>` : `<p style="color:var(--ok); margin:4px 0;">Zero inter-drone approaches below 1.25 m recorded.</p>`;

  // Obstacle near-hits table
  const no = nh.obstacle_events || [];
  document.getElementById("nearObsWrap").innerHTML = no.length ? `
    <table>
      <thead><tr><th>Drone</th><th>Min Dist</th><th>Obstacle</th><th>Room</th><th>Sim Time</th><th></th></tr></thead>
      <tbody>
        ${no.map(e => `
          <tr>
            <td class="mono">${esc(e.drone)}</td>
            <td class="mono">${e.min_dist_m} m</td>
            <td class="mono">${esc(e.obstacle)}</td>
            <td>${esc(e.room)}</td>
            <td class="mono">${e.t_min}s</td>
            <td><button class="seek-btn" onclick="seekAll(${Math.max(0, (e.t_min || 0) - 2)}, true)">Watch</button></td>
          </tr>`).join("")}
      </tbody>
    </table>` : `<p style="color:var(--ok); margin:4px 0;">Zero obstacle approaches below 0.45 m recorded.</p>`;

  // Per-room table
  const rt = mi.per_room_table || [];
  document.getElementById("roomTableWrap").innerHTML = `
    <table>
      <thead><tr><th>Room</th><th>Type</th><th>Size</th><th>Visitors</th><th>1-Drone</th><th>2-Drone</th><th>3-Drone</th></tr></thead>
      <tbody>
        ${rt.map(rm => `
          <tr>
            <td class="mono"><strong>${esc(rm.room_id)}</strong></td>
            <td>${esc(rm.type)}</td>
            <td class="mono">${esc(rm.size_m)}m</td>
            <td class="mono">${esc((rm.visitors || []).join(", ") || "—")}</td>
            <td class="mono">${rm.solo_1d_s}s</td>
            <td class="mono" style="color:${rm.shared_2d_s > 0 ? "var(--warn)" : "var(--muted)"}">${rm.shared_2d_s}s</td>
            <td class="mono" style="color:${rm.shared_3d_s > 0 ? "var(--d3)" : "var(--muted)"}">${rm.shared_3d_s}s</td>
          </tr>`).join("")}
      </tbody>
    </table>`;

  // Door table
  const pd = dr.per_door || {};
  const dEntries = Object.entries(pd);
  document.getElementById("doorTableWrap").innerHTML = dEntries.length ? `
    <table>
      <thead><tr><th>Door</th><th>Crossings</th><th>Mutex Waits</th><th>Total / Max Wait</th><th>Max Simul.</th><th>Drones</th></tr></thead>
      <tbody>
        ${dEntries.map(([dname, st]) => `
          <tr>
            <td class="mono"><strong>${esc(dname)}</strong></td>
            <td class="mono">${st.crossings}</td>
            <td class="mono">${st.waits}</td>
            <td class="mono">${st.total_wait_s}s / ${st.max_wait_s}s</td>
            <td><span class="pill ${st.max_simultaneous <= 1 ? "ok" : "bad"}">${st.max_simultaneous}</span></td>
            <td class="mono">${esc((st.drones || []).join(", "))}</td>
          </tr>`).join("")}
      </tbody>
    </table>` : `<p style="color:var(--muted);">No doorway events logged.</p>`;

  // Multi-drone shared episodes
  const eps = mi.episodes || [];
  document.getElementById("episodesWrap").innerHTML = eps.length ? `
    <table>
      <thead><tr><th>Space</th><th>Type</th><th>Drones</th><th>Window (Sim)</th><th>Duration</th><th></th></tr></thead>
      <tbody>
        ${eps.map(e => `
          <tr>
            <td><strong>${esc(e.room)}</strong></td>
            <td>${e.is_corridor ? "Corridor" : "Room"}</td>
            <td><span class="pill ${e.count >= 3 ? "warn" : ""}">${e.count}d: ${esc((e.drones || []).join(" + "))}</span></td>
            <td class="mono">${e.t_start}s – ${e.t_end}s</td>
            <td class="mono">${e.duration_s}s</td>
            <td><button class="seek-btn" onclick="seekAll(${Math.max(0, e.t_start || 0)}, true)">Watch</button></td>
          </tr>`).join("")}
      </tbody>
    </table>` : `<p style="color:var(--muted);">No multi-drone co-occupancy episodes ≥ 0.5s recorded.</p>`;
}

async function loadRun(runId) {
  state.currentRun = runId;
  state.isPlaying = false;
  updatePlayBtn();
  const [mRes, rRes] = await Promise.all([
    fetch(`/api/run/${encodeURIComponent(runId)}/manifest.json`),
    fetch(`/api/run/${encodeURIComponent(runId)}/report.json`),
  ]);
  state.manifest = mRes.ok ? await mRes.json() : { videos: [] };
  state.report = rRes.ok ? await rRes.json() : {};

  const dl = document.getElementById("downloadMdLink");
  dl.href = `/api/run/${encodeURIComponent(runId)}/report.md`;
  dl.style.display = "inline-block";

  state.slotVideoIds = defaultIdsForPreset("smart_overview");
  renderVideoGrid();
  renderReport(state.report);
}

async function init() {
  const res = await fetch("/api/runs");
  const data = await res.json();
  state.runs = data.runs || [];

  const sel = document.getElementById("runSelect");
  if (!state.runs.length) {
    document.getElementById("emptyState").style.display = "block";
    document.getElementById("statusPill").textContent = "No runs yet";
    sel.innerHTML = "<option>No runs available</option>";
    return;
  }

  document.getElementById("dashboardContent").style.display = "block";
  sel.innerHTML = state.runs.map(r => `<option value="${esc(r.id)}">${esc(r.id)} (${r.video_count} videos)</option>`).join("");
  sel.addEventListener("change", () => loadRun(sel.value));

  // Layout buttons
  document.querySelectorAll("button[data-layout]").forEach(btn => {
    btn.addEventListener("click", () => {
      document.querySelectorAll("button[data-layout]").forEach(b => b.classList.remove("active"));
      btn.classList.add("active");
      state.layoutCount = Number(btn.dataset.layout);
      renderVideoGrid();
    });
  });

  // Preset buttons
  document.querySelectorAll("button[data-preset]").forEach(btn => {
    btn.addEventListener("click", () => {
      state.layoutCount = 4;
      document.querySelectorAll("button[data-layout]").forEach(b => b.classList.toggle("active", b.dataset.layout === "4"));
      state.slotVideoIds = defaultIdsForPreset(btn.dataset.preset);
      renderVideoGrid();
    });
  });

  // Master playback controls
  document.getElementById("btnPlayPause").addEventListener("click", togglePlayAll);
  document.getElementById("btnSync").addEventListener("click", () => {
    const v0 = getVisibleVideos()[0];
    if (v0) seekAll(v0.currentTime || 0);
  });
  document.getElementById("speedSelect").addEventListener("change", e => {
    const rate = parseFloat(e.target.value) || 1.0;
    getVisibleVideos().forEach(v => { v.playbackRate = rate; });
  });
  const sc = document.getElementById("masterScrubber");
  sc.addEventListener("input", () => { state.isScrubbing = true; seekAll(parseFloat(sc.value)); });
  sc.addEventListener("change", () => { state.isScrubbing = false; seekAll(parseFloat(sc.value)); });

  await loadRun(state.runs[0].id);
}

init();
</script>
</body>
</html>
"""


def discover_runs(runs_dir: Path, pinned_run: Path | None = None) -> dict[str, Path]:
    found: dict[str, Path] = {}
    if pinned_run is not None and pinned_run.is_dir():
        found[pinned_run.name] = pinned_run.resolve()
    if runs_dir.is_dir():
        dirs = sorted(
            [p for p in runs_dir.iterdir() if p.is_dir() and ((p / "manifest.json").is_file() or (p / "report.json").is_file())],
            key=lambda p: p.stat().st_mtime,
            reverse=True,
        )
        for p in dirs:
            found.setdefault(p.name, p.resolve())
    return found


def make_handler(runs_dir: Path, pinned_run: Path | None):
    range_re = re.compile(r"bytes=(\d*)-(\d*)")

    class VizDashboardHandler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            # Keep terminal output quiet unless debugging
            pass

        def _send_bytes(self, body: bytes, content_type: str, status=HTTPStatus.OK):
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _send_json(self, obj, status=HTTPStatus.OK):
            self._send_bytes(json.dumps(obj).encode("utf-8"), "application/json; charset=utf-8", status)

        def _serve_file_with_range(self, file_path: Path):
            if not file_path.is_file():
                self.send_error(HTTPStatus.NOT_FOUND, "File not found")
                return
            total = file_path.stat().st_size
            ctype, _ = mimetypes.guess_type(str(file_path))
            if file_path.suffix.lower() == ".mp4":
                ctype = "video/mp4"
            elif not ctype:
                ctype = "application/octet-stream"

            range_hdr = self.headers.get("Range")
            start, end = 0, total - 1
            status = HTTPStatus.OK
            if range_hdr:
                m = range_re.match(range_hdr.strip())
                if m:
                    s_str, e_str = m.group(1), m.group(2)
                    if s_str:
                        start = int(s_str)
                    if e_str:
                        end = min(total - 1, int(e_str))
                    elif not s_str:
                        # Suffix range not needed, serve whole
                        start, end = 0, total - 1
                    if start >= total or start > end:
                        self.send_response(HTTPStatus.REQUESTED_RANGE_NOT_SATISFIABLE)
                        self.send_header("Content-Range", f"bytes */{total}")
                        self.end_headers()
                        return
                    status = HTTPStatus.PARTIAL_CONTENT

            length = max(0, end - start + 1)
            self.send_response(status)
            self.send_header("Content-Type", ctype)
            self.send_header("Accept-Ranges", "bytes")
            self.send_header("Content-Length", str(length))
            if status == HTTPStatus.PARTIAL_CONTENT:
                self.send_header("Content-Range", f"bytes {start}-{end}/{total}")
            self.end_headers()

            try:
                with open(file_path, "rb") as f:
                    f.seek(start)
                    remaining = length
                    while remaining > 0:
                        chunk = f.read(min(256 * 1024, remaining))
                        if not chunk:
                            break
                        self.wfile.write(chunk)
                        remaining -= len(chunk)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_GET(self):
            parsed = urlparse(self.path)
            path = unquote(parsed.path)

            if path in ("/", "/index.html"):
                self._send_bytes(HTML_PAGE.encode("utf-8"), "text/html; charset=utf-8")
                return

            runs = discover_runs(runs_dir, pinned_run)

            if path == "/api/runs":
                items = []
                for rid, rpath in runs.items():
                    vcount = 0
                    mf = rpath / "manifest.json"
                    if mf.is_file():
                        try:
                            vcount = len(json.loads(mf.read_text(encoding="utf-8")).get("videos", []))
                        except Exception:
                            pass
                    items.append({"id": rid, "path": str(rpath), "video_count": vcount})
                self._send_json({"runs": items})
                return

            parts = [p for p in path.split("/") if p]

            # /api/run/<run_id>/<manifest.json|report.json|report.md>
            if len(parts) == 4 and parts[0] == "api" and parts[1] == "run":
                rid, fname = parts[2], parts[3]
                if rid not in runs or fname not in ("manifest.json", "report.json", "report.md"):
                    self.send_error(HTTPStatus.NOT_FOUND)
                    return
                target = runs[rid] / fname
                if not target.is_file():
                    self.send_error(HTTPStatus.NOT_FOUND)
                    return
                ctype = "text/markdown; charset=utf-8" if fname.endswith(".md") else "application/json; charset=utf-8"
                self._send_bytes(target.read_bytes(), ctype)
                return

            # /media/<run_id>/<relpath>
            if len(parts) >= 3 and parts[0] == "media":
                rid = parts[1]
                if rid not in runs:
                    self.send_error(HTTPStatus.NOT_FOUND)
                    return
                run_root = runs[rid]
                rel = Path(*parts[2:])
                target = (run_root / rel).resolve()
                if not str(target).startswith(str(run_root)):
                    self.send_error(HTTPStatus.FORBIDDEN)
                    return
                self._serve_file_with_range(target)
                return

            self.send_error(HTTPStatus.NOT_FOUND)

    return VizDashboardHandler


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--run", type=str, default=None, help="Specific viz_runs/<run> folder to open first")
    parser.add_argument("--runs-dir", type=str, default=str(DEFAULT_RUNS_DIR), help="Directory containing viz run folders")
    parser.add_argument("--host", type=str, default="127.0.0.1", help="Bind address (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8088, help="HTTP port (default: 8088)")
    parser.add_argument("--open", action="store_true", help="Automatically open default web browser")
    args = parser.parse_args()

    runs_dir = Path(args.runs_dir).expanduser().resolve()
    pinned_run = Path(args.run).expanduser().resolve() if args.run else None
    handler_cls = make_handler(runs_dir, pinned_run)
    server = ThreadingHTTPServer((args.host, args.port), handler_cls)
    url = f"http://{args.host}:{args.port}"
    runs = discover_runs(runs_dir, pinned_run)
    print("=" * 68, flush=True)
    print(f" Flight Visualization Dashboard running at: {url}", flush=True)
    print(f" Runs directory: {runs_dir} ({len(runs)} run(s) detected)", flush=True)
    print(" Press Ctrl+C to stop.", flush=True)
    print("=" * 68, flush=True)
    if args.open:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nDashboard stopped.", flush=True)
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
