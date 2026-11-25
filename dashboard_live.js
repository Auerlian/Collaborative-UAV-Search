/* Mission Control: the final mission, live against Gazebo or replayed from its recording.
 *
 * Reads what mission_live_feed.py writes for the running Combined Mission (GET /api/live, /api/live/world,
 * /api/live/octomap, /api/live/cam/<drone>) or a recorded run (?run=<mission run>, frames.jsonl, recorded
 * OctoMap snapshots and camera frames). Five views share one clock:
 *   Gazebo map (Alex's generated world, Gazebo truth)   LiDAR OctoMap (Ahmad's SLAM map)
 *   Search grid (Fan's viewpoints and coverage)         Risk zones (James's hazard levels and incidents)
 *   Drone cameras (Ma's chameleon YOLO boxes)
 * Route: #/live (the running mission) or #/live/<mission run> (its recording).
 */
(function (root) {
  'use strict';
  const {h} = root.MCView;
  const COLORS = ['#3d8bff', '#ffb020', '#2fbf5b', '#ff5d8f', '#9b5de5'];
  const HAZARD = {1: 'rgba(255, 209, 102, 0.30)', 2: 'rgba(255, 140, 60, 0.42)', 3: 'rgba(255, 70, 110, 0.55)'};
  const HAZARD_LINE = {1: '#ffd166', 2: '#ff8c3c', 3: '#ff466e'};
  const RISK_FILL = {1: '#d9b44a', 2: '#e8833a', 3: '#e8463f'};       // mapped risk zones: low, medium, high
  const SPEEDS = [1, 2, 4, 8, 16];
  const POLL_MS = 250;
  const TRAIL = 160;
  const VIEWS = [
    {id: 'map', icon: '⬡', title: 'Gazebo Map', who: 'Simulated environment and drone positions'},
    {id: 'octomap', icon: '≋', title: 'LiDAR Octomap', who: 'SLAM map (occupied cells)'},
    {id: 'cams', icon: '◉', title: 'Drone Cameras', who: 'Live views from each drone (YOLO)'},
    {id: 'grid', icon: '▦', title: 'Search Grid', who: 'Room coverage and search progress'},
    {id: 'risk', icon: '⚠', title: 'Risk Zones', who: 'Areas, hazards and restrictions'},
  ];
  const ICON_DRONE = '<svg viewBox="0 0 40 24" aria-hidden="true"><g fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round">'
    + '<path d="M3 5h12M25 5h12M9 5l5 7M31 5l-5 7"/><rect x="12" y="9" width="16" height="9" rx="4"/><path d="M17 18v3h6v-3"/></g></svg>';
  const ICON_BUILDING = '<svg viewBox="0 0 64 56" aria-hidden="true"><path d="M8 24 32 8l24 16v26H8z" fill="#f6c89f"/><path d="M4 26 32 6l28 20" fill="none" stroke="#c0563a" stroke-width="5" stroke-linejoin="round"/>'
    + '<rect x="14" y="28" width="9" height="8" fill="#5aa6e6"/><rect x="28" y="28" width="9" height="8" fill="#5aa6e6"/><rect x="42" y="28" width="9" height="8" fill="#5aa6e6"/>'
    + '<rect x="27" y="40" width="10" height="10" fill="#8a5a3c"/><circle cx="6" cy="46" r="6" fill="#58a55c"/><circle cx="58" cy="46" r="6" fill="#58a55c"/></svg>';
  const svgBox = (markup, cls) => { const span = document.createElement('span'); span.className = cls; span.innerHTML = markup; return span; };
  const fmtClock = (s) => {
    if (s === null || s === undefined || !Number.isFinite(Number(s))) return '--:--';
    const t = Math.max(0, Number(s)); const m = Math.floor(t / 60);
    return `${String(m).padStart(2, '0')}:${String(Math.floor(t % 60)).padStart(2, '0')}`;
  };
  const readable = (text) => titleCase(String(text).replace(/\bdrone(\d+)\b/g, 'Drone $1').replace(/\bm\^2\b/g, 'm²'));
  const droneName = (name) => (name ? `Drone ${String(name).replace(/\D/g, '')}` : '');
  const titleCase = (text) => (text ? String(text).charAt(0).toUpperCase() + String(text).slice(1) : '');
  const colorOf = (world, name) => COLORS[Math.max(0, ((world && world.drones) || []).indexOf(name)) % COLORS.length];
  const lerp = (a, b, t) => a + (b - a) * t;
  const mix = (c1, c2, t) => {
    const p = (c) => [1, 3, 5].map((i) => parseInt(c.slice(i, i + 2), 16));
    const [a, b] = [p(c1), p(c2)];
    return `rgb(${a.map((v, i) => Math.round(lerp(v, b[i], Math.max(0, Math.min(1, t))))).join(',')})`;
  };
  const turbo = (t) => { // height colours, low = blue, high = red
    t = Math.max(0, Math.min(1, t));
    const stops = ['#30123b', '#4662d7', '#36aaf9', '#1ae4b6', '#72fe5e', '#c8ef34', '#faba39', '#f66b19', '#ca2a04'];
    const x = t * (stops.length - 1); const i = Math.min(stops.length - 2, Math.floor(x));
    return mix(stops[i], stops[i + 1], x - i);
  };

  const Live = {
    el: null, parts: null, run: null, world: null, state: null, source: null, error: null, mounted: false,
    octo: null, octoVersion: -1, octoKey: null, octoCache: new Map(),
    frames: [], index: null, t: 0, t0: 0, t1: 0, playing: false, speed: 4, lastTick: 0,
    pollTimer: null, raf: null, dirty: true, focus: null, trails: {}, camKeys: {}, counts: null,
    orbit: {yaw: -0.8, pitch: 0.95, auto: true, drag: null}, recordings: [], recordingsAt: 0, selected: undefined, freeCells: null,

    // ---------- Lifecycle ----------
    mount(run) {
      if (!this.el) this.build();
      document.body.classList.add('live-mode');
      const fresh = run !== this.run || !this.mounted;
      this.mounted = true;
      if (fresh) {
        this.reset(run);
        if (run) this.loadRecording(run); else this.poll();
      }
      if (!this.raf) this.raf = requestAnimationFrame((t) => this.frame(t));
      this.listRecordings();
      return this.el;
    },
    unmount() {
      document.body.classList.remove('live-mode');
      clearTimeout(this.pollTimer); this.pollTimer = null;
      if (this.raf) cancelAnimationFrame(this.raf); this.raf = null;
      this.mounted = false; this.playing = false;
    },
    reset(run) {
      clearTimeout(this.pollTimer); this.pollTimer = null;
      Object.assign(this, {run: run || null, world: null, state: null, source: null, error: null, octo: null, octoVersion: -1, octoKey: null,
        frames: [], index: null, playing: false, trails: {}, camKeys: {}, counts: null, freeCells: null, explored: null, exploreKey: null});
      this.octoCache.clear();
      this.parts.transport.hidden = !run;
      this.fullLogData = null;
      if (this.logOpen) this.openLog(true);
      this.dirty = true;
    },

    // ---------- Data: live ----------
    async poll() {
      clearTimeout(this.pollTimer);
      if (!this.mounted) return;
      try {
        const r = await fetch('/api/live', {cache: 'no-store'});
        if (r.status === 404) { this.source = null; this.state = null; this.error = 'none'; }
        else if (!r.ok) throw new Error(`HTTP ${r.status}`);
        else {
          const data = await r.json(); this.source = data.source; this.error = null;
          if (data.state) this.applyState(data.state, true);
          if (!this.world) await this.loadWorld('');
          if (this.state && this.state.octomap_version !== this.octoVersion) {
            const o = await fetch('/api/live/octomap', {cache: 'no-store'});
            if (o.ok) { this.setOctomap(await o.json()); this.octoVersion = this.state.octomap_version; }
          }
          if (this.state) this.updateCams(this.state.cameras || {}, (d, t) => `/api/live/cam/${d}?v=${t}`);
          if (this.state && this.state.mode === 'explore' && Date.now() - (this.exploreAt || 0) > 1500) {
            this.exploreAt = Date.now();
            const e = await fetch('/api/live/explore', {cache: 'no-store'});
            if (e.ok) { this.explored = await e.json(); this.dirty = true; }
          }
        }
      } catch (error) { this.error = error.message; }
      this.dirty = true;
      if (!this.run && this.mounted) this.pollTimer = setTimeout(() => this.poll(), POLL_MS);
    },
    async loadWorld(query) {
      try {
        const r = await fetch(`/api/live/world${query}`, {cache: 'no-store'});
        if (r.ok) { this.world = await r.json(); this.dirty = true; }
      } catch (error) { /* retried on the next poll */ }
    },
    async listRecordings() {
      if (Date.now() - this.recordingsAt < 15000) return;
      this.recordingsAt = Date.now();
      try { const r = await fetch('/api/live/runs', {cache: 'no-store'}); this.recordings = r.ok ? await r.json() : []; } catch (e) { this.recordings = []; }
      this.renderRecordingPicker();
    },

    // ---------- Data: recordings ----------
    async loadRecording(run) {
      const q = `?run=${encodeURIComponent(run)}`;
      try {
        const [frames, index] = await Promise.all([fetch(`/api/live/frames${q}`), fetch(`/api/live/index${q}`)]);
        if (!frames.ok) throw new Error(frames.status === 404 ? 'This mission has no live recording.' : `HTTP ${frames.status}`);
        const text = await frames.text();
        this.frames = text.split('\n').filter((l) => l.trim()).map((l) => { try { return JSON.parse(l); } catch (e) { return null; } }).filter(Boolean);
        this.index = index.ok ? await index.json() : {cams: {}, octomap: []};
        await this.loadWorld(q);
        if (!this.frames.length) throw new Error('The recording is empty.');
        this.t0 = this.frames[0].sim_t; this.t1 = this.frames[this.frames.length - 1].sim_t;
        this.source = {run, live: false};
        this.seek(this.t0); this.playing = true; this.lastTick = 0;
      } catch (error) { this.error = error.message; }
      this.dirty = true;
    },
    frameIndex(t) {
      const f = this.frames; let lo = 0; let hi = f.length - 1;
      if (!f.length || t <= f[0].sim_t) return 0;
      while (lo < hi) { const mid = (lo + hi + 1) >> 1; if (f[mid].sim_t <= t) lo = mid; else hi = mid - 1; }
      return lo;
    },
    seek(t, backwards = false) {
      this.t = Math.max(this.t0, Math.min(this.t1, t));
      const i = this.frameIndex(this.t); const a = this.frames[i]; const b = this.frames[Math.min(i + 1, this.frames.length - 1)];
      const k = b.sim_t > a.sim_t ? (this.t - a.sim_t) / (b.sim_t - a.sim_t) : 0;
      const state = JSON.parse(JSON.stringify(a));
      for (const [name, d] of Object.entries(state.drones || {})) {      // smooth motion between recorded lines
        const n = (b.drones || {})[name];
        for (const key of ['truth', 'nav']) if (d[key] && n && n[key]) d[key] = d[key].map((v, j) => j === 3 ? v : lerp(v, n[key][j], k));
      }
      if (backwards) { this.trails = {}; this.counts = null; }
      this.applyState(state, !backwards);
      const ms = Math.round(this.t * 1000); const q = `run=${encodeURIComponent(this.run)}`;
      const cams = {};
      for (const [drone, list] of Object.entries((this.index && this.index.cams) || {})) {
        const at = this.atOrBefore(list, ms); if (at !== null) cams[drone] = at;
      }
      this.updateCams(cams, (d, at) => `/api/live/cam/${d}?${q}&ms=${at}`);
      const ex = this.atOrBefore((this.index && this.index.explore) || [], ms);
      if (ex !== null && ex !== this.exploreKey) this.fetchExplore(ex);
      const snap = this.atOrBefore((this.index && this.index.octomap) || [], ms);
      if (snap !== null && snap !== this.octoKey) this.fetchSnapshot(snap);
      this.dirty = true;
    },
    atOrBefore(list, ms) {
      let lo = 0; let hi = list.length - 1; let found = null;
      while (lo <= hi) { const mid = (lo + hi) >> 1; if (list[mid] <= ms) { found = list[mid]; lo = mid + 1; } else hi = mid - 1; }
      return found === null && list.length ? list[0] : found;
    },
    async fetchExplore(ms) {
      this.exploreKey = ms;
      try {
        const r = await fetch(`/api/live/explore?run=${encodeURIComponent(this.run)}&ms=${ms}`);
        if (r.ok && this.exploreKey === ms) { this.explored = await r.json(); this.dirty = true; }
      } catch (error) { /* keep the last one */ }
    },
    async fetchSnapshot(ms) {
      this.octoKey = ms;
      if (this.octoCache.has(ms)) { this.setOctomap(this.octoCache.get(ms)); return; }
      try {
        const r = await fetch(`/api/live/octomap?run=${encodeURIComponent(this.run)}&ms=${ms}`);
        if (!r.ok) return;
        const data = await r.json();
        if (this.octoCache.size > 24) this.octoCache.delete(this.octoCache.keys().next().value);
        this.octoCache.set(ms, data);
        if (this.octoKey === ms) this.setOctomap(data);
      } catch (error) { /* keep the last map */ }
    },

    // ---------- State ----------
    applyState(state, forward) {
      const before = this.counts;
      this.state = state;
      for (const [name, d] of Object.entries(state.drones || {})) {
        const p = d.truth || d.nav; if (!p) continue;
        const trail = this.trails[name] || (this.trails[name] = []);
        const last = trail[trail.length - 1];
        if (!last || Math.hypot(last[0] - p[0], last[1] - p[1]) > 0.08) { trail.push([p[0], p[1]]); if (trail.length > TRAIL) trail.shift(); }
      }
      const tasks = state.tasks || [];
      const counts = {targets: (state.targets || {}).found_count || 0, rooms: tasks.filter((t) => t.status === 'completed').length,
        incidents: (state.incidents || []).length, done: new Set(tasks.filter((t) => t.status === 'completed').map((t) => t.label))};
      const jump = before && Math.abs((state.mission_t || 0) - (this.lastToastT || 0)) > 3;    // a seek, not playback
      this.lastToastT = state.mission_t || 0;
      if (before && forward && !jump) {
        if (counts.targets > before.targets) {
          const found = ((state.targets || {}).found || []).slice(-1)[0];
          this.toast(`Target found${found && found.found_by ? ` · ${found.found_by}` : ''}`, '');
        }
        if (state.mode !== 'explore') for (const label of counts.done) if (!before.done.has(label)) this.toast(`Room cleared · ${label}`, 'room');
        if (counts.incidents > before.incidents) {
          const inc = (state.incidents || []).slice(-1)[0];
          this.toast(`Crash · ${(inc && inc.uav) || 'drone'}`, 'bad');
        }
      }
      this.counts = counts;
    },
    setOctomap(data) {
      const cells = data.cells || []; const step = data.step || 0.05; const n = Math.floor(cells.length / 3);
      const xs = new Float32Array(n); const ys = new Float32Array(n); const zs = new Float32Array(n);
      for (let i = 0; i < n; i++) { xs[i] = cells[3 * i] * step; ys[i] = cells[3 * i + 1] * step; zs[i] = cells[3 * i + 2] * step; }
      const order = Array.from({length: n}, (_, i) => i).sort((a, b) => zs[a] - zs[b]);
      this.octo = {xs, ys, zs, order, n, step};
      this.dirty = true;
    },
    updateCams(stamps, url) {
      for (const name of (this.world && this.world.drones) || []) this.camTile(name);   // tiles in drone order
      for (const [drone, t] of Object.entries(stamps)) {
        if (this.camKeys[drone] === t) continue;
        this.camKeys[drone] = t;
        const tile = this.camTile(drone);
        tile.img.src = url(drone, t);
      }
    },
    toast(text, kind) {
      const node = h('div', {class: `toast ${kind}`, role: 'status'}, text);
      this.parts.toasts.append(node);
      setTimeout(() => node.remove(), 3700);
    },

    // ---------- Frame loop ----------
    frame(now) {
      this.raf = requestAnimationFrame((t) => this.frame(t));
      if (this.run && this.playing && this.frames.length) {
        const dt = this.lastTick ? Math.min(0.25, (now - this.lastTick) / 1000) : 0;
        if (dt > 0) {
          const t = this.t + dt * this.speed;
          if (t >= this.t1) { this.seek(this.t1); this.playing = false; } else this.seek(t);
        }
      }
      this.lastTick = now;
      if (this.orbit.auto && this.octo) { this.orbit.yaw += 0.0025; this.dirtyOcto = true; }
      if (this.dirty) { this.render(); this.dirty = false; this.dirtyOcto = false; }
      else if (this.dirtyOcto && (now - (this.octoDrawn || 0)) > 90) { this.drawOctomap(); this.dirtyOcto = false; }
    },

    // ---------- DOM ----------
    // Layout (one screen, nothing scrolls on a desktop): a header, the mission strip (status, clock, the four
    // numbers, controls), then the drones, targets and log on the left, the four map views in the middle and the
    // drone cameras on the right.
