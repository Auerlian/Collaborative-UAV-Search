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

    // A recorded passage wait is evidence of coordination; avoid substituting a
    // fixture, a known-floor-plan run or an optimiser replay for the final sim.
    mountCoordination() {
      if (this.mounted && !this.guided) this.unmount();
      const p = this.guidedParts || (this.guidedParts = {
        status: h('p', {role: 'status'}),
        chapters: h('div', {class: 'chips', 'aria-label': 'Recorded passage waits'}),
      });
      if (!this.guided) {
        this.guided = true;
        this.guidedRecording = null;
        this.loadCoordination(p);
      }
      const record = this.guidedRecording;
      const replay = record ? this.mount(record.run) : null;
      return h('div', {},
        h('section', {class: 'coord-intro'},
          h('h1', {}, 'Coordinating Three Drones'),
          h('p', {}, 'Follow James’s final-simulation replay. The three drones use one shared risk map. At a narrow passage, the fleet lets one drone through while another waits.'),
          p.status, p.chapters,
          h('a', {class: 'mc-btn', href: '#/home'}, '← Home'),
          record
            ? h('a', {class: 'mc-btn', href: `#/live/${encodeURIComponent(record.run)}`}, 'Open full final-mission replay')
            : h('a', {class: 'mc-btn', href: '#/demo/combined'}, 'Final mission setup')),
        replay);
    },
    async loadCoordination(parts) {
      const request = new AbortController();
      if (this.guidedRequest) this.guidedRequest.abort();
      this.guidedRequest = request;
      parts.status.textContent = 'Checking saved final missions…';
      parts.chapters.replaceChildren();
      const read = async (path) => {
        const response = await fetch(path, {signal: request.signal, cache: 'no-store'});
        if (!response.ok) throw new Error(`HTTP ${response.status}`);
        return response;
      };
      try {
        const runs = await (await read('/api/live/runs')).json();
        for (const {run} of runs) {
          const q = `?run=${encodeURIComponent(run)}`;
          const [index, log] = await Promise.all(['/index', '/log'].map(async (path) => (await read('/api/live' + path + q)).json()));
          const waits = (log.notes || []).filter((n) => Number.isFinite(n.t) &&
            /^drone\d+: waiting for drone\d+ to clear a passage too narrow to pass in$/.test(n.note));
          if (!index.explore?.length || !waits.length) continue;
          const frames = this.parseFrames(await (await read('/api/live/frames' + q)).text());
          const chapters = waits.flatMap((note) => {
            const frame = frames.find((f) => f.mission_t >= note.t && f.mission_t <= note.t + 1 &&
              f.mode === 'explore' && Object.keys(f.drones || {}).length === 3);
            if (!frame || !index.explore.some((ms) => ms <= Math.round(frame.sim_t * 1000))) return [];
            const [, waits, leads] = note.note.match(/^(drone\d+): waiting for (drone\d+)/);
            if (!frame.drones[waits]?.nav || !frame.drones[leads]?.nav) return [];
            return [{t: frame.sim_t, missionTime: note.t, waits, leads}];
          });
          if (!chapters.length) continue;
          if (request.signal.aborted) return;
          const firstMs = this.atOrBefore(index.explore, Math.round(chapters[0].t * 1000));
          const risk = await (await read(`/api/live/explore${q}&ms=${firstMs}`)).json();
          if (!risk.shape || !risk.risk) continue;
          if (request.signal.aborted) return;
          this.guidedRecording = {run, index, frames, chapters, risk, firstMs};
          parts.status.textContent = 'Recorded final simulation · select a passage wait to see who goes first.';
          parts.chapters.replaceChildren(...chapters.map((chapter) =>
            h('button', {class: 'mc-btn', type: 'button', onclick: () => this.jumpToPassage(chapter)},
              `${Math.round(chapter.missionTime)} s · ${droneName(chapter.waits)} waits for ${droneName(chapter.leads)}`)));
          root.MCApp.render();
          return;
        }
        parts.status.textContent = 'No saved three-drone exploration replay contains both a risk map and a recorded passage wait. Record a final mission with those events to populate this demo.';
      } catch (error) {
        if (!request.signal.aborted) parts.status.textContent = `Could not check final-mission recordings (${error.message}).`;
      }
    },
    jumpToPassage(chapter) {
      if (!this.frames.length) return;
      this.playing = false;
      this.selected = chapter.waits;
      this.seek(chapter.t, true);
    },
    parseFrames(text) {
      return text.split('\n').filter((line) => line.trim()).map((line) => {
        try { return JSON.parse(line); } catch (error) { return null; }
      }).filter((frame) => frame && Number.isFinite(frame.sim_t));
    },

    // ---------- Lifecycle ----------
    mount(run) {
      if (!this.el) this.build();
      if (!this.guided) document.body.classList.add('live-mode');
      const fresh = run !== this.run || !this.mounted;
      this.mounted = true;
      if (fresh) {
        this.reset(run);
        if (run) this.loadRecording(run); else this.poll();
      }
      if (!this.raf) this.raf = requestAnimationFrame((t) => this.frame(t));
      if (!this.guided) this.listRecordings();
      return this.el;
    },
    unmount() {
      this.guidedRequest?.abort();
      this.guided = false;
      this.guidedRecording = null;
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
      this.parts.droneList.replaceChildren();
      this.parts.droneCards = {};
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
        const guided = this.guidedRecording;
        if (guided && guided.run === run) {
          this.frames = guided.frames;
          this.index = guided.index;
        } else {
          const [frames, index] = await Promise.all([fetch(`/api/live/frames${q}`), fetch(`/api/live/index${q}`)]);
          if (!frames.ok) throw new Error(frames.status === 404 ? 'This mission has no live recording.' : `HTTP ${frames.status}`);
          this.frames = this.parseFrames(await frames.text());
          this.index = index.ok ? await index.json() : {cams: {}, octomap: []};
        }
        if (!guided) await this.loadWorld(q);
        if (!this.mounted || this.run !== run || !!this.guided !== !!guided) return;
        if (!this.frames.length) throw new Error('The recording is empty.');
        this.t0 = this.frames[0].sim_t; this.t1 = this.frames[this.frames.length - 1].sim_t;
        this.source = {run, live: false};
        if (guided) {
          this.world = {drones: Object.keys(this.frames[this.frameIndex(guided.chapters[0].t)].drones), regions: [], boxes: []};
          this.explored = guided.risk;
          this.exploreKey = guided.firstMs;
          this.jumpToPassage(guided.chapters[0]);
        }
        else { this.seek(this.t0); this.playing = true; this.lastTick = 0; }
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
      if (!this.guided) this.updateCams(cams, (d, at) => `/api/live/cam/${d}?${q}&ms=${at}`);
      const ex = this.atOrBefore((this.index && this.index.explore) || [], ms);
      if (this.guided && (ex === null || ex > ms)) {
        this.exploreKey = null;
        this.explored = null;
      } else if (ex !== null && ex !== this.exploreKey) {
        if (this.guided && ex < this.exploreKey) this.explored = null;
        this.fetchExplore(ex);
      }
      const snap = this.atOrBefore((this.index && this.index.octomap) || [], ms);
      if (!this.guided && snap !== null && snap !== this.octoKey) this.fetchSnapshot(snap);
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
    build() {
      const p = this.parts = {};
      p.toasts = h('div', {class: 'toast-zone', 'aria-live': 'polite'});
      p.conn = h('span', {class: 'conn'}, h('i', {}), h('span', {}, 'Connecting'));
      const top = h('header', {class: 'mc-top'},
        h('a', {class: 'mc-brand', href: '#/home', title: 'Back to the launch screen'}, svgBox(ICON_DRONE, 'mc-logo'), 'Mission Control'),
        h('span', {class: 'mc-sub'}, 'Real-time mission monitoring and control'),
        h('span', {class: 'grow'}), h('a', {class: 'mc-home', href: '#/home'}, '← Launch screen'), p.conn);
      // Mission strip
      p.badge = h('span', {class: 'live-badge'}, h('i', {}), 'LIVE');
      p.runLine = h('span', {class: 'run-line'}, '');
      const stat = (icon, label) => { const value = h('b', {}, '—'); const name = h('span', {}, label);
        return {el: h('div', {class: 'stat'}, h('span', {class: 'stat-ico', 'aria-hidden': 'true'}, icon), h('div', {}, name, value)), value, name}; };
      p.stats = {time: stat('◷', 'Mission Time'), area: stat('◫', 'Area Explored'), targets: stat('◎', 'Targets Found'), risks: stat('⚠', 'Risks Detected')};
      p.pause = h('button', {class: 'mc-btn', type: 'button', onclick: () => this.togglePause()}, '❚❚ Pause');
      p.stop = h('button', {class: 'mc-btn danger', type: 'button', onclick: () => this.stopMission()}, '■ Stop');
      p.recSelect = h('select', {class: 'mc-select', 'aria-label': 'Replay a recorded mission', onchange: () => { const v = p.recSelect.value; root.MCApp.go(v ? `#/live/${encodeURIComponent(v)}` : '#/live'); }});
      const strip = h('section', {class: 'mc-strip'},
        h('div', {class: 'strip-id'}, svgBox(ICON_BUILDING, 'strip-art'), p.badge,
          h('div', {class: 'strip-title'}, h('h1', {}, 'Final Mission'), p.runLine)),
        h('div', {class: 'strip-stats'}, Object.values(p.stats).map((x) => x.el)),
        h('div', {class: 'strip-actions'}, p.pause, p.stop, p.recSelect,
          h('a', {class: 'mc-btn primary', href: '#/demo/combined'}, '⚙ Mission Settings')));
      // Left column
      p.droneList = h('div', {class: 'drone-list'});
      p.droneCards = {};
      p.tFound = h('b', {}, '—'); p.tLeft = h('b', {}, '—'); p.tBar = h('i', {});
      p.log = h('ol', {class: 'log'});
      const left = h('aside', {class: 'mc-col'}, p.droneList,
        h('section', {class: 'mc-card targets-card'}, h('h2', {}, h('span', {class: 'ico'}, '◎'), 'Targets'),
          h('div', {class: 'trow'}, h('span', {}, 'Found'), p.tFound), h('div', {class: 'trow'}, h('span', {}, 'Remaining'), p.tLeft),
          h('div', {class: 'tbar'}, p.tBar)),
        h('section', {class: 'mc-card log-card'}, h('h2', {}, h('span', {class: 'ico'}, '☰'), 'Mission Log', h('span', {class: 'grow'}),
          h('button', {class: 'expand', type: 'button', title: 'Show the whole mission log', 'aria-label': 'Show the whole mission log',
            onclick: () => this.openLog(true)}, '⤢')), p.log));
      // The whole log, over the views (the page itself never scrolls; this list does)
      p.fullLog = h('ol', {class: 'full-log'});
      p.logTitle = h('h2', {}, 'Mission Log');
      p.logCount = h('span', {class: 'log-count'}, '');
      p.logFilters = h('div', {class: 'seg log-filters', role: 'radiogroup', 'aria-label': 'Show'});
      p.logPanel = h('div', {class: 'log-overlay', hidden: true, role: 'dialog', 'aria-modal': 'true', 'aria-label': 'Mission log',
        onclick: (e) => { if (e.target === p.logPanel) this.openLog(false); }},
        h('div', {class: 'log-sheet'},
          h('div', {class: 'log-head'}, p.logTitle, p.logCount, h('span', {class: 'grow'}), p.logFilters,
            h('button', {class: 'mc-btn small', type: 'button', 'aria-label': 'Close the mission log', onclick: () => this.openLog(false)}, '✕')),
          p.fullLog));
      document.addEventListener('keydown', (e) => { if (e.key === 'Escape' && this.logOpen) this.openLog(false); });
      // Views
      p.views = h('section', {class: 'views', 'aria-label': 'Mission views'});
      p.panels = {};
      for (const v of VIEWS) {
        const body = h('div', {class: 'view-body'});
        const legend = h('div', {class: 'view-legend'}); const stat2 = h('div', {class: 'view-stat'});
        const empty = h('div', {class: 'view-empty', hidden: true});
        const title = h('b', {}, v.title); const sub = h('span', {class: 'who'}, v.who);
        const panel = h('article', {class: `view-panel ${v.id}`, 'data-view': v.id},
          h('div', {class: 'view-head'}, h('span', {class: 'vico', 'aria-hidden': 'true'}, v.icon), h('div', {class: 'vtitle'}, title, sub), h('span', {class: 'grow'}),
            v.id === 'cams' ? null : h('button', {type: 'button', title: 'Enlarge this view', 'aria-label': `Enlarge ${v.title}`, onclick: () => this.toggleFocus(v.id)}, '⤢')),
          body, h('div', {class: 'view-foot'}, legend, stat2), empty);
        if (v.id === 'cams') { p.camGrid = h('div', {class: 'cam-grid'}); body.append(p.camGrid); p.camTiles = {}; }
        else { const canvas = h('canvas', {role: 'img', 'aria-label': v.title}); body.append(canvas); panel.canvas = canvas; }
        Object.assign(panel, {legend, stat: stat2, empty, titleEl: title, sub});   // not .title: that is the tooltip
        p.panels[v.id] = panel; p.views.append(panel);
      }
      this.orbitControls(p.panels.octomap.canvas);
      // Replay bar
      p.play = h('button', {class: 'mc-btn', type: 'button', onclick: () => { if (this.t >= this.t1) this.seek(this.t0, true); this.playing = !this.playing; this.lastTick = 0; this.dirty = true; }}, 'Play');
      p.seek = h('input', {type: 'range', min: '0', max: '1', step: '0.1', 'aria-label': 'Replay time',
        oninput: () => { const t = Number(p.seek.value); this.seek(t, t < this.t); }});
      p.speedBtns = SPEEDS.map((sp) => h('button', {class: 'mc-btn small', type: 'button', 'aria-pressed': String(sp === this.speed),
        onclick: () => { this.speed = sp; p.speedBtns.forEach((b, i) => b.setAttribute('aria-pressed', String(SPEEDS[i] === sp))); }}, `${sp}×`));
      p.time = h('output', {}, '');
      p.transport = h('div', {class: 'transport-bar', hidden: true}, h('b', {class: 'replay-tag'}, 'Replay speed'),
        h('div', {class: 'speeds', role: 'group', 'aria-label': 'Replay speed'}, p.speedBtns), p.play, p.seek, p.time);
      p.notice = h('div', {class: 'notice info', hidden: true});
      p.body = h('div', {class: 'mc-body'}, left, p.views);
      this.el = h('div', {class: 'mc'}, p.toasts, top, strip, p.transport, p.notice, p.body, p.logPanel);
      window.addEventListener('resize', () => { this.dirty = true; });
    },
    camTile(drone) {
      const p = this.parts;
      if (p.camTiles[drone]) return p.camTiles[drone];
      const img = h('img', {alt: `${droneName(drone)} camera`}); const canvas = h('canvas', {});
      const tag = h('span', {class: 'cam-tag'}, droneName(drone)); const yolo = h('span', {class: 'yolo'}, '');
      const el = h('button', {class: 'cam', type: 'button', title: `Select ${droneName(drone)}`, onclick: () => this.selectDrone(drone)},
        h('div', {class: 'cam-img'}, img, canvas), tag, yolo);
      img.addEventListener('load', () => { this.dirty = true; });
      el.style.setProperty('--c', colorOf(this.world, drone));
      p.camGrid.append(el);
      return (p.camTiles[drone] = {el, img, canvas, tag, yolo});
    },
    droneCard(name) {
      const p = this.parts;
      if (p.droneCards[name]) return p.droneCards[name];
      const state = h('span', {class: 'state-chip'}, '—');
      const speed = h('span', {}, '—'); const room = h('span', {}, '—'); const task = h('span', {}, '—');
      const el = h('button', {class: 'drone-card', type: 'button', onclick: () => this.selectDrone(this.selected === name ? null : name)},
        h('div', {class: 'dc-head'}, svgBox(ICON_DRONE, 'dc-ico'), h('b', {}, droneName(name)), h('span', {class: 'grow'}), state),
        h('div', {class: 'dc-row', title: 'Speed'}, h('span', {class: 'ico'}, '⇢'), speed),
        h('div', {class: 'dc-row', title: 'Where it is'}, h('span', {class: 'ico'}, '▣'), room),
        h('div', {class: 'dc-row', title: 'Role and current task'}, h('span', {class: 'ico'}, '◇'), task));
      el.style.setProperty('--c', colorOf(this.world, name));
      p.droneList.append(el);
      return (p.droneCards[name] = {el, state, speed, room, task});
    },
    selectDrone(name) { this.selected = name; this.dirty = true; },
    toggleFocus(id) {
      this.focus = this.focus === id ? null : id;
      const views = this.parts.views;
      views.classList.toggle('focus', !!this.focus);
      for (const [key, panel] of Object.entries(this.parts.panels)) {
        panel.classList.toggle('big', key === this.focus);
        panel.classList.toggle('side', !!this.focus && key !== this.focus);
      }
      this.dirty = true;
    },
    async togglePause() {
      const paused = !(this.source && this.source.paused);
      try {
        const r = await root.MCHome.post('/api/live/pause', {paused});
        this.source = {...(this.source || {}), paused: r.paused};
        this.toast(r.paused ? 'Simulation paused' : 'Simulation resumed', 'room');
      } catch (error) { this.toast(`Pause failed: ${error.message}`, 'bad'); }
      this.dirty = true;
    },
    async stopMission() {
      if (!window.confirm('Stop the final mission? This ends the simulation (Gazebo, PX4, SLAM and the drones). The recording is kept.')) return;
      try { await root.MCHome.post('/api/demos/combined/stop', {}); this.toast('Stopping the mission', 'bad'); } catch (error) { this.toast(`Stop failed: ${error.message}`, 'bad'); }
    },
    renderRecordingPicker() {
      const sel = this.parts && this.parts.recSelect; if (!sel) return;
      const opts = [new Option(this.run ? '◉ Back to live' : '▶ Replay Mission', '')];
      for (const r of this.recordings) {
        const rooms = r.rooms ? `${r.searched}/${r.rooms} rooms` : '';
        const targets = r.targets_total ? ` · ${r.targets_found || 0}/${r.targets_total} targets` : '';
        const o = new Option(`${r.name ? `${r.name} · ${r.when}` : r.run.replace(/^mission-/, '')} ${rooms}${targets}`, r.run);
        o.selected = r.run === this.run; opts.push(o);
      }
      sel.replaceChildren(...opts);
    },

    // ---------- Render ----------
    render() {
      const p = this.parts; const s = this.state;
      const live = !this.run; const src = this.source || {};
      let status = ['STANDBY', 'idle'];
      if (!live) status = [this.playing ? 'REPLAY' : 'REPLAY · PAUSED', 'replay'];
      else if (src.live && src.paused) status = ['PAUSED', 'paused'];
      else if (src.live && s && s.finished) {
        const tg = s.targets || {};
        status = s.mode === 'explore' && (tg.found_count || 0) >= (tg.total || 0) ? ['COMPLETE', 'done'] : ['ENDED', 'done'];
      } else if (src.live && s && s.phase === 'home') status = ['RETURNING', 'paused'];
      else if (src.live) status = ['LIVE', 'live'];
      p.badge.className = `live-badge ${status[1]}`; p.badge.lastChild.textContent = status[0];
      p.conn.className = `conn ${this.error && this.error !== 'none' ? 'bad' : 'ok'}`;
      p.conn.lastChild.textContent = this.error && this.error !== 'none' ? 'Server unreachable' : 'Server Connected';
      const runId = (s && s.run_id) || (src && src.run) || this.run;
      const named = this.nameOf(runId);
      const n = this.droneNames().length;
      p.runLine.textContent = [named.name ? `${named.name} · ${named.when}` : runId, `Multi-UAV building search${n ? ` (${n} drones)` : ''}`].filter(Boolean).join(' · ');
      p.runLine.title = runId || '';
      if (this.logOpen) this.renderFullLog();
      p.pause.hidden = p.stop.hidden = !(live && src.live);
      p.pause.textContent = src.paused ? '▶ Resume' : '❚❚ Pause';
      let note = null;
      if (this.error === 'none') note = ['No final mission is running.', 'Launch one from the launch screen, or replay a recorded mission.'];
      else if (this.error) note = ['Mission feed unavailable', this.error];
      else if (live && src.live && !s) note = ['Waiting for the live feed…', 'The simulator, SLAM and the fleet take about a minute to come up.'];
      p.notice.hidden = !note;
      if (note) p.notice.replaceChildren(h('div', {}, h('strong', {}, note[0]), h('span', {}, ` ${note[1]}`)));
      this.renderStats(); this.renderDrones(); this.renderTargets(); this.renderLog();
      this.drawRisk();
      if (!this.guided) { this.drawMap(); this.drawOctomap(); this.drawGrid(); this.drawCams(); }
      if (this.run && this.frames.length) {
        p.seek.min = String(this.t0); p.seek.max = String(this.t1); p.seek.value = String(this.t);
        p.play.textContent = this.playing ? '❚❚ Pause' : (this.t >= this.t1 ? '⟲ Replay' : '▶ Play');
        p.time.textContent = `${fmtClock(s && s.mission_t)} · ${(this.t - this.t0).toFixed(0)} / ${(this.t1 - this.t0).toFixed(0)} s`;
      }
    },
    droneNames() { return (this.world && this.world.drones) || Object.keys((this.state || {}).drones || {}); },
    renderStats() {
      const s = this.state || {}; const st = this.parts.stats; const tg = s.targets || {};
      st.time.value.textContent = s.mission_t !== null && s.mission_t !== undefined ? fmtClock(s.mission_t) : '--:--';
      if (s.mode === 'explore') {       // the drones do not know the building's size: area, not a fraction
        st.area.name.textContent = 'Area Explored';
        st.area.value.textContent = s.explore && s.explore.explored_m2 !== undefined ? `${Math.round(s.explore.explored_m2)} m²` : '—';
      } else {
        const tasks = s.tasks || [];
        st.area.name.textContent = 'Rooms Searched';
        st.area.value.textContent = tasks.length ? `${tasks.filter((t) => t.status === 'completed').length} / ${tasks.length}` : '—';
      }
      st.targets.value.textContent = tg.total !== undefined ? `${tg.found_count || 0} / ${tg.total}` : '—';
      if (s.mode === 'explore') {      // zones mission control has built from the map so far
        st.risks.name.textContent = 'Risk Zones';
        st.risks.value.textContent = s.risk ? String(s.risk.zones) : '—';
        return;
      }
      st.risks.name.textContent = 'Risks Detected';
      const hazards = Object.entries(s.hazards || {}).filter(([, lvl]) => lvl > 0).map(([room]) => Number(room));
      const revealed = new Set((s.revealed || []).map(Number));
      st.risks.value.textContent = hazards.length ? `${hazards.filter((r) => revealed.has(r)).length} / ${hazards.length}` : '0';
    },
    activity(x, s) {
      if (x.state === 'lost') return ['LOST', 'lost'];
      if (x.state === 'landed' || (s.finished && !x.job)) return ['LANDED', 'landed'];
      const jobs = {explore: ['EXPLORING', 'explore'], approach: ['EXPLORING', 'explore'], search: ['SEARCHING', 'search'],
        verify: ['VERIFYING', 'verify'], investigate: ['INVESTIGATING', 'verify'], home: ['RETURNING', 'home'], takeoff: ['TAKING OFF', 'home']};
      if (x.job && jobs[x.job]) return jobs[x.job];
      if (x.state === 'returning') return ['RETURNING', 'home'];
      return ['WAITING', 'wait'];
    },
    renderDrones() {
      const s = this.state || {};
      for (const name of this.droneNames()) {
        const c = this.droneCard(name); const x = (s.drones || {})[name] || {};
        const [label, kind] = this.activity(x, s);
        c.state.textContent = label; c.state.className = `state-chip ${kind}`;
        c.speed.textContent = `${(x.speed || 0).toFixed(1)} m/s${x.leg_speed ? ` (max ${x.leg_speed})` : ''}${x.zone && x.zone !== 'open' ? ` · ${x.zone}` : ''}`;
        c.speed.title = x.leg_zones && x.leg_zones.length ? `This leg crosses: ${x.leg_zones.join(', ')}${x.altitude ? `; flown at ${x.altitude} m` : ''}` : '';
        c.room.textContent = x.room_label ? titleCase(x.room_label) : '—';
        c.task.textContent = [titleCase(x.role), x.task_label || x.goal].filter(Boolean).join(' · ') || '—';
        c.task.title = c.task.textContent;
        c.el.classList.toggle('selected', this.selected === name);
      }
    },
    renderTargets() {
      const tg = (this.state || {}).targets || {}; const p = this.parts;
      const total = tg.total; const found = tg.found_count || 0;
      p.tFound.textContent = total !== undefined ? `${found} / ${total}` : '—';
      p.tLeft.textContent = total !== undefined ? String(Math.max(0, total - found)) : '—';
      p.tBar.style.width = total ? `${Math.min(100, (100 * found) / total)}%` : '0%';
    },
    // Hide the rows that do not fit (the page never scrolls) and say how many are hidden.
    fold(list, more) {
      const rows = [...list.children];
      if (!rows.length || list.scrollHeight <= list.clientHeight + 1) return;
      let hidden = 0;
      for (let i = rows.length - 1; i > 0 && list.scrollHeight > list.clientHeight + 1; i--) { rows[i].remove(); hidden++; }
      if (hidden && more) {
        const extra = more(hidden + 1); list.lastChild.replaceWith(extra);
      }
    },
    events() {
      const s = this.state || {};
      const items = [...(s.notes || []).map((n) => ({t: n.t, text: n.note})),
        ...(s.decisions || []).filter((d) => d.change !== 'revealed').map((d) => ({t: d.t, text: `${d.uav}: ${d.change}${d.why ? ` (${d.why})` : ''}`}))];
      items.sort((a, b) => (b.t ?? 1e9) - (a.t ?? 1e9));
      return items;
    },
    renderLog() {
      const names = this.droneNames();
      const rows = this.events().slice(0, 24).map((i) => {
        const who = names.find((n) => i.text.startsWith(n));
        const kind = /confirmed target|all .* targets found/.test(i.text) ? 'good' : /crash|lost|failed/.test(i.text) ? 'bad' : '';
        const li = h('li', {class: kind}, h('i', {}), h('time', {}, i.t === null || i.t === undefined ? '' : fmtClock(i.t)),
          h('span', {}, readable(i.text)));
        if (who) li.style.setProperty('--c', colorOf(this.world, who));
        return li;
      });
      this.parts.log.replaceChildren(...rows);
      this.fold(this.parts.log, null);
    },
    nameOf(run) {
      const src = this.source || {};
      if (src.name && (!run || src.run === run)) return {name: src.name, when: src.when};
      const r = (this.recordings || []).find((x) => x.run === run);
      return r && r.name ? {name: r.name, when: r.when} : {};
    },
    // ---------- The whole mission log ----------
    openLog(open) {
      this.logOpen = open;
      this.parts.logPanel.hidden = !open;
      clearTimeout(this.logTimer);
      if (open) { this.logFilter = this.logFilter || 'all'; this.fetchLog(); this.renderFullLog(); }
    },
    async fetchLog() {
      clearTimeout(this.logTimer);
      if (!this.logOpen) return;
      try {
        const r = await fetch(`/api/live/log${this.run ? `?run=${encodeURIComponent(this.run)}` : ''}`, {cache: 'no-store'});
        if (r.ok) { this.fullLogData = await r.json(); this.renderFullLog(); }
      } catch (error) { /* tried again below */ }
      if (!this.run && this.logOpen) this.logTimer = setTimeout(() => this.fetchLog(), 2000);
    },
    logItems() {
      const data = this.fullLogData || {};
      const items = [...(data.notes || []).map((n) => ({t: n.t, text: n.note})),
        ...(data.decisions || []).map((d) => ({t: d.t, text: `${d.uav}: ${d.change === 'revealed' ? `entered a room (${d.why || 'hazard level unknown'})` : `${d.change}${d.why ? ` (${d.why})` : ''}`}`}))];
      const until = this.run && this.state ? this.state.mission_t : null;      // a replay shows what had happened so far
      return items.filter((i) => until === null || until === undefined || i.t === null || i.t <= until + 0.01)
        .sort((a, b) => (b.t ?? -1) - (a.t ?? -1));
    },
    renderFullLog() {
      const p = this.parts; const names = this.droneNames();
      const all = this.logItems();
      const kind = (i) => (/confirmed target|all .* targets found/.test(i.text) ? 'good' : /crash|lost|failed|dropped|skipped|no route/.test(i.text) ? 'bad' : '');
      const filters = [['all', 'All'], ...names.map((n) => [n, droneName(n)]), ['good', 'Targets'], ['bad', 'Problems']];
      p.logFilters.replaceChildren(...filters.map(([key, label]) => h('button', {type: 'button', role: 'radio', 'aria-checked': String(this.logFilter === key),
        class: this.logFilter === key ? 'on' : '', onclick: () => { this.logFilter = key; this.renderFullLog(); }}, label)));
      const f = this.logFilter;
      const shown = all.filter((i) => f === 'all' || (f === 'good' || f === 'bad' ? kind(i) === f : i.text.startsWith(f) || i.text.includes(` ${f}`)));
      const named = this.nameOf(this.run || (this.source || {}).run);
      p.logTitle.textContent = `Mission Log${named.name ? ` · ${named.name}` : ''}`;
      p.logCount.textContent = this.fullLogData ? `${shown.length} of ${all.length} entries` : 'Loading…';
      const keep = p.fullLog.scrollTop;
      p.fullLog.replaceChildren(...shown.map((i) => {
        const who = names.find((n) => i.text.startsWith(n));
        const li = h('li', {class: kind(i)}, h('i', {}), h('time', {}, i.t === null || i.t === undefined ? '' : fmtClock(i.t)), h('span', {}, readable(i.text)));
        if (who) li.style.setProperty('--c', colorOf(this.world, who));
        return li;
      }));
      p.fullLog.scrollTop = keep;
    },
    // Coverage of the whole building (known-floor-plan mode): each room's coverage weighted by its free cells.
    areaCoverage() {
      const w = this.world; const tasks = (this.state || {}).tasks || [];
      if (!w || !tasks.length) return null;
      if (!this.freeCells) {
        this.freeCells = {};
        w.grid.room.forEach((r, k) => { if (r >= 0 && !w.grid.occupied[k]) this.freeCells[r] = (this.freeCells[r] || 0) + 1; });
      }
      let seen = 0; let all = 0;
      for (const t of tasks) { const n = this.freeCells[t.room] || 0; all += n; seen += n * (t.coverage || 0); }
      return all ? seen / all : null;
    },

    // ---------- Canvas helpers ----------
    canvasFor(id, bg = '#1b2847') {
      const panel = this.parts.panels[id]; const canvas = panel.canvas;
      const rect = canvas.getBoundingClientRect(); const ratio = window.devicePixelRatio || 1;
      const w = Math.max(1, Math.round(rect.width * ratio)); const hgt = Math.max(1, Math.round(rect.height * ratio));
      if (canvas.width !== w || canvas.height !== hgt) { canvas.width = w; canvas.height = hgt; }
      const ctx = canvas.getContext('2d'); ctx.setTransform(1, 0, 0, 1, 0, 0);
      ctx.fillStyle = bg; ctx.fillRect(0, 0, w, hgt);
      return {canvas, ctx, w, h: hgt, ratio, panel};
    },
    showEmpty(panel, text) { panel.empty.hidden = !text; if (text) panel.empty.textContent = text; },
    bounds() {
      const w = this.world; if (!w || !w.regions.length) return null;
      let x0 = Infinity; let y0 = Infinity; let x1 = -Infinity; let y1 = -Infinity;
      for (const r of w.regions) { x0 = Math.min(x0, r.bounds[0][0]); y0 = Math.min(y0, r.bounds[0][1]); x1 = Math.max(x1, r.bounds[1][0]); y1 = Math.max(y1, r.bounds[1][1]); }
      return [x0 - 0.4, y0 - 0.4, x1 + 0.4, y1 + 0.4];
    },
    topDown(c) {
      const b = this.bounds(); if (!b) return null;
      const pad = 10 * c.ratio; const sx = (c.w - 2 * pad) / (b[2] - b[0]); const sy = (c.h - 2 * pad) / (b[3] - b[1]);
      const s = Math.min(sx, sy); const ox = (c.w - s * (b[2] - b[0])) / 2; const oy = (c.h - s * (b[3] - b[1])) / 2;
      return {s, x: (x) => ox + (x - b[0]) * s, y: (y) => c.h - oy - (y - b[1]) * s};
    },
    roomOutlines(c, T, fill) {
      const ctx = c.ctx;
      for (const r of this.world.regions) {
        const [[x0, y0], [x1, y1]] = r.bounds;
        if (fill) { ctx.fillStyle = typeof fill === 'function' ? fill(r) : fill; ctx.fillRect(T.x(x0), T.y(y1), (x1 - x0) * T.s, (y1 - y0) * T.s); }
      }
    },
    walls(c, T, color) {
      const ctx = c.ctx; ctx.fillStyle = color;
      for (const b of this.world.boxes) if (b[5] >= 2.0 && (b[3] - b[0] < 0.3 || b[4] - b[1] < 0.3)) ctx.fillRect(T.x(b[0]), T.y(b[4]), Math.max(1, (b[3] - b[0]) * T.s), Math.max(1, (b[4] - b[1]) * T.s));
    },
    labels(c, T, text) {
      const ctx = c.ctx; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
      for (const r of this.world.regions) {
        const [[x0, y0], [x1, y1]] = r.bounds; const lines = text(r); if (!lines) continue;
        const size = Math.max(9, Math.min(13, (x1 - x0) * T.s / 9)) * c.ratio / (c.ratio > 1 ? 1.15 : 1);
        lines.forEach((line, i) => {
          ctx.font = `${i ? '' : '600 '}${size}px system-ui, sans-serif`;
          ctx.fillStyle = i ? 'rgba(220,228,250,.8)' : '#ffffff';
          ctx.fillText(line, T.x((x0 + x1) / 2), T.y((y0 + y1) / 2) + (i - (lines.length - 1) / 2) * size * 1.25);
        });
      }
    },
    drones(c, T, opts = {}) {
      const ctx = c.ctx; const s = this.state; if (!s) return;
      for (const [name, d] of Object.entries(s.drones || {})) {
        const p = opts.navigation ? d.nav : d.truth || d.nav; if (!p) continue;
        const color = colorOf(this.world, name); const x = T.x(p[0]); const y = T.y(p[1]); const r = Math.max(5 * c.ratio, 0.28 * T.s);
        if (opts.trail && this.trails[name]) {
          ctx.strokeStyle = color; ctx.globalAlpha = 0.45; ctx.lineWidth = 1.5 * c.ratio; ctx.beginPath();
          this.trails[name].forEach(([tx, ty], i) => (i ? ctx.lineTo(T.x(tx), T.y(ty)) : ctx.moveTo(T.x(tx), T.y(ty)))); ctx.stroke(); ctx.globalAlpha = 1;
        }
        const yaw = p[3] || 0;
        if (opts.fov) {
          const len = 2.6 * T.s; ctx.fillStyle = color; ctx.globalAlpha = 0.13; ctx.beginPath(); ctx.moveTo(x, y);
          ctx.arc(x, y, len, -yaw - 0.6, -yaw + 0.6); ctx.closePath(); ctx.fill(); ctx.globalAlpha = 1;
        }
        if (name === this.selected) {
          ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 2.5 * c.ratio; ctx.beginPath(); ctx.arc(x, y, r * 2.1, 0, Math.PI * 2); ctx.stroke();
        }
        ctx.save(); ctx.translate(x, y); ctx.rotate(-yaw);
        ctx.fillStyle = color; ctx.strokeStyle = '#0a0d24'; ctx.lineWidth = 2 * c.ratio;
        ctx.beginPath(); ctx.moveTo(r * 1.3, 0); ctx.lineTo(-r, r * 0.85); ctx.lineTo(-r * 0.5, 0); ctx.lineTo(-r, -r * 0.85); ctx.closePath(); ctx.fill(); ctx.stroke();
        ctx.restore();
        if (d.state === 'lost') { ctx.strokeStyle = '#ff466e'; ctx.lineWidth = 2.5 * c.ratio; ctx.beginPath(); ctx.moveTo(x - r, y - r); ctx.lineTo(x + r, y + r); ctx.moveTo(x + r, y - r); ctx.lineTo(x - r, y + r); ctx.stroke(); }
        ctx.font = `700 ${11 * c.ratio}px ui-monospace, monospace`; ctx.fillStyle = color; ctx.textAlign = 'left'; ctx.textBaseline = 'bottom';
        ctx.fillText(name.replace('drone', 'D'), x + r + 3 * c.ratio, y - 2 * c.ratio);
      }
    },
    legend(panel, items, stat) {
      panel.legend.replaceChildren(...items.map(([color, text]) => h('span', {}, color ? h('i', {style: `background:${color}`}) : null, text)));
      panel.stat.replaceChildren(...(stat ? [h('span', {}, stat[0]), h('b', {}, stat[1])] : []));
    },

    // ---------- 1. Gazebo map ----------
    drawMap() {
      const c = this.canvasFor('map'); const w = this.world;
      if (!w) { this.showEmpty(c.panel, this.error ? '' : 'Waiting for the world…'); return; }
      this.showEmpty(c.panel, '');
      const T = this.topDown(c); const ctx = c.ctx;
      this.roomOutlines(c, T, (r) => (r.type.includes('corridor') ? '#2b3d6b' : '#24355f'));
      for (const b of w.boxes) {
        const wall = b[5] >= 2.0 && (b[3] - b[0] < 0.3 || b[4] - b[1] < 0.3);
        if (wall) continue;
        const lamp = b[2] >= 1.0;
        ctx.fillStyle = lamp ? 'rgba(255,209,102,.22)' : b[5] < 0.55 ? '#31477c' : b[5] < 1.1 ? '#3b5591' : '#5065a8';
        ctx.fillRect(T.x(b[0]), T.y(b[4]), (b[3] - b[0]) * T.s, (b[4] - b[1]) * T.s);
        if (lamp) { ctx.strokeStyle = 'rgba(255,209,102,.6)'; ctx.lineWidth = 1; ctx.strokeRect(T.x(b[0]), T.y(b[4]), (b[3] - b[0]) * T.s, (b[4] - b[1]) * T.s); }
      }
      this.walls(c, T, '#e6ebf7');
      this.labels(c, T, (r) => [r.label]);
      const found = ((this.state || {}).targets || {}).found || [];
      const matched = new Set(found.map((t) => t.matches).filter(Boolean));
      for (const t of w.targets || []) {
        const x = T.x(t.xy[0]); const y = T.y(t.xy[1]); const r = Math.max(4 * c.ratio, 0.18 * T.s);
        ctx.fillStyle = matched.has(t.name) ? '#3ee58c' : '#ff5a4e'; ctx.beginPath(); ctx.arc(x, y, r, 0, Math.PI * 2); ctx.fill();
        ctx.strokeStyle = matched.has(t.name) ? '#3ee58c' : 'rgba(255,90,78,.6)'; ctx.lineWidth = 1.5 * c.ratio; ctx.beginPath(); ctx.arc(x, y, r * 2, 0, Math.PI * 2); ctx.stroke();
      }
      for (const t of found) this.star(ctx, T.x(t.xy[0]), T.y(t.xy[1]), 7 * c.ratio, t.found_by ? colorOf(w, t.found_by) : '#ffd166');
      this.drones(c, T, {trail: true, fov: true});
      this.legend(c.panel, [['#3d8bff', 'Drone'], ['#3ee58c', 'Target (found)'], ['#ff5a4e', 'Target (not found)'], ['#ffd166', '★ Drone estimate']]);
    },
    star(ctx, x, y, r, color) {
      ctx.fillStyle = color; ctx.strokeStyle = '#0a0d24'; ctx.lineWidth = 1.5; ctx.beginPath();
      for (let i = 0; i < 10; i++) { const a = -Math.PI / 2 + (i * Math.PI) / 5; const rr = i % 2 ? r * 0.45 : r; ctx[i ? 'lineTo' : 'moveTo'](x + rr * Math.cos(a), y + rr * Math.sin(a)); }
      ctx.closePath(); ctx.fill(); ctx.stroke();
    },

    // ---------- 2. LiDAR OctoMap ----------
    orbitControls(canvas) {
      canvas.addEventListener('pointerdown', (e) => { this.orbit.drag = [e.clientX, e.clientY, this.orbit.yaw, this.orbit.pitch]; this.orbit.auto = false; canvas.setPointerCapture(e.pointerId); });
      canvas.addEventListener('pointermove', (e) => {
        const d = this.orbit.drag; if (!d) return;
        this.orbit.yaw = d[2] + (e.clientX - d[0]) * 0.01; this.orbit.pitch = Math.max(0.15, Math.min(1.5, d[3] + (e.clientY - d[1]) * 0.01)); this.dirtyOcto = true;
      });
      canvas.addEventListener('pointerup', () => { this.orbit.drag = null; });
      canvas.addEventListener('dblclick', () => { this.orbit.auto = true; });
    },
    drawOctomap() {
      this.octoDrawn = performance.now();
      const c = this.canvasFor('octomap', '#0c1222'); const o = this.octo; const w = this.world;
      if (!o || !o.n) { this.showEmpty(c.panel, 'Waiting for the OctoMap…'); return; }
      this.showEmpty(c.panel, '');
      if (!o.box) {        // frame what has been mapped so far, not the whole building
        let x0 = Infinity; let y0 = Infinity; let x1 = -Infinity; let y1 = -Infinity;
        for (let i = 0; i < o.n; i++) { x0 = Math.min(x0, o.xs[i]); x1 = Math.max(x1, o.xs[i]); y0 = Math.min(y0, o.ys[i]); y1 = Math.max(y1, o.ys[i]); }
        o.box = [x0 - 1, y0 - 1, x1 + 1, y1 + 1];
      }
      const b = o.box; const cx = (b[0] + b[2]) / 2; const cy = (b[1] + b[3]) / 2;
      const cyw = Math.cos(this.orbit.yaw); const syw = Math.sin(this.orbit.yaw); const sp = Math.sin(this.orbit.pitch); const cp = Math.cos(this.orbit.pitch);
      const span = Math.max(4, Math.hypot(b[2] - b[0], b[3] - b[1])); const s = Math.min(c.w, c.h * 1.25) / (span * 0.95);
      const px = (x, y) => (x - cx) * cyw - (y - cy) * syw; const py = (x, y) => (x - cx) * syw + (y - cy) * cyw;
      const X = (x, y) => c.w / 2 + px(x, y) * s; const Y = (x, y, z) => c.h * 0.55 - (py(x, y) * sp + (z - 1) * cp) * s;
      const ctx = c.ctx; const size = Math.max(1.2, Math.min(4, o.step * s * 1.1));
      const top = (w && w.ceiling_z) || 2.5; let bucket = -1;
      for (const i of o.order) {
        const k = Math.floor(Math.min(0.999, Math.max(0, o.zs[i] / top)) * 12);
        if (k !== bucket) { bucket = k; ctx.fillStyle = turbo(k / 11); }
        ctx.fillRect(X(o.xs[i], o.ys[i]) - size / 2, Y(o.xs[i], o.ys[i], o.zs[i]) - size / 2, size, size);
      }
      for (const [name, d] of Object.entries((this.state || {}).drones || {})) {
        const p = d.nav || d.truth; if (!p) continue;
        const x = X(p[0], p[1]); const y = Y(p[0], p[1], p[2]); const color = colorOf(w, name);
        ctx.strokeStyle = color; ctx.globalAlpha = 0.5; ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(X(p[0], p[1]), Y(p[0], p[1], 0)); ctx.stroke(); ctx.globalAlpha = 1;
        ctx.fillStyle = color; ctx.beginPath(); ctx.arc(x, y, 6 * c.ratio, 0, Math.PI * 2); ctx.fill();
        ctx.font = `700 ${11 * c.ratio}px ui-monospace, monospace`; ctx.textAlign = 'left'; ctx.fillText(name.replace('drone', 'D'), x + 8 * c.ratio, y);
      }
      this.legend(c.panel, [[turbo(0.05), 'Floor'], [turbo(0.45), '1 m'], [turbo(0.95), 'Ceiling'], [null, 'drag to turn']], ['Cells', o.n.toLocaleString()]);
    },

    // ---------- 3. Fan's search grid ----------
    drawGrid() {
      const explore = (this.state || {}).mode === 'explore';
      const head = this.parts.panels.grid.querySelector('.view-head');
      head.querySelector('b').textContent = 'Search Grid';
      head.querySelector('.who').textContent = explore ? 'What the drones have mapped and searched' : 'Room coverage and search progress';
      if (explore) { this.drawExplored(); return; }
      const c = this.canvasFor('grid'); const w = this.world;
      if (!w) { this.showEmpty(c.panel, 'Waiting for the world…'); return; }
      this.showEmpty(c.panel, '');
      const T = this.topDown(c); const ctx = c.ctx; const g = w.grid; const [nx, ny] = g.shape;
      const tasks = (this.state || {}).tasks || []; const byRoom = new Map(tasks.map((t) => [t.room, t]));
      const cell = g.step * T.s;
      for (let i = 0; i < nx; i++) {
        for (let j = 0; j < ny; j++) {
          const k = i * ny + j; const room = g.room[k]; if (room < 0) continue;
          const x = g.origin[0] + i * g.step; const y = g.origin[1] + j * g.step;
          if (g.occupied[k]) ctx.fillStyle = '#1b2847';
          else {
            const t = byRoom.get(room);
            if (!t) ctx.fillStyle = '#24355f';
            else if (t.status === 'completed') ctx.fillStyle = mix('#2f63d8', '#36b34a', Math.max(0.6, t.coverage || 0));
            else if (['failed', 'cancelled'].includes(t.status)) ctx.fillStyle = '#7a2a3a';
            else ctx.fillStyle = mix('#2f63d8', '#36b34a', t.coverage || 0);
          }
          ctx.fillRect(T.x(x) + 0.5, T.y(y + g.step) + 0.5, Math.max(1, cell - 1), Math.max(1, cell - 1));
        }
      }
      this.walls(c, T, '#e6ebf7');
      this.labels(c, T, (r) => { const t = byRoom.get(r.id); if (!t) return [r.label]; return [r.label, `${Math.round((t.coverage || 0) * 100)}% · ${t.views_done}/${t.views} views${t.status === 'completed' ? ' ✓' : ''}`]; });
      for (const [name, d] of Object.entries((this.state || {}).drones || {})) {     // where each drone is headed
        const t = tasks.find((task) => task.task === d.task); const r = t && w.regions.find((reg) => reg.id === t.room); const p = d.truth || d.nav;
        if (!r || !p) continue;
        ctx.setLineDash([4 * c.ratio, 4 * c.ratio]); ctx.strokeStyle = colorOf(w, name); ctx.lineWidth = 1.5 * c.ratio; ctx.beginPath();
        ctx.moveTo(T.x(p[0]), T.y(p[1])); ctx.lineTo(T.x((r.bounds[0][0] + r.bounds[1][0]) / 2), T.y((r.bounds[0][1] + r.bounds[1][1]) / 2)); ctx.stroke(); ctx.setLineDash([]);
        ctx.strokeRect(T.x(r.bounds[0][0]) + 2, T.y(r.bounds[1][1]) + 2, (r.bounds[1][0] - r.bounds[0][0]) * T.s - 4, (r.bounds[1][1] - r.bounds[0][1]) * T.s - 4);
      }
      this.drones(c, T, {});
      this.legend(c.panel, [['#36b34a', 'Searched'], ['#2f63d8', 'Unsearched'], ['#7a2a3a', 'Failed']],
        ['Coverage', `${Math.round((this.areaCoverage() || 0) * 100)}%`]);
    },

    // What the drones themselves know (exploration mode): their SLAM map, frontiers and the floor they searched.
    drawExplored() {
      const c = this.canvasFor('grid'); const e = this.explored; const s = this.state || {};
      if (!e || !e.shape) { this.showEmpty(c.panel, 'Waiting for the drones\' map…'); return; }
      this.showEmpty(c.panel, '');
      const T = this.topDown(c) || this.topDownOf(c, [e.origin[0], e.origin[1], e.origin[0] + e.shape[0] * e.res, e.origin[1] + e.shape[1] * e.res]);
      const ctx = c.ctx; const [nx, ny] = e.shape; const cell = Math.max(1, e.res * T.s);
      const colours = {1: '#2f63d8', 2: '#36b34a', 3: '#ffc83d', 4: '#e6ebf7'};
      for (let i = 0; i < nx; i++) {
        for (let j = 0; j < ny; j++) {
          const code = e.codes.charCodeAt(i * ny + j) - 48;
          if (!code) continue;
          ctx.fillStyle = colours[code];
          ctx.fillRect(T.x(e.origin[0] + i * e.res), T.y(e.origin[1] + (j + 1) * e.res), cell + 0.5, cell + 0.5);
        }
      }
      for (const t of s.tasks || []) {           // where each drone is going
        if (t.status !== 'running' || !t.xy || !t.uav) continue;
        const d = (s.drones || {})[t.uav]; const p = d && (d.truth || d.nav); const color = colorOf(this.world, t.uav);
        ctx.strokeStyle = color; ctx.lineWidth = 1.5 * c.ratio; ctx.setLineDash([4 * c.ratio, 4 * c.ratio]);
        if (p) { ctx.beginPath(); ctx.moveTo(T.x(p[0]), T.y(p[1])); ctx.lineTo(T.x(t.xy[0]), T.y(t.xy[1])); ctx.stroke(); }
        ctx.setLineDash([]); ctx.beginPath(); ctx.arc(T.x(t.xy[0]), T.y(t.xy[1]), 5 * c.ratio, 0, Math.PI * 2); ctx.stroke();
      }
      for (const t of (s.targets || {}).found || []) this.star(ctx, T.x(t.xy[0]), T.y(t.xy[1]), 7 * c.ratio, t.found_by ? colorOf(this.world, t.found_by) : '#ffd166');
      this.drones(c, T, {});
      const ex = s.explore || {};
      this.legend(c.panel, [['#36b34a', 'Searched'], ['#2f63d8', 'Unsearched'], ['#ffc83d', 'Frontier (unexplored edge)'], ['#e6ebf7', 'Obstacle']],
        ['Frontiers', String(s.frontiers ?? '—')]);
    },
    topDownOf(c, b) {
      const pad = 10 * c.ratio; const s = Math.min((c.w - 2 * pad) / (b[2] - b[0]), (c.h - 2 * pad) / (b[3] - b[1]));
      const ox = (c.w - s * (b[2] - b[0])) / 2; const oy = (c.h - s * (b[3] - b[1])) / 2;
      return {s, x: (x) => ox + (x - b[0]) * s, y: (y) => c.h - oy - (y - b[1]) * s};
    },

    // ---------- 4. James's risk zones ----------
    // Exploration mission: the risk zones mission control builds from the drones' own map (exploration.ExploreMap.risk)
    guidedMapBounds(map, state) {
      let left = Infinity; let bottom = Infinity; let right = -Infinity; let top = -Infinity;
      const include = (x, y, size = 0) => {
        left = Math.min(left, x); bottom = Math.min(bottom, y);
        right = Math.max(right, x + size); top = Math.max(top, y + size);
      };
      const ny = map.shape[1];
      for (let i = 0; i < map.codes.length; i++) {
        if (map.codes[i] > '0') include(map.origin[0] + Math.floor(i / ny) * map.res,
          map.origin[1] + i % ny * map.res, map.res);
      }
      for (const drone of Object.values(state.drones || {})) {
        if (drone.nav) include(drone.nav[0], drone.nav[1]);
      }
      return Number.isFinite(left) ? [left - 1, bottom - 1, right + 1, top + 1] : null;
    },
    drawRiskMap() {
      const c = this.canvasFor('risk'); const e = this.explored; const s = this.state || {};
      const panel = c.panel;
      panel.sub.textContent = 'Built from the drones\u2019 map: where to fly slower, lower or higher';
      if (!e || !e.shape || !e.risk) { this.showEmpty(panel, 'Waiting for the drones\u2019 map…'); return; }
      this.showEmpty(panel, '');
      const [nx, ny] = e.shape;
      const bounds = [e.origin[0], e.origin[1], e.origin[0] + nx * e.res, e.origin[1] + ny * e.res];
      const T = this.guided
        ? this.topDownOf(c, this.guidedMapBounds(e, s) || bounds)
        : this.topDown(c) || this.topDownOf(c, bounds);
      const ctx = c.ctx; const cell = Math.max(1, e.res * T.s);
      const base = {1: '#2b4277', 2: '#2b4277', 3: '#2b4277', 4: '#e6ebf7'};
      for (let i = 0; i < nx; i++) {
        for (let j = 0; j < ny; j++) {
          const k = i * ny + j; const code = e.codes.charCodeAt(k) - 48; if (!code) continue;
          const lvl = e.risk.charCodeAt(k) - 48;
          ctx.fillStyle = code === 4 ? base[4] : lvl ? RISK_FILL[lvl] : base[code];
          ctx.fillRect(T.x(e.origin[0] + i * e.res), T.y(e.origin[1] + (j + 1) * e.res), cell + 0.5, cell + 0.5);
        }
      }
      for (const [x, y] of e.incidents || []) {
        const px = T.x(x); const py = T.y(y); const k = 7 * c.ratio;
        ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 3 * c.ratio; ctx.beginPath(); ctx.moveTo(px - k, py - k); ctx.lineTo(px + k, py + k); ctx.moveTo(px + k, py - k); ctx.lineTo(px - k, py + k); ctx.stroke();
      }
      this.drones(c, T, {navigation: this.guided});
      const r = s.risk || {};
      this.legend(panel, [[RISK_FILL[3], 'High: doorways, crash sites'], [RISK_FILL[2], 'Medium: tight, cluttered, map edge'],
        [RISK_FILL[1], 'Low: furniture below, hanging objects']], ['Zones', String(r.zones ?? '—')]);
    },
    drawRisk() {
      if ((this.state || {}).mode === 'explore') { this.drawRiskMap(); return; }
      this.parts.panels.risk.sub.textContent = 'Areas, hazards and restrictions';
      const c = this.canvasFor('risk'); const w = this.world;
      if (!w) { this.showEmpty(c.panel, 'Waiting for the world…'); return; }
      this.showEmpty(c.panel, '');
      const T = this.topDown(c); const ctx = c.ctx; const s = this.state || {};
      const hazards = s.hazards || {}; const revealed = new Set((s.revealed || []).map(Number));
      this.roomOutlines(c, T, (r) => { const lvl = hazards[String(r.id)]; return lvl && revealed.has(r.id) ? HAZARD[Math.min(3, lvl)] : revealed.has(r.id) ? '#2b4277' : '#1f2d52'; });
      for (const r of w.regions) {
        const lvl = hazards[String(r.id)]; if (!lvl) continue;
        const [[x0, y0], [x1, y1]] = r.bounds;
        ctx.strokeStyle = HAZARD_LINE[Math.min(3, lvl)]; ctx.lineWidth = 2 * c.ratio;
        if (!revealed.has(r.id)) ctx.setLineDash([6 * c.ratio, 5 * c.ratio]);
        ctx.strokeRect(T.x(x0) + 3, T.y(y1) + 3, (x1 - x0) * T.s - 6, (y1 - y0) * T.s - 6); ctx.setLineDash([]);
      }
      this.walls(c, T, '#e6ebf7');
      this.labels(c, T, (r) => { const lvl = hazards[String(r.id)]; return [r.label, lvl ? `hazard ${lvl}${revealed.has(r.id) ? '' : ' · not yet seen'}` : revealed.has(r.id) ? 'clear' : 'unexplored']; });
      for (const inc of s.incidents || []) {
        const r = w.regions.find((reg) => reg.id === inc.room); if (!r) continue;
        const x = T.x((r.bounds[0][0] + r.bounds[1][0]) / 2); const y = T.y(r.bounds[0][1]) - 14 * c.ratio; const k = 7 * c.ratio;
        ctx.strokeStyle = '#ff466e'; ctx.lineWidth = 3 * c.ratio; ctx.beginPath(); ctx.moveTo(x - k, y - k); ctx.lineTo(x + k, y + k); ctx.moveTo(x + k, y - k); ctx.lineTo(x - k, y + k); ctx.stroke();
      }
      this.drones(c, T, {});
      this.legend(c.panel, [[HAZARD_LINE[3], 'High risk'], [HAZARD_LINE[2], 'Medium risk'], [HAZARD_LINE[1], 'Low risk'], ['#2b4277', 'Explored, clear'], ['#1f2d52', 'Unexplored']], ['Incidents', String((s.incidents || []).length)]);
    },

    // ---------- 5. Drone cameras ----------
    drawCams() {
      const panel = this.parts.panels.cams; const s = this.state || {};
      const names = this.droneNames();
      this.showEmpty(panel, names.length ? '' : 'Waiting for the cameras…');
      let boxes = 0;
      for (const name of names) {
        const tile = this.camTile(name); const d = (s.drones || {})[name] || {};
        tile.el.classList.toggle('selected', this.selected === name);
        tile.tag.textContent = `${droneName(name)}${d.room_label ? ` · ${titleCase(d.room_label)}` : ''}`;
        const det = (s.detections || {})[name];
        boxes += det && det.boxes ? det.boxes.length : 0;
        tile.yolo.textContent = det ? `YOLO ${(det.boxes || []).length}` : (this.source && this.source.detector === false ? 'YOLO off' : 'YOLO —');
        tile.yolo.title = det ? `${(det.boxes || []).length} detections in the last frame, ${det.infer_ms || '?'} ms per frame` : '';
        const holder = tile.canvas.parentElement.getBoundingClientRect(); const ratio = window.devicePixelRatio || 1;
        const cv = tile.canvas; const cw = Math.max(1, Math.round(holder.width * ratio)); const ch = Math.max(1, Math.round(holder.height * ratio));
        if (cv.width !== cw || cv.height !== ch) { cv.width = cw; cv.height = ch; }
        const ctx = cv.getContext('2d'); ctx.clearRect(0, 0, cw, ch);
        if (!det || !det.boxes || !det.boxes.length || !det.w) continue;
        const iw = tile.img.naturalWidth || det.w; const ih = tile.img.naturalHeight || det.h;
        const k = Math.max(cw / iw, ch / ih); const ox = (cw - iw * k) / 2; const oy = (ch - ih * k) / 2; const sx = (iw / det.w) * k; const sy = (ih / det.h) * k;
        for (const b of det.boxes) {
          ctx.strokeStyle = '#ffd166'; ctx.lineWidth = 2.5 * ratio; ctx.strokeRect(ox + b.x1 * sx, oy + b.y1 * sy, (b.x2 - b.x1) * sx, (b.y2 - b.y1) * sy);
          ctx.fillStyle = '#ffd166'; ctx.font = `700 ${11 * ratio}px ui-monospace, monospace`; ctx.textBaseline = 'bottom';
          ctx.fillText(`target ${(b.confidence || 0).toFixed(2)}`, ox + b.x1 * sx, oy + b.y1 * sy - 2);
        }
      }
      this.legend(panel, [['#ffd166', 'YOLO target box'], [null, 'click a camera to highlight its drone']], ['Boxes', String(boxes)]);
    },
  };

  root.MCLive = Live;
})(window);
