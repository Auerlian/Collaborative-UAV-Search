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
  const COLORS = ['#86a6c4', '#d5ad6c', '#8eb6a1', '#ff5d8f', '#9b5de5'];
  const INK = ['#24466b', '#805215', '#2c624e', '#914b6b', '#644e91'];
  const FLIGHT_HEIGHT_CAP_M = 1.2; // MAX_CLIMB_ALTITUDE_M in the PX4 navigator
  const HAZARD = {1: 'rgba(255, 209, 102, 0.30)', 2: 'rgba(255, 140, 60, 0.42)', 3: 'rgba(255, 70, 110, 0.55)'};
  const HAZARD_LINE = {1: '#ffd166', 2: '#ff8c3c', 3: '#ff466e'};
  const RISK_FILL = {1: '#d9b44a', 2: '#e8833a', 3: '#e8463f'};       // mapped risk zones: low, medium, high
  const SPEEDS = [1, 2, 4, 8, 16];
  const POLL_MS = 250;
  const TRAIL = 160;
  const VIEWS = [
    {id: 'map', title: 'Gazebo Map', who: 'Simulated environment and drone positions'},
    {id: 'octomap', title: 'LiDAR Octomap', who: 'SLAM map (occupied cells)'},
    {id: 'roles', title: 'Roles Over Time', who: 'Work left, explore share and the roles held'},
    {id: 'risk', title: 'Risk Zones', who: 'Areas, hazards and restrictions'},
    {id: 'grid', title: 'Search Grid', who: 'Room coverage and search progress'},
    {id: 'tasks', title: 'Task Map', who: 'Every task on the drones\u2019 map'},
  ];
  // Drones are coloured by their role everywhere (cards, maps, log); the task kinds use the same hues.
  const ROLE_COLOR = {explorer: '#2a78d6', standard: '#1baf7a', searcher: '#eb6834'};
  const ROLE_INK = {explorer: '#1b5aa6', standard: '#0f7d57', searcher: '#b24a1c'};
  const ROLE_NAMES = ['explorer', 'standard', 'searcher'];
  const ROLE_JOB = {explorer: 'Explore frontiers', standard: 'Explore or search, whichever is best', searcher: 'Search seen floor'};
  const KIND = {explore: ['#2a78d6', 'Explore'], search: ['#eb6834', 'Search'], confirm: ['#1baf7a', 'Confirm'], check: ['#6250d6', 'Check']};
  const SHARE_LEAN = 0.3;    // explore_runner.ROLE_LEAN: a standard drone specialises below 0.2 and above 0.8
  const ACTIONS = {
    launch: {label: 'Launch', icon: '▶', tone: 'go', about: 'Take off again. Only for a drone on the ground (sent home earlier), not a crashed one.'},
    home: {label: 'Home', icon: '⌂', tone: 'quiet', about: 'Fly back to base and land; the others carry on without it.'},
    crash: {label: 'Crash', icon: '⚠', tone: 'bad', about: 'Cut its power in flight. The fleet has to notice the crash on its own.',
      confirm: 'Cut this drone\u2019s power in flight? It will fall and crash, and is not relaunched.'},
    kidnap: {label: 'Kidnap', icon: '⇄', tone: 'bad', about: 'Move it in Gazebo to a clear spot in another room, to test how SLAM relocalises.',
      confirm: 'Move this drone to another room in Gazebo (a relocalisation test)?'},
  };
  const fmtClock = (s) => {
    if (s === null || s === undefined || !Number.isFinite(Number(s))) return '--:--';
    const t = Math.max(0, Number(s)); const m = Math.floor(t / 60);
    return `${String(m).padStart(2, '0')}:${String(Math.floor(t % 60)).padStart(2, '0')}`;
  };
  const readable = (text) => titleCase(String(text).replace(/\bdrone(\d+)\b/g, 'Drone $1').replace(/\bm\^2\b/g, 'm²'));
  const droneName = (name) => (name ? `Drone ${String(name).replace(/\D/g, '')}` : '');
  const titleCase = (text) => (text ? String(text).charAt(0).toUpperCase() + String(text).slice(1) : '');
  const droneIndex = (world, name) => Math.max(0, (world?.drones || []).indexOf(name)) % COLORS.length;
  const roleOf = (name) => (Live.state && Live.state.drones && Live.state.drones[name] || {}).role;
  const colorOf = (world, name) => ROLE_COLOR[roleOf(name)] || COLORS[droneIndex(world, name)];
  const droneInk = (world, name) => ROLE_INK[roleOf(name)] || INK[droneIndex(world, name)];
  const passageWait = (text) => /^(drone\d+): waiting for (drone\d+) to clear (?:the route|a passage too narrow to pass in)$/.exec(text);
  const measure = (value, unit) => Number.isFinite(value) ? `${value.toFixed(2)} ${unit}` : '—';
  const heading = (title, subtitle, {home = false} = {}) => h('header', {class: `replay-heading${home ? ' replay-heading-home' : ''}`},
    home ? null : h('a', {class: 'mc-btn replay-back', href: '#/home'}, '← Back to Home'),
    h('div', {class: 'replay-heading-title'}, title, h('div', {}, subtitle)),
    h('div', {class: 'replay-brand'}, h('img', {src: 'dashboard_assets/uob-logo.svg', alt: 'University of Birmingham'}),
      h('div', {}, h('strong', {}, 'Group 4'), h('span', {}, 'Intelligent Robotics'), h('span', {}, 'Final Project'))));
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
    history: [], firstFlying: {}, backfilled: false, droneView: null, droneLog: null, liveId: null,

    heading,

    // A recorded passage wait is evidence of coordination; avoid substituting a
    // fixture, a known-floor-plan run or an optimiser replay for the final sim.
    mountCoordination() {
      if (this.mounted && !this.guided) this.unmount();
      const p = this.guidedParts || (this.guidedParts = {
        status: h('p', {role: 'status'}),
        selector: h('select', {class: 'mc-select', 'aria-label': 'Choose a saved mission for the coordination demo',
          onchange: (e) => this.loadCoordination(this.guidedParts, e.target.value)}),
        chapters: h('div', {class: 'chips', 'aria-label': 'Recorded route waits'}),
      });
      if (!this.guided) {
        this.guided = true;
        this.guidedRecording = null;
        this.loadCoordination(p);
      }
      const record = this.guidedRecording;
      if (record) {
        const replay = this.mount(record.run);
        this.parts.passageList.lastChild.replaceChildren(p.selector, p.status, p.chapters);
        this.parts.fullReplay.href = `#/live/${encodeURIComponent(record.run)}`;
        return replay;
      }
      return h('section', {class: 'coord-intro mc-card'}, p.selector, p.status,
        h('a', {class: 'mc-btn', href: '#/demo/combined'}, 'Final mission setup'));
    },
    async loadCoordination(parts, selectedRun = null) {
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
        parts.selector.replaceChildren(h('option', {value: ''}, 'Choose a saved mission'),
          ...runs.map((r) => h('option', {value: r.run}, r.name || r.run)));
        parts.selector.value = selectedRun || '';
        for (const recording of runs.filter((r) => !selectedRun || r.run === selectedRun)) {
          const {run} = recording;
          const q = `?run=${encodeURIComponent(run)}`;
          const [index, log] = await Promise.all(['/index', '/log'].map(async (path) => (await read('/api/live' + path + q)).json()));
          const waits = (log.notes || []).filter((n) => Number.isFinite(n.t) &&
            passageWait(n.note));
          if (!index.explore?.length || !waits.length) continue;
          const frames = this.parseFrames(await (await read('/api/live/frames' + q)).text());
          const chapters = waits.flatMap((note) => {
            const frame = frames.find((f) => f.mission_t >= note.t && f.mission_t <= note.t + 1 &&
              f.mode === 'explore' && Object.keys(f.drones || {}).length === 3);
            if (!frame || !index.explore.some((ms) => ms <= Math.round(frame.sim_t * 1000))) return [];
            const [, waits, leads] = passageWait(note.note);
            if (!frame.drones[waits]?.nav || !frame.drones[leads]?.nav) return [];
            return [{t: frame.sim_t, missionTime: note.t, waits, leads}];
          });
          if (!chapters.length) continue;
          if (request.signal.aborted) return;
          const firstMs = this.atOrBefore(index.explore, Math.round(chapters[0].t * 1000));
          const risk = await (await read(`/api/live/explore${q}&ms=${firstMs}`)).json();
          if (!risk.shape || !risk.risk) continue;
          if (request.signal.aborted) return;
          this.guidedRecording = {run, name: recording.name, index, frames, chapters, risk, firstMs};
          parts.selector.value = run;
          parts.status.textContent = 'Recorded final simulation · select a wait to inspect the recorded positions.';
          parts.chapters.replaceChildren(...chapters.map((chapter) =>
            h('button', {class: 'passage-choice', type: 'button', 'aria-pressed': 'false', onclick: () => this.jumpToPassage(chapter)},
              fmtClock(Math.round(chapter.missionTime)), ' · ', `${droneName(chapter.waits)} waits for ${droneName(chapter.leads)}`)));
          root.MCApp.render();
          return;
        }
        this.guidedRecording = null;
        parts.status.textContent = selectedRun
          ? 'This mission does not contain the recorded map and route waits needed for this demo. Choose another mission.'
          : 'No saved three-drone exploration replay contains both a risk map and a recorded route wait.';
        root.MCApp.render();
      } catch (error) {
        if (!request.signal.aborted) parts.status.textContent = `Could not check final-mission recordings (${error.message}).`;
      }
    },
    jumpToPassage(chapter) {
      if (!this.frames.length) return;
      this.playing = false;
      this.selected = chapter.waits;
      for (const [index, button] of Array.from(this.guidedParts.chapters.children).entries()) {
        button.setAttribute('aria-pressed', String(this.guidedRecording.chapters[index] === chapter));
      }
      this.seek(chapter.t, true);
    },
    parseFrames(text) {
      return text.split('\n').filter((line) => line.trim()).map((line) => {
        try { return JSON.parse(line); } catch (error) { return null; }
      }).filter((frame) => frame && Number.isFinite(frame.sim_t));
    },
    // Recordings made before the recorder kept the mission's last moment end one step early: the last target is
    // confirmed as the mission ends, and that state (state.json) was never written as a frame, so a 3/3 replay
    // ended on 2/3. The run's final state is added as its last frame when it is later and differs.
    async addFinalState(q) {
      const last = this.frames[this.frames.length - 1];
      if (!last) return;
      try {
        const r = await fetch(`/api/live${q}`, {cache: 'no-store'});
        const state = r.ok ? (await r.json()).state : null;
        const confirmed = (s) => ((s.targets && s.targets.found) || []).filter((t) => t && t.confirmed).length;
        if (state && Number.isFinite(state.sim_t) && state.sim_t > last.sim_t && state.run_id === last.run_id &&
          (state.finished !== last.finished || confirmed(state) !== confirmed(last))) this.frames.push(state);
      } catch (error) { /* the recording plays without it */ }
    },

    // ---------- Lifecycle ----------
    mount(run, drone = null) {
      if (!this.el) this.build();
      if (!this.guided) document.body.classList.add('live-mode');
      const fresh = run !== this.run || !this.mounted;
      this.mounted = true;
      this.showDrone(this.guided ? null : drone);
      if (fresh) {
        this.reset(run);
        if (run) this.loadRecording(run); else this.poll();
      }
      this.el.classList.toggle('guided-replay', !!this.guided);
      this.el.classList.toggle('recorded-replay', !!run);
      if (!this.raf) this.raf = requestAnimationFrame((t) => this.frame(t));
      if (!this.guided) this.listRecordings();
      return this.el;
    },
    unmount() {
      this.parts?.cameraDialog.close();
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
      this.parts.cameraDialog.close();
      this.parts.camTiles = {};
      this.selected = null;
      this.toggleFocus(null);
      this.parts.droneList.replaceChildren();
      this.parts.droneCards = {};
      this.history = []; this.firstFlying = {}; this.backfilled = false; this.droneLog = null; this.liveId = null;
      this.fullLogData = null;
      if (this.logOpen) this.openLog(true);
      this.dirty = true;
    },

    // ---------- Data: live ----------
    clearLiveRun() {
      // Run-specific layers and histories must never be carried over to the next mission.
      Object.assign(this, {world: null, state: null, octo: null, octoVersion: -1, octoKey: null,
        explored: null, exploreKey: null, exploreAt: 0, trails: {}, camKeys: {}, counts: null,
        freeCells: null, history: [], firstFlying: {}, backfilled: false, droneLog: null,
        fullLogData: null, selected: null, lastToastT: null});
      this.octoCache.clear();
      if (this.parts?.droneList) this.parts.droneList.replaceChildren();
      if (this.parts) { this.parts.droneCards = {}; this.parts.camTiles = {}; }
      this.dirty = true;
    },
    async poll() {
      clearTimeout(this.pollTimer);
      if (!this.mounted) return;
      try {
        const r = await fetch('/api/live', {cache: 'no-store'});
        if (!this.mounted || this.run) return;
        if (r.status === 404) {
          if (this.liveId !== null) this.clearLiveRun();
          this.liveId = null; this.source = null; this.state = null; this.error = 'none';
        }
        else if (!r.ok) throw new Error(`HTTP ${r.status}`);
        else {
          const data = await r.json();
          if (!this.mounted || this.run) return;
          const id = data.source?.run || data.source?.launch || null;
          if (id !== this.liveId) { this.clearLiveRun(); this.liveId = id; }
          this.source = data.source; this.error = null;
          const q = data.source?.run ? `?run=${encodeURIComponent(data.source.run)}` : '';
          const current = () => this.mounted && !this.run && this.liveId === id;
          if (data.state && (!data.state.run_id || data.state.run_id === data.source?.run)) this.applyState(data.state, true);
          if (this.state && !this.backfilled) {
            this.backfilled = true;
            try {
              const f = await fetch(`/api/live/frames${q}`, {cache: 'no-store'});
              if (!current()) return;
              if (f.ok) {
                const frames = await f.text(); if (!current()) return;
                const past = this.historyFromFrames(this.parseFrames(frames));
                this.history = [...past, ...this.history.filter((x) => !past.length || x.t > past[past.length - 1].t)];
              }
            } catch (error) { /* the chart fills from now on */ }
          }
          if (!this.world) { await this.loadWorld(q, id); if (!current()) return; }
          if (this.state && this.state.octomap_version !== this.octoVersion) {
            const o = await fetch(`/api/live/octomap${q}`, {cache: 'no-store'});
            if (!current()) return;
            if (o.ok) { const octo = await o.json(); if (!current()) return; this.setOctomap(octo); this.octoVersion = this.state.octomap_version; }
          }
          if (this.state) this.updateCams(this.state.cameras || {}, (d, t) => `/api/live/cam/${d}${q}${q ? '&' : '?'}v=${t}`);
          if (this.state && this.state.mode === 'explore' && Date.now() - (this.exploreAt || 0) > 1500) {
            this.exploreAt = Date.now();
            const e = await fetch(`/api/live/explore${q}`, {cache: 'no-store'});
            if (!current()) return;
            if (e.ok) { const explored = await e.json(); if (!current()) return; this.explored = explored; this.dirty = true; }
          }
        }
      } catch (error) { if (this.mounted && !this.run) this.error = error.message; }
      this.dirty = true;
      if (!this.run && this.mounted) this.pollTimer = setTimeout(() => this.poll(), POLL_MS);
    },
    async loadWorld(query, liveId = null) {
      try {
        const r = await fetch(`/api/live/world${query}`, {cache: 'no-store'});
        const world = r.ok ? await r.json() : null;
        if (world && (liveId === null || (this.mounted && !this.run && this.liveId === liveId))) { this.world = world; this.dirty = true; }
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
          await this.addFinalState(q);
        }
        if (!guided) await this.loadWorld(q);
        if (!this.mounted || this.run !== run || !!this.guided !== !!guided) return;
        if (!this.frames.length) throw new Error('The recording is empty.');
        this.t0 = this.frames[0].sim_t; this.t1 = this.frames[this.frames.length - 1].sim_t;
        this.history = this.historyFromFrames(this.frames);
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
      if (!this.run && forward) this.addHistory(state);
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
      else if (this.dirtyOcto && this.parts.panels.octomap.getClientRects().length && (now - (this.octoDrawn || 0)) > 90) { this.drawOctomap(); this.dirtyOcto = false; }
    },

    // ---------- DOM ----------
    // Layout (one screen, nothing scrolls on a desktop): a header, the mission strip (status, clock, the four
    // numbers, controls), then the drones, targets and log on the left, the four map views in the middle and the
    // drone cameras on the right.
    build() {
      const p = this.parts = {};
      p.toasts = h('div', {class: 'toast-zone', 'aria-live': 'polite'});
      p.headingTitle = h('h1', {}, 'Final Mission');
      const top = heading(p.headingTitle, 'Collaborative Searching');
      // Mission strip
      p.badge = h('span', {class: 'live-badge'}, h('i', {}), 'LIVE');
      p.runLine = h('span', {class: 'run-line'}, '');
      const stat = (icon, label) => { const value = h('b', {}, '—'); const name = h('span', {}, label);
        return {el: h('div', {class: 'stat'}, h('div', {}, name, value)), value, name}; };
      p.stats = {time: stat('◷', 'Mission Time'), area: stat('◫', 'Area Explored'), targets: stat('◎', 'Targets Found'), risks: stat('⚠', 'Risks Detected')};
      p.pause = h('button', {class: 'mc-btn', type: 'button', onclick: () => this.togglePause()}, '❚❚ Pause');
      p.stop = h('button', {class: 'mc-btn danger', type: 'button', onclick: () => this.stopMission()}, '■ Stop');
      p.recSelect = h('select', {class: 'mc-select', 'aria-label': 'Replay a recorded mission', onchange: () => { const v = p.recSelect.value; root.MCApp.go(v ? `#/live/${encodeURIComponent(v)}` : '#/live'); }});
      const strip = h('section', {class: 'mc-strip'},
        h('div', {class: 'strip-id'}, p.badge, p.runLine),
        h('div', {class: 'strip-stats'}, Object.values(p.stats).map((x) => x.el)),
        h('div', {class: 'strip-actions'}, p.pause, p.stop, p.recSelect,
          h('a', {class: 'mc-btn primary', href: '#/demo/combined'}, '⚙ Mission Settings')));
      // Left column
      p.droneList = h('div', {class: 'drone-list'});
      p.droneCards = {};
      p.tFound = h('b', {}, '—'); p.tBar = h('i', {});
      p.log = h('ol', {class: 'log'});
      p.passageList = h('section', {class: 'mc-card passage-list'}, h('h2', {}, 'Route waits'), h('div', {}));
      p.passageReason = h('p', {class: 'mc-card passage-reason'}, h('span', {}, 'Reported reason'), h('strong', {}, 'Potential route conflict; inspect the recording'));
      // Fleet (one card per drone, with its camera) and the Mission Log; the targets count is in the strip.
      const left = h('aside', {class: 'mc-col'}, p.passageList, p.passageReason,
        h('section', {class: 'mc-card fleet-panel'}, h('h2', {}, 'Fleet'), p.droneList),
        h('section', {class: 'mc-card log-card'}, h('h2', {}, 'Mission Log', h('span', {class: 'grow'}),
          h('button', {class: 'expand', type: 'button', title: 'Show the whole mission log', 'aria-label': 'Show the whole mission log',
            onclick: () => this.openLog(true)}, 'Full log')), p.log));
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
          h('div', {class: 'view-head'}, h('div', {class: 'vtitle'}, title, sub), h('span', {class: 'grow'}),
            h('button', {type: 'button', title: 'Enlarge this view', 'aria-label': `Enlarge ${v.title}`, onclick: () => this.toggleFocus(v.id)}, '⤢')),
          body, h('div', {class: 'view-foot'}, legend, stat2), empty);
        const canvas = h('canvas', {role: 'img', 'aria-label': v.title}); body.append(canvas); panel.canvas = canvas;
        Object.assign(panel, {legend, stat: stat2, empty, titleEl: title, sub});   // not .title: that is the tooltip
        p.panels[v.id] = panel; p.views.append(panel);
      }
      p.camTiles = {};
      this.orbitControls(p.panels.octomap.canvas);
      // Replay bar
      p.play = h('button', {class: 'mc-btn', type: 'button', onclick: () => { if (this.t >= this.t1) this.seek(this.t0, true); this.playing = !this.playing; this.lastTick = 0; this.dirty = true; }}, 'Play');
      p.seek = h('input', {type: 'range', min: '0', max: '1', step: '0.1', 'aria-label': 'Replay time',
        // the range's 0.1 s steps count from the start, so its end can stop short of the last frame: the end is the end
        oninput: () => { let t = Number(p.seek.value); if (t > this.t1 - 0.1) t = this.t1; this.seek(t, t < this.t); }});
      p.speedBtns = SPEEDS.map((sp) => h('button', {class: 'mc-btn small', type: 'button', 'aria-pressed': String(sp === this.speed),
        onclick: () => this.setSpeed(sp)}, `${sp}×`));
      p.time = h('output', {}, '');
      p.replayName = h('strong', {class: 'guided-run-name'});
      p.fullReplay = h('a', {class: 'guided-full-replay'}, 'Open full replay');
      p.speedSelect = h('select', {class: 'mc-select guided-speed', 'aria-label': 'Replay speed', onchange: (e) => this.setSpeed(Number(e.target.value))},
        SPEEDS.map((speed) => h('option', {value: speed}, `${speed}×`)));
      p.transport = h('div', {class: 'transport-bar', hidden: true}, p.replayName, p.play, h('b', {class: 'replay-tag'}, 'Replay speed'),
        h('div', {class: 'speeds', role: 'group', 'aria-label': 'Replay speed'}, p.speedBtns), p.speedSelect, p.seek, p.time, p.fullReplay);
      p.cameraTitle = h('h2', {id: 'mc-camera-title'});
      p.cameraImage = h('img', {alt: ''});
      p.cameraCanvas = h('canvas', {'aria-hidden': 'true'});
      p.cameraDialog = h('dialog', {class: 'mc-camera-dialog', 'aria-labelledby': 'mc-camera-title',
        onclose: () => { this.expandedCamera = null; }},
        h('header', {}, p.cameraTitle, h('button', {class: 'mc-btn', type: 'button', onclick: () => p.cameraDialog.close()}, 'Close')),
        h('div', {class: 'mc-expanded-frame'}, p.cameraImage, p.cameraCanvas));
      p.cameraImage.addEventListener('load', () => { this.dirty = true; });
      p.notice = h('div', {class: 'notice info', hidden: true});
      p.body = h('div', {class: 'mc-body'}, left, p.views);
      p.dronePage = this.buildDronePage();
      this.el = h('div', {class: 'mc'}, p.toasts, top, strip, p.transport, p.notice, p.body, p.dronePage, p.logPanel, p.cameraDialog);
      window.addEventListener('resize', () => { this.dirty = true; });
    },
    setSpeed(speed) {
      this.speed = speed;
      this.parts.speedSelect.value = String(speed);
      this.parts.speedBtns.forEach((button, i) => button.setAttribute('aria-pressed', String(SPEEDS[i] === speed)));
    },
    // The camera of each drone lives in its Fleet card (a thumbnail; click it to see it large).
    camTile(drone) {
      const c = this.droneCard(drone);
      return (this.parts.camTiles[drone] = c.cam);
    },
    openCamera(drone) {
      const p = this.parts;
      this.expandedCamera = drone;
      p.cameraTitle.textContent = `${droneName(drone)} camera`;
      p.cameraImage.alt = p.cameraTitle.textContent;
      p.cameraImage.src = p.camTiles[drone].img.src;
      p.cameraDialog.showModal();
      this.dirty = true;
    },
    droneCard(name) {
      const p = this.parts;
      if (p.droneCards[name]) return p.droneCards[name];
      const role = h('span', {class: 'drone-role'});
      const task = h('strong', {class: 'drone-task'});
      const meta = h('span', {class: 'drone-meta'});
      const metrics = ['Speed', 'Height', 'Req. speed', 'Max height'].map((label) => ({label, value: h('b', {}, '—')}));
      const img = h('img', {alt: `${droneName(name)} camera`});
      const canvas = h('canvas', {'aria-hidden': 'true'});
      const expand = h('button', {class: 'drone-thumb', type: 'button', title: `Show ${droneName(name)}'s camera`,
        'aria-label': `Show ${droneName(name)}'s camera`, disabled: true,
        onclick: (e) => { e.stopPropagation(); this.openCamera(name); }}, h('div', {class: 'cam-img'}, img, canvas));
      img.addEventListener('load', () => { expand.disabled = false; this.dirty = true; });
      img.addEventListener('error', () => { expand.disabled = true; });
      const open = h('a', {class: 'drone-open', href: this.droneHref(name), title: `Open ${droneName(name)}`,
        'aria-label': `Open ${droneName(name)}`, onclick: (e) => e.stopPropagation()}, '↗');
      const el = h('div', {class: 'drone-card', role: 'button', tabindex: '0', 'aria-pressed': 'false',
        style: `--c:${droneInk(this.world, name)}`,
        onclick: () => this.selectDrone(this.selected === name ? null : name),
        onkeydown: (e) => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); this.selectDrone(this.selected === name ? null : name); } }},
        h('span', {class: 'drone-heading'}, h('b', {}, droneName(name)), role, h('span', {class: 'grow'}), open),
        h('div', {class: 'drone-body'},
          h('div', {class: 'drone-text'}, task, meta,
            h('span', {class: 'drone-metrics'}, metrics.map(({label, value}) => h('span', {}, h('small', {}, label), value)))),
          expand));
      p.droneList.append(el);
      return (p.droneCards[name] = {el, role, task, meta, metrics, open, cam: {el: expand, img, canvas, expand, tag: role}});
    },
    droneHref(name) {
      return this.run ? `#/live/${encodeURIComponent(this.run)}/drone/${encodeURIComponent(name)}` : `#/live/drone/${encodeURIComponent(name)}`;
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
      p.headingTitle.textContent = live ? 'Final Mission' : 'Final Mission Replay';
      // Connection failures are shown in the mission notice.
      const runId = (s && s.run_id) || (src && src.run) || this.run;
      const named = this.nameOf(runId);
      const n = this.droneNames().length;
      p.runLine.textContent = [named.name ? `${named.name} · ${named.when}` : runId, `Multi-UAV building search${n ? ` (${n} drones)` : ''}`].filter(Boolean).join(' · ');
      p.runLine.title = runId || '';
      p.replayName.textContent = `${this.guidedRecording?.name || 'Mission'} · Recorded final simulation`;
      p.speedSelect.value = String(this.speed);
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
      for (const [id, draw] of [['map', this.drawMap], ['octomap', this.drawOctomap], ['grid', this.drawGrid],
        ['risk', this.drawRisk], ['roles', this.drawRoles], ['tasks', this.drawTasks]]) {
        if (p.panels[id].getClientRects().length && !(this.focus && id !== this.focus)) draw.call(this);
      }
      this.drawCams();
      if (this.droneView) this.renderDronePage();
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
        confirm: ['CONFIRMING', 'verify'], check: ['CHECKING', 'verify'],
        verify: ['VERIFYING', 'verify'], investigate: ['INVESTIGATING', 'verify'], home: ['RETURNING', 'home'], takeoff: ['TAKING OFF', 'home']};
      if (x.job && jobs[x.job]) return jobs[x.job];
      if (x.state === 'returning') return ['RETURNING', 'home'];
      return ['WAITING', 'wait'];
    },
    renderDrones() {
      const s = this.state || {};
      for (const name of this.droneNames()) {
        const c = this.droneCard(name); const x = (s.drones || {})[name] || {};
        const [label] = this.activity(x, s);
        c.role.textContent = titleCase(x.role) || 'Unassigned';
        c.el.style.setProperty('--c', droneInk(this.world, name));
        c.open.href = this.droneHref(name);
        c.task.textContent = x.task_label || x.goal || 'No task assigned';
        c.meta.textContent = [titleCase(x.room_label), label.toLowerCase()].filter(Boolean).join(' · ');
        const values = [measure(x.speed, 'm/s'), measure(x.nav?.[2], 'm'), measure(x.leg_speed, 'm/s'),
          s.mode === 'explore' ? measure(FLIGHT_HEIGHT_CAP_M, 'm') : '—'];
        c.metrics.forEach(({value}, i) => { value.textContent = values[i]; });
        c.el.classList.toggle('selected', this.selected === name);
        c.el.setAttribute('aria-pressed', String(this.selected === name));
      }
    },
    renderTargets() {
      const tg = (this.state || {}).targets || {}; const p = this.parts;
      const total = tg.total; const found = tg.found_count || 0;
      p.tFound.textContent = total !== undefined ? `${found} / ${total}` : '—';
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
    // The same line again and again (a drone re-planning the same task) shows once, with a count.
    collapse(items) {
      const out = [];
      for (const i of items) {
        const last = out[out.length - 1];
        if (last && last.text === i.text) last.count += 1; else out.push({...i, count: 1});
      }
      return out;
    },
    renderLog() {
      const names = this.droneNames();
      const rows = this.collapse(this.events()).slice(0, 24).map((i) => {
        const who = names.find((n) => i.text.startsWith(n));
        const kind = /confirmed target|all .* targets found/.test(i.text) ? 'good' : /crash|lost|failed/.test(i.text) ? 'bad' : '';
        const wait = passageWait(i.text);
        const li = h('li', {class: wait ? 'passage-event' : kind}, h('i', {}), h('time', {}, i.t === null || i.t === undefined ? '' : fmtClock(i.t)),
          wait ? h('span', {}, h('strong', {}, 'Route wait'), h('br'), `${droneName(wait[1])} waits for ${droneName(wait[2])} to clear.`)
            : h('span', {}, readable(i.text), i.count > 1 ? h('em', {class: 'log-repeat'}, ` ×${i.count}`) : null));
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
      p.fullLog.replaceChildren(...this.collapse(shown).map((i) => {
        const who = names.find((n) => i.text.startsWith(n));
        const li = h('li', {class: kind(i)}, h('i', {}), h('time', {}, i.t === null || i.t === undefined ? '' : fmtClock(i.t)),
          h('span', {}, readable(i.text), i.count > 1 ? h('em', {class: 'log-repeat'}, ` ×${i.count}`) : null));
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
      const pad = Math.min(10 * c.ratio, c.w / 2, c.h / 2); const sx = (c.w - 2 * pad) / (b[2] - b[0]); const sy = (c.h - 2 * pad) / (b[3] - b[1]);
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
      const height = Number.isFinite(this.world.search_altitude_m) ? this.world.search_altitude_m : 1.15;
      for (const b of this.world.boxes) if (b[2] <= height && b[5] >= height && b[5] >= 2.0 && (b[3] - b[0] < 0.3 || b[4] - b[1] < 0.3)) ctx.fillRect(T.x(b[0]), T.y(b[4]), Math.max(1, (b[3] - b[0]) * T.s), Math.max(1, (b[4] - b[1]) * T.s));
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
      this.legend(c.panel, [[null, 'Trail: recorded position'], ['#3ee58c', 'Target (found)'], ['#ff5a4e', 'Target (not found)'], ['#ffd166', '★ Drone estimate']]);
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
      const surfaceColours = {1: '#9ad8a3', 2: '#a9b9e6'};
      for (let i = 0; i < nx; i++) {
        for (let j = 0; j < ny; j++) {
          const code = e.codes.charCodeAt(i * ny + j) - 48;
          if (!code) continue;
          const k = i * ny + j;
          const surface = e.surfaces ? e.surfaces.charCodeAt(k) - 48 : 0;   // furniture top or under a table
          // The clean map: an obstacle is drawn as wall only where the map says wall (tall, not a ghost); furniture
          // is drawn as its objects below, and specks are left out (routes still avoid every obstacle).
          const wall = !e.walls || e.walls.charCodeAt(k) === 49;
          if (code === 4 && !wall && !surface) { ctx.fillStyle = colours[1]; }
          else ctx.fillStyle = code === 4 && surface && !wall ? surfaceColours[surface] : colours[code];
          ctx.fillRect(T.x(e.origin[0] + i * e.res), T.y(e.origin[1] + (j + 1) * e.res), cell + 0.5, cell + 0.5);
        }
      }
      const featureColours = {furniture: '#f4a261', low: '#e9c46a', table: '#90be6d', lamp: '#c77dff'};
      ctx.font = `${Math.round(10 * c.ratio)}px system-ui, sans-serif`; ctx.textBaseline = 'bottom';
      for (const f of e.features || []) {          // furniture as objects: outline, and a label when there is room
        const [x0, y0, x1, y1] = f.box; const px = T.x(x0); const py = T.y(y1); const w = T.x(x1) - px; const h = T.y(y0) - py;
        ctx.strokeStyle = featureColours[f.kind] || '#f4a261'; ctx.lineWidth = 1.5 * c.ratio;
        ctx.setLineDash(f.kind === 'lamp' ? [3 * c.ratio, 3 * c.ratio] : []);
        ctx.strokeRect(px, py, w, h); ctx.setLineDash([]);
        if (w > 28 * c.ratio || f.area_m2 >= 0.5) {
          ctx.fillStyle = featureColours[f.kind] || '#f4a261'; ctx.fillText(f.label, px, py - 2 * c.ratio);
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
      this.legend(c.panel, [['#36b34a', 'Estimated searched'], ['#2f63d8', 'Unsearched'], ['#ffc83d', 'Frontier'], ['#e6ebf7', 'Wall'],
        ['#f4a261', 'Furniture'], ['#e9c46a', 'Low furniture'], ['#90be6d', 'Table'], ['#c77dff', 'Lamp (dashed)'],
        ['#9ad8a3', 'Furniture top or under: seen'], ['#a9b9e6', 'Furniture top or under: not seen'], [null, 'Dashed: direct to goal']],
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

    // ---------- Roles over time ----------
    // One point a second: the explore share and the work behind it (explore_runner._set_roles, recorded from 2 Dec)
    // and the roles the drones held.
    historyPoint(state) {
      const roles = {};
      for (const [name, d] of Object.entries(state.drones || {})) roles[name] = d.role || null;
      return {t: state.mission_t, share: Number.isFinite(state.explore_share) ? state.explore_share : null, work: state.work_m2 || null, roles};
    },
    noteFlying(state) {
      for (const [name, d] of Object.entries(state.drones || {})) {
        if (this.firstFlying[name] === undefined && (d.state === 'flying' || (d.nav && d.nav[2] > 0.6))) this.firstFlying[name] = state.mission_t;
      }
    },
    historyFromFrames(frames) {
      const out = []; let last = -Infinity;
      for (const f of frames) {
        if (!Number.isFinite(f.mission_t)) continue;
        this.noteFlying(f);
        if (f.mission_t < last + 1) continue;
        last = f.mission_t; out.push(this.historyPoint(f));
      }
      return out;
    },
    addHistory(state) {
      if (!Number.isFinite(state.mission_t)) return;
      this.noteFlying(state);
      const last = this.history[this.history.length - 1];
      if (last && state.mission_t < last.t + 1) return;
      this.history.push(this.historyPoint(state));
      if (this.history.length > 4000) this.history.shift();
    },
    drawRoles() {
      const c = this.canvasFor('roles', '#ffffff'); const ctx = c.ctx; const s = this.state || {};
      const until = Number.isFinite(s.mission_t) ? s.mission_t : Infinity;
      const hist = (this.history || []).filter((x) => x.t <= until + 0.01);
      const legend = [[ROLE_COLOR.explorer, 'Explorer'], [ROLE_COLOR.standard, 'Standard'], [ROLE_COLOR.searcher, 'Searcher']];
      if (hist.length < 2) { this.showEmpty(c.panel, 'Waiting for role history…'); this.legend(c.panel, legend); return; }
      this.showEmpty(c.panel, '');
      const r = c.ratio, w = c.w, h = c.h;
      const left = 55 * r, right = w - 14 * r, top = 22 * r, bottom = h - 27 * r;
      const t0 = hist[0].t, t1 = Math.max(t0 + 1, hist[hist.length - 1].t);
      const X = (t) => left + (t - t0) / (t1 - t0) * (right - left);
      const font = (size, weight = 600) => `${weight} ${size * r}px system-ui, sans-serif`;
      ctx.textBaseline = 'middle'; ctx.textAlign = 'left'; ctx.font = font(11, 700); ctx.fillStyle = '#383d49';
      ctx.fillText('ROLE BY DRONE', left, 11 * r);
      const names = [...new Set(hist.flatMap((x) => Object.keys(x.roles || {})))].sort();
      const rolesHeight = Math.min(Math.max(names.length * 24 * r, 55 * r), (bottom - top) * 0.48);
      const row = rolesHeight / Math.max(names.length, 1);
      names.forEach((name, index) => {
        const y = top + index * row;
        ctx.fillStyle = '#5d6472'; ctx.font = font(10, 600); ctx.textAlign = 'right';
        ctx.fillText(droneName(name), left - 8 * r, y + row / 2);
        ctx.fillStyle = '#f0eeeb'; ctx.fillRect(left, y + 3 * r, right - left, Math.max(1, row - 6 * r));
        for (let i = 0; i < hist.length; i++) {
          const role = hist[i].roles && hist[i].roles[name];
          if (!ROLE_COLOR[role]) continue;
          const x0 = X(hist[i].t), x1 = i + 1 < hist.length ? X(hist[i + 1].t) : right;
          ctx.fillStyle = ROLE_COLOR[role]; ctx.fillRect(x0, y + 3 * r, Math.max(0, x1 - x0), Math.max(1, row - 6 * r));
        }
      });
      const chartTop = top + rolesHeight + 21 * r, chartBottom = bottom - 10 * r;
      if (chartBottom - chartTop >= 24 * r) {
        ctx.textAlign = 'left'; ctx.font = font(10, 700); ctx.fillStyle = '#555b65';
        ctx.fillText('WORK LEFT (m²)', left, chartTop - 10 * r);
        const values = hist.flatMap((x) => x.work ? [x.work.explore, x.work.search].filter(Number.isFinite) : []);
        if (values.length) {
          const max = Math.max(1, ...values); ctx.strokeStyle = '#e8e4df'; ctx.lineWidth = r;
          ctx.beginPath(); ctx.moveTo(left, chartBottom); ctx.lineTo(right, chartBottom); ctx.stroke();
          for (const [key, color] of [['explore', ROLE_COLOR.explorer], ['search', ROLE_COLOR.searcher]]) {
            ctx.strokeStyle = color; ctx.lineWidth = 2 * r; ctx.beginPath(); let active = false;
            for (const x of hist) {
              const v = x.work && x.work[key];
              if (!Number.isFinite(v)) { active = false; continue; }
              const y = chartBottom - Math.max(0, v) / max * (chartBottom - chartTop);
              if (active) ctx.lineTo(X(x.t), y); else { ctx.moveTo(X(x.t), y); active = true; }
            }
            ctx.stroke();
          }
          ctx.fillStyle = '#7a7d84'; ctx.font = font(9, 500); ctx.textAlign = 'right'; ctx.fillText(String(Math.round(max)), left - 8 * r, chartTop);
        } else { ctx.font = font(10, 500); ctx.fillText('Work estimates unavailable', left, chartTop + 8 * r); }
      }
      ctx.fillStyle = '#6a6e76'; ctx.font = font(10, 500); ctx.textAlign = 'left'; ctx.fillText(fmtClock(t0), left, h - 10 * r);
      ctx.textAlign = 'right'; ctx.fillText(fmtClock(t1), right, h - 10 * r);
      const now = hist[hist.length - 1]; this.legend(c.panel, legend, ['Explore share', now.share === null ? '—' : now.share.toFixed(2)]);
    },

    // ---------- Task map ----------
    // Every task on the drones' own map: kind by shape and colour, state by fill, each drone's line to its task.
    drawTasks() {
      const c = this.canvasFor('tasks', '#f4f3f0'); const e = this.explored; const s = this.state || {};
      const legend = [[KIND.explore[0], 'Explore ▲'], [KIND.search[0], 'Search ●'], [KIND.confirm[0], 'Confirm ◆'], [null, '○ done · ✕ blocked']];
      if (!e || !e.shape) { this.showEmpty(c.panel, 'Waiting for the drones’ map…'); this.legend(c.panel, legend); return; }
      this.showEmpty(c.panel, '');
      const [nx, ny] = e.shape; const ctx = c.ctx; const r = c.ratio;
      const T = this.topDown(c) || this.topDownOf(c, [e.origin[0], e.origin[1], e.origin[0] + nx * e.res, e.origin[1] + ny * e.res]);
      const cell = Math.max(1, e.res * T.s);
      const fill = {1: '#ffffff', 2: '#ffffff', 3: '#f6d58a', 4: '#3b3a37'};
      for (let i = 0; i < nx; i++) {
        for (let j = 0; j < ny; j++) {
          const code = e.codes.charCodeAt(i * ny + j) - 48; if (!code) continue;
          ctx.fillStyle = fill[code]; ctx.fillRect(T.x(e.origin[0] + i * e.res), T.y(e.origin[1] + (j + 1) * e.res), cell + 0.5, cell + 0.5);
        }
      }
      const size = Math.max(4.5 * r, 0.17 * T.s);
      const shape = (kind, x, y, rr) => {
        ctx.beginPath();
        if (kind === 'explore') { ctx.moveTo(x, y - rr * 1.15); ctx.lineTo(x + rr, y + rr * 0.75); ctx.lineTo(x - rr, y + rr * 0.75); ctx.closePath(); }
        else if (kind === 'confirm') { ctx.moveTo(x, y - rr * 1.2); ctx.lineTo(x + rr, y); ctx.lineTo(x, y + rr * 1.2); ctx.lineTo(x - rr, y); ctx.closePath(); }
        else if (kind === 'check') ctx.rect(x - rr, y - rr, 2 * rr, 2 * rr);
        else ctx.arc(x, y, rr, 0, Math.PI * 2);
      };
      let open = 0;
      const order = {completed: 0, blocked: 1, pending: 2, waiting: 2, running: 3};
      const tasks = (s.tasks || []).filter((t) => t.xy && KIND[t.kind]).sort((a, b) => (order[a.status] ?? 2) - (order[b.status] ?? 2));
      for (const t of tasks) {
        const color = KIND[t.kind][0]; const x = T.x(t.xy[0]); const y = T.y(t.xy[1]);
        if (t.status !== 'completed') open += 1;
        if (t.status === 'running' && t.uav) {
          const d = (s.drones || {})[t.uav]; const p = d && (d.truth || d.nav);
          if (p) { ctx.strokeStyle = colorOf(this.world, t.uav); ctx.lineWidth = 1.6 * r; ctx.setLineDash([5 * r, 4 * r]); ctx.beginPath(); ctx.moveTo(T.x(p[0]), T.y(p[1])); ctx.lineTo(x, y); ctx.stroke(); ctx.setLineDash([]); }
        }
        shape(t.kind, x, y, size);
        if (t.status === 'completed') { ctx.fillStyle = '#ffffff'; ctx.fill(); ctx.strokeStyle = color; ctx.lineWidth = 1.6 * r; ctx.stroke(); }
        else if (t.status === 'blocked') {
          ctx.fillStyle = '#ffffff'; ctx.fill(); ctx.strokeStyle = '#8a8984'; ctx.lineWidth = 1.3 * r; ctx.stroke();
          const k = size * 0.55; ctx.beginPath(); ctx.moveTo(x - k, y - k); ctx.lineTo(x + k, y + k); ctx.moveTo(x + k, y - k); ctx.lineTo(x - k, y + k); ctx.stroke();
        } else {
          ctx.fillStyle = color; ctx.globalAlpha = t.status === 'running' ? 1 : 0.6; ctx.fill(); ctx.globalAlpha = 1;
          ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 1.5 * r; ctx.stroke();
          if (t.status === 'running') { ctx.strokeStyle = color; ctx.lineWidth = 1.5 * r; ctx.beginPath(); ctx.arc(x, y, size * 1.9, 0, Math.PI * 2); ctx.stroke(); }
        }
      }
      this.drones(c, T, {});
      this.legend(c.panel, legend, ['Open', String(open)]);
    },

    // ---------- Drone page (#/live/drone/<name>) ----------
    showDrone(name) {
      const p = this.parts;
      this.droneView = name || null;
      p.body.hidden = !!this.droneView;
      p.dronePage.hidden = !this.droneView;
      this.el.classList.toggle('drone-mode', !!this.droneView);
      if (this.droneView) { this.selected = this.droneView; this.fetchDroneLog(); }
      this.dirty = true;
    },
    buildDronePage() {
      const dp = this.parts.dp = {};
      const card = (cls, title, ...children) => h('section', {class: `mc-card dp-card ${cls}`}, title ? h('h2', {}, title) : null, ...children);
      const rows = (labels) => {
        const out = {}; const list = h('dl', {class: 'dp-rows'});
        for (const [key, label] of labels) { out[key] = h('dd', {}, '—'); list.append(h('dt', {}, label), out[key]); }
        return [list, out];
      };
      dp.title = h('h2', {class: 'dp-title'}, ''); dp.role = h('span', {class: 'drone-role'});
      dp.back = h('a', {class: 'mc-btn', href: '#/live'}, '← Back to Overview');
      dp.prev = h('a', {class: 'mc-btn'}, '← Previous Drone'); dp.next = h('a', {class: 'mc-btn'}, 'Next Drone →');
      const head = h('section', {class: 'mc-card dp-head'}, dp.back, h('div', {class: 'dp-name'}, dp.title, dp.role), h('span', {class: 'grow'}), dp.prev, dp.next);
      dp.pill = h('span', {class: 'dp-pill'}, '');
      const [statusList, status] = rows([['op', 'Current operation'], ['loc', 'Location (map)'], ['height', 'Height'], ['speed', 'Speed'],
        ['room', 'Room'], ['zone', 'Risk zone'], ['time', 'Operation time']]);
      dp.status = status;
      const [specList, spec] = rows([['role', 'Type'], ['height', 'Max height'], ['camera', 'Camera'], ['lidar', 'LiDAR'], ['flight', 'Flight']]);
      dp.spec = spec;
      const [detailList, detail] = rows([['job', 'Assigned role'], ['task', 'Current task'], ['leg', 'Leg'], ['waiting', 'Waiting for']]);
      dp.detail = detail;
      dp.camTitle = h('h2', {}, 'Live Camera');
      dp.camTag = h('span', {class: 'dp-cam-tag'}, '');
      dp.camImg = h('img', {alt: ''}); dp.camCanvas = h('canvas', {'aria-hidden': 'true'});
      dp.camImg.addEventListener('load', () => { this.dirty = true; });
      dp.camEmpty = h('div', {class: 'dp-empty'}, 'No camera frame yet');
      dp.mapCanvas = h('canvas', {role: 'img', 'aria-label': 'The drone’s surroundings on its map'});
      dp.buttons = {};
      const buttons = Object.entries(ACTIONS).map(([action, a]) => (dp.buttons[action] = h('button', {class: `dp-action ${a.tone}`, type: 'button',
        title: a.about, onclick: () => this.droneCommand(action)}, h('span', {'aria-hidden': 'true'}, a.icon), a.label)));
      dp.controlNote = h('p', {class: 'dp-note'}, '');
      dp.recent = h('ol', {class: 'dp-recent'});
      const grid = h('div', {class: 'dp-grid'},
        h('div', {class: 'dp-col'},
          card('dp-status', null, h('h2', {}, 'Drone Status', h('span', {class: 'grow'}), dp.pill), statusList),
          card('dp-spec', 'Drone Specifications', specList),
          card('dp-detail', 'Operation Details', detailList)),
        h('div', {class: 'dp-col dp-mid'},
          card('dp-camera', null, h('h2', {}, dp.camTitle), h('div', {class: 'dp-cam'}, dp.camImg, dp.camCanvas, dp.camTag, dp.camEmpty)),
          card('dp-local', 'Local Map (Drone View)', h('div', {class: 'dp-map'}, dp.mapCanvas))),
        h('div', {class: 'dp-col'},
          card('dp-controls', 'Controls', h('div', {class: 'dp-buttons'}, buttons), dp.controlNote),
          card('dp-ops', 'Recent Operations', dp.recent)));
      return h('div', {class: 'dp', hidden: true}, head, grid);
    },
    async fetchDroneLog() {
      clearTimeout(this.droneLogTimer);
      if (!this.droneView || !this.mounted) return;
      try {
        const r = await fetch(`/api/live/log${this.run ? `?run=${encodeURIComponent(this.run)}` : ''}`, {cache: 'no-store'});
        if (r.ok) { this.droneLog = await r.json(); this.dirty = true; }
      } catch (error) { /* tried again below */ }
      if (!this.run && this.droneView) this.droneLogTimer = setTimeout(() => this.fetchDroneLog(), 3000);
    },
    async droneCommand(action) {
      const name = this.droneView; const a = ACTIONS[action];
      if (!name || !a) return;
      if (a.confirm && !window.confirm(`${droneName(name)}: ${a.confirm}`)) return;
      try {
        const r = await root.MCHome.post('/api/live/drone', {uav: name, action});
        this.toast(`${droneName(name)}: ${a.label.toLowerCase()} sent${r && r.xy ? ` (to ${r.xy[0]}, ${r.xy[1]})` : ''}`, ['crash', 'kidnap'].includes(action) ? 'bad' : 'room');
      } catch (error) { this.toast(`${a.label} failed: ${error.message}`, 'bad'); }
      setTimeout(() => this.fetchDroneLog(), 1500);
    },
    droneStatus(d, s) {
      if (!d) return ['No data', 'idle'];
      if (d.state === 'lost') return ['Crashed', 'bad'];
      if (d.loc_lost) return ['Localisation lost', 'bad'];
      if (d.state === 'landed') return ['Landed', 'idle'];
      if (d.recalled) return ['Going home', 'warn'];
      if (d.state === 'flying') return [s.phase === 'home' ? 'Returning' : 'Operating', 'good'];
      return ['On the ground', 'idle'];
    },
    renderDronePage() {
      const p = this.parts; const dp = p.dp; const name = this.droneView; const s = this.state || {};
      const d = (s.drones || {})[name]; const names = this.droneNames();
      const live = !this.run && !!(this.source && this.source.live);
      dp.title.textContent = droneName(name);
      dp.role.textContent = titleCase(d && d.role) || 'Unassigned';
      p.dronePage.style.setProperty('--c', droneInk(this.world, name));
      dp.back.href = this.run ? `#/live/${encodeURIComponent(this.run)}` : '#/live';
      const i = names.indexOf(name);
      if (names.length > 1 && i >= 0) {
        dp.prev.href = this.droneHref(names[(i - 1 + names.length) % names.length]);
        dp.next.href = this.droneHref(names[(i + 1) % names.length]);
      }
      const [pill, tone] = this.droneStatus(d, s);
      dp.pill.textContent = pill; dp.pill.className = `dp-pill ${tone}`;
      const x = d || {}; const pos = x.nav || x.truth;
      const st = dp.status;
      st.op.textContent = x.task_label || x.goal || 'No task';
      st.loc.textContent = pos ? `(${pos[0].toFixed(1)}, ${pos[1].toFixed(1)})` : '—';
      st.height.textContent = measure(pos && pos[2], 'm');
      st.speed.textContent = measure(x.speed, 'm/s');
      st.room.textContent = titleCase(x.room_label) || '—';
      st.zone.textContent = x.zone ? `${x.zone}${x.zone_level ? ` (level ${x.zone_level})` : ''}` : '—';
      const first = this.firstFlying[name];
      st.time.textContent = Number.isFinite(first) && Number.isFinite(s.mission_t) && s.mission_t >= first ? fmtClock(s.mission_t - first) : '—';
      const sp = dp.spec;
      sp.role.textContent = titleCase(x.role) || '—';
      sp.height.textContent = measure(FLIGHT_HEIGHT_CAP_M, 'm');
      sp.camera.textContent = 'RGB, 320 px wide, 69° field of view';
      sp.lidar.textContent = '3D LiDAR (FAST-LIO2 SLAM)';
      sp.flight.textContent = 'PX4 offboard, 3D-VFH (drone_flight)';
      const dt = dp.detail;
      dt.job.textContent = ROLE_JOB[x.role] || '—';
      dt.task.textContent = x.task_label || x.goal || 'No task';
      dt.leg.textContent = x.legs ? `${Math.min((x.leg || 0) + 1, x.legs)} of ${x.legs}` : '—';
      dt.waiting.textContent = x.waiting_for ? droneName(x.waiting_for) : '—';
      // Camera: the same frames as the Fleet card, large
      dp.camTitle.textContent = `${live ? 'Live' : 'Recorded'} Camera – ${droneName(name)}`;
      dp.camTag.textContent = [droneName(name), titleCase(x.room_label)].filter(Boolean).join(' – ');
      const thumb = p.camTiles[name] && p.camTiles[name].img;
      const src = thumb && thumb.getAttribute('src');
      if (src && dp.camImg.getAttribute('src') !== src) dp.camImg.src = src;
      dp.camEmpty.hidden = !!src;
      if (src) this.drawCameraBoxes(dp.camImg, dp.camCanvas, (s.detections || {})[name], true);
      this.drawLocalMap(name);
      // Controls
      const flying = x.state === 'flying';
      const allowed = {launch: live && x.state === 'landed' && !x.loc_lost && !s.finished && s.phase === 'search',
        home: live && flying && !x.recalled, crash: live && flying, kidnap: live && flying};
      for (const [action, button] of Object.entries(dp.buttons)) button.disabled = !allowed[action];
      dp.controlNote.textContent = !live ? 'The controls work on the live mission only.'
        : x.state === 'lost' ? 'This drone has crashed: it is not relaunched.'
          : x.loc_lost ? 'Moved without SLAM noticing: PX4 landed it. Launch comes back if SLAM relocalises.'
          : x.state === 'landed' ? 'On the ground: Launch takes it off again.'
            : x.recalled ? 'Flying home: it takes no more tasks.' : 'Hover a button to see what it does.';
      // Recent operations: this drone's notes, newest first
      const until = this.run && Number.isFinite(s.mission_t) ? s.mission_t : Infinity;
      const notes = ((this.droneLog && this.droneLog.notes) || s.notes || [])
        .filter((n) => n.t <= until + 0.01 && (n.note.startsWith(`${name}:`) || n.note.startsWith(`${name} `)))
        .map((n) => ({t: n.t, text: n.note.replace(new RegExp(`^${name}:?\\s*`), '')})).reverse();
      dp.recent.replaceChildren(...this.collapse(notes).slice(0, 14).map((n, k) => h('li', {class: k ? '' : 'now'},
        h('time', {}, fmtClock(n.t)), h('span', {}, titleCase(readable(n.text)), n.count > 1 ? h('em', {class: 'log-repeat'}, ` ×${n.count}`) : null))));
      if (!dp.recent.children.length) dp.recent.append(h('li', {class: 'empty'}, h('span', {}, 'Nothing yet')));
    },
    drawLocalMap(name) {
      const cv = this.parts.dp.mapCanvas; const rect = cv.getBoundingClientRect(); const ratio = window.devicePixelRatio || 1;
      const w = Math.max(1, Math.round(rect.width * ratio)); const hgt = Math.max(1, Math.round(rect.height * ratio));
      if (cv.width !== w || cv.height !== hgt) { cv.width = w; cv.height = hgt; }
      const ctx = cv.getContext('2d'); ctx.fillStyle = '#1b2847'; ctx.fillRect(0, 0, w, hgt);
      const s = this.state || {}; const d = (s.drones || {})[name]; const p = d && (d.nav || d.truth); const e = this.explored;
      if (!p) return;
      const span = 4.5; const sc = Math.min(w, hgt) / (2 * span);
      const X = (x) => w / 2 + (x - p[0]) * sc; const Y = (y) => hgt / 2 - (y - p[1]) * sc;
      if (e && e.shape) {
        const [nx, ny] = e.shape; const fill = {1: '#eef1f7', 2: '#eef1f7', 3: '#ffc83d', 4: '#7d8bb0'}; const cell = e.res * sc;
        const i0 = Math.max(0, Math.floor((p[0] - span * 1.6 - e.origin[0]) / e.res)); const i1 = Math.min(nx, Math.ceil((p[0] + span * 1.6 - e.origin[0]) / e.res));
        const j0 = Math.max(0, Math.floor((p[1] - span * 1.6 - e.origin[1]) / e.res)); const j1 = Math.min(ny, Math.ceil((p[1] + span * 1.6 - e.origin[1]) / e.res));
        for (let i = i0; i < i1; i++) {
          for (let j = j0; j < j1; j++) {
            const code = e.codes.charCodeAt(i * ny + j) - 48; if (!code) continue;
            ctx.fillStyle = fill[code]; ctx.fillRect(X(e.origin[0] + i * e.res), Y(e.origin[1] + (j + 1) * e.res), cell + 0.5, cell + 0.5);
          }
        }
      }
      const t = (s.tasks || []).find((task) => task.task === d.task && task.xy);
      if (t) {
        ctx.strokeStyle = colorOf(this.world, name); ctx.lineWidth = 2 * ratio; ctx.setLineDash([5 * ratio, 4 * ratio]);
        ctx.beginPath(); ctx.moveTo(X(p[0]), Y(p[1])); ctx.lineTo(X(t.xy[0]), Y(t.xy[1])); ctx.stroke(); ctx.setLineDash([]);
        ctx.beginPath(); ctx.arc(X(t.xy[0]), Y(t.xy[1]), 6 * ratio, 0, Math.PI * 2); ctx.stroke();
      }
      const T = {s: sc, x: X, y: Y};
      this.drones({ctx, w, h: hgt, ratio}, T, {fov: true});
    },

    // ---------- 5. Drone cameras ----------
    drawCams() {
      const s = this.state || {};
      for (const name of this.droneNames()) {
        const tile = this.camTile(name);
        tile.el.classList.toggle('selected', this.selected === name);
        if (tile.img.getAttribute('src')) this.drawCameraBoxes(tile.img, tile.canvas, (s.detections || {})[name]);
      }
      if (this.expandedCamera && this.parts.cameraDialog.open) {
        const {cameraImage, cameraCanvas} = this.parts;
        const image = this.parts.camTiles[this.expandedCamera]?.img;
        if (image?.getAttribute('src') && cameraImage.src !== image.src) cameraImage.src = image.src;
        this.drawCameraBoxes(cameraImage, cameraCanvas, s.detections?.[this.expandedCamera], true);
      }
    },
    drawCameraBoxes(img, cv, det, contain = false) {
      const holder = cv.parentElement.getBoundingClientRect(); const ratio = window.devicePixelRatio || 1; const cw = Math.max(1, Math.round(holder.width * ratio)); const ch = Math.max(1, Math.round(holder.height * ratio));
      if (cv.width !== cw || cv.height !== ch) { cv.width = cw; cv.height = ch; }
      const ctx = cv.getContext('2d'); ctx.clearRect(0, 0, cw, ch);
      if (!det || !det.boxes || !det.boxes.length || !det.w) return;
      const iw = img.naturalWidth || det.w; const ih = img.naturalHeight || det.h;
      const k = contain ? Math.min(cw / iw, ch / ih) : Math.max(cw / iw, ch / ih); const ox = (cw - iw * k) / 2; const oy = (ch - ih * k) / 2; const sx = (iw / det.w) * k; const sy = (ih / det.h) * k;
      for (const b of det.boxes) {
        ctx.strokeStyle = '#ffd166'; ctx.lineWidth = 2.5 * ratio; ctx.strokeRect(ox + b.x1 * sx, oy + b.y1 * sy, (b.x2 - b.x1) * sx, (b.y2 - b.y1) * sy);
        ctx.fillStyle = '#ffd166'; ctx.font = `700 ${11 * ratio}px ui-monospace, monospace`; ctx.textBaseline = 'bottom';
        ctx.fillText(`target ${(b.confidence || 0).toFixed(2)}`, ox + b.x1 * sx, oy + b.y1 * sy - 2);
      }
    },
  };

  root.MCLive = Live;
})(window);
