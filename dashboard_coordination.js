/* Fleet Coordination (James): evolve roles, tasks and risk profiles on test maps, then replay the best plan.
 *
 * Talks to mission_server.py: POST /api/evolution starts a run, GET /api/evolution/<id> follows it,
 * GET /api/evolution/<id>/replay?plan=..&seed=.. returns one traced mission for the replay.
 * Charts and the replay are drawn by hand (SVG and canvas): the page policy allows no outside scripts.
 */
(function (root) {
  'use strict';
  const {h, kv, chip} = root.MCView;
  const SVG = 'http://www.w3.org/2000/svg';
  const ROLE_COLOUR = {explorer: '#1a5fd0', finder: '#1d7a3e', investigator: '#b06a00'};
  const ROLE_TEXT = {explorer: 'Explorer: peeks through unexplored doorways to reveal rooms',
    finder: 'Finder: searches rooms viewpoint by viewpoint', investigator: 'Investigator: goes to crashed drones, otherwise searches'};
  const ROOM_FILL = {unknown: '#e9e9e9', known: '#ffffff', searched: '#dcefe2'};
  const HAZARD_FILL = ['', 'rgba(255,170,0,0.25)', 'rgba(255,96,77,0.30)', 'rgba(194,45,26,0.38)'];
  const DEFAULTS = {seed: 1, drones: 3, generations: 30, population: 32, dev_maps: 24, val_maps: 24, hazards: 'some', difficulty: 'medium'};

  const svg = (tag, attrs, ...children) => {
    const node = document.createElementNS(SVG, tag);
    for (const [k, v] of Object.entries(attrs || {})) if (v !== undefined && v !== null) node.setAttribute(k, String(v));
    for (const c of children.flat()) if (c) node.append(c instanceof Node ? c : document.createTextNode(String(c)));
    return node;
  };
  const pct = (v) => `${Math.round(v * 100)}%`;
  const PROFILE_TONE = {Cautious: '#1d7a3e', Balanced: '#b06a00', Bold: '#c22d1a'};
  // Same formula as fleet_sim.boldness: mean of search and transit speed, hazard tolerance, low clearance and
  // low reserve. Plans from before transit was evolved travel at their search speed.
  const transit = (risk) => (risk.transit_mps == null ? risk.speed_mps : risk.transit_mps);
  const boldness = (risk, ranges) => {
    const n = (k, v = risk[k]) => (v - ranges[k][0]) / (ranges[k][1] - ranges[k][0]);
    const t = ranges.transit_mps ? n('transit_mps', transit(risk)) : n('speed_mps');
    return (n('speed_mps') + t + n('hazard_tolerance') + (1 - n('clearance_m')) + (1 - n('battery_reserve'))) / 5;
  };
  // Names of a plan's profiles, ranked within the library (the way mission control escalates and calms down).
  const profileNames = (plan, model) => {
    const order = plan.profiles.map((p, i) => [boldness(p, model.risk_ranges), i]).sort((a, b) => a[0] - b[0]).map((x) => x[1]);
    const names = order.length === 3 ? ['Cautious', 'Balanced', 'Bold'] : order.length === 2 ? ['Cautious', 'Bold'] : null;
    const out = {};
    order.forEach((index, rank) => {
      const b = boldness(plan.profiles[index], model.risk_ranges);
      out[index] = names ? names[rank] : b > 0.62 ? 'Bold' : b > 0.4 ? 'Balanced' : 'Cautious';
    });
    return out;
  };
  const seconds = (v) => (v === null || v === undefined ? '—' : `${Math.round(v)} s`);

  const C = {
    home: null, form: {...DEFAULTS}, runs: [], record: null, runId: null, loaded: false, timer: null, message: '',
    replay: null, replayKey: '', plan: 'best', seed: null, t: 0, playing: false, speed: 30, frame: null, last: 0,
    deployed: null, deployTimer: null, deployMessage: '', simulatedFailures: false,

    async get(path) { const r = await fetch(path, {cache: 'no-store'}); const d = await r.json(); if (!r.ok) throw new Error(d.error || `HTTP ${r.status}`); return d; },
    rerender() { root.MCApp.render(); },

    async load() {
      this.loaded = true;
      try {
        this.runs = await this.get('/api/evolution');
        if (!this.runId && this.runs.length) await this.open(this.runs[0].id);
      } catch (error) { this.message = `Could not read runs: ${error.message}`; }
      this.rerender();
    },
    async open(id) {
      this.runId = id; this.replay = null; this.replayKey = ''; this.plan = 'best';
      try { this.record = await this.get(`/api/evolution/${id}`); } catch (error) { this.message = error.message; }
      this.follow();
      this.rerender();
    },
    follow() {
      clearTimeout(this.timer);
      if (!this.record || this.record.state !== 'running') return;
      this.timer = setTimeout(async () => {
        try { this.record = await this.get(`/api/evolution/${this.runId}`); } catch (error) { this.message = error.message; }
        if (this.record && this.record.state !== 'running') this.runs = await this.get('/api/evolution').catch(() => this.runs);
        if (root.MCApp.state.route.demo === 'coordination') { this.rerender(); this.follow(); }
      }, 800);
    },
    async start() {
      const config = {};
      for (const [k, v] of Object.entries(this.form)) config[k] = ['hazards', 'difficulty'].includes(k) ? v : Number(v);
      try {
        const out = await this.home.post('/api/evolution', {config});
        this.message = ''; this.runs = await this.get('/api/evolution');
        await this.open(out.id);
      } catch (error) { this.message = `Not started: ${error.message}`; this.rerender(); }
    },
    async stop() {
      try { await this.home.post('/api/evolution/stop', {}); this.message = 'Stopping after this generation…'; } catch (error) { this.message = error.message; }
      this.rerender();
    },

    // ---------- deploy to Gazebo ----------
    async deploy() {
      const plan = this.record.best.plan;
      try {
        // Headless Gazebo and the light lidar: with the Gazebo window and full lidar, three PX4 drones overloaded the
        // 4-core ThinkBook (load 24), SLAM poses went stale and goals failed. RViz shows the whole mission.
        await this.home.post('/api/demos/combined/start', {action: 'mission', options: {fleet_plan: this.runId, drones: plan.drones.length, slow_machine: true, gazebo_gui: false, simulated_failures: this.simulatedFailures}});
        this.deployMessage = 'Starting the world, three PX4 drones, SLAM and RViz. The mission node starts about 30 s after the drones.';
      } catch (error) { this.deployMessage = `Not started: ${error.message}`; }
      this.watchDeployment(); this.rerender();
    },
    async stopDeployment() {
      try { await this.home.post('/api/demos/combined/stop', {}); this.deployMessage = 'Stopping the Combined mission…'; } catch (error) { this.deployMessage = error.message; }
      this.rerender();
    },
    watchDeployment() {
      clearTimeout(this.deployTimer);
      const tick = async () => {
        try { const r = await fetch('/api/demos/combined/log', {cache: 'no-store'}); this.deployed = r.ok ? await r.json() : null; } catch (error) { this.deployed = null; }
        if (root.MCApp.state.route.demo === 'coordination') {
          this.rerender();
          const live = this.deployed && ['starting', 'running', 'stopping'].includes(this.deployed.launch.state);
          this.deployTimer = setTimeout(tick, live ? 2000 : 10000);
        }
      };
      tick();
    },
    deployPanel(rec) {
      const plan = rec.best.plan; const d = this.deployed; const launch = d && d.launch;
      const ours = d && d.result && d.result.fleet_plan === this.runId;
      const live = launch && ['starting', 'running', 'stopping'].includes(launch.state);
      const flyable = [1, 3].includes(plan.drones.length);
      const mission = ours && d.result.mission; const mc = mission && mission.mission_control;
      const names = profileNames(plan, rec.model);
      return h('section', {class: 'panel'}, h('h2', {}, '6 · Deploy to Gazebo'),
        h('p', {class: 'small'}, 'Runs the Combined mission (generated world, three PX4 drones, multi-drone SLAM, RViz; Gazebo headless with the light lidar so a laptop keeps up) with this plan as mission control: each drone starts on its evolved role and risk profile, and the rules change them during the mission.'),
        h('ul', {class: 'small'},
          h('li', {}, h('strong', {}, 'Applied in Gazebo: '), 'roles (explorers peek from doorways, finders search rooms, investigators fly to a failed drone), speeds per leg (transit speed between rooms and home, search speed between viewpoints, 0.3 m/s through doors), observation dwell, which rooms each drone may enter, flights home at the battery reserve, and every rule.'),
          h('li', {}, h('strong', {}, 'Modelled, not physical: '), 'hazard rooms come from the same test-map layer for this world\'s seed (shaded in RViz); the battery uses the model the plan evolved in. Simulated failures in hazard rooms are off unless ticked below (a failed drone then holds position, out of the mission).'),
          h('li', {}, h('strong', {}, 'Real crashes: '), 'a drone PX4 measures tipping over (over 60\u00b0 for 1 s), or that comes down below 0.4 m without being landed, is taken out of the mission and its room handed on; with investigation rules, the nearest drone flies to it.'),
          h('li', {}, h('strong', {}, 'Not applied: '), 'clearance (the navigator\'s obstacle inflation is fixed so doorways stay passable), blocked doors, and target detection (the Combined mission measures rooms searched, not targets found).')),
        h('label', {class: 'small', style: 'display:flex;gap:8px;align-items:center;margin:8px 0'},
          h('input', {type: 'checkbox', checked: this.simulatedFailures, disabled: live, onchange: (e) => { this.simulatedFailures = e.target.checked; this.rerender(); }}),
          'Simulated hazard failures (off: a full map run with every drone)'),
        h('div', {class: 'chips'}, h('button', {class: 'btn primary', type: 'button', disabled: !this.home.served() || live || !flyable || rec.state !== 'finished', onclick: () => this.deploy()}, 'Deploy to Gazebo'),
          h('button', {class: 'btn', type: 'button', disabled: !live, onclick: () => this.stopDeployment()}, 'Stop mission'),
          h('a', {href: '#/demo/combined', class: 'btn', style: 'text-decoration:none'}, 'Combined Mission page')),
        !flyable ? h('p', {class: 'small', role: 'alert'}, `The Combined mission flies 1 or 3 drones; this plan has ${plan.drones.length}.`) : null,
        this.deployMessage ? h('p', {class: 'small', role: 'status'}, this.deployMessage) : null,
        launch && !ours && live ? h('p', {class: 'small', role: 'alert'}, 'A Combined mission without this plan is running.') : null,
        ours ? h('div', {}, h('p', {class: 'small'}, chip(launch.state, live ? 'live' : 'neutral'), ` ${launch.detail || ''}`,
          mission ? ` · mission time ${Math.round(mission.t)} s${mission.finished ? ' · finished' : ''}` : ' · waiting for the mission node'),
          mc ? h('div', {}, h('div', {class: 'fleet-cards'}, Object.entries(mc.drones).map(([uav, s]) => h('article', {class: 'fleet-card', style: `border-top:4px solid ${ROLE_COLOUR[s.role]}`},
            h('div', {class: 'head-row'}, h('h3', {}, uav), chip(s.state, s.state === 'flying' ? 'live' : s.state === 'lost' ? 'bad' : 'neutral')),
            h('p', {class: 'small', style: 'margin:2px 0'}, h('strong', {style: `color:${ROLE_COLOUR[s.role]}`}, s.role), ' · ', h('span', {style: `color:${PROFILE_TONE[s.profile_name]}`}, s.profile_name)),
            this.bar('Battery', s.battery * 100, 0, 100, '%', 0),
            h('p', {class: 'small muted', style: 'margin:2px 0'}, (mission.drones[uav] || {}).job ? `job: ${mission.drones[uav].job}` : (mission.drones[uav] || {}).task ? `task: ${mission.drones[uav].task}` : 'idle')))),
            h('div', {class: 'grid-2', style: 'margin-top:10px'},
              h('div', {}, h('h3', {class: 'small'}, 'Rooms'), h('ul', {class: 'list small'}, (mission.tasks || []).map((t) => h('li', {}, `${t.label}: ${t.status}`,
                mc.hazards[String(t.room)] ? h('span', {style: 'color:#c22d1a'}, ` ⚠${mc.hazards[String(t.room)]}${mc.revealed.includes(t.room) ? '' : ' (not revealed yet)'}`) : null,
                t.uav ? ` · ${t.uav}` : '')))),
              h('div', {}, h('h3', {class: 'small'}, `Mission control decisions (${mc.decisions.length})`),
                h('ol', {class: 'event-log small'}, mc.decisions.slice(-14).reverse().map((e) => h('li', {class: e.change === 'failed' ? 'bad' : ['role', 'profile', 'caution'].includes(e.change) ? 'mc' : ''},
                  h('span', {class: 'mono muted'}, `${Math.round(e.t)} s `), `${e.uav}: ${e.change === 'profile' ? `${names[e.from]} → ${names[e.to]} profile` : e.change === 'role' ? `${e.from} → ${e.to}` : e.change} (${e.why})`))))))
            : null) : null);
    },

    // ---------- replay ----------
    async loadReplay() {
      const rec = this.record; if (!rec || !rec.best) return;
      const seed = this.seed !== null ? this.seed : rec.val_seeds[0];
      const key = `${this.runId}|${this.plan}|${seed}`;
      if (key === this.replayKey) return;
      this.replayKey = key;
      try {
        this.replay = await this.get(`/api/evolution/${this.runId}/replay?plan=${encodeURIComponent(this.plan)}&seed=${seed}`);
        this.t = 0; this.playing = true; this.last = performance.now();
      } catch (error) { this.message = `Replay failed: ${error.message}`; this.replay = null; }
      this.rerender(); this.animate();
    },
    end() {
      const r = this.replay; if (!r) return 0;
      let end = 0;
      for (const p of r.result.trace.paths) for (const s of p) end = Math.max(end, s.t1);
      return Math.max(end, ...r.result.trace.events.map((e) => e.t), 1);
    },
    animate() {
      cancelAnimationFrame(this.frame);
      const tick = (now) => {
        if (!this.replay) return;
        const canvas = document.getElementById('fleet-replay');
        if (this.playing) {
          this.t = Math.min(this.end(), this.t + (now - this.last) / 1000 * this.speed);
          if (this.t >= this.end()) { this.playing = false; this.rerender(); }
        }
        this.last = now;
        if (canvas) this.drawReplay(canvas);
        const slider = document.getElementById('fleet-time'); if (slider && document.activeElement !== slider) slider.value = String(this.t);
        const clock = document.getElementById('fleet-clock'); if (clock) clock.textContent = `${Math.round(this.t)} s`;
        const log = document.getElementById('fleet-log'); if (log) this.fillLog(log);
        if (root.MCApp.state.route.demo === 'coordination') this.frame = requestAnimationFrame(tick);
      };
      this.frame = requestAnimationFrame(tick);
    },
    stateAt(t) {
      const r = this.replay; const known = new Set([r.map.spawns[0][2]]); const searched = new Set([r.map.spawns[0][2]]);
      const found = new Set(); const crashed = []; const resolved = new Set();
      const roles = r.plan.drones.map((d) => d.role); const profiles = r.plan.drones.map((d) => d.profile);
      for (const e of r.result.trace.events) {
        if (e.t > t) break;
        if (e.kind === 'control' && e.change === 'role') roles[e.drone] = e.to;
        if (e.kind === 'control' && e.change === 'profile') profiles[e.drone] = e.to;
        if (e.kind === 'revealed') known.add(e.room);
        if (e.kind === 'searched') searched.add(e.room);
        if (e.kind === 'found') found.add(e.target);
        if (e.kind === 'crash') crashed.push(e);
        if (e.kind === 'resolved') resolved.add(e.room);
      }
      return {known, searched, found, crashed, resolved, roles, profiles};
    },
    position(path, t) {
      let last = null;
      for (const s of path) {
        if (t < s.t0) break;
        last = s;
        if (t <= s.t1) {
          const pts = s.points; if (pts.length === 1) return pts[0];
          const f = (t - s.t0) / Math.max(1e-6, s.t1 - s.t0) * (pts.length - 1);
          const i = Math.min(pts.length - 2, Math.floor(f)); const k = f - i;
          return [pts[i][0] + (pts[i + 1][0] - pts[i][0]) * k, pts[i][1] + (pts[i + 1][1] - pts[i][1]) * k];
        }
      }
      if (last) return last.points[last.points.length - 1];
      return path.length ? path[0].points[0] : null;
    },
