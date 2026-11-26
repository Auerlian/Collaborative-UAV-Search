/* Mission Control home: seven buttons that open the team's demos.
 *
 * The server checks prerequisites, starts the team's own launchers and stops them
 * with Ctrl+C. This file shows that state, the options each launcher supports,
 * the native windows to look at and the results the demos write.
 */
(function (root) {
  'use strict';
  const {h, kv, chip} = root.MCView;
  const POLL_MS = 2000;

  const KEYS_MA52 = [['T / L', 'Take off / controlled landing'], ['W A S D', 'Move'], ['Q / E', 'Yaw'], ['R / F', 'Up / down'],
    ['M', 'Keyboard or mouse yaw'], ['Space', 'Save the original RGB image'], ['Esc', 'Release controls']];
  const KEYS_SEARCH = [['T', 'Take off, then wait for a stable hover'], ['H', 'Start, pause or resume the search of the current room'],
    ['X', 'Cancel automatic movement'], ['G', 'Go to the next recommended viewpoint'], ['L', 'Controlled landing'], ['W A S D / Q E / R F', 'Take back manual control']];

  const BUTTONS = [
    {id: 'world', owner: 'Alex', level: 1, crew: '#4cc9f0', title: 'World & Dataset', text: 'Configure a world, preview it, generate it and capture a small dataset.', short: 'Generate simulation environments and capture datasets.'},
    {id: 'vision', owner: 'Ma', level: 2, crew: '#ffd166', title: 'Vision', text: 'Fly a drone by hand with live YOLO detections in the camera window (generated world, or MA52 when provisioned).', short: 'Run real-time YOLO detection from a drone\u2019s camera.'},
    {id: 'search', owner: 'Fan', level: 3, crew: '#a7f432', title: 'Room Search', text: 'Search a room with the planner (generated world, or MA52 when provisioned); watch coverage in RViz.', short: 'Plan and execute autonomous room search strategies.'},
    {id: 'slam', owner: 'Ahmad', level: 4, crew: '#9b5de5', title: 'SLAM', text: 'Fly the scripted three-room route and build the LiDAR map in RViz.', short: 'Build a map of an unknown environment using LiDAR.'},
    {id: 'px4', owner: 'Abdal', level: 5, crew: '#ff9b54', title: 'PX4 Navigation', text: 'Send one PX4 drone to a waypoint with 3D-VFH on the SLAM map.', short: 'Navigate a drone autonomously through a mapped environment.'},
    {id: 'coordination', owner: 'James', level: 6, crew: '#ff5d8f', title: 'Fleet Coordination', text: 'Evolve roles, tasks and risk profiles for the fleet on test maps, then replay the best plan.', short: 'Optimise drone roles, task allocation and fleet risk profiles.'},
    {id: 'combined', owner: 'Team', level: 7, crew: '#ff5d8f', title: 'Final Mission', text: 'Three PX4 drones explore and search an unknown building together: SLAM, camera search, fleet roles and risk, and YOLO target detection, live in Mission Control.', short: 'Three drones search an unknown building together.'},
  ];

  // Pages without a home card, still reachable by link (Fleet Coordination links to the Strategy Race).
  const EXTRA_PAGES = [{id: 'strategy', owner: 'James', title: 'Strategy Race', text: 'Run or replay strategy experiments and their lane timelines.'}];
  const pageInfo = (id) => BUTTONS.find((b) => b.id === id) || EXTRA_PAGES.find((b) => b.id === id);

  const ART = {
    hero: 'Three drones map and search a building for hidden white figures',
    world: 'An overhead view of a generated four-room test building',
    vision: 'A drone camera highlights a white figure with a detection box',
    search: 'A room search route across searched and unsearched grid cells',
    slam: 'A pale blue LiDAR point cloud showing the shape of an indoor corridor',
    px4: 'A drone follows a route around obstacles between two waypoints',
    coordination: 'Three drones coordinate their turns at a doorway',
  };
  const art = (id) => h('img', {class: 'art', src: `dashboard_assets/${id}.webp`, alt: ART[id]});

  // Line icons for the demo pop-ups (24×24, drawn in currentColor).
  const ICON_PATHS = {
    cube: 'M12 2l9 5v10l-9 5-9-5V7zM12 12l9-5M12 12v10M12 12L3 7',
    layers: 'M12 3l9 5-9 5-9-5zM3 13l9 5 9-5',
    target: 'M12 3a9 9 0 1 0 0 18 9 9 0 0 0 0-18zM12 8a4 4 0 1 0 0 8 4 4 0 0 0 0-8z',
    eye: 'M2 12s4-7 10-7 10 7 10 7-4 7-10 7S2 12 2 12zM12 9a3 3 0 1 0 0 6 3 3 0 0 0 0-6z',
    window: 'M3 5h18v14H3zM3 9h18',
    loop: 'M4 12a8 8 0 0 1 14-5.3M20 12a8 8 0 0 1-14 5.3M18 3v4h-4M6 21v-4h4',
    folder: 'M3 6h6l2 2h10v11H3z',
    drone: 'M5 5h4M15 5h4M7 5v3M17 5v3M8 10h8v5H8zM7 8l1 2M17 8l-1 2',
    clock: 'M12 3a9 9 0 1 0 0 18 9 9 0 0 0 0-18zM12 7v5l3 2',
    warn: 'M12 3l10 18H2zM12 10v5M12 18v.5',
    pad: 'M6 8h12a4 4 0 0 1 4 4v1a3 3 0 0 1-5.5 1.7L15 13H9l-1.5 1.7A3 3 0 0 1 2 13v-1a4 4 0 0 1 4-4zM7 10.5v3M5.5 12h3M16 11h.01M18 13h.01',
    list: 'M9 6h12M9 12h12M9 18h12M4 6h.01M4 12h.01M4 18h.01',
  };
  const ico = (name) => { const box = document.createElement('span'); box.className = 'icon';
    box.innerHTML = `<svg viewBox="0 0 24 24" width="20" height="20" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="${ICON_PATHS[name] || ''}"/></svg>`;
    return box; };
  // 'W A S D / Q E / R F' -> key caps with slashes between groups.
  const keycaps = (text) => text.split(' ').filter(Boolean).map((k) => (k === '/' ? h('span', {class: 'or'}, '/') : h('kbd', {}, k)));

  const Home = {
    status: null, error: null, logs: {}, preview: null, timer: null, busy: false, messages: {}, setups: [], grid: null, gridTimer: null, gridNote: '',
    plans: null,
    form: {world: {seed_mode: 'random', seed: 0, width: 20, depth: 15, min_room: 3, max_room: 9, detail: 'full', target_difficulty: 'easy',
      min_targets: 3, no_furniture: false, colour_rooms: false, use_for_simulator: false},
    dataset: {mode: 'objects', count: 3, scan: 50, plan_only: true, names: 'Sofa'},
    vision: {scene: null}, search: {scene: null},
    slam: {loops: 1, gazebo_gui: false}, px4: {px4_dir: '', gazebo_gui: true, slow_machine: null}, goal: {x: 2, y: 2, z: 1},
    combined: {seed_mode: 'random', seed: 0, drones: 3, gazebo_gui: true, slow_machine: null, rooms: 'all', detector: true, search: 'targets', target_difficulty: 'easy', min_targets: 3}, view: {world_file: 'world.sdf'}},

    served() { return root.MCLab && root.MCLab.served; },
    get message() { const r = root.MCApp.state.route; return this.messages[r.demo || r.modal || 'home'] || ''; },
    set message(value) { const r = root.MCApp.state.route; this.messages[r.demo || r.modal || 'home'] = value; },
    token() { return root.MCLab && root.MCLab.token; },

    async refresh() {
      clearTimeout(this.timer);
      if (!this.served()) return;
      const route = root.MCApp.state.route;
      try {
        const response = await fetch('/api/demos', {cache: 'no-store'});
        if (!response.ok) throw new Error(`HTTP ${response.status}`);
        this.status = await response.json(); this.error = null;
        const demo = route.view === 'demo' ? route.demo : route.view === 'home' ? route.modal || null : null;
        for (const key of demo === 'px4' ? ['px4', 'px4-goal'] : demo ? [demo] : []) {
          const name = key === 'px4-goal' ? 'px4' : key;
          if (!this.status[name]) continue;
          if (key === 'px4-goal' ? !this.status.px4.goal : !this.status[name].launch) continue; // Nothing launched yet.
          const log = await fetch(`/api/demos/${key}/log`, {cache: 'no-store'});
          this.logs[key] = log.ok ? await log.json() : null;
        }
        if (route.view === 'demo' && demo === 'world') {
          const entry = this.logs.world;
          const generated = entry?.launch.action === 'generate' && entry.result?.world_file;
          if (generated && this.worldLayoutLaunch !== entry.launch.id) {
            this.worldLayoutLaunch = entry.launch.id;
            this.worldView = '3d';
            this.worldCamera = null;
            const file = generated.split('/').pop();
            await this.loadWorldLayout(file, true);
            this.messages.world = this.worldLayout ? `Generated ${file}.` : `Could not load ${file}.`;
          } else {
            await this.loadWorldLayout(this.worldLayoutFile || 'world.sdf');
          }
        }
        if (demo === 'combined') { const r = await fetch('/api/combined', {cache: 'no-store'}); this.setups = r.ok ? await r.json() : []; }
        if (demo === 'combined' || route.view === 'home') await this.loadPlans();
        if (route.view === 'demo' && demo === 'px4') this.pollGrid(); else { clearInterval(this.gridTimer); this.gridTimer = null; }
      } catch (error) { this.error = error.message; }
      if (['home', 'demo'].includes(root.MCApp.state.route.view)) this.rerender();
      this.timer = setTimeout(() => this.refresh(), POLL_MS);
    },
    rerender() {
      const active = document.activeElement;
      if (this.worldOrbiting) return;
      if (active && active.closest && active.closest('#view form') && ['INPUT', 'SELECT', 'TEXTAREA'].includes(active.tagName)) return; // Do not disturb typing.
      root.MCApp.render();
      if (active?.classList.contains('world-3d')) {
        document.querySelector('.world-3d')?.focus({preventScroll: true});
      }
    },

    async post(path, body) {
      const response = await fetch(path, {method: 'POST', cache: 'no-store', headers: {'Content-Type': 'application/json', 'X-Lab-Token': this.token() || ''},
        body: JSON.stringify(body)});
      let data = null; try { data = await response.json(); } catch (error) { data = null; }
      if (!response.ok) throw new Error((data && data.error) || `HTTP ${response.status}`);
      return data;
    },
    async act(demo, action, options) {
      if (this.busy) return;
      this.busy = true; this.message = `Starting ${action}…`; root.MCApp.render();
      try {
        const launch = await this.post(`/api/demos/${demo}/start`, {action, options});
        this.message = `Started: ${launch.steps.map((s) => s.name).join(', ')}. Logs in ${launch.logs}.`;
        if (demo === 'world' && action === 'generate' && root.MCApp.state.route.modal === 'world') {
          location.hash = '#/demo/world';
        }
      } catch (error) { this.message = `Not started: ${error.message}`; }
      this.busy = false;
      this.refresh();
    },
    // ---------- PX4 grid map (drone_flight grid_navigator) ----------
    pollGrid() {
      if (this.gridTimer) return;
      const tick = async () => {
        if (root.MCApp.state.route.demo !== 'px4') { clearInterval(this.gridTimer); this.gridTimer = null; return; }
        try { const r = await fetch('/api/demos/px4/grid', {cache: 'no-store'}); this.grid = r.ok ? await r.json() : null; } catch (error) { this.grid = null; }
        const canvas = document.getElementById('px4-grid'); if (canvas) this.drawGrid(canvas);
        const status = document.getElementById('px4-grid-status'); if (status) status.textContent = this.gridStatus();
      };
      tick(); this.gridTimer = setInterval(tick, 700);
    },
    gridStatus() {
      const g = this.grid;
      if (!g || !g.active) return 'Start the PX4 demo to see the map.';
      const age = g.age_s > 3 ? ` (last update ${Math.round(g.age_s)} s ago)` : '';
      const where = g.drone ? ` Drone at x ${g.drone.x.toFixed(1)}, y ${g.drone.y.toFixed(1)}, z ${g.drone.z.toFixed(1)} m.` : ' No SLAM pose yet.';
      return `${g.status || 'waiting'}.${where}${age}`;
    },
    drawGrid(canvas) {
      const g = this.grid; const ctx = canvas.getContext('2d');
      if (!g || !g.rows) {
        canvas.width = 640; canvas.height = 120; ctx.fillStyle = '#fafafa'; ctx.fillRect(0, 0, 640, 120);
        ctx.fillStyle = '#555'; ctx.font = '14px system-ui, sans-serif';
        ctx.fillText(g && g.active ? 'Waiting for the SLAM map…' : 'The map appears here once the PX4 demo is running.', 16, 64); return;
      }
      const scale = Math.max(2, Math.floor(Math.min(640 / g.cols, 520 / g.rows)));
      canvas.width = g.cols * scale; canvas.height = g.rows * scale; canvas.dataset.scale = scale;
      const px = (x) => (x - g.origin[0]) / g.resolution * scale;            // map x -> canvas x
      const py = (y) => canvas.height - (y - g.origin[1]) / g.resolution * scale; // map y (up) -> canvas y (down)
      ctx.fillStyle = '#fff'; ctx.fillRect(0, 0, canvas.width, canvas.height);
      ctx.strokeStyle = '#eee'; ctx.lineWidth = 1;
      for (let x = Math.ceil(g.origin[0]); px(x) < canvas.width; x += 1) { ctx.beginPath(); ctx.moveTo(px(x), 0); ctx.lineTo(px(x), canvas.height); ctx.stroke(); }
      for (let y = Math.ceil(g.origin[1]); py(y) > 0; y += 1) { ctx.beginPath(); ctx.moveTo(0, py(y)); ctx.lineTo(canvas.width, py(y)); ctx.stroke(); }
      const cell = (i, colour) => { const row = Math.floor(i / g.cols), col = i % g.cols; ctx.fillStyle = colour; ctx.fillRect(col * scale, canvas.height - (row + 1) * scale, scale, scale); };
      (g.unseen || []).forEach((i) => cell(i, '#e6ecf5'));
      g.blocked.forEach((i) => cell(i, '#cfcfcf'));
      g.occupied.forEach((i) => cell(i, '#111'));
      ctx.strokeStyle = '#767676'; ctx.beginPath(); ctx.moveTo(px(0) - 6, py(0)); ctx.lineTo(px(0) + 6, py(0)); ctx.moveTo(px(0), py(0) - 6); ctx.lineTo(px(0), py(0) + 6); ctx.stroke();
      if (g.waypoints && g.waypoints.length && g.drone && g.waypoint >= 0) {
        ctx.strokeStyle = '#1a5fd0'; ctx.lineWidth = 2; ctx.setLineDash([6, 4]); ctx.beginPath(); ctx.moveTo(px(g.drone.x), py(g.drone.y));
        g.waypoints.slice(g.waypoint).forEach(([x, y]) => ctx.lineTo(px(x), py(y))); ctx.stroke(); ctx.setLineDash([]);
        ctx.fillStyle = '#1a5fd0'; g.waypoints.slice(g.waypoint, -1).forEach(([x, y]) => { ctx.beginPath(); ctx.arc(px(x), py(y), 3, 0, 2 * Math.PI); ctx.fill(); });
      }
      if (g.goal) { ctx.strokeStyle = '#1d7a3e'; ctx.lineWidth = 2; const [x, y] = g.goal; ctx.beginPath(); ctx.arc(px(x), py(y), 7, 0, 2 * Math.PI); ctx.stroke(); }
      if (g.drone) {
        const x = px(g.drone.x), y = py(g.drone.y);
        ctx.fillStyle = '#ff604d'; ctx.beginPath(); ctx.arc(x, y, 6, 0, 2 * Math.PI); ctx.fill();
        ctx.strokeStyle = '#c22d1a'; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(x + 14 * Math.cos(g.drone.yaw), y - 14 * Math.sin(g.drone.yaw)); ctx.stroke();
      }
    },
    gridPoint(canvas, event) {
      const g = this.grid; if (!g || !g.rows) return null;
      const rect = canvas.getBoundingClientRect(); const scale = Number(canvas.dataset.scale);
      const col = Math.floor((event.clientX - rect.left) * canvas.width / rect.width / scale);
      const row = g.rows - 1 - Math.floor((event.clientY - rect.top) * canvas.height / rect.height / scale);
      if (col < 0 || row < 0 || col >= g.cols || row >= g.rows) return null;
      const index = row * g.cols + col;
      return {x: Math.round((g.origin[0] + (col + 0.5) * g.resolution) * 100) / 100, y: Math.round((g.origin[1] + (row + 0.5) * g.resolution) * 100) / 100,
        blocked: g.occupied.includes(index) || g.blocked.includes(index), unseen: (g.unseen || []).includes(index)};
    },
    gridClick(canvas, event) {
      const point = this.gridPoint(canvas, event); if (!point) return;
      if (point.blocked) { this.gridNote = `x ${point.x}, y ${point.y} is a wall or too close to one for the drone. Pick a white cell.`; root.MCApp.render(); return; }
      if (point.unseen) { this.gridNote = `x ${point.x}, y ${point.y} has not been seen by the lidar yet, so no safe route is known. Pick a white cell.`; root.MCApp.render(); return; }
      this.gridNote = `Sent x ${point.x}, y ${point.y}; the route appears in a few seconds.`;
      this.act('px4', 'grid_goal', {x: point.x, y: point.y});
    },

    async stop(demo, goal) {
      try { await this.post(`/api/demos/${demo}/stop`, goal ? {goal: true} : {}); this.message = 'Stop requested (Ctrl+C sent to the launcher). Waiting for it to close.'; }
      catch (error) { this.message = `Stop failed: ${error.message}`; }
      this.refresh();
    },
    async previewWorld() {
      try {
        this.preview = await this.post('/api/world/preview', {options: this.worldOptions(this.form.world)});
        this.message = `Preview of seed ${this.preview.seed} (${this.preview.seed_mode}). Generate with this seed to write the same world.`;
        this.form.world.seed_mode = 'explicit'; this.form.world.seed = this.preview.seed;
        this.worldView = 'preview';
      } catch (error) { this.message = `Preview failed: ${error.message}`; }
      root.MCApp.render();
    },
    async loadWorldLayout(file, force = false) {
      if (!this.served() || (!force && this.worldLayoutFile === file)) return;
      const request = {};
      this.worldLayoutRequest = request;
      this.worldLayoutFile = file;
      this.worldLayout = null;
      this.worldLayoutError = '';
      try {
        const response = await fetch(`/api/world/layout?file=${encodeURIComponent(file)}`, {cache: 'no-store'});
        const layout = await response.json();
        if (!response.ok) throw new Error(layout.error || `HTTP ${response.status}`);
        if (this.worldLayoutRequest === request) this.worldLayout = layout;
      } catch (error) {
        if (this.worldLayoutRequest === request) this.worldLayoutError = error.message;
      }
    },
    worldOptions(f) {
      const out = {seed_mode: f.seed_mode};
      if (f.seed_mode === 'explicit') out.seed = Number(f.seed);
      for (const key of ['width', 'depth', 'min_room', 'max_room']) out[key] = Number(f[key]);
      out.min_targets = Number(f.min_targets);
      for (const key of ['detail', 'target_difficulty']) out[key] = f[key];
      for (const key of ['no_furniture', 'colour_rooms', 'use_for_simulator']) if (key in f) out[key] = !!f[key];
      return out;
    },

    // ---------- Shared pieces ----------
    stateOf(name) {
      const s = this.status && this.status[name];
      if (!s) return {label: this.served() ? 'Checking…' : 'Needs the server', tone: 'neutral'};
      const launch = s.launch;
      if (launch && ['starting', 'running', 'stopping'].includes(launch.state)) return {label: launch.state[0].toUpperCase() + launch.state.slice(1), tone: launch.state === 'running' ? 'live' : 'warn'};
      if (launch && launch.state === 'failed') return {label: 'Failed', tone: 'bad'};
      if (launch && ['finished', 'stopped'].includes(launch.state)) return {label: launch.state === 'finished' ? 'Finished' : 'Stopped', tone: 'done'};
      return s.ready ? {label: 'Ready', tone: 'live'} : {label: 'Needs setup', tone: 'warn'};
    },
    field(group, key, label, attrs = {}) {
      const value = this.form[group][key];
      if (attrs.type === 'checkbox') {
        const input = h('input', {type: 'checkbox', onchange: () => { this.form[group][key] = input.checked; }});
        input.checked = !!value;
        return h('label', {class: 'toggle'}, input, label);
      }
      if (attrs.options) {
        const select = h('select', {onchange: () => { this.form[group][key] = attrs.number ? Number(select.value) : select.value; }},
          attrs.options.map((o) => { const opt = new Option(String(o), String(o)); opt.selected = String(o) === String(value); return opt; }));
        return h('label', {}, label, select);
      }
      const input = h('input', Object.assign({value: String(value), oninput: () => { this.form[group][key] = attrs.type === 'number' ? Number(input.value) : input.value; }}, attrs));
      return h('label', {}, label, input);
    },
    slowToggle(group) {
      // null = not touched: the server picks (light lidar when this machine has no GPU render node).
      const auto = !!(this.status && this.status[group] && this.status[group].software_rendering);
      const value = this.form[group].slow_machine;
      const input = h('input', {type: 'checkbox', onchange: () => { this.form[group].slow_machine = input.checked; }});
      input.checked = value === null ? auto : !!value;
      return h('label', {class: 'toggle'}, input,
        `Slow machine: lighter lidar (256×16 at 5 Hz)${value === null ? (auto ? ' · auto: no GPU found' : ' · auto: GPU found') : ''}`);
    },
    slowOption(group) {
      const value = this.form[group].slow_machine;
      return value === null ? {} : {slow_machine: !!value};
    },
    checks(name) {
      const s = this.status && this.status[name];
      if (!this.served()) return h('div', {class: 'notice info'}, h('div', {}, h('strong', {}, 'Mission Control server needed'), h('span', {}, ' Start python3 mission_server.py --open so this page can check prerequisites and start the demo.')));
      if (!s) return h('p', {class: 'muted'}, this.error ? `Could not read demo status: ${this.error}` : 'Checking prerequisites…');
      return h('section', {class: 'panel'}, h('h2', {}, 'Prerequisites'), h('ul', {class: 'list'}, s.checks.map((c) => h('li', {},
        h('span', {}, h('strong', {}, `${c.ok ? '✓' : '✗'} ${c.name}`), h('br'), h('span', {class: 'small'}, c.detail), c.ok || !c.fix ? null : h('div', {class: 'small mono'}, `Fix: ${c.fix}`)),
        chip(c.ok ? 'OK' : 'Missing', c.ok ? 'done' : 'warn')))),
      h('p', {class: 'small muted'}, `Entry point: ${s.entry || '—'}`));
    },
    controls(name, action, options, label, startable = true) {
      const s = this.status && this.status[name];
      const launch = s && s.launch;
      const running = launch && ['starting', 'running', 'stopping'].includes(launch.state);
      return h('div', {class: 'chips'},
        h('button', {class: 'btn primary', type: 'button', disabled: !this.served() || this.busy || running || !startable,
          onclick: () => this.act(name, action, typeof options === 'function' ? options() : options)}, label),
        h('button', {class: 'btn', type: 'button', disabled: !running || (launch && launch.state === 'stopping'), onclick: () => this.stop(name)},
          launch && launch.state === 'stopping' ? 'Stopping…' : 'Stop'));
    },
    launchPanel(name, key = name) {
      const s = this.status && this.status[name];
      const entry = this.logs[key];
      const launch = (entry && entry.launch) || (s && s.launch);
      if (!launch) return h('section', {class: 'panel'}, h('h2', {}, 'Run'), h('p', {class: 'muted'}, 'Not started in this server session.'), this.message ? h('p', {role: 'status'}, this.message) : null);
      const state = this.stateOf(name);
      const logs = entry ? entry.logs : {};
      return h('section', {class: 'panel'}, h('div', {class: 'head-row'}, h('h2', {}, `Run · ${launch.action}`), chip(launch.state, state.tone)),
        this.message ? h('p', {role: 'status', class: 'small'}, this.message) : null,
        kv([['Launch ID', launch.id], ['Started', new Date(launch.started).toLocaleString()], ['Detail', launch.detail], ['Logs', launch.logs],
          launch.record && launch.record.ros_domain !== undefined && launch.record.ros_domain !== null ? ['ROS 2 domain', `${launch.record.ros_domain} (export ROS_DOMAIN_ID=${launch.record.ros_domain} to inspect it from a terminal)`] : null,
          launch.record && launch.record.gz_partition ? ['Gazebo partition', launch.record.gz_partition] : null]),
        h('details', {}, h('summary', {}, 'Commands'), h('ul', {class: 'list'}, launch.steps.map((step) => h('li', {}, h('span', {class: 'mono small'}, step.command),
          h('span', {class: 'small'}, step.running ? 'running' : step.exit_code === null || step.exit_code === undefined ? 'waiting' : `exit ${step.exit_code}`))))),
        Object.entries(logs).map(([step, textValue]) => h('details', {open: Object.keys(logs).length === 1 || launch.state === 'failed'},
          h('summary', {}, `Log · ${step}`), h('pre', {class: 'small', style: 'max-height:260px;overflow:auto;white-space:pre-wrap;background:#f6f6f6;padding:8px;border-radius:6px'},
            textValue.split('\n').slice(-120).join('\n') || '(no output yet)'))));
    },
    setupDisclosure(id, title, ...body) {
      return h('details', {class: 'vision-requirements-details', id, open: document.getElementById(id)?.open},
        h('summary', {id: `${id}-summary`}, title), ...body);
    },
    page(name, intro, see, body) {
      const s = this.status && this.status[name];
      const missing = s?.checks.filter((check) => !check.ok) || [];
      const state = this.stateOf(name);
      const status = state.label === 'Needs setup' ? 'Setup required' : state.label;
      const blocked = status === 'Setup required';
      const title = pageInfo(name).title;
      const primaryCount = ['slam', 'search', 'combined'].includes(name) ? 1 : 2;
      const more = body.slice(primaryCount).flatMap((panel, i) => panel ? [
        this.setupDisclosure(`${name}-setup-panel-${i}`, panel.querySelector('h2')?.textContent || 'Run details', panel),
      ] : []);
      return h('div', {class: 'vision-requirements demo-setup'},
        h('header', {}, h('h1', {}, `${title} setup`), h('p', {}, intro)),
        h('div', {class: 'vision-requirements-grid'},
          h('section', {class: 'vision-setup-card'},
            h('h2', {class: blocked ? 'vision-blocked' : null}, status),
            missing.length ? h('ul', {class: 'vision-blockers'}, missing.map((check) => h('li', {}, check.name.replaceAll('`', '')))) : null,
            !this.served() ? h('p', {}, 'Start Mission Control with ', h('code', {}, 'python3 mission_server.py --open'), '.') : null,
            this.setupDisclosure(`${name}-setup-checks`, 'System checks and installation', this.checks(name))),
          h('div', {class: 'vision-setup-art'}, art(name === 'combined' ? 'hero' : name))),
        h('div', {class: 'demo-setup-primary'}, body.slice(0, primaryCount)),
        h('div', {class: 'vision-requirements-more'},
          this.setupDisclosure(`${name}-setup-guide`, 'What to expect', h('ul', {}, see.map((item) => h('li', {}, item)))),
          more));
    },
    // The demo page's banner: level, crew member, state light and the one-line goal.
    briefing(name, intro, extra) {
      const button = pageInfo(name) || {owner: '', title: name, level: '', crew: '#4cc9f0'};
      const state = name === 'strategy' || name === 'coordination' ? (this.served() ? {label: 'Ready (Python)', tone: 'live'} : {label: 'Needs the server', tone: 'neutral'}) : this.stateOf(name);
      const el = h('div', {}, h('section', {class: 'briefing'},
        h('div', {class: 'avatar'}, name === 'combined' ? '★' : (button.owner || '?')[0]),
        h('div', {}, h('div', {class: 'level-no'}, button.level === 7 ? 'Final mission' : button.level ? `Level ${button.level} · ${button.owner}` : button.owner),
          h('h1', {}, button.title), h('p', {}, intro)),
        h('div', {class: 'stack', style: 'justify-items:end'}, this.light(state), extra || null)));
      el.querySelector('.briefing').style.setProperty('--crew', button.crew || '#4cc9f0');
      el.querySelector('.avatar').style.setProperty('--crew', button.crew || '#4cc9f0');
      return el;
    },
    light(state) {
      const tone = state.label === 'Running' || state.label === 'Starting' ? 'run' : state.tone;
      return h('span', {class: `light ${tone}`}, h('i', {}), state.label);
    },
    // Prerequisites as a pre-flight checklist: folded away when every check is green.
    preflight(name) {
      const s = this.status && this.status[name];
      if (!s || !this.served()) return this.checks(name);
      const missing = s.checks.filter((c) => !c.ok).length;
      return h('details', {class: 'panel preflight', open: missing > 0},
        h('summary', {}, missing ? `Pre-flight checks: ${missing} to fix` : `Pre-flight checks: all ${s.checks.length} green ✓`), this.checks(name));
    },
    keyTable(rows) { return h('table', {}, h('tbody', {}, rows.map(([k, v]) => h('tr', {}, h('th', {scope: 'row', class: 'mono'}, k), h('td', {}, v))))); },

    // ---------- Demo pop-ups (#/home/<demo>) ----------
    // "View Demo" opens a pop-up over the launch screen: what the demo shows, the few options that matter,
    // how to drive it and one Run button. The full page (#/demo/<demo>) keeps logs, results and every option.
    demoSetups() {
      const f = this.form;
      const sceneOf = (name) => f[name].scene || (this.status && this.status[name] && this.status[name].scene) || 'generated';
      const ma52 = (name) => !!(this.status && this.status[name] && this.status[name].scene === 'ma52');
      const environment = (name) => ({label: 'Environment', icon: 'cube', type: 'seg', get: () => sceneOf(name), set: (v) => { f[name].scene = v; },
        choices: [['generated', 'Generated building'], ['ma52', 'MA52 scene', !ma52(name) && !f[name].scene]],
        note: ma52(name) ? null : 'MA52 is not provisioned here, so the generated building is used.'});
      const gazebo = (group) => ({label: 'Gazebo window', icon: 'window', type: 'seg', get: () => !!f[group].gazebo_gui, set: (v) => { f[group].gazebo_gui = v; },
        choices: [[false, 'Hidden'], [true, 'Shown']]});
      const redraw = () => { if (this.preview) this.previewWorld(); };   // keep the shown layout in step with the options (same seed)
      const size = () => { const w = Number(f.world.width); return w <= 14 ? 'small' : w >= 28 ? 'large' : 'medium'; };
      const SIZES = {small: [14, 10], medium: [20, 15], large: [28, 20]};
      return {
        world: {
          about: 'Generate a random building with rooms, doors, furniture and hidden targets: the world every other demo flies in. Preview the layout here, then write it as a Gazebo world.',
          options: [
            {label: 'Building size', icon: 'cube', type: 'seg', get: size, set: (v) => { [f.world.width, f.world.depth] = SIZES[v]; redraw(); },
              choices: [['small', 'Small'], ['medium', 'Medium'], ['large', 'Large']]},
            {label: 'Detail', icon: 'layers', type: 'seg', get: () => f.world.detail, set: (v) => { f.world.detail = v; redraw(); }, choices: [['basic', 'Basic'], ['decorated', 'Decorated'], ['full', 'Full']]},
            {label: 'Target difficulty', icon: 'target', type: 'seg', get: () => f.world.target_difficulty, set: (v) => { f.world.target_difficulty = v; redraw(); },
              choices: [['easy', 'Easy'], ['medium', 'Medium'], ['hard', 'Hard']]},
            {label: 'Hidden targets', icon: 'target', type: 'stepper', get: () => Number(f.world.min_targets), set: (v) => { f.world.min_targets = v; redraw(); }, min: 1, max: 8}],
          howto: {title: 'How it works', steps: [['Preview', 'Draws the layout in this window. Nothing is written.'], ['Generate', 'Writes the world file and reports its seed.'],
            ['Explore', 'Open it in Gazebo or capture a dataset from the full page.']]},
          run: 'Generate World', start: () => this.act('world', 'generate', this.worldOptions(f.world)),
        },
        vision: {
          about: 'Fly one drone by hand through the building while Ma\'s YOLO detector draws a box round every hidden target it sees, live in the camera window.',
          options: [environment('vision')],
          howto: {title: 'How to fly the drone', intro: 'When the camera window opens, click it, then:', keys: KEYS_MA52},
          run: 'Run Demo', start: () => this.act('vision', 'start', f.vision.scene ? {scene: f.vision.scene} : {}),
        },
        search: {
          about: 'Fan\'s planner searches a room by itself: it picks the next viewpoint, sweeps the floor with the camera and marks each cell searched until the room is covered.',
          options: [environment('search')],
          howto: {title: 'How to control the drone', intro: 'Wait for MANUAL READY, click the camera window, then:', keys: KEYS_SEARCH,
            note: 'Keep the camera window focused while it searches: clicking any other window pauses the search.'},
          run: 'Run Demo', start: () => this.act('search', 'start', f.search.scene ? {scene: f.search.scene} : {}),
        },
        slam: {
          about: 'One drone flies a scripted route through three rooms while Ahmad\'s LiDAR SLAM builds the map in RViz from scratch, with no ground truth.',
          options: [{label: 'Route loops', icon: 'loop', type: 'stepper', get: () => Number(f.slam.loops), set: (v) => { f.slam.loops = v; }, min: 0, max: 5,
            show: (v) => (v === 0 ? 'Until stopped' : String(v)), note: 'About 2.5 minutes of simulated time per loop.'}, gazebo('slam')],
          howto: {title: 'What you will see', steps: [['Start', 'Gazebo, the SLAM stack and RViz come up with the drone in room 1.'],
            ['Fly', 'The drone flies room 1 → 2 → 3 → 1 on its own.'], ['Map', 'In RViz the point cloud, OctoMap and estimated path grow as it flies.']]},
          run: 'Run Demo', start: () => this.act('slam', 'start', {loops: Number(f.slam.loops), gazebo_gui: !!f.slam.gazebo_gui}),
        },
        px4: {
          about: 'One PX4 drone in the test room. SLAM maps the room and Abdal\'s 3D-VFH navigator flies the drone to any point you click on the map.',
          options: [gazebo('px4'),
            {label: 'LiDAR', icon: 'layers', type: 'seg', get: () => f.px4.slow_machine, set: (v) => { f.px4.slow_machine = v; },
              choices: [[null, 'Auto'], [true, 'Light'], [false, 'Full']], note: 'Light (256×16 at 5 Hz) keeps a machine without a GPU in real time.'},
            {label: 'PX4 folder', icon: 'folder', type: 'text', get: () => f.px4.px4_dir, set: (v) => { f.px4.px4_dir = v; }, placeholder: 'Blank: PX4-Autopilot next to this repository'}],
          howto: {title: 'How to fly it', steps: [['Start', 'PX4, the DDS agent, SLAM and RViz come up.'], ['Wait', 'The grid map fills in as the lidar sees the room.'],
            ['Click', 'Click a white cell on the full page\'s map: the drone plans a route and flies it.']]},
          run: 'Start navigation demo', start: () => this.act('px4', 'start', {px4_dir: f.px4.px4_dir, gazebo_gui: !!f.px4.gazebo_gui, ...this.slowOption('px4')}),
          after: ['Open waypoint map', '#/demo/px4'],
        },
        combined: {
          about: 'Three drones map the building, share its risks and search for hidden targets.',
          art: 'hero', options: [], run: 'Launch Mission', start: () => this.launchFinal(),
          after: ['Watch live', '#/live'],
          howto: {title: 'What to expect', steps: [['Map the building', 'The drones build a shared map as they explore.'],
            ['Share the work', 'Mission Control assigns goals and slows the fleet in risky areas.'],
            ['Find the targets', 'Watch the camera detections and replay the mission afterwards.']]},
        },
        coordination: {
          about: 'Watch how three drones share the risk map and take turns at narrow passages.',
          href: '#/demo/coordination', options: [], run: 'Open replay',
          howto: {title: 'What to look for', steps: [['Shared risk map', 'See the mapped areas that affect flight speed.'],
            ['Passage waits', 'Jump to a recorded moment when one drone waits for another.']]},
        },
      };
    },
    modalState(id, setup) {
      if (setup.python) return {running: false, ready: this.served(), state: this.served() ? {label: 'Ready (Python)', tone: 'live'} : {label: 'Needs the server', tone: 'neutral'}, missing: []};
      const s = this.status && this.status[id]; const launch = s && s.launch;
      const running = !!(launch && ['starting', 'running', 'stopping'].includes(launch.state));
      return {running, stopping: !!(launch && launch.state === 'stopping'), ready: !!(s && s.ready), state: this.stateOf(id), launch,
        missing: s ? s.checks.filter((c) => !c.ok).map((c) => c.name) : []};
    },
    demoModal(id) {
      const b = pageInfo(id);
      const setup = b && this.demoSetups()[id];
      if (!setup) return null;
      const st = this.modalState(id, setup);
      const rerender = () => root.MCApp.render();
      const control = (o, i) => {
        const key = `m-${id}-${i}`;
        let input;
        if (o.type === 'seg') {
          input = h('div', {class: 'seg', role: 'radiogroup', 'aria-label': o.label}, o.choices.map(([value, text, disabled], j) => h('button', {type: 'button', role: 'radio',
            id: `${key}-${j}`, 'aria-checked': String(o.get() === value), class: o.get() === value ? 'on' : '', disabled: st.running || !!disabled,
            onclick: () => { o.set(value); rerender(); }}, text)));
        } else if (o.type === 'stepper') {
          const v = o.get();
          input = h('div', {class: 'stepper'},
            h('button', {type: 'button', id: `${key}-less`, 'aria-label': `Less: ${o.label}`, disabled: st.running || v <= o.min, onclick: () => { o.set(v - 1); rerender(); }}, '−'),
            h('output', {'aria-live': 'polite'}, o.show ? o.show(v) : String(v)),
            h('button', {type: 'button', id: `${key}-more`, 'aria-label': `More: ${o.label}`, disabled: st.running || v >= o.max, onclick: () => { o.set(v + 1); rerender(); }}, '+'));
        } else if (o.type === 'text') {
          const box = h('input', {type: 'text', id: key, value: o.get() || '', placeholder: o.placeholder || '', disabled: st.running, 'aria-label': o.label,
            oninput: () => o.set(box.value)});
          input = box;
        } else input = h('span', {class: 'm-info'}, o.value());
        return h('div', {class: `m-opt${o.type === 'text' ? ' wide' : ''}`},
          h('div', {class: 'm-opt-row'}, h('span', {class: 'm-ico', 'aria-hidden': 'true'}, ico(o.icon)), h('span', {class: 'm-label'}, o.label), input),
          o.note ? h('p', {class: 'm-note'}, o.note) : null);
      };
      const p = id === 'world' && this.preview;
      const artBox = h('div', {class: `m-art${p ? ' preview' : ''}`}, p ? this.previewSvg(p) : art(setup.art || id));
      const message = id === 'world' && p && /^Preview of seed/.test(this.messages[id] || '') ? '' : id === 'combined' ? this.messages.home : this.messages[id];   // the caption says it
      const runBtn = setup.href
        ? h('a', {class: 'm-run', href: setup.href}, h('span', {class: 'tri', 'aria-hidden': 'true'}), setup.run)
        : st.running
        ? h('button', {class: 'm-run stop', type: 'button', id: `m-${id}-stop`, disabled: st.stopping, onclick: () => this.stop(id)}, h('span', {class: 'sq', 'aria-hidden': 'true'}), st.stopping ? 'Stopping…' : 'Stop Demo')
        : h('button', {class: 'm-run', type: 'button', id: `m-${id}-run`, disabled: !this.served() || this.busy || !st.ready, onclick: () => setup.start()},
          h('span', {class: 'tri', 'aria-hidden': 'true'}), this.busy ? 'Starting…' : setup.run);
      const extra = id === 'world'
        ? h('button', {class: 'm-second', type: 'button', id: 'm-world-preview', disabled: !this.served(),
          onclick: () => { if (this.preview) { this.form.world.seed_mode = 'random'; } this.previewWorld(); }}, this.preview ? 'New layout' : 'Preview layout')
        : st.running && setup.after ? h('a', {class: 'm-second', href: setup.after[1]}, setup.after[0]) : null;
      const previous = document.getElementById(`launch-dialog-${id}-body`);
      const guideOpen = previous?.querySelector('details')?.open;
      const scrollTop = previous?.scrollTop || 0;
      const howto = setup.howto;
      const quickStart = {
        vision: 'Focus the camera window, press T to take off, then use WASD to move. Look for a box around the white target.',
        search: 'Wait for MANUAL READY. Focus the camera window, press T, wait for a steady hover, then press H to search. Keep the camera window focused.',
      }[id];
      const fullDemo = `#/demo/${id}`;
      const blocked = !setup.href && !st.ready && !st.running;
      const readiness = setup.href ? 'Final simulation replay'
        : !this.served() ? 'Mission Control server required'
        : st.stopping ? 'Stopping…'
        : st.running ? `${st.state.label}. ${message || ''}`.trim()
        : blocked ? (st.missing.length ? 'Setup required' : this.error ? 'Could not check setup' : 'Checking setup…')
        : message || 'Ready to run';
      const body = h('div', {class: 'launch-dialog-body', id: `launch-dialog-${id}-body`},
        h('div', {}, artBox, p ? h('p', {class: 'm-caption'},
          `Seed ${p.seed} · ${p.rooms.length} rooms · ${p.doors.length} doors · ${p.targets.length} targets. Generate writes this layout.`) : null),
        h('div', {class: 'launch-dialog-settings'},
          setup.options.length ? h('form', {class: 'm-options', onsubmit: (event) => event.preventDefault()}, setup.options.map(control)) : null,
          quickStart ? h('p', {class: 'launch-quickstart'}, quickStart) : null,
          h('details', {class: 'launch-guide', open: guideOpen},
            h('summary', {id: `launch-dialog-${id}-guide`}, howto.keys ? 'Keyboard controls' : howto.title),
            howto.intro ? h('p', {class: 'm-intro'}, howto.intro) : null,
            howto.keys ? h('dl', {class: 'keys'}, howto.keys.map(([key, text]) => [h('dt', {}, keycaps(key)), h('dd', {}, text)]))
              : h('ol', {class: 'm-steps'}, howto.steps.map(([title, text]) => h('li', {}, h('b', {}, title), h('span', {}, text)))),
            howto.note ? h('p', {class: 'm-intro'}, howto.note) : null)));
      const close = () => this.closeModal();
      const dialog = h('section', {class: 'modal launch-dialog', role: 'dialog', 'aria-modal': 'true', 'aria-labelledby': 'modal-title',
        tabindex: '-1', id: 'demo-modal', onkeydown: (event) => this.trapFocus(event)},
        h('header', {class: 'launch-dialog-head'},
          h('button', {class: 'm-close', type: 'button', id: 'm-close', 'aria-label': 'Close', onclick: close}, '×'),
          h('h2', {id: 'modal-title'}, b.title),
          h('p', {}, id === 'vision' ? 'Fly a drone and watch Ma’s YOLO detector mark hidden targets in the camera feed.' : setup.about)),
        body,
        h('footer', {class: 'launch-dialog-footer'},
          h('div', {},
            h('p', {class: `m-status${blocked ? ' warn' : ''}`, role: 'status'}, readiness),
            setup.href ? null : h('a', {class: 'm-full', id: `launch-dialog-${id}-settings`, href: fullDemo},
              blocked && st.missing.length ? 'View requirements' : 'Advanced settings')),
          h('div', {class: 'launch-dialog-actions'}, extra, runBtn)));
      if (scrollTop) requestAnimationFrame(() => { body.scrollTop = scrollTop; });
      const scrim = h('div', {class: `modal-scrim${this.modalShown === id ? '' : ' enter'}`, onclick: (event) => { if (event.target === scrim) close(); }}, dialog);
      this.modalShown = id;
      return scrim;
    },
    closeModal() {
      this.modalShown = null;
      root.MCApp.go('#/home');
    },
    focusModal() {
      const route = root.MCApp.state.route;
      if (route.modal) { this.modalOpener = route.modal; requestAnimationFrame(() => { const d = document.getElementById('demo-modal'); if (d && !d.contains(document.activeElement)) d.focus(); }); return; }
      this.modalShown = null;
      const opener = this.modalOpener === 'combined' ? document.getElementById('review-final-mission')
        : this.modalOpener && document.querySelector(`.view-demo[data-demo="${this.modalOpener}"]`);
      if (opener) opener.focus({preventScroll: true});
      this.modalOpener = null;
    },
    trapFocus(event) {
      if (event.key === 'Escape') { event.preventDefault(); this.closeModal(); return; }
      if (event.key !== 'Tab') return;
      const items = [...event.currentTarget.querySelectorAll('button:not(:disabled), a[href], input:not(:disabled), summary')];
      if (!items.length) return;
      const first = items[0]; const last = items[items.length - 1];
      if (event.shiftKey && (document.activeElement === first || document.activeElement === event.currentTarget)) { event.preventDefault(); last.focus(); }
      else if (!event.shiftKey && document.activeElement === last) { event.preventDefault(); first.focus(); }
    },

    // ---------- Home: the launch screen ----------
    // One hero card launches the final mission with three choices (mission, target difficulty, hidden targets);
    // the six developers' demos sit under it. Advanced options stay on the Final Mission page (#/demo/combined).
    viewHome() {
      const c = this.form.combined;
      const s = this.status && this.status.combined; const launch = s && s.launch;
      const live = !!(launch && ['starting', 'running'].includes(launch.state));
      const stopping = !!(launch && launch.state === 'stopping');
      const seg = (label, icon, key, choices) => h('div', {class: 'opt'}, h('div', {class: 'opt-label'}, h('span', {'aria-hidden': 'true', class: 'opt-ico'}, icon), label),
        h('div', {class: 'seg', role: 'radiogroup', 'aria-label': label}, choices.map(([value, text]) => h('button', {type: 'button', role: 'radio',
          'aria-checked': String(c[key] === value), class: c[key] === value ? 'on' : '', disabled: live,
          onclick: () => { c[key] = value; root.MCApp.render(); }}, text))));
      const targets = Number(c.min_targets || 3);
      const stepper = h('div', {class: 'opt'}, h('div', {class: 'opt-label'}, h('span', {'aria-hidden': 'true', class: 'opt-ico'}, '◎'), 'Hidden targets'),
        h('div', {class: 'stepper'},
          h('button', {type: 'button', 'aria-label': 'Fewer targets', disabled: live || targets <= 1, onclick: () => { c.min_targets = targets - 1; root.MCApp.render(); }}, '−'),
          h('output', {'aria-live': 'polite'}, String(targets)),
          h('button', {type: 'button', 'aria-label': 'More targets', disabled: live || targets >= 6, onclick: () => { c.min_targets = targets + 1; root.MCApp.render(); }}, '+')));
      const launchBtn = live
        ? h('a', {class: 'launch', href: '#/live'}, h('span', {class: 'tri', 'aria-hidden': 'true'}), 'Watch Live')
        : h('button', {class: 'launch', type: 'button', disabled: !this.served() || this.busy || stopping || (s && !s.ready),
          onclick: () => this.launchFinal()}, h('span', {class: 'tri', 'aria-hidden': 'true'}), this.busy ? 'Launching…' : 'Launch Mission');
      const note = !this.served() ? 'Start python3 mission_server.py --open to launch missions from this page.'
        : stopping ? 'The last mission is shutting down…'
        : this.messages.home || '';
      const hero = h('section', {class: 'hero'},
        h('div', {class: 'hero-art'}, art('hero')),
        h('div', {class: 'hero-copy'},
          h('h2', {}, 'Final Mission', h('br'), 'Meccha Chameleon Hide & Seek'),
          h('p', {}, 'Map an unknown building, coordinate three UAVs and locate hidden targets.'),
          h('div', {class: 'options'},
            seg('Mission', '⚑', 'search', [['targets', 'Find targets'], ['full', 'Full search']]),
            seg('Difficulty', '◈', 'target_difficulty', [['easy', 'Easy'], ['medium', 'Medium'], ['hard', 'Hard']]),
            stepper),
          h('div', {class: 'launch-row'}, launchBtn,
            live ? h('button', {class: 'link-btn', type: 'button', onclick: () => this.stop('combined')}, 'Stop mission') : null,
            h('a', {class: 'link-btn', href: '#/live'}, 'Replays'),
            h('a', {class: 'link-btn', id: 'review-final-mission', href: '#/home/combined'}, 'Review mission'),
            h('a', {class: 'link-btn', href: '#/demo/combined'}, 'Advanced settings')),
          note ? h('p', {class: 'hero-note', role: 'status'}, note) : null));
      const card = (b) => h('article', {class: 'dev'},
        h('div', {class: 'dev-art'}, art(b.id)),
        h('div', {class: 'dev-copy'}, h('h3', {}, b.title), h('div', {class: 'dev-name'}, b.owner),
          h('a', {class: 'view-demo', id: `view-demo-${b.id}`, href: `#/home/${b.id}`, 'data-demo': b.id}, h('span', {class: 'tri', 'aria-hidden': 'true'}), 'View demo')));
      const modal = root.MCApp.state.route.modal;
      return h('div', {class: 'home'},
        root.MCLive.heading(h('h1', {}, 'Multi-Agent UAV'), 'Collaborative Searching', {home: true}),
        hero,
        h('nav', {class: 'devs', 'aria-label': 'Developer demos'}, BUTTONS.filter((b) => b.id !== 'combined').map(card)),
        modal ? this.demoModal(modal) : null);
    },
    async launchFinal() {
      const c = this.form.combined;
      const options = {seed_mode: 'random', drones: 3, detector: true, mode: c.search === 'full' ? 'explore' : c.search === 'rooms' ? 'rooms' : 'explore',
        full_search: c.search === 'full', target_difficulty: c.target_difficulty || 'easy', min_targets: Number(c.min_targets || 3),
        extra_target_chance: 0, ...this.slowOption('combined')};
      if (c.fleet_plan) options.fleet_plan = c.fleet_plan;
      if (this.busy) return;
      this.busy = true; this.messages.home = 'Generating the building and starting the fleet…'; root.MCApp.render();
      try {
        await this.post('/api/demos/combined/start', {action: 'mission', options});
        this.messages.home = '';
        this.busy = false;
        root.MCApp.go('#/live');
      } catch (error) { this.messages.home = `Not started: ${error.message}`; this.busy = false; root.MCApp.render(); }
      this.refresh();
    },
    async loadPlans() {      // James's evolved fleet plans: the final mission flies the best 3-drone one by default
      if (this.plans) return;
      try {
        const e = await fetch('/api/evolution', {cache: 'no-store'});
        this.plans = e.ok ? (await e.json()).filter((p) => p.state === 'finished') : [];
      } catch (error) { this.plans = []; }
      if (this.form.combined.fleet_plan === undefined) {
        const best = this.plans.filter((p) => p.config && p.config.drones === 3).sort((a, b) => a.best_val - b.best_val)[0];
        this.form.combined.fleet_plan = best ? best.id : '';
      }
    },

    // ---------- Pages ----------
    viewDemo(name) {
      const views = {world: this.viewWorld, vision: this.viewVision, search: this.viewSearch, slam: this.viewSlam, px4: this.viewPx4,
        strategy: this.viewStrategy, combined: this.viewCombined, coordination: () => root.MCCoordination.view(this)};
      if (!views[name]) return h('div', {}, h('h1', {}, 'Unknown demo'));
      return views[name].call(this);
    },

    viewWorld() {
      const w = this.form.world; const d = this.form.dataset;
      const seedRadio = (mode, label) => { const input = h('input', {type: 'radio', name: 'seed_mode', value: mode, onchange: () => { w.seed_mode = mode; root.MCApp.render(); }}); input.checked = w.seed_mode === mode; return h('label', {class: 'toggle'}, input, label); };
      const entry = this.logs.world; const result = entry && entry.result; const record = entry && entry.launch.record;
      const s = this.status && this.status.world; const launch = s && s.launch;
      const running = launch && ['starting', 'running', 'stopping'].includes(launch.state);
      const form = h('form', {class: 'panel', onsubmit: (e) => e.preventDefault()}, h('h2', {}, 'World'),
        h('div', {class: 'chips', role: 'radiogroup', 'aria-label': 'Seed'}, seedRadio('random', 'Random seed'), seedRadio('explicit', 'Explicit seed'),
          w.seed_mode === 'explicit' ? this.field('world', 'seed', 'Seed', {type: 'number', min: '0', max: '2147483647'}) : null),
        h('div', {class: 'form-grid'}, this.field('world', 'width', 'Width (m, x)', {type: 'number', step: '0.5', min: '6'}),
          this.field('world', 'depth', 'Depth (m, y)', {type: 'number', step: '0.5', min: '6'}),
          this.field('world', 'min_room', 'Smallest room side (m)', {type: 'number', step: '0.5'}),
          this.field('world', 'max_room', 'Rooms above this are split (m)', {type: 'number', step: '0.5'}),
          this.field('world', 'min_targets', 'Fewest targets', {type: 'number', min: '0', max: '20'}),
          this.field('world', 'detail', 'Detail', {options: ['basic', 'decorated', 'full']}),
          this.field('world', 'target_difficulty', 'Target difficulty', {options: ['easy', 'medium', 'hard']})),
        h('div', {class: 'chips'}, this.field('world', 'no_furniture', 'No furniture (no Fuel download)', {type: 'checkbox'}),
          this.field('world', 'colour_rooms', 'Tint rooms by type', {type: 'checkbox'}),
          this.field('world', 'use_for_simulator', 'Write to world.sdf for start.py', {type: 'checkbox'})),
        h('div', {class: 'chips'},
          h('button', {class: 'btn', type: 'button', disabled: !this.served() || running, onclick: () => this.act('world', 'control_panel', {})}, 'Open native control panel'),
          h('button', {class: 'btn', type: 'button', disabled: !running, onclick: () => this.stop('world')}, 'Stop')));
      const datasetForm = h('form', {class: 'panel', onsubmit: (e) => e.preventDefault()}, h('h2', {}, 'Small dataset'),
        h('div', {class: 'form-grid'}, this.field('dataset', 'mode', 'Photograph', {options: ['objects', 'rooms']}),
          this.field('dataset', 'count', 'Images per class (1–50)', {type: 'number', min: '1', max: '50'}),
          this.field('dataset', 'scan', 'Seeds to plan from (1–3000)', {type: 'number', min: '1', max: '3000'}),
          this.field('dataset', 'names', 'Assets or room types (comma separated, empty = all)')),
        this.field('dataset', 'plan_only', 'Plan only (no Gazebo, no seeds recorded)', {type: 'checkbox'}),
        h('p', {class: 'small muted'}, 'capture_dataset.py picks its own unused world seeds and records them in used_seeds.txt, shared with the control panel.'),
        h('button', {class: 'btn primary', type: 'button', disabled: !this.served() || running || this.busy, onclick: () => {
          const names = d.names.split(',').map((x) => x.trim()).filter(Boolean);
          this.act('world', 'dataset', {mode: d.mode, count: Number(d.count), scan: Number(d.scan), plan_only: !!d.plan_only, [d.mode === 'objects' ? 'assets' : 'types']: names});
        }}, 'Capture dataset'));
      const outputs = h('section', {class: 'panel'}, h('h2', {}, 'Resolved seed and outputs'),
        record ? kv([['Action', entry.launch.action], ['Seed', record.seed !== undefined ? `${record.seed} (${record.seed_mode})` : '—'], ['World file', record.world_file || (result && result.world_file)],
          ['Rooms / doors', result && result.rooms !== undefined ? `${result.rooms} rooms, ${result.doors} doors` : '—'], ['Dataset folder', record.output], ['Images saved', result && result.images !== undefined ? result.images : '—'],
          ['Used seeds file', record.used_seeds]]) : h('p', {class: 'muted'}, 'Generate a world or capture a dataset to see the resolved seed and output locations.'));
      const view = this.worldView || '3d';
      const previewing = view === 'preview';
      const in3D = view === '3d';
      const layout = previewing ? this.preview : this.worldLayout;
      const switchView = (view) => { this.worldView = view; root.MCApp.render(); };
      const savedFile = this.worldLayoutFile || 'world.sdf';
      const chooseFile = h('select', {id: 'world-layout-file', 'aria-label': 'Saved world file',
        onchange: async (event) => {
          const file = event.target.value;
          this.worldCamera = null;
          if (previewing) this.worldView = '3d';
          const loading = this.loadWorldLayout(file, true);
          root.MCApp.render();
          await loading;
          root.MCApp.render();
        }}, (this.worldLayout?.files || [savedFile]).map((file) => new Option(file, file, false, file === savedFile)));
      const tab = (view, label, disabled) => h('button', {class: 'mc-btn', type: 'button',
        'aria-pressed': String((this.worldView || '3d') === view), disabled, onclick: () => switchView(view)}, label);
      return h('div', {class: 'world-viewer'},
        h('h1', {}, 'World & Dataset'),
        h('div', {class: 'world-viewer-toolbar'},
          h('div', {class: 'chips', role: 'group', 'aria-label': 'Layout source'}, tab('3d', '3D view'), tab('saved', 'Top-down layout'), tab('preview', 'Generator preview', !this.preview)),
          h('button', {class: 'mc-btn', type: 'button', id: 'world-preview-layout', disabled: !this.served(), onclick: () => this.previewWorld()}, 'Preview layout'),
          h('button', {class: 'mc-btn primary', type: 'button', id: 'world-generate', disabled: !this.served() || running || this.busy,
            onclick: () => this.act('world', 'generate', this.worldOptions(w))}, 'Generate world'),
          h('button', {class: 'mc-btn', type: 'button', id: 'world-open-gazebo', disabled: !this.served() || running || (!this.worldLayout && this.worldLayoutError),
            onclick: () => this.act('world', 'view', {world_file: savedFile})}, 'Open in Gazebo')),
        h('div', {class: 'world-viewer-grid'},
          h('section', {class: 'world-viewer-card world-map-card'},
            h('h2', {}, previewing ? 'Generator preview' : in3D ? 'Gazebo world · 3D' : 'Gazebo layout'),
            h('p', {}, previewing ? 'Top-down preview · unsaved' : `${in3D ? '3D cutaway' : 'Top-down geometry'} from ${savedFile}`),
            h('div', {class: 'world-map-viewport'}, layout ? (previewing ? this.previewSvg(layout, true) : in3D ? this.worldScene(layout) : this.savedWorldSvg(layout))
              : h('p', {role: 'status'}, this.worldLayoutError || (this.served() ? 'Loading the saved world…' : 'Start Mission Control to view a saved world.'))),
            layout && in3D ? h('div', {class: 'world-3d-controls'},
              h('span', {}, 'Drag or use arrow keys to orbit. Use + and − to zoom. Mesh assets use simplified shapes.'),
              h('button', {class: 'mc-btn', type: 'button', onclick: () => { this.worldCamera = null; root.MCApp.render(); }}, 'Reset view')) : null,
            layout ? h('div', {class: 'world-map-key'}, h('span', {class: 'world-key-wall'}, 'Walls'),
              h('span', {class: 'world-key-target'}, 'Targets'), h('span', {class: 'world-key-spawn'}, 'Drone starts')) : null),
          h('div', {class: 'world-viewer-sidebar'},
            h('section', {class: 'world-viewer-card'}, h('h2', {}, 'World details'),
              h('label', {class: 'field'}, 'Saved Gazebo world', chooseFile),
              layout ? kv([previewing ? ['Seed', layout.seed] : ['Source', layout.file],
                previewing || layout.rooms.length ? ['Rooms', layout.rooms.length] : null,
                previewing ? ['Doors', layout.doors.length] : null,
                ['Targets', layout.targets.length], ['Drone starts', layout.spawns.length]]) : null,
              this.message && (previewing || !this.message.startsWith('Preview of seed')) ? h('p', {role: 'status'}, this.message) : null),
            this.setupDisclosure('world-layout-settings', 'World settings', form),
            this.setupDisclosure('world-layout-dataset', 'Dataset capture', datasetForm),
            this.setupDisclosure('world-layout-outputs', 'Saved outputs', outputs),
            this.setupDisclosure('world-layout-checks', 'System checks and installation', this.checks('world')),
            this.setupDisclosure('world-layout-logs', 'Run details and logs', this.launchPanel('world')))));
    },

    worldScene(layout) {
      this.worldCamera ||= {yaw: -.65, pitch: .95, zoom: 1};
      return root.MCWorldScene.canvas(layout, this.worldCamera, (orbiting) => { this.worldOrbiting = orbiting; });
    },

    savedWorldSvg(layout) {
      const [left, bottom, right, top] = layout.bounds;
      const width = right - left; const height = top - bottom;
      const ns = 'http://www.w3.org/2000/svg';
      const svg = document.createElementNS(ns, 'svg');
      svg.setAttribute('viewBox', `${left - .5} ${-top - .5} ${width + 1} ${height + 1}`);
      svg.setAttribute('role', 'img');
      svg.setAttribute('aria-label', `Gazebo floor plan for ${layout.file}`);
      const add = (tag, attrs, text) => {
        const node = document.createElementNS(ns, tag);
        for (const [key, value] of Object.entries(attrs)) node.setAttribute(key, value);
        if (text) node.textContent = text;
        svg.append(node);
      };
      add('rect', {x: left, y: -top, width, height, fill: '#263653'});
      for (const room of layout.rooms) {
        add('rect', {x: room.x, y: -room.y - room.h, width: room.w, height: room.h, fill: '#314769'});
        add('text', {x: room.x + room.w / 2, y: -room.y - room.h / 2, fill: '#fff',
          'text-anchor': 'middle', 'font-size': '.33'}, room.type);
      }
      for (const [x0, y0, x1, y1] of layout.walls) {
        add('rect', {x: x0, y: -y1, width: x1 - x0, height: y1 - y0, fill: '#e6ebf7'});
      }
      for (const target of layout.targets) add('circle', {cx: target.x, cy: -target.y, r: '.18', fill: '#ef6a60'});
      layout.spawns.forEach((spawn, i) => {
        add('rect', {x: spawn.x - .15, y: -spawn.y - .15, width: '.3', height: '.3', rx: '.05', fill: '#8bbaf2'});
        add('text', {x: spawn.x + .28, y: -spawn.y + .14, fill: '#e6ebf7', 'font-size': '.33'}, `D${i + 1}`);
      });
      return svg;
    },

    previewSvg(p, themed = false) {
      const xs = p.rooms.flatMap((r) => [r.x, r.x + r.w]); const ys = p.rooms.flatMap((r) => [r.y, r.y + r.h]);
      const minX = Math.min(...xs); const maxX = Math.max(...xs); const minY = Math.min(...ys); const maxY = Math.max(...ys);
      const sc = 600 / Math.max(1, maxX - minX); const H = (maxY - minY) * sc + 20;
      const X = (x) => 10 + (x - minX) * sc; const Y = (y) => H - 10 - (y - minY) * sc;
      const ns = 'http://www.w3.org/2000/svg';
      const svg = document.createElementNS(ns, 'svg'); svg.setAttribute('viewBox', `0 0 620 ${H}`); svg.setAttribute('role', 'img');
      svg.setAttribute('aria-label', `Preview of seed ${p.seed}: ${p.rooms.length} rooms, ${p.doors.length} doors, ${p.targets.length} targets`);
      svg.style.width = '100%'; svg.style.background = '#fff';
      const add = (tag, attrs, textValue) => { const n = document.createElementNS(ns, tag); for (const [k, v] of Object.entries(attrs)) n.setAttribute(k, v); if (textValue) n.textContent = textValue; svg.append(n); return n; };
      for (const r of p.rooms) add('rect', {x: X(r.x), y: Y(r.y + r.h), width: r.w * sc, height: r.h * sc, fill: themed ? '#314769' : r.type === 'corridor' ? '#f4f4f4' : '#fff', stroke: themed ? '#e6ebf7' : '#111', 'stroke-width': 2});
      for (const d of p.doors) {
        const [x1, y1, x2, y2] = d.axis === 'x' ? [d.coord, d.centre - 0.45, d.coord, d.centre + 0.45] : [d.centre - 0.45, d.coord, d.centre + 0.45, d.coord];
        add('line', {x1: X(x1), y1: Y(y1), x2: X(x2), y2: Y(y2), stroke: themed ? '#314769' : '#fff', 'stroke-width': 5});
      }
      for (const items of p.furniture) for (const f of items) add('rect', {x: X(f.rect[0]), y: Y(f.rect[3]), width: (f.rect[2] - f.rect[0]) * sc, height: (f.rect[3] - f.rect[1]) * sc, fill: themed ? '#91a0be' : '#ddd'});
      for (const r of p.rooms) add('text', {x: X(r.x + r.w / 2), y: Y(r.y + r.h / 2), 'text-anchor': 'middle', 'font-size': 11, fill: themed ? '#fff' : '#333', 'paint-order': 'stroke', stroke: themed ? '#314769' : '#fff', 'stroke-width': 3}, r.type);
      for (const t of p.targets) add('circle', {cx: X(t.x), cy: Y(t.y), r: 5, fill: themed ? '#ef6a60' : '#c22d1a'});
      p.spawns.forEach((s, i) => { add('rect', {x: X(s.x) - 5, y: Y(s.y) - 5, width: 10, height: 10, fill: themed ? '#8bbaf2' : '#111'}); add('text', {x: X(s.x) + 8, y: Y(s.y) + 4, 'font-size': 11}, `drone_${i}`); });
      return svg;
    },

    viewVision() {
      const s = this.status && this.status.vision;
      const scope = s && s.model_scope;
      const missing = s ? s.checks.filter((check) => !check.ok) : [];
      const scene = this.form.vision?.scene || (s && s.scene);
      const running = s && s.launch && ['starting', 'running', 'stopping'].includes(s.launch.state);
      const blocked = this.served() && s && !s.ready;
      const status = !this.served() ? 'Mission Control server required'
        : running ? this.stateOf('vision').label
        : blocked ? 'Setup required'
        : s ? 'Ready to run'
        : this.error ? 'Could not check setup' : 'Checking setup…';
      return h('div', {class: 'vision-requirements'},
        h('header', {},
          h('h1', {}, 'Vision setup'),
          h('p', {}, 'Check what this machine needs to run Ma’s live camera demo.')),
        h('div', {class: 'vision-requirements-grid'},
          h('section', {class: 'vision-setup-card', 'aria-labelledby': 'vision-setup-status'},
            h('h2', {id: 'vision-setup-status', class: blocked ? 'vision-blocked' : null}, status),
            !this.served() ? h('p', {}, 'Start Mission Control with ', h('code', {}, 'python3 mission_server.py --open'), '.') : null,
            blocked && missing.length ? h('ul', {class: 'vision-blockers'},
              missing.map((check) => h('li', {}, check.name.replaceAll('`', '')))) : null,
            scene ? h('p', {class: 'vision-environment'}, 'Environment · ', scene === 'generated' ? 'Generated building' : 'MA52 scene') : null,
            this.controls('vision', 'start', scene ? {scene} : {}, 'Run Demo', !!(s && s.ready)),
            !s?.launch && this.message ? h('p', {role: 'status'}, this.message) : null),
          h('div', {class: 'vision-setup-art'}, art('vision'))),
        h('div', {class: 'vision-requirements-more'},
          s ? this.setupDisclosure('vision-system-checks', 'System checks and installation', this.checks('vision')) : null,
          this.setupDisclosure('vision-flight-controls', 'Keyboard controls', this.keyTable(KEYS_MA52)),
          scope ? this.setupDisclosure('vision-detector-details', 'Detector details', kv([
            ['Classes', Object.entries(scope.classes || {}).map(([k, v]) => `${k}: ${v}`).join(', ')],
            ['Recorded in', scope.source], ['Limit', scope.note]])) : null,
          s?.launch ? this.setupDisclosure('vision-run-details', 'Run details and logs', this.launchPanel('vision')) : null));
    },

    viewSearch() {
      const s = this.status && this.status.search; const entry = this.logs.search; const result = entry && entry.result;
      const sources = s && s.sources; const generated = s && s.scene === 'generated';
      return this.page('search', generated ? 'Watch Fan’s planner search a room in the generated building.' : 'Watch Fan’s planner search a room in the MA52 scene.',
        ['The camera window (controls below) and RViz with room coverage, search priorities, the current viewpoint and target observations.', 'A completion badge in the camera window and "COVERAGE COMPLETE" in RViz when the room is done.', 'Results in mission_planner_handoff/mission_planner/outputs/search_*/.'],
        [h('section', {class: 'panel'}, h('h2', {}, 'Start room search'),
          this.controls('search', 'start', this.form.search?.scene ? {scene: this.form.search.scene} : {}, 'Run Demo', !!s?.ready),
          h('p', {}, 'Wait for MANUAL READY, focus the camera window, then press T. Once the drone is hovering steadily, press H to search. Keep the camera window focused.'),
          this.setupDisclosure('search-setup-keys', 'Keyboard controls', this.keyTable(KEYS_SEARCH))),
          h('section', {class: 'panel'}, h('h2', {}, 'Pose and map sources'),
            sources ? kv([['Pose', sources.pose_source], ['Map', sources.map_source], ['ROS domain', sources.ros_domain_id], ['Note', sources.note]]) : h('p', {class: 'muted'}, 'Reading…')),
          h('section', {class: 'panel'}, h('h2', {}, 'Search result'), result && result.output ? kv([['Output folder', result.output], ['Planner state', result.state], ['Coverage', typeof result.coverage === 'number' ? `${(result.coverage * 100).toFixed(1)} %` : '—'],
            ['Room', result.region], ['Reason', result.reason], ['Map / frame', `${result.map_source || '—'} / ${result.frame || '—'}`], ['Launcher stages', (result.stages || []).join(' → ')]]) : h('p', {class: 'muted'}, 'No search folder from this launch yet.')),
          this.launchPanel('search')]);
    },

    viewSlam() {
      return this.page('slam', 'Watch the LiDAR map grow in RViz as the drone flies through three rooms.',
        ['Gazebo (optional window) with the drone flying room1 → room2 → room3 → room1.', 'RViz fixed on map: /map/cloud, OctoMap occupied cells and the estimated trajectory /map/drone1/path.',
          'TF map → drone1/odom (slam_backend) → drone1/base_link (KISS-ICP): SLAM owns the chain; publish_gt_tf is false.'],
        [h('form', {class: 'panel', onsubmit: (e) => e.preventDefault()}, h('h2', {}, 'Options'), h('div', {class: 'form-grid'},
          this.field('slam', 'loops', 'Route loops (0 = forever)', {type: 'number', min: '0', max: '5'})), this.field('slam', 'gazebo_gui', 'Show the Gazebo window', {type: 'checkbox'}),
        this.controls('slam', 'start', () => ({loops: Number(this.form.slam.loops), gazebo_gui: !!this.form.slam.gazebo_gui}), 'Run Demo', !!this.status?.slam?.ready),
        h('p', {class: 'small muted'}, 'The route takes about 2.5 minutes of simulated time per loop. Ground truth stays on /drone1/ground_truth/* for evaluation only.')),
        this.launchPanel('slam')]);
    },

    gridPanel(running) {
      const canvas = h('canvas', {id: 'px4-grid', width: 640, height: 120, 'aria-label': 'Grid map of the SLAM map. Click a free cell to fly there.',
        style: 'max-width: 100%; cursor: crosshair; border: 1px solid var(--line); border-radius: 8px; display: block;',
        onclick: (e) => running && this.gridClick(canvas, e),
        onmousemove: (e) => { const point = this.gridPoint(canvas, e); const out = document.getElementById('px4-grid-readout');
          if (out) out.textContent = point ? `x ${point.x}, y ${point.y}${point.blocked ? ' (blocked)' : point.unseen ? ' (not seen yet)' : ''}` : ''; }});
      this.drawGrid(canvas);
      const flying = !!(this.grid && this.grid.active && /^flying/.test(this.grid.status || ''));
      return h('section', {class: 'panel'}, h('h2', {}, 'Grid map: click a cell to fly there'),
        h('p', {class: 'small'}, 'The SLAM map flattened to 0.2 m cells at cruise height (1.5 m). White: seen by the lidar and empty. Black: walls. Grey: too close to a wall for the drone. Pale blue: not seen yet. Click a white cell: the drone (red, with its heading) plans an A* route through seen space, flies it through the 3D-VFH navigator and replans at each corner; a cell it cannot reach is refused.'),
        h('p', {class: 'small', id: 'px4-grid-status', role: 'status'}, this.gridStatus()),
        this.gridNote ? h('p', {class: 'small', role: 'alert'}, this.gridNote) : null, canvas,
        h('div', {class: 'chips'}, h('span', {class: 'small muted', id: 'px4-grid-readout'}),
          h('button', {class: 'btn', type: 'button', disabled: !running || !flying, onclick: () => this.act('px4', 'grid_cancel', {})}, 'Stop and hold')));
    },

    viewPx4() {
      const goalEntry = this.logs['px4-goal']; const result = goalEntry && goalEntry.result;
      const s = this.status && this.status.px4; const running = s && s.launch && ['starting', 'running'].includes(s.launch.state);
      const goalRunning = goalEntry && ['starting', 'running'].includes(goalEntry.launch.state);
      return this.page('px4', 'Start a PX4 drone, wait for the map to fill, then choose a reachable waypoint.',
        ['Gazebo with the PX4 x500 in the test room, and RViz with the SLAM map.', 'Waypoint feedback (current x, y, z) from /target_setpoint_coordinates.', 'The action result: reached and holding, or blocked.'],
        [h('form', {class: 'panel', onsubmit: (e) => e.preventDefault()}, h('h2', {}, 'Start'), this.field('px4', 'px4_dir', 'PX4-Autopilot checkout path', {placeholder: '/home/you/PX4-Autopilot'}),
          this.field('px4', 'gazebo_gui', 'Show the Gazebo window', {type: 'checkbox'}), this.slowToggle('px4'),
          this.controls('px4', 'start', () => ({px4_dir: this.form.px4.px4_dir, gazebo_gui: !!this.form.px4.gazebo_gui, ...this.slowOption('px4')}), 'Start navigation demo', !!s?.ready),
          h('p', {class: 'small muted'}, 'The root simulator (python3 start.py) is a separate entry point and is not changed.')),
        this.gridPanel(running),
        h('form', {class: 'panel', onsubmit: (e) => e.preventDefault()}, h('h2', {}, 'Waypoint (map frame, metres)'),
          h('p', {class: 'small'}, 'Check in RViz that the map and drone1/base_link transform are there, then pick a reachable point on the map.'),
          h('div', {class: 'form-grid'}, this.field('goal', 'x', 'x', {type: 'number', step: '0.1'}), this.field('goal', 'y', 'y', {type: 'number', step: '0.1'}), this.field('goal', 'z', 'z', {type: 'number', step: '0.1', min: '0.2', max: '5'})),
          h('div', {class: 'chips'}, h('button', {class: 'btn primary', type: 'button', disabled: !running || goalRunning, onclick: () => this.act('px4', 'goal', {x: Number(this.form.goal.x), y: Number(this.form.goal.y), z: Number(this.form.goal.z)})}, 'Send waypoint'),
            h('button', {class: 'btn', type: 'button', disabled: !goalRunning, onclick: () => this.stop('px4', true)}, 'Cancel waypoint'))),
        h('section', {class: 'panel'}, h('h2', {}, 'Waypoint result'), result ? kv([['Goal', JSON.stringify(goalEntry.launch.record.goal)], ['Accepted', result.rejected ? 'rejected' : result.accepted ? 'yes' : 'waiting'],
          ['Latest feedback', result.feedback.length ? result.feedback[result.feedback.length - 1].map((v) => v.toFixed(2)).join(', ') : '—'],
          ['Result', result.result ? `${result.result}${result.outcome ? ` (${result.outcome})` : ''}` : 'pending'], ['Action status', result.status]]) : h('p', {class: 'muted'}, 'No waypoint sent yet.')),
        this.launchPanel('px4'), goalEntry ? this.launchPanel('px4', 'px4-goal') : null]);
    },

    viewStrategy() {
      const lab = root.MCLab;
      return h('div', {}, h('div', {class: 'head-row'}, h('h1', {}, 'James · Strategy Race'), chip(this.served() ? 'Ready (Python)' : 'Replays only', this.served() ? 'live' : 'neutral')),
        h('p', {class: 'muted'}, 'Runs strategy_search through strategy_jobs.StrategyJobs (mock missions in Python, no ROS). The optimiser seed drives breeding; the development and validation timing seeds choose the scenario variants.'),
        h('div', {class: 'chips'}, h('a', {class: 'btn primary', href: '#/all', style: 'text-decoration:none'}, 'Open race lanes (role and task timeline)'),
          h('a', {class: 'btn', href: '#/opt', style: 'text-decoration:none'}, 'Race results and promotion')),
        lab ? lab.panel(true) : null);
    },

    viewCombined() {
      const c = this.form.combined; const s = this.status && this.status.combined;
      const launch = s && s.launch; const live = launch && ['starting', 'running'].includes(launch.state);
      const seedRadio = (mode, label) => { const input = h('input', {type: 'radio', name: 'combined_seed', value: mode, onchange: () => { c.seed_mode = mode; root.MCApp.render(); }}); input.checked = c.seed_mode === mode; return h('label', {class: 'toggle'}, input, label); };
      const missionOptions = () => {
        const text = (c.rooms || 'all').trim();
        const rooms = text.toLowerCase() === 'all' ? 'all' : text.split(',').map((r) => r.trim()).filter(Boolean);
        const o = {seed_mode: c.seed_mode, drones: Number(c.drones), detector: !!c.detector, ...this.slowOption('combined'),
          mode: c.search === 'rooms' ? 'rooms' : 'explore', full_search: c.search === 'full'};
        if (c.search === 'rooms') o.rooms = rooms;
        if (c.fleet_plan) o.fleet_plan = c.fleet_plan;
        if (c.seed_mode === 'explicit') o.seed = Number(c.seed);
        return o;
      };
      const watch = h('a', {class: 'btn', href: '#/live'}, live ? 'Watch live' : 'Open Mission Control');
      const mission = h('form', {class: 'panel', onsubmit: (event) => event.preventDefault()},
        h('h2', {}, 'Mission settings'),
        h('div', {class: 'form-grid'},
          h('label', {class: 'field'}, 'Mission', (() => {
            const choices = [['targets', 'Find hidden targets'], ['full', 'Full search'], ['rooms', 'Known floor plan']];
            const select = h('select', {id: 'combined-mission-mode', 'aria-label': 'Mission', onchange: () => { c.search = select.value; root.MCApp.render(); }},
              choices.map(([value, label]) => new Option(label, value, false, c.search === value)));
            return select;
          })()),
          this.field('combined', 'drones', 'Drones', {options: [1, 3], number: true}),
          c.search === 'rooms' ? this.field('combined', 'rooms', 'Rooms', {placeholder: 'All, or a comma-separated list'}) : null,
          h('label', {class: 'field'}, 'Fleet plan', (() => {
            const select = h('select', {'aria-label': 'Fleet plan', onchange: () => { c.fleet_plan = select.value; }},
              new Option('Default roles and profiles', ''),
              (this.plans || []).map((plan) => new Option(
                `${plan.id.slice(0, 8)} · ${plan.config.drones} drones · score ${plan.best_val}`,
                plan.id, false, plan.id === c.fleet_plan)));
            return select;
          })())),
        h('div', {class: 'chips', role: 'radiogroup', 'aria-label': 'World seed'},
          seedRadio('random', 'Fresh random world'), seedRadio('explicit', 'Fixed seed'),
          c.seed_mode === 'explicit' ? this.field('combined', 'seed', 'Seed', {type: 'number', min: '0'}) : null),
        this.field('combined', 'detector', 'Enable the YOLO target detector', {type: 'checkbox'}),
        this.setupDisclosure('combined-hardware', 'Hardware settings', this.slowToggle('combined')),
        h('div', {class: 'chips'}, this.controls('combined', 'mission', missionOptions, 'Launch mission', !!s?.ready), watch),
        this.message ? h('p', {role: 'status'}, this.message) : null);
      const fleet = h('section', {class: 'panel'}, h('h2', {}, 'Start the fleet only'),
        h('p', {}, 'Generate the world and start the drones without a search mission.'),
        this.field('combined', 'gazebo_gui', 'Show the Gazebo window', {type: 'checkbox'}),
        this.controls('combined', 'setup', () => {
          const options = {seed_mode: c.seed_mode, drones: Number(c.drones), gazebo_gui: !!c.gazebo_gui, ...this.slowOption('combined')};
          if (c.seed_mode === 'explicit') options.seed = Number(c.seed);
          return options;
        }, 'Generate world and start fleet'));
      const saved = h('section', {class: 'panel'}, h('h2', {}, 'Saved setups'),
        this.setups.length ? h('ul', {class: 'list'}, this.setups.slice(0, 6).map((item) => h('li', {},
          h('span', {}, `Seed ${item.world.seed} · ${item.fleet.drones} drone(s)`),
          h('span', {class: 'small mono'}, item.setup_id)))) : h('p', {class: 'muted'}, 'None yet.'));
      return this.page('combined', 'Set up the building, search mode and fleet for the final mission.',
        ['Watch the shared map, risk zones and drone cameras in Mission Control.',
          'Follow each drone’s task, speed and battery as the fleet searches for targets.',
          'The mission is recorded for replay.'],
        [mission, fleet, this.launchPanel('combined'), saved,
          s?.gap ? h('section', {class: 'panel'}, h('h2', {}, 'Integration notes'), h('p', {}, s.gap)) : null]);
    },
  };

  Home.titleOf = (id) => { const b = pageInfo(id); return b ? b.title : 'Unknown demo'; };
  root.MCHome = Home;
  document.addEventListener('DOMContentLoaded', () => setTimeout(() => Home.refresh(), 50));
})(window);
