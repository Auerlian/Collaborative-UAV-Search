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
    {id: 'world', owner: 'Alex', title: 'World & Dataset', text: 'Configure a world, preview it, generate it and capture a small dataset.'},
    {id: 'vision', owner: 'Ma', title: 'Vision', text: 'Fly the MA52 drone by hand with live YOLO detections in the camera window.'},
    {id: 'search', owner: 'Fan', title: 'Room Search', text: 'Search an MA52 room with the planner; watch coverage in RViz.'},
    {id: 'slam', owner: 'Ahmad', title: 'SLAM', text: 'Fly the scripted three-room route and build the LiDAR map in RViz.'},
    {id: 'px4', owner: 'Abdal', title: 'PX4 Navigation', text: 'Send one PX4 drone to a waypoint with 3D-VFH on the SLAM map.'},
    {id: 'strategy', owner: 'James', title: 'Strategy Race', text: 'Run or replay strategy experiments and their lane timelines.'},
    {id: 'combined', owner: 'Team', title: 'Combined Mission', text: 'Open the Mission Control dashboard with world and fleet setup.'},
  ];

  const Home = {
    status: null, error: null, logs: {}, preview: null, timer: null, busy: false, messages: {}, setups: [],
    form: {world: {seed_mode: 'random', seed: 0, width: 20, depth: 15, min_room: 3, max_room: 9, detail: 'full', target_difficulty: 'easy',
      min_targets: 3, no_furniture: false, colour_rooms: false, use_for_simulator: false},
    dataset: {mode: 'objects', count: 3, scan: 50, plan_only: true, names: 'Sofa'},
    slam: {loops: 1, gazebo_gui: false}, px4: {px4_dir: '', gazebo_gui: true, slow_machine: null}, goal: {x: 2, y: 2, z: 1},
    combined: {seed_mode: 'random', seed: 0, drones: 3, gazebo_gui: true, slow_machine: null, rooms: 'all', detector: true, search: 'targets', target_difficulty: 'easy', min_targets: 3}, view: {world_file: 'world.sdf'}},

    served() { return root.MCLab && root.MCLab.served; },
    get message() { const r = root.MCApp.state.route; return this.messages[r.demo || 'home'] || ''; },
    set message(value) { const r = root.MCApp.state.route; this.messages[r.demo || 'home'] = value; },
    token() { return root.MCLab && root.MCLab.token; },

    async refresh() {
      clearTimeout(this.timer);
      if (!this.served()) return;
      const route = root.MCApp.state.route;
      try {
        const response = await fetch('/api/demos', {cache: 'no-store'});
        if (!response.ok) throw new Error(`HTTP ${response.status}`);
        this.status = await response.json(); this.error = null;
        const demo = route.view === 'demo' ? route.demo : null;
        for (const key of demo === 'px4' ? ['px4', 'px4-goal'] : demo ? [demo] : []) {
          const name = key === 'px4-goal' ? 'px4' : key;
          if (!this.status[name]) continue;
          if (key === 'px4-goal' ? !this.status.px4.goal : !this.status[name].launch) continue; // Nothing launched yet.
          const log = await fetch(`/api/demos/${key}/log`, {cache: 'no-store'});
          this.logs[key] = log.ok ? await log.json() : null;
        }
        if (demo === 'combined') { const r = await fetch('/api/combined', {cache: 'no-store'}); this.setups = r.ok ? await r.json() : []; }
      } catch (error) { this.error = error.message; }
      if (['home', 'demo'].includes(root.MCApp.state.route.view)) this.rerender();
      this.timer = setTimeout(() => this.refresh(), POLL_MS);
    },
    rerender() {
      const active = document.activeElement;
      if (active && active.closest && active.closest('#view form') && ['INPUT', 'SELECT', 'TEXTAREA'].includes(active.tagName)) return; // Do not disturb typing.
      root.MCApp.render();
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
      } catch (error) { this.message = `Preview failed: ${error.message}`; }
      root.MCApp.render();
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
    homeLink() { return h('p', {}, h('a', {href: '#/home', class: 'btn small', style: 'text-decoration:none'}, '← Home')); },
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
    page(name, intro, see, body) {
      const button = BUTTONS.find((b) => b.id === name);
      const state = this.stateOf(name);
      return h('div', {}, this.homeLink(),
        h('div', {class: 'head-row'}, h('h1', {}, `${button.owner} · ${button.title}`), chip(state.label, state.tone)),
        h('p', {class: 'muted'}, intro),
        h('div', {class: 'grid-2'}, h('div', {class: 'stack'}, body),
          h('div', {class: 'stack'}, h('section', {class: 'panel'}, h('h2', {}, 'What you will see'), h('ul', {}, see.map((item) => h('li', {}, item)))), this.checks(name))));
    },
    keyTable(rows) { return h('table', {}, h('tbody', {}, rows.map(([k, v]) => h('tr', {}, h('th', {scope: 'row', class: 'mono'}, k), h('td', {}, v))))); },

    // ---------- Home ----------
    viewHome() {
      return h('div', {}, h('h1', {}, 'Mission Control'),
        h('p', {class: 'muted'}, 'Open a team demo. Each one uses that person\'s own launcher and windows. Live demos need Ubuntu with ROS 2 Jazzy and Gazebo; the Strategy Race and recorded replays also work without them.'),
        !this.served() ? h('div', {class: 'notice info'}, h('div', {}, h('strong', {}, 'Replay only'), h('span', {}, ' The page was opened as a file. Start python3 mission_server.py --open to check and launch demos.'))) : null,
        this.status && this.status.policy && this.status.policy.active.length ? h('p', {class: 'small', role: 'status'},
          `Running now: ${this.status.policy.active.map((a) => a.title).join(', ')}. Demos that use separate ROS domains, Gazebo partitions, ports and files can start alongside; a clash is explained when you press Start.`) : null,
        h('nav', {class: 'home-grid', 'aria-label': 'Demos'}, BUTTONS.map((b) => {
          let state = b.id === 'strategy' ? (this.served() ? {label: 'Ready (Python)', tone: 'live'} : {label: 'Replays only', tone: 'neutral'}) : this.stateOf(b.id);
          if (b.id === 'combined' && state.label === 'Needs setup') state = {label: 'Dashboard ready · live fleet needs setup', tone: 'warn'};
          return h('a', {class: 'home-button', href: `#/demo/${b.id}`, 'data-demo': b.id},
            h('span', {class: 'owner'}, b.owner), h('strong', {}, b.title), h('span', {class: 'small'}, b.text), chip(state.label, state.tone));
        })));
    },

    // ---------- Pages ----------
    viewDemo(name) {
      const views = {world: this.viewWorld, vision: this.viewVision, search: this.viewSearch, slam: this.viewSlam, px4: this.viewPx4,
        strategy: this.viewStrategy, combined: this.viewCombined};
      if (!views[name]) return h('div', {}, this.homeLink(), h('h1', {}, 'Unknown demo'));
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
        h('div', {class: 'chips'}, h('button', {class: 'btn', type: 'button', disabled: !this.served(), onclick: () => this.previewWorld()}, 'Preview'),
          h('button', {class: 'btn primary', type: 'button', disabled: !this.served() || running || this.busy, onclick: () => this.act('world', 'generate', this.worldOptions(w))}, 'Generate world'),
          h('button', {class: 'btn', type: 'button', disabled: !this.served() || running, onclick: () => this.act('world', 'view', {world_file: result && result.world_file ? result.world_file.split('/').pop() : 'world.sdf'})}, 'Open in Gazebo'),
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
      return this.page('world', 'Uses generate_world.py, capture_dataset.py and control_panel.py unchanged. The preview runs the same generator without writing a file.',
        ['A top-down preview of the rooms, doors, furniture, targets and drone start points.', 'The resolved seed and the .sdf path after Generate.',
          'Gazebo with the world (Open in Gazebo) or the native Tk control panel.', 'The dataset folder and how many images it holds; plan-only prints the shot plan.'],
        [form, this.previewBlock(), datasetForm, outputs, this.launchPanel('world')]);
    },

    previewBlock() {
      const p = this.preview;
      if (!p) return h('section', {class: 'panel'}, h('h2', {}, 'Preview'), h('p', {class: 'muted'}, 'Press Preview to draw the layout from generate_world.py.'));
      const xs = p.rooms.flatMap((r) => [r.x, r.x + r.w]); const ys = p.rooms.flatMap((r) => [r.y, r.y + r.h]);
      const minX = Math.min(...xs); const maxX = Math.max(...xs); const minY = Math.min(...ys); const maxY = Math.max(...ys);
      const sc = 600 / Math.max(1, maxX - minX); const H = (maxY - minY) * sc + 20;
      const X = (x) => 10 + (x - minX) * sc; const Y = (y) => H - 10 - (y - minY) * sc;
      const ns = 'http://www.w3.org/2000/svg';
      const svg = document.createElementNS(ns, 'svg'); svg.setAttribute('viewBox', `0 0 620 ${H}`); svg.setAttribute('role', 'img');
      svg.setAttribute('aria-label', `Preview of seed ${p.seed}: ${p.rooms.length} rooms, ${p.doors.length} doors, ${p.targets.length} targets`);
      svg.style.width = '100%'; svg.style.background = '#fff';
      const add = (tag, attrs, textValue) => { const n = document.createElementNS(ns, tag); for (const [k, v] of Object.entries(attrs)) n.setAttribute(k, v); if (textValue) n.textContent = textValue; svg.append(n); return n; };
      for (const r of p.rooms) add('rect', {x: X(r.x), y: Y(r.y + r.h), width: r.w * sc, height: r.h * sc, fill: r.type === 'corridor' ? '#f4f4f4' : '#fff', stroke: '#111', 'stroke-width': 2});
      for (const d of p.doors) {
        const [x1, y1, x2, y2] = d.axis === 'x' ? [d.coord, d.centre - 0.45, d.coord, d.centre + 0.45] : [d.centre - 0.45, d.coord, d.centre + 0.45, d.coord];
        add('line', {x1: X(x1), y1: Y(y1), x2: X(x2), y2: Y(y2), stroke: '#fff', 'stroke-width': 5});
      }
      for (const items of p.furniture) for (const f of items) add('rect', {x: X(f.rect[0]), y: Y(f.rect[3]), width: (f.rect[2] - f.rect[0]) * sc, height: (f.rect[3] - f.rect[1]) * sc, fill: '#ddd'});
      for (const r of p.rooms) add('text', {x: X(r.x + r.w / 2), y: Y(r.y + r.h / 2), 'text-anchor': 'middle', 'font-size': 11, fill: '#333', 'paint-order': 'stroke', stroke: '#fff', 'stroke-width': 3}, r.type);
      for (const t of p.targets) add('circle', {cx: X(t.x), cy: Y(t.y), r: 5, fill: '#c22d1a'});
      p.spawns.forEach((s, i) => { add('rect', {x: X(s.x) - 5, y: Y(s.y) - 5, width: 10, height: 10, fill: '#111'}); add('text', {x: X(s.x) + 8, y: Y(s.y) + 4, 'font-size': 11}, `drone_${i}`); });
      return h('section', {class: 'panel'}, h('h2', {}, `Preview · seed ${p.seed}`), svg,
        h('p', {class: 'small muted'}, `${p.rooms.length} rooms, ${p.doors.length} doors, ${p.targets.length} targets (red), ${p.spawns.length} drone starts (black). Grey boxes are furniture footprints. Drawn from generate_world.generate; nothing written.`),
        p.notes.length ? h('ul', {}, p.notes.map((n) => h('li', {class: 'small'}, n))) : null);
    },

    viewVision() {
      const s = this.status && this.status.vision;
      const scope = s && s.model_scope;
      const generated = s && s.scene === 'generated';
      return this.page('vision', generated
          ? 'MA52 is not provisioned, so this flies the generated world (runtime_project/world.sdf) with the chameleon detector: one drone, manual flight and live detection.'
          : 'Runs mission_planner_handoff/run_ma52.sh: MA52 scene, one drone, manual flight and live detection.',
        [generated ? 'Gazebo with the generated world and one drone.' : 'Gazebo with the MA52 indoor scene and one drone.', 'The native camera window with bounding boxes, class labels and confidence.', 'Saved images under mission_planner_handoff/raw_photo/session_*/ (Space).'],
        [h('section', {class: 'panel'}, h('h2', {}, 'Detector scope'), scope ? kv([['Classes', Object.entries(scope.classes).map(([k, v]) => `${k}: ${v}`).join(', ')], ['Recorded in', scope.source], ['Limit', scope.note]]) : h('p', {class: 'muted'}, 'Reading…')),
          h('section', {class: 'panel'}, h('h2', {}, 'Start and fly'), this.controls('vision', 'start', {}, generated ? 'Start the generated world with detection' : 'Start MA52 with detection'),
            h('p', {class: 'small'}, 'Wait for the camera window, click it, then use these keys:'), this.keyTable(KEYS_MA52),
            h('p', {class: 'small muted'}, 'Stop lands the drone through the launcher\'s Ctrl+C path and closes Gazebo. Allow up to a minute for the landing confirmation.')),
          this.launchPanel('vision')]);
    },

    viewSearch() {
      const s = this.status && this.status.search; const entry = this.logs.search; const result = entry && entry.result;
      const sources = s && s.sources; const generated = s && s.scene === 'generated';
      return this.page('search', generated
          ? 'Runs mission_planner_handoff/start_search.sh --scene generated: the generated world (World & Dataset) with the room-search planner, chameleon target mapping, RViz and the camera window. The MA52 scene is not provisioned, so the card uses the generated world.'
          : 'Runs mission_planner_handoff/start_search.sh: the validated MA52 setup with the room-search planner, target mapping, RViz and the camera window.',
        ['The camera window (controls below) and RViz with room coverage, search priorities, the current viewpoint and target observations.', 'A completion badge in the camera window and "COVERAGE COMPLETE" in RViz when the room is done.', 'Results in mission_planner_handoff/mission_planner/outputs/search_*/.'],
        [h('section', {class: 'panel'}, h('h2', {}, 'Pose and map sources'), sources ? kv([['Pose', sources.pose_source], ['Map', sources.map_source], ['ROS domain', sources.ros_domain_id], ['Note', sources.note]]) : h('p', {class: 'muted'}, 'Reading…')),
          h('section', {class: 'panel'}, h('h2', {}, 'Start, pause and cancel'), this.controls('search', 'start', {}, generated ? 'Start room search in the generated world' : 'Start room search setup'),
            h('p', {class: 'small'}, 'Wait for MANUAL READY, click the camera window, then:'), this.keyTable(KEYS_SEARCH),
            h('p', {class: 'small'}, h('strong', {}, 'Keep the camera window focused while the search runs. '),
              'H only starts, and the search only continues, while that window has focus (an operator-presence check). Clicking another window, RViz included, stops the search; the reason appears in the camera window and in RViz\'s map key. Watch RViz without clicking it; after a stop, click the camera window and press H to search again. Wait for a steady hover after T before pressing H.')),
          h('section', {class: 'panel'}, h('h2', {}, 'Search result'), result && result.output ? kv([['Output folder', result.output], ['Planner state', result.state], ['Coverage', typeof result.coverage === 'number' ? `${(result.coverage * 100).toFixed(1)} %` : '—'],
            ['Room', result.region], ['Reason', result.reason], ['Map / frame', `${result.map_source || '—'} / ${result.frame || '—'}`], ['Launcher stages', (result.stages || []).join(' → ')]]) : h('p', {class: 'muted'}, 'No search folder from this launch yet.')),
          this.launchPanel('search')]);
    },

    viewSlam() {
      return this.page('slam', 'Runs drone_slam_sim (three-room world, scripted route) with ground-truth TF off, the single-drone SLAM stack and RViz.',
        ['Gazebo (optional window) with the drone flying room1 → room2 → room3 → room1.', 'RViz fixed on map: /map/cloud, OctoMap occupied cells and the estimated trajectory /map/drone1/path.',
          'TF map → drone1/odom (slam_backend) → drone1/base_link (KISS-ICP): SLAM owns the chain; publish_gt_tf is false.'],
        [h('form', {class: 'panel', onsubmit: (e) => e.preventDefault()}, h('h2', {}, 'Options'), h('div', {class: 'form-grid'},
          this.field('slam', 'loops', 'Route loops (0 = forever)', {type: 'number', min: '0', max: '5'})), this.field('slam', 'gazebo_gui', 'Show the Gazebo window', {type: 'checkbox'}),
        this.controls('slam', 'start', () => ({loops: Number(this.form.slam.loops), gazebo_gui: !!this.form.slam.gazebo_gui}), 'Start simulator, SLAM and RViz'),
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
      return this.page('px4', 'Follows px4_demo/README.md: DDS agent, px4_demo/start.py with one PX4 drone in the test room, the SLAM stack, RViz and the drone_flight 3D-VFH navigator.',
        ['Gazebo with the PX4 x500 in the test room, and RViz with the SLAM map.', 'Waypoint feedback (current x, y, z) from /target_setpoint_coordinates.', 'The action result: reached and holding, or blocked.'],
        [h('form', {class: 'panel', onsubmit: (e) => e.preventDefault()}, h('h2', {}, 'Start'), this.field('px4', 'px4_dir', 'PX4-Autopilot checkout path', {placeholder: '/home/you/PX4-Autopilot'}),
          this.field('px4', 'gazebo_gui', 'Show the Gazebo window', {type: 'checkbox'}), this.slowToggle('px4'),
          this.controls('px4', 'start', () => ({px4_dir: this.form.px4.px4_dir, gazebo_gui: !!this.form.px4.gazebo_gui, ...this.slowOption('px4')}), 'Start PX4 demo'),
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
      return h('div', {}, this.homeLink(), h('div', {class: 'head-row'}, h('h1', {}, 'James · Strategy Race'), chip(this.served() ? 'Ready (Python)' : 'Replays only', this.served() ? 'live' : 'neutral')),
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
      const watch = h('a', {class: `play${live ? '' : ' ghost'}`, href: '#/live', style: '--crew:#4cc9f0'}, live ? '◉ Watch live in Mission Control' : 'Open Mission Control');
      return h('div', {}, this.briefing('combined', 'Three PX4 drones explore a freshly generated building they know nothing about and search it for the hidden targets: Alex\'s world, Ahmad\'s SLAM, Abdal\'s navigation, Fan\'s search, James\'s roles and risk and Ma\'s YOLO detector, all live in Mission Control. These are the advanced settings; the launch screen starts the same mission with defaults.', watch),
        h('div', {class: 'grid-2'}, h('div', {class: 'stack'},
          h('form', {class: 'panel', onsubmit: (e) => e.preventDefault()}, h('h2', {}, '▶ Launch the final mission'),
            h('p', {class: 'small'}, 'Generates a world, starts the PX4 fleet, SLAM, the navigators, the room-search mission, the live feed and the YOLO detector. Mission Control shows the Gazebo map, the LiDAR OctoMap, the search grid, the risk zones and the drone cameras, and records it all for replay.'),
            h('div', {class: 'chips', role: 'radiogroup', 'aria-label': 'World seed'}, seedRadio('random', 'Fresh random world'), seedRadio('explicit', 'Fixed seed'),
              c.seed_mode === 'explicit' ? this.field('combined', 'seed', 'Seed', {type: 'number', min: '0'}) : null),
            h('label', {class: 'field'}, 'Mission', (() => {
              const choices = [['targets', 'Find the hidden targets: unknown building, stop when all are found'],
                ['full', 'Full search: unknown building, map and search every space'],
                ['rooms', 'Known floor plan (the earlier room mission, for comparison)']];
              const select = h('select', {onchange: () => { c.search = select.value; root.MCApp.render(); }},
                choices.map(([v, t]) => { const o = new Option(t, v); o.selected = c.search === v; return o; }));
              return select;
            })()),
            h('p', {class: 'small muted'}, c.search === 'rooms'
              ? 'The drones get the room list and routes from the generated world.'
              : 'The drones know only how many targets are hidden. They map the building with SLAM as they fly, explore its frontiers and search its floor with their cameras.'),
            h('div', {class: 'form-grid'}, this.field('combined', 'drones', 'Drones', {options: [1, 3], number: true}),
              c.search === 'rooms' ? h('label', {}, 'Rooms (all, or: bedroom, kitchen 2, 7)', (() => { const input = h('input', {value: c.rooms, oninput: () => { c.rooms = input.value; }}); return input; })()) : null),
            h('label', {class: 'field'}, 'Fleet plan (James: roles, risk profiles and hazard rooms)', (() => {
              const plans = this.plans || [];
              const select = h('select', {onchange: () => { c.fleet_plan = select.value; }},
                new Option('None: fixed roles, no risk zones', ''),
                plans.map((p) => { const o = new Option(`${p.id.slice(0, 8)} · ${p.config.drones} drones · score ${p.best_val}${p.beats_baselines ? ' · beats baselines' : ''}`, p.id); o.selected = p.id === c.fleet_plan; return o; }));
              return select;
            })()),
            this.field('combined', 'detector', 'Chameleon YOLO detector on the drone cameras (finds targets; slows the simulation on this CPU)', {type: 'checkbox'}),
            this.slowToggle('combined'),
            this.controls('combined', 'mission', missionOptions, '▶ Launch mission'),
            h('p', {class: 'small muted'}, 'On a machine without a GPU Gazebo runs headless; Mission Control and RViz show the mission. The record is saved in mission_runs/missions/<run>/ (mission.json and live/).')),
          this.launchPanel('combined'),
          h('details', {class: 'panel'}, h('summary', {}, 'Advanced: start the fleet only (no mission)'),
            this.field('combined', 'gazebo_gui', 'Show the Gazebo window', {type: 'checkbox'}),
            this.controls('combined', 'setup', () => { const o = {seed_mode: c.seed_mode, drones: Number(c.drones), gazebo_gui: !!c.gazebo_gui, ...this.slowOption('combined')}; if (c.seed_mode === 'explicit') o.seed = Number(c.seed); return o; }, 'Generate world and start fleet'))),
        h('div', {class: 'stack'},
          h('section', {class: 'panel'}, h('h2', {}, 'Mission briefing: what you will see'), h('ul', {},
            h('li', {}, 'Gazebo map: the generated building, furniture, lamps and the true targets, with each drone\'s trail and camera view.'),
            h('li', {}, 'LiDAR OctoMap: the occupied cells the navigators avoid, built by the multi-drone SLAM.'),
            h('li', {}, 'Explored map: what the drones themselves have mapped with SLAM, the floor their cameras have searched and the frontiers still to explore (Fan\'s room grid in the known-floor-plan mission).'),
            h('li', {}, 'Risk zones: James\'s hazard levels, revealed as drones enter, and any incidents.'),
            h('li', {}, 'Drone cameras: each drone\'s camera with the chameleon detector\'s boxes; two sightings confirm a target.'),
            h('li', {}, 'For every drone: its room, role, task, speed and battery, plus the mission clock, rooms searched and targets found.'))),
          h('details', {class: 'panel'}, h('summary', {}, 'Still missing'), h('p', {class: 'small'}, (s && s.gap) || '')),
          this.preflight('combined'),
          h('section', {class: 'panel'}, h('h2', {}, 'Saved setups'), this.setups.length ? h('ul', {class: 'list'}, this.setups.slice(0, 6).map((r) => h('li', {},
            h('span', {}, h('strong', {}, `seed ${r.world.seed}`), ` (${r.world.seed_mode}) · ${r.fleet.drones} drone(s) · ${new Date(r.created).toLocaleString()}`), h('span', {class: 'small mono'}, r.setup_id)))) : h('p', {class: 'muted'}, 'None yet.')))));
    },
  };

  Home.titleOf = (id) => { const b = BUTTONS.find((x) => x.id === id); return b ? b.title : 'Unknown demo'; };
  root.MCHome = Home;
  document.addEventListener('DOMContentLoaded', () => setTimeout(() => Home.refresh(), 50));
})(window);
