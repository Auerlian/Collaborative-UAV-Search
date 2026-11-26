/* Mission Control viewer: navigation, simulation areas, UAV views and replay time.
 *
 * Selection and display choices live here. Mission state comes from MCData.missionAt,
 * which replays recorded events; this file never decides outcomes. Imported text is
 * always written with textContent.
 */
(function (root) {
  'use strict';
  const D = root.MCData;
  const M = root.MCMap;
  const AREAS = [['overview', 'Overview'], ['map', '3D Map'], ['fleet', 'Fleet'], ['cameras', 'Cameras'], ['tasks', 'Tasks'],
    ['risks', 'Risks'], ['targets', 'Targets'], ['events', 'Events']];
  const EXPERIMENT_AREAS = [['optimisation', 'Optimisation'], ['sources', 'Sources']];
  const ICONS = {
    overview: 'M3 3h7v7H3zM14 3h7v7h-7zM3 14h7v7H3zM14 14h7v7h-7z', map: 'M12 2l9 5v10l-9 5-9-5V7zM12 12l9-5M12 12v10M12 12L3 7',
    fleet: 'M6 6m-3 0a3 3 0 1 0 6 0a3 3 0 1 0-6 0M18 6m-3 0a3 3 0 1 0 6 0a3 3 0 1 0-6 0M6 18m-3 0a3 3 0 1 0 6 0a3 3 0 1 0-6 0M18 18m-3 0a3 3 0 1 0 6 0a3 3 0 1 0-6 0M8 8l8 8M16 8l-8 8',
    cameras: 'M3 7h4l2-3h6l2 3h4v13H3zM12 13m-4 0a4 4 0 1 0 8 0a4 4 0 1 0-8 0', tasks: 'M8 6h13M8 12h13M8 18h13M3 6h1M3 12h1M3 18h1',
    risks: 'M12 3l10 18H2zM12 10v5M12 18v.5', targets: 'M12 12m-8 0a8 8 0 1 0 16 0a8 8 0 1 0-16 0M12 12m-3 0a3 3 0 1 0 6 0a3 3 0 1 0-6 0',
    events: 'M4 5h16v16H4zM4 9h16M9 3v4M15 3v4', optimisation: 'M4 6h10M18 6h2M4 18h4M12 18h8M14 4v4M8 16v4',
    sources: 'M12 5m-8 0a8 3 0 1 0 16 0a8 3 0 1 0-16 0M4 5v14c0 1.7 3.6 3 8 3s8-1.3 8-3V5M4 12c0 1.7 3.6 3 8 3s8-1.3 8-3',
  };
  const $ = (id) => document.getElementById(id);

  function h(tag, attrs, ...children) {
    const node = document.createElement(tag);
    for (const [key, value] of Object.entries(attrs || {})) {
      if (value === undefined || value === null || value === false) continue;
      if (key === 'class') node.className = value;
      else if (key.startsWith('on') && typeof value === 'function') node.addEventListener(key.slice(2), value);
      else node.setAttribute(key, value === true ? '' : String(value));
    }
    for (const child of children.flat(Infinity)) {
      if (child === null || child === undefined || child === false) continue;
      node.append(child instanceof Node ? child : document.createTextNode(String(child)));
    }
    return node;
  }
  const icon = (name) => {
    const svg = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
    svg.setAttribute('viewBox', '0 0 24 24'); svg.setAttribute('aria-hidden', 'true');
    const path = document.createElementNS(svg.namespaceURI, 'path');
    path.setAttribute('d', ICONS[name] || ''); path.setAttribute('fill', 'none'); path.setAttribute('stroke', 'currentColor');
    path.setAttribute('stroke-width', '1.8'); path.setAttribute('stroke-linecap', 'round'); path.setAttribute('stroke-linejoin', 'round');
    svg.append(path); return svg;
  };
  const kv = (rows) => h('dl', {class: 'kv'}, rows.filter(Boolean).map(([k, v]) => [h('dt', {}, k), h('dd', {}, v === null || v === undefined || v === '' ? '—' : v)]));
  const seconds = (value) => (typeof value === 'number' && Number.isFinite(value) ? `${value.toFixed(1)} s` : '—');
  const pretty = (value) => (value === null || value === undefined ? '—' : typeof value === 'object' ? JSON.stringify(value) : String(value));
  const chip = (textValue, tone) => h('span', {class: `chip tone-${tone || 'neutral'}`}, h('span', {class: 'dot'}), textValue);
  const enc = (value) => encodeURIComponent(value);

  const App = {
    state: {
      dataset: null, route: {view: 'all'}, times: {}, playing: false, speed: 1, timer: null,
      connection: {state: 'starting', text: 'Starting', tone: 'neutral'}, job: null, banners: new Map(),
      selection: null, liveFollow: true, filters: {tasks: 'all', risks: 'active', eventType: '', eventUav: ''},
      lastArea: 'overview', payloadUrls: new Map(), previews: new Map(),
    },
    lab: null,

    init() {
      this.map = new M.MapView({
        loadPayload: (dataset, name, kind, expected) => this.loadPayload(dataset, name, kind, expected),
        onSelect: (uav) => { const sim = this.currentSim(); if (sim) this.go(`#/s/${enc(sim.key)}/uav/${enc(uav)}/status`); },
        onFollowChange: () => {},
      });
      window.addEventListener('hashchange', () => this.onRoute());
      $('sim-switch').addEventListener('click', () => this.toggleSwitcher());
      $('sim-switch').addEventListener('keydown', (event) => { if (event.key === 'ArrowDown') { event.preventDefault(); this.toggleSwitcher(true); } });
      document.addEventListener('click', (event) => {
        if (!$('sim-menu').hidden && !event.target.closest('.switcher')) this.toggleSwitcher(false);
      });
      $('menu-toggle').addEventListener('click', () => this.drawer(true));
      $('drawer-close').addEventListener('click', () => this.drawer(false));
      document.addEventListener('keydown', (event) => {
        if (event.key !== 'Escape') return;
        if (!$('sim-menu').hidden) { this.toggleSwitcher(false); $('sim-switch').focus(); } else if ($('sidebar').classList.contains('open')) this.drawer(false);
      });
      $('play').addEventListener('click', () => this.togglePlay());
      $('prev-event').addEventListener('click', () => this.stepEvent(-1));
      $('next-event').addEventListener('click', () => this.stepEvent(1));
      $('speed').addEventListener('change', () => { this.state.speed = Number($('speed').value); });
      $('seek').addEventListener('input', () => { this.stopPlay(); this.setTime(Number($('seek').value), false); });
      $('generation').addEventListener('change', () => this.setGeneration(Number($('generation').value)));
      $('return-live').addEventListener('click', () => { this.state.liveFollow = true; const g = this.activeGroup(); if (g) this.setTime(g.end, true); });
      this.onRoute();
    },

    // ---------- Routing ----------
    go(hash) { if (location.hash === hash) this.onRoute(); else location.hash = hash; },
    parse(hash) {
      const parts = hash.replace(/^#\/?/, '').split('/').map((p) => { try { return decodeURIComponent(p); } catch (e) { return ''; } });
      if (parts[0] === 's' && parts[1]) {
        if (parts[2] === 'uav') return {view: 'uav', sim: parts[1], uav: parts[3] || '', tab: parts[4] || 'status'};
        return {view: 'area', sim: parts[1], area: parts[2] || 'overview', id: parts[3] || null};
      }
      if (parts[0] === 'opt') return {view: 'optimisation'};
      if (parts[0] === 'demo' && parts[1]) return {view: 'demo', demo: parts[1]};
      if (parts[0] === 'all') return {view: 'all'};
      if (parts[0] === 'live') return {view: 'live', run: parts[1] || null};
      if (parts[0] === 'home' && parts[1]) return {view: 'home', modal: parts[1]};   // a demo's pop-up over the launch screen
      return {view: 'home'};
    },
    onRoute() {
      const previous = this.state.route;
      if (['#/demo/coordination/optimiser', '#/home/coordination-optimiser'].includes(location.hash)) {
        history.replaceState(null, '', '#/demo/coordination');
      }
      this.state.route = this.parse(location.hash);
      this.toggleSwitcher(false);
      this.drawer(false, true);
      const sim = this.currentSim();
      if (sim && this.state.route.view === 'uav') this.state.selection = {datasetKey: this.state.dataset.key, simKey: sim.key, uav: this.state.route.uav};
      if (this.state.route.view === 'area') this.state.lastArea = this.state.route.area;
      if (['home', 'demo'].includes(this.state.route.view) && root.MCHome) root.MCHome.refresh();
      const route = this.state.route;
      const guided = route.demo === 'coordination';
      if (!guided && root.MCLive && (route.view !== 'live' || root.MCLive.guided)) root.MCLive.unmount();
      this.render();
      const overHome = previous && previous.view === 'home' && this.state.route.view === 'home';   // opening or closing a pop-up
      const changed = JSON.stringify(previous) !== JSON.stringify(this.state.route) && !overHome;
      if (changed) { const heading = $('view').querySelector('h1'); if (heading) { heading.setAttribute('tabindex', '-1'); heading.focus({preventScroll: true}); } window.scrollTo(0, 0); }
      if (this.state.route.view === 'home' && root.MCHome && (overHome || this.state.route.modal)) root.MCHome.focusModal();
    },

    currentSim() {
      const ds = this.state.dataset; const route = this.state.route;
      if (!ds || !route.sim) return null;
      return ds.simulations.find((s) => s.key === route.sim) || null;
    },
    selectedUav(sim) {
      const sel = this.state.selection; const ds = this.state.dataset;
      if (this.state.route.view === 'uav') return sim && sim.uavs.includes(this.state.route.uav) ? this.state.route.uav : null;
      if (sel && ds && sel.datasetKey === ds.key && sim && sel.simKey === sim.key && sim.uavs.includes(sel.uav)) return sel.uav;
      return null;
    },

    // ---------- Data ----------
    loadDataset(dataset, options = {}) {
      const previous = this.state.dataset;
      if (previous && previous.key !== dataset.key && previous.payloads && previous.payloads.kind === 'files') this.releasePayloadUrls();
      this.state.dataset = dataset;
      this.state.banners.delete('import');
      if (!previous || previous.key !== dataset.key || options.reset) {
        this.state.times = {}; this.state.liveFollow = true; this.stopPlay(); this.state.selection = null; this.state.previews.clear();
        if (options.keepRoute) this.render(); else this.go('#/all');
        return;
      }
      this.render();
    },
    // Replace data for the same source (live poll or generation change), keeping valid selections.
    replaceDataset(dataset) {
      const previous = this.state.dataset;
      this.state.dataset = dataset;
      const route = this.state.route;
      if (route.sim && !dataset.simulations.some((s) => s.key === route.sim)) {
        const lane = previous && previous.simulations.find((s) => s.key === route.sim);
        const match = lane && dataset.simulations.find((s) => s.laneId && s.laneId === lane.laneId);
        if (match) {
          const rest = location.hash.split('/').slice(3).join('/');
          this.go(`#/s/${enc(match.key)}${rest ? `/${rest}` : ''}`);
          return;
        }
      }
      this.render();
    },
    setGeneration(generation) {
      const ds = this.state.dataset;
      if (!ds || !ds.generations.includes(generation)) return;
      const previousGroup = this.activeGroup();
      const t = previousGroup ? this.timeOf(previousGroup) : 0;
      this.stopPlay();
      const next = D.withGeneration(ds, generation);
      next.followLatest = generation === ds.generations[ds.generations.length - 1];
      for (const sim of next.simulations) this.state.times[sim.clock.group] = Math.min(t, sim.end);
      this.replaceDataset(next);
    },
    importError(error, name) {
      const issue = error && error.issue ? error.issue : 'Recording could not be opened';
      const detail = error && error.detail ? error.detail : (error && error.message) || String(error);
      this.state.banners.set('import', {tone: 'bad', title: 'Recording could not be opened', rows: [['File', name], ['Issue', issue], ['Detail', detail]],
        actions: [['Keep current view', () => { this.state.banners.delete('import'); this.render(); }],
          ['Return to all simulations', () => { this.state.banners.delete('import'); this.go('#/all'); }]]});
      this.render();
    },
    setConnection(connection) { this.state.connection = connection; this.renderTop(); this.renderBanners(); },
    setJob(job) { this.state.job = job; this.renderTop(); this.renderBanners(); if (this.state.route.view === 'all' || this.state.route.area === 'optimisation') this.render(); },
    banner(key, value) { if (value) this.state.banners.set(key, value); else this.state.banners.delete(key); this.renderBanners(); },

    payloadUrl(dataset, name) {
      if (!dataset || !dataset.payloads || !D.PAYLOAD_NAME.test(name)) return null;
      if (dataset.payloads.kind === 'server') return `/recordings/${enc(dataset.payloads.name)}/${enc(name)}`;
      const file = dataset.payloads.files.get(name);
      if (!file) return null;
      const key = `${dataset.key}/${name}`;
      if (!this.state.payloadUrls.has(key)) this.state.payloadUrls.set(key, URL.createObjectURL(file));
      return this.state.payloadUrls.get(key);
    },
    releasePayloadUrls() { for (const url of this.state.payloadUrls.values()) URL.revokeObjectURL(url); this.state.payloadUrls.clear(); },
    async loadPayload(dataset, name, kind, expected) {
      const url = this.payloadUrl(dataset, name);
      if (!url) throw new Error(`Payload ${name} was not supplied with this recording`);
      if (kind === 'image') {
        return new Promise((resolve, reject) => { const img = new Image(); img.onload = () => resolve(img); img.onerror = () => reject(new Error(`Image ${name} could not be read`)); img.src = url; });
      }
      const response = await fetch(url, {cache: 'no-store'});
      if (!response.ok) throw new Error(`Payload ${name} unavailable (HTTP ${response.status})`);
      if (kind === 'cloud') {
        const buffer = await response.arrayBuffer();
        if (buffer.byteLength !== expected * 12) throw new Error(`Cloud ${name} has ${buffer.byteLength} bytes; expected ${expected} XYZ float32 points`);
        const points = new Float32Array(buffer);
        for (let i = 0; i < points.length; i++) if (!Number.isFinite(points[i])) throw new Error(`Cloud ${name} contains a non-finite value`);
        return points;
      }
      const data = await response.json();
      if (!data || !Array.isArray(data.data) || data.data.length !== expected || !data.data.every(Number.isInteger)) {
        throw new Error(`Grid ${name} does not have ${expected} integer cells`);
      }
      return data.data;
    },

    // ---------- Time ----------
    groupOf(sim) {
      const ds = this.state.dataset;
      const members = ds.simulations.filter((s) => s.clock.group === sim.clock.group);
      return {id: sim.clock.group, end: Math.max(...members.map((s) => s.end)), sims: members, shared: sim.clock.shared && members.length > 1};
    },
    activeGroup() {
      const ds = this.state.dataset; if (!ds || !ds.simulations.length) return null;
      const sim = this.currentSim();
      if (sim) return this.groupOf(sim);
      if (this.state.route.view === 'all' && ds.sharedClock) return this.groupOf(ds.simulations[0]);
      return null;
    },
    timeOf(group) {
      const value = this.state.times[group.id];
      return value === undefined ? group.end : Math.min(value, group.end);
    },
    timeFor(sim) { return this.timeOf(this.groupOf(sim)); },
    setTime(t, follow) {
      const group = this.activeGroup(); if (!group) return;
      this.state.times[group.id] = Math.max(0, Math.min(group.end, t));
      if (this.state.dataset.sourceKind === 'live trace') this.state.liveFollow = !!follow || t >= group.end;
      this.render();
    },
    togglePlay() {
      if (this.state.playing) { this.stopPlay(); this.render(); return; }
      const group = this.activeGroup(); if (!group) return;
      if (this.timeOf(group) >= group.end) this.state.times[group.id] = 0;
      this.state.playing = true;
      this.state.timer = setInterval(() => {
        const g = this.activeGroup(); if (!g) { this.stopPlay(); return; }
        const next = this.timeOf(g) + 0.25 * this.state.speed;
        this.state.times[g.id] = Math.min(g.end, next);
        if (next >= g.end) this.stopPlay();
        this.render();
      }, 250);
      this.render();
    },
    stopPlay() { clearInterval(this.state.timer); this.state.timer = null; this.state.playing = false; },
    stepEvent(direction) {
      const group = this.activeGroup(); if (!group) return;
      const t = this.timeOf(group);
      const times = [...new Set(group.sims.flatMap((s) => s.events.map((e) => e.time_s)))].sort((a, b) => a - b);
      const target = direction > 0 ? times.find((x) => x > t + 1e-9) : times.slice().reverse().find((x) => x < t - 1e-9);
      this.stopPlay();
      this.setTime(target === undefined ? (direction > 0 ? group.end : 0) : target, false);
    },

    // ---------- Shell ----------
    toggleSwitcher(open) {
      const menu = $('sim-menu');
      const show = open === undefined ? menu.hidden : open;
      menu.hidden = !show;
      $('sim-switch').setAttribute('aria-expanded', String(show));
      if (show) { this.renderSwitcher(); const current = menu.querySelector('[aria-current="true"]') || menu.querySelector('button'); if (current) current.focus(); }
    },
    renderSwitcher() {
      const ds = this.state.dataset; const sim = this.currentSim();
      const area = this.state.route.view === 'area' ? this.state.route.area : this.state.lastArea;
      const items = [h('button', {type: 'button', role: 'menuitem', onclick: () => this.go('#/all')}, '← All simulations')];
      items.push(h('div', {class: 'sep', role: 'separator'}));
      for (const s of ds ? ds.simulations : []) {
        const model = D.missionAt(s, this.timeFor(s));
        items.push(h('button', {type: 'button', role: 'menuitem', 'aria-current': sim && s.key === sim.key ? 'true' : null,
          onclick: () => this.go(`#/s/${enc(s.key)}/${AREAS.some(([a]) => a === area) || area === 'sources' || area === 'optimisation' ? area : 'overview'}`)},
        h('span', {}, s.label), h('span', {class: 'small muted'}, `${model.lifecycle.state} · ${ds.title}`)));
      }
      if (!ds || !ds.simulations.length) items.push(h('p', {class: 'small muted', style: 'padding:6px 10px'}, 'No simulations in the current data.'));
      $('sim-menu').replaceChildren(...items);
      $('sim-menu').onkeydown = (event) => {
        const buttons = [...$('sim-menu').querySelectorAll('button')];
        const i = buttons.indexOf(document.activeElement);
        if (event.key === 'ArrowDown') { event.preventDefault(); buttons[(i + 1) % buttons.length].focus(); }
        if (event.key === 'ArrowUp') { event.preventDefault(); buttons[(i - 1 + buttons.length) % buttons.length].focus(); }
        if (event.key === 'Tab') this.toggleSwitcher(false);
      };
    },
    drawer(open, quiet) {
      const bar = $('sidebar');
      const was = bar.classList.contains('open');
      bar.classList.toggle('open', open);
      $('menu-toggle').setAttribute('aria-expanded', String(open));
      let scrim = document.querySelector('.scrim');
      if (open && !scrim) { scrim = h('div', {class: 'scrim', onclick: () => this.drawer(false)}); document.body.append(scrim); }
      if (!open && scrim) scrim.remove();
      if (open) $('back-all').focus();
      else if (was && !quiet) $('menu-toggle').focus();
    },

    renderTop() {
      const ds = this.state.dataset; const c = this.state.connection; const job = this.state.job;
      $('data-title').textContent = ds ? ds.title : 'No mission data loaded';
      const badge = $('source-badge');
      badge.hidden = !ds;
      if (ds) {
        const labels = {'live job': 'Live job · saved generation replays', 'saved run': 'Saved run · recorded replay', 'imported file': 'Imported file · recorded replay',
          fixture: 'Fixture recording · not live telemetry', recorded: 'Recorded replay', 'live trace': 'Live trace'};
        badge.textContent = labels[ds.sourceKind] || ds.sourceKind;
        badge.className = `badge ${ds.sourceKind === 'fixture' ? 'fixture' : ds.sourceKind.startsWith('live') ? 'live' : ''}`;
      }
      const conn = $('connection');
      conn.className = `chip tone-${c.tone}`;
      conn.replaceChildren(h('span', {class: 'dot'}), h('span', {}, c.text));
      const jobChip = $('job-chip');
      jobChip.hidden = !job;
      if (job) {
        const tone = job.unknown ? 'warn' : job.status === 'running' ? (job.stopRequested ? 'warn' : 'live') : job.status === 'error' ? 'bad' : 'neutral';
        jobChip.className = `chip tone-${tone}`;
        jobChip.replaceChildren(h('span', {class: 'dot'}), h('span', {}, job.label));
      }
      const stop = $('stop-experiment');
      stop.hidden = !job || job.unknown || job.status !== 'running';
      stop.disabled = !!(job && (job.stopRequested || c.state !== 'connected'));
      stop.textContent = job && job.stopRequested ? 'Stop requested…' : 'Stop experiment';
      stop.title = c.state !== 'connected' ? 'Job status unavailable while the server is unreachable' : 'Cancel the Python experiment job. This is not a UAV mission abort.';
      const group = this.activeGroup();
      const clock = $('clock');
      clock.hidden = !group;
      if (group) clock.textContent = `${this.timeOf(group).toFixed(1)} s · ${group.shared ? 'shared simulation clock' : 'simulation clock'}`;
    },

    renderNav() {
      const sim = this.currentSim(); const route = this.state.route;
      $('back-all').setAttribute('aria-current', route.view === 'all' ? 'page' : 'false');
      $('home-link').setAttribute('aria-current', route.view === 'home' || route.view === 'demo' ? 'page' : 'false');
      $('sim-switch-label').textContent = sim ? sim.label : 'Select a simulation';
      const area = route.view === 'area' ? route.area : route.view === 'uav' ? (route.tab === 'camera' ? 'cameras' : 'fleet') : null;
      const link = ([key, label]) => {
        const href = sim ? `#/s/${enc(sim.key)}/${key}` : (key === 'optimisation' ? '#/opt' : null);
        const current = (key === area) || (key === 'optimisation' && route.view === 'optimisation');
        return h('li', {}, h('a', {href: href || '#/all', 'aria-current': current ? 'page' : null, 'aria-disabled': href ? null : 'true',
          title: href ? null : 'Select a simulation first'}, icon(key), label));
      };
      $('area-links').replaceChildren(...AREAS.map(link));
      $('experiment-links').replaceChildren(...EXPERIMENT_AREAS.map(link));
    },

    renderBanners() {
      const items = [];
      for (const [key, banner] of this.state.banners) {
        items.push(h('div', {class: `notice ${banner.tone}`, role: banner.tone === 'bad' ? 'alert' : 'status', 'data-banner': key},
          h('div', {}, h('strong', {}, banner.title), banner.text ? h('span', {}, banner.text) : null, banner.rows ? kv(banner.rows) : null,
            banner.actions ? h('div', {class: 'actions'}, banner.actions.map(([label, fn], i) => h('button', {class: i ? 'btn' : 'btn primary', type: 'button', onclick: fn}, label))) : null)));
      }
      $('banners').replaceChildren(...items);
    },

    renderTransport() {
      const group = this.activeGroup(); const ds = this.state.dataset;
      $('transport').hidden = !group;
      if (!group) return;
      const t = this.timeOf(group);
      const seek = $('seek');
      seek.max = String(group.end); seek.value = String(t);
      seek.setAttribute('aria-valuetext', `${t.toFixed(1)} of ${group.end.toFixed(1)} seconds`);
      $('time').textContent = `${t.toFixed(1)} s / ${group.end.toFixed(1)} s${t >= group.end ? ' · end' : ''}`;
      $('play').textContent = this.state.playing ? 'Pause' : 'Play';
      const marks = group.sims.flatMap((s) => D.incidentMarks(s));
      const unique = new Map(); for (const m of marks) unique.set(`${m.t}/${m.label}`, m);
      $('marks').replaceChildren(...[...unique.values()].slice(0, 30).map((m) => h('span', {style: `left:${group.end ? (m.t / group.end) * 100 : 0}%`, title: `${m.label} at ${m.t} s`}, '')));
      const gens = ds.generations || [];
      $('generation-field').hidden = !gens.length;
      if (gens.length) {
        $('generation').replaceChildren(...gens.map((g) => { const o = new Option(`Generation ${g}`, String(g)); o.selected = g === ds.generation; return o; }));
      }
      $('return-live').hidden = !(ds.sourceKind === 'live trace' && !this.state.liveFollow);
    },

    // ---------- Render ----------
    render() {
      const active = document.activeElement; const focusId = active && active.id; const scroll = window.scrollY;
      this.renderTop(); this.renderNav(); this.renderBanners(); this.renderTransport();
      const view = $('view'); const route = this.state.route; const ds = this.state.dataset;
      // The launch screen, the demo pages and live Mission Control have no navigation sidebar; the simulation
      // analysis pages (reached from Fleet Coordination) keep it.
      document.body.classList.toggle('simple', ['home', 'demo', 'live'].includes(route.view));
      document.body.classList.toggle('demo-mode', route.view === 'demo');
      document.body.classList.toggle('home-mode', route.view === 'home');
      document.body.classList.toggle('modal-open', route.view === 'home' && !!route.modal);
      let crumbs = [['Home', '#/home'], ['All simulations', '#/all']];
      let content;
      const sim = this.currentSim();
      if (route.view === 'live' && root.MCLive) {
        crumbs = [['Home', '#/home'], ['Final mission', null]];
        content = root.MCLive.mount(route.run);
      } else if (route.view === 'home' || route.view === 'demo') {
        crumbs = [['Home', '#/home']];
        if (route.view === 'demo') crumbs.push([root.MCHome.titleOf(route.demo), null]);
        content = route.view === 'home' ? root.MCHome.viewHome() : root.MCHome.viewDemo(route.demo);
      } else if (route.view === 'all' || !ds) {
        content = this.viewAll();
      } else if (route.view === 'optimisation') {
        crumbs.push(['Optimisation', null]); content = this.viewOptimisation(null);
      } else if (!sim) {
        crumbs.push(['Unavailable', null]);
        content = h('div', {}, h('h1', {}, 'Simulation unavailable'),
          h('div', {class: 'empty'}, h('strong', {}, 'This simulation is not in the current data.'),
            h('span', {}, 'It may belong to another run or generation. Nothing from another simulation is shown.'), h('p', {}, h('a', {href: '#/all'}, 'Return to all simulations'))));
      } else {
        const time = this.timeFor(sim);
        const model = D.missionAt(sim, time);
        crumbs.push([sim.label, `#/s/${enc(sim.key)}/overview`]);
        content = this.viewSim(sim, model, time, crumbs);
      }
      $('crumbs').replaceChildren(...crumbs.flatMap(([label, href], i) => [i ? h('span', {'aria-hidden': 'true'}, '/') : null,
        href && i < crumbs.length - 1 ? h('a', {href}, label) : h('span', {'aria-current': i === crumbs.length - 1 ? 'page' : null}, label)]).filter(Boolean));
      if (!['home', 'live'].includes(route.view) && route.demo !== 'coordination') {
        const title = content.querySelector('h1') || h('h1', {}, 'Mission Control');
        const banner = root.MCLive.heading(title, 'Collaborative Searching');
        banner.classList.add('page-heading');
        content = h('div', {}, banner, content);
      }
      view.replaceChildren(content);
      if (focusId && $(focusId) && document.activeElement !== $(focusId)) $(focusId).focus({preventScroll: true});
      window.scrollTo(0, scroll);
    },

    mapBlock(sim, model, time, compact) {
      this.map.show({dataset: this.state.dataset, datasetKey: this.state.dataset.key, sim, model, time, selected: this.selectedUav(sim), compact});
      return this.map.element;
    },

    // ---------- All simulations ----------
    viewAll() {
      const ds = this.state.dataset;
      const parts = [h('div', {class: 'head-row'}, h('div', {}, h('h1', {}, 'All simulations'),
        h('p', {class: 'muted'}, ds ? `${ds.title} · ${ds.simulations.length} simulation(s) · ${ds.sharedClock ? 'paired lanes share one simulation clock' : 'each simulation keeps its own clock'}` : 'Load a saved run, a recording or a trace, or start an experiment.')))];
      if (ds && ds.notice) parts.push(h('div', {class: 'notice fixture'}, h('div', {}, h('strong', {}, 'Labelled fixture'), h('span', {}, ds.notice))));
      if (ds && ds.kind === 'strategy') parts.push(this.experimentSummary(ds));
      if (ds && !ds.simulations.length) {
        parts.push(h('div', {class: 'empty'}, h('strong', {}, ds.record && ds.record.status === 'running' ? 'Waiting for the first generation replay' : 'No simulation lanes recorded'),
          h('span', {}, ds.record && ds.record.status === 'running' ? 'Candidates are being evaluated on the development fixtures. Lanes appear when a generation replay is saved.' : 'This record has no generation replays.')));
      }
      if (ds && ds.simulations.length) parts.push(h('div', {class: 'cards'}, ds.simulations.map((sim) => this.simCard(sim))));
      if (this.lab) parts.push(this.lab.panel());
      return h('div', {}, parts);
    },

    experimentSummary(ds) {
      const r = ds.record; const job = this.state.job;
      const live = job && !job.unknown && job.id === ds.runId && r.status === 'running';
      return h('div', {class: 'panel', style: 'margin-bottom:14px'},
        h('div', {class: 'head-row'}, h('h2', {}, live ? 'Experiment running' : `Experiment ${D.text(r.status, 30)}`),
          h('a', {href: '#/opt'}, 'Open optimisation results →')),
        h('div', {class: 'stats'},
          h('div', {class: 'stat'}, h('b', {}, `${(r.generations || []).length} / ${(r.config && r.config.generations + 1) || '—'}`), 'generations logged'),
          h('div', {class: 'stat'}, h('b', {}, (r.candidates || []).length), 'candidates evaluated'),
          h('div', {class: 'stat'}, h('b', {}, r.races_run || 0), 'mock races run'),
          h('div', {class: 'stat'}, h('b', {}, ds.generation === null ? '—' : ds.generation), 'generation shown')),
        h('p', {class: 'small muted'}, 'Lanes are the saved generation replays (fixed baseline, dynamic baseline and development leader on the first development fixture). Candidate evaluation is a separate step whose results are listed under Optimisation.'),
        r.decision_summary ? h('p', {}, h('strong', {}, 'Recorded decision: '), r.decision_summary) : null,
        r.stop_note ? h('p', {class: 'notice warn'}, r.stop_note) : null,
        r.error ? h('p', {class: 'notice bad'}, `Job error: ${D.text(r.error, 300)}`) : null);
    },

    simCard(sim) {
      const ds = this.state.dataset; const time = this.timeFor(sim); const model = D.missionAt(sim, time);
      const canvas = h('canvas', {width: 400, height: 240, 'aria-hidden': 'true'});
      const scene = {sim, model, time, selected: null};
      const draw = (points) => M.drawPreview(canvas, scene, points);
      const cloud = D.cloudAt(sim, time);
      if (cloud) {
        M.cached(`${ds.key}/${sim.key}/${cloud.payload}`, () => this.loadPayload(ds, cloud.payload, 'cloud', cloud.pointCount))
          .then((points) => { if (this.state.dataset === ds) draw(points); }).catch(() => draw(null));
      }
      draw(null);
      const roles = [...model.fleet.values()].map((u) => `${u.id} ${u.applied || 'role not applied'}${u.requested ? ` (requested ${u.requested.role})` : ''}`).join(' · ');
      const tasks = [...model.fleet.values()].map((u) => `${u.id} ${u.task ? `${u.task} (${u.phase})` : 'no active task'}`).join(' · ');
      const active = [...model.risks.values()].filter((r) => r.status === 'active').length;
      const open = [...model.incidents.values()].filter((i) => i.status !== 'recovered').length;
      const sel = this.state.selection && this.state.selection.simKey === sim.key;
      return h('article', {class: `card${sel ? ' selected' : ''}`, 'aria-label': sim.label},
        h('h3', {}, sim.label), canvas,
        h('div', {}, chip(model.lifecycle.label, model.lifecycle.tone), ' ', h('span', {class: 'small muted'}, `${sim.uavs.length} UAVs · t ${time.toFixed(1)} s ${sim.clock.shared ? '(shared clock)' : '(own clock)'}`)),
        kv([['Run', sim.run], ['Applied roles', roles], ['Tasks', tasks],
          ['Progress', `${model.coverage.survey.length} survey · ${model.coverage.inspection.length} inspection · ${model.coverage.verification.length} verification records`],
          ['Attention', `${active} active restriction(s) · ${open} unresolved incident(s)`]]),
        h('a', {class: 'btn primary', href: `#/s/${enc(sim.key)}/overview`, style: 'text-align:center;text-decoration:none'}, 'Open simulation'));
    },

    // ---------- Simulation areas ----------
    viewSim(sim, model, time, crumbs) {
      const route = this.state.route;
      if (route.view === 'uav') return this.viewUav(sim, model, time, crumbs);
      const area = route.area;
      const label = (AREAS.concat(EXPERIMENT_AREAS).find(([a]) => a === area) || [area, 'Unknown area'])[1];
      crumbs.push([label, route.id ? `#/s/${enc(sim.key)}/${area}` : null]);
      if (route.id) crumbs.push([area === 'events' ? `Event ${Number(route.id) + 1}` : route.id.replace(/^incident:/, 'Incident '), null]);
      const views = {overview: this.viewOverview, map: this.viewMap, fleet: this.viewFleet, cameras: this.viewCameras, tasks: this.viewTasks,
        risks: this.viewRisks, targets: this.viewTargets, events: this.viewEvents, optimisation: (s) => this.viewOptimisation(s), sources: this.viewSources};
      const fn = views[area];
      if (!fn) return h('div', {}, h('h1', {}, 'Unknown area'), h('p', {}, h('a', {href: `#/s/${enc(sim.key)}/overview`}, 'Open the simulation overview')));
      const notes = sim.notes.length ? h('div', {class: 'notice info'}, h('div', {}, sim.notes.map((n) => h('p', {class: 'small'}, n)))) : null;
      const body = fn.call(this, sim, model, time, crumbs);
      return h('div', {}, area === 'overview' ? notes : null, body);
    },

    fleetList(sim, model, time, selected) {
      return h('div', {}, [...model.fleet.values()].map((uav) => {
        const pose = D.poseAt(sim, uav.id, time);
        return h('a', {class: `fleet-item${uav.id === selected ? ' selected' : ''}`, href: `#/s/${enc(sim.key)}/uav/${enc(uav.id)}/status`, style: 'text-decoration:none;color:inherit'},
          h('span', {class: `uav-dot${uav.id === selected ? ' sel' : ''}${pose.stale ? ' hollow' : ''}`}),
          h('span', {class: 'name'}, uav.id), h('span', {class: 'small'}, poseLabel(pose)),
          h('span', {class: 'meta'}, `${uav.applied || 'role not applied'}${uav.requested ? ` · requested ${uav.requested.role} (pending)` : ''} · ${uav.task ? `${uav.task} · ${uav.phase}` : (uav.lastTask ? `last ${uav.lastTask.task} ${uav.lastTask.phase}` : 'no task')} · ${uav.contact}`));
      }));
    },

    attention(sim, model) {
      const items = [];
      const href = (area, id) => `#/s/${enc(sim.key)}/${area}${id ? `/${enc(id)}` : ''}`;
      for (const risk of model.risks.values()) if (risk.status === 'active') items.push(['Active restriction', `${risk.region || risk.id} · ${D.text(risk.reason, 120)}`, href('risks', risk.id)]);
      for (const incident of model.incidents.values()) if (incident.status !== 'recovered') items.push(['Unresolved incident', `${incident.uav} · ${incident.status}`, href('risks', `incident:${incident.id}`)]);
      for (const target of model.targets.values()) if (!['confirmed', 'rejected'].includes(target.state)) items.push(['Candidate', `${target.id} · ${target.state}`, href('targets', target.id)]);
      for (const uav of model.fleet.values()) if (uav.requested) items.push(['Role change pending', `${uav.id}: ${uav.applied || 'none'} → ${uav.requested.role}`, `#/s/${enc(sim.key)}/uav/${enc(uav.id)}/status`]);
      for (const missing of model.lifecycle.pending || []) items.push(['Awaiting acknowledgement', missing, `#/s/${enc(sim.key)}/uav/${enc(missing)}/status`]);
      if (!items.length) return h('p', {class: 'muted'}, 'No active restrictions, unresolved incidents, pending candidates or pending role changes at this time.');
      return h('ul', {class: 'list'}, items.map(([kind, textValue, link]) => h('li', {}, h('span', {}, h('strong', {}, `${kind}: `), textValue), h('a', {href: link}, 'Inspect'))));
    },

    recentEvents(sim, model, count) {
      const recent = model.visible.slice(-count).reverse();
      if (!recent.length) return h('p', {class: 'muted'}, 'No events recorded by this time.');
      return h('ul', {class: 'list'}, recent.map((e) => h('li', {}, h('time', {}, seconds(e.time_s)),
        h('a', {href: `#/s/${enc(sim.key)}/events/${e._seq}`, style: 'flex:1'}, D.eventSummary(e)))));
    },

    lifecycleBlock(sim, model) {
      const life = model.lifecycle;
      const signal = model.signals.complete || model.signals.abort;
      if (!signal && !model.closed && !model.closeoutTimedOut && !(sim.result && model.time >= sim.end)) return null;
      const rows = sim.uavs.map((uav) => {
        const u = model.fleet.get(uav);
        const ack = signal ? signal.acks[uav] : undefined;
        return h('tr', {}, h('td', {}, h('a', {href: `#/s/${enc(sim.key)}/uav/${enc(uav)}/status`}, uav)), h('td', {}, u.applied || '—'),
          h('td', {}, u.requested ? u.requested.role : '—'), h('td', {}, signal ? (ack !== undefined ? `Acknowledged ${seconds(ack)}` : 'No acknowledgement yet') : '—'));
      });
      return h('div', {class: `notice ${life.tone === 'done' ? 'info' : 'warn'}`},
        h('div', {style: 'flex:1'}, h('strong', {}, life.label), h('span', {}, life.detail),
          model.objective ? h('p', {class: 'small'}, `Objective met for ${model.objective.candidate} at ${seconds(model.objective.time_s)}. ${D.text(model.objective.note, 200)}`) : null,
          signal ? h('div', {class: 'table-wrap'}, h('table', {}, h('thead', {}, h('tr', {}, h('th', {}, 'UAV'), h('th', {}, 'Applied role'), h('th', {}, 'Requested role'), h('th', {}, 'Acknowledgement'))), h('tbody', {}, rows))) : null,
          model.riskCloseout ? h('p', {class: 'small'}, `Risk closeout at ${seconds(model.riskCloseout.time_s)}: unresolved incidents ${(model.riskCloseout.unresolved_incidents || []).join(', ') || 'none'}; recovered ${(model.riskCloseout.recovered_incidents || []).join(', ') || 'none'}.`) : null,
          h('div', {class: 'actions'}, h('a', {href: `#/s/${enc(sim.key)}/events`}, 'View closeout events'))));
    },

    viewOverview(sim, model, time) {
      const selected = this.selectedUav(sim);
      return h('div', {},
        h('h1', {}, sim.objective || sim.label),
        h('p', {class: 'muted'}, `${sim.label} · run ${sim.run || '—'}${sim.scenario ? ` · scenario ${sim.scenario}` : ''}${sim.strategy ? ` · strategy ${D.text(sim.strategy.name, 60)}` : ''}`),
        this.lifecycleBlock(sim, model),
        h('div', {class: 'grid-2'},
          h('div', {class: 'stack'}, this.mapBlock(sim, model, time, false),
            h('div', {class: 'panel'}, h('div', {class: 'stats'},
              h('div', {class: 'stat'}, h('b', {}, sim.uavs.length), 'UAVs'),
              h('div', {class: 'stat'}, h('b', {}, model.coverage.survey.length), 'survey records'),
              h('div', {class: 'stat'}, h('b', {}, model.coverage.inspection.length), sim.result ? `inspections (of ${sim.result.required} rooms)` : 'inspection records'),
              h('div', {class: 'stat'}, h('b', {}, model.coverage.verification.length), 'verified targets'),
              h('div', {class: 'stat'}, h('b', {}, model.lifecycle.state), 'mission state')))),
          h('div', {class: 'stack'},
            h('section', {class: 'panel', 'aria-labelledby': 'fleet-h'}, h('h2', {id: 'fleet-h'}, 'Fleet'), this.fleetList(sim, model, time, selected)),
            h('section', {class: 'panel', 'aria-labelledby': 'att-h'}, h('h2', {id: 'att-h'}, 'Attention'), this.attention(sim, model)),
            h('section', {class: 'panel', 'aria-labelledby': 'ev-h'}, h('div', {class: 'head-row'}, h('h2', {id: 'ev-h'}, 'Recent events'), h('a', {href: `#/s/${enc(sim.key)}/events`}, 'View all events →')),
              this.recentEvents(sim, model, 5)))));
    },

    viewMap(sim, model, time) {
      const selected = this.selectedUav(sim);
      return h('div', {}, h('h1', {}, '3D Map'),
        h('div', {class: 'grid-2'}, this.mapBlock(sim, model, time, false),
          h('div', {class: 'stack'},
            selected ? h('div', {class: 'panel'}, h('h2', {}, selected), uavFacts(sim, model, time, selected), h('a', {href: `#/s/${enc(sim.key)}/uav/${enc(selected)}/status`}, 'View details')) : null,
            h('section', {class: 'panel'}, h('h2', {}, 'Fleet'), this.fleetList(sim, model, time, selected)),
            h('section', {class: 'panel'}, h('h2', {}, 'Map sources'), mapSourceFacts(sim, time)))));
    },

    viewFleet(sim, model, time) {
      const selected = this.selectedUav(sim);
      const rows = [...model.fleet.values()].map((uav) => h('tr', {class: `clickable${uav.id === selected ? ' selected' : ''}`},
        h('td', {}, h('a', {href: `#/s/${enc(sim.key)}/uav/${enc(uav.id)}/status`}, uav.id)),
        h('td', {}, uav.applied || 'not applied', uav.requested ? h('div', {class: 'small'}, `requested ${uav.requested.role} (pending)`) : null),
        h('td', {}, uav.task || (uav.lastTask ? `last: ${uav.lastTask.task}` : '—')), h('td', {}, uav.phase || '—'), h('td', {}, uav.contact),
        h('td', {}, poseLabel(D.poseAt(sim, uav.id, time)))));
      return h('div', {}, h('h1', {}, 'Fleet'), h('p', {class: 'muted'}, `${sim.uavs.length} UAVs in ${sim.label}. Roles shown are applied roles; a requested role is shown only while a change is pending.`),
        h('div', {class: 'grid-2e'},
          h('div', {class: 'panel table-wrap'}, h('table', {}, h('thead', {}, h('tr', {}, ['UAV', 'Applied role', 'Task', 'Execution', 'Contact', 'Pose'].map((c) => h('th', {scope: 'col'}, c)))), h('tbody', {}, rows))),
          this.mapBlock(sim, model, time, true)));
    },

    // ---------- UAV ----------
    viewUav(sim, model, time, crumbs) {
      const route = this.state.route; const uav = route.uav;
      crumbs.push(['Fleet', `#/s/${enc(sim.key)}/fleet`]);
      if (!sim.uavs.includes(uav)) {
        crumbs.push([uav || 'UAV', null]);
        return h('div', {}, h('h1', {}, 'UAV unavailable'), h('div', {class: 'empty'}, h('strong', {}, `${uav || 'This UAV'} is not part of ${sim.label}.`),
          h('span', {}, 'The selection was not carried into this simulation. Choose a UAV from its fleet.'), this.fleetList(sim, model, time, null)));
      }
      crumbs.push([uav, route.tab === 'status' ? null : `#/s/${enc(sim.key)}/uav/${enc(uav)}/status`]);
      if (route.tab !== 'status') crumbs.push([route.tab === 'camera' ? 'Camera' : 'History', null]);
      const tab = (key, label) => h('a', {href: `#/s/${enc(sim.key)}/uav/${enc(uav)}/${key}`, 'aria-current': route.tab === key ? 'page' : null}, label);
      const chips = h('div', {class: 'chips', role: 'group', 'aria-label': 'Select UAV in this simulation'}, sim.uavs.map((id) =>
        h('a', {class: 'btn small', href: `#/s/${enc(sim.key)}/uav/${enc(id)}/${route.tab}`, 'aria-pressed': id === uav ? 'true' : 'false', style: 'text-decoration:none'}, id)));
      let body;
      if (route.tab === 'camera') body = this.uavCamera(sim, model, time, uav);
      else if (route.tab === 'history') body = this.eventTable(sim, model, {uav});
      else {
        body = h('div', {class: 'grid-2'}, this.mapBlock(sim, model, time, false),
          h('section', {class: 'panel'}, h('h2', {}, uav), uavFacts(sim, model, time, uav), uavLinks(sim, model, uav)));
      }
      return h('div', {}, h('h1', {}, `${uav} · ${sim.label}`), h('nav', {class: 'tabs', 'aria-label': 'UAV views'}, tab('status', 'Status'), tab('camera', 'Camera'), tab('history', 'History')), chips, body);
    },

    uavCamera(sim, model, time, uav) {
      const cameras = sim.cameras.filter((c) => c.uav === uav);
      const back = h('div', {class: 'chips'}, h('a', {class: 'btn outline small', href: `#/s/${enc(sim.key)}/cameras`, style: 'text-decoration:none'}, 'Camera wall'),
        h('a', {class: 'btn small', href: `#/s/${enc(sim.key)}/uav/${enc(uav)}/status`, style: 'text-decoration:none'}, 'UAV status'));
      if (!cameras.length) {
        return h('div', {}, back, h('div', {class: 'grid-2'}, cameraFrame(this, sim, null, time, uav, true),
          h('div', {class: 'panel'}, h('h2', {}, 'Camera source'), kv([['Camera', 'None advertised for this UAV'], ['Profile', sim.cameraProfile || 'This source records no camera streams']]),
            h('p', {class: 'small muted'}, 'Raw first-person video needs a camera-capable simulator profile and a recorded or live camera producer. The inspected ROS 3D-LiDAR drone has no camera.'))));
      }
      return h('div', {}, back, cameras.map((camera) => {
        const state = D.frameAt(camera, sim, time);
        const frust = M.frustaAt(sim, time).find((f) => f.camera === camera.id);
        const pose = D.poseAt(sim, uav, time);
        return h('div', {class: 'grid-2', style: 'margin-bottom:14px'}, cameraFrame(this, sim, camera, time, uav, true),
          h('div', {class: 'stack'}, this.mapBlock(sim, model, time, true),
            h('div', {class: 'panel'}, h('h2', {}, `${uav} / ${camera.id}`), kv([
              ['Source', `${camera.producer || '—'} ${camera.topic ? `· ${camera.topic}` : ''}`],
              ['Selected time', seconds(time)],
              ['Frame acquired', state.frame ? `${seconds(state.frame.acquired.seconds)} (${state.frame.acquired.clock_id})` : '—'],
              ['Frame age', state.age === undefined || state.age === null ? 'not comparable or no frame' : seconds(state.age)],
              ['Feed state', state.status],
              ['Pose acquired', pose.sample ? seconds(pose.sample.acquired.seconds) : poseLabel(pose)],
              ['Alignment', frust ? `frustum shown (calibration from ${camera.calibration.source || 'recording'}, pose within 0.1 s of frame)` : camera.calibration ? 'not shown: no shared pose within 0.1 s of this frame' : 'not supplied (no calibration)']]),
            sim.sourceKind === 'fixture' || this.state.dataset.sourceKind === 'fixture' ? h('p', {class: 'small notice fixture'}, 'Fixture frame: a generated test pattern, not camera footage.') : null)));
      }));
    },

    // ---------- Cameras ----------
    viewCameras(sim, model, time) {
      const tiles = sim.uavs.flatMap((uav) => {
        const cameras = sim.cameras.filter((c) => c.uav === uav);
        if (!cameras.length) return [h('div', {class: 'card'}, h('div', {class: 'head-row'}, h('h3', {}, uav), h('span', {class: 'small muted'}, roleText(model.fleet.get(uav)))), cameraFrame(this, sim, null, time, uav, false))];
        return cameras.map((camera) => h('div', {class: 'card'}, h('div', {class: 'head-row'}, h('h3', {}, `${uav} · ${camera.id}`),
          h('a', {class: 'btn small', href: `#/s/${enc(sim.key)}/uav/${enc(uav)}/camera`, style: 'text-decoration:none'}, 'Open camera')),
        h('p', {class: 'small muted'}, roleText(model.fleet.get(uav))), cameraFrame(this, sim, camera, time, uav, false)));
      });
      const rows = sim.uavs.flatMap((uav) => {
        const cameras = sim.cameras.filter((c) => c.uav === uav);
        const u = model.fleet.get(uav);
        if (!cameras.length) return [h('tr', {}, h('td', {}, uav), h('td', {}, '—'), h('td', {}, '—'), h('td', {}, 'Unavailable in this profile'), h('td', {}, u.applied || '—'), h('td', {}, u.task || '—'))];
        return cameras.map((camera) => { const s = D.frameAt(camera, sim, time);
          return h('tr', {}, h('td', {}, uav), h('td', {}, camera.id), h('td', {}, s.frame ? seconds(s.frame.acquired.seconds) : '—'),
            h('td', {}, s.stale ? `Stale · last frame ${seconds(s.frame.acquired.seconds)}` : s.status), h('td', {}, u.applied || '—'), h('td', {}, u.task || '—')); });
      });
      return h('div', {}, h('h1', {}, 'Camera wall'), h('p', {class: 'muted'}, `Selected time ${seconds(time)}. Feed state is independent of pose and job status. Each tile shows its own frame time.`),
        this.state.dataset.sourceKind === 'fixture' ? h('div', {class: 'notice fixture'}, h('div', {}, h('strong', {}, 'Fixture frames'), h('span', {}, 'These are generated test patterns used to check camera handling. They are not camera footage.'))) : null,
        h('div', {class: 'cards'}, tiles),
        h('div', {class: 'panel table-wrap', style: 'margin-top:14px'}, h('table', {}, h('thead', {}, h('tr', {}, ['UAV', 'Camera', 'Frame acquired', 'Status', 'Applied role', 'Task'].map((c) => h('th', {scope: 'col'}, c)))), h('tbody', {}, rows))));
    },

    // ---------- Tasks ----------
    viewTasks(sim, model, time) {
      const id = this.state.route.id;
      if (id) return this.taskDetail(sim, model, time, id);
      const groups = {active: ['created', 'proposed', 'accepted', 'applied', 'cancellation requested', 'pending', 'waiting', 'known from events'],
        blocked: ['blocked'], completed: ['succeeded', 'cancelled', 'failed', 'rejected', 'withdrawn', 'resolved without report']};
      const filter = this.state.filters.tasks;
      const tasks = [...model.tasks.values()].filter((t) => filter === 'all' || groups[filter].includes(t.status));
      const button = (key, label) => h('button', {class: 'btn small', type: 'button', 'aria-pressed': filter === key ? 'true' : 'false',
        onclick: () => { this.state.filters.tasks = key; this.render(); }}, label);
      const rows = tasks.map((task) => { const attempt = model.attempts.get(task.attempts[task.attempts.length - 1]);
        return h('tr', {}, h('td', {}, h('a', {href: `#/s/${enc(sim.key)}/tasks/${enc(task.id)}`}, task.id)), h('td', {}, task.kind || '—'),
          h('td', {}, task.owner || (attempt ? `${attempt.uav} (last)` : 'unassigned')), h('td', {}, task.status),
          h('td', {}, attempt ? `${attempt.number}/${attempt.max}` : '—'), h('td', {}, task.reason || '—')); });
      return h('div', {}, h('h1', {}, 'Mission tasks'),
        h('div', {class: 'chips', role: 'group', 'aria-label': 'Filter tasks'}, button('all', 'All'), button('active', 'Active'), button('blocked', 'Blocked'), button('completed', 'Completed')),
        h('div', {class: 'panel table-wrap'}, rows.length ? h('table', {}, h('thead', {}, h('tr', {}, ['Task', 'Kind (routine)', 'Owner', 'Status', 'Attempt', 'Recorded reason'].map((c) => h('th', {scope: 'col'}, c)))), h('tbody', {}, rows))
          : h('p', {class: 'muted'}, sim.dialect === 'legacy' ? 'Legacy traces record assignments per UAV, not a task queue. See Events.' : 'No tasks match this filter at this time.')));
    },

    taskDetail(sim, model, time, id) {
      const task = model.tasks.get(id);
      this.crumbTail = id;
      if (!task) return h('div', {}, h('h1', {}, id), h('div', {class: 'empty'}, h('strong', {}, 'Task not recorded by this time'), h('span', {}, 'It may be created later in the replay, or belong to another simulation.'), h('p', {}, h('a', {href: `#/s/${enc(sim.key)}/tasks`}, 'All tasks'))));
      const attemptId = task.attempts[task.attempts.length - 1]; const attempt = model.attempts.get(attemptId);
      const decision = task.decisions[task.decisions.length - 1];
      const risks = [...model.risks.values()].filter((r) => task.attempts.some((a) => r.attempts.has(a)) || (task.blockers && Object.values(task.blockers).some((v) => String(v).includes(r.constraint || '\u0000'))));
      return h('div', {}, h('h1', {}, `Task ${task.id}`),
        h('div', {class: 'grid-2'},
          h('div', {class: 'stack'}, this.mapBlock(sim, model, time, true),
            h('section', {class: 'panel'}, h('h2', {}, 'Events for this task'), this.eventTable(sim, model, {task: task.id, attempts: task.attempts}, true))),
          h('div', {class: 'stack'},
            h('section', {class: 'panel'}, kv([['Task ID', task.id], ['Kind (routine)', task.kind], ['Status', task.status], ['Owner', task.owner || 'none'],
              ['Attempt', attempt ? `${attempt.id} (${attempt.number} of ${attempt.max})` : 'none yet'], ['Requested role', attempt ? attempt.role : '—'],
              ['Created', seconds(task.created)], ['Verifies candidate', task.verifies], ['Recorded reason', task.reason]]),
            attempt ? h('a', {href: `#/s/${enc(sim.key)}/uav/${enc(attempt.uav)}/status`}, `Inspect ${attempt.uav}`) : null,
            task.verifies ? h('p', {}, h('a', {href: `#/s/${enc(sim.key)}/targets/${enc(task.verifies)}`}, `Open candidate ${task.verifies}`)) : null),
            attempt ? h('section', {class: 'panel'}, h('h2', {}, 'Attempt lifecycle'), h('ol', {class: 'steps'}, attempt.phases.map((p) => h('li', {}, p.phase, h('br'), seconds(p.t)))),
              attempt.reconcile ? h('p', {class: 'small'}, `Reconciliation: ${attempt.reconcile}`) : null) : null,
            h('section', {class: 'panel'}, h('h2', {}, 'Allocation evidence'), decision ? kv([['Chosen UAV', decision.uav], ['Priority', decision.priority],
              ['Travel cost', seconds(decision.travel_cost_s)], ['Ordering', decision.ordering],
              ['Other eligible', (decision.other_eligible || []).map((x) => Array.isArray(x) ? `${x[0]} (${x[1]} s)` : pretty(x)).join(', ') || 'none'],
              ['Not eligible', Object.entries(decision.not_eligible || {}).map(([k, v]) => `${k}: ${v}`).join('; ') || 'none']]) : h('p', {class: 'muted'}, 'No allocation decision recorded for this task.'),
            task.blockers ? h('div', {}, h('h3', {style: 'margin-top:8px'}, 'Why it was blocked'), kv(Object.entries(task.blockers).map(([k, v]) => [k, pretty(v)]))) : null),
            risks.length ? h('section', {class: 'panel'}, h('h2', {}, 'Related restrictions'), h('ul', {class: 'list'}, risks.map((r) => h('li', {}, h('a', {href: `#/s/${enc(sim.key)}/risks/${enc(r.id)}`}, r.id), r.status)))) : null,
            h('p', {class: 'small muted'}, 'Viewing a task cannot change its outcome. Status comes from recorded executor reports and scheduler events.'))));
    },

    // ---------- Risks ----------
    viewRisks(sim, model, time) {
      const id = this.state.route.id;
      if (id) return this.riskDetail(sim, model, time, id);
      const filter = this.state.filters.risks;
      const risks = [...model.risks.values()].filter((r) => filter === 'all' || r.status === 'active');
      const incidents = [...model.incidents.values()].filter((i) => filter === 'all' || i.status !== 'recovered');
      const button = (key, label) => h('button', {class: 'btn small', type: 'button', 'aria-pressed': filter === key ? 'true' : 'false', onclick: () => { this.state.filters.risks = key; this.render(); }}, label);
      return h('div', {}, h('div', {class: 'head-row'}, h('h1', {}, 'Risks and incidents'), h('div', {class: 'chips', role: 'group', 'aria-label': 'Filter risks'}, button('active', 'Active'), button('all', 'All'))),
        h('div', {class: 'grid-2'}, this.mapBlock(sim, model, time, false),
          h('div', {class: 'stack'},
            h('section', {class: 'panel'}, h('h2', {}, `Restrictions (${[...model.risks.values()].filter((r) => r.status === 'active').length} active)`),
              risks.length ? h('ul', {class: 'list'}, risks.map((r) => h('li', {}, h('span', {}, h('strong', {}, r.region || r.id), h('br'), h('span', {class: 'small'}, `${r.status} · ${D.text(r.reason, 120)} · reported ${seconds(r.opened)} · source ${r.source || '—'}`)),
                h('a', {href: `#/s/${enc(sim.key)}/risks/${enc(r.id)}`}, 'Inspect')))) : h('p', {class: 'muted'}, 'None recorded for this filter.')),
            h('section', {class: 'panel'}, h('h2', {}, `Incidents (${[...model.incidents.values()].filter((i) => i.status !== 'recovered').length} unresolved)`),
              incidents.length ? h('ul', {class: 'list'}, incidents.map((i) => h('li', {}, h('span', {}, h('strong', {}, `${i.id} · ${i.uav}`), h('br'), h('span', {class: 'small'}, `${i.status} · opened ${seconds(i.opened)}`)),
                h('a', {href: `#/s/${enc(sim.key)}/risks/${enc(`incident:${i.id}`)}`}, 'Inspect')))) : h('p', {class: 'muted'}, 'None recorded for this filter.')))));
    },

    riskDetail(sim, model, time, id) {
      const back = h('p', {}, h('a', {href: `#/s/${enc(sim.key)}/risks`}, '← All risks'));
      const isIncident = id.startsWith('incident:');
      const record = isIncident ? model.incidents.get(id.slice(9)) : model.risks.get(id);
      if (!record) return h('div', {}, h('h1', {}, id), back, h('div', {class: 'empty'}, h('strong', {}, 'Not recorded by this time'), h('span', {}, 'Seek later in the replay or check the simulation.')));
      const history = h('ol', {class: 'list'}, record.history.map((e) => h('li', {}, h('time', {}, seconds(e.time_s)), h('a', {href: `#/s/${enc(sim.key)}/events/${e._seq}`, style: 'flex:1'}, D.eventSummary(e)))));
      const facts = isIncident
        ? kv([['Status', record.status], ['UAV', h('a', {href: `#/s/${enc(sim.key)}/uav/${enc(record.uav)}/status`}, record.uav)], ['State at opening', record.state], ['Last region', record.region],
          ['Attempts held', (record.attempts || []).join(', ')], ['Reason', record.reason], ['Opened', seconds(record.opened)]])
        : kv([['Status', record.status], ['Reason', record.reason], ['Region', record.region], ['Reported', seconds(record.opened)], ['Source', record.source],
          ['Evidence', record.evidence], ['Observed at', seconds(record.observed)], ['Constraint', record.constraint],
          ['Affected attempts', [...record.attempts].join(', ') || 'none recorded'],
          ['Clearance', record.cleared ? `${seconds(record.cleared.time_s)} · ${D.text(record.cleared.reason, 120)} · evidence ${D.text(record.cleared.evidence, 80)} from ${D.text(record.cleared.source, 60)}` : 'Clearance not recorded']]);
      return h('div', {}, h('h1', {}, isIncident ? `Incident ${record.id}` : `Restriction ${record.region || record.id}`), back,
        h('div', {class: 'grid-2'}, this.mapBlock(sim, model, time, false),
          h('div', {class: 'stack'}, h('section', {class: 'panel'}, facts), h('section', {class: 'panel'}, h('h2', {}, 'History'), history),
            h('p', {class: 'small muted'}, 'Viewing this record does not clear or change it. Clearance and recovery come only from recorded risk events.'))));
    },

    // ---------- Targets ----------
    viewTargets(sim, model, time) {
      const id = this.state.route.id;
      if (id) return this.targetDetail(sim, model, time, id);
      const targets = [...model.targets.values()];
      const confirmed = targets.filter((t) => t.state === 'confirmed').length;
      const rows = targets.map((t) => h('tr', {}, h('td', {}, h('a', {href: `#/s/${enc(sim.key)}/targets/${enc(t.id)}`}, t.id)), h('td', {}, t.reporter || '—'),
        h('td', {}, t.state), h('td', {}, t.verifier || '—'), h('td', {}, t.captured !== undefined ? `captured ${seconds(t.captured)}${t.received !== undefined ? ` · received ${seconds(t.received)}` : ''}` : '—')));
      return h('div', {}, h('h1', {}, 'Targets and sightings'), h('p', {class: 'muted'}, `${targets.length} candidate(s), ${confirmed} confirmed by recorded verification events.`),
        h('div', {class: 'grid-2'}, h('div', {class: 'panel table-wrap'}, rows.length ? h('table', {}, h('thead', {}, h('tr', {}, ['Candidate', 'Reporter', 'State', 'Verifier', 'Evidence time'].map((c) => h('th', {scope: 'col'}, c)))), h('tbody', {}, rows))
          : h('p', {class: 'muted'}, 'No sightings are recorded in this source by this time.')), this.mapBlock(sim, model, time, true)));
    },

    targetDetail(sim, model, time, id) {
      const target = model.targets.get(id);
      const back = h('p', {}, h('a', {href: `#/s/${enc(sim.key)}/targets`}, '← All targets'));
      if (!target) return h('div', {}, h('h1', {}, `Candidate ${id}`), back, h('div', {class: 'empty'}, h('strong', {}, 'Not recorded by this time')));
      const reporterCam = sim.cameras.find((c) => c.uav === target.reporter);
      const verifierCam = target.verifier ? sim.cameras.find((c) => c.uav === target.verifier) : null;
      const sv = target.secondView;
      return h('div', {}, h('div', {class: 'head-row'}, h('h1', {}, `Candidate ${target.id}`), chip(target.state, target.state === 'confirmed' ? 'done' : 'warn')), back,
        h('div', {class: 'grid-2e'},
          h('section', {class: 'panel'}, h('h2', {}, `Reporter ${target.reporter || '—'}`), kv([['Observation', target.observation], ['Evidence', target.evidence], ['Viewpoint', target.viewpoint],
            ['Captured', seconds(target.captured)], ['Received', seconds(target.received)], ['Reports', target.findings.length]]),
          typeof target.captured === 'number' && reporterCam ? cameraFrame(this, sim, reporterCam, target.captured, target.reporter, false, 'Nearest recorded frame at or before capture') : h('p', {class: 'small muted'}, 'No recorded camera frame for the reporter.')),
          h('section', {class: 'panel'}, h('h2', {}, `Verifier ${target.verifier || 'not recorded'}`), sv ? kv([['Verdict', sv.verdict], ['Task', sv.task], ['Attempt', sv.attempt], ['Observation', sv.observation], ['Evidence', sv.evidence], ['Recorded', seconds(sv.time_s)]])
            : h('p', {class: 'muted'}, target.task ? `Verification task ${target.task} recorded; no second view yet.` : 'No verification recorded.'),
          sv && verifierCam ? cameraFrame(this, sim, verifierCam, sv.time_s, target.verifier, false, 'Nearest recorded frame at or before the second view') : null,
          target.task ? h('p', {}, h('a', {href: `#/s/${enc(sim.key)}/tasks/${enc(target.task)}`}, `View task ${target.task}`)) : null)),
        h('section', {class: 'panel', style: 'margin-top:14px'}, h('h2', {}, 'Evidence lineage'), h('ol', {class: 'list'}, target.history.map((e) => h('li', {}, h('time', {}, seconds(e.time_s)), h('a', {href: `#/s/${enc(sim.key)}/events/${e._seq}`, style: 'flex:1'}, D.eventSummary(e))))),
          h('p', {class: 'small muted'}, 'Confirmation appears only after a recorded target_verified event. Image-to-map registration is a separate mapping/perception source.')));
    },

    // ---------- Events ----------
    viewEvents(sim, model, time) {
      const id = this.state.route.id;
      if (id !== null && id !== undefined) return this.eventDetail(sim, model, time, Number(id));
      const types = [...new Set(sim.events.map((e) => e.event))].sort();
      const f = this.state.filters;
      const type = h('select', {id: 'event-type', onchange: () => { f.eventType = type.value; this.render(); }}, new Option('All event types', ''), ...types.map((t) => { const o = new Option(t.replace(/_/g, ' '), t); o.selected = f.eventType === t; return o; }));
      const uav = h('select', {id: 'event-uav', onchange: () => { f.eventUav = uav.value; this.render(); }}, new Option('All UAVs', ''), ...sim.uavs.map((u) => { const o = new Option(u, u); o.selected = f.eventUav === u; return o; }));
      return h('div', {}, h('h1', {}, 'Mission events'), h('p', {class: 'muted'}, `Events recorded up to ${seconds(time)} in ${sim.label}. Seek the replay to see later events.`),
        h('div', {class: 'chips'}, h('label', {class: 'field'}, 'Event type', type), h('label', {class: 'field'}, 'UAV', uav)),
        h('div', {class: 'grid-2'}, h('div', {class: 'panel'}, this.eventTable(sim, model, {type: f.eventType, uav: f.eventUav})), this.mapBlock(sim, model, time, true)));
    },

    eventTable(sim, model, filter, compact) {
      let events = model.visible;
      if (filter.type) events = events.filter((e) => e.event === filter.type);
      if (filter.uav) {
        const attempts = new Set([...model.attempts.values()].filter((a) => a.uav === filter.uav).map((a) => a.id));
        events = events.filter((e) => e.uav === filter.uav || e.source === filter.uav || e.verifier === filter.uav || attempts.has(e.attempt));
      }
      if (filter.task) events = events.filter((e) => e.task === filter.task || (filter.attempts || []).includes(e.attempt));
      const total = events.length; const shown = events.slice(-400);
      if (!total) return h('p', {class: 'muted'}, 'No matching events recorded by this time.');
      const sourceOf = (e) => e.producer || e.source || e.operator || (e.kind ? 'executor report' : e.event.startsWith('role_') ? 'role assigner' : e.event.startsWith('task_') || e.event.startsWith('allocation') ? 'task scheduler' : '—');
      return h('div', {class: 'table-wrap'}, total > shown.length ? h('p', {class: 'small muted'}, `Showing the latest ${shown.length} of ${total} events.`) : null,
        h('table', {}, h('thead', {}, h('tr', {}, ['Time', 'Event', 'UAV', 'Source', compact ? null : 'Detail'].filter(Boolean).map((c) => h('th', {scope: 'col'}, c)))),
          h('tbody', {}, shown.map((e) => h('tr', {}, h('td', {class: 'mono'}, seconds(e.time_s)), h('td', {}, h('a', {href: `#/s/${enc(sim.key)}/events/${e._seq}`}, e.event.replace(/_/g, ' '))),
            h('td', {}, e.uav || (e.attempt && model.attempts.get(e.attempt) ? model.attempts.get(e.attempt).uav : '—')), h('td', {}, D.text(sourceOf(e), 60)),
            compact ? null : h('td', {class: 'small'}, D.eventSummary(e)))))));
    },

    eventDetail(sim, model, time, seq) {
      const back = h('p', {}, h('a', {href: `#/s/${enc(sim.key)}/events`}, '← All events'));
      const index = sim.events.findIndex((e) => e._seq === seq);
      const event = sim.events[index];
      if (!event) return h('div', {}, h('h1', {}, 'Event unavailable'), back, h('div', {class: 'empty'}, h('strong', {}, 'No event with this number in this simulation.')));
      const future = event.time_s > time;
      const links = D.eventLinks(event).map((link) => {
        const map = {uav: `uav/${enc(link.id)}/status`, task: `tasks/${enc(link.id)}`, risk: `risks/${enc(link.id)}`, incident: `risks/${enc(`incident:${link.id}`)}`, target: `targets/${enc(link.id)}`};
        if (link.kind === 'attempt') { const a = model.attempts.get(link.id); return a ? h('li', {}, h('a', {href: `#/s/${enc(sim.key)}/tasks/${enc(a.task)}`}, `Attempt ${link.id} (task ${a.task})`)) : h('li', {}, `Attempt ${link.id}`); }
        if (link.kind === 'uav' && !sim.uavs.includes(link.id)) return h('li', {}, `${link.field}: ${link.id}`);
        return h('li', {}, h('a', {href: `#/s/${enc(sim.key)}/${map[link.kind]}`}, `${link.field}: ${link.id}`));
      });
      const prev = sim.events[index - 1]; const next = sim.events[index + 1];
      const fields = Object.entries(event).filter(([k]) => k !== '_seq').map(([k, v]) => [k, pretty(v)]);
      return h('div', {}, h('h1', {}, event.event.replace(/_/g, ' ')), back,
        future ? h('div', {class: 'notice warn'}, h('div', {}, h('strong', {}, 'This event is after the selected replay time'), h('span', {}, `Selected ${seconds(time)}; event at ${seconds(event.time_s)}.`))) : null,
        h('div', {class: 'grid-2'}, this.mapBlock(sim, model, time, true),
          h('div', {class: 'stack'}, h('section', {class: 'panel'}, h('h2', {}, 'Source record'), kv(fields),
            h('p', {class: 'small muted'}, `Simulation ${sim.label} · run ${sim.run || '—'} · event ${seq + 1} of the recorded trace. ${event.run && sim.run && event.run !== sim.run ? `Warning: this event names run ${event.run}.` : ''}`)),
          h('section', {class: 'panel'}, h('h2', {}, 'Related records'), links.length ? h('ul', {class: 'list'}, links) : h('p', {class: 'muted'}, 'No related record IDs in this event.')),
          h('div', {class: 'chips'}, prev ? h('a', {class: 'btn small', href: `#/s/${enc(sim.key)}/events/${prev._seq}`, style: 'text-decoration:none'}, '← Previous event') : null,
            next ? h('a', {class: 'btn small', href: `#/s/${enc(sim.key)}/events/${next._seq}`, style: 'text-decoration:none'}, 'Next event →') : null,
            h('button', {class: 'btn small outline', type: 'button', onclick: () => this.setTime(event.time_s, false)}, 'Seek replay to this event')))));
    },

    // ---------- Optimisation ----------
    viewOptimisation(sim) {
      const ds = this.state.dataset;
      const head = h('h1', {}, 'Optimisation');
      if (!ds) return h('div', {}, head, h('p', {}, 'Load an experiment first.'));
      if (ds.kind === 'legacy-race') return h('div', {}, head, legacyOptimisation(ds.record));
      if (ds.kind !== 'strategy') return h('div', {}, head, h('div', {class: 'empty'}, h('strong', {}, 'No optimisation in this source'), h('span', {}, 'This recording has mission events only. Optimisation results come from strategy-race-v1 experiments.')));
      const r = ds.record; const job = this.state.job;
      const ranking = Array.isArray(r.ranking) ? r.ranking : null;
      const byId = new Map(r.candidates.map((c) => [c.id, c]));
      const ordered = ranking ? ranking.map((id) => byId.get(id)).filter(Boolean) : r.candidates;
      const decisions = new Map((r.decisions || []).map((d) => [d.candidate, d]));
      const leaders = new Set((r.generations || []).map((g) => g.leader));
      const rows = ordered.map((c, i) => { const s = c.development || {}; const d = decisions.get(c.id);
        return h('tr', {class: c.id === r.selected_from ? 'selected' : ''}, h('td', {}, ranking ? i + 1 : '—'), h('td', {}, c.id), h('td', {}, c.generation), h('td', {}, c.source),
          h('td', {}, D.text(c.settings && c.settings.name, 40)), h('td', {}, `${s.successes}/${(s.runs || []).length}`), h('td', {}, s.mean_elapsed_s === null || s.mean_elapsed_s === undefined ? 'no successes' : `${Number(s.mean_elapsed_s).toFixed(2)} s`),
          h('td', {}, s.role_changes), h('td', {}, (c.parents || []).join(', ') || '—'), h('td', {}, d ? (d.accepted ? 'accepted' : d.validation_passed ? 'passed, not used' : 'rejected') : leaders.has(c.id) ? 'generation leader' : 'evaluated')); });
      const lineage = [];
      let current = r.selected_from && byId.get(r.selected_from);
      const seen = new Set();
      while (current && !seen.has(current.id) && lineage.length < 12) { seen.add(current.id); lineage.unshift(current.id); current = (current.parents || []).length ? byId.get(current.parents[0]) : null; }
      const replayButtons = (r.generation_replays || []).map((g) => h('button', {class: 'btn small', type: 'button', 'aria-pressed': ds.generation === g.generation ? 'true' : 'false',
        onclick: () => { this.setGeneration(g.generation); this.go('#/all'); }}, `Replay generation ${g.generation}`));
      const live = job && !job.unknown && job.id === ds.runId && r.status === 'running';
      return h('div', {}, head,
        h('p', {class: 'muted'}, `${ds.title} · status ${D.text(r.status, 30)}${live ? ' (live job)' : ''} · generation ${(r.generations || []).length ? r.generations[r.generations.length - 1].generation : '—'} of ${r.config ? r.config.generations : '—'} · population ${r.config ? r.config.population : '—'} · ${r.races_run} mock races`),
        r.status === 'running' && !(r.generations || []).length ? h('div', {class: 'notice info'}, h('div', {}, h('strong', {}, 'Evaluating candidates'), h('span', {}, 'No generation has been logged yet.'))) : null,
        h('div', {class: 'grid-2'},
          h('section', {class: 'panel table-wrap'}, h('h2', {}, 'Candidates'),
            h('p', {class: 'small muted'}, ranking ? 'Order from the feature-7 rank function (resolved successes first, then mean time, then role changes), computed by the Python server.' : 'Listed in evaluation order. Ranking is computed only by the Python server; open this run through mission_server.py to see it.'),
            h('table', {}, h('thead', {}, h('tr', {}, ['Rank', 'ID', 'Gen', 'Source', 'Name', 'Resolved', 'Mean time', 'Role changes', 'Parents', 'Status'].map((c) => h('th', {scope: 'col'}, c)))), h('tbody', {}, rows))),
          h('div', {class: 'stack'},
            h('section', {class: 'panel'}, h('h2', {}, 'Recorded decision'), h('p', {}, r.decision_summary || (r.status === 'running' ? 'Not decided yet.' : '—')),
              kv([['Selected from', r.selected_from], ['Selected settings', r.selected_strategy ? Object.entries(r.selected_strategy).map(([k, v]) => `${k}=${v}`).join(', ') : '—'], ['Parent run', r.parent_run || 'none']]),
              r.stop_note ? h('p', {class: 'notice warn'}, r.stop_note) : null),
            h('section', {class: 'panel'}, h('h2', {}, 'Validation decisions'), (r.decisions || []).length ? h('ul', {class: 'list'}, r.decisions.map((d) => h('li', {}, h('span', {}, h('strong', {}, d.candidate), ` · ${D.text(d.reason, 400)}`)))) : h('p', {class: 'muted'}, 'No validation decisions recorded yet.'),
              h('p', {class: 'small muted'}, D.text(r.validation_note, 400))),
            h('section', {class: 'panel'}, h('h2', {}, 'Lineage of the selected strategy'), lineage.length ? h('p', {}, lineage.join(' → ')) : h('p', {class: 'muted'}, r.selected_from === 'incumbent' ? 'The incumbent was kept.' : 'Not available yet.')),
            h('section', {class: 'panel'}, h('h2', {}, 'Generations'), h('ul', {class: 'list'}, (r.generations || []).map((g) => h('li', {}, h('span', {}, h('strong', {}, `Generation ${g.generation}`), ` · leader ${g.leader} · ${D.text(g.leader_result, 120)} · new ${g.new_candidates.length}${g.note ? ` · ${g.note}` : ''}`)))),
              h('div', {class: 'chips', style: 'margin-top:8px'}, replayButtons),
              h('p', {class: 'small muted'}, 'Each generation replay saves the fixed baseline, dynamic baseline and development leader on the first development fixture. The leader can still fail validation.')),
            h('details', {class: 'panel'}, h('summary', {}, 'Limits recorded with this run'), h('ul', {}, (r.limits || []).map((l) => h('li', {class: 'small'}, D.text(l, 400))))))));
    },

    // ---------- Sources ----------
    viewSources(sim, model, time) {
      const ds = this.state.dataset; const selected = this.selectedUav(sim) || sim.uavs[0];
      const geo = sim.geometry; const cloud = D.cloudAt(sim, time); const grid = D.gridAt(sim, time);
      const row = (name, state, frame, acquired, published, detail) => h('tr', {}, h('th', {scope: 'row'}, name), h('td', {}, state), h('td', {}, frame || '—'), h('td', {}, acquired || '—'), h('td', {}, published || '—'), h('td', {class: 'small'}, detail || ''));
      const rows = [row('Event trace', `${sim.events.length} events`, '—', '—', '—', `${sim.dialect === 'legacy' ? 'Legacy lab trace' : 'Team scheduler events'} · clock ${sim.clock.id}`)];
      rows.push(geo && geo.clouds.length ? row('Shared cloud', cloud ? 'available at this time' : 'waiting', cloud && cloud.frame, 'not supplied (header is publication stamp)', cloud ? seconds(cloud.stamp.seconds) : '—', cloud ? `${cloud.producer} ${cloud.topic} · ${cloud.pointCount.toLocaleString()} points · revision ${cloud.revision === null ? 'not supplied' : cloud.revision}` : '')
        : row('Shared cloud', 'not in this source', '—', '—', '—', 'No LiDAR geometry recorded'));
      rows.push(geo && geo.grids.length ? row('Occupancy grid', grid ? 'available' : 'waiting', grid && grid.frame, '—', grid ? seconds(grid.stamp.seconds) : '—', grid ? `${grid.producer} ${grid.topic} · ${grid.resolution} m cells` : '')
        : row('Occupancy grid', 'unavailable', '—', '—', '—', 'No occupancy producer in this source'));
      for (const uav of sim.uavs) {
        const pose = D.poseAt(sim, uav, time); const s = pose.sample;
        rows.push(row(`${uav} pose`, pose.status, s ? (s.shared ? s.shared.frame : `raw ${s.rawFrame}`) : '—', s ? seconds(s.acquired.seconds) : '—', s && s.received ? seconds(s.received.seconds) : '—', s ? `${s.producer} · ${s.reason}` : ''));
      }
      for (const uav of sim.uavs) {
        const cameras = sim.cameras.filter((c) => c.uav === uav);
        if (!cameras.length) rows.push(row(`${uav} camera`, 'unavailable', '—', '—', '—', sim.cameraProfile || 'No camera advertised'));
        for (const camera of cameras) { const st = D.frameAt(camera, sim, time);
          rows.push(row(`${uav} ${camera.id}`, st.status, '—', st.frame ? seconds(st.frame.acquired.seconds) : '—', st.frame && st.frame.received ? seconds(st.frame.received.seconds) : '—', `${camera.producer} · calibration ${camera.calibration ? 'supplied' : 'not supplied'}`)); }
      }
      const reg = M.registeredAt(sim, time);
      rows.push(row('Registered images', sim.registered.length ? `${reg.filter((r) => r.complete).length} complete` : 'unavailable', geo ? geo.frame : '—', '—', '—', sim.registered.length ? reg.map((r) => (r.complete ? r.id : `${r.id}: missing ${r.missing}`)).join('; ') : 'No registration producer (mapping/perception)'));
      const transforms = sim.transforms.filter((t) => t && t.uav === selected);
      return h('div', {}, h('h1', {}, 'Sources'), h('p', {class: 'muted'}, `Sources for ${ds.title} · ${sim.label} · run ${sim.run || '—'} · selected time ${seconds(time)}. Connection and job status are shown separately in the header.`),
        h('div', {class: 'panel table-wrap'}, h('table', {}, h('thead', {}, h('tr', {}, ['Source', 'State', 'Frame', 'Acquired', 'Published / received', 'Detail'].map((c) => h('th', {scope: 'col'}, c)))), h('tbody', {}, rows))),
        h('div', {class: 'grid-2e', style: 'margin-top:14px'},
          h('section', {class: 'panel'}, h('h2', {}, `${selected} source details`), selected ? uavSourceDetail(sim, time, selected) : null,
            h('div', {class: 'chips', style: 'margin-top:8px'}, sim.uavs.map((u) => h('button', {class: 'btn small', type: 'button', 'aria-pressed': u === selected ? 'true' : 'false',
              onclick: () => { this.state.selection = {datasetKey: ds.key, simKey: sim.key, uav: u}; this.render(); }}, u)))),
          h('section', {class: 'panel'}, h('h2', {}, `${selected} transform chain`), transforms.length ? transforms.map((t) => h('div', {}, h('p', {}, chip(D.text(t.status, 40), t.status === 'available' ? 'done' : 'warn'), ' ', D.text(t.reason, 200)),
            h('p', {class: 'mono small'}, (Array.isArray(t.chain) ? t.chain : []).map((f) => D.text(f, 60)).join(' → ')))) : h('p', {class: 'muted'}, 'No transform record in this source.'))));
    },
  };

  // ---------- Shared presentation helpers ----------
  function poseLabel(pose) {
    if (!pose.sample) return pose.status === 'not recorded' ? 'Pose not recorded in this source' : 'Pose not received yet';
    const s = pose.sample;
    if (!s.shared) return `Shared pose unavailable · acquired ${seconds(s.acquired.seconds)}`;
    if (pose.wrongFrame) return `Pose in ${s.shared.frame} · not drawn`;
    return `${pose.stale ? 'Stale · ' : ''}acquired ${seconds(s.acquired.seconds)}${pose.age !== null && pose.age !== undefined ? ` · age ${pose.age.toFixed(1)} s` : ''}`;
  }
  function roleText(u) { return u ? `${u.applied || 'role not applied'}${u.requested ? ` · requested ${u.requested.role}` : ''} · ${u.task || 'no active task'}` : ''; }

  function uavFacts(sim, model, time, uavId) {
    const u = model.fleet.get(uavId); const pose = D.poseAt(sim, uavId, time); const s = pose.sample;
    const attempt = u.attempt ? model.attempts.get(u.attempt) : null;
    return kv([['Applied role', u.applied || 'not applied'], u.requested ? ['Requested role', `${u.requested.role} (pending since ${seconds(u.requested.t)})`] : ['Requested role', 'none pending'],
      ['Role reason', u.roleReason], ['Behaviour (routine)', u.behaviour], ['Task', u.task || (u.lastTask ? `none · last ${u.lastTask.task} ${u.lastTask.phase} at ${seconds(u.lastTask.t)}` : 'none')],
      ['Attempt', attempt ? `${attempt.id} · ${attempt.phase}` : '—'], ['Execution', u.phase], ['Contact', u.contact],
      ['Pose estimate', s && s.shared && !pose.wrongFrame ? s.shared.position.map((v) => v.toFixed(2)).join(', ') + ' m' : poseLabel(pose)],
      ['Pose frame', s ? (s.shared ? s.shared.frame : `raw ${s.rawFrame} (no shared pose)`) : '—'], ['Pose acquired', s ? `${seconds(s.acquired.seconds)}${pose.stale ? ' · stale' : ''}` : '—'],
      ['Pose source', s ? s.producer : '—'], u.legacyRoom || u.room ? ['Room (schematic)', u.room] : null]);
  }
  function uavLinks(sim, model, uavId) {
    const u = model.fleet.get(uavId); const base = `#/s/${enc(sim.key)}`;
    return h('div', {class: 'chips', style: 'margin-top:10px'}, u.task ? h('a', {class: 'btn small', href: `${base}/tasks/${enc(u.task)}`, style: 'text-decoration:none'}, 'Open task') : null,
      h('a', {class: 'btn small', href: `${base}/uav/${enc(uavId)}/camera`, style: 'text-decoration:none'}, 'Camera'),
      h('a', {class: 'btn small', href: `${base}/uav/${enc(uavId)}/history`, style: 'text-decoration:none'}, 'History'));
  }
  function uavSourceDetail(sim, time, uav) {
    const pose = D.poseAt(sim, uav, time); const s = pose.sample;
    if (!s) return h('p', {class: 'muted'}, poseLabel(pose));
    return h('div', {}, !s.shared ? h('div', {class: 'notice warn'}, h('div', {}, h('strong', {}, 'Transform to map missing'), h('span', {}, s.reason))) : null,
      kv([['Raw frame', s.rawFrame], ['Shared pose', s.shared ? `${s.shared.frame}: ${s.shared.position.map((v) => v.toFixed(2)).join(', ')}` : 'Unavailable'],
        ['Acquired', `${seconds(s.acquired.seconds)} (${s.acquired.clock_id})`], ['Received', s.received ? `${seconds(s.received.seconds)} (${s.received.clock_id})` : 'not recorded'],
        ['Producer / sequence', `${s.producer} / ${s.sequence}`], ['Mapping reason', s.reason]]));
  }
  function mapSourceFacts(sim, time) {
    const cloud = D.cloudAt(sim, time);
    if (!sim.geometry) return h('p', {class: 'muted'}, sim.dialect === 'legacy' ? 'Legacy graph events only (schematic).' : 'No map geometry in this source.');
    return kv([['Cloud', cloud ? `${cloud.producer} ${cloud.topic}` : 'none yet'], ['Frame', cloud ? cloud.frame : '—'], ['Header stamp', cloud ? seconds(cloud.stamp.seconds) : '—'],
      ['Revision', cloud ? (cloud.revision === null ? 'not supplied' : cloud.revision) : '—'], ['Recorded points', cloud ? cloud.pointCount.toLocaleString() : '—'],
      ['Corrected paths', `${D.pathsAt(sim, time).length} UAV path(s), history only`], ['Note', cloud ? cloud.note : '']]);
  }

  function cameraFrame(app, sim, camera, time, uav, large, caption) {
    const frameBox = h('div', {class: 'camera-frame'});
    if (!camera) {
      frameBox.classList.add('neutral');
      frameBox.append(h('div', {class: 'absent'}, h('strong', {}, 'Camera unavailable'), h('br'), sim.cameraProfile || 'No camera source in this simulator profile or recording.'));
      return frameBox;
    }
    const state = D.frameAt(camera, sim, time);
    if (!state.frame) {
      frameBox.classList.add('neutral');
      frameBox.append(h('div', {class: 'absent'}, h('strong', {}, state.status === 'not recorded' ? 'Camera frames not recorded' : 'Waiting for first frame'),
        h('br'), state.status === 'not recorded' ? 'This replay contains no frames for this camera.' : `No frame acquired by ${seconds(time)}.`));
      return h('div', {}, frameBox);
    }
    const url = app.payloadUrl(app.state.dataset, state.frame.payload);
    const img = h('img', {alt: `${uav} ${camera.id} frame acquired at ${state.frame.acquired.seconds.toFixed(1)} s${app.state.dataset.sourceKind === 'fixture' ? ' (fixture test pattern)' : ''}`});
    const key = `${app.state.dataset.key}/${sim.key}/${state.frame.payload}`;
    img.dataset.key = key;
    img.addEventListener('error', () => {
      if (img.dataset.key !== key) return;
      frameBox.replaceChildren(h('div', {class: 'absent'}, h('strong', {}, 'Recorded frame missing'), h('br'), `${state.frame.payload} was not found with this recording.`));
      frameBox.classList.add('neutral');
    });
    if (url) img.src = url; else setTimeout(() => img.dispatchEvent(new Event('error')), 0);
    frameBox.append(img, h('span', {class: 'tag'}, `${uav} · frame ${state.frame.acquired.seconds.toFixed(1)} s`),
      app.state.dataset.sourceKind === 'fixture' ? h('span', {class: 'tag right'}, 'Fixture') : null);
    const status = state.stale ? h('div', {class: 'camera-state warn'}, `Stale · last frame ${seconds(state.frame.acquired.seconds)} · selected ${seconds(time)}`)
      : h('div', {class: 'camera-state'}, `${caption || (app.state.dataset.sourceKind === 'live trace' ? 'Receiving' : 'Nearest recorded frame at or before the selected time')} · frame ${seconds(state.frame.acquired.seconds)}`);
    return h('div', {style: large ? '' : 'display:grid;gap:6px'}, frameBox, status);
  }

  function legacyOptimisation(race) {
    const rows = (race.leaderboard || []).map((e) => h('tr', {}, h('td', {}, D.text(e.strategy && e.strategy.name, 60)), h('td', {}, `${e.cleared}/${(race.development || []).length}`), h('td', {}, e.mean_clear_s === null ? '—' : `${e.mean_clear_s} s`)));
    return h('div', {}, h('p', {class: 'muted'}, 'Legacy lab race export (uav-clearance-race-v1). Values are shown as recorded by the earlier lab engine.'),
      h('div', {class: 'grid-2e'}, h('section', {class: 'panel table-wrap'}, h('h2', {}, 'Development leaderboard'), h('table', {}, h('thead', {}, h('tr', {}, h('th', {}, 'Strategy'), h('th', {}, 'Cleared'), h('th', {}, 'Mean time'))), h('tbody', {}, rows))),
        h('section', {class: 'panel'}, h('h2', {}, 'Generation history'), h('ul', {class: 'list'}, (race.history || []).map((g) => h('li', {}, `Generation ${g.generation} · ${D.text(g.leader, 80)} · ${g.cleared} cleared · mean ${g.mean_clear_s ?? '—'} s · ${g.evaluated} evaluated`))),
          race.promotion ? h('p', {}, h('strong', {}, 'Promotion: '), D.text(race.promotion, 300)) : null,
          h('h3', {style: 'margin-top:10px'}, 'Held-out / validation runs'), h('ul', {class: 'list'}, (race.holdout || []).flatMap((e) => (e.runs || []).map((run) => h('li', {}, `${D.text(e.strategy, 60)} · ${D.text(run.scenario, 40)} · ${D.text(run.outcome, 30)} · ${run.inspected}/${run.required}`)))))));
  }

  root.MCApp = App;
  root.MCView = {h, kv, chip, seconds, poseLabel};
  document.addEventListener('DOMContentLoaded', () => App.init());
})(window);
