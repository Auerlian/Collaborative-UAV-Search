/* Mission Control map views: shared 3D cloud (WebGL, with a Canvas 2D fallback),
 * the legacy room-graph schematic and small previews for the simulation cards.
 *
 * The map shows supplied data only. Points are observed LiDAR samples; empty
 * space stays empty (unknown). A UAV marker is drawn only for a pose that
 * mapping placed in the map frame. View changes and display sampling never
 * change the source arrays.
 */
(function (root) {
  'use strict';
  const D = root.MCData;
  const DEFAULT_BUDGET = 300000;
  const FALLBACK_BUDGET = 40000;
  const CACHE_LIMIT = 4;

  // ---------- Small maths helpers (column-major 4x4) ----------
  function perspective(fovy, aspect, near, far) {
    const f = 1 / Math.tan(fovy / 2); const nf = 1 / (near - far);
    return [f / aspect, 0, 0, 0, 0, f, 0, 0, 0, 0, (far + near) * nf, -1, 0, 0, 2 * far * near * nf, 0];
  }
  function lookAt(eye, target, up) {
    const z = norm(sub(eye, target)); const x = norm(cross(up, z)); const y = cross(z, x);
    return [x[0], y[0], z[0], 0, x[1], y[1], z[1], 0, x[2], y[2], z[2], 0, -dot(x, eye), -dot(y, eye), -dot(z, eye), 1];
  }
  function multiply(a, b) {
    const out = new Array(16);
    for (let c = 0; c < 4; c++) for (let r = 0; r < 4; r++) {
      out[c * 4 + r] = a[r] * b[c * 4] + a[4 + r] * b[c * 4 + 1] + a[8 + r] * b[c * 4 + 2] + a[12 + r] * b[c * 4 + 3];
    }
    return out;
  }
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const scale = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const norm = (a) => { const l = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };
  function rotate(q, v) { // quaternion xyzw applied to vector
    const [x, y, z, w] = q; const u = [x, y, z];
    const t = scale(cross(u, v), 2);
    return add(add(v, scale(t, w)), cross(u, t));
  }
  function qmul(a, b) {
    return [a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1], a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
      a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3], a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2]];
  }

  // ---------- Payload cache (bounded; source arrays are never modified) ----------
  const cache = new Map();
  function remember(key, promise) {
    cache.set(key, promise);
    while (cache.size > CACHE_LIMIT) cache.delete(cache.keys().next().value);
    return promise;
  }
  function cached(key, load) {
    if (cache.has(key)) { const value = cache.get(key); cache.delete(key); cache.set(key, value); return value; }
    return remember(key, load().catch((error) => { cache.delete(key); throw error; }));
  }

  function el(tag, attrs, ...children) {
    const node = document.createElement(tag);
    for (const [key, value] of Object.entries(attrs || {})) {
      if (value === undefined || value === null || value === false) continue;
      if (key === 'class') node.className = value;
      else if (key.startsWith('on')) node.addEventListener(key.slice(2), value);
      else node.setAttribute(key, value === true ? '' : value);
    }
    for (const child of children.flat()) if (child !== null && child !== undefined && child !== false) {
      node.append(child instanceof Node ? child : document.createTextNode(String(child)));
    }
    return node;
  }

  // ---------- WebGL programs ----------
  const POINT_VS = `attribute vec3 p; uniform mat4 m; uniform float size; uniform vec2 zr; varying float h; varying float zc;
    void main(){ gl_Position = m * vec4(p,1.0); gl_PointSize = size; h = clamp((p.z - zr.x) / max(zr.y - zr.x, 0.01), 0.0, 1.0); zc = p.z; }`;
  const POINT_FS = `precision mediump float; varying float h; varying float zc; uniform float clip; uniform float useClip;
    void main(){ if (useClip > 0.5 && zc > clip) discard; float g = 0.55 - 0.45 * h; gl_FragColor = vec4(g, g, g, 1.0); }`;
  const LINE_VS = `attribute vec3 p; uniform mat4 m; void main(){ gl_Position = m * vec4(p,1.0); }`;
  const LINE_FS = `precision mediump float; uniform vec4 c; void main(){ gl_FragColor = c; }`;
  const QUAD_VS = `attribute vec3 p; attribute vec2 uv; uniform mat4 m; varying vec2 v; void main(){ gl_Position = m * vec4(p,1.0); v = uv; }`;
  const QUAD_FS = `precision mediump float; varying vec2 v; uniform sampler2D tex; uniform float alpha;
    void main(){ vec4 c = texture2D(tex, v); if (c.a < 0.02) discard; gl_FragColor = vec4(c.rgb, c.a * alpha); }`;

  function program(gl, vs, fs) {
    const make = (type, source) => {
      const shader = gl.createShader(type); gl.shaderSource(shader, source); gl.compileShader(shader);
      if (!gl.getShaderParameter(shader, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(shader));
      return shader;
    };
    const prog = gl.createProgram();
    gl.attachShader(prog, make(gl.VERTEX_SHADER, vs)); gl.attachShader(prog, make(gl.FRAGMENT_SHADER, fs));
    gl.linkProgram(prog);
    if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(prog));
    return prog;
  }

  // ---------- MapView ----------
  class MapView {
    constructor(options) {
      this.options = options; // {loadPayload(dataset, name, kind), onSelect(uav), onFollowChange(bool), onLayers()}
      this.views = new Map(); // simulation key -> saved camera
      this.layers = {cloud: true, paths: true, uavs: true, regions: true, occupancy: false, registered: false, frusta: true};
      this.clip = {enabled: false, height: 2.2};
      this.pointSize = 2;
      this.budget = DEFAULT_BUDGET;
      this.follow = false;
      this.scene = null;
      this.cloudKey = null;
      this.cloudInfo = null;
      this.textures = new Map();
      this.build();
      this.initGL();
    }

    build() {
      this.status = el('span', {class: 'small'});
      this.layersButton = el('button', {class: 'btn small', type: 'button', 'aria-expanded': 'false', 'aria-haspopup': 'true',
        onclick: () => this.toggleLayers()}, 'Layers');
      this.fitButton = el('button', {class: 'btn small', type: 'button', onclick: () => { this.fit(); this.draw(); }}, 'Fit view');
      this.topButton = el('button', {class: 'btn small', type: 'button', 'aria-pressed': 'false', onclick: () => this.topView()}, 'Top view');
      this.followInput = el('input', {type: 'checkbox', onchange: () => this.setFollow(this.followInput.checked, true)});
      this.followLabel = el('label', {class: 'toggle small'}, this.followInput, 'Follow selected UAV');
      this.toolbar = el('div', {class: 'map-toolbar'}, el('strong', {}, 'Map'), this.status, el('span', {class: 'grow'}),
        this.followLabel, this.layersButton, this.fitButton, this.topButton);
      this.glCanvas = el('canvas', {'aria-hidden': 'true'});
      this.overlay = el('canvas', {class: 'overlay', 'aria-hidden': 'true'});
      this.empty = el('div', {class: 'map-empty', hidden: true});
      this.hint = el('div', {class: 'map-hint'}, 'Drag to orbit · Shift-drag to pan · Scroll to zoom · Keys: arrows, +/−, F, T');
      this.stage = el('div', {class: 'map-stage', tabindex: '0', role: 'application',
        'aria-label': 'Shared map view. Arrow keys orbit, Shift and arrows pan, plus and minus zoom, F fits, T shows the top view. Select UAVs from the fleet list.'},
      this.glCanvas, this.overlay, this.empty, this.hint);
      this.foot = el('div', {class: 'map-foot'});
      this.layersPanel = el('div', {class: 'layers', hidden: true, role: 'dialog', 'aria-label': 'Map layers and clipping'});
      this.element = el('div', {class: 'mapview'}, this.toolbar, this.stage, this.layersPanel, this.foot);
      this.layersPanel.addEventListener('keydown', (event) => {
        if (event.key === 'Escape') { event.stopPropagation(); this.toggleLayers(); this.layersButton.focus(); }
      });
      this.bindPointer();
      new ResizeObserver(() => this.draw()).observe(this.stage);
    }

    initGL() {
      let gl = null;
      try { gl = this.glCanvas.getContext('webgl', {antialias: true, preserveDrawingBuffer: true}); } catch (error) { gl = null; }
      this.gl = gl;
      if (!gl) { this.renderer = '2D fallback (WebGL unavailable)'; this.budget = FALLBACK_BUDGET; return; }
      this.renderer = 'WebGL';
      this.programs = {points: program(gl, POINT_VS, POINT_FS), lines: program(gl, LINE_VS, LINE_FS), quads: program(gl, QUAD_VS, QUAD_FS)};
      this.lineBuffer = gl.createBuffer();
      this.quadBuffer = gl.createBuffer();
    }

    // ----- Scene -----
    show(scene) {
      const previous = this.scene;
      if (previous && previous.sim.key !== scene.sim.key) this.saveView(previous);
      this.scene = scene;
      this.stage.classList.toggle('compact', !!scene.compact);
      this.followLabel.hidden = !scene.selected;
      if (!scene.selected && this.follow) this.setFollow(false, false);
      if (!previous || previous.sim.key !== scene.sim.key || previous.datasetKey !== scene.datasetKey) {
        this.layersPanel.hidden = true; this.layersButton.setAttribute('aria-expanded', 'false');
        if (!this.restoreView(scene)) this.camera = null;
      }
      this.updateCloud();
      this.updateTextures();
      this.renderLayers();
      this.draw();
    }

    viewKey(scene) { return `${scene.datasetKey}/${scene.sim.key}`; }
    saveView(scene) { if (this.camera) this.views.set(this.viewKey(scene), Object.assign({}, this.camera, {target: this.camera.target.slice()})); }
    restoreView(scene) {
      const saved = this.views.get(this.viewKey(scene));
      if (!saved) return false;
      this.camera = Object.assign({}, saved, {target: saved.target.slice()});
      return true;
    }

    mode() {
      const scene = this.scene;
      if (!scene) return 'none';
      if (scene.sim.geometry) return 'geometry';
      if (scene.sim.dialect === 'legacy') return 'schematic';
      return 'none';
    }

    updateCloud() {
      const scene = this.scene;
      const cloud = this.mode() === 'geometry' && this.layers.cloud ? D.cloudAt(scene.sim, scene.time) : null;
      const key = cloud ? `${scene.datasetKey}/${scene.sim.key}/${cloud.payload}/${this.budget}` : null;
      if (key === this.cloudKey) return;
      this.cloudKey = key;
      this.cloudInfo = cloud ? {cloud, state: 'loading', shown: 0} : null;
      this.releaseCloud();
      if (!cloud) return;
      cached(`${scene.datasetKey}/${scene.sim.key}/${cloud.payload}`, () => this.options.loadPayload(scene.dataset, cloud.payload, 'cloud', cloud.pointCount))
        .then((points) => {
          if (this.cloudKey !== key) return; // A newer cloud or selection replaced this request.
          const sampled = sample(points, this.budget);
          this.cloudInfo = {cloud, state: 'ready', shown: sampled.length / 3, total: points.length / 3, sampled};
          if (this.gl) {
            this.cloudBuffer = this.gl.createBuffer();
            this.gl.bindBuffer(this.gl.ARRAY_BUFFER, this.cloudBuffer);
            this.gl.bufferData(this.gl.ARRAY_BUFFER, sampled, this.gl.STATIC_DRAW);
          }
          if (!this.camera) this.fit();
          this.draw();
        })
        .catch((error) => {
          if (this.cloudKey !== key) return;
          this.cloudInfo = {cloud, state: 'error', error: error.message};
          this.draw();
        });
    }
    releaseCloud() {
      if (this.gl && this.cloudBuffer) this.gl.deleteBuffer(this.cloudBuffer);
      this.cloudBuffer = null;
    }

    updateTextures() {
      // Occupancy grid and registered images are separate sourced layers.
      const scene = this.scene;
      const wanted = new Map();
      if (this.mode() === 'geometry') {
        const grid = this.layers.occupancy ? D.gridAt(scene.sim, scene.time) : null;
        if (grid) wanted.set(`grid:${grid.payload}`, {kind: 'grid', grid});
        if (this.layers.registered) {
          for (const item of registeredAt(scene.sim, scene.time)) if (item.complete) wanted.set(`reg:${item.payload}`, {kind: 'registered', item});
        }
      }
      for (const [key, texture] of this.textures) {
        if (!wanted.has(key)) { if (this.gl && texture.tex) this.gl.deleteTexture(texture.tex); this.textures.delete(key); }
      }
      for (const [key, spec] of wanted) {
        if (this.textures.has(key)) continue;
        const entry = Object.assign({state: 'loading'}, spec);
        this.textures.set(key, entry);
        const datasetKey = scene.datasetKey;
        const load = spec.kind === 'grid'
          ? this.options.loadPayload(scene.dataset, spec.grid.payload, 'grid', spec.grid.width * spec.grid.height).then((values) => gridImage(values, spec.grid))
          : this.options.loadPayload(scene.dataset, spec.item.payload, 'image');
        load.then((image) => {
          if (!this.scene || this.scene.datasetKey !== datasetKey || this.textures.get(key) !== entry) return;
          entry.state = 'ready'; entry.image = image;
          if (this.gl) entry.tex = makeTexture(this.gl, image);
          this.draw();
        }).catch((error) => { entry.state = 'error'; entry.error = error.message; this.draw(); });
      }
    }

    // ----- Camera -----
    bounds() {
      const scene = this.scene;
      const cloud = this.cloudInfo && this.cloudInfo.cloud;
      if (cloud) return cloud.bounds;
      const pts = [];
      for (const uav of scene.sim.uavs) {
        const pose = D.poseAt(scene.sim, uav, scene.time);
        if (pose.sample && pose.sample.shared) pts.push(pose.sample.shared.position);
      }
      if (!pts.length) return [[-5, -5, 0], [5, 5, 3]];
      const lo = [0, 1, 2].map((i) => Math.min(...pts.map((p) => p[i])) - 3);
      const hi = [0, 1, 2].map((i) => Math.max(...pts.map((p) => p[i])) + 3);
      return [lo, hi];
    }
    fit() {
      const [lo, hi] = this.bounds();
      const center = [(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (lo[2] + hi[2]) / 2];
      const radius = Math.max(2, Math.hypot(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]) / 2);
      this.camera = {target: center, yaw: -2.2, pitch: 0.75, dist: radius * 2.3, top: false};
      this.topButton.setAttribute('aria-pressed', 'false');
    }
    topView() {
      if (!this.camera) this.fit();
      const [lo, hi] = this.bounds();
      this.camera.target = [(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (lo[2] + hi[2]) / 2];
      this.camera.pitch = Math.PI / 2 - 0.001; this.camera.yaw = -Math.PI / 2; this.camera.top = true;
      this.topButton.setAttribute('aria-pressed', 'true');
      this.draw();
    }
    setFollow(on, fromUser) {
      this.follow = !!on; this.followInput.checked = this.follow;
      if (fromUser && this.options.onFollowChange) this.options.onFollowChange(this.follow);
      this.draw();
    }
    orbit(dx, dy) {
      if (!this.camera) this.fit();
      if (this.follow) this.setFollow(false, true); // Manual orbit releases follow mode.
      this.camera.yaw -= dx * 0.008;
      this.camera.pitch = Math.max(0.05, Math.min(Math.PI / 2 - 0.001, this.camera.pitch + dy * 0.008));
      this.camera.top = false; this.topButton.setAttribute('aria-pressed', 'false');
      this.draw();
    }
    pan(dx, dy) {
      if (!this.camera) this.fit();
      if (this.follow) this.setFollow(false, true);
      const {right, forward} = this.axes();
      const s = this.camera.dist * 0.0015;
      this.camera.target = add(this.camera.target, add(scale(right, -dx * s), scale(forward, dy * s)));
      this.draw();
    }
    zoom(factor) { if (!this.camera) this.fit(); this.camera.dist = Math.max(0.5, Math.min(500, this.camera.dist * factor)); this.draw(); }
    axes() {
      const c = this.camera;
      const right = [Math.cos(c.yaw + Math.PI / 2), Math.sin(c.yaw + Math.PI / 2), 0];
      const forward = [-Math.cos(c.yaw), -Math.sin(c.yaw), 0];
      return {right, forward};
    }

    bindPointer() {
      let drag = null;
      this.stage.addEventListener('pointerdown', (event) => {
        if (this.mode() !== 'geometry') return;
        drag = {x: event.clientX, y: event.clientY, moved: 0, pan: event.shiftKey || event.button === 2};
        this.stage.setPointerCapture(event.pointerId);
      });
      this.stage.addEventListener('pointermove', (event) => {
        if (!drag) return;
        const dx = event.clientX - drag.x; const dy = event.clientY - drag.y;
        drag.x = event.clientX; drag.y = event.clientY; drag.moved += Math.abs(dx) + Math.abs(dy);
        if (drag.pan) this.pan(dx, dy); else this.orbit(dx, dy);
      });
      this.stage.addEventListener('pointerup', (event) => {
        if (drag && drag.moved < 4) this.pick(event);
        drag = null;
      });
      this.stage.addEventListener('contextmenu', (event) => event.preventDefault());
      this.stage.addEventListener('wheel', (event) => {
        if (this.mode() !== 'geometry') return;
        event.preventDefault(); this.zoom(event.deltaY > 0 ? 1.12 : 1 / 1.12);
      }, {passive: false});
      this.stage.addEventListener('keydown', (event) => {
        if (this.mode() !== 'geometry') return;
        const step = 25; let used = true;
        if (event.key === 'ArrowLeft') event.shiftKey ? this.pan(step, 0) : this.orbit(-step, 0);
        else if (event.key === 'ArrowRight') event.shiftKey ? this.pan(-step, 0) : this.orbit(step, 0);
        else if (event.key === 'ArrowUp') event.shiftKey ? this.pan(0, step) : this.orbit(0, step);
        else if (event.key === 'ArrowDown') event.shiftKey ? this.pan(0, -step) : this.orbit(0, -step);
        else if (event.key === '+' || event.key === '=') this.zoom(1 / 1.15);
        else if (event.key === '-' || event.key === '_') this.zoom(1.15);
        else if (event.key === 'f' || event.key === 'F') { this.fit(); this.draw(); }
        else if (event.key === 't' || event.key === 'T') this.topView();
        else used = false;
        if (used) event.preventDefault();
      });
    }

    pick(event) {
      const rect = this.stage.getBoundingClientRect();
      const x = event.clientX - rect.left; const y = event.clientY - rect.top;
      let best = null;
      for (const marker of this.markers || []) {
        const d = Math.hypot(marker.x - x, marker.y - y);
        if (d < 18 && (!best || d < best.d)) best = {d, uav: marker.uav};
      }
      if (best && this.options.onSelect) this.options.onSelect(best.uav);
    }

    // ----- Layers popover -----
    toggleLayers() {
      const open = this.layersPanel.hidden;
      this.layersPanel.hidden = !open;
      this.layersButton.setAttribute('aria-expanded', String(open));
      if (open) { this.renderLayers(); const first = this.layersPanel.querySelector('input'); if (first) first.focus(); }
    }
    renderLayers() {
      if (!this.scene) return;
      const sim = this.scene.sim;
      const geo = sim.geometry;
      const camerasWithCalibration = sim.cameras.filter((c) => c.calibration).length;
      const rows = [
        ['cloud', 'LiDAR cloud', geo && geo.clouds.length ? 'Source available' : 'Not in this source'],
        ['paths', 'Recorded paths', geo && geo.paths.length ? 'Corrected history' : 'Not in this source'],
        ['uavs', 'UAV estimates', Object.keys(sim.poses).length ? 'Mapping poses' : 'Not in this source'],
        ['regions', 'Restrictions', geo && geo.regions.length ? 'Region geometry supplied' : 'No region geometry'],
        ['occupancy', '2D occupancy grid', geo && geo.grids.length ? 'Source available' : 'Source unavailable'],
        ['registered', 'Registered images', sim.registered.length ? 'Mapping supplied' : 'Source unavailable'],
        ['frusta', 'Camera frusta', camerasWithCalibration ? `${camerasWithCalibration} calibrated camera(s)` : 'No calibration supplied'],
      ];
      const close = el('button', {class: 'btn small', type: 'button', onclick: () => { this.toggleLayers(); this.layersButton.focus(); }}, 'Close');
      const list = rows.map(([key, label, source]) => {
        const available = !source.startsWith('Not') && !source.startsWith('Source unavailable') && !source.startsWith('No ');
        const input = el('input', {type: 'checkbox', disabled: !available, onchange: () => {
          this.layers[key] = input.checked; this.updateCloud(); this.updateTextures(); this.draw();
          if (this.options.onLayers) this.options.onLayers();
        }});
        input.checked = available && this.layers[key];
        return el('label', {}, el('span', {}, input, ' ', label), el('span', {class: 'src'}, source));
      });
      const clipToggle = el('input', {type: 'checkbox', onchange: () => { this.clip.enabled = clipToggle.checked; this.draw(); }});
      clipToggle.checked = this.clip.enabled;
      const clipValue = el('output', {}, `${this.clip.height.toFixed(1)} m`);
      const clipRange = el('input', {type: 'range', min: '0.2', max: '5', step: '0.1', value: String(this.clip.height), 'aria-label': 'Ceiling cut height in metres',
        oninput: () => { this.clip.height = Number(clipRange.value); clipValue.textContent = `${this.clip.height.toFixed(1)} m`; this.draw(); }});
      const sizeValue = el('output', {}, `${this.pointSize} px`);
      const sizeRange = el('input', {type: 'range', min: '1', max: '6', step: '1', value: String(this.pointSize), 'aria-label': 'Point size in pixels',
        oninput: () => { this.pointSize = Number(sizeRange.value); sizeValue.textContent = `${this.pointSize} px`; this.draw(); }});
      const budget = el('select', {'aria-label': 'Display point budget', onchange: () => { this.budget = Number(budget.value); this.updateCloud(); }},
        ...[50000, 150000, 300000, 1000000].map((n) => { const o = new Option(`${n.toLocaleString()} points`, String(n)); o.selected = n === this.budget; return o; }));
      this.layersPanel.replaceChildren(
        el('div', {class: 'head-row'}, el('h3', {}, 'Map layers'), close), ...list,
        el('h3', {style: 'margin-top:10px'}, 'View clipping (view only)'),
        el('label', {}, el('span', {}, clipToggle, ' Hide points above cut'), clipValue), clipRange,
        el('h3', {style: 'margin-top:10px'}, 'Point size'), el('label', {}, sizeRange, sizeValue),
        el('label', {}, el('span', {}, 'Display budget'), budget),
        el('p', {class: 'small muted'}, 'Clipping, point size and budget change this view only. The source cloud is unchanged.'));
    }

    // ----- Drawing -----
    draw() {
      if (this.pending) return;
      this.pending = requestAnimationFrame(() => { this.pending = null; this.paint(); });
    }

    paint() {
      const scene = this.scene;
      const rect = this.stage.getBoundingClientRect();
      const ratio = Math.min(2, window.devicePixelRatio || 1);
      const w = Math.max(1, Math.round(rect.width * ratio)); const h = Math.max(1, Math.round(rect.height * ratio));
      for (const canvas of [this.glCanvas, this.overlay]) if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
      const ctx = this.overlay.getContext('2d');
      ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
      ctx.clearRect(0, 0, rect.width, rect.height);
      if (this.gl) { this.gl.viewport(0, 0, w, h); this.gl.clearColor(1, 1, 1, 1); this.gl.clear(this.gl.COLOR_BUFFER_BIT | this.gl.DEPTH_BUFFER_BIT); }
      this.markers = [];
      if (!scene) return;
      const mode = this.mode();
      this.fitButton.disabled = this.topButton.disabled = mode !== 'geometry';
      this.hint.hidden = mode !== 'geometry';
      this.glCanvas.hidden = mode !== 'geometry';
      this.empty.hidden = true;
      if (mode === 'schematic') { drawSchematic(ctx, rect.width, rect.height, scene.model, scene.selected); this.footer(); return; }
      if (mode === 'none') {
        this.showEmpty('3D map not recorded', 'This source contains task, role and mission events only. No map geometry or poses were recorded.');
        this.footer(); return;
      }
      if (!this.camera) this.fit();
      if (this.follow && scene.selected) {
        const pose = D.poseAt(scene.sim, scene.selected, scene.time);
        if (pose.sample && pose.sample.shared && !pose.wrongFrame) this.camera.target = pose.sample.shared.position.slice();
      }
      const c = this.camera;
      const eye = add(c.target, [c.dist * Math.cos(c.pitch) * Math.cos(c.yaw), c.dist * Math.cos(c.pitch) * Math.sin(c.yaw), c.dist * Math.sin(c.pitch)]);
      const up = c.top ? [0, 1, 0] : [0, 0, 1];
      const mvp = multiply(perspective(0.9, rect.width / rect.height, 0.05, 2000), lookAt(eye, c.target, up));
      this.mvp = mvp; this.size = [rect.width, rect.height];
      const lines = this.sceneLines();
      if (this.gl) this.paintGL(mvp, lines); else this.paint2D(ctx, lines);
      this.paintOverlay(ctx);
      const info = this.cloudInfo;
      if (!info || !D.cloudAt(scene.sim, scene.time)) {
        if (this.layers.cloud) this.showEmpty('Waiting for LiDAR map', `No map samples received by ${scene.time.toFixed(1)} s in this source.`);
      } else if (info.state === 'error') this.showEmpty('Map payload unavailable', info.error);
      this.footer();
    }

    showEmpty(title, detail) { this.empty.hidden = false; this.empty.replaceChildren(el('strong', {}, title), el('span', {}, detail)); }

    project(p) {
      const m = this.mvp; const [w, h] = this.size;
      const x = m[0] * p[0] + m[4] * p[1] + m[8] * p[2] + m[12];
      const y = m[1] * p[0] + m[5] * p[1] + m[9] * p[2] + m[13];
      const z = m[2] * p[0] + m[6] * p[1] + m[10] * p[2] + m[14];
      const q = m[3] * p[0] + m[7] * p[1] + m[11] * p[2] + m[15];
      if (q <= 0.01) return null;
      return [(x / q * 0.5 + 0.5) * w, (1 - (y / q * 0.5 + 0.5)) * h, z / q];
    }

    sceneLines() {
      const scene = this.scene; const sim = scene.sim; const out = [];
      const [lo, hi] = this.bounds();
      const floor = [];
      const z0 = lo[2];
      for (let x = Math.floor(lo[0]); x <= Math.ceil(hi[0]); x++) floor.push([x, Math.floor(lo[1]), z0], [x, Math.ceil(hi[1]), z0]);
      for (let y = Math.floor(lo[1]); y <= Math.ceil(hi[1]); y++) floor.push([Math.floor(lo[0]), y, z0], [Math.ceil(hi[0]), y, z0]);
      out.push({segments: floor, color: [0.9, 0.9, 0.9, 1]});
      if (this.layers.paths) {
        for (const path of D.pathsAt(sim, scene.time)) {
          if (path.frame !== sim.mapFrame) continue;
          const segs = [];
          for (let i = 1; i < path.points.length; i++) segs.push(path.points[i - 1].slice(1), path.points[i].slice(1));
          out.push({segments: segs, color: path.uav === scene.selected ? [1, 0.376, 0.302, 1] : [0.25, 0.25, 0.25, 1]});
        }
      }
      if (this.layers.regions && sim.geometry) {
        const active = new Set([...scene.model.risks.values()].filter((r) => r.status === 'active').map((r) => r.region));
        for (const region of sim.geometry.regions) {
          if (!active.has(region.id) || region.frame !== sim.mapFrame) continue;
          out.push({segments: boxSegments(region.min, region.max), color: [0.85, 0.57, 0, 1], label: `Restriction · ${region.id}`, at: region.max});
        }
      }
      if (this.layers.frusta) {
        for (const frustum of frustaAt(sim, scene.time)) out.push({segments: frustum.segments, color: [1, 0.376, 0.302, 1]});
      }
      return out;
    }

    paintGL(mvp, lines) {
      const gl = this.gl; const info = this.cloudInfo;
      gl.enable(gl.DEPTH_TEST);
      if (info && info.state === 'ready' && this.cloudBuffer && this.layers.cloud) {
        const prog = this.programs.points; gl.useProgram(prog);
        gl.bindBuffer(gl.ARRAY_BUFFER, this.cloudBuffer);
        const loc = gl.getAttribLocation(prog, 'p'); gl.enableVertexAttribArray(loc); gl.vertexAttribPointer(loc, 3, gl.FLOAT, false, 0, 0);
        gl.uniformMatrix4fv(gl.getUniformLocation(prog, 'm'), false, mvp);
        gl.uniform1f(gl.getUniformLocation(prog, 'size'), this.pointSize * Math.min(2, window.devicePixelRatio || 1));
        gl.uniform2f(gl.getUniformLocation(prog, 'zr'), info.cloud.bounds[0][2], info.cloud.bounds[1][2]);
        gl.uniform1f(gl.getUniformLocation(prog, 'clip'), this.clip.height);
        gl.uniform1f(gl.getUniformLocation(prog, 'useClip'), this.clip.enabled ? 1 : 0);
        gl.drawArrays(gl.POINTS, 0, info.shown);
      }
      for (const texture of this.textures.values()) if (texture.tex) this.paintQuad(mvp, texture);
      const prog = this.programs.lines; gl.useProgram(prog);
      gl.uniformMatrix4fv(gl.getUniformLocation(prog, 'm'), false, mvp);
      const loc = gl.getAttribLocation(prog, 'p');
      for (const line of lines) {
        if (!line.segments.length) continue;
        gl.bindBuffer(gl.ARRAY_BUFFER, this.lineBuffer);
        gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(line.segments.flat()), gl.DYNAMIC_DRAW);
        gl.enableVertexAttribArray(loc); gl.vertexAttribPointer(loc, 3, gl.FLOAT, false, 0, 0);
        gl.uniform4fv(gl.getUniformLocation(prog, 'c'), line.color);
        gl.drawArrays(gl.LINES, 0, line.segments.length);
      }
    }

    paintQuad(mvp, texture) {
      const gl = this.gl; const corners = quadCorners(texture); if (!corners) return;
      const [a, b, c, d] = corners;
      const data = new Float32Array([...a, 0, 0, ...b, 1, 0, ...c, 1, 1, ...a, 0, 0, ...c, 1, 1, ...d, 0, 1]);
      const prog = this.programs.quads; gl.useProgram(prog);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.quadBuffer); gl.bufferData(gl.ARRAY_BUFFER, data, gl.DYNAMIC_DRAW);
      const p = gl.getAttribLocation(prog, 'p'); const uv = gl.getAttribLocation(prog, 'uv');
      gl.enableVertexAttribArray(p); gl.vertexAttribPointer(p, 3, gl.FLOAT, false, 20, 0);
      gl.enableVertexAttribArray(uv); gl.vertexAttribPointer(uv, 2, gl.FLOAT, false, 20, 12);
      gl.uniformMatrix4fv(gl.getUniformLocation(prog, 'm'), false, mvp);
      gl.uniform1f(gl.getUniformLocation(prog, 'alpha'), texture.kind === 'grid' ? 0.85 : 1);
      gl.activeTexture(gl.TEXTURE0); gl.bindTexture(gl.TEXTURE_2D, texture.tex);
      gl.uniform1i(gl.getUniformLocation(prog, 'tex'), 0);
      gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.drawArrays(gl.TRIANGLES, 0, 6);
      gl.disable(gl.BLEND);
      gl.disableVertexAttribArray(uv);
    }

    paint2D(ctx, lines) {
      const info = this.cloudInfo;
      if (info && info.state === 'ready' && this.layers.cloud) {
        const pts = info.sampled; const [lo, hi] = info.cloud.bounds; const range = Math.max(0.01, hi[2] - lo[2]);
        for (let i = 0; i < pts.length; i += 3) {
          if (this.clip.enabled && pts[i + 2] > this.clip.height) continue;
          const s = this.project([pts[i], pts[i + 1], pts[i + 2]]); if (!s) continue;
          const g = Math.round(255 * (0.55 - 0.45 * Math.min(1, Math.max(0, (pts[i + 2] - lo[2]) / range))));
          ctx.fillStyle = `rgb(${g},${g},${g})`; ctx.fillRect(s[0], s[1], this.pointSize, this.pointSize);
        }
      }
      for (const line of lines) {
        ctx.strokeStyle = `rgba(${line.color.slice(0, 3).map((v) => Math.round(v * 255)).join(',')},1)`; ctx.lineWidth = 1.5;
        ctx.beginPath();
        for (let i = 0; i < line.segments.length; i += 2) {
          const a = this.project(line.segments[i]); const b = this.project(line.segments[i + 1]);
          if (a && b) { ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); }
        }
        ctx.stroke();
      }
    }

    paintOverlay(ctx) {
      const scene = this.scene; const sim = scene.sim;
      for (const line of this.sceneLines()) {
        if (!line.label) continue;
        const s = this.project(line.at); if (!s) continue;
        label(ctx, s[0], s[1] - 6, line.label, '#fff4d6', '#4a3200', '#f0c14b');
      }
      if (this.layers.uavs) {
        sim.uavs.forEach((uav, index) => {
          const pose = D.poseAt(sim, uav, scene.time);
          if (!pose.sample || !pose.sample.shared || pose.wrongFrame) return; // No shared-frame pose: fleet row only.
          const p = pose.sample.shared.position; const s = this.project(p); const base = this.project([p[0], p[1], p[2] - 0.8]);
          if (!s) return;
          const selected = uav === scene.selected;
          ctx.strokeStyle = '#222'; ctx.lineWidth = 2;
          if (base) { ctx.beginPath(); ctx.moveTo(s[0], s[1]); ctx.lineTo(base[0], base[1]); ctx.stroke(); }
          ctx.beginPath(); ctx.arc(s[0], s[1], 7, 0, Math.PI * 2);
          ctx.fillStyle = pose.stale ? '#fff' : (selected ? '#ff604d' : '#222'); ctx.fill(); ctx.stroke();
          const tag = `${shortName(uav, index)}${pose.stale ? ' · stale' : ''}`;
          label(ctx, s[0], s[1] - 14, tag, selected ? '#c22d1a' : '#222', '#fff', selected ? '#c22d1a' : '#222');
          this.markers.push({uav, x: s[0], y: s[1]});
        });
      }
      // Axes gizmo and scale bar.
      const [w, h] = this.size; const origin = [w - 60, h - 40];
      const c = this.camera; const axes = [[1, 0, 0, '#d43c2a', 'X'], [0, 1, 0, '#1d8a3e', 'Y'], [0, 0, 1, '#1a5fd0', 'Z']];
      for (const [x, y, z, color, name] of axes) {
        const target = add(c.target, [x, y, z]); const a = this.project(c.target); const b = this.project(target);
        if (!a || !b) continue;
        const len = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1; const k = 26 / len;
        ctx.strokeStyle = color; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(...origin);
        ctx.lineTo(origin[0] + (b[0] - a[0]) * k, origin[1] + (b[1] - a[1]) * k); ctx.stroke();
        ctx.fillStyle = color; ctx.font = 'bold 12px sans-serif'; ctx.fillText(name, origin[0] + (b[0] - a[0]) * k * 1.25, origin[1] + (b[1] - a[1]) * k * 1.25);
      }
      const a = this.project(c.target); const b = this.project(add(c.target, [2, 0, 0]));
      if (a && b) {
        const px = Math.hypot(b[0] - a[0], b[1] - a[1]);
        if (px > 10 && px < w / 2) {
          ctx.strokeStyle = '#111'; ctx.lineWidth = 1.5; ctx.beginPath();
          ctx.moveTo(w - 150 - px, h - 22); ctx.lineTo(w - 150, h - 22); ctx.stroke();
          ctx.fillStyle = '#111'; ctx.font = '12px sans-serif'; ctx.fillText('2 m', w - 150 - px / 2 - 10, h - 28);
        }
      }
    }

    footer() {
      const scene = this.scene; const sim = scene.sim; const items = [];
      const mode = this.mode();
      if (mode === 'schematic') items.push('Legacy schematic · room graph from recorded graph events (not to scale, not measured geometry)');
      if (mode === 'geometry') {
        const cloud = D.cloudAt(sim, scene.time); const info = this.cloudInfo;
        if (cloud) {
          items.push(`XYZ cloud · frame ${cloud.frame} · header stamp ${cloud.stamp.seconds.toFixed(1)} s · revision ${cloud.revision === null ? 'not supplied' : cloud.revision}`);
          if (info && info.state === 'ready') items.push(`Showing ${info.shown.toLocaleString()} of ${info.total.toLocaleString()} points (display budget)`);
          if (info && info.state === 'loading') items.push('Loading cloud payload…');
        }
        items.push('Points show observed surfaces. Empty space is unobserved or unknown, not free.');
        const grid = this.layers.occupancy ? D.gridAt(sim, scene.time) : null;
        if (grid) items.push(`Occupancy grid · ${grid.resolution} m cells · stamp ${grid.stamp.seconds.toFixed(1)} s · dark occupied, light free, clear unknown`);
        const reg = this.layers.registered ? registeredAt(sim, scene.time) : [];
        for (const item of reg) items.push(item.complete ? `Registered image ${item.id} · ${item.producer}` : `Registered image ${item.id} hidden: ${item.missing}`);
        items.push(`Renderer: ${this.renderer}`);
      }
      this.status.textContent = mode === 'geometry' ? `${sim.label}` : (mode === 'schematic' ? 'Schematic' : 'No geometry');
      this.foot.replaceChildren(...items.map((item) => el('span', {}, item)));
    }
  }

  function shortName(uav, index) {
    const match = /(\d+)$/.exec(uav);
    return match ? `U${match[1]}` : `U${index + 1}`;
  }

  function label(ctx, x, y, textValue, bg, fg, border) {
    ctx.font = 'bold 12px sans-serif';
    const w = ctx.measureText(textValue).width + 12;
    ctx.fillStyle = bg; ctx.strokeStyle = border; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.rect(x - w / 2, y - 18, w, 18); ctx.fill(); ctx.stroke();
    ctx.fillStyle = fg; ctx.textAlign = 'center'; ctx.fillText(textValue, x, y - 5); ctx.textAlign = 'start';
  }

  function sample(points, budget) {
    const count = points.length / 3;
    if (count <= budget) return points;
    const stride = Math.ceil(count / budget); const out = new Float32Array(Math.floor(count / stride) * 3);
    for (let i = 0, j = 0; j < out.length; i += stride * 3, j += 3) { out[j] = points[i]; out[j + 1] = points[i + 1]; out[j + 2] = points[i + 2]; }
    return out;
  }

  function boxSegments(lo, hi) {
    const c = [];
    for (const x of [lo[0], hi[0]]) for (const y of [lo[1], hi[1]]) for (const z of [lo[2], hi[2]]) c.push([x, y, z]);
    const edges = [[0, 1], [2, 3], [4, 5], [6, 7], [0, 2], [1, 3], [4, 6], [5, 7], [0, 4], [1, 5], [2, 6], [3, 7]];
    return edges.flatMap(([a, b]) => [c[a], c[b]]);
  }

  // A frustum needs a calibrated camera, a frame and a shared-frame pose acquired within 0.1 s of that frame.
  function frustaAt(sim, time) {
    const out = [];
    for (const camera of sim.cameras) {
      if (!camera.calibration) continue;
      const state = D.frameAt(camera, sim, time);
      if (!state.frame) continue;
      const samples = sim.poses[camera.uav] || [];
      const frameTime = state.frame.acquired.seconds;
      const pose = samples.find((s) => s.shared && s.shared.frame === sim.mapFrame && Math.abs(s.acquired.seconds - frameTime) <= 0.1);
      if (!pose) continue;
      const cal = camera.calibration;
      const q = qmul(pose.shared.quaternion, cal.quaternion);
      const origin = add(pose.shared.position, rotate(pose.shared.quaternion, cal.translation));
      const depth = 1.5; const hw = depth * cal.width / 2 / cal.fx; const hh = depth * cal.height / 2 / cal.fy;
      // Camera optical frame: +z forward, +x right, +y down.
      const corners = [[-hw, -hh, depth], [hw, -hh, depth], [hw, hh, depth], [-hw, hh, depth]].map((v) => add(origin, rotate(q, v)));
      const segments = [];
      for (let i = 0; i < 4; i++) segments.push(origin, corners[i], corners[i], corners[(i + 1) % 4]);
      out.push({uav: camera.uav, camera: camera.id, segments, frameTime});
    }
    return out;
  }

  // Registered images are shown only with every required field present and matching times.
  function registeredAt(sim, time) {
    return sim.registered.filter((item) => item && typeof item === 'object' && item.frame_acquired_at && item.frame_acquired_at.seconds <= time)
      .map((item) => {
        const missing = [];
        if (!Array.isArray(item.corners_map) || item.corners_map.length !== 4) missing.push('surface corners');
        if (!item.calibration_ref) missing.push('calibration');
        if (!item.pose_acquired_at) missing.push('pose at acquisition');
        else if (Math.abs(item.pose_acquired_at.seconds - item.frame_acquired_at.seconds) > 0.1) missing.push('pose time matching the frame');
        if (!item.payload || !D.PAYLOAD_NAME.test(item.payload)) missing.push('image payload');
        return {id: D.text(item.id, 80), producer: D.text(item.producer, 80), payload: item.payload, corners: item.corners_map,
          complete: !missing.length, missing: missing.join(', ')};
      });
  }

  function quadCorners(texture) {
    if (texture.kind === 'registered') return texture.item.corners;
    const g = texture.grid; const [x, y, z] = g.origin; const w = g.width * g.resolution; const h = g.height * g.resolution;
    return [[x, y, z + 0.02], [x + w, y, z + 0.02], [x + w, y + h, z + 0.02], [x, y + h, z + 0.02]];
  }

  function gridImage(values, grid) {
    const canvas = document.createElement('canvas'); canvas.width = grid.width; canvas.height = grid.height;
    const ctx = canvas.getContext('2d'); const image = ctx.createImageData(grid.width, grid.height);
    for (let row = 0; row < grid.height; row++) for (let col = 0; col < grid.width; col++) {
      const v = values[row * grid.width + col]; const i = ((grid.height - 1 - row) * grid.width + col) * 4;
      // OccupancyGrid: -1 unknown (transparent), 0 free, 100 occupied.
      if (v < 0) { image.data[i + 3] = 0; continue; }
      const g = v >= 65 ? 70 : (v <= 25 ? 236 : 170);
      image.data[i] = image.data[i + 1] = image.data[i + 2] = g; image.data[i + 3] = 255;
    }
    ctx.putImageData(image, 0, 0);
    return canvas;
  }

  function makeTexture(gl, image) {
    const tex = gl.createTexture(); gl.bindTexture(gl.TEXTURE_2D, tex);
    gl.pixelStorei(gl.UNPACK_FLIP_Y_WEBGL, true);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, image);
    gl.pixelStorei(gl.UNPACK_FLIP_Y_WEBGL, false);
    for (const [k, v] of [[gl.TEXTURE_MIN_FILTER, gl.NEAREST], [gl.TEXTURE_MAG_FILTER, gl.NEAREST], [gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE], [gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE]]) gl.texParameteri(gl.TEXTURE_2D, k, v);
    return tex;
  }

  // ---------- Legacy schematic (room graph from mission_started) ----------
  function drawSchematic(ctx, width, height, model, selected) {
    const start = model.sim.legacyStart; const coords = start.points;
    const values = Object.values(coords).filter((p) => Array.isArray(p) && p.length >= 2);
    const maxX = Math.max(1, ...values.map((p) => p[0])); const maxY = Math.max(1, ...values.map((p) => p[1]));
    const point = ([x, y]) => [70 + x * (width - 140) / maxX, 50 + y * (height - 100) / maxY];
    const positions = {};
    for (const [room, xy] of Object.entries(coords)) if (Array.isArray(xy)) positions[room] = point(xy);
    const restricted = new Set([...model.risks.values()].filter((r) => r.status === 'active' && Array.isArray(r.edge)).map((r) => r.edge.slice().sort().join('|')));
    for (const [room, neighbours] of Object.entries(start.rooms)) {
      if (!positions[room] || !Array.isArray(neighbours)) continue;
      for (const other of neighbours.filter((n) => n > room && positions[n])) {
        const blocked = restricted.has([room, other].sort().join('|'));
        ctx.strokeStyle = blocked ? '#d99100' : '#bbb'; ctx.lineWidth = blocked ? 5 : 2; ctx.setLineDash(blocked ? [6, 4] : []);
        ctx.beginPath(); ctx.moveTo(...positions[room]); ctx.lineTo(...positions[other]); ctx.stroke(); ctx.setLineDash([]);
      }
    }
    for (const [room, [x, y]] of Object.entries(positions)) {
      const inspected = model.legacy.inspected.has(room); const surveyed = model.legacy.surveyed.has(room);
      ctx.fillStyle = inspected ? '#e6e6e6' : '#fff'; ctx.strokeStyle = '#222'; ctx.lineWidth = surveyed ? 2.5 : 1;
      ctx.fillRect(x - 52, y - 20, 104, 40); ctx.strokeRect(x - 52, y - 20, 104, 40);
      ctx.fillStyle = '#111'; ctx.font = '14px sans-serif'; ctx.textAlign = 'center';
      ctx.fillText(room, x, y + 1);
      ctx.font = '10px sans-serif'; ctx.fillStyle = '#555';
      ctx.fillText(inspected ? 'inspected' : surveyed ? 'surveyed' : '', x, y + 14);
      ctx.textAlign = 'start';
    }
    [...model.fleet.values()].forEach((uav, index) => {
      if (!positions[uav.room] || uav.phase === 'recovered' || uav.phase === 'confirmed downed') return;
      const [x, y] = positions[uav.room];
      label(ctx, x + (index - 1) * 30, y - 24, shortName(uav.id, index), uav.id === selected ? '#c22d1a' : '#222', '#fff', '#222');
    });
    ctx.fillStyle = '#555'; ctx.font = '12px sans-serif';
    ctx.fillText('Legacy schematic: rooms are graph nodes from the trace, not measured positions.', 12, height - 10);
  }

  // ---------- Card preview (top-down, small budget) ----------
  function drawPreview(canvas, scene, points) {
    const ctx = canvas.getContext('2d'); const w = canvas.width; const h = canvas.height;
    ctx.fillStyle = '#fff'; ctx.fillRect(0, 0, w, h);
    const sim = scene.sim;
    if (sim.dialect === 'legacy') { drawSchematic(ctx, w, h, scene.model, scene.selected); return; }
    if (!sim.geometry) {
      ctx.fillStyle = '#555'; ctx.font = '14px sans-serif'; ctx.textAlign = 'center';
      ctx.fillText('3D map not recorded in this source', w / 2, h / 2 - 6);
      ctx.font = '12px sans-serif'; ctx.fillText('Events only · see fleet and events', w / 2, h / 2 + 14); ctx.textAlign = 'start';
      return;
    }
    const cloud = D.cloudAt(sim, scene.time);
    if (!cloud) { ctx.fillStyle = '#555'; ctx.font = '14px sans-serif'; ctx.fillText('Waiting for LiDAR map', 16, h / 2); return; }
    const [lo, hi] = cloud.bounds; const s = Math.min((w - 20) / (hi[0] - lo[0] || 1), (h - 20) / (hi[1] - lo[1] || 1));
    const px = (x) => 10 + (x - lo[0]) * s; const py = (y) => h - 10 - (y - lo[1]) * s;
    if (points) {
      const stride = Math.max(1, Math.floor(points.length / 3 / 8000)) * 3;
      ctx.fillStyle = 'rgba(40,40,40,.55)';
      for (let i = 0; i < points.length; i += stride) ctx.fillRect(px(points[i]), py(points[i + 1]), 1.2, 1.2);
    }
    sim.uavs.forEach((uav, index) => {
      const pose = D.poseAt(sim, uav, scene.time);
      if (!pose.sample || !pose.sample.shared || pose.wrongFrame) return;
      const [x, y] = pose.sample.shared.position;
      ctx.beginPath(); ctx.arc(px(x), py(y), 5, 0, Math.PI * 2); ctx.fillStyle = pose.stale ? '#fff' : '#222'; ctx.fill();
      ctx.strokeStyle = '#222'; ctx.stroke();
      ctx.fillStyle = '#111'; ctx.font = 'bold 11px sans-serif'; ctx.fillText(shortName(uav, index), px(x) + 7, py(y) - 6);
    });
    ctx.fillStyle = '#555'; ctx.font = '11px sans-serif'; ctx.fillText(`Top-down preview · cloud stamp ${cloud.stamp.seconds.toFixed(1)} s`, 10, 14);
  }

  root.MCMap = {MapView, drawPreview, drawSchematic, frustaAt, registeredAt, cached, shortName};
})(window);
