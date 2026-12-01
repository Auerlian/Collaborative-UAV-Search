/* Open, import and export saved recordings. */
(function (root) {
  'use strict';
  const App = root.MCApp;
  const D = root.MCData;
  const {h} = root.MCView;
  const POLL_MS = 1000;
  const HEARTBEAT_MS = 2500;
  const RUN_ID = /^[0-9a-f]{32}$/;
  const RECORDING = /^[a-z0-9][a-z0-9-]{0,63}$/;
  const Lab = {
    token: null, epoch: null,  wanted: 0, timer: null, lastOk: null,
    runs: [], recordings: [], served: location.protocol === 'http:' || location.protocol === 'https:',

    init() {
      App.lab = this;
      this.build();
      if (!this.served) {
        App.setConnection({state: 'direct-file', text: 'Replay only · no server', tone: 'neutral'});
        App.banner('direct', {tone: 'info', title: 'Opened as a file: replay only',
          text: ' Import a saved trace, experiment or recording below. To open runs stored on this computer, start python3 mission_server.py --open from the repository root, or double-click Launch Mission Control.command.'});
        this.message('Replay only. Import a file to view it.');
        App.render();
        return;
      }
      App.render();
      this.connect(true);
    },

    message(textValue) { if (this.messageEl) this.messageEl.textContent = textValue; },

    async api(path, data) {
      const options = data === undefined ? {cache: 'no-store'} : {method: 'POST', cache: 'no-store',
        headers: {'Content-Type': 'application/json', 'X-Lab-Token': this.token || ''}, body: JSON.stringify(data)};
      const response = await fetch(path, options);
      let payload = null;
      try { payload = await response.json(); } catch (error) { payload = null; }
      if (!response.ok) {
        const error = new Error((payload && payload.error) || `HTTP ${response.status}`);
        error.status = response.status; throw error;
      }
      return payload;
    },

    async connect(first) {
      try {
        const {token, epoch} = await this.api('/api/meta');
        this.token = token;
        App.setConnection({state: 'connected', text: 'Server connected', tone: 'live'});
        App.banner('interrupted', null);
        if (first || this.epoch !== epoch) {
          this.serverOpen.hidden = false;
          await this.refreshLists();
          if (first) await this.openFromAddress();
        }
        this.epoch = epoch;
      } catch (error) {
        App.setConnection({state: 'interrupted', text: 'Server interrupted · reconnecting', tone: 'warn'});
        App.banner('interrupted', {tone: 'warn', title: 'Server connection interrupted', text: error.message});
      }
      this.controls();
      this.timer = setTimeout(() => this.connect(first && !this.epoch), HEARTBEAT_MS);
    },

    // ---------- Opening data ----------
    async refreshLists() {
      try {
        const [runs, recordings] = await Promise.all([this.api('/api/runs'), this.api('/api/recordings')]);
        this.runs = runs; this.recordings = recordings; this.fillLists();
      } catch (error) { this.message(`Could not list saved data: ${error.message}`); }
    },

    async openSaved(id) {
      if (!RUN_ID.test(id)) return;
      const ticket = ++this.wanted;
      this.message('Opening saved run…');
      try {
        const run = await this.api(`/api/runs/${id}`);
        if (ticket !== this.wanted) return; // A newer selection replaced this request.
        if (run.id !== id) throw new Error('The server answered for a different run');
        App.loadDataset(D.strategyDataset(run, 'saved run'), {keepRoute: this.fromAddress});
        this.message(`Opened ${run.status} run ${D.text(run.run_id, 20)}.`);
      } catch (error) {
        if (ticket === this.wanted) { this.message(`Could not open run: ${error.message}`); App.importError(error, `saved run ${id}`); }
      }
      this.controls();
    },

    async openRecording(name) {
      if (!RECORDING.test(name)) return;
      const ticket = ++this.wanted;
      try {
        const response = await fetch(`/recordings/${encodeURIComponent(name)}/recording.json`, {cache: 'no-store'});
        if (!response.ok) throw new D.ImportError('Recording unavailable', `HTTP ${response.status}`);
        const raw = await response.text();
        if (ticket !== this.wanted) return;
        const dataset = D.parseImport(`${name}/recording.json`, raw, 'recorded', {kind: 'server', name});
        App.loadDataset(dataset, {keepRoute: this.fromAddress});
        this.message(`Opened recording ${name}.`);
      } catch (error) { if (ticket === this.wanted) App.importError(error, `${name}/recording.json`); }
    },

    async openStatic(path, label) {
      const ticket = ++this.wanted;
      try {
        const response = await fetch(path, {cache: 'no-store'});
        if (!response.ok) throw new D.ImportError('File unavailable', `HTTP ${response.status}`);
        const raw = await response.text();
        if (ticket !== this.wanted) return;
        App.loadDataset(D.parseImport(path, raw, 'saved run'));
        this.message(`Opened ${label}.`);
      } catch (error) { if (ticket === this.wanted) App.importError(error, path); }
    },

    async importFiles(fileList) {
      const files = [...fileList];
      if (!files.length) return;
      const ticket = ++this.wanted;
      const payloads = new Map(files.filter((f) => D.PAYLOAD_NAME.test(f.name) && f.name !== 'recording.json').map((f) => [f.name, f]));
      const main = files.find((f) => f.name === 'recording.json') || files.find((f) => /\.(json|jsonl)$/i.test(f.name));
      if (!main) { App.importError(new D.ImportError('Unsupported recording format', 'select a .jsonl trace, a .json experiment/race, or recording.json'), files[0].name); return; }
      try {
        if (main.size > 50 * 1024 * 1024) throw new D.ImportError('Recording too large', 'files above 50 MB are refused');
        const raw = await main.text();
        if (ticket !== this.wanted) return;
        const dataset = D.parseImport(main.name, raw, 'imported file', {kind: 'files', files: payloads});
        App.loadDataset(dataset);
        this.message(`Opened ${main.name}${payloads.size ? ` with ${payloads.size} payload file(s)` : ''}.`);
      } catch (error) { if (ticket === this.wanted) App.importError(error, main.name); }
    },

    async openFromAddress() {
      const params = new URLSearchParams(location.search);
      const run = params.get('run'); const recording = params.get('recording'); const trace = params.get('trace');
      this.fromAddress = !!location.hash && location.hash !== '#/all';
      if (run) await this.openSaved(run);
      else if (recording) await this.openRecording(recording);
      else if (trace) this.followTrace(trace);
      this.fromAddress = false;
    },

    // A same-origin JSONL trace that is still being written. The live clock follows its latest event.
    followTrace(source) {
      let url;
      try { url = new URL(source, location.href); } catch (error) { App.importError(new D.ImportError('Invalid trace address', 'not a URL'), source); return; }
      if (url.origin !== location.origin) { App.importError(new D.ImportError('Refused trace address', 'live traces must be served by this Mission Control server'), source); return; }
      const ticket = ++this.wanted;
      const tick = async () => {
        if (ticket !== this.wanted) return;
        try {
          const response = await fetch(url, {cache: 'no-store'});
          if (!response.ok) throw new Error(`HTTP ${response.status}`);
          const events = D.readTrace(await response.text(), true);
          if (ticket !== this.wanted) return;
          const dataset = D.legacyTraceDataset(events, url.pathname, 'live trace');
          const current = App.state.dataset;
          if (current && current.key === dataset.key) {
            App.state.dataset = dataset;
            const group = dataset.simulations[0].clock.group;
            if (App.state.liveFollow) App.state.times[group] = dataset.simulations[0].end;
            App.render();
          } else { App.loadDataset(dataset); }
          App.banner('trace', null);
        } catch (error) {
          App.banner('trace', {tone: 'warn', title: 'Live trace not updating', text: ` ${error.message}. The last received events are kept.`});
        }
        setTimeout(tick, POLL_MS);
      };
      tick();
    },

    exportCurrent() {
      const ds = App.state.dataset;
      if (!ds || !ds.record) return;
      const record = Object.assign({}, ds.record); delete record.served_epoch; delete record.ranking; delete record.stop_requested;
      const url = URL.createObjectURL(new Blob([JSON.stringify(record, null, 2)], {type: 'application/json'}));
      const link = document.createElement('a'); link.href = url;
      link.download = ds.kind === 'recording' ? 'recording.json' : `mission-${D.text(record.run_id || record.id || 'export', 40).replace(/[^a-z0-9-]/gi, '')}.json`;
      document.body.append(link); link.click(); link.remove();
      setTimeout(() => URL.revokeObjectURL(url), 1000);
    },

    fillLists() {
      const saved = this.savedSelect; const before = saved.value;
      saved.replaceChildren(new Option('Select a saved run', ''), ...this.runs.map((r) => new Option(
        `${new Date(r.saved).toLocaleString()} · ${D.text(r.status, 20)} · seed ${r.seed} · ${r.generations} gen · ${D.text(r.selected_from || 'no decision', 30)}`, r.id)));
      saved.value = this.runs.some((r) => r.id === before) ? before : '';
      const rec = this.recordingSelect; const prior = rec.value;
      rec.replaceChildren(new Option(this.recordings.length ? 'Select a recording' : 'No recordings found', ''), ...this.recordings.map((r) => new Option(`${D.text(r.title, 80)} · ${D.text(r.source_kind, 20)} · ${r.simulations} simulation(s)`, r.name)));
      rec.value = this.recordings.some((r) => r.name === prior) ? prior : '';
      this.controls();
    },

    controls() {
      if (!this.savedSelect) return;
      const connected = App.state.connection.state === 'connected' && !!this.token;
      this.openSavedButton.disabled = !connected || !this.savedSelect.value;
      this.openRecordingButton.disabled = !connected || !this.recordingSelect.value;
      const ds = App.state.dataset;
      this.exportButton.disabled = !ds || !ds.record;
    },

    build() {
      this.savedSelect = h('select', {id: 'saved-runs', onchange: () => this.controls()});
      this.openSavedButton = h('button', {class: 'btn', type: 'button', onclick: () => this.openSaved(this.savedSelect.value)}, 'Open');
      this.recordingSelect = h('select', {id: 'recordings', onchange: () => this.controls()});
      this.openRecordingButton = h('button', {class: 'btn', type: 'button', onclick: () => this.openRecording(this.recordingSelect.value)}, 'Open');
      this.exportButton = h('button', {class: 'btn', type: 'button', onclick: () => this.exportCurrent()}, 'Export current data');
      const file = h('input', {id: 'import-file', type: 'file', multiple: true, accept: '.json,.jsonl,.xyz32,.png,.jpg,application/json,application/x-ndjson',
        onchange: () => { this.importFiles(file.files); file.value = ''; }});
      this.messageEl = h('p', {role: 'status', class: 'small'});
      const serverOpen = h('div', {class: 'form-grid', hidden: true},
        h('div', {class: 'field'}, h('label', {for: 'saved-runs'}, 'Saved experiments'), h('div', {class: 'chips'}, this.savedSelect, this.openSavedButton)),
        h('div', {class: 'field'}, h('label', {for: 'recordings'}, 'Recordings'), h('div', {class: 'chips'}, this.recordingSelect, this.openRecordingButton)),
        h('div', {class: 'field'}, h('span', {}, 'Legacy lab files'), h('div', {class: 'chips'},
          h('button', {class: 'btn small', type: 'button', onclick: () => this.openStatic('/viewer_fixtures/recovery-demo.jsonl', 'legacy recovery trace')}, 'Recovery trace (JSONL)'),
          h('button', {class: 'btn small', type: 'button', onclick: () => this.openStatic('/viewer_fixtures/clearance-race-demo.json', 'legacy race')}, 'Clearance race (JSON)'))));
      this.serverOpen = serverOpen;
      this.panelEl = h('section', {class: 'stack', style: 'margin-top:18px', 'aria-labelledby': 'data-h'},
        h('div', {class: 'panel'}, h('h2', {id: 'data-h'}, 'Saved runs and recordings'),
          serverOpen,
          h('div', {class: 'field', style: 'margin-top:10px'}, h('label', {for: 'import-file'}, 'Import a file (JSONL trace, experiment or race JSON, or recording.json with its payload files)'), file),
          h('div', {class: 'chips', style: 'margin-top:10px'}, this.exportButton), this.messageEl));
    },

    panel() {
      this.controls();
      return this.panelEl || null;
    },
  };

  document.addEventListener('DOMContentLoaded', () => Lab.init());
  root.MCLab = Lab;
})(window);
