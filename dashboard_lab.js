/* Mission Control server connection, experiment controls and data loading.
 *
 * Requests carry the server token. Every asynchronous answer is checked against
 * the request that is still wanted, so a late response for an earlier selection
 * cannot replace the current view. Stopping an experiment cancels the Python job;
 * it is not a UAV mission abort.
 */
(function (root) {
  'use strict';
  const App = root.MCApp;
  const D = root.MCData;
  const {h} = root.MCView;
  const POLL_MS = 1000;
  const HEARTBEAT_MS = 2500;
  const RUN_ID = /^[0-9a-f]{32}$/;
  const RECORDING = /^[a-z0-9][a-z0-9-]{0,63}$/;
  const GENE_LABELS = {inspection_backlog: 'Inspection backlog before switching to Finder', nearest_task_first: 'Prefer nearest task',
    fixed_finder: 'Fixed Finder (uav-2)', reserve_explorer: 'Keep one Explorer while frontiers remain', switch_penalty_s: 'Role-switch ranking penalty (s)'};

  const Lab = {
    token: null, epoch: null, meta: null, active: null, job: null, viewing: null, wanted: 0, timer: null, lastOk: null,
    runs: [], recordings: [], served: location.protocol === 'http:' || location.protocol === 'https:',

    init() {
      App.lab = this;
      this.build();
      if (!this.served) {
        App.setConnection({state: 'direct-file', text: 'Replay only · no server', tone: 'neutral'});
        App.banner('direct', {tone: 'info', title: 'Opened as a file: replay only',
          text: ' Import a saved trace, experiment or recording below. To run experiments and open saved runs, start python3 mission_server.py --open from the repository root, or double-click Launch Mission Control.command.'});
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

    // ---------- Connection ----------
    async connect(first) {
      try {
        const meta = await this.api('/api/meta');
        const restarted = this.epoch && meta.epoch !== this.epoch;
        this.meta = meta; this.token = meta.token; this.lastOk = new Date();
        App.setConnection({state: 'connected', text: 'Server connected', tone: 'live'});
        App.banner('interrupted', null);
        if (restarted) await this.onRestart(meta);
        this.epoch = meta.epoch;
        if (first) { this.fillForm(meta); await this.refreshLists(); await this.openFromAddress(); }
        if (meta.active && meta.active.status === 'running' && this.active !== meta.active.id) this.track(meta.active.id, false);
        if (!meta.active && this.active && !restarted) await this.pollJob();
        this.controls();
      } catch (error) {
        this.interrupted(error);
      }
      clearTimeout(this.timer);
      this.timer = setTimeout(() => (this.active ? this.pollJob() : this.connect(false)), this.active ? POLL_MS : HEARTBEAT_MS);
    },

    interrupted(error) {
      const since = this.lastOk ? this.lastOk.toLocaleTimeString() : 'never';
      App.setConnection({state: 'interrupted', text: 'Server interrupted · reconnecting', tone: 'warn'});
      App.banner('interrupted', {tone: 'warn', title: 'Server connection interrupted',
        text: ` Last successful update at ${since} (this computer's clock). The view keeps the last received data; job status is unknown until the server answers. ${error && error.message ? `(${error.message})` : ''}`});
      if (this.job) { this.job = Object.assign({}, this.job, {unknown: true, label: 'Job status unknown · server unreachable'}); App.setJob(this.job); }
      this.controls();
    },

    async onRestart(meta) {
      const lost = this.active;
      this.active = null;
      if (!lost) {
        App.banner('restart', {tone: 'info', title: 'Server restarted', text: ' A new server session started. Saved runs were reloaded.'});
        await this.refreshLists();
        return;
      }
      let detail;
      try {
        const run = await this.api(`/api/runs/${lost}`);
        detail = ` The experiment ${lost.slice(0, 8)} is ${run.status} on the restarted server.`;
        this.setJobFromRun(run);
      } catch (error) {
        detail = ` The experiment ${lost.slice(0, 8)} that was running is not on the restarted server and was not saved. Its last received data is shown as stale.`;
        this.job = {id: lost, status: 'lost', unknown: true, label: 'Job lost when the server restarted'};
        App.setJob(this.job);
      }
      App.banner('restart', {tone: 'warn', title: 'Server restarted', text: detail});
      await this.refreshLists();
    },

    // ---------- Jobs ----------
    track(runId, view) {
      this.active = runId;
      if (view) this.viewing = runId;
      this.pollJob();
    },

    setJobFromRun(run) {
      const gens = (run.generations || []).length; const total = run.config ? run.config.generations + 1 : '—';
      const labels = {running: run.stop_requested ? 'Stop requested · saving partial run' : `Experiment running · ${gens}/${total} generations`,
        stopped: 'Experiment stopped · partial run saved', complete: 'Experiment complete · saved', error: `Experiment error · ${D.text(run.error, 120)}`};
      this.job = {id: run.id, status: run.status, stopRequested: !!run.stop_requested, unknown: false, label: labels[run.status] || `Experiment ${D.text(run.status, 30)}`};
      App.setJob(this.job);
    },

    async pollJob() {
      const id = this.active;
      if (!id) { this.connect(false); return; }
      try {
        const meta = await this.api('/api/meta');
        if (this.epoch && meta.epoch !== this.epoch) {
          this.meta = meta; this.token = meta.token; this.lastOk = new Date();
          App.setConnection({state: 'connected', text: 'Server connected', tone: 'live'});
          App.banner('interrupted', null);
          await this.onRestart(meta); this.epoch = meta.epoch; this.controls(); this.schedule(); return;
        }
        const run = await this.api(`/api/runs/${id}`);
        if (this.active !== id || run.id !== id || run.served_epoch !== this.epoch) { this.schedule(); return; } // Late or foreign answer.
        this.lastOk = new Date();
        App.setConnection({state: 'connected', text: 'Server connected', tone: 'live'});
        App.banner('interrupted', null);
        this.setJobFromRun(run);
        const running = run.status === 'running';
        if (this.viewing === id) this.showRun(run, running ? 'live job' : 'saved run', true);
        if (!running) {
          this.active = null;
          App.banner('stopping', null);
          if (run.status === 'stopped') App.banner('stopped', {tone: 'info', title: 'Experiment stopped', text: ` ${D.text(run.stop_note || 'Partial results were saved.', 300)} This stopped the Python job only; no UAV mission abort was sent.`});
          if (run.status === 'error') App.banner('stopped', {tone: 'bad', title: 'Experiment ended with an error', text: ` ${D.text(run.error, 300)}`});
          await this.refreshLists();
        }
        this.controls();
      } catch (error) {
        this.interrupted(error);
      }
      this.schedule();
    },
    schedule() { clearTimeout(this.timer); this.timer = setTimeout(() => (this.active ? this.pollJob() : this.connect(false)), this.active ? POLL_MS : HEARTBEAT_MS); },

    showRun(run, sourceKind, replace, keepRoute) {
      const current = App.state.dataset;
      const same = current && current.kind === 'strategy' && current.runId === run.id;
      let generation = null;
      if (same && current.followLatest === false && current.generation !== null) generation = current.generation;
      let dataset;
      try { dataset = D.strategyDataset(run, sourceKind, generation); } catch (error) { App.importError(error, `run ${run.id}`); return; }
      dataset.followLatest = generation === null;
      if (same && replace) App.replaceDataset(dataset); else App.loadDataset(dataset, {keepRoute});
    },

    async launch(previous) {
      const request = this.request();
      if (!request) return;
      if (previous) request.previous = previous;
      this.launching = true; this.controls();
      try {
        const answer = await this.api('/api/runs', request);
        this.message(`Started experiment ${answer.id.slice(0, 8)}. Waiting for the first results.`);
        App.banner('stopped', null);
        this.track(answer.id, true);
        App.loadDataset(D.strategyDataset({format: 'strategy-race-v1', id: answer.id, run_id: answer.id.slice(0, 12), status: 'running',
          candidates: [], generation_replays: [], generations: [], decisions: [], races_run: 0, config: request.config}, 'live job'));
      } catch (error) {
        this.message(`Could not start: ${error.message}`);
      } finally { this.launching = false; this.controls(); }
    },

    async stop() {
      const job = this.job;
      if (!job || job.status !== 'running' || job.stopRequested) return;
      this.job = Object.assign({}, job, {stopRequested: true, label: 'Stop requested · waiting for acknowledgement'});
      App.setJob(this.job);
      App.banner('stopping', {tone: 'warn', title: 'Stopping experiment',
        text: ' Job cancellation requested. The partial run is saved before the final status appears. UAV mission outcomes stay as last recorded; this is not a mission abort.'});
      try {
        await this.api('/api/stop', {id: job.id});
      } catch (error) {
        this.job = Object.assign({}, job, {stopRequested: false});
        App.setJob(this.job);
        App.banner('stopping', {tone: 'bad', title: 'Stop request failed', text: ` ${error.message}`});
      }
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
        this.viewing = run.status === 'running' ? id : null;
        if (run.status === 'running') this.track(id, true);
        this.showRun(run, run.status === 'running' ? 'live job' : 'saved run', false, this.fromAddress);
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
        this.viewing = null;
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
        this.viewing = null;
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
        this.viewing = null;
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

    // ---------- Form ----------
    request() {
      const f = this.form; if (!f.reportValidity()) return null;
      const number = (name) => Number(f.elements[name].value);
      const seeds = (name) => f.elements[name].value.split(',').map((s) => s.trim()).filter(Boolean).map(Number);
      const checked = (name) => [...f.querySelectorAll(`input[name="${name}"]:checked`)].map((i) => i.value);
      const config = {seed: number('seed'), generations: number('generations'), population: number('population'), finalists: number('finalists'),
        switch_s: number('switch_s'), development: checked('development'), development_seeds: seeds('development_seeds'),
        validation: checked('validation'), validation_seeds: seeds('validation_seeds')};
      const request = {config};
      if (f.elements.propose.checked) {
        const settings = {name: f.elements.proposal_name.value.trim() || 'Proposal'};
        for (const gene of Object.keys(this.meta.genes)) {
          const raw = f.elements[`gene_${gene}`].value;
          settings[gene] = raw === 'true' ? true : raw === 'false' ? false : Number(raw);
        }
        request.proposals = [{settings, hypothesis: f.elements.hypothesis.value}];
      }
      return request; // Python checks every value again.
    },

    fillForm(meta) {
      const f = this.form; const d = meta.defaults;
      for (const name of ['seed', 'generations', 'population', 'finalists', 'switch_s']) f.elements[name].value = d[name];
      f.elements.development_seeds.value = d.development_seeds.join(', ');
      f.elements.validation_seeds.value = d.validation_seeds.join(', ');
      const boxes = (name, chosen) => h('div', {class: 'chips'}, meta.scenarios.map((s) => {
        const input = h('input', {type: 'checkbox', name, value: s}); input.checked = chosen.includes(s);
        return h('label', {class: 'toggle small'}, input, s);
      }));
      this.devBox.replaceChildren(boxes('development', d.development));
      this.valBox.replaceChildren(boxes('validation', d.validation));
      this.genes.replaceChildren(...Object.entries(meta.genes).map(([gene, values]) => h('label', {}, GENE_LABELS[gene] || gene,
        h('select', {name: `gene_${gene}`}, values.map((v) => new Option(String(v), String(v)))))));
      this.serverOnly.forEach((node) => { node.hidden = false; });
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
      if (!this.form) return;
      const connected = App.state.connection.state === 'connected' && !!this.token;
      const running = !!(this.job && this.job.status === 'running' && !this.job.unknown);
      const selected = this.runs.find((r) => r.id === this.savedSelect.value);
      this.startButton.disabled = !connected || running || this.launching;
      this.startButton.title = running ? 'An experiment is running. Stop it before starting another.' : '';
      this.continueButton.disabled = !connected || running || this.launching || !selected || selected.status !== 'complete';
      this.continueButton.title = selected && selected.status !== 'complete' ? 'Only a complete run can be continued' : '';
      this.openSavedButton.disabled = !connected || !this.savedSelect.value;
      this.openRecordingButton.disabled = !connected || !this.recordingSelect.value;
      const ds = App.state.dataset;
      this.exportButton.disabled = !ds || !ds.record;
    },

    build() {
      const field = (label, input) => h('label', {}, label, input);
      const num = (name, min, max, step) => h('input', {name, type: 'number', min, max, step: step || '1', required: true});
      this.devBox = h('div', {}); this.valBox = h('div', {}); this.genes = h('div', {class: 'form-grid'});
      this.startButton = h('button', {class: 'btn primary', type: 'submit'}, 'Start experiment');
      this.continueButton = h('button', {class: 'btn', type: 'button', onclick: () => this.launch(this.savedSelect.value)}, 'Continue from selected saved run');
      const propose = h('input', {type: 'checkbox', name: 'propose'});
      this.form = h('form', {'aria-label': 'Start a strategy experiment', onsubmit: (event) => { event.preventDefault(); this.launch(null); }},
        h('div', {class: 'form-grid'}, field('Optimiser seed (breeding and random candidates)', num('seed', 0, 2147483647)), field('Breeding generations (0 = starting population only)', num('generations', 0, 10)),
          field('Population', num('population', 3, 12)), field('Finalists validated', num('finalists', 1, 5)),
          field('Role-switch time (simulated s, steps of 0.5)', num('switch_s', 0, 3, '0.5'))),
        h('fieldset', {}, h('legend', {}, 'Development scenarios'), this.devBox, field('Development scenario seeds (timing variants, comma separated)', h('input', {name: 'development_seeds', required: true}))),
        h('fieldset', {}, h('legend', {}, 'Validation scenarios'), this.valBox, field('Validation scenario seeds (timing variants, comma separated)', h('input', {name: 'validation_seeds', required: true}))),
        h('fieldset', {}, h('legend', {}, h('label', {class: 'toggle'}, propose, 'Add one proposal to test')), this.genes,
          field('Proposal name', h('input', {name: 'proposal_name', maxlength: '80'})), field('Hypothesis (kept as text, never run)', h('textarea', {name: 'hypothesis', maxlength: '1000', rows: '2'}))),
        h('div', {class: 'chips', style: 'margin-top:10px'}, this.startButton, this.continueButton),
        h('p', {class: 'small muted'}, 'Experiments run the feature-7 mock races in Python (no ROS or real UAV). The server checks every setting. One experiment runs at a time.'));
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
      const startSection = h('details', {class: 'panel', hidden: true}, h('summary', {}, 'Start a strategy experiment'), this.form);
      this.startSection = startSection;
      this.serverOnly = [serverOpen, startSection];
      this.panelEl = h('section', {class: 'stack', style: 'margin-top:18px', 'aria-labelledby': 'data-h'},
        h('div', {class: 'panel'}, h('h2', {id: 'data-h'}, 'Data and experiments'),
          h('p', {class: 'small muted'}, 'Feature 9 will add the full run library and setup pages. These controls keep the existing launch, saved-run, replay and export paths working.'),
          serverOpen,
          h('div', {class: 'field', style: 'margin-top:10px'}, h('label', {for: 'import-file'}, 'Import a file (JSONL trace, experiment or race JSON, or recording.json with its payload files)'), file),
          h('div', {class: 'chips', style: 'margin-top:10px'}, this.exportButton), this.messageEl),
        startSection);
      document.getElementById('stop-experiment').addEventListener('click', () => this.stop());
    },

    panel(openForm) {
      this.controls();
      if (openForm && this.startSection && !this.startSection.hidden) this.startSection.open = true;
      return this.panelEl;
    },
  };

  document.addEventListener('DOMContentLoaded', () => Lab.init());
  root.MCLab = Lab;
})(window);
