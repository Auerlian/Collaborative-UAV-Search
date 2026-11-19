/* Mission Control input formats and replay projection. No DOM access here.
 *
 * Supported inputs (see MISSION_CONTROL.md):
 *   strategy-race-v1      feature-7 experiment records (live job, saved run or exported file)
 *   mission-recording-v1  recording bundle with events plus optional poses, cloud, grid and camera metadata
 *   uav-clearance-race-v1 legacy lab race export (graph-only)
 *   JSONL trace           legacy lab mission trace beginning with mission_started (graph-only)
 *
 * The projection only replays recorded events up to a time. It never decides a
 * mission outcome, risk clearance or target confirmation: those come from events
 * written by the team's Python modules.
 */
(function (root) {
  'use strict';

  const MAX_TEXT_BYTES = 50 * 1024 * 1024;
  const MAX_EVENTS = 200000;
  const MAX_SIMULATIONS = 64;
  const PAYLOAD_NAME = /^[a-z0-9][a-z0-9_-]{0,80}\.(json|jsonl|xyz32|png|jpg)$/;
  const TERMINAL_PHASES = new Set(['succeeded', 'cancelled', 'failed', 'rejected', 'resolved without report']);
  const LANE_NAMES = {fixed: 'Fixed-role baseline', dynamic: 'Dynamic baseline', leader: 'Development leader',
    selected: 'Selected strategy'};

  class ImportError extends Error {
    constructor(issue, detail) { super(`${issue}: ${detail}`); this.issue = issue; this.detail = detail; }
  }

  const isObject = (value) => value !== null && typeof value === 'object' && !Array.isArray(value);
  const finite = (value) => typeof value === 'number' && Number.isFinite(value);
  const text = (value, limit = 400) => (value === undefined || value === null ? '' : String(value)).slice(0, limit);
  function need(condition, issue, detail) { if (!condition) throw new ImportError(issue, detail); }

  // ---------- Events ----------
  function checkEvents(events, where) {
    need(Array.isArray(events), 'Malformed recording', `${where}: events must be a list`);
    need(events.length <= MAX_EVENTS, 'Recording too large', `${where}: more than ${MAX_EVENTS} events`);
    events.forEach((event, index) => {
      need(isObject(event), 'Malformed recording', `${where}: event ${index + 1} is not an object`);
      need(typeof event.event === 'string' && event.event.length > 0 && event.event.length <= 100,
        'Malformed recording', `${where}: event ${index + 1} has no event name`);
      need(finite(event.time_s) && event.time_s >= 0, 'Malformed recording',
        `${where}: event ${index + 1} (${text(event.event, 60)}) has no valid time_s`);
    });
    // Stable sort by time; the original order is kept for equal times.
    return events.map((event, index) => ({event, index}))
      .sort((a, b) => a.event.time_s - b.event.time_s || a.index - b.index)
      .map(({event, index}) => Object.assign({}, event, {_seq: index}));
  }

  function uavsIn(events) {
    const ids = new Set();
    for (const event of events) {
      if (typeof event.uav === 'string') ids.add(event.uav);
    }
    return [...ids].sort();
  }

  // ---------- Legacy JSONL trace (lab mission trace) ----------
  function readTrace(raw, partial = false) {
    const lines = raw.replace(/\r\n/g, '\n').trimEnd().split('\n');
    const events = [];
    for (const [index, line] of lines.entries()) {
      if (!line.trim()) continue;
      try { events.push(JSON.parse(line)); } catch (error) {
        // A live trace can end in a half-written line; drop only that line.
        if (partial && index === lines.length - 1 && !raw.endsWith('\n')) break;
        throw new ImportError('Malformed trace', `line ${index + 1} is not valid JSON`);
      }
    }
    need(events.length > 0, 'Empty recording', 'the trace has no events');
    need(isObject(events[0]) && events[0].event === 'mission_started', 'Unsupported recording format',
      'expected a mission trace beginning with mission_started');
    const start = events[0];
    need(Array.isArray(start.uavs) && start.uavs.every((u) => typeof u === 'string'), 'Malformed trace',
      'mission_started needs a uavs list');
    need(isObject(start.rooms) && isObject(start.points), 'Malformed trace', 'mission_started needs rooms and points');
    return checkEvents(events, 'trace');
  }

  // ---------- Simulation records ----------
  function makeSim(fields) {
    const events = fields.events;
    const end = Math.max(0, fields.end || 0, ...(events.length ? [events[events.length - 1].time_s] : []));
    return Object.assign({
      geometry: null, poses: {}, cameras: [], registered: [], regions: [], transforms: [], notes: [],
      poseStaleAfter: null, mapFrame: 'map', result: null, objective: null, scenario: null, strategy: null,
    }, fields, {end, uavs: fields.uavs && fields.uavs.length ? fields.uavs : uavsIn(events)});
  }

  function legacySim(events, opts) {
    const start = events[0];
    return makeSim({
      key: opts.key, label: opts.label, dialect: 'legacy', run: text(start.run, 120), events,
      uavs: start.uavs.slice(), clock: {id: `legacy:${opts.key}`, group: opts.group, shared: !!opts.shared},
      scenario: text(start.scenario, 80), strategy: opts.strategy || {name: text(start.strategy, 80)},
      objective: text(start.objective, 120), legacyStart: start, result: opts.result || null,
      notes: ['Graph-only legacy trace: room points are a 2D schematic, not measured geometry. No 3D map, poses or camera frames were recorded.'],
    });
  }

  function legacyTraceDataset(events, name, sourceKind) {
    const sim = legacySim(events, {key: 'trace', label: text(events[0].run || name, 80), group: 'trace'});
    return {key: `trace:${name}`, kind: 'legacy-trace', title: text(name, 120), sourceKind,
      simulations: [sim], generations: [], generation: null, record: null, sharedClock: false};
  }

  function legacyRaceDataset(bundle, name, sourceKind, generation) {
    need(Array.isArray(bundle.lanes) && bundle.lanes.length, 'Malformed race', 'a race needs lanes');
    const replays = Array.isArray(bundle.generation_replays) ? bundle.generation_replays : [];
    const generations = replays.map((entry) => entry.generation).filter(finite);
    const chosen = generation === undefined || generation === null ? null :
      replays.find((entry) => entry.generation === generation);
    const lanes = chosen ? chosen.lanes : bundle.lanes;
    const group = chosen ? `g${chosen.generation}` : 'final';
    const sims = lanes.slice(0, MAX_SIMULATIONS).map((lane, index) => {
      need(isObject(lane) && isObject(lane.strategy), 'Malformed race', `lane ${index + 1} has no strategy`);
      const events = checkEvents(lane.events, `lane ${index + 1}`);
      need(events.length && events[0].event === 'mission_started' && isObject(events[0].points),
        'Malformed race', `lane ${index + 1} does not start with mission_started`);
      // Run-local lane ID: the export has no lane ID field, so use its position and label.
      const id = `${group}-lane${index + 1}`;
      return legacySim(events, {key: id, label: text(lane.label || lane.strategy.name, 80), group, shared: true,
        strategy: lane.strategy, result: lane.result});
    });
    return {key: `legacy-race:${text(bundle.id || name, 80)}:${group}`, kind: 'legacy-race',
      title: text(name, 120), sourceKind, simulations: sims, generations, generation: chosen ? chosen.generation : null,
      record: bundle, sharedClock: true};
  }

  // ---------- strategy-race-v1 (feature 7) ----------
  function strategyDataset(record, sourceKind, generation) {
    need(record.format === 'strategy-race-v1', 'Unsupported recording format', 'expected strategy-race-v1');
    need(Array.isArray(record.generation_replays) && Array.isArray(record.candidates), 'Malformed experiment',
      'the record needs candidates and generation_replays lists');
    const replays = record.generation_replays.filter((entry) => isObject(entry) && finite(entry.generation));
    const generations = replays.map((entry) => entry.generation);
    let chosen = null;
    if (replays.length) {
      chosen = generation === undefined || generation === null ? replays[replays.length - 1] :
        replays.find((entry) => entry.generation === generation) || null;
    }
    const runKey = text(record.id || record.run_id || 'run', 80);
    const sims = [];
    if (chosen) {
      need(Array.isArray(chosen.lanes), 'Malformed experiment', `generation ${chosen.generation} has no lanes`);
      chosen.lanes.slice(0, MAX_SIMULATIONS).forEach((lane, index) => {
        need(isObject(lane) && isObject(lane.strategy) && isObject(lane.result), 'Malformed experiment',
          `generation ${chosen.generation} lane ${index + 1} needs strategy and result`);
        const label = typeof lane.label === 'string' && /^[a-z0-9-]{1,40}$/.test(lane.label) ? lane.label : `lane${index + 1}`;
        const events = checkEvents(lane.events, `generation ${chosen.generation} ${label}`);
        sims.push(makeSim({
          key: `g${chosen.generation}-${label}`, laneId: label,
          label: `${LANE_NAMES[label] || label} · ${text(lane.strategy.name, 60)}`,
          dialect: 'team', run: events.length ? text(events[0].run, 120) : '', events,
          clock: {id: `simulation:${runKey}:g${chosen.generation}`, group: `g${chosen.generation}`, shared: true},
          scenario: isObject(chosen.scenario) ? text(chosen.scenario.name, 60) : '', strategy: lane.strategy,
          result: lane.result, end: finite(lane.result.elapsed_s) ? lane.result.elapsed_s : 0,
          objective: 'Inspect all four rooms with no unresolved incident (feature 7 mock objective)',
          notes: ['Mock race from strategy_race.py: no poses, geometry or camera frames are recorded in this source.'],
        }));
      });
    }
    return {key: `strategy:${runKey}:${chosen ? chosen.generation : 'none'}`, kind: 'strategy', runId: record.id || null,
      title: `Experiment ${text(record.run_id || record.id, 40)}`, sourceKind, simulations: sims, generations,
      generation: chosen ? chosen.generation : null, record, sharedClock: true};
  }

  // ---------- mission-recording-v1 ----------
  function stamp(value, where) {
    need(isObject(value) && finite(value.seconds) && value.seconds >= 0 && typeof value.clock_id === 'string',
      'Malformed recording', `${where} needs {seconds, clock_id}`);
    return {seconds: value.seconds, clock_id: text(value.clock_id, 120)};
  }
  const optionalStamp = (value, where) => (value === null || value === undefined ? null : stamp(value, where));
  function vector(value, size, where) {
    need(Array.isArray(value) && value.length === size && value.every(finite), 'Malformed recording',
      `${where} needs ${size} numbers`);
    return value.slice();
  }
  function payloadName(value, where) {
    need(typeof value === 'string' && PAYLOAD_NAME.test(value), 'Malformed recording',
      `${where} has an invalid payload name`);
    return value;
  }

  function recordingGeometry(map, where) {
    if (map === null || map === undefined) return null;
    need(isObject(map), 'Malformed recording', `${where}.map must be an object`);
    const clouds = (map.clouds || []).map((cloud, i) => {
      const at = `${where} cloud ${i + 1}`;
      need(isObject(cloud) && Number.isInteger(cloud.point_count) && cloud.point_count >= 0, 'Malformed recording',
        `${at} needs point_count`);
      need(cloud.encoding === 'float32-xyz-le', 'Unsupported recording format', `${at} encoding must be float32-xyz-le`);
      return {stamp: stamp(cloud.stamp, `${at} stamp`), frame: text(cloud.frame_id, 80), producer: text(cloud.producer, 80),
        topic: text(cloud.topic, 120), sequence: cloud.sequence, revision: Number.isInteger(cloud.upstream_revision) ? cloud.upstream_revision : null,
        pointCount: cloud.point_count, payload: payloadName(cloud.payload, at),
        bounds: [vector(cloud.bounds[0], 3, `${at} bounds`), vector(cloud.bounds[1], 3, `${at} bounds`)],
        note: text(cloud.note, 300)};
    }).sort((a, b) => a.stamp.seconds - b.stamp.seconds);
    const paths = (map.paths || []).map((path, i) => {
      const at = `${where} path ${i + 1}`;
      need(isObject(path) && typeof path.uav === 'string' && Array.isArray(path.points), 'Malformed recording', `${at} needs uav and points`);
      return {uav: text(path.uav, 60), frame: text(path.frame_id, 80), stamp: stamp(path.stamp, `${at} stamp`),
        revision: Number.isInteger(path.upstream_revision) ? path.upstream_revision : null,
        points: path.points.slice(0, 100000).map((p) => vector(p, 4, `${at} point`))};
    }).sort((a, b) => a.stamp.seconds - b.stamp.seconds);
    const grids = (map.grids || []).map((grid, i) => {
      const at = `${where} grid ${i + 1}`;
      need(isObject(grid) && finite(grid.resolution_m) && grid.resolution_m > 0 && Number.isInteger(grid.width_cells)
        && Number.isInteger(grid.height_cells) && grid.width_cells > 0 && grid.height_cells > 0
        && grid.width_cells * grid.height_cells <= 4000000, 'Malformed recording', `${at} needs a valid grid size`);
      return {stamp: stamp(grid.stamp, `${at} stamp`), frame: text(grid.frame_id, 80), producer: text(grid.producer, 80),
        topic: text(grid.topic, 120), resolution: grid.resolution_m, width: grid.width_cells, height: grid.height_cells,
        origin: vector(grid.origin, 3, `${at} origin`), payload: payloadName(grid.payload, at)};
    }).sort((a, b) => a.stamp.seconds - b.stamp.seconds);
    const regions = (map.regions || []).map((region, i) => {
      const at = `${where} region ${i + 1}`;
      need(isObject(region) && typeof region.id === 'string', 'Malformed recording', `${at} needs an id`);
      return {id: text(region.id, 120), frame: text(region.frame_id, 80), min: vector(region.min, 3, at),
        max: vector(region.max, 3, at), source: text(region.source, 200)};
    });
    return {clouds, paths, grids, regions, frame: text(map.frame_id || 'map', 80)};
  }

  function recordingPoses(list, where) {
    const byUav = {};
    for (const [i, pose] of (list || []).entries()) {
      const at = `${where} pose ${i + 1}`;
      need(isObject(pose) && typeof pose.uav === 'string', 'Malformed recording', `${at} needs a uav`);
      const shared = pose.shared === null || pose.shared === undefined ? null : {
        frame: text(pose.shared.frame_id, 80), position: vector(pose.shared.position, 3, `${at} position`),
        quaternion: vector(pose.shared.quaternion_xyzw, 4, `${at} quaternion`)};
      (byUav[pose.uav] = byUav[pose.uav] || []).push({uav: text(pose.uav, 60), producer: text(pose.producer, 80),
        sequence: pose.sequence, acquired: stamp(pose.acquired_at, `${at} acquired_at`),
        received: optionalStamp(pose.received_at, `${at} received_at`), rawFrame: text(pose.raw_frame, 80),
        shared, reason: text(pose.reason, 300)});
    }
    for (const samples of Object.values(byUav)) samples.sort((a, b) => a.acquired.seconds - b.acquired.seconds);
    return byUav;
  }

  function recordingCameras(list, where) {
    return (list || []).map((camera, i) => {
      const at = `${where} camera ${i + 1}`;
      need(isObject(camera) && typeof camera.uav === 'string' && typeof camera.camera_id === 'string',
        'Malformed recording', `${at} needs uav and camera_id`);
      const frames = (camera.frames || []).map((frame, j) => ({
        acquired: stamp(frame.acquired_at, `${at} frame ${j + 1}`),
        received: optionalStamp(frame.received_at, `${at} frame ${j + 1} received_at`),
        payload: payloadName(frame.payload, `${at} frame ${j + 1}`),
        width: frame.width, height: frame.height})).sort((a, b) => a.acquired.seconds - b.acquired.seconds);
      const calibration = isObject(camera.calibration) ? {
        width: camera.calibration.width, height: camera.calibration.height, fx: camera.calibration.fx,
        fy: camera.calibration.fy, translation: vector(camera.calibration.base_to_camera.translation, 3, `${at} calibration`),
        quaternion: vector(camera.calibration.base_to_camera.quaternion_xyzw, 4, `${at} calibration`),
        source: text(camera.calibration.source, 200)} : null;
      return {uav: text(camera.uav, 60), id: text(camera.camera_id, 80), kind: text(camera.kind || 'rgb', 40),
        producer: text(camera.producer, 80), topic: text(camera.topic, 120), recorded: camera.recorded !== false,
        staleAfter: finite(camera.stale_after_s) ? camera.stale_after_s : null, calibration, frames};
    });
  }

  function recordingDataset(manifest, name, sourceKind, payloads) {
    need(manifest.format === 'mission-recording-v1', 'Unsupported recording format', 'expected mission-recording-v1');
    need(Array.isArray(manifest.simulations) && manifest.simulations.length > 0, 'Malformed recording',
      'a recording needs at least one simulation');
    need(manifest.simulations.length <= MAX_SIMULATIONS, 'Recording too large', `more than ${MAX_SIMULATIONS} simulations`);
    const kind = manifest.source_kind === 'fixture' ? 'fixture' : 'recorded';
    const ids = new Set();
    const sims = manifest.simulations.map((sim, index) => {
      const where = `simulation ${index + 1}`;
      need(isObject(sim) && typeof sim.id === 'string' && /^[a-z0-9-]{1,40}$/.test(sim.id), 'Malformed recording',
        `${where} needs an id of lowercase letters, digits and dashes`);
      need(!ids.has(sim.id), 'Malformed recording', `simulation id ${sim.id} is repeated`);
      ids.add(sim.id);
      const events = checkEvents(sim.events || [], sim.id);
      const legacy = events.length && events[0].event === 'mission_started' && isObject(events[0].points);
      const fields = {
        key: sim.id, label: text(sim.label || sim.id, 80), dialect: legacy ? 'legacy' : 'team',
        run: text(sim.run, 120), events, uavs: Array.isArray(sim.uavs) ? sim.uavs.map((u) => text(u, 60)) : [],
        clock: {id: text(sim.clock_id || `simulation:${sim.id}`, 120),
          group: typeof sim.clock_group === 'string' ? `c-${text(sim.clock_group, 40)}` : `own-${sim.id}`,
          shared: typeof sim.clock_group === 'string'},
        objective: text(sim.objective, 200), scenario: text(sim.scenario, 80),
        strategy: isObject(sim.strategy) ? sim.strategy : null, result: isObject(sim.result) ? sim.result : null,
        end: finite(sim.end_s) ? sim.end_s : 0, legacyStart: legacy ? events[0] : null,
        geometry: recordingGeometry(sim.map, sim.id), poses: recordingPoses(sim.poses, sim.id),
        cameras: recordingCameras(sim.cameras, sim.id), registered: Array.isArray(sim.registered_images) ? sim.registered_images : [],
        transforms: Array.isArray(sim.transforms) ? sim.transforms : [],
        poseStaleAfter: finite(sim.pose_stale_after_s) ? sim.pose_stale_after_s : null,
        mapFrame: text((sim.map && sim.map.frame_id) || 'map', 80),
        cameraProfile: text(sim.camera_profile, 200),
        notes: (Array.isArray(sim.notes) ? sim.notes : []).map((note) => text(note, 400)),
      };
      return makeSim(fields);
    });
    return {key: `recording:${text(manifest.recording_id || name, 80)}`, kind: 'recording', title: text(manifest.title || name, 120),
      sourceKind: kind === 'fixture' ? 'fixture' : sourceKind, simulations: sims, generations: [], generation: null,
      record: manifest, sharedClock: false, payloads, notice: text(manifest.notice, 500)};
  }

  // ---------- Import entry point ----------
  function parseImport(name, raw, sourceKind = 'imported file', payloads = null) {
    need(typeof raw === 'string', 'Unreadable file', 'expected text');
    need(raw.length <= MAX_TEXT_BYTES, 'Recording too large', `files above ${MAX_TEXT_BYTES / 1048576} MB are refused`);
    const lower = String(name).toLowerCase();
    if (lower.endsWith('.jsonl')) return legacyTraceDataset(readTrace(raw), name, sourceKind);
    let data;
    try { data = JSON.parse(raw); } catch (error) {
      throw new ImportError('Malformed recording', 'the file is not valid JSON');
    }
    need(isObject(data), 'Unsupported recording format', 'expected a supported trace, experiment or recording object');
    if (data.format === 'strategy-race-v1') return strategyDataset(data, sourceKind);
    if (data.format === 'mission-recording-v1') return recordingDataset(data, name, sourceKind, payloads);
    if (data.format === 'uav-clearance-race-v1') return legacyRaceDataset(data, name, sourceKind);
    throw new ImportError('Unsupported recording format',
      `format ${JSON.stringify(text(data.format, 60))} is not a supported trace, experiment or recording`);
  }

  function withGeneration(dataset, generation) {
    if (dataset.kind === 'strategy') return strategyDataset(dataset.record, dataset.sourceKind, generation);
    if (dataset.kind === 'legacy-race') return legacyRaceDataset(dataset.record, dataset.title, dataset.sourceKind, generation);
    return dataset;
  }

  // ---------- Team projection ----------
  function newModel(sim) {
    const fleet = new Map(sim.uavs.map((id) => [id, {id, applied: null, requested: null, roleReason: '', behaviour: null,
      task: null, attempt: null, phase: null, lastTask: null, contact: 'contact not reported', acks: {}, history: []}]));
    return {sim, fleet, tasks: new Map(), attempts: new Map(), risks: new Map(), incidents: new Map(),
      targets: new Map(), coverage: {survey: [], inspection: [], verification: []}, summaries: new Map(),
      signals: {}, closed: null, closeoutTimedOut: null, objective: null, dispatchStopped: null, riskCloseout: null,
      visible: [], legacy: null};
  }

  function uavOf(model, id) {
    if (typeof id !== 'string') return null;
    if (!model.fleet.has(id)) model.fleet.set(id, {id, applied: null, requested: null, roleReason: '', behaviour: null,
      task: null, attempt: null, phase: null, lastTask: null, contact: 'contact not reported', acks: {}, history: []});
    return model.fleet.get(id);
  }
  function taskOf(model, id) {
    if (typeof id !== 'string') return null;
    if (!model.tasks.has(id)) model.tasks.set(id, {id, created: null, kind: null, status: 'known from events',
      reason: '', owner: null, attempts: [], decisions: [], history: [], verifies: null});
    return model.tasks.get(id);
  }
  function note(record, event) { if (record) record.history.push(event); }

  function setPhase(model, event, phase) {
    const attempt = model.attempts.get(event.attempt);
    if (!attempt) return;
    attempt.phase = phase;
    attempt.phases.push({phase, t: event.time_s, reason: event.reason || ''});
    const task = model.tasks.get(attempt.task);
    const uav = model.fleet.get(attempt.uav);
    note(task, event);
    if (task) { task.status = phase; task.reason = event.reason || ''; task.owner = TERMINAL_PHASES.has(phase) ? null : attempt.uav; }
    if (uav) {
      note(uav, event);
      if (uav.attempt === attempt.id) {
        uav.phase = phase;
        if (TERMINAL_PHASES.has(phase)) { uav.lastTask = {task: attempt.task, phase, t: event.time_s}; uav.task = null; uav.attempt = null; uav.behaviour = null; }
      }
    }
  }

  function applyTeam(model, e) {
    const name = e.event;
    if (/^assignment_(accepted|applied|succeeded|cancelled|failed|rejected)$/.test(name)) {
      setPhase(model, e, name.slice('assignment_'.length));
      return;
    }
    switch (name) {
      case 'task_created': { const task = taskOf(model, e.task); task.created = e.time_s; task.status = 'created'; note(task, e); break; }
      case 'allocation_decision': { const task = taskOf(model, e.task); task.decisions.push(e); note(task, e); note(uavOf(model, e.uav), e); break; }
      case 'assignment_proposed': {
        const attempt = {id: e.attempt, task: e.task, uav: e.uav, role: e.role, routine: e.routine, number: e.attempt_number,
          max: e.max_attempts, travel: e.travel_cost_s, phase: 'proposed', phases: [{phase: 'proposed', t: e.time_s}]};
        model.attempts.set(e.attempt, attempt);
        const task = taskOf(model, e.task);
        task.attempts.push(e.attempt); task.status = 'proposed'; task.owner = e.uav; task.kind = task.kind || e.routine; note(task, e);
        const uav = uavOf(model, e.uav);
        if (uav) Object.assign(uav, {task: e.task, attempt: e.attempt, phase: 'proposed', behaviour: e.routine});
        note(uav, e);
        break;
      }
      case 'assignment_resolved_without_report': setPhase(model, e, 'resolved without report'); break;
      case 'cancellation_requested': setPhase(model, e, 'cancellation requested'); break;
      case 'attempt_unreconciled': case 'attempt_reconciled': {
        const attempt = model.attempts.get(e.attempt);
        if (attempt) attempt.reconcile = name === 'attempt_unreconciled' ? 'awaiting reconciliation' : `reconciled (${text(e.phase, 40)})`;
        note(uavOf(model, e.uav), e); break;
      }
      case 'task_pending': case 'task_waiting': case 'task_deferred': case 'task_cancelled': case 'task_withdrawn': {
        const task = taskOf(model, e.task);
        task.status = {task_pending: 'pending', task_waiting: 'waiting', task_deferred: 'blocked',
          task_cancelled: 'cancelled', task_withdrawn: 'withdrawn'}[name];
        task.reason = text(e.reason, 300); task.blockers = isObject(e.uavs) ? e.uavs : null;
        if (name !== 'task_waiting') task.owner = null;
        note(task, e); break;
      }
      case 'role_choice': { const uav = uavOf(model, e.uav); if (uav) uav.roleReason = text(e.reason, 300); note(uav, e); break; }
      case 'role_requested': {
        const uav = uavOf(model, e.uav);
        if (uav && e.change) uav.requested = {role: e.role, reason: text(e.reason, 300), t: e.time_s, attempt: e.attempt};
        if (uav) uav.roleReason = text(e.reason, 300);
        note(uav, e); break;
      }
      case 'role_applied': {
        const uav = uavOf(model, e.uav);
        if (uav) { uav.applied = e.role; if (uav.requested && uav.requested.role === e.role) uav.requested = null; }
        note(uav, e); break;
      }
      case 'role_request_closed': { const uav = uavOf(model, e.uav); if (uav) uav.requested = null; note(uav, e); break; }
      case 'role_held': case 'role_refused': { const uav = uavOf(model, e.uav); if (uav) uav.roleHeld = text(e.reason, 300); note(uav, e); break; }
      case 'risk_opened': {
        model.risks.set(e.risk, {id: e.risk, region: e.region, reason: e.reason, source: e.source, evidence: e.evidence,
          observed: e.observed_at, constraint: e.constraint, opened: e.time_s, status: 'active', cleared: null,
          attempts: new Set(), history: [e]});
        break;
      }
      case 'risk_cleared': {
        const risk = model.risks.get(e.risk);
        if (risk) { risk.status = 'cleared'; risk.cleared = e; risk.history.push(e); }
        break;
      }
      case 'risk_stop_waiting_for_contact': case 'stop_waiting_for_contact': {
        const risk = model.risks.get(e.risk);
        if (risk) { risk.attempts.add(e.attempt); risk.history.push(e); }
        note(uavOf(model, e.uav), e); break;
      }
      case 'incident_opened': {
        model.incidents.set(e.incident, {id: e.incident, uav: e.uav, state: e.state, region: e.last_region,
          attempts: e.attempts || [], status: 'open', opened: e.time_s, reason: e.reason, history: [e]});
        const uav = uavOf(model, e.uav); if (uav) uav.contact = 'contact lost'; note(uav, e); break;
      }
      case 'incident_contact_restored': case 'incident_recovered': case 'incident_unresolved': case 'operator_confirmation_recorded': {
        const incident = model.incidents.get(e.incident);
        if (incident) {
          incident.history.push(e);
          if (name !== 'operator_confirmation_recorded') {
            incident.status = {incident_contact_restored: 'contact restored, awaiting clearance',
              incident_recovered: 'recovered', incident_unresolved: 'unresolved'}[name];
          }
        }
        const uav = uavOf(model, e.uav);
        if (uav && name === 'incident_contact_restored') uav.contact = 'contact restored';
        note(uav, e); break;
      }
      case 'contact_lost': { const uav = uavOf(model, e.uav); if (uav) uav.contact = 'contact lost'; note(uav, e); break; }
      case 'contact_restored': { const uav = uavOf(model, e.uav); if (uav) uav.contact = 'contact restored'; note(uav, e); break; }
      case 'risk_closeout': model.riskCloseout = e; break;
      case 'evidence_recorded': {
        const attempt = model.attempts.get(e.attempt);
        const entry = {attempt: e.attempt, task: attempt ? attempt.task : null, uav: attempt ? attempt.uav : null,
          t: e.time_s, kind: e.kind, producer: e.producer, captured: e.captured_at};
        const verifying = attempt && model.tasks.get(attempt.task) && model.tasks.get(attempt.task).verifies;
        if (e.kind === 'frontier_done') model.coverage.survey.push(entry);
        else if (e.kind === 'views_done' && !verifying) model.coverage.inspection.push(entry);
        break;
      }
      case 'coverage_summary_delivered': model.summaries.set(`${e.source}/${e.room}`, e); break;
      case 'sighting_reported': {
        model.targets.set(e.candidate, {id: e.candidate, reporter: e.source, observation: e.observation,
          captured: e.captured_at, received: e.received_at, evidence: e.evidence, viewpoint: e.viewpoint,
          state: 'candidate', task: null, verifier: null, secondView: null, findings: [e], history: [e]});
        break;
      }
      case 'sighting_duplicate': case 'sighting_merged': {
        const target = model.targets.get(e.candidate);
        if (target) { target.findings.push(e); target.history.push(e); }
        break;
      }
      case 'verification_requested': case 'verification_waiting': case 'verification_not_requested': case 'verification_unresolved': {
        const target = model.targets.get(e.candidate);
        if (target) {
          target.history.push(e);
          target.state = {verification_requested: 'verification requested', verification_waiting: 'verification waiting',
            verification_not_requested: 'no verification task', verification_unresolved: 'unresolved'}[name];
          if (e.task) { target.task = e.task; const task = taskOf(model, e.task); task.verifies = e.candidate; note(task, e); }
          target.reason = text(e.reason, 300);
        }
        break;
      }
      case 'second_view_confirmed': case 'second_view_rejected': case 'second_view_inconclusive': {
        const target = model.targets.get(e.candidate);
        if (target) {
          target.history.push(e); target.secondView = e; target.verifier = e.verifier || target.verifier;
          target.state = {second_view_confirmed: 'second view confirmed, task result pending',
            second_view_rejected: 'rejected', second_view_inconclusive: 'inconclusive'}[name];
        }
        break;
      }
      case 'target_verified': {
        const target = model.targets.get(e.candidate);
        if (target) { target.history.push(e); target.state = 'confirmed'; target.verifiedEvidence = e.evidence; }
        model.coverage.verification.push({candidate: e.candidate, task: e.task, t: e.time_s, evidence: e.evidence});
        break;
      }
      case 'objective_met': model.objective = e; break;
      case 'signal_sent': model.signals[e.signal] = {sent: e.time_s, command: e.command, expected: e.expected, reason: e.reason, acks: {}}; break;
      case 'signal_acknowledged': {
        const signal = model.signals[e.signal];
        if (signal) signal.acks[e.uav] = finite(e.acked_at) ? e.acked_at : e.time_s;
        const uav = uavOf(model, e.uav); if (uav) uav.acks[e.signal] = e.time_s; note(uav, e); break;
      }
      case 'dispatch_stopped': model.dispatchStopped = e; break;
      case 'mission_closed': model.closed = e; break;
      case 'closeout_timed_out': model.closeoutTimedOut = e; break;
      default: if (typeof e.uav === 'string') note(uavOf(model, e.uav), e);
    }
  }

  // ---------- Legacy projection (lab trace semantics, unchanged) ----------
  function applyLegacy(model, event) {
    const start = model.sim.legacyStart;
    const legacy = model.legacy;
    const uav = typeof event.uav === 'string' ? uavOf(model, event.uav) : null;
    if (uav) note(uav, event);
    const edgeKey = (e) => e.risk || (Array.isArray(e.edge) ? e.edge.slice().sort().join('|') : 'unknown');
    switch (event.event) {
      case 'assignment_requested': if (uav) { uav.phase = 'assigned'; uav.path = event.path; uav.task = event.task || uav.task; } break;
      case 'assignment_applied': if (uav) Object.assign(uav, {applied: event.role, behaviour: event.cautious ? `${event.behaviour} · cautious` : event.behaviour, phase: 'working', task: event.task || uav.task}); break;
      case 'assignment_succeeded': case 'assignment_cancelled': case 'assignment_failed':
        if (uav) { uav.phase = event.event.slice(11); uav.lastTask = {task: uav.task, phase: uav.phase, t: event.time_s}; uav.task = null; delete uav.path; }
        break;
      case 'viewpoint_reached': if (uav) uav.room = event.room; break;
      case 'frontier_surveyed': legacy.surveyed.add(event.room); if (uav) uav.room = event.room;
        model.coverage.survey.push({task: event.task, uav: event.uav, t: event.time_s, room: event.room}); break;
      case 'room_inspected': legacy.inspected.add(event.room);
        model.coverage.inspection.push({task: event.task, uav: event.uav, t: event.time_s, room: event.room}); break;
      case 'verification_observed': if (start.objective !== 'clear-space') legacy.inspected.add(event.view); break;
      case 'risk_opened': model.risks.set(edgeKey(event), {id: edgeKey(event), region: Array.isArray(event.edge) ? event.edge.join(' ↔ ') : event.region,
        reason: event.reason, source: event.source, evidence: event.evidence, opened: event.time_s, status: 'active', cleared: null,
        attempts: new Set(), history: [event], edge: event.edge}); break;
      case 'risk_cleared': { const risk = model.risks.get(edgeKey(event)); if (risk) { risk.status = 'cleared'; risk.cleared = event; risk.history.push(event); } break; }
      case 'contact_lost': if (uav) { uav.phase = 'contact lost'; uav.contact = 'contact lost'; delete uav.path; }
        model.incidents.set(event.uav, {id: event.uav, uav: event.uav, state: 'contact lost', status: 'open', opened: event.time_s, history: [event]}); break;
      case 'contact_restored': if (uav) { uav.phase = 'reconnected'; uav.contact = 'contact restored'; }
        if (model.incidents.has(event.uav)) { const i = model.incidents.get(event.uav); i.status = 'reconnected'; i.history.push(event); } break;
      case 'incident_confirmed_downed': if (uav) uav.phase = 'confirmed downed';
        if (model.incidents.has(event.uav)) { const i = model.incidents.get(event.uav); i.status = 'confirmed downed'; i.history.push(event); }
        legacy.downed.set(event.uav, event.position); break;
      case 'recovery_confirmed': if (uav) uav.phase = 'recovered';
        if (model.incidents.has(event.uav)) { const i = model.incidents.get(event.uav); i.status = 'recovered'; i.history.push(event); }
        legacy.downed.delete(event.uav); break;
      case 'sighting_reported': model.targets.set(event.candidate, {id: event.candidate, reporter: event.uav, viewpoint: event.viewpoint,
        captured: event.time_s, state: 'candidate', history: [event], findings: [event], room: event.viewpoint}); break;
      case 'target_verified': { const target = model.targets.get(event.candidate);
        if (target) { target.state = 'confirmed'; target.verifier = event.uav; target.history.push(event); target.room = uav ? uav.room : target.room; }
        model.coverage.verification.push({candidate: event.candidate, t: event.time_s}); break; }
      case 'mission_complete_requested': model.signals.complete = {sent: event.time_s, acks: {}}; break;
      case 'mission_abort_requested': model.signals.abort = {sent: event.time_s, acks: {}}; break;
      case 'mission_complete_acknowledged': if (model.signals.complete) model.signals.complete.acks[event.uav] = event.time_s; if (uav) uav.acks.complete = event.time_s; break;
      case 'mission_abort_acknowledged': if (model.signals.abort) model.signals.abort.acks[event.uav] = event.time_s; if (uav) uav.acks.abort = event.time_s; break;
      case 'mission_completed': model.closed = {status: 'completed', time_s: event.time_s, missing_acks: []}; break;
      case 'mission_aborted': model.closed = {status: 'aborted', time_s: event.time_s, missing_acks: []}; break;
      case 'mission_timed_out': model.closed = {status: 'timed out', time_s: event.time_s, missing_acks: []}; break;
      case 'mission_exhausted': model.closed = {status: 'search exhausted', time_s: event.time_s, missing_acks: []}; break;
      default: break;
    }
  }

  function missionAt(sim, time) {
    const model = newModel(sim);
    if (sim.dialect === 'legacy') {
      model.legacy = {surveyed: new Set(), inspected: new Set(), downed: new Map()};
      for (const uav of model.fleet.values()) { uav.room = 'base'; uav.phase = 'ready'; }
    }
    for (const event of sim.events) {
      if (event.time_s > time) break;
      if (event.visibility === 'local') continue;
      model.visible.push(event);
      if (sim.dialect === 'legacy') applyLegacy(model, event); else applyTeam(model, event);
    }
    model.time = time;
    model.lifecycle = lifecycle(model, sim, time);
    return model;
  }

  // Describe the recorded lifecycle. Every state named here comes from a recorded event or result.
  function lifecycle(model, sim, time) {
    const signal = model.signals.complete || model.signals.abort;
    const signalName = model.signals.complete ? 'Complete' : 'Abort';
    const pending = signal ? sim.uavs.filter((uav) => signal.acks[uav] === undefined) : [];
    if (model.closed) {
      const missing = model.closed.missing_acks || [];
      return {state: model.closed.status, tone: model.closed.status === 'completed' && !missing.length ? 'done' : 'warn',
        label: `Mission ${text(model.closed.status, 40)}`, detail: `Closeout recorded at ${model.closed.time_s} s`, pending: missing};
    }
    if (model.closeoutTimedOut) {
      return {state: 'closeout timed out', tone: 'warn', label: 'Closeout timed out',
        detail: `Missing acknowledgements: ${(model.closeoutTimedOut.missing_acks || []).join(', ') || 'none'}`,
        pending: model.closeoutTimedOut.missing_acks || []};
    }
    if (signal) {
      return {state: 'closing', tone: 'warn', label: `Mission closing · ${signalName} requested at ${signal.sent} s`,
        detail: pending.length ? `Awaiting acknowledgement from ${pending.join(', ')}` : 'All acknowledgements recorded; closeout not yet recorded',
        pending};
    }
    if (sim.result && time >= sim.end) {
      const unresolved = sim.result.unresolved_incidents || [];
      return {state: text(sim.result.outcome, 40), tone: sim.result.outcome === 'completed' && !unresolved.length ? 'done' : 'warn',
        label: `Recorded race result: ${text(sim.result.outcome, 40)}`,
        detail: `${sim.result.inspected}/${sim.result.required} rooms inspected · unresolved incidents: ${unresolved.join(', ') || 'none'} · elapsed ${sim.result.elapsed_s} s`,
        pending: []};
    }
    if (model.signals.start) {
      const waiting = sim.uavs.filter((uav) => model.signals.start.acks[uav] === undefined);
      if (waiting.length) return {state: 'awaiting start', tone: 'warn', label: 'Awaiting start acknowledgement', detail: waiting.join(', '), pending: waiting};
    }
    if (!model.visible.length) return {state: 'waiting', tone: 'neutral', label: 'Waiting for first event', detail: '', pending: []};
    return {state: 'running', tone: 'live', label: 'Running (recorded events)', detail: model.objective ? `Objective met: ${text(model.objective.candidate, 60)} · closeout is separate` : '', pending: []};
  }

  // ---------- Time-indexed sources ----------
  function latestAt(list, time, key) {
    let found = null;
    for (const item of list) { if (key(item) <= time) found = item; else break; }
    return found;
  }

  // Pose state for one UAV at a time. Freshness uses the same simulation clock as the selected time.
  function poseAt(sim, uav, time) {
    const samples = sim.poses[uav] || [];
    if (!samples.length) return {status: 'not recorded', sample: null};
    const sample = latestAt(samples, time, (s) => s.acquired.seconds);
    if (!sample) return {status: 'not received yet', sample: null};
    const comparable = sample.acquired.clock_id === sim.clock.id;
    const age = comparable ? time - sample.acquired.seconds : null;
    const stale = age !== null && sim.poseStaleAfter !== null && age > sim.poseStaleAfter;
    if (!sample.shared) return {status: 'shared pose unavailable', sample, age, stale};
    if (sample.shared.frame !== sim.mapFrame) return {status: `pose in ${sample.shared.frame}, not ${sim.mapFrame}`, sample, age, stale, wrongFrame: true};
    return {status: stale ? 'stale' : 'current', sample, age, stale};
  }

  function cloudAt(sim, time) { return sim.geometry ? latestAt(sim.geometry.clouds, time, (c) => c.stamp.seconds) : null; }
  function gridAt(sim, time) { return sim.geometry ? latestAt(sim.geometry.grids, time, (g) => g.stamp.seconds) : null; }
  function pathsAt(sim, time) {
    if (!sim.geometry) return [];
    const latest = new Map();
    for (const path of sim.geometry.paths) { if (path.stamp.seconds <= time) latest.set(path.uav, path); }
    return [...latest.values()].map((path) => Object.assign({}, path, {points: path.points.filter((p) => p[0] <= time)}));
  }

  // Camera state for one camera at a time. The nearest earlier frame is used; its own time is shown.
  function frameAt(camera, sim, time) {
    if (!camera) return {status: 'unavailable', frame: null};
    if (!camera.recorded || !camera.frames.length) return {status: 'not recorded', frame: null};
    const frame = latestAt(camera.frames, time, (f) => f.acquired.seconds);
    if (!frame) return {status: 'waiting for first frame', frame: null};
    const comparable = frame.acquired.clock_id === sim.clock.id;
    const age = comparable ? time - frame.acquired.seconds : null;
    const stale = age !== null && camera.staleAfter !== null && age > camera.staleAfter;
    return {status: stale ? 'stale' : 'receiving', frame, age, stale};
  }

  // Event links that are recorded in the event fields (never inferred from text).
  function eventLinks(event) {
    const links = [];
    for (const [field, kind] of [['uav', 'uav'], ['source', 'uav'], ['verifier', 'uav'], ['reporter', 'uav'], ['task', 'task'],
      ['attempt', 'attempt'], ['risk', 'risk'], ['incident', 'incident'], ['candidate', 'target']]) {
      if (typeof event[field] === 'string' && event[field]) links.push({kind, id: event[field], field});
    }
    return links;
  }

  function eventSummary(event) {
    const parts = [event.event.replace(/_/g, ' ')];
    for (const field of ['uav', 'task', 'role', 'routine', 'candidate', 'risk', 'incident', 'signal', 'status', 'room', 'region', 'reason', 'kind']) {
      if (event[field] !== undefined && event[field] !== null && event[field] !== '' && typeof event[field] !== 'object') {
        parts.push(field === 'reason' ? text(event[field], 160) : text(event[field], 80));
      }
    }
    return parts.join(' · ');
  }

  // Markers for the replay slider: times of restriction, incident and verification events.
  function incidentMarks(sim) {
    const kinds = {risk_opened: 'Restriction', risk_cleared: 'Cleared', incident_opened: 'Incident', contact_lost: 'Contact lost',
      target_verified: 'Verified', mission_closed: 'Closeout', closeout_timed_out: 'Closeout timeout', signal_sent: 'Signal',
      incident_confirmed_downed: 'Downed', mission_completed: 'Closeout', mission_aborted: 'Closeout'};
    return sim.events.filter((e) => kinds[e.event]).slice(0, 200).map((e) => ({t: e.time_s, label: kinds[e.event], event: e.event}));
  }

  const api = {ImportError, readTrace, parseImport, withGeneration, missionAt, poseAt, cloudAt, gridAt, pathsAt, frameAt,
    eventLinks, eventSummary, incidentMarks, strategyDataset, legacyTraceDataset, recordingDataset, PAYLOAD_NAME, LANE_NAMES,
    TERMINAL_PHASES, text};
  root.MCData = api;
  if (typeof module !== 'undefined' && module.exports) module.exports = api;
})(typeof window !== 'undefined' ? window : globalThis);
