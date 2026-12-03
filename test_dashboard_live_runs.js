/* Live missions must not reuse another mission's world, map or history. Run with node. */
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');

const window = {MCView: {h() {}}};
let run = 'mission-20261203T034956Z-20f49a';
const calls = [];
const answer = (data) => ({ok: true, status: 200, json: async () => data, text: async () => ''});
const context = {window, console, Date, Map, Set, Math, JSON, Number, String, Infinity,
  setTimeout: () => 1, clearTimeout() {},
  fetch: async (url) => {
    calls.push(url);
    const u = new URL(url, 'http://localhost');
    const target = u.searchParams.get('run') || run;
    if (u.pathname === '/api/live' && !run) return {ok: false, status: 404};
    if (u.pathname === '/api/live') return answer({source: {run, live: true}, state: {
      run_id: run, mission_t: 10, mode: 'explore', octomap_version: 1, cameras: {}, drones: {}}});
    if (u.pathname === '/api/live/world') return answer({id: target});
    if (u.pathname === '/api/live/octomap') return answer({id: target});
    if (u.pathname === '/api/live/explore') return answer({id: target});
    if (u.pathname === '/api/live/frames') return answer([]);
    throw Error(`Unexpected URL: ${url}`);
  }};
vm.runInNewContext(fs.readFileSync('dashboard_live.js', 'utf8'), context);
const live = window.MCLive;
live.mounted = true;
live.applyState = function (state) { this.state = state; this.history.push({t: state.mission_t, run: state.run_id}); };
live.updateCams = function () {};
live.setOctomap = function (data) { this.octo = data; };
(async () => {
  await live.poll();
  assert.equal(live.world.id, run);
  assert.equal(live.octo.id, run);
  assert.equal(live.explored.id, run);
  const first = run;
  live.trails = {drone1: [[99,99]]};
  live.freeCells = {old: 1};
  run = 'mission-20261203T042329Z-739736';
  await live.poll();
  assert.equal(live.world.id, run, 'world must change with the live run');
  assert.equal(live.octo.id, run, 'an identical map version is still a different run');
  assert.equal(live.explored.id, run, 'search map must belong to the new run');
  assert.equal(live.history.some(x => x.run === first), false, 'role history must not mix runs');
  assert.deepEqual(Object.keys(live.trails), []);
  assert.equal(live.freeCells, null);
  assert(calls.some(x => x.includes('/api/live/world?run=')), 'world fetch should be scoped to the run');
  run = null;
  await live.poll();
  assert.equal(live.world, null, 'an unavailable live mission must not show the previous world');
  assert.equal(live.state, null);
  assert.equal(live.octo, null);
  let resolveWorld;
  context.fetch = () => new Promise(resolve => { resolveWorld = resolve; });
  live.liveId = first;
  const late = live.loadWorld('?run=' + first, first);
  live.liveId = 'mission-20261203T042329Z-739736';
  resolveWorld(answer({id: first}));
  await late;
  assert.equal(live.world, null, 'a late world response must not replace the newer mission');
  console.log('Live run change: world, occupancy, coverage, trails and history stay together');
})().catch(e => { console.error(e); process.exitCode = 1; });
