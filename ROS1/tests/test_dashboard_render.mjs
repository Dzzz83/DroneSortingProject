// Drive the actual monitor with a simulated WebSocket, including silent stalls.
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import vm from 'node:vm';

const source = readFileSync(new URL('../package/web/dashboard/app.js', import.meta.url), 'utf8');
const elements = new Map();
function element(id) {
  if (!elements.has(id)) elements.set(id, {textContent: '', dataset: {}});
  return elements.get(id);
}
let now = 0, receive, connection, tick, map;
const context = vm.createContext({
  document: {getElementById: element},
  performance: {now: () => now},
  fetch: async () => ({ok: true, json: async () => ({})}),
  CourseMap: class { update(state) { map = state; } },
  connect(onState, onConnection) {
    receive = onState;
    connection = onConnection;
  },
  setInterval(callback) { tick = callback; },
});
await vm.runInContext(source.slice(source.indexOf('const byId')), context);
const text = id => element(id).textContent;
const run = {algorithm: 'dstar_lite', stage: 'NAVIGATING', age_s: .1,
  navigation_elapsed_wall_s: 73, reason: 'waiting_for_queue'};
const base = {
  trial: ['session', 0], trail: [[[34, 55, 3]]], position: [34, 55, 3],
  motion: 'moving', speed_mps: .6, warnings: [], distance_m: 5,
  distance_to_destination_m: 64.5, physical: {package_attached: true}, workflow: run,
};
connection('Disconnected · reconnecting', false);
assert.equal(text('motion'), 'No live data');
connection('Connected', true);
receive({trial: null, position: null, stale: true, warnings: [], trail: []});
assert.equal(text('motion'), 'Waiting for drone');
for (const [algorithm, label] of Object.entries({astar: 'A*', dstar_lite: 'D* Lite', heuristic: 'Heuristic', ppo: 'PPO', transformer: 'Transformer'})) {
  receive({...base, workflow: {...run, algorithm}});
  assert.equal(text('algorithm'), label);
  assert.equal(text('motion'), 'Moving');
  assert.equal(text('navigation-time'), '01:13');
  assert.equal(text('package'), 'Attached');
  assert.equal(text('remaining'), '64.5');
}
receive({...base, motion: 'stationary', speed_mps: 0, physical: null});
assert.equal(text('motion'), 'Paused');
assert.equal(text('package'), 'Unknown');
receive({...base, workflow: {...run, age_s: .6}});
assert.equal(text('navigation-time'), '—:—');
receive({...base, stale: true});
assert.equal(text('motion'), 'Updates delayed');
receive(base);
now = 501;
tick();
assert.equal(text('connection'), 'Feed interrupted');
assert.equal(text('motion'), 'No live data');
connection('Connected', true);
assert.equal(map.position, null);
assert.equal(map.trail, base.trail);
assert.equal(element('summary').hidden, true);
for (const [stage, label] of [['FAILED', 'Flight failed'], ['ARRIVED', 'Arrived at goal']]) {
  receive({...base, workflow: {...run, stage, terminal: true, final_distance_m: 5}});
  assert.equal(text('motion'), label);
  if (stage === 'ARRIVED') {
    assert.equal(text('speed'), '—');
    assert.equal(map.heading_deg, null);
    receive({...base, speed_mps: 0, workflow: {...run, stage, terminal: true, final_distance_m: 5}});
    assert.equal(text('speed'), '0.00');
  }
  assert.equal(element('summary').hidden, true);
  connection('Disconnected', false);
  assert.equal(text('motion'), 'No live data');
  assert.equal(text('package'), 'Unknown');
  for (const id of ['altitude', 'distance', 'speed', 'remaining', 'algorithm']) assert.equal(text(id), '—');
  assert.equal(element('summary').hidden, false);
  assert.equal(text('result'), label);
  assert.equal(text('result-details'), 'D* Lite · 01:13 · 5.0 m');
  connection('Connected', true);
  receive({...base, trial: ['session', 1], workflow: null, physical: null, distance_m: 0});
  assert.equal(element('summary').hidden, true);
  assert.equal(text('algorithm'), '—');
}
console.log('Dashboard rendering and reconnect checks passed');
