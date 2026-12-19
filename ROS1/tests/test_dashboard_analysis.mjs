// Drive the live analysis window independently of the canvas and ROS clocks.
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import vm from 'node:vm';

const source = readFileSync(new URL('../package/web/dashboard/analysis.js', import.meta.url), 'utf8');
let now = 0, receive, record;
const nodes = new Map();
function element(id) {
  if (!nodes.has(id)) nodes.set(id, {replaceChildren() { record = null; }});
  return nodes.get(id);
}
const context = vm.createContext({
  $: element, performance: {now: () => now}, planners: {ppo: 'PPO'},
  connect(onState) { receive = onState; },
  renderAnalysis(data) { record = data; },
  fmt: String,
});
vm.runInContext(source.slice(source.indexOf('export function liveAnalysis'))
  .replace('export function', 'function') + '\nliveAnalysis();', context);

const base = {
  service_id: 'one', trial: ['session', 0], warnings: [], motion: 'moving',
  diagnostic: {speed_limit: .6, planning_total_s: .1}, speed_mps: .6,
  heading_deg: 359, ppo_forward_m: 1.25, workflow: {algorithm: 'ppo', stage: 'NAVIGATING'},
};
receive(base);
assert.equal(record.samples[0].ppo_forward_m, 1.25);
now = 250;
receive({...base, heading_deg: 1});
now = 500;
receive({...base, heading_deg: 6, motion: 'stationary'});
assert.equal(record.motion.significant_turns, 1);
now = 750;
receive({...base, motion: 'stationary', heading_deg: null});
now = 1000;
receive({...base, stale: true});
assert.equal(record.samples.length, 4);
now = 1700;
receive({...base, heading_deg: 180, diagnostic: null, ppo_forward_m: null});
assert.equal(record.events[1].kind, 'gap');
assert.equal(record.motion.stationary_s, .25);
assert.equal(record.motion.significant_turns, 1);
assert.equal(record.coverage.partial, true);
assert.equal(record.samples.at(-1).planning_total_s, undefined);
assert.equal(record.samples.at(-1).ppo_forward_m, null);
now = 1800;
receive({...base, workflow: {...base.workflow, terminal: true, stage: 'ARRIVED'}});
assert.equal(record.samples.at(-1).speed_m_s, null);
now = 2300;
receive(base);
assert.equal(record.samples.length, 6);
receive({...base, trial: ['session', 1]});
assert.equal(record.samples.length, 1);
assert.equal(record.events.length, 0);
assert.equal(record.motion.significant_turns, 0);
now = 304000;
receive(base);
assert.equal(record.samples.length, 1);
console.log('Analysis timing, gaps, turns, waits, PPO travel and reset passed');
