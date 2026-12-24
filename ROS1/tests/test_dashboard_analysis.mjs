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

// Exercise the real renderer: updates must retain chart and disclosure nodes.
// The browser check covers layout/scroll; this small DOM covers node ownership.
class Node {
  constructor(tag) { this.tag = tag; this.children = []; this.parentNode = null; this.hidden = false; }
  append(...children) {
    for (const child of children) {
      this.children.push(child);
      if (child instanceof Node) child.parentNode = this;
    }
  }
  replaceChildren(...children) {
    for (const child of this.children) if (child instanceof Node) child.parentNode = null;
    this.children = [];
    this.append(...children);
  }
  querySelector(tag) { return descendants(this).find(node => node.tag === tag); }
  setAttribute(name, value) { this[name] = value; }
  get clientWidth() { return 600; }
  getContext() {
    return {scale() {}, fillText() {}, fillRect() {}, beginPath() {}, moveTo() {}, lineTo() {}, stroke() {}};
  }
}
function descendants(node) {
  return node.children.filter(child => child instanceof Node)
    .flatMap(child => [child, ...descendants(child)]);
}
function makeNode(tag, ...children) {
  const node = new Node(tag);
  node.append(...children);
  return node;
}
const target = new Node('div');
const renderer = vm.createContext({
  $: id => id === 'analysis' ? target : descendants(target).find(node => node.id === id),
  element: makeNode,
  details: (label, data) => makeNode('details', makeNode('summary', label), makeNode('pre', JSON.stringify(data))),
  fmt: value => Number.isFinite(value) ? value.toFixed(2) : '—',
});
vm.runInContext(source.slice(source.indexOf('function plot'), source.indexOf('export function liveAnalysis'))
  .replace('export function', 'function'), renderer);
const sample = {t_s:0, speed_m_s:1.2, planning_total_s:.1, distance_m:1, goal_error_m:10, turns:0};
const data = {samples:[sample], events:[], motion:{distance_m:1, significant_turns:0},
  coverage:{partial:false, issues:[], gap_threshold_s:.5}};
renderer.renderAnalysis(data, true);
const split = target.children[0];
const canvases = descendants(target).filter(node => node.tag === 'canvas');
const disclosure = descendants(target).find(node => node.id === 'events');
const summary = disclosure.querySelector('summary');
disclosure.open = true;
// A focused summary remains the same mounted node across telemetry updates.
renderer.renderAnalysis({...data, samples:[sample, {...sample, t_s:.5, ppo_forward_m:2}],
  events:[{kind:'wait', start_s:0, end_s:.5, reason:'blocked'}]}, true);
assert.equal(target.children[0], split);
assert.deepEqual(descendants(target).filter(node => node.tag === 'canvas'), canvases);
assert.equal(disclosure.parentNode.parentNode, split);
assert.equal(disclosure.querySelector('summary'), summary);
assert.equal(disclosure.open, true);
assert.match(disclosure.querySelector('pre').textContent, /blocked/);
assert.match(canvases[0]['aria-label'], /latest 1.20/);
// Missing measurements, then restored data, keep the original canvas mounted.
renderer.renderAnalysis({...data, samples:[{...sample, speed_m_s:null}]}, true);
assert.equal(canvases[0].hidden, true);
renderer.renderAnalysis(data, true);
assert.equal(canvases[0].hidden, false);
// Expired saved detail remains supported; trial reset creates a fresh view.
renderer.renderAnalysis({...data, samples:null, events:null}, false);
assert.equal(descendants(target).find(node => node.id === 'events').hidden, true);
target.replaceChildren();
renderer.renderAnalysis(data, true);
assert.notEqual(target.children[0], split);
assert.equal(descendants(target).find(node => node.id === 'events').open, undefined);
console.log('Analysis retains charts and event controls across updates, missing data and resets');

// Version the module entry and dependency together: a cached module otherwise
// keeps the old renderer even when the server has the new source on disk.
const workspaceHtml = readFileSync(new URL('../package/web/dashboard/workspace.html', import.meta.url), 'utf8');
const workspaceModule = readFileSync(new URL('../package/web/dashboard/workspace.js', import.meta.url), 'utf8');
const assetVersion = workspaceHtml.match(/workspace\.js\?v=([^"\s]+)/)?.[1];
assert.ok(assetVersion, 'Workspace module needs an explicit asset version');
assert.ok(workspaceModule.includes(`./analysis.js?v=${assetVersion}`));
assert.ok(workspaceHtml.includes(`/assets/workspace.css?v=${assetVersion}`));
console.log('Analysis module and stylesheet cache versions match the workspace entry');
