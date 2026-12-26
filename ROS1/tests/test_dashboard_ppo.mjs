// Exercise the real PPO Directions renderer, grouping/rounding, transitions, stalls and offline routing.
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import vm from 'node:vm';

const ppoSource = readFileSync(new URL('../package/web/dashboard/ppo.js', import.meta.url), 'utf8');
const workspaceCss = readFileSync(new URL('../package/web/dashboard/workspace.css', import.meta.url), 'utf8');
const workspaceHtml = readFileSync(new URL('../package/web/dashboard/workspace.html', import.meta.url), 'utf8');
const workspaceJs = readFileSync(new URL('../package/web/dashboard/workspace.js', import.meta.url), 'utf8');
const indexHtml = readFileSync(new URL('../package/web/dashboard/index.html', import.meta.url), 'utf8');

class FakeElement {
  constructor(id) {
    this.id = id;
    this.textContent = '';
    this.hidden = false;
    this.dataset = {};
    this.style = {};
    this.attributes = {};
    this._innerHTML = '';
  }
  set innerHTML(html) {
    this._innerHTML = html;
  }
  get innerHTML() {
    return this._innerHTML;
  }
  setAttribute(name, value) {
    this.attributes[name] = String(value);
  }
}

const elements = new Map();
function getEl(id) {
  if (!elements.has(id)) elements.set(id, new FakeElement(id));
  return elements.get(id);
}

let now = 0;
let receive;
let connection;
let tick;

const runnable = ppoSource
  .replace("import {$, planners} from './ui.js';\n", '')
  .replace("import {connect} from './connection.js';\n", '')
  .replace(/export function /g, 'function ');

const context = vm.createContext({
  $: getEl,
  planners: {astar: 'A*', dstar_lite: 'D* Lite', heuristic: 'Heuristic', ppo: 'PPO'},
  connect(onState, onConnection) {
    receive = onState;
    connection = onConnection;
  },
  performance: {now: () => now},
  setInterval(cb) {
    tick = cb;
  },
});

vm.runInContext(runnable + '\nppoDirections();', context);

// 1. Verify grouping and largest-remainder rounding with deterministic tie order.
assert.deepEqual(
  Array.from(context.groupSliceProbs([0.125, 0.125, 0.5, 0.15, 0.1]).map(v => Number(v.toFixed(6)))),
  [0.25, 0.5, 0.25],
);
assert.equal(context.groupSliceProbs([0.5, 0, 0, 0, 0]), null);
assert.equal(context.groupSliceProbs([0.2, 0.2, 0.2, 0.2]), null);
assert.equal(context.groupSliceProbs([Number.NaN, 0, 0.5, 0.5, 0]), null);

const equalRounded = Array.from(context.roundPercentages([1 / 3, 1 / 3, 1 / 3]));
assert.deepEqual(equalRounded, [33, 34, 33]);
assert.equal(equalRounded.reduce((a, b) => a + b, 0), 100);

const smallTie = Array.from(context.roundPercentages([0.004, 0.992, 0.004]));
assert.deepEqual(smallTie, [1, 99, 0]);
assert.equal(smallTie.reduce((a, b) => a + b, 0), 100);

const text = id => getEl(id).textContent;
const pcts = () => [text('ppo-pct-left'), text('ppo-pct-straight'), text('ppo-pct-right')];

// 2. Initial connecting, missing/absent data states, and layout geometry.
assert.equal(text('ppo-connection'), 'Connecting');
assert.deepEqual(pcts(), ['—', '—', '—']);
assert.equal(getEl('ppo-wait-banner').hidden, true);
const renderedHtml = getEl('content').innerHTML;
assert.doesNotMatch(renderedHtml, /ppo-cone|ppo-note/);
assert.doesNotMatch(workspaceCss, /\.ppo-cone|\.ppo-note/);
assert.doesNotMatch(renderedHtml, /Sharp Left|Slight Left|Sharp Right|Slight Right/);

const viewBoxMatch = renderedHtml.match(/id="ppo-svg"[^>]*viewBox="0 0 (\d+) (\d+)"/);
assert.ok(viewBoxMatch, 'Expected viewBox on #ppo-svg');
const [svgWidth, svgHeight] = [Number(viewBoxMatch[1]), Number(viewBoxMatch[2])];
const droneMatch = renderedHtml.match(/id="ppo-drone"[^>]*transform="translate\((\d+) (\d+)\)"/);
assert.ok(droneMatch, 'Expected centered translate on #ppo-drone');
const [droneX, droneY] = [Number(droneMatch[1]), Number(droneMatch[2])];
assert.equal(droneX, svgWidth / 2);
assert.ok(droneY > svgHeight / 2 && droneY < svgHeight);

function parseArrowPath(id) {
  const match = renderedHtml.match(
    new RegExp(`id="${id}"[^>]*d="M(\\d+) (\\d+) L(\\d+) (\\d+) M(\\d+) (\\d+) L(\\d+) (\\d+) L(\\d+) (\\d+)"`),
  );
  assert.ok(match, `Expected straight-segment arrow path on #${id}`);
  return {
    tailX: Number(match[1]),
    tailY: Number(match[2]),
    shaftEndX: Number(match[3]),
    shaftEndY: Number(match[4]),
    tipX: Number(match[7]),
    tipY: Number(match[8]),
  };
}

const leftArrow = parseArrowPath('ppo-arrow-left');
assert.equal(leftArrow.tailY, droneY);
assert.equal(leftArrow.shaftEndY, droneY);
assert.equal(leftArrow.tipY, droneY);
assert.ok(leftArrow.tailX < droneX && leftArrow.tipX < leftArrow.tailX);

const rightArrow = parseArrowPath('ppo-arrow-right');
assert.equal(rightArrow.tailY, droneY);
assert.equal(rightArrow.shaftEndY, droneY);
assert.equal(rightArrow.tipY, droneY);
assert.ok(rightArrow.tailX > droneX && rightArrow.tipX > rightArrow.tailX);
assert.equal(droneX - leftArrow.tipX, rightArrow.tipX - droneX);

const straightArrow = parseArrowPath('ppo-arrow-straight');
assert.equal(straightArrow.tailX, droneX);
assert.equal(straightArrow.shaftEndX, droneX);
assert.equal(straightArrow.tipX, droneX);
assert.ok(straightArrow.tailY < droneY && straightArrow.tipY < straightArrow.tailY);

const leftPctMatch = renderedHtml.match(/id="ppo-pct-left" x="(\d+)" y="(\d+)" text-anchor="end"/);
const straightPctMatch = renderedHtml.match(/id="ppo-pct-straight" x="(\d+)" y="(\d+)" text-anchor="start"/);
const rightPctMatch = renderedHtml.match(/id="ppo-pct-right" x="(\d+)" y="(\d+)" text-anchor="start"/);
assert.ok(leftPctMatch && Number(leftPctMatch[1]) < leftArrow.tipX);
assert.ok(Math.abs(Number(leftPctMatch[2]) - droneY) <= 20);
assert.ok(rightPctMatch && Number(rightPctMatch[1]) > rightArrow.tipX);
assert.ok(Math.abs(Number(rightPctMatch[2]) - droneY) <= 20);
assert.ok(straightPctMatch && Number(straightPctMatch[1]) > droneX);
assert.ok(Number(straightPctMatch[2]) > straightArrow.tipY && Number(straightPctMatch[2]) < straightArrow.tailY);

connection('Connected', true);
receive({trial: null, position: null, stale: true});
assert.equal(text('ppo-stage-title'), 'Waiting for drone telemetry');
assert.deepEqual(pcts(), ['—', '—', '—']);

const base = {
  trial: ['session', 0],
  position: [34, 55, 3],
  stale: false,
  workflow: {algorithm: 'ppo', stage: 'NAVIGATING', age_s: 0.1, terminal: false},
};

// Absent ppo_visual field stays compatible.
receive(base);
assert.equal(text('ppo-stage-title'), 'Waiting for PPO data');
assert.deepEqual(pcts(), ['—', '—', '—']);

// Non-PPO planner reports honestly.
receive({...base, workflow: {...base.workflow, algorithm: 'astar'}});
assert.match(text('ppo-stage-title'), /A\*/);
assert.deepEqual(pcts(), ['—', '—', '—']);

// 3. One-sided and symmetric live distributions + unrounded emphasis.
receive({
  ...base,
  ppo_visual: {
    active: true,
    wait: false,
    stale: false,
    reason: 'MOVING',
    slice_probs: [0.65, 0.35, 0.0, 0.0, 0.0],
  },
});
assert.deepEqual(pcts(), ['100%', '0%', '0%']);
assert.equal(getEl('ppo-wait-banner').hidden, true);
assert.ok(Number(getEl('ppo-arrow-left').style.strokeWidth) > Number(getEl('ppo-arrow-right').style.strokeWidth));
assert.ok(Number(getEl('ppo-bar-left').attributes.width) > 90);
assert.equal(getEl('ppo-bar-right').attributes.width, '0.00');

receive({
  ...base,
  ppo_visual: {
    active: true,
    wait: false,
    stale: false,
    reason: 'MOVING',
    slice_probs: [0.0, 0.0, 0.0, 0.25, 0.75],
  },
});
assert.deepEqual(pcts(), ['0%', '0%', '100%']);

receive({
  ...base,
  ppo_visual: {
    active: true,
    wait: false,
    stale: false,
    reason: 'MOVING',
    slice_probs: [0.1, 0.234, 0.334, 0.2, 0.132],
  },
});
assert.deepEqual(pcts(), ['33%', '34%', '33%']);

// 4. Wait <-> Move transitions.
receive({
  ...base,
  ppo_visual: {
    active: true,
    wait: true,
    stale: false,
    reason: 'ppo_wait',
    slice_probs: null,
    move_prob: 0.2,
    wait_prob: 0.8,
  },
});
assert.equal(getEl('ppo-wait-banner').hidden, false);
assert.equal(text('ppo-wait-banner'), 'WAIT');
assert.deepEqual(pcts(), ['—', '—', '—']);
assert.equal(getEl('ppo-bar-left').attributes.width, '0');

receive({
  ...base,
  ppo_visual: {
    active: true,
    wait: false,
    stale: false,
    reason: 'MOVING',
    slice_probs: [0.1, 0.1, 0.6, 0.1, 0.1],
  },
});
assert.equal(getEl('ppo-wait-banner').hidden, true);
assert.deepEqual(pcts(), ['20%', '60%', '20%']);

// 5. Inactive and terminal states clear percentages cleanly.
receive({
  ...base,
  ppo_visual: {active: false, wait: false, stale: false, reason: 'awaiting_confirmed_stop', slice_probs: null},
});
assert.equal(text('ppo-stage-title'), 'Paused · awaiting confirmed stop');
assert.deepEqual(pcts(), ['—', '—', '—']);

receive({
  ...base,
  ppo_visual: {active: false, wait: false, stale: false, reason: 'ppo_wait', slice_probs: null},
});
assert.equal(text('ppo-stage-title'), 'Paused · intentional wait');
assert.equal(getEl('ppo-wait-banner').hidden, true);
assert.deepEqual(pcts(), ['—', '—', '—']);

receive({
  ...base,
  ppo_visual: {active: true, wait: false, stale: false, reason: 'MOVING', slice_probs: [0.2, 0.2, 0.2, 0.2, 0.2]},
});
assert.deepEqual(pcts(), ['40%', '20%', '40%']);

// 6. Silent feed stall (> 0.5 s without snapshot) expires locally.
now = 501;
tick();
assert.equal(text('ppo-connection'), 'Feed interrupted');
assert.deepEqual(pcts(), ['—', '—', '—']);
assert.equal(getEl('ppo-wait-banner').hidden, true);

// Recovery on fresh snapshot.
now = 600;
connection('Connected', true);
receive({
  ...base,
  ppo_visual: {active: true, wait: false, stale: false, reason: 'MOVING', slice_probs: [0.15, 0.15, 0.4, 0.15, 0.15]},
});
assert.equal(text('ppo-connection'), 'Connected');
assert.deepEqual(pcts(), ['30%', '40%', '30%']);

// 7. Disconnection and trial reset clear percentages.
connection('Disconnected · reconnecting', false);
assert.equal(text('ppo-connection'), 'Disconnected');
assert.deepEqual(pcts(), ['—', '—', '—']);

connection('Connected', true);
receive({...base, trial: ['session', 1], ppo_visual: null});
assert.equal(text('ppo-stage-title'), 'Waiting for PPO data');
assert.deepEqual(pcts(), ['—', '—', '—']);

// 8. Verify navigation links, asset versioning, and port 10003 live-only handoff.
assert.ok(indexHtml.includes('<a href="/ppo">PPO Directions</a>'));
assert.ok(workspaceHtml.includes('<a href="/ppo">PPO Directions</a>'));
const assetVersion = workspaceHtml.match(/workspace\.js\?v=([^"\s]+)/)?.[1];
assert.ok(assetVersion);
assert.ok(workspaceJs.includes(`./ppo.js?v=${assetVersion}`));
assert.ok(workspaceJs.includes("'/ppo'") && workspaceJs.includes("http://127.0.0.1:10002/ppo"));

console.log('PPO Directions rendering, rounding, Wait/Move, stalls, resets and routing checks passed');
