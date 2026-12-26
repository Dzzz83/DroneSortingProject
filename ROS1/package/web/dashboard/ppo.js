import {$, planners} from './ui.js';
import {connect} from './connection.js';

const TIE_PRIORITY = [1, 0, 2]; // STRAIGHT, LEFT, RIGHT for symmetric ties
const DIRECTIONS = ['left', 'straight', 'right'];
const MIN_STROKE_PX = 2.5;
const MAX_EXTRA_STROKE_PX = 10.5;
const BAR_TRACK_WIDTH = 96;

export function groupSliceProbs(sliceProbs) {
  if (!Array.isArray(sliceProbs) || sliceProbs.length !== 5) return null;
  if (!sliceProbs.every(value => Number.isFinite(value) && value >= 0 && value <= 1)) return null;
  const left = sliceProbs[0] + sliceProbs[1];
  const straight = sliceProbs[2];
  const right = sliceProbs[3] + sliceProbs[4];
  const total = left + straight + right;
  if (!Number.isFinite(total) || Math.abs(total - 1) > 1e-4) return null;
  return [left / total, straight / total, right / total];
}

export function roundPercentages(probs) {
  const scaled = probs.map(p => Math.max(0, p) * 100);
  const floors = scaled.map(v => Math.floor(v + 1e-12));
  let remaining = 100 - floors.reduce((a, b) => a + b, 0);
  if (remaining < 0) {
    const excess = -remaining;
    const peakIndex = floors.indexOf(Math.max(...floors));
    floors[peakIndex] -= excess;
    remaining = 0;
  }
  const ranked = scaled
    .map((value, index) => ({index, rem: Math.max(0, value - floors[index])}))
    .sort((a, b) => {
      const diff = b.rem - a.rem;
      if (Math.abs(diff) > 1e-9) return diff;
      return TIE_PRIORITY.indexOf(a.index) - TIE_PRIORITY.indexOf(b.index);
    });
  const result = floors.slice();
  for (let i = 0; i < remaining; i += 1) {
    result[ranked[i].index] += 1;
  }
  return result;
}

function inactiveReasonText(reason) {
  if (reason === 'course_reset') return 'Trial reset';
  if (reason === 'shutdown') return 'Controller stopped';
  if (reason === 'ARRIVED') return 'Arrived at goal';
  if (reason === 'awaiting_confirmed_stop') return 'Paused · awaiting confirmed stop';
  if (reason === 'ppo_wait') return 'Paused · intentional wait';
  if (reason === 'MOVING' || reason === 'waiting_for_queue' || reason === 'waiting_for_plan') {
    return 'Inactive · non-steering segment';
  }
  if (
    reason === 'occupancy_unavailable' ||
    reason === 'course_unavailable' ||
    reason === 'feedback_unavailable' ||
    reason === 'fresh_stopping_sweep_blocked' ||
    reason === 'package_not_attached' ||
    reason === 'course_invalid_or_contact'
  ) {
    return 'Inactive · movement held';
  }
  return 'Inactive · movement paused';
}

function terminalText(stage) {
  if (stage === 'FAILED') return 'Flight failed';
  if (stage === 'ARRIVED') return 'Arrived at goal';
  return 'Flight complete';
}

export function resolvePpoView(state, {connected = false, staleFeed = false, connectionLabel = ''} = {}) {
  const online = Boolean(connected) && !staleFeed;
  if (!online) {
    if (staleFeed) {
      return {
        mode: 'delayed',
        badge: 'Feed interrupted',
        badgeState: 'lost',
        status: 'Updates delayed — no dashboard snapshot for over 0.5 s',
        wait: false,
        rawProbs: null,
        percentages: null,
      };
    }
    const connecting = !state && connectionLabel === 'Connecting';
    return {
      mode: 'inactive',
      badge: connecting ? 'Connecting' : 'Disconnected',
      badgeState: connecting ? 'idle' : 'lost',
      status: connecting ? 'Connecting to live dashboard…' : 'Disconnected from live dashboard',
      wait: false,
      rawProbs: null,
      percentages: null,
    };
  }

  if (!state?.position || !state?.trial) {
    return {
      mode: 'waiting',
      badge: 'Connected',
      badgeState: 'live',
      status: 'Waiting for drone telemetry',
      wait: false,
      rawProbs: null,
      percentages: null,
    };
  }

  if (state.stale) {
    return {
      mode: 'delayed',
      badge: 'Connected',
      badgeState: 'lost',
      status: 'Updates delayed',
      wait: false,
      rawProbs: null,
      percentages: null,
    };
  }

  const run = state.workflow;
  const currentRun = run && (run.terminal || run.age_s <= 0.5) ? run : null;
  if (currentRun?.terminal) {
    return {
      mode: 'inactive',
      badge: 'Connected',
      badgeState: 'live',
      status: terminalText(currentRun.stage),
      wait: false,
      rawProbs: null,
      percentages: null,
    };
  }

  if (currentRun?.algorithm && currentRun.algorithm !== 'ppo') {
    const label = planners[currentRun.algorithm] || currentRun.algorithm;
    return {
      mode: 'inactive',
      badge: 'Connected',
      badgeState: 'live',
      status: `Active planner is ${label} — PPO steering not active`,
      wait: false,
      rawProbs: null,
      percentages: null,
    };
  }

  const ppo = state.ppo_visual;
  if (!ppo) {
    return {
      mode: 'waiting',
      badge: 'Connected',
      badgeState: 'live',
      status: 'Waiting for PPO data',
      wait: false,
      rawProbs: null,
      percentages: null,
    };
  }

  if (ppo.stale) {
    return {
      mode: 'delayed',
      badge: 'Connected',
      badgeState: 'lost',
      status: 'PPO updates delayed',
      wait: false,
      rawProbs: null,
      percentages: null,
    };
  }

  if (ppo.active && (ppo.wait || ppo.reason === 'ppo_wait')) {
    return {
      mode: 'wait',
      badge: 'Connected',
      badgeState: 'live',
      status: 'Intentional policy wait',
      wait: true,
      rawProbs: null,
      percentages: null,
    };
  }

  if (ppo.active) {
    const rawProbs = groupSliceProbs(ppo.slice_probs);
    if (!rawProbs) {
      return {
        mode: 'delayed',
        badge: 'Connected',
        badgeState: 'lost',
        status: 'PPO distribution unavailable',
        wait: false,
        rawProbs: null,
        percentages: null,
      };
    }
    return {
      mode: 'active',
      badge: 'Connected',
      badgeState: 'live',
      status: 'Live PPO steering distribution',
      wait: false,
      rawProbs,
      percentages: roundPercentages(rawProbs),
    };
  }

  return {
    mode: 'inactive',
    badge: 'Connected',
    badgeState: 'live',
    status: inactiveReasonText(ppo.reason),
    wait: false,
    rawProbs: null,
    percentages: null,
  };
}

export function createPpoRenderer() {
  let latest = null;
  let connected = false;
  let connectionLabel = 'Connecting';
  let lastMessage = null;
  let staleFeed = false;

  $('content').innerHTML = `
    <section class="sheet ppo-sheet" aria-labelledby="ppo-stage-title">
      <div class="ppo-header">
        <div class="ppo-status-line" role="status" aria-live="polite">
          <span id="ppo-status-dot" class="ppo-status-dot"></span>
          <h2 id="ppo-stage-title" class="ppo-status-text">Connecting to live dashboard…</h2>
        </div>
        <span id="ppo-connection" class="ppo-badge" role="status">Connecting</span>
      </div>
      <div class="ppo-stage" id="ppo-stage" data-mode="inactive">
        <div id="ppo-wait-banner" class="ppo-wait-banner" role="status" hidden>WAIT</div>
        <svg id="ppo-svg" viewBox="0 0 540 264" role="img" aria-labelledby="ppo-svg-title ppo-svg-desc">
          <title id="ppo-svg-title">PPO next-decision steering distribution</title>
          <desc id="ppo-svg-desc">Fixed upward-facing drone graphic with LEFT, STRAIGHT, and RIGHT steering arrows representing PPO's next-decision steering distribution.</desc>
          <g id="ppo-group-left" class="ppo-dir" data-direction="left">
            <text x="112" y="170" text-anchor="end" class="ppo-dir-label">LEFT</text>
            <text id="ppo-pct-left" x="112" y="204" text-anchor="end" class="ppo-dir-pct">—</text>
            <rect x="16" y="216" width="96" height="8" rx="4" class="ppo-bar-track"/>
            <rect id="ppo-bar-left" x="16" y="216" width="0" height="8" rx="4" class="ppo-bar-fill"/>
            <path id="ppo-arrow-base-left" class="ppo-arrow-base" d="M214 192 L134 192 M148 178 L126 192 L148 206"/>
            <path id="ppo-arrow-left" class="ppo-arrow-weight" d="M214 192 L134 192 M148 178 L126 192 L148 206"/>
          </g>
          <g id="ppo-group-straight" class="ppo-dir" data-direction="straight">
            <text x="300" y="64" text-anchor="start" class="ppo-dir-label">STRAIGHT</text>
            <text id="ppo-pct-straight" x="300" y="98" text-anchor="start" class="ppo-dir-pct">—</text>
            <rect x="300" y="110" width="96" height="8" rx="4" class="ppo-bar-track"/>
            <rect id="ppo-bar-straight" x="300" y="110" width="0" height="8" rx="4" class="ppo-bar-fill"/>
            <path id="ppo-arrow-base-straight" class="ppo-arrow-base" d="M270 136 L270 42 M256 56 L270 34 L284 56"/>
            <path id="ppo-arrow-straight" class="ppo-arrow-weight" d="M270 136 L270 42 M256 56 L270 34 L284 56"/>
          </g>
          <g id="ppo-group-right" class="ppo-dir" data-direction="right">
            <text x="428" y="170" text-anchor="start" class="ppo-dir-label">RIGHT</text>
            <text id="ppo-pct-right" x="428" y="204" text-anchor="start" class="ppo-dir-pct">—</text>
            <rect x="428" y="216" width="96" height="8" rx="4" class="ppo-bar-track"/>
            <rect id="ppo-bar-right" x="428" y="216" width="0" height="8" rx="4" class="ppo-bar-fill"/>
            <path id="ppo-arrow-base-right" class="ppo-arrow-base" d="M326 192 L406 192 M392 178 L414 192 L392 206"/>
            <path id="ppo-arrow-right" class="ppo-arrow-weight" d="M326 192 L406 192 M392 178 L414 192 L392 206"/>
          </g>
          <g id="ppo-drone" class="ppo-drone" transform="translate(270 192)" aria-hidden="true">
            <circle r="44" class="ppo-drone-halo"/>
            <path d="M-20-20 L20 20 M20-20 L-20 20" class="ppo-drone-arm"/>
            <circle cx="-20" cy="-20" r="10" class="ppo-drone-rotor"/>
            <circle cx="20" cy="-20" r="10" class="ppo-drone-rotor"/>
            <circle cx="-20" cy="20" r="10" class="ppo-drone-rotor"/>
            <circle cx="20" cy="20" r="10" class="ppo-drone-rotor"/>
            <path d="M0-15 L12 0 L0 15 L-12 0 Z" class="ppo-drone-core"/>
            <path d="M0-39 L-8-25 L8-25 Z" class="ppo-drone-nose"/>
          </g>
        </svg>
      </div>
    </section>
  `;

  function applyView() {
    const view = resolvePpoView(latest, {connected, staleFeed, connectionLabel});
    $('ppo-stage-title').textContent = view.status;
    $('ppo-status-dot').dataset.mode = view.mode;
    $('ppo-stage').dataset.mode = view.mode;

    const badge = $('ppo-connection');
    badge.textContent = view.badge;
    badge.dataset.state = view.badgeState;

    const waitBanner = $('ppo-wait-banner');
    waitBanner.hidden = !view.wait;
    if (view.wait) waitBanner.textContent = 'WAIT';

    const active = view.mode === 'active' && Array.isArray(view.percentages) && Array.isArray(view.rawProbs);
    DIRECTIONS.forEach((direction, idx) => {
      const pctNode = $('ppo-pct-' + direction);
      const arrowNode = $('ppo-arrow-' + direction);
      const barNode = $('ppo-bar-' + direction);
      if (active) {
        const raw = view.rawProbs[idx];
        const pct = view.percentages[idx];
        pctNode.textContent = pct + '%';
        arrowNode.style.strokeWidth = (MIN_STROKE_PX + MAX_EXTRA_STROKE_PX * raw).toFixed(2);
        arrowNode.style.opacity = (0.2 + 0.8 * raw).toFixed(3);
        barNode.setAttribute('width', (BAR_TRACK_WIDTH * raw).toFixed(2));
      } else {
        pctNode.textContent = '—';
        arrowNode.style.strokeWidth = String(MIN_STROKE_PX);
        arrowNode.style.opacity = '0';
        barNode.setAttribute('width', '0');
      }
    });

    const svgDesc = $('ppo-svg-desc');
    if (active) {
      svgDesc.textContent = `LEFT ${view.percentages[0]}%, STRAIGHT ${view.percentages[1]}%, RIGHT ${view.percentages[2]}%.`;
    } else if (view.wait) {
      svgDesc.textContent = 'WAIT — intentional policy wait, directional percentages suppressed.';
    } else {
      svgDesc.textContent = view.status + '.';
    }
    return view;
  }

  function onState(state) {
    latest = state;
    lastMessage = performance.now();
    staleFeed = false;
    return applyView();
  }

  function onConnection(label, online) {
    connectionLabel = label;
    connected = Boolean(online);
    if (!connected) {
      return applyView();
    }
    return null;
  }

  function onTick() {
    if (lastMessage === null || !connected) return null;
    if (performance.now() - lastMessage > 500) {
      staleFeed = true;
      connected = false;
      connectionLabel = 'Feed interrupted';
      return applyView();
    }
    return null;
  }

  applyView();
  return {onState, onConnection, onTick, applyView};
}

export function ppoDirections() {
  const renderer = createPpoRenderer();
  connect(renderer.onState, renderer.onConnection);
  setInterval(renderer.onTick, 100);
}
