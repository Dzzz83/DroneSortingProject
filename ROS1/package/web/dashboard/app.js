import {connect} from './connection.js';
import {CourseMap} from './map.js?v=course-atlas-4';

const byId = id => document.getElementById(id);
const put = (id, value) => { byId(id).textContent = value; };
const value = (number, digits = 1) => Number.isFinite(number) ? number.toFixed(digits) : '—';
const algorithms = {astar: 'A*', dstar_lite: 'D* Lite', heuristic: 'Heuristic', ppo: 'PPO', transformer: 'Transformer'};
let latest, map, lastMessage, lastResult;
let connected = false;
const renderDurations = [];

function duration(seconds) {
  if (!Number.isFinite(seconds)) return '—:—';
  const whole = Math.floor(seconds);
  return [Math.floor(whole / 60), whole % 60].map(n => String(n).padStart(2, '0')).join(':');
}

function outcome(run) {
  if (run.stage === 'FAILED') return 'Flight failed';
  if (run.stage === 'ARRIVED') return 'Arrived at goal';
  return run.delivery_confirmed ? 'Delivery confirmed' : 'Flight complete';
}

function status(state, run) {
  if (!connected) return 'No live data';
  if (!state.position) return 'Waiting for drone';
  if (state.stale) return 'Updates delayed';
  if (run?.terminal) return outcome(run);
  if (state.motion === 'moving') return 'Moving';
  if (state.motion === 'stationary' && state.distance_m > 0) return 'Paused';
  return 'Waiting to start';
}

function render(state) {
  const started = performance.now();
  const live = connected && !state.stale && Boolean(state.position);
  const run = state.workflow;
  const current = live && (run?.terminal || run?.age_s <= .5) ? run : null;
  const physical = live && state.physical;
  const motion = status(state, current);
  put('motion', motion);
  byId('status-mark').className = motion === 'Moving' || motion === 'Arrived at goal' ? 'active'
    : motion === 'Flight failed' || motion === 'Updates delayed' ? 'alert' : '';
  put('algorithm', algorithms[current?.algorithm] ?? '—');
  put('package', physical ? (physical.package_attached ? 'Attached' : 'Detached') : 'Unknown');
  byId('contact').hidden = !physical?.collision_observed;
  put('navigation-time', duration(current?.navigation_elapsed_wall_s));
  // The rolling speed and heading briefly include travel before the confirmed stop.
  const settling = current?.stage === 'ARRIVED' && state.speed_mps > 0;
  put('speed', live && !settling ? value(state.speed_mps, 2) : '—');
  put('distance', live ? value(state.distance_m) : '—');
  put('altitude', live ? value(state.position[2]) : '—');
  put('remaining', current ? value(state.distance_to_destination_m) : '—');
  byId('partial').hidden = !live || !state.distance_partial;

  // Retain only a terminal result across a transport outage or an empty service restart.
  if (state.trial && connected) {
    lastResult = run?.terminal ? run : null;
  }
  byId('summary').hidden = !lastResult || live;
  if (lastResult) {
    put('result', outcome(lastResult));
    put('result-details', [algorithms[lastResult.algorithm], duration(lastResult.navigation_elapsed_wall_s),
      value(lastResult.final_distance_m) + (lastResult.distance_partial ? ' m observed (partial)' : ' m')]
      .filter(Boolean).join(' · '));
  }

  put('trial', state.trial ? 'Trial ' + state.trial[1] : 'No trial');
  put('source-age', connected && Number.isFinite(state.source_age_s) ? 'Telemetry age ' + value(state.source_age_s, 2) + ' s' : '');
  put('position', live ? 'X ' + value(state.position[0]) + '  Y ' + value(state.position[1]) + '  Z ' + value(state.position[2]) + ' m' : '');
  put('reason', live ? current?.reason || state.diagnostic?.reason || '' : '');
  put('warnings', [...state.warnings, state.history_omitted ? 'Older trail segments omitted.' : ''].join(' '));
  put('map-state', live ? 'Live position' : state.trail.length ? 'Last observed trail' : 'Waiting for position');
  const mapState = live ? state : {...state, position: null, workflow: null, stale: true};
  map?.update(settling ? {...mapState, heading_deg: null} : mapState);

  // Bounded DOM/SVG timing for dashboard QA, excluding browser paint.
  renderDurations.push(performance.now() - started);
  if (renderDurations.length > 128) renderDurations.shift();
  const sorted = renderDurations.slice().sort((a, b) => a - b);
  byId('course-map').dataset.updateP95Ms = sorted[Math.floor(.95 * (sorted.length - 1))].toFixed(3);
}

async function start() {
  const response = await fetch('/api/course');
  if (!response.ok) throw new Error('Course map unavailable');
  map = new CourseMap(byId('course-map'), await response.json());
  connect(state => {
    latest = state;
    lastMessage = performance.now();
    render(state);
  }, (label, online) => {
    connected = online;
    const connecting = label === 'Connecting' && !latest;
    put('connection', online ? 'Connected' : connecting ? 'Connecting' : 'Disconnected');
    byId('connection').className = online ? 'badge live' : 'badge lost';
    if (!online && latest) render(latest);
    if (!online && !latest && !connecting) put('motion', 'No live data');
  });
  setInterval(() => {
    if (!latest) return;
    const delay = performance.now() - lastMessage;
    if (delay > 500 && connected) {
      connected = false;
      put('connection', 'Feed interrupted');
      byId('connection').className = 'badge lost';
      render(latest);
    }
  }, 100);
}

byId('fullscreen').onclick = async () => {
  try {
    if (document.fullscreenElement) await document.exitFullscreen();
    else await document.documentElement.requestFullscreen();
    put('feed', 'Read-only monitor');
  } catch {
    put('feed', 'Full screen unavailable in this browser');
  }
};
start().catch(error => {
  put('connection', 'Unavailable');
  put('map-state', error.message);
  byId('connection').className = 'badge lost';
});
