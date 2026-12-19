// Exercise the real renderer without starting a browser, server or mission.
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import vm from 'node:vm';

const source = readFileSync(new URL('../package/web/dashboard/app.js', import.meta.url), 'utf8');
const renderer = source.slice(source.indexOf('const byId='), source.indexOf('async function start()'));
const elements = new Map();
const context = vm.createContext({
  performance,
  document: {getElementById(id) {
    if (!elements.has(id)) elements.set(id, {textContent: '', dataset: {}, classList: {toggle() {}}});
    return elements.get(id);
  }},
});
vm.runInContext(renderer, context);

const base = {
  trial: ['session', 0], position: [34, 55, 3], stale: false, motion: 'stationary',
  warnings: [], distance_m: 2, distance_partial: true, heading_deg: null,
  vertical_speed_mps: null, source_age_s: 0,
};
for (const [mode, stage, missionReason, plannerReason, expected] of [
  ['heuristic', 'TRAVEL_TO_DROPOFF', null, 'old_depth_hold', 'Heuristic avoidance · depth planner diagnostics unavailable.'],
  ['heuristic', 'FAILED', 'contact_detected', 'old_depth_hold', 'Contact detected'],
  ['depth', 'TRAVEL_TO_DROPOFF', null, 'start_envelope_not_observed_free', 'Start envelope not observed free'],
  ['depth', 'FAILED', 'lost_locked_package', 'depth_hold', 'Lost locked package'],
  [null, 'FAILED', null, 'depth_hold', 'Depth hold'],
]) {
  context.state = {...base, workflow: {
    avoidance_mode: mode, workflow: 'delivery', stage, phase: stage, reason: missionReason,
    elapsed_wall_s: 12, navigation_elapsed_wall_s: 3,
  }, diagnostic: {reason: plannerReason}};
  vm.runInContext('render(state)', context);
  assert.equal(elements.get('reason').textContent, expected);
  assert.equal(elements.get('trial').textContent,
    'Trial 0' + (mode ? ' · ' + mode[0].toUpperCase() + mode.slice(1) : ''));
  assert.equal(elements.get('distance-note').textContent, 'm · partial observation');
  assert.equal(elements.get('navigation-time').textContent, '00:03');
}
console.log('Passed 5 dashboard rendering cases');
