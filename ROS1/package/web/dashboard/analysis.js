import {$, element, details, facts, fmt, planners} from './ui.js';
import {connect} from './connection.js';

function plot(target, label, points, events, threshold) {
  const canvas = element('canvas');
  canvas.className = 'chart';
  target.append(element('h2', label), canvas);
  const values = points.filter(p => Number.isFinite(p[1]));
  if (!values.length) {
    canvas.replaceWith(element('small', 'No measurements available.'));
    return;
  }
  const start = points[0][0], end = points.at(-1)[0];
  const peak = values.reduce((m,p) => Math.max(m,p[1]), 0);
  const max = Math.max(peak, .01);
  const w = Math.max(180, canvas.clientWidth), h = 128;
  canvas.width = w * 2;
  canvas.height = h * 2;
  const ctx = canvas.getContext('2d');
  ctx.scale(2,2);
  const x = t => 52 + (w - 90) * (t - start) / Math.max(.001, end - start);
  const y = v => h - 26 - v / max * (h - 40);
  canvas.setAttribute('aria-label', label + ' · peak ' + fmt(peak) + ' · last observed ' + fmt(values.at(-1)[1]));
  ctx.font = '14px "Source Sans 3", sans-serif';
  ctx.fillStyle = '#586b60';
  for (const v of [0, max / 2, max]) {
    ctx.fillText(fmt(v), 0, y(v) + 4);
    ctx.fillRect(52, y(v), w - 90, .5);
  }
  ctx.textAlign = 'center';
  for (const t of [start, end]) ctx.fillText(fmt(t,1) + ' s', x(t), h - 5);
  for (const e of events) {
    const t = e.start_s ?? e.t_s;
    if (t == null || t > end || (e.end_s ?? t) < start) continue;
    ctx.fillStyle = e.kind === 'gap' ? '#899b94' : e.kind === 'wait' ? '#f1c68b' : '#c84e20';
    ctx.fillRect(x(Math.max(start,t)), 12, Math.max(2, x(Math.min(end,e.end_s ?? t)) - x(Math.max(start,t))), h-38);
  }
  ctx.strokeStyle = '#245dd8';
  ctx.lineWidth = 2;
  ctx.beginPath();
  let previous = null;
  const gaps = events.filter(e => e.kind === 'gap');
  for (const [t, value] of points) {
    if (!Number.isFinite(value)) { previous = null; continue; }
    if (previous == null || t - previous > threshold || gaps.some(g => g.start_s < t && g.end_s > previous)) {
      ctx.moveTo(x(t), y(value));
      ctx.fillStyle = '#245dd8';
      ctx.fillRect(x(t)-1.5,y(value)-1.5,3,3);
    } else ctx.lineTo(x(t), y(value));
    previous = t;
  }
  ctx.stroke();
}

export function renderAnalysis(record, live = false) {
  const {samples, events, motion, coverage} = record;
  const panel = element('div'), summary = element('div');
  const split = element('div', panel, summary);
  split.className = 'split sheet';
  const expanded = $('events')?.open;
  $('analysis').replaceChildren(split);
  panel.append(element('p', live ? 'Wall seconds since opening this feed · latest 5 minutes' :
    'Unity simulation seconds · planning uses cumulative wall time'));
  summary.append(element('h2', 'Coverage'), element('p',
    [samples === null ? 'Graphs expired' : samples.length + ' samples',
      events === null ? 'Events expired' : events.length + ' events',
      coverage.partial ? 'Partial · ' + coverage.issues.join(', ') : live ? 'Observed window' : 'Complete record'].join(' · ')));
  summary.append(facts({'Distance (m)': fmt(motion.distance_m), 'Goal error (m)': fmt(motion.goal_error_m),
    'Elapsed (s)': fmt(motion.elapsed_s), 'Stationary (s)': fmt(motion.stationary_s),
    'Turns ≥ 5°': motion.significant_turns, 'Heading change (°)': fmt(motion.heading_change_deg),
    'Clearance (m)': fmt(record.clearance_m)}));
  summary.append(element('p', '— means unavailable. Exact clearance is unmeasured. Saved turns are totals only.'));
  if (events) {
    const times = details('Event times and reasons', events);
    times.open = Boolean(expanded);
    times.id = 'events';
    summary.append(times);
  }
  if (!samples?.length) return;
  panel.append(element('small','Blue line · measured values. Amber · waits. Orange · events. Grey or breaks · gaps.'));
  for (const [field,label] of [['speed_m_s','Speed (m/s)'], ['planning_total_s','Planning time (s)'],
    ['goal_error_m','Straight-line distance to goal (m)'], ['distance_m','Travelled distance (m)'],
    ...(live ? [['turns','Observed heading changes ≥ 5°']] : [])]) {
    plot(panel, label, samples.map(p => [p.t_s, p[field]]), events || [], coverage.gap_threshold_s);
  }
  if (live && samples.some(p => p.ppo_forward_m != null)) {
    plot(panel, 'PPO forward travel limit at decision (m)',
      samples.map(p => [p.t_s, p.ppo_forward_m]), events, coverage.gap_threshold_s);
  }
  if (events) {
    const waits = events.filter(e => e.kind === 'wait');
    if (waits.length) {
      const intervals = [[samples[0].t_s,0]];
      for (const e of waits) {
        intervals.push([e.start_s,0],[e.start_s,1],[e.end_s,1],[e.end_s,0]);
      }
      intervals.push([samples.at(-1).t_s,0]);
      plot(panel, 'Waits (1 = stationary interval)', intervals, events, Infinity);
    }
    panel.append(element('h2', 'Wait intervals (s)'));
    if (!waits.length) panel.append('No waits recorded in this window.');
    for (const e of waits) panel.append(element('p', fmt(e.start_s) + '–' + fmt(e.end_s) + ' · ' + e.reason));
  }
}

export function liveAnalysis() {
  $('content').innerHTML = '<p id="run"></p><div id="analysis"></div>';
  let trial, first, previous, heading, samples = [], events = [], turns = 0, lastRender = -1;
  connect(state => {
    const identity = JSON.stringify([state.service_id, state.trial]);
    if (trial !== identity) {
      trial = identity;
      first = performance.now();
      samples = []; events = []; turns = 0; lastRender = -1;
      previous = heading = null;
      $('analysis').replaceChildren();
    }
    if (previous?.terminal) return;
    if (state.stale || !state.trial) {
      $('run').textContent = 'Waiting for fresh telemetry. Graphs pause during gaps.';
      return;
    }
    const t = (performance.now() - first) / 1000;
    if (previous && t - previous.t_s > .5) {
      events.push({kind: 'gap', start_s: previous.t_s, end_s: t});
      heading = null;
    }
    if (state.heading_deg != null) {
      if (heading != null && Math.abs((state.heading_deg - heading + 540) % 360 - 180) >= 5) turns++;
      heading = state.heading_deg;
    }
    if (state.motion === 'stationary' && !state.workflow?.terminal) {
      const last = events.at(-1);
      if (last?.kind === 'wait' && last.end_s === previous?.t_s) last.end_s = t;
      else events.push({kind:'wait', start_s:t, end_s:t, reason:state.diagnostic?.reason || 'stationary'});
    }
    previous = {t_s:t, terminal:state.workflow?.terminal,
      speed_m_s:state.workflow?.stage === 'ARRIVED' && state.speed_mps > 0 ? null : state.speed_mps,
      ppo_forward_m:state.ppo_forward_m, planning_total_s:state.diagnostic?.planning_total_s,
      distance_m:state.distance_m, goal_error_m:state.distance_to_destination_m, turns};
    samples.push(previous);
    while (samples[0].t_s < t - 300) samples.shift();
    events = events.filter(e => e.end_s >= samples[0].t_s);
    if (events.length) events[0].start_s = Math.max(samples[0].t_s, events[0].start_s);
    if (t - lastRender < .5 && !state.workflow?.terminal) return;
    lastRender = t;
    $('run').textContent = [planners[state.workflow?.algorithm] ?? 'Awaiting planner',
      'Target ' + fmt(state.diagnostic?.speed_limit) + ' m/s', state.workflow?.stage,
      'Live estimates from rolling speed and heading'].join(' · ');
    renderAnalysis({samples,events, motion:{...previous, significant_turns:turns,
      stationary_s:events.filter(e => e.kind === 'wait').reduce((n,e) => n + e.end_s - e.start_s, 0),
      elapsed_s:state.workflow?.navigation_elapsed_wall_s},
      coverage:{partial:state.distance_partial || events.some(e => e.kind === 'gap'),
        issues:state.warnings.length ? state.warnings : ['late start or feed gap'], gap_threshold_s:.5}}, true);
  }, (message, connected) => { $('notice').textContent = connected ? '' : message + ' · graphs paused'; });
}
