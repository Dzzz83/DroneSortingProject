import {$, element, details, fmt, planners} from './ui.js';
import {connect} from './connection.js';

function plot(chart, points, events, threshold) {
  const {canvas, empty, label} = chart;
  const values = points.filter(p => Number.isFinite(p[1]));
  canvas.hidden = !values.length;
  empty.hidden = Boolean(values.length);
  if (!values.length) return;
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
  canvas.setAttribute('aria-label', label + ' · peak ' + fmt(peak) + ' · latest ' + fmt(values.at(-1)[1]));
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

// Keep live nodes mounted: removing the panel loses scroll anchors and focus.
const analysisViews = new WeakMap();

function createAnalysisView(target, live) {
  const panel = element('div'), summary = element('div');
  const split = element('div', panel, summary);
  split.className = 'split sheet';
  panel.append(element('p', live ? 'Time since opening this page (seconds). Shows the last 5 minutes.' :
    'Time in Unity (seconds). Planning time is measured in real seconds.'));
  const charts = element('div');
  charts.append(element('details', element('summary', 'Chart key'),
    element('p', 'Blue: recorded values. Yellow: stopped. Orange: events. Grey or gaps: missing data.')));
  const plots = new Map();
  for (const [field, label] of [['speed_m_s', 'Speed (m/s)'], ['planning_total_s', 'Total planning time (s)'],
    ['goal_error_m', 'Distance to goal (m)'], ['distance_m', 'Distance travelled (m)'],
    ...(live ? [['turns', 'Turns of 5° or more'],
      ['ppo_forward_m', 'Forward movement limit (m)']] : []),
    ['waits', 'Stopped (1 = yes, 0 = no)']]) {
    const canvas = element('canvas');
    canvas.className = 'chart';
    const empty = element('small', 'No data yet.');
    const section = element('section', element('h2', label), canvas, empty);
    charts.append(section);
    plots.set(field, {section, canvas, empty, label});
  }
  const waits = element('div');
  charts.append(waits);
  panel.append(charts);
  const coverage = element('p'), metrics = element('dl'), values = new Map();
  for (const label of ['Distance (m)', 'Distance to goal (m)', 'Elapsed time (s)', 'Time stopped (s)',
    'Turns of 5° or more', 'Heading change (°)', 'Obstacle clearance (m)']) {
    const value = element('dd');
    values.set(label, value);
    metrics.append(element('dt', label), value);
  }
  const times = details('Event details', []);
  times.id = 'events';
  summary.append(element('h2', 'Run summary'), coverage, metrics,
    element('p', '— = no data. Obstacle clearance is not measured.' +
      (live ? '' : ' Saved runs contain only total turn counts.')), times);
  target.replaceChildren(split);
  return {split, live, charts, plots, waits, coverage, values, times};
}

export function renderAnalysis(record, live = false) {
  const {samples, events, motion, coverage} = record;
  const target = $('analysis');
  let view = analysisViews.get(target);
  // A new trial clears the target; saved records may use a new target entirely.
  if (!view || view.split.parentNode !== target || view.live !== live) {
    view = createAnalysisView(target, live);
    analysisViews.set(target, view);
  }
  view.coverage.textContent = [samples === null ? 'Chart data no longer saved' : 'Readings: ' + samples.length,
    events === null ? 'Event data no longer saved' : 'Events: ' + events.length,
    coverage.partial ? 'Missing data: ' + coverage.issues.join(', ') : live ? 'Live data' : 'Full record'].join(' · ');
  for (const [label, value] of Object.entries({'Distance (m)': fmt(motion.distance_m),
    'Distance to goal (m)': fmt(motion.goal_error_m), 'Elapsed time (s)': fmt(motion.elapsed_s),
    'Time stopped (s)': fmt(motion.stationary_s), 'Turns of 5° or more': motion.significant_turns,
    'Heading change (°)': fmt(motion.heading_change_deg), 'Obstacle clearance (m)': fmt(record.clearance_m)})) {
    view.values.get(label).textContent = value ?? '—';
  }
  view.times.hidden = events === null;
  // Preserve the details/summary nodes so updates retain open state and focus.
  view.times.querySelector('pre').textContent = JSON.stringify(events, null, 2);
  view.charts.hidden = !samples?.length;
  if (!samples?.length) return;
  for (const [field, chart] of view.plots) {
    if (field === 'waits') continue;
    chart.section.hidden = field === 'ppo_forward_m' && !samples.some(p => p.ppo_forward_m != null);
    if (!chart.section.hidden) {
      plot(chart, samples.map(p => [p.t_s, p[field]]), events || [], coverage.gap_threshold_s);
    }
  }
  const waits = (events || []).filter(e => e.kind === 'wait');
  const waitChart = view.plots.get('waits');
  waitChart.section.hidden = !waits.length;
  if (waits.length) {
    const intervals = [[samples[0].t_s, 0]];
    for (const e of waits) {
      intervals.push([e.start_s, 0], [e.start_s, 1], [e.end_s, 1], [e.end_s, 0]);
    }
    intervals.push([samples.at(-1).t_s, 0]);
    plot(waitChart, intervals, events, Infinity);
  }
  view.waits.hidden = events === null;
  view.waits.replaceChildren(element('h2', 'Stops (start–end, seconds)'));
  if (!waits.length) view.waits.append('No stops recorded.');
  for (const e of waits) {
    view.waits.append(element('p', fmt(e.start_s) + '–' + fmt(e.end_s) + ' · ' + e.reason));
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
      $('run').textContent = 'Waiting for drone data. Charts are paused.';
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
    const stage = state.workflow?.stage;
    const status = {NAVIGATING: 'Flying', ARRIVED: 'Arrived', FAILED: 'Failed'}[stage] ?? stage;
    $('run').textContent = [planners[state.workflow?.algorithm] ?? 'Waiting for planner',
      'Target speed: ' + fmt(state.diagnostic?.speed_limit) + ' m/s', status].filter(Boolean).join(' · ');
    renderAnalysis({samples,events, motion:{...previous, significant_turns:turns,
      stationary_s:events.filter(e => e.kind === 'wait').reduce((n,e) => n + e.end_s - e.start_s, 0),
      elapsed_s:state.workflow?.navigation_elapsed_wall_s},
      coverage:{partial:state.distance_partial || events.some(e => e.kind === 'gap'),
        issues:state.warnings.length ? state.warnings : ['Page opened after the run started, or connection lost'], gap_threshold_s:.5}}, true);
  }, (message, connected) => { $('notice').textContent = connected ? '' : message + ' · charts paused'; });
}
