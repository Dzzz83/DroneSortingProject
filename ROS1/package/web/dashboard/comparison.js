import {$, api, details, element, fmt, guard, planners, plannerOptions, save, table} from './ui.js';

const metrics = [
  ['elapsed_s', 'Completion time at target speed (s)'],
  ['planning_total_seconds', 'Total planning time (s)'],
  ['distance_m', 'Distance travelled (m)'],
];
function label(group) {
  return planners[group.algorithm] + ' · ' + group.speed + ' m/s';
}
function bars(container, groups, field, title) {
  container.append(element('h2', title));
  const maximum = Math.max(...groups.map(g => g.metrics[field].mean ?? 0), .001);
  for (const group of groups) {
    const stat = group.metrics[field];
    const fill = element('i');
    fill.style.width = Math.max(0, stat.mean / maximum * 100) + '%';
    const row = element('div', label(group), element('div', fill), element('b', fmt(stat.mean,3)));
    row.className = 'bar';
    container.append(row);
  }
}

function show(result, versions) {
  const target = $('groups');
  target.replaceChildren();
  $('download').disabled = !result.length;
  $('download').onclick = () => save('comparison.json', {version:1, versions, comparisons:result});
  if (!result.length) {
    target.append('No attempts match. Choose different filters or select runs in History.');
    return;
  }
  const keys = Object.keys(result[0].conditions);
  const differing = keys.filter(key => new Set(result.map(r => JSON.stringify(r.conditions[key]))).size > 1);
  if (differing.length) target.append(element('p', 'Runs are grouped separately because these settings differ: ' + differing.join(', ') + '.'));
  if (result.some(r => r.conditions.dirty)) target.append(element('p',
    'These runs include uncommitted changes, so the same Git revision may contain different code.'));
  if (versions && differing.includes('head')) {
    const rows = result.flatMap(r => r.groups.map(g => [r.conditions.head, label(g),
      g.successes + '/' + g.attempts, ...metrics.map(([k]) => fmt(g.metrics[k].mean,3))]));
    target.append(element('h2','Compare versions (grouped by test settings)'),
      table(['Revision','Planner','Passed','Time (s)','Planning (s)','Distance (m)'], rows));
  }
  for (const {conditions:c,groups,attempts,source,highest_common_m_s:common} of result) {
    const panel = element('section');
    panel.className = 'sheet';
    target.append(panel);
    panel.append(element('h2', source ? 'Benchmark · ' + source :
      [c.scenario, c.speed + ' m/s', c.head.slice(0,8), c.hardware].join(' · ')));
    const missing = Object.keys(planners).filter(key => !groups.some(g => g.algorithm === key));
    if (missing.length) panel.append(element('p', 'No runs for ' + missing.map(k => planners[k]).join(', ')));
    if (source && !missing.length && new Set(groups.map(g => g.speed)).size > 1) {
      panel.append(element('p', 'Speeds are compared separately. Highest speed where every planner passed all selected runs: ' +
        (common == null ? 'none' : common + ' m/s')));
    }
    const expired = attempts.filter(r => r.expired).length;
    const partial = attempts.filter(r => r.partial).length;
    panel.append(element('p', (source ? 'Benchmark results' : 'Flight results only; speed was not checked') +
      ' · Averages use successful runs only. ' + (source ? '' : expired + ' runs without saved charts · ' + partial + ' runs with missing data.')));
    const rows = groups.map(g => [label(g), g.successes + '/' + g.attempts,
      g.outcomes.failed || 0, g.outcomes.timeout || 0, g.outcomes.incomplete || 0, g.planned - g.attempts,
      ...['elapsed_s','planning_total_seconds','distance_m','stationary_s','significant_turns'].map(k =>
        fmt(g.metrics[k].mean,3) + ' (' + g.metrics[k].n + ')')]);
    panel.append(table(['Planner · target','Passed','Failed','Timeout','Incomplete','Pending',
      'Time s (runs)','Planning s (runs)','Distance m (runs)','Stopped s (runs)','Turns (runs)'], rows));
    for (const [key,title] of metrics) bars(panel,groups,key,title);
    const repeats = [];
    for (const g of groups) {
      for (const [key,title] of metrics) {
        const stat = g.metrics[key];
        if (stat.n > 1) repeats.push([label(g),title,stat.n,...['minimum','median','maximum','stdev'].map(k => fmt(stat[k],3))]);
      }
    }
    if (repeats.length) panel.append(element('h2','Results across repeated runs'),
      table(['Planner','Measurement','Count','Minimum','Median','Maximum','Standard deviation'], repeats));
    panel.append(details('Conditions',c), details('Attempts and failure reasons',attempts),details('All metrics',groups));
  }
}

export async function comparison() {
  const params = new URLSearchParams(location.search);
  $('content').innerHTML = `
    <p>Choose runs or an experiment in <a href="/history">History</a>, or load a benchmark report to check speed.</p>
    <div class="tools"><label>Benchmark report.json<input id="report" type="file" accept=".json"></label>
      <label>Planner<select id="algorithm">${plannerOptions()}</select></label>
      <label>Target speed (m/s)<input id="speed" type="number" min="0" step="any" max="2"></label>
      <button id="apply">Apply filters</button><button id="download" disabled>Export comparison</button></div>
    <label><input type="checkbox" id="versions"> Show versions side by side</label>
    <div id="groups"></div>`;
  const selection = params.has('experiment') ? {experiment:params.get('experiment')} :
    {ids: params.has('selected') ? JSON.parse(sessionStorage.getItem('selection')) : []};
  let report, generation = 0;
  async function refresh() {
    const token = ++generation;
    const algorithm = $('algorithm').value, speed = $('speed').value;
    $('download').disabled = true;
    $('groups').replaceChildren();
    let groups;
    if (report) groups = await api('report', {report, algorithm, speed});
    else if (selection.experiment || selection.ids?.length) {
      groups = await api('compare', {...selection,algorithm,speed});
    } else return;
    if (token === generation) show(groups, $('versions').checked);
  }
  $('report').onchange = guard(async event => {
    report = null;
    $('download').disabled = true;
    $('groups').replaceChildren();
    const file = event.target.files[0];
    if (!file) return;
    if (file.size > 16 * 1024**2) throw new Error('Report exceeds 16 MiB.');
    report = JSON.parse(await file.text());
    await refresh();
  });
  $('apply').onclick = $('versions').onchange = guard(refresh);
  await refresh();
}
