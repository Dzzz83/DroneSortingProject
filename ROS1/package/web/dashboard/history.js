import {$, api, details, element, facts, guard, link, planners, plannerOptions, save, table} from './ui.js';
import {renderAnalysis} from './analysis.js?v=wording-3';

export async function historyPage() {
  $('content').innerHTML = `
    <section class="sheet">
      <form id="filter">
        <div class="tools">
          <label>Run, group, developer or note<input name="query" type="search"></label>
          <label>Planner<select name="algorithm">${plannerOptions()}</select></label>
          <label>Started (UTC)<input name="date" type="date"></label>
          <label>Flight result<select name="outcome"><option value="">All outcomes</option>
            <option>accepted</option><option>failed</option><option>timeout</option><option>incomplete</option></select></label>
        </div>
        <div class="tools">
          <label>Target speed (m/s)<input name="speed" type="number" min="0" max="2" step="any"></label>
          <label>Course<input name="scenario"></label><label>Git revision<input name="head"></label>
          <button class="primary">Search</button><button type="reset">Clear</button>
        </div>
      </form>
      <div class="tools"><button id="compare" disabled>Compare selected</button>
        <button id="deselect">Clear selection</button></div>
      <div id="results"></div>
      <div class="tools"><button id="prev">Previous</button><span id="page"></span><button id="next">Next</button></div>
    </section>
    <h2>Import runs</h2>
    <p>Choose up to 20 run JSON files. If any file conflicts with a saved run, no files are imported.</p>
    <div class="tools"><input aria-label="Run files" id="files" type="file" multiple accept=".json">
      <button id="import">Import runs</button></div>`;
  const selected = new Set();
  let page = 0, filters = {}, generation = 0;
  function updateSelection() {
    $('compare').disabled = !selected.size;
    $('compare').textContent = 'Compare selected (' + selected.size + ')';
    $('compare').onclick = () => {
      sessionStorage.setItem('selection', JSON.stringify([...selected]));
      location.href = '/comparison?selected=1';
    };
  }
  async function load(next) {
    const token = ++generation;
    const result = await api('search', {...filters, page: next});
    if (token !== generation) return;
    page = next;
    const rows = result.rows.map(({configuration: c, outcome, pinned, note, expired}) => {
      const check = element('input');
      check.type = 'checkbox';
      check.setAttribute('aria-label', 'Compare ' + c.run_id);
      check.checked = selected.has(c.run_id);
      check.onchange = () => {
        if (check.checked) selected.add(c.run_id);
        else selected.delete(c.run_id);
        updateSelection();
      };
      const open = link(planners[c.algorithm], '/analysis?id=' + c.run_id);
      return [check, open, new Date(c.started_at).toISOString().slice(0,16).replace('T',' '),
        c.speed, outcome, expired ? 'Summary only' : 'Available', pinned ? 'Pinned' : '', c.developer,
        c.scenario, c.head.slice(0,8), note.slice(0,64), link('Compare group', '/comparison?experiment=' + c.experiment_id)];
    });
    $('results').replaceChildren(rows.length ? table(['Select','Run','Started (UTC)','m/s','Flight result','Graphs',
      'Pin','Developer','Course','Revision','Note','Experiment'], rows) : 'No matching runs. Clear filters or import a run file.');
    $('page').textContent = 'Page ' + (page + 1);
    $('prev').disabled = !page;
    $('next').disabled = !result.more;
    updateSelection();
  }
  $('prev').onclick = guard(() => load(page - 1));
  $('next').onclick = guard(() => load(page + 1));
  $('deselect').onclick = guard(() => { selected.clear(); return load(page); });
  $('filter').onsubmit = guard(event => {
    event.preventDefault();
    filters = Object.fromEntries(new FormData(event.target));
    selected.clear();
    return load(0);
  });
  $('filter').onreset = guard(() => { filters = {}; selected.clear(); return load(0); });
  $('import').onclick = guard(async () => {
    const files = [...$('files').files];
    if (!files.length || files.length > 20 || files.reduce((n,f) => n + f.size, 0) > 16*1024**2)
      throw new Error('Choose 1–20 run files, up to 16 MiB total.');
    const result = await api('import', {files: await Promise.all(files.map(f => f.text()))});
    $('files').value = '';
    $('notice').textContent = 'Import complete · ' + result.join(', ');
    await load(0);
  });
  await load(0);
}

export async function savedRun(id) {
  const {configuration, record, pinned, note} = await api('get', {id});
  $('content').innerHTML = `<div class="tools"><a href="/history">Back to History</a>
    <button id="export">Export run</button></div>
    <div id="analysis"></div>
    <section class="sheet"><h2>Run notes</h2>
      <label>Note<textarea id="note" maxlength="2000"></textarea></label>
      <div class="tools"><span><input type="checkbox" id="pin"><label for="pin"> Pin run</label></span>
        <button id="save" class="primary">Save changes</button><button class="danger" id="delete">Delete run</button></div>
    </section>`;
  $('title').textContent = planners[configuration.algorithm] + ' · ' + configuration.speed + ' m/s · ' + record.outcome;
  renderAnalysis(record);
  $('analysis').prepend(element('p', 'This result checks arrival and collisions. Use a benchmark report to check speed.'));
  $('analysis').append(facts({'Run ID': id, 'Started': configuration.started_at,
    'Course': configuration.scenario, 'Revision': configuration.head, 'Failure': record.failure_reason}),
    details('Configuration', configuration), details('Summary and missing data', {...record, samples: undefined, events: undefined}));
  $('pin').checked = $('delete').disabled = pinned;
  $('note').value = note;
  $('export').disabled = !record.samples || !record.events;
  if ($('export').disabled) $('export').after('Export unavailable: the detailed run data is no longer saved.');
  $('export').onclick = guard(async () => save(id + '.json', await api('export', {id})));
  $('save').onclick = guard(async () => {
    const pin = $('pin').checked;
    await api('annotate', {id, pinned: pin, note: $('note').value});
    $('delete').disabled = pin;
    $('notice').textContent = 'Saved locally.';
    $('notice').scrollIntoView();
  });
  $('delete').onclick = guard(async () => {
    if (!confirm('Permanently delete this run and its local note?\n' + id)) return;
    await api('delete', {id, confirm: id});
    location.href = '/history';
  });
}
