export const $ = id => document.getElementById(id);
export const planners = {astar: 'A*', dstar_lite: 'D* Lite', heuristic: 'Heuristic', ppo: 'PPO', transformer: 'Transformer'};
export const fmt = (value, digits = 2) => Number.isFinite(value) ? value.toFixed(digits) : '—';
export function element(tag, ...children) {
  const node = document.createElement(tag);
  node.append(...children);
  return node;
}
export function link(text, href) {
  const node = element('a', text);
  node.href = href;
  return node;
}
export function details(label, data) {
  return element('details', element('summary', label), element('pre', JSON.stringify(data, null, 2)));
}
export function facts(values) {
  const list = element('dl');
  for (const [key, value] of Object.entries(values)) {
    list.append(element('dt', key), element('dd', value ?? '—'));
  }
  return list;
}
export function table(headings, rows) {
  const body = element('tbody');
  for (const cells of rows) body.append(element('tr', ...cells.map(v => element('td', v ?? '—'))));
  const wrap = element('div', element('table', element('thead',
    element('tr', ...headings.map(v => element('th', v)))), body));
  wrap.className = 'scroll';
  wrap.tabIndex = 0;
  return wrap;
}
export async function api(action, data = {}) {
  const response = await fetch('/api/history/' + action, {
    method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(data),
  });
  if (response.status === 413) throw new Error('Selection exceeds 16 MiB. Choose fewer files.');
  const result = await response.json();
  if (!response.ok) throw new Error(result.error);
  return result;
}
export function guard(fn) {
  return async event => {
    $('notice').textContent = '';
    try { await fn(event); }
    catch (error) {
      $('notice').textContent = error.message;
      $('notice').scrollIntoView({block: 'nearest'});
    }
  };
}
export function save(name, data) {
  const url = URL.createObjectURL(new Blob([JSON.stringify(data, null, 2)], {type: 'application/json'}));
  const download = link('', url);
  download.download = name;
  download.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}
export function plannerOptions() {
  return '<option value="">All planners</option>' + Object.entries(planners)
    .map(([key, label]) => `<option value="${key}">${label}</option>`).join('');
}
