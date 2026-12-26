import {$, element, guard, link} from './ui.js';
import {historyPage, savedRun} from './history.js?v=ppo-1';
import {comparison} from './comparison.js?v=ppo-1';
import {liveAnalysis} from './analysis.js?v=ppo-1';
import {diagnostics} from './diagnostics.js?v=ppo-1';
import {ppoDirections} from './ppo.js?v=ppo-1';

const params = new URLSearchParams(location.search);
const saved = params.get('id');
const pages = {
  '/history': historyPage, '/comparison': comparison,
  '/analysis': saved ? () => savedRun(saved) : liveAnalysis,
  '/diagnostics': diagnostics,
  '/ppo': ppoDirections,
};
const offline = location.port === '10003';
const needsHistory = Boolean(saved || ['/history', '/comparison'].includes(location.pathname));
const active = document.querySelector(`nav a[href="${location.pathname}"]`);
active.setAttribute('aria-current', 'page');
$('title').textContent = active.textContent;
document.title = active.textContent + ' · Drone Sorting';
$('source').textContent = offline ? 'Saved runs' : 'Live data';
if (offline) {
  for (const path of ['/live', '/ppo', '/diagnostics', '/analysis']) {
    document.querySelector(`nav a[href="${path}"]`).port = '10002';
  }
}
if (!offline && needsHistory) {
  $('content').append('To view saved runs, start the history server with this command:',
    Object.assign(document.createElement('pre'), {textContent: 'PYTHONPATH=ROS1/package/python ROS1/build/history-env/bin/python ROS1/tools/dashboard_history.py'}),
    link('Open ' + active.textContent, 'http://127.0.0.1:10003' + location.pathname + location.search));
} else if (offline && !needsHistory) {
  if (location.pathname === '/ppo') {
    $('content').append(
      element('p', 'PPO steering distributions are live-only and are not saved in run history.'),
      link('Open live PPO Directions', 'http://127.0.0.1:10002/ppo'),
    );
  } else {
    $('content').append(link('Open live dashboard', 'http://127.0.0.1:10002' + location.pathname));
  }
} else {
  guard(pages[location.pathname])();
}
