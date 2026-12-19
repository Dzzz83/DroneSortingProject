import {$, element, facts, fmt, planners} from './ui.js';

function drawGrid(d) {
  const canvas = $('grid');
  const ctx = canvas.getContext('2d');
  const [cx,cy] = d.position;
  const scale = canvas.width / (d.memory ? 24 : 10);
  const x = v => canvas.width/2 + (v - cx) * scale;
  const y = v => canvas.height/2 - (v - cy) * scale;
  ctx.fillStyle = '#e7eee8';
  ctx.fillRect(0,0,canvas.width,canvas.height);
  const cell = scale * d.resolution;
  for (const grid of [d.memory,d.current]) {
    if (!grid) continue;
    grid.cells.forEach((column,i) => {
      for (let j=0; j<column.length; j++) {
        if (column[j] === '0') continue;
        const occupied = column[j] === '2';
        ctx.fillStyle = grid === d.memory ? (occupied ? '#97a69b' : '#f4f6f2') : (occupied ? '#344e41' : '#ffffff');
        ctx.fillRect(x((grid.origin[0]+i)*d.resolution),y((grid.origin[1]+j+1)*d.resolution),cell+.5,cell+.5);
      }
    });
  }
  function path(points, color, width, dash = []) {
    if (!points?.length) return;
    ctx.beginPath();
    ctx.lineWidth = width;
    ctx.strokeStyle = color;
    ctx.setLineDash(dash);
    for (const [a,b] of points) ctx.lineTo(x(a),y(b));
    ctx.stroke();
  }
  path(d.search?.raw_path, '#80539d', 4, [7,6]);
  path(d.search?.smoothed_path, '#18795c', 5);
  path(d.proposed, '#183e32', 3, [5,6]);
  ctx.setLineDash([]);
  ctx.strokeStyle = '#c84e20';
  ctx.lineWidth = 2;
  for (const [a,b,,u,v] of d.boxes) ctx.strokeRect(x(cx+a),y(cy+v),(u-a)*scale,(v-b)*scale);
  ctx.fillStyle = '#c84e20';
  ctx.beginPath();
  ctx.arc(x(cx),y(cy),7,0,Math.PI*2);
  ctx.fill();
  if (d.approved_tip) {
    ctx.fillStyle = '#245dd8';
    ctx.fillRect(x(d.approved_tip[0])-5,y(d.approved_tip[1])-5,10,10);
  }
}

function plannerFacts(d) {
  const s = d.search, h = d.heuristic, p = d.ppo;
  if (s) {
    const values = {'Expanded nodes': s.expanded,'Raw cost (m)':fmt(s.route_cost_m),
      'Raw / shortened points':s.raw_path.length + ' / ' + s.smoothed_path.length,
      'Smoothing (ms)':fmt(1000*s.smoothing_seconds)};
    if ('changed_edges' in s) Object.assign(values,{'Changed edges':s.changed_edges,
      'Search':s.reset_reason ? 'Reset · ' + s.reset_reason :
        s.repair_seconds > 0 ? 'Incremental repair' : 'No repair reported',
      'Repair (ms)':fmt(s.repair_seconds*1000),'Sync (ms)':fmt(s.synchronization_seconds*1000)});
    return facts(values);
  }
  if (h) return facts({'Goal bearing (° from +X)':fmt(h.bearing_deg),
    'Bypass':h.bypass ? h.side : 'Inactive','Forward probe':h.decision ? (h.decision.free ? 'Free' : 'Blocked') : null,
    'Opening check':h.opening_start ? 'Testing ' + h.opening_m + ' m' : 'Inactive','Recoveries':h.recoveries});
  if (p) return facts({'Decision':p.decision,'Policy action':fmt(p.action,3),
    'Turn':p.action > 0 ? 'Clockwise' : p.action < 0 ? 'Counter-clockwise' : 'Straight',
    'Heading (rad)':fmt(p.heading_rad),'Clearances (m), clockwise from input heading':p.clearance_m.map(v => fmt(v,3)).join(' · '),
    'Trail features':p.trail.map(v => fmt(v)).join(' · ')});
  return element('p','Awaiting planner data.');
}

export function diagnostics() {
  $('content').innerHTML = `<div id="inspection" hidden>
    <section class="sheet split"><div>
      <h2 id="plane"></h2><canvas id="grid" width="800" height="800" aria-label="Occupancy slice and planner routes"></canvas>
      <p>Dark cells are occupied. Pale cells show memory outside the white current window. Orange marks the drone and assembly. The blue square marks the controller command tip.</p>
      <p>Purple dashes show the raw search path, green the shortened path and dark dashes the remaining proposal. Only the executor confirms movement.</p>
    </div><div><h2>Observed execution</h2><div id="observed"></div>
      <h2 id="planner"></h2><div id="intent"></div></div></section>
    <details><summary>Latest planner coordinates and inputs</summary><pre id="raw"></pre></details></div>`;
  async function poll() {
    try {
      const response = await fetch('/api/diagnostics',{cache:'no-store',signal:AbortSignal.timeout(1400)});
      const d = await response.json();
      if (!d) throw new Error('No fresh inspection. Launch with dashboard:=true diagnostics:=true and wait for telemetry.');
      $('inspection').hidden = false;
      $('notice').textContent = '';
      $('plane').textContent = 'ROS XY · Z slice ' + fmt(d.current?.origin[2] * d.resolution) + ' m · +Y up';
      drawGrid(d);
      $('observed').replaceChildren(facts({'Position XYZ (m)':d.position.map(v => fmt(v)).join(', '),
        'Loaded':d.loaded ? 'Yes' : 'No','Queued segments':d.queued,'Stopped':d.stopped ? 'Yes' : 'No',
        'Executor reason':d.stop_reason || 'None','Starvations':d.starvation_count,
        'Occupancy age at sample (ms)':fmt((d.stamp-d.occupancy_stamp)*1000,0),
        'Feedback age at sample (ms)':fmt((d.stamp-d.feedback_stamp)*1000,0)}));
      $('planner').textContent = planners[d.algorithm] + ' · controller and proposed route';
      $('intent').replaceChildren(facts({'Controller reason':d.reason,
        'Last hold':d.last_hold ? d.last_hold.reason + ' · ' + new Date(d.last_hold.stamp * 1000).toISOString() : null,
        'Planner calls':d.call,
        'Last call (ms)':d.planning_s == null ? null : fmt(d.planning_s*1000),
        'Sweep total (s)':fmt(d.sweep_total_s)}), plannerFacts(d));
      const {current,memory,...raw} = d;
      $('raw').textContent = JSON.stringify(raw,null,2);
    } catch (error) {
      $('inspection').hidden = true;
      $('notice').textContent = error.message + ' Retrying…';
    } finally { setTimeout(poll,500); }
  }
  poll();
}
