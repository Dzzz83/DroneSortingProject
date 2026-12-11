"""Export measured study evidence for diagnostic queries; never grant movement."""
import json
from pathlib import Path

import numpy as np

from drone_sorting.mapping.observations import rotate, vector


def export_clearance(path, configuration, records, shape, local, now):
    final = records[-1][1]
    position = np.asarray(vector(final['root']))
    rotation = np.asarray(vector(final['body_rotation'], 'xyzw'))
    angle = -np.pi/8  # +45 Unity yaw is -45 ROS world Z rotation.
    delta = np.array((0, 0, np.sin(angle)))
    turned = np.concatenate((np.cos(angle)*rotation[:3] + rotation[3]*delta +
                             np.cross(delta, rotation[:3]),
                             [np.cos(angle)*rotation[3]-np.dot(delta, rotation[:3])]))
    queries = [('body_forward_025m', position+.25*rotate([(1, 0, 0)], rotation)[0], rotation),
               ('unity_yaw_45deg', position, turned),
               ('pickup_direction_025m', position+np.array((0, .25, 0)), rotation),
               ('startup_descent_010m', position+np.array((0, 0, -.1)), rotation)]
    resolution = local.settings.resolution
    current = shape.swept_cells(position, rotation, position, rotation, resolution, margin=0)
    evidence = local.grid_evidence(now)
    latest = {record['source']: record for _, record in records}
    sources = [{key: latest[head['id']][key] for key in
                ('source', 'position', 'rotation', 'acquired_utc_s', 'sequence')}
               for head in configuration['sources']]
    results = []
    for name, end, orientation in queries:
        cells = sorted(shape.swept_cells(position, rotation, end, orientation, resolution))
        rows = [[*cell, evidence.get(cell, 'unknown'), cell in current] for cell in cells]
        counts = {state: sum(row[3] == state for row in rows)
                  for state in ('free', 'unknown', 'occupied')}
        results.append(dict(name=name, end=end.tolist(), orientation=orientation.tolist(),
                            counts=counts, cells=rows))
    snapshot = dict(schema_version=1, configuration=configuration,
        session=final['session'], reset_sequence=final['reset_sequence'],
        evaluated_utc_s=now, resolution_m=resolution, root=position.tolist(),
        body_rotation=rotation.tolist(), sources=sources,
        components=[dict(name=box.name, world_corners=(rotate(box.corners, rotation)+position).tolist())
                    for box in shape.boxes], queries=results,
        cell_columns=['x_index', 'y_index', 'z_index', 'state', 'in_current_envelope'],
        scope='Measured replay evidence with conservative geometric queries; 0.25 m margin, no physical stop bound or flight permission')
    path.write_text(json.dumps(snapshot, indent=2)+'\n')
    template = Path(__file__).with_name('study_clearance_view.html').read_text()
    encoded = json.dumps(snapshot).replace('<', chr(92)+'u003c')
    path.with_suffix('.html').write_text(template.replace('__CLEARANCE_DATA__', encoded))
