"""Record navigation decisions and occupancy timing for one comparison attempt."""
import json
import os
from pathlib import Path
import sys
import time
import rospy
from std_msgs.msg import String

output = Path(sys.argv[1])
rospy.init_node('algorithm_trial_observer', anonymous=True)
output.with_suffix('.pid').write_text(str(os.getpid()))

def receive(message, kind):
    row = dict(kind=kind, received=time.time(), data=json.loads(message.data))
    if kind == 'occupancy':
        data = row['data']
        output.with_name('latest-occupancy.json').write_text(json.dumps(data))
        row['data'] = dict(stamp=data['stamp'], sequence=data['sequence'], session=data['session'])
    with output.open('a') as stream:
        stream.write(json.dumps(row) + '\n')

rospy.Subscriber('/drone/navigation/status', String, lambda msg: receive(msg, 'navigation'), queue_size=100)
rospy.Subscriber('/drone/occupancy', String, lambda msg: receive(msg, 'occupancy'), queue_size=10)
rospy.Subscriber('/drone/approved_trajectory', String, lambda msg: receive(msg, 'command'), queue_size=100)
rospy.Subscriber('/drone/trajectory_status', String, lambda msg: receive(msg, 'trajectory'), queue_size=100)
rospy.Subscriber('/drone/course/observations', String, lambda msg: receive(msg, 'course'), queue_size=10)
rospy.spin()
