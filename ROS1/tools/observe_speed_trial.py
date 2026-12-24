"""Record trial diagnostics on a bounded writer thread outside ROS callbacks."""
import json
import os
from pathlib import Path
from queue import Full, Queue
import sys
from threading import Thread
import time
import rospy
from std_msgs.msg import String

output = Path(sys.argv[1])
rospy.init_node('algorithm_trial_observer', anonymous=True)
output.with_suffix('.pid').write_text(str(os.getpid()))
pending = Queue(maxsize=512)
issues = set()


def receive(message, kind):
    try:
        pending.put_nowait((kind, time.time(), message.data))
    except Full:
        issues.add('observer_queue_overflow')


def write_rows():
    while True:
        item = pending.get()
        if item is None:
            return
        kind, received, payload = item
        try:
            data = json.loads(payload)
            if kind == 'occupancy':
                output.with_name('latest-occupancy.json').write_text(payload)
                data = dict(stamp=data['stamp'], sequence=data['sequence'], session=data['session'],
                            shape=data['shape'], version=data.get('version', 1),
                            capture_ms=data.get('capture_ms'), payload_bytes=len(payload.encode('utf-8')))
            with output.open('a') as stream:
                stream.write(json.dumps(dict(kind=kind, received=received, data=data)) + '\n')
        except (ValueError, TypeError, KeyError, OSError):
            issues.add('observer_write_failed')


writer = Thread(target=write_rows)
writer.start()
try:
    rospy.Subscriber('/drone/navigation/status', String, receive, 'navigation', queue_size=100)
    rospy.Subscriber('/drone/occupancy', String, receive, 'occupancy', queue_size=10)
    rospy.Subscriber('/drone/approved_trajectory', String, receive, 'command', queue_size=100)
    rospy.Subscriber('/drone/trajectory_status', String, receive, 'trajectory', queue_size=100)
    rospy.Subscriber('/drone/course/observations', String, receive, 'course', queue_size=10)
    rospy.spin()
finally:
    pending.put(None)
    writer.join()
    if issues:
        print('Trial observer gaps:', sorted(issues), file=sys.stderr)
    output.with_name('observer-issues.json').write_text(json.dumps(sorted(issues)))
