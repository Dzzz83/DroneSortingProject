#!/usr/bin/env python3
"""Record sensor timing and map status during a bounded, stationary integration check."""
import argparse
import json
from pathlib import Path
import threading
import time

import rospy
from std_msgs.msg import String
from drone_sorting.interfaces import ros_topics as topics


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--seconds',type=float,default=50)
    args=parser.parse_args()
    if not 0 < args.seconds <= 120:
        parser.error('seconds must be in (0, 120]')
    rospy.init_node('fixed_sensor_observer',anonymous=True)
    lock=threading.Lock()
    with args.output.open('x') as output:
        def record(message, source):
            try:
                payload=json.loads(message.data)
                # Self-geometry is preserved in offline captures; live timing needs only identity.
                payload.pop('self_min',None)
                payload.pop('self_max',None)
                item=dict(source=source,received=time.time(),data=payload)
                with lock:
                    output.write(json.dumps(item,allow_nan=False)+'\n')
                    output.flush()
            except (ValueError,TypeError):
                return
        subscribers=[rospy.Subscriber(topic,String,record,callback_args=source,queue_size=20)
            for source,topic in (('lidar',topics.LIDAR_CAPTURE),
                ('package',topics.PACKAGE_CLEARANCE_CAPTURE),('map',topics.LOCAL_MAP_STATUS),
                ('plan',topics.LOCAL_PLAN_STATUS),('perception',topics.PACKAGE_CANDIDATES))]
        deadline=time.monotonic()+args.seconds
        while not rospy.is_shutdown() and time.monotonic()<deadline:
            rospy.sleep(.1)
        for subscriber in subscribers:
            subscriber.unregister()


if __name__=='__main__':
    main()
