#!/usr/bin/env python3

import rospy

from drone_sorting.control.motion_node import create_motion_coordinator


def main():
    rospy.init_node("motion_controller")

    controller = create_motion_coordinator()
    controller.run()


if __name__ == "__main__":
    main()
