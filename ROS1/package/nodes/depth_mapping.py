#!/usr/bin/env python3
"""Run live depth mapping without mission or movement control."""
import rospy
import cProfile
import os
import time
from drone_sorting.mapping.live_mapping import DepthMappingNode


def main():
    rospy.init_node("depth_mapping")
    node = DepthMappingNode()
    profile_output = os.environ.get('DEPTH_MAPPING_PROFILE')
    if not profile_output:
        node.run()
        return
    # Opt-in diagnosis of the mapping worker's CPU time. Callbacks run on other
    # threads; wall-time stage diagnostics remain separate from this profile.
    profiler = cProfile.Profile(timer=time.thread_time)
    try:
        profiler.runcall(node.run)
    finally:
        profiler.dump_stats(profile_output)


if __name__ == "__main__":
    main()
