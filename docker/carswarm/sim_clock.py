#!/usr/bin/env python3
"""Publishes /clock at a fixed fraction of real time, so that all cars fit on a few CPU cores."""
import time

import rospy
from rosgraph_msgs.msg import Clock

STEP = 0.005  # simulated seconds


def main():
    rospy.init_node("sim_clock", disable_rostime=True)
    rtf = float(rospy.get_param("/scene/rtf"))
    pub = rospy.Publisher("/clock", Clock, queue_size=10)
    t0, n = time.monotonic(), 0
    while not rospy.is_shutdown():
        n += 1
        pub.publish(Clock(rospy.Time.from_sec(1000.0 + n * STEP)))
        delay = t0 + n * STEP / rtf - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        elif delay < -1.0:       # after a long stall go on from here, do not catch up in a burst
            t0 = time.monotonic() - n * STEP / rtf


if __name__ == "__main__":
    main()
