#!/usr/bin/env python
"""Record the outputs of LIO-SAM: final keyframe path, per-scan poses, and arrival times for the timing."""
from __future__ import print_function

import os
import struct
import sys
import time

import rospy
from nav_msgs.msg import Odometry, Path
from visualization_msgs.msg import MarkerArray


def stamp_of(raw):
    """Header stamp of a serialised message that starts with a std_msgs/Header."""
    _, secs, nsecs = struct.unpack("<III", raw._buff[:12])
    return secs + 1e-9 * nsecs


class Recorder(object):
    def __init__(self, out_dir):
        self.out_dir = out_dir
        self.path = None
        self.loops = 0
        self.gps_odometry = 0
        self.deskewed = []
        self.features = {}
        self.poses = []
        rospy.Subscriber("lio_sam/deskew/cloud_info", rospy.AnyMsg, self.on_deskewed, queue_size=50)
        rospy.Subscriber("lio_sam/feature/cloud_info", rospy.AnyMsg, self.on_features, queue_size=50)
        rospy.Subscriber("lio_sam/mapping/odometry", Odometry, self.on_pose, queue_size=50)
        rospy.Subscriber("lio_sam/mapping/path", Path, self.on_path, queue_size=1)
        rospy.Subscriber("lio_sam/mapping/loop_closure_constraints", MarkerArray, self.on_loops, queue_size=1)
        rospy.Subscriber("odometry/gps", Odometry, self.on_gps, queue_size=200)

    def on_deskewed(self, raw):
        self.deskewed.append(stamp_of(raw))

    def on_features(self, raw):
        self.features[round(stamp_of(raw), 6)] = time.time()

    def on_pose(self, msg):
        now = time.time()
        stamp = msg.header.stamp.to_sec()
        started = self.features.get(round(stamp, 6))
        point, quat = msg.pose.pose.position, msg.pose.pose.orientation
        self.poses.append((stamp, point.x, point.y, point.z, quat.x, quat.y, quat.z, quat.w,
                           1000 * (now - started) if started else float("nan")))

    def on_path(self, msg):
        self.path = msg

    def on_loops(self, msg):
        self.loops = max(self.loops, len(msg.markers[0].points) // 2)

    def on_gps(self, _msg):
        self.gps_odometry += 1

    def save(self):
        with open(os.path.join(self.out_dir, "keyframes.tum"), "w") as out:
            for item in (self.path.poses if self.path else []):
                point, quat = item.pose.position, item.pose.orientation
                out.write("%.6f %.5f %.5f %.5f %.7f %.7f %.7f %.7f\n" % (
                    item.header.stamp.to_sec(), point.x, point.y, point.z, quat.x, quat.y, quat.z, quat.w))
        with open(os.path.join(self.out_dir, "scans.txt"), "w") as out:
            out.write("# stamp x y z qx qy qz qw mapping_ms\n")
            for row in self.poses:
                out.write("%.6f %.5f %.5f %.5f %.7f %.7f %.7f %.7f %.2f\n" % row)
        with open(os.path.join(self.out_dir, "counts.txt"), "w") as out:
            out.write("deskewed %d\nfeatures %d\nmapped %d\nloops %d\ngps_odometry %d\n" % (
                len(self.deskewed), len(self.features), len(self.poses), self.loops, self.gps_odometry))


def main():
    rospy.init_node("recorder")
    recorder = Recorder(sys.argv[1])
    rospy.on_shutdown(recorder.save)
    rospy.spin()


if __name__ == "__main__":
    main()
