#!/usr/bin/env python3
"""不启动底盘，检查完整姿态跟踪和失效停车契约。"""
import importlib.util
import math
from pathlib import Path
import threading
import unittest
from unittest.mock import patch

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as RosPath
from tf.transformations import euler_matrix, quaternion_from_matrix

spec = importlib.util.spec_from_file_location("surface_tracker", Path(__file__).resolve().parents[1]/"scripts/surface_tracker.py")
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class Publisher:
    def publish(self, message):
        self.last = message


class TrackerContract(unittest.TestCase):
    def make_tracker(self, roll=0):
        tracker = module.Tracker.__new__(module.Tracker)
        tracker.lock = threading.RLock()
        tracker.enabled, tracker.healthy, tracker.speed = True, True, 0.08
        tracker.health_time = rospy.Time(10)
        tracker.odom = Odometry()
        tracker.odom.header.stamp = rospy.Time(10)
        tracker.odom.header.frame_id = "world"
        tracker.odom.child_frame_id = "base_link_lio"
        rotation = euler_matrix(roll,0,0)
        q=quaternion_from_matrix(rotation)
        p=tracker.odom.pose.pose
        p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w=q
        first=rotation.copy(); first[:3,3]=rotation[:3,:3] @ [0.2,0.02,0]
        second=first.copy(); second[:3,3]+=rotation[:3,:3] @ [0.2,0,0]
        tracker.path=[first,second]; tracker.index=0
        tracker.arc=np.array([0,0.2]); tracker.lookahead=0.25
        tracker.path_message=RosPath(poses=[PoseStamped(),PoseStamped()])
        for name in ("commands","status","target","indices"):
            setattr(tracker,name,Publisher())
        return tracker

    @patch.object(rospy.Time,"now",return_value=rospy.Time(10))
    def test_all_surface_orientations(self, _):
        for roll in (0,math.pi/2,math.pi,-math.pi/2):
            with self.subTest(roll=roll):
                tracker=self.make_tracker(roll); tracker.tick(None)
                self.assertEqual(tracker.status.last.data,"tracking")
                self.assertGreater(tracker.commands.last.linear.x,0)
                self.assertGreater(tracker.commands.last.angular.z,0)

    @patch.object(rospy.Time,"now",return_value=rospy.Time(10))
    def test_stop_on_invalid_feedback(self, _):
        for failure in ("health","stale","frame","quaternion","off_surface"):
            with self.subTest(failure=failure):
                tracker=self.make_tracker()
                if failure=="health": tracker.healthy=False
                if failure=="stale": tracker.odom.header.stamp=rospy.Time(8)
                if failure=="frame": tracker.odom.header.frame_id="camera_init"
                if failure=="quaternion": tracker.odom.pose.pose.orientation.w=float("nan")
                if failure=="off_surface": tracker.odom.pose.pose.position.z=0.4
                tracker.tick(None)
                self.assertEqual(tracker.commands.last.linear.x,0)
                self.assertEqual(tracker.commands.last.angular.z,0)
                self.assertNotEqual(tracker.status.last.data,"tracking")
                self.assertEqual(tracker.index,0)

    def test_nonfinite_path_transform_rejected(self):
        with self.assertRaises(ValueError):
            module.load_path("unused.csv",[float("nan"),0,0],[0,0,0])


if __name__=="__main__":
    unittest.main()
