"""Run after sourcing ROS Jazzy. No running ROS graph or simulator required."""
from collections import deque
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock

import numpy as np
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/amr_description/scripts'))
from localization import LocalizationNode, StartupHeading
from complementary import ComplementaryPose, wrap
from evaluate_sim import pose_errors


class LocalizationTests(unittest.TestCase):
    def test_weights_and_midpoint(self):
        pose = ComplementaryPose(0., 0., 0.)
        pose.advance(1., 0.1, 0.3)
        self.assertAlmostEqual(pose.yaw, 0.27)
        self.assertAlmostEqual(pose.x, math.cos(0.135))
        self.assertAlmostEqual(pose.y, math.sin(0.135))
        for weight in (-0.01, 1.1, math.nan):
            with self.assertRaises(ValueError):
                ComplementaryPose(0, 0, 0, weight)

    def test_stationary_startup_crossing_pi(self):
        bias = .002
        for integrated in (True, False):
            start = StartupHeading(integrated)
            for i in range(200):
                heading = math.pi-.001 + (bias*i/100 if integrated else 0.)
                start.observe((i*10000000, wrap(heading), bias, 1e-6))
            start.moving = True
            start.observe((3000000000, 0., .03, 1e-6))
            expected = math.pi-.001 + (bias*5 if integrated else 0.)
            self.assertAlmostEqual(wrap(start.reference(5000000000)-expected), 0.)
            self.assertEqual(start.count, 200)

    def test_wrap_and_dropout(self):
        pose = ComplementaryPose(0., 0., math.pi-0.01)
        pose.advance(0.1, 0., -math.pi+0.01)
        self.assertAlmostEqual(pose.yaw, -math.pi+0.007)
        self.assertLess(pose.x, -0.099)
        pose.advance(0., 0.02)
        self.assertAlmostEqual(pose.yaw, -math.pi+0.027)

    def test_in_place_turn_and_reverse(self):
        pose = ComplementaryPose(0., 0., 0.)
        pose.advance(0., math.pi/2)
        np.testing.assert_allclose(pose.base_pose(.0395), [-.0395, .0395, math.pi/2])
        pose.advance(-1., 0.)
        np.testing.assert_allclose([pose.x, pose.y], [0., -1.], atol=1e-12)

    def test_noisy_circle(self):
        rng = np.random.default_rng(19)
        fused = ComplementaryPose(0., 0., 0.)
        wheels = ComplementaryPose(0., 0., 0., 1.)
        for i in range(1, 701):
            turn = 0.01 + rng.normal(0.0003, 0.001)
            heading = None if 250 <= i < 300 else wrap(i*0.01 + rng.normal(0, 0.01))
            for pose in (fused, wheels):
                pose.advance(0.012, turn, heading)
        self.assertLess(abs(wrap(fused.yaw-7)), abs(wrap(wheels.yaw-7))/5)

    def test_message_order_and_fallback(self):
        node = Mock(startup=StartupHeading(), pose=None, last_imu_stamp=-1, samples=deque(), imu_offset=None,
                    weight=0.15, offset=0.0395)
        def imu(ms):
            msg = Imu()
            msg.header.stamp.nanosec = ms * 1000000
            msg.orientation.w = 1.
            msg.angular_velocity.z = 0.1
            LocalizationNode._on_imu(node, msg)

        def odom(ms):
            msg = Odometry()
            msg.header.stamp.nanosec = ms * 1000000
            msg.pose.pose.orientation.w = 1.
            msg.pose.pose.position.x = ms * 0.0005
            msg.twist.twist.angular.z = 0.2
            LocalizationNode._on_odom(node, msg)

        imu(0)
        odom(0)
        imu(60)
        imu(50)
        odom(40)
        self.assertEqual(len(node.samples), 1)
        odom(60)
        self.assertEqual(node._publish.call_args.args[-1], 0.1)
        odom(60)
        odom(40)
        self.assertEqual(node._publish.call_count, 3)
        odom(80)
        self.assertEqual(node._publish.call_args.args[-1], 0.2)
        imu(90)
        odom(140)
        self.assertEqual(node._publish.call_args.args[-1], 0.2)
        self.assertAlmostEqual(node.x, 0.07)

    def test_reference_alignment_and_missing_data(self):
        g = [(i/50, i/50+0.15, -0.2, 0) for i in range(501)]
        f = [(i/40, i/40, 0, 0) for i in range(401)]
        self.assertLess(pose_errors(g, f)['peak_m'], 1e-12)
        self.assertIsNone(pose_errors([], f))
        self.assertIsNone(pose_errors(g[:100] + g[200:], f))
        self.assertIsNone(pose_errors(g, f[:100]))


if __name__ == '__main__':
    unittest.main()
