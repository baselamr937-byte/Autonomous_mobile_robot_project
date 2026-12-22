"""ROS-free controller callbacks with synthetic inputs after sourcing Jazzy."""
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/amr_description/scripts'))
import controller_task2
from controller_task2 import Task2Controller, pursuit_rate


class TestPursuit(unittest.TestCase):
    def test_no_quintic_generator(self):
        self.assertFalse(hasattr(controller_task2, 'path_y'))

    def test_arc_and_sign(self):
        # (0.4, 0.2) is on the left-hand circle of radius 0.5 m.
        self.assertAlmostEqual(pursuit_rate(.52, .4, .2, 0), 1.04)
        self.assertAlmostEqual(pursuit_rate(.52, .4, -.2, 0), -1.04)
        self.assertAlmostEqual(pursuit_rate(.52, .4, .2, math.atan2(.2, .4)), 0.)
        self.assertEqual(pursuit_rate(.52, 0., 0., 0.), 0.)
        self.assertEqual(pursuit_rate(0., .4, .2, 0.), 0.)

    def test_direct_change_both_directions(self):
        # Roll the axle forward with the same angular velocity and slew limits.
        for sign in (-1, 1):
            ctrl = Mock(axle_offset=.0395, change_speed=.52, lane_width=.40,
                        change_preview_far=.65, change_preview_near=.35,
                        values=dict(target_y=.4*sign))
            x = y = yaw = w = 0.
            max_overshoot = 0.
            for _ in range(200):
                bx = x + ctrl.axle_offset*(math.cos(yaw)-1)
                by = y + ctrl.axle_offset*math.sin(yaw)
                max_overshoot = max(max_overshoot, sign*by - .4)
                if bx >= 1.20 and abs(.4*sign-by) <= .025 and abs(yaw) <= .1:
                    break
                v, requested = Task2Controller.lane_change(ctrl, by, yaw)
                w += max(-.13, min(.13, max(-1.4, min(1.4, requested)) - w))
                x += v*.02*math.cos(yaw+w*.01)
                y += v*.02*math.sin(yaw+w*.01)
                yaw += w*.02
            else:
                self.fail('Direct Pure Pursuit lane change did not settle')
            self.assertLess(bx, 1.50)
            self.assertLess(max_overshoot, .012)

    def test_final_blind_braking(self):
        ctrl = Mock(final_mode=True, start_x=0., target_distance=9.9, start_imu_yaw=0.,
                    values=dict(imu_yaw=0.), final_lane_y=.01, final_vision_active=False,
                    axle_offset=.0395, final_preview=.75, approach_speed=.60)
        ctrl.fresh.return_value = False
        v, w = Task2Controller.final_approach(ctrl, 9.87, 0., 0.)
        self.assertLess(v, .6)
        self.assertAlmostEqual(w, 2*v*.01/(.75**2+.01**2))
        self.assertEqual(ctrl.final_lane_y, .01)
