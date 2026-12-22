"""Offline regressions for the simulation scoring rules."""
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock
from evaluate_sim import finish_check, chassis_box_distance

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/amr_description/scripts'))
from decision_making import DecisionMaking


class TestVerification(unittest.TestCase):
    def test_stop(self):
        poses = [(i/50, 10.01, 0., 0.) for i in range(30)]
        self.assertTrue(finish_check(poses))
        self.assertFalse(finish_check(poses[:5]))
        self.assertFalse(finish_check(poses[:6] + poses[20:]))
        self.assertFalse(finish_check([(t, 9.999, y, a) for t,x,y,a in poses]))
        self.assertFalse(finish_check([(t, x+t, y, a) for t,x,y,a in poses]))

    def test_overlapping_boxes(self):
        self.assertEqual(chassis_box_distance(4, -.2, .7, 4, -.2), 0.)
        self.assertAlmostEqual(chassis_box_distance(4, .2, 0, 4, -.2), .137)

    def test_lane_change_needs_sensor(self):
        for position in (1., 2., 4., 6.):
            for detected in (True, False):
                node = Mock(state='FOLLOW_RIGHT', start_pose=(0.,0.), start_yaw=0., lane_width=.4,
                            target_distance=9.9, values=dict(healthy=True, distance=1.5,
                            obstacle=detected, pose=(position,0.,0.)))
                DecisionMaking.update(node)
                if detected:
                    node.set_state.assert_called_once_with('CHANGE_LEFT')
                else:
                    node.set_state.assert_not_called()
