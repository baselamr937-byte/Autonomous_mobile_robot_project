"""Planar odometry with fixed-weight IMU heading correction."""
import math


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class ComplementaryPose:
    def __init__(self, x, y, yaw, wheel_weight=0.15):
        if not 0 <= wheel_weight <= 1:
            raise ValueError('odom_yaw_weight must be between 0 and 1')
        self.x, self.y, self.yaw = x, y, yaw
        self.wheel_weight = wheel_weight

    def advance(self, distance, turn, heading=None):
        predicted = wrap(self.yaw + turn)
        if heading is not None:
            residual = wrap(heading - predicted)
            predicted = wrap(predicted + (1 - self.wheel_weight) * residual)
        # Integrate signed travel along the midpoint of the fused heading change.
        mid = self.yaw + 0.5 * wrap(predicted - self.yaw)
        self.x += distance * math.cos(mid)
        self.y += distance * math.sin(mid)
        self.yaw = predicted

    def base_pose(self, offset):
        return (self.x + offset * (math.cos(self.yaw) - 1),
                self.y + offset * math.sin(self.yaw), self.yaw)
