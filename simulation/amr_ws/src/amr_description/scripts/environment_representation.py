#!/usr/bin/env python3
"""Environment representation node publishing semantic state and RViz MarkerArray.

Combines fused localization (/odometry/filtered), camera lane perception (/vision/lane
or /lane_error + /heading_error), ultrasonic obstacle readings (/obstacle_distance,
/obstacle_detected), and FSM state (/navigation_state) into:
  - /environment/markers (visualization_msgs/MarkerArray) for 3D RViz visualization
  - /environment/state   (std_msgs/String, JSON) for logging & supervision
"""

import json
import math
import time

from amr_runtime import run_node
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String
from visualization_msgs.msg import Marker, MarkerArray


def quat_to_yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class EnvironmentRepresentation(Node):
    def __init__(self):
        super().__init__('environment_representation')

        self.declare_parameter('task', 'task1')
        self.declare_parameter('lane_width_m', 0.40)
        self.declare_parameter('ultrasonic_x_offset_m', 0.1335)

        self.task = self.get_parameter('task').value
        self.lane_width = float(self.get_parameter('lane_width_m').value)
        self.us_x = float(self.get_parameter('ultrasonic_x_offset_m').value)

        self.pose = None  # (x, y, yaw)
        self.lane_valid = False
        self.lane_error = 0.0       # ROS +left
        self.heading_error = 0.0    # ROS +left
        self.fusion_mode = 'none'
        self.target_lane = 'single' if self.task == 'task1' else 'right'
        self.nav_state = 'SINGLE' if self.task == 'task1' else 'WAITING'
        self.obs_dist = math.inf
        self.obs_detected = False
        self.last_lane_t = -1e9
        self.last_obs_t = -1e9

        self.create_subscription(Odometry, '/odometry/filtered', self._on_odom, 10)
        self.create_subscription(String, '/vision/lane', self._on_vision_json, 10)
        self.create_subscription(Float32, '/lane_error', self._on_lane_err, 10)
        self.create_subscription(Float32, '/heading_error', self._on_hdg_err, 10)
        self.create_subscription(Bool, '/lane_detected', self._on_lane_det, 10)
        self.create_subscription(Float32, '/obstacle_distance', self._on_obs_dist, 10)
        self.create_subscription(Bool, '/obstacle_detected', self._on_obs_det, 10)
        self.create_subscription(String, '/navigation_state', self._on_state, 10)

        self.marker_pub = self.create_publisher(MarkerArray, '/environment/markers', 10)
        self.state_pub = self.create_publisher(String, '/environment/state', 10)

        self.create_timer(0.1, self._publish)  # 10 Hz
        self.get_logger().info('Environment Representation Node Started')

    def _on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        self.pose = (float(p.x), float(p.y), quat_to_yaw(msg.pose.pose.orientation))

    def _on_vision_json(self, msg: String):
        try:
            d = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        self.lane_valid = bool(d.get('valid', False))
        self.target_lane = str(d.get('lane', self.target_lane))
        self.fusion_mode = str(d.get('fusion_mode', 'v1'))
        if self.lane_valid:
            self.lane_error = -float(d['lateral_error_m'])
            self.heading_error = -float(d['heading_error_rad'])
        self.last_lane_t = time.monotonic()

    def _on_lane_err(self, msg: Float32):
        if time.monotonic() - self.last_lane_t > 0.3:
            self.lane_error = float(msg.data)

    def _on_hdg_err(self, msg: Float32):
        if time.monotonic() - self.last_lane_t > 0.3:
            self.heading_error = float(msg.data)

    def _on_lane_det(self, msg: Bool):
        if time.monotonic() - self.last_lane_t > 0.3:
            self.lane_valid = bool(msg.data)
            self.fusion_mode = 'legacy' if self.lane_valid else 'none'

    def _on_obs_dist(self, msg: Float32):
        self.obs_dist = float(msg.data)
        self.last_obs_t = time.monotonic()

    def _on_obs_det(self, msg: Bool):
        self.obs_detected = bool(msg.data)

    def _on_state(self, msg: String):
        self.nav_state = msg.data

    def _to_odom(self, lx: float, ly: float) -> Point:
        rx, ry, ryaw = self.pose
        c, s = math.cos(ryaw), math.sin(ryaw)
        pt = Point()
        pt.x = rx + lx * c - ly * s
        pt.y = ry + lx * s + ly * c
        pt.z = 0.015
        return pt

    def _make_line(self, stamp, mid: int, ns: str, p0: Point, p1: Point, rgba, width: float):
        m = Marker()
        m.header.stamp = stamp
        m.header.frame_id = 'odom'
        m.ns = ns
        m.id = mid
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.scale.x = width
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        m.points = [p0, p1]
        return m

    def _publish(self):
        if self.pose is None:
            return
        stamp = self.get_clock().now().to_msg()
        markers = []

        # 1. Lane center & boundaries in odom frame (0.25 m -> 1.55 m ahead of robot)
        if self.lane_valid:
            slope = math.tan(self.heading_error)
            x0, x1 = 0.25, 1.55
            yc0 = self.lane_error + slope * x0
            yc1 = self.lane_error + slope * x1
            hw = 0.5 * self.lane_width
            markers.append(
                self._make_line(stamp, 1, 'lane_center', self._to_odom(x0, yc0), self._to_odom(x1, yc1), (0.1, 0.95, 0.2, 0.95), 0.025)
            )
            markers.append(
                self._make_line(stamp, 2, 'lane_bounds', self._to_odom(x0, yc0 + hw), self._to_odom(x1, yc1 + hw), (1.0, 0.65, 0.0, 0.95), 0.02)
            )
            markers.append(
                self._make_line(stamp, 3, 'lane_bounds', self._to_odom(x0, yc0 - hw), self._to_odom(x1, yc1 - hw), (1.0, 0.65, 0.0, 0.95), 0.02)
            )
        else:
            for mid, ns in ((1, 'lane_center'), (2, 'lane_bounds'), (3, 'lane_bounds')):
                m = Marker()
                m.header.stamp = stamp
                m.header.frame_id = 'odom'
                m.ns = ns
                m.id = mid
                m.action = Marker.DELETE
                markers.append(m)

        # 2. Perceived obstacle box ahead of ultrasonic sensor
        obs_xy = None
        obs_fresh = (time.monotonic() - self.last_obs_t) < 0.6
        if obs_fresh and math.isfinite(self.obs_dist) and 0.05 < self.obs_dist < 3.8:
            ox_local = self.us_x + self.obs_dist + 0.125
            opt = self._to_odom(ox_local, 0.0)
            obs_xy = [round(opt.x, 3), round(opt.y, 3)]
            m = Marker()
            m.header.stamp = stamp
            m.header.frame_id = 'odom'
            m.ns = 'obstacle'
            m.id = 10
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x = opt.x
            m.pose.position.y = opt.y
            m.pose.position.z = 0.15
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = 0.25, 0.25, 0.30
            if self.obs_detected:
                m.color.r, m.color.g, m.color.b, m.color.a = (0.95, 0.15, 0.15, 0.85)
            else:
                m.color.r, m.color.g, m.color.b, m.color.a = (0.95, 0.70, 0.10, 0.65)
            markers.append(m)
        else:
            m = Marker()
            m.header.stamp = stamp
            m.header.frame_id = 'odom'
            m.ns = 'obstacle'
            m.id = 10
            m.action = Marker.DELETE
            markers.append(m)

        # 3. Floating status HUD above robot
        txt = Marker()
        txt.header.stamp = stamp
        txt.header.frame_id = 'odom'
        txt.ns = 'hud'
        txt.id = 20
        txt.type = Marker.TEXT_VIEW_FACING
        txt.action = Marker.ADD
        txt.pose.position.x = self.pose[0]
        txt.pose.position.y = self.pose[1]
        txt.pose.position.z = 0.36
        txt.scale.z = 0.075
        txt.color.r, txt.color.g, txt.color.b, txt.color.a = (1.0, 1.0, 1.0, 0.95)
        obs_str = f'{self.obs_dist:.2f}m' if (obs_fresh and math.isfinite(self.obs_dist)) else 'clear'
        txt.text = f'{self.nav_state} | lane={self.target_lane} ({self.fusion_mode}) | obs={obs_str}'
        markers.append(txt)

        arr = MarkerArray()
        arr.markers = markers
        self.marker_pub.publish(arr)

        env_state = {
            'pose_odom': {
                'x': round(self.pose[0], 4),
                'y': round(self.pose[1], 4),
                'yaw': round(self.pose[2], 4),
            },
            'navigation_state': self.nav_state,
            'target_lane': self.target_lane,
            'lane_valid': self.lane_valid,
            'fusion_mode': self.fusion_mode,
            'lane_error_m': round(self.lane_error, 4) if self.lane_valid else None,
            'heading_error_rad': round(self.heading_error, 4) if self.lane_valid else None,
            'obstacle_detected': self.obs_detected,
            'obstacle_distance_m': round(self.obs_dist, 3) if (obs_fresh and math.isfinite(self.obs_dist)) else None,
            'obstacle_odom_xy': obs_xy,
        }
        self.state_pub.publish(String(data=json.dumps(env_state)))


def main(args=None):
    run_node(EnvironmentRepresentation, args)


if __name__ == '__main__':
    main()
