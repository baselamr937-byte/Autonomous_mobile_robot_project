#!/usr/bin/env python3

import math
import time
from amr_runtime import run_node, TARGET_DISTANCE

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Float32, Int32, String
from nav_msgs.msg import Odometry


class DecisionMaking(Node):

    def __init__(self):
        super().__init__('decision_making')

        self.state = 'WAITING'

        self.values = {}
        self.timestamps = {}

        self.start_pose = None
        self.start_yaw = 0.0

        self.target_lane = 0
        self.target_y = 0.0

        self.lane_width = 0.40
        self.target_distance = TARGET_DISTANCE

        self.change_start_x = 0.0
        self.change_length = 1.25

        self.second_armed = False

        self.declare_parameter('odom_topic', '/odometry/filtered')
        odom_topic = self.get_parameter('odom_topic').value

        self.create_subscription(
            Odometry, odom_topic,
            self.odom_callback,
            10
        )

        self.create_subscription(
            Bool, '/obstacle_detected',
            lambda m: self.save('obstacle', m.data),
            10
        )

        self.create_subscription(
            Bool, '/obstacle_sensor_ok',
            lambda m: self.save('healthy', m.data),
            10
        )

        self.create_subscription(
            Float32, '/obstacle_distance',
            lambda m: self.save('distance', m.data),
            10
        )

        self.state_pub = self.create_publisher(
            String, '/navigation_state', 10
        )

        self.lane_pub = self.create_publisher(
            Int32, '/target_lane', 10
        )

        self.target_y_pub = self.create_publisher(
            Float32, '/target_lane_y', 10
        )

        self.change_x_pub = self.create_publisher(
            Float32, '/lane_change_start_x', 10
        )

        self.stop_pub = self.create_publisher(
            Bool, '/emergency_stop', 10
        )

        self.create_timer(0.02, self.update)

        self.get_logger().info(
            'Decision Making FSM Started'
        )

    def save(self, key, value):
        self.values[key] = value
        self.timestamps[key] = time.monotonic()

    def odom_callback(self, msg):

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        yaw = math.atan2(
            2.0 * (q.w*q.z + q.x*q.y),
            1.0 - 2.0 * (q.y*q.y + q.z*q.z)
        )

        self.save('pose', (p.x, p.y, yaw))

    def fresh(self, key):

        return (
            time.monotonic()
            - self.timestamps.get(key, -1e9)
        ) < 0.5

    def set_state(self, state):

        if state != self.state:

            self.get_logger().info(
                f'{self.state} --> {state}'
            )

            self.state = state

    def publish(self, stop=False):

        self.state_pub.publish(
            String(data=self.state)
        )

        self.lane_pub.publish(
            Int32(data=self.target_lane)
        )

        self.target_y_pub.publish(
            Float32(data=self.target_y)
        )

        self.change_x_pub.publish(
            Float32(data=self.change_start_x)
        )

        self.stop_pub.publish(
            Bool(data=stop)
        )

    def update(self):

        required = [
            'pose', 'obstacle',
            'healthy', 'distance'
        ]

        if not all(self.fresh(k) for k in required):
            self.publish(True)
            return

        if not self.values['healthy']:
            self.publish(True)
            return

        distance = self.values['distance']

        if math.isnan(distance) or distance <= 0.35:
            self.publish(True)
            return

        x, y, yaw = self.values['pose']

        if not all(math.isfinite(v)
                   for v in [x, y, yaw]):
            self.publish(True)
            return

        obstacle = self.values['obstacle']

        if self.start_pose is None:

            self.start_pose = (x, y)
            self.start_yaw = yaw

            self.target_y = y
            self.target_lane = 0

            self.set_state('FOLLOW_RIGHT')

        progress = x - self.start_pose[0]

        heading_error = math.atan2(
            math.sin(yaw - self.start_yaw),
            math.cos(yaw - self.start_yaw)
        )

        if self.state == 'FOLLOW_RIGHT':

            if obstacle:

                self.target_lane = 1

                self.target_y = (
                    self.start_pose[1]
                    + self.lane_width
                )

                self.change_start_x = x

                self.set_state('CHANGE_LEFT')

        elif self.state == 'CHANGE_LEFT':

            if (
                abs(y - self.target_y) <= 0.025
                and abs(heading_error) <= 0.10
                and x - self.change_start_x >= self.change_length - 0.05
            ):

                self.second_armed = not obstacle

                self.set_state('FOLLOW_LEFT')

        elif self.state == 'FOLLOW_LEFT':

            if not obstacle:
                self.second_armed = True

            if obstacle and self.second_armed:

                self.target_lane = 0
                self.target_y = self.start_pose[1]

                self.change_start_x = x

                self.set_state('CHANGE_RIGHT')

        elif self.state == 'CHANGE_RIGHT':

            if (
                abs(y - self.target_y) <= 0.025
                and abs(heading_error) <= 0.10
                and x - self.change_start_x >= self.change_length - 0.05
            ):

                self.set_state('FOLLOW_RIGHT_FINAL')

        elif self.state == 'FOLLOW_RIGHT_FINAL':

            if progress >= self.target_distance - 0.01:

                self.set_state('FINISHED')

            elif obstacle:

                self.publish(True)
                return

        if (
            progress >= self.target_distance
            and self.state != 'FINISHED'
        ):
            self.set_state('FAULT')

        self.publish(
            self.state in ['FINISHED', 'FAULT']
        )


def main(args=None):
    run_node(DecisionMaking, args)


if __name__ == '__main__':
    main()
