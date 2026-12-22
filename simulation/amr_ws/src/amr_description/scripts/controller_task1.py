#!/usr/bin/env python3

import math
import time
from amr_runtime import run_node, TARGET_DISTANCE

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32, Bool
from sensor_msgs.msg import Range, Imu
from nav_msgs.msg import Odometry


def get_yaw(q):
    return math.atan2(
        2.0 * (q.w*q.z + q.x*q.y),
        1.0 - 2.0 * (q.y*q.y + q.z*q.z)
    )


def wrap(angle):
    return math.atan2(
        math.sin(angle), math.cos(angle)
    )


class Controller(Node):

    def __init__(self):
        super().__init__('controller')

        self.values = {}
        self.timestamps = {}

        self.kp = 2.8
        self.ki = 0.04
        self.kd = 0.20
        self.kh = 2.6

        self.integral = 0.0
        self.previous_error = None
        self.derivative = 0.0

        self.declare_parameter('odom_topic', '/odometry/filtered')
        self.declare_parameter('cmd_topic', '/cmd_vel_controller')
        self.declare_parameter('cruise_speed', 0.62)
        self.declare_parameter('final_speed', 0.60)

        self.speed = float(self.get_parameter('cruise_speed').value)
        self.final_speed = float(self.get_parameter('final_speed').value)
        self.max_angular = 1.20

        self.target_distance = TARGET_DISTANCE

        self.start_pose = None
        self.start_yaw = None
        self.start_time = None
        self.finished = False
        self.final_approach = False

        self.last_good_lane = False
        self.last_report = -1
        self.max_deviation = 0.0

        self.create_subscription(
            Float32, '/lane_error',
            lambda m: self.save('lane', m.data), 10
        )

        self.create_subscription(
            Float32, '/heading_error',
            lambda m: self.save('heading', m.data), 10
        )

        self.create_subscription(
            Bool, '/lane_detected',
            lambda m: self.save('detected', m.data), 10
        )

        self.create_subscription(
            Range, '/ultrasonic/front',
            lambda m: self.save('range', m.range),
            qos_profile_sensor_data
        )

        self.create_subscription(
            Imu, '/imu',
            self.imu_callback,
            qos_profile_sensor_data
        )

        odom_topic = self.get_parameter('odom_topic').value
        cmd_topic = self.get_parameter('cmd_topic').value

        self.create_subscription(
            Odometry, odom_topic,
            self.odom_callback,
            10
        )

        self.cmd_pub = self.create_publisher(
            Twist, cmd_topic, 10
        )

        self.timer = self.create_timer(
            0.02, self.control_loop
        )

        self.get_logger().info(
            'Task 1 Autonomous Controller Started'
        )

    def save(self, key, value):
        self.values[key] = value
        self.timestamps[key] = time.monotonic()

    def imu_callback(self, msg):
        self.save('yaw', get_yaw(msg.orientation))
        self.save('yaw_rate', msg.angular_velocity.z)

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        self.save('odom', (p.x, p.y))

    def stop(self):
        self.integral = 0.0
        self.derivative = 0.0
        self.previous_error = None
        self.cmd_pub.publish(Twist())

    def fresh(self, key):
        return (
            time.monotonic()
            - self.timestamps.get(key, -1e9)
        ) < 0.5

    def control_loop(self):

        if self.finished:
            self.stop()
            return

        required = [
            'odom', 'yaw', 'yaw_rate',
            'range', 'detected'
        ]

        if not all(self.fresh(k) for k in required):
            self.stop()
            return

        distance = self.values['range']

        if math.isnan(distance) or distance < 0.35:
            self.stop()
            return

        x, y = self.values['odom']
        yaw = self.values['yaw']
        yaw_rate = self.values['yaw_rate']

        if not all(math.isfinite(v)
                   for v in [x, y, yaw, yaw_rate]):
            self.stop()
            return

        lane_valid = (
            self.values['detected']
            and self.fresh('lane')
            and self.fresh('heading')
            and math.isfinite(self.values['lane'])
            and math.isfinite(self.values['heading'])
        )

        if self.start_pose is None:

            if not lane_valid:
                self.stop()
                return

            self.start_pose = (x, y)
            self.start_yaw = yaw
            self.start_time = time.monotonic()

            self.get_logger().info(
                'Autonomous motion started'
            )

        progress = x - self.start_pose[0]
        lateral = y - self.start_pose[1]

        remaining = self.target_distance - progress

        self.max_deviation = max(
            self.max_deviation, abs(lateral)
        )

        if remaining <= 0.01:

            self.finished = True
            self.stop()

            self.get_logger().info(
                'TASK 1 COMPLETED'
            )

            self.get_logger().info(
                f'Distance: {progress:.3f} m'
            )

            self.get_logger().info(
                f'Max lateral deviation: '
                f'{self.max_deviation:.4f} m'
            )

            if self.start_time is not None:
                elapsed = time.monotonic() - self.start_time
                self.get_logger().info(
                    f'Execution time: {elapsed:.2f} s'
                )

            return

        # Stop if the robot deviates too far
        if abs(lateral) > 0.06:
            self.stop()
            return

        if lane_valid and not self.final_approach:

            error = self.values['lane']
            heading = self.values['heading']

            self.last_good_lane = (
                abs(error) < 0.03
                and abs(heading) < 0.08
            )

            dt = 0.02

            self.integral += error * dt

            self.integral = max(
                -0.2, min(0.2, self.integral)
            )

            if self.previous_error is None:
                self.previous_error = error

            raw_derivative = (
                error - self.previous_error
            ) / dt

            self.derivative = (
                0.85 * self.derivative
                + 0.15 * raw_derivative
            )

            angular = (
                self.kp * error
                + self.ki * self.integral
                + self.kd * self.derivative
                + self.kh * heading
                - 0.12 * yaw_rate
            )

            self.previous_error = error

        elif (
            remaining <= 1.0
            and self.last_good_lane
        ):

            if not self.final_approach:
                self.get_logger().info(
                    'Final approach using Odometry and IMU'
                )

            self.final_approach = True

            heading_error = wrap(
                self.start_yaw - yaw
            )

            angular = (
                -3.0 * lateral
                + 3.0 * heading_error
                - 0.12 * yaw_rate
            )

        else:
            self.stop()
            return

        angular = max(
            -self.max_angular,
            min(self.max_angular, angular)
        )

        speed = self.speed

        if self.final_approach:
            speed = self.final_speed

        brake_speed = max(0.08, math.sqrt(2.0 * 1.3 * max(0.0, remaining)))
        speed = min(speed, brake_speed)

        cmd = Twist()
        cmd.linear.x = speed
        cmd.angular.z = angular

        self.cmd_pub.publish(cmd)

        if int(progress) > self.last_report:

            self.last_report = int(progress)

            self.get_logger().info(
                f'Distance: {progress:.2f} m | '
                f'Remaining: {remaining:.2f} m | '
                f'Lateral: {lateral:.4f} m'
            )


def main(args=None):
    run_node(Controller, args, stop=True)


if __name__ == '__main__':
    main()
