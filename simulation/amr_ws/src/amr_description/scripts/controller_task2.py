#!/usr/bin/env python3

import math
import time
from amr_runtime import run_node, TARGET_DISTANCE

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32, Bool, String


def wrap(angle):
    return math.atan2(
        math.sin(angle), math.cos(angle)
    )


def clamp(value, low, high):
    return max(low, min(high, value))


def pursuit_rate(speed, dx, dy, heading):
    """Track an odom-frame target displacement from the drive axle."""
    # Rotate the target into the robot frame. Positive lateral is left.
    lateral = dy * math.cos(heading) - dx * math.sin(heading)
    chord_sq = dx*dx + dy*dy
    if chord_sq < 1e-12:
        return 0.0
    return speed * 2.0 * lateral / chord_sq


class Task2Controller(Node):

    def __init__(self):
        super().__init__('controller_task2')

        self.values = {}
        self.timestamps = {}

        self.declare_parameter('odom_topic', '/odometry/filtered')
        self.declare_parameter('cmd_topic', '/cmd_vel_controller')
        self.declare_parameter('cruise_speed', 0.62)
        self.declare_parameter('change_speed', 0.52)
        self.declare_parameter('approach_speed', 0.60)

        self.start_x = None
        self.start_y = None
        self.start_yaw = None
        self.start_imu_yaw = None
        self.final_mode = False
        self.final_lane_y = None
        self.final_vision_active = None
        self.approach_distance = 1.8
        self.approach_speed = float(self.get_parameter('approach_speed').value)
        self.change_preview_far = self.declare_parameter('change_preview_far_m', 0.65).value
        self.change_preview_near = self.declare_parameter('change_preview_near_m', 0.35).value
        self.final_preview = self.declare_parameter('final_preview_m', 0.75).value
        self.axle_offset = self.declare_parameter('axle_to_base_m', 0.0395).value
        if not all(
            math.isfinite(d) and d > 0
            for d in (self.change_preview_far, self.change_preview_near, self.final_preview)
        ):
            raise ValueError('Pure Pursuit preview distances must be positive and finite')

        self.previous_state = None
        self.previous_error = None

        self.integral = 0.0
        self.derivative = 0.0

        self.kp = 2.8
        self.ki = 0.04
        self.kd = 0.20
        self.kh = 2.6

        self.speed = float(self.get_parameter('cruise_speed').value)
        self.change_speed = float(self.get_parameter('change_speed').value)
        self.max_angular = 1.40

        self.lane_width = 0.40
        self.change_length = 1.25
        self.target_distance = TARGET_DISTANCE

        self.last_report = -1
        self.start_time = None

        odom_topic = self.get_parameter('odom_topic').value
        cmd_topic = self.get_parameter('cmd_topic').value

        self.create_subscription(
            Odometry, odom_topic,
            self.odom_callback,
            10
        )

        self.create_subscription(
            Imu, '/imu',
            self.imu_callback,
            qos_profile_sensor_data
        )

        topics = [
            (Float32, '/lane_error', 'lane'),
            (Float32, '/heading_error', 'heading'),
            (Bool, '/lane_detected', 'detected'),
            (String, '/navigation_state', 'state'),
            (Float32, '/target_lane_y', 'target_y'),
            (Float32, '/lane_change_start_x', 'change_x'),
            (Bool, '/emergency_stop', 'stop'),
            (Float32, '/obstacle_distance', 'distance')
        ]

        for msg_type, topic, key in topics:
            self.create_subscription(
                msg_type,
                topic,
                lambda m, k=key: self.save(k, m.data),
                10
            )

        self.cmd_pub = self.create_publisher(
            Twist, cmd_topic, 10
        )

        self.create_timer(
            0.02, self.control_loop
        )

        self.get_logger().info(
            f'Task 2 PID + Direct Pure Pursuit started, previews '
            f'{self.change_preview_far:.2f}->{self.change_preview_near:.2f} m and {self.final_preview:.2f} m'
        )

    def save(self, key, value):
        self.values[key] = value
        self.timestamps[key] = time.monotonic()

    def fresh(self, key):
        return (
            time.monotonic()
            - self.timestamps.get(key, -1e9)
        ) < 0.5

    def odom_callback(self, msg):

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        yaw = math.atan2(
            2.0 * (q.w*q.z + q.x*q.y),
            1.0 - 2.0 * (q.y*q.y + q.z*q.z)
        )

        self.save('pose', (p.x, p.y, yaw))

    def imu_callback(self, msg):

        q = msg.orientation

        yaw = math.atan2(
            2.0 * (q.w*q.z + q.x*q.y),
            1.0 - 2.0 * (q.y*q.y + q.z*q.z)
        )

        self.save('imu_yaw', yaw)
        self.save('yaw_rate', msg.angular_velocity.z)

    def reset_pid(self):
        self.integral = 0.0
        self.derivative = 0.0
        self.previous_error = None

    def stop(self):
        self.reset_pid()
        self.cmd_pub.publish(Twist())

    def lane_change(self, y, yaw):
        """Direct Pure Pursuit toward a lookahead point on the target lane center."""
        target = self.values['target_y']
        axle_y = y - self.axle_offset * math.sin(yaw)
        dy = target - axle_y
        frac = min(1.0, abs(dy) / self.lane_width)
        preview = self.change_preview_near + (self.change_preview_far - self.change_preview_near) * frac
        return self.change_speed, pursuit_rate(self.change_speed, preview, dy, yaw)

    def follow_lane(self, x, y, yaw, yaw_rate):

        target_y = self.values['target_y']

        odom_error = target_y - y

        odom_heading = wrap(
            self.start_yaw - yaw
        )

        vision_valid = (
            self.fresh('detected')
            and self.values.get('detected', False)
            and self.fresh('lane')
            and self.fresh('heading')
        )

        if vision_valid:

            vision_error = self.values['lane']
            vision_heading = self.values['heading']

            vision_valid = (
                math.isfinite(vision_error)
                and math.isfinite(vision_heading)
                and abs(vision_error - odom_error) < 0.08
                and abs(vision_heading - odom_heading) < 0.20
            )

        if vision_valid:

            error = (
                0.8 * vision_error
                + 0.2 * odom_error
            )

            heading = (
                0.8 * vision_heading
                + 0.2 * odom_heading
            )

        else:

            # Localization fallback
            error = odom_error
            heading = odom_heading

        dt = 0.02

        self.integral = clamp(
            self.integral + error*dt,
            -0.2, 0.2
        )

        if self.previous_error is None:
            self.previous_error = error

        raw_derivative = (
            error - self.previous_error
        ) / dt

        self.derivative = (
            0.85*self.derivative
            + 0.15*raw_derivative
        )

        angular = (
            self.kp*error
            + self.ki*self.integral
            + self.kd*self.derivative
            + self.kh*heading
            - 0.12*yaw_rate
        )

        self.previous_error = error

        speed = self.speed

        if not vision_valid:
            speed = min(self.speed, 0.38)

        remaining = (
            self.target_distance
            - (x - self.start_x)
        )

        brake_speed = max(0.08, math.sqrt(2.0 * 1.3 * max(0.0, remaining)))
        speed = min(speed, brake_speed)

        return speed, angular

    def final_approach(self, x, y, yaw):

        if not self.final_mode:

            self.final_mode = True
            self.final_lane_y = None
            self.reset_pid()

            self.get_logger().info(
                'FINAL APPROACH: Vision + Odom + IMU'
            )

        remaining = max(
            0.0,
            self.target_distance - (x - self.start_x)
        )

        imu_heading = wrap(
            self.values['imu_yaw']
            - self.start_imu_yaw
        )

        # Check camera validity

        vision_valid = (
            self.fresh('detected')
            and self.values.get('detected', False)
            and self.fresh('lane')
            and self.fresh('heading')
        )

        if vision_valid:

            vision_error = self.values['lane']
            vision_heading = self.values['heading']

            vision_valid = (
                math.isfinite(vision_error)
                and math.isfinite(vision_heading)
                and abs(vision_error) < 0.10
                and abs(vision_heading) < 0.15
                and abs(imu_heading) < 0.15
                and abs(
                    vision_error - (self.start_y - y)
                ) < 0.12
            )

        # Estimate lane center in odometry frame

        if vision_valid:

            measured_center = (
                y + vision_error * math.cos(imu_heading)
            )

            if self.final_lane_y is None:
                self.final_lane_y = measured_center
            else:
                self.final_lane_y = (
                    0.85 * self.final_lane_y
                    + 0.15 * measured_center
                )
        elif self.final_lane_y is None:
            self.final_lane_y = self.start_y

        # Report sensor transition

        if vision_valid != self.final_vision_active:

            self.final_vision_active = vision_valid

            if vision_valid:

                self.get_logger().info(
                    'FINAL: Camera lane correction active'
                )

            else:

                self.get_logger().info(
                    'FINAL: Holding estimated lane center '
                    f'{self.final_lane_y:.4f} m'
                )

        # Extend the estimated lane center through the finish. Steering slows
        # with the actual commanded speed as the robot brakes.
        brake_speed = max(0.08, math.sqrt(2.0 * 1.3 * remaining))
        speed = min(self.approach_speed, brake_speed)
        axle_y = y - self.axle_offset * math.sin(yaw)
        angular = pursuit_rate(speed, self.final_preview, self.final_lane_y - axle_y, yaw)
        return speed, angular

    def control_loop(self):

        required = [
            'pose', 'yaw_rate', 'imu_yaw',
            'state', 'target_y',
            'change_x', 'stop', 'distance'
        ]

        if not all(
            self.fresh(k) for k in required
        ):
            self.stop()
            return

        state = self.values['state']

        if state != self.previous_state:

            self.reset_pid()

            self.get_logger().info(
                f'Navigation State: {state}'
            )

            if (
                state == 'FINISHED'
                and self.start_time is not None
            ):

                elapsed = (
                    time.monotonic()
                    - self.start_time
                )

                self.get_logger().info(
                    'TASK 2 COMPLETED'
                )

                self.get_logger().info(
                    f'Execution time: {elapsed:.2f} s'
                )

            self.previous_state = state

        if (
            self.values['stop']
            or state in ['WAITING', 'FINISHED', 'FAULT']
        ):
            self.stop()
            return

        distance = self.values['distance']

        if math.isnan(distance) or distance <= 0.35:
            self.stop()
            return

        x, y, yaw = self.values['pose']
        yaw_rate = self.values['yaw_rate']

        if not all(math.isfinite(v) for v in [
            x, y, yaw, yaw_rate,
            self.values['imu_yaw'],
            self.values['target_y'],
            self.values['change_x']
        ]):
            self.stop()
            return

        if self.start_x is None:

            if state != 'FOLLOW_RIGHT':
                self.stop()
                return

            self.start_x = x
            self.start_y = y
            self.start_yaw = yaw
            self.start_imu_yaw = self.values['imu_yaw']
            self.start_time = time.monotonic()

            self.get_logger().info(
                'Autonomous motion started'
            )

        progress = x - self.start_x

        # Road boundary protection
        if (
            y < self.start_y - 0.065
            or y > self.start_y + 0.465
        ):
            self.stop()
            return

        if state in [
            'CHANGE_LEFT', 'CHANGE_RIGHT'
        ]:

            if x - self.values['change_x'] > self.change_length + 0.5:
                self.stop()
                return

            speed, angular = self.lane_change(
                y, yaw
            )

        elif state in [
            'FOLLOW_RIGHT',
            'FOLLOW_LEFT',
            'FOLLOW_RIGHT_FINAL'
        ]:

            remaining = (
                self.target_distance - progress
            )

            if (
                state == 'FOLLOW_RIGHT_FINAL'
                and remaining <= self.approach_distance
            ):

                speed, angular = self.final_approach(
                    x, y, yaw
                )

            else:

                speed, angular = self.follow_lane(
                    x, y, yaw, yaw_rate
                )

        else:
            self.stop()
            return

        angular = clamp(
            angular,
            -self.max_angular,
            self.max_angular
        )

        cmd = Twist()
        cmd.linear.x = speed
        cmd.angular.z = angular

        self.cmd_pub.publish(cmd)

        if int(progress) > self.last_report:

            self.last_report = int(progress)

            self.get_logger().info(
                f'Distance: {progress:.2f} m | '
                f'Y: {y:.3f} m | '
                f'Obstacle: {distance:.2f} m | '
                f'State: {state}'
            )


def main(args=None):
    run_node(Task2Controller, args, stop=True)


if __name__ == '__main__':
    main()
