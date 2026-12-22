#!/usr/bin/env python3

import math
import time
from amr_runtime import run_node

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, Float32


class ObstacleDetection(Node):

    def __init__(self):
        super().__init__('obstacle_detection')

        self.declare_parameter(
            'detection_distance', 1.70
        )

        self.distance = math.nan
        self.last_update = None
        self.detected = True
        self.valid = False
        self.previous_state = None

        self.create_subscription(
            Range,
            '/ultrasonic/front',
            self.range_callback,
            qos_profile_sensor_data
        )

        self.obstacle_pub = self.create_publisher(
            Bool, '/obstacle_detected', 10
        )

        self.distance_pub = self.create_publisher(
            Float32, '/obstacle_distance', 10
        )

        self.health_pub = self.create_publisher(
            Bool, '/obstacle_sensor_ok', 10
        )

        self.create_timer(
            0.05, self.publish_state
        )

        self.get_logger().info(
            'Obstacle Detection Started'
        )

    def range_callback(self, msg):

        self.last_update = time.monotonic()
        self.distance = float(msg.range)

        self.valid = (
            math.isinf(self.distance)
            or (
                math.isfinite(self.distance)
                and msg.min_range <= self.distance
                <= msg.max_range
            )
        )

        threshold = self.get_parameter(
            'detection_distance'
        ).value

        if not self.valid:
            self.detected = True

        elif self.distance <= threshold:
            self.detected = True

        elif self.distance >= threshold + 0.2:
            self.detected = False

    def publish_state(self):

        healthy = (
            self.valid
            and self.last_update is not None
            and time.monotonic()
            - self.last_update < 0.5
        )

        detected = self.detected or not healthy

        self.obstacle_pub.publish(
            Bool(data=detected)
        )

        self.health_pub.publish(
            Bool(data=healthy)
        )

        self.distance_pub.publish(
            Float32(
                data=self.distance
                if healthy else math.nan
            )
        )

        if detected != self.previous_state:

            if not healthy:
                message = 'SENSOR NOT READY'

            elif detected:
                message = (
                    f'OBSTACLE DETECTED: '
                    f'{self.distance:.3f} m'
                )

            else:
                message = 'PATH CLEAR'

            self.get_logger().info(message)
            self.previous_state = detected


def main(args=None):
    run_node(ObstacleDetection, args)


if __name__ == '__main__':
    main()
