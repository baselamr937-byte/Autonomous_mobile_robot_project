#!/usr/bin/env python3

import math
from amr_runtime import run_node

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range


class UltrasonicConverter(Node):

    def __init__(self):
        super().__init__('ultrasonic_converter')

        self.subscription = self.create_subscription(
            LaserScan,
            '/ultrasonic/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.publisher = self.create_publisher(
            Range,
            '/ultrasonic/front',
            10
        )

        self.get_logger().info(
            'Ultrasonic converter started'
        )

    def scan_callback(self, msg):

        valid_ranges = [
            r for r in msg.ranges
            if math.isfinite(r)
            and msg.range_min <= r <= msg.range_max
        ]

        if any(r == -math.inf for r in msg.ranges):
            distance = -math.inf
        elif valid_ranges:
            distance = min(valid_ranges)
        elif any(r == math.inf for r in msg.ranges):
            distance = math.inf
        else:
            distance = math.nan

        output = Range()

        output.header = msg.header
        output.radiation_type = Range.ULTRASOUND
        output.field_of_view = math.radians(15)
        output.min_range = 0.02
        output.max_range = 4.0
        output.range = float(distance)

        self.publisher.publish(output)


def main(args=None):
    run_node(UltrasonicConverter, args)


if __name__ == '__main__':
    main()
