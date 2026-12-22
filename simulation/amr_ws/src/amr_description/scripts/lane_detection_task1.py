#!/usr/bin/env python3

import math
import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, Bool


class LaneDetection(Node):

    def __init__(self):
        super().__init__('lane_detection')

        self.bridge = CvBridge()

        self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            qos_profile_sensor_data
        )

        self.lane_pub = self.create_publisher(
            Float32, '/lane_error', 10
        )

        self.heading_pub = self.create_publisher(
            Float32, '/heading_error', 10
        )

        self.detected_pub = self.create_publisher(
            Bool, '/lane_detected', 10
        )

        self.image_pub = self.create_publisher(
            Image, '/camera/processed', 10
        )

        self.camera_height = 0.17
        self.camera_pitch = math.radians(20)
        self.camera_fov = math.radians(60)
        self.camera_x = 0.06

        self.get_logger().info(
            'Lane Detection Started'
        )

    def image_callback(self, msg):

        frame = self.bridge.imgmsg_to_cv2(
            msg, desired_encoding='bgr8'
        )

        h, w = frame.shape[:2]

        gray = cv2.cvtColor(
            frame, cv2.COLOR_BGR2GRAY
        )

        mask = cv2.inRange(gray, 0, 70)

        fx = w / (
            2 * math.tan(self.camera_fov / 2)
        )

        cx = w / 2
        cy = h / 2

        ground_points = []
        image_points = []

        rows = [
            int(h * ratio)
            for ratio in [0.33, 0.39, 0.46, 0.52, 0.58]
        ]

        for row in rows:

            pixels = np.where(mask[row] > 0)[0]

            if len(pixels) == 0:
                continue

            groups = np.split(
                pixels,
                np.where(np.diff(pixels) > 1)[0] + 1
            )

            centers = [
                float(np.mean(g))
                for g in groups
                if 2 <= len(g) <= 80
            ]

            yn = (row - cy) / fx

            denominator = (
                math.sin(self.camera_pitch)
                + yn * math.cos(self.camera_pitch)
            )

            if denominator <= 0:
                continue

            depth = self.camera_height / denominator

            best_pair = None
            best_score = float('inf')

            for i in range(len(centers)):
                for j in range(i + 1, len(centers)):

                    left = centers[i]
                    right = centers[j]

                    lane_width = (
                        (right - left) * depth / fx
                    )

                    if not 0.28 <= lane_width <= 0.52:
                        continue

                    center = (left + right) / 2

                    score = (
                        abs(lane_width - 0.40)
                        + 0.2 * abs(center - cx) / w
                    )

                    if score < best_score:
                        best_score = score
                        best_pair = (left, right)

            if best_pair is None:
                continue

            left, right = best_pair
            center = (left + right) / 2

            x = self.camera_x + depth * (
                math.cos(self.camera_pitch)
                - yn * math.sin(self.camera_pitch)
            )

            y = -(center - cx) * depth / fx

            ground_points.append([x, y])
            image_points.append((int(center), row))

            cv2.circle(
                frame, (int(left), row),
                5, (0, 255, 0), -1
            )

            cv2.circle(
                frame, (int(right), row),
                5, (0, 255, 0), -1
            )

            cv2.circle(
                frame, (int(center), row),
                5, (0, 0, 255), -1
            )

        detected = len(ground_points) >= 3

        if detected:

            points = np.array(ground_points)

            slope, intercept = np.polyfit(
                points[:, 0],
                points[:, 1],
                1
            )

            lane_error = float(intercept)
            heading_error = math.atan(float(slope))

            self.lane_pub.publish(
                Float32(data=lane_error)
            )

            self.heading_pub.publish(
                Float32(data=heading_error)
            )

            for i in range(len(image_points) - 1):
                cv2.line(
                    frame,
                    image_points[i],
                    image_points[i + 1],
                    (0, 0, 255),
                    2
                )

            cv2.putText(
                frame,
                f'Lane Error: {lane_error:.3f} m',
                (15, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65, (0, 255, 0), 2
            )

            cv2.putText(
                frame,
                f'Heading Error: {heading_error:.3f} rad',
                (15, 60),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65, (0, 255, 0), 2
            )

        else:

            cv2.putText(
                frame,
                'LANE NOT DETECTED',
                (15, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7, (0, 0, 255), 2
            )

        self.detected_pub.publish(
            Bool(data=detected)
        )

        cv2.line(
            frame,
            (int(cx), 0),
            (int(cx), h - 1),
            (255, 0, 0),
            1
        )

        output = self.bridge.cv2_to_imgmsg(
            frame, encoding='bgr8'
        )

        output.header = msg.header

        self.image_pub.publish(output)


def main(args=None):

    rclpy.init(args=args)
    node = LaneDetection()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
