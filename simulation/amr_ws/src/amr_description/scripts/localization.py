#!/usr/bin/env python3
"""Sensor-fusion localization node fusing wheel odometry (/odom) and IMU (/imu).

Publishes:
  - /odometry/filtered (nav_msgs/Odometry)
  - /robot_pose        (geometry_msgs/PoseStamped)
  - /localization/path (nav_msgs/Path)
"""

import math
from collections import deque

from complementary import ComplementaryPose, wrap

from amr_runtime import run_node
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def quat_to_yaw(q) -> float:
    norm = q.w**2 + q.x**2 + q.y**2 + q.z**2
    if norm < 1e-12 or not math.isfinite(norm):
        return math.nan
    return math.atan2(2 * (q.w*q.z + q.x*q.y), norm - 2 * (q.y*q.y + q.z*q.z))


def timestamp(msg):
    stamp = msg.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class StartupHeading:
    """Align heading while stationary. Optionally remove integrated gyro drift."""

    def __init__(self, integrated=False):
        self.integrated = integrated
        self.moving = False
        self.count = 0
        self.mean_time = self.mean_angle = self.bias = 0.
        self.anchor = None

    def observe(self, sample):
        t, yaw, rate, _ = sample
        if self.moving or rate is None or abs(rate) > .04 or self.count >= 600:
            return
        if self.anchor is None:
            self.anchor = yaw
        delta = wrap(yaw-self.anchor)
        if abs(delta) > .08:
            return
        self.count += 1
        self.mean_time += (t-self.mean_time)/self.count
        self.mean_angle += (delta-self.mean_angle)/self.count
        if self.integrated:
            self.bias += (rate-self.bias)/self.count

    def reference(self, t):
        drift = self.bias if self.count >= 100 else 0.
        return self.anchor+self.mean_angle+drift*(t-self.mean_time)*1e-9


class LocalizationNode(Node):
    def __init__(self):
        super().__init__('localization')

        self.path_step = self.declare_parameter('path_min_step_m', 0.05).value
        self.offset = self.declare_parameter('axle_to_base_m', 0.0395).value
        self.weight = self.declare_parameter('odom_yaw_weight', 0.15).value
        self.pose = None
        self.last_odom = None
        self.samples = deque(maxlen=100)
        self.last_imu_stamp = -1
        self.imu_offset = None
        self.startup = StartupHeading(self.declare_parameter('integrated_heading', False).value)

        self.path_msg = Path()
        self.path_msg.header.frame_id = 'odom'
        self.last_path_xy = None

        self.create_subscription(Odometry, '/odom', self._on_odom, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu', self._on_imu, qos_profile_sensor_data)

        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        # Separate the raw wheel reference from the filtered base frame.
        origin = TransformStamped()
        origin.header.frame_id = 'odom'
        origin.child_frame_id = 'wheel_odom'
        origin.transform.translation.x = -self.offset
        origin.transform.rotation.w = 1.0
        self.static_tf.sendTransform(origin)
        self.odom_pub = self.create_publisher(Odometry, '/odometry/filtered', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/robot_pose', 10)
        self.path_pub = self.create_publisher(Path, '/localization/path', 10)

        self.get_logger().info(f'Complementary fusion started with wheel weight {self.weight:.2f}')

    def _on_imu(self, msg: Imu):
        t = timestamp(msg)
        yaw = quat_to_yaw(msg.orientation)
        var = msg.orientation_covariance[8]
        if (t <= self.last_imu_stamp or msg.orientation_covariance[0] < 0
                or not math.isfinite(yaw) or not math.isfinite(var) or var < 0):
            return
        rate = msg.angular_velocity.z
        if msg.angular_velocity_covariance[0] < 0 or not math.isfinite(rate):
            rate = None
        self.samples.append((t, yaw, rate, var))
        self.last_imu_stamp = t

    def _on_odom(self, msg: Odometry):
        t = timestamp(msg)
        p = msg.pose.pose.position
        yaw = quat_to_yaw(msg.pose.pose.orientation)
        vx, wz = msg.twist.twist.linear.x, msg.twist.twist.angular.z
        if not all(math.isfinite(v) for v in (p.x, p.y, yaw, vx, wz)):
            return
        distance = turn = 0.0
        if self.pose is None:
            self.initial_yaw = yaw
            self.pose = ComplementaryPose(p.x, p.y, yaw, self.weight)
        else:
            prev_t, x0, y0, yaw0 = self.last_odom
            if t <= prev_t:
                return
            turn = wrap(yaw - yaw0)
            mid = yaw0 + turn / 2
            distance = (p.x - x0)*math.cos(mid) + (p.y - y0)*math.sin(mid)
            if abs(distance) > 1e-5 or abs(turn) > 1e-4:
                self.startup.moving = True
        self.last_odom = (t, p.x, p.y, yaw)

        # Consume each sample at most once. Keep future samples for the next tick.
        sample = None
        while self.samples and self.samples[0][0] <= t:
            sample = self.samples.popleft()
            if t - sample[0] <= 30_000_000:
                self.startup.observe(sample)
        aligned = None
        if sample and t - sample[0] <= 30_000_000:
            ti, heading, rate, _ = sample
            if rate is not None:
                heading += rate * ((t - ti) * 1e-9)
            if self.startup.count >= 10:
                self.imu_offset = self.initial_yaw - self.startup.reference(t)
                if self.startup.moving:
                    aligned = heading + self.imu_offset
            elif self.imu_offset is None:
                self.imu_offset = wrap(self.pose.yaw + turn - heading)
            else:
                aligned = heading + self.imu_offset
            if aligned is not None and rate is not None and self.weight < 1:
                wz = rate - (self.startup.bias if self.startup.count >= 100 else 0.0)

        self.pose.advance(distance, turn, aligned)
        self.x, self.y, self.yaw = self.pose.base_pose(self.offset)
        self._publish(msg.header, vx, wz)

    def _publish(self, header, vx, wz):
        half = 0.5 * self.yaw
        qz = math.sin(half)
        qw = math.cos(half)

        odom = Odometry()
        odom.header.stamp = header.stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        # Fixed nominal pose variances from the original complementary node.
        odom.pose.covariance[0] = odom.pose.covariance[7] = 0.002
        odom.pose.covariance[35] = 0.001
        for index in (14, 21, 28):
            odom.pose.covariance[index] = 1e6
            odom.twist.covariance[index] = 1e6
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = self.offset * wz
        odom.twist.twist.angular.z = wz
        odom.twist.covariance[0] = 0.005
        odom.twist.covariance[35] = 0.002
        odom.twist.covariance[7] = self.offset**2 * 0.002
        odom.twist.covariance[11] = odom.twist.covariance[31] = self.offset * 0.002
        self.odom_pub.publish(odom)
        transform = TransformStamped()
        transform.header = odom.header
        transform.child_frame_id = odom.child_frame_id
        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        transform.transform.rotation = odom.pose.pose.orientation
        self.tf.sendTransform(transform)

        pose_st = PoseStamped()
        pose_st.header = odom.header
        pose_st.pose = odom.pose.pose
        self.pose_pub.publish(pose_st)

        if self.last_path_xy is None or math.hypot(
            self.x - self.last_path_xy[0], self.y - self.last_path_xy[1]
        ) >= self.path_step:
            self.last_path_xy = (self.x, self.y)
            self.path_msg.header.stamp = header.stamp
            self.path_msg.poses.append(pose_st)
            if len(self.path_msg.poses) > 1000:
                self.path_msg.poses = self.path_msg.poses[-1000:]
            self.path_pub.publish(self.path_msg)


def main(args=None):
    run_node(LocalizationNode, args)


if __name__ == '__main__':
    main()
