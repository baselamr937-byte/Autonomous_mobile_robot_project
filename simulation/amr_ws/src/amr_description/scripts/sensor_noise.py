#!/usr/bin/env python3
"""Optional simulation measurement errors. Never commands or moves the vehicle."""
import math
import random

from amr_runtime import run_node
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from complementary import wrap


def seconds(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class SensorNoise(Node):
    def __init__(self):
        super().__init__('sensor_noise')
        param = lambda key, default: self.declare_parameter(key, default).value
        seed = param('seed', 443)
        self.gyro = random.Random(seed)
        self.encoder = random.Random(seed+1)
        self.sigma = param('yaw_std_rad', 0.003)
        self.bias = param('gyro_bias_rad_s', 0.0005)
        self.rate_std = param('gyro_std_rad_s', 0.005)
        self.tick = 2*math.pi*0.0325 / param('ticks_per_rev', 1024)
        self.scale = param('encoder_scale_error', 0.001)
        self.slip = param('slip_fraction', 0.02)
        self.prev = self.start = None
        self.x = self.y = self.yaw = self.travel = 0.
        self.remainder = [0., 0.]
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu', 10)
        self.create_subscription(Odometry, '/sim/odom', self.wheels, qos_profile_sensor_data)
        self.create_subscription(Imu, '/sim/imu', self.inertial, qos_profile_sensor_data)

    def inertial(self, msg):
        t = seconds(msg)
        if self.start is None:
            self.start = t
        err = self.bias*(t-self.start) + self.gyro.gauss(0, self.sigma)
        c, s = math.cos(err/2), math.sin(err/2)
        q = msg.orientation
        q.x, q.y = c*q.x-s*q.y, s*q.x+c*q.y
        q.z, q.w = c*q.z+s*q.w, c*q.w-s*q.z
        msg.angular_velocity.z += self.bias + self.gyro.gauss(0, self.rate_std)
        msg.orientation_covariance[8] = self.sigma**2
        msg.angular_velocity_covariance[8] = self.rate_std**2
        self.imu_pub.publish(msg)

    def wheels(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        t, a = seconds(msg), 2*math.atan2(q.z, q.w)
        raw = (t, p.x, p.y, a)
        if self.prev is None:
            self.x, self.y, self.yaw = p.x, p.y, a
        else:
            t0, x, y, yaw = self.prev
            if t <= t0:
                return
            da = wrap(a-yaw)
            ds = (p.x-x)*math.cos(yaw+da/2) + (p.y-y)*math.sin(yaw+da/2)
            self.travel += abs(ds)
            # Short wheel over-read bursts emulate wheelspin in measurements only.
            slip = self.slip if self.travel % 3.0 > 2.75 else 0.
            wheels = []
            for i, sign in enumerate((-1, 1)):
                length = ds + sign * 0.124*da
                scale = 1 + sign*self.scale + slip + self.encoder.gauss(0, 0.002)
                exact = length*scale + self.remainder[i]
                measured = round(exact/self.tick)*self.tick
                self.remainder[i] = exact-measured
                wheels.append(measured)
            distance = sum(wheels)/2
            turn = (wheels[1]-wheels[0])/0.248
            self.x += distance*math.cos(self.yaw+turn/2)
            self.y += distance*math.sin(self.yaw+turn/2)
            self.yaw = wrap(self.yaw+turn)
            msg.twist.twist.linear.x = distance/(t-t0)
            msg.twist.twist.angular.z = turn/(t-t0)
        self.prev = raw
        p.x, p.y = self.x, self.y
        q.z, q.w = math.sin(self.yaw/2), math.cos(self.yaw/2)
        self.odom_pub.publish(msg)


def main(args=None):
    run_node(SensorNoise, args)


if __name__ == '__main__':
    main()
