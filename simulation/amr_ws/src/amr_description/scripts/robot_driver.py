#!/usr/bin/env python3
"""Differential-drive robot driver node with kinematics, slew-rate limits, and watchdog.

In simulation, converts controller velocity commands (/cmd_vel_controller) through the
differential-drive kinematic model, enforces physical wheel speed & acceleration limits
plus emergency-stop / deadman timeout safety, and forwards safe commands to /cmd_vel
while publishing individual wheel angular velocity targets on /wheel_cmd.

For physical hardware deployment, replace only the final /cmd_vel publish with a serial
link to the microcontroller motor controller.
"""

import math
import time

from amr_runtime import run_node
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool, Float32MultiArray


def clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


class RobotDriver(Node):
    def __init__(self):
        super().__init__('robot_driver')

        # Physical parameters matching robot.urdf & 210 RPM (21.99 rad/s) motors
        self.declare_parameter('wheel_separation', 0.248)
        self.declare_parameter('wheel_radius', 0.0325)
        self.declare_parameter('max_wheel_rad_s', 21.0)   # 200 RPM loaded cap (< 210 RPM no-load, 0.682 m/s rim)
        self.declare_parameter('max_linear_vel', 0.68)
        self.declare_parameter('max_angular_vel', 1.60)
        self.declare_parameter('max_linear_accel', 1.60)
        self.declare_parameter('max_angular_accel', 6.50)
        self.declare_parameter('watchdog_timeout_s', 0.45)

        self.L = float(self.get_parameter('wheel_separation').value)
        self.r = float(self.get_parameter('wheel_radius').value)
        self.max_w_wheel = float(self.get_parameter('max_wheel_rad_s').value)
        self.max_v = float(self.get_parameter('max_linear_vel').value)
        self.max_w = float(self.get_parameter('max_angular_vel').value)
        self.max_dv = float(self.get_parameter('max_linear_accel').value)
        self.max_dw = float(self.get_parameter('max_angular_accel').value)
        self.timeout_s = float(self.get_parameter('watchdog_timeout_s').value)

        self.target_v = 0.0
        self.target_w = 0.0
        self.cur_v = 0.0
        self.cur_w = 0.0
        self.last_cmd_time = -1e9
        self.estop = False
        self.last_tick = time.monotonic()

        self.create_subscription(Twist, '/cmd_vel_controller', self._on_cmd, 10)
        self.create_subscription(Bool, '/emergency_stop', self._on_estop, 10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.wheel_pub = self.create_publisher(Float32MultiArray, '/wheel_cmd', 10)

        self.create_timer(0.02, self._tick)  # 50 Hz actuation loop

        self.get_logger().info(
            f'Robot Driver Started (L={self.L:.3f} m, r={self.r:.4f} m, '
            f'max_wheel={self.max_w_wheel:.1f} rad/s)'
        )

    def _on_cmd(self, msg: Twist):
        v = float(msg.linear.x)
        w = float(msg.angular.z)
        if not (math.isfinite(v) and math.isfinite(w)):
            v, w = 0.0, 0.0
        self.target_v = clamp(v, -self.max_v, self.max_v)
        self.target_w = clamp(w, -self.max_w, self.max_w)
        self.last_cmd_time = time.monotonic()

    def _on_estop(self, msg: Bool):
        self.estop = bool(msg.data)

    def _tick(self):
        now = time.monotonic()
        dt = clamp(now - self.last_tick, 0.005, 0.1)
        self.last_tick = now

        timed_out = (now - self.last_cmd_time) > self.timeout_s
        if self.estop or timed_out or (abs(self.target_v) < 1e-4 and abs(self.target_w) < 1e-4):
            self.cur_v = 0.0
            self.cur_w = 0.0
        else:
            dv = clamp(self.target_v - self.cur_v, -self.max_dv * dt, self.max_dv * dt)
            dw = clamp(self.target_w - self.cur_w, -self.max_dw * dt, self.max_dw * dt)
            self.cur_v += dv
            self.cur_w += dw

        # Differential-drive inverse kinematics
        v_left = self.cur_v - 0.5 * self.cur_w * self.L
        v_right = self.cur_v + 0.5 * self.cur_w * self.L
        omega_left = v_left / self.r
        omega_right = v_right / self.r

        # Proportional saturation preserving turn curvature
        peak = max(abs(omega_left), abs(omega_right))
        if peak > self.max_w_wheel and peak > 1e-6:
            scale = self.max_w_wheel / peak
            omega_left *= scale
            omega_right *= scale
            # Forward kinematics back to (v, w)
            v_left = omega_left * self.r
            v_right = omega_right * self.r
            self.cur_v = 0.5 * (v_left + v_right)
            self.cur_w = (v_right - v_left) / self.L

        out = Twist()
        out.linear.x = self.cur_v
        out.angular.z = self.cur_w
        self.cmd_pub.publish(out)

        wheels = Float32MultiArray()
        wheels.data = [float(omega_left), float(omega_right)]
        self.wheel_pub.publish(wheels)

    def stop(self):
        self.cmd_pub.publish(Twist())
        wheels = Float32MultiArray()
        wheels.data = [0.0, 0.0]
        self.wheel_pub.publish(wheels)


def main(args=None):
    run_node(RobotDriver, args, stop=True)


if __name__ == '__main__':
    main()
