#!/usr/bin/env python3
"""Closed-loop simulation evaluator with sampled tape and clearance estimates.

Reads true Gazebo world pose (native /world/<task>/pose/info),
filtered localization (/odometry/filtered), vision (/vision/lane), wheel commands
(/wheel_cmd), environment state (/environment/state), and FSM state (/navigation_state).
"""
import collections
import os
import json
import math
import statistics
import signal
import sys
import time
from pathlib import Path

import rclpy
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Imu
from geometry_msgs.msg import PoseStamped
from tf2_msgs.msg import TFMessage
from rclpy.qos import DurabilityPolicy, QoSProfile
import rosbag2_py as bag
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Float32, Float32MultiArray, String
import numpy as np
from gz.transport13 import Node as GazeboNode
from gz.msgs10.pose_v_pb2 import Pose_V
from visualization_msgs.msg import MarkerArray


def quat_to_yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def wheel_outer_corners(x: float, y: float, yaw: float):
    """Return world (x, y) of outer contact edges of rear wheels + front caster."""
    c, s = math.cos(yaw), math.sin(yaw)
    # Rear axle x=-0.0395, wheel radius=0.0325, wheel outer y=±(0.124 + 0.014)=±0.138
    # Front caster x=+0.09, outer y=±0.015
    local_pts = [
        (-0.0395 + 0.0325, +0.138),
        (-0.0395 - 0.0325, +0.138),
        (-0.0395 + 0.0325, -0.138),
        (-0.0395 - 0.0325, -0.138),
        (0.09, +0.015),
        (0.09, -0.015),
    ]
    return [(x + lx * c - ly * s, y + lx * s + ly * c) for lx, ly in local_pts]


def chassis_box_distance(x: float, y: float, yaw: float, ox: float, oy: float, half_obs=0.125):
    """Conservative gap from four separating axes of the two rectangles."""
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = x-ox, y-oy
    a, b = abs(c), abs(s)
    return max(0., abs(dx)-half_obs-.14*a-.138*b, abs(dy)-half_obs-.14*b-.138*a,
               abs(dx*c+dy*s)-.14-half_obs*(a+b),
               abs(dy*c-dx*s)-.138-half_obs*(a+b))


def finish_check(truth):
    """Require crossing x=10 and a stable, observed stop beyond the line."""
    if len(truth) < 2:
        return False
    last_t, x, y, yaw = truth[-1]
    tail = [p for p in truth if last_t-p[0] <= .5]
    return (x >= 10.0 and last_t-tail[0][0] >= .4
            and max(np.diff([p[0] for p in tail]), default=1.) <= .1
            and all(math.hypot(px-x, py-y) < .002 and abs(pa-yaw) < .01
                    for _, px, py, pa in tail))


def pose_errors(truth, estimates):
    """Compare relative poses over the same course interval, excluding idle time."""
    if len(truth) < 2 or len(estimates) < 2:
        return None
    g = np.array(truth, dtype=float)
    f = np.array(estimates, dtype=float)
    g[:, 1:3] -= g[0, 1:3].copy()
    f[:, 1:3] -= f[0, 1:3].copy()
    if np.any(np.diff(g[:, 0]) <= 0) or np.any(np.diff(f[:, 0]) <= 0):
        return None
    if g[-1, 1] < 9.8 or f[0, 0] > g[np.argmax(g[:, 1] >= 0.02), 0]:
        return None
    g[:, 3] = np.unwrap(g[:, 3])
    t = f[:, 0]
    ref = np.column_stack([np.interp(t, g[:, 0], a) for a in g[:, 1:].T])
    mask = (ref[:, 0] >= 0.02) & (ref[:, 0] <= 9.8)
    start = max(0, np.argmax(g[:, 1] >= 0.02) - 1)
    end = np.argmax(g[:, 1] >= 9.8)
    window = g[start:end+1, 0]
    if (len(window) < 2 or mask.sum() < 2 or np.diff(window).max() > 0.1
            or np.diff(t[mask]).max() > 0.1 or t[mask][0] > window[0] + 0.1
            or t[mask][-1] < window[-1] - 0.1):
        return None
    delta = f[mask, 1:] - ref[mask]
    distance = np.hypot(delta[:, 0], delta[:, 1])
    angle = np.arctan2(np.sin(delta[:, 2]), np.cos(delta[:, 2]))
    return dict(samples=len(distance), position_rmse_m=float(np.sqrt(np.mean(distance**2))),
                peak_m=float(distance.max()), yaw_rmse_rad=float(np.sqrt(np.mean(angle**2))))


class SimEvaluator(Node):
    def __init__(self, task: str, out_file: Path):
        super().__init__('sim_evaluator')
        self.task = task
        self.out_file = out_file

        self.start_y_world = 0.0 if task == 'task1' else -0.2
        self.state = 'SINGLE' if task == 'task1' else 'WAITING'
        self.state_history = []

        self.gt_pose = None
        self.gt_start = None
        self.filt_pose = None
        self.filt_start = None

        self.truth = []
        self.filtered = []
        self.pending = collections.deque()
        self.max_abs_lat_task1_gt = 0.0
        self.outer_tape_touches = 0
        self.middle_tape_touches_following = 0
        self.min_outer_tape_margin_m = float('inf')
        self.min_obs1_clearance_m = float('inf')
        self.min_obs2_clearance_m = float('inf')

        self.topic_counts = collections.Counter()
        self.vision_by_state = collections.defaultdict(
            lambda: {'total': 0, 'valid': 0, 'modes': collections.Counter()}
        )
        self.proc_ms = []
        self.vision_ts = []
        self.max_wheel_rad_s = 0.0
        self.done = False
        self.obstacle = False
        self.distance = None
        self.create_subscription(Bool, '/obstacle_detected', self._detect, 10)

        self.writer = None
        if len(sys.argv) > 3:
            self.writer = bag.SequentialWriter()
            self.writer.open(bag.StorageOptions(uri=sys.argv[3], storage_id='mcap'),
                             bag.ConverterOptions('', ''))
            channels = {
                '/odom': Odometry, '/imu': Imu, '/odometry/filtered': Odometry,
                '/tf': TFMessage, '/tf_static': TFMessage, '/evaluation/truth': PoseStamped,
                '/obstacle_distance': Float32, '/obstacle_detected': Bool,
                '/wheel_cmd': Float32MultiArray,
                '/vision/lane': String, '/navigation_state': String,
            }
            for i, (topic, cls) in enumerate(channels.items()):
                typename = cls.__module__.split('.')[0] + '/msg/' + cls.__name__
                self.writer.create_topic(bag.TopicMetadata(i, topic, typename, 'cdr'))
                if topic == '/evaluation/truth':
                    continue
                qos = (QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                       if topic == '/tf_static' else qos_profile_sensor_data)
                self.create_subscription(cls, topic, lambda msg, key=topic: self.record(key, msg), qos)

        if os.environ.get('CAPTURE_VISION') == '1':
            import cv2
            from sensor_msgs.msg import Image
            folder = self.out_file.parent/'frames'
            folder.mkdir(exist_ok=False)
            self.last_frame = -1.
            def capture(msg):
                t = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
                if t-self.last_frame < .055 or msg.encoding != 'bgr8':
                    return
                self.last_frame = t
                image = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
                cv2.imwrite(str(folder/f'{t:.6f}.jpg'), image[:, :3*msg.width].reshape(msg.height, msg.width, 3))
            self.create_subscription(Image, '/camera/processed', capture, qos_profile_sensor_data)

        gt_topic = f'/world/{task}/pose/info'
        self.gz = GazeboNode()
        if not self.gz.subscribe(Pose_V, gt_topic, self._on_gt):
            raise RuntimeError(f'Cannot subscribe to {gt_topic}')
        self.create_timer(0.01, self._drain_truth)
        self.create_subscription(Odometry, '/odometry/filtered', self._on_filt, 10)
        self.create_subscription(String, '/navigation_state', self._on_state, 10)
        self.create_subscription(String, '/vision/lane', self._on_vision, 10)
        self.create_subscription(Float32MultiArray, '/wheel_cmd', self._on_wheel, 10)
        self.create_subscription(MarkerArray, '/environment/markers', lambda _: self.topic_counts.update(['markers']), 10)
        self.create_subscription(String, '/environment/state', lambda _: self.topic_counts.update(['env_state']), 10)
        self.create_subscription(NavPath, '/localization/path', lambda _: self.topic_counts.update(['path']), 10)
        self.create_subscription(Float32, '/obstacle_distance', self._range, 10)

    def _range(self, msg):
        self.topic_counts['obs_dist'] += 1
        self.distance = float(msg.data) if math.isfinite(msg.data) else None

    def _detect(self, msg):
        self.obstacle = msg.data
        self.topic_counts['obs_detected'] += 1

    def record(self, topic, msg):
        self.writer.write(topic, serialize_message(msg), time.time_ns())

    def _on_gt(self, msg):
        # Transport callbacks run on a separate thread. Only enqueue immutable data.
        for pose in msg.pose:
            if pose.name == 'amr':
                stamp = msg.header.stamp
                self.pending.append((stamp.sec + stamp.nsec * 1e-9, pose.position.x,
                                     pose.position.y, quat_to_yaw(pose.orientation)))
                break

    def _drain_truth(self):
        while self.pending:
            t, x, y, yaw = self.pending.popleft()
            if self.truth and t <= self.truth[-1][0]:
                continue
            self.truth.append((t, x, y, yaw))
            if self.writer is not None:
                m = PoseStamped()
                m.header.frame_id = 'world'
                m.header.stamp.sec, m.header.stamp.nanosec = divmod(round(t*1e9), 10**9)
                m.pose.position.x, m.pose.position.y = x, y
                m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
                self.record('/evaluation/truth', m)
            self.topic_counts['gt_pose'] += 1
            if self.gt_start is None:
                self.gt_start = (x, y)
            self.gt_pose = (x, y, yaw)
            self._audit_geometry(x, y, yaw, progress=x - self.gt_start[0])

    def _audit_geometry(self, x: float, y: float, yaw: float, progress: float):
        corners = wheel_outer_corners(x, y, yaw)
        if self.task == 'task1':
            self.max_abs_lat_task1_gt = max(self.max_abs_lat_task1_gt, abs(y))
            for _, wy in corners:
                margin = 0.190 - abs(wy)
                self.min_outer_tape_margin_m = min(self.min_outer_tape_margin_m, margin)
                if margin <= 0.0:
                    self.outer_tape_touches += 1
        else:
            for _, wy in corners:
                margin = 0.390 - abs(wy)
                self.min_outer_tape_margin_m = min(self.min_outer_tape_margin_m, margin)
                if margin <= 0.0:
                    self.outer_tape_touches += 1
                # In steady lane-following states, check middle tape (y in [-0.01, +0.01])
                if self.state in ('FOLLOW_RIGHT', 'FOLLOW_RIGHT_FINAL', 'FINISHED') and wy >= -0.010:
                    self.middle_tape_touches_following += 1
                elif self.state == 'FOLLOW_LEFT' and wy <= 0.010:
                    self.middle_tape_touches_following += 1

            self.min_obs1_clearance_m = min(self.min_obs1_clearance_m, chassis_box_distance(x, y, yaw, 4.0, -0.2))
            self.min_obs2_clearance_m = min(self.min_obs2_clearance_m, chassis_box_distance(x, y, yaw, 8.0, 0.2))

    def _on_filt(self, msg: Odometry):
        self.topic_counts['odom_filtered'] += 1
        p = msg.pose.pose.position
        yaw = quat_to_yaw(msg.pose.pose.orientation)
        x, y = float(p.x), float(p.y)
        if self.filt_start is None:
            self.filt_start = (x, y)
        self.filt_pose = (x, y, yaw)
        stamp = msg.header.stamp
        self.filtered.append((stamp.sec + stamp.nanosec * 1e-9, x, y, yaw))

    def _on_state(self, msg: String):
        if msg.data != self.state:
            self.state = msg.data
            if self.gt_pose and self.gt_start:
                gx = round(self.gt_pose[0] - self.gt_start[0], 3)
                gy = round(self.gt_pose[1], 4)
            elif self.filt_pose and self.filt_start:
                gx = round(self.filt_pose[0] - self.filt_start[0], 3)
                gy = round(self.start_y_world + (self.filt_pose[1] - self.filt_start[1]), 4)
            else:
                gx, gy = 0.0, self.start_y_world
            self.state_history.append({'state': msg.data, 'progress_m': gx, 'world_y_m': gy,
                                       'detected': self.obstacle, 'range_m': self.distance})
            if msg.data in ('FINISHED', 'FAULT'):
                self.done = True

    def _on_vision(self, msg: String):
        self.topic_counts['vision_lane'] += 1
        if self.done or self.filt_pose is None or self.filt_start is None:
            return
        if (self.filt_pose[0] - self.filt_start[0]) < 0.02:
            return
        d = json.loads(msg.data)
        self.vision_ts.append(time.monotonic())
        st = self.vision_by_state[self.state]
        st['total'] += 1
        if d.get('valid'):
            st['valid'] += 1
        st['modes'][d.get('fusion_mode', 'unknown')] += 1
        if 'processing_ms' in d:
            self.proc_ms.append(float(d['processing_ms']))

    def _on_wheel(self, msg: Float32MultiArray):
        self.topic_counts['wheel_cmd'] += 1
        if msg.data:
            self.max_wheel_rad_s = max(self.max_wheel_rad_s, max(abs(v) for v in msg.data))

    def save(self):
        self._drain_truth()
        if self.writer is not None:
            self.writer.close()
        errors = pose_errors(self.truth, self.filtered)
        fps = 0.0
        if len(self.vision_ts) > 1 and (self.vision_ts[-1] - self.vision_ts[0]) > 0:
            fps = (len(self.vision_ts) - 1) / (self.vision_ts[-1] - self.vision_ts[0])
        res = {
            'task': self.task,
            'finish_verified': finish_check(self.truth),
            'gt_final_world_pose': [round(v, 4) for v in self.gt_pose] if self.gt_pose else None,
            'gt_progress_m': round(self.gt_pose[0] - self.gt_start[0], 4) if (self.gt_pose and self.gt_start) else None,
            'max_abs_lat_task1_gt_m': round(self.max_abs_lat_task1_gt, 4) if self.task == 'task1' and errors else None,
            'outer_tape_touches': self.outer_tape_touches if errors else None,
            'middle_tape_touches_following': self.middle_tape_touches_following if errors else None,
            'min_outer_tape_margin_m': round(self.min_outer_tape_margin_m, 4) if math.isfinite(self.min_outer_tape_margin_m) else None,
            'min_obs1_clearance_m': round(self.min_obs1_clearance_m, 4) if math.isfinite(self.min_obs1_clearance_m) else None,
            'min_obs2_clearance_m': round(self.min_obs2_clearance_m, 4) if math.isfinite(self.min_obs2_clearance_m) else None,
            'localization': errors,
            'max_localization_error_m': errors['peak_m'] if errors else None,
            'max_wheel_cmd_rad_s': round(self.max_wheel_rad_s, 2),
            'vision_fps': round(fps, 2),
            'proc_ms_mean': round(statistics.mean(self.proc_ms), 2) if self.proc_ms else None,
            'proc_ms_p95': round(sorted(self.proc_ms)[int(0.95 * len(self.proc_ms))], 2) if self.proc_ms else None,
            'state_history': self.state_history,
            'vision_by_state': {
                k: {
                    'valid': v['valid'],
                    'total': v['total'],
                    'pct': round(100.0 * v['valid'] / v['total'], 2) if v['total'] else 0.0,
                    'modes': dict(v['modes']),
                }
                for k, v in self.vision_by_state.items()
            },
            'topic_counts': dict(self.topic_counts),
        }
        self.out_file.parent.mkdir(parents=True, exist_ok=True)
        self.out_file.write_text(json.dumps(res, indent=2))
        print(json.dumps(res, indent=2), flush=True)


def main():
    task = sys.argv[1]
    out_file = Path(sys.argv[2])
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    node = SimEvaluator(task, out_file)
    try:
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.save()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
