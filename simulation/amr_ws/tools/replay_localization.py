#!/usr/bin/env python3
"""Read MCAP locally, feed only sensor messages to the production estimator."""
from collections import Counter, deque
import json
from pathlib import Path
import sys

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
import rosbag2_py as bag
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/amr_description/scripts'))
from localization import StartupHeading, LocalizationNode, quat_to_yaw, timestamp
from evaluate_sim import pose_errors


class Replay:
    _on_imu = LocalizationNode._on_imu
    _on_odom = LocalizationNode._on_odom

    def __init__(self):
        self.samples = deque(maxlen=100)
        self.last_imu_stamp = -1
        self.imu_offset = self.pose = self.last_odom = None
        self.weight = 0.15
        self.offset = .0395
        self.results = []

    def _publish(self, header, vx, wz):
        t = header.stamp.sec + header.stamp.nanosec * 1e-9
        self.results.append((t, self.x, self.y, self.yaw))


def replay(path):
    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=str(path), storage_id='mcap'), bag.ConverterOptions('', ''))
    types = {'/imu': Imu, '/odom': Odometry, '/odometry/filtered': Odometry,
             '/evaluation/truth': PoseStamped, '/tf': TFMessage, '/tf_static': TFMessage}
    counts = Counter()
    truth, live, sensors = [], [], []
    edges = set()
    transforms = {}
    while reader.has_next():
        key, data, _ = reader.read_next()
        if key not in types:
            continue
        msg = deserialize_message(data, types[key])
        counts[key] += 1
        if key in ('/tf', '/tf_static'):
            for tf in msg.transforms:
                edge = (tf.header.frame_id, tf.child_frame_id)
                edges.add(edge)
                if edge == ('odom', 'base_link'):
                    v = tf.transform.translation
                    transforms[timestamp(tf)] = (v.x, v.y, quat_to_yaw(tf.transform.rotation))
                if edge == ('odom', 'wheel_odom') and abs(tf.transform.translation.x+.0395)>1e-8:
                    raise ValueError('Incorrect axle offset')
        elif key in ('/imu', '/odom'):
            sensors.append((timestamp(msg), key, msg))
        else:
            p = msg.pose if key == '/evaluation/truth' else msg.pose.pose
            rows = truth if key == '/evaluation/truth' else live
            rows.append((timestamp(msg)*1e-9, p.position.x, p.position.y, quat_to_yaw(p.orientation)))
    expected = {('odom', 'base_link'), ('odom', 'wheel_odom'), ('wheel_odom', 'wheel_axle')}
    if not expected <= edges or not live or not counts['/imu'] or not counts['/odom']:
        raise ValueError(f'Incomplete recording {counts} {edges}')
    matched = 0
    for t, *pose in live:
        tf = transforms.get(round(t*1e9))
        if tf is not None:
            if max(abs(a-b) for a,b in zip(tf, pose)) > 1e-8:
                raise ValueError('TF and filtered pose disagree')
            matched += 1
    if matched < .95*len(live):
        raise ValueError('Insufficient TF coverage')
    node = Replay()
    node.startup = StartupHeading(any(key == '/imu' and msg.orientation_covariance[8] > 0
                                       for _, key, msg in sensors))
    for t, key, msg in sorted(sensors, key=lambda row: row[:2]):
        if t < round(live[0][0]*1e9):
            continue
        if key == '/imu':
            node._on_imu(msg)
        else:
            node._on_odom(msg)
    result = dict(recorded=pose_errors(truth, live), replayed=pose_errors(truth, node.results),
                  matched_transforms=matched, topics=counts)
    if not result['recorded'] or not result['replayed']:
        raise ValueError('Incomplete course coverage')
    return result


if __name__ == '__main__':
    print(json.dumps({name: replay(name) for name in sys.argv[1:]}, indent=2))
