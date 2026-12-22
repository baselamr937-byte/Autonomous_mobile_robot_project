#!/usr/bin/env python3
"""Dual-lookahead ROS 2 adapter for the unchanged ESP32_CAM_Vision V1 detector.

Supports both:
  - Gazebo simulation ('ros' source on /camera/image_raw, downscaled to 320x240
    with optional JPEG compression to match the physical ESP32-CAM RTSP stream)
  - Live ESP32-CAM HTTP MJPEG gateway ('http' source, e.g. http://127.0.0.1:8081/stream)

Publishes both the native /vision/lane JSON contract (positive-right V1 convention)
and drop-in ROS controller topics /lane_error, /heading_error, /lane_detected
(positive-left ROS convention) plus /camera/processed debug imagery.
"""

import io
import json
import math
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np
from PIL import Image as PILImage
from amr_runtime import run_node
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32, Int32, String


def _import_v1_modules(vision_dir: str):
    if vision_dir and vision_dir not in sys.path:
        sys.path.insert(0, vision_dir)
    from stream import Camera  # type: ignore
    from vision import Config, Detector  # type: ignore
    return Config, Detector, Camera


class ESP32DualVisionNode(Node):
    def __init__(self):
        super().__init__('esp32_vision_node')

        pkg_share = Path(get_package_share_directory('amr_description'))
        bundled_v1_dir = pkg_share / 'esp32_cam_vision'
        if not bundled_v1_dir.exists():
            bundled_v1_dir = Path(__file__).resolve().parent / 'esp32_cam_vision'
        default_v1_dir = str(bundled_v1_dir)

        self.declare_parameter('vision_dir', default_v1_dir)
        self.declare_parameter('source', 'ros')  # 'ros' or 'http'
        self.declare_parameter('calibration_dir', '')
        self.declare_parameter('camera_url', 'http://127.0.0.1:8081/stream')
        self.declare_parameter('task', 'task1')
        self.declare_parameter('near_config', str(pkg_share / 'config' / 'sim_320x240_near.json'))
        self.declare_parameter('far_config', str(pkg_share / 'config' / 'sim_320x240_far.json'))
        self.declare_parameter('sim_width', 320)
        self.declare_parameter('sim_height', 240)
        self.declare_parameter('sim_jpeg_quality', 80)  # <= 0 disables JPEG simulation
        self.declare_parameter('publish_debug_image', True)

        vision_dir = self.get_parameter('vision_dir').value
        Config, Detector, Camera = _import_v1_modules(vision_dir)

        self.source = self.get_parameter('source').value
        self.task = self.get_parameter('task').value
        self.sim_width = int(self.get_parameter('sim_width').value)
        self.sim_height = int(self.get_parameter('sim_height').value)
        self.sim_jpeg_quality = int(self.get_parameter('sim_jpeg_quality').value)
        self.publish_debug = bool(self.get_parameter('publish_debug_image').value)

        near_path = self.get_parameter('near_config').value
        far_path = self.get_parameter('far_config').value
        calibration = self.get_parameter('calibration_dir').value
        self.rectification = None
        if calibration:
            if self.source != 'http':
                raise ValueError('Physical lens calibration requires source:=http')
            folder = Path(calibration)
            lens = json.loads((folder/'lens.json').read_text())
            self.lens_size = tuple(lens['size'])
            K = np.asarray(lens['K'], dtype=float)
            self.rectification = cv2.initUndistortRectifyMap(
                K, np.asarray(lens['D'], dtype=float), None, K, self.lens_size, cv2.CV_32FC1)
            near_path, far_path = folder/'near.json', folder/'far.json'
        elif self.source == 'http':
            self.get_logger().warning('No physical lens correction. Verify ground calibration before driving.')
        self.near_cfg = Config.load(near_path)
        self.far_cfg = Config.load(far_path)
        if self.rectification is not None and any(
                tuple(cfg.calibration_size) != self.lens_size for cfg in (self.near_cfg, self.far_cfg)):
            raise ValueError('Lens and ground calibration sizes differ')
        self.near_detector = Detector(self.near_cfg)
        self.far_detector = Detector(self.far_cfg)

        self.target_lane = 'single' if self.task == 'task1' else 'right'
        self.nav_state = 'SINGLE' if self.task == 'task1' else 'FOLLOW_RIGHT'
        self.bridge = CvBridge()
        self.camera = None
        self.last_http_ts = None

        # Publishers (drop-in compatible with legacy controllers + native V1 JSON)
        self.lane_pub = self.create_publisher(Float32, '/lane_error', 10)
        self.heading_pub = self.create_publisher(Float32, '/heading_error', 10)
        self.detected_pub = self.create_publisher(Bool, '/lane_detected', 10)
        self.v1_pub = self.create_publisher(String, '/vision/lane', 10)
        self.image_pub = self.create_publisher(Image, '/camera/processed', 10)
        self.birdseye_pub = self.create_publisher(Image, '/camera/birdseye', 10)

        # Target-lane / FSM subscriptions
        self.create_subscription(String, '/vision/target_lane', self._on_vision_lane, 10)
        self.create_subscription(Int32, '/target_lane', self._on_target_lane_int, 10)
        self.create_subscription(String, '/navigation_state', self._on_nav_state, 10)

        if self.source == 'http':
            url = self.get_parameter('camera_url').value
            self.camera = Camera(url)
            self.create_timer(0.04, self._http_tick)
            self.get_logger().info(
                f'ESP32 Dual-Lookahead Vision started (HTTP source: {url}, task={self.task})'
            )
        else:
            cam_qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )
            self.create_subscription(Image, '/camera/image_raw', self._on_ros_image, cam_qos)
            self.get_logger().info(
                f'ESP32 Dual-Lookahead Vision started (ROS source /camera/image_raw -> '
                f'{self.sim_width}x{self.sim_height} JPEG Q={self.sim_jpeg_quality}, task={self.task})'
            )

    def _on_vision_lane(self, msg: String):
        if msg.data in ('single', 'left', 'right'):
            self.target_lane = msg.data

    def _on_target_lane_int(self, msg: Int32):
        if self.task != 'task1':
            self.target_lane = 'left' if msg.data == 1 else 'right'

    def _on_nav_state(self, msg: String):
        self.nav_state = msg.data

    def _prepare_sim_frame(self, bgr: np.ndarray) -> PILImage.Image:
        h, w = bgr.shape[:2]
        if (w, h) != (self.sim_width, self.sim_height):
            bgr = cv2.resize(bgr, (self.sim_width, self.sim_height), interpolation=cv2.INTER_AREA)
        if self.sim_jpeg_quality > 0:
            ok, enc = cv2.imencode('.jpg', bgr, [int(cv2.IMWRITE_JPEG_QUALITY), self.sim_jpeg_quality])
            if ok:
                bgr = cv2.imdecode(enc, cv2.IMREAD_COLOR)
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        return PILImage.fromarray(rgb)

    def _fuse(self, pil_img: PILImage.Image):
        t0 = time.perf_counter()
        r_near, dbg_near = self.near_detector.process(pil_img, 'single')
        r_far, dbg_far = self.far_detector.process(pil_img, self.target_lane)
        proc_ms = (time.perf_counter() - t0) * 1000.0

        valid = False
        lat_v1 = None
        hdg_v1 = None
        conf = 0.0
        fusion_mode = 'none'
        lookahead_m = self.near_cfg.lookahead_m
        reason = 'missing_or_ambiguous_boundaries'

        if self.target_lane == 'single':
            if r_near['valid'] and r_far['valid']:
                lat_v1 = 0.75 * r_near['lateral_error_m'] + 0.25 * r_far['lateral_error_m']
                hdg_v1 = 0.40 * r_near['heading_error_rad'] + 0.60 * r_far['heading_error_rad']
                conf = max(r_near['confidence'], r_far['confidence'])
                fusion_mode = 'dual_single'
                valid = True
                reason = 'ok'
            elif r_near['valid']:
                lat_v1 = r_near['lateral_error_m']
                hdg_v1 = r_near['heading_error_rad']
                conf = r_near['confidence']
                fusion_mode = 'near_only'
                valid = True
                reason = 'ok'
            elif r_far['valid']:
                lat_v1 = r_far['lateral_error_m']
                hdg_v1 = r_far['heading_error_rad']
                conf = r_far['confidence']
                fusion_mode = 'far_only'
                lookahead_m = self.far_cfg.lookahead_m
                valid = True
                reason = 'ok'
        else:
            allow_local_fallback = self.nav_state.startswith('FOLLOW_')
            if r_far['valid'] and r_near['valid']:
                if abs(r_far['lateral_error_m'] - r_near['lateral_error_m']) < 0.10:
                    lat_v1 = 0.75 * r_near['lateral_error_m'] + 0.25 * r_far['lateral_error_m']
                    hdg_v1 = 0.35 * r_near['heading_error_rad'] + 0.65 * r_far['heading_error_rad']
                    conf = max(r_near['confidence'], r_far['confidence'])
                    fusion_mode = 'dual_verified'
                    valid = True
                    reason = 'ok'
                else:
                    # Near locked onto adjacent lane; trust 3-line far lane identification.
                    lat_v1 = r_far['lateral_error_m']
                    hdg_v1 = r_far['heading_error_rad']
                    conf = r_far['confidence']
                    fusion_mode = 'far_override'
                    lookahead_m = self.far_cfg.lookahead_m
                    valid = True
                    reason = 'ok'
            elif r_far['valid']:
                lat_v1 = r_far['lateral_error_m']
                hdg_v1 = r_far['heading_error_rad']
                conf = r_far['confidence']
                fusion_mode = 'far_only'
                lookahead_m = self.far_cfg.lookahead_m
                valid = True
                reason = 'ok'
            elif (
                r_near['valid']
                and allow_local_fallback
                and abs(r_near['lateral_error_m']) < 0.12
            ):
                lat_v1 = r_near['lateral_error_m']
                hdg_v1 = r_near['heading_error_rad']
                conf = r_near['confidence']
                fusion_mode = 'near_fallback'
                valid = True
                reason = 'ok'

        lookahead_err = (
            float(math.tan(hdg_v1) * lookahead_m + lat_v1) if valid else None
        )
        report = {
            'valid': valid,
            'lane': self.target_lane,
            'lateral_error_m': float(lat_v1) if valid else None,
            'heading_error_rad': float(hdg_v1) if valid else None,
            'lookahead_error_m': lookahead_err,
            'lookahead_m': float(lookahead_m),
            'confidence': float(conf),
            'boundary_count': int(max(r_near['boundary_count'], r_far['boundary_count'])),
            'reason': reason,
            'fusion_mode': fusion_mode,
            'near_valid': bool(r_near['valid']),
            'far_valid': bool(r_far['valid']),
            'processing_ms': round(proc_ms, 2),
            'image_size': list(pil_img.size),
            'publish_time_ns': self.get_clock().now().nanoseconds,
        }
        return report, dbg_near, dbg_far

    def _publish_result(
        self,
        report: dict,
        pil_img: PILImage.Image | None,
        header=None,
        dbg_near=None,
        dbg_far=None,
    ):
        self.v1_pub.publish(String(data=json.dumps(report, allow_nan=False)))
        self.detected_pub.publish(Bool(data=bool(report['valid'])))

        if report['valid']:
            # Convert V1 (+right) -> ROS controller (+left)
            ros_lane_err = -float(report['lateral_error_m'])
            ros_heading_err = -float(report['heading_error_rad'])
            self.lane_pub.publish(Float32(data=ros_lane_err))
            self.heading_pub.publish(Float32(data=ros_heading_err))

        if self.publish_debug and pil_img is not None:
            bgr = cv2.cvtColor(np.asarray(pil_img), cv2.COLOR_RGB2BGR)
            if report['valid']:
                txt1 = f"{report['fusion_mode']} ({report['lane']})"
                txt2 = (
                    f"lat={-report['lateral_error_m']:+.3f}m "
                    f"hdg={-report['heading_error_rad']:+.3f}rad "
                    f"{report['processing_ms']:.0f}ms"
                )
                color = (0, 220, 0)
            else:
                txt1 = f"INVALID ({report['lane']})"
                txt2 = report['reason']
                color = (0, 0, 255)
            cv2.putText(bgr, txt1, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
            cv2.putText(bgr, txt2, (8, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
            out_msg = self.bridge.cv2_to_imgmsg(bgr, encoding='bgr8')
            if header is not None:
                out_msg.header = header
            self.image_pub.publish(out_msg)

            dbg_img = dbg_far if (report.get('far_valid') and dbg_far is not None) else dbg_near
            if dbg_img is not None:
                be_bgr = cv2.cvtColor(np.asarray(dbg_img), cv2.COLOR_RGB2BGR)
                be_msg = self.bridge.cv2_to_imgmsg(be_bgr, encoding='bgr8')
                if header is not None:
                    be_msg.header = header
                self.birdseye_pub.publish(be_msg)

    def _on_ros_image(self, msg: Image):
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        pil_img = self._prepare_sim_frame(bgr)
        report, dbg_near, dbg_far = self._fuse(pil_img)
        self._publish_result(report, pil_img, header=msg.header, dbg_near=dbg_near, dbg_far=dbg_far)

    def _http_tick(self):
        item = self.camera.get(max_age=0.35)
        if not item:
            report = {
                'valid': False,
                'lane': self.target_lane,
                'lateral_error_m': None,
                'heading_error_rad': None,
                'lookahead_error_m': None,
                'lookahead_m': float(self.near_cfg.lookahead_m),
                'confidence': 0.0,
                'boundary_count': 0,
                'reason': 'stale_or_missing',
                'fusion_mode': 'none',
                'near_valid': False,
                'far_valid': False,
                'processing_ms': 0.0,
                'publish_time_ns': self.get_clock().now().nanoseconds,
            }
            self._publish_result(report, None)
            return

        ts, pil_img = item
        if ts == self.last_http_ts:
            return
        self.last_http_ts = ts
        if self.rectification is not None:
            if pil_img.size != self.lens_size:
                raise ValueError('Stream resolution changed. Recalibrate the camera.')
            pil_img = PILImage.fromarray(cv2.remap(np.asarray(pil_img), *self.rectification,
                                                   cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE))
        report, dbg_near, dbg_far = self._fuse(pil_img)
        report['receive_age_s'] = round(time.monotonic() - ts, 4)
        self._publish_result(report, pil_img, dbg_near=dbg_near, dbg_far=dbg_far)

    def destroy_node(self):
        if self.camera is not None:
            self.camera.close()
        super().destroy_node()


def main(args=None):
    run_node(ESP32DualVisionNode, args)


if __name__ == '__main__':
    main()
