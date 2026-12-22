"""Shared course dimensions and orderly shutdown for standalone ROS executables."""
import signal

import rclpy
from rclpy.signals import SignalHandlerOptions

# base_link starts at world x=0.15. Allow for encoder over-read and
# the controllers' 10 mm stop tolerance beyond the nominal finish.
TARGET_DISTANCE = 10.0 - 0.15 + 0.05


def run_node(factory, args=None, stop=False):
    # Keep the ROS context valid until the last callback and zero command finish.
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    previous = {sig: signal.signal(sig, request_stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    node = None
    try:
        node = factory()
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        try:
            if node is not None:
                if stop and rclpy.ok():
                    node.stop()
                node.destroy_node()
        finally:
            rclpy.try_shutdown()
            for sig, handler in previous.items():
                signal.signal(sig, handler)
