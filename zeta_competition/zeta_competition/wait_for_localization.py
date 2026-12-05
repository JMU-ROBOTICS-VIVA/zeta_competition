"""Read-only physical bringup gate: wait for live map-to-base_link TF."""

import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def main():
    rclpy.init()
    node = None
    try:
        node = rclpy.create_node('zeta_localization_gate')
        buffer = Buffer()
        listener = TransformListener(buffer, node)
        log = node.get_logger()
        log.info('Waiting for live AMCL localization TF. In manual mode, use 2D Pose Estimate in RViz.')
        last_stamp = None
        last_wait_log = time.monotonic()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            try:
                transform = buffer.lookup_transform('map', 'base_link', Time())
            except TransformException:
                last_stamp = None
            else:
                stamp = (transform.header.stamp.sec, transform.header.stamp.nanosec)
                # Require two distinct increasing, nonzero TF timestamps, not
                # merely a cached/static transform. Frames match the stock
                # TurtleBot4 AMCL and Nav2 parameter files.
                if stamp != (0, 0):
                    if last_stamp is not None and stamp > last_stamp and rclpy.ok():
                        log.info('Live map -> base_link TF received.')
                        return 0
                    last_stamp = stamp
            now = time.monotonic()
            if now - last_wait_log >= 10.0:
                log.info('Still waiting for live map -> base_link TF; Nav2 has not started.')
                last_wait_log = now
        return 1
    except (KeyboardInterrupt, ExternalShutdownException):
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
