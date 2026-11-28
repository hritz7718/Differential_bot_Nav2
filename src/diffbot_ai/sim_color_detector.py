#!/usr/bin/env python3
"""Simulation-only detector: coloured Gazebo objects -> /ai/detections.

Publishes the same JSON as rgbd_detection.py (YOLO), so the executor and LLM
client run unchanged in simulation. It segments strongly saturated red, green
and blue pixels and takes the median aligned depth of each blob. It does not
move the robot and is not meant for real cameras.
"""

import json
import time

import cv2
import message_filters
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from approach_geometry import deproject_rectified
from ros_images import depth_to_meters, to_bgr

MIN_BLOB_PIXELS = 120
MIN_DEPTH_M, MAX_DEPTH_M = 0.15, 9.5


def color_masks(bgr):
    """Return {channel: boolean mask} for pixels dominated by one channel."""
    b, g, r = [bgr[:, :, i].astype(np.int16) for i in range(3)]
    return {
        'red': (r > 70) & (r > 2.5 * np.maximum(g, b)),
        'green': (g > 60) & (g > 2.0 * np.maximum(r, b)),
        'blue': (b > 60) & (b > 2.0 * np.maximum(r, g)),
    }


def largest_blob(mask):
    """Return a mask of the largest connected component, or None if too small."""
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
    if count < 2:
        return None
    index = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    if stats[index, cv2.CC_STAT_AREA] < MIN_BLOB_PIXELS:
        return None
    return labels == index


class SimColorDetector(Node):
    def __init__(self):
        super().__init__('sim_color_detector')
        self.declare_parameter('color_topic', '/camera/image')
        self.declare_parameter('depth_topic', '/camera/depth_image')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('period_seconds', 0.3)
        self.declare_parameter('red_label', 'red box')
        self.declare_parameter('green_label', 'green cylinder')
        self.declare_parameter('blue_label', 'blue ball')
        self.labels = {c: str(self.get_parameter(f'{c}_label').value) for c in ('red', 'green', 'blue')}
        self.info = None
        self.last = 0.0
        self.publisher = self.create_publisher(String, '/ai/detections', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        vocab = self.create_publisher(String, '/ai/vocabulary', latched)
        listing = String()
        listing.data = json.dumps({'open_vocab': False, 'classes': sorted(self.labels.values())})
        vocab.publish(listing)
        self.create_subscription(CameraInfo, self.get_parameter('camera_info_topic').value,
                                 self.on_info, qos_profile_sensor_data)
        color = message_filters.Subscriber(self, Image, self.get_parameter('color_topic').value,
                                           qos_profile=qos_profile_sensor_data)
        depth = message_filters.Subscriber(self, Image, self.get_parameter('depth_topic').value,
                                           qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.ApproximateTimeSynchronizer([color, depth], 5, 0.06)
        self.sync.registerCallback(self.on_images)
        self.get_logger().info('Simulation colour detector running: ' + json.dumps(self.labels))

    def on_info(self, msg):
        self.info = msg

    def on_images(self, color, depth):
        now = time.monotonic()
        if now - self.last < float(self.get_parameter('period_seconds').value) or self.info is None:
            return
        self.last = now
        info = self.info
        if (color.width, color.height) != (depth.width, depth.height) or \
                (info.width, info.height) != (color.width, color.height):
            self.get_logger().warn('Image, depth and CameraInfo sizes differ', throttle_duration_sec=5.0)
            return
        try:
            bgr = to_bgr(color)
            depth_m = depth_to_meters(depth)
        except ValueError as exc:
            self.get_logger().error(f'Image conversion failed: {exc}', throttle_duration_sec=5.0)
            return
        fx, fy, cx, cy = info.p[0], info.p[5], info.p[2], info.p[6]
        if fx <= 0 or fy <= 0:
            fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        objects = []
        for name, mask in color_masks(bgr).items():
            blob = largest_blob(mask)
            if blob is None:
                continue
            values = depth_m[blob]
            values = values[np.isfinite(values) & (values >= MIN_DEPTH_M) & (values <= MAX_DEPTH_M)]
            if values.size < 20:
                continue
            ys, xs = np.nonzero(blob)
            u, v = float(xs.mean()), float(ys.mean())
            point = deproject_rectified(u, v, float(np.median(values)), fx, fy, cx, cy)
            objects.append({'label': self.labels[name], 'confidence': 1.0,
                            'point_optical_m': list(point),
                            'bbox_xyxy': [float(xs.min()), float(ys.min()), float(xs.max()), float(ys.max())]})
        message = String()
        message.data = json.dumps({
            'frame_id': color.header.frame_id,
            'stamp': {'sec': color.header.stamp.sec, 'nanosec': color.header.stamp.nanosec},
            'objects': objects}, allow_nan=False)
        self.publisher.publish(message)


def main():
    rclpy.init()
    node = SimColorDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
