#!/usr/bin/env python3
"""YOLO detections with aligned RGB-D coordinates; does not move the robot.

Publishes
  /ai/detections   JSON: every detected object with its 3D point in the camera frame
  /yolo/image      the colour image with live YOLO boxes, labels and distances drawn on it
  /ai/vocabulary   latched JSON {"open_vocab": bool, "classes": [...]} of what can be detected

Models
  yolo11n.pt (or any closed-vocabulary YOLO): detects its fixed class list (COCO by default).
  A YOLO-World model (file name contains "world", e.g. yolov8s-worldv2.pt): open vocabulary.
  The task client publishes object names the user asked for on /ai/detect_classes and this
  node adds them to the detector, so "go to the fire extinguisher" can work without any
  hard-coded list.

Run with ROS 2 Jazzy in an environment containing ultralytics (cv_bridge is not needed, so
a NumPy 2 PyTorch venv works).
Input depth must be aligned with the (rectified) colour image; depth in 16UC1 mm or 32FC1 m.
"""

import copy
import json
import os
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
from ros_images import bgr_to_image, depth_to_meters, to_bgr

# Starting vocabulary for open-vocabulary models (the 80 COCO names). More are added at run time.
DEFAULT_OPEN_CLASSES = (
    'person', 'bicycle', 'car', 'motorcycle', 'airplane', 'bus', 'train', 'truck', 'boat',
    'traffic light', 'fire hydrant', 'stop sign', 'parking meter', 'bench', 'bird', 'cat', 'dog',
    'horse', 'sheep', 'cow', 'elephant', 'bear', 'zebra', 'giraffe', 'backpack', 'umbrella',
    'handbag', 'tie', 'suitcase', 'frisbee', 'skis', 'snowboard', 'sports ball', 'kite',
    'baseball bat', 'baseball glove', 'skateboard', 'surfboard', 'tennis racket', 'bottle',
    'wine glass', 'cup', 'fork', 'knife', 'spoon', 'bowl', 'banana', 'apple', 'sandwich', 'orange',
    'broccoli', 'carrot', 'hot dog', 'pizza', 'donut', 'cake', 'chair', 'couch', 'potted plant',
    'bed', 'dining table', 'toilet', 'tv', 'laptop', 'mouse', 'remote', 'keyboard', 'cell phone',
    'microwave', 'oven', 'toaster', 'sink', 'refrigerator', 'book', 'clock', 'vase', 'scissors',
    'teddy bear', 'hair drier', 'toothbrush',
)
MAX_CLASSES = 200


class RgbdDetection(Node):
    def __init__(self):
        super().__init__('diffbot_rgbd_detection')
        self.declare_parameter('color_topic', '/camera/camera/color/image_rect_raw')
        self.declare_parameter('depth_topic', '/camera/camera/aligned_depth_to_color/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera/color/camera_info')
        self.declare_parameter('annotated_topic', '/yolo/image')
        self.declare_parameter('model', 'yolo11n.pt')
        self.declare_parameter('confidence', 0.35)
        self.declare_parameter('period_seconds', 0.3)
        self.declare_parameter('sync_slop_seconds', 0.06)
        self.declare_parameter('min_depth_m', 0.15)
        self.declare_parameter('max_depth_m', 9.5)
        self.declare_parameter('initial_classes', [''])
        self.declare_parameter('device', '')
        self.info = None
        self.last_inference = 0.0
        self.distortion_warned = False

        model_path = os.path.expanduser(str(self.get_parameter('model').value))
        self.open_vocab = 'world' in os.path.basename(model_path).lower()
        if self.open_vocab:
            from ultralytics import YOLOWorld
            self.model = YOLOWorld(model_path)
            initial = [c for c in self.get_parameter('initial_classes').value if c]
            self.classes = list(initial or DEFAULT_OPEN_CLASSES)
            self.model.set_classes(self.classes)
        else:
            from ultralytics import YOLO
            self.model = YOLO(model_path)
            self.classes = [str(name) for _, name in sorted(self.model.names.items())]

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.publisher = self.create_publisher(String, '/ai/detections', 10)
        self.vocab_pub = self.create_publisher(String, '/ai/vocabulary', latched)
        annotated_topic = self.get_parameter('annotated_topic').value
        self.image_pub = self.create_publisher(Image, annotated_topic, 5)
        # RViz's Camera display looks for <image topic base>/camera_info next to the image.
        self.info_pub = self.create_publisher(
            CameraInfo, annotated_topic.rsplit('/', 1)[0] + '/camera_info', 5)
        self.create_subscription(String, '/ai/detect_classes', self.on_classes, 10)
        self.publish_vocabulary()

        self.create_subscription(
            CameraInfo, self.get_parameter('camera_info_topic').value, self.on_info, qos_profile_sensor_data)
        color = message_filters.Subscriber(
            self, Image, self.get_parameter('color_topic').value, qos_profile=qos_profile_sensor_data)
        depth = message_filters.Subscriber(
            self, Image, self.get_parameter('depth_topic').value, qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [color, depth], 5, float(self.get_parameter('sync_slop_seconds').value))
        self.sync.registerCallback(self.on_images)
        self.get_logger().info(
            f"YOLO ready ({'open vocabulary' if self.open_vocab else 'closed vocabulary'}, "
            f'{len(self.classes)} classes). Live view on {self.get_parameter("annotated_topic").value}')

    def publish_vocabulary(self):
        message = String()
        message.data = json.dumps({'open_vocab': self.open_vocab, 'classes': self.classes})
        self.vocab_pub.publish(message)

    def on_classes(self, msg):
        """Add requested object names to an open-vocabulary detector."""
        if not self.open_vocab:
            return
        try:
            wanted = [' '.join(str(n).strip().lower().split()) for n in json.loads(msg.data)]
        except (ValueError, TypeError):
            return
        new = [n for n in dict.fromkeys(wanted) if 0 < len(n) <= 64 and n not in self.classes]
        if not new or len(self.classes) + len(new) > MAX_CLASSES:
            return
        self.classes.extend(new)
        self.model.set_classes(self.classes)
        self.publish_vocabulary()
        self.get_logger().info(f'Added detector classes: {new}')

    def on_info(self, msg):
        self.info = msg
        if not self.distortion_warned and any(abs(v) > 1e-3 for v in msg.d):
            self.distortion_warned = True
            self.get_logger().warn(
                'CameraInfo has non-zero distortion coefficients: 3D points assume a rectified image '
                'and will be inaccurate. Use a rectified colour stream.')

    def intrinsics(self):
        info = self.info
        fx, fy, cx, cy = info.p[0], info.p[5], info.p[2], info.p[6]
        if fx <= 0 or fy <= 0:
            fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        return fx, fy, cx, cy

    def on_images(self, color, depth):
        now = time.monotonic()
        if now - self.last_inference < float(self.get_parameter('period_seconds').value):
            return
        info = self.info
        if info is None or color.width != depth.width or color.height != depth.height:
            self.get_logger().warn('Waiting for aligned RGB/depth and camera info', throttle_duration_sec=5.0)
            return
        if info.width != color.width or info.height != color.height:
            self.get_logger().warn('CameraInfo dimensions do not match image', throttle_duration_sec=5.0)
            return
        if not color.header.frame_id or info.header.frame_id != color.header.frame_id:
            self.get_logger().warn('Color image and CameraInfo frame IDs differ', throttle_duration_sec=5.0)
            return
        self.last_inference = now
        try:
            image = to_bgr(color)
            depth_m = depth_to_meters(depth)
            fx, fy, cx, cy = self.intrinsics()
            if fx <= 0 or fy <= 0:
                return
            kwargs = {'conf': float(self.get_parameter('confidence').value), 'verbose': False}
            device = str(self.get_parameter('device').value)
            if device and device != 'auto':
                kwargs['device'] = device
            results = self.model(image, **kwargs)[0]
            annotated = results.plot()
            low = float(self.get_parameter('min_depth_m').value)
            high = float(self.get_parameter('max_depth_m').value)
            names = results.names
            objects = []
            for box in results.boxes:
                x1, y1, x2, y2 = [float(v) for v in box.xyxy[0].tolist()]
                u, v = (x1 + x2) / 2.0, (y1 + y2) / 2.0
                half_w, half_h = (x2 - x1) * 0.2, (y2 - y1) * 0.2
                xa, xb = max(0, int(u - half_w)), min(color.width, int(u + half_w) + 1)
                ya, yb = max(0, int(v - half_h)), min(color.height, int(v + half_h) + 1)
                roi = depth_m[ya:yb, xa:xb]
                valid = roi[np.isfinite(roi) & (roi >= low) & (roi <= high)]
                if valid.size < 10:
                    continue
                z = float(np.median(valid))
                point = deproject_rectified(u, v, z, fx, fy, cx, cy)
                label = str(names[int(box.cls[0])])
                objects.append({'label': label, 'confidence': float(box.conf[0]),
                                'point_optical_m': list(point), 'bbox_xyxy': [x1, y1, x2, y2]})
                cv2.putText(annotated, f'{z:.1f} m', (int(x1) + 4, int(y2) - 6),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            output = {'frame_id': color.header.frame_id,
                      'stamp': {'sec': color.header.stamp.sec, 'nanosec': color.header.stamp.nanosec},
                      'objects': objects}
            message = String()
            message.data = json.dumps(output, allow_nan=False)
            self.publisher.publish(message)
            image_msg = bgr_to_image(annotated, color.header)
            self.image_pub.publish(image_msg)
            annotated_info = copy.copy(info)
            annotated_info.header = color.header
            self.info_pub.publish(annotated_info)
        except (ValueError, TypeError, RuntimeError) as exc:
            self.get_logger().error(f'Failed to process RGB-D frame: {exc}', throttle_duration_sec=5.0)


def main():
    rclpy.init()
    node = RgbdDetection()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
