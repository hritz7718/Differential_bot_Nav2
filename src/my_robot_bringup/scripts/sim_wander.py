#!/usr/bin/env python3
"""Simulation-only helper: drive around reactively so SLAM Toolbox can map the world.

Publishes /cmd_vel. Never use on hardware.
"""

import math
import random

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class Wander(Node):
    def __init__(self):
        super().__init__('sim_wander')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.turn_dir = 1.0
        self.turn_until = 0.0

    def sector(self, scan, lo_deg, hi_deg):
        vals = []
        for i, r in enumerate(scan.ranges):
            a = math.degrees(scan.angle_min + i * scan.angle_increment)
            a = (a + 180.0) % 360.0 - 180.0
            if lo_deg <= a <= hi_deg and math.isfinite(r) and r > scan.range_min:
                vals.append(r)
        return min(vals) if vals else scan.range_max

    def on_scan(self, scan):
        # The lidar frame is yawed -90 deg from the base, so robot-front is at +90 deg
        # in the scan, robot-right at 0 deg and robot-left at 180 deg.
        front = self.sector(scan, 60, 120)
        left = self.sector(scan, 120, 180)
        right = self.sector(scan, 0, 60)
        now = self.get_clock().now().nanoseconds / 1e9
        cmd = Twist()
        if now < self.turn_until:
            cmd.angular.z = 0.8 * self.turn_dir
        elif front < 0.55:
            self.turn_dir = 1.0 if left > right else -1.0
            self.turn_until = now + random.uniform(1.0, 2.5)
            cmd.angular.z = 0.8 * self.turn_dir
        else:
            cmd.linear.x = 0.15
            cmd.angular.z = 0.25 * self.turn_dir * (1.0 if front < 1.0 else 0.0)
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = Wander()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
