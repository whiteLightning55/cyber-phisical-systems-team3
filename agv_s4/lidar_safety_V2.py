#!/usr/bin/env python3

import math
import time
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String


class LidarSafety(Node):

    def __init__(self):
        super().__init__('lidar_safety')

        self.declare_parameter('stop_m', 0.20)
        self.declare_parameter('caution_m', 0.40)
        self.declare_parameter('scan_timeout_s', 0.35)

        self.stop_m = float(
            self.get_parameter('stop_m').value
        )

        self.caution_m = float(
            self.get_parameter('caution_m').value
        )

        self.scan_timeout = float(
            self.get_parameter('scan_timeout_s').value
        )

        # Dimensiones del AGV
        self.half_length = 0.155
        self.half_width = 0.115

        # Montaje del lidar respecto a base_link
        self.lidar_x = 0.10
        self.lidar_y = 0.0
        self.lidar_yaw = math.pi

        self.last_scan = None
        self.distance = 0.0

        self.state = 2
        self.clear_count = 0
        self.last_report = 0

        self.publisher = self.create_publisher(
            Float32, '/agv/safety_state', 1
        )

        self.subscriber = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.reason_pub = self.create_publisher(
            String, '/agv/safety_reason', 1
        )

        self.timer = self.create_timer(
            0.1, self.publish_state
        )

        self.get_logger().info(
            'Supervisor LiDAR iniciado en STOP'
        )

    def scan_callback(self, msg):

        r = np.asarray(msg.ranges, dtype=float)

        angles = (
            msg.angle_min +
            np.arange(len(r)) * msg.angle_increment
        )

        valid = (
            np.isfinite(r) &
            (r >= msg.range_min) &
            (r <= msg.range_max)
        )

        if (
            msg.header.frame_id != 'laser' or
            len(r) < 100 or
            np.count_nonzero(valid) < 30
        ):
            self.state = 2
            self.clear_count = 0
            self.last_scan = None
            return

        r = r[valid]
        angles = angles[valid] + self.lidar_yaw

        x = self.lidar_x + r * np.cos(angles)
        y = self.lidar_y + r * np.sin(angles)

        dx = np.maximum(
            np.abs(x) - self.half_length, 0.0
        )

        dy = np.maximum(
            np.abs(y) - self.half_width, 0.0
        )

        distances = np.hypot(dx, dy)

        self.distance = float(np.min(distances))
        self.last_scan = time.monotonic()

        if self.distance <= self.stop_m:
            candidate = 2

        elif self.distance <= self.caution_m:
            candidate = 1

        else:
            candidate = 0

        # Aumentar restricciones inmediatamente.
        # Liberarlas solo despues de varios escaneos.
        if candidate > self.state:
            self.state = candidate
            self.clear_count = 0

        elif candidate < self.state:
            self.clear_count += 1

            if self.clear_count >= 5:
                self.state = candidate
                self.clear_count = 0

        else:
            self.clear_count = 0

    def publish_state(self):

        now = time.monotonic()

        if (
            self.last_scan is None or
            now - self.last_scan > self.scan_timeout
        ):
            self.state = 2
            self.clear_count = 0

        fresh = (
            self.last_scan is not None and
            now - self.last_scan <= self.scan_timeout
        )

        reason = (
            'SENSOR_FAULT' if not fresh else
            'OBSTACLE' if self.state == 2 else
            'NEAR_OBSTACLE' if self.state == 1 else
            'CLEAR'
        )

        self.reason_pub.publish(String(data=reason))

        self.publisher.publish(
            Float32(data=float(self.state))
        )

        if now - self.last_report >= 0.5:

            names = {
                0: 'FREE',
                1: 'CAUTION',
                2: 'STOP'
            }

            age = (
                now - self.last_scan
                if self.last_scan is not None
                else float('inf')
            )

            self.get_logger().info(
                f'{names[self.state]} | '
                f'Distancia: {self.distance*100:.1f} cm | '
                f'Scan age: {age:.3f} s'
            )

            self.last_report = now


def main():
    rclpy.init()
    node = LidarSafety()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
