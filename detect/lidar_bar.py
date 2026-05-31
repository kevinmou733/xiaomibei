#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
import numpy as np


class LidarBarDetector(Node):
    def __init__(self):
        super().__init__('lidar_bar_detector_node')
        self.sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.laserscan_callback,
            qos_profile_sensor_data
        )
        self.status = {
            'found': False,
            'left_min': None,
            'left_med': None,
            'right_min': None,
            'right_med': None,
            'avg_min': None,
        }

        # Tunable thresholds
        self.left_angle = (20.0, 70.0)
        self.right_angle = (-70.0, -20.0)
        self.drop_ratio = 0.6
        self.drop_abs = 0.4

    def _sector_stats(self, ranges, angles, angle_min, angle_max):
        mask = (angles >= np.deg2rad(angle_min)) & (angles <= np.deg2rad(angle_max))
        sector = ranges[mask]
        sector = sector[np.isfinite(sector)]
        if sector.size == 0:
            return None, None
        return float(np.min(sector)), float(np.median(sector))

    def laserscan_callback(self, msg):
        angles = msg.angle_min + np.arange(len(msg.ranges)) * msg.angle_increment
        ranges = np.array(msg.ranges, dtype=np.float32)

        left_min, left_med = self._sector_stats(ranges, angles, *self.left_angle)
        right_min, right_med = self._sector_stats(ranges, angles, *self.right_angle)

        left_low = False
        right_low = False
        if left_min is not None and left_med is not None:
            left_low = left_min < left_med * self.drop_ratio and (left_med - left_min) > self.drop_abs
        if right_min is not None and right_med is not None:
            right_low = right_min < right_med * self.drop_ratio and (right_med - right_min) > self.drop_abs

        found = left_low and right_low
        avg_min = None
        if left_min is not None and right_min is not None:
            avg_min = (left_min + right_min) * 0.5

        self.status = {
            'found': found,
            'left_min': left_min,
            'left_med': left_med,
            'right_min': right_min,
            'right_med': right_med,
            'avg_min': avg_min,
        }

    def get_bar_status(self):
        return self.status


def main(args=None):
    rclpy.init(args=args)
    node = LidarBarDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
