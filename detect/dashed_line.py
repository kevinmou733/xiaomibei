#!/usr/bin/env python3
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge


class DashedLineDetector(Node):
    def __init__(self):
        super().__init__('dashed_line_detector_node')
        self.bridge = CvBridge()
        self.image_sub = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.image_callback,
            qos_profile_sensor_data
        )
        self.left_dashed = False
        self.right_dashed = False
        self.left_count = 0
        self.right_count = 0
        self.image_w = 0
        self.image_h = 0

    def _is_dashed(self, roi):
        contours, _ = cv2.findContours(roi, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        segments = []
        roi_h, roi_w = roi.shape[:2]
        min_area = max(20.0, roi_h * roi_w * 0.0003)
        max_area = roi_h * roi_w * 0.05

        for contour in contours:
            area = cv2.contourArea(contour)
            if area < min_area or area > max_area:
                continue
            segments.append(contour)

        return len(segments) >= 3, len(segments)

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception:
            return

        h, w = cv_image.shape[:2]
        self.image_w = w
        self.image_h = h

        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)

        # Yellow mask
        lower_yellow = np.array([15, 60, 60])
        upper_yellow = np.array([40, 255, 255])
        yellow_mask = cv2.inRange(hsv, lower_yellow, upper_yellow)

        # White mask (low saturation, high value)
        lower_white = np.array([0, 0, 200])
        upper_white = np.array([180, 50, 255])
        white_mask = cv2.inRange(hsv, lower_white, upper_white)

        mask = cv2.bitwise_or(yellow_mask, white_mask)

        roi_top = int(h * 0.55)
        roi = mask[roi_top:h, :]

        left_roi = roi[:, :int(w * 0.4)]
        right_roi = roi[:, int(w * 0.6):]

        left_dashed, left_count = self._is_dashed(left_roi)
        right_dashed, right_count = self._is_dashed(right_roi)

        self.left_dashed = left_dashed
        self.right_dashed = right_dashed
        self.left_count = left_count
        self.right_count = right_count

    def get_dashed_status(self):
        return {
            'left_dashed': self.left_dashed,
            'right_dashed': self.right_dashed,
            'left_count': self.left_count,
            'right_count': self.right_count,
            'image_w': int(self.image_w),
            'image_h': int(self.image_h),
        }


def main(args=None):
    rclpy.init(args=args)
    node = DashedLineDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
