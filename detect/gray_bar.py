#!/usr/bin/env python3
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge


class GrayBarDetector(Node):
    def __init__(self):
        super().__init__('gray_bar_detector_node')
        self.bridge = CvBridge()
        self.image_sub = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.image_callback,
            qos_profile_sensor_data
        )
        self.bar = {'found': False, 'x': 0, 'y': 0, 'w': 0, 'h': 0, 'area': 0}

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception:
            return

        h, w = cv_image.shape[:2]
        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)

        # Gray: low saturation, mid brightness (tuned for overhead bar)
        lower_gray = np.array([0, 0, 80])
        upper_gray = np.array([180, 50, 190])
        mask = cv2.inRange(hsv, lower_gray, upper_gray)

        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        # Focus on upper region to avoid ground interference
        roi_bottom = int(h * 0.7)
        roi_mask = mask[:roi_bottom, :]

        contours, _ = cv2.findContours(roi_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        best_score = 0.0

        min_area = max(200.0, h * w * 0.0008)
        min_aspect = 4.0
        min_width = w * 0.3
        max_height = h * 0.2

        for contour in contours:
            area = cv2.contourArea(contour)
            if area < min_area:
                continue
            x, y, bw, bh = cv2.boundingRect(contour)
            if bh <= 0:
                continue
            aspect = float(bw) / float(bh)
            if aspect < min_aspect:
                continue
            if bw < min_width or bh > max_height:
                continue
            score = area * aspect
            if score > best_score:
                best_score = score
                best = (x, y, bw, bh, area)

        if best is None:
            self.bar = {'found': False, 'x': 0, 'y': 0, 'w': 0, 'h': 0, 'area': 0}
            return

        x, y, bw, bh, area = best
        self.bar = {
            'found': True,
            'x': int(x + bw * 0.5),
            'y': int(y + bh * 0.5),
            'w': int(bw),
            'h': int(bh),
            'area': float(area),
            'image_w': int(w),
            'image_h': int(h),
        }

    def get_bar_status(self):
        return self.bar


def main(args=None):
    rclpy.init(args=args)
    node = GrayBarDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
