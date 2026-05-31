#!/usr/bin/env python3
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge


class BlueBlockDetector(Node):
    def __init__(self):
        super().__init__('blue_block_detector_node')
        self.bridge = CvBridge()
        self.image_sub = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.image_callback,
            qos_profile_sensor_data
        )
        self.blocks = []
        self.image_w = 0
        self.image_h = 0

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception:
            return

        h, w = cv_image.shape[:2]
        self.image_w = w
        self.image_h = h

        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        lower_blue = np.array([90, 70, 70])
        upper_blue = np.array([130, 255, 255])
        mask = cv2.inRange(hsv, lower_blue, upper_blue)

        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        candidates = []
        min_area = max(200.0, h * w * 0.0006)
        max_area = h * w * 0.2

        for contour in contours:
            area = cv2.contourArea(contour)
            if area < min_area or area > max_area:
                continue
            x, y, bw, bh = cv2.boundingRect(contour)
            if bh <= 0:
                continue
            aspect = float(bw) / float(bh)
            if aspect < 0.6 or aspect > 1.8:
                continue
            candidates.append({'x': int(x + bw * 0.5), 'y': int(y + bh * 0.5), 'w': int(bw), 'h': int(bh), 'area': float(area)})

        if candidates:
            candidates.sort(key=lambda c: c['area'], reverse=True)
            self.blocks = candidates[:2]
        else:
            self.blocks = []

    def get_blocks_status(self):
        return {
            'count': len(self.blocks),
            'blocks': list(self.blocks),
            'image_w': int(self.image_w),
            'image_h': int(self.image_h),
        }


def main(args=None):
    rclpy.init(args=args)
    node = BlueBlockDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
