#!/usr/bin/env python3
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge


class BlackCylinderDetector(Node):
    def __init__(self):
        super().__init__('black_cylinder_detector_node')
        self.bridge = CvBridge()
        self.image_sub = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.image_callback,
            qos_profile_sensor_data
        )
        self.cylinder = {'found': False, 'x': 0, 'y': 0, 'r': 0, 'area': 0}

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception:
            return

        h, w = cv_image.shape[:2]
        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)

        lower_black = np.array([0, 0, 0])
        upper_black = np.array([180, 80, 60])
        mask = cv2.inRange(hsv, lower_black, upper_black)

        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        best_area = 0.0
        min_area = max(200.0, h * w * 0.0012)
        min_aspect = 1.8
        max_aspect = 3.8
        min_extent = 0.5
        min_center_y = h * 0.35

        for contour in contours:
            area = cv2.contourArea(contour)
            if area < min_area:
                continue
            x, y, bw, bh = cv2.boundingRect(contour)
            if bw <= 0 or bh <= 0:
                continue
            aspect = bh / float(bw)
            if aspect < min_aspect or aspect > max_aspect:
                continue
            rect_area = float(bw * bh)
            extent = area / rect_area if rect_area > 0 else 0.0
            if extent < min_extent:
                continue
            cy = y + bh * 0.5
            if cy < min_center_y:
                continue
            if area > best_area:
                best_area = area
                best = (x, y, bw, bh, area, aspect, extent)

        if best is None:
            self.cylinder = {'found': False, 'x': 0, 'y': 0, 'r': 0, 'area': 0}
            return

        x, y, bw, bh, area, aspect, extent = best
        cx = x + bw * 0.5
        cy = y + bh * 0.5
        radius = bw * 0.5
        self.cylinder = {
            'found': True,
            'x': int(cx),
            'y': int(cy),
            'r': int(radius),
            'area': float(area),
            'w': int(bw),
            'h': int(bh),
            'aspect': float(aspect),
            'extent': float(extent),
            'image_w': int(w),
            'image_h': int(h),
        }

    def get_cylinder_status(self):
        return self.cylinder


def main(args=None):
    rclpy.init(args=args)
    node = BlackCylinderDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
