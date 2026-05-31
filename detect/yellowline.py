#!/usr/bin/env python3
import cv2
import numpy as np
from math import atan2, degrees
from threading import Lock
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

class YellowLineDetector(Node):
    def __init__(self):
        super().__init__('yellow_line_detector_node')
        self.bridge = CvBridge()
        self.image_sub = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.image_callback,
            qos_profile_sensor_data
        )
        self.lock = Lock()
        self.found = False
        self.angle_deg = 0.0
        self.mid_x = 0.0
        self.mid_y = 0.0
        self.image_w = 0
        self.image_h = 0
        self.roi_found = False
        self.roi_mid_x = 0.0
        self.roi_mid_y = 0.0

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception:
            return

        h, w = cv_image.shape[:2]
        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        lower_yellow = np.array([15, 60, 60])
        upper_yellow = np.array([40, 255, 255])
        mask = cv2.inRange(hsv, lower_yellow, upper_yellow)

        roi_top = int(h * 0.6)
        roi = mask[roi_top:h, :]
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        roi = cv2.morphologyEx(roi, cv2.MORPH_OPEN, kernel)
        roi = cv2.morphologyEx(roi, cv2.MORPH_CLOSE, kernel)

        def select_best(lines, score_center_x):
            found = False
            angle_deg = 0.0
            mid_x = 0.0
            mid_y = 0.0
            if lines is not None:
                best = None
                best_score = 0.0
                for line in lines:
                    x1, y1, x2, y2 = line[0]
                    length = ((x2 - x1) ** 2 + (y2 - y1) ** 2) ** 0.5
                    if length < 40:
                        continue
                    mx = (x1 + x2) * 0.5
                    score = length - abs(mx - score_center_x) * 0.2
                    if score > best_score:
                        best_score = score
                        best = (x1, y1, x2, y2)

                if best is not None:
                    x1, y1, x2, y2 = best
                    angle_deg = degrees(atan2((y2 - y1), (x2 - x1)))
                    if angle_deg > 90:
                        angle_deg -= 180
                    elif angle_deg < -90:
                        angle_deg += 180
                    mid_x = (x1 + x2) * 0.5
                    mid_y = (y1 + y2) * 0.5 + roi_top
                    found = True
            return found, angle_deg, mid_x, mid_y

        edges = cv2.Canny(roi, 60, 180)
        lines = cv2.HoughLinesP(
            edges,
            1,
            np.pi / 180,
            threshold=60,
            minLineLength=80,
            maxLineGap=20
        )

        found, angle_deg, mid_x, mid_y = select_best(lines, w * 0.5)

        roi_right = roi.copy()
        roi_right[:, :int(w * 0.2)] = 0
        edges_right = cv2.Canny(roi_right, 60, 180)
        lines_right = cv2.HoughLinesP(
            edges_right,
            1,
            np.pi / 180,
            threshold=60,
            minLineLength=80,
            maxLineGap=20
        )

        roi_found, _, roi_mid_x, roi_mid_y = select_best(lines_right, w * 0.75)

        with self.lock:
            self.found = found
            self.angle_deg = angle_deg
            self.mid_x = mid_x
            self.mid_y = mid_y
            self.image_w = w
            self.image_h = h
            self.roi_found = roi_found
            self.roi_mid_x = roi_mid_x
            self.roi_mid_y = roi_mid_y

    def get_line_status(self):
        with self.lock:
            return {
                'found': self.found,
                'angle_deg': self.angle_deg,
                'mid_x': self.mid_x,
                'mid_y': self.mid_y,
                'image_w': self.image_w,
                'image_h': self.image_h,
                'roi_found': self.roi_found,
                'roi_mid_x': self.roi_mid_x,
                'roi_mid_y': self.roi_mid_y,
            }


def main(args=None):
    rclpy.init(args=args)
    node = YellowLineDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
