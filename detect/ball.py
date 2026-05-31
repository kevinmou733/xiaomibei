import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge

class BallDetector(Node):
    def __init__(self):
        super().__init__('ball_detector_node')
        self.bridge = CvBridge()
        self.image_sub = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.image_callback,
            qos_profile_sensor_data
        )
        self.blue_ball = {'found': False, 'x': 0, 'y': 0, 'r': 0}
        self.orange_ball = {'found': False, 'x': 0, 'y': 0, 'r': 0}
        self.white_ball = {'found': False, 'x': 0, 'y': 0, 'r': 0}
        self.debug_count = 0

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            return

        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        
        # 蓝球：扩大HSV范围以增加检测率
        lower_blue = np.array([90, 50, 80])
        upper_blue = np.array([120, 255, 255])
        blue_mask = cv2.inRange(hsv, lower_blue, upper_blue)
        
        # 橙球：也扩大范围
        lower_orange = np.array([0, 50, 100])
        upper_orange = np.array([25, 255, 255])
        orange_mask = cv2.inRange(hsv, lower_orange, upper_orange)

        # 白球：低饱和度高亮区域
        lower_white = np.array([0, 0, 200])
        upper_white = np.array([180, 40, 255])
        white_mask = cv2.inRange(hsv, lower_white, upper_white)

        self.blue_ball = self.find_ball(blue_mask)
        self.orange_ball = self.find_ball(orange_mask)
        self.white_ball = self.find_ball(white_mask)
        
        # 每50帧打印一次debug信息
        self.debug_count += 1
        if self.debug_count >= 50:
            self.get_logger().info(
                f"Blue ball: {self.blue_ball}, Orange ball: {self.orange_ball}, White ball: {self.white_ball}"
            )
            self.debug_count = 0

    def find_ball(self, mask):
        """Find the nearest (largest apparent) ball and ignore smaller ones."""

        ball_info = {'found': False, 'x': 0, 'y': 0, 'r': 0}

        # Morphology to reduce noise while keeping blobs intact.
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        h, w = mask.shape[:2]
        min_r = 100
        max_r = 250
        min_dist = max(24, int(min_r * 2.0))

        candidates = []

        # Method 1: Hough circles, keep all candidates and pick the largest.
        blurred = cv2.GaussianBlur(mask, (9, 9), 2)
        circles = cv2.HoughCircles(
            blurred,
            cv2.HOUGH_GRADIENT,
            dp=1.2,
            minDist=min_dist,
            param1=120,
            param2=18,
            minRadius=100,
            maxRadius=250
        )

        if circles is not None and len(circles[0]) > 0:
            for x, y, r in np.around(circles[0]):
                r = int(r)
                if r >= min_r:
                    candidates.append({'found': True, 'x': int(x), 'y': int(y), 'r': r})

        # Method 2: Contours, tolerate partial occlusion but enforce size limits.
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        img_area = float(h * w)
        min_area = max(150.0, img_area * 0.0004)
        max_area = img_area * 0.45

        for contour in contours:
            area = cv2.contourArea(contour)
            if area < min_area or area > max_area:
                continue

            (x, y), radius = cv2.minEnclosingCircle(contour)
            if radius < min_r or radius > max_r:
                continue

            perimeter = cv2.arcLength(contour, True)
            if perimeter <= 0:
                continue

            circularity = 4 * np.pi * area / (perimeter ** 2)
            if circularity < 0.35:
                continue

            candidates.append({'found': True, 'x': int(x), 'y': int(y), 'r': int(radius)})

        if candidates:
            best = max(candidates, key=lambda c: c['r'])
            return best

        return ball_info

    def get_ball_status(self):
        return self.blue_ball, self.orange_ball

    def get_white_ball(self):
        return self.white_ball

    def get_all_balls(self):
        return self.blue_ball, self.orange_ball, self.white_ball

def main(args=None):
    rclpy.init(args=args)
    node = BallDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
