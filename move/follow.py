import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge

class LineFollower(Node):
    def __init__(self):
        super().__init__('line_follower_node')
        self.bridge = CvBridge()
        self.image_sub = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.image_callback,
            qos_profile_sensor_data
        )
        
        # 保存计算得出的期望速度
        self.vx = 0.4
        self.vy = 0.0
        self.vyaw = 0.0
        
        # 画面中间 x 坐标
        self.center_x = 320 # 默认640宽
        # 是否成功检测到线
        self.tracked = False
        # 车道半宽估计(像素)，用于只看到单边时居中
        self.lane_half_width = 260.0

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.get_logger().error(f"CV Bridge Error: {e}")
            return

        height, width, _ = cv_image.shape
        self.center_x = width // 2

        # 转换为HSV分离黄色
        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        
        # 黄色HSV阈值 (需要根据仿真环境光照实际调整，已放宽)
        lower_yellow = np.array([15, 60, 60])
        upper_yellow = np.array([40, 255, 255])
        
        mask = cv2.inRange(hsv, lower_yellow, upper_yellow)
        
        # 感兴趣区域 (ROI)，只看图像下半部分
        roi_top = height // 2
        roi_mask = mask[roi_top:height, :]
        
        # 寻找轮廓
        contours, _ = cv2.findContours(roi_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        target_x = self.center_x
        self.tracked = False
        
        if len(contours) > 0:
            # 按面积从大到小排序保存
            contours = sorted(contours, key=cv2.contourArea, reverse=True)
            valid_contours = [c for c in contours if cv2.contourArea(c) > 50] # 过滤噪点
            
            left_cxs = []
            right_cxs = []
            for c in valid_contours:
                M = cv2.moments(c)
                if M['m00'] > 0:
                    cx = int(M['m10'] / M['m00'])
                    # 以画面中线区分左右车道线
                    if cx < width // 2:
                        left_cxs.append(cx)
                    else:
                        right_cxs.append(cx)
            
            if left_cxs and right_cxs:
                # 两边都有线：取左右分别最大的那一块的中心点
                left_x = left_cxs[0]
                right_x = right_cxs[0]
                target_x = (left_x + right_x) // 2
                lane_width = abs(right_x - left_x)
                if lane_width > 0:
                    half_width = lane_width * 0.5
                    self.lane_half_width = 0.8 * self.lane_half_width + 0.2 * half_width
                    self.lane_half_width = min(max(self.lane_half_width, 150.0), 360.0)
                self.tracked = True
            elif left_cxs:
                # 只看到了左侧黄线，强制将路线中心推向右边（假设半路宽约 260 像素）
                target_x = left_cxs[0] + self.lane_half_width
                self.tracked = True
            elif right_cxs:
                # 只看到了右侧黄线，强制将路线中心推向左边
                target_x = right_cxs[0] - self.lane_half_width
                self.tracked = True

        target_x = int(min(max(target_x, 0), width - 1))

        # 根据 target_x 和实际中心计算误差，生成角速度 (PD 控制)
        error_x = self.center_x - target_x
        
        # 1. 显著调大比例控制系数(从0.005增至0.015)，稍微偏离就猛打方向
        k_p = 0.005
        self.vyaw = error_x * k_p
        
        # 2. 激进的减速策略：偏离越大，走得越慢，把时间留给“转向动作”
        if abs(error_x) < 40:
            self.vx = 0.4   # 位于路正中央，正常速度
        elif abs(error_x) < 120:
            self.vx = 0.3   # 开始跑偏，减速
        else:
            self.vx = 0.2   # 严重跑偏（快压线了），龟速前进，优先原地摆正姿态

    def get_velocity(self):
        """
        供主程序调用的接口，获取当前期望的前进、侧移和旋转速度
        """
        return self.vx, self.vy, self.vyaw