#!/usr/bin/env python3
import math
from threading import Lock

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class ImuReader(Node):
    # IMU 读取与朝向控制辅助
    def __init__(self, topic_name='/imu'):
        super().__init__('imu_reader_node')
        self.lock = Lock()
        # 四元数姿态 (x, y, z, w)
        self.orientation = (0.0, 0.0, 0.0, 1.0)
        # 角速度 (rad/s)
        self.angular_velocity = (0.0, 0.0, 0.0)
        # 线加速度 (m/s^2)
        self.linear_acceleration = (0.0, 0.0, 0.0)
        self.stamp = None
        # 目标航向角 (rad)，用于外部控制
        self.target_yaw = None
        self._imu_ready = False
        self._min_quat_norm = 0.01

        self.sub = self.create_subscription(
            Imu,
            topic_name,
            self.imu_callback,
            qos_profile_sensor_data
        )

    def imu_callback(self, msg):
        # 接收 IMU 数据并缓存
        qx = msg.orientation.x
        qy = msg.orientation.y
        qz = msg.orientation.z
        qw = msg.orientation.w
        quat_norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
        if quat_norm < self._min_quat_norm:
            return
        with self.lock:
            self.orientation = (
                qx,
                qy,
                qz,
                qw,
            )
            self.angular_velocity = (
                msg.angular_velocity.x,
                msg.angular_velocity.y,
                msg.angular_velocity.z,
            )
            self.linear_acceleration = (
                msg.linear_acceleration.x,
                msg.linear_acceleration.y,
                msg.linear_acceleration.z,
            )
            self.stamp = msg.header.stamp
            self._imu_ready = True

    def is_ready(self):
        with self.lock:
            return self._imu_ready

    def get_orientation(self):
        # 获取四元数姿态
        with self.lock:
            return self.orientation

    def get_angular_velocity(self):
        # 获取角速度
        with self.lock:
            return self.angular_velocity

    def get_linear_acceleration(self):
        # 获取线加速度
        with self.lock:
            return self.linear_acceleration

    def get_yaw(self):
        # 从四元数计算航向角 (rad)
        with self.lock:
            if not self._imu_ready:
                return None
            qx, qy, qz, qw = self.orientation
        return self._quat_to_yaw(qx, qy, qz, qw)

    def get_yaw_deg(self):
        # 航向角 (deg)
        yaw = self.get_yaw()
        if yaw is None:
            return None
        return math.degrees(yaw)

    def set_target_yaw(self, yaw_rad):
        # 设置目标航向角
        self.target_yaw = yaw_rad

    def get_yaw_error(self, target_yaw=None):
        # 获取目标航向角误差 (rad)
        yaw = self.get_yaw()
        if yaw is None:
            return None
        if target_yaw is None:
            target_yaw = self.target_yaw
        if target_yaw is None:
            return None
        return self._wrap_angle(target_yaw - yaw)

    def compute_yaw_rate(self, target_yaw, kp=1.0, kd=0.2, max_rate=0.6, min_rate=0.05):
        """计算航向角速度指令，供外部运动控制使用。"""
        error = self.get_yaw_error(target_yaw)
        if error is None:
            return 0.0
        yaw_rate = self.get_angular_velocity()[2]
        rate = kp * error - kd * yaw_rate
        if rate > max_rate:
            return max_rate
        if rate < -max_rate:
            return -max_rate
        if min_rate is not None and abs(rate) < min_rate:
            return math.copysign(min_rate, error)
        return rate

    def turn_to(
        self,
        target_yaw_deg,
        kp=1.0,
        kd=0.2,
        max_rate=0.6,
        min_rate=0.05,
        tolerance_deg=1.0,
        stop_rate=0.05,
    ):
        """按绝对航向角转向，返回航向角速度指令。"""
        target_yaw = self._wrap_angle(math.radians(target_yaw_deg))
        self.target_yaw = target_yaw

        error = self.get_yaw_error(target_yaw)
        if error is None:
            return None

        yaw_rate = self.get_angular_velocity()[2]
        if abs(error) <= math.radians(tolerance_deg) and abs(yaw_rate) <= stop_rate:
            self.target_yaw = None
            return 0.0

        return self.compute_yaw_rate(
            target_yaw,
            kp=kp,
            kd=kd,
            max_rate=max_rate,
            min_rate=min_rate,
        )

    @staticmethod
    def _wrap_angle(angle):
        # 将角度归一化到 [-pi, pi]
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    @staticmethod
    def _quat_to_yaw(qx, qy, qz, qw):
        # 四元数转航向角
        siny_cosp = 2.0 * (qw * qz + qx * qy)
        cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
        return math.atan2(siny_cosp, cosy_cosp)


def main(args=None):
    rclpy.init(args=args)
    node = ImuReader()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
