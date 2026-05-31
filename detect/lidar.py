import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, LaserScan
from rclpy.qos import qos_profile_sensor_data
import numpy as np
import struct

class LidarDistanceReader(Node):
    def __init__(self):
        super().__init__('lidar_distance_reader_node')
        
        self.distance_to_ball = None
        self.lock = False
        
        # Try subscribing to common lidar topic names
        self.pointcloud_sub = None
        self.laserscan_sub = None
        
        # Try LaserScan first (2D lidar like /scan)
        try:
            self.laserscan_sub = self.create_subscription(
                LaserScan,
                '/scan',
                self.laserscan_callback,
                qos_profile_sensor_data
            )
            self.get_logger().info("Subscribed to /scan (LaserScan)")
        except Exception as e:
            self.get_logger().info(f"Failed to subscribe to /scan: {e}")
        
        # Try PointCloud2 (Livox style)
        try:
            self.pointcloud_sub = self.create_subscription(
                PointCloud2,
                '/camera/depth/points',  # Also try depth camera points
                self.pointcloud_callback,
                qos_profile_sensor_data
            )
            self.get_logger().info("Subscribed to /camera/depth/points (PointCloud2)")
        except Exception as e:
            self.get_logger().info(f"Failed to subscribe to /camera/depth/points: {e}")


    def pointcloud_callback(self, msg):
        """Handle PointCloud2 messages (Livox style)"""
        try:
            # Extract points from PointCloud2
            points = self.pointcloud2_to_array(msg)
            if points is None or len(points) == 0:
                return
            
            # Filter points near the center (front of the robot)
            # Assume x is forward, calculate distance to points in center region
            center_points = self.filter_center_points(points, width=0.3, height=0.3, max_dist=2.0)
            
            if len(center_points) > 0:
                # Find closest point (distance to ball center)
                distances = np.sqrt(np.sum(center_points[:, :3] ** 2, axis=1))
                self.distance_to_ball = float(np.min(distances))
        except Exception as e:
            pass

    def laserscan_callback(self, msg):
        """Handle LaserScan messages (2D lidar)"""
        try:
            # Filter ranges in front-center area
            angle_min = msg.angle_min
            angle_increment = msg.angle_increment
            angle_max = msg.angle_max
            
            # Center region: -30 to +30 degrees
            center_angle_start = -np.pi / 6
            center_angle_end = np.pi / 6
            
            center_ranges = []
            for i, r in enumerate(msg.ranges):
                angle = angle_min + i * angle_increment
                if center_angle_start <= angle <= center_angle_end and msg.range_min <= r <= msg.range_max:
                    center_ranges.append(r)
            
            if len(center_ranges) > 0:
                self.distance_to_ball = float(np.min(center_ranges))
        except Exception as e:
            pass

    def pointcloud2_to_array(self, msg):
        """Convert PointCloud2 to numpy array"""
        try:
            # Parse point cloud data
            points = []
            point_step = msg.point_step
            row_step = msg.row_step
            
            for y in range(msg.height):
                for x in range(msg.width):
                    offset = y * row_step + x * point_step
                    
                    # Read x, y, z coordinates (first 12 bytes: 3 * float32)
                    px = struct.unpack('f', msg.data[offset:offset+4])[0]
                    py = struct.unpack('f', msg.data[offset+4:offset+8])[0]
                    pz = struct.unpack('f', msg.data[offset+8:offset+12])[0]
                    
                    # Filter out NaN/Inf
                    if not (np.isnan(px) or np.isnan(py) or np.isnan(pz) or
                            np.isinf(px) or np.isinf(py) or np.isinf(pz)):
                        points.append([px, py, pz])
            
            return np.array(points) if len(points) > 0 else None
        except Exception:
            return None

    def filter_center_points(self, points, width=0.3, height=0.3, max_dist=2.0):
        """Filter points in the center region in front of the robot"""
        # points: Nx3 array [x, y, z]
        # Center region: x in [0, max_dist], y in [-width/2, width/2], z in [-height/2, height/2]
        mask = (
            (points[:, 0] > 0) & (points[:, 0] <= max_dist) &
            (np.abs(points[:, 1]) <= width / 2) &
            (np.abs(points[:, 2]) <= height / 2)
        )
        return points[mask]

    def get_distance_to_ball(self):
        """Get current distance to ball in meters"""
        return self.distance_to_ball


def main(args=None):
    rclpy.init(args=args)
    node = LidarDistanceReader()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
