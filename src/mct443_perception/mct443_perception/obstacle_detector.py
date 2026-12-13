import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from mct443_msgs.msg import ObstacleState


class ObstacleDetector(Node):
    """Converts ultrasonic/LiDAR range data into a simple obstacle state.

    In simulation we model the ultrasonic sensor as a narrow gpu_lidar scan.
    On hardware, replace/bridge this with the actual ultrasonic distance topic.
    """

    def __init__(self):
        super().__init__('obstacle_detector')
        self.declare_parameter('scan_topic', '/ultrasonic/scan')
        self.declare_parameter('obstacle_topic', '/perception/obstacle_state')
        self.declare_parameter('distance_threshold_m', 0.45)
        self.declare_parameter('min_valid_range_m', 0.03)
        self.pub = self.create_publisher(ObstacleState, self.get_parameter('obstacle_topic').value, 10)
        self.sub = self.create_subscription(LaserScan, self.get_parameter('scan_topic').value, self.cb, 10)
        self.get_logger().info('Obstacle detector started')

    def cb(self, msg: LaserScan):
        threshold = float(self.get_parameter('distance_threshold_m').value)
        min_valid = float(self.get_parameter('min_valid_range_m').value)
        best_r = float('inf')
        best_a = 0.0
        if not msg.ranges or any(math.isnan(r) for r in msg.ranges):
            return
        for i, r in enumerate(msg.ranges):
            if r < min_valid:
                best_r = 0.0
                break
            if math.isinf(r):
                continue
            if r < msg.range_min or r > msg.range_max:
                continue
            a = msg.angle_min + i * msg.angle_increment
            if r < best_r:
                best_r = r
                best_a = a

        out = ObstacleState()
        out.header = msg.header
        out.source = 'ultrasonic'
        if best_r < threshold:
            out.obstacle_detected = True
            out.distance_m = float(best_r)
            out.angle_rad = float(best_a)
        else:
            out.obstacle_detected = False
            out.distance_m = float(best_r) if math.isfinite(best_r) else float(msg.range_max)
            out.angle_rad = float(best_a)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = ObstacleDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
