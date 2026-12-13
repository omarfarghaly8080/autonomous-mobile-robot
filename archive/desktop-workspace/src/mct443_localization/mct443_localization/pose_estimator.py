import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from tf2_ros import TransformBroadcaster


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class PoseEstimator(Node):
    """Localization: pass through odom pose, optionally overwrite yaw from IMU."""

    def __init__(self):
        super().__init__('pose_estimator')
        self.declare_parameter('use_imu_heading', True)
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('imu_topic', '/imu')
        self.declare_parameter('fused_pose_topic', '/localization/pose')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('world_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.last_imu_yaw = None
        self.br = TransformBroadcaster(self)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, self.get_parameter('fused_pose_topic').value, 10)
        self.sub_imu = self.create_subscription(Imu, self.get_parameter('imu_topic').value, self.imu_cb, 20)
        self.sub_odom = self.create_subscription(Odometry, self.get_parameter('odom_topic').value, self.odom_cb, 30)

    def imu_cb(self, msg: Imu):
        self.last_imu_yaw = yaw_from_quat(msg.orientation)

    def odom_cb(self, msg: Odometry):
        out = PoseWithCovarianceStamped()
        out.header = msg.header
        out.header.frame_id = self.get_parameter('world_frame').value
        out.pose = msg.pose
        use_imu = bool(self.get_parameter('use_imu_heading').value)
        if use_imu and self.last_imu_yaw is not None:
            half = self.last_imu_yaw / 2.0
            out.pose.pose.orientation.x = 0.0
            out.pose.pose.orientation.y = 0.0
            out.pose.pose.orientation.z = math.sin(half)
            out.pose.pose.orientation.w = math.cos(half)
        self.pub.publish(out)
        if self.get_parameter('publish_tf').value:
            t = TransformStamped()
            t.header.stamp = out.header.stamp
            t.header.frame_id = self.get_parameter('world_frame').value
            t.child_frame_id = self.get_parameter('base_frame').value
            t.transform.translation.x = out.pose.pose.position.x
            t.transform.translation.y = out.pose.pose.position.y
            t.transform.translation.z = out.pose.pose.position.z
            t.transform.rotation = out.pose.pose.orientation
            self.br.sendTransform(t)


def main():
    rclpy.init()
    node = PoseEstimator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
