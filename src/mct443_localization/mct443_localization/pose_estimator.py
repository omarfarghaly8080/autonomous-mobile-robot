import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


class PlanarEKF:
    def __init__(self):
        self.state = np.zeros(3)
        self.covariance = np.diag([0.001, 0.001, 0.01])

    def predict(self, speed, omega, dt, process_variance):
        heading = self.state[2] + omega * dt / 2
        distance = speed * dt
        jacobian = np.eye(3)
        jacobian[0, 2] = -distance * math.sin(heading)
        jacobian[1, 2] = distance * math.cos(heading)
        self.state += [distance * math.cos(heading), distance * math.sin(heading), omega * dt]
        self.state[2] = wrap(self.state[2])
        self.covariance = jacobian @ self.covariance @ jacobian.T + np.diag(process_variance) * dt

    def correct_heading(self, heading, variance):
        gain = self.covariance[:, 2] / (self.covariance[2, 2] + variance)
        self.state += gain * wrap(heading - self.state[2])
        self.state[2] = wrap(self.state[2])
        residual = np.eye(3)
        residual[:, 2] -= gain
        self.covariance = residual @ self.covariance @ residual.T + np.outer(gain, gain) * variance


class PoseEstimator(Node):
    def __init__(self):
        super().__init__('pose_estimator')
        for name, value in {
            'odom_topic': '/odom', 'imu_topic': '/imu', 'fused_pose_topic': '/localization/pose',
            'publish_tf': True, 'world_frame': 'odom', 'base_frame': 'base_footprint',
            'process_variance': [0.0001, 0.0001, 0.02], 'imu_yaw_variance': 0.0025,
            'sensor_timeout_sec': 0.4,
        }.items():
            self.declare_parameter(name, value)
        self.filter = PlanarEKF()
        self.previous_odom = None
        self.imu = None
        self.used_imu_stamp = None
        self.br = TransformBroadcaster(self)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, self.param('fused_pose_topic'), 10)
        self.odom_pub = self.create_publisher(Odometry, '/localization/odom', 10)
        self.create_subscription(Imu, self.param('imu_topic'), self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, self.param('odom_topic'), self.on_odom, qos_profile_sensor_data)

    def param(self, name):
        return self.get_parameter(name).value

    @staticmethod
    def stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_imu(self, msg):
        heading = yaw(msg.orientation)
        if msg.orientation_covariance[0] != -1 and math.isfinite(heading):
            self.imu = self.stamp(msg), heading

    def on_odom(self, msg):
        stamp = self.stamp(msg)
        previous, self.previous_odom = self.previous_odom, stamp
        if previous is None or stamp <= previous or stamp - previous > self.param('sensor_timeout_sec'):
            return
        twist = msg.twist.twist
        if not all(map(math.isfinite, (twist.linear.x, twist.angular.z))):
            return
        self.filter.predict(twist.linear.x, twist.angular.z, stamp - previous, self.param('process_variance'))
        if self.imu is None or abs(stamp - self.imu[0]) > self.param('sensor_timeout_sec'):
            return
        if self.imu[0] != self.used_imu_stamp:
            self.filter.correct_heading(self.imu[1], self.param('imu_yaw_variance'))
            self.used_imu_stamp = self.imu[0]

        x, y, heading = self.filter.state
        out = Odometry()
        out.header = msg.header
        out.header.frame_id = self.param('world_frame')
        out.child_frame_id = self.param('base_frame')
        out.pose.pose.position.x = x
        out.pose.pose.position.y = y
        out.pose.pose.orientation.z = math.sin(heading / 2)
        out.pose.pose.orientation.w = math.cos(heading / 2)
        for row, ros_row in enumerate((0, 1, 5)):
            for col, ros_col in enumerate((0, 1, 5)):
                out.pose.covariance[6 * ros_row + ros_col] = self.filter.covariance[row, col]
        out.twist = msg.twist
        self.odom_pub.publish(out)
        self.pose_pub.publish(PoseWithCovarianceStamped(header=out.header, pose=out.pose))
        if self.param('publish_tf'):
            transform = TransformStamped(header=out.header, child_frame_id=out.child_frame_id)
            transform.transform.translation.x = x
            transform.transform.translation.y = y
            transform.transform.rotation = out.pose.pose.orientation
            self.br.sendTransform(transform)


def main():
    rclpy.init()
    node = PoseEstimator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
