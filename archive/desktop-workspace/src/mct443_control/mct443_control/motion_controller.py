import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from sensor_msgs.msg import Imu
from mct443_msgs.msg import LaneState, ObstacleState


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class PID:
    def __init__(self, kp, ki, kd):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.prev = 0.0
        self.integral = 0.0

    def step(self, err, dt):
        self.integral += err * dt
        deriv = 0.0 if dt <= 0 else (err - self.prev) / dt
        self.prev = err
        return self.kp * err + self.ki * self.integral + self.kd * deriv

    def reset(self):
        self.prev = 0.0
        self.integral = 0.0


class MotionController(Node):
    """PID lateral + heading controller; target lane offset is provided by task state machine.

    Lateral error convention: camera-derived `lateral_error_m` positive means lane center
    is left of image center. Heading error is from IMU/odom yaw vs target_x heading (0 here).
    """

    def __init__(self):
        super().__init__('motion_controller')
        for name, default in {
            'cmd_topic': '/model/mct443_amr/cmd_vel', 'pose_topic': '/odom', 'imu_topic': '/imu', 'lane_topic': '/perception/lane_state',
            'obstacle_topic': '/perception/obstacle_state', 'task_state_topic': '/task/state',
            'target_speed_mps': 0.45, 'avoid_speed_mps': 0.28,
            'kp_lateral': 2.2, 'ki_lateral': 0.0, 'kd_lateral': 0.12, 'kp_heading': 1.6,
            'lane_center_offset_right_m': 0.0, 'lane_center_offset_left_m': 0.4,
            'lane_change_rate_mps': 0.35, 'max_steer_z': 1.2, 'max_linear_x': 0.6,
            'obstacle_slow_distance_m': 0.9, 'obstacle_trigger_distance_m': 0.55,
            'obstacle_cooldown_sec': 2.0,
        }.items():
            self.declare_parameter(name, default)

        self.pid_lat = PID(float(self.get_parameter('kp_lateral').value),
                           float(self.get_parameter('ki_lateral').value),
                           float(self.get_parameter('kd_lateral').value))
        self.target_offset = float(self.get_parameter('lane_center_offset_right_m').value)
        self.commanded_offset = self.target_offset
        self.active_state = 'RIGHT_LANE'
        self.lane_state = LaneState()
        self.obstacle_state = ObstacleState()
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.imu_yaw = 0.0
        self.last_time = self.get_clock().now()

        self.cmd_pub = self.create_publisher(Twist, self.get_parameter('cmd_topic').value, 10)
        self.create_subscription(Odometry, self.get_parameter('pose_topic').value, self.odom_cb, 30)
        self.create_subscription(Imu, self.get_parameter('imu_topic').value, self.imu_cb, 30)
        self.create_subscription(LaneState, self.get_parameter('lane_topic').value, self.lane_cb, 20)
        self.create_subscription(ObstacleState, self.get_parameter('obstacle_topic').value, self.obstacle_cb, 20)
        self.create_subscription(String, self.get_parameter('task_state_topic').value, self.task_cb, 10)
        self.timer = self.create_timer(0.05, self.control_step)

    def odom_cb(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = yaw_from_quat(msg.pose.pose.orientation)

    def imu_cb(self, msg):
        self.imu_yaw = yaw_from_quat(msg.orientation)

    def lane_cb(self, msg):
        self.lane_state = msg

    def obstacle_cb(self, msg):
        self.obstacle_state = msg

    def task_cb(self, msg):
        self.active_state = msg.data
        if msg.data == 'FINISH':
            return
        # Task1 uses center (0.0); task2 maps RIGHT/LEFT to configured lane y.
        right = float(self.get_parameter('lane_center_offset_right_m').value)
        left = float(self.get_parameter('lane_center_offset_left_m').value)
        new_offset = self.target_offset
        if 'LEFT' in msg.data:
            new_offset = left
        elif 'RIGHT' in msg.data:
            new_offset = right
        elif 'CENTER' in msg.data:
            new_offset = 0.0
        else:
            new_offset = self.target_offset
        if abs(new_offset - self.target_offset) > 1e-6:
            self.pid_lat.reset()
            self.target_offset = new_offset
            self.get_logger().info(f'Lane target -> {msg.data} (y={self.target_offset:.2f})')

    def control_step(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now
        if dt <= 0:
            return

        cmd = Twist()
        if self.active_state == 'FINISH':
            self.cmd_pub.publish(cmd)
            return
        # Speed: slow when obstacle is close, else cruise.
        speed = float(self.get_parameter('target_speed_mps').value)
        obs = self.obstacle_state
        if obs.obstacle_detected and 0 < obs.distance_m < float(self.get_parameter('obstacle_slow_distance_m').value):
            speed = float(self.get_parameter('avoid_speed_mps').value)
        cmd.linear.x = min(speed, float(self.get_parameter('max_linear_x').value))

        # Smoothly ramp the commanded lane offset so lane changes are gradual.
        max_step = float(self.get_parameter('lane_change_rate_mps').value) * dt
        delta = self.target_offset - self.commanded_offset
        if abs(delta) <= max_step:
            self.commanded_offset = self.target_offset
        else:
            self.commanded_offset += max_step if delta > 0 else -max_step

        # Lane keeping: camera gives error against current lane center.
        lat_err = self.lane_state.lateral_error_m if self.lane_state.lane_detected else 0.0
        # Positive world-y target means robot must steer left (positive z) initially.
        offset_err = (self.commanded_offset - self.y)
        heading_err = -self.imu_yaw
        steer = self.pid_lat.step(lat_err, dt) + float(self.get_parameter('kp_heading').value) * heading_err
        # bias toward target lane using world y difference
        steer += 1.2 * offset_err
        steer = max(-float(self.get_parameter('max_steer_z').value), min(float(self.get_parameter('max_steer_z').value), steer))
        cmd.angular.z = steer
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = MotionController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
