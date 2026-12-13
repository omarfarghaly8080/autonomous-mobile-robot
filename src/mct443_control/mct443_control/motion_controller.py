import math

import rclpy
from geometry_msgs.msg import Twist
from mct443_msgs.msg import LaneState, ObstacleState
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_msgs.msg import Bool, String


def clamp(value, bound):
    return max(-bound, min(bound, value))


class PID:
    def __init__(self, kp, ki, kd, limit):
        self.kp, self.ki, self.kd, self.limit = kp, ki, kd, limit
        self.reset()

    def reset(self):
        self.previous = None
        self.integral = 0.0

    def step(self, error, dt, feedforward=0.0):
        derivative = 0.0 if self.previous is None else (error - self.previous) / dt
        self.previous = error
        integral = self.integral + error * dt
        output = feedforward + self.kp * error + self.ki * integral + self.kd * derivative
        if abs(output) <= self.limit or output * error < 0:
            self.integral = integral
        return clamp(output, self.limit)


class MotionController(Node):
    def __init__(self):
        super().__init__('motion_controller')
        for name, value in {
            'cmd_topic': '/model/mct443_amr/cmd_vel', 'pose_topic': '/localization/odom',
            'lane_topic': '/perception/lane_state', 'obstacle_topic': '/perception/obstacle_state',
            'task_state_topic': '/task/state', 'target_speed_mps': 0.38, 'avoid_speed_mps': 0.23,
            'kp_lateral': 2.5, 'ki_lateral': 0.0, 'kd_lateral': 0.0, 'kp_heading': 3.5,
            'kp_speed': 0.32, 'ki_speed': 0.35, 'kd_speed': 0.0, 'path_gain': 4.0,
            'lane_center_offset_right_m': 0.0, 'lane_center_offset_left_m': 0.4,
            'max_steer_z': 1.4, 'max_linear_x': 0.52, 'sensor_timeout_sec': 0.55,
            'emergency_distance_m': 0.16, 'lane_loss_timeout_sec': 1.8,
            'finish_approach_x_m': 9.5,
        }.items():
            self.declare_parameter(name, value)
        self.lateral_pid = PID(*(self.param(p) for p in ('kp_lateral', 'ki_lateral', 'kd_lateral', 'max_steer_z')))
        self.speed_pid = PID(*(self.param(p) for p in ('kp_speed', 'ki_speed', 'kd_speed', 'max_linear_x')))
        self.samples = {}
        self.last_lane = None
        self.stop_latched = False
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.cmd_pub = self.create_publisher(Twist, self.param('cmd_topic'), 10)
        for msg_type, topic, key in (
            (Odometry, 'pose_topic', 'pose'), (LaneState, 'lane_topic', 'lane'),
            (ObstacleState, 'obstacle_topic', 'range'), (String, 'task_state_topic', 'state'),
        ):
            self.create_subscription(msg_type, self.param(topic), lambda msg, k=key: self.record(k, msg), 10)
        self.create_subscription(Bool, '/safety/estop', self.estop, 10)
        self.previous = self.wall_clock.now()
        self.create_timer(0.05, self.step, clock=self.wall_clock)

    def param(self, name):
        return self.get_parameter(name).value

    def estop(self, msg):
        self.stop_latched |= msg.data

    def record(self, key, msg):
        now = self.wall_clock.now()
        self.samples[key] = now, msg
        if key == 'lane' and msg.lane_detected:
            self.last_lane = now

    def stop(self):
        self.lateral_pid.reset()
        self.speed_pid.reset()
        self.cmd_pub.publish(Twist())

    def step(self):
        now = self.wall_clock.now()
        dt = (now - self.previous).nanoseconds * 1e-9
        self.previous = now
        if dt <= 0:
            return
        timeout = self.param('sensor_timeout_sec')
        if self.stop_latched or any(
            key not in self.samples or (now - self.samples[key][0]).nanoseconds * 1e-9 >= timeout
            for key in ('pose', 'lane', 'range', 'state')
        ):
            self.stop()
            return
        state = self.samples['state'][1].data
        distance = self.samples['range'][1].distance_m
        if state in ('STOP', 'FINISH') or not math.isfinite(distance) or distance <= self.param('emergency_distance_m'):
            self.stop()
            return
        pose = self.samples['pose'][1]
        lane = self.samples['lane'][1]
        position = pose.pose.pose.position
        q = pose.pose.pose.orientation
        heading = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        changing = state.startswith('CHANGE_')
        speed = self.param('avoid_speed_mps' if changing else 'target_speed_mps')
        if state == 'CENTER':
            lost_lane = self.last_lane is None or (
                now - self.last_lane
            ).nanoseconds * 1e-9 > self.param('lane_loss_timeout_sec')
            if lost_lane and position.x < self.param('finish_approach_x_m'):
                self.stop()
                return
            camera_error = lane.lateral_error_m if lane.lane_detected else -position.y
            steer = self.lateral_pid.step(camera_error, dt) - self.param('kp_heading') * heading
        else:
            side = 'left' if state.endswith('LEFT_LANE') else 'right'
            target_y = self.param(f'lane_center_offset_{side}_m')
            target_heading = clamp(self.param('path_gain') * (target_y - position.y), 0.75)
            steer = self.param('kp_heading') * (target_heading - heading)
        command = Twist()
        command.linear.x = max(0.0, self.speed_pid.step(speed - pose.twist.twist.linear.x, dt, speed))
        command.angular.z = clamp(steer, self.param('max_steer_z'))
        self.cmd_pub.publish(command)


def main():
    rclpy.init()
    node = MotionController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        rclpy.try_shutdown()
