import rclpy
from mct443_msgs.msg import ObstacleState
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String


class LaneBehavior:
    def __init__(self, two_lanes):
        self.target = 'RIGHT_LANE' if two_lanes else 'CENTER'
        self.changing = False
        self.armed = two_lanes
        self.clear_since = None

    def update(self, y, distance, now, centers, trigger, clear_distance, rearm_sec):
        if self.target == 'CENTER':
            return
        if self.changing and abs(y - centers[self.target]) < 0.055:
            self.changing = False
        if self.changing:
            return
        if distance >= clear_distance:
            if self.clear_since is None:
                self.clear_since = now
            self.armed |= now - self.clear_since >= rearm_sec
        else:
            self.clear_since = None
        if self.armed and distance < trigger:
            self.target = 'LEFT_LANE' if self.target == 'RIGHT_LANE' else 'RIGHT_LANE'
            self.changing = True
            self.armed = False
            self.clear_since = None


class TaskStateMachine(Node):
    def __init__(self):
        super().__init__('task_state_machine')
        for name, value in {
            'odom_topic': '/localization/odom', 'obstacle_topic': '/perception/obstacle_state',
            'task_state_topic': '/task/state', 'task': 'task2',
            'right_lane_y_m': 0.0, 'left_lane_y_m': 0.4, 'finish_x_m': 10.0,
            'trigger_distance_m': 1.05, 'clear_distance_m': 1.2, 'rearm_sec': 0.45,
            'sensor_timeout_sec': 0.5,
        }.items():
            self.declare_parameter(name, value)
        self.behavior = LaneBehavior(self.param('task') == 'task2')
        self.centers = {'RIGHT_LANE': self.param('right_lane_y_m'), 'LEFT_LANE': self.param('left_lane_y_m')}
        self.odom = None
        self.scan = None
        self.finished = False
        self.pub = self.create_publisher(String, self.param('task_state_topic'), 10)
        self.create_subscription(Odometry, self.param('odom_topic'), self.on_odom, 10)
        self.create_subscription(ObstacleState, self.param('obstacle_topic'), self.on_scan, 10)
        self.create_timer(0.05, self.step)

    def param(self, name):
        return self.get_parameter(name).value

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        self.odom = self.now(), msg.pose.pose.position

    def on_scan(self, msg):
        self.scan = self.now(), msg.distance_m

    def step(self):
        now = self.now()
        timeout = self.param('sensor_timeout_sec')
        state = 'STOP'
        if self.finished:
            state = 'FINISH'
        elif all(sample is not None and 0 <= now - sample[0] < timeout for sample in (self.odom, self.scan)):
            position = self.odom[1]
            if position.x >= self.param('finish_x_m'):
                self.finished = True
                state = 'FINISH'
            else:
                previous = self.behavior.target
                self.behavior.update(position.y, self.scan[1], now, self.centers,
                                     self.param('trigger_distance_m'), self.param('clear_distance_m'),
                                     self.param('rearm_sec'))
                state = self.behavior.target
                if previous != state:
                    self.get_logger().info(f'Range-triggered lane change to {state}')
                if self.behavior.changing:
                    state = 'CHANGE_' + state
        self.pub.publish(String(data=state))


def main():
    rclpy.init()
    node = TaskStateMachine()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
