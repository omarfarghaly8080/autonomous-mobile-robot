import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from mct443_msgs.msg import ObstacleState


class TaskStateMachine(Node):
    """Task2: start right, obstacle at 4m -> left lane, obstacle at 8m -> right lane.
    Publishes target-lane commands consumed by motion_controller. Uses odom x for
    obstacle region gating to reduce false triggers, while lane changes are triggered
    by actual detected obstacles (per project requirement).
    """

    def __init__(self):
        super().__init__('task_state_machine')
        for name, default in {
            'odom_topic': '/odom', 'obstacle_topic': '/perception/obstacle_state',
            'task_state_topic': '/task/state', 'task': 'task2',
            'right_lane_y_m': 0.0, 'left_lane_y_m': 0.4,
            'obstacle1_x_m': 4.0, 'obstacle2_x_m': 8.0,
            'trigger_distance_m': 0.65, 'finish_x_m': 9.7,
        }.items():
            self.declare_parameter(name, default)
        self.x = 0.0
        self.stage = 0
        self.pub = self.create_publisher(String, self.get_parameter('task_state_topic').value, 10)
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value, self.odom_cb, 30)
        self.create_subscription(ObstacleState, self.get_parameter('obstacle_topic').value, self.obstacle_cb, 20)
        self.timer = self.create_timer(0.1, self.publish_state)

    def odom_cb(self, msg):
        self.x = msg.pose.pose.position.x

    def obstacle_cb(self, msg):
        if not msg.obstacle_detected:
            return
        d = msg.distance_m
        trig = float(self.get_parameter('trigger_distance_m').value)
        o1 = float(self.get_parameter('obstacle1_x_m').value)
        o2 = float(self.get_parameter('obstacle2_x_m').value)
        if self.stage == 0 and self.x > o1 - 1.2 and d < trig:
            self.stage = 1
            self.get_logger().info('Obstacle 1 detected -> switching to LEFT lane')
        elif self.stage == 1 and self.x > o2 - 1.2 and d < trig:
            self.stage = 2
            self.get_logger().info('Obstacle 2 detected -> switching to RIGHT lane')

    def publish_state(self):
        msg = String()
        if self.x >= float(self.get_parameter('finish_x_m').value):
            msg.data = 'FINISH'
        elif str(self.get_parameter('task').value) == 'task1':
            msg.data = 'CENTER'
        elif self.stage == 0:
            msg.data = 'RIGHT_LANE'
        elif self.stage == 1:
            msg.data = 'LEFT_LANE'
        else:
            msg.data = 'RIGHT_LANE'
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = TaskStateMachine()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
