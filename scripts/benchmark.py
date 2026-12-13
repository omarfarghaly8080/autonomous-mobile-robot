#!/usr/bin/env python3
"""Launch a scenario and report measurements from Gazebo ground truth."""
import argparse
import json
import math
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Contacts
from std_msgs.msg import String


class Benchmark(Node):
    def __init__(self, args):
        super().__init__('mct443_benchmark')
        self.args = args
        self.centers = (0.0, 0.4) if args.task == 2 else (0.0,)
        self.collisions = set()
        self.lane_changes = []
        self.errors = []
        self.violations = 0
        self.outside = False
        self.started = self.finished = None
        self.finish_state = False
        self.position = None
        self.create_subscription(Odometry, '/model/mct443_amr/odometry_ground_truth',
                                 self.on_pose, qos_profile_sensor_data)
        self.create_subscription(String, '/task/state', self.on_state, 10)
        if args.task == 2:
            for lane in ('left', 'right'):
                self.create_subscription(Contacts, f'/metrics/contact/{lane}',
                                         lambda msg, side=lane: self.on_contact(msg, side),
                                         qos_profile_sensor_data)

    def on_contact(self, msg, lane):
        if msg.contacts:
            self.collisions.add(lane)

    def on_state(self, msg):
        if msg.data.startswith('CHANGE_') and (
            not self.lane_changes or self.lane_changes[-1] != msg.data
        ):
            self.lane_changes.append(msg.data)
        self.finish_state |= msg.data == 'FINISH'

    def on_pose(self, msg):
        if self.finished is not None:
            return
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        pose = msg.pose.pose
        x, y = pose.position.x, pose.position.y
        self.position = (x, y)
        if self.started is None:
            if x < 0.01:
                return
            self.started = stamp
        self.errors.append(min(abs(y - center) for center in self.centers))
        q = pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        extent = (self.args.width * abs(math.cos(yaw)) + self.args.length * abs(math.sin(yaw))) / 2
        outside = y - extent < -0.2 or y + extent > self.centers[-1] + 0.2
        self.violations += outside and not self.outside
        self.outside = outside
        if x >= 10.0:
            self.finished = stamp

    def result(self):
        errors = self.errors
        return {
            'task': self.args.task,
            'completed': self.finished is not None,
            'controller_finished': self.finish_state,
            'completion_time_sim_sec': None if self.finished is None else self.finished - self.started,
            'last_ground_truth_xy_m': self.position,
            'lateral_rmse_m': None if not errors else math.sqrt(sum(e * e for e in errors) / len(errors)),
            'lateral_max_m': max(errors, default=None),
            'obstacles_contacted': sorted(self.collisions),
            'collision_count': len(self.collisions),
            'outer_boundary_violation_count': self.violations,
            'lane_changes': self.lane_changes,
            'pose_samples': len(errors),
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('task', type=int, choices=(1, 2))
    parser.add_argument('--timeout', type=float, default=180, help='wall-clock seconds')
    parser.add_argument('--width', type=float, default=0.22)
    parser.add_argument('--length', type=float, default=0.25)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    rclpy.init()
    node = Benchmark(args)
    log = args.output.with_suffix('.launch.log')
    with log.open('w') as stream:
        process = subprocess.Popen(['ros2', 'launch', 'mct443_bringup',
                                    f'task{args.task}_full.launch.py'], stdout=stream, stderr=stream)
        try:
            deadline = time.monotonic() + args.timeout
            while time.monotonic() < deadline and process.poll() is None:
                rclpy.spin_once(node, timeout_sec=0.1)
                if node.finished is not None and node.finish_state:
                    break
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
            result = node.result()
            node.destroy_node()
            rclpy.try_shutdown()
    payload = json.dumps(result, indent=2) + '\n'
    args.output.write_text(payload)
    print(payload, end='')
    expected = [] if args.task == 1 else ['CHANGE_LEFT_LANE', 'CHANGE_RIGHT_LANE']
    return int(not result['completed'] or not result['controller_finished'] or
               result['collision_count'] != 0 or result['outer_boundary_violation_count'] != 0 or
               result['lane_changes'] != expected)


if __name__ == '__main__':
    raise SystemExit(main())
