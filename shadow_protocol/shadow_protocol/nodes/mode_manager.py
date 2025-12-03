#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from turtlesim.srv import TeleportAbsolute
from turtlesim.msg import Pose as Tpose
import math

class ModeManager(Node):
    def __init__(self):
        super().__init__('mode_manager')
        self.mode = 'chain'
        self.sub = self.create_subscription(Bool, '/teleop/mode_toggle', self.toggle_cb, 10)
        self.leader_pose = None
        self.sub_leader = self.create_subscription(Tpose, '/leader/turtle1/pose', self.leader_cb, 10)
        self.cli_f1 = self.create_client(TeleportAbsolute, '/follower1/turtle1/teleport_absolute')
        self.cli_f2 = self.create_client(TeleportAbsolute, '/follower2/turtle1/teleport_absolute')
        while not self.cli_f1.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for follower1 teleport service...')
        while not self.cli_f2.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for follower2 teleport service...')

    def leader_cb(self, msg):
        self.leader_pose = msg

    def toggle_cb(self, msg):
        if not msg.data:
            return
        if self.leader_pose is None:
            self.get_logger().warn('No leader pose yet.')
            return
        if self.mode == 'chain':
            self.get_logger().info('Switching to triangle formation')
            self.to_triangle()
            self.mode = 'triangle'
        else:
            self.get_logger().info('Switching to chain formation')
            self.to_chain()
            self.mode = 'chain'

    def to_triangle(self):
        r = 1.0
        angles = [math.radians(60), math.radians(-60)]
        for i, cli in enumerate([self.cli_f1, self.cli_f2]):
            ang = angles[i]
            x = self.leader_pose.x + r * math.cos(ang)
            y = self.leader_pose.y + r * math.sin(ang)
            req = TeleportAbsolute.Request()
            req.x = float(x); req.y = float(y); req.theta = 0.0
            cli.call_async(req)
        self.get_logger().info('Triangle teleport requests sent.')

    def to_chain(self):
        d1 = 1.0; d2 = 2.0
        req1 = TeleportAbsolute.Request(); req1.x = float(self.leader_pose.x - d1); req1.y = float(self.leader_pose.y); req1.theta=0.0
        req2 = TeleportAbsolute.Request(); req2.x = float(self.leader_pose.x - d2); req2.y = float(self.leader_pose.y); req2.theta=0.0
        self.cli_f1.call_async(req1)
        self.cli_f2.call_async(req2)
        self.get_logger().info('Chain teleport requests sent.')

def main(args=None):
    rclpy.init(args=args)
    node = ModeManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
