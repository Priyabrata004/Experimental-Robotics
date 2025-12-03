#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from turtlesim.msg import Pose as Tpose
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32
import math

class FollowerController(Node):
    def __init__(self):
        super().__init__('follower_controller')
        self.declare_parameter('robot_name', 'follower1')
        self.declare_parameter('leader_topic', '/leader/turtle1/pose')
        self.declare_parameter('cmd_topic', '/follower1/turtle1/cmd_vel')
        self.declare_parameter('follow_gap_topic', '/teleop/gap_leader')

        self.robot_name = self.get_parameter('robot_name').get_parameter_value().string_value
        self.leader_topic = self.get_parameter('leader_topic').get_parameter_value().string_value
        self.cmd_topic = self.get_parameter('cmd_topic').get_parameter_value().string_value
        self.follow_gap_topic = self.get_parameter('follow_gap_topic').get_parameter_value().string_value

        self.leader_pose = None
        self.self_pose = None
        self.safe_distance = 1.0

        self.sub_leader = self.create_subscription(Tpose, self.leader_topic, self.leader_cb, 10)
        self.sub_self = self.create_subscription(Tpose, f'/{self.robot_name}/turtle1/pose', self.self_cb, 10)
        self.sub_gap = self.create_subscription(Float32, self.follow_gap_topic, self.gap_cb, 10)

        self.pub_cmd = self.create_publisher(Twist, self.cmd_topic, 10)
        self.create_timer(0.05, self.control_loop)

    def leader_cb(self, msg):
        self.leader_pose = msg

    def self_cb(self, msg):
        self.self_pose = msg

    def gap_cb(self, msg):
        self.safe_distance = float(msg.data)

    def control_loop(self):
        if self.leader_pose is None or self.self_pose is None:
            return

        lx, ly = self.leader_pose.x, self.leader_pose.y
        sx, sy = self.self_pose.x, self.self_pose.y

        dx = lx - sx
        dy = ly - sy
        distance = math.hypot(dx, dy)
        target_angle = math.atan2(dy, dx)
        yaw = self.self_pose.theta
        yaw_err = ((target_angle - yaw) + math.pi) % (2*math.pi) - math.pi

        err = distance - self.safe_distance

        k_dist = 1.0
        k_yaw = 3.0

        linear = k_dist * err
        angular = k_yaw * yaw_err

        max_lin = 2.0
        max_ang = 3.0
        linear = max(-max_lin, min(max_lin, linear))
        angular = max(-max_ang, min(max_ang, angular))

        if abs(err) < 0.05 and abs(yaw_err) < 0.05:
            linear = 0.0
            angular = 0.0

        twist = Twist()
        twist.linear.x = linear
        twist.angular.z = angular
        self.pub_cmd.publish(twist)

def main(args=None):
    rclpy.init(args=args)
    node = FollowerController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
