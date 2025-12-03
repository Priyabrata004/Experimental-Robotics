#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose
import numpy as np

class FKValidation(Node):
    def __init__(self):
        super().__init__('fk_validation')

        # Publisher: send joint positions to Gazebo
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)

        # Subscribers
        #self.create_subscription(JointState, '/joint_states', self.joint_cb, 10)
        self.create_subscription(Pose, '/end_effector_pose', self.fk_cb, 10)   # from FK node
        self.create_subscription(Pose, '/gazebo_end_effector_pose', self.gazebo_cb, 10)  

        # Storage
        self.fk_pose = None
        self.gz_pose = None

        # List of test joint configs
        self.joint_list = [
            [0.0, 0.0, 0.0, 0.0],
            [0.5, -0.5, 0.3, 0.0],
            [1.0, 0.2, -0.5, 0.7]
        ]
        self.current_index = 0

        # Timer to step through test cases
        self.timer = self.create_timer(5.0, self.run_test)

    #def joint_cb(self, msg: JointState):
        #self.get_logger().info(f"Gazebo joints: {np.round(msg.position[:4],3)}")

    def fk_cb(self, msg: Pose):
        self.fk_pose = np.array([msg.position.x, msg.position.y, msg.position.z])

    def gazebo_cb(self, msg: Pose):
        self.gz_pose = np.array([msg.position.x, msg.position.y, msg.position.z])
        self.compare_results()

    def run_test(self):
        if self.current_index >= len(self.joint_list):
            self.get_logger().info("All tests done.")
            return

        target_joints = self.joint_list[self.current_index]

        # Send joints to Gazebo
        js = JointState()
        js.name = ["joint1", "joint2", "joint3", "joint4"]
        js.position = target_joints
        self.joint_pub.publish(js)

        self.get_logger().info(f"Sent joints {np.round(target_joints,3)}")

        self.current_index += 1

    def compare_results(self):
        if self.fk_pose is not None and self.gz_pose is not None:
            diff = self.gz_pose - self.fk_pose
            self.get_logger().info(
                f"FK Pose: {self.fk_pose.round(3)} | Gazebo Pose: {self.gz_pose.round(3)} | Diff: {diff.round(3)}"
            )

def main(args=None):
    rclpy.init(args=args)
    node = FKValidation()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
