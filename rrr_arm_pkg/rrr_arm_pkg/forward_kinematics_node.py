#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import JointState
import numpy as np

def fk_xyz(q1, q2, q3, L1, L2, L3):
    # Use the closed form derived earlier:
    r = L1 + L2 * np.cos(q2) + L3 * np.cos(q2 + q3)
    x = r * np.cos(q1)
    y = r * np.sin(q1)
    z = - (L2 * np.sin(q2) + L3 * np.sin(q2 + q3))
    return x, y, z

class ForwardKinematicsNode(Node):
    def __init__(self):
        super().__init__('forward_kinematics_node')
        # declare parameters (use meters and radians)
        self.declare_parameter('L1', 0.26666)
        self.declare_parameter('L2', 0.26666)
        self.declare_parameter('L3', 0.26666)

        self.L1 = float(self.get_parameter('L1').value)
        self.L2 = float(self.get_parameter('L2').value)
        self.L3 = float(self.get_parameter('L3').value)

        self.pub = self.create_publisher(PointStamped, '/ee_point', 10)

        # Subscribe to a simple joint angle topic: std_msgs/Float64MultiArray data: [q1,q2,q3]
        self.sub_angles = self.create_subscription(
            Float64MultiArray, '/joint_angles', self.joint_angles_cb, 10)

        # also subscribe to /joint_states if available (extract the first three positions)
        self.sub_js = self.create_subscription(
            JointState, '/joint_states', self.joint_state_cb, 10)

        self.get_logger().info('Forward Kinematics node started. L=[%.3f, %.3f, %.3f] m' % (self.L1, self.L2, self.L3))

    def joint_angles_cb(self, msg: Float64MultiArray):
        if len(msg.data) < 3:
            self.get_logger().warn('joint_angles message must contain three values [q1,q2,q3]')
            return
        q1, q2, q3 = float(msg.data[0]), float(msg.data[1]), float(msg.data[2])
        self.publish_fk(q1, q2, q3)

    def joint_state_cb(self, msg: JointState):
        # If joint_states provides positions, use the first 3
        if msg.position and len(msg.position) >= 3:
            q1, q2, q3 = float(msg.position[0]), float(msg.position[1]), float(msg.position[2])
            self.publish_fk(q1, q2, q3)

    def publish_fk(self, q1, q2, q3):
        x, y, z = fk_xyz(q1, q2, q3, self.L1, self.L2, self.L3)
        p = PointStamped()
        p.header.stamp = self.get_clock().now().to_msg()
        p.header.frame_id = 'base_link'
        p.point.x = float(x)
        p.point.y = float(y)
        p.point.z = float(z)
        self.pub.publish(p)
        self.get_logger().info('EE: x=%.3f y=%.3f z=%.3f' % (x, y, z))

def main(args=None):
    rclpy.init(args=args)
    node = ForwardKinematicsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
