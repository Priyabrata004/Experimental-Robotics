#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose
np.set_printoptions(precision=3,suppress=True)


def dh_transform_calculate(a, alpha, d, theta):
    #Compute Modified DH Transformation Matrix
    return np.array([
        [np.cos(theta), -np.sin(theta), 0, a],
        [np.sin(theta) * np.cos(alpha), np.cos(theta) * np.cos(alpha), -np.sin(alpha), -d * np.sin(alpha)],
        [np.sin(theta) * np.sin(alpha), np.cos(theta) * np.sin(alpha), np.cos(alpha), d * np.cos(alpha)],
        [0, 0, 0, 1]
    ])


class FK(Node):
    def __init__(self):
        super().__init__('forward_kinematics_node') #Node Name

        #Subscribing to topic /joint_states
        self.subscription = self.create_subscription(
            JointState,
            'joint_states', 
            self.listener_callback,
            10)

        #Creating publisher to topic /end_effector_pose
        self.publisher_ = self.create_publisher(Pose, 'end_effector_pose', 10)
        th0=np.pi/2-np.arctan2(0.024,0.128)
        # Modified DH Parameters of Open X Manipulator
        self.dh_params = [
            [0,      0.012,   0.077, 0],   # Joint 1
            [-np.pi/2, 0, 0, -th0],   # Joint 2
            [0,      0.130, 0.0, th0],     # Joint 3
            [0,      0.124, 0.0, 0],      # Joint 4
            [0,    0.126, 0, 0]
        ]

        # self.dh_params = [
        #     [np.pi/2,         0,        0.077,    0],  # Joint 1
        #     [0,   0.130,    0,        -np.pi*11/180],  # Joint 2
        #     [0,    0.135,    0,        np.pi*11/180],  # Joint 3
        #     [0,               0.126,    0,        0]   # Joint 4
        # ]

    def listener_callback(self, msg: JointState):
        thetas = msg.position[:4]                # Extracting joint angle input
        print(thetas)
        #thetas[4]=0

        #Calculating DH Transformation Matrix
        T = np.eye(4)
        for i in range(5):
            alpha, a, d, th = self.dh_params[i]
            if i==4:
                T_i = dh_transform_calculate(a, alpha, d, th)
            else:
                T_i = dh_transform_calculate(a, alpha, d, th+thetas[i])
            T = np.dot(T, T_i)
            print(f"X:{T[0,3]},Y:{T[1,3]},Z:{T[2,3]}")

        # Extracting position from final DH table
        x, y, z = T[0, 3], T[1, 3], T[2, 3]

        # Extract orientation from the final DH table
        R = T[:3, :3]
        qw = np.sqrt(1 + R[0, 0] + R[1, 1] + R[2, 2]) / 2
        qx = (R[2, 1] - R[1, 2]) / (4 * qw)
        qy = (R[0, 2] - R[2, 0]) / (4 * qw)
        qz = (R[1, 0] - R[0, 1]) / (4 * qw)

        pose = Pose()
        pose.position.x = float(x)
        pose.position.y = float(y)
        pose.position.z = float(z)
        pose.orientation.w = float(qw)
        pose.orientation.x = float(qx)
        pose.orientation.y = float(qy)
        pose.orientation.z = float(qz)

        #Publishing Pose
        self.publisher_.publish(pose)
        self.get_logger().info(f'EE Pose -> x:{x:.3f}, y:{y:.3f}, z:{z:.3f}')


def main(args=None):
    rclpy.init(args=args)
    node = FK()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
