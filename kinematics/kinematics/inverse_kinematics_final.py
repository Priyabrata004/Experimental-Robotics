#!/usr/bin/env python3

#Inverse Kinematics Calculation
import rclpy
from rclpy.node import Node
from custom_interfaces.msg import IKinput
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
import math
import numpy as np

# Link lengths and offsets 
d1 = 0.077
a2 = 0.130
a3 = 0.124
a4 = 0.126
th0 =  math.pi/2 - math.atan2(0.024, 0.128)   # ~79°

def wrap(a):
    return (a + math.pi) % (2*math.pi) - math.pi

class IKNode(Node):
    def __init__(self):
        super().__init__('inverse_kinematics_node')
        self.sub_goal = self.create_subscription(IKinput, '/end_effector_goal', self.callback, 10)
        self.sub_state = self.create_subscription(JointState, '/joint_states', self.state_callback, 10)
        self.pub = self.create_publisher(Float64MultiArray, '/joint_angles', 10)

        self.current_joints = [0.0, 0.0, 0.0, 0.0]  # default until we hear /joint_states
        self.get_logger().info('IK node started.')

    def state_callback(self, msg: JointState):
        if len(msg.position) >= 4:
            self.current_joints = list(msg.position[:4])

    def callback(self, msg: IKinput):
        px, py, pz = float(msg.x), float(msg.y), float(msg.z)
        phi = float(msg.phi)

        # base angle
        theta1 = math.atan2(py, (px-0.012))
        print(f"theta1: {theta1} rad")
        print(f"theta1: {theta1*180/math.pi} deg")

        # project into r-z plane
        pr = math.hypot((px-0.012), py)
        r3 = pr
        z3 = pz - d1
        print(f"r3={r3},z3={z3}")

        # wrist center
        r2 = r3 - a4 * math.cos(phi)
        z2 = z3 + a4 * math.sin(phi)
        print(f"r2={r2},z2={z2}")

        # law of cosines
        num = r2**2 + z2**2 - a2**2 - a3**2
        denom = 2 * a2 * a3
        if abs(denom) < 1e-12:
            self.get_logger().error("Denominator zero in law of cosines")
            return

        cos_t3 = num / denom
        if cos_t3 < -1.0 - 1e-9 or cos_t3 > 1.0 + 1e-9:
            self.get_logger().warn("Target unreachable")
            print(f"{cos_t3},{num},{denom}")
            return
        cos_t3 = max(min(cos_t3, 1.0), -1.0)

        theta3_opts = [-math.acos(cos_t3)]
        print(f"theta3: {theta3_opts} rad")
        print(f"theta3: {[theta3*180/math.pi for theta3 in theta3_opts]} deg")
        all_solutions = []

        for theta3 in theta3_opts:
            theta2 = math.atan2(z2, r2) - math.atan2(a3 * math.sin(theta3), (a2 + a3 * math.cos(theta3)))
            print(f"theta2: {theta2}")
            print(f"theta2: {theta2*180/math.pi} deg")
            # theta4 = phi - (theta2 + theta3)
            # print(f"theta4: {theta4}")
            # print(f"theta4: {theta4*180/math.pi} deg")

            th1 = wrap(theta1)
            th2 = -(wrap(theta2)-th0)
            th3 = -(wrap(theta3)+th0)
            theta4 = wrap(phi - (th2+th3))
            th4 = wrap(theta4)

            all_solutions.extend([th1, th2, th3, th4])
            

        if not all_solutions:
            self.get_logger().warn("No valid IK solutions found.")
            return

        
        # publish
        print([th*180/math.pi for th in all_solutions])
        joints = Float64MultiArray()
        joints.data = all_solutions
        self.pub.publish(joints)
        self.get_logger().info(f"IK solution chosen: {all_solutions}")

def main():
    rclpy.init()
    node = IKNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

