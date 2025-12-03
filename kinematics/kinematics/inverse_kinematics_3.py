#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np

from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped


# ---------- Robot geometry ----------
d1 = 0.077   # m
a2 = 0.130   # m
a3 = 0.135   # m
a4 = 0.126   # m
EPS = 1e-9


def clamp(v, lo=-1.0, hi=1.0):
    return max(lo, min(hi, v))


def wrap_deg(angle_deg):
    return ((angle_deg + 180) % 360) - 180


def inverse_kinematics_openmanipulator_x(px, py, pz, phi_deg):
    solutions = []
    theta1_rad = np.arctan2(py, px)
    pr = np.hypot(px, py)
    r3 = pr
    z3 = pz - d1
    phi = np.radians(phi_deg)
    r2 = r3 - a4 * np.cos(phi)
    z2 = z3 - a4 * np.sin(phi)
    R2 = r2 * r2 + z2 * z2

    num = R2 - (a2 * a2 + a3 * a3)
    den = 2 * a2 * a3
    cos_theta3 = clamp(num / den)
    if abs(cos_theta3) > 1.0 + 1e-12:
        return []

    theta3_rad_options = [np.arccos(cos_theta3), -np.arccos(cos_theta3)]

    for theta3_rad in theta3_rad_options:
        sin_theta3 = np.sin(theta3_rad)
        cos_theta3 = np.cos(theta3_rad)
        A = a2 + a3 * cos_theta3
        B = a3 * sin_theta3
        if R2 < EPS:
            continue

        cos_theta2 = (A * r2 + B * z2) / R2
        sin_theta2 = (A * z2 - B * r2) / R2
        theta2_rad = np.arctan2(sin_theta2, cos_theta2)
        theta4_rad = phi - (theta2_rad + theta3_rad)

        theta0 = 11.0  # deg offset from paper

        t1 = wrap_deg(np.degrees(theta1_rad))
        t2 = wrap_deg(np.degrees(theta2_rad)) + theta0
        t3 = wrap_deg(np.degrees(theta3_rad)) - theta0
        t4 = wrap_deg(np.degrees(theta4_rad))

        solutions.append([t1, t2, t3, t4])
    return solutions


class IKNode(Node):
    def __init__(self):
        super().__init__('ik_node')
        self.publisher_ = self.create_publisher(JointState, 'ik_solution', 10)
        self.subscriber_ = self.create_subscription(PoseStamped, 'ee_target', self.target_callback, 10)
        self.get_logger().info("IK Node started ✅ (subscribing to /ee_target, publishing to /ik_solution)")

    def target_callback(self, msg):
        # Position
        px, py, pz = msg.pose.position.x, msg.pose.position.y, msg.pose.position.z
        # Orientation -> yaw
        import math
        q = msg.pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        phi_deg = np.degrees(yaw)

        sols = inverse_kinematics_openmanipulator_x(px, py, pz, phi_deg)
        if not sols:
            self.get_logger().warn(f"No IK solution for ({px:.3f}, {py:.3f}, {pz:.3f}, φ={phi_deg:.1f})")
            return

        joint_angles = sols[0]
        self.get_logger().info(f"Target=({px:.3f},{py:.3f},{pz:.3f}, φ={phi_deg:.1f}) -> IK={joint_angles}")

        js = JointState()
        js.name = ["joint1", "joint2", "joint3", "joint4"]
        js.position = [np.radians(a) for a in joint_angles]  # rad for Gazebo
        self.publisher_.publish(js)


def main(args=None):
    rclpy.init(args=args)
    node = IKNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()