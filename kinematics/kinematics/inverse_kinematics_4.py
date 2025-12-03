#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import math
import numpy as np
from std_msgs.msg import Float64MultiArray
from custom_interfaces.msg import IKinput
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import tf2_ros
import tf_transformations
import rclpy.duration

# --- Robot geometry ---
d1 = 0.077
a2 = 0.130
a3 = 0.124
a4 = 0.126
th0 = math.pi/2 - math.atan2(0.024, 0.128)

def wrap(a):
    return (a + math.pi) % (2*math.pi) - math.pi


# =====================================
# === INVERSE KINEMATICS NODE ===
# =====================================
class IKNode(Node):
    def __init__(self):
        super().__init__('inverse_kinematics_node')
        self.sub_goal = self.create_subscription(IKinput, '/end_effector_goal', self.callback, 10)
        self.sub_state = self.create_subscription(JointState, '/joint_states', self.state_callback, 10)
        self.pub = self.create_publisher(Float64MultiArray, '/joint_angles', 10)
        self.current_joints = [0.0, 0.0, 0.0, 0.0]
        self.get_logger().info('IK node started.')

    def state_callback(self, msg: JointState):
        if len(msg.position) >= 4:
            self.current_joints = list(msg.position[:4])

    def callback(self, msg: IKinput):
        px, py, pz = msg.x, msg.y, msg.z
        phi = msg.phi

        theta1 = math.atan2(py, px)
        pr = math.hypot(px, py)
        r3 = pr
        z3 = pz - d1
        r2 = r3 - a4 * math.cos(phi)
        z2 = z3 + a4 * math.sin(phi)

        num = r2**2 + z2**2 - a2**2 - a3**2
        denom = 2 * a2 * a3
        if abs(denom) < 1e-12:
            self.get_logger().error("Zero denominator in cosine law")
            return
        cos_t3 = num / denom
        if cos_t3 < -1.0 or cos_t3 > 1.0:
            self.get_logger().warn("Unreachable target")
            return
        cos_t3 = max(min(cos_t3, 1.0), -1.0)
        theta3_opts = [math.acos(cos_t3), -math.acos(cos_t3)]
        all_solutions = []

        for theta3 in theta3_opts:
            theta2 = math.atan2(z2, r2) - math.atan2(a3 * math.sin(theta3), (a2 + a3 * math.cos(theta3)))
            theta4 = phi - (theta2 + theta3)

            th1 = wrap(theta1)
            th2 = wrap(theta2) - th0
            th3 = wrap(theta3) + th0
            th4 = wrap(theta4)

            all_solutions.extend([th1, th2, th3, th4])

        joints = Float64MultiArray()
        joints.data = all_solutions
        self.pub.publish(joints)
        self.get_logger().info(f"IK solutions: {np.round(all_solutions, 3).tolist()}")


# =====================================
# === VERIFIER NODE ===
# =====================================
class IKVerifier(Node):
    def __init__(self):
        super().__init__('ik_verifier')

        # Publishers/subscribers
        self.goal_pub = self.create_publisher(IKinput, '/end_effector_goal', 10)
        self.joint_sub = self.create_subscription(Float64MultiArray, '/joint_angles', self.joint_callback, 10)
        self.traj_pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)

        # TF to read back EE pose
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Test goals: x, y, z, phi (rad)
        self.targets = [
            (0.274, 0.0, 0.205, 0.0),
            (0.148, 0.0, 0.079, 1.57),
            (0.2, 0.0, 0.15, 0.0),
            (0.1, 0.1, 0.2, 0.3),
            (0.05, -0.1, 0.25, -0.2)
        ]
        self.index = 0
        self.received_solution = None

        # Timer
        self.timer = self.create_timer(6.0, self.run_test)
        self.get_logger().info("IK Verifier node started ✅")

    def run_test(self):
        if self.index >= len(self.targets):
            self.get_logger().info("✅ All targets tested")
            return

        x, y, z, phi = self.targets[self.index]
        msg = IKinput()
        msg.x, msg.y, msg.z, msg.phi = x, y, z, phi
        self.goal_pub.publish(msg)
        self.get_logger().info(f"\n🎯 Target {self.index+1}: x={x:.3f}, y={y:.3f}, z={z:.3f}, phi={phi:.3f}")

    def joint_callback(self, msg: Float64MultiArray):
        """Receives IK joint solutions, sends them to Gazebo, verifies EE pose"""
        if len(msg.data) < 4:
            return
        sol = msg.data[4:]
        self.get_logger().info(f"Received IK → {np.round(sol, 3).tolist()}")

        # Send to Gazebo controller
        traj = JointTrajectory()
        traj.joint_names = ["joint1", "joint2", "joint3", "joint4"]

        pt = JointTrajectoryPoint()
        pt.positions = sol
        pt.time_from_start = rclpy.duration.Duration(seconds=1.5).to_msg()
        traj.points = [pt]

        self.traj_pub.publish(traj)
        self.get_logger().info("Sent to /arm_controller/joint_trajectory")

        # Wait and verify EE pose after movement
        self.create_timer(3.0, self.verify_pose)
        self.index += 1

    def verify_pose(self):
        try:
            trans = self.tf_buffer.lookup_transform("world", "end_effector_link", rclpy.time.Time())
            pos = trans.transform.translation
            rot = trans.transform.rotation
            q = [rot.x, rot.y, rot.z, rot.w]
            roll, pitch, yaw = tf_transformations.euler_from_quaternion(q)

            target = self.targets[self.index - 1]
            x_t, y_t, z_t, _ = target
            err = math.sqrt((x_t - (pos.x-0.012))**2 + (y_t - pos.y)**2 + (z_t - pos.z)**2)

            self.get_logger().info(
                f"Gazebo EE → x={pos.x:.3f}, y={pos.y:.3f}, z={pos.z:.3f}, yaw={yaw:.2f} rad"
            )
            self.get_logger().info(f"Position error = {err:.4f} m")

        except Exception as e:
            self.get_logger().warn(f"TF lookup failed: {e}")


# =====================================
# === MAIN ENTRY POINT ===
# =====================================
def main(args=None):
    rclpy.init(args=args)
    node_ik = IKNode()
    node_verifier = IKVerifier()
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node_ik)
    executor.add_node(node_verifier)
    try:
        executor.spin()
    finally:
        node_ik.destroy_node()
        node_verifier.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
