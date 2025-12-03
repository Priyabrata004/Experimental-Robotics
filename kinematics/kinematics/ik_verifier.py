#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from custom_interfaces.msg import IKinput
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
import tf2_ros
import tf_transformations
import numpy as np
import math
import time


class IKVerifier(Node):
    def __init__(self):
        super().__init__('ik_verifier')

        # Publishers/Subscribers
        self.goal_pub = self.create_publisher(IKinput, '/end_effector_goal', 10)
        self.joint_sub = self.create_subscription(Float64MultiArray, '/joint_angles', self.joint_callback, 10)
        self.state_sub = self.create_subscription(JointState, '/joint_states', self.state_callback, 10)
        self.traj_pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)

        # TF listener
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # End-effector targets (x, y, z, phi)
        self.targets = [
            (0.286, 0.0, 0.204, 0.0),         # Home
            (0.15, 0.15, 0.18, 0.3),          # Quadrant I
            (-0.15, 0.15, 0.16, -0.2),        # Quadrant II
            (-0.15, -0.15, 0.18, 0.4),        # Quadrant III
            (0.15, -0.15, 0.16, -0.3)         # Quadrant IV
        ]

        self.index = 0
        self.received_angles = None
        self.current_joints = [0.0, 0.0, 0.0, 0.0]

        self.joint_tolerance = 0.05  # rad tolerance for reaching
        self.settle_time = 2.0       # seconds to wait after reaching

        self.get_logger().info("IK Verifier node started.")
        self.publish_goal()

    def state_callback(self, msg: JointState):
        """Keep track of current robot joints."""
        if len(msg.position) >= 4:
            self.current_joints = msg.position[:4]

    def publish_goal(self):
        """Send next EE goal to IK node."""
        if self.index >= len(self.targets):
            self.get_logger().info("All targets tested.")
            return

        x, y, z, phi = self.targets[self.index]
        msg = IKinput()
        msg.x, msg.y, msg.z, msg.phi = x, y, z, phi
        self.goal_pub.publish(msg)
        self.get_logger().info(f"\n Target {self.index+1}: x={x:.3f}, y={y:.3f}, z={z:.3f}, phi={phi:.3f}")

    def joint_callback(self, msg: Float64MultiArray):
        """When IK publishes joint angles, move the robot."""
        if len(msg.data) < 4:
            return
        self.received_angles = msg.data[:4]

        self.get_logger().info(f"IK → {np.round(self.received_angles,3).tolist()}")

        # Send to trajectory controller
        traj = JointTrajectory()
        traj.joint_names = ["joint1", "joint2", "joint3", "joint4"]
        pt = JointTrajectoryPoint()
        pt.positions = self.received_angles
        pt.time_from_start.sec = 3
        traj.points.append(pt)

        self.traj_pub.publish(traj)
        self.get_logger().info("Trajectory sent to Gazebo controller")

        # Wait until robot reaches target
        self.wait_until_reached()

        # Verify pose
        self.verify_pose()

        # Proceed to next target
        self.index += 1
        time.sleep(2.0)
        self.publish_goal()

    
    def wait_until_reached(self):
        """Block until the robot reaches target joint angles or timeout."""
        if self.received_angles is None:
            return

        self.get_logger().info("Waiting for robot to reach target...")

        start_time = time.time()
        timeout = 10.0  # seconds
        self.joint_tolerance = 0.05  # radians (~3 deg)

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            diffs = np.abs(np.array(self.current_joints) - np.array(self.received_angles))

            avg_err = float(np.mean(diffs))
            if avg_err > self.joint_tolerance:
                self.get_logger().debug(f"Joint error avg={avg_err:.3f} rad")

            # Exit when reached within tolerance
            if np.all(diffs < self.joint_tolerance):
                self.get_logger().info("Target reached within tolerance.")
                time.sleep(self.settle_time)
                return

            # Timeout to prevent infinite waiting
            if time.time() - start_time > timeout:
                #self.get_logger().warn(f"Timeout while waiting. Avg joint error={avg_err:.3f} rad")
                return


    def verify_pose(self):
        """Check final EE pose error."""
        target = self.targets[self.index]
        try:
            time.sleep(1.0)
            trans = self.tf_buffer.lookup_transform("world", "end_effector_link", rclpy.time.Time())
            pos = trans.transform.translation
            rot = trans.transform.rotation
            q = [rot.x, rot.y, rot.z, rot.w]
            roll, pitch, yaw = tf_transformations.euler_from_quaternion(q)

            err = math.sqrt((pos.x - target[0])**2 + (pos.y - target[1])**2 + (pos.z - target[2])**2)

            self.get_logger().info(
                f"EE Actual → x={pos.x:.3f}, y={pos.y:.3f}, z={pos.z:.3f}, yaw={yaw:.3f}"
            )
            self.get_logger().info(f"Position Error = {err:.4f} m")

        except Exception as e:
            self.get_logger().warn(f"TF lookup failed: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = IKVerifier()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
