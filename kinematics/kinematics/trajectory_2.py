#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from time import time
import math
import numpy as np
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
# Replace with your custom IKinput import path
from custom_interfaces.msg import IKinput
from rclpy.callback_groups import ReentrantCallbackGroup
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint




class TrajectoryNode(Node):
    def __init__(self):
        super().__init__('trajectory_node')
        self.callback_group = ReentrantCallbackGroup()

        # Params
        self.declare_parameter('hz', 30)
        self.declare_parameter('total_time', 5.0)
        self.declare_parameter('publish_to_hardware', False)
        self.declare_parameter('start', [0.286, 0.0, 0.205, 0.0])  # x,y,z,phi
        self.declare_parameter('goal',  [0.150, 0.0, 0.100, 0.0])  # x,y,z,phi

        self.hz = self.get_parameter('hz').value
        self.T = float(self.get_parameter('total_time').value)
        self.publish_to_hardware = self.get_parameter('publish_to_hardware').value
        self.start = self.get_parameter('start').value
        self.goal = self.get_parameter('goal').value

        self.ik_pub = self.create_publisher(IKinput, '/end_effector_goal', 10)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.joint_angles_sub = self.create_subscription(Float64MultiArray, '/joint_angles', self.joints_cb, 10, callback_group=self.callback_group)
        # Marker publishers for RViz visualization
        #self.path_marker_pub = self.create_publisher(Marker, 'trajectory_path_marker', 10)
        #self.current_marker_pub = self.create_publisher(Marker, 'current_position_marker', 10)

        self._last_joint_angles = None
        self._waiting = False

        self.get_logger().info(f"Trajectory node: {self.start} -> {self.goal}, T={self.T}s, hz={self.hz}")
        # small pause before running
        self.create_timer(1.0, self.run_once, callback_group=self.callback_group)

    def joints_cb(self, msg: Float64MultiArray):
        # Expecting 4 entries
        if len(msg.data) >= 4:
            self._last_joint_angles = list(msg.data[:4])
            self.get_logger().info(f"Got joint_angles: {[round(j,3) for j in self._last_joint_angles]}")
            if self._waiting:
                self._waiting = False

    def cycloidal(self, x0, xf, t):
        # returns position at time t (0<=t<=T)
        return x0 + (xf - x0) * (t/self.T - (1.0/(2*math.pi))*math.sin(2*math.pi*t/self.T))
    



    def run_once(self):
        # run only once
        if hasattr(self, 'started') and self.started:
            return
        self.started = True
        rate = self.create_rate(self.hz)
        start_time = time()
        steps = int(self.T * self.hz) + 1
        joint_names = ['joint1','joint2','joint3','joint4','gripper_left_joint']  # set to your robot's names if needed
        path_points=[]

        for step in range(steps):
            t = min((time() - start_time), self.T)
            # compute cartesian pose
            x = self.cycloidal(self.start[0], self.goal[0], t)
            y = self.cycloidal(self.start[1], self.goal[1], t)
            z = self.cycloidal(self.start[2], self.goal[2], t)
            phi = self.cycloidal(self.start[3], self.goal[3], t)
            path_points.append((x, y, z))

            # publish IK request
            ik_msg = IKinput()
            ik_msg.x = float(x)
            ik_msg.y = float(y)
            ik_msg.z = float(z)
            ik_msg.phi = float(phi)
            #self.ik_pub.publish(ik_msg)
            # Clear old results and prepare before sending
            self._last_joint_angles = None
            self._waiting = True

            # Give executor a short chance to handle pending callbacks
            rclpy.spin_once(self, timeout_sec=0.1)

            #self.publish_current_position_marker(x, y, z)

            # Now publish goal *after* clearing state
            self.ik_pub.publish(ik_msg)

            


            # wait for IK solution (with timeout)
            #self._last_joint_angles = None
            #self._waiting = True
            timeout = 1.0  # seconds
            wait_start = time()
            while self._waiting and (time() - wait_start) < timeout:
                rclpy.spin_once(self, timeout_sec=0.01)


            if self._last_joint_angles is None:
                if hasattr(self, '_prev_joint_angles') and self._prev_joint_angles:
                    js_angles = self._prev_joint_angles
                else:
                    self.get_logger().warn(f"No IK reply for t={t:.3f}. Skipping publishing joint_state for this step.")
                    continue
            else:
                js_angles = self._last_joint_angles
                self._prev_joint_angles = js_angles


            # Publishing joint angles for rviz
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = ['joint1','joint2','joint3','joint4','gripper_left_joint']
            js.position = js_angles + [-0.005]
            self.joint_pub.publish(js)


            # Publishing joint angles for gazebo 

            traj_msg = JointTrajectory()
            traj_msg.header.stamp = self.get_clock().now().to_msg()
            traj_msg.joint_names = ['joint1','joint2','joint3','joint4']

            point = JointTrajectoryPoint()
            point.positions = js_angles
            point.time_from_start = rclpy.duration.Duration(seconds=t).to_msg()

            traj_msg.points.append(point)

            self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10).publish(traj_msg)



            # maintain rate
            rclpy.spin_once(self, timeout_sec=1.0/self.hz)
            # break if finished time
            if t >= self.T - 1e-6:
                break

        #self.publish_full_path_marker(path_points)

        self.get_logger().info("Trajectory finished.")
        # optionally keep node alive
        # rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
