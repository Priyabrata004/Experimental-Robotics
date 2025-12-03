# RRR Arm — Minor Exam solution M24IRM004

## Overview
This package implements a 3-link revolute robot (RRR), a forward kinematics node and a workspace visualizer as required in the exam. I have designed the robot with equal link lengths (0.26666 m each). The 1st joint axis is along Z, and next 2 joint axis are along Y axis of the global frame respetively to maximize its reachable workspace. I have taken the joint limits as -> Joint1 = [-pi, pi], Joint2 = [-pi/2, pi/2] and Joint3 = [-5pi/6, 5pi/6].

## Files
- urdf/robot.urdf.xacro : Xacro URDF of the 3-link arm. 
- rrr_arm_pkg/forward_kinematics_node.py : FK node (subscribes to /joint_angles and /joint_states and publishes the result in the topic /ee_point)
- rrr_arm_pkg/workspace_publisher.py : samples joint space and publishes /workspace_marker
- launch/robot_launch.py : launches FK node, workspace node and RViz

## How to build
1. Put this package in your ROS2 workspace `src/`.
2. `colcon build --symlink-install`
3. `source install/setup.bash`

## How to run
`ros2 launch rrr_arm_pkg view_robot.launch.py`

## Test (a simple example)
`ros2 topic pub /joint_angles std_msgs/Float64MultiArray "{data: [0.0, 0.0, 0.0]}"`
`ros2 topic echo /ee_point`

## Results
![RRR Arm Loaded in Rviz](images/robot.png)
![Workspace Visualization in Rviz](videos/visualize.webm)
![Workspace Visualization in Rviz](videos/visualize.gif)


