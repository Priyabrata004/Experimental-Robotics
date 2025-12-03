#!/usr/bin/env python3
import os
from launch import LaunchDescription
from launch.actions import GroupAction
from launch_ros.actions import Node, PushRosNamespace

def generate_launch_description():
    ld = LaunchDescription()

    # spawn leader turtlesim in namespace /leader
    leader_group = GroupAction([
        PushRosNamespace('leader'),
        Node(package='turtlesim', executable='turtlesim_node', name='turtle1')
    ])

    # spawn follower1 turtlesim in /follower1
    f1_group = GroupAction([
        PushRosNamespace('follower1'),
        Node(package='turtlesim', executable='turtlesim_node', name='turtle1')
    ])

    # spawn follower2 turtlesim in /follower2
    f2_group = GroupAction([
        PushRosNamespace('follower2'),
        Node(package='turtlesim', executable='turtlesim_node', name='turtle1')
    ])

    # behavioral & utility nodes (global namespace)
    #teleop_node = Node(package='shadow_protocol', executable='teleop_leader', name='teleop_leader', output='screen')
    f1_ctrl = Node(package='shadow_protocol', executable='follower_controller', name='follower1_controller', output='screen',
                  parameters=[{'robot_name':'follower1','leader_topic':'/leader/turtle1/pose','cmd_topic':'/follower1/turtle1/cmd_vel','follow_gap_topic':'/teleop/gap_leader'}])
    f2_ctrl = Node(package='shadow_protocol', executable='follower_controller', name='follower2_controller', output='screen',
                  parameters=[{'robot_name':'follower2','leader_topic':'/follower1/turtle1/pose','cmd_topic':'/follower2/turtle1/cmd_vel','follow_gap_topic':'/teleop/gap_followers'}])
    mode_node = Node(package='shadow_protocol', executable='mode_manager', name='mode_manager', output='screen')
    markers_node = Node(package='shadow_protocol', executable='markers', name='markers', output='screen')

    ld.add_action(leader_group)
    ld.add_action(f1_group)
    ld.add_action(f2_group)
    #ld.add_action(teleop_node)
    ld.add_action(f1_ctrl)
    ld.add_action(f2_ctrl)
    ld.add_action(mode_node)
    ld.add_action(markers_node)

    return ld
