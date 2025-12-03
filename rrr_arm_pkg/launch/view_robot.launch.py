from launch import LaunchDescription
from launch_ros.actions import Node
import os

def generate_launch_description():
    # Path to the URDF (expanded from xacro)
    pkg = 'rrr_arm_pkg'

    urdf_file = os.path.join(
        os.path.dirname(__file__), '..', 'urdf', 'robot.urdf'
    )
    urdf_file = os.path.abspath(urdf_file)

    # Path to RViz config
    rviz_config_file = os.path.join(
        os.path.dirname(__file__), '..', 'rviz', 'arm_final.rviz'
    )
    rviz_config_file = os.path.abspath(rviz_config_file)

    return LaunchDescription([
        # Robot State Publisher (publishes TF + robot model)
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            arguments=[urdf_file]
        ),

        # Joint State Publisher GUI (sliders for joints)
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen'
        ),

        Node(
            package=pkg,
            executable='forward_kinematics_node',
            name='forward_kinematics_node',
            output='screen',
            parameters=[{
                'L1': 0.26666, 'L2': 0.26666, 'L3': 0.26666
            }]
        ),

        Node(
            package=pkg,
            executable='workspace_publisher',
            name='workspace_publisher',
            output='screen',
            parameters=[{
                'L1': 0.26666, 'L2': 0.26666, 'L3': 0.26666,
                'n_points': 4000
        }]
    ),

        # RViz2
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config_file]
        ),
    ])
