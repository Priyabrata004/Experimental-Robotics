from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='visual_servoing',
            executable='ibvs_node',
            name='ibvs_node',
            output='screen',
            parameters=[
                {'focal': 825.0},
                {'Z_desired': 1.0},
                {'lambda_gain': 1.0},
                {'use_diff_drive': True},
                {'output_video': '/home/priyabrata/ibvs_output.avi'}
            ]
        ),
    ])
