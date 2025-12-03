from setuptools import setup

package_name = 'shadow_protocol'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/start_sim.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='You',
    maintainer_email='you@example.com',
    description='Shadow Protocol (turtlesim) multi-robot simulation',
    license='MIT',
    entry_points={
        'console_scripts': [
            'teleop_leader = shadow_protocol.nodes.teleop_leader:main',
            'follower_controller = shadow_protocol.nodes.follower_controller:main',
            'mode_manager = shadow_protocol.nodes.mode_manager:main',
            'markers = shadow_protocol.nodes.markers:main',
        ],
    },
)
