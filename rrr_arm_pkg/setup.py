from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'rrr_arm_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Install launch files
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        # Install URDF/other resources if needed
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='priyabrata',
    maintainer_email='priyabrata@todo.todo',
    description='RRR robot',
    license='Apache 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'forward_kinematics_node = rrr_arm_pkg.forward_kinematics_node:main',
            'workspace_publisher = rrr_arm_pkg.workspace_publisher:main',
        ],
    },
)
