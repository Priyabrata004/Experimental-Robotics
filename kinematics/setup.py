from setuptools import find_packages, setup

package_name = 'kinematics'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='priyabrata',
    maintainer_email='priyabrata@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fk = kinematics.forward_kinematics:main',
            'fk_verifier = kinematics.fk_validation:main',
            'ik = kinematics.inverse_kinematics:main',
            'angle_convert = kinematics.quaternion_to_euler:main',
            'ik_2 = kinematics.inverse_kinematics_final:main',
            'ik_3 = kinematics.inverse_kinematics_3:main',
            'ik_verifier = kinematics.ik_verifier:main',
            'ik_4 = kinematics.inverse_kinematics_4:main',
            'traj = kinematics.trajectory:main',
            'traj_2 = kinematics.trajectory_2:main',
        ],
    },
)
