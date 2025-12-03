from setuptools import find_packages, setup

package_name = 'week1'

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
    maintainer_email='priyabratasaha8359@gmail.com',
    description='Week 1 tasks',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'move_turtle_logic1 = week1.move_turtle_logic1:main',
            'move_turtle_logic2 = week1.move_turtle_logic2:main',
            'move_turtle_logic3 = week1.move_turtle_logic3:main',
        ],
    },
)
