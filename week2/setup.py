from setuptools import find_packages, setup

package_name = 'week2'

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
    description='Package Week2 Task C',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
        'service = week2.calc_server:main',
        'client = week2.calc_client:main',
        ],
    },
)
