from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'rover_slam'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml') + glob('config/*.xml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='orc',
    maintainer_email='orc@todo.todo',
    description='Backend-agnostic SLAM odometry TF bridge and health watchdog for D.A.V.E.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'slam_odom_bridge = rover_slam.slam_odom_bridge:main',
            'traversability_node = rover_slam.traversability_node:main',
            'safety_stop = rover_slam.safety_stop:main',
            'goto_coord = rover_slam.goto_coord:main',
            'gnss_map_align = rover_slam.gnss_map_align:main',
            'cmd_vel_mux = rover_slam.cmd_vel_mux:main',
        ],
    },
)
