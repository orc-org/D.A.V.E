from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'arm_controller'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='patrick',
    maintainer_email='patrick@todo.todo',
    description='Kinematics and coordination for robot arm appendages.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'arm_coordinator = arm_controller.arm_coordinator_node:main',
            'arm_hw_bridge = arm_controller.arm_hw_bridge_node:main',
            'mobile_manipulator = arm_controller.mobile_manipulator_node:main',
            'motion_coordinator = arm_controller.motion_coordinator_node:main',
            'arm_stepper_driver = arm_controller.arm_stepper_driver_node:main',
            'arm_stepper_arduino_driver = arm_controller.arm_stepper_arduino_driver_node:main',
            'dashboard_helper = arm_controller.dashboard_helper_node:main',
        ],
    },
)
