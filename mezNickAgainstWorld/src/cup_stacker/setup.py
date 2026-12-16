import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'cup_stacker'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='ubuntu@example.com',
    description='Odometry-driven (no Nav2) three-cup pyramid stacker for the JetRover Ackermann robot',
    license='MIT',
    entry_points={
        'console_scripts': [
            'stack = cup_stacker.stack_node:main',
            'base_test = cup_stacker.base_test:main',
            'arm_tool = cup_stacker.arm_tool:main',
            'preflight = cup_stacker.preflight:main',
            'arm_bridge = cup_stacker.arm_bridge:main',
            'cup_vision = cup_stacker.cup_vision:main',
        ],
    },
)
