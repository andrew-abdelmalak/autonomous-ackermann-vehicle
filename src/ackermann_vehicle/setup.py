# Copyright 2026 Andrew Abdelmalak and contributors
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

from glob import glob

from setuptools import find_packages, setup

package_name = 'ackermann_vehicle'

setup(
    name=package_name,
    version='1.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/Worlds', glob('Worlds/*.world')),
        (
            'share/' + package_name + '/models/prius_vehicle',
            [
                'models/prius_vehicle/model.config',
                'models/prius_vehicle/model.sdf',
            ],
        ),
        (
            'share/' + package_name + '/models/ackermann_vehicle',
            [
                'models/ackermann_vehicle/model.config',
                'models/ackermann_vehicle/model.sdf',
            ],
        ),
        (
            'share/' + package_name + '/models/prius_vehicle/meshes',
            glob('models/prius_vehicle/meshes/*'),
        ),
        (
            'share/' + package_name + '/models/prius_vehicle/materials/textures',
            glob('models/prius_vehicle/materials/textures/*'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Andrew Abdelmalak',
    maintainer_email='127993352+andrew-abdelmalak@users.noreply.github.com',
    description=(
        'Planning, control, and Kalman filter localization nodes for a '
        'scaled Ackermann vehicle in ROS 2 Jazzy and Gazebo Harmonic.'
    ),
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'validation_node = ackermann_vehicle.validation_printing_node:main',
            'pub_sub_node = ackermann_vehicle.vehicle_pub_sub_node:main',
            'open_loop_response = ackermann_vehicle.open_loop_response:main',
            'keyboard_teleop = ackermann_vehicle.keyboard_teleop:main',
            'speed_controller = ackermann_vehicle.speed_controller:main',
            'lateral_controller = ackermann_vehicle.lateral_controller:main',
            'joy_teleop = ackermann_vehicle.joy_teleop:main',
            'path_planner = ackermann_vehicle.path_planner:main',
            'cmd_record = ackermann_vehicle.cmd_record:main',
            'cmd_replay = ackermann_vehicle.cmd_replay:main',
            'collision_monitor = ackermann_vehicle.collision_monitor:main',
            'kalman_localization = ackermann_vehicle.kalman_localization:main',
        ],
    },
)
