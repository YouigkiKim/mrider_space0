# Copyright 2026 MRider contributors
# SPDX-License-Identifier: Apache-2.0
from setuptools import setup

package_name = 'mitt_joy_direct'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/joy_direct.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Track E',
    maintainer_email='track-e@example.invalid',
    description='Gamepad stick position straight to /mitt/dbw/command (firmware closed-loop bench test)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'joy_direct = mitt_joy_direct.joy_direct_node:main',
        ],
    },
)
