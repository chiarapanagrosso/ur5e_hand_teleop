from glob import glob

from setuptools import setup

package_name = 'hand_teleop'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Chiara Panagrosso',
    maintainer_email='chiara.panagrosso@gmail.com',
    description='Hand-to-robot position teleoperation through MoveIt Servo.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'teleop_mapper = hand_teleop.teleop_mapper:main',
            'teleop_keyboard = hand_teleop.teleop_keyboard:main',
            'gesture_clutch = hand_teleop.gesture_clutch:main',
            'pinch_gripper = hand_teleop.pinch_gripper:main',
        ],
    },
)
