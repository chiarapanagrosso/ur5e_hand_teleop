from glob import glob

from setuptools import setup

package_name = 'workcell_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Chiara Panagrosso',
    maintainer_email='chiara.panagrosso@gmail.com',
    description='Launch files for the UR5e work cell and a scripted MoveIt Servo test.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'servo_twist_test = workcell_bringup.servo_twist_test:main',
        ],
    },
)
