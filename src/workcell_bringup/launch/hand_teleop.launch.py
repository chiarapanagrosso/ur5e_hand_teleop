"""Hand teleoperation: hand tracker, teleop_mapper, gesture_clutch and pinch_gripper.

Start servo_sim.launch.py first and wait until the robot is in Gazebo.
Left hand:  fist engages, open palm releases.
Right hand: moves the robot; pinching closes the gripper.
"""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def hand_teleop_node(name):
    """A hand_teleop node with its parameters from config/<name>.yaml."""
    return Node(
        package='hand_teleop',
        executable=name,
        name=name,
        parameters=[PathJoinSubstitution(
            [FindPackageShare('hand_teleop'), 'config', name + '.yaml'])],
        output='screen',
        emulate_tty=True,
    )


def generate_launch_description():
    tracker = PathJoinSubstitution(
        [FindPackageShare('hand_tracker'), 'launch', 'hand_tracker.launch.py'])

    return LaunchDescription([
        # The hand tracker stays on the laptop clock; MoveIt's RViz is already open.
        IncludeLaunchDescription(PythonLaunchDescriptionSource(tracker),
                                 launch_arguments={'rviz': 'false'}.items()),
        hand_teleop_node('teleop_mapper'),
        hand_teleop_node('gesture_clutch'),
        hand_teleop_node('pinch_gripper'),
    ])
