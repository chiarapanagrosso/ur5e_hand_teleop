"""Hand teleoperation: webcam hand tracker + teleop_mapper.

Start servo_sim.launch.py first. Engage with the space bar in a separate
terminal: ros2 run hand_teleop teleop_keyboard
"""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    tracker = PathJoinSubstitution(
        [FindPackageShare('hand_tracker'), 'launch', 'hand_tracker.launch.py'])
    mapper_params = PathJoinSubstitution(
        [FindPackageShare('hand_teleop'), 'config', 'teleop_mapper.yaml'])

    return LaunchDescription([
        # The hand tracker stays on the laptop clock; MoveIt's RViz is already open.
        IncludeLaunchDescription(PythonLaunchDescriptionSource(tracker),
                                 launch_arguments={'rviz': 'false'}.items()),
        Node(
            package='hand_teleop',
            executable='teleop_mapper',
            name='teleop_mapper',
            parameters=[mapper_params],
            output='screen',
            emulate_tty=True,
        ),
    ])
