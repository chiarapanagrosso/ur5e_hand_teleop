from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('hand_tracker')
    rviz = LaunchConfiguration('rviz')

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),

        Node(
            package='hand_tracker',
            executable='hand_tracker_node',
            name='hand_tracker',
            parameters=[PathJoinSubstitution([share, 'config', 'hand_tracker.yaml'])],
            output='screen',
            emulate_tty=True,
        ),

        # hand_camera_link (x forward, y left, z up) -> hand_camera (optical: z forward,
        # x right, y down), so RViz shows the scene upright.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='hand_camera_optical_tf',
            arguments=['--frame-id', 'hand_camera_link', '--child-frame-id', 'hand_camera',
                       '--roll', '-1.5707963', '--pitch', '0', '--yaw', '-1.5707963'],
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', PathJoinSubstitution([share, 'rviz', 'hand_tracker.rviz'])],
            condition=IfCondition(rviz),
        ),
    ])
