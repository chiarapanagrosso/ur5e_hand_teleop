"""UR5e in Gazebo, driven by MoveIt Servo.

Reuses Universal Robots' simulation and MoveIt launch files with three changes:
our robot model (non-singular start pose), the controller Servo writes to, and
Gazebo's clock for every node, Servo included.
"""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare


def include(package, launch_file, arguments):
    path = PathJoinSubstitution([FindPackageShare(package), 'launch', launch_file])
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments=arguments.items())


def generate_launch_description():
    robot = {
        'ur_type': 'ur5e',
        'description_package': 'workcell_description',
        'description_file': 'workcell.urdf.xacro',
    }
    return LaunchDescription([
        # UR's launch file starts Servo without use_sim_time; this sets it for every node.
        SetParameter(name='use_sim_time', value=True),
        include('ur_simulation_gz', 'ur_sim_control.launch.py', {
            **robot,
            # Servo publishes joint positions to this controller.
            'initial_joint_controller': 'forward_position_controller',
            'launch_rviz': 'false',
        }),
        include('ur_moveit_config', 'ur_moveit.launch.py', {
            **robot,
            'use_sim_time': 'true',
            'launch_servo': 'true',
            'launch_rviz': 'true',
            'moveit_config_file': PathJoinSubstitution([FindPackageShare('workcell_description'), 'srdf', 'workcell.srdf.xacro']),
        }),

        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['gripper_controller', '-c', '/controller_manager',
                       '-t', 'forward_command_controller/ForwardCommandController',
                       '-p', PathJoinSubstitution([
                           FindPackageShare('workcell_description'),
                           'config', 'gripper_controller.yaml'])],
        ),
    ])
