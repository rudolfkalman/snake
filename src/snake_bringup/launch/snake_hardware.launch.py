"""Real hardware control with the physical description displayed in RViz."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    description = get_package_share_directory('snake_description_real')
    bringup = get_package_share_directory('snake_bringup')
    model_file = os.path.join(description, 'snake_ros.urdf')
    rviz_file = os.path.join(bringup, 'rviz', 'snake_real.rviz')
    robot_description = ParameterValue(Command(['xacro ', model_file]), value_type=str)
    real_steers = ['yaw_joint_1', 'yaw_joint_2', 'yaw_joint_3', 'yaw_joint_4']
    real_lifts = ['pitch_joint_1', 'pitch_joint_2', 'pitch_joint_3', 'pitch_joint_4']
    return LaunchDescription([
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            remappings=[('/joint_states', '/joint_states_ideal')]),
        Node(
            package='rviz2', executable='rviz2', name='rviz2',
            arguments=['-d', rviz_file]),
        Node(
            package='joy', executable='joy_node', name='joy_node'),
        Node(
            package='snake_teleop', executable='snake_controller', name='snake_controller',
            parameters=[{
                'control_lift': False,
                'steer_joint_names': real_steers,
                'steer_target_frames': [
                    'base_link', 'yaw_link_1', 'yaw_link_2', 'yaw_link_3', 'yaw_link_4'],
            }]),
        Node(
            package='snake_hardware', executable='can2ethernet_node', name='can2ethernet_node',
            parameters=[{
                'steering_source': 'ik',
                'lift_joint_names': real_lifts,
                'steer_joint_names': real_steers,
                'enable': False,
            }]),
        Node(
            package='snake_control_ui', executable='snake_control_ui', name='snake_control_ui'),
    ])
