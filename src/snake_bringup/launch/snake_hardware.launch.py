"""Real hardware control with the physical description displayed in RViz."""

import os
import ipaddress
import json
import socket
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_livox(context):
    if LaunchConfiguration('livox_enable').perform(context).lower() not in ('true', '1'):
        return []
    lidar_ip = str(ipaddress.IPv4Address(LaunchConfiguration('livox_ip').perform(context)))
    host_ip = LaunchConfiguration('livox_host_ip').perform(context)
    if host_ip == 'auto':
        try:
            # Select the local interface from the route; no UDP packet is sent.
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
                probe.connect((lidar_ip, 56100))
                host_ip = probe.getsockname()[0]
        except OSError as exc:
            return [LogInfo(msg=f'Livox not started: cannot select host IP: {exc}')]
    host_ip = str(ipaddress.IPv4Address(host_ip))
    template = os.path.join(get_package_share_directory('snake_bringup'),
                            'config', 'MID360s_config.json')
    with open(template, encoding='utf-8') as stream:
        config = json.load(stream)
    config['Mid360s']['host_net_info'][0]['host_ip'] = host_ip
    config['lidar_configs'][0]['ip'] = lidar_ip
    # Extrinsics in the SDK config remain zero: TF owns the mount rotation.
    directory = tempfile.TemporaryDirectory(prefix='snake_livox_')
    config_path = os.path.join(directory.name, 'MID360s_config.json')
    with open(config_path, 'w', encoding='utf-8') as stream:
        json.dump(config, stream)

    def cleanup(_context):
        directory.cleanup()
        return []

    return [
        LogInfo(msg=f'Livox MID-360S {lidar_ip} -> host {host_ip}; frame=livox_frame'),
        Node(package='livox_ros_driver2', executable='livox_ros_driver2_node',
             name='livox_lidar_publisher', output='screen', parameters=[{
                 'xfer_format': 0,  # PointCloud2 for RViz
                 'multi_topic': 0,
                 'data_src': 0,
                 'publish_freq': 10.0,
                 'output_data_type': 0,
                 'frame_id': 'livox_frame',
                 'user_config_path': config_path,
                 'motor_control_ip': lidar_ip,
             }]),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
    ]


def generate_launch_description():
    description = get_package_share_directory('snake_description_real')
    bringup = get_package_share_directory('snake_bringup')
    model_file = os.path.join(description, 'snake_ros.urdf')
    rviz_file = os.path.join(bringup, 'rviz', 'snake_real.rviz')
    mount_defaults = {
        'livox_x': '0.0', 'livox_y': '0.0', 'livox_z': '0.0',
        'livox_roll': '1.5707963267948966', 'livox_pitch': '0.0',
        'livox_yaw': '1.5707963267948966',
    }
    model_command = ['xacro ', model_file]
    for name in mount_defaults:
        model_command.extend([' ', name, ':=', LaunchConfiguration(name)])
    robot_description = ParameterValue(Command(model_command), value_type=str)
    real_steers = ['yaw_joint_1', 'yaw_joint_2', 'yaw_joint_3', 'yaw_joint_4']
    real_lifts = ['pitch_joint_1', 'pitch_joint_2', 'pitch_joint_3', 'pitch_joint_4']
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value)
          for name, value in mount_defaults.items()],
        DeclareLaunchArgument('livox_enable', default_value='true'),
        DeclareLaunchArgument('livox_ip', default_value='192.168.1.106'),
        DeclareLaunchArgument('livox_host_ip', default_value='auto'),
        LogInfo(msg='Livox XYZ defaults to base_link origin (unmeasured mount offset).'),
        OpaqueFunction(function=launch_livox),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            remappings=[('/joint_states', '/joint_states_hardware')]),
        # Commanded / ideal configuration, shown as a translucent reference
        # beside the IMU/gravity-estimated hardware posture.
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='ideal_robot_state_publisher',
            parameters=[{
                'robot_description': robot_description,
                'frame_prefix': 'ideal/',
            }],
            remappings=[('/joint_states', '/joint_states_ideal')]),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='ideal_base_link_origin',
            arguments=['0', '0', '0', '0', '0', '0', 'world', 'ideal/base_link']),
        Node(
            package='rviz2', executable='rviz2', name='rviz2',
            arguments=['-d', rviz_file]),
        Node(
            package='joy', executable='joy_node', name='joy_node'),
        Node(
            package='snake_teleop', executable='snake_controller', name='snake_controller',
            parameters=[{
                'control_lift': False,
                # Hardware IK steering range: 45 deg at the reference module
                # pitch (the controller converts this to chain curvature).
                'max_steer_angle': 0.7853981634,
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
                'publish_base_tf': False,
            }]),
        Node(
            package='snake_hardware', executable='camera_stream_node',
            name='snake_camera_stream',
            parameters=[{
                'stream_url': 'http://192.168.1.168/action/live.flv',
                'username': 'admin',
                'password': '123456',
                'image_topic': '/snake/camera/image',
                'frame_id': 'camera_link',
            }]),
        Node(
            package='snake_control_ui', executable='snake_control_ui', name='snake_control_ui'),
    ])
