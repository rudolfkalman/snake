#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    pkg_description = get_package_share_directory('snake_description')
    xacro_file = os.path.join(pkg_description, 'urdf', 'snake_real_sim.xacro')
    world_file = os.path.join(pkg_description, 'worlds', 'world.sdf')
    rviz_config = os.path.join(pkg_description, 'config', 'snake.rviz')
    gui_config_path = os.path.join(pkg_description, 'config', 'gz_config.config')

    controller_lift = LaunchConfiguration('controller_lift')
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    spawn_z = LaunchConfiguration('spawn_z')
    spawn_yaw = LaunchConfiguration('spawn_yaw')
    stair_wheel_speed = LaunchConfiguration('stair_wheel_speed')
    stair_wheel_radius = LaunchConfiguration('stair_wheel_radius')

    robot_description_content = Command(['xacro ', xacro_file])

    set_gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[
            os.path.join(pkg_description, '..'),
            ':',
            os.path.join(
                get_package_share_directory('snake_description_real'), '..'
            ),
        ],
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ]),
        launch_arguments={'gz_args': f'-r {world_file} --gui-config {gui_config_path} '}.items(),
    )

    # --- ブリッジ設定の統合 ---
    # 1. 基本（JointState と Clock）
    bridge_args = [
        '/model/snake/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model',
        '/world/snake_world/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/model/snake/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        '/model/snake/lidar/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
        '/model/snake/front_camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
    ]
    
    # Real-robot model: four pitch and four yaw joints.
    body_joints = [f'pitch_joint_{i}' for i in range(1, 5)] + [
        f'yaw_joint_{i}' for i in range(1, 5)]
    for j in body_joints:
        bridge_args.append(f'/model/snake/joint/{j}/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double')

    # The exported physical model has one continuous wheel joint per module.
    wheel_joints = [f'wheel_joint_{i}' for i in range(1, 6)]
    for w in wheel_joints:
        bridge_args.append(f'/model/snake/joint/{w}/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double')

    return LaunchDescription([
        DeclareLaunchArgument(
            'controller_lift',
            default_value='true',
            description=(
                'Let snake_controller own lift commands and enable the stair '
                'gait. Set false to use the joint-state GUI instead.'
            ),
        ),
        # The physical CAD's local front is +X; rotate the spawn to face -X here.
        DeclareLaunchArgument('spawn_x', default_value='2.88'),
        DeclareLaunchArgument('spawn_y', default_value='0.27'),
        DeclareLaunchArgument('spawn_z', default_value='1.5'),
        DeclareLaunchArgument('spawn_yaw', default_value='3.141592653589793'),
        DeclareLaunchArgument(
            'stair_wheel_speed',
            default_value='3.0',
            description='Stair wheel speed [rad/s].',
        ),
        DeclareLaunchArgument('stair_wheel_radius', default_value='0.04'),
        set_gz_resource_path,
        gazebo,

        # --- 【理想系：Ideal】 ---
        # 修正：jsp_gui は snake_controller と競合するので削除しました
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='rsp_ideal',
            parameters=[{
                'robot_description': robot_description_content,
                'frame_prefix': 'ideal/',
                'use_sim_time': True
            }],
            remappings=[('/joint_states', '/joint_states_ideal')]
        ),

        # --- 【シミュ系：Sim】 ---
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='rsp_sim',
            parameters=[{
                'robot_description': robot_description_content,
                'frame_prefix': 'sim/',
                'use_sim_time': True
            }],
            remappings=[('/joint_states', '/joint_states_sim')]
        ),

        # --- 【統合ブリッジ：これ1つで全部やる】 ---
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=bridge_args,
            remappings=[
                ('/model/snake/joint_state', '/joint_states_sim'),
                ('/world/snake_world/clock', '/clock'),
                ('/model/snake/pose', '/tf'),
            ],
            parameters=[{'use_sim_time': True}]
        ),

        # --- 【共通：Spawn & Static TF】 ---
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-world', 'snake_world',
                '-topic', 'robot_description',
                '-name', 'snake',
                '-x', spawn_x,
                '-y', spawn_y,
                '-z', spawn_z,
                '-Y', spawn_yaw,
            ],
            output='screen',
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0', '0', '0', '0', '0', '0', 'world', 'ideal/base_link']
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0', '0', '0', '0', '0', '0', 'world', 'sim/base_link']
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0', '0', '0', '0', '0', '0', 'world', 'snake_world']
        ),
        

        # RViz2
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config] if os.path.exists(rviz_config) else [],
            parameters=[{'use_sim_time': True}]
        ),

        # Joyノード
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            parameters=[{'deadzone': 0.1, 'autorepeat_rate': 20.0}]
        ),

        # 通常はこのノードがwheel / steer / liftを一括所有する。
        Node(
            package='snake_teleop',
            executable='snake_controller',
            name='snake_controller',
            parameters=[{
                'use_sim_time': True,
                'control_lift': ParameterValue(controller_lift, value_type=bool),
                'require_motor_enable': True,
                'wheel_command_sign': -1.0,
                # Stair arrays run tail-to-head; the physical model is head-to-tail.
                'active_lift_count': 2,
                'lift_joint_names': [
                    'pitch_joint_4', 'pitch_joint_3',
                    'pitch_joint_2', 'pitch_joint_1'],
                'lift_joint_signs': [1.0, -1.0, 1.0, -1.0],
                'wheel_joint_names': wheel_joints,
                'steer_joint_names': [f'yaw_joint_{i}' for i in range(1, 5)],
                'steer_target_frames': [
                    'base_link', 'yaw_link_1', 'yaw_link_2', 'yaw_link_3', 'yaw_link_4'],
                'stair_module_pitch': 0.312,
                'stair_wheel_radius': ParameterValue(
                    stair_wheel_radius, value_type=float
                ),
                'stair_wheel_speed': ParameterValue(
                    stair_wheel_speed, value_type=float
                ),
            }]
        ),

        # Same Qt control panel used by the real-robot bringup. Lift and manual
        # steering commands are consumed by snake_controller in simulation.
        Node(
            package='snake_control_ui',
            executable='snake_control_ui',
            name='snake_control_ui',
        ),

        # controller_lift:=false のデバッグ時だけGUIへ所有権を切り替える。
        Node(
            package='sim_snake_teleop',
            executable='sim_snake_teleop',
            name='lift_gui_bridge',
            parameters=[{'use_sim_time': True}],
            condition=UnlessCondition(controller_lift),
        ),

        # GUIは理想系だけへJointStateをpublishする。
        # Gazebo実測の/joint_states_simとは分離し、二重publishを防ぐ。
        # TF の時刻を他のノードとそろえるため、シミュレーション時刻を使う。
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='jsp_gui',
            parameters=[{'use_sim_time': True}],
            remappings=[('/joint_states', '/joint_states_ideal')],
            condition=UnlessCondition(controller_lift),
        ),
    ])
