#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    pkg_description = get_package_share_directory('snake_description')
    xacro_file = os.path.join(pkg_description, 'urdf', 'snake.xacro')
    world_file = os.path.join(pkg_description, 'worlds', 'world.sdf')
    rviz_config = os.path.join(pkg_description, 'config', 'snake.rviz')

    controller_lift = LaunchConfiguration('controller_lift')
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    spawn_z = LaunchConfiguration('spawn_z')
    spawn_yaw = LaunchConfiguration('spawn_yaw')
    stair_wheel_speed = LaunchConfiguration('stair_wheel_speed')
    stair_descent_wheel_speed = LaunchConfiguration('stair_descent_wheel_speed')
    stair_max_lift_rate = LaunchConfiguration('stair_max_lift_rate')
    stair_log_dir = LaunchConfiguration('stair_log_dir')

    robot_description_content = ParameterValue(
        Command(['xacro ', xacro_file]), value_type=str
    )

    set_gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[os.path.join(pkg_description, '..')] 
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ]),
        launch_arguments={'gz_args': f'-r -s {world_file}'}.items(),
    )

    # --- ブリッジ設定の統合 ---
    # 1. 基本（JointState と Clock）
    bridge_args = [
        '/model/snake/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model',
        '/world/snake_world/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/model/snake/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        '/model/snake/head_camera@sensor_msgs/msg/Image[gz.msgs.Image',
        '/model/snake/tail_camera@sensor_msgs/msg/Image[gz.msgs.Image',
        '/model/snake/lidar/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
    ]
    
    # 2. 体の関節 (8個)
    body_joints = ['lift_base', 'steer_base', 'lift1', 'steer1', 'lift2', 'steer2', 'lift3', 'steer3']
    for j in body_joints:
        bridge_args.append(f'/model/snake/joint/{j}/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double')

    # 3. タイヤの関節 (10個)
    wheel_joints = ['wheel_left_base', 'wheel_right_base', 'wheel_left1', 'wheel_right1', 'wheel_left2', 'wheel_right2', 'wheel_left3', 'wheel_right3', 'wheel_left_end', 'wheel_right_end']
    for w in wheel_joints: 
        bridge_args.append(f'/model/snake/joint/{w}/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double')
        
        # --- ★ここを追加：速度制御用 (cmd_vel) ---
        bridge_args.append(f'/model/snake/joint/{w}/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double')

    return LaunchDescription([
        DeclareLaunchArgument('show_rviz', default_value='false'),
        DeclareLaunchArgument(
            'controller_lift',
            default_value='true',
            description=(
                'Let snake_controller own lift commands and enable the stair '
                'gait. Set false to use the joint-state GUI instead.'
            ),
        ),
        DeclareLaunchArgument('spawn_x', default_value='-2.90'),
        DeclareLaunchArgument('spawn_y', default_value='0.223'),
        DeclareLaunchArgument('spawn_z', default_value='0.02'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        DeclareLaunchArgument(
            'stair_wheel_speed',
            default_value='3.0',
            description='Central-stair ascent wheel speed [rad/s].',
        ),
        DeclareLaunchArgument(
            'stair_descent_wheel_speed',
            default_value='2.2',
            description='Central-stair descent wheel speed [rad/s].',
        ),
        DeclareLaunchArgument(
            'stair_max_lift_rate',
            default_value='2.20',
            description='Central-stair maximum lift slew rate [rad/s].',
        ),
        DeclareLaunchArgument(
            'stair_log_dir',
            default_value='/home/ubuntu/project/log',
            description='Directory for stair motion CSV logs.',
        ),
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
        
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0.2586', '0', '0.0789', '0', '1.5707963', '0', 'snake/arm_pitch3_1', 'snake/arm_pitch3_1/livox_mid360']
        ),

        # RViz2
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config] if os.path.exists(rviz_config) else [],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('show_rviz')),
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
                'stair_wheel_speed': ParameterValue(
                    stair_wheel_speed, value_type=float
                ),
                'stair_descent_wheel_speed': ParameterValue(
                    stair_descent_wheel_speed, value_type=float
                ),
                'stair_max_lift_rate': ParameterValue(
                    stair_max_lift_rate, value_type=float
                ),
                'stair_log_dir': ParameterValue(
                    stair_log_dir, value_type=str
                ),
            }]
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
