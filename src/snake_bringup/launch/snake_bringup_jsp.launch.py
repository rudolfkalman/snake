#!/usr/bin/env python3
"""JSP（joint_state_publisher_gui）を復活させたシミュレーション起動ファイル。

snake_bringup.launch.py の JSP 版です。GUI のスライダーで決めた lift / steer の
角度を、Gazebo の位置制御へそのまま送ります。

    ros2 launch snake_bringup snake_bringup_jsp.launch.py

- snake_controller と joy_node は起動しない。snake_controller も steer / lift に
  指令を出すため、同時に動かすと指令が競合する。
- jsp_gui の値は /joint_states_ideal に出る。rsp_ideal が ideal/ の TF に変換し、
  jsp_gui_bridge（sim_snake_teleop）が lift* / steer* を
  /model/snake/joint/<joint>/cmd_pos へ転送する。
- 車輪には指令を送らない（Gazebo 側の速度指令は 0 rad/s のまま）。GUI の車輪
  スライダーは ideal/ 系の TF にだけ反映され、Gazebo の機体は動かない。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# GUI から Gazebo へ転送する関節名の接頭辞
JSP_JOINT_PREFIXES = ['lift', 'steer']

BODY_JOINTS = [
    'lift_base', 'steer_base', 'lift1', 'steer1', 'lift2', 'steer2',
    'lift3', 'steer3',
]
WHEEL_JOINTS = [
    'wheel_left_base', 'wheel_right_base', 'wheel_left1', 'wheel_right1',
    'wheel_left2', 'wheel_right2', 'wheel_left3', 'wheel_right3',
    'wheel_left_end', 'wheel_right_end',
]


def generate_launch_description():
    pkg_description = get_package_share_directory('snake_description')
    xacro_file = os.path.join(pkg_description, 'urdf', 'snake.xacro')
    world_file = os.path.join(pkg_description, 'worlds', 'world.sdf')
    rviz_config = os.path.join(pkg_description, 'config', 'snake.rviz')

    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    spawn_z = LaunchConfiguration('spawn_z')
    spawn_yaw = LaunchConfiguration('spawn_yaw')

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]), value_type=str
    )

    set_gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[os.path.join(pkg_description, '..')],
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py',
            )
        ]),
        launch_arguments={
            'gz_args': f'-r -s {world_file}'
        }.items(),
    )

    # --- ブリッジ（snake_bringup.launch.py と同じ構成） ---
    bridge_args = [
        '/model/snake/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model',
        '/world/snake_world/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/model/snake/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        '/model/snake/head_camera@sensor_msgs/msg/Image[gz.msgs.Image',
        '/model/snake/tail_camera@sensor_msgs/msg/Image[gz.msgs.Image',
        '/model/snake/lidar/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
    ]
    for joint in BODY_JOINTS:
        bridge_args.append(
            f'/model/snake/joint/{joint}/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double'
        )
    for wheel in WHEEL_JOINTS:
        bridge_args.append(
            f'/model/snake/joint/{wheel}/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double'
        )
        bridge_args.append(
            f'/model/snake/joint/{wheel}/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double'
        )

    return LaunchDescription([
        DeclareLaunchArgument('show_rviz', default_value='false'),
        DeclareLaunchArgument('spawn_x', default_value='-2.90'),
        DeclareLaunchArgument('spawn_y', default_value='0.223'),
        DeclareLaunchArgument('spawn_z', default_value='0.02'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        set_gz_resource_path,
        gazebo,

        # --- 【理想系：Ideal】 JSP の関節角 ---
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='rsp_ideal',
            parameters=[{
                'robot_description': robot_description,
                'frame_prefix': 'ideal/',
                'use_sim_time': True,
            }],
            remappings=[('/joint_states', '/joint_states_ideal')],
        ),

        # --- 【シミュ系：Sim】 Gazebo の関節角 ---
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='rsp_sim',
            parameters=[{
                'robot_description': robot_description,
                'frame_prefix': 'sim/',
                'use_sim_time': True,
            }],
            remappings=[('/joint_states', '/joint_states_sim')],
        ),

        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=bridge_args,
            remappings=[
                ('/model/snake/joint_state', '/joint_states_sim'),
                ('/world/snake_world/clock', '/clock'),
                ('/model/snake/pose', '/tf'),
            ],
            parameters=[{'use_sim_time': True}],
        ),

        # --- Spawn & Static TF ---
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
            arguments=['0', '0', '0', '0', '0', '0', 'world', 'ideal/base_link'],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0', '0', '0', '0', '0', '0', 'world', 'sim/base_link'],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0', '0', '0', '0', '0', '0', 'world', 'snake_world'],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=[
                '0.2586', '0', '0.0789', '0', '1.5707963', '0',
                'snake/arm_pitch3_1', 'snake/arm_pitch3_1/livox_mid360',
            ],
        ),

        # RViz2
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config] if os.path.exists(rviz_config) else [],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('show_rviz')),
        ),

        # --- JSP 復活：GUI のスライダーで関節角を決める ---
        # 出力は理想系（/joint_states_ideal）だけへ送り、Gazebo 実測の
        # /joint_states_sim とは分ける。TF の時刻を他のノードとそろえるため
        # シミュレーション時刻を使う。
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='jsp_gui',
            parameters=[{'use_sim_time': True}],
            remappings=[('/joint_states', '/joint_states_ideal')],
        ),

        # GUI の lift / steer を Gazebo の位置指令へ転送する
        Node(
            package='sim_snake_teleop',
            executable='sim_snake_teleop',
            name='jsp_gui_bridge',
            parameters=[{
                'use_sim_time': True,
                'joint_prefixes': JSP_JOINT_PREFIXES,
            }],
        ),
    ])
