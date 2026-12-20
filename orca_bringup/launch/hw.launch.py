#!/usr/bin/env python3

"""
Launch orca5 on a topside computer and connect to a BlueROV2.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    orca_bringup_dir = get_package_share_directory('orca_bringup')

    calib_file_arg = LaunchConfiguration('camera_calibration_file').perform(context)
    calib_filename = os.path.basename(calib_file_arg)
    if not calib_filename.endswith('.yaml'):
        calib_filename += '.yaml'

    config_file_path = os.path.join(orca_bringup_dir, 'config', calib_filename)
    param_file_path = os.path.join(orca_bringup_dir, 'param', calib_filename)
    camera_info_url = 'file://' + config_file_path

    # Modify this for your ROV
    # Note: in orca5_1, BlueOS is configured to send 10 fps
    mav_device = 'udpin:0.0.0.0:14551'
    camera_name = 'dwe_camera'
    gscam_config = 'udpsrc port=5601 ! application/x-rtp,media=video,clock-rate=90000,encoding-name=H264 ! rtpjitterbuffer latency=10 ! rtph264depay ! h264parse ! avdec_h264 max-threads=1 ! videoconvert'

    urdf_file_path = os.path.join(orca_bringup_dir, 'urdf', 'orca5_1.urdf')
    with open(urdf_file_path, 'r') as infp:
        robot_description = infp.read()

    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[
                {
                    'robot_description': robot_description,
                    'use_sim_time': False,
                }
            ],
        ),
        Node(
            package='gscam2',
            executable='gscam_main',
            output='screen',
            parameters=[
                {
                    'camera_name': camera_name,
                    'camera_info_url': camera_info_url,
                    'frame_id': 'camera_sensor',
                    'gscam_config': gscam_config,
                    'use_sim_time': False,
                }
            ],
            condition=IfCondition(LaunchConfiguration('gscam2')),
        ),
        # If we are replaying a bag, publish the camera_info message here
        Node(
            package='orca_bridge',
            executable='camera_info_publisher.py',
            output='screen',
            parameters=[
                {
                    'camera_info_url': camera_info_url,
                    'frame_id': 'camera_sensor',
                }
            ],
            condition=UnlessCondition(LaunchConfiguration('gscam2')),
        ),
        # Launch pose_to_path node for slam_path topic
        Node(
            package='orca_bridge',
            executable='pose_to_path.py',
            name='pose_to_path',
            output='screen',
            remappings=[
                ('pose', 'slam_pose'),
                ('path', 'slam_path'),
            ],
        ),
        # Bag useful topics
        ExecuteProcess(
            cmd=[
                'ros2',
                'bag',
                'record',
                '--include-hidden-topics',
                # '/annotated_image',
                '/ap/imu/experimental/data',
                '/bridge_status',
                '/camera_info',
                '/camera_pose',
                '/ekf_pose',
                '/ekf_status_report',
                '/heartbeat',
                # '/image_raw',
                '/rosout',
                '/slam_delta',
                '/slam_path',
                '/slam_pose',
                '/slam_status',
                '/system_time',
                '/tf',
                '/tf_static',
            ],
            output='screen',
            condition=IfCondition(LaunchConfiguration('bag')),
        ),
        # Launch rviz
        Node(
            package='rviz2',
            executable='rviz2',
            output='screen',
            parameters=[
                {
                    'use_sim_time': False,
                }
            ],
            arguments=['-d', os.path.join(orca_bringup_dir, 'rviz', 'hw.rviz')],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
        # Launch micro_ros_agent if DDS is enabled
        Node(
            package='micro_ros_agent',
            executable='micro_ros_agent',
            name='micro_ros_agent',
            output='screen',
            arguments=['udp4', '--middleware', 'dds', '--verbose', '4', '--port', '2019'],
            condition=IfCondition(
                PythonExpression(
                    [
                        "'",
                        LaunchConfiguration('enable_dds'),
                        "'.lower() == 'true' or '",
                        LaunchConfiguration('mono_imu'),
                        "'.lower() == 'true'",
                    ]
                )
            ),
        ),
        # Bring up SLAM nodes
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(orca_bringup_dir, 'launch', 'bringup.launch.py')),
            launch_arguments={
                'use_sim_time': 'False',
                'bridge': LaunchConfiguration('bridge'),
                'orb': LaunchConfiguration('orb'),
                'enable_slam': LaunchConfiguration('enable_slam'),
                'mono_imu': LaunchConfiguration('mono_imu'),
                'mav_device': mav_device,
                'settings_file': param_file_path,
                'image_time_offset_sec': '-0.04',
            }.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'camera_calibration_file',
                default_value='dwe_wet_800_600.yaml',
                description='ROS2 camera calibration file in orca_bringup/config (default dwe_wet_800_600.yaml)',
            ),
            DeclareLaunchArgument(
                'bag',
                default_value='False',
                description='Bag interesting topics?',
            ),
            DeclareLaunchArgument(
                'bridge',
                default_value='True',
                description='Launch SLAM bridge?',
            ),
            DeclareLaunchArgument(
                'orb',
                default_value='True',
                description='Launch ORB_SLAM3?',
            ),
            DeclareLaunchArgument(
                'enable_slam',
                default_value='False',
                description='Enable SLAM processing?',
            ),
            DeclareLaunchArgument(
                'enable_dds',
                default_value='False',
                description='Enable ArduPilot DDS (launch micro_ros_agent)?',
            ),
            DeclareLaunchArgument(
                'mono_imu',
                default_value='False',
                description='Use Monocular-Inertial SLAM?',
            ),
            DeclareLaunchArgument(
                'rviz',
                default_value='True',
                description='Launch rviz?',
            ),
            DeclareLaunchArgument(
                'gscam2',
                default_value='True',
                description='Launch gscam2?',
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
