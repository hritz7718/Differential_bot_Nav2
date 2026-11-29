"""Robot (Raspberry Pi) side of the AI stack: RealSense, camera TF bridge, optional Nav2, executor.

HARDWARE. Motion is OFF by default (allow_motion:=false: plans are only previewed). Do not enable it
until docs/AI_PHYSICAL.md has been completed, a motor-power emergency stop is within reach, and the
checks in docs/PHYSICAL_NAVIGATION.md have passed. Roaming (driving to survey viewpoints while
searching) and long straight moves are limited separately, see allow_roaming and max_move_m.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory('my_robot_bringup')
    camera_launch = os.path.join(get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')
    navigation_launch = os.path.join(bringup, 'launch', 'physical_navigation.launch.py')

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(camera_launch),
        launch_arguments={
            'enable_color': 'true', 'enable_depth': 'true',
            'align_depth.enable': 'true', 'enable_sync': 'true',
            # The URDF (robot_state_publisher) owns the camera pose; avoid a second TF publisher.
            'publish_tf': 'false',
            'rgb_camera.color_profile': LaunchConfiguration('camera_profile'),
            'depth_module.depth_profile': LaunchConfiguration('camera_profile'),
        }.items())

    # The driver's frame is not the URDF's. Identity bridge: the physical offset between them is
    # inside the sensor and is not modelled; the mounting pose is camera.xacro (measure it!).
    camera_frame_bridge = Node(
        package='tf2_ros', executable='static_transform_publisher', output='log',
        arguments=['--frame-id', 'camera_link_optical',
                   '--child-frame-id', LaunchConfiguration('camera_optical_frame')])

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(navigation_launch),
        condition=IfCondition(LaunchConfiguration('start_navigation')),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'serial_port': LaunchConfiguration('serial_port'),
            'lidar_serial_port': LaunchConfiguration('lidar_serial_port'),
            'use_lidar': 'true', 'use_rviz': 'false',
        }.items())

    executor = Node(
        package='diffbot_ai', executable='task_executor.py', output='screen',
        parameters=[{
            'use_sim_time': False,
            'allow_motion': LaunchConfiguration('allow_motion'),
            'allow_roaming': LaunchConfiguration('allow_roaming'),
            'max_move_m': LaunchConfiguration('max_move_m'),
            'locations_file': LaunchConfiguration('locations'),
        }])

    return LaunchDescription([
        DeclareLaunchArgument('start_navigation', default_value='false',
                              description='Also start physical_navigation.launch.py (needs map, serial ports)'),
        DeclareLaunchArgument('map', default_value='', description='Absolute path to the saved map YAML'),
        DeclareLaunchArgument('serial_port', default_value='/dev/serial/by-id/CHANGE_ME_ARDUINO_MEGA'),
        DeclareLaunchArgument('lidar_serial_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('camera_profile', default_value='640x480x15',
                              description='WxHxFPS for colour and depth; keep depth aligned to colour'),
        DeclareLaunchArgument('camera_optical_frame', default_value='camera_color_optical_frame',
                              description="Frame id the RealSense driver stamps on its colour image"),
        DeclareLaunchArgument('allow_motion', default_value='false',
                              description='false = preview plans only. true sends Nav2 goals'),
        DeclareLaunchArgument('allow_roaming', default_value='false',
                              description='true lets search/survey drive to viewpoints'),
        DeclareLaunchArgument('max_move_m', default_value='1.0',
                              description='Longest straight move step accepted'),
        DeclareLaunchArgument('locations', default_value=os.path.join(bringup, 'config', 'physical_locations.yaml')),
        camera,
        camera_frame_bridge,
        navigation,
        executor,
    ])
