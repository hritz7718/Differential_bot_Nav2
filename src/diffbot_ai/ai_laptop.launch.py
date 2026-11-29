"""Laptop side of the AI stack: YOLO on the RealSense stream. Run task_client.py separately.

Needs a Python with ultralytics (default: ~/robotics/.venvs/diffbot_ai) and the sourced ROS 2
environment. The laptop and the robot must share ROS_DOMAIN_ID, a working DDS link and
synchronised clocks (see docs/AI_PHYSICAL.md). Verify the topic names with `ros2 topic list`.
"""

import os
import sys

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    scripts = os.path.join(get_package_prefix('diffbot_ai'), 'lib', 'diffbot_ai')
    venv_python = os.path.expanduser('~/robotics/.venvs/diffbot_ai/bin/python')
    weights = os.path.expanduser('~/yolo11n.pt')
    return LaunchDescription([
        DeclareLaunchArgument('python', default_value=venv_python if os.path.exists(venv_python) else sys.executable),
        DeclareLaunchArgument('model', default_value=weights if os.path.exists(weights) else 'yolo11n.pt',
                              description='YOLO weights; a *world*.pt model enables open vocabulary'),
        DeclareLaunchArgument('confidence', default_value='0.4'),
        DeclareLaunchArgument('device', default_value='auto', description='auto, cpu or cuda:0'),
        DeclareLaunchArgument('color_topic', default_value='/camera/camera/color/image_raw'),
        DeclareLaunchArgument('depth_topic', default_value='/camera/camera/aligned_depth_to_color/image_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/camera/color/camera_info'),
        ExecuteProcess(
            cmd=[LaunchConfiguration('python'), os.path.join(scripts, 'rgbd_detection.py'), '--ros-args',
                 '-p', ['model:=', LaunchConfiguration('model')],
                 '-p', ['confidence:=', LaunchConfiguration('confidence')],
                 '-p', ['device:=', LaunchConfiguration('device')],
                 '-p', ['color_topic:=', LaunchConfiguration('color_topic')],
                 '-p', ['depth_topic:=', LaunchConfiguration('depth_topic')],
                 '-p', ['camera_info_topic:=', LaunchConfiguration('camera_info_topic')]],
            output='screen'),
    ])
