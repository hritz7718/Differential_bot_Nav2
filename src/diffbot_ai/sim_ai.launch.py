"""One-command simulation of LLM navigation: Gazebo + Nav2 + YOLO + executor.

Start the LLM client separately (see README). Motion defaults to enabled here
because it only moves the simulated robot; never reuse this on hardware.

detector:=yolo   YOLO on the RGB-D camera (live view on /yolo/image). Needs ultralytics in the
                 Python given by python:=... (see README). Use a YOLO-World model for open vocabulary.
detector:=color  Simple colour detector for the red box / green cylinder / blue ball.
"""

import os
import sys

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory('my_robot_bringup')
    scripts = os.path.join(get_package_prefix('diffbot_ai'), 'lib', 'diffbot_ai')
    home_weights = os.path.expanduser('~/yolo11n.pt')
    default_model = home_weights if os.path.exists(home_weights) else 'yolo11n.pt'
    venv_python = os.path.expanduser('~/robotics/.venvs/diffbot_ai/bin/python')
    default_python = venv_python if os.path.exists(venv_python) else sys.executable

    sim = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(os.path.join(bringup, 'launch', 'my_robot_gazebo.launch.xml')),
        launch_arguments={'gui': LaunchConfiguration('gui'),
                          'use_rviz': LaunchConfiguration('use_rviz'),
                          'world': LaunchConfiguration('world')}.items())
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'navigation.launch.py')),
        launch_arguments={'map': LaunchConfiguration('map'), 'use_sim_time': 'true'}.items())
    sim_time = {'use_sim_time': True}

    yolo = ExecuteProcess(
        condition=IfCondition(PythonExpression(["'", LaunchConfiguration('detector'), "' == 'yolo'"])),
        cmd=[LaunchConfiguration('python'), os.path.join(scripts, 'rgbd_detection.py'), '--ros-args',
             '-p', 'use_sim_time:=true',
             '-p', ['model:=', LaunchConfiguration('yolo_model')],
             '-p', ['confidence:=', LaunchConfiguration('confidence')],
             '-p', ['device:=', LaunchConfiguration('yolo_device')],
             '-p', 'color_topic:=/camera/image',
             '-p', 'depth_topic:=/camera/depth_image',
             '-p', 'camera_info_topic:=/camera/camera_info'],
        output='screen')
    color = Node(
        condition=IfCondition(PythonExpression(["'", LaunchConfiguration('detector'), "' == 'color'"])),
        package='diffbot_ai', executable='sim_color_detector.py', output='screen', parameters=[sim_time])
    executor = Node(
        package='diffbot_ai', executable='task_executor.py', output='screen',
        parameters=[sim_time, {'allow_motion': LaunchConfiguration('allow_motion'),
                               'allow_roaming': True, 'max_move_m': 3.0,
                               'locations_file': LaunchConfiguration('locations')}])

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('allow_motion', default_value='true'),
        DeclareLaunchArgument('detector', default_value='yolo', description='yolo or color'),
        DeclareLaunchArgument('python', default_value=default_python,
                              description='Python with ultralytics (default: ~/robotics/.venvs/diffbot_ai if present)'),
        DeclareLaunchArgument('yolo_device', default_value='auto',
                              description='auto, cpu or cuda:0. Use cpu if the GPU is short of memory'),
        DeclareLaunchArgument('yolo_model', default_value=default_model,
                              description='YOLO weights; a *world*.pt model enables open vocabulary'),
        DeclareLaunchArgument('confidence', default_value='0.35'),
        DeclareLaunchArgument('world', default_value='yolo_world.world',
                              description='File in my_robot_bringup/worlds (test_world.world has no YOLO-friendly objects)'),
        DeclareLaunchArgument('map', default_value=os.path.join(bringup, 'maps', 'sim_world.yaml')),
        DeclareLaunchArgument('locations', default_value=os.path.join(bringup, 'config', 'sim_locations.yaml')),
        sim,
        TimerAction(period=8.0, actions=[navigation]),
        TimerAction(period=8.0, actions=[yolo, color, executor]),
    ])
