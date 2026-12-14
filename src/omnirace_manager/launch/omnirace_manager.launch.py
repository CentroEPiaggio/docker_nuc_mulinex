import os
import socket

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def dashboard_url(port=8000):
    # address of the interface that reaches the robot network (UDP connect sends nothing)
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(('192.168.3.120', 1))
            host = s.getsockname()[0]
    except OSError:
        host = 'localhost'
    return f'http://{host}:{port}/'


def generate_launch_description():
    package_share = get_package_share_directory('omnirace_manager')
    dashboard_dir = os.path.join(package_share, 'dashboard')

    telemetry_node = Node(
        package='omnirace_manager',
        executable='omnirace_telemetry',
        name='omnirace_telemetry',
        output='screen',
        on_exit=Shutdown(),  # duplicate manager or crash: stop rosbridge/http too, no half-running launch
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'record_bag': LaunchConfiguration('record_bag'),
            'bag_dir': LaunchConfiguration('bag_dir'),
            'team_name': LaunchConfiguration('team_name'),
        }],
    )

    rosbridge_server = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'rosbridge_server', 'rosbridge_websocket',
            '--ros-args', '-p', 'port:=9091',
        ],
        output='screen',
    )

    dashboard_server = ExecuteProcess(
        cmd=[
            'python3', '-m', 'http.server', '8000',
            '--bind', '0.0.0.0',
            '--directory', dashboard_dir,
        ],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='true in Gazebo, so that times match the simulation clock'),
        DeclareLaunchArgument('record_bag', default_value='true', description='one rosbag per run'),
        DeclareLaunchArgument('team_name', default_value='', description='shown on the dashboard and in the bag name; can also be typed on the dashboard'),
        DeclareLaunchArgument('bag_dir', default_value='~/mulinex_ws/bags', description='where the bags go'),
        LogInfo(msg=f'\n\n  Dashboard: {dashboard_url()}\n'),
        telemetry_node,
        rosbridge_server,
        dashboard_server,
    ])