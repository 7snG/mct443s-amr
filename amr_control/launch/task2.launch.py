"""Task 2: starts the simulation, the lane detector, the obstacle detector, the controller and the run monitor.

    ros2 launch amr_control task2.launch.py              # default speed 0.4 m/s
    ros2 launch amr_control task2.launch.py speed:=0.55  # faster (the motors allow about 0.6 m/s in practice)

When the robot has finished, the run monitor prints the result (time, wheel-on-tape events, clearance) and appends it to
~/ros2_ws/run_log.csv.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    amr = get_package_share_directory('amr_description')
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(amr, 'launch', 'sim.launch.py')),
        launch_arguments={'world': os.path.join(amr, 'worlds', 'task2_world.sdf'),
                          'x_pose': '0.2', 'y_pose': '-0.21'}.items())
    sim_time = {'use_sim_time': True}
    speed = ParameterValue(LaunchConfiguration('speed'), value_type=float)
    return LaunchDescription([
        DeclareLaunchArgument('speed', default_value='0.4', description='cruising speed in m/s'),
        sim,
        Node(package='amr_perception', executable='lane_node', output='screen', parameters=[sim_time]),
        Node(package='amr_perception', executable='obstacle_node', output='screen',
             parameters=[sim_time, {'x_max': 2.0}]),
        Node(package='amr_control', executable='controller_node', output='screen',
             parameters=[sim_time, {'mode': 'avoid', 'start_lane': 'right', 'v_ref': speed, 'v_change': speed}]),
        Node(package='amr_control', executable='run_monitor', output='screen',
             parameters=[sim_time, {'task': 2, 'x0': 0.2, 'y0': -0.21}]),
    ])
