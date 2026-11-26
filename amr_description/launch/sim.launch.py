import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('amr_description')
    tb3 = get_package_share_directory('turtlebot3_gazebo')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    world = LaunchConfiguration('world')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    yaw = LaunchConfiguration('yaw')

    env_tb3 = AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(tb3, 'models'))
    env_amr = AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(pkg, 'models'))

    gz_launch = os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')
    gz_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={'gz_args': ['-r -s -v2 ', world], 'on_exit_shutdown': 'true'}.items())
    gz_client = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={'gz_args': '-g -v2 '}.items())

    with open(os.path.join(pkg, 'urdf', 'amr_burger.urdf'), 'r') as f:
        robot_desc = f.read()

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='screen',
        parameters=[{'use_sim_time': True, 'robot_description': robot_desc}])

    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-name', 'amr_burger',
                   '-file', os.path.join(pkg, 'models', 'amr_burger', 'model.sdf'),
                   '-x', x_pose, '-y', y_pose, '-z', '0.01', '-Y', yaw])

    bridge_cfg = os.path.join(pkg, 'params', 'amr_bridge.yaml')
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        arguments=['--ros-args', '-p', f'config_file:={bridge_cfg}'])

    image_bridge = Node(
        package='ros_gz_image', executable='image_bridge', output='screen',
        arguments=['/camera/image_raw'])

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(tb3, 'worlds', 'empty_world.world')),
        DeclareLaunchArgument('x_pose', default_value='0.0'),
        DeclareLaunchArgument('y_pose', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        env_tb3, env_amr, gz_server, gz_client, rsp, spawn, bridge, image_bridge,
    ])
