# MCT443s AMR project

ROS2 Jazzy, Gazebo Harmonic, Ubuntu 24.04. TurtleBot3 Burger, lane following and obstacle avoidance.

## Build
    cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash

## Run (simulation)
    ros2 launch amr_control task1.launch.py speed:=0.6
    ros2 launch amr_control task2.launch.py speed:=0.6
Results are printed at the end and appended to ~/ros2_ws/run_log.csv.

## Packages
- amr_description: robot model, worlds, simulation launch
- amr_perception: lane_node, obstacle_node
- amr_control: controller_node, run_monitor, task launch files
- matlab: <what is in it and how to run it>

## Tests without a simulator
    python3 amr_perception/tools/test_samples.py
    python3 amr_perception/tools/test_obstacle.py
    python3 amr_control/tools/closed_loop.py --task 2

## Team
<names and subsystems>
