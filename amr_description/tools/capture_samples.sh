#!/bin/bash
PKG=$(ros2 pkg prefix amr_description)/share/amr_description
HERE=$(cd "$(dirname "$0")" && pwd)

cleanup() {
  pkill -f "gz sim" 2>/dev/null
  pkill -f parameter_bridge 2>/dev/null
  pkill -f image_bridge 2>/dev/null
  pkill -f robot_state_publisher 2>/dev/null
}

capture() {  # name world x y yaw
  cleanup; sleep 2
  ros2 launch amr_description sim.launch.py world:=$PKG/worlds/$2 \
    x_pose:=$3 y_pose:=$4 yaw:=$5 > /tmp/capture_launch.log 2>&1 &
  LP=$!
  sleep 20
  python3 "$HERE/save_frame.py" "$1"
  kill -INT $LP 2>/dev/null; sleep 3
  cleanup; sleep 2
}

capture t1_center   task1_world.sdf 0.2  0.00 0.0
capture t1_left8    task1_world.sdf 0.2  0.08 0.0
capture t1_right8   task1_world.sdf 0.2 -0.08 0.0
capture t1_yaw10    task1_world.sdf 0.2  0.00 0.17
capture t2_right    task2_world.sdf 0.2 -0.21 0.0
capture t2_obstacle task2_world.sdf 3.4 -0.21 0.0
echo "done"
