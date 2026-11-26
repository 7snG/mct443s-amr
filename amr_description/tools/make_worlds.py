#!/usr/bin/env python3
"""Generate the Task 1 and Task 2 worlds from the stock TurtleBot3 empty world,
so the physics and sensor plugins come along. Units are meters."""
import os
from ament_index_python.packages import get_package_share_directory

STOCK = os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'worlds', 'empty_world.world')
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'worlds')

LENGTH = 10.0
TAPE_W = 0.02
LANE_W = 0.40
PITCH = LANE_W + TAPE_W   # distance between tape centre lines
TAPE_RGBA = '0.02 0.02 0.02 1'
BOX_RGBA = '0.6 0.45 0.25 1'
BOX_SIZE = (0.20, 0.20, 0.25)   # taller than the LiDAR (about 18 cm up)


def box_model(name, x, y, sx, sy, sz, rgba, collide):
    collision = ''
    if collide:
        collision = (f'<collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box>'
                     f'</geometry></collision>')
    return f'''
    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} {sz / 2} 0 0 0</pose>
      <link name="l">
        {collision}
        <visual name="v">
          <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>
        </visual>
      </link>
    </model>'''


def build(filename, tape_y, obstacles):
    text = open(STOCK).read()
    parts = [box_model(f'tape_{i}', LENGTH / 2, y, LENGTH, TAPE_W, 0.002, TAPE_RGBA, False)
             for i, y in enumerate(tape_y)]
    parts += [box_model(f'obstacle_{i}', x, y, *BOX_SIZE, BOX_RGBA, True)
              for i, (x, y) in enumerate(obstacles)]
    end = text.rindex('</world>')
    text = text[:end] + ''.join(parts) + '\n  ' + text[end:]
    path = os.path.normpath(os.path.join(OUT, filename))
    open(path, 'w').write(text)
    print('wrote', path)


# Task 1: one lane, 40 cm wide between tape edges, 10 m long. Robot starts at y = 0.
build('task1_world.sdf', [-PITCH / 2, PITCH / 2], [])

# Task 2: two lanes. Right lane centre y = -0.21, left lane centre y = +0.21.
# Obstacle 1: right lane at 4 m. Obstacle 2: left lane at 8 m.
build('task2_world.sdf', [-PITCH, 0.0, PITCH], [(4.0, -PITCH / 2), (8.0, PITCH / 2)])
