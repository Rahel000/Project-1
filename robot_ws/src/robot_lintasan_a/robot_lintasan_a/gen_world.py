#!/usr/bin/env python3
"""Membuat worlds/lintasan_a.world dari track_def.py.

Jalankan dari folder package:
    python3 robot_lintasan_a/gen_world.py worlds/lintasan_a.world
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from robot_lintasan_a import track_def as td  # noqa: E402

LINE_WIDTH = 0.25
STANDOFF = 0.20 + 0.85 + 0.10      # CAMERA_FWD + capture_distance + BLOCK_HALF_Y

HEAD = '''<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="lintasan_a_world">

    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>{size} {size}</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>{size} {size}</size></plane></geometry>
          <material><ambient>0.8 0.8 0.8 1</ambient><diffuse>0.8 0.8 0.8 1</diffuse></material>
        </visual>
      </link>
    </model>
'''

TAIL = '''
  </world>
</sdf>
'''


def box_model(name, x, y, z, size, rgb):
    r, g, b = rgb
    sx, sy, sz = size
    return (f'    <model name="{name}"><static>true</static>'
            f'<pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose><link name="link">'
            f'<visual name="visual"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'
            f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material></visual>'
            f'<collision name="col"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>'
            f'</link></model>\n')


def ball_model(name, x, y, color):
    rgb = '1 0 0 1' if color == 'red' else '0 1 0 1'
    r = td.BALL_RADIUS
    return (f'    <model name="{name}"><static>true</static><pose>{x:.4f} {y:.4f} {r} 0 0 0</pose>'
            f'<link name="l"><visual name="v"><geometry><sphere><radius>{r}</radius></sphere></geometry>'
            f'<material><diffuse>{rgb}</diffuse></material></visual>'
            f'<collision name="c"><geometry><sphere><radius>{r}</radius></sphere></geometry></collision>'
            f'</link></model>\n')


def flat_visual(i, x, y, length, width, yaw):
    """Pita hitam datar (hanya visual, tanpa tabrakan)."""
    return (f'        <visual name="s{i}"><pose>{x:.4f} {y:.4f} 0.002 0 0 {yaw:.4f}</pose>'
            f'<geometry><box><size>{length:.4f} {width} 0.004</size></box></geometry>'
            f'<material><ambient>0 0 0 1</ambient><diffuse>0 0 0 1</diffuse></material></visual>\n')


def border_model():
    """Hanya bingkai map 30 x 30 (tanpa garis jalur)."""
    h = td.MAP_SIZE / 2.0
    vis = [flat_visual(f'b{j}', x, y, td.MAP_SIZE, 0.2, yaw)
           for j, (x, y, yaw) in enumerate((
               (0, h, 0), (0, -h, 0),
               (h, 0, math.pi / 2), (-h, 0, math.pi / 2)))]
    return ('    <model name="map_border"><static>true</static><link name="link">\n'
            + ''.join(vis) + '    </link></model>\n')


def build():
    out = [HEAD.format(size=int(td.MAP_SIZE))]
    out.append('\n    <!-- Bingkai map (hanya visual) -->\n')
    out.append(border_model())
    out.append('\n    <!-- Kotak start / finish -->\n')
    out.append(box_model('start_finish_box', td.START_BOX[0], td.START_BOX[1],
                         0.05, (0.5, 1.0, 1.1), (1, 0, 0)))
    out.append('\n    <!-- Balok target -->\n')
    out.append(box_model('block_blue', td.BLOCK_BLUE[0], td.BLOCK_BLUE[1],
                         0.1, (0.4, 0.2, 0.2), (0, 0, 1)))
    out.append(box_model('block_green', td.BLOCK_GREEN[0], td.BLOCK_GREEN[1],
                         0.1, (0.4, 0.2, 0.2), (0, 1, 0)))
    out.append('\n    <!-- 10 pasang bola (merah di dalam loop, hijau di luar) -->\n')
    for name, x, y, color in td.gate_balls():
        out.append(ball_model(name, x, y, color))
    out.append(TAIL)
    return ''.join(out)


if __name__ == '__main__':
    text = build()
    if len(sys.argv) > 1:
        with open(sys.argv[1], 'w') as f:
            f.write(text)
        print('ditulis:', sys.argv[1])
    else:
        print(text)
