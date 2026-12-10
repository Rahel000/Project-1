"""Uji logika visualisasi RViz (tanpa ROS).

Jalankan:  python3 test/test_viz_logic.py   atau   pytest test/test_viz_logic.py
"""
import math
import os

from robot_lintasan_a import viz_logic as vl
from robot_lintasan_a.mission_logic import (
    BLOCK_GREEN_XY, CAMERA_FWD, CAMERA_HEIGHT, Camera)

WORLD = os.path.join(os.path.dirname(__file__), '..', 'worlds', 'lintasan_a.world')


def test_parse_world():
    items = vl.parse_world(WORLD)
    kinds = [i['kind'] for i in items]
    assert kinds.count('ball') == 20
    assert kinds.count('block') == 2
    assert kinds.count('start_box') == 1
    green = next(i for i in items if i['name'] == 'block_green')
    assert abs(green['x'] - BLOCK_GREEN_XY[0]) < 1e-3
    assert green['rgb'] == (0.0, 1.0, 0.0)
    ball = next(i for i in items if i['name'] == 'ball_red_1')
    assert abs(ball['size'][0] - 0.3) < 1e-6


def test_projection_roundtrip():
    cam = Camera()
    pose = (1.0, 2.0, 0.7)
    # Titik lantai di depan robot -> piksel -> kembali ke dunia.
    for fwd, side in ((1.5, 0.0), (2.5, 0.4), (1.0, -0.3)):
        x, y, yaw = pose
        fx_w = x + CAMERA_FWD * math.cos(yaw) + fwd * math.cos(yaw) \
            + side * math.sin(yaw)
        fy_w = y + CAMERA_FWD * math.sin(yaw) + fwd * math.sin(yaw) \
            - side * math.cos(yaw)
        below = cam.fy * CAMERA_HEIGHT / fwd
        px = cam.cx + cam.fx * side / fwd
        bottom = cam.cy + below
        det = {'label': 'x_unknown', 'cx': px, 'cy': bottom - 10, 'w': 20, 'h': 20}
        wx, wy, dist = vl.detection_to_world(det, pose, cam)
        off = vl.CENTER_OFFSET.get('x_unknown', 0.1)
        assert abs(dist - fwd) < 1e-6
        assert abs(wx - (fx_w + off * math.cos(yaw))) < 1e-6
        assert abs(wy - (fy_w + off * math.sin(yaw))) < 1e-6


def test_above_horizon_ignored():
    cam = Camera()
    det = {'label': 'ball_red', 'cx': 320, 'cy': 100, 'w': 10, 'h': 10}
    assert vl.detection_to_world(det, (0, 0, 0), cam) is None


def test_relative_to_world():
    x, y, yaw = vl.relative_to_world((1.0, 2.0, math.pi / 2), 1.0, 0.0, 0.0)
    assert abs(x - 1.0) < 1e-9 and abs(y - 3.0) < 1e-9
    assert abs(yaw - math.pi / 2) < 1e-9


if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_') and callable(fn):
            fn()
            print('ok', name)
