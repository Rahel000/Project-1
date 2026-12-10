"""Logika visualisasi RViz Lintasan-A (murni Python, tanpa ROS).

Dipisah dari rviz_visualizer.py supaya bisa diuji di PC biasa:
  * membaca isi dunia dari lintasan_a.world (bola, balok, kotak start),
  * membuat segmen jalan (aspal) dari rute misi,
  * memproyeksikan deteksi kamera ke koordinat dunia (bidang lantai).
"""
import math
import xml.etree.ElementTree as ET

from robot_lintasan_a.mission_logic import (
    CAMERA_FWD, CAMERA_HEIGHT, build_route, SPAWN_XY)

ROAD_WIDTH = 1.9        # m, lebar koridor utama (jarak bola merah-hijau)

# Jarak dari titik sentuh lantai (tepi bawah bbox) ke pusat objek.
CENTER_OFFSET = {
    'ball_red': 0.12, 'ball_green': 0.12,
    'block_green': 0.10, 'block_blue': 0.10,
    'start_box': 0.25,
}
# Ukuran objek (x, y, z) untuk marker hasil deteksi.
DET_SIZE = {
    'ball_red': (0.3, 0.3, 0.3), 'ball_green': (0.3, 0.3, 0.3),
    'block_green': (0.4, 0.2, 0.2), 'block_blue': (0.4, 0.2, 0.2),
    'start_box': (0.5, 1.0, 0.6),
}
DET_RGB = {
    'ball_red': (1.0, 0.1, 0.1), 'ball_green': (0.1, 0.9, 0.1),
    'block_green': (0.1, 0.9, 0.1), 'block_blue': (0.1, 0.2, 1.0),
    'start_box': (1.0, 0.0, 1.0),
}


def yaw_from_quaternion(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def relative_to_world(spawn, rx, ry, ryaw):
    """Pose relatif terhadap titik spawn (frame odom) -> pose dunia."""
    sx, sy, syaw = spawn
    c, s = math.cos(syaw), math.sin(syaw)
    return (sx + c * rx - s * ry,
            sy + s * rx + c * ry,
            math.atan2(math.sin(syaw + ryaw), math.cos(syaw + ryaw)))


# ----------------------------------------------------------------------
# Isi dunia (dari file .world)
# ----------------------------------------------------------------------
def _floats(text, n):
    vals = [float(v) for v in (text or '').split()]
    return (vals + [0.0] * n)[:n]


def parse_world(path):
    """Baca model statis dari file SDF.

    Mengembalikan daftar dict: name, kind ('ball'/'block'/'start_box'),
    x, y, z, yaw, size (x, y, z), rgb.
    """
    items = []
    try:
        root = ET.parse(path).getroot()
    except (OSError, ET.ParseError):
        return items
    for model in root.iter('model'):
        name = model.get('name', '')
        if name.startswith('ball_'):
            kind = 'ball'
        elif name.startswith('block_'):
            kind = 'block'
        elif name == 'start_finish_box':
            kind = 'start_box'
        else:
            continue
        pose = _floats(model.findtext('pose'), 6)
        size, rgb = (0.3, 0.3, 0.3), (0.5, 0.5, 0.5)
        visual = model.find('.//visual')
        if visual is not None:
            sphere = visual.find('.//sphere/radius')
            box = visual.find('.//box/size')
            if sphere is not None:
                d = 2.0 * float(sphere.text)
                size = (d, d, d)
            elif box is not None:
                size = tuple(_floats(box.text, 3))
            color = visual.findtext('.//material/diffuse') or \
                visual.findtext('.//material/ambient')
            if color:
                rgb = tuple(_floats(color, 4)[:3])
        items.append({'name': name, 'kind': kind, 'x': pose[0], 'y': pose[1],
                      'z': pose[2], 'yaw': pose[5], 'size': size, 'rgb': rgb})
    return items


# ----------------------------------------------------------------------
# Jalan & rute
# ----------------------------------------------------------------------
def route_points(spawn, capture_distance=0.85, finish_after_blue=True):
    """Titik-titik rute misi (dunia) mulai dari posisi spawn."""
    route = build_route(capture_distance, finish_after_blue)
    pts = [(spawn[0], spawn[1])] + [(wp.x, wp.y) for wp in route]
    stops = [(wp.x, wp.y, wp.stop) for wp in route if wp.stop]
    return pts, stops


# ----------------------------------------------------------------------
# Proyeksi deteksi kamera -> dunia
# ----------------------------------------------------------------------
def detection_to_world(det, pose, cam):
    """Proyeksikan satu deteksi (bbox piksel) ke bidang lantai dunia.

    det : dict label, cx, cy, w, h   (piksel)
    pose: (x, y, yaw) base_link di dunia
    cam : objek dengan fx, fy, cx, cy (parameter kamera)
    Mengembalikan (x, y, jarak_maju) atau None bila di atas horizon.
    """
    bottom = det['cy'] + det['h'] / 2.0
    below = bottom - cam.cy
    if below < 1.0:
        return None
    forward = cam.fy * CAMERA_HEIGHT / below            # sepanjang sumbu optik
    right = (det['cx'] - cam.cx) / cam.fx * forward     # ke kanan kamera
    forward_c = forward + CENTER_OFFSET.get(det['label'], 0.1)
    x, y, yaw = pose
    cx = x + CAMERA_FWD * math.cos(yaw)
    cy = y + CAMERA_FWD * math.sin(yaw)
    wx = cx + forward_c * math.cos(yaw) + right * math.sin(yaw)
    wy = cy + forward_c * math.sin(yaw) - right * math.cos(yaw)
    return wx, wy, forward


def spawn_tuple(x=None, y=None, yaw=0.0):
    return (SPAWN_XY[0] if x is None else x,
            SPAWN_XY[1] if y is None else y, yaw)
