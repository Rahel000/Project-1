"""Definisi lintasan A (satu-satunya sumber koordinat, murni Python tanpa ROS).

Dipakai oleh gen_world.py (membuat file .world), mission_logic.py (rute robot)
dan rviz_visualizer.py (gambar di RViz), jadi Gazebo, RViz, dan rute robot
selalu sama.

Frame dunia: (0, 0) = tengah map 30 x 30 m, +x ke kanan, +y ke atas,
persis seperti gambar track. Robot berjalan berlawanan arah jarum jam.
"""
import math

MAP_SIZE = 30.0                          # m
GATE_GAP = 2.0                           # m, jarak bola merah-hijau (angka "2")
BALL_RADIUS = 0.15                       # m

START_BOX = (10.70, -12.90)              # pusat kotak start/finish
SPAWN = (10.70, -11.00, math.pi / 2.0)   # robot menghadap atas (panah di gambar)
BLOCK_BLUE = (-9.79, -8.72)
BLOCK_GREEN = (-7.02, -11.92)
FINISH_XY = (8.93, -13.21)               # ujung garis, di sisi kiri kotak start

# Gerbang bola: (x tengah, y tengah, arah jalan dalam derajat), urut sesuai
# urutan dilewati. Bola merah di kiri arah jalan (dalam loop), hijau di kanan
# (luar loop), masing-masing GATE_GAP / 2 dari titik tengah.
GATES = [
    (10.37, -5.40, 117), (9.35, -2.10, 71), (10.65, 0.80, 76),     # sisi kanan
    (3.20, 7.96, 180), (1.40, 7.96, 180),                           # sisi atas
    (-0.50, 7.96, 180), (-2.30, 7.96, 180),
    (-10.36, 3.16, 237), (-11.83, -0.10, 264), (-12.00, -3.08, 270),  # sisi kiri
]

# Titik kontrol jalur (diambil dari garis hitam di gambar, dilewatkan tepat
# di tengah gerbang). Titik berhenti di balok dan garis finish ditambahkan
# otomatis oleh route_legs().
CTRL_START_TO_BLUE = [
    (10.85, -9.20), (11.00, -7.60), (10.90, -6.50), (10.37, -5.40),
    (9.90, -4.10), (9.35, -2.10), (10.45, -0.40), (10.65, 0.80),
    (11.05, 2.50), (10.73, 3.90), (10.07, 5.03), (8.93, 6.00),
    (7.71, 6.74), (6.40, 7.30), (5.10, 7.70),
    (3.20, 7.96), (1.40, 7.96), (-0.50, 7.96), (-2.30, 7.96),
    (-3.80, 7.70), (-5.15, 7.30), (-6.50, 6.80), (-7.70, 6.10),
    (-8.80, 5.10), (-9.70, 4.05), (-10.36, 3.16), (-11.20, 1.60),
    (-11.83, -0.10), (-12.00, -3.08), (-11.90, -5.00), (-11.30, -6.60),
]
CTRL_BLUE_TO_GREEN = [
    (-10.60, -8.30), (-11.00, -9.20), (-10.60, -10.10),
    (-9.40, -10.65), (-8.20, -10.85),
]
CTRL_GREEN_TO_FINISH = [
    (-5.70, -11.20), (-3.77, -11.74), (-1.81, -12.48), (0.14, -13.13),
    (2.10, -13.45), (4.05, -13.62), (6.00, -13.78), (7.96, -13.45),
]


# ----------------------------------------------------------------------
# Bola
# ----------------------------------------------------------------------
def gate_balls():
    """Daftar (nama, x, y, warna) untuk semua bola. Merah kiri, hijau kanan."""
    balls = []
    for i, (x, y, deg) in enumerate(GATES, start=1):
        th = math.radians(deg)
        lx, ly = -math.sin(th), math.cos(th)          # normal kiri arah jalan
        h = GATE_GAP / 2.0
        balls.append((f'ball_red_{i}', x + h * lx, y + h * ly, 'red'))
        balls.append((f'ball_green_{i}', x - h * lx, y - h * ly, 'green'))
    return balls


# ----------------------------------------------------------------------
# Jalur halus (centripetal Catmull-Rom, lewat semua titik kontrol)
# ----------------------------------------------------------------------
def _dist(a, b):
    return math.hypot(b[0] - a[0], b[1] - a[1])


def _blend(a, b, wa, wb):
    return (wa * a[0] + wb * b[0], wa * a[1] + wb * b[1])


def _cr_point(p0, p1, p2, p3, u):
    t0 = 0.0
    t1 = t0 + max(_dist(p0, p1), 1e-6) ** 0.5
    t2 = t1 + max(_dist(p1, p2), 1e-6) ** 0.5
    t3 = t2 + max(_dist(p2, p3), 1e-6) ** 0.5
    t = t1 + (t2 - t1) * u
    a1 = _blend(p0, p1, (t1 - t) / (t1 - t0), (t - t0) / (t1 - t0))
    a2 = _blend(p1, p2, (t2 - t) / (t2 - t1), (t - t1) / (t2 - t1))
    a3 = _blend(p2, p3, (t3 - t) / (t3 - t2), (t - t2) / (t3 - t2))
    b1 = _blend(a1, a2, (t2 - t) / (t2 - t0), (t - t0) / (t2 - t0))
    b2 = _blend(a2, a3, (t3 - t) / (t3 - t1), (t - t1) / (t3 - t1))
    return _blend(b1, b2, (t2 - t) / (t2 - t1), (t - t1) / (t2 - t1))


def smooth_path(ctrl, step=0.5):
    """Titik-titik halus berjarak ~step meter yang melewati semua titik ctrl."""
    pts = list(ctrl)
    ext = ([(2 * pts[0][0] - pts[1][0], 2 * pts[0][1] - pts[1][1])] + pts +
           [(2 * pts[-1][0] - pts[-2][0], 2 * pts[-1][1] - pts[-2][1])])
    dense = []
    for i in range(1, len(ext) - 2):
        n = max(int(_dist(ext[i], ext[i + 1]) / 0.05), 2)
        for k in range(n):
            dense.append(_cr_point(ext[i - 1], ext[i], ext[i + 1], ext[i + 2],
                                   k / n))
    dense.append(pts[-1])
    out, acc = [dense[0]], 0.0
    for a, b in zip(dense[:-1], dense[1:]):
        acc += _dist(a, b)
        if acc >= step:
            out.append(b)
            acc = 0.0
    if _dist(out[-1], pts[-1]) > 1e-6:
        out.append(pts[-1])
    return out


def route_legs(standoff, step=0.5):
    """Tiga leg rute: [(label, heading_berhenti, [(x, y), ...]), ...].

    standoff = jarak pusat robot ke pusat balok saat berhenti
    (CAMERA_FWD + capture_distance + BLOCK_HALF_Y).
    Titik pertama tiap leg adalah titik SETELAH posisi awal leg.
    """
    south = -math.pi / 2.0
    blue_stop = (BLOCK_BLUE[0], BLOCK_BLUE[1] + standoff)
    green_stop = (BLOCK_GREEN[0], BLOCK_GREEN[1] + standoff)
    plan = (
        ('block_blue', south, SPAWN[:2], CTRL_START_TO_BLUE, blue_stop),
        ('block_green', south, blue_stop, CTRL_BLUE_TO_GREEN, green_stop),
        ('finish', 0.0, green_stop, CTRL_GREEN_TO_FINISH, FINISH_XY),
    )
    legs = []
    for label, heading, start, ctrl, end in plan:
        pts = smooth_path([tuple(start)] + ctrl + [tuple(end)], step)
        legs.append((label, heading, pts[1:]))
    return legs
