"""Uji misi otonom secara offline (tanpa ROS/Gazebo).

Robot disimulasikan sebagai unicycle dengan lag, odometri diberi drift/slip,
kamera disintesis dengan proyeksi pinhole, dan tabrakan dicek terhadap semua
bola, balok, dan kotak start dari lintasan_a.world.

Jalankan:  python3 test/test_mission_sim.py   atau   pytest test/test_mission_sim.py
"""
import math
import os
import re

from robot_lintasan_a.mission_logic import (
    BLOCK_BLUE_XY, BLOCK_GREEN_XY, BLOCK_HALF_Y, CAMERA_FWD, CAMERA_HEIGHT,
    Camera, Config, Mission, SPAWN_XY, SPAWN_YAW, wrap)
from robot_lintasan_a import track_def as td

WORLD = os.path.join(os.path.dirname(__file__), '..', 'worlds', 'lintasan_a.world')
BALL_R = 0.15
START_BOX = (td.START_BOX[0], td.START_BOX[1], 0.25, 0.50)    # cx, cy, half_x, half_y
BLOCKS = {'block_green': BLOCK_GREEN_XY, 'block_blue': BLOCK_BLUE_XY}
ROBOT_HALF_X, ROBOT_HALF_Y = 0.25, 0.225      # badan + roda


def load_balls():
    text = open(WORLD).read()
    balls = []
    for m in re.finditer(r'<model name="(ball_\w+)">.*?<pose>\s*([-\d.]+)\s+([-\d.]+)',
                         text):
        balls.append((m.group(1), float(m.group(2)), float(m.group(3))))
    return balls


def rect_circle_clearance(px, py, yaw, cx, cy, r):
    """Jarak bebas antara persegi panjang robot dan lingkaran (negatif = tabrakan)."""
    dx, dy = cx - px, cy - py
    lx = dx * math.cos(yaw) + dy * math.sin(yaw)
    ly = -dx * math.sin(yaw) + dy * math.cos(yaw)
    ox = max(abs(lx) - ROBOT_HALF_X, 0.0)
    oy = max(abs(ly) - ROBOT_HALF_Y, 0.0)
    return math.hypot(ox, oy) - r


def rect_rect_clearance(px, py, yaw, bx, by, hx, hy):
    """Aproksimasi: robot sebagai lingkaran-lingkaran kecil terhadap persegi panjang."""
    worst = 9.0
    for ax in (-ROBOT_HALF_X, 0.0, ROBOT_HALF_X):
        for ay in (-ROBOT_HALF_Y, 0.0, ROBOT_HALF_Y):
            qx = px + ax * math.cos(yaw) - ay * math.sin(yaw)
            qy = py + ax * math.sin(yaw) + ay * math.cos(yaw)
            ox = max(abs(qx - bx) - hx, 0.0)
            oy = max(abs(qy - by) - hy, 0.0)
            worst = min(worst, math.hypot(ox, oy))
    inside = abs(px - bx) < hx and abs(py - by) < hy
    return -1.0 if inside else worst


def synth_detections(px, py, yaw, cam):
    """Deteksi balok (hijau/biru) lewat proyeksi pinhole kotak 0.4 x 0.2 x 0.2."""
    dets = []
    for label, (bx, by) in BLOCKS.items():
        us, vs = [], []
        ok = True
        for sx in (-0.2, 0.2):
            for sy in (-BLOCK_HALF_Y, BLOCK_HALF_Y):
                for z in (0.0, 0.2):
                    dx, dy = bx + sx - px, by + sy - py
                    fwd = dx * math.cos(yaw) + dy * math.sin(yaw) - CAMERA_FWD
                    left = -dx * math.sin(yaw) + dy * math.cos(yaw)
                    if fwd < 0.15:
                        ok = False
                        break
                    us.append(cam.cx - cam.fx * left / fwd)
                    vs.append(cam.cy + cam.fy * (CAMERA_HEIGHT - z) / fwd)
        if not ok:
            continue
        x0, x1, y0, y1 = min(us), max(us), min(vs), max(vs)
        if x0 < 2 or x1 > cam.width - 2 or y1 > 478:
            continue    # terpotong tepi gambar -> detektor asli menyebutnya bola
        if (x1 - x0) * (y1 - y0) < 60:
            continue
        dets.append({'label': label, 'cx': (x0 + x1) / 2, 'cy': (y0 + y1) / 2,
                     'w': x1 - x0, 'h': y1 - y0})
    return dets


def run_sim(cfg=None, drift=True, seed_offset=(0.0, 0.0, 0.0), max_time=240.0,
            verbose=False, pose_source='odom', slip=1.01, yaw_drift_deg=0.1):
    cfg = cfg or Config()
    cam = Camera()
    mission = Mission(cfg, camera=cam)
    balls = load_balls()
    assert len(balls) == 20, f'bola terbaca {len(balls)}, harusnya 20'

    # pose sebenarnya (dunia) dan pose odometri (terakumulasi dengan drift)
    x, y, yaw = (SPAWN_XY[0] + seed_offset[0], SPAWN_XY[1] + seed_offset[1],
                 SPAWN_YAW + seed_offset[2])
    ox = oy = oyaw = 0.0
    v = w = 0.0
    tau = 0.15
    dt = 0.01
    t = 0.0
    next_ctl = 0.0
    cmd = (0.0, 0.0, '')
    pending_done = None
    done_at = None
    min_clear = 9.0
    min_clear_what = ''
    max_v = 0.0
    captures = []
    log = []
    yaw_drift = math.radians(yaw_drift_deg) if drift else 0.0
    slip = slip if drift else 1.0
    last_dets, last_det_t, next_cam = [], -9.0, 0.0

    while t < max_time and mission.state != Mission.DONE:
        if t >= next_ctl:
            next_ctl += 0.05
            if pose_source == 'truth':
                world_pose = (x, y, yaw)
            else:
                c0, s0 = math.cos(SPAWN_YAW), math.sin(SPAWN_YAW)
                world_pose = (SPAWN_XY[0] + c0 * ox - s0 * oy,
                              SPAWN_XY[1] + s0 * ox + c0 * oy,
                              wrap(SPAWN_YAW + oyaw))
            if t >= next_cam:                      # kamera/detektor ~30 Hz
                next_cam += 1.0 / 30.0
                last_dets, last_det_t = synth_detections(x, y, yaw, cam), t
            dets = last_dets if t - last_det_t < 0.35 else []   # seperti node asli
            if done_at is not None and t >= done_at:
                pending_done, done_at = captures[-1]['label'], None
            c = mission.update(t, world_pose, dets, pending_done)
            pending_done = None
            cmd = c
            if c.capture:
                captures.append({'label': c.capture, 't': t, 'x': x, 'y': y, 'yaw': yaw})
                done_at = t + 0.3
                bx, by = BLOCKS[c.capture]
                dx, dy = bx - x, by - y
                fwd = dx * math.cos(yaw) + dy * math.sin(yaw) - CAMERA_FWD
                left = -dx * math.sin(yaw) + dy * math.cos(yaw)
                captures[-1]['cam_dist'] = fwd - BLOCK_HALF_Y
                captures[-1]['bearing_deg'] = math.degrees(math.atan2(left, fwd))
                captures[-1]['speed'] = abs(v)
            for ev in mission.pop_events():
                log.append((t, ev))
                if verbose:
                    print(f'[{t:6.2f}] {ev}')
        # dinamika sederhana (lag orde-1)
        v += (cmd.v - v) * min(dt / tau, 1.0)
        w += (cmd.w - w) * min(dt / tau, 1.0)
        yaw += w * dt
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        # odometri dengan slip & drift yaw
        oyaw += (w * dt) + yaw_drift * abs(v) * dt
        ox += slip * v * math.cos(oyaw) * dt
        oy += slip * v * math.sin(oyaw) * dt
        t += dt
        max_v = max(max_v, v)

        for name, bx, by in balls:
            c_ = rect_circle_clearance(x, y, yaw, bx, by, BALL_R)
            if c_ < min_clear:
                min_clear, min_clear_what = c_, name
        for name, (bx, by) in BLOCKS.items():
            c_ = rect_rect_clearance(x, y, yaw, bx, by, 0.2, BLOCK_HALF_Y)
            if c_ < min_clear:
                min_clear, min_clear_what = c_, name
        c_ = rect_rect_clearance(x, y, yaw, START_BOX[0], START_BOX[1],
                                 START_BOX[2], START_BOX[3])
        if c_ < min_clear:
            min_clear, min_clear_what = c_, 'start_box'

    return {'done': mission.state == Mission.DONE, 'time': t, 'captures': captures,
            'min_clear': min_clear, 'min_clear_what': min_clear_what,
            'max_v': max_v, 'final': (x, y, yaw), 'log': log,
            'warnings': [e for _, e in log if 'PERINGATAN' in e]}


def check(res, label='', min_clear=0.05):
    assert res['done'], f'{label}: misi tidak selesai dalam batas waktu'
    assert res['min_clear'] > min_clear, (
        f'{label}: nyaris/menabrak {res["min_clear_what"]} '
        f'(jarak bebas {res["min_clear"]:.3f} m)')
    labels = [c['label'] for c in res['captures']]
    assert labels == ['block_blue', 'block_green'], f'{label}: urutan capture {labels}'
    for c in res['captures']:
        assert 0.7 < c['cam_dist'] < 1.0, f'{label}: jarak capture {c["cam_dist"]:.2f}'
        assert abs(c['bearing_deg']) < 6.0, f'{label}: balok tidak di tengah gambar'
        assert c['speed'] < 0.05, f'{label}: robot belum diam saat capture'
    assert res['max_v'] > 0.9, f'{label}: robot tidak mencapai laju jelajah'
    assert not res['warnings'], f'{label}: {res["warnings"]}'


def test_mission_ground_truth():
    check(run_sim(drift=False, pose_source='truth'), 'ground-truth')


def test_mission_odom_ideal():
    check(run_sim(drift=False), 'odom ideal')


def test_mission_odom_mild_drift():
    check(run_sim(drift=True, yaw_drift_deg=0.05), 'odom drift ringan',
          min_clear=0.0)


if __name__ == '__main__':
    runs = (('truth', dict(drift=False, pose_source='truth')),
            ('odom ideal', dict(drift=False)),
            ('odom drift ringan (1% slip, 0.1deg/m)', dict(drift=True)),
            ('odom drift BERAT (2% slip, 0.4deg/m)',
             dict(drift=True, slip=1.02, yaw_drift_deg=0.4)))
    for name, kwargs in runs:
        print(f'===== {name} =====')
        r = run_sim(verbose=False, **kwargs)
        print(f'selesai={r["done"]} waktu={r["time"]:.1f}s v_max={r["max_v"]:.2f} '
              f'min_clear={r["min_clear"]:.3f} ({r["min_clear_what"]})')
        for c in r['captures']:
            print(f'  capture {c["label"]}: t={c["t"]:.1f} pos=({c["x"]:.2f},{c["y"]:.2f}) '
                  f'jarak_kamera={c["cam_dist"]:.2f} bearing={c["bearing_deg"]:.1f}deg '
                  f'v={c["speed"]:.3f}')
        print('  final', tuple(round(a, 2) for a in r['final']))
        print('  warnings', r['warnings'])
