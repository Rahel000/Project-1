"""Logika misi otonom Lintasan-A (murni Python, tanpa ROS).

Dipisah dari node ROS (mission_node.py) supaya bisa diuji di PC biasa.

Urutan misi:
  1. Jalan otomatis mengikuti rute lintasan (pure pursuit, laju tinggi).
  2. Sampai di depan balok hijau  -> berhenti, rapikan posisi pakai kamera,
     minta capture, lalu lanjut.
  3. Sampai di depan balok biru   -> berhenti, rapikan posisi pakai kamera,
     minta capture, lalu lanjut.
  4. (opsional) kembali ke garis start/finish dan berhenti.

Semua koordinat adalah koordinat DUNIA Gazebo (sama dengan lintasan_a.world).
"""
from collections import namedtuple
from dataclasses import dataclass
import math

from robot_lintasan_a import track_def as td

# ----------------------------------------------------------------------
# Geometri robot / dunia (diambil dari URDF dan lintasan_a.world)
# ----------------------------------------------------------------------
CAMERA_FWD = 0.20       # kamera 0.20 m di depan base_link (camera_joint)
CAMERA_HEIGHT = 0.22    # lensa 0.22 m dari lantai (0.10 + 0.12)
BLOCK_HALF_Y = 0.10     # balok 0.4 x 0.2 m -> setengah sisi pendek

BLOCK_GREEN_XY = td.BLOCK_GREEN
BLOCK_BLUE_XY = td.BLOCK_BLUE
SPAWN_XY = td.SPAWN[:2]
SPAWN_YAW = td.SPAWN[2]

Command = namedtuple('Command', 'v w capture')


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


# ----------------------------------------------------------------------
# Konfigurasi
# ----------------------------------------------------------------------
@dataclass
class Config:
    cruise_speed: float = 2.0        # m/s, kecepatan jelajah
    accel: float = 2.0               # m/s^2
    decel: float = 2.0               # m/s^2
    max_angular: float = 2.0         # rad/s saat jalan
    rotate_speed: float = 1.5        # rad/s saat putar di tempat
    ang_accel: float = 6.0           # rad/s^2
    lookahead_min: float = 0.5
    lookahead_gain: float = 0.8
    lookahead_max: float = 1.8
    lateral_accel: float = 1.6       # batas percepatan menyamping saat belok
    min_turn_speed: float = 0.25
    rotate_enter: float = 1.2        # rad: di atas ini putar di tempat
    rotate_exit: float = 0.45        # rad: di bawah ini lanjut jalan
    arrive_tol: float = 0.08         # m, toleransi tiba di titik berhenti
    start_delay: float = 2.0         # detik menunggu robot stabil
    capture_distance: float = 0.85   # m, jarak kamera ke sisi depan balok
    visual_wait: float = 1.5         # detik menunggu balok terdeteksi
    visual_timeout: float = 10.0     # detik maksimum perapian visual
    visual_max_travel: float = 1.2   # m, batas gerak maju/mundur visual
    visual_kw: float = 1.2
    visual_kv: float = 0.8
    settle_time: float = 0.6         # detik diam sebelum capture
    capture_timeout: float = 6.0     # detik menunggu konfirmasi capture
    finish_after_blue: bool = True   # lanjut ke garis finish setelah biru


@dataclass
class Camera:
    width: float = 640.0
    fx: float = 381.36
    fy: float = 381.36
    cx: float = 320.0
    cy: float = 240.0


@dataclass
class Waypoint:
    x: float
    y: float
    stop: str = ''          # '' = lewat saja; 'block_green'/'block_blue'/'finish'
    heading: float = 0.0    # rad, arah hadap saat berhenti


def build_route(capture_distance=0.85, finish_after_blue=True):
    """Daftar waypoint rute lintasan (berlawanan arah jarum jam).

    Koordinat jalur ada di track_def.py. Urutan berhenti mengikuti gambar:
    balok biru -> balok hijau -> garis finish. Parameter finish_after_blue
    dipertahankan namanya; artinya "lanjut ke finish setelah balok terakhir".
    """
    standoff = CAMERA_FWD + capture_distance + BLOCK_HALF_Y
    route = []
    for label, heading, pts in td.route_legs(standoff):
        if label == 'finish' and not finish_after_blue:
            break
        for x, y in pts[:-1]:
            route.append(Waypoint(x, y))
        x, y = pts[-1]
        route.append(Waypoint(x, y, label, heading))
    return route


def split_legs(route):
    """Pecah rute menjadi beberapa 'leg'; tiap leg berakhir di titik berhenti."""
    legs, current = [], []
    for wp in route:
        current.append(wp)
        if wp.stop:
            legs.append(current)
            current = []
    if current:
        current[-1].stop = 'finish'
        legs.append(current)
    return legs


# ----------------------------------------------------------------------
# Pengikut jalur (pure pursuit)
# ----------------------------------------------------------------------
class PathFollower:
    def __init__(self, pts, cfg):
        self.cfg = cfg
        self.pts = pts
        self.cum = [0.0]
        for (ax, ay), (bx, by) in zip(pts[:-1], pts[1:]):
            self.cum.append(self.cum[-1] + math.hypot(bx - ax, by - ay))
        self.total = self.cum[-1]
        self.s = 0.0
        self.seg = 0
        self.rotating = False

    def _project(self, x, y):
        best = None
        last = len(self.pts) - 2
        for i in range(self.seg, min(self.seg + 1, last) + 1):
            ax, ay = self.pts[i]
            bx, by = self.pts[i + 1]
            dx, dy = bx - ax, by - ay
            seg_len2 = dx * dx + dy * dy
            if seg_len2 < 1e-9:
                continue
            t = clamp(((x - ax) * dx + (y - ay) * dy) / seg_len2, 0.0, 1.0)
            dist = math.hypot(x - (ax + t * dx), y - (ay + t * dy))
            s = self.cum[i] + t * math.sqrt(seg_len2)
            if best is None or dist < best[0]:
                best = (dist, s, i)
        return best

    def _point_at(self, s):
        s = clamp(s, 0.0, self.total)
        for i in range(len(self.pts) - 1):
            if s <= self.cum[i + 1] or i == len(self.pts) - 2:
                seg_len = self.cum[i + 1] - self.cum[i]
                t = 0.0 if seg_len < 1e-9 else (s - self.cum[i]) / seg_len
                ax, ay = self.pts[i]
                bx, by = self.pts[i + 1]
                return ax + t * (bx - ax), ay + t * (by - ay)
        return self.pts[-1]

    def step(self, pose, v_now):
        """Kembalikan (v, w, tiba)."""
        cfg = self.cfg
        x, y, yaw = pose
        best = self._project(x, y)
        if best is not None:
            _, s, self.seg = best
            self.s = max(self.s, s)

        ex, ey = self.pts[-1]
        dist_end = math.hypot(ex - x, ey - y)
        ax, ay = self.pts[-2]
        ux, uy = ex - ax, ey - ay
        norm = math.hypot(ux, uy) or 1.0
        passed = ((ex - x) * ux + (ey - y) * uy) / norm <= 0.0
        if dist_end < cfg.arrive_tol or (passed and dist_end < 0.35):
            return 0.0, 0.0, True

        look = clamp(cfg.lookahead_min + cfg.lookahead_gain * abs(v_now),
                     cfg.lookahead_min, cfg.lookahead_max)
        gx, gy = self._point_at(min(self.s + look, self.total))
        alpha = wrap(math.atan2(gy - y, gx - x) - yaw)
        dist = math.hypot(gx - x, gy - y)

        if self.rotating:
            if abs(alpha) < cfg.rotate_exit:
                self.rotating = False
        elif abs(alpha) > cfg.rotate_enter:
            self.rotating = True
        if self.rotating:
            w = clamp(2.0 * alpha, -cfg.rotate_speed, cfg.rotate_speed)
            if abs(w) < 0.25:
                w = math.copysign(0.25, alpha)
            return 0.0, w, False

        kappa = 2.0 * math.sin(alpha) / max(dist, 0.35)
        v = cfg.cruise_speed
        if abs(kappa) > 1e-3:
            v = min(v, math.sqrt(cfg.lateral_accel / abs(kappa)))
        v = max(v, cfg.min_turn_speed)
        v *= max(0.3, math.cos(alpha))
        v_stop = math.sqrt(2.0 * 0.8 * cfg.decel * max(dist_end - 0.03, 0.0)) + 0.05
        v = min(v, v_stop)
        w = clamp(v * kappa, -cfg.max_angular, cfg.max_angular)
        return v, w, False


# ----------------------------------------------------------------------
# State machine misi
# ----------------------------------------------------------------------
class Mission:
    WAIT, DRIVE, ALIGN, VISUAL, SETTLE, CAPTURE, DONE = (
        'WAIT', 'DRIVE', 'ALIGN', 'VISUAL', 'SETTLE', 'CAPTURE', 'DONE')

    def __init__(self, cfg=None, route=None, camera=None):
        self.cfg = cfg or Config()
        self.camera = camera or Camera()
        route = route or build_route(self.cfg.capture_distance,
                                     self.cfg.finish_after_blue)
        self.legs = split_legs(route)
        self.leg_idx = -1
        self.follower = None
        self.state = self.WAIT
        self.state_t = 0.0
        self.t_last = None
        self.t_ready = None
        self.v = 0.0
        self.w = 0.0
        self.events = []
        self.captured = []
        # variabel perapian visual
        self.vis_seen = False
        self.vis_lost_t = None
        self.vis_ok_t = None
        self.vis_travel = 0.0
        self.capture_sent = False

    # ------------------------------------------------------------------
    @property
    def stop(self):
        return self.legs[self.leg_idx][-1]

    def pop_events(self):
        ev, self.events = self.events, []
        return ev

    def _log(self, msg):
        self.events.append(msg)

    def _goto(self, state, t):
        self.state = state
        self.state_t = t
        self._log(f'state -> {state}')

    def _begin_leg(self, pose, t):
        self.leg_idx += 1
        if self.leg_idx >= len(self.legs):
            self._goto(self.DONE, t)
            return
        pts = [(pose[0], pose[1])] + [(wp.x, wp.y) for wp in self.legs[self.leg_idx]]
        self.follower = PathFollower(pts, self.cfg)
        self._log(f'leg {self.leg_idx + 1}/{len(self.legs)} -> {self.stop.stop}')
        self._goto(self.DRIVE, t)

    # ------------------------------------------------------------------
    def _limit(self, v_cmd, w_cmd, dt):
        cfg = self.cfg
        lim = (cfg.decel if abs(v_cmd) < abs(self.v) else cfg.accel) * dt
        self.v += clamp(v_cmd - self.v, -lim, lim)
        alim = cfg.ang_accel * dt
        self.w += clamp(w_cmd - self.w, -alim, alim)

    def _target(self, dets, label):
        """Deteksi terbesar untuk label target (abaikan yang menempel dasar)."""
        best, best_area = None, 0.0
        for d in dets:
            if d['label'] != label:
                continue
            bottom = d['cy'] + d['h'] / 2.0
            if bottom > 0.93 * 2.0 * self.camera.cy:
                continue
            area = d['w'] * d['h']
            if area > best_area:
                best, best_area = d, area
        return best

    # ------------------------------------------------------------------
    def update(self, t, pose, dets=(), capture_done=None):
        """Panggil periodik. pose=(x, y, yaw) dunia atau None.

        capture_done: label yang baru dikonfirmasi tersimpan (atau None).
        Mengembalikan Command(v, w, capture) dengan capture = label atau ''.
        """
        cfg = self.cfg
        dt = 0.05 if self.t_last is None else clamp(t - self.t_last, 0.0, 0.2)
        self.t_last = t
        v_cmd, w_cmd, request = 0.0, 0.0, ''

        if pose is None:
            self._limit(0.0, 0.0, dt)
            return Command(self.v, self.w, '')

        if self.state == self.WAIT:
            if self.t_ready is None:
                self.t_ready = t
            if t - self.t_ready >= cfg.start_delay:
                self._begin_leg(pose, t)

        elif self.state == self.DRIVE:
            v_cmd, w_cmd, arrived = self.follower.step(pose, self.v)
            if arrived:
                v_cmd = w_cmd = 0.0
                if self.stop.stop == 'finish':
                    self._log('tiba di garis finish')
                    self._goto(self.DONE, t)
                else:
                    self._log(f'tiba di depan {self.stop.stop}')
                    self._goto(self.ALIGN, t)

        elif self.state == self.ALIGN:
            err = wrap(self.stop.heading - pose[2])
            if abs(err) < 0.04 and abs(self.w) < 0.1:
                self.vis_seen = False
                self.vis_lost_t = None
                self.vis_ok_t = None
                self.vis_travel = 0.0
                self._goto(self.VISUAL, t)
            else:
                w_cmd = clamp(2.2 * err, -cfg.rotate_speed, cfg.rotate_speed)
                if abs(err) > 0.04 and abs(w_cmd) < 0.12:
                    w_cmd = math.copysign(0.12, err)

        elif self.state == self.VISUAL:
            v_cmd, w_cmd = self._visual(t, dt, dets)

        elif self.state == self.SETTLE:
            if t - self.state_t >= cfg.settle_time and abs(self.v) < 0.01:
                self.capture_sent = False
                self._goto(self.CAPTURE, t)

        elif self.state == self.CAPTURE:
            if not self.capture_sent:
                self.capture_sent = True
                request = self.stop.stop
                self._log(f'minta capture {request}')
            elif capture_done == self.stop.stop:
                self.captured.append(self.stop.stop)
                self._log(f'capture {self.stop.stop} selesai')
                self._begin_leg(pose, t)
            elif t - self.state_t > cfg.capture_timeout:
                self._log(f'PERINGATAN: konfirmasi capture {self.stop.stop} timeout')
                self.captured.append(self.stop.stop)
                self._begin_leg(pose, t)

        self._limit(v_cmd, w_cmd, dt)
        return Command(self.v, self.w, request)

    # ------------------------------------------------------------------
    def _visual(self, t, dt, dets):
        """Rapikan posisi memakai kamera: hadapkan & dekati balok target."""
        cfg, cam = self.cfg, self.camera
        label = self.stop.stop
        tgt = self._target(dets, label)

        if tgt is None:
            if self.vis_lost_t is None:
                self.vis_lost_t = t
            limit = cfg.visual_wait if not self.vis_seen else 1.0
            self.vis_ok_t = None
            if t - self.vis_lost_t > limit:
                self._log(f'PERINGATAN: {label} tidak terdeteksi, capture tanpa perapian')
                self._goto(self.SETTLE, t)
            return 0.0, 0.0

        self.vis_seen = True
        self.vis_lost_t = None
        half_w = cam.width / 2.0
        err_x = (tgt['cx'] - half_w) / half_w
        bottom = tgt['cy'] + tgt['h'] / 2.0
        below = max(bottom - cam.cy, 1.0)
        dist = cam.fy * CAMERA_HEIGHT / below
        err_d = dist - cfg.capture_distance

        w = clamp(-cfg.visual_kw * err_x, -0.6, 0.6)
        v = clamp(cfg.visual_kv * err_d, -0.12, 0.2)
        if dist < 0.45:
            v = min(v, 0.0)
        if self.vis_travel >= cfg.visual_max_travel:
            v = 0.0
        self.vis_travel += abs(self.v) * dt

        if abs(err_x) < 0.04 and abs(err_d) < 0.04:
            if self.vis_ok_t is None:
                self.vis_ok_t = t
            elif t - self.vis_ok_t >= 0.5:
                self._log(f'{label} terkunci (jarak {dist:.2f} m)')
                self._goto(self.SETTLE, t)
        else:
            self.vis_ok_t = None

        if t - self.state_t > cfg.visual_timeout:
            self._log(f'PERINGATAN: perapian visual {label} timeout')
            self._goto(self.SETTLE, t)
        return v, w
