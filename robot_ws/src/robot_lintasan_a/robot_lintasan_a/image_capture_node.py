#!/usr/bin/env python3
"""Capture balok (block_green, block_blue) ke ~/captured_blocks.

Hasil capture juga ditampilkan di RViz lewat /capture/summary (gambar
gabungan balok hijau | balok biru, "belum tertangkap" sebelum difoto).

Dua mode, bisa dipakai bersamaan:
  * Diminta (dipakai misi otomatis): mission_node mengirim nama kelas ke
    /capture_request saat robot sudah berhenti di depan balok. Node ini
    menyimpan gambar asli + gambar beranotasi, lalu membalas di
    /capture_done dengan format "kelas|status|path".
  * Sambil jalan (parameter auto_trigger): dipicu oleh /detections saat balok
    sudah dekat dan di tengah gambar. Satu foto per kelas.
"""
from collections import defaultdict, deque
import math
import os

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Header, String
from vision_msgs.msg import Detection2DArray

from robot_lintasan_a.color_detector_node import bgr_to_imgmsg

TARGETS = ('block_green', 'block_blue')
LABEL_COLORS = {'block_green': (0, 255, 255), 'block_blue': (255, 0, 0)}
TITLES = {'block_green': 'Balok hijau', 'block_blue': 'Balok biru'}
TILE_W, TILE_H, HEAD_H = 320, 240, 28


def make_summary(shots):
    """Gambar gabungan (hijau | biru). shots: label -> frame beranotasi atau None."""
    tiles = []
    for label in TARGETS:
        tile = np.full((HEAD_H + TILE_H, TILE_W, 3), 40, np.uint8)
        frame = shots.get(label)
        if frame is not None:
            tile[HEAD_H:] = cv2.resize(frame, (TILE_W, TILE_H))
            head, color = f'{TITLES[label]}: TERCAPTURE', (80, 220, 80)
        else:
            head, color = f'{TITLES[label]}: belum tertangkap', (200, 200, 200)
            cv2.putText(tile, 'belum tertangkap', (62, HEAD_H + TILE_H // 2),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (150, 150, 150), 1)
        cv2.putText(tile, head, (6, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
        tiles.append(tile)
        tiles.append(np.full((HEAD_H + TILE_H, 2, 3), 90, np.uint8))
    return np.hstack(tiles[:-1])


def stamp_to_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class ImageCaptureNode(Node):
    def __init__(self):
        super().__init__('image_capture_node')

        self.declare_parameter('save_dir', '~/captured_blocks')
        self.declare_parameter('auto_trigger', True)
        self.declare_parameter('request_timeout_s', 2.0)
        self.declare_parameter('trigger_bottom_frac', 0.70)
        self.declare_parameter('center_tol_frac', 0.30)
        self.declare_parameter('cooldown_s', 5.0)
        self.declare_parameter('max_per_class', 1)
        self.declare_parameter('spawn_x', -6.6577)
        self.declare_parameter('spawn_y', -2.5705)
        self.declare_parameter('spawn_yaw', 0.0)

        self.trigger_bottom = self.get_parameter('trigger_bottom_frac').value
        self.center_tol = self.get_parameter('center_tol_frac').value
        self.cooldown = self.get_parameter('cooldown_s').value
        self.max_per_class = int(self.get_parameter('max_per_class').value)
        self.spawn_x = self.get_parameter('spawn_x').value
        self.spawn_y = self.get_parameter('spawn_y').value
        self.spawn_yaw = self.get_parameter('spawn_yaw').value

        self.auto_trigger = bool(self.get_parameter('auto_trigger').value)
        self.request_timeout = float(self.get_parameter('request_timeout_s').value)

        self.save_dir = os.path.expanduser(self.get_parameter('save_dir').value)
        os.makedirs(self.save_dir, exist_ok=True)

        self.bridge = CvBridge()
        self.frames = deque(maxlen=15)   # (stamp_ns, frame)
        self.odom_xy = (0.0, 0.0)
        self.counts = defaultdict(int)
        self.last_time = {}
        self.pending = None      # (label, waktu permintaan)
        self.latest = {}         # label -> (waktu, frame, deteksi terbaru)
        self.shots = {}          # label -> frame beranotasi hasil capture

        self.create_subscription(Image, '/camera/image_raw', self.image_callback,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(Detection2DArray, '/detections',
                                 self.detections_callback, 10)
        self.create_subscription(String, '/capture_request',
                                 self.request_callback, 10)
        self.done_pub = self.create_publisher(String, '/capture_done', 10)
        self.summary_pub = self.create_publisher(Image, '/capture/summary', 10)
        self.create_timer(0.1, self.request_timer)
        # Dikirim ulang terus supaya panel RViz yang baru dibuka langsung terisi.
        self.create_timer(0.5, self.publish_summary)
        mode = 'sambil jalan + diminta' if self.auto_trigger else 'hanya diminta'
        self.get_logger().info(
            f'Image Capture aktif ({mode}), simpan ke {self.save_dir}')

    # ------------------------------------------------------------------
    def odom_callback(self, msg):
        p = msg.pose.pose.position
        self.odom_xy = (p.x, p.y)

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'Gagal mengkonversi gambar: {e}')
            return
        self.frames.append((stamp_to_ns(msg.header.stamp), frame))

    def frame_for(self, stamp_ns):
        """Ambil frame dengan stamp yang sama dengan deteksi (atau terdekat)."""
        return min(self.frames, key=lambda item: abs(item[0] - stamp_ns))[1]

    def world_xy(self):
        ox, oy = self.odom_xy
        c, s = math.cos(self.spawn_yaw), math.sin(self.spawn_yaw)
        return (self.spawn_x + c * ox - s * oy,
                self.spawn_y + s * ox + c * oy)

    # ------------------------------------------------------------------
    def detections_callback(self, msg):
        if not self.frames:
            return
        frame = self.frame_for(stamp_to_ns(msg.header.stamp))
        h, w = frame.shape[:2]
        now = self.get_clock().now().nanoseconds / 1e9

        best = {}
        for det in msg.detections:
            if not det.results:
                continue
            label = det.results[0].hypothesis.class_id
            if label not in TARGETS:
                continue
            area = det.bbox.size_x * det.bbox.size_y
            if label not in best or area > best[label][0]:
                best[label] = (area, det)
        for label, (_, det) in best.items():
            self.latest[label] = (now, frame, det)

        if self.pending is not None:
            label, t_req = self.pending
            if label in self.latest and self.latest[label][0] >= t_req:
                _, frame_l, det_l = self.latest[label]
                self.finish_request(label, frame_l, det_l, now, 'ok')

        if not self.auto_trigger:
            return
        for det in msg.detections:
            if not det.results:
                continue
            label = det.results[0].hypothesis.class_id
            if label not in TARGETS:
                continue
            cx = det.bbox.center.position.x
            cy = det.bbox.center.position.y
            bottom = cy + det.bbox.size_y / 2.0

            centered = abs(cx - w / 2.0) <= self.center_tol * w
            close = bottom >= self.trigger_bottom * h
            if not (centered and close):
                continue
            if self.max_per_class > 0 and self.counts[label] >= self.max_per_class:
                continue
            if now - self.last_time.get(label, -1e9) < self.cooldown:
                continue
            self.save(label, frame, det, now)

    # ------------------------------------------------------------------
    def request_callback(self, msg):
        label = msg.data.strip()
        if label not in TARGETS:
            self.get_logger().warn(f'Permintaan capture tidak dikenal: {label!r}')
            return
        if self.pending is not None and self.pending[0] == label:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        self.pending = (label, now)
        self.get_logger().info(f'Permintaan capture {label} diterima')

    def request_timer(self):
        if self.pending is None:
            return
        label, t_req = self.pending
        now = self.get_clock().now().nanoseconds / 1e9
        if now - t_req < self.request_timeout:
            return
        self.get_logger().warn(
            f'{label} tidak terdeteksi saat capture, menyimpan frame terakhir apa adanya')
        if self.frames:
            self.finish_request(label, self.frames[-1][1], None, now, 'nodet')
        else:
            self.pending = None
            self.done_pub.publish(String(data=f'{label}|noframe|'))

    def finish_request(self, label, frame, det, now, status):
        path = self.save(label, frame, det, now, tag='STOP')
        self.pending = None
        self.done_pub.publish(String(data=f'{label}|{status}|{path}'))

    def publish_summary(self):
        img = bgr_to_imgmsg(make_summary(self.shots), Header())
        img.header.stamp = self.get_clock().now().to_msg()
        img.header.frame_id = 'camera_link_optical'
        self.summary_pub.publish(img)

    def save(self, label, frame, det, now, tag='ON-THE-MOVE'):
        self.counts[label] += 1
        self.last_time[label] = now
        n = self.counts[label]
        base = os.path.join(self.save_dir, f'{label}_{n:02d}_t{now:.1f}')

        cv2.imwrite(base + '.jpg', frame)

        vis = frame.copy()
        color = LABEL_COLORS.get(label, (255, 255, 255))
        if det is not None:
            cx = det.bbox.center.position.x
            cy = det.bbox.center.position.y
            sx, sy = det.bbox.size_x, det.bbox.size_y
            p1 = (int(cx - sx / 2), int(cy - sy / 2))
            p2 = (int(cx + sx / 2), int(cy + sy / 2))
            cv2.rectangle(vis, p1, p2, color, 2)
            cv2.putText(vis, label, (p1[0], max(p1[1] - 6, 12)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
        cv2.imwrite(base + '_annotated.jpg', vis)
        self.shots[label] = vis
        self.publish_summary()

        wx, wy = self.world_xy()
        self.get_logger().info(
            f'[{tag}] {label} #{n} tersimpan, posisi dunia ({wx:.2f}, {wy:.2f}) '
            f'-> {base}.jpg')
        return base + '.jpg'


def main(args=None):
    rclpy.init(args=args)
    node = ImageCaptureNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
