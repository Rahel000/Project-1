#!/usr/bin/env python3
"""Detektor warna Lintasan-A.

Kelas keluaran: ball_red, ball_green, block_green, block_blue, start_box.
Publish : /detections            (vision_msgs/Detection2DArray)
          /camera/image_annotated (sensor_msgs/Image)
Subscribe: /camera/image_raw, /camera/camera_info
"""
from collections import Counter, deque
import math

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from vision_msgs.msg import (Detection2D, Detection2DArray,
                             ObjectHypothesisWithPose)

# Rentang HSV OpenCV (H 0-179). Nilai awal, tuning sesuai Gazebo.
RED_RANGES = [((0, 100, 100), (10, 255, 255)),
              ((170, 100, 100), (179, 255, 255))]
GREEN_RANGES = [((35, 50, 50), (85, 255, 255))]
BLUE_RANGES = [((100, 150, 50), (140, 255, 255))]

# Warna gambar (BGR) untuk anotasi.
DRAW_COLORS = {
    'ball_red': (0, 0, 255),
    'ball_green': (0, 200, 0),
    'block_green': (0, 255, 255),
    'block_blue': (255, 0, 0),
    'start_box': (255, 0, 255),
}

KERNEL = np.ones((3, 3), np.uint8)


def bgr_to_imgmsg(frame, header):
    """Bangun sensor_msgs/Image langsung dari array BGR.

    Menghindari cv_bridge.cv2_to_imgmsg yang error (KeyError: 16) pada
    kombinasi versi OpenCV/NumPy di Jazzy.
    """
    msg = Image()
    msg.header = header
    msg.height = int(frame.shape[0])
    msg.width = int(frame.shape[1])
    msg.encoding = 'bgr8'
    msg.is_bigendian = 0
    msg.step = int(frame.shape[1] * 3)
    msg.data = np.ascontiguousarray(frame).tobytes()
    return msg


def make_mask(hsv, ranges):
    mask = None
    for lower, upper in ranges:
        part = cv2.inRange(hsv, np.array(lower), np.array(upper))
        mask = part if mask is None else cv2.bitwise_or(mask, part)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL)
    return mask


def contour_features(cnt):
    area = cv2.contourArea(cnt)
    perimeter = cv2.arcLength(cnt, True)
    circ = 4.0 * math.pi * area / (perimeter * perimeter) if perimeter > 0 else 0.0
    x, y, w, h = cv2.boundingRect(cnt)
    return {
        'x': x, 'y': y, 'w': w, 'h': h,
        'cx': x + w / 2.0, 'cy': y + h / 2.0,
        'area': area, 'circ': circ,
        'extent': area / float(w * h) if w * h > 0 else 0.0,
        'aspect': w / float(h) if h > 0 else 0.0,
    }


class ColorDetectorNode(Node):
    def __init__(self):
        super().__init__('color_detector_node')

        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('min_area', 60.0)
        self.declare_parameter('start_box_min_area', 3000.0)
        self.declare_parameter('start_box_min_extent', 0.85)
        self.declare_parameter('round_circularity', 0.80)
        self.declare_parameter('use_horizon_rule', True)
        self.declare_parameter('horizon_margin_px', 5.0)
        self.declare_parameter('ignore_self_body', True)
        self.declare_parameter('confirm_frames', 3)
        self.declare_parameter('show_window', False)  # tampilan kini di RViz

        self.min_area = self.get_parameter('min_area').value
        self.box_min_area = self.get_parameter('start_box_min_area').value
        self.box_min_extent = self.get_parameter('start_box_min_extent').value
        self.round_circ = self.get_parameter('round_circularity').value
        self.use_horizon = self.get_parameter('use_horizon_rule').value
        self.horizon_margin = self.get_parameter('horizon_margin_px').value
        self.ignore_self = self.get_parameter('ignore_self_body').value
        self.confirm_frames = int(self.get_parameter('confirm_frames').value)
        self.show_window = self.get_parameter('show_window').value

        self.bridge = CvBridge()
        self.cy_principal = None  # baris horizon (cy dari camera_info)
        self.fy = None
        self.tracks = []
        self.next_id = 0

        image_topic = self.get_parameter('image_topic').value
        self.create_subscription(Image, image_topic, self.image_callback,
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/camera_info',
                                 self.camera_info_callback, 10)
        self.det_pub = self.create_publisher(Detection2DArray, '/detections', 10)
        self.img_pub = self.create_publisher(Image, '/camera/image_annotated', 10)
        self.get_logger().info('Color Detector aktif: publish /detections')

    # ------------------------------------------------------------------
    def camera_info_callback(self, msg):
        if msg.k[5] > 0:
            self.cy_principal = float(msg.k[5])
        if msg.k[4] > 0:
            self.fy = float(msg.k[4])

    # ------------------------------------------------------------------
    def classify(self, color, f, truncated, horizon_y):
        """Tentukan kelas dari warna + geometri.

        Aturan horizon memakai TEPI BAWAH objek: kalau seluruh objek (tepi
        bawahnya) lebih tinggi dari kamera, objek itu melayang, jadi bola.
        Benda di lantai (balok, kotak start) tepi bawahnya selalu di bawah
        horizon, setinggi apa pun benda itu. Di bawah horizon, bentuk yang
        menentukan.
        """
        bottom = f['y'] + f['h']
        above = self.use_horizon and (bottom < horizon_y - self.horizon_margin)
        is_round = f['circ'] >= self.round_circ and 0.7 <= f['aspect'] <= 1.43

        if color == 'blue':
            return 'block_blue'
        if color == 'green':
            # Terpotong tepi gambar: bentuk tidak bisa dipercaya, anggap bola
            # (aman untuk penghindaran).
            if above or is_round or truncated:
                return 'ball_green'
            return 'block_green'
        # merah: kotak start = besar, tidak bulat, dan padat (mengisi persegi
        # panjangnya). Bola yang berjejer menyatu berbentuk memanjang dan
        # berlubang, sehingga extent-nya rendah.
        if above:
            return 'ball_red'
        solid = f['extent'] >= self.box_min_extent
        if (not is_round) and solid and f['area'] >= self.box_min_area:
            return 'start_box'
        return 'ball_red'

    def analyze(self, frame, horizon_y):
        """Mengembalikan daftar objek mentah (belum dikonfirmasi antar-frame)."""
        h, w = frame.shape[:2]
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        masks = (('red', RED_RANGES), ('green', GREEN_RANGES), ('blue', BLUE_RANGES))
        found = []
        for color, ranges in masks:
            mask = make_mask(hsv, ranges)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                           cv2.CHAIN_APPROX_SIMPLE)
            for cnt in contours:
                if cv2.contourArea(cnt) < self.min_area:
                    continue
                f = contour_features(cnt)
                touches_bottom = f['y'] + f['h'] >= h - 2
                # Badan robot sendiri (biru) kadang tampak sebagai pita lebar
                # di tepi bawah gambar.
                if self.ignore_self and touches_bottom and f['w'] >= 0.7 * w:
                    continue
                truncated = (f['x'] <= 1 or f['x'] + f['w'] >= w - 1
                             or touches_bottom)
                f['color'] = color
                f['label'] = self.classify(color, f, truncated, horizon_y)
                found.append(f)
        return found

    # ------------------------------------------------------------------
    def update_tracks(self, dets):
        """Konfirmasi antar-frame: label dipakai jika konsisten beberapa frame."""
        for t in self.tracks:
            t['seen'] = False
        for d in dets:
            best, best_dist = None, 70.0
            for t in self.tracks:
                if t['color'] != d['color'] or t['seen']:
                    continue
                dist = math.hypot(t['cx'] - d['cx'], t['cy'] - d['cy'])
                if dist < best_dist:
                    best, best_dist = t, dist
            if best is None:
                best = {'id': self.next_id, 'color': d['color'],
                        'hist': deque(maxlen=5), 'miss': 0}
                self.next_id += 1
                self.tracks.append(best)
            best['cx'], best['cy'] = d['cx'], d['cy']
            best['seen'] = True
            best['miss'] = 0
            best['hist'].append(d['label'])
            d['track'] = best
        for t in self.tracks:
            if not t['seen']:
                t['miss'] += 1
        self.tracks = [t for t in self.tracks if t['miss'] <= 3]

        confirmed = []
        for d in dets:
            hist = d['track']['hist']
            label, votes = Counter(hist).most_common(1)[0]
            if votes >= self.confirm_frames:
                d['label'] = label
                d['score'] = votes / float(len(hist))
                d['id'] = d['track']['id']
                confirmed.append(d)
        return confirmed

    # ------------------------------------------------------------------
    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'Gagal mengkonversi gambar: {e}')
            return

        h, w = frame.shape[:2]
        horizon_y = self.cy_principal if self.cy_principal is not None else h / 2.0

        dets = self.analyze(frame, horizon_y)
        confirmed = self.update_tracks(dets)

        arr = Detection2DArray()
        arr.header = msg.header
        for d in confirmed:
            det = Detection2D()
            det.header = msg.header
            det.id = str(d['id'])
            det.bbox.center.position.x = float(d['cx'])
            det.bbox.center.position.y = float(d['cy'])
            det.bbox.size_x = float(d['w'])
            det.bbox.size_y = float(d['h'])
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = d['label']
            hyp.hypothesis.score = float(d['score'])
            det.results.append(hyp)
            arr.detections.append(det)
        self.det_pub.publish(arr)

        # Anotasi
        vis = frame.copy()
        cv2.line(vis, (0, int(horizon_y)), (w, int(horizon_y)), (200, 200, 200), 1)
        for d in confirmed:
            color = DRAW_COLORS[d['label']]
            cv2.rectangle(vis, (d['x'], d['y']),
                          (d['x'] + d['w'], d['y'] + d['h']), color, 2)
            text = d['label']
            below = d['y'] + d['h'] - horizon_y
            if self.fy and below >= 1.0:
                # Jarak kasar ke titik sentuh lantai (kamera 0.22 m dari lantai).
                text += f' {self.fy * 0.22 / below:.1f}m'
            cv2.putText(vis, text, (d['x'], max(d['y'] - 6, 12)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
        self.img_pub.publish(bgr_to_imgmsg(vis, msg.header))

        if self.show_window:
            try:
                cv2.imshow('Kamera Robot - Deteksi Warna', vis)
                cv2.waitKey(1)
            except cv2.error:
                self.show_window = False
                self.get_logger().warn('Jendela OpenCV tidak tersedia, dimatikan.')


def main(args=None):
    rclpy.init(args=args)
    node = ColorDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()