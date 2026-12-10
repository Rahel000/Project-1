#!/usr/bin/env python3
"""Tampilan RViz Lintasan-A: bola, balok, rencana jalur lokal, jejak, deteksi.

Posisi robot diambil dari pose dunia yang dipakai mission_node (/robot_pose,
asalnya ground truth Gazebo), lalu TF world->odom dikoreksi supaya model robot
di RViz selalu sama dengan robot di Gazebo, walau /odom drift.
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray
from vision_msgs.msg import Detection2DArray

from robot_lintasan_a import track_def as td
from robot_lintasan_a import viz_logic as vl
from robot_lintasan_a.mission_logic import Camera

FRAME = 'world'
TRAIL_MAX = 4000
TRAIL_MIN_STEP = 0.03
PLAN_HORIZON = 3.0     # m, panjang rencana jalur yang ditampilkan
PLAN_REACHED = 1.0     # m, waypoint dianggap terlewati


def quat_from_yaw(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class RvizVisualizer(Node):
    def __init__(self):
        super().__init__('rviz_visualizer')
        dyn = ParameterDescriptor(dynamic_typing=True)
        self.declare_parameter('spawn_x', vl.SPAWN_XY[0], dyn)
        self.declare_parameter('spawn_y', vl.SPAWN_XY[1], dyn)
        self.declare_parameter('spawn_yaw', 0.0, dyn)
        self.declare_parameter('capture_distance', 0.85, dyn)
        self.declare_parameter('finish_after_blue', True, dyn)

        self.spawn = (float(self.get_parameter('spawn_x').value),
                      float(self.get_parameter('spawn_y').value),
                      float(self.get_parameter('spawn_yaw').value))
        cap = float(self.get_parameter('capture_distance').value)
        finish = bool(self.get_parameter('finish_after_blue').value)
        world_file = os.path.join(get_package_share_directory('robot_lintasan_a'),
                                  'worlds', 'lintasan_a.world')
        self.world_items = vl.parse_world(world_file)
        self.route_pts, _ = vl.route_points(self.spawn, cap, finish)
        self.route_idx = 1          # waypoint berikutnya yang dituju robot

        self.odom = None            # pose /odom (frame odom): x, y, yaw
        self.pose = None            # pose dunia terbaik
        self.pose_t = -1e9          # kapan /robot_pose terakhir datang
        self.camera = Camera()
        self.got_info = False
        self.trail = Path()
        self.trail.header.frame_id = FRAME
        self.last_xy = None

        self.arena_pub = self.create_publisher(MarkerArray, '/viz/arena', 10)
        self.route_pub = self.create_publisher(Path, '/viz/route', 10)
        self.trail_pub = self.create_publisher(Path, '/viz/trail', 10)
        self.det_pub = self.create_publisher(MarkerArray, '/viz/detections', 10)
        self.tf_pub = TransformBroadcaster(self)

        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(PoseStamped, '/robot_pose', self.pose_callback, 10)
        self.create_subscription(Detection2DArray, '/detections',
                                 self.det_callback, 10)
        self.create_subscription(CameraInfo, '/camera/camera_info',
                                 self.info_callback, 10)
        self.create_timer(1.0, self.publish_static)
        self.create_timer(0.02, self.publish_tf)
        self.create_timer(0.1, self.publish_plan)
        self.publish_static()

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    # ------------------------------------------------------------------
    def odom_callback(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.odom = (p.x, p.y, vl.yaw_from_quaternion(q.x, q.y, q.z, q.w))
        if self.now() - self.pose_t > 1.0:      # tidak ada pose Gazebo
            self.set_pose(vl.relative_to_world(self.spawn, *self.odom),
                          msg.header.stamp)

    def pose_callback(self, msg):
        q = msg.pose.orientation
        self.pose_t = self.now()
        self.set_pose((msg.pose.position.x, msg.pose.position.y,
                       vl.yaw_from_quaternion(q.x, q.y, q.z, q.w)),
                      msg.header.stamp)

    def set_pose(self, pose, stamp):
        self.pose = pose
        x, y, _ = pose
        if self.last_xy and math.hypot(x - self.last_xy[0],
                                       y - self.last_xy[1]) < TRAIL_MIN_STEP:
            return
        ps = PoseStamped()
        ps.header.frame_id, ps.header.stamp = FRAME, stamp
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = x, y, 0.05
        ps.pose.orientation.w = 1.0
        self.trail.poses.append(ps)
        del self.trail.poses[:-TRAIL_MAX]
        self.last_xy = (x, y)
        self.trail.header.stamp = stamp
        self.trail_pub.publish(self.trail)

    def info_callback(self, msg):
        if self.got_info or msg.k[0] <= 0.0:
            return
        c = self.camera
        c.width, c.fx, c.fy = float(msg.width), float(msg.k[0]), float(msg.k[4])
        c.cx, c.cy = float(msg.k[2]), float(msg.k[5])
        self.got_info = True

    # ------------------------------------------------------------------
    def publish_tf(self):
        """world->odom = pose_dunia * invers(pose_odom)."""
        if self.odom is None or self.pose is None:
            wx, wy, wyaw = self.spawn
            ox = oy = oyaw = 0.0
        else:
            wx, wy, wyaw = self.pose
            ox, oy, oyaw = self.odom
        th = wyaw - oyaw
        c, s = math.cos(th), math.sin(th)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = FRAME, 'odom'
        t.transform.translation.x = wx - (c * ox - s * oy)
        t.transform.translation.y = wy - (s * ox + c * oy)
        (t.transform.rotation.x, t.transform.rotation.y,
         t.transform.rotation.z, t.transform.rotation.w) = quat_from_yaw(th)
        self.tf_pub.sendTransform(t)

    # ------------------------------------------------------------------
    def marker(self, ns, mid, mtype, x, y, z, yaw, scale, rgba, life=0.0):
        m = Marker()
        m.header.frame_id = FRAME
        m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
        (m.pose.orientation.x, m.pose.orientation.y,
         m.pose.orientation.z, m.pose.orientation.w) = quat_from_yaw(yaw)
        m.scale.x, m.scale.y, m.scale.z = scale
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        m.lifetime.nanosec = int(life * 1e9)
        return m

    def line_marker(self, ns, mid, pts, width, rgba):
        m = Marker()
        m.header.frame_id = FRAME
        m.ns, m.id, m.type, m.action = ns, mid, Marker.LINE_STRIP, Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = width
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        for x, y in pts:
            p = Point()
            p.x, p.y, p.z = float(x), float(y), 0.01
            m.points.append(p)
        return m

    def publish_static(self):
        arr = MarkerArray()
        # Lantai putih 30 x 30, bingkai map, dan garis jalur (seperti gambar).
        h = td.MAP_SIZE / 2.0
        arr.markers.append(self.marker(
            'lantai', 0, Marker.CUBE, 0.0, 0.0, -0.01, 0.0,
            (td.MAP_SIZE, td.MAP_SIZE, 0.01), (0.96, 0.96, 0.96, 1.0)))
        arr.markers.append(self.line_marker(
            'bingkai', 1, [(-h, -h), (h, -h), (h, h), (-h, h), (-h, -h)],
            0.12, (0.0, 0.0, 0.0, 1.0)))
        for i, it in enumerate(self.world_items):
            r, g, b = it['rgb']
            sx, sy, sz = it['size']
            if it['kind'] == 'ball':
                arr.markers.append(self.marker(
                    'bola', i, Marker.SPHERE, it['x'], it['y'], sz / 2.0, 0.0,
                    (sx, sy, sz), (r, g, b, 1.0)))
            else:
                z = it['z'] if it['kind'] == 'block' else sz / 2.0
                arr.markers.append(self.marker(
                    'objek', i, Marker.CUBE, it['x'], it['y'], z, it['yaw'],
                    (sx, sy, sz), (r, g, b, 1.0)))
        self.arena_pub.publish(arr)

        if self.trail.poses:
            self.trail_pub.publish(self.trail)

    def publish_plan(self):
        """Rencana jalur lokal: dari robot ke waypoint berikutnya (maks ~3 m).

        Hanya potongan di depan robot yang digambar, bukan seluruh rute, dan
        bertambah/berpindah sambil robot maju.
        """
        if self.pose is None:
            return
        x, y, _ = self.pose
        pts = self.route_pts
        while (self.route_idx < len(pts) - 1 and
               math.hypot(pts[self.route_idx][0] - x,
                          pts[self.route_idx][1] - y) < PLAN_REACHED):
            self.route_idx += 1
        plan = [(x, y)]
        total = 0.0
        for px, py in pts[self.route_idx:]:
            seg = math.hypot(px - plan[-1][0], py - plan[-1][1])
            if total + seg >= PLAN_HORIZON and seg > 1e-6:
                k = (PLAN_HORIZON - total) / seg        # potong di batas
                px = plan[-1][0] + k * (px - plan[-1][0])
                py = plan[-1][1] + k * (py - plan[-1][1])
                seg = PLAN_HORIZON - total
            total += seg
            plan.append((px, py))
            if total >= PLAN_HORIZON - 1e-9:
                break
        path = Path()
        path.header.frame_id = FRAME
        path.header.stamp = self.get_clock().now().to_msg()
        for px, py in plan if len(plan) > 1 and total > 0.05 else []:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = px, py
            ps.pose.position.z = 0.03
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.route_pub.publish(path)

    def det_callback(self, msg):
        arr = MarkerArray()
        clear = Marker()
        clear.header.frame_id = FRAME
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        if self.pose is not None:
            for i, d in enumerate(msg.detections):
                if not d.results:
                    continue
                label = d.results[0].hypothesis.class_id
                det = {'label': label,
                       'cx': float(d.bbox.center.position.x),
                       'cy': float(d.bbox.center.position.y),
                       'w': float(d.bbox.size_x), 'h': float(d.bbox.size_y)}
                hit = vl.detection_to_world(det, self.pose, self.camera)
                if hit is None:
                    continue
                size = vl.DET_SIZE.get(label, (0.3, 0.3, 0.3))
                r, g, b = vl.DET_RGB.get(label, (1.0, 1.0, 1.0))
                arr.markers.append(self.marker(
                    'deteksi', i,
                    Marker.SPHERE if label.startswith('ball') else Marker.CUBE,
                    hit[0], hit[1], size[2] / 2.0 + 0.02, 0.0,
                    size, (r, g, b, 0.55), 0.6))
        self.det_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = RvizVisualizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()