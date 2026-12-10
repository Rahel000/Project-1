#!/usr/bin/env python3
"""Node misi otonom Lintasan-A.

Robot langsung jalan sendiri begitu launch dijalankan:
  rute lintasan -> berhenti di balok hijau + capture -> lanjut ->
  berhenti di balok biru + capture -> (opsional) kembali ke garis finish.

Subscribe : /ground_truth_odom (pose dunia dari Gazebo, dipakai kalau ada)
            /odom              (odometri roda, cadangan)
            /detections        (dari color_detector)
            /camera/camera_info
            /capture_done      (konfirmasi dari image_capture_node)
Publish   : /cmd_vel           (geometry_msgs/Twist)
            /capture_request   (std_msgs/String, nama kelas balok)
            /mission_state     (std_msgs/String, status misi untuk RViz)
            /robot_pose        (geometry_msgs/PoseStamped, pose dunia untuk RViz)

Logika ada di mission_logic.py.
"""
from dataclasses import fields
import math

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray

from robot_lintasan_a.mission_logic import Config, Mission, SPAWN_XY, wrap


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MissionNode(Node):
    def __init__(self):
        super().__init__('mission_node')

        dyn = ParameterDescriptor(dynamic_typing=True)
        cfg = Config()
        for f in fields(Config):
            default = getattr(cfg, f.name)
            self.declare_parameter(f.name, default, dyn)
            setattr(cfg, f.name, type(default)(self.get_parameter(f.name).value))
        self.declare_parameter('autostart', True, dyn)
        self.declare_parameter('spawn_x', SPAWN_XY[0], dyn)
        self.declare_parameter('spawn_y', SPAWN_XY[1], dyn)
        self.declare_parameter('spawn_yaw', 0.0, dyn)
        self.autostart = bool(self.get_parameter('autostart').value)
        self.spawn_x = float(self.get_parameter('spawn_x').value)
        self.spawn_y = float(self.get_parameter('spawn_y').value)
        self.spawn_yaw = float(self.get_parameter('spawn_yaw').value)

        self.mission = Mission(cfg)

        self.odom_pose, self.odom_t = None, -1e9
        self.gt_pose, self.gt_t, self.gt_mode = None, -1e9, None
        self.pose_source = ''
        self.dets, self.dets_t = [], -1e9
        self.capture_done = None
        self.got_info = False

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.req_pub = self.create_publisher(String, '/capture_request', 10)
        self.state_pub = self.create_publisher(String, '/mission_state', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/robot_pose', 10)
        self.state_tick = 0
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(Odometry, '/ground_truth_odom', self.gt_callback, 10)
        self.create_subscription(Detection2DArray, '/detections',
                                 self.det_callback, 10)
        self.create_subscription(CameraInfo, '/camera/camera_info',
                                 self.info_callback, 10)
        self.create_subscription(String, '/capture_done', self.done_callback, 10)
        self.create_timer(0.05, self.tick)

        state = 'AKTIF' if self.autostart else 'NONAKTIF (autostart:=false)'
        self.get_logger().info(
            f'Mission node {state}: cruise {cfg.cruise_speed:.2f} m/s, '
            f'menunggu pose robot...')

    # ------------------------------------------------------------------
    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def relative_to_world(self, msg):
        p = msg.pose.pose.position
        c, s = math.cos(self.spawn_yaw), math.sin(self.spawn_yaw)
        return (self.spawn_x + c * p.x - s * p.y,
                self.spawn_y + s * p.x + c * p.y,
                wrap(self.spawn_yaw + yaw_of(msg.pose.pose.orientation)))

    def odom_callback(self, msg):
        self.odom_pose = self.relative_to_world(msg)
        self.odom_t = self.now()

    def gt_callback(self, msg):
        p = msg.pose.pose.position
        if self.gt_mode is None:
            if math.hypot(p.x - self.spawn_x, p.y - self.spawn_y) < 0.6:
                self.gt_mode = 'world'
            elif math.hypot(p.x, p.y) < 0.6:
                self.gt_mode = 'relative'
            else:
                self.gt_mode = 'invalid'
            self.get_logger().info(f'/ground_truth_odom terbaca sebagai: {self.gt_mode}')
        if self.gt_mode == 'invalid':
            return
        if self.gt_mode == 'world':
            self.gt_pose = (p.x, p.y, yaw_of(msg.pose.pose.orientation))
        else:
            self.gt_pose = self.relative_to_world(msg)
        self.gt_t = self.now()

    def current_pose(self, now):
        if self.gt_pose is not None and now - self.gt_t < 0.5:
            return self.gt_pose, 'ground-truth Gazebo'
        if self.odom_pose is not None and now - self.odom_t < 1.0:
            return self.odom_pose, 'odometri roda (/odom)'
        return None, ''

    def det_callback(self, msg):
        dets = []
        for d in msg.detections:
            if not d.results:
                continue
            dets.append({'label': d.results[0].hypothesis.class_id,
                         'cx': float(d.bbox.center.position.x),
                         'cy': float(d.bbox.center.position.y),
                         'w': float(d.bbox.size_x),
                         'h': float(d.bbox.size_y)})
        self.dets, self.dets_t = dets, self.now()

    def info_callback(self, msg):
        if self.got_info or msg.k[0] <= 0.0:
            return
        cam = self.mission.camera
        cam.width = float(msg.width)
        cam.fx, cam.fy = float(msg.k[0]), float(msg.k[4])
        cam.cx, cam.cy = float(msg.k[2]), float(msg.k[5])
        self.got_info = True
        self.get_logger().info(
            f'Kamera: {msg.width}x{msg.height}, fx={cam.fx:.1f}, cy={cam.cy:.1f}')

    def done_callback(self, msg):
        self.capture_done = msg.data.split('|')[0]

    # ------------------------------------------------------------------
    def tick(self):
        if not self.autostart:
            return
        now = self.now()
        pose, source = self.current_pose(now)
        if source != self.pose_source:
            self.pose_source = source
            if source:
                self.get_logger().info(f'Sumber pose: {source}')
            elif self.mission.state != Mission.WAIT:
                self.get_logger().warn('Pose robot hilang, robot berhenti.')
        if pose is not None:        # pose dunia yang sama dipakai RViz
            ps = PoseStamped()
            ps.header.frame_id = 'world'
            ps.header.stamp = self.get_clock().now().to_msg()
            ps.pose.position.x, ps.pose.position.y = pose[0], pose[1]
            ps.pose.orientation.z = math.sin(pose[2] / 2.0)
            ps.pose.orientation.w = math.cos(pose[2] / 2.0)
            self.pose_pub.publish(ps)
        dets = self.dets if now - self.dets_t < 0.35 else []
        done, self.capture_done = self.capture_done, None

        cmd = self.mission.update(now, pose, dets, done)

        twist = Twist()
        twist.linear.x = float(cmd.v)
        twist.angular.z = float(cmd.w)
        self.cmd_pub.publish(twist)
        if cmd.capture:
            self.req_pub.publish(String(data=cmd.capture))
        self.state_tick += 1
        if self.state_tick % 4 == 0:
            self.state_pub.publish(String(data=self.status_text(cmd.v)))
        for ev in self.mission.pop_events():
            if ev.startswith('state ->'):
                self.get_logger().debug(ev)
            elif ev.startswith('PERINGATAN'):
                self.get_logger().warn(ev)
            else:
                self.get_logger().info(ev)

    def status_text(self, v):
        m = self.mission
        text = f'{m.state}  v={v:.2f} m/s'
        if 0 <= m.leg_idx < len(m.legs):
            text = (f'{m.state}  leg {m.leg_idx + 1}/{len(m.legs)} -> '
                    f'{m.stop.stop}  v={v:.2f} m/s')
        return text

    def stop_robot(self):
        try:
            self.cmd_pub.publish(Twist())
        except Exception:  # noqa: BLE001
            pass


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()