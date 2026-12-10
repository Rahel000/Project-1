#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray


class TrackPublisher(Node):
    def __init__(self):
        super().__init__('track_publisher')
        self.path_pub = self.create_publisher(Path, '/lintasan_a/path', 10)
        self.timer = self.create_timer(1.0, self.publish_track)

    def publish_track(self):
        path_msg = Path()
        path_msg.header.frame_id = 'map'
        path_msg.header.stamp = self.get_clock().now().to_msg()

        waypoints = [
            (0.0, -5.0),
            (-3.0, -4.5),
            (-5.0, -2.0),
            (-5.0, 1.0),
            (-3.0, 4.0),
            (0.0, 4.5),
            (2.0, 3.0),
            (1.0, 0.0),
            (0.0, -5.0)
        ]

        for x, y in waypoints:
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.position.z = 0.01
            path_msg.poses.append(pose)

        self.path_pub.publish(path_msg)


def main(args=None):
    rclpy.init(args=args)
    node = TrackPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
