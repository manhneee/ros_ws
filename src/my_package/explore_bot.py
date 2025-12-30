#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid, Odometry
from geometry_msgs.msg import TwistStamped


class ReactiveExplorer(Node):

    def __init__(self):
        super().__init__('reactive_explorer')

        self.scan = None
        self.map = None
        self.pose = None

        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)

        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.control_loop)

        # Parameters
        self.front_thresh = 0.8
        self.side_thresh = 0.6
        self.forward_speed = 0.2
        self.turn_speed = 0.6
        self.wall_follow_speed = 0.15

        # State
        self.state = "FORWARD"
        self.state_count = 0

    # ================= CALLBACKS =================

    def scan_cb(self, msg):
        self.scan = msg

    def map_cb(self, msg):
        self.map = msg

    def odom_cb(self, msg):
        self.pose = msg.pose.pose

    # ================= HELPERS =================

    def publish(self, lin, ang):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = lin
        msg.twist.angular.z = ang
        self.cmd_pub.publish(msg)

    def yaw(self):
        q = self.pose.orientation
        siny = 2 * (q.w * q.z + q.x * q.y)
        cosy = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny, cosy)

    def get_sector_min(self, a0, a1):
        if not self.scan:
            return float('inf')

        angle = self.scan.angle_min
        inc = self.scan.angle_increment
        vals = []

        for r in self.scan.ranges:
            if a0 <= angle <= a1 and math.isfinite(r):
                vals.append(r)
            angle += inc

        return min(vals) if vals else float('inf')

    # ================= MAP =================

    def unknown_at(self, angle_offset, dist):
        if not self.map or not self.pose:
            return False

        info = self.map.info
        yaw = self.yaw() + angle_offset

        wx = self.pose.position.x + math.cos(yaw) * dist
        wy = self.pose.position.y + math.sin(yaw) * dist

        mx = int((wx - info.origin.position.x) / info.resolution)
        my = int((wy - info.origin.position.y) / info.resolution)

        if mx < 0 or my < 0 or mx >= info.width or my >= info.height:
            return False

        idx = my * info.width + mx
        return self.map.data[idx] == -1

    def unknown_score(self, angle):
        for d in [0.5, 1.0, 1.5, 2.0]:
            if self.unknown_at(angle, d):
                return True
        return False

    def map_completed(self):
        return self.map and self.map.data.count(-1) < 0.01 * len(self.map.data)

    # ================= MAIN LOOP =================

    def control_loop(self):
        if not self.scan or not self.pose:
            return

        if self.map_completed():
            self.publish(0.0, 0.0)
            self.get_logger().info("🟢 Exploration complete")
            return

        front = self.get_sector_min(-0.3, 0.3)
        left = self.get_sector_min(0.6, 1.2)
        right = self.get_sector_min(-1.2, -0.6)

        u_front = self.unknown_score(0.0)
        u_left = self.unknown_score(1.0)
        u_right = self.unknown_score(-1.0)

        # ===== CORNER =====
        if front < 0.35 and (left < 0.35 or right < 0.35):
            self.state = "CORNER"
            self.state_count = 0

        if self.state == "CORNER":
            self.publish(0.0, self.turn_speed)
            self.state_count += 1
            if self.state_count > 20:
                self.state = "SCAN"
            return

        # ===== SCAN 360 =====
        if self.state == "SCAN":
            self.publish(0.0, self.turn_speed)
            self.state_count += 1

            if u_front or u_left or u_right:
                self.state = "FORWARD"
                self.state_count = 0

            elif self.state_count > 60:  # ~1 vòng
                self.get_logger().info("🛑 No unknown left")
                self.publish(0.0, 0.0)
            return

        # ===== NORMAL =====
        if u_front:
            self.publish(self.forward_speed, 0.0)
            return

        if u_left:
            self.publish(0.0, self.turn_speed)
            return

        if u_right:
            self.publish(0.0, -self.turn_speed)
            return

        if front < self.front_thresh:
            self.publish(0.0, self.turn_speed if left > right else -self.turn_speed)
            return

        if left < self.side_thresh:
            self.publish(self.wall_follow_speed, -0.3)
            return

        if right < self.side_thresh:
            self.publish(self.wall_follow_speed, 0.3)
            return

        # Không thấy unknown → scan
        self.state = "SCAN"
        self.state_count = 0


def main(args=None):
    rclpy.init(args=args)
    node = ReactiveExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
