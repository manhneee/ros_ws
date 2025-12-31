#!/usr/bin/env python3
"""
Reactive + Frontier Memory Exploration
     Priority: AVOID > UNKNOWN NEW > UNKNOWN MEMORY > WALL > SCAN
- Save only large unknown clusters
- Go to stored unknown when no new unknown nearby
- Anti wall-loop + emergency backup
"""

import math
import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid, Odometry
from geometry_msgs.msg import TwistStamped


class ReactiveExplorer(Node):

    def __init__(self):
        super().__init__('reactive_explorer')

        # ================= SUBSCRIBERS =================
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)

        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.control_loop)

        self.scan = None
        self.map = None
        self.pose = None

        # ================= PARAMETERS =================
        self.forward_speed = 0.22
        self.turn_speed = 0.7
        self.wall_speed = 0.15

        self.danger_front = 0.35
        self.side_thresh = 0.55
        self.min_clear = 0.18

        # ================= STATE =================
        self.state = "FORWARD"

        # emergency
        self.backup_steps = 8
        self.backup_counter = 0
        self.rotate_steps = 12
        self.rotate_counter = 0
        self.rotate_dir = 1.0

        # wall anti-loop
        self.wall_ticks = 0
        self.wall_max_ticks = 80

        # scan
        self.scan_ranges = [1.0, 2.0, 3.0]
        self.scan_level = 0
        self.scan_center_yaw = None
        self.scan_dir = 1
        self.scan_count = 0
        self.scan_max = 6

        # unknown memory (frontiers)
        self.unknown_points = []
        self.goal = None
        self.goal_ticks = 0
        self.goal_timeout = 250  # ~25s

        # large unknown cluster filter
        self.min_unknown_cells = 5
        self.min_unknown_depth = 0.6
        self.frontier_merge_dist = 0.6

        self.get_logger().info("ReactiveExplorer + Frontier Memory initialized")

    # =================================================
    # CALLBACKS
    # =================================================

    def scan_cb(self, msg):
        self.scan = msg

    def map_cb(self, msg):
        self.map = msg

    def odom_cb(self, msg):
        self.pose = msg.pose.pose

    # =================================================
    # BASIC HELPERS
    # =================================================

    def publish(self, lin, ang):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = lin
        msg.twist.angular.z = ang
        self.cmd_pub.publish(msg)

    def yaw(self):
        q = self.pose.orientation
        return math.atan2(
            2 * (q.w * q.z + q.x * q.y),
            1 - 2 * (q.y * q.y + q.z * q.z)
        )

    def norm(self, a):
        return math.atan2(math.sin(a), math.cos(a))

    def set_state(self, new_state):
        if self.state != new_state:
            self.get_logger().info(f"State change: {self.state} -> {new_state}")
        self.state = new_state

    def sector_min(self, a0, a1):
        if not self.scan:
            return float('inf')

        ang = self.scan.angle_min
        inc = self.scan.angle_increment
        m = float('inf')

        for r in self.scan.ranges:
            if a0 <= ang <= a1 and math.isfinite(r):
                m = min(m, r)
            ang += inc

        return m

    # =================================================
    # UNKNOWN MEMORY
    # =================================================

    def is_unknown_saved(self, x, y, tol=None):
        if tol is None:
            tol = self.frontier_merge_dist
        for p in self.unknown_points:
            if math.hypot(p["x"] - x, p["y"] - y) < tol:
                return True
        return False

    def detect_large_unknown(self, rel_angle, max_dist):
        """Detect unknown cluster large enough to be saved as frontier"""
        if not self.map or not self.pose:
            return False

        info = self.map.info
        yaw = self.yaw() + rel_angle
        step = info.resolution
        d = step

        unknown_cells = 0
        first_unknown = None
        last_unknown = None

        while d <= max_dist:
            wx = self.pose.position.x + math.cos(yaw) * d
            wy = self.pose.position.y + math.sin(yaw) * d

            mx = int((wx - info.origin.position.x) / info.resolution)
            my = int((wy - info.origin.position.y) / info.resolution)

            if mx < 0 or my < 0 or mx >= info.width or my >= info.height:
                break

            cell = self.map.data[my * info.width + mx]

            if cell == -1:
                unknown_cells += 1
                if first_unknown is None:
                    first_unknown = (wx, wy)
                last_unknown = (wx, wy)

            elif cell >= 50:
                break
            else:
                if unknown_cells > 0:
                    break

            d += step

        # Filter cluster
        if unknown_cells < self.min_unknown_cells:
            return False

        depth = math.hypot(
            last_unknown[0] - first_unknown[0],
            last_unknown[1] - first_unknown[1]
        )

        if depth < self.min_unknown_depth:
            return False

        # representative point
        cx = (first_unknown[0] + last_unknown[0]) / 2
        cy = (first_unknown[1] + last_unknown[1]) / 2

        if self.is_unknown_saved(cx, cy):
            return False

        self.unknown_points.append({
            "x": cx,
            "y": cy,
            "visited": False,
            "failed": False
        })

        self.get_logger().info(
            f"LARGE UNKNOWN saved ({cx:.2f}, {cy:.2f}) cells={unknown_cells} depth={depth:.2f}"
        )

        return True

    def get_next_unknown(self):
        if not self.pose:
            return None

        rx = self.pose.position.x
        ry = self.pose.position.y

        candidates = [
            p for p in self.unknown_points
            if not p["visited"] and not p["failed"]
        ]

        if not candidates:
            return None

        return min(
            candidates,
            key=lambda p: math.hypot(p["x"] - rx, p["y"] - ry)
        )

    # =================================================
    # MAIN LOOP
    # =================================================

    def control_loop(self):
        if not self.scan or not self.pose:
            return

        front = self.sector_min(-0.3, 0.3)
        left = self.sector_min(0.6, 1.2)
        right = self.sector_min(-1.2, -0.6)

        # ============ EMERGENCY ============
        if self.state == "BACKUP":
            self.publish(-0.12, 0.0)
            self.backup_counter += 1
            if self.backup_counter > self.backup_steps:
                self.set_state("ROTATE")
                self.rotate_dir = -1 if left < right else 1
                self.backup_counter = 0
            return

        if self.state == "ROTATE":
            self.publish(0.0, self.turn_speed * self.rotate_dir)
            self.rotate_counter += 1
            if self.rotate_counter > self.rotate_steps:
                self.rotate_counter = 0
                self.set_state("FORWARD")
            return

        if front < self.min_clear or left < self.min_clear or right < self.min_clear:
            self.set_state("BACKUP")
            return

        # ============ 1. AVOID ============
        if front < self.danger_front:
            self.publish(0.0, self.turn_speed if left > right else -self.turn_speed)
            return

        # ============ 2. UNKNOWN (NEW) ============
        if self.detect_large_unknown(0.0, min(front + 0.5, 2.5)):
            self.publish(self.forward_speed, 0.0)
            return

        if self.detect_large_unknown(1.0, 2.0):
            self.set_state("SCAN")
            return

        if self.detect_large_unknown(-1.0, 2.0):
            self.set_state("SCAN")
            return

        # ============ 3. GO TO STORED UNKNOWN ============
        if self.state != "GO_TO_UNKNOWN":
            target = self.get_next_unknown()
            if target:
                self.goal = target
                self.goal_ticks = 0
                self.set_state("GO_TO_UNKNOWN")
                self.get_logger().info(
                    f"Go to unknown ({target['x']:.2f}, {target['y']:.2f})"
                )
                return

        if self.state == "GO_TO_UNKNOWN":
            dx = self.goal["x"] - self.pose.position.x
            dy = self.goal["y"] - self.pose.position.y
            dist = math.hypot(dx, dy)

            target_yaw = math.atan2(dy, dx)
            err = self.norm(target_yaw - self.yaw())

            self.goal_ticks += 1

            if dist < 0.3:
                self.goal["visited"] = True
                self.set_state("FORWARD")
                self.get_logger().info("Unknown reached")
                return

            if self.goal_ticks > self.goal_timeout:
                self.goal["failed"] = True
                self.set_state("SCAN")
                self.get_logger().warn("Unknown unreachable")
                return

            if abs(err) > 0.2:
                self.publish(0.0, self.turn_speed * (1 if err > 0 else -1))
            else:
                self.publish(self.forward_speed, 0.0)
            return

        # ============ 4. WALL FOLLOW ============
        if left < self.side_thresh or right < self.side_thresh:
            self.wall_ticks += 1
            self.publish(self.wall_speed, -0.4 if left < right else 0.4)

            if self.wall_ticks > self.wall_max_ticks:
                self.wall_ticks = 0
                self.set_state("SCAN")
            return
        else:
            self.wall_ticks = 0

        # ============ 5. SCAN ============
        if self.state != "SCAN":
            self.set_state("SCAN")
            self.scan_center_yaw = self.yaw()
            self.scan_dir = 1
            self.scan_count = 0

        dist = self.scan_ranges[self.scan_level]

        if self.detect_large_unknown(0.0, dist):
            self.set_state("FORWARD")
            return

        # Ensure scan center is initialized (avoid None + float TypeError)
        if self.scan_center_yaw is None:
            self.scan_center_yaw = self.yaw()

        target_yaw = self.norm(self.scan_center_yaw + self.scan_dir * math.pi / 2)
        err = self.norm(target_yaw - self.yaw())

        if abs(err) > 0.05:
            self.publish(0.0, self.turn_speed * (1 if err > 0 else -1))
            return

        self.scan_dir *= -1
        self.scan_count += 1

        if self.scan_count >= self.scan_max:
            self.scan_count = 0
            self.scan_level = (self.scan_level + 1) % len(self.scan_ranges)


# =================================================
# MAIN
# =================================================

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
