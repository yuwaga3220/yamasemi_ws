#!/usr/bin/env python3

import math
from enum import Enum

import rclpy
from geometry_msgs.msg import Pose2D, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf_transformations import euler_from_quaternion


class NavState(str, Enum):
    SEARCH_POLES = "SEARCH_POLES"
    GO_APPROACH = "GO_APPROACH"
    PASS_GATE = "PASS_GATE"
    GO_FINAL = "GO_FINAL"
    DONE = "DONE"


Point2D = tuple[float, float]


class PoleGateNavigation(Node):
    def __init__(self) -> None:
        super().__init__("pole_gate_navigation_node")

        # Pole geometry is fixed:
        # - diameter: 0.15 m
        # - center spacing: 0.6 m
        self.pole_diameter = 0.15
        self.pole_radius = 0.5 * self.pole_diameter
        self.pole_spacing = 0.6
        self.pole_spacing_tolerance = float(
            self.declare_parameter("pole_spacing_tolerance", 0.2).value
        )

        # Pole detection region parameters
        self.front_x_min = float(self.declare_parameter("front_x_min", 0.5).value)
        self.front_x_max = float(self.declare_parameter("front_x_max", 4.0).value)
        self.front_y_min = float(self.declare_parameter("front_y_min", -3.0).value)
        self.front_y_max = float(self.declare_parameter("front_y_max", 3.0).value)
        self.same_pole_gap_thresh = float(self.declare_parameter("same_pole_gap_thresh", 0.12).value)

        # Waypoint parameters around detected gate
        self.approach_offset = float(self.declare_parameter("approach_offset", 0.7).value)
        self.pass_offset = float(self.declare_parameter("pass_offset", 0.7).value)
        self.max_pole_span = self.pole_spacing + self.pole_spacing_tolerance
        self.min_pole_span = self.pole_spacing - self.pole_spacing_tolerance

        # Control parameters
        self.goal_check_dist = float(self.declare_parameter("goal_check_dist", 0.2).value)
        self.k_eta = float(self.declare_parameter("k_eta", 1.0).value)
        self.k_omega = float(self.declare_parameter("k_omega", 1.5).value)
        self.max_linear_vel = float(self.declare_parameter("max_linear_vel", 0.3).value)
        self.max_angular_vel = float(self.declare_parameter("max_angular_vel", 0.5).value)
        self.min_linear_vel = float(self.declare_parameter("min_linear_vel", 0.05).value)

        # Topics and final goal
        odom_topic = str(self.declare_parameter("odom_topic", "/odom").value)
        scan_topic = str(self.declare_parameter("scan_topic", "scan").value)
        cmd_vel_topic = str(self.declare_parameter("cmd_vel_topic", "/cmd_vel").value)
        self.final_goal_x = float(self.declare_parameter("final_goal_x", 5.0).value)
        self.final_goal_y = float(self.declare_parameter("final_goal_y", 0.0).value)

        # Runtime states
        self.state = NavState.SEARCH_POLES
        self.odom = Pose2D()
        self.goals = [[self.final_goal_x, self.final_goal_y]]
        self.goal_num = 0
        self.poles_detected = False
        self.approach_point: Point2D | None = None
        self.pass_point: Point2D | None = None
        self.pass_dir: Point2D | None = None
        self.min_final_forward_after_gate = float(
            self.declare_parameter("min_final_forward_after_gate", 1.0).value
        )
        self.pass_progress_thresh = float(self.declare_parameter("pass_progress_thresh", 0.15).value)

        self.odom_sub = self.create_subscription(Odometry, odom_topic, self.odom_callback, 10)
        self.scan_sub = self.create_subscription(LaserScan, scan_topic, self.scan_callback, 10)
        self.cmd_vel_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        self.timer = self.create_timer(0.05, self.main_loop)

        self.get_logger().info("Pole-gate navigation node started.")

    def _normalize_angle(self, angle: float) -> float:
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def _is_valid_scan_distance(self, distance: float) -> bool:
        return math.isfinite(distance) and distance >= 0.01

    def _is_in_front_region(self, x_laser: float, y_laser: float) -> bool:
        return (
            self.front_x_min < x_laser < self.front_x_max
            and self.front_y_min < y_laser < self.front_y_max
        )

    def _laser_to_world(self, x_laser: float, y_laser: float) -> Point2D:
        c = math.cos(self.odom.theta)
        s = math.sin(self.odom.theta)
        x_world = self.odom.x + c * x_laser - s * y_laser
        y_world = self.odom.y + s * x_laser + c * y_laser
        return x_world, y_world

    def _build_gate_points(
        self,
        p1_world: Point2D,
        p2_world: Point2D,
    ) -> tuple[Point2D, Point2D] | tuple[None, None]:
        x1, y1 = p1_world
        x2, y2 = p2_world

        dx = x2 - x1
        dy = y2 - y1
        span = math.hypot(dx, dy)
        if span < self.min_pole_span or span > self.max_pole_span:
            self.get_logger().info(
                f"Skip pole pair: span={span:.2f}m (expected {self.pole_spacing:.2f}+-{self.pole_spacing_tolerance:.2f})"
            )
            return None, None

        mx = 0.5 * (x1 + x2)
        my = 0.5 * (y1 + y2)

        # Gate normal candidates
        nx1, ny1 = -dy / span, dx / span
        nx2, ny2 = dy / span, -dx / span

        # Choose approach side based on current robot position.
        score1 = (self.odom.x - mx) * nx1 + (self.odom.y - my) * ny1
        if score1 >= 0.0:
            ax, ay = mx + self.approach_offset * nx1, my + self.approach_offset * ny1
            px, py = mx - self.pass_offset * nx1, my - self.pass_offset * ny1
        else:
            ax, ay = mx + self.approach_offset * nx2, my + self.approach_offset * ny2
            px, py = mx - self.pass_offset * nx2, my - self.pass_offset * ny2

        return (ax, ay), (px, py)

    def _insert_detection_goals(
        self,
        pole1_point: Point2D,
        pole2_point: Point2D,
        approach_point: Point2D,
        pass_point: Point2D,
    ) -> None:
        if self.poles_detected:
            return
        self.poles_detected = True

        self.approach_point = approach_point
        self.pass_point = pass_point
        self.pass_dir = self._normalized_direction(approach_point, pass_point)

        final_goal_x = self.final_goal_x
        final_goal_y = self.final_goal_y
        if self.pass_dir is not None:
            ahead = self._dot_from_origin((final_goal_x, final_goal_y), pass_point, self.pass_dir)
            if ahead < self.min_final_forward_after_gate:
                dir_x, dir_y = self.pass_dir
                final_goal_x = pass_point[0] + self.min_final_forward_after_gate * dir_x
                final_goal_y = pass_point[1] + self.min_final_forward_after_gate * dir_y
                self.get_logger().info(
                    "Final goal was behind gate-crossing direction; adjusted to forward side."
                )

        self.goals = [
            [approach_point[0], approach_point[1]],
            [pass_point[0], pass_point[1]],
            [final_goal_x, final_goal_y],
        ]
        self._log_detected_points(
            pole1_point,
            pole2_point,
            approach_point,
            pass_point,
            (final_goal_x, final_goal_y),
        )
        self.goal_num = 0
        self.state = NavState.GO_APPROACH
        self.get_logger().info(
            f"Gate detected. goals={self.goals}, state={self.state.value}"
        )

    def odom_callback(self, msg: Odometry) -> None:
        orientation = (
            msg.pose.pose.orientation.x,
            msg.pose.pose.orientation.y,
            msg.pose.pose.orientation.z,
            msg.pose.pose.orientation.w,
        )
        _, _, yaw = euler_from_quaternion(orientation)
        self.odom.x = msg.pose.pose.position.x
        self.odom.y = msg.pose.pose.position.y
        self.odom.theta = yaw

    def scan_callback(self, msg: LaserScan) -> None:
        if self.poles_detected:
            return

        first = None
        second = None
        prev_x = None
        prev_y = None

        for i, distance in enumerate(msg.ranges):
            if not self._is_valid_scan_distance(distance):
                continue

            angle = msg.angle_min + msg.angle_increment * i
            x_laser = distance * math.cos(angle)
            y_laser = distance * math.sin(angle)
            if not self._is_in_front_region(x_laser, y_laser):
                continue

            if prev_x is None:
                prev_x, prev_y = x_laser, y_laser
                first = (x_laser, y_laser)
                continue

            gap = math.hypot(x_laser - prev_x, y_laser - prev_y)
            if gap > max(2.0 * self.pole_radius, self.same_pole_gap_thresh):
                second = (x_laser, y_laser)
                break
            prev_x, prev_y = x_laser, y_laser

        if first is None or second is None:
            return

        p1_world = self._laser_to_world(first[0], first[1])
        p2_world = self._laser_to_world(second[0], second[1])
        approach_point, pass_point = self._build_gate_points(p1_world, p2_world)
        if approach_point is None or pass_point is None:
            return

        self._insert_detection_goals(p1_world, p2_world, approach_point, pass_point)

    def _compute_cmd_to_goal(self, goal_x: float, goal_y: float) -> tuple[Twist, float]:
        cmd = Twist()
        goal_dist = math.hypot(goal_x - self.odom.x, goal_y - self.odom.y)
        goal_angle = math.atan2(goal_y - self.odom.y, goal_x - self.odom.x) - self.odom.theta
        goal_angle = self._normalize_angle(goal_angle)

        cmd.angular.z = max(
            -self.max_angular_vel,
            min(self.max_angular_vel, self.k_omega * goal_angle),
        )

        raw_v = self.k_eta * goal_dist
        if goal_dist > self.goal_check_dist:
            cmd.linear.x = max(self.min_linear_vel, min(self.max_linear_vel, raw_v))
            if abs(goal_angle) > 1.0:
                cmd.linear.x = 0.0
        return cmd, goal_dist

    @staticmethod
    def _normalized_direction(start: Point2D, end: Point2D) -> Point2D | None:
        dx = end[0] - start[0]
        dy = end[1] - start[1]
        norm = math.hypot(dx, dy)
        if norm <= 1e-6:
            return None
        return (dx / norm, dy / norm)

    @staticmethod
    def _dot_from_origin(point: Point2D, origin: Point2D, direction: Point2D) -> float:
        return (point[0] - origin[0]) * direction[0] + (point[1] - origin[1]) * direction[1]

    @staticmethod
    def _stop_cmd(cmd_vel: Twist) -> None:
        cmd_vel.linear.x = 0.0
        cmd_vel.angular.z = 0.0

    def _log_detected_points(
        self,
        pole1_point: Point2D,
        pole2_point: Point2D,
        approach_point: Point2D,
        pass_point: Point2D,
        final_point: Point2D,
    ) -> None:
        self.get_logger().info(
            "Detected points:\n"
            f"  pole1=({pole1_point[0]:.1f}, {pole1_point[1]:.1f})\n"
            f"  pole2=({pole2_point[0]:.1f}, {pole2_point[1]:.1f})\n"
            f"  approach=({approach_point[0]:.1f}, {approach_point[1]:.1f})\n"
            f"  pass=({pass_point[0]:.1f}, {pass_point[1]:.1f})\n"
            f"  final=({final_point[0]:.1f}, {final_point[1]:.1f})"
        )

    def _try_skip_pass_point(self) -> bool:
        if self.state != NavState.PASS_GATE or self.pass_point is None or self.pass_dir is None:
            return False

        progress_after_pass = self._dot_from_origin(
            (self.odom.x, self.odom.y),
            self.pass_point,
            self.pass_dir,
        )
        if progress_after_pass <= self.pass_progress_thresh:
            return False

        self.goal_num = min(self.goal_num + 1, len(self.goals) - 1)
        self.state = NavState.GO_FINAL
        self.get_logger().info("Passed gate plane. Skip pass-point return and go final.")
        return True

    def main_loop(self) -> None:
        cmd_vel = Twist()

        if self.state == NavState.SEARCH_POLES:
            # Keep waiting for detection with zero velocity.
            self.cmd_vel_pub.publish(cmd_vel)
            return

        if self.goal_num >= len(self.goals):
            self.state = NavState.DONE

        if self.state == NavState.DONE:
            self.cmd_vel_pub.publish(cmd_vel)
            return

        goal_x = self.goals[self.goal_num][0]
        goal_y = self.goals[self.goal_num][1]

        # If we already moved past the pass-point along the gate-crossing direction,
        # skip "returning" to it and continue to final goal.
        if self._try_skip_pass_point():
            goal_x = self.goals[self.goal_num][0]
            goal_y = self.goals[self.goal_num][1]

        cmd_vel, goal_dist = self._compute_cmd_to_goal(goal_x, goal_y)

        if goal_dist < self.goal_check_dist:
            if self.goal_num < len(self.goals) - 1:
                self.goal_num += 1
                if self.goal_num == 1:
                    self.state = NavState.PASS_GATE
                elif self.goal_num == 2:
                    self.state = NavState.GO_FINAL
                self.get_logger().info(f"Reach waypoint. next={self.goal_num}, state={self.state.value}")
                self._stop_cmd(cmd_vel)
            else:
                self.state = NavState.DONE
                self.get_logger().info("Final goal reached.")
                self._stop_cmd(cmd_vel)

        self.cmd_vel_pub.publish(cmd_vel)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PoleGateNavigation()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
