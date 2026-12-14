#!/usr/bin/env python3
"""Live benchmark and automated grader for the Walkie4 workshop assignment.

Evaluates:
  1. Driving the mobile base in a ~1.0 m x 1.0 m closed square (any strategy:
     holonomic strafing or drive-and-turn, CW or CCW, any starting heading,
     open-loop or closed-loop).
  2. Stopping cleanly near the start pose, then raising joint J1 upward on the
     left arm, right arm, or both arms.

Measures elapsed simulated time (/clock) from first base motion until the arm
reaches and holds its raised target, so benchmark times are fair across laptops
of different speeds.
"""
from collections import deque
import math
import time
from typing import List, Optional, Tuple

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String


def _rpy_from_quat(x: float, y: float, z: float, w: float) -> Tuple[float, float, float]:
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    return _rpy_from_quat(x, y, z, w)[2]


def _angle_diff(a: float, b: float) -> float:
    return math.atan2(math.sin(a - b), math.cos(a - b))


def evaluate_square(
    points: List[Tuple[float, float]],
    start_xy: Tuple[float, float],
    path_length: float,
    side_length: float,
    side_tol: float,
    corner_tol: float,
    closure_tol: float,
    min_path_len: float,
    max_path_len: float,
) -> Tuple[bool, dict, List[str]]:
    """Check whether a 2D trajectory forms a closed side_length x side_length square."""
    reasons: List[str] = []
    if len(points) < 10:
        return False, {}, ["Not enough trajectory samples recorded"]

    pts = np.asarray(points, dtype=float)
    rel = pts - np.asarray(start_xy, dtype=float)
    closure_dist = float(np.linalg.norm(rel[-1]))

    # Find orientation theta in [0, pi/2) minimizing bounding-box area (robust to
    # arbitrary starting yaw and CW/CCW direction).
    best_area = float("inf")
    best_u = rel[:, 0]
    best_v = rel[:, 1]
    for deg in range(90):
        th = math.radians(deg)
        c, s = math.cos(th), math.sin(th)
        u = c * rel[:, 0] + s * rel[:, 1]
        v = -s * rel[:, 0] + c * rel[:, 1]
        area = (float(u.max() - u.min())) * (float(v.max() - v.min()))
        if area < best_area:
            best_area = area
            best_u = u
            best_v = v

    u_min, u_max = float(best_u.min()), float(best_u.max())
    v_min, v_max = float(best_v.min()), float(best_v.max())
    u_span = u_max - u_min
    v_span = v_max - v_min

    # Distance from the recorded path to each of the 4 bounding-box corners
    uv = np.column_stack([best_u, best_v])
    corners = np.array(
        [[u_min, v_min], [u_min, v_max], [u_max, v_min], [u_max, v_max]], dtype=float
    )
    corner_dists = [float(np.linalg.norm(uv - corner, axis=1).min()) for corner in corners]
    max_corner_err = max(corner_dists)

    if abs(u_span - side_length) > side_tol or abs(v_span - side_length) > side_tol:
        reasons.append(
            f"Square dimensions {u_span:.2f} m x {v_span:.2f} m outside "
            f"{side_length:.2f} m +/- {side_tol:.2f} m"
        )
    if max_corner_err > corner_tol:
        reasons.append(
            f"Path missed a square corner (max corner distance {max_corner_err:.2f} m > {corner_tol:.2f} m)"
        )
    if path_length < min_path_len or path_length > max_path_len:
        reasons.append(
            f"Path length {path_length:.2f} m outside [{min_path_len:.2f}, {max_path_len:.2f}] m"
        )
    if closure_dist > closure_tol:
        reasons.append(
            f"Did not return to start (closure error {closure_dist:.2f} m > {closure_tol:.2f} m)"
        )

    metrics = {
        "u_span": u_span,
        "v_span": v_span,
        "path_length": path_length,
        "closure_dist": closure_dist,
        "max_corner_err": max_corner_err,
    }
    return len(reasons) == 0, metrics, reasons


class WorkshopBenchmarkNode(Node):
    """Grades the Walkie4 workshop assignment and records the benchmark Final Time."""

    STATE_INIT = "INIT"
    STATE_WAITING = "WAITING"
    STATE_DRIVING = "DRIVING_SQUARE"
    STATE_RAISING_ARM = "RAISING_ARM"
    STATE_PASSED = "PASS"
    STATE_FAILED = "FAIL"

    def __init__(self) -> None:
        super().__init__("walkie_workshop_benchmark")

        # Tunable grading & timing parameters
        self.declare_parameter("side_length", 1.0)
        self.declare_parameter("side_tolerance", 0.22)
        self.declare_parameter("corner_tolerance", 0.28)
        self.declare_parameter("closure_tolerance", 0.38)
        self.declare_parameter("min_path_length", 3.4)
        self.declare_parameter("max_path_length", 5.5)
        self.declare_parameter("start_move_dist", 0.02)
        self.declare_parameter("start_move_yaw", 0.05)
        self.declare_parameter("stop_speed_threshold", 0.035)
        self.declare_parameter("stop_yaw_rate_threshold", 0.08)
        self.declare_parameter("stop_hold_sec", 0.30)
        # Right J1 starts at -0.2618 rad; positive swings forward & upward (+1.57 = horizontal, +2.0 = high)
        self.declare_parameter("right_j1_target", 1.0)
        # Left J1 starts at +0.2618 rad; negative swings forward & upward (-1.57 = horizontal, -2.0 = high)
        self.declare_parameter("left_j1_target", -1.0)
        # Flag premature raise if either J1 moves >0.55 rad past home toward upward while driving
        self.declare_parameter("early_arm_delta", 0.55)
        self.declare_parameter("arm_vel_threshold", 0.15)
        self.declare_parameter("arm_hold_sec", 0.30)
        self.declare_parameter("max_tilt_deg", 20.0)
        self.declare_parameter("timeout_sec", 120.0)
        self.declare_parameter("exit_on_finish", False)

        self.side_length = float(self.get_parameter("side_length").value)
        self.side_tol = float(self.get_parameter("side_tolerance").value)
        self.corner_tol = float(self.get_parameter("corner_tolerance").value)
        self.closure_tol = float(self.get_parameter("closure_tolerance").value)
        self.min_path_len = float(self.get_parameter("min_path_length").value)
        self.max_path_len = float(self.get_parameter("max_path_length").value)
        self.start_move_dist = float(self.get_parameter("start_move_dist").value)
        self.start_move_yaw = float(self.get_parameter("start_move_yaw").value)
        self.stop_speed_thr = float(self.get_parameter("stop_speed_threshold").value)
        self.stop_yaw_thr = float(self.get_parameter("stop_yaw_rate_threshold").value)
        self.stop_hold_sec = float(self.get_parameter("stop_hold_sec").value)
        self.right_j1_target = float(self.get_parameter("right_j1_target").value)
        self.left_j1_target = float(self.get_parameter("left_j1_target").value)
        self.early_arm_delta = float(self.get_parameter("early_arm_delta").value)
        self.arm_vel_thr = float(self.get_parameter("arm_vel_threshold").value)
        self.arm_hold_sec = float(self.get_parameter("arm_hold_sec").value)
        self.max_tilt_deg = float(self.get_parameter("max_tilt_deg").value)
        self.timeout_sec = float(self.get_parameter("timeout_sec").value)
        self.exit_on_finish = bool(self.get_parameter("exit_on_finish").value)

        # Runtime state
        self.state = self.STATE_INIT
        self.finished_ok: Optional[bool] = None
        self.should_exit = False

        self.start_xy: Optional[Tuple[float, float]] = None
        self.start_yaw: Optional[float] = None
        self.last_xy: Optional[Tuple[float, float]] = None
        self.current_xy: Optional[Tuple[float, float]] = None
        self.current_yaw: Optional[float] = None
        self.pose_history: deque = deque(maxlen=60)  # (t_sim, x, y, yaw)
        self.path_points: List[Tuple[float, float]] = []
        self.path_length = 0.0

        self.left_j1_home: Optional[float] = None
        self.right_j1_home: Optional[float] = None
        self.left_j1: Optional[float] = None
        self.right_j1: Optional[float] = None
        self.left_j1_vel = 0.0
        self.right_j1_vel = 0.0
        self.early_arm_raised = False
        self.max_tilt_observed_deg = 0.0
        self.tipped_over = False

        self.t_start_sim: Optional[float] = None
        self.t_start_wall: Optional[float] = None
        self.t_square_sim: Optional[float] = None
        self.t_final_sim: Optional[float] = None
        self.t_final_wall: Optional[float] = None
        self.stop_since_sim: Optional[float] = None
        self.arm_hold_since_sim: Optional[float] = None

        self.square_metrics: dict = {}
        self.fail_reasons: List[str] = []
        self.arms_raised_label = "NONE"
        self.scorecard_text = ""

        self.create_subscription(Odometry, "/mujoco_ground_truth/odom", self._odom_cb, 20)
        self.create_subscription(JointState, "/joint_states", self._joint_cb, 20)
        self.status_pub = self.create_publisher(String, "/workshop/benchmark_status", 10)
        self.create_timer(0.1, self._tick)

        self.get_logger().info(
            "Waiting for /clock, /mujoco_ground_truth/odom, and /joint_states..."
        )

    def _sim_now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _odom_cb(self, msg: Odometry) -> None:
        t = self._sim_now()
        if t <= 0.0:
            return
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        roll, pitch, yaw = _rpy_from_quat(q.x, q.y, q.z, q.w)
        tilt_deg = max(abs(math.degrees(roll)), abs(math.degrees(pitch)))
        if self.state in (self.STATE_DRIVING, self.STATE_RAISING_ARM):
            self.max_tilt_observed_deg = max(self.max_tilt_observed_deg, tilt_deg)
            if tilt_deg > self.max_tilt_deg:
                self.tipped_over = True

        self.current_xy = (x, y)
        self.current_yaw = yaw
        self.pose_history.append((t, x, y, yaw))

        if self.state == self.STATE_DRIVING:
            if self.last_xy is not None:
                step = math.hypot(x - self.last_xy[0], y - self.last_xy[1])
                if step >= 0.005:  # filter tiny physics jitter
                    self.path_length += step
                    self.path_points.append((x, y))
                    self.last_xy = (x, y)
            else:
                self.last_xy = (x, y)
                self.path_points.append((x, y))

    def _joint_cb(self, msg: JointState) -> None:
        name_to_idx = {n: i for i, n in enumerate(msg.name)}
        if "openarm_left_joint1" in name_to_idx:
            i = name_to_idx["openarm_left_joint1"]
            self.left_j1 = float(msg.position[i])
            if i < len(msg.velocity):
                self.left_j1_vel = float(msg.velocity[i])
        if "openarm_right_joint1" in name_to_idx:
            i = name_to_idx["openarm_right_joint1"]
            self.right_j1 = float(msg.position[i])
            if i < len(msg.velocity):
                self.right_j1_vel = float(msg.velocity[i])

    def _estimate_base_speeds(self, now: float) -> Tuple[float, float]:
        """Compute linear (m/s) and angular (rad/s) speeds over a ~0.2 s window."""
        if len(self.pose_history) < 2:
            return 0.0, 0.0
        t_cur, x_cur, y_cur, yaw_cur = self.pose_history[-1]
        ref = self.pose_history[0]
        for sample in reversed(self.pose_history):
            if t_cur - sample[0] >= 0.15:
                ref = sample
                break
        dt = t_cur - ref[0]
        if dt < 1e-3:
            return 0.0, 0.0
        lin = math.hypot(x_cur - ref[1], y_cur - ref[2]) / dt
        ang = abs(_angle_diff(yaw_cur, ref[3])) / dt
        return lin, ang

    def _check_arm_raised(self) -> Tuple[bool, bool, bool]:
        """Return (left_up, right_up, held_steady)."""
        left_up = self.left_j1 is not None and self.left_j1 <= self.left_j1_target
        right_up = self.right_j1 is not None and self.right_j1 >= self.right_j1_target
        steady = True
        if left_up and abs(self.left_j1_vel) > self.arm_vel_thr:
            steady = False
        if right_up and abs(self.right_j1_vel) > self.arm_vel_thr:
            steady = False
        return left_up, right_up, steady

    def _check_early_arm(self) -> bool:
        if self.left_j1 is not None and self.left_j1_home is not None:
            if (self.left_j1_home - self.left_j1) > self.early_arm_delta:
                return True
        if self.right_j1 is not None and self.right_j1_home is not None:
            if (self.right_j1 - self.right_j1_home) > self.early_arm_delta:
                return True
        return False

    def _finish(self, passed: bool, now: float) -> None:
        self.finished_ok = passed
        self.state = self.STATE_PASSED if passed else self.STATE_FAILED
        self.t_final_sim = (now - self.t_start_sim) if self.t_start_sim is not None else 0.0
        self.t_final_wall = (
            (time.monotonic() - self.t_start_wall) if self.t_start_wall is not None else 0.0
        )

        sq_time = (
            (self.t_square_sim - self.t_start_sim)
            if (self.t_square_sim is not None and self.t_start_sim is not None)
            else 0.0
        )
        arm_time = max(0.0, self.t_final_sim - sq_time) if self.t_square_sim is not None else 0.0

        m = self.square_metrics
        dim_str = (
            f"{m['u_span']:.2f} m x {m['v_span']:.2f} m "
            f"(path={m['path_length']:.2f} m, closure={m['closure_dist']:.2f} m, "
            f"corner_err={m['max_corner_err']:.2f} m)"
            if m
            else "not completed"
        )
        l_deg = math.degrees(self.left_j1) if self.left_j1 is not None else 0.0
        r_deg = math.degrees(self.right_j1) if self.right_j1 is not None else 0.0
        l_rad = self.left_j1 if self.left_j1 is not None else 0.0
        r_rad = self.right_j1 if self.right_j1 is not None else 0.0

        lines = [
            "==========================================================",
            f"  BENCHMARK RESULT : {'PASS' if passed else 'FAIL'}",
            f"  FINAL TIME (sim) : {self.t_final_sim:.2f} s  (wall: {self.t_final_wall:.2f} s)",
            f"    - Square drive : {sq_time:.2f} s",
            f"    - Arm J1 raise : {arm_time:.2f} s",
            f"  Square metrics   : {dim_str}",
            f"  Arm J1 raised    : {self.arms_raised_label} "
            f"(L={l_rad:+.2f} rad / {l_deg:+.1f} deg, R={r_rad:+.2f} rad / {r_deg:+.1f} deg)",
        ]
        if self.fail_reasons:
            lines.append("  Failure reasons  :")
            for reason in self.fail_reasons:
                lines.append(f"    * {reason}")
        lines.append("==========================================================")
        self.scorecard_text = "\n".join(lines)
        print("\n" + self.scorecard_text + "\n", flush=True)

        msg = String()
        msg.data = self.scorecard_text
        self.status_pub.publish(msg)

        if self.exit_on_finish:
            self.should_exit = True

    def _tick(self) -> None:
        now = self._sim_now()
        if now <= 0.0 or self.current_xy is None or self.left_j1 is None or self.right_j1 is None:
            return

        if self.state in (self.STATE_PASSED, self.STATE_FAILED):
            msg = String()
            msg.data = self.scorecard_text
            self.status_pub.publish(msg)
            return

        if self.state == self.STATE_INIT:
            self.start_xy = self.current_xy
            self.start_yaw = self.current_yaw
            self.left_j1_home = self.left_j1
            self.right_j1_home = self.right_j1
            self.state = self.STATE_WAITING
            banner = (
                "\n==========================================================\n"
                "  WALKIE4 WORKSHOP BENCHMARK READY\n"
                f"  Start pose : ({self.start_xy[0]:.2f}, {self.start_xy[1]:.2f})\n"
                "  Task       : 1) Drive a 1.0 m x 1.0 m square & stop\n"
                "               2) Raise J1 upward (left, right, or both)\n"
                "  Waiting for robot to start moving...\n"
                "==========================================================\n"
            )
            print(banner, flush=True)
            self._publish_hud(now)
            return

        if self.state == self.STATE_WAITING:
            dist = math.hypot(
                self.current_xy[0] - self.start_xy[0], self.current_xy[1] - self.start_xy[1]
            )
            dyaw = abs(_angle_diff(self.current_yaw, self.start_yaw))
            if dist > self.start_move_dist or dyaw > self.start_move_yaw:
                self.t_start_sim = now
                self.t_start_wall = time.monotonic()
                self.path_points = [self.start_xy, self.current_xy]
                self.last_xy = self.current_xy
                self.path_length = dist
                self.state = self.STATE_DRIVING
                self.get_logger().info("Motion detected! Stopwatch started.")
            self._publish_hud(now)
            return

        elapsed = now - self.t_start_sim
        if self.tipped_over:
            self.fail_reasons = [
                f"Robot tipped over (max tilt {self.max_tilt_observed_deg:.1f} deg > {self.max_tilt_deg:.1f} deg)"
            ]
            self._finish(False, now)
            return

        if elapsed > self.timeout_sec:
            _, self.square_metrics, sq_reasons = evaluate_square(
                self.path_points,
                self.start_xy,
                self.path_length,
                self.side_length,
                self.side_tol,
                self.corner_tol,
                self.closure_tol,
                self.min_path_len,
                self.max_path_len,
            )
            self.fail_reasons = [f"Timed out after {self.timeout_sec:.1f} s in state {self.state}"]
            if self.state == self.STATE_DRIVING:
                self.fail_reasons.extend(sq_reasons)
            self._finish(False, now)
            return

        if self.state == self.STATE_DRIVING:
            lin_spd, ang_spd = self._estimate_base_speeds(now)
            dist_to_start = math.hypot(
                self.current_xy[0] - self.start_xy[0], self.current_xy[1] - self.start_xy[1]
            )

            # Check if the student raised J1 before finishing the square
            if self._check_early_arm():
                # Allow if robot has already returned to start and is stopping; otherwise flag
                if not (self.path_length >= self.min_path_len and dist_to_start <= self.closure_tol):
                    self.early_arm_raised = True

            is_stopped = lin_spd < self.stop_speed_thr and ang_spd < self.stop_yaw_thr
            if is_stopped and self.path_length >= 1.5:
                if self.stop_since_sim is None:
                    self.stop_since_sim = now
            else:
                self.stop_since_sim = None

            # Evaluate square once the robot finishes a loop and stops near start
            if (
                self.stop_since_sim is not None
                and (now - self.stop_since_sim) >= self.stop_hold_sec
                and self.path_length >= self.min_path_len
                and dist_to_start <= self.closure_tol
            ):
                ok, metrics, reasons = evaluate_square(
                    self.path_points,
                    self.start_xy,
                    self.path_length,
                    self.side_length,
                    self.side_tol,
                    self.corner_tol,
                    self.closure_tol,
                    self.min_path_len,
                    self.max_path_len,
                )
                self.square_metrics = metrics
                if ok and not self.early_arm_raised:
                    self.t_square_sim = now
                    self.state = self.STATE_RAISING_ARM
                    self.get_logger().info(
                        f"Square PASSED in {now - self.t_start_sim:.2f} s "
                        f"({metrics['u_span']:.2f} m x {metrics['v_span']:.2f} m). "
                        "Now waiting for arm J1 raise..."
                    )
                else:
                    if self.early_arm_raised:
                        reasons.append("Arm J1 was raised before finishing the square")
                    self.fail_reasons = reasons
                    self._finish(False, now)
                    return

            # Also catch early failure if the student stopped early and already raised J1
            left_up, right_up, steady = self._check_arm_raised()
            if (left_up or right_up) and steady and is_stopped and self.path_length > 0.2:
                if left_up and right_up:
                    self.arms_raised_label = "BOTH"
                elif right_up:
                    self.arms_raised_label = "RIGHT"
                else:
                    self.arms_raised_label = "LEFT"
                ok, metrics, reasons = evaluate_square(
                    self.path_points,
                    self.start_xy,
                    self.path_length,
                    self.side_length,
                    self.side_tol,
                    self.corner_tol,
                    self.closure_tol,
                    self.min_path_len,
                    self.max_path_len,
                )
                self.square_metrics = metrics
                if not ok:
                    if self.early_arm_raised:
                        reasons.append("Arm J1 was raised before completing a valid 1 m x 1 m square")
                    self.fail_reasons = reasons
                    self._finish(False, now)
                    return

            self._publish_hud(now)
            return

        if self.state == self.STATE_RAISING_ARM:
            left_up, right_up, steady = self._check_arm_raised()
            if (left_up or right_up) and steady:
                if self.arm_hold_since_sim is None:
                    self.arm_hold_since_sim = now
                elif (now - self.arm_hold_since_sim) >= self.arm_hold_sec:
                    if left_up and right_up:
                        self.arms_raised_label = "BOTH"
                    elif right_up:
                        self.arms_raised_label = "RIGHT"
                    else:
                        self.arms_raised_label = "LEFT"
                    self._finish(True, now)
                    return
            else:
                self.arm_hold_since_sim = None
            self._publish_hud(now)

    def _publish_hud(self, now: float) -> None:
        elapsed = (now - self.t_start_sim) if self.t_start_sim is not None else 0.0
        l_rad = self.left_j1 if self.left_j1 is not None else 0.0
        r_rad = self.right_j1 if self.right_j1 is not None else 0.0
        text = (
            f"STATE: {self.state} | TIME: {elapsed:.2f} s | "
            f"PATH: {self.path_length:.2f} m | "
            f"J1 L={l_rad:+.2f} rad, R={r_rad:+.2f} rad"
        )
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WorkshopBenchmarkNode()
    exit_code = 0
    try:
        while rclpy.ok() and not node.should_exit:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.finished_ok is False:
            exit_code = 1
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if exit_code != 0:
        raise SystemExit(exit_code)


if __name__ == "__main__":
    main()
