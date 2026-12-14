#!/usr/bin/env python3
"""Starter template for the Walkie4 workshop assignment (Python).

YOUR GOAL:
  1. Drive the Walkie4 base in a 1.0 m x 1.0 m square and stop back at the start.
     - Walkie4 has a holonomic 4-wheel omni base, so you can EITHER:
       * strafe along +x, +y, -x, -y (constant heading), OR
       * drive forward + turn 90 degrees four times.
     - You can use closed-loop odometry (/omni_wheel_drive_controller/odom)
       OR open-loop timing.
  2. After finishing the square and stopping, raise joint J1 upward on the
     left arm, right arm, or both arms.

IMPORTANT WALKIE4 DETAILS:
  - Base velocity topic: /cmd_vel
    Message type: geometry_msgs/msg/TwistStamped (NOT unstamped Twist!)
    Publish at >= 10 Hz (twist_mux stops the base if silent for > 0.5 s).
  - Arm trajectory topics:
      /right_joint_trajectory_controller/joint_trajectory
      /left_joint_trajectory_controller/joint_trajectory
    Message type: trajectory_msgs/msg/JointTrajectory
    All 7 joints must be listed in every command!
  - J1 "upward" direction (forward & upward from hanging home pose):
      openarm_right_joint1: home = -0.2618 rad -> POSITIVE raises up (e.g. +1.57 to +2.0 rad)
      openarm_left_joint1 : home = +0.2618 rad -> NEGATIVE raises up (e.g. -1.57 to -2.0 rad)

RUN:
  Terminal 1: pixi run sim
  Terminal 2: pixi run check-assignment
  Terminal 3: pixi run run-starter-py
"""
import math

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Convert quaternion (x, y, z, w) to yaw angle in radians."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class WalkieStarterNode(Node):
    def __init__(self) -> None:
        super().__init__("walkie_starter_node")

        # Publishers
        self.cmd_vel_pub = self.create_publisher(TwistStamped, "/cmd_vel", 10)
        self.right_arm_pub = self.create_publisher(
            JointTrajectory, "/right_joint_trajectory_controller/joint_trajectory", 10
        )
        self.left_arm_pub = self.create_publisher(
            JointTrajectory, "/left_joint_trajectory_controller/joint_trajectory", 10
        )

        # Odometry subscriber (x, y, yaw in the odom frame)
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self.has_odom = False
        self.create_subscription(Odometry, "/omni_wheel_drive_controller/odom", self._odom_cb, 10)

        # State machine variables
        self.phase = "WAIT_ODOM"
        self.done = False

        # 20 Hz control loop (uses simulated time when launched with use_sim_time:=true)
        self.create_timer(0.05, self._control_loop)
        self.get_logger().info("Starter node started. Waiting for odometry...")

    def _odom_cb(self, msg: Odometry) -> None:
        self.odom_x = msg.pose.pose.position.x
        self.odom_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.odom_yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        self.has_odom = True

    def publish_velocity(self, vx: float = 0.0, vy: float = 0.0, wz: float = 0.0) -> None:
        """Publish a TwistStamped command on /cmd_vel."""
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_footprint"
        msg.twist.linear.x = float(vx)
        msg.twist.linear.y = float(vy)
        msg.twist.angular.z = float(wz)
        self.cmd_vel_pub.publish(msg)

    def send_arm_j1(self, side: str, j1_rad: float, duration_sec: float = 1.5) -> None:
        """Command joint J1 on 'right' or 'left' arm while keeping J2-J7 at home."""
        msg = JointTrajectory()
        msg.joint_names = [f"openarm_{side}_joint{i}" for i in range(1, 8)]

        point = JointTrajectoryPoint()
        # Home pose holds J4 at 0.2618 rad (15 deg) and J2,J3,J5,J6,J7 at 0.0
        point.positions = [float(j1_rad), 0.0, 0.0, 0.2618, 0.0, 0.0, 0.0]
        sec = int(duration_sec)
        nsec = int((duration_sec - sec) * 1e9)
        point.time_from_start = Duration(sec=sec, nanosec=nsec)
        msg.points.append(point)

        if side == "right":
            self.right_arm_pub.publish(msg)
        else:
            self.left_arm_pub.publish(msg)

    def _control_loop(self) -> None:
        if self.done or not self.has_odom:
            return

        if self.phase == "WAIT_ODOM":
            self.get_logger().info(
                f"Odometry ready at ({self.odom_x:.2f}, {self.odom_y:.2f}). "
                "Edit starter_node.py to implement the square + J1 raise!"
            )
            self.phase = "TODO_IMPLEMENT"
            return

        # =====================================================================
        # TODO 1: Drive the robot in a 1.0 m x 1.0 m square!
        #
        # Hint (holonomic strafe):
        #   Leg 0: self.publish_velocity(vx=0.4, vy=0.0, wz=0.0) until x reaches +1.0 m
        #   Leg 1: self.publish_velocity(vx=0.0, vy=0.4, wz=0.0) until y reaches +1.0 m
        #   Leg 2: self.publish_velocity(vx=-0.4, vy=0.0, wz=0.0) until x reaches 0.0 m
        #   Leg 3: self.publish_velocity(vx=0.0, vy=-0.4, wz=0.0) until y reaches 0.0 m
        #   Then stop: self.publish_velocity(0.0, 0.0, 0.0) for ~0.5 s!
        #
        # Hint (drive and turn):
        #   Repeat 4x: drive vx=0.4 for 1.0 m, then rotate wz=0.8 by pi/2 rad.
        # =====================================================================

        # =====================================================================
        # TODO 2: After the base has stopped, raise J1 upward!
        #
        # Examples (pick right, left, or both):
        #   self.send_arm_j1("right", +1.8, duration_sec=1.5)
        #   self.send_arm_j1("left",  -1.8, duration_sec=1.5)
        # =====================================================================

        self.publish_velocity(0.0, 0.0, 0.0)
        self.done = True


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WalkieStarterNode()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_velocity(0.0, 0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
