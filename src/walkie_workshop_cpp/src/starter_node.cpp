// Starter template for the Walkie4 workshop assignment (C++).
//
// YOUR GOAL:
//   1. Drive the Walkie4 base in a 1.0 m x 1.0 m square and stop back at the start.
//      (Any method allowed: holonomic strafe or drive-and-turn, open-loop or closed-loop.)
//   2. After stopping, raise joint J1 upward on the left arm, right arm, or both arms.
//
// KEY DETAILS:
//   - Base velocity topic: /cmd_vel (geometry_msgs::msg::TwistStamped, >= 10 Hz)
//   - Odometry topic:      /omni_wheel_drive_controller/odom (nav_msgs::msg::Odometry)
//   - Arm topics:          /right_joint_trajectory_controller/joint_trajectory
//                          /left_joint_trajectory_controller/joint_trajectory
//                          (trajectory_msgs::msg::JointTrajectory — must list all 7 joints!)
//   - J1 upward direction:
//       openarm_right_joint1: home = -0.2618 rad -> POSITIVE (+1.57 to +2.0 rad)
//       openarm_left_joint1 : home = +0.2618 rad -> NEGATIVE (-1.57 to -2.0 rad)
//
// BUILD & RUN:
//   pixi run build-cpp
//   pixi run run-starter-cpp

#include <chrono>
#include <cmath>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

using namespace std::chrono_literals;

namespace
{
double yaw_from_quat(double x, double y, double z, double w)
{
  const double siny_cosp = 2.0 * (w * z + x * y);
  const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  return std::atan2(siny_cosp, cosy_cosp);
}
}  // namespace

class WalkieStarterNode : public rclcpp::Node
{
public:
  WalkieStarterNode()
  : Node("walkie_starter_cpp")
  {
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
    right_arm_pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
      "/right_joint_trajectory_controller/joint_trajectory", 10);
    left_arm_pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
      "/left_joint_trajectory_controller/joint_trajectory", 10);

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/omni_wheel_drive_controller/odom", 10,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        odom_x_ = msg->pose.pose.position.x;
        odom_y_ = msg->pose.pose.position.y;
        const auto & q = msg->pose.pose.orientation;
        odom_yaw_ = yaw_from_quat(q.x, q.y, q.z, q.w);
        has_odom_ = true;
      });

    timer_ = create_wall_timer(50ms, [this]() { control_loop(); });
    RCLCPP_INFO(get_logger(), "C++ starter node started. Waiting for odometry...");
  }

  bool is_done() const { return done_; }

  void publish_velocity(double vx, double vy, double wz)
  {
    geometry_msgs::msg::TwistStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = "base_footprint";
    msg.twist.linear.x = vx;
    msg.twist.linear.y = vy;
    msg.twist.angular.z = wz;
    cmd_vel_pub_->publish(msg);
  }

  void send_arm_j1(const std::string & side, double j1_rad, double duration_sec = 1.5)
  {
    trajectory_msgs::msg::JointTrajectory msg;
    for (int i = 1; i <= 7; ++i) {
      msg.joint_names.push_back("openarm_" + side + "_joint" + std::to_string(i));
    }
    trajectory_msgs::msg::JointTrajectoryPoint pt;
    pt.positions = {j1_rad, 0.0, 0.0, 0.2618, 0.0, 0.0, 0.0};
    pt.time_from_start.sec = static_cast<int32_t>(duration_sec);
    pt.time_from_start.nanosec = static_cast<uint32_t>((duration_sec - pt.time_from_start.sec) * 1e9);
    msg.points.push_back(pt);

    if (side == "right") {
      right_arm_pub_->publish(msg);
    } else {
      left_arm_pub_->publish(msg);
    }
  }

private:
  void control_loop()
  {
    if (done_ || !has_odom_) {
      return;
    }

    RCLCPP_INFO(
      get_logger(),
      "Odometry ready at (%.2f, %.2f). Edit src/walkie_workshop_cpp/src/starter_node.cpp!",
      odom_x_, odom_y_);

    // =========================================================================
    // TODO 1: Drive Walkie4 in a 1.0 m x 1.0 m square using publish_velocity()
    //         and odom_x_, odom_y_, odom_yaw_, then stop (0, 0, 0) for ~0.5 s.
    // =========================================================================

    // =========================================================================
    // TODO 2: Raise J1 upward on right, left, or both arms:
    //   send_arm_j1("right", +1.8, 1.5);
    //   send_arm_j1("left",  -1.8, 1.5);
    // =========================================================================

    publish_velocity(0.0, 0.0, 0.0);
    done_ = true;
  }

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr right_arm_pub_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr left_arm_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  double odom_x_{0.0};
  double odom_y_{0.0};
  double odom_yaw_{0.0};
  bool has_odom_{false};
  bool done_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<WalkieStarterNode>();
  while (rclcpp::ok() && !node->is_done()) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(10ms);
  }
  node->publish_velocity(0.0, 0.0, 0.0);
  rclcpp::shutdown();
  return 0;
}
