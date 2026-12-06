#pragma once

#include "guard.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <vector>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>

namespace mobile_pick
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
inline const std::array<std::string, 6> joints = {
  "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
  "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"};

class FeedbackReader
{
public:
  explicit FeedbackReader(rclcpp::Node & node) : node_(node)
  {
    const auto qos = rclcpp::SensorDataQoS();
    stow_ = node_.declare_parameter("stow_rad", std::vector<double>{});
    if (!stow_.empty() && (stow_.size() != joints.size() ||
        !std::all_of(stow_.begin(), stow_.end(), [](double x) { return std::isfinite(x); }))) {
      throw std::invalid_argument("stow_rad needs six finite joint positions");
    }
    scan_ = node_.create_subscription<sensor_msgs::msg::LaserScan>("/scan", qos, [this](const sensor_msgs::msg::LaserScan & msg) {
      if (fresh(msg.header.stamp) && msg.ranges.size() >= 16 && msg.angle_increment != 0 &&
          std::isfinite(msg.angle_increment) && std::isfinite(msg.angle_min) &&
          msg.range_max > msg.range_min && std::any_of(msg.ranges.begin(), msg.ranges.end(),
          [&msg](float range) { return range >= msg.range_min &&
          (std::isinf(range) || range <= msg.range_max); })) {
        scan_at_ = Clock::now();
        last_scan_ = msg;
      } else {
        scan_at_ = {};
      }
    });
    odom_ = node_.create_subscription<nav_msgs::msg::Odometry>("/odom", qos, [this](const nav_msgs::msg::Odometry & msg) {
      const auto & twist = msg.twist.twist;
      if (!fresh(msg.header.stamp) || !std::isfinite(twist.linear.x) ||
          !std::isfinite(twist.linear.y) || !std::isfinite(twist.angular.z)) {
        odom_at_ = {};
        return;
      }
      odom_at_ = Clock::now();
      stopped_ = std::hypot(twist.linear.x, twist.linear.y) < .015 && std::abs(twist.angular.z) < .025;
    });
    joint_ = node_.create_subscription<sensor_msgs::msg::JointState>("/joint_states", qos, [this](const sensor_msgs::msg::JointState & msg) {
      if (!fresh(msg.header.stamp) || stow_.empty()) return;
      bool close = true;
      for (size_t i = 0; i < joints.size(); ++i) {
        const auto it = std::find(msg.name.begin(), msg.name.end(), joints[i]);
        const size_t index = std::distance(msg.name.begin(), it);
        if (it == msg.name.end() || index >= msg.position.size() || !std::isfinite(msg.position[index])) return;
        close = close && std::abs(msg.position[index] - stow_[i]) < .05;
      }
      stowed_ = close;
      joints_at_ = Clock::now();
    });
    enable_ = node_.create_subscription<std_msgs::msg::Bool>("/hardware/enabled", qos, [this](const std_msgs::msg::Bool & msg) {
      enabled_at_ = msg.data ? Clock::now() : Clock::time_point{};
    });
  }

  Feedback state() const
  {
    const auto now = Clock::now();
    return {now - enabled_at_ < 250ms, now - scan_at_ < 250ms,
      now - odom_at_ < 250ms, now - joints_at_ < 250ms, stowed_, stopped_};
  }

  bool fresh(const builtin_interfaces::msg::Time & stamp, double age = .25) const
  {
    if (stamp.sec == 0 && stamp.nanosec == 0) return false;
    const auto delta = (node_.now() - rclcpp::Time(stamp, node_.get_clock()->get_clock_type())).seconds();
    return delta >= 0 && delta <= age;
  }

  const std::vector<double> & stow() const { return stow_; }
  const sensor_msgs::msg::LaserScan & lidar() const { return last_scan_; }

private:
  rclcpp::Node & node_;
  Clock::time_point enabled_at_{}, scan_at_{}, odom_at_{}, joints_at_{};
  bool stopped_{false}, stowed_{false};
  sensor_msgs::msg::LaserScan last_scan_;
  std::vector<double> stow_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_;
};
}  // namespace mobile_pick
