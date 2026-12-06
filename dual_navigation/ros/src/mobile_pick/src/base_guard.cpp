#include "feedback.hpp"
#include <geometry_msgs/msg/twist_stamped.hpp>

namespace
{
using mobile_pick::Clock;
using namespace std::chrono_literals;

class BaseGuard : public rclcpp::Node
{
public:
  BaseGuard() : Node("base_guard"), feedback_(*this)
  {
    using geometry_msgs::msg::TwistStamped;
    lidar_frame_ = declare_parameter("lidar_frame", std::string{});
    lidar_pose_ = declare_parameter("lidar_xy_yaw", std::vector<double>{});
    half_length_ = declare_parameter("stop_half_length_m", .29);
    half_width_ = declare_parameter("stop_half_width_m", .28);
    output_ = create_publisher<TwistStamped>("/hardware/cmd_vel", 1);
    command_ = create_subscription<TwistStamped>("/cmd_vel", rclcpp::SensorDataQoS(), [this](const TwistStamped & msg) {
      input_ = msg;
      received_ = Clock::now();
    });
    drive_ = create_subscription<std_msgs::msg::Bool>("/mission/drive_enable", rclcpp::SensorDataQoS(),
      [this](const std_msgs::msg::Bool & msg) { drive_at_ = msg.data ? Clock::now() : Clock::time_point{}; });
    timer_ = create_wall_timer(25ms, [this]() {
      TwistStamped safe;
      safe.header.stamp = now();
      safe.header.frame_id = "base_footprint";
      if (Clock::now() - drive_at_ < 150ms && Clock::now() - received_ < 150ms &&
          feedback_.fresh(input_.header.stamp) &&
          mobile_pick::permit(feedback_.state(), false) == mobile_pick::Permit::allow &&
          std::isfinite(input_.twist.linear.x) && std::isfinite(input_.twist.angular.z)) {
        const double linear = std::clamp(input_.twist.linear.x, -.18, .18);
        const double angular = std::clamp(input_.twist.angular.z, -.4, .4);
        if (clear(linear, angular)) {
          safe.twist.linear.x = linear;
          safe.twist.angular.z = angular;
        }
      }
      output_->publish(safe);
    });
  }
private:
  bool clear(double linear, double angular) const
  {
    const auto & scan = feedback_.lidar();
    if (lidar_frame_.empty() || scan.header.frame_id != lidar_frame_ || lidar_pose_.size() != 3 ||
        !std::all_of(lidar_pose_.begin(), lidar_pose_.end(), [](double n) { return std::isfinite(n); }) ||
        !(half_length_ > 0. && half_width_ > 0.) ||
        std::abs(scan.angle_increment)*scan.ranges.size() < 6.0) {
      return false;
    }
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
      const double range = scan.ranges[i];
      if (range == std::numeric_limits<double>::infinity() || range > scan.range_max) continue;
      if (!std::isfinite(range) || range < scan.range_min) return false;
      const double theta = scan.angle_min+i*scan.angle_increment+lidar_pose_[2];
      const double x = range*std::cos(theta)+lidar_pose_[0];
      const double y = range*std::sin(theta)+lidar_pose_[1];
      for (const double t : {0., .16, .32, .48, .64}) {
        const double c = std::cos(angular*t), s = std::sin(angular*t);
        const double dx = std::abs(angular) < 1e-6 ? linear*t : linear*s/angular;
        const double dy = std::abs(angular) < 1e-6 ? 0. : linear*(1-c)/angular;
        if (std::abs((x-dx)*c+(y-dy)*s) <= half_length_ &&
            std::abs(-(x-dx)*s+(y-dy)*c) <= half_width_) return false;
      }
    }
    return true;
  }

  mobile_pick::FeedbackReader feedback_;
  std::string lidar_frame_;
  std::vector<double> lidar_pose_;
  double half_length_, half_width_;
  Clock::time_point received_{}, drive_at_{};
  geometry_msgs::msg::TwistStamped input_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr output_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr command_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr drive_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BaseGuard>());
  rclcpp::shutdown();
}
