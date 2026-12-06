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
        safe.twist.linear.x = std::clamp(input_.twist.linear.x, -.18, .18);
        safe.twist.angular.z = std::clamp(input_.twist.angular.z, -.4, .4);
      }
      output_->publish(safe);
    });
  }
private:
  mobile_pick::FeedbackReader feedback_;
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
