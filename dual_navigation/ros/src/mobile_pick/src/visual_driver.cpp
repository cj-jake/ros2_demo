#include "depth_policy.hpp"
#include <bit>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <vector>

namespace
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Action = nav2_msgs::action::NavigateToPose;
using Handle = rclcpp_action::ServerGoalHandle<Action>;
using Image = sensor_msgs::msg::Image;
using Odom = nav_msgs::msg::Odometry;
using Twist = geometry_msgs::msg::TwistStamped;

double yaw(const geometry_msgs::msg::Quaternion & q)
{
  const double norm = q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
  if (!std::isfinite(norm) || norm < .99 || norm > 1.01) {
    throw std::invalid_argument("invalid pose orientation");
  }
  return std::atan2(2*(q.w*q.z+q.x*q.y), norm-2*(q.y*q.y+q.z*q.z));
}

uint32_t sample(const uint8_t * pixel, size_t n, bool big)
{
  uint32_t value = 0;
  for (size_t byte = 0; byte < n; ++byte) {
    value |= static_cast<uint32_t>(pixel[big ? n-1-byte : byte]) << (8*byte);
  }
  return value;
}

std::vector<float> downsample(const Image & image)
{
  const size_t bytes = image.encoding == "32FC1" ? 4 : image.encoding == "16UC1" ? 2 : 0;
  if (!bytes || image.height < 8 || image.width < 8 || image.step < image.width*bytes ||
      image.height > image.data.size()/image.step) {
    throw std::invalid_argument("invalid front depth image format");
  }
  std::vector<float> depth(32*48);
  for (size_t y = 0; y < 32; ++y) {
    const size_t row = y*image.height/32;
    for (size_t x = 0; x < 48; ++x) {
      const size_t col = x*image.width/48;
      const auto value = sample(&image.data[row*image.step+col*bytes], bytes, image.is_bigendian);
      depth[y*48+x] = bytes == 4 ? std::bit_cast<float>(value) : value*.001f;
    }
  }
  return depth;
}

class VisualDriver : public rclcpp::Node
{
public:
  VisualDriver()
  : Node("visual_driver"),
    policy_(declare_parameter("checkpoint", std::string{})),
    odom_frame_(declare_parameter("odom_frame", std::string("odom")))
  {
    const auto depth_topic = declare_parameter("depth_topic", std::string("/drive_camera/depth/image_rect_raw"));
    output_ = create_publisher<Twist>("/cmd_vel", 1);
    camera_ = create_subscription<Image>(depth_topic, rclcpp::SensorDataQoS(),
      [this](Image::ConstSharedPtr image) { depth_ = image; depth_at_ = Clock::now(); });
    odom_ = create_subscription<Odom>("/odom", rclcpp::SensorDataQoS(),
      [this](Odom::ConstSharedPtr odom) { pose_ = odom; pose_at_ = Clock::now(); });
    server_ = rclcpp_action::create_server<Action>(this, "/navigate_to_pose",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Action::Goal> goal) {
        if (active_ || goal->pose.header.frame_id != odom_frame_ || !goal->behavior_tree.empty() ||
            !std::isfinite(goal->pose.pose.position.x) || !std::isfinite(goal->pose.pose.position.y)) {
          return rclcpp_action::GoalResponse::REJECT;
        }
        try { yaw(goal->pose.pose.orientation); } catch (const std::invalid_argument &) {
          return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](std::shared_ptr<Handle>) { return rclcpp_action::CancelResponse::ACCEPT; },
      [this](std::shared_ptr<Handle> handle) { active_ = handle; start_ = Clock::now(); });
    timer_ = create_wall_timer(70ms, [this]() { tick(); });
  }

private:
  bool recent(const builtin_interfaces::msg::Time & stamp, Clock::time_point acquired) const
  {
    if ((stamp.sec == 0 && stamp.nanosec == 0) || Clock::now()-acquired > 300ms) return false;
    auto delta = now()-rclcpp::Time(stamp, get_clock()->get_clock_type());
    return delta.nanoseconds() >= 0 && delta.nanoseconds() <= 300000000;
  }

  void command(double linear, double turning)
  {
    Twist velocity;
    velocity.header.stamp = now();
    velocity.header.frame_id = "base_footprint";
    velocity.twist.linear.x = linear;
    velocity.twist.angular.z = turning;
    output_->publish(velocity);
  }

  void finish(uint16_t status, const std::string & message)
  {
    command(0., 0.);
    auto result = std::make_shared<Action::Result>();
    result->error_code = status;
    result->error_msg = message;
    if (active_->is_canceling()) active_->canceled(result);
    else if (status == Action::Result::NONE) active_->succeed(result);
    else active_->abort(result);
    active_.reset();
  }

  void tick()
  {
    if (!active_) return;
    if (active_->is_canceling()) { finish(Action::Result::NONE, "cancelled"); return; }
    if (Clock::now()-start_ > 70s) { finish(Action::Result::TIMEOUT, "visual goal timeout"); return; }
    if (!depth_ || !pose_ || pose_->header.frame_id != odom_frame_ ||
        !recent(depth_->header.stamp, depth_at_) || !recent(pose_->header.stamp, pose_at_)) {
      command(0., 0.);
      if (Clock::now()-start_ > 1s) finish(Action::Result::UNKNOWN, "front depth or odometry stale");
      return;
    }
    try {
      const auto & current = pose_->pose.pose;
      const auto & target = active_->get_goal()->pose.pose;
      const double heading = yaw(current.orientation);
      const double e = std::remainder(yaw(target.orientation)-heading, 2*std::acos(-1.));
      const double dx = target.position.x-current.position.x, dy = target.position.y-current.position.y;
      const double d = std::hypot(dx, dy), c = std::cos(heading), s = std::sin(heading);
      const auto candidate = policy_.command(downsample(*depth_), 32, 48, {c*dx+s*dy, -s*dx+c*dy, e});
      if (d < .045 && std::abs(e) < .085) {
        finish(Action::Result::NONE, "");
        return;
      }
      if (d < .045) command(0., std::clamp(e*2.5, -.55, .55));
      else command(candidate[0], candidate[1]);
      auto feedback = std::make_shared<Action::Feedback>();
      feedback->current_pose.header = pose_->header;
      feedback->current_pose.pose = current;
      feedback->distance_remaining = d;
      feedback->heading_tracking_error = e;
      active_->publish_feedback(feedback);
    } catch (const std::invalid_argument & error) {
      finish(Action::Result::UNKNOWN, error.what());
    }
  }

  mobile_pick::DepthPolicy policy_;
  std::string odom_frame_;
  Image::ConstSharedPtr depth_;
  Odom::ConstSharedPtr pose_;
  Clock::time_point start_{}, depth_at_{}, pose_at_{};
  std::shared_ptr<Handle> active_;
  rclcpp::Publisher<Twist>::SharedPtr output_;
  rclcpp::Subscription<Image>::SharedPtr camera_;
  rclcpp::Subscription<Odom>::SharedPtr odom_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VisualDriver>());
  rclcpp::shutdown();
}
