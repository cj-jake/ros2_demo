#include "feedback.hpp"
#include <optional>
#include <thread>
#include <control_msgs/action/parallel_gripper_command.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <moveit_msgs/action/move_group.hpp>
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace
{
using namespace std::chrono_literals;
using mobile_pick::Clock;
using mobile_pick::Permit;
using Nav = nav2_msgs::action::NavigateToPose;
using Move = moveit_msgs::action::MoveGroup;
using Grip = control_msgs::action::ParallelGripperCommand;
using Trigger = std_srvs::srv::Trigger;

class Mission : public rclcpp::Node
{
public:
  Mission() : Node("pick_mission"), feedback_(*this)
  {
    enable_motion_ = declare_parameter("enable_motion", false);
    navigation_frame_ = declare_parameter("navigation_frame", std::string("map"));
    dock_a_ = declare_parameter("dock_a", std::vector<double>{});
    dock_b_ = declare_parameter("dock_b", std::vector<double>{});
    drop_ = declare_parameter("drop_tool_xyz", std::vector<double>{});
    table_a_ = declare_parameter("table_a_box", std::vector<double>{});
    table_b_ = declare_parameter("table_b_box", std::vector<double>{});
    tool_offset_ = declare_parameter("tool_above_center_m", 0.0);
    gripper_open_ = declare_parameter("gripper_open", 0.0);
    gripper_close_ = declare_parameter("gripper_close", 0.0);
    gripper_joint_ = declare_parameter("gripper_joint", std::string("robotiq_85_left_knuckle_joint"));
    nav_ = rclcpp_action::create_client<Nav>(this, "/navigate_to_pose");
    arm_ = rclcpp_action::create_client<Move>(this, "/move_action");
    grip_ = rclcpp_action::create_client<Grip>(this, "/robotiq_gripper_controller/gripper_cmd");
    scene_ = create_client<moveit_msgs::srv::ApplyPlanningScene>("/apply_planning_scene");
    vision_ = create_client<Trigger>("/vision/capture");
    drive_ = create_publisher<std_msgs::msg::Bool>("/mission/drive_enable", 1);
    target_ = create_subscription<geometry_msgs::msg::PointStamped>("/vision/target", 1,
      [this](const geometry_msgs::msg::PointStamped & msg) { detection_ = msg; });
    service_ = create_service<Trigger>("/mission/start", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
      response->success = enable_motion_ && configured() && !busy_ && !pending_ && !faulted_ &&
        mobile_pick::permit(feedback_.state(), false) == Permit::allow &&
        feedback_.state().stopped;
      response->message = response->success ? "mission accepted" :
        "motion disabled, busy, latched fault, incomplete calibration, or stale/still-moving feedback";
      if (response->success) pending_ = true;
    });
    cancel_ = create_service<Trigger>("/mission/cancel", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
      cancelled_ = true;
      pending_ = false;
      response->success = true;
      response->message = "cancel requested";
    });
  }

  void spin()
  {
    executor_.add_node(get_node_base_interface());
    while (rclcpp::ok()) {
      executor_.spin_some();
      if (pending_) {
        pending_ = false;
        busy_ = true;
        cancelled_ = false;
        try {
          run();
          RCLCPP_INFO(get_logger(), "Placement motion completed; physical placement not independently verified");
        } catch (const std::exception & exc) {
          faulted_ = true;
          RCLCPP_ERROR(get_logger(), "Mission stopped: %s", exc.what());
        }
        publish_drive(false);
        busy_ = false;
      }
      std::this_thread::sleep_for(20ms);
    }
  }

private:
  static bool valid(const std::vector<double> & values, size_t size)
  {
    return values.size() == size && std::all_of(values.begin(), values.end(),
      [](double x) { return std::isfinite(x); });
  }

  bool configured() const
  {
    const auto box = [](const std::vector<double> & v) {
      return valid(v, 6) && v[3] > 0 && v[4] > 0 && v[5] > 0;
    };
    return valid(dock_a_, 3) && valid(dock_b_, 3) && valid(drop_, 3) &&
      box(table_a_) && box(table_b_) && valid(feedback_.stow(), 6) &&
      tool_offset_ > .04 && tool_offset_ < .35 &&
      std::isfinite(gripper_open_) && std::isfinite(gripper_close_) && gripper_open_ != gripper_close_;
  }

  void publish_drive(bool enable)
  {
    std_msgs::msg::Bool message;
    message.data = enable;
    drive_->publish(message);
  }

  template<typename Future>
  void wait(Future & future, std::chrono::seconds timeout, bool driving)
  {
    const auto deadline = Clock::now() + timeout;
    do {
      executor_.spin_some();
      if (!rclcpp::ok() || cancelled_ || Clock::now() >= deadline ||
          mobile_pick::permit(feedback_.state(), !driving) != Permit::allow) {
        throw std::runtime_error("action cancelled, timed out, or lost motion interlock");
      }
      if (driving) publish_drive(true);
      if (future.wait_for(20ms) == std::future_status::ready) return;
    } while (true);
  }

  template<typename Action>
  auto act(const typename rclcpp_action::Client<Action>::SharedPtr & client,
    const typename Action::Goal & goal, bool driving, std::chrono::seconds timeout)
  {
    if (!client->action_server_is_ready()) throw std::runtime_error("action server not ready");
    if (mobile_pick::permit(feedback_.state(), !driving) != Permit::allow) {
      throw std::runtime_error("motion interlock not satisfied before goal");
    }
    auto accepted = client->async_send_goal(goal);
    try {
      wait(accepted, 3s, driving);
      auto handle = accepted.get();
      if (!handle) throw std::runtime_error("action goal rejected");
      auto result = client->async_get_result(handle);
      wait(result, timeout, driving);
      auto output = result.get();
      if (output.code != rclcpp_action::ResultCode::SUCCEEDED || !output.result) {
        throw std::runtime_error("action did not succeed");
      }
      publish_drive(false);
      return output.result;
    } catch (...) {
      publish_drive(false);
      client->async_cancel_all_goals();
      throw;
    }
  }

  void navigate(const std::vector<double> & pose)
  {
    Nav::Goal goal;
    goal.pose.header.frame_id = navigation_frame_;
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = pose[0];
    goal.pose.pose.position.y = pose[1];
    goal.pose.pose.orientation.z = std::sin(pose[2] / 2);
    goal.pose.pose.orientation.w = std::cos(pose[2] / 2);
    act<Nav>(nav_, goal, true, 90s);
    for (int i = 0; i < 50; ++i) {
      executor_.spin_some();
      if (mobile_pick::permit(feedback_.state(), true) == Permit::allow) return;
      std::this_thread::sleep_for(20ms);
    }
    throw std::runtime_error("bottom platform did not report stopped at dock");
  }

  void motion(const moveit_msgs::msg::Constraints & target)
  {
    Move::Goal goal;
    goal.request.group_name = "ur_manipulator";
    goal.request.start_state.is_diff = true;
    goal.request.goal_constraints = {target};
    goal.request.allowed_planning_time = 5.;
    goal.request.num_planning_attempts = 2;
    goal.request.max_velocity_scaling_factor = .1;
    goal.request.max_acceleration_scaling_factor = .1;
    goal.planning_options.planning_scene_diff.is_diff = true;
    goal.planning_options.planning_scene_diff.robot_state.is_diff = true;
    if (act<Move>(arm_, goal, false, 45s)->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
      throw std::runtime_error("MoveIt rejected the requested motion");
    }
  }

  void stow()
  {
    moveit_msgs::msg::Constraints target;
    for (size_t i = 0; i < mobile_pick::joints.size(); ++i) {
      moveit_msgs::msg::JointConstraint joint;
      joint.joint_name = mobile_pick::joints[i];
      joint.position = feedback_.stow()[i];
      joint.tolerance_above = joint.tolerance_below = .015;
      joint.weight = 1.;
      target.joint_constraints.push_back(joint);
    }
    motion(target);
  }

  void tool(geometry_msgs::msg::Point xyz, double lift)
  {
    xyz.z += lift;
    moveit_msgs::msg::Constraints target;
    moveit_msgs::msg::PositionConstraint position;
    position.header.frame_id = "base_link";
    position.link_name = "tool0";
    position.weight = 1.;
    shape_msgs::msg::SolidPrimitive sphere;
    sphere.type = shape_msgs::msg::SolidPrimitive::SPHERE;
    sphere.dimensions = {.012};
    geometry_msgs::msg::Pose pose;
    pose.position = xyz;
    pose.orientation.w = 1.;
    position.constraint_region.primitives = {sphere};
    position.constraint_region.primitive_poses = {pose};
    target.position_constraints = {position};
    moveit_msgs::msg::OrientationConstraint orientation;
    orientation.header = position.header;
    orientation.link_name = position.link_name;
    orientation.orientation.x = 1.;
    orientation.absolute_x_axis_tolerance = orientation.absolute_y_axis_tolerance =
      orientation.absolute_z_axis_tolerance = .12;
    orientation.weight = 1.;
    target.orientation_constraints = {orientation};
    motion(target);
  }

  void update_scene(const std::vector<double> & table, bool add, bool carrying)
  {
    auto request = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
    request->scene.is_diff = true;
    request->scene.robot_state.is_diff = true;
    moveit_msgs::msg::CollisionObject surface;
    surface.id = "workstation";
    surface.header.frame_id = "base_link";
    surface.operation = add ? surface.ADD : surface.REMOVE;
    if (add) {
      surface.pose.position.x = table[0];
      surface.pose.position.y = table[1];
      surface.pose.position.z = table[2];
      surface.pose.orientation.w = 1.;
      shape_msgs::msg::SolidPrimitive box;
      box.type = box.BOX;
      box.dimensions = {table[3], table[4], table[5]};
      surface.primitives = {box};
      geometry_msgs::msg::Pose origin;
      origin.orientation.w = 1.;
      surface.primitive_poses = {origin};
    }
    request->scene.world.collision_objects = {surface};
    moveit_msgs::msg::AttachedCollisionObject parcel;
    parcel.link_name = "tool0";
    parcel.object.header.frame_id = "tool0";
    parcel.object.id = "carried_parcel";
    parcel.object.operation = carrying ? parcel.object.ADD : parcel.object.REMOVE;
    if (carrying) {
      shape_msgs::msg::SolidPrimitive box;
      box.type = box.BOX;
      box.dimensions = {.05, .05, .05};
      parcel.object.pose.orientation.w = 1.;
      parcel.object.pose.position.z = tool_offset_;
      parcel.object.primitives = {box};
      geometry_msgs::msg::Pose origin;
      origin.orientation.w = 1.;
      parcel.object.primitive_poses = {origin};
      parcel.touch_links = {"tool0", "wrist_3_link"};
    }
    request->scene.robot_state.attached_collision_objects = {parcel};
    if (!scene_->service_is_ready()) throw std::runtime_error("planning scene service missing");
    auto result = scene_->async_send_request(request);
    wait(result, 3s, false);
    if (!result.get()->success) throw std::runtime_error("planning scene update failed");
  }

  void gripper(bool close)
  {
    Grip::Goal goal;
    goal.command.name = {gripper_joint_};
    goal.command.position = {close ? gripper_close_ : gripper_open_};
    const auto result = act<Grip>(grip_, goal, false, 8s);
    if ((close && (!result->stalled || result->reached_goal)) || (!close && !result->reached_goal)) {
      throw std::runtime_error("gripper did not confirm expected contact or release");
    }
  }

  void run()
  {
    navigate(dock_a_);
    update_scene(table_a_, true, false);
    gripper(false);
    if (!vision_->service_is_ready()) throw std::runtime_error("vision capture service missing");
    detection_.reset();
    auto job = vision_->async_send_request(std::make_shared<Trigger::Request>());
    wait(job, 20s, false);
    executor_.spin_some();
    if (!job.get()->success || !detection_ || detection_->header.frame_id != "base_link" ||
        !feedback_.fresh(detection_->header.stamp, 10.)) {
      throw std::runtime_error("no fresh, calibrated target");
    }
    auto point = detection_->point;
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z) ||
        std::abs(point.x - table_a_[0]) > table_a_[3] / 2. ||
        std::abs(point.y - table_a_[1]) > table_a_[4] / 2. ||
        std::abs(point.z - table_a_[2] - table_a_[5] / 2. - .025) > .035) {
      throw std::runtime_error("target outside calibrated pickup surface");
    }
    point.z += tool_offset_;
    tool(point, .12);
    tool(point, 0.);
    gripper(true);
    tool(point, .12);
    update_scene(table_a_, true, true);
    stow();
    update_scene(table_a_, false, true);
    navigate(dock_b_);
    update_scene(table_b_, true, true);
    geometry_msgs::msg::Point destination;
    destination.x = drop_[0];
    destination.y = drop_[1];
    destination.z = drop_[2];
    tool(destination, .12);
    tool(destination, 0.);
    gripper(false);
    update_scene(table_b_, true, false);
    tool(destination, .12);
    stow();
  }

  mobile_pick::FeedbackReader feedback_;
  bool enable_motion_{false}, busy_{false}, pending_{false}, cancelled_{false}, faulted_{false};
  std::vector<double> dock_a_, dock_b_, drop_, table_a_, table_b_;
  double tool_offset_, gripper_open_, gripper_close_;
  std::string gripper_joint_, navigation_frame_;
  std::optional<geometry_msgs::msg::PointStamped> detection_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp_action::Client<Nav>::SharedPtr nav_;
  rclcpp_action::Client<Move>::SharedPtr arm_;
  rclcpp_action::Client<Grip>::SharedPtr grip_;
  rclcpp::Client<Trigger>::SharedPtr vision_;
  rclcpp::Client<moveit_msgs::srv::ApplyPlanningScene>::SharedPtr scene_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr drive_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr target_;
  rclcpp::Service<Trigger>::SharedPtr service_, cancel_;
};
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  std::make_shared<Mission>()->spin();
  rclcpp::shutdown();
}
