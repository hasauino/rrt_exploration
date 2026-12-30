#include "rrt_exploration/navigator.hpp"

#include <cmath>
#include <vector>

#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace rrt_exploration
{

namespace
{
constexpr double kPause = 5.0;  // Seconds without goals after a problem with the robot or Nav2
constexpr double kDoubt = 1.0;  // Seconds after replacing a goal in which results are not trusted
}  // namespace

Navigator::Navigator(rclcpp::Node & node, const Robot & robot, const Blacklist & blacklist)
: robot_{robot},
  blacklist_{blacklist},
  logger_{node.get_logger().get_child(robot.name().empty() ? "robot" : robot.name())},
  clock_{node.get_clock()},
  client_{rclcpp_action::create_client<NavigateToPose>(&node, robot.topic("navigate_to_pose"))}
{
}

bool Navigator::check_ready()
{
  if (!client_->action_server_is_ready()) {
    if (goal_) {
      RCLCPP_WARN(logger_, "Lost the connection to Nav2");
      forget_goal();
    }
    return false;
  }
  return clock_->now().seconds() >= paused_until_;
}

void Navigator::go_to(const Point2D & goal)
{
  const auto map = robot_.map_pose();
  const auto robot = robot_.pose_in_map();
  if (!map || !robot) {
    return;
  }
  const auto target = transform(inverse(*map), goal);

  NavigateToPose::Goal msg;
  msg.pose.header.stamp = clock_->now();
  msg.pose.header.frame_id = robot_.map_frame_in_own_tf();
  msg.pose.pose.position.x = target.x;
  msg.pose.pose.position.y = target.y;
  // Arrive facing the direction of travel, which is where the unexplored space is.
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, std::atan2(target.y - robot->y, target.x - robot->x));
  msg.pose.pose.orientation = tf2::toMsg(q);

  doubt_results_until_ = goal_ ? clock_->now().seconds() + kDoubt : 0.0;
  forget_goal();
  goal_ = goal;
  const auto id = goal_id_;
  auto options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
  options.goal_response_callback = [this, id](GoalHandle::SharedPtr handle) {
      on_response(id, handle);
    };
  options.result_callback = [this, id](const GoalHandle::WrappedResult & result) {
      on_result(id, result);
    };
  client_->async_send_goal(msg, options);
  RCLCPP_INFO(logger_, "Going to (%.2f, %.2f)", goal.x, goal.y);
}

void Navigator::cancel()
{
  if (handle_) {
    client_->async_cancel_goal(handle_);
  }
  forget_goal();
}

void Navigator::forget_goal()
{
  ++goal_id_;
  goal_.reset();
  handle_.reset();
}

bool Navigator::avoids(const Point2D & p) const
{
  return blacklist_.contains(p, clock_->now().seconds());
}

std::vector<Point2D> Navigator::avoided_places() const
{
  return blacklist_.places(clock_->now().seconds());
}

void Navigator::on_response(std::uint64_t id, const GoalHandle::SharedPtr & handle)
{
  if (id != goal_id_) {
    if (handle && !goal_) {  // Canceled before Nav2 answered
      client_->async_cancel_goal(handle);
    }
    return;
  }
  if (handle) {
    handle_ = handle;
    return;
  }
  // Nav2 rejects goals while it is not active, so this says nothing about the frontier.
  RCLCPP_WARN(logger_, "Nav2 rejected the goal. Is it active?");
  forget_goal();
  pause();
}

void Navigator::on_result(std::uint64_t id, const GoalHandle::WrappedResult & result)
{
  if (id != goal_id_ || !goal_) {
    return;
  }
  const auto goal = *goal_;
  forget_goal();

  using PlannerResult = nav2_msgs::action::ComputePathToPose::Result;
  if (result.code == rclcpp_action::ResultCode::CANCELED) {
    RCLCPP_INFO(logger_, "The goal was canceled");
    pause();
    return;
  }
  if (result.result && (result.result->error_code == PlannerResult::START_OCCUPIED ||
    result.result->error_code == PlannerResult::START_OUTSIDE_MAP))
  {
    RCLCPP_WARN(
      logger_, "Cannot move, the robot is inside an obstacle of its costmap: %s",
      result.result->error_msg.c_str());
    pause();
    return;
  }
  if (clock_->now().seconds() < doubt_results_until_) {
    // If Nav2 finishes a goal while it is being replaced, it gives the result to the new one. The
    // robot has no goal now, so the next one does not replace any and its result can be trusted.
    RCLCPP_INFO(logger_, "Nav2 finished with the previous goal instead");
    return;
  }
  if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
    RCLCPP_INFO(logger_, "Reached (%.2f, %.2f)", goal.x, goal.y);
  } else {
    RCLCPP_WARN(
      logger_, "Could not reach (%.2f, %.2f): %s", goal.x, goal.y,
      result.result ? result.result->error_msg.c_str() : "no result");
  }
  // Also after reaching it: if the frontier is still there, going again would not help.
  blacklist_.add(goal, clock_->now().seconds());
}

void Navigator::pause()
{
  paused_until_ = clock_->now().seconds() + kPause;
}

}  // namespace rrt_exploration
