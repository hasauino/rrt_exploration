#ifndef RRT_EXPLORATION__NAVIGATOR_HPP_
#define RRT_EXPLORATION__NAVIGATOR_HPP_

#include <cstdint>
#include <optional>
#include <vector>

#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rrt_exploration/blacklist.hpp"
#include "rrt_exploration/geometry.hpp"
#include "rrt_exploration/robot.hpp"

namespace rrt_exploration
{

// Drives a robot with Nav2 and remembers the places it should not be sent to again.
class Navigator
{
public:
  // The robot must outlive the navigator.
  Navigator(rclcpp::Node & node, const Robot & robot, const Blacklist & blacklist);

  // Whether goals can be sent now. Forgets the current goal if Nav2 went away.
  bool check_ready();

  // Where the robot is driving to, in the global frame.
  const std::optional<Point2D> & goal() const {return goal_;}

  // Sends a goal in the global frame, replacing the current one.
  void go_to(const Point2D & goal);

  void cancel();

  // Whether the robot was at this place recently without completing its exploration.
  bool avoids(const Point2D & p) const;

  // The centers of these places.
  std::vector<Point2D> avoided_places() const;

private:
  RCLCPP_DISABLE_COPY(Navigator)

  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  void on_response(std::uint64_t id, const GoalHandle::SharedPtr & handle);
  void on_result(std::uint64_t id, const GoalHandle::WrappedResult & result);
  void forget_goal();
  void pause();

  const Robot & robot_;
  Blacklist blacklist_;
  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr client_;
  std::optional<Point2D> goal_;
  GoalHandle::SharedPtr handle_;  // Of the current goal, once Nav2 accepted it
  std::uint64_t goal_id_{0};  // To ignore what arrives about goals that were replaced
  double paused_until_{0.0};
  double doubt_results_until_{0.0};
};

}  // namespace rrt_exploration

#endif  // RRT_EXPLORATION__NAVIGATOR_HPP_
