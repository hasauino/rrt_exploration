#ifndef RRT_EXPLORATION__ASSIGNMENT_HPP_
#define RRT_EXPLORATION__ASSIGNMENT_HPP_

#include <cstddef>
#include <functional>
#include <optional>
#include <vector>

#include "rrt_exploration/geometry.hpp"

namespace rrt_exploration
{

struct AssignmentParams
{
  double info_multiplier{3.0};  // Meters a robot is willing to drive per square meter discovered
  double hysteresis_radius{3.0};  // Frontiers this close to the robot or its goal are preferred
  double hysteresis_gain{2.0};  // Factor on the information gain of preferred frontiers
  double min_info_gain{0.2};  // Frontiers with less to discover, in square meters, are ignored
  double min_goal_change{0.5};  // A busy robot keeps its goal if the new one is closer than this
};

struct RobotState
{
  Point2D position;
  std::optional<Point2D> goal;  // Only while the robot is driving to it
  // Only the routes use these
  bool discovering{false};  // More frontiers may appear around it
  std::vector<Point2D> route{};  // The frontiers that it was going to visit, in order
};

struct Assignment
{
  std::size_t robot;
  std::size_t frontier;
};

// What the assignment needs to know about the map.
struct AssignmentQueries
{
  // Area that would be discovered at a point, in square meters.
  std::function<double(const Point2D &)> gain;
  // Part of it that would be discovered from both points.
  std::function<double(const Point2D &, const Point2D &)> shared_gain;
  // Whether the robot may be sent to the frontier.
  std::function<bool(std::size_t robot, std::size_t frontier)> allowed;
};

// Picks the robots that should get a new goal. All points are in the same frame.
//
// Greedily gives each idle robot the frontier with the highest revenue (information gain minus
// distance), where area that another robot is about to discover does not count. A busy robot only
// appears in the result if another frontier has become better than its current goal.
std::vector<Assignment> assign(
  const std::vector<RobotState> & robots, const std::vector<Point2D> & frontiers,
  const AssignmentQueries & queries, const AssignmentParams & params);

}  // namespace rrt_exploration

#endif  // RRT_EXPLORATION__ASSIGNMENT_HPP_
