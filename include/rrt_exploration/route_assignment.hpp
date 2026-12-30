#ifndef RRT_EXPLORATION__ROUTE_ASSIGNMENT_HPP_
#define RRT_EXPLORATION__ROUTE_ASSIGNMENT_HPP_

#include <cstddef>
#include <functional>
#include <optional>
#include <vector>

#include "rrt_exploration/assignment.hpp"
#include "rrt_exploration/geometry.hpp"

namespace rrt_exploration
{

struct RouteParams
{
  double min_info_gain{0.2};  // Frontiers with less to discover, in square meters, are ignored
  double vicinity{3.0};  // A robot that is still discovering only goes this far, in meters
  double min_goal_change{0.5};  // A busy robot keeps its goal if the new one is closer than this
};

// What the routes depend on.
struct RouteQueries
{
  // Area that would be discovered at a point, in square meters.
  std::function<double(const Point2D &)> gain;
  // Whether the robot may be sent to the frontier.
  std::function<bool(std::size_t robot, std::size_t frontier)> allowed;
  // How far it is to drive from a point to each of the others, in meters.
  std::function<std::vector<double>(const Point2D &, const std::vector<Point2D> &)> travel;
};

struct RoutePlan
{
  // The frontiers that each robot will visit, in order.
  std::vector<std::vector<Point2D>> routes;
  // Where each robot should drive to now. The goal that it has if it should go on, and nullopt if
  // it should stop.
  std::vector<std::optional<Point2D>> goals;
};

// Sends the robots along the shortest routes through all the frontiers that are worth a visit, so
// that they finish as soon as possible. All points are in the same frame.
RoutePlan plan_routes(
  const std::vector<RobotState> & robots, const std::vector<Point2D> & frontiers,
  const RouteQueries & queries, const RouteParams & params);

}  // namespace rrt_exploration

#endif  // RRT_EXPLORATION__ROUTE_ASSIGNMENT_HPP_
