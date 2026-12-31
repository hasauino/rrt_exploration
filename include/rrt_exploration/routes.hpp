#ifndef RRT_EXPLORATION__ROUTES_HPP_
#define RRT_EXPLORATION__ROUTES_HPP_

#include <cstddef>
#include <vector>

namespace rrt_exploration
{

// How far it is to drive, in meters.
struct RouteCosts
{
  // From each robot to each stop. Infinite if the robot may not go there.
  std::vector<std::vector<double>> from_robot;
  // From each stop to each other stop.
  std::vector<std::vector<double>> between;
};

// The stops of each robot, in the order in which it visits them.
using Routes = std::vector<std::vector<std::size_t>>;

// Routes that visit every stop once, and do not return to the start: the traveling salesman problem.
// The longest route is as short as possible, so that the robots finish as soon as possible, and then
// the sum of the routes is. The same costs always give the same routes.
//
// Each stop needs a robot that may go there. The routes are optimal for up to 12 stops. For more,
// they are usually less than 1% longer than that, and never longer than the known routes, if there
// are any. These have one route for each robot, and stops that are missing in them are added.
Routes shortest_routes(const RouteCosts & costs, const Routes & known = {});

}  // namespace rrt_exploration

#endif  // RRT_EXPLORATION__ROUTES_HPP_
