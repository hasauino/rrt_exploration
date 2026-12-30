#ifndef RRT_EXPLORATION__TRAVEL_HPP_
#define RRT_EXPLORATION__TRAVEL_HPP_

#include <vector>

#include "rrt_exploration/geometry.hpp"
#include "rrt_exploration/information_gain.hpp"

namespace rrt_exploration
{

// Added to the distance to places without a known way, in meters.
constexpr double kNoKnownWay = 10000.0;

// How far it is to drive from a point to each of the others, in meters and around the obstacles.
//
// The maps can be costmaps. If several of them know a way, the shortest one counts. Unknown space
// counts double, because there may be an obstacle in it. Places without a known way are at least
// kNoKnownWay away. All points are in the common frame.
std::vector<double> travel_distances(
  const std::vector<PlacedGrid> & maps, const Point2D & from, const std::vector<Point2D> & to);

}  // namespace rrt_exploration

#endif  // RRT_EXPLORATION__TRAVEL_HPP_
