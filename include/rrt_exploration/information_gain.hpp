#ifndef RRT_EXPLORATION__INFORMATION_GAIN_HPP_
#define RRT_EXPLORATION__INFORMATION_GAIN_HPP_

#include <vector>

#include "rrt_exploration/geometry.hpp"
#include "rrt_exploration/grid.hpp"

namespace rrt_exploration
{

// A robot's map and where its frame is in the frame shared by all the robots.
struct PlacedGrid
{
  Grid grid;
  Pose2D grid_from_common;

  PlacedGrid(const Grid & g, const Pose2D & common_from_grid)
  : grid{g}, grid_from_common{inverse(common_from_grid)} {}
};

// Area within the radius of the point, in square meters, that is unknown in all the maps.
// The point is in the common frame. Returns 0 if there are no maps.
double unknown_area(const std::vector<PlacedGrid> & maps, const Point2D & center, double radius);

// Same, for the area that is within the radius of both points.
double shared_unknown_area(
  const std::vector<PlacedGrid> & maps, const Point2D & a, const Point2D & b, double radius);

}  // namespace rrt_exploration

#endif  // RRT_EXPLORATION__INFORMATION_GAIN_HPP_
