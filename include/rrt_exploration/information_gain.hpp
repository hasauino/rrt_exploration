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

// Same as unknown_area, without the gaps that the laser's rays leave between them.
double unexplored_area(const std::vector<PlacedGrid> & maps, const Point2D & center, double radius);
double shared_unexplored_area(
  const std::vector<PlacedGrid> & maps, const Point2D & a, const Point2D & b, double radius);

// One point for each region: a point is dropped if an earlier one is closer than the radius and there
// is no obstacle between them. So the points of the last time stay if they come first.
std::vector<Point2D> merge_regions(
  const std::vector<Point2D> & points, const std::vector<PlacedGrid> & maps, double radius);

}  // namespace rrt_exploration

#endif  // RRT_EXPLORATION__INFORMATION_GAIN_HPP_
