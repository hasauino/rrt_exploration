#ifndef RRT_EXPLORATION__OPENCV_FRONTIERS_HPP_
#define RRT_EXPLORATION__OPENCV_FRONTIERS_HPP_

#include <vector>

#include "rrt_exploration/geometry.hpp"
#include "rrt_exploration/grid.hpp"

namespace rrt_exploration
{

// One point for each edge between free and unknown space, found with image processing.
// The points are in free cells, in the grid's frame.
std::vector<Point2D> find_frontiers(const Grid & grid);

}  // namespace rrt_exploration

#endif  // RRT_EXPLORATION__OPENCV_FRONTIERS_HPP_
