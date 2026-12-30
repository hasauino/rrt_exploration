#ifndef RRT_EXPLORATION__MEAN_SHIFT_HPP_
#define RRT_EXPLORATION__MEAN_SHIFT_HPP_

#include <vector>

#include "rrt_exploration/geometry.hpp"

namespace rrt_exploration
{

// Cluster centers of the points, using mean shift with a flat kernel (as scikit-learn's MeanShift).
// Centers are at least one bandwidth apart, and the ones with the most points come first.
std::vector<Point2D> mean_shift(const std::vector<Point2D> & points, double bandwidth);

}  // namespace rrt_exploration

#endif  // RRT_EXPLORATION__MEAN_SHIFT_HPP_
