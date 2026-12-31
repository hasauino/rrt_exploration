#ifndef RRT_EXPLORATION__POINT_INDEX_HPP_
#define RRT_EXPLORATION__POINT_INDEX_HPP_

#include <cstddef>
#include <vector>

#include "rrt_exploration/geometry.hpp"

namespace rrt_exploration
{

// Finds the closest one of many points, without looking at all of them. Points have the numbers 0,
// 1, 2... in the order in which they were added.
class PointIndex
{
public:
  // It is fast for points between these corners, and still correct for others.
  PointIndex(const Point2D & min, const Point2D & max);

  void add(const Point2D & p);

  // The first one of them if several are equally close. There has to be a point.
  std::size_t nearest(const Point2D & p) const;

private:
  void put_in_square(std::size_t point);
  int column(double x) const;
  int row(double y) const;

  Point2D min_;
  int columns_;
  int rows_;
  std::vector<Point2D> points_;
  std::vector<std::vector<std::size_t>> squares_;  // Empty while there are only a few points
};

}  // namespace rrt_exploration

#endif  // RRT_EXPLORATION__POINT_INDEX_HPP_
