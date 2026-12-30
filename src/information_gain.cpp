#include "rrt_exploration/information_gain.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace rrt_exploration
{

namespace
{
template<typename Predicate>
double shared_area(
  const std::vector<PlacedGrid> & maps, const Point2D & a, const Point2D & b, double radius,
  Predicate counts)
{
  if (maps.empty() || distance(a, b) >= 2.0 * radius) {
    return 0.0;
  }
  const double cell = maps.front().grid.resolution();
  const int n = static_cast<int>(std::ceil(radius / cell));
  int count = 0;
  for (int i = -n; i <= n; ++i) {
    for (int j = -n; j <= n; ++j) {
      const Point2D p{a.x + i * cell, a.y + j * cell};
      if (distance(p, a) > radius || distance(p, b) > radius) {
        continue;
      }
      count += std::all_of(
        maps.begin(), maps.end(), [&](const PlacedGrid & map) {
          return counts(map.grid, transform(map.grid_from_common, p));
        });
    }
  }
  return count * cell * cell;
}

// Whether there is an obstacle on the line between the points.
bool is_blocked(const std::vector<PlacedGrid> & maps, const Point2D & a, const Point2D & b)
{
  if (maps.empty()) {
    return false;
  }
  const double length = distance(a, b);
  const int steps = static_cast<int>(std::ceil(length / (maps.front().grid.resolution() / 2.0)));
  for (int i = 0; i <= steps; ++i) {
    const double t = steps > 0 ? static_cast<double>(i) / steps : 0.0;
    const Point2D p{a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)};
    for (const auto & map : maps) {
      if (map.grid.cell_at(transform(map.grid_from_common, p)) == Grid::Cell::Occupied) {
        return true;
      }
    }
  }
  return false;
}
}  // namespace

double unknown_area(const std::vector<PlacedGrid> & maps, const Point2D & center, double radius)
{
  return shared_unknown_area(maps, center, center, radius);
}

double shared_unknown_area(
  const std::vector<PlacedGrid> & maps, const Point2D & a, const Point2D & b, double radius)
{
  return shared_area(maps, a, b, radius, [](const Grid & grid, const Point2D & p) {
             return grid.cell_at(p) == Grid::Cell::Unknown;
    });
}

double unexplored_area(const std::vector<PlacedGrid> & maps, const Point2D & center, double radius)
{
  return shared_unexplored_area(maps, center, center, radius);
}

double shared_unexplored_area(
  const std::vector<PlacedGrid> & maps, const Point2D & a, const Point2D & b, double radius)
{
  return shared_area(maps, a, b, radius, [](const Grid & grid, const Point2D & p) {
             return grid.is_unexplored(p);
    });
}

std::vector<Point2D> merge_regions(
  const std::vector<Point2D> & points, const std::vector<PlacedGrid> & maps, double radius)
{
  std::vector<Point2D> result;
  for (const auto & point : points) {
    const bool merged = std::any_of(
      result.begin(), result.end(), [&](const Point2D & p) {
        return distance(p, point) < radius && !is_blocked(maps, p, point);
      });
    if (!merged) {
      result.push_back(point);
    }
  }
  return result;
}

}  // namespace rrt_exploration
